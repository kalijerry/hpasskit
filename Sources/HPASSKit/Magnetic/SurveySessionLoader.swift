import Foundation

/// Reads the files a survey needs from a session folder: imu.csv, mag_raw.csv, arkit_pose.csv, anchors.csv.
public enum SurveySessionLoader {

    public enum LoadError: Error, CustomStringConvertible {
        case missing(String)
        public var description: String {
            switch self { case .missing(let f): return L("session.missing", "Session is missing {0}", f) }
        }
    }

    /// Whether this is a survey session (has ARKit poses and anchors).
    public static func isSurvey(_ dir: URL) -> Bool {
        let fm = FileManager.default
        return fm.fileExists(atPath: dir.appendingPathComponent("arkit_pose.csv").path)
            && fm.fileExists(atPath: dir.appendingPathComponent("anchors.csv").path)
    }

    /// Cumulative map origin offset at recording time (`map_origin_offset_cm` in meta.json; [0, 0] when absent)
    public static func originOffset(_ dir: URL) -> Point2 {
        guard let d = try? Data(contentsOf: dir.appendingPathComponent("meta.json")),
              let m = (try? JSONSerialization.jsonObject(with: d)) as? [String: Any],
              let o = m["map_origin_offset_cm"] as? [Any], o.count >= 2,
              let x = MapGeometry.num(o[0]), let y = MapGeometry.num(o[1]) else { return .zero }
        return Point2(x, y)
    }

    /// What to add to the session's map coordinates to get the map's current coordinates (current map offset − offset at recording)
    public static func mapShift(_ dir: URL, mapOriginOffsetCm: Point2) -> Point2 {
        mapOriginOffsetCm - originOffset(dir)
    }

    /// requireAnchors = false: live-positioning recordings have no anchors.csv
    /// mapOriginOffsetCm: the map's current cumulative origin offset (`StoreMap.originOffsetCm`); when it differs from recording time, anchor map coordinates are shifted by the difference,
    /// AR coordinates are unchanged
    public static func load(_ dir: URL, requireAnchors: Bool = true, mapOriginOffsetCm: Point2 = .zero,
                            sensorOnly: Bool = false) throws -> SurveySession {
        func rows(_ name: String, required: Bool = true) throws -> [[Substring]] {
            let url = dir.appendingPathComponent(name)
            guard let text = try? String(contentsOf: url, encoding: .utf8) else {
                if required { throw LoadError.missing(name) }
                return []
            }
            return text.split(separator: "\n").dropFirst().map { $0.split(separator: ",", omittingEmptySubsequences: false) }
        }
        // Format v4 gravity / quaternion columns are read when present (IMUSample.fromCSV); v3 still has only the first 10 columns
        let imu = try rows("imu.csv").compactMap { IMUSample.fromCSV($0) }
        let raw = try rows("mag_raw.csv", required: false).compactMap { r -> (tMs: Int64, v: (Double, Double, Double))? in
            guard r.count >= 4, let t = Int64(r[0]), let x = Double(r[1]), let y = Double(r[2]), let z = Double(r[3]) else { return nil }
            return (t, (x, y, z))
        }
        if sensorOnly {
            var session = SurveySession(name: dir.lastPathComponent, imu: imu, raw: raw, poses: [], anchors: [])
            session.appBias = recordedAppBias(dir)
            return session
        }
        let shift = mapShift(dir, mapOriginOffsetCm: mapOriginOffsetCm)
        var poses = try rows("arkit_pose.csv").compactMap { r -> SurveySession.Pose? in
            guard r.count >= 9, let t = Int64(r[0]), let x = Double(r[1]), let z = Double(r[3]) else { return nil }
            var rotation: SurveySession.Pose.CameraRotation?
            if let qx = Double(r[4]), let qy = Double(r[5]), let qz = Double(r[6]), let qw = Double(r[7]) {
                let norm = (qx * qx + qy * qy + qz * qz + qw * qw).squareRoot()
                if norm.isFinite, abs(norm - 1) < 0.05 {
                    rotation = .init(x: qx / norm, y: qy / norm, z: qz / norm, w: qw / norm)
                }
            }
            let height = Double(r[2]).flatMap { $0.isFinite ? $0 * 100 : nil }
            return SurveySession.Pose(tMs: t, a: Point2(x * 100, z * 100), normal: r[8] == "2",
                                      cameraRotation: rotation, heightCm: height)
        }
        let anchors = try rows("anchors.csv", required: requireAnchors).compactMap { r -> SurveySession.Anchor? in
            guard r.count >= 7, let t = Int64(r[0]), let mx = Double(r[2]), let my = Double(r[3]),
                  let ax = Double(r[4]), let az = Double(r[5]) else { return nil }
            return SurveySession.Anchor(tMs: t, kind: String(r[1]), map: Point2(mx, my) + shift, ar: Point2(ax, az),
                                        heading: Double(r[6]), note: r.count > 7 ? r[7...].joined(separator: ",") : "")
        }
        // In app 0.1.22–0.1.23 ARKit timestamps fell tens of seconds behind after the phone slept (ARKitLogger computed the clock offset only once at creation):
        // anchors record the AR coordinates at the time, so pose times are re-aligned from them and the field lands at the right positions
        if let off = poseClockOffsetMs(poses: poses, anchors: anchors) {
            for i in poses.indices { poses[i].tMs -= off }
        }
        var session = SurveySession(name: dir.lastPathComponent, imu: imu, raw: raw, poses: poses, anchors: anchors)
        session.qualityDrops = qualityDrops(dir)
        session.appBias = appBias(dir)
        if let d = try? Data(contentsOf: dir.appendingPathComponent("meta.json")),
           let m = (try? JSONSerialization.jsonObject(with: d)) as? [String: Any],
           let id = m["mag_calibration_device"] as? String, id.utf8.count == 64,
           id.utf8.allSatisfy({ (48...57).contains($0) || (97...102).contains($0) }) {
            session.magneticCalibrationDevice = id
        }
        return session
    }

    /// Magnetometer bias calibrated by the app at recording time (µT): `mag_bias_ut` in meta.json (also written for survey sessions since app 0.1.37);
    /// for old sessions, take the latest "saved this phone's magnetometer bias (…): x, y, z µT" line before "recording started: <session>" in log.txt
    /// (not if the saved bias was discarded in between). None = nil (map building falls back to the median of "raw − iOS calibrated").
    public static func appBias(_ dir: URL) -> (Double, Double, Double)? {
        if let bias = recordedAppBias(dir) { return bias }
        guard let text = try? String(contentsOf: dir.appendingPathComponent("log.txt"), encoding: .utf8) else { return nil }
        return appBias(log: text, session: dir.lastPathComponent)
    }

    private static func recordedAppBias(_ dir: URL) -> (Double, Double, Double)? {
        if let d = try? Data(contentsOf: dir.appendingPathComponent("meta.json")),
           let m = (try? JSONSerialization.jsonObject(with: d)) as? [String: Any],
           let b = m["mag_bias_ut"] as? [Any], b.count >= 3,
           let x = MapGeometry.num(b[0]), let y = MapGeometry.num(b[1]), let z = MapGeometry.num(b[2]) {
            return (x, y, z)
        }
        return nil
    }

    static func appBias(log text: String, session: String) -> (Double, Double, Double)? {
        let lines = text.split(separator: "\n").map(String.init)
        guard let start = lines.firstIndex(where: { $0.contains(LegacyAppText.recordingStarted + session) }) else { return nil }
        for line in lines[..<start].reversed() {
            if line.contains(LegacyAppText.biasDiscarded) { return nil }
            guard line.contains(LegacyAppText.biasSaved), let r = line.range(of: LegacyAppText.closeParenColon) else { continue }
            let nums = line[r.upperBound...].replacingOccurrences(of: "µT", with: "")
                .split(separator: ",").compactMap { Double($0.trimmingCharacters(in: .whitespaces)) }
            return nums.count == 3 ? (nums[0], nums[1], nums[2]) : nil
        }
        return nil
    }

    /// How many ms ARKit pose time is off from anchor (IMU) time: the AR coordinates of an anchor at time t should equal the pose interpolated at t + off.
    /// Returned only when off ≥ 1 s, anchors match within 20 cm after correction, and the error without correction is > 50 cm (nil for normal sessions).
    public static func poseClockOffsetMs(poses: [SurveySession.Pose], anchors: [SurveySession.Anchor]) -> Int64? {
        guard poses.count >= 10, anchors.count >= 2 else { return nil }
        let ts = poses.map { $0.tMs }
        func at(_ t: Int64) -> Point2? {
            guard let f = ts.first, let l = ts.last, t >= f, t <= l else { return nil }
            var lo = 0, hi = ts.count - 1
            while hi - lo > 1 {
                let mid = (lo + hi) / 2
                if ts[mid] <= t { lo = mid } else { hi = mid }
            }
            let dt = Double(ts[hi] - ts[lo])
            let w = dt > 0 ? Double(t - ts[lo]) / dt : 0
            let a = poses[lo].a, b = poses[hi].a
            return Point2(a.x + (b.x - a.x) * w, a.y + (b.y - a.y) * w)
        }
        func err(_ off: Int64) -> Double? {
            var sum = 0.0, n = 0
            for an in anchors {
                guard let p = at(an.tMs + off) else { continue }
                let dx = p.x - an.ar.x, dy = p.y - an.ar.y
                sum += (dx * dx + dy * dy).squareRoot()
                n += 1
            }
            return n >= 2 ? sum / Double(n) : nil
        }
        if let e0 = err(0), e0 <= 50 { return nil }
        let aMin = anchors.map { $0.tMs }.min()!, aMax = anchors.map { $0.tMs }.max()!
        let lo = ts.first! - aMax, hi = ts.last! - aMin
        guard hi > lo else { return nil }
        var best: (e: Double, off: Int64)?
        var off = lo
        while off <= hi {
            if let e = err(off), best == nil || e < best!.e { best = (e, off) }
            off += 250
        }
        guard var b = best else { return nil }
        var fine = b.off - 250
        while fine <= b.off + 250 {
            if let e = err(fine), e < b.e { b = (e, fine) }
            fine += 10
        }
        guard abs(b.off) >= 1000, b.e <= 20 else { return nil }
        return b.off
    }

    /// Periods judged poor by live quality scoring (droppedSpansMs in quality.json; none = old session, nothing dropped)
    public static func qualityDrops(_ dir: URL) -> [ClosedRange<Int64>] {
        (CollectionQualityMonitor.Summary.load(dir)?.droppedSpansMs ?? []).compactMap { r in
            r.count >= 2 && r[0] <= r[1] ? r[0]...r[1] : nil
        }
    }

    /// Whole session judged unusable by live quality scoring (kept = false in quality.json). Returns the reason; nil when usable / not scored
    public static func qualityRejected(_ dir: URL) -> String? {
        guard let q = CollectionQualityMonitor.Summary.load(dir), !q.kept else { return nil }
        return q.reason ?? L("session.qualityRejected", "Collection quality failed (score {0})", q.score)
    }
}
