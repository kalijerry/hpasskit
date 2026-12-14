import Foundation

/// Diagnostics: pure step-counting dead reckoning (no magnetics / Bluetooth) compared against the reference track frame by frame, to split real-IMU dead-reckoning error into step count, step length and heading terms
/// (hpass-eval --dr-dump → tools/bench/dr_decompose.py). The inertial engine uses the same configuration as `.pdrIMU` replay (`SessionEvaluator.replayFusion`),
/// and the start point / initial heading are chosen the same way (first reference point + direction of the first 1.5 m of truth), so what it measures is the motion fed to the particle filter.
public enum DeadReckoningDump {
    public struct Row {
        public var tMs: Int64
        public var position: Point2
        public var headingRad: Double
        public var stepCount: Int
        public var stepLengthM: Double
        public var isMoving: Bool
        public var carryMode: CarryMode
        public var stepK: Double
        /// Reference position (nil when the reference track has no point at this moment)
        public var reference: Point2?
    }

    /// Replays one session's IMU and returns the inertial output for every frame after the reference track starts.
    public static func run(dir: URL, map: StoreMap, carryMotion: Bool) throws -> [Row] {
        let truth = SessionEvaluator.loadTruth(dir)
        let s = try SurveySessionLoader.load(dir, requireAnchors: truth == nil, mapOriginOffsetCm: map.originOffsetCm)
        let ref = truth ?? SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: map.crosses).add(s).track
        guard let r0 = ref.first else { return [] }
        func refAt(_ t: Int64) -> Point2? {
            var lo = 0, hi = ref.count - 1
            guard hi > 0, t >= ref[0].tMs, t <= ref[hi].tMs else { return nil }
            while hi - lo > 1 { let m = (lo + hi) / 2; if ref[m].tMs <= t { lo = m } else { hi = m } }
            return t - ref[lo].tMs > 300 ? nil : ref[lo].p
        }
        let h = SessionEvaluator.truthHeading(ref)
        let f = SessionEvaluator.replayFusion(start: r0.p, headingRad: h ?? 0, carryMotion: carryMotion)
        var seeded = false
        var rows: [Row] = []
        for x in s.imu {
            guard let out = f.process(x), out.tMs >= r0.tMs else { continue }
            if !seeded {
                f.setInitialPosition(r0.p, headingRad: h)
                seeded = true
                continue
            }
            rows.append(Row(tMs: out.tMs, position: out.position, headingRad: out.headingRad, stepCount: out.stepCount,
                            stepLengthM: out.stepLengthM, isMoving: out.isMoving, carryMode: out.carryMode,
                            stepK: f.effectiveStepLengthK, reference: refAt(out.tMs)))
        }
        return rows
    }

    /// Pure IMU replay with the blind-start motion profile and an arbitrary origin and yaw.
    /// The caller may align this path to a relative reference separately after replay.
    /// An optional floor area selects the same turn model as small-map blind replay.
    /// No floor coordinates, filter estimates or learned step scales enter this path.
    public static func runUnseeded(imuCSV: URL, mapAreaM2: Double? = nil) throws -> [Row] {
        let text = try String(contentsOf: imuCSV, encoding: .utf8)
        let fusion = SessionEvaluator.replayFusion(start: .zero, headingRad: 0, carryMotion: true,
                                                   mapAreaM2: mapAreaM2)
        return text.split(separator: "\n").dropFirst().compactMap { line in
            guard let sample = IMUSample.fromCSV(line.split(separator: ",", omittingEmptySubsequences: false)),
                  let out = fusion.process(sample) else { return nil }
            return Row(tMs: out.tMs, position: out.position, headingRad: out.headingRad, stepCount: out.stepCount,
                       stepLengthM: out.stepLengthM, isMoving: out.isMoving, carryMode: out.carryMode,
                       stepK: fusion.effectiveStepLengthK, reference: nil)
        }
    }

    public static let csvHeader = "session,t_ms,x,y,heading_rad,steps,step_len_m,moving,carry_mode,step_k,ref_x,ref_y"

    public static func csvLines(session: String, rows: [Row]) -> [String] {
        rows.map { r in
            let ref = r.reference.map { String(format: "%.1f,%.1f", $0.x, $0.y) } ?? ","
            return "\(session),\(r.tMs)," + String(format: "%.1f,%.1f,%.5f,", r.position.x, r.position.y, r.headingRad)
                + "\(r.stepCount)," + String(format: "%.3f,", r.stepLengthM) + "\(r.isMoving ? 1 : 0),\(r.carryMode.rawValue),"
                + String(format: "%.4f,", r.stepK) + ref
        }
    }
}
