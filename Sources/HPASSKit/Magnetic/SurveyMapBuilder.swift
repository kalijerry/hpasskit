import Foundation

/// Data of one survey session (read by the app from the CSVs in the session folder).
public struct SurveySession {
    public struct Pose {
        public struct CameraRotation {
            public let x: Double
            public let y: Double
            public let z: Double
            public let w: Double

            public init(x: Double, y: Double, z: Double, w: Double) {
                self.x = x
                self.y = y
                self.z = z
                self.w = w
            }
        }

        public var tMs: Int64
        /// ARKit horizontal-plane coordinates (x, z), cm
        public var a: Point2
        public var normal: Bool
        public var cameraRotation: CameraRotation?
        public var heightCm: Double?

        public init(tMs: Int64, a: Point2, normal: Bool, cameraRotation: CameraRotation? = nil, heightCm: Double? = nil) {
            self.tMs = tMs
            self.a = a
            self.normal = normal
            self.cameraRotation = cameraRotation
            self.heightCm = heightCm
        }
    }

    public struct Anchor {
        public var tMs: Int64
        /// start / reanchor are ground truth; heading / end are not; for align, the heading field is the ARKit → map rotation φ (written by the automatic start)
        public var kind: String
        public var map: Point2
        public var ar: Point2
        public var heading: Double?
        public var note: String
        public init(tMs: Int64, kind: String, map: Point2, ar: Point2, heading: Double?, note: String = "") {
            self.tMs = tMs; self.kind = kind; self.map = map; self.ar = ar; self.heading = heading
            self.note = note
        }
    }

    public var name: String
    public var imu: [IMUSample]
    /// Raw magnetometer (µT, device frame, bias not removed). Falls back to the calibrated field in imu when missing.
    public var raw: [(tMs: Int64, v: (Double, Double, Double))]
    public var poses: [Pose]
    public var anchors: [Anchor]
    /// Periods judged poor by live quality scoring (ms, including the extension on each side; see CollectionQualityMonitor / quality.json): samples there are not used
    public var qualityDrops: [ClosedRange<Int64>] = []
    /// Magnetometer hard-iron bias calibrated by the app (µT, device frame; figure-8 calibration / saved, see `SurveySessionLoader.appBias`).
    /// Used when present instead of the median of "raw − iOS calibrated": iOS calibration drifts by tens of µT in stores (test store A, 2026-11-25:
    /// within one session z swung between −379 and −619, the median differed from the figure-8 value by 36 µT, and |B| differed by 15 µT between the two directions of one aisle)
    public var appBias: (Double, Double, Double)?
    /// Opaque, map-scoped installation identity. A missing identity limits fitting to this session.
    public var magneticCalibrationDevice: String?
    var samePlaceBias: (Double, Double, Double)?

    /// This moment was judged poor during collection
    public func qualityDropped(_ t: Int64) -> Bool { qualityDrops.contains { $0.contains(t) } }

    public init(name: String, imu: [IMUSample], raw: [(tMs: Int64, v: (Double, Double, Double))],
                poses: [Pose], anchors: [Anchor]) {
        self.name = name; self.imu = imu; self.raw = raw; self.poses = poses; self.anchors = anchors
    }
}

/// Map-building report of one session.
public struct SurveySessionReport {
    public var name: String
    public var samplesUsed = 0
    public var dropped: [String: Int] = [:]
    public var magSource = "calibrated"
    public var bias: (Double, Double, Double)?
    /// Median distance of the track from the nearest aisle centre line (cm): before / after automatic aisle snapping
    public var corridorResidualBefore: Double?
    public var corridorResidualAfter: Double?
    public var warnings: [String] = []
    /// Aligned track (map coordinates, about 10 Hz), for drawing and as replay ground truth
    public var track: [(tMs: Int64, p: Point2)] = []
    /// Overall offset removed when aligning with existing data (µT); nil when not aligned (first session or too few common cells)
    public var offsetUT: MagneticFeature?
    /// Time of each sample returned by prepare (one to one with the samples)
    public var sampleTimes: [Int64] = []
    /// ARKit horizontal world to map rotation at the exported sample times, before external rigid edits.
    public var sampleVectorFrames: [Int64: Double] = [:]
}

/// Turns survey sessions into a magnetic map on the phone (same algorithm as the offline map builder, plus automatic aisle snapping).
///
/// 1. Anchor-segmented alignment: ARKit track → map coordinates (start + heading required, long-press corrections along the way optional);
/// 2. Automatic aisle snapping: per 10 m segment, estimate a small rotation + translation that pulls the track onto the nearest aisle centre line (aisles are accurate in the map),
///    absorbing ARKit's accumulated drift and heading error. So a map can be built without corrections along the way;
/// 3. The field is "raw magnetometer − session median bias", unaffected by iOS recalibration;
/// 4. Samples with limited tracking or while standing still are dropped; the rest accumulate into the grid.
/// Not thread-safe; use once on a background queue.
public final class SurveyMapBuilder {
    public let field: MagneticFieldBuilder
    public let crosses: [CrossSegment]

    /// How much path (cm) to trust after the last ground-truth anchor. Can be fairly large with automatic aisle snapping.
    public var tailMaxCm: Double = 15_000
    public var minSpeedCmS: Double = 30
    /// Automatic aisle snapping: segment length (cm), and only track points this close to an aisle (cm)
    public var snapWindowCm: Double = 1000
    public var snapMaxDistCm: Double = 200
    public var snapEnabled = true
    /// Align the overall offset before adding a new session to existing data (see step 5 of add)
    public var alignSessionOffset = true
    /// Align only with at least this many common cells (each with ≥ 5 samples)
    public var minCommonCells = 20
    /// When snapping, points within (half width − this) cm of the centre line count as inside the aisle and are not pulled to the middle
    public var snapBandMarginCm = 30.0
    /// Before snapping, run online aisle snapping in time order (as on the phone during collection).
    /// Segment snapping estimates every 10 m independently with a capped translation and cannot fix heading error accumulated on long straight aisles:
    /// measured on a 124 m main aisle, a 5° heading error put the end 11 m sideways, the field was drawn into the shelves, and positioning wandered.
    /// Correcting the heading cumulatively in order first, then refining per segment, keeps it in the aisle (synthetic truth, drift 10°/min, no long-press: P90 133 → 59 cm).
    public var lockEnabled = true
    public var lockLateralGain = 0.3
    /// Use only samples at these times (for cloud quality screening; nil = all)
    public var sampleFilter: ((Int64) -> Bool)?
    /// Tag-anchored track correction (time → translation, see TagTrajectoryCorrector): applied after snapping, then snapped again
    public var correction: ((Int64) -> Point2)?
    public var includeVectorFrames = false

    public init(widthCm: Double, heightCm: Double, crosses: [CrossSegment], cellCm: Double = 50) {
        field = MagneticFieldBuilder(widthCm: widthCm, heightCm: heightCm, cellCm: cellCm)
        self.crosses = crosses
    }

    /// Incremental map building: add to the existing statistics
    public init(field: MagneticFieldBuilder, crosses: [CrossSegment]) {
        self.field = field
        self.crosses = crosses
    }

    public func build() -> MagneticFieldMap { field.build() }

    /// Overall offset of this session against existing data: median over common cells of "this session's mean − existing mean" per feature. nil with too few common cells.
    private func sessionOffset(_ samples: [(Point2, MagneticFeature)]) -> MagneticFeature? {
        let tmp = MagneticFieldBuilder(widthCm: field.widthCm, heightCm: field.heightCm, cellCm: field.cellCm)
        for (p, f) in samples { _ = tmp.add(position: p, feature: f) }
        let a = tmp.snapshot(), b = field.snapshot()
        var d: [[Double]] = [[], [], []]
        for k in a.counts.indices where a.counts[k] >= 5 && b.counts[k] >= 5 {
            for c in 0..<3 { d[c].append(a.means[k * 3 + c] - b.means[k * 3 + c]) }
        }
        guard d[0].count >= minCommonCells else { return nil }
        func med(_ x: [Double]) -> Double { let s = x.sorted(); return s[s.count / 2] }
        return MagneticFeature(total: med(d[0]), vertical: med(d[1]), horizontal: med(d[2]))
    }

    // MARK: - One session

    @discardableResult
    /// One session: align, snap to aisles, compute field features, and return positioned samples (not accumulated). Multi-session cloud fusion computes all sessions first,
    /// solves every session's offset jointly, then accumulates (see MultiSessionFusion).
    public func prepare(_ s: SurveySession) -> (SurveySessionReport, [(Point2, MagneticFeature)]) {
        var rep = SurveySessionReport(name: s.name)
        guard var mapped = mappedTrajectory(s, report: &rep) else { return (rep, []) }
        guard mapped.count > 10 else { rep.warnings.append(L("survey.noAlignedTrack", "No usable track after alignment")); return (rep, []) }

        // 2. Automatic aisle snapping
        if snapEnabled && !crosses.isEmpty {
            let before = mapped.compactMap { $0.ok ? nearestCorridor($0.p)?.dist : nil }
            rep.corridorResidualBefore = median(before)
            if lockEnabled { lockToCorridors(&mapped) }
            snapToCorridors(&mapped)
            if let corr = correction {
                for i in mapped.indices { let d = corr(mapped[i].t); mapped[i].p = Point2(mapped[i].p.x + d.x, mapped[i].p.y + d.y) }
                snapToCorridors(&mapped)
            }
            let after = mapped.compactMap { $0.ok ? nearestCorridor($0.p)?.dist : nil }
            rep.corridorResidualAfter = median(after)
        }
        var lastT: Int64?
        for m in mapped where m.ok && (lastT == nil || m.t - lastT! >= 100) { rep.track.append((m.t, m.p)); lastT = m.t }

        // 3. Field features
        let feats = features(s, &rep)

        // 4. Interpolate positions by time, filter, accumulate
        var samples: [(Point2, MagneticFeature)] = []
        for (t, f) in feats {
            guard let at = poseAt(t, in: mapped) else { rep.dropped["outside aligned range", default: 0] += 1; continue }
            guard at.ok else { rep.dropped["ARKit tracking limited", default: 0] += 1; continue }
            guard let before = poseAt(t - 500, in: mapped), at.p.distance(to: before.p) / 0.5 >= minSpeedCmS else {
                rep.dropped["standing still", default: 0] += 1
                continue
            }
            if s.qualityDropped(t) { rep.dropped["poor during collection", default: 0] += 1; continue }
            if let keep = sampleFilter, !keep(t) { rep.dropped["quality screening", default: 0] += 1; continue }
            samples.append((at.p, f))
            rep.sampleTimes.append(t)
            if includeVectorFrames, let yaw = at.yaw { rep.sampleVectorFrames[t] = yaw }
        }
        return (rep, samples)
    }

    private struct MappedPose {
        let t: Int64
        var p: Point2
        let path: Double
        let ok: Bool
        var yaw: Double?
        let segment: Int
        let heightCm: Double?
        let anchorDistanceCm: Double
    }

    private func mappedTrajectory(_ session: SurveySession, report: inout SurveySessionReport,
                                  forCalibration: Bool = false) -> [MappedPose]? {
        let poses = session.poses.sorted { $0.tMs < $1.tMs }
        guard poses.count > 30 else { report.warnings.append(L("survey.fewPoses", "Too few ARKit poses")); return nil }
        var anchors = session.anchors.sorted { $0.tMs < $1.tMs }
        if forCalibration {
            let inferred = anchors.filter { $0.kind == "align" }
            anchors = anchors.filter { a in
                guard a.kind != "align", !a.note.contains(LegacyAppText.compassNote), !a.note.contains(LegacyAppText.autoStartNote),
                      !a.note.contains(LegacyAppText.visualRelocNote) else { return false }
                // Historical rows can omit the notes distinguishing auto alignment from a measured start.
                return !inferred.contains { b in
                    abs(Double(a.tMs) - Double(b.tMs)) <= 250 && a.ar.distance(to: b.ar) < 10 && a.map.distance(to: b.map) < 10
                }
            }
        }
        let segs = segments(anchors, poses, &report)
        guard !segs.isEmpty else { return nil }
        var cum = [0.0]
        for i in 1..<poses.count { cum.append(cum[i - 1] + poses[i].a.distance(to: poses[i - 1].a)) }
        var mapped: [MappedPose] = []
        var segIdx = 0
        let includeYaw = includeVectorFrames && poses.contains { $0.cameraRotation != nil }
        func pathAtAnchor(_ t: Int64) -> Double {
            guard let i = poses.firstIndex(where: { $0.tMs >= t && $0.normal }),
                  Double(poses[i].tMs) - Double(t) <= 200 else { return .infinity }
            return cum[i]
        }
        let anchorPaths = forCalibration ? segs.map { ($0.t0, $0.tail ? nil : $0.t1) }.map {
            (pathAtAnchor($0.0), $0.1.map(pathAtAnchor) ?? .infinity)
        } : []
        for (i, ps) in poses.enumerated() {
            while segIdx + 1 < segs.count && ps.tMs >= segs[segIdx + 1].t0 { segIdx += 1 }
            let sg = segs[segIdx]
            guard ps.tMs >= sg.t0, ps.tMs <= sg.t1 || sg.tail else { continue }
            if sg.tail, cum[i] - sg.path0 > tailMaxCm { continue }
            let anchorDistance = forCalibration
                ? min(abs(cum[i] - anchorPaths[segIdx].0), abs(cum[i] - anchorPaths[segIdx].1)) : .infinity
            mapped.append(MappedPose(t: ps.tMs, p: sg.toMap(ps.a, t: ps.tMs), path: cum[i], ok: ps.normal,
                                     yaw: includeYaw ? sg.phi : nil, segment: segIdx, heightCm: ps.heightCm,
                                     anchorDistanceCm: anchorDistance))
        }
        return mapped
    }

    private func poseAt(_ t: Int64, in mapped: [MappedPose], maxGapMs: Int64 = 200) -> MappedPose? {
        guard let first = mapped.first, let last = mapped.last, t >= first.t, t <= last.t else { return nil }
        var lo = 0, hi = mapped.count - 1
        while hi - lo > 1 { let m = (lo + hi) / 2; if mapped[m].t <= t { lo = m } else { hi = m } }
        let a = mapped[lo], b = mapped[hi]
        guard b.t - a.t <= maxGapMs else { return nil }
        let f = b.t > a.t ? Double(t - a.t) / Double(b.t - a.t) : 0
        let sameSegment = a.segment == b.segment
        let yaw: Double?
        if sameSegment, let left = a.yaw, let right = b.yaw {
            yaw = left + atan2(sin(right - left), cos(right - left)) * f
        } else {
            yaw = nil
        }
        let height = a.heightCm.flatMap { left in b.heightCm.map { left + ($0 - left) * f } }
        return MappedPose(t: t, p: a.p + (b.p - a.p) * f, path: a.path + (b.path - a.path) * f,
                          ok: a.ok && b.ok, yaw: yaw, segment: sameSegment ? a.segment : -1, heightCm: height,
                          anchorDistanceCm: max(a.anchorDistanceCm, b.anchorDistanceCm))
    }

    /// Use only surveyed anchors and normal AR poses for pairing, before any magnetic registration.
    /// Stationary turns and revisits can constrain the bias even when excluded from map accumulation.
    func biasObservations(_ session: SurveySession, index: Int,
                          edits: SurveySegments.SessionEdits?, keep: ((Int64) -> Bool)? = nil) -> [SamePlaceBiasCalibration.Observation] {
        guard session.raw.count > 100 else { return [] }
        var report = SurveySessionReport(name: session.name)
        guard let trajectory = mappedTrajectory(session, report: &report, forCalibration: true) else { return [] }
        let imu = session.imu.sorted { $0.tMs < $1.tMs }
        var cursor = 0
        var last: Int64?
        var observations: [SamePlaceBiasCalibration.Observation] = []
        for sample in session.raw.sorted(by: { $0.tMs < $1.tMs }) {
            let t = sample.tMs
            guard last.map({ Double(t) - Double($0) >= 125 }) ?? true,
                  keep?(t) != false, !session.qualityDropped(t), edits?.deleted(t) != true, edits?.pinned(t) == nil,
                  let pose = poseAt(t, in: trajectory, maxGapMs: 100),
                  pose.ok, pose.segment >= 0, pose.anchorDistanceCm <= 1_500,
                  pose.p.x >= 0, pose.p.x < field.widthCm, pose.p.y >= 0, pose.p.y < field.heightCm else { continue }
            while cursor + 1 < imu.count && imu[cursor + 1].tMs <= t { cursor += 1 }
            guard cursor < imu.count else { break }
            let next = min(cursor + 1, imu.count - 1)
            let firstDistance = abs(Double(imu[cursor].tMs) - Double(t))
            let nextDistance = abs(Double(imu[next].tMs) - Double(t))
            let motion = firstDistance <= nextDistance ? imu[cursor] : imu[next]
            guard min(firstDistance, nextDistance) <= 30, keep?(motion.tMs) != false, !session.qualityDropped(motion.tMs),
                  let gravity = motion.gravity else { continue }
            let up = FusionVec3(gravity.x, gravity.y, gravity.z)
            let spin = FusionVec3(motion.gx, motion.gy, motion.gz)
            let raw = FusionVec3(sample.v.0, sample.v.1, sample.v.2)
            guard (7...13).contains(up.norm), spin.norm <= 2.5, raw.norm.isFinite, raw.norm > 1, raw.norm < 16_000 else { continue }
            observations.append(.init(session: index, tMs: t, p: pose.p, heightCm: pose.heightCm, raw: raw, up: up.normalized))
            last = t
        }
        return observations
    }

    @discardableResult
    public func add(_ s: SurveySession) -> SurveySessionReport {
        var (rep, samples) = prepare(s)
        guard !samples.isEmpty else { return rep }
        // 5. Align the session's overall offset: two surveys of the same place measured 10–16 µT apart overall (the magnetometer bias is estimated differently each time);
        //    plain averaging would blur the map. With enough common cells, subtract the median "this session − existing" difference before accumulating.
        if alignSessionOffset, let off = sessionOffset(samples) {
            rep.offsetUT = off
            samples = samples.map { ($0.0, $0.1 - off) }
            if abs(off.total) > 3 || abs(off.vertical) > 3 || abs(off.horizontal) > 3 {
                rep.warnings.append(L("survey.offsetAligned", "This session was offset from existing data by |B| {0}, Bz {1}, Bh {2} µT; aligned", String(format: "%+.1f", off.total), String(format: "%+.1f", off.vertical), String(format: "%+.1f", off.horizontal)))
            }
        }
        for (p, f) in samples where field.add(position: p, feature: f) { rep.samplesUsed += 1 }
        return rep
    }

    // MARK: Anchor segments (same as the offline map builder)

    private struct Segment {
        var t0: Int64, t1: Int64
        var p: Point2, a: Point2
        var phi: Double
        var resid: Point2
        var tail: Bool
        var path0: Double = 0

        func toMap(_ ar: Point2, t: Int64) -> Point2 {
            let d = ar - a
            let c = cos(phi), s = sin(phi)
            var f = 0.0
            if !tail, t1 > t0 { f = min(max(Double(t - t0) / Double(t1 - t0), 0), 1) }
            return Point2(p.x + d.x * c - d.y * s + f * resid.x, p.y + d.x * s + d.y * c + f * resid.y)
        }
    }

    private func segments(_ anchors: [SurveySession.Anchor], _ poses: [SurveySession.Pose],
                          _ rep: inout SurveySessionReport) -> [Segment] {
        let truth = anchors.filter { $0.kind == "start" || $0.kind == "reanchor" }
        guard !truth.isEmpty else { rep.warnings.append(L("survey.noStartAnchor", "No start anchor (long-press to set a point)")); return [] }
        // First segment rotation: heading anchor + direction of the first 1.5 m walked
        var phiPrev: Double?
        // Automatic start (magnetic positioning) gives the ARKit → map rotation directly
        if let al = anchors.first(where: { $0.kind == "align" && $0.heading != nil }) { phiPrev = al.heading }
        for h in anchors where phiPrev == nil && h.kind == "heading" && h.heading != nil {
            guard let i0 = poses.firstIndex(where: { $0.tMs >= h.tMs }) else { continue }
            let a0 = poses[i0].a
            if let j = poses[i0...].firstIndex(where: { $0.a.distance(to: a0) >= 150 }) {
                let d = poses[j].a - a0
                let hd = h.heading!
                phiPrev = atan2(cos(hd), sin(hd)) - atan2(d.y, d.x)
                break
            }
        }
        var out: [Segment] = []
        for (i, a) in truth.enumerated() {
            if i + 1 < truth.count {
                let n = truth[i + 1]
                let dm = n.map - a.map, da = n.ar - a.ar
                var phi = phiPrev
                if dm.length >= 500, da.length > 1 {
                    let scale = dm.length / da.length
                    if scale >= 0.9 && scale <= 1.1 {
                        phi = atan2(dm.y, dm.x) - atan2(da.y, da.x)
                    } else {
                        rep.warnings.append(L("survey.badAnchorScale", "Ratio of anchor spacing to ARKit displacement {0} out of range; this segment keeps the previous rotation", String(format: "%.2f", scale)))
                    }
                }
                guard let ph = phi else { rep.warnings.append(L("survey.noHeadingFirst", "No heading; cannot align the first segment")); continue }
                let c = cos(ph), s = sin(ph)
                let end = Point2(da.x * c - da.y * s, da.x * s + da.y * c)
                out.append(Segment(t0: a.tMs, t1: n.tMs, p: a.map, a: a.ar, phi: ph, resid: dm - end, tail: false))
                phiPrev = ph
            } else {
                guard let ph = phiPrev else { rep.warnings.append(L("survey.noHeading", "No heading (walk straight 1.5 m after setting the heading)")); continue }
                out.append(Segment(t0: a.tMs, t1: poses.last!.tMs, p: a.map, a: a.ar, phi: ph, resid: .zero, tail: true))
            }
        }
        // Path position where the tail segment starts
        if let lastIdx = out.indices.last, out[lastIdx].tail {
            var cum = 0.0
            for i in 1..<poses.count {
                if poses[i].tMs > out[lastIdx].t0 { break }
                cum += poses[i].a.distance(to: poses[i - 1].a)
            }
            out[lastIdx].path0 = cum
        }
        return out
    }

    // MARK: Automatic aisle snapping

    /// Correct the track in time order with CorridorLock: accumulate one rigid transform; each correction rotates a little about the current point and translates a little.
    private func lockToCorridors(_ mapped: inout [MappedPose]) {
        let lock = CorridorLock(crosses: crosses)
        lock.lateralGain = lockLateralGain
        var th = 0.0, tr = Point2.zero          // current transform: p' = R(th) p + tr
        for i in mapped.indices {
            let p0 = mapped[i].p
            var p = Point2(p0.x * cos(th) - p0.y * sin(th) + tr.x, p0.x * sin(th) + p0.y * cos(th) + tr.y)
            if mapped[i].ok {
                if let fix = lock.update(p) {
                    // New transform = rotate dPhi about p, then translate by shift
                    let c = cos(fix.dPhi), s = sin(fix.dPhi)
                    func f(_ q: Point2) -> Point2 { let r = q - p; return Point2(p.x + r.x * c - r.y * s, p.y + r.x * s + r.y * c) + fix.shift }
                    let newTr = f(tr)
                    th += fix.dPhi
                    tr = newTr
                    p = p + fix.shift
                }
            } else {
                lock.reset()
            }
            mapped[i].p = p
            if let yaw = mapped[i].yaw { mapped[i].yaw = yaw + th }
        }
    }

    /// Nearest aisle centre line. Given a walking direction `along` (unit vector), only aisles within 25° of it are considered:
    /// walking along a main aisle is not pulled into the shelf aisles it crosses.
    private func nearestCorridor(_ p: Point2, along: Point2? = nil) -> (dist: Double, foot: Point2, normal: Point2, half: Double)? {
        var best: (Double, Point2, Point2, Double)?
        for c in crosses {
            let d = c.b - c.a
            let l2 = d.dot(d)
            guard l2 > 1 else { continue }
            if let u = along, abs(u.dot(d)) < 0.906 * l2.squareRoot() { continue }
            let t = min(max((p - c.a).dot(d) / l2, 0), 1)
            let q = Point2(c.a.x + d.x * t, c.a.y + d.y * t)
            let dist = p.distance(to: q)
            if best == nil || dist < best!.0 {
                let l = l2.squareRoot()
                best = (dist, q, Point2(-d.y / l, d.x / l), max(c.lineWidth, 0) / 2)
            }
        }
        return best.map { ($0.0, $0.1, $0.2, $0.3) }
    }

    /// Per path segment, estimate a small (rotation θ, translation tx, ty) minimising the perpendicular distance of track points to aisle centre lines;
    /// interpolate linearly by path between segments to avoid jumps at seams. Translation along the aisle is unobservable and held by regularisation.
    private func snapToCorridors(_ mapped: inout [MappedPose]) {
        guard let first = mapped.first, let last = mapped.last else { return }
        let total = last.path - first.path
        let nWin = max(Int((total / snapWindowCm).rounded(.up)), 1)
        // Walking direction of each point (1 m either side); points at turns or turning on the spot have no direction and are not snapped
        var dirs = [Point2?](repeating: nil, count: mapped.count)
        var lo = 0, hi = 0
        for i in mapped.indices {
            while lo < i && mapped[i].path - mapped[lo].path > 100 { lo += 1 }
            while hi + 1 < mapped.count && mapped[hi].path - mapped[i].path < 100 { hi += 1 }
            let d = mapped[hi].p - mapped[lo].p
            let span = mapped[hi].path - mapped[lo].path
            if span > 120, d.length > 0.9 * span { dirs[i] = d * (1 / d.length) }
        }
        var corr: [(center: Double, theta: Double, t: Point2, pivot: Point2)] = []
        for w in 0..<nWin {
            let lo = first.path + Double(w) * snapWindowCm, hi = lo + snapWindowCm
            let idx = mapped.indices.filter { mapped[$0].ok && mapped[$0].path >= lo && mapped[$0].path < hi }
            guard idx.count >= 10 else { continue }
            let pivot = idx.reduce(Point2.zero) { $0 + mapped[$1].p } * (1 / Double(idx.count))
            var theta = 0.0, tr = Point2.zero
            for _ in 0..<6 {
                // Normal equations A x = b, x = (θ, tx, ty)
                var A = [[Double]](repeating: [0, 0, 0], count: 3), b = [0.0, 0, 0]
                let lam = [2e5, 0.05, 0.05]               // regularisation: very little rotation, moderate translation
                for k in 0..<3 { A[k][k] += lam[k] }
                for i in idx {
                    let p0 = mapped[i].p
                    let rel = p0 - pivot
                    let c = cos(theta), s = sin(theta)
                    let p = Point2(pivot.x + rel.x * c - rel.y * s + tr.x, pivot.y + rel.x * s + rel.y * c + tr.y)
                    guard let u = dirs[i], let nc = nearestCorridor(p, along: u), nc.dist <= snapMaxDistCm else { continue }
                    let n = nc.normal
                    // Residual: people do not walk the exact middle; within (half width − snapBandMarginCm) of the centre line costs nothing, only the part outside counts
                    var e = n.dot(p - nc.foot)
                    let band = max(nc.half - snapBandMarginCm, 0)
                    guard abs(e) > band else { continue }
                    e -= e > 0 ? band : -band
                    let rr = p - pivot
                    let jt = n.dot(Point2(-rr.y, rr.x))         // ∂e/∂θ
                    let row = [jt, n.x, n.y]
                    for r in 0..<3 { for q in 0..<3 { A[r][q] += row[r] * row[q] }; b[r] -= row[r] * e }
                }
                guard let dx = solve3(A, b) else { break }
                theta += dx[0]; tr = tr + Point2(dx[1], dx[2])
                if abs(dx[0]) < 1e-5 && abs(dx[1]) < 0.1 && abs(dx[2]) < 0.1 { break }
            }
            // Too large a correction is untrustworthy (maybe the wrong aisle); clip it
            theta = min(max(theta, -0.17), 0.17)
            if tr.length > 250 { tr = tr * (250 / tr.length) }
            corr.append(((lo + hi) / 2, theta, tr, pivot))
        }
        guard !corr.isEmpty else { return }
        for i in mapped.indices {
            let s = mapped[i].path
            // Interpolate the corrections of the two neighbouring segments by path (applied to each point relative to its segment centre)
            var j = 0
            while j + 1 < corr.count && corr[j + 1].center <= s { j += 1 }
            func apply(_ k: Int) -> Point2 {
                let c = corr[k], rel = mapped[i].p - c.pivot
                let co = cos(c.theta), si = sin(c.theta)
                return Point2(c.pivot.x + rel.x * co - rel.y * si + c.t.x, c.pivot.y + rel.x * si + rel.y * co + c.t.y)
            }
            let yawDelta: Double
            if s <= corr[0].center || corr.count == 1 {
                mapped[i].p = apply(0)
                yawDelta = corr[0].theta
            } else if j + 1 >= corr.count {
                mapped[i].p = apply(corr.count - 1)
                yawDelta = corr[j].theta
            } else {
                let f = (s - corr[j].center) / (corr[j + 1].center - corr[j].center)
                let a = apply(j), b = apply(j + 1)
                mapped[i].p = Point2(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f)
                yawDelta = atan2((1 - f) * sin(corr[j].theta) + f * sin(corr[j + 1].theta),
                                 (1 - f) * cos(corr[j].theta) + f * cos(corr[j + 1].theta))
            }
            if let yaw = mapped[i].yaw { mapped[i].yaw = yaw + yawDelta }
        }
    }

    private func solve3(_ A: [[Double]], _ b: [Double]) -> [Double]? {
        var m = A.enumerated().map { $0.element + [b[$0.offset]] }
        for c in 0..<3 {
            guard let piv = (c..<3).max(by: { abs(m[$0][c]) < abs(m[$1][c]) }), abs(m[piv][c]) > 1e-12 else { return nil }
            m.swapAt(c, piv)
            for r in 0..<3 where r != c {
                let f = m[r][c] / m[c][c]
                for k in c..<4 { m[r][k] -= f * m[c][k] }
            }
        }
        return (0..<3).map { m[$0][3] / m[$0][$0] }
    }

    // MARK: Field features

    func features(_ s: SurveySession, _ rep: inout SurveySessionReport) -> [(Int64, MagneticFeature)] {
        let ex = MagneticFeatureExtractor()
        var out: [(Int64, MagneticFeature)] = []
        let imu = s.imu.sorted { $0.tMs < $1.tMs }
        guard s.raw.count > 100 else {
            for x in imu { if let f = ex.process(x) { out.append((x.tMs, f)) } }
            rep.magSource = "calibrated"
            return out
        }
        let raw = s.raw.sorted { $0.tMs < $1.tMs }
        if let b = s.samePlaceBias {
            rep.bias = b
            rep.magSource = "raw:same-place-bias"
            return rawFeatures(raw, imu: imu, bias: b, ex: ex)
        }
        if let (bias, source) = baselineRawBias(appBias: s.appBias, raw: raw, imu: imu) {
            rep.bias = bias
            rep.magSource = source
            return rawFeatures(raw, imu: imu, bias: bias, ex: ex)
        }
        for x in imu { if let f = ex.process(x) { out.append((x.tMs, f)) } }
        return out
    }

    func baselineRawBias(_ s: SurveySession) -> (Double, Double, Double)? {
        guard s.raw.count > 100 else { return nil }
        return baselineRawBias(appBias: s.appBias, raw: s.raw.sorted { $0.tMs < $1.tMs },
                               imu: s.imu.sorted { $0.tMs < $1.tMs })?.0
    }

    private func baselineRawBias(appBias: (Double, Double, Double)?, raw: [(tMs: Int64, v: (Double, Double, Double))],
                                 imu: [IMUSample]) -> ((Double, Double, Double), String)? {
        if let b = appBias, HardIronCheck.medianField(raw: raw.map { $0.v }, bias: [b.0, b.1, b.2]).map(HardIronCheck.plausibleUT.contains) == true {
            // Bias calibrated by the app: use it only if |B| after removing it is in the normal geomagnetic range (otherwise the bias changed before recording; fall back to the old way below)
            return (b, "raw:app-bias")
        }
        // Bias = median of raw − calibrated (whole session)
        var dx: [Double] = [], dy: [Double] = [], dz: [Double] = []
        var j = 0
        for x in imu {
            while j + 1 < raw.count && raw[j + 1].tMs <= x.tMs { j += 1 }
            guard abs(raw[j].tMs - x.tMs) <= 20, IMUSample.calibratedFieldValid((x.mx, x.my, x.mz)) else { continue }
            dx.append(raw[j].v.0 - x.mx); dy.append(raw[j].v.1 - x.my); dz.append(raw[j].v.2 - x.mz)
        }
        guard let bx = median(dx), let by = median(dy), let bz = median(dz) else { return nil }
        return ((bx, by, bz), "raw")
    }

    /// Features from the raw magnetometer minus a fixed bias (in time order: accelerometer updates gravity, each raw magnetometer sample yields a feature)
    private func rawFeatures(_ raw: [(tMs: Int64, v: (Double, Double, Double))], imu: [IMUSample],
                             bias b: (Double, Double, Double), ex: MagneticFeatureExtractor) -> [(Int64, MagneticFeature)] {
        var out: [(Int64, MagneticFeature)] = []
        var k = 0
        for r in raw {
            while k < imu.count && imu[k].tMs <= r.tMs { ex.updateGravity(imu[k]); k += 1 }
            guard k > 0 else { continue }
            if let f = ex.process(magnetic: (r.v.0 - b.0, r.v.1 - b.1, r.v.2 - b.2), tMs: r.tMs) { out.append((r.tMs, f)) }
        }
        return out
    }

    private func median(_ v: [Double]) -> Double? {
        guard !v.isEmpty else { return nil }
        let s = v.sorted()
        return s[s.count / 2]
    }
}
