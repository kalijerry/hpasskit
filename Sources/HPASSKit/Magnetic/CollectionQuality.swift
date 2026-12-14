import Foundation

/// Quality scoring during a survey: judged while collecting, bad windows are dropped, and collection stops when it gets too bad.
///
/// Uses the same standard as the cloud SessionQualityGate (same 10 s windows, same thresholds, read from the gate):
/// - **Is the track right**: median distance of strong-signal tags from the track > bleMaxMedianCm, shelf signs read > signMaxCm from the track,
///   median residual against the existing magnetic map (after removing the overall offset) > magMaxResidualUT; any one of these fails the window;
///   also, a long-press / BLE / sign correction that jumps > jumpCm means the track before it had drifted, which fails too.
/// - **Is the data itself good** (only visible on the phone; the cloud can only guess later): ARKit tracking limited, walking too fast, low IMU rate,
///   abnormal field strength (a magnet or magnetic case nearby, or a saturated sensor). Points are deducted by the share of the window affected.
///
/// Each window scores 0–100; < badScore is a bad window. Handling matches the cloud: a bad window is dropped together with one window on each side;
/// whole session: too short a walk, bad-window share > maxBadFraction, or mean score < rejectScore discards the session (not uploaded, not in the magnetic map).
/// During collection, if the last stopStreak windows are all bad, or the last liveWindows windows average < stopScore, collection should stop automatically.
///
/// The result is written to quality.json in the session folder (`Summary`); `SurveySessionLoader` uses it to drop windows / skip whole sessions.
public final class CollectionQualityMonitor {

    public enum Issue: String, Codable, CaseIterable {
        case tracking, tooFast, lowRate, magAnomaly, tagMismatch, signMismatch, magMismatch, jump

        /// Hint shown to the person collecting
        public var hint: String {
            switch self {
            case .tracking: return L("quality.issue.tracking", "Camera lost tracking: keep the camera facing forward and uncovered")
            case .tooFast: return L("quality.issue.tooFast", "Walking too fast: slow down a little")
            case .lowRate: return L("quality.issue.lowRate", "Low sensor rate: keep the app in the foreground")
            case .magAnomaly: return L("quality.issue.magAnomaly", "Magnetic anomaly: remove magnetic cases / mounts, move away from magnets")
            case .tagMismatch: return L("quality.issue.tagMismatch", "Track does not match BLE tags: long-press the map to correct the position")
            case .signMismatch: return L("quality.issue.signMismatch", "Track does not match shelf signs: long-press the map to correct the position")
            case .magMismatch: return L("quality.issue.magMismatch", "Field does not match the existing map: if the position is off, long-press the map to correct it (if it keeps happening the map needs re-surveying; upload as usual)")
            case .jump: return L("quality.issue.jump", "Track drifted (correction jumped far): correct more often")
            }
        }
    }

    /// Result of one window (windowMs)
    public struct Window: Codable, Equatable {
        public var index: Int
        public var startMs: Int64
        public var score: Int
        public var bad: Bool
        /// Whether this window is scored (walked, or bad anyway). Good windows while standing still are not scored, so they do not inflate the mean
        public var counted: Bool
        public var issues: [Issue]
        public var pathM: Double
        public var bleMedianM: Double?
        public var magResidualUT: Double?
        /// Bad only because the field does not match the existing map (everything else good): this item's score is not counted.
        /// If most windows of a session mismatch, the map is outdated / was surveyed wrongly, not this walk: such windows are not bad (see `finish`)
        public var scoreIgnoringMap: Int?
    }

    public enum Level: String, Codable { case good, fair, poor }

    /// Live state during collection
    public struct Live: Equatable {
        /// Mean score of the recent windows (nil while no window is scored yet)
        public var score: Int?
        public var level: Level
        /// Issues of the current window (the previous window's while there is too little data)
        public var issues: [Issue]
        /// Current run of consecutive bad windows
        public var badStreak: Int
        /// Reason to stop automatically (nil = keep going)
        public var stopReason: String?
    }

    /// Result of the whole session (written to quality.json)
    public struct Summary: Codable {
        public var version = 1
        public var score: Int
        /// Good / fair / poor
        public var grade: String
        public var kept: Bool
        /// Why the whole session is discarded
        public var reason: String?
        public var windows: Int
        public var counted: Int
        public var bad: Int
        /// Dropped windows (including the extension on each side), seconds from session start
        public var droppedSpans: [[Int]]
        /// Same, absolute time (ms, same clock as t_ms in imu.csv)
        public var droppedSpansMs: [[Int64]]
        public var pathM: Double
        public var autoStopped: Bool
        public var stopReason: String?
        /// Most windows mismatch the existing magnetic map: judged as an outdated map, these windows are kept (the cloud rebuilds from them). nil in old quality.json
        public var mapStale: Bool?
        /// Number of windows each issue appeared in
        public var issueCounts: [String: Int]
        public var windowList: [Window]
    }

    // MARK: Parameters

    /// The cloud's thresholds (window length, tag / field / sign, bad share, minimum path)
    public let gate: SessionQualityGate
    public var maxSpeedMS = 1.6
    public var minImuHz = 50
    /// Normal field-strength range (µT): geomagnetic 25–65, steel shelves shift it indoors; outside this range it is almost always a magnet or a saturated sensor
    public var magRangeUT: ClosedRange<Double> = 10...120
    /// A correction jumping this far (cm) means the track before it had drifted
    public var jumpCm = 500.0
    public var badScore = 50
    public var rejectScore = 50
    public var stopScore = 35
    public var stopStreak = 3
    public var liveWindows = 6
    /// A window counts as "walked" after this distance (cm)
    public var movingCm = 100.0

    /// Tag → position (tag location table)
    public let tagPositions: [String: Point2]

    public init(gate: SessionQualityGate = SessionQualityGate(tagPositions: [:]), tagPositions: [String: Point2]? = nil) {
        self.gate = gate
        self.tagPositions = tagPositions ?? gate.tagPositions
    }

    // MARK: State

    private struct Acc {
        var poses = 0, limited = 0, fast = 0, rateN = 0, rateLow = 0, magN = 0, magAnom = 0
        var bleD: [Double] = [], signD: [Double] = [], magDiffs: [Double] = []
        var maxJump = 0.0
        var path = 0.0
    }

    private var t0: Int64?
    private var cur = Acc()
    private var curIndex = 0
    private var lastP: Point2?
    private var lastMagMs: Int64?
    private var allMagDiffs: [Double] = []
    private var totalPath = 0.0
    public private(set) var windows: [Window] = []
    public private(set) var live = Live(score: nil, level: .good, issues: [], badStreak: 0, stopReason: nil)
    private var stopReason: String?

    private var wms: Int64 { gate.windowMs }

    // MARK: Input

    /// ARKit pose (once per frame after survey alignment). position: map coordinates (nil while tracking is limited)
    public func pose(tMs: Int64, position: Point2?, trackingOK: Bool, speedMS: Double, imuHz: Int) {
        advance(tMs)
        cur.poses += 1
        if !trackingOK || position == nil { cur.limited += 1 }
        if speedMS > maxSpeedMS { cur.fast += 1 }
        if imuHz > 0 { cur.rateN += 1; if imuHz < minImuHz { cur.rateLow += 1 } }
        if let p = position, trackingOK {
            if let q = lastP {
                let d = p.distance(to: q)
                if d < 300 { cur.path += d; totalPath += d }
            }
            lastP = p
        }
        refreshLive(tMs: tMs)
    }

    /// Field strength (µT): the app sends the magnitude of "raw magnetometer − cumulative session bias" (same basis as the cloud build, not the iOS calibrated value; see SurveyEngine.MagBox).
    /// expected: strength of the existing magnetic map at the current position (nil without a map / outside it).
    /// Subsampled internally to 10 Hz.
    public func mag(tMs: Int64, totalUT: Double, expectedUT: Double?) {
        if let l = lastMagMs, tMs - l < 100 { return }
        lastMagMs = tMs
        advance(tMs)
        cur.magN += 1
        if !magRangeUT.contains(totalUT) { cur.magAnom += 1; return }
        if let e = expectedUT {
            let d = totalUT - e
            cur.magDiffs.append(d)
            allMagDiffs.append(d)
        }
    }

    /// One BLE reading (compared with the current position)
    public func ble(tMs: Int64, id: String, rssi: Double) {
        guard rssi >= gate.bleMinRssi, let tp = tagPositions[id], let p = lastP else { return }
        advance(tMs)
        cur.bleD.append(p.distance(to: tp))
    }

    /// A shelf sign was read: distance (cm) from the current position to the area in front of that shelf section
    public func sign(tMs: Int64, distanceCm: Double) {
        advance(tMs)
        cur.signD.append(distanceCm)
    }

    /// The position was corrected (long-press / BLE / shelf sign / visual relocalization): how far it jumped (cm)
    public func correction(tMs: Int64, jumpCm d: Double) {
        advance(tMs)
        cur.maxJump = max(cur.maxJump, d)
        lastP = nil          // do not connect the corrected position to the previous one, so the jump is not counted as path
    }

    /// Collection interrupted (start point re-set): do not connect positions
    public func breakTrack() { lastP = nil }

    // MARK: Result

    /// Finish: include the last window and produce the session result
    public func finish(tMs: Int64, autoStopped: Bool = false) -> Summary {
        advance(tMs)
        if t0 != nil, cur.poses > 0 { close() }
        // Outdated map: more than half of the windows with a field verdict mismatch (at least 2). Then "mismatch" says something about the map, not this walk:
        // windows bad only for this reason are not scored on it, not dropped, and do not hurt the session (otherwise the map could never be updated with new data)
        let judged = windows.filter { $0.magResidualUT != nil }
        let mismatched = judged.filter { $0.issues.contains(.magMismatch) }.count
        let stale = mismatched >= 2 && Double(mismatched) > Double(judged.count) * 0.5
        if stale {
            for i in windows.indices {
                guard let s = windows[i].scoreIgnoringMap else { continue }
                windows[i].score = s
                windows[i].bad = s < badScore
            }
        }
        let counted = windows.filter(\.counted)
        let bad = counted.filter(\.bad).count
        let score = counted.isEmpty ? 0 : Int((Double(counted.map(\.score).reduce(0, +)) / Double(counted.count)).rounded())
        // Drop bad windows plus one on each side (as in the cloud: drift starts before it becomes visible)
        var drop = windows.map(\.bad)
        for (i, w) in windows.enumerated() where w.bad {
            if i > 0 { drop[i - 1] = true }
            if i + 1 < drop.count { drop[i + 1] = true }
        }
        var spans: [[Int]] = [], spansMs: [[Int64]] = []
        var i = 0
        while i < drop.count {
            guard drop[i] else { i += 1; continue }
            var e = i
            while e + 1 < drop.count && drop[e + 1] { e += 1 }
            spansMs.append([windows[i].startMs, windows[e].startMs + wms])
            if let s = t0 { spans.append([Int((windows[i].startMs - s) / 1000), Int((windows[e].startMs + wms - s) / 1000)]) }
            i = e + 1
        }
        var reason: String?
        if counted.isEmpty {
            reason = L("quality.reject.noData", "No valid data (ended before aligning to the map, or never walked)")
        } else if totalPath < gate.minPathCm {
            reason = L("quality.reject.tooShort", "Too short (path {0} m)", String(format: "%.0f", totalPath / 100))
        } else if Double(bad) / Double(counted.count) > gate.maxBadFraction {
            reason = L("quality.reject.tooManyBad", "Too many poor windows: {1} of {0} failed ({2})", counted.count, bad, Self.topIssues(counted.filter(\.bad)))
        } else if score < rejectScore {
            reason = L("quality.reject.lowScore", "Quality score too low ({0})", score)
        }
        var counts: [String: Int] = [:]
        for w in windows { for x in w.issues { counts[x.rawValue, default: 0] += 1 } }
        return Summary(score: score, grade: Self.grade(score), kept: reason == nil, reason: reason,
                       windows: windows.count, counted: counted.count, bad: bad,
                       droppedSpans: spans, droppedSpansMs: spansMs, pathM: (totalPath / 100).rounded(),
                       autoStopped: autoStopped, stopReason: stopReason, mapStale: stale ? true : nil,
                       issueCounts: counts, windowList: windows)
    }

    public static func grade(_ score: Int) -> String { score >= 80 ? L("quality.grade.good", "Good") : score >= 60 ? L("quality.grade.fair", "Fair") : L("quality.grade.poor", "Poor") }
    public static func level(_ score: Int) -> Level { score >= 80 ? .good : score >= 60 ? .fair : .poor }

    /// The most frequent issues (for people)
    static func topIssues(_ ws: [Window]) -> String {
        var c: [Issue: Int] = [:]
        for w in ws { for x in w.issues { c[x, default: 0] += 1 } }
        let top = c.sorted { $0.value != $1.value ? $0.value > $1.value : $0.key.rawValue < $1.key.rawValue }.prefix(2)
        return top.isEmpty ? L("quality.untrustedTrack", "Track not trustworthy")
            : top.map { $0.key.hint.split(whereSeparator: { $0 == ":" || $0 == "\u{FF1A}" }).first.map(String.init) ?? $0.key.hint }
                .joined(separator: L("list.separator", ", "))
    }

    // MARK: Internals

    private func advance(_ t: Int64) {
        guard let s = t0 else { t0 = t; return }
        let idx = Int((t - s) / wms)
        while curIndex < idx {
            close()
        }
    }

    private func close() {
        guard let s = t0 else { return }
        let w = evaluate(cur, index: curIndex, startMs: s + Int64(curIndex) * wms, final: true)
        windows.append(w)
        cur = Acc()
        curIndex += 1
        // Auto-stop ignores "field does not match the existing map": the collector cannot fix the map on the spot, and stopping would mean the map can never be updated
        let counted = windows.filter(\.counted).map { w -> Window in
            guard let s = w.scoreIgnoringMap else { return w }
            var x = w; x.score = s; x.bad = s < badScore; return x
        }
        var streak = 0
        for x in counted.reversed() { if x.bad { streak += 1 } else { break } }
        let recent = counted.suffix(liveWindows)
        let avg = recent.isEmpty ? nil : Int((Double(recent.map(\.score).reduce(0, +)) / Double(recent.count)).rounded())
        if stopReason == nil {
            let wsec = Int(wms / 1000)
            if streak >= stopStreak {
                stopReason = L("quality.stop.streak", "Quality too poor for {0} s in a row ({1}); stopped automatically", streak * wsec, Self.topIssues(Array(counted.suffix(streak))))
            } else if let a = avg, recent.count >= liveWindows, a < stopScore {
                stopReason = L("quality.stop.recent", "Quality score over the last {0} s is only {1} ({2}); stopped automatically", recent.count * wsec, a, Self.topIssues(recent.filter(\.bad)))
            }
        }
        live.score = avg
        live.badStreak = streak
        live.stopReason = stopReason
        refreshLive()
    }

    private var lastLiveMs: Int64 = .min

    private func refreshLive(tMs: Int64? = nil) {
        // Poses at 60 Hz; the live hint is computed at most once per second
        if let t = tMs {
            guard lastLiveMs == .min || t - lastLiveMs >= 1000 else { return }
            lastLiveMs = t
        }
        // Use the current window once it has 2 s of data, otherwise the previous one
        let enough = cur.poses >= 20
        let issues = enough ? evaluate(cur, index: curIndex, startMs: 0, final: false).issues : (windows.last?.issues ?? [])
        live.issues = issues
        if let s = live.score { live.level = Self.level(s) } else { live.level = issues.isEmpty ? .good : .fair }
    }

    private func evaluate(_ a: Acc, index: Int, startMs: Int64, final: Bool) -> Window {
        func med(_ x: [Double]) -> Double { let s = x.sorted(); return s[s.count / 2] }
        var issues: [Issue] = []
        var s = 100.0
        let n = Double(max(a.poses, 1))
        let limF = a.poses == 0 ? 0 : Double(a.limited) / n
        let fastF = Double(a.fast) / n
        let lowF = a.rateN == 0 ? 0 : Double(a.rateLow) / Double(a.rateN)
        let anomF = a.magN == 0 ? 0 : Double(a.magAnom) / Double(a.magN)
        s -= 70 * limF + 50 * fastF + 40 * lowF + 60 * anomF
        if limF > 0.2 { issues.append(.tracking) }
        if fastF > 0.3 { issues.append(.tooFast) }
        if lowF > 0.5 { issues.append(.lowRate) }
        if anomF > 0.2 { issues.append(.magAnomaly) }
        // Is the track position right (same thresholds as the cloud)
        var bleM: Double?, magM: Double?
        if a.bleD.count >= gate.bleMinReadings {
            let m = med(a.bleD); bleM = (m / 10).rounded() / 10
            if m > gate.bleMaxMedianCm { issues.append(.tagMismatch) }
        }
        if !a.signD.isEmpty, med(a.signD) > gate.signMaxCm { issues.append(.signMismatch) }
        // Field: overall offset estimated by the median difference over all samples so far (shape only, as in the cloud); judged only with enough samples
        // (not for the live hint: it would sort all samples; judged when the window closes)
        if final, a.magDiffs.count >= gate.magMinSamples, allMagDiffs.count >= gate.magMinSamples * 3 {
            let off = med(allMagDiffs)
            let m = med(a.magDiffs.map { abs($0 - off) }); magM = (m * 10).rounded() / 10
            if m > gate.magMaxResidualUT { issues.append(.magMismatch) }
        }
        if a.maxJump > jumpCm { issues.append(.jump) }
        let base = s
        if issues.contains(where: { [Issue.tagMismatch, .signMismatch, .magMismatch, .jump].contains($0) }) { s = min(s, 20) }
        let score = Int(max(0, min(100, s)).rounded())
        let bad = a.poses > 0 && score < badScore
        // Bad only because the field does not match the map: record the score without this item
        let otherFatal = issues.contains(where: { [Issue.tagMismatch, .signMismatch, .jump].contains($0) })
        let ignoringMap: Int? = issues.contains(.magMismatch) && !otherFatal ? Int(max(0, min(100, base)).rounded()) : nil
        return Window(index: index, startMs: startMs, score: score, bad: bad,
                      counted: bad || a.path >= movingCm, issues: issues,
                      pathM: (a.path / 10).rounded() / 10, bleMedianM: bleM, magResidualUT: magM,
                      scoreIgnoringMap: ignoringMap)
    }
}

extension CollectionQualityMonitor.Summary {
    /// Read quality.json in the session folder (none = old session or not scored during collection; returns nil)
    public static func load(_ dir: URL) -> CollectionQualityMonitor.Summary? {
        guard let d = try? Data(contentsOf: dir.appendingPathComponent("quality.json")) else { return nil }
        return try? JSONDecoder().decode(CollectionQualityMonitor.Summary.self, from: d)
    }

    public func write(to dir: URL) throws {
        let e = JSONEncoder()
        e.outputFormatting = [.prettyPrinted, .sortedKeys]
        try e.encode(self).write(to: dir.appendingPathComponent("quality.json"))
    }
}
