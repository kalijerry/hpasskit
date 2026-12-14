import Foundation

/// Quality screening for cloud fusion: fusion does not just concatenate sessions, it keeps only trustworthy data.
///
/// Each survey session is cut into 10 s windows; each window is checked with two independent kinds of evidence for "is the track position right":
///
/// 1. **Tags**: a tag with a strong signal (≥ −78 dBm) is essentially next to the person. Compare the positions of all strongly read tags in the window (shelves in the tag table)
///    with the person's track position at the time; a median distance > bleMaxMedianCm means the track drifted (a measured drifting window: 12–18 m; normal: about 2 m).
///    Individual table errors do not matter (median).
/// 2. **Field**: compare with other sessions (each with its overall offset removed) in the same cells; a window median residual > magMaxResidualUT means
///    the position does not match or the field in this window is bad. Windows without overlap are not judged.
///
/// Handling:
/// - failing windows are dropped together with one window on each side (drift starts before it is visible); neither field nor BLE is used;
/// - if failing windows exceed maxBadFraction of the judged ones (and at least minBadToReject), the whole session is unused (the track is untrustworthy overall);
/// - too-short sessions (path < minPathCm or passing samples < minGoodSamples) are unused.
public final class SessionQualityGate {
    public struct Report: Codable {
        public var name: String
        public var kept: Bool
        /// Why the session is unused (when the whole session is unused)
        public var reason: String?
        public var windows: Int
        /// Judged windows (enough strong readings or field overlap)
        public var judged: Int
        public var bad: Int
        /// Dropped windows (including the extension on each side), seconds from session start
        public var droppedSpans: [[Int]]
        /// Median over windows of the median tag distance (m), and the worst window (m)
        public var bleMedianM: Double?
        public var bleWorstM: Double?
        /// Field residual: median of window medians (µT), and the worst window
        public var magResidualUT: Double?
        public var magWorstUT: Double?
        public var pathM: Double
    }

    public var windowMs: Int64 = 10_000
    public var bleMinRssi = -78.0
    public var bleMinReadings = 3
    public var bleMaxMedianCm = 700.0
    public var magMinSamples = 30
    public var magMaxResidualUT = 5.0
    public var maxBadFraction = 0.3
    /// At least this many failing windows to discard a whole session (in addition to exceeding maxBadFraction)
    public var minBadToReject = 2
    public var signMaxCm = 300.0
    public var minPathCm = 2000.0
    public var minGoodSamples = 300

    /// Tag → position (shelf centre matched from the tag location table)
    public let tagPositions: [String: Point2]

    public init(tagPositions: [String: Point2]) { self.tagPositions = tagPositions }

    /// Result for one session: report + which times to keep (nil = discard all)
    public struct Verdict {
        public var report: Report
        public var keep: ((Int64) -> Bool)?
    }

    /// - track: aligned track; ble: this session's BLE readings
    /// - mag: each sample of this session (time, position, field with overall offset removed) and the map of "other sessions" (nil if none)
    public func evaluate(name: String, track: [(tMs: Int64, p: Point2)], ble: [BLESample],
                         mag: [(tMs: Int64, p: Point2, f: MagneticFeature)], others: MagneticFieldBuilder.Snapshot?,
                         othersBuilder: MagneticFieldBuilder?,
                         signs: [(tMs: Int64, distanceTo: (Point2) -> Double)] = []) -> Verdict {
        var path = 0.0
        for i in track.indices.dropFirst() {
            let d = track[i].p.distance(to: track[i - 1].p)
            if d < 300 { path += d }
        }
        guard let t0 = track.first?.tMs, let t1 = track.last?.tMs, t1 > t0 else {
            return Verdict(report: Report(name: name, kept: false, reason: L("sessionQuality.noTrack", "No track"), windows: 0, judged: 0, bad: 0,
                                          droppedSpans: [], pathM: 0), keep: nil)
        }
        let wms = windowMs
        let nw = Int((t1 - t0) / wms) + 1
        func win(_ t: Int64) -> Int? { t < t0 || t > t1 ? nil : Int((t - t0) / wms) }

        // 1. Tags
        let times = track.map(\.tMs)
        func posAt(_ t: Int64) -> Point2? {
            var lo = 0, hi = times.count - 1
            guard t >= times[lo], t <= times[hi] else { return nil }
            while hi - lo > 1 { let m = (lo + hi) / 2; if times[m] <= t { lo = m } else { hi = m } }
            guard min(t - times[lo], times[hi] - t) <= 500 else { return nil }
            return track[t - times[lo] <= times[hi] - t ? lo : hi].p
        }
        var bleD = [[Double]](repeating: [], count: nw)
        for b in ble where b.rssi >= bleMinRssi {
            guard let tp = tagPositions[b.id], let w = win(b.tMs), let p = posAt(b.tMs) else { continue }
            bleD[w].append(p.distance(to: tp))
        }
        // 2. Field
        // Sessions differ by 10–16 µT in overall level (fusion cannot solve it without enough overlap), so first estimate this session's overall offset against the others
        // from the median difference over all overlapping samples, remove it, then look at each window's residual (comparing shape)
        func med(_ a: [Double]) -> Double { let s = a.sorted(); return s[s.count / 2] }
        var magR = [[Double]](repeating: [], count: nw)
        if let o = others, let ob = othersBuilder {
            var diffs: [(w: Int, d: Double)] = []
            for s in mag {
                guard let w = win(s.tMs), let k = ob.cellIndex(s.p), o.counts[k] >= 3 else { continue }
                diffs.append((w, s.f.total - o.means[k * 3]))
            }
            if diffs.count >= magMinSamples * 3 {
                let off = med(diffs.map(\.d))
                for x in diffs { magR[x.w].append(abs(x.d - off)) }
            }
        }
        // 3. Shelf signs: if the person is more than signMaxCm from the area in front of the shelf section when its sign is read, the track is wrong here (signs are certain, no guessing from signal strength)
        var signD = [[Double]](repeating: [], count: nw)
        for sg in signs {
            guard let w = win(sg.tMs), let p = posAt(sg.tMs) else { continue }
            signD[w].append(sg.distanceTo(p))
        }
        var bad = [Bool](repeating: false, count: nw), judged = 0
        var bleMeds: [Double] = [], magMeds: [Double] = []
        for w in 0..<nw {
            var j = false
            if bleD[w].count >= bleMinReadings {
                let m = med(bleD[w]); bleMeds.append(m); j = true
                if m > bleMaxMedianCm { bad[w] = true }
            }
            if !signD[w].isEmpty {
                j = true
                if med(signD[w]) > signMaxCm { bad[w] = true }
            }
            if magR[w].count >= magMinSamples {
                let m = med(magR[w]); magMeds.append(m); j = true
                if m > magMaxResidualUT { bad[w] = true }
            }
            if j { judged += 1 }
        }
        let nBad = bad.filter { $0 }.count
        var drop = bad
        for w in 0..<nw where bad[w] { if w > 0 { drop[w - 1] = true }; if w + 1 < nw { drop[w + 1] = true } }
        var spans: [[Int]] = []
        var w = 0
        while w < nw {
            guard drop[w] else { w += 1; continue }
            var e = w
            while e + 1 < nw && drop[e + 1] { e += 1 }
            spans.append([w * Int(wms / 1000), (e + 1) * Int(wms / 1000)])
            w = e + 1
        }
        let goodSamples = mag.filter { win($0.tMs).map { !drop[$0] } ?? false }.count
        var reason: String?
        if path < minPathCm { reason = L("quality.reject.tooShort", "Too short (path {0} m)", String(format: "%.0f", path / 100)) }
        // Need at least 2 failing windows to discard a whole session: a short corridor pass has only 3–4 judged windows, and dropping the whole pass for one mismatch (a turn, a messy spot) is too harsh;
        // that window and its neighbours are already dropped (corridor survey on 11/12: a pass with 1.2 µT median residual was discarded because 1 of 3 windows failed)
        else if judged > 0 && nBad >= minBadToReject && Double(nBad) / Double(judged) > maxBadFraction {
            reason = L("sessionQuality.untrusted", "Track not trustworthy: {1} of {0} judged windows disagree (tags / field)", judged, nBad)
        } else if goodSamples < minGoodSamples { reason = L("sessionQuality.fewSamples", "Too few passing samples ({0})", goodSamples) }
        let rep = Report(name: name, kept: reason == nil, reason: reason, windows: nw, judged: judged, bad: nBad,
                         droppedSpans: spans,
                         bleMedianM: bleMeds.isEmpty ? nil : (med(bleMeds) / 10).rounded() / 10,
                         bleWorstM: bleMeds.max().map { ($0 / 10).rounded() / 10 },
                         magResidualUT: magMeds.isEmpty ? nil : (med(magMeds) * 10).rounded() / 10,
                         magWorstUT: magMeds.max().map { ($0 * 10).rounded() / 10 },
                         pathM: (path / 100).rounded())
        guard reason == nil else { return Verdict(report: rep, keep: nil) }
        let keepFlags = drop.map { !$0 }
        return Verdict(report: rep, keep: { t in
            guard t >= t0, t <= t1 else { return false }
            return keepFlags[Int((t - t0) / wms)]
        })
    }
}
