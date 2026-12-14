import Foundation

/// Map self-healing: turn a live-positioning recording into trustworthy magnetic samples, merged into the map at low weight during cloud fusion.
///
/// Live positions are estimated by the positioning algorithm itself, right or wrong; building a map from them directly would write fields at wrong positions (getting worse with use).
/// So only segments **backed by independent evidence** are kept:
///
/// 1. The positioner is confident: confidence ≥ minConfidence, uncertainty ≤ maxUncertaintyCm (in ≥ minRowShare of a window's rows);
/// 2. No sudden jump (adjacent rows jumping > jumpCm mean a re-localization; the earlier positions are untrustworthy too, so drop it with one window on each side);
/// 3. Consistent with the tag location table: in 3 s slices, the range circles of the strongest tags (TagRangeFix.agreement) must cover the track position;
///    consistent with shelf signs (read by the camera): when a sign is read, the person is within signMaxCm of the area in front of that shelf section;
/// 4. Windows that are only "confident" without BLE tag / shelf sign support are used only next to supported good windows (within bridgeWindows);
/// 5. Magnetometer sample positions are interpolated between trusted fixes; over large gaps by ARKit relative displacement (share of path), not straight-line constant speed.
///
/// Failing windows are dropped with one window on each side; if too many judged windows are bad, the whole recording is discarded.
public struct LiveTrustConfig {
    public var minConfidence = 0.7
    public var maxUncertaintyCm = 200.0
    /// Minimum share of rows in a window satisfying the two conditions above
    public var minRowShare = 0.8
    public var windowMs: Int64 = 10_000
    public var jumpCm = 400.0
    public var jumpMaxDtMs: Int64 = 1500
    /// Tags: slice length, minimum number of slices for one verdict, minimum share covered by range circles
    public var tagSliceMs: Int64 = 3000
    public var tagMinTags = 3
    public var tagMinRssi = -85.0
    public var tagMinAgreement = 0.5
    public var signMaxCm = 300.0
    /// Unsupported windows within this many windows of a good window count as trusted
    public var bridgeWindows = 2
    /// If the share of bad judged windows exceeds this, the whole recording is discarded
    public var maxBadFraction = 0.4
    /// At least this many trusted windows (10 s each) and this much path
    public var minTrustedWindows = 4
    public var minTrustedPathCm = 1500.0
    /// Fix gaps that can still be interpolated linearly / by ARKit displacement (ms)
    public var linearGapMs: Int64 = 1500
    public var arGapMs: Int64 = 4000
    public var minSpeedCmS = 30.0
    public init() {}
}

/// One row of the positioning track (track.csv: t_ms,x_cm,y_cm,unc_cm,conf,…)
public struct LiveTrackRow {
    public var tMs: Int64
    public var p: Point2
    public var uncCm: Double
    public var conf: Double
    public init(tMs: Int64, p: Point2, uncCm: Double, conf: Double) { self.tMs = tMs; self.p = p; self.uncCm = uncCm; self.conf = conf }
}

public struct LiveTrustReport: Codable {
    public var name: String
    public var used: Bool
    public var reason: String?
    public var windows: Int
    public var trustedWindows: Int
    /// Windows dropped per reason
    public var rejectedWindows: [String: Int]
    /// Windows supported by BLE tags / shelf signs
    public var verifiedWindows: Int
    public var pathM: Double
    public var trustedPathM: Double
    public var samples: Int
    /// Dropped windows, seconds from recording start
    public var droppedSpans: [[Int]]
}

public struct LiveRunSamples {
    public var name: String
    public var samples: [(tMs: Int64, p: Point2, f: MagneticFeature)]
    /// Trusted positioning track (for quality screening)
    public var track: [(tMs: Int64, p: Point2)]
    public var ble: [BLESample]
    public var signs: [(tMs: Int64, distanceTo: (Point2) -> Double)]
    public var report: LiveTrustReport
}

public enum LiveRunLoader {
    public enum Verdict: Equatable { case bad(String), good, unknown }
    /// Window reasons that leave the neighbours usable (the window simply has no trustworthy fix).
    enum Reason {
        static let noFix = "no fixes"
        static let notConfident = "not confident"
    }

    /// Is a live-positioning recording (meta.live = true and not a survey session)
    public static func isLive(_ dir: URL) -> Bool {
        guard let d = try? Data(contentsOf: dir.appendingPathComponent("meta.json")),
              let m = try? JSONSerialization.jsonObject(with: d) as? [String: Any] else { return false }
        return (m["live"] as? Bool) == true && (m["survey"] as? Bool) != true
    }

    /// mapOriginOffsetCm: the map's current cumulative origin offset; track map coordinates are shifted by "now − at recording"
    public static func loadTrack(_ dir: URL, mapOriginOffsetCm: Point2 = .zero) -> [LiveTrackRow] {
        let shift = SurveySessionLoader.mapShift(dir, mapOriginOffsetCm: mapOriginOffsetCm)
        guard let text = try? String(contentsOf: dir.appendingPathComponent("track.csv"), encoding: .utf8) else { return [] }
        return text.split(whereSeparator: \.isNewline).dropFirst().compactMap { line in
            let c = line.split(separator: ",", omittingEmptySubsequences: false)
            guard c.count >= 5, let t = Int64(c[0]), let x = Double(c[1]), let y = Double(c[2]),
                  let u = Double(c[3]), let cf = Double(c[4]) else { return nil }
            return LiveTrackRow(tMs: t, p: Point2(x, y) + shift, uncCm: u, conf: cf)
        }
    }

    // MARK: Trust verdict (pure function; tests feed data directly)

    public struct Trust {
        public var windowStartMs: Int64
        public var verdicts: [Verdict]          // raw verdict per window
        public var trusted: [Bool]              // final trusted flag
        public var verified: [Bool]
        public var rejected: [String: Int]
        public var droppedSpans: [[Int]]
        public var badCount: Int
        public var judged: Int
    }

    public static func trust(track: [LiveTrackRow], ble: [BLESample], tagPositions: [String: Point2],
                             signs: [(tMs: Int64, distanceTo: (Point2) -> Double)] = [],
                             config c: LiveTrustConfig = LiveTrustConfig()) -> Trust? {
        guard let t0 = track.first?.tMs, let t1 = track.last?.tMs, t1 > t0 else { return nil }
        let nw = Int((t1 - t0) / c.windowMs) + 1
        func win(_ t: Int64) -> Int? { t < t0 || t > t1 ? nil : Int((t - t0) / c.windowMs) }
        func med(_ a: [Double]) -> Double { let s = a.sorted(); return s[s.count / 2] }
        let times = track.map(\.tMs)
        func posAt(_ t: Int64) -> Point2? {
            var lo = 0, hi = times.count - 1
            guard t >= times[lo], t <= times[hi] else { return nil }
            while hi - lo > 1 { let m = (lo + hi) / 2; if times[m] <= t { lo = m } else { hi = m } }
            guard min(t - times[lo], times[hi] - t) <= 1000 else { return nil }
            return track[t - times[lo] <= times[hi] - t ? lo : hi].p
        }
        // 1. The positioner is confident
        var rows = [Int](repeating: 0, count: nw), good = [Int](repeating: 0, count: nw)
        for r in track {
            guard let w = win(r.tMs) else { continue }
            rows[w] += 1
            if r.conf >= c.minConfidence && r.uncCm <= c.maxUncertaintyCm { good[w] += 1 }
        }
        // 2. Jumps: adjacent rows far apart → mark this window bad (with one window on each side, dropped below)
        var jump = [Bool](repeating: false, count: nw)
        for i in track.indices.dropFirst() {
            let a = track[i - 1], b = track[i]
            if b.tMs - a.tMs <= c.jumpMaxDtMs, a.p.distance(to: b.p) > c.jumpCm, let w = win(b.tMs) {
                jump[w] = true
            }
        }
        // 3. Tags: share of 3 s slices whose strongest tags cover the position
        var slices: [Int: [[String: [Double]]]] = [:]       // window → slices → tag → readings
        let per = Int(c.windowMs / c.tagSliceMs) + 1
        for b in ble where b.rssi >= c.tagMinRssi && tagPositions[b.id] != nil {
            guard let w = win(b.tMs) else { continue }
            let s = Int((b.tMs - t0 - Int64(w) * c.windowMs) / c.tagSliceMs)
            var arr = slices[w] ?? [[String: [Double]]](repeating: [:], count: per)
            arr[min(s, per - 1)][b.id, default: []].append(b.rssi)
            slices[w] = arr
        }
        var tagAgree = [[Double]](repeating: [], count: nw)
        for (w, arr) in slices {
            for (s, obs) in arr.enumerated() {
                let avg = obs.mapValues { $0.reduce(0, +) / Double($0.count) }
                let tags = BLEFingerprintMap.strongest(avg, k: 6, minRssi: c.tagMinRssi).compactMap { o in
                    tagPositions[o.0].map { (position: $0, rangeCm: BLEAssist.rangeCm(o.1)) }
                }
                // A 10 s window cut into 3 s slices leaves a 1 s last slice: use the middle of what the slice actually covers
                let len = min(c.tagSliceMs, c.windowMs - Int64(s) * c.tagSliceMs)
                guard tags.count >= c.tagMinTags, len > 0,
                      let p = posAt(t0 + Int64(w) * c.windowMs + Int64(s) * c.tagSliceMs + len / 2) else { continue }
                tagAgree[w].append(TagRangeFix.agreement(tags, at: p))
            }
        }
        // 4. Shelf signs
        var signD = [[Double]](repeating: [], count: nw)
        for sg in signs { if let w = win(sg.tMs), let p = posAt(sg.tMs) { signD[w].append(sg.distanceTo(p)) } }
        // 5. Verdict per window
        var verdicts = [Verdict](repeating: .unknown, count: nw), verified = [Bool](repeating: false, count: nw)
        var judged = 0
        for w in 0..<nw {
            if rows[w] == 0 { verdicts[w] = .bad(Reason.noFix); continue }
            if Double(good[w]) < c.minRowShare * Double(rows[w]) { verdicts[w] = .bad(Reason.notConfident); continue }
            if jump[w] { verdicts[w] = .bad("position jumped"); continue }
            var v: Verdict = .unknown
            if !tagAgree[w].isEmpty {
                verified[w] = true; judged += 1
                if tagAgree[w].reduce(0, +) / Double(tagAgree[w].count) < c.tagMinAgreement { v = .bad("tags disagree") } else { v = .good }
            }
            if !signD[w].isEmpty {
                if !verified[w] { judged += 1 }
                verified[w] = true
                if med(signD[w]) > c.signMaxCm { v = .bad("shelf signs disagree") } else if v == .unknown { v = .good }
            }
            verdicts[w] = v
        }
        // 6. Summary: also drop one window on each side of a bad one; unsupported windows only next to good ones
        var rejected: [String: Int] = [:]
        var trusted = [Bool](repeating: false, count: nw)
        var drop = [Bool](repeating: false, count: nw)
        var bad = 0
        for w in 0..<nw {
            if case .bad(let why) = verdicts[w] {
                bad += 1; rejected[why, default: 0] += 1
                // Not-confident / no-fix windows are simply unused; tags / jumps / signs mean the position was wrong, so the neighbours may be too
                if why != Reason.notConfident && why != Reason.noFix {
                    for k in [w - 1, w + 1] where k >= 0 && k < nw { drop[k] = true }
                }
                drop[w] = true
            }
        }
        for w in 0..<nw where !drop[w] {
            switch verdicts[w] {
            case .good: trusted[w] = true
            case .unknown:
                let near = (max(0, w - c.bridgeWindows)...min(nw - 1, w + c.bridgeWindows))
                if near.contains(where: { verdicts[$0] == .good && !drop[$0] }) && !near.contains(where: { drop[$0] }) {
                    trusted[w] = true
                } else { rejected["no BLE tag / shelf sign support", default: 0] += 1 }
            case .bad: break
            }
        }
        for w in 0..<nw where drop[w] && !{ if case .bad = verdicts[w] { return true } else { return false } }() {
            rejected["next to a bad window", default: 0] += 1
        }
        var spans: [[Int]] = []
        var w = 0
        let ws = Int(c.windowMs / 1000)
        while w < nw {
            guard !trusted[w] else { w += 1; continue }
            var e = w
            while e + 1 < nw && !trusted[e + 1] { e += 1 }
            spans.append([w * ws, (e + 1) * ws])
            w = e + 1
        }
        return Trust(windowStartMs: t0, verdicts: verdicts, trusted: trusted, verified: verified, rejected: rejected,
                     droppedSpans: spans, badCount: bad, judged: judged)
    }

    // MARK: Magnetometer sample positions

    /// Magnetometer sample positions: interpolate between trusted fixes; linear over small gaps, by ARKit path share over large ones.
    public static func position(at t: Int64, fixes: [LiveTrackRow], poses: [SurveySession.Pose],
                                config c: LiveTrustConfig = LiveTrustConfig()) -> Point2? {
        guard let f0 = fixes.first, let fl = fixes.last, t >= f0.tMs, t <= fl.tMs else { return nil }
        var lo = 0, hi = fixes.count - 1
        while hi - lo > 1 { let m = (lo + hi) / 2; if fixes[m].tMs <= t { lo = m } else { hi = m } }
        let a = fixes[lo], b = fixes[hi]
        if a.tMs == t { return a.p }
        let gap = b.tMs - a.tMs
        guard gap > 0 else { return a.p }
        let lin = Double(t - a.tMs) / Double(gap)
        func lerp(_ f: Double) -> Point2 { Point2(a.p.x + (b.p.x - a.p.x) * f, a.p.y + (b.p.y - a.p.y) * f) }
        if gap <= c.linearGapMs { return lerp(lin) }
        guard gap <= c.arGapMs else { return nil }
        // ARKit: normal tracking between a and b; position by the share of ARKit path walked
        var plo = 0, phi = poses.count
        while plo < phi { let m = (plo + phi) / 2; if poses[m].tMs < a.tMs { plo = m + 1 } else { phi = m } }
        var cum = 0.0, upTo = 0.0, total = 0.0
        var prev: SurveySession.Pose?
        var i = plo
        while i < poses.count, poses[i].tMs <= b.tMs {
            let p = poses[i]
            guard p.normal else { return lerp(lin) }
            if let q = prev { cum += p.a.distance(to: q.a) }
            if p.tMs <= t { upTo = cum }
            total = cum
            prev = p; i += 1
        }
        guard prev != nil, total > 1 else { return lerp(lin) }
        return lerp(min(max(upTo / total, 0), 1))
    }

    // MARK: Read one recording

    public static func load(_ dir: URL, tagPositions: [String: Point2], shelfSigns: ShelfSigns? = nil,
                            config c: LiveTrustConfig = LiveTrustConfig(), mapOriginOffsetCm: Point2 = .zero) -> LiveRunSamples {
        let name = dir.lastPathComponent
        func fail(_ why: String, windows: Int = 0) -> LiveRunSamples {
            LiveRunSamples(name: name, samples: [], track: [], ble: [], signs: [],
                           report: LiveTrustReport(name: name, used: false, reason: why, windows: windows, trustedWindows: 0,
                                                   rejectedWindows: [:], verifiedWindows: 0, pathM: 0, trustedPathM: 0,
                                                   samples: 0, droppedSpans: []))
        }
        let track = loadTrack(dir, mapOriginOffsetCm: mapOriginOffsetCm)
        guard track.count > 20 else { return fail(L("liveRun.noTrack", "No positioning track (track.csv)")) }
        guard let s = try? SurveySessionLoader.load(dir, requireAnchors: false, mapOriginOffsetCm: mapOriginOffsetCm), s.poses.count > 30, !s.imu.isEmpty else { return fail(L("liveRun.noPoses", "Missing inertial data / ARKit poses")) }
        let ble = SurveySessionLoader.loadBLE(dir)
        var signDist: [(tMs: Int64, distanceTo: (Point2) -> Double)] = []
        if let sh = shelfSigns {
            signDist = SignSample.load(dir).compactMap { x in sh.sign(for: x.text).map { sg in (x.tMs, { sh.distance(sg, from: $0) }) } }
        }
        guard let tr = trust(track: track, ble: ble, tagPositions: tagPositions, signs: signDist, config: c) else { return fail(L("liveRun.tooShort", "Track too short")) }
        var path = 0.0
        for i in track.indices.dropFirst() { let d = track[i].p.distance(to: track[i - 1].p); if d < 300 { path += d } }
        let nw = tr.trusted.count
        func ok(_ t: Int64) -> Bool {
            guard t >= tr.windowStartMs else { return false }
            let w = Int((t - tr.windowStartMs) / c.windowMs)
            return w < nw && tr.trusted[w]
        }
        let fixes = track.filter { ok($0.tMs) && $0.conf >= c.minConfidence && $0.uncCm <= c.maxUncertaintyCm }
        var trustedPath = 0.0
        for i in fixes.indices.dropFirst() where fixes[i].tMs - fixes[i - 1].tMs <= c.linearGapMs {
            let d = fixes[i].p.distance(to: fixes[i - 1].p); if d < 300 { trustedPath += d }
        }
        let nTrusted = tr.trusted.filter { $0 }.count
        var rep = LiveTrustReport(name: name, used: false, reason: nil, windows: nw, trustedWindows: nTrusted,
                                  rejectedWindows: tr.rejected, verifiedWindows: tr.verified.filter { $0 }.count,
                                  pathM: path / 100, trustedPathM: trustedPath / 100, samples: 0, droppedSpans: tr.droppedSpans)
        if tr.judged > 0 && Double(tr.badCount) / Double(tr.judged) > c.maxBadFraction {
            rep.reason = L("liveRun.untrusted", "Positioning not trustworthy: {1} of {0} judged windows disagree", tr.judged, tr.badCount)
            return LiveRunSamples(name: name, samples: [], track: [], ble: ble, signs: signDist, report: rep)
        }
        if nTrusted < c.minTrustedWindows || trustedPath < c.minTrustedPathCm {
            rep.reason = L("liveRun.tooFewTrusted", "Too few trusted segments ({0} windows, {1} m)", nTrusted, String(format: "%.0f", trustedPath / 100))
            return LiveRunSamples(name: name, samples: [], track: [], ble: ble, signs: signDist, report: rep)
        }
        // Field features → positions
        let b = SurveyMapBuilder(widthCm: 1, heightCm: 1, crosses: [])
        var srep = SurveySessionReport(name: name)
        let feats = b.features(s, &srep)
        let poses = s.poses.sorted { $0.tMs < $1.tMs }
        var out: [(tMs: Int64, p: Point2, f: MagneticFeature)] = []
        for (t, f) in feats where ok(t) {
            guard let p = position(at: t, fixes: fixes, poses: poses, config: c) else { continue }
            guard let q = position(at: t - 500, fixes: fixes, poses: poses, config: c),
                  p.distance(to: q) / 0.5 >= c.minSpeedCmS else { continue }      // skip standing still
            out.append((t, p, f))
        }
        rep.samples = out.count
        rep.used = true
        return LiveRunSamples(name: name, samples: out, track: fixes.map { ($0.tMs, $0.p) }, ble: ble, signs: signDist, report: rep)
    }

}
