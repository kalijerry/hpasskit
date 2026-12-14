import Foundation

/// Map orientation (compass bearing of map "up"): estimated automatically from mapping sessions.
///
/// During surveys the phone is held facing forward, so the phone's compass direction ≈ direction of travel; the aligned track gives the direction of travel on the map at the same moment.
/// The difference is the bearing of map up. Take the circular median per session, then the median across sessions (sessions with a yawed track differ a lot and drop out naturally).
/// Measured at one venue: three normal sessions 313° / 319° / 323°, the yawed one 26°.
public enum MapBearingEstimator {
    /// heading.csv: t_ms,magnetic_deg,true_deg,… (true_deg is used)
    public static func loadHeadings(_ dir: URL) -> [(tMs: Int64, deg: Double)] {
        guard let t = try? String(contentsOf: dir.appendingPathComponent("heading.csv"), encoding: .utf8) else { return [] }
        return t.split(whereSeparator: \.isNewline).dropFirst().compactMap { l in
            let c = l.split(separator: ",")
            guard c.count >= 3, let t = Int64(c[0]), let d = Double(c[2]) else { return nil }
            return (t, d)
        }
    }

    /// One session: returns (bearing, median deviation, segment count); nil with too few valid segments
    public static func estimate(track: [(tMs: Int64, p: Point2)], headings: [(tMs: Int64, deg: Double)]) -> (deg: Double, devDeg: Double, n: Int)? {
        guard track.count > 20, !headings.isEmpty else { return nil }
        let hs = headings.sorted { $0.tMs < $1.tMs }
        var vals: [Double] = []
        var j = 0
        for k in stride(from: 10, to: track.count, by: 5) {
            let d = track[k].p - track[k - 10].p
            guard d.length > 80 else { continue }
            let t = track[k].tMs
            while j + 1 < hs.count && hs[j + 1].tMs <= t { j += 1 }
            let h = (j + 1 < hs.count && abs(hs[j + 1].tMs - t) < abs(hs[j].tMs - t)) ? hs[j + 1] : hs[j]
            guard abs(h.tMs - t) < 500 else { continue }
            let alpha = atan2(d.x, -d.y) * 180 / .pi
            vals.append(norm(h.deg - alpha))
        }
        guard vals.count >= 30 else { return nil }
        let m = circularMean(vals)
        let dev = vals.map { angDiff($0, m) }.sorted()
        return (m, dev[dev.count / 2], vals.count)
    }

    /// Estimates the "compass bearing of map +y" (= `FusionConfig.magneticDeclinationDeg`;
    /// in the App `MagMapStore.declinationDeg` = map-up bearing + 180) with the same inertial compass as App cold start: run the session through the inertial engine (compass on, declination 0)
    /// and take the circular mean of the difference between the dead-reckoned direction over every ~1 m and the aligned track's direction.
    ///
    /// The magnetometer is "raw − App-calibrated bias" (`bias`; this is how live positioning feeds the inertial engine when the App has a saved bias); returns nil without a bias.
    /// Room maps (offices, small shops) used to get no orientation (only estimated from heading.csv, and only for mall maps with aisles), so cold start could only guess heading over the full circle,
    /// and on flat-field straight stretches could not tell the two directions apart (Store A 2026-11-25: the estimate walked opposite to the real person).
    public static func estimateDeclination(session s: SurveySession, track: [(tMs: Int64, p: Point2)],
                                           bias: (Double, Double, Double)?) -> (deg: Double, devDeg: Double, n: Int)? {
        // Estimate only with an App-calibrated bias: without one (iOS calibration, Android calibrated values in public datasets) the compass is unreliable;
        // the Lab public ILC cold-start scenario got worse when using it for orientation (public/imu/cold-mag-radio 5.7 → 13.0 m)
        guard let bias, track.count > 20, !s.imu.isEmpty, !s.raw.isEmpty else { return nil }
        let f = FusionEngine.live(corridors: [], start: .zero, headingRad: nil, compass: true, declinationDeg: 0)
        let raw = s.raw.sorted { $0.tMs < $1.tMs }
        var out: [(tMs: Int64, p: Point2)] = []
        var j = 0
        for var x in s.imu.sorted(by: { $0.tMs < $1.tMs }) {
            while j + 1 < raw.count && raw[j + 1].tMs <= x.tMs { j += 1 }
            guard abs(raw[j].tMs - x.tMs) <= 30 else { continue }
            x.mx = raw[j].v.0 - bias.0; x.my = raw[j].v.1 - bias.1; x.mz = raw[j].v.2 - bias.2
            if let o = f.process(x) { out.append((o.tMs, o.position)) }
        }
        guard out.count > 20 else { return nil }
        func at(_ t: Int64) -> Point2? {
            var lo = 0, hi = out.count - 1
            guard t >= out[lo].tMs, t <= out[hi].tMs else { return nil }
            while hi - lo > 1 { let m = (lo + hi) / 2; if out[m].tMs <= t { lo = m } else { hi = m } }
            return out[lo].p
        }
        var vals: [Double] = []
        for k in stride(from: 10, to: track.count, by: 5) {
            let d = track[k].p - track[k - 10].p
            guard d.length > 80, let e1 = at(track[k].tMs), let e0 = at(track[k - 10].tMs) else { continue }
            let e = e1 - e0
            guard e.length > 50 else { continue }
            vals.append(norm((atan2(d.x, d.y) - atan2(e.x, e.y)) * 180 / .pi))
        }
        guard vals.count >= 30 else { return nil }
        let m = circularMean(vals)
        let dev = vals.map { angDiff($0, m) }.sorted()
        return (m, dev[dev.count / 2], vals.count)
    }

    /// Median deviation (°) accepted for sessions estimated with the inertial compass (`estimateDeclination`). Orientation is given only for venues where the compass is steady:
    /// Store A (2026-11-25) 6°, leave-one-out cold start with the compass 6.4 → 3.1 m; office 11–21° (orientations estimated per session differ by 37°),
    /// and with the compass some office cold starts got worse (2.5 → 3.4 m) with no overall change, so none is given. Measured only at these two venues; an empirical value
    public static let roomMaxDevDeg = 10.0

    /// Several sessions: among sessions with median deviation ≤ maxDevDeg, the circular mean of the group most consistent with the rest
    public static func combine(_ xs: [(deg: Double, devDeg: Double, n: Int)], maxDevDeg: Double = 12, agreeDeg: Double = 20) -> Double? {
        let good = xs.filter { $0.devDeg <= maxDevDeg }
        guard !good.isEmpty else { return nil }
        // Find the one with the most supporters, then average over its supporters
        let best = good.max { a, b in
            good.filter { angDiff($0.deg, a.deg) <= agreeDeg }.reduce(0) { $0 + $1.n } < good.filter { angDiff($0.deg, b.deg) <= agreeDeg }.reduce(0) { $0 + $1.n }
        }!
        let sup = good.filter { angDiff($0.deg, best.deg) <= agreeDeg }
        var sx = 0.0, cx = 0.0
        for s in sup { sx += Double(s.n) * sin(s.deg * .pi / 180); cx += Double(s.n) * cos(s.deg * .pi / 180) }
        return norm(atan2(sx, cx) * 180 / .pi)
    }

    static func norm(_ d: Double) -> Double { let r = d.truncatingRemainder(dividingBy: 360); return r < 0 ? r + 360 : r }
    static func angDiff(_ a: Double, _ b: Double) -> Double { abs(norm(a - b + 180) - 180) }
    static func circularMean(_ v: [Double]) -> Double {
        norm(atan2(v.reduce(0) { $0 + sin($1 * .pi / 180) }, v.reduce(0) { $0 + cos($1 * .pi / 180) }) * 180 / .pi)
    }
}
