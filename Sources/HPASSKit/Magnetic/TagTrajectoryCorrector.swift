import Foundation

/// Tag-anchored track correction (core of our own fusion): a venue has thousands of tags whose positions are all in the tag location table, i.e. as many free
/// absolute anchors. Pure-magnetic approaches can only align tracks through magnetic loop closures and crowdsourced tracks; we hear dozens of tags with known positions every few steps.
///
/// Method (factor graph / smoother, solved per coordinate axis):
/// - Unknowns: a translation correction Dₖ = (dx, dy) every knotMs, linearly interpolated between knots; corrected position = track position + D(t);
/// - Tag factors: each strong reading (≥ minRssi) asks "corrected position ≈ the shelf the tag is on", with σ growing as the signal weakens
///   (about 1.5 m at −60 dBm, about 5 m at −85 dBm); the shelf centre is 1–2 m from where the person stands, and readings from shelves on both sides cancel out;
/// - Smoothness factors: difference between neighbouring knots σ = smoothCm (ARKit drift is slow; jumps such as snapping to the wrong aisle are pulled back piece by piece);
/// - Prior: D ≈ 0, σ = priorCm (very weak; only keeps unobserved stretches from wandering);
/// - Cauchy robust weights with iteratively reweighted least squares (IRLS): tags with wrong table positions and reflected readings are down-weighted automatically.
/// Each axis is a tridiagonal linear system, milliseconds even for thousands of knots. Aisle snapping is applied again after correction (in SurveyMapBuilder).
public final class TagTrajectoryCorrector {
    public struct Stats: Codable {
        public var readings: Int
        /// Shelf label observations used
        public var signs: Int?
        public var knots: Int
        /// Before / after correction: median "person − tag" distance over strong readings (m)
        public var beforeMedianM: Double
        public var afterMedianM: Double
        /// Largest correction (m)
        public var maxShiftM: Double
    }

    public var knotMs: Int64 = 5000
    public var minRssi = -85.0
    public var smoothCm = 150.0
    public var priorCm = 2000.0
    public var cauchyCm = 300.0
    public var iterations = 10
    public var minReadings = 20

    public let tagPositions: [String: Point2]
    public init(tagPositions: [String: Point2]) { self.tagPositions = tagPositions }

    func sigma(_ rssi: Double) -> Double { min(max(150 + (-60 - rssi) * 14, 150), 500) }

    /// Shelf label observation: time + "region where the person should be" (given a point, returns the closest point in the region; see ShelfSigns.nearestValid)
    public struct SignObservation {
        public var tMs: Int64
        public var region: (Point2) -> Point2
        public init(tMs: Int64, region: @escaping (Point2) -> Point2) { self.tMs = tMs; self.region = region }
    }
    /// σ (cm) of label observations: the region already includes stance uncertainty, so it is tight
    public var signSigmaCm = 60.0

    /// Returns the correction function (time → translation) and statistics; nil (no correction) with too few strong readings.
    /// signs: shelf labels (read by the camera), far more certain than Bluetooth tags; one is worth dozens of Bluetooth readings.
    public func solve(track: [(tMs: Int64, p: Point2)], ble: [BLESample],
                      signs: [SignObservation] = []) -> (correction: (Int64) -> Point2, stats: Stats)? {
        guard track.count >= 2, let t0 = track.first?.tMs, let t1 = track.last?.tMs, t1 > t0 else { return nil }
        let times = track.map(\.tMs)
        func posAt(_ t: Int64) -> Point2? {
            var lo = 0, hi = times.count - 1
            guard t >= times[lo], t <= times[hi] else { return nil }
            while hi - lo > 1 { let m = (lo + hi) / 2; if times[m] <= t { lo = m } else { hi = m } }
            guard times[hi] - times[lo] <= 1000 else { return nil }
            let f = times[hi] > times[lo] ? Double(t - times[lo]) / Double(times[hi] - times[lo]) : 0
            let a = track[lo].p, b = track[hi].p
            return Point2(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f)
        }
        let K = Int((t1 - t0) / knotMs) + 2
        // Observation: knot index k, interpolation weight w (share belonging to k), track position, tag position, σ
        var obs: [(k: Int, w: Double, p: Point2, g: Point2, s: Double)] = []
        var regions: [Int: (Point2) -> Point2] = [:]          // label observations: each round takes the closest point in the region to the corrected position
        for b in ble where b.rssi >= minRssi {
            guard let g = tagPositions[b.id], let p = posAt(b.tMs) else { continue }
            let u = Double(b.tMs - t0) / Double(knotMs)
            let k = min(Int(u), K - 2)
            obs.append((k, 1 - (u - Double(k)), p, g, sigma(b.rssi)))
        }
        let bleCount = obs.count
        for sg in signs {
            guard let p = posAt(sg.tMs) else { continue }
            let u = Double(sg.tMs - t0) / Double(knotMs)
            let k = min(max(Int(u), 0), K - 2)
            regions[obs.count] = sg.region
            obs.append((k, 1 - (u - Double(k)), p, sg.region(p), signSigmaCm))
        }
        guard bleCount >= minReadings || obs.count - bleCount >= 2 else { return nil }

        var D = [[Double]](repeating: [Double](repeating: 0, count: K), count: 2)
        var rw = [Double](repeating: 1, count: obs.count)
        for _ in 0..<iterations {
            for (i, f) in regions {
                let o = obs[i]
                let q = Point2(o.p.x + o.w * D[0][o.k] + (1 - o.w) * D[0][o.k + 1], o.p.y + o.w * D[1][o.k] + (1 - o.w) * D[1][o.k + 1])
                obs[i].g = f(q)
            }
            for axis in 0..<2 {
                // Tridiagonal: a lower, b main, c upper
                var a = [Double](repeating: 0, count: K), bdiag = a, c = a, r = a
                for k in 0..<K { bdiag[k] += 1 / (priorCm * priorCm) }
                let ws = 1 / (smoothCm * smoothCm)
                for k in 1..<K { bdiag[k] += ws; bdiag[k - 1] += ws; a[k] -= ws; c[k - 1] -= ws }
                for (i, o) in obs.enumerated() {
                    let wt = rw[i] / (o.s * o.s)
                    let y = axis == 0 ? o.g.x - o.p.x : o.g.y - o.p.y
                    let w0 = o.w, w1 = 1 - o.w
                    bdiag[o.k] += wt * w0 * w0; bdiag[o.k + 1] += wt * w1 * w1
                    c[o.k] += wt * w0 * w1; a[o.k + 1] += wt * w0 * w1
                    r[o.k] += wt * w0 * y; r[o.k + 1] += wt * w1 * y
                }
                D[axis] = Self.thomas(a, bdiag, c, r)
            }
            // Robust weights (Cauchy, by 2D distance)
            for (i, o) in obs.enumerated() {
                let dx = o.p.x + o.w * D[0][o.k] + (1 - o.w) * D[0][o.k + 1] - o.g.x
                let dy = o.p.y + o.w * D[1][o.k] + (1 - o.w) * D[1][o.k + 1] - o.g.y
                let e = (dx * dx + dy * dy).squareRoot()
                rw[i] = 1 / (1 + (e / cauchyCm) * (e / cauchyCm))
            }
        }
        func med(_ x: [Double]) -> Double { let s = x.sorted(); return s[s.count / 2] }
        let bleObs = Array(obs.prefix(bleCount))
        let before = bleObs.isEmpty ? 0 : med(bleObs.map { $0.p.distance(to: $0.g) })
        let after = bleObs.isEmpty ? 0 : med(bleObs.map { o in
            Point2(o.p.x + o.w * D[0][o.k] + (1 - o.w) * D[0][o.k + 1], o.p.y + o.w * D[1][o.k] + (1 - o.w) * D[1][o.k + 1]).distance(to: o.g)
        })
        let maxShift = (0..<K).map { (D[0][$0] * D[0][$0] + D[1][$0] * D[1][$0]).squareRoot() }.max() ?? 0
        let knotMs = knotMs
        let dx = D[0], dy = D[1]
        let fn: (Int64) -> Point2 = { t in
            let u = min(max(Double(t - t0) / Double(knotMs), 0), Double(K - 1))
            let k = min(Int(u), K - 2), f = u - Double(k)
            return Point2(dx[k] * (1 - f) + dx[k + 1] * f, dy[k] * (1 - f) + dy[k + 1] * f)
        }
        return (fn, Stats(readings: bleCount, signs: obs.count - bleCount, knots: K, beforeMedianM: (before / 10).rounded() / 10,
                          afterMedianM: (after / 10).rounded() / 10, maxShiftM: (maxShift / 10).rounded() / 10))
    }

    /// Tridiagonal system (Thomas algorithm): a lower diagonal (a[0] unused), b main diagonal, c upper diagonal (c[n-1] unused)
    static func thomas(_ a: [Double], _ b: [Double], _ c: [Double], _ d: [Double]) -> [Double] {
        let n = b.count
        var cp = [Double](repeating: 0, count: n), dp = cp
        cp[0] = c[0] / b[0]; dp[0] = d[0] / b[0]
        for i in 1..<n {
            let m = b[i] - a[i] * cp[i - 1]
            cp[i] = i < n - 1 ? c[i] / m : 0
            dp[i] = (d[i] - a[i] * dp[i - 1]) / m
        }
        var x = dp
        for i in stride(from: n - 2, through: 0, by: -1) { x[i] = dp[i] - cp[i] * x[i + 1] }
        return x
    }
}
