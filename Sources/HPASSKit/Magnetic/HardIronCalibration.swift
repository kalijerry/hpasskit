import Foundation

/// "Figure-8" calibration: estimates the phone's own field (hard-iron bias) using the gyro attitude.
///
/// Idea (gyro-aided calibration, see Kok & Schön 2016, Rodríguez-Martínez & Troni 2024 MAGYC):
/// during the tens of seconds the phone turns in place, the Earth field is one vector w in the world frame; the phone's own bias b turns with the phone.
/// With an attitude R_k (device → world) that does not use the magnetometer, R_k (m_k − b) = w, i.e. w + R_k b = R_k m_k,
/// which is linear in the six unknowns (w, b) and solved by one least-squares fit. It needs far less rotation than a readings-only sphere fit
/// and no prior assumption about field strength; the residual also tells us whether the local field is disturbed (too close to metal / magnets).
///
/// Both conventions for the attitude matrix (device → world or the reverse) are solved and the one with the smaller residual is taken, so callers need not care.
public struct HardIronCalibration {
    public struct Target {
        /// The solved Earth field strength must lie in this range (µT). Typically 25–65; indoor steel structures shift it by tens
        public var fieldUT: ClosedRange<Double> = 25...75
        /// Upper limit of residual RMS (µT): larger means metal / magnets nearby, or the phone was walked while turning
        public var maxRmsUT = 6.0
        /// The raw reading span on every axis must be at least this multiple of the field strength (enough rotation)
        public var minSpanRatio = 0.8
        public var minSamples = 150
        /// Stable only when the latest solved biases differ by no more than this (µT)
        public var stableUT = 3.0
        public init() {}
    }

    public struct Result: Equatable {
        public let bias: [Double]
        public let fieldUT: Double
        public let rmsUT: Double
    }

    public enum Issue: Equatable {
        case needMoreRotation
        case noisy(rmsUT: Double)
        case fieldOutOfRange(fieldUT: Double)
    }

    public let target: Target
    public private(set) var result: Result?
    public private(set) var issue: Issue? = .needMoreRotation
    /// 0–1, for the UI progress bar
    public private(set) var progress: Double = 0
    public private(set) var sampleCount = 0
    /// Latest solution (available even before it qualifies), for the UI / logs
    public private(set) var latest: Result?

    private var samples: [(m: [Double], r: [[Double]])] = []
    private var lo = [Double](repeating: .infinity, count: 3)
    private var hi = [Double](repeating: -.infinity, count: 3)
    private var recent: [[Double]] = []

    public init(target: Target = Target()) { self.target = target }

    /// Feeds one sample: raw magnetometer (µT, device frame) and the attitude matrix at the same moment (3×3, row-major, reference frame without magnetometer).
    public mutating func add(raw m: (Double, Double, Double), rotation r: [[Double]]) {
        guard result == nil, samples.count < 6000, r.count == 3, r.allSatisfy({ $0.count == 3 }) else { return }
        let v = [m.0, m.1, m.2]
        samples.append((v, r))
        sampleCount = samples.count
        for k in 0..<3 { lo[k] = min(lo[k], v[k]); hi[k] = max(hi[k], v[k]) }
        if samples.count % 25 == 0 { solveAndJudge() }
    }

    public var minSpanUT: Double { (0..<3).map { hi[$0] - lo[$0] }.min() ?? 0 }

    private mutating func solveAndJudge() {
        let a = Self.solve(samples, transpose: false)
        let b = Self.solve(samples, transpose: true)
        let best: Result? = [a, b].compactMap { $0 }.min { $0.rmsUT < $1.rmsUT }
        latest = best
        let field = best?.fieldUT ?? 49
        let spanNeed = target.minSpanRatio * max(field, target.fieldUT.lowerBound)
        let spanProg = min(1, minSpanUT / spanNeed)
        let countProg = min(1, Double(samples.count) / Double(target.minSamples))
        progress = 0.8 * spanProg + 0.2 * countProg
        guard let r = best else { issue = .needMoreRotation; return }
        recent.append(r.bias)
        if recent.count > 3 { recent.removeFirst() }
        if spanProg < 1 || countProg < 1 { issue = .needMoreRotation; return }
        if r.rmsUT > target.maxRmsUT { issue = .noisy(rmsUT: r.rmsUT); progress = min(progress, 0.9); return }
        if !target.fieldUT.contains(r.fieldUT) { issue = .fieldOutOfRange(fieldUT: r.fieldUT); progress = min(progress, 0.9); return }
        var stable = recent.count >= 3
        for p in recent where Self.distance(p, r.bias) > target.stableUT { stable = false }
        if !stable { issue = .needMoreRotation; progress = min(progress, 0.95); return }
        issue = nil
        progress = 1
        result = r
    }

    static func transposed(_ m: [[Double]]) -> [[Double]] {
        var t = m
        for i in 0..<3 { for j in 0..<3 { t[i][j] = m[j][i] } }
        return t
    }

    static func distance(_ a: [Double], _ b: [Double]) -> Double {
        var s = 0.0
        for k in 0..<min(a.count, b.count) {
            let d = a[k] - b[k]
            s += d * d
        }
        return s.squareRoot()
    }

    /// Least-squares solution (w, b): three rows per sample  [I | R] (w; b) = R m. Returns bias, |w|, residual RMS.
    static func solve(_ s: [(m: [Double], r: [[Double]])], transpose: Bool) -> Result? {
        guard s.count >= 30 else { return nil }
        var ata = [[Double]](repeating: [Double](repeating: 0, count: 6), count: 6)
        var atb = [Double](repeating: 0, count: 6)
        for (m, r0) in s {
            let r = transpose ? transposed(r0) : r0
            for i in 0..<3 {
                var row = [Double](repeating: 0, count: 6)
                row[i] = 1
                for j in 0..<3 { row[3 + j] = r[i][j] }
                let y = r[i][0] * m[0] + r[i][1] * m[1] + r[i][2] * m[2]
                for p in 0..<6 {
                    atb[p] += row[p] * y
                    for q in 0..<6 { ata[p][q] += row[p] * row[q] }
                }
            }
        }
        guard let x = solveLinear(ata, atb) else { return nil }
        let w = Array(x[0..<3]), b = Array(x[3..<6])
        var se = 0.0
        for (m, r0) in s {
            let r = transpose ? transposed(r0) : r0
            let d = [m[0] - b[0], m[1] - b[1], m[2] - b[2]]
            for i in 0..<3 {
                let e = r[i][0] * d[0] + r[i][1] * d[1] + r[i][2] * d[2] - w[i]
                se += e * e
            }
        }
        let field = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).squareRoot()
        return Result(bias: b, fieldUT: field, rmsUT: (se / Double(s.count)).squareRoot())
    }

    /// n×n linear system (Gaussian elimination, partial pivoting). Returns nil when singular / ill-conditioned (too little rotation).
    static func solveLinear(_ a0: [[Double]], _ b0: [Double]) -> [Double]? {
        var a = a0, b = b0
        let n = b.count
        let scale = max(1, a.flatMap { $0 }.map { abs($0) }.max() ?? 0)
        for col in 0..<n {
            var piv = col
            for r in col..<n where abs(a[r][col]) > abs(a[piv][col]) { piv = r }
            guard abs(a[piv][col]) > 1e-6 * scale else { return nil }
            if piv != col { a.swapAt(piv, col); b.swapAt(piv, col) }
            for r in 0..<n where r != col {
                let f = a[r][col] / a[col][col]
                if f == 0 { continue }
                for c in col..<n { a[r][c] -= f * a[col][c] }
                b[r] -= f * b[col]
            }
        }
        return (0..<n).map { b[$0] / a[$0][$0] }
    }
}

/// Quick check when the App opens: subtract the saved bias from raw readings; the median |B| should look like the Earth field (15–90 µT indoors).
/// A changed bias (magnetic accessory added, phone magnetized) is usually off by hundreds of µT and obvious at a glance.
public enum HardIronCheck {
    public static let plausibleUT: ClosedRange<Double> = 15...90
    public static let minSamples = 30

    /// nil = not enough samples; otherwise the median of |raw − bias|
    public static func medianField(raw: [(Double, Double, Double)], bias: [Double]) -> Double? {
        guard raw.count >= minSamples, bias.count == 3 else { return nil }
        let t = raw.map { v -> Double in
            let d = (v.0 - bias[0], v.1 - bias[1], v.2 - bias[2])
            return (d.0 * d.0 + d.1 * d.1 + d.2 * d.2).squareRoot()
        }.sorted()
        return t[t.count / 2]
    }

    /// true = the bias has most likely changed; recalibrate
    public static func shifted(raw: [(Double, Double, Double)], bias: [Double]) -> Bool? {
        medianField(raw: raw, bias: bias).map { !plausibleUT.contains($0) }
    }
}
