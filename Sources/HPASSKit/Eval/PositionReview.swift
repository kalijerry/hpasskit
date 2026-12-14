import Foundation

/// Visual review: error of hybrid magnetic positioning with visual positioning as ground truth.
///
/// Truth comes from the same phone's ARKit: started with a visual feature map, once it recognizes the room and the pose is stable, the camera position via the
/// "ARKit → map" transform saved at room-scan time is the absolute map position (centimetre level). During review the visual position is **not fed** to positioning; it is only the referee.
/// Sampling is throttled by the caller (5 Hz in the App); this only accumulates and summarizes, with the same definitions as the review summary in tools/collection_eval.py.
public struct PositionReviewStats: Equatable {
    /// Error (cm) of each sample that has both truth and a position estimate
    public private(set) var errorsCm: [Double] = []
    /// Errors while positioning considered itself confident (converged)
    public private(set) var convergedErrorsCm: [Double] = []
    /// Number of samples with truth (including those where positioning has no estimate yet)
    public private(set) var truthSamples = 0
    public private(set) var firstTruthMs: Int64?
    public private(set) var lastTruthMs: Int64?
    /// Start time of the first run where the error stays within 2 m for `settleMs`
    public private(set) var settledAtMs: Int64?
    /// Error of the last sample (nil without an estimate)
    public private(set) var lastErrorCm: Double?
    private var within2Since: Int64?

    public static let settleCm = 200.0
    public static let settleMs: Int64 = 3000

    public init() {}

    /// Adds a sample and returns the error at this moment (nil without an estimate).
    @discardableResult
    public mutating func add(tMs: Int64, truth: Point2, estimate: Point2?, converged: Bool) -> Double? {
        truthSamples += 1
        if firstTruthMs == nil { firstTruthMs = tMs }
        lastTruthMs = tMs
        guard let e = estimate else {
            lastErrorCm = nil
            within2Since = nil
            return nil
        }
        let err = truth.distance(to: e)
        errorsCm.append(err)
        if converged { convergedErrorsCm.append(err) }
        lastErrorCm = err
        if err <= Self.settleCm {
            let since = within2Since ?? tMs
            within2Since = since
            if settledAtMs == nil, tMs - since >= Self.settleMs { settledAtMs = since }
        } else {
            within2Since = nil
        }
        return err
    }

    public var count: Int { errorsCm.count }
    public var medianCm: Double? { Self.percentile(errorsCm, 0.5) }
    public var p90Cm: Double? { Self.percentile(errorsCm, 0.9) }
    public var maxCm: Double? { errorsCm.max() }
    public var convergedMedianCm: Double? { Self.percentile(convergedErrorsCm, 0.5) }
    /// Fraction of moments with truth where positioning has an estimate
    public var estimateShare: Double? { truthSamples > 0 ? Double(errorsCm.count) / Double(truthSamples) : nil }
    public func withinShare(_ cm: Double) -> Double? {
        errorsCm.isEmpty ? nil : Double(errorsCm.filter { $0 <= cm }.count) / Double(errorsCm.count)
    }
    /// Seconds from the first truth to the error settling within 2 m (nil if it never settled)
    public var secondsToSettle: Double? {
        guard let a = firstTruthMs, let b = settledAtMs else { return nil }
        return Double(b - a) / 1000
    }

    /// Summary written to meta.json (metres / fractions); key names match the review_* fields of collection_eval.py
    public func summary() -> [String: Any] {
        var d: [String: Any] = ["samples": count, "truth_samples": truthSamples]
        func m(_ v: Double?) -> Double? { v.map { ($0 / 100 * 100).rounded() / 100 } }
        func r(_ v: Double?) -> Double? { v.map { ($0 * 100).rounded() / 100 } }
        if let v = m(medianCm) { d["err_median_m"] = v }
        if let v = m(p90Cm) { d["err_p90_m"] = v }
        if let v = m(maxCm) { d["err_max_m"] = v }
        if let v = m(convergedMedianCm) { d["err_converged_median_m"] = v }
        if let v = r(withinShare(100)) { d["within_1m"] = v }
        if let v = r(withinShare(200)) { d["within_2m"] = v }
        if let v = r(estimateShare) { d["estimate_share"] = v }
        if let v = secondsToSettle { d["settle_s"] = (v * 10).rounded() / 10 }
        return d
    }

    /// Linearly interpolated percentile (same as pct in collection_eval.py and the numpy default)
    public static func percentile(_ xs: [Double], _ p: Double) -> Double? {
        guard !xs.isEmpty else { return nil }
        let s = xs.sorted()
        let k = Double(s.count - 1) * min(max(p, 0), 1)
        let lo = Int(k.rounded(.down))
        let hi = min(lo + 1, s.count - 1)
        return s[lo] + (s[hi] - s[lo]) * (k - Double(lo))
    }
}
