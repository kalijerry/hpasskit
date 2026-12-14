import Foundation

/// Fit result of the cross-device linear RSSI correction. `rssi_db ≈ scale * rssi_device + offset`
public struct RSSICalibration {
    public var scale: Double
    public var offset: Double
    /// Consistency score at the best parameters (larger is better; here the mean per-shelf log likelihood, ≤0)
    public var score: Double
    /// The same metric without correction (scale=1, offset=0), to judge whether correction helps at all
    public var scoreBefore: Double
    /// Number of time windows used in the fit
    public var samples: Int
    /// Offset-score curve at the best scale, ready to plot to see whether there is a clear optimum
    public var curve: [(offset: Double, score: Double)]

    public init(scale: Double, offset: Double, score: Double, scoreBefore: Double,
                samples: Int, curve: [(offset: Double, score: Double)]) {
        self.scale = scale
        self.offset = offset
        self.score = score
        self.scoreBefore = scoreBefore
        self.samples = samples
        self.curve = curve
    }
}

/// Fits (scale, offset) from data recorded with a new device model without re-collecting the fingerprint database.
///
/// Method: grid search maximizing "mean consistency of corrected readings with the fingerprint database ranges".
/// Consistency uses the same truncated Gaussian log likelihood as positioning, but **with the miss / surprise penalties off**:
/// those penalties do not depend on offset (whether a shelf is seen does not depend on a linear transform); they only add constants to the objective
/// and lower the whole curve, making it harder to judge whether the optimum is significant.
/// The z truncation is also widened to 6σ; otherwise large-offset regions saturate into a plateau and the gradient vanishes.
///
/// One key simplification: aggregation (mean per tag → max per shelf) commutes with positive affine transforms,
/// so we aggregate once at (1,0) and then apply scale/offset to the aggregated values, exactly equivalent to re-aggregating each time.
public enum RSSICalibrator {

    // Search grid
    private static let offsetMin = -25.0
    private static let offsetMax = 25.0
    private static let offsetStep = 0.25
    private static let scaleMin = 0.85
    private static let scaleMax = 1.15
    private static let scaleStep = 0.01

    private static var params: FPScoreParams {
        FPScoreParams(sigmaFloor: 3.0, maxZ: 6.0, evidenceCap: 1.0, usePenalties: false)
    }

    /// One unit in the fit: the aggregated observation of one time window + an optional known point.
    private struct Unit {
        var obs: [FPObservation]
        /// Index of the known point in the index; nil means unknown (blind calibration)
        var truth: Int?
    }

    // MARK: Known points

    /// Data recorded standing still on known fingerprint points (pointId → readings).
    public static func fit(readingsByPoint: [String: [BLEReading]], points: [FingerprintPoint],
                           tagToShelf: [String: String], fitScale: Bool = false) -> RSSICalibration {
        let index = FPPointIndex(points: points, tagToShelf: tagToShelf, missExpectThreshold: -80)
        var units: [Unit] = []
        for pid in readingsByPoint.keys.sorted() {
            guard let i = index.idToIndex[pid], let rs = readingsByPoint[pid] else { continue }
            for w in splitWindows(rs, windowMs: 1500) {
                let agg = index.aggregate(w, scale: 1.0, offset: 0.0, minRSSI: -115)
                if agg.observations.isEmpty { continue }
                units.append(Unit(obs: agg.observations, truth: i))
            }
        }
        return search(units: units, index: index, fitScale: fitScale)
    }

    // MARK: Blind calibration

    /// Recorded while walking at unknown positions: each time window takes the consistency of its "best matching point", then averaged over windows.
    /// This is the profile likelihood approach (maximizing over the unknown position as a per-window nuisance parameter);
    /// it assumes the walked area really is covered by the fingerprint database.
    public static func fitBlind(readings: [BLEReading], points: [FingerprintPoint],
                                tagToShelf: [String: String], windowMs: Int64 = 1500) -> RSSICalibration {
        let index = FPPointIndex(points: points, tagToShelf: tagToShelf, missExpectThreshold: -80)
        var units: [Unit] = []
        for w in splitWindows(readings, windowMs: Swift.max(windowMs, 200)) {
            let agg = index.aggregate(w, scale: 1.0, offset: 0.0, minRSSI: -115)
            if agg.observations.isEmpty { continue }
            units.append(Unit(obs: agg.observations, truth: nil))
        }
        return search(units: units, index: index, fitScale: false)
    }

    // MARK: - Internals

    private static func splitWindows(_ readings: [BLEReading], windowMs: Int64) -> [[BLEReading]] {
        guard !readings.isEmpty else { return [] }
        let sorted = readings.sorted { $0.tMs < $1.tMs }
        guard let t0 = sorted.first?.tMs else { return [] }
        var out: [[BLEReading]] = []
        var cur: [BLEReading] = []
        var bucket: Int64 = 0
        for r in sorted {
            let b = (r.tMs - t0) / windowMs
            if b != bucket && !cur.isEmpty {
                out.append(cur)
                cur = []
            }
            bucket = b
            cur.append(r)
        }
        if !cur.isEmpty { out.append(cur) }
        return out
    }

    /// Mean consistency over all units for a given (scale, offset).
    private static func evaluate(_ units: [Unit], _ index: FPPointIndex,
                                 scale: Double, offset: Double) -> Double {
        guard !units.isEmpty, index.count > 0 else { return 0 }
        let p = params
        let worst = -0.5 * p.maxZ * p.maxZ
        var total = 0.0
        for u in units {
            var obs = u.obs
            for i in 0..<obs.count { obs[i].rssi = scale * obs[i].rssi + offset }
            if let t = u.truth {
                let r = index.logLikelihood(obs, at: t, params: p)
                total += r.matched > 0 ? r.normalized : worst
            } else {
                var best = worst
                for j in 0..<index.count {
                    let r = index.logLikelihood(obs, at: j, params: p)
                    if r.matched > 0 && r.normalized > best { best = r.normalized }
                }
                total += best
            }
        }
        return total / Double(units.count)
    }

    private static func search(units: [Unit], index: FPPointIndex, fitScale: Bool) -> RSSICalibration {
        guard !units.isEmpty else {
            return RSSICalibration(scale: 1, offset: 0, score: 0, scoreBefore: 0, samples: 0, curve: [])
        }
        let before = evaluate(units, index, scale: 1.0, offset: 0.0)

        var scales: [Double] = [1.0]
        if fitScale {
            scales = []
            var s = scaleMin
            while s <= scaleMax + 1e-9 {
                scales.append((s * 1000).rounded() / 1000)
                s += scaleStep
            }
        }
        var offsets: [Double] = []
        var o = offsetMin
        while o <= offsetMax + 1e-9 {
            offsets.append((o * 100).rounded() / 100)
            o += offsetStep
        }

        var bestScale = 1.0
        var bestOffset = 0.0
        var bestScore = -Double.greatestFiniteMagnitude
        for s in scales {
            for off in offsets {
                let v = evaluate(units, index, scale: s, offset: off)
                if v > bestScore {
                    bestScore = v
                    bestScale = s
                    bestOffset = off
                }
            }
        }

        // Only plot the slice at the best scale
        var curve: [(offset: Double, score: Double)] = []
        curve.reserveCapacity(offsets.count)
        for off in offsets {
            curve.append((offset: off, score: evaluate(units, index, scale: bestScale, offset: off)))
        }

        return RSSICalibration(scale: bestScale, offset: bestOffset,
                               score: bestScore == -Double.greatestFiniteMagnitude ? before : bestScore,
                               scoreBefore: before, samples: units.count, curve: curve)
    }
}
