import Foundation

/// One component of the per-particle offset magnetic likelihood (`MagneticConfig.particleOffsetFilter`). Shared by the filter and map calibration (`TrackingCalibration`),
/// so the calibration measures exactly the likelihood the filter uses.
///
/// Model: residual r = reading − map = offset b + white noise, with b a random walk along the path. `priorVar` = predicted offset variance P + q,
/// innovation ν = r − b̂, variance S = P + q + R + cell variance; returns t4(ν² / S) (ν = 4, before feature weight / temperature),
/// and updates b̂ in place with the Kalman gain (|ν| clipped to 3σ: an outlier reading pulls the offset by 3σ at most).
enum ParticleOffsetModel {
    @inline(__always)
    static func component(residual r: Double, offset b: inout Double, priorVar pm: Double, whiteVar wv: Double,
                          cellSigma s: Double) -> Double {
        let sv = pm + wv + s * s
        let v = r - b
        let c = 3 * sv.squareRoot()
        b += pm / sv * min(max(v, -c), c)
        return -2.5 * log(1 + v * v / sv / 4)
    }

    /// Kalman update of the shared variance (white noise R only, without per-cell variances)
    @inline(__always)
    static func posterior(priorVar pm: Double, whiteVar wv: Double) -> Double { pm * wv / (pm + wv) }
}

/// Map-level calibration of the magnetic tracking likelihood: the temperature the "per-particle offset" likelihood should be divided by on this map (`MagneticFieldMap.trackingTemperature`).
///
/// Why calibrate per map: the same likelihood differs in trustworthiness by tens of times between maps. Measured (tools/bench/mag_info.py, readings at reference positions vs the map):
/// on a small synthetic venue (map = true field), shifting the true path by 1 m gives a log likelihood ratio of a dozen-odd nats per 8 m on average, almost never reversed;
/// on a public mall (truth linearly interpolated between sparse landmarks) and our own store, shifting 0.5–3 m barely changes the residual (no metre-level information); our own office is in between.
/// A fixed temperature either throws information away on good maps (the old tracking profile used about one percent of it on the synthetic venue) or gets misled by noise on bad maps (the public mall got worse).
///
/// What is calibrated (consistency of "variance / mean" under a misspecified model, a Godambe-style magnitude correction): a held-out session gives one reading every 50 cm along its own reference track,
/// compared with a map built from the other sessions; reference path vs path shifted by d (d = 0.5 / 1 / 2 m, four directions), in 8 m windows (sliding every 2 m),
/// computing the log likelihood ratio LLR (same likelihood as the filter, without temperature). When the model is right (Gaussian approximation for small differences) Var(LLR) = 2 × mean;
/// a much larger measured variance means the likelihood is overconfident, T*_d = Var / (2 · mean), taking the largest over d (the particle cloud holds hypotheses at all distances; discount by the hardest).
/// The mean uses a one-sided 95% lower bound (standard error from 32 m batches; windows within a batch are highly correlated): on maps without metre-level information the mean ≈ 0,
/// and a slightly positive mean by chance would give a small temperature (e.g. public mall: mean 0.02 nat with standard error 0.04 allows T anywhere from 8 to infinity); the lower bound keeps it stable.
/// Lower bound ≤ 0 (reference path not clearly better than shifted) or too few windows → not calibrated (nil).
public enum TrackingCalibration {
    public struct Sample {
        public var feature: MagneticFeature
        public var reference: Point2
        public init(feature: MagneticFeature, reference: Point2) {
            self.feature = feature
            self.reference = reference
        }
    }

    public struct Result: Codable {
        /// Calibrated temperature (≥ 1)
        public var temperature: Double
        /// Per shift distance: window count, mean LLR, temperature needed for that distance
        public var perDistance: [Distance]
        public struct Distance: Codable {
            public var distanceCm: Double
            public var windows: Int
            public var meanLLR: Double
            /// One-sided 95% lower bound of the mean LLR (the temperature uses it)
            public var meanLLRLower: Double
            public var temperature: Double
        }
    }

    /// Shift distances (cm)
    public static let displacementsCm: [Double] = [50, 100, 200]
    /// Window length (updates, 50 cm each) and sliding step; this many updates at the start of each sequence are skipped (offset estimate still converging)
    public static let windowUpdates = 16
    public static let windowStride = 4
    public static let burnInUpdates = 20
    /// At least this many windows per shift distance are needed to calibrate
    public static let minWindows = 40
    /// For the standard error of the mean LLR, batches of this many updates (32 m, much longer than the 6 m residual correlation length) are treated as independent
    public static let batchUpdates = 64
    /// A calibrated temperature above this: the map carries almost no usable information for tracking (less than a tenth of nominal per update), and tracking keeps the original likelihood
    /// (Lab: on the public mall / our office the particle-offset likelihood at temperatures 12–34 is about the same as the original; see docs/benchmark.md)
    public static let maxTemperature: Double = 10

    /// One fold: map built from the other sessions + sequences of the held-out session
    public struct Fold {
        /// Map excluding the sessions these sequences come from
        public var field: MagneticFieldMap
        /// (reading, reference position) of the held-out session every `MagneticConfig.updateDistanceCm` along the reference track
        public var sequences: [[Sample]]
        public init(field: MagneticFieldMap, sequences: [[Sample]]) {
            self.field = field
            self.sequences = sequences
        }
    }

    /// - Parameters:
    ///   - folds: cross-validation folds (windows pooled for statistics)
    ///   - config: its feature weights and `particleOffsetWalkVarUT2` / `particleOffsetWhiteVarUT2` are used (same as the tracking profile)
    public static func calibrate(folds: [Fold], config: MagneticConfig = .tracking(odometry: .pdr)) -> Result? {
        let w = config.featureWeights
        let q = max(config.particleOffsetWalkVarUT2, 0), wv = max(config.particleOffsetWhiteVarUT2, 1e-6)
        // Per-update log likelihood of one path (nil where the map has no data)
        func logLik(_ field: MagneticFieldMap, _ seq: [Sample], shift: Point2) -> [Double?] {
            var b: (Double, Double, Double)?
            var p = (0.0, 0.0, 0.0)
            var out = [Double?](repeating: nil, count: seq.count)
            for (k, s) in seq.enumerated() {
                guard let m = field.sample(at: s.reference + shift) else { continue }
                let r0 = s.feature.total - m.mean.total, r1 = s.feature.vertical - m.mean.vertical
                let r2 = s.feature.horizontal - m.mean.horizontal
                guard var o = b else { b = (r0, r1, r2); p = (wv, wv, wv); out[k] = 0; continue }
                let pm = (p.0 + q, p.1 + q, p.2 + q)
                out[k] = w.0 * ParticleOffsetModel.component(residual: r0, offset: &o.0, priorVar: pm.0, whiteVar: wv, cellSigma: m.sigma.total)
                    + w.1 * ParticleOffsetModel.component(residual: r1, offset: &o.1, priorVar: pm.1, whiteVar: wv, cellSigma: m.sigma.vertical)
                    + w.2 * ParticleOffsetModel.component(residual: r2, offset: &o.2, priorVar: pm.2, whiteVar: wv, cellSigma: m.sigma.horizontal)
                b = o
                p = (ParticleOffsetModel.posterior(priorVar: pm.0, whiteVar: wv), ParticleOffsetModel.posterior(priorVar: pm.1, whiteVar: wv),
                     ParticleOffsetModel.posterior(priorVar: pm.2, whiteVar: wv))
            }
            return out
        }
        let runs = folds.flatMap { f in f.sequences.filter { $0.count >= burnInUpdates + windowUpdates }.map { (f.field, $0) } }
        let bases = runs.map { logLik($0.0, $0.1, shift: .zero) }
        var per: [Result.Distance] = []
        var worst = 1.0
        for d in displacementsCm {
            var llr: [Double] = []
            var batch: [Int] = []          // batch of each window (sequence × 32 m piece; the four directions share a batch)
            for (ri, ((field, seq), base)) in zip(runs, bases).enumerated() {
                for a in 0..<4 {
                    let ang = Double(a) * Double.pi / 2
                    let alt = logLik(field, seq, shift: Point2(d * cos(ang), d * sin(ang)))
                    var s0 = burnInUpdates
                    while s0 + windowUpdates <= seq.count {
                        var x = 0.0, ok = true
                        for k in s0..<(s0 + windowUpdates) {
                            guard let u = base[k], let v = alt[k] else { ok = false; break }
                            x += u - v
                        }
                        if ok { llr.append(x); batch.append(ri * 1_000_000 + s0 / batchUpdates) }
                        s0 += windowStride
                    }
                }
            }
            guard llr.count >= minWindows else { return nil }
            let n = Double(llr.count)
            let mean = llr.reduce(0, +) / n
            let v = llr.reduce(0) { $0 + ($1 - mean) * ($1 - mean) } / n
            // Batched standard error: Var(mean) = Σ_batch (batch sum − batch count × mean)² / N² × C / (C − 1)
            var dev: [Int: Double] = [:]
            for (x, b) in zip(llr, batch) { dev[b, default: 0] += x - mean }
            let c = Double(dev.count)
            guard c >= 2 else { return nil }
            let se = (dev.values.reduce(0) { $0 + $1 * $1 } / (n * n) * c / (c - 1)).squareRoot()
            let lower = mean - 1.645 * se
            guard lower > 0 else { return nil }
            let t = max(v / (2 * lower), 1)
            per.append(.init(distanceCm: d, windows: llr.count, meanLLR: mean, meanLLRLower: lower, temperature: t))
            worst = max(worst, t)
        }
        return Result(temperature: worst, perDistance: per)
    }
}
