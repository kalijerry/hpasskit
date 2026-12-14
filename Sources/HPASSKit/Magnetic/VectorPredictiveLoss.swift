import Foundation

/// Effective three-axis RMS for a mixture of fixed motion hypotheses.
enum VectorPredictiveLoss {
    /// Rows hold squared residual sums over the three axes at each future sample.
    /// The full result is followed by the results from omitting each sample in order.
    static func scores(energy: [[Double]], prior: [Double], sigmaUT: Double = 3) -> [Double]? {
        guard (1...9).contains(energy.count), prior.count == energy.count,
              let sampleCount = energy.first?.count, (1...12).contains(sampleCount),
              energy.allSatisfy({ $0.count == sampleCount && $0.allSatisfy { $0.isFinite && $0 >= 0 } }),
              prior.allSatisfy({ $0.isFinite && $0 >= 0 }), sigmaUT.isFinite, sigmaUT > 0 else { return nil }
        let totalPrior = prior.reduce(0, +)
        let thermalScale = 2 * sigmaUT * sigmaUT
        guard totalPrior.isFinite, totalPrior > 0, thermalScale.isFinite, thermalScale > 0 else { return nil }

        let active = prior.indices.filter { prior[$0] > 0 }
        let logPriors = active.map { log(prior[$0]) }
        guard let peakPrior = logPriors.max() else { return nil }
        let logWeights = logPriors.map { $0 - peakPrior }
        let logMass = logSumExp(logWeights)
        let weights = logWeights.map { exp($0 - logMass) }

        func score(omitting omitted: Int?) -> Double? {
            var totals: [Double] = []
            for branch in energy.indices {
                // Sum each subset directly to retain small observations when a spike is omitted.
                var total = 0.0
                for sample in energy[branch].indices where sample != omitted {
                    total += energy[branch][sample]
                }
                guard total.isFinite else { return nil }
                if prior[branch] > 0 { totals.append(total) }
            }
            guard let minimum = totals.min() else { return nil }
            let scaled = totals.map { ($0 - minimum) / thermalScale }
            guard scaled.allSatisfy(\.isFinite) else { return nil }

            // Shift the cost before marginalizing. One branch explains the entire subset.
            let lostMass = zip(weights, scaled).reduce(0.0) { sum, pair in
                sum - pair.0 * expm1(-pair.1)
            }
            let logLoss: Double
            if lostMass <= 0.5 {
                // Accurate when the normalized likelihood is close to one.
                logLoss = -log1p(-lostMass)
            } else {
                let terms = zip(logWeights, scaled).map { $0.0 - $0.1 }
                guard terms.allSatisfy(\.isFinite) else { return nil }
                logLoss = logMass - logSumExp(terms)
            }
            let effectiveEnergy = minimum + thermalScale * logLoss
            guard effectiveEnergy.isFinite, effectiveEnergy >= 0 else { return nil }
            let retained = omitted == nil ? sampleCount : sampleCount - 1
            return effectiveEnergy.squareRoot() / (3 * Double(retained)).squareRoot()
        }

        guard let full = score(omitting: nil) else { return nil }
        var result = [full]
        if sampleCount > 1 {
            for sample in 0..<sampleCount {
                guard let reduced = score(omitting: sample) else { return nil }
                result.append(reduced)
            }
        }
        return result
    }

    private static func logSumExp(_ terms: [Double]) -> Double {
        guard let peak = terms.max() else { return -.infinity }
        return peak + log(terms.reduce(0) { $0 + exp($1 - peak) })
    }
}
