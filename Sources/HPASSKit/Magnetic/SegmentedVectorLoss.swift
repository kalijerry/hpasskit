import Foundation

extension SegmentedVectorMatcher {
    struct Loss {
        let scoreUT: Double
        let biasUT: SIMD3<Double>
        let biasLimited: Bool
    }

    static func evaluate(path: Path, pose: Pose, correction: Correction, biasCapUT: Double,
                         field: (Point2) -> SIMD3<Double>?) -> Loss? {
        guard biasCapUT.isFinite, biasCapUT >= 0 else { return nil }

        var count = 0.0
        var mean = SIMD3<Double>.zero
        var variance = 0.0
        let covered = path.project(pose: pose, correction: correction) { position, observed in
            guard let expected = field(position) else { return false }
            let residual = observed - expected
            guard residual.x.isFinite, residual.y.isFinite, residual.z.isFinite else { return false }

            // Welford's update for population variance pooled across three axes.
            count += 1
            let delta = residual - mean
            mean += delta / count
            let increment = (delta / (3 * count)) * (residual - mean)
            variance = variance * ((count - 1) / count) + increment.x + increment.y + increment.z
            return variance.isFinite
        }
        guard covered, count > 0 else { return nil }

        var bias = SIMD3<Double>.zero
        var biasLimited = false
        if biasCapUT > 0 {
            bias = mean * 0.75
            let length = hypot(hypot(bias.x, bias.y), bias.z)
            guard length.isFinite else { return nil }
            biasLimited = length >= biasCapUT
            if length > biasCapUT {
                bias = (bias / length) * biasCapUT
            }
        }

        let remaining = mean - bias
        let error = (remaining / 3) * remaining
        let ridge = (bias / 9) * bias
        let yaw = correction.yawDeg / 10
        let stride = correction.scale / 0.15
        let meanSquaredError = variance + error.x + error.y + error.z
        let penalty = ridge.x + ridge.y + ridge.z + yaw * yaw + stride * stride
        let score = (meanSquaredError + penalty).squareRoot()
        guard score.isFinite else { return nil }
        return Loss(scoreUT: score, biasUT: bias, biasLimited: biasLimited)
    }
}
