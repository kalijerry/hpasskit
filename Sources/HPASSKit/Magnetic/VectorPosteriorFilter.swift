import Foundation

/// Numerical update for local position, heading, stride scale, and three-axis magnetic bias.
/// The caller owns the input clocks, geometric connectors, and authority to display an estimate.
struct VectorPosteriorFilter {
    typealias Pose = SegmentedVectorMatcher.Pose

    struct Update {
        let point: Point2
        let magneticSupport: Bool
        let anchorSupport: Bool
    }

    private static let dimension = 7
    private static let count = 384
    private static let positionVarianceLimit = 150.0 * 150.0
    private static let magneticEnergyLimit = 3.0 * 6.0 * 6.0
    private static let magneticLossScale = 4.0 * 2.2 * 2.2
    static let lattice = VectorPosteriorFilter.makeLattice()

    /// State order is x, y, yaw in degrees, stride scale, and map-frame bias.
    private(set) var mean: [Double]
    /// The row-major 7-by-7 covariance shares the same state order.
    private(set) var covariance: [Double]

    init(anchor: Pose) {
        mean = [anchor.endpoint.x, anchor.endpoint.y, anchor.yawDeg, anchor.scale, 0, 0, 0]
        let sd = [76.0, 76.0, 14.0, 0.14, 2.0, 2.0, 2.0]
        let dimension = Self.dimension
        covariance = [Double](repeating: 0, count: dimension * dimension)
        for i in sd.indices {
            covariance[i * dimension + i] = sd[i] * sd[i]
        }
    }

    mutating func advance(
        delta: Point2,
        turnDeg: Double,
        sample: SIMD3<Double>?,
        anchor: Pose?,
        field: (Point2) -> SIMD3<Double>?,
        walkable: (Point2) -> Bool
    ) -> Update? {
        let distance = delta.length
        guard distance.isFinite, turnDeg.isFinite, mean.allSatisfy(\.isFinite),
              anchor?.isValid ?? true, sample.map(Self.isFinite) ?? true else { return nil }

        let dimension = Self.dimension
        let count = Self.count
        // The PDR displacement already contains the bend. Only its yaw uncertainty grows.
        let sd = [17.0, 17.0, 3.0 + 0.13 * abs(turnDeg), 0.03, 0.13, 0.13, 0.13]
        let distanceFactor = max(0.08, distance / 30.0)
        var spread = covariance
        for i in 0..<dimension {
            spread[i * dimension + i] += sd[i] * sd[i] * distanceFactor
        }
        guard let factor = Self.cholesky(spread) else { return nil }

        var particles = [Double](repeating: 0, count: count * dimension)
        var moves = [Point2](repeating: .zero, count: count)
        var weights = [Double](repeating: 0, count: count)
        var magneticMatches = 0
        var anchorMatches = 0
        var mass = 0.0

        for (i, quantiles) in Self.lattice.enumerated() {
            let offset = i * dimension
            for row in 0..<dimension {
                var correction = 0.0
                let start = row * dimension
                for column in 0...row {
                    correction += factor[start + column] * quantiles[column]
                }
                particles[offset + row] = mean[row] + correction
            }
            guard (0..<dimension).allSatisfy({ particles[offset + $0].isFinite }) else { return nil }

            let scale = min(1.5, max(0.5, 0.98 * particles[offset + 3] + 0.02))
            particles[offset + 3] = scale
            let yaw = particles[offset + 2] * (Double.pi / 180.0)
            let c = cos(yaw)
            let s = sin(yaw)
            let move = Point2(scale * (c * delta.x - s * delta.y),
                              scale * (s * delta.x + c * delta.y))
            let point = Point2(particles[offset] + move.x, particles[offset + 1] + move.y)
            guard point.x.isFinite, point.y.isFinite else { return nil }
            moves[i] = move
            particles[offset] = point.x
            particles[offset + 1] = point.y

            guard walkable(point) else { continue }
            var loss = 0.0
            if let anchor {
                let dx = (point.x - anchor.endpoint.x) / 90.0
                let dy = (point.y - anchor.endpoint.y) / 90.0
                let headingGap = particles[offset + 2] - anchor.yawDeg
                let heading = headingGap.remainder(dividingBy: 360.0) / 25.0
                let stride = (scale - anchor.scale) / 0.23
                let deviation = dx * dx + dy * dy + heading * heading + stride * stride
                guard !deviation.isNaN else { return nil }
                if deviation < 5.0 {
                    anchorMatches += 1
                }
                loss += 0.4 * min(5.0, 0.5 * deviation)
            }

            if let sample {
                // Missing survey or a non-finite map cell has the maximum magnetic loss.
                var magneticLoss = 5.0
                if let mapped = field(point), Self.isFinite(mapped) {
                    let bx = c * sample.x - s * sample.y - mapped.x - particles[offset + 4]
                    let by = s * sample.x + c * sample.y - mapped.y - particles[offset + 5]
                    let bz = sample.z - mapped.z - particles[offset + 6]
                    let residual = bx * bx + by * by + bz * bz
                    if residual.isFinite {
                        magneticLoss = min(5.0, 3.0 * log1p(residual / Self.magneticLossScale))
                        if residual < Self.magneticEnergyLimit {
                            magneticMatches += 1
                        }
                    }
                }
                loss += magneticLoss
            }
            let weight = exp(-loss)
            weights[i] = weight
            mass += weight
        }
        guard mass > 0, mass.isFinite else { return nil }

        var nextMean = [Double](repeating: 0, count: dimension)
        var averageMove = Point2.zero
        for i in 0..<count where weights[i] > 0 {
            let weight = weights[i] / mass
            weights[i] = weight
            let offset = i * dimension
            for row in 0..<dimension {
                nextMean[row] += weight * particles[offset + row]
            }
            averageMove = averageMove + moves[i] * weight
        }

        var lead = averageMove * 0.4
        lead = lead * min(1.0, 22.0 / max(1.0, lead.length))
        let displayPoint = Point2(nextMean[0], nextMean[1]) + lead
        var variance = 0.0
        var nextCovariance = [Double](repeating: 0, count: dimension * dimension)
        var centered = [Double](repeating: 0, count: dimension)
        for i in 0..<count where weights[i] > 0 {
            let offset = i * dimension
            let weight = weights[i]
            for row in 0..<dimension {
                centered[row] = particles[offset + row] - nextMean[row]
            }
            for row in 0..<dimension {
                let weighted = centered[row] * weight
                for column in 0...row {
                    nextCovariance[row * dimension + column] += weighted * centered[column]
                }
            }
            let dx = particles[offset] - displayPoint.x
            let dy = particles[offset + 1] - displayPoint.y
            variance += weight * (dx * dx + dy * dy)
        }
        for row in 0..<dimension {
            for column in 0..<row {
                nextCovariance[column * dimension + row] = nextCovariance[row * dimension + column]
            }
        }
        guard displayPoint.x.isFinite, displayPoint.y.isFinite, variance <= Self.positionVarianceLimit,
              nextMean.allSatisfy(\.isFinite),
              nextCovariance.allSatisfy(\.isFinite) else { return nil }

        // Keep the lead out of state propagation and commit only a valid posterior.
        mean = nextMean
        covariance = nextCovariance
        return Update(point: displayPoint,
                      magneticSupport: Double(magneticMatches) / Double(count) > 0.12,
                      anchorSupport: Double(anchorMatches) / Double(count) > 0.08)
    }

    private static func isFinite(_ value: SIMD3<Double>) -> Bool {
        value.x.isFinite && value.y.isFinite && value.z.isFinite
    }

    /// Factor the lower triangle of a symmetric matrix.
    private static func cholesky(_ matrix: [Double]) -> [Double]? {
        var lower = [Double](repeating: 0, count: dimension * dimension)
        for row in 0..<dimension {
            let start = row * dimension
            for column in 0...row {
                let other = column * dimension
                var value = matrix[start + column]
                for i in 0..<column {
                    value -= lower[start + i] * lower[other + i]
                }
                guard value.isFinite else { return nil }
                if row == column {
                    guard value > 0 else { return nil }
                    lower[start + column] = value.squareRoot()
                } else {
                    lower[start + column] = value / lower[other + column]
                }
            }
        }
        return lower
    }

    private static func makeLattice() -> [[Double]] {
        let bases = [2, 3, 5, 7, 11, 13, 17]
        let half = (1...(count / 2)).map { index in
            bases.map { normalQuantile(radicalInverse(index, base: $0)) }
        }
        let raw = half + half.map { $0.map { -$0 } }
        var scatter = [Double](repeating: 0, count: dimension * dimension)
        for point in raw {
            for row in 0..<dimension {
                for column in 0...row {
                    scatter[row * dimension + column] += point[row] * point[column]
                }
            }
        }
        for i in scatter.indices {
            scatter[i] /= Double(count)
        }
        // If factorization fails, the empty lattice makes the update fail closed.
        guard let lower = cholesky(scatter) else { return [] }
        return raw.map { point in
            var solved = point
            for row in 0..<dimension {
                let start = row * dimension
                for column in 0..<row {
                    solved[row] -= lower[start + column] * solved[column]
                }
                solved[row] /= lower[start + row]
            }
            return solved
        }
    }

    private static func radicalInverse(_ index: Int, base: Int) -> Double {
        var index = index
        var fraction = 1.0 / Double(base)
        var result = 0.0
        while index > 0 {
            result += Double(index % base) * fraction
            index /= base
            fraction /= Double(base)
        }
        return result
    }

    private static func normalQuantile(_ probability: Double) -> Double {
        if probability == 0.5 { return 0.0 }
        let tail = min(probability, 1.0 - probability)
        let rootTwo = 2.0.squareRoot()
        // The fixed Halton probabilities fall strictly inside the ±8σ bracket.
        var lower = 0.0
        var upper = 8.0
        for _ in 0..<54 {
            let middle = 0.5 * (lower + upper)
            if 0.5 * erfc(middle / rootTwo) > tail {
                lower = middle
            } else {
                upper = middle
            }
        }
        let magnitude = 0.5 * (lower + upper)
        return probability < 0.5 ? -magnitude : magnitude
    }
}
