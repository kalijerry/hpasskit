import Foundation

/// Bounded three-axis refinement of an endpoint authorized by the caller.
struct VectorResidualFit {
    typealias Pose = SegmentedVectorMatcher.Pose
    typealias Sample = SegmentedVectorMatcher.Sample

    private struct Offset {
        let position: Point2
        let yaw: Double
        let scale: Double

        var squaredLength: Double { position.dot(position) + yaw * yaw + scale * scale }

        var penalty: Double {
            let x = position.x / 75, y = position.y / 75, angle = yaw / 10, stride = scale / 0.125
            return x * x + y * y + angle * angle + stride * stride
        }

        func applied(to seed: Pose) -> Pose {
            Pose(endpoint: seed.endpoint + position, yawDeg: seed.yawDeg + yaw, scale: seed.scale + scale)
        }
    }

    private struct Trial {
        let pose: Pose
        let index: Int
        let cost: Double
    }

    private struct Variation {
        var count = 0.0
        var mean = SIMD3<Double>.zero
        var variance = SIMD3<Double>.zero

        var hasVariation: Bool { max(variance.x, max(variance.y, variance.z)) >= 1 }

        mutating func append(_ value: SIMD3<Double>) -> Bool {
            guard Self.finite(value) else { return false }
            count += 1
            let delta = value - mean
            mean += delta / count
            variance = variance * ((count - 1) / count) + (delta / count) * (value - mean)
            return Self.finite(variance)
        }

        private static func finite(_ value: SIMD3<Double>) -> Bool {
            value.x.isFinite && value.y.isFinite && value.z.isFinite
        }
    }

    private static let grid: [Offset] = {
        let positions = [-75.0, -37.5, 0, 37.5, 75]
        var offsets: [Offset] = []
        for x in positions {
            for y in positions where hypot(x, y) <= 100 {
                for yaw in [-10.0, 0, 10] {
                    for scale in [-0.125, 0, 0.125] {
                        offsets.append(Offset(position: Point2(x, y), yaw: yaw, scale: scale))
                    }
                }
            }
        }
        return offsets.enumerated().sorted { a, b in
            let first = a.element.squaredLength, second = b.element.squaredLength
            return first == second ? a.offset < b.offset : first < second
        }.map(\.element)
    }()

    private let field: (Point2) -> SIMD3<Double>?
    private let allows: (Point2, Point2) -> Bool

    init(field: @escaping (Point2) -> SIMD3<Double>?, allows: @escaping (Point2, Point2) -> Bool) {
        self.field = field
        self.allows = allows
    }

    func refine(samples: [Sample], seed: Pose) -> Pose? {
        guard (5...24).contains(samples.count), Self.isValid(seed),
              let path = SegmentedVectorMatcher.Path(samples: samples, split: nil) else { return nil }
        var observed = Variation()
        for sample in samples {
            guard let value = sample.field, observed.append(value) else { return nil }
        }
        let travel = zip(samples, samples.dropFirst()).reduce(0.0) { sum, pair in
            sum + pair.0.position.distance(to: pair.1.position)
        }
        guard travel.isFinite, travel >= 120, observed.hasVariation,
              let original = score(seed, path: path), supports(seed, from: seed, along: path) else { return nil }

        let trials = Self.grid.enumerated().compactMap { index, offset -> Trial? in
            let pose = offset.applied(to: seed)
            let loss = index == 0 ? original : score(pose, path: path)
            guard let loss else { return nil }
            return Trial(pose: pose, index: index, cost: loss * loss + offset.penalty)
        }.sorted { a, b in a.cost == b.cost ? a.index < b.index : a.cost < b.cost }
        let retained = trials.prefix(8).filter { supports($0.pose, from: seed, along: path) }
        guard let best = retained.first else { return nil }

        var position = Point2.zero
        var yaw = 0.0, scale = 0.0, weightSum = 0.0
        for trial in retained {
            let offset = Self.grid[trial.index]
            let weight = exp(-0.5 * (trial.cost - best.cost))
            position = position + offset.position * weight
            yaw += offset.yaw * weight
            scale += offset.scale * weight
            weightSum += weight
        }
        let mean = Offset(position: position * (1 / weightSum), yaw: yaw / weightSum, scale: scale / weightSum)
        let pose = mean.applied(to: seed)
        guard let loss = score(pose, path: path), original * original - loss * loss > 1e-9,
              supports(pose, from: seed, along: path) else { return nil }
        return pose
    }

    private static func isValid(_ pose: Pose) -> Bool { pose.isValid && (0.5...1.5).contains(pose.scale) }

    private func score(_ pose: Pose, path: SegmentedVectorMatcher.Path) -> Double? {
        guard Self.isValid(pose),
              let loss = SegmentedVectorMatcher.evaluate(path: path, pose: pose, correction: .zero,
                                                         biasCapUT: 8, field: field),
              loss.scoreUT <= 6, hypot(hypot(loss.biasUT.x, loss.biasUT.y), loss.biasUT.z) < 8 - 1e-9 else {
            return nil
        }
        return loss.scoreUT
    }

    private func supports(_ pose: Pose, from seed: Pose, along path: SegmentedVectorMatcher.Path) -> Bool {
        guard path.isGeometryValid(seed: seed, pose: pose, correction: .zero, isWalkable: { allows($0, $0) },
                                   isSegmentClear: allows) else { return false }
        var mapped = Variation()
        let complete = path.project(pose: pose, correction: .zero) { position, _ in
            guard let value = field(position) else { return false }
            return mapped.append(value)
        }
        return complete && mapped.hasVariation
    }
}
