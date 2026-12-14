import Foundation

/// Choose a rigid fit for each spatial mode using one shared magnetic history.
struct VectorModeFit {
    typealias Fit = SegmentedVectorMatcher.Fit
    typealias Sample = SegmentedVectorMatcher.Sample
    private typealias Pose = SegmentedVectorMatcher.Pose

    struct Mode {
        let raw: Fit
        let local: Fit
    }

    private static let maxFits = 64
    private static let maxModes = 8
    private static let radiusCm = 150.0
    private static let biasCapUT = 8.0
    private let field: (Point2) -> SIMD3<Double>?
    private let allows: (Point2, Point2) -> Bool

    init(field: @escaping (Point2) -> SIMD3<Double>?, allows: @escaping (Point2, Point2) -> Bool) {
        self.field = field
        self.allows = allows
    }

    func select(samples: [Sample], fits: [Fit]) -> [Mode] {
        guard (1...Self.maxFits).contains(fits.count), fits.allSatisfy(Self.isValid) else { return [] }
        var representatives: [Fit] = []
        for fit in fits where representatives.allSatisfy({
            $0.pose.endpoint.distance(to: fit.pose.endpoint) > Self.radiusCm
        }) {
            representatives.append(fit)
            if representatives.count == Self.maxModes { break }
        }

        guard Self.hasSufficientHistory(samples),
              let path = SegmentedVectorMatcher.Path(samples: samples, split: nil) else {
            return representatives.map { Mode(raw: $0, local: $0) }
        }

        let ranked = fits.enumerated().compactMap { index, fit -> (index: Int, fit: Fit)? in
            guard let loss = SegmentedVectorMatcher.evaluate(path: path, pose: fit.pose, correction: .zero,
                                                             biasCapUT: Self.biasCapUT, field: field),
                  loss.scoreUT <= 6, Self.length(loss.biasUT) < Self.biasCapUT - 1e-9 else { return nil }
            return (index, Fit(seedIndex: fit.seedIndex, pose: fit.pose, correction: .zero, loss: loss))
        }.sorted { left, right in
            let a = left.fit.loss.scoreUT, b = right.fit.loss.scoreUT
            return a == b ? left.index < right.index : a < b
        }

        return representatives.map { raw in
            let local = ranked.first { candidate in
                let pose = candidate.fit.pose
                return Self.isNearby(raw.pose, pose) &&
                    path.isGeometryValid(seed: raw.pose, pose: pose, correction: .zero,
                                         isWalkable: { allows($0, $0) }, isSegmentClear: allows)
            }?.fit
            return Mode(raw: raw, local: local ?? raw)
        }
    }

    private static func hasSufficientHistory(_ samples: [Sample]) -> Bool {
        guard (6...SegmentedVectorMatcher.maxSamples).contains(samples.count) else { return false }
        let travel = zip(samples, samples.dropFirst()).reduce(0.0) {
            $0 + $1.0.position.distance(to: $1.1.position)
        }
        guard travel.isFinite, travel >= 100 else { return false }

        // Welford's update for population variance on each magnetic axis.
        var mean = SIMD3<Double>.zero
        var variance = SIMD3<Double>.zero
        for (index, sample) in samples.enumerated() {
            guard let field = sample.field, isFinite(field) else { return false }
            let count = Double(index + 1)
            let delta = field - mean
            mean += delta / count
            variance = variance * ((count - 1) / count) + (delta / count) * (field - mean)
            guard isFinite(variance) else { return false }
        }
        return max(variance.x, max(variance.y, variance.z)) >= 1
    }

    private static func isNearby(_ raw: Pose, _ candidate: Pose) -> Bool {
        let yawDifference = raw.yawDeg.remainder(dividingBy: 360) - candidate.yawDeg.remainder(dividingBy: 360)
        return raw.endpoint.distance(to: candidate.endpoint) <= radiusCm &&
            abs(yawDifference.remainder(dividingBy: 360)) <= 25 &&
            abs(raw.scale - candidate.scale) <= 0.30 + 1e-9
    }

    private static func isValid(_ fit: Fit) -> Bool {
        fit.pose.isValid && (0.5...1.5).contains(fit.pose.scale) &&
            fit.loss.scoreUT.isFinite && fit.loss.scoreUT >= 0 && isFinite(fit.loss.biasUT)
    }

    private static func length(_ value: SIMD3<Double>) -> Double {
        hypot(hypot(value.x, value.y), value.z)
    }

    private static func isFinite(_ value: SIMD3<Double>) -> Bool {
        value.x.isFinite && value.y.isFinite && value.z.isFinite
    }
}
