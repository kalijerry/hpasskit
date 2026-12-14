import Foundation

extension SegmentedVectorMatcher {
    /// A short-list proposal only. The caller still needs global alias rejection
    /// and confirmation on later observations before publishing a position.
    static func proposal(samples: [Sample], seeds: [Pose], map: WalkableMap,
                         field: SegmentedVectorField, biasCapUT: Double = 8) -> Fit? {
        proposalResult(samples: samples, seeds: seeds, map: map, field: field, biasCapUT: biasCapUT)?.estimate
    }

    /// Keep all fitted rivals when the winning path clears the floor plan.
    static func proposalResult(samples: [Sample], seeds: [Pose], map: WalkableMap,
                               field: SegmentedVectorField, biasCapUT: Double = 8) -> Result? {
        guard map.widthCm * map.heightCm <= 1_000 * 10_000,
              field.matches(widthCm: map.widthCm, heightCm: map.heightCm) else { return nil }
        let split = motionKnot(samples: samples)
        let result = match(samples: samples, split: split, seeds: seeds, biasCapUT: biasCapUT, field: field.sample)
        // Keep rejection reasons available to the replay audit. Only a
        // unique result has an estimate or can start a forward review.
        guard result.status == .unique else { return result }
        // Never promote a runner-up when the winner would cross an obstacle.
        guard let fit = result.estimate, let path = Path(samples: samples, split: split),
              path.isGeometryValid(seed: seeds[fit.seedIndex], pose: fit.pose, correction: fit.correction,
                                   isWalkable: { point in
                                       point.x < map.widthCm && point.y < map.heightCm && map.isWalkable(point)
                                   }, isSegmentClear: map.vectorMotionIsClear(from:to:)) else { return nil }
        return result
    }
}
