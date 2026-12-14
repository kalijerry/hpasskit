import Foundation

/// Experimental refinement of a *supplied* shortlist, independent of the particle filter.
/// Samples are ordered oldest first, with PDR positions and magnetic vectors in the
/// same local frame. The caller supplies map-frame vectors in µT, or nil off survey.
/// A unique result only distinguishes the supplied alternatives. It is not a fix.
enum SegmentedVectorMatcher {
    struct Sample {
        let position: Point2
        let field: SIMD3<Double>?
    }

    /// Map endpoint (cm) and local-to-map transform of the most recent segment.
    struct Pose: Equatable {
        let endpoint: Point2
        let yawDeg: Double
        let scale: Double

        var isValid: Bool {
            endpoint.x.isFinite && endpoint.y.isFinite && yawDeg.isFinite && Self.isValidScale(scale)
        }

        static func isValidScale(_ value: Double) -> Bool {
            (0.5 - 1e-9)...(1.5 + 1e-9) ~= value
        }
    }

    /// Additive changes to the recent yaw and stride scale for the older segment.
    struct Correction: Equatable {
        let yawDeg: Double
        let scale: Double
        static let zero = Correction(yawDeg: 0, scale: 0)
    }

    struct Fit {
        let seedIndex: Int
        let pose: Pose
        let correction: Correction
        let loss: Loss
    }

    enum Status: Equatable {
        case capacityExceeded, invalidInput, insufficientQuery, incompleteCoverage
        case poorFit, noRival, ambiguous, biasLimited, unique
    }

    struct Result {
        let status: Status
        let ranked: [Fit]
        var estimate: Fit? { status == .unique ? ranked.first : nil }
    }

    static let maxSamples = 24
    static let maxSeeds = 8

    /// Optional motion-only split shared by all candidates, as in vector_segment_fit.py.
    /// Prefer a turn of at least 45°, otherwise the supported point nearest half distance.
    /// A short or weakly supported prefix falls back to a rigid fit.
    static func motionKnot(samples: [Sample]) -> Int? {
        guard (7...maxSamples).contains(samples.count) else { return nil }
        var arc = [0.0]
        for (a, b) in zip(samples, samples.dropFirst()) {
            let distance = arc[arc.count - 1] + a.position.distance(to: b.position)
            guard distance.isFinite else { return nil }
            arc.append(distance)
        }
        let length = arc[arc.count - 1]
        let total = samples.lazy.compactMap(\.field).count
        var seen = 0
        var middle: Int?
        var turn: Int?
        var nearest = Double.infinity
        var minCosine = 1.0
        for i in samples.indices where samples[i].field != nil {
            seen += 1
            guard seen >= 3, total - seen >= 3, arc[i] >= 150, length - arc[i] >= 150 else { continue }
            let offset = abs(arc[i] - length / 2)
            if offset < nearest { nearest = offset; middle = i }
            guard let before = arc.lastIndex(where: { $0 <= arc[i] - 100 }),
                  let after = arc.firstIndex(where: { $0 >= arc[i] + 100 }) else { continue }
            let u = samples[i].position - samples[before].position
            let v = samples[after].position - samples[i].position
            let denominator = u.length * v.length
            guard denominator > 1e-9 else { continue }
            let cosine = u.dot(v) / denominator
            if cosine < minCosine { minCosine = cosine; turn = i }
        }
        return minCosine <= sqrt(0.5) ? turn : middle
    }

    /// The optional split is the last index with the old magnetic orientation.
    /// Each seed gets the same search, including the runners-up. Reject an
    /// oversized request as a whole so truncation cannot eliminate a rival.
    static func match(samples: [Sample], split: Int? = nil, seeds: [Pose], biasCapUT: Double = 8,
                      field: (Point2) -> SIMD3<Double>?) -> Result {
        guard samples.count <= maxSamples, seeds.count <= maxSeeds else {
            return Result(status: .capacityExceeded, ranked: [])
        }
        guard !seeds.isEmpty, seeds.allSatisfy(\.isValid), biasCapUT.isFinite, biasCapUT >= 0 else {
            return Result(status: .invalidInput, ranked: [])
        }
        let count = samples.lazy.compactMap(\.field).count
        guard samples.last?.field != nil, count >= 5, 5 * count >= 4 * samples.count else {
            return Result(status: .insufficientQuery, ranked: [])
        }
        guard let path = Path(samples: samples, split: split) else {
            return Result(status: .invalidInput, ranked: [])
        }
        let distance = zip(samples, samples.dropFirst()).reduce(0.0) {
            $0 + $1.0.position.distance(to: $1.1.position)
        }
        guard distance.isFinite, distance >= 200 else {
            return Result(status: .insufficientQuery, ranked: [])
        }

        var ranked = seeds.enumerated().compactMap { index, seed in
            refine(path: path, segmented: split != nil, seed: seed, index: index,
                   biasCapUT: biasCapUT, field: field)
        }
        ranked.sort { $0.loss.scoreUT < $1.loss.scoreUT }
        // Survey gaps are unknown evidence. Never credit a win for a missing rival.
        guard ranked.count == seeds.count, let lead = ranked.first else {
            return Result(status: .incompleteCoverage, ranked: ranked)
        }
        let best = lead.loss.scoreUT
        guard best <= 6 else { return Result(status: .poorFit, ranked: ranked) }
        let rivals = ranked.dropFirst()
        guard let runnerUp = rivals.first, rivals.contains(where: {
            $0.pose.endpoint.distance(to: lead.pose.endpoint) >= 150
        }) else { return Result(status: .noRival, ranked: ranked) }
        // Close endpoints can have different headings and predict different paths.
        guard runnerUp.loss.scoreUT - best > max(0.5, 0.25 * best) else {
            return Result(status: .ambiguous, ranked: ranked)
        }
        // Match the lab's tolerance when deciding whether the winning bias is usable.
        let bias = lead.loss.biasUT
        if biasCapUT > 0, hypot(hypot(bias.x, bias.y), bias.z) >= biasCapUT - 1e-9 {
            return Result(status: .biasLimited, ranked: ranked)
        }
        if hasRotatedCopy(path: path, lead: lead, field: field) {
            return Result(status: .ambiguous, ranked: ranked)
        }
        return Result(status: .unique, ranked: ranked)
    }

    /// Coarse retrieval may collapse opposite approaches to the same endpoint.
    /// Compare map vectors with rotated copies without refitting sensor bias.
    private static func hasRotatedCopy(path: Path, lead: Fit, field: (Point2) -> SIMD3<Double>?) -> Bool {
        let origin = lead.pose.endpoint
        for (c, s) in [(0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)] {
            var count = 0
            var sum = 0.0
            let complete = path.project(pose: lead.pose, correction: lead.correction) { position, _ in
                let d = position - origin
                let rotated = origin + Point2(c * d.x - s * d.y, s * d.x + c * d.y)
                guard let v = field(position), let other = field(rotated) else { return false }
                let difference = SIMD3(c * v.x - s * v.y, s * v.x + c * v.y, v.z) - other
                sum += (difference * difference).sum()
                count += 1
                return true
            }
            if complete && count > 0 && sum <= 0.5 * 0.5 * 3 * Double(count) { return true }
        }
        return false
    }

    // Same centre-first stencils as tools/lab/vector_sequence_fit.py. Each stage
    // is fixed before scoring, so the order of visiting offsets cannot move it.
    private struct Offset {
        let xy: Point2
        let yaw: Double
        let scale: Double
        var normSquared: Double { xy.dot(xy) + yaw * yaw + scale * scale }
    }

    private static func grid(cm: Double, deg: Double, scale: Double) -> [Offset] {
        let positions = cm == 0 ? [0.0] : [-cm, 0, cm]
        var offsets = [Offset]()
        for x in positions {
            for y in positions {
                for a in [-deg, 0, deg] {
                    for s in [-scale, 0, scale] {
                        offsets.append(Offset(xy: Point2(x, y), yaw: a, scale: s))
                    }
                }
            }
        }
        return offsets.sorted { $0.normSquared < $1.normSquared }
    }

    private static let rigid = [
        grid(cm: 50, deg: 7.5, scale: 0.075),
        grid(cm: 25, deg: 3.75, scale: 0.0375),
        grid(cm: 12.5, deg: 1.875, scale: 0.01875)
    ]
    private static let coarse = grid(cm: 0, deg: 10, scale: 0.15)
    private static let fine = grid(cm: 0, deg: 5, scale: 0.075)

    private static func refine(path: Path, segmented: Bool, seed: Pose, index: Int, biasCapUT: Double,
                               field: (Point2) -> SIMD3<Double>?) -> Fit? {
        var best: Fit?
        func search(_ offsets: [Offset], older: Bool = false) {
            let base = best?.pose ?? seed
            let previous = best?.correction ?? .zero
            for offset in offsets {
                let pose: Pose
                let correction: Correction
                if older {
                    pose = base
                    correction = Correction(yawDeg: previous.yawDeg + offset.yaw,
                                            scale: previous.scale + offset.scale)
                } else {
                    pose = Pose(endpoint: base.endpoint + offset.xy,
                                yawDeg: base.yawDeg + offset.yaw, scale: base.scale + offset.scale)
                    guard pose.endpoint.distance(to: seed.endpoint) <= 75 + 1e-9,
                          abs(pose.yawDeg - seed.yawDeg) <= 7.5 + 1e-9,
                          abs(pose.scale - seed.scale) <= 0.075 + 1e-9 else { continue }
                    correction = previous
                }
                guard let loss = evaluate(path: path, pose: pose, correction: correction,
                                          biasCapUT: biasCapUT, field: field),
                      loss.scoreUT < (best?.loss.scoreUT ?? .infinity) - 1e-9 else { continue }
                best = Fit(seedIndex: index, pose: pose, correction: correction, loss: loss)
            }
        }
        for stage in rigid { search(stage) }
        if segmented {
            search(coarse, older: true)
            search(rigid[1])
            search(fine, older: true)
        }
        return best
    }
}
