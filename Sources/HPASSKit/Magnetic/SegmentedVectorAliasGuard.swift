import Foundation

/// Vetoes a remote copy of the fitted magnetic trajectory anywhere in the surveyed field.
/// `noCopyFound` leaves the lead's confidence unchanged.
struct SegmentedVectorAliasGuard {
    enum Verdict: Equatable {
        case noCopyFound, equivalent, incompleteCoverage, budgetExceeded
    }

    private static let cellCm = 12.5
    private static let areaLimitCm2 = 10_000_000.0
    private static let maxSampleBudget = 300_000
    private static let remoteCm = 150.0

    private struct Patch {
        let center: Point2
        let field: SIMD3<Double>
        let horizontal: Double
        let yaw: Double
    }

    private struct ReferenceSample {
        let offset: Point2
        let field: SIMD3<Double>
        let horizontal: Double
    }

    private let field: SegmentedVectorField
    private let patches: [Patch]

    init?(field: SegmentedVectorField, widthCm: Double, heightCm: Double) {
        guard widthCm.isFinite, heightCm.isFinite, widthCm > 0, heightCm > 0,
              widthCm * heightCm <= Self.areaLimitCm2,
              field.matches(widthCm: widthCm, heightCm: heightCm) else { return nil }

        let columns = Int(ceil(widthCm / Self.cellCm))
        let rows = Int(ceil(heightCm / Self.cellCm))
        var patches: [Patch] = []
        patches.reserveCapacity((columns - 1) * (rows - 1))
        // Nodes lie a half cell in from the lattice edge. Patch centers lie on
        // whole-cell coordinates, and nil samples identify unsupported patches.
        for row in 1..<rows {
            for column in 1..<columns {
                let center = Point2(Double(column) * Self.cellCm, Double(row) * Self.cellCm)
                guard let value = field.sample(center) else { continue }
                patches.append(Patch(center: center, field: value, horizontal: hypot(value.x, value.y),
                                     yaw: atan2(value.y, value.x)))
            }
        }
        self.field = field
        self.patches = patches
    }

    func check(path: SegmentedVectorMatcher.Path, lead: SegmentedVectorMatcher.Fit,
               sampleBudget: Int = 300_000) -> Verdict {
        var remaining = min(max(sampleBudget, 0), Self.maxSampleBudget)
        var ranOut = false
        func sample(_ position: Point2) -> SIMD3<Double>? {
            guard remaining > 0 else {
                ranOut = true
                return nil
            }
            remaining -= 1
            return field.sample(position)
        }

        let origin = lead.pose.endpoint
        var reference: [ReferenceSample] = []
        reference.reserveCapacity(SegmentedVectorMatcher.maxSamples)
        let complete = path.project(pose: lead.pose, correction: lead.correction) { position, _ in
            guard let value = sample(position) else { return false }
            reference.append(ReferenceSample(offset: position - origin, field: value,
                                             horizontal: hypot(value.x, value.y)))
            return true
        }
        // Normal matcher inputs have a magnetic sample at the fitted endpoint.
        guard complete, let last = reference.last, last.offset == Point2.zero else {
            return ranOut ? .budgetExceeded : .incompleteCoverage
        }
        guard remaining > 0 else { return .budgetExceeded }

        // Compare map fields at the same relative positions and scale, with a
        // single added rotation for both the fitted path and the reference field.
        let axisCount = 3 * Double(reference.count)
        let coarseLimit = 1.5 * 1.5 * axisCount
        let refinedLimit = 0.5 * 0.5 * axisCount
        let remoteSquared = Self.remoteCm * Self.remoteCm
        let coarseRemoteCm = Self.remoteCm - Self.cellCm
        let coarseRemoteSquared = coarseRemoteCm * coarseRemoteCm

        func squaredError(at endpoint: Point2, rotation: Rotation, limit: Double) -> Double? {
            var error = 0.0
            for item in reference {
                guard let value = sample(endpoint + rotation.apply(item.offset)) else { return nil }
                let difference = rotation.apply(item.field) - value
                error += (difference * difference).sum()
                // The limit already accounts for every axis and path sample.
                guard error <= limit else { return nil }
            }
            return error
        }

        func inspect(center: Point2, rotation: Rotation, anchor: ReferenceSample) -> Verdict? {
            let endpoint = center - rotation.apply(anchor.offset)
            let displacement = endpoint - origin
            let distanceSquared = displacement.dot(displacement)
            guard distanceSquared >= coarseRemoteSquared else { return nil }

            let error = squaredError(at: endpoint, rotation: rotation, limit: coarseLimit)
            if let error, distanceSquared >= remoteSquared, error <= refinedLimit {
                return .equivalent
            }
            guard remaining > 0 else { return .budgetExceeded }
            guard error != nil else { return nil }

            // The zero offset was already scored above.
            for offset in Self.refinement.dropFirst() {
                let refinedEndpoint = endpoint + offset.position
                let displacement = refinedEndpoint - origin
                guard displacement.dot(displacement) >= remoteSquared else { continue }
                if squaredError(at: refinedEndpoint, rotation: rotation.followed(by: offset.rotation),
                                limit: refinedLimit) != nil {
                    return .equivalent
                }
                guard remaining > 0 else { return .budgetExceeded }
            }
            return nil
        }

        // Infer the relative yaw from the strongest horizontal reference sample.
        // Screen on horizontal magnitude and vertical field before testing poses.
        let strongest = reference.dropFirst().reduce(reference[0]) { best, item in
            item.horizontal > best.horizontal ? item : best
        }
        if strongest.horizontal >= 1 {
            let yaw = atan2(strongest.field.y, strongest.field.x)
            for patch in patches {
                let dh = patch.horizontal - strongest.horizontal
                let dz = patch.field.z - strongest.field.z
                if dh * dh + dz * dz <= 27,
                   let verdict = inspect(center: patch.center, rotation: Rotation(radians: patch.yaw - yaw),
                                         anchor: strongest) {
                    return verdict
                }
            }
        }

        // Try the lab's cardinal angles even when horizontal readings are weak
        // or the patch-center field gives a poor yaw estimate.
        for angle in [0, Double.pi, Double.pi / 2, -Double.pi / 2] {
            let rotation = Rotation(radians: angle)
            let target = rotation.apply(last.field)
            for patch in patches {
                let difference = patch.field - target
                if (difference * difference).sum() <= 27,
                   let verdict = inspect(center: patch.center, rotation: rotation, anchor: last) {
                    return verdict
                }
            }
        }
        return .noCopyFound
    }

    private struct Rotation {
        let c: Double
        let s: Double

        init(radians: Double) {
            c = cos(radians)
            s = sin(radians)
        }

        private init(c: Double, s: Double) {
            self.c = c
            self.s = s
        }

        func apply(_ point: Point2) -> Point2 {
            Point2(c * point.x - s * point.y, s * point.x + c * point.y)
        }

        func apply(_ value: SIMD3<Double>) -> SIMD3<Double> {
            SIMD3(c * value.x - s * value.y, s * value.x + c * value.y, value.z)
        }

        func followed(by other: Rotation) -> Rotation {
            Rotation(c: c * other.c - s * other.s, s: s * other.c + c * other.s)
        }
    }

    private struct Offset {
        let position: Point2
        let rotation: Rotation
        let order: Double
    }

    private static let refinement: [Offset] = {
        var offsets: [Offset] = []
        let angles = [-1.0, 0, 1].map { (degrees: $0, rotation: Rotation(radians: $0 * (.pi / 180))) }
        for x in -2...2 {
            for y in -2...2 {
                let position = Point2(Double(x) * 3.125, Double(y) * 3.125)
                for angle in angles {
                    offsets.append(Offset(position: position, rotation: angle.rotation,
                                          order: position.dot(position) + angle.degrees * angle.degrees))
                }
            }
        }
        return offsets.sorted { $0.order < $1.order }
    }()
}
