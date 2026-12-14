import Foundation

/// Associates current proposals with earlier paths already projected to this frame.
internal enum VectorPathAssociation {
    struct Pose {
        let x: Double
        let y: Double
        let yaw: Double
        let scale: Double

        fileprivate var isValid: Bool {
            x.isFinite && y.isFinite && yaw.isFinite && (0.5...1.5).contains(scale)
        }
    }

    struct Link {
        let index: Int
        let cost: Double
    }

    private static let maxDistance = 50.0
    private static let maxYaw = 20.0
    private static let maxScaleDifference = 0.15

    static func parents(predictions: [Pose], costs: [Double], proposals: [Pose],
                        allows: (Pose, Pose) -> Bool) -> [Link?]? {
        guard predictions.count == costs.count, predictions.count <= 64, proposals.count <= 15,
              predictions.allSatisfy(\.isValid), proposals.allSatisfy(\.isValid),
              costs.allSatisfy(\.isFinite) else { return nil }

        return proposals.map { proposal -> Link? in
            var best: Link?
            for (index, prediction) in predictions.enumerated() {
                let distance = hypot(prediction.x - proposal.x, prediction.y - proposal.y)
                let difference = prediction.yaw.remainder(dividingBy: 360) - proposal.yaw.remainder(dividingBy: 360)
                let yaw = abs(difference.remainder(dividingBy: 360))
                let scale = abs(prediction.scale - proposal.scale)
                guard distance <= maxDistance, yaw <= maxYaw, scale <= maxScaleDifference + 1e-9,
                      allows(prediction, proposal) else { continue }

                let d = distance / maxDistance
                let a = yaw / maxYaw
                let s = scale / maxScaleDifference
                let cost = costs[index] + 0.35 + d * d + a * a + s * s
                if best.map({ cost < $0.cost }) ?? true { best = Link(index: index, cost: cost) }
            }
            return best
        }
    }

    static func advance(pose: Pose, dx: Double, dy: Double) -> Pose? {
        guard pose.isValid, dx.isFinite, dy.isFinite else { return nil }
        let radians = pose.yaw.remainder(dividingBy: 360) * (.pi / 180)
        let c = cos(radians) * pose.scale
        let s = sin(radians) * pose.scale
        let x = translated(pose.x, dx, coefficient: c, dy, coefficient: -s)
        let y = translated(pose.y, dx, coefficient: s, dy, coefficient: c)
        guard x.isFinite, y.isFinite else { return nil }
        return Pose(x: x, y: y, yaw: pose.yaw, scale: pose.scale)
    }

    private static func translated(_ origin: Double, _ dx: Double, coefficient x: Double,
                                   _ dy: Double, coefficient y: Double) -> Double {
        let translated = origin.addingProduct(dx, x).addingProduct(dy, y)
        if translated.isFinite { return translated }
        // Scaling leaves room for cancellation between finite inputs near Double's limit.
        return (origin / 4).addingProduct(dx / 4, x).addingProduct(dy / 4, y) * 4
    }
}
