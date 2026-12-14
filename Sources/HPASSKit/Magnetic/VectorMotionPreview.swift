import Foundation

/// A short, read-only motion preview rooted in a published tracking pose.
struct VectorMotionPreview {
    private static let intervalMs: Int64 = 50
    private static let maxMotionMs: Int64 = 250
    private static let lifetimeMs: Int64 = 500
    private static let maxSpeedCmPerMs = 0.16

    private let sourceTime: Int64
    private let positions: [Point2]

    init(tMs: Int64, pose: SegmentedVectorMatcher.Pose, displacement: Point2, elapsedMs: Int64,
         allows: (Point2, Point2) -> Bool) {
        sourceTime = tMs
        let origin = pose.endpoint
        let velocity = Self.velocity(pose: pose, displacement: displacement, elapsedMs: elapsedMs)
        var points = [origin]
        if velocity != .zero {
            var last = origin
            for step in 1...(Self.maxMotionMs / Self.intervalMs) {
                let offset = step * Self.intervalMs
                let candidate = origin + velocity * Double(offset)
                guard candidate.x.isFinite, candidate.y.isFinite,
                      allows(origin, candidate), allows(last, candidate) else { break }
                points.append(candidate)
                last = candidate
            }
        }
        positions = points
    }

    func position(at tMs: Int64) -> Point2? {
        let elapsed = tMs.subtractingReportingOverflow(sourceTime)
        guard !elapsed.overflow, (0...Self.lifetimeMs).contains(elapsed.partialValue) else { return nil }
        let step = Int(elapsed.partialValue / Self.intervalMs)
        return positions[min(step, positions.count - 1)]
    }

    static func allowsMotion(from prior: SegmentedVectorMatcher.Pose, displacement: Point2,
                             observedChange: SIMD3<Double>, field: (Point2) -> SIMD3<Double>?,
                             allows: (Point2, Point2) -> Bool) -> Bool {
        let projected = prior.projected(by: displacement)
        guard projected.isValid, allows(prior.endpoint, projected.endpoint),
              let start = field(prior.endpoint), let end = field(projected.endpoint) else { return false }
        let mapChange = end - start
        let horizontal = rotated(Point2(observedChange.x, observedChange.y), yawDeg: prior.yawDeg)
        let measuredChange = SIMD3(horizontal.x, horizontal.y, observedChange.z)
        let mapLength = length(mapChange), measuredLength = length(measuredChange)
        guard mapLength.isFinite, measuredLength.isFinite else { return false }
        guard mapLength >= 1, measuredLength >= 1 else { return true }
        let dot = (mapChange * measuredChange).sum()
        if dot.isFinite { return dot >= 0 }
        return ((mapChange / mapLength) * (measuredChange / measuredLength)).sum() >= 0
    }

    private static func velocity(pose: SegmentedVectorMatcher.Pose, displacement: Point2, elapsedMs: Int64) -> Point2 {
        guard elapsedMs > 0 else { return .zero }
        let velocity = rotated(displacement, yawDeg: pose.yawDeg) * (pose.scale / Double(elapsedMs))
        let speed = velocity.length
        guard speed.isFinite else { return .zero }
        return speed <= maxSpeedCmPerMs ? velocity : velocity * (maxSpeedCmPerMs / speed)
    }

    private static func rotated(_ point: Point2, yawDeg: Double) -> Point2 {
        let radians = yawDeg.truncatingRemainder(dividingBy: 360) * (.pi / 180)
        let c = cos(radians), s = sin(radians)
        return Point2(c * point.x - s * point.y, s * point.x + c * point.y)
    }

    private static func length(_ value: SIMD3<Double>) -> Double {
        hypot(hypot(value.x, value.y), value.z)
    }
}
