import Foundation

/// Bounded shadow tracking from independently confirmed magnetic evidence.
struct VectorEvidenceTracker {
    private typealias Pose = SegmentedVectorMatcher.Pose

    private static let maxTrackAgeMs: Int64 = 2_000
    private static let maxTravelCm = 200.0
    // Match the freshness window in VectorSequenceStream.
    private static let maxSampleAgeMs: Int64 = 250

    private struct Track {
        let confirmedAt: Int64
        let confirmedCount: Int
        let segment: Int
        let anchor: Pose
        let origin: Point2
        var endpoint: Point2
        var travelCm = 0.0

        func project(_ position: Point2) -> Pose {
            anchor.projected(by: position - origin)
        }
    }

    private var lastTick: (tMs: Int64, count: Int, position: Point2)?
    private var restartAt: Int64?
    private var track: Track?

    init() {}

    /// Pose actually returned by the last update, including bounded PDR propagation.
    /// A replacement proposal may have a different yaw and scale.
    var trackedPose: SegmentedVectorMatcher.Pose? {
        guard let track else { return nil }
        return Pose(endpoint: track.endpoint, yawDeg: track.anchor.yawDeg, scale: track.anchor.scale)
    }

    // Select a genuinely new block in preference to an overlapping one.
    var earliestEvidenceStart: Int64? { track?.confirmedAt ?? restartAt }

    mutating func update(_ tick: VectorSequenceStream.Tick, count: Int,
                         forecast: SegmentedVectorMatcher.Pose?, frozenAt: Int64?,
                         proposal: SegmentedVectorMatcher.Pose?, veto: Bool,
                         unresolved: Bool = false, map: WalkableMap) -> Point2? {
        let previous = lastTick
        if let previous, tick.tMs <= previous.tMs { return stop() }
        lastTick = (tick.tMs, count, tick.position)
        guard !veto, !tick.didReset, count >= 0, count >= (previous?.count ?? 0),
              tick.position.x.isFinite, tick.position.y.isFinite,
              let magnetic = Self.freshEndpoint(tick, after: previous?.tMs) else { return stop() }
        guard (forecast == nil) == (frozenAt == nil),
              frozenAt.map({ $0 < tick.tMs }) ?? true else { return stop() }

        // An inconclusive fresh search suppresses this frame. While there
        // is no visible track, it cannot invalidate the independent forecasts
        // still under review. Hard vetoes and broken streams above always do.
        if unresolved { return track == nil ? nil : stop() }

        let priorEndpoint = track?.endpoint
        var predicted: Pose?
        if var current = track, let previous {
            let age = tick.tMs.subtractingReportingOverflow(current.confirmedAt)
            current.travelCm += tick.position.distance(to: previous.position)
            guard !age.overflow, age.partialValue <= Self.maxTrackAgeMs,
                  current.travelCm <= Self.maxTravelCm, magnetic.segment == current.segment else { return stop() }
            let pose = current.project(tick.position)
            guard map.vectorMotionIsClear(from: current.endpoint, to: pose.endpoint) else { return stop() }
            predicted = pose
            current.endpoint = pose.endpoint
            track = current
        }

        // Every forecast constrains this tick, including overlapping evidence.
        let poses = [predicted, forecast, proposal].compactMap { $0 }
        for (i, pose) in poses.enumerated() {
            guard pose.isValid, map.vectorMotionIsClear(from: pose.endpoint, to: pose.endpoint),
                  poses.prefix(i).allSatisfy({ Self.compatible($0, pose, map: map) }) else { return stop() }
        }

        if let forecast, let frozenAt,
           earliestEvidenceStart.map({ frozenAt >= $0 }) ?? true,
           track.map({ count > $0.confirmedCount }) ?? true {
            if let priorEndpoint {
                // The reported endpoints also need an unobstructed connection.
                guard map.vectorMotionIsClear(from: priorEndpoint, to: forecast.endpoint) else { return stop() }
            }
            track = Track(confirmedAt: tick.tMs, confirmedCount: count, segment: magnetic.segment,
                          anchor: forecast, origin: tick.position, endpoint: forecast.endpoint)
            return forecast.endpoint
        }
        return predicted?.endpoint
    }

    private mutating func stop() -> Point2? {
        track = nil
        restartAt = lastTick?.tMs
        return nil
    }

    static func freshEndpoint(_ tick: VectorSequenceStream.Tick, after tMs: Int64?) -> LocalVectorSample? {
        guard tick.hasFreshEndpoint, let endpoint = tick.fresh.last else { return nil }
        let age = tick.tMs.subtractingReportingOverflow(endpoint.tMs)
        guard !age.overflow, (0...maxSampleAgeMs).contains(age.partialValue) else { return nil }
        var previous = tMs
        for sample in tick.fresh {
            guard previous.map({ sample.tMs > $0 }) ?? true, sample.tMs <= tick.tMs,
                  sample.segment == endpoint.segment, sample.field.x.isFinite,
                  sample.field.y.isFinite, sample.field.z.isFinite else { return nil }
            previous = sample.tMs
        }
        return endpoint
    }

    static func compatible(_ a: SegmentedVectorMatcher.Pose, _ b: SegmentedVectorMatcher.Pose,
                           map: WalkableMap) -> Bool {
        // Reduce each yaw before subtracting to keep finite inputs in range.
        let delta = a.yawDeg.remainder(dividingBy: 360) - b.yawDeg.remainder(dividingBy: 360)
        return abs(delta.remainder(dividingBy: 360)) <= 40 && a.endpoint.distance(to: b.endpoint) <= 110 &&
            map.vectorMotionIsClear(from: a.endpoint, to: b.endpoint)
    }
}

extension SegmentedVectorMatcher.Pose {
    /// Project an unscaled PDR offset into the map frame of this pose.
    func projected(by offset: Point2) -> Self {
        let radians = yawDeg.truncatingRemainder(dividingBy: 360) * (.pi / 180)
        let c = cos(radians), s = sin(radians)
        let rotated = Point2(c * offset.x - s * offset.y, s * offset.x + c * offset.y)
        return Self(endpoint: endpoint + rotated * scale, yawDeg: yawDeg, scale: scale)
    }
}
