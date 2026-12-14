import Foundation

/// Bounded local continuation of the concurrent association shadow replay.
struct VectorLocalContinuation {
    typealias Pose = VectorCandidateAssociation.Pose
    typealias Lane = VectorCandidateAssociation.Lane
    typealias Base = VectorCandidateAssociation.Selection

    enum Source: String { case system, corrected, systemProposal, correctedProposal }

    private static let maxAgeMs: Int64 = 14_000
    private static let maxTravelCm = 800.0
    private static let maxDistanceCm = 110.0
    private static let maxYawDeg = 25.0

    private struct Frame {
        let time: Int64
        let position: Point2
        let count: Int
    }

    private struct Anchor {
        let pose: Pose
        let origin: Frame
        var projected: Pose
        var travel = 0.0

        init(_ pose: Pose, at frame: Frame) {
            self.pose = pose
            origin = frame
            projected = pose
        }
    }

    private struct Publication {
        let pose: Pose
        let projected: Pose
        let position: Point2
        let isSupplement: Bool

        func reaches(_ candidate: Pose, at frame: Frame, map: WalkableMap) -> Bool {
            let projectedNow = projected.projected(by: frame.position - position)
            let motion = projectedNow.endpoint - projected.endpoint
            let expected = pose.endpoint + motion
            let limit = min(VectorLocalContinuation.maxDistanceCm, 30 + 0.6 * motion.length)
            return expected.distance(to: candidate.endpoint) <= limit &&
                VectorLocalContinuation.yawGap(pose, candidate) <= VectorLocalContinuation.maxYawDeg &&
                map.vectorMotionIsClear(from: pose.endpoint, to: candidate.endpoint)
        }
    }

    private var systemClock = VectorCandidateAssociation.LaneClock()
    private var correctedClock = VectorCandidateAssociation.LaneClock()
    private var previousFrame: Frame?
    private var anchor: Anchor?
    private var lastOutput: Publication?
    private var awaitingConfirmation = false

    mutating func update(system: Lane, corrected: Lane, base: Base?, associationVeto: Bool = false,
                         count: Int, map: WalkableMap) -> Source? {
        let frame = Frame(time: system.tick.tMs, position: system.tick.position, count: count)
        let previous = previousFrame
        if previous.map({ frame.time > $0.time }) ?? true { previousFrame = frame }
        let systemSegment = systemClock.accept(system, map: map)
        let correctedSegment = correctedClock.accept(corrected, map: map)
        guard let systemSegment, correctedSegment == systemSegment,
              corrected.tick.tMs == frame.time, corrected.tick.position == frame.position,
              count >= 0, count >= (previous?.count ?? 0), !associationVeto else { return stop(base) }

        let movement = previous.map { frame.position.distance(to: $0.position) } ?? 0
        if let previous {
            let gap = frame.time.subtractingReportingOverflow(previous.time)
            guard !gap.overflow, (1...1_500).contains(gap.partialValue), movement <= 180 else { return stop(base) }
        }
        let evidence = [system.tracked, system.proposal, corrected.tracked, corrected.proposal].compactMap { $0 }
        guard evidence.indices.allSatisfy({ i in
            evidence[..<i].allSatisfy { Self.near(evidence[i], $0, map: map) }
        }) else { return stop(base) }

        if var held = anchor {
            let projected = held.pose.projected(by: frame.position - held.origin.position)
            guard projected.isValid,
                  map.vectorMotionIsClear(from: held.projected.endpoint, to: projected.endpoint) else { return stop(base) }
            let age = frame.time.subtractingReportingOverflow(held.origin.time)
            held.projected = projected
            held.travel += movement
            anchor = !age.overflow && (0...Self.maxAgeMs).contains(age.partialValue) && held.travel <= Self.maxTravelCm
                ? held : nil
        }

        if let base {
            let lane = base.source == .system ? system : corrected
            guard !awaitingConfirmation || !lane.isProjection else { return nil }
            if let lastOutput, lastOutput.isSupplement {
                guard lastOutput.reaches(base.pose, at: frame, map: map),
                      anchor.map({ Self.near($0.projected, base.pose, map: map) }) ?? true else { return stop(base) }
            }
            if !lane.isProjection {
                awaitingConfirmation = false
                anchor = Anchor(base.pose, at: frame)
            } else if let anchor, !Self.near(anchor.projected, base.pose, map: map) {
                self.anchor = nil
            }
            lastOutput = anchor.map {
                Publication(pose: base.pose, projected: $0.projected, position: frame.position, isSupplement: false)
            }
            return Self.baseSource(base)
        }

        guard let anchor, let lastOutput else { return nil }
        let proposals: [(source: Source, pose: Pose?)] = [(.systemProposal, system.proposal),
                                                           (.correctedProposal, corrected.proposal)]
        let best = proposals.compactMap { source, candidate -> (source: Source, pose: Pose, error: Double)? in
            guard let pose = candidate, Self.near(anchor.projected, pose, map: map),
                  lastOutput.reaches(pose, at: frame, map: map) else { return nil }
            let distance = anchor.projected.endpoint.distance(to: pose.endpoint)
            let yaw = Self.yawGap(anchor.projected, pose)
            return (source, pose, distance / Self.maxDistanceCm + yaw / Self.maxYawDeg)
        }.min { $0.error < $1.error }
        guard let best else { return nil }
        self.lastOutput = Publication(pose: best.pose, projected: anchor.projected, position: frame.position,
                                      isSupplement: true)
        return best.source
    }

    private mutating func stop(_ base: Base?) -> Source? {
        // A broken supplement path requires independently confirmed reacquisition.
        awaitingConfirmation = awaitingConfirmation || lastOutput?.isSupplement == true
        anchor = nil
        lastOutput = nil
        return awaitingConfirmation ? nil : base.map(Self.baseSource)
    }

    private static func baseSource(_ base: Base) -> Source {
        base.source == .system ? .system : .corrected
    }

    private static func near(_ a: Pose, _ b: Pose, map: WalkableMap) -> Bool {
        yawGap(a, b) <= maxYawDeg && a.endpoint.distance(to: b.endpoint) <= maxDistanceCm &&
            map.vectorMotionIsClear(from: a.endpoint, to: b.endpoint)
    }

    private static func yawGap(_ a: Pose, _ b: Pose) -> Double {
        let delta = a.yawDeg.remainder(dividingBy: 360) - b.yawDeg.remainder(dividingBy: 360)
        return abs(delta.remainder(dividingBy: 360))
    }
}
