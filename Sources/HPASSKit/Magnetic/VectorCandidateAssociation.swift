import Foundation

/// Causal arbitration of independent, cold-start vector reviews.
struct VectorCandidateAssociation {
    typealias Pose = SegmentedVectorMatcher.Pose
    private static let maxReferences = 24

    struct Lane {
        let tick: VectorSequenceStream.Tick
        /// The pose actually published by this lane's own evidence tracker.
        var tracked: Pose? = nil
        /// This lane's unpublished, unique candidate after alias review.
        /// It shares evidence with `tracked` and supplies no second vote.
        var proposal: Pose? = nil
        var veto = false
        /// The tracker is extending existing evidence by PDR on this frame.
        var isProjection = false
    }

    enum Source: String { case system, corrected }

    struct Selection {
        let source: Source
        let pose: Pose
    }

    struct LaneClock {
        var time: Int64?
        var segment: Int?

        mutating func accept(_ lane: Lane, map: WalkableMap) -> Int? {
            let tick = lane.tick
            let previous = time
            guard previous.map({ tick.tMs > $0 }) ?? true else { return nil }
            time = tick.tMs
            guard let sample = VectorEvidenceTracker.freshEndpoint(tick, after: previous) else { return nil }
            let changed = segment.map { $0 != sample.segment } ?? false
            segment = sample.segment
            guard !changed, !tick.didReset, !lane.veto,
                  tick.position.x.isFinite, tick.position.y.isFinite else { return nil }
            for pose in [lane.tracked, lane.proposal].compactMap({ $0 }) {
                guard pose.isValid, map.vectorMotionIsClear(from: pose.endpoint, to: pose.endpoint) else { return nil }
            }
            return sample.segment
        }
    }

    private struct Frame {
        let time: Int64
        let count: Int
        let position: Point2
    }

    private struct Anchor {
        let pose: Pose
        let origin: Frame
        var projected: Pose
        var travel = 0.0
        var pathIsClear = true

        init(_ pose: Pose, at frame: Frame) {
            self.pose = pose
            origin = frame
            projected = pose
        }

        func advanced(to frame: Frame, by distance: Double, map: WalkableMap) -> Anchor? {
            let age = frame.time.subtractingReportingOverflow(origin.time)
            let travel = self.travel + distance
            guard !age.overflow, (0...2_000).contains(age.partialValue), travel <= 200 else { return nil }
            let pose = self.pose.projected(by: frame.position - origin.position)
            var result = self
            result.pathIsClear = pathIsClear && pose.isValid &&
                map.vectorMotionIsClear(from: projected.endpoint, to: pose.endpoint)
            result.projected = pose
            result.travel = travel
            return result
        }

        func hasNewMotion(at frame: Frame) -> Bool {
            frame.count > origin.count && frame.position.distance(to: origin.position) >= 35
        }
    }

    private struct Publication {
        let source: Source
        var anchor: Anchor
    }

    private var systemClock = LaneClock()
    private var correctedClock = LaneClock()
    private var previousFrame: Frame?
    private var references: [Anchor] = []
    private var lastOutput: Publication?
    private(set) var rejectsSupplement = false

    private let allowCurrentProposal: Bool

    init(allowCurrentProposal: Bool = false) {
        self.allowCurrentProposal = allowCurrentProposal
    }

    mutating func update(system: Lane, corrected: Lane, count: Int, map: WalkableMap) -> Selection? {
        rejectsSupplement = false
        let systemSegment = systemClock.accept(system, map: map)
        let correctedSegment = correctedClock.accept(corrected, map: map)
        let frame = Frame(time: system.tick.tMs, count: count, position: system.tick.position)
        let previous = previousFrame
        if previous.map({ frame.time > $0.time }) ?? true { previousFrame = frame }
        guard let systemSegment, count >= 0, count >= (previous?.count ?? 0) else {
            references.removeAll()
            lastOutput = nil
            return nil
        }

        let distance = previous.map { frame.position.distance(to: $0.position) } ?? 0
        if var output = lastOutput, let anchor = output.anchor.advanced(to: frame, by: distance, map: map) {
            output.anchor = anchor
            lastOutput = output
        } else {
            lastOutput = nil
        }

        let paired = correctedSegment == systemSegment && corrected.tick.tMs == frame.time &&
            corrected.tick.position == frame.position
        var eligibleProposal = system.proposal
        if paired {
            references = references.compactMap { reference in
                guard let advanced = reference.advanced(to: frame, by: distance, map: map),
                      advanced.pathIsClear else { return nil }
                return advanced
            }
            let confirmedSystem = system.isProjection ? nil : system.tracked
            if let currentSystem = confirmedSystem ?? system.proposal ?? system.tracked,
               conflictsWithReferences(currentSystem, map: map) {
                rejectsSupplement = true
                references.removeAll()
                // A conflicting proposal cannot authorize or seed a handoff.
                eligibleProposal = nil
            }
        } else {
            references.removeAll()
        }

        let correctedTrack = paired ? corrected.tracked : nil
        if let pose = system.tracked {
            if let correctedTrack, !VectorEvidenceTracker.compatible(pose, correctedTrack, map: map) {
                rejectsSupplement = true
                references.removeAll()
                return nil
            }
            guard let selection = publish(pose, from: .system, at: frame, map: map) else {
                rejectsSupplement = true
                references.removeAll()
                return nil
            }
            if paired, let evidence = system.isProjection ? eligibleProposal : pose {
                remember(evidence, at: frame)
            }
            return selection
        }

        if let correctedTrack, conflictsWithReferences(correctedTrack, map: map) ||
            system.proposal.map({ !VectorEvidenceTracker.compatible($0, correctedTrack, map: map) }) == true {
            rejectsSupplement = true
            references.removeAll()
            return nil
        }

        // A separate experiment admits same-tick agreement only when this
        // corrected pose is itself a newly verified forecast. A PDR extension
        // still needs an earlier system anchor and new motion.
        let concurrent = allowCurrentProposal && eligibleProposal != nil && !corrected.isProjection
        let corroborated = references.contains { $0.hasNewMotion(at: frame) }
        if paired, let proposal = eligibleProposal { remember(proposal, at: frame) }
        guard corroborated || concurrent, let correctedTrack else { return nil }
        guard let selection = publish(correctedTrack, from: .corrected, at: frame, map: map) else {
            rejectsSupplement = true
            references.removeAll()
            return nil
        }
        return selection
    }

    private func conflictsWithReferences(_ pose: Pose, map: WalkableMap) -> Bool {
        references.contains { !VectorEvidenceTracker.compatible($0.projected, pose, map: map) }
    }

    private mutating func remember(_ pose: Pose, at frame: Frame) {
        if references.count == Self.maxReferences { references.removeFirst() }
        references.append(Anchor(pose, at: frame))
    }

    private mutating func publish(_ pose: Pose, from source: Source, at frame: Frame,
                                  map: WalkableMap) -> Selection? {
        if let output = lastOutput, output.source != source {
            let anchor = output.anchor
            guard anchor.pathIsClear, VectorEvidenceTracker.compatible(anchor.projected, pose, map: map),
                  map.vectorMotionIsClear(from: anchor.pose.endpoint, to: pose.endpoint) else { return nil }
        }
        lastOutput = Publication(source: source, anchor: Anchor(pose, at: frame))
        return Selection(source: source, pose: pose)
    }
}
