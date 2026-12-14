import Foundation

/// Companion system stream for an explicitly paired shadow evaluation. The
/// corrected and original sensor batches share a motion clock but have wholly
/// separate maps, pending forecasts and independently verified tracks.
struct VectorAssociationReplay {
    struct Report: Encodable {
        let system: VectorForwardReplay.Report
        let corrected: VectorForwardReplay.Report
        // Each source identifies a stored track or proposal on this frame.
        let selections: [String?]
        let currentSelections: [String?]
        let continuationSelections: [String?]
        let projections: Projections
    }

    /// True when a published track is propagated from an earlier confirmation.
    struct Projections: Encodable {
        var system: [Bool] = []
        var corrected: [Bool] = []
    }

    private enum Failure: Error { case invalidPair }
    private let map: WalkableMap
    private let index: VectorSequenceIndex
    private var stream: VectorSequenceStream
    private var review: VectorForwardReplay
    private var association = VectorCandidateAssociation()
    private var selections: [String?] = []
    private var current = VectorCandidateAssociation(allowCurrentProposal: true)
    private var currentSelections: [String?] = []
    private var continuation = VectorLocalContinuation()
    private var continuationSelections: [String?] = []
    private var projections = Projections()

    init(map: WalkableMap, index: VectorSequenceIndex, stream: VectorSequenceStream,
         field: SegmentedVectorField, bridgeMagneticGap: Bool) {
        self.map = map
        self.index = index
        self.stream = stream
        self.review = VectorForwardReplay(map: map, field: field, bridgeMagneticGap: bridgeMagneticGap,
                                         trackForecasts: true)
    }

    mutating func update(corrected: VectorCandidateAssociation.Lane, count: Int, imu: [IMUSample]) throws {
        let motion = corrected.tick
        guard let tick = stream.update(tMs: motion.tMs, position: motion.position,
                                       stepCount: count, imu: imu) else { throw Failure.invalidPair }
        let system = review.update(tick, count: count, index: index)
        let choice = association.update(system: system, corrected: corrected, count: count, map: map)
        selections.append(choice?.source.rawValue)
        let alternate = current.update(system: system, corrected: corrected, count: count, map: map)
        currentSelections.append(alternate?.source.rawValue)
        let continued = continuation.update(system: system, corrected: corrected, base: alternate,
                                            associationVeto: current.rejectsSupplement, count: count, map: map)
        continuationSelections.append(continued?.rawValue)
        projections.system.append(system.isProjection)
        projections.corrected.append(corrected.isProjection)
    }

    func report(corrected: VectorForwardReplay.Report) -> Report {
        Report(system: review.report, corrected: corrected, selections: selections,
               currentSelections: currentSelections, continuationSelections: continuationSelections,
               projections: projections)
    }
}
