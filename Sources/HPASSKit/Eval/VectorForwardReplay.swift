import Foundation

/// Offline shadow measurements. The optional tracker tests how long a
/// verified prediction remains useful. None of the estimates control the app.
struct VectorForwardReplay {
    struct Report: Encodable {
        var tracking: Bool?
        var ticks: [Row] = []
        var stages: [String: Int] = [:]
        var reviews: [String: Int] = [:]
        var opened = 0
        var expired = 0
        var skippedAtCapacity = 0
        var conflictingTicks = 0
        var pendingAtEnd = 0
    }

    struct Row: Encodable {
        let t: Int64
        let proposal: [Double]?
        let projected: [Double]?
        let corroborated: [Double]?
        let tracked: [Double]?
    }

    private struct Pending {
        let tMs: Int64
        var evidenceStart: Int64
        var count: Int
        var review: VectorForwardCheck
    }

    private let map: WalkableMap
    private let field: SegmentedVectorField
    private let bridgeMagneticGap: Bool
    private let aliasGuard: SegmentedVectorAliasGuard?
    private var tracker = VectorEvidenceTracker()
    private var pending: [Pending] = []
    private(set) var report = Report()

    init(map: WalkableMap, field: SegmentedVectorField, bridgeMagneticGap: Bool = false,
         trackForecasts: Bool = false) {
        aliasGuard = trackForecasts ? SegmentedVectorAliasGuard(field: field, widthCm: map.widthCm,
                                                               heightCm: map.heightCm) : nil
        self.bridgeMagneticGap = bridgeMagneticGap
        self.map = map
        self.field = field
        if trackForecasts { report.tracking = true }
    }

    private func compatible(_ a: SegmentedVectorMatcher.Pose, _ b: SegmentedVectorMatcher.Pose) -> Bool {
        VectorEvidenceTracker.compatible(a, b, map: map)
    }

    @discardableResult
    mutating func update(_ tick: VectorSequenceStream.Tick, count: Int,
                         index: VectorSequenceIndex) -> VectorCandidateAssociation.Lane {
        // Advance all older cohorts before opening a new one. A clock, a bias
        // and a set of opponents belong to exactly one cohort for its lifetime.
        var passed: [SegmentedVectorMatcher.Pose] = []
        var frozenAt: [Int64] = []
        var next: [Pending] = []
        for var item in pending {
            let age = tick.tMs.subtractingReportingOverflow(item.tMs)
            guard !age.overflow, age.partialValue <= 6_500 else {
                report.expired += 1
                continue
            }
            let verdict = item.review.update(tick, bridgeMagneticGap: bridgeMagneticGap,
                                             advancedStep: count > item.count)
            if verdict.reason == .resumed {
                item.count = count
                item.evidenceStart = tick.tMs
            }
            report.reviews[verdict.reason.rawValue, default: 0] += 1
            if verdict.allow {
                frozenAt.append(item.evidenceStart)
                passed.append(item.review.projectedPose)
            }
            if !item.review.finished { next.append(item) }
        }
        pending = next

        var result = tick.proposalResult(index: index, field: field, map: map)
        let tracking = report.tracking == true
        var veto: String?
        if tracking, let fit = result?.estimate {
            let samples = tick.query.samples
            let path = SegmentedVectorMatcher.Path(samples: samples, split: SegmentedVectorMatcher.motionKnot(samples: samples))
            let decision = path.flatMap { aliasGuard?.check(path: $0, lead: fit) }
            switch decision {
            case .noCopyFound: break
            case .equivalent: veto = "remoteAlias"
            case .budgetExceeded: veto = "aliasBudget"
            case .incompleteCoverage, nil: veto = "aliasCoverage"
            }
            if veto != nil { result = nil }
        }
        let stage: String
        if let veto {
            stage = veto
        } else if let reason = tick.query.reason {
            stage = reason.rawValue
        } else if !tick.hasFreshEndpoint {
            stage = "noFreshEndpoint"
        } else if let result {
            stage = String(describing: result.status)
        } else {
            stage = "geometry"
        }
        report.stages[stage, default: 0] += 1
        if let result, let review = tick.beginForwardCheck(result: result, field: field, map: map) {
            if pending.count < 24 {
                pending.append(Pending(tMs: tick.tMs, evidenceStart: tick.tMs, count: count, review: review))
                report.opened += 1
            } else {
                report.skippedAtCapacity += 1
            }
        }
        report.pendingAtEnd = pending.count

        // Overlapping confirmations cannot vote. Any inconsistent pair vetoes
        // this tick. Score the earliest surviving prediction separately from
        // the new fit, which has already seen the suffix used for confirmation.
        let conflict = passed.indices.contains { i in
            passed[..<i].contains { !compatible(passed[i], $0) }
        }
        if conflict { report.conflictingTicks += 1 }
        let projected = conflict ? nil : passed.first
        let proposal = result?.estimate?.pose
        let corroborated = proposal.flatMap { pose in
            projected != nil && passed.allSatisfy { compatible(pose, $0) } ? pose : nil
        }
        func point(_ pose: SegmentedVectorMatcher.Pose) -> [Double] {
            [pose.endpoint.x, pose.endpoint.y]
        }
        var tracked: [Double]?
        let reject = conflict || veto != nil || stage == "geometry" ||
            (projected != nil && proposal != nil && corroborated == nil)
        if tracking {
            let unresolved = result?.status == .ambiguous || result?.status == .biasLimited
            let minimum = tracker.earliestEvidenceStart ?? .min
            let chosen = frozenAt.firstIndex { $0 >= minimum } ?? passed.indices.first
            let estimate = tracker.update(tick, count: count, forecast: chosen.map { passed[$0] },
                                          frozenAt: chosen.map { frozenAt[$0] }, proposal: proposal,
                                          veto: reject, unresolved: unresolved, map: map)
            tracked = estimate.map { [$0.x, $0.y] }
        }
        report.ticks.append(Row(t: tick.tMs, proposal: proposal.map(point),
                                projected: projected.map(point), corroborated: corroborated.map(point),
                                tracked: tracked))
        // Only the guarded replay checks remote aliases. Never authorize a handoff
        // from an unguarded shortlist, or substitute a proposal for a tracked pose.
        return .init(tick: tick, tracked: tracker.trackedPose, proposal: tracking ? proposal : nil,
                     // A passed prediction that this tracker could not accept
                     // must not be overridden with an older cross-stream anchor.
                     veto: !tracking || reject || (projected != nil && tracked == nil),
                     isProjection: tracked != nil && tracker.earliestEvidenceStart != tick.tMs)
    }
}
