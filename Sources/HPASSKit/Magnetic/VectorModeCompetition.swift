import Foundation

/// Compare modes using magnetic observations that arrived after fitting their poses.
struct VectorModeCompetition {
    typealias Fit = SegmentedVectorMatcher.Fit
    private typealias Pose = SegmentedVectorMatcher.Pose
    private typealias Mode = VectorModeFit.Mode

    struct Decision {
        let raw: Fit
        let local: Fit
        let evidenceCount: Int
        let accepted: Bool
        let offer: Fit?
    }

    private struct Frame {
        let time: Int64
        let position: Point2
        let count: Int
    }

    private struct Training {
        let time: Int64
        let sampleTime: Int64
        let arc: Double
        let sample: VectorModeFit.Sample
    }

    private struct Prediction {
        let pose: Pose
        let error: Double
    }

    private struct Evidence {
        let time: Int64
        let arc: Double
        let count: Int
        let rawError: Double
        let localError: Double
        let opponent: Double?
        let margin: Double
    }

    private static let maxFitUT = 6.0
    private static let remoteDistance = 220.0
    private static let slotSpacing = 35.0
    private static let evidenceLimit = 3
    private let fitter: VectorModeFit
    private let field: (Point2) -> SIMD3<Double>?
    private let allows: (Point2, Point2) -> Bool
    private var previous: Frame?
    private var lastSegment: Int?
    private var arc = 0.0
    private var training: [Training] = []
    private var frozen: [Mode] = []
    private var slotArc: Double?
    private var evidence: [Evidence] = []
    private var authorization: (time: Int64, arc: Double)?

    init(field: @escaping (Point2) -> SIMD3<Double>?, allows: @escaping (Point2, Point2) -> Bool) {
        fitter = VectorModeFit(field: field, allows: allows)
        self.field = field
        self.allows = allows
    }

    mutating func reset() {
        previous = nil
        lastSegment = nil
        arc = 0
        training.removeAll(keepingCapacity: true)
        clearCompetition()
    }

    mutating func update(tMs: Int64, position: Point2, count: Int, sample: LocalVectorSample?,
                         fits: [Fit], costs: [Double], veto: Bool) -> Decision? {
        guard !veto, count >= 0, position.x.isFinite, position.y.isFinite,
              fits.count <= 64, fits.count == costs.count, costs.allSatisfy(\.isFinite),
              fits.allSatisfy(Self.isValid) else {
            reset()
            return nil
        }

        let priorFrame = previous
        var offset = Point2.zero
        if let priorFrame {
            offset = position - priorFrame.position
            let travel = offset.length
            guard tMs > priorFrame.time, Self.within(tMs, since: priorFrame.time, limit: 1_500),
                  travel <= 180, (arc + travel).isFinite, count >= priorFrame.count else {
                reset()
                return nil
            }
            arc += travel
        }
        previous = Frame(time: tMs, position: position, count: count)

        guard let sample else {
            training.removeAll(keepingCapacity: true)
            clearCompetition()
            return nil
        }
        guard Self.within(tMs, since: sample.tMs, limit: 250), Self.isFinite(sample.field),
              lastSegment.map({ sample.segment == $0 }) ?? true,
              priorFrame.map({ sample.tMs > $0.time }) ?? true else {
            reset()
            return nil
        }
        lastSegment = sample.segment
        if let last = training.last, !Self.within(sample.tMs, since: last.sampleTime, limit: 800) {
            training.removeAll(keepingCapacity: true)
            clearCompetition()
        }
        training.append(Training(time: tMs, sampleTime: sample.tMs, arc: arc,
                                 sample: .init(position: position, field: sample.field)))
        while let first = training.first,
              training.count > SegmentedVectorMatcher.maxSamples || arc - first.arc > 250 ||
                !Self.within(tMs, since: first.time, limit: 8_000) {
            training.removeFirst()
        }

        guard !fits.isEmpty else {
            clearCompetition()
            return nil
        }
        let modes = fitter.select(samples: training.map(\.sample), fits: fits)
        guard let lead = modes.first else {
            clearCompetition()
            return nil
        }
        let atSlot = slotArc.map { arc - $0 >= Self.slotSpacing } ?? true
        if atSlot { slotArc = arc }
        defer { frozen = modes }

        guard let priorLead = frozen.first,
              let raw = predict(priorLead.raw, offset: offset, observed: sample.field),
              let local = predict(priorLead.local, offset: offset, observed: sample.field),
              matches(raw.pose, lead.raw.pose, radius: 100), matches(local.pose, lead.local.pose, radius: 150) else {
            clearEvidence()
            return Decision(raw: lead.raw, local: lead.local, evidenceCount: 0, accepted: false, offer: nil)
        }

        let margin = Self.costMargin(fits: fits, costs: costs, lead: lead.raw.pose)
        let rival = atSlot ? opponentError(against: raw.pose, offset: offset, observed: sample.field) : nil
        evidence.removeAll { !Self.within(tMs, since: $0.time, limit: 8_000) }
        if atSlot {
            evidence.append(Evidence(time: tMs, arc: arc, count: count, rawError: raw.error, localError: local.error,
                                     opponent: rival, margin: margin))
            if evidence.count > Self.evidenceLimit { evidence.removeFirst() }
        }

        let eligible = Self.isUsable(lead.raw) && Self.isUsable(lead.local) &&
            lead.raw.pose.endpoint.distance(to: lead.local.pose.endpoint) <= 100
        let accepted = eligible && atSlot && hasWinningEvidence(time: tMs, count: count)
        if accepted {
            authorization = (tMs, arc)
        } else if !eligible || !canContinue(time: tMs, margin: margin, rawError: raw.error,
                                           localError: local.error, atSlot: atSlot, opponent: rival) {
            authorization = nil
        }
        return Decision(raw: lead.raw, local: lead.local, evidenceCount: evidence.count, accepted: accepted,
                        offer: authorization == nil ? nil : lead.local)
    }

    private mutating func clearCompetition() {
        frozen.removeAll(keepingCapacity: true)
        slotArc = nil
        clearEvidence()
    }

    private mutating func clearEvidence() {
        evidence.removeAll(keepingCapacity: true)
        authorization = nil
    }

    private func predict(_ fit: Fit, offset: Point2, observed: SIMD3<Double>) -> Prediction? {
        let pose = fit.pose.projected(by: offset)
        guard pose.isValid, allows(fit.pose.endpoint, pose.endpoint),
              let expected = field(pose.endpoint), Self.isFinite(expected) else { return nil }
        let yaw = pose.yawDeg.truncatingRemainder(dividingBy: 360) * (.pi / 180)
        let c = cos(yaw), s = sin(yaw)
        let measured = SIMD3(c * observed.x - s * observed.y, s * observed.x + c * observed.y, observed.z)
        let residual = measured - expected - fit.loss.biasUT
        let error = ((residual * residual).sum() / 3).squareRoot()
        return error.isFinite ? Prediction(pose: pose, error: error) : nil
    }

    private func matches(_ prediction: Pose, _ current: Pose, radius: Double) -> Bool {
        let yaw = prediction.yawDeg.remainder(dividingBy: 360) - current.yawDeg.remainder(dividingBy: 360)
        return prediction.endpoint.distance(to: current.endpoint) <= radius &&
            abs(yaw.remainder(dividingBy: 360)) <= 30 && abs(prediction.scale - current.scale) <= 0.30 + 1e-9 &&
            allows(prediction.endpoint, current.endpoint)
    }

    private func opponentError(against leader: Pose, offset: Point2, observed: SIMD3<Double>) -> Double? {
        var best: Double?
        for mode in frozen.dropFirst() {
            for fit in [mode.raw, mode.local] {
                guard let rival = predict(fit, offset: offset, observed: observed),
                      leader.endpoint.distance(to: rival.pose.endpoint) > Self.remoteDistance else { continue }
                best = min(best ?? 12, rival.error)
            }
        }
        return best
    }

    private func hasWinningEvidence(time: Int64, count: Int) -> Bool {
        guard evidence.count == Self.evidenceLimit, let first = evidence.first, let latest = evidence.last,
              latest.time == time, arc - first.arc >= 70, count > first.count,
              let opponent = latest.opponent, latest.rawError < opponent, latest.localError < opponent else {
            return false
        }
        var leadingSum = 0.0, opposingSum = 0.0
        for slot in evidence {
            guard let rival = slot.opponent, slot.margin > 2,
                  slot.rawError <= Self.maxFitUT, slot.localError <= Self.maxFitUT else { return false }
            leadingSum += slot.rawError * slot.rawError + slot.localError * slot.localError
            opposingSum += rival * rival
        }
        let leading = (leadingSum / Double(2 * Self.evidenceLimit)).squareRoot()
        let opposing = (opposingSum / Double(Self.evidenceLimit)).squareRoot()
        return opposing - leading > max(0.5, 0.25 * leading)
    }

    private func canContinue(time: Int64, margin: Double, rawError: Double, localError: Double,
                             atSlot: Bool, opponent: Double?) -> Bool {
        guard let authorization, Self.within(time, since: authorization.time, limit: 2_000),
              arc - authorization.arc <= 200, margin > 1,
              rawError <= Self.maxFitUT, localError <= Self.maxFitUT else { return false }
        return !atSlot || (opponent.map { localError < $0 } ?? false)
    }

    private static func costMargin(fits: [Fit], costs: [Double], lead: Pose) -> Double {
        var rivalCost = Double.infinity
        for (fit, cost) in zip(fits.dropFirst(), costs.dropFirst())
            where lead.endpoint.distance(to: fit.pose.endpoint) > remoteDistance {
            rivalCost = min(rivalCost, cost)
        }
        return rivalCost - costs[0]
    }

    private static func isValid(_ fit: Fit) -> Bool {
        fit.pose.isValid && (0.5...1.5).contains(fit.pose.scale) &&
            fit.loss.scoreUT.isFinite && fit.loss.scoreUT >= 0 && isFinite(fit.loss.biasUT)
    }

    private static func isUsable(_ fit: Fit) -> Bool {
        fit.loss.scoreUT <= maxFitUT && !fit.loss.biasLimited && length(fit.loss.biasUT) < 8 - 1e-9
    }

    private static func length(_ vector: SIMD3<Double>) -> Double {
        hypot(hypot(vector.x, vector.y), vector.z)
    }

    private static func isFinite(_ vector: SIMD3<Double>) -> Bool {
        vector.x.isFinite && vector.y.isFinite && vector.z.isFinite
    }

    private static func within(_ time: Int64, since earlier: Int64, limit: Int64) -> Bool {
        let age = time.subtractingReportingOverflow(earlier)
        return !age.overflow && (0...limit).contains(age.partialValue)
    }
}
