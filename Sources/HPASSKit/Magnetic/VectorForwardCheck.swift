import Foundation

/// Reviews a frozen shortlist using only PDR and magnetic readings after its anchor.
struct VectorForwardCheck {
    enum Reason: String, Equatable {
        case noSeed = "no_seed"
        case insufficientMotion = "insufficient_motion"
        case invalidPDR = "invalid_pdr"
        case invalidPDRClock = "invalid_pdr_clock"
        case pdrGap = "pdr_gap"
        case motionLimit = "motion_limit"
        case insufficientPDRPoints = "insufficient_pdr_points"
        case invalidMagneticClock = "invalid_magnetic_clock"
        case imuGap = "imu_gap"
        case missingEndpointMagnetic = "missing_endpoint_magnetic"
        case insufficientMagnetic = "insufficient_magnetic"
        case invalidSeed = "invalid_seed"
        case seedGeometry = "seed_geometry"
        case seedMapCoverage = "seed_map_coverage"
        case seedPoorFit = "seed_poor_fit"
        case noRival = "no_rival"
        case rivalBetter = "rival_better"
        case rivalAmbiguous = "rival_ambiguous"
        case rivalMapCoverage = "rival_map_coverage"
        case confirmed
        case streamReset = "stream_reset"
        case waitingForField = "waiting_for_field"
        case resumed
        case interruptedRecovery = "interrupted_recovery"
        case outageLimit = "outage_limit"
        case capacityExceeded = "capacity_exceeded"
        case waitingForStep = "waiting_for_step"
        case singlePointLead = "single_point_lead"
        case finished
    }

    struct Verdict: Equatable {
        let reason: Reason
        let count: Int
        var allow: Bool { reason == .confirmed }
    }

    private struct Step {
        let offset: Point2
        let travelled: Double
        let sample: LocalVectorSample?
    }

    private struct Observation {
        let offset: Point2
        let field: SIMD3<Double>?
    }

    private struct Hypothesis {
        enum Geometry: Equatable { case clear, blocked, invalid }

        let pose: SegmentedVectorMatcher.Pose
        let biasUT: SIMD3<Double>
        let c: Double
        let s: Double
        private var lastPosition: Point2
        private(set) var geometry: Geometry = .clear

        init(_ fit: SegmentedVectorMatcher.Fit) {
            pose = fit.pose
            biasUT = fit.loss.biasUT
            let radians = pose.yawDeg.truncatingRemainder(dividingBy: 360) * (.pi / 180)
            c = cos(radians)
            s = sin(radians)
            lastPosition = pose.endpoint
        }

        func project(_ offset: Point2) -> Point2 {
            let rotated = Point2(c * offset.x - s * offset.y, s * offset.x + c * offset.y)
            return pose.endpoint + rotated * pose.scale
        }

        func rotate(_ field: SIMD3<Double>) -> SIMD3<Double> {
            SIMD3(c * field.x - s * field.y, s * field.x + c * field.y, field.z)
        }

        mutating func append(_ offset: Point2, isClear: (Point2, Point2) -> Bool) {
            guard geometry == .clear else { return }
            let position = project(offset)
            guard position.x.isFinite, position.y.isFinite else {
                geometry = .invalid
                return
            }
            // Check each raw PDR segment as it arrives, even through magnetic gaps.
            if !isClear(lastPosition, position) { geometry = .blocked }
            lastPosition = position
        }
    }

    private static let maxTicks = 4_096
    private static let minTravelCm = 120.0
    private static let maxTravelCm = 300.0
    private static let spacingCm = 35.0
    private static let minPoints = 3
    private static let minCoverage = 0.8
    private static let maxSampleAgeMs: Int64 = 250
    private static let maxPDRGapMs: Int64 = 2_000
    private static let maxFitUT = 6.0
    private static let minLeadUT = 0.5
    private static let minRelativeLead = 0.25

    private let origin: Point2
    private let segment: Int
    private let field: (Point2) -> SIMD3<Double>?
    private let isClear: (Point2, Point2) -> Bool
    private var hypotheses: [Hypothesis]
    private var lastTick: (tMs: Int64, position: Point2)
    private var latest: LocalVectorSample?
    private var sampleTravelCm = 0.0
    private var steps: [Step] = []
    private var ticks = 0
    private var totalCm = 0.0
    private var lastFreshCm = 0.0
    private var resumeTime: Int64?
    private(set) var finished = false

    /// Validated by the caller only on the tick returning a successful verdict.
    var projectedPose: SegmentedVectorMatcher.Pose {
        let seed = hypotheses[0]
        return .init(endpoint: seed.project(lastTick.position - origin),
                     yawDeg: seed.pose.yawDeg, scale: seed.pose.scale)
    }

    init?(tMs: Int64, position: Point2, segment: Int, result: SegmentedVectorMatcher.Result,
          field: @escaping (Point2) -> SIMD3<Double>?, isClear: @escaping (Point2, Point2) -> Bool) {
        guard result.status == .unique, (2...SegmentedVectorMatcher.maxSeeds).contains(result.ranked.count),
              position.x.isFinite, position.y.isFinite, segment >= 0,
              result.ranked.allSatisfy({ $0.pose.isValid && Self.isFinite($0.loss.biasUT) }),
              result.ranked.first?.loss.biasLimited == false else { return nil }
        origin = position
        self.segment = segment
        self.field = field
        self.isClear = isClear
        hypotheses = result.ranked.map(Hypothesis.init)
        lastTick = (tMs, position)
    }

    mutating func update(_ tick: VectorSequenceStream.Tick, bridgeMagneticGap: Bool = false,
                         advancedStep: Bool = true) -> Verdict {
        guard !finished else { return Verdict(reason: .finished, count: 0) }
        let resume = tick.didReset && tick.briefMagneticGap && bridgeMagneticGap
        guard !tick.didReset || resume else { return finish(.streamReset) }
        guard ticks < Self.maxTicks else { return finish(.capacityExceeded) }
        ticks += 1

        let tMs = tick.tMs
        let position = tick.position
        guard position.x.isFinite, position.y.isFinite else { return finish(.invalidPDR) }
        guard tMs > lastTick.tMs else { return finish(.invalidPDRClock) }
        let gap = tMs.subtractingReportingOverflow(lastTick.tMs)
        guard !gap.overflow, gap.partialValue <= Self.maxPDRGapMs else { return finish(.pdrGap) }

        var previous = lastTick.tMs
        var changedSegment = false
        for sample in tick.fresh {
            guard sample.tMs > previous, sample.tMs <= tMs else { return finish(.invalidMagneticClock) }
            previous = sample.tMs
            changedSegment = changedSegment || sample.segment != segment
        }
        guard !changedSegment else { return finish(.imuGap) }

        let offset = position - origin
        let movement = position.distance(to: lastTick.position)
        totalCm += movement
        let travelled = resumeTime == nil ? totalCm : (steps.last?.travelled ?? 0) + movement
        guard offset.x.isFinite, offset.y.isFinite, travelled.isFinite else { return finish(.invalidPDR) }
        // If the evidence window ends inside a blackout, carrying only
        // geometry to resumption must not depend on the PDR tick cadence.
        let waiting = bridgeMagneticGap && resumeTime == nil && tick.fresh.isEmpty &&
            totalCm - lastFreshCm <= 180 && travelled > Self.maxTravelCm
        guard totalCm <= 800, resume || waiting || travelled <= Self.maxTravelCm else {
            return finish(.motionLimit)
        }
        if tick.hasFreshEndpoint && !tick.fresh.isEmpty && !resume { lastFreshCm = totalCm }
        if resumeTime != nil || resume {
            // Recovery must be continuous. Detect a second hole even when its
            // two bounding samples arrive together between motion ticks.
            var previous = resume ? nil : (latest?.tMs ?? resumeTime)
            for sample in tick.fresh {
                if let previous {
                    let age = sample.tMs.subtractingReportingOverflow(previous)
                    if age.overflow || age.partialValue > Self.maxSampleAgeMs {
                        return finish(.interruptedRecovery)
                    }
                }
                previous = sample.tMs
            }
            guard resumeTime == nil || !resume, let previous else { return finish(.interruptedRecovery) }
            let age = tMs.subtractingReportingOverflow(previous)
            guard !age.overflow, age.partialValue <= Self.maxSampleAgeMs else { return finish(.interruptedRecovery) }
        }
        lastTick = (tMs, position)
        if let fresh = tick.fresh.last {
            latest = fresh
            // Interpolate along the current PDR edge to estimate lag in space.
            // At high speed a 250 ms old value can belong to a different step.
            let delay = Double(tMs - fresh.tMs) / Double(gap.partialValue)
            sampleTravelCm = totalCm - movement * delay
        }
        let sample = latest.flatMap { sample -> LocalVectorSample? in
            let age = tMs.subtractingReportingOverflow(sample.tMs)
            guard !age.overflow, (0...Self.maxSampleAgeMs).contains(age.partialValue),
                  totalCm - sampleTravelCm <= Self.spacingCm / 2,
                  Self.isFinite(sample.field) else { return nil }
            return sample
        }
        let isClear = self.isClear
        for index in hypotheses.indices { hypotheses[index].append(offset, isClear: isClear) }

        if waiting { return Verdict(reason: .waitingForField, count: 0) }
        if resume {
            // Follow every raw segment through the outage, but discard all
            // pre-outage observations. The resumption tick starts a new
            // evidence window and is never itself a vote. Poses remain frozen.
            guard totalCm - lastFreshCm <= 180, tick.hasFreshEndpoint, sample != nil else {
                return finish(.outageLimit)
            }
            guard hypotheses[0].geometry == .clear else { return finish(.seedGeometry) }
            steps.removeAll(keepingCapacity: true)
            latest = nil
            resumeTime = sample?.tMs
            return Verdict(reason: .resumed, count: 0)
        }
        steps.append(Step(offset: offset, travelled: travelled, sample: sample))
        let verdict = review(hasFreshEndpoint: tick.hasFreshEndpoint && !tick.fresh.isEmpty)
        if verdict.allow && !advancedStep {
            // No stored approval. The next step has to pass the review again.
            return Verdict(reason: .waitingForStep, count: verdict.count)
        }
        switch verdict.reason {
        case .invalidSeed, .seedGeometry, .noRival, .rivalBetter, .confirmed:
            finished = true
        default:
            break
        }
        return verdict
    }

    private mutating func finish(_ reason: Reason) -> Verdict {
        finished = true
        return Verdict(reason: reason, count: 0)
    }

    private func review(hasFreshEndpoint: Bool) -> Verdict {
        guard let endpoint = steps.last, endpoint.travelled >= Self.minTravelCm else {
            return Verdict(reason: .insufficientMotion, count: 0)
        }
        var kept = [endpoint]
        var lastTravelled = endpoint.travelled
        for step in steps.dropLast().reversed() {
            if step.travelled < Self.spacingCm { break }
            if lastTravelled - step.travelled >= Self.spacingCm {
                kept.append(step)
                lastTravelled = step.travelled
            }
        }
        guard kept.count >= Self.minPoints else { return Verdict(reason: .insufficientPDRPoints, count: 0) }
        let required = max(Self.minPoints, Int((Self.minCoverage * Double(kept.count)).rounded(.up)))

        // The latest reading may support a later step once, in chronological order.
        var lastUsedTime: Int64?
        var observedCount = 0
        let observations: [Observation] = kept.reversed().map { step in
            guard let sample = step.sample, sample.tMs != lastUsedTime else {
                return Observation(offset: step.offset, field: nil)
            }
            lastUsedTime = sample.tMs
            observedCount += 1
            return Observation(offset: step.offset, field: sample.field)
        }
        guard hasFreshEndpoint, observations.last?.field != nil else {
            return Verdict(reason: .missingEndpointMagnetic, count: observedCount)
        }
        guard observedCount >= required else { return Verdict(reason: .insufficientMagnetic, count: observedCount) }

        let seed = hypotheses[0]
        guard seed.geometry != .invalid else { return Verdict(reason: .invalidSeed, count: 0) }
        guard seed.geometry == .clear else { return Verdict(reason: .seedGeometry, count: 0) }
        let seedErrors = squaredErrors(for: seed, observations: observations)
        let covered = seedErrors.compactMap { $0 }
        let count = covered.count
        let endIndex = observations.count - 1
        guard seedErrors[endIndex] != nil, count >= required else {
            return Verdict(reason: .seedMapCoverage, count: count)
        }
        let seedSum = covered.reduce(0, +)
        guard seedSum.isFinite, Self.rms(seedSum, count: count) <= Self.maxFitUT else {
            return Verdict(reason: .seedPoorFit, count: count)
        }

        var compared = false
        var tied = false
        var singlePointLead = false
        var missingSupport = false
        for rival in hypotheses.dropFirst() {
            if rival.geometry == .blocked { continue }
            guard rival.geometry == .clear else {
                missingSupport = true
                continue
            }
            let rivalErrors = squaredErrors(for: rival, observations: observations)
            guard rivalErrors.allSatisfy({ $0?.isFinite ?? true }) else {
                missingSupport = true
                continue
            }
            // Use the same observations for both scores, including the endpoint.
            var commonCount = 0
            var commonSeedSum = 0.0
            var commonRivalSum = 0.0
            var strongestAdvantage = 0.0
            for (seedError, rivalError) in zip(seedErrors, rivalErrors) {
                guard let seedError, let rivalError else { continue }
                commonCount += 1
                commonSeedSum += seedError
                commonRivalSum += rivalError
                strongestAdvantage = max(strongestAdvantage, rivalError - seedError)
            }
            guard rivalErrors[endIndex] != nil, commonCount >= required,
                  commonSeedSum.isFinite, commonRivalSum.isFinite else {
                missingSupport = true
                continue
            }
            compared = true
            let seedScore = Self.rms(commonSeedSum, count: commonCount)
            let rivalScore = Self.rms(commonRivalSum, count: commonCount)
            if rivalScore < seedScore { return Verdict(reason: .rivalBetter, count: count) }
            // The sign of the lead must survive deletion of any single
            // observation. Otherwise wait for a second distinguishing point.
            if commonRivalSum - commonSeedSum <= strongestAdvantage + 1e-9 {
                singlePointLead = true
            }
            if rivalScore - seedScore <= max(Self.minLeadUT, Self.minRelativeLead * seedScore) { tied = true }
        }
        if tied { return Verdict(reason: .rivalAmbiguous, count: count) }
        if missingSupport { return Verdict(reason: .rivalMapCoverage, count: count) }
        guard compared else { return Verdict(reason: .noRival, count: count) }
        if singlePointLead { return Verdict(reason: .singlePointLead, count: count) }
        return Verdict(reason: .confirmed, count: count)
    }

    private func squaredErrors(for hypothesis: Hypothesis, observations: [Observation]) -> [Double?] {
        observations.map { observation in
            guard let observed = observation.field, let expected = field(hypothesis.project(observation.offset)) else {
                return nil
            }
            let residual = expected - hypothesis.rotate(observed) + hypothesis.biasUT
            return (residual * residual).sum()
        }
    }

    private static func rms(_ sum: Double, count: Int) -> Double {
        (sum / (3 * Double(count))).squareRoot()
    }

    private static func isFinite(_ field: SIMD3<Double>) -> Bool {
        field.x.isFinite && field.y.isFinite && field.z.isFinite
    }
}
