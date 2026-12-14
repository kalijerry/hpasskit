import Foundation

/// Causal shadow paths in a gravity-aligned PDR frame.
struct VectorPathBank {
    typealias Fit = SegmentedVectorMatcher.Fit
    typealias Pose = SegmentedVectorMatcher.Pose

    struct Decisions {
        let ranked: Fit?
        let guarded: Fit?
    }

    private static let maxProposals = 15
    private static let maxPaths = 64
    private static let maxEvidence = 12
    private static let maxPathAgeMs: Int64 = 4_000
    private static let maxPathTravel = 400.0
    private static let maxAdaptiveAgeMs: Int64 = 24_000
    private static let maxAdaptiveTravel = 1_800.0
    private static let maxRenewalAgeMs: Int64 = 3_000
    private static let maxRenewalTravel = 300.0
    private static let slotSpacing = 35.0
    private static let maxFitUT = 6.0
    private static let remoteDistance = 220.0

    private struct Frame {
        let time: Int64
        let position: Point2
        let count: Int
        let segment: Int
    }

    private struct Evidence {
        let time: Int64
        let arc: Double
        let strides: Int
        let error: Double
    }

    private struct Path {
        var fit: Fit
        var cost: Double
        var time: Int64
        var arc: Double
        var evidence: [Evidence] = []
        var renewal: (time: Int64, arc: Double)? = nil

        var endpoint: Point2 { fit.pose.endpoint }
    }

    private let field: (Point2) -> SIMD3<Double>?
    private let allows: (Point2, Point2) -> Bool
    private let adaptive: Bool
    private let motionBranches: Bool
    private var paths: [Path] = []
    private var previous: Frame?
    private var slotArc: Double?
    private var lastReading: Int64?
    private var bendMeter = VectorBendMeter()
    private var accumulatedTurn = 0.0
    private var lastBranchArc = 0.0
    private var arc = 0.0
    private var strides = 0
    private var modeCompetition: VectorModeCompetition?
    private(set) var modeDecision: VectorModeCompetition.Decision?

    var activeCount: Int { paths.count }

    var frozenChallenged: Bool {
        guard let leader = paths.first else { return true }
        for rival in paths.dropFirst() where rival.endpoint.distance(to: leader.endpoint) > Self.remoteDistance {
            if rival.cost - leader.cost <= 1 { return true }
            let count = min(4, min(leader.evidence.count, rival.evidence.count))
            guard count >= 2 else { continue }
            let leading = leader.evidence.suffix(count), opposing = rival.evidence.suffix(count)
            guard Self.sameTimes(leading, opposing) else { return true }
            let rivalRMS = Self.rms(opposing)
            if rivalRMS.isFinite && Self.rms(leading) - rivalRMS > Self.requiredLead(rivalRMS) { return true }
        }
        return false
    }

    init(field: @escaping (Point2) -> SIMD3<Double>?, allows: @escaping (Point2, Point2) -> Bool,
         adaptive: Bool = false, motionBranches: Bool = true, modeCompetition: Bool = false) {
        self.field = field
        self.allows = allows
        self.adaptive = adaptive
        self.motionBranches = adaptive && motionBranches
        self.modeCompetition = modeCompetition ? VectorModeCompetition(field: field, allows: allows) : nil
    }

    mutating func update(tMs: Int64, position: Point2, count: Int, proposals: [Fit], sample: LocalVectorSample?,
                         valid: Bool = true, segment: Int, veto: Bool = false, alias: Bool = false) -> Decisions {
        guard valid, !alias, count >= 0, proposals.count <= Self.maxProposals,
              position.x.isFinite, position.y.isFinite else { return reset() }
        let frame = Frame(time: tMs, position: position, count: count, segment: segment)
        if let previous {
            let offset = position - previous.position
            let travel = offset.length
            guard Self.elapsed(tMs, after: previous.time, within: 1_500), tMs > previous.time,
                  count >= previous.count, segment == previous.segment, travel <= 180 else { return reset() }
            arc += travel
            if count > previous.count { strides += 1 }
            if motionBranches { accumulatedTurn += bendMeter.update(dxCm: offset.x, dyCm: offset.y) }
            advance(to: tMs, offset: offset)
        }

        if adaptive {
            // Expire comparison samples even while there is no magnetometer
            // callback. The physical paths and their support clocks remain.
            let stale = lastReading.map { !Self.elapsed(sample?.tMs ?? tMs, after: $0, within: 800) } ?? false
            if veto || stale { clearEvidence() }
        }
        var atSlot = false
        if let sample {
            guard sample.segment == segment, Self.elapsed(tMs, after: sample.tMs, within: 250),
                  previous.map({ sample.tMs > $0.time }) ?? true, Self.isFinite(sample.field) else { return reset() }
            if adaptive { lastReading = sample.tMs }
            atSlot = slotArc.map { arc - $0 >= Self.slotSpacing } ?? true
            if atSlot {
                observe(sample.field, at: tMs, renews: adaptive && !veto)
                slotArc = arc
            }
            associate(proposals, at: tMs, inherits: atSlot, branches: motionBranches && atSlot && !veto)
        }
        if adaptive && veto { clearEvidence() }
        previous = frame
        let leader = sample == nil ? nil : paths.first
        let checked = atSlot && !veto ? leader.flatMap { guarded($0, at: tMs) } : nil
        if modeCompetition != nil {
            let fits = paths.map(\.fit), costs = paths.map(\.cost)
            modeDecision = modeCompetition?.update(tMs: tMs, position: position, count: count, sample: sample,
                                                   fits: fits, costs: costs, veto: veto)
        }
        return Decisions(ranked: leader?.fit, guarded: checked)
    }

    private mutating func reset() -> Decisions {
        paths.removeAll()
        previous = nil
        slotArc = nil
        lastReading = nil
        bendMeter.reset()
        accumulatedTurn = 0
        lastBranchArc = 0
        arc = 0
        strides = 0
        modeCompetition?.reset()
        modeDecision = nil
        return Decisions(ranked: nil, guarded: nil)
    }

    private mutating func advance(to time: Int64, offset: Point2) {
        paths = paths.compactMap { path in
            guard survives(path, at: time),
                  let next = VectorPathAssociation.advance(pose: Self.associationPose(path.fit.pose),
                                                           dx: offset.x, dy: offset.y) else { return nil }
            let endpoint = Point2(next.x, next.y)
            guard allows(path.endpoint, endpoint) else { return nil }
            let pose = Pose(endpoint: endpoint, yawDeg: next.yaw, scale: next.scale)
            var moved = path
            moved.fit = Fit(seedIndex: path.fit.seedIndex, pose: pose, correction: path.fit.correction, loss: path.fit.loss)
            return moved
        }
    }

    private func survives(_ path: Path, at time: Int64) -> Bool {
        let travel = arc - path.arc
        if Self.elapsed(time, after: path.time, within: Self.maxPathAgeMs), travel <= Self.maxPathTravel { return true }
        guard adaptive, let renewal = path.renewal else { return false }
        return Self.elapsed(time, after: path.time, within: Self.maxAdaptiveAgeMs) && travel <= Self.maxAdaptiveTravel &&
            Self.elapsed(time, after: renewal.time, within: Self.maxRenewalAgeMs) && arc - renewal.arc <= Self.maxRenewalTravel
    }

    private mutating func clearEvidence() {
        for i in paths.indices { paths[i].evidence.removeAll(keepingCapacity: true) }
    }

    private mutating func observe(_ observed: SIMD3<Double>, at time: Int64, renews: Bool) {
        for i in paths.indices {
            var path = paths[i]
            if let last = path.evidence.last,
               !Self.elapsed(time, after: last.time, within: 2_000) || arc - last.arc > 200 {
                path.evidence.removeAll(keepingCapacity: true)
            }
            let error = predictionError(path, observed: observed)
            let normalized = min(2, error / 4)
            path.cost = 0.92 * path.cost + (normalized * normalized - 1.5)
            if path.evidence.count == Self.maxEvidence { path.evidence.removeFirst() }
            path.evidence.append(Evidence(time: time, arc: arc, strides: strides, error: error))
            if renews {
                let recent = path.evidence.suffix(3)
                if recent.count == 3, let first = recent.first, arc - first.arc >= 70,
                   strides > first.strides, recent.allSatisfy({ $0.error <= Self.maxFitUT }) {
                    path.renewal = (time, arc)
                }
            }
            paths[i] = path
        }
    }

    private func predictionError(_ path: Path, observed: SIMD3<Double>) -> Double {
        guard let expected = field(path.endpoint), Self.isFinite(expected) else { return .infinity }
        let radians = path.fit.pose.yawDeg.remainder(dividingBy: 360) * (.pi / 180)
        let c = cos(radians), s = sin(radians)
        let measured = SIMD3(c * observed.x - s * observed.y, s * observed.x + c * observed.y, observed.z)
        let residual = measured - expected - path.fit.loss.biasUT
        let error = ((residual * residual).sum() / 3).squareRoot()
        return error.isFinite ? error : .infinity
    }

    private mutating func associate(_ proposals: [Fit], at time: Int64, inherits: Bool, branches: Bool) {
        let seeds = proposals.filter {
            $0.pose.isValid && (0.5...1.5).contains($0.pose.scale) &&
                $0.loss.scoreUT.isFinite && $0.loss.scoreUT >= 0 && Self.isFinite($0.loss.biasUT) &&
                allows($0.pose.endpoint, $0.pose.endpoint)
        }
        let links: [VectorPathAssociation.Link?]
        if inherits {
            guard let associated = VectorPathAssociation.parents(predictions: paths.map { Self.associationPose($0.fit.pose) },
                                                                 costs: paths.map(\.cost),
                                                                 proposals: seeds.map { Self.associationPose($0.pose) },
                                                                 allows: { allows(Point2($0.x, $0.y), Point2($1.x, $1.y)) }) else { return }
            links = associated
        } else {
            links = Array(repeating: nil, count: seeds.count)
        }

        let new = zip(seeds, links).map { fit, link -> Path in
            let score = fit.loss.scoreUT
            if let link, link.cost < score, score <= Self.maxFitUT {
                return Path(fit: fit, cost: link.cost, time: time, arc: arc, evidence: paths[link.index].evidence)
            }
            return Path(fit: fit, cost: score, time: time, arc: arc)
        }
        let motion = branches ? forkMotion() : []
        let ordered = (paths + new + motion).sorted { $0.cost < $1.cost }
        var unique: [Path] = []
        for path in ordered where !unique.contains(where: { Self.isDuplicate(path.fit.pose, $0.fit.pose) }) {
            unique.append(path)
        }
        if unique.count > Self.maxPaths {
            var modes: [Path] = []
            var rest: [Path] = []
            for path in unique {
                if modes.contains(where: { $0.endpoint.distance(to: path.endpoint) <= 100 }) {
                    rest.append(path)
                } else {
                    modes.append(path)
                }
            }
            unique = (modes + rest).prefix(Self.maxPaths).sorted { $0.cost < $1.cost }
        }
        paths = unique
    }

    private mutating func forkMotion() -> [Path] {
        let turn = abs(accumulatedTurn)
        guard arc - lastBranchArc >= 120 || turn >= 25 else { return [] }
        let delta = min(12, 6 + turn / 15)
        var selected: [Point2] = []
        var branches: [Path] = []
        for path in paths {
            let fit = path.fit
            guard path.evidence.count >= 2, let latest = path.evidence.last, latest.error <= Self.maxFitUT,
                  fit.loss.scoreUT <= Self.maxFitUT, !fit.loss.biasLimited,
                  selected.allSatisfy({ $0.distance(to: path.endpoint) > 100 }) else { continue }
            selected.append(path.endpoint)
            let yaw = fit.pose.yawDeg, scale = fit.pose.scale
            for (adjustedYaw, adjustedScale) in [(yaw + delta, scale), (yaw - delta, scale),
                                                   (yaw, scale + 0.075), (yaw, scale - 0.075)] {
                guard (0.5...1.5).contains(adjustedScale) else { continue }
                var branch = path
                let pose = Pose(endpoint: path.endpoint, yawDeg: adjustedYaw, scale: adjustedScale)
                branch.fit = Fit(seedIndex: fit.seedIndex, pose: pose, correction: fit.correction, loss: fit.loss)
                branch.cost += 0.5
                branch.evidence = []
                branches.append(branch)
            }
            if selected.count == 4 { break }
        }
        if !branches.isEmpty {
            accumulatedTurn = 0
            lastBranchArc = arc
        }
        return branches
    }

    private func guarded(_ leader: Path, at time: Int64) -> Fit? {
        let history = leader.evidence.suffix(6)
        guard history.count >= 4, let first = history.first, history.last?.time == time, leader.time != time,
              arc - first.arc >= 120, strides - first.strides >= 2,
              leader.fit.loss.scoreUT <= Self.maxFitUT, !leader.fit.loss.biasLimited,
              Self.rms(history) <= Self.maxFitUT, history.suffix(4).allSatisfy({ $0.error <= 2 * Self.maxFitUT }) else {
            return nil
        }
        let rivals = paths.filter { $0.endpoint.distance(to: leader.endpoint) > Self.remoteDistance }
        guard let rivalCost = rivals.map(\.cost).min(), rivalCost - leader.cost > 1 else { return nil }

        var compared = false
        for rival in rivals {
            let count = min(history.count, rival.evidence.count)
            if count < 2 {
                let score = leader.fit.loss.scoreUT
                if rival.fit.loss.scoreUT <= score + Self.requiredLead(score) { return nil }
                continue
            }
            let a = history.suffix(count), b = rival.evidence.suffix(count)
            let recentA = a.suffix(4), recentB = b.suffix(4)
            let recentRival = Self.rms(recentB)
            guard Self.sameTimes(recentA, recentB), recentRival.isFinite, recentRival > Self.rms(recentA) else { return nil }
            guard count >= 4 else { continue }
            guard Self.sameTimes(a, b), Self.wins(a, b) else { return nil }
            for (i, j) in zip(a.indices, b.indices) {
                guard Self.wins(a, b, omitting: (i, j)) else { return nil }
            }
            compared = true
        }
        return compared ? leader.fit : nil
    }

    private static func sameTimes(_ a: ArraySlice<Evidence>, _ b: ArraySlice<Evidence>) -> Bool {
        zip(a, b).allSatisfy { left, right in left.time == right.time }
    }

    private static func wins(_ a: ArraySlice<Evidence>, _ b: ArraySlice<Evidence>,
                             omitting: (Int, Int)? = nil) -> Bool {
        let score = rms(a, omitting: omitting?.0)
        let rival = rms(b, omitting: omitting?.1)
        return rival.isFinite && rival - score > requiredLead(score)
    }

    private static func rms(_ evidence: ArraySlice<Evidence>, omitting: Int? = nil) -> Double {
        var squared = 0.0
        for i in evidence.indices where i != omitting { squared += evidence[i].error * evidence[i].error }
        return (squared / Double(evidence.count - (omitting == nil ? 0 : 1))).squareRoot()
    }

    private static func requiredLead(_ score: Double) -> Double { max(0.5, 0.25 * score) }

    private static func isDuplicate(_ a: Pose, _ b: Pose) -> Bool {
        let yaw = a.yawDeg.remainder(dividingBy: 360) - b.yawDeg.remainder(dividingBy: 360)
        return a.endpoint.distance(to: b.endpoint) <= 15 && abs(yaw.remainder(dividingBy: 360)) <= 5 &&
            abs(a.scale - b.scale) <= 0.05 + 1e-9
    }

    private static func associationPose(_ pose: Pose) -> VectorPathAssociation.Pose {
        .init(x: pose.endpoint.x, y: pose.endpoint.y, yaw: pose.yawDeg, scale: pose.scale)
    }

    private static func isFinite(_ vector: SIMD3<Double>) -> Bool {
        vector.x.isFinite && vector.y.isFinite && vector.z.isFinite
    }

    private static func elapsed(_ time: Int64, after earlier: Int64, within limit: Int64) -> Bool {
        let gap = time.subtractingReportingOverflow(earlier)
        return !gap.overflow && (0...limit).contains(gap.partialValue)
    }
}
