import Foundation

/// Rechecks a frozen confirmation against fresh fields after a magnetic gap.
struct VectorFrozenRecheck {
    typealias Fit = SegmentedVectorMatcher.Fit
    typealias Pose = SegmentedVectorMatcher.Pose

    private struct Frame {
        let time: Int64
        let position: Point2
        let arc: Double
        let strides: Int
    }

    private struct Root {
        let fit: Fit
        let origin: Frame
        var prediction: Pose
        var recovering = false
        var evidence: [(arc: Double, strides: Int)] = []
        var lastMatch: Int64?

        init(_ fit: Fit, at origin: Frame) {
            self.fit = fit
            self.origin = origin
            prediction = fit.pose
        }

        mutating func clearEvidence() {
            evidence.removeAll(keepingCapacity: true)
            lastMatch = nil
        }
    }

    private let field: (Point2) -> SIMD3<Double>?
    private let allows: (Point2, Point2) -> Bool
    private var root: Root?
    private var previous: Frame?

    init(field: @escaping (Point2) -> SIMD3<Double>?, allows: @escaping (Point2, Point2) -> Bool) {
        self.field = field
        self.allows = allows
    }

    mutating func update(tMs: Int64, position: Point2, arc: Double, strides: Int, leader: Fit?,
                         challenged: Bool, visible: Fit?, sample: LocalVectorSample?, valid: Bool,
                         veto: Bool, gap: Bool) -> Fit? {
        guard valid, !veto, position.x.isFinite, position.y.isFinite, arc.isFinite, arc >= 0, strides >= 0 else {
            return reset()
        }
        if let previous {
            guard let interval = Self.elapsed(tMs, since: previous.time), interval > 0,
                  arc >= previous.arc, strides >= previous.strides else { return reset() }
        }
        if let sample {
            guard Self.elapsed(tMs, since: sample.tMs) != nil, Self.isFinite(sample.field) else { return reset() }
        }
        let frame = Frame(time: tMs, position: position, arc: arc, strides: strides)
        previous = frame

        if let visible {
            guard Self.isValid(visible), allows(visible.pose.endpoint, visible.pose.endpoint) else { return reset() }
            root = Root(visible, at: frame)
            return visible
        }
        guard var held = root else { return nil }
        let predicted = held.fit.pose.projected(by: position - held.origin.position)
        guard let age = Self.elapsed(tMs, since: held.origin.time), age <= 4_000, arc - held.origin.arc <= 350,
              predicted.isValid, allows(held.prediction.endpoint, predicted.endpoint) else {
            root = nil
            return nil
        }
        held.prediction = predicted
        if gap {
            held.recovering = true
            held.clearEvidence()
        }
        let supported = held.recovering && recheck(&held, at: frame, leader: leader, challenged: challenged, sample: sample)
        root = held
        guard supported else { return nil }
        return Fit(seedIndex: held.fit.seedIndex, pose: predicted, correction: held.fit.correction, loss: held.fit.loss)
    }

    private mutating func reset() -> Fit? {
        root = nil
        previous = nil
        return nil
    }

    private func recheck(_ held: inout Root, at frame: Frame, leader: Fit?, challenged: Bool,
                         sample: LocalVectorSample?) -> Bool {
        if let sample {
            guard !challenged, let leader, matches(held, leader: leader, observed: sample.field) else {
                held.clearEvidence()
                return false
            }
            held.lastMatch = frame.time
            if held.evidence.last.map({ frame.arc - $0.arc >= 18 }) ?? true {
                if held.evidence.count == 6 { held.evidence.removeFirst() }
                held.evidence.append((frame.arc, frame.strides))
            }
        } else {
            guard let last = held.lastMatch, let age = Self.elapsed(frame.time, since: last), age <= 350 else {
                held.clearEvidence()
                return false
            }
        }
        guard held.evidence.count >= 3, let first = held.evidence.first, let last = held.evidence.last else { return false }
        return last.arc - first.arc >= 35 && last.strides > first.strides
    }

    private func matches(_ held: Root, leader: Fit, observed: SIMD3<Double>) -> Bool {
        let predicted = held.prediction
        guard Self.isValid(leader), leader.loss.scoreUT <= 6, !leader.loss.biasLimited,
              predicted.endpoint.distance(to: leader.pose.endpoint) <= 100,
              Self.yawGap(predicted, leader.pose) <= 25,
              allows(predicted.endpoint, leader.pose.endpoint), let expected = field(predicted.endpoint),
              Self.isFinite(expected) else { return false }
        let yaw = predicted.yawDeg.truncatingRemainder(dividingBy: 360) * (.pi / 180)
        let c = cos(yaw), s = sin(yaw)
        let measured = SIMD3(c * observed.x - s * observed.y, s * observed.x + c * observed.y, observed.z)
        let residual = expected - measured + held.fit.loss.biasUT
        let rms = ((residual * residual).sum() / 3).squareRoot()
        return rms.isFinite && rms <= 6
    }

    private static func yawGap(_ a: Pose, _ b: Pose) -> Double {
        let delta = a.yawDeg.remainder(dividingBy: 360) - b.yawDeg.remainder(dividingBy: 360)
        return abs(delta.remainder(dividingBy: 360))
    }

    private static func isValid(_ fit: Fit) -> Bool {
        fit.pose.isValid && fit.loss.scoreUT.isFinite && fit.loss.scoreUT >= 0 && isFinite(fit.loss.biasUT) &&
            fit.correction.yawDeg.isFinite && fit.correction.scale.isFinite
    }

    private static func isFinite(_ vector: SIMD3<Double>) -> Bool {
        vector.x.isFinite && vector.y.isFinite && vector.z.isFinite
    }

    private static func elapsed(_ time: Int64, since earlier: Int64) -> Int64? {
        let interval = time.subtractingReportingOverflow(earlier)
        guard !interval.overflow, interval.partialValue >= 0 else { return nil }
        return interval.partialValue
    }
}
