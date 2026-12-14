import Foundation

/// Refines visible upstream poses against a dense, causal window in the local PDR frame.
struct VectorResidualTracker {
    typealias Pose = SegmentedVectorMatcher.Pose

    private struct Frame {
        let time: Int64
        let position: Point2
        let count: Int
        let segment: Int
    }

    private struct Measurement {
        let frameTime: Int64
        let sampleTime: Int64
        let arc: Double
        let sample: SegmentedVectorMatcher.Sample
    }

    private let fitter: VectorResidualFit
    private let field: (Point2) -> SIMD3<Double>?
    private let allows: (Point2, Point2) -> Bool
    private var previous: Frame?
    private var history: [Measurement] = []
    private var arc = 0.0
    private var outputs: (refined: Pose?, tracking: Pose?) = (nil, nil)
    private(set) var preview: VectorMotionPreview?

    init(field: @escaping (Point2) -> SIMD3<Double>?, allows: @escaping (Point2, Point2) -> Bool) {
        fitter = VectorResidualFit(field: field, allows: allows)
        self.field = field
        self.allows = allows
    }

    mutating func update(tMs: Int64, position: Point2, count: Int, sample: LocalVectorSample?,
                         visible: Pose?, valid: Bool, segment: Int, veto: Bool) -> (refined: Pose?, tracking: Pose?) {
        guard valid, !veto, count >= 0, position.x.isFinite, position.y.isFinite,
              visible.map({ $0.isValid && (0.5...1.5).contains($0.scale) && allows($0.endpoint, $0.endpoint) }) ?? true
        else { return reset() }

        let previousPosition = previous?.position
        var elapsed: Int64 = 0
        if let previous {
            let (interval, overflow) = tMs.subtractingReportingOverflow(previous.time)
            let travel = position.distance(to: previous.position)
            guard !overflow, interval > 0, interval <= 1_500, travel <= 180,
                  count >= previous.count, segment == previous.segment else { return reset() }
            elapsed = interval
            arc += travel
        }

        if let sample {
            guard sample.segment == segment, Self.isWithin(tMs, of: sample.tMs, age: 250),
                  previous.map({ sample.tMs > $0.time }) ?? true,
                  sample.field.x.isFinite, sample.field.y.isFinite, sample.field.z.isFinite else { return reset() }
            if let last = history.last, !Self.isWithin(sample.tMs, of: last.sampleTime, age: 800) {
                clearHistory()
            }
            history.append(Measurement(frameTime: tMs, sampleTime: sample.tMs, arc: arc,
                                       sample: .init(position: position, field: sample.field)))
            while let first = history.first,
                  history.count > 24 || arc - first.arc > 450 || !Self.isWithin(tMs, of: first.frameTime, age: 8_000) {
                history.removeFirst()
            }
        } else {
            clearHistory()
        }
        previous = Frame(time: tMs, position: position, count: count, segment: segment)

        guard let visible else {
            outputs = (nil, nil)
            preview = nil
            return outputs
        }
        let corrected = history.count >= 5 ? fitter.refine(samples: history.map(\.sample), seed: visible) : nil
        let refined = publish(corrected, fallback: visible, from: outputs.refined, elapsed: elapsed)
        let previousTracking = outputs.tracking
        let tracking: Pose?
        if let previousTracking {
            tracking = publish(corrected, fallback: visible, from: previousTracking, elapsed: elapsed)
        } else {
            tracking = visible
        }
        outputs = (refined, tracking)
        let displacement = previousPosition.map { position - $0 } ?? .zero
        preview = tracking.map { pose in
            let checked = previewDisplacement(displacement, from: previousTracking)
            return VectorMotionPreview(tMs: tMs, pose: pose, displacement: checked, elapsedMs: elapsed, allows: allows)
        }
        return outputs
    }

    private func previewDisplacement(_ displacement: Point2, from prior: Pose?) -> Point2 {
        guard let prior, history.count >= 2 else { return displacement }
        guard let earlier = history[history.count - 2].sample.field, let latest = history.last?.sample.field,
              VectorMotionPreview.allowsMotion(from: prior, displacement: displacement,
                                               observedChange: latest - earlier, field: field, allows: allows) else {
            return .zero
        }
        return displacement
    }

    private func publish(_ corrected: Pose?, fallback: Pose, from previous: Pose?, elapsed: Int64) -> Pose? {
        if let corrected, corrected.isValid, connects(previous, to: corrected, elapsed: elapsed) {
            return corrected
        }
        return connects(previous, to: fallback, elapsed: elapsed) ? fallback : nil
    }

    private func connects(_ previous: Pose?, to pose: Pose, elapsed: Int64) -> Bool {
        let origin = previous?.endpoint ?? pose.endpoint
        return (elapsed > 500 || origin.distance(to: pose.endpoint) <= 300) && allows(origin, pose.endpoint)
    }

    private mutating func clearHistory() {
        history.removeAll(keepingCapacity: true)
        arc = 0
    }

    private mutating func reset() -> (refined: Pose?, tracking: Pose?) {
        clearHistory()
        previous = nil
        outputs = (nil, nil)
        preview = nil
        return outputs
    }

    private static func isWithin(_ time: Int64, of earlier: Int64, age: Int64) -> Bool {
        let (elapsed, overflow) = time.subtractingReportingOverflow(earlier)
        return !overflow && elapsed >= 0 && elapsed <= age
    }
}
