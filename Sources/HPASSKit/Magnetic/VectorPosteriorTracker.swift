import Foundation

/// Tracks a local magnetic posterior after an upstream fix and compares two reporting policies.
struct VectorPosteriorTracker {
    typealias Pose = SegmentedVectorMatcher.Pose
    typealias Fit = SegmentedVectorMatcher.Fit

    struct Transition {
        let verdict: Int
        /// Frozen local forecast error in microteslas, when observable.
        let errorUT: Double?
        /// Distance from the frozen prediction to the estimated endpoint, before display lead.
        let innovation: Double
        let point: Point2
        let sigma: Double
        let biasNorm: Double
        /// The local estimate has nearby support, regardless of the final reporting barrier.
        let supported: Bool
    }

    private struct Frame {
        let time: Int64
        let position: Point2
        let count: Int
        let segment: Int
    }

    private struct Evidence {
        let time: Int64
        let verdict: Int
    }

    private struct Publication {
        let time: Int64
        let point: Point2
    }

    private struct Active {
        var frame: Frame
        var filter: VectorPosteriorFilter
        var priors: [Fit]
        var evidence: [Evidence] = []
        var bend = VectorBendMeter()
        var arc = 0.0
        var anchorTime: Int64
        var magneticTime: Int64
        var point: Point2

        init(frame: Frame, anchor: Pose, fits: [Fit]) {
            self.frame = frame
            self.filter = VectorPosteriorFilter(anchor: anchor)
            self.priors = fits
            self.anchorTime = frame.time
            self.magneticTime = frame.time
            self.point = anchor.endpoint
        }
    }

    private static let maxFits = 64
    private static let maxError = 6.0
    private static let maxTravel = 180.0
    private static let maxFrameAge: Int64 = 1_000
    private static let maxSampleAge: Int64 = 250
    private static let maxMagneticAge: Int64 = 2_000
    private static let maxAnchorAge: Int64 = 12_000
    private static let maxAnchorTravel = 1_200.0
    private static let maxEvidenceAge: Int64 = 800
    private static let remoteDistance = 220.0

    private let field: (Point2) -> SIMD3<Double>?
    private let walkable: (Point2) -> Bool
    private let allows: (Point2, Point2) -> Bool
    private var active: Active?
    private var lastFrame: Frame?
    private var lastLocal: Publication?
    private var lastChecked: Publication?
    private(set) var transition: Transition?

    init(field: @escaping (Point2) -> SIMD3<Double>?, walkable: @escaping (Point2) -> Bool,
         allows: @escaping (Point2, Point2) -> Bool) {
        self.field = field
        self.walkable = walkable
        self.allows = allows
    }

    mutating func update(tMs: Int64, position: Point2, count: Int, sample: LocalVectorSample?,
                         anchor: Pose?, fits: [Fit], valid: Bool = true, segment: Int,
                         veto: Bool = false) -> (local: Point2?, checked: Point2?) {
        transition = nil
        let frame = Frame(time: tMs, position: position, count: count, segment: segment)
        // Passthrough fixes have a time and segment even while the filter is inactive.
        if let previous = lastFrame, tMs < previous.time || segment != previous.segment {
            lastLocal = nil
            lastChecked = nil
        }
        lastFrame = frame
        guard valid, isValid(frame: frame, sample: sample, anchor: anchor, fits: fits) else {
            active = nil
            return (nil, nil)
        }

        var local: Point2?
        var checked: Point2?
        if var track = active,
           let update = advance(&track, frame: frame, sample: veto ? nil : sample?.field, anchor: anchor, fits: fits) {
            transition = update
            active = track
            if update.supported {
                local = update.point
                if isChecked(evidence: track.evidence, at: tMs) {
                    checked = update.point
                }
            }
        } else {
            active = nil
            guard let anchor, !veto else { return (nil, nil) }
            // An upstream position may be displayed without a magnetic sample, but only
            // a frame with magnetic evidence can initialize the magnetic clock.
            if sample != nil {
                active = Active(frame: frame, anchor: anchor, fits: fits)
            }
        }
        return report(at: tMs, local: local ?? anchor?.endpoint, checked: checked ?? anchor?.endpoint)
    }

    private func isValid(frame: Frame, sample: LocalVectorSample?, anchor: Pose?, fits: [Fit]) -> Bool {
        guard frame.count >= 0, Self.isFinite(frame.position), fits.count <= Self.maxFits,
              fits.allSatisfy({ Self.isValid($0.pose) && $0.loss.scoreUT.isFinite &&
                  $0.loss.scoreUT >= 0 && Self.isFinite($0.loss.biasUT) }) else { return false }
        if let anchor, !Self.isValid(anchor) || !allows(anchor.endpoint, anchor.endpoint) {
            return false
        }
        if let sample {
            guard sample.segment == frame.segment, Self.isFinite(sample.field),
                  Self.within(frame.time, since: sample.tMs, limit: Self.maxSampleAge) else { return false }
        }
        if let previous = active?.frame {
            guard frame.segment == previous.segment, frame.count >= previous.count, frame.time > previous.time,
                  Self.within(frame.time, since: previous.time, limit: Self.maxFrameAge),
                  frame.position.distance(to: previous.position) <= Self.maxTravel else { return false }
            if let sample, sample.tMs <= previous.time { return false }
        }
        return true
    }

    private func advance(_ track: inout Active, frame: Frame, sample: SIMD3<Double>?,
                         anchor: Pose?, fits: [Fit]) -> Transition? {
        let offset = frame.position - track.frame.position
        track.arc += offset.length
        // Expiry is checked before the incoming reading can refresh either clock.
        guard Self.within(frame.time, since: track.anchorTime, limit: Self.maxAnchorAge),
              Self.within(frame.time, since: track.magneticTime, limit: Self.maxMagneticAge),
              track.arc <= Self.maxAnchorTravel else { return nil }
        let turn = abs(track.bend.update(dxCm: offset.x, dyCm: offset.y))
        let priorMean = track.filter.mean
        let prior = Pose(endpoint: Point2(priorMean[0], priorMean[1]), yawDeg: priorMean[2], scale: priorMean[3])
        let frozen = prior.projected(by: offset)
        let priorBias = SIMD3(priorMean[4], priorMean[5], priorMean[6])
        let comparison = compare(prior: prior, frozen: frozen, bias: priorBias,
                                 offset: offset, sample: sample, opponents: track.priors)

        if track.evidence.count == 5 { track.evidence.removeFirst() }
        track.evidence.append(Evidence(time: frame.time, verdict: comparison.verdict))
        if comparison.verdict < 0 && track.evidence.filter({ $0.verdict < 0 }).count >= 2 {
            track.evidence.removeAll(keepingCapacity: true)
        }

        let connected = anchor.flatMap { allows(frozen.endpoint, $0.endpoint) ? $0 : nil }
        guard let update = track.filter.advance(delta: offset, turnDeg: turn, sample: sample,
                                                anchor: connected, field: field, walkable: walkable) else {
            return nil
        }
        if update.magneticSupport { track.magneticTime = frame.time }
        if update.anchorSupport {
            track.anchorTime = frame.time
            track.arc = 0
        }
        let elapsed = frame.time.subtractingReportingOverflow(track.frame.time)
        guard !elapsed.overflow,
              track.point.distance(to: update.point) <= min(280, Double(elapsed.partialValue) * 0.4 + 100),
              allows(track.point, update.point) else { return nil }

        let mean = track.filter.mean
        let covariance = track.filter.covariance
        track.frame = frame
        track.priors = fits
        track.point = update.point
        return Transition(verdict: comparison.verdict, errorUT: comparison.error,
                          innovation: frozen.endpoint.distance(to: Point2(mean[0], mean[1])),
                          point: update.point, sigma: (covariance[0] + covariance[8]).squareRoot(),
                          biasNorm: hypot(hypot(mean[4], mean[5]), mean[6]),
                          supported: isSupported(point: update.point, yaw: mean[2], fits: fits))
    }

    private func compare(prior: Pose, frozen: Pose, bias: SIMD3<Double>, offset: Point2,
                         sample: SIMD3<Double>?, opponents: [Fit]) -> (verdict: Int, error: Double?) {
        guard let sample, let error = forecastError(from: prior, to: frozen, bias: bias, sample: sample) else {
            return (0, nil)
        }
        // With an empty pool the observation is diagnostic only.
        guard !opponents.isEmpty else { return (0, error) }
        if error > Self.maxError { return (-1, error) }

        var best = Double.infinity
        for fit in opponents {
            let prediction = fit.pose.projected(by: offset)
            if prediction.endpoint.distance(to: frozen.endpoint) > Self.remoteDistance,
               let rival = forecastError(from: fit.pose, to: prediction, bias: fit.loss.biasUT, sample: sample) {
                best = min(best, rival)
            }
        }
        guard best.isFinite else { return (0, error) }
        if error - best > max(0.5, 0.2 * best) { return (-1, error) }
        return (best - error > max(0.5, 0.2 * error) ? 1 : 0, error)
    }

    private func forecastError(from prior: Pose, to frozen: Pose, bias: SIMD3<Double>,
                               sample: SIMD3<Double>) -> Double? {
        guard Self.isFinite(frozen.endpoint), allows(prior.endpoint, frozen.endpoint),
              let expected = field(frozen.endpoint), Self.isFinite(expected) else { return nil }
        let angle = frozen.yawDeg.truncatingRemainder(dividingBy: 360) * (.pi / 180)
        let c = cos(angle), s = sin(angle)
        let observed = SIMD3(c * sample.x - s * sample.y, s * sample.x + c * sample.y, sample.z)
        let error = observed - expected - bias
        let rms = ((error * error).sum() / 3).squareRoot()
        return rms.isFinite ? rms : nil
    }

    private func isSupported(point: Point2, yaw: Double, fits: [Fit]) -> Bool {
        let wrappedYaw = yaw.remainder(dividingBy: 360)
        return fits.contains { fit in
            let endpoint = fit.pose.endpoint
            let difference = wrappedYaw - fit.pose.yawDeg.remainder(dividingBy: 360)
            return fit.loss.scoreUT < Self.maxError && endpoint.distance(to: point) <= 145 &&
                abs(difference.remainder(dividingBy: 360)) < 40 && allows(point, endpoint)
        }
    }

    private func isChecked(evidence: [Evidence], at time: Int64) -> Bool {
        guard let last = evidence.last, last.verdict >= 0 else { return false }
        let wins = evidence.filter { $0.verdict > 0 }
        guard wins.count >= 2, let newest = wins.last else { return false }
        return Self.within(time, since: newest.time, limit: Self.maxEvidenceAge)
    }

    private mutating func report(at time: Int64, local: Point2?, checked: Point2?)
        -> (local: Point2?, checked: Point2?) {
        let localPublication = publication(local, at: time, previous: lastLocal)
        let checkedPublication = publication(checked, at: time, previous: lastChecked)
        if let localPublication { lastLocal = localPublication }
        if let checkedPublication { lastChecked = checkedPublication }
        return (localPublication?.point, checkedPublication?.point)
    }

    private func publication(_ point: Point2?, at time: Int64, previous: Publication?) -> Publication? {
        guard let point else { return nil }
        if let previous, Self.within(time, since: previous.time, limit: 500),
           point.distance(to: previous.point) > 300 || !allows(previous.point, point) {
            return nil
        }
        return Publication(time: time, point: point)
    }

    private static func isValid(_ pose: Pose) -> Bool {
        pose.isValid && (0.5...1.5).contains(pose.scale)
    }

    private static func isFinite(_ point: Point2) -> Bool { point.x.isFinite && point.y.isFinite }

    private static func isFinite(_ vector: SIMD3<Double>) -> Bool {
        vector.x.isFinite && vector.y.isFinite && vector.z.isFinite
    }

    private static func within(_ time: Int64, since prior: Int64, limit: Int64) -> Bool {
        let elapsed = time.subtractingReportingOverflow(prior)
        return !elapsed.overflow && (0...limit).contains(elapsed.partialValue)
    }
}
