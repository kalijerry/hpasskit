import Foundation

/// Per-walk adapter for an unseeded Fusion trace. Only measured gravity, body
/// rates and calibrated magnetic fields enter the local sensor frame.
struct VectorSequenceStream {
    struct Tick {
        let tMs: Int64
        let position: Point2
        let query: VectorQueryWindow.Query
        let fresh: [LocalVectorSample]
        /// A historical query can still score without a new field this tick.
        /// This flag is necessary, never sufficient, for a new proposal.
        let hasFreshEndpoint: Bool
        let didReset: Bool
        /// True only at resumption of a single magnetic gap of at most 1.6 s
        /// with uninterrupted inertial integration and motion.
        var briefMagneticGap = false

        /// A short-list proposal, never a published navigation position. A
        /// repeated IMU value may complete an old query but cannot start a fix.
        func proposal(index: VectorSequenceIndex, field: SegmentedVectorField,
                      map: WalkableMap) -> SegmentedVectorMatcher.Fit? {
            proposalResult(index: index, field: field, map: map)?.estimate
        }

        /// Freeze this tick's complete shortlist. Feed each subsequent tick
        /// from the same walk to the returned checker, including empty batches.
        func beginForwardCheck(index: VectorSequenceIndex, field: SegmentedVectorField,
                               map: WalkableMap) -> VectorForwardCheck? {
            guard let result = proposalResult(index: index, field: field, map: map) else { return nil }
            return beginForwardCheck(result: result, field: field, map: map)
        }

        func beginForwardCheck(result: SegmentedVectorMatcher.Result, field: SegmentedVectorField,
                               map: WalkableMap) -> VectorForwardCheck? {
            guard !didReset, hasFreshEndpoint, let endpoint = fresh.last else { return nil }
            return VectorForwardCheck(tMs: tMs, position: position, segment: endpoint.segment,
                                      result: result, field: field.sample) { a, b in
                a.x < map.widthCm && a.y < map.heightCm && b.x < map.widthCm && b.y < map.heightCm &&
                    map.vectorMotionIsClear(from: a, to: b)
            }
        }

        func proposalResult(index: VectorSequenceIndex, field: SegmentedVectorField,
                            map: WalkableMap) -> SegmentedVectorMatcher.Result? {
            guard hasFreshEndpoint, query.reason == nil,
                  index.widthCm == map.widthCm, index.heightCm == map.heightCm else { return nil }
            let coarse = index.search(query: query)
            guard coarse.candidates.count >= 2 else {
                return .init(status: .noRival, ranked: [])
            }
            return SegmentedVectorMatcher.proposalResult(samples: query.samples, seeds: coarse.seeds,
                                                          map: map, field: field)
        }
    }

    private static let sampleAgeMs: Int64 = 250
    private let maxMagneticGapMs: Int64
    private var stream = LocalVectorStream()
    private var window = VectorQueryWindow()
    private var lastTick: (tMs: Int64, position: Point2, stepCount: Int)?
    private var lastIMU: Int64?
    private var latest: LocalVectorSample?

    init?(maxMagneticGapMs: Int64 = 800) {
        guard maxMagneticGapMs > 0 else { return nil }
        self.maxMagneticGapMs = maxMagneticGapMs
    }

    /// Consume exactly the IMU rows in (previous tick, tMs]. Reject a malformed
    /// batch before integrating any of it, so the caller can retry that tick.
    mutating func update(tMs: Int64, position: Point2, stepCount: Int, imu: [IMUSample]) -> Tick? {
        // Even the initial batch is bounded (one minute at millisecond resolution).
        guard position.x.isFinite, position.y.isFinite, stepCount >= 0, imu.count <= 60_001 else { return nil }
        var previous = lastTick?.tMs
        if let previous, previous >= tMs { return nil }
        for row in imu {
            if let previous, previous >= row.tMs { return nil }
            guard row.tMs <= tMs else { return nil }
            previous = row.tMs
        }

        var fresh: [LocalVectorSample] = []
        var didReset = false
        var briefMagneticGap = false
        func resetHistory(briefMagneticOnly: Bool = false) {
            // A hard reset, or a second gap in one batch, always wins.
            briefMagneticGap = !didReset && briefMagneticOnly
            // The gyro frame continues to follow Fusion through a magnetic hole.
            window = VectorQueryWindow()
            latest = nil
            fresh.removeAll(keepingCapacity: true)
            didReset = true
        }
        if let lastTick, stepCount < lastTick.stepCount ||
            Self.gap(lastTick.tMs, tMs, exceeds: 1_500) ||
            position.distance(to: lastTick.position) > 180 {
            resetHistory()
        }
        for row in imu {
            let segment = stream.segment
            let sample = stream.update(tMs: row.tMs, up: Self.measuredUp(row),
                                       gyro: SIMD3(row.gx, row.gy, row.gz),
                                       magnetic: SIMD3(row.mx, row.my, row.mz))
            lastIMU = row.tMs
            if stream.segment != segment || !stream.inertialValid { resetHistory() }
            guard let sample else { continue }
            if let latest, Self.gap(latest.tMs, sample.tMs, exceeds: maxMagneticGapMs) {
                resetHistory(briefMagneticOnly: !Self.gap(latest.tMs, sample.tMs, exceeds: 1_600))
            }
            fresh.append(sample)
            latest = sample
        }
        let currentIMU = lastIMU.map { !Self.gap($0, tMs, exceeds: LocalVectorStream.maxIMUGapMs) } ?? false
        if !stream.inertialValid || !currentIMU { resetHistory() }
        guard window.append(tMs: tMs, position: position, latest: latest) else { return nil }
        lastTick = (tMs, position, stepCount)
        let hasFreshEndpoint = fresh.last.map { !Self.gap($0.tMs, tMs, exceeds: Self.sampleAgeMs) } ?? false
        return Tick(tMs: tMs, position: position, query: window.query(maxSampleAgeMs: Self.sampleAgeMs), fresh: fresh,
                    hasFreshEndpoint: hasFreshEndpoint, didReset: didReset, briefMagneticGap: briefMagneticGap)
    }

    private static func measuredUp(_ row: IMUSample) -> SIMD3<Double>? {
        guard let g = row.gravity else { return nil }
        let magnitude = hypot(hypot(g.x, g.y), g.z)
        guard magnitude > 5, magnitude < 15 else { return nil }
        return SIMD3(g.x, g.y, g.z)
    }

    private static func gap(_ start: Int64, _ end: Int64, exceeds limit: Int64) -> Bool {
        let (elapsed, overflow) = end.subtractingReportingOverflow(start)
        return overflow || elapsed > limit
    }
}

extension VectorSequenceIndex {
    /// A broken gyro segment can have full magnetic coverage. Always preserve
    /// the query's continuity check before handing the shortlist to refinement.
    func search(query: VectorQueryWindow.Query) -> Result {
        guard query.reason == nil else { return Result(status: .insufficientQuery, candidates: []) }
        return search(samples: query.samples)
    }
}
