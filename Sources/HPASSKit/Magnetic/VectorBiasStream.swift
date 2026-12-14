import Foundation

/// Experimental, per-walk hard-iron estimate in device coordinates (µT).
/// Pair each IMU sample with the newest available raw reading. The caller
/// explicitly resets the stream between walks, even if their clocks overlap.
struct VectorBiasStream {
    private static let capacity = 1_500
    private static let fieldNormSquared = (10.0 * 10.0)...(150.0 * 150.0)
    private static let maxRawNormSquared = 5_000.0 * 5_000.0

    private var lastIMUTime: Int64?
    private var lastPairedRawTime: Int64?
    private var offsets: [SIMD3<Double>] = []
    private var oldestOffset = 0
    private var pairsUntilRefresh = 0
    private(set) var bias: SIMD3<Double>?
    private(set) var acceptedPairs = 0
    private(set) var corrected = 0

    init() {}

    mutating func update(tMs: Int64, calibrated: SIMD3<Double>?, rawMs: Int64?,
                         raw: SIMD3<Double>?) -> SIMD3<Double>? {
        // A missing sample still advances the IMU clock.
        if let lastIMUTime, tMs <= lastIMUTime { return nil }
        lastIMUTime = tMs

        guard let calibrated, let rawMs, let raw, rawMs <= tMs,
              Self.fieldNormSquared.contains(Self.squaredNorm(calibrated)),
              Self.squaredNorm(raw) <= Self.maxRawNormSquared else { return nil }
        if let lastPairedRawTime, rawMs <= lastPairedRawTime { return nil }
        let (age, overflow) = tMs.subtractingReportingOverflow(rawMs)
        guard !overflow, age <= 30 else { return nil }

        // The input pair remains usable for learning if the corrected output is rejected.
        lastPairedRawTime = rawMs
        acceptedPairs += 1
        let offset = raw - calibrated
        if offsets.count < Self.capacity {
            offsets.append(offset)
        } else {
            offsets[oldestOffset] = offset
            oldestOffset = (oldestOffset + 1) % Self.capacity
        }

        // Refresh at valid pairs 1, 11, 21, …, independent of ring wraparound.
        if pairsUntilRefresh == 0 {
            bias = medianOffset()
            pairsUntilRefresh = 9
        } else {
            pairsUntilRefresh -= 1
        }

        guard let bias else { return nil }
        let field = raw - bias
        guard Self.fieldNormSquared.contains(Self.squaredNorm(field)) else { return nil }
        corrected += 1
        return field
    }

    mutating func reset() {
        lastIMUTime = nil
        lastPairedRawTime = nil
        offsets.removeAll(keepingCapacity: true)
        oldestOffset = 0
        pairsUntilRefresh = 0
        bias = nil
        acceptedPairs = 0
        corrected = 0
    }

    private func medianOffset() -> SIMD3<Double> {
        let mid = offsets.count / 2
        let lower = (offsets.count - 1) / 2
        var median = SIMD3<Double>.zero
        var values = Array(repeating: 0.0, count: offsets.count)
        for axis in 0..<3 {
            for index in offsets.indices {
                values[index] = offsets[index][axis]
            }
            values.sort()
            median[axis] = (values[lower] + values[mid]) / 2
        }
        return median
    }

    private static func squaredNorm(_ v: SIMD3<Double>) -> Double {
        guard v.x.isFinite, v.y.isFinite, v.z.isFinite else { return .infinity }
        return v.x * v.x + v.y * v.y + v.z * v.z
    }
}
