import Foundation

/// De-duplicates each sensor separately before bias estimation, gravity and low-pass filtering. The two streams may each have one entry for the same millisecond.
/// Created anew for each session; the same instance continues when the calibration source switches.
public struct MagneticInputGate {
    private var imuMs: Int64?
    public private(set) var raw: (tMs: Int64, v: (Double, Double, Double))?

    public init() {}

    public mutating func acceptIMU(tMs: Int64) -> Bool {
        if let imuMs, tMs <= imuMs { return false }
        imuMs = tMs
        return true
    }

    public mutating func acceptRaw(_ v: (Double, Double, Double), tMs: Int64) -> Bool {
        guard v.0.isFinite, v.1.isFinite, v.2.isFinite else { return false }
        if let raw, tMs <= raw.tMs { return false }
        raw = (tMs, v)
        return true
    }

    /// Bias and jump detection both need a raw value from about the same moment. When raw callbacks stall, an old value must not be paired with a new attitude.
    public func pairedRaw(at tMs: Int64) -> (Double, Double, Double)? {
        guard let raw, abs(raw.tMs - tMs) <= 30 else { return nil }
        return raw.v
    }
}

/// Freshness gate for magnetic observations (NAV-005).
///
/// In the App's raw magnetometer mode, the magnetometer callback stores the latest feature and every IMU callback feeds "the latest one" to the localizer
/// regardless of its age: if the magnetometer stops, callbacks are held up by background scheduling, or timestamps come back out of order, the old feature is treated as new evidence again and again,
/// the localizer averages it into the next observation update, and particles are pulled towards "places where the field looks like the old position".
///
/// Here each feature carries a timestamp and sequence number:
/// - `offer`: a timestamp not newer than the previous (out of order / duplicate) is dropped;
/// - `current(at:)`: a feature older than the IMU time by more than `maxAgeMs` (magnetometer stopped) returns nil, and the caller uses steps only at that moment;
///   features too far "newer" than the IMU time (clock skew) are not returned either.
/// With the magnetometer at 50 Hz and the IMU at 100 Hz, one feature is normally used by one or two neighbouring IMU samples (sample-and-hold); that is fine.
/// The gate only blocks stale ones.
public struct MagObservationGate {
    public struct Observation: Equatable {
        public var feature: MagneticFeature
        public var tMs: Int64
        public var sequence: Int
    }

    /// Maximum age of a feature relative to the IMU time (ms)
    public var maxAgeMs: Int64
    /// How far a feature may be newer than the IMU time (ms): a little jitter between the two clocks is fine, too much means the timestamps are wrong
    public var maxLeadMs: Int64
    public private(set) var latest: Observation?
    /// Number of out-of-order / duplicate observations dropped (diagnostics)
    public private(set) var rejectedOutOfOrder = 0
    /// Number of times no feature was given because it was stale (diagnostics)
    public private(set) var staleCount = 0
    private var seq = 0

    public init(maxAgeMs: Int64 = 100, maxLeadMs: Int64 = 100) {
        self.maxAgeMs = maxAgeMs
        self.maxLeadMs = maxLeadMs
    }

    /// Offers a new feature. Dropped (returns false) when its timestamp is not newer than the previous.
    @discardableResult
    public mutating func offer(_ f: MagneticFeature, tMs: Int64) -> Bool {
        if let l = latest, tMs <= l.tMs {
            rejectedOutOfOrder += 1
            return false
        }
        seq += 1
        latest = Observation(feature: f, tMs: tMs, sequence: seq)
        return true
    }

    /// Magnetic feature usable at IMU time tMs; nil when nothing fresh.
    public mutating func current(at tMs: Int64) -> MagneticFeature? {
        guard let l = latest else { return nil }
        let age = tMs - l.tMs
        guard age <= maxAgeMs, age >= -maxLeadMs else {
            staleCount += 1
            return nil
        }
        return l.feature
    }

    /// Cleared when positioning stops / restarts
    public mutating func reset() {
        latest = nil
        rejectedOutOfOrder = 0
        staleCount = 0
    }
}

/// A raw sensor timestamp is independent evidence at most once per localizer.
/// Query only at a real localizer step, not on an IMU tick with no fusion output.
/// The caller checks feature eligibility (including age) before passing the timestamp.
public struct RawMagneticDelivery {
    private var lastDeliveredMs: Int64?

    public init() {}

    public mutating func take(_ eligibleSampleMs: Int64?, for output: FusionOutput?) -> Bool {
        guard output != nil, let t = eligibleSampleMs, lastDeliveredMs.map({ t > $0 }) ?? true else { return false }
        lastDeliveredMs = t
        return true
    }
}
