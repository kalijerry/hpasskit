import Foundation

/// Three magnetic features independent of phone orientation and heading (µT).
public struct MagneticFeature: Equatable {
    /// Total strength |B|.
    public var total: Double
    /// Component along gravity (up), Bz.
    public var vertical: Double
    /// Horizontal magnitude Bh = √(|B|² − Bz²).
    public var horizontal: Double

    public init(total: Double, vertical: Double, horizontal: Double) {
        self.total = total
        self.vertical = vertical
        self.horizontal = horizontal
    }

    static func + (a: MagneticFeature, b: MagneticFeature) -> MagneticFeature {
        MagneticFeature(total: a.total + b.total, vertical: a.vertical + b.vertical, horizontal: a.horizontal + b.horizontal)
    }

    static func - (a: MagneticFeature, b: MagneticFeature) -> MagneticFeature {
        MagneticFeature(total: a.total - b.total, vertical: a.vertical - b.vertical, horizontal: a.horizontal - b.horizontal)
    }

    static func * (a: MagneticFeature, k: Double) -> MagneticFeature {
        MagneticFeature(total: a.total * k, vertical: a.vertical * k, horizontal: a.horizontal * k)
    }
}

/// Extracts rotation-invariant magnetic features from IMU samples.
///
/// "Up" direction:
/// - when the sample carries gravity columns / a quaternion (format v4, `useSampleGravity`), use it directly. CoreMotion gravity is gyro-aided, so the hand's
///   centripetal acceleration while swinging does not bias it (a low-passed accelerometer is off by tens of degrees, Bz by 10–20 µT, and Bz is the most heavily weighted feature in the tracking profile);
/// - `setUp` from outside (FusionEngine's attitude filter);
/// - otherwise fall back to the low-passed direction of acceleration (including gravity; points up at rest under the Android convention), as before.
/// So Bz depends only on tilt, not heading. The output is low-passed once more to suppress jitter while walking.
/// Not thread-safe; like other HPASSKit objects, use it on one serial queue.
public final class MagneticFeatureExtractor {
    /// Gravity direction low-pass time constant (s) (only used when falling back to acceleration).
    public var gravityTauS: Double = 0.5
    /// Feature low-pass time constant (s). Too large makes readings lag (0.25 s is 30 cm at 1.1 m/s); map building does not lag, so the two would disagree.
    public var featureTauS: Double = 0.1
    /// Use the sample's gravity columns / quaternion as "up" when present (old data without those columns is unaffected).
    public var useSampleGravity = true
    /// During positioning, check calibrated field strength before the low-pass so untrustworthy spikes do not contaminate the normal frames after them.
    /// Uses only minNormUT and maxNormUT. Map building and offline diagnostics keep the original range by default.
    public var normCheck: MagneticTrustMonitor.Config?

    private var up: FusionVec3?
    private var smoothed: MagneticFeature?
    private var lastTMs: Int64?
    var lastMagneticSampleMs: Int64? { lastTMs }
    /// Whether the latest "up" came from outside / the sample (not the accelerometer low-pass).
    public private(set) var upIsExternal = false

    public init() {}

    private func acceptsNorm(_ norm: Double) -> Bool {
        guard norm.isFinite, norm > 1 else { return false }
        guard let normCheck else { return true }
        return norm >= normCheck.minNormUT && norm <= normCheck.maxNormUT
    }

    public func reset() {
        up = nil
        smoothed = nil
        lastTMs = nil
        gravityT = nil
        upIsExternal = false
    }

    /// Sets the "up" direction from outside (device frame, any magnitude; e.g. the up of FusionEngine's attitude filter); later features use it until the next setUp /
    /// sample gravity column overrides it. Same as raw mode on the live positioning screen: the field arrives at raw magnetometer times and uses the latest up direction.
    public func setUp(_ u: (Double, Double, Double), tMs: Int64) {
        let v = FusionVec3(u.0, u.1, u.2)
        guard v.norm > 1e-6, v.norm.isFinite else { return }
        up = v.normalized
        upIsExternal = true
        gravityT = tMs
    }

    /// Updates only the gravity direction (from acceleration, or the sample's gravity columns) without producing a feature. When the field comes from elsewhere (e.g. the raw magnetometer), update "up" with this first.
    public func updateGravity(_ s: IMUSample) {
        if useSampleGravity, let su = s.upFromSample {
            up = su
            upIsExternal = true
            gravityT = s.tMs
            return
        }
        let a = FusionVec3(s.ax, s.ay, s.az)
        guard a.norm.isFinite, a.norm > 1.0 else { return }
        var dt = 0.0
        if let last = gravityT { dt = Double(s.tMs - last) / 1000.0 }
        gravityT = s.tMs
        if dt <= 0 || dt > 1.0 || upIsExternal { up = a; upIsExternal = false; return }
        let ag = FusionMath.lpfAlpha(dt: dt, tau: gravityTauS)
        up = up.map { $0 * (1 - ag) + a * ag } ?? a
    }
    private var gravityT: Int64?

    /// Turns one field reading (device frame, µT) into features using the current gravity direction. Call `updateGravity` / `setUp` first.
    public func process(magnetic m3: (Double, Double, Double), tMs: Int64) -> MagneticFeature? {
        processNew(magnetic: m3, tMs: tMs) ?? smoothed
    }

    /// Unlike the sample-and-hold API, invalid input is not a new magnetic reading.
    public func processNew(magnetic m3: (Double, Double, Double), tMs: Int64) -> MagneticFeature? {
        let m = FusionVec3(m3.0, m3.1, m3.2)
        guard let u = up, acceptsNorm(m.norm) else { return nil }
        let un = u.normalized
        guard un.norm > 0.5 else { return nil }
        var dt = 0.0
        if let last = lastTMs { dt = Double(tMs - last) / 1000.0 }
        lastTMs = tMs
        let b = m.norm
        let bz = m.dot(un)
        let raw = MagneticFeature(total: b, vertical: bz, horizontal: (max(b * b - bz * bz, 0)).squareRoot())
        if let prev = smoothed, dt > 0, dt <= 1.0 {
            let af = FusionMath.lpfAlpha(dt: dt, tau: featureTauS)
            smoothed = prev * (1 - af) + raw * af
        } else {
            smoothed = raw
        }
        return smoothed
    }

    public func process(_ s: IMUSample) -> MagneticFeature? {
        processNew(s) ?? smoothed
    }

    /// Use when the caller must distinguish a new reading from a held feature.
    public func processNew(_ s: IMUSample) -> MagneticFeature? {
        let a = FusionVec3(s.ax, s.ay, s.az)
        let m = FusionVec3(s.mx, s.my, s.mz)
        let sampleUp = useSampleGravity ? s.upFromSample : nil
        guard acceptsNorm(m.norm), sampleUp != nil || (a.norm.isFinite && a.norm > 1.0) else { return nil }

        var dt = 0.0
        if let last = lastTMs { dt = Double(s.tMs - last) / 1000.0 }
        lastTMs = s.tMs
        if dt <= 0 || dt > 1.0 {         // first sample, time going backwards, or a long gap: restart smoothing
            up = sampleUp ?? a
            smoothed = nil
            dt = 0
        }

        let u: FusionVec3
        if let su = sampleUp {
            u = su
            upIsExternal = true
        } else {
            let ag = FusionMath.lpfAlpha(dt: dt, tau: gravityTauS)
            u = upIsExternal ? a : (up.map { $0 * (1 - ag) + a * ag } ?? a)
            upIsExternal = false
        }
        up = u
        gravityT = s.tMs
        let un = u.normalized
        guard un.norm > 0.5 else { return nil }

        let b = m.norm
        let bz = m.dot(un)
        let bh = (max(b * b - bz * bz, 0)).squareRoot()
        let raw = MagneticFeature(total: b, vertical: bz, horizontal: bh)

        if let prev = smoothed {
            let af = FusionMath.lpfAlpha(dt: dt, tau: featureTauS)
            smoothed = prev * (1 - af) + raw * af
        } else {
            smoothed = raw
        }
        return smoothed
    }
}
