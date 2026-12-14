import Foundation

/// Attitude / heading estimation: a Mahony-style complementary filter that maintains only the two degrees of freedom actually needed.
///
/// Components (all standard published methods):
/// 1. **Gravity direction complementary filter**: maintains the unit vector `up` of "world vertical up" in the body frame.
///    Gyro prediction uses the kinematics of a world-fixed vector in a rotating body frame, `u̇ = −ω × u`;
///    the accelerometer gives the observation `â` (convention in this repo: lying flat a ≈ (0,0,+9.81), i.e. the acceleration direction is world up),
///    blended first-order with gain `kpGravity`. Equivalent to a Mahony filter restricted to the roll/pitch degrees of freedom.
/// 2. **Tilt-compensated magnetic compass**: `up` projects both the field and the "forward axis" onto the horizontal plane,
///    and their signed angle in that plane is the compass bearing ψ (clockwise from north positive).
///    Everything is computed in closed form in the body frame, without knowing yaw first, avoiding a circular dependency.
/// 3. **Yaw complementary filter**: integrate θ̇ = ω·up (the vertical component of angular rate), plus a slow pull towards the compass target.
/// 4. **Gyro bias estimation while still**: slow EMA of the raw gyro while the stillness criterion holds.
///
/// Why not quaternion Madgwick: only "gravity direction + yaw" is needed here;
/// this decomposition makes yaw corrections act only on yaw (magnetic interference cannot pollute roll/pitch), and it is numerically harder to get wrong.
///
/// Threading: not thread-safe; driven by FusionEngine on its serial queue.
final class FusionAttitudeFilter {

    // MARK: - Tunable constants (each with the reason for its value)

    /// Gravity direction complementary filter gain (1/s). 1.0 → time constant about 1 s:
    /// fast enough to follow handheld pose changes, slow enough to smooth single-step impacts (about 0.1 s each).
    private let kpGravity: Double = 1.0
    /// Allowed deviation of acceleration magnitude from g. Beyond 25% there is clear dynamic acceleration,
    /// the acceleration no longer approximates the gravity direction, and the correction is skipped (classic "accelerometer gating").
    private let accelGateRel: Double = 0.25

    /// Magnetic heading complementary filter gain (1/s). 0.1 → time constant 10 s:
    /// slow enough that local distortions from steel shelves in a store (typically 1–3 s) do not bias heading,
    /// fast enough to hold down the ~1°/s residual drift of a MEMS gyro (equilibrium error ≈ drift rate × 10 s).
    private let kpMag: Double = 0.1
    /// Magnetic heading gain while turning (1/s). Turning has the most field phase lag + distortion; trust almost only the gyro.
    private let kpMagTurning: Double = 0.005
    /// Vertical angular rate threshold for "turning" (rad/s) ≈ 20°/s. Walking straight is usually < 10°/s.
    private let turnRateThresh: Double = 0.35

    /// Trustworthy field magnitude range (µT). The Earth field is 25–65 µT; the upper bound is 70 for margin;
    /// out of range means hard iron / strong interference (metal shelves, motors, magnetic clasps), and that magnetic observation is dropped.
    private let magMinUT: Double = 25.0
    private let magMaxUT: Double = 70.0
    /// Minimum horizontal field component (µT). Too small means a near-singular "vertical field" pose where bearing is meaningless.
    private let magHorizMinUT: Double = 2.0

    /// Minimum horizontal projection of the forward axis. Below it the axis is near vertical and bearing is meaningless.
    private let forwardHorizMin: Double = 0.2
    /// When the body +y axis is within 30° of vertical (|y·up| > cos30° = 0.866),
    /// use −z (opposite of the screen normal) as the forward axis instead: the "phone held upright" pose.
    private let uprightDot: Double = 0.866

    /// Initial heading estimation window (samples). 20 samples at 50 Hz = 0.4 s,
    /// enough to smooth magnetometer noise without making the user wait long for the first fix.
    private let initSamples: Int = 20
    /// Initialization timeout (samples). 150 ≈ 3 s; if the field is never trustworthy use the fallback heading rather than never initializing.
    private let initTimeoutSamples: Int = 150

    /// Stillness criterion: maximum deviation of |a| from g (m/s²) and maximum gyro magnitude (rad/s).
    /// 0.35 / 0.08 is the typical upper noise envelope held still in hand.
    private let stillAccelTol: Double = 0.35
    private let stillGyroTol: Double = 0.08
    /// Consecutive samples meeting the stillness criterion (25 = 0.5 s) before bias updates start, so brief pauses between steps are not misused.
    private let stillSamplesForBias: Int = 25
    /// Bias EMA coefficient. 0.02 @50 Hz → time constant 1 s (can be faster once stillness is confirmed).
    private let biasBeta: Double = 0.02

    // MARK: - State

    /// Unit vector of world vertical up in the body frame.
    private(set) var up = FusionVec3(0, 0, 1)
    /// Gyro bias (rad/s, body frame).
    private(set) var gyroBias = FusionVec3.zero
    /// Map heading (rad, [0, 2π), 0 = map +y).
    private(set) var theta: Double = 0
    /// Whether heading has completed absolute initialization.
    private(set) var headingReady: Bool = false
    /// Latest vertical angular rate (rad/s, counter-clockwise positive).
    private(set) var omegaUp: Double = 0
    /// Latest compass bearing (rad); nil when unavailable.
    private(set) var lastMagBearing: Double?

    private var hasUp = false
    private var usingYForward = true
    private var sampleCount = 0
    private var stillCount = 0
    /// Sum of unit vectors of ψ over the initialization window (avoids wrap-around at ±π).
    private var initCos: Double = 0
    private var initSin: Double = 0
    private var initCount = 0

    // MARK: - Interface

    /// Heading given directly by the caller (setInitialPosition with headingRad); immediately counts as initialized.
    func setHeading(_ h: Double) {
        theta = FusionMath.wrapTwoPi(h)
        headingReady = true
    }

    func reset() {
        up = FusionVec3(0, 0, 1)
        gyroBias = .zero
        theta = 0
        headingReady = false
        omegaUp = 0
        lastMagBearing = nil
        hasUp = false
        usingYForward = true
        sampleCount = 0
        stillCount = 0
        initCos = 0
        initSin = 0
        initCount = 0
    }

    /// Current forward axis (body frame): +y, or −z (opposite of the screen normal) when upright.
    var forwardAxis: FusionVec3 { usingYForward ? FusionVec3(0, 1, 0) : FusionVec3(0, 0, -1) }
    /// Whether the latest update used the sample's gravity columns (format v4) as "up".
    private(set) var usedSampleGravity = false

    /// Advances one sample.
    /// - Parameters:
    ///   - dt: time since the previous sample (s), already clamped by the caller.
    ///   - declinationRad: compass bearing of map +y (rad).
    ///   - fallbackHeading: fallback heading (rad) when the field stays untrustworthy; 0 when nil.
    ///   - useMagnetic: with false, heading relies only on gyro integration, and the compass is only used for automatic initialization "not yet initialized".
    ///   - useSampleGravity: use the sample's gravity columns / quaternion (format v4) as "up" directly (gyro-aided, steadier than the acceleration complementary filter when swinging);
    ///     otherwise the complementary filter as before. Yaw is still integrated only from the vertical gyro component.
    func update(sample s: IMUSample, dt: Double, declinationRad: Double, fallbackHeading: Double?,
                useMagnetic: Bool = true, useSampleGravity: Bool = false) {
        let a = FusionVec3(s.ax, s.ay, s.az)
        let m = FusionVec3(s.mx, s.my, s.mz)
        let gRaw = FusionVec3(s.gx, s.gy, s.gz)
        sampleCount += 1

        let aNorm = a.norm
        let sampleUp = useSampleGravity ? s.upFromSample : nil
        if !hasUp {
            up = sampleUp ?? (aNorm > 1.0 ? a.normalized : FusionVec3(0, 0, 1))
            hasUp = true
        }

        // --- 1) Gyro bias estimation while still ---
        let stationary = abs(aNorm - FusionMath.gravity) < stillAccelTol && gRaw.norm < stillGyroTol
        stillCount = stationary ? stillCount + 1 : 0
        if stillCount >= stillSamplesForBias {
            gyroBias = gyroBias * (1.0 - biasBeta) + gRaw * biasBeta
        }
        let w = gRaw - gyroBias

        // --- 2) Gravity direction: use the sample's own (gyro-aided) directly; otherwise complementary filter ---
        if let su = sampleUp {
            up = su
            usedSampleGravity = true
        } else {
            usedSampleGravity = false
            // Gyro prediction: world-fixed vector in the body frame u̇ = −ω × u
            var u = up - w.cross(up) * dt
            u = u.norm > 1e-9 ? u.normalized : up
            // Acceleration correction (with dynamic gating)
            if aNorm > 1e-6 && abs(aNorm - FusionMath.gravity) / FusionMath.gravity < accelGateRel {
                let gain = min(kpGravity * dt, 0.5)
                let mixed = u * (1.0 - gain) + a.normalized * gain
                if mixed.norm > 1e-9 { u = mixed.normalized }
            }
            up = u
        }

        // --- 3) Forward axis selection (pose-adaptive) ---
        let yAxis = FusionVec3(0, 1, 0)
        let zBack = FusionVec3(0, 0, -1)
        let wantY = abs(yAxis.dot(up)) < uprightDot
        if wantY != usingYForward {
            // Switching the forward axis causes a deterministic bearing jump; compensate exactly from geometry, without relying on the field.
            let oldH = horizontalPart(usingYForward ? yAxis : zBack)
            let newH = horizontalPart(wantY ? yAxis : zBack)
            if oldH.norm > forwardHorizMin && newH.norm > forwardHorizMin {
                // Counter-clockwise angle oldH → newH about up; θ is counter-clockwise positive, so add it directly.
                theta = FusionMath.wrapTwoPi(theta + atan2(oldH.cross(newH).dot(up), oldH.dot(newH)))
            }
            usingYForward = wantY
        }
        let forward = usingYForward ? yAxis : zBack

        // --- 4) Yaw: integrate the vertical gyro component ---
        omegaUp = w.dot(up)
        theta = FusionMath.wrapTwoPi(theta + omegaUp * dt)

        // --- 5) Tilt-compensated compass correction ---
        let psi = magneticBearing(m: m, forward: forward)
        lastMagBearing = psi
        if let psi = psi {
            if headingReady {
                if useMagnetic {
                    let target = declinationRad - psi
                    let kp = abs(omegaUp) > turnRateThresh ? kpMagTurning : kpMag
                    let err = FusionMath.wrapPi(target - theta)
                    theta = FusionMath.wrapTwoPi(theta + min(kp * dt, 0.5) * err)
                }
            } else {
                initCos += cos(psi)
                initSin += sin(psi)
                initCount += 1
                if initCount >= initSamples {
                    let psiMean = atan2(initSin, initCos)
                    theta = FusionMath.wrapTwoPi(declinationRad - psiMean)
                    headingReady = true
                }
            }
        }

        if !headingReady && sampleCount >= initTimeoutSamples {
            // Field untrustworthy for a long time: degrade to "relative heading"; the caller provides the absolute reference.
            theta = FusionMath.wrapTwoPi(fallbackHeading ?? 0)
            headingReady = true
        }
    }

    // MARK: - Internals

    /// Removes the vertical component of a body-frame vector (projects onto the horizontal plane), still expressed in the body frame.
    private func horizontalPart(_ v: FusionVec3) -> FusionVec3 {
        v - up * v.dot(up)
    }

    /// Tilt-compensated compass bearing ψ: angle of the forward axis from magnetic north, **clockwise** from north positive.
    /// nil when untrustworthy (hard iron / interference / singular pose).
    private func magneticBearing(m: FusionVec3, forward: FusionVec3) -> Double? {
        let mn = m.norm
        guard mn >= magMinUT && mn <= magMaxUT else { return nil }
        let mh = horizontalPart(m)
        guard mh.norm > magHorizMinUT else { return nil }
        let fh = horizontalPart(forward)
        guard fh.norm > forwardHorizMin else { return nil }
        // Counter-clockwise angle mh → fh about up; compass bearing is clockwise positive, so negate.
        let ccw = atan2(mh.cross(fh).dot(up), mh.dot(fh))
        guard ccw.isFinite else { return nil }
        return -ccw
    }
}
