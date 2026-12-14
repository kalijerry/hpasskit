import Foundation

// MARK: - Coordinate and unit conventions (shared by the whole Fusion module)
//
// [Units] The public API always uses centimetres (consistent with the rest of the repo, StoreMap / Point2);
//        internal engine state uses metres and radians, converted only at the updateFix / setInitialPosition / FusionOutput boundary.
//
// [Map frame] Point2 x points right, y down (see Models/Geometry.swift).
//
// [Heading headingRad]
//   - 0 means facing map +y;
//   - dx = L·sin θ, dy = L·cos θ (θ = 90° faces map +x);
//   - because map y points down, this rotation is "counter-clockwise" seen from above in the real world,
//     so θ̇ = +ω_up (ω_up is the component of angular rate along vertical up, counter-clockwise positive in a right-handed frame);
//   - relation to compass bearing ψ (clockwise from north positive): θ = declination − ψ.
//
// [magneticDeclinationDeg] defined as "compass bearing of map +y (degrees, clockwise)".
//   E.g. if the venue map's +y points 30° east of magnetic north, use 30. Provided by the caller.
//
// [Output ranges] headingRad ∈ [0, 2π), headingDeg ∈ [0, 360).

/// One normalized IMU sample. Columns match `imu.csv` in `docs/data-format.md` exactly
/// (Android sensor convention: az ≈ +9.81 with the phone flat screen up; gyro rad/s right-handed; field µT calibrated).
public struct IMUSample {
    /// Unix milliseconds (UTC).
    public var tMs: Int64
    /// Acceleration m/s², including gravity.
    public var ax, ay, az: Double
    /// Angular rate rad/s.
    public var gx, gy, gz: Double
    /// Magnetic field µT.
    public var mx, my, mz: Double
    /// Format v4 `gvx,gvy,gvz`: gravity direction from the system (gyro-aided), m/s², **Android convention** (flat screen up ≈ (0, 0, +9.81),
    /// i.e. the same direction as the accelerometer reading at rest; CoreMotion gravity on iOS must be negated). nil for old data without these columns,
    /// in which case the attitude filter / magnetic features fall back to the acceleration low-pass.
    public var gravity: (x: Double, y: Double, z: Double)?
    /// Format v4 `qw,qx,qy,qz`: attitude quaternion, device frame → world frame (world z up, arbitrary yaw), Android `TYPE_ROTATION_VECTOR` convention.
    /// Only trusted in v4 files (the v3 live positioning screen wrote a placeholder 1,0,0,0). Currently only used to derive "up" when there are no gravity columns;
    /// yaw is never used (iOS reference frame conversion has not been checked on a device yet).
    public var attitude: (w: Double, x: Double, y: Double, z: Double)?

    public init(tMs: Int64,
                ax: Double, ay: Double, az: Double,
                gx: Double, gy: Double, gz: Double,
                mx: Double, my: Double, mz: Double) {
        self.tMs = tMs
        self.ax = ax; self.ay = ay; self.az = az
        self.gx = gx; self.gy = gy; self.gz = gz
        self.mx = mx; self.my = my; self.mz = mz
        self.gravity = nil
        self.attitude = nil
    }

    public init(tMs: Int64,
                ax: Double, ay: Double, az: Double,
                gx: Double, gy: Double, gz: Double,
                mx: Double, my: Double, mz: Double,
                gravity: (x: Double, y: Double, z: Double)?,
                attitude: (w: Double, x: Double, y: Double, z: Double)? = nil) {
        self.init(tMs: tMs, ax: ax, ay: ay, az: az, gx: gx, gy: gy, gz: gz, mx: mx, my: my, mz: mz)
        self.gravity = gravity
        self.attitude = attitude
    }

    /// Reads one row of `imu.csv` (already split on commas, header order `t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,mag_acc,qw,qx,qy,qz,heading_deg[,gvx,gvy,gvz]`).
    /// ≥ 19 columns counts as format v4: gravity columns are used only with magnitude 5–15 m/s² (0 = unavailable at the time), the quaternion only with magnitude close to 1;
    /// the v3 (16-column) quaternion is a placeholder and not read. Returns nil when the first 10 columns are incomplete.
    public static func fromCSV<S: StringProtocol>(_ r: [S]) -> IMUSample? {
        guard r.count >= 10, let t = Int64(r[0]) else { return nil }
        let v = r[1...9].map { Double($0) ?? 0 }
        var s = IMUSample(tMs: t, ax: v[0], ay: v[1], az: v[2], gx: v[3], gy: v[4], gz: v[5], mx: v[6], my: v[7], mz: v[8])
        guard r.count >= 19 else { return s }
        if let gx = Double(r[16]), let gy = Double(r[17]), let gz = Double(r[18]) {
            let n = (gx * gx + gy * gy + gz * gz).squareRoot()
            if n.isFinite, n > 5, n < 15 { s.gravity = (gx, gy, gz) }
        }
        if let w = Double(r[11]), let x = Double(r[12]), let y = Double(r[13]), let z = Double(r[14]) {
            let n = (w * w + x * x + y * y + z * z).squareRoot()
            if n.isFinite, abs(n - 1) < 0.1 { s.attitude = (w / n, x / n, y / n, z / n) }
        }
        return s
    }

    /// Whether mx..mz in imu.csv is a usable "calibrated" field. When the live positioning reference frame has no magnetometer and there is no device hard-iron bias yet,
    /// the App writes 0,0,0 (mag_acc = -1): such rows cannot estimate a bias (raw − 0 = mean field in the device frame) and give no features.
    public static func calibratedFieldValid(_ m: (Double, Double, Double)) -> Bool {
        let n = (m.0 * m.0 + m.1 * m.1 + m.2 * m.2).squareRoot()
        return n.isFinite && n > 1
    }

    /// Unit vector of "up" in the device frame: gravity columns first, then the quaternion, otherwise nil (the caller falls back to the acceleration low-pass).
    var upFromSample: FusionVec3? {
        if let g = gravity {
            let v = FusionVec3(g.x, g.y, g.z)
            if v.norm > 1 { return v.normalized }
        }
        if let q = attitude { return FusionMath.upFromQuaternion(w: q.w, x: q.x, y: q.y, z: q.z) }
        return nil
    }
}

/// Externally tunable parameters of the fusion engine. Units in each field's comment.
public struct FusionConfig {
    /// Bearing of map +y relative to magnetic north (degrees, clockwise positive). Provided by the caller.
    public var magneticDeclinationDeg: Double = 0
    /// Safety distance (cm) kept inside the aisle edge for aisle constraints.
    public var corridorMarginCm: Double = 30
    /// Whether to keep correcting heading with the magnetic compass. Indoors near steel the compass is often tens of degrees off; with a manually set heading, turning it off and relying on the gyro is recommended.
    public var useMagneticHeading: Bool = true
    /// Relative-heading PDR: between steps, advance at the current IMU time; swinging / pocket use continuous filtering and shorten the heading time constant when a turn is detected.
    public var turnAwarePDR = false
    /// #109 phone heading + IMU-estimated phone–walking angle; when rotation is ambiguous only the direction distribution is widened temporarily.
    public var walkingDirectionPDR = false
    /// When held for reading, detect "walking backwards / sideways" from gait and push steps in the real walking direction (see GaitDirectionDetector).
    public var gaitDirectionPDR = false
    /// Overall step length scale (default 1). Adjusted by the caller when correcting step length from pedometer distance.
    public var stepLengthScale: Double = 1
    /// Experimental: compensate step length only during a continuous, trustworthy start-up gait; off by default.
    public var startupStrideAdaptation = false
    /// Whether aisle constraints are enabled.
    public var useCorridorConstraint: Bool = true
    /// 1σ error (cm) of a single fix at confidence = 1.
    public var fixNoiseCm: Double = 200
    /// Maximum single step length (m).
    public var maxStepLengthM: Double = 1.0
    /// Minimum time between two steps (ms). 250 ms → at most 4 steps/s, above the normal human cadence limit.
    public var minStepIntervalMs: Int64 = 250
    /// Output tick (ms). 340 ms ≈ 3 Hz.
    public var outputIntervalMs: Int64 = 340
    /// Carry-independent motion model (carry mode classification, per-mode step length / heading noise, swing stride averaging, gravity columns).
    /// Default `enabled = false`: the engine behaves exactly as before. See `CarryMotionConfig`.
    public var motion = CarryMotionConfig()

    public init() {}
}

/// Switch and parameters of the carry-independent motion model. All off / placeholders by default; engine behaviour changes only when enabled.
public struct CarryMotionConfig {
    /// Master switch. false = original behaviour (forward-axis heading, single K, fixed step thresholds, no classifier, no gravity columns).
    public var enabled = false
    /// When samples have gravity columns (format v4), the attitude filter and "up" use them directly (CoreMotion gravity is gyro-aided,
    /// much steadier than an acceleration low-pass when swinging); otherwise the complementary filter as before.
    public var useSampleGravity = true
    /// Run `CarryModeClassifier` inside the engine. false = carry mode given from outside (App classification with the proximity sensor) via `FusionEngine.setCarryMode`.
    public var internalClassifier = true
    /// Classifier thresholds (placeholders, to be calibrated on our own two-iPhone data).
    public var thresholds = CarryModeThresholds()
    /// Per-mode parameter table (placeholders, to be calibrated on our own two-iPhone data).
    public var table = CarryMotionTable.placeholder
    /// Step detection: adaptive threshold + cadence lock (`StepDetectorTuning`). false = original fixed thresholds.
    public var adaptiveStepDetection = true
    public var stepTuning = StepDetectorTuning()
    /// Modes marked `strideAverageHeading` in the table (swinging / pocket) push steps with a sliding circular mean heading over one stride period, not the heading at the step event.
    public var strideAverageHeading = true
    /// "Handling the phone" events (gyro burst + large tilt change) are reported too: the particle filter immediately spreads heading offsets by `handledSpreadDeg` (nil = full circle).
    /// Full circle by default: after the phone is turned a lot, the angle δ is unknown (gyro yaw integration does not preserve geometry through large flips; measured texting→pocket left engine heading
    /// 90° off rather than the pocket geometry's 35°). Spreading only 30° means that by the time the classifier detects the new mode 2–3 s later the particles have all gone off and are pinned against walls;
    /// a full-circle respread then is already several metres off in position, and in a corridor the field cannot tell "a few metres behind" from "walking the wrong way". A full-circle spread keeps some particles following the true position,
    /// while walls / magnetics eliminate the rest; once the classifier detects the new mode it respreads with that mode's prior.
    public var reportHandledEvents = true
    public var handledSpreadDeg: Double? = nil
    /// Even if the mode detected after "handling the phone" is texting / upright (δ ≈ 0 geometrically), it does not respread with the tight 15° prior: engine heading is the ω·up integral,
    /// which no longer equals the forward-axis bearing after a flip (review). Keep the offsets spread by handled and only spread this much more around them (degrees, nil = full circle).
    /// Placeholder, to be calibrated on our own two-iPhone data (tighten once full attitude from gyro integration can recompute the forward-axis bearing geometrically)
    public var postHandledSpreadDeg: Double? = 30
    /// Only a mode change right after a "handling the phone" event respreads heading offsets with the new mode's prior. δ (phone–walking angle) changes only when the phone is turned relative to the body,
    /// which always comes with a handling event; a change without one is the classifier changing its mind: in public real handheld data (ILC) about a fifth of the time is classified as bag / swinging,
    /// and respreading the full circle every time made known-start tracking median go from 3.2 m to 5.0 m and wrong fixes from 30% to 50%. Such changes only switch parameters and keep offsets, spreading `unhandledChangeSpreadDeg` more
    public var respreadOnlyAfterHandled = true
    /// Mode change without a handling event: how much to spread around the existing offsets (degrees). Placeholder, to be calibrated on our own two-iPhone data
    public var unhandledChangeSpreadDeg: Double = 5

    public init() {}
}

/// Carry-mode event (`FusionEngine.onCarryEvent`). `MagneticLocalizer.apply(_:)` consumes it directly.
public struct CarryMotionEvent {
    public enum Kind {
        /// First carry pose detected: only switch per-mode parameters, no respread (the start prior is still valid)
        case initial
        /// Carry pose changed: respread heading offsets / step scales with the new mode's prior
        case changed
        /// "Handling the phone" (gyro burst and large tilt change within 1 s): spread around the current offsets
        case handled
    }
    public var tMs: Int64
    public var kind: Kind
    /// Carry pose before and after the event (excluding still / unknown).
    public var from: CarryMode
    public var to: CarryMode
    /// How to respread particle heading offsets: 1σ (degrees, nil = uniform full circle), prior centres (degrees, several = multimodal), whether to keep existing offsets and only spread around them.
    public var headingSpreadDeg: Double?
    public var headingCentersDeg: [Double]
    public var keepBias: Bool
    public var initialScaleSigma: Double
    /// No loss detection within this distance (cm) after a respread
    public var lostSuppressCm: Double
}

/// One frame of fusion output.
public struct FusionOutput {
    /// Timestamp of the IMU sample that produced this output (Unix ms).
    public var tMs: Int64
    /// Position, in **centimetres**, map frame.
    public var position: Point2
    /// Step heading, radians, 0 = +y; relative frame without a compass. Range [0, 2π).
    public var headingRad: Double
    /// Same, in degrees, range [0, 360).
    public var headingDeg: Double
    /// Whether any step was detected since the previous output (output is 3 Hz, below cadence, so this means "any within the interval").
    public var stepDetected: Bool
    /// Smoothed length of the latest step (m); 0 before any step.
    public var stepLengthM: Double
    /// Cumulative step count.
    public var stepCount: Int
    /// Position 1σ uncertainty (cm), RMS of the two diagonal entries of the EKF position covariance.
    public var uncertaintyCm: Double
    /// Whether the aisle constraint actually moved the point this frame.
    public var wasConstrained: Bool
    /// Motion detection result (variance of the dynamic acceleration over a 1 s window above threshold).
    public var isMoving: Bool
    /// Current carry mode (only with `FusionConfig.motion.enabled`, otherwise `.unknown`).
    public var carryMode: CarryMode
    /// nil = old motion model, no walking-direction residual added.
    public var walkingDirection: WalkingDirectionMotion?

    public init(tMs: Int64, position: Point2, headingRad: Double, headingDeg: Double,
                stepDetected: Bool, stepLengthM: Double, stepCount: Int,
                uncertaintyCm: Double, wasConstrained: Bool, isMoving: Bool,
                carryMode: CarryMode = .unknown, walkingDirection: WalkingDirectionMotion? = nil) {
        self.tMs = tMs
        self.position = position
        self.headingRad = headingRad
        self.headingDeg = headingDeg
        self.stepDetected = stepDetected
        self.stepLengthM = stepLengthM
        self.stepCount = stepCount
        self.uncertaintyCm = uncertaintyCm
        self.wasConstrained = wasConstrained
        self.isMoving = isMoving
        self.carryMode = carryMode
        self.walkingDirection = walkingDirection
    }
}

// MARK: - Internal math helpers

/// 3D vector. Plain Double, no simd.
struct FusionVec3 {
    var x: Double
    var y: Double
    var z: Double

    init(_ x: Double, _ y: Double, _ z: Double) {
        self.x = x; self.y = y; self.z = z
    }

    static let zero = FusionVec3(0, 0, 0)

    static func + (a: FusionVec3, b: FusionVec3) -> FusionVec3 {
        FusionVec3(a.x + b.x, a.y + b.y, a.z + b.z)
    }
    static func - (a: FusionVec3, b: FusionVec3) -> FusionVec3 {
        FusionVec3(a.x - b.x, a.y - b.y, a.z - b.z)
    }
    static func * (a: FusionVec3, k: Double) -> FusionVec3 {
        FusionVec3(a.x * k, a.y * k, a.z * k)
    }

    var norm: Double { (x * x + y * y + z * z).squareRoot() }

    func dot(_ b: FusionVec3) -> Double { x * b.x + y * b.y + z * b.z }

    func cross(_ b: FusionVec3) -> FusionVec3 {
        FusionVec3(y * b.z - z * b.y,
                   z * b.x - x * b.z,
                   x * b.y - y * b.x)
    }

    /// Normalized; returns the zero vector when the magnitude is tiny (no crash, no NaN).
    var normalized: FusionVec3 {
        let n = norm
        return n > 1e-12 ? self * (1.0 / n) : FusionVec3.zero
    }

    /// Angle to another vector (rad, 0…π); 0 when either is the zero vector.
    func angle(to b: FusionVec3) -> Double {
        let d = norm * b.norm
        guard d > 1e-12 else { return 0 }
        return acos(FusionMath.clamp(dot(b) / d, -1, 1))
    }

    /// Removes the component along unit vector `up` (projects onto the plane perpendicular to up).
    func horizontal(up: FusionVec3) -> FusionVec3 { self - up * dot(up) }
}

/// Angle / numeric helpers. No free functions in the module; everything hangs off this enum.
enum FusionMath {
    static let gravity: Double = 9.80665

    /// Normalizes to (−π, π].
    static func wrapPi(_ a: Double) -> Double {
        guard a.isFinite else { return 0 }
        let twoPi = 2.0 * Double.pi
        var x = a.remainder(dividingBy: twoPi)   // [−π, π]
        if x > Double.pi { x -= twoPi }
        if x <= -Double.pi { x += twoPi }
        return x
    }

    /// Normalizes to [0, 2π).
    static func wrapTwoPi(_ a: Double) -> Double {
        guard a.isFinite else { return 0 }
        let twoPi = 2.0 * Double.pi
        var x = a.truncatingRemainder(dividingBy: twoPi)
        if x < 0 { x += twoPi }
        if x >= twoPi { x -= twoPi }
        return x
    }

    static func degrees(_ r: Double) -> Double { r * 180.0 / Double.pi }
    static func radians(_ d: Double) -> Double { d * Double.pi / 180.0 }

    static func clamp(_ v: Double, _ lo: Double, _ hi: Double) -> Double {
        if v < lo { return lo }
        if v > hi { return hi }
        return v
    }

    /// One-step coefficient of a single-pole low-pass: alpha = dt / (tau + dt).
    static func lpfAlpha(dt: Double, tau: Double) -> Double {
        let d = max(dt, 0.0)
        let t = max(tau, 1e-6)
        return d / (t + d)
    }

    /// Signed angle (rad, counter-clockwise positive, same sense as θ) about `up` from the horizontal projection of a to that of b.
    /// nil when either projection is too short (nearly vertical).
    static func horizontalAngle(from a: FusionVec3, to b: FusionVec3, up: FusionVec3, minHoriz: Double = 0.2) -> Double? {
        let ah = a.horizontal(up: up), bh = b.horizontal(up: up)
        guard ah.norm > minHoriz, bh.norm > minHoriz else { return nil }
        let v = atan2(ah.cross(bh).dot(up), ah.dot(bh))
        return v.isFinite ? v : nil
    }

    /// Direction of world "up" (0,0,1) in the device frame. Quaternion q is device → world (v_world = q·v_dev·q*, Android rotation vector convention),
    /// so v_dev = Rᵀ·(0,0,1) = the third row of R.
    static func upFromQuaternion(w: Double, x: Double, y: Double, z: Double) -> FusionVec3? {
        let n = (w * w + x * x + y * y + z * z).squareRoot()
        guard n.isFinite, n > 1e-6 else { return nil }
        let (w, x, y, z) = (w / n, x / n, y / n, z / n)
        let v = FusionVec3(2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))
        return v.norm > 0.5 ? v.normalized : nil
    }

    /// Weighted circular mean of angles (rad); nil when the weights sum to 0.
    static func circularMean(_ angles: [Double], weights: [Double]? = nil) -> Double? {
        var s = 0.0, c = 0.0, w = 0.0
        for (i, a) in angles.enumerated() {
            let wi = weights.map { i < $0.count ? $0[i] : 0 } ?? 1
            s += wi * sin(a); c += wi * cos(a); w += wi
        }
        guard w > 0, (s * s + c * c).squareRoot() > 1e-9 * w else { return nil }
        return wrapTwoPi(atan2(s, c))
    }
}
