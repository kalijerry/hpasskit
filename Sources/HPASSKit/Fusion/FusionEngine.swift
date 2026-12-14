import Foundation

/// Pedestrian dead reckoning (PDR) + multi-source fusion positioning engine.
///
/// Data flow:
/// ```
/// IMUSample(50 Hz) ─┬─> FusionAttitudeFilter  (complementary filter: gravity direction + tilt-compensated compass → map heading)
///                   ├─> FusionStepDetector    (band-pass + peak/valley state machine → steps; Weinberg → step length; variance → motion)
///                   └─> CarryModeClassifier   (optional: carry mode → per-mode K / heading noise / stride averaging; switch events to the particle filter)
///                              │
///                              ▼
/// Position fix (≈1 Hz) ─────> FusionEKFState [x, y, θ]  (step propagation + chi-square-gated fix observations + heading pseudo-observation)
///                              │
///                              ▼
///                      FusionCorridorMap        (projected back inside the aisle capsule when out of bounds)
///                              │
///                              ▼
///                      FusionOutput (≈3 Hz)
/// ```
///
/// ## Units
/// The public API uses **centimetres** throughout (consistent with `Point2` / `StoreMap`); internal state uses metres, converted ×100 / ÷100 only at
/// three boundaries: `setInitialPosition` / `updateFix` / building `FusionOutput`.
///
/// ## Heading convention
/// `headingRad` = 0 points to map +y, dx = L·sinθ, dy = L·cosθ. Details at the top of `FusionTypes.swift`.
///
/// ## Carrying and step direction
/// The old path reports the bearing of the **phone forward axis** (+y, −z when upright); particle heading offsets absorb both map alignment error and the phone–walking angle.
/// With `FusionConfig.motion.enabled`, carry events are sent, the old path can respread offsets by mode, and swinging / pocket smooth the step heading.
/// With `FusionConfig.walkingDirectionPDR`, #109 phone heading leads, with a slowly varying phone–walking angle estimated from the IMU.
/// Step K and intra-step heading noise come from the mode table (`CarryMotionTable`, placeholders); K can also be written back online from the particle filter's learned step scale.
///
/// ## Threading
/// **This class is not thread-safe and has no locks.** Put all reads and writes of `process` / `updateFix` /
/// `setInitialPosition` / `reset` / `config` on **the same serial DispatchQueue**
/// (or the same thread). Typical use: the IMU callback and BLE positioning callback both `queue.async { ... }` onto the same queue.
/// Why no locks: each 50 Hz `process` does only a few dozen floating-point operations, so locking overhead and priority inversion risk
/// outweigh the benefit; and callers need a queue to serialize the two sensor streams anyway.
public final class FusionEngine {

    // MARK: - Tunable constants (each with the reason for its value)

    /// Position random walk strength (m/√s). 0.15 → about 0.47 m extra 1σ after 10 s without a fix.
    /// Note: it grows while stationary too. Better let uncertainty rise monotonically and conservatively than overstate precision because the "stationary" criterion was wrong.
    private static let posQRate: Double = 0.15
    /// Enlarged position random walk strength when stuck (m/√s). 0.75 = 5×,
    /// losing 0.75 m of confidence per second while "clearly moving but no steps detected", so fix observations take over quickly.
    private static let stuckPosQRate: Double = 0.75
    /// Heading random walk strength (rad/√s) ≈ 2°/√s. Gives 20° 1σ after 100 s without magnetic correction,
    /// matching the measured drift of consumer MEMS gyros + complementary filtering.
    private static let headQRate: Double = 2.0 * Double.pi / 180.0

    /// Relative step length error (1σ). Typical Weinberg residual for the same person is 10–20%; 15% is used.
    private static let stepLenSigmaRel: Double = 0.15
    /// Heading error within one step (1σ, rad) ≈ 3°. Handheld sway + mismatch between body and phone orientation.
    /// From the mode table when the carry-mode path is on (pocket 6°, bag 8°, swinging / call 10°, placeholders).
    private static let stepHeadSigma: Double = 3.0 * Double.pi / 180.0
    /// Noise of the heading pseudo-observation (1σ, rad) ≈ 10°.
    /// It anchors the EKF heading near the complementary filter heading, so fix corrections cannot drag heading further and further off through the position-heading correlation;
    /// large enough (10°) that it hardly intervenes normally.
    private static let headPseudoSigma: Double = 10.0 * Double.pi / 180.0

    /// Fix outlier gate: 99% quantile of the chi-square distribution with 2 degrees of freedom = 9.21.
    /// 99% rather than 95%: BLE fingerprint errors are heavy-tailed, and 95% would reject too many normal, somewhat large fixes.
    private static let gateChi2: Double = 9.21
    /// After this many consecutive rejections, accept the latest fix by force. 5 ≈ 5 s:
    /// 5 mismatches in a row more likely mean our own dead reckoning has run away than that positioning was wrong 5 times.
    private static let maxRejectStreak: Int = 5

    /// Maximum reasonable aisle projection distance (cm). Beyond 3 m the filtered point has run deep into another aisle / shelf,
    /// and a hard projection would likely land on the wrong aisle; better keep the last valid point, enlarge the covariance and wait for a fix.
    private static let maxProjectionCm: Double = 300.0
    /// Position variance injected when a projection is judged unreasonable (m²). 1 m² → 1σ grows by 1 m, raising the weight of the next fix noticeably.
    private static let implausibleInflateM2: Double = 1.0

    /// Initial position 1σ (m). 3 m: about one BLE fix error without a prior.
    private static let initPosSigmaM: Double = 3.0
    /// 1σ (rad) when the caller gives an initial heading ≈ 10°.
    private static let initHeadSigmaHint: Double = 10.0 * Double.pi / 180.0
    /// 1σ (rad) when heading is initialized by the compass ≈ 30° (poor magnetic environment in stores, so wider).
    private static let initHeadSigmaAuto: Double = 30.0 * Double.pi / 180.0

    /// Duration (ms) for "clearly moving but no steps detected".
    private static let stuckMs: Int64 = 2000
    /// Stuck longer than this (ms) with a fresh fix → snap straight to the fix.
    private static let stuckSnapMs: Int64 = 5000
    /// Freshness window of a fix (ms).
    private static let fixFreshMs: Int64 = 3000

    /// Cap of interpolated distance between two steps as a fraction of step length. 0.95:
    /// leaves 5% for the landing correction when the step is actually detected, so "interpolation + landing" adds up to exactly one step.
    private static let maxCarryFrac: Double = 0.95
    /// Stop interpolating when the last step is longer ago than this (ms) (the person may have stopped).
    private static let stepRecencyMs: Int64 = 2000
    /// Step period clamp for interpolation (s): 0.3 s = 3.3 steps/s (very fast), 1.2 s = 0.83 steps/s (very slow).
    private static let minStepPeriodS: Double = 0.3
    private static let maxStepPeriodS: Double = 1.2
    /// Default step period (s) before cadence is measured.
    private static let defaultStepPeriodS: Double = 0.6

    /// Per-sample dt clamp (s). 0.2 s = 5 Hz; larger gaps mean lost data and are treated as 0.2 s so one integration does not jump too far.
    private static let maxSampleDtS: Double = 0.2
    /// Time propagation dt clamp (s).
    private static let maxPropDtS: Double = 2.0
    /// Heading history retention (ms): stride averaging uses at most two step periods (≤ 2.4 s).
    private static let headingHistoryMs: Int64 = 3000
    /// Number of carry event records kept (diagnostics / tests).
    private static let maxCarryEvents = 64

    // MARK: - Components and state

    /// Externally tunable parameters. **Must be read and written on the engine's serial queue.**
    public var config: FusionConfig

    private let corridors: FusionCorridorMap
    private let attitude = FusionAttitudeFilter()
    private let stepper = FusionStepDetector()
    private let classifier: CarryModeClassifier
    private var ekf = FusionEKFState()

    private var hasPosition = false
    private var headingSeeded = false
    private var initialHeadingHint: Double?
    /// (Step) heading at the last sync with the attitude filter, for taking increments.
    private var attitudeRef: Double = 0

    private var lastSampleTMs: Int64 = 0
    private var hasLastSample = false
    private var startTMs: Int64 = 0
    private var hasStartTime = false
    private var lastPropTMs: Int64 = 0
    private var hasPropTime = false
    private var lastOutputTMs: Int64 = 0
    private var hasOutput = false

    private var stepCountValue = 0
    private var lastStepLengthM: Double = 0
    /// The start-up bonus is only settled on confirmed steps; between steps always advance with the base step length.
    private var lastBaseStepLengthM: Double = 0
    private var startupStride = StartupStrideAdaptation()
    private var lastStepTMs: Int64 = 0
    private var hasStep = false
    private var stepPeriodS: Double = FusionEngine.defaultStepPeriodS
    private var pendingStep = false
    /// Distance already interpolated between two steps (m).
    private var carriedM: Double = 0

    private var lastFixPos: Point2?
    private var lastFixTMs: Int64 = 0
    private var lastFixSigmaM: Double = FusionEngine.initPosSigmaM
    private var rejectStreak = 0

    /// Last position confirmed inside an aisle (m), for falling back when a projection is unreasonable.
    private var lastInsideM: Point2?

    private var lastOutputValue: FusionOutput?

    // Carry-mode path
    private var carryModeValue: CarryMode = .unknown
    private var activeCarry: CarryMode = .unknown
    private var externalCarry: CarryMode?
    /// Time of the latest "handling the phone" event; when the classifier re-decides a carry pose after it (even the same one), a changed event is sent once to tighten with the new mode's prior
    private var handledPendingT: Int64?
    private var lastHandledEventT: Int64 = Int64.min / 2
    private static let postHandledWindowMs: Int64 = 8000
    private var stepHeadSigmaCurrent: Double = FusionEngine.stepHeadSigma
    private var useStrideAverage = false
    /// Attitude headings (rad) over the last 3 s; swinging / pocket modes take a circular mean over one stride period.
    private var headingHist: [(t: Int64, th: Double)] = []
    private var pdrHeading = TurnAwarePDRHeading()
    private var walkingDirection = WalkingDirectionEstimator()
    public var walkingDirectionDiagnostics: WalkingDirectionDiagnostics { walkingDirection.diagnostics }
    private var gait = GaitDirectionDetector()
    public var gaitDirectionDiagnostics: GaitDirectionDiagnostics { gait.diagnostics }
    /// Direction currently used to push steps (relative to phone heading, rad).
    private var gaitOffset = 0.0
    /// Pending steps (evidence disagreeing with the current direction): re-pushed in the new direction when confirmed, pushed in the original direction when rejected.
    private struct HeldStep { let lengthM: Double; let th: Double; let carriedM: Double; let carriedOffset: Double }
    private var heldSteps: [HeldStep] = []
    /// Carry-mode event callback (consumed directly by `MagneticLocalizer.apply(_:)`). Called synchronously on the engine's serial queue.
    public var onCarryEvent: ((CarryMotionEvent) -> Void)?
    /// Recent carry-mode events (diagnostics / tests).
    public private(set) var carryEvents: [CarryMotionEvent] = []
    /// Per-mode step scales learned by online calibration (multiplying the mode table's K). Persistable; restore with `setLearnedStepScales`.
    public private(set) var learnedStepScales: [CarryMode: Double] = [:]
    /// Callback when a new step scale is learned (for persistence).
    public var onStepScaleLearned: ((CarryMode, Double) -> Void)?

    // MARK: - Construction

    public init(corridors: [CrossSegment], config: FusionConfig = .init()) {
        self.corridors = FusionCorridorMap(corridors)
        self.config = config
        self.classifier = CarryModeClassifier(thresholds: config.motion.thresholds)
        ekf.reset(posSigmaM: FusionEngine.initPosSigmaM, headSigmaRad: FusionEngine.initHeadSigmaAuto)
    }

    public convenience init(map: StoreMap, config: FusionConfig = .init()) {
        self.init(corridors: map.crosses, config: config)
    }

    // MARK: - Public interface

    /// Position known and heading absolutely initialized. `process` returns nil before that.
    public var isInitialized: Bool { hasPosition && attitude.headingReady }

    public var lastOutput: FusionOutput? { lastOutputValue }

    /// Current carry mode (including still / unknown; always unknown when `config.motion.enabled` is off).
    public var carryMode: CarryMode { carryModeValue }
    /// Latest carry pose (kept while standing still).
    public var activeCarryMode: CarryMode { activeCarry }
    /// Classifier window features (diagnostics / logging).
    public var carryFeatures: CarryFeatures { classifier.features }
    /// "Up" direction of the attitude filter (device-frame unit vector). Magnetic feature extraction must use the same up (`MagneticFeatureExtractor.setUp`).
    public var currentUp: (Double, Double, Double) { (attitude.up.x, attitude.up.y, attitude.up.z) }
    /// Weinberg K currently in effect (mode table × online learned scale).
    public var effectiveStepLengthK: Double { stepper.weinbergK }
    /// App-side proximity sensor (true at the ear / in a pocket), passed to the internal classifier to tell calls from upright.
    public var proximityNear: Bool? {
        get { classifier.proximityNear }
        set { classifier.proximityNear = newValue }
    }

    /// Carry mode given from outside (when `config.motion.internalClassifier = false`; e.g. App classification with the proximity sensor).
    /// Takes effect at the next sample; still / unknown do not change the carry pose.
    public func setCarryMode(_ m: CarryMode) { externalCarry = m }

    /// Restores persisted per-mode step scales (values outside 0.6–1.7 are rejected).
    public func setLearnedStepScales(_ s: [CarryMode: Double]) {
        learnedStepScales = s.filter { $0.value.isFinite && $0.value >= 0.6 && $0.value <= 1.7 }
        applyCarryParameters()
    }

    /// Online calibration: after the particle filter converges and walks a stretch (50 m by design), write the median particle step scale back into that mode's K (multiplied, absorbing only alpha of it,
    /// clamped to 0.6–1.7). Returns the scale actually absorbed into K; the caller should then divide the particles' step scales by the same factor
    /// (`MagneticLocalizer.absorbStepScale`), leaving net displacement unchanged. Absurd scales (< 0.5 or > 2) are not absorbed and return 1.
    @discardableResult
    public func applyLearnedStepScale(_ scale: Double, for mode: CarryMode, alpha: Double = 0.5) -> Double {
        guard config.motion.enabled, mode.isCarryPosture, scale.isFinite, scale > 0.5, scale < 2 else { return 1 }
        let factor = 1 + (scale - 1) * FusionMath.clamp(alpha, 0, 1)
        let cur = learnedStepScales[mode] ?? 1
        let next = FusionMath.clamp(cur * factor, 0.6, 1.7)
        let applied = next / cur
        learnedStepScales[mode] = next
        applyCarryParameters()
        onStepScaleLearned?(mode, next)
        return applied
    }

    /// Sets the initial position (**centimetres**). With nil `headingRad`, heading is initialized by the compass.
    public func setInitialPosition(_ p: Point2, headingRad: Double?) {
        ekf.setPosition(p.x / 100.0, p.y / 100.0, sigmaM: FusionEngine.initPosSigmaM)
        hasPosition = true
        carriedM = 0
        lastInsideM = nil
        if let h = headingRad, h.isFinite {
            initialHeadingHint = h
            attitude.setHeading(h)
            ekf.setHeading(h, sigmaRad: FusionEngine.initHeadSigmaHint)
            headingHist.removeAll()
            pdrHeading = TurnAwarePDRHeading()
            walkingDirection.resetHeading()
            attitudeRef = attitude.theta
            headingSeeded = true
        }
    }

    /// Sets the current heading manually (radians, map frame, 0 = +y).
    ///
    /// Also back-computes `magneticDeclinationDeg` from the current compass reading so later compass corrections agree with the manual heading;
    /// declination stays unchanged when no compass reading is available. Can be called at any time while running.
    public func setHeading(_ h: Double) {
        guard h.isFinite else { return }
        let hh = FusionMath.wrapTwoPi(h)
        if let psi = attitude.lastMagBearing {
            config.magneticDeclinationDeg = FusionMath.degrees(FusionMath.wrapTwoPi(hh + psi))
        }
        initialHeadingHint = hh
        attitude.setHeading(hh)
        ekf.setHeading(hh, sigmaRad: FusionEngine.initHeadSigmaHint)
        headingHist.removeAll()
        pdrHeading = TurnAwarePDRHeading()
        walkingDirection.resetHeading()
        attitudeRef = attitude.theta
        headingSeeded = true
    }

    /// Feeds one external absolute fix (**centimetres**, confidence 0...1).
    /// Noise 1σ = `fixNoiseCm / max(confidence, 0.1)`: lower confidence means less trust (up to 10× larger).
    public func updateFix(position: Point2, confidence: Double, tMs: Int64) {
        guard position.x.isFinite && position.y.isFinite else { return }
        let conf = FusionMath.clamp(confidence.isFinite ? confidence : 0, 0.0, 1.0)
        let sigma = max(config.fixNoiseCm, 1.0) / 100.0 / max(conf, 0.1)
        let zx = position.x / 100.0
        let zy = position.y / 100.0

        // Recorded whether accepted or not: the stuck strategy needs the "latest received" fix as a rescue point.
        lastFixPos = position
        lastFixTMs = tMs
        lastFixSigmaM = sigma

        if !hasPosition {
            ekf.setPosition(zx, zy, sigmaM: sigma)
            hasPosition = true
            if !hasPropTime {
                lastPropTMs = tMs
                hasPropTime = true
            }
            return
        }

        propagateTime(to: tMs, stuck: false)

        // Mahalanobis / chi-square innovation gate: one absurd fix must not drag the track away
        let d2 = ekf.positionMahalanobis(zx: zx, zy: zy, r: sigma * sigma)
        if d2 > FusionEngine.gateChi2 {
            rejectStreak += 1
            if rejectStreak >= FusionEngine.maxRejectStreak {
                // Too many consecutive rejections → assume our own track is invalid and reset to the latest fix (covariance 2σ)
                ekf.setPosition(zx, zy, sigmaM: sigma * 2.0)
                rejectStreak = 0
                carriedM = 0
            }
            return
        }
        rejectStreak = 0
        ekf.updatePosition(zx: zx, zy: zy, r: sigma * sigma)
    }

    /// Feeds one IMU sample. nil means not initialized yet, or not at the output tick yet.
    public func process(_ s: IMUSample) -> FusionOutput? {
        guard s.ax.isFinite && s.ay.isFinite && s.az.isFinite else { return nil }
        let motionOn = config.motion.enabled

        // --- dt ---
        var dt = 0.02
        if hasLastSample {
            dt = FusionMath.clamp(Double(s.tMs - lastSampleTMs) / 1000.0, 0.0, FusionEngine.maxSampleDtS)
        }
        lastSampleTMs = s.tMs
        hasLastSample = true
        if !hasStartTime { startTMs = s.tMs; hasStartTime = true }
        if !hasPropTime { lastPropTMs = s.tMs; hasPropTime = true }

        // --- Attitude / heading ---
        if dt > 0 {
            attitude.update(sample: s,
                            dt: dt,
                            declinationRad: FusionMath.radians(config.magneticDeclinationDeg),
                            fallbackHeading: initialHeadingHint,
                            useMagnetic: config.useMagneticHeading,
                            useSampleGravity: motionOn && config.motion.useSampleGravity)
        }

        // --- Carry mode (optional) ---
        if motionOn {
            if !config.turnAwarePDR {
                headingHist.append((s.tMs, attitude.theta))
                while let f = headingHist.first, s.tMs - f.t > FusionEngine.headingHistoryMs { headingHist.removeFirst() }
            }
            if config.motion.internalClassifier {
                classifier.thresholds = config.motion.thresholds
                let st = classifier.process(s, useSampleGravity: config.motion.useSampleGravity)
                updateCarry(mode: st.mode, handled: st.handled, decidedAt: st.decidedAtMs, tMs: s.tMs)
            } else if let m = externalCarry {
                updateCarry(mode: m, handled: false, decidedAt: s.tMs, tMs: s.tMs)
            }
            stepper.adaptive = config.motion.adaptiveStepDetection
            stepper.tuning = config.motion.stepTuning
        } else if stepper.adaptive {
            stepper.adaptive = false
        }

        // --- Step detection (independent of initialization; advance filter state first) ---
        var event = stepper.update(sample: s,
                                   dt: max(dt, 1e-3),
                                   minStepIntervalMs: config.minStepIntervalMs,
                                   maxStepLengthM: config.maxStepLengthM)

        guard isInitialized else { return nil }

        if config.startupStrideAdaptation && startupStride.usesStartupInterpolation {
            startupStride.observe(tMs: s.tMs, gyro: FusionVec3(s.gx, s.gy, s.gz),
                                  up: s.upFromSample ?? attitude.up, dynamicAccel: stepper.lastDyn)
        }

        if (config.turnAwarePDR || config.walkingDirectionPDR) && dt > 0 {
            pdrHeading.update(theta: attitude.theta, yawRate: attitude.omegaUp, dt: dt,
                              strideS: motionOn && useStrideAverage ? stepPeriodS : nil)
        }
        if config.walkingDirectionPDR && dt > 0 {
            let gyro = FusionVec3(s.gx, s.gy, s.gz) - attitude.gyroBias
            walkingDirection.update(sample: s, up: s.upFromSample ?? attitude.up, forward: attitude.forwardAxis,
                                    gyro: gyro, rawYaw: attitude.theta, phoneYaw: pdrHeading.angle ?? attitude.theta,
                                    mode: activeCarry, parameters: config.motion.table[activeCarry],
                                    dt: dt, step: event != nil)
        }

        if gaitEnabled {
            gait.record(tMs: s.tMs, accel: FusionVec3(s.ax, s.ay, s.az),
                        up: s.upFromSample ?? attitude.up, forward: attitude.forwardAxis,
                        yaw: attitude.theta)
        }

        if !headingSeeded {
            // Position arrived first, heading initialized automatically by the compass
            ekf.setHeading(attitude.theta, sigmaRad: FusionEngine.initHeadSigmaAuto)
            attitudeRef = headingSource()
            headingSeeded = true
        }

        // --- Interpolation between steps (requirement 7): advance at the last step's length / cadence between steps so output does not freeze ---
        if dt > 0 {
            // Legacy only synchronizes at a confirmed step or output tick. Most of the stride
            // may already have been integrated by then, so changing just the step event is late.
            if config.turnAwarePDR || config.walkingDirectionPDR { syncHeading() }
            interpolate(dt: dt, tMs: s.tMs, upcomingStep: event)
        }

        // --- Step detected → EKF step propagation ---
        if var e = event {
            lastBaseStepLengthM = scaledStepLength(e.lengthM)
            if config.startupStrideAdaptation && startupStride.usesStartupInterpolation {
                e.lengthM = startupStride.stepLength(for: e, moving: stepper.isMoving, maximumM: config.maxStepLengthM)
            }
            e.lengthM = scaledStepLength(e.lengthM)
            event = e
        }
        if let event = event {
            syncHeading()
            stepCountValue += 1
            lastStepLengthM = event.lengthM
            var remaining = FusionMath.clamp(event.lengthM - carriedM, 0.0, event.lengthM)
            var offset = gaitOffset
            if gaitEnabled {
                let d = gait.step(tMs: event.tMs, handheld: gaitHandheld)
                if d.flush { flushHeld(offset: d.offset) } else if !d.hold && !d.provisional { heldSteps.removeAll() }
                if d.hold {
                    heldSteps.append(HeldStep(lengthM: event.lengthM, th: ekf.th, carriedM: carriedM, carriedOffset: gaitOffset))
                    remaining = 0
                } else {
                    redirectCarried(to: d.offset)
                    offset = d.offset
                    if d.provisional {
                        // The whole step was already pushed (interpolation + remainder); on re-push withdraw the whole step
                        heldSteps.append(HeldStep(lengthM: event.lengthM, th: ekf.th, carriedM: event.lengthM, carriedOffset: d.offset))
                    }
                }
                gaitOffset = offset
            }
            ekf.propagateStep(lengthApplied: remaining,
                              lengthForNoise: event.lengthM,
                              sigmaLenRel: FusionEngine.stepLenSigmaRel,
                              sigmaHeadStep: max(motionOn ? stepHeadSigmaCurrent : FusionEngine.stepHeadSigma,
                                                 config.walkingDirectionPDR ? walkingDirection.uncertaintyRad : 0),
                              directionOffset: offset)
            carriedM = 0
            if hasStep {
                stepPeriodS = FusionMath.clamp(Double(event.tMs - lastStepTMs) / 1000.0,
                                               FusionEngine.minStepPeriodS,
                                               FusionEngine.maxStepPeriodS)
            }
            lastStepTMs = event.tMs
            hasStep = true
            pendingStep = true
        }

        // --- Output tick ---
        let interval = max(config.outputIntervalMs, 0)
        if hasOutput && (s.tMs - lastOutputTMs) < interval { return nil }
        lastOutputTMs = s.tMs
        hasOutput = true

        syncHeading()

        // --- Stuck / failure handling (requirement 6) ---
        // Strategy: motion detection says "moving" but no step for ≥2 s → enlarge position process noise (5×)
        // so subsequent fixes take over quickly; if it lasts ≥5 s and there is a fix fresher than 3 s → snap straight to that fix.
        // Typical triggers: phone put in a pocket / trolley, or pushing a shopping trolley (vertical acceleration absorbed by the frame).
        let sinceStepMs = hasStep ? (s.tMs - lastStepTMs) : (s.tMs - startTMs)
        let stuck = stepper.isMoving && sinceStepMs >= FusionEngine.stuckMs
        propagateTime(to: s.tMs, stuck: stuck)

        // Heading pseudo-observation: anchor EKF heading to the complementary filter heading (stride-averaged when swinging)
        let pseudoSigma = config.walkingDirectionPDR
            ? max(FusionEngine.headPseudoSigma, walkingDirection.uncertaintyRad) : FusionEngine.headPseudoSigma
        ekf.updateHeading(z: headingSource(), r: pseudoSigma * pseudoSigma)

        if stuck && sinceStepMs >= FusionEngine.stuckSnapMs,
           let fx = lastFixPos, (s.tMs - lastFixTMs) <= FusionEngine.fixFreshMs {
            ekf.setPosition(fx.x / 100.0, fx.y / 100.0, sigmaM: lastFixSigmaM)
            carriedM = 0
        }

        // --- Aisle constraint (requirement 5) ---
        var constrained = false
        if config.useCorridorConstraint && !corridors.isEmpty {
            let pCm = Point2(ekf.x * 100.0, ekf.y * 100.0)
            if let proj = corridors.project(pCm, marginCm: config.corridorMarginCm) {
                if proj.distanceCm <= FusionEngine.maxProjectionCm {
                    ekf.x = proj.point.x / 100.0
                    ekf.y = proj.point.y / 100.0
                    lastInsideM = Point2(ekf.x, ekf.y)
                    constrained = true
                } else if let prev = lastInsideM {
                    // Unreasonable projection distance: keep the last valid point, enlarge the covariance and wait for a fix
                    ekf.x = prev.x
                    ekf.y = prev.y
                    ekf.inflatePosition(addVarM2: FusionEngine.implausibleInflateM2)
                    constrained = true
                } else {
                    // Never had a valid point yet (e.g. the initial position is outside the aisles):
                    // leave the point, only enlarge the covariance, rather than dragging the track onto a possibly wrong aisle.
                    ekf.inflatePosition(addVarM2: FusionEngine.implausibleInflateM2)
                }
            } else {
                lastInsideM = Point2(ekf.x, ekf.y)
            }
        }

        let th = FusionMath.wrapTwoPi(ekf.th)
        let out = FusionOutput(tMs: s.tMs,
                               position: Point2(ekf.x * 100.0, ekf.y * 100.0),
                               headingRad: th,
                               headingDeg: FusionMath.degrees(th),
                               stepDetected: pendingStep,
                               stepLengthM: lastStepLengthM,
                               stepCount: stepCountValue,
                               uncertaintyCm: ekf.posSigmaM * 100.0,
                               wasConstrained: constrained,
                               isMoving: stepper.isMoving,
                               carryMode: motionOn ? carryModeValue : .unknown,
                               walkingDirection: config.walkingDirectionPDR
                                   ? WalkingDirectionMotion(sigmaRad: walkingDirection.uncertaintyRad,
                                                            stepCount: stepCountValue, prior: walkingDirection.prior)
                                   : nil)
        pendingStep = false
        lastOutputValue = out
        return out
    }

    /// Clears all state (when changing floors or relocalizing). `config` and learned step scales are kept.
    public func reset() {
        attitude.reset()
        stepper.reset()
        classifier.reset()
        ekf = FusionEKFState()
        ekf.reset(posSigmaM: FusionEngine.initPosSigmaM, headSigmaRad: FusionEngine.initHeadSigmaAuto)
        hasPosition = false
        headingSeeded = false
        initialHeadingHint = nil
        attitudeRef = 0
        lastSampleTMs = 0; hasLastSample = false
        startTMs = 0; hasStartTime = false
        lastPropTMs = 0; hasPropTime = false
        lastOutputTMs = 0; hasOutput = false
        stepCountValue = 0
        lastStepLengthM = 0
        lastBaseStepLengthM = 0
        startupStride = StartupStrideAdaptation()
        lastStepTMs = 0; hasStep = false
        stepPeriodS = FusionEngine.defaultStepPeriodS
        pendingStep = false
        carriedM = 0
        lastFixPos = nil
        lastFixTMs = 0
        lastFixSigmaM = FusionEngine.initPosSigmaM
        rejectStreak = 0
        lastInsideM = nil
        lastOutputValue = nil
        carryModeValue = .unknown
        activeCarry = .unknown
        externalCarry = nil
        handledPendingT = nil
        lastHandledEventT = Int64.min / 2
        stepHeadSigmaCurrent = FusionEngine.stepHeadSigma
        useStrideAverage = false
        headingHist.removeAll()
        pdrHeading = TurnAwarePDRHeading()
        walkingDirection = WalkingDirectionEstimator()
        gait.reset()
        gaitOffset = 0
        heldSteps.removeAll()
        carryEvents.removeAll()
        stepper.weinbergK = CarryMotionTable.fallback.stepLengthK
    }

    // MARK: - Internals

    /// Heading for pushing steps: #109 continuous filtering + phone–walking angle; or the old path without mixed estimation.
    private func headingSource() -> Double {
        if config.walkingDirectionPDR { return walkingDirection.heading ?? pdrHeading.angle ?? attitude.theta }
        if config.turnAwarePDR { return pdrHeading.angle ?? attitude.theta }
        guard useStrideAverage, let last = headingHist.last else { return attitude.theta }
        let win = Int64(FusionMath.clamp(2 * stepPeriodS, 0.6, 2.4) * 1000)
        var s = 0.0, c = 0.0
        for h in headingHist.reversed() {
            if last.t - h.t > win { break }
            s += sin(h.th); c += cos(h.th)
        }
        guard s * s + c * c > 1e-12 else { return attitude.theta }
        return FusionMath.wrapTwoPi(atan2(s, c))
    }

    /// Moves the increment of the step heading into the EKF state.
    /// So EKF heading follows turns 1:1 (incremental propagation), while its absolute value can still be fine-tuned by fixes and the heading pseudo-observation.
    private func syncHeading() {
        guard headingSeeded else { return }
        let cur = headingSource()
        let d = FusionMath.wrapPi(cur - attitudeRef)
        attitudeRef = cur
        ekf.addHeadingDelta(d)
    }

    /// A carry mode arrives from the classifier / outside: update carry pose and per-mode parameters, sending events when needed.
    /// - carry pose changed → changed (first time → initial);
    /// - "handling the phone" → handled (spread immediately); when the classifier then re-decides a carry pose (`decidedAt` later than the event, even the same mode) → send
    ///   changed once more so the particle filter tightens with that mode's prior (δ of texting / upright is geometrically known).
    private func updateCarry(mode: CarryMode, handled: Bool, decidedAt: Int64, tMs: Int64) {
        carryModeValue = mode
        let prev = activeCarry
        if mode.isCarryPosture { activeCarry = mode }
        if config.startupStrideAdaptation && startupStride.usesStartupInterpolation,
           handled || (prev.isCarryPosture && activeCarry != prev) {
            startupStride.interrupt(tMs: tMs)
        }
        // Modes decided within a few seconds after "handling the phone" (re-decision may pass through an intermediate mode such as swinging first) all count as "after handling"
        let afterHandled = handledPendingT != nil || tMs - lastHandledEventT <= FusionEngine.postHandledWindowMs
        if activeCarry != prev {
            applyCarryParameters()
            emit(kind: prev.isCarryPosture ? .changed : .initial, from: prev, to: activeCarry, tMs: tMs,
                 afterHandled: afterHandled && prev.isCarryPosture)
            if prev.isCarryPosture { handledPendingT = nil }
        } else if let hp = handledPendingT, mode.isCarryPosture, decidedAt > hp {
            handledPendingT = nil
            emit(kind: .changed, from: prev, to: activeCarry, tMs: tMs, afterHandled: true)
        }
        if handled, config.motion.reportHandledEvents, activeCarry.isCarryPosture {
            handledPendingT = tMs
            lastHandledEventT = tMs
            emit(kind: .handled, from: activeCarry, to: activeCarry, tMs: tMs)
        }
    }

    /// Takes the mode table entry for the current carry pose: K (× online learned scale), intra-step heading noise, stride averaging.
    private func applyCarryParameters() {
        let p = config.motion.table[activeCarry]
        stepper.weinbergK = p.stepLengthK * (learnedStepScales[activeCarry] ?? 1)
        stepHeadSigmaCurrent = FusionMath.radians(p.stepHeadingSigmaDeg)
        let want = config.motion.strideAverageHeading && p.strideAverageHeading
        if want != useStrideAverage {
            useStrideAverage = want
            // Heading source changed: move the reference point too, otherwise the difference between instantaneous and averaged values would count as a turn
            if !config.turnAwarePDR && !config.walkingDirectionPDR { attitudeRef = headingSource() }
        }
    }

    /// - afterHandled: this changed follows right after "handling the phone". Engine heading is integrated from ω·up, and after a big flip of the phone it no longer agrees with the forward-axis bearing
    ///   (synthetic data: reading → pocket leaves 90° rather than the geometric 35°), so even if the new mode is texting / upright it must not respread with
    ///   the tight δ≈0 prior: keep the offsets spread by handled and only spread `postHandledSpreadDeg` around them (nil = full circle), leaving the choice to magnetics.
    private func emit(kind: CarryMotionEvent.Kind, from: CarryMode, to: CarryMode, tMs: Int64, afterHandled: Bool = false) {
        let p = config.motion.table[to]
        let ev: CarryMotionEvent
        switch kind {
        case .handled:
            ev = CarryMotionEvent(tMs: tMs, kind: .handled, from: from, to: to,
                                  headingSpreadDeg: config.motion.handledSpreadDeg, headingCentersDeg: [0],
                                  keepBias: config.motion.handledSpreadDeg != nil,
                                  initialScaleSigma: p.initialScaleSigma, lostSuppressCm: max(p.lostSuppressCm, 1500))
        case .changed where afterHandled && p.headingSpreadDeg != nil:
            ev = CarryMotionEvent(tMs: tMs, kind: kind, from: from, to: to,
                                  headingSpreadDeg: config.motion.postHandledSpreadDeg, headingCentersDeg: [0],
                                  keepBias: config.motion.postHandledSpreadDeg != nil,
                                  initialScaleSigma: p.initialScaleSigma, lostSuppressCm: max(p.lostSuppressCm, 1500))
        case .changed where !afterHandled && config.motion.respreadOnlyAfterHandled && config.motion.internalClassifier
                            && config.motion.reportHandledEvents:
            // Mode change without "handling the phone": the phone was not turned much relative to the body, δ is unchanged, only the classifier's opinion changed (in real handheld data
            // flipping between reading ↔ bag / swinging is common). Only switch per-mode parameters, keep offsets, spread a little, no protection period.
            // Not applicable when the mode is given from outside (no handling events): there the mode change is the only signal
            ev = CarryMotionEvent(tMs: tMs, kind: kind, from: from, to: to,
                                  headingSpreadDeg: config.motion.unhandledChangeSpreadDeg, headingCentersDeg: [0], keepBias: true,
                                  initialScaleSigma: 0, lostSuppressCm: 0)
        case .changed, .initial:
            ev = CarryMotionEvent(tMs: tMs, kind: kind, from: from, to: to,
                                  headingSpreadDeg: p.headingSpreadDeg, headingCentersDeg: p.headingCentersDeg, keepBias: false,
                                  initialScaleSigma: p.initialScaleSigma, lostSuppressCm: p.lostSuppressCm)
        }
        carryEvents.append(ev)
        if carryEvents.count > FusionEngine.maxCarryEvents { carryEvents.removeFirst(carryEvents.count - FusionEngine.maxCarryEvents) }
        onCarryEvent?(ev)
    }

    private func propagateTime(to t: Int64, stuck: Bool) {
        if !hasPropTime {
            lastPropTMs = t
            hasPropTime = true
            return
        }
        let d = Double(t - lastPropTMs) / 1000.0
        if d <= 0 { return }        // out-of-order / duplicate timestamps: do not go backwards
        lastPropTMs = t
        ekf.propagateTime(dt: min(d, FusionEngine.maxPropDtS),
                          posRate: stuck ? FusionEngine.stuckPosQRate : FusionEngine.posQRate,
                          headRate: FusionEngine.headQRate)
    }

    /// Uniform interpolation between steps. Cumulative advance is capped at 0.95 × step length, so even if step detection suddenly fails,
    /// the position overshoots by at most about half a step before stopping, then growing uncertainty + fixes take over.
    private func interpolate(dt: Double, tMs: Int64, upcomingStep: FusionStepEvent?) {
        guard stepper.isMoving, hasStep, lastBaseStepLengthM > 0,
              (tMs - lastStepTMs) <= FusionEngine.stepRecencyMs else { return }
        var cap = lastBaseStepLengthM * FusionEngine.maxCarryFrac
        if config.startupStrideAdaptation && startupStride.usesStartupInterpolation {
            guard startupStride.allowsInterpolation(tMs: tMs) else { return }
            // Before landing, pre-advance at the lower bound of the smoothing model so interpolation never exceeds the step length confirmed afterwards.
            let lengthFloor = upcomingStep?.lengthM ?? stepper.nextStepLengthLowerBoundM
            cap = min(cap, scaledStepLength(lengthFloor))
        }
        guard carriedM < cap else { return }
        let v = lastBaseStepLengthM / max(stepPeriodS, FusionEngine.minStepPeriodS)
        let adv = min(v * dt, cap - carriedM)
        guard adv > 0 else { return }
        // Steps with a pending direction are not interpolated (otherwise the point would first rush forward when confirmed as walking backwards).
        if gaitEnabled && gait.isHolding { return }
        ekf.x += adv * sin(ekf.th + gaitOffset)
        ekf.y += adv * cos(ekf.th + gaitOffset)
        carriedM += adv
    }

    private func scaledStepLength(_ lengthM: Double) -> Double {
        guard abs(config.stepLengthScale - 1) > 1e-9 else { return lengthM }
        return FusionMath.clamp(lengthM * config.stepLengthScale, 0.2, config.maxStepLengthM * 1.5)
    }

    /// Mixed walking direction (walkingDirectionPDR, off by default) estimates the phone–walking angle itself; the two are not stacked.
    private var gaitEnabled: Bool { config.gaitDirectionPDR && !config.walkingDirectionPDR }

    /// Backwards / sideways walking is only judged when reading / upright (or without carry-mode classification), where phone forward = the direction the person faces.
    private var gaitHandheld: Bool {
        guard config.motion.enabled else { return true }
        switch activeCarry {
        case .texting, .upright, .unknown, .still: return true
        default: return false
        }
    }

    /// carriedM of this step was already interpolated in the old direction; when the direction changes, move that part to the new direction.
    private func redirectCarried(to offset: Double) {
        guard carriedM > 0, abs(FusionMath.wrapPi(offset - gaitOffset)) > 1e-9 else { return }
        ekf.x += carriedM * (sin(ekf.th + offset) - sin(ekf.th + gaitOffset))
        ekf.y += carriedM * (cos(ekf.th + offset) - cos(ekf.th + gaitOffset))
    }

    /// Pushes held-back steps: withdraw what was interpolated at the time and push the whole step with offset.
    private func flushHeld(offset: Double) {
        for h in heldSteps {
            ekf.x += h.lengthM * sin(h.th + offset) - h.carriedM * sin(h.th + h.carriedOffset)
            ekf.y += h.lengthM * cos(h.th + offset) - h.carriedM * cos(h.th + h.carriedOffset)
        }
        heldSteps.removeAll()
    }
}

/// One causal circular state: changing carry mode changes its gain, never its reference angle.
/// Use signed versus absolute gyro rate to distinguish coherent rotation from alternating sway.
struct TurnAwarePDRHeading {
    private(set) var angle: Double?
    private var signedRate = 0.0
    private var absoluteRate = 0.0

    mutating func update(theta: Double, yawRate: Double, dt: Double, strideS: Double?) {
        let rate = yawRate.isFinite ? yawRate : 0
        let gain = FusionMath.lpfAlpha(dt: dt, tau: 0.12)
        signedRate += gain * (rate - signedRate)
        absoluteRate += gain * (abs(rate) - absoluteRate)
        // ≈45°/s after smoothing. A phone-only rotation can still trigger this; it is not
        // sufficient evidence to move particles or choose a corridor direction.
        let turning = abs(signedRate) >= .pi / 4 && abs(signedRate) >= 0.8 * absoluteRate
        let tau = turning ? 0.06 : (strideS ?? 0.06)
        let previous = angle ?? theta
        // Bound the catch-up after a gain change. A carry label alone cannot snap the course.
        let correction = FusionMath.wrapPi(theta - previous) * FusionMath.lpfAlpha(dt: dt, tau: tau)
        let limit = (abs(rate) + .pi / 2) * dt
        angle = FusionMath.wrapTwoPi(previous + FusionMath.clamp(correction, -limit, limit))
    }
}
