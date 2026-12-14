import Foundation

/// Online calibration of step length K (docs/carry-motion.md): learned per-carry-pose ratios multiply the mode table's K (`FusionEngine.applyLearnedStepScale`),
/// saved on the device by the App and restored when positioning next starts (StepScaleStore). The App's live positioning, the evaluator's `.pdrIMU` replay and the unit test pipeline all use this one class.
/// Only active with `FusionConfig.motion.enabled` (per-mode K exists only on the carry-mode path).
///
/// ## Calibration source: only unbiased external references (visual odometry)
/// `observeVisualOdometry`: while ARKit tracking is normal and walking (optional camera enhancement, surveying), compare inertial net displacement with ARKit net displacement over the same period;
/// after `vioBatchCm` accumulates, update the current carry pose's K by the ratio. ARKit scale error is about 1%, and the ratio is unbiased.
///
/// ## The particle filter's step-scale posterior is no longer written into K (`learnFromPosterior`, off by default)
/// The old way: after convergence, every 50 m the weighted median of particle step scales was absorbed into K with alpha 0.5. Measured (scale_med from hpass-eval --odo-out
/// against the true net displacement ratio), this posterior is **biased short**: wall information is one-sided: people turn only at the end of an aisle, particles that overshoot hit the wall and are penalized,
/// while particles that fall short turn early into open space unpenalized.
/// - Public ILC mall with synthetic zero-drift poses (true step scale exactly 1): posterior median 0.975 (−2.5%) at the end of one replay;
///   real Android step counting with K set to the all-session mean truth: posterior −4.7%; office iPhone truth needs +7%, yet the posterior moves smaller (0.98);
/// - stopping in place at walls is not biased in itself (posterior 1.000 without wall penalties); the bias comes from wall penalties (−4 or −20 alike), and removing walls removes the bias (but nothing is learned either);
/// - the posterior responds to truth with a slope of only 0.37 (per replay: posterior change ≈ −0.04 + 0.37 × true offset), so every replay drifts a bit shorter from the last learned K,
///   accumulating across sessions: 116 public ILC real-Android replays in time order carrying K (hpass-eval --carry-k) took the reading-pose K from 1 down to 0.64
///   (truth about 0.91); overall median / P90 / wrong-fix 2.4 m / 7.1 m / 20% (no learning) → 3.1 m / 8.4 m / 28% (learning);
///   K learned over 8 own iPhone mall sessions (bag 0.94, upright 0.96) carried to the office (same phone), office leave-one-out (10 seeds)
///   median 103 → 114 cm, P90 233 → 247 cm (truth wanted about +7%).
/// Pedometer (CMPedometer) distance is not used as a reference either: on our own iPhone indoors at normal cadence (≥ 1.6 Hz) it is about 11% longer than ARKit, and only 0.2–0.9 when walking slowly.
/// So by default only visual odometry calibrates; `learnFromPosterior` is kept only for evaluation comparisons (hpass-eval --posterior-k).
public final class StepScaleCalibrator {
    // MARK: Particle filter posterior (off by default, see above)

    /// Writes the particle step-scale posterior into K (the old way). Default false: walls' one-sided information pushes the posterior short, accumulating across sessions
    public var learnFromPosterior = false
    /// Absorb once per this much stable tracking (cm)
    public var everyCm = 5000.0
    /// Do not absorb when the weighted std dev of particle step scales exceeds this (particles do not agree on step length yet)
    public var maxSigma = 0.08
    /// Fraction absorbed each time (alpha of `applyLearnedStepScale`)
    public var alpha = 0.5
    /// Number of absorptions (diagnostics; posterior and visual odometry sources combined)
    public private(set) var absorbed = 0
    private var walkedCm = 0.0

    // MARK: Visual odometry calibration

    /// One window: collected once ARKit net displacement reaches this (cm) (shorter windows have too much turning and pausing for a reliable net displacement ratio)
    public var vioWindowNetCm = 500.0
    /// Maximum window length (ms): without `vioWindowNetCm` net displacement by then (standing, walking back and forth, slow walking) the window is dropped and restarted
    public var vioWindowMaxMs: Int64 = 8000
    /// A gap between observations above this (ms) means ARKit was interrupted; the window restarts
    public var vioMaxGapMs: Int64 = 1500
    /// Update K once this much ARKit net displacement (cm) accumulates
    public var vioBatchCm = 2000.0
    /// Fraction of the ratio absorbed per update (K × (1 + (ratio − 1) × alpha)): the same person holding the phone the same way varies about 5% in step length per walk,
    /// so the learned K is an average over the last few tens of metres and does not chase single stretches
    public var vioAlpha = 0.5
    /// A window whose ratio (ARKit / inertial net displacement) falls outside this range (ARKit relocalization jumps, large missed / extra step runs, inertial not advancing) is discarded entirely:
    /// K is about "how long each detected step is"; missed steps should not count towards step length. The range is on the order of K's clamp (0.6–1.7 × the mode table's K)
    public var vioRatioRange: ClosedRange<Double> = 0.6...1.6
    /// Number of visual odometry calibration updates (diagnostics)
    public private(set) var vioUpdates = 0
    /// Ratio of the latest visual odometry batch (ARKit / inertial, diagnostics)
    public private(set) var lastVIORatio: Double?

    /// Visual odometry calibration learns K only for these carry poses (ARKit tracking normally = phone in hand, camera facing forward)
    public static let vioModes: Set<CarryMode> = [.texting, .upright]

    private struct VIOWindow { var tMs: Int64; var ar: Point2; var pdr: Point2; var mode: CarryMode }
    private var vioWin: VIOWindow?
    private var vioLastT: Int64?
    private var vioAccAR = 0.0
    private var vioAccPDR = 0.0
    private var vioAccMode: CarryMode?

    public init() {}

    public func reset() {
        walkedCm = 0
        vioWin = nil
        vioLastT = nil
        vioAccAR = 0
        vioAccPDR = 0
        vioAccMode = nil
    }

    /// Call once per motion increment (particle filter posterior source; does nothing while `learnFromPosterior` is off). Returns the factor absorbed into K this time (nil if none).
    @discardableResult
    public func step(deltaCm: Double, engine: FusionEngine, localizer: MagneticLocalizer) -> Double? {
        guard learnFromPosterior, engine.config.motion.enabled, localizer.isConverged, !localizer.lostSuppressed,
              engine.activeCarryMode.isCarryPosture, deltaCm.isFinite else {
            walkedCm = 0
            return nil
        }
        walkedCm += max(deltaCm, 0)
        guard walkedCm >= everyCm else { return nil }
        walkedCm = 0
        let st = localizer.scaleStatistics()
        guard st.sigma <= maxSigma else { return nil }
        let f = engine.applyLearnedStepScale(st.median, for: engine.activeCarryMode, alpha: alpha)
        guard abs(f - 1) > 1e-9 else { return nil }
        localizer.absorbStepScale(f)
        absorbed += 1
        return f
    }

    /// Visual odometry calibration: call once per ARKit pose (or per inertial output paired with the latest ARKit pose).
    /// - ar: ARKit horizontal position (cm, ARKit's own frame); trackingNormal: ARKit tracking state normal;
    /// - pdr: dead-reckoned position from the inertial engine at the same moment (cm, `FusionOutput.position`; only differences are used).
    /// Collected only when held for reading / upright (`vioModes`) and the carry pose did not change within the window. Normal ARKit tracking means the camera sees the scene,
    /// so a classifier reporting pocket / bag / swinging is wrong then; K learned while walking handheld written into those modes would be wrong when the phone really is in a pocket.
    /// Particle step scales are left alone (with a more accurate K, the particles' residual prior around 1 stays as is).
    /// Returns the factor applied to K this time (nil if no update).
    @discardableResult
    public func observeVisualOdometry(tMs: Int64, ar: Point2, trackingNormal: Bool, pdr: Point2, engine: FusionEngine) -> Double? {
        let mode = engine.activeCarryMode
        defer { vioLastT = tMs }
        // When inertial output is projected into aisles (pure dead reckoning without a field map) the displacement has been clipped and cannot be compared
        guard engine.config.motion.enabled, !engine.config.useCorridorConstraint, trackingNormal, Self.vioModes.contains(mode),
              ar.x.isFinite, ar.y.isFinite, pdr.x.isFinite, pdr.y.isFinite else {
            vioWin = nil
            return nil
        }
        if let last = vioLastT, tMs - last > vioMaxGapMs { vioWin = nil }
        if vioAccMode != mode {
            // Carry pose changed: what was accumulated belongs to another K; drop it
            vioAccMode = mode
            vioAccAR = 0
            vioAccPDR = 0
        }
        guard let w = vioWin, w.mode == mode else {
            vioWin = VIOWindow(tMs: tMs, ar: ar, pdr: pdr, mode: mode)
            return nil
        }
        let netAR = ar.distance(to: w.ar)
        if netAR >= vioWindowNetCm {
            // A wildly off ratio in a window (large missed step runs / inertial not advancing, ARKit jumps) is not a step length problem; discard the whole window
            let netPDR = pdr.distance(to: w.pdr)
            if tMs - w.tMs <= vioWindowMaxMs, netPDR > 0, vioRatioRange.contains(netAR / netPDR) {
                vioAccAR += netAR
                vioAccPDR += netPDR
            }
            vioWin = VIOWindow(tMs: tMs, ar: ar, pdr: pdr, mode: mode)
        } else if tMs - w.tMs > vioWindowMaxMs {
            vioWin = VIOWindow(tMs: tMs, ar: ar, pdr: pdr, mode: mode)
        }
        guard vioAccAR >= vioBatchCm, vioAccPDR > 0 else { return nil }
        let r = vioAccAR / vioAccPDR
        vioAccAR = 0
        vioAccPDR = 0
        lastVIORatio = r
        let f = engine.applyLearnedStepScale(r, for: mode, alpha: vioAlpha)
        guard abs(f - 1) > 1e-9 else { return nil }
        vioUpdates += 1
        absorbed += 1
        // The inertial position at the window start was dead-reckoned with the old K: restart so the next window is entirely on the new K
        vioWin = nil
        return f
    }
}
