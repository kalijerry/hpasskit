import Foundation

/// One detected step.
struct FusionStepEvent {
    /// Detection time (Unix ms). Note this is the "falling edge of the peak", about 0.1 s after the actual foot strike.
    var tMs: Int64
    /// Smoothed step length (m).
    var lengthM: Double
    /// Peak-to-valley swing of the dynamic acceleration in this step (m/s²), the input to the Weinberg model.
    var accelRange: Double
}

/// Adaptive threshold / cadence lock parameters for step detection (used when `FusionStepDetector.adaptive` is on). **Placeholder values, to be calibrated on our own iPhone data.**
public struct StepDetectorTuning {
    /// Peak threshold = clamp(max(peakFactor × σ_dyn(last sigmaWindowS seconds), rangeFactor × peak-to-valley of the last few steps), peakMin, peakMax).
    /// With large amplitude (pocket, swinging) the threshold rises with it, so heel-strike secondary peaks do not count as steps.
    ///
    /// peakMin 0.7 (was 1.0, inherited from the fixed threshold): iPhone reading-while-walking step peaks are small, about 1/3 of Android's (median a_dyn step peak 1.5 vs 4.5 m/s²);
    /// measured on our own iPhone, step peak P2 ≈ 0.80 and P5 ≈ 0.93–0.97, so a 1.0 floor misses part of slow / phone-level reading steps
    /// (in a slow office survey 19.5% of the time was "walking without counted steps" and dead-reckoned distance was only 0.71 of truth); jitter peaks standing still in hand have P90 ≈ 0.64.
    /// 0.7 sits between them: office "walking without counted steps" 19.5% → 2.3%, spread of dead-reckoning scale across sessions 0.24 → 0.10; Android (large peaks, threshold set by the σ / peak-to-valley terms) is unaffected.
    public var peakFactor = 0.5
    public var rangeFactor = 0.35
    public var peakMin = 0.7
    public var peakMax = 2.5
    /// Exit threshold = exitRatio × peak threshold; valley arming threshold = −valleyRatio × peak threshold (the original 1.0 / 0.6 / −0.6 ratios).
    public var exitRatio = 0.6
    public var valleyRatio = 0.6
    public var sigmaWindowS = 3.0
    /// EMA coefficient of recent steps' peak-to-valley; reset after rangeHoldS seconds without steps (so walking again after a stop is not held by the previous stretch's large amplitude).
    public var rangeAlpha = 0.3
    public var rangeHoldS = 2.0
    /// Cadence lock: peaks less than cadenceLockRatio × the current step period after the previous step are not steps (double peaks when walking fast). 0 = off.
    /// The step period is estimated only from intervals above minPeriodS (shorter intervals are not human cadence but secondary peaks).
    public var cadenceLockRatio = 0.6
    /// The cadence lock only drops peaks with intervals shorter than this (s): secondary peaks usually come 0.1–0.35 s after the main peak. Without this cap, slow walking (≈1 s/step) or starting after a pause
    /// estimates the period above 1 s, and normal 0.55 s steps are dropped as secondary peaks, counting only half (review). Placeholder, to be calibrated on our own two-iPhone data
    public var cadenceLockMaxS = 0.45
    public var minPeriodS = 0.35
    /// Step period EMA coefficient.
    public var periodAlpha = 0.3

    public init() {}
}

/// Step detection + step length estimation + motion detection.
///
/// Components:
/// - **Gravity-removed acceleration magnitude**: `a_dyn = LPF_fast(|a|) − LPF_slow(LPF_fast(|a|))`.
///   A fast low-pass suppresses noise, then the slow low-pass is subtracted (an effective band-pass), cancelling the 9.81 DC automatically;
///   using the magnitude |a| rather than one axis makes the result independent of how the phone is held.
/// - **Peak/valley state machine + hysteresis + minimum interval**: a step must "first dip below the valley threshold, then rise above the peak threshold",
///   and be at least minStepIntervalMs after the previous step. Standing still, a_dyn never reaches the thresholds, so nothing is miscounted.
/// - **Weinberg step length model**: `L = k · (a_max − a_min)^(1/4)` (Weinberg 2002), then clamped + EMA smoothed.
/// - **Motion detection**: variance of a_dyn over a 1 s sliding window.
/// - **Optional (`adaptive`)**: thresholds adapt to the std dev of a_dyn + cadence lock (see `StepDetectorTuning`). Identical to the original when off.
///
/// Threading: not thread-safe; driven by FusionEngine on its serial queue.
final class FusionStepDetector {

    // MARK: - Tunable constants (each with the reason for its value)

    /// |a| fast low-pass time constant (s). 0.04 s ≈ 4 Hz cutoff:
    /// fully keeps the 1.5–2.5 Hz step fundamental and suppresses hand tremor and high-frequency sensor noise.
    private let fastTau: Double = 0.04
    /// Slow low-pass (DC / gravity) time constant (s). 1.0 s ≈ 0.16 Hz, far below the lowest cadence of 1.2 Hz;
    /// less than 10% leakage of the step signal.
    private let slowTau: Double = 1.0

    /// Peak trigger threshold (m/s²). Normal walking vertical acceleration is 2–6 m/s² peak to peak;
    /// a_dyn amplitude held still is < 0.3 m/s²; 1.0 sits between them with more than 3× margin either way.
    private let peakThresh: Double = 1.0
    /// Peak exit threshold (m/s²). Forms a 0.4 hysteresis band with peakThresh to avoid double counting from jitter at the top.
    private let peakExitThresh: Double = 0.6
    /// Valley "arming" threshold (m/s²). A step must go through a clear dip to count as a complete cycle.
    private let valleyThresh: Double = -0.6

    /// Weinberg coefficient, in m·(m/s²)^(−1/4). The literature commonly uses 0.4–0.5 (handheld / pocket).
    /// 0.45 gives a 0.64 m step at 4 m/s² peak to peak, typical of adult walking. **This is the constant that most needs per-person calibration.**
    /// Overwritten by FusionEngine from the mode table (`CarryMotionTable`) and online calibration when the carry-mode path is on.
    var weinbergK: Double = 0.45
    /// Minimum step length (m). Below 0.3 m is basically shuffling in place and should not move the position.
    private let minStepLenM: Double = 0.30
    /// Minimum peak-to-valley (m/s²). Below this Weinberg's fourth root is unreliable; keep the previous smoothed value.
    private let minRangeForWeinberg: Double = 0.5
    /// Step length EMA coefficient. 0.4: keeps up with pace changes (converges in 2–3 steps) without being thrown by single-step noise.
    private let lenAlpha: Double = 0.4
    /// Default step length (m) before any valid observation: the adult average.
    private let defaultLenM: Double = 0.65

    /// Motion criterion: variance threshold of a_dyn over a 1 s window ((m/s²)²).
    /// 0.2 → σ ≈ 0.45 m/s²; held still usually σ < 0.15, walking σ > 1.0.
    private let movingVarThresh: Double = 0.2
    /// Sliding window length: 50 samples @50 Hz = 1 s, covering 1–2 step cycles.
    private let windowSize: Int = 50

    /// Adaptive threshold + cadence lock. false = the original fixed thresholds (default).
    var adaptive = false
    var tuning = StepDetectorTuning()

    // MARK: - State

    private var fast: Double = 0
    private var slow: Double = 0
    private var started = false

    private var inPeak = false
    private var armed = false
    private var curMax: Double = 0
    private var curMin: Double = 0

    private var lastStepTMs: Int64 = 0
    private var hasStep = false
    private var smoothedLen: Double = 0.65

    /// Length equals windowSize (50).
    private var window = [Double](repeating: 0, count: 50)
    private var windowIdx = 0
    private var windowFilled = 0

    /// The σ window has a fixed length at a nominal 50 Hz (rebuilt only when sigmaWindowS changes). It cannot use each sample's own dt:
    /// 19/20/21 ms timestamp jitter would make the length bounce between 142 and 157 and clear the window on every change (review)
    private static let nominalHz = 50.0
    private var sigWinS = 3.0
    /// σ window for the adaptive threshold (3 s @ 50 Hz = 150 samples): ring buffer + running sums.
    private var sigWin = [Double](repeating: 0, count: 150)
    private var sigIdx = 0
    private var sigFilled = 0
    private var sigSum = 0.0
    private var sigSum2 = 0.0
    /// Step period estimate (s); nil = fewer than two steps so far.
    private(set) var stepPeriodS: Double?
    /// EMA of recent steps' peak-to-valley (0 = none).
    private var recentRange: Double = 0
    /// Peaks dropped by the cadence lock (for diagnostics / tests).
    private(set) var cadenceRejects = 0

    /// Latest a_dyn (for debugging).
    private(set) var lastDyn: Double = 0
    /// Peak threshold currently in effect (for diagnostics).
    private(set) var currentPeakThresh: Double = 1.0

    init() {
        smoothedLen = defaultLenM
    }

    func reset() {
        fast = 0; slow = 0; started = false
        inPeak = false; armed = false
        curMax = 0; curMin = 0
        lastStepTMs = 0; hasStep = false
        smoothedLen = defaultLenM
        window = [Double](repeating: 0, count: windowSize)
        windowIdx = 0; windowFilled = 0
        sigWin = [Double](repeating: 0, count: sigWin.count)
        sigIdx = 0; sigFilled = 0; sigSum = 0; sigSum2 = 0
        stepPeriodS = nil
        recentRange = 0
        cadenceRejects = 0
        lastDyn = 0
        currentPeakThresh = peakThresh
    }

    /// Whether the variance of a_dyn over the 1 s window exceeds the threshold. Conservatively false while the window is less than half full.
    var isMoving: Bool {
        guard windowFilled >= windowSize / 2 else { return false }
        let n = Double(windowFilled)
        var mean = 0.0
        for i in 0..<windowFilled { mean += window[i] }
        mean /= n
        var v = 0.0
        for i in 0..<windowFilled {
            let d = window[i] - mean
            v += d * d
        }
        v /= n
        return v > movingVarThresh
    }

    /// Lower bound of the smoothed step length at the next detected step (before external scaling).
    var nextStepLengthLowerBoundM: Double {
        smoothedLen + (minStepLenM - smoothedLen) * lenAlpha
    }

    /// Advances one sample; returns an event when a step is detected, otherwise nil.
    func update(sample s: IMUSample, dt: Double, minStepIntervalMs: Int64, maxStepLengthM: Double) -> FusionStepEvent? {
        let aNorm = (s.ax * s.ax + s.ay * s.ay + s.az * s.az).squareRoot()
        guard aNorm.isFinite else { return nil }

        if !started {
            fast = aNorm
            slow = aNorm
            started = true
        }
        fast += (aNorm - fast) * FusionMath.lpfAlpha(dt: dt, tau: fastTau)
        slow += (fast - slow) * FusionMath.lpfAlpha(dt: dt, tau: slowTau)
        let dyn = fast - slow
        lastDyn = dyn

        // Motion detection sliding window
        if windowIdx >= 0 && windowIdx < window.count {
            window[windowIdx] = dyn
        }
        windowIdx = (windowIdx + 1) % windowSize
        if windowFilled < windowSize { windowFilled += 1 }

        // Thresholds: fixed (original) or adaptive to σ_dyn
        var peakT = peakThresh, exitT = peakExitThresh, valleyT = valleyThresh
        if adaptive {
            if tuning.sigmaWindowS != sigWinS {
                sigWinS = tuning.sigmaWindowS
                let n = Int(FusionMath.clamp(max(sigWinS, 0.5) * FusionStepDetector.nominalHz, 10, 1000))
                sigWin = [Double](repeating: 0, count: n); sigIdx = 0; sigFilled = 0; sigSum = 0; sigSum2 = 0
            }
            let old = sigWin[sigIdx]
            if sigFilled == sigWin.count { sigSum -= old; sigSum2 -= old * old }
            sigWin[sigIdx] = dyn
            sigSum += dyn; sigSum2 += dyn * dyn
            sigIdx = (sigIdx + 1) % sigWin.count
            if sigFilled < sigWin.count { sigFilled += 1 }
            let m = sigSum / Double(sigFilled)
            let sigma = max(sigSum2 / Double(sigFilled) - m * m, 0).squareRoot()
            if hasStep, Double(s.tMs - lastStepTMs) / 1000 > tuning.rangeHoldS {
                // Stopped: re-estimate both peak-to-valley and step period (long gaps from pauses / slow starts must not jam the cadence lock)
                recentRange = 0
                stepPeriodS = nil
            }
            peakT = FusionMath.clamp(max(tuning.peakFactor * sigma, tuning.rangeFactor * recentRange), tuning.peakMin, tuning.peakMax)
            exitT = tuning.exitRatio * peakT
            valleyT = -tuning.valleyRatio * peakT
        }
        currentPeakThresh = peakT

        // Valley tracking / arming
        if dyn < curMin { curMin = dyn }
        if dyn <= valleyT { armed = true }

        var event: FusionStepEvent?

        if inPeak {
            if dyn > curMax { curMax = dyn }
            if dyn < exitT {
                // Falling edge of the peak: curMax / curMin now hold the full peak and valley of this cycle.
                inPeak = false
                let sinceS = hasStep ? Double(s.tMs - lastStepTMs) / 1000 : .infinity
                var intervalOK = !hasStep || (s.tMs - lastStepTMs) >= max(minStepIntervalMs, 0)
                if adaptive, intervalOK, hasStep, let p = stepPeriodS, tuning.cadenceLockRatio > 0,
                   sinceS < tuning.cadenceLockRatio * p, sinceS < tuning.cadenceLockMaxS {
                    intervalOK = false
                    cadenceRejects += 1
                }
                if armed && intervalOK {
                    let range = max(curMax - curMin, 0.0)
                    let raw = range > minRangeForWeinberg ? weinbergK * pow(range, 0.25) : smoothedLen
                    let upper = max(maxStepLengthM, minStepLenM)
                    let clamped = FusionMath.clamp(raw, minStepLenM, upper)
                    smoothedLen = hasStep ? smoothedLen + (clamped - smoothedLen) * lenAlpha : clamped
                    event = FusionStepEvent(tMs: s.tMs, lengthM: smoothedLen, accelRange: range)
                    if adaptive {
                        if hasStep, sinceS.isFinite, sinceS >= tuning.minPeriodS, sinceS <= 1.5 {
                            stepPeriodS = stepPeriodS.map { $0 + (sinceS - $0) * tuning.periodAlpha } ?? sinceS
                        }
                        recentRange = recentRange > 0 ? recentRange + (range - recentRange) * tuning.rangeAlpha : range
                    }
                    lastStepTMs = s.tMs
                    hasStep = true
                }
                armed = false
                curMin = dyn
                curMax = dyn
            }
        } else if dyn > peakT {
            inPeak = true
            curMax = dyn
        }

        return event
    }
}
