import Foundation

/// Thresholds of the carry-mode classifier. **All placeholders, to be calibrated on our own two-iPhone data** (learned offline with a small decision tree on the tools side, then written back here).
/// All features are computed in the gravity frame, so thresholds do not depend on phone heading.
public struct CarryModeThresholds {
    /// Feature window (s) and switching hysteresis (s).
    public var windowS = 2.0
    public var hysteresisS = 1.5
    /// Low-pass time constant (s) of acceleration for the "up" direction when there are no gravity columns.
    public var gravityTauS = 0.4

    // Still: linear acceleration std dev (m/s²) and gyro RMS (rad/s) both below these
    public var stillAccelStd = 0.25
    public var stillGyroRms = 0.15

    // Geometry (degrees). tiltZ = angle between screen normal and up (0 flat face up, 90 vertical, 180 face down); tiltY = angle between long axis +y and up (0 top up, 180 top down)
    /// Screen normal tilt below this = reading (including held flat)
    public var textingTiltZMax = 65.0
    /// Range of a vertical screen
    public var verticalTiltZMin = 65.0
    public var verticalTiltZMax = 120.0
    /// Upright (top up): maximum angle between long axis and vertical
    public var uprightTiltYMax = 30.0
    /// Phone call: long axis tilted 30–75° (top towards back-up). Geometry is ignored when the proximity sensor says "covered"
    public var callingTiltYMin = 30.0
    public var callingTiltYMax = 75.0
    /// "Hanging" (top down): typical pose for pocket / swinging
    public var hangingTiltYMin = 110.0

    // Dynamics
    /// Gyro RMS (rad/s) at or above this counts as "turning a lot" (pocket / swinging / jiggling in a bag; handheld gyro RMS is usually < 0.9)
    public var movingGyroRms = 0.9
    /// Pocket: the thigh swings ±20–30° per stride, so gyro RMS rarely falls below this; jiggling in a bag usually does not reach it
    public var pocketGyroRms = 1.3
    /// Swinging: very large gyro RMS
    public var swingGyroRms = 1.6
    /// Pocket: thigh motion is roughly planar; share of gyro energy on a single axis
    public var pocketAxisConcentration = 0.8
    /// A yaw-rate energy ratio at stride frequency (1×) vs step frequency (2×) above this also supports swinging
    public var swingStrideRatio = 3.0
    /// Upper gyro RMS for handheld (reading / upright / call); above it and not like pocket / swinging → jiggling in a bag
    public var handheldGyroRmsMax = 0.9
    /// Linear acceleration std dev above this (m/s²) with little gyro: bouncing in a bag
    public var bagAccelStdMin = 3.0

    // "Handling the phone" event: a gyro burst lasting handledWindowS (peak rad/s above handledGyroPeak, and above handledGyroOverGait × the gyro RMS of the preceding stride),
    // with the **stride average** of "up" turning more than handledTiltChangeDeg between the stride before and the stride after the burst.
    // Stride averages are compared because when walking with the phone in a pocket / swinging, thigh and arm already swing tens of degrees each stride; comparing instantaneous values 1 s apart
    // fires constantly when cadence is not exactly 2 Hz (each false alarm rescatters over the full circle and keeps loss detection suppressed). So the event fires one stride later (≈1 s)
    public var handledGyroPeak = 2.5
    public var handledGyroOverGait = 1.5
    public var handledTiltChangeDeg = 40.0
    public var handledWindowS = 1.0
    /// Range of stride period (two steps) (s); handledDefaultStrideS when cadence is unknown
    public var handledStrideMinS = 0.9
    public var handledStrideMaxS = 1.5
    public var handledDefaultStrideS = 1.0
    public var handledCooldownS = 1.5
    /// How long (s) the hand is considered still moving after the event: candidates are not updated meanwhile (a gyro burst would be misread as swinging); at the end the window is cleared and only later samples are used
    public var handlingS = 1.2
    /// Fast re-decision period after the hand stops (s): decide as soon as the window holds fastWindowS, hysteresis shrinks to fastHysteresisS, cutting mode switch delay from ~4 s to ~2.5 s
    public var fastDecideS = 4.0
    public var fastWindowS = 1.0
    public var fastHysteresisS = 0.5

    public init() {}
}

/// Window features used by the classifier (public for offline fitting / debug logging).
public struct CarryFeatures {
    public var tiltZDeg = 0.0
    public var tiltYDeg = 0.0
    public var tiltYStdDeg = 0.0
    public var gyroRms = 0.0
    public var yawRateRms = 0.0
    /// Share of gyro energy on the strongest single device axis (0.33 uniform … 1 single axis)
    public var axisConcentration = 0.0
    public var accelStd = 0.0
    public var vertAccelStd = 0.0
    public var horizAccelStd = 0.0
    /// Yaw-rate energy ratio at f_step/2 vs f_step (0 without a cadence estimate)
    public var strideRatio = 0.0
    public var stepFreqHz = 0.0
    public var proximityNear: Bool?
}

/// One frame of classifier output.
public struct CarryState {
    /// Current decision (including still / unknown).
    public var mode: CarryMode
    /// Latest carry pose (excluding still / unknown); kept while standing still.
    public var activeMode: CarryMode
    /// This sample triggered a "handling the phone" event.
    public var handled: Bool
    /// Angle between screen normal and vertical (degrees).
    public var tiltDeg: Double
    public var features: CarryFeatures
    /// When the current `mode` was decided (Unix ms). After "handling the phone" it is decided again even if it comes back to the same mode,
    /// so FusionEngine knows the classifier has re-decided after the event.
    public var decidedAtMs: Int64 = 0
}

/// Carry-mode classifier: gravity-frame features + rules with configurable thresholds (placeholders, to be learned from data), 1.5 s hysteresis, plus a "handling the phone" event.
///
/// Why rules rather than a model: there is no data of our own yet; every rule threshold can be explained and unit-tested,
/// and once our own data arrives they can be replaced with an offline-learned threshold table (the same `CarryModeThresholds`).
/// Not thread-safe; driven by FusionEngine / the App on one serial queue.
public final class CarryModeClassifier {
    public var thresholds: CarryModeThresholds
    /// Optional on the App side: proximity sensor (true at the ear / in a pocket). nil = unavailable.
    public var proximityNear: Bool?

    public private(set) var state = CarryState(mode: .unknown, activeMode: .unknown, handled: false, tiltDeg: 0,
                                               features: CarryFeatures())
    public var mode: CarryMode { state.mode }
    public var activeMode: CarryMode { state.activeMode }
    public var tiltDeg: Double { state.tiltDeg }
    public var features: CarryFeatures { state.features }
    /// Unit vector of "up" in the device frame (gravity columns / acceleration low-pass).
    private(set) var up = FusionVec3(0, 0, 1)
    private var hasUp = false

    // Sample ring buffer (50 Hz × windowS)
    private struct Row { var t: Int64; var tiltZ: Double; var tiltY: Double; var w: FusionVec3; var yaw: Double; var aLin: Double; var aV: Double; var aH: Double; var upv: FusionVec3 }
    private var rows: [Row] = []
    /// Longer history (up direction, gyro magnitude) for "handling the phone" detection, about 5 s
    private var hist: [(t: Int64, up: FusionVec3, w: Double)] = []
    private var lastT: Int64?
    private var sinceEval = 0
    private var candidate: CarryMode = .unknown
    private var candidateSince: Int64 = 0
    private var lastHandledT: Int64 = Int64.min / 2
    /// Handling the phone (no candidate updates before this time); at the end the window is cleared and a fast re-decision period starts (until fastUntil)
    private var handlingUntil: Int64 = Int64.min / 2
    private var handlingActive = false
    private var clearBefore: Int64 = Int64.min / 2
    private var fastUntil: Int64 = Int64.min / 2
    private var needsRedecision = false
    private var decidedAt: Int64 = 0
    private var current: CarryMode = .unknown
    private var active: CarryMode = .unknown

    public init(thresholds: CarryModeThresholds = CarryModeThresholds()) {
        self.thresholds = thresholds
    }

    public func reset() {
        state = CarryState(mode: .unknown, activeMode: .unknown, handled: false, tiltDeg: 0, features: CarryFeatures())
        up = FusionVec3(0, 0, 1); hasUp = false
        rows.removeAll(keepingCapacity: true)
        hist.removeAll(keepingCapacity: true)
        lastT = nil; sinceEval = 0
        candidate = .unknown; candidateSince = 0
        lastHandledT = Int64.min / 2
        handlingUntil = Int64.min / 2; handlingActive = false; fastUntil = Int64.min / 2; clearBefore = Int64.min / 2
        needsRedecision = false; decidedAt = 0
        current = .unknown; active = .unknown
    }

    /// Advances one sample. `useSampleGravity`: use the sample's gravity columns as "up" when present.
    @discardableResult
    public func process(_ s: IMUSample, useSampleGravity: Bool = true) -> CarryState {
        let a = FusionVec3(s.ax, s.ay, s.az)
        let g = FusionVec3(s.gx, s.gy, s.gz)
        guard a.norm.isFinite, g.norm.isFinite else { return state }
        var dt = 0.0
        if let l = lastT { dt = Double(s.tMs - l) / 1000 }
        lastT = s.tMs
        if dt <= 0 || dt > 1 {
            // First sample / time going backwards / gap: start over
            rows.removeAll(keepingCapacity: true)
            hist.removeAll(keepingCapacity: true)
            hasUp = false
            dt = 0
        }
        // Up direction
        if useSampleGravity, let u = s.upFromSample {
            up = u; hasUp = true
        } else if a.norm > 1 {
            if !hasUp { up = a.normalized; hasUp = true }
            else {
                let al = FusionMath.lpfAlpha(dt: dt, tau: thresholds.gravityTauS)
                let mixed = up * (1 - al) + a.normalized * al
                if mixed.norm > 1e-6 { up = mixed.normalized }
            }
        }
        guard hasUp else { return state }
        let tiltZ = FusionMath.degrees(FusionVec3(0, 0, 1).angle(to: up))
        let tiltY = FusionMath.degrees(FusionVec3(0, 1, 0).angle(to: up))
        // Linear acceleration (gravity removed): subtract the gravity columns if present, otherwise g·up
        let grav = s.gravity.map { FusionVec3($0.x, $0.y, $0.z) } ?? up * FusionMath.gravity
        let lin = a - grav
        let aV = lin.dot(up)
        let aH = lin.horizontal(up: up).norm
        rows.append(Row(t: s.tMs, tiltZ: tiltZ, tiltY: tiltY, w: g, yaw: g.dot(up), aLin: lin.norm, aV: aV, aH: aH, upv: up))
        let winMs = Int64(thresholds.windowS * 1000)
        while let f = rows.first, s.tMs - f.t > winMs { rows.removeFirst() }

        hist.append((s.tMs, up, g.norm))
        while let f = hist.first, s.tMs - f.t > 5000 { hist.removeFirst() }

        var handled = false
        // "Handling the phone" event (see CarryModeThresholds): checked every sample, confirmed one stride after the burst
        if s.tMs - lastHandledT >= Int64(thresholds.handledCooldownS * 1000), let peakT = detectHandled(now: s.tMs) {
            handled = true
            lastHandledT = s.tMs
            // One stride has passed by confirmation: "hand still moving" counts handlingS from the gyro peak, and the window keeps only later samples
            handlingUntil = max(s.tMs, peakT + Int64(thresholds.handlingS * 1000))
            clearBefore = handlingUntil
            handlingActive = true
            fastUntil = handlingUntil + Int64(thresholds.fastDecideS * 1000)
        }
        if handlingActive, s.tMs >= handlingUntil {
            // The hand stopped: keep only later samples in the window, fast re-decision
            let cb = clearBefore
            rows.removeAll { $0.t < cb }
            handlingActive = false
            needsRedecision = true
            candidate = .unknown
            candidateSince = s.tMs
        }

        // Window statistics every 5 samples (10 Hz): enough, and saves power
        sinceEval += 1
        var feats = state.features
        if sinceEval >= 5 || rows.count < 5 {
            sinceEval = 0
            feats = computeFeatures(now: s.tMs)
            if !handlingActive {
                let fast = s.tMs < fastUntil
                let minSpan = fast ? thresholds.fastWindowS : thresholds.windowS * 0.9
                let filled = rows.count >= 2, span = rows.count >= 2 ? Double(s.tMs - rows[0].t) / 1000 : 0
                let now = filled && span >= minSpan ? classify(feats) : .unknown
                if now != candidate { candidate = now; candidateSince = s.tMs }
                let hold = Int64((fast ? thresholds.fastHysteresisS : thresholds.hysteresisS) * 1000)
                let settled = now == candidate && s.tMs - candidateSince >= hold && now != .unknown
                if (current == .unknown && now != .unknown) || (settled && (current != candidate || needsRedecision)) {
                    current = candidate
                    decidedAt = s.tMs
                    needsRedecision = false
                    if current.isCarryPosture { active = current }
                }
            }
        }
        feats.proximityNear = proximityNear
        state = CarryState(mode: current, activeMode: active, handled: handled, tiltDeg: tiltZ, features: feats, decidedAtMs: decidedAt)
        return state
    }

    /// "Handling the phone": returns the time of the gyro peak within the burst when confirmed, otherwise nil.
    /// Timeline (P = stride period, B = handledWindowS): before [now−2P−B, now−P−B], burst [now−P−B, now−P], after [now−P, now].
    private func detectHandled(now: Int64) -> Int64? {
        let t = thresholds
        let fs = state.features.stepFreqHz
        let strideS = fs > 0 ? FusionMath.clamp(2 / fs, t.handledStrideMinS, t.handledStrideMaxS) : t.handledDefaultStrideS
        let p = Int64(strideS * 1000), b = Int64(t.handledWindowS * 1000)
        guard let first = hist.first, first.t <= now - 2 * p - b + 40 else { return nil }
        // The "before" part must not overlap the previous event's burst / after part (one handling is reported once)
        guard now - 2 * p - b >= clearBefore else { return nil }
        var before = FusionVec3(0, 0, 0), after = FusionVec3(0, 0, 0)
        var nb = 0, na = 0, w2 = 0.0, peak = 0.0, peakT = now - p
        for h in hist {
            if h.t < now - 2 * p - b { continue }
            if h.t < now - p - b { before = before + h.up; nb += 1; w2 += h.w * h.w }
            else if h.t < now - p { if h.w > peak { peak = h.w; peakT = h.t } }
            else { after = after + h.up; na += 1 }
        }
        guard nb >= 5, na >= 5, before.norm > 1e-6, after.norm > 1e-6 else { return nil }
        let gaitRms = (w2 / Double(nb)).squareRoot()
        guard peak >= max(t.handledGyroPeak, t.handledGyroOverGait * gaitRms) else { return nil }
        guard FusionMath.degrees(before.normalized.angle(to: after.normalized)) >= t.handledTiltChangeDeg else { return nil }
        return peakT
    }

    // MARK: - Features

    private func computeFeatures(now: Int64) -> CarryFeatures {
        var f = CarryFeatures()
        let n = Double(rows.count)
        guard rows.count >= 2 else { return f }
        var sz = 0.0, sy = 0.0, sy2 = 0.0, sw2 = 0.0, syaw2 = 0.0, sa = 0.0, sa2 = 0.0, sv = 0.0, sv2 = 0.0, sh = 0.0, sh2 = 0.0
        var ax2 = 0.0, ay2 = 0.0, az2 = 0.0
        for r in rows {
            sz += r.tiltZ; sy += r.tiltY; sy2 += r.tiltY * r.tiltY
            sw2 += r.w.dot(r.w); syaw2 += r.yaw * r.yaw
            ax2 += r.w.x * r.w.x; ay2 += r.w.y * r.w.y; az2 += r.w.z * r.w.z
            sa += r.aLin; sa2 += r.aLin * r.aLin
            sv += r.aV; sv2 += r.aV * r.aV
            sh += r.aH; sh2 += r.aH * r.aH
        }
        func sd(_ s: Double, _ s2: Double) -> Double { max(s2 / n - (s / n) * (s / n), 0).squareRoot() }
        f.tiltZDeg = sz / n
        f.tiltYDeg = sy / n
        f.tiltYStdDeg = sd(sy, sy2)
        f.gyroRms = (sw2 / n).squareRoot()
        f.yawRateRms = (syaw2 / n).squareRoot()
        f.axisConcentration = sw2 > 1e-9 ? max(ax2, ay2, az2) / sw2 : 0
        f.accelStd = sd(sa, sa2)
        f.vertAccelStd = sd(sv, sv2)
        f.horizAccelStd = sd(sh, sh2)
        // Cadence: positive zero crossings of vertical linear acceleration
        var crossings = 0
        for i in 1..<rows.count where rows[i - 1].aV < 0 && rows[i].aV >= 0 { crossings += 1 }
        let span = Double(rows[rows.count - 1].t - rows[0].t) / 1000
        if span > 0.5, f.vertAccelStd > 0.5 {
            let fs = Double(crossings) / span
            if fs >= 1.0, fs <= 3.5 {
                f.stepFreqHz = fs
                // Two-point DFT: yaw-rate energy ratio at fs/2 vs fs
                func energy(_ hz: Double) -> Double {
                    var re = 0.0, im = 0.0
                    for r in rows {
                        let ph = 2 * Double.pi * hz * Double(r.t - rows[0].t) / 1000
                        re += r.yaw * cos(ph); im += r.yaw * sin(ph)
                    }
                    return re * re + im * im
                }
                let e1 = energy(fs / 2), e2 = energy(fs)
                f.strideRatio = e1 / max(e2, 1e-9)
            }
        }
        return f
    }

    // MARK: - Rules (placeholders, to be learned from data)

    /// Previous carry poses that can switch straight to upright (the hand is still holding the phone)
    static let handheldLineage: Set<CarryMode> = [.texting, .upright, .calling]

    func classify(_ f: CarryFeatures) -> CarryMode {
        let t = thresholds
        if f.accelStd < t.stillAccelStd && f.gyroRms < t.stillGyroRms { return .still }
        let vertical = f.tiltZDeg >= t.verticalTiltZMin && f.tiltZDeg <= t.verticalTiltZMax
        let hanging = f.tiltYDeg >= t.hangingTiltYMin
        if f.gyroRms >= t.movingGyroRms {
            // Turning a lot: pocket (large, single-axis, hanging / vertical), swinging (very large, multi-axis), otherwise jiggling in a bag
            let pocketLike = f.gyroRms >= t.pocketGyroRms && f.axisConcentration >= t.pocketAxisConcentration && (hanging || vertical)
            if pocketLike { return .pocket }
            if f.gyroRms >= t.swingGyroRms { return .swinging }
            if hanging && f.strideRatio >= t.swingStrideRatio { return .swinging }
            return .bag
        }
        // Turning little: handheld geometry, or bouncing in a bag
        if f.accelStd >= t.bagAccelStdMin { return .bag }
        if f.tiltZDeg < t.textingTiltZMax { return .texting }
        if vertical {
            // Upright (AR pose, δ ≈ 0) and a call at the ear (δ ≈ ±90°) differ in the gravity frame only by long-axis tilt, and the cost of confusing them is asymmetric
            // (treating a call as upright applies the tight δ ≈ 0 prior and is 90° off), so whenever the proximity sensor says "covered" it is a call;
            // without a proximity sensor, rely on the placeholder long-axis tilt thresholds
            if proximityNear == true { return .calling }
            // Upright's δ≈0 is a tight prior. Phones in a bag / chest pocket / backpack side pocket are often vertical with little gyro too, but δ is unknown (often 180°),
            // so upright is only accepted when coming from handheld (reading / upright / call); otherwise treat it as "bag" with unknown δ (full circle). Placeholder rule, to be learned from data
            if f.tiltYDeg <= t.uprightTiltYMax { return CarryModeClassifier.handheldLineage.contains(active) ? .upright : .bag }
            if f.tiltYDeg >= t.callingTiltYMin && f.tiltYDeg <= t.callingTiltYMax && proximityNear != false { return .calling }
            return .bag
        }
        return .bag
    }
}
