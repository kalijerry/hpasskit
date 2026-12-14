import Foundation

/// Assesses the starting gait from detected steps and applies one bounded correction to inertial step lengths that come out short.
/// The cadence model is a prior still to be validated by replay. Gyro and gravity are only used to judge whether the holding pose is stable.
struct StartupStrideAdaptation {
    private static let minIntervalMs = 340.0
    private static let maxIntervalMs = 1150.0
    private static let distanceLimitM = 5.0
    private static let durationLimitMs = 8000.0

    private var firstStepTMs: Int64?
    private var baseDistanceM = 0.0
    private var confirmedGait = false
    private var finished = false
    /// Leaves experimental interpolation at a confirmed step boundary, so distance pre-advanced during start-up is not carried into the base step length.
    private(set) var usesStartupInterpolation = true

    private var candidate: FusionStepEvent?
    private var previousIntervalMs: Double?
    private var lastSampleTMs: Int64?
    private var lastActivityTMs: Int64?
    private var lastInterruptionTMs: Int64?
    private var poseUp: FusionVec3?

    mutating func observe(tMs: Int64, gyro: FusionVec3, up: FusionVec3, dynamicAccel: Double) {
        defer { lastSampleTMs = tMs }
        // Tilt threshold about 25°; covers slow pose changes where the instantaneous angular rate is small.
        let changedPose = poseUp.map { $0.dot(up) < 0.90 } ?? false
        let gap = lastSampleTMs.map { Double(tMs) - Double($0) } ?? 0
        if poseUp == nil || changedPose { poseUp = up }
        let rate = gyro.norm
        if !rate.isFinite || !dynamicAccel.isFinite || rate > 1.8 || changedPose || gap < 0 || gap > 300 {
            interrupt(tMs: tMs)
            return
        }
        if abs(dynamicAccel) >= 0.35 { lastActivityTMs = tMs }
        if let lastStep = candidate, Double(tMs) - Double(lastStep.tMs) > Self.maxIntervalMs {
            clearCadence()
        }
    }

    mutating func interrupt(tMs: Int64) {
        lastInterruptionTMs = tMs
        lastActivityTMs = nil
        clearCadence()
    }

    private mutating func clearCadence() {
        if confirmedGait {
            finished = true
        } else {
            firstStepTMs = nil
        }
        candidate = nil
        previousIntervalMs = nil
    }

    /// Interpolation needs two consistent confirmed steps first, and motion evidence must still be present near the current sample.
    func allowsInterpolation(tMs: Int64) -> Bool {
        guard let lastStep = candidate, let interval = previousIntervalMs, let activity = lastActivityTMs else {
            return false
        }
        let sinceStepMs = Double(tMs) - Double(lastStep.tMs)
        return sinceStepMs >= 0 && sinceStepMs <= min(Self.maxIntervalMs, interval * 1.2)
            && tMs >= activity && Double(tMs) - Double(activity) <= 160
    }

    mutating func stepLength(for event: FusionStepEvent, moving: Bool, maximumM: Double) -> Double {
        let baseM = event.lengthM
        defer { if finished { usesStartupInterpolation = false } }
        guard !finished else { return baseM }
        // Every confirmed step uses distance budget; failing to establish a cadence for long also ends the experimental interpolation.
        baseDistanceM += baseM
        if baseDistanceM >= Self.distanceLimitM {
            finished = true
            return baseM
        }

        // The detector's peak-to-valley swing is the evidence of a full step. The extra thresholds only gate correction and interpolation; the original step count is kept.
        let sinceInterruption = lastInterruptionTMs.map { Double(event.tMs) - Double($0) } ?? .infinity
        guard moving, sinceInterruption >= 450, (1.4...18).contains(event.accelRange) else {
            clearCadence()
            return baseM
        }
        guard let lastStep = candidate else {
            startCadence(at: event)
            return baseM
        }
        let interval = Double(event.tMs) - Double(lastStep.tMs)
        let rangeRatio = min(event.accelRange, lastStep.accelRange) / max(event.accelRange, lastStep.accelRange)
        let previousInterval = previousIntervalMs
        let intervalMatches = previousInterval.map { abs(interval - $0) <= 0.25 * max(interval, $0) } ?? true
        guard (Self.minIntervalMs...Self.maxIntervalMs).contains(interval), rangeRatio >= 0.55, intervalMatches else {
            clearCadence()
            if !finished { startCadence(at: event) }
            return baseM
        }
        candidate = event
        previousIntervalMs = interval
        let elapsedMs = Double(event.tMs) - Double(firstStepTMs ?? event.tMs)
        guard let previousInterval else { return baseM }
        confirmedGait = true
        if elapsedMs >= Self.durationLimitMs {
            finished = true
            return baseM
        }

        // The cadence prior only fills the shortfall of the Weinberg step length. Per-step increment at most 12 cm or 18% of the base step length.
        let cadenceHz = 2000 / (interval + previousInterval)
        let cadenceLengthM = FusionMath.clamp(0.66 + 0.22 * (cadenceHz - 1.8), 0.48, 0.80)
        let deficitM = max(0, min(cadenceLengthM - baseM, 0.12, 0.18 * baseM, maximumM - baseM))

        // Measure how far the step midpoint is from the end of the start-up phase, and ease back to the base step length over the last part.
        let distanceWeight = (Self.distanceLimitM - baseDistanceM + 0.5 * baseM) / 3.0
        let timeWeight = (Self.durationLimitMs - elapsedMs) / 3000
        let weight = FusionMath.clamp(min(distanceWeight, timeWeight), 0, 1)
        return baseM + deficitM * weight * weight * (3 - 2 * weight)
    }

    private mutating func startCadence(at event: FusionStepEvent) {
        candidate = event
        firstStepTMs = event.tMs
    }
}
