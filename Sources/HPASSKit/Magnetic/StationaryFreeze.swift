import Foundation

/// Stationary freeze decision (office: sitting at a desk, standing in a meeting): stationary long enough while in a room → freeze; unfreeze only once **really walking**.
///
/// "Stationary" is given by the caller (the stationary flag from the pedometer / attitude, e.g. the inertial engine's `isMoving`). Unfreezing looks at steps, not "not stationary":
/// false steps in a pocket while seated come exactly from moving the chair, shifting posture or reaching for something; "unfreeze after 0.5 s not stationary" would unfreeze exactly when freezing matters most.
/// Now it takes `releaseSteps` consecutive steps with walking-like intervals (`stepMinIntervalS`–`stepMaxIntervalS`) to unfreeze,
/// and tells positioning when that run of steps began (`releaseWalkStartMs`), so positioning replays the displacement buffered after that moment and the first steps after standing up are not lost.
/// Without a step count the caller falls back to "not stationary for `releaseAfterS`".
///
/// Freezing / unfreezing itself is in `MagneticLocalizer.freezeStationary` / `releaseStationaryFreeze` (gated by `MagneticConfig.stationaryFreeze`).
/// All thresholds are placeholders (to be calibrated on our own two-iPhone data) and configurable.
public struct StationaryFreezeDetector {
    public enum Event: Equatable {
        case freeze
        case release
    }

    /// How long (seconds) stationary before freezing. Placeholder (to be calibrated on our own two-iPhone data)
    public var freezeAfterS: Double = 20
    /// This many consecutive steps (walking-like intervals) count as getting up and walking. Placeholder (to be calibrated on our own two-iPhone data)
    public var releaseSteps = 3
    public var stepMinIntervalS = 0.3
    public var stepMaxIntervalS = 1.2
    /// Without a step count: how long (seconds) not stationary before unfreezing. Placeholder (to be calibrated on our own two-iPhone data)
    public var releaseAfterS: Double = 4

    public private(set) var frozen = false
    /// Time of the first step of the run behind the latest unfreeze (only for step-based unfreezing): positioning replays the frozen displacement from here
    public private(set) var releaseWalkStartMs: Int64?
    private var stillSinceMs: Int64?
    private var movingSinceMs: Int64?
    private var lastStepCount: Int?
    private var lastStepMs: Int64?
    private var streak = 0
    private var streakStartMs: Int64?

    public init(freezeAfterS: Double = 20, releaseSteps: Int = 3, releaseAfterS: Double = 4) {
        self.freezeAfterS = freezeAfterS
        self.releaseSteps = releaseSteps
        self.releaseAfterS = releaseAfterS
    }

    /// Feeds the stationary flag for one moment. `stepCount`: the inertial engine's cumulative steps (nil if unavailable; falls back to time-based unfreezing).
    /// inRoom = currently estimated to be in a room (standing in a corridor / doorway does not freeze). Returns the action for this moment (nil if none).
    public mutating func update(tMs: Int64, still: Bool, stepCount: Int? = nil,
                                inRoom: @autoclosure () -> Bool = true) -> Event? {
        // Steps: continue the run when the interval looks like walking, otherwise restart counting from this step
        if let n = stepCount {
            if let l = lastStepCount, n > l {
                if streak > 0, let ls = lastStepMs, Double(tMs - ls) / 1000 >= stepMinIntervalS / Double(n - l),
                   Double(tMs - ls) / 1000 <= stepMaxIntervalS {
                    streak += n - l
                } else {
                    streak = n - l
                    streakStartMs = tMs
                }
                lastStepMs = tMs
            } else if let ls = lastStepMs, Double(tMs - ls) / 1000 > stepMaxIntervalS {
                streak = 0
                streakStartMs = nil
            }
            lastStepCount = n
        }
        if still {
            movingSinceMs = nil
            if stillSinceMs == nil { stillSinceMs = tMs }
            if !frozen, let s = stillSinceMs, Double(tMs - s) / 1000 >= freezeAfterS, inRoom() {
                frozen = true
                streak = 0
                streakStartMs = nil
                return .freeze
            }
            return nil
        }
        stillSinceMs = nil
        guard frozen else { return nil }
        if stepCount != nil {
            if streak >= releaseSteps {
                frozen = false
                releaseWalkStartMs = streakStartMs
                movingSinceMs = nil
                return .release
            }
            return nil
        }
        if movingSinceMs == nil { movingSinceMs = tMs }
        if let m = movingSinceMs, Double(tMs - m) / 1000 >= releaseAfterS {
            frozen = false
            movingSinceMs = nil
            releaseWalkStartMs = nil
            return .release
        }
        return nil
    }

    public mutating func reset() {
        frozen = false
        stillSinceMs = nil
        movingSinceMs = nil
        lastStepCount = nil
        lastStepMs = nil
        streak = 0
        streakStartMs = nil
        releaseWalkStartMs = nil
    }
}

extension MagneticLocalizer {
    /// Wires the stationary decision into positioning: freeze → `freezeStationary` (if it did not freeze — not converged / room uncertain / switch off — the decider also returns to unfrozen),
    /// unfreeze → `releaseStationaryFreeze` (step-based unfreezing replays that run's displacement). Call it **before** the `step` for the same moment,
    /// so displacement during the freeze can be buffered by time. Returns what actually happened at this moment.
    @discardableResult
    public func feedStationary(_ det: inout StationaryFreezeDetector, tMs: Int64, still: Bool,
                               stepCount: Int? = nil) -> StationaryFreezeDetector.Event? {
        noteStationaryTime(tMs)
        // The room check is done only once the freeze duration is reached (it walks the particles, and the stationary flag arrives every frame)
        func inRoom() -> Bool {
            guard let g = walkable?.rooms else { return true }
            return (roomMasses(in: g).max() ?? 0) > 0
        }
        switch det.update(tMs: tMs, still: still, stepCount: stepCount, inRoom: inRoom()) {
        case .freeze?:
            if freezeStationary() { return .freeze }
            det.reset()
            return nil
        case .release?:
            releaseStationaryFreeze(replaySinceMs: det.releaseWalkStartMs)
            return .release
        case nil:
            return nil
        }
    }
}
