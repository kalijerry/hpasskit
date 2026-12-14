import Foundation

/// Mode of vertical movement.
public enum VerticalMode: String, Codable {
    case elevator      // elevator: fast vertical speed (≥ 0.6 m/s), almost no steps
    case escalator     // escalator / standing on a ramp: slow vertical speed, almost no steps
    case stairs        // stairs (or walking on an escalator): sustained step rate
}

/// A completed floor change.
public struct FloorChange: Equatable {
    public let startMs: Int64
    public let endMs: Int64
    /// Floor difference, positive going up.
    public let deltaFloors: Int
    /// Height difference from pressure (m), positive up.
    public let deltaMeters: Double
    public let mode: VerticalMode
    /// Maximum vertical speed within the movement (m/s, absolute, over the `speedWindowS` window).
    public let peakSpeed: Double
    /// Step rate (steps/s) while the vertical speed was above the threshold.
    public let stepRate: Double
}

/// Barometric floor detection: only **relative** height change, independent of absolute pressure (weather can change 1 hPa ≈ 8 m in an hour).
///
/// Method:
/// 1. pressure (or CMAltimeter relative altitude) → height, exponential low-pass;
/// 2. vertical speed from the height difference over the last `speedWindowS` seconds; |speed| above `movingSpeed` for a while → "moving vertically";
/// 3. speed falls back and stays settled for `settleS` seconds → movement ends; the height difference is quantized to floors by floor height (less than a floor but above `minChangeM` counts as ±1);
/// 4. classify elevator / escalator / stairs by mean vertical speed and step rate. The class can snap particles to connectors of that type.
///
/// Each movement computes its own height difference, so weather drift while stationary does not accumulate into floor changes.
/// Not thread-safe; call it on the same serial queue as other sensor callbacks.
public final class FloorDetector {
    public struct Config {
        /// Typical floor height (m). Malls 4.5–6, offices 3.5–4, car parks 3–3.5.
        public var floorHeightM: Double = 4.5
        /// Height differences below this are not a floor change (mezzanines, ramps, pressure jumps from opening doors).
        public var minChangeM: Double = 2.5
        /// Low-pass time constant (s).
        public var smoothingTauS: Double = 1.0
        /// Window for vertical speed (s).
        public var speedWindowS: Double = 3.0
        /// Above this counts as "going up or down" (m/s). Stairs about 0.15–0.3, escalators about 0.2–0.3, elevators ≥ 1.
        public var movingSpeed: Double = 0.1
        /// How long above the threshold before it counts as started (s).
        public var startHoldS: Double = 1.5
        /// How long settled after falling back before it counts as ended (s).
        public var settleS: Double = 3.0
        /// Maximum vertical speed above this with no steps → elevator.
        public var elevatorSpeed: Double = 0.6
        /// Step rate above this → stairs (steps/s).
        public var stairsStepRate: Double = 0.8
        public init() {}
    }

    public let config: Config
    /// Current floor (relative to the starting floor, or an absolute floor set by the caller).
    public private(set) var floor: Int
    /// Current low-passed relative height (m).
    public private(set) var altitudeM: Double = 0
    /// Whether going up or down right now.
    public private(set) var isMovingVertically = false
    /// All changes so far, in time order.
    public private(set) var changes: [FloorChange] = []

    private var referenceHPa: Double?
    private var lastMs: Int64?
    private var hasAltitude = false
    private var history: [(t: Int64, h: Double)] = []
    private var aboveSinceMs: Int64?
    private var belowSinceMs: Int64?
    private var segStartMs: Int64 = 0
    private var segStartAlt: Double = 0
    private var stepTimes: [Int64] = []
    private var coreStartMs: Int64 = 0
    private var coreEndMs: Int64 = 0
    private var peakSpeed: Double = 0

    public init(startFloor: Int = 0, config: Config = Config()) {
        self.floor = startFloor
        self.config = config
    }

    /// The user or another source (Wi-Fi, map, vision) confirmed the floor: set it directly without affecting detection in progress.
    public func setFloor(_ f: Int) { floor = f }

    /// Pressure reading (hPa). The first reading is the reference; later ones are converted to relative height (International Standard Atmosphere formula).
    @discardableResult
    public func addPressure(tMs: Int64, hPa: Double) -> FloorChange? {
        guard hPa > 100, hPa < 1200 else { return nil }
        if referenceHPa == nil { referenceHPa = hPa }
        let h = 44330.0 * (1 - pow(hPa / referenceHPa!, 1 / 5.255))
        return addRelativeAltitude(tMs: tMs, meters: h)
    }

    /// Relative height (m, positive up), e.g. CMAltimeter's relativeAltitude.
    @discardableResult
    public func addRelativeAltitude(tMs: Int64, meters: Double) -> FloorChange? {
        guard meters.isFinite else { return nil }
        if let last = lastMs, tMs <= last { return nil }
        if hasAltitude, let last = lastMs {
            let dt = Double(tMs - last) / 1000
            let a = 1 - exp(-dt / max(config.smoothingTauS, 1e-3))
            altitudeM += a * (meters - altitudeM)
        } else {
            altitudeM = meters
            hasAltitude = true
        }
        lastMs = tMs

        history.append((t: tMs, h: altitudeM))
        let keepFrom = tMs - Int64(config.speedWindowS * 1000)
        while history.count > 2, history[1].t <= keepFrom { history.removeFirst() }
        let speed = verticalSpeed()

        if !isMovingVertically {
            if abs(speed) > config.movingSpeed {
                if aboveSinceMs == nil {
                    aboveSinceMs = tMs
                    // The movement starts at "the start of the window that exceeded the threshold" with the earliest height in the window, so the beginning is not lost
                    segStartMs = history.first?.t ?? tMs
                    segStartAlt = history.first?.h ?? altitudeM
                }
                peakSpeed = max(peakSpeed, abs(speed))
                if tMs - aboveSinceMs! >= Int64(config.startHoldS * 1000) {
                    isMovingVertically = true
                    belowSinceMs = nil
                    coreStartMs = aboveSinceMs!
                    coreEndMs = tMs
                }
            } else {
                aboveSinceMs = nil
                peakSpeed = 0
            }
            pruneSteps(before: tMs - 30_000)
            return nil
        }

        peakSpeed = max(peakSpeed, abs(speed))
        if abs(speed) > config.movingSpeed { coreEndMs = tMs }
        if abs(speed) < config.movingSpeed / 2 {
            if belowSinceMs == nil { belowSinceMs = tMs }
            if tMs - belowSinceMs! >= Int64(config.settleS * 1000) {
                return finishSegment(endMs: tMs)
            }
        } else {
            belowSinceMs = nil
        }
        return nil
    }

    /// Each pedometer step (to tell stairs from elevators / escalators).
    public func addStep(tMs: Int64) {
        stepTimes.append(tMs)
    }

    private func verticalSpeed() -> Double {
        guard let first = history.first, let last = history.last, last.t > first.t else { return 0 }
        return (last.h - first.h) / (Double(last.t - first.t) / 1000)
    }

    private func pruneSteps(before t: Int64) {
        if let i = stepTimes.firstIndex(where: { $0 >= t }) {
            if i > 0 { stepTimes.removeFirst(i) }
        } else {
            stepTimes.removeAll()
        }
    }

    private func finishSegment(endMs: Int64) -> FloorChange? {
        isMovingVertically = false
        aboveSinceMs = nil
        belowSinceMs = nil
        let peak = peakSpeed
        peakSpeed = 0
        let delta = altitudeM - segStartAlt
        // Step rate is computed only while vertical speed is above the threshold, so steps walking into / out of an elevator do not count
        let coreDur = max(Double(coreEndMs - coreStartMs) / 1000, 1)
        let steps = stepTimes.filter { $0 >= coreStartMs && $0 <= coreEndMs }.count
        pruneSteps(before: endMs)
        guard abs(delta) >= config.minChangeM else { return nil }

        var floors = Int((delta / config.floorHeightM).rounded())
        if floors == 0 { floors = delta > 0 ? 1 : -1 }
        let rate = Double(steps) / coreDur
        let mode: VerticalMode
        if rate >= config.stairsStepRate {
            mode = .stairs
        } else if peak >= config.elevatorSpeed {
            mode = .elevator
        } else {
            mode = .escalator
        }
        let change = FloorChange(startMs: segStartMs, endMs: endMs, deltaFloors: floors,
                                 deltaMeters: delta, mode: mode, peakSpeed: peak, stepRate: rate)
        floor += floors
        changes.append(change)
        return change
    }
}
