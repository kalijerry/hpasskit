import Foundation

/// How the phone is held (for display). The pipeline is driven by `CarryMode`; this maps it to UI text.
public enum HoldPosture: String {
    case unknown
    /// Held flat, looking at the screen (screen near horizontal, facing up)
    case flat
    /// Tilted, looking at the screen (the usual walk-and-read pose)
    case reading
    /// Held upright, camera facing forward (AR pose)
    case upright
    /// Arm swinging
    case swinging
    /// At the ear (calling)
    case calling
    /// Trouser pocket
    case pocket
    /// In a bag
    case bag
    /// Face down, upside down, etc.
    case other

    public var title: String {
        switch self {
        case .unknown: return L("hold.unknown", "Unknown")
        case .flat: return L("hold.flat", "Flat")
        case .reading: return L("hold.reading", "Reading")
        case .upright: return L("hold.upright", "Upright")
        case .swinging: return L("hold.swinging", "Swinging")
        case .calling: return L("hold.calling", "At ear")
        case .pocket: return L("hold.pocket", "Pocket")
        case .bag: return L("hold.bag", "Bag")
        case .other: return L("hold.other", "Face down / pocket")
        }
    }

    /// Whether visual odometry (camera facing forward) can work.
    public var suitsCamera: Bool { self == .upright || self == .reading }

    /// Carry mode → hold posture. When still / unknown, classify by screen tilt (original behaviour: < 25° flat, < 70° reading, ≤ 115° upright, otherwise face down).
    public init(carry: CarryMode, tiltDeg: Double) {
        switch carry {
        case .texting: self = tiltDeg < 25 ? .flat : .reading
        case .upright: self = .upright
        case .calling: self = .calling
        case .swinging: self = .swinging
        case .pocket: self = .pocket
        case .bag: self = .bag
        case .still, .unknown:
            if tiltDeg < 25 { self = .flat }
            else if tiltDeg < 70 { self = .reading }
            else if tiltDeg <= 115 { self = .upright }
            else { self = .other }
        }
    }
}

/// Hold-posture classifier (for the UI): now a mapping shell over `CarryModeClassifier`; the public API (`process` / `reset` / `tiltDeg`) is unchanged.
/// When still, keep the old tilt rule; when walking, map from the carry mode. Switching uses the classifier's 1.5 s hysteresis.
public final class HoldClassifier {
    /// The underlying carry-mode classifier (the app can read `mode` / `features` directly, or set `proximityNear`).
    public let classifier: CarryModeClassifier
    private var current: HoldPosture = .unknown

    public init(thresholds: CarryModeThresholds = CarryModeThresholds()) {
        classifier = CarryModeClassifier(thresholds: thresholds)
    }

    public func reset() {
        classifier.reset()
        current = .unknown
        tiltDeg = 0
    }

    /// Angle between the screen normal and vertical (degrees). 0 = flat facing up, 90 = vertical, 180 = face down.
    public private(set) var tiltDeg: Double = 0

    /// Current carry mode (including still / unknown).
    public var carryMode: CarryMode { classifier.mode }
    /// The most recent carry posture (kept while standing still).
    public var activeCarryMode: CarryMode { classifier.activeMode }
    /// Optional proximity sensor from the app (true at the ear / in a pocket), used to separate calling from upright.
    public var proximityNear: Bool? {
        get { classifier.proximityNear }
        set { classifier.proximityNear = newValue }
    }

    public func process(_ s: IMUSample) -> HoldPosture {
        let a = FusionVec3(s.ax, s.ay, s.az)
        guard a.norm > 1 || s.gravity != nil else { return current }
        let st = classifier.process(s)
        tiltDeg = st.tiltDeg
        guard st.mode != .unknown || current == .unknown else { return current }
        current = HoldPosture(carry: st.mode, tiltDeg: tiltDeg)
        return current
    }
}
