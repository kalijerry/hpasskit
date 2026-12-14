import Foundation

// MARK: - Fix quality (NAV-004)

/// Quality of one positioning result. Navigation decides how to use the position from it (see `NavigationSession.onFix`):
///
/// | Quality | Navigation behaviour |
/// |---|---|
/// | searching | not located yet: no turns, no replanning, no arrival |
/// | coarse    | only roughly known (room only / very large uncertainty): rough direction and remaining distance only; no turns, no replanning, no arrival |
/// | reliable  | normal turn-by-turn navigation |
/// | degraded  | just jumped / uncertainty high: keep the current route and give turns as usual, but no replanning for "off route" and no arrival |
/// | lost      | was located, then lost: paused (like searching) until relocated |
public enum FixQuality: String, CaseIterable {
    case searching
    case coarse
    case reliable
    case degraded
    case lost

    /// Whether turn-by-turn instructions may be given
    public var allowsTurnInstructions: Bool { self == .reliable || self == .degraded }
    /// Whether going off route may trigger replanning
    public var allowsReplan: Bool { self == .reliable }
    /// Navigation paused (no instructions, only a "locating" notice)
    public var pausesNavigation: Bool { self == .searching || self == .lost }
}

/// Source of the position
public enum PositionSource: String {
    case magnetic       // magnetic particle filter
    case pdr            // pure step dead reckoning (no field map)
    case visual         // visual relocalization
    case fingerprint    // Bluetooth / Wi-Fi fingerprints
    case manual         // tapped by the user
    case unknown
}

/// Unified result handed from positioning to navigation: position + heading + uncertainty + quality.
public struct LocalizationFix {
    public var position: Point2
    public var timestampMs: Int64
    /// Map-frame heading (`FusionTypes` convention: 0 = +y, dx = L·sinθ, dy = L·cosθ). nil when the heading is not trustworthy
    public var headingRad: Double?
    public var headingUncertaintyRad: Double?
    /// 1σ position uncertainty (cm)
    public var uncertaintyCm: Double
    /// 0...1
    public var confidence: Double
    public var floorId: String?
    public var roomId: String?
    public var quality: FixQuality
    public var source: PositionSource

    public init(position: Point2, timestampMs: Int64, headingRad: Double? = nil, headingUncertaintyRad: Double? = nil,
                uncertaintyCm: Double, confidence: Double = 1, floorId: String? = nil, roomId: String? = nil,
                quality: FixQuality, source: PositionSource = .unknown) {
        self.position = position
        self.timestampMs = timestampMs
        self.headingRad = headingRad
        self.headingUncertaintyRad = headingUncertaintyRad
        self.uncertaintyCm = uncertaintyCm
        self.confidence = confidence
        self.floorId = floorId
        self.roomId = roomId
        self.quality = quality
        self.source = source
    }
}

/// Decides `FixQuality` from the localizer's output. Stateful: needs to know whether it was located before (searching vs lost) and the previous position (jumps).
public struct FixQualityClassifier {
    public struct Config {
        /// reliable only with uncertainty at most this (cm)
        public var reliableMaxUncertaintyCm: Double = 500
        /// Uncertainty above this is only coarse (cm)
        public var coarseMinUncertaintyCm: Double = 1000
        /// A jump this far within `jumpWindowMs` between fixes makes this fix degraded (cm)
        public var jumpCm: Double = 400
        public var jumpWindowMs: Int64 = 2000
        public init() {}
    }

    public var config: Config
    public private(set) var hadReliable = false
    private var last: (p: Point2, t: Int64)?

    public init(config: Config = .init()) { self.config = config }

    public mutating func reset() {
        hadReliable = false
        last = nil
    }

    /// - converged: the localizer considers itself located (cold-start convergence / tracking from a known start). With false, no position-level navigation is given.
    /// - roomOnly: only the room is recognized; the point position is not trustworthy
    public mutating func classify(position p: Point2, timestampMs t: Int64, uncertaintyCm u: Double,
                                  converged: Bool, roomOnly: Bool = false) -> FixQuality {
        defer { last = (p, t) }
        guard p.x.isFinite, p.y.isFinite, u.isFinite else { return hadReliable ? .lost : .searching }
        guard converged else { return hadReliable ? .lost : .searching }
        if roomOnly || u > config.coarseMinUncertaintyCm { return .coarse }
        if let l = last, t - l.t <= config.jumpWindowMs, t >= l.t, l.p.distance(to: p) > config.jumpCm {
            return .degraded
        }
        if u > config.reliableMaxUncertaintyCm { return .degraded }
        hadReliable = true
        return .reliable
    }
}

extension LocalizationFix {
    /// Magnetic localizer estimate → positioning result for navigation. `pdrHeadingRad` is the fused (step) heading; when the particles' posterior heading offset
    /// is trustworthy the corrected heading is used (see `MagneticEstimate.correctedHeading`), otherwise headingRad = nil.
    public static func from(_ e: MagneticEstimate, timestampMs: Int64, pdrHeadingRad: Double?,
                            classifier: inout FixQualityClassifier, source: PositionSource = .magnetic) -> LocalizationFix {
        let classified = classifier.classify(position: e.position, timestampMs: timestampMs, uncertaintyCm: e.uncertaintyCm,
                                    converged: e.converged, roomOnly: e.roomOnly)
        // Coasting may still follow the current route, but a dead-reckoned point without a magnetic anchor must not decide arrival or trigger replanning.
        let q: FixQuality = e.inertialCoasting && classified == .reliable ? .degraded : classified
        let h = pdrHeadingRad.flatMap { e.correctedHeading(pdrHeadingRad: $0) }
        return LocalizationFix(position: e.position, timestampMs: timestampMs, headingRad: h,
                               headingUncertaintyRad: h == nil ? nil : e.headingBiasSigmaRad,
                               uncertaintyCm: e.uncertaintyCm, confidence: e.confidence, roomId: e.roomId,
                               quality: q, source: source)
    }
}

// MARK: - Arrival (NAV-002)

/// Arrival decision. It used to check only "remaining distance projected on the route ≤ 120 cm" once: on the other side of a shelf / in the next room the projection still lands near the end;
/// a position jump or 5 m of uncertainty also announced arrival, and navigation stopped.
///
/// Now all of these must hold **together**, `requiredConsecutive` times in a row, for at least `minDwellMs`:
/// 1. the route still has a target point (unreachable targets / a degenerate one-point route have none and never arrive);
/// 2. fix quality reliable, uncertainty ≤ `maxUncertaintyCm`;
/// 3. **straight-line distance** to the target ≤ `arriveCm`, lateral offset from the route ≤ `maxLateralCm`, remaining along the route ≤ `maxRemainingCm`;
/// 4. the straight line to the target does not cross shelves or walls (`lineClear`, usually `RoutePlanner.isLineClear`): the back of the shelf does not count;
/// 5. no sudden jump since the previous fix (> `maxJumpCm` resets the count).
public struct ArrivalPolicy {
    public struct Config {
        public var arriveCm: Double = NavInstruction.arriveCm
        public var maxLateralCm: Double = 150
        public var maxRemainingCm: Double = 250
        public var maxUncertaintyCm: Double = 350
        public var requiredConsecutive: Int = 3
        public var minDwellMs: Int64 = 800
        public var maxJumpCm: Double = 300
        public init() {}
    }

    /// Why arrival has not been reached yet (for diagnostics / tests)
    public enum Reason: Equatable {
        case arrived
        case noTarget
        case quality(FixQuality)
        case uncertain
        case tooFar
        case offRoute
        case blocked
        case jump
        case confirming
    }

    public var config: Config
    /// Whether the straight line a → b is clear (no shelves / walls); nil = not checked
    public var lineClear: ((Point2, Point2) -> Bool)?
    private var streak = 0
    private var streakStartMs: Int64 = 0
    private var last: Point2?

    public init(config: Config = .init(), lineClear: ((Point2, Point2) -> Bool)? = nil) {
        self.config = config
        self.lineClear = lineClear
    }

    public mutating func reset() {
        streak = 0
        streakStartMs = 0
        last = nil
    }

    /// Feeds one fix + current guidance and returns the decision. Only `.arrived` counts as arrived.
    public mutating func evaluate(fix: LocalizationFix, hint: NavHint) -> Reason {
        let r = check(fix: fix, hint: hint)
        last = fix.position
        guard r == nil else { streak = 0; return r! }
        if streak == 0 { streakStartMs = fix.timestampMs }
        streak += 1
        if streak >= config.requiredConsecutive && fix.timestampMs - streakStartMs >= config.minDwellMs { return .arrived }
        return .confirming
    }

    private func check(fix: LocalizationFix, hint: NavHint) -> Reason? {
        guard let goal = hint.route.nodes.last(where: { $0.isTarget })?.point else { return .noTarget }
        guard fix.quality == .reliable else { return .quality(fix.quality) }
        guard fix.uncertaintyCm.isFinite, fix.uncertaintyCm <= config.maxUncertaintyCm else { return .uncertain }
        if let l = last, l.distance(to: fix.position) > config.maxJumpCm { return .jump }
        let p = fix.position
        guard p.distance(to: goal) <= config.arriveCm, hint.remainingDistance <= config.maxRemainingCm else { return .tooFar }
        guard hint.distanceToRoute <= config.maxLateralCm else { return .offRoute }
        if let lc = lineClear, !lc(p, goal) { return .blocked }
        return nil
    }
}
