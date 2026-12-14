import Foundation

/// How the phone is carried (carry mode). Drives per-mode step length K, heading noise, magnetic feature weights and particle heading re-spread.
///
/// Relation to `HoldPosture` (the hold posture shown in the UI): `HoldClassifier` is now only a mapping shell over `CarryModeClassifier`.
public enum CarryMode: String, CaseIterable, Codable {
    /// Window not yet full / no data.
    case unknown
    /// Standing still (phone-to-body attitude unchanged; the previous carry mode stays valid, see `CarryModeClassifier.activeMode`).
    case still
    /// Looking at the screen while walking (flat or tilted): forward axis +y is the walking direction, angle δ ≈ 0.
    case texting
    /// Held upright, screen facing the user (AR / survey pose): forward axis −z is the walking direction, δ ≈ 0.
    case upright
    /// Phone at the ear: forward axis −z points sideways, δ ≈ ±90° (which ear is unknown), plus ±30–60° jitter from head turns.
    case calling
    /// Held in a hand with the arm swinging: angle unknown and oscillating with the swing.
    case swinging
    /// Trouser pocket: angle unknown (screen towards / away from the leg, pocket opening), periodic pitch from the thigh swing.
    case pocket
    /// In a bag: angle unknown, attitude drifts slowly as the bag sways.
    case bag

    public var title: String {
        switch self {
        case .unknown: return L("carry.unknown", "Unknown")
        case .still: return L("carry.still", "Still")
        case .texting: return L("carry.texting", "Texting")
        case .upright: return L("carry.upright", "Upright")
        case .calling: return L("carry.calling", "Calling")
        case .swinging: return L("carry.swinging", "Swinging")
        case .pocket: return L("carry.pocket", "Pocket")
        case .bag: return L("carry.bag", "Bag")
        }
    }

    /// Is a carry posture (still / unknown are not: they do not change the phone-to-body attitude).
    public var isCarryPosture: Bool { self != .unknown && self != .still }

    /// The phone-to-walking angle δ is geometrically known (the forward axis is the walking direction): texting, upright.
    public var hasGeometricHeading: Bool { self == .texting || self == .upright }
}

/// Motion / observation parameters of one carry mode. **All values are placeholders, to be calibrated on our own two-iPhone data**
/// (numbers derived from RIDI / NILoc were dropped for licence reasons; no value here comes from them).
public struct CarryMotionParameters {
    /// 1σ of the particle heading offset when entering this mode (degrees). nil = uniform on the circle (angle completely unknown).
    public var headingSpreadDeg: Double?
    /// Centres of the heading-offset prior (degrees; several = multimodal, e.g. calling ±90°). Unused when `headingSpreadDeg` is nil.
    public var headingCentersDeg: [Double]
    /// Random walk of the particle heading offset per metre walked (degrees).
    public var headingBiasWalkDegPerM: Double
    /// 1σ re-spread of the particle step-length scale when entering this mode.
    public var initialScaleSigma: Double
    /// Weinberg step-length coefficient K.
    public var stepLengthK: Double
    /// Per-step heading error 1σ (degrees, EKF step noise).
    public var stepHeadingSigmaDeg: Double
    /// Magnetic feature weights (|B|, Bz, Bh).
    public var featureWeights: (Double, Double, Double)
    /// Floor of the magnetic observation noise (µT).
    public var observationSigmaFloorUT: Double
    /// Smooth the heading with a circular moving average over one stride before stepping (periodic jitter of swinging / pocket).
    public var strideAverageHeading: Bool
    /// Do not declare the track lost for this distance (cm) after re-spreading on switching to this mode (confidence always drops first after a full-circle heading spread).
    public var lostSuppressCm: Double

    public init(headingSpreadDeg: Double?, headingCentersDeg: [Double] = [0], headingBiasWalkDegPerM: Double,
                initialScaleSigma: Double, stepLengthK: Double, stepHeadingSigmaDeg: Double,
                featureWeights: (Double, Double, Double), observationSigmaFloorUT: Double,
                strideAverageHeading: Bool, lostSuppressCm: Double) {
        self.headingSpreadDeg = headingSpreadDeg
        self.headingCentersDeg = headingCentersDeg.isEmpty ? [0] : headingCentersDeg
        self.headingBiasWalkDegPerM = headingBiasWalkDegPerM
        self.initialScaleSigma = initialScaleSigma
        self.stepLengthK = stepLengthK
        self.stepHeadingSigmaDeg = stepHeadingSigmaDeg
        self.featureWeights = featureWeights
        self.observationSigmaFloorUT = observationSigmaFloorUT
        self.strideAverageHeading = strideAverageHeading
        self.lostSuppressCm = lostSuppressCm
    }
}

/// Per-mode parameter table. Each config holds its own copy; replace the whole table or edit single entries.
public struct CarryMotionTable {
    private var rows: [CarryMode: CarryMotionParameters]

    public init(rows: [CarryMode: CarryMotionParameters]) { self.rows = rows }

    /// still / unknown have no row of their own: they use `fallback` (the values of the original behaviour).
    public subscript(mode: CarryMode) -> CarryMotionParameters {
        get { rows[mode] ?? CarryMotionTable.fallback }
        set { rows[mode] = newValue }
    }

    public var modes: [CarryMode] { CarryMode.allCases.filter { rows[$0] != nil } }

    /// The row matching the original behaviour (step-tracking tier: heading 1σ 10°, random walk 2°/√m, K 0.45, per-step heading noise 3°, weights (0.5,1,0.25), 4 µT).
    public static let fallback = CarryMotionParameters(
        headingSpreadDeg: 10, headingBiasWalkDegPerM: 2, initialScaleSigma: 0.06, stepLengthK: 0.45,
        stepHeadingSigmaDeg: 3, featureWeights: (0.5, 1.0, 0.25), observationSigmaFloorUT: 4,
        strideAverageHeading: false, lostSuppressCm: 0)

    /// Placeholder table. Every value is **to be calibrated on our own two-iPhone data** (office protocol):
    /// - K stays at the existing 0.45 for all modes: the literature range is 0.4–0.5; per-mode differences can only come from our own data;
    /// - texting / upright have a geometrically known δ, so heading is spread only 15° (users point the phone slightly off), step scale σ 0.10;
    /// - calling: with the phone near vertical (long axis < 30° from vertical) the forward axis is −z, pointing sideways, δ ≈ ±90° (ear unknown); tilted back more than 30°
    ///   the forward axis switches to +y, pointing backwards, δ ≈ 180°. So the prior has three modes ±90° / 180°, 30° each, and the particle filter picks; per-step heading noise 10° (head turns);
    /// - pocket / bag / swinging: δ completely unknown, uniform on the circle;
    /// - feature weights: when swinging, the hand moves back and forth relative to the body and Bz is most sensitive to "up", so trust mostly |B|; in a bag Bz drifts with the bag's attitude, so it is lowered too.
    public static let placeholder = CarryMotionTable(rows: [
        .texting: CarryMotionParameters(
            headingSpreadDeg: 15, headingBiasWalkDegPerM: 2, initialScaleSigma: 0.10, stepLengthK: 0.45,
            stepHeadingSigmaDeg: 3, featureWeights: (0.5, 1.0, 0.25), observationSigmaFloorUT: 4,
            strideAverageHeading: false, lostSuppressCm: 800),
        .upright: CarryMotionParameters(
            headingSpreadDeg: 15, headingBiasWalkDegPerM: 2, initialScaleSigma: 0.10, stepLengthK: 0.45,
            stepHeadingSigmaDeg: 3, featureWeights: (0.5, 1.0, 0.25), observationSigmaFloorUT: 4,
            strideAverageHeading: false, lostSuppressCm: 800),
        .calling: CarryMotionParameters(
            headingSpreadDeg: 30, headingCentersDeg: [90, -90, 180], headingBiasWalkDegPerM: 3, initialScaleSigma: 0.10,
            stepLengthK: 0.45, stepHeadingSigmaDeg: 10, featureWeights: (0.5, 1.0, 0.25), observationSigmaFloorUT: 4,
            strideAverageHeading: false, lostSuppressCm: 1500),
        .pocket: CarryMotionParameters(
            headingSpreadDeg: nil, headingBiasWalkDegPerM: 4, initialScaleSigma: 0.12, stepLengthK: 0.45,
            stepHeadingSigmaDeg: 6, featureWeights: (0.6, 0.8, 0.2), observationSigmaFloorUT: 5,
            strideAverageHeading: true, lostSuppressCm: 1500),
        .bag: CarryMotionParameters(
            headingSpreadDeg: nil, headingBiasWalkDegPerM: 5, initialScaleSigma: 0.15, stepLengthK: 0.45,
            stepHeadingSigmaDeg: 8, featureWeights: (0.8, 0.5, 0.2), observationSigmaFloorUT: 6,
            strideAverageHeading: false, lostSuppressCm: 1500),
        .swinging: CarryMotionParameters(
            headingSpreadDeg: nil, headingBiasWalkDegPerM: 5, initialScaleSigma: 0.15, stepLengthK: 0.45,
            stepHeadingSigmaDeg: 10, featureWeights: (1.0, 0.3, 0.1), observationSigmaFloorUT: 6,
            strideAverageHeading: true, lostSuppressCm: 1500),
    ])
}
