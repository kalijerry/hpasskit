import Foundation

/// Inertial engine configuration shared by the App's live positioning screen (MagneticEngine.makeFusion) and offline evaluation (SessionEvaluator `.pdrIMU`, hpass-replay):
/// both sides change the same code, so what evaluation measures is the App's step dead reckoning.
public extension FusionConfig {
    /// - Parameters:
    ///   - hasCorridors: when the venue has aisles, the inertial position is confined to them (same as the Bluetooth positioning screen). **Do not enable when inertial output is only fed to the particle filter as increments**:
    ///     at cold start / with unknown initial heading the inertial absolute position and heading are arbitrary, and projecting onto aisles would clip or freeze the increments (the particle filter has its own walls)
    ///   - compass: continuously correct heading with the magnetic compass. Off by default in the App (screen toggle `useCompassHeading`); on only at cold start when the map has an orientation;
    ///     indoor magnetic interference is strong, so evaluation also runs with it off
    ///   - stepLengthScale: overall step length scale (the App uses the value corrected by pedometer distance; evaluation uses 1)
    ///   - declinationDeg: bearing of map +y relative to magnetic north (only matters with the compass on)
    ///   - carryMotion: carry-independent motion model (carry mode classification, per-mode K / heading noise, swing / pocket stride averaging, adaptive step detection,
    ///     see docs/carry-motion.md). The particle filter must also enable `MagneticConfig.carryModeAdaptive` and wire `onCarryEvent` to
    ///     `MagneticLocalizer.apply`
    ///   - mapAreaM2: small maps turn on #109 turn awareness for compass-free PDR; nil keeps the old profile. Mixed estimation is off by default.
    static func live(hasCorridors: Bool, compass: Bool, stepLengthScale: Double = 1,
                     declinationDeg: Double? = nil, carryMotion: Bool = false,
                     mapAreaM2: Double? = nil) -> FusionConfig {
        var cfg = FusionConfig()
        cfg.useCorridorConstraint = hasCorridors
        cfg.useMagneticHeading = compass
        cfg.turnAwarePDR = !compass && MagneticConfig.magOnlyColdStartAllowed(mapAreaM2: mapAreaM2)
        cfg.stepLengthScale = stepLengthScale
        if let d = declinationDeg { cfg.magneticDeclinationDeg = d }
        cfg.motion.enabled = carryMotion
        cfg.gaitDirectionPDR = true
        return cfg
    }
}

public extension FusionEngine {
    /// Builds an inertial engine with the App live positioning screen's configuration and sets the start (cm) and heading (radians, 0 = map +y; nil = let the compass initialize it).
    /// When the output is only used as increments (fed to the particle filter), pass empty `corridors` (see hasCorridors in `FusionConfig.live`).
    static func live(corridors: [CrossSegment], start: Point2, headingRad: Double?, compass: Bool,
                     stepLengthScale: Double = 1, declinationDeg: Double? = nil, carryMotion: Bool = false,
                     mapAreaM2: Double? = nil) -> FusionEngine {
        let cfg = FusionConfig.live(hasCorridors: !corridors.isEmpty, compass: compass,
                                    stepLengthScale: stepLengthScale, declinationDeg: declinationDeg,
                                    carryMotion: carryMotion, mapAreaM2: mapAreaM2)
        let f = FusionEngine(corridors: corridors, config: cfg)
        f.setInitialPosition(start, headingRad: headingRad)
        return f
    }
}
