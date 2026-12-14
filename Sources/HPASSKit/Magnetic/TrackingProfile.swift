import Foundation

/// Motion (odometry) source: decides how widely particles spread while tracking and how much weight magnetics get.
public enum OdometrySource: String, CaseIterable {
    /// Visual odometry (ARKit etc.): displacement and heading are both very accurate, drifting less than 1% along the way
    case vio
    /// Step counting (PDR): much larger step length and heading errors
    case pdr
}

/// Configuration profile for "known start" tracking. The live positioning screen (MagneticEngine.makeLocalizer, with a start) and evaluation's known-start branch
/// (SessionEvaluator.evaluate, oracleStart) use the same one, so benchmarks measure product behaviour.
///
/// Tracking and cold start are different things: cold start searches the whole map, while in tracking the position is already known and magnetics should only make small corrections. So the tracking profile:
/// - injects no random particles across the map after locating (`randomInjectionConverged = 0`), so similar-looking distant places have no chance to "take over".
///   Cost: with magnetics alone, a wrong start / lock in a similar-looking place cannot be corrected by magnetics itself and needs outside help (Bluetooth declareLost,
///   region observations, the user re-pointing the start). Measured on the public dataset port: keeping one-in-a-thousand global injection, PDR P90 5.9 → 9.5 m,
///   visual odometry 4.8 → 5.7 m; while a synthetic corridor with a 15 m start error recovered only 2/8 times over 300 m; not worth it;
/// - does not jump straight to a distant cluster when the current one is almost gone (`keepClusterRequiresNear`); far jumps always need 15 consecutive confirmations, with no loss detection meanwhile;
/// - an estimate on a cell without surveyed field does not count as "lost" (`zeroConfidenceOffMap = false`): pure dead reckoning is expected there;
/// - when lost by itself (persistently low confidence), first recovers near the last reliable position (`localRecovery`): the radius grows with distance walked since losing it,
///   new particles go only inside the circle, particles without data are not penalized; after `localRecoveryGlobalAfterCm` without recovery it goes back to a global search.
///   When judged wrong from outside (region observation declareLost) it searches globally right away, not around the rejected position;
/// - when the motion source changes midway (visual odometry not aligned / lost, steps take over), the caller switches parameters with `MagneticLocalizer.setOdometry`;
/// - small-map PDR tracking uses C1's correlated Bz, Bh residual likelihood; while tracking stably the position score is down-weighted by `convergedMagWeight`.
///   With the original likelihood, magnetics get only part of the weight after locating (`convergedMagWeight`), discounted again by the share of particle weight on cells with data
///   (`coverageGatedMagWeight`): an unsurveyed stretch relies entirely on dead reckoning;
/// - the magnetic likelihood is calibrated from measured residuals (`TrackingProfile.observationSigmaFloorUT` / `magneticCorrelationCm`),
///   and the overall offset is not estimated from a single reading but from the median after a stretch accumulates (`offsetWarmupUpdates`);
///   when the map carries a tracking likelihood calibration (`MagneticFieldMap.trackingTemperature`), PDR tracking switches to the per-particle offset likelihood
///   (`particleOffsetFromMap`), with its strength calibrated for this map;
/// - Bluetooth is only a soft constraint (`bleSoftTracking`, when the base map learned this venue's tag ranges; base maps from manual tag tables keep hard constraints):
///   capped soft range constraints that do not block convergence; persistent disagreement first triggers local recovery, then escalates to a global search if Bluetooth still disagrees after recovery.
///
/// Values were chosen on the Python port of public datasets (see the PR description), not tuned to single test tracks.
public enum TrackingProfile {
    /// 1σ (cm) of the particle spread with a known start.
    public static let startSpreadCm: Double = 50
    /// After losing itself, if not recovered nearby within this distance (cm), go back to a global search
    public static let localRecoveryGlobalAfterCm: Double = 6000

    // Magnetic likelihood calibration. Values come from measured residuals on public datasets (hpass-eval --residuals + tools/bench/mag_residuals.py: session readings every 50 cm
    // compared with the "globally offset-solved fused map" at the true position, minus each session's overall offset), not tuned on positioning results.
    // Held-out data was used: two-fold cross-validation over mapping sessions (half mapping, half testing, 44 + 48 sessions), not the Lab-scored test sessions:
    // - Student-t (ν = 4) fits give residual scales of 3.7–4.5 µT, while the median std dev of map cells themselves is only 1 µT;
    //   the old 1.5 µT floor put 21–30% of readings outside 3σ (a t distribution should give 5.5%), and 5–8% at 4 µT;
    // - the integrated correlation length of residuals along the path is about 11–15 updates (5.5–7.5 m): map and offset errors come in patches, so updates every 50 cm are far from independent;
    // - estimating the overall offset from the first reading gives median error 3–4 µT, P90 8–14 µT; the median over 20 updates (10 m) brings the median down to 1.5–1.9 µT.
    // (On Lab test sessions the t scale was 5 µT and correlation length 6–8.5 m, with the same conclusion; Lab results are insensitive to floors of 4 / 5 µT and correlation lengths of 3–10 m.)
    /// Observation noise floor (µT), combined with the map cell std dev
    public static let observationSigmaFloorUT: Double = 4
    /// Correlation length of magnetic residuals (cm): one independent magnetic observation per this distance walked
    public static let magneticCorrelationCm: Double = 600
    /// After locating, estimate the overall offset (median) once this many updates of residuals accumulate, then follow slowly with the median of the last `offsetMedianWindow`
    public static let offsetWarmupUpdates = 20
    public static let offsetMedianWindow = 60
    /// "Lost" confidence threshold while tracking (global default 0.2). Confidence = cluster mass × (1 − uncertainty / confidenceScaleCm);
    /// with magnetics softened by the correlation length, the particle cloud is honestly wider, and 0.2 frequently declares loss on stretches where the position is actually fine (Lab: with median error 0.8 m, 16% of the time
    /// without a position, which freezes the position in the App). At 0.1 public benchmark coverage is 94–100% with wrong fixes ≤ 1% (PDR).
    public static let lostConfidence: Double = 0.1
    /// "Lost" threshold after an external position prior (Bluetooth / region observation) was used: still 0.2. With Bluetooth, declaring loss → local recovery / Bluetooth pull-back is quick,
    /// while relaxing to 0.1 keeps wrong locks on screen much longer (Lab public/pdr/track-mag-radio: at 0.1 wrong fixes 8.9%, P90 4.1 m;
    /// at 0.2 4.4%, 3.0 m, coverage 99% → 92%; 0.12 / 0.14 / 0.16 in between, monotonic).
    public static let lostConfidenceWithExternalPrior: Double = 0.2

    /// Per-carry-mode motion / observation parameters (heading offset prior, random walk, step scale σ, K, intra-step heading noise, feature weights, noise floor).
    /// Currently `CarryMotionTable.placeholder`: **every value is to be calibrated on our own two-iPhone data**; numbers derived from RIDI / NILoc are void.
    /// Only active when `MagneticConfig.carryModeAdaptive` is on (`MagneticLocalizer.setCarryMode` / `apply`).
    public static func motion(for mode: CarryMode) -> CarryMotionParameters { CarryMotionTable.placeholder[mode] }
}

public extension MagneticConfig {
    /// Changes magnetic observation and motion random-walk parameters by carry mode (from `carryTable`). Only when `carryModeAdaptive` is on, the mode is a carry pose,
    /// and the motion source is not visual odometry (visual odometry displacement and heading do not depend on how the phone is carried); returns whether anything changed.
    /// `initialHeadingBiasSigmaDeg` is left alone: heading offset respreading is event-driven via `MagneticLocalizer.carryModeChanged`.
    @discardableResult
    mutating func applyCarryMode(_ mode: CarryMode) -> Bool {
        guard carryModeAdaptive, mode.isCarryPosture, trackingOdometry != .vio else { return false }
        let p = carryTable[mode]
        headingBiasWalkDegPerM = p.headingBiasWalkDegPerM
        initialScaleSigma = p.initialScaleSigma
        featureWeights = p.featureWeights
        observationSigmaFloorUT = p.observationSigmaFloorUT
        return true
    }
}

public extension MagneticConfig {
    /// Known-start tracking profile.
    /// - Parameters:
    ///   - odometry: motion source.
    ///   - headingKnown: whether the initial heading is known (pointed on screen by the user / facing the next point). When unknown, callers must pass headingUnknown to reset.
    ///   - mapAreaM2: area of the map bounding box; passed by live positioning and replay, small venues keep the compass-free cold-start heading. nil keeps the original profile.
    static func tracking(odometry: OdometrySource, headingKnown: Bool = true, mapAreaM2: Double? = nil) -> MagneticConfig {
        var c = MagneticConfig()
        c.trackingHeadingKnown = headingKnown
        let smallMap = magOnlyColdStartAllowed(mapAreaM2: mapAreaM2)
        c.compassFreeHeading = smallMap
        if smallMap {
            c.correlatedLikelihoodPolicy = .pdrTracking
            c.temperCorrelatedTracking = true
        }
        c.wallTangentMotion = odometry == .pdr && c.compassFreeHeading
        c.wallCornerRecovery = c.wallTangentMotion
        c.roomFollowReanchor = c.wallTangentMotion
        c.roomFollowNearReach = c.wallTangentMotion
        c.wallDoorSeek = c.wallTangentMotion
        c.furnitureDetour = c.wallTangentMotion
        c.wallCornerPassMotion = c.wallTangentMotion
        c.wallFlankProposals = c.wallTangentMotion
        c.wallSupportedLaneMotion = c.wallTangentMotion
        // There is already a position anchor: being near a wall may be a legitimate step before a turn, so particles are not re-ranked by clearance.
        // Hard collisions and recovery after being blocked work as before; the clearance prior after an unknown-start first lock is enabled separately by liveColdStart.
        c.wallClearancePrior = false
        // Mixed offset: search by undulation before locating; after locating, estimate the overall offset and compare absolute values (the overall level differs by 10–16 µT between readings)
        c.hybridOffset = true
        // Mostly the vertical component Bz: when a person turns around, errors in the phone bias estimate flip the errors of Bh and |B|, while Bz is unaffected
        c.featureWeights = (0.5, 1.0, 0.25)
        // Far jumps need 15 consecutive confirmations (about 7.5 m); after convergence particle noise is small, so they do not slide along "similar-looking" aisles
        c.jumpConfirmUpdates = 15
        c.convergedPositionNoiseFraction = 0.03
        c.trackingOdometry = odometry
        c.setOdometryParameters(odometry)
        // Tracking strategy
        c.randomInjectionConverged = 0
        c.keepClusterRequiresNear = true
        c.zeroConfidenceOffMap = false
        c.inertialCoast = true
        c.localRecovery = true
        c.localRecoveryGlobalAfterCm = TrackingProfile.localRecoveryGlobalAfterCm
        c.coverageGatedMagWeight = true
        // Likelihood calibration (tracking profile only; cold start and global defaults unchanged)
        c.observationSigmaFloorUT = TrackingProfile.observationSigmaFloorUT
        c.magneticCorrelationCm = TrackingProfile.magneticCorrelationCm
        c.offsetWarmupUpdates = TrackingProfile.offsetWarmupUpdates
        c.offsetMedianWindow = TrackingProfile.offsetMedianWindow
        // When the map carries a tracking likelihood calibration (measured by cross-validation at build time, see TrackingCalibration), PDR tracking uses the "per-particle offset" likelihood
        // with the map's temperature; without calibration / when the map has no metre-level information, the set above is used as before
        c.particleOffsetFromMap = true
        c.lostConfidence = TrackingProfile.lostConfidence
        c.lostConfidenceWithExternalPrior = TrackingProfile.lostConfidenceWithExternalPrior
        c.bleSoftTracking = true
        // Reported uncertainty uses the error model (ReportedUncertainty), not the in-cluster spread (overconfident)
        c.honestUncertainty = true
        return c
    }

    /// Tracking strategy of the tracking profile (same values as the "tracking strategy" items in `tracking(odometry:)`), enabled after a cold-start lock
    /// (`trackingAfterColdConvergence`). Changes strategy only, not likelihood calibration or motion parameters.
    mutating func applyTrackingStrategy() {
        jumpConfirmUpdates = max(jumpConfirmUpdates, 15)
        randomInjectionConverged = 0
        keepClusterRequiresNear = true
        zeroConfidenceOffMap = false
        localRecovery = true
        localRecoveryGlobalAfterCm = TrackingProfile.localRecoveryGlobalAfterCm
        lostConfidence = TrackingProfile.lostConfidence
        lostConfidenceWithExternalPrior = TrackingProfile.lostConfidenceWithExternalPrior
    }

    /// Switches the tracking profile's motion source (only the items tied to it). Does nothing when not the tracking profile.
    mutating func applyTrackingOdometry(_ odometry: OdometrySource) {
        guard trackingOdometry != nil else { return }
        trackingOdometry = odometry
        setOdometryParameters(odometry)
    }

    private mutating func setOdometryParameters(_ odometry: OdometrySource) {
        let d = MagneticConfig()
        switch odometry {
        case .vio:
            // Visual odometry displacement and heading are much more accurate than steps; particles need not spread as far
            initialHeadingBiasSigmaDeg = 5
            headingBiasWalkDegPerM = 1
            positionNoiseFraction = 0.04
            initialScaleSigma = 0.03
            scaleWalkPerM = 0.003
            // Dead reckoning itself is already accurate (public dataset: median 0.3 m); magnetics only make very small corrections
            convergedMagWeight = pinnedConvergedMagWeight ?? 0.1
            reportScaleSigma = ReportedUncertainty.vioScaleSigma
        case .pdr:
            // The initial heading comes from "facing the next point" / pointing on screen, coarser than visual odometry: 8–10°
            initialHeadingBiasSigmaDeg = trackingHeadingKnown ? 10 : 30
            headingBiasWalkDegPerM = d.headingBiasWalkDegPerM
            positionNoiseFraction = d.positionNoiseFraction
            // The step scale prior stays 1 + N(0, 0.06). Measured (hpass-eval --odo-out pure dead reckoning against truth, tuning dev set), per-session step scale
            // ranges across devices from 0.83 (ILC Android) to 1.1–1.4 (iPhone), but widening the prior (log-normal σ 0.1–0.2, or 10–35% wide tails)
            // is a trade with wins and losses: ILC real PDR wrong fixes 30% → 15%, own mall leave-one-out median error 2.8 m → 3.3–5.6 m (10–20 seeds; wider is worse,
            // more particles do not help), public PDR (public/pdr) coverage drops 5–9 points. No setting tried loses on neither side, so it stays.
            // Also tried and worse: extra heading spread of 0.2 × turn angle on turns, 4 m cluster radius, waiting for heading to converge before reporting when the heading is unknown.
            initialScaleSigma = d.initialScaleSigma
            scaleWalkPerM = d.scaleWalkPerM
            convergedMagWeight = pinnedConvergedMagWeight ?? 0.2
            reportScaleSigma = ReportedUncertainty.pdrScaleSigma
        }
    }
}

public extension MagneticConfig {
    /// Profile for "unknown start" cold start on the live positioning screen (MagneticEngine.makeLocalizer, start == nil). Evaluation's cold start
    /// (ShadowLocalizer) is based on the visual odometry variant, so Lab cold-start scenarios measure the App's configuration.
    ///
    /// Product decision: a magnetics-only cold start does not report a position (`magOnlyColdStartReports = false`). Magnetics-only cold starts on public mall floors were wrong
    /// 91–100% of the time (Lab public/pdr/cold-mag-search); better report nothing and wait for an external position prior (Bluetooth coarse position / tag ranges / close to a tag /
    /// shelf signs, all of which set `MagneticLocalizer.externalPriorApplied`) or for the user to point the start on the map.
    ///
    /// Exception: small venues (map bounding box area ≤ `magOnlyColdStartMaxAreaM2`, offices / rooms) report magnetics-only positions too.
    /// Offices have neither Bluetooth tags nor shelf signs and would never locate under the rule above; mall wrong fixes come from a dozen metres of field sequence matching many places
    /// across thousands of square metres, while a room of a few hundred square metres has far fewer look-alikes. First locks and ordinary far jumps still need consecutive fresh magnetic evidence.
    /// Small venues report magnetics-only positions, so the search is strengthened too (see `SmallMapColdStart`): more particles, and a background challenger keeps searching after locating (`coldChallenger`).
    /// - Parameters:
    ///   - visualOdometry: visual odometry drives the particles (ARKit available and on).
    ///   - mapAreaM2: map bounding box area (m²); nil = unknown, treated as a large venue (no report).
    static func liveColdStart(visualOdometry: Bool, mapAreaM2: Double? = nil) -> MagneticConfig {
        var c = MagneticConfig()
        // At cold start heading comes only from the compass, possibly far off
        c.initialHeadingBiasSigmaDeg = 30
        if visualOdometry {
            // With visual odometry:
            // - mostly the vertical component Bz: when a person turns around, errors in the phone bias estimate flip the errors of horizontal Bh and total |B|, while Bz is unaffected;
            // - jumping to another distant cluster needs 15 consecutive confirmations (about 7.5 m): visual odometry drifts less than 1% and magnetics should only make small corrections;
            // - after convergence particle noise is reduced so they do not slide along "similar-looking" aisles.
            c.featureWeights = (0.5, 1.0, 0.25)
            c.jumpConfirmUpdates = 15
            c.convergedPositionNoiseFraction = 0.03
        }
        // The overall level differs by 10–16 µT between readings (different magnetometer bias estimates): search by undulation before locating, then estimate the offset and compare absolute values
        c.hybridOffset = true
        // Reported uncertainty uses the error model (ReportedUncertainty), not the in-cluster spread (overconfident)
        c.honestUncertainty = true
        c.reportScaleSigma = visualOdometry ? ReportedUncertainty.vioScaleSigma : ReportedUncertainty.pdrScaleSigma
        let smallMap = magOnlyColdStartAllowed(mapAreaM2: mapAreaM2)
        c.magOnlyColdStartReports = smallMap
        // Switch to the tracking profile after locating (customers always cold-start: without this, walking somewhere unsurveyed zeroes confidence → loss → global jump,
        // and tracking strategies like far-jump confirmation and nearby recovery never apply). 2026-11-30 office test: after walking into the unsurveyed kitchen it jumped 9.9 m back to the corridor
        // Only on small venues: on large venues magnetics-only cold start does not report anyway, a lock is most likely wrong, and the tracking strategy (no global injection, confirmation for far clusters)
        // would only hold the wrong lock longer (Lab public/pdr/cold-mag-search median 69.4 → 81.8 m)
        c.trackingAfterColdConvergence = smallMap
        c.inertialCoast = smallMap
        c.compassFreeHeading = smallMap
        c.wallTangentMotion = smallMap && !visualOdometry
        c.wallCornerRecovery = c.wallTangentMotion
        c.roomFollowReanchor = c.wallTangentMotion
        c.roomFollowNearReach = c.wallTangentMotion
        c.wallDoorSeek = c.wallTangentMotion
        c.furnitureDetour = c.wallTangentMotion
        c.wallCornerPassMotion = c.wallTangentMotion
        c.wallFlankProposals = c.wallTangentMotion
        c.wallSupportedLaneMotion = c.wallTangentMotion
        c.wallClearancePrior = c.wallTangentMotion
        if smallMap {
            // PDR cold start uses the same C1 likelihood from global search through first lock, so evidence of the main filter and the background challenger is directly comparable.
            c.correlatedLikelihood = visualOdometry ? nil : .exploratory
            c.sustainedClusterEvidence = true
            // First lock needs "only this place matches" and readings that match without a large overall offset (2026-12-07 office test locked the wrong start;
            // office leave-one-out: wrong locks at 10/15/20 m 1/2/3 → 0/0/0, first-fix median 8.2 → 9.3 m)
            c.coldLockAlternativeRatio = visualOdometry ? 0 : SmallMapColdStart.lockAlternativeRatio
            c.coldLockMaxBiasUT = visualOdometry ? 0 : SmallMapColdStart.lockMaxBiasUT
            c.coldStartParticleCount = SmallMapColdStart.particleCount
            c.coldChallenger = true
            c.corroborateC1Challenger = !visualOdometry
            c.wallStallRecovery = !visualOdometry
            c.coldChallengerParticleCount = SmallMapColdStart.challengerParticleCount
        }
        return c
    }

    /// Maximum map area (m², bounding box) for which a magnetics-only cold start still reports. Offices / rooms are a few hundred square metres, mall floors several thousand.
    static let magOnlyColdStartMaxAreaM2: Double = 1000

    /// Whether a magnetics-only cold start reports a position on this map (see `liveColdStart`).
    static func magOnlyColdStartAllowed(mapAreaM2: Double?) -> Bool {
        guard let a = mapAreaM2, a > 0 else { return false }
        return a <= magOnlyColdStartMaxAreaM2
    }
}

/// Search settings for magnetics-only cold start on small venues (`MagneticConfig.magOnlyColdStartAllowed`: offices / rooms).
///
/// A cold start knows neither position, heading nor this walk's step scale, so particles must cover four dimensions: position × heading × step scale.
/// Measured PDR distance ratios are far from 1 and vary per walk (public ILC real handheld IMU: step distance / truth 1.05–1.29;
/// own office iPhone mapping sessions 0.36–0.92); 6000 particles spread at 1 ± 6% across a few hundred square metres often have none near the right hypothesis,
/// and lock onto a look-alike; particle weights are relative, so once the whole cloud locks wrong it cannot detect the loss itself.
/// - Particle count: synthetic office (public/sim-office-phone, step length short at 0.82) cold-start wrong fixes with 6000 → 12000 → 24000 → 48000 particles
///   65% → 52% → 42% → 37% (knee at 24000; doubling to 48000 gains only 5 points). Used only while searching; after locating it shrinks back to `particleCount`;
/// - Challenger (`MagneticConfig.coldChallenger`): after locating, a background search restarts from scratch with the regular cold-start particle count; when another hypothesis
///   beats the main filter on the same stretch of new observations (log Bayes factor ≥ ln 100) it switches over: synthetic office wrong fixes 42% → 30% (ln 20 / ln 100 / ln 1000:
///   26% / 30% / 28%, same with comparison windows of 10 m / 20 m).
/// Not used on large venues: magnetics alone do not report there (even 24000 particles still give 90% wrong fixes in malls); Bluetooth / Wi-Fi priors narrow the range instead.
public enum SmallMapColdStart {
    /// Particle count for cold start (while searching)
    public static let particleCount = 24000
    /// Particle count for the challenger search (the regular cold-start count: the challenger always runs in the background, so it gets regular cold-start compute)
    public static let challengerParticleCount = MagneticConfig().coldStartParticleCount
    /// First-lock uniqueness: in-cluster weight ÷ all weight beyond 3 m (`MagneticConfig.coldLockAlternativeRatio`).
    /// Office leave-one-out swept 20 / 30 / 50 / 100: wrong locks vanish from 20 on; higher values only locate later.
    public static let lockAlternativeRatio: Double = 20
    /// First-lock residual: maximum overall offset estimated within the cluster (µT, `MagneticConfig.coldLockMaxBiasUT`). Offset prior σ 12 µT;
    /// 8 / 12 µT cut fixes within 10 m by about a third, 16 µT not noticeably.
    public static let lockMaxBiasUT: Double = 16
}

/// Wi-Fi cold start (only Android can scan Wi-Fi; evaluation `--wifi`, scenario public/pdr/cold-wifi):
/// the first Wi-Fi fingerprint fix is the start, particles spread as N(fix, `seedSpreadCm`) with headings uniform over the circle; every later scan gives a heavy-tailed (Student-t)
/// position observation; a position is reported only when particle position spread is below `reportSpreadCm` and heading spread below `reportHeadingSpreadDeg`
/// (better report nothing than something uncertain); once reporting, it stops only when the spread grows above `holdSpreadCm` (no flicker around the threshold).
///
/// Magnetics: the filter is based on the tracking profile (local only, no global search), but the magnetic weight `magneticWeight` is currently 0.
/// Measured on public datasets: using magnetics after locating with weights 0.02–1 (both mixed offset and undulation-only) made median, P90 and wrong fixes worse:
/// single Wi-Fi fix errors are biased in patches along a stretch (a dozen consecutive fixes off in the same direction), and magnetic tracking starting from a position metres off
/// locks onto a look-alike nearby. So for now it is "Wi-Fi + steps", with the magnetic path kept as an interface (a positive weight enables it).
public enum WiFiColdStartProfile {
    /// k of kNN
    public static let neighbours = 5
    /// 1σ (cm) of the start spread: single Wi-Fi fix median error about 4.5 m, P90 about 9 m
    public static let seedSpreadCm: Double = 800
    /// Position observation σ (cm) per scan and Student-t degrees of freedom
    public static let priorSigmaCm: Double = 500
    public static let priorNu: Double = 3
    /// Start reporting once particle position spread (cm) and heading spread (degrees) are below these
    public static let reportSpreadCm: Double = 300
    public static let reportHeadingSpreadDeg: Double = 20
    /// While reporting, stop only when position spread grows above this (cm)
    public static let holdSpreadCm: Double = 350
    /// Magnetic weight after locating (MagneticConfig.convergedMagWeight). 0 = magnetics unused, for the reason above
    public static let magneticWeight: Double = 0
    /// When `reseedAfterFixes` consecutive Wi-Fi fixes are further than this (cm, 3σ) from the particle weighted mean, respread particles around their mean
    /// (when the first fix is an outlier, the tracking profile neither declares loss nor injects, and cannot pull back)
    public static let reseedDistanceCm: Double = 1500
    public static let reseedAfterFixes = 3
}

public extension MagneticConfig {
    /// Wi-Fi cold-start profile: based on the tracking profile (heading unknown), with Wi-Fi giving global positions throughout, so
    /// - it never declares loss itself (no local recovery / global search): reporting depends only on particle spread, and Wi-Fi pulls stray particles back;
    /// - particles injected by resampling also get headings uniform over the circle (the angle between the pose frame and the map is completely unknown);
    /// - magnetic weight: see `WiFiColdStartProfile.magneticWeight`.
    static func wifiColdStart(odometry: OdometrySource) -> MagneticConfig {
        var c = MagneticConfig.tracking(odometry: odometry, headingKnown: false)
        // This evaluation profile keeps using external coordinate observations and does not switch by magnetic coverage.
        c.inertialCoast = false
        c.lostUpdates = Int.max
        c.localRecovery = false
        c.uniformHeadingForInjection = true
        c.convergedMagWeight = WiFiColdStartProfile.magneticWeight
        c.pinnedConvergedMagWeight = WiFiColdStartProfile.magneticWeight
        return c
    }
}
