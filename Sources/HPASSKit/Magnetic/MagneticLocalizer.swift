import Foundation

// Magnetic positioning: particle filter.
//
// Motion model: inertial navigation (displacement increments from FusionEngine, cm). Each particle carries a heading offset and a step scale
//          to absorb inertial heading drift and step length error.
// Observation model: compare (|B|, Bz, Bh) from the map at the particle position with measured features, heavy-tailed likelihood (Student-t, ν = 4),
//          updated only after a certain distance has accumulated, so weights do not narrow further and further while standing still.
// Aisle constraint: (optional) particles must walk in aisles and cannot pass through shelves; in single-direction aisles, walking should follow the aisle axis.
// Cold start: without a start, particles are spread uniformly over the walkable area and shrink to fewer particles after convergence.

public struct MagneticConfig {
    enum CorrelatedLikelihoodPolicy {
        case fixed(CorrelatedResidualModel.Parameters?)
        case pdrTracking
    }
    var correlatedLikelihoodPolicy: CorrelatedLikelihoodPolicy = .fixed(nil)

    /// Resolved Bz/Bh likelihood. An explicit assignment (including nil for the legacy
    /// model) overrides the profile and survives odometry changes.
    public var correlatedLikelihood: CorrelatedResidualModel.Parameters? {
        get {
            switch correlatedLikelihoodPolicy {
            case .fixed(let parameters): return parameters
            case .pdrTracking: return trackingOdometry == .pdr ? .exploratory : nil
            }
        }
        set { correlatedLikelihoodPolicy = .fixed(newValue) }
    }

    /// Adjusts magnetic weight by situation (see MagneticLocalizer.magneticWeight): when the field map is sparse, the walk still short, the field flat, or it disagrees with tags,
    /// the magnetic likelihood is discounted and tags / aisles / motion decide, so magnetics do not lead the position astray (on public datasets "magnetics alone was worse than pure dead reckoning")
    public var adaptiveMagWeight = false
    public var magWeightFloor = 0.15
    /// Particle count with a known start or after convergence.
    public var particleCount = 1500
    /// Particle count for cold start (no start); automatically shrinks to `particleCount` after convergence.
    public var coldStartParticleCount = 6000
    /// Experimental independent sequence validation for an unconstrained global search.
    public var coldSequenceValidation = false
    /// Experimental: veto only when a fresh, distinct sequence winner contradicts the filter.
    public var coldSequenceVeto = false
    /// Experimental pose proposals for the particle filter's first blind fix after a global reset.
    public var coldSequenceHandoff = false
    /// Experimental PF-only control using the same explicit global reset as sequence handoff.
    public var coldSequenceGlobalResetControl = false
    /// Use bounded retrieval on maps exceeding the exhaustive handoff budget.
    public var coldSequenceLargeMapRetrieval = false
    /// Convergence criterion: in-cluster uncertainty below this (cm) and confidence above `convergedConfidence`, for 3 consecutive updates.
    public var convergedUncertaintyCm: Double = 200
    public var convergedConfidence: Double = 0.6
    /// Loss criterion: after convergence, confidence below `lostConfidence` or uncertainty above `lostUncertaintyCm`
    /// for `lostUpdates` consecutive updates means lost (`converged` back to false); it recovers only after converging again.
    public var lostConfidence: Double = 0.2
    /// Loss confidence threshold after an external position prior was used (Bluetooth coarse position / tag ranges / region observation, see `MagneticLocalizer.externalPriorApplied`).
    /// nil = same as `lostConfidence`. For the tracking profile: with magnetics alone the threshold is relaxed (otherwise it declares loss often even when the position is fine); with Bluetooth, loss is pulled back quickly,
    /// and a relaxed threshold would only keep wrong locks on screen longer, so it stays 0.2 (see `TrackingProfile.lostConfidenceWithExternalPrior`).
    public var lostConfidenceWithExternalPrior: Double?
    public var lostUncertaintyCm: Double = 600
    public var lostUpdates: Int = 4
    /// When heading is unknown (cold start, or position known without heading), each particle's heading offset is uniform over the full circle,
    /// picked out by aisle directions and field matching; no reliance on the compass or the "map orientation".
    public var uniformHeadingWhenUnknown = true
    /// Random particles injected on resampling: with unknown heading, heading offsets are also uniform over the circle (false = keep N(0, `initialHeadingBiasSigmaDeg`)).
    /// Off by default, keeping the original cold-start behaviour; enabled explicitly by profiles that need it.
    public var uniformHeadingForInjection = false

    /// Observation update every this many cm of accumulated displacement.
    public var updateDistanceCm: Double = 50
    /// Position noise ratio added per cm walked, plus a fixed floor (cm).
    public var positionNoiseFraction: Double = 0.08
    /// Position noise ratio after convergence (nil = same as above). Lower it when the motion model is very accurate (visual odometry) so particles do not "slide" along aisles.
    public var convergedPositionNoiseFraction: Double?
    public var positionNoiseFloorCm: Double = 2
    /// Heading offset 1σ (degrees) per particle at cold start; and random walk per metre walked (degrees).
    public var initialHeadingBiasSigmaDeg: Double = 12
    public var headingBiasWalkDegPerM: Double = 2
    /// Initial 1σ of step scale and random walk per metre walked.
    public var initialScaleSigma: Double = 0.06
    public var scaleWalkPerM: Double = 0.005

    /// Observation noise floor (µT), combined with the map cell std dev.
    public var observationSigmaFloorUT: Double = 1.5
    /// Compare only "undulation", not "absolute values": subtract the mean over the recent stretch from both readings and map before comparing.
    /// Measured: two surveys of the same place have very similar undulation (correlation 0.78) but differ overall by 10–16 µT (the phone magnetometer bias is estimated differently each time),
    /// so absolute comparison does not match. Turning this on cancels the overall offset.
    public var offsetInvariant = false
    /// Mixed mode: search by "undulation" before locating (immune to overall offset); after locating, estimate this walk's overall offset and switch back to absolute comparison (more accurate),
    /// tracking the offset slowly while positioning. Takes precedence over offsetInvariant.
    public var hybridOffset = false
    /// Offset tracking rate after locating (per update)
    public var offsetTrackRate = 0.03
    /// Robust offset estimation (mixed mode): after locating, keep comparing "undulation" until this many updates of residuals (reading − map value at the accepted position) accumulate,
    /// then take the per-component median as the offset; afterwards offset = median residual of the last `offsetMedianWindow` updates (slow, and robust to occasional outliers).
    /// 0 = original behaviour (estimate the offset from one reading right after locating, then track exponentially with `offsetTrackRate`).
    public var offsetWarmupUpdates = 0
    public var offsetMedianWindow = 60
    /// Length of the "recent stretch": exponential average counted in observation updates (about 20 cm each; 40 ≈ 8 m)
    public var offsetWindowUpdates: Double = 40
    /// Share of absolute values still used in undulation mode (0 = ignore absolute values); the std dev of the absolute term is increased by offsetSlackUT
    public var absoluteWeight: Double = 0
    public var offsetSlackUT: Double = 12
    /// Weights of total strength, vertical and horizontal components (Bh correlates with the other two, so lower).
    public var featureWeights: (Double, Double, Double) = (1.0, 1.0, 0.5)
    /// Log likelihood is divided by this temperature to offset overconfidence from correlation between features.
    public var likelihoodTemperature: Double = 1.5
    /// Correlation length of magnetic residuals (cm): "reading − map" residuals of neighbouring observation updates (every `updateDistanceCm`) are highly correlated
    /// (map and offset errors come in patches), so only this much walking counts as one independent observation. The magnetic likelihood is divided again by max(1, correlation length / updateDistanceCm).
    /// Applies only to magnetics, not to other observations such as lateral distance. 0 = original behaviour (every update treated as independent).
    public var magneticCorrelationCm: Double = 0
    /// Per-particle overall offset estimation (Rao-Blackwell): "reading − map at the particle" = offset b + white noise, with b a random walk along the path;
    /// each particle carries an estimate of b (three components) with variance P shared by all (it depends only on the update cadence). The likelihood uses innovation ν = residual − b̂ (t4, variance P + q + R + cell variance),
    /// then updates b̂ with ν (Kalman gain, |ν| clipped to 3σ). When on: no global offset (hybridOffset warm-up / median), no correlation-length discount,
    /// no `convergedMagWeight` multiplier (unless pinned by the profile); strength is set by the temperature alone. false = original behaviour (see `particleOffsetFromMap` for calibrated maps).
    /// Why: measured residuals (after removing the session's overall offset) are highly correlated along the path and drift slowly (correlation 0.94–0.96 at 50 cm); the old "one independent observation per 12 updates"
    /// discount used only one percent of the information even with a very accurate map (small synthetic venue); the offset random walk absorbs the slow drift, comparing only local undulation,
    /// so such a large discount is not needed.
    public var particleOffsetFilter = false
    /// For PDR tracking, when the map carries a tracking likelihood calibration (`MagneticFieldMap.trackingTemperature` ≤ `TrackingCalibration.maxTemperature`),
    /// "per-particle offset estimation" is used automatically with the map's calibrated temperature. Only for the tracking profile, step-counting motion, and magnetic weight not pinned by the profile;
    /// visual odometry (dead reckoning already accurate), cold start and uncalibrated maps stay as before.
    public var particleOffsetFromMap = false
    /// Variance q (µT²) of the offset random walk per update (`updateDistanceCm`), scaled by distance actually walked
    public var particleOffsetWalkVarUT2: Double = 16
    /// White noise variance R (µT²), added to the cell variance
    public var particleOffsetWhiteVarUT2: Double = 9
    /// Temperature the log likelihood is divided by (including correlation between features; no longer multiplied by `likelihoodTemperature` or discounted by correlation length).
    /// Only for `particleOffsetFilter`; `particleOffsetFromMap` uses the map-calibrated temperature
    public var particleOffsetTemperature: Double = 2.4
    /// Log likelihood penalty when the particle position has no map data. Must be much heavier than "in the right place but readings slightly off",
    /// otherwise particles run off to unsurveyed places (measured: at −4 the estimate jumped over a hundred metres away).
    public var missingDataPenalty: Double = -20
    /// Step scale bounds. Step counting may undercount by 30% with the phone held upright, so the range is generous.
    public var scaleRange: ClosedRange<Double> = 0.6...1.7

    /// Aisle constraint: log penalty when the new position is outside the walkable area or crosses a shelf midway.
    public var blockedPenalty: Double = -4
    /// When a whole step hits a wall, slide along it (x only, then y only, along map axes) instead of staying put if that gets through. false = original behaviour.
    /// Not enabled in the product (tracking profile): only measured on public benchmarks (about the same as not sliding), sliding along map axes is wrong for slanted shelves / corridors, and it was never measured on our own data;
    /// evaluation enables it with hpass-eval --wall-slide for comparison.
    public var wallSlide = false
    /// Log penalty for particles that slid along a wall (lighter than staying put: the direction is a little off, but it did not cross a wall).
    public var wallSlidePenalty: Double = -1
    /// Small-venue PDR tracking: slide along the tangent of the actual contact edge (unlike the map-axis wallSlide experiment).
    public var wallTangentMotion = false
    /// Small-venue PDR: when stuck head-on in a wall corner, allow one local re-anchor on the same side with forward clearance.
    public var wallCornerRecovery = false
    /// When the published point is held in room A by a wall while the particle posterior has moved as a whole into neighbouring room B (via a door / wall-less boundary), move the published point to room B's particle centre.
    public var roomFollowReanchor = false
    /// When following into the next room, the landing point uses only particles within the distance walked since the published point got stuck (+1.5 m), not the whole room's mean; without reachable ones, fall back to the whole-room mean, at most 5 m.
    public var roomFollowNearReach = false
    /// When the published point hits a wall head-on (not grazing) twice in a row while turning: look within 2.5 m along both sides of the wall for a doorway / gap leading in the new direction (possibly into the next room),
    /// choose the side by which side of the wall the particles are on, and move the published point in front of the gap. People turn almost always at doorways; hitting the wall usually means being a metre or two off along the corridor.
    public var wallDoorSeek = false
    /// Same as `wallDoorSeek`: when hitting furniture (tables, cabinets) head-on, also look along the furniture edge for a way around and move to the side with more particles,
    /// instead of stopping in front of the furniture until the posterior moves as a whole (12/8 meeting table).
    public var furnitureDetour = false
    /// When persistently blocked head-on and only one side can get around the wall end, blocked particles walk towards that route with subsequent PDR distance, tick by tick.
    public var wallCornerPassMotion = false
    /// Repeated head-on contact: test nearby pose/heading hypotheses without moving the report.
    public var wallFlankProposals = false
    /// At a blocked anchor, follow the side where nearby particles actually advanced.
    public var wallSupportedLaneMotion = false
    /// Gently favour interior clearance on legal moves during small-map PDR tracking.
    public var wallClearancePrior = false
    /// Only score clearance where a blocked raster cell lies on the particle's stride axis.
    public var courseGatedWallClearance = false
    /// Small-venue PDR cold start: after locating, when the whole cloud hits a wall, first retry the motion hypotheses at the current position.
    var wallStallRecovery = false
    /// Room constraints (office maps; the walkable area must be built with `WalkableMap(roomsOf:)` / `WalkableMap(units:doors:walls:obstacles:)`, carrying `rooms`):
    /// a particle step that changes rooms without passing through a doorway connecting them counts as crossing a wall: it stays put, with `roomCrossingPenalty` on top of `blockedPenalty`;
    /// resampling jitter that crosses rooms also reverts to the source particle. false = original behaviour (wall gaps are not walkable anyway, but adjacent IMDF units touch, so without this rule particles pass straight through).
    public var roomConstraints = false
    /// Extra log penalty for changing rooms without a door (on top of `blockedPenalty`). Placeholder (to be calibrated on our own two-iPhone data)
    public var roomCrossingPenalty: Double = -4
    /// Estimates carry a room: `MagneticEstimate.roomId`, `roomMass`, `roomOnly`. When false these are nil / 0 / false
    public var reportRoom = false
    /// When room confidence (roomMass) is below this, only the room is reported (`MagneticEstimate.roomOnly`) and the UI draws no point. Placeholder (to be calibrated on our own two-iPhone data)
    public var roomPointMassThreshold: Double = 0.7
    /// Stationary freeze (see `StationaryFreezeDetector`, `MagneticLocalizer.freezeStationary`): stationary long enough in a room gathers the particles,
    /// particles are not pushed while frozen (false steps while seated are ignored); the spread is enlarged on getting up. When false, freezeStationary does nothing
    public var stationaryFreeze = false
    /// When freezing, the particle spread (weighted RMS, cm) is gathered to at most this. Placeholder (to be calibrated on our own two-iPhone data)
    public var stationaryFreezeSpreadCm: Double = 50
    /// Spread enlargement factor on unfreezing (getting up). Placeholder (to be calibrated on our own two-iPhone data)
    public var stationaryReleaseSpreadFactor: Double = 1.5
    /// Freeze only when the heaviest room holds at least this share (otherwise freezing would settle a room dispute). Placeholder (to be calibrated on our own two-iPhone data)
    public var stationaryFreezeMinRoomMass: Double = 0.7
    /// Std dev of the aisle direction prior (degrees). The more the walking direction deviates from the aisle axis, the larger the penalty.
    public var corridorHeadingSigmaDeg: Double = 22
    /// Overall strength of the direction prior; 0 disables it.
    public var corridorHeadingWeight: Double = 1.0
    /// Use an all-direction prior when PDR has no absolute heading, and softly steer each
    /// particle's bias on straight segments between paired walls. The caller must also
    /// seed its relative PDR and disable its compass (see `FusionEngine.live`).
    public var compassFreeHeading = false

    /// Weight of lateral distance observations (left / right shelf distances from the depth camera); 0 = unused. Requires `raycaster`.
    public var lateralWeight: Double = 0
    /// 1σ (cm) of lateral distance observations, plus 15% of the distance.
    public var lateralSigmaCm: Double = 35
    /// Walls beyond this distance are not compared (outside the depth camera range).
    public var lateralMaxCm: Double = 450

    /// After convergence, an estimate that wants to jump to another cluster beyond `jumpGateCm` must point there for `jumpConfirmUpdates` consecutive updates before switching;
    /// meanwhile it keeps following the original cluster. Prevents one or two abnormal readings (e.g. the system recalibrating the magnetometer) from throwing the position elsewhere.
    public var jumpGateCm: Double = 300
    public var jumpConfirmUpdates: Int = 6
    /// Small-venue cold start: first lock needs consecutive fresh magnetic evidence; after locking, ordinary large jumps also need a directly walkable path.
    public var sustainedClusterEvidence = false
    /// Weight share for judging whether the original cluster lost support; the old cluster-switch strategy may switch immediately on it.
    public var keepClusterMinMass: Double = 0.12
    /// Share of random particles injected after convergence (`randomInjection` before convergence).
    public var randomInjectionConverged: Double = 0.003

    /// Resample when the effective particle count falls below N × this ratio.
    public var resampleThreshold: Double = 0.5
    /// Position jitter after resampling (cm), and the share of injected random particles (for recovering after losing track).
    public var roughenCm: Double = 6
    public var randomInjection: Double = 0.02
    /// The estimate is the weighted mean "within this radius of the heaviest particle", avoiding averaging between two peaks when multimodal.
    public var clusterRadiusCm: Double = 250
    /// Reference scale for confidence: confidence reaches zero when uncertainty reaches this (cm).
    public var confidenceScaleCm: Double = 400

    // MARK: Tracking strategy (all original behaviour by default; enabled by the tracking profile `MagneticConfig.tracking`)

    /// Weight multiplying the magnetic likelihood after convergence (not used when adaptiveMagWeight is on). 1 = original behaviour.
    public var convergedMagWeight: Double = 1
    /// In stable PDR tracking, apply convergedMagWeight to C1 pose scores, not to the
    /// per-particle Bz/Bh bias estimates. Search and carry-mode reacquisition use full evidence.
    public var temperCorrelatedTracking = false
    /// After convergence, the magnetic likelihood is also multiplied by g = clamp((weight share of particles with data − 0.5) / 0.4, 0, 1):
    /// when most particles sit on cells without surveyed field, this stretch relies entirely on dead reckoning and a few particles "with data" cannot grab all the weight.
    public var coverageGatedMagWeight = false
    /// Confidence is zeroed when the estimate falls on a cell without field data (so a few in a row declare loss). Off while tracking: unsurveyed places should be pure dead reckoning.
    public var zeroConfidenceOffMap = true
    /// Tracking with a trustworthy start: entering an explicit room with basically no surveyed field coasts on inertial navigation and geometry, then re-anchors only nearby.
    public var inertialCoast = false
    /// Switch immediately when the original cluster's weight share falls below `keepClusterMinMass`, but only if the new cluster is near (≤ 2 × `jumpGateCm`);
    /// distant clusters still need `jumpConfirmUpdates` consecutive confirmations, and low weight of the original cluster during confirmation does not count as "heading towards loss"
    /// (otherwise after declaring loss the estimate would take the heaviest cluster directly, bypassing confirmation). false = original behaviour (switch immediately whether near or far).
    public var keepClusterRequiresNear = false
    /// When positioning that started from a known start loses itself (persistently low confidence): recover only near the last reliable position (shifted along by dead reckoning),
    /// radius = `localRecoveryBaseCm` + `localRecoveryPerCm` × distance walked since losing it (capped at `localRecoveryMaxCm`).
    /// The circle only limits "where injected new particles go": existing particles are neither pulled into it nor penalized outside it (measured on the public dataset port:
    /// penalizing outside the circle worsened P90, since when lost the true position is often among the particles outside it); estimation and reconvergence still use all particles.
    /// During recovery, particles without field data are not penalized (no missingDataPenalty).
    /// External judgement of a wrong fix (declareLost, e.g. Bluetooth says it is far away) skips local recovery: the last "reliable position" is exactly what was rejected, so search globally.
    /// After walking `localRecoveryGlobalAfterCm` without recovering, also switch to a global search (the start / last reliable position itself may be wrong).
    /// false = original behaviour (global re-search). Cold start (no start) is unaffected.
    public var localRecovery = false
    public var localRecoveryBaseCm: Double = 300
    public var localRecoveryPerCm: Double = 0.2
    public var localRecoveryMaxCm: Double = 3000
    /// nil = always local recovery
    public var localRecoveryGlobalAfterCm: Double?

    // MARK: Cold-start convergence gates (all original behaviour by default; enabled by `applyColdStartGate()`)
    //
    // Active only during cold start (reset without a start), before convergence, and before any external position prior (Bluetooth coarse position / tag ranges / region observation) was used.
    // When searching by magnetics alone, a dozen metres of field sequence often matches several places on a large floor, and declaring a fix too early is "confidently wrong";
    // these gates make the filter prefer reporting nothing for now. Known-start tracking is never affected.

    /// A fix may be declared only after the search (cold start or re-search after loss) has walked at least this far (cm). 0 = no limit.
    public var coldMinPathCm: Double = 0
    /// Weight of the heaviest cluster ÷ weight of the heaviest other cluster beyond `coldModeSeparationCm` from it must be at least this to locate. 0 = ignored.
    public var coldModeRatio: Double = 0
    public var coldModeSeparationCm: Double = 500
    /// Consecutive updates meeting the convergence condition needed at cold start (originally 3).
    public var coldMinStreak: Int = 3
    /// First-lock uniqueness (cold start / re-search, before locating): particle weight within the cluster radius ÷ all particle weight beyond `coldLockAlternativeSeparationCm`
    /// from the cluster centre must be at least this to count as "only this place matches". 0 = ignored.
    /// Difference from `coldModeRatio`: that one compares only against the heaviest distant cluster; this one sums everything beyond 3 m (several places each holding a little also counts as unsettled).
    public var coldLockAlternativeRatio: Double = 0
    public var coldLockAlternativeSeparationCm: Double = 300
    /// First-lock residual (only with the correlated residual likelihood `correlatedLikelihood`): if the overall offset estimated by particles in the cluster (vertical, horizontal components, µT)
    /// exceeds this, do not lock: readings matching here only through a large overall offset means nothing matches (a strong magnetic spot missing from the map, an unsurveyed place). 0 = ignored.
    public var coldLockMaxBiasUT: Double = 0
    /// Effective particles / total particles must be at least this to locate (a "peak" held up by too few particles is untrustworthy). 0 = ignored.
    public var coldMinEffectiveRatio: Double = 0
    /// Temperature for the magnetic likelihood while the convergence gates are active (0 = same as `likelihoodTemperature`).
    public var coldSearchTemperature: Double = 0
    /// Whether a magnetics-only cold start reports a position (a product decision, not a convergence criterion). false: after a cold start (reset without a start) and before any external position prior
    /// (Bluetooth coarse position / tag ranges / region observation), never declare a fix; wait for an external prior or the user pointing the start. Default true (original behaviour).
    /// Measured on public mall floors: with magnetics-only cold start, every combination of convergence gates (enough distance, prominent peak, more consecutive updates, effective particles) still gave 91–100% wrong fixes;
    /// a dozen metres of field sequence matches many places on a floor of over eight thousand square metres. hpass-eval `--no-mag-only-cold-fix`.
    public var magOnlyColdStartReports = true
    // MARK: Cold-start challenger (off by default; enabled by `liveColdStart` on small venues)
    //
    // After a magnetics-only cold start locates, a background cold-start search from scratch (the challenger) keeps running. Particle filter weights are relative:
    // when the whole cloud is locked in the wrong place it is still "very confident" after normalization and cannot detect the loss itself; sporadic randomly injected particles in
    // position × heading × step scale almost never hit the right hypothesis. When the challenger also locates far from the main filter (two different hypotheses),
    // both compare evidence on the same observations (only the magnetic predictive likelihood of particles with map data; motion penalties are not counted as new observations),
    // and once the switch threshold is reached the challenger's particles are adopted; small-map PDR C1 switching also needs support from several windows (see corroborateC1Challenger).
    // If the main filter reaches the threshold first, or a full window passes without a winner, the main filter stays (status quo) and the challenger restarts from scratch.
    // A challenger fix very close to the main filter = corroboration, and it restarts from scratch too. Not run after an external position prior (Bluetooth / region observation) or with a known start.

    /// Enable the cold-start challenger
    public var coldChallenger = false
    /// Maximum number of observation updates (about `updateDistanceCm` each) per evidence comparison round
    public var coldChallengerWindowUpdates = 20
    /// Log Bayes factor threshold (whichever side leads by this much wins)
    public var coldChallengerLogBayesFactor: Double = log(100)
    /// A distant C1 switch must be supported by several windows with new readings; after removing the most favourable one, the remaining evidence must still pass the original threshold.
    public var corroborateC1Challenger = false
    /// A challenger fix counts as another hypothesis only if further than this (cm) from the main filter
    public var coldChallengerSeparationCm: Double = 500
    /// Particle count for the challenger search (nil = same as `coldStartParticleCount`)
    public var coldChallengerParticleCount: Int?

    /// Reported uncertainty (`MagneticEstimate.uncertaintyCm`) uses the error model (`ReportedUncertainty`: spread of all particles around the reported position,
    /// plus the dead-reckoning error restored after the particle step scale spread collapsed), not the in-cluster spread. Only the reported number changes; position and convergence / loss decisions stay the same
    /// (internally the in-cluster spread is still used, see `MagneticEstimate.clusterUncertaintyCm`). false = original behaviour. Enabled by the tracking profile and live cold-start profile
    public var honestUncertainty = false
    /// "How inaccurate this walk's step scale really is" in the error model (1σ, see `ReportedUncertainty`): PDR 0.10, visual odometry 0.02, set by the profile per motion source
    public var reportScaleSigma: Double = ReportedUncertainty.pdrScaleSigma

    /// Motion source of the tracking profile (nil = not the tracking profile). When the motion source changes midway (visual odometry not aligned / lost, steps take over)
    /// use `MagneticLocalizer.setOdometry` to switch to the matching parameter set.
    public var trackingOdometry: OdometrySource?
    public var trackingHeadingKnown = true
    /// Post-lock magnetic weight pinned by the profile: not overwritten by `setOdometry` when the motion source changes (the Wi-Fi cold-start profile pins it to 0). nil = by motion source
    public var pinnedConvergedMagWeight: Double?
    /// In tracking from a known start, Bluetooth (BLEAssist) is only a soft constraint, and only when the Bluetooth base map learned this venue's tag ranges
    /// (`BLEAssist.supportsSoftTracking`; base maps synthesized from a manual tag location table have none and keep hard constraints):
    /// capped soft range constraints (see below; with `bleSoftRangeWeight = 0` a wide position prior σ ≥ `bleSoftPriorSigmaCm` with weight `bleSoftPriorWeight` instead);
    /// no convergence blocking; persistent Bluetooth disagreement first triggers only local recovery (`declareLost(local: true)`), and escalates to a global search if Bluetooth still disagrees after recovery
    /// (`BLEAssist.softEscalateAfter`).
    /// false = original behaviour (hard tag range constraints, disagreement / outside surveyed area declares loss and searches globally, convergence blocked). Cold start is unaffected (learned ranges are only used in soft constraints).
    public var bleSoftTracking = false
    public var bleSoftPriorSigmaCm: Double = 700
    public var bleSoftPriorWeight: Double = 0.2
    /// Soft constraint with a base map that learned this venue's tag ranges (`BLEFingerprintMap.learnedRanges`): one capped soft range constraint per strong tag
    /// instead of the wide position prior above. Penalized only beyond the learned P90 range (σ `bleSoftRangeSigmaCm`), at most `bleSoftRangeCapLog` per tag per update,
    /// multiplied overall by `bleSoftRangeWeight` (0 = unused, always the wide position prior).
    public var bleSoftRangeWeight: Double = 1
    public var bleSoftRangeSigmaCm: Double = 300
    public var bleSoftRangeCapLog: Double = 1
    /// Whether persistent Bluetooth disagreement under the soft constraint triggers local recovery (false = prior only, never declares loss)
    public var bleSoftLocalRecovery = true

    // MARK: Carry mode (off by default: original behaviour)

    /// Switch per-mode parameters by carry mode (`carryTable`); when the carry pose changes, respread heading offsets / step scales with the new mode's prior, keeping particle positions,
    /// and skip loss detection for a stretch afterwards (`MagneticLocalizer.setCarryMode` / `apply(_:)`). Only meaningful for step-counting motion.
    public var carryModeAdaptive = false
    /// Per-mode parameter table (placeholders, to be calibrated on our own two-iPhone data; see `CarryMotionTable.placeholder`).
    public var carryTable = CarryMotionTable.placeholder

    // MARK: Switching to the tracking profile after a cold-start lock

    /// After a cold start (reset without a start) locates, enable the tracking profile's strategy (`applyTrackingStrategy`): unsurveyed places do not count as loss,
    /// distant clusters need consecutive confirmation, no global injection, losing first recovers near the last reliable position, same as known-start tracking.
    /// Likelihood calibration (observation noise, correlation length, magnetic weight, offset estimation) is not switched: the background challenger uses the cold-start profile, and comparing evidence for a switch needs the same likelihood on both sides.
    /// A global re-search (declareLost, local recovery walked too far without recovering) switches back to the cold-start profile. false = original behaviour (cold-start profile throughout).
    public var trackingAfterColdConvergence = false

    public init() {}

    /// Enables the cold-start convergence gates (recommended values in `ColdStartGate`): with a magnetics-only cold start, better report nothing than something wrong.
    public mutating func applyColdStartGate() {
        coldMinPathCm = ColdStartGate.minPathCm
        coldModeRatio = ColdStartGate.modeRatio
        coldMinStreak = ColdStartGate.minStreak
        coldMinEffectiveRatio = ColdStartGate.minEffectiveRatio
        coldSearchTemperature = ColdStartGate.searchTemperature
    }

    /// Disables the cold-start convergence gates (restores original behaviour).
    public mutating func clearColdStartGate() {
        let d = MagneticConfig()
        coldMinPathCm = d.coldMinPathCm
        coldModeRatio = d.coldModeRatio
        coldMinStreak = d.coldMinStreak
        coldMinEffectiveRatio = d.coldMinEffectiveRatio
        coldSearchTemperature = d.coldSearchTemperature
    }

    /// Whether the cold-start convergence gates are on (any gate not at original behaviour)
    public var coldStartGateEnabled: Bool {
        let d = MagneticConfig()
        return coldMinPathCm != d.coldMinPathCm || coldModeRatio != d.coldModeRatio
            || coldMinStreak != d.coldMinStreak || coldMinEffectiveRatio != d.coldMinEffectiveRatio
            || coldSearchTemperature != d.coldSearchTemperature
    }
}

/// Recommended values of the cold-start convergence gates (see `MagneticConfig.applyColdStartGate`).
public enum ColdStartGate {
    public static let minPathCm: Double = 4000
    public static let modeRatio: Double = 5
    public static let minStreak = 10
    public static let minEffectiveRatio: Double = 0.2
    public static let searchTemperature: Double = 0
}

public enum MagneticPositionChange: String, Sendable {
    case clusterSwitch = "cluster_switch"
    case challengerRelocation = "challenger_relocation"
    case recoveryAfterLost = "recovery_after_lost"
    case reacquisition
    case coastReanchor = "coast_reanchor"
    case wallStallReanchor = "wall_stall_reanchor"
    case wallStallSidestep = "wall_stall_sidestep"
}

/// Filter evidence on the same map and tick as the published estimate (not the smoothed UI point).
public struct MagneticPublicationEvidence {
    public let anchor: Point2
    public let cloudMean: Point2
    public let bestCenter: Point2
    public let bestMass: Double
    public let bestMappedShare: Double?
    public let clusterGate: String
    public let challengerCenter: Point2?
    public let challengerGate: String?

    public var anchorMeanCm: Double { anchor.distance(to: cloudMean) }
    public var anchorBestCm: Double { anchor.distance(to: bestCenter) }
    public var meanBestCm: Double { cloudMean.distance(to: bestCenter) }
}

public struct MagneticEstimate {
    /// Only populated when the caller is recording filter publications.
    public internal(set) var publicationEvidence: MagneticPublicationEvidence? = nil
    var displayDisagreementCm: Double? = nil
    /// UI/CSV radius. Falls back to the original σ when no display projection was requested.
    /// Navigation, radio priors and scoring must use `uncertaintyCm`, not this value.
    public var reportedUncertaintyCm: Double {
        displayDisagreementCm.map { max(uncertaintyCm, $0) } ?? uncertaintyCm
    }
    /// Position, cm, map frame.
    public var position: Point2
    /// Reported 1σ position uncertainty (cm, RMS radius √(σx² + σy²)). With `MagneticConfig.honestUncertainty` it is the error model
    /// (`ReportedUncertainty`), otherwise the in-cluster spread of the heaviest particle cluster (original behaviour).
    public var uncertaintyCm: Double
    /// 0...1. In-cluster weight share × (1 − uncertainty / reference scale).
    public var confidence: Double
    /// Effective particles / total particles.
    public var effectiveRatio: Double
    /// Number of observation updates done.
    public var updates: Int
    /// Whether converged (goes from false to true at cold start).
    public var converged: Bool
    /// Position still tracked, but magnetics have not re-anchored yet; confidence and uncertainty change with coasting distance.
    public var inertialCoasting = false
    /// Render this geometry-checked trajectory without extra chord interpolation at corners.
    public internal(set) var wallMotionConstrained = false
    /// After re-anchoring in place or on the same side, local particle probing is still in progress.
    public internal(set) var wallProbeActive = false
    /// Positioning branch actually taken this tick; whether a 3 m skip happened is decided by the display from the point actually drawn.
    public var positionChange: MagneticPositionChange? = nil
    /// Room containing the estimate (map.json unit id). nil without a room graph or with `MagneticConfig.reportRoom` off
    public var roomId: String? = nil
    /// Room confidence: share of all particle weight in room `roomId` (0...1)
    public var roomMass: Double = 0
    /// Room confidence too low (< `MagneticConfig.roomPointMassThreshold`): report only the room, draw no point
    public var roomOnly: Bool = false
    /// The second-heaviest room and its weight share (the UI can mention both when two rooms are evenly matched)
    public var roomRunnerUpId: String? = nil
    public var roomRunnerUpMass: Double = 0
    /// In-cluster spread of the heaviest particle cluster (cm, the number used for convergence / loss decisions; nil = same as uncertaintyCm)
    public var clusterUncertaintyCm: Double? = nil
    /// Weighted circular mean of heading offsets of particles in the main cluster (within `clusterRadiusCm`) (rad, (−π, π], NAV-003).
    /// Particle dead-reckoning direction = step displacement rotated counter-clockwise by `bias` (see predict); nil without particles
    public var headingBiasRad: Double? = nil
    /// Circular std dev √(−2 ln R) of main-cluster heading offsets (rad)
    public var headingBiasSigmaRad: Double? = nil
    /// Main-cluster heading offsets have two or more peaks ≥ 90° apart (second peak weight ≥ 20%): heading has several hypotheses and no precise arrow should be shown
    public var headingMultimodal: Bool = false

    /// No corrected heading is given when heading uncertainty exceeds this (rad)
    public static let maxHeadingSigmaRad: Double = 30 * Double.pi / 180

    /// Step heading (`FusionTypes` convention: 0 = map +y, dx = L·sinθ, dy = L·cosθ) corrected by the particle posterior.
    ///
    /// Particles rotate the step displacement (L·sinθ, L·cosθ) by bias with the standard rotation (x·cos b − y·sin b, x·sin b + y·cos b),
    /// giving (L·sin(θ − b), L·cos(θ − b)): so the corrected heading is **θ − b**, not θ + b.
    /// nil when heading offset spread > `maxHeadingSigmaRad` or multimodal (no fake precise arrow).
    public func correctedHeading(pdrHeadingRad: Double) -> Double? {
        guard let b = headingBiasRad, let sd = headingBiasSigmaRad, pdrHeadingRad.isFinite,
              sd <= Self.maxHeadingSigmaRad, !headingMultimodal else { return nil }
        var h = (pdrHeadingRad - b).truncatingRemainder(dividingBy: 2 * Double.pi)
        if h < 0 { h += 2 * Double.pi }
        return h
    }
}

/// Error model of the reported uncertainty (`MagneticConfig.honestUncertainty`).
///
/// The in-cluster spread as 1σ is overconfident (Lab: real PDR tracking median error / 1σ 2.4, own office leave-one-out 1.2, store 3.8–5; a 2D Gaussian should be 0.83):
/// 1. the cluster radius is truncated at 2.5 m: in-cluster spread is at most 1.5–1.8 m, and other peaks are ignored when multimodal;
/// 2. the particles' step scale spread collapses: aisles / walls keep blocking and resampling away particles that "walked too far", and the weighted std dev of step scale falls from the prior 0.06
///    to 0.01–0.03, narrowing the cloud along the walking direction, but the filter cannot actually learn step length (real step scales 0.1–0.2 off 1 are outside the prior's 2σ),
///    and error is largest exactly when it collapses (dev set: points with step spread < 0.04 have median error 5–10 m while the in-cluster spread is only 0.5–1 m).
/// Base 1σ² = mean squared distance of all particles from the reported position + (√(σ_true² − σ_particles²)₊ · min(L, map bounding box side))²:
/// σ_true = how inaccurate this walk's step scale really is (`MagneticConfig.reportScaleSigma`: PDR 0.10 = measured spread between walks on the same iPhone,
/// with larger 0.84–1.18 differences between devices; visual odometry 0.02), σ_particles = weighted std dev of particle step scales,
/// L = dead-reckoned distance since the last positioning basis (known start, convergence, switching to the challenger). While particles keep that much step spread, the second term is 0 (the spread is honest by itself);
/// whatever collapsed is added back. Capped by the map bounding box side: error cannot exceed the venue, and in small rooms walls keep "catching" error along the walking direction.
/// Calibrated only on the dev set (real PDR replays of public ILC mapping sessions with two-fold cross-validation, synthetic office / two rooms / cold start with another seed set), not the Lab-scored test sessions:
/// dev set median error / 1σ (target 0.83, see docs/lab-ci.md), for σ_true = 0.08 / 0.10 / 0.12: real PDR 1.22 / 1.08 / 0.98,
/// synthetic office 1.15 / 0.92 / 0.78, synthetic office cold start 1.25 / 1.16 / 1.09; capping at 0.5 / 2 × the side makes little difference (office 1.3 / 0.6 at the extremes).
/// Synthetic "unbiased" drift (public/pdr, public/vio: start at truth, zero-mean scale error) is conservative already (0.3–0.7) and only becomes more conservative here.
/// The display radius also has a floor: the larger of the distances from the published point to the whole-cloud weighted mean and to the heaviest cluster centre. RMS already covers the mean difference,
/// but when multimodal a distant heaviest cluster can still be beyond the RMS. This is not external truth and cannot detect a common bias where particles and the published point are wrong together.
/// Only the display / recording side requests this floor; in-cluster map coverage is only checked when recording. Fusion, navigation and evaluation still use the original 1σ.
public enum ReportedUncertainty {
    /// Real spread of PDR step scale (1σ)
    public static let pdrScaleSigma: Double = 0.10
    /// Scale spread of visual odometry (1σ)
    public static let vioScaleSigma: Double = 0.02
}

/// Reproducible random numbers (tests require stable results).
struct MagRNG {
    private var state: UInt64
    init(seed: UInt64) { state = seed &+ 0x9E37_79B9_7F4A_7C15 }

    mutating func next() -> UInt64 {
        state &+= 0x9E37_79B9_7F4A_7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }

    mutating func uniform() -> Double { Double(next() >> 11) / Double(1 << 53) }

    mutating func normal() -> Double {
        let u1 = max(uniform(), 1e-12), u2 = uniform()
        return (-2 * log(u1)).squareRoot() * cos(2 * Double.pi * u2)
    }
}

/// Not thread-safe; like other HPASSKit objects, use it on one serial queue.
public final class MagneticLocalizer {
    private struct ClusterEvidence {
        var center: Point2?
        var startCm = 0.0
        var count = 0

        mutating func confirm(_ point: Point2, motion: Point2, pathCm: Double,
                              updates: Int, minPathCm: Double) -> Bool {
            if let center, (center + motion).distance(to: point) <= 100 {
                count += 1
            } else {
                startCm = pathCm
                count = 1
            }
            center = point
            return count >= updates && pathCm - startCm >= minPathCm
        }
    }

    public var config: MagneticConfig {
        didSet {
            if oldValue.compassFreeHeading != config.compassFreeHeading {
                rebuildCorridorHeadingMap()
            }
            if oldValue.sustainedClusterEvidence != config.sustainedClusterEvidence { clearClusterEvidence() }
            if oldValue.correlatedLikelihood != config.correlatedLikelihood {
                clearMagneticWindow() // Don't feed a partial old-model window into a fresh residual prior.
                resetMagneticHistory()
                normalize()
                challenger = nil
            }
        }
    }
    public let field: MagneticFieldMap
    /// Walkable area. nil means the whole map is walkable (10×10 m test area). Use `replaceGeometry` when the map geometry changes during positioning
    public private(set) var walkable: WalkableMap?
    /// Shelf ray casting for lateral distance observations.
    public var raycaster: ShelfRaycaster?

    private var rng: MagRNG
    private var corridorHeadingMap: CorridorHeadingMap?
    private var cachedWallClearance: WallClearancePrior?
    private var straightHeadingMotion = StraightHeadingMotion()
    // Eval-only diagnostics: unweighted proposal counts for the latest step's motion prediction.
    var captureWallHits = false
    private(set) var lastWallHits: (hits: Int, trials: Int)?
    private(set) var lastWallMotion: WallMotionDiagnostic?

    private func rebuildCorridorHeadingMap() {
        if config.compassFreeHeading, let rooms = walkable?.rooms {
            corridorHeadingMap = CorridorHeadingMap(rooms: rooms)
        } else {
            corridorHeadingMap = nil
        }
        straightHeadingMotion = StraightHeadingMotion()
    }
    private var xs: [Double] = []
    private var ys: [Double] = []
    private var bias: [Double] = []     // heading offset, radians
    // Separate from the long-lived inertial-to-map bias. Each particle carries a
    // standardized phone-to-walk residual (maps/likelihood select its ancestry).
    private struct WalkingDraw {
        let quantile: Double
        let priorNormal: Double
        var turnNormal: Double
    }
    private var walkingOffsets: [WalkingDraw] = []
    private var walkingOffsetStep: Int?
    private var scale: [Double] = []    // step scale
    private var logw: [Double] = []
    private struct ResidualPair {
        var vertical: CorrelatedResidualModel.State
        var horizontal: CorrelatedResidualModel.State

        init(_ parameters: CorrelatedResidualModel.Parameters) {
            vertical = .init(parameters: parameters)
            horizontal = vertical
        }
    }
    private var residuals: [ResidualPair] = []
    // Actual odometry since the last prediction, including movement with no trusted readings.
    private var residualDistanceCm = 0.0
    /// Undulation mode: per-particle exponential average of map values along its own path; exponential average of readings (NaN = none yet)
    private var ema0: [Double] = [], ema1: [Double] = [], ema2: [Double] = []
    /// Per-particle offset estimates (`particleOffsetFilter`; NaN = none yet) and the shared variance P (nil = not started)
    private var off0: [Double] = [], off1: [Double] = [], off2: [Double] = []
    private var offP: (Double, Double, Double)?
    /// Whether the previous update used "per-particle offset estimation" (the switch can change when the motion source changes midway; when it does, offset state on both sides is cleared)
    private var particleOffsetWasActive = false

    /// Whether this update uses "per-particle offset estimation": returns the temperature if so
    var particleOffsetTemperatureInUse: Double? {
        if config.particleOffsetFilter { return max(config.particleOffsetTemperature, 1e-6) }
        guard config.particleOffsetFromMap, config.trackingOdometry == .pdr, config.pinnedConvergedMagWeight == nil,
              let t = field.trackingTemperature, t <= TrackingCalibration.maxTemperature else { return nil }
        return max(t, 1)
    }
    private var obsEma: (Double, Double, Double)?
    /// Mixed mode: this walk's overall offset relative to the map (only after locating)
    private var offsetEst: MagneticFeature?
    /// Residuals accumulated for robust offset estimation (when offsetWarmupUpdates > 0)
    private var offsetResiduals: [MagneticFeature] = []
    public var currentOffset: MagneticFeature? { offsetEst }
    /// Weighted mean particle position (for tests)
    var particleMean: Point2 {
        let m = logw.max() ?? 0
        var w = 0.0, x = 0.0, y = 0.0
        for i in xs.indices { let e = exp(logw[i] - m); w += e; x += e * xs[i]; y += e * ys[i] }
        return w > 0 ? Point2(x / w, y / w) : Point2(0, 0)
    }

    private var travelledCm = 0.0
    private var featureSum = MagneticFeature(total: 0, vertical: 0, horizontal: 0)
    private var featureCount = 0
    private var trustSum = 0.0
    private var magneticWindowHasFreshEvidence = false
    private var coldEvidence = ClusterEvidence()
    private var switchEvidence = ClusterEvidence()
    // Per-step reporting only; never inputs to prediction, convergence or challenger arbitration.
    private enum ClusterGate: String {
        case noUpdate = "no_update", accepted, path, fresh, mapped, mass, confirmation, coverage
        case wallProbe = "wall_probe", wallRetry = "wall_retry", wallReanchor = "wall_reanchor"
        case coast, coastHandoff = "coast_handoff"
    }
    private enum ChallengerGate: String {
        case wallRetry = "wall_retry", near, window, incomparable, evidence, frozen, coverage, path, adopted
    }
    /// UI/CSV consumers opt in; replay scoring and independent challengers need only the original σ.
    public var includeDisplayUncertainty = false
    private struct StepPublication {
        var clusterGate: ClusterGate = .noUpdate
        var challengerGate: ChallengerGate?
        var comparedChallenger: Point2?
        // Reuse this tick's winner (including ties) until the posterior changes.
        var comparedBest: Point2?
    }
    private var stepPublication: StepPublication?
    private var positionChange: MagneticPositionChange?
    private var hasLockedSinceReset = false
    private var latLeftSum = 0.0, latLeftN = 0
    private var latRightSum = 0.0, latRightN = 0
    private var latHeadingSin = 0.0, latHeadingCos = 0.0, latN = 0
    private var updateCount = 0
    private var lastEffectiveRatio = 1.0
    private var coldStart = false
    /// Switched to the tracking profile after a cold-start lock (`MagneticConfig.trackingAfterColdConvergence`); the cold-start profile before switching is kept in `coldProfile`
    public private(set) var trackingAfterCold = false
    private var coldProfile: MagneticConfig?
    /// Started from a known start, or switched to the tracking profile after a cold-start lock: local recovery around the last reliable position is possible
    private var trackingAnchored: Bool { startedFromPrior || trackingAfterCold }
    var stableClusterTies = false
    var coldSequenceDiagnostics = false
    private var coldSequence = ColdMagneticSequence()
    private var sequenceHandoffAvailable = true
    private var sequenceHandoffAtCm: Double?
    private(set) var sequenceHandoffOccurred = false
    var sequenceEndpointCount: Int { mappedCells.count }
    var sequenceRetrievalStatus: String {
        if sequenceHandoffOccurred { return "handed_off" }
        guard usesColdSequence || usesSequenceHandoff || (coldSequenceDiagnostics && coldStart) else { return "inactive" }
        return coldSequence.retrievalStatus.rawValue
    }
    var sequenceRetrievalMethod: String {
        sequenceHandoffMethod?.rawValue ?? coldSequence.retrievalMethod.rawValue
    }
    var sequenceSearchIndex: Int? { coldSequence.searchElapsedMs.map { _ in coldSequence.searchIndex } }
    var sequenceSearchPoses: Int { coldSequence.searchedPoses }
    var sequenceSearchElapsedMs: Double? { coldSequence.searchElapsedMs }
    private var sequenceHandoffMethod: ColdMagneticSequence.RetrievalMethod?
    private var usesSequenceHandoff: Bool {
        config.coldSequenceHandoff && coldStart && !hasConverged && !externalPriorApplied
            && (sequenceHandoffAvailable || sequenceHandoffAtCm != nil)
    }

    func sequenceDiagnostics() -> [Point2] {
        guard coldSequenceDiagnostics else { return [] }
        return coldSequence.diagnostics(field: field, endpoints: mappedCells, walkable: walkable, rooms: roomGraph)
    }

    func sequenceAudit(minimumDistanceCm: Double = 0) -> SequenceRetrievalAudit? {
        guard coldSequence.currentDistanceCm >= minimumDistanceCm else { return nil }
        return coldSequence.audit(field: field, endpoints: mappedCells, walkable: walkable, rooms: roomGraph)
    }

    func stampSequenceObservation(motionMs: Int64, magneticMs: Int64) {
        coldSequence.stampObservation(motionMs: motionMs, magneticMs: magneticMs)
    }
    private var usesColdSequence: Bool {
        (config.coldSequenceValidation || config.coldSequenceVeto) && coldStart && !hasConverged && !externalPriorApplied
    }
    private var usesExplicitGlobalSequenceReset: Bool {
        config.coldSequenceValidation
            || ((config.coldSequenceHandoff || config.coldSequenceGlobalResetControl) && !externalPriorApplied)
    }
    private var convergedStreak = 0
    private var hasConverged = false
    private var lowStreak = 0
    private var firstUpdateDone = false
    private var headingUnknown = false
    /// Centres of cells with field data (and walkable); cold-start spreading and post-loss injection only use these.
    private var mappedCells: [Point2] = []
    /// Currently accepted position (cluster centre). Jumping to another distant cluster needs consecutive confirmation.
    private var committed: Point2?
    private var lastTrackedPosition: Point2?
    private var unsurveyedCoastRooms: Set<Int>?
    private static let coastMaxMappedShare = 0.02
    private static let coastReturnCm = 100.0
    private static let coastOutsideRoomLimitCm = 500.0
    private static let coastTotalLimitCm = 3000.0
    private var coastDistanceCm: Double?
    private var coastHasCoverage = false
    private var coastConfirmUpdates = 0
    private var coastReportCovered = false
    private var coastCoveredCm = 0.0
    private var coastFreshAtCm: Double?
    private var coastOutsideRoomCm = 0.0
    private var coastEntryBlocked = false
    /// After handing back to tracking, keep the dead-reckoning anchor and uncertainty floor until the next fresh observation update with map data.
    private var coastHandoffSigmaCm: Double?
    private var switchStreak = 0
    /// Convergence requires "the cluster moves consistently with actual walking": cluster centre at the last update, and the mean displacement accumulated since.
    private var lastCenter: Point2?
    private var motionSinceUpdate = Point2.zero
    /// This run started from a known start (reset was given a start)
    public private(set) var startedFromPrior = false
    /// Local recovery: last reliable position (shifted along by mean particle displacement after loss) and distance walked since
    private var lastGoodFix: Point2?
    private var sinceGoodCm = 0.0
    /// Local recovery in progress (started from a known start, not confident now, localRecovery on)
    private var recoveringLocally: Bool { config.localRecovery && trackingAnchored && !hasConverged && lastGoodFix != nil }
    /// Local recovery radius (cm)
    public var localRecoveryRadiusCm: Double? {
        guard recoveringLocally else { return nil }
        return min(config.localRecoveryBaseCm + config.localRecoveryPerCm * sinceGoodCm, config.localRecoveryMaxCm)
    }
    /// Local recovery centre (read-only, for tests / debugging)
    public var localRecoveryCenter: Point2? { recoveringLocally ? lastGoodFix : nil }
    /// Number of times local recovery failed and switched to a global search
    public private(set) var globalFallbackCount = 0
    /// Confirming a jump to a distant cluster (keepClusterRequiresNear); this update does not count as "heading towards loss"
    private var holdingAgainstFar = false
    /// An external position prior was used since reset (Bluetooth coarse position, tag ranges, region observation). Cold-start convergence gates only apply when none was used
    public private(set) var externalPriorApplied = false
    /// Distance walked (cm) in this search round (cold start or after loss), for the gates' "minimum distance"
    public private(set) var searchPathCm = 0.0
    /// Whether the cold-start convergence gates are active now (cold start, not converged, no external prior used, enabled in config)
    public var coldStartGateActive: Bool {
        coldStart && !hasConverged && !externalPriorApplied && config.coldStartGateEnabled
    }
    /// Loss confidence threshold in use now (may differ after an external position prior was used, see `MagneticConfig.lostConfidenceWithExternalPrior`)
    public var effectiveLostConfidence: Double {
        externalPriorApplied ? (config.lostConfidenceWithExternalPrior ?? config.lostConfidence) : config.lostConfidence
    }
    /// Currently a "magnetics-only cold start that is configured not to report" (`MagneticConfig.magOnlyColdStartReports = false`)
    public var magOnlyColdStartSuppressed: Bool {
        !config.magOnlyColdStartReports && coldStart && !hasConverged && !externalPriorApplied
    }

    // MARK: Carry mode

    /// Current carry mode (from `setCarryMode` / `apply`; back to unknown after reset, and the caller must tell it again).
    public private(set) var carryMode: CarryMode = .unknown
    /// Remaining distance (cm) without loss detection after a carry-mode respread.
    private var lostSuppressRemainingCm = 0.0
    /// In the "just respread, no loss detection" protection period.
    public var lostSuppressed: Bool { lostSuppressRemainingCm > 0 }
    /// Number of respreads (diagnostics / tests).
    public private(set) var respreadCount = 0

    /// Carry mode changed / "handling the phone" event: each particle's heading offset and step scale are respread, **particle positions unchanged** (not a global recovery),
    /// and no loss is declared for `suppressLostCm` (confidence necessarily drops after a full-circle heading spread; walk a stretch until the field picks the heading).
    /// Extends the approach of `setOdometry` (respread with the initial σ when the source changes), except that here it can be full-circle, multimodal, and need not keep the original offsets:
    /// - `spreadDeg` nil: uniform over the circle (angle completely unknown: pocket / bag / swinging);
    /// - otherwise offset = (keepBias ? original offset : 0) + a random centre from `centersDeg` + N(0, spreadDeg) (phone call ±90° bimodal);
    /// - step scale respread around its value by N(0, scaleSigma ?? config.initialScaleSigma).
    /// During cold start (not converged), only heading offsets / step scales are respread, **without** entering the protection period: in it magnetics use search strength without the residual correlation-length discount,
    /// and the cold-start gate temperature was tuned with that discount, so entering protection during cold start would lock wrong overconfidently (review; violates "magnetics-only cold start never reports wrong positions").
    public func carryModeChanged(spreadDeg: Double?, centersDeg: [Double] = [0], scaleSigma: Double? = nil,
                                 keepBias: Bool = false, suppressLostCm: Double = 1500) {
        straightHeadingMotion = StraightHeadingMotion()
        guard !xs.isEmpty else { return }
        let centers = centersDeg.isEmpty ? [0.0] : centersDeg
        let ss = scaleSigma ?? config.initialScaleSigma
        for i in 0..<xs.count {
            if let sd = spreadDeg {
                let c = centers[min(Int(rng.uniform() * Double(centers.count)), centers.count - 1)] * Double.pi / 180
                bias[i] = (keepBias ? bias[i] : 0) + c + rng.normal() * sd * Double.pi / 180
            } else {
                bias[i] = (rng.uniform() * 2 - 1) * Double.pi
            }
            scale[i] = min(max(scale[i] + rng.normal() * ss, config.scaleRange.lowerBound), config.scaleRange.upperBound)
        }
        if !(coldStart && !hasConverged) {
            lostSuppressRemainingCm = max(lostSuppressRemainingCm, max(suppressLostCm, 0))
        }
        lowStreak = 0
        clearClusterEvidence()
        respreadCount += 1
    }

    /// Reports the carry mode (the App's own classifier, or FusionEngine events). Does nothing when `config.carryModeAdaptive` is off, the mode is not a carry pose,
    /// or the motion source is visual odometry. Switches per-mode parameters; respreads only with `respread` and a real carry pose change (the previous one was a carry pose too).
    /// The first report does not respread: the start / previous heading prior is still valid. Returns whether it respread.
    @discardableResult
    public func setCarryMode(_ mode: CarryMode, respread: Bool = true) -> Bool {
        guard config.carryModeAdaptive, mode.isCarryPosture else { return false }
        challenger?.setCarryMode(mode, respread: respread)
        let prev = carryMode
        carryMode = mode
        guard config.applyCarryMode(mode) else { return false }
        guard respread, prev.isCarryPosture, prev != mode else { return false }
        let p = config.carryTable[mode]
        carryModeChanged(spreadDeg: p.headingSpreadDeg, centersDeg: p.headingCentersDeg, scaleSigma: p.initialScaleSigma,
                         keepBias: false, suppressLostCm: p.lostSuppressCm)
        return true
    }

    /// Consumes FusionEngine carry-mode events: initial only switches parameters; changed respreads with the new mode's prior; handled spreads around the existing offsets.
    /// Mixed PDR passes `preserveHeading`: the carry angle is handled by an independent direction prior, so map alignment offsets are not respread.
    /// Does nothing when `config.carryModeAdaptive` is off or the motion source is visual odometry. Returns whether it respread.
    @discardableResult
    public func apply(_ ev: CarryMotionEvent, preserveHeading: Bool = false) -> Bool {
        guard config.carryModeAdaptive, config.trackingOdometry != .vio else { return false }
        if preserveHeading {
            // Keep mode-dependent magnetic weights and step tuning, but never
            // re-seed map heading from a phone posture on the gait-based path.
            if ev.kind != .handled { _ = setCarryMode(ev.to, respread: false) }
            return false
        }
        challenger.map { _ = $0.apply(ev) }
        switch ev.kind {
        case .initial:
            return setCarryMode(ev.to, respread: false)
        case .changed:
            _ = setCarryMode(ev.to, respread: false)
            carryModeChanged(spreadDeg: ev.headingSpreadDeg, centersDeg: ev.headingCentersDeg, scaleSigma: ev.initialScaleSigma,
                             keepBias: ev.keepBias, suppressLostCm: ev.lostSuppressCm)
            return true
        case .handled:
            guard carryMode.isCarryPosture || ev.to.isCarryPosture else { return false }
            if carryMode != ev.to { _ = setCarryMode(ev.to, respread: false) }
            carryModeChanged(spreadDeg: ev.headingSpreadDeg, centersDeg: ev.headingCentersDeg, scaleSigma: ev.initialScaleSigma,
                             keepBias: ev.keepBias, suppressLostCm: ev.lostSuppressCm)
            return true
        }
    }

    /// Weighted median and weighted std dev of particle step scales (for online step K calibration: after converging and walking a stretch, the median is written back to the current mode's K).
    public func scaleStatistics() -> (median: Double, sigma: Double) {
        guard !xs.isEmpty else { return (1, 0) }
        let mx = logw.max() ?? 0
        var total = 0.0, mean = 0.0
        for i in xs.indices { let w = exp(logw[i] - mx); total += w; mean += w * scale[i] }
        guard total > 0 else { return (1, 0) }
        mean /= total
        var acc = 0.0, med = scale[0]
        for i in scale.indices.sorted(by: { scale[$0] < scale[$1] }) {
            acc += exp(logw[i] - mx)
            if acc >= total / 2 { med = scale[i]; break }
        }
        var v = 0.0
        for i in xs.indices { let w = exp(logw[i] - mx); v += w * (scale[i] - mean) * (scale[i] - mean) }
        return (med, (v / total).squareRoot())
    }

    /// After step K absorbed `factor`, divide every particle's step scale by the same factor: net displacement unchanged, scales back near 1.
    public func absorbStepScale(_ factor: Double) {
        guard factor.isFinite, factor > 0.3, factor < 3 else { return }
        challenger?.absorbStepScale(factor)
        for i in scale.indices {
            scale[i] = min(max(scale[i] / factor, config.scaleRange.lowerBound), config.scaleRange.upperBound)
        }
    }

    public init(field: MagneticFieldMap, walkable: WalkableMap? = nil,
                config: MagneticConfig = .init(), seed: UInt64 = 1) {
        self.field = field
        self.walkable = walkable
        self.config = config
        self.rng = MagRNG(seed: seed)
        challengerSeed = seed &* 0xD1B5_4A32_D192_ED03 &+ 1
        mappedCells = Self.mappedCells(field: field, walkable: walkable)
        rebuildCorridorHeadingMap()
        reset(start: nil)
    }

    static func mappedCells(field: MagneticFieldMap, walkable: WalkableMap?) -> [Point2] {
        var out: [Point2] = []
        for j in 0..<field.rows {
            for i in 0..<field.cols {
                let c = Point2((Double(i) + 0.5) * field.cellCm, (Double(j) + 0.5) * field.cellCm)
                guard field.sample(at: c) != nil else { continue }
                if let w = walkable, !w.isWalkable(c) { continue }
                out.append(c)
            }
        }
        return out
    }

    /// Map geometry changed during positioning (shelves / walls / doors moved, aisles changed, NAV-001): switch to the new walkable area and ray model without restarting.
    /// The cold-start spreading area is recomputed from the new walkable area; particles inside new obstacles move to the nearest walkable place within 2 m, and those that cannot are heavily down-weighted.
    /// The background challenger is switched too.
    public func replaceGeometry(walkable w: WalkableMap?, raycaster rc: ShelfRaycaster?) {
        clearClusterEvidence()
        walkable = w
        cachedWallClearance = nil
        rebuildCorridorHeadingMap()
        unsurveyedCoastRooms = nil
        raycaster = rc
        clearWallStall()
        mappedCells = Self.mappedCells(field: field, walkable: w)
        coldSequence.reset()
        if sequenceHandoffAtCm != nil { sequenceHandoffAtCm = 0 }
        if let w {
            for i in xs.indices {
                let p = Point2(xs[i], ys[i])
                guard !w.isWalkable(p) else { continue }
                if let q = w.nearestWalkable(to: p, radiusCm: 200) {
                    xs[i] = q.x; ys[i] = q.y
                    forgetResidual(at: i)
                } else {
                    logw[i] -= 20
                }
            }
            normalize()
        }
        challenger?.replaceGeometry(walkable: w, raycaster: rc)
    }

    /// Area with field data (m²); cold start searches only inside it.
    public var mappedAreaM2: Double { Double(mappedCells.count) * field.cellCm * field.cellCm / 10_000 }

    private func resetMagneticHistory() {
        resetResidualHistory()
        ema0 = [Double](repeating: .nan, count: xs.count); ema1 = ema0; ema2 = ema0
        off0 = ema0; off1 = ema0; off2 = ema0
        offP = nil
        particleOffsetWasActive = false
        obsEma = nil
        offsetEst = nil
        offsetResiduals.removeAll()
    }

    private func resetResidualHistory() {
        residualDistanceCm = 0
        residuals = config.correlatedLikelihood.map { Array(repeating: ResidualPair($0), count: xs.count) } ?? []
    }

    private func predictResiduals(_ parameters: CorrelatedResidualModel.Parameters) {
        guard residualDistanceCm > 0, let transition = parameters.transition(distanceCm: residualDistanceCm) else { return }
        for i in residuals.indices {
            residuals[i].vertical.predict(transition)
            residuals[i].horizontal.predict(transition)
        }
        residualDistanceCm = 0
    }

    private func forgetResidual(at index: Int) {
        guard let parameters = config.correlatedLikelihood else { return }
        // Birth is at the relocation, possibly between two magnetic observations.
        predictResiduals(parameters)
        residuals[index] = ResidualPair(parameters)
    }

    private func forgetWalkingOffset(at index: Int) {
        if index < walkingOffsets.count { walkingOffsets[index] = drawWalkingOffset() }
    }

    private func randomPosition() -> Point2 { randomPositionWithAnchor().point }

    /// A random position plus a walkable "anchor" (the centre of the chosen cell with data; nil if none).
    /// The in-cell offset is at most half a cell and may fall outside the aisles; callers can fall back to the anchor.
    private func randomPositionWithAnchor() -> (point: Point2, anchor: Point2?) {
        // Search only where there is field data: unsurveyed places cannot be positioned by magnetics anyway
        if !mappedCells.isEmpty {
            let c = mappedCells[min(Int(rng.uniform() * Double(mappedCells.count)), mappedCells.count - 1)]
            let h = field.cellCm / 2
            return (Point2(c.x + (rng.uniform() * 2 - 1) * h, c.y + (rng.uniform() * 2 - 1) * h), c)
        }
        if let w = walkable, let p = w.randomPoint(u1: rng.uniform(), u2: rng.uniform(), u3: rng.uniform()) {
            return (p, p)
        }
        return (Point2(rng.uniform() * field.widthCm, rng.uniform() * field.heightCm), nil)
    }

    /// Restarts. With a nil start, spread uniformly over the walkable area (the whole map without aisle information);
    /// otherwise centred on start with spreadCm as 1σ.
    ///
    /// - Parameter headingUnknown: position known but heading unknown (or cold start). Particle heading offsets are then uniform over the circle.
    /// - Parameter priorFraction: with unknown heading, a share of particles still follows the inertial direction (offset 1σ = `initialHeadingBiasSigmaDeg`),
    ///   the rest uniform over the circle. Around 0.5 when the inertial direction comes from compass + map orientation; 0 with no reference at all.
    /// - Parameter walkableTries: with a start, particles landing in non-walkable areas are redrawn this many times (0 = original behaviour: move to the nearest walkable point within 3 m).
    ///   For very wide spreads (e.g. Wi-Fi coarse position, σ 8 m): moving to the nearest walkable point would pile particles up along aisle edges.
    public func reset(start: Point2?, spreadCm: Double = 150, headingUnknown: Bool = false, priorFraction: Double = 0,
                      walkableTries: Int = 0) {
        straightHeadingMotion = StraightHeadingMotion()
        leaveTrackingProfile()
        clearInertialCoast()
        clearClusterEvidence()
        magneticWindowHasFreshEvidence = false
        positionChange = nil
        hasLockedSinceReset = start != nil
        lastTrackedPosition = nil
        coldSequence.reset()
        sequenceHandoffAvailable = true
        sequenceHandoffAtCm = nil
        sequenceHandoffOccurred = false
        sequenceHandoffMethod = nil
        vectorHandoffOccurred = false
        pathSinceResetCm = start == nil ? 0 : 3000     // known start: no need to walk far first
        sinceFixCm = 0
        stationaryFrozen = false
        frozenBuffer.removeAll()
        recentTotals = []
        magneticWeight = 1
        coldStart = start == nil
        let blindSequence = coldStart && config.coldSequenceValidation
        self.headingUnknown = (start == nil || headingUnknown)
            && (config.uniformHeadingWhenUnknown || blindSequence || config.compassFreeHeading)
        firstUpdateDone = false
        lowStreak = 0
        let n = max(coldStart ? config.coldStartParticleCount : config.particleCount, 10)
        xs = [Double](repeating: 0, count: n)
        ys = xs
        bias = xs
        walkingOffsets.removeAll()
        walkingOffsetStep = nil
        scale = [Double](repeating: 1, count: n)
        resetMagneticHistory()
        let initialLogWeight = config.correlatedLikelihood == nil ? 0 : -log(Double(n))
        logw = [Double](repeating: initialLogWeight, count: n)
        let globalPriorFraction = blindSequence || config.compassFreeHeading ? 0 : priorFraction
        for i in 0..<n {
            var p: Point2
            if let s = start {
                p = Point2(s.x + rng.normal() * spreadCm, s.y + rng.normal() * spreadCm)
                if let w = walkable {
                    var k = 0
                    while k < walkableTries && !w.isWalkable(p) {
                        p = Point2(s.x + rng.normal() * spreadCm, s.y + rng.normal() * spreadCm)
                        k += 1
                    }
                    if !w.isWalkable(p) { p = w.nearestWalkable(to: p, radiusCm: 300) ?? s }
                }
            } else {
                p = randomPosition()
            }
            xs[i] = min(max(p.x, 0), field.widthCm)
            ys[i] = min(max(p.y, 0), field.heightCm)
            let usePrior = !self.headingUnknown || Double(i) < Double(n) * min(max(globalPriorFraction, 0), 1)
            bias[i] = usePrior ? rng.normal() * config.initialHeadingBiasSigmaDeg * Double.pi / 180
                               : (rng.uniform() * 2 - 1) * Double.pi
            scale[i] = 1 + rng.normal() * config.initialScaleSigma
        }
        travelledCm = 0
        featureSum = MagneticFeature(total: 0, vertical: 0, horizontal: 0)
        featureCount = 0
        trustSum = 0
        committed = start
        startedFromPrior = start != nil
        lastGoodFix = start
        sinceGoodCm = 0
        switchStreak = 0
        holdingAgainstFar = false
        lastCenter = nil
        motionSinceUpdate = .zero
        clearLateral()
        updateCount = 0
        lastEffectiveRatio = 1
        convergedStreak = 0
        hasConverged = !coldStart
        externalPriorApplied = false
        searchPathCm = 0
        carryMode = .unknown
        lostSuppressRemainingCm = 0
        challenger = nil
        duel = ChallengerDuel()
        lastLogEvidence = -.infinity
        lastMappedWeight = 0
        clearWallStall()
    }

    /// Whether converged (confident)
    public var isConverged: Bool { hasConverged }

    /// Set to true when judged from outside "not in a surveyed area now" (e.g. most heard tags are missing from the fingerprints): convergence is not allowed,
    /// better show no position than "fix" a wrong one elsewhere.
    public var convergenceBlocked = false
    /// With tag constraints (set by BLEAssist): places without field data are not penalized. Only a small part of the venue has surveyed field; a heavy penalty pushes particles to
    /// surveyed places, and when the person is somewhere unsurveyed the dot "drifts elsewhere first and is pulled back by tags after a few steps"; tags cover the whole venue, so let them decide.
    public var missingDataPenaltyOverride: Double?
    /// Given from outside (BLEAssist): fraction of strong tags whose ranges contain the current position; nil = unknown
    public var externalAgreement: Double?
    /// Current magnetic weight (0…1, changes only with adaptiveMagWeight) and its factors (debugging / logs)
    public private(set) var magneticWeight = 1.0
    public private(set) var magWeightFactors: (coverage: Double, path: Double, info: Double, agree: Double) = (1, 1, 1, 1)
    private var pathSinceResetCm = 0.0
    /// Dead-reckoned distance (cm) since the last positioning basis (reset with a start, convergence, switching to the challenger), for the reported uncertainty (see `ReportedUncertainty`)
    public private(set) var sinceFixCm = 0.0
    private var recentTotals: [Double] = []
    private var weightUpdates = 0

    /// Judged "wrong fix" from outside (e.g. the Bluetooth coarse position stays far away): back to not confident, search again.
    /// Particles are not cleared; later observations and the external coarse position pull them back.
    /// No local recovery: the last reliable position is exactly what was just rejected, and searching around it would pull back there.
    /// - Parameter local: when true, started from a known start and localRecovery is on, recover only near the last reliable position (as when lost by itself),
    ///   without a global search; for external evidence (Bluetooth while tracking) that only says "something is off" but is not enough to reject the whole track.
    public func declareLost(local: Bool) {
        guard local, config.localRecovery, trackingAnchored, hasConverged else { declareLost(); return }
        let fix = coastDistanceCm != nil ? committed : (lastGoodFix ?? committed)
        loseTrack()
        lastGoodFix = fix
        sinceGoodCm = 0
    }

    public func declareLost() {
        clearWallStall()
        clearInertialCoast()
        clearMagneticWindow()
        clearClusterEvidence()
        lastTrackedPosition = nil
        leaveTrackingProfile()
        if config.coldSequenceVeto || coldSequenceDiagnostics { coldSequence.reset() }
        if usesExplicitGlobalSequenceReset {
            resetGlobalSequenceSearch()
            return
        }
        if config.correlatedLikelihood != nil { resetResidualHistory() }
        pathSinceResetCm = 0
        searchPathCm = 0
        recentTotals = []
        hasConverged = false
        convergedStreak = 0
        committed = nil
        switchStreak = 0
        holdingAgainstFar = false
        lastGoodFix = nil
        sinceGoodCm = 0
    }

    private func resetGlobalSequenceSearch() {
        reset(start: nil, headingUnknown: true)
        weightUpdates = 0
        magWeightFactors = (1, 1, 1, 1)
        meanMotion = .zero
    }

    /// Motion source changed (visual odometry ↔ steps): switch the tracking profile to the matching parameters and respread particle heading offsets / step scales somewhat with the new source's initial 1σ
    /// (errors of the two are uncorrelated, so previously learned offsets cannot carry over). Does nothing outside the tracking profile (cold start) or when the source is unchanged.
    public func setOdometry(_ o: OdometrySource) {
        guard let cur = config.trackingOdometry, cur != o else { return }
        straightHeadingMotion = StraightHeadingMotion()
        config.applyTrackingOdometry(o)
        let hs = config.initialHeadingBiasSigmaDeg * Double.pi / 180
        for i in 0..<xs.count {
            bias[i] += rng.normal() * hs
            scale[i] = min(max(scale[i] + rng.normal() * config.initialScaleSigma, config.scaleRange.lowerBound),
                           config.scaleRange.upperBound)
        }
    }

    /// External "coarse position" (Bluetooth fingerprint): each particle weighted by its distance from `center` (Gaussian, σ = sigmaCm).
    /// Before convergence, the lowest-weight share of particles is also replaced by new particles around `center` (all headings), so a cold start is corralled into the right area within seconds.
    /// - Parameter weight: 0...1; should be smaller after convergence (a constraint only, not taking over from magnetics).
    public func applyPositionPrior(_ center: Point2, sigmaCm: Double, weight: Double, injectFraction: Double = 0) {
        guard !xs.isEmpty, sigmaCm > 0, weight > 0 else { return }
        externalPriorApplied = true
        let s2 = 2 * sigmaCm * sigmaCm
        for i in 0..<xs.count {
            let dx = xs[i] - center.x, dy = ys[i] - center.y
            logw[i] += weight * -(dx * dx + dy * dy) / s2
        }
        if !hasConverged && injectFraction > 0 {
            let m = Int(Double(xs.count) * min(injectFraction, 0.5))
            let order = logw.indices.sorted { logw[$0] < logw[$1] }
            let floorW = logw.max() ?? 0
            for k in order.prefix(m) {
                var p = Point2(center.x + rng.normal() * sigmaCm, center.y + rng.normal() * sigmaCm)
                if let w = walkable, !w.isWalkable(p) { p = w.nearestWalkable(to: p, radiusCm: 300) ?? p }
                xs[k] = min(max(p.x, 0), field.widthCm)
                ys[k] = min(max(p.y, 0), field.heightCm)
                bias[k] = headingUnknown ? (rng.uniform() * 2 - 1) * Double.pi : rng.normal() * config.initialHeadingBiasSigmaDeg * Double.pi / 180
                forgetWalkingOffset(at: k)
                scale[k] = 1 + rng.normal() * config.initialScaleSigma
                logw[k] = floorW - 2          // new particles start with a moderately low weight and let later magnetic observations speak
                forgetResidual(at: k)
                if k < ema0.count { ema0[k] = .nan; ema1[k] = .nan; ema2[k] = .nan }
                if k < off0.count { off0[k] = .nan; off1[k] = .nan; off2[k] = .nan }
            }
        }
        normalize()
    }

    /// Heavy-tailed "coarse position" observation (Wi-Fi fingerprints etc., occasionally far off): each particle adds the Student-t log likelihood by its distance from `center`
    /// −(ν+1)/2 · ln(1 + (d/σ)²/ν) × weight. More forgiving than a Gaussian (applyPositionPrior): one absurd coarse fix does not crush all the right particles.
    /// Resamples when the effective particle count is low (without waiting for the next magnetic update).
    public func applyRobustPositionPrior(_ center: Point2, sigmaCm: Double, nu: Double = 3, weight: Double = 1) {
        guard !xs.isEmpty, sigmaCm > 0, nu > 0, weight > 0 else { return }
        let inv = 1 / (sigmaCm * sigmaCm * nu), k = weight * (nu + 1) / 2
        for i in 0..<xs.count {
            let dx = xs[i] - center.x, dy = ys[i] - center.y
            logw[i] -= k * log(1 + (dx * dx + dy * dy) * inv)
        }
        normalize()
        lastEffectiveRatio = effectiveCount() / Double(xs.count)
        if lastEffectiveRatio < config.resampleThreshold { resample(to: xs.count) }
    }

    /// Weighted mean position of all particles, position spread (cm, √(σx² + σy²)) and circular std dev of heading offsets (degrees), without clustering.
    public func weightedSpread() -> (mean: Point2, spreadCm: Double, headingSpreadDeg: Double) {
        guard !xs.isEmpty else { return (.zero, .infinity, 180) }
        let mx = logw.max() ?? 0
        var sw = 0.0, sx = 0.0, sy = 0.0, sc = 0.0, ss = 0.0
        for i in xs.indices {
            let w = exp(logw[i] - mx)
            sw += w; sx += w * xs[i]; sy += w * ys[i]; sc += w * cos(bias[i]); ss += w * sin(bias[i])
        }
        let m = Point2(sx / sw, sy / sw)
        var v = 0.0
        for i in xs.indices {
            let w = exp(logw[i] - mx), dx = xs[i] - m.x, dy = ys[i] - m.y
            v += w * (dx * dx + dy * dy)
        }
        // Circular std dev √(−2 ln R), R = mean resultant length
        let r = min(max((sc * sc + ss * ss).squareRoot() / sw, 1e-12), 1)
        return (m, (v / sw).squareRoot(), (-2 * log(r)).squareRoot() * 180 / Double.pi)
    }

    /// Weighted histogram of heading offsets (circle split into `bins`, bin k = [−180° + k·360°/bins, …), summing to 1). For diagnostics (hpass-eval --diag-out)
    public func headingBiasHistogram(bins: Int = 12) -> [Double] {
        let nb = max(bins, 1)
        var h = [Double](repeating: 0, count: nb)
        guard !xs.isEmpty else { return h }
        let mx = logw.max() ?? 0
        var tot = 0.0
        for i in xs.indices {
            let w = exp(logw[i] - mx)
            var a = bias[i].truncatingRemainder(dividingBy: 2 * Double.pi)
            if a < -Double.pi { a += 2 * Double.pi } else if a >= Double.pi { a -= 2 * Double.pi }
            h[min(Int((a + Double.pi) / (2 * Double.pi) * Double(nb)), nb - 1)] += w
            tot += w
        }
        return tot > 0 ? h.map { $0 / tot } : h
    }

    /// Tag range constraints: each heard tag requires "the person is within rangeCm of it" (by signal strength, measured P90: −75 dBm 2.5 m,
    /// −80 3.2 m, −85 5 m, −90 8 m). Where the field is gentle several places look alike and particles get pulled elsewhere; positions without that tag nearby are pushed down directly.
    /// The penalty per tag is capped at capLog (a few wrong table positions or reflections cannot veto the right position on their own).
    /// Before locating, some of the worst particles are spread into the strongest tag's range.
    public func applyTagRanges(_ tags: [(position: Point2, rangeCm: Double)], sigmaCm: Double = 150, capLog: Double = 3,
                               weight: Double = 1, injectFraction: Double = 0) {
        guard !xs.isEmpty, !tags.isEmpty, weight > 0 else { return }
        externalPriorApplied = true
        let s2 = 2 * sigmaCm * sigmaCm
        for i in 0..<xs.count {
            var pen = 0.0
            for t in tags {
                let d = ((xs[i] - t.position.x) * (xs[i] - t.position.x) + (ys[i] - t.position.y) * (ys[i] - t.position.y)).squareRoot()
                let e = d - t.rangeCm
                if e > 0 { pen += min(e * e / s2, capLog) }
            }
            logw[i] -= weight * pen
        }
        if !hasConverged && injectFraction > 0, let best = tags.min(by: { $0.rangeCm < $1.rangeCm }) {
            let m = Int(Double(xs.count) * min(injectFraction, 0.5))
            let order = logw.indices.sorted { logw[$0] < logw[$1] }
            let floorW = logw.max() ?? 0
            for k in order.prefix(m) {
                let a = rng.uniform() * 2 * Double.pi, r = best.rangeCm * rng.uniform().squareRoot()
                var p = Point2(best.position.x + cos(a) * r, best.position.y + sin(a) * r)
                if let w = walkable, !w.isWalkable(p) { p = w.nearestWalkable(to: p, radiusCm: 300) ?? p }
                xs[k] = min(max(p.x, 0), field.widthCm)
                ys[k] = min(max(p.y, 0), field.heightCm)
                bias[k] = headingUnknown ? (rng.uniform() * 2 - 1) * Double.pi : rng.normal() * config.initialHeadingBiasSigmaDeg * Double.pi / 180
                forgetWalkingOffset(at: k)
                scale[k] = 1 + rng.normal() * config.initialScaleSigma
                logw[k] = floorW - 2
                forgetResidual(at: k)
                if k < ema0.count { ema0[k] = .nan; ema1[k] = .nan; ema2[k] = .nan }
                if k < off0.count { off0[k] = .nan; off1[k] = .nan; off2[k] = .nan }
            }
        }
        normalize()
    }

    /// Certain region observation (reading a shelf label, phone right next to a Bluetooth tag): particles outside the region are heavily penalized by distance (capped at capLog),
    /// and some of the worst particles are spread into the region. If already located but the current estimate is further than relocateCm from the region, the fix was wrong: go back to not confident and spread more.
    /// - distance: distance from a point to the region (0 inside); sample: a random point in the region
    /// - Returns: whether it was judged a wrong fix and relocalized
    @discardableResult
    public func applyRegion(distance: (Point2) -> Double, sample: () -> Point2, sigmaCm: Double = 80, capLog: Double = 12,
                            injectFraction: Double = 0.3, relocateCm: Double = 300) -> Bool {
        guard !xs.isEmpty else { return false }
        externalPriorApplied = true
        var wsum = 0.0, mx = 0.0, my = 0.0
        let mw = logw.max() ?? 0
        for i in xs.indices { let w = exp(logw[i] - mw); wsum += w; mx += w * xs[i]; my += w * ys[i] }
        let mean = Point2(mx / max(wsum, 1e-12), my / max(wsum, 1e-12))
        var relocated = false
        if hasConverged && distance(mean) > relocateCm { declareLost(); relocated = true }
        let s2 = 2 * sigmaCm * sigmaCm
        for i in xs.indices {
            let d = distance(Point2(xs[i], ys[i]))
            if d > 0 { logw[i] -= min(d * d / s2, capLog) }
        }
        let frac = hasConverged ? 0 : (relocated ? max(injectFraction, 0.5) : injectFraction)
        if frac > 0 {
            let m = Int(Double(xs.count) * min(frac, 0.6))
            let order = logw.indices.sorted { logw[$0] < logw[$1] }
            let top = logw.max() ?? 0
            for k in order.prefix(m) {
                var p = sample()
                if let w = walkable, !w.isWalkable(p) { p = w.nearestWalkable(to: p, radiusCm: 200) ?? p }
                xs[k] = min(max(p.x, 0), field.widthCm)
                ys[k] = min(max(p.y, 0), field.heightCm)
                bias[k] = headingUnknown ? (rng.uniform() * 2 - 1) * Double.pi : rng.normal() * config.initialHeadingBiasSigmaDeg * Double.pi / 180
                forgetWalkingOffset(at: k)
                scale[k] = 1 + rng.normal() * config.initialScaleSigma
                logw[k] = top - 1
                forgetResidual(at: k)
                if k < ema0.count { ema0[k] = .nan; ema1[k] = .nan; ema2[k] = .nan }
                if k < off0.count { off0[k] = .nan; off1[k] = .nan; off2[k] = .nan }
            }
        }
        normalize()
        return relocated
    }

    /// Feeds one inertial displacement increment (cm, map frame) and the latest field features over that period; returns the current estimate.
    ///
    /// - Parameter trust: trust in the field reading at this moment 0...1 (see `MagneticTrustMonitor`).
    ///   With low trust the observation update weight shrinks proportionally; at 0 the reading does not take part at all; position prediction is unaffected.
    /// - Parameter magneticReadingFresh: false means the reading was already used or is stale, same as passing nil.
    @discardableResult
    public func step(delta: Point2, feature: MagneticFeature?, trust: Double = 1,
                     lateral: LateralObservation? = nil, magneticReadingFresh: Bool = true,
                     walkingDirection: WalkingDirectionMotion? = nil, recordDiagnostics: Bool = false) -> MagneticEstimate {
        if recordDiagnostics || (includeDisplayUncertainty && config.honestUncertainty) {
            stepPublication = StepPublication()
        }
        defer { stepPublication = nil }
        positionChange = nil
        lastWallHits = nil
        lastWallMotion = nil
        wallObstructedThisStep = false
        wallAnchorBlockedThisStep = false
        wallHeadOnThisStep = nil
        if externalPriorApplied, wallProbe != nil { clearReportedWallStall() }
        if stationaryFrozen {
            frozenBuffer.append((stationaryClockMs, delta, walkingDirection))
            if frozenBuffer.count > 600 { frozenBuffer.removeFirst(frozenBuffer.count - 600) }
        }
        let dist = stationaryFrozen ? 0 : delta.length
        let updatesBefore = updateCount
        if let l = lateral {
            if let v = l.leftCm { latLeftSum += v; latLeftN += 1 }
            if let v = l.rightCm { latRightSum += v; latRightN += 1 }
            latHeadingSin += sin(l.headingRad); latHeadingCos += cos(l.headingRad); latN += 1
        }
        if dist > 0 {
            predict(delta: delta, dist: dist, walkingDirection: walkingDirection)
        }
        advanceInertialCoast(dist: dist)
        if dist > 0 && coastDistanceCm != nil { normalize() }
        if dist > 0 {
            var evidenceMotion = meanMotion
            // The accepted position follows the particles' mean displacement
            if coastDistanceCm == nil, let c = committed {
                let p = c + meanMotion
                if let w = activeWallMotionMap {
                    doorSeekFired = false
                    advanceWallAnchor(w, from: c, toward: p, dist: dist)
                    // The stretch moved to the doorway changed the published point; it was not walked
                    evidenceMotion = doorSeekFired ? .zero : (committed ?? c) - c
                } else if !config.sustainedClusterEvidence || !hasConverged || isOrdinaryCorrectionClear(from: c, to: p) {
                    committed = p
                }
            }
            motionSinceUpdate = motionSinceUpdate + evidenceMotion
            if config.localRecovery && trackingAnchored && coastDistanceCm == nil {
                // Record the reliable position when confident (and not heading towards loss); otherwise let it follow dead reckoning and accumulate distance walked
                if hasConverged && lowStreak == 0, let c = committed {
                    lastGoodFix = c
                    sinceGoodCm = 0
                } else if let g = lastGoodFix {
                    lastGoodFix = g + meanMotion
                    sinceGoodCm += dist
                    // Walked this far without recovering: the last reliable position itself may be wrong (wrong start / locked wrong long ago); switch to a global search
                    if !hasConverged, let lim = config.localRecoveryGlobalAfterCm, sinceGoodCm >= lim {
                        lastGoodFix = nil
                        sinceGoodCm = 0
                        globalFallbackCount += 1
                        leaveTrackingProfile()
                        if usesExplicitGlobalSequenceReset {
                            resetGlobalSequenceSearch()
                            return publishedEstimate(recordDiagnostics: recordDiagnostics)
                        }
                    }
                }
            }
        }

        // The same raw reading may take part in only one likelihood. Low-trust new samples can be scored with less weight, but cannot confirm a first lock or a cluster switch.
        let observation = feature.flatMap { f in
            magneticReadingFresh && trust.isFinite && trust > 0
                && f.total.isFinite && f.vertical.isFinite && f.horizontal.isFinite ? f : nil
        }
        let freshFeature = trust >= 0.5 ? observation : nil
        if (usesColdSequence || usesSequenceHandoff || (coldSequenceDiagnostics && coldStart)) && !stationaryFrozen {
            coldSequence.collectRanking = coldSequenceDiagnostics || usesSequenceHandoff
            coldSequence.allowCoarseToFine = config.coldSequenceHandoff && config.coldSequenceLargeMapRetrieval
            coldSequence.observe(delta: delta, feature: freshFeature)
        }
        travelledCm += dist
        if config.correlatedLikelihood != nil { residualDistanceCm += dist }
        sinceFixCm += dist
        // Both filters use the same fresh readings and distance window while coasting too. Without a map the main filter only skips scoring.
        let duelFeature = coastDistanceCm == nil ? observation : freshFeature
        if let f = duelFeature {
            let t = min(trust, 1)
            featureSum = featureSum + f * t
            trustSum += t
            featureCount += 1
            if freshFeature != nil {
                magneticWindowHasFreshEvidence = true
            }
        }
        // At cold start, do one observation update even while standing still: narrow "anywhere on the map" to "places where the field looks like this", so walking has a target
        let firstDue = coldStart && !firstUpdateDone && featureCount >= 3
        let due = travelledCm >= config.updateDistanceCm || firstDue
        let mainWindowFresh = magneticWindowHasFreshEvidence  // the window is cleared after a magnetic update
        if due && !magneticWindowHasFreshEvidence {
            clearClusterEvidence()
            // When the whole window has no readings both sides skip scoring; the next duel must not be relied on to detect this gap.
            if featureCount == 0 { duel = ChallengerDuel() }
        }
        if due, config.lateralWeight > 0, raycaster != nil, latN > 0 {
            updateLateral()
        }
        if due, featureCount > 0 {
            if firstDue { firstUpdateDone = true }
            // Features averaged by trust; the overall likelihood is multiplied by the mean trust
            if trustSum > 1e-6 && (coastDistanceCm == nil || coastHasCoverage) {
                update(feature: featureSum * (1 / trustSum), trust: trustSum / Double(featureCount))
            } else if coastDistanceCm != nil {
                coastConfirmUpdates = 0
            }
            clearMagneticWindow()
        } else if due, coastDistanceCm != nil {
            coastConfirmUpdates = 0
        }
        if due { clearLateral() }
        if config.coldChallenger || challenger != nil {
            runChallenger(delta: stationaryFrozen ? .zero : delta, feature: duelFeature, trust: trust,
                          mainUpdated: updateCount != updatesBefore, mainWindowFresh: mainWindowFresh,
                          walkingDirection: walkingDirection)
        }
        handOffCoastIfReady(hasFreshReading: freshFeature != nil)
        // Wall-stall handling can seed new particles. Keep main's pre-probe σ unless
        // the anchor itself is re-estimated; decorate the final result only after all decisions.
        var e = estimate(reportingUncertainty: true)
        if roomFollowIfPosteriorLeft(dist: dist) { e = estimate(reportingUncertainty: true) }
        if let w = activeWallMotionMap, coastDistanceCm == nil, !externalPriorApplied, dist > 0,
           updateReportedWallStall(w, position: e.position, dist: dist) {
            loseTrack()
            return publishedEstimate(recordDiagnostics: recordDiagnostics)
        }
        if positionChange == .wallStallSidestep { e = estimate(reportingUncertainty: true) }
        e.wallProbeActive = wallProbe != nil
        if e.wallProbeActive { e.uncertaintyCm = max(e.uncertaintyCm, Self.wallProbeRadiusCm) }
        if config.inertialCoast || config.sustainedClusterEvidence || config.wallTangentMotion {
            lastTrackedPosition = e.converged ? e.position : nil
        }
        return publication(e, recordDiagnostics: recordDiagnostics)
    }

    private func clearMagneticWindow() {
        travelledCm = 0
        featureSum = MagneticFeature(total: 0, vertical: 0, horizontal: 0)
        featureCount = 0
        trustSum = 0
        magneticWindowHasFreshEvidence = false
    }

    private func clearClusterEvidence() {
        coldEvidence = ClusterEvidence()
        switchEvidence = ClusterEvidence()
    }

    private func clearInertialCoast() {
        if coastDistanceCm != nil { clearMagneticWindow() }
        coastDistanceCm = nil
        coastHasCoverage = false
        coastConfirmUpdates = 0
        coastReportCovered = false
        coastCoveredCm = 0
        coastFreshAtCm = nil
        coastOutsideRoomCm = 0
        coastEntryBlocked = false
        coastHandoffSigmaCm = nil
    }

    private func restartCoastObservationWindow() {
        clearMagneticWindow()
        challenger?.clearMagneticWindow()
        coastConfirmUpdates = 0
        duel = ChallengerDuel()
    }

    private func coastSegmentIsClear(from a: Point2, to b: Point2) -> Bool {
        guard field.contains(b) else { return false }
        guard let w = walkable else { return true }
        if activeWallMotionMap != nil { return w.wallMotionIsClear(from: a, to: b) }
        return w.isSegmentClear(from: a, to: b) && !(roomGraph?.crossesWithoutDoor(from: a, to: b) ?? false)
    }

    private func isUnsurveyedCoastRoom(at p: Point2, in rooms: RoomGraph) -> Bool {
        guard let room = rooms.roomIndex(at: p), pointInPolygon(p, rooms.rooms[room].polygon) else { return false }
        if unsurveyedCoastRooms == nil { unsurveyedCoastRooms = rooms.unsurveyedRoomIndices(in: field) }
        return unsurveyedCoastRooms?.contains(room) == true
    }

    private func advanceInertialCoast(dist: Double) {
        guard config.inertialCoast, trackingAnchored, hasConverged,
              let rooms = roomGraph, rooms.hasExplicitUnits,
              let start = lastTrackedPosition ?? committed else { clearInertialCoast(); return }
        guard dist > 0 || coastDistanceCm != nil else { return }
        let proposed = dist > 0 ? start + meanMotion : start
        if coastDistanceCm == nil, unsurveyedCoastRooms?.isEmpty == true { return }
        let p: Point2
        if coastSegmentIsClear(from: start, to: proposed) {
            p = proposed
        } else if let w = activeWallMotionMap {
            let slide = w.wallMotionSlide(from: start, toward: proposed, intended: meanMotion)
            p = slide.point.flatMap { field.contains($0) ? $0 : nil } ?? start
            if coastDistanceCm != nil { lastWallMotion?.record(slide) }
            if p == start { wallObstructedThisStep = true }
        } else if config.wallSlide {
            p = [Point2(proposed.x, start.y), Point2(start.x, proposed.y)]
                .first { $0 != start && coastSegmentIsClear(from: start, to: $0) } ?? start
        } else {
            p = start
        }
        if coastDistanceCm == nil {
            if coastEntryBlocked {
                // When the total coasting distance is used up while still in an unsurveyed room, do not start a new coasting round on the very next step.
                if isUnsurveyedCoastRoom(at: p, in: rooms) { return }
                coastEntryBlocked = false
            }
            // A single missing cell cannot take over tracking. Coasting starts only when the reported track actually walks into a room with basically no surveyed field;
            // tail particles still at the doorway with map data do not prevent entry; their weight only decides when observations resume.
            guard p != start, field.contains(start), field.sample(at: p) == nil,
                  isUnsurveyedCoastRoom(at: p, in: rooms) else { return }
            coastDistanceCm = (p - start).length
            coastHandoffSigmaCm = nil
            lowStreak = 0
            switchStreak = 0
            switchEvidence = ClusterEvidence()
            holdingAgainstFar = false
            clearWallStall()
            lastMappedWeight = 0
            lastLogEvidence = -.infinity
            restartCoastObservationWindow()
        } else {
            coastDistanceCm = (coastDistanceCm ?? 0) + dist
            coastOutsideRoomCm = isUnsurveyedCoastRoom(at: p, in: rooms) ? 0 : coastOutsideRoomCm + dist
            let reportCovered = field.sample(at: p) != nil
            if reportCovered && coastReportCovered {
                coastCoveredCm += (p - start).length
            } else {
                coastCoveredCm = 0
                coastFreshAtCm = nil
            }
            coastReportCovered = reportCovered
            let covered = hasMeaningfulMappedWeight()
            if covered != coastHasCoverage {
                // Do not mix readings from before and after coverage resumes into one update; both sides of the comparison still use the same window.
                restartCoastObservationWindow()
                coastHasCoverage = covered
            }
        }
        committed = p
    }

    private func handOffCoastIfReady(hasFreshReading: Bool) {
        guard let distance = coastDistanceCm, !stationaryFrozen else { return }
        var returnedToCoverage = false
        if coastReportCovered && hasFreshReading {
            if let first = coastFreshAtCm, coastCoveredCm - first <= 2 * Self.coastReturnCm {
                // Walk at least one normal update interval between two new readings; high-rate samples at the same position do not pad the count.
                returnedToCoverage = coastCoveredCm >= Self.coastReturnCm
                    && coastCoveredCm - first >= config.updateDistanceCm
            } else {
                coastFreshAtCm = coastCoveredCm
            }
        }
        let exhausted = distance >= Self.coastTotalLimitCm
        guard returnedToCoverage || coastOutsideRoomCm >= Self.coastOutsideRoomLimitCm || exhausted else { return }
        // Coverage is only permission to resume tracking, not a position observation. Keep this tick's inertial anchor;
        // do not carry the coasting window's readings into the next tick, and do not record the handover as a magnetic re-anchor.
        let sigma = coastSigmaCm
        restartCoastObservationWindow()
        clearInertialCoast()
        coastEntryBlocked = exhausted
        coastHandoffSigmaCm = sigma
        lastCenter = committed
        motionSinceUpdate = .zero
    }

    private var coastSigmaCm: Double { (coastDistanceCm ?? 0) * max(0.15, config.reportScaleSigma) }
    private var coastRadiusCm: Double { min(config.clusterRadiusCm, 250, 50 + 2 * coastSigmaCm) }

    /// Weight share of the predicted prior that has map data (not particle count, and the reported point itself need not have data).
    private func hasMeaningfulMappedWeight() -> Bool {
        guard let maxLogWeight = logw.max(), maxLogWeight.isFinite else { return false }
        let threshold = Self.coastMaxMappedShare * logw.reduce(0.0) { $0 + exp($1 - maxLogWeight) }
        var mapped = 0.0
        for i in xs.indices {
            if logw[i].isFinite, field.sample(at: Point2(xs[i], ys[i])) != nil {
                mapped += exp(logw[i] - maxLogWeight)
                if mapped > threshold { return true }
            }
        }
        return false
    }

    private func confirmCoastReanchor() {
        guard let c = committed else { return }
        let candidate = cluster(from: c)
        let supported = lastMappedWeight > Self.coastMaxMappedShare && candidate.mass >= 0.6
            && candidate.center.distance(to: c) <= coastRadiusCm
            && coastSegmentIsClear(from: c, to: candidate.center)
            && field.sample(at: candidate.center) != nil
        coastConfirmUpdates = supported ? coastConfirmUpdates + 1 : 0
        guard coastConfirmUpdates >= 2, !stationaryFrozen else { return }
        // Keep c as the seed: this tick's estimate() will return the same cluster centre checked above.
        lastGoodFix = candidate.center
        sinceGoodCm = 0
        sinceFixCm = 0
        lastCenter = candidate.center
        motionSinceUpdate = .zero
        if config.sustainedClusterEvidence { committed = candidate.center }
        positionChange = .coastReanchor
        clearInertialCoast()
    }

    private func clearLateral() {
        latLeftSum = 0; latLeftN = 0; latRightSum = 0; latRightN = 0
        latHeadingSin = 0; latHeadingCos = 0; latN = 0
    }

    /// Lateral distance observation: each particle ray-casts from its own position along its own direction of travel and compares with the measured left / right distances.
    private func updateLateral() {
        guard let rc = raycaster else { return }
        let left = latLeftN > 0 ? latLeftSum / Double(latLeftN) : nil
        let right = latRightN > 0 ? latRightSum / Double(latRightN) : nil
        guard left != nil || right != nil else { return }
        let heading = atan2(latHeadingSin, latHeadingCos)
        let maxCm = config.lateralMaxCm
        let nu = 4.0
        func t(_ d2: Double) -> Double { -(nu + 1) / 2 * log(1 + d2 / nu) }
        func side(_ measured: Double?, _ predicted: Double?) -> Double {
            switch (measured, predicted) {
            case let (m?, p?):
                let sigma = config.lateralSigmaCm + 0.15 * p
                let d = (m - p) / sigma
                return t(d * d)
            case (_?, nil): return -2           // a wall was measured, but the model has no wall ahead at this position
            case (nil, let p?): return p < maxCm * 0.7 ? -1 : 0   // the model expects a wall that was not seen (maybe out of view; light penalty)
            default: return 0
            }
        }
        for i in 0..<xs.count {
            let h = heading + bias[i]
            let (pl, pr) = rc.lateral(from: Point2(xs[i], ys[i]), headingRad: h, maxCm: maxCm)
            logw[i] += config.lateralWeight * (side(left, pl) + side(right, pr)) / config.likelihoodTemperature
        }
        normalize()
        let neff = effectiveCount()
        lastEffectiveRatio = neff / Double(xs.count)
        if lastEffectiveRatio < config.resampleThreshold { resample(to: xs.count) }
    }

    // MARK: Prediction

    private var meanMotion = Point2.zero

    private var wallBlockedCm = 0.0
    private var wallBlockedUpdates = 0
    private var wallRetryRemainingCm = 0.0
    private var wallRetryMotion = Point2.zero
    private var wallRetryExhausted = false
    private var wallClearCm = 0.0
    private var wallObstructedThisStep = false
    private var wallAnchorBlockedThisStep = false
    private var wallBlockedShare = 0.0
    private var wallAnchorCourse: Point2?
    private var wallLaneStrides: [WallLaneStride] = []
    private var wallLaneMinMass = 0.0
    private var reportedStallStart: Point2?
    private var reportedStallCm = 0.0
    private var wallHeadOnThisStep: (course: Point2, tangent: Point2)?
    private var reportedHeadOnCourse: Point2?
    private var reportedHeadOnCm = 0.0
    private var reportedHeadOnUpdates = 0
    private var triedWallFlanks = false
    private struct WallCornerPass {
        let origin: Point2, launch: Point2, side: Point2, course: Point2
        let room: Int
        let expiresAtCm: Double
    }
    private var cornerPass: WallCornerPass?
    private var triedCornerPass = false
    private struct WallProbe {
        let startedAtCm: Double
        let origin: Point2
        let alternate: Point2?
        var magneticWins = 0
    }
    private var wallProbe: WallProbe?
    private static let wallProbeRadiusCm = 100.0
    /// Maximum further distance for in-place recovery (counted from the start of probing). While probing the blue dot waits at the wall while the person keeps walking, and error grows with distance:
    /// at 5 m, all wrong fixes (>5 m) in office known-start tracking happened during probing (7.9%); at 1.5 m, 0.5%.
    static let wallProbeLimitCm = 150.0

    private var activeWallMotionMap: WalkableMap? {
        guard config.wallTangentMotion, hasConverged, config.trackingOdometry != .vio,
              let w = walkable, w.wallMotionFaces != nil else { return nil }
        return w
    }

    private func wallMotionIsClear(_ map: WalkableMap, from a: Point2, to b: Point2) -> Bool {
        field.contains(b) && map.wallMotionIsClear(from: a, to: b)
    }

    private func advanceWallAnchor(_ w: WalkableMap, from c: Point2, toward p: Point2, dist: Double) {
        let clear = wallMotionIsClear(w, from: c, to: p)
        let course = wallAnchorCourse ?? meanMotion
        let nominal = c + course
        // The post-penalty mean can be nearly zero (or dominated by a different
        // cluster). Look for contact using the intended course near the reporting
        // anchor when the weighted update stalls, not a zero-length probe.
        let nearStopped = meanMotion.length < 0.35 * dist
        let nominalBlocked = (!clear || nearStopped) && course.length >= 1
            && !wallMotionIsClear(w, from: c, to: nominal)
        var localGrazingBlock = false
        if nominalBlocked || !clear {
            let shift = !externalPriorApplied && wallRetryRemainingCm > 0 ? 50.0 : nil
            let slide = w.wallMotionSlide(from: c, toward: nominalBlocked ? nominal : p, intended: course,
                                         retryShiftCm: shift)
            lastWallMotion?.record(slide)
            wallObstructedThisStep = true
            if let q = slide.point, field.contains(q) {
                committed = q
            } else if nominalBlocked, config.wallSupportedLaneMotion, !externalPriorApplied, wallProbe == nil,
                      slide.contact.obstacle == .wall, slide.contact.approach == .headOn,
                      let tangent = slide.contact.tangent, let intended = wallAnchorCourse,
                      let q = w.supportedWallLaneStep(from: c, reportedAt: lastTrackedPosition ?? c,
                                                     intended: intended, tangent: tangent, dist: dist,
                                                     strides: wallLaneStrides, minMass: wallLaneMinMass),
                      field.contains(q) {
                lastWallMotion?.lateralAttempted = true
                committed = q
            } else {
                if clear { committed = p }
                wallAnchorBlockedThisStep = nearStopped || !clear
                localGrazingBlock = slide.contact.approach == .grazing
                if wallAnchorBlockedThisStep,
                   config.wallCornerRecovery || config.wallFlankProposals || config.wallCornerPassMotion,
                   slide.contact.obstacle == .wall,
                   slide.contact.approach == .headOn, let tangent = slide.contact.tangent,
                   let intended = wallAnchorCourse {
                    wallHeadOnThisStep = (intended * (1 / intended.length), tangent)
                }
            }
        } else {
            committed = p
        }
        // The published point barely moved this step (pinned by a wall): look for a doorway along the wall. Use all particles' PDR intent direction; particles near the anchor may already be gone.
        // Sliding along the wall is not progress: only count distance along the PDR intent direction
        let forwardCm = intendedCourse.length >= 1
            ? ((committed ?? c) - c).dot(intendedCourse * (1 / intendedCourse.length)) : dist
        if config.wallDoorSeek, !externalPriorApplied, forwardCm < 0.35 * dist,
           let q = doorSeekTarget(w, from: c, course: intendedCourse) {
            lastWallMotion?.lateralAttempted = true
            wallObstructedThisStep = true
            // Particles pinned under the same wall share the same along-wall error: shift them together to the door (the path must be clear), leaving other particles alone
            let offset = q - c
            for i in xs.indices {
                let p = Point2(xs[i], ys[i])
                guard p.distance(to: c) <= 150, w.wallMotionIsClear(from: p, to: p + offset),
                      !w.wallMotionIsClear(from: p, to: p + intendedCourse * (100 / intendedCourse.length)) else { continue }
                xs[i] = p.x + offset.x
                ys[i] = p.y + offset.y
            }
            reanchorAfterWallStall(at: q, reason: .wallStallReanchor)
            doorSeekFired = true
            return
        } else if forwardCm >= 0.35 * dist {
            doorSeekStreak = 0
        }
        lastWallMotion?.belowGlobalRetryGate = localGrazingBlock && wallBlockedShare < 0.9
        if !externalPriorApplied {
            updateWallStall(blockedShare: wallBlockedShare, dist: dist, tangentRetry: true,
                            localGrazingBlock: localGrazingBlock)
        }
    }

    private func updateReportedWallStall(_ w: WalkableMap, position: Point2, dist: Double) -> Bool {
        let start = reportedStallStart ?? lastTrackedPosition ?? position
        if positionChange != nil { cornerPass = nil }
        if positionChange != nil || position.distance(to: start) >= 30
            || (!wallObstructedThisStep && wallProbe == nil) {
            clearReportedWallStall()
            return false
        }
        reportedStallStart = start
        reportedStallCm += dist
        if let probe = wallProbe {
            // Give magnetic recovery another 1.5 m of walking (wallProbeLimitCm) before the lost path.
            return pathSinceResetCm - probe.startedAtCm >= Self.wallProbeLimitCm
        }
        if let hit = wallHeadOnThisStep {
            // Use the anchor-local map-frame course; raw compass-free PDR is not map-aligned.
            if let first = reportedHeadOnCourse, first.dot(hit.course) >= cos(Double.pi / 6) {
                reportedHeadOnCm += dist
                reportedHeadOnUpdates += 1
            } else {
                reportedHeadOnCourse = hit.course
                reportedHeadOnCm = dist
                reportedHeadOnUpdates = 1
            }
        } else {
            reportedHeadOnCourse = nil
            reportedHeadOnCm = 0
            reportedHeadOnUpdates = 0
        }
        if config.wallCornerPassMotion, !triedCornerPass, cornerPass == nil, reportedStallCm < 150,
           reportedHeadOnCm >= 50, reportedHeadOnUpdates >= 2,
           let hit = wallHeadOnThisStep, let c = committed, let room = w.rooms?.roomIndex(at: c) {
            triedCornerPass = true
            if let launch = wallCornerLaunch(w, from: c, reportedAt: position, tangent: hit.tangent,
                                             forward: hit.course * 150) {
                let offset = launch - c
                cornerPass = WallCornerPass(origin: c, launch: launch, side: offset * (1 / offset.length),
                                            course: hit.course, room: room,
                                            expiresAtCm: pathSinceResetCm + Self.wallProbeRadiusCm)
            }
        }
        if reportedStallCm >= 150, let c = committed, field.contains(c), w.isWalkable(c) {
            if config.wallCornerRecovery, reportedHeadOnCm >= 150, reportedHeadOnUpdates >= 2, let hit = wallHeadOnThisStep {
                let forward = hit.course * 150
                // Reanchor along the wall face, not through the corner.
                // The next PDR updates (not this correction) advance along the clear lane.
                if let launch = wallCornerLaunch(w, from: c, reportedAt: position,
                                                tangent: hit.tangent, forward: forward) {
                    reanchorAfterWallStall(at: launch, reason: .wallStallSidestep)
                    seedWallProbe(w, at: launch, forward: forward)
                    return false
                }
            }
            seedWallProbe(w, at: c)
        }
        return false
    }

    private func wallCornerLaunch(_ w: WalkableMap, from c: Point2, reportedAt position: Point2,
                                  tangent: Point2, forward: Point2) -> Point2? {
        guard let rooms = w.rooms, rooms.hasExplicitUnits, let room = rooms.roomIndex(at: c),
              rooms.roomIndex(at: position) == room,
              !wallMotionIsClear(w, from: c, to: c + forward) else { return nil }
        let radius = Self.wallProbeRadiusCm
        let count = Int(ceil(radius / (w.cellCm * 0.5)))
        var unique: Point2?
        for sign in [-1.0, 1.0] {
            for i in 1...count {
                let q = c + tangent * (sign * min(radius, Double(i) * w.cellCm * 0.5))
                let next = q + forward
                guard q.distance(to: position) <= radius + 1e-6, rooms.roomIndex(at: q) == room,
                      rooms.roomIndex(at: next) == room,
                      wallMotionIsClear(w, from: c, to: q),
                      wallMotionIsClear(w, from: position, to: q),
                      wallMotionIsClear(w, from: q, to: next) else { continue }
                if unique != nil { return nil }   // Don't guess at an ambiguous two-sided detour.
                unique = q
                break
            }
        }
        return unique
    }

    // A clear launch for the anchor isn't necessarily clear for a particle a few
    // cells away. Validate its own two legs; only spend this tick on the first leg.
    private func cornerPassStep(_ pass: WallCornerPass, in w: WalkableMap, from p: Point2,
                                intended: Point2, budget: Double) -> Point2? {
        let length = intended.length
        let offset = (pass.launch - p).dot(pass.side)
        guard budget > 0, length >= 1, offset > 0, offset <= Self.wallProbeRadiusCm + 1e-6,
              p.distance(to: pass.origin) <= Self.wallProbeRadiusCm + 1e-6,
              intended.dot(pass.course) >= cos(Double.pi / 6) * length,
              let rooms = w.rooms, rooms.roomIndex(at: p) == pass.room else { return nil }
        let lane = p + pass.side * offset
        let ahead = lane + intended * (150 / length)
        let step = p + pass.side * min(offset, length, budget)
        guard rooms.roomIndex(at: lane) == pass.room, rooms.roomIndex(at: ahead) == pass.room,
              rooms.roomIndex(at: step) == pass.room,
              wallMotionIsClear(w, from: pass.origin, to: p),
              wallMotionIsClear(w, from: p, to: step),
              wallMotionIsClear(w, from: p, to: lane),
              wallMotionIsClear(w, from: lane, to: ahead) else { return nil }
        return step
    }

    private func seedWallProbe(_ w: WalkableMap, at c: Point2, forward: Point2? = nil) {
        cornerPass = nil
        let radius = Self.wallProbeRadiusCm
        let order = logw.indices.sorted { logw[$0] == logw[$1] ? $0 < $1 : logw[$0] > logw[$1] }
        let count = max(1, xs.count / 5)
        let survivors = order.dropLast(count)
        let maxWeight = logw[order[0]]
        var home: [Int] = [], other: [Int] = []
        var homeMass = 0.0, otherMass = 0.0
        var alternate: Point2?
        for i in survivors {
            let p = Point2(xs[i], ys[i])
            guard p.distance(to: c) <= radius, w.isWalkable(p) else { continue }
            let weight = exp(logw[i] - maxWeight)
            if w.wallMotionIsClear(from: c, to: p) {
                home.append(i)
                homeMass += weight
            } else if forward == nil {
                if alternate == nil {
                    let contact = w.wallMotionContact(from: c, toward: p, intended: p - c)
                    guard contact.obstacle == .wall, contact.tangent != nil else { continue }
                    alternate = p
                }
                if let a = alternate, w.wallMotionIsClear(from: a, to: p) {
                    other.append(i)
                    otherMass += weight
                }
            }
        }
        // Do not create an opposite-side hypothesis from a wall alone: the
        // surviving local posterior must genuinely support both sides.
        let countSupport = min(home.count, other.count) >= max(2, count / 2)
            && Double(min(home.count, other.count)) >= 0.2 * Double(home.count + other.count)
        if !countSupport && min(homeMass, otherMass) < 0.12 * (homeMass + otherMass) { alternate = nil }
        for i in order.suffix(count) { logw[i] = -.infinity }
        normalize()
        let seedShare = Double(count) / Double(xs.count)
        let spread = forward == nil ? radius : min(radius, w.cellCm * 0.5)
        for i in survivors { logw[i] += log1p(-seedShare) }
        for (sample, i) in order.suffix(count).enumerated() {
            let toOther = alternate != nil && sample.isMultiple(of: 2)
            let base = toOther ? (alternate ?? c) : c
            let pool = toOther ? other : home
            let donors = pool.isEmpty ? Array(survivors.prefix(1)) : Array(pool.prefix(16))
            let donor = donors[min(Int(rng.uniform() * Double(donors.count)), donors.count - 1)]
            var point = base
            for _ in 0..<12 {
                let angle = 2 * Double.pi * rng.uniform()
                let p = c + Point2(cos(angle), sin(angle)) * (spread * rng.uniform().squareRoot())
                guard wallMotionIsClear(w, from: base, to: p),
                      forward.map({ wallMotionIsClear(w, from: p, to: p + $0) }) ?? true,
                      !toOther || !w.wallMotionIsClear(from: c, to: p) else { continue }
                point = p
                break
            }
            xs[i] = point.x; ys[i] = point.y
            bias[i] = bias[donor]; scale[i] = scale[donor]
            if i < walkingOffsets.count { walkingOffsets[i] = walkingOffsets[donor] }
            logw[i] = -log(Double(xs.count))
            forgetWallProbeHistory(at: i)
        }
        stepPublication?.comparedBest = nil // Probe seeding changed the posterior after the cluster comparison.
        wallProbe = WallProbe(startedAtCm: pathSinceResetCm, origin: c, alternate: alternate)
        lowStreak = 0
    }

    private func forgetWallProbeHistory(at i: Int) {
        forgetResidual(at: i)
        if i < ema0.count { ema0[i] = .nan; ema1[i] = .nan; ema2[i] = .nan }
        if i < off0.count { off0[i] = .nan; off1[i] = .nan; off2[i] = .nan }
    }

    // Use the change in *magnetic* evidence on each side, not the weight increase
    // from an opposite-side particle merely avoiding a motion collision.
    private func wallProbeMagneticChoice(_ scores: [Double?], multiplier: Double) -> Point2? {
        guard magneticWindowHasFreshEvidence, var probe = wallProbe, let alternate = probe.alternate,
              let w = activeWallMotionMap, let c = committed, !externalPriorApplied else { return nil }
        var groups: [[Int]] = [[], []]
        for i in xs.indices where scores[i]?.isFinite == true && logw[i].isFinite {
            let p = Point2(xs[i], ys[i])
            guard p.distance(to: probe.origin) <= Self.wallProbeRadiusCm,
                  p.distance(to: lastTrackedPosition ?? c) <= Self.wallProbeRadiusCm else { continue }
            if w.wallMotionIsClear(from: c, to: p) {
                groups[0].append(i)
            } else if w.wallMotionIsClear(from: alternate, to: p) {
                groups[1].append(i)
            }
        }
        func evidence(_ indices: [Int], useScore: Bool) -> (mass: Double, peak: Int)? {
            func value(_ i: Int) -> Double { logw[i] + (useScore ? multiplier * (scores[i] ?? 0) : 0) }
            guard let peak = indices.max(by: { value($0) < value($1) }) else { return nil }
            let top = value(peak)
            return (top + log(indices.reduce(0.0) { $0 + exp(value($1) - top) }), peak)
        }
        guard let homeBefore = evidence(groups[0], useScore: false),
              let otherBefore = evidence(groups[1], useScore: false),
              let homeAfter = evidence(groups[0], useScore: true),
              let otherAfter = evidence(groups[1], useScore: true),
              (otherAfter.mass - otherBefore.mass) - (homeAfter.mass - homeBefore.mass) >= log(2),
              otherAfter.mass - homeAfter.mass >= log(2) else {
            wallProbe?.magneticWins = 0
            return nil
        }
        probe.magneticWins += 1
        wallProbe = probe
        guard probe.magneticWins >= 2, !stationaryFrozen else { return nil }
        return Point2(xs[otherAfter.peak], ys[otherAfter.peak])
    }

    private var tryingWallLocally: Bool {
        config.wallStallRecovery && !externalPriorApplied && !wallRetryExhausted
            && (wallBlockedCm > 0 || wallRetryRemainingCm > 0)
    }

    private func clearWallStall() {
        cornerPass = nil
        clearReportedWallStall()
        clearWallRetry()
    }

    private func clearReportedWallStall() {
        reportedStallStart = nil
        reportedStallCm = 0
        reportedHeadOnCourse = nil
        reportedHeadOnCm = 0
        reportedHeadOnUpdates = 0
        triedWallFlanks = false
        triedCornerPass = false
        wallProbe = nil
    }

    private func clearWallRetry() {
        wallBlockedCm = 0
        wallBlockedUpdates = 0
        wallRetryRemainingCm = 0
        wallRetryMotion = .zero
        wallRetryExhausted = false
        wallClearCm = 0
    }

    private func updateWallStall(blockedShare: Double, dist: Double, tangentRetry: Bool,
                                 localGrazingBlock: Bool = false) {
        let blocked = blockedShare >= 0.9 || localGrazingBlock
        if wallRetryRemainingCm > 0 {
            wallRetryRemainingCm = max(0, wallRetryRemainingCm - dist)
            wallRetryMotion = wallRetryMotion + meanMotion
            if !blocked && wallRetryMotion.length >= 75 {
                clearWallRetry()
            } else if wallRetryRemainingCm == 0 {
                // Local retry did not recover: allow the background global search to compete on new observations, without directly moving the particles being reported.
                wallRetryExhausted = true
            }
        } else if wallRetryExhausted {
            // Only one local retry per wall contact; re-arm only after really walking again.
            wallClearCm = !blocked && meanMotion.length >= 0.35 * dist ? wallClearCm + dist : 0
            if wallClearCm >= 100 { clearWallRetry() }
        } else {
            wallBlockedCm = blocked ? wallBlockedCm + dist : 0
            wallBlockedUpdates = blocked ? wallBlockedUpdates + 1 : 0
            if tangentRetry {
                guard wallBlockedUpdates >= 2, wallBlockedCm >= 50 else { return }
                // Next tick only blocked particles with a trustworthy tangent try a same-side sidestep; a head-on wall hit is not turned into a random about-face.
            } else {
                guard wallBlockedCm >= 100 else { return }
                // #98: only respread motion parameters; position, weights and the match history at the current position stay.
                for i in xs.indices {
                    bias[i] = (rng.uniform() * 2 - 1) * Double.pi
                    scale[i] = min(max(1 + rng.normal() * config.initialScaleSigma, config.scaleRange.lowerBound),
                                   config.scaleRange.upperBound)
                }
            }
            wallRetryRemainingCm = 250
            wallRetryMotion = .zero
            lowStreak = 0
        }
    }

    /// Room graph when room constraints are on and the walkable area carries one
    private var roomGraph: RoomGraph? { config.roomConstraints ? walkable?.rooms : nil }

    private func drawWalkingOffset() -> WalkingDraw {
        WalkingDraw(quantile: rng.uniform(), priorNormal: rng.normal(), turnNormal: rng.normal())
    }

    private func updateWalkingOffsets(_ motion: WalkingDirectionMotion) {
        if walkingOffsets.count != xs.count || (walkingOffsetStep.map { motion.stepCount < $0 } ?? false) {
            walkingOffsets = xs.map { _ in drawWalkingOffset() }
        } else if motion.sigmaRad > 0, motion.stepCount != walkingOffsetStep {
            for i in walkingOffsets.indices {
                walkingOffsets[i].turnNormal = 0.6 * walkingOffsets[i].turnNormal + 0.8 * rng.normal()
            }
        }
        walkingOffsetStep = motion.stepCount
    }

    private func predict(delta: Point2, dist: Double, walkingDirection: WalkingDirectionMotion?) {
        let stepStartCm = pathSinceResetCm
        pathSinceResetCm += dist
        if !hasConverged { searchPathCm += dist }
        if lostSuppressRemainingCm > 0 { lostSuppressRemainingCm = max(0, lostSuppressRemainingCm - dist) }
        var mx = 0.0, my = 0.0, mw = 0.0
        let distM = dist / 100
        let frac = hasConverged ? (config.convergedPositionNoiseFraction ?? config.positionNoiseFraction) : config.positionNoiseFraction
        let posSigma = frac * dist + config.positionNoiseFloorCm
        let biasWalk = config.headingBiasWalkDegPerM * Double.pi / 180 * distM.squareRoot()
        let scaleWalk = config.scaleWalkPerM * distM.squareRoot()
        let hs = config.corridorHeadingSigmaDeg * Double.pi / 180
        let walkSigma = walkingDirection?.sigmaRad ?? 0
        let walkPrior = walkingDirection?.prior
        let hasWalkUncertainty = walkSigma > 0 || walkPrior != nil
        if hasWalkUncertainty, let motion = walkingDirection {
            updateWalkingOffsets(motion)
        } else if walkingOffsetStep != nil {
            walkingOffsets.removeAll()
            walkingOffsetStep = nil
        }
        let confidentDirection = walkSigma <= FusionMath.radians(35) && walkPrior == nil
        let useHeading = confidentDirection && config.corridorHeadingWeight > 0 && dist >= 10
        let corridor = coastDistanceCm == nil && config.trackingOdometry != .vio ? corridorHeadingMap : nil
        let useCorridor = confidentDirection && corridor != nil && straightHeadingMotion.observe(delta, distance: dist)
        if corridor == nil || !confidentDirection { straightHeadingMotion = StraightHeadingMotion() }
        let rawAngle = useCorridor ? atan2(delta.y, delta.x) : 0
        let wallMotion = activeWallMotionMap
        let monitorWall = (config.wallStallRecovery || wallMotion != nil) && hasConverged && !externalPriorApplied && walkable != nil
            && coastDistanceCm == nil
        let weighGeometry = monitorWall || wallMotion != nil
        var clearance: WallClearancePrior?
        if config.wallClearancePrior, monitorWall, let w = wallMotion, w.rooms?.hasExplicitUnits == true {
            if cachedWallClearance == nil { cachedWallClearance = WallClearancePrior(w) }
            clearance = cachedWallClearance
        }
        let priorMax = weighGeometry ? (logw.max() ?? 0) : 0
        var priorMass = 0.0, blockedMass = 0.0, obstructedMass = 0.0
        let countWallHits = captureWallHits
        var wallHits = 0
        var courseSum = Point2.zero, courseMass = 0.0
        var allCourseSum = Point2.zero, allCourseMass = 0.0
        var diagnostic = countWallHits && wallMotion != nil ? WallMotionDiagnostic() : nil
        var diagnosticPrior = -1.0
        let anchor = wallMotion == nil ? nil : committed
        let pass = cornerPass.flatMap { candidate -> WallCornerPass? in
            guard config.wallCornerPassMotion, monitorWall, wallProbe == nil, let anchor,
                  anchor.distance(to: candidate.origin) <= Self.wallProbeRadiusCm + 1e-6,
                  wallMotion?.rooms?.roomIndex(at: anchor) == candidate.room else { return nil }
            return candidate
        }
        var usedCornerPass = false
        let collectWallLanes = config.wallSupportedLaneMotion && monitorWall && wallProbe == nil
            && wallMotion?.rooms?.hasExplicitUnits == true && anchor != nil
        wallLaneStrides.removeAll(keepingCapacity: true)
        // The report has failed to advance for a step. Only retry particles which
        // now hit a wall head-on again, with a course consistent with that contact.
        let flankCourse = config.wallFlankProposals && monitorWall && wallMotion != nil && wallProbe == nil
            && reportedHeadOnCm >= 50 && !triedWallFlanks ? reportedHeadOnCourse : nil
        for i in 0..<xs.count {
            let prior = weighGeometry ? exp(logw[i] - priorMax) : 0
            var blocked = false
            var hitGeometry = false
            bias[i] += rng.normal() * biasWalk
            scale[i] = min(max(scale[i] + rng.normal() * scaleWalk, config.scaleRange.lowerBound), config.scaleRange.upperBound)
            let old = Point2(xs[i], ys[i])
            // WalkingDirection uses atan2(dx,dy); Particle xy rotation has the opposite sign.
            var walkRotation = 0.0
            if hasWalkUncertainty {
                let draw = walkingOffsets[i]
                walkRotation = -(draw.turnNormal * walkSigma
                                 + (walkPrior?.residual(quantile: draw.quantile, normal: draw.priorNormal) ?? 0))
            }
            if useCorridor, let corridor, let w = walkable, let rooms = w.rooms,
               let axis = corridor.axis(at: old, rooms: rooms) {
                // PF bias rotates the xy vector counterclockwise, so add (axis − course).
                let error = CorridorHeadingMap.axisDifference(axis - rawAngle - bias[i])
                if abs(error) <= .pi / 4 {
                    let change = error * min(0.55 * distM, 0.30)
                    let angle = rawAngle + bias[i] + walkRotation + change
                    let end = old + Point2(cos(angle), sin(angle)) * (dist * scale[i])
                    if let endAxis = corridor.axis(at: end, rooms: rooms),
                       abs(CorridorHeadingMap.axisDifference(endAxis - axis)) < 10 * .pi / 180,
                       field.contains(end), w.isSegmentClear(from: old, to: end),
                       !rooms.crossesWithoutDoor(from: old, to: end) {
                        bias[i] += change
                    }
                }
            }
            let angle = bias[i] + walkRotation
            let c = cos(angle), s = sin(angle)
            let dx = (delta.x * c - delta.y * s) * scale[i]
            let dy = (delta.x * s + delta.y * c) * scale[i]
            let anchorDistance = anchor.map { old.distance(to: $0) } ?? .infinity
            let nearAnchor = anchorDistance <= 150
            let intended = Point2(dx, dy)
            let courseWeight = exp(logw[i])
            allCourseSum = allCourseSum + intended * courseWeight
            allCourseMass += courseWeight
            if nearAnchor {
                courseSum = courseSum + intended * prior
                courseMass += prior
            }
            var nx = old.x + dx + rng.normal() * posSigma
            var ny = old.y + dy + rng.normal() * posSigma
            let hitBounds = nx < 0 || nx > field.widthCm || ny < 0 || ny > field.heightCm
            if hitBounds {
                nx = min(max(nx, 0), field.widthCm)
                ny = min(max(ny, 0), field.heightCm)
                logw[i] -= 2           // hit a wall: penalty
            }
            var np = Point2(nx, ny)
            var flankPoint: Point2?
            if let w = wallMotion {
                if hitBounds || !w.wallMotionIsClear(from: old, to: np) {
                    hitGeometry = true
                    let jitter = min(3, max(-3, (np - old - intended).cross(intended) / max(intended.length, 1)))
                    let shift = monitorWall && wallRetryRemainingCm > 0 ? 50 + 50 * rng.uniform() : nil
                    let slide = w.wallMotionSlide(from: old, toward: np, intended: intended,
                                                 jitterCm: jitter, retryShiftCm: shift)
                    if countWallHits, nearAnchor {
                        diagnostic?.recordAttempts(slide)
                        if prior > diagnosticPrior {
                            diagnostic?.contact = slide.contact
                            diagnosticPrior = prior
                        }
                    }
                    if let p = slide.point, field.contains(p) {
                        np = p
                        logw[i] += config.wallSlidePenalty
                    } else {
                        let roomCrossing = roomGraph?.crossesWithoutDoor(from: old, to: np) ?? false
                        np = old
                        blocked = true
                        logw[i] += config.blockedPenalty + (roomCrossing ? config.roomCrossingPenalty : 0)
                        // At the wall end two faces can be equally close. The
                        // certified lane, not a newly guessed normal, supplies the side.
                        if let pass, !hitBounds, nearAnchor, slide.contact.obstacle == .wall,
                           slide.contact.approach != .grazing,
                           let q = cornerPassStep(pass, in: w, from: old, intended: intended,
                                                  budget: min(dist, pass.expiresAtCm - stepStartCm)) {
                            // Still score the collision. An unobstructed hypothesis should
                            // not lose to this detour just because the map affords one.
                            np = q
                            blocked = false
                            usedCornerPass = true
                            if countWallHits { diagnostic?.lateralAttempted = true }
                        } else if let course = flankCourse, i.isMultiple(of: 5), !hitBounds, nearAnchor,
                           slide.contact.obstacle == .wall, slide.contact.approach == .headOn,
                           let tangent = slide.contact.tangent, let anchor,
                           intended.dot(course) >= cos(Double.pi / 6) * intended.length {
                            triedWallFlanks = true
                            if countWallHits { diagnostic?.lateralAttempted = true }
                            if let proposal = w.wallFlankProposal(from: old, anchor: anchor, tangent: tangent,
                                                                  intended: intended, sample: i / 5),
                               field.contains(proposal.point) {
                                flankPoint = proposal.point
                                bias[i] += proposal.turn
                                forgetWallProbeHistory(at: i)
                            }
                        }
                    }
                }
            } else if let w = walkable {
                if !w.isWalkable(np) || !w.isSegmentClear(from: old, to: np) {
                    hitGeometry = true
                    // Wall slide: when the whole step cannot get through, try x only, then y only (people walk along walls / shop fronts; the dead-reckoned direction is a little off)
                    let slide = config.wallSlide
                        ? [Point2(np.x, old.y), Point2(old.x, np.y)].first { $0 != old && w.isWalkable($0) && w.isSegmentClear(from: old, to: $0) }
                        : nil
                    if let sp = slide, !(roomGraph?.crossesWithoutDoor(from: old, to: sp) ?? false) {
                        np = sp
                        logw[i] += config.wallSlidePenalty
                    } else {
                        np = old                      // cannot pass through shelves: stay put with a penalty
                        blocked = true
                        logw[i] += config.blockedPenalty
                    }
                } else if let g = roomGraph, g.crossesWithoutDoor(from: old, to: np) {
                    hitGeometry = true
                    np = old                          // changing rooms without a door: counts as crossing a wall, stay put with an extra penalty
                    blocked = true
                    logw[i] += config.blockedPenalty + config.roomCrossingPenalty
                } else if useHeading, let ax = w.axisAngle(at: np) {
                    // Angle between walking direction and aisle axis (mod π: both directions along the axis are fine)
                    let walk = atan2(dy, dx)
                    var d = abs(walk - ax).truncatingRemainder(dividingBy: Double.pi)
                    d = min(d, Double.pi - d)
                    logw[i] -= config.corridorHeadingWeight * 0.5 * (d / hs) * (d / hs)
                }
            }
            if weighGeometry {
                priorMass += prior
                if blocked || (hitBounds && (np - old).length < 0.1 * dist) { blockedMass += prior }
                if hitBounds || hitGeometry { obstructedMass += prior }
            }
            if countWallHits && (hitBounds || hitGeometry) { wallHits += 1 }
            if collectWallLanes, anchorDistance <= Self.wallProbeRadiusCm, !hitBounds, !hitGeometry, prior > 0 {
                wallLaneStrides.append(WallLaneStride(origin: old, motion: np - old, mass: prior))
            }
            if let prior = clearance, np != old {
                // Use intended PDR, not the direction of proposal jitter or a collision slide.
                logw[i] += prior.logChange(from: old, to: np, along: config.courseGatedWallClearance ? intended : nil)
            }
            let w = exp(logw[i])
            mx += (np.x - old.x) * w; my += (np.y - old.y) * w; mw += w
            // The sideways offset is a pose hypothesis, not measured PDR. Keep the
            // blocked-step penalty and zero motion above; ordinary PF updates select it.
            let posterior = flankPoint ?? np
            xs[i] = posterior.x
            ys[i] = posterior.y
        }
        meanMotion = mw > 0 ? Point2(mx / mw, my / mw) : delta
        if !usedCornerPass || pathSinceResetCm >= (pass?.expiresAtCm ?? 0) { cornerPass = nil }
        let course = courseMass > 0 ? courseSum * (1 / courseMass) : .zero
        wallAnchorCourse = course.length >= 0.5 * dist ? course : nil
        intendedCourse = allCourseMass > 0 ? allCourseSum * (1 / allCourseMass) : .zero
        // Votes and denominators all use pre-collision weights: a lone survivor
        // must not win just because the hypotheses that hit a wall were penalized.
        wallLaneMinMass = max(0.25 * courseMass, 0.10 * priorMass)
        wallBlockedShare = priorMass > 0 ? blockedMass / priorMass : 0
        lastWallMotion = diagnostic
        if countWallHits, !xs.isEmpty { lastWallHits = (wallHits, xs.count) }
        if priorMass > 0 {
            wallObstructedThisStep = obstructedMass >= 0.5 * priorMass
            if monitorWall && wallMotion == nil {
                updateWallStall(blockedShare: wallBlockedShare, dist: dist, tangentRetry: false)
            }
        }
    }

    // MARK: Observation update

    private func update(feature f: MagneticFeature, trust: Double = 1) {
        if let parameters = config.correlatedLikelihood {
            updateCorrelated(f, trust: trust, parameters: parameters)
            return
        }
        let nu = 4.0
        let w = config.featureWeights
        let floor2 = config.observationSigmaFloorUT * config.observationSigmaFloorUT
        func t(_ d2: Double) -> Double { -(nu + 1) / 2 * log(1 + d2 / nu) }

        // Particles without map data:
        // - before convergence (cold start), heavily penalized so we do not lock onto unsurveyed places;
        // - after convergence neither rewarded nor penalized (given the mean likelihood of particles with data); otherwise one data hole on the way would "chase" the whole cloud back to other places with data
        var lls = [Double?](repeating: nil, count: xs.count)
        var sumLL = 0.0, sumW = 0.0
        let a = 1 / max(config.offsetWindowUpdates, 1)
        let poTemp = particleOffsetTemperatureInUse
        if (poTemp != nil) != particleOffsetWasActive {
            // The switch changed (steps ↔ visual odometry): particle offsets are estimated from scratch; when turned off, the old offset estimate (offsetEst) stays and undulation averages restart
            off0 = [Double](repeating: .nan, count: xs.count); off1 = off0; off2 = off0
            offP = nil
            if poTemp == nil {
                ema0 = off0; ema1 = off0; ema2 = off0
                obsEma = nil
                offsetResiduals.removeAll()
            }
            particleOffsetWasActive = poTemp != nil
        }
        let usesEma = (config.offsetInvariant || config.hybridOffset) && poTemp == nil
        // Average of readings along the path (raw readings)
        if usesEma {
            if let o = obsEma { obsEma = (o.0 + a * (f.total - o.0), o.1 + a * (f.vertical - o.1), o.2 + a * (f.horizontal - o.2)) }
            else { obsEma = (f.total, f.vertical, f.horizontal) }
        }
        // Mixed mode: not located / lost → search by undulation; just located → offset = reading mean − particles' map mean along the path (weighted); afterwards compare absolute values
        if config.hybridOffset && poTemp == nil {
            if !hasConverged {
                offsetEst = nil
                offsetResiduals.removeAll()
            } else if offsetEst == nil, config.offsetWarmupUpdates <= 0, let o = obsEma {
                var w0 = 0.0, s0 = 0.0, s1 = 0.0, s2 = 0.0
                let mx = logw.max() ?? 0
                for i in 0..<xs.count where !ema0[i].isNaN {
                    let wi = exp(logw[i] - mx); w0 += wi; s0 += wi * ema0[i]; s1 += wi * ema1[i]; s2 += wi * ema2[i]
                }
                if w0 > 0 { offsetEst = MagneticFeature(total: o.0 - s0 / w0, vertical: o.1 - s1 / w0, horizontal: o.2 - s2 / w0) }
            }
        }
        if config.adaptiveMagWeight { updateMagWeight(f) }
        // Carry mode just respread (heading offsets unknown again): still reporting a position, but evidence gets full "search" weight without the tracking discount,
        // otherwise a full-circle heading spread would take very long to resolve
        let reacquiring = lostSuppressRemainingCm > 0 && hasConverged && !coldStartGateActive
        let mw = config.adaptiveMagWeight ? magneticWeight : (hasConverged && !reacquiring ? config.convergedMagWeight : 1)
        let rel = config.hybridOffset ? offsetEst == nil : config.offsetInvariant
        let fAbs = offsetEst.map { f - $0 } ?? f
        let slack2 = config.offsetSlackUT * config.offsetSlackUT
        // While the cold-start convergence gates are active (searching by magnetics alone) a higher temperature can be used: neighbouring readings are highly correlated, treating them as independent is overconfident,
        // and peak weight ratios would be mismeasured. Then discount by the residual correlation length (tracking profile; 0 = original behaviour)
        let baseTemp = coldStartGateActive && config.coldSearchTemperature > 0 ? config.coldSearchTemperature : config.likelihoodTemperature
        // The correlation-length discount is meant for stable tracking (map errors come in patches); right after a carry-mode respread we are choosing between hypotheses metres to tens of metres apart,
        // whose residuals differ a lot and are independent, so update with "search" strength, otherwise the cloud walking the wrong way would take tens of metres to die
        let corrFactor = reacquiring ? 1 : max(config.magneticCorrelationCm / max(config.updateDistanceCm, 1), 1)
        let temp = baseTemp * corrFactor
        if let poTemp {
            // Strength is set entirely by the temperature (calibration measures exactly "weight 1 / temperature"): no convergedMagWeight multiplier, but a profile-pinned weight (0 for the Wi-Fi cold-start profile) still applies
            let pw = config.adaptiveMagWeight || config.pinnedConvergedMagWeight != nil ? mw : 1
            particleOffsetLikelihoods(f, weight: pw * trust / poTemp, lls: &lls, sumLL: &sumLL, sumW: &sumW)
        } else {
            for i in 0..<xs.count {
                guard let m = field.sample(at: Point2(xs[i], ys[i])) else { continue }
                let v0 = m.sigma.total * m.sigma.total + floor2
                let v1 = m.sigma.vertical * m.sigma.vertical + floor2
                let v2 = m.sigma.horizontal * m.sigma.horizontal + floor2
                if usesEma {
                    // Particles accumulate the map mean along their own path; new particles (NaN) start at the current value
                    if ema0[i].isNaN { ema0[i] = m.mean.total; ema1[i] = m.mean.vertical; ema2[i] = m.mean.horizontal }
                    else {
                        ema0[i] += a * (m.mean.total - ema0[i]); ema1[i] += a * (m.mean.vertical - ema1[i]); ema2[i] += a * (m.mean.horizontal - ema2[i])
                    }
                }
                var ll: Double
                if rel, let o = obsEma {
                    let r0 = (f.total - o.0) - (m.mean.total - ema0[i])
                    let r1 = (f.vertical - o.1) - (m.mean.vertical - ema1[i])
                    let r2 = (f.horizontal - o.2) - (m.mean.horizontal - ema2[i])
                    ll = w.0 * t(r0 * r0 / v0) + w.1 * t(r1 * r1 / v1) + w.2 * t(r2 * r2 / v2)
                    if config.absoluteWeight > 0 {
                        let d0 = f.total - m.mean.total, d1 = f.vertical - m.mean.vertical, d2 = f.horizontal - m.mean.horizontal
                        ll += config.absoluteWeight * (w.0 * t(d0 * d0 / (v0 + slack2)) + w.1 * t(d1 * d1 / (v1 + slack2)) + w.2 * t(d2 * d2 / (v2 + slack2)))
                    }
                    ll *= mw * trust / temp
                } else {
                    let d0 = fAbs.total - m.mean.total, d1 = fAbs.vertical - m.mean.vertical, d2 = fAbs.horizontal - m.mean.horizontal
                    ll = mw * trust * (w.0 * t(d0 * d0 / v0) + w.1 * t(d1 * d1 / v1) + w.2 * t(d2 * d2 / v2)) / temp
                }
                lls[i] = ll
                let pw = exp(logw[i])
                sumLL += pw * ll
                sumW += pw
            }
        }
        var neutral = sumW > 0 ? sumLL / sumW : 0
        // Coverage gate: after convergence, discount magnetics by "weight share of particles with data"; when most sit on unsurveyed places, rely entirely on dead reckoning
        var gate = 1.0
        if config.coverageGatedMagWeight && hasConverged {
            var total = 0.0
            for v in logw { total += exp(v) }
            let share = total > 0 ? sumW / total : 0
            gate = min(max((share - 0.5) / 0.4, 0), 1)
            neutral *= gate
        }
        // During local recovery particles without data are not penalized either (given the mean, as after convergence): recovery is only nearby anyway
        // The no-data penalty stands in for one magnetic observation, so it is discounted by the same correlation length (otherwise it becomes corrFactor times heavier relative to softened magnetics).
        // Motion constraints such as walls / direction are not discounted: they are physical map constraints, not magnetic evidence
        let missing = (hasConverged || recoveringLocally) ? neutral : (missingDataPenaltyOverride ?? config.missingDataPenalty) / corrFactor
        applyMagneticScores(lls, multiplier: gate, missing: missing)
        // Mixed mode: after locating, track the offset slowly (reading − map value at the current position)
        if poTemp != nil {
            offsetEst = weightedParticleOffset()
        } else if coastDistanceCm == nil, config.hybridOffset, config.offsetWarmupUpdates > 0 {
            updateRobustOffset(f)
        } else if coastDistanceCm == nil, config.hybridOffset, let off = offsetEst, let c = committed ?? lastCenter, let m = field.sample(at: c) {
            let r = config.offsetTrackRate
            offsetEst = MagneticFeature(total: off.total + r * ((f.total - m.mean.total) - off.total),
                                        vertical: off.vertical + r * ((f.vertical - m.mean.vertical) - off.vertical),
                                        horizontal: off.horizontal + r * ((f.horizontal - m.mean.horizontal) - off.horizontal))
        }
        finishMagneticUpdate()
    }

    private func updateCorrelated(_ f: MagneticFeature, trust: Double,
                                  parameters: CorrelatedResidualModel.Parameters) {
        guard f.vertical.isFinite, f.horizontal.isFinite,
              let initialScore = parameters.expectedInitialLogDensity(trust: trust) else { return }
        predictResiduals(parameters)
        let poseWeight = config.temperCorrelatedTracking && config.trackingOdometry == .pdr
            && hasConverged && !lostSuppressed ? min(max(config.convergedMagWeight, 0), 1) : 1
        var scores = [Double?](repeating: nil, count: xs.count)
        var maxPrior = -Double.infinity, maxPosterior = -Double.infinity
        for i in xs.indices {
            guard let cell = field.sample(at: Point2(xs[i], ys[i])) else { continue }
            var pair = residuals[i]
            guard let v = pair.vertical.observe(residual: f.vertical - cell.mean.vertical,
                        cellSigmaUT: cell.sigma.vertical, parameters: parameters, trust: trust),
                  let h = pair.horizontal.observe(residual: f.horizontal - cell.mean.horizontal,
                        cellSigmaUT: cell.sigma.horizontal, parameters: parameters, trust: trust) else { continue }
            residuals[i] = pair
            let score = (v + h) * poseWeight
            scores[i] = score
            maxPrior = max(maxPrior, logw[i])
            maxPosterior = max(maxPosterior, logw[i] + score)
        }
        // A hole has no residual to condition on. Compare log densities on the same scale:
        // use the diffuse prior expectation in search and a neutral mapped score in tracking.
        let unmapped = (2 * initialScore) * poseWeight
        var missing = unmapped
        if maxPrior.isFinite && maxPosterior.isFinite && (hasConverged || recoveringLocally || missingDataPenaltyOverride != nil) {
            // Mean likelihood (not mean log likelihood) preserves the prior fraction of mass in holes.
            var prior = 0.0, posterior = 0.0
            for i in xs.indices {
                guard let score = scores[i] else { continue }
                prior += exp(logw[i] - maxPrior)
                posterior += exp(logw[i] + score - maxPosterior)
            }
            missing = (maxPosterior - maxPrior) + log(posterior / prior)
        }
        applyMagneticScores(scores, missing: missing, unmappedEvidence: unmapped)
        finishMagneticUpdate()
    }

    /// Compares E[L | reading, predicted position]. Motion constraints still change the relative prior weights, but cannot contribute gains or losses of total prior mass;
    /// the neutral score / penalty used for tracking without map data is not an observation either, and cannot give an advantage in the challenger comparison.
    private func applyMagneticScores(_ scores: [Double?], multiplier: Double = 1, missing: Double,
                                     unmappedEvidence: Double? = nil) {
        let wallReanchor = wallProbeMagneticChoice(scores, multiplier: multiplier)
        let priorMax = logw.max() ?? -.infinity
        var total = 0.0, mapped = 0.0
        var posteriorMax = -Double.infinity
        for i in xs.indices {
            let prior = priorMax.isFinite ? exp(logw[i] - priorMax) : 0
            total += prior
            if let score = scores[i] {
                mapped += prior
                logw[i] += multiplier * score
                posteriorMax = max(posteriorMax, logw[i])
            } else {
                logw[i] += missing
            }
        }
        lastMappedWeight = total > 0 ? mapped / total : 0
        lastLogEvidence = -.infinity
        if mapped > 0 && posteriorMax.isFinite {
            var posterior = 0.0
            for i in xs.indices where scores[i] != nil { posterior += exp(logw[i] - posteriorMax) }
            lastLogEvidence = (posteriorMax - priorMax) + log(posterior / mapped)
        } else if total > 0 && mapped == 0, let unmappedEvidence {
            // Report the correlated model's prior prediction, not a mapped observation.
            lastLogEvidence = unmappedEvidence
        }
        normalize()
        if let point = wallReanchor {
            reanchorAfterWallStall(at: point, reason: .wallStallReanchor)
        }
    }

    private var roomFollowStreak = 0
    private static let roomFollowReachSlackCm = 150.0
    private static let roomFollowFallbackMaxCm = 500.0
    private var doorSeekStreak = 0
    private var doorSeekFired = false
    private var intendedCourse = Point2.zero
    private static let doorSeekRadiusCm = 250.0

    /// See `MagneticConfig.wallDoorSeek`. Returns the point in front of the gap; nil when unsure (gaps on both sides with no particle preference, or no gap on the side the particles favour).
    private func doorSeekTarget(_ w: WalkableMap, from c: Point2, course: Point2) -> Point2? {
        guard course.length >= 1 else { doorSeekStreak = 0; return nil }
        let contact = w.wallMotionContact(from: c, toward: c + course * (100 / course.length), intended: course)
        let detourable = contact.obstacle == .wall || (config.furnitureDetour && contact.obstacle == .furniture)
        guard detourable, let tangent = contact.tangent else { doorSeekStreak = 0; return nil }
        let u = course * (1 / course.length)
        var inward = Point2(-tangent.y, tangent.x)
        if inward.dot(u) < 0 { inward = inward * -1 }
        // The component turning into the wall must be large enough (≥ 30°); grazing the wall is left to wall sliding
        guard inward.dot(u) >= 0.5 else { doorSeekStreak = 0; return nil }
        doorSeekStreak += 1
        guard doorSeekStreak >= 1 else { return nil }
        let radius = Self.doorSeekRadiusCm
        let stepCm = w.cellCm * 0.5
        var found: [Double: Point2] = [:]
        for sign in [-1.0, 1.0] {
            var d = stepCm
            while d <= radius + 1e-6 {
                let q = c + tangent * (sign * d)
                if !wallMotionIsClear(w, from: c, to: q) { break }   // cannot get along the wall (corner / furniture): stop searching this way
                if field.contains(q), wallMotionIsClear(w, from: q, to: q + inward * 120) { found[sign] = q; break }
                d += stepCm
            }
        }
        guard !found.isEmpty else { return nil }
        // Which side of the wall (along it) the particles are on
        let mx = logw.max() ?? 0
        var side: [Double: Double] = [-1: 0, 1: 0]
        var total = 0.0
        for i in xs.indices {
            let d = Point2(xs[i], ys[i]) - c
            guard d.length <= 2 * radius else { continue }
            let wt = exp(logw[i] - mx)
            total += wt
            let s = d.dot(tangent)
            if abs(s) >= stepCm { side[s > 0 ? 1 : -1, default: 0] += wt }
        }
        guard total > 0 else { return nil }
        let pick = found.keys.max { (side[$0] ?? 0) < (side[$1] ?? 0) }!
        let share = (side[pick] ?? 0) / total
        // Gap on only one side: go unless particles are clearly on the other side; gaps on both: particles must clearly favour one side
        let need = found.count == 1 ? 0.35 : 0.6
        guard share >= need else { return nil }
        doorSeekStreak = 0
        return found[pick]
    }

    /// The room of the published point has almost no particles left (≤ 15%), while an adjacent room (connected by a door or wall-less boundary) holds ≥ 80% of the weight, twice in a row:
    /// the person has entered the next room and the published point is held back by the wall. Only moves between adjacent rooms; no global relocalization.
    private func roomFollowIfPosteriorLeft(dist: Double) -> Bool {
        guard config.roomFollowReanchor, hasConverged, dist > 0, coastDistanceCm == nil,
              let w = activeWallMotionMap, let g = w.rooms, g.hasExplicitUnits,
              let c = committed, let home = g.roomIndex(at: c) else { roomFollowStreak = 0; return false }
        let m = roomMasses(in: g)
        guard let top = m.indices.max(by: { m[$0] < m[$1] }), top != home, m[top] >= 0.8, m[home] <= 0.15,
              g.neighbours(ofRoom: home).contains(top) else { roomFollowStreak = 0; return false }
        roomFollowStreak += 1
        guard roomFollowStreak >= 2 else { return false }
        let mx = logw.max() ?? 0
        // The landing point uses only particles reachable within "distance walked since the published point got stuck": particles in the next room may be spread over several metres,
        // and a whole-room mean would overshoot. With none reachable, fall back to the whole-room mean, but do not follow beyond 5 m from the published point:
        // that is another distant cloud, not the room just entered.
        let reach = reportedStallCm + dist + Self.roomFollowReachSlackCm
        func centre(within r: Double?) -> (target: Point2, best: Point2?)? {
            var sw = 0.0, sx = 0.0, sy = 0.0
            var best: (w: Double, p: Point2)?
            for i in xs.indices {
                let p = Point2(xs[i], ys[i])
                guard g.roomIndex(at: p) == top, r.map({ p.distance(to: c) <= $0 }) ?? true else { continue }
                let wt = exp(logw[i] - mx)
                sw += wt; sx += wt * p.x; sy += wt * p.y
                if w.isWalkable(p), best.map({ wt > $0.w }) ?? true { best = (wt, p) }
            }
            return sw > 0 ? (Point2(sx / sw, sy / sw), best?.p) : nil
        }
        guard let near = config.roomFollowNearReach
            ? (centre(within: reach) ?? centre(within: nil).flatMap { $0.target.distance(to: c) <= Self.roomFollowFallbackMaxCm ? $0 : nil })
            : centre(within: nil) else { return false }
        let best = near.best
        var target = near.target
        if !(w.isWalkable(target) && g.roomIndex(at: target) == top) {
            guard let b = best else { return false }
            target = b
        }
        roomFollowStreak = 0
        reanchorAfterWallStall(at: target, reason: .wallStallSidestep)
        return true
    }

    private func reanchorAfterWallStall(at point: Point2, reason: MagneticPositionChange) {
        committed = point
        lastTrackedPosition = point
        lastCenter = point
        lastGoodFix = point
        sinceGoodCm = 0
        motionSinceUpdate = .zero
        sinceFixCm = 0
        lowStreak = 0
        switchStreak = 0
        holdingAgainstFar = false
        positionChange = reason
        clearWallStall()
        clearClusterEvidence()
    }

    private func finishMagneticUpdate() {
        updateCount += 1
        let neff = effectiveCount()
        lastEffectiveRatio = neff / Double(xs.count)
        // Preserve both sides while awaiting a second fresh magnetic window.
        if lastEffectiveRatio < config.resampleThreshold, wallProbe?.magneticWins != 1 { resample(to: xs.count) }
        if positionChange == .wallStallReanchor { stepPublication?.clusterGate = .wallReanchor; return }
        if coastDistanceCm != nil {
            stepPublication?.clusterGate = .coast
            confirmCoastReanchor()
            return
        }
        if coastHandoffSigmaCm != nil {
            guard magneticWindowHasFreshEvidence, lastMappedWeight > 0 else { stepPublication?.clusterGate = .coastHandoff; return }
            coastHandoffSigmaCm = nil
        }
        if usesSequenceHandoff && sequenceHandoffAvailable && !convergenceBlocked && !magOnlyColdStartSuppressed {
            offerSequenceParticles()
        }
        decideCluster()
        checkConvergence()
    }

    /// Three-axis cold-start handoff (`VectorColdStartAssist`): mix a verified map pose into the
    /// posterior once, before any fix. `headingRad` and `poseScale` map PDR displacements into the
    /// map exactly like a particle's bias and scale. A quarter of the particles keep their global
    /// hypotheses so that later evidence through the usual model can still overrule the handoff.
    /// Returns false (and changes nothing) after a fix or when the pose is off the field.
    @discardableResult
    func offerVectorHandoff(position: Point2, headingRad: Double, poseScale: Double, fraction: Double = 0.75) -> Bool {
        guard coldStart, !hasConverged, !xs.isEmpty, position.x.isFinite, position.y.isFinite,
              headingRad.isFinite, poseScale.isFinite, field.sample(at: position) != nil || walkable?.isWalkable(position) == true
        else { return false }
        let count = Int(Double(xs.count) * min(max(fraction, 0), 1))
        guard count > 0 else { return false }
        let replacement = logw.indices.sorted { logw[$0] == logw[$1] ? $0 < $1 : logw[$0] < logw[$1] }.prefix(count)
        let retainedMass = log1p(-Double(count) / Double(xs.count))
        for index in replacement { logw[index] = -.infinity }
        normalize()
        for index in logw.indices { logw[index] += retainedMass }
        let spread = 40.0
        for index in replacement {
            let perturbed = position + Point2(rng.normal() * spread, rng.normal() * spread)
            let valid = (walkable?.isSegmentClear(from: position, to: perturbed) ?? true)
                && !(roomGraph?.crossesWithoutDoor(from: position, to: perturbed) ?? false)
            let point = valid ? perturbed : position
            xs[index] = point.x
            ys[index] = point.y
            bias[index] = headingRad + rng.normal() * Double.pi / 24
            forgetWalkingOffset(at: index)
            scale[index] = min(max(poseScale + rng.normal() * 0.05, config.scaleRange.lowerBound), config.scaleRange.upperBound)
            logw[index] = -log(Double(xs.count))
            forgetResidual(at: index)
            off0[index] = .nan; off1[index] = .nan; off2[index] = .nan
            ema0[index] = .nan; ema1[index] = .nan; ema2[index] = .nan
        }
        vectorHandoffOccurred = true
        return true
    }

    /// The three-axis handoff mixed particles in since the last reset.
    public private(set) var vectorHandoffOccurred = false

    private func offerSequenceParticles() {
        let proposals = coldSequence.proposals(field: field, endpoints: mappedCells, walkable: walkable, rooms: roomGraph)
        guard let best = proposals.first else { return }

        // Mix pose proposals into the existing posterior once. Keep enough global particles
        // to preserve competing evidence, and evaluate later measurements through the usual model.
        let count = xs.count * 3 / 4
        let replacement = logw.indices.sorted { logw[$0] == logw[$1] ? $0 < $1 : logw[$0] < logw[$1] }.prefix(count)
        let retainedMass = log1p(-Double(count) / Double(xs.count))
        for index in replacement { logw[index] = -.infinity }
        normalize()
        for index in logw.indices { logw[index] += retainedMass }

        let strengths = proposals.map { exp(-(pow($0.candidate.errorUT, 2) - pow(best.candidate.errorUT, 2)) / 2) }
        let totalStrength = strengths.reduce(0, +)
        let step = totalStrength / Double(count)
        var mode = 0
        var cumulative = strengths[0]
        for (sample, index) in replacement.enumerated() {
            let target = (Double(sample) + 0.5) * step
            while target > cumulative && mode + 1 < proposals.count {
                mode += 1
                cumulative += strengths[mode]
            }
            let proposal = proposals[mode]
            let center = proposal.position
            let spread = min(field.cellCm / 2, 40)
            let perturbed = center + Point2(rng.normal() * spread, rng.normal() * spread)
            let valid = field.sample(at: perturbed) != nil
                && (walkable?.isSegmentClear(from: center, to: perturbed) ?? true)
                && !(roomGraph?.crossesWithoutDoor(from: center, to: perturbed) ?? false)
            let point = valid ? perturbed : center
            xs[index] = point.x
            ys[index] = point.y
            bias[index] = proposal.candidate.headingRad + rng.normal() * Double.pi / 24
            forgetWalkingOffset(at: index)
            scale[index] = min(max(proposal.candidate.scale + rng.normal() * 0.05, config.scaleRange.lowerBound),
                               config.scaleRange.upperBound)
            logw[index] = -log(Double(xs.count))
            forgetResidual(at: index)
            off0[index] = .nan; off1[index] = .nan; off2[index] = .nan
            ema0[index] = obsEma.map { $0.0 - proposal.offset.total } ?? .nan
            ema1[index] = obsEma.map { $0.1 - proposal.offset.vertical } ?? .nan
            ema2[index] = obsEma.map { $0.2 - proposal.offset.horizontal } ?? .nan
        }
        sequenceHandoffAvailable = false
        sequenceHandoffAtCm = coldSequence.currentDistanceCm
        sequenceHandoffOccurred = true
        sequenceHandoffMethod = coldSequence.retrievalMethod
        convergedStreak = 0
    }

    /// Robust offset estimation: after locating, record one residual per update (reading − map value at the accepted position); give an offset once `offsetWarmupUpdates` accumulate,
    /// taking the per-component median of the last `offsetMedianWindow`. Cleared when not located / lost (back to searching by undulation).
    private func updateRobustOffset(_ f: MagneticFeature) {
        guard hasConverged else { offsetResiduals.removeAll(); offsetEst = nil; return }
        guard let c = committed ?? lastCenter, let m = field.sample(at: c) else { return }
        offsetResiduals.append(f - m.mean)
        let win = max(config.offsetMedianWindow, config.offsetWarmupUpdates, 1)
        if offsetResiduals.count > win { offsetResiduals.removeFirst(offsetResiduals.count - win) }
        guard offsetResiduals.count >= config.offsetWarmupUpdates else { return }
        func med(_ k: KeyPath<MagneticFeature, Double>) -> Double {
            let v = offsetResiduals.map { $0[keyPath: k] }.sorted()
            return v.count % 2 == 1 ? v[v.count / 2] : (v[v.count / 2 - 1] + v[v.count / 2]) / 2
        }
        offsetEst = MagneticFeature(total: med(\.total), vertical: med(\.vertical), horizontal: med(\.horizontal))
    }

    /// Per-particle offset estimation (`particleOffsetFilter` / `particleOffsetFromMap`): residual r = reading − map at the particle, innovation ν = r − b̂,
    /// likelihood t4(ν² / S) (S = P + q + R + cell variance, the three components weighted by featureWeights) × weight (temperature already divided); then update b̂ with ν.
    /// The single-component algorithm is shared with map calibration (`ParticleOffsetModel`).
    /// Particles without an offset estimate yet (just spread / injected): b̂ takes their own residual, and this time they get the mean likelihood of the others (nothing known about their offset; no reward, no penalty).
    /// Particles without map data keep lls nil (handled by the caller under the original rules), b̂ unchanged.
    /// Cost: per particle per update 3 more multiply-adds and 3 Doubles of state (1500 particles = 36 KB), negligible next to map interpolation.
    private func particleOffsetLikelihoods(_ f: MagneticFeature, weight: Double, lls: inout [Double?],
                                           sumLL: inout Double, sumW: inout Double) {
        let w = config.featureWeights
        let r = max(config.particleOffsetWhiteVarUT2, 1e-6)
        // Random walk scaled by the distance actually walked this update (interval ≥ updateDistanceCm)
        let q = max(config.particleOffsetWalkVarUT2, 0) * max(travelledCm / max(config.updateDistanceCm, 1), 1)
        let prior = offP.map { ($0.0 + q, $0.1 + q, $0.2 + q) }
        let k = weight
        func comp(_ res: Double, _ b: inout Double, _ pm: Double, _ s: Double, _ wc: Double) -> Double {
            wc * ParticleOffsetModel.component(residual: res, offset: &b, priorVar: pm, whiteVar: r, cellSigma: s)
        }
        var fresh: [Int] = []
        for i in 0..<xs.count {
            guard let m = field.sample(at: Point2(xs[i], ys[i])) else { continue }
            let r0 = f.total - m.mean.total, r1 = f.vertical - m.mean.vertical, r2 = f.horizontal - m.mean.horizontal
            guard let pm = prior, !off0[i].isNaN else {
                off0[i] = r0; off1[i] = r1; off2[i] = r2
                fresh.append(i)
                continue
            }
            let ll = k * (comp(r0, &off0[i], pm.0, m.sigma.total, w.0) + comp(r1, &off1[i], pm.1, m.sigma.vertical, w.1)
                          + comp(r2, &off2[i], pm.2, m.sigma.horizontal, w.2))
            lls[i] = ll
            let pw = exp(logw[i])
            sumLL += pw * ll
            sumW += pw
        }
        let avg = sumW > 0 ? sumLL / sumW : 0
        for i in fresh {
            lls[i] = avg
            let pw = exp(logw[i])
            sumLL += pw * avg
            sumW += pw
        }
        // Shared variance: Kalman update (R only, without per-particle cell variance); first time = R (a new particle's offset is its own residual)
        offP = prior.map { (ParticleOffsetModel.posterior(priorVar: $0.0, whiteVar: r), ParticleOffsetModel.posterior(priorVar: $0.1, whiteVar: r),
                            ParticleOffsetModel.posterior(priorVar: $0.2, whiteVar: r)) } ?? (r, r, r)
    }

    /// Weighted mean of particle offset estimates (with per-particle offsets; `currentOffset`, and continued when switching back to the original likelihood)
    private func weightedParticleOffset() -> MagneticFeature? {
        let mx = logw.max() ?? 0
        var sw = 0.0, s0 = 0.0, s1 = 0.0, s2 = 0.0
        for i in 0..<xs.count where i < off0.count && !off0[i].isNaN {
            let wi = exp(logw[i] - mx)
            sw += wi; s0 += wi * off0[i]; s1 += wi * off1[i]; s2 += wi * off2[i]
        }
        return sw > 0 ? MagneticFeature(total: s0 / sw, vertical: s1 / sw, horizontal: s2 / sw) : nil
    }

    /// Decides which cluster to accept: follow directly when near the current accepted position; another distant cluster needs several consecutive confirmations before switching.
    private func decideCluster() {
        holdingAgainstFar = false
        let best = cluster(from: nil)
        stepPublication?.clusterGate = .accepted
        guard hasConverged, let c = committed else { committed = best.center; switchStreak = 0; return }
        stepPublication?.comparedBest = best.center
        if config.sustainedClusterEvidence {
            decideSustainedCluster(best: best, from: c, previous: lastTrackedPosition ?? c)
            return
        }
        if config.wallStallRecovery, best.center.distance(to: c) > config.jumpGateCm,
           let gate = wallSwitchGate(at: best.center) {
            stepPublication?.clusterGate = gate
            committed = cluster(from: c).center
            switchStreak = 0
            return
        }
        // Carry mode just respread: the position is being re-chosen anyway, so skip the 15 far-jump confirmations (meant to protect stable tracking from look-alikes),
        // but do not jump to the heaviest cluster every time either (with two evenly matched clouds the estimate would flicker): switch only when the other is clearly heavier
        if lostSuppressRemainingCm > 0 {
            switchStreak = 0
            if best.center.distance(to: c) <= config.jumpGateCm { commitCluster(best.center, from: c); return }
            let mine = cluster(from: c)
            if best.mass > max(1.5 * mine.mass, 0.4) || mine.mass < config.keepClusterMinMass {
                commitCluster(best.center, from: c)
            } else {
                stepPublication?.clusterGate = .mass
                committed = mine.center
            }
            return
        }
        if best.center.distance(to: c) <= config.jumpGateCm {
            commitCluster(best.center, from: c)
            switchStreak = 0
            return
        }
        let mine = cluster(from: c)
        // Tracking strategy: "switch immediately" only when the new cluster is near; distant clusters still need consecutive confirmation
        let near = !config.keepClusterRequiresNear || best.center.distance(to: c) <= 2 * config.jumpGateCm
        if mine.mass < config.keepClusterMinMass && near {
            commitCluster(best.center, from: c)      // the original cluster is almost gone; stop holding on
            switchStreak = 0
            return
        }
        switchStreak += 1
        if switchStreak >= config.jumpConfirmUpdates {
            commitCluster(best.center, from: c)
            switchStreak = 0
        } else {
            stepPublication?.clusterGate = .confirmation
            committed = mine.center
            // The original cluster is already light and a distant one is being confirmed: these updates do not count as "heading towards loss", otherwise after declaring loss the estimate would take the distant cluster directly, bypassing confirmation
            if config.keepClusterRequiresNear && mine.mass < config.keepClusterMinMass { holdingAgainstFar = true }
        }
    }

    private func wallSwitchGate(at point: Point2) -> ClusterGate? {
        if wallProbe != nil { return .wallProbe }
        if tryingWallLocally { return .wallRetry }
        return hasRelocationCoverage(at: point) ? nil : .coverage
    }

    private func commitCluster(_ point: Point2, from previous: Point2) {
        if let w = activeWallMotionMap, !wallMotionIsClear(w, from: lastTrackedPosition ?? previous, to: point) {
            stepPublication?.clusterGate = .path
            return
        }
        committed = point
        if previous.distance(to: point) > 300 { positionChange = .clusterSwitch }
    }

    private func isOrdinaryCorrectionClear(from a: Point2, to b: Point2) -> Bool {
        guard field.contains(b) else { return false }
        let large = a.distance(to: b) > 300
        guard let w = walkable else { return !large }
        if activeWallMotionMap != nil { return w.wallMotionIsClear(from: a, to: b) }
        let clear = large ? w.isRouteSegmentClear(from: a, to: b) : w.isSegmentClear(from: a, to: b)
        return clear && !(w.rooms?.crossesWithoutDoor(from: a, to: b) ?? false)
    }

    private func decideSustainedCluster(best: (center: Point2, mass: Double, unc: Double),
                                       from c: Point2, previous: Point2) {
        let threshold = min(config.jumpGateCm, 300)
        let distance = max(c.distance(to: best.center), previous.distance(to: best.center))
        if distance <= threshold {
            switchEvidence = ClusterEvidence()
            if isOrdinaryCorrectionClear(from: previous, to: best.center) { committed = best.center }
            else { stepPublication?.clusterGate = .path }
            return
        }
        let mine = cluster(from: c, refine: false)
        let clear = isOrdinaryCorrectionClear(from: c, to: best.center)
            && isOrdinaryCorrectionClear(from: previous, to: best.center)
        // Name the first rejecting gate, in the same short-circuit order as the switch decision.
        let rejection: ClusterGate?
        if !clear { rejection = .path }
        else if !magneticWindowHasFreshEvidence { rejection = .fresh }
        else if !(lastMappedWeight > 0) { rejection = .mapped }
        else if !(best.mass > max(1.5 * mine.mass, 0.4)) { rejection = .mass }
        else if config.wallStallRecovery { rejection = wallSwitchGate(at: best.center) }
        else { rejection = wallProbe == nil ? nil : .wallProbe }
        if let rejection {
            stepPublication?.clusterGate = rejection
            switchEvidence = ClusterEvidence()
        } else {
            // A wall-less corridor does not mean the field can distinguish positions. A switch beyond the near threshold goes through the full confirmation window even when the old cluster is weak.
            if switchEvidence.confirm(best.center, motion: motionSinceUpdate, pathCm: pathSinceResetCm,
                                      updates: max(4, config.jumpConfirmUpdates), minPathCm: 150) {
                commitCluster(best.center, from: previous)
                switchEvidence = ClusterEvidence()
                return
            }
            stepPublication?.clusterGate = .confirmation
        }
        // Without switching to the distant cluster yet, a small correction from the posterior near the original anchor is allowed. Only dead reckoning without recentring would let the anchor
        // drift away from the particle cloud, and confidence computed with a fixed radius could then trigger loss by mistake. The correction may not cross the near threshold or a wall.
        let local = cluster(from: c)
        let localConfidence = local.mass * (1 - local.unc / config.confidenceScaleCm)
        if max(c.distance(to: local.center), previous.distance(to: local.center)) <= threshold,
           localConfidence >= effectiveLostConfidence,
           isOrdinaryCorrectionClear(from: c, to: local.center),
           isOrdinaryCorrectionClear(from: previous, to: local.center) {
            committed = local.center
            return
        }
        // Without an eligible local correction, avoid "old cluster too light → loss → recapture of the same distant cluster" bypassing the far-jump gate.
        // #100's independent challenger still compares the same readings and can correct a real wrong lock.
        holdingAgainstFar = mine.mass < config.keepClusterMinMass && best.mass > 0.4
    }

    /// Convergence and loss:
    /// - not converged: several consecutive updates in one small cluster count as convergence; at cold start the particle count shrinks to `particleCount` at the same time;
    /// - converged: persistently very low confidence (walking somewhere unsurveyed, field mismatch) counts as loss, and `converged` goes back to false.
    private func checkConvergence() {
        let e = estimate(reportingUncertainty: false)
        // The cluster centre should move with the actual walking direction and distance; a "cluster" matching elsewhere by chance jumps around and does not count
        let evidenceMotion = motionSinceUpdate
        let consistent = lastCenter.map { ($0 + evidenceMotion).distance(to: e.position) <= 100 } ?? false
        lastCenter = e.position
        motionSinceUpdate = .zero
        let unc = e.clusterUncertaintyCm ?? e.uncertaintyCm
        var good = unc <= config.convergedUncertaintyCm && e.confidence >= config.convergedConfidence
            && !convergenceBlocked
        if good && coldStart && !hasConverged && !coldLockFitPasses(at: e.position) { good = false }
        if !hasConverged {
            if magOnlyColdStartSuppressed { convergedStreak = 0; coldEvidence = ClusterEvidence(); return }
            if usesSequenceHandoff, let distance = sequenceHandoffAtCm,
               !coldSequence.hasFreshConfirmation(since: distance) {
                convergedStreak = 0
                coldEvidence = ClusterEvidence()
                return
            }
            let gated = coldStartGateActive
            let gatePasses = good && (!gated || coldGatePasses(e))
            let pass = gatePasses && consistent && (!usesColdSequence
                || coldSequence.agrees(with: e.position, field: field, endpoints: mappedCells, walkable: walkable, rooms: roomGraph,
                                       allowUnavailable: config.coldSequenceVeto))
            convergedStreak = pass ? convergedStreak + 1 : 0
            var sustained = true
            if config.sustainedClusterEvidence && coldStart && !externalPriorApplied {
                // First lock and local recovery after loss both need reconfirmation. Locked map-less inertial coasting does not go through here.
                // The mean of particles walkable on both sides may lie inside a wall. Observations elsewhere on the map cannot replace coverage at the candidate position.
                // From the first qualifying update, walk 1 m more with at least three fresh magnetic observation windows.
                // The first tick has no previous cluster and may start counting; afterwards it must keep following the same moving hypothesis.
                if gatePasses, magneticWindowHasFreshEvidence, lastMappedWeight > 0,
                   walkable?.isWalkable(e.position) != false, field.sample(at: e.position) != nil,
                   (!usesColdSequence || pass), coldWinnerBeatsDistantAlternative(at: e.position) {
                    sustained = coldEvidence.confirm(e.position, motion: evidenceMotion, pathCm: pathSinceResetCm,
                                                     updates: 3, minPathCm: 100)
                } else {
                    coldEvidence = ClusterEvidence()
                    sustained = false
                }
            }
            if sustained && convergedStreak >= (gated ? max(config.coldMinStreak, 1) : 3) {
                if hasLockedSinceReset { positionChange = recoveringLocally ? .recoveryAfterLost : .reacquisition }
                hasLockedSinceReset = true
                hasConverged = true
                if config.sustainedClusterEvidence { committed = e.position }
                clearClusterEvidence()
                sequenceHandoffAvailable = false
                sequenceHandoffAtCm = nil
                lowStreak = 0
                sinceFixCm = 0
                if coldStart && xs.count > config.particleCount { resample(to: config.particleCount) }
                if coldStart && !trackingAfterCold && config.trackingAfterColdConvergence {
                    enterTrackingProfile()
                }
            }
            return
        }
        let pinnedByWall = !externalPriorApplied && coastDistanceCm == nil && wallAnchorBlockedThisStep
            && (reportedStallStart ?? lastTrackedPosition ?? e.position).distance(to: e.position) < 30
        if wallProbe != nil || pinnedByWall || tryingWallLocally { lowStreak = 0; return }
        if holdingAgainstFar { return }       // confirming a far jump: loss counter frozen (either the jump is confirmed or the original cluster recovers)
        if lostSuppressRemainingCm > 0 { lowStreak = 0; return }   // carry mode just respread: confidence necessarily drops after a full-circle spread; not a loss
        let bad = e.confidence < effectiveLostConfidence || unc > config.lostUncertaintyCm
        lowStreak = bad ? lowStreak + 1 : 0
        if lowStreak >= config.lostUpdates { loseTrack() }
    }

    /// Distant cluster centres are at least 5 m apart by default (and no less than two cluster radii). A whole distant cluster's weight cannot exceed
    /// the total weight beyond the boundary; this upper bound covers several distant clusters and clusters spanning cells, without missing a scattered second peak.
    private func coldWinnerBeatsDistantAlternative(at center: Point2) -> Bool {
        guard let mx = logw.max(), mx.isFinite else { return false }
        let radius = config.clusterRadiusCm
        let outside = max(config.coldModeSeparationCm, 2 * radius) - radius
        var winner = 0.0, alternatives = 0.0
        for i in xs.indices {
            let dx = xs[i] - center.x, dy = ys[i] - center.y
            let d2 = dx * dx + dy * dy
            let w = exp(logw[i] - mx)
            if d2 <= radius * radius { winner += w }
            if d2 > outside * outside { alternatives += w }
        }
        return winner > 0 && winner >= 1.5 * alternatives
    }

    /// Uniqueness + residual check before first lock (`coldLockAlternativeRatio` / `coldLockMaxBiasUT`). 2026-12-07 office test:
    /// it locked after 3–5 m while several other places matched just as well (or readings were stronger than anywhere on the map), and the start was off by several metres.
    func coldLockFitPasses(at center: Point2) -> Bool {
        let ratioGate = config.coldLockAlternativeRatio > 0
        let biasGate = config.coldLockMaxBiasUT > 0 && residuals.count == xs.count
        guard ratioGate || biasGate else { return true }
        let s = coldLockSupport(at: center)
        if ratioGate && !(s.winner > 0 && s.winner >= config.coldLockAlternativeRatio * s.alternatives) { return false }
        if biasGate {
            let limit = config.coldLockMaxBiasUT
            if !(abs(s.biasVertical) <= limit && abs(s.biasHorizontal) <= limit) { return false }
        }
        return true
    }

    /// Weight within the cluster radius, weight beyond `coldLockAlternativeSeparationCm`, and the weighted mean overall offset estimate within the cluster (0 without correlated residuals)
    func coldLockSupport(at center: Point2) -> (winner: Double, alternatives: Double, biasVertical: Double, biasHorizontal: Double) {
        guard let mx = logw.max(), mx.isFinite else { return (0, 0, 0, 0) }
        let radius = config.clusterRadiusCm
        let far = config.coldLockAlternativeSeparationCm
        let hasResiduals = residuals.count == xs.count
        var winner = 0.0, alternatives = 0.0, sv = 0.0, sh = 0.0
        for i in xs.indices {
            let dx = xs[i] - center.x, dy = ys[i] - center.y
            let d2 = dx * dx + dy * dy
            let w = exp(logw[i] - mx)
            if d2 <= radius * radius {
                winner += w
                if hasResiduals { sv += w * residuals[i].vertical.biasMean; sh += w * residuals[i].horizontal.biasMean }
            }
            if d2 > far * far { alternatives += w }
        }
        return (winner, alternatives, winner > 0 ? sv / winner : 0, winner > 0 ? sh / winner : 0)
    }

    /// Cold-start convergence gates (called only when `coldStartGateActive`): walked far enough, not held up by a handful of particles,
    /// and the heaviest cluster clearly beats the second cluster far away.
    private func coldGatePasses(_ e: MagneticEstimate) -> Bool {
        if searchPathCm < config.coldMinPathCm { return false }
        if lastEffectiveRatio < config.coldMinEffectiveRatio { return false }
        if config.coldModeRatio > 0 {
            let best = cluster(from: nil)
            let other = secondModeMass(awayFrom: best.center, separationCm: config.coldModeSeparationCm)
            if best.mass < config.coldModeRatio * other { return false }
        }
        return true
    }

    /// Mean shift seeded from the heaviest 2 m square more than separationCm from `c`; returns that cluster's weight share (0 if none).
    func secondModeMass(awayFrom c: Point2, separationCm: Double) -> Double {
        let n = xs.count
        let mx = logw.max() ?? 0
        var mass: [Int: Double] = [:], sumX: [Int: Double] = [:], sumY: [Int: Double] = [:]
        let bin = 200.0
        for i in 0..<n {
            let w = exp(logw[i] - mx)
            let k = Int(ys[i] / bin) * 100_000 + Int(xs[i] / bin)
            mass[k, default: 0] += w
            sumX[k, default: 0] += w * xs[i]
            sumY[k, default: 0] += w * ys[i]
        }
        // In descending weight, take the first square whose centre is far enough from c (ties broken by key, so the result does not depend on dictionary order)
        let order = mass.sorted { $0.value != $1.value ? $0.value > $1.value : $0.key < $1.key }
        for (k, m) in order where m > 0 {
            let p = Point2(sumX[k]! / m, sumY[k]! / m)
            if p.distance(to: c) > separationCm { return cluster(from: p).mass }
        }
        return 0
    }

    /// Lost by itself (persistently low confidence): back to not confident; when started from a known start, keep the last reliable position for local recovery.
    func loseTrack() {
        stepPublication?.comparedBest = nil
        clearWallStall()
        clearInertialCoast()
        clearMagneticWindow()
        clearClusterEvidence()
        lastTrackedPosition = nil
        if config.coldSequenceVeto || coldSequenceDiagnostics { coldSequence.reset() }
        if config.correlatedLikelihood != nil { resetResidualHistory() }
        searchPathCm = 0
        hasConverged = false
        convergedStreak = 0
        lowStreak = 0
        holdingAgainstFar = false
        lostCount += 1
        if config.coldSequenceValidation && !recoveringLocally { resetGlobalSequenceSearch() }
    }

    /// For tests: each particle's heading offset (rad).
    func headingBiasesForTesting() -> [Double] { bias }

    /// For tests: move the lowest-weight share of particles near `center` (heading offsets and step scales unchanged), simulating a cluster growing far away.
    func moveParticlesForTesting(fraction: Double, to center: Point2, spreadCm: Double) {
        let m = Int(Double(xs.count) * min(max(fraction, 0), 1))
        let order = logw.indices.sorted { logw[$0] < logw[$1] }
        for k in order.prefix(m) {
            xs[k] = min(max(center.x + rng.normal() * spreadCm, 0), field.widthCm)
            ys[k] = min(max(center.y + rng.normal() * spreadCm, 0), field.heightCm)
        }
    }

    /// Simulates an earlier wrong lock, rather than letting the ordinary cluster switch gate move the correct anchor to the wrong cluster.
    func simulateWrongLockForTesting(at center: Point2, spreadCm: Double) {
        moveParticlesForTesting(fraction: 1, to: center, spreadCm: spreadCm)
        committed = center
        lastTrackedPosition = center
        lastCenter = center
        lastGoodFix = center
    }

    /// Tests the evidence gate with a deterministic particle posterior (without changing the anchor, convergence flag or accumulated evidence).
    func setParticleCloudForTesting(_ point: (Int) -> Point2) {
        let uniformWeight = -log(Double(xs.count))
        for i in xs.indices {
            let p = point(i)
            xs[i] = p.x
            ys[i] = p.y
            logw[i] = uniformWeight
        }
    }

    /// Cumulative number of losses.
    public private(set) var lostCount = 0

    // MARK: Cold-start challenger (see `MagneticConfig.coldChallenger`)

    /// Background cold-start search (only with coldChallenger on, after a magnetics-only cold start located)
    private var challenger: MagneticLocalizer?

    struct ChallengerDuel {
        private(set) var updates = 0
        private(set) var logRatio = 0.0
        private var bestGain = 0.0
        /// Consecutive positive windows: several consistent windows must support it; a single very favourable window cannot take over
        private var positiveWindows = 0
        private var streakSum = 0.0, streakMax = 0.0
        /// Candidate point and main-filter distance at the last record: another distant peak cannot inherit existing winning windows
        var lastCandidate: Point2?
        var lastPathCm = 0.0

        @discardableResult
        mutating func record(gain: Double, comparable: Bool) -> Bool {
            guard comparable, gain.isFinite else { self = Self(); return false }
            logRatio += gain
            bestGain = max(bestGain, gain)
            if gain > 0 {
                positiveWindows += 1
                streakSum += gain
                streakMax = max(streakMax, gain)
            } else {
                positiveWindows = 0
                streakSum = 0
                streakMax = 0
            }
            updates += 1
            return true
        }

        func supportsRelocation(threshold: Double, corroborate: Bool) -> Bool {
            // At least 3 consecutive positive windows, still past the threshold after removing the best one
            return positiveWindows >= 3 && streakSum - streakMax >= threshold
                && logRatio - (corroborate ? bestGain : 0) >= threshold
        }
    }
    private var duel = ChallengerDuel()
    /// Challenger random seed (the main filter's own random sequence is untouched: without a switch the result equals running without the challenger)
    private var challengerSeed: UInt64 = 0
    /// Number of switches to the challenger / evidence comparison rounds (diagnostics, tests)
    public private(set) var challengerSwaps = 0
    public private(set) var challengerDuels = 0
    /// The challenger is searching in the background
    public var challengerActive: Bool { challenger != nil }
    /// Latest mapped magnetic log evidence, or the correlated prior prediction in a map hole.
    /// With neither, the value is negative infinity.
    public private(set) var lastLogEvidence = -Double.infinity
    private var lastMappedWeight = 0.0

    /// A distant jump needs at least one patch of reachable field grid behind it; a single isolated cell or cells behind a wall do not count.
    func hasRelocationCoverage(at p: Point2) -> Bool {
        guard field.sample(at: p) != nil else { return false }
        if let w = walkable, !w.isWalkable(p) { return false }
        let col = min(Int(p.x / field.cellCm), field.cols - 1)
        let row = min(Int(p.y / field.cellCm), field.rows - 1)
        var reachable = 0, mapped = 0
        for j in max(0, row - 1)...min(field.rows - 1, row + 1) {
            for i in max(0, col - 1)...min(field.cols - 1, col + 1) {
                let c = Point2((Double(i) + 0.5) * field.cellCm, (Double(j) + 0.5) * field.cellCm)
                guard field.contains(c) else { continue }
                if let w = walkable,
                   !w.isWalkable(c) || !w.isSegmentClear(from: p, to: c) || (roomGraph?.crossesWithoutDoor(from: p, to: c) ?? false) {
                    continue
                }
                reachable += 1
                let k = j * field.cols + i
                if field.cells[k] != nil && field.sigmas[k] != nil { mapped += 1 }
            }
        }
        return mapped >= 3 && 2 * mapped >= reachable
    }

    /// Whether the challenger should run: cold start, located, no external position prior used
    private var challengerEligible: Bool {
        config.coldChallenger && coldStart && !startedFromPrior && hasConverged && !externalPriorApplied
    }

    /// Starts a background search round from scratch. The observation update cadence follows the main filter (distance walked and accumulated features copied), so both update at the same moment on the same readings
    private func spawnChallenger() {
        // The challenger always uses the cold-start profile (the tracking strategy does not change the likelihood; comparing evidence for a switch needs the same likelihood on both sides)
        var c = coldProfile ?? config
        c.trackingAfterColdConvergence = false
        c.inertialCoast = false
        c.coldSequenceValidation = false
        c.coldSequenceVeto = false
        c.coldSequenceHandoff = false
        c.coldSequenceGlobalResetControl = false
        c.coldSequenceLargeMapRetrieval = false
        c.coldChallenger = false
        c.wallStallRecovery = false
        c.wallTangentMotion = false
        c.wallCornerRecovery = false
        c.roomFollowReanchor = false
        c.wallDoorSeek = false
        c.furnitureDetour = false
        c.wallCornerPassMotion = false
        c.wallFlankProposals = false
        c.wallSupportedLaneMotion = false
        c.wallClearancePrior = false
        c.sustainedClusterEvidence = false     // keep #100's background challenger search, competition and correction gates unchanged
        if let n = config.coldChallengerParticleCount { c.coldStartParticleCount = n }
        challengerSeed &+= 0x9E37_79B9_7F4A_7C15
        let ch = challenger ?? MagneticLocalizer(field: field, walkable: walkable, config: c, seed: challengerSeed)
        ch.stableClusterTies = stableClusterTies
        ch.config = c
        ch.reset(start: nil, headingUnknown: true)
        ch.carryMode = carryMode
        ch.travelledCm = travelledCm
        ch.featureSum = featureSum
        ch.featureCount = featureCount
        ch.trustSum = trustSum
        ch.firstUpdateDone = true
        challenger = ch
        duel = ChallengerDuel()
    }

    /// After each main filter step: the challenger takes the same step; once located it compares evidence with the main filter on the same observations
    private func runChallenger(delta: Point2, feature: MagneticFeature?, trust: Double, mainUpdated: Bool,
                               mainWindowFresh: Bool, walkingDirection: WalkingDirectionMotion?) {
        guard challengerEligible else {
            challenger = nil
            duel = ChallengerDuel()
            return
        }
        guard let ch = challenger else { spawnChallenger(); return }
        let cu = ch.updateCount
        ch.step(delta: delta, feature: feature, trust: trust, walkingDirection: walkingDirection)
        guard ch.hasConverged, !tryingWallLocally else {
            if ch.hasConverged { stepPublication?.challengerGate = .wallRetry }
            duel = ChallengerDuel()
            return
        }
        let candidate = ch.estimate(reportingUncertainty: false).position
        stepPublication?.comparedChallenger = candidate
        if candidate.distance(to: estimate(reportingUncertainty: false).position) <= config.coldChallengerSeparationCm {
            stepPublication?.challengerGate = .near
            spawnChallenger()           // corroborated the main filter: search again from scratch
            return
        }
        guard mainUpdated, ch.updateCount != cu else {
            stepPublication?.challengerGate = .window
            if coastDistanceCm != nil && ch.updateCount != cu {
                // Without a map the main filter has no comparable evidence and cannot lose automatically; keep the position the challenger already found.
                duel = ChallengerDuel()
            }
            return
        }
        let corroborate = config.corroborateC1Challenger && config.correlatedLikelihood != nil
        let comparable = lastMappedWeight > 0 && ch.lastMappedWeight >= 0.5 && (!corroborate || mainWindowFresh)
        // Another distant peak cannot inherit existing winning windows (only windows consistently pointing at the same area accumulate)
        if let last = duel.lastCandidate, last.distance(to: candidate) > 100 + pathSinceResetCm - duel.lastPathCm {
            duel = ChallengerDuel()
        }
        guard duel.record(gain: ch.lastLogEvidence - lastLogEvidence, comparable: comparable) else {
            stepPublication?.challengerGate = .incomparable
            return
        }
        duel.lastCandidate = candidate
        duel.lastPathCm = pathSinceResetCm
        if duel.updates == 1 { challengerDuels += 1 }
        let supported = duel.supportsRelocation(threshold: config.coldChallengerLogBayesFactor, corroborate: corroborate)
        if supported && !stationaryFrozen {
            // Check before taking over: the segment from the last published point to the candidate must be a legal path (no walls, no room changes without a door)
            guard hasRelocationCoverage(at: candidate) else {
                stepPublication?.challengerGate = .coverage
                spawnChallenger()
                return
            }
            guard walkable?.wallMotionIsClear(from: lastTrackedPosition ?? candidate, to: candidate) ?? true else {
                stepPublication?.challengerGate = .path
                spawnChallenger()
                return
            }
            stepPublication?.challengerGate = .adopted
            adopt(ch, candidate: candidate)
            challengerSwaps += 1
            spawnChallenger()
        } else {
            stepPublication?.challengerGate = supported ? .frozen : .evidence
            if duel.logRatio <= -config.coldChallengerLogBayesFactor || duel.updates >= config.coldChallengerWindowUpdates {
                spawnChallenger()
            }
        }
    }

    /// Switches to the challenger's particles and matching state (still "located after cold start"; main-filter state such as carry mode, stationary freeze and recovery stays)
    private func adopt(_ o: MagneticLocalizer, candidate: Point2) {
        clearWallStall()
        clearInertialCoast()
        clearClusterEvidence()
        stepPublication?.comparedBest = nil
        positionChange = .challengerRelocation
        xs = o.xs; ys = o.ys; bias = o.bias; scale = o.scale; logw = o.logw
        walkingOffsets = o.walkingOffsets; walkingOffsetStep = o.walkingOffsetStep
        ema0 = o.ema0; ema1 = o.ema1; ema2 = o.ema2
        off0 = o.off0; off1 = o.off1; off2 = o.off2
        offP = o.offP
        residuals = o.residuals
        residualDistanceCm = o.residualDistanceCm
        particleOffsetWasActive = o.particleOffsetWasActive
        obsEma = o.obsEma
        offsetEst = o.offsetEst
        offsetResiduals = o.offsetResiduals
        // When a fixed published anchor is needed, use exactly the candidate that passed #100's coverage check.
        committed = config.sustainedClusterEvidence ? candidate : o.committed
        lastCenter = o.lastCenter
        motionSinceUpdate = o.motionSinceUpdate
        meanMotion = o.meanMotion
        lastEffectiveRatio = o.lastEffectiveRatio
        recentTotals = o.recentTotals
        sinceFixCm = o.sinceFixCm
        switchStreak = 0
        holdingAgainstFar = false
        lowStreak = 0
        if trackingAfterCold { lastGoodFix = committed; sinceGoodCm = 0 }
    }

    /// Cold start located: enable the tracking strategy (see `MagneticConfig.applyTrackingStrategy`) and start recording the last reliable position from here
    private func enterTrackingProfile() {
        coldProfile = config
        config.applyTrackingStrategy()
        trackingAfterCold = true
        lastGoodFix = committed
        sinceGoodCm = 0
    }

    /// Back to global search: switch back to the cold-start profile (does nothing if never switched)
    private func leaveTrackingProfile() {
        guard trackingAfterCold, let cold = coldProfile else { return }
        config = cold
        coldProfile = nil
        trackingAfterCold = false
    }

    /// Subtract the maximum and normalize to Σw = 1 (log domain), avoiding underflow.
    /// Magnetic weight by situation (updated every 5 observations). While searching, the four factors below are multiplied; once located it is nearly all given (see the end of the function):
    /// - field map density: share of cells with data within 4 m of the particle weighted centre (< 20% hardly uses magnetics, ≥ 70% fully);
    /// - distance walked: the longer since cold start, the more distinctive the field sequence (< 5 m gives half, full after 20 m);
    /// - field undulation: std dev of |B| over the last ~20 readings (< 1 µT is flat and matches nothing → discounted);
    /// - tag agreement: fraction of strong tags whose ranges contain the current position (≤ 30% gives only 30%).
    private func updateMagWeight(_ f: MagneticFeature) {
        recentTotals.append(f.total)
        if recentTotals.count > 20 { recentTotals.removeFirst(recentTotals.count - 20) }
        weightUpdates += 1
        guard weightUpdates % 5 == 0 || magneticWeight == 1 && weightUpdates < 5 else { return }
        // Weighted centre
        let mx = logw.max() ?? 0
        var sw = 0.0, cx = 0.0, cy = 0.0
        for i in xs.indices { let w = exp(logw[i] - mx); sw += w; cx += w * xs[i]; cy += w * ys[i] }
        let c = Point2(cx / max(sw, 1e-12), cy / max(sw, 1e-12))
        var n = 0, cov = 0
        for gx in stride(from: -400.0, through: 400, by: 100) {
            for gy in stride(from: -400.0, through: 400, by: 100) where gx * gx + gy * gy <= 160_000 {
                let p = Point2(c.x + gx, c.y + gy)
                if let w = walkable, !w.isWalkable(p) { continue }
                n += 1
                if field.sample(at: p) != nil { cov += 1 }
            }
        }
        let coverage = n > 0 ? Double(cov) / Double(n) : 0
        let fCov = min(max((coverage - 0.2) / 0.5, 0), 1)
        let fPath = min(1, 0.5 + pathSinceResetCm / 4000)
        var fInfo = 1.0
        if recentTotals.count >= 10 {
            let m = recentTotals.reduce(0, +) / Double(recentTotals.count)
            let sd = (recentTotals.reduce(0) { $0 + ($1 - m) * ($1 - m) } / Double(recentTotals.count)).squareRoot()
            fInfo = min(1, 0.4 + sd / 2.5)
        }
        let fAgree = externalAgreement.map { min(max(($0 - 0.3) / 0.4, 0), 1) * 0.7 + 0.3 } ?? 1
        magWeightFactors = (fCov, fPath, fInfo, fAgree)
        if hasConverged {
            // Already located (tracking): magnetic tracking is accurate (measured 0.7–1.1 m), give magnetics full weight; discount only on clear disagreement with tags
            magneticWeight = max(0.5, fAgree)
        } else {
            // Searching (cold start / lost): magnetics are easily misled by look-alikes; discount by situation and let tags / aisles / motion narrow the range first
            magneticWeight = max(config.magWeightFloor, fCov * fPath * fInfo * fAgree)
        }
    }

    /// Returns log Σ w before normalization (log evidence of likelihoods / penalties since the last normalization); −∞ when all weights are −∞
    @discardableResult
    private func normalize() -> Double {
        guard let mx = logw.max(), mx.isFinite else {
            logw = [Double](repeating: 0, count: logw.count)
            return -.infinity
        }
        var sum = 0.0
        for v in logw { sum += exp(v - mx) }
        let shift = mx + log(sum)
        for i in 0..<logw.count { logw[i] -= shift }
        return shift
    }

    private func effectiveCount() -> Double {
        var s2 = 0.0
        for v in logw { let w = exp(v); s2 += w * w }
        return s2 > 0 ? 1 / s2 : 0
    }

    /// Systematic resampling to m particles + position jitter + a few random particles (to recover after losing track).
    private func resample(to m: Int) {
        let n = xs.count
        var cum = [Double](repeating: 0, count: n)
        var acc = 0.0
        for i in 0..<n { acc += exp(logw[i]); cum[i] = acc }
        let step = acc / Double(m)
        var u = rng.uniform() * step
        var nx = [Double](repeating: 0, count: m), ny = nx, nb = nx, ns = nx
        var e0 = [Double](repeating: .nan, count: m), e1 = e0, e2 = e0
        var o0 = e0, o1 = e0, o2 = e0
        var src = [Int](repeating: 0, count: m)  // resampling source index of each new particle; -1 for injected particles
        var anchor = [Point2?](repeating: nil, count: m)  // walkable anchor of injected particles
        var j = 0
        for i in 0..<m {
            while j < n - 1 && cum[j] < u { j += 1 }
            nx[i] = xs[j] + rng.normal() * config.roughenCm
            ny[i] = ys[j] + rng.normal() * config.roughenCm
            nb[i] = bias[j]
            ns[i] = scale[j]
            if j < ema0.count { e0[i] = ema0[j]; e1[i] = ema1[j]; e2[i] = ema2[j] }
            if j < off0.count { o0[i] = off0[j]; o1[i] = off1[j]; o2[i] = off2[j] }
            src[i] = j
            u += step
        }
        let inject = coastDistanceCm == nil
            ? Int(Double(m) * (hasConverged ? config.randomInjectionConverged : config.randomInjection)) : 0
        // Local recovery: injected particles go only into the circle around the last reliable position, not across the map
        let localCenter = localRecoveryCenter, localR = localRecoveryRadiusCm ?? 0
        for k in 0..<inject {
            let i = m - 1 - k
            let pa: (point: Point2, anchor: Point2?)
            if let c = localCenter {
                let ang = rng.uniform() * 2 * Double.pi, r = localR * rng.uniform().squareRoot()
                let q = Point2(c.x + cos(ang) * r, c.y + sin(ang) * r)
                // The anchor is only used when landing in a non-walkable area: nearest walkable point, otherwise back to the centre
                let off = walkable.map { !$0.isWalkable(q) } ?? false
                pa = (q, off ? (walkable?.nearestWalkable(to: q, radiusCm: 300) ?? c) : c)
            } else {
                pa = randomPositionWithAnchor()
            }
            let p = pa.point, a = pa.anchor
            nx[i] = p.x
            ny[i] = p.y
            src[i] = -1
            anchor[i] = a
            let uniformYaw = headingUnknown && (config.uniformHeadingForInjection || config.compassFreeHeading
                || (config.coldSequenceValidation && usesColdSequence))
            nb[i] = uniformYaw ? (rng.uniform() * 2 - 1) * Double.pi : rng.normal() * config.initialHeadingBiasSigmaDeg * Double.pi / 180
            ns[i] = 1 + rng.normal() * config.initialScaleSigma
            e0[i] = .nan; e1[i] = .nan; e2[i] = .nan
            o0[i] = .nan; o1[i] = .nan; o2[i] = .nan
        }
        let wallMotion = activeWallMotionMap
        for i in 0..<m {
            var p = Point2(min(max(nx[i], 0), field.widthCm), min(max(ny[i], 0), field.heightCm))
            if let w = walkable, !w.isWalkable(p) {
                if src[i] >= 0 {
                    // Landed in a non-walkable area after jitter: revert to its resampling source particle's position (not an unrelated particle at the same index in the old array)
                    p = Point2(xs[src[i]], ys[src[i]])
                } else {
                    // An injected particle's in-cell offset fell outside the aisles: revert to the chosen cell centre (or nearest walkable point),
                    // never to a resampling source, which would pull it into the converged (possibly wrongly locked) cluster
                    p = anchor[i] ?? w.nearestWalkable(to: p, radiusCm: 300) ?? p
                }
            }
            // Jitter crossed rooms (without a door): likewise revert to the source particle
            if src[i] >= 0 {
                let source = Point2(xs[src[i]], ys[src[i]])
                let clear = wallMotion.map { $0.wallMotionIsClear(from: source, to: p) }
                    ?? !(roomGraph?.crossesWithoutDoor(from: source, to: p) ?? false)
                if !clear { p = source }
            }
            nx[i] = p.x
            ny[i] = p.y
        }
        if let parameters = config.correlatedLikelihood {
            if inject > 0 { predictResiduals(parameters) }
            let fresh = ResidualPair(parameters)
            residuals = src.map { $0 >= 0 ? residuals[$0] : fresh }
        }
        if !walkingOffsets.isEmpty {
            let old = walkingOffsets
            walkingOffsets = src.map { $0 >= 0 ? old[$0] : drawWalkingOffset() }
        }
        xs = nx; ys = ny; bias = nb; scale = ns
        ema0 = e0; ema1 = e1; ema2 = e2
        off0 = o0; off1 = o1; off2 = o2
        logw = [Double](repeating: -log(Double(m)), count: m)
    }

    // MARK: Estimation

    /// Mean shift from `seed` (nil = from the 2 m square with the largest total weight); returns cluster centre, weight share, 1σ uncertainty.
    private func cluster(from seed: Point2?, refine: Bool = true) -> (center: Point2, mass: Double, unc: Double) {
        let n = xs.count
        let mx = logw.max() ?? 0
        var w = [Double](repeating: 0, count: n)
        var total = 0.0
        for i in 0..<n { w[i] = exp(logw[i] - mx); total += w[i] }
        guard total > 0 else { return (Point2(field.widthCm / 2, field.heightCm / 2), 0, field.widthCm) }
        var cx: Double, cy: Double
        if let s = seed {
            cx = s.x; cy = s.y
        } else {
            // Do not start from "the single heaviest particle": with flat weights it may be a freshly injected random particle, making the estimate jump around the map
            var mass: [Int: Double] = [:], sumX: [Int: Double] = [:], sumY: [Int: Double] = [:]
            let bin = 200.0
            for i in 0..<n {
                let k = Int(ys[i] / bin) * 100_000 + Int(xs[i] / bin)
                mass[k, default: 0] += w[i]
                sumX[k, default: 0] += w[i] * xs[i]
                sumY[k, default: 0] += w[i] * ys[i]
            }
            let top = mass.max { lhs, rhs in
                if stableClusterTies && lhs.value == rhs.value { return lhs.key > rhs.key }
                return lhs.value < rhs.value
            }!
            cx = sumX[top.key]! / top.value
            cy = sumY[top.key]! / top.value
        }
        let r2 = config.clusterRadiusCm * config.clusterRadiusCm
        var m = 0.0
        for _ in 0..<(refine ? 3 : 0) {
            var sw = 0.0, sx = 0.0, sy = 0.0
            for i in 0..<n {
                let dx = xs[i] - cx, dy = ys[i] - cy
                if dx * dx + dy * dy <= r2 { sw += w[i]; sx += w[i] * xs[i]; sy += w[i] * ys[i] }
            }
            if sw > 0 { cx = sx / sw; cy = sy / sw }
            m = sw / total
        }
        var sw = 0.0, vx = 0.0, vy = 0.0
        for i in 0..<n {
            let dx = xs[i] - cx, dy = ys[i] - cy
            if dx * dx + dy * dy <= r2 { sw += w[i]; vx += w[i] * dx * dx; vy += w[i] * dy * dy }
        }
        let unc = sw > 0 ? ((vx + vy) / sw).squareRoot() : config.clusterRadiusCm
        return (Point2(cx, cy), refine ? m : sw / total, unc)
    }

    public func estimate() -> MagneticEstimate { publishedEstimate(recordDiagnostics: false) }

    private func publishedEstimate(recordDiagnostics: Bool) -> MagneticEstimate {
        publication(estimate(reportingUncertainty: true), recordDiagnostics: recordDiagnostics)
    }

    private func publication(_ estimate: MagneticEstimate, recordDiagnostics: Bool) -> MagneticEstimate {
        guard recordDiagnostics || (includeDisplayUncertainty && config.honestUncertainty), !xs.isEmpty else { return estimate }
        // In search the estimate already used the unseeded winner; in tracking it used the anchor.
        let best = hasConverged ? (stepPublication?.comparedBest ?? cluster(from: nil).center) : estimate.position
        guard let mx = logw.max(), mx.isFinite else { return estimate }
        var sw = 0.0, sx = 0.0, sy = 0.0, mass = 0.0, mapped = 0.0
        let r2 = config.clusterRadiusCm * config.clusterRadiusCm
        for i in xs.indices {
            let w = exp(logw[i] - mx), p = Point2(xs[i], ys[i])
            sw += w; sx += w * p.x; sy += w * p.y
            if recordDiagnostics {
                let dx = p.x - best.x, dy = p.y - best.y
                if dx * dx + dy * dy <= r2 {
                    mass += w
                    if field.sample(at: p) != nil { mapped += w }
                }
            }
        }
        guard sw > 0, sw.isFinite else { return estimate }
        var e = estimate
        let mean = Point2(sx / sw, sy / sw)
        if config.honestUncertainty {
            e.displayDisagreementCm = max(e.position.distance(to: mean), e.position.distance(to: best))
        }
        if recordDiagnostics, let trace = stepPublication {
            e.publicationEvidence = MagneticPublicationEvidence(anchor: e.position, cloudMean: mean,
                bestCenter: best, bestMass: mass / sw, bestMappedShare: mass > 0 ? mapped / mass : nil,
                clusterGate: trace.clusterGate.rawValue, challengerCenter: trace.comparedChallenger, challengerGate: trace.challengerGate?.rawValue)
        }
        return e
    }

    /// reportingUncertainty = false: internally only position / in-cluster spread is needed (convergence, challenger comparison, room fallback), skipping the extra pass over particles for the reported uncertainty
    func estimate(reportingUncertainty: Bool) -> MagneticEstimate {
        let seed = hasConverged ? committed : nil
        // The anchor is no longer moved quietly at publish time: large corrections can only go through decideSustainedCluster or the separate relocalization branch.
        let c = cluster(from: seed, refine: !config.sustainedClusterEvidence || seed == nil)
        let coast = coastDistanceCm
        let p: Point2
        if coast != nil || coastHandoffSigmaCm != nil || positionChange == .wallStallSidestep {
            p = committed ?? c.center
        } else if let w = activeWallMotionMap, let seed,
                  !wallMotionIsClear(w, from: lastTrackedPosition ?? seed, to: c.center) {
            if let last = lastTrackedPosition, !wallMotionIsClear(w, from: last, to: seed) {
                p = last
            } else {
                p = seed
            }
        } else {
            p = c.center
        }
        var conf = max(0, min(1, c.mass * (1 - c.unc / config.confidenceScaleCm)))
        // The estimate itself falls where there is no field data: magnetics have no say, confidence zeroed
        // (off in the tracking profile: unsurveyed places should be pure dead reckoning, not a loss)
        if let coast { conf *= exp(-coast / 2000) }
        else if config.zeroConfidenceOffMap && field.sample(at: p) == nil { conf = 0 }
        var unc = config.honestUncertainty && reportingUncertainty ? reportedUncertainty(at: p, clusterUnc: c.unc) : c.unc
        if config.sustainedClusterEvidence && reportingUncertainty && holdingAgainstFar {
            // The anchor is still dead-reckoning, but the local cluster lost support; navigation should not treat it as a reliable fix.
            unc = max(unc, config.lostUncertaintyCm)
        }
        if reportingUncertainty, wallProbe != nil { unc = max(unc, Self.wallProbeRadiusCm) }
        var e = MagneticEstimate(position: p,
                                 uncertaintyCm: max(unc, coastSigmaCm, coastHandoffSigmaCm ?? 0),
                                 confidence: conf, effectiveRatio: lastEffectiveRatio, updates: updateCount, converged: hasConverged)
        e.inertialCoasting = coast != nil
        e.wallMotionConstrained = activeWallMotionMap != nil
        e.wallProbeActive = wallProbe != nil
        e.positionChange = positionChange
        e.clusterUncertaintyCm = c.unc
        // Posterior heading is only computed when reporting externally (internal convergence / challenger decisions do not need it; saves a pass over particles)
        if reportingUncertainty, let hb = clusterHeadingBias(center: p) {
            e.headingBiasRad = hb.mean
            e.headingBiasSigmaRad = hb.sigma
            e.headingMultimodal = hb.multimodal
        }
        // Rooms: compute all room weights at once and report the heaviest room (not the room of the weighted mean point: with particles split between two rooms,
        // the mean may land in the corridor between them or closer to the wrong room, exactly the case the room-level fallback is for)
        if config.reportRoom, let g = walkable?.rooms {
            let m = roomMasses(in: g)
            let order = m.indices.filter { m[$0] > 0 }.sorted { m[$0] > m[$1] }
            if let r = order.first {
                e.roomId = g.rooms[r].id
                e.roomMass = m[r]
                e.roomOnly = e.roomMass < config.roomPointMassThreshold
                if order.count > 1 { e.roomRunnerUpId = g.rooms[order[1]].id; e.roomRunnerUpMass = m[order[1]] }
            }
        }
        return e
    }

    /// Diagnostics: up to `maxModes` posterior modes, heaviest first. Greedy: seed at the heaviest
    /// 2 m bin of the particles not yet claimed, refine the centre within `clusterRadiusCm`, claim them.
    /// `headingBias` is the weighted circular mean of the claimed particles' heading bias (radians).
    public func posteriorModes(maxModes: Int = 5) -> [(center: Point2, headingBias: Double, mass: Double)] {
        let n = xs.count
        guard n > 0 else { return [] }
        let mx = logw.max() ?? 0
        var w = (0..<n).map { exp(logw[$0] - mx) }
        let total = w.reduce(0, +)
        guard total > 0, total.isFinite else { return [] }
        let r2 = config.clusterRadiusCm * config.clusterRadiusCm
        var out: [(center: Point2, headingBias: Double, mass: Double)] = []
        for _ in 0..<maxModes {
            var mass: [Int: Double] = [:], sumX: [Int: Double] = [:], sumY: [Int: Double] = [:]
            for i in 0..<n where w[i] > 0 {
                let k = Int(ys[i] / 200) * 100_000 + Int(xs[i] / 200)
                mass[k, default: 0] += w[i]; sumX[k, default: 0] += w[i] * xs[i]; sumY[k, default: 0] += w[i] * ys[i]
            }
            guard let top = mass.max(by: { $0.value == $1.value ? $0.key > $1.key : $0.value < $1.value }),
                  top.value > 1e-6 * total else { break }
            var cx = sumX[top.key]! / top.value, cy = sumY[top.key]! / top.value
            for _ in 0..<3 {
                var sw = 0.0, sx = 0.0, sy = 0.0
                for i in 0..<n where w[i] > 0 {
                    let dx = xs[i] - cx, dy = ys[i] - cy
                    if dx * dx + dy * dy <= r2 { sw += w[i]; sx += w[i] * xs[i]; sy += w[i] * ys[i] }
                }
                if sw > 0 { cx = sx / sw; cy = sy / sw }
            }
            var sw = 0.0, sc = 0.0, ss = 0.0
            for i in 0..<n where w[i] > 0 {
                let dx = xs[i] - cx, dy = ys[i] - cy
                if dx * dx + dy * dy <= r2 {
                    sw += w[i]; sc += w[i] * cos(bias[i]); ss += w[i] * sin(bias[i]); w[i] = 0
                }
            }
            guard sw > 0 else { break }
            out.append((Point2(cx, cy), atan2(ss, sc), sw / total))
        }
        return out
    }

    /// Weighted circular statistics of heading offsets of particles in the main cluster (≤ clusterRadiusCm from center) (angles cannot be averaged arithmetically: ±179° would average to 0°).
    /// Multimodal: on a 36-bin (10°) histogram the ±30° window with the largest weight is the main peak; a window ≥ 90° from it with weight ≥ 0.2 makes it multimodal.
    func clusterHeadingBias(center: Point2) -> (mean: Double, sigma: Double, multimodal: Bool)? {
        guard !xs.isEmpty else { return nil }
        let mx = logw.max() ?? 0
        let r2 = config.clusterRadiusCm * config.clusterRadiusCm
        let nb = 36
        var hist = [Double](repeating: 0, count: nb)
        var sw = 0.0, sc = 0.0, ss = 0.0
        for i in xs.indices {
            let dx = xs[i] - center.x, dy = ys[i] - center.y
            guard dx * dx + dy * dy <= r2 else { continue }
            let w = exp(logw[i] - mx)
            let c = cos(bias[i]), s = sin(bias[i])
            sw += w; sc += w * c; ss += w * s
            var a = bias[i].truncatingRemainder(dividingBy: 2 * Double.pi)   // normalize to [−π, π)
            if a < -Double.pi { a += 2 * Double.pi } else if a >= Double.pi { a -= 2 * Double.pi }
            hist[min(Int((a + Double.pi) / (2 * Double.pi) * Double(nb)), nb - 1)] += w
        }
        guard sw > 0, sw.isFinite else { return nil }
        let r = min(max((sc * sc + ss * ss).squareRoot() / sw, 1e-12), 1)
        let sigma = (-2 * log(r)).squareRoot()
        // Weight of the ±30° window (7 bins)
        var win = [Double](repeating: 0, count: nb)
        for k in 0..<nb { for d in -3...3 { win[k] += hist[(k + d + nb) % nb] } }
        for k in 0..<nb { win[k] /= sw }
        let main = win.indices.max { win[$0] < win[$1] }!
        var second = 0.0
        for k in 0..<nb {
            let sep = min(abs(k - main), nb - abs(k - main))          // in bins, 1 bin = 10°
            if sep >= 9 { second = max(second, win[k]) }
        }
        return (atan2(ss, sc), sigma, second >= 0.2)
    }

    /// Reported 1σ (cm, see `ReportedUncertainty`): √(mean squared distance of all particles from p + (step spread shortfall · min(L, map side))²), no less than the in-cluster spread
    func reportedUncertainty(at p: Point2, clusterUnc: Double) -> Double {
        guard !xs.isEmpty else { return clusterUnc }
        let mx = logw.max() ?? 0
        var sw = 0.0, s2 = 0.0, m1 = 0.0, m2 = 0.0
        for i in xs.indices {
            let w = exp(logw[i] - mx)
            let dx = xs[i] - p.x, dy = ys[i] - p.y
            sw += w; s2 += w * (dx * dx + dy * dy); m1 += w * scale[i]; m2 += w * scale[i] * scale[i]
        }
        guard sw > 0, sw.isFinite else { return clusterUnc }
        let mean = m1 / sw
        let particleVar = max(m2 / sw - mean * mean, 0)
        let lever = min(sinceFixCm, (field.widthCm * field.heightCm).squareRoot())
        let model = max(config.reportScaleSigma * config.reportScaleSigma - particleVar, 0).squareRoot() * lever
        return max(clusterUnc, (s2 / sw + model * model).squareRoot())
    }

    /// Particle weight share per room (index = room id; particles outside any room count towards no room, but towards the total weight)
    func roomMasses(in g: RoomGraph) -> [Double] {
        let mx = logw.max() ?? 0
        var m = [Double](repeating: 0, count: g.rooms.count)
        var tot = 0.0
        for i in xs.indices {
            let w = exp(logw[i] - mx)
            tot += w
            if let r = g.roomIndex(at: Point2(xs[i], ys[i])) { m[r] += w }
        }
        return tot > 0 ? m.map { $0 / tot } : m
    }

    // MARK: Stationary freeze

    /// Stationary freeze in effect (after `freezeStationary`, before `releaseStationaryFreeze`): step does not push particles
    public private(set) var stationaryFrozen = false
    /// Displacement received while frozen (timestamped with the latest `noteStationaryTime`), replayed on unfreeze as needed
    private var frozenBuffer: [(t: Int64, d: Point2, walkingDirection: WalkingDirectionMotion?)] = []
    private var stationaryClockMs: Int64 = 0

    /// Stationary long enough (sitting / standing still in a room): particles gather towards the weighted centre of **their own room**, with weighted spread at most `stationaryFreezeSpreadCm`;
    /// afterwards step displacements do not push particles (false steps in a pocket while seated) until `releaseStationaryFreeze`.
    /// Only with `config.stationaryFreeze` on, converged, and (with a room graph) the heaviest room holding ≥ `stationaryFreezeMinRoomMass`;
    /// returns whether it froze. Particles are never moved to another room (no wall crossing, no forcing a 60/40 room dispute to 100/0), nor into walls / furniture.
    @discardableResult
    public func freezeStationary() -> Bool {
        guard config.stationaryFreeze, hasConverged, !stationaryFrozen, !xs.isEmpty else { return false }
        if let g = walkable?.rooms {
            guard let top = roomMasses(in: g).max(), top >= config.stationaryFreezeMinRoomMass else { return false }
        }
        let centers = roomCenters()
        let spread = weightedSpread(toCenters: centers)
        if spread > config.stationaryFreezeSpreadCm {
            rescaleParticles(centers: centers, factor: config.stationaryFreezeSpreadCm / spread)
        }
        stationaryFrozen = true
        straightHeadingMotion = StraightHeadingMotion()
        frozenBuffer.removeAll()
        return true
    }

    /// Getting up (really walking): lift the freeze and enlarge particle spread (relative to each room's centre) by `stationaryReleaseSpreadFactor` (particles that cannot get there stay);
    /// with `replaySinceMs`, replay the displacement received after that moment during the freeze (the first steps after getting up happen before "really walking" is decided and must not be lost).
    public func releaseStationaryFreeze(replaySinceMs: Int64? = nil) {
        guard stationaryFrozen else { return }
        stationaryFrozen = false
        rescaleParticles(centers: roomCenters(), factor: config.stationaryReleaseSpreadFactor)
        let buf = frozenBuffer
        frozenBuffer.removeAll()
        if let since = replaySinceMs {
            let recent = buf.filter { $0.t >= since }
            let d = recent.reduce(Point2.zero) { $0 + $1.d }
            let motion = recent.reduce(nil as WalkingDirectionMotion?) { accumulated, item in
                item.walkingDirection?.merging(accumulated) ?? accumulated
            }
            if d.length > 0 { step(delta: d, feature: nil, walkingDirection: motion) }
        }
    }

    /// Tells positioning "what time it is" (displacement buffered while frozen is timestamped with it; called by `feedStationary`)
    public func noteStationaryTime(_ tMs: Int64) { stationaryClockMs = tMs }

    /// Each particle → weighted centre of its room (if the centre lies in a wall / furniture / another room, take the heaviest particle in that room so it is walkable);
    /// without a room graph, everything uses the estimate
    private func roomCenters() -> [Point2] {
        guard let g = walkable?.rooms else {
            let c = estimate(reportingUncertainty: false).position
            return [Point2](repeating: c, count: xs.count)
        }
        let none = g.rooms.count
        let mx = logw.max() ?? 0
        var sw = [Double](repeating: 0, count: none + 1)
        var sx = sw, sy = sw
        var best = [(w: Double, p: Point2)](repeating: (-1, .zero), count: none + 1)
        var rid = [Int](repeating: none, count: xs.count)
        for i in xs.indices {
            let p = Point2(xs[i], ys[i])
            let r = g.roomIndex(at: p) ?? none
            rid[i] = r
            let w = exp(logw[i] - mx)
            sw[r] += w; sx[r] += w * p.x; sy[r] += w * p.y
            if w > best[r].w { best[r] = (w, p) }
        }
        var cs = [Point2](repeating: .zero, count: none + 1)
        // Particles not in any room cell (doorways, wall gaps) gather towards the estimate
        cs[none] = estimate(reportingUncertainty: false).position
        for r in cs.indices where sw[r] > 0 && r != none {
            let c = Point2(sx[r] / sw[r], sy[r] / sw[r])
            let ok = (walkable?.isWalkable(c) ?? true) && (r == none || g.roomIndex(at: c) == r)
            cs[r] = ok ? c : best[r].p
        }
        return rid.map { cs[$0] }
    }

    private func weightedSpread(toCenters cs: [Point2]) -> Double {
        let mx = logw.max() ?? 0
        var sw = 0.0, s2 = 0.0
        for i in xs.indices {
            let w = exp(logw[i] - mx)
            let dx = xs[i] - cs[i].x, dy = ys[i] - cs[i].y
            sw += w; s2 += w * (dx * dx + dy * dy)
        }
        return sw > 0 ? (s2 / sw).squareRoot() : 0
    }

    /// Weighted RMS distance (cm) of particles from c
    public func weightedSpread(around c: Point2) -> Double {
        let mx = logw.max() ?? 0
        var sw = 0.0, s2 = 0.0
        for i in xs.indices {
            let w = exp(logw[i] - mx)
            let dx = xs[i] - c.x, dy = ys[i] - c.y
            sw += w; s2 += w * (dx * dx + dy * dy)
        }
        return sw > 0 ? (s2 / sw).squareRoot() : 0
    }

    /// Multiplies each particle's offset from its own centre by factor. When the new position is not walkable or changes rooms: gathering falls back to the centre (walkable, same room), enlarging stays in place
    private func rescaleParticles(centers cs: [Point2], factor: Double) {
        let g = walkable?.rooms
        for i in xs.indices {
            let old = Point2(xs[i], ys[i]), c = cs[i]
            var p = Point2(c.x + (old.x - c.x) * factor, c.y + (old.y - c.y) * factor)
            p = Point2(min(max(p.x, 0), field.widthCm), min(max(p.y, 0), field.heightCm))
            var ok = walkable?.isWalkable(p) ?? true
            if ok, let g, g.roomIndex(at: p) != g.roomIndex(at: old) { ok = false }
            if !ok { p = factor < 1 ? c : old }
            xs[i] = p.x
            ys[i] = p.y
        }
    }
}
