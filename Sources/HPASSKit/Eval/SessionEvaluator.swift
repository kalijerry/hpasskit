import Foundation

/// Positioning accuracy of one test session. Reference track = the session's own survey track (ARKit + aisle snapping); positioning = cold-start magnetic (+ BLE).
/// The magnetic map and BLE fingerprints are built only from survey sessions; test sessions are not included (no self-testing).
public struct EvalReport: Codable {
    public var session: String
    public var medianCm: Double?
    public var p90Cm: Double?
    public var within1m: Double?
    public var jumps: Int
    public var firstFixM: Double?
    public var pathM: Double
    public var points: Int
    public var usedBLE: Bool
    /// Share of confident fixes with error over 5 m ("wrong but confident", the most harmful case)
    public var wrongFixShare: Double?
    /// Number of BLE cross-check rejections and re-searches
    public var crossCheckResets: Int = 0
    /// Only points whose reference position is inside the magnetic map coverage (within 1.5 m of a cell with data): removes the effect of walking where no survey went
    public var inMapMedianCm: Double?
    public var inMapP90Cm: Double?
    public var inMapWithin1m: Double?
    /// Share of the reference track inside the magnetic map coverage
    public var inMapShare: Double?
    /// Error of every fixed point (cm), used when aggregating sessions
    public var errorsCm: [Double] = []
    /// `.pdrIMU` + carry motion model: per-mode step scales learned by the inertial engine at the end of replay (what the app stores and restores next time, see StepScaleStore)
    /// and how many online calibrations it absorbed. hpass-eval --carry-k passes each one on to the next in time order
    public var learnedStepScales: [String: Double]?
    public var stepScaleAbsorbed: Int?
    /// --carry-k: index of this session in the time-ordered replay of one venue (0 = first, no learned K yet)
    public var sequenceIndex: Int?
    /// Number of points on the reference track (including unfixed ones), for positioning coverage
    public var refPoints: Int = 0
    /// One to one with errorsCm: reported 1σ uncertainty (cm; −1 = none), for uncertainty calibration
    public var uncertaintiesCm: [Double] = []
    /// Path walked by estimate / reference between consecutive confident scoring points (cm) and the number of estimate jumps > 3 m (see `LocalizationEvaluator`), measuring jumps / jitter
    public var estPathCm: Double = 0
    public var refPathFixCm: Double = 0
    public var bigJumps: Int = 0
    /// Whole-replay IMU summary; no event times or raw samples. Absent from reports that did not use the IMU.
    public var walkingDirectionDiagnostics: WalkingDirectionDiagnostics?

    public var line: String {
        func f(_ v: Double?) -> String { v.map { String(format: "%.0f", $0) } ?? "—" }
        return "\(session)\tmedian \(f(medianCm)) cm\tP90 \(f(p90Cm)) cm\t≤1m \(within1m.map { "\(Int($0 * 100))%" } ?? "—")"
            + "\tjumps \(jumps)\tfirst fix \(firstFixM.map { String(format: "%.1f m", $0) } ?? "none")\twalked \(Int(pathM)) m"
            + "\twrong fix \(wrongFixShare.map { "\(Int($0 * 100))%" } ?? "—")"
            + (usedBLE ? "\t+BLE (cross-check re-searches \(crossCheckResets))" : "")
            + "\n    └ surveyed area only (\(inMapShare.map { "\(Int($0 * 100))%" } ?? "—") of track): median \(f(inMapMedianCm)) cm\tP90 \(f(inMapP90Cm)) cm\t≤1m \(inMapWithin1m.map { "\(Int($0 * 100))%" } ?? "—")"
    }
}

private func pct(_ a: [Double], _ q: Double) -> Double? {
    guard !a.isEmpty else { return nil }
    let s = a.sorted()
    return s[min(Int(Double(s.count - 1) * q + 0.5), s.count - 1)]
}

public enum SessionEvaluator {
    /// Bias calibrated by the app at recording time, used only if |B| after removing it is in the normal geomagnetic range (same rule as `SurveyMapBuilder.features`);
    /// replay subtracts it from the raw magnetometer = live positioning when the app has a saved bias
    public static func usableAppBias(_ s: SurveySession) -> (Double, Double, Double)? {
        guard let b = s.appBias, !s.raw.isEmpty,
              HardIronCheck.medianField(raw: s.raw.map { $0.v }, bias: [b.0, b.1, b.2]).map(HardIronCheck.plausibleUT.contains) == true
        else { return nil }
        return b
    }

    /// How the map is built
    public enum MapBuild {
        /// Exactly like the cloud build (hpass-build): MultiSessionFusion.buildProduction: three-pass fusion (global offset solve, independent of session order),
        /// tag-anchored track correction when a tag table / shelf signs exist, quality screening (failing windows / sessions unused), field map from the main connected component only
        case production
        /// The fusion core of the same pipeline (same code): global offset solve + tag-anchored correction, **without** quality screening and
        /// **without** excluding components disconnected from the main one (each component aligned on its own, not to each other). Evaluation uses this by default.
        /// Reason (measured on a public dataset, nightly Lab): those survey tracks were not collected with overlap between pieces; 101 tracks form 23–33 components,
        /// keeping only the main one drops about 36% of the cells; quality screening compares the field against other sessions, which sit in mutually unaligned components,
        /// so 36 of 101 tracks fail entirely. Both measure the collection protocol, not positioning.
        /// Which sessions the cloud excludes: BuiltMaps.offMain (printed by hpass-eval); use .production to measure the cloud package itself
        case fusion
        /// The phone's "build magnetic map": sessions added one by one, each aligned only to the data already added (result depends on order)
        case sequential
    }

    public struct BuiltMaps {
        public var field: MagneticFieldMap
        public var ble: BLEFingerprintMap?
        /// Wi-Fi fingerprints (built only when buildMaps gets withWiFi; nil without wifi.csv in the sessions)
        public var wifi: WiFiFingerprintMap?
        /// Build reports of sessions that went into the magnetic map (production: only passing sessions in the main component)
        public var reports: [SurveySessionReport]
        /// Number of connected components among passing sessions (always 1 for sequential)
        public var components: Int = 1
        /// Sessions that failed quality screening and are unused (name + reason; only production screens)
        public var rejected: [(name: String, reason: String)] = []
        /// Passing sessions disconnected from the main component, unused by the field map (only .production excludes)
        public var magExcluded: [String] = []
        /// Passing sessions outside the main component (excluded by the cloud build)
        public var offMain: [String] = []
        /// 3-axis map + 3-axis survey samples (only when buildMaps gets withVector and it is a small room map)
        public var vector: VectorPrior?
    }

    public enum BuildError: Error { case noUsableSession }

    /// Build the magnetic map + BLE fingerprints from survey sessions. By default the same pipeline as the cloud build (see MapBuild.production / .fusion); BLE fingerprints use the aligned tracks
    /// and screened readings of passing sessions (including disconnected ones), as hpass-build does.
    /// - tagPositions: tag location table (same as hpass-build --tag-locations); empty = none
    /// - withWiFi: also build Wi-Fi fingerprints from each session's wifi.csv (positions from the same aligned track as BLE)
    public static func buildMaps(sessions: [URL], map: StoreMap, mode: MapBuild = .fusion,
                                 tagPositions: [String: Point2] = [:], withWiFi: Bool = false,
                                 withVector: Bool = false) throws -> BuiltMaps {
        let bb = BLEFingerprintBuilder(widthCm: map.width, heightCm: map.height)
        let wb = WiFiFingerprintBuilder()
        func wifiMap() -> WiFiFingerprintMap? { withWiFi && wb.count > 0 ? wb.build() : nil }
        switch mode {
        case .sequential:
            let b = SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: map.crosses)
            var reps: [SurveySessionReport] = []
            for u in sessions {
                let s = try SurveySessionLoader.load(u, mapOriginOffsetCm: map.originOffsetCm)
                let r = b.add(s)
                _ = bb.add(samples: SurveySessionLoader.loadBLE(u), track: r.track)
                if withWiFi { wb.add(scans: WiFiScan.group(SurveySessionLoader.loadWiFi(u)), track: r.track) }
                reps.append(r)
            }
            let ble = bb.build()
            return BuiltMaps(field: b.build(), ble: ble.tags.count >= 20 ? ble : nil, wifi: wifiMap(), reports: reps)
        case .production, .fusion:
            var loaded: [SurveySession] = [], bles: [[BLESample]] = [], signs: [[SignSample]] = []
            for u in sessions {
                loaded.append(try SurveySessionLoader.load(u, mapOriginOffsetCm: map.originOffsetCm))
                bles.append(SurveySessionLoader.loadBLE(u))
                signs.append(SignSample.load(u))
            }
            let fusion = MultiSessionFusion(map: map)
            guard let pb = fusion.buildProduction(loaded, ble: bles, signs: signs, tagPositions: tagPositions,
                                                                     options: mode == .production ? MultiSessionFusion.ProductionOptions.cloud
                                                                         : MultiSessionFusion.ProductionOptions(qualityGate: false, mainComponentOnly: false)) else {
                throw BuildError.noUsableSession
            }
            for (k, track) in pb.all.tracks.enumerated() where k < pb.keptBLE.count { _ = bb.add(samples: pb.keptBLE[k], track: track) }
            if withWiFi {
                for (k, track) in pb.all.tracks.enumerated() where k < pb.keptIndices.count {
                    wb.add(scans: WiFiScan.group(SurveySessionLoader.loadWiFi(sessions[pb.keptIndices[k]])), track: track)
                }
            }
            let ble = bb.build()
            var built = BuiltMaps(field: pb.magnetic.field, ble: ble.tags.count >= 20 ? ble : nil, wifi: wifiMap(), reports: pb.magnetic.reports,
                                  components: pb.components,
                                  rejected: pb.quality.filter { !$0.kept }.map { ($0.name, $0.reason ?? "") },
                                  magExcluded: pb.magExcluded, offMain: pb.offMain)
            if withVector, map.crosses.isEmpty, map.width * map.height <= MagneticVectorField.maxAreaCm2 {
                // Same as hpass-build: positioned 3-axis samples from route segments → 3-axis map
                let export = SurveySegmentExport.build(mapId: "eval", fusion: fusion, sessions: loaded, rigid: pb.rigid,
                                                       autoRigid: pb.autoRigid, segmentAuto: pb.segmentAuto, quality: pb.quality,
                                                       edits: nil, walkable: walkable(map), samePlaceBiases: pb.samePlaceBiases)
                let excluded = Set(pb.magExcluded)
                if let field = MagneticVectorField.build(map: map, export: export, excluding: excluded) {
                    built.vector = VectorPrior(field: field, surveys: MagneticVectorField.surveys(from: export, excluding: excluded))
                }
            }
            return built
        }
    }

    /// Map calibration of the tracking likelihood (`TrackingCalibration`): survey sessions split into two folds by index parity; one fold builds the map, the other walks its own reference track
    /// (truth.csv if present, otherwise aligned by its own anchors) comparing a reading every 50 cm with the map; both folds together calibrate. Same in hpass-build.
    /// nil with fewer than 2 sessions or when it cannot be calibrated (too few windows / no metre-level information in the map).
    /// Cost: two extra map builds + one feature-pipeline replay per survey session (no positioning); done offline, never on the phone.
    public static func trackingCalibration(sessions: [URL], map: StoreMap, mode: MapBuild = .fusion,
                                           tagPositions: [String: Point2] = [:]) -> TrackingCalibration.Result? {
        guard sessions.count >= 2 else { return nil }
        let every = MagneticConfig().updateDistanceCm
        var folds: [TrackingCalibration.Fold] = []
        for k in 0..<2 {
            let held = sessions.indices.filter { $0 % 2 == k }.map { sessions[$0] }
            let rest = sessions.indices.filter { $0 % 2 != k }.map { sessions[$0] }
            guard let f = try? buildMaps(sessions: rest, map: map, mode: mode, tagPositions: tagPositions).field else { continue }
            let seqs = held.compactMap { u in
                (try? residualSamples(dir: u, field: f, map: map, everyCm: every))?
                    .map { TrackingCalibration.Sample(feature: $0.feature, reference: $0.reference) }
            }
            folds.append(.init(field: f, sequences: seqs))
        }
        return TrackingCalibration.calibrate(folds: folds)
    }

    /// - Parameter rooms: with units (rooms / corridors) in the map, use the room-constrained version (walls block, doors connect, room ids; see `RoomGraph`)
    public static func walkable(_ map: StoreMap, rooms: Bool = false) -> WalkableMap? {
        if rooms, map.crosses.isEmpty, let w = WalkableMap(roomsOf: map) { return w }
        if !map.crosses.isEmpty { return WalkableMap(crosses: map.crosses, widthCm: map.width, heightCm: map.height) }
        if !map.floor.isEmpty {
            return WalkableMap(floor: map.floor, obstacles: map.motionObstacles, widthCm: map.width, heightCm: map.height)
        }
        return nil
    }

    /// Read truth.csv (t_ms,x_cm,y_cm). nil when absent
    static func loadTruth(_ dir: URL) -> [(tMs: Int64, p: Point2)]? {
        guard let text = try? String(contentsOf: dir.appendingPathComponent("truth.csv"), encoding: .utf8) else { return nil }
        let out = text.split(separator: "\n").dropFirst().compactMap { l -> (tMs: Int64, p: Point2)? in
            let r = l.split(separator: ",")
            guard r.count >= 3, let t = Int64(r[0]), let x = Double(r[1]), let y = Double(r[2]) else { return nil }
            return (t, Point2(x, y))
        }
        return out.count > 1 ? out.sorted { $0.tMs < $1.tMs } : nil
    }

    /// Replay one test session: feed IMU, raw magnetometer, BLE and ARKit poses in time order and compare with the reference track
    /// Config for tracking from a known start (`oracleStart`): the product's tracking profile + command-line overrides. The cold-start convergence gate belongs to cold start only
    /// and is always off here (even if a command-line override turns it on).
    /// - headingKnown: start heading known (tracking-tier heading offset spread with a ~10° prior); false = full circle (starting in a pocket / bag, phone-to-walking angle unknown)
    public static func oracleTrackingConfig(odometry: OdometrySource, headingKnown: Bool = true, mapAreaM2: Double? = nil,
                                            configure: ((inout MagneticConfig) -> Void)? = nil) -> MagneticConfig {
        var cfg = MagneticConfig.tracking(odometry: odometry, headingKnown: headingKnown, mapAreaM2: mapAreaM2)
        configure?(&cfg)
        cfg.clearColdStartGate()
        return cfg
    }

    /// Where the particle filter's motion comes from
    public enum MotionSource: String {
        /// arkit_pose.csv in the session (ARKit poses, or synthetic drifting poses from a public dataset). Default, old behaviour
        case poses
        /// Real IMU (imu.csv) through FusionEngine dead reckoning, configured like the app's live positioning page (`FusionEngine.live`, compass off);
        /// increments of the dead-reckoned position drive the particle filter (`ShadowLocalizer.odometryStep`); arkit_pose.csv is unused (may contain only a header)
        case pdrIMU = "pdr-imu"
    }

    /// How the start heading is given with a known start (`oracleStart`)
    public enum StartHeading: String {
        /// Direction of the first 1.5 m of the truth track (as hpass-replay does). Assumes phone-to-walking angle δ≈0: only valid for hand-held reading data (public ILC)
        case truth
        /// No heading: particle headings spread over the full circle (pocket / bag / swinging with unknown δ; evaluation must not leak the true heading to the filter)
        case unknown
    }

    /// One row per scoring time during replay (hpass-eval --track-out → office metrics script)
    public struct TrackPoint {
        public var tMs: Int64
        /// Latest filter estimate; nil = no estimate yet
        public var estimate: Point2?
        /// Confident (the app would show the position)
        public var converged: Bool
        public var uncertaintyCm: Double?
        public var reference: Point2
        public var hasReference = true
        public var published = false
        public var forcedReset = false
        /// Motion tick's actual correction branch, not a reason carried over from a cached estimate.
        public var positionChange: MagneticPositionChange? = nil
        public var inertialCoasting = false
        public var sequenceCandidates: [Point2] = []
        public var sequenceHandoff = false
        /// The guarded three-axis cold-start assist handed a verified pose to the filter.
        public var vectorHandoff = false
        /// Posterior modes (x, y, heading bias rad, mass), only with `recordPosteriorModes`.
        public var posteriorModes: [(x: Double, y: Double, headingBias: Double, mass: Double)] = []
        public var sequenceEndpointCount = 0
        public var sequenceRetrievalStatus = "inactive"
        public var sequenceRetrievalMethod = "none"
        public var sequenceSearchIndex: Int?
        public var sequenceSearchPoses = 0
        public var sequenceSearchElapsedMs: Double?
        /// Estimated room (with reportRoom on) and room confidence
        public var roomId: String? = nil
        public var roomMass: Double = 0
        /// Carry mode from the inertial engine (with `--carry-motion`; otherwise unknown)
        public var carryMode: CarryMode = .unknown
        /// Frozen as stationary at this moment
        public var frozen = false
        /// Pure dead-reckoned position (`.pdrIMU`: inertial engine output, from the true start and start heading when known; diagnostics)
        public var odometry: Point2? = nil
        /// Confidence reported by the filter (diagnostics)
        public var confidence: Double? = nil
        /// Diagnostics (computed only with `SessionEvaluator.trackDiagnostics`, one extra pass over particles per tick): position spread of all particles (cm),
        /// circular standard deviation of heading offsets (degrees), weighted median / standard deviation of step scales
        public var spreadCm: Double? = nil
        public var headingSpreadDeg: Double? = nil
        /// Motion diagnostics for this particle prediction; nil on ticks without one.
        public var wallHits: Int? = nil
        public var wallTrials: Int? = nil
        /// Categorical motion sample for the aggregate-only office replay.
        public var wallMotionClass: String? = nil
        public var scaleMedian: Double? = nil
        public var scaleSigma: Double? = nil
        /// Weighted histogram of heading offsets (12 bins, −180°…180°)
        public var headingHistogram: [Double]? = nil
        /// Weighted RMS distance of all particles from the reported position (cm)
        public var spreadAroundEstimateCm: Double? = nil
        /// Weighted mean position of all particles
        public var particleMean: Point2? = nil
        /// Step K currently in effect in the inertial engine (`.pdrIMU`; diagnostics)
        public var stepK: Double? = nil
    }

    /// Include particle-spread diagnostics in the per-point track (hpass-eval --diag-out). Off by default: one extra pass over particles per tick
    nonisolated(unsafe) public static var trackDiagnostics = false
    /// Compass for cold start (real step counting): compass bearing of map +y (°, see `MapBearingEstimator.estimateDeclination`).
    /// Legacy profile only: the inertial engine uses the compass, half the particles trust the compass direction, half the full circle (MagneticEngine.makeColdStart). nil = unused
    nonisolated(unsafe) public static var coldCompassDeclinationDeg: Double?
    /// Compass while tracking from a known start too (experimental, hpass-eval --track-compass): the inertial engine is slowly pulled towards this map +y compass bearing. nil = unused
    nonisolated(unsafe) public static var trackCompassDeclinationDeg: Double?
    /// Spread of the start prior with a known start (cm, experimental, hpass-eval --start-spread): simulates "entering at a door" (≈ 3 m) or "coarse GPS before entering" (≈ 10 m).
    /// nil = the tracking profile's `TrackingProfile.startSpreadCm`
    nonisolated(unsafe) public static var oracleStartSpreadCm: Double?

    /// Inertial engine for `.pdrIMU` replay: the same config as the app's live positioning page (`FusionEngine.live`, compass off), **without aisle constraints**
    /// (its output only feeds increments to the particle filter, see `FusionConfig.live`).
    static func replayFusion(start: Point2, headingRad: Double, carryMotion: Bool, stepLengthScale: Double = 1,
                             mapAreaM2: Double? = nil) -> FusionEngine {
        FusionEngine.live(corridors: [], start: start, headingRad: headingRad, compass: false, stepLengthScale: stepLengthScale,
                          carryMotion: carryMotion, mapAreaM2: mapAreaM2)
    }

    /// Replay of visual-odometry step-K calibration (hpass-eval --carry-k --vio-k): run a session with ARKit poses (survey, or positioning with camera assist)
    /// wired as in the app: the inertial engine (carry motion model) starts from the K learned in `initial`; each ARKit pose is paired with the latest inertial position and fed to
    /// `StepScaleCalibrator.observeVisualOdometry`. Returns the per-posture K at the end and the number of updates. No particle filter, no map.
    public static func learnStepScalesFromVIO(dir: URL, initial: [CarryMode: Double]) throws
        -> (scales: [CarryMode: Double], updates: Int, ratios: [Double]) {
        let s = try SurveySessionLoader.load(dir, requireAnchors: false)
        guard !s.poses.isEmpty else { return (initial, 0, []) }
        let f = replayFusion(start: .zero, headingRad: 0, carryMotion: true)
        if !initial.isEmpty { f.setLearnedStepScales(initial) }
        let cal = StepScaleCalibrator()
        var ratios: [Double] = []
        var last: Point2?
        var pi = 0
        for x in s.imu {
            // ARKit poses before this IMU sample: pair each with the latest inertial position at that time
            while pi < s.poses.count, s.poses[pi].tMs <= x.tMs {
                let p = s.poses[pi]
                if let q = last, cal.observeVisualOdometry(tMs: p.tMs, ar: p.a, trackingNormal: p.normal, pdr: q, engine: f) != nil,
                   let r = cal.lastVIORatio { ratios.append(r) }
                pi += 1
            }
            if let out = f.process(x) { last = out.position }
        }
        return (f.learnedStepScales, cal.vioUpdates, ratios)
    }

    /// Direction of the truth track after walking `minCm` from the start (radians, 0 = map +y, dx = sin); nil if it never gets that far
    static func truthHeading(_ ref: [(tMs: Int64, p: Point2)], minCm: Double = 150) -> Double? {
        guard let r0 = ref.first, let far = ref.first(where: { $0.p.distance(to: r0.p) >= minCm }) else { return nil }
        return atan2(far.p.x - r0.p.x, far.p.y - r0.p.y)
    }

    public static func acceptanceReference(dir: URL, map: StoreMap) throws -> [(tMs: Int64, p: Point2)] {
        if let truth = Self.loadTruth(dir) { return truth }
        let session = try SurveySessionLoader.load(dir, mapOriginOffsetCm: map.originOffsetCm)
        // Corridor clipping in the external scorer must see actual anchor-aligned poses.
        let builder = SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: [])
        return builder.prepare(session).0.track
    }

    public enum BlindReplayError: LocalizedError {
        case requiresUnseededIMU
        case warmStartRequiresForcedLoss
        case invalidWarmStart

        public var errorDescription: String? {
            switch self {
            case .requiresUnseededIMU:
                return "Blind replay requires IMU motion with no oracle, radio, or reused step-scale inputs."
            case .warmStartRequiresForcedLoss:
                return "A controlled warm start requires blind replay with a forced loss timestamp."
            case .invalidWarmStart:
                return "warm_start.csv must have an x_cm,y_cm header and exactly one finite position within the map."
            }
        }
    }

    private static func loadRecoveryWarmStart(_ dir: URL, map: StoreMap) throws -> Point2 {
        let url = dir.appendingPathComponent("warm_start.csv")
        guard let text = try? String(contentsOf: url, encoding: .utf8) else { throw BlindReplayError.invalidWarmStart }
        let lines = text.split(whereSeparator: \.isNewline)
        guard lines.count == 2, lines[0] == "x_cm,y_cm" else { throw BlindReplayError.invalidWarmStart }
        let columns = lines[1].split(separator: ",", omittingEmptySubsequences: false)
        guard columns.count == 2, let x = Double(columns[0]), let y = Double(columns[1]),
              x.isFinite, y.isFinite, x >= 0, x <= map.width, y >= 0, y <= map.height else {
            throw BlindReplayError.invalidWarmStart
        }
        return Point2(x, y)
    }

    public static func evaluate(dir: URL, map: StoreMap, field: MagneticFieldMap, ble: BLEFingerprintMap?,
                                walkable: WalkableMap?, crossCheck: Bool = true,
                                configure: ((inout MagneticConfig) -> Void)? = nil, seed: UInt64 = 1,
                                refTagPositions: [String: Point2]? = nil, oracleStart: Bool = false,
                                odometry: OdometrySource = .pdr, coldStartGate: Bool = false,
                                wifi: WiFiFingerprintMap? = nil, motion: MotionSource = .poses,
                                startHeading: StartHeading = .truth,
                                carryMotion: Bool = false, stationaryFreeze: Bool = false,
                                walkingDirectionEnabled: Bool = false, startupStrideAdaptation: Bool = false,
                                stepLengthScale: Double = 1, learnedStepScales: [CarryMode: Double] = [:],
                                scaleDiagnostics: Bool = false, motionDiagnostics: Bool = false, posteriorStepScale: Bool = false,
                                noReference: Bool = false, blindTrack: Bool = false, resetAtMs: Int64? = nil, recoveryWarmStart: Bool = false,
                                sequenceRetrievalDiagnostics: Bool = false, recordPosteriorModes: Bool = false,
                                sequenceAuditMinimumDistanceCm: Double = 0,
                                onSequenceAudit: ((Int64, Int64?, SequenceRetrievalAudit) -> Void)? = nil,
                                vectorPrior: VectorPrior? = nil,
                                onTrack: ((TrackPoint) -> Void)? = nil) throws -> EvalReport {
        // Public benchmark / blind sessions: a truth.csv (t_ms,x_cm,y_cm) in the session is the reference track directly (poses are synthetic or absent and cannot be aligned);
        // no anchors.csv is needed then (blind-test phones do not build maps and have no anchors)
        if blindTrack && (motion != .pdrIMU || oracleStart || ble != nil || wifi != nil || !learnedStepScales.isEmpty) {
            throw BlindReplayError.requiresUnseededIMU
        }
        if recoveryWarmStart && (!blindTrack || resetAtMs == nil) { throw BlindReplayError.warmStartRequiresForcedLoss }
        if resetAtMs != nil && !blindTrack { throw BlindReplayError.requiresUnseededIMU }
        let warmStart: Point2? = recoveryWarmStart ? try Self.loadRecoveryWarmStart(dir, map: map) : nil
        // No-reference replay skips scoring; blind replay additionally loads only sensors.
        let skipReference = noReference || blindTrack
        let truth = skipReference ? nil : Self.loadTruth(dir)
        let s = try SurveySessionLoader.load(dir, requireAnchors: truth == nil && !skipReference,
                                             mapOriginOffsetCm: map.originOffsetCm, sensorOnly: blindTrack)
        // Reference track: this session's own alignment (its anchors and aisle snapping only, no field); corrected once more by tags when tag positions are given
        // (when the survey track drifts mid-way, the uncorrected reference itself is wrong)
        let refB = SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: map.crosses)
        var ref = skipReference ? [] : (truth ?? refB.add(s).track)
        if !skipReference, truth == nil, let tp = refTagPositions, !map.crosses.isEmpty,
           let (fn, _) = TagTrajectoryCorrector(tagPositions: tp).solve(track: ref, ble: SurveySessionLoader.loadBLE(dir)) {
            let b2 = SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: map.crosses)
            b2.correction = fn
            ref = b2.prepare(s).0.track
        }
        func refAt(_ t: Int64) -> Point2? {
            var lo = 0, hi = ref.count - 1
            guard hi > 0, t >= ref[0].tMs, t <= ref[hi].tMs else { return nil }
            while hi - lo > 1 { let m = (lo + hi) / 2; if ref[m].tMs <= t { lo = m } else { hi = m } }
            return t - ref[lo].tMs > 300 ? nil : ref[lo].p  // ignore reference points more than 300 ms older than the query
        }
        let pdr = motion == .pdrIMU
        let mapAreaM2 = map.width * map.height / 10_000
        // Cold-start profile by map bounding area (as on the app's live page: stronger search on small venues, see SmallMapColdStart);
        // with a known start it is replaced by the tracking profile right below, so it is not passed (no extra cold-start particle spread; same random sequence as before)
        let sh = ShadowLocalizer(field: field, walkable: walkable, useRawMag: blindTrack || !s.raw.isEmpty, configure: configure, seed: seed,
                                coldStartGate: coldStartGate, visualOdometry: !pdr,
                                mapAreaM2: oracleStart || recoveryWarmStart ? nil : mapAreaM2)
        if pdr && wifi == nil { sh.enablePositioningNormCheck() }
        sh.localizer.captureWallHits = motionDiagnostics
        // Dictionary iteration order cannot decide among equal-mass modes in paired blind replays.
        sh.localizer.stableClusterTies = blindTrack
        if blindTrack {
            // Start-of-recording calibration is available causally. Avoid a plausibility
            // check over the full held-out trace; without metadata the shadow learns online.
            sh.fixedBias = s.appBias.flatMap { b in b.0.isFinite && b.1.isFinite && b.2.isFinite ? b : nil }
        } else {
            sh.fixedBias = Self.usableAppBias(s)
        }
        sh.localizer.coldSequenceDiagnostics = blindTrack && (resetAtMs == nil || sequenceRetrievalDiagnostics)
            && (onTrack != nil || onSequenceAudit != nil)
        sh.captureSequenceObservationTimes = onSequenceAudit != nil
        sh.bleMap = ble
        sh.crossCheckEnabled = crossCheck
        // Real step counting: rerun FusionEngine.live from imu.csv gyro and gravity; the fused heading of track.csv is not read,
        // nor heading_deg or quaternion yaw in imu.csv. Compass-free cold start begins at the map centre with relative heading 0;
        // only the legacy profile may enable the magnetic compass and particle heading prior. A known start's true heading is only for the oracle benchmark.
        // - Aisle constraints off (no corridors): with increments only, projecting onto aisles at an arbitrary absolute position / heading would clip or freeze them (review);
        // - start heading is reset at the first reference point: in blind sessions the IMU starts before the reference (tapping, putting the phone in a pocket, turning to start),
        //   and that pre-roll yaw must not become a constant heading error for every later step (review).
        // - carryMotion: carry-independent motion model + particles re-spread by carry mode (wired as in the app) + online step-K calibration;
        // - stationaryFreeze: still when the inertial engine says not moving; freeze after staying still long enough in a room, thaw after a few steps (StationaryFreezeDetector)
        var fusion: FusionEngine?
        var seedAt: (p: Point2, h: Double?)?
        let calibrator = StepScaleCalibrator()
        calibrator.learnFromPosterior = posteriorStepScale
        var freezeDet = StationaryFreezeDetector()
        var reachedRef = false
        if pdr {
            if let start = warmStart {
                fusion = Self.replayFusion(start: start, headingRad: 0, carryMotion: carryMotion,
                                           stepLengthScale: stepLengthScale, mapAreaM2: mapAreaM2)
                var config = oracleTrackingConfig(odometry: .pdr, headingKnown: false, mapAreaM2: mapAreaM2, configure: configure)
                config.uniformHeadingWhenUnknown = true
                sh.localizer.config = config
                sh.localizer.reset(start: start, spreadCm: TrackingProfile.startSpreadCm, headingUnknown: true)
            } else if oracleStart, let r0 = ref.first {
                let h = startHeading == .truth ? Self.truthHeading(ref) : nil
                let config = oracleTrackingConfig(odometry: odometry, headingKnown: h != nil,
                                                  mapAreaM2: mapAreaM2, configure: configure)
                if !config.compassFreeHeading, let decl = Self.trackCompassDeclinationDeg {
                    fusion = FusionEngine.live(corridors: [], start: r0.p, headingRad: h ?? 0, compass: true,
                                               stepLengthScale: stepLengthScale, declinationDeg: decl, carryMotion: carryMotion)
                } else {
                    fusion = Self.replayFusion(start: r0.p, headingRad: h ?? 0, carryMotion: carryMotion,
                                               stepLengthScale: stepLengthScale,
                                               mapAreaM2: config.compassFreeHeading ? mapAreaM2 : nil)
                }
                seedAt = (r0.p, h)
                sh.localizer.config = config
                sh.localizer.reset(start: r0.p, spreadCm: Self.oracleStartSpreadCm ?? TrackingProfile.startSpreadCm, headingUnknown: h == nil)
            } else if !blindTrack, (!sh.localizer.config.compassFreeHeading || wifi != nil), let decl = Self.coldCompassDeclinationDeg {
                fusion = FusionEngine.live(corridors: [], start: Point2(map.width / 2, map.height / 2), headingRad: nil, compass: true,
                                           stepLengthScale: stepLengthScale, declinationDeg: decl, carryMotion: carryMotion)
                sh.localizer.reset(start: nil, headingUnknown: true, priorFraction: 0.5)
            } else {
                fusion = Self.replayFusion(start: Point2(map.width / 2, map.height / 2), headingRad: 0, carryMotion: carryMotion,
                                           stepLengthScale: stepLengthScale,
                                           mapAreaM2: sh.localizer.config.compassFreeHeading ? mapAreaM2 : nil)
            }
            if let f = fusion {
                f.config.walkingDirectionPDR = walkingDirectionEnabled && f.config.turnAwarePDR
                f.config.startupStrideAdaptation = startupStrideAdaptation
            }
            if carryMotion, let f = fusion {
                // The app restores the phone's stored per-mode K at every positioning start (StepScaleStore → setLearnedStepScales); evaluation defaults to empty = first use
                if !learnedStepScales.isEmpty { f.setLearnedStepScales(learnedStepScales) }
                // Events before the reference track starts do not re-spread (the known start prior is given at the first reference point); announce the current mode at the first reference point
                let preserveHeading = f.config.walkingDirectionPDR
                f.onCarryEvent = { ev in
                    if reachedRef { _ = sh.localizer.apply(ev, preserveHeading: preserveHeading) }
                }
            }
        }
        // "Tracking" mode with known start and heading (benchmark only, no cold start):
        // rotate the pose frame into map coordinates with the first 8 m of the reference track; particles start at the true start.
        // Use the same tracking profile as the live page (MagneticConfig.tracking, by motion source), with the same start spread
        // (TrackingProfile.startSpreadCm), so the product's tracking behaviour is what is measured; command-line configure still applies last
        var poseRot = (c: 1.0, s: 0.0)
        if !pdr, oracleStart, let r0 = ref.first, let pi0 = s.poses.firstIndex(where: { $0.tMs >= r0.tMs }) {
            let a0 = s.poses[pi0].a
            if let pj = s.poses[pi0...].firstIndex(where: { $0.a.distance(to: a0) >= 800 }),
               let rj = ref.first(where: { $0.tMs >= s.poses[pj].tMs }) {
                let da = s.poses[pj].a - a0, dm = rj.p - r0.p
                let phi = atan2(dm.y, dm.x) - atan2(da.y, da.x)
                poseRot = (cos(phi), sin(phi))
                sh.localizer.config = oracleTrackingConfig(odometry: odometry, mapAreaM2: mapAreaM2, configure: configure)
                sh.localizer.reset(start: r0.p, spreadCm: TrackingProfile.startSpreadCm, headingUnknown: false)
            }
        }
        // Wi-Fi cold start (--wifi, Android only can scan): used when there is no known start
        var wifiScans: [WiFiScan] = []
        if let w = wifi, !oracleStart {
            sh.enableWiFi(w, odometry: odometry, configure: configure)
            wifiScans = WiFiScan.group(SurveySessionLoader.loadWiFi(dir))
        }
        // 3-axis cold start: only for cold start (no start given); arbitrary PDR origin, unknown heading; a verified 3-axis pose is mixed into the particles once
        let vectorAssist: VectorColdStartAssist? = pdr && !oracleStart && warmStart == nil
            ? vectorPrior.flatMap { VectorColdStartAssist(prior: $0, map: map) } : nil
        if pdr && carryMotion { sh.localizer.config.carryModeAdaptive = true }
        if pdr && stationaryFreeze { sh.localizer.config.stationaryFreeze = true }
        let bleSamples = ble == nil ? [] : SurveySessionLoader.loadBLE(dir)
        enum Ev { case imu(IMUSample), raw(Int64, (Double, Double, Double)), ble(BLESample), wifi(WiFiScan), pose(SurveySession.Pose) }
        var evs: [(Int64, Int, Ev)] = []
        evs.reserveCapacity(s.imu.count + s.raw.count + s.poses.count + bleSamples.count + wifiScans.count)
        for x in s.imu { evs.append((x.tMs, 0, .imu(x))) }
        for x in s.raw { evs.append((x.tMs, 1, .raw(x.tMs, x.v))) }
        for x in bleSamples { evs.append((x.tMs, 2, .ble(x))) }
        for x in wifiScans { evs.append((x.tMs, 2, .wifi(x))) }
        // With real step counting, poses do not move particles (the session may contain only a header)
        if !pdr { for x in s.poses { evs.append((x.tMs, 3, .pose(x))) } }
        evs.sort { $0.0 != $1.0 ? $0.0 < $1.0 : $0.1 < $1.1 }
        let ev = LocalizationEvaluator()
        var inMapErr: [Double] = []
        var refTotal = 0, refInMap = 0
        func score(_ est: MagneticEstimate, _ r: Point2) {
            ev.add(estimate: est, reference: r)
            let covered = field.sample(at: r) != nil
            refTotal += 1
            if covered { refInMap += 1 }
            if covered && est.converged { inMapErr.append(est.position.distance(to: r)) }
        }
        // Write a track row at every motion tick (pose / inertial output); when the filter did not update this tick, use its latest estimate
        var auditedSequence = false
        func track(_ t: Int64, odometry: Point2? = nil, forcedReset: Bool = false,
                   positionChange: MagneticPositionChange? = nil, didUpdateLocalizer: Bool = false) {
            if !auditedSequence, let onSequenceAudit,
               let audit = sh.localizer.sequenceAudit(minimumDistanceCm: sequenceAuditMinimumDistanceCm) {
                auditedSequence = true
                onSequenceAudit(t, sh.lastSequenceSampleMs, audit)
            }
            guard let cb = onTrack else { return }
            let r = refAt(t)
            guard skipReference || r != nil else { return }
            let e = sh.estimate
            var tp = TrackPoint(tMs: t, estimate: e?.position, converged: e?.converged ?? false,
                                uncertaintyCm: e?.uncertaintyCm,
                                reference: r ?? (blindTrack ? .zero : Point2(.nan, .nan)), hasReference: r != nil,
                                published: e.map { $0.converged && !$0.roomOnly } ?? false, forcedReset: forcedReset,
                                roomId: e?.roomId, roomMass: e?.roomMass ?? 0,
                                carryMode: fusion?.carryMode ?? .unknown, frozen: sh.localizer.stationaryFrozen, odometry: odometry)
            tp.positionChange = positionChange
            tp.inertialCoasting = e?.inertialCoasting ?? false
            tp.confidence = e?.confidence
            tp.sequenceCandidates = sh.localizer.sequenceDiagnostics()
            tp.sequenceHandoff = sh.localizer.sequenceHandoffOccurred
            tp.vectorHandoff = sh.localizer.vectorHandoffOccurred
            if recordPosteriorModes {
                tp.posteriorModes = sh.localizer.posteriorModes().map { ($0.center.x, $0.center.y, $0.headingBias, $0.mass) }
            }
            if sequenceRetrievalDiagnostics {
                tp.sequenceEndpointCount = sh.localizer.sequenceEndpointCount
                tp.sequenceRetrievalStatus = sh.localizer.sequenceRetrievalStatus
                tp.sequenceRetrievalMethod = sh.localizer.sequenceRetrievalMethod
                tp.sequenceSearchIndex = sh.localizer.sequenceSearchIndex
                tp.sequenceSearchPoses = sh.localizer.sequenceSearchPoses
                tp.sequenceSearchElapsedMs = sh.localizer.sequenceSearchElapsedMs
            }
            if Self.trackDiagnostics {
                let ws = sh.localizer.weightedSpread(), ss = sh.localizer.scaleStatistics()
                tp.spreadCm = ws.spreadCm
                tp.particleMean = ws.mean
                tp.headingSpreadDeg = ws.headingSpreadDeg
                tp.scaleMedian = ss.median
                tp.scaleSigma = ss.sigma
                tp.headingHistogram = sh.localizer.headingBiasHistogram(bins: 12)
                if let p = e?.position { tp.spreadAroundEstimateCm = sh.localizer.weightedSpread(around: p) }
            }
            if motionDiagnostics, didUpdateLocalizer, let wall = sh.localizer.lastWallHits {
                tp.wallHits = wall.hits
                tp.wallTrials = wall.trials
                if tp.headingSpreadDeg == nil { tp.headingSpreadDeg = sh.localizer.weightedSpread().headingSpreadDeg }
                if let motion = sh.localizer.lastWallMotion {
                    tp.wallMotionClass = [
                        motion.contact?.obstacle.rawValue ?? "none",
                        motion.contact?.approach.rawValue ?? "none",
                        motion.slideAttempted ? "1" : "0",
                        motion.lateralAttempted ? "1" : "0",
                        motion.belowGlobalRetryGate ? "1" : "0",
                    ].joined(separator: ":")
                }
            }
            if scaleDiagnostics, odometry != nil {
                let st = sh.localizer.scaleStatistics()
                tp.scaleMedian = st.median
                tp.scaleSigma = st.sigma
                tp.stepK = fusion?.effectiveStepLengthK
            }
            cb(tp)
        }
        var lastFused: Point2?
        var lastRawV: (t: Int64, v: (Double, Double, Double))?
        var resetPending = resetAtMs
        for (_, _, e) in evs {
            switch e {
            case .imu(var x):
                sh.imu(x, useCalibratedBeforeRaw: blindTrack)
                // When the app has a saved bias, the field fed to the inertial engine = raw − bias (not the iOS calibrated value)
                if let b = sh.fixedBias, let r = lastRawV, abs(r.t - x.tMs) <= 30 {
                    x.mx = r.v.0 - b.0; x.my = r.v.1 - b.1; x.mz = r.v.2 - b.2
                }
                vectorAssist?.imu(x)
                guard let f = fusion, let out = f.process(x) else { continue }
                if let pending = resetPending, out.tMs >= pending {
                    resetPending = nil
                    sh.forceReplayLoss()
                    lastRawV = nil
                    freezeDet = StationaryFreezeDetector()
                    lastFused = out.position
                    reachedRef = true
                    track(out.tMs, odometry: out.position, forcedReset: true)
                    continue
                }
                // Displacement before the reference track starts (blind sessions: the seconds of tapping and pocketing the phone) does not move particles: the known start is the first reference point
                if let r0 = ref.first, out.tMs < r0.tMs { lastFused = out.position; continue }
                if !reachedRef {
                    reachedRef = true
                    if let s0 = seedAt {
                        // Known start: reset the start and start heading at the first reference point (the pre-roll yaw is not carried over)
                        f.setInitialPosition(s0.p, headingRad: s0.h)
                        seedAt = nil
                        lastFused = s0.p
                    } else {
                        lastFused = out.position
                    }
                    if carryMotion { sh.localizer.setCarryMode(f.activeCarryMode, respread: false) }
                    track(out.tMs, odometry: lastFused)
                    continue
                }
                let d = lastFused.map { out.position - $0 } ?? .zero
                lastFused = out.position
                if stationaryFreeze {
                    sh.localizer.feedStationary(&freezeDet, tMs: out.tMs, still: !out.isMoving, stepCount: out.stepCount)
                }
                let est = sh.odometryStep(delta: d, tMs: out.tMs, walkingDirection: out.walkingDirection)
                if let assist = vectorAssist,
                   let pose = assist.tick(tMs: out.tMs, pdrPosition: out.position, stepCount: out.stepCount),
                   !sh.localizer.vectorHandoffOccurred, !(sh.estimate?.converged ?? false) {
                    sh.localizer.offerVectorHandoff(position: pose.endpoint, headingRad: pose.yawDeg * .pi / 180,
                                                    poseScale: pose.scale)
                }
                if let est, let r = refAt(out.tMs) { score(est, r) }
                if carryMotion { calibrator.step(deltaCm: d.length, engine: f, localizer: sh.localizer) }
                track(out.tMs, odometry: out.position, positionChange: est?.positionChange, didUpdateLocalizer: est != nil)
            case .raw(let t, let v):
                sh.rawMag(tMs: t, v)
                lastRawV = (t, v)
            case .ble(let b): sh.bleReading(tMs: b.tMs, id: b.id, rssi: b.rssi)
            case .wifi(let w): sh.wifiScan(w)
            case .pose(let p):
                let pa = Point2(p.a.x * poseRot.c - p.a.y * poseRot.s, p.a.x * poseRot.s + p.a.y * poseRot.c)
                let est = sh.pose(a: pa, normal: p.normal, tMs: p.tMs)
                if let est, let r = refAt(p.tMs) { score(est, r) }
                // Poses (rotated only, not translated into the map) as "pure dead reckoning" for --odo-out: diagnostics use only their path / displacement ratios
                track(p.tMs, odometry: scaleDiagnostics ? pa : nil, positionChange: est?.positionChange,
                      didUpdateLocalizer: est != nil)
            }
        }
        var rep = EvalReport(session: dir.lastPathComponent, medianCm: ev.percentile(0.5), p90Cm: ev.percentile(0.9),
                          within1m: ev.within1m, jumps: ev.jumps, firstFixM: ev.firstFixPathCm.map { $0 / 100 },
                          pathM: ev.pathCm / 100, points: ev.errors.count, usedBLE: ble != nil,
                          wrongFixShare: ev.errors.isEmpty ? nil : Double(ev.errors.filter { $0 > 500 }.count) / Double(ev.errors.count),
                          crossCheckResets: sh.crossCheckResets,
                          inMapMedianCm: pct(inMapErr, 0.5), inMapP90Cm: pct(inMapErr, 0.9),
                          inMapWithin1m: inMapErr.isEmpty ? nil : Double(inMapErr.filter { $0 <= 100 }.count) / Double(inMapErr.count),
                          inMapShare: refTotal > 0 ? Double(refInMap) / Double(refTotal) : nil)
        rep.errorsCm = ev.errors
        rep.refPoints = refTotal
        rep.uncertaintiesCm = ev.uncertainties
        rep.estPathCm = ev.estPathCm
        rep.refPathFixCm = ev.refPathFixCm
        rep.bigJumps = ev.bigJumps
        rep.walkingDirectionDiagnostics = fusion?.walkingDirectionDiagnostics
        if carryMotion, let f = fusion {
            rep.learnedStepScales = Dictionary(uniqueKeysWithValues: f.learnedStepScales.map { ($0.key.rawValue, $0.value) })
            rep.stepScaleAbsorbed = calibrator.absorbed
        }
        return rep
    }

    /// Diagnostics: in a test session, take the measured features every `everyCm` (same pipeline as positioning) and compare with the map at the reference position.
    /// Used to calibrate the tracking profile's observation noise from actual residuals (see MagneticConfig.trackingLikelihood). Only sessions with truth.csv.
    public struct ResidualSample {
        public var tMs: Int64
        public var pathCm: Double
        public var feature: MagneticFeature
        /// Mean / standard deviation of the map at the reference position; nil = no data there
        public var mean: MagneticFeature?
        public var sigma: MagneticFeature?
        /// Reference position (map coordinates, cm)
        public var reference: Point2 = .zero
    }

    /// - map: when given, sessions without truth.csv (own survey sessions, leave-one-out) use their own alignment (anchors + aisle snapping) as reference, as evaluate does
    public static func residualSamples(dir: URL, field: MagneticFieldMap, map: StoreMap? = nil, everyCm: Double = 50) throws -> [ResidualSample] {
        let truth = Self.loadTruth(dir)
        let s = try SurveySessionLoader.load(dir, requireAnchors: truth == nil, mapOriginOffsetCm: map?.originOffsetCm ?? .zero)
        var ref: [(tMs: Int64, p: Point2)]
        if let truth { ref = truth } else if let map {
            ref = SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: map.crosses).add(s).track
        } else { return [] }
        guard ref.count > 1 else { return [] }
        func refAt(_ t: Int64) -> Point2? {
            var lo = 0, hi = ref.count - 1
            guard hi > 0, t >= ref[0].tMs, t <= ref[hi].tMs else { return nil }
            while hi - lo > 1 { let m = (lo + hi) / 2; if ref[m].tMs <= t { lo = m } else { hi = m } }
            return t - ref[lo].tMs > 300 ? nil : ref[lo].p
        }
        let sh = ShadowLocalizer(field: field, walkable: nil, useRawMag: !s.raw.isEmpty)
        sh.fixedBias = Self.usableAppBias(s)
        enum Ev { case imu(IMUSample), raw(Int64, (Double, Double, Double)), pose(SurveySession.Pose) }
        var evs: [(Int64, Int, Ev)] = []
        for x in s.imu { evs.append((x.tMs, 0, .imu(x))) }
        for x in s.raw { evs.append((x.tMs, 1, .raw(x.tMs, x.v))) }
        for x in s.poses { evs.append((x.tMs, 3, .pose(x))) }
        evs.sort { $0.0 != $1.0 ? $0.0 < $1.0 : $0.1 < $1.1 }
        var out: [ResidualSample] = []
        var lastA: Point2?, path = 0.0, nextAt = everyCm
        for (_, _, e) in evs {
            switch e {
            case .imu(let x): sh.imu(x)
            case .raw(let t, let v): sh.rawMag(tMs: t, v)
            case .pose(let p):
                guard p.normal else { lastA = nil; continue }
                if let l = lastA, p.a.distance(to: l) < 300 { path += p.a.distance(to: l) }
                lastA = p.a
                guard path >= nextAt else { continue }
                nextAt = path + everyCm
                guard let f = sh.latestFeature, let r = refAt(p.tMs) else { continue }
                let m = field.sample(at: r)
                out.append(ResidualSample(tMs: p.tMs, pathCm: path, feature: f, mean: m?.mean, sigma: m?.sigma, reference: r))
            }
        }
        return out
    }
}
