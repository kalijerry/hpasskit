import Foundation
import HPASSKit

// Positioning accuracy evaluation: build sessions produce the field map + BLE fingerprints; test sessions are replayed from a cold start and compared with their own survey trajectories.
//
//   swift run -c release hpass-eval --map map.json --build s1,s2 --test t1,t2 [--no-ble] [--json report.json]
//
// Session directories need imu.csv, arkit_pose.csv, anchors.csv (the survey session format); mag_raw.csv / ble.csv are optional.
//
//   --motion poses|pdr-imu        particle filter motion: poses (default) / real IMU step dead reckoning (same FusionEngine config as the App's live positioning page)
//   --start-heading truth|unknown start heading for a known start (--oracle-start): direction of the first 1.5 m of truth (default) / spread over the full circle
//   --no-reference               cold-start step replay reads no truth and does not crop to the reference span; CSV reference columns stay empty
//   --track-out track.csv         one row per motion tick with estimate + reference (used by tools/lab/office_metrics.py)
//   --vector-forward-audit       replay the 3-axis shortlist and later independent evidence through the on-device pipeline; output is for offline scoring only
//   --vector-retrieval-audit     feed only surveyed vectors and blind-test sensor windows from the on-device pipeline; check candidate retrieval
//   --sequence-audit-out audit.json  bounded retrieval and offline exhaustive search for the first ready magnetic window of a blind test
//   --sequence-audit-min-cm cm  take the first ready window only after this much accumulated inertial path
//   --sequence-audit-field-out field.json  full-precision magnetic map for the audit only
//   --sequence-geometry-in windows.json --sequence-geometry-out scores.json  offline shape comparison; the map must contain magField
//   --sequence-offset-audit-in windows.json --sequence-offset-audit-out scores.json  offline offset-prior comparison at a fixed whole-map pose
//   --magnetic-waypoint-in timestamps.json --magnetic-waypoint-out features.json  replay sensors and magnetic features only
//   --carry-motion                with pdr-imu: carry-agnostic motion model + particle respawn on carry-mode change + online step-scale K calibration (same wiring as the App)
//   --walking-direction           explicitly enable the blended estimate in the small-map compass-free PDR profile (default keeps #109)
//   --stationary-freeze           with pdr-imu: enable stationary freeze (stationary when inertial says not moving; for sitting still in the office, use with --rooms)
//   --dr-dump dr.csv              diagnostic: pure step dead reckoning on --test only (start / heading from the reference track), CSV per tick, for tools/bench/dr_decompose.py
//   --residuals res.csv           only export test-session residuals \"measured feature vs map at reference position\" (with reference coordinates), no positioning;
//                                 sessions without truth.csv use their own anchor alignment as reference (leave-one-out, used by tools/bench/map_cv.py)
//   --field-out field.json        write the built field map (magField nodes)
//   --carry-k                     with pdr-imu + --carry-motion: carry the per-mode step scale K learned online across sessions like the App (StepScaleStore):
//                                 test sessions are replayed in start-time order; in run k each session starts from the K learned at the end of the previous one
//                                 (the first session starts from --k-state, or empty = first App use). The report carries sequenceIndex
//   --k-state k.json              initial / final state for --carry-k (one per run; read first if it exists, written back after replay): chains leave-one-out folds
//   --vio-k                       with --carry-k: after each test-session replay (camera off), learn K again from its own ARKit poses like the App's visual-odometry calibration
//                                 (what the App would learn had the camera-assisted mode been on; the App does not learn K while surveying) and pass it on. Do not use with synthetic poses (public datasets)
//   --posterior-k                 comparison: write the particle step-scale posterior into K the old way (StepScaleCalibrator.learnFromPosterior)
//   --startup-stride-adaptation   experimental: compensate the start-up stretch with confirmed gait information; off by default
//   --step-scale x                diagnostic: multiply inertial step length by x (FusionConfig.stepLengthScale)
//   --odo-out odo.csv             diagnostic: pure dead reckoning + reference + estimate + particle step-scale ratio and step K;
//                                 with particle prediction also heading spread and wall-hit proposal counts
//   --no-compass-free-heading     comparison: disable the small-map compass-free product profile and allow the old compass profile
//   --fill-radius cm / --gp-length cm / --fill gp|idw   field-map gap-filling experiment switches (default = product setting 150 / 100 / gp)
//   --no-tracking-calibration / --tracking-temperature T   map calibration of the tracking likelihood: none (old maps) / given temperature (default: two-fold cross-validation on build sessions)
//   --correlated-likelihood / --no-correlated-likelihood   force on / off the correlated-residual likelihood for Bz, Bh;
//                                 if neither is given, the product profile applies. Noise parameters are not fitted per site:
//   --c1-sigma-v µT  --c1-sigma-e µT  --c1-ell-cm cm  --c1-qb µT²/m  --c1-sigma-b0 µT
//   Pure-step, compass-free / BLE-free cold-start comparison: add --motion pdr-imu --no-cold-compass --no-ble to both arms.

func arg(_ name: String) -> String? {
    guard let i = CommandLine.arguments.firstIndex(of: name), i + 1 < CommandLine.arguments.count else { return nil }
    return CommandLine.arguments[i + 1]
}

let cli = CommandLine.arguments
if cli.contains("--vector-retrieval-audit") || cli.contains("--vector-forward-audit") {
    guard cli.count == 2 else {
        FileHandle.standardError.write(Data("Vector audit takes no other arguments.\n".utf8))
        exit(2)
    }
    do {
        try VectorRetrievalAudit.run(forward: cli[1] == "--vector-forward-audit")
        exit(0)
    } catch {
        FileHandle.standardError.write(Data("Vector audit failed.\n".utf8))
        exit(1)
    }
}
let blindTrack = cli.contains("--blind-track")
let coldSequence = arg("--cold-sequence") ?? "0"
let startupStrideAdaptation = cli.contains("--startup-stride-adaptation")
if startupStrideAdaptation && (arg("--motion") != "pdr-imu" || cli.contains("--step-scale")) {
    print("--startup-stride-adaptation requires --motion pdr-imu without --step-scale")
    exit(2)
}
let sequenceRetrievalDiagnostics = cli.contains("--sequence-retrieval-diagnostics")
// --posterior-modes: append a posterior_modes column to the track (x:y:heading bias rad:mass, |-separated, heaviest first)
let posteriorModesOut = cli.contains("--posterior-modes")
let sequenceAuditOut = arg("--sequence-audit-out")
let sequenceAuditMinimumDistance = arg("--sequence-audit-min-cm").flatMap(Double.init)
let resetAtMs = arg("--reset-at-ms").flatMap(Int64.init)
let recoveryWarmStart = cli.contains("--recovery-warm-start")
guard ["0", "1", "2", "3", "4", "5"].contains(coldSequence), !cli.contains("--cold-sequence") || arg("--cold-sequence") != nil else {
    print("--cold-sequence requires 0, 1, 2, 3, 4, or 5")
    exit(2)
}
guard !cli.contains("--reset-at-ms") || (resetAtMs != nil && blindTrack) else {
    print("--reset-at-ms requires an integer timestamp with --blind-track")
    exit(2)
}
guard !recoveryWarmStart || (blindTrack && resetAtMs != nil) else {
    print("--recovery-warm-start requires --blind-track and --reset-at-ms, with one warm_start.csv per test session")
    exit(2)
}
guard !cli.contains("--sequence-audit-out") || (sequenceAuditOut.map { !$0.hasPrefix("--") } == true
       && blindTrack && coldSequence == "0" && resetAtMs == nil && (arg("--runs") ?? "1") == "1") else {
    print("--sequence-audit-out requires a path, --blind-track, --cold-sequence 0, one run, and no forced reset")
    exit(2)
}
guard !cli.contains("--sequence-audit-min-cm") || (sequenceAuditOut != nil
    && sequenceAuditMinimumDistance.map { $0.isFinite && $0 >= 0 } == true) else {
    print("--sequence-audit-min-cm requires a nonnegative finite distance and --sequence-audit-out")
    exit(2)
}
if blindTrack && (arg("--motion") != "pdr-imu" || (arg("--track-out") == nil && sequenceAuditOut == nil) || !cli.contains("--no-ble")
    || ["--oracle-start", "--wifi", "--track-compass", "--cold-compass-deg", "--carry-k", "--k-state", "--vio-k",
        "--dr-dump", "--residual-out"].contains(where: cli.contains)) {
    print("--blind-track requires --motion pdr-imu, --no-ble, and --track-out or --sequence-audit-out, with no oracle or reference-motion options")
    exit(2)
}

func correlatedParameters() -> CorrelatedResidualModel.Parameters? {
    let args = CommandLine.arguments
    let enabled = args.contains("--correlated-likelihood")
    if enabled && args.contains("--no-correlated-likelihood") {
        print("cannot pass both --correlated-likelihood and --no-correlated-likelihood")
        exit(2)
    }
    let defaults = CorrelatedResidualModel.Parameters.exploratory
    var values = ["--c1-sigma-v": defaults.observationSigmaUT,
                  "--c1-sigma-e": defaults.mapErrorSigmaUT,
                  "--c1-ell-cm": defaults.correlationLengthCm,
                  "--c1-qb": defaults.biasVariancePerMeter,
                  "--c1-sigma-b0": defaults.initialBiasSigmaUT]
    for (i, key) in args.enumerated() where key.hasPrefix("--c1-") {
        guard enabled, values[key] != nil, i + 1 < args.count,
              let v = Double(args[i + 1]), v.isFinite else {
            print("parameter \(key) needs --correlated-likelihood and a valid number")
            exit(2)
        }
        values[key] = v
    }
    guard enabled else { return nil }
    guard let model = CorrelatedResidualModel.Parameters(observationSigmaUT: values["--c1-sigma-v"]!,
            mapErrorSigmaUT: values["--c1-sigma-e"]!, correlationLengthCm: values["--c1-ell-cm"]!,
            biasVariancePerMeter: values["--c1-qb"]!, initialBiasSigmaUT: values["--c1-sigma-b0"]!) else {
        print("C1 white noise and correlation length must be positive; other noise parameters must be non-negative")
        exit(2)
    }
    print("C1 magnetic likelihood: " + values.keys.sorted().map { "\($0) \(values[$0]!)" }.joined(separator: " "))
    return model
}

// Comma-separated session directories; an entry without imu.csv is treated as a parent of sessions and expanded into all subdirectories (public dataset benchmarks)
func list(_ s: String?) -> [URL] {
    (s ?? "").split(separator: ",").flatMap { part -> [URL] in
        let u = URL(fileURLWithPath: String(part))
        if FileManager.default.fileExists(atPath: u.appendingPathComponent("imu.csv").path) { return [u] }
        let kids = (try? FileManager.default.contentsOfDirectory(at: u, includingPropertiesForKeys: nil)) ?? []
        return kids.filter { FileManager.default.fileExists(atPath: $0.appendingPathComponent("imu.csv").path) }
            .sorted { $0.lastPathComponent < $1.lastPathComponent }
    }
}

if let path = arg("--magnetic-waypoint-in") {
    guard let output = arg("--magnetic-waypoint-out") else {
        print("--magnetic-waypoint-in requires --magnetic-waypoint-out")
        exit(2)
    }
    do {
        let data = try Data(contentsOf: URL(fileURLWithPath: path))
        let queries = try JSONDecoder().decode([MagneticWaypointAudit.Query].self, from: data)
        let results = try MagneticWaypointAudit.evaluate(queries)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        try encoder.encode(results).write(to: URL(fileURLWithPath: output), options: .atomic)
        exit(0)
    } catch {
        print("magnetic waypoint diagnostic failed: \(error)")
        exit(1)
    }
}
let pdrOnlyArea = arg("--pdr-only-area-m2").flatMap(Double.init)
if cli.contains("--pdr-only-area-m2") && (arg("--pdr-only-in") == nil
    || pdrOnlyArea.map({ $0.isFinite && $0 > 0 }) != true) {
    print("--pdr-only-area-m2 requires a positive finite area and --pdr-only-in")
    exit(2)
}
if let input = arg("--pdr-only-in") {
    guard let output = arg("--pdr-only-out"), arg("--map") == nil else {
        print("--pdr-only-in requires --pdr-only-out and takes only an IMU CSV")
        exit(2)
    }
    do {
        let rows = try DeadReckoningDump.runUnseeded(imuCSV: URL(fileURLWithPath: input), mapAreaM2: pdrOnlyArea)
        let csv = [DeadReckoningDump.csvHeader] + DeadReckoningDump.csvLines(session: "imu", rows: rows)
        try (csv.joined(separator: "\n") + "\n").write(toFile: output, atomically: true, encoding: .utf8)
        exit(0)
    } catch {
        print("Pure IMU replay failed")
        exit(1)
    }
}
guard let mapPath = arg("--map") else {
    print("usage: hpass-eval --map map.json --build session1,session2 --test session3,session4 [--no-ble] [--json out.json]")
    exit(2)
}
do {
    let correlatedLikelihood = correlatedParameters()
    let mapData = try Data(contentsOf: URL(fileURLWithPath: mapPath))
    let map = try StoreDataLoader.loadMap(mapData)
    if let input = arg("--sequence-persistence-in") {
        guard !blindTrack, let output = arg("--sequence-persistence-out"),
              let field = try StoreDataLoader.loadMagneticField(mapData) else {
            print("--sequence-persistence-in requires --sequence-persistence-out and an offline map with magField")
            exit(2)
        }
        let request = try JSONDecoder().decode(SequencePersistenceAudit.Request.self,
                                              from: Data(contentsOf: URL(fileURLWithPath: input)))
        let walkable = SessionEvaluator.walkable(map, rooms: cli.contains("--rooms"))
        let result = try SequencePersistenceAudit.evaluate(request, field: field, walkable: walkable, rooms: walkable?.rooms)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        try encoder.encode(result).write(to: URL(fileURLWithPath: output), options: .atomic)
        exit(0)
    }
    if let input = arg("--sequence-offset-audit-in") {
        guard !blindTrack, let output = arg("--sequence-offset-audit-out"),
              let field = try StoreDataLoader.loadMagneticField(mapData) else {
            print("--sequence-offset-audit-in requires --sequence-offset-audit-out and an offline map with magField")
            exit(2)
        }
        let request = try JSONDecoder().decode(SequenceOffsetAudit.Request.self,
                                              from: Data(contentsOf: URL(fileURLWithPath: input)))
        let result = try SequenceOffsetAudit.evaluate(request, field: field, walkable: SessionEvaluator.walkable(map))
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        try encoder.encode(result).write(to: URL(fileURLWithPath: output), options: .atomic)
        exit(0)
    }
    if let input = arg("--sequence-geometry-in") {
        guard !blindTrack, let output = arg("--sequence-geometry-out"),
              let field = try StoreDataLoader.loadMagneticField(mapData) else {
            print("--sequence-geometry-in requires --sequence-geometry-out and an offline map with magField")
            exit(2)
        }
        let request = try JSONDecoder().decode(SequenceGeometryAudit.Request.self,
                                              from: Data(contentsOf: URL(fileURLWithPath: input)))
        let useGeometryRooms = cli.contains("--rooms")
        let walkable = SessionEvaluator.walkable(map, rooms: useGeometryRooms)
        let results = try SequenceGeometryAudit.evaluate(request, field: field, walkable: walkable, rooms: walkable?.rooms)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        try encoder.encode(results).write(to: URL(fileURLWithPath: output), options: .atomic)
        exit(0)
    }
    if let path = arg("--reference-out") {
        let sessions = list(arg("--test"))
        guard !blindTrack, !sessions.isEmpty else { print("--reference-out requires --test sessions"); exit(2) }
        var rows = ["session,t_ms,x_cm,y_cm"]
        for dir in sessions {
            let label = "\"" + dir.lastPathComponent.replacingOccurrences(of: "\"", with: "\"\"") + "\""
            let points = try SessionEvaluator.acceptanceReference(dir: dir, map: map)
            guard points.count > 1 else { print("No reference path for \(dir.lastPathComponent)"); exit(2) }
            rows += points.map { "\(label),\($0.tMs),\($0.p.x),\($0.p.y)" }
        }
        try (rows.joined(separator: "\n") + "\n").write(toFile: path, atomically: true, encoding: .utf8)
        exit(0)
    }
    // Diagnostic: run only pure step dead reckoning for each --test session (no map build, no positioning), write each tick with the reference track to CSV (tools/bench/dr_decompose.py)
    if let dp = arg("--dr-dump") {
        var lines = [DeadReckoningDump.csvHeader]
        for t in list(arg("--test")) {
            let rows = try DeadReckoningDump.run(dir: t, map: map, carryMotion: CommandLine.arguments.contains("--carry-motion"))
            lines += DeadReckoningDump.csvLines(session: t.lastPathComponent, rows: rows)
        }
        try (lines.joined(separator: "\n") + "\n").write(toFile: dp, atomically: true, encoding: .utf8)
        print("pure dead reckoning written to \(dp)")
        exit(0)
    }
    let build = list(arg("--build")), test = list(arg("--test"))
    guard !build.isEmpty, !test.isEmpty else { print("both --build and --test are required"); exit(2) }
    let overlap = Set(build.map { $0.resolvingSymlinksInPath().standardizedFileURL })
        .intersection(test.map { $0.resolvingSymlinksInPath().standardizedFileURL })
    if blindTrack && !overlap.isEmpty { print("--blind-track requires disjoint build and test sessions"); exit(2) }
    if !overlap.isEmpty { print("⚠️ sessions in both build and test: \(overlap.map(\.lastPathComponent)); results will be optimistic") }
    // Tag position table: used during build like hpass-build to correct tracks / screen quality, and during test to correct reference tracks
    var refTags: [String: Point2]?
    if let p = arg("--tag-locations") ?? arg("--esl-locations"), let t = try? String(contentsOfFile: p, encoding: .utf8) {
        let locs = TagLocations.parse(t, map: map)
        var tp: [String: Point2] = [:]
        for e in locs { if let q = e.position { tp[e.id] = q } }
        refTags = tp
        print("reference tracks: corrected with tag anchors")
    }
    // By default the field map uses the fusion core of the cloud build pipeline (MultiSessionFusion.buildProduction): global offset solve + tag correction,
    // without quality screening and without dropping components disconnected from the main body (see SessionEvaluator.MapBuild.fusion);
    // --map-build production = exactly like the cloud (field map from the main component only); sequential = old phone-side sequential alignment
    let modes: [String: SessionEvaluator.MapBuild] = ["sequential": .sequential, "production": .production, "fusion": .fusion]
    let mapMode = modes[arg("--map-build") ?? "fusion"] ?? .fusion
    // --wifi: Wi-Fi cold start (only Android can scan Wi-Fi; see WiFiColdStartProfile), fingerprints built from build sessions' wifi.csv
    let useWiFi = CommandLine.arguments.contains("--wifi")
    // Field-map gap-filling experiment switches (default = product settings)
    if let v = arg("--fill-radius").flatMap(Double.init) { MagneticFieldBuilder.defaultFillRadiusCm = v }
    if let v = arg("--fill").flatMap(MagneticFieldBuilder.FillMethod.init(rawValue:)) { MagneticFieldBuilder.defaultFillMethod = v }
    if let v = arg("--gp-length").flatMap(Double.init) { MagneticFieldBuilder.defaultGPLengthCm = v }
    // --vector-cold-start: attach the 3-axis sequence at cold start (build sessions' 3-axis samples build the 3-axis map and coarse lookup; verified poses are mixed into the particles once)
    let useVectorColdStart = CommandLine.arguments.contains("--vector-cold-start")
    let built = try SessionEvaluator.buildMaps(sessions: build, map: map, mode: mapMode, tagPositions: refTags ?? [:],
                                               withWiFi: useWiFi, withVector: useVectorColdStart)
    var field = built.field
    let bleMap = built.ble
    // Map calibration of the tracking likelihood (same as hpass-build, see SessionEvaluator.trackingCalibration). Only known-start tracking uses it;
    // cold start skips it (saves time). --tracking-temperature T gives it directly (≤ 0 = none), --no-tracking-calibration = old map (no calibration)
    if let v = arg("--tracking-temperature").flatMap(Double.init) {
        field.trackingTemperature = v > 0 ? v : nil
    } else if CommandLine.arguments.contains("--oracle-start") && !CommandLine.arguments.contains("--no-tracking-calibration") {
        let cal = SessionEvaluator.trackingCalibration(sessions: build, map: map, mode: mapMode, tagPositions: refTags ?? [:])
        field.trackingTemperature = cal?.temperature
        let per = cal?.perDistance.map { String(format: "%.1f m: %d windows, LLR %.2f, T %.1f", $0.distanceCm / 100, $0.windows, $0.meanLLR, $0.temperature) }
        print("tracking likelihood calibration: " + (cal.map { String(format: "temperature %.1f", $0.temperature)
            + ($0.temperature <= TrackingCalibration.maxTemperature ? " (step tracking uses particle offset likelihood)" : " (above \(Int(TrackingCalibration.maxTemperature)), unchanged)") } ?? "not calibrated")
              + (per.map { "; " + $0.joined(separator: ", ") } ?? ""))
    }
    for r in built.reports {
        let off = r.offsetUT.map { String(format: ", offset |B| %+.1f Bz %+.1f Bh %+.1f µT", $0.total, $0.vertical, $0.horizontal) } ?? ""
        print("build \(r.name): \(r.samplesUsed) samples" + off + (r.warnings.isEmpty ? "" : ", ⚠️ \(r.warnings.joined(separator: "; "))"))
    }
    for x in built.rejected { print("build skips \(x.name): \(x.reason)") }
    if let f = field.flatness() {
        print(String(format: "field flatness: median 1 m undulation %.1f µT, %.0f%% of places < 2 µT", f.contrastMedianUT, f.flatShare * 100))
    }
    var summary = "Build: \(build.count) sessions, "
    summary += mapMode == .production ? "\(build.count - built.rejected.count) accepted" : "no quality screening"
    summary += ", \(built.components) connected components"
    if !built.offMain.isEmpty {
        summary += ", \(built.offMain.count) off the main body"
        summary += built.magExcluded.isEmpty ? " (still in the field map; the cloud build excludes them)" : " (not used in the field map)"
    }
    summary += ", field \(field.coveredCells) cells"
    if let v = built.vector { summary += ", 3-axis map \(v.field.supportedPatchCount) cells, coarse lookup \(v.indexCells.count) cells" } else if useVectorColdStart { summary += ", 3-axis map not built" }
    if let t = field.trackingTemperature { summary += String(format: ", tracking likelihood temperature %.1f", t) }
    print(summary)
    print("field map: \(field.coveredCells) cells with data; BLE fingerprint: \(bleMap.map { "\($0.tags.count) tags" } ?? "none")")
    if useWiFi {
        guard let w = built.wifi else { print("--wifi: no Wi-Fi scans (wifi.csv) in the build sessions"); exit(2) }
        print("Wi-Fi fingerprint: \(w.entries.count) scans")
    }
    if CommandLine.arguments.contains("--old-ble") { BLEAssist.defaultTagRanges = false }
    if CommandLine.arguments.contains("--no-pregate") { BLEAssist.defaultPreGate = false }
    if CommandLine.arguments.contains("--no-covgate") { BLEAssist.defaultCoverageGate = false }
    if CommandLine.arguments.contains("--fixed-ble-ranges") { BLEAssist.defaultLearnedRanges = false }
    if let r = bleMap?.learnedRanges {
        print("BLE tag ranges (learned, P90): " + r.map { "≥\(Int($0.minRssi)) dBm \(Int($0.rangeCm / 100)) m" }.joined(separator: ", "))
    }
    var ble = CommandLine.arguments.contains("--no-ble") ? nil : bleMap
    if ble != nil, let p = arg("--tag-locations") ?? arg("--esl-locations"), let t = try? String(contentsOfFile: p, encoding: .utf8) {
        ble = TagLocations.seededBLEMap(TagLocations.parse(t, map: map), learned: bleMap)
        print("BLE base map: tag position table + learned, \(ble!.tags.count) tags")
    }
    // Diagnostic: write the built field map (magField nodes)
    if let fp = arg("--field-out") {
        try JSONSerialization.data(withJSONObject: field.jsonObject()).write(to: URL(fileURLWithPath: fp))
    }
    if let fp = arg("--sequence-audit-field-out"), sequenceAuditOut != nil {
        try JSONSerialization.data(withJSONObject: SequenceGeometryAudit.fieldObject(field), options: [.sortedKeys])
            .write(to: URL(fileURLWithPath: fp), options: .atomic)
    }
    // Diagnostic: only export test-session residuals \"measured feature vs map at reference position\" (one per 50 cm), no positioning
    if let rp = arg("--residuals") {
        var csv = "session,t_ms,path_cm,f_total,f_vertical,f_horizontal,m_total,m_vertical,m_horizontal,s_total,s_vertical,s_horizontal,ref_x,ref_y" + "\n"
        func f3(_ v: MagneticFeature?) -> String {
            v.map { String(format: "%.3f,%.3f,%.3f", $0.total, $0.vertical, $0.horizontal) } ?? ",,"
        }
        for t in test {
            for r in try SessionEvaluator.residualSamples(dir: t, field: field, map: map) {
                csv += "\(t.lastPathComponent),\(r.tMs),\(String(format: "%.1f", r.pathCm)),\(f3(r.feature)),\(f3(r.mean)),\(f3(r.sigma)),"
                    + String(format: "%.1f,%.1f", r.reference.x, r.reference.y) + "\n"
            }
        }
        try csv.write(toFile: rp, atomically: true, encoding: .utf8)
        print("residuals written to \(rp)")
        exit(0)
    }
    // --rooms: office maps (with units / doors / walls) use the room constraint (no room change without a door) and carry the room in the estimate, see RoomGraph
    let useRooms = CommandLine.arguments.contains("--rooms")
    // --no-walkable: diagnostic; the particle filter ignores the walkable area (no wall hits, no corridor direction prior) to see the walls' effect on a quantity (e.g. the step-scale posterior)
    let walk = CommandLine.arguments.contains("--no-walkable") ? nil : SessionEvaluator.walkable(map, rooms: useRooms)
    if useRooms { print(walk?.rooms.map { "room constraint: \($0.rooms.count) units, \($0.doors.count) doors, \($0.openSeams) open boundaries without walls" } ?? "room constraint: map has no units, not used") }
    var out: [EvalReport] = []
    // The particle filter is random (plus dictionary iteration order differs each run), so single results vary a lot: --runs N runs N times (different seeds) and reports median and range
    let runs = max(Int(arg("--runs") ?? "1") ?? 1, 1)
    // Motion source (only affects the --oracle-start tracking profile, see MagneticConfig.tracking): vio = visual odometry, pdr = steps (default)
    let odoArg = arg("--odometry") ?? "pdr"
    guard let odometry = OdometrySource(rawValue: odoArg) else { print("--odometry must be vio or pdr"); exit(2) }
    if CommandLine.arguments.contains("--oracle-start") { print("tracking profile: \(odometry.rawValue)") }
    // Where particle motion comes from: poses = arkit_pose.csv (default, old behaviour; public datasets have synthetic drift);
    // pdr-imu = real IMU through FusionEngine step dead reckoning (same config as the App's live positioning page); arkit_pose.csv may be header-only
    let motionArg = arg("--motion") ?? "poses"
    guard let motion = SessionEvaluator.MotionSource(rawValue: motionArg) else { print("--motion must be poses or pdr-imu"); exit(2) }
    // Start heading for a known start: truth = direction of the first 1.5 m of truth (default; assumes phone-to-walk angle δ≈0, only true when held looking at the screen),
    // unknown = spread over the full circle (pocket / bag / swinging arm; does not leak the true heading to the filter)
    let noReference = CommandLine.arguments.contains("--no-reference")
    if noReference && (motion != .pdrIMU || CommandLine.arguments.contains("--oracle-start") || CommandLine.arguments.contains("--vio-k")) {
        print("--no-reference is only for cold-start step replay")
        exit(2)
    }
    let shArg = arg("--start-heading") ?? "truth"
    guard let startHeading = SessionEvaluator.StartHeading(rawValue: shArg) else { print("--start-heading must be truth or unknown"); exit(2) }
    // Only the old profile estimates the compass bearing from build sessions; --no-cold-compass can disable the old profile's compass on its own.
    let disableCompassFreeHeading = cli.contains("--no-compass-free-heading")
    let walkingDirectionEnabled = cli.contains("--walking-direction") && !cli.contains("--no-walking-direction")
    let oracleStart = cli.contains("--oracle-start")
    let compassFreeProfile = !disableCompassFreeHeading && (!useWiFi || oracleStart)
        && MagneticConfig.magOnlyColdStartAllowed(mapAreaM2: map.width * map.height / 10_000)
    let trackCompass = cli.contains("--track-compass")
    SessionEvaluator.oracleStartSpreadCm = arg("--start-spread").flatMap(Double.init)
    if motion == .pdrIMU, compassFreeProfile {
        print("heading: small-site compass-free product profile (" + (walkingDirectionEnabled ? "phone heading + walking offset" : "#109 phone-relative heading") + ")")
    } else if !blindTrack, motion == .pdrIMU, map.crosses.isEmpty, trackCompass || !oracleStart, !cli.contains("--no-cold-compass") {
        var ests: [(deg: Double, devDeg: Double, n: Int)] = []
        for d in build {
            guard let s = try? SurveySessionLoader.load(d, mapOriginOffsetCm: map.originOffsetCm) else { continue }
            let tr = SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: map.crosses).add(s).track
            if let e = MapBearingEstimator.estimateDeclination(session: s, track: tr, bias: SessionEvaluator.usableAppBias(s)) {
                ests.append(e)
                print(String(format: "  compass bearing %@: %.0f° (median deviation %.0f°, %d segments)", s.name, e.deg, e.devDeg, e.n))
            }
        }
        if let v = arg("--cold-compass-deg").flatMap(Double.init) {
            SessionEvaluator.coldCompassDeclinationDeg = v
        } else if let b = MapBearingEstimator.combine(ests, maxDevDeg: MapBearingEstimator.roomMaxDevDeg) {
            SessionEvaluator.coldCompassDeclinationDeg = b
        }
        if trackCompass { SessionEvaluator.trackCompassDeclinationDeg = SessionEvaluator.coldCompassDeclinationDeg; print("tracking compass: \(SessionEvaluator.trackCompassDeclinationDeg.map { String(format: "%.0f°", $0) } ?? "map has no bearing, not used")") }
        print("cold-start compass: " + (SessionEvaluator.coldCompassDeclinationDeg.map { String(format: "map +y bearing %.0f° (half the particles trust the compass)", $0) } ?? "not used (heading guessed over the full circle)"))
    }
    if motion == .pdrIMU { print("motion source: real IMU step dead reckoning (FusionEngine)" + (CommandLine.arguments.contains("--oracle-start") ? ", start heading \(startHeading.rawValue)" : "")) }
    // --track-out: one row per motion tick (session, run, time, estimate, confident or not, uncertainty, reference) for tools/lab/office_metrics.py
    let trackOut = arg("--track-out")
    // --odo-out: diagnostic; per motion tick pure dead reckoning + reference + filter estimate; heading / wall-hit diagnostics only on ticks with a real prediction.
    let odoOut = arg("--odo-out")
    // --diag-out: diagnostic; one row per motion tick with estimate + reference + confidence + particle spread / heading spread / step-scale ratio (one extra particle pass per tick, diagnostics only)
    let diagOut = arg("--diag-out")
    if diagOut != nil { SessionEvaluator.trackDiagnostics = true }
    var diagLines = ["session,run,t_ms,est_x,est_y,converged,unc_cm,ref_x,ref_y,confidence,spread_cm,heading_spread_deg,scale_median,scale_sigma,odo_x,odo_y,heading_hist,spread_est_cm,mean_x,mean_y"]
    var odoLines = ["session,run,t_ms,odo_x,odo_y,ref_x,ref_y,est_x,est_y,converged,unc_cm,scale_med,scale_sigma,step_k,jump_reason,heading_spread_deg,wall_hits,wall_trials,coasting,wall_motion"]
    let retrievalColumns = sequenceRetrievalDiagnostics
        ? ",sequence_endpoint_count,sequence_retrieval_status,sequence_retrieval_method,sequence_search_index,sequence_search_poses,sequence_search_elapsed_ms" : ""
    var trackLines = ["session,run,t_ms,est_x,est_y,converged,unc_cm,ref_x,ref_y,room_id,room_mass,carry_mode,frozen,published,forced_reset,sequence_candidates,sequence_handoff"
                      + retrievalColumns + ",vector_handoff" + (posteriorModesOut ? ",posterior_modes" : "")]
    struct SequenceAuditEntry: Encodable {
        let session: String
        let observationMs: Int64?
        let magneticSampleMs: Int64?
        let audit: SequenceRetrievalAudit?
    }
    var sequenceAuditEntries: [SequenceAuditEntry] = []
    let carryMotion = CommandLine.arguments.contains("--carry-motion")
    let stationaryFreeze = CommandLine.arguments.contains("--stationary-freeze")
    if motion == .pdrIMU && (carryMotion || stationaryFreeze) {
        print("motion model: " + [carryMotion ? "carry-agnostic (respawn by carry mode + online K calibration)" : nil, stationaryFreeze ? "stationary freeze" : nil].compactMap { $0 }.joined(separator: ", "))
    }
    // --carry-k: test sessions sorted by start time (first imu.csv timestamp); each run passes on the K it learned
    let carryK = CommandLine.arguments.contains("--carry-k")
    let vioK = CommandLine.arguments.contains("--vio-k")
    let fixedStepScale = arg("--step-scale").flatMap(Double.init) ?? 1
    struct KState: Codable { var sessions = 0; var runs: [String: [String: Double]] = [:] }
    var kState = KState()
    let kStatePath = arg("--k-state")
    if let p = kStatePath, let d = FileManager.default.contents(atPath: p), let st = try? JSONDecoder().decode(KState.self, from: d) {
        kState = st
    }
    func firstImuMs(_ u: URL) -> Int64 {
        guard let txt = try? String(contentsOf: u.appendingPathComponent("imu.csv"), encoding: .utf8) else { return 0 }
        let lines = txt.split(separator: "\n", maxSplits: 2)
        return lines.count > 1 ? Int64(lines[1].split(separator: ",").first ?? "") ?? 0 : 0
    }
    let orderedTest = carryK ? test.sorted { (firstImuMs($0), $0.lastPathComponent) < (firstImuMs($1), $1.lastPathComponent) } : test
    if carryK { print("carry K across sessions: \(orderedTest.count) test sessions replayed in time order (\(kState.sessions) replayed before)") }
    for (ti, t) in orderedTest.enumerated() {
        var rs: [EvalReport] = []
        for k in 0..<runs {
            let kIn: [CarryMode: Double] = carryK
                ? Dictionary(uniqueKeysWithValues: (kState.runs[String(k + 1)] ?? [:]).compactMap { kv in CarryMode(rawValue: kv.key).map { ($0, kv.value) } })
                : [:]
            var auditEntry = SequenceAuditEntry(session: t.lastPathComponent, observationMs: nil, magneticSampleMs: nil, audit: nil)
            var r = try SessionEvaluator.evaluate(dir: t, map: map, field: field, ble: ble, walkable: walk,
                                                  crossCheck: !CommandLine.arguments.contains("--no-crosscheck"), configure: { cfg in
                if let correlatedLikelihood { cfg.correlatedLikelihood = correlatedLikelihood }
                else if cli.contains("--no-correlated-likelihood") { cfg.correlatedLikelihood = nil }
                if CommandLine.arguments.contains("--offset") { cfg.offsetInvariant = true }
                if CommandLine.arguments.contains("--hybrid") { cfg.hybridOffset = true }
                if CommandLine.arguments.contains("--absolute") { cfg.offsetInvariant = false }
                if CommandLine.arguments.contains("--no-hybrid") { cfg.hybridOffset = false }
                if let w = arg("--abs").flatMap(Double.init) { cfg.absoluteWeight = w }
                if let w = arg("--win").flatMap(Double.init) { cfg.offsetWindowUpdates = w }
                if let w = arg("--missing").flatMap(Double.init) { cfg.missingDataPenalty = w }
                if CommandLine.arguments.contains("--adaptive") { cfg.adaptiveMagWeight = true }
                if CommandLine.arguments.contains("--wall-slide") { cfg.wallSlide = true }
                if useRooms { cfg.roomConstraints = true; cfg.reportRoom = true }
                if disableCompassFreeHeading { cfg.compassFreeHeading = false }
                // Likelihood calibration experiment switches (not given = profile values)
                if let v = arg("--obs-sigma-floor").flatMap(Double.init) { cfg.observationSigmaFloorUT = v }
                if let v = arg("--mag-corr-cm").flatMap(Double.init) { cfg.magneticCorrelationCm = v }
                if let v = arg("--converged-mag-weight").flatMap(Double.init) { cfg.convergedMagWeight = v }
                // Experiment switches for per-particle offset estimation (MagneticConfig.particleOffsetFilter)
                // (tracking profile only; the cold-start profile is untouched)
                if cfg.trackingOdometry != nil, let v = arg("--particle-offset").flatMap(Int.init) { cfg.particleOffsetFilter = v != 0 }
                if let v = arg("--po-q").flatMap(Double.init) { cfg.particleOffsetWalkVarUT2 = v }
                if let v = arg("--po-r").flatMap(Double.init) { cfg.particleOffsetWhiteVarUT2 = v }
                if let v = arg("--po-temp").flatMap(Double.init) { cfg.particleOffsetTemperature = v }
                if let v = arg("--offset-warmup").flatMap(Int.init) { cfg.offsetWarmupUpdates = v }
                if let v = arg("--offset-window").flatMap(Int.init) { cfg.offsetMedianWindow = v }
                if let v = arg("--lost-updates").flatMap(Int.init) { cfg.lostUpdates = v }
                if let v = arg("--lost-confidence").flatMap(Double.init) { cfg.lostConfidence = v }
                if let v = arg("--lost-confidence-prior").flatMap(Double.init) { cfg.lostConfidenceWithExternalPrior = v }
                if let v = arg("--confidence-scale").flatMap(Double.init) { cfg.confidenceScaleCm = v }
                if let v = arg("--cluster-radius").flatMap(Double.init) { cfg.clusterRadiusCm = v }
                // Motion model experiment switches (not given = profile values)
                if let v = arg("--init-scale-sigma").flatMap(Double.init) { cfg.initialScaleSigma = v }
                if let v = arg("--scale-walk").flatMap(Double.init) { cfg.scaleWalkPerM = v }
                if let v = arg("--heading-walk").flatMap(Double.init) { cfg.headingBiasWalkDegPerM = v }
                if let v = arg("--init-heading-sigma").flatMap(Double.init) { cfg.initialHeadingBiasSigmaDeg = v }
                if let v = arg("--pos-noise").flatMap(Double.init) { cfg.positionNoiseFraction = v }
                if let v = arg("--conv-pos-noise").flatMap(Double.init) { cfg.convergedPositionNoiseFraction = v }
                if let v = arg("--particles").flatMap(Int.init) { cfg.particleCount = v }
                if let v = arg("--jump-confirm").flatMap(Int.init) { cfg.jumpConfirmUpdates = v }
                if let v = arg("--keep-near").flatMap(Int.init) { cfg.keepClusterRequiresNear = v != 0 }
                if let v = arg("--blocked-penalty").flatMap(Double.init) { cfg.blockedPenalty = v }
                if CommandLine.arguments.contains("--hard-ble-tracking") { cfg.bleSoftTracking = false }
                if CommandLine.arguments.contains("--ble-soft-no-recover") { cfg.bleSoftLocalRecovery = false }
                if let w = arg("--ble-soft-weight").flatMap(Double.init) { cfg.bleSoftPriorWeight = w }
                if let w = arg("--ble-soft-sigma").flatMap(Double.init) { cfg.bleSoftPriorSigmaCm = w }
                if let w = arg("--ble-soft-range-weight").flatMap(Double.init) { cfg.bleSoftRangeWeight = w }
                // Single-item overrides of the cold-start convergence gate (experimental; --cold-gate enables the recommended values, these change one of them)
                if let v = arg("--cold-min-path").flatMap(Double.init) { cfg.coldMinPathCm = v }
                if let v = arg("--cold-mode-ratio").flatMap(Double.init) { cfg.coldModeRatio = v }
                if let v = arg("--cold-streak").flatMap(Int.init) { cfg.coldMinStreak = v }
                if let v = arg("--cold-ess").flatMap(Double.init) { cfg.coldMinEffectiveRatio = v }
                if let v = arg("--cold-temp").flatMap(Double.init) { cfg.coldSearchTemperature = v }
                // Magnetic-only cold start does not report a position (product decision, see MagneticConfig.magOnlyColdStartReports)
                if CommandLine.arguments.contains("--no-mag-only-cold-fix") { cfg.magOnlyColdStartReports = false }
                if let v = arg("--uniform-inject").flatMap(Int.init) { cfg.uniformHeadingForInjection = v != 0 }
                // Cold-start search experiment switches (default by map area, see SmallMapColdStart): particle count, challenger on/off / threshold / particle count
                if let v = arg("--cold-particles").flatMap(Int.init) { cfg.coldStartParticleCount = v }
                cfg.coldSequenceValidation = coldSequence == "1"
                cfg.coldSequenceVeto = coldSequence == "2"
                cfg.coldSequenceHandoff = coldSequence == "3" || coldSequence == "5"
                cfg.coldSequenceGlobalResetControl = coldSequence == "4"
                cfg.coldSequenceLargeMapRetrieval = coldSequence == "5"
                if let v = arg("--challenger").flatMap(Int.init) { cfg.coldChallenger = v != 0 }
                if let v = arg("--challenger-bf").flatMap(Double.init) { cfg.coldChallengerLogBayesFactor = v }
                if let v = arg("--challenger-particles").flatMap(Int.init) { cfg.coldChallengerParticleCount = v }
            }, seed: UInt64(k + 1), refTagPositions: refTags,
                                                  oracleStart: oracleStart,
                                                  odometry: odometry,
                                                  // Cold-start convergence gate: only during cold start before any BLE prior is used; --oracle-start tracking never uses it
                                                  coldStartGate: CommandLine.arguments.contains("--cold-gate"),
                                                  wifi: useWiFi ? built.wifi : nil, motion: motion, startHeading: startHeading,
                                                  carryMotion: carryMotion, stationaryFreeze: stationaryFreeze,
                                                  walkingDirectionEnabled: walkingDirectionEnabled,
                                                  startupStrideAdaptation: startupStrideAdaptation,
                                                  stepLengthScale: fixedStepScale, learnedStepScales: kIn,
                                                  scaleDiagnostics: odoOut != nil,
                                                  motionDiagnostics: odoOut != nil,
                                                  posteriorStepScale: CommandLine.arguments.contains("--posterior-k"),
                                                  noReference: noReference,
                                                  blindTrack: blindTrack, resetAtMs: resetAtMs,
                                                  recoveryWarmStart: recoveryWarmStart,
                                                  sequenceRetrievalDiagnostics: sequenceRetrievalDiagnostics, recordPosteriorModes: posteriorModesOut,
                                                  sequenceAuditMinimumDistanceCm: sequenceAuditMinimumDistance ?? 0,
                                                  onSequenceAudit: sequenceAuditOut == nil ? nil : { tMs, magneticSampleMs, audit in
                auditEntry = SequenceAuditEntry(session: t.lastPathComponent, observationMs: tMs,
                                                magneticSampleMs: magneticSampleMs, audit: audit)
            },
                                                  vectorPrior: built.vector,
                                                  onTrack: trackOut == nil && odoOut == nil && diagOut == nil ? nil : { p in
                func f1(_ v: Double?) -> String { v.flatMap { $0.isFinite ? String(format: "%.1f", $0) : nil } ?? "" }
                func f3(_ v: Double?) -> String { v.map { String(format: "%.3f", $0) } ?? "" }
                let reference: Point2? = p.hasReference ? p.reference : nil
                if diagOut != nil {
                    diagLines.append("\(t.lastPathComponent),\(k + 1),\(p.tMs),\(f1(p.estimate?.x)),\(f1(p.estimate?.y)),\(p.converged ? 1 : 0),"
                                     + "\(f1(p.uncertaintyCm.flatMap { $0.isFinite ? $0 : nil })),\(f1(reference?.x)),\(f1(reference?.y)),"
                                     + "\(f3(p.confidence)),\(f1(p.spreadCm.flatMap { $0.isFinite ? $0 : nil })),\(f1(p.headingSpreadDeg)),"
                                     + "\(f3(p.scaleMedian)),\(f3(p.scaleSigma)),\(f1(p.odometry?.x)),\(f1(p.odometry?.y)),"
                                     + (p.headingHistogram ?? []).map { String(format: "%.2f", $0) }.joined(separator: ";")
                                     + ",\(f1(p.spreadAroundEstimateCm)),\(f1(p.particleMean?.x)),\(f1(p.particleMean?.y))")
                }
                if odoOut != nil, let o = p.odometry {
                    let scaleFields = [p.scaleMedian, p.scaleSigma, p.stepK]
                        .map { $0.map { String(format: "%.4f", $0) } ?? "" }.joined(separator: ",")
                    let jumpReason = p.positionChange?.rawValue ?? ""
                    let motionFields = [p.wallTrials == nil ? "" : f1(p.headingSpreadDeg),
                                        p.wallHits.map { String($0) } ?? "", p.wallTrials.map { String($0) } ?? ""]
                        .joined(separator: ",")
                    odoLines.append("\(t.lastPathComponent),\(k + 1),\(p.tMs),\(f1(o.x)),\(f1(o.y)),\(f1(reference?.x)),\(f1(reference?.y)),"
                                    + "\(f1(p.estimate?.x)),\(f1(p.estimate?.y)),\(p.converged ? 1 : 0),\(f1(p.uncertaintyCm.flatMap { $0.isFinite ? $0 : nil })),"
                                    + "\(scaleFields),\(jumpReason),\(motionFields),\(p.inertialCoasting ? 1 : 0),\(p.wallMotionClass ?? "")")
                }
                func coordinate(_ v: Double?) -> String {
                    if blindTrack { return v.flatMap { $0.isFinite ? String($0) : nil } ?? "" }
                    return f1(v)
                }
                let retrieval: String
                if sequenceRetrievalDiagnostics {
                    let index = p.sequenceSearchIndex.map { "\($0)" } ?? ""
                    let elapsed = p.sequenceSearchElapsedMs.map { String(format: "%.3f", $0) } ?? ""
                    retrieval = ",\(p.sequenceEndpointCount),\(p.sequenceRetrievalStatus),\(p.sequenceRetrievalMethod),"
                        + "\(index),\(p.sequenceSearchPoses),\(elapsed)"
                } else {
                    retrieval = ""
                }
                trackLines.append("\(t.lastPathComponent),\(k + 1),\(p.tMs),\(coordinate(p.estimate?.x)),\(coordinate(p.estimate?.y)),"
                                  + "\(p.converged ? 1 : 0),\(f1(p.uncertaintyCm.flatMap { $0.isFinite ? $0 : nil })),\(f1(reference?.x)),\(f1(reference?.y)),"
                                  + "\(p.roomId ?? ""),\(p.roomId == nil ? "" : String(format: "%.3f", p.roomMass)),\(p.carryMode.rawValue),\(p.frozen ? 1 : 0),"
                                  + "\(p.published ? 1 : 0),\(p.forcedReset ? 1 : 0),"
                                  + p.sequenceCandidates.map { "\($0.x):\($0.y)" }.joined(separator: "|")
                                  + ",\(p.sequenceHandoff ? 1 : 0)" + retrieval + ",\(p.vectorHandoff ? 1 : 0)"
                                  + (posteriorModesOut ? "," + p.posteriorModes.map {
                                      String(format: "%.0f:%.0f:%.3f:%.4f", $0.x, $0.y, $0.headingBias, $0.mass) }.joined(separator: "|") : ""))
            })
            if sequenceAuditOut != nil { sequenceAuditEntries.append(auditEntry) }
            if carryK {
                r.sequenceIndex = kState.sessions + ti
                var kOut = r.learnedStepScales ?? [:]
                if vioK {
                    let start = Dictionary(uniqueKeysWithValues: kOut.compactMap { kv in CarryMode(rawValue: kv.key).map { ($0, kv.value) } })
                    let v = try SessionEvaluator.learnStepScalesFromVIO(dir: t, initial: start)
                    kOut = Dictionary(uniqueKeysWithValues: v.scales.map { ($0.key.rawValue, $0.value) })
                    print("  [K] \(t.lastPathComponent) visual odometry calibration \(v.updates) updates, ratios "
                          + v.ratios.map { String(format: "%.3f", $0) }.joined(separator: " "))
                }
                kState.runs[String(k + 1)] = kOut
                func fmt(_ d: [String: Double]) -> String {
                    d.keys.sorted().map { key in key + " " + String(format: "%.3f", d[key]!) }.joined(separator: " ")
                }
                let kInS = Dictionary(uniqueKeysWithValues: kIn.map { ($0.key.rawValue, $0.value) })
                print("  [K] \(t.lastPathComponent) run \(k + 1): start \(fmt(kInS)) → end \(fmt(kOut)) (absorbed \(r.stepScaleAbsorbed ?? 0) times)")
            }
            if runs == 1 { print(r.line) }
            if let d = r.walkingDirectionDiagnostics { print("\(r.session) run=\(k + 1) \(d.line)") }
            rs.append(r)
        }
        if runs > 1 {
            func summary(_ xs: [Double?], unit: String = " cm") -> String {
                let v = xs.compactMap { $0 }.sorted()
                guard !v.isEmpty else { return "—" }
                return String(format: "%.0f%@ (%.0f–%.0f)", v[v.count / 2], unit, v.first!, v.last!)
            }
            print("\(t.lastPathComponent)  \(runs) runs: median \(summary(rs.map(\.medianCm)))  P90 \(summary(rs.map(\.p90Cm)))"
                  + "  first fix \(summary(rs.map(\.firstFixM), unit: " m"))  jumps \(summary(rs.map { Double($0.jumps) }, unit: ""))")
            print("    └ only where the build covers: median \(summary(rs.map(\.inMapMedianCm)))  P90 \(summary(rs.map(\.inMapP90Cm)))"
                  + "  ≤1m \(summary(rs.map { $0.inMapWithin1m.map { $0 * 100 } }, unit: "%"))")
        }
        out.append(contentsOf: rs)
    }
    // Summary (points of all sessions and runs pooled): for benchmarks
    do {
        let errs = out.flatMap(\.errorsCm).sorted()
        let ff = out.compactMap(\.firstFixM).sorted()
        let refN = out.reduce(0) { $0 + $1.refPoints }
        if !errs.isEmpty {
            func q(_ a: [Double], _ p: Double) -> Double { a[min(Int(Double(a.count - 1) * p + 0.5), a.count - 1)] }
            print(String(format: "[Summary] %d replays: median %.0f cm  P90 %.0f cm  >5m %.0f%%  ≤2m %.0f%%  fix coverage %.0f%%  median first fix %@ (%d/%d fixed)",
                         out.count, q(errs, 0.5), q(errs, 0.9),
                         100 * Double(errs.filter { $0 > 500 }.count) / Double(errs.count),
                         100 * Double(errs.filter { $0 <= 200 }.count) / Double(errs.count),
                         refN > 0 ? 100 * Double(errs.count) / Double(refN) : 0,
                         ff.isEmpty ? "—" : String(format: "%.1f m", q(ff, 0.5)), ff.count, out.count))
            // Uncertainty calibration (the reported 1σ is the RMS radius: for a 2D Gaussian, median error / 1σ is 0.83, 63% within 1σ, 98% within 2σ) and jumps
            let ratios = zip(out.flatMap(\.errorsCm), out.flatMap(\.uncertaintiesCm)).compactMap { $1 > 0 ? $0 / $1 : nil }.sorted()
            let estP = out.reduce(0) { $0 + $1.estPathCm }, refP = out.reduce(0) { $0 + $1.refPathFixCm }
            if !ratios.isEmpty {
                print(String(format: "[Robust] error/uncertainty median %.2f  within 1σ %.0f%%  within 2σ %.0f%%  path length ratio %.2f  jumps >3 m %.2f per 100 m",
                             q(ratios, 0.5), 100 * Double(ratios.filter { $0 <= 1 }.count) / Double(ratios.count),
                             100 * Double(ratios.filter { $0 <= 2 }.count) / Double(ratios.count),
                             refP > 0 ? estP / refP : 0, refP > 0 ? Double(out.reduce(0) { $0 + $1.bigJumps }) / (refP / 10_000) : 0))
            }
        } else { print("[Summary] no position results") }
    }
    let all = out.compactMap(\.medianCm)
    if all.count > 1 { print(String(format: "median of test-session median errors: %.0f cm", all.sorted()[all.count / 2])) }
    if carryK, let p = kStatePath {
        kState.sessions += orderedTest.count
        let enc = JSONEncoder(); enc.outputFormatting = [.prettyPrinted, .sortedKeys]
        try enc.encode(kState).write(to: URL(fileURLWithPath: p))
    }
    if let p = odoOut {
        try (odoLines.joined(separator: "\n") + "\n").write(toFile: p, atomically: true, encoding: .utf8)
        print("pure dead reckoning track written to \(p) (\(odoLines.count - 1) rows)")
    }
    if let p = diagOut {
        try (diagLines.joined(separator: "\n") + "\n").write(toFile: p, atomically: true, encoding: .utf8)
        print("diagnostic track written to \(p) (\(diagLines.count - 1) rows)")
    }
    if let p = trackOut {
        try (trackLines.joined(separator: "\n") + "\n").write(toFile: p, atomically: true, encoding: .utf8)
        print("per-point track written to \(p) (\(trackLines.count - 1) rows)")
    }
    if let p = sequenceAuditOut {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        try encoder.encode(sequenceAuditEntries).write(to: URL(fileURLWithPath: p), options: .atomic)
    }
    if let j = arg("--json") {
        let enc = JSONEncoder(); enc.outputFormatting = [.prettyPrinted, .sortedKeys]
        try enc.encode(out).write(to: URL(fileURLWithPath: j))
    }
} catch {
    print("error: \(error)")
    exit(1)
}
