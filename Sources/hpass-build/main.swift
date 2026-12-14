import Foundation
import HPASSKit

// Cloud fusion map building: fuses all mapping sessions of one map (different phones, days, shards) into one field map + Bluetooth fingerprints,
// packs a cloud map package, and writes a report (per-session offsets, unconnected shards, coverage, test session accuracy).
//
//   hpass-build --map map.json --sessions dir1,dir2,… [--test test sessions,…] [--tag-ids tag list.txt]
//               --id map id --name name [--kind store|room] [--bearing 316]
//               [--tag-locations tag location table.csv (also packed)] --out package.hpmp --report report.json [--runs 3]
//               [--same-place-bias]  experimental: calibrate the raw field from same-device, same-place multi-pose observations
//               [--worldmap visual feature map file (rooms; packed, ≤15 MB, warning in the report above 8 MB)]
//               [--edits manual segment edits.json (saved by the dashboard "routes" page, see SurveySegments.EditSet)] [--segments-out segment export.json (for dashboard drawing and colouring)]
//               [--live live positioning record dir1,dir2,…]  map self-healing: trustworthy stretches of ordinary positioning records merged into the field map at low weight (see LiveRunLoader / LiveFieldMerger)

func arg(_ name: String) -> String? {
    guard let i = CommandLine.arguments.firstIndex(of: name), i + 1 < CommandLine.arguments.count else { return nil }
    return CommandLine.arguments[i + 1]
}
func list(_ s: String?) -> [URL] { (s ?? "").split(separator: ",").map { URL(fileURLWithPath: String($0)) } }

struct Report: Encodable {
    var mapId: String
    var name: String
    var version: Int64
    var sessions: [MultiSessionFusion.SessionInfo]
    var components: Int
    var fieldCells: Int
    var bleTags: Int
    var coverage: Double?
    var coveredM2: Double?
    var walkableM2: Double?
    var unfinishedCorridors: [String]
    var tests: [EvalReport]
    var packageBytes: Int
    var warnings: [String]
    var tagMismatches: [String]
    /// Quality screening: whether each session was used, why, and which pieces were dropped
    var quality: [SessionQualityGate.Report]
    /// Tag-anchored correction statistics
    var corrections: [String: TagTrajectoryCorrector.Stats]
    /// Survey zone progress + the zone to survey next (the phone's survey mode assigns zones with the same partition)
    var zones: [SurveyZones.Status]
    var nextZone: Int?
    var nextZoneEntry: [Double]?
    /// Sessions that qualified but are not connected to the main body and were not used in the field map
    var magExcluded: [String]
    /// Map self-healing: how live positioning records were merged into the field map (nil without --live)
    var live: LiveFieldMerger.Report?
    /// Multi-pass alignment: how far each pass moved and rotated (session name → correction)
    var registration: [String: SessionRegistration.Rigid]?
    /// Route segment colouring statistics (green / yellow / red / gray / deleted → segment count)
    var segments: [String: Int]?
    /// Number of manual segment edits (dashboard "routes" page; the cloud uses it to decide whether to rebuild)
    var segmentEdits: Int?
    /// Field flatness (`MagneticFieldMap.flatness`): median 1 m undulation (µT), share of cells with undulation < 2 µT
    var fieldContrastMedianUT: Double?
    var fieldFlatShare: Double?
    /// Summary of same-device cross-route calibration; no device identifiers or raw sensor data.
    var samePlaceBias: SamePlaceBiasCalibration.Report?
}

guard let mapPath = arg("--map"), let out = arg("--out"), let id = arg("--id") else {
    print("usage: hpass-build --map map.json --sessions session1,session2 --id map-id --name name --out package.hpmp --report report.json")
    exit(2)
}
do {
    let mapData = try Data(contentsOf: URL(fileURLWithPath: mapPath))
    let map = try StoreDataLoader.loadMap(mapData)
    let dirs = list(arg("--sessions"))
    guard !dirs.isEmpty else { print("no mapping sessions"); exit(2) }
    var sessions: [SurveySession] = []
    var bleSamples: [[BLESample]] = []
    var signSamples: [[SignSample]] = []
    var headingSamples: [[(tMs: Int64, deg: Double)]] = []
    for d in dirs {
        // Sessions whose survey quality score marked them entirely unusable (the App does not upload them; manually uploaded ones are skipped too)
        if let why = SurveySessionLoader.qualityRejected(d) { print("⚠️ skipping \(d.lastPathComponent): survey quality rejected (\(why))"); continue }
        do {
            sessions.append(try SurveySessionLoader.load(d, mapOriginOffsetCm: map.originOffsetCm)); bleSamples.append(SurveySessionLoader.loadBLE(d))
            signSamples.append(SignSample.load(d))
            headingSamples.append(MapBearingEstimator.loadHeadings(d))
        }
        catch { print("⚠️ skipping \(d.lastPathComponent): \(error)") }
    }
    let t0 = Date()
    let fusion = MultiSessionFusion(map: map)
    // Tag location table: Bluetooth base map, anchors for track correction, basis for quality screening
    var locs: [TagLocation] = []
    var tagText: String?
    if let p = arg("--tag-locations") ?? arg("--esl-locations"), let t = try? String(contentsOfFile: p, encoding: .utf8) { tagText = t; locs = TagLocations.parse(t, map: map) }
    var tagPos: [String: Point2] = [:]
    for e in locs { if let p = e.position { tagPos[e.id] = p } }
    let shelfSigns = ShelfSigns(map: map, walkable: SessionEvaluator.walkable(map))

    // Field map pipeline (three fusion passes + tag-anchored correction + quality screening + main component only): shared with evaluation via MultiSessionFusion.buildProduction
    // Segments dragged / deleted by hand on the dashboard
    var editSet: SurveySegments.EditSet?
    if let p = arg("--edits"), let d = try? Data(contentsOf: URL(fileURLWithPath: p)) {
        do { editSet = try SurveySegments.EditSet.load(d) } catch { print("⚠️ cannot read manual segment edits: \(error)") }
    }
    var sessionEdits: [String: SurveySegments.SessionEdits] = [:]
    for s in sessions { if let e = editSet?.session(s.name) { sessionEdits[s.name] = e } }
    if let es = editSet, !es.edits.isEmpty {
        print("manual segment edits: \(es.edits.filter { !$0.isDeleted }.count) placed, \(es.edits.filter(\.isDeleted).count) deleted (across \(sessionEdits.count) passes)")
    }
    /// Segment export + consistency colouring (dashboard "routes" page): exported even when nothing passed quality screening, so the user can see on the dashboard which segment is wrong, fix it and rebuild
    func exportSegments(rigid: [SessionRegistration.Rigid?], autoRigid: [SessionRegistration.Rigid?]? = nil,
                        segmentAuto: [String: [SurveySegments.Edit]] = [:], quality: [SessionQualityGate.Report],
                        samePlaceBiases: [Int: (Double, Double, Double)] = [:]) throws -> SurveySegmentExport? {
        // Small room maps compute it even without a segment export: the 3-axis map is built from 3-axis samples placed by the segments
        let wantsVectors = map.crosses.isEmpty && map.width * map.height <= MagneticVectorField.maxAreaCm2
        let so = arg("--segments-out")
        guard so != nil || wantsVectors else { return nil }
        let ex = SurveySegmentExport.build(mapId: id, fusion: fusion, sessions: sessions, rigid: rigid,
                                           autoRigid: autoRigid, segmentAuto: segmentAuto, quality: quality,
                                           edits: editSet, walkable: SessionEvaluator.walkable(map),
                                           samePlaceBiases: samePlaceBiases)
        guard let so else { return ex }
        let enc = JSONEncoder(); enc.outputFormatting = [.sortedKeys]
        try enc.encode(ex).write(to: URL(fileURLWithPath: so))
        print("route segments: \(ex.segments.count), " + ["green": "green", "yellow": "yellow", "red": "red", "gray": "gray (no overlap with other routes)", "deleted": "deleted"]
            .compactMap { k, v in ex.counts[k].map { "\($0) \(v)" } }.sorted().joined(separator: ", "))
        for sg in ex.segments where !sg.deleted && (sg.verdict.grade == .red || sg.verdict.grade == .yellow) {
            print(String(format: "  %@ %@: %.0f m, overlap %.0f m, residual %.1f µT", sg.verdict.grade == .red ? "🔴" : "🟡", sg.id, sg.lengthM, sg.verdict.overlapM, sg.verdict.residualUT ?? 0)
                  + (sg.verdict.suggestDx.map { String(format: ", suggest moving %+.0f, %+.0f cm (→ %.1f µT)", $0, sg.verdict.suggestDy ?? 0, sg.verdict.suggestResidualUT ?? 0) } ?? ""))
        }
        return ex
    }
    var rejectedReports: [SessionQualityGate.Report] = []
    let buildOptions = MultiSessionFusion.ProductionOptions(
        samePlaceBias: CommandLine.arguments.contains("--same-place-bias") ? true : nil
    )
    guard let pb = fusion.buildProduction(sessions, ble: bleSamples, signs: signSamples, tagPositions: tagPos,
                                          options: buildOptions, edits: sessionEdits,
                                          onAllRejected: { reports in
        rejectedReports = reports
        for q in reports {
            let ble = q.bleMedianM.map { String(format: "tags %.1f m (worst %.1f)", $0, q.bleWorstM ?? 0) } ?? "tags -"
            let mag = q.magResidualUT.map { String(format: "field residual %.1f µT (worst %.1f)", $0, q.magWorstUT ?? 0) } ?? "field -"
            print("❌ \(q.name): unused: \(q.reason ?? "") (\(ble), \(mag), \(q.bad) of \(q.windows) pieces failed)")
        }
    }) else {
        _ = try? exportSegments(rigid: [], quality: rejectedReports)
        print("no qualifying sessions, no map built"); exit(3)
    }
    if pb.signObservations > 0 { print("shelf labels: \(pb.signObservations) observations") }
    for s in sessions {
        guard let st = pb.corrections[s.name] else { continue }
        print(String(format: "Bluetooth tag / shelf label correction %@: %d tag readings, %d shelf labels, median person−tag %.1f → %.1f m, max shift %.1f m",
                     s.name, st.readings, st.signs ?? 0, st.beforeMedianM, st.afterMedianM, st.maxShiftM))
    }
    if map.crosses.isEmpty {
        let pinned = sessions.filter { SessionRegistration.Session.isMultiplyAnchored($0.anchors) }.map(\.name)
        if !pinned.isEmpty { print("multi-pass alignment: \(pinned.count) passes were positioned along the way (anchors beyond the start); not moved, reference only") }
    }
    for s in sessions {
        guard let g = pb.registration[s.name] else { continue }
        let res: String
        switch (g.residualBefore, g.residualAfter) {
        case let (b?, a?): res = String(format: ", field residual %.1f → %.1f µT", b, a)
        case let (nil, a?): res = String(format: ", too little overlap with other passes before, overlapping after alignment (residual %.1f µT)", a)
        default: res = ", too little overlap with other passes (walkable area only)"
        }
        print(String(format: "multi-pass alignment %@: moved %+.0f, %+.0f cm, rotated %+.0f°%@, inside walkable area %.0f%% → %.0f%%",
                     s.name, g.dx, g.dy, g.rotDeg, res, g.insideBefore * 100, g.insideAfter * 100))
    }
    let quality = pb.quality
    let corrStats = pb.corrections
    let segmentExport = try exportSegments(rigid: pb.rigid, autoRigid: pb.autoRigid, segmentAuto: pb.segmentAuto,
                                           quality: pb.quality, samePlaceBiases: pb.samePlaceBiases)
    let segmentCounts = arg("--segments-out") == nil ? nil : segmentExport?.counts
    for q in quality {
        let ble = q.bleMedianM.map { String(format: "tags %.1f m (worst %.1f)", $0, q.bleWorstM ?? 0) } ?? "tags -"
        let mag = q.magResidualUT.map { String(format: "field residual %.1f µT (worst %.1f)", $0, q.magWorstUT ?? 0) } ?? "field -"
        if q.kept {
            print("✅ \(q.name): \(ble), \(mag), \(q.bad) of \(q.windows) pieces failed" + (q.droppedSpans.isEmpty ? "" : ", dropped " + q.droppedSpans.map { "\($0[0])–\($0[1]) s" }.joined(separator: ", ")))
        } else {
            print("❌ \(q.name): unused: \(q.reason ?? "") (\(ble), \(mag))")
        }
    }
    let keepIdx = pb.keptIndices
    let keptSessions = keepIdx.map { sessions[$0] }
    let keptBLE = pb.keptBLE
    let r = pb.all
    let gate = pb.gate
    print("fused \(keptSessions.count) / \(sessions.count) sessions, \(r.components) connected components, \(r.field.coveredCells) field cells (\(Int(Date().timeIntervalSince(t0))) s)")
    for s in r.sessions {
        print(String(format: "  %@: samples %d, cells %d, offset |B| %+.1f Bz %+.1f Bh %+.1f µT, component %d, overlap %@",
                     s.name, s.samples, s.cells, s.offset[0], s.offset[1], s.offset[2], s.component,
                     s.overlaps.isEmpty ? "none" : s.overlaps.map { "\($0.key.suffix(6))×\($0.value)" }.joined(separator: " ")))
        for w in s.warnings { print("    ⚠️ \(w)") }
    }
    // Sessions not connected to the main body (too little overlap, overall offset unsolvable): the field may differ overall by 10–16 µT and would pollute the field map,
    // so the field map uses only the main body (component 0); their tag readings are still used (tag positions do not depend on field level). They join automatically once an overlapping stretch is surveyed.
    let magExcluded = pb.magExcluded
    var rm = pb.magnetic
    if !magExcluded.isEmpty {
        print("⚠️ not used in the field map (not enough overlap with the main body, overall offset cannot be aligned): \(magExcluded.joined(separator: ", ")); tag readings still used. They join automatically after surveying a stretch overlapping the surveyed area")
        print("field map: \(rm.sessions.count) sessions, \(rm.field.coveredCells) field cells")
    }
    // Map self-healing: trustworthy stretches of live positioning records merged into the field map at low weight (they must overlap mapping data to align; those that cannot are skipped)
    var liveReport: LiveFieldMerger.Report?
    let liveDirs = list(arg("--live"))
    if !liveDirs.isEmpty {
        let runs = liveDirs.map { LiveRunLoader.load($0, tagPositions: tagPos, shelfSigns: shelfSigns, mapOriginOffsetCm: map.originOffsetCm) }
        let merger = LiveFieldMerger()
        let (lb, lr) = merger.merge(survey: rm.builder, runs: runs, gate: gate)
        liveReport = lr
        for i in lr.runs {
            let t = i.trust
            let rej = t.rejectedWindows.sorted { $0.value > $1.value }.map { "\($0.key) \($0.value) pieces" }.joined(separator: ", ")
            if i.used {
                print(String(format: "✅ live %@: path %.0f m, trusted %d / %d pieces (%d corroborated), %d samples merged", i.name, t.pathM, t.trustedWindows, t.windows, t.verifiedWindows, i.samplesUsed)
                      + (rej.isEmpty ? "" : "; dropped pieces: " + rej))
            } else {
                print("❌ live \(i.name): unused: \(i.reason ?? "")" + (rej.isEmpty ? "" : " (dropped pieces: " + rej + ")"))
            }
        }
        print("map self-healing: \(lr.runsUsed) / \(lr.runsGiven) live records, \(lr.samplesUsed) samples merged; \(lr.cellsAdded) cells added, \(lr.cellsUpdated) updated"
              + (lr.maxShiftUT.map { String(format: " (mean shift median %.2f, max %.2f µT)", lr.medianShiftUT ?? 0, $0) } ?? "") + ", \(lr.cellsConflict) conflicting cells left unchanged")
        if lr.runsUsed > 0 {
            rm.builder = lb
            rm.field = lb.build()
            print("field map: \(rm.field.coveredCells) cells after merging live data")
        }
    }
    // Map calibration of the tracking likelihood: two-fold cross-validation over sessions in the field map (same as evaluation, see SessionEvaluator.trackingCalibration),
    // written into the field map / package metadata; phone PDR tracking uses it to decide whether to use the particle-offset likelihood and at what temperature. Not written with fewer than 2 sessions / no result (unchanged)
    let magNames = Set(rm.sessions.map(\.name))
    let calDirs = dirs.filter { magNames.contains($0.lastPathComponent) }
    if let cal = SessionEvaluator.trackingCalibration(sessions: calDirs, map: map, tagPositions: tagPos) {
        rm.field.trackingTemperature = cal.temperature
        print(String(format: "tracking likelihood calibration: temperature %.1f", cal.temperature)
              + (cal.temperature <= TrackingCalibration.maxTemperature ? " (PDR tracking uses the particle-offset likelihood)" : " (too little metre-level information in the map; tracking unchanged)"))
    } else {
        print("tracking likelihood calibration: not calibrated (fewer than 2 sessions or not enough windows); tracking unchanged")
    }
    // Bluetooth fingerprints
    let bb = BLEFingerprintBuilder(widthCm: map.width, heightCm: map.height)
    if let p = arg("--tag-ids") ?? arg("--esl-ids"), let t = try? String(contentsOfFile: p, encoding: .utf8) { bb.whitelist = BLEFingerprintBuilder.parseIdList(t) }
    for (k, track) in r.tracks.enumerated() where k < keptBLE.count { _ = bb.add(samples: keptBLE[k], track: track) }
    let learnedBLE = bb.build()
    print("Bluetooth fingerprints (learned from surveys): \(learnedBLE.tags.count) tags" + (bb.rejectedMoving.isEmpty ? "" : " (\(bb.rejectedMoving.count) moving devices excluded)"))
    // Tag location table: used as the Bluetooth base map (covers the whole venue); learned entries replace it only where the table is clearly wrong
    var bleMap = learnedBLE
    var tagMismatches: [String] = []
    var tagCSV: Data?
    if let t = tagText {
        tagCSV = Data(t.utf8)
        bleMap = TagLocations.seededBLEMap(locs, learned: learnedBLE)
        tagMismatches = TagLocations.mismatches(locs, learned: learnedBLE).map { "\($0.id) \($0.shelf) off by \(Int($0.distanceCm / 100)) m" }
        print("tag location table: \(locs.count) tags, \(locs.filter { $0.position != nil }.count) matched to shelves; \(bleMap.tags.count) after merging; \(tagMismatches.count) possibly wrong in the table")
    }
    // Rooms / offices do not use Bluetooth (tags may be piled in one place and pull the position there): no Bluetooth in the package
    let isRoomMap = (arg("--kind") ?? (map.crosses.isEmpty ? "room" : "store")) == "room"
    if isRoomMap && !bleMap.tags.isEmpty { print("room map: Bluetooth not used (\(bleMap.tags.count) tags not packed)") }
    let ble: BLEFingerprintMap? = !isRoomMap && bleMap.tags.count >= 20 ? bleMap : nil
    // Coverage: paint from all sessions' tracks
    var coverage: Double?, covered: Double?, walkableM2: Double?
    var unfinished: [String] = []
    let walk = SessionEvaluator.walkable(map)
    let paint: CoveragePaint? = !map.crosses.isEmpty
        ? CoveragePaint(crosses: map.crosses, widthCm: map.width, heightCm: map.height)
        : walk.map { CoveragePaint(walkable: $0) }
    if let p = paint {
        for track in rm.tracks { p.breakStroke(); for tp in track { p.paint(at: tp.p) } }
        coverage = p.fraction; covered = p.paintedAreaM2; walkableM2 = p.walkableAreaM2
        for (i, c) in map.crosses.enumerated() where c.a.distance(to: c.b) > 500 && c.lineWidth >= 50 {
            let f = p.fraction(corridor: i)
            if f > 0 && f < 0.5 { unfinished.append("\(c.code) \(Int(f * 100))%") }
        }
        print(String(format: "coverage: %.1f%% (%.0f / %.0f m²), %d aisles less than half painted", (coverage ?? 0) * 100, covered ?? 0, walkableM2 ?? 0, unfinished.count))
    }
    // Survey zones: progress per zone and where to go next
    var zoneStatus: [SurveyZones.Status] = []
    var nextZone: Int?
    var nextEntry: [Double]?
    if let p = paint, !map.crosses.isEmpty {
        let zs = SurveyZones(crosses: map.crosses, radiusCm: p.radiusCm)
        zoneStatus = zs.status(p)
        nextZone = zs.next(p)
        if let z = zs.zone(nextZone), let e = zs.entry(z, paint: p) { nextEntry = [e.x.rounded(), e.y.rounded()] }
        for st in zoneStatus {
            print(String(format: "  %@: %.0f%%, %.2f km left (about %d min)%@", st.name, st.fraction * 100, st.remainingCm / 100_000,
                         Int(st.remainingCm / 100 / 0.8 / 60), st.id == nextZone ? " ← survey here next" : ""))
        }
    }
    // Test sessions
    var tests: [EvalReport] = []
    let runs = max(Int(arg("--runs") ?? "3") ?? 3, 1)
    for t in list(arg("--test")) {
        for k in 0..<runs {
            if let e = try? SessionEvaluator.evaluate(dir: t, map: map, field: rm.field, ble: ble, walkable: walk, seed: UInt64(k + 1)) {
                tests.append(e)
                if k == 0 { print("test " + e.line) }
            }
        }
    }
    // Map orientation (compass bearing of map up): estimated automatically from qualifying sessions' tracks + compass; cold start sets particle headings from it instead of guessing all directions
    var bearing = arg("--bearing").flatMap(Double.init)
    if !map.crosses.isEmpty {
        var ests: [(deg: Double, devDeg: Double, n: Int)] = []
        for (j, k) in keepIdx.enumerated() where j < r.tracks.count && k < headingSamples.count {
            if let e = MapBearingEstimator.estimate(track: r.tracks[j], headings: headingSamples[k]) {
                ests.append(e)
                print(String(format: "  map orientation %@: %.0f° (median deviation %.0f°, %d pieces)", sessions[k].name, e.deg, e.devDeg, e.n))
            }
        }
        if let b = MapBearingEstimator.combine(ests) {
            print(String(format: "map orientation: %.0f° (previously %@)", b, bearing.map { String(format: "%.0f°", $0) } ?? "none"))
            bearing = b
        }
    } else {
        // Room maps (offices, small shops): estimated with the same inertial compass as App cold start (raw magnetometer − App bias). Room maps used to have no orientation,
        // so App cold start could only guess heading over the full circle and took flat-field straight stretches for walking the opposite way. In the App declinationDeg = up + 180
        var ests: [(deg: Double, devDeg: Double, n: Int)] = []
        for (j, k) in keepIdx.enumerated() where j < r.tracks.count && k < sessions.count {
            let s = sessions[k]
            if let e = MapBearingEstimator.estimateDeclination(session: s, track: r.tracks[j], bias: SessionEvaluator.usableAppBias(s)) {
                ests.append(e)
                print(String(format: "  compass bearing %@: map +y %.0f° (median deviation %.0f°, %d pieces)", s.name, e.deg, e.devDeg, e.n))
            }
        }
        if let d = MapBearingEstimator.combine(ests, maxDevDeg: MapBearingEstimator.roomMaxDevDeg) {
            let b = (d + 180).truncatingRemainder(dividingBy: 360)
            print(String(format: "map orientation (inertial compass): up %.0f° (previously %@)", b, bearing.map { String(format: "%.0f°", $0) } ?? "none"))
            bearing = b
        }
    }
    // Visual feature map (rooms): the cloud script already picked it and checked that its frame matches the map's arAlign; only size is handled here
    var worldMap: Data?
    var wmWarnings: [String] = []
    if let wp = arg("--worldmap") {
        if let d = try? Data(contentsOf: URL(fileURLWithPath: wp)), !d.isEmpty {
            if let why = WorldMapPolicy.sizeProblem(d.count) {
                wmWarnings.append("visual feature map: \(why); not packed")
            } else {
                worldMap = d
                if d.count > WorldMapPolicy.warnBytes { wmWarnings.append("visual feature map is \(d.count / 1024 / 1024) MB, above \(WorldMapPolicy.warnBytes / 1024 / 1024) MB; phone downloads will be slow") }
                print("visual feature map \(d.count / 1024) KB packed")
            }
        } else {
            wmWarnings.append("cannot read visual feature map: \(wp); not packed")
        }
    }
    // Packing
    var meta = MapPackage.Meta(id: id, name: arg("--name") ?? id, kind: arg("--kind") ?? (map.crosses.isEmpty ? "room" : "store"),
                               version: Int64((Date().timeIntervalSince1970 * 1000).rounded()),
                               source: "cloud fusion of \(keptSessions.count - magExcluded.count) sessions (\(sessions.count) total, after quality screening)" + ((liveReport?.runsUsed ?? 0) > 0 ? ", merged \(liveReport!.runsUsed) live positioning records" : ""), mapUpBearingDeg: bearing,
                               magSource: "raw")
    meta.fieldCells = rm.field.coveredCells
    // 3-axis field map (map frame +x / +y / up): only for room maps up to 1000 m², with values only where at least two surveys overlap
    var vectorField: MagneticVectorField?
    var vectorIndex: [MagneticVectorField.Sample]?
    if let ex = segmentExport {
        let tv = Date()
        vectorField = MagneticVectorField.build(map: map, export: ex, excluding: Set(magExcluded))
        // Coarse lookup cells for live cold-start 3-axis takeover (same input as the evaluator's --vector-cold-start)
        vectorIndex = vectorField.flatMap {
            VectorPrior(field: $0, surveys: MagneticVectorField.surveys(from: ex, excluding: Set(magExcluded)))?.indexCells
        }
        if let vf = vectorField, let vp = arg("--vector-field-out") {
            // For debugging / comparison: node values and cells with data (JSON)
            let used = try vf.debugJSON()
            try used.write(to: URL(fileURLWithPath: vp))
        }
        if let vf = vectorField {
            print(String(format: "3-axis field map: %d cells (12.5 cm, about %.0f m², %.1f s), %d coarse lookup cells (1 m)", vf.supportedPatchCount, vf.supportedAreaM2,
                         Date().timeIntervalSince(tv), vectorIndex?.count ?? 0))
        } else {
            print("3-axis field map: not built (not enough 3-axis samples or fewer than two overlapping surveys)")
        }
    }
    meta.origin = "cloud"
    meta.sessions = keptSessions.count - magExcluded.count
    meta.bleTags = ble?.tags.count
    let pkg = try MapPackage.encode(meta: meta, mapJSON: mapData, field: rm.field, ble: ble, worldMap: worldMap, paint: paint?.serialized(), tagCSV: meta.kind == "store" ? tagCSV : nil,
                                     direction: map.crosses.isEmpty ? nil : try JSONEncoder().encode(DirectionCoverage.build(crosses: map.crosses, tracks: rm.tracks)),
                                     vectorField: vectorField, vectorIndex: vectorIndex)
    try pkg.write(to: URL(fileURLWithPath: out))
    print("map package \(pkg.count / 1024) KB → \(out)")
    var warnings: [String] = wmWarnings
    let flat = rm.field.flatness()
    if let f = flat {
        print(String(format: "field flatness: median 1 m undulation %.1f µT, %.0f%% of places < %.0f µT", f.contrastMedianUT, f.flatShare * 100, MagneticFieldMap.flatThresholdUT))
        if f.contrastMedianUT < MagneticFieldMap.flatThresholdUT {
            warnings.append(String(format: "the field is very flat (median 1 m undulation %.1f µT, %.0f%% of places < 2 µT): magnetics can only position coarsely, tracking relies mainly on steps and walls; ", f.contrastMedianUT, f.flatShare * 100)
                            + "draw shelves / aisles on the map, walk every aisle once in each direction, and expect cold start to need a longer walk (about 20 m) to recognize the position")
        }
    }
    if !magExcluded.isEmpty { warnings.append("not used in the field map (too little overlap with the main body): \(magExcluded.joined(separator: ", ")); joins automatically after surveying an overlapping stretch") }
    if let rp = arg("--report") {
        let rep = Report(mapId: id, name: meta.name, version: meta.version, sessions: rm.sessions, components: r.components,
                         fieldCells: rm.field.coveredCells, bleTags: ble?.tags.count ?? 0, coverage: coverage, coveredM2: covered,
                         walkableM2: walkableM2, unfinishedCorridors: unfinished, tests: tests, packageBytes: pkg.count, warnings: warnings,
                         tagMismatches: tagMismatches, quality: quality, corrections: corrStats,
                         zones: zoneStatus, nextZone: nextZone, nextZoneEntry: nextEntry, magExcluded: magExcluded, live: liveReport,
                         registration: pb.registration.isEmpty ? nil : pb.registration,
                         segments: segmentCounts, segmentEdits: editSet?.edits.count,
                         fieldContrastMedianUT: flat.map { ($0.contrastMedianUT * 100).rounded() / 100 },
                         fieldFlatShare: flat.map { ($0.flatShare * 1000).rounded() / 1000 },
                         samePlaceBias: pb.samePlaceBias)
        let enc = JSONEncoder(); enc.outputFormatting = [.prettyPrinted, .sortedKeys]
        try enc.encode(rep).write(to: URL(fileURLWithPath: rp))
    }
    for w in warnings { print("⚠️ \(w)") }
} catch {
    print("error: \(error)")
    exit(1)
}
