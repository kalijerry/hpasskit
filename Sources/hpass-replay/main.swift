import Foundation
import HPASSKit

// Offline replay: rerun "inertial navigation + magnetic particle filter" on a recorded session and compare with position truth.
//
//   swift run hpass-replay --session <session dir> --map map.json --truth truth.csv \
//        [--magmap magmap.json] [--cold] [--vio] [--depth depth_lateral.csv] [--out replay.csv]
//
// --vio: use ARKit poses (arkit_pose.csv) as the motion model, matching the App's live positioning with visual odometry on.
//
// truth.csv is exported by `tools/magmap.py --truth-dir`. Without --magmap only inertial navigation is replayed (aisle constraints),
// to see the inertial drift itself; with it, the magnetic filter result is printed too, and comparing the two shows how much magnetic correction helps.

func arg(_ name: String) -> String? {
    guard let i = CommandLine.arguments.firstIndex(of: name), i + 1 < CommandLine.arguments.count else { return nil }
    return CommandLine.arguments[i + 1]
}
func fail(_ msg: String) -> Never {
    FileHandle.standardError.write(Data((msg + "\n").utf8))
    exit(1)
}
// --truth may be omitted: replays data recorded by the App's positioning (mag-tracks/<name>_files), cold start only, printing the track and jump count
let truthPath = arg("--truth")
let packagePath = arg("--package")
let mapPath = arg("--map")
guard let sessionDir = arg("--session"), mapPath != nil || packagePath != nil,
      truthPath != nil || CommandLine.arguments.contains("--cold") else {
    fail("usage: hpass-replay --session <dir> (--map map.json [--magmap magmap.json] | --package map.bin) (--truth truth.csv | --cold) [--live-profile [--heading-correction [--walking-direction]]] [--out replay.csv]")
}
let cold = CommandLine.arguments.contains("--cold")
let liveProfile = CommandLine.arguments.contains("--live-profile")
let headingCorrection = CommandLine.arguments.contains("--heading-correction")
let useVIO = CommandLine.arguments.contains("--vio")
if headingCorrection && !liveProfile { fail("--heading-correction requires --live-profile") }
if liveProfile && useVIO { fail("--live-profile only replays step counting with the camera off") }
if packagePath != nil && (mapPath != nil || arg("--magmap") != nil) {
    fail("--package already contains geometry and the field map; do not also pass --map or --magmap")
}

func rows(_ path: String) -> [[String]] {
    guard let text = try? String(contentsOfFile: path, encoding: .utf8) else { fail("cannot read \(path)") }
    return text.split(separator: "\n").dropFirst().map { $0.split(separator: ",", omittingEmptySubsequences: false).map(String.init) }
}

let storeMap: StoreMap
let package: MapPackage.Contents?
do {
    package = try packagePath.map { try MapPackage.decode(Data(contentsOf: URL(fileURLWithPath: $0))) }
    if let mapPath {
        storeMap = try StoreDataLoader.loadMap(Data(contentsOf: URL(fileURLWithPath: mapPath)))
    } else if let package {
        storeMap = try StoreDataLoader.loadMap(package.mapJSON)
    } else {
        fail("missing map")
    }
} catch { fail("failed to parse map: \(error)") }
var field: MagneticFieldMap?
field = package?.field
if let mp = arg("--magmap") {
    do { field = try StoreDataLoader.loadMagneticField(Data(contentsOf: URL(fileURLWithPath: mp))) } catch { fail("failed to parse field map: \(error)") }
}

struct TruthPoint { var t: Int64; var p: Point2 }
let truth = (truthPath.map(rows) ?? []).compactMap { r -> TruthPoint? in
    guard r.count >= 3, let t = Int64(r[0]), let x = Double(r[1]), let y = Double(r[2]) else { return nil }
    return TruthPoint(t: t, p: Point2(x, y))
}
guard truth.count > 10 || truthPath == nil else { fail("too few truth points") }
let t0Truth: Int64 = truth.first?.t ?? 0

func truthAt(_ t: Int64) -> Point2? {
    guard let first = truth.first, let last = truth.last, t >= first.t, t <= last.t else { return nil }
    var lo = 0, hi = truth.count - 1
    while hi - lo > 1 { let m = (lo + hi) / 2; if truth[m].t <= t { lo = m } else { hi = m } }
    let a = truth[lo], b = truth[hi]
    let f = b.t > a.t ? Double(t - a.t) / Double(b.t - a.t) : 0
    return Point2(a.p.x + (b.p.x - a.p.x) * f, a.p.y + (b.p.y - a.p.y) * f)
}

var liveInputs = MagneticInputGate()
let imu = rows(sessionDir + "/imu.csv").compactMap { IMUSample.fromCSV($0) }.filter {
    $0.tMs >= t0Truth - 3000 && (!liveProfile || liveInputs.acceptIMU(tMs: $0.tMs))
}

// Start and heading: the first truth point, and the direction of travel over the first 1.5 m
let start = truth.first?.p ?? .zero
var heading: Double?
if let far = truth.first(where: { $0.p.distance(to: start) >= 150 }) {
    heading = atan2(far.p.x - start.x, far.p.y - start.y)
}

let sessionMeta = (try? JSONSerialization.jsonObject(with: Data(contentsOf: URL(fileURLWithPath: sessionDir + "/meta.json")))) as? [String: Any]
let carryMotion = liveProfile && (sessionMeta?["carry_motion"] as? Bool ?? true)
let declination = package?.meta.mapUpBearingDeg.map { ($0 + 180).truncatingRemainder(dividingBy: 360) }
let legacyColdCompass = liveProfile && cold && !headingCorrection && declination != nil
// Same inertial configuration as the App's live positioning screen and hpass-eval --motion pdr-imu (FusionEngine.live), compass off.
// With a field map, inertial output only feeds increments to the particle filter: aisle constraints off (cold-start absolute position / heading are arbitrary, and projecting onto aisles would clip increments)
let fusion = FusionEngine.live(corridors: field == nil ? storeMap.crosses : [], start: cold ? Point2(storeMap.width / 2, storeMap.height / 2) : start,
                               headingRad: cold ? (legacyColdCompass ? nil : 0) : (headingCorrection ? (heading ?? 0) : heading),
                               compass: legacyColdCompass, declinationDeg: declination, carryMotion: carryMotion,
                               mapAreaM2: headingCorrection ? storeMap.width * storeMap.height / 10_000 : nil)
fusion.config.walkingDirectionPDR = !useVIO && fusion.config.turnAwarePDR
    && CommandLine.arguments.contains("--walking-direction") && !CommandLine.arguments.contains("--no-walking-direction")

let extractor = MagneticFeatureExtractor()
// Field trust: like the App, use the raw magnetometer to detect system recalibration (accuracy only without mag_raw.csv)
let trustMon = MagneticTrustMonitor()
if liveProfile { extractor.normCheck = trustMon.config }
let rawMag: [(t: Int64, v: (Double, Double, Double))] = FileManager.default.fileExists(atPath: sessionDir + "/mag_raw.csv")
    ? rows(sessionDir + "/mag_raw.csv").compactMap { r in
        guard r.count >= 4, let t = Int64(r[0]), let x = Double(r[1]), let y = Double(r[2]), let z = Double(r[3]) else { return nil }
        if liveProfile && !liveInputs.acceptRaw((x, y, z), tMs: t) { return nil }
        return (t, (x, y, z)) }
    : []
let accuracyByT: [Int64: Int] = Dictionary(rows(sessionDir + "/imu.csv").compactMap { r -> (Int64, Int)? in
    guard r.count >= 11, let t = Int64(r[0]), let a = Int(r[10]) else { return nil }
    return (t, a) }, uniquingKeysWith: { a, _ in a })
var rawIdx = 0
var trustNow = 1.0
// Field source matches the map: when the map is raw (raw magnetometer minus bias), so is this, with the bias as the median since start (same as the App)
let mapSource: String = arg("--magmap").flatMap { try? Data(contentsOf: URL(fileURLWithPath: $0)) }.map(StoreDataLoader.loadMagSource)
    ?? package?.meta.magSource ?? "calibrated"
let useRaw = mapSource == "raw" && !rawMag.isEmpty && !CommandLine.arguments.contains("--calibrated")
let biasTracker = RawBiasTracker()
var featIdx = 0
var liveRawGate = MagObservationGate()
var rawDelivery = RawMagneticDelivery()
/// rawIdx starts at 0 and the first raw reading may not have arrived yet. Live replay never uses future data.
func pairedRaw(at tMs: Int64) -> (Double, Double, Double)? {
    guard !rawMag.isEmpty else { return nil }
    let r = rawMag[rawIdx]
    guard !liveProfile || r.t <= tMs, abs(r.t - tMs) <= (liveProfile ? 30 : 20) else { return nil }
    return r.v
}

/// Simulates the horizontal component bias (µT) caused by phone bias error when "walking the opposite way".
let bhOffset = arg("--bh-offset").flatMap(Double.init) ?? 0
func skew(_ f: MagneticFeature?) -> MagneticFeature? {
    guard var x = f, bhOffset != 0 else { return f }
    x.horizontal += bhOffset
    x.total = (x.vertical * x.vertical + x.horizontal * x.horizontal).squareRoot()
    return x
}
func featureStep(_ s: IMUSample) -> MagneticFeature? { skew(featureStepRaw(s)) }
func featureStepRaw(_ s: IMUSample) -> MagneticFeature? {
    guard useRaw else { return liveProfile ? extractor.processNew(s) : extractor.process(s) }
    extractor.updateGravity(s)
    if let r = pairedRaw(at: s.tMs) {
        biasTracker.add(tMs: s.tMs, raw: r, calibrated: (s.mx, s.my, s.mz))
    }
    guard biasTracker.isReady else {
        if liveProfile {
            // When switching to raw readings, do not replay the warm-up field backwards; like the live callback, only later readings are processed.
            while featIdx < rawMag.count && rawMag[featIdx].t <= s.tMs { featIdx += 1 }
            return extractor.processNew(magnetic: (s.mx, s.my, s.mz), tMs: s.tMs)
        }
        return extractor.process(magnetic: (s.mx, s.my, s.mz), tMs: s.tMs)
    }
    var f: MagneticFeature?
    while featIdx < rawMag.count && rawMag[featIdx].t <= s.tMs {
        let row = rawMag[featIdx]
        if let m = biasTracker.corrected(row.v) {
            if liveProfile {
                if let new = extractor.processNew(magnetic: m, tMs: row.t) {
                    liveRawGate.offer(new, tMs: row.t)
                }
            } else { f = extractor.process(magnetic: m, tMs: row.t) }
        }
        featIdx += 1
    }
    return liveProfile ? liveRawGate.current(at: s.tMs) : f
}
func updateTrust(_ s: IMUSample) {
    while rawIdx + 1 < rawMag.count && rawMag[rawIdx + 1].t <= s.tMs { rawIdx += 1 }
    let raw = pairedRaw(at: s.tMs)
    trustNow = trustMon.update(tMs: s.tMs, calibrated: (s.mx, s.my, s.mz), raw: useRaw ? nil : raw, accuracy: accuracyByT[s.tMs] ?? 2)
}
var localizer: MagneticLocalizer?
if liveProfile && field == nil { fail("--live-profile requires a field map") }
if let f = field {
    var cfg = MagneticConfig()
    let corridors = storeMap.crosses.isEmpty ? nil : WalkableMap(crosses: storeMap.crosses, widthCm: storeMap.width, heightCm: storeMap.height)
    let walk: WalkableMap?
    if liveProfile {
        cfg = cold ? .liveColdStart(visualOdometry: false, mapAreaM2: storeMap.width * storeMap.height / 10_000)
            : .tracking(odometry: .pdr, headingKnown: heading != nil)
        cfg.compassFreeHeading = headingCorrection
        cfg.carryModeAdaptive = carryMotion
        walk = WalkableMap(roomsOf: storeMap) ?? corridors
        if walk?.rooms != nil {
            cfg.roomConstraints = true
            cfg.reportRoom = true
            cfg.stationaryFreeze = true
        }
    } else {
        walk = corridors
        if cold { cfg.initialHeadingBiasSigmaDeg = 30 }
    }
    // Experimental parameters: feature weights, jump confirmation count, post-convergence position noise
    if let w = arg("--weights")?.split(separator: ",").compactMap({ Double($0) }), w.count == 3 { cfg.featureWeights = (w[0], w[1], w[2]) }
    if let n = arg("--confirm").flatMap(Int.init) { cfg.jumpConfirmUpdates = n }
    if let f = arg("--conv-noise").flatMap(Double.init) { cfg.convergedPositionNoiseFraction = f }
    if useVIO && !cold && CommandLine.arguments.contains("--tight") {
        cfg.initialHeadingBiasSigmaDeg = 5; cfg.headingBiasWalkDegPerM = 1; cfg.positionNoiseFraction = 0.04
        cfg.initialScaleSigma = 0.03; cfg.scaleWalkPerM = 0.003
    } else if !useVIO && !liveProfile {
        cfg.initialScaleSigma = 0.15            // step counting can be 30% off in step length
    }
    let loc = MagneticLocalizer(field: f, walkable: walk, config: cfg)
    loc.includeDisplayUncertainty = true
    localizer = loc
    loc.reset(start: cold ? nil : start, spreadCm: liveProfile ? TrackingProfile.startSpreadCm : 50,
              headingUnknown: cold || (liveProfile && heading == nil), priorFraction: legacyColdCompass ? 0.5 : 0)
    if carryMotion {
        let preserveHeading = fusion.config.walkingDirectionPDR
        fusion.onCarryEvent = { [weak loc] event in _ = loc?.apply(event, preserveHeading: preserveHeading) }
    }
    if cold, let l = localizer { print(String(format: "cold start area: region with field data %.0f m²", l.mappedAreaM2)) }
}

var pdrErr: [Double] = [], pfErr: [Double] = []
var convergedAtMs: Int64?
var out = ["t_ms,truth_x,truth_y,pdr_x,pdr_y,pf_x,pf_y,pdr_err,pf_err,unc,conf"]
var latestFeature: MagneticFeature?
var lastPDR: Point2?
var pdrPos: Point2 = start

var lastShownPF: Point2?
var jumps = 0
var headingSigma: [Double] = []
var acceptedHeading = 0
var trackedPDR = 0
func record(_ t: Int64, _ shownPDR: Point2, _ pf: MagneticEstimate?, pdrHeading: Double? = nil) {
    if let e = pf, e.converged {
        if let h = pdrHeading {
            trackedPDR += 1
            if let s = e.headingBiasSigmaRad { headingSigma.append(s * 180 / .pi) }
            if e.correctedHeading(pdrHeadingRad: h) != nil { acceptedHeading += 1 }
        }
        if let l = lastShownPF, l.distance(to: e.position) > 200 { jumps += 1 }
        lastShownPF = e.position
    }
    if let e = pf, e.converged, convergedAtMs == nil, truth.isEmpty { convergedAtMs = t }
    guard let tr = truthAt(t) else {
        if truth.isEmpty, let e = pf {
            out.append([String(t), "", "", Fmt.f1(shownPDR.x), Fmt.f1(shownPDR.y), Fmt.f1(e.position.x), Fmt.f1(e.position.y),
                        "", "", Fmt.f1(e.reportedUncertaintyCm), String(format: "%.2f", e.confidence)].joined(separator: ","))
        }
        return
    }
    let pe = shownPDR.distance(to: tr)
    let fe = pf.map { $0.position.distance(to: tr) }
    if let e = pf, e.converged, convergedAtMs == nil { convergedAtMs = t }
    // Gating: when the filter is not confident (not converged / lost) the App shows no position, so it is not counted in the error here either
    if localizer == nil || pf?.converged == true {
        pdrErr.append(pe)
        if let fe { pfErr.append(fe) }
    }
    out.append([String(t), Fmt.f1(tr.x), Fmt.f1(tr.y), Fmt.f1(shownPDR.x), Fmt.f1(shownPDR.y),
                pf.map { Fmt.f1($0.position.x) } ?? "", pf.map { Fmt.f1($0.position.y) } ?? "",
                Fmt.f1(pe), fe.map(Fmt.f1) ?? "", pf.map { Fmt.f1($0.reportedUncertaintyCm) } ?? "",
                pf.map { String(format: "%.2f", $0.confidence) } ?? ""].joined(separator: ","))
}

if useVIO {
    // Visual odometry as motion model: known start uses the aligner (heading from the first 1.5 m of truth); cold start uses raw ARKit displacement directly (particles guess the rotation)
    struct Pose { var t: Int64; var a: Point2; var ok: Bool }
    let poses = rows(sessionDir + "/arkit_pose.csv").compactMap { r -> Pose? in
        guard r.count >= 9, let t = Int64(r[0]), let x = Double(r[1]), let z = Double(r[3]) else { return nil }
        return Pose(t: t, a: Point2(x * 100, z * 100), ok: r[8] == "2")
    }.filter { $0.t >= t0Truth }
    let aligner = VisualOdometryAligner()
    var anchored = false
    var lastA: Point2?
    var accum = Point2.zero
    var k = 0
    for p in poses {
        while k < imu.count && imu[k].tMs <= p.t { updateTrust(imu[k]); latestFeature = featureStep(imu[k]) ?? latestFeature; k += 1 }
        var delta = Point2.zero
        if cold {
            if let la = lastA, p.ok { delta = p.a - la }
            lastA = p.a
        } else {
            if !anchored, p.ok { aligner.anchor(map: start, ar: p.a, headingRad: heading); anchored = true; continue }
            if case .aligned(let pos, let d) = aligner.process(ar: p.a, trackingNormal: p.ok) { delta = d; pdrPos = pos }
        }
        accum = accum + delta
        guard accum.length >= 20 else { continue }
        if cold { pdrPos = pdrPos + accum }
        let est = localizer?.step(delta: accum, feature: latestFeature, trust: trustNow)
        accum = .zero
        record(p.t, pdrPos, est)
    }
} else {
    var freeze = StationaryFreezeDetector()
    for s in imu {
        updateTrust(s)
        let fresh = featureStep(s)
        if let f = fresh { latestFeature = f }
        let feat = liveProfile ? fresh : latestFeature
        guard let o = fusion.process(s) else { continue }
        let delta = lastPDR.map { o.position - $0 } ?? .zero
        lastPDR = o.position
        if let loc = localizer, loc.config.stationaryFreeze {
            loc.feedStationary(&freeze, tMs: o.tMs, still: !o.isMoving, stepCount: o.stepCount)
        }
        // Match the live raw adapter: use the last eligible real row, even
        // when it arrived on a previous, non-output IMU tick.
        func takeFreshEvidence() -> Bool {
            guard liveProfile else { return true }
            guard useRaw && biasTracker.isReady else { return fresh != nil }
            return rawDelivery.take(fresh == nil ? nil : liveRawGate.latest?.tMs, for: o)
        }
        let est = localizer?.step(delta: delta, feature: feat, trust: trustNow,
                                  magneticReadingFresh: takeFreshEvidence(),
                                  walkingDirection: o.walkingDirection)
        record(o.tMs, o.position, est, pdrHeading: o.headingRad)
    }
}

enum Fmt { static func f1(_ v: Double) -> String { String(format: "%.1f", v) } }

func stats(_ name: String, _ e: [Double]) {
    guard !e.isEmpty else { print("\(name): no data"); return }
    let s = e.sorted()
    print(String(format: "%@: n=%d  median %.0f cm  P90 %.0f cm  max %.0f cm  last %.0f cm", name, s.count,
                 s[s.count / 2], s[Int(Double(s.count) * 0.9)], s[s.count - 1], e[e.count - 1]))
}
print("session \(sessionDir), IMU \(imu.count) samples, truth \(truth.count) points, \(cold ? "cold start" : "known start"), motion model \(useVIO ? "visual odometry" : "step counting")")
stats(useVIO ? "visual odometry (no magnetics)" : "inertial (aisle constraints)", pdrErr)
if localizer != nil {
    stats("magnetic particle filter", pfErr)
    if trackedPDR > 0 {
        print("tracking ticks with a reportable posterior heading: \(acceptedHeading)/\(trackedPDR)")
        if !headingSigma.isEmpty {
            let s = headingSigma.sorted()
            print(String(format: "main-cluster heading spread on tracking ticks: median %.1f°, P90 %.1f° (not heading error)",
                         s[s.count / 2], s[min(s.count - 1, Int(Double(s.count) * 0.9))]))
        }
    }
    let tStart = truth.first?.t ?? imu.first?.tMs ?? 0
    if cold { print(convergedAtMs.map { "cold start converged at \(Double($0 - tStart) / 1000) s" } ?? "cold start did not converge") }
}
// LiDAR lateral distance check: ray-cast against map shelves along the truth track's direction of travel and compare with measured left / right shelf distances
if let depthPath = arg("--depth"), !storeMap.physicalShelves.isEmpty {
    let rc = ShelfRaycaster(shelves: storeMap.physicalShelves, widthCm: storeMap.width, heightCm: storeMap.height)
    var errL: [Double] = [], errR: [Double] = [], gapMeasured: [Double] = [], gapPredicted: [Double] = []
    for r in rows(depthPath) {
        guard r.count >= 5, let t = Int64(r[0]), let p = truthAt(t),
              let a = truthAt(t - 500), let b = truthAt(t + 500), a.distance(to: b) > 40 else { continue }
        let heading = atan2(b.x - a.x, b.y - a.y)
        let (pl, pr) = rc.lateral(from: p, headingRad: heading, maxCm: 450)
        let ml = Double(r[1]), mr = Double(r[2])
        if let ml, let pl { errL.append(abs(ml - pl)) }
        if let mr, let pr { errR.append(abs(mr - pr)) }
        if let ml, let mr, let pl, let pr { gapMeasured.append(ml + mr); gapPredicted.append(pl + pr) }
    }
    print("\nLiDAR lateral distance vs map shelves (along the truth track)")
    stats("  left distance error", errL)
    stats("  right distance error", errR)
    stats("  aisle clear width error", zip(gapMeasured, gapPredicted).map { abs($0 - $1) })
    print("  reading: only with median error within 30 cm and enough samples is it worth switching LiDAR to \"take part in positioning\";")
    print("        large errors mean depth conversion or shelf placement disagrees with the map; keep it off.")
}
print("\(liveProfile ? "tracking candidate" : "displayed position") jumps (consecutive > 2 m): \(jumps)")
if !useVIO { print(fusion.walkingDirectionDiagnostics.line); print(fusion.gaitDirectionDiagnostics.line) }
print("field trust: system recalibration detected \(trustMon.jumpCount) times; field source \(useRaw ? "raw magnetometer minus bias" : "iOS calibrated")")
if let path = arg("--out") { try? out.joined(separator: "\n").write(toFile: path, atomically: true, encoding: .utf8) }
