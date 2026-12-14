import Foundation

/// Magnetic positioning that runs alongside survey collection (cold start, start and heading unknown); the same as "auto locate" on the live positioning page:
/// raw magnetometer minus bias → features; ARKit displacement (in its own frame) as motion; a particle filter finds the position.
///
/// Two uses:
/// 1. Automatic start: in areas that already have a magnetic map, just start walking after starting collection; once located it becomes the start, no long-press or heading needed;
/// 2. Accuracy test: the survey track (ARKit + aisle snapping) is the reference for how far magnetic positioning is off.
///
/// Not thread-safe; make all calls on one serial queue.
public final class ShadowLocalizer {
    public let localizer: MagneticLocalizer
    public let rotFit = ARMapRotationFit()
    public let useRawMag: Bool

    private let extractor = MagneticFeatureExtractor()
    private let bias = RawBiasTracker()
    /// This phone's bias calibrated by the app (µT): when present it is always subtracted from the raw magnetometer instead of estimating "raw − iOS calibrated"
    /// (as the app's live positioning does with a saved bias, see meta `mag_calibration` = app_hard_iron). The evaluator sets it from the session's `appBias`
    public var fixedBias: (Double, Double, Double)?
    private var inputs = MagneticInputGate()
    private var latest: MagneticFeature?
    private(set) var lastSequenceSampleMs: Int64?
    var captureSequenceObservationTimes = false
    /// Most recent field features (diagnostics: residual of readings against the map)
    public var latestFeature: MagneticFeature? { latest }
    var latestFeatureSampleMs: Int64? { extractor.lastMagneticSampleMs }
    private var lastA: Point2?
    private var accum = Point2.zero
    private var accumulatedWalkingDirection: WalkingDirectionMotion?

    public private(set) var estimate: MagneticEstimate?
    /// Distance walked (cm) continuously (no jumps) since convergence
    public private(set) var stableCm = 0.0
    /// ARKit position at the most recent step (same time as estimate)
    public private(set) var estimateA: Point2?

    /// Feed the filter once per this distance walked (cm)
    public var stepCm = 20.0
    /// BLE fingerprints (when present, every second use the last 2.5 s of tag readings as coarse positioning, as the live page does)
    public var bleMap: BLEFingerprintMap?
    private var bleWindow: [(t: Int64, id: String, rssi: Double)] = []
    private var lastBle: Int64 = 0
    /// BLE cross-check / outside-surveyed-area detection (see BLEAssist)
    public var crossCheckEnabled = true
    private var assist: BLEAssist?
    public var crossCheckResets: Int { assist?.resets ?? 0 }
    public var outsideSurveyed: Bool { assist?.outsideSurveyed ?? false }

    /// Wi-Fi cold start (see WiFiColdStartProfile; only Android can scan Wi-Fi). Turned on with `enableWiFi`; nil = unused
    public private(set) var wifiMap: WiFiFingerprintMap?
    /// Particles already spread from the first Wi-Fi fix
    public private(set) var wifiSeeded = false
    /// Number of Wi-Fi fixes used
    public private(set) var wifiFixes = 0
    /// Number of particle re-spreads (several Wi-Fi fixes in a row far from the particles, see WiFiColdStartProfile.reseedDistanceCm)
    public private(set) var wifiReseeds = 0
    private var wifiFarFixes: [Point2] = []

    /// - Parameter coldStartGate: enable the cold-start convergence gate (`MagneticConfig.applyColdStartGate`): only active before any external position prior
    ///   (coarse BLE / tag range) has been used; declares a fix only after enough walking with a prominent enough peak, preferring no answer to a wrong one. Off by default (original behaviour).
    /// - Parameter visualOdometry: which motion source selects the cold-start profile (`MagneticConfig.liveColdStart`). Default true (ARKit poses, original behaviour);
    ///   the evaluator's `.pdrIMU` (real dead reckoning) passes false, matching the app's cold start without visual odometry.
    /// - Parameter mapAreaM2: map bounding area (m²), passed to `liveColdStart` as on the app's live page: stronger cold-start search on small venues
    ///   (`SmallMapColdStart`). nil = unknown (original behaviour; the shadow positioner during collection does not pass it). The evaluator passes the map's bounding area.
    public init(field: MagneticFieldMap, walkable: WalkableMap?, useRawMag: Bool,
                configure: ((inout MagneticConfig) -> Void)? = nil, seed: UInt64 = 1, coldStartGate: Bool = false,
                visualOdometry: Bool = true, mapAreaM2: Double? = nil) {
        // Same cold-start profile as the live page (hybridOffset measured on the same sessions: P90 258→131 cm, first fix 7→4 m),
        // with one difference: the shadow positioner during collection / automatic start and evaluation by default still report a position from magnetics alone;
        // the app's behaviour (no report from magnetics alone) is hpass-eval --no-mag-only-cold-fix (all Lab cold-start scenarios run that way)
        var cfg = MagneticConfig.liveColdStart(visualOdometry: visualOdometry, mapAreaM2: mapAreaM2)
        cfg.magOnlyColdStartReports = true
        if coldStartGate {
            cfg.applyColdStartGate()
            cfg.uniformHeadingForInjection = true   // cold start does not know the heading: injected particles get all headings too
        }
        configure?(&cfg)
        localizer = MagneticLocalizer(field: field, walkable: walkable, config: cfg, seed: seed)
        localizer.reset(start: nil, headingUnknown: true)
        self.useRawMag = useRawMag
    }

    /// Filter by the app's field-strength range only in positioning replay; calibration and map diagnostics use the raw range.
    func enablePositioningNormCheck() { extractor.normCheck = .init() }

    public func imu(_ s: IMUSample, useCalibratedBeforeRaw: Bool = false) {
        guard inputs.acceptIMU(tMs: s.tMs) else { return }
        extractor.updateGravity(s)
        if useRawMag && fixedBias != nil {
            if useCalibratedBeforeRaw && inputs.raw == nil {
                latest = extractor.process(magnetic: (s.mx, s.my, s.mz), tMs: s.tMs) ?? latest
            }
            // Features come from each raw magnetometer sample (rawMag); only gravity is updated here
        } else if useRawMag {
            if let r = inputs.pairedRaw(at: s.tMs) { bias.add(tMs: s.tMs, raw: r, calibrated: (s.mx, s.my, s.mz)) }
            if !bias.isReady { latest = extractor.process(magnetic: (s.mx, s.my, s.mz), tMs: s.tMs) ?? latest }
        } else {
            latest = extractor.process(magnetic: (s.mx, s.my, s.mz), tMs: s.tMs) ?? latest
        }
    }

    public func rawMag(tMs: Int64, _ v: (Double, Double, Double)) {
        guard inputs.acceptRaw(v, tMs: tMs) else { return }
        if useRawMag, let b = fixedBias {
            latest = extractor.process(magnetic: (v.0 - b.0, v.1 - b.1, v.2 - b.2), tMs: tMs) ?? latest
        } else if useRawMag, let m = bias.corrected(v) { latest = extractor.process(magnetic: m, tMs: tMs) ?? latest }
    }

    /// Injected loss for sensor-only replay. The baseline uses the legacy loss
    /// transition; the experimental localizer restarts its global search.
    func forceReplayLoss() {
        localizer.declareLost()
        localizer.releaseStationaryFreeze()
        estimate = nil
        estimateA = nil
        stableCm = 0
        rotFit.reset()
        accum = .zero
        accumulatedWalkingDirection = nil
        lastA = nil
        latest = nil
        lastSequenceSampleMs = nil
        inputs = MagneticInputGate()
        bias.reset()
        extractor.reset()
    }

    public func bleReading(tMs: Int64, id: String, rssi: Double) {
        guard bleMap != nil else { return }
        bleWindow.append((tMs, id, rssi))
        if bleWindow.count > 3000 { bleWindow.removeFirst(bleWindow.count - 3000) }
    }

    private func bleTick(_ t: Int64) {
        // Wi-Fi cold start does not use BLE: BLEAssist's loss detection would return the filter to the unconverged state (full-weight magnetics + map-wide injection),
        // while the reported position would still be the Wi-Fi-gated weighted mean, silently becoming another algorithm
        guard wifiMap == nil else { return }
        guard let m = bleMap, t - lastBle >= 1000 else { return }
        lastBle = t
        bleWindow.removeAll { $0.t < t - 2500 || $0.t > t }
        var acc: [String: (Double, Int)] = [:]
        for r in bleWindow { let a = acc[r.id] ?? (0, 0); acc[r.id] = (a.0 + r.rssi, a.1 + 1) }
        if assist == nil || assist!.map.tags.count != m.tags.count { assist = BLEAssist(map: m) }
        assist!.crossCheckEnabled = crossCheckEnabled
        assist!.tick(obs: acc.mapValues { $0.0 / Double($0.1) }, localizer: localizer,
                     current: localizer.isConverged ? estimate?.position : nil, candidate: estimate?.position)
    }

    /// Enable Wi-Fi cold start: the filter switches to the Wi-Fi cold-start profile (configure still applies last); no position is reported before the first Wi-Fi fix.
    public func enableWiFi(_ map: WiFiFingerprintMap, odometry: OdometrySource, configure: ((inout MagneticConfig) -> Void)? = nil) {
        var cfg = MagneticConfig.wifiColdStart(odometry: odometry)
        configure?(&cfg)
        localizer.config = cfg
        wifiMap = map
        wifiSeeded = false
        wifiFarFixes = []
    }

    /// One Wi-Fi scan (only useful with Wi-Fi cold start enabled). The first fix spreads the particles; each later one is a heavy-tailed position observation.
    public func wifiScan(_ scan: WiFiScan) {
        guard let m = wifiMap, let fix = m.locate(scan, k: WiFiColdStartProfile.neighbours) else { return }
        wifiFixes += 1
        if !wifiSeeded {
            localizer.reset(start: fix.position, spreadCm: WiFiColdStartProfile.seedSpreadCm, headingUnknown: true, walkableTries: 30)
            wifiSeeded = true
            return
        }
        // The tracking profile never declares loss and injects no particles after a fix, so particles stay near the first fix: an outlying first fix could never be pulled back.
        // Fixes far from the particles (beyond 3σ) are skipped at first (single outlier); if several in a row are, re-spread around their mean
        if fix.position.distance(to: localizer.weightedSpread().mean) > WiFiColdStartProfile.reseedDistanceCm {
            wifiFarFixes.append(fix.position)
            if wifiFarFixes.count >= WiFiColdStartProfile.reseedAfterFixes {
                let c = Point2(wifiFarFixes.map(\.x).reduce(0, +) / Double(wifiFarFixes.count),
                               wifiFarFixes.map(\.y).reduce(0, +) / Double(wifiFarFixes.count))
                localizer.reset(start: c, spreadCm: WiFiColdStartProfile.seedSpreadCm, headingUnknown: true, walkableTries: 30)
                wifiFarFixes = []
                wifiReseeds += 1
            }
            return
        } else {
            wifiFarFixes = []
        }
        localizer.applyRobustPositionPrior(fix.position, sigmaCm: WiFiColdStartProfile.priorSigmaCm, nu: WiFiColdStartProfile.priorNu)
    }

    /// ARKit pose. Returns a new estimate when fed to the filter. BLE is used only when `tMs` is given.
    @discardableResult
    public func pose(a: Point2, normal: Bool, tMs: Int64? = nil) -> MagneticEstimate? {
        guard normal else { lastA = nil; return nil }
        defer { lastA = a }
        guard let l = lastA else { return nil }
        let d = a - l
        guard d.length < 300 else { return nil }          // ARKit frame reset
        return odometryStep(delta: d, tMs: tMs, a: a)
    }

    /// A displacement (cm, same convention as particle motion): fed to the filter once `stepCm` has accumulated, then returns the new estimate.
    /// Shared by ARKit poses (`pose`) and dead reckoning (the evaluator's `.pdrIMU`: increments of the FusionEngine output position).
    /// - Parameters:
    ///   - tMs: BLE is used only when given
    ///   - a: position at the end of this step in the motion source's own frame (ARKit), only for the map heading fit `rotFit`; nil = no fit
    @discardableResult
    public func odometryStep(delta d: Point2, tMs: Int64?, a: Point2? = nil,
                             walkingDirection: WalkingDirectionMotion? = nil) -> MagneticEstimate? {
        accum = accum + d
        if d.length > 0 {
            accumulatedWalkingDirection = walkingDirection?.merging(accumulatedWalkingDirection)
        }
        guard accum.length >= stepCm else { return nil }
        let step = accum
        let direction = accumulatedWalkingDirection
        accum = .zero
        accumulatedWalkingDirection = nil
        let prev = estimate
        if let t = tMs { bleTick(t) }
        var e: MagneticEstimate
        if wifiMap != nil {
            // Wi-Fi cold start: before the first Wi-Fi fix, do not move the filter or report; afterwards report the weighted mean of all particles, a fix only when the spread is small enough
            // (thresholds in WiFiColdStartProfile: starting to report needs both position and heading concentrated; once reporting, the position threshold is a bit looser)
            guard wifiSeeded else {
                estimate = MagneticEstimate(position: .zero, uncertaintyCm: .infinity, confidence: 0, effectiveRatio: 1,
                                            updates: 0, converged: false)
                stableCm = 0
                return estimate
            }
            e = localizer.step(delta: step, feature: latest, trust: 1, walkingDirection: direction)
            let (mean, spread, headingSpread) = localizer.weightedSpread()
            e.position = mean
            e.uncertaintyCm = spread
            e.displayDisagreementCm = nil // The published point is now the Wi-Fi mean, not the magnetic anchor.
            let gate = prev?.converged == true ? WiFiColdStartProfile.holdSpreadCm : WiFiColdStartProfile.reportSpreadCm
            e.converged = spread < gate && headingSpread < WiFiColdStartProfile.reportHeadingSpreadDeg
        } else {
            let fresh: Bool
            // Old callers without pose timestamps can still use new magnetometer samples; only the age check is skipped.
            if let sample = extractor.lastMagneticSampleMs,
               lastSequenceSampleMs.map({ sample > $0 }) ?? true,
               tMs.map({ sample <= $0 && $0 - sample <= 250 }) ?? true {
                fresh = true
                lastSequenceSampleMs = sample
            } else {
                fresh = false
            }
            e = localizer.step(delta: step, feature: latest, trust: 1, magneticReadingFresh: fresh,
                               walkingDirection: direction)
            if captureSequenceObservationTimes, fresh, let tMs, let sample = lastSequenceSampleMs {
                localizer.stampSequenceObservation(motionMs: tMs, magneticMs: sample)
            }
        }
        estimate = e
        estimateA = a
        if e.converged {
            // Continuous: the estimate moved about as far as was actually walked this step
            let moved = prev.map { e.position.distance(to: $0.position) } ?? 0
            if prev?.converged == true && moved < step.length + 60 { stableCm += step.length } else { stableCm = 0 }
            if let a { rotFit.add(ar: a, map: e.position) }
        } else {
            stableCm = 0
            rotFit.reset()
        }
        return e
    }
}

/// Magnetic positioning accuracy statistics: compares the reference track (ARKit + aisle snapping during collection) with magnetic positions.
public final class LocalizationEvaluator {
    public private(set) var errors: [Double] = []
    /// One to one with `errors`: reported 1σ uncertainty (cm, `MagneticEstimate.uncertaintyCm`; −1 = not reported when not a finite positive number).
    /// Measures how honest the uncertainty is (median of error / uncertainty, share within 1σ / 2σ)
    public private(set) var uncertainties: [Double] = []
    public private(set) var firstFixPathCm: Double?
    public private(set) var jumps = 0
    public private(set) var pathCm = 0.0
    /// Jumps / jitter: between consecutive confident scoring points, path walked by the estimate (Σ|Δestimate|) and by the reference (Σ|Δreference|);
    /// their ratio = how many times longer the reported track is than the true one (1 = no jitter)
    public private(set) var estPathCm = 0.0
    public private(set) var refPathFixCm = 0.0
    /// Number of times the estimate moved more than `bigJumpCm` between consecutive confident scoring points (each scoring step is only about 20 cm, so that far is a jump)
    public private(set) var bigJumps = 0
    public static let bigJumpCm = 300.0
    private var lastRef: Point2?
    private var lastEst: Point2?
    private var lastFixRef: Point2?

    public init() {}

    /// Call whenever magnetic positioning produces a result. Unconverged results do not count as errors (the live page does not show them either).
    public func add(estimate e: MagneticEstimate, reference r: Point2) {
        if let l = lastRef { pathCm += r.distance(to: l) }
        lastRef = r
        guard e.converged else { lastEst = nil; lastFixRef = nil; return }
        if firstFixPathCm == nil { firstFixPathCm = pathCm }
        if let le = lastEst {
            let d = e.position.distance(to: le)
            if d > 200 { jumps += 1 }
            if d > Self.bigJumpCm { bigJumps += 1 }
            estPathCm += d
            if let lr = lastFixRef { refPathFixCm += r.distance(to: lr) }
        }
        lastEst = e.position
        lastFixRef = r
        errors.append(e.position.distance(to: r))
        uncertainties.append(e.uncertaintyCm.isFinite && e.uncertaintyCm > 0 ? e.uncertaintyCm : -1)
    }

    public func percentile(_ q: Double) -> Double? {
        guard !errors.isEmpty else { return nil }
        let s = errors.sorted()
        return s[min(Int(Double(s.count - 1) * q + 0.5), s.count - 1)]
    }

    /// Share of errors ≤ 1 m
    public var within1m: Double? { errors.isEmpty ? nil : Double(errors.filter { $0 <= 100 }.count) / Double(errors.count) }

    public var summary: String {
        guard let m = percentile(0.5), let p = percentile(0.9) else {
            return pathCm > 0 ? L("accuracy.notFixedYet", "Walked {0} m, not located yet", Int(pathCm / 100)) : L("accuracy.noData", "No data yet")
        }
        return L("accuracy.summary", "Median {0} cm · P90 {1} cm · ≤1 m {2}% · {3} jumps · first fix after {4} m", Int(m), Int(p), Int((within1m ?? 0) * 100), jumps, Int((firstFixPathCm ?? 0) / 100))
    }
}
