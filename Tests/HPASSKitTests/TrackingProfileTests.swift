import XCTest
@testable import HPASSKit

/// Tracking profile (MagneticConfig.tracking): no far jumps from a known start, recovery only nearby when lost.
final class TrackingProfileTests: XCTestCase {

    /// A field varying along x (in m), no repeats within 30 m.
    private func g(_ xCm: Double) -> MagneticFeature {
        let x = xCm / 100
        let bz = -42 + 6 * sin(0.9 * x) + 4 * sin(0.37 * x + 1) + 2 * sin(1.7 * x + 0.5)
        let bh = 24 + 5 * sin(0.6 * x + 2) + 3 * sin(1.3 * x)
        return MagneticFeature(total: (bz * bz + bh * bh).squareRoot(), vertical: bz, horizontal: bh)
    }

    /// A 60 m × 4 m corridor whose field repeats every `period` cm (default 30 m: x and x + 30 m are identical, far places "look alike"; nil = no repeat).
    /// hole: this x range of the first stretch has no field data (unsurveyed).
    private func world(hole: ClosedRange<Double>? = nil, period: Double? = 3000) -> MagneticFieldMap {
        let w = 6000.0, h = 400.0, cell = 50.0
        let cols = Int(w / cell), rows = Int(h / cell)
        var cells = [MagneticFeature?](), sig = [MagneticFeature?]()
        for _ in 0..<rows {
            for i in 0..<cols {
                let x = (Double(i) + 0.5) * cell
                if let hl = hole, hl.contains(x) { cells.append(nil); sig.append(nil); continue }
                cells.append(g(period.map { x.truncatingRemainder(dividingBy: $0) } ?? x))
                sig.append(MagneticFeature(total: 0.5, vertical: 0.5, horizontal: 0.5))
            }
        }
        return MagneticFieldMap(widthCm: w, heightCm: h, cellCm: cell, cells: cells, sigmas: sig)
    }

    /// Steps: 2% long, heading off by 2°
    private func pdr(_ d: Point2) -> Point2 {
        let a = 2.0 * Double.pi / 180
        return Point2((d.x * cos(a) - d.y * sin(a)) * 1.02, (d.x * sin(a) + d.y * cos(a)) * 1.02)
    }

    func testDefaultsKeepOldBehaviour() {
        let c = MagneticConfig()
        XCTAssertEqual(c.convergedMagWeight, 1)
        XCTAssertFalse(c.coverageGatedMagWeight)
        XCTAssertTrue(c.zeroConfidenceOffMap)
        XCTAssertFalse(c.keepClusterRequiresNear)
        XCTAssertFalse(c.localRecovery)
        XCTAssertNil(c.localRecoveryGlobalAfterCm)
        XCTAssertNil(c.trackingOdometry)
        XCTAssertEqual(c.randomInjectionConverged, 0.003)
        // The likelihood calibration switch is off by default: cold-start / private-site behaviour unchanged
        XCTAssertEqual(c.observationSigmaFloorUT, 1.5)
        XCTAssertEqual(c.likelihoodTemperature, 1.5)
        XCTAssertEqual(c.magneticCorrelationCm, 0)
        XCTAssertEqual(c.offsetWarmupUpdates, 0)
        XCTAssertEqual(c.featureWeights.0, 1.0); XCTAssertEqual(c.featureWeights.1, 1.0); XCTAssertEqual(c.featureWeights.2, 0.5)
    }

    /// The visual-odometry tracking profile matches the original values on the live positioning page
    func testVIOProfileMatchesAppValues() {
        let c = MagneticConfig.tracking(odometry: .vio)
        XCTAssertEqual(c.initialHeadingBiasSigmaDeg, 5)
        XCTAssertEqual(c.headingBiasWalkDegPerM, 1)
        XCTAssertEqual(c.positionNoiseFraction, 0.04)
        XCTAssertEqual(c.initialScaleSigma, 0.03)
        XCTAssertEqual(c.scaleWalkPerM, 0.003)
        XCTAssertEqual(c.featureWeights.0, 0.5); XCTAssertEqual(c.featureWeights.1, 1.0); XCTAssertEqual(c.featureWeights.2, 0.25)
        XCTAssertEqual(c.jumpConfirmUpdates, 15)
        XCTAssertEqual(c.convergedPositionNoiseFraction, 0.03)
        XCTAssertTrue(c.hybridOffset)
        XCTAssertEqual(TrackingProfile.startSpreadCm, 50)
        let p = MagneticConfig.tracking(odometry: .pdr)
        XCTAssertEqual(p.initialHeadingBiasSigmaDeg, 10)
        XCTAssertEqual(MagneticConfig.tracking(odometry: .pdr, headingKnown: false).initialHeadingBiasSigmaDeg, 30)
        for x in [c, p] {
            XCTAssertEqual(x.randomInjectionConverged, 0)
            XCTAssertTrue(x.keepClusterRequiresNear)
            XCTAssertFalse(x.zeroConfidenceOffMap)
            XCTAssertTrue(x.localRecovery)
            XCTAssertTrue(x.coverageGatedMagWeight)
            XCTAssertLessThan(x.convergedMagWeight, 1)
            XCTAssertEqual(x.localRecoveryGlobalAfterCm, TrackingProfile.localRecoveryGlobalAfterCm)
            XCTAssertEqual(x.observationSigmaFloorUT, TrackingProfile.observationSigmaFloorUT)
            XCTAssertEqual(x.magneticCorrelationCm, TrackingProfile.magneticCorrelationCm)
            XCTAssertEqual(x.offsetWarmupUpdates, TrackingProfile.offsetWarmupUpdates)
            XCTAssertEqual(x.offsetMedianWindow, TrackingProfile.offsetMedianWindow)
            XCTAssertEqual(x.lostConfidence, TrackingProfile.lostConfidence)
            XCTAssertLessThan(x.lostConfidence, MagneticConfig().lostConfidence)
            XCTAssertEqual(x.likelihoodTemperature, 1.5)
        }
        XCTAssertEqual(c.trackingOdometry, .vio)
        XCTAssertEqual(p.trackingOdometry, .pdr)
    }

    /// Motion source changed (steps push while visual odometry is unaligned / lost): setOdometry switches to the matching parameters; the cold-start config is unaffected
    func testSetOdometrySwitchesProfile() {
        func odoFields(_ c: MagneticConfig) -> [Double] {
            [c.initialHeadingBiasSigmaDeg, c.headingBiasWalkDegPerM, c.positionNoiseFraction,
             c.initialScaleSigma, c.scaleWalkPerM, c.convergedMagWeight]
        }
        let vio = MagneticConfig.tracking(odometry: .vio), pdr = MagneticConfig.tracking(odometry: .pdr)
        XCTAssertNotEqual(odoFields(vio), odoFields(pdr))
        let loc = MagneticLocalizer(field: world(), config: vio, seed: 3)
        loc.reset(start: Point2(300, 200), spreadCm: TrackingProfile.startSpreadCm)
        loc.setOdometry(.pdr)
        XCTAssertEqual(loc.config.trackingOdometry, .pdr)
        XCTAssertEqual(odoFields(loc.config), odoFields(pdr))
        XCTAssertTrue(loc.config.localRecovery)                // tracking policy unchanged
        loc.setOdometry(.vio)
        XCTAssertEqual(odoFields(loc.config), odoFields(vio))
        // Step profile with unknown heading: start heading 1σ is still 30°
        let unk = MagneticLocalizer(field: world(), config: .tracking(odometry: .vio, headingKnown: false), seed: 3)
        unk.setOdometry(.pdr)
        XCTAssertEqual(unk.config.initialHeadingBiasSigmaDeg, 30)
        // Cold-start config (not a tracking profile): nothing changes
        let cold = MagneticLocalizer(field: world(), seed: 3)
        let before = odoFields(cold.config)
        cold.setOdometry(.vio)
        XCTAssertNil(cold.config.trackingOdometry)
        XCTAssertEqual(odoFields(cold.config), before)
    }

    /// Known start, a 15 m stretch on the way has no field survey; 30 m away is an identical place with data.
    /// Tracking profile: that stretch is crossed by dead reckoning and the estimate does not jump to the far look-alike.
    func testNoFarJumpWhenFarLookAlikeExists() {
        let map = world(hole: 1000...2500)
        for odo in OdometrySource.allCases {
            let loc = MagneticLocalizer(field: map, config: .tracking(odometry: odo), seed: 11)
            var truth = Point2(300, 200)
            loc.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
            var maxErr = 0.0
            let step = Point2(25, 0)
            while truth.x < 2800 {
                truth = truth + step
                let e = loc.step(delta: pdr(step), feature: g(truth.x))
                if e.converged { maxErr = max(maxErr, e.position.distance(to: truth)) }
                XCTAssertTrue(e.converged, "\(odo) declared lost at x = \(truth.x)")
            }
            XCTAssertLessThan(maxErr, 300, "\(odo): max error \(Int(maxErr)) cm")
            XCTAssertEqual(loc.lostCount, 0)
        }
    }

    /// Known start, declares itself lost midway (confidence low for a while, here loseTrack is called directly): the recovery centre is the last reliable position shifted by dead reckoning, with a capped radius;
    /// new particles are spawned only inside this circle (it only governs injection, not existing particles); no jump to the look-alike 30 m away, confident again after a while, position still right.
    func testLocalRecoveryAfterOwnLoss() {
        let map = world()
        let loc = MagneticLocalizer(field: map, config: .tracking(odometry: .pdr), seed: 5)
        var truth = Point2(300, 200)
        loc.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        let step = Point2(25, 0)
        for _ in 0..<12 { truth = truth + step; loc.step(delta: pdr(step), feature: g(truth.x)) }
        loc.loseTrack()
        XCTAssertNotNil(loc.localRecoveryCenter)
        var recovered = false
        var maxErr = 0.0
        while truth.x < 2200 {
            truth = truth + step
            let e = loc.step(delta: pdr(step), feature: g(truth.x))
            maxErr = max(maxErr, e.position.distance(to: truth))
            if let c = loc.localRecoveryCenter, let r = loc.localRecoveryRadiusCm {
                XCTAssertLessThan(c.distance(to: truth), 300, "recovery centre too far from the truth")
                XCTAssertLessThanOrEqual(r, MagneticConfig.tracking(odometry: .pdr).localRecoveryMaxCm)
            }
            if e.converged { recovered = true }
        }
        XCTAssertTrue(recovered, "still not confident after 18 m")
        XCTAssertLessThan(maxErr, 1000, "jumped elsewhere during recovery: max error \(Int(maxErr)) cm")
        let e = loc.estimate()
        XCTAssertTrue(e.converged)
        XCTAssertLessThan(e.position.distance(to: truth), 300)
    }

    /// External verdict of a wrong fix (BLE says far away → declareLost): do not search around the rejected position.
    /// Start given 15 m wrong and locked in the wrong place; an external coarse fix (like BLEAssist: weight 1 and 20% injection while unsure, weight 0.3 once confident)
    /// pulls it back to the true position.
    func testExternalLostRecoversFromWrongStart() {
        let map = world(period: nil)
        let loc = MagneticLocalizer(field: map, config: .tracking(odometry: .pdr), seed: 9)
        var truth = Point2(500, 200)
        loc.reset(start: truth + Point2(1500, 0), spreadCm: TrackingProfile.startSpreadCm)
        let step = Point2(25, 0)
        for _ in 0..<20 { truth = truth + step; loc.step(delta: pdr(step), feature: g(truth.x)) }
        XCTAssertGreaterThan(loc.estimate().position.distance(to: truth), 1000, "precondition: locked in the wrong place")
        loc.declareLost()
        XCTAssertNil(loc.localRecoveryCenter, "after an external wrong-fix verdict, must not search around the rejected position")
        var e = loc.estimate()
        for k in 0..<120 {
            truth = truth + step
            if k % 4 == 0 {
                let conv = loc.isConverged
                loc.applyPositionPrior(truth + Point2(100, -50), sigmaCm: 400, weight: conv ? 0.3 : 1, injectFraction: conv ? 0 : 0.2)
            }
            e = loc.step(delta: pdr(step), feature: g(truth.x))
            if !loc.isConverged { XCTAssertNil(loc.localRecoveryCenter) }
        }
        XCTAssertTrue(e.converged, "still not confident after 30 m")
        XCTAssertLessThan(e.position.distance(to: truth), 300, "not recovered: error \(Int(e.position.distance(to: truth))) cm")
    }

    /// After declaring itself lost it never recovers nearby (here convergenceBlocked prevents reconverging):
    /// after localRecoveryGlobalAfterCm it reverts to a whole-map search instead of circling a possibly wrong position forever.
    func testLocalRecoveryFallsBackToGlobal() {
        let loc = MagneticLocalizer(field: world(period: nil), config: .tracking(odometry: .pdr), seed: 4)
        var truth = Point2(500, 200)
        loc.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        var step = Point2(25, 0)
        for _ in 0..<8 { truth = truth + step; loc.step(delta: pdr(step), feature: g(truth.x)) }
        loc.loseTrack()
        loc.convergenceBlocked = true
        XCTAssertNotNil(loc.localRecoveryCenter)
        var walked = 0.0
        var fallbackAt: Double?
        for _ in 0..<400 {
            if truth.x > 5000 { step = Point2(-25, 0) } else if truth.x < 400 { step = Point2(25, 0) }
            truth = truth + step
            let d = pdr(step)
            walked += d.length
            loc.step(delta: d, feature: g(truth.x))
            if fallbackAt == nil && loc.localRecoveryCenter == nil { fallbackAt = walked }
        }
        let lim = TrackingProfile.localRecoveryGlobalAfterCm
        XCTAssertEqual(loc.globalFallbackCount, 1)
        XCTAssertNotNil(fallbackAt)
        XCTAssertGreaterThanOrEqual(fallbackAt ?? 0, lim - 1)
        XCTAssertLessThan(fallbackAt ?? .infinity, lim + 100)
        XCTAssertNil(loc.localRecoveryCenter)
    }

    /// After a fix, a heavier cluster suddenly appears far away (30 m, identical field; here 95% of particles are moved there directly):
    /// a far jump needs jumpConfirmUpdates consecutive confirmations; meanwhile the original cluster is not declared lost even if light, and the estimate does not jump early.
    func testFarClusterNeedsFullConfirmation() {
        let cfg = MagneticConfig.tracking(odometry: .pdr)
        let loc = MagneticLocalizer(field: world(), config: cfg, seed: 7)
        var truth = Point2(300, 200)
        loc.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        let step = Point2(25, 0)
        for _ in 0..<12 { truth = truth + step; loc.step(delta: pdr(step), feature: g(truth.x)) }
        XCTAssertTrue(loc.isConverged)
        loc.moveParticlesForTesting(fraction: 0.95, to: loc.estimate().position + Point2(3000, 0), spreadCm: 30)
        // One observation update every 2 steps: no jump and no lost verdict in the jumpConfirmUpdates − 1 updates before confirmation
        for k in 0..<(2 * (cfg.jumpConfirmUpdates - 1)) {
            truth = truth + step
            let e = loc.step(delta: pdr(step), feature: g(truth.x))
            XCTAssertTrue(e.converged, "declared lost at step \(k) (after lost the estimate takes the far cluster directly, bypassing confirmation)")
            XCTAssertLessThan(e.position.distance(to: truth), 300, "jumped far away early at step \(k)")
        }
        XCTAssertEqual(loc.lostCount, 0)
    }

    /// Robust offset estimate: from a known start, compare undulation first and give an overall offset only after offsetWarmupUpdates updates;
    /// the offset is a median, so occasional outlier readings (+40 µT) do not bias it.
    func testRobustOffsetWaitsForWindowAndIgnoresOutliers() {
        let cfg = MagneticConfig.tracking(odometry: .pdr)
        let loc = MagneticLocalizer(field: world(period: nil), config: cfg, seed: 21)
        var truth = Point2(300, 200)
        loc.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        let off = MagneticFeature(total: 3, vertical: -5, horizontal: 2)
        let step = Point2(25, 0)
        var k = 0
        var firstOffsetAt: Int?
        while truth.x < 4500 {
            truth = truth + step
            k += 1
            var f = g(truth.x) + off
            if k % 14 == 0 { f = f + MagneticFeature(total: 40, vertical: 40, horizontal: 40) }
            let e = loc.step(delta: pdr(step), feature: f)
            if firstOffsetAt == nil, loc.currentOffset != nil { firstOffsetAt = e.updates }
            if firstOffsetAt == nil { XCTAssertLessThan(e.updates, cfg.offsetWarmupUpdates, "offset given before warm-up finished") }
        }
        XCTAssertEqual(firstOffsetAt, cfg.offsetWarmupUpdates)
        let o = loc.currentOffset!
        XCTAssertEqual(o.total, off.total, accuracy: 1.5)
        XCTAssertEqual(o.vertical, off.vertical, accuracy: 1.5)
        XCTAssertEqual(o.horizontal, off.horizontal, accuracy: 1.5)
        XCTAssertLessThan(loc.estimate().position.distance(to: truth), 300)
        // Original behaviour (offsetWarmupUpdates = 0): offset from the first update
        var old = cfg
        old.offsetWarmupUpdates = 0
        let l2 = MagneticLocalizer(field: world(period: nil), config: old, seed: 21)
        l2.reset(start: Point2(300, 200), spreadCm: TrackingProfile.startSpreadCm)
        var t2 = Point2(300, 200)
        for _ in 0..<6 { t2 = t2 + step; l2.step(delta: pdr(step), feature: g(t2.x) + off) }
        XCTAssertNotNil(l2.currentOffset)
        XCTAssertLessThan(l2.estimate().updates, cfg.offsetWarmupUpdates)
    }

    /// Correlation length of magnetic residuals: with the same readings, counting one independent observation per 6 m gives much flatter particle weights after an update (higher effective particle share);
    /// 0 = original behaviour
    func testMagneticCorrelationLengthSoftensUpdate() {
        func ratio(_ corr: Double) -> Double {
            var cfg = MagneticConfig.tracking(odometry: .pdr)
            cfg.magneticCorrelationCm = corr
            cfg.observationSigmaFloorUT = 1.5
            cfg.hybridOffset = false          // compare absolute values: the first update carries information (in undulation mode the first residual is always 0)
            let loc = MagneticLocalizer(field: world(period: nil), config: cfg, seed: 2)
            loc.reset(start: Point2(1000, 200), spreadCm: 300)
            return loc.step(delta: Point2(50, 0), feature: g(1050)).effectiveRatio
        }
        let independent = ratio(0), correlated = ratio(600)
        XCTAssertGreaterThan(correlated, independent + 0.1, "correlation length did not soften the update: \(independent) → \(correlated)")
        XCTAssertEqual(ratio(25), independent, accuracy: 1e-9, "a correlation length shorter than one update distance equals the original behaviour")
    }

    /// --oracle-start (known start) tracking never uses the cold-start convergence gate: turned off even if the command line enables it; other overrides still apply.
    func testOracleTrackingConfigNeverUsesColdStartGate() {
        for odo in [OdometrySource.pdr, .vio] {
            let cfg = SessionEvaluator.oracleTrackingConfig(odometry: odo) { c in
                c.applyColdStartGate()
                c.coldMinPathCm = 9000
                c.jumpConfirmUpdates = 7
            }
            XCTAssertFalse(cfg.coldStartGateEnabled)
            XCTAssertEqual(cfg.coldMinStreak, MagneticConfig().coldMinStreak)
            XCTAssertEqual(cfg.jumpConfirmUpdates, 7)
            XCTAssertEqual(cfg.trackingOdometry, odo)
        }
    }

    /// The tracking profile's "lost" threshold: 0.1 with magnetics only; 0.2 as before once an external position prior (BLE / region observation) is used.
    func testLostConfidenceTightensAfterExternalPrior() {
        let cfg = MagneticConfig.tracking(odometry: .pdr)
        XCTAssertEqual(cfg.lostConfidenceWithExternalPrior, TrackingProfile.lostConfidenceWithExternalPrior)
        XCTAssertGreaterThan(TrackingProfile.lostConfidenceWithExternalPrior, TrackingProfile.lostConfidence)
        XCTAssertNil(MagneticConfig().lostConfidenceWithExternalPrior)
        let loc = MagneticLocalizer(field: world(), config: cfg, seed: 3)
        loc.reset(start: Point2(500, 200), spreadCm: TrackingProfile.startSpreadCm)
        XCTAssertEqual(loc.effectiveLostConfidence, TrackingProfile.lostConfidence)
        loc.applyPositionPrior(Point2(500, 200), sigmaCm: 400, weight: 0.5)
        XCTAssertEqual(loc.effectiveLostConfidence, TrackingProfile.lostConfidenceWithExternalPrior)
        loc.reset(start: Point2(500, 200), spreadCm: TrackingProfile.startSpreadCm)
        XCTAssertEqual(loc.effectiveLostConfidence, TrackingProfile.lostConfidence)
        // Not a tracking profile: no separate threshold, unchanged after a prior
        let d = MagneticLocalizer(field: world(), config: MagneticConfig(), seed: 3)
        d.reset(start: Point2(500, 200))
        d.applyPositionPrior(Point2(500, 200), sigmaCm: 400, weight: 0.5)
        XCTAssertEqual(d.effectiveLostConfidence, MagneticConfig().lostConfidence)
    }

    /// App cold-start profile (MagneticEngine.makeLocalizer, start == nil): no position from magnetics alone;
    /// the evaluation cold start (ShadowLocalizer) uses the visual-odometry set and differs only in "report on magnetics alone" (--no-mag-only-cold-fix switches to the App's).
    func testLiveColdStartProfile() {
        let v = MagneticConfig.liveColdStart(visualOdometry: true)
        let p = MagneticConfig.liveColdStart(visualOdometry: false)
        for c in [v, p] {
            XCTAssertFalse(c.magOnlyColdStartReports)
            XCTAssertFalse(c.compassFreeHeading)
            XCTAssertTrue(c.hybridOffset)
            XCTAssertEqual(c.initialHeadingBiasSigmaDeg, 30)
            XCTAssertNil(c.trackingOdometry)
            XCTAssertFalse(c.coldStartGateEnabled)
        }
        XCTAssertEqual(v.jumpConfirmUpdates, 15)
        XCTAssertEqual(v.convergedPositionNoiseFraction, 0.03)
        XCTAssertEqual(v.featureWeights.0, 0.5)
        XCTAssertEqual(p.jumpConfirmUpdates, MagneticConfig().jumpConfirmUpdates)

        let sh = ShadowLocalizer(field: world(), walkable: nil, useRawMag: false).localizer.config
        XCTAssertTrue(sh.magOnlyColdStartReports)
        XCTAssertEqual(sh.initialHeadingBiasSigmaDeg, v.initialHeadingBiasSigmaDeg)
        XCTAssertEqual(sh.jumpConfirmUpdates, v.jumpConfirmUpdates)
        XCTAssertEqual(sh.convergedPositionNoiseFraction, v.convergedPositionNoiseFraction)
        XCTAssertEqual(sh.hybridOffset, v.hybridOffset)
        XCTAssertEqual([sh.featureWeights.0, sh.featureWeights.1, sh.featureWeights.2],
                       [v.featureWeights.0, v.featureWeights.1, v.featureWeights.2])
        let app = ShadowLocalizer(field: world(), walkable: nil, useRawMag: false,
                                  configure: { $0.magOnlyColdStartReports = false }).localizer
        XCTAssertTrue(app.magOnlyColdStartSuppressed)
    }

    /// Small sites (office / room, no BLE tags) report a position from magnetic-only cold start too; large sites or unknown area still do not.
    func testLiveColdStartSmallVenueReportsMagOnly() {
        let office = MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 231)
        XCTAssertTrue(office.magOnlyColdStartReports)
        XCTAssertTrue(office.compassFreeHeading)
        XCTAssertTrue(MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 1000).magOnlyColdStartReports)
        XCTAssertFalse(MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 4613).magOnlyColdStartReports)
        XCTAssertFalse(MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: nil).magOnlyColdStartReports)
        XCTAssertFalse(MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 0).magOnlyColdStartReports)
        // Other parameters same as for large sites
        let big = MagneticConfig.liveColdStart(visualOdometry: false)
        XCTAssertEqual(office.hybridOffset, big.hybridOffset)
        XCTAssertEqual(office.initialHeadingBiasSigmaDeg, big.initialHeadingBiasSigmaDeg)
        XCTAssertEqual(office.jumpConfirmUpdates, big.jumpConfirmUpdates)

        let l = MagneticLocalizer(field: world(), config: office, seed: 5)
        l.reset(start: nil, headingUnknown: true)
        XCTAssertFalse(l.magOnlyColdStartSuppressed)
    }

    func testCompassFreeHeadingUsesTheSameMapGateInLiveProfilesAndOracleReplay() {
        let cases: [(Double?, Bool)] = [(nil, false), (0, false), (240, true), (1000, true), (1001, false)]
        for (area, enabled) in cases {
            for odometry in [OdometrySource.pdr, .vio] {
                let cold = MagneticConfig.liveColdStart(visualOdometry: odometry == .vio, mapAreaM2: area)
                let tracking = MagneticConfig.tracking(odometry: odometry, mapAreaM2: area)
                XCTAssertEqual(cold.compassFreeHeading, enabled)
                XCTAssertEqual(tracking.compassFreeHeading, enabled)
                XCTAssertEqual(SessionEvaluator.oracleTrackingConfig(odometry: odometry, mapAreaM2: area).compassFreeHeading,
                               tracking.compassFreeHeading)
            }
        }
        let legacy = SessionEvaluator.oracleTrackingConfig(odometry: .pdr, mapAreaM2: 240) { $0.compassFreeHeading = false }
        XCTAssertFalse(legacy.compassFreeHeading)
    }

    func testSmallMapColdStartIgnoresCompassPriorFractionUnlessKilled() {
        var config = MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 240)
        config.coldStartParticleCount = 2000
        func histogram(_ cfg: MagneticConfig, prior: Double) -> [Double] {
            let loc = MagneticLocalizer(field: world(), config: cfg, seed: 13)
            loc.reset(start: nil, headingUnknown: true, priorFraction: prior)
            return loc.headingBiasHistogram()
        }
        let uniform = histogram(config, prior: 0)
        XCTAssertEqual(histogram(config, prior: 0.5), uniform)
        config.compassFreeHeading = false
        let legacy = histogram(config, prior: 0.5)
        XCTAssertGreaterThan(legacy[5] + legacy[6], uniform[5] + uniform[6] + 0.15)
    }

    /// Stronger cold-start search on small sites (SmallMapColdStart): more particles, and a background challenger keeps searching after a fix; large sites / unknown area unchanged.
    /// The evaluation cold start (ShadowLocalizer) uses the same set when given the map area, unchanged without it (shadow positioning while surveying).
    func testLiveColdStartSmallVenueSearch() {
        let office = MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 300)
        XCTAssertEqual(office.coldStartParticleCount, SmallMapColdStart.particleCount)
        XCTAssertTrue(office.coldChallenger)
        XCTAssertTrue(office.corroborateC1Challenger)
        XCTAssertFalse(MagneticConfig.liveColdStart(visualOdometry: true, mapAreaM2: 300).corroborateC1Challenger)
        XCTAssertFalse(MagneticConfig.tracking(odometry: .pdr, mapAreaM2: 300).corroborateC1Challenger)
        XCTAssertTrue(office.sustainedClusterEvidence)
        XCTAssertEqual(office.coldChallengerParticleCount, SmallMapColdStart.challengerParticleCount)
        XCTAssertEqual(SmallMapColdStart.challengerParticleCount, MagneticConfig().coldStartParticleCount)
        XCTAssertEqual(office.particleCount, MagneticConfig().particleCount)
        for big in [MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 4613),
                    MagneticConfig.liveColdStart(visualOdometry: true, mapAreaM2: nil), MagneticConfig()] {
            XCTAssertEqual(big.coldStartParticleCount, MagneticConfig().coldStartParticleCount)
            XCTAssertFalse(big.coldChallenger)
            XCTAssertFalse(big.corroborateC1Challenger)
            XCTAssertFalse(big.sustainedClusterEvidence)
        }
        XCTAssertTrue(ShadowLocalizer(field: world(), walkable: nil, useRawMag: false, mapAreaM2: 240).localizer.config.coldChallenger)
        XCTAssertFalse(ShadowLocalizer(field: world(), walkable: nil, useRawMag: false).localizer.config.coldChallenger)
        XCTAssertFalse(ShadowLocalizer(field: world(), walkable: nil, useRawMag: false, mapAreaM2: 4613).localizer.config.coldChallenger)
    }

    func testChallengerRelocationCannotBeDecidedByItsBestWindow() {
        let threshold = log(100.0)
        var duel = MagneticLocalizer.ChallengerDuel()
        duel.record(gain: -1, comparable: true)
        duel.record(gain: 12, comparable: true)
        duel.record(gain: 0, comparable: true)
        XCTAssertFalse(duel.supportsRelocation(threshold: threshold, corroborate: false)) // a single positive window is not enough
        XCTAssertFalse(duel.supportsRelocation(threshold: threshold, corroborate: true))
        // Switch to a larger best window; earlier positive evidence still counts, and so does negative evidence.
        duel.record(gain: -7, comparable: true)
        duel.record(gain: 15, comparable: true)
        XCTAssertFalse(duel.supportsRelocation(threshold: threshold, corroborate: true)) // 12 - 8 < ln 100
        duel.record(gain: 1, comparable: true)
        XCTAssertFalse(duel.supportsRelocation(threshold: threshold, corroborate: true)) // only two consecutive wins
        XCTAssertEqual(duel.updates, 6)
        duel.record(gain: 4, comparable: true)
        XCTAssertTrue(duel.supportsRelocation(threshold: threshold, corroborate: true))
        // An incomparable window breaks the duel; the lead accumulated last round must not confirm this later strong reading.
        XCTAssertFalse(duel.record(gain: 20, comparable: false))
        XCTAssertEqual(duel.updates, 0)
        duel.record(gain: 12, comparable: true)
        XCTAssertFalse(duel.supportsRelocation(threshold: threshold, corroborate: true))

        // A positive streak must not erase contrary evidence from the C1 duel.
        duel = MagneticLocalizer.ChallengerDuel()
        for gain in [-4.0, 8, 3, 3] { duel.record(gain: gain, comparable: true) }
        XCTAssertTrue(duel.supportsRelocation(threshold: threshold, corroborate: false))
        XCTAssertFalse(duel.supportsRelocation(threshold: threshold, corroborate: true))
    }

    /// Cold-start challenger: after a magnetic-only cold-start fix the whole particle cloud locked onto the wrong place (here particles are moved 20 m away directly);
    /// particle weights are relative, so the main filter still feels "confident"; the background challenger searches from scratch, finds the right place, outweighs the main filter on the same observations,
    /// takes over, and the estimate returns near the truth.
    func testColdChallengerReplacesWrongLock() {
        assertChallengerCorrectsWrongLock(sustainedEvidence: false)
    }

    func testSustainedGateStillAllowsChallengerToCorrectWrongLock() {
        assertChallengerCorrectsWrongLock(sustainedEvidence: true)
    }

    func testChallengerRestartsDuelAfterMissingMagneticWindow() {
        assertChallengerCorrectsWrongLock(sustainedEvidence: true, interruptDuel: true)
    }

    private func assertChallengerCorrectsWrongLock(sustainedEvidence: Bool, interruptDuel: Bool = false) {
        let map = world(period: nil)
        var cfg = MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 240)
        XCTAssertTrue(cfg.inertialCoast, "with coasting on in the product profile, a wrong lock with magnetic evidence should still be corrected")
        cfg.sustainedClusterEvidence = sustainedEvidence
        cfg.coldStartParticleCount = 4000
        cfg.coldChallengerParticleCount = 4000
        let loc = MagneticLocalizer(field: map, config: cfg, seed: 3)
        loc.reset(start: nil, headingUnknown: true)
        var truth = Point2(400, 200)
        var dir = 1.0
        var moved = false, lockedWrong = false
        var reportedRelocation = false
        var previousDuel: Int?
        var interruptedDuel = false
        var lastErr = Double.infinity
        for _ in 0..<1600 {
            if truth.x > 5600 { dir = -1 } else if truth.x < 400 { dir = 1 }
            let step = Point2(25 * dir, 0)
            truth = truth + step
            let e = loc.step(delta: pdr(step), feature: g(truth.x), recordDiagnostics: interruptDuel)
            XCTAssertFalse(e.inertialCoasting, "particles of a fully covered map still have map at the boundary; must not coast because the reported point is out of bounds")
            if e.converged && !moved {
                XCTAssertTrue(loc.challengerActive, "the challenger should search in the background after a magnetic-only cold-start fix")
                // Wrong lock: the whole cloud moved 20 m away (heading bias and step scale unchanged)
                let wrong = Point2(truth.x < 3000 ? truth.x + 2000 : truth.x - 2000, 200)
                if sustainedEvidence {
                    loc.simulateWrongLockForTesting(at: wrong, spreadCm: 40)
                } else {
                    loc.moveParticlesForTesting(fraction: 1, to: wrong, spreadCm: 40)
                }
                moved = true
                continue
            }
            if moved && e.converged && e.position.distance(to: truth) > 1000 { lockedWrong = true }
            if e.positionChange == .challengerRelocation { reportedRelocation = true }
            if e.converged { lastErr = e.position.distance(to: truth) }
            if interruptDuel, !interruptedDuel, e.publicationEvidence?.challengerGate == "evidence" {
                let before = loc.challengerDuels
                if previousDuel == before {
                    // After comparing two windows, walk a full window with only repeated readings. The next new reading must trigger a new duel.
                    let gap = Point2(cfg.updateDistanceCm * dir, 0)
                    let missing = loc.step(delta: pdr(gap), feature: g(truth.x),
                                           magneticReadingFresh: false, recordDiagnostics: true)
                    XCTAssertEqual(missing.publicationEvidence?.challengerGate, "window")
                    truth = truth + gap
                    let resumed = loc.step(delta: .zero, feature: g(truth.x), recordDiagnostics: true)
                    XCTAssertEqual(resumed.publicationEvidence?.challengerGate, "evidence")
                    XCTAssertEqual(loc.challengerDuels, before + 1)
                    XCTAssertEqual(loc.challengerSwaps, 0)
                    interruptedDuel = true
                }
                previousDuel = before
            }
            if loc.challengerSwaps > 0 && lastErr < 200 { break }
        }
        XCTAssertTrue(moved, "cold start should fix")
        XCTAssertTrue(lockedWrong, "after the move the main filter first locks in the wrong place")
        if interruptDuel { XCTAssertTrue(interruptedDuel) }
        XCTAssertGreaterThanOrEqual(loc.challengerDuels, 1)
        XCTAssertGreaterThanOrEqual(loc.challengerSwaps, 1)
        XCTAssertTrue(reportedRelocation)
        XCTAssertLessThan(lastErr, 200, "should return near the truth after switching to the challenger, error \(Int(lastErr)) cm")
    }

    /// The challenger only runs in "magnetic-only cold start": not with a known start, after an external position prior (BLE etc.), or when off.
    func testColdChallengerOnlyForMagOnlyColdStart() {
        let map = world(period: nil)
        var cfg = MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 240)
        cfg.coldStartParticleCount = 3000
        cfg.coldChallengerParticleCount = 3000
        // Walk 50 m (x 400 → 5400 cm), staying inside the 60 m corridor: after walking off the map, convergence depends on floating-point details that differ between macOS / Linux
        func walk(_ l: MagneticLocalizer, prior: Bool = false) {
            var truth = Point2(400, 200)
            for k in 0..<200 {
                truth = truth + Point2(25, 0)
                if prior && k % 4 == 0 { l.applyPositionPrior(truth, sigmaCm: 300, weight: 1) }
                l.step(delta: pdr(Point2(25, 0)), feature: g(truth.x))
            }
        }
        let known = MagneticLocalizer(field: map, config: cfg, seed: 4)
        known.reset(start: Point2(400, 200), spreadCm: 50)
        walk(known)
        XCTAssertFalse(known.challengerActive)
        let ble = MagneticLocalizer(field: map, config: cfg, seed: 4)
        ble.reset(start: nil, headingUnknown: true)
        walk(ble, prior: true)
        XCTAssertTrue(ble.isConverged)
        XCTAssertFalse(ble.challengerActive)
        var off = cfg
        off.coldChallenger = false
        let plain = MagneticLocalizer(field: map, config: off, seed: 4)
        plain.reset(start: nil, headingUnknown: true)
        walk(plain)
        XCTAssertTrue(plain.isConverged)
        XCTAssertFalse(plain.challengerActive)
        XCTAssertEqual(plain.challengerSwaps, 0)
    }

    /// Every external prior that can lift "no report on magnetics alone" at App cold start sets externalPriorApplied:
    /// BLE coarse fix (applyPositionPrior), tag ranges (applyTagRanges), near a tag / shelf sign (applyRegion).
    func testLiveColdStartPriorsLiftSuppression() {
        func fresh() -> MagneticLocalizer {
            let l = MagneticLocalizer(field: world(), config: .liveColdStart(visualOdometry: false), seed: 5)
            l.reset(start: nil, headingUnknown: true)
            XCTAssertTrue(l.magOnlyColdStartSuppressed)
            return l
        }
        let c = Point2(1500, 200)
        let a = fresh()
        a.applyPositionPrior(c, sigmaCm: 400, weight: 1)
        XCTAssertFalse(a.magOnlyColdStartSuppressed)
        let b = fresh()
        b.applyTagRanges([(position: c, rangeCm: 300)])
        XCTAssertFalse(b.magOnlyColdStartSuppressed)
        let r = fresh()
        _ = r.applyRegion(distance: { max(0, $0.distance(to: c) - 250) }, sample: { c })
        XCTAssertFalse(r.magOnlyColdStartSuppressed)
    }
}
