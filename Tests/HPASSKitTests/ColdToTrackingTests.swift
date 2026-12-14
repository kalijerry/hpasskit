import XCTest
@testable import HPASSKit

/// Switch to the tracking profile after a cold-start fix (`MagneticConfig.trackingAfterColdConvergence`).
/// 2026-11-30 office field test: after a cold-start fix the user walked into the unsurveyed kitchen; the cold-start profile zeroed confidence → lost → jumped back 9.9 m to the corridor.
final class ColdToTrackingTests: XCTestCase {

    /// A field varying along x (in m), no repeats.
    private func g(_ xCm: Double) -> MagneticFeature {
        let x = xCm / 100
        let bz = -42 + 6 * sin(0.9 * x) + 4 * sin(0.37 * x + 1) + 2 * sin(1.7 * x + 0.5)
        let bh = 24 + 5 * sin(0.6 * x + 2) + 3 * sin(1.3 * x)
        return MagneticFeature(total: (bz * bz + bh * bh).squareRoot(), vertical: bz, horizontal: bh)
    }

    /// A 60 m × 4 m corridor; the hole stretch of x is unsurveyed (no field data).
    private func world(hole: ClosedRange<Double>? = nil) -> MagneticFieldMap {
        let w = 6000.0, h = 400.0, cell = 50.0
        let cols = Int(w / cell), rows = Int(h / cell)
        var cells = [MagneticFeature?](), sig = [MagneticFeature?]()
        for _ in 0..<rows {
            for i in 0..<cols {
                let x = (Double(i) + 0.5) * cell
                if let hl = hole, hl.contains(x) { cells.append(nil); sig.append(nil); continue }
                cells.append(g(x))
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

    private func office(switching: Bool) -> MagneticConfig {
        var c = MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 240)
        c.coldStartParticleCount = 3000
        c.coldChallengerParticleCount = 3000
        c.trackingAfterColdConvergence = switching
        return c
    }

    func testLiveColdStartSwitchesToTrackingStrategy() {
        XCTAssertTrue(MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 240).trackingAfterColdConvergence)
        XCTAssertTrue(MagneticConfig.liveColdStart(visualOdometry: true, mapAreaM2: 240).trackingAfterColdConvergence)
        XCTAssertFalse(MagneticConfig.liveColdStart(visualOdometry: false, mapAreaM2: 4613).trackingAfterColdConvergence)
        XCTAssertFalse(MagneticConfig.liveColdStart(visualOdometry: true).trackingAfterColdConvergence)
        XCTAssertFalse(MagneticConfig().trackingAfterColdConvergence)
        XCTAssertFalse(MagneticConfig.tracking(odometry: .pdr).trackingAfterColdConvergence)
    }

    /// Tracking policy equals the tracking profile; likelihood calibration, rooms / challenger settings unchanged.
    func testTrackingStrategyMatchesTrackingProfile() {
        let cold = office(switching: true)
        var s = cold
        s.applyTrackingStrategy()
        let t = MagneticConfig.tracking(odometry: .pdr, mapAreaM2: 240)
        XCTAssertTrue(t.compassFreeHeading)
        XCTAssertEqual(s.compassFreeHeading, t.compassFreeHeading)
        XCTAssertEqual(s.zeroConfidenceOffMap, t.zeroConfidenceOffMap)
        XCTAssertEqual(s.localRecovery, t.localRecovery)
        XCTAssertEqual(s.localRecoveryGlobalAfterCm, t.localRecoveryGlobalAfterCm)
        XCTAssertEqual(s.keepClusterRequiresNear, t.keepClusterRequiresNear)
        XCTAssertEqual(s.randomInjectionConverged, t.randomInjectionConverged)
        XCTAssertEqual(s.jumpConfirmUpdates, t.jumpConfirmUpdates)
        XCTAssertEqual(s.lostConfidence, t.lostConfidence)
        XCTAssertEqual(s.lostConfidenceWithExternalPrior, t.lostConfidenceWithExternalPrior)
        // Likelihood and search settings unchanged
        XCTAssertEqual(s.observationSigmaFloorUT, cold.observationSigmaFloorUT)
        XCTAssertEqual(s.convergedMagWeight, cold.convergedMagWeight)
        XCTAssertEqual(s.magneticCorrelationCm, cold.magneticCorrelationCm)
        XCTAssertEqual(s.coverageGatedMagWeight, cold.coverageGatedMagWeight)
        XCTAssertEqual(s.coldChallenger, cold.coldChallenger)
        XCTAssertEqual(s.wallStallRecovery, cold.wallStallRecovery)
    }

    /// After a cold-start fix the tracking policy is on; walking 8 m into an unsurveyed place, confidence is not zeroed, not lost, the estimate does not jump.
    /// When off (original behaviour), confidence is 0 on the same stretch.
    func testColdConvergedWalkThroughUnsurveyedStretch() {
        func run(switching: Bool) -> (switched: Bool, minHoleConf: Double, maxJump: Double, lost: Int, endErr: Double) {
            let loc = MagneticLocalizer(field: world(hole: 3000...3800), config: office(switching: switching), seed: 7)
            loc.reset(start: nil, headingUnknown: true)
            var truth = Point2(300, 200)
            var minHoleConf = Double.infinity, maxJump = 0.0
            var last: Point2?
            var endErr = Double.infinity
            for _ in 0..<200 {
                let step = Point2(25, 0)
                truth = truth + step
                let e = loc.step(delta: pdr(step), feature: loc.field.sample(at: truth) == nil ? nil : g(truth.x))
                guard e.converged else { last = nil; continue }
                if let p = last, truth.x > 2500 { maxJump = max(maxJump, e.position.distance(to: p)) }
                last = e.position
                if truth.x > 3100 && truth.x < 3700 { minHoleConf = min(minHoleConf, e.confidence) }
                endErr = e.position.distance(to: truth)
            }
            return (loc.trackingAfterCold, minHoleConf, maxJump, loc.lostCount, endErr)
        }
        let on = run(switching: true)
        XCTAssertTrue(on.switched, "should switch to the tracking profile after the fix")
        XCTAssertGreaterThan(on.minHoleConf, 0, "confidence should not be zeroed in unsurveyed places")
        XCTAssertEqual(on.lost, 0)
        XCTAssertLessThan(on.maxJump, 300)
        XCTAssertLessThan(on.endErr, 300)

        let off = run(switching: false)
        XCTAssertFalse(off.switched)
        XCTAssertEqual(off.minHoleConf, 0, "original behaviour: the cold-start profile zeroes confidence in unsurveyed places")
    }

    /// A full-map re-search (external verdict of a wrong fix) switches back to the cold-start profile; the background challenger always uses the cold-start profile.
    func testGlobalLossRestoresColdProfile() {
        let loc = MagneticLocalizer(field: world(), config: office(switching: true), seed: 7)
        loc.reset(start: nil, headingUnknown: true)
        var truth = Point2(300, 200)
        for _ in 0..<200 where !loc.trackingAfterCold {
            let step = Point2(25, 0)
            truth = truth + step
            loc.step(delta: pdr(step), feature: g(truth.x))
        }
        XCTAssertTrue(loc.trackingAfterCold)
        XCTAssertFalse(loc.config.zeroConfidenceOffMap)
        XCTAssertTrue(loc.config.compassFreeHeading)
        XCTAssertTrue(loc.challengerActive)
        loc.declareLost()
        XCTAssertFalse(loc.trackingAfterCold)
        XCTAssertTrue(loc.config.zeroConfidenceOffMap)
        XCTAssertFalse(loc.config.localRecovery)
        XCTAssertTrue(loc.config.trackingAfterColdConvergence)
        XCTAssertTrue(loc.config.compassFreeHeading)
    }
}
