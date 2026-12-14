import XCTest
@testable import HPASSKit

/// Is the reported position stable, is the reported uncertainty honest: the evaluator's calibration / jump statistics (LocalizationEvaluator → EvalReport → tools/lab/lab.py)
final class ReportRobustnessTests: XCTestCase {
    private func est(_ p: Point2, unc: Double, converged: Bool = true) -> MagneticEstimate {
        MagneticEstimate(position: p, uncertaintyCm: unc, confidence: 1, effectiveRatio: 1, updates: 1, converged: converged)
    }

    /// Path walked by estimate / reference between consecutive confident points, jumps > 3 m; non-confident points break continuity (neither jump nor path); uncertainties pair with errors one to one
    func testEvaluatorPathRatioJumpsAndUncertainty() {
        let ev = LocalizationEvaluator()
        ev.add(estimate: est(Point2(0, 0), unc: 100), reference: Point2(0, 0))
        ev.add(estimate: est(Point2(0, 20), unc: 100), reference: Point2(0, 20))       // follows 20 cm
        ev.add(estimate: est(Point2(0, 420), unc: .infinity), reference: Point2(0, 40)) // jumps 4 m, no uncertainty reported
        ev.add(estimate: est(Point2(0, 900), unc: 50, converged: false), reference: Point2(0, 60))   // not confident: breaks
        ev.add(estimate: est(Point2(0, 80), unc: 50), reference: Point2(0, 80))         // restarts, not a jump back from 420
        ev.add(estimate: est(Point2(0, 100), unc: 50), reference: Point2(0, 100))
        XCTAssertEqual(ev.errors.count, 5)
        XCTAssertEqual(ev.uncertainties, [100, 100, -1, 50, 50])
        XCTAssertEqual(ev.bigJumps, 1)
        XCTAssertEqual(ev.estPathCm, 20 + 400 + 20, accuracy: 1e-9)
        XCTAssertEqual(ev.refPathFixCm, 20 + 20 + 20, accuracy: 1e-9)
        XCTAssertEqual(ev.jumps, 1)
    }

    // MARK: - Reported uncertainty (MagneticConfig.honestUncertainty / ReportedUncertainty)

    /// A field varying along x without repeats (same as TrackingProfileTests)
    private func g(_ xCm: Double) -> MagneticFeature {
        let x = xCm / 100
        let bz = -42 + 6 * sin(0.9 * x) + 4 * sin(0.37 * x + 1) + 2 * sin(1.7 * x + 0.5)
        let bh = 24 + 5 * sin(0.6 * x + 2) + 3 * sin(1.3 * x)
        return MagneticFeature(total: (bz * bz + bh * bh).squareRoot(), vertical: bz, horizontal: bh)
    }

    /// A 60 m × 4 m corridor
    private func corridor() -> MagneticFieldMap {
        let w = 6000.0, h = 400.0, cell = 50.0
        var cells = [MagneticFeature?](), sig = [MagneticFeature?]()
        for _ in 0..<Int(h / cell) {
            for i in 0..<Int(w / cell) {
                cells.append(g((Double(i) + 0.5) * cell))
                sig.append(MagneticFeature(total: 0.5, vertical: 0.5, horizontal: 0.5))
            }
        }
        return MagneticFieldMap(widthCm: w, heightCm: h, cellCm: cell, cells: cells, sigmas: sig)
    }

    /// Tracking and live cold-start profiles enable the error model with step spread by motion source; the default (old cold-start / test config) is unchanged
    func testHonestUncertaintyProfiles() {
        XCTAssertFalse(MagneticConfig().honestUncertainty)
        let pdr = MagneticConfig.tracking(odometry: .pdr), vio = MagneticConfig.tracking(odometry: .vio)
        XCTAssertTrue(pdr.honestUncertainty); XCTAssertTrue(vio.honestUncertainty)
        XCTAssertEqual(pdr.reportScaleSigma, ReportedUncertainty.pdrScaleSigma)
        XCTAssertEqual(vio.reportScaleSigma, ReportedUncertainty.vioScaleSigma)
        XCTAssertEqual(MagneticConfig.liveColdStart(visualOdometry: false).reportScaleSigma, ReportedUncertainty.pdrScaleSigma)
        XCTAssertEqual(MagneticConfig.liveColdStart(visualOdometry: true).reportScaleSigma, ReportedUncertainty.vioScaleSigma)
        XCTAssertTrue(MagneticConfig.liveColdStart(visualOdometry: false).honestUncertainty)
        // Motion source changes midway: step spread follows
        let loc = MagneticLocalizer(field: corridor(), config: vio, seed: 3)
        loc.reset(start: Point2(300, 200), spreadCm: TrackingProfile.startSpreadCm)
        loc.setOdometry(.pdr)
        XCTAssertEqual(loc.config.reportScaleSigma, ReportedUncertainty.pdrScaleSigma)
    }

    /// Only the reported number changes: same seed, same path, error model on / off, every step's position, convergence and confidence are identical;
    /// off reports the in-cluster spread; on reports no less than the in-cluster spread and no less than "step spread gap × path walked since the known start"
    func testHonestUncertaintyOnlyChangesReportedNumber() {
        let map = corridor()
        var off = MagneticConfig.tracking(odometry: .pdr)
        off.honestUncertainty = false
        var on = off
        on.honestUncertainty = true
        // Particles carry no step spread: the gap is the whole σ_true
        on.initialScaleSigma = 0; on.scaleWalkPerM = 0
        off.initialScaleSigma = 0; off.scaleWalkPerM = 0
        let a = MagneticLocalizer(field: map, config: off, seed: 7)
        let b = MagneticLocalizer(field: map, config: on, seed: 7)
        var truth = Point2(300, 200)
        a.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        b.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        XCTAssertEqual(b.sinceFixCm, 0)
        let step = Point2(25, 0)
        let lever = (map.widthCm * map.heightCm).squareRoot()
        var walked = 0.0
        for _ in 0..<100 {
            truth = truth + step
            let d = step * 1.08                    // step length 8% long
            walked += d.length
            let ea = a.step(delta: d, feature: g(truth.x))
            let eb = b.step(delta: d, feature: g(truth.x))
            XCTAssertEqual(ea.position.x, eb.position.x, accuracy: 1e-9)
            XCTAssertEqual(ea.position.y, eb.position.y, accuracy: 1e-9)
            XCTAssertEqual(ea.converged, eb.converged)
            XCTAssertEqual(ea.confidence, eb.confidence, accuracy: 1e-12)
            XCTAssertEqual(ea.uncertaintyCm, ea.clusterUncertaintyCm ?? -1, accuracy: 1e-9)
            XCTAssertEqual(eb.clusterUncertaintyCm ?? -1, ea.uncertaintyCm, accuracy: 1e-9)
            XCTAssertGreaterThanOrEqual(eb.uncertaintyCm, ea.uncertaintyCm)
            XCTAssertEqual(b.sinceFixCm, walked, accuracy: 1e-6, "known start: keeps accumulating the dead-reckoned path")
            XCTAssertGreaterThanOrEqual(eb.uncertaintyCm,
                                        ReportedUncertainty.pdrScaleSigma * min(walked, lever) - 1e-6)
        }
        // Cap: after 27 m, the added part is capped at the map bounding-box size (√(60 m × 4 m) ≈ 15.5 m)
        XCTAssertGreaterThan(walked, lever)
        XCTAssertLessThan(b.estimate().uncertaintyCm, ReportedUncertainty.pdrScaleSigma * walked)
        b.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        XCTAssertEqual(b.sinceFixCm, 0, "new start: counts from zero")
    }

    /// When the particles still keep a large enough step spread (≥ σ_true), nothing is added: the report is the spread of all particles around the reported position (no less than the in-cluster spread)
    func testNoModelTermWhileParticlesKeepScaleSpread() {
        let map = corridor()
        var c = MagneticConfig.tracking(odometry: .pdr)
        c.initialScaleSigma = 0.3; c.scaleWalkPerM = 0
        c.reportScaleSigma = 0.10
        var z = c
        z.reportScaleSigma = 0
        let a = MagneticLocalizer(field: map, config: c, seed: 4)
        let b = MagneticLocalizer(field: map, config: z, seed: 4)
        var truth = Point2(300, 200)
        a.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        b.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        let step = Point2(25, 0)
        for _ in 0..<8 {             // just started, not yet tightened by field / walls
            truth = truth + step
            let ea = a.step(delta: step, feature: g(truth.x)), eb = b.step(delta: step, feature: g(truth.x))
            XCTAssertEqual(ea.uncertaintyCm, eb.uncertaintyCm, accuracy: 1e-9)
            XCTAssertGreaterThanOrEqual(eb.uncertaintyCm, eb.clusterUncertaintyCm ?? .infinity)
        }
    }
}
