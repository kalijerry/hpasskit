import XCTest
@testable import HPASSKit

/// Map calibration of the tracking likelihood (TrackingCalibration) and the "each particle estimates its own offset" likelihood (MagneticConfig.particleOffsetFilter / particleOffsetFromMap).
final class TrackingCalibrationTests: XCTestCase {

    /// A field with metre-scale undulation in both directions (units m), 30 m square
    private func g(_ p: Point2) -> MagneticFeature {
        let x = p.x / 100, y = p.y / 100
        let bz = -42 + 6 * sin(0.9 * x + 0.3 * y) + 4 * sin(0.37 * x + 1.1 * y + 1) + 2 * sin(1.7 * x - 0.8 * y + 0.5)
        let bh = 24 + 5 * sin(0.6 * x + 0.7 * y + 2) + 3 * sin(1.3 * x - 0.4 * y)
        return MagneticFeature(total: (bz * bz + bh * bh).squareRoot(), vertical: bz, horizontal: bh)
    }

    private func field(_ f: (Point2) -> MagneticFeature, w: Double = 3000, h: Double = 3000) -> MagneticFieldMap {
        let cell = 50.0
        let cols = Int(w / cell), rows = Int(h / cell)
        var cells = [MagneticFeature?](), sig = [MagneticFeature?]()
        for j in 0..<rows {
            for i in 0..<cols {
                cells.append(f(Point2((Double(i) + 0.5) * cell, (Double(j) + 0.5) * cell)))
                sig.append(MagneticFeature(total: 0.5, vertical: 0.5, horizontal: 0.5))
            }
        }
        return MagneticFieldMap(widthCm: w, heightCm: h, cellCm: cell, cells: cells, sigmas: sig)
    }

    /// Held-out session: several 25 m straight lines each way, one reading per 50 cm = true field + session offset + slow drift (random walk) + white noise
    private func sequences(truth: (Point2) -> MagneticFeature, noiseUT: Double, seed: UInt64) -> [[TrackingCalibration.Sample]] {
        var rng = MagRNG(seed: seed)
        var out: [[TrackingCalibration.Sample]] = []
        for k in 0..<8 {
            let horizontal = k % 2 == 0
            let c = 300 + Double(k / 2) * 700
            var drift = MagneticFeature(total: 6, vertical: -9, horizontal: 4)
            var seq: [TrackingCalibration.Sample] = []
            for s in 0..<50 {
                let a = 250 + Double(s) * 50
                let p = horizontal ? Point2(a, c) : Point2(c, a)
                drift = drift + MagneticFeature(total: rng.normal() * 0.3, vertical: rng.normal() * 0.3, horizontal: rng.normal() * 0.3)
                let n = MagneticFeature(total: rng.normal() * noiseUT, vertical: rng.normal() * noiseUT, horizontal: rng.normal() * noiseUT)
                seq.append(.init(feature: truth(p) + drift + n, reference: p))
            }
            out.append(seq)
        }
        return out
    }

    /// Accurate map, reading noise matching the model: low calibrated temperature (the filter can trust it); reading noise much larger than the model (overconfident model): clearly higher temperature
    func testCalibrationTracksModelMisfit() throws {
        let f = field(g)
        let clean = try XCTUnwrap(TrackingCalibration.calibrate(folds: [.init(field: f, sequences: sequences(truth: g, noiseUT: 1, seed: 3))]))
        XCTAssertEqual(clean.perDistance.map(\.distanceCm), TrackingCalibration.displacementsCm)
        XCTAssertTrue(clean.perDistance.allSatisfy { $0.meanLLRLower > 0 && $0.meanLLRLower < $0.meanLLR && $0.windows >= TrackingCalibration.minWindows })
        XCTAssertLessThanOrEqual(clean.temperature, TrackingCalibration.maxTemperature)
        XCTAssertGreaterThanOrEqual(clean.temperature, 1)
        // The reference track itself is off by 1–2 m, varying slowly along the way (like public-dataset "truth" interpolated from sparse landmarks): the map at the reference positions disagrees with readings,
        // comparisons at shift d are mostly noise, the model is overconfident → much higher temperature (or no calibration at all)
        let shifted = sequences(truth: g, noiseUT: 1, seed: 3).map { seq in
            seq.enumerated().map { k, s in
                TrackingCalibration.Sample(feature: s.feature,
                                           reference: s.reference + Point2(150 * sin(Double(k) / 9), 120 * cos(Double(k) / 7)))
            }
        }
        let noisy = TrackingCalibration.calibrate(folds: [.init(field: f, sequences: shifted)])
        XCTAssertGreaterThan(noisy?.temperature ?? .infinity, clean.temperature * 2, "temperature did not rise with an inaccurate reference")
    }

    /// No metre-scale information on the map (uniform): shifting does not change the likelihood, no calibration; too short a sequence (not enough windows) also gives none
    func testUninformativeOrTooShortGivesNoCalibration() {
        let flat = field { _ in MagneticFeature(total: 48, vertical: -40, horizontal: 26) }
        XCTAssertNil(TrackingCalibration.calibrate(folds: [.init(field: flat, sequences: sequences(truth: g, noiseUT: 1, seed: 5))]))
        let short = sequences(truth: g, noiseUT: 1, seed: 5).map { Array($0.prefix(TrackingCalibration.burnInUpdates + 10)) }
        XCTAssertNil(TrackingCalibration.calibrate(folds: [.init(field: field(g), sequences: short)]))
        XCTAssertNil(TrackingCalibration.calibrate(folds: []))
    }

    /// Map calibration enables the particle offset likelihood only for step tracking, temperature within the cap, and magnetic weight not pinned; the explicit switch ignores the map
    func testParticleOffsetFromMapGating() {
        var f = field(g)
        func temp(_ cfg: MagneticConfig) -> Double? { MagneticLocalizer(field: f, config: cfg, seed: 1).particleOffsetTemperatureInUse }
        let pdr = MagneticConfig.tracking(odometry: .pdr)
        XCTAssertTrue(pdr.particleOffsetFromMap)
        XCTAssertFalse(pdr.particleOffsetFilter)
        XCTAssertNil(temp(pdr), "uncalibrated maps unchanged")
        f.trackingTemperature = 3.5
        XCTAssertEqual(temp(pdr), 3.5)
        XCTAssertNil(temp(.tracking(odometry: .vio)), "visual odometry unchanged")
        XCTAssertNil(temp(MagneticConfig()), "cold-start / default config unchanged")
        var pinned = pdr
        pinned.pinnedConvergedMagWeight = 0
        XCTAssertNil(temp(pinned), "profiles with pinned magnetic weight (Wi-Fi cold start) unchanged")
        f.trackingTemperature = TrackingCalibration.maxTemperature + 1
        XCTAssertNil(temp(pdr), "temperature above the cap: too little information on the map, unchanged")
        var explicit = MagneticConfig.tracking(odometry: .vio)
        explicit.particleOffsetFilter = true
        explicit.particleOffsetTemperature = 2
        XCTAssertEqual(temp(explicit), 2)
        // Switching the motion source to steps turns it on, back to visual odometry turns it off
        f.trackingTemperature = 3.5
        let loc = MagneticLocalizer(field: f, config: .tracking(odometry: .vio), seed: 1)
        XCTAssertNil(loc.particleOffsetTemperatureInUse)
        loc.setOdometry(.pdr)
        XCTAssertEqual(loc.particleOffsetTemperatureInUse, 3.5)
        loc.setOdometry(.vio)
        XCTAssertNil(loc.particleOffsetTemperatureInUse)
    }

    /// Step length 10% long (2.5 m off after 25 m of pure dead reckoning): with a calibrated map the particle offset likelihood pulls the position back; the same map without calibration (original likelihood) corrects much more slowly.
    /// The offset estimate (weighted mean of particle offsets) random-walks along the path (variance 16 µT² per 50 cm) and absorbs a few µT of local map error; only roughly right is required.
    private func trackError(calibrated: Bool, switchOdometry: Bool = false) -> (errorCm: Double, offset: MagneticFeature?) {
        var f = field(g)
        if calibrated { f.trackingTemperature = 2.5 }
        let loc = MagneticLocalizer(field: f, config: .tracking(odometry: switchOdometry ? .vio : .pdr), seed: 11)
        var truth = Point2(200, 1500)
        loc.reset(start: truth, spreadCm: TrackingProfile.startSpreadCm)
        if switchOdometry { loc.setOdometry(.pdr) }
        var rng = MagRNG(seed: 7)
        let off = MagneticFeature(total: 5, vertical: -8, horizontal: 3)
        let step = Point2(25, 0)
        while truth.x < 2700 {
            truth = truth + step
            let n = MagneticFeature(total: rng.normal(), vertical: rng.normal(), horizontal: rng.normal())
            _ = loc.step(delta: step * 1.1, feature: g(truth) + off + n)
        }
        return (loc.estimate().position.distance(to: truth), loc.currentOffset)
    }

    func testCalibratedMapCorrectsScaleError() throws {
        let rb = trackError(calibrated: true)
        let old = trackError(calibrated: false)
        XCTAssertLessThan(rb.errorCm, 120, "calibrated map did not correct the step error: \(rb.errorCm) cm")
        XCTAssertLessThan(rb.errorCm, old.errorCm * 0.6, "particle offset likelihood no better than the original: \(rb.errorCm) vs \(old.errorCm) cm")
        let o = try XCTUnwrap(rb.offset)
        XCTAssertEqual(o.vertical, -8, accuracy: 6)
        XCTAssertEqual(o.total, 5, accuracy: 6)
        // Switching from visual odometry to steps midway: the offset is estimated from scratch once on, still corrects
        XCTAssertLessThan(trackError(calibrated: true, switchOdometry: true).errorCm, 150)
    }
}
