import XCTest
@testable import HPASSKit

/// Tag ranges learned on this site (BLEFingerprintMap.learnedRanges) and BLE as a soft constraint only while tracking (MagneticConfig.bleSoftTracking).
final class BLESoftTrackingTests: XCTestCase {

    /// A 60 m × 4 m corridor with the field varying smoothly along x
    private func field() -> MagneticFieldMap {
        let w = 6000.0, h = 400.0, cell = 50.0
        let cols = Int(w / cell), rows = Int(h / cell)
        var cells = [MagneticFeature?](), sig = [MagneticFeature?]()
        for _ in 0..<rows {
            for i in 0..<cols {
                let x = (Double(i) + 0.5) * cell / 100
                let bz = -42 + 6 * sin(0.9 * x) + 4 * sin(0.37 * x + 1)
                let bh = 24 + 5 * sin(0.6 * x + 2)
                cells.append(MagneticFeature(total: (bz * bz + bh * bh).squareRoot(), vertical: bz, horizontal: bh))
                sig.append(MagneticFeature(total: 0.5, vertical: 0.5, horizontal: 0.5))
            }
        }
        return MagneticFieldMap(widthCm: w, heightCm: h, cellCm: cell, cells: cells, sigmas: sig)
    }

    /// A tag every 5 m in the corridor (x = 250, 750, …), no learned ranges
    private func bleMap(learned: [BLEFingerprintMap.RangeBin]? = nil) -> BLEFingerprintMap {
        var tags: [String: BLEFingerprintMap.Tag] = [:]
        for k in 0..<12 { tags["T\(k)"] = .init(x: 250 + Double(k) * 500, y: 200, maxRssi: -60, samples: 50) }
        var m = BLEFingerprintMap(cellCm: 200, cells: [], tags: tags)
        m.learnedRanges = learned
        return m
    }

    func testLearnRangesBinsQuantileAndMonotone() {
        var obs: [(distanceCm: Double, rssi: Double, n: Int)] = []
        // −62 dBm: 50 each at 0…9 m → P90 = 8 m
        for d in 0..<10 { obs.append((Double(d) * 100, -62, 50)) }
        // −72 dBm: only 20 (not enough for a bin) → merged into the −75 bin
        obs.append((3000, -72, 20))
        // −77 dBm: all at 4 m (closer than the strong signal's 8 m) → cannot be smaller than the previous bin
        obs.append((400, -77, 300))
        let r = BLEFingerprintMap.learnRanges(obs)!
        XCTAssertEqual(r.map(\.minRssi), [-65, -80])
        XCTAssertEqual(r[0].rangeCm, 800)
        XCTAssertEqual(r[0].samples, 500)
        XCTAssertEqual(r[1].samples, 320)
        XCTAssertGreaterThanOrEqual(r[1].rangeCm, r[0].rangeCm)
        // Too few: nothing learned
        XCTAssertNil(BLEFingerprintMap.learnRanges([(100, -70, 10)]))
    }

    func testBuilderLearnsRangesAndTagTableDoesNot() {
        let b = BLEFingerprintBuilder(widthCm: 6000, heightCm: 400)
        // One tag at x = 1000: weaker the farther away
        for k in 0..<3000 {
            let x = Double(k % 300) * 10 + 500       // 5…35 m
            let d = abs(x - 1000)
            b.add(position: Point2(x, 200), id: "A", rssi: max(-60 - d / 50, -99))
        }
        let m = b.build()
        let r = try! XCTUnwrap(m.learnedRanges)
        XCTAssertFalse(r.isEmpty)
        for (a, c) in zip(r, r.dropFirst()) { XCTAssertLessThanOrEqual(a.rangeCm, c.rangeCm) }
        // Base map synthesised from a hand-placed tag table: no learned ranges (fixed table as before)
        let seeded = TagLocations.seededBLEMap([], learned: m)
        XCTAssertNil(seeded.learnedRanges)
        // Old format (without this field) still loads
        let old = try! JSONDecoder().decode(BLEFingerprintMap.self, from: Data(#"{"cellCm":200,"cells":[],"tags":{}}"#.utf8))
        XCTAssertNil(old.learnedRanges)
        let rt = try! JSONDecoder().decode(BLEFingerprintMap.self, from: JSONEncoder().encode(m))
        XCTAssertEqual(rt.learnedRanges, m.learnedRanges)
    }

    func testAssistRangeUsesLearnedButNeverTighterThanFixed() {
        let plain = BLEAssist(map: bleMap())
        XCTAssertEqual(plain.rangeCm(-70, learned: true), BLEAssist.rangeCm(-70))
        XCTAssertFalse(plain.supportsSoftTracking)
        let learned = BLEAssist(map: bleMap(learned: [.init(minRssi: -70, rangeCm: 900, samples: 500),
                                                       .init(minRssi: -90, rangeCm: 200, samples: 500)]))
        XCTAssertTrue(learned.supportsSoftTracking)
        XCTAssertEqual(learned.rangeCm(-65, learned: true), 900)
        XCTAssertEqual(learned.rangeCm(-65, learned: false), BLEAssist.rangeCm(-65))   // hard constraint / cold start: fixed table
        XCTAssertEqual(learned.rangeCm(-88, learned: true), BLEAssist.rangeCm(-88))   // learned smaller than the fixed table: use the fixed table
        XCTAssertEqual(learned.rangeCm(-95, learned: true), BLEAssist.rangeCm(-95))   // weaker than anything learned: fixed table
        learned.useLearnedRanges = false
        XCTAssertEqual(learned.rangeCm(-65, learned: true), BLEAssist.rangeCm(-65))
        XCTAssertFalse(learned.supportsSoftTracking)
    }

    private let learnedBins: [BLEFingerprintMap.RangeBin] = [.init(minRssi: -70, rangeCm: 700, samples: 500),
                                                            .init(minRssi: -90, rangeCm: 1100, samples: 500)]

    /// Hearing a tag 40 m away (completely inconsistent with the magnetic position)
    private let farObs: [String: Double] = ["T9": -62, "T10": -64, "T8": -70]

    func testSoftTrackingNeverBlocksAndOnlyRecoversLocally() {
        let f = field()
        var cfg = MagneticConfig.tracking(odometry: .pdr)
        XCTAssertTrue(cfg.bleSoftTracking)
        XCTAssertTrue(MagneticConfig.tracking(odometry: .vio).bleSoftTracking)
        XCTAssertFalse(MagneticConfig().bleSoftTracking)       // default (cold start / existing callers) unchanged
        cfg.particleCount = 400
        let loc = MagneticLocalizer(field: f, config: cfg, seed: 3)
        let start = Point2(500, 200)
        loc.reset(start: start, spreadCm: TrackingProfile.startSpreadCm)
        let assist = BLEAssist(map: bleMap(learned: learnedBins))
        for _ in 0..<12 {
            assist.tick(obs: farObs, localizer: loc, current: loc.isConverged ? start : nil, candidate: start)
            XCTAssertFalse(loc.convergenceBlocked)
            XCTAssertFalse(assist.outsideField)
        }
        // Mismatch → only local recovery: search around the last reliable position, not the whole map
        XCTAssertGreaterThanOrEqual(assist.resets, 1)
        XCTAssertFalse(loc.isConverged)
        let c = try! XCTUnwrap(loc.localRecoveryCenter)
        XCTAssertLessThan(c.distance(to: start), 300)
        // The soft prior is very wide: the particle mean is barely pulled by BLE 40 m away
        let e = loc.estimate()
        XCTAssertLessThan(e.position.distance(to: start), 300)
    }

    /// With learned ranges: the soft range constraint pulls particles toward heard tags, but each tag is capped, so far tags completely inconsistent with magnetics cannot drag the estimate away
    func testSoftTrackingUsesCappedLearnedRanges() {
        let learned: [BLEFingerprintMap.RangeBin] = [.init(minRssi: -70, rangeCm: 700, samples: 500),
                                                     .init(minRssi: -90, rangeCm: 1100, samples: 500)]
        func run(_ obs: [String: Double], rangeWeight: Double, start: Point2, spread: Double) -> Point2 {
            var cfg = MagneticConfig.tracking(odometry: .pdr)
            cfg.particleCount = 600
            cfg.bleSoftRangeWeight = rangeWeight
            cfg.bleSoftLocalRecovery = false
            let loc = MagneticLocalizer(field: field(), config: cfg, seed: 5)
            loc.reset(start: start, spreadCm: spread)
            let assist = BLEAssist(map: bleMap(learned: learned))
            for _ in 0..<5 {
                assist.tick(obs: obs, localizer: loc, current: start, candidate: start)
                XCTAssertFalse(loc.convergenceBlocked)
            }
            return loc.particleMean
        }
        // Start x = 25 m, widely spread; hearing tags at x = 7.5 m, 12.5 m (learned range 7 m) → pulled toward x ≈ 10 m
        let near: [String: Double] = ["T1": -62, "T2": -64]
        let start = Point2(2500, 200)
        let pulled = run(near, rangeWeight: 1, start: start, spread: 1200)
        let priorOnly = run(near, rangeWeight: 0, start: start, spread: 1200)
        XCTAssertLessThan(pulled.x, start.x - 300)
        XCTAssertLessThan(pulled.x, priorOnly.x)
        // Accurate start but hearing tags 40 m away: each tag's penalty is capped and all particles are equally far → the estimate does not move
        let held = run(farObs, rangeWeight: 1, start: Point2(500, 200), spread: 50)
        XCTAssertLessThan(held.distance(to: Point2(500, 200)), 300)
    }

    func testHardBehaviourWhenSoftTrackingOff() {
        let f = field()
        var cfg = MagneticConfig.tracking(odometry: .pdr)
        cfg.bleSoftTracking = false
        cfg.particleCount = 400
        let loc = MagneticLocalizer(field: f, config: cfg, seed: 3)
        let start = Point2(500, 200)
        loc.reset(start: start, spreadCm: TrackingProfile.startSpreadCm)
        let assist = BLEAssist(map: bleMap())
        for _ in 0..<4 { assist.tick(obs: farObs, localizer: loc, current: loc.isConverged ? start : nil, candidate: start) }
        // Original behaviour: after declaring lost, search the whole map (no local recovery centre) and block convergence
        XCTAssertFalse(loc.isConverged)
        XCTAssertNil(loc.localRecoveryCenter)
        XCTAssertTrue(loc.convergenceBlocked)
    }

    func testColdStartUnaffected() {
        for learned in [nil, learnedBins] {
            var cfg = MagneticConfig.tracking(odometry: .pdr)
            cfg.particleCount = 400
            cfg.coldStartParticleCount = 800
            let loc = MagneticLocalizer(field: field(), config: cfg, seed: 3)
            loc.reset(start: nil)
            XCTAssertFalse(loc.startedFromPrior)
            let assist = BLEAssist(map: bleMap(learned: learned))
            assist.tick(obs: farObs, localizer: loc, current: nil, candidate: Point2(500, 200))
            // Cold start: candidate position mismatches → still blocks convergence
            XCTAssertTrue(loc.convergenceBlocked)
        }
    }

    /// Cold-start hard constraints (corroboration gate, convergence block) use the fixed table, not learned ranges: a candidate 5 m from two −62/−64 dBm tags
    /// mismatches by the fixed table (3.5 m) and is blocked; with the learned 7 m it would match. Cold-start results are the same with or without learned ranges in the base map.
    func testColdStartUsesFixedRangesEvenWithLearnedMap() {
        let obs: [String: Double] = ["T4": -62, "T5": -64, "T6": -66]       // tags at x = 22.5, 27.5, 32.5 m
        let candidate = Point2(2250 - 500, 200)
        for learned in [nil, learnedBins] {
            var cfg = MagneticConfig()
            cfg.particleCount = 200
            cfg.coldStartParticleCount = 400
            let loc = MagneticLocalizer(field: field(), config: cfg, seed: 4)
            loc.reset(start: nil)
            let assist = BLEAssist(map: bleMap(learned: learned))
            assist.tick(obs: obs, localizer: loc, current: nil, candidate: candidate)
            XCTAssertEqual(assist.lastAgreement ?? -1, 0, accuracy: 1e-9)
            XCTAssertTrue(loc.convergenceBlocked)
        }
        let a = BLEAssist(map: bleMap(learned: learnedBins))
        XCTAssertEqual(a.agreement(obs, at: candidate, learned: true) ?? -1, 1.0 / 3, accuracy: 1e-9)
    }

    /// Base map synthesised from a hand-placed tag table (no learned ranges): tracking still uses the hard constraint (declare lost and search the whole map, block convergence)
    func testTrackingWithoutLearnedRangesKeepsHardBehaviour() {
        var cfg = MagneticConfig.tracking(odometry: .pdr)
        XCTAssertTrue(cfg.bleSoftTracking)
        cfg.particleCount = 400
        let loc = MagneticLocalizer(field: field(), config: cfg, seed: 3)
        let start = Point2(500, 200)
        loc.reset(start: start, spreadCm: TrackingProfile.startSpreadCm)
        let assist = BLEAssist(map: bleMap())
        for _ in 0..<4 { assist.tick(obs: farObs, localizer: loc, current: loc.isConverged ? start : nil, candidate: start) }
        XCTAssertFalse(loc.isConverged)
        XCTAssertNil(loc.localRecoveryCenter)
        XCTAssertTrue(loc.convergenceBlocked)
    }

    /// Start 15 m wrong, BLE keeps hearing tags next to the true position: the first mismatch only recovers near the wrong position; if BLE still disagrees after that,
    /// it escalates to a whole-map search (blocking convergence until BLE agrees) and finally tracks the true position again.
    func testWrongStartWithDisagreeingBLEEscalatesAndRecovers() {
        let f = field()
        // A tag every 2.5 m (dense enough that any position has at least 3 tags within 6 m to corroborate)
        var tags: [String: BLEFingerprintMap.Tag] = [:]
        for k in 0..<24 { tags["D\(k)"] = .init(x: 125 + Double(k) * 250, y: 200, maxRssi: -60, samples: 50) }
        var map = BLEFingerprintMap(cellCm: 200, cells: [], tags: tags)
        map.learnedRanges = learnedBins
        // Signals match the fixed table (the true position falls within each tag's fixed range)
        func rssi(_ d: Double) -> Double? { d <= 350 ? -65 : d <= 420 ? -78 : d <= 600 ? -83 : nil }
        func run(escalateAfter: Int) -> (error: Double, escalated: Bool) {
            var cfg = MagneticConfig.tracking(odometry: .pdr)
            cfg.particleCount = 600
            cfg.coldStartParticleCount = 3000
            let loc = MagneticLocalizer(field: f, config: cfg, seed: 7)
            var truth = Point2(1000, 200)
            loc.reset(start: Point2(2500, 200), spreadCm: TrackingProfile.startSpreadCm)
            let assist = BLEAssist(map: map)
            assist.softEscalateAfter = escalateAfter
            var escalated = false
            let step = Point2(50, 0)
            var k = 0
            while truth.x < 4500 {
                truth = truth + step
                k += 1
                loc.step(delta: step, feature: f.sample(at: truth)?.mean)
                if k % 2 == 0 {
                    var obs: [String: Double] = [:]
                    for (id, t) in tags { if let r = rssi(abs(t.x - truth.x)) { obs[id] = r } }
                    let e = loc.estimate()
                    assist.tick(obs: obs, localizer: loc, current: loc.isConverged ? e.position : nil, candidate: e.position)
                    escalated = escalated || assist.softEscalated
                }
            }
            let e = loc.estimate()
            return (loc.isConverged ? e.position.distance(to: truth) : .infinity, escalated)
        }
        let r = run(escalateAfter: 1)
        XCTAssertTrue(r.escalated)
        XCTAssertLessThan(r.error, 300, "start 15 m wrong, BLE keeps disagreeing: should recover the true position")
        // Control: with local recovery only (no escalation) it keeps being pulled back near the wrong place and ends farther off after 35 m
        let localOnly = run(escalateAfter: 1000)
        XCTAssertFalse(localOnly.escalated)
        XCTAssertGreaterThan(localOnly.error, r.error + 100)
    }

    func testDeclareLostLocalFallsBackToGlobalOutsideTracking() {
        var cfg = MagneticConfig()
        cfg.particleCount = 200
        let loc = MagneticLocalizer(field: field(), config: cfg, seed: 1)
        loc.reset(start: Point2(500, 200), spreadCm: 50)
        XCTAssertTrue(loc.isConverged)
        loc.declareLost(local: true)       // localRecovery off: same as declareLost()
        XCTAssertFalse(loc.isConverged)
        XCTAssertNil(loc.localRecoveryCenter)
    }
}
