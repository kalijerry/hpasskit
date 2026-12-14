import XCTest
@testable import HPASSKit

// MARK: - Synthetic data tools

/// 50 Hz synthetic IMU generator. Fully deterministic (fixed-seed LCG), independent of real recordings.
private struct FusionSynth {
    static let g = 9.80665
    static let dtMs: Int64 = 20          // 50 Hz
    static let t0: Int64 = 1_700_000_000_000

    var tMs: Int64 = FusionSynth.t0
    private var seed: UInt64 = 0x2545F4914F6CDD1D

    /// Uniform noise in ±amp.
    private mutating func noise(_ amp: Double) -> Double {
        seed = seed &* 6364136223846793005 &+ 1442695040888963407
        let bits = (seed >> 11) & 0x000F_FFFF_FFFF_FFFF      // 52 bit
        let u = Double(bits) / Double(1 << 52)               // [0, 1)
        return (u - 0.5) * 2.0 * amp
    }

    /// Body-frame field (µT) with the phone flat, screen up, body +y pointing at compass bearing psiDeg.
    /// Horizontal component toward magnetic north, vertical component down (northern hemisphere dip about 60°, |m| = 40 µT within the trusted 25–70 range).
    static func magFlat(psiDeg: Double, horizUT: Double = 20.0, downUT: Double = 34.64) -> FusionVec3 {
        let psi = psiDeg * Double.pi / 180.0
        // Magnetic north in the body horizontal plane = +y rotated counter-clockwise by psi about vertical
        return FusionVec3(-horizUT * sin(psi), horizUT * cos(psi), -downUT)
    }

    mutating func sample(ax: Double, ay: Double, az: Double,
                         gx: Double = 0, gy: Double = 0, gz: Double = 0,
                         mag: FusionVec3,
                         accNoise: Double = 0.02) -> IMUSample {
        let s = IMUSample(tMs: tMs,
                          ax: ax + noise(accNoise),
                          ay: ay + noise(accNoise),
                          az: az + noise(accNoise),
                          gx: gx, gy: gy, gz: gz,
                          mx: mag.x, my: mag.y, mz: mag.z)
        tMs += FusionSynth.dtMs
        return s
    }

    /// A flat stationary sample.
    mutating func still(mag: FusionVec3) -> IMUSample {
        sample(ax: 0, ay: 0, az: FusionSynth.g, mag: mag)
    }

    /// Angle difference (degrees), result in (−180, 180].
    static func angleDiffDeg(_ a: Double, _ b: Double) -> Double {
        var d = (a - b).truncatingRemainder(dividingBy: 360.0)
        if d > 180 { d -= 360 }
        if d <= -180 { d += 360 }
        return d
    }
}

// MARK: - Tests

final class FusionTests: XCTestCase {

    // (a) Stationary: heading initialised from the synthetic field + declination, zero steps, position unchanged
    func testStationaryInitializesHeadingAndDoesNotMove() {
        var cfg = FusionConfig()
        cfg.magneticDeclinationDeg = 30.0          // map +y points 30° east of magnetic north
        let engine = FusionEngine(corridors: [], config: cfg)
        let start = Point2(1000, 1000)
        engine.setInitialPosition(start, headingRad: nil)

        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)   // body +y points at magnetic north
        var last: FusionOutput?
        for _ in 0..<150 {                          // 3 s
            if let o = engine.process(synth.still(mag: mag)) { last = o }
        }

        guard let out = last else {
            XCTFail("should be initialised with output after 3 s stationary")
            return
        }
        // +y straight at magnetic north (ψ=0), map heading θ = declination − ψ = 30°
        XCTAssertEqual(FusionSynth.angleDiffDeg(out.headingDeg, 30.0), 0.0, accuracy: 3.0)
        XCTAssertEqual(out.stepCount, 0)
        XCTAssertFalse(out.stepDetected)
        XCTAssertFalse(out.isMoving)
        XCTAssertLessThan(out.position.distance(to: start), 20.0)   // cm
        XCTAssertTrue(engine.isInitialized)
        XCTAssertNotNil(engine.lastOutput)
    }

    /// Heading convention self-check: body +y due east (ψ=90°), declination 0 → map heading = −90° ≡ 270°.
    func testHeadingConventionEastFacing() {
        let engine = FusionEngine(corridors: [])
        engine.setInitialPosition(.zero, headingRad: nil)
        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 90)
        var last: FusionOutput?
        for _ in 0..<120 {
            if let o = engine.process(synth.still(mag: mag)) { last = o }
        }
        guard let out = last else { XCTFail("expected output"); return }
        XCTAssertEqual(FusionSynth.angleDiffDeg(out.headingDeg, 270.0), 0.0, accuracy: 3.0)
    }

    // (b) 1.8 Hz straight for 20 s: step count ±10%, step length 0.4–0.9 m, position advances along the heading
    func testWalkingStraightCountsStepsAndAdvances() {
        var cfg = FusionConfig()
        cfg.magneticDeclinationDeg = 0
        let engine = FusionEngine(corridors: [], config: cfg)
        engine.setInitialPosition(.zero, headingRad: nil)

        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)    // heading 0 → toward map +y
        let freq = 1.8
        let amp = 2.0
        let n = 1000                                 // 20 s @ 50 Hz
        var last: FusionOutput?
        var sawStep = false
        for i in 0..<n {
            let t = Double(i) * 0.02
            let az = FusionSynth.g + amp * sin(2.0 * Double.pi * freq * t)
            let s = synth.sample(ax: 0, ay: 0, az: az, mag: mag)
            if let o = engine.process(s) {
                last = o
                if o.stepDetected { sawStep = true }
            }
        }

        guard let out = last else { XCTFail("expected output"); return }
        XCTAssertTrue(sawStep)
        // Truth 1.8 Hz × 20 s = 36 steps; the first cycle has no preceding valley and is not counted, so about 35 expected
        XCTAssertGreaterThanOrEqual(out.stepCount, 32)
        XCTAssertLessThanOrEqual(out.stepCount, 40)
        // Weinberg: peak-to-peak about 3.7 m/s² → 0.45 · 3.7^0.25 ≈ 0.62 m
        XCTAssertGreaterThan(out.stepLengthM, 0.4)
        XCTAssertLessThan(out.stepLengthM, 0.9)
        XCTAssertTrue(out.isMoving)
        // Heading 0 → displacement almost entirely along +y (about 35 × 0.62 = 21.7 m = 2170 cm)
        XCTAssertGreaterThan(out.position.y, 1500.0)
        XCTAssertLessThan(out.position.y, 2900.0)
        XCTAssertLessThan(abs(out.position.x), 300.0)
        XCTAssertEqual(FusionSynth.angleDiffDeg(out.headingDeg, 0.0), 0.0, accuracy: 15.0)
    }

    // (c) A 90° turn integrated from gyro z
    func testGyroTurnChangesHeadingBy90Degrees() {
        let engine = FusionEngine(corridors: [])
        engine.setInitialPosition(.zero, headingRad: nil)

        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)

        // Stationary for 1 s first so the heading initialises
        var before: FusionOutput?
        for _ in 0..<50 {
            if let o = engine.process(synth.still(mag: mag)) { before = o }
        }
        guard let pre = before else { XCTFail("expected output before the turn"); return }

        // Turn 90° about vertical within 3 s (θ positive counter-clockwise, ω_up = +π/6 rad/s)
        let rate = (Double.pi / 2.0) / 3.0
        var after: FusionOutput?
        for _ in 0..<150 {
            let s = synth.sample(ax: 0, ay: 0, az: FusionSynth.g, gz: rate, mag: mag)
            if let o = engine.process(s) { after = o }
        }
        // Another 0.4 s stationary so the final heading lands on an output tick
        for _ in 0..<20 {
            if let o = engine.process(synth.still(mag: mag)) { after = o }
        }
        guard let post = after else { XCTFail("expected output after the turn"); return }

        let delta = FusionSynth.angleDiffDeg(post.headingDeg, pre.headingDeg)
        XCTAssertEqual(delta, 90.0, accuracy: 10.0)
    }

    // (d) Fixes consistently 2 m off: the track converges within a few seconds
    func testRepeatedFixesPullTrackOver() {
        let engine = FusionEngine(corridors: [])
        engine.setInitialPosition(.zero, headingRad: nil)

        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        var last: FusionOutput?
        for i in 0..<500 {                              // 10 s
            let s = synth.still(mag: mag)
            let t = s.tMs
            if let o = engine.process(s) { last = o }
            if i > 0 && i % 50 == 0 {                   // one fix per 1 s
                engine.updateFix(position: Point2(200, 0), confidence: 1.0, tMs: t)
            }
        }
        guard let out = last else { XCTFail("expected output"); return }
        XCTAssertGreaterThan(out.position.x, 150.0)
        XCTAssertLessThan(out.position.x, 230.0)
        XCTAssertLessThan(abs(out.position.y), 60.0)
    }

    // (e) A single 30 m outlier: rejected by the chi-square gate, the track barely moves
    func testOutlierFixIsRejected() {
        let engine = FusionEngine(corridors: [])
        engine.setInitialPosition(.zero, headingRad: nil)

        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        var last: FusionOutput?
        for i in 0..<200 {                               // 4 s
            let s = synth.still(mag: mag)
            let t = s.tMs
            if let o = engine.process(s) { last = o }
            if i == 100 {
                engine.updateFix(position: Point2(3000, 0), confidence: 1.0, tMs: t)
            }
        }
        guard let out = last else { XCTFail("expected output"); return }
        XCTAssertLessThan(out.position.length, 50.0)     // cm
    }

    /// Fallback for consecutive outliers (6 in a row in the same direction): cannot reject forever, must eventually reset to them.
    func testPersistentDisagreementEventuallyResets() {
        let engine = FusionEngine(corridors: [])
        engine.setInitialPosition(.zero, headingRad: nil)

        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        var last: FusionOutput?
        for i in 0..<500 {
            let s = synth.still(mag: mag)
            let t = s.tMs
            if let o = engine.process(s) { last = o }
            if i > 0 && i % 50 == 0 {
                engine.updateFix(position: Point2(3000, 0), confidence: 1.0, tMs: t)
            }
        }
        guard let out = last else { XCTFail("expected output"); return }
        XCTAssertGreaterThan(out.position.x, 2000.0)
    }

    // (f) Points pushed outside the corridor are projected back inside
    func testCorridorConstraintPullsPointInside() {
        var cfg = FusionConfig()
        cfg.corridorMarginCm = 30
        // Corridor along +y, 200 cm wide → effective half-width = 100 − 30 = 70 cm
        let corridor = CrossSegment(code: "C1", a: Point2(0, 0), b: Point2(0, 1000), lineWidth: 200)
        let engine = FusionEngine(corridors: [corridor], config: cfg)
        engine.setInitialPosition(Point2(0, 500), headingRad: nil)

        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        var last: FusionOutput?
        var sawConstrained = false
        for i in 0..<600 {                               // 12 s
            let s = synth.still(mag: mag)
            let t = s.tMs
            if let o = engine.process(s) {
                last = o
                if o.wasConstrained { sawConstrained = true }
            }
            if i > 0 && i % 50 == 0 {
                // Fixes push the point outside the corridor (x = 300 cm)
                engine.updateFix(position: Point2(300, 500), confidence: 1.0, tMs: t)
            }
        }
        guard let out = last else { XCTFail("expected output"); return }
        XCTAssertTrue(sawConstrained, "pushing the point outside the corridor should trigger the constraint")
        XCTAssertLessThanOrEqual(abs(out.position.x), 70.5)   // half-width 70, projection insets to 66.5
        XCTAssertGreaterThan(out.position.x, 30.0)            // did move toward the fixes
        XCTAssertLessThan(abs(out.position.y - 500.0), 80.0)
    }

    // (g) Empty corridor list: no crash, wasConstrained always false
    func testEmptyCorridorListNeverConstrains() {
        let engine = FusionEngine(corridors: [])
        engine.setInitialPosition(Point2(500, 500), headingRad: 0)
        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        var count = 0
        for i in 0..<400 {
            let s = synth.still(mag: mag)
            let t = s.tMs
            if let o = engine.process(s) {
                count += 1
                XCTAssertFalse(o.wasConstrained)
            }
            if i == 100 {
                engine.updateFix(position: Point2(9000, -9000), confidence: 0.2, tMs: t)
            }
        }
        XCTAssertGreaterThan(count, 10)

        // The StoreMap initialiser with empty crosses must not crash either
        let map = StoreMap(width: 5000, height: 5000, shelves: [], crosses: [])
        let engine2 = FusionEngine(map: map)
        engine2.setInitialPosition(Point2(100, 100), headingRad: nil)
        var synth2 = FusionSynth()
        var out2: FusionOutput?
        for _ in 0..<200 {
            if let o = engine2.process(synth2.still(mag: mag)) { out2 = o }
        }
        XCTAssertNotNil(out2)
        XCTAssertFalse(out2?.wasConstrained ?? true)
    }

    // (h) Fix outage: uncertainty grows monotonically
    func testUncertaintyGrowsWhenFixesStop() {
        let engine = FusionEngine(corridors: [])
        engine.setInitialPosition(.zero, headingRad: nil)
        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        var us: [Double] = []
        for _ in 0..<400 {                               // 8 s with no fix
            if let o = engine.process(synth.still(mag: mag)) { us.append(o.uncertaintyCm) }
        }
        XCTAssertGreaterThan(us.count, 10)
        for i in 1..<us.count {
            XCTAssertGreaterThanOrEqual(us[i], us[i - 1] - 1e-9, "uncertainty dropped at frame \(i)")
        }
        guard let first = us.first, let lastU = us.last else { XCTFail("no output"); return }
        XCTAssertGreaterThan(lastU - first, 1.0)         // grows at least 1 cm over 8 s
    }

    // MARK: - Helper behaviour

    /// Output ticks at most once per outputIntervalMs.
    func testOutputRateIsThrottled() {
        var cfg = FusionConfig()
        cfg.outputIntervalMs = 340
        let engine = FusionEngine(corridors: [], config: cfg)
        engine.setInitialPosition(.zero, headingRad: 0)
        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        var ts: [Int64] = []
        for _ in 0..<500 {                               // 10 s
            if let o = engine.process(synth.still(mag: mag)) { ts.append(o.tMs) }
        }
        XCTAssertGreaterThan(ts.count, 20)
        XCTAssertLessThan(ts.count, 40)                  // 10 s / 0.34 s ≈ 29
        for i in 1..<ts.count {
            XCTAssertGreaterThanOrEqual(ts[i] - ts[i - 1], 340)
        }
    }

    /// process returns nil before initialisation.
    func testNoOutputBeforeInitialization() {
        let engine = FusionEngine(corridors: [])
        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        for _ in 0..<100 {
            XCTAssertNil(engine.process(synth.still(mag: mag)))
        }
        XCTAssertFalse(engine.isInitialized)
        XCTAssertNil(engine.lastOutput)
    }

    /// The first updateFix can serve as initialisation.
    func testFirstFixInitializesPosition() {
        let engine = FusionEngine(corridors: [])
        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        engine.updateFix(position: Point2(700, 800), confidence: 1.0, tMs: FusionSynth.t0)
        var last: FusionOutput?
        for _ in 0..<150 {
            if let o = engine.process(synth.still(mag: mag)) { last = o }
        }
        guard let out = last else { XCTFail("expected output"); return }
        XCTAssertLessThan(out.position.distance(to: Point2(700, 800)), 30.0)
    }

    /// Back to uninitialised after reset.
    func testResetClearsState() {
        let engine = FusionEngine(corridors: [])
        engine.setInitialPosition(Point2(100, 100), headingRad: 0)
        var synth = FusionSynth()
        let mag = FusionSynth.magFlat(psiDeg: 0)
        for _ in 0..<150 { _ = engine.process(synth.still(mag: mag)) }
        XCTAssertTrue(engine.isInitialized)
        engine.reset()
        XCTAssertFalse(engine.isInitialized)
        XCTAssertNil(engine.lastOutput)
        XCTAssertNil(engine.process(synth.still(mag: mag)))
    }

    /// Field magnitude untrustworthy (hard-iron interference): magnetic observations rejected, heading only initialised by the fallback.
    func testImplausibleMagnetometerIsRejected() {
        let engine = FusionEngine(corridors: [])
        engine.setInitialPosition(.zero, headingRad: nil)
        var synth = FusionSynth()
        let bad = FusionVec3(300, 300, 300)             // |m| ≈ 520 µT, far above 70
        var last: FusionOutput?
        for _ in 0..<300 {                               // 6 s, beyond the 3 s initialisation timeout
            if let o = engine.process(synth.sample(ax: 0, ay: 0, az: FusionSynth.g, mag: bad)) {
                last = o
            }
        }
        // Timeout fallback: headingRad nil degrades to 0, but the engine must keep producing output instead of hanging
        guard let out = last else { XCTFail("should still output with an untrusted field (fallback heading)"); return }
        XCTAssertEqual(FusionSynth.angleDiffDeg(out.headingDeg, 0.0), 0.0, accuracy: 5.0)
    }

    /// Corridor geometry: capsule containment + rectangle corners.
    func testCorridorGeometry() {
        let seg = CrossSegment(code: "C", a: Point2(0, 0), b: Point2(0, 1000), lineWidth: 200)
        let map = FusionCorridorMap([seg])
        XCTAssertEqual(map.halfWidth(seg, marginCm: 30), 70.0, accuracy: 1e-9)
        XCTAssertTrue(map.contains(Point2(50, 500), marginCm: 30))
        XCTAssertFalse(map.contains(Point2(200, 500), marginCm: 30))
        XCTAssertNil(map.project(Point2(50, 500), marginCm: 30))
        guard let proj = map.project(Point2(200, 500), marginCm: 30) else {
            XCTFail("a point outside the corridor should return a projection")
            return
        }
        XCTAssertEqual(proj.point.x, 66.5, accuracy: 1e-6)
        XCTAssertEqual(proj.point.y, 500.0, accuracy: 1e-6)
        XCTAssertEqual(proj.distanceCm, 133.5, accuracy: 1e-6)
        XCTAssertEqual(map.polygon(at: 0, marginCm: 30).count, 4)
        XCTAssertEqual(map.polygon(at: 5, marginCm: 30).count, 0)
        XCTAssertTrue(FusionCorridorMap([]).isEmpty)
        XCTAssertNil(FusionCorridorMap([]).project(Point2(1, 1), marginCm: 30))
    }
}
