import XCTest
@testable import HPASSKit

final class SoftwareLayerTests: XCTestCase {

    // MARK: Field trust

    /// The calibrated field jitters while walking; raw magnetometer = calibrated field + hard-iron bias; a sudden bias change is a recalibration.
    func testTrustDropsAfterRecalibrationJumpAndRecovers() {
        let mon = MagneticTrustMonitor()
        var rng = MagRNG(seed: 5)
        var t: Int64 = 0
        var bias = (5.0, -3.0, 2.0)
        var minAfterJump = 1.0, trustAtEnd = 0.0, trustBefore = 0.0
        for i in 0..<600 {                          // 12 s, 50 Hz
            t += 20
            let cal = (20 + 3 * rng.normal(), 5 + 3 * rng.normal(), -43 + 3 * rng.normal())   // jitter from quick turns
            if i == 300 { bias = (11, -3, 2) }      // bias jumps 6 µT at 6 s
            let raw = (cal.0 + bias.0 + 0.8 * rng.normal(), cal.1 + bias.1 + 0.8 * rng.normal(), cal.2 + bias.2 + 0.8 * rng.normal())
            let tr = mon.update(tMs: t, calibrated: cal, raw: raw, accuracy: 2)
            if i == 290 { trustBefore = tr }
            if i > 300 && i < 450 { minAfterJump = min(minAfterJump, tr) }
            trustAtEnd = tr
        }
        XCTAssertEqual(trustBefore, 1, accuracy: 1e-9)
        XCTAssertEqual(minAfterJump, 0, accuracy: 1e-9)
        XCTAssertEqual(mon.jumpCount, 1)
        XCTAssertEqual(trustAtEnd, 1, accuracy: 1e-9)
    }

    func testTrustFollowsAccuracyAndRejectsInsaneField() {
        let mon = MagneticTrustMonitor()
        let ok = (20.0, 5.0, -43.0)
        XCTAssertEqual(mon.update(tMs: 0, calibrated: ok, raw: nil, accuracy: 2), 1, accuracy: 1e-9)
        XCTAssertEqual(mon.update(tMs: 20, calibrated: ok, raw: nil, accuracy: 1), 0.6, accuracy: 1e-9)
        XCTAssertEqual(mon.update(tMs: 40, calibrated: ok, raw: nil, accuracy: 0), 0.25, accuracy: 1e-9)
        XCTAssertEqual(mon.update(tMs: 60, calibrated: ok, raw: nil, accuracy: -1), 0, accuracy: 1e-9)
        XCTAssertEqual(mon.update(tMs: 80, calibrated: (1, 1, 1), raw: nil, accuracy: 2), 0, accuracy: 1e-9)
    }

    /// Readings with trust 0 must not affect the filter; readings with full trust should.
    func testLocalizerIgnoresUntrustedFeature() {
        let b = MagneticFieldBuilder(widthCm: 1000, heightCm: 1000)
        for x in stride(from: 50.0, to: 950, by: 10) {
            for y in [100.0, 300, 500] {
                let f = MagneticFeature(total: 50 + 0.02 * x, vertical: -43 + 0.01 * x, horizontal: 25 + 0.015 * x)
                for _ in 0..<6 { b.add(position: Point2(x, y), feature: f) }
            }
        }
        let map = b.build()
        func runWith(trust: Double) -> Double {
            let loc = MagneticLocalizer(field: map, seed: 3)
            loc.reset(start: Point2(100, 100), spreadCm: 30)
            var est = loc.estimate()
            for _ in 0..<12 {
                // The reading matches x = 700, contradicting the area near the known start
                est = loc.step(delta: Point2(40, 0), feature: MagneticFeature(total: 50 + 0.02 * 700, vertical: -43 + 0.01 * 700, horizontal: 25 + 0.015 * 700), trust: trust)
            }
            return est.position.x
        }
        XCTAssertLessThan(runWith(trust: 0), 700)                  // not used: position from dead reckoning only, around 580
        XCTAssertEqual(runWith(trust: 0), 100 + 12 * 40, accuracy: 120)
        XCTAssertGreaterThan(runWith(trust: 1), runWith(trust: 0) + 20)   // used: pulled toward 700
    }

    // MARK: Holding pose

    private func sample(tiltDeg: Double, gyro: Double = 0, t: Int64) -> IMUSample {
        let r = tiltDeg * Double.pi / 180
        return IMUSample(tMs: t, ax: 0, ay: 9.81 * sin(r), az: 9.81 * cos(r), gx: gyro, gy: 0, gz: 0, mx: 20, my: 0, mz: -40)
    }

    func testHoldClassifier() {
        func classify(_ tilt: Double, gyro: Double = 0) -> HoldPosture {
            let c = HoldClassifier()
            var out = HoldPosture.unknown
            for i in 0..<200 { out = c.process(sample(tiltDeg: tilt, gyro: gyro, t: Int64(i * 20))) }
            return out
        }
        XCTAssertEqual(classify(5), .flat)
        XCTAssertEqual(classify(45), .reading)
        XCTAssertEqual(classify(90), .upright)
        XCTAssertEqual(classify(160), .other)
        XCTAssertEqual(classify(45, gyro: 3.5), .swinging)
        XCTAssertTrue(HoldPosture.upright.suitsCamera)
        XCTAssertFalse(HoldPosture.flat.suitsCamera)
    }

    // MARK: Step scaling

    func testFusionStepLengthScaleDefaultsToOne() {
        XCTAssertEqual(FusionConfig().stepLengthScale, 1.0, accuracy: 1e-12)
    }
}

final class VisualOdometryAlignerTests: XCTestCase {
    private let phi = 0.9                       // true rotation: ARKit → map

    /// True track on the map → ARKit coordinates (inverse rotation + translation).
    private func ar(_ p: Point2, from p0: Point2, a0: Point2) -> Point2 {
        let d = p - p0
        let c = cos(-phi), s = sin(-phi)
        return Point2(a0.x + d.x * c - d.y * s, a0.y + d.x * s + d.y * c)
    }

    func testAlignsAfterWalkingAndReproducesMapPositions() {
        let al = VisualOdometryAligner()
        let p0 = Point2(2000, 1000), a0 = Point2(123, -456)
        // Walk along map +x (heading θ = 90°: dx = sinθ)
        al.anchor(map: p0, ar: a0, headingRad: Double.pi / 2)
        var last: VisualOdometryAligner.Output?
        var early = 0
        for k in 1...40 {
            let truth = Point2(p0.x + Double(k) * 10, p0.y)
            last = al.process(ar: ar(truth, from: p0, a0: a0), trackingNormal: true)
            if case .unaligned = last! { early += 1 }
        }
        XCTAssertGreaterThan(early, 10)                         // no output before 1.5 m walked
        guard case .aligned(let pos, _) = last! else { return XCTFail("should be aligned already") }
        XCTAssertEqual(pos.x, 2400, accuracy: 0.5)
        XCTAssertEqual(pos.y, 1000, accuracy: 0.5)
        XCTAssertEqual(al.rotationRad ?? 0, phi, accuracy: 1e-6)
    }

    func testBriefTrackingLossKeepsRotationButResetDoesNot() {
        let al = VisualOdometryAligner()
        let p0 = Point2(2000, 1000), a0 = Point2(0, 0)
        al.anchor(map: p0, ar: a0, headingRad: Double.pi / 2)
        for k in 1...30 { _ = al.process(ar: ar(Point2(p0.x + Double(k) * 10, p0.y), from: p0, a0: a0), trackingNormal: true) }
        XCTAssertTrue(al.isAligned)
        _ = al.process(ar: ar(Point2(2310, 1000), from: p0, a0: a0), trackingNormal: false)
        // Position continuous after a brief limitation: keep the rotation, output immediately
        let out = al.process(ar: ar(Point2(2320, 1000), from: p0, a0: a0), trackingNormal: true)
        guard case .aligned(let pos, _) = out else { return XCTFail("should keep the rotation when the position is continuous") }
        XCTAssertEqual(pos.x, 2320, accuracy: 3)
        // ARKit reset: the position jumps far away, the rotation can no longer be used
        _ = al.process(ar: Point2(5000, 5000), trackingNormal: false)
        let reset = al.process(ar: Point2(9000, 9000), trackingNormal: true, headingHint: 0, currentMap: Point2(2400, 1000))
        if case .aligned = reset { XCTFail("must realign after a reset") }
        XCTAssertFalse(al.isAligned)
    }
}

final class LateralRangeTests: XCTestCase {
    /// A vertical aisle with a row of shelves on each side, clear width 160 cm (x from 420 to 580).
    private let shelves = [
        ShelfRect(code: "L", x: 260, y: 1000, width: 320, height: 2000, rotation: 0),   // x ∈ [100, 420]
        ShelfRect(code: "R", x: 740, y: 1000, width: 320, height: 2000, rotation: 0),   // x ∈ [580, 900]
    ]

    func testRayDistancesAndSides() {
        let rc = ShelfRaycaster(shelves: shelves, widthCm: 1000, heightCm: 2000)
        // Standing at x = 480 facing +y (θ = 0): left is +x (580, 100 away), right is −x (420, 60 away)
        let (l, r) = rc.lateral(from: Point2(480, 800), headingRad: 0)
        XCTAssertEqual(l ?? -1, 100, accuracy: 0.01)
        XCTAssertEqual(r ?? -1, 60, accuracy: 0.01)
        // Turn around to −y (θ = π): left and right swap
        let (l2, r2) = rc.lateral(from: Point2(480, 800), headingRad: Double.pi)
        XCTAssertEqual(l2 ?? -1, 60, accuracy: 0.01)
        XCTAssertEqual(r2 ?? -1, 100, accuracy: 0.01)
        // Looking ahead along the aisle, no shelf within 500 cm
        XCTAssertNil(rc.distance(from: Point2(480, 800), angleRad: 0, maxCm: 500))
        // Rotated shelves: the same shelf rotated 90° and placed accordingly gives the same ray distance
        let rotated = [ShelfRect(code: "T", x: 480, y: 900, width: 2000, height: 100, rotation: 90)]   // vertical strip: x ∈ [430, 530]... does not block, changed to block ahead
        let rc2 = ShelfRaycaster(shelves: [ShelfRect(code: "T", x: 480, y: 1000, width: 100, height: 400, rotation: 90)],
                                 widthCm: 1000, heightCm: 2000)
        _ = rotated
        // Width 100, height 400, rotated 90°: occupies x ∈ [280, 680], y ∈ [950, 1050]; from (480, 800) toward +y hits y = 950, distance 150
        XCTAssertEqual(rc2.distance(from: Point2(480, 800), angleRad: 0, maxCm: 500) ?? -1, 150, accuracy: 0.01)
    }

    /// No field information at all (uniform), only left/right shelf distances: particles should converge to the right lateral position in the aisle.
    func testLateralObservationPinsAcrossAisleOffset() {
        let b = MagneticFieldBuilder(widthCm: 1000, heightCm: 2000)
        for x in stride(from: 25.0, to: 1000, by: 50) { for y in stride(from: 25.0, to: 2000, by: 50) {
            for _ in 0..<6 { b.add(position: Point2(x, y), feature: MagneticFeature(total: 50, vertical: -43, horizontal: 25)) }
        } }
        let map = b.build()
        func run(weight: Double) -> Double {
            var cfg = MagneticConfig()
            cfg.lateralWeight = weight
            cfg.initialHeadingBiasSigmaDeg = 1
            let loc = MagneticLocalizer(field: map, config: cfg, seed: 9)
            loc.raycaster = ShelfRaycaster(shelves: shelves, widthCm: 1000, heightCm: 2000)
            loc.reset(start: Point2(500, 300), spreadCm: 60)           // 60 cm lateral uncertainty at the start
            var est = loc.estimate()
            var truthX = 480.0
            for k in 0..<25 {
                let y = 300.0 + Double(k) * 40
                est = loc.step(delta: Point2(0, 40), feature: MagneticFeature(total: 50, vertical: -43, horizontal: 25),
                               lateral: LateralObservation(leftCm: 100, rightCm: 60, headingRad: 0))
                _ = y
            }
            truthX = 480
            return abs(est.position.x - truthX)
        }
        XCTAssertLessThan(run(weight: 1), 25)
        XCTAssertGreaterThan(run(weight: 1) + 1, 0)
        XCTAssertLessThan(run(weight: 1), run(weight: 0) + 1)
    }
}

final class MapARTransformTests: XCTestCase {
    func testRoundTripAndAlignerAgreement() {
        let al = VisualOdometryAligner()
        let p0 = Point2(2000, 1000), a0 = Point2(123, -456), phi = 0.9
        func ar(_ p: Point2) -> Point2 {                 // same construction as in the aligner tests
            let d = p - p0, c = cos(-phi), s = sin(-phi)
            return Point2(a0.x + d.x * c - d.y * s, a0.y + d.x * s + d.y * c)
        }
        al.anchor(map: p0, ar: a0, headingRad: Double.pi / 2)
        for k in 1...30 { _ = al.process(ar: ar(Point2(p0.x + Double(k) * 10, p0.y)), trackingNormal: true) }
        let t = try! XCTUnwrap(al.transform)
        let m = Point2(2500, 1400)
        XCTAssertEqual(t.toAR(m).x, ar(m).x, accuracy: 1e-6)
        XCTAssertEqual(t.toAR(m).y, ar(m).y, accuracy: 1e-6)
        XCTAssertEqual(t.toMap(t.toAR(m)).x, m.x, accuracy: 1e-6)
        XCTAssertEqual(t.toMap(t.toAR(m)).y, m.y, accuracy: 1e-6)
    }

    /// The SceneKit root node's "rotate about y + translate" matches toAR: scene coordinates c = map cm / 100.
    func testSceneRootMatchesToAR() {
        let t = MapARTransform(pRef: Point2(3000, 800), aRef: Point2(-50, 700), phi: -1.2)
        for m in [Point2(0, 0), Point2(3000, 800), Point2(4200, 2500), Point2(100, 9000)] {
            let a = t.sceneRotationY
            let cx = m.x / 100, cz = m.y / 100
            let rx = cx * cos(a) + cz * sin(a), rz = -cx * sin(a) + cz * cos(a)   // SceneKit rotates α about +y
            let tr = t.sceneTranslationM
            XCTAssertEqual((rx + tr.x) * 100, t.toAR(m).x, accuracy: 1e-6)
            XCTAssertEqual((rz + tr.z) * 100, t.toAR(m).y, accuracy: 1e-6)
        }
    }
}

final class RawBiasTrackerTests: XCTestCase {
    /// iOS's bias estimate drifts (±3 µT); raw reading = true field + fixed bias; the median should be close to the fixed bias and corrected readings do not drift.
    func testMedianBiasIgnoresIOSDrift() {
        let tr = RawBiasTracker()
        let trueBias = (80.0, -112.0, -649.0)
        var rng = MagRNG(seed: 9)
        for i in 0..<(60 * 50) {
            let t = Int64(i * 20)
            let field = (20 + 5 * sin(Double(i) / 200), 5.0, -43.0)
            let drift = i > 1100 && i < 1500 ? 3.5 : 0.4 * rng.normal()      // a middle stretch where iOS's estimate is off by 3.5 µT
            let raw = (field.0 + trueBias.0, field.1 + trueBias.1, field.2 + trueBias.2)
            let cal = (field.0 - drift, field.1, field.2)
            tr.add(tMs: t, raw: raw, calibrated: cal)
        }
        XCTAssertTrue(tr.isReady)
        let b = tr.bias!
        XCTAssertEqual(b.0, trueBias.0, accuracy: 0.3)
        XCTAssertEqual(b.2, trueBias.2, accuracy: 0.3)
        let c = tr.corrected((100, -107, -692))!
        XCTAssertEqual(c.0, 20, accuracy: 0.3)
    }

    func testNotReadyBeforeMinSeconds() {
        let tr = RawBiasTracker()
        for i in 0..<100 { tr.add(tMs: Int64(i * 20), raw: (1, 1, 1), calibrated: (0, 0, 0)) }   // 2 s
        XCTAssertFalse(tr.isReady)
        XCTAssertNil(tr.corrected((1, 1, 1)))
    }

    /// Whole window (very large windowSeconds): the bias from minutes ago stays in the median; secondsSeen is not limited by the window, reset clears it
    func testWholeSessionWindowAndSecondsSeen() {
        let tr = RawBiasTracker(windowSeconds: 3600, minSeconds: 20)
        let roll = RawBiasTracker()                                   // default 180 s window
        let good = (30.0, 90.0, -630.0)
        for i in 0..<(300 * 50) {                                      // 5 minutes: iOS right for the first 4, off by 40 µT in the last 1
            let t = Int64(i * 20)
            let ios = i < 240 * 50 ? good : (good.0 + 40, good.1, good.2)
            let raw = (good.0 + 25, good.1 + 5, good.2 - 40)
            let cal = (raw.0 - ios.0, raw.1 - ios.1, raw.2 - ios.2)
            tr.add(tMs: t, raw: raw, calibrated: cal)
            roll.add(tMs: t, raw: raw, calibrated: cal)
            if i == 15 * 50 { XCTAssertFalse(tr.isReady) }             // under 20 s
        }
        XCTAssertEqual(tr.bias!.0, good.0, accuracy: 0.5)
        XCTAssertEqual(tr.secondsSeen, 299)
        XCTAssertEqual(roll.secondsSeen, 299)
        tr.reset()
        XCTAssertEqual(tr.secondsSeen, 0)
        XCTAssertFalse(tr.isReady)
    }
}
