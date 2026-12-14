import Foundation
import XCTest
@testable import HPASSKit

final class BLEFingerprintTests: XCTestCase {
    /// Walk a 30 m straight line with a tag every 2 m on both sides and signal falling with distance:
    /// learned tag positions end up near the route, and positions estimated from signals heard somewhere are within a few metres.
    func testTagPositionsAndEstimate() {
        var tags: [(String, Point2)] = []
        for k in 0..<15 { tags.append(("T\(k)", Point2(100 + Double(k) * 200, 400 + (k % 2 == 0 ? 150 : -150)))) }
        func rssi(_ p: Point2, _ t: Point2) -> Double { -55 - 20 * log10(max(p.distance(to: t), 50) / 100) }
        var track: [(tMs: Int64, p: Point2)] = []
        var samples: [BLESample] = []
        for i in 0...300 {
            let t = Int64(i * 100)
            let p = Point2(100 + Double(i) * 10, 400)
            track.append((t, p))
            for (id, tp) in tags where rssi(p, tp) > -90 && i % 3 == 0 { samples.append(BLESample(tMs: t, id: id, rssi: rssi(p, tp))) }
        }
        let b = BLEFingerprintBuilder(widthCm: 3500, heightCm: 1000)
        b.maxSpreadCm = .infinity    // this decay model is very flat (still loud 30 m away); the "moving device" filter is not tested here (see Phase2Tests)
        XCTAssertGreaterThan(b.add(samples: samples, track: track), 100)
        let m = b.build()
        XCTAssertEqual(m.tags.count, 15)
        // Tag positions are pulled onto the walked route (y = 400), x roughly right
        XCTAssertEqual(m.tags["T7"]!.x, 1500, accuracy: 150)
        let here = Point2(1600, 400)
        var obs: [String: Double] = [:]
        for (id, tp) in tags { let r = rssi(here, tp); if r > -90 { obs[id] = r } }
        let e = m.estimateByTags(obs)!
        XCTAssertLessThan(e.position.distance(to: here), 300)
    }

    func testPositionPriorPullsColdStartParticles() {
        let cross = CrossSegment(code: "C", a: Point2(100, 500), b: Point2(5900, 500), lineWidth: 200)
        var cells = [MagneticFeature?](), sig = [MagneticFeature?]()
        for _ in 0..<(120 * 20) { cells.append(MagneticFeature(total: 50, vertical: 40, horizontal: 30)); sig.append(MagneticFeature(total: 1, vertical: 1, horizontal: 1)) }
        let f = MagneticFieldMap(widthCm: 6000, heightCm: 1000, cellCm: 50, cells: cells, sigmas: sig)
        let loc = MagneticLocalizer(field: f, walkable: WalkableMap(crosses: [cross], widthCm: 6000, heightCm: 1000))
        loc.reset(start: nil, headingUnknown: true)
        loc.applyPositionPrior(Point2(4000, 500), sigmaCm: 300, weight: 1, injectFraction: 0.2)
        let e = loc.step(delta: .zero, feature: MagneticFeature(total: 50, vertical: 40, horizontal: 30))
        XCTAssertLessThan(e.position.distance(to: Point2(4000, 500)), 800)
    }

    /// Cold-start convergence gate: off by default; when on, it only acts during cold start before any external position prior is used.
    func testColdStartGateTurnsOffOnceARadioPriorIsApplied() {
        var d = MagneticConfig()
        XCTAssertFalse(d.coldStartGateEnabled)
        d.applyColdStartGate()
        XCTAssertTrue(d.coldStartGateEnabled)
        XCTAssertEqual(d.coldMinStreak, ColdStartGate.minStreak)
        d.clearColdStartGate()
        XCTAssertFalse(d.coldStartGateEnabled)

        let cross = CrossSegment(code: "C", a: Point2(100, 500), b: Point2(5900, 500), lineWidth: 200)
        var cells = [MagneticFeature?](), sig = [MagneticFeature?]()
        for _ in 0..<(120 * 20) { cells.append(MagneticFeature(total: 50, vertical: 40, horizontal: 30)); sig.append(MagneticFeature(total: 1, vertical: 1, horizontal: 1)) }
        let f = MagneticFieldMap(widthCm: 6000, heightCm: 1000, cellCm: 50, cells: cells, sigmas: sig)
        let walk = WalkableMap(crosses: [cross], widthCm: 6000, heightCm: 1000)

        // ShadowLocalizer is off by default (original behaviour; auto start / self-survey unchanged)
        let plain = ShadowLocalizer(field: f, walkable: walk, useRawMag: true)
        XCTAssertFalse(plain.localizer.config.coldStartGateEnabled)
        XCTAssertFalse(plain.localizer.coldStartGateActive)

        let gated = ShadowLocalizer(field: f, walkable: walk, useRawMag: true, coldStartGate: true)
        XCTAssertTrue(gated.localizer.config.coldStartGateEnabled)
        XCTAssertTrue(gated.localizer.config.uniformHeadingForInjection)
        XCTAssertTrue(gated.localizer.coldStartGateActive)
        gated.localizer.applyPositionPrior(Point2(4000, 500), sigmaCm: 300, weight: 1)
        XCTAssertTrue(gated.localizer.externalPriorApplied)
        XCTAssertFalse(gated.localizer.coldStartGateActive)
        // Recomputed after reset
        gated.localizer.reset(start: nil, headingUnknown: true)
        XCTAssertTrue(gated.localizer.coldStartGateActive)
        // A known start never uses it
        gated.localizer.reset(start: Point2(1000, 500), spreadCm: 50)
        XCTAssertFalse(gated.localizer.coldStartGateActive)
    }
}
