import XCTest
@testable import HPASSKit

final class SurveyZonesTests: XCTestCase {
    /// 20 parallel corridors, 40 m long and 2 m wide (three passes each = 120 m), 2.4 km total, split into 400 m zones
    func makeZones() -> (SurveyZones, CoveragePaint, [CrossSegment]) {
        let crosses = (0..<20).map { i in
            CrossSegment(code: "C\(i)", a: Point2(Double(i) * 500 + 300, 200), b: Point2(Double(i) * 500 + 300, 4200), lineWidth: 200)
        }
        let zs = SurveyZones(crosses: crosses, targetLaneCm: 40_000)
        let p = CoveragePaint(crosses: crosses, widthCm: 10_500, heightCm: 4_500)
        return (zs, p, crosses)
    }

    func testPartitionIsCompactAndCoversEverything() {
        let (zs, _, _) = makeZones()
        XCTAssertGreaterThanOrEqual(zs.zones.count, 4)
        XCTAssertEqual(zs.zones.reduce(0) { $0 + $1.laneCm }, zs.planner.lanes.reduce(0) { $0 + $1.length }, accuracy: 1)
        for z in zs.zones { XCTAssertLessThanOrEqual(z.laneCm, 40_000 * 1.3) }
        XCTAssertEqual(zs.zones.map(\.id), Array(1...zs.zones.count))
    }

    func testNextZoneFinishesStartedThenNeighbour() {
        let (zs, p, _) = makeZones()
        // Nothing surveyed: the nearest one
        let near = zs.next(p, from: Point2(300, 200))
        XCTAssertEqual(zs.zone(near)?.corridors.contains("C0"), true)
        // Half of this zone surveyed: continue it
        guard let z = zs.zone(near) else { return XCTFail() }
        let lanes = zs.lanes(z)
        for l in lanes.prefix(lanes.count / 2) {
            p.breakStroke()
            for k in 0...40 { p.paint(at: l.a + (l.b - l.a) * (Double(k) / 40)) }
        }
        XCTAssertEqual(zs.next(p), z.id)
        // Done: the next zone must border the surveyed part and come with an entry point
        for l in lanes { p.breakStroke(); for k in 0...40 { p.paint(at: l.a + (l.b - l.a) * (Double(k) / 40)) } }
        XCTAssertTrue(zs.status(p).first { $0.id == z.id }!.done)
        guard let n = zs.next(p), let nz = zs.zone(n) else { return XCTFail() }
        XCTAssertNotEqual(n, z.id)
        let e = zs.entry(nz, paint: p)
        XCTAssertNotNil(e)
        let gap = nz.pieces.map { SurveyZones.segDist(e!, $0.a, $0.b) }.min()!
        XCTAssertLessThan(gap, 800)      // adjacent: entry point < 8 m from the new zone
    }
}
