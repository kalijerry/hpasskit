import XCTest
@testable import HPASSKit

/// Diagnostics for field-map cross-validation (hpass-eval --residuals → tools/bench/map_cv.py):
/// - sessions without truth.csv (self-surveyed build sessions, leave-one-out) use their own alignment as reference when a map is given, like evaluate; without a map, still no residuals;
/// - each residual carries the reference position;
/// - the global default gap-filling radius (hpass-eval --fill-radius) applies only when no radius is given explicitly.
final class FieldResidualTests: XCTestCase {
    func testResidualsForSessionWithoutTruthUseOwnAlignment() throws {
        let map = try SyntheticRoom.map()
        let root = FileManager.default.temporaryDirectory.appendingPathComponent("fieldres_\(UUID().uuidString)")
        defer { try? FileManager.default.removeItem(at: root) }
        let b1 = root.appendingPathComponent("build1"), t1 = root.appendingPathComponent("test1")
        try SyntheticRoom.writeSession(b1, waypoints: SyntheticRoom.buildRoute)
        // Held-out session: first 3 m straight along +y (heading needs ≥ 1.5 m straight), whole field off by a few µT (subtracted per session in residual stats)
        try SyntheticRoom.writeSession(t1, waypoints: [Point2(300, 150), Point2(300, 450), Point2(500, 450), Point2(500, 150)],
                                       magOffset: (3, 2, -2))
        let field = try SessionEvaluator.buildMaps(sessions: [b1], map: map).field

        // Old behaviour: no truth.csv, no map → no reference, no residuals
        XCTAssertTrue(try SessionEvaluator.residualSamples(dir: t1, field: field).isEmpty)

        let rs = try SessionEvaluator.residualSamples(dir: t1, field: field, map: map)
        XCTAssertGreaterThan(rs.count, 10)
        // Reference positions inside the room, one every 50 cm along the path
        for r in rs {
            XCTAssertTrue(r.reference.x >= 0 && r.reference.x <= map.width && r.reference.y >= 0 && r.reference.y <= map.height)
        }
        XCTAssertGreaterThan(rs.last!.pathCm - rs.first!.pathCm, 400)
        // Synthetic field: the map has values where the test route crosses the build route; with correct reference positions measurement and map correlate strongly (three components combined)
        let withMap = rs.filter { $0.mean != nil }
        XCTAssertGreaterThan(withMap.count, rs.count / 3)
        func corr(_ a: [Double], _ b: [Double]) -> Double {
            let ma = a.reduce(0, +) / Double(a.count), mb = b.reduce(0, +) / Double(b.count)
            var sab = 0.0, saa = 0.0, sbb = 0.0
            for i in a.indices { sab += (a[i] - ma) * (b[i] - mb); saa += (a[i] - ma) * (a[i] - ma); sbb += (b[i] - mb) * (b[i] - mb) }
            return sab / (saa * sbb).squareRoot()
        }
        let c = [corr(withMap.map(\.feature.total), withMap.map { $0.mean!.total }),
                 corr(withMap.map(\.feature.vertical), withMap.map { $0.mean!.vertical }),
                 corr(withMap.map(\.feature.horizontal), withMap.map { $0.mean!.horizontal })]
        XCTAssertGreaterThan(c.reduce(0, +) / 3, 0.8)
    }

    func testDefaultFillRadiusOnlyAppliesWhenNotGiven() {
        let b = MagneticFieldBuilder(widthCm: 1000, heightCm: 200, cellCm: 50)
        for x in stride(from: 25.0, through: 475, by: 5) {
            for _ in 0..<2 { _ = b.add(position: Point2(x, 125), feature: MagneticFeature(total: 50 + x / 100, vertical: -40, horizontal: 20)) }
        }
        let saved = MagneticFieldBuilder.defaultFillRadiusCm
        defer { MagneticFieldBuilder.defaultFillRadiusCm = saved }
        let measured = b.build(fillRadiusCm: 0).coveredCells
        let normal = b.build().coveredCells
        XCTAssertGreaterThan(normal, measured)                       // default 150 cm fills
        MagneticFieldBuilder.defaultFillRadiusCm = 0
        XCTAssertEqual(b.build().coveredCells, measured)              // global default set to 0: no fill
        XCTAssertEqual(b.build(fillRadiusCm: 150).coveredCells, normal) // an explicit radius wins
    }
}
