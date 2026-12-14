import XCTest
@testable import HPASSKit

/// Walkable area from floor polygons (each polygon rasterised only within its own bounding box) and wall sliding while tracking. All synthetic data (cm).
final class WalkableFloorTests: XCTestCase {

    /// Bounding-box rasterisation matches testing every polygon / furniture item per cell exactly (several polygons, rotated furniture, polygons beyond the map).
    func testFloorRasterisationMatchesPerCellTest() {
        let w = 2000.0, h = 1200.0, cell = 25.0
        var floor: [[Point2]] = []
        for k in 0..<30 {
            let x = Double(k % 6) * 330 + 10, y = Double(k / 6) * 230 + 5
            floor.append([Point2(x, y), Point2(x + 300, y), Point2(x + 300, y + 210), Point2(x, y + 210)])
        }
        floor.append([Point2(100, 100), Point2(1500, 300), Point2(900, 1100)])           // slanted triangle
        floor.append([Point2(1800, 900), Point2(2600, 900), Point2(2600, 1500), Point2(1800, 1500)])  // sticks out of the map
        let obstacles = [ShelfRect(code: "a", x: 500, y: 400, width: 300, height: 80, rotation: 30),
                         ShelfRect(code: "b", x: 1990, y: 1190, width: 100, height: 100, rotation: 0),
                         ShelfRect(code: "c", x: 1200, y: 600, width: 50, height: 400, rotation: -75)]
        let m = WalkableMap(floor: floor, obstacles: obstacles, widthCm: w, heightCm: h, cellCm: cell, marginCm: 15)
        var n = 0
        for j in 0..<m.rows {
            for i in 0..<m.cols {
                let p = Point2((Double(i) + 0.5) * cell, (Double(j) + 0.5) * cell)
                let expect = floor.contains { pointInPolygon(p, $0) }
                    && !obstacles.contains { pointInRotatedRect(p, center: Point2($0.x, $0.y), width: $0.width, height: $0.height,
                                                                rotationDeg: $0.rotation, margin: 15) }
                XCTAssertEqual(m.isWalkable(index: j * m.cols + i), expect, "cell (\(i), \(j))")
                if expect { n += 1 }
            }
        }
        XCTAssertEqual(m.walkableCellCount, n)
        XCTAssertGreaterThan(n, 1000)
    }

    /// A 2 m wide straight corridor with dead reckoning off by 12° (always pushing into the wall):
    /// without wall sliding, particles stop at the wall and the estimate gets stuck early in the corridor; with sliding it keeps going along the wall.
    func testWallSlideKeepsMovingAlongWall() {
        let w = 4000.0, h = 400.0
        let floor = [[Point2(0, 100), Point2(w, 100), Point2(w, 300), Point2(0, 300)]]
        let walk = WalkableMap(floor: floor, obstacles: [], widthCm: w, heightCm: h)
        let field = MagneticFieldMap(widthCm: w, heightCm: h, cellCm: 50,
                                     cells: [MagneticFeature?](repeating: nil, count: 80 * 8),
                                     sigmas: [MagneticFeature?](repeating: nil, count: 80 * 8))
        func run(slide: Bool) -> Point2 {
            var c = MagneticConfig()
            c.initialHeadingBiasSigmaDeg = 0
            c.headingBiasWalkDegPerM = 0
            c.initialScaleSigma = 0
            c.scaleWalkPerM = 0
            c.wallSlide = slide
            let loc = MagneticLocalizer(field: field, walkable: walk, config: c, seed: 5)
            loc.reset(start: Point2(200, 200), spreadCm: 20)
            let a = 12 * Double.pi / 180
            var est = loc.estimate()
            for _ in 0..<150 { est = loc.step(delta: Point2(20 * cos(a), 20 * sin(a)), feature: nil) }   // 30 m
            return est.position
        }
        XCTAssertFalse(MagneticConfig().wallSlide)                 // default is the original behaviour
        XCTAssertFalse(MagneticConfig.tracking(odometry: .pdr).wallSlide)      // the product tracking profile does not enable it either (only --wall-slide in evaluation)
        let stuck = run(slide: false), slid = run(slide: true)
        XCTAssertLessThan(stuck.x, slid.x - 600, "no slide \(stuck.x), slide \(slid.x)")
        XCTAssertGreaterThan(slid.x, 2600)                          // x component of 30 m × cos 12° ≈ 29 m, start at 2 m
        XCTAssertTrue(walk.isWalkable(slid))
    }
}
