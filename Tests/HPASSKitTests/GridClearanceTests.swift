import XCTest
@testable import HPASSKit

/// Grid routes keep clearance from walls / furniture (2026-12-09 field test: routes hugged wall corners and door frames).
final class GridClearanceTests: XCTestCase {
    /// L-shaped corridor (3 m wide): 10 m east, then 8 m south.
    private func lCorridor() -> WalkableMap {
        let floor = [[Point2(0, 0), Point2(1300, 0), Point2(1300, 1100), Point2(1000, 1100), Point2(1000, 300), Point2(0, 300)]]
        return WalkableMap(floor: floor, obstacles: [], widthCm: 1400, heightCm: 1200)
    }

    private func minClearance(_ r: GridRouter, _ pts: [Point2]) -> Double {
        zip(pts, pts.dropFirst()).map { r.minClearance(from: $0, to: $1) }.min() ?? 0
    }

    func testRouteKeepsAwayFromInnerCorner() throws {
        let w = lCorridor()
        var shortest = GridRouter(walkable: w)
        shortest.desiredClearanceCm = 0
        let a = Point2(150, 150), b = Point2(1150, 950)
        let p0 = try XCTUnwrap(shortest.path(from: a, to: b))
        let p1 = try XCTUnwrap(GridRouter(walkable: w).path(from: a, to: b))
        // The pure shortest path grazes the inner corner (1000, 300); the clearance route stays much farther from it
        XCTAssertLessThan(minClearance(shortest, p0), 30)
        XCTAssertGreaterThanOrEqual(minClearance(shortest, p1), 60)
        // It costs a little extra distance but no big detour
        func len(_ p: [Point2]) -> Double { zip(p, p.dropFirst()).reduce(0) { $0 + $1.0.distance(to: $1.1) } }
        XCTAssertLessThan(len(p1), len(p0) * 1.15)
        XCTAssertLessThanOrEqual(p1.count, 5)
    }

    func testNarrowDoorStillPassable() throws {
        // Two rooms joined only by a 1 m doorway: the clearance requirement must not block the path
        let floor = [[Point2(0, 0), Point2(500, 0), Point2(500, 200), Point2(600, 200), Point2(600, 0), Point2(1100, 0),
                      Point2(1100, 500), Point2(600, 500), Point2(600, 300), Point2(500, 300), Point2(500, 500), Point2(0, 500)]]
        let w = WalkableMap(floor: floor, obstacles: [], widthCm: 1100, heightCm: 500)
        let p = try XCTUnwrap(GridRouter(walkable: w).path(from: Point2(100, 50), to: Point2(1000, 50)))
        XCTAssertGreaterThanOrEqual(p.count, 3)
    }

    func testDistanceFieldBasics() {
        let w = lCorridor()
        let r = GridRouter(walkable: w)
        XCTAssertEqual(r.clearance(at: Point2(-10, -10)), 0)
        // The corridor centre line is about 1.5 m from each side
        XCTAssertEqual(r.clearance(at: Point2(500, 150)), 150, accuracy: 30)
        XCTAssertLessThan(r.clearance(at: Point2(500, 20)), 40)
    }
}
