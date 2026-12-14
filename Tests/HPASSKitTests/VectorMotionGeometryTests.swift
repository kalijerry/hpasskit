import XCTest
@testable import HPASSKit

final class VectorMotionGeometryTests: XCTestCase {
    private func rectangle(_ x0: Double, _ x1: Double, _ y0: Double, _ y1: Double) -> [Point2] {
        [Point2(x0, y0), Point2(x1, y0), Point2(x1, y1), Point2(x0, y1)]
    }

    private func map(walls: [MapRect] = [], doors: [MapRect] = [], obstacles: [ShelfRect] = [],
                     blocked: [[Point2]] = [], config: RoomGraph.Config = .init()) -> WalkableMap {
        let room = MapUnit(id: "0", polygon: rectangle(0, 300, 0, 250))
        var map = WalkableMap(units: [room], doors: doors, walls: walls, obstacles: obstacles,
                               obstaclePolygons: blocked, widthCm: 300, heightCm: 250, config: config)
        map.vectorMotionGeometry = VectorMotionGeometry(walls: walls, doors: doors, obstacles: obstacles,
                                                        obstaclePolygons: blocked)
        return map
    }

    func testDoorCannotOpenAnObstaclePolygon() {
        let door = MapRect(center: Point2(150, 125), width: 75, thickness: 0, rotationDeg: 90)
        let map = map(doors: [door], blocked: [rectangle(135, 165, 100, 150)])
        let a = Point2(112.5, 125), b = Point2(187.5, 125)
        XCTAssertTrue(map.wallMotionIsClear(from: a, to: b))
        XCTAssertFalse(map.vectorMotionIsClear(from: a, to: b))
        XCTAssertFalse(map.vectorMotionIsClear(from: b, to: a))
        let interior = Point2(150, 125)
        XCTAssertFalse(map.vectorMotionIsClear(from: interior, to: interior))
    }

    func testNarrowDoorUsesItsOriginalWidth() {
        let wall = MapRect(center: Point2(150, 125), width: 200, thickness: 0, rotationDeg: 90)
        let door = MapRect(center: Point2(150, 125), width: 10, thickness: 0, rotationDeg: 90)
        let map = map(walls: [wall], doors: [door])
        let jambA = Point2(112.5, 112.5), jambB = Point2(187.5, 112.5)
        XCTAssertTrue(map.wallMotionIsClear(from: jambA, to: jambB))
        XCTAssertFalse(map.vectorMotionIsClear(from: jambA, to: jambB))
        let openA = Point2(112.5, 125), openB = Point2(187.5, 125)
        XCTAssertTrue(map.vectorMotionIsClear(from: openA, to: openB))
        XCTAssertTrue(map.vectorMotionIsClear(from: openB, to: openA))
    }

    func testAdjacentOpeningsCanCoverAnEntireWallCrossing() {
        let wall = MapRect(center: Point2(150, 125), width: 100, thickness: 100, rotationDeg: 90)
        let left = MapRect(center: Point2(110, 125), width: 75, thickness: 0, rotationDeg: 90)
        let right = MapRect(center: Point2(190, 125), width: 75, thickness: 0, rotationDeg: 90)
        let a = Point2(90, 125), b = Point2(210, 125)
        let both = VectorMotionGeometry(walls: [wall], doors: [left, right], obstacles: [], obstaclePolygons: [])
        let partial = VectorMotionGeometry(walls: [wall], doors: [left], obstacles: [], obstaclePolygons: [])
        XCTAssertTrue(both.isClear(from: a, to: b))
        XCTAssertTrue(both.isClear(from: b, to: a))
        XCTAssertFalse(partial.isClear(from: a, to: b))
    }

    func testExactChecksCatchARotatedThinObstacleAndPolygonBoundary() {
        var config = RoomGraph.Config()
        config.furnitureMarginCm = 0
        let obstacle = ShelfRect(code: "", x: 150, y: 125, width: 20, height: 1, rotation: 45)
        let map = map(obstacles: [obstacle], blocked: [rectangle(135, 165, 175, 179)], config: config)
        for y in [125.0, 175.0] {
            let a = Point2(112.5, y), b = Point2(187.5, y)
            XCTAssertTrue(map.wallMotionIsClear(from: a, to: b))
            XCTAssertFalse(map.vectorMotionIsClear(from: a, to: b))
        }
        XCTAssertTrue(map.vectorMotionIsClear(from: Point2(112.5, 200), to: Point2(187.5, 200)))
    }

    func testStationaryPositionOnAnObstacleBoundaryIsBlocked() {
        let map = map(blocked: [rectangle(135, 165, 175, 179)])
        let boundary = Point2(150, 179)
        let nearby = Point2(150, 180)
        XCTAssertTrue(map.wallMotionIsClear(from: boundary, to: boundary))
        XCTAssertFalse(map.vectorMotionIsClear(from: boundary, to: boundary))
        XCTAssertTrue(map.vectorMotionIsClear(from: nearby, to: nearby))
    }
}
