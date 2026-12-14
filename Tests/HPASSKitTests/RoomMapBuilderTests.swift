import Foundation
import XCTest
@testable import HPASSKit

final class RoomMapBuilderTests: XCTestCase {
    /// A 4 m × 3 m room rotated by 10° overall (phone heading arbitrary at scan start), with a 1.6 × 2.0 m bed.
    private func room() -> RoomMapBuilder.Input {
        let a = 10 * Double.pi / 180
        func R(_ p: Point2) -> Point2 { Point2(p.x * cos(a) - p.y * sin(a), p.x * sin(a) + p.y * cos(a)) }
        var inp = RoomMapBuilder.Input()
        inp.walls = [
            .init(category: "wall", center: R(Point2(2, 0)), width: 4, depth: 0, height: 2.6, yaw: a),
            .init(category: "wall", center: R(Point2(2, 3)), width: 4, depth: 0, height: 2.6, yaw: a + .pi),
            .init(category: "wall", center: R(Point2(0, 1.5)), width: 3, depth: 0, height: 2.6, yaw: a + .pi / 2),
            .init(category: "wall", center: R(Point2(4, 1.5)), width: 3, depth: 0, height: 2.6, yaw: a - .pi / 2),
        ]
        inp.doors = [.init(category: "door", center: R(Point2(0, 2.5)), width: 0.9, depth: 0, height: 2.1, yaw: a + .pi / 2)]
        inp.objects = [.init(category: "bed", center: R(Point2(1.2, 1.5)), width: 1.6, depth: 2.0, height: 0.5, yaw: a)]
        return inp
    }

    func testBuildsAxisAlignedRoomWithFurnitureAndFloor() throws {
        let (json, map) = try RoomMapBuilder.build(room(), name: "Test room")
        XCTAssertFalse(json.isEmpty)
        // After squaring: 4 m × 3 m + wall thickness (drawn at 10 cm, 5 cm per side) + 1 m margin on each side
        XCTAssertEqual(map.width, 610, accuracy: 2)
        XCTAssertEqual(map.height, 510, accuracy: 2)
        XCTAssertEqual(map.crosses.count, 0)
        XCTAssertEqual(map.others.filter { $0.shapeType == "MapWall" }.count, 4)
        for w in map.others where w.shapeType == "MapWall" {
            let r = abs(w.rotation).truncatingRemainder(dividingBy: 90)
            XCTAssertTrue(r < 0.5 || r > 89.5, "walls should be axis-aligned: \(w.rotation)")
        }
        // Furniture: physical, centred at (105 + 120, 105 + 150), with height
        XCTAssertEqual(map.physicalShelves.count, 1)
        let bed = map.physicalShelves[0]
        XCTAssertEqual(bed.code, "Room-bed-1")
        XCTAssertEqual(bed.x, 225, accuracy: 2)
        XCTAssertEqual(bed.y, 255, accuracy: 2)
        XCTAssertEqual(bed.heightCm ?? 0, 50, accuracy: 1)
        // Floor: convex hull of wall endpoints; walkable = floor − bed (inflated 15 cm)
        XCTAssertEqual(map.floor.count, 1)
        let w = WalkableMap(floor: map.floor, obstacles: map.physicalShelves, widthCm: map.width, heightCm: map.height)
        XCTAssertTrue(w.isWalkable(Point2(400, 250)))
        XCTAssertFalse(w.isWalkable(Point2(225, 255)))        // on the bed
        XCTAssertFalse(w.isWalkable(Point2(50, 50)))          // outside the walls
        XCTAssertEqual(w.walkableAreaM2, 12 - 1.9 * 2.3, accuracy: 0.8)
        // Painting can use the room's walkable area
        let paint = CoveragePaint(walkable: w)
        paint.paint(at: Point2(400, 250))
        XCTAssertGreaterThan(paint.paintedCells, 0)
    }

    /// The ARKit → map transform stored in the map: the bed's ARKit centre should map exactly to the bed's centre on the map
    func testARAlignMapsScanCoordinates() throws {
        let inp = room()
        let (_, map) = try RoomMapBuilder.build(inp, name: "x")
        let t = try XCTUnwrap(map.arAlign)
        let bed = inp.objects[0].center
        let p = t.toMap(Point2(bed.x * 100, bed.y * 100))
        XCTAssertEqual(p.x, map.physicalShelves[0].x, accuracy: 1)
        XCTAssertEqual(p.y, map.physicalShelves[0].y, accuracy: 1)
    }
}
