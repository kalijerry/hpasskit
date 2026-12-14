import Foundation
import XCTest
@testable import HPASSKit

/// When the published point turns into a wall, seek a doorway along the wall (`MagneticConfig.wallDoorSeek`).
final class WallDoorSeekTests: XCTestCase {
    // Corridor below (y 500–800), room above (y 100–500), the wall between has a door only at x 700–900.
    private func geometry() -> WalkableMap {
        let corridor = [Point2(0, 500), Point2(1200, 500), Point2(1200, 800), Point2(0, 800)]
        let room = [Point2(0, 100), Point2(1200, 100), Point2(1200, 500), Point2(0, 500)]
        return WalkableMap(units: [MapUnit(id: "corridor", category: "room", polygon: corridor),
                                   MapUnit(id: "room", category: "room", polygon: room)],
                           doors: [MapRect(center: Point2(800, 500), width: 200, thickness: 20, rotationDeg: 0)],
                           walls: [MapRect(center: Point2(350, 500), width: 700, thickness: 10, rotationDeg: 0),
                                   MapRect(center: Point2(1050, 500), width: 300, thickness: 10, rotationDeg: 0)],
                           obstacles: [], widthCm: 1200, heightCm: 900)
    }

    private func localizer(_ map: WalkableMap, at start: Point2, doorSeek: Bool,
                           furnitureDetour: Bool = false) -> MagneticLocalizer {
        let field = MagneticFieldMap(widthCm: 1200, heightCm: 900, cellCm: 50,
                                     cells: Array(repeating: nil, count: 24 * 18),
                                     sigmas: Array(repeating: nil, count: 24 * 18))
        var cfg = MagneticConfig()
        cfg.wallTangentMotion = true
        cfg.wallStallRecovery = true
        cfg.roomConstraints = true
        cfg.wallDoorSeek = doorSeek
        cfg.furnitureDetour = furnitureDetour
        cfg.particleCount = 200
        cfg.initialHeadingBiasSigmaDeg = 0
        cfg.headingBiasWalkDegPerM = 0
        cfg.initialScaleSigma = 0
        cfg.scaleWalkPerM = 0
        cfg.positionNoiseFraction = 0
        cfg.positionNoiseFloorCm = 0
        let loc = MagneticLocalizer(field: field, walkable: map, config: cfg, seed: 7)
        loc.reset(start: start, spreadCm: 40)
        return loc
    }

    /// Walk +x in the corridor and turn left (-y) 1.5 m before the doorway: without door seeking the published point stays stuck under the wall; with it, it moves to the door and enters the room, never crossing a wall.
    func testTurnIntoWallSeeksNearbyDoor() {
        let map = geometry()
        var reached: [Bool: Point2] = [:]
        for seek in [false, true] {
            let start = Point2(500, 600)
            let loc = localizer(map, at: start, doorSeek: seek)
            var last = start
            for _ in 0..<1 {
                let e = loc.step(delta: Point2(50, 0), feature: nil)
                XCTAssertTrue(map.wallMotionIsClear(from: last, to: e.position))
                last = e.position
            }
            for _ in 0..<8 {
                let e = loc.step(delta: Point2(0, -40), feature: nil)
                XCTAssertTrue(map.wallMotionIsClear(from: last, to: e.position), "\(last) -> \(e.position)")
                last = e.position
            }
            reached[seek] = last
        }
        XCTAssertGreaterThan(reached[false]!.y, 480)   // before: stuck under the wall
        XCTAssertLessThan(reached[true]!.y, 450)       // found the doorway, entered the room
        XCTAssertGreaterThan(reached[true]!.x, 690)
    }

    /// Door more than 2.5 m away: no guessing, still pushes into the wall (left to other recovery).
    func testDoorBeyondRadiusIsNotGuessed() {
        let map = geometry()
        let start = Point2(200, 600)
        let loc = localizer(map, at: start, doorSeek: true)
        var last = start
        for _ in 0..<8 {
            let e = loc.step(delta: Point2(0, -40), feature: nil)
            XCTAssertTrue(map.wallMotionIsClear(from: last, to: e.position))
            last = e.position
        }
        XCTAssertGreaterThan(last.y, 480)
        XCTAssertLessThan(last.x, 450)
    }

    /// A desk in the room (x 500–700, y 300–500) blocks the way: walking +x runs head-on into it.
    /// When off, the published point stops at the desk; when on, it goes around the desk edge toward the side with more particles and keeps going, never crossing the desk.
    func testHeadOnFurnitureIsDetoured() throws {
        let data = Data("""
            {"width":1200,"height":900,"floorPolygons":[[0,0,1200,0,1200,900,0,900]],
             "units":[{"id":"R","category":"room","polygon":[0,0,1200,0,1200,900,0,900]}],
             "mapElementList":[
               {"shapeType":"MapShelf","code":"Room-table-1","x":500,"y":300,"width":200,"height":200,"rotation":0,"heightCm":75}]}
            """.utf8)
        let map = try XCTUnwrap(WalkableMap(roomsOf: try StoreDataLoader.loadMap(data)))
        var reached: [Bool: Point2] = [:]
        for detour in [false, true] {
            let start = Point2(250, 340)
            let loc = localizer(map, at: start, doorSeek: true, furnitureDetour: detour)
            var last = start
            for _ in 0..<12 {
                let e = loc.step(delta: Point2(40, 0), feature: nil)
                // Never inside the desk itself (may graze the 15 cm inflated edge)
                XCTAssertFalse((500...700).contains(e.position.x) && (300...500).contains(e.position.y), "\(e.position)")
                last = e.position
            }
            reached[detour] = last
        }
        XCTAssertLessThan(reached[false]!.x, 500)      // before: stopped at the desk
        XCTAssertGreaterThan(reached[true]!.x, 520)    // went around the desk edge and kept going
    }
}
