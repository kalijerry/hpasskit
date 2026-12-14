import Foundation
import XCTest
@testable import HPASSKit

/// Office room constraint (RoomGraph): a synthetic "two offices + corridor + two doors" map, all synthetic data (cm, y down).
///
///     y 100 ┌──────── A ────────┐┌──────── B ────────┐
///           │  (100…500)        ││  (510…910)        │      wall between A and B (x = 505), no door
///     y 400 └────[door A]───────┘└────[door B]───────┘      door A centre (300, 405), door B centre (710, 405), width 90
///     y 410 ┌──────────────── corridor C ──────────────┐
///     y 560 └──────────────────────────────────────────┘
final class RoomGraphTests: XCTestCase {

    // MARK: Synthetic map

    /// Room-scan style: 10 cm wall gaps between units, walls are MapWall (10 cm thick), doors 14 cm thick. imdf = true is IMDF style:
    /// units touch (no wall gap), no walls, doors are MapOpening, and no units are written (floorPolygons only).
    /// abWall = false: the wall between A and B was not scanned (an open-plan office cut into two units); abWallGapCm > 0: the wall has a gap this wide in the middle.
    static func officeJSON(imdf: Bool = false, abWall: Bool = true, abWallGapCm: Double = 0) -> Data {
        let gap = imdf ? 0.0 : 5.0
        func rect(_ x0: Double, _ y0: Double, _ x1: Double, _ y1: Double) -> [Double] { [x0, y0, x1, y0, x1, y1, x0, y1] }
        let a = rect(100, 100, 505 - gap, 405 - gap)
        let b = rect(505 + gap, 100, 910, 405 - gap)
        let c = rect(100, 405 + gap, 910, 560)
        var elements: [[String: Any]] = []
        if !imdf {
            func wall(_ x: Double, _ y: Double, _ w: Double, _ rot: Double) {
                elements.append(["shapeType": "MapWall", "x": x, "y": y, "width": w, "height": 10, "rotation": rot, "heightCm": 260])
            }
            wall(505, 100, 820, 0)          // north exterior wall
            wall(505, 405, 820, 0)          // between rooms / corridor (doors set into this wall)
            wall(505, 565, 820, 0)          // south exterior wall
            if abWall && abWallGapCm <= 0 {
                wall(505, 250, 310, 90)     // between A and B
            } else if abWall {              // gap in the middle: upper and lower pieces
                let half = (310 - abWallGapCm) / 2
                wall(505, 95 + half / 2, half, 90)
                wall(505, 405 - half / 2, half, 90)
            }
            wall(95, 330, 470, 90)          // west exterior wall
            wall(915, 330, 470, 90)         // east exterior wall
            // A desk (Konva top-left): in A (150…250, 150…200)
            elements.append(["shapeType": "MapShelf", "code": "Room-table-1", "x": 150, "y": 150, "width": 100, "height": 50,
                             "rotation": 0, "heightCm": 75])
        }
        let doorType = imdf ? "MapOpening" : "MapDoor"
        elements.append(["shapeType": doorType, "x": 300, "y": 405, "width": 90, "height": 14, "rotation": 0])
        elements.append(["shapeType": doorType, "x": 710, "y": 405, "width": 90, "height": 14, "rotation": 180])
        var root: [String: Any] = ["width": 1010, "height": 660, "floorName": "Synthetic office", "mapElementList": elements,
                                   "floorPolygons": [a, b, c]]
        if !imdf {
            root["units"] = [["id": "A", "category": "room", "polygon": a],
                             ["id": "B", "category": "room", "polygon": b],
                             ["id": "C", "category": "walkway", "polygon": c]]
        }
        return try! JSONSerialization.data(withJSONObject: root)
    }

    static func office(imdf: Bool = false, abWall: Bool = true, abWallGapCm: Double = 0) throws -> StoreMap {
        try StoreDataLoader.loadMap(officeJSON(imdf: imdf, abWall: abWall, abWallGapCm: abWallGapCm))
    }

    /// A field without any magnetic data (motion constraints only)
    static func emptyField(_ m: StoreMap) -> MagneticFieldMap {
        let cell = 50.0
        let cols = Int((m.width / cell).rounded(.up)), rows = Int((m.height / cell).rounded(.up))
        return MagneticFieldMap(widthCm: m.width, heightCm: m.height, cellCm: cell,
                                cells: [MagneticFeature?](repeating: nil, count: cols * rows),
                                sigmas: [MagneticFeature?](repeating: nil, count: cols * rows))
    }

    /// Deterministic motion model (no random heading or step length), position noise as usual
    static func config(rooms: Bool) -> MagneticConfig {
        var c = MagneticConfig()
        c.initialHeadingBiasSigmaDeg = 0
        c.headingBiasWalkDegPerM = 0
        c.initialScaleSigma = 0
        c.scaleWalkPerM = 0
        c.roomConstraints = rooms
        c.reportRoom = true
        return c
    }

    /// Walk along a polyline, 20 cm per step
    @discardableResult
    static func walk(_ loc: MagneticLocalizer, _ pts: [Point2]) -> MagneticEstimate {
        var e = loc.estimate()
        for k in 1..<pts.count {
            let d = pts[k] - pts[k - 1]
            let n = max(Int((d.length / 20).rounded(.up)), 1)
            for _ in 0..<n { e = loc.step(delta: d * (1 / Double(n)), feature: nil) }
        }
        return e
    }

    // MARK: Map parsing / grid

    func testFloorUnionLetsMotionCrossARasterRectangleSeam() throws {
        let data = Data("""
            {"width":400,"height":300,"mapElementList":[],"floorPolygons":[
              [0,0,200,0,200,200,0,200],[200,0,400,0,400,200,200,200]]}
            """.utf8)
        let map = try StoreDataLoader.loadMap(data)
        let left = Point2(150, 100), right = Point2(250, 100)
        let floorUnion = try XCTUnwrap(SessionEvaluator.walkable(map))
        XCTAssertTrue(floorUnion.isSegmentClear(from: left, to: right))
        XCTAssertFalse(floorUnion.isWalkable(Point2(250, 250)))
        XCTAssertNil(floorUnion.rooms)
        let legacyRooms = try XCTUnwrap(SessionEvaluator.walkable(map, rooms: true)?.rooms)
        XCTAssertTrue(legacyRooms.crossesWithoutDoor(from: left, to: right))
    }

    func testLoaderParsesUnitsWallsDoors() throws {
        let m = try Self.office()
        XCTAssertEqual(m.units.map(\.id), ["A", "B", "C"])
        XCTAssertEqual(m.units[2].category, "walkway")
        XCTAssertEqual(m.walls.count, 6)
        XCTAssertEqual(m.doors.count, 2)
        XCTAssertEqual(m.doors[0].center, Point2(300, 405))
        XCTAssertEqual(m.doors[0].thickness, 14)
        // IMDF style: no units → one room per floor polygon (F1…), no walls, openings count as doors
        let i = try Self.office(imdf: true)
        XCTAssertTrue(i.units.isEmpty)
        XCTAssertEqual(i.roomUnits.map(\.id), ["F1", "F2", "F3"])
        XCTAssertTrue(i.walls.isEmpty)
        XCTAssertEqual(i.doors.count, 2)
    }

    func testRoomRasterWallsDoorsAndAdjacency() throws {
        let g = try XCTUnwrap(RoomGraph(map: try Self.office()))
        XCTAssertEqual(g.roomId(at: Point2(400, 300)), "A")
        XCTAssertEqual(g.roomId(at: Point2(700, 250)), "B")
        XCTAssertEqual(g.roomId(at: Point2(600, 480)), "C")
        XCTAssertFalse(g.isOpen(Point2(505, 250)))                     // wall between A and B
        XCTAssertFalse(g.isOpen(Point2(150, 405)))                     // wall between rooms / corridor (outside doors)
        XCTAssertFalse(g.isOpen(Point2(200, 175)))                     // desk
        XCTAssertTrue(g.isOpen(Point2(300, 405)))                      // doorway overrides the wall
        XCTAssertEqual(g.doorIndex(at: Point2(300, 405)), 0)
        XCTAssertEqual(g.doorIndex(at: Point2(710, 390)), 1)
        let ia = 0, ib = 1, ic = 2
        XCTAssertEqual(g.doorRooms, [[ia, ic], [ib, ic]])
        XCTAssertEqual(g.neighbours(ofRoom: ia), [ic])
        XCTAssertEqual(g.neighbours(ofRoom: ic), [ia, ib])
        XCTAssertEqual(g.neighbours(ofRoom: ib), [ic])

        XCTAssertFalse(g.crossesWithoutDoor(from: Point2(300, 330), to: Point2(300, 480)))   // through a door
        XCTAssertTrue(g.crossesWithoutDoor(from: Point2(150, 330), to: Point2(150, 480)))    // through a wall
        XCTAssertTrue(g.crossesWithoutDoor(from: Point2(450, 250), to: Point2(560, 250)))    // A → B
        XCTAssertFalse(g.crossesWithoutDoor(from: Point2(150, 250), to: Point2(450, 350)))   // within the same room

        let w = WalkableMap(rooms: g)
        XCTAssertTrue(w.isSegmentClear(from: Point2(300, 330), to: Point2(300, 480)))
        XCTAssertFalse(w.isSegmentClear(from: Point2(150, 330), to: Point2(150, 480)))
        XCTAssertFalse(w.isSegmentClear(from: Point2(450, 250), to: Point2(560, 250)))
    }

    /// A room scan cuts an open space into two units with no wall on the boundary: the boundary is an invisible door, walking A ↔ B is not crossing a wall.
    /// The office's R3 / R4 were like this in 2026-11; the old rule blocked all particles following the user.
    func testOpenSeamWithoutWallConnectsRooms() throws {
        let g = try XCTUnwrap(RoomGraph(map: try Self.office(abWall: false)))
        XCTAssertEqual(g.openSeams, 1)
        XCTAssertEqual(g.doors.count, 2)
        XCTAssertEqual(g.doorRooms.count, 3)
        XCTAssertEqual(g.doorRooms[2], [0, 1])
        XCTAssertFalse(g.crossesWithoutDoor(from: Point2(450, 250), to: Point2(560, 250)))   // A → B: no wall, passable
        XCTAssertTrue(g.crossesWithoutDoor(from: Point2(150, 330), to: Point2(150, 480)))    // still blocked where there is a wall
        XCTAssertEqual(g.neighbours(ofRoom: 0), [1, 2])
        // Switch off = the original rule
        var cfg = RoomGraph.Config()
        cfg.openSeams = false
        let old = try XCTUnwrap(RoomGraph(map: try Self.office(abWall: false), config: cfg))
        XCTAssertEqual(old.openSeams, 0)
        XCTAssertTrue(old.crossesWithoutDoor(from: Point2(450, 250), to: Point2(560, 250)))
    }

    /// A gap in a wall narrower than minOpenSeamCm (misaligned wall pieces) is not a door; a wide enough gap is
    func testShortWallGapIsNotAnOpening() throws {
        let narrow = try XCTUnwrap(RoomGraph(map: try Self.office(abWallGapCm: 30)))
        XCTAssertEqual(narrow.openSeams, 0)
        XCTAssertTrue(narrow.crossesWithoutDoor(from: Point2(450, 250), to: Point2(560, 250)))
        let wide = try XCTUnwrap(RoomGraph(map: try Self.office(abWallGapCm: 150)))
        XCTAssertEqual(wide.openSeams, 1)
        XCTAssertFalse(wide.crossesWithoutDoor(from: Point2(450, 250), to: Point2(560, 250)))
    }

    /// IMDF-style map: units touch with no walls; the walkable area itself blocks nothing, only the room rule does.
    func testImdfStyleRoomsTouchAndOnlyDoorRuleSeparates() throws {
        let w = try XCTUnwrap(WalkableMap(roomsOf: try Self.office(imdf: true)))
        let g = try XCTUnwrap(w.rooms)
        XCTAssertEqual(g.roomId(at: Point2(150, 390)), "F1")
        XCTAssertEqual(g.roomId(at: Point2(150, 420)), "F3")
        XCTAssertTrue(w.isSegmentClear(from: Point2(150, 330), to: Point2(150, 480)))        // no wall
        XCTAssertTrue(g.crossesWithoutDoor(from: Point2(150, 330), to: Point2(150, 480)))    // but changes rooms without a door
        XCTAssertFalse(g.crossesWithoutDoor(from: Point2(300, 330), to: Point2(300, 480)))   // openings (14 cm thick) also connect both sides
        XCTAssertFalse(g.crossesWithoutDoor(from: Point2(710, 390), to: Point2(710, 420)))
        XCTAssertEqual(g.doorRooms, [[0, 2], [1, 2]])
    }

    /// Door A only connects A and the corridor: a diagonal step from A through door A straight into B is not legal (the door does not connect B).
    func testDoorMustConnectBothRooms() throws {
        let g = try XCTUnwrap(RoomGraph(map: try Self.office(imdf: true)))
        // Door A's doorway cells contain A and C; from door A's A side to B (same row, across the A/B boundary, the door touched on the way is door A)
        XCTAssertTrue(g.crossesWithoutDoor(from: Point2(330, 395), to: Point2(560, 395)))
    }

    /// No corridor direction prior inside rooms
    func testNoAisleHeadingPriorInRooms() throws {
        let w = try XCTUnwrap(WalkableMap(roomsOf: try Self.office()))
        for j in 0..<w.rows {
            for i in 0..<w.cols {
                XCTAssertNil(w.axisAngle(at: Point2((Double(i) + 0.5) * w.cellCm, (Double(j) + 0.5) * w.cellCm)))
            }
        }
    }

    // MARK: Particles

    /// Walking east along the wall between A and B: particles stay in A (same for both map styles).
    /// The IMDF-style map has no walls; without the room constraint particles walk straight into B (control).
    func testParticlesDoNotCrossWalls() throws {
        for imdf in [false, true] {
            let m = try Self.office(imdf: imdf)
            let w = try XCTUnwrap(WalkableMap(roomsOf: m))
            let loc = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: Self.config(rooms: true), seed: 3)
            loc.reset(start: Point2(400, 250), spreadCm: 20)
            let aId = imdf ? "F1" : "A"
            let e = Self.walk(loc, [Point2(400, 250), Point2(800, 250)])
            XCTAssertEqual(e.roomId, aId, "imdf=\(imdf)")
            XCTAssertGreaterThan(e.roomMass, 0.99, "imdf=\(imdf)")
            XCTAssertLessThan(loc.particleMean.x, 505, "imdf=\(imdf)")
            XCTAssertFalse(e.roomOnly)
            // Heading straight south into the wall (outside the doors): stays in A
            let loc2 = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: Self.config(rooms: true), seed: 4)
            loc2.reset(start: Point2(150, 300), spreadCm: 15)
            let e2 = Self.walk(loc2, [Point2(150, 300), Point2(150, 520)])
            XCTAssertEqual(e2.roomId, aId, "imdf=\(imdf)")
            XCTAssertGreaterThan(e2.roomMass, 0.99, "imdf=\(imdf)")
        }
        // Control: IMDF style without the room constraint → walks into B
        let m = try Self.office(imdf: true)
        let w = try XCTUnwrap(WalkableMap(roomsOf: m))
        let loc = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: Self.config(rooms: false), seed: 3)
        loc.reset(start: Point2(400, 250), spreadCm: 20)
        let e = Self.walk(loc, [Point2(400, 250), Point2(800, 250)])
        XCTAssertEqual(e.roomId, "F2")
    }

    /// A → door A → corridor → door B → B: doors are passable, ends in B with high room confidence.
    func testDoorPassageReachesOtherRoom() throws {
        for imdf in [false, true] {
            let m = try Self.office(imdf: imdf)
            let w = try XCTUnwrap(WalkableMap(roomsOf: m))
            let loc = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: Self.config(rooms: true), seed: 7)
            loc.reset(start: Point2(300, 250), spreadCm: 10)
            let mid = Self.walk(loc, [Point2(300, 250), Point2(300, 485)])
            XCTAssertEqual(mid.roomId, imdf ? "F3" : "C", "imdf=\(imdf)")
            let e = Self.walk(loc, [Point2(300, 485), Point2(710, 485), Point2(710, 250)])
            XCTAssertEqual(e.roomId, imdf ? "F2" : "B", "imdf=\(imdf)")
            XCTAssertGreaterThan(e.roomMass, 0.7, "imdf=\(imdf)")
            XCTAssertFalse(e.roomOnly)
            XCTAssertLessThan(e.position.distance(to: Point2(710, 250)), 60, "imdf=\(imdf) \(e.position)")
        }
    }

    /// roomMass = share of all particle weight in the estimated room; below 0.7 only room-level is reported.
    func testRoomIdAndRoomMass() throws {
        let m = try Self.office()
        let w = try XCTUnwrap(WalkableMap(roomsOf: m))
        let loc = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: Self.config(rooms: true), seed: 9)
        loc.reset(start: Point2(600, 485), spreadCm: 20)
        var e = loc.estimate()
        XCTAssertEqual(e.roomId, "C")
        XCTAssertEqual(e.roomMass, 1, accuracy: 1e-9)
        XCTAssertFalse(e.roomOnly)
        // 40% of particles moved into A (far enough from the corridor cluster): the estimate stays in the corridor, room confidence ≈ 0.6 → room-level only
        loc.moveParticlesForTesting(fraction: 0.4, to: Point2(200, 250), spreadCm: 20)
        e = loc.estimate()
        XCTAssertEqual(e.roomId, "C")
        XCTAssertEqual(e.roomMass, 0.6, accuracy: 0.01)
        XCTAssertTrue(e.roomOnly)
        // reportRoom off: no room field
        var c = Self.config(rooms: true)
        c.reportRoom = false
        let loc2 = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: c, seed: 9)
        loc2.reset(start: Point2(600, 485), spreadCm: 20)
        XCTAssertNil(loc2.estimate().roomId)
        XCTAssertEqual(loc2.estimate().roomMass, 0)
        // All off by default
        let d = MagneticConfig()
        XCTAssertFalse(d.roomConstraints)
        XCTAssertFalse(d.reportRoom)
        XCTAssertFalse(d.stationaryFreeze)
    }

    // MARK: Stationary freeze

    func testStationaryFreezeDetectorTiming() {
        var d = StationaryFreezeDetector()
        XCTAssertNil(d.update(tMs: 0, still: true, stepCount: 0))
        XCTAssertNil(d.update(tMs: 19_900, still: true, stepCount: 0))
        XCTAssertEqual(d.update(tMs: 20_000, still: true, stepCount: 0), .freeze)
        XCTAssertNil(d.update(tMs: 25_000, still: true, stepCount: 0))
        // Shifting the chair or posture while seated: long "not stationary" spells and the odd false step do not unfreeze (review: this is exactly when to freeze)
        for k in 0..<100 { XCTAssertNil(d.update(tMs: 25_100 + Int64(k) * 100, still: false, stepCount: 0)) }
        XCTAssertNil(d.update(tMs: 35_200, still: false, stepCount: 1))
        XCTAssertNil(d.update(tMs: 35_800, still: false, stepCount: 2))
        XCTAssertNil(d.update(tMs: 38_000, still: false, stepCount: 2))
        XCTAssertTrue(d.frozen)
        // Standing up and walking: three steps in a row with walking-like intervals → unfreeze, counting from the first step
        XCTAssertNil(d.update(tMs: 40_000, still: false, stepCount: 3))
        XCTAssertNil(d.update(tMs: 40_550, still: false, stepCount: 4))
        XCTAssertEqual(d.update(tMs: 41_100, still: false, stepCount: 5), .release)
        XCTAssertEqual(d.releaseWalkStartMs, 40_000)
        XCTAssertFalse(d.frozen)
        // An interrupted stationary spell restarts the timer
        XCTAssertNil(d.update(tMs: 50_000, still: true, stepCount: 5))
        XCTAssertNil(d.update(tMs: 65_000, still: false, stepCount: 5))
        XCTAssertNil(d.update(tMs: 66_000, still: true, stepCount: 5))
        XCTAssertNil(d.update(tMs: 85_000, still: true, stepCount: 5))
        XCTAssertEqual(d.update(tMs: 86_000, still: true, stepCount: 5), .freeze)
        // No steps: fall back to "not stationary for releaseAfterS"
        var n = StationaryFreezeDetector()
        XCTAssertNil(n.update(tMs: 0, still: true))
        XCTAssertEqual(n.update(tMs: 20_000, still: true), .freeze)
        XCTAssertNil(n.update(tMs: 21_000, still: false))
        XCTAssertNil(n.update(tMs: 24_900, still: false))
        XCTAssertEqual(n.update(tMs: 25_000, still: false), .release)
        XCTAssertNil(n.releaseWalkStartMs)
        // No freezing outside rooms
        var o = StationaryFreezeDetector()
        XCTAssertNil(o.update(tMs: 0, still: true, inRoom: false))
        XCTAssertNil(o.update(tMs: 30_000, still: true, inRoom: false))
    }

    func testStationaryFreezeShrinksHoldsAndReleases() throws {
        let m = try Self.office()
        let w = try XCTUnwrap(WalkableMap(roomsOf: m))
        var c = Self.config(rooms: true)
        c.stationaryFreeze = true
        let loc = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: c, seed: 11)
        loc.reset(start: Point2(350, 300), spreadCm: 60)
        let c0 = loc.estimate().position
        XCTAssertGreaterThan(loc.weightedSpread(around: c0), 60)
        var det = StationaryFreezeDetector()
        var events: [StationaryFreezeDetector.Event] = []
        for k in 0...210 {          // 21 s stationary, 10 Hz
            if let ev = loc.feedStationary(&det, tMs: Int64(k * 100), still: true, stepCount: 0) { events.append(ev) }
        }
        XCTAssertEqual(events, [.freeze])
        XCTAssertTrue(loc.stationaryFrozen)
        let c1 = loc.estimate().position
        // Gathering is toward each room's centre (the few particles spread into the corridor stay there, not through the wall into A), so the spread around the estimate is a bit above 50 cm
        XCTAssertLessThanOrEqual(loc.weightedSpread(around: c1), 65)
        XCTAssertEqual(loc.estimate().roomId, "A")
        // False steps while frozen (shifting while seated) do not push particles or unfreeze
        for k in 0..<10 {
            loc.feedStationary(&det, tMs: 21_100 + Int64(k) * 100, still: false, stepCount: k < 5 ? 0 : 1)
            loc.step(delta: Point2(30, 0), feature: nil)
        }
        XCTAssertTrue(loc.stationaryFrozen)
        XCTAssertLessThan(loc.estimate().position.distance(to: c1), 1)
        // Stand up and walk three steps (−x 60 cm each): the third unfreezes, all three displacements are applied, spread enlarged 1.5×
        let before = loc.weightedSpread(around: c1)
        var ev: StationaryFreezeDetector.Event?
        for k in 0..<3 {
            ev = loc.feedStationary(&det, tMs: 30_000 + Int64(k) * 550, still: false, stepCount: 2 + k)
            loc.step(delta: Point2(k < 2 ? -60 : 0, 0), feature: nil)
        }
        XCTAssertEqual(ev, .release)
        XCTAssertFalse(loc.stationaryFrozen)
        XCTAssertLessThan(loc.estimate().position.x, c1.x - 90, "the first steps after standing up should be applied: \(loc.estimate().position) vs \(c1)")
        XCTAssertEqual(loc.weightedSpread(around: loc.estimate().position), before * 1.5, accuracy: before * 0.3)

        // Switch off: does nothing
        let off = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: Self.config(rooms: true), seed: 11)
        off.reset(start: Point2(350, 300), spreadCm: 60)
        XCTAssertFalse(off.freezeStationary())
        XCTAssertFalse(off.stationaryFrozen)
    }

    /// Particles on both sides of the desk (sitting at it): the weighted mean falls inside the desk. After freezing, neither particles nor estimate may be inside the desk, and walking still works after unfreezing
    func testStationaryFreezeAroundFurnitureStaysWalkable() throws {
        let m = try Self.office()
        let w = try XCTUnwrap(WalkableMap(roomsOf: m))
        var c = Self.config(rooms: true)
        c.stationaryFreeze = true
        let loc = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: c, seed: 5)
        loc.reset(start: Point2(200, 122), spreadCm: 4)
        loc.moveParticlesForTesting(fraction: 0.5, to: Point2(200, 232), spreadCm: 4)
        XCTAssertFalse(w.isWalkable(Point2(200, 177)), "the desk itself is not walkable (precondition)")
        XCTAssertTrue(loc.freezeStationary())
        let e = loc.estimate()
        XCTAssertTrue(w.isWalkable(e.position) || e.position.distance(to: Point2(200, 177)) > 40,
                      "the estimate after freezing should not be inside the desk: \(e.position)")
        XCTAssertNil(w.rooms?.roomIndex(at: Point2(200, 175)), "cells inside the desk do not belong to the room")
        loc.releaseStationaryFreeze()
        let p0 = loc.estimate().position
        for _ in 0..<5 { loc.step(delta: Point2(-20, 0), feature: nil) }
        XCTAssertLessThan(loc.estimate().position.x, p0.x - 50, "should still be able to walk after unfreezing (not stuck in the desk)")
    }

    /// Room contest (60% in the corridor, 40% in A): no freezing, to avoid forcing a single room
    func testStationaryFreezeRefusesAmbiguousRoom() throws {
        let m = try Self.office()
        let w = try XCTUnwrap(WalkableMap(roomsOf: m))
        var c = Self.config(rooms: true)
        c.stationaryFreeze = true
        let loc = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: c, seed: 9)
        loc.reset(start: Point2(600, 485), spreadCm: 20)
        loc.moveParticlesForTesting(fraction: 0.4, to: Point2(200, 250), spreadCm: 20)
        XCTAssertFalse(loc.freezeStationary())
        XCTAssertFalse(loc.stationaryFrozen)
        let e = loc.estimate()
        XCTAssertEqual(e.roomId, "C")
        XCTAssertEqual(e.roomRunnerUpId, "A")
        XCTAssertEqual(e.roomRunnerUpMass, 0.4, accuracy: 0.06)
    }

    /// The reported room is the one with the most weight, not the room containing the weighted mean (especially when the mean falls in a third room)
    func testRoomIdIsHeaviestRoomNotMeanPoint() throws {
        let m = try Self.office()
        let w = try XCTUnwrap(WalkableMap(roomsOf: m))
        let loc = MagneticLocalizer(field: Self.emptyField(m), walkable: w, config: Self.config(rooms: true), seed: 9)
        loc.reset(start: Point2(300, 150), spreadCm: 10)
        loc.moveParticlesForTesting(fraction: 0.45, to: Point2(880, 540), spreadCm: 5)
        let e = loc.estimate()
        XCTAssertEqual(e.roomId, "A")
        XCTAssertEqual(e.roomMass, 0.55, accuracy: 0.03)
        XCTAssertTrue(e.roomOnly)
        XCTAssertEqual(e.roomRunnerUpId, "C")
    }

    // MARK: Room scan → map.json → room graph

    /// RoomMapBuilder (multi-room scan) output has everything RoomGraph needs: unit polygons, doors, walls;
    /// walls are only 10 cm thick and doors 14 cm (thinner than the 25 cm cells), yet they stay continuous / open on the grid.
    func testRoomMapBuilderOutputFeedsRoomGraph() throws {
        // ARKit (x, z), metres: A (0…4, 0…3), B (4…8, 0…3), corridor C (0…8, 3…4.5), wall lines at x = 4, z = 3
        var inp = RoomMapBuilder.Input()
        func wall(_ cx: Double, _ cz: Double, _ len: Double, _ yaw: Double) -> RoomMapBuilder.Item {
            .init(category: "wall", center: Point2(cx, cz), width: len, depth: 0, height: 2.6, yaw: yaw)
        }
        inp.walls = [wall(4, 0, 8, 0), wall(4, 3, 8, 0), wall(4, 4.5, 8, 0), wall(4, 1.5, 3, .pi / 2),
                     wall(0, 2.25, 4.5, .pi / 2), wall(8, 2.25, 4.5, .pi / 2)]
        inp.doors = [.init(category: "door", center: Point2(2, 3), width: 0.9, depth: 0, height: 2.1, yaw: 0),
                     .init(category: "door", center: Point2(6, 3), width: 0.9, depth: 0, height: 2.1, yaw: .pi)]
        inp.objects = [.init(category: "table", center: Point2(1, 1), width: 1.2, depth: 0.6, height: 0.75, yaw: 0)]
        inp.rooms = [.init(id: "A", floor: [Point2(0, 0), Point2(4, 0), Point2(4, 3), Point2(0, 3)]),
                     .init(id: "B", floor: [Point2(4, 0), Point2(8, 0), Point2(8, 3), Point2(4, 3)]),
                     .init(id: "C", floor: [Point2(0, 3), Point2(8, 3), Point2(8, 4.5), Point2(0, 4.5)], category: "walkway")]
        let (_, map) = try RoomMapBuilder.build(inp, name: "Synthetic office")
        XCTAssertEqual(map.units.map(\.id), ["A", "B", "C"])
        XCTAssertEqual(map.walls.count, 6)
        XCTAssertEqual(map.doors.count, 2)
        XCTAssertEqual(map.floor.count, 3)
        let t = try XCTUnwrap(map.arAlign)
        func P(_ x: Double, _ z: Double) -> Point2 { t.toMap(Point2(x * 100, z * 100)) }
        let w = try XCTUnwrap(WalkableMap(roomsOf: map))
        let g = try XCTUnwrap(w.rooms)
        XCTAssertEqual(g.roomId(at: P(3, 1.5)), "A")
        XCTAssertEqual(g.roomId(at: P(5, 1.5)), "B")
        XCTAssertEqual(g.roomId(at: P(4, 4)), "C")
        XCTAssertEqual(g.doorRooms, [[0, 2], [1, 2]])
        // Room polygons touch (shared wall lines), only walls block
        XCTAssertFalse(w.isSegmentClear(from: P(3.6, 1.5), to: P(4.4, 1.5)))         // A ↔ B through the wall
        XCTAssertFalse(w.isSegmentClear(from: P(1, 2.6), to: P(1, 3.4)))             // A ↔ C outside the door
        XCTAssertTrue(w.isSegmentClear(from: P(2, 2.5), to: P(2, 3.5)))              // door A
        XCTAssertFalse(g.crossesWithoutDoor(from: P(2, 2.5), to: P(2, 3.5)))
        XCTAssertTrue(w.isSegmentClear(from: P(6, 2.5), to: P(6, 3.5)))              // door B
        XCTAssertFalse(w.isWalkable(P(1, 1)))                                         // desk
        // Sweep the wall diagonally: every 5 cm piece of the x = 4 wall is impassable
        var z = 0.1
        while z < 2.9 {
            XCTAssertFalse(w.isSegmentClear(from: P(3.7, z), to: P(4.3, z + 0.2)), "z = \(z)")
            z += 0.05
        }
    }
}
