import Foundation
import XCTest
@testable import HPASSKit

/// Multi-segment scan composition: continue (append), rescan (replace), disable a segment, dedupe, unit id and name inheritance, origin shift, determinism.
final class MapComposerTests: XCTestCase {
    typealias O = SyntheticOffice

    struct Fixture {
        var leftJ: Data
        var rightJ: Data
        var reg: ScanRegistry
        var scans: [String: Data]
    }

    func twoScans() throws -> Fixture {
        let leftJ = try O.build(O.left, O.frameA, frameId: "F1")
        let rightJ = try O.build(O.right, O.frameB)
        var reg = try ScanRegistry.newMap(mapId: "office", frameId: "F1", scanId: "s1", scanJSON: leftJ, createdMs: 1000, name: "Office")
        let t = try O.truth(from: rightJ, O.frameB, to: leftJ, O.frameA)
        reg = reg.adding(.init(id: "s2", createdMs: 2000, inBaseFrame: false, toMap: t, alignment: .geometry), nowMs: 2000)
        return Fixture(leftJ: leftJ, rightJ: rightJ, reg: reg, scans: ["s1": leftJ, "s2": rightJ])
    }

    func walkableArea(_ json: Data) throws -> Double {
        let m = try StoreDataLoader.loadMap(json)
        return try XCTUnwrap(SessionEvaluator.walkable(m)).walkableAreaM2
    }

    /// A building point in the composed map: left-segment coordinates + origin shift
    func at(_ f: Fixture, _ w: Point2, shift: Point2 = .zero) throws -> Point2 {
        try O.scanPoint(f.leftJ, O.frameA, w) + shift
    }

    func testAppendTwoHalvesMatchesSingleBuild() throws {
        let f = try twoScans()
        let res = try MapComposer.compose(registry: f.reg, scans: f.scans)
        let root = try O.root(res.json)
        let whole = try O.root(try O.build(O.full, O.frameA))
        // Shared-wall dedupe: the two segments together have as many walls as one scan of the whole building
        XCTAssertEqual(O.count(root, "MapWall"), O.count(whole, "MapWall"))
        XCTAssertEqual(O.count(root, "MapWall"), 7)
        XCTAssertEqual(O.count(root, "MapDoor"), 3)           // the wc door was scanned in both segments, only one kept
        XCTAssertEqual(O.count(root, "MapShelf"), 2)
        // Units: 3 on the left + 2 on the right (the right hall overlaps the left one by only 1/3, not the same room)
        let units = MapGeometry.units(root)
        XCTAssertEqual(units.count, 5)
        XCTAssertEqual(Set(units.map(\.id)), ["office", "wc", "hallL", "R1", "R2"])
        // Walkable area = whole building (the overlapping hall is not counted twice)
        XCTAssertEqual(try walkableArea(res.json), try walkableArea(try O.build(O.full, O.frameA)), accuracy: 1.0)
        // Frame: arAlign is the left (reference) segment's (shifted together when there is a shift)
        let shift = res.originShift ?? .zero
        let a = try O.align(f.leftJ).translated(by: shift), b = try XCTUnwrap(MapGeometry.arAlign(root))
        XCTAssertEqual(a.phi, b.phi, accuracy: 1e-12)
        XCTAssertEqual(a.pRef.x, b.pRef.x, accuracy: 1e-9); XCTAssertEqual(a.pRef.y, b.pRef.y, accuracy: 1e-9)
        XCTAssertEqual(a.aRef, b.aRef)
        XCTAssertEqual(root["frameId"] as? String, "F1")
        // The right segment's meeting-room desk lands in the right place in the building
        let table = try XCTUnwrap(StoreDataLoader.loadMap(res.json).physicalShelves.min {
            Point2($0.x, $0.y).distance(to: try! at(f, O.P(16, 2), shift: shift)) < Point2($1.x, $1.y).distance(to: try! at(f, O.P(16, 2), shift: shift))
        })
        XCTAssertLessThan(Point2(table.x, table.y).distance(to: try at(f, O.P(16, 2), shift: shift)), 2)
        // The registry records the unit ids
        XCTAssertEqual(res.registry.scans.first { $0.id == "s2" }?.unitIds, ["meeting": "R1", "hallR": "R2"])
        // The composed map loads directly as a map, with all root fields
        XCTAssertEqual(root["floorName"] as? String, "Office")
        XCTAssertEqual(root["source"] as? String, "roomplan")
        XCTAssertEqual((root["scans"] as? [Any])?.count, 2)
        XCTAssertNotNil(root["floorPolygons"])
    }

    func testRegistryNameAndOrdinalOverrideFirstScan() throws {
        var f = try twoScans()
        f.reg.name = "Third-floor office"
        f.reg.ordinal = 3
        let root = try O.root(try MapComposer.compose(registry: f.reg, scans: f.scans).json)
        XCTAssertEqual(root["floorName"] as? String, "Third-floor office")
        XCTAssertEqual(MapGeometry.num(root["ordinal"]), 3)
        // Registry encoding round-trips the level ordinal; old registries without the key still load
        let back = try XCTUnwrap(ScanRegistry.decode(try f.reg.encoded()))
        XCTAssertEqual(back.ordinal, 3)
        var old = try XCTUnwrap(JSONSerialization.jsonObject(with: try f.reg.encoded()) as? [String: Any])
        old.removeValue(forKey: "ordinal")
        XCTAssertNil(try XCTUnwrap(ScanRegistry.decode(try JSONSerialization.data(withJSONObject: old))).ordinal)
    }

    func testDeterministic() throws {
        let f = try twoScans()
        let a = try MapComposer.compose(registry: f.reg, scans: f.scans)
        let b = try MapComposer.compose(registry: f.reg, scans: f.scans)
        XCTAssertEqual(a.json, b.json)
        // Composing again from the composed registry leaves elements and units unchanged (stable ids)
        let c = try MapComposer.compose(registry: a.registry, scans: f.scans)
        let ra = try O.root(a.json), rc = try O.root(c.json)
        XCTAssertEqual(ra["units"] as? NSArray, rc["units"] as? NSArray)
        XCTAssertEqual(ra["mapElementList"] as? NSArray, rc["mapElementList"] as? NSArray)
    }

    func testDisableScanRestoresBase() throws {
        let f = try twoScans()
        let onlyLeft = ScanRegistry(mapId: "office", frameId: "F1", frameAlign: try O.align(f.leftJ), geometryVersion: 1,
                                    scans: [f.reg.scans[0]], name: "Office")
        var ol = onlyLeft
        ol.canvasCm = f.reg.canvasCm
        let a = try MapComposer.compose(registry: ol, scans: ["s1": f.leftJ])
        let b = try MapComposer.compose(registry: f.reg.settingEnabled("s2", false, nowMs: 3000), scans: f.scans)
        let ra = try O.root(a.json), rb = try O.root(b.json)
        XCTAssertEqual(ra["units"] as? NSArray, rb["units"] as? NSArray)
        XCTAssertEqual(ra["mapElementList"] as? NSArray, rb["mapElementList"] as? NSArray)
        XCTAssertEqual(O.count(rb, "MapWall"), 6)
    }

    func testReplaceRescanKeepsIdsAndLabels() throws {
        var f = try twoScans()
        f.reg = f.reg.relabel(unit: "office", name: "Office area", nowMs: 2500)
        let first = try MapComposer.compose(registry: f.reg, scans: f.scans)
        let shift0 = first.originShift ?? .zero
        // Rescan the office: another frame, walls all off by 8 cm; toMap uses the truth (without the offset)
        let off = O.P(0.08, 0)
        let rescan = try O.build(O.officeRescan, O.frameC, offset: off)
        let t = try O.truth(from: rescan, O.frameC, to: f.leftJ, O.frameA)     // truth from building positions, the offset stays in the geometry
        var reg = first.registry
        reg = reg.adding(.init(id: "s3", createdMs: 3000, inBaseFrame: false, toMap: t.translated(by: shift0), alignment: .manual, mode: .replace), nowMs: 3000)
        var scans = f.scans
        scans["s3"] = rescan
        let res = try MapComposer.compose(registry: reg, scans: scans)
        let shift = shift0 + (res.originShift ?? .zero)
        let root = try O.root(res.json)
        XCTAssertEqual(O.count(root, "MapWall"), 7, "the cut-off parts of old walls are filled by new ones, collinear ones joined")
        XCTAssertEqual(O.count(root, "MapDoor"), 3)
        XCTAssertEqual(O.count(root, "MapShelf"), 2)
        let units = MapGeometry.units(root)
        XCTAssertEqual(units.count, 5)
        let office = try XCTUnwrap(units.first { $0.id == "office" })
        XCTAssertEqual(office.name, "Office area")
        XCTAssertEqual(office.category, "room")
        XCTAssertEqual(res.registry.scans.first { $0.id == "s3" }?.unitIds["R1"], "office")
        XCTAssertEqual(res.registry.scans.first { $0.id == "s3" }?.replaces, ["office"])
        // The partition at x = 8 replaced by the rescanned one (x = 8.08)
        let walls = MapGeometry.segments(root, types: ["MapWall"])
        let newV1 = try at(f, O.P(8.08, 2), shift: shift), oldV1 = try at(f, O.P(8, 2), shift: shift)
        XCTAssertTrue(walls.contains { $0.center.distance(to: newV1) < 3 })
        XCTAssertFalse(walls.contains { $0.center.distance(to: oldV1) < 3 })
        // Disable the rescan segment: the old one returns
        let back = try MapComposer.compose(registry: res.registry.settingEnabled("s3", false, nowMs: 4000), scans: scans)
        let wb = MapGeometry.segments(try O.root(back.json), types: ["MapWall"])
        XCTAssertTrue(wb.contains { $0.center.distance(to: oldV1) < 3 })
    }

    func testRemovedScanUnitIdsAreNotReused() throws {
        let f = try twoScans()
        let first = try MapComposer.compose(registry: f.reg, scans: f.scans)
        XCTAssertEqual(first.registry.scans.first { $0.id == "s2" }?.unitIds["meeting"], "R1")
        // Name the right segment's meeting room, then delete the whole segment
        var reg = first.registry.relabel(unit: "R1", category: "room", name: "Meeting room", nowMs: 2500)
        reg = reg.removing("s2", nowMs: 2600)
        XCTAssertEqual(Set(reg.retiredUnitIds ?? []), ["R1", "R2"])
        XCTAssertNil(reg.unitLabels["R1"], "names of units belonging only to the deleted segment are deleted too")
        // Rescan the right side: the new room must not get the deleted id or inherit the old name
        let t = try O.truth(from: f.rightJ, O.frameB, to: f.leftJ, O.frameA)
        reg = reg.adding(.init(id: "s3", createdMs: 3000, inBaseFrame: false, toMap: t.translated(by: first.originShift ?? .zero),
                               alignment: .geometry), nowMs: 3000)
        let res = try MapComposer.compose(registry: reg, scans: ["s1": f.leftJ, "s3": f.rightJ])
        let ids = try XCTUnwrap(res.registry.scans.first { $0.id == "s3" }?.unitIds)
        XCTAssertFalse(ids.values.contains("R1")); XCTAssertFalse(ids.values.contains("R2"))
        XCTAssertEqual(Set(ids.values), ["R3", "R4"])
        let units = MapGeometry.units(try O.root(res.json))
        XCTAssertFalse(units.contains { $0.name == "Meeting room" })
        // Encoding round-trips retired ids; old registries without the key still load
        XCTAssertEqual(try XCTUnwrap(ScanRegistry.decode(try res.registry.encoded())).retiredUnitIds, ["R1", "R2"])
    }

    /// Rescan the office where the old map's building-long hall wall (y = 4) is off by d: the new wall wins; it must not be pulled back to the old line, nor leave two parallel walls
    func rescanAgainstOffsetCorridorWall(_ d: Double) throws -> (walls: [MapGeometry.Segment], at: (Point2) throws -> Point2) {
        var old = O.full
        old.walls = old.walls.map { $0.0.y == 4 && $0.1.y == 4 ? (O.P(0, 4 + d), O.P(20, 4 + d)) : $0 }
        old.doors = old.doors.map { (O.P($0.0.x, 4 + d), O.P($0.1.x, 4 + d)) }
        let oldJ = try O.build(old, O.frameA, frameId: "F1")
        var reg = try ScanRegistry.newMap(mapId: "office", frameId: "F1", scanId: "s1", scanJSON: oldJ, createdMs: 1000)
        let first = try MapComposer.compose(registry: reg, scans: ["s1": oldJ])
        let shift0 = first.originShift ?? .zero
        let rescan = try O.build(O.officeRescan, O.frameC)
        let t = try O.truth(from: rescan, O.frameC, to: oldJ, O.frameA)
        reg = first.registry.adding(.init(id: "s2", createdMs: 2000, inBaseFrame: false, toMap: t.translated(by: shift0),
                                          alignment: .manual, mode: .replace), nowMs: 2000)
        let res = try MapComposer.compose(registry: reg, scans: ["s1": oldJ, "s2": rescan])
        let shift = shift0 + (res.originShift ?? .zero)
        let walls = MapGeometry.segments(try O.root(res.json), types: ["MapWall"])
        return (walls, { try O.scanPoint(oldJ, O.frameA, $0) + shift })
    }

    /// Perpendicular distance from p of the horizontal wall passing p whose extent covers p
    func horizontalWallOffsets(_ walls: [MapGeometry.Segment], near p: Point2, within: Double = 80) -> [Double] {
        walls.compactMap { w in
            let u = w.param(of: p)
            guard u >= 0, u <= w.length, abs(w.offset(of: p)) <= within else { return nil }
            return abs(w.offset(of: p))
        }
    }

    func testReplaceNewWallWinsOverLongOldWall() throws {
        // 20 cm off: the remaining old hall wall joins the new wall's line
        let r = try rescanAgainstOffsetCorridorWall(0.20)
        let inRoom = horizontalWallOffsets(r.walls, near: try r.at(O.P(4, 4)))
        XCTAssertEqual(inRoom.count, 1, "only one hall wall within the rescan: \(inRoom)")
        XCTAssertLessThan(inRoom.first ?? 99, 2, "the hall wall is on the new line, not pulled back to the old one")
        let far = horizontalWallOffsets(r.walls, near: try r.at(O.P(16, 4)))
        XCTAssertEqual(far.count, 1)
        XCTAssertLessThan(far.first ?? 99, 2, "joined old wall moved onto the new line")
    }

    func testReplaceRemovesParallelOldWallOutsideFootprint() throws {
        // 40 cm off (beyond the 30 cm footprint expansion): old walls within the new walls' extent are cut, no parallel pair left; old walls outside stay as they are
        let r = try rescanAgainstOffsetCorridorWall(0.40)
        let inRoom = horizontalWallOffsets(r.walls, near: try r.at(O.P(4, 4)))
        XCTAssertEqual(inRoom.count, 1, "only one hall wall within the rescan: \(inRoom)")
        XCTAssertLessThan(inRoom.first ?? 99, 2)
        let far = horizontalWallOffsets(r.walls, near: try r.at(O.P(16, 4.4)))
        XCTAssertEqual(far.count, 1)
        XCTAssertLessThan(far.first ?? 99, 2, "the old wall of the unrescanned stretch does not move")
    }

    func testGhostCopyOfOldRoomIsDropped() throws {
        let leftJ = try O.build(O.left, O.frameA, frameId: "F1")
        var reg = try ScanRegistry.newMap(mapId: "m", frameId: "F1", scanId: "s1", scanJSON: leftJ, createdMs: 1)
        // Standing in the office, scanned half of the office again (walls jitter 8 cm)
        var ghost = O.Spec()
        ghost.walls = [(O.P(0, 0), O.P(3, 0)), (O.P(0, 0), O.P(0, 4)), (O.P(0, 4), O.P(3, 4))]
        ghost.rooms = [("R1", "room", (0, 0, 3, 4))]
        let gJ = try O.build(ghost, O.frameC, offset: O.P(0.05, -0.08))
        let t = try O.truth(from: gJ, O.frameC, to: leftJ, O.frameA)
        reg = reg.adding(.init(id: "s2", createdMs: 2, inBaseFrame: false, toMap: t, alignment: .geometry), nowMs: 2)
        let res = try MapComposer.compose(registry: reg, scans: ["s1": leftJ, "s2": gJ])
        let root = try O.root(res.json)
        XCTAssertEqual(MapGeometry.units(root).count, 3, "an incomplete copy of an old room must not become a new unit")
        XCTAssertEqual(O.count(root, "MapWall"), 6, "jittered walls merge with the old ones")
    }

    func testOriginShiftWhenGrowingTowardsNegative() throws {
        let leftJ = try O.build(O.left, O.frameA, frameId: "F1")
        let a = try O.align(leftJ)
        // Find which building direction is −x on the left-segment map and add a room there
        let m0 = a.toMap(O.frameA.ar(O.P(0, 0)) * 100)
        func dirX(_ d: Point2) -> Double { a.toMap(O.frameA.ar(d) * 100).x - m0.x }
        let rect: (Double, Double, Double, Double)
        if dirX(O.P(1, 0)) < -50 { rect = (12, 0, 16, 4) } else if dirX(O.P(-1, 0)) < -50 { rect = (-4, 0, 0, 4) }
        else if dirX(O.P(0, 1)) < -50 { rect = (0, 7, 4, 11) } else { rect = (0, -4, 4, 0) }
        let (x0, y0, x1, y1) = rect
        var annex = O.Spec()
        annex.walls = [(O.P(x0, y0), O.P(x1, y0)), (O.P(x1, y0), O.P(x1, y1)), (O.P(x1, y1), O.P(x0, y1)), (O.P(x0, y1), O.P(x0, y0))]
        annex.rooms = [("R1", "room", rect)]
        let anJ = try O.build(annex, O.frameB)
        var reg = try ScanRegistry.newMap(mapId: "m", frameId: "F1", scanId: "s1", scanJSON: leftJ, createdMs: 1)
        let t = try O.truth(from: anJ, O.frameB, to: leftJ, O.frameA)
        reg = reg.adding(.init(id: "s2", createdMs: 2, inBaseFrame: false, toMap: t, alignment: .geometry), nowMs: 2)
        let res = try MapComposer.compose(registry: reg, scans: ["s1": leftJ, "s2": anJ])
        let s = try XCTUnwrap(res.originShift)
        XCTAssertGreaterThan(s.x, 0)
        XCTAssertEqual(s.x.truncatingRemainder(dividingBy: 50), 0)
        XCTAssertEqual(s.y.truncatingRemainder(dividingBy: 50), 0)
        XCTAssertEqual(res.registry.originOffsetCm, [s.x, s.y])
        let root = try O.root(res.json)
        let pts = (root["mapElementList"] as? [[String: Any]] ?? []).flatMap(MapGeometry.extentPoints)
        XCTAssertGreaterThanOrEqual(pts.map(\.x).min()!, 99)
        XCTAssertGreaterThanOrEqual(pts.map(\.y).min()!, 99)
        XCTAssertEqual(root["originOffsetCm"] as? [Double], [s.x, s.y])
        // arAlign follows the shift: the same AR point moves exactly s on the map
        let b = try XCTUnwrap(MapGeometry.arAlign(root))
        let p = Point2(123, -456)
        XCTAssertEqual(b.toMap(p).distance(to: a.toMap(p) + s), 0, accuracy: 1e-6)
        // The canvas grows (never shrinks)
        XCTAssertGreaterThan(MapGeometry.num(root["width"])!, MapGeometry.num(try O.root(leftJ)["width"])!)
    }

    func testConsistencyReportsOffset() throws {
        let f = try twoScans()
        let t = f.reg.scans[1].transform
        let good = try MapComposer.consistency(new: f.rightJ, toMap: t, existing: f.leftJ)
        XCTAssertGreaterThan(good.overlapCm, 800)
        XCTAssertLessThan(good.residualCm, 0.5)
        // Whole thing off by 5 cm (the left-segment map is axis-aligned, so each wall's perpendicular offset is 5 cm)
        let bad = try MapComposer.consistency(new: f.rightJ, toMap: t.translated(by: Point2(5, 5)), existing: f.leftJ)
        XCTAssertEqual(bad.residualCm, 5, accuracy: 0.6)
        // Most of the right segment is outside the left → suggest append; rescan of the office → suggest replace
        XCTAssertEqual(try MapComposer.suggestedMode(new: f.rightJ, toMap: t, existing: f.leftJ), .append)
        let rescan = try O.build(O.officeRescan, O.frameC)
        let t3 = try O.truth(from: rescan, O.frameC, to: f.leftJ, O.frameA)
        XCTAssertEqual(try MapComposer.suggestedMode(new: rescan, toMap: t3, existing: f.leftJ), .replace)
    }

    func testLegacyMapComposesToItself() throws {
        // Old maps (no registry): the current map.json is the reference segment; the composed result has the same elements and units
        let old = try RoomMapBuilder.build(VenueAuthoringTests.input(VenueAuthoringTests.frame0, ordinal: 0, names: ["office": "Meeting room A"]), name: "1F").json
        let reg = try ScanRegistry.legacy(mapId: "room_1", mapJSON: old, sidecar: nil, newFrameId: "NEW", nowMs: 5)
        let res = try MapComposer.compose(registry: reg, scans: ["base": old])
        let a = try O.root(old), b = try O.root(res.json)
        XCTAssertEqual(MapGeometry.units(a), MapGeometry.units(b))
        XCTAssertEqual(O.count(a, "MapWall"), O.count(b, "MapWall"))
        XCTAssertEqual(O.count(a, "MapLabel"), O.count(b, "MapLabel"))
        XCTAssertEqual((a["connectors"] as? [Any])?.count, (b["connectors"] as? [Any])?.count)
        XCTAssertNil(res.originShift)
        XCTAssertEqual(a["width"] as? Double, b["width"] as? Double)
        XCTAssertEqual(a["ordinal"] as? Int, b["ordinal"] as? Int)
        XCTAssertEqual(a["venueId"] as? String, b["venueId"] as? String)
        let ga = try XCTUnwrap(GeoRef(dict: a["geoRef"] as? [String: Any])), gb = try XCTUnwrap(GeoRef(dict: b["geoRef"] as? [String: Any]))
        let p = Point2(500, 300)
        XCTAssertEqual(ga.toLonLat(p).lon, gb.toLonLat(p).lon, accuracy: 1e-9)
        XCTAssertEqual(b["frameId"] as? String, "NEW")
        XCTAssertEqual(try walkableArea(old), try walkableArea(res.json), accuracy: 0.01)
    }
}
