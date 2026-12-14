import Foundation
import XCTest
@testable import HPASSKit

/// Synthetic office building (metres, +x east, +y south, origin at the north-west corner), for multi-segment scans:
///
///     office (0,0)-(8,4)   wc (8,0)-(12,4)   meeting (12,0)-(20,4)   hall (0,4)-(20,7)
///
/// Walls: north (0,0)-(20,0), south (0,7)-(20,7), west, east, hall north wall (0,4)-(20,4), partitions x=8 and x=12 (0..4) → 7 walls in one scan;
/// doors: office x 3..4, wc x 9.5..10.5, meeting x 15.5..16.5 (all at y = 4); desks: office (3,1.5), meeting (16,2).
///
/// Left segment = office + wc + hall 0..12; right segment = meeting + hall 8..20 (overlaps the left in hall 8..12, including the wc door and partition x=12).
enum SyntheticOffice {
    typealias Frame = VenueAuthoringTests.ARFrame

    struct Spec {
        var walls: [(Point2, Point2)] = []
        var doors: [(Point2, Point2)] = []
        var tables: [(Point2, Double, Double)] = []
        var rooms: [(id: String, cat: String, rect: (Double, Double, Double, Double))] = []
    }

    static func P(_ x: Double, _ y: Double) -> Point2 { Point2(x, y) }

    static let full = Spec(
        walls: [(P(0, 0), P(20, 0)), (P(0, 7), P(20, 7)), (P(0, 0), P(0, 7)), (P(20, 0), P(20, 7)),
                (P(0, 4), P(20, 4)), (P(8, 0), P(8, 4)), (P(12, 0), P(12, 4))],
        doors: [(P(3, 4), P(4, 4)), (P(9.5, 4), P(10.5, 4)), (P(15.5, 4), P(16.5, 4))],
        tables: [(P(3, 1.5), 2, 1), (P(16, 2), 2, 1)],
        rooms: [("office", "room", (0, 0, 8, 4)), ("wc", "restroom", (8, 0, 12, 4)),
                ("meeting", "room", (12, 0, 20, 4)), ("hall", "walkway", (0, 4, 20, 7))])

    static let left = Spec(
        walls: [(P(0, 0), P(12, 0)), (P(0, 7), P(12, 7)), (P(0, 0), P(0, 7)), (P(0, 4), P(12, 4)),
                (P(8, 0), P(8, 4)), (P(12, 0), P(12, 4))],
        doors: [(P(3, 4), P(4, 4)), (P(9.5, 4), P(10.5, 4))],
        tables: [(P(3, 1.5), 2, 1)],
        rooms: [("office", "room", (0, 0, 8, 4)), ("wc", "restroom", (8, 0, 12, 4)), ("hallL", "walkway", (0, 4, 12, 7))])

    static let right = Spec(
        walls: [(P(12, 0), P(20, 0)), (P(8, 7), P(20, 7)), (P(20, 0), P(20, 7)), (P(8, 4), P(20, 4)), (P(12, 0), P(12, 4))],
        doors: [(P(9.5, 4), P(10.5, 4)), (P(15.5, 4), P(16.5, 4))],
        tables: [(P(16, 2), 2, 1)],
        rooms: [("meeting", "room", (12, 0, 20, 4)), ("hallR", "walkway", (8, 4, 20, 7))])

    /// Rescan of the office (walls all off by 8 cm, imitating the difference between two scans)
    static let officeRescan = Spec(
        walls: [(P(0, 0), P(8, 0)), (P(0, 0), P(0, 4)), (P(0, 4), P(8, 4)), (P(8, 0), P(8, 4))],
        doors: [(P(3, 4), P(4, 4))],
        tables: [(P(3, 1.5), 2, 1)],
        rooms: [("R1", "room", (0, 0, 8, 4))])

    static let frameA = Frame(beta: 70, origin: P(5, 5))
    static let frameB = Frame(beta: -130, origin: P(12, 2))
    static let frameC = Frame(beta: 15, origin: P(2, 2))

    static func input(_ s: Spec, _ f: Frame, offset: Point2 = .zero) -> RoomMapBuilder.Input {
        var inp = RoomMapBuilder.Input()
        func item(_ cat: String, _ a: Point2, _ b: Point2, _ h: Double) -> RoomMapBuilder.Item {
            let a = a + offset, b = b + offset
            return .init(category: cat, center: f.ar((a + b) * 0.5), width: a.distance(to: b), depth: 0, height: h, yaw: f.yaw(b - a))
        }
        inp.walls = s.walls.map { item("wall", $0.0, $0.1, 2.8) }
        inp.doors = s.doors.map { item("door", $0.0, $0.1, 2.1) }
        inp.objects = s.tables.map { .init(category: "table", center: f.ar($0.0 + offset), width: $0.1, depth: $0.2, height: 0.75, yaw: f.yaw(P(1, 0))) }
        inp.rooms = s.rooms.map { r in
            let (x0, y0, x1, y1) = r.rect
            return RoomMapBuilder.Room(id: r.id, floor: [P(x0, y0), P(x1, y0), P(x1, y1), P(x0, y1)].map { f.ar($0 + offset) }, category: r.cat)
        }
        return inp
    }

    static func build(_ s: Spec, _ f: Frame, offset: Point2 = .zero, frameId: String? = nil) throws -> Data {
        try RoomMapBuilder.build(input(s, f, offset: offset), name: "Office", frameId: frameId).json
    }

    static func align(_ json: Data) throws -> MapARTransform {
        try XCTUnwrap(MapGeometry.arAlign(try MapGeometry.root(json)))
    }

    /// Building point → map coordinates of a segment
    static func scanPoint(_ json: Data, _ f: Frame, _ w: Point2) throws -> Point2 {
        try align(json).toMap(f.ar(w) * 100)
    }

    /// Truth: segment (json, f) coordinates → segment (toJSON, toF) coordinates
    static func truth(from json: Data, _ f: Frame, to toJSON: Data, _ toF: Frame) throws -> MapARTransform {
        let a = P(0, 0), b = P(20, 7)
        return try XCTUnwrap(RigidAlign2D.twoPoints(targetA: try scanPoint(toJSON, toF, a), targetB: try scanPoint(toJSON, toF, b),
                                                    sourceA: try scanPoint(json, f, a), sourceB: try scanPoint(json, f, b))).transform
    }

    static func root(_ d: Data) throws -> [String: Any] { try MapGeometry.root(d) }

    static func count(_ root: [String: Any], _ type: String) -> Int {
        (root["mapElementList"] as? [[String: Any]] ?? []).filter { ($0["shapeType"] as? String) == type }.count
    }
}
