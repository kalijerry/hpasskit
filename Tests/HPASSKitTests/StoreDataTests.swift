import XCTest
@testable import HPASSKit

final class StoreDataTests: XCTestCase {

    private let inner: [String: Any] = [
        "width": 1000, "height": 500, "floorId": 7,
        "mapElementList": [
            ["shapeType": "MapShelf", "code": "S-1", "x": 100, "y": 100, "width": 200, "height": 40, "rotation": 90],
            ["shapeType": "MapCross", "code": "C-1", "points": [0, 50, 900, 50], "lineWidth": 140],
        ],
    ]

    /// The server's common envelope { code, message, success, data: {...} }.
    func testMapInsideServerEnvelope() throws {
        let envelope: [String: Any] = ["code": "200", "message": "success", "success": true, "data": inner]
        let map = try StoreDataLoader.loadMap(JSONSerialization.data(withJSONObject: envelope))
        XCTAssertEqual(map.width, 1000)
        XCTAssertEqual(map.shelves.count, 1)
        XCTAssertEqual(map.crosses.count, 1)
        XCTAssertEqual(map.floorId, 7)
    }

    /// The data field is itself another layer of JSON string.
    func testMapEnvelopeWithStringData() throws {
        let innerText = String(data: try JSONSerialization.data(withJSONObject: inner), encoding: .utf8)!
        let envelope: [String: Any] = ["code": "200", "success": true, "data": innerText]
        let map = try StoreDataLoader.loadMap(JSONSerialization.data(withJSONObject: envelope))
        XCTAssertEqual(map.shelves.count, 1)
    }

    /// Plain maps without an envelope are unaffected; a map's own data field (without success/code/message) is not unwrapped by mistake.
    func testPlainMapStillWorks() throws {
        var plain = inner
        plain["data"] = ["unrelated": 1]
        let map = try StoreDataLoader.loadMap(JSONSerialization.data(withJSONObject: plain))
        XCTAssertEqual(map.width, 1000)
        XCTAssertEqual(map.crosses.count, 1)
    }

    /// A shelf's (x, y) is the top-left corner and it rotates about it: a 90° shelf grows downward, not centred on (x, y).
    func testShelfAnchorIsTopLeftRotatedAboutCorner() throws {
        let map = try StoreDataLoader.loadMap(JSONSerialization.data(withJSONObject: inner))
        let s = try XCTUnwrap(map.shelves.first)
        // Width 200, height 40, rotated 90°: u = (0, 1), v = (−1, 0); centre = (100, 100) + u·100 + v·20 = (80, 200)
        XCTAssertEqual(s.x, 80, accuracy: 1e-6)
        XCTAssertEqual(s.y, 200, accuracy: 1e-6)
        XCTAssertEqual(s.rotation, 90)
        let legacy = try StoreDataLoader.loadMap(JSONSerialization.data(withJSONObject: inner), rectAnchor: .center)
        XCTAssertEqual(legacy.shelves[0].x, 100, accuracy: 1e-6)
    }

    /// Circles and waypoints are centres and must not be shifted as top-left corners; counters and blocks use the top-left corner.
    func testOtherElementsAnchors() throws {
        var m = inner
        m["mapElementList"] = [
            ["shapeType": "Circle", "x": 500, "y": 500, "width": 120, "height": 120, "rotation": 0],
            ["shapeType": "MapTableFeature", "x": 300, "y": 300, "width": 100, "height": 20, "rotation": 0],
        ]
        let map = try StoreDataLoader.loadMap(JSONSerialization.data(withJSONObject: m))
        let circle = try XCTUnwrap(map.others.first { $0.shapeType == "Circle" })
        let table = try XCTUnwrap(map.others.first { $0.shapeType == "MapTableFeature" })
        XCTAssertEqual(circle.x, 500, accuracy: 1e-6)
        XCTAssertEqual(table.x, 350, accuracy: 1e-6)
        XCTAssertEqual(table.y, 310, accuracy: 1e-6)
    }
}

final class ShelfClassifierTests: XCTestCase {
    func testKinds() {
        for c in ["Shelf-001-08", "Shelf-085-02", "Shelf-010-3", "Shelf-100-1", "Shelf-26-14", "Shelf-73-08"] {
            XCTAssertEqual(ShelfClassifier.kind(code: c), .standard, c)
        }
        for c in ["Virtual-Shelf-4-19682-1", "virtual-Shelf-4-1", "VirtualShelf-3-2", "Virtual-TableFeature-1-2"] {
            XCTAssertEqual(ShelfClassifier.kind(code: c), .virtual, c)
        }
        for c in ["Shelf-107-3-1", "Shelf-401-02", "Shelf-403-04A", "Shelf-4-1284", "Shelf-101-1", "Shelf-", "Foo-001-1", ""] {
            XCTAssertEqual(ShelfClassifier.kind(code: c), .other, c)
        }
    }

    func testPhysicalShelvesOnlyStandard() {
        let map = StoreMap(width: 100, height: 100, shelves: [
            ShelfRect(code: "Shelf-001-1", x: 0, y: 0, width: 10, height: 10, rotation: 0),
            ShelfRect(code: "Virtual-Shelf-4-1-1", x: 0, y: 0, width: 10, height: 10, rotation: 0),
            ShelfRect(code: "Shelf-107-3-1", x: 0, y: 0, width: 10, height: 10, rotation: 0),
        ], crosses: [])
        XCTAssertEqual(map.physicalShelves.count, 1)
        XCTAssertEqual(map.physicalShelves[0].code, "Shelf-001-1")
    }

    func testShelfOffsetMovesShelvesOnly() {
        let map = StoreMap(width: 1000, height: 1000, shelves: [
            ShelfRect(code: "Shelf-001-1", x: 100, y: 200, width: 120, height: 60, rotation: 30)
        ], crosses: [CrossSegment(code: "C", a: Point2(0, 0), b: Point2(0, 500), lineWidth: 150)])
        let m = map.withShelfOffset(Point2(-100, 20))
        XCTAssertEqual(m.shelves[0].x, 0)
        XCTAssertEqual(m.shelves[0].y, 220)
        XCTAssertEqual(m.shelves[0].rotation, 30)
        XCTAssertEqual(m.crosses, map.crosses)
    }
}
