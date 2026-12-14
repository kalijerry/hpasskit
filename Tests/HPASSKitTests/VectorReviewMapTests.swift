import Foundation
import XCTest
@testable import HPASSKit

final class VectorReviewMapTests: XCTestCase {
    private struct Fixture: Encodable {
        var nodes: [[Double]] = Array(repeating: [1, 2, 3], count: 12)
        var patches = Array(repeating: true, count: 6)
        var units: [[[Double]]] = [[[0, 0], [50, 0], [50, 37.5], [0, 37.5]]]
        var blocked: [[[Double]]] = []
        var walls: [[Double]] = []
        var doors: [[Double]] = []
        var obstacles: [[Double]] = []
    }

    private func decode(_ fixture: Fixture) throws -> VectorReviewMap {
        try JSONDecoder().decode(VectorReviewMap.self, from: JSONEncoder().encode(fixture))
    }

    private func make(_ fixture: Fixture) throws -> (WalkableMap, SegmentedVectorField) {
        try decode(fixture).make(widthCm: 50, heightCm: 37.5)
    }

    func testNodesAndPatchesPreserveRowMajorOrderAndAxes() throws {
        var fixture = Fixture()
        fixture.nodes = (0..<12).map { index in
            let value = Double(index)
            return [value, 100 + 2 * value, -30 - 3 * value]
        }
        fixture.patches = [true, false, false, false, true, false]
        let (_, field) = try make(fixture)
        XCTAssertEqual(field.sample(Point2(12.5, 12.5)), SIMD3(2.5, 105, -37.5))
        XCTAssertEqual(field.sample(Point2(25, 25)), SIMD3(7.5, 115, -52.5))
        XCTAssertNil(field.sample(Point2(25, 12.5)))

        fixture.patches = Array(repeating: false, count: 6)
        let (_, uncovered) = try make(fixture)
        XCTAssertNil(uncovered.sample(Point2(12.5, 12.5)))
    }

    func testGeometryUsesWallsDoorsAndBothObstacleTypes() throws {
        var fixture = Fixture()
        fixture.nodes = Array(repeating: [1, 2, 3], count: 24 * 20)
        fixture.patches = Array(repeating: true, count: 23 * 19)
        fixture.units = [[[0, 0], [150, 0], [150, 250], [0, 250]],
                         [[150, 0], [300, 0], [300, 250], [150, 250]]]
        fixture.walls = [[150, 125, 250, 0, 90]]
        fixture.doors = [[150, 125, 75, 0, 90]]
        fixture.obstacles = [[237.5, 187.5, 20, 30, 0]]
        fixture.blocked = [[[25, 150], [75, 150], [75, 225], [25, 225]]]
        let (map, _) = try decode(fixture).make(widthCm: 300, heightCm: 250)
        XCTAssertEqual(map.rooms?.rooms.map(\.id), ["0", "1"])
        XCTAssertTrue(map.rooms?.rooms.allSatisfy { $0.name == nil } == true)
        XCTAssertEqual(map.rooms?.doorRooms.first, [0, 1])
        XCTAssertTrue(map.isSegmentClear(from: Point2(87.5, 125), to: Point2(212.5, 125)))
        XCTAssertFalse(map.isSegmentClear(from: Point2(87.5, 37.5), to: Point2(212.5, 37.5)))
        XCTAssertFalse(map.isWalkable(Point2(237.5, 187.5)))
        XCTAssertFalse(map.isWalkable(Point2(37.5, 187.5)))
        XCTAssertTrue(map.isWalkable(Point2(87.5, 187.5)))
    }

    func testDecodedMapKeepsBlockedStripBetweenCellCenters() throws {
        var fixture = Fixture()
        fixture.blocked = [[[23, 0], [27, 0], [27, 37.5], [23, 37.5]]]
        let (map, _) = try make(fixture)
        let a = Point2(12.5, 12.5), b = Point2(37.5, 12.5)
        XCTAssertTrue(map.wallMotionIsClear(from: a, to: b))
        XCTAssertFalse(map.vectorMotionIsClear(from: a, to: b))
    }

    func testForwardAuditRequiresAnExplicitModeAndAReviewMap() throws {
        let map = try JSONSerialization.jsonObject(with: JSONEncoder().encode(Fixture()))
        let tick: [String: Any] = ["t": 100, "p": [0, 0], "count": 0, "imu": []]
        var payload: [String: Any] = ["width": 50, "height": 37.5, "surveys": [], "ticks": [tick], "review": map]
        func input() throws -> Data { try JSONSerialization.data(withJSONObject: payload) }
        XCTAssertThrowsError(try VectorRetrievalAudit.evaluate(input(), forward: true))
        payload["bridgeMagneticGap"] = false
        XCTAssertThrowsError(try VectorRetrievalAudit.evaluate(input()))
        let data = try VectorRetrievalAudit.evaluate(input(), forward: true)
        let result = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
        XCTAssertEqual(result["stages"] as? [String: Int], ["short_pdr": 1])
        XCTAssertEqual(result["opened"] as? Int, 0)
        XCTAssertEqual(result["ticks"] as? [[String: Int]], [["t": 100]])
        payload.removeValue(forKey: "review")
        XCTAssertThrowsError(try VectorRetrievalAudit.evaluate(input(), forward: true))
    }

    func testAssociationRequiresMatchingGeometryAndTwoTrackedReviews() throws {
        func map(_ fixture: Fixture) throws -> Any {
            try JSONSerialization.jsonObject(with: JSONEncoder().encode(fixture))
        }
        let imu: [String: Any] = ["t": 100, "up": [0, 0, 9.81], "gyro": [0, 0, 0],
                                  "mag": [30, 0, 40], "rawMs": 100, "raw": [600, 0, 40]]
        let tick: [String: Any] = ["t": 100, "p": [0, 0], "count": 0, "imu": [imu]]
        var system = Fixture()
        system.nodes[1] = [30, 0, 40]
        var payload: [String: Any] = [
            "width": 50, "height": 37.5, "surveys": [], "ticks": [tick], "review": try map(Fixture()),
            "bridgeMagneticGap": true, "stabilizeBias": true, "trackForecasts": true,
            "association": ["surveys": [], "review": try map(system)]
        ]
        func evaluate() throws -> [String: Any] {
            let input = try JSONSerialization.data(withJSONObject: payload)
            let output = try VectorRetrievalAudit.evaluate(input, forward: true)
            return try XCTUnwrap(JSONSerialization.jsonObject(with: output) as? [String: Any])
        }
        let response = try evaluate()
        XCTAssertEqual(response["acceptedPairs"] as? Int, 1)
        let report = try XCTUnwrap(response["result"] as? [String: Any])
        XCTAssertEqual((report["selections"] as? [NSNull])?.count, 1)
        XCTAssertEqual((report["currentSelections"] as? [NSNull])?.count, 1)
        XCTAssertEqual((report["continuationSelections"] as? [NSNull])?.count, 1)
        XCTAssertEqual(report["projections"] as? [String: [Bool]], ["system": [false], "corrected": [false]])
        for key in ["system", "corrected"] {
            let row = try XCTUnwrap(report[key] as? [String: Any])
            XCTAssertEqual(row["tracking"] as? Bool, true)
            XCTAssertEqual(row["ticks"] as? [[String: Int]], [["t": 100]])
        }
        for key in ["trackForecasts", "stabilizeBias"] {
            payload[key] = false
            XCTAssertThrowsError(try evaluate())
            payload[key] = true
        }
        system.walls = [[25, 18, 20, 0, 90]]
        payload["association"] = ["surveys": [], "review": try map(system)]
        XCTAssertThrowsError(try evaluate())
    }

    func testRequiresExactlyTheAnonymousMapKeys() throws {
        let data = try JSONEncoder().encode(Fixture())
        var object = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
        object["name"] = "synthetic"
        XCTAssertThrowsError(try JSONDecoder().decode(VectorReviewMap.self, from: JSONSerialization.data(withJSONObject: object)))
        object.removeValue(forKey: "walls")
        XCTAssertThrowsError(try JSONDecoder().decode(VectorReviewMap.self, from: JSONSerialization.data(withJSONObject: object)))
        object.removeValue(forKey: "name")
        XCTAssertThrowsError(try JSONDecoder().decode(VectorReviewMap.self, from: JSONSerialization.data(withJSONObject: object)))
    }

    func testRejectsInvalidDimensionsMagneticValuesAndShape() throws {
        let decoded = try decode(Fixture())
        for width in [Double.nan, .infinity, 0, 12.5, 10_000_001] {
            XCTAssertThrowsError(try decoded.make(widthCm: width, heightCm: 37.5))
        }
        XCTAssertThrowsError(try decoded.make(widthCm: 10_000, heightCm: 1_001))

        var fixture = Fixture()
        fixture.nodes[0] = [1, 2, 1e141]
        XCTAssertThrowsError(try make(fixture))
        fixture.nodes[0] = [1, 2, 3, 4]
        XCTAssertThrowsError(try make(fixture))
        fixture.nodes[0] = [1, 2, 3]
        fixture.nodes.removeLast()
        XCTAssertThrowsError(try make(fixture))
        fixture = Fixture()
        fixture.patches.removeLast()
        XCTAssertThrowsError(try make(fixture))
    }

    func testRejectsInvalidGeometryAndEmptyRaster() throws {
        var fixture = Fixture()
        fixture.units = []
        XCTAssertThrowsError(try make(fixture))
        fixture.units = [[[0, 0], [1, 0], [0, 1]]]
        XCTAssertThrowsError(try make(fixture))
        fixture = Fixture()
        fixture.blocked = [[[0, 0], [51, 0], [30, 30]]]
        XCTAssertThrowsError(try make(fixture))
        fixture.blocked = [[[0, 0], [10, 10], [20, 20]]]
        XCTAssertThrowsError(try make(fixture))

        fixture = Fixture()
        let invalidWalls: [[Double]] = [[51, 20, 10, 0, 0], [20, 20, 0, 0, 0], [20, 20, 63, 0, 0],
                                        [20, 20, 10, -1, 0], [20, 20, 10, 63, 0], [20, 20, 10, 0, 361]]
        for wall in invalidWalls {
            fixture.walls = [wall]
            XCTAssertThrowsError(try make(fixture))
        }
        fixture = Fixture()
        fixture.obstacles = [[20, 20, 10, 0, 0]]
        XCTAssertThrowsError(try make(fixture))
    }

    func testRejectsExcessGeometryAcrossGroupsDuringDecoding() {
        var fixture = Fixture()
        fixture.blocked = Array(repeating: [[0, 0], [1, 0], [0, 1]], count: 256)
        XCTAssertThrowsError(try decode(fixture))
        fixture.blocked = [Array(repeating: [0, 0], count: 4_093)]
        XCTAssertThrowsError(try decode(fixture))
        fixture.blocked = []
        fixture.walls = Array(repeating: [20, 20, 10, 0, 0], count: 1_024)
        fixture.doors = [[20, 20, 10, 0, 0]]
        XCTAssertThrowsError(try decode(fixture))
    }
}
