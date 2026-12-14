import XCTest
@testable import HPASSKit

/// Room maps have no corridors: the test session's reference track = its own ARKit + start-anchor alignment (no corridor snapping, no tag correction),
/// and the walkable area is the floor polygon. Walk a synthetic room through build + evaluation to make sure the whole path works.
final class RoomEvaluateTests: XCTestCase {
    func testRoomMapEvaluatesWithoutCorridors() throws {
        let (rep, map) = try SyntheticRoom.run()
        XCTAssertTrue(map.crosses.isEmpty)
        XCTAssertNotNil(SessionEvaluator.walkable(map))
        XCTAssertGreaterThan(rep.refPoints, 20)
        XCTAssertGreaterThan(rep.points, 0)
        XCTAssertGreaterThan(rep.inMapShare ?? 0, 0.5)
        XCTAssertNotNil(rep.medianCm)
    }
}
