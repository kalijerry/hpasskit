import XCTest
@testable import HPASSKit

final class VectorPathAssociationTests: XCTestCase {
    private typealias Association = VectorPathAssociation
    private typealias Pose = Association.Pose

    private func pose(_ x: Double = 0, _ y: Double = 0, yaw: Double = 0, scale: Double = 1) -> Pose {
        .init(x: x, y: y, yaw: yaw, scale: scale)
    }

    func testAssociationUsesAccumulatedCostAndPreservesProposalOrder() throws {
        let predictions = [pose(20, yaw: 10), pose()]
        let proposals = [pose(500), pose(scale: 1.075)]
        let result = try XCTUnwrap(Association.parents(predictions: predictions, costs: [-2, 0], proposals: proposals) {
            _, _ in true
        })
        XCTAssertEqual(result.count, 2)
        XCTAssertNil(result[0])
        let match = try XCTUnwrap(result[1])
        XCTAssertEqual(match.index, 0)
        XCTAssertEqual(match.cost, -0.99, accuracy: 1e-12)
    }

    func testWallsLeaveTheBestFeasibleParentAndTiesKeepTheEarlierIndex() throws {
        let predictions = [pose(), pose(10), pose(-10)]
        let result = try XCTUnwrap(Association.parents(predictions: predictions, costs: [0, 0, 0], proposals: [pose()]) {
            prediction, proposal in prediction.x != proposal.x
        })
        let match = try XCTUnwrap(result[0])
        XCTAssertEqual(match.index, 1)
        XCTAssertEqual(match.cost, 0.39, accuracy: 1e-12)
    }

    func testInclusiveGatesUseTheShortestCircleAndScaleTolerance() throws {
        let predictions = [pose(yaw: 350)]
        let proposals = [pose(30, 40, yaw: 10, scale: 1.15 + 0.5e-9),
                         pose(30, 40.001, yaw: 10), pose(30, 40, yaw: 10.001),
                         pose(30, 40, yaw: 10, scale: 1.15 + 2e-9)]
        var checks = 0
        let result = try XCTUnwrap(Association.parents(predictions: predictions, costs: [0], proposals: proposals) {
            _, _ in
            checks += 1
            return true
        })
        XCTAssertEqual(result.map { $0?.index }, [0, nil, nil, nil])
        XCTAssertEqual(checks, 1)
    }

    func testMaximumCapacityAndEmptyInputs() throws {
        let points = Array(repeating: pose(), count: 64)
        let proposals = Array(repeating: pose(), count: 15)
        let result = try XCTUnwrap(Association.parents(predictions: points, costs: Array(repeating: 0, count: 64),
                                                       proposals: proposals) { _, _ in true })
        XCTAssertEqual(result.count, 15)
        XCTAssertTrue(result.allSatisfy { $0?.index == 0 })
        let empty = try XCTUnwrap(Association.parents(predictions: [], costs: [], proposals: []) { _, _ in true })
        XCTAssertTrue(empty.isEmpty)
        let unmatched = try XCTUnwrap(Association.parents(predictions: [], costs: [], proposals: [pose()]) { _, _ in true })
        XCTAssertEqual(unmatched.count, 1)
        XCTAssertNil(unmatched[0])
    }

    func testInvalidValuesAndCapacitiesAbstainBeforeGeometry() {
        func allows(_: Pose, _: Pose) -> Bool {
            XCTFail("Geometry should only receive valid feasible poses")
            return true
        }
        let invalid = [pose(.nan), pose(0, .infinity), pose(yaw: -.infinity), pose(scale: .nan),
                       pose(scale: 0.499), pose(scale: 1.501)]
        for value in invalid {
            XCTAssertNil(Association.parents(predictions: [value], costs: [0], proposals: [pose()], allows: allows))
            XCTAssertNil(Association.parents(predictions: [pose()], costs: [0], proposals: [value], allows: allows))
        }
        for cost in [Double.nan, .infinity, -.infinity] {
            XCTAssertNil(Association.parents(predictions: [pose()], costs: [cost], proposals: [pose()], allows: allows))
        }
        XCTAssertNil(Association.parents(predictions: [], costs: [0], proposals: [pose()], allows: allows))
        XCTAssertNil(Association.parents(predictions: Array(repeating: pose(), count: 65),
                                         costs: Array(repeating: 0, count: 65), proposals: [pose()], allows: allows))
        XCTAssertNil(Association.parents(predictions: [pose()], costs: [0],
                                         proposals: Array(repeating: pose(), count: 16), allows: allows))
    }

    func testHugeFiniteAnglesAndCoordinatesAreSafe() throws {
        let huge = Double.greatestFiniteMagnitude
        let reduced = huge.remainder(dividingBy: 360)
        let result = try XCTUnwrap(Association.parents(predictions: [pose(yaw: huge), pose(huge, yaw: huge)],
                                                       costs: [1, -1], proposals: [pose(yaw: reduced), pose(-huge)]) {
            _, _ in true
        })
        XCTAssertEqual(result.map { $0?.index }, [0, nil])
        let full = try XCTUnwrap(Association.advance(pose: pose(yaw: huge), dx: 10, dy: -20))
        let wrapped = try XCTUnwrap(Association.advance(pose: pose(yaw: reduced), dx: 10, dy: -20))
        XCTAssertEqual(full.x, wrapped.x, accuracy: 1e-12)
        XCTAssertEqual(full.y, wrapped.y, accuracy: 1e-12)
        XCTAssertEqual(full.yaw, huge)
        let cancelled = try XCTUnwrap(Association.advance(pose: pose(-huge, scale: 1.5), dx: huge, dy: 0))
        XCTAssertEqual(cancelled.x / huge, 0.5, accuracy: 1e-12)
        XCTAssertNil(Association.advance(pose: pose(huge), dx: huge, dy: 0))
    }

    func testAdvanceRotatesAndScalesOneStep() throws {
        let next = try XCTUnwrap(Association.advance(pose: pose(100, 200, yaw: 90, scale: 1.25), dx: 10, dy: 4))
        XCTAssertEqual(next.x, 95, accuracy: 1e-12)
        XCTAssertEqual(next.y, 212.5, accuracy: 1e-12)
        XCTAssertEqual(next.yaw, 90)
        XCTAssertEqual(next.scale, 1.25)
        XCTAssertNil(Association.advance(pose: pose(scale: 0.49), dx: 0, dy: 0))
        XCTAssertNil(Association.advance(pose: pose(), dx: .nan, dy: 0))
        XCTAssertNil(Association.advance(pose: pose(), dx: 0, dy: .infinity))
    }
}
