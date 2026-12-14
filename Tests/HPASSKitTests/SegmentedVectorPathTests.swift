import XCTest
@testable import HPASSKit

final class SegmentedVectorPathTests: XCTestCase {
    private typealias Matcher = SegmentedVectorMatcher

    func testRigidProjectionSkipsMissingFieldAndAnchorsEndpoint() throws {
        let samples: [Matcher.Sample] = [
            .init(position: Point2(32, 42), field: SIMD3(2, 4, 6)),
            .init(position: Point2(35, 42), field: nil),
            .init(position: Point2(35, 46), field: SIMD3(-5, 7, -9))
        ]
        let path = try XCTUnwrap(Matcher.Path(samples: samples, split: nil))
        let pose = Matcher.Pose(endpoint: Point2(100, 200), yawDeg: 90, scale: 1.25)

        var projected: [(Point2, SIMD3<Double>)] = []
        XCTAssertTrue(path.project(pose: pose, correction: .zero) { point, field in
            projected.append((point, field))
            return true
        })

        XCTAssertEqual(projected.count, 2)
        let first = try XCTUnwrap(projected.first)
        let last = try XCTUnwrap(projected.last)
        assertPoint(first.0, Point2(105, 196.25))
        assertField(first.1, SIMD3(-4, 2, 6))
        XCTAssertEqual(last.0, pose.endpoint)
        assertField(last.1, SIMD3(-7, -5, -9))
    }

    func testSplitUsesRecentGeometryAndOlderMagneticRotationAtJoint() throws {
        let field = SIMD3<Double>(10, 0, 42)
        let samples: [Matcher.Sample] = [
            .init(position: Point2(-200, 0), field: field),
            .init(position: Point2(0, 0), field: field),
            .init(position: Point2(0, 100), field: field),
            .init(position: Point2(30, 100), field: field)
        ]
        let path = try XCTUnwrap(Matcher.Path(samples: samples, split: 1))
        let pose = Matcher.Pose(endpoint: Point2(800, 900), yawDeg: -10, scale: 1.1)
        let correction = Matcher.Correction(yawDeg: 10, scale: 0.15)

        var projected: [(Point2, SIMD3<Double>)] = []
        XCTAssertTrue(path.project(pose: pose, correction: correction) { point, field in
            projected.append((point, field))
            return true
        })

        XCTAssertEqual(projected.count, 4)
        guard projected.count == 4 else { return }
        let c = cos(Double.pi / 18), s = sin(Double.pi / 18)
        let joint = Point2(800 - 33 * c - 110 * s, 900 + 33 * s - 110 * c)
        assertPoint(projected[0].0, joint + Point2(-250, 0))
        assertPoint(projected[1].0, joint)
        assertPoint(projected[2].0, Point2(800 - 33 * c, 900 + 33 * s))
        XCTAssertEqual(projected[3].0, pose.endpoint)
        assertField(projected[0].1, field)
        assertField(projected[1].1, field)
        assertField(projected[2].1, SIMD3(10 * c, -10 * s, 42))
        assertField(projected[3].1, SIMD3(10 * c, -10 * s, 42))
    }

    func testZeroCorrectionMatchesRigidProjectionAcrossMissingJointField() throws {
        let samples: [Matcher.Sample] = [
            .init(position: Point2(-5, -30), field: SIMD3(2, 4, 6)),
            .init(position: Point2(60, 0), field: nil),
            .init(position: Point2(20, 10), field: SIMD3(-5, 7, -9))
        ]
        let rigid = try XCTUnwrap(Matcher.Path(samples: samples, split: nil))
        let segmented = try XCTUnwrap(Matcher.Path(samples: samples, split: 1))
        let pose = Matcher.Pose(endpoint: Point2(400, -600), yawDeg: 53, scale: 0.9)
        var baseline: [Point2] = []
        var result: [Point2] = []
        XCTAssertTrue(rigid.project(pose: pose, correction: .zero) { point, _ in
            baseline.append(point)
            return true
        })
        XCTAssertTrue(segmented.project(pose: pose, correction: .zero) { point, _ in
            result.append(point)
            return true
        })
        XCTAssertEqual(result.count, baseline.count)
        for (actual, expected) in zip(result, baseline) { assertPoint(actual, expected) }
    }

    func testVisitCanStopProjectionBeforeNextSample() throws {
        let samples = (0..<4).map { Matcher.Sample(position: Point2(Double($0), 0), field: SIMD3(1, 2, 3)) }
        let path = try XCTUnwrap(Matcher.Path(samples: samples, split: 1))
        let pose = Matcher.Pose(endpoint: Point2(3, 0), yawDeg: 0, scale: 1)
        var visited: [Point2] = []
        XCTAssertFalse(path.project(pose: pose, correction: .zero) { point, _ in
            visited.append(point)
            return visited.count < 2
        })
        XCTAssertEqual(visited, [.zero, Point2(1, 0)])
    }

    func testGeometryFollowsMissingFieldTurnsAroundWall() throws {
        let floor = [Point2.zero, Point2(200, 0), Point2(200, 150), Point2(0, 150)]
        let wall = ShelfRect(code: "wall", x: 100, y: 50, width: 20, height: 100, rotation: 0)
        let map = WalkableMap(floor: [floor], obstacles: [wall], widthCm: 200, heightCm: 150,
                              cellCm: 10, marginCm: 0)
        let start = Point2(25, 25)
        let end = Point2(175, 25)
        let samples: [Matcher.Sample] = [
            .init(position: start, field: SIMD3(1, 2, 3)),
            .init(position: Point2(25, 125), field: nil),
            .init(position: Point2(175, 125), field: nil),
            .init(position: end, field: SIMD3(4, 5, 6))
        ]
        let path = try XCTUnwrap(Matcher.Path(samples: samples, split: 1))
        let pose = Matcher.Pose(endpoint: end, yawDeg: 0, scale: 1)
        let seedAcrossWall = Matcher.Pose(endpoint: start, yawDeg: 0, scale: 1)

        XCTAssertFalse(map.wallMotionIsClear(from: start, to: end))
        XCTAssertTrue(path.isGeometryValid(seed: pose, pose: pose, correction: .zero, isWalkable: map.isWalkable,
                                           isSegmentClear: map.wallMotionIsClear(from:to:)))
        XCTAssertFalse(path.isGeometryValid(seed: seedAcrossWall, pose: pose, correction: .zero,
                                            isWalkable: map.isWalkable, isSegmentClear: map.wallMotionIsClear(from:to:)))

        // The endpoints are both clear, but removing the turns cuts through the wall.
        let shortcut = try XCTUnwrap(Matcher.Path(samples: [samples[0], samples[3]], split: nil))
        XCTAssertFalse(shortcut.isGeometryValid(seed: pose, pose: pose, correction: .zero,
                                                isWalkable: map.isWalkable, isSegmentClear: map.wallMotionIsClear(from:to:)))
    }

    func testGeometryStopsAtFirstBlockedPointWithoutField() throws {
        let blocked = Point2(1, 0)
        let samples = (0..<4).map { Matcher.Sample(position: Point2(Double($0), 0), field: nil) }
        let path = try XCTUnwrap(Matcher.Path(samples: samples, split: 1))
        let seed = Matcher.Pose(endpoint: Point2(4, 0), yawDeg: 0, scale: 1)
        let pose = Matcher.Pose(endpoint: Point2(3, 0), yawDeg: 0, scale: 1)
        var visited: [Point2] = []
        var segmentEnds: [Point2] = []
        XCTAssertFalse(path.isGeometryValid(seed: seed, pose: pose, correction: .zero, isWalkable: { point in
            visited.append(point)
            return point != blocked
        }, isSegmentClear: { _, end in
            segmentEnds.append(end)
            return true
        }))
        XCTAssertEqual(visited, [seed.endpoint, pose.endpoint, .zero, blocked])
        XCTAssertEqual(segmentEnds, [pose.endpoint])
    }

    func testRejectsInvalidSamplesAndSplit() {
        let sample = Matcher.Sample(position: .zero, field: nil)
        let samples = Array(repeating: sample, count: 3)
        XCTAssertNil(Matcher.Path(samples: [], split: nil))
        XCTAssertNil(Matcher.Path(samples: Array(repeating: sample, count: Matcher.maxSamples + 1), split: nil))
        XCTAssertNil(Matcher.Path(samples: samples, split: 0))
        XCTAssertNil(Matcher.Path(samples: samples, split: 2))
        XCTAssertNil(Matcher.Path(samples: [.init(position: Point2(.infinity, 0), field: nil)], split: nil))
        XCTAssertNil(Matcher.Path(samples: [.init(position: .zero, field: SIMD3(1, 2, .nan))], split: nil))
    }

    func testRejectsInvalidProjection() throws {
        let samples = Array(repeating: Matcher.Sample(position: .zero, field: SIMD3(1, 2, 3)), count: 3)
        let segmented = try XCTUnwrap(Matcher.Path(samples: samples, split: 1))
        let rigid = try XCTUnwrap(Matcher.Path(samples: samples, split: nil))
        let pose = Matcher.Pose(endpoint: .zero, yawDeg: 0, scale: 1.4)
        let nonzero = Matcher.Correction(yawDeg: 0, scale: 0.15)
        let visit: (Point2, SIMD3<Double>) -> Bool = { _, _ in
            XCTFail("Invalid projection visited a sample")
            return true
        }
        XCTAssertFalse(rigid.project(pose: pose, correction: nonzero, visit: visit))
        XCTAssertFalse(segmented.project(pose: pose, correction: nonzero, visit: visit))
        XCTAssertFalse(segmented.project(pose: pose, correction: .init(yawDeg: 10.1, scale: 0), visit: visit))
        XCTAssertFalse(segmented.project(pose: pose, correction: .init(yawDeg: 0, scale: .nan), visit: visit))
        XCTAssertFalse(segmented.project(pose: .init(endpoint: .zero, yawDeg: .infinity, scale: 1),
                                         correction: .zero, visit: visit))
        let edge = Matcher.Pose(endpoint: .zero, yawDeg: 0, scale: 1.35)
        XCTAssertTrue(segmented.project(pose: edge, correction: nonzero) { _, _ in true })

        let extreme = Double.greatestFiniteMagnitude
        let overflow = try XCTUnwrap(Matcher.Path(samples: [
            .init(position: Point2(extreme, 0), field: SIMD3(1, 2, 3)),
            .init(position: Point2(-extreme, 0), field: SIMD3(1, 2, 3))
        ], split: nil))
        XCTAssertFalse(overflow.project(pose: pose, correction: .zero, visit: visit))
    }

    private func assertPoint(_ actual: Point2, _ expected: Point2, file: StaticString = #filePath, line: UInt = #line) {
        XCTAssertEqual(actual.x, expected.x, accuracy: 1e-9, file: file, line: line)
        XCTAssertEqual(actual.y, expected.y, accuracy: 1e-9, file: file, line: line)
    }

    private func assertField(_ actual: SIMD3<Double>, _ expected: SIMD3<Double>,
                             file: StaticString = #filePath, line: UInt = #line) {
        XCTAssertEqual(actual.x, expected.x, accuracy: 1e-9, file: file, line: line)
        XCTAssertEqual(actual.y, expected.y, accuracy: 1e-9, file: file, line: line)
        XCTAssertEqual(actual.z, expected.z, accuracy: 1e-9, file: file, line: line)
    }
}
