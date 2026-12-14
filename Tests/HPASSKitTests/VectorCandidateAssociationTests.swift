import XCTest
@testable import HPASSKit

final class VectorCandidateAssociationTests: XCTestCase {
    private typealias Association = VectorCandidateAssociation
    private typealias Lane = VectorCandidateAssociation.Lane
    private typealias Pose = VectorCandidateAssociation.Pose

    private static func makeMap(walls: [MapRect] = []) -> WalkableMap {
        let room = MapUnit(id: "room", polygon: [
            .zero, Point2(1_000, 0), Point2(1_000, 1_000), Point2(0, 1_000)
        ])
        var map = WalkableMap(units: [room], doors: [], walls: [], obstacles: [],
                              widthCm: 1_000, heightCm: 1_000)
        map.vectorMotionGeometry = .init(walls: walls, doors: [], obstacles: [], obstaclePolygons: [])
        return map
    }

    private let open = VectorCandidateAssociationTests.makeMap()
    private let wall = VectorCandidateAssociationTests.makeMap(walls: [
        MapRect(center: Point2(250, 200), width: 60, thickness: 0, rotationDeg: 90)
    ])

    private func pose(_ x: Double, _ y: Double = 500, yaw: Double = 0, scale: Double = 1) -> Pose {
        .init(endpoint: Point2(x, y), yawDeg: yaw, scale: scale)
    }

    private func lane(_ t: Int64, _ p: Point2 = .zero, tracked: Pose? = nil, proposal: Pose? = nil,
                      veto: Bool = false, magnetic: Bool = true, sampleTime: Int64? = nil,
                      segment: Int = 0, reset: Bool = false) -> Lane {
        let fresh: [LocalVectorSample] = magnetic ? [
            .init(tMs: sampleTime ?? t, field: SIMD3(12, 8, 40), segment: segment)
        ] : []
        let tick = VectorSequenceStream.Tick(
            tMs: t, position: p, query: .init(samples: [], coverage: 0, distanceCm: 0, reason: .shortPDR),
            fresh: fresh, hasFreshEndpoint: magnetic, didReset: reset
        )
        return .init(tick: tick, tracked: tracked, proposal: proposal, veto: veto)
    }

    private func assertSelection(_ actual: Association.Selection?, _ source: Association.Source,
                                 _ expected: Pose, file: StaticString = #filePath, line: UInt = #line) {
        XCTAssertEqual(actual?.source.rawValue, source.rawValue, file: file, line: line)
        XCTAssertEqual(actual?.pose, expected, file: file, line: line)
    }

    func testSystemPriorityAndIndependenceFromCorrectedVetoOrGap() {
        var a = Association()
        let p = Point2(50, 0), q = Point2(100, 0)
        assertSelection(a.update(system: lane(1_000, tracked: pose(500)),
                                 corrected: lane(1_000, tracked: pose(510)), count: 1, map: open),
                        .system, pose(500))
        assertSelection(a.update(system: lane(1_500, p, tracked: pose(550)),
                                 corrected: lane(1_500, p, veto: true), count: 2, map: open),
                        .system, pose(550))
        assertSelection(a.update(system: lane(2_000, q, tracked: pose(600)),
                                 corrected: lane(2_000, q, magnetic: false, reset: true), count: 3, map: open),
                        .system, pose(600))
    }

    func testConflictingPublicationsRetractAndClearSystemEvidence() {
        var a = Association()
        let p = Point2(50, 0), q = Point2(100, 0)
        assertSelection(a.update(system: lane(1_000, tracked: pose(500)),
                                 corrected: lane(1_000), count: 1, map: open), .system, pose(500))
        XCTAssertNil(a.update(system: lane(1_500, p, tracked: pose(550)),
                              corrected: lane(1_500, p, tracked: pose(700)), count: 2, map: open))
        XCTAssertNil(a.update(system: lane(2_000, q, proposal: pose(600)),
                              corrected: lane(2_000, q, tracked: pose(600)), count: 3, map: open))
    }

    func testCorrectedPublicationRequiresEarlierSystemEvidenceAndOwnTrackedPose() {
        let p = Point2(50, 0)
        var sameFrame = Association()
        XCTAssertNil(sameFrame.update(system: lane(1_000, proposal: pose(500)),
                                      corrected: lane(1_000, tracked: pose(500)), count: 1, map: open))
        let unconfirmed = sameFrame
        assertSelection(sameFrame.update(system: lane(1_500, p),
                                         corrected: lane(1_500, p, tracked: pose(550)), count: 2, map: open),
                        .corrected, pose(550))
        var proposalOnly = unconfirmed
        XCTAssertNil(proposalOnly.update(system: lane(1_500, p),
                                         corrected: lane(1_500, p, proposal: pose(550)), count: 2, map: open))
        var contradictory = unconfirmed
        XCTAssertNil(contradictory.update(system: lane(1_500, p, proposal: pose(700)),
                                          corrected: lane(1_500, p, tracked: pose(550)), count: 2, map: open))
    }

    func testConcurrentProposalRequiresFreshConfirmationAndCannotBypassConflict() {
        let system = lane(1_000, proposal: pose(500))
        let verified = lane(1_000, tracked: pose(515))
        var fresh = Association(allowCurrentProposal: true)
        var stale = fresh, conflict = fresh, missing = fresh
        assertSelection(fresh.update(system: system, corrected: verified, count: 2, map: open),
                        .corrected, pose(515))
        var coast = verified
        coast.isProjection = true
        XCTAssertNil(stale.update(system: system, corrected: coast, count: 2, map: open))
        XCTAssertNil(conflict.update(system: system, corrected: lane(1_000, tracked: pose(700)),
                                     count: 2, map: open))
        XCTAssertNil(missing.update(system: lane(1_000), corrected: verified, count: 2, map: open))
    }

    func testConcurrentProposalConflictingWithLiveSystemEvidenceCannotSeedAHandoff() {
        let p = Point2(50, 0), q = Point2(100, 0)
        for allowCurrentProposal in [false, true] {
            var a = Association(allowCurrentProposal: allowCurrentProposal)
            XCTAssertNil(a.update(system: lane(1_000, proposal: pose(500)), corrected: lane(1_000),
                                  count: 1, map: open))
            XCTAssertNil(a.update(system: lane(1_500, p, proposal: pose(800)),
                                  corrected: lane(1_500, p, tracked: pose(800)), count: 2, map: open))
            XCTAssertNil(a.update(system: lane(2_000, q), corrected: lane(2_000, q, tracked: pose(850)),
                                  count: 3, map: open))
        }
    }

    func testEarlierSystemEvidenceRequiresNewStepAndAtLeastThirtyFiveCentimeters() {
        for (count, distance) in [(1, 50.0), (2, 34.0), (2, 35.0)] {
            var a = Association()
            XCTAssertNil(a.update(system: lane(1_000, proposal: pose(500)),
                                  corrected: lane(1_000), count: 1, map: open))
            let p = Point2(distance, 0), track = pose(500 + distance)
            let selected = a.update(system: lane(1_500, p),
                                    corrected: lane(1_500, p, tracked: track), count: count, map: open)
            if count == 2 && distance == 35 {
                assertSelection(selected, .corrected, track)
            } else {
                XCTAssertNil(selected, "count \(count), displacement \(distance)")
            }
        }
    }

    func testCorrectedContinuationCannotRefreshSystemTimeOrTravelBudget() {
        for (time, position) in [(Int64(3_001), Point2(120, 0)), (2_500, Point2(60, 0))] {
            var a = Association()
            assertSelection(a.update(system: lane(1_000, tracked: pose(500)),
                                     corrected: lane(1_000), count: 1, map: open), .system, pose(500))
            for (t, x, count) in [(Int64(1_500), 80.0, 2), (2_000, 140.0, 3)] {
                let p = Point2(x, 0), track = pose(500 + x)
                assertSelection(a.update(system: lane(t, p), corrected: lane(t, p, tracked: track),
                                         count: count, map: open), .corrected, track)
            }
            // The second case travels 80 + 60 + 80 cm, even though the final displacement is only 60 cm.
            XCTAssertNil(a.update(system: lane(time, position),
                                  corrected: lane(time, position, tracked: pose(500 + position.x)),
                                  count: 4, map: open))
        }
    }

    func testProjectedSystemTrackDoesNotRenewReference() {
        var a = Association()
        let p = Point2(50, 0), q = Point2(100, 0)
        assertSelection(a.update(system: lane(1_000, tracked: pose(500)), corrected: lane(1_000),
                                 count: 1, map: open), .system, pose(500))
        var projected = lane(2_000, p, tracked: pose(550))
        projected.isProjection = true
        assertSelection(a.update(system: projected, corrected: lane(2_000, p),
                                 count: 2, map: open), .system, pose(550))
        XCTAssertNil(a.update(system: lane(3_001, q),
                              corrected: lane(3_001, q, tracked: pose(600)), count: 3, map: open))
    }

    func testInvalidSystemOrMisalignedCorrectedTickSuppressesFallback() {
        let p = Point2(50, 0), q = Point2(100, 0)
        let tracked = lane(1_500, p, tracked: pose(550))
        let alignedSystem = lane(1_500, p)
        let cases: [(String, Lane, Lane, Int)] = [
            ("system veto", lane(1_500, p, veto: true), tracked, 2),
            ("system gap", lane(1_500, p, magnetic: false), tracked, 2),
            ("system reset", lane(1_500, p, reset: true), tracked, 2),
            ("system segment", lane(1_500, p, segment: 1), tracked, 2),
            ("clock rollback", lane(900, p), lane(900, p, tracked: pose(550)), 2),
            ("step rollback", alignedSystem, tracked, 0),
            ("corrected stale", alignedSystem, lane(1_500, p, tracked: pose(550), sampleTime: 1_249), 2),
            ("corrected segment", alignedSystem, lane(1_500, p, tracked: pose(550), segment: 1), 2),
            ("positions differ", alignedSystem, lane(1_500, q, tracked: pose(550)), 2),
            ("clocks differ", alignedSystem, lane(1_501, p, tracked: pose(550)), 2)
        ]
        for (name, system, corrected, count) in cases {
            var a = Association()
            XCTAssertNil(a.update(system: lane(1_000, proposal: pose(500)),
                                  corrected: lane(1_000), count: 1, map: open), name)
            XCTAssertNil(a.update(system: system, corrected: corrected, count: count, map: open), name)
        }
    }

    func testARepeatedButYoungSystemSampleClearsEarlierSystemEvidence() {
        var a = Association()
        let p = Point2(50, 0), q = Point2(100, 0)
        XCTAssertNil(a.update(system: lane(1_000, proposal: pose(500)),
                              corrected: lane(1_000), count: 1, map: open))
        XCTAssertNil(a.update(system: lane(1_100, p, sampleTime: 1_000),
                              corrected: lane(1_100, p, tracked: pose(550)), count: 2, map: open))
        XCTAssertNil(a.update(system: lane(1_500, q),
                              corrected: lane(1_500, q, tracked: pose(600)), count: 3, map: open))
    }

    func testSwitchesUseRotatedScaledProjectionAndHeading() {
        var a = Association()
        let p = Point2(80, 0), q = Point2(80, 80)
        let initial = pose(500, yaw: 90, scale: 1.25)
        // The offset is 91 cm from the scaled prediction and 111 cm from the unscaled one.
        let correction = pose(500, 691, yaw: 90, scale: 1.25)
        assertSelection(a.update(system: lane(1_000, tracked: initial), corrected: lane(1_000),
                                 count: 1, map: open), .system, initial)
        assertSelection(a.update(system: lane(1_500, p), corrected: lane(1_500, p, tracked: correction),
                                 count: 2, map: open), .corrected, correction)

        let restored = pose(309, 691, yaw: 90, scale: 1.25)
        var incompatibleHeading = a
        XCTAssertNil(incompatibleHeading.update(system: lane(2_000, q, tracked: pose(309, 691, yaw: 140)),
                                                corrected: lane(2_000, q), count: 3, map: open))
        assertSelection(a.update(system: lane(2_000, q, tracked: restored),
                                 corrected: lane(2_000, q), count: 3, map: open), .system, restored)
    }

    func testSwitchesRejectAnObstructedDirectPathBetweenPublishedPoses() {
        var a = Association()
        let p = Point2(0, -40), q = Point2(0, -80)
        let initial = pose(220, 200), correction = pose(220, 160)
        assertSelection(a.update(system: lane(1_000, tracked: initial), corrected: lane(1_000),
                                 count: 1, map: wall), .system, initial)
        // Both projected legs clear the wall. The direct line from the previous output cuts across it.
        var toCorrected = a
        XCTAssertNil(toCorrected.update(system: lane(1_500, p),
                                        corrected: lane(1_500, p, tracked: pose(280, 160)), count: 2, map: wall))
        assertSelection(a.update(system: lane(1_500, p), corrected: lane(1_500, p, tracked: correction),
                                 count: 2, map: wall), .corrected, correction)
        XCTAssertNil(a.update(system: lane(2_000, q, tracked: pose(280, 200)),
                              corrected: lane(2_000, q), count: 3, map: wall))
    }
}
