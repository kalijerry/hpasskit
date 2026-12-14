import XCTest
@testable import HPASSKit

final class VectorLocalContinuationTests: XCTestCase {
    private typealias Continuation = VectorLocalContinuation
    private typealias Lane = Continuation.Lane
    private typealias Pose = Continuation.Pose
    private typealias BaseSource = VectorCandidateAssociation.Source

    private func map(walls: [MapRect] = []) -> WalkableMap {
        let room = MapUnit(id: "room", polygon: [.zero, Point2(2_000, 0), Point2(2_000, 2_000), Point2(0, 2_000)])
        var map = WalkableMap(units: [room], doors: [], walls: [], obstacles: [], widthCm: 2_000, heightCm: 2_000)
        map.vectorMotionGeometry = .init(walls: walls, doors: [], obstacles: [], obstaclePolygons: [])
        return map
    }

    private func pose(_ x: Double, _ y: Double = 500, yaw: Double = 0, scale: Double = 1) -> Pose {
        .init(endpoint: Point2(x, y), yawDeg: yaw, scale: scale)
    }

    private func lane(_ t: Int64, _ p: Point2 = .zero, tracked: Pose? = nil, proposal: Pose? = nil,
                      projected: Bool = false, veto: Bool = false, sampleTime: Int64? = nil,
                      segment: Int = 0, reset: Bool = false) -> Lane {
        let tick = VectorSequenceStream.Tick(
            tMs: t, position: p, query: .init(samples: [], coverage: 0, distanceCm: 0, reason: .shortPDR),
            fresh: [.init(tMs: sampleTime ?? t, field: SIMD3(12, 8, 40), segment: segment)],
            hasFreshEndpoint: true, didReset: reset)
        return .init(tick: tick, tracked: tracked, proposal: proposal, veto: veto, isProjection: projected)
    }

    private func update(_ continuation: inout Continuation, _ system: Lane, _ corrected: Lane,
                        count: Int, base: BaseSource? = nil, veto: Bool = false, map: WalkableMap) -> Continuation.Source? {
        let selected = base.flatMap { source in
            (source == .system ? system.tracked : corrected.tracked).map { Continuation.Base(source: source, pose: $0) }
        }
        return continuation.update(system: system, corrected: corrected, base: selected,
                                   associationVeto: veto, count: count, map: map)
    }

    func testOnlyNewBaseConfirmationsEnableLocalProposals() {
        var continuation = Continuation()
        let open = map()
        let p = Point2(50, 0), q = Point2(100, 0), r = Point2(150, 0)
        XCTAssertNil(update(&continuation, lane(1_000), lane(1_000, proposal: pose(500)), count: 1, map: open))
        XCTAssertEqual(update(&continuation, lane(1_500, p, tracked: pose(550), projected: true), lane(1_500, p),
                              count: 2, base: .system, map: open), .system)
        XCTAssertNil(update(&continuation, lane(2_000, q), lane(2_000, q, proposal: pose(600)), count: 3, map: open))
        XCTAssertEqual(update(&continuation, lane(2_500, r, proposal: pose(650)), lane(2_500, r, tracked: pose(650)),
                              count: 4, base: .corrected, map: open), .corrected)
        let s = Point2(200, 0)
        XCTAssertEqual(update(&continuation, lane(3_000, s, proposal: pose(695)), lane(3_000, s, proposal: pose(700)),
                              count: 5, map: open), .correctedProposal)
        XCTAssertNil(update(&continuation, lane(3_500, s), lane(3_500, s), count: 5, map: open))
    }

    func testProjectionAndSupplementsDoNotExtendTimeOrTravel() {
        let open = map()
        for expiresByAge in [true, false] {
            var subject = Continuation()
            XCTAssertEqual(update(&subject, lane(0, tracked: pose(600)), lane(0), count: 1, base: .system, map: open), .system)
            let positions: [Double] = expiresByAge ? Array(repeating: 0, count: 14) : [100, 200, 300, 400, 300, 200, 100, 0]
            for (i, x) in positions.enumerated() {
                let t = Int64(i + 1) * 1_000
                let p = Point2(x, 0)
                if i == positions.count - 1 {
                    XCTAssertEqual(update(&subject, lane(t, p, proposal: pose(600 + x)), lane(t, p),
                                          count: i + 2, map: open), .systemProposal)
                } else {
                    XCTAssertEqual(update(&subject, lane(t, p, tracked: pose(600 + x), projected: true), lane(t, p),
                                          count: i + 2, base: .system, map: open), .system)
                }
            }
            let t = Int64(positions.count) * 1_000 + 500
            let p = Point2(expiresByAge ? 0 : 20, 0)
            XCTAssertNil(update(&subject, lane(t, p, proposal: pose(600 + p.x)), lane(t, p),
                                count: positions.count + 2, map: open))
        }
    }

    func testFaultsAndConflictsClearTheAnchor() {
        let open = map(), p = Point2(50, 0), q = Point2(100, 0)
        let clean = lane(1_500, p, proposal: pose(550))
        let faults: [(String, Lane, Lane, Int, Bool)] = [
            ("other lane veto", clean, lane(1_500, p, veto: true), 2, false),
            ("association veto", clean, lane(1_500, p), 2, true),
            ("competing proposal", clean, lane(1_500, p, proposal: pose(700)), 2, false),
            ("competing track", clean, lane(1_500, p, tracked: pose(700)), 2, false),
            ("clock gap", lane(2_501, p, proposal: pose(550)), lane(2_501, p), 2, false),
            ("stale", clean, lane(1_500, p, sampleTime: 1_249), 2, false),
            ("changed segment", clean, lane(1_500, p, segment: 1), 2, false),
            ("stream reset", clean, lane(1_500, p, reset: true), 2, false),
            ("different motion", clean, lane(1_500, q), 2, false),
            ("step rollback", clean, lane(1_500, p), 0, false),
        ]
        for (name, system, corrected, count, veto) in faults {
            var continuation = Continuation()
            XCTAssertEqual(update(&continuation, lane(1_000, tracked: pose(500)), lane(1_000), count: 1,
                                  base: .system, map: open), .system)
            XCTAssertNil(update(&continuation, system, corrected, count: count, veto: veto, map: open), name)
            let t = system.tick.tMs + 500
            XCTAssertNil(update(&continuation, lane(t, q, proposal: pose(600)), lane(t, q), count: 3, map: open), name)
        }
    }

    func testUsesScaledRotatedProjectedPathAndLimitsStationaryCorrections() {
        var continuation = Continuation()
        let open = map(), p = Point2(100, 0)
        XCTAssertEqual(update(&continuation, lane(1_000, tracked: pose(500, yaw: 90, scale: 1.25)), lane(1_000),
                              count: 1, base: .system, map: open), .system)
        XCTAssertEqual(update(&continuation, lane(1_500, p), lane(1_500, p, proposal: pose(500, 625, yaw: 90)),
                              count: 2, map: open), .correctedProposal)
        XCTAssertNil(update(&continuation, lane(2_000, p, proposal: pose(531, 625, yaw: 90)), lane(2_000, p),
                            count: 2, map: open))
        XCTAssertEqual(update(&continuation, lane(2_500, p, proposal: pose(530, 625, yaw: 90)), lane(2_500, p),
                              count: 2, map: open), .systemProposal)
    }

    func testBlockedReturnAfterSilentFrameSuppressesBaseAndResetsContinuation() {
        var continuation = Continuation()
        let wall = map(walls: [.init(center: Point2(250, 200), width: 60, thickness: 0, rotationDeg: 90)])
        XCTAssertEqual(update(&continuation, lane(1_000, tracked: pose(220, 160)), lane(1_000),
                              count: 1, base: .system, map: wall), .system)
        XCTAssertEqual(update(&continuation, lane(1_500, proposal: pose(240, 180)), lane(1_500),
                              count: 1, map: wall), .systemProposal)
        let p = Point2(0, -40)
        XCTAssertNil(update(&continuation, lane(2_000, p), lane(2_000, p), count: 2, map: wall))
        var clear = continuation
        XCTAssertEqual(update(&clear, lane(2_500, p, tracked: pose(225, 140)), lane(2_500, p),
                              count: 2, base: .system, map: wall), .system)
        XCTAssertNil(update(&continuation, lane(2_500, p, tracked: pose(270, 167)), lane(2_500, p),
                            count: 2, base: .system, map: wall))
        XCTAssertNil(update(&continuation, lane(3_000, p, tracked: pose(270, 167), projected: true), lane(3_000, p),
                            count: 2, base: .system, map: wall))
        XCTAssertNil(update(&continuation, lane(3_500, p, proposal: pose(220, 120)), lane(3_500, p),
                            count: 2, map: wall))
        XCTAssertEqual(update(&continuation, lane(4_000, p, tracked: pose(270, 167)), lane(4_000, p),
                              count: 2, base: .system, map: wall), .system)
    }

    func testVetoDuringSupplementSilenceWaitsForACleanConfirmation() {
        var continuation = Continuation()
        let open = map(), p = Point2(50, 0)
        XCTAssertEqual(update(&continuation, lane(1_000, tracked: pose(500)), lane(1_000),
                              count: 1, base: .system, map: open), .system)
        XCTAssertEqual(update(&continuation, lane(1_500, p, proposal: pose(550)), lane(1_500, p),
                              count: 2, map: open), .systemProposal)
        XCTAssertNil(update(&continuation, lane(2_000, p), lane(2_000, p, veto: true), count: 2, map: open))
        XCTAssertNil(update(&continuation, lane(2_500, p, tracked: pose(550), projected: true), lane(2_500, p),
                            count: 2, base: .system, map: open))
        XCTAssertNil(update(&continuation, lane(3_000, p, tracked: pose(550)), lane(3_000, p, veto: true),
                            count: 2, base: .system, map: open))
        XCTAssertEqual(update(&continuation, lane(3_500, p, tracked: pose(550)), lane(3_500, p),
                              count: 2, base: .system, map: open), .system)
    }
}
