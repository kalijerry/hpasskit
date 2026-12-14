import XCTest
@testable import HPASSKit

final class VectorEvidenceTrackerTests: XCTestCase {
    private typealias Pose = SegmentedVectorMatcher.Pose

    private static func makeMap(walls: [MapRect] = []) -> WalkableMap {
        let room = MapUnit(id: "0", polygon: [.zero, Point2(1_000, 0), Point2(1_000, 1_000), Point2(0, 1_000)])
        // Keep the raster open so the thin wall exercises the exact segment checks.
        var map = WalkableMap(units: [room], doors: [], walls: [], obstacles: [],
                              widthCm: 1_000, heightCm: 1_000)
        map.vectorMotionGeometry = .init(walls: walls, doors: [], obstacles: [], obstaclePolygons: [])
        return map
    }

    private let openMap = VectorEvidenceTrackerTests.makeMap()
    private let wallMap = VectorEvidenceTrackerTests.makeMap(walls: [
        MapRect(center: Point2(250, 200), width: 60, thickness: 0, rotationDeg: 90)
    ])

    private func pose(_ x: Double, _ y: Double = 500, yaw: Double = 0, scale: Double = 1) -> Pose {
        .init(endpoint: Point2(x, y), yawDeg: yaw, scale: scale)
    }

    private func sample(_ tMs: Int64) -> LocalVectorSample {
        .init(tMs: tMs, field: SIMD3(12, 8, 40), segment: 0)
    }

    private func update(_ tracker: inout VectorEvidenceTracker, _ tMs: Int64, _ position: Point2, _ count: Int,
                        forecast: Pose? = nil, frozenAt: Int64? = nil, proposal: Pose? = nil, veto: Bool = false,
                        fresh: [LocalVectorSample]? = nil, hasFreshEndpoint: Bool = true,
                        didReset: Bool = false, map: WalkableMap? = nil) -> Point2? {
        let tick = VectorSequenceStream.Tick(
            tMs: tMs, position: position, query: .init(samples: [], coverage: 0, distanceCm: 0, reason: .shortPDR),
            fresh: fresh ?? [sample(tMs)], hasFreshEndpoint: hasFreshEndpoint, didReset: didReset,
            briefMagneticGap: didReset
        )
        return tracker.update(tick, count: count, forecast: forecast, frozenAt: frozenAt, proposal: proposal,
                              veto: veto, map: map ?? openMap)
    }

    private func assertPosition(_ actual: Point2?, _ expected: Point2,
                                file: StaticString = #filePath, line: UInt = #line) {
        guard let actual else {
            XCTFail("Expected position \(expected)", file: file, line: line)
            return
        }
        XCTAssertEqual(actual.x, expected.x, accuracy: 1e-7, file: file, line: line)
        XCTAssertEqual(actual.y, expected.y, accuracy: 1e-7, file: file, line: line)
    }

    func testInconclusiveSearchIsSilentButDoesNotErasePendingIndependentReviews() {
        var tracker = VectorEvidenceTracker()
        let blank = VectorSequenceStream.Tick(
            tMs: 1_200, position: .zero, query: .init(samples: [], coverage: 0, distanceCm: 0, reason: .shortPDR),
            fresh: [sample(1_200)], hasFreshEndpoint: true, didReset: false)
        XCTAssertNil(tracker.update(blank, count: 3, forecast: nil, frozenAt: nil, proposal: nil,
                                    veto: false, unresolved: true, map: openMap))
        XCTAssertNil(tracker.earliestEvidenceStart)
        XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500), Point2(500, 500))
        XCTAssertEqual(tracker.earliestEvidenceStart, 2_000)
        XCTAssertNil(update(&tracker, 2_200, .zero, 4, veto: true))
        XCTAssertEqual(tracker.earliestEvidenceStart, 2_200)
    }

    func testColdStartRequiresForecastAndProjectsWithItsYawAndScale() {
        var tracker = VectorEvidenceTracker()
        XCTAssertNil(update(&tracker, 1_500, .zero, 3, proposal: pose(500)))
        assertPosition(update(&tracker, 2_000, Point2(50, 0), 4,
                              forecast: pose(500, yaw: 90, scale: 1.25), frozenAt: 500), Point2(500, 500))
        XCTAssertEqual(tracker.trackedPose, pose(500, yaw: 90, scale: 1.25))
        assertPosition(update(&tracker, 2_500, Point2(90, 0), 5,
                              proposal: pose(510, 575, yaw: 100)), Point2(500, 550))
        // The new proposal is a consistency check, not the transform we emit.
        assertPosition(tracker.trackedPose?.endpoint, Point2(500, 550))
        XCTAssertEqual(tracker.trackedPose?.yawDeg, 90)
        XCTAssertEqual(tracker.trackedPose?.scale, 1.25)
        assertPosition(update(&tracker, 3_000, Point2(90, 48), 6), Point2(440, 550))
        XCTAssertNil(update(&tracker, 3_500, Point2(90, 48), 6, fresh: []))
        XCTAssertNil(tracker.trackedPose)
    }

    func testColdStartRequiresAnEarlierFreeze() {
        let freezeTimes: [Int64?] = [nil, 2_000, 2_001]
        for frozenAt in freezeTimes {
            var tracker = VectorEvidenceTracker()
            XCTAssertNil(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: frozenAt))
        }
    }

    func testColdStartCannotOverrideAConflictingProposalOrVeto() {
        for veto in [false, true] {
            var tracker = VectorEvidenceTracker()
            XCTAssertNil(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500,
                                proposal: pose(veto ? 500 : 611), veto: veto))
            XCTAssertNil(update(&tracker, 2_500, Point2(50, 0), 5))
        }
    }

    func testNonoverlappingForecastRenewsAtInclusiveCompatibilityBounds() {
        var tracker = VectorEvidenceTracker()
        XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500), Point2(500, 500))
        XCTAssertEqual(update(&tracker, 2_500, Point2(48, 0), 5), Point2(548, 500))
        XCTAssertEqual(update(&tracker, 3_000, Point2(96, 0), 6), Point2(596, 500))
        // Predicted x=644. The forecast is exactly 110 cm away and 40° apart modulo 360°.
        XCTAssertEqual(update(&tracker, 3_500, Point2(144, 0), 7,
                              forecast: pose(754, yaw: 400, scale: 1.25), frozenAt: 2_000,
                              proposal: pose(700, yaw: 380)), Point2(754, 500))
        XCTAssertNotNil(update(&tracker, 4_000, Point2(192, 0), 8))
        let radians = 40.0 * (.pi / 180)
        assertPosition(update(&tracker, 4_500, Point2(240, 0), 9),
                       Point2(754 + 120 * cos(radians), 500 + 120 * sin(radians)))
    }

    func testOverlappingForecastAndCompatibleProposalsCannotCorrectOrRenew() {
        var tracker = VectorEvidenceTracker()
        XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500), Point2(500, 500))
        XCTAssertEqual(update(&tracker, 2_550, Point2(48, 0), 5), Point2(548, 500))
        XCTAssertEqual(update(&tracker, 3_100, Point2(96, 0), 6), Point2(596, 500))
        XCTAssertEqual(update(&tracker, 3_650, Point2(144, 0), 7, forecast: pose(670),
                              frozenAt: 1_500, proposal: pose(665)), Point2(644, 500))
        XCTAssertEqual(update(&tracker, 4_000, Point2(160, 0), 7, proposal: pose(680)), Point2(660, 500))
        XCTAssertNil(update(&tracker, 4_100, Point2(164, 0), 7, proposal: pose(684)))
    }

    func testForecastWithoutAnotherStepCannotCorrectOrRenew() {
        var tracker = VectorEvidenceTracker()
        XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500), Point2(500, 500))
        XCTAssertEqual(update(&tracker, 2_650, .zero, 4), Point2(500, 500))
        XCTAssertEqual(update(&tracker, 3_300, .zero, 4), Point2(500, 500))
        // Inject a forecast that a real checker would reject for lack of a step.
        XCTAssertEqual(update(&tracker, 3_950, .zero, 4, forecast: pose(550), frozenAt: 2_000), Point2(500, 500))
        XCTAssertNil(update(&tracker, 4_050, .zero, 4))
    }

    func testExpiredTrackStopsBeforeConsideringEvenAnIndependentForecast() {
        var tracker = VectorEvidenceTracker()
        XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500), Point2(500, 500))
        XCTAssertEqual(update(&tracker, 2_600, Point2(50, 0), 5), Point2(550, 500))
        XCTAssertEqual(update(&tracker, 3_200, Point2(100, 0), 6), Point2(600, 500))
        XCTAssertEqual(update(&tracker, 3_800, Point2(150, 0), 7), Point2(650, 500))
        XCTAssertEqual(update(&tracker, 4_000, Point2(150, 0), 7), Point2(650, 500))
        XCTAssertNil(update(&tracker, 4_100, Point2(150, 0), 7, forecast: pose(655), frozenAt: 2_000))
    }

    func testDistanceBudgetUsesCumulativeUnscaledMotionEvenOnAClosedPath() {
        var tracker = VectorEvidenceTracker()
        XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500, scale: 0.75), frozenAt: 500),
                       Point2(500, 500))
        XCTAssertEqual(update(&tracker, 2_400, Point2(50, 0), 5), Point2(537.5, 500))
        XCTAssertEqual(update(&tracker, 2_800, Point2(50, 50), 6), Point2(537.5, 537.5))
        XCTAssertEqual(update(&tracker, 3_200, Point2(0, 50), 7), Point2(500, 537.5))
        XCTAssertEqual(update(&tracker, 3_600, .zero, 8), Point2(500, 500))
        // Raw travel is now 220 cm, but the scaled travel is 165 cm and net motion is only 20 cm.
        XCTAssertNil(update(&tracker, 3_900, Point2(20, 0), 8,
                            forecast: pose(515, scale: 0.75), frozenAt: 2_000))
    }

    func testContradictionsStopEvenWhenForecastOverlapsOrOnlyOnePairDisagrees() {
        let cases: [(String, Pose?, Pose?)] = [
            ("distance", nil, pose(761)),
            ("yaw", nil, pose(650, yaw: 41)),
            ("overlapping forecast", pose(761), nil),
            ("forecast versus proposal", pose(710), pose(590))
        ]
        for (label, forecast, proposal) in cases {
            var tracker = VectorEvidenceTracker()
            XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500), Point2(500, 500))
            XCTAssertEqual(update(&tracker, 2_500, Point2(50, 0), 5), Point2(550, 500))
            XCTAssertEqual(update(&tracker, 3_000, Point2(100, 0), 6), Point2(600, 500))
            XCTAssertNil(update(&tracker, 3_500, Point2(150, 0), 7, forecast: forecast,
                                frozenAt: forecast == nil ? nil : 1_500, proposal: proposal), label)
            XCTAssertNil(update(&tracker, 3_750, Point2(160, 0), 7), label)
        }
    }

    func testStopRejectsOldCohortsButAllowsOneFrozenAtTheStopTick() {
        for veto in [false, true] {
            var tracker = VectorEvidenceTracker()
            XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500), Point2(500, 500))
            XCTAssertNil(update(&tracker, 2_500, Point2(45, 0), 5, veto: veto,
                                fresh: veto ? nil : [], hasFreshEndpoint: veto))
            XCTAssertNil(update(&tracker, 2_900, Point2(90, 0), 6, proposal: pose(590)))
            XCTAssertNil(update(&tracker, 3_300, Point2(135, 0), 7))
            XCTAssertNil(update(&tracker, 3_700, Point2(180, 0), 8))
            XCTAssertNil(update(&tracker, 4_100, Point2(225, 0), 9, forecast: pose(725), frozenAt: 2_000))
            XCTAssertEqual(update(&tracker, 4_500, Point2(270, 0), 10,
                                  forecast: pose(770), frozenAt: 2_500), Point2(770, 500))
        }
    }

    func testFalseFreshnessAndStreamResetClearTrack() {
        let cases: [([LocalVectorSample], Bool, Bool)] = [
            ([], true, false),
            ([sample(2_249)], true, false),
            ([sample(2_000)], true, false),
            ([sample(2_500)], false, false),
            ([sample(2_500)], true, true)
        ]
        for (fresh, flag, reset) in cases {
            var tracker = VectorEvidenceTracker()
            XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500), Point2(500, 500))
            XCTAssertNil(update(&tracker, 2_500, Point2(45, 0), 5,
                                fresh: fresh, hasFreshEndpoint: flag, didReset: reset))
            XCTAssertNil(update(&tracker, 3_000, Point2(90, 0), 6))
        }
    }

    func testClockAndStepRegressionsClearTrack() {
        let cases: [(Int64, Int)] = [(1_900, 4), (2_000, 4), (2_500, 3)]
        for (time, count) in cases {
            var tracker = VectorEvidenceTracker()
            XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: pose(500), frozenAt: 500), Point2(500, 500))
            XCTAssertNil(update(&tracker, time, .zero, count), "time \(time), count \(count)")
            XCTAssertNil(update(&tracker, 2_650, Point2(45, 0), 5))
        }
    }

    func testPDRChecksEachLegAndCanRoundAWall() {
        var crossing = VectorEvidenceTracker()
        XCTAssertEqual(update(&crossing, 2_000, .zero, 4, forecast: pose(220, 200), frozenAt: 500, map: wallMap),
                       Point2(220, 200))
        XCTAssertNil(update(&crossing, 2_500, Point2(60, 0), 5, map: wallMap))

        var around = VectorEvidenceTracker()
        XCTAssertEqual(update(&around, 2_000, .zero, 4, forecast: pose(220, 200), frozenAt: 500, map: wallMap),
                       Point2(220, 200))
        XCTAssertEqual(update(&around, 2_500, Point2(0, -50), 5, map: wallMap), Point2(220, 150))
        XCTAssertEqual(update(&around, 3_000, Point2(60, -50), 6, map: wallMap), Point2(280, 150))
        XCTAssertEqual(update(&around, 3_500, Point2(60, 0), 7, map: wallMap), Point2(280, 200))
    }

    func testForecastCorrectionAndPublishedMotionMustBothClearTheWall() {
        // The PDR stays on the left. Only the correction crosses the wall in
        // the first case, and only the shortcut from the last report in the second.
        for (previousY, endY) in [(260.0, 220.0), (200.0, 150.0)] {
            var tracker = VectorEvidenceTracker()
            let anchor = pose(220, previousY + 120)
            XCTAssertEqual(update(&tracker, 2_000, .zero, 4, forecast: anchor, frozenAt: 500, map: wallMap),
                           anchor.endpoint)
            XCTAssertEqual(update(&tracker, 2_500, Point2(0, -60), 5, map: wallMap), Point2(220, previousY + 60))
            let previous = Point2(220, previousY)
            XCTAssertEqual(update(&tracker, 3_000, Point2(0, -120), 6, map: wallMap), previous)
            let predicted = Point2(220, endY)
            let forecast = pose(280, endY)
            XCTAssertTrue(wallMap.vectorMotionIsClear(from: previous, to: predicted))
            XCTAssertEqual(wallMap.vectorMotionIsClear(from: predicted, to: forecast.endpoint), endY == 150)
            XCTAssertEqual(wallMap.vectorMotionIsClear(from: previous, to: forecast.endpoint), endY == 220)
            XCTAssertNil(update(&tracker, 3_500, Point2(0, endY - anchor.endpoint.y), 7,
                                forecast: forecast, frozenAt: 2_000, map: wallMap))
        }
    }

    func testForecastProposalAndPredictedEndpointsMustBeInsideTheMap() {
        var cold = VectorEvidenceTracker()
        XCTAssertNil(update(&cold, 2_000, .zero, 4, forecast: pose(1_000), frozenAt: 500))

        var constrained = VectorEvidenceTracker()
        XCTAssertEqual(update(&constrained, 2_000, .zero, 4, forecast: pose(930), frozenAt: 500), Point2(930, 500))
        XCTAssertNil(update(&constrained, 2_500, Point2(45, 0), 5, proposal: pose(1_000)))

        var projected = VectorEvidenceTracker()
        XCTAssertEqual(update(&projected, 2_000, .zero, 4, forecast: pose(930), frozenAt: 500), Point2(930, 500))
        XCTAssertNil(update(&projected, 2_500, Point2(70, 0), 5))
    }
}
