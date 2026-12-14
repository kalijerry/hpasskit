import XCTest
@testable import HPASSKit

final class VectorResidualTrackerTests: XCTestCase {
    private typealias Tracker = VectorResidualTracker
    private typealias Pose = Tracker.Pose

    private func field(_ point: Point2) -> SIMD3<Double> {
        let x = point.x - 600
        return SIMD3(26 + 0.2 * x, 10, 40 + 0.1 * x)
    }

    private func corridor(_ a: Point2, _ b: Point2) -> Bool {
        a.y == 500 && b.y == 500
    }

    private func pose(_ x: Double, _ y: Double = 500) -> Pose {
        .init(endpoint: Point2(x, y), yawDeg: 0, scale: 1)
    }

    private func tick(_ tracker: inout Tracker, _ tMs: Int64, _ x: Double, visible: Pose? = nil,
                      magnetic: Bool = true, sampleTime: Int64? = nil, count: Int = 0,
                      segment: Int = 0, sampleSegment: Int? = nil, valid: Bool = true, veto: Bool = false,
                      reading: SIMD3<Double>? = nil) -> (refined: Pose?, tracking: Pose?) {
        let sample = magnetic ? LocalVectorSample(tMs: sampleTime ?? tMs, field: reading ?? field(Point2(487.5 + x, 500)),
                                                   segment: sampleSegment ?? segment) : nil
        return tracker.update(tMs: tMs, position: Point2(x, 0), count: count, sample: sample, visible: visible,
                              valid: valid, segment: segment, veto: veto)
    }

    private func prefill(_ tracker: inout Tracker) {
        for i in 0..<6 {
            let result = tick(&tracker, Int64(i) * 250, Double(i) * 25)
            XCTAssertNil(result.refined)
            XCTAssertNil(result.tracking)
        }
    }

    func testPreexistingLocalSamplesRefineOnlyTheDirectArmOnAcquisition() {
        var tracker = Tracker(field: field, allows: corridor)
        prefill(&tracker)

        let first = tick(&tracker, 1_500, 150, visible: pose(600))
        XCTAssertGreaterThan(first.refined?.endpoint.x ?? 0, 600)
        XCTAssertEqual(first.tracking, pose(600))

        let next = tick(&tracker, 1_750, 175, visible: pose(625))
        XCTAssertGreaterThan(next.refined?.endpoint.x ?? 0, 625)
        XCTAssertEqual(next.refined, next.tracking)

        let silent = tick(&tracker, 2_000, 200)
        XCTAssertNil(silent.refined)
        XCTAssertNil(silent.tracking)
        let reacquired = tick(&tracker, 2_250, 225, visible: pose(675))
        XCTAssertGreaterThan(reacquired.refined?.endpoint.x ?? 0, 675)
        XCTAssertEqual(reacquired.tracking, pose(675))
    }

    func testMissingTickAndSensorGapClearHistoryButKeepPDRChecks() {
        var tracker = Tracker(field: field, allows: corridor)
        prefill(&tracker)

        var atLimit = tracker
        let continuous = tick(&atLimit, 2_050, 150, visible: pose(600))
        XCTAssertGreaterThan(continuous.refined?.endpoint.x ?? 0, 600)
        var afterGap = tracker
        let expired = tick(&afterGap, 2_051, 150, visible: pose(600))
        XCTAssertEqual(expired.refined, pose(600))

        let missing = tick(&tracker, 1_500, 150, visible: pose(600), magnetic: false)
        XCTAssertEqual(missing.refined, pose(600))
        XCTAssertEqual(missing.tracking, pose(600))
        var continued = tracker
        let resumed = tick(&continued, 1_750, 175, visible: pose(625))
        XCTAssertEqual(resumed.refined, pose(625))
        let jump = tick(&tracker, 1_750, 331, visible: pose(625))
        XCTAssertNil(jump.refined)
        XCTAssertNil(jump.tracking)
    }

    func testRollingWindowUsesInclusiveDistanceAndTimeLimitsAndPointCap() {
        let scenarios: [(positions: [Double], interval: Int64, earliest: Int)] = [
            ((0..<26).map { Double($0) * 6 }, 200, 2),
            ((0..<21).map { Double($0) * 8 }, 500, 4),
            ([0, 100, 200, 300, 400, 500, 400, 300, 200, 100, 50], 250, 5),
        ]
        for scenario in scenarios {
            var firstQuery: Point2?
            var tracker = Tracker(field: { point in
                if firstQuery == nil { firstQuery = point }
                return self.field(point)
            }, allows: corridor)
            let endpoint = scenario.positions[scenario.positions.count - 1]
            for (index, x) in scenario.positions.enumerated() {
                let visible = index == scenario.positions.count - 1 ? pose(600) : nil
                let reading = field(Point2(637.5 + x - endpoint, 500))
                _ = tick(&tracker, Int64(index) * scenario.interval, x, visible: visible, reading: reading)
            }
            XCTAssertEqual(firstQuery, Point2(600 + scenario.positions[scenario.earliest] - endpoint, 500))
        }
    }

    func testRejectedRefinedConnectorFallsBackIndependentlyPerArm() throws {
        var blocked: (from: Point2, to: Point2)?
        var tracker = Tracker(field: field, allows: { a, b in
            if let blocked, a == blocked.from, b == blocked.to { return false }
            return self.corridor(a, b)
        })
        prefill(&tracker)
        let first = tick(&tracker, 1_500, 150, visible: pose(600))
        XCTAssertGreaterThan(first.refined?.endpoint.x ?? 0, 600)
        XCTAssertEqual(first.tracking, pose(600))

        var control = tracker
        let result = tick(&control, 1_750, 175, visible: pose(625))
        let corrected = try XCTUnwrap(result.refined)
        XCTAssertGreaterThan(corrected.endpoint.x, 625)
        blocked = (pose(600).endpoint, corrected.endpoint)
        let constrained = tick(&tracker, 1_750, 175, visible: pose(625))
        XCTAssertEqual(constrained.refined, corrected)
        XCTAssertEqual(constrained.tracking, pose(625))
    }

    func testWallVetoAndShortIntervalJumpCapApplyToOriginalPose() {
        var tracker = Tracker(field: { _ in nil }, allows: { a, b in (a.x < 1_000) == (b.x < 1_000) })
        _ = tick(&tracker, 0, 0, visible: pose(100), magnetic: false)
        let atLimit = tick(&tracker, 500, 0, visible: pose(400), magnetic: false)
        XCTAssertEqual(atLimit.refined, pose(400))
        XCTAssertEqual(atLimit.tracking, pose(400))

        var longerInterval = tracker
        let longGap = tick(&longerInterval, 1_001, 0, visible: pose(701), magnetic: false)
        XCTAssertEqual(longGap.refined, pose(701))
        XCTAssertEqual(longGap.tracking, pose(701))
        let wall = tick(&longerInterval, 2_000, 0, visible: pose(1_010), magnetic: false)
        XCTAssertNil(wall.refined)
        XCTAssertNil(wall.tracking)

        let jump = tick(&tracker, 1_000, 0, visible: pose(701), magnetic: false)
        XCTAssertNil(jump.refined)
        XCTAssertNil(jump.tracking)
        let restarted = tick(&tracker, 1_250, 0, visible: pose(701), magnetic: false)
        XCTAssertEqual(restarted.refined, pose(701))
        XCTAssertEqual(restarted.tracking, pose(701))
    }

    func testInvalidFramesResetBothHistories() {
        var tracker = Tracker(field: field, allows: corridor)
        prefill(&tracker)
        let last = tick(&tracker, 1_500, 150, visible: pose(600), count: 1)
        XCTAssertGreaterThan(last.refined?.endpoint.x ?? 0, 600)

        let cases: [(String, (inout Tracker) -> (refined: Pose?, tracking: Pose?))] = [
            ("veto", { self.tick(&$0, 1_750, 175, visible: self.pose(625), count: 1, veto: true) }),
            ("invalid motion", { self.tick(&$0, 1_750, 175, visible: self.pose(625), count: 1, valid: false) }),
            ("PDR time", { self.tick(&$0, 3_001, 175, visible: self.pose(625), count: 1) }),
            ("same tick", { self.tick(&$0, 1_500, 175, visible: self.pose(625), count: 1) }),
            ("negative count", { self.tick(&$0, 1_750, 175, visible: self.pose(625), count: -1) }),
            ("rollback", { self.tick(&$0, 1_750, 175, visible: self.pose(625), count: 0) }),
            ("nonfinite motion", { self.tick(&$0, 1_750, .infinity, visible: self.pose(625), magnetic: false, count: 1) }),
            ("segment change", { self.tick(&$0, 1_750, 175, visible: self.pose(625), count: 1, segment: 1) }),
            ("foreign sample", { self.tick(&$0, 1_750, 175, visible: self.pose(625), count: 1, sampleSegment: 1) }),
            ("stale sample", { self.tick(&$0, 1_800, 175, visible: self.pose(625), sampleTime: 1_549, count: 1) }),
            ("future sample", { self.tick(&$0, 1_750, 175, visible: self.pose(625), sampleTime: 1_751, count: 1) }),
            ("reused sample", { self.tick(&$0, 1_750, 175, visible: self.pose(625), sampleTime: 1_500, count: 1) }),
            ("nonfinite reading", { self.tick(&$0, 1_750, 175, visible: self.pose(625), count: 1, reading: SIMD3(0, .infinity, 0)) }),
            ("nonfinite pose", { self.tick(&$0, 1_750, 175, visible: self.pose(.nan), count: 1) }),
            ("nonwalkable pose", { self.tick(&$0, 1_750, 175, visible: self.pose(625, 600), count: 1) }),
        ]
        for (name, invalid) in cases {
            var reset = tracker
            let rejected = invalid(&reset)
            XCTAssertNil(rejected.refined, name)
            XCTAssertNil(rejected.tracking, name)
            var nearby = reset
            let withoutOldSamples = tick(&nearby, 2_000, 200, visible: pose(650), count: 1)
            XCTAssertEqual(withoutOldSamples.refined, pose(650), name)
            XCTAssertEqual(withoutOldSamples.tracking, pose(650), name)
            let reacquired = tick(&reset, 2_000, 200, visible: pose(1_000), count: 1)
            XCTAssertEqual(reacquired.refined, pose(1_000), name)
            XCTAssertEqual(reacquired.tracking, pose(1_000), name)
        }
    }
}
