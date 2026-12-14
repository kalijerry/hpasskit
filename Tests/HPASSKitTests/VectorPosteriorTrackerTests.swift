import XCTest
@testable import HPASSKit

final class VectorPosteriorTrackerTests: XCTestCase {
    private typealias Pose = SegmentedVectorMatcher.Pose
    private typealias Fit = SegmentedVectorMatcher.Fit
    private typealias Result = (local: Point2?, checked: Point2?)

    private static let origin = Point2(900, 900)
    private static let stride = 35.0
    private static let interval: Int64 = 150

    private static func magneticField(at point: Point2) -> SIMD3<Double> {
        let x = point.x - origin.x
        let y = point.y - origin.y
        return SIMD3(22 + 0.025 * x, -5 + 0.065 * y, 40 + 0.02 * x + 0.015 * y)
    }

    private static func openFloor(_ point: Point2) -> Bool {
        (0...2800).contains(point.x) && (0...2000).contains(point.y)
    }

    private func makeTracker(field: @escaping (Point2) -> SIMD3<Double>? = {
                                 VectorPosteriorTrackerTests.magneticField(at: $0)
                             },
                             walkable: @escaping (Point2) -> Bool = { VectorPosteriorTrackerTests.openFloor($0) },
                             allows: @escaping (Point2, Point2) -> Bool = {
                                 VectorPosteriorTrackerTests.openFloor($0) && VectorPosteriorTrackerTests.openFloor($1)
                             })
        -> VectorPosteriorTracker {
        VectorPosteriorTracker(field: field, walkable: walkable, allows: allows)
    }

    private func pose(_ distance: Double, yOffset: Double = 0, yaw: Double = 0, scale: Double = 1) -> Pose {
        Pose(endpoint: Self.origin + Point2(distance, yOffset), yawDeg: yaw, scale: scale)
    }

    private func fit(_ pose: Pose, rank: Int = 0, score: Double = 1) -> Fit {
        Fit(seedIndex: rank, pose: pose, correction: .zero,
            loss: .init(scoreUT: score, biasUT: .zero, biasLimited: false))
    }

    private func routes(_ distance: Double, rival: Bool = false) -> [Fit] {
        var fits = [fit(pose(distance))]
        if rival { fits.append(fit(pose(distance, yOffset: 380), rank: 1)) }
        return fits
    }

    @discardableResult
    private func tick(_ tracker: inout VectorPosteriorTracker, _ time: Int64, _ distance: Double, _ count: Int,
                      visible: Bool = false, fits: [Fit]? = nil, magnetic: Bool = true,
                      reading: SIMD3<Double>? = nil, sampleTime: Int64? = nil,
                      valid: Bool = true, segment: Int = 0, veto: Bool = false) -> Result {
        let position = pose(distance)
        let sample = magnetic ? LocalVectorSample(tMs: sampleTime ?? time,
                                                  field: reading ?? Self.magneticField(at: position.endpoint),
                                                  segment: segment) : nil
        return tracker.update(tMs: time, position: Point2(distance, 0), count: count, sample: sample,
                              anchor: visible ? position : nil, fits: fits ?? routes(distance),
                              valid: valid, segment: segment, veto: veto)
    }

    private func warm(_ tracker: inout VectorPosteriorTracker, rivals: Bool = false) {
        for step in 0...6 {
            let distance = Double(step) * Self.stride
            tick(&tracker, Self.interval * Int64(step), distance, step,
                 visible: true, fits: routes(distance, rival: rivals))
        }
    }

    private func assertSilent(_ result: Result, _ context: String = "",
                              file: StaticString = #filePath, line: UInt = #line) {
        XCTAssertNil(result.local, context, file: file, line: line)
        XCTAssertNil(result.checked, context, file: file, line: line)
    }

    func testFixedIntegrationPointsAreWhitened() {
        let points = VectorPosteriorFilter.lattice
        XCTAssertEqual(points.count, 384)
        guard points.count == 384, points.allSatisfy({ $0.count == 7 && $0.allSatisfy({ $0.isFinite }) }) else {
            return XCTFail("Expected a finite 384 by 7 lattice")
        }
        let count = Double(points.count)
        for axis in 0..<7 {
            let mean = points.reduce(0.0) { $0 + $1[axis] } / count
            XCTAssertEqual(mean, 0, accuracy: 1e-10)
            for other in 0..<7 {
                let moment = points.reduce(0.0) { $0 + $1[axis] * $1[other] } / count
                XCTAssertEqual(moment, axis == other ? 1 : 0, accuracy: 1e-10)
            }
        }
    }

    func testFilterIsDeterministicAndMaintainsSymmetricCovariance() throws {
        var first = VectorPosteriorFilter(anchor: pose(0))
        var second = VectorPosteriorFilter(anchor: pose(0))
        for i in 1...5 {
            let distance = Self.stride * Double(i)
            let current = pose(distance)
            let observed = Self.magneticField(at: current.endpoint)
            let a = try XCTUnwrap(first.advance(delta: Point2(Self.stride, 0), turnDeg: 0, sample: observed,
                                                anchor: current, field: { Self.magneticField(at: $0) },
                                                walkable: Self.openFloor))
            let b = try XCTUnwrap(second.advance(delta: Point2(Self.stride, 0), turnDeg: 0, sample: observed,
                                                 anchor: current, field: { Self.magneticField(at: $0) },
                                                 walkable: Self.openFloor))
            XCTAssertEqual(a.point, b.point)
            XCTAssertEqual(first.mean, second.mean)
            XCTAssertEqual(first.covariance, second.covariance)
            XCTAssertTrue(a.magneticSupport)
            XCTAssertTrue(a.anchorSupport)
            XCTAssertLessThan(a.point.distance(to: current.endpoint), 100)
            guard first.mean.count == 7, first.covariance.count == 49 else {
                return XCTFail("Unexpected posterior dimensions")
            }
            XCTAssertTrue(first.mean.allSatisfy({ $0.isFinite }))
            XCTAssertTrue(first.covariance.allSatisfy({ $0.isFinite }))
            for row in 0..<7 {
                XCTAssertGreaterThanOrEqual(first.covariance[7 * row + row], 0)
                for column in 0..<row {
                    XCTAssertEqual(first.covariance[7 * row + column], first.covariance[7 * column + row],
                                   accuracy: 1e-9)
                }
            }
        }
    }

    func testInertialPropagationRotatesOnceAndDoesNotClaimMagneticSupport() throws {
        let initial = pose(0, yaw: 90, scale: 1.2)
        var filter = VectorPosteriorFilter(anchor: initial)
        let result = try XCTUnwrap(filter.advance(delta: Point2(50, 0), turnDeg: 90, sample: nil, anchor: nil,
                                                  field: { _ in nil }, walkable: Self.openFloor))
        XCTAssertFalse(result.magneticSupport)
        XCTAssertFalse(result.anchorSupport)
        XCTAssertEqual(result.point.x, initial.endpoint.x, accuracy: 1.5)
        XCTAssertGreaterThan(result.point.y - initial.endpoint.y, 50)
        XCTAssertLessThan(result.point.y - initial.endpoint.y, 88)
    }

    func testFilterReturnsNoPositionWhenNoPointIsWalkable() {
        var filter = VectorPosteriorFilter(anchor: pose(0))
        XCTAssertNil(filter.advance(delta: Point2(35, 0), turnDeg: 0, sample: nil, anchor: nil,
                                    field: { _ in nil }, walkable: { _ in false }))
    }

    func testCandidatesAreSilentUntilAnAnchorAndFirstAnchorIsUnchanged() {
        var tracker = makeTracker()
        for step in 0..<7 {
            let travel = Double(step) * Self.stride
            assertSilent(tick(&tracker, Self.interval * Int64(step), travel, step, fits: routes(travel, rival: true)))
        }
        let start = pose(245, yaw: 357, scale: 1.24)
        let sample = LocalVectorSample(tMs: 1050, field: Self.magneticField(at: start.endpoint), segment: 0)
        let first = tracker.update(tMs: 1050, position: Point2(245, 0), count: 7, sample: sample,
                                   anchor: start, fits: [], segment: 0)
        XCTAssertEqual(first.local, start.endpoint)
        XCTAssertEqual(first.checked, start.endpoint)
    }

    func testAnUnvettedNearbyFitCanSupportLocalButNotChecked() throws {
        var tracker = makeTracker()
        warm(&tracker)
        let localPose = pose(245)
        let candidates = [fit(pose(245, yOffset: 380)), fit(localPose, rank: 1)]
        let result = tick(&tracker, 1050, 245, 7, fits: candidates)
        let point = try XCTUnwrap(result.local)
        XCTAssertLessThan(point.distance(to: localPose.endpoint), 125)
        XCTAssertNil(result.checked)
    }

    func testLocalRequiresANearbyFitWithCompatibleDirectionAndScore() {
        let unsupported: [[Fit]] = [
            [],
            [fit(pose(245, yOffset: 450))],
            [fit(pose(245, yaw: 110))],
            [fit(pose(245), score: 8)],
        ]
        for candidates in unsupported {
            var tracker = makeTracker()
            warm(&tracker)
            assertSilent(tick(&tracker, 1050, 245, 7, fits: candidates))
            let visible = tick(&tracker, 1200, 280, 8, visible: true, fits: [])
            XCTAssertEqual(visible.local, pose(280).endpoint)
            XCTAssertEqual(visible.checked, pose(280).endpoint)
        }
    }

    func testCheckedCanBeatAFrozenRivalThenRejectAContradictoryReading() throws {
        var tracker = makeTracker()
        warm(&tracker, rivals: true)
        let verified = tick(&tracker, 1050, 245, 7, fits: routes(245, rival: true))
        XCTAssertEqual(verified.checked, try XCTUnwrap(verified.local))
        let contradicted = tick(&tracker, 1200, 280, 8, fits: routes(280, rival: true),
                               reading: SIMD3(65, -5, 45))
        XCTAssertNil(contradicted.checked)
    }

    func testBeingLessWrongThanARemotePredictionDoesNotGiveAWin() {
        var tracker = makeTracker(field: { point in
            point.y < 1150 ? .zero : SIMD3(120, 0, 0)
        })
        for step in 0...2 {
            let distance = Self.stride * Double(step)
            let fits = [fit(pose(distance)), fit(pose(distance, yOffset: 450), rank: 1)]
            let result = tick(&tracker, Self.interval * Int64(step), distance, step, visible: step == 0,
                              fits: fits, reading: SIMD3(40, 0, 0))
            if step > 0 { XCTAssertNil(result.checked) }
        }
    }

    func testVetoDoesNotCreateWinsEvenWhenLocalCanContinue() {
        var tracker = makeTracker()
        warm(&tracker)
        var sawLocal = false
        for step in 7...10 {
            let travel = Self.stride * Double(step)
            let result = tick(&tracker, Self.interval * Int64(step), travel, step,
                              fits: routes(travel, rival: true), veto: true)
            sawLocal = sawLocal || result.local != nil
            XCTAssertNil(result.checked)
        }
        XCTAssertTrue(sawLocal)
    }

    func testMissingOrVetoedReadingsCanCoastOnRecentWinsButCannotRenewThem() {
        for (magnetic, veto) in [(false, false), (true, true)] {
            var tracker = makeTracker()
            warm(&tracker, rivals: true)
            let coast = tick(&tracker, 1200, 245, 7, magnetic: magnetic, veto: veto)
            XCTAssertNotNil(coast.checked)
            let oldProof = tick(&tracker, 1750, 280, 8, magnetic: magnetic, veto: veto)
            XCTAssertNil(oldProof.checked)
            for (i, time) in ([2050, 2350, 2650] as [Int64]).enumerated() {
                tick(&tracker, time, 290 + Double(i) * 10, 9 + i, magnetic: magnetic, veto: veto)
            }
            // The inertial stream is still contiguous when magnetic support expires.
            assertSilent(tick(&tracker, 2950, 320, 12, magnetic: magnetic, veto: veto))
            assertSilent(tick(&tracker, 3100, 355, 13))
        }
    }

    func testAReadingAfterTheMagneticDeadlineCannotReviveTheOldTrack() {
        var onTime = makeTracker()
        tick(&onTime, 0, 0, 0, visible: true)
        XCTAssertNotNil(tick(&onTime, 1000, 35, 1, magnetic: false).local)
        var late = onTime

        let atDeadline = tick(&onTime, 2000, 70, 2)
        XCTAssertNotNil(atDeadline.local)
        XCTAssertNotNil(onTime.transition)

        XCTAssertNotNil(tick(&late, 2000, 70, 2, magnetic: false).local)
        XCTAssertNotNil(late.transition)
        assertSilent(tick(&late, 2250, 105, 3))
        XCTAssertNil(late.transition)
        assertSilent(tick(&late, 2400, 140, 4))

        let reacquired = tick(&late, 2550, 175, 5, visible: true)
        XCTAssertEqual(reacquired.local, pose(175).endpoint)
        XCTAssertEqual(reacquired.checked, pose(175).endpoint)
    }

    func testAnAnchorCanBeDisplayedWithoutMagneticDataButCannotRestartTheMagneticClock() {
        var tracker = makeTracker()
        tick(&tracker, 0, 0, 0, visible: true)
        for i in 1...5 {
            let result = tick(&tracker, Int64(500 * i), Double(30 * i), i, visible: true, magnetic: false)
            XCTAssertNotNil(result.local)
            XCTAssertNotNil(result.checked)
        }
        assertSilent(tick(&tracker, 3000, 180, 6, magnetic: false))
    }

    func testInvalidMotionOrSampleClearsStateUntilANewAnchor() {
        let cases: [(label: String, time: Int64, position: Double, count: Int, segment: Int,
                     valid: Bool, sampleTime: Int64?)] = [
            ("invalid stream", 1050, 245, 7, 0, false, nil),
            ("repeated clock", 900, 245, 7, 0, true, nil),
            ("backwards clock", 850, 245, 7, 0, true, nil),
            ("new segment", 1050, 245, 7, 1, true, nil),
            ("large tick", 1050, 391, 7, 0, true, nil),
            ("step counter rollback", 1050, 245, 5, 0, true, nil),
            ("nonfinite point", 1050, .nan, 7, 0, true, nil),
            ("inertial gap", 1901, 245, 7, 0, true, nil),
            ("future magnetometer clock", 1050, 245, 7, 0, true, 1051),
            ("stale magnetometer clock", 1252, 245, 7, 0, true, 1001),
            ("reused magnetic reading", 1050, 245, 7, 0, true, 900),
        ]
        for item in cases {
            var tracker = makeTracker()
            warm(&tracker)
            let invalid = tick(&tracker, item.time, item.position, item.count,
                               fits: routes(245), sampleTime: item.sampleTime, valid: item.valid,
                               segment: item.segment)
            assertSilent(invalid, item.label)
            let next = max(item.time, 900) + 150
            assertSilent(tick(&tracker, next, 280, 8, segment: item.segment), item.label)
            let fixed = tick(&tracker, next + 150, 315, 9, visible: true, segment: item.segment)
            XCTAssertEqual(fixed.local, pose(315).endpoint, item.label)
            XCTAssertEqual(fixed.checked, pose(315).endpoint, item.label)
        }
    }

    func testSegmentChangeClearsBarrierAfterAnAnchorWithoutMagneticSupport() {
        var tracker = makeTracker()
        let previous = tick(&tracker, 100, 0, 0, visible: true, magnetic: false, segment: 0)
        XCTAssertEqual(previous.local, pose(0).endpoint)
        XCTAssertEqual(previous.checked, pose(0).endpoint)
        XCTAssertNil(tracker.transition)

        assertSilent(tick(&tracker, 150, 450, 0, visible: true, magnetic: false, segment: 0))
        assertSilent(tick(&tracker, 200, 0, 0, magnetic: false, segment: 1))

        let new = tick(&tracker, 300, 450, 0, visible: true, magnetic: false, segment: 1)
        XCTAssertEqual(new.local, pose(450).endpoint)
        XCTAssertEqual(new.checked, pose(450).endpoint)
        XCTAssertNil(tracker.transition)
    }

    func testClockRestartDoesNotUseAReportFromTheAbandonedEpoch() {
        var tracker = makeTracker()
        tick(&tracker, 1000, 0, 0, visible: true)
        assertSilent(tick(&tracker, 50, 20, 1))
        let newEpoch = tick(&tracker, 100, 600, 1, visible: true)
        XCTAssertEqual(newEpoch.local, pose(600).endpoint)
        XCTAssertEqual(newEpoch.checked, pose(600).endpoint)
    }

    func testAnAnchorAcrossAWallDoesNotPullThePosterior() throws {
        let wallY = 1000.0
        let walkable: (Point2) -> Bool = { Self.openFloor($0) && abs($0.y - wallY) >= 5 }
        let allows: (Point2, Point2) -> Bool = { a, b in
            walkable(a) && walkable(b) && (a.y < wallY) == (b.y < wallY)
        }
        var withoutAnchor = makeTracker(walkable: walkable, allows: allows)
        tick(&withoutAnchor, 0, 0, 0, visible: true)
        var withAnchor = withoutAnchor

        let distance = Self.stride
        let observation = LocalVectorSample(tMs: Self.interval, field: Self.magneticField(at: pose(distance).endpoint),
                                            segment: 0)
        let across = pose(distance, yOffset: 150)
        XCTAssertTrue(walkable(across.endpoint))
        XCTAssertFalse(allows(pose(0).endpoint, across.endpoint))
        let incompatible = withAnchor.update(tMs: Self.interval, position: Point2(distance, 0), count: 1,
                                             sample: observation, anchor: across, fits: routes(distance), segment: 0)
        let baseline = tick(&withoutAnchor, Self.interval, distance, 1)
        let reference = try XCTUnwrap(withoutAnchor.transition)
        let unaffected = try XCTUnwrap(withAnchor.transition)
        XCTAssertEqual(unaffected.point.x, reference.point.x, accuracy: 1e-9)
        XCTAssertEqual(unaffected.point.y, reference.point.y, accuracy: 1e-9)
        XCTAssertEqual(unaffected.innovation, reference.innovation, accuracy: 1e-9)
        XCTAssertEqual(unaffected.sigma, reference.sigma, accuracy: 1e-9)
        XCTAssertLessThan(unaffected.point.y, wallY)
        XCTAssertEqual(incompatible.local, baseline.local)
        XCTAssertNil(incompatible.checked)
    }

    func testWallBlocksBothLocalContinuationAndAnUpstreamCorrection() {
        let wall = 1200.0
        let walkable: (Point2) -> Bool = { Self.openFloor($0) && abs($0.x - wall) >= 5 }
        var tracker = makeTracker(walkable: walkable, allows: { a, b in
            walkable(a) && walkable(b) && (a.x < wall) == (b.x < wall)
        })
        warm(&tracker, rivals: true)
        let nearSide = tick(&tracker, 1050, 245, 7, visible: true)
        XCTAssertNotNil(nearSide.local)
        if let point = nearSide.local { XCTAssertLessThan(point.x, wall) }
        let across = tick(&tracker, 1200, 360, 8, visible: true, fits: routes(360))
        assertSilent(across)
    }
}
