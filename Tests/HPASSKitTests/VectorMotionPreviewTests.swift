import XCTest
@testable import HPASSKit

final class VectorMotionPreviewTests: XCTestCase {
    private typealias Pose = VectorResidualTracker.Pose

    private func pose(_ x: Double = 0, _ y: Double = 0, yaw: Double = 0, scale: Double = 1) -> Pose {
        .init(endpoint: Point2(x, y), yawDeg: yaw, scale: scale)
    }

    private func tick(_ tracker: inout VectorResidualTracker, _ t: Int64, _ x: Double, visible: Pose?,
                      reading: SIMD3<Double>? = nil, valid: Bool = true, veto: Bool = false)
        -> (refined: Pose?, tracking: Pose?) {
        let sample = reading.map { LocalVectorSample(tMs: t, field: $0, segment: 0) }
        return tracker.update(tMs: t, position: Point2(x, 0), count: 0, sample: sample, visible: visible,
                              valid: valid, segment: 0, veto: veto)
    }

    func testPreviewUsesCurrentTrackingTurnAndStrideWithQuantizedTime() throws {
        var tracker = VectorResidualTracker(field: { _ in nil }, allows: { _, _ in true })
        _ = tick(&tracker, 1_000, 0, visible: pose(500, 500))
        let current = pose(520, 500, yaw: 90, scale: 1.25)
        let tracked = tick(&tracker, 1_250, 20, visible: current)
        XCTAssertEqual(tracked.tracking, current)
        XCTAssertEqual(tracked.refined, current)
        let preview = try XCTUnwrap(tracker.preview)
        XCTAssertNil(preview.position(at: 1_249))
        XCTAssertEqual(preview.position(at: 1_250), current.endpoint)
        XCTAssertEqual(preview.position(at: 1_299), current.endpoint)
        let firstStep = try XCTUnwrap(preview.position(at: 1_300))
        XCTAssertEqual(firstStep.x, 520, accuracy: 1e-12)
        XCTAssertEqual(firstStep.y, 505, accuracy: 1e-12)
        XCTAssertEqual(preview.position(at: 1_499)?.y, 520)
        XCTAssertEqual(preview.position(at: 1_500)?.y, 525)
        XCTAssertEqual(preview.position(at: 1_750)?.y, 525)
        XCTAssertNil(preview.position(at: 1_751))
    }

    func testSpeedCapPreservesDirectionAndHoldsAfter250ms() throws {
        let preview = VectorMotionPreview(tMs: 1_000, pose: pose(scale: 1.5), displacement: Point2(60, 80),
                                          elapsedMs: 100, allows: { _, _ in true })
        let end = try XCTUnwrap(preview.position(at: 1_250))
        XCTAssertEqual(end.x, 24, accuracy: 1e-12)
        XCTAssertEqual(end.y, 32, accuracy: 1e-12)
        XCTAssertEqual(end.length, 40, accuracy: 1e-12)
        XCTAssertEqual(preview.position(at: 1_499), end)
        XCTAssertEqual(preview.position(at: 1_500), end)
    }

    func testBothWallChecksCanStopPreviewAtLastLegalEndpoint() {
        for blockOrigin in [true, false] {
            let preview = VectorMotionPreview(tMs: 0, pose: pose(), displacement: Point2(16, 0), elapsedMs: 100,
                                              allows: { a, b in
                let blocks = b.x > 12 && b.x < 20 && (blockOrigin ? a.x < 4 : a.x > 4)
                return !blocks
            })
            XCTAssertEqual(preview.position(at: 50), Point2(8, 0))
            XCTAssertEqual(preview.position(at: 100), Point2(8, 0))
            XCTAssertEqual(preview.position(at: 250), Point2(8, 0))
            XCTAssertEqual(preview.position(at: 500), Point2(8, 0))
        }
    }

    func testRealSourceClockNearInt64LimitsDoesNotOverflow() {
        let nearMax = VectorMotionPreview(tMs: .max - 50, pose: pose(), displacement: Point2(10, 0),
                                          elapsedMs: 100, allows: { _, _ in true })
        XCTAssertEqual(nearMax.position(at: .max), Point2(5, 0))
        XCTAssertNil(nearMax.position(at: .max - 51))
        XCTAssertNil(nearMax.position(at: .min))

        let nearMin = VectorMotionPreview(tMs: .min + 1, pose: pose(), displacement: Point2(10, 0),
                                          elapsedMs: 100, allows: { _, _ in true })
        XCTAssertNil(nearMin.position(at: .min))
        XCTAssertEqual(nearMin.position(at: .min + 501), Point2(25, 0))
        XCTAssertNil(nearMin.position(at: .min + 502))
        XCTAssertNil(nearMin.position(at: .max))
    }

    func testSilenceAndFailedTrackingClearPreviewAndResetRestartsAtZeroSpeed() {
        var tracker = VectorResidualTracker(field: { _ in nil }, allows: { a, b in (a.x < 600) == (b.x < 600) })
        let first = tick(&tracker, 100, 0, visible: pose(400))
        XCTAssertEqual(first.tracking, pose(400))
        XCTAssertEqual(tracker.preview?.position(at: 350), first.tracking?.endpoint)
        XCTAssertNil(tick(&tracker, 200, 10, visible: nil).tracking)
        XCTAssertNil(tracker.preview)

        let resumed = tick(&tracker, 300, 20, visible: pose(410))
        XCTAssertEqual(resumed.tracking, pose(410))
        XCTAssertEqual(tracker.preview?.position(at: 350), Point2(415, 0))
        XCTAssertNil(tick(&tracker, 400, 30, visible: pose(700)).tracking)
        XCTAssertNil(tracker.preview)

        XCTAssertNil(tick(&tracker, 500, 40, visible: pose(700), veto: true).tracking)
        XCTAssertNil(tracker.preview)
        let restarted = tick(&tracker, 600, 500, visible: pose(700))
        XCTAssertEqual(restarted.tracking, pose(700))
        XCTAssertEqual(tracker.preview?.position(at: 850), restarted.tracking?.endpoint)
        XCTAssertNil(tick(&tracker, 700, 501, visible: pose(701), valid: false).tracking)
        XCTAssertNil(tracker.preview)
    }

    func testPreviewTracksOnlyTheTrackingArmEvenWhenRefinedIsAvailable() {
        func field(_ point: Point2) -> SIMD3<Double> {
            let x = point.x - 600
            return SIMD3(26 + 0.2 * x, 10, 40 + 0.1 * x)
        }
        var deniedOrigin: Point2?
        var tracker = VectorResidualTracker(field: field, allows: { a, b in
            if let deniedOrigin, a == deniedOrigin { return false }
            return a.y == 500 && b.y == 500
        })
        for i in 0..<6 {
            let x = Double(i) * 25
            _ = tick(&tracker, Int64(i) * 250, x, visible: nil, reading: field(Point2(487.5 + x, 500)))
            XCTAssertNil(tracker.preview)
        }
        let firstPose = pose(600, 500)
        let acquired = tick(&tracker, 1_500, 150, visible: firstPose, reading: field(Point2(637.5, 500)))
        XCTAssertGreaterThan(acquired.refined?.endpoint.x ?? 0, 600)
        XCTAssertEqual(acquired.tracking, firstPose)
        XCTAssertEqual(tracker.preview?.position(at: 1_500), firstPose.endpoint)

        deniedOrigin = firstPose.endpoint
        let split = tick(&tracker, 1_750, 175, visible: pose(625, 500), reading: field(Point2(662.5, 500)))
        XCTAssertNotNil(split.refined)
        XCTAssertNil(split.tracking)
        XCTAssertNil(tracker.preview)
    }

    func testOpposedMagneticChangeHoldsOnlyThePreviewAndAValidChangeRestoresIt() {
        for (change, expectedX) in [(1.0, 525.0), (-1.0, 520.0)] {
            var tracker = VectorResidualTracker(field: { SIMD3(20 + ($0.x - 500) / 20, 10, 40) },
                                                allows: { _, _ in true })
            _ = tick(&tracker, 1_000, 0, visible: pose(500, 500), reading: SIMD3(20, 10, 40))
            let current = pose(520, 500)
            let result = tick(&tracker, 1_200, 20, visible: current, reading: SIMD3(20 + change, 10, 40))
            XCTAssertEqual(result.tracking, current)
            XCTAssertEqual(result.refined, current)
            XCTAssertEqual(tracker.preview?.position(at: 1_250), Point2(expectedX, 500))

            let next = pose(540, 500)
            let resolved = tick(&tracker, 1_400, 40, visible: next, reading: SIMD3(21 + change, 10, 40))
            XCTAssertEqual(resolved.tracking, next)
            XCTAssertEqual(tracker.preview?.position(at: 1_450), Point2(545, 500))
        }
    }

    func testChecksMapDisplacementAndMeasuredRotationInThePriorTrackingFrame() {
        for (change, expectedX) in [(2.0, 505.0), (-2.0, 500.0)] {
            var tracker = VectorResidualTracker(field: { point in
                guard abs(point.x - 500) < 1e-9 else { return nil }
                if abs(point.y - 500) < 1e-9 { return SIMD3(20, 10, 40) }
                if abs(point.y - 530) < 1e-9 { return SIMD3(20, 13, 40) }
                return nil
            }, allows: { _, _ in true })
            let old = pose(500, 500, yaw: 90, scale: 1.5)
            _ = tick(&tracker, 1_000, 0, visible: old, reading: SIMD3(10, -20, 40))
            let current = pose(500, 530)
            XCTAssertEqual(tick(&tracker, 1_200, 20, visible: current,
                                reading: SIMD3(10 + change, -20, 40)).tracking, current)
            XCTAssertEqual(tracker.preview?.position(at: 1_250), Point2(expectedX, 530))
        }
    }

    func testWeakFieldChangesDoNotStopPreviewAndVerticalObservationIsUnscaled() {
        for (mapped, measured) in [(0.5, -2.0), (2.0, -0.75)] {
            var tracker = VectorResidualTracker(field: { SIMD3(20, 10, 40 + mapped * ($0.x - 500) / 30) },
                                                allows: { _, _ in true })
            _ = tick(&tracker, 1_000, 0, visible: pose(500, 500, scale: 1.5), reading: SIMD3(20, 10, 40))
            let current = pose(520, 500)
            XCTAssertEqual(tick(&tracker, 1_200, 20, visible: current,
                                reading: SIMD3(20, 10, 40 + measured)).tracking, current)
            XCTAssertEqual(tracker.preview?.position(at: 1_250), Point2(525, 500))
        }
    }

    func testMissingOrNonfiniteMapFieldHoldsPreviewAtTheConfirmedTrackingPoint() {
        let absent: [SIMD3<Double>?] = [nil, SIMD3(.nan, 10, 40), SIMD3(20, .infinity, 40)]
        for unavailable in absent {
            for affectedX in [500.0, 520.0] {
                var tracker = VectorResidualTracker(field: { point in
                    point.x == affectedX ? unavailable : SIMD3(20 + (point.x - 500) / 10, 10, 40)
                }, allows: { _, _ in true })
                _ = tick(&tracker, 1_000, 0, visible: pose(500, 500), reading: SIMD3(20, 10, 40))
                let current = pose(520, 500)
                let result = tick(&tracker, 1_200, 20, visible: current, reading: SIMD3(22, 10, 40))
                XCTAssertEqual(result.tracking, current)
                XCTAssertEqual(result.refined, current)
                XCTAssertEqual(tracker.preview?.position(at: 1_250), current.endpoint)
            }
        }
    }

    func testBlockedPriorProjectionHoldsPreviewEvenWhenTheCurrentFixIsReachable() {
        var tracker = VectorResidualTracker(field: { _ in SIMD3(20, 10, 40) }, allows: { a, b in
            !(a.x == 500 && b.x == 530)
        })
        _ = tick(&tracker, 1_000, 0, visible: pose(500, 500, scale: 1.5), reading: SIMD3(20, 10, 40))
        let current = pose(520, 500)
        let result = tick(&tracker, 1_200, 20, visible: current, reading: SIMD3(20, 10, 40))
        XCTAssertEqual(result.tracking, current)
        XCTAssertEqual(result.refined, current)
        XCTAssertEqual(tracker.preview?.position(at: 1_250), current.endpoint)
    }

    func testPreviewWithoutPriorTrackingOrTwoDenseReadingsKeepsExistingBehavior() {
        var noPrior = VectorResidualTracker(field: { _ in nil }, allows: { _, _ in true })
        _ = tick(&noPrior, 1_000, 0, visible: nil, reading: SIMD3(20, 10, 40))
        _ = tick(&noPrior, 1_200, 20, visible: pose(520, 500), reading: SIMD3(22, 10, 40))
        XCTAssertEqual(noPrior.preview?.position(at: 1_250), Point2(525, 500))

        var sparse = VectorResidualTracker(field: { _ in nil }, allows: { _, _ in true })
        _ = tick(&sparse, 1_000, 0, visible: pose(500, 500), reading: SIMD3(20, 10, 40))
        _ = tick(&sparse, 1_100, 10, visible: pose(510, 500))
        _ = tick(&sparse, 1_200, 20, visible: pose(520, 500), reading: SIMD3(22, 10, 40))
        XCTAssertEqual(sparse.preview?.position(at: 1_250), Point2(525, 500))
    }
}
