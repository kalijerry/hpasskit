import XCTest
@testable import HPASSKit

final class VectorTrackConfidenceTests: XCTestCase {
    private typealias Confidence = VectorTrackConfidence

    private func send(
        _ confidence: inout Confidence, at time: Int64, x: Double, count: Int,
        verdict: Int = 0, gap: Double? = 0, error: Double? = 3, sigma: Double = 55,
        innovation: Double = 30, bias: Double = 2, supported: Bool = true,
        localOffset: Double? = 0, checked: Point2? = nil, anchor: Point2? = nil, active: Bool = true
    ) -> Point2? {
        let point = Point2(x, 0)
        let transition = active ? VectorPosteriorTracker.Transition(
            verdict: verdict, errorUT: error, innovation: innovation, point: point,
            sigma: sigma, biasNorm: bias, supported: supported
        ) : nil
        return confidence.update(
            tMs: time, position: point, count: count, anchor: anchor,
            leader: gap.map { Point2(x, $0) }, local: localOffset.map { Point2(x + $0, 0) },
            checked: checked, transition: transition
        )
    }

    private func establish(_ confidence: inout Confidence, gap: Double = 0) {
        XCTAssertNil(send(&confidence, at: 0, x: 0, count: 0, active: false))
        XCTAssertNil(send(&confidence, at: 100, x: 30, count: 1, verdict: 1, gap: gap))
        XCTAssertNil(send(&confidence, at: 200, x: 65, count: 2, verdict: 1, gap: gap))
        XCTAssertEqual(send(&confidence, at: 300, x: 100, count: 3, verdict: 1, gap: gap), Point2(100, 0))
    }

    func testNoTransitionPreservesCheckedFirstFixAndClearsAuthorization() {
        var confidence = Confidence(allows: { _, _ in true })
        let checked = Point2(0, 7)
        XCTAssertEqual(send(&confidence, at: 0, x: 0, count: 0, checked: checked,
                            anchor: Point2(0, 10), active: false), checked)
        for step in 1...2 {
            XCTAssertNil(send(&confidence, at: Int64(step) * 100, x: Double(step) * 35,
                              count: step, verdict: 1))
        }
        XCTAssertEqual(send(&confidence, at: 300, x: 105, count: 3, verdict: 1), Point2(105, 0))
        XCTAssertNil(send(&confidence, at: 400, x: 140, count: 4, verdict: 1, active: false))
        XCTAssertNil(send(&confidence, at: 500, x: 175, count: 5, verdict: 1))
    }

    func testNeedsDistanceSpacedWinsOverSeventyCentimetresWithStepAdvance() {
        var confidence = Confidence(allows: { _, _ in true })
        XCTAssertNil(send(&confidence, at: 0, x: 0, count: 0, active: false))
        // Several readings within one slot cannot vote independently.
        for step in 1...5 {
            XCTAssertNil(send(&confidence, at: Int64(step) * 100, x: Double(step) * 4,
                              count: 1, verdict: 1))
        }
        // The first accepted vote is at x=4. At x=54 only 50 cm separates
        // the first and latest votes. At x=79 the span qualifies, but no step has advanced.
        for (time, x) in [(600, 29.0), (700, 54.0), (800, 79.0)] {
            XCTAssertNil(send(&confidence, at: Int64(time), x: x, count: 1, verdict: 1))
        }
        XCTAssertNil(send(&confidence, at: 900, x: 103.9, count: 2, verdict: 1))
        XCTAssertEqual(send(&confidence, at: 1000, x: 104, count: 2, verdict: 1), Point2(104, 0))
    }

    func testNeedsMoreWinsThanLossesBeforeExtending() {
        var confidence = Confidence(allows: { _, _ in true })
        XCTAssertNil(send(&confidence, at: 0, x: 0, count: 0, active: false))
        for step in 1...6 {
            XCTAssertNil(send(&confidence, at: Int64(step) * 100, x: Double(step) * 40,
                              count: step, verdict: step <= 3 ? -1 : 1))
        }
        XCTAssertEqual(send(&confidence, at: 700, x: 280, count: 7, verdict: 1), Point2(280, 0))
    }

    func testExpiredWinsCannotBeUsedToEstablishAContinuation() {
        var confidence = Confidence(allows: { _, _ in true })
        XCTAssertNil(send(&confidence, at: 0, x: 0, count: 0, active: false))
        XCTAssertNil(send(&confidence, at: 100, x: 30, count: 1, verdict: 1))
        XCTAssertNil(send(&confidence, at: 200, x: 65, count: 2, verdict: 1))
        XCTAssertNil(send(&confidence, at: 6301, x: 100, count: 3, verdict: 1))
        XCTAssertNil(send(&confidence, at: 6401, x: 135, count: 4, verdict: 1))
        XCTAssertEqual(send(&confidence, at: 6501, x: 170, count: 5, verdict: 1), Point2(170, 0))
    }

    func testStationaryWinningSamplesDoNotRenewAShortGrant() {
        var confidence = Confidence(allows: { _, _ in true })
        // A 130 cm leader gap allows the short grant, and excludes the longer hold.
        establish(&confidence, gap: 130)
        for time in [Int64(900), 1500, 2000, 2300] {
            XCTAssertEqual(send(&confidence, at: time, x: 100, count: 3, verdict: 1, gap: 130), Point2(100, 0))
        }
        XCTAssertNil(send(&confidence, at: 2301, x: 100, count: 3, verdict: 1, gap: 130))
    }

    func testTwoContradictionsProtectADistantFixUntilANewWin() {
        var confidence = Confidence(allows: { _, _ in true })
        establish(&confidence)
        let local = Point2(100, 0), distant = Point2(200, 0)
        XCTAssertEqual(send(&confidence, at: 400, x: 100, count: 3, verdict: -1, checked: distant), local)
        XCTAssertEqual(send(&confidence, at: 500, x: 100, count: 3, verdict: -1, checked: distant), distant)
        XCTAssertEqual(send(&confidence, at: 600, x: 100, count: 3, error: nil, checked: distant), distant)
        XCTAssertEqual(send(&confidence, at: 700, x: 100, count: 3, checked: Point2(199, 0)), local)
        XCTAssertEqual(send(&confidence, at: 800, x: 100, count: 3), local)
        XCTAssertEqual(send(&confidence, at: 900, x: 100, count: 3, verdict: 1, checked: distant), local)
    }

    func testBetweenSlotRenewalRequiresBothDistanceAndAnotherStep() {
        for steps in [3, 4] {
            var confidence = Confidence(allows: { _, _ in true })
            establish(&confidence)
            _ = send(&confidence, at: 500, x: 125, count: 3)
            _ = send(&confidence, at: 600, x: 130, count: steps, verdict: 1)
            let result = send(&confidence, at: 3400, x: 130, count: steps)
            XCTAssertEqual(result, steps == 4 ? Point2(130, 0) : nil)
        }
    }

    func testShortGrantCannotExceedTravelLimitEvenWithTimeRemaining() {
        var confidence = Confidence(allows: { _, _ in true })
        establish(&confidence, gap: 130)
        XCTAssertEqual(send(&confidence, at: 500, x: 200, count: 4, gap: 130), Point2(200, 0))
        XCTAssertEqual(send(&confidence, at: 700, x: 300, count: 5, gap: 130), Point2(300, 0))
        XCTAssertNil(send(&confidence, at: 900, x: 301, count: 5, gap: 130))
    }

    func testLongerHoldRequiresPersistentAgreementAndBoundedCorrection() {
        var confidence = Confidence(allows: { _, _ in true })
        establish(&confidence)
        // Past the short time budget, retain only while sufficiently many nearby
        // leader updates and a bounded innovation support the extension.
        XCTAssertEqual(send(&confidence, at: 900, x: 125, count: 4, error: 7), Point2(125, 0))
        XCTAssertEqual(send(&confidence, at: 1500, x: 150, count: 5, error: 7), Point2(150, 0))
        XCTAssertEqual(send(&confidence, at: 2350, x: 175, count: 6, error: 7), Point2(175, 0))
        XCTAssertNil(send(&confidence, at: 2450, x: 180, count: 6, error: 7, innovation: 76))
        XCTAssertNil(send(&confidence, at: 2550, x: 185, count: 6, error: 7, bias: 8))
        XCTAssertNil(send(&confidence, at: 2650, x: 190, count: 6, error: 7, sigma: 100))
        XCTAssertEqual(send(&confidence, at: 3300, x: 200, count: 7, error: 7), Point2(200, 0))
        XCTAssertNil(send(&confidence, at: 3301, x: 200, count: 7, error: 7))
    }

    func testNeedsCurrentUsableLocalEstimateAndLeaderConnection() {
        var confidence = Confidence(allows: { _, _ in true })
        establish(&confidence)
        XCTAssertNil(send(&confidence, at: 400, x: 110, count: 3, gap: nil))
        XCTAssertNil(send(&confidence, at: 500, x: 120, count: 3, supported: false))
        XCTAssertNil(send(&confidence, at: 600, x: 130, count: 3, localOffset: nil))
        XCTAssertNil(send(&confidence, at: 700, x: 140, count: 4, localOffset: 1))
        XCTAssertEqual(send(&confidence, at: 800, x: 150, count: 4), Point2(150, 0))

        var divided = Confidence(allows: { ($0.y < 50) == ($1.y < 50) })
        XCTAssertNil(send(&divided, at: 0, x: 0, count: 0, active: false))
        for step in 1...3 {
            XCTAssertNil(send(&divided, at: Int64(step) * 100, x: Double(step) * 35,
                              count: step, verdict: 1, gap: 80))
        }
        XCTAssertEqual(send(&divided, at: 400, x: 115, count: 3), Point2(115, 0))
    }

    func testUncertainEstimateFarFromLeaderFallsBackToAnchor() {
        var confidence = Confidence(allows: { _, _ in true })
        XCTAssertNil(send(&confidence, at: 0, x: 0, count: 0, active: false))
        let anchor = Point2(0, 230)
        XCTAssertEqual(send(&confidence, at: 100, x: 10, count: 0, gap: 230, error: nil,
                            checked: Point2(10, 0), anchor: anchor), anchor)
        XCTAssertNil(send(&confidence, at: 200, x: 20, count: 0, gap: 230, sigma: 66,
                          checked: Point2(20, 0)))
        XCTAssertEqual(send(&confidence, at: 300, x: 30, count: 0, gap: 230, sigma: 65,
                            checked: Point2(30, 0)), Point2(30, 0))
    }

    func testPublicationBarrierUsesLastAcceptedPointAndExpires() {
        var confidence = Confidence(allows: { ($0.x < 150) == ($1.x < 150) })
        let initial = Point2(100, 0)
        let across = Point2(160, 0)
        XCTAssertEqual(send(&confidence, at: 100, x: 0, count: 0, checked: initial, active: false), initial)
        XCTAssertNil(send(&confidence, at: 200, x: 20, count: 0, checked: across, active: false))
        XCTAssertNil(send(&confidence, at: 600, x: 30, count: 1, checked: across, active: false))
        XCTAssertEqual(send(&confidence, at: 601, x: 30, count: 1, checked: across, active: false), across)
        XCTAssertNil(send(&confidence, at: 700, x: 35, count: 1, checked: Point2(461, 0), active: false))
        XCTAssertEqual(send(&confidence, at: 800, x: 40, count: 2, checked: Point2(460, 0), active: false),
                       Point2(460, 0))
    }

    func testSilentSegmentChangeClearsTheLastPublicationBarrier() {
        var confidence = Confidence(allows: { _, _ in true })
        let old = Point2(50, 0)
        let new = Point2(500, 0)
        XCTAssertEqual(confidence.update(tMs: 100, position: .zero, count: 0, anchor: old, leader: nil,
                                         local: nil, checked: old, transition: nil, segment: 0), old)
        XCTAssertNil(confidence.update(tMs: 200, position: .zero, count: 0, anchor: nil, leader: nil,
                                       local: nil, checked: nil, transition: nil, segment: 1))
        XCTAssertEqual(confidence.update(tMs: 300, position: .zero, count: 0, anchor: new, leader: nil,
                                         local: nil, checked: new, transition: nil, segment: 1), new)
    }

    func testPublicationHandlesClockOverflowWithoutBlockingNewEpoch() {
        var confidence = Confidence(allows: { _, _ in false })
        let initial = Point2(1, 2)
        let later = Point2(100, 100)
        XCTAssertEqual(send(&confidence, at: .min, x: 0, count: 0, checked: initial, active: false), initial)
        XCTAssertEqual(send(&confidence, at: .max, x: 0, count: 0, checked: later, active: false), later)
    }
}
