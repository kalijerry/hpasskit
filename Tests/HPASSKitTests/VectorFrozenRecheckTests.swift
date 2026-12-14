import XCTest
@testable import HPASSKit

final class VectorFrozenRecheckTests: XCTestCase {
    private typealias Recheck = VectorFrozenRecheck
    private typealias Fit = Recheck.Fit
    private let magnetic = SIMD3(26.0, -5, 40)

    private func fit(_ x: Double = 500, _ y: Double = 500, yaw: Double = 0, scale: Double = 1,
                     score: Double = 2, bias: SIMD3<Double> = .zero, limited: Bool = false, rank: Int = 0) -> Fit {
        Fit(seedIndex: rank, pose: .init(endpoint: Point2(x, y), yawDeg: yaw, scale: scale),
            correction: .init(yawDeg: 3, scale: 0.04), loss: .init(scoreUT: score, biasUT: bias, biasLimited: limited))
    }

    private func recheck(allows: @escaping (Point2, Point2) -> Bool = { _, _ in true }) -> Recheck {
        Recheck(field: { _ in self.magnetic }, allows: allows)
    }

    private func tick(_ recheck: inout Recheck, _ time: Int64, _ x: Double, _ strides: Int, arc: Double? = nil,
                      visible: Fit? = nil, leader: Fit? = nil, challenged: Bool = false, magnetic: Bool = true,
                      gap: Bool = false, valid: Bool = true, veto: Bool = false, sampleTime: Int64? = nil) -> Fit? {
        let sample = magnetic ? LocalVectorSample(tMs: sampleTime ?? time, field: self.magnetic, segment: 0) : nil
        return recheck.update(tMs: time, position: Point2(x, 0), arc: arc ?? x, strides: strides, leader: leader,
                              challenged: challenged, visible: visible, sample: sample, valid: valid, veto: veto, gap: gap)
    }

    private func match(_ recheck: inout Recheck, _ time: Int64, _ x: Double, _ strides: Int, gap: Bool = false) -> Fit? {
        tick(&recheck, time, x, strides, leader: fit(500 + x), gap: gap)
    }

    private func establish(_ recheck: inout Recheck) {
        XCTAssertNotNil(tick(&recheck, 0, 0, 0, visible: fit()))
        XCTAssertNil(match(&recheck, 300, 20, 1, gap: true))
        XCTAssertNil(match(&recheck, 600, 40, 2))
        XCTAssertEqual(match(&recheck, 900, 60, 3)?.pose.endpoint, Point2(560, 500))
    }

    private func bankTick(_ bank: inout VectorPathBank, _ step: Int, proposals: [Fit] = []) -> VectorPathBank.Decisions {
        let t = Int64(step) * 250
        let sample = LocalVectorSample(tMs: t, field: magnetic, segment: 0)
        return bank.update(tMs: t, position: Point2(Double(step) * 40, 0), count: step,
                           proposals: proposals, sample: sample, segment: 0)
    }

    func testFrozenChallengerUsesDistanceAndCostBeforeAnyCommonEvidence() {
        let cases: [(distance: Double, cost: Double, challenged: Bool)] = [
            (220, 0.5, false), (221, 1, true), (221, 1.01, false),
        ]
        for (distance, cost, challenged) in cases {
            var bank = VectorPathBank(field: { _ in self.magnetic }, allows: { _, _ in true })
            XCTAssertTrue(bank.frozenChallenged)
            let result = bankTick(&bank, 0, proposals: [fit(score: 0), fit(500, 500 + distance, score: cost, rank: 1)])
            XCTAssertEqual(result.ranked?.seedIndex, 0)
            XCTAssertEqual(bank.frozenChallenged, challenged, "distance \(distance), cost \(cost)")
        }
    }

    func testFrozenChallengerRequiresTwoCommonSamplesAndAStrictRivalMargin() {
        let cases: [(leader: Double, rival: Double?, challenged: Bool)] = [
            (2, 1, true), (2.5, 2, false), (5, 4, false), (5.01, 4, true), (2, nil, false),
        ]
        for (leaderError, rivalError, challenged) in cases {
            var bank = VectorPathBank(field: { point in
                let error: Double? = point.y == 500 ? leaderError : rivalError
                return error.map { self.magnetic + SIMD3(repeating: $0) }
            }, allows: { _, _ in true })
            _ = bankTick(&bank, 0, proposals: [fit(score: 0), fit(500, 800, score: 6, rank: 1)])
            let first = bankTick(&bank, 1)
            XCTAssertEqual(first.ranked?.seedIndex, 0)
            XCTAssertFalse(bank.frozenChallenged)
            let second = bankTick(&bank, 2)
            XCTAssertEqual(second.ranked?.seedIndex, 0)
            XCTAssertEqual(bank.frozenChallenged, challenged)
        }
    }

    func testAdaptiveComparisonExpiresDuringSilenceWithoutWaitingForACallback() {
        var bank = VectorPathBank(field: { point in
            self.magnetic + SIMD3(repeating: point.y == 500 ? 2.0 : 1.0)
        }, allows: { _, _ in true }, adaptive: true, motionBranches: false)
        _ = bankTick(&bank, 0, proposals: [fit(score: 0), fit(500, 800, score: 6, rank: 1)])
        _ = bankTick(&bank, 1)
        _ = bankTick(&bank, 2)
        XCTAssertTrue(bank.frozenChallenged)
        _ = bank.update(tMs: 1300, position: Point2(80, 0), count: 2, proposals: [], sample: nil, segment: 0)
        XCTAssertTrue(bank.frozenChallenged)
        _ = bank.update(tMs: 1301, position: Point2(80, 0), count: 2, proposals: [], sample: nil, segment: 0)
        XCTAssertFalse(bank.frozenChallenged)
        XCTAssertEqual(bank.activeCount, 2)
    }

    func testAQualifiedVisibleFixIsRequiredAndMustPrecedeTheGap() {
        var state = recheck()
        XCTAssertNil(match(&state, 0, 0, 0, gap: true))
        XCTAssertNil(match(&state, 200, 20, 1))
        let visible = fit(520, score: 1.5, rank: 8)
        let selected = tick(&state, 400, 20, 1, visible: visible, challenged: true, gap: true)
        XCTAssertEqual(selected?.pose, visible.pose)
        XCTAssertEqual(selected?.seedIndex, visible.seedIndex)
        XCTAssertEqual(selected?.loss.scoreUT, visible.loss.scoreUT)
        for i in 2...5 {
            XCTAssertNil(match(&state, Int64(i) * 250, Double(i) * 20, i))
        }
    }

    func testSpacingAndFrozenTransformAndBiasChooseTheProjectedEndpoint() throws {
        // A 90° rotation of the observed field is (5, 26, 40).
        var state = Recheck(field: { _ in SIMD3(3, 25, 43) }, allows: { _, _ in true })
        let visible = fit(yaw: 90, scale: 1.25, bias: SIMD3(2, 1, -3), rank: 8)
        _ = tick(&state, 0, 0, 0, visible: visible)
        for (t, x, strides) in [(Int64(200), 20.0, 1), (400, 38, 2), (600, 55, 3)] {
            XCTAssertNil(tick(&state, t, x, strides, leader: fit(530, 500 + 1.25 * x, yaw: 110), gap: t == 200))
        }
        let result = try XCTUnwrap(tick(&state, 800, 56, 3, leader: fit(530, 570, yaw: 110, bias: SIMD3(1, 0, 0))))
        XCTAssertEqual(result.pose.endpoint.x, 500, accuracy: 1e-12)
        XCTAssertEqual(result.pose.endpoint.y, 570, accuracy: 1e-12)
        XCTAssertEqual(result.pose.yawDeg, visible.pose.yawDeg)
        XCTAssertEqual(result.pose.scale, visible.pose.scale)
        XCTAssertEqual(result.seedIndex, visible.seedIndex)
        XCTAssertEqual(result.correction, visible.correction)
        XCTAssertEqual(result.loss.biasUT, visible.loss.biasUT)
    }

    func testNoSampleCanBridge350msAndAnExpiredBridgeMustRebuildEvidence() {
        var state = recheck()
        establish(&state)
        XCTAssertEqual(tick(&state, 1250, 65, 3, magnetic: false)?.pose.endpoint, Point2(565, 500))
        XCTAssertNil(tick(&state, 1251, 70, 3, magnetic: false))
        XCTAssertNil(match(&state, 1300, 80, 4))
        XCTAssertNil(match(&state, 1400, 100, 5))
        XCTAssertEqual(match(&state, 1500, 120, 6)?.pose.endpoint, Point2(620, 500))
    }

    func testRepeatedGapsAndTheSixEvidenceCapRequireFreshMotion() {
        var state = recheck()
        establish(&state)
        XCTAssertNil(match(&state, 1000, 80, 4, gap: true))
        XCTAssertNil(match(&state, 1100, 100, 5))
        XCTAssertNotNil(match(&state, 1200, 120, 6))
        for i in 1...6 {
            let result = match(&state, 1200 + Int64(i) * 100, 120 + Double(i) * 20, 6)
            if i == 6 { XCTAssertNil(result) }
        }
        XCTAssertNotNil(match(&state, 1900, 260, 7))
    }

    func testIncompatibleLeaderOrFailedFieldClearsProofButKeepsTheRoot() {
        let candidates: [(name: String, leader: Fit?, challenged: Bool)] = [
            ("missing", nil, false), ("far", fit(681), false), ("yaw", fit(580, yaw: -26), false),
            ("fit", fit(580, score: 6.01), false), ("clipped", fit(580, limited: true), false),
            ("wall", fit(580, 550), false), ("challenged", fit(580), true),
        ]
        var root = recheck(allows: { _, end in end.y != 550 })
        establish(&root)
        for (name, leader, challenged) in candidates {
            var state = root
            XCTAssertNil(tick(&state, 1000, 80, 4, leader: leader, challenged: challenged), name)
            XCTAssertNil(match(&state, 1100, 100, 5), name)
            XCTAssertNil(match(&state, 1200, 120, 6), name)
            XCTAssertNotNil(match(&state, 1300, 140, 7), name)
        }

        let invalidFields: [SIMD3<Double>?] = [nil, magnetic + SIMD3(6.01, 6.01, 6.01)]
        for failed in invalidFields {
            var state = Recheck(field: { $0.x == 580 ? failed : self.magnetic }, allows: { _, _ in true })
            establish(&state)
            XCTAssertNil(match(&state, 1000, 80, 4))
            XCTAssertNil(match(&state, 1100, 100, 5))
            XCTAssertNil(match(&state, 1200, 120, 6))
            XCTAssertNotNil(match(&state, 1300, 140, 7))
        }
    }

    func testProjectionChecksTheWallEvenInSilenceAndANewFixCanTakeOver() {
        var state = recheck(allows: { a, b in a.x >= 575 || b.x < 575 })
        establish(&state)
        XCTAssertNil(tick(&state, 1000, 80, 4, magnetic: false))
        XCTAssertNil(match(&state, 1100, 100, 5))
        XCTAssertNil(match(&state, 1200, 120, 6))
        XCTAssertNil(match(&state, 1300, 140, 7))
        let replacement = fit(700, rank: 3)
        XCTAssertEqual(tick(&state, 1400, 150, 8, visible: replacement, gap: true)?.pose, replacement.pose)
    }

    func testRootAgeAndTravelLimitsAreInclusiveAndCannotBeRenewedByRechecks() {
        var byTime = recheck()
        establish(&byTime)
        var byTravel = byTime
        for i in 1...5 { XCTAssertNotNil(match(&byTime, 900 + Int64(i) * 600, 60 + Double(i) * 20, 3 + i)) }
        XCTAssertNotNil(match(&byTime, 4000, 180, 9))
        XCTAssertNil(match(&byTime, 4001, 180, 9))

        for (time, x, strides) in [(Int64(1200), 160.0, 4), (1500, 260, 5), (1800, 350, 6)] {
            XCTAssertNotNil(match(&byTravel, time, x, strides))
        }
        XCTAssertNil(match(&byTravel, 1900, 351, 7))
    }

    func testVetoAndInvalidFramesWinOverVisibleAndClearTheOldRoot() {
        for veto in [true, false] {
            var state = recheck()
            establish(&state)
            XCTAssertNil(tick(&state, 1000, 80, 4, visible: fit(580), gap: true, valid: veto, veto: veto))
            for i in 5...8 { XCTAssertNil(match(&state, 1000 + Int64(i - 4) * 100, Double(i) * 20, i)) }
        }
    }

    func testInvalidMotionAndOverflowCannotProduceACorrection() {
        var root = recheck()
        establish(&root)
        var badArc = root, badPosition = root, badCount = root, futureSample = root
        XCTAssertNil(tick(&badArc, 1000, 80, 4, arc: .infinity, leader: fit(580)))
        XCTAssertNil(tick(&badPosition, 1000, .nan, 4, arc: 80, leader: fit(580)))
        XCTAssertNil(tick(&badCount, 1000, 80, -1, leader: fit(580)))
        XCTAssertNil(tick(&futureSample, 1000, 80, 4, leader: fit(580), sampleTime: 1001))
        XCTAssertNil(match(&root, 900, 80, 4))
        var extreme = recheck()
        XCTAssertNotNil(tick(&extreme, .min, 0, 0, visible: fit()))
        XCTAssertNil(match(&extreme, .max, 20, 1, gap: true))
    }
}
