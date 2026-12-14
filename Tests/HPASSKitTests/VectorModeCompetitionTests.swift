import XCTest
@testable import HPASSKit

final class VectorModeCompetitionTests: XCTestCase {
    private typealias Competition = VectorModeCompetition
    private typealias Fit = SegmentedVectorMatcher.Fit
    private let reading = SIMD3(18.0, -7, 42)

    private func fit(_ x: Double, _ y: Double, rank: Int = 0, score: Double = 1,
                     bias: SIMD3<Double> = .zero, limited: Bool = false) -> Fit {
        Fit(seedIndex: rank, pose: .init(endpoint: Point2(500 + x, y), yawDeg: 0, scale: 1),
            correction: .zero, loss: .init(scoreUT: score, biasUT: bias, biasLimited: limited))
    }

    private func competition(field: ((Point2) -> SIMD3<Double>?)? = nil,
                             allows: @escaping (Point2, Point2) -> Bool = { _, _ in true }) -> Competition {
        Competition(field: field ?? { point in
            self.reading + SIMD3(repeating: point.y == 500 ? 0.0 : 10.0)
        }, allows: allows)
    }

    private func tick(_ state: inout Competition, _ time: Int64, _ x: Double, _ count: Int,
                      fits: [Fit]? = nil, costs: [Double]? = nil, magnetic: Bool = true,
                      veto: Bool = false, segment: Int = 0,
                      measured: SIMD3<Double>? = nil) -> Competition.Decision? {
        let candidates = fits ?? [fit(x, 500), fit(x, 900, rank: 1)]
        return state.update(tMs: time, position: Point2(x, 0), count: count,
                            sample: magnetic ? LocalVectorSample(tMs: time, field: measured ?? reading,
                                                                 segment: segment) : nil,
                            fits: candidates, costs: costs ?? candidates.indices.map { 4 * Double($0) }, veto: veto)
    }

    private func establish(_ state: inout Competition) {
        for i in 0...3 {
            let decision = tick(&state, Int64(i) * 200, Double(i) * 35, i)
            XCTAssertEqual(decision?.evidenceCount, i)
            XCTAssertEqual(decision?.accepted, i == 3)
            if i < 3 {
                XCTAssertNil(decision?.offer)
            } else {
                XCTAssertEqual(decision?.offer?.pose.endpoint, Point2(605, 500))
            }
        }
    }

    func testOnlyLaterSamplesAtThirtyFiveCentimetreSlotsBuildEvidence() {
        var state = competition()
        let first = tick(&state, 0, 0, 0)
        XCTAssertEqual(first?.evidenceCount, 0)
        XCTAssertEqual(first?.raw.seedIndex, 0)
        XCTAssertEqual(first?.raw.pose, first?.local.pose)
        XCTAssertNil(first?.offer)

        let beforeSlot = tick(&state, 100, 34, 0)
        XCTAssertEqual(beforeSlot?.evidenceCount, 0)
        XCTAssertFalse(beforeSlot?.accepted ?? true)
        XCTAssertEqual(tick(&state, 200, 35, 1)?.evidenceCount, 1)
        XCTAssertEqual(tick(&state, 400, 70, 2)?.evidenceCount, 2)
        let accepted = tick(&state, 600, 105, 3)
        XCTAssertEqual(accepted?.evidenceCount, 3)
        XCTAssertTrue(accepted?.accepted ?? false)
        XCTAssertEqual(accepted?.offer?.pose.endpoint, Point2(605, 500))
    }

    func testPathBankOptInDoesNotChangeItsRankedOrGuardedResult() {
        func field(_ point: Point2) -> SIMD3<Double>? {
            reading + SIMD3(repeating: point.y == 500 ? 0 : 10)
        }
        var reference = VectorPathBank(field: field, allows: { _, _ in true }, adaptive: true)
        var bank = VectorPathBank(field: field, allows: { _, _ in true }, adaptive: true, modeCompetition: true)
        for i in 0...6 {
            let t = Int64(200 * i)
            let point = Point2(Double(i) * 35, 0)
            let samples = LocalVectorSample(tMs: t, field: reading, segment: 0)
            let fits = i == 0 ? [fit(0, 500), fit(0, 900, rank: 1, score: 4)] : []
            let a = reference.update(tMs: t, position: point, count: i, proposals: fits, sample: samples,
                                     segment: 0, alias: i == 6)
            let b = bank.update(tMs: t, position: point, count: i, proposals: fits, sample: samples,
                                segment: 0, alias: i == 6)
            XCTAssertNil(reference.modeDecision)
            XCTAssertEqual(reference.activeCount, bank.activeCount)
            XCTAssertEqual(a.ranked?.pose, b.ranked?.pose)
            XCTAssertEqual(a.guarded?.pose, b.guarded?.pose)
            if i == 3 { XCTAssertNotNil(bank.modeDecision?.offer) }
            if i == 6 { XCTAssertNil(bank.modeDecision) }
        }
    }

    func testStationaryWaitCannotReuseStaleEvidence() {
        var state = competition()
        establish(&state)
        for i in 1...17 {
            _ = tick(&state, 600 + 500 * Int64(i), 105, 3)
        }
        let next = tick(&state, 9300, 140, 4)
        XCTAssertEqual(next?.evidenceCount, 1)
        XCTAssertNil(next?.offer)
    }

    func testTravellingWithoutAnIncreasedStepCountCannotConfirm() {
        var state = competition()
        for i in 0...3 {
            let decision = tick(&state, Int64(i) * 200, Double(i) * 35, 8)
            XCTAssertEqual(decision?.accepted, false)
            XCTAssertNil(decision?.offer)
        }
    }

    func testCandidateNeedsAnObservedRemoteCompetitor() {
        for rivalHeight in [nil, 720.0, 900.0] as [Double?] {
            var state = competition(field: { point in
                if point.y == 500 { return self.reading }
                if point.y == 720 { return self.reading + SIMD3(repeating: 10.0) }
                return nil
            })
            for i in 0...3 {
                let x = Double(i) * 35
                var candidates = [fit(x, 500)]
                if let rivalHeight { candidates.append(fit(x, rivalHeight, rank: 1)) }
                let decision = tick(&state, Int64(i) * 200, x, i, fits: candidates)
                XCTAssertEqual(decision?.accepted, false)
                XCTAssertNil(decision?.offer)
            }
        }
    }

    func testStrongestRemotePredictionChallengesTheLeader() {
        var state = competition(field: { point in
            let residual = point.y == 900 ? 10.0 : 1.0
            return self.reading + SIMD3(repeating: residual)
        })
        for i in 0...3 {
            let x = Double(i) * 35
            let candidates = [fit(x, 500), fit(x, 900, rank: 1), fit(x, 1300, rank: 2)]
            let decision = tick(&state, Int64(i) * 200, x, i, fits: candidates)
            XCTAssertEqual(decision?.accepted, false)
            XCTAssertNil(decision?.offer)
        }
    }

    func testSmallUpstreamCostLeadAndPoorCurrentFitPreventAnOffer() {
        for (costs, score, limited) in [([0.0, 1.0], 1.0, false),
                                        ([0.0, 4.0], 8.0, false),
                                        ([0.0, 4.0], 1.0, true)] {
            var state = competition()
            for i in 0..<3 {
                _ = tick(&state, Int64(i) * 200, Double(i) * 35, i)
            }
            let candidates = [fit(105, 500, score: score, limited: limited), fit(105, 900, rank: 1)]
            let decision = tick(&state, 600, 105, 3, fits: candidates, costs: costs)
            XCTAssertEqual(decision?.accepted, false)
            XCTAssertNil(decision?.offer)
        }
    }

    func testACurrentBiasCannotRepairTheAlreadyObservedSlot() {
        var state = competition(field: { point in
            if point.y != 500 { return self.reading + SIMD3(repeating: 12.0) }
            return self.reading + SIMD3(0.0, 0, point.x >= 600 ? 14 : 0)
        })
        for i in 0..<3 {
            _ = tick(&state, Int64(i) * 200, Double(i) * 35, i)
        }
        let fits = [fit(105, 500, bias: SIMD3(0.0, 0, -7)), fit(105, 900, rank: 1)]
        let decision = tick(&state, 600, 105, 3, fits: fits)
        XCTAssertEqual(decision?.accepted, false)
        XCTAssertNil(decision?.offer)
    }

    func testAnOlderCalibratedPredictionValidatesBeforeTheCurrentFitIsInstalled() {
        var state = competition(field: { point in
            if point.y != 500 { return self.reading + SIMD3(repeating: 12.0) }
            return self.reading + SIMD3(0.0, 0, 14)
        })
        for i in 0..<3 {
            let x = Double(i) * 35
            let fits = [fit(x, 500, bias: SIMD3(0.0, 0, -7)), fit(x, 900, rank: 1)]
            _ = tick(&state, Int64(i) * 200, x, i, fits: fits)
        }
        let decision = tick(&state, 600, 105, 3)
        XCTAssertTrue(decision?.accepted ?? false)
        XCTAssertEqual(decision?.offer?.loss.biasUT, SIMD3<Double>.zero)
    }

    func testSilenceVetoAndAnEmptyPoolRequireACompletelyFreshComparison() {
        let cases: [(magnetic: Bool, veto: Bool, fits: [Fit]?)] =
            [(false, false, nil), (true, true, nil), (true, false, [])]
        for item in cases {
            var state = competition()
            establish(&state)
            XCTAssertNil(tick(&state, 700, 110, 4, fits: item.fits, magnetic: item.magnetic, veto: item.veto))
            for i in 0...3 {
                let decision = tick(&state, 800 + Int64(i) * 200, 120 + Double(i) * 35, 5 + i)
                XCTAssertEqual(decision?.evidenceCount, i)
                XCTAssertEqual(decision?.accepted, i == 3)
                if i < 3 { XCTAssertNil(decision?.offer) }
            }
        }
    }

    func testSparseReturnCannotBorrowPreOutageEvidenceAndResetDropsTheOffer() {
        var state = competition()
        establish(&state)
        let returned = tick(&state, 1501, 115, 4)
        XCTAssertFalse(returned?.accepted ?? false)
        XCTAssertNil(returned?.offer)

        state.reset()
        XCTAssertEqual(tick(&state, 1700, 150, 5)?.evidenceCount, 0)
    }

    func testHoldingAnOfferBetweenSlotsCannotRenewItsClock() {
        var state = competition()
        establish(&state)
        let held = tick(&state, 800, 110, 4)
        XCTAssertEqual(held?.offer?.pose.endpoint, Point2(610, 500))
        XCTAssertEqual(held?.accepted, false)
        for t in [1300, 1800, 2300] as [Int64] {
            XCTAssertFalse(tick(&state, t, 111, 4)?.accepted ?? true)
        }
        let expired = tick(&state, 2601, 112, 4)
        XCTAssertEqual(expired?.accepted, false)
        XCTAssertNil(expired?.offer)
    }

    func testTheTravelLimitStillAppliesWhenLaterPredictionsCanHoldButCannotRenew() {
        var state = competition()
        establish(&state)
        let costs = [0.0, 1.5]
        for (time, x, count) in [(Int64(800), 205.0, 4), (1000, 305.0, 5)] {
            let held = tick(&state, time, x, count, costs: costs)
            XCTAssertEqual(held?.accepted, false)
            XCTAssertEqual(held?.offer?.pose.endpoint, Point2(500 + x, 500))
        }
        let expired = tick(&state, 1100, 306, 6, costs: costs)
        XCTAssertEqual(expired?.accepted, false)
        XCTAssertNil(expired?.offer)
    }

    func testWallInterruptsThePriorProjectionEvenWhenTheNewEndpointIsWalkable() {
        var state = competition(allows: { start, end in
            !(start.y == 500 && end.y == 500 && start.x < 600 && end.x >= 600)
        })
        for i in 0..<3 {
            _ = tick(&state, Int64(i) * 200, Double(i) * 35, i)
        }
        let decision = tick(&state, 600, 105, 3)
        XCTAssertFalse(decision?.accepted ?? true)
        XCTAssertNil(decision?.offer)
    }

    func testRemoteModeSwitchCannotInheritThePreviousOffer() {
        var state = competition()
        establish(&state)
        let switched = tick(&state, 800, 115, 4, fits: [fit(115, 900, rank: 1), fit(115, 500)],
                            measured: reading + SIMD3(repeating: 10.0))
        XCTAssertEqual(switched?.raw.pose.endpoint, Point2(615, 900))
        XCTAssertEqual(switched?.evidenceCount, 0)
        XCTAssertNil(switched?.offer)
    }
}
