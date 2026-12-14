import XCTest
@testable import HPASSKit

final class VectorPathBankTests: XCTestCase {
    private typealias Bank = VectorPathBank
    private typealias Fit = Bank.Fit

    private func field(_ point: Point2) -> SIMD3<Double> {
        let offset = point.x - 600
        let rival: Double = point.y >= 900 ? 12 : 0
        return SIMD3(26 + 0.025 * offset + rival, -5 + 0.007 * offset - rival, 40 + 0.015 * offset + rival)
    }

    private func fit(_ x: Double = 600, _ y: Double = 700, score: Double = 1, rank: Int = 1,
                     bias: SIMD3<Double> = .zero) -> Fit {
        .init(seedIndex: rank, pose: .init(endpoint: Point2(x, y), yawDeg: 0, scale: 1), correction: .zero,
              loss: .init(scoreUT: score, biasUT: bias, biasLimited: false))
    }

    private func tick(_ bank: inout Bank, _ time: Int64, _ x: Double, _ count: Int,
                      proposals: [Fit] = [], magnetic: Bool = true, sampleTime: Int64? = nil,
                      segment: Int = 0, spike: Bool = false, veto: Bool = false, alias: Bool = false,
                      valid: Bool = true) -> Bank.Decisions {
        let actual = field(Point2(600 + x, 700))
        let reading = spike ? actual + SIMD3(-14, 14, -14) : actual
        let sample = magnetic ? LocalVectorSample(tMs: sampleTime ?? time, field: reading, segment: segment) : nil
        return bank.update(tMs: time, position: Point2(x, 0), count: count, proposals: proposals, sample: sample,
                           valid: valid, segment: segment, veto: veto, alias: alias)
    }

    private func establish(_ bank: inout Bank) {
        let first = tick(&bank, 0, 0, 0, proposals: [fit(), fit(600, 1_100, score: 2, rank: 2)])
        XCTAssertEqual(first.ranked?.seedIndex, 1)
        XCTAssertNil(first.guarded)
        for i in 1...4 {
            let result = tick(&bank, Int64(i) * 250, Double(i) * 40, i)
            XCTAssertEqual(result.ranked?.pose.endpoint, Point2(600 + Double(i) * 40, 700))
            XCTAssertEqual(result.guarded != nil, i == 4)
        }
    }

    func testMinimumInputAndOneLocationCannotGuard() {
        var bank = Bank(field: field, allows: { _, _ in true })
        let empty = tick(&bank, -1, 0, 0, magnetic: false)
        XCTAssertNil(empty.ranked)
        XCTAssertNil(empty.guarded)
        XCTAssertEqual(bank.activeCount, 0)
        XCTAssertNotNil(tick(&bank, 0, 0, 0, proposals: [fit()]).ranked)
        for i in 1...4 {
            let result = tick(&bank, Int64(i) * 250, Double(i) * 40, i)
            XCTAssertNotNil(result.ranked)
            XCTAssertNil(result.guarded)
        }
    }

    func testGuardUsesOldForecastsAndOnlyOnNewDistanceSlots() {
        var bank = Bank(field: field, allows: { _, _ in true })
        establish(&bank)
        let noSlot = tick(&bank, 1_125, 170, 4)
        XCTAssertNotNil(noSlot.ranked)
        XCTAssertNil(noSlot.guarded)
        let vetoed = tick(&bank, 1_250, 200, 5, veto: true)
        XCTAssertNotNil(vetoed.ranked)
        XCTAssertNil(vetoed.guarded)
        XCTAssertNotNil(tick(&bank, 1_500, 240, 6).guarded)
    }

    func testCompetitiveNewRivalVetoesEvenWithoutAComparableHistory() {
        var bank = Bank(field: field, allows: { _, _ in true })
        establish(&bank)
        var control = bank
        let challenger = fit(800, 930, score: 1.5, rank: 3)
        let fartherInScore = fit(800, 930, score: 1.51, rank: 3)
        let challenged = tick(&bank, 1_250, 200, 5, proposals: [challenger])
        XCTAssertEqual(challenged.ranked?.seedIndex, 1)
        XCTAssertNil(challenged.guarded)
        XCTAssertNotNil(tick(&control, 1_250, 200, 5, proposals: [fartherInScore]).guarded)
        XCTAssertNil(tick(&bank, 1_500, 240, 6).guarded)
        XCTAssertNotNil(tick(&bank, 1_750, 280, 7).guarded)
    }

    func testOldRemoteRivalWithEquivalentPredictionsVetoesEvenWithAHigherCost() {
        var bank = Bank(field: { point in self.field(Point2(point.x, 700)) }, allows: { _, _ in true })
        _ = tick(&bank, 0, 0, 0, proposals: [fit(), fit(600, 1_100, score: 5, rank: 2)])
        for i in 1...5 {
            let result = tick(&bank, Int64(i) * 250, Double(i) * 40, i)
            XCTAssertEqual(result.ranked?.seedIndex, 1)
            XCTAssertNil(result.guarded)
        }
    }

    func testMissingCoverageInAShortRivalHistoryVetoesTheGuard() {
        var bank = Bank(field: { point in point.y == 930 ? nil : self.field(point) }, allows: { _, _ in true })
        establish(&bank)
        XCTAssertNotNil(tick(&bank, 1_250, 200, 5, proposals: [fit(800, 930, score: 1.51, rank: 3)]).guarded)
        XCTAssertNotNil(tick(&bank, 1_500, 240, 6).guarded)
        for i in 7...8 {
            let result = tick(&bank, Int64(i) * 250, Double(i) * 40, i)
            XCTAssertEqual(result.ranked?.seedIndex, 1)
            XCTAssertNil(result.guarded)
        }
    }

    func testOneSpikeRequiresFourNewSlotsBeforeGuardingAgain() {
        var bank = Bank(field: field, allows: { _, _ in true })
        establish(&bank)
        let outlier = tick(&bank, 1_250, 200, 5, spike: true)
        XCTAssertNotNil(outlier.ranked)
        XCTAssertNil(outlier.guarded)
        for i in 6...8 {
            let result = tick(&bank, Int64(i) * 250, Double(i) * 40, i)
            XCTAssertNotNil(result.ranked)
            XCTAssertNil(result.guarded)
        }
        XCTAssertEqual(tick(&bank, 2_250, 360, 9).guarded?.pose.endpoint, Point2(960, 700))
    }

    func testNonSlotProposalCannotInheritPredictionsFromEarlierSlots() {
        var bank = Bank(field: field, allows: { start, end in
            start.y != 700 || start.x >= 650 || end.x < 650
        })
        _ = tick(&bank, 0, 0, 0, proposals: [fit(), fit(600, 1_100, score: 2, rank: 2)])
        _ = tick(&bank, 250, 40, 1)
        let between = tick(&bank, 375, 45, 1, proposals: [fit(665, score: 2, rank: 3)])
        XCTAssertEqual(between.ranked?.seedIndex, 1)
        XCTAssertNil(between.guarded)
        for i in 2...4 {
            let result = tick(&bank, Int64(i) * 250, Double(i) * 40, i)
            XCTAssertEqual(result.ranked?.seedIndex, 3)
            XCTAssertNil(result.guarded)
        }
        XCTAssertEqual(tick(&bank, 1_250, 200, 5).guarded?.seedIndex, 3)
    }

    func testLongEvidenceGapClearsTheProofWithoutDroppingTheActivePath() {
        var bank = Bank(field: field, allows: { _, _ in true })
        establish(&bank)
        XCTAssertNil(tick(&bank, 2_000, 160, 4, magnetic: false).ranked)
        XCTAssertNil(tick(&bank, 3_000, 160, 4, magnetic: false).ranked)
        for i in 1...4 {
            let result = tick(&bank, 3_000 + Int64(i) * 250, 160 + Double(i) * 40, 4 + i)
            XCTAssertEqual(result.ranked?.seedIndex, 1)
            XCTAssertEqual(result.guarded != nil, i == 4)
        }
    }

    func testChecksEveryWallSegmentEvenWithoutMagnetism() {
        var bank = Bank(field: field, allows: { start, end in start.x >= 625 || end.x < 625 })
        XCTAssertNotNil(tick(&bank, 0, 0, 0, proposals: [fit()]).ranked)
        XCTAssertNil(tick(&bank, 250, 40, 1, magnetic: false).ranked)
        XCTAssertEqual(bank.activeCount, 0)
        XCTAssertNil(tick(&bank, 500, 0, 2).ranked)
    }

    func testBadClocksAndResetCannotResumeABorrowedHistory() {
        let faults: [(String, Int64, Int64?, Int, Bool)] = [
            ("duplicate tick", 1_000, nil, 0, false),
            ("replayed reading", 1_250, 1_000, 0, false),
            ("future reading", 1_250, 1_251, 0, false),
            ("stale reading", 1_500, 1_249, 0, false),
            ("IMU epoch", 1_250, nil, 1, false),
            ("alias", 1_250, nil, 0, true),
        ]
        for (name, time, sampleTime, segment, alias) in faults {
            var bank = Bank(field: field, allows: { _, _ in true })
            establish(&bank)
            let result = tick(&bank, time, 200, 5, sampleTime: sampleTime, segment: segment, alias: alias)
            XCTAssertNil(result.ranked, name)
            XCTAssertNil(result.guarded, name)
            XCTAssertEqual(bank.activeCount, 0, name)
            XCTAssertNil(tick(&bank, time + 250, 240, 6, segment: segment).ranked, name)
        }
        var bank = Bank(field: field, allows: { _, _ in true })
        XCTAssertNotNil(tick(&bank, .min, 0, 0, proposals: [fit()]).ranked)
        XCTAssertNil(tick(&bank, .max, 40, 1).ranked)
        XCTAssertEqual(bank.activeCount, 0)
    }

    func testRetainsAtMostSixtyFourPathsAndRejectsOversizedBatches() {
        var bank = Bank(field: field, allows: { _, _ in true })
        for i in 0..<5 {
            let poses = (0..<15).map { fit(600, 100 + Double(15 * i + $0) * 110) }
            XCTAssertNotNil(tick(&bank, Int64(i) * 100, 0, 0, proposals: poses).ranked)
            XCTAssertEqual(bank.activeCount, min(64, (i + 1) * 15))
        }
        XCTAssertNil(tick(&bank, 500, 0, 0, proposals: Array(repeating: fit(), count: 16)).ranked)
        XCTAssertEqual(bank.activeCount, 0)
    }
}
