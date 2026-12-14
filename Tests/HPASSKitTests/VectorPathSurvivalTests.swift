import XCTest
@testable import HPASSKit

final class VectorPathSurvivalTests: XCTestCase {
    private typealias Bank = VectorPathBank
    private typealias Fit = Bank.Fit
    private let field = SIMD3(26.0, -5, 40)

    private func bank(adaptive: Bool = true, motionBranches: Bool = false,
                      allows: @escaping (Point2, Point2) -> Bool = { _, _ in true }) -> Bank {
        Bank(field: { _ in self.field }, allows: allows, adaptive: adaptive, motionBranches: motionBranches)
    }

    private func fit(_ y: Double = 700, scale: Double = 1) -> Fit {
        Fit(seedIndex: 0, pose: .init(endpoint: Point2(600, y), yawDeg: 0, scale: scale), correction: .zero,
            loss: .init(scoreUT: 1, biasUT: .zero, biasLimited: false))
    }

    private func tick(_ bank: inout Bank, _ t: Int64, _ x: Double, _ count: Int, y: Double = 0,
                      proposals: [Fit] = [], magnetic: Bool = true, veto: Bool = false,
                      alias: Bool = false) -> Bank.Decisions {
        let reading = magnetic ? LocalVectorSample(tMs: t, field: field, segment: 0) : nil
        return bank.update(tMs: t, position: Point2(x, y), count: count, proposals: proposals, sample: reading,
                           segment: 0, veto: veto, alias: alias)
    }

    func testRenewalExtendsOnlyTheAdaptiveBankAndStopsAtTheHardTravelLimit() {
        var legacy = Bank(field: { _ in self.field }, allows: { _, _ in true })
        var adaptive = bank()
        for i in 0...36 {
            let t = Int64(i) * 250, x = Double(i) * 50
            let proposals = i == 0 ? [fit()] : []
            XCTAssertEqual(tick(&legacy, t, x, i, proposals: proposals).ranked != nil, i <= 8)
            XCTAssertNotNil(tick(&adaptive, t, x, i, proposals: proposals).ranked)
        }
        XCTAssertNil(tick(&adaptive, 9_250, 1_850, 37).ranked)
    }

    func testContinuousRenewalStopsAtTheHardTimeLimit() {
        var adaptive = bank()
        XCTAssertNotNil(tick(&adaptive, 0, 0, 0, proposals: [fit()]).ranked)
        for i in 1...34 {
            XCTAssertNotNil(tick(&adaptive, Int64(i) * 700, Double(i) * 35, i).ranked)
        }
        XCTAssertNotNil(tick(&adaptive, 24_000, 1_225, 35).ranked)
        XCTAssertNil(tick(&adaptive, 24_001, 1_225, 35).ranked)
    }

    func testRecentRenewalTimeAndTravelBoundsAreInclusive() {
        var byTime = bank()
        _ = tick(&byTime, 0, 0, 0, proposals: [fit()])
        for i in 1...6 { _ = tick(&byTime, Int64(i) * 250, Double(i) * 40, i) }
        var byTravel = byTime

        for time in [Int64(2_500), 3_500, 4_500] {
            _ = tick(&byTime, time, 240, 6, magnetic: false)
            XCTAssertEqual(byTime.activeCount, 1)
        }
        _ = tick(&byTime, 4_501, 240, 6, magnetic: false)
        XCTAssertEqual(byTime.activeCount, 0)

        _ = tick(&byTravel, 1_750, 390, 7, magnetic: false)
        _ = tick(&byTravel, 2_000, 540, 8, magnetic: false)
        XCTAssertEqual(byTravel.activeCount, 1)
        _ = tick(&byTravel, 2_250, 541, 9, magnetic: false)
        XCTAssertEqual(byTravel.activeCount, 0)
    }

    func testAReadingGapClearsEvidenceBeforeItCanRenewThePath() {
        for gap in [Int64(800), 801] {
            var adaptive = bank()
            _ = tick(&adaptive, 0, 0, 0, proposals: [fit()])
            _ = tick(&adaptive, 200, 40, 1)
            _ = tick(&adaptive, 400, 80, 2)
            let resume = 400 + gap
            XCTAssertNotNil(tick(&adaptive, resume, 120, 3).ranked)
            _ = tick(&adaptive, resume + 250, 250, 4, magnetic: false)
            _ = tick(&adaptive, resume + 500, 401, 5, magnetic: false)
            XCTAssertEqual(adaptive.activeCount, gap == 800 ? 1 : 0)
        }
    }

    func testVetoStopsRenewalAndDoesNotLeaveItsEvidenceForLaterSlots() {
        for hasReading in [false, true] {
            var adaptive = bank()
            _ = tick(&adaptive, 0, 0, 0, proposals: [fit()])
            _ = tick(&adaptive, 200, 40, 1)
            _ = tick(&adaptive, 400, 80, 2)
            var control = adaptive
            let vetoed = tick(&adaptive, 600, 120, 3, magnetic: hasReading, veto: true)
            XCTAssertEqual(vetoed.ranked != nil, hasReading)
            XCTAssertNil(vetoed.guarded)
            _ = tick(&control, 600, 120, 3, magnetic: hasReading)
            for t in [Int64(800), 1_000] {
                let x = Double(t) / 5, count = Int(t) / 200
                _ = tick(&adaptive, t, x, count)
                _ = tick(&control, t, x, count)
            }
            _ = tick(&adaptive, 1_250, 350, 6, magnetic: false)
            _ = tick(&control, 1_250, 350, 6, magnetic: false)
            _ = tick(&adaptive, 1_500, 401, 7, magnetic: false)
            _ = tick(&control, 1_500, 401, 7, magnetic: false)
            XCTAssertEqual(adaptive.activeCount, 0)
            XCTAssertEqual(control.activeCount, 1)
        }
    }

    func testRenewedPathsStillCheckUnobservedWallSegmentsAndHardResets() {
        var adaptive = bank(allows: { start, end in start.x >= 1_025 || end.x < 1_025 })
        _ = tick(&adaptive, 0, 0, 0, proposals: [fit()])
        for i in 1...8 { _ = tick(&adaptive, Int64(i) * 250, Double(i) * 50, i) }
        var reset = adaptive
        _ = tick(&adaptive, 2_250, 450, 9, magnetic: false)
        XCTAssertEqual(adaptive.activeCount, 0)
        XCTAssertNil(tick(&reset, 2_250, 401, 9, alias: true).ranked)
        XCTAssertEqual(reset.activeCount, 0)
        XCTAssertNil(tick(&reset, 2_500, 420, 10).ranked)
    }

    func testTurnCanBranchBeforeTheDistanceThresholdWithoutSamplingTheBranches() throws {
        let expectedX = 640 - 40 * sin(12 * (Double.pi / 180))
        var samples = 0
        var adaptive = Bank(field: { _ in
            samples += 1
            return self.field
        }, allows: { start, end in
            start != Point2(640, 740) || end.y <= 765 || abs(end.x - expectedX) < 1e-9
        }, adaptive: true)
        _ = tick(&adaptive, 0, 0, 0, proposals: [fit()])
        _ = tick(&adaptive, 250, 40, 1)
        _ = tick(&adaptive, 500, 40, 2, y: 40)
        XCTAssertEqual(adaptive.activeCount, 5)
        XCTAssertEqual(samples, 2)
        let survivor = try XCTUnwrap(tick(&adaptive, 750, 40, 3, y: 80).ranked)
        XCTAssertEqual(survivor.pose.yawDeg, 12, accuracy: 1e-12)
        XCTAssertEqual(adaptive.activeCount, 1)
    }

    func testDistanceBranchesUseOnlyFourSeparatedSourcesAndClampScale() {
        for (rows, expected) in [([700.0, 800, 920], 11), ([700.0, 820, 940, 1_060, 1_180, 1_300], 22)] {
            var adaptive = bank(motionBranches: true)
            var noBranches = bank()
            let proposals = rows.map { fit($0) }
            _ = tick(&adaptive, 0, 0, 0, proposals: proposals)
            _ = tick(&noBranches, 0, 0, 0, proposals: proposals)
            for i in 1...3 {
                _ = tick(&adaptive, Int64(i) * 250, Double(i) * 40, i)
                _ = tick(&noBranches, Int64(i) * 250, Double(i) * 40, i)
            }
            XCTAssertEqual(adaptive.activeCount, expected)
            XCTAssertEqual(noBranches.activeCount, rows.count)
        }
        for scale in [0.5, 1.5] {
            var adaptive = bank(motionBranches: true)
            _ = tick(&adaptive, 0, 0, 0, proposals: [fit(scale: scale)])
            for i in 1...3 { _ = tick(&adaptive, Int64(i) * 250, Double(i) * 40, i) }
            XCTAssertEqual(adaptive.activeCount, 4)
        }
    }

    func testVetoedTurnCannotBranchAndResetClearsItsAccumulatedAngle() {
        var adaptive = bank(motionBranches: true)
        _ = tick(&adaptive, 0, 0, 0, proposals: [fit()])
        _ = tick(&adaptive, 250, 40, 1)
        _ = tick(&adaptive, 500, 40, 2, y: 40, veto: true)
        XCTAssertEqual(adaptive.activeCount, 1)
        _ = tick(&adaptive, 750, 40, 3, y: 50, alias: true)
        _ = tick(&adaptive, 1_000, 40, 4, y: 50, proposals: [fit()])
        _ = tick(&adaptive, 1_250, 80, 5, y: 50)
        _ = tick(&adaptive, 1_500, 120, 6, y: 50)
        XCTAssertEqual(adaptive.activeCount, 1)
    }

    func testMotionBranchesKeepTheOriginalRenewalBudget() {
        var adaptive = bank(motionBranches: true)
        _ = tick(&adaptive, 0, 0, 0, proposals: [fit()])
        for i in 1...3 { _ = tick(&adaptive, Int64(i) * 250, Double(i) * 40, i) }
        XCTAssertEqual(adaptive.activeCount, 5)
        _ = tick(&adaptive, 1_000, 270, 4, magnetic: false)
        _ = tick(&adaptive, 1_250, 401, 5, magnetic: false)
        XCTAssertEqual(adaptive.activeCount, 5)
        _ = tick(&adaptive, 1_500, 421, 6, magnetic: false)
        XCTAssertEqual(adaptive.activeCount, 0)
    }
}
