import XCTest
@testable import HPASSKit

final class VectorForwardCheckTests: XCTestCase {
    private let measured = SIMD3(10.0, 20.0, 42.0)

    private func fit(_ x: Double, y: Double = 0, yaw: Double = 0, scale: Double = 1,
                     bias: SIMD3<Double> = .zero, limited: Bool = false) -> SegmentedVectorMatcher.Fit {
        let rank = Int(x / 1_000)
        return .init(seedIndex: rank, pose: .init(endpoint: Point2(x, y), yawDeg: yaw, scale: scale),
                     correction: .init(yawDeg: 10, scale: -0.15),
                     loss: .init(scoreUT: Double(rank), biasUT: bias, biasLimited: limited))
    }

    private func check(ranked: [SegmentedVectorMatcher.Fit]? = nil, tMs: Int64 = 0,
                       origin: Point2 = .zero, field: ((Point2) -> SIMD3<Double>?)? = nil,
                       isClear: @escaping (Point2, Point2) -> Bool = { _, _ in true }) throws -> VectorForwardCheck {
        let observation = measured
        return try XCTUnwrap(VectorForwardCheck(tMs: tMs, position: origin, segment: 4,
                                                result: .init(status: .unique, ranked: ranked ?? [fit(0), fit(1_000)]),
                                                field: field ?? { p in
                                                    p.x < 1_000 ? observation : observation + SIMD3(0, 0, 12)
                                                }, isClear: isClear))
    }

    private func sample(_ tMs: Int64, field: SIMD3<Double>? = nil, segment: Int = 4) -> LocalVectorSample {
        .init(tMs: tMs, field: field ?? measured, segment: segment)
    }

    private func tick(_ tMs: Int64, _ position: Point2 = .zero, fresh: [LocalVectorSample]? = nil,
                      hasFreshEndpoint: Bool = true, didReset: Bool = false) -> VectorSequenceStream.Tick {
        .init(tMs: tMs, position: position, query: .init(samples: [], coverage: 0, distanceCm: 0, reason: .shortPDR),
              fresh: fresh ?? [sample(tMs)], hasFreshEndpoint: hasFreshEndpoint, didReset: didReset)
    }

    func testFrozenPosesAndBiasesResolveAForwardTie() throws {
        let origin = Point2(37, 58)
        let relative = [Point2(60, 0), Point2(120, 0), Point2(120, 60), Point2(120, 120), Point2(120, 180)]
        let readings = [measured, SIMD3(14, 18, 44), SIMD3(12, 17, 45), SIMD3(7, 13, 42), measured]
        let seedPoints = [Point2(300, 475), Point2(300, 550), Point2(225, 550), Point2(150, 550), Point2(75, 550)]
        let rivalPoints = [Point2(1_400, 655), Point2(1_400, 610), Point2(1_445, 610), Point2(1_490, 610), Point2(1_535, 610)]
        let seedBias = SIMD3(3.0, -2.0, 4.0)
        let rivalBias = SIMD3(-4.0, 2.0, -1.0)
        let seed = fit(300, y: 400, yaw: 90, scale: 1.25, bias: seedBias)
        let rival = fit(1_400, y: 700, yaw: -90, scale: 0.75, bias: rivalBias)
        var reviewer = try check(ranked: [seed, rival], origin: origin, field: { p in
            if let i = seedPoints.firstIndex(where: { $0.distance(to: p) < 1e-8 }) {
                let v = readings[i]
                return SIMD3(-v.y, v.x, v.z) - seedBias + SIMD3(0, 0, 1)
            }
            guard let i = rivalPoints.firstIndex(where: { $0.distance(to: p) < 1e-8 }) else { return nil }
            let v = readings[i]
            return SIMD3(v.y, -v.x, v.z) - rivalBias + SIMD3(0, 0, i >= 3 ? 13.0 : 1)
        })
        let expected: [VectorForwardCheck.Verdict] = [
            .init(reason: .insufficientMotion, count: 0), .init(reason: .insufficientPDRPoints, count: 0),
            .init(reason: .rivalAmbiguous, count: 3), .init(reason: .singlePointLead, count: 4),
            .init(reason: .confirmed, count: 5)
        ]
        for i in relative.indices {
            let t = Int64(500 * (i + 1))
            let verdict = reviewer.update(tick(t, origin + relative[i], fresh: [sample(t - 15, field: readings[i])]))
            XCTAssertEqual(verdict, expected[i])
            XCTAssertEqual(verdict.allow, i == 4)
        }
        XCTAssertEqual(reviewer.update(tick(2_500, origin + relative[3])).reason, .finished)
    }

    func testReadingCarriesToSelectedPointAndCannotBeReused() throws {
        var carried = try check()
        _ = carried.update(tick(100, Point2(30, 0)))
        _ = carried.update(tick(200, Point2(45, 0), fresh: [], hasFreshEndpoint: false))
        _ = carried.update(tick(300, Point2(90, 0)))
        XCTAssertEqual(carried.update(tick(400, Point2(135, 0))), .init(reason: .confirmed, count: 3))

        var repeated = try check()
        _ = repeated.update(tick(100, Point2(45, 0)))
        _ = repeated.update(tick(200, Point2(90, 0), fresh: [], hasFreshEndpoint: false))
        XCTAssertEqual(repeated.update(tick(300, Point2(135, 0))), .init(reason: .insufficientMagnetic, count: 2))
    }

    func testEndpointRequiresFlagAndARecentReadingFromItsOwnTick() throws {
        let endpoint = Point2(135, 0)
        let cases: [(Int64, VectorSequenceStream.Tick)] = [
            (400, tick(500, endpoint, hasFreshEndpoint: false)),
            (400, tick(500, endpoint, fresh: [])),
            (240, tick(500, endpoint, fresh: [sample(249)]))
        ]
        for (before, wrongEndpoint) in cases {
            var reviewer = try check()
            _ = reviewer.update(tick(100, Point2(45, 0)))
            _ = reviewer.update(tick(200, Point2(90, 0)))
            _ = reviewer.update(tick(before, Point2(120, 0)))
            XCTAssertEqual(reviewer.update(wrongEndpoint).reason, .missingEndpointMagnetic)
        }
    }

    func testSpatialSamplingStartsAtTheEndpoint() throws {
        let observation = measured
        var reviewer = try check(field: { p in
            if p.x == 70 || p.x == 1_070 { return nil }
            return p.x < 1_000 ? observation : observation + SIMD3(0, 0, 12)
        })
        _ = reviewer.update(tick(100, Point2(35, 0)))
        _ = reviewer.update(tick(200, Point2(70, 0)))
        _ = reviewer.update(tick(300, Point2(95, 0)))
        XCTAssertEqual(reviewer.update(tick(400, Point2(130, 0))), .init(reason: .confirmed, count: 3))
    }

    func testEveryRawLegIsCheckedAndAtLeastOneRivalMustBeComparable() throws {
        var seedBlocked = try check(isClear: { a, b in a.x != 60 || b.x != 100 })
        _ = seedBlocked.update(tick(100, Point2(60, 0)))
        _ = seedBlocked.update(tick(200, Point2(100, 0), fresh: [], hasFreshEndpoint: false))
        _ = seedBlocked.update(tick(300, Point2(120, 0)))
        XCTAssertEqual(seedBlocked.update(tick(400, Point2(180, 0))).reason, .seedGeometry)

        var allBlocked = try check(isClear: { a, _ in a.x < 1_000 })
        var oneAvailable = try check(ranked: [fit(0), fit(1_000), fit(2_000)],
                                     isClear: { a, _ in a.x < 1_000 || a.x >= 2_000 })
        for i in 1...3 {
            let next = tick(Int64(i * 100), Point2(Double(i * 60), 0))
            let rejected = allBlocked.update(next)
            let available = oneAvailable.update(next)
            if i == 3 {
                XCTAssertEqual(rejected.reason, .noRival)
                XCTAssertEqual(available.reason, .confirmed)
            }
        }
    }

    func testUncoveredThirdRivalCannotBeDropped() throws {
        let observation = measured
        var reviewer = try check(ranked: [fit(0), fit(1_000), fit(2_000)], field: { p in
            guard p.x < 2_000 else { return nil }
            return p.x < 1_000 ? observation : observation + SIMD3(0, 0, 12)
        })
        _ = reviewer.update(tick(100, Point2(60, 0)))
        _ = reviewer.update(tick(200, Point2(120, 0)))
        XCTAssertEqual(reviewer.update(tick(300, Point2(180, 0))), .init(reason: .rivalMapCoverage, count: 3))
    }

    func testRivalComparisonScoresBothPosesOnTheSameObservations() throws {
        let observation = measured
        var reviewer = try check(field: { p in
            if p.x < 1_000 { return observation + SIMD3(0, 0, p.x == 180 ? 16.0 : 0) }
            return p.x == 1_180 ? nil : observation + SIMD3(0, 0, 2)
        })
        // The seed scores poorly only at one point where the rival has no map support.
        // Four of five points including the endpoint are still supported by both.
        for i in 1...4 {
            _ = reviewer.update(tick(Int64(i * 100), Point2(Double(i * 45), 0), hasFreshEndpoint: false))
        }
        XCTAssertEqual(reviewer.update(tick(500, Point2(225, 0))), .init(reason: .confirmed, count: 5))
    }

    func testPoorSeedFitAndBetterRivalReject() throws {
        let observation = measured
        let cases: [(Double, VectorForwardCheck.Reason)] = [(16, .seedPoorFit), (5, .rivalBetter)]
        for (offset, reason) in cases {
            var reviewer = try check(field: { p in p.x < 1_000 ? observation + SIMD3(0, 0, offset) : observation })
            _ = reviewer.update(tick(100, Point2(60, 0)))
            _ = reviewer.update(tick(200, Point2(120, 0)))
            XCTAssertEqual(reviewer.update(tick(300, Point2(180, 0))), .init(reason: reason, count: 3))
            if reason == .rivalBetter {
                XCTAssertEqual(reviewer.update(tick(400, Point2(240, 0))).reason, .finished)
            }
        }
    }

    func testClockAndFrameFailuresPermanentlyEndReview() throws {
        let cases: [(Int64, VectorSequenceStream.Tick, VectorForwardCheck.Reason)] = [
            (0, tick(0), .invalidPDRClock),
            (0, tick(2_001), .pdrGap),
            (.min, tick(.max), .pdrGap),
            (0, tick(100, fresh: [sample(0)]), .invalidMagneticClock),
            (0, tick(100, fresh: [sample(101)]), .invalidMagneticClock),
            (0, tick(100, fresh: [sample(80), sample(80)]), .invalidMagneticClock),
            (0, tick(100, fresh: [sample(90, segment: 5)]), .imuGap),
            (0, tick(100, didReset: true), .streamReset)
        ]
        for (anchor, next, reason) in cases {
            var reviewer = try check(tMs: anchor)
            XCTAssertEqual(reviewer.update(next), .init(reason: reason, count: 0))
            XCTAssertEqual(reviewer.update(tick(200)).reason, .finished)
        }
    }

    func testMotionAndCapacityLimitsDoNotDiscardOldEvidence() throws {
        let observation = measured
        var motion = try check(field: { _ in observation })
        for i in 1...4 {
            _ = motion.update(tick(Int64(i * 100), Point2(Double(i * 60), 0)))
        }
        XCTAssertEqual(motion.update(tick(500, Point2(300, 0))), .init(reason: .rivalAmbiguous, count: 5))
        XCTAssertEqual(motion.update(tick(600, Point2(301, 0))).reason, .motionLimit)
        XCTAssertEqual(motion.update(tick(700, Point2(302, 0))).reason, .finished)

        var stationary = try check()
        for i in 1...4_096 {
            XCTAssertEqual(stationary.update(tick(Int64(i), fresh: [], hasFreshEndpoint: false)).reason,
                           .insufficientMotion)
        }
        XCTAssertEqual(stationary.update(tick(4_097)).reason, .capacityExceeded)
        XCTAssertEqual(stationary.update(tick(4_098)).reason, .finished)
    }

    func testFiniteInputsThatOverflowAComparisonCannotConfirm() throws {
        let extreme = Double.greatestFiniteMagnitude
        let observation = SIMD3(10.0, 20.0, -extreme)
        var reviewer = try check(field: { p in p.x < 1_000 ? observation : SIMD3(10, 20, extreme) })
        _ = reviewer.update(tick(100, Point2(60, 0), fresh: [sample(100, field: observation)]))
        _ = reviewer.update(tick(200, Point2(120, 0), fresh: [sample(200, field: observation)]))
        XCTAssertFalse(reviewer.update(tick(300, Point2(180, 0), fresh: [sample(300, field: observation)])).allow)
    }

    func testInitializerRejectsUnusableFrozenResults() {
        let good = [fit(0), fit(1_000)]
        let invalid: [SegmentedVectorMatcher.Result] = [
            .init(status: .ambiguous, ranked: good),
            .init(status: .unique, ranked: [fit(0)]),
            .init(status: .unique, ranked: Array(repeating: fit(0), count: SegmentedVectorMatcher.maxSeeds + 1)),
            .init(status: .unique, ranked: [fit(0, limited: true), fit(1_000)]),
            .init(status: .unique, ranked: [fit(0), fit(1_000, scale: 0.49)]),
            .init(status: .unique, ranked: [fit(0), fit(1_000, bias: SIMD3(0, .infinity, 0))])
        ]
        for result in invalid {
            XCTAssertNil(VectorForwardCheck(tMs: 0, position: .zero, segment: 4, result: result,
                                            field: { _ in nil }, isClear: { _, _ in true }))
        }
    }

    func testMotionLagCanRejectARecentButDisplacedMagneticReading() throws {
        var reviewer = try check()
        for i in 1...3 {
            let t = Int64(200 * i)
            let verdict = reviewer.update(tick(t, Point2(60 * Double(i), 0), fresh: [sample(t - 199)]))
            XCTAssertFalse(verdict.allow)
            if i == 3 { XCTAssertEqual(verdict.reason, .missingEndpointMagnetic) }
        }
    }

    func testNoStepDoesNotConsumeOrCarryConfirmation() throws {
        var reviewer = try check()
        _ = reviewer.update(tick(100, Point2(60, 0)))
        _ = reviewer.update(tick(200, Point2(120, 0)))
        XCTAssertEqual(reviewer.update(tick(300, Point2(180, 0)), advancedStep: false).reason, .waitingForStep)
        var lost = reviewer
        XCTAssertFalse(lost.update(tick(400, Point2(240, 0), fresh: [], hasFreshEndpoint: false)).allow)
        XCTAssertTrue(reviewer.update(tick(400, Point2(240, 0))).allow)
    }

    private func resumption(_ t: Int64, _ position: Point2) -> VectorSequenceStream.Tick {
        var next = tick(t, position, didReset: true)
        next.briefMagneticGap = true
        return next
    }

    func testOneGapRetainsOnlyGeometryAndStartsEvidenceAfterResumption() throws {
        var reviewer = try check()
        _ = reviewer.update(tick(100, Point2(60, 0)))
        _ = reviewer.update(tick(200, Point2(120, 0)))
        _ = reviewer.update(tick(600, Point2(180, 0), fresh: [], hasFreshEndpoint: false))
        let end = resumption(1_100, Point2(240, 0))
        var strict = reviewer
        XCTAssertEqual(strict.update(end).reason, .streamReset)
        XCTAssertEqual(reviewer.update(end, bridgeMagneticGap: true), .init(reason: .resumed, count: 0))
        var interrupted = reviewer
        XCTAssertEqual(interrupted.update(resumption(2_000, Point2(300, 0)), bridgeMagneticGap: true).reason,
                       .interruptedRecovery)
        var hidden = reviewer
        let gap = tick(1_500, Point2(300, 0), fresh: [sample(1_200), sample(1_500)])
        XCTAssertEqual(hidden.update(gap, bridgeMagneticGap: true).reason, .interruptedRecovery)
        for i in 1...3 {
            let step = tick(Int64(1_100 + 150 * i), Point2(240 + 60 * Double(i), 0))
            XCTAssertEqual(reviewer.update(step, bridgeMagneticGap: true).allow, i == 3)
        }
        XCTAssertEqual(reviewer.projectedPose.endpoint, Point2(420, 0))
    }

    func testRecoveryCannotSkipWallsOrAnExcessiveBlindDistance() throws {
        var crossing = try check(isClear: { a, b in !(a.x < 30 && b.x >= 30) })
        _ = crossing.update(tick(300, Point2(60, 0), fresh: [], hasFreshEndpoint: false))
        XCTAssertEqual(crossing.update(resumption(900, Point2(120, 0)), bridgeMagneticGap: true).reason, .seedGeometry)
        var tooFar = try check()
        _ = tooFar.update(tick(400, Point2(100, 0), fresh: [], hasFreshEndpoint: false))
        XCTAssertEqual(tooFar.update(resumption(900, Point2(181, 0)), bridgeMagneticGap: true).reason, .outageLimit)
        var reset = try check()
        XCTAssertEqual(reset.update(tick(900, Point2(120, 0), didReset: true), bridgeMagneticGap: true).reason,
                       .streamReset)
    }

    func testMotionLimitDuringBlackoutDoesNotDependOnTickCadence() throws {
        let observation = measured
        var direct = try check(field: { _ in observation })
        for i in 1...4 { _ = direct.update(tick(Int64(i * 100), Point2(60 * Double(i), 0))) }
        var dense = direct
        let noField = tick(800, Point2(320, 0), fresh: [], hasFreshEndpoint: false)
        XCTAssertEqual(dense.update(noField, bridgeMagneticGap: true).reason, .waitingForField)
        let end = resumption(1_400, Point2(340, 0))
        XCTAssertEqual(dense.update(end, bridgeMagneticGap: true).reason, .resumed)
        XCTAssertEqual(direct.update(end, bridgeMagneticGap: true).reason, .resumed)
        XCTAssertEqual(direct.projectedPose, dense.projectedPose)
    }
}
