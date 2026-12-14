import XCTest
@testable import HPASSKit

final class VectorSequenceStreamTests: XCTestCase {
    private func row(_ t: Int64, field: SIMD3<Double> = SIMD3(12, 8, 40)) -> IMUSample {
        // Deliberately inconsistent attitude and acceleration. Only gravity defines up.
        IMUSample(tMs: t, ax: 9.81, ay: 0, az: 0, gx: 0, gy: 0, gz: 0,
                  mx: -field.x, my: field.y, mz: field.z, gravity: (0, 0, 9.81), attitude: (0, 1, 0, 0))
    }

    func testAmbiguousShortlistReachesMatcherWithBothCorridors() throws {
        var stream = try XCTUnwrap(VectorSequenceStream())
        var survey = [VectorSequenceIndex.Observation]()
        var last: VectorSequenceStream.Tick?
        for i in 0...8 {
            let t = Int64(i * 100)
            let y = Double(i * 100)
            let field = SIMD3(12 + Double(i), 6, 30 + 2 * Double(i))
            for x in [50.0, 750.0] {
                survey.append(.init(position: Point2(x, y + 50), field: field))
            }
            last = stream.update(tMs: t, position: Point2(-100, y), stepCount: i, imu: [row(t, field: field)])
        }
        let tick = try XCTUnwrap(last)
        XCTAssertTrue(tick.hasFreshEndpoint)
        XCTAssertNil(tick.query.reason)
        XCTAssertEqual(tick.query.samples.first?.field, SIMD3(12, 6, 30))
        let index = try XCTUnwrap(VectorSequenceIndex(widthCm: 900, heightCm: 900, sessions: [survey, survey]))
        let coarse = index.search(query: tick.query)
        XCTAssertEqual(coarse.status, .ambiguous)
        XCTAssertEqual(coarse.seeds.prefix(2).map(\.endpoint), [Point2(50, 850), Point2(750, 850)])
        let samples = tick.query.samples
        let fit = SegmentedVectorMatcher.match(samples: samples, split: SegmentedVectorMatcher.motionKnot(samples: samples),
                                               seeds: coarse.seeds) { p in
            let i = (p.y - 50) / 100
            return SIMD3(12 + i, 6, 30 + 2 * i)
        }
        XCTAssertEqual(fit.ranked.count, coarse.candidates.count)
        XCTAssertEqual(fit.status, .ambiguous)
        XCTAssertNil(fit.estimate)
    }

    func testHeldPositionCanStillScoreWithoutNewMagneticEvidence() throws {
        var stream = try XCTUnwrap(VectorSequenceStream())
        for i in 0...4 {
            let t = Int64(i * 100)
            _ = stream.update(tMs: t, position: Point2(0, 50 * Double(i)), stepCount: i, imu: [row(t)])
        }
        let held = try XCTUnwrap(stream.update(tMs: 500, position: Point2(0, 200), stepCount: 4,
                                               imu: [row(500, field: .zero)]))
        XCTAssertNil(held.query.reason)
        XCTAssertTrue(held.fresh.isEmpty)
        XCTAssertFalse(held.hasFreshEndpoint)
        let stale = try XCTUnwrap(stream.update(tMs: 651, position: Point2(0, 200), stepCount: 4, imu: []))
        XCTAssertTrue(stale.didReset)
        XCTAssertEqual(stale.query.samples.count, 1)
        XCTAssertEqual(stale.query.coverage, 0)
    }

    func testFullMagneticCoverageCannotOverrideGyroGap() throws {
        var window = VectorQueryWindow()
        let field = SIMD3(12.0, 8, 40)
        for i in 0...4 {
            let t = Int64(i * 100)
            let sample = LocalVectorSample(tMs: t, field: field, segment: i < 3 ? 0 : 1)
            XCTAssertTrue(window.append(tMs: t, position: Point2(0, Double(i * 50)), latest: sample))
        }
        let query = window.query()
        XCTAssertEqual(query.coverage, 1)
        XCTAssertEqual(query.reason, .imuGap)
        let index = try XCTUnwrap(VectorSequenceIndex(widthCm: 500, heightCm: 500, sessions: []))
        XCTAssertEqual(index.search(query: query).status, .insufficientQuery)
    }

    func testBrokenInertialSampleInvalidatesEarlierRowsInSameBatch() throws {
        var stream = try XCTUnwrap(VectorSequenceStream())
        _ = stream.update(tMs: 0, position: .zero, stepCount: 0, imu: [row(0)])
        var bad = row(100)
        bad.gravity = nil
        let broken = try XCTUnwrap(stream.update(tMs: 100, position: Point2(50, 0), stepCount: 1,
                                                 imu: [row(50), bad]))
        XCTAssertTrue(broken.didReset)
        XCTAssertFalse(broken.hasFreshEndpoint)
        XCTAssertTrue(broken.fresh.isEmpty)
        let resumed = try XCTUnwrap(stream.update(tMs: 200, position: Point2(100, 0), stepCount: 2, imu: [row(200)]))
        XCTAssertEqual(resumed.query.samples.count, 1)
        XCTAssertTrue(resumed.hasFreshEndpoint)
    }

    func testInvalidBatchIsAtomicAndMotionDiscontinuitiesClearHistory() throws {
        var stream = try XCTUnwrap(VectorSequenceStream())
        _ = stream.update(tMs: 0, position: .zero, stepCount: 2, imu: [row(0)])
        XCTAssertNil(stream.update(tMs: 100, position: .zero, stepCount: 2, imu: [row(50), row(101)]))
        XCTAssertNil(stream.update(tMs: 100, position: .zero, stepCount: 2, imu: [row(1), row(1)]))
        XCTAssertNil(stream.update(tMs: 100, position: .zero, stepCount: 2, imu: [row(0)]))
        let retry = try XCTUnwrap(stream.update(tMs: 100, position: Point2(180, 0), stepCount: 2, imu: [row(50)]))
        XCTAssertFalse(retry.didReset)
        XCTAssertTrue(retry.hasFreshEndpoint)
        let rollback = try XCTUnwrap(stream.update(tMs: 200, position: Point2(180, 0), stepCount: 1, imu: [row(200)]))
        XCTAssertTrue(rollback.didReset)
        let jump = try XCTUnwrap(stream.update(tMs: 300, position: Point2(361, 0), stepCount: 2, imu: [row(300)]))
        XCTAssertTrue(jump.didReset)
        let rows = (4...19).map { row(Int64($0 * 100)) }
        let pause = try XCTUnwrap(stream.update(tMs: 1_900, position: Point2(421, 0), stepCount: 3, imu: rows))
        XCTAssertTrue(pause.didReset)
        XCTAssertEqual(pause.query.samples.count, 1)
    }

    func testMagneticGapUsesLatestValidFieldAcrossTicks() throws {
        for (limit, elapsed, shouldReset) in [(800, 800, false), (800, 900, true), (250, 300, true)] {
            var stream = try XCTUnwrap(VectorSequenceStream(maxMagneticGapMs: Int64(limit)))
            _ = stream.update(tMs: 0, position: .zero, stepCount: 0, imu: [row(0)])
            let empty = stride(from: 100, to: elapsed, by: 100).map { row(Int64($0), field: .zero) }
            let tick = try XCTUnwrap(stream.update(tMs: Int64(elapsed), position: Point2(0, 100), stepCount: 1,
                                                   imu: empty + [row(Int64(elapsed))]))
            XCTAssertEqual(tick.didReset, shouldReset)
            XCTAssertEqual(tick.query.samples.count, shouldReset ? 1 : 2)
            XCTAssertTrue(tick.hasFreshEndpoint)
        }
    }

    func testOnlyAnIsolatedShortMagneticGapCanBeBridged() throws {
        for end in [800, 801, 1_600, 1_601] {
            var stream = try XCTUnwrap(VectorSequenceStream())
            _ = stream.update(tMs: 0, position: .zero, stepCount: 1, imu: [row(0)])
            let batch = stride(from: 100, to: end, by: 100).map { row(Int64($0), field: .zero) } + [row(Int64(end))]
            // Extra PDR tick keeps even the longest case inside the 1500 ms motion limit.
            _ = stream.update(tMs: 700, position: Point2(40, 0), stepCount: 2,
                              imu: batch.filter { $0.tMs <= 700 })
            let tick = try XCTUnwrap(stream.update(tMs: Int64(end), position: Point2(80, 0), stepCount: 3,
                                                   imu: batch.filter { $0.tMs > 700 }))
            XCTAssertEqual(tick.didReset, end > 800)
            XCTAssertEqual(tick.briefMagneticGap, end > 800 && end <= 1_600)
        }
        var stream = try XCTUnwrap(VectorSequenceStream())
        _ = stream.update(tMs: 0, position: .zero, stepCount: 1, imu: [row(0)])
        let hard = try XCTUnwrap(stream.update(tMs: 900, position: Point2(50, 0), stepCount: 2, imu: [row(900)]))
        XCTAssertTrue(hard.didReset)
        XCTAssertFalse(hard.briefMagneticGap)
    }
}
