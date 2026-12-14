import XCTest
@testable import HPASSKit

final class VectorSequenceProposalTests: XCTestCase {
    /// A nonperiodic strip and a distant strip with a strong vertical offset.
    /// No absolute yaw or seed is passed from the walk into the index.
    private func field(_ x: Double, _ y: Double) -> SIMD3<Double> {
        SIMD3(14 + 8 * sin(y / 65), 15 + 6 * cos(y / 55), 30 + 8 * sin(y / 48) + (x > 1200 ? 20 : 0))
    }

    private func row(_ t: Int64, at y: Double) -> IMUSample {
        let value = field(650, y)
        return IMUSample(tMs: t, ax: 0, ay: 0, az: 9.81, gx: 0, gy: 0, gz: 0,
                         mx: -value.x, my: value.y, mz: value.z, gravity: (0, 0, 9.81))
    }

    func testUnseededStreamToMapProposalChecksCoverageGeometryAndFreshness() throws {
        var stream = try XCTUnwrap(VectorSequenceStream())
        let floor = [Point2(0, 0), Point2(2400, 0), Point2(2400, 2400), Point2(0, 2400)]
        let map = WalkableMap(floor: [floor], obstacles: [], widthCm: 2400, heightCm: 2400)
        var survey = [VectorSequenceIndex.Observation]()
        var tick: VectorSequenceStream.Tick?
        for i in 0...8 {
            let y = Double(750 + 100 * i)
            for x in [650.0, 1750.0] {
                survey.append(.init(position: Point2(x, y), field: field(x, y)))
            }
            let t = Int64(100 * i)
            tick = stream.update(tMs: t, position: Point2(0, y - 750), stepCount: i, imu: [row(t, at: y)])
        }
        let query = try XCTUnwrap(tick)
        let index = try XCTUnwrap(VectorSequenceIndex(widthCm: 2400, heightCm: 2400, sessions: [survey, survey]))
        let nodes = (0..<(192 * 192)).map {
            field((Double($0 % 192) + 0.5) * 12.5, (Double($0 / 192) + 0.5) * 12.5)
        }
        let grid = try XCTUnwrap(SegmentedVectorField(columns: 192, rows: 192, nodes: nodes,
                                                      supported: Array(repeating: true, count: 191 * 191)))
        let fit = try XCTUnwrap(query.proposal(index: index, field: grid, map: map))
        XCTAssertLessThan(fit.pose.endpoint.distance(to: Point2(650, 1550)), 25)
        let blocked = WalkableMap(floor: [], obstacles: [], widthCm: 2400, heightCm: 2400)
        XCTAssertNil(query.proposal(index: index, field: grid, map: blocked))
        let other = try XCTUnwrap(VectorSequenceIndex(widthCm: 2350, heightCm: 2400, sessions: [survey, survey]))
        XCTAssertNil(query.proposal(index: other, field: grid, map: map))
        var paused = stream
        let held = try XCTUnwrap(paused.update(tMs: 900, position: Point2(0, 800), stepCount: 8, imu: []))
        XCTAssertNil(held.query.reason)
        XCTAssertFalse(held.hasFreshEndpoint)
        XCTAssertNil(held.proposal(index: index, field: grid, map: map))
        XCTAssertNil(held.beginForwardCheck(index: index, field: grid, map: map))

        // All three branches share only the prefix, which ends at local (0, 800).
        // A translated copy lies outside the indexed strips. A fitted
        // shortlist winner must not open a cohort on the guarded path.
        var guarded = VectorForwardReplay(map: map, field: grid, trackForecasts: true)
        let rejected = guarded.update(query, count: 8, index: index)
        XCTAssertTrue(rejected.veto)
        XCTAssertNil(rejected.proposal)
        XCTAssertNil(rejected.tracked)
        XCTAssertEqual(guarded.report.stages["remoteAlias"], 1)
        XCTAssertEqual(guarded.report.opened, 0)
        XCTAssertNil(guarded.report.ticks[0].proposal)
        XCTAssertNil(guarded.report.ticks[0].tracked)

        var replay = VectorForwardReplay(map: map, field: grid)
        let unguarded = replay.update(query, count: 8, index: index)
        XCTAssertTrue(unguarded.veto)
        XCTAssertNil(unguarded.proposal)
        XCTAssertNotNil(replay.report.ticks[0].proposal)
        XCTAssertEqual(replay.report.opened, 1)
        XCTAssertNil(replay.report.ticks[0].projected)
        var noStep = replay
        var review = try XCTUnwrap(query.beginForwardCheck(index: index, field: grid, map: map))
        var interrupted = review
        let gap = try XCTUnwrap(paused.update(tMs: 1_000, position: Point2(0, 800), stepCount: 8, imu: []))
        XCTAssertEqual(interrupted.update(held).reason, .insufficientMotion)
        XCTAssertEqual(interrupted.update(gap).reason, .streamReset)

        // The shelf lies strictly between two future samples, beyond the prefix.
        let shelf = ShelfRect(code: "1", x: 650, y: 1637.5, width: 150, height: 12.5, rotation: 0)
        let obstructed = WalkableMap(floor: [floor], obstacles: [shelf], widthCm: 2400, heightCm: 2400, marginCm: 0)
        var crossing = try XCTUnwrap(query.beginForwardCheck(index: index, field: grid, map: obstructed))
        var hitShelf = false
        for i in 1...3 {
            let t = Int64(800 + 100 * i)
            let distance = Double(i * 60)
            let next = try XCTUnwrap(stream.update(tMs: t, position: Point2(0, 800 + distance),
                                                   stepCount: 8 + i, imu: [row(t, at: 1550 + distance)]))
            replay.update(next, count: 8 + i, index: index)
            noStep.update(next, count: 8, index: index)
            XCTAssertEqual(replay.report.ticks[i].projected != nil, i == 3)
            XCTAssertNil(noStep.report.ticks[i].projected)
            XCTAssertNil(noStep.report.ticks[i].corroborated)
            let verdict = review.update(next)
            XCTAssertEqual(verdict.allow, i == 3)
            if i == 3 { XCTAssertEqual(verdict.count, 3) }
            let blocked = crossing.update(next)
            hitShelf = hitShelf || blocked.reason == .seedGeometry
            XCTAssertFalse(blocked.allow)
        }
        XCTAssertTrue(hitShelf)
        XCTAssertEqual(replay.report.reviews["confirmed"], 1)
        XCTAssertEqual(replay.report.stages.values.reduce(0, +), 4)
        let point = try XCTUnwrap(replay.report.ticks.last?.projected)
        XCTAssertLessThan(Point2(point[0], point[1]).distance(to: Point2(650, 1730)), 25)
        let reset = try XCTUnwrap(stream.update(tMs: 1350, position: Point2(0, 980), stepCount: 11, imu: []))
        replay.update(reset, count: 11, index: index)
        XCTAssertNil(replay.report.ticks.last?.projected)
        XCTAssertEqual(replay.report.pendingAtEnd, 0)
    }
}
