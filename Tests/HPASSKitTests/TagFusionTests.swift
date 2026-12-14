import XCTest
@testable import HPASSKit

/// Tag-anchored correction + quality screening: a synthetic path along x with a middle stretch of the track pushed 12 m off
final class TagFusionTests: XCTestCase {
    func scenario() -> (track: [(tMs: Int64, p: Point2)], ble: [BLESample], tags: [String: Point2]) {
        var tags: [String: Point2] = [:]
        for i in 0..<120 { tags["T\(i)"] = Point2(Double(i) * 50, i % 2 == 0 ? 150 : -150) }
        var track: [(tMs: Int64, p: Point2)] = [], ble: [BLESample] = []
        for k in 0..<600 {                       // 60 s, 1 m/s
            let t = Int64(k * 100), x = Double(k) * 10
            let drift = (200...400).contains(k) ? 1200.0 : 0   // 12 m off during 20–40 s
            track.append((t, Point2(x, drift)))
            if k % 2 == 0 {
                let i = min(Int(x / 50), 119)
                ble.append(BLESample(tMs: t, id: "T\(i)", rssi: -66))
            }
        }
        return (track, ble, tags)
    }

    func testCorrectorPullsDriftBack() {
        let s = scenario()
        let c = TagTrajectoryCorrector(tagPositions: s.tags)
        c.smoothCm = 600
        guard let (fn, st) = c.solve(track: s.track, ble: s.ble) else { return XCTFail("no solution") }
        XCTAssertGreaterThan(st.maxShiftM, 10)
        XCTAssertLessThan(st.afterMedianM, 2.5)
        XCTAssertLessThan(abs(fn(30_000).y + 1200), 300)   // the off stretch pulled back
        XCTAssertLessThan(abs(fn(5_000).y), 300)           // normal stretches untouched
    }

    func testGateRejectsDriftedSession() {
        let s = scenario()
        let g = SessionQualityGate(tagPositions: s.tags)
        g.minGoodSamples = 0
        let v = g.evaluate(name: "x", track: s.track, ble: s.ble, mag: [], others: nil, othersBuilder: nil)
        XCTAssertGreaterThan(v.report.bad, 0)
        XCTAssertFalse(v.report.kept)                       // 1/3 of judgeable segments fail > 30%
        let ok = g.evaluate(name: "y", track: s.track.map { ($0.tMs, Point2($0.p.x, 0)) }, ble: s.ble, mag: [], others: nil, othersBuilder: nil)
        XCTAssertTrue(ok.report.kept)
        XCTAssertEqual(ok.report.bad, 0)
    }

    /// A short session (30 s, 3 judgeable segments) with only 1 off: drop that segment and its neighbours, but keep the session
    func testGateKeepsShortSessionWithOneBadWindow() {
        let s = scenario()
        let g = SessionQualityGate(tagPositions: s.tags)
        g.minGoodSamples = 0
        let track = s.track.filter { $0.tMs < 30_000 }.map { t -> (tMs: Int64, p: Point2) in
            (t.tMs, Point2(t.p.x, t.tMs >= 20_000 ? 1200 : 0))
        }
        let ble = s.ble.filter { $0.tMs < 30_000 }
        let v = g.evaluate(name: "z", track: track, ble: ble, mag: [], others: nil, othersBuilder: nil)
        XCTAssertEqual(v.report.bad, 1)
        XCTAssertTrue(v.report.kept)
        XCTAssertFalse(v.report.droppedSpans.isEmpty)
    }

    func testShelfSignParse() {
        XCTAssertEqual(ShelfSigns.parse("082-20")?.aisle, 82)
        XCTAssertEqual(ShelfSigns.parse("O82 - 2O")?.bay, 20)
        XCTAssertEqual(ShelfSigns.parse("Bay 067-02 ABC")?.aisle, 67)
        XCTAssertNil(ShelfSigns.parse("1082-201"))
        XCTAssertNil(ShelfSigns.parse("IP54"))
    }

    /// Shelf labels only, no BLE tags: a label read every 10 s (user in the aisle at y≈0), the track 12 m off for 20 s in the middle
    func testSignsAloneCorrectDrift() {
        let s = scenario()
        // Region: x within ±150 of the true position when read, y in [-100, 100]
        var signs: [TagTrajectoryCorrector.SignObservation] = []
        for k in stride(from: 0, to: 600, by: 50) {
            let x = Double(k) * 10
            signs.append(.init(tMs: Int64(k * 100), region: { p in Point2(min(max(p.x, x - 150), x + 150), min(max(p.y, -100), 100)) }))
        }
        let c = TagTrajectoryCorrector(tagPositions: [:])
        c.smoothCm = 600
        guard let (fn, st) = c.solve(track: s.track, ble: [], signs: signs) else { return XCTFail("no solution") }
        XCTAssertEqual(st.signs, signs.count)
        XCTAssertLessThan(abs(fn(30_000).y + 1200), 300)
        XCTAssertLessThan(abs(fn(5_000).y), 150)
        // Quality check: the off stretch is flagged
        let g = SessionQualityGate(tagPositions: [:])
        g.minGoodSamples = 0
        let dist: [(tMs: Int64, distanceTo: (Point2) -> Double)] = signs.map { sg in (sg.tMs, { p in p.distance(to: sg.region(p)) }) }
        let v = g.evaluate(name: "x", track: s.track, ble: [], mag: [], others: nil, othersBuilder: nil, signs: dist)
        XCTAssertGreaterThan(v.report.bad, 0)
    }
}


final class TagRangeFixTests: XCTestCase {
    func testFixAndNearestConsistent() {
        // User at (1000, 500); four tags around at 1–3 m, signal ranges 3.5–6 m
        let tags: [TagRangeFix.Tag] = [(Point2(1100, 500), 350), (Point2(900, 600), 420), (Point2(1000, 300), 600), (Point2(1250, 450), 600)]
        let f = TagRangeFix.fix(tags)!
        XCTAssertLessThan(f.position.distance(to: Point2(1000, 500)), 250)
        XCTAssertEqual(TagRangeFix.agreement(tags, at: Point2(1000, 500)), 1)
        // Track drifted to (3000, 500): the nearest consistent point returns near the tags
        let q = TagRangeFix.nearestConsistent(tags, to: Point2(3000, 500))!
        XCTAssertLessThan(q.distance(to: Point2(1000, 500)), 700)
    }

    func testMapHeading() {
        // Map up = 318°; compass 318° → facing map up (-y) = π; compass 48° (90° clockwise from up) → facing +x = π/2
        XCTAssertEqual(abs(TagRangeFix.mapHeading(compassDeg: 318, mapUpBearingDeg: 318)), Double.pi, accuracy: 1e-9)
        XCTAssertEqual(TagRangeFix.mapHeading(compassDeg: 48, mapUpBearingDeg: 318), Double.pi / 2, accuracy: 1e-9)
    }
}
