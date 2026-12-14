import XCTest
import Foundation
@testable import HPASSKit

// MARK: - Reproducible pseudo-random numbers

/// Linear congruential + Box-Muller. Tests must be reproducible, so no systemRandom.
struct FPLCG {
    private var state: UInt64

    init(seed: UInt64) {
        state = seed &* 6364136223846793005 &+ 1442695040888963407
    }

    mutating func next01() -> Double {
        state = state &* 6364136223846793005 &+ 1442695040888963407
        return Double(state >> 11) / Double(UInt64(1) << 53)
    }

    mutating func gauss() -> Double {
        let u1 = Swift.max(next01(), 1e-12)
        let u2 = next01()
        return (-2.0 * log(u1)).squareRoot() * cos(2.0 * Double.pi * u2)
    }
}

// MARK: - Synthetic site

/// A corridor + 10 shelves. The layout is deliberately asymmetric (a very close end cap C1_1 on the left),
/// so a "global RSSI offset" cannot be imitated by any position and an offset mismatch always biases the estimate.
struct FPTestStore {

    static let spacing: Double = 150
    static let pointCount: Int = 10

    static let shelves: [(code: String, pos: Point2)] = [
        ("A1_1", Point2(0, -200)),
        ("A2_1", Point2(300, -200)),
        ("A3_1", Point2(600, -200)),
        ("A4_1", Point2(900, -200)),
        ("A5_1", Point2(1200, -200)),
        ("B1_1", Point2(0, 200)),
        ("B2_1", Point2(450, 200)),
        ("B3_1", Point2(900, 200)),
        ("B4_1", Point2(1350, 200)),
        ("C1_1", Point2(75, -80)),
    ]

    // Log-distance path loss model: RSSI(d) = RSSI0 - 10*n*log10(d/d0)
    static let d0: Double = 30
    static let rssi0: Double = -45
    static let pathLossN: Double = 2.2

    static func expectedRSSI(shelf: Point2, at p: Point2) -> Double {
        let d = Swift.max(p.distance(to: shelf), d0)
        return rssi0 - 10.0 * pathLossN * log10(d / d0)
    }

    static func pointId(_ i: Int) -> String { "p\(i)" }
    static func pointPosition(_ i: Int) -> Point2 { Point2(Double(i) * spacing, 0) }

    /// 2 tags per shelf, to verify aggregation of "several tags on the same shelf"
    static let tagToShelf: [String: String] = {
        var m: [String: String] = [:]
        for s in FPTestStore.shelves {
            m["\(s.code)-T0"] = s.code
            m["\(s.code)-T1"] = s.code
        }
        return m
    }()

    /// Fingerprint database: interval = expected value ± halfWidth (=> sigma = halfWidth/2, floored by sigmaFloor 3 dB)
    static func fingerprints(halfWidth: Double = 5.0, visibleFloor: Double = -88.0) -> [FingerprintPoint] {
        var out: [FingerprintPoint] = []
        for i in 0..<pointCount {
            let pos = pointPosition(i)
            var ranges: [ShelfRange] = []
            for s in shelves {
                let e = expectedRSSI(shelf: s.pos, at: pos)
                if e < visibleFloor { continue }
                ranges.append(ShelfRange(shelfCode: s.code,
                                         minRSSI: Int((e - halfWidth).rounded()),
                                         maxRSSI: Int((e + halfWidth).rounded()),
                                         type: 1))
            }
            var nb: [String] = []
            if i > 0 { nb.append(pointId(i - 1)) }
            if i < pointCount - 1 { nb.append(pointId(i + 1)) }
            out.append(FingerprintPoint(id: pointId(i), x: pos.x, y: pos.y, ranges: ranges, neighbours: nb))
        }
        return out
    }

    /// Generate one frame of readings for a true position.
    static func readings(at p: Point2, tMs: Int64, rng: inout FPLCG,
                         noise: Double = 3.0, repeats: Int = 3,
                         bias: Double = 0.0, visibleFloor: Double = -90.0) -> [BLEReading] {
        var out: [BLEReading] = []
        var k: Int64 = 0
        for s in shelves {
            let e = expectedRSSI(shelf: s.pos, at: p)
            if e < visibleFloor { continue }
            for tag in 0..<2 {
                for _ in 0..<repeats {
                    let v = e + bias + rng.gauss() * noise
                    let clamped = Swift.max(Swift.min(v, -20.0), -120.0)
                    out.append(BLEReading(tagId: "\(s.code)-T\(tag)", rssi: Int(clamped.rounded()),
                                          type: 1, tMs: tMs + k))
                    k += 1
                }
            }
        }
        return out
    }
}

// MARK: - Tests

final class PositioningTests: XCTestCase {

    private func makePositioner(_ mutate: (inout PositioningConfig) -> Void = { _ in }) -> FingerprintPositioner {
        var cfg = PositioningConfig()
        mutate(&cfg)
        return FingerprintPositioner(points: FPTestStore.fingerprints(),
                                     tagToShelf: FPTestStore.tagToShelf,
                                     config: cfg)
    }

    // MARK: 1. Static accuracy

    func testStaticAccuracyWithinOnePointSpacing() {
        var rng = FPLCG(seed: 20240501)
        let tol = 1.5 * FPTestStore.spacing   // 1.5 survey point spacings
        for i in 1..<(FPTestStore.pointCount - 1) {
            let truth = FPTestStore.pointPosition(i)
            let pos = makePositioner { $0.useGraphSmoothing = false }
            pos.add(FPTestStore.readings(at: truth, tMs: 1000, rng: &rng))
            guard let est = pos.estimate(nowMs: 2000) else {
                return XCTFail("point \(i) got no estimate")
            }
            XCTAssertEqual(est.position.x, truth.x, accuracy: tol, "point \(i) x error too large")
            XCTAssertEqual(est.position.y, truth.y, accuracy: tol, "point \(i) y error too large")
            let acceptable = [FPTestStore.pointId(i - 1), FPTestStore.pointId(i), FPTestStore.pointId(i + 1)]
            XCTAssertTrue(acceptable.contains(est.pointId ?? ""), "point \(i) best match went to \(est.pointId ?? "nil")")
            XCTAssertGreaterThan(est.readingsUsed, 0)
            XCTAssertFalse(est.candidates.isEmpty)
        }
    }

    // MARK: 2. Walking track

    func testWalkIsTrackedMonotonically() {
        var rng = FPLCG(seed: 777)
        let pos = makePositioner()
        var xs: [Double] = []
        for f in 0..<14 {
            let truth = Point2(Double(f) * 100.0, 0)
            let t = Int64(f + 1) * 1000
            pos.add(FPTestStore.readings(at: truth, tMs: t - 400, rng: &rng))
            guard let est = pos.estimate(nowMs: t) else {
                return XCTFail("frame \(f) has no estimate")
            }
            xs.append(est.position.x)
            XCTAssertEqual(est.position.x, truth.x, accuracy: 300.0, "frame \(f) too far off")
        }
        XCTAssertLessThan(xs[0], 300.0)
        XCTAssertGreaterThan(xs[xs.count - 1], 1050.0)
        for i in 1..<xs.count {
            XCTAssertGreaterThan(xs[i], xs[i - 1] - 150.0, "frame \(i) moves clearly backward")
        }
    }

    // MARK: 3. A single far-away burst must not teleport

    func testSingleFarBurstDoesNotTeleportWithSmoothing() {
        let truth = FPTestStore.pointPosition(1)
        let far = FPTestStore.pointPosition(8)

        // Narrow the window to the frame interval so the "burst frame" window holds only far readings.
        // With the default 1500 ms window it would also hold the previous frame's real readings,
        // the WKNN centroid would fall between them, and the control could not show a "full teleport".
        func run(smoothing: Bool) -> [Double] {
            var rng = FPLCG(seed: 4242)
            let pos = makePositioner {
                $0.useGraphSmoothing = smoothing
                $0.windowMs = 1000
                $0.maxWindowMs = 1000
            }
            var xs: [Double] = []
            for f in 0..<8 {
                let t = Int64(f + 1) * 1000
                let src = (f == 4) ? far : truth
                pos.add(FPTestStore.readings(at: src, tMs: t - 400, rng: &rng))
                if let e = pos.estimate(nowMs: t) { xs.append(e.position.x) }
            }
            return xs
        }

        let smoothed = run(smoothing: true)
        XCTAssertEqual(smoothed.count, 8)
        for (i, x) in smoothed.enumerated() {
            XCTAssertLessThan(x, 500.0, "with graph smoothing on, frame \(i) was carried off by the far burst")
        }
        // Back near the true point right after the burst
        XCTAssertEqual(smoothed[7], truth.x, accuracy: 200.0)

        let raw = run(smoothing: false)
        XCTAssertEqual(raw.count, 8)
        XCTAssertGreaterThan(raw[4], 900.0, "with graph smoothing off, the far burst should teleport directly")
        XCTAssertLessThan(raw[3], 500.0)
    }

    // MARK: 4. Recover after a real jump

    func testRecoversAfterGenuineJump() {
        var rng = FPLCG(seed: 90210)
        let a = FPTestStore.pointPosition(1)
        let b = FPTestStore.pointPosition(8)
        let pos = makePositioner()
        for f in 0..<5 {
            let t = Int64(f + 1) * 1000
            pos.add(FPTestStore.readings(at: a, tMs: t - 400, rng: &rng))
            _ = pos.estimate(nowMs: t)
        }
        var last: Double = 0
        for f in 5..<12 {
            let t = Int64(f + 1) * 1000
            pos.add(FPTestStore.readings(at: b, tMs: t - 400, rng: &rng))
            if let e = pos.estimate(nowMs: t) { last = e.position.x }
        }
        XCTAssertEqual(last, b.x, accuracy: 350.0, "did not recover after a real jump")
    }

    // MARK: 5. Widen the window automatically when readings are sparse

    func testWindowExtensionWhenReadingsAreSparse() {
        let tags = FPTestStore.shelves.map { "\($0.code)-T0" }
        // 6 readings, one per 500 ms; only 3 inside a 1500 ms window
        func feed(_ p: FingerprintPositioner) {
            for (i, tag) in tags.prefix(6).enumerated() {
                p.add([BLEReading(tagId: tag, rssi: -60, type: 1, tMs: Int64(200 + i * 500))])
            }
        }

        let narrow = makePositioner {
            $0.minReadings = 1
            $0.useGraphSmoothing = false
        }
        feed(narrow)
        guard let e1 = narrow.estimate(nowMs: 3000) else { return XCTFail("no estimate with the narrow window") }
        XCTAssertEqual(e1.readingsUsed, 3, "only 3 readings should be inside the 1500 ms window")

        let wide = makePositioner {
            $0.minReadings = 5
            $0.maxWindowMs = 3000
            $0.useGraphSmoothing = false
        }
        feed(wide)
        guard let e2 = wide.estimate(nowMs: 3000) else { return XCTFail("no estimate after widening the window") }
        XCTAssertEqual(e2.readingsUsed, 6, "should widen to maxWindowMs when readings are scarce")
    }

    // MARK: 6. Robustness

    func testReturnsNilWithoutUsableReadings() {
        let pos = makePositioner()
        XCTAssertNil(pos.estimate(nowMs: 1000), "must return nil without readings")
        XCTAssertTrue(pos.scores(nowMs: 1000).isEmpty)

        // Only unknown tags
        pos.add([BLEReading(tagId: "UNKNOWN-1", rssi: -50, type: 1, tMs: 900),
                 BLEReading(tagId: "UNKNOWN-2", rssi: -55, type: 1, tMs: 950)])
        XCTAssertNil(pos.estimate(nowMs: 1000), "unknown tags should be ignored")

        // Readings too weak
        pos.reset()
        pos.add([BLEReading(tagId: "A1_1-T0", rssi: -120, type: 1, tMs: 900)])
        XCTAssertNil(pos.estimate(nowMs: 1000), "readings below minRSSI should be dropped")

        // Empty fingerprint database
        let empty = FingerprintPositioner(points: [], tagToShelf: FPTestStore.tagToShelf)
        empty.add([BLEReading(tagId: "A1_1-T0", rssi: -50, type: 1, tMs: 900)])
        XCTAssertNil(empty.estimate(nowMs: 1000))
        XCTAssertFalse(empty.validate().isEmpty)
    }

    func testScoresFormDistributionAndSeedWorks() {
        var rng = FPLCG(seed: 31337)
        let pos = makePositioner()
        pos.seed(position: FPTestStore.pointPosition(3))
        pos.add(FPTestStore.readings(at: FPTestStore.pointPosition(3), tMs: 600, rng: &rng))
        let s = pos.scores(nowMs: 1000)
        XCTAssertEqual(s.count, FPTestStore.pointCount)
        let total = s.values.reduce(0, +)
        XCTAssertEqual(total, 1.0, accuracy: 1e-6)
        let best = s.max { $0.value < $1.value }
        XCTAssertEqual(best?.key, "p3")
        XCTAssertNotNil(pos.estimate(nowMs: 1000))
        pos.reset()
        XCTAssertNil(pos.estimate(nowMs: 1000))
    }

    // MARK: 7. Confidence

    func testConfidenceIsLowerInAmbiguousSpots() {
        var rng = FPLCG(seed: 5150)
        // Clear: standing exactly on a survey point, 1 dB noise, many readings
        let clear = makePositioner { $0.useGraphSmoothing = false }
        clear.add(FPTestStore.readings(at: FPTestStore.pointPosition(4), tMs: 600,
                                       rng: &rng, noise: 1.0, repeats: 5))
        guard let a = clear.estimate(nowMs: 1000) else { return XCTFail("no estimate at the clear point") }

        // Fuzzy: standing between two survey points, 10 dB noise, few readings
        let fuzzy = makePositioner { $0.useGraphSmoothing = false }
        fuzzy.add(FPTestStore.readings(at: Point2(525, 0), tMs: 600,
                                       rng: &rng, noise: 10.0, repeats: 1))
        guard let b = fuzzy.estimate(nowMs: 1000) else { return XCTFail("no estimate at the fuzzy point") }

        XCTAssertGreaterThan(a.confidence, 0.35, "confidence too low at the clear point")
        XCTAssertLessThan(b.confidence, a.confidence - 0.08, "the fuzzy point should have clearly lower confidence")
        XCTAssertGreaterThan(b.uncertaintyCm, a.uncertaintyCm, "the fuzzy point should have a larger uncertainty radius")
        XCTAssertTrue(a.confidence >= 0 && a.confidence <= 1)
        XCTAssertTrue(b.confidence >= 0 && b.confidence <= 1)
    }

    // MARK: 8. Offset mismatch & calibration

    func testWrongOffsetDegradesAccuracy() {
        let truths = [0, 1, 8, 9].map { FPTestStore.pointPosition($0) }

        func meanError(offset: Double) -> Double {
            var rng = FPLCG(seed: 8888)
            var sum = 0.0
            var n = 0
            for truth in truths {
                for f in 0..<3 {
                    let pos = makePositioner {
                        $0.useGraphSmoothing = false
                        $0.rssiOffset = offset
                    }
                    let t = Int64(f + 1) * 1000
                    // The new phone model reads systematically 8 dB higher than the fingerprint database
                    pos.add(FPTestStore.readings(at: truth, tMs: t - 400, rng: &rng, bias: 8.0))
                    if let e = pos.estimate(nowMs: t) {
                        sum += e.position.distance(to: truth)
                        n += 1
                    }
                }
            }
            return n > 0 ? sum / Double(n) : .infinity
        }

        let good = meanError(offset: -8.0)
        let bad = meanError(offset: 0.0)
        XCTAssertLessThan(good, 200.0, "error should be small when correctly calibrated, got \(good)")
        XCTAssertGreaterThan(bad, good + 100.0, "an 8 dB offset mismatch should be clearly worse: \(bad) vs \(good)")
    }

    func testCalibratorFitRecoversOffset() {
        var rng = FPLCG(seed: 112233)
        var byPoint: [String: [BLEReading]] = [:]
        for i in 0..<FPTestStore.pointCount {
            var rs: [BLEReading] = []
            for w in 0..<4 {
                rs += FPTestStore.readings(at: FPTestStore.pointPosition(i),
                                           tMs: Int64(w) * 1500 + 100, rng: &rng,
                                           noise: 2.0, repeats: 5, bias: 8.0)
            }
            byPoint[FPTestStore.pointId(i)] = rs
        }
        let cal = RSSICalibrator.fit(readingsByPoint: byPoint,
                                    points: FPTestStore.fingerprints(),
                                    tagToShelf: FPTestStore.tagToShelf)
        XCTAssertGreaterThan(cal.samples, 10)
        XCTAssertEqual(cal.scale, 1.0, accuracy: 1e-9, "scale must stay 1 with fitScale=false")
        XCTAssertEqual(cal.offset, -8.0, accuracy: 2.0, "failed to recover the injected 8 dB offset: \(cal.offset)")
        XCTAssertGreaterThan(cal.score, cal.scoreBefore)
        XCTAssertFalse(cal.curve.isEmpty)
    }

    func testCalibratorFitScaleStaysNearUnity() {
        var rng = FPLCG(seed: 445566)
        var byPoint: [String: [BLEReading]] = [:]
        for i in 0..<FPTestStore.pointCount {
            var rs: [BLEReading] = []
            for w in 0..<3 {
                rs += FPTestStore.readings(at: FPTestStore.pointPosition(i),
                                           tMs: Int64(w) * 1500 + 100, rng: &rng,
                                           noise: 2.0, repeats: 5, bias: 8.0)
            }
            byPoint[FPTestStore.pointId(i)] = rs
        }
        let cal = RSSICalibrator.fit(readingsByPoint: byPoint,
                                     points: FPTestStore.fingerprints(),
                                     tagToShelf: FPTestStore.tagToShelf,
                                     fitScale: true)
        // A pure shift was injected, so the slope should be close to 1
        XCTAssertEqual(cal.scale, 1.0, accuracy: 0.08, "fitted a clear slope for a pure shift: \(cal.scale)")
        XCTAssertEqual(cal.scale * (-70.0) + cal.offset, -78.0, accuracy: 3.0,
                       "the correction at typical RSSI should be close to -8 dB")
    }

    func testCalibratorFitBlindRecoversOffset() {
        var rng = FPLCG(seed: 998877)
        var all: [BLEReading] = []
        for f in 0..<20 {
            let truth = Point2(Double(f) * 70.0, 0)
            all += FPTestStore.readings(at: truth, tMs: Int64(f) * 1500 + 100, rng: &rng,
                                        noise: 2.0, repeats: 4, bias: 8.0)
        }
        let cal = RSSICalibrator.fitBlind(readings: all,
                                         points: FPTestStore.fingerprints(),
                                         tagToShelf: FPTestStore.tagToShelf)
        XCTAssertGreaterThan(cal.samples, 5)
        XCTAssertEqual(cal.offset, -8.0, accuracy: 3.0, "blind calibration failed to recover the offset: \(cal.offset)")
        XCTAssertGreaterThan(cal.score, cal.scoreBefore)
    }

    func testCalibratorHandlesEmptyInput() {
        let cal = RSSICalibrator.fit(readingsByPoint: [:], points: FPTestStore.fingerprints(),
                                     tagToShelf: FPTestStore.tagToShelf)
        XCTAssertEqual(cal.samples, 0)
        XCTAssertEqual(cal.offset, 0.0, accuracy: 1e-9)
        XCTAssertTrue(cal.curve.isEmpty)

        let blind = RSSICalibrator.fitBlind(readings: [], points: FPTestStore.fingerprints(),
                                            tagToShelf: FPTestStore.tagToShelf)
        XCTAssertEqual(blind.samples, 0)
    }

    // MARK: 9. validate()

    func testValidateIsCleanOnGoodData() {
        let pos = makePositioner()
        XCTAssertTrue(pos.validate().isEmpty, "validate() should be empty on clean data: \(pos.validate())")
    }

    func testValidateCatchesSeededProblems() {
        var pts = FPTestStore.fingerprints()
        // a) Duplicate id
        pts.append(FingerprintPoint(id: "p0", x: 0, y: 0, ranges: pts[0].ranges, neighbours: ["p1"]))
        // b) Empty intervals + dangling neighbour + isolated point
        pts.append(FingerprintPoint(id: "bad_empty", x: 5000, y: 5000, ranges: [], neighbours: ["nope"]))
        pts.append(FingerprintPoint(id: "bad_lonely", x: 6000, y: 6000,
                                    ranges: [ShelfRange(shelfCode: "A1_1", minRSSI: -70, maxRSSI: -60, type: 1)],
                                    neighbours: []))
        // c) min > max / RSSI out of range / interval too wide / unknown shelf
        pts.append(FingerprintPoint(id: "bad_ranges", x: 7000, y: 7000, ranges: [
            ShelfRange(shelfCode: "A1_1", minRSSI: -40, maxRSSI: -70, type: 1),
            ShelfRange(shelfCode: "A2_1", minRSSI: -200, maxRSSI: 50, type: 1),
            ShelfRange(shelfCode: "A3_1", minRSSI: -95, maxRSSI: -40, type: 1),
            ShelfRange(shelfCode: "GHOST_1", minRSSI: -70, maxRSSI: -60, type: 1),
            ShelfRange(shelfCode: "", minRSSI: -70, maxRSSI: -60, type: 1),
        ], neighbours: ["bad_lonely"]))
        // d) Coinciding coordinates
        pts.append(FingerprintPoint(id: "bad_dup_xy", x: FPTestStore.pointPosition(2).x, y: 0,
                                    ranges: pts[2].ranges, neighbours: ["p2"]))

        var mapping = FPTestStore.tagToShelf
        mapping["ORPHAN-TAG"] = "UNUSED_SHELF_1"     // e) shelf in the mapping but not in the fingerprint database

        let pos = FingerprintPositioner(points: pts, tagToShelf: mapping)
        let msgs = pos.validate()

        func has(_ needle: String) -> Bool { msgs.contains { $0.contains(needle) } }

        XCTAssertTrue(has("Duplicate fingerprint point id: p0"), "duplicate id not reported: \(msgs)")
        XCTAssertTrue(has("bad_empty") && has("has no RSSI interval"), "empty interval not reported: \(msgs)")
        XCTAssertTrue(has("neighbour nope does not exist"), "dangling neighbour not reported: \(msgs)")
        XCTAssertTrue(has("bad_lonely") && has("has no neighbours"), "isolated point not reported: \(msgs)")
        XCTAssertTrue(has("minRSSI(-40) > maxRSSI(-70)"), "min>max not reported: \(msgs)")
        XCTAssertTrue(has("RSSI out of range"), "RSSI out of range not reported: \(msgs)")
        XCTAssertTrue(has("interval too wide"), "too-wide interval not reported: \(msgs)")
        XCTAssertTrue(has("empty shelfCode"), "empty shelf code not reported: \(msgs)")
        XCTAssertTrue(has("share coordinates"), "coinciding coordinates not reported: \(msgs)")
        XCTAssertTrue(has("missing from the tag mapping"), "GHOST_1 coverage problem not reported: \(msgs)")
        XCTAssertTrue(has("have no interval in the fingerprint database"), "UNUSED_SHELF_1 not reported: \(msgs)")
        XCTAssertTrue(has("Asymmetric"), "asymmetric neighbours not reported: \(msgs)")

        // validate() is read-only, repeated calls agree
        XCTAssertEqual(pos.validate().count, msgs.count)
    }

    func testEmptyMappingIsReported() {
        let pos = FingerprintPositioner(points: FPTestStore.fingerprints(), tagToShelf: [:])
        XCTAssertTrue(pos.validate().contains { $0.contains("Tag → shelf mapping is empty") })
    }

    // MARK: 10. Still works with anomalous data

    func testSurvivesDirtyDatabase() {
        var rng = FPLCG(seed: 24680)
        var pts = FPTestStore.fingerprints()
        pts.append(FingerprintPoint(id: "ghost", x: 9000, y: 9000, ranges: [], neighbours: ["nope"]))
        pts.append(FingerprintPoint(id: "p0", x: 0, y: 0, ranges: [], neighbours: []))   // duplicate id
        let pos = FingerprintPositioner(points: pts, tagToShelf: FPTestStore.tagToShelf)

        for f in 0..<4 {
            let t = Int64(f + 1) * 1000
            pos.add(FPTestStore.readings(at: FPTestStore.pointPosition(5), tMs: t - 400, rng: &rng))
            pos.add([BLEReading(tagId: "NOT-A-TAG", rssi: -50, type: 1, tMs: t - 300)])
        }
        guard let e = pos.estimate(nowMs: 4000) else { return XCTFail("no estimate with dirty data") }
        XCTAssertEqual(e.position.x, FPTestStore.pointPosition(5).x, accuracy: 300.0)
        XCTAssertNotEqual(e.pointId, "ghost", "a point with empty intervals should not win")
        // p0's duplicate entry is dropped, the first one still has intervals
        XCTAssertEqual(pos.scores(nowMs: 4000).count, FPTestStore.pointCount + 1)
    }

    func testTypeFallbackWhenDatabaseOnlyHasOtherType() {
        // The database has only type=0 while the phone reads type=1: should fall back instead of counting everything as "unexpected shelves"
        let base = FPTestStore.fingerprints()
        var pts: [FingerprintPoint] = []
        for p in base {
            let ranges = p.ranges.map {
                ShelfRange(shelfCode: $0.shelfCode, minRSSI: $0.minRSSI, maxRSSI: $0.maxRSSI, type: 0)
            }
            pts.append(FingerprintPoint(id: p.id, x: p.x, y: p.y, ranges: ranges, neighbours: p.neighbours))
        }
        var rng = FPLCG(seed: 13579)
        let pos = FingerprintPositioner(points: pts, tagToShelf: FPTestStore.tagToShelf)
        pos.add(FPTestStore.readings(at: FPTestStore.pointPosition(6), tMs: 600, rng: &rng))
        guard let e = pos.estimate(nowMs: 1000) else { return XCTFail("type fallback failed, no estimate") }
        XCTAssertEqual(e.position.x, FPTestStore.pointPosition(6).x, accuracy: 300.0)
    }
}
