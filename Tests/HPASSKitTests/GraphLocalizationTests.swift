import XCTest
@testable import HPASSKit

/// A scaled-down large site: 7 parallel long vertical aisles (same length, 3.6 m apart) with a horizontal corridor above and below.
/// Main checks: does cold start find the right aisle, does it keep tracking, do corridor constraints help.
final class GraphLocalizationTests: XCTestCase {

    private let width = 3000.0, height = 3300.0
    private let aisleXs: [Double] = (0..<7).map { 400 + Double($0) * 360 }
    private let topY = 250.0, bottomY = 3050.0

    private lazy var crosses: [CrossSegment] = {
        var c: [CrossSegment] = aisleXs.enumerated().map { i, x in
            CrossSegment(code: "V\(i)", a: Point2(x, topY), b: Point2(x, bottomY), lineWidth: 140)
        }
        c.append(CrossSegment(code: "Ht", a: Point2(300, topY), b: Point2(aisleXs.last! + 100, topY), lineWidth: 140))
        c.append(CrossSegment(code: "Hb", a: Point2(300, bottomY), b: Point2(aisleXs.last! + 100, bottomY), lineWidth: 140))
        return c
    }()

    /// World field: different structure in different places, varying on a 3–6 m scale along the aisles.
    private func field(_ p: Point2) -> MagneticFeature {
        let x = p.x / 100, y = p.y / 100
        let bz = -43 + 6 * sin(1.3 * x + 0.5 * y + 0.3) + 5 * sin(0.4 * x - 1.1 * y + 1.2) + 3 * sin(2.1 * x + 1.7 * y)
        let bh = 25 + 7 * sin(0.9 * x - 0.8 * y + 2.0) + 4 * sin(1.7 * x + 0.6 * y) + 3 * sin(0.3 * x + 1.9 * y + 0.7)
        return MagneticFeature(total: (bz * bz + bh * bh).squareRoot(), vertical: bz, horizontal: bh)
    }

    private func surveyMap(noise: Double, seed: UInt64) -> MagneticFieldMap {
        var rng = MagRNG(seed: seed)
        let b = MagneticFieldBuilder(widthCm: width, heightCm: height)
        // Each aisle centre line ± 40 cm, walked once in each direction: sample directly at these positions
        for x in aisleXs {
            for dx in [-40.0, 0, 40.0] {
                for pass in 0..<2 {
                    var y = topY
                    while y <= bottomY {
                        let p = Point2(x + dx, y)
                        let f = field(p)
                        b.add(position: p, feature: MagneticFeature(total: f.total + noise * rng.normal(),
                                                                    vertical: f.vertical + noise * rng.normal(),
                                                                    horizontal: f.horizontal + noise * rng.normal()))
                        y += 10 + Double(pass) * 3
                    }
                }
            }
        }
        for y in [topY, bottomY] {
            for dy in [-40.0, 0, 40.0] {
                var x = 300.0
                while x <= aisleXs.last! + 100 {
                    let p = Point2(x, y + dy)
                    let f = field(p)
                    b.add(position: p, feature: MagneticFeature(total: f.total + noise * rng.normal(),
                                                                vertical: f.vertical + noise * rng.normal(),
                                                                horizontal: f.horizontal + noise * rng.normal()))
                    x += 10
                }
            }
        }
        return b.build(minSamples: 3)
    }

    /// Route: enter aisle 2 from the top corridor and walk down, reach the bottom corridor, switch to aisle 4 and walk up, then aisle 6 and walk down.
    private var route: [Point2] {
        [Point2(aisleXs[1], topY), Point2(aisleXs[1], bottomY), Point2(aisleXs[3], bottomY),
         Point2(aisleXs[3], topY), Point2(aisleXs[5], topY), Point2(aisleXs[5], bottomY)]
    }

    private struct Result { var errors: [Double]; var wrongAisle: Int; var total: Int; var convergedAt: Double? }

    private func run(cold: Bool, useWalkable: Bool, seed: UInt64, headingOffsetDeg: Double = 5,
                     config: MagneticConfig = .init()) -> Result {
        let map = surveyMap(noise: 0.4, seed: seed)
        let walk = useWalkable ? WalkableMap(crosses: crosses, widthCm: width, heightCm: height) : nil
        let loc = MagneticLocalizer(field: map, walkable: walk, config: config, seed: seed)
        loc.reset(start: cold ? nil : route[0], spreadCm: 80)
        var rng = MagRNG(seed: seed &+ 99)
        var errors: [Double] = [], wrong = 0, total = 0, walked = 0.0
        var convergedAt: Double?
        for k in 0..<(route.count - 1) {
            let a = route[k], b = route[k + 1]
            let n = Int(a.distance(to: b) / 70)
            for s in 1...n {
                let d = Point2((b.x - a.x) / Double(n), (b.y - a.y) / Double(n))
                let truth = Point2(a.x + d.x * Double(s), a.y + d.y * Double(s))
                let ang = (headingOffsetDeg + 0.5 * rng.normal()) * Double.pi / 180
                let sc = 1.04 + 0.02 * rng.normal()
                let delta = Point2((d.x * cos(ang) - d.y * sin(ang)) * sc, (d.x * sin(ang) + d.y * cos(ang)) * sc)
                let f = field(truth)
                let obs = MagneticFeature(total: f.total + 0.5 * rng.normal(), vertical: f.vertical + 0.5 * rng.normal(),
                                          horizontal: f.horizontal + 0.5 * rng.normal())
                let est = loc.step(delta: delta, feature: obs)
                walked += 0.7
                if est.converged && convergedAt == nil { convergedAt = walked }
                if cold && convergedAt == nil { continue }          // the cold-start phase is not counted in the error
                errors.append(est.position.distance(to: truth))
                total += 1
                // Right aisle: x within ±1.8 m of the true aisle (aisles 3.6 m apart)
                if abs(est.position.x - truth.x) > 180 && abs(truth.y - topY) > 150 && abs(truth.y - bottomY) > 150 { wrong += 1 }
            }
        }
        errors.sort()
        return Result(errors: errors, wrongAisle: wrong, total: total, convergedAt: convergedAt)
    }

    func testWalkableMapCoversAislesAndBlocksShelves() {
        let w = WalkableMap(crosses: crosses, widthCm: width, heightCm: height)
        XCTAssertTrue(w.isWalkable(Point2(aisleXs[2], 1500)))
        XCTAssertFalse(w.isWalkable(Point2(aisleXs[2] + 180, 1500)))        // shelves between two aisles
        XCTAssertFalse(w.isSegmentClear(from: Point2(aisleXs[2], 1500), to: Point2(aisleXs[3], 1500)))
        XCTAssertTrue(w.isSegmentClear(from: Point2(aisleXs[2], 1500), to: Point2(aisleXs[2], 2500)))
        // Vertical aisles run at 90° (π/2)
        XCTAssertEqual(w.axisAngle(at: Point2(aisleXs[2], 1500)) ?? 0, Double.pi / 2, accuracy: 0.01)
        XCTAssertNil(w.axisAngle(at: Point2(aisleXs[2], topY)))             // junctions have no single direction
        XCTAssertGreaterThan(w.walkableAreaM2, 100)
    }

    func testKnownStartTracksAcrossAisles() {
        let r = run(cold: false, useWalkable: true, seed: 11)
        XCTAssertGreaterThan(r.total, 100)
        XCTAssertLessThan(r.errors[r.errors.count / 2], 120)
        XCTAssertLessThan(r.errors[Int(Double(r.errors.count) * 0.9)], 250)
        XCTAssertEqual(r.wrongAisle, 0)
    }

    /// Heading completely unknown at cold start: inertial direction off by 160° overall (as if compass / map bearing were completely wrong), still must find the right aisle.
    func testColdStartWithUnknownHeading() {
        let r = run(cold: true, useWalkable: true, seed: 31, headingOffsetDeg: 160)
        XCTAssertNotNil(r.convergedAt)
        XCTAssertLessThan(r.convergedAt ?? 999, 80)
        XCTAssertGreaterThan(r.total, 20)
        XCTAssertLessThan(r.errors[r.errors.count / 2], 200)
        XCTAssertLessThanOrEqual(Double(r.wrongAisle) / Double(max(r.total, 1)), 0.1)
    }

    /// Cold-start convergence gate: a fix is declared only after enough walking; the right aisle is still found after the fix.
    func testColdStartGateWaitsForMinimumPath() {
        var cfg = MagneticConfig()
        cfg.applyColdStartGate()
        XCTAssertGreaterThan(cfg.coldMinPathCm, 0)
        let r = run(cold: true, useWalkable: true, seed: 21, config: cfg)
        XCTAssertNotNil(r.convergedAt)
        XCTAssertGreaterThanOrEqual(r.convergedAt ?? 0, cfg.coldMinPathCm / 100 - 1)
        XCTAssertGreaterThan(r.total, 20)
        XCTAssertLessThan(r.errors[r.errors.count / 2], 200)
        XCTAssertLessThanOrEqual(Double(r.wrongAisle) / Double(max(r.total, 1)), 0.1)
    }

    /// magOnlyColdStartReports = false: magnetic-only cold start never declares a fix (the same walk fixes by default);
    /// after an external position prior is used it converges as usual; a known start is unaffected.
    func testMagOnlyColdStartCanBeSwitchedOff() {
        var off = MagneticConfig()
        off.magOnlyColdStartReports = false
        XCTAssertNotNil(run(cold: true, useWalkable: true, seed: 21).convergedAt)
        XCTAssertNil(run(cold: true, useWalkable: true, seed: 21, config: off).convergedAt)
        let a = run(cold: false, useWalkable: true, seed: 11)
        let b = run(cold: false, useWalkable: true, seed: 11, config: off)
        XCTAssertEqual(a.errors, b.errors)
        XCTAssertFalse(off.coldStartGateEnabled)                 // a different thing from the convergence gate
        let loc = MagneticLocalizer(field: surveyMap(noise: 0.4, seed: 2), config: off, seed: 2)
        loc.reset(start: nil)
        XCTAssertTrue(loc.magOnlyColdStartSuppressed)
        loc.applyPositionPrior(Point2(aisleXs[2], 1500), sigmaCm: 400, weight: 1)
        XCTAssertFalse(loc.magOnlyColdStartSuppressed)
    }

    /// The cold-start convergence gate has no effect on a known start (tracking): identical results with the same random seed.
    func testColdStartGateDoesNotAffectKnownStart() {
        var cfg = MagneticConfig()
        cfg.applyColdStartGate()
        let a = run(cold: false, useWalkable: true, seed: 11)
        let b = run(cold: false, useWalkable: true, seed: 11, config: cfg)
        XCTAssertEqual(a.errors, b.errors)
        XCTAssertEqual(a.wrongAisle, b.wrongAisle)
    }

    /// Cold start while standing still: the first observation update happens, but convergence must not be declared (a single reading cannot be unique).
    func testColdStartStandingStillNeverClaimsConvergence() {
        let map = surveyMap(noise: 0.4, seed: 2)
        let loc = MagneticLocalizer(field: map, walkable: WalkableMap(crosses: crosses, widthCm: width, heightCm: height), seed: 2)
        loc.reset(start: nil)
        let f = field(Point2(aisleXs[2], 1500))
        var est = loc.estimate()
        for _ in 0..<60 { est = loc.step(delta: .zero, feature: f) }
        XCTAssertGreaterThanOrEqual(est.updates, 1)
        XCTAssertFalse(est.converged)
    }

    /// After convergence, walking into a place with no field data must be declared lost (converged back to false), recovering once back where there is data.
    func testLostWhenWalkingOutOfMappedArea() {
        let b = MagneticFieldBuilder(widthCm: width, heightCm: height)
        // Only aisle 2 has data
        for y in stride(from: topY, through: bottomY, by: 10.0) {
            for dx in [-40.0, 0, 40] { let p = Point2(aisleXs[1] + dx, y); for _ in 0..<2 { b.add(position: p, feature: field(p)) } }
        }
        let map = b.build(minSamples: 3, fillRadiusCm: 60)
        let loc = MagneticLocalizer(field: map, seed: 4)        // no corridor constraint, so it can walk out
        loc.reset(start: Point2(aisleXs[1], 600), spreadCm: 40)
        var est = loc.estimate()
        for k in 1...20 { est = loc.step(delta: Point2(0, 70), feature: field(Point2(aisleXs[1], 600 + Double(k) * 70))) }
        XCTAssertTrue(est.converged)
        // Cross over to a place without data (toward aisle 4), arbitrary field readings
        for k in 1...30 { est = loc.step(delta: Point2(70, 0), feature: field(Point2(aisleXs[1] + Double(k) * 70, 2000))) }
        XCTAssertFalse(est.converged)
        XCTAssertGreaterThanOrEqual(loc.lostCount, 1)
    }

    func testColdStartFindsRightAisleAndConverges() {
        let r = run(cold: true, useWalkable: true, seed: 21)
        XCTAssertNotNil(r.convergedAt)
        XCTAssertLessThan(r.convergedAt ?? 999, 60)                         // converges within 60 m
        XCTAssertGreaterThan(r.total, 40)
        XCTAssertLessThan(r.errors[r.errors.count / 2], 200)
        XCTAssertLessThanOrEqual(Double(r.wrongAisle) / Double(max(r.total, 1)), 0.1)
    }
}

final class CoverageLinkerTests: XCTestCase {
    /// One horizontal and two vertical: each vertical corridor crosses the horizontal one.
    private let crosses = [
        CrossSegment(code: "H", a: Point2(0, 500), b: Point2(2000, 500), lineWidth: 140),
        CrossSegment(code: "V1", a: Point2(500, 0), b: Point2(500, 1000), lineWidth: 140),
        CrossSegment(code: "V2", a: Point2(1500, 0), b: Point2(1500, 1000), lineWidth: 140),
    ]

    private func done(_ lists: [[Int]]) -> [[Bool]] {
        zip(crosses, lists).map { c, bins in
            let n = Int((c.a.distance(to: c.b) / 100).rounded(.up))
            var a = [Bool](repeating: false, count: n)
            for b in bins { a[b] = true }
            return a
        }
    }

    func testJunctionFindsCrossingsAndTJunctions() {
        let (s1, s2) = CoverageLinker.junction(crosses[0], crosses[1], tol: 80)!
        XCTAssertEqual(s1, 500, accuracy: 1e-6)
        XCTAssertEqual(s2, 500, accuracy: 1e-6)
        XCTAssertNil(CoverageLinker.junction(crosses[1], crosses[2], tol: 80))           // parallel
        // T junction: the vertical corridor ends 30 cm short of the horizontal one, within tolerance counts as joined
        let t = CrossSegment(code: "T", a: Point2(900, 0), b: Point2(900, 470), lineWidth: 140)
        XCTAssertNotNil(CoverageLinker.junction(crosses[0], t, tol: 80))
        let far = CrossSegment(code: "F", a: Point2(900, 0), b: Point2(900, 300), lineWidth: 140)
        XCTAssertNil(CoverageLinker.junction(crosses[0], far, tol: 80))
    }

    func testIsolatedUntilCrossingIsCoveredThenLinked() {
        // Only the upper half of vertical corridor V1 surveyed: isolated
        var st = CoverageLinker.link(crosses: crosses, done: done([[], [0, 1, 2], []]), binCm: 100)
        XCTAssertEqual(st[1][0], .isolated)
        XCTAssertEqual(st[1][5], .none)
        // Also the left half of horizontal corridor H, but not near the junction (nothing near x = 500): each isolated
        st = CoverageLinker.link(crosses: crosses, done: done([[10, 11, 12], [0, 1, 2], []]), binCm: 100)
        XCTAssertEqual(st[0][10], .isolated)
        XCTAssertEqual(st[1][1], .isolated)
        // H surveyed up to near x = 500, and V1 near its junction at y = 500 (5th piece) too: linked
        st = CoverageLinker.link(crosses: crosses, done: done([[3, 4, 5, 6, 7], [3, 4, 5, 6], []]), binCm: 100)
        XCTAssertEqual(st[0][5], .linked)
        XCTAssertEqual(st[1][4], .linked)
        // V2 has no connected survey with them: still isolated
        st = CoverageLinker.link(crosses: crosses, done: done([[3, 4, 5, 6, 7], [3, 4, 5, 6], [0, 1, 2]]), binCm: 100)
        XCTAssertEqual(st[2][0], .isolated)
        XCTAssertEqual(st[1][4], .linked)
    }

    func testFullyCoveredNetworkIsAllLinked() {
        let all = crosses.map { [Bool](repeating: true, count: Int(($0.a.distance(to: $0.b) / 100).rounded(.up))) }
        let st = CoverageLinker.link(crosses: crosses, done: all, binCm: 100)
        XCTAssertTrue(st.allSatisfy { $0.allSatisfy { $0 == .linked } })
    }
}
