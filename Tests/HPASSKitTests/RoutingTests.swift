import XCTest
@testable import HPASSKit

/// Unit tests for route planning / navigation. All synthetic site data.
///
/// Synthetic site (screen coordinates, +x right, +y down, cm):
///   horizontal corridors H0/H1/H2: y = 100 / 500 / 900, x from 100 to 900
///   vertical corridors V0/V1/V2: x = 100 / 500 / 900, y from 100 to 900
///   → 3×3 grid, 9 junctions, 12 undirected edges, spacing 400
///   shelves (all 360×100, long side facing the adjacent corridor):
///     S0   centre (300, 260) rotation 0    → faces ±y (up/down)
///     S90  centre (260, 700) rotation 90   → faces ±x (left/right)
///     S270 centre (740, 300) rotation 270  → faces ±x (left/right)
final class RoutingTests: XCTestCase {

    // MARK: - Synthetic data

    private func gridCrosses() -> [CrossSegment] {
        var cs: [CrossSegment] = []
        let ys: [Double] = [100, 500, 900]
        for (i, y) in ys.enumerated() {
            cs.append(CrossSegment(code: "H\(i)", a: Point2(100, y), b: Point2(900, y), lineWidth: 200))
        }
        let xs: [Double] = [100, 500, 900]
        for (i, x) in xs.enumerated() {
            cs.append(CrossSegment(code: "V\(i)", a: Point2(x, 100), b: Point2(x, 900), lineWidth: 200))
        }
        return cs
    }

    private func gridShelves() -> [ShelfRect] {
        [ShelfRect(code: "S0", x: 300, y: 260, width: 360, height: 100, rotation: 0),
         ShelfRect(code: "S90", x: 260, y: 700, width: 360, height: 100, rotation: 90),
         ShelfRect(code: "S270", x: 740, y: 300, width: 360, height: 100, rotation: 270)]
    }

    private func gridPlanner(_ config: RoutePlannerConfig = .init()) -> RoutePlanner {
        RoutePlanner(shelves: gridShelves(), crosses: gridCrosses(), config: config)
    }

    // MARK: - Assertion helpers

    private func assertPoint(_ a: Point2, _ b: Point2, _ tol: Double = 1e-6,
                             file: StaticString = #filePath, line: UInt = #line) {
        XCTAssertEqual(a.x, b.x, accuracy: tol, "x mismatch: \(a) vs \(b)", file: file, line: line)
        XCTAssertEqual(a.y, b.y, accuracy: tol, "y mismatch: \(a) vs \(b)", file: file, line: line)
    }

    // MARK: - 1. Graph building

    func testGridIntersectionsBecomeNodes() {
        let g = RouteGraph.build(crosses: gridCrosses(), tolerance: 1.0)
        // All 9 junctions become nodes; each corridor is cut into 2 segments → 6 corridors × 2 = 12 undirected edges
        XCTAssertEqual(g.nodes.count, 9)
        XCTAssertEqual(g.edgeCount, 12)
        for x in [100.0, 500.0, 900.0] {
            for y in [100.0, 500.0, 900.0] {
                XCTAssertNotNil(g.findNode(Point2(x, y)), "junction (\(x),\(y)) should be a node")
            }
        }
    }

    func testParallelNonCollinearAislesHaveNoEdge() {
        let crosses = [CrossSegment(code: "a", a: Point2(0, 0), b: Point2(100, 0), lineWidth: 100),
                       CrossSegment(code: "b", a: Point2(0, 50), b: Point2(100, 50), lineWidth: 100)]
        let g = RouteGraph.build(crosses: crosses, tolerance: 1.0)
        XCTAssertEqual(g.nodes.count, 4)
        XCTAssertEqual(g.edgeCount, 2)          // only their own one each, no spurious connections
        guard let n0 = g.findNode(Point2(0, 0)), let n2 = g.findNode(Point2(0, 50)) else {
            return XCTFail("missing node")
        }
        XCTAssertEqual(g.dijkstra(from: n0)[n2], Double.infinity)   // two parallel corridors are not connected
    }

    func testCollinearOverlappingAislesConnect() {
        let crosses = [CrossSegment(code: "a", a: Point2(0, 0), b: Point2(100, 0), lineWidth: 100),
                       CrossSegment(code: "b", a: Point2(50, 0), b: Point2(200, 0), lineWidth: 100)]
        let g = RouteGraph.build(crosses: crosses, tolerance: 1.0)
        // Nodes: 0 / 50 / 100 / 200; edges: 0-50, 50-100, 100-200 (duplicate edges removed)
        XCTAssertEqual(g.nodes.count, 4)
        XCTAssertEqual(g.edgeCount, 3)
        guard let n0 = g.findNode(Point2(0, 0)), let nEnd = g.findNode(Point2(200, 0)) else {
            return XCTFail("missing node")
        }
        XCTAssertEqual(g.dijkstra(from: n0)[nEnd], 200, accuracy: 1e-6)
    }

    func testCollinearDisjointAislesDoNotConnect() {
        let crosses = [CrossSegment(code: "a", a: Point2(0, 0), b: Point2(100, 0), lineWidth: 100),
                       CrossSegment(code: "b", a: Point2(150, 0), b: Point2(250, 0), lineWidth: 100)]
        let g = RouteGraph.build(crosses: crosses, tolerance: 1.0)
        XCTAssertEqual(g.nodes.count, 4)
        XCTAssertEqual(g.edgeCount, 2)
        guard let n0 = g.findNode(Point2(0, 0)), let n2 = g.findNode(Point2(150, 0)) else {
            return XCTFail("missing node")
        }
        XCTAssertEqual(g.dijkstra(from: n0)[n2], Double.infinity)
    }

    // MARK: - 2. Shelf geometry and target snapping

    func testShelfVerticesRotation0() {
        let p = gridPlanner()
        let v = p.shelfVertices(ShelfRect(code: "t", x: 100, y: 100, width: 200, height: 100, rotation: 0))
        XCTAssertEqual(v.count, 4)
        assertPoint(v[0], Point2(0, 50))
        assertPoint(v[1], Point2(200, 50))
        assertPoint(v[2], Point2(200, 150))
        assertPoint(v[3], Point2(0, 150))
    }

    func testShelfVerticesRotation90() {
        let p = gridPlanner()
        let v = p.shelfVertices(ShelfRect(code: "t", x: 100, y: 100, width: 200, height: 100, rotation: 90))
        XCTAssertEqual(v.count, 4)
        // After rotating 90°, width runs along +y and height along -x
        assertPoint(v[0], Point2(150, 0))
        assertPoint(v[1], Point2(150, 200))
        assertPoint(v[2], Point2(50, 200))
        assertPoint(v[3], Point2(50, 0))
    }

    /// rotation 0: the nearest corridor is the left vertical one (distance 40), but the shelf's long side faces up/down,
    /// so the correct answer is the horizontal corridor above at y=100.
    func testSnapToAisleRotation0PicksFacingSideNotNearest() {
        let p = gridPlanner()
        let product = Point2(140, 260)          // inside S0 (x 120..480, y 210..310)
        let snapped = p.snapToAisle(product)
        assertPoint(snapped, Point2(140, 100))
        XCTAssertGreaterThan(snapped.distance(to: Point2(100, 260)), 1.0, "must not snap to the nearest corridor with the wrong orientation")
    }

    /// rotation 90: the nearest corridor is the horizontal one at y=500 (distance 40),
    /// but the shelf's long side faces left/right, so the correct answer is the left vertical corridor at x=100.
    func testSnapToAisleRotation90PicksFacingSideNotNearest() {
        let p = gridPlanner()
        let product = Point2(260, 540)          // inside S90 (x 210..310, y 520..880)
        let snapped = p.snapToAisle(product)
        assertPoint(snapped, Point2(100, 540))
        XCTAssertGreaterThan(snapped.distance(to: Point2(260, 500)), 1.0)
    }

    /// rotation 270: the nearest corridor is the horizontal one above at y=100 (distance 40),
    /// but the shelf's long side faces left/right, so the correct answer is the right vertical corridor at x=900.
    func testSnapToAisleRotation270PicksFacingSideNotNearest() {
        let p = gridPlanner()
        let product = Point2(740, 140)          // inside S270 (x 690..790, y 120..480)
        let snapped = p.snapToAisle(product)
        assertPoint(snapped, Point2(900, 140))
        XCTAssertGreaterThan(snapped.distance(to: Point2(740, 100)), 1.0)
    }

    func testSnapToAisleFallsBackToNearestWhenNotOnShelf() {
        let p = gridPlanner()
        assertPoint(p.snapToAisle(Point2(300, 30)), Point2(300, 100))
    }

    func testSnapOnShelfIsUsedByPlan() {
        let p = gridPlanner()
        guard let r = p.plan(from: Point2(100, 100), targets: [Point2(140, 260)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.length, 40, accuracy: 1e-6)
        XCTAssertEqual(r.targetPoints.count, 1)
        assertPoint(r.targetPoints[0], Point2(140, 100))
    }

    // MARK: - 3. A* search

    func testShortestPathExactLength() {
        let p = gridPlanner()
        guard let r = p.plan(from: Point2(100, 500), targets: [Point2(900, 500)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.length, 800, accuracy: 1e-6)   // 800 cm straight along H1
        XCTAssertEqual(r.points.count, 2)               // the collinear (500,500) in between is simplified away
        XCTAssertTrue(r.turns.isEmpty)
        XCTAssertEqual(r.unreachableTargets.count, 0)
    }

    /// Of two equal-length options (L with 1 turn vs staircase with 2 turns), the turn penalty picks fewer turns.
    func testEqualLengthRoutesPreferFewerTurns() {
        let p = gridPlanner()
        guard let r = p.plan(from: Point2(100, 100), targets: [Point2(900, 900)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.length, 1600, accuracy: 1e-6)  // 800 + 800; on a grid every monotone path is 1600
        XCTAssertEqual(r.turns.count, 1)                // L shape, one turn only
        XCTAssertEqual(r.points.count, 3)
    }

    func testDeterministicOutputForEqualCostRoutes() {
        let p = gridPlanner()
        let a = p.plan(from: Point2(100, 100), targets: [Point2(900, 900)])
        let b = p.plan(from: Point2(100, 100), targets: [Point2(900, 900)])
        XCTAssertEqual(a?.points, b?.points)
    }

    /// The turn penalty really changes the choice:
    /// route A (one 62° turn) is 2·√(500²+300²) = 1166.19 cm long
    /// route Z (three 60° turns) is 4·(250/cos30°) = 1154.70 cm long
    /// penalty 200 cm per turn → A costs 1366.19 < Z costs 1754.70, pick A; penalty 0 → pick the shorter Z.
    func testTurnPenaltyChangesChosenRoute() {
        let h = 250.0 / 3.0.squareRoot()                // 144.33756729740646
        let crosses = [
            CrossSegment(code: "A1", a: Point2(0, 0), b: Point2(500, -300), lineWidth: 100),
            CrossSegment(code: "A2", a: Point2(500, -300), b: Point2(1000, 0), lineWidth: 100),
            CrossSegment(code: "Z1", a: Point2(0, 0), b: Point2(250, h), lineWidth: 100),
            CrossSegment(code: "Z2", a: Point2(250, h), b: Point2(500, 0), lineWidth: 100),
            CrossSegment(code: "Z3", a: Point2(500, 0), b: Point2(750, h), lineWidth: 100),
            CrossSegment(code: "Z4", a: Point2(750, h), b: Point2(1000, 0), lineWidth: 100)
        ]
        let lenA = 2.0 * (500.0 * 500.0 + 300.0 * 300.0).squareRoot()   // 1166.1903789690602
        let lenZ = 4.0 * (250.0 * 250.0 + h * h).squareRoot()           // 1154.7005383792515

        let g = RouteGraph.build(crosses: crosses, tolerance: 1.0)
        XCTAssertEqual(g.nodes.count, 6)
        XCTAssertEqual(g.edgeCount, 6)

        var withPenalty = RoutePlannerConfig()
        withPenalty.turnPenaltyCm = 200
        guard let rA = RoutePlanner(shelves: [], crosses: crosses, config: withPenalty)
                .plan(from: Point2(0, 0), targets: [Point2(1000, 0)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(rA.length, lenA, accuracy: 1e-6)
        XCTAssertEqual(rA.turns.count, 1)
        XCTAssertEqual(rA.points.count, 3)

        var noPenalty = RoutePlannerConfig()
        noPenalty.turnPenaltyCm = 0
        guard let rZ = RoutePlanner(shelves: [], crosses: crosses, config: noPenalty)
                .plan(from: Point2(0, 0), targets: [Point2(1000, 0)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(rZ.length, lenZ, accuracy: 1e-6)
        XCTAssertEqual(rZ.turns.count, 3)
        XCTAssertEqual(rZ.points.count, 5)
    }

    // MARK: - 4. Multiple targets

    func testNearestNeighbourOrdering() {
        let p = gridPlanner()
        // Input order deliberately shuffled: (900,100) farthest, (500,100) nearest
        guard let r = p.plan(from: Point2(100, 100),
                             targets: [Point2(900, 100), Point2(500, 100), Point2(100, 900)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.targetPoints.count, 3)
        assertPoint(r.targetPoints[0], Point2(500, 100))
        assertPoint(r.targetPoints[1], Point2(900, 100))
        assertPoint(r.targetPoints[2], Point2(100, 900))
        // 400 + 400 + 1600
        XCTAssertEqual(r.length, 2400, accuracy: 1e-6)
        XCTAssertTrue(r.unreachableTargets.isEmpty)
    }

    func testUnreachableTargetReportedAndOthersRouted() {
        var crosses = gridCrosses()
        crosses.append(CrossSegment(code: "ISO", a: Point2(2000, 2000), b: Point2(2000, 2400), lineWidth: 200))
        let p = RoutePlanner(shelves: gridShelves(), crosses: crosses)
        guard let r = p.plan(from: Point2(100, 100),
                             targets: [Point2(900, 100), Point2(2000, 2200)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.unreachableTargets.count, 1)
        assertPoint(r.unreachableTargets[0], Point2(2000, 2200))
        XCTAssertEqual(r.targetPoints.count, 1)
        assertPoint(r.targetPoints[0], Point2(900, 100))
        XCTAssertEqual(r.length, 800, accuracy: 1e-6)
    }

    func testMaxTargetsCap() {
        var config = RoutePlannerConfig()
        config.maxTargets = 2
        let p = gridPlanner(config)
        guard let r = p.plan(from: Point2(100, 100),
                             targets: [Point2(500, 100), Point2(900, 100), Point2(100, 900)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.targetPoints.count, 2)
        XCTAssertEqual(r.length, 800, accuracy: 1e-6)
    }

    func testDuplicatedTargetsCollapse() {
        let p = gridPlanner()
        guard let r = p.plan(from: Point2(100, 100),
                             targets: [Point2(500, 100), Point2(500, 100)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.targetPoints.count, 1)
        XCTAssertEqual(r.length, 400, accuracy: 1e-6)
    }

    // MARK: - 5. Simplification

    func testCollinearSimplificationKeepsTargets() {
        let p = gridPlanner()
        guard let r = p.plan(from: Point2(100, 100),
                             targets: [Point2(500, 100), Point2(900, 100)]) else {
            return XCTFail("should be able to plan")
        }
        // (500,100) is collinear with its neighbours but is a target → must be kept
        XCTAssertEqual(r.points.count, 3)
        assertPoint(r.points[1], Point2(500, 100))
        XCTAssertTrue(r.turns.isEmpty)
        XCTAssertEqual(r.length, 800, accuracy: 1e-6)
    }

    // MARK: - 6. Stability (hysteresis)

    func testUpdateSmallDeviationTrimsAndKeepsRoute() {
        let p = gridPlanner()
        guard let first = p.plan(from: Point2(100, 100), targets: [Point2(900, 100)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(first.length, 800, accuracy: 1e-6)

        guard let next = p.update(location: Point2(300, 30),
                                  targets: [Point2(900, 100)],
                                  lastRoute: first) else {
            return XCTFail("should return a route")
        }
        // 70 cm off < 500 cm: trim the 200 cm already walked, keep the same polyline
        XCTAssertEqual(next.points.count, 2)
        assertPoint(next.points[0], Point2(300, 100))
        assertPoint(next.points[1], Point2(900, 100))
        XCTAssertEqual(next.length, 600, accuracy: 1e-6)
    }

    func testUpdateOffRouteReplans() {
        let p = gridPlanner()
        guard let first = p.plan(from: Point2(100, 100), targets: [Point2(900, 100)]) else {
            return XCTFail("should be able to plan")
        }
        // 1900 cm sideways > 500 cm → re-plan, start snapped to (100,900)
        guard let next = p.update(location: Point2(100, 2000),
                                  targets: [Point2(900, 100)],
                                  lastRoute: first) else {
            return XCTFail("should return a route")
        }
        assertPoint(next.points[0], Point2(100, 900))
        assertPoint(next.points[next.points.count - 1], Point2(900, 100))
        XCTAssertEqual(next.length, 1600, accuracy: 1e-6)
        XCTAssertEqual(next.turns.count, 1)
    }

    func testUpdateTargetsChangedReplans() {
        let p = gridPlanner()
        guard let first = p.plan(from: Point2(100, 100), targets: [Point2(900, 100)]) else {
            return XCTFail("should be able to plan")
        }
        guard let next = p.update(location: Point2(300, 100),
                                  targets: [Point2(100, 900)],
                                  lastRoute: first) else {
            return XCTFail("should return a route")
        }
        XCTAssertEqual(next.targetPoints.count, 1)
        assertPoint(next.targetPoints[0], Point2(100, 900))
        XCTAssertEqual(next.length, 1000, accuracy: 1e-6)   // 200 + 800
    }

    func testUpdateBackwardMoveSmallKeepsBigReplans() {
        let p = gridPlanner()
        guard let first = p.plan(from: Point2(100, 100), targets: [Point2(900, 100)]),
              let walked = p.update(location: Point2(700, 100),
                                    targets: [Point2(900, 100)],
                                    lastRoute: first) else {
            return XCTFail("should return a route")
        }
        XCTAssertEqual(walked.length, 200, accuracy: 1e-6)
        assertPoint(walked.points[0], Point2(700, 100))

        // Small step back of 100 cm (< 500 cm): keep the old route, no recompute
        guard let small = p.update(location: Point2(600, 100),
                                  targets: [Point2(900, 100)],
                                  lastRoute: walked) else {
            return XCTFail("should return a route")
        }
        XCTAssertEqual(small.length, 200, accuracy: 1e-6)
        assertPoint(small.points[0], Point2(700, 100))

        // Large step back of 600 cm (> offRouteDistanceCm = 500): treated as off route, re-plan
        guard let big = p.update(location: Point2(100, 100),
                                 targets: [Point2(900, 100)],
                                 lastRoute: walked) else {
            return XCTFail("should return a route")
        }
        XCTAssertEqual(big.length, 800, accuracy: 1e-6)
        assertPoint(big.points[0], Point2(100, 100))
    }

    // MARK: - 7. Turn classification and announcements

    /// Walking right (+x on screen) then turning down (+y) = right turn, signed angle +90°.
    func testTurnClassificationRight() {
        let crosses = [CrossSegment(code: "a", a: Point2(0, 0), b: Point2(400, 0), lineWidth: 100),
                       CrossSegment(code: "b", a: Point2(400, 0), b: Point2(400, 400), lineWidth: 100)]
        let p = RoutePlanner(shelves: [], crosses: crosses)
        guard let r = p.plan(from: Point2(0, 0), targets: [Point2(400, 400)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.turns.count, 1)
        XCTAssertEqual(r.turns[0].direction, .right)
        XCTAssertEqual(r.turns[0].angleDeg, 90, accuracy: 1e-6)
        XCTAssertEqual(r.turns[0].nodeIndex, 1)
        XCTAssertEqual(r.turns[0].chainage, 400, accuracy: 1e-6)
    }

    /// Walking right then turning up (-y) = left turn, signed angle -90°.
    func testTurnClassificationLeft() {
        let crosses = [CrossSegment(code: "a", a: Point2(0, 0), b: Point2(400, 0), lineWidth: 100),
                       CrossSegment(code: "b", a: Point2(400, 0), b: Point2(400, -400), lineWidth: 100)]
        let p = RoutePlanner(shelves: [], crosses: crosses)
        guard let r = p.plan(from: Point2(0, 0), targets: [Point2(400, -400)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.turns.count, 1)
        XCTAssertEqual(r.turns[0].direction, .left)
        XCTAssertEqual(r.turns[0].angleDeg, -90, accuracy: 1e-6)
    }

    /// On the same corridor, first to (500,0) then back to (100,0): U-turn at (500,0).
    func testTurnClassificationUturn() {
        let crosses = [CrossSegment(code: "a", a: Point2(0, 0), b: Point2(900, 0), lineWidth: 100)]
        let p = RoutePlanner(shelves: [], crosses: crosses)
        guard let r = p.plan(from: Point2(300, 0), targets: [Point2(500, 0), Point2(100, 0)]) else {
            return XCTFail("should be able to plan")
        }
        XCTAssertEqual(r.points.count, 3)
        XCTAssertEqual(r.length, 600, accuracy: 1e-6)   // 200 + 400
        XCTAssertEqual(r.turns.count, 1)
        XCTAssertEqual(r.turns[0].direction, .uturn)
        XCTAssertEqual(abs(r.turns[0].angleDeg), 180, accuracy: 1e-6)
    }

    private func lShapedPlannerAndRoute() -> (RoutePlanner, Route)? {
        let crosses = [CrossSegment(code: "a", a: Point2(0, 0), b: Point2(400, 0), lineWidth: 100),
                       CrossSegment(code: "b", a: Point2(400, 0), b: Point2(400, 400), lineWidth: 100)]
        let p = RoutePlanner(shelves: [], crosses: crosses)
        guard let r = p.plan(from: Point2(0, 0), targets: [Point2(400, 400)]) else { return nil }
        return (p, r)
    }

    func testHintOutsideWindowIsStraight() {
        guard let (p, r) = lShapedPlannerAndRoute() else { return XCTFail("should be able to plan") }
        let h = p.hint(for: Point2(100, 0), on: r)
        XCTAssertEqual(h.alongDistance, 100, accuracy: 1e-6)
        XCTAssertEqual(h.distanceToRoute, 0, accuracy: 1e-6)
        XCTAssertEqual(h.remainingDistance, 700, accuracy: 1e-6)
        XCTAssertEqual(h.distanceToNextTurn ?? -1, 300, accuracy: 1e-6)   // 300 > the 200 announcement window
        XCTAssertEqual(h.direction, .straight)
        XCTAssertEqual(h.distanceToNextTarget ?? -1, 700, accuracy: 1e-6)
        XCTAssertFalse(h.isOffRoute)
    }

    func testHintInsideWindowAnnouncesTurn() {
        guard let (p, r) = lShapedPlannerAndRoute() else { return XCTFail("should be able to plan") }
        let h = p.hint(for: Point2(250, 30), on: r)
        XCTAssertEqual(h.alongDistance, 250, accuracy: 1e-6)
        XCTAssertEqual(h.distanceToRoute, 30, accuracy: 1e-6)
        XCTAssertEqual(h.distanceToNextTurn ?? -1, 150, accuracy: 1e-6)   // 150 ≤ 200
        XCTAssertEqual(h.direction, .right)
        XCTAssertFalse(h.isOffRoute)
    }

    func testHintTieBreaksToLowerSegmentIndex() {
        guard let (p, r) = lShapedPlannerAndRoute() else { return XCTFail("should be able to plan") }
        // (450,-50) is equally far from both segments (both at the corner) → take the lower index
        let h = p.hint(for: Point2(450, -50), on: r)
        XCTAssertEqual(h.alongDistance, 400, accuracy: 1e-6)
        XCTAssertNil(h.distanceToNextTurn)        // the corner is already behind
        XCTAssertEqual(h.direction, .straight)
    }

    func testHintOffRoute() {
        guard let (p, r) = lShapedPlannerAndRoute() else { return XCTFail("should be able to plan") }
        let h = p.hint(for: Point2(-1000, 0), on: r)
        XCTAssertEqual(h.distanceToRoute, 1000, accuracy: 1e-6)
        XCTAssertTrue(h.isOffRoute)
        XCTAssertEqual(h.alongDistance, 0, accuracy: 1e-6)
        XCTAssertEqual(h.remainingDistance, 800, accuracy: 1e-6)
    }

    func testRouteSnapper() {
        guard let (_, r) = lShapedPlannerAndRoute() else { return XCTFail("should be able to plan") }
        guard let snapped = RouteSnapper.snap(Point2(250, 30), to: r) else {
            return XCTFail("should be able to snap")
        }
        assertPoint(snapped, Point2(250, 0))
        XCTAssertNil(RouteSnapper.snap(Point2(-1000, 0), to: r, maxDistance: 500))
        XCTAssertNil(RouteSnapper.snap(Point2(0, 0), to: Route()))
    }

    // MARK: - 8. Session

    func testNavigationSessionFlow() {
        let session = NavigationSession(planner: gridPlanner())
        XCTAssertFalse(session.isActive)

        guard let h0 = session.start(targets: [Point2(900, 100)], from: Point2(100, 100)) else {
            return XCTFail("should be able to start navigation")
        }
        XCTAssertTrue(session.isActive)
        XCTAssertEqual(h0.remainingDistance, 800, accuracy: 1e-6)
        XCTAssertEqual(h0.direction, .straight)
        XCTAssertEqual(session.route?.length ?? -1, 800, accuracy: 1e-6)

        guard let h1 = session.onLocation(Point2(300, 100)) else { return XCTFail("expected an announcement") }
        XCTAssertEqual(h1.remainingDistance, 600, accuracy: 1e-6)
        XCTAssertEqual(session.route?.length ?? -1, 600, accuracy: 1e-6)

        guard let h2 = session.onLocation(Point2(500, 100)) else { return XCTFail("expected an announcement") }
        XCTAssertEqual(h2.remainingDistance, 400, accuracy: 1e-6)

        guard let h3 = session.onLocation(Point2(900, 100)) else { return XCTFail("expected an announcement") }
        XCTAssertEqual(h3.remainingDistance, 0, accuracy: 1e-6)
        XCTAssertEqual(session.route?.nodes.count ?? -1, 1)

        session.stop()
        XCTAssertFalse(session.isActive)
        XCTAssertNil(session.route)
        XCTAssertNil(session.lastLocation)
        XCTAssertNil(session.onLocation(Point2(500, 100)))
    }

    func testNavigationSessionStartWithoutLocation() {
        let session = NavigationSession(planner: gridPlanner())
        XCTAssertNil(session.start(targets: [Point2(900, 100)], from: nil))
        XCTAssertTrue(session.isActive)          // target recorded, waiting for the first fix
        XCTAssertNil(session.route)
        XCTAssertNotNil(session.onLocation(Point2(100, 100)))
        XCTAssertEqual(session.route?.length ?? -1, 800, accuracy: 1e-6)
    }

    func testPreviewDoesNotMutateSession() {
        let session = NavigationSession(planner: gridPlanner())
        let r = session.preview(targets: [Point2(900, 100)], from: Point2(100, 100))
        XCTAssertEqual(r?.length ?? -1, 800, accuracy: 1e-6)
        XCTAssertNil(session.route)
        XCTAssertFalse(session.isActive)
    }

    // MARK: - 9. Robustness

    func testEmptyMap() {
        let p = RoutePlanner(shelves: [], crosses: [])
        XCTAssertNil(p.plan(from: Point2(0, 0), targets: [Point2(100, 100)]))
        assertPoint(p.snapToAisle(Point2(5, 5)), Point2(5, 5))
        XCTAssertNil(p.update(location: Point2(0, 0), targets: [], lastRoute: nil))
        let h = p.hint(for: Point2(0, 0), on: Route())
        XCTAssertEqual(h.direction, .straight)
        XCTAssertEqual(h.distanceToRoute, 0, accuracy: 1e-6)
        XCTAssertFalse(h.isOffRoute)
    }

    func testDegenerateSinglePointAisle() {
        let p = RoutePlanner(shelves: [],
                             crosses: [CrossSegment(code: "d", a: Point2(0, 0), b: Point2(0, 0), lineWidth: 100)])
        guard let r = p.plan(from: Point2(0, 0), targets: [Point2(100, 100)]) else {
            return XCTFail("should not return nil")
        }
        XCTAssertEqual(r.nodes.count, 1)
        XCTAssertEqual(r.length, 0, accuracy: 1e-6)
        XCTAssertTrue(r.turns.isEmpty)
    }

    func testStartEqualsTarget() {
        let p = gridPlanner()
        guard let r = p.plan(from: Point2(100, 100), targets: [Point2(100, 100)]) else {
            return XCTFail("should not return nil")
        }
        XCTAssertEqual(r.nodes.count, 1)
        XCTAssertEqual(r.length, 0, accuracy: 1e-6)
        XCTAssertEqual(r.targetPoints.count, 1)
        let h = p.hint(for: Point2(100, 100), on: r)
        XCTAssertEqual(h.remainingDistance, 0, accuracy: 1e-6)
        XCTAssertEqual(h.direction, .straight)
    }

    func testNoTargetsGivesSingleNodeRoute() {
        let p = gridPlanner()
        guard let r = p.plan(from: Point2(300, 100), targets: []) else {
            return XCTFail("should not return nil")
        }
        XCTAssertEqual(r.nodes.count, 1)
        assertPoint(r.points[0], Point2(300, 100))
        XCTAssertEqual(r.length, 0, accuracy: 1e-6)
    }

    func testNonFiniteInputsDoNotCrash() {
        let p = gridPlanner()
        XCTAssertNil(p.plan(from: Point2(Double.nan, 0), targets: [Point2(900, 100)]))
        guard let r = p.plan(from: Point2(100, 100),
                             targets: [Point2(Double.infinity, 0), Point2(900, 100)]) else {
            return XCTFail("should ignore invalid targets and continue")
        }
        XCTAssertEqual(r.targetPoints.count, 1)
        XCTAssertEqual(r.length, 800, accuracy: 1e-6)
    }

    func testStoreMapInitializer() {
        let map = StoreMap(width: 1000, height: 1000, shelves: gridShelves(), crosses: gridCrosses())
        let p = RoutePlanner(map: map)
        XCTAssertEqual(p.graphNodeCount, 9)
        XCTAssertEqual(p.graphEdgeCount, 12)
        XCTAssertEqual(p.plan(from: Point2(100, 500), targets: [Point2(900, 500)])?.length ?? -1,
                       800, accuracy: 1e-6)
    }
}
