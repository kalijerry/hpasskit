import XCTest
@testable import HPASSKit

/// Correctness issues NAV-001–005 from phase one of the external review: each first reproduces the original wrong behaviour, then verifies the fix.
final class NavCorrectnessTests: XCTestCase {

    func testArrivalSightlineClipsARotatedShelfBetweenSamples() {
        let shelf = ShelfRect(code: "S", x: 200, y: 170, width: 100, height: 60, rotation: 37)
        let planner = RoutePlanner(shelves: [shelf], crosses: [])
        let axes = RouteGeometry.rectAxes(rotationDeg: shelf.rotation)
        func point(_ x: Double, _ y: Double) -> Point2 {
            Point2(shelf.x, shelf.y) + axes.u * x + axes.v * y
        }
        // In shelf coordinates the inset corner is (48, 28). x+y=75 cuts
        // across it for just sqrt(2) cm; the old 10 cm probes both miss it.
        let a = point(-50, 125), b = point(100, -25)
        XCTAssertFalse(planner.isLineClear(from: a, to: b))
        XCTAssertFalse(planner.isLineClear(from: b, to: a))
        XCTAssertTrue(planner.isLineClear(from: point(-50, 127), to: point(100, -23)))
        XCTAssertTrue(planner.isLineClear(from: point(-40, 29), to: point(40, 29)))
        XCTAssertFalse(planner.isLineClear(from: point(0, 0), to: point(0, 0)))
    }

    // MARK: - NAV-001 Map geometry fingerprint

    private func baseMap() -> StoreMap {
        var m = StoreMap(width: 1000, height: 800,
                         shelves: [ShelfRect(code: "Shelf-001", x: 300, y: 300, width: 400, height: 60, rotation: 0)],
                         crosses: [CrossSegment(code: "C1", a: Point2(100, 100), b: Point2(900, 100), lineWidth: 120),
                                   CrossSegment(code: "C2", a: Point2(900, 100), b: Point2(900, 700), lineWidth: 120)],
                         others: [(shapeType: "MapWall", x: 500, y: 400, width: 600, height: 12, rotation: 0),
                                  (shapeType: "MapDoor", x: 300, y: 400, width: 90, height: 12, rotation: 0)])
        m.units = [MapUnit(id: "A", polygon: [Point2(0, 0), Point2(1000, 0), Point2(1000, 400), Point2(0, 400)]),
                   MapUnit(id: "B", polygon: [Point2(0, 400), Point2(1000, 400), Point2(1000, 800), Point2(0, 800)])]
        return m
    }

    /// The keys previously used by caches (MagMapStore / MagneticEngine.navigate): count + id
    private func oldKeys(_ m: StoreMap) -> (crosses: Int, room: String, nav: String) {
        let units = m.roomUnits.filter { $0.isWalkable && $0.polygon.count >= 3 }
        return (m.crosses.count,
                "\(units.map(\.id).joined(separator: ","))|\(m.doors.count)|\(m.walls.count)|\(m.width)x\(m.height)",
                "\(m.shelves.count)/\(m.crosses.count)")
    }

    func testGeometryHashStableForSameGeometry() {
        XCTAssertEqual(baseMap().geometryHash, baseMap().geometryHash)
        var m = baseMap()
        m.shelves[0].x += 1e-6       // floating-point noise is not a change
        XCTAssertEqual(m.geometryHash, baseMap().geometryHash)
    }

    func testGeometryHashChangesWhenGeometryMovesButCountsDoNot() {
        let base = baseMap()
        var edits: [(String, StoreMap)] = []
        var m = base; m.shelves[0].x += 200; edits.append(("move shelf", m))
        m = base; m.shelves[0].rotation = 90; edits.append(("rotate shelf", m))
        m = base; m.others[1].x = 700; edits.append(("move door", m))
        m = base; m.others[0].y = 420; edits.append(("move wall", m))
        m = base; m.crosses[1].b = Point2(100, 700); edits.append(("change corridor direction", m))
        m = base; m.crosses[0].lineWidth = 200; edits.append(("change corridor width", m))
        m = base; m.units[0].polygon[2] = Point2(1000, 450); edits.append(("change room polygon", m))
        m = base; m.originOffsetCm = Point2(50, 0); edits.append(("shift origin", m))
        m = base; m.arAlign = MapARTransform(pRef: .zero, aRef: .zero, phi: 0.1); edits.append(("change AR transform", m))
        for (name, e) in edits {
            // Reproduce: the original key (count / id) is unchanged → the old cache keeps being used
            XCTAssertEqual(oldKeys(e).crosses, oldKeys(base).crosses, name)
            XCTAssertEqual(oldKeys(e).room, oldKeys(base).room, name)
            XCTAssertEqual(oldKeys(e).nav, oldKeys(base).nav, name)
            // Fix: the geometry fingerprint changed
            XCTAssertNotEqual(e.geometryHash, base.geometryHash, name)
        }
    }

    /// A moved shelf with the same count: a planner built on the new geometry gives a different route, so the cache key must change too, or navigation uses the old route
    func testMovedShelfChangesPlannedRouteWhileOldNavKeyDoesNot() {
        let crosses = [CrossSegment(code: "H0", a: Point2(100, 100), b: Point2(900, 100), lineWidth: 100),
                       CrossSegment(code: "H1", a: Point2(100, 500), b: Point2(900, 500), lineWidth: 100),
                       CrossSegment(code: "V0", a: Point2(100, 100), b: Point2(100, 500), lineWidth: 100),
                       CrossSegment(code: "V1", a: Point2(900, 100), b: Point2(900, 500), lineWidth: 100)]
        let a = StoreMap(width: 1000, height: 600,
                         shelves: [ShelfRect(code: "S", x: 500, y: 160, width: 300, height: 60, rotation: 0)], crosses: crosses)
        var b = a
        b.shelves[0].y = 440                                      // shelf moved to the edge of the corridor below
        XCTAssertEqual(oldKeys(a).nav, oldKeys(b).nav)
        XCTAssertNotEqual(a.geometryHash, b.geometryHash)
        let target = Point2(500, b.shelves[0].y)
        let ra = RoutePlanner(map: a).plan(from: Point2(100, 300), targets: [Point2(500, 160)])!
        let rb = RoutePlanner(map: b).plan(from: Point2(100, 300), targets: [target])!
        XCTAssertEqual(ra.targetPoints.first!.y, 100, accuracy: 1)
        XCTAssertEqual(rb.targetPoints.first!.y, 500, accuracy: 1)
    }

    /// The map changes during positioning (a new wall at the end of the corridor): the particle filter takes the new walkable area and can no longer pass through;
    /// previously the localizer took the walkable area at start and kept using the old one
    func testRunningLocalizerPicksUpNewGeometry() {
        let field = Self.emptyField(w: 3000, h: 400)
        let open = WalkableMap(crosses: [CrossSegment(code: "C", a: Point2(0, 200), b: Point2(3000, 200), lineWidth: 300)],
                               widthCm: 3000, heightCm: 400)
        // New map: the corridor ends at x = 1200
        let short = WalkableMap(crosses: [CrossSegment(code: "C", a: Point2(0, 200), b: Point2(1200, 200), lineWidth: 300)],
                                widthCm: 3000, heightCm: 400)
        var cfg = MagneticConfig()
        cfg.initialHeadingBiasSigmaDeg = 0; cfg.headingBiasWalkDegPerM = 0; cfg.initialScaleSigma = 0; cfg.scaleWalkPerM = 0
        func run(replace: Bool) -> MagneticEstimate {
            let loc = MagneticLocalizer(field: field, walkable: open, config: cfg, seed: 4)
            loc.reset(start: Point2(400, 200), spreadCm: 30)
            for _ in 0..<10 { loc.step(delta: Point2(50, 0), feature: nil) }      // walk to x ≈ 900
            if replace { loc.replaceGeometry(walkable: short, raycaster: nil) }
            var e = loc.estimate()
            for _ in 0..<20 { e = loc.step(delta: Point2(50, 0), feature: nil) }  // another 10 m forward
            return e
        }
        XCTAssertGreaterThan(run(replace: false).position.x, 1500, "reproduce: old walkable area, passes through the new wall")
        let e = run(replace: true)
        XCTAssertLessThanOrEqual(e.position.x, 1400, "blocked by the new wall (corridor end 1200 + half-width 150 + one cell)")
        XCTAssertTrue(short.isWalkable(e.position))
    }

    /// When the geometry changes, particles inside new obstacles move to the nearest walkable place
    func testReplaceGeometryMovesParticlesOutOfNewObstacles() {
        let field = Self.emptyField(w: 3000, h: 400)
        let open = WalkableMap(crosses: [CrossSegment(code: "C", a: Point2(0, 200), b: Point2(3000, 200), lineWidth: 300)],
                               widthCm: 3000, heightCm: 400)
        let short = WalkableMap(crosses: [CrossSegment(code: "C", a: Point2(0, 200), b: Point2(1200, 200), lineWidth: 300)],
                                widthCm: 3000, heightCm: 400)
        let loc = MagneticLocalizer(field: field, walkable: open, config: MagneticConfig(), seed: 4)
        loc.reset(start: Point2(1280, 200), spreadCm: 30)
        loc.replaceGeometry(walkable: short, raycaster: nil)
        XCTAssertTrue(short.isWalkable(loc.estimate().position))
        XCTAssertEqual(loc.walkable?.walkableCellCount, short.walkableCellCount)
    }

    // MARK: - NAV-002 Arrival

    /// Two parallel aisles y = 100 / y = 300 with a row of shelves between (y 170–230, x 150–650), joined by a vertical corridor at x = 800
    private func aislePlanner() -> RoutePlanner {
        RoutePlanner(shelves: [ShelfRect(code: "Shelf-001", x: 400, y: 200, width: 500, height: 60, rotation: 0)],
                     crosses: [CrossSegment(code: "A", a: Point2(50, 100), b: Point2(800, 100), lineWidth: 100),
                               CrossSegment(code: "B", a: Point2(50, 300), b: Point2(800, 300), lineWidth: 100),
                               CrossSegment(code: "V", a: Point2(800, 100), b: Point2(800, 300), lineWidth: 100)])
    }

    private func fix(_ p: Point2, t: Int64, unc: Double = 80, q: FixQuality = .reliable) -> LocalizationFix {
        LocalizationFix(position: p, timestampMs: t, uncertaintyCm: unc, quality: q, source: .magnetic)
    }

    /// Feed n times (every 400 ms) and return the last verdict
    private func feed(_ policy: inout ArrivalPolicy, _ nav: NavigationSession, _ pts: [Point2],
                      unc: Double = 80, q: FixQuality = .reliable, t0: Int64 = 0) -> ArrivalPolicy.Reason {
        var r = ArrivalPolicy.Reason.confirming
        for (k, p) in pts.enumerated() {
            let f = fix(p, t: t0 + Int64(k) * 400, unc: unc, q: q)
            guard let h = nav.onFix(f) else { return .noTarget }
            r = policy.evaluate(fix: f, hint: h)
            if r == .arrived { return r }
        }
        return r
    }

    private func startNav(_ planner: RoutePlanner, target: Point2, from: Point2) -> NavigationSession {
        let s = NavigationSession(planner: planner)
        XCTAssertNotNil(s.start(targets: [target], from: from))
        return s
    }

    func testArrivesWhenReallyAtTarget() {
        let pl = aislePlanner()
        let nav = startNav(pl, target: Point2(300, 175), from: Point2(700, 100))   // a product on the aisle-A side of the shelf
        XCTAssertEqual(nav.route!.targetPoints.first!.y, 100, accuracy: 1, "target snapped to aisle A")
        var policy = ArrivalPolicy(lineClear: pl.isLineClear)
        let here = Array(repeating: Point2(310, 100), count: 4)
        XCTAssertEqual(feed(&policy, nav, here), .arrived)
    }

    func testSingleFixNearTargetIsNotEnough() {
        let pl = aislePlanner()
        let nav = startNav(pl, target: Point2(300, 175), from: Point2(700, 100))
        var policy = ArrivalPolicy(lineClear: pl.isLineClear)
        XCTAssertEqual(feed(&policy, nav, [Point2(310, 100)]), .confirming)
    }

    /// Standing behind the shelf (aisle-B side), projecting onto the route end → the original rule (remaining ≤ 120 cm) declared arrival on the spot
    func testBehindShelfDoesNotArrive() {
        let pl = aislePlanner()
        let nav = startNav(pl, target: Point2(300, 175), from: Point2(700, 100))
        let behind = Point2(350, 235)                     // other side of the shelf, right against its back (shelf y 170–230)
        let h = nav.onFix(fix(behind, t: 0))!
        XCTAssertLessThanOrEqual(h.remainingDistance, 120, "reproduce: the original rule would declare arrival")
        XCTAssertLessThanOrEqual(behind.distance(to: Point2(300, 100)), NavInstruction.arriveCm)
        var policy = ArrivalPolicy(lineClear: pl.isLineClear)
        let r = feed(&policy, nav, Array(repeating: behind, count: 6), t0: 400)
        XCTAssertEqual(r, .blocked)
    }

    func testLargeUncertaintyDoesNotArrive() {
        let pl = aislePlanner()
        let nav = startNav(pl, target: Point2(300, 175), from: Point2(700, 100))
        var policy = ArrivalPolicy(lineClear: pl.isLineClear)
        XCTAssertEqual(feed(&policy, nav, Array(repeating: Point2(300, 100), count: 6), unc: 500), .uncertain)
    }

    func testUnreliableQualityDoesNotArrive() {
        let pl = aislePlanner()
        for q in [FixQuality.searching, .coarse, .degraded, .lost] {
            let nav = startNav(pl, target: Point2(300, 175), from: Point2(700, 100))
            var policy = ArrivalPolicy(lineClear: pl.isLineClear)
            XCTAssertEqual(feed(&policy, nav, Array(repeating: Point2(300, 100), count: 6), q: q), .quality(q), "\(q)")
        }
    }

    /// Instant jumps: bouncing between the target and far away never completes consecutive confirmation
    func testJumpingFixesDoNotArrive() {
        let pl = aislePlanner()
        let nav = startNav(pl, target: Point2(300, 175), from: Point2(700, 100))
        var policy = ArrivalPolicy(lineClear: pl.isLineClear)
        var pts: [Point2] = []
        for _ in 0..<5 { pts.append(Point2(300, 100)); pts.append(Point2(700, 100)) }
        XCTAssertNotEqual(feed(&policy, nav, pts), .arrived)
    }

    /// A degenerate route from the planner (no valid target → single-point route, remaining 0): the original rule arrived on the spot
    func testDegenerateRouteWithoutTargetNeverArrives() {
        let pl = aislePlanner()
        let r = pl.plan(from: Point2(300, 100), targets: [])!
        let h = pl.hint(for: Point2(300, 100), on: r)
        XCTAssertEqual(h.remainingDistance, 0, "reproduce: the original rule would declare arrival")
        var policy = ArrivalPolicy(lineClear: pl.isLineClear)
        for k in 0..<5 {
            XCTAssertEqual(policy.evaluate(fix: fix(Point2(300, 100), t: Int64(k) * 400), hint: h), .noTarget)
        }
    }

    /// Unreachable target (disconnected in the corridor graph, no grid fallback): no target points in the route, no arrival
    func testUnreachableTargetNeverArrives() {
        let pl = RoutePlanner(shelves: [],
                              crosses: [CrossSegment(code: "A", a: Point2(0, 100), b: Point2(400, 100), lineWidth: 100),
                                        CrossSegment(code: "Z", a: Point2(800, 600), b: Point2(900, 600), lineWidth: 100)])
        let r = pl.plan(from: Point2(100, 100), targets: [Point2(850, 600)])!
        XCTAssertTrue(r.targetPoints.isEmpty)
        XCTAssertFalse(r.unreachableTargets.isEmpty)
        let h = pl.hint(for: Point2(100, 100), on: r)
        var policy = ArrivalPolicy(lineClear: pl.isLineClear)
        for k in 0..<5 {
            XCTAssertEqual(policy.evaluate(fix: fix(Point2(100, 100), t: Int64(k) * 400), hint: h), .noTarget)
        }
    }

    /// Partition wall: in a room map the target is on the other side of a wall (1 m straight line, no door)
    func testAcrossWallDoesNotArrive() throws {
        let m = try RoomGraphTests.office()
        guard let w = WalkableMap(roomsOf: m) else { return XCTFail("room map") }
        let pl = RoutePlanner(map: m, walkable: w)
        // Find a pair of points ≤ 120 cm apart in a straight line, both walkable, but changing rooms without a door
        var pair: (Point2, Point2)?
        outer: for y in stride(from: 25.0, to: m.height, by: 50) {
            for x in stride(from: 25.0, to: m.width, by: 50) {
                let a = Point2(x, y), b = Point2(x, y + 100)
                if w.isWalkable(a), w.isWalkable(b), w.rooms!.crossesWithoutDoor(from: a, to: b) { pair = (a, b); break outer }
            }
        }
        guard let (a, b) = pair else { return XCTFail("the test map should have two points across a partition") }
        XCTAssertFalse(pl.isLineClear(from: a, to: b))
        let route = Route(nodes: [RouteNode(point: Point2(b.x + 300, b.y)),
                                  RouteNode(point: b, isTarget: true, distanceFromStart: 300)], length: 300)
        var h = pl.hint(for: a, on: route)
        h.distanceToRoute = 0; h.remainingDistance = 0   // projection lands on the end (must be blocked even if the projection is fine)
        var policy = ArrivalPolicy(lineClear: pl.isLineClear)
        for k in 0..<5 {
            XCTAssertEqual(policy.evaluate(fix: fix(a, t: Int64(k) * 400), hint: h), .blocked)
        }
    }

    // MARK: - NAV-003 Posterior heading

    private static func emptyField(w: Double, h: Double) -> MagneticFieldMap {
        let cell = 50.0
        let cols = Int((w / cell).rounded(.up)), rows = Int((h / cell).rounded(.up))
        return MagneticFieldMap(widthCm: w, heightCm: h, cellCm: cell,
                                cells: [MagneticFeature?](repeating: nil, count: cols * rows),
                                sigmas: [MagneticFeature?](repeating: nil, count: cols * rows))
    }

    /// Step heading fixed +20° off while walking +x along a narrow corridor (true heading 90°): corridor walls remove particles with the wrong bias and the position is corrected;
    /// the corrected heading must follow back to ~90° instead of reporting the step heading of 110°.
    func testPosteriorHeadingCorrectsFixedHeadingBias() {
        let walk = WalkableMap(crosses: [CrossSegment(code: "C", a: Point2(0, 200), b: Point2(6000, 200), lineWidth: 100)],
                               widthCm: 6000, heightCm: 400)
        var cfg = MagneticConfig()
        cfg.initialHeadingBiasSigmaDeg = 25
        cfg.headingBiasWalkDegPerM = 0.5
        cfg.initialScaleSigma = 0
        cfg.scaleWalkPerM = 0
        let loc = MagneticLocalizer(field: Self.emptyField(w: 6000, h: 400), walkable: walk, config: cfg, seed: 7)
        loc.reset(start: Point2(200, 200), spreadCm: 30)
        let pdrHeading = (90.0 + 20) * Double.pi / 180
        let d = Point2(sin(pdrHeading), cos(pdrHeading)) * 50
        var e = loc.estimate()
        for _ in 0..<60 { e = loc.step(delta: d, feature: nil) }           // 30 m
        // Position corrected by the corridor: still near the centre line and really moved toward +x
        XCTAssertEqual(e.position.y, 200, accuracy: 60)
        XCTAssertGreaterThan(e.position.x, 2000)
        // Reproduce: using the step heading directly, the arrow is 20° off
        XCTAssertEqual(pdrHeading * 180 / Double.pi, 110, accuracy: 1e-9)
        // Fix: posterior heading bias ≈ +20°, corrected ≈ 90°
        let b = try! XCTUnwrap(e.headingBiasRad)
        XCTAssertEqual(b * 180 / Double.pi, 20, accuracy: 6)
        let h = try! XCTUnwrap(e.correctedHeading(pdrHeadingRad: pdrHeading))
        XCTAssertEqual(h * 180 / Double.pi, 90, accuracy: 6)
        XCTAssertFalse(e.headingMultimodal)
    }

    /// Sign convention: corrected heading = the direction particles are actually pushed (θ − b), not θ + b
    func testCorrectedHeadingMatchesParticleMotionDirection() {
        var cfg = MagneticConfig()
        cfg.initialScaleSigma = 0; cfg.scaleWalkPerM = 0; cfg.headingBiasWalkDegPerM = 0
        cfg.positionNoiseFraction = 0; cfg.positionNoiseFloorCm = 0; cfg.convergedPositionNoiseFraction = 0
        let loc = MagneticLocalizer(field: Self.emptyField(w: 4000, h: 4000), config: cfg, seed: 2)
        loc.reset(start: Point2(2000, 2000), spreadCm: 1)
        loc.carryModeChanged(spreadDeg: 1, centersDeg: [30], suppressLostCm: 0)   // bias concentrated at +30°
        let theta = 0.3
        let before = loc.estimate().position
        let e = loc.step(delta: Point2(sin(theta), cos(theta)) * 100, feature: nil)
        let mv = e.position - before
        let moved = atan2(mv.x, mv.y)                       // FusionTypes convention: atan2(dx, dy)
        let h = try! XCTUnwrap(e.correctedHeading(pdrHeadingRad: theta))
        var diff = abs(h - (moved < 0 ? moved + 2 * Double.pi : moved))
        diff = min(diff, 2 * Double.pi - diff)
        XCTAssertLessThan(diff * 180 / Double.pi, 2)
        XCTAssertEqual(e.headingBiasRad! * 180 / Double.pi, 30, accuracy: 2)
    }

    /// Multimodal heading (two hypotheses ±90°) or full-circle uncertainty: no precise heading
    func testUncertainHeadingGivesNoArrow() {
        let loc = MagneticLocalizer(field: Self.emptyField(w: 2000, h: 2000), config: MagneticConfig(), seed: 5)
        loc.reset(start: Point2(1000, 1000), spreadCm: 50)
        loc.carryModeChanged(spreadDeg: 8, centersDeg: [90, -90], suppressLostCm: 0)
        var e = loc.estimate()
        XCTAssertTrue(e.headingMultimodal)
        XCTAssertNil(e.correctedHeading(pdrHeadingRad: 1))
        loc.carryModeChanged(spreadDeg: nil, suppressLostCm: 0)
        e = loc.estimate()
        XCTAssertGreaterThan(e.headingBiasSigmaRad!, MagneticEstimate.maxHeadingSigmaRad)
        XCTAssertNil(e.correctedHeading(pdrHeadingRad: 1))
        var cls = FixQualityClassifier()
        XCTAssertNil(LocalizationFix.from(e, timestampMs: 0, pdrHeadingRad: 1, classifier: &cls).headingRad)
    }

    // MARK: - NAV-004 Positioning quality

    func testClassifierStates() {
        var c = FixQualityClassifier()
        XCTAssertEqual(c.classify(position: Point2(0, 0), timestampMs: 0, uncertaintyCm: 100, converged: false), .searching)
        XCTAssertEqual(c.classify(position: Point2(0, 0), timestampMs: 100, uncertaintyCm: 1200, converged: true), .coarse)
        XCTAssertEqual(c.classify(position: Point2(0, 0), timestampMs: 200, uncertaintyCm: 100, converged: true, roomOnly: true), .coarse)
        XCTAssertEqual(c.classify(position: Point2(0, 0), timestampMs: 300, uncertaintyCm: 100, converged: true), .reliable)
        XCTAssertEqual(c.classify(position: Point2(0, 0), timestampMs: 400, uncertaintyCm: 700, converged: true), .degraded)
        XCTAssertEqual(c.classify(position: Point2(800, 0), timestampMs: 500, uncertaintyCm: 100, converged: true), .degraded, "jump")
        XCTAssertEqual(c.classify(position: Point2(820, 0), timestampMs: 600, uncertaintyCm: 100, converged: true), .reliable)
        XCTAssertEqual(c.classify(position: Point2(820, 0), timestampMs: 700, uncertaintyCm: 100, converged: false), .lost)
    }

    /// Grid corridors: from (100,100) to (900,500), first right along y=100, turn right at x=900
    private func gridNav() -> NavigationSession {
        var cfg = RoutePlannerConfig()
        cfg.offRouteDistanceCm = 300
        cfg.offRouteConfirmUpdates = 3
        let cs = [CrossSegment(code: "H0", a: Point2(100, 100), b: Point2(900, 100), lineWidth: 200),
                  CrossSegment(code: "H1", a: Point2(100, 500), b: Point2(900, 500), lineWidth: 200),
                  CrossSegment(code: "V0", a: Point2(100, 100), b: Point2(100, 500), lineWidth: 200),
                  CrossSegment(code: "V1", a: Point2(900, 100), b: Point2(900, 500), lineWidth: 200)]
        let s = NavigationSession(planner: RoutePlanner(shelves: [], crosses: cs, config: cfg))
        s.start(targets: [Point2(900, 500)], from: Point2(150, 100))
        return s
    }

    func testCoarseAndSearchingFixesGiveNoTurnInstructions() {
        let nav = gridNav()
        let near = Point2(800, 100)                          // 100 cm before the right turn
        XCTAssertNotEqual(nav.onFix(fix(near, t: 0)).map(\.direction), .straight, "reliable: gives the turn")
        for q in [FixQuality.coarse, .searching, .lost] {
            let h = nav.onFix(fix(near, t: 0, q: q))!
            XCTAssertEqual(h.direction, .straight, "\(q)")
            XCTAssertEqual(h.quality, q)
            XCTAssertFalse(NavInstruction.text(h).contains("turn"), "\(q): \(NavInstruction.text(h))")
        }
        let d = nav.onFix(fix(near, t: 0, q: .degraded))!
        XCTAssertNotEqual(d.direction, .straight, "degraded still gives turns")
    }

    /// No re-planning when off route while degraded / coarse; only consecutive off-route while reliable changes the route
    func testDegradedFixesDoNotReplan() {
        let nav = gridNav()
        let route0 = nav.route!
        let far = Point2(100, 500)                            // 400 cm from the current route
        for k in 0..<6 {
            let h = nav.onFix(fix(far, t: Int64(k) * 400, q: .degraded))!
            XCTAssertFalse(h.isOffRoute)
        }
        XCTAssertEqual(nav.route!.points, route0.points, "degraded does not change the route")
        for k in 0..<3 { nav.onFix(fix(far, t: 4000 + Int64(k) * 400)) }
        XCTAssertNotEqual(nav.route!.points, route0.points, "re-plan only after consecutive off-route while reliable")
    }

    /// Without a route yet (no position when navigation started), unfixed positions do not trigger planning
    func testSearchingFixDoesNotPlan() {
        let nav = NavigationSession(planner: aislePlanner())
        nav.start(targets: [Point2(300, 175)], from: nil)
        XCTAssertNil(nav.onFix(fix(Point2(700, 100), t: 0, q: .searching)))
        XCTAssertNil(nav.route)
        XCTAssertNotNil(nav.onFix(fix(Point2(700, 100), t: 400)))
        XCTAssertNotNil(nav.route)
    }

    // MARK: - NAV-005 Stale magnetic observations

    private let f1 = MagneticFeature(total: 45, vertical: 40, horizontal: 20)
    private let f2 = MagneticFeature(total: 50, vertical: 42, horizontal: 27)

    /// Reproduce: the original "just take the latest feature" approach gives every IMU sample the same old feature after the magnetometer stops
    func testStaleFeatureNotReusedAfterSensorStops() {
        var latest: MagneticFeature? = nil                    // the App's original pipe.latest
        var gate = MagObservationGate()
        latest = f1; gate.offer(f1, tMs: 1000)
        var oldUses = 0, newUses = 0
        for t in stride(from: Int64(1010), through: 3000, by: 10) {   // magnetometer stops after 1000 ms, IMU continues at 100 Hz
            if latest != nil { oldUses += 1 }
            if gate.current(at: t) != nil { newUses += 1 }
        }
        XCTAssertEqual(oldUses, 200, "reproduce: the old feature counted as 2 s of new evidence")
        XCTAssertEqual(newUses, 10, "fix: used only within 100 ms")
        XCTAssertGreaterThan(gate.staleCount, 0)
    }

    func testOutOfOrderAndDuplicateObservationsRejected() {
        var gate = MagObservationGate()
        XCTAssertTrue(gate.offer(f1, tMs: 1000))
        XCTAssertFalse(gate.offer(f2, tMs: 990), "out of order")
        XCTAssertFalse(gate.offer(f2, tMs: 1000), "duplicate timestamp")
        XCTAssertEqual(gate.current(at: 1010), f1)
        XCTAssertEqual(gate.rejectedOutOfOrder, 2)
        XCTAssertEqual(gate.latest?.sequence, 1)
    }

    /// Background resume: after a long gap the first new sample is usable immediately; clock skew (feature much newer than IMU) is not used
    func testBackgroundResumeAndClockSkew() {
        var gate = MagObservationGate()
        gate.offer(f1, tMs: 1000)
        XCTAssertNil(gate.current(at: 60_000), "1 minute in background: old feature void")
        gate.offer(f2, tMs: 60_005)
        XCTAssertEqual(gate.current(at: 60_010), f2)
        XCTAssertNil(gate.current(at: 59_000), "feature 1 s newer than IMU: timestamps broken, not used")
    }
}
