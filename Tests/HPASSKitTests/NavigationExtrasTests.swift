import XCTest
@testable import HPASSKit

/// Grid fallback, consecutive off-route confirmation, spoken instructions, shelf stand points facing the aisle. All synthetic data (cm, +x right, +y down).
final class NavigationExtrasTests: XCTestCase {

    private func hCross(_ code: String, _ x0: Double, _ x1: Double, y: Double) -> CrossSegment {
        CrossSegment(code: code, a: Point2(x0, y), b: Point2(x1, y), lineWidth: 200)
    }

    // MARK: - Grid fallback

    /// No corridors (a room): only the walkable grid, still plans directly.
    func testGridFallbackWithoutCorridors() {
        let walk = WalkableMap(crosses: [hCross("a", 100, 900, y: 100)], widthCm: 1000, heightCm: 400)
        let p = RoutePlanner(shelves: [], crosses: [], walkable: walk)
        guard let r = p.plan(from: Point2(100, 100), targets: [Point2(900, 100)]) else {
            return XCTFail("should use the grid fallback")
        }
        XCTAssertEqual(r.length, 800, accuracy: 60)
        XCTAssertEqual(r.targetPoints.count, 1)
        for n in r.nodes { XCTAssertTrue(walk.isWalkable(n.point)) }
    }

    /// The corridor graph is disconnected (a stretch missing) but the walkable grid is connected: use the grid.
    func testGridFallbackWhenGraphDisconnected() {
        let a = hCross("a", 100, 400, y: 100), b = hCross("b", 700, 900, y: 100), c = hCross("c", 400, 700, y: 100)
        let walk = WalkableMap(crosses: [a, b, c], widthCm: 1000, heightCm: 400)
        let p = RoutePlanner(shelves: [], crosses: [a, b], walkable: walk)
        guard let r = p.plan(from: Point2(100, 100), targets: [Point2(900, 100)]) else {
            return XCTFail("should use the grid fallback")
        }
        XCTAssertEqual(r.targetPoints.count, 1)
        XCTAssertEqual(r.length, 800, accuracy: 60)
        // Still unreachable without a grid
        let q = RoutePlanner(shelves: [], crosses: [a, b])
        XCTAssertTrue(q.plan(from: Point2(100, 100), targets: [Point2(900, 100)])?.targetPoints.isEmpty ?? true)
    }

    func testGridRouterUnreachable() {
        let a = hCross("a", 100, 300, y: 100), b = hCross("b", 700, 900, y: 100)
        let walk = WalkableMap(crosses: [a, b], widthCm: 1000, heightCm: 400)
        XCTAssertNil(GridRouter(walkable: walk).path(from: Point2(100, 100), to: Point2(900, 100)))
    }

    // MARK: - Consecutive off-route confirmation

    private func gridPlanner(confirm: Int) -> RoutePlanner {
        var cfg = RoutePlannerConfig()
        cfg.offRouteDistanceCm = 300
        cfg.offRouteConfirmUpdates = confirm
        let ys: [Double] = [100, 500]
        var cs: [CrossSegment] = ys.enumerated().map { hCross("H\($0.offset)", 100, 900, y: $0.element) }
        cs.append(CrossSegment(code: "V", a: Point2(500, 100), b: Point2(500, 500), lineWidth: 200))
        return RoutePlanner(shelves: [], crosses: cs, config: cfg)
    }

    func testOffRouteNeedsConsecutiveUpdates() {
        let s = NavigationSession(planner: gridPlanner(confirm: 3))
        _ = s.start(targets: [Point2(900, 100)], from: Point2(100, 100))
        // Drifted onto the corridor below (400 cm from the route > 300)
        let off = Point2(500, 500)
        let h1 = s.onLocation(off)
        XCTAssertEqual(h1?.isOffRoute, true)
        XCTAssertEqual(s.offRouteCount, 1)
        XCTAssertEqual(s.route?.nodes.first?.point.y ?? -1, 100, accuracy: 1e-6)   // still the old route
        _ = s.onLocation(off)
        XCTAssertEqual(s.route?.nodes.first?.point.y ?? -1, 100, accuracy: 1e-6)
        // Back on the route in between: counter resets
        _ = s.onLocation(Point2(300, 100))
        XCTAssertEqual(s.offRouteCount, 0)
        _ = s.onLocation(off)
        _ = s.onLocation(off)
        let h = s.onLocation(off)   // 3rd consecutive off-route → re-plan
        XCTAssertEqual(s.offRouteCount, 0)
        XCTAssertEqual(s.route?.nodes.first?.point.y ?? -1, 500, accuracy: 1e-6)
        XCTAssertEqual(h?.isOffRoute, false)
        XCTAssertEqual(s.route?.length ?? -1, 800, accuracy: 1e-6)
    }

    // MARK: - Spoken instructions

    /// L-shaped route: 400 right then 400 down (right turn).
    private func lRoute() -> (RoutePlanner, Route) {
        let cs = [CrossSegment(code: "a", a: Point2(0, 0), b: Point2(400, 0), lineWidth: 100),
                  CrossSegment(code: "b", a: Point2(400, 0), b: Point2(400, 400), lineWidth: 100)]
        let p = RoutePlanner(shelves: [], crosses: cs)
        return (p, p.plan(from: Point2(0, 0), targets: [Point2(400, 400)])!)
    }

    func testInstructionTurnAndArrival() {
        let (p, r) = lRoute()
        let far = p.hint(for: Point2(0, 0), on: r)
        XCTAssertEqual(NavInstruction.text(far), "In 4 m, turn right into the aisle; 8 m to go")
        let near = p.hint(for: Point2(300, 0), on: r)
        XCTAssertEqual(NavInstruction.text(near), "In 1 m, turn right; 5 m to go")
        let shelf = NavInstruction.Shelf(name: "082-20", center: Point2(330, 400))
        let end = p.hint(for: Point2(400, 380), on: r)
        XCTAssertEqual(NavInstruction.text(end, shelf: shelf), "You have arrived, shelf 082-20 is on your right")
        let left = NavInstruction.Shelf(name: "082-20", center: Point2(470, 400))
        XCTAssertEqual(NavInstruction.text(end, shelf: left), "You have arrived, shelf 082-20 is on your left")
        let leg2 = p.hint(for: Point2(400, 100), on: r)
        XCTAssertEqual(NavInstruction.text(leg2, shelf: shelf), "shelf 082-20 is on your right, 3 m to go")
    }

    func testShelfSideStraightAhead() {
        let (_, r) = lRoute()
        XCTAssertNil(NavInstruction.shelfSide(route: r, shelfCenter: Point2(400, 500)))
        XCTAssertEqual(NavInstruction.shelfSide(route: r, shelfCenter: Point2(300, 400)), .right)
        XCTAssertEqual(NavInstruction.shelfSide(route: r, shelfCenter: Point2(500, 400)), .left)
    }

    func testOffRouteInstruction() {
        let (p, r) = lRoute()
        var h = p.hint(for: Point2(0, 0), on: r)
        h.isOffRoute = true
        XCTAssertEqual(NavInstruction.text(h), "Off route, re-planning")
    }

    // MARK: - Shelf stand points facing the aisle

    func testStandPointByShelfCode() {
        let shelf = ShelfRect(code: "Shelf-001-01", x: 300, y: 260, width: 360, height: 100, rotation: 0)
        let map = StoreMap(width: 1000, height: 1000, shelves: [shelf], crosses: [])
        // Only the corridor above (y = 100) is walkable → facing -y
        let walk = WalkableMap(crosses: [hCross("h", 100, 900, y: 100)], widthCm: 1000, heightCm: 1000)
        let signs = ShelfSigns(map: map, walkable: walk)
        guard let sg = signs.sign(forShelfCode: "Shelf-001-01") else { return XCTFail("should find the shelf") }
        XCTAssertEqual(sg.text, "001-01")
        let sp = signs.standPoint(sg)
        XCTAssertEqual(sp.x, 300, accuracy: 1e-6)
        XCTAssertEqual(sp.y, 120, accuracy: 1e-6)
        XCTAssertNil(signs.sign(forShelfCode: "Shelf-009-09"))
    }
}
