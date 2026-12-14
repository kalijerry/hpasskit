import Foundation

/// Indoor route planner.
///
/// Pipeline:
/// 1. **Graph**: aisle centre lines → split at end points + intersections → undirected weighted graph (RouteGraph.build).
/// 2. **Target snapping**: product points are projected along the shelf's facing normal onto "the aisle the shelf faces" (snapToAisle).
/// 3. **Multi-target ordering**: nearest neighbour on the graph (greedy TSP heuristic) + 2-opt improvement.
/// 4. **Piecewise search**: A* per leg (Euclidean heuristic + turn penalty), then concatenated.
/// 5. **Simplification**: remove nearly collinear intermediate vertices (targets are never removed).
///
/// Coordinate conventions at the top of RouteGeometry.swift: screen coordinates, +x right, +y down, in cm, positive angle = right turn.
public final class RoutePlanner {

    public let config: RoutePlannerConfig
    private let shelves: [ShelfRect]
    private let crosses: [CrossSegment]
    private let baseGraph: RouteGraph
    /// Grid A* fallback (when the aisle graph is missing / a target is unreachable on it); nil = no fallback
    private let grid: GridRouter?

    public convenience init(map: StoreMap, walkable: WalkableMap? = nil, config: RoutePlannerConfig = .init()) {
        self.init(shelves: map.shelves, crosses: map.crosses, walkable: walkable, config: config)
    }

    public init(shelves: [ShelfRect], crosses: [CrossSegment], walkable: WalkableMap? = nil,
                config: RoutePlannerConfig = .init()) {
        self.grid = walkable.map { GridRouter(walkable: $0) }
        let validShelves = shelves.filter {
            $0.x.isFinite && $0.y.isFinite && $0.width.isFinite && $0.height.isFinite && $0.rotation.isFinite
        }
        let validCrosses = crosses.filter {
            $0.a.x.isFinite && $0.a.y.isFinite && $0.b.x.isFinite && $0.b.y.isFinite
        }
        self.config = config
        self.shelves = validShelves
        self.crosses = validCrosses
        self.baseGraph = RouteGraph.build(crosses: validCrosses,
                                          tolerance: config.junctionToleranceCm)
    }

    /// For tests / debugging only: node and undirected edge counts of the base graph.
    var graphNodeCount: Int { baseGraph.nodes.count }
    var graphEdgeCount: Int { baseGraph.edgeCount }

    private var mergeTolerance: Double { max(config.junctionToleranceCm, 1.0) }
    /// Outward margin when deciding "point on a shelf": label coordinates often fall on the shelf's outer edge
    private var shelfMargin: Double { max(config.junctionToleranceCm, 1.0) }

    // MARK: - Shelf geometry

    /// Four shelf corners in polygon order.
    public func shelfVertices(_ s: ShelfRect) -> [Point2] {
        RouteGeometry.rectCorners(center: Point2(s.x, s.y),
                                  width: s.width, height: s.height,
                                  rotationDeg: s.rotation)
    }

    /// Snaps a point (possibly on a shelf) to a walkable aisle.
    ///
    /// - If the point lies inside a shelf (including the margin): cast a ray both ways along the shelf's **facing normal**
    ///   (the long side faces the aisle, so normal = short axis). Only a side that hits an aisle is the correct side;
    ///   if both hit, take the closer one. Then project the point perpendicularly onto the aisle that was hit.
    /// - Otherwise (or if neither side hits): fall back to "the aisle with the smallest perpendicular distance".
    ///
    /// Why: the nearest aisle may well be on the **other side** of the shelf, and taking it directly would put the customer
    /// behind the shelf. Rotations of 0/90/180/270 and arbitrary angles all use the same code.
    public func snapToAisle(_ p: Point2) -> Point2 {
        guard p.x.isFinite, p.y.isFinite else { return p }
        guard !crosses.isEmpty else { return p }
        if let shelf = containingShelf(p),
           let q = projectAlongFacingNormal(p, shelf: shelf) {
            return q
        }
        return nearestAislePoint(p) ?? p
    }

    /// Whether the straight line a → b avoids shelves and walls (for arrival: behind a shelf / in the next room the target is close in a straight line but something is in between).
    /// Tests the segment against each shelf (shelves shrunk inwards by 2 cm, so standing against a shelf edge does not count as crossing);
    /// with a walkable grid, when both ends are on walkable cells the whole line must be walkable, and with a room graph changing rooms without a door counts as crossing a wall.
    public func isLineClear(from a: Point2, to b: Point2) -> Bool {
        guard a.x.isFinite, a.y.isFinite, b.x.isFinite, b.y.isFinite else { return false }
        for shelf in shelves where RouteGeometry.segment(a, b, intersects: shelf, insetCm: 2) {
            return false
        }
        if let w = grid?.walkable {
            if w.isWalkable(a) && w.isWalkable(b) && !w.isRouteSegmentClear(from: a, to: b) { return false }
            if let g = w.rooms, g.routeCrossesWithoutDoor(from: a, to: b) { return false }
        }
        return true
    }

    /// The shelf containing the point; with overlaps take the smaller area (the "tighter" one), and the first one when identical.
    private func containingShelf(_ p: Point2) -> ShelfRect? {
        var best: ShelfRect? = nil
        var bestArea = Double.greatestFiniteMagnitude
        for s in shelves where s.width > 0 && s.height > 0 {
            guard RouteGeometry.rectContains(p, center: Point2(s.x, s.y),
                                             width: s.width, height: s.height,
                                             rotationDeg: s.rotation,
                                             margin: shelfMargin) else { continue }
            let area = s.width * s.height
            if area < bestArea {
                bestArea = area
                best = s
            }
        }
        return best
    }

    /// Projection along the shelf's facing normal. nil when neither side hits an aisle.
    private func projectAlongFacingNormal(_ p: Point2, shelf s: ShelfRect) -> Point2? {
        let axes = RouteGeometry.rectAxes(rotationDeg: s.rotation)
        // Long side faces the aisle ⇒ facing normal = short axis.
        // width along u, height along v: with width ≥ height the long side runs along u and its normal is ±v; otherwise ±u.
        let normal = s.width >= s.height ? axes.v : axes.u

        var bestT = Double.greatestFiniteMagnitude
        var bestPoint: Point2? = nil
        for sign in [1.0, -1.0] {
            let dir = normal * sign
            var hitT = Double.greatestFiniteMagnitude
            var hitIndex = -1
            for (i, c) in crosses.enumerated() {
                guard let t = RouteGeometry.rayHit(p, dir, c.a, c.b) else { continue }
                if t < hitT - 1e-9 {
                    hitT = t
                    hitIndex = i
                }
            }
            guard hitIndex >= 0, hitIndex < crosses.count else { continue }
            if hitT < bestT - 1e-9 {
                bestT = hitT
                let c = crosses[hitIndex]
                bestPoint = RouteGeometry.project(p, onto: c.a, c.b).point
            }
        }
        return bestPoint
    }

    /// Aisle point with the smallest perpendicular distance.
    private func nearestAislePoint(_ p: Point2) -> Point2? {
        var bestD = Double.greatestFiniteMagnitude
        var best: Point2? = nil
        for c in crosses {
            let pr = RouteGeometry.project(p, onto: c.a, c.b)
            if pr.distance < bestD - 1e-9 {
                bestD = pr.distance
                best = pr.point
            }
        }
        return best
    }

    // MARK: - Planning

    /// Plans a route from start visiting all targets in order.
    ///
    /// Targets are first deduplicated (quantized by junctionTolerance) and truncated to maxTargets;
    /// unreachable targets go into Route.unreachableTargets and planning continues with the rest.
    /// Returns nil without any aisles; returns a one-point route containing only the start without valid targets.
    public func plan(from start: Point2, targets: [Point2]) -> Route? {
        let r = planOnGraph(from: start, targets: targets)
        // Fallback: with a single target and no route from the aisle graph (no aisles / start and end disconnected), use the grid
        guard grid != nil, targets.count == 1 else { return r }
        if let r, !r.targetPoints.isEmpty { return r }
        return planOnGrid(from: start, to: targets[0]) ?? r
    }

    /// Grid A* route (fallback). Start and end are snapped first when not on walkable cells.
    func planOnGrid(from start: Point2, to target: Point2) -> Route? {
        guard let grid, let pts = grid.path(from: start, to: target), !pts.isEmpty else { return nil }
        var raw: [(point: Point2, isTarget: Bool)] = pts.map { (point: $0, isTarget: false) }
        raw[raw.count - 1].isTarget = true
        return makeRoute(from: raw)
    }

    private func planOnGraph(from start: Point2, targets: [Point2]) -> Route? {
        guard start.x.isFinite, start.y.isFinite else { return nil }
        guard !crosses.isEmpty else { return nil }

        // 1) Deduplicate targets + cap the count
        let cap = max(config.maxTargets, 0)
        var seen = Set<RouteCellKey>()
        var wanted: [Point2] = []
        for t in targets {
            guard wanted.count < cap else { break }
            guard t.x.isFinite, t.y.isFinite else { continue }
            let key = RoutePlanner.quantKey(t, step: max(config.junctionToleranceCm, 0.5))
            if seen.contains(key) { continue }
            seen.insert(key)
            wanted.append(t)
        }

        var graph = baseGraph
        let snappedStart = nearestAislePoint(start) ?? start
        guard let startNode = graph.insertPoint(snappedStart, maxDistance: .greatestFiniteMagnitude) else {
            return nil
        }
        if wanted.isEmpty {
            return makeRoute(from: [(point: graph.nodes[startNode], isTarget: false)])
        }

        // 2) Snap targets and insert them into the graph
        var unreachable: [Point2] = []
        var targetNodes: [Int] = []
        var originalOf: [Int: Point2] = [:]
        var usedNodes = Set<Int>()
        for t in wanted {
            let snapped = snapToAisle(t)
            guard let n = graph.insertPoint(snapped, maxDistance: .greatestFiniteMagnitude) else {
                unreachable.append(t)
                continue
            }
            if usedNodes.contains(n) { continue }      // several targets snapped to the same aisle point
            usedNodes.insert(n)
            targetNodes.append(n)
            originalOf[n] = t
        }
        if targetNodes.isEmpty {
            var r = makeRoute(from: [(point: graph.nodes[startNode], isTarget: false)])
            r.unreachableTargets = unreachable
            return r
        }

        // 3) Pairwise shortest distances (one Dijkstra per key point); reachability comes for free
        let keyNodes = [startNode] + targetNodes
        let count = keyNodes.count
        var dist = [[Double]](repeating: [Double](repeating: .infinity, count: count), count: count)
        for (i, n) in keyNodes.enumerated() {
            let d = graph.dijkstra(from: n)
            for (j, m) in keyNodes.enumerated() {
                dist[i][j] = (m >= 0 && m < d.count) ? d[m] : .infinity
            }
        }

        var candidates: [Int] = []
        for j in 1..<count {
            if dist[0][j].isFinite {
                candidates.append(j)
            } else if let p = originalOf[keyNodes[j]] {
                unreachable.append(p)
            }
        }

        // 4) Nearest-neighbour ordering (greedy TSP heuristic: always go to "the unvisited target nearest the current point on the graph")
        var order: [Int] = []
        var remaining = candidates
        var cur = 0
        while !remaining.isEmpty {
            var bestK = -1
            var bestD = Double.infinity
            for (k, j) in remaining.enumerated() where dist[cur][j].isFinite {
                if dist[cur][j] < bestD - 1e-9 {   // strictly less ⇒ ties go to the lower index, deterministic
                    bestD = dist[cur][j]
                    bestK = k
                }
            }
            if bestK < 0 { break }
            cur = remaining[bestK]
            order.append(cur)
            remaining.remove(at: bestK)
        }
        for j in remaining {
            if let p = originalOf[keyNodes[j]] { unreachable.append(p) }
        }

        // 5) 2-opt improvement (open path, fixed start; the distance matrix is symmetric, so reversing a range is valid)
        var seq: [Int] = [0] + order
        if seq.count >= 4 {
            var pass = 0
            var improved = true
            while improved && pass < 50 {       // iteration cap guarantees termination
                improved = false
                pass += 1
                var i = 1
                while i < seq.count - 1 {
                    var j = i + 1
                    while j < seq.count {
                        let tail = j + 1 < seq.count
                        let before = dist[seq[i - 1]][seq[i]] + (tail ? dist[seq[j]][seq[j + 1]] : 0)
                        let after = dist[seq[i - 1]][seq[j]] + (tail ? dist[seq[i]][seq[j + 1]] : 0)
                        if before.isFinite && after.isFinite && after < before - 1e-6 {
                            seq[i...j].reverse()
                            improved = true
                        }
                        j += 1
                    }
                    i += 1
                }
            }
        }

        // 6) A* per leg, concatenated
        var pathPoints: [(point: Point2, isTarget: Bool)] = [(point: graph.nodes[startNode], isTarget: false)]
        var current = keyNodes[seq[0]]
        if seq.count > 1 {
            for k in 1..<seq.count {
                let goal = keyNodes[seq[k]]
                if goal == current {
                    if !pathPoints.isEmpty { pathPoints[pathPoints.count - 1].isTarget = true }
                    continue
                }
                guard let leg = graph.aStar(from: current, to: goal,
                                            turnPenalty: config.turnPenaltyCm,
                                            turnAngleDeg: config.turnPenaltyAngleDeg),
                      leg.path.count >= 2 else {
                    if let p = originalOf[goal] { unreachable.append(p) }
                    continue
                }
                for idx in leg.path.dropFirst() where idx >= 0 && idx < graph.nodes.count {
                    pathPoints.append((point: graph.nodes[idx], isTarget: false))
                }
                if !pathPoints.isEmpty { pathPoints[pathPoints.count - 1].isTarget = true }
                current = goal
            }
        }

        var route = makeRoute(from: pathPoints)
        route.unreachableTargets = unreachable
        return route
    }

    /// Update with stability (hysteresis).
    ///
    /// Strategy, checked in order:
    /// 1. `lastRoute` is nil or has < 2 points → replan. **Callers should pass nil when the target set changes.**
    /// 2. Safety check: a target still on the old route that is no longer in the new target set → replan.
    /// 3. Project the position onto the old route; lateral offset > offRouteDistanceCm (off route) → replan.
    /// 4. Otherwise **trim** the old route: drop the part already walked; the new route starts at the projection.
    /// 5. Replace only when "replanning with the remaining targets" is shorter than the old plan (lateral offset + trimmed length)
    ///    by more than replanLengthDeltaCm.
    ///
    /// So calling it every second does not flicker: normal progress just keeps trimming the same polyline.
    /// Stepping back a little along the route clamps the projection to the route start and keeps the old route;
    /// stepping back further than offRouteDistanceCm is treated as off route by step 3 and replanned.
    public func update(location: Point2, targets: [Point2], lastRoute: Route?) -> Route? {
        guard location.x.isFinite, location.y.isFinite else { return lastRoute }
        guard let last = lastRoute, last.nodes.count >= 2 else {
            return plan(from: location, targets: targets)
        }

        // 2) Does the target set still cover the targets on the old route
        let snappedTargets = targets.map { snapToAisle($0) }
        let tol = mergeTolerance
        for n in last.nodes where n.isTarget {
            let stillWanted = snappedTargets.contains { $0.distance(to: n.point) <= tol }
                // The end of a grid fallback route is snapped to a walkable cell, not to an aisle
                || (grid != nil && targets.contains { $0.distance(to: n.point) <= (grid?.snapRadiusCm ?? 0) })
            if !stillWanted {
                return plan(from: location, targets: targets) ?? last
            }
        }

        // 3) Off route
        let pr = RouteGeometry.project(location, onRoute: last)
        if pr.distance > config.offRouteDistanceCm {
            return plan(from: location, targets: targets) ?? last
        }

        // 4) Trim
        let trimmed = trim(last, at: pr)
        guard trimmed.nodes.count >= 2 else {
            return plan(from: location, targets: targets) ?? trimmed
        }

        // 5) Replace only when clearly better.
        //    The lateral distance to "walk back to the route" is added to the old plan so the two are comparable.
        let trimmedCost = pr.distance + trimmed.length
        let remainingTargets = trimmed.nodes.filter { $0.isTarget }.map { $0.point }
        if !remainingTargets.isEmpty,
           let fresh = plan(from: location, targets: remainingTargets),
           fresh.nodes.count >= 2,
           fresh.length + config.replanLengthDeltaCm < trimmedCost {
            var out = fresh
            out.unreachableTargets = RoutePlanner.merge(fresh.unreachableTargets,
                                                       last.unreachableTargets,
                                                       tolerance: tol)
            return out
        }
        return trimmed
    }

    /// Trims the walked part before the projection.
    private func trim(_ route: Route, at pr: RouteProjection) -> Route {
        guard route.nodes.count >= 2 else { return route }
        var pts: [(point: Point2, isTarget: Bool)] = [(point: pr.point, isTarget: false)]
        let from = min(max(pr.segmentIndex + 1, 0), route.nodes.count - 1)
        for k in from..<route.nodes.count {
            pts.append((point: route.nodes[k].point, isTarget: route.nodes[k].isTarget))
        }
        var r = makeRoute(from: pts)
        r.unreachableTargets = route.unreachableTargets
        return r
    }

    // MARK: - Navigation guidance

    /// Generates guidance from the current position.
    ///
    /// The position is projected onto the polyline (nearest segment, ties to the lower index), giving distance along the route, lateral offset,
    /// remaining distance, and distance to the next turn / target; a turn is announced only within hintWindowCm,
    /// otherwise direction = .straight.
    public func hint(for location: Point2, on route: Route) -> NavHint {
        guard route.nodes.count >= 2 else {
            let d = route.nodes.first.map { location.distance(to: $0.point) } ?? 0
            return NavHint(route: route,
                           direction: .straight,
                           alongDistance: 0,
                           distanceToRoute: d,
                           remainingDistance: 0,
                           distanceToNextTurn: nil,
                           distanceToNextTarget: nil,
                           isOffRoute: d > config.offRouteDistanceCm)
        }

        let pr = RouteGeometry.project(location, onRoute: route)
        let remaining = max(route.length - pr.chainage, 0)

        var nextTurn: RouteTurn? = nil
        for t in route.turns where t.chainage > pr.chainage + 1e-6 {
            nextTurn = t
            break
        }
        let toTurn = nextTurn.map { max($0.chainage - pr.chainage, 0) }

        var toTarget: Double? = nil
        for n in route.nodes where n.isTarget && n.distanceFromStart >= pr.chainage - 1e-6 {
            toTarget = max(n.distanceFromStart - pr.chainage, 0)
            break
        }

        var dir = TurnDirection.straight
        if let t = nextTurn, let d = toTurn, d <= config.hintWindowCm {
            dir = t.direction
        }

        return NavHint(route: route,
                       direction: dir,
                       alongDistance: pr.chainage,
                       distanceToRoute: pr.distance,
                       remainingDistance: remaining,
                       distanceToNextTurn: toTurn,
                       distanceToNextTarget: toTarget,
                       isOffRoute: pr.distance > config.offRouteDistanceCm)
    }

    // MARK: - Assembly / simplification

    /// Builds a Route from a point sequence: dedupe → collinear simplification → cumulative distance → turn table.
    ///
    /// Collinear simplification is a degenerate Douglas–Peucker (each point checked against the line through its neighbours),
    /// tolerance collinearToleranceCm; **targets and the first and last points are never removed**.
    func makeRoute(from raw: [(point: Point2, isTarget: Bool)]) -> Route {
        // Merge adjacent duplicate points (target flags OR-ed)
        var pts: [(point: Point2, isTarget: Bool)] = []
        for p in raw {
            guard p.point.x.isFinite, p.point.y.isFinite else { continue }
            if let last = pts.last, last.point.distance(to: p.point) <= 1e-6 {
                if p.isTarget { pts[pts.count - 1].isTarget = true }
                continue
            }
            pts.append(p)
        }
        guard !pts.isEmpty else { return Route() }

        if pts.count > 2 {
            var out: [(point: Point2, isTarget: Bool)] = [pts[0]]
            var i = 1
            while i < pts.count - 1 {
                let prev = out[out.count - 1].point
                let cur = pts[i]
                let next = pts[i + 1].point
                if !cur.isTarget,
                   RouteGeometry.distance(cur.point, toSegment: prev, next) <= config.collinearToleranceCm,
                   grid?.isSegmentClear(from: prev, to: next) ?? true {
                    i += 1
                    continue
                }
                out.append(cur)
                i += 1
            }
            out.append(pts[pts.count - 1])
            pts = out
        }

        var nodes: [RouteNode] = []
        var acc = 0.0
        for (i, p) in pts.enumerated() {
            if i > 0 { acc += pts[i - 1].point.distance(to: p.point) }
            nodes.append(RouteNode(point: p.point, isTarget: p.isTarget, distanceFromStart: acc))
        }

        var turns: [RouteTurn] = []
        if nodes.count >= 3 {
            for i in 1..<(nodes.count - 1) {
                let v1 = nodes[i].point - nodes[i - 1].point
                let v2 = nodes[i + 1].point - nodes[i].point
                let ang = RouteGeometry.signedTurnDeg(v1, v2)
                let dir = classify(ang)
                if dir == .straight { continue }
                turns.append(RouteTurn(nodeIndex: i,
                                       chainage: nodes[i].distanceFromStart,
                                       angleDeg: ang,
                                       direction: dir))
            }
        }
        return Route(nodes: nodes, length: acc, turns: turns, unreachableTargets: [])
    }

    /// Turn angle → direction. Positive angle = right turn in screen coordinates.
    private func classify(_ angleDeg: Double) -> TurnDirection {
        let a = abs(angleDeg)
        if a > config.uturnThresholdDeg { return .uturn }
        if a < config.turnThresholdDeg { return .straight }
        return angleDeg > 0 ? .right : .left
    }

    // MARK: - Misc

    /// Quantizes coordinates to integer keys: Double cannot be a reliable equality hash key, so quantize by step before comparing.
    private static func quantKey(_ p: Point2, step: Double) -> RouteCellKey {
        let s = step.isFinite && step > 1e-6 ? step : 1e-6
        func q(_ v: Double) -> Int64 {
            guard v.isFinite else { return 0 }
            return Int64(min(max((v / s).rounded(), -1e15), 1e15))
        }
        return RouteCellKey(ix: q(p.x), iy: q(p.y))
    }

    private static func merge(_ a: [Point2], _ b: [Point2], tolerance: Double) -> [Point2] {
        var out = a
        for p in b where !out.contains(where: { $0.distance(to: p) <= tolerance }) {
            out.append(p)
        }
        return out
    }
}
