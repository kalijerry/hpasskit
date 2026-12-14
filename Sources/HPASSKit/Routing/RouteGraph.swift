import Foundation

// Aisle graph (undirected weighted graph) + Dijkstra + A* with turn penalties.
// Geometry conventions at the top of RouteGeometry.swift.

/// Spatial hash cell key.
/// Note: Double is not suitable as a Hashable equality key (computed coordinates carry float error),
/// so every "lookup by coordinates" first quantizes to integer cells, then compares real distances within the 3×3 neighbourhood.
struct RouteCellKey: Hashable {
    var ix: Int64
    var iy: Int64
}

/// Directed edge (the undirected graph stores two directed edges).
struct RouteGraphEdge {
    var to: Int
    var weight: Double
}

/// A* state key: (current node, predecessor). The predecessor is needed to compute turn penalties.
struct RouteStateKey: Hashable {
    var node: Int
    var prev: Int
}

struct RouteDijkstraEntry {
    var node: Int
    var dist: Double
}

struct RouteAStarEntry {
    var f: Double
    var turns: Int
    var node: Int
    var state: Int
}

/// Minimal binary heap (priority queue). The comparator is passed explicitly so ordering is fully deterministic.
struct RouteBinaryHeap<Element> {
    private var items: [Element] = []
    private let less: (Element, Element) -> Bool

    init(_ less: @escaping (Element, Element) -> Bool) {
        self.less = less
    }

    var isEmpty: Bool { items.isEmpty }
    var count: Int { items.count }

    mutating func push(_ e: Element) {
        items.append(e)
        var i = items.count - 1
        while i > 0 {
            let parent = (i - 1) / 2
            if less(items[i], items[parent]) {
                items.swapAt(i, parent)
                i = parent
            } else {
                break
            }
        }
    }

    mutating func pop() -> Element? {
        guard !items.isEmpty else { return nil }
        let top = items[0]
        let last = items.removeLast()
        if !items.isEmpty {
            items[0] = last
            var i = 0
            while true {
                let l = 2 * i + 1
                let r = 2 * i + 2
                var m = i
                if l < items.count && less(items[l], items[m]) { m = l }
                if r < items.count && less(items[r], items[m]) { m = r }
                if m == i { break }
                items.swapAt(i, m)
                i = m
            }
        }
        return top
    }
}

/// Aisle graph. Value type: planning copies it and inserts start / target points without touching the base graph.
struct RouteGraph {

    /// Node coordinates (cm)
    var nodes: [Point2] = []
    /// Adjacency list
    var adj: [[RouteGraphEdge]] = []

    private var tolerance: Double
    private var cells: [RouteCellKey: [Int]] = [:]

    init(tolerance: Double) {
        self.tolerance = tolerance.isFinite && tolerance > 1e-6 ? tolerance : 1e-6
    }

    /// Number of undirected edges.
    var edgeCount: Int {
        var n = 0
        for list in adj { n += list.count }
        return n / 2
    }

    // MARK: Nodes

    private static func cellIndex(_ v: Double) -> Int64 {
        guard v.isFinite else { return 0 }
        return Int64(min(max(v, -1e15), 1e15))
    }

    private func cellKey(_ p: Point2) -> RouteCellKey {
        RouteCellKey(ix: RouteGraph.cellIndex((p.x / tolerance).rounded(.down)),
                     iy: RouteGraph.cellIndex((p.y / tolerance).rounded(.down)))
    }

    /// Finds an existing node within tolerance (3×3 neighbourhood + real distance, avoiding cell-boundary misses).
    func findNode(_ p: Point2) -> Int? {
        let k = cellKey(p)
        var best: Int? = nil
        var bestD = Double.greatestFiniteMagnitude
        for dx in -1...1 {
            for dy in -1...1 {
                let key = RouteCellKey(ix: k.ix &+ Int64(dx), iy: k.iy &+ Int64(dy))
                guard let list = cells[key] else { continue }
                for i in list where i < nodes.count {
                    let d = nodes[i].distance(to: p)
                    if d <= tolerance && d < bestD {
                        bestD = d
                        best = i
                    }
                }
            }
        }
        return best
    }

    /// Adds a node, reusing one within tolerance (merged by junctionToleranceCm).
    @discardableResult
    mutating func addNode(_ p: Point2) -> Int {
        guard p.x.isFinite, p.y.isFinite else { return -1 }
        if let i = findNode(p) { return i }
        let idx = nodes.count
        nodes.append(p)
        adj.append([])
        cells[cellKey(p), default: []].append(idx)
        return idx
    }

    // MARK: Edges

    /// Adds an undirected edge; duplicate edges keep the smaller weight.
    mutating func addEdge(_ a: Int, _ b: Int) {
        guard a >= 0, b >= 0, a < nodes.count, b < nodes.count, a != b else { return }
        let w = nodes[a].distance(to: nodes[b])
        link(a, b, w)
        link(b, a, w)
    }

    private mutating func link(_ a: Int, _ b: Int, _ w: Double) {
        if let i = adj[a].firstIndex(where: { $0.to == b }) {
            if w < adj[a][i].weight { adj[a][i].weight = w }
        } else {
            adj[a].append(RouteGraphEdge(to: b, weight: w))
        }
    }

    mutating func removeEdge(_ a: Int, _ b: Int) {
        guard a >= 0, b >= 0, a < adj.count, b < adj.count else { return }
        adj[a].removeAll { $0.to == b }
        adj[b].removeAll { $0.to == a }
    }

    // MARK: Building

    /// Builds the graph from aisle centre lines.
    ///
    /// Steps (standard approach):
    /// 1. each aisle starts with its end-point parameters 0 and 1;
    /// 2. intersect with every other aisle (RouteGeometry.junctions: exact analytic intersection + collinear overlap),
    ///    projecting the intersections back onto each parameter axis;
    /// 3. sort and dedupe the parameters (tolerance = tolerance / segment length), connect neighbouring parameter points,
    ///    weighted by Euclidean distance, both directions;
    /// 4. all nodes are merged by tolerance through the spatial hash, so different aisles connect naturally at intersections.
    ///
    /// Parallel but non-collinear aisles produce no intersections → no false edges.
    static func build(crosses: [CrossSegment], tolerance: Double) -> RouteGraph {
        var g = RouteGraph(tolerance: tolerance)
        let n = crosses.count
        guard n > 0 else { return g }

        var params = [[Double]](repeating: [0.0, 1.0], count: n)
        if n > 1 {
            for i in 0..<(n - 1) {
                for j in (i + 1)..<n {
                    let pts = RouteGeometry.junctions(crosses[i].a, crosses[i].b,
                                                      crosses[j].a, crosses[j].b,
                                                      tolerance: tolerance)
                    for p in pts {
                        params[i].append(RouteGeometry.project(p, onto: crosses[i].a, crosses[i].b).t)
                        params[j].append(RouteGeometry.project(p, onto: crosses[j].a, crosses[j].b).t)
                    }
                }
            }
        }

        for i in 0..<n {
            let a = crosses[i].a
            let b = crosses[i].b
            guard a.x.isFinite, a.y.isFinite, b.x.isFinite, b.y.isFinite else { continue }
            let len = a.distance(to: b)
            if len <= 1e-9 {
                // Degenerate aisle (single point): node only, no edges
                g.addNode(a)
                continue
            }
            let tolT = max(tolerance / len, 1e-12)
            var ts: [Double] = []
            for raw in params[i].sorted() {
                let t = min(max(raw, 0.0), 1.0)
                if let last = ts.last, abs(t - last) <= tolT { continue }
                ts.append(t)
            }
            var prev = -1
            for t in ts {
                let idx = g.addNode(a + (b - a) * t)
                if prev >= 0 { g.addEdge(prev, idx) }
                prev = idx
            }
        }
        return g
    }

    // MARK: Dynamic insertion (start / targets)

    /// Inserts a point into the graph:
    /// - an existing node within tolerance → reuse it;
    /// - otherwise find the nearest edge and split it at the foot of the perpendicular with a new node;
    /// - a graph without edges falls back to the nearest node.
    /// Returns the node index, or nil on failure.
    mutating func insertPoint(_ p: Point2, maxDistance: Double) -> Int? {
        guard p.x.isFinite, p.y.isFinite else { return nil }
        if let i = findNode(p) { return i }

        var bestA = -1
        var bestB = -1
        var bestD = Double.greatestFiniteMagnitude
        var bestPoint = p
        for a in 0..<nodes.count {
            for e in adj[a] where e.to > a {
                let pr = RouteGeometry.project(p, onto: nodes[a], nodes[e.to])
                if pr.distance < bestD - 1e-12 {
                    bestD = pr.distance
                    bestA = a
                    bestB = e.to
                    bestPoint = pr.point
                }
            }
        }

        if bestA < 0 {
            var bi = -1
            var bd = Double.greatestFiniteMagnitude
            for i in 0..<nodes.count {
                let d = nodes[i].distance(to: p)
                if d < bd { bd = d; bi = i }
            }
            return (bi >= 0 && bd <= maxDistance) ? bi : nil
        }
        guard bestD <= maxDistance else { return nil }
        if let i = findNode(bestPoint) { return i }

        let w = addNode(bestPoint)
        guard w >= 0 else { return nil }
        removeEdge(bestA, bestB)
        addEdge(bestA, w)
        addEdge(w, bestB)
        return w
    }

    // MARK: Dijkstra (for multi-target ordering / reachability)

    /// Single-source shortest distances from src (pure length, no turn penalties). .infinity when unreachable.
    func dijkstra(from src: Int, maxIterations: Int = 2_000_000) -> [Double] {
        var dist = [Double](repeating: .infinity, count: nodes.count)
        guard src >= 0, src < nodes.count else { return dist }
        var done = [Bool](repeating: false, count: nodes.count)
        dist[src] = 0
        var heap = RouteBinaryHeap<RouteDijkstraEntry> { l, r in
            if l.dist != r.dist { return l.dist < r.dist }
            return l.node < r.node
        }
        heap.push(RouteDijkstraEntry(node: src, dist: 0))
        var iter = 0
        while let top = heap.pop() {
            iter += 1
            if iter > maxIterations { break }
            if done[top.node] { continue }
            done[top.node] = true
            for e in adj[top.node] {
                let nd = top.dist + e.weight
                if nd < dist[e.to] - 1e-12 {
                    dist[e.to] = nd
                    heap.push(RouteDijkstraEntry(node: e.to, dist: nd))
                }
            }
        }
        return dist
    }

    // MARK: A* (Euclidean heuristic + turn penalty)

    struct AStarResult {
        var path: [Int]
        var cost: Double
        var turns: Int
    }

    /// A* search.
    ///
    /// Cost = sum of edge lengths + turnPenalty × number of turns (a vertex with |turn angle| > turnAngleDeg counts once).
    /// The state is (node, predecessor), so the search space is "edges" rather than "points".
    ///
    /// **Admissible heuristic**: h = straight-line distance to the goal. Turn penalties only increase the true remaining cost
    /// (they are non-negative), so h ≤ true remaining cost still holds, and h is consistent
    /// (h(n) - h(n') ≤ Euclidean step ≤ edge cost), so the first time the goal state is popped it is optimal.
    /// **Cost trade-off**: optimality is with respect to the combined "length + turn penalty" cost;
    /// the returned route may be slightly longer than the geometric shortest path, which is exactly what avoids zigzag routes.
    ///
    /// Ties are ordered by (turn count → node index → state index), so output is fully deterministic.
    func aStar(from src: Int, to goal: Int,
               turnPenalty: Double, turnAngleDeg: Double,
               maxIterations: Int = 400_000) -> AStarResult? {
        guard src >= 0, src < nodes.count, goal >= 0, goal < nodes.count else { return nil }
        if src == goal { return AStarResult(path: [src], cost: 0, turns: 0) }

        let penalty = turnPenalty.isFinite && turnPenalty > 0 ? turnPenalty : 0
        let goalPoint = nodes[goal]

        var stateIndex: [RouteStateKey: Int] = [:]
        var sNode: [Int] = []
        var sPrev: [Int] = []
        var sG: [Double] = []
        var sTurns: [Int] = []
        var sFrom: [Int] = []
        var sClosed: [Bool] = []

        func stateId(node: Int, prev: Int) -> Int {
            let key = RouteStateKey(node: node, prev: prev)
            if let i = stateIndex[key] { return i }
            let i = sNode.count
            stateIndex[key] = i
            sNode.append(node)
            sPrev.append(prev)
            sG.append(.infinity)
            sTurns.append(0)
            sFrom.append(-1)
            sClosed.append(false)
            return i
        }

        let start = stateId(node: src, prev: -1)
        sG[start] = 0
        var heap = RouteBinaryHeap<RouteAStarEntry> { l, r in
            if l.f != r.f { return l.f < r.f }
            if l.turns != r.turns { return l.turns < r.turns }
            if l.node != r.node { return l.node < r.node }
            return l.state < r.state
        }
        heap.push(RouteAStarEntry(f: nodes[src].distance(to: goalPoint), turns: 0, node: src, state: start))

        var iter = 0
        var goalState = -1
        while let top = heap.pop() {
            iter += 1
            if iter > maxIterations { break }
            let s = top.state
            guard s < sClosed.count, !sClosed[s] else { continue }
            sClosed[s] = true
            if sNode[s] == goal { goalState = s; break }

            let cur = sNode[s]
            let prev = sPrev[s]
            let g0 = sG[s]
            let t0 = sTurns[s]
            for e in adj[cur] {
                var isTurn = false
                if prev >= 0 {
                    let ang = abs(RouteGeometry.signedTurnDeg(nodes[cur] - nodes[prev],
                                                              nodes[e.to] - nodes[cur]))
                    isTurn = ang > turnAngleDeg
                }
                let ng = g0 + e.weight + (isTurn ? penalty : 0)
                let nTurns = t0 + (isTurn ? 1 : 0)
                let ns = stateId(node: e.to, prev: cur)
                if sClosed[ns] { continue }
                let better = ng < sG[ns] - 1e-9
                    || (abs(ng - sG[ns]) <= 1e-9 && nTurns < sTurns[ns])
                if better {
                    sG[ns] = ng
                    sTurns[ns] = nTurns
                    sFrom[ns] = s
                    heap.push(RouteAStarEntry(f: ng + nodes[e.to].distance(to: goalPoint),
                                              turns: nTurns, node: e.to, state: ns))
                }
            }
        }

        guard goalState >= 0 else { return nil }
        var path: [Int] = []
        var s = goalState
        var guardCount = 0
        while s >= 0 && guardCount <= sNode.count {
            path.append(sNode[s])
            s = sFrom[s]
            guardCount += 1
        }
        path.reverse()
        return AStarResult(path: path, cost: sG[goalState], turns: sTurns[goalState])
    }
}
