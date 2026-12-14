import Foundation

/// Rasterizes aisle centre lines (`MapCross`, with width) into "walkable places" and records each cell's aisle direction.
///
/// Positioning uses it for two things:
/// 1. particles cannot pass through shelves: a new position outside the aisles, or a step that crosses a shelf midway, is penalized;
/// 2. aisle direction prior: in an aisle with a single direction, walking should follow the aisle axis (venue shelves are almost all 0°/90°).
///    Cells at crossings and junctions have several directions and get no direction constraint.
public struct WalkableMap {
    public let widthCm: Double
    public let heightCm: Double
    public let cellCm: Double
    public let cols: Int
    public let rows: Int

    /// State of each cell: 0 not walkable; 1 walkable, direction undetermined (crossing); 2 walkable, direction in `axis`.
    private var state: [UInt8]
    /// Aisle direction, radians, in [0, π). Only meaningful when state == 2.
    private var axis: [Float]
    private var walkableIndices: [Int] = []
    /// Room constraint (office maps: built from units + doors + walls). nil for aisle maps and plain room floors
    public private(set) var rooms: RoomGraph?
    var wallMotionFaces: WallMotionFaces?
    // Optional exact geometry for the experimental vector replay only.
    var vectorMotionGeometry: VectorMotionGeometry?

    /// - Parameters:
    ///   - marginCm: extra widening beyond the aisle width, tolerating offsets between the map's centre line and the real aisle.
    public init(crosses: [CrossSegment], widthCm: Double, heightCm: Double,
                cellCm: Double = 25, marginCm: Double = 20) {
        precondition(widthCm > 0 && heightCm > 0 && cellCm > 0)
        self.widthCm = widthCm
        self.heightCm = heightCm
        self.cellCm = cellCm
        cols = Int((widthCm / cellCm).rounded(.up))
        rows = Int((heightCm / cellCm).rounded(.up))
        state = [UInt8](repeating: 0, count: cols * rows)
        axis = [Float](repeating: 0, count: cols * rows)

        for c in crosses {
            let dx = c.b.x - c.a.x, dy = c.b.y - c.a.y
            let len2 = dx * dx + dy * dy
            guard len2 > 1e-6 else { continue }
            var ang = atan2(dy, dx)
            if ang < 0 { ang += Double.pi }
            if ang >= Double.pi { ang -= Double.pi }
            let half = max(c.lineWidth, 0) / 2 + marginCm
            let minX = min(c.a.x, c.b.x) - half, maxX = max(c.a.x, c.b.x) + half
            let minY = min(c.a.y, c.b.y) - half, maxY = max(c.a.y, c.b.y) + half
            let i0 = max(Int(minX / cellCm), 0), i1 = min(Int(maxX / cellCm), cols - 1)
            let j0 = max(Int(minY / cellCm), 0), j1 = min(Int(maxY / cellCm), rows - 1)
            guard i0 <= i1, j0 <= j1 else { continue }
            for j in j0...j1 {
                for i in i0...i1 {
                    let px = (Double(i) + 0.5) * cellCm, py = (Double(j) + 0.5) * cellCm
                    let t = min(max(((px - c.a.x) * dx + (py - c.a.y) * dy) / len2, 0), 1)
                    let qx = c.a.x + t * dx, qy = c.a.y + t * dy
                    guard hypot(px - qx, py - qy) <= half else { continue }
                    let k = j * cols + i
                    if state[k] == 0 {
                        state[k] = 2
                        axis[k] = Float(ang)
                    } else if state[k] == 2 {
                        // More than 20° from the existing direction means a crossing
                        var d = abs(Double(axis[k]) - ang)
                        d = min(d, Double.pi - d)
                        if d > 20 * Double.pi / 180 { state[k] = 1 }
                    }
                }
            }
        }
        for k in 0..<state.count where state[k] != 0 { walkableIndices.append(k) }
    }

    /// Rooms: walkable inside floor polygons and outside furniture (widened by marginCm on every side); no aisle direction.
    public init(floor: [[Point2]], obstacles: [ShelfRect], widthCm: Double, heightCm: Double,
                cellCm: Double = 25, marginCm: Double = 15) {
        precondition(widthCm > 0 && heightCm > 0 && cellCm > 0)
        self.widthCm = widthCm
        self.heightCm = heightCm
        self.cellCm = cellCm
        cols = Int((widthCm / cellCm).rounded(.up))
        rows = Int((heightCm / cellCm).rounded(.up))
        state = [UInt8](repeating: 0, count: cols * rows)
        axis = [Float](repeating: 0, count: cols * rows)
        wallMotionFaces = WallMotionFaces(floor: floor, furniture: obstacles, furnitureMargin: marginCm)
        // Each polygon / piece of furniture is rasterized only within its own bounding box (there may be thousands of floor polygons; testing every cell against all of them is too slow); the result equals per-cell testing
        for poly in floor where poly.count >= 3 {
            guard let (i0, i1, j0, j1) = cellRange(minX: poly.map(\.x).min()!, maxX: poly.map(\.x).max()!,
                                                   minY: poly.map(\.y).min()!, maxY: poly.map(\.y).max()!) else { continue }
            for j in j0...j1 {
                for i in i0...i1 where state[j * cols + i] == 0 {
                    if pointInPolygon(Point2((Double(i) + 0.5) * cellCm, (Double(j) + 0.5) * cellCm), poly) { state[j * cols + i] = 1 }
                }
            }
        }
        for o in obstacles {
            let r = o.rotation * Double.pi / 180
            let hw = o.width / 2 + marginCm, hh = o.height / 2 + marginCm
            let ex = abs(cos(r)) * hw + abs(sin(r)) * hh, ey = abs(sin(r)) * hw + abs(cos(r)) * hh
            guard let (i0, i1, j0, j1) = cellRange(minX: o.x - ex, maxX: o.x + ex, minY: o.y - ey, maxY: o.y + ey) else { continue }
            for j in j0...j1 {
                for i in i0...i1 where state[j * cols + i] != 0 {
                    let p = Point2((Double(i) + 0.5) * cellCm, (Double(j) + 0.5) * cellCm)
                    if pointInRotatedRect(p, center: Point2(o.x, o.y), width: o.width, height: o.height,
                                          rotationDeg: o.rotation, margin: marginCm) { state[j * cols + i] = 0 }
                }
            }
        }
        for k in 0..<state.count where state[k] != 0 { walkableIndices.append(k) }
    }

    /// Offices: walkable inside unit (room / corridor) polygons, blocked by walls, opened by doors / openings, blocked by furniture; with room ids (`rooms`), no aisle direction.
    /// Rules in `RoomGraph`.
    public init(units: [MapUnit], doors: [MapRect], walls: [MapRect], obstacles: [ShelfRect],
                obstaclePolygons: [[Point2]] = [], widthCm: Double, heightCm: Double,
                config: RoomGraph.Config = .init()) {
        self.init(rooms: RoomGraph(units: units, doors: doors, walls: walls, obstacles: obstacles,
                                   obstaclePolygons: obstaclePolygons, widthCm: widthCm, heightCm: heightCm, config: config))
    }

    /// From a built room graph (walkable cells = walkable cells of the room graph)
    public init(rooms g: RoomGraph) {
        widthCm = g.widthCm
        heightCm = g.heightCm
        cellCm = g.cellCm
        cols = g.cols
        rows = g.rows
        state = (0..<(g.cols * g.rows)).map { g.isOpen(index: $0) ? 1 : 0 }
        axis = [Float](repeating: 0, count: g.cols * g.rows)
        rooms = g
        wallMotionFaces = g.wallMotionFaces
        for k in 0..<state.count where state[k] != 0 { walkableIndices.append(k) }
    }

    /// Room-constrained walkable area of the map (units from `StoreMap.roomUnits`); nil when the map has no units.
    public init?(roomsOf map: StoreMap, config: RoomGraph.Config = .init()) {
        guard let g = RoomGraph(map: map, config: config) else { return nil }
        self.init(rooms: g)
    }

    /// Column and row range (inclusive, clipped to the map, widened by one cell) of cells whose centres lie in [minX, maxX] × [minY, maxY] (cm); nil if none
    private func cellRange(minX: Double, maxX: Double, minY: Double, maxY: Double) -> (Int, Int, Int, Int)? {
        guard minX.isFinite, maxX.isFinite, minY.isFinite, maxY.isFinite,
              maxX >= -cellCm, maxY >= -cellCm, minX <= widthCm + cellCm, minY <= heightCm + cellCm else { return nil }
        let i0 = max(Int((max(minX, 0) / cellCm).rounded(.down)) - 1, 0), i1 = min(Int((min(maxX, widthCm) / cellCm).rounded(.up)) + 1, cols - 1)
        let j0 = max(Int((max(minY, 0) / cellCm).rounded(.down)) - 1, 0), j1 = min(Int((min(maxY, heightCm) / cellCm).rounded(.up)) + 1, rows - 1)
        guard i0 <= i1, j0 <= j1 else { return nil }
        return (i0, i1, j0, j1)
    }

    /// Whether cell k is walkable (k = row × cols + column)
    public func isWalkable(index k: Int) -> Bool { k >= 0 && k < state.count && state[k] != 0 }

    public var walkableCellCount: Int { walkableIndices.count }
    /// Walkable area (m²).
    public var walkableAreaM2: Double { Double(walkableIndices.count) * cellCm * cellCm / 10_000 }

    private func index(_ p: Point2) -> Int? {
        let x = p.x / cellCm, y = p.y / cellCm
        guard p.x >= 0, x < Double(cols), p.y >= 0, y < Double(rows) else { return nil }
        return Int(y) * cols + Int(x)
    }

    public func isWalkable(_ p: Point2) -> Bool {
        guard let k = index(p) else { return false }
        return state[k] != 0
    }

    /// Aisle direction (radians, [0, π)) of the cell containing p. nil when not walkable, at a crossing, or in a room (has a room id): no aisle direction prior inside rooms.
    public func axisAngle(at p: Point2) -> Double? {
        guard let k = index(p), state[k] == 2 else { return nil }
        if let g = rooms, g.roomIndex(at: p) != nil { return nil }
        return Double(axis[k])
    }

    /// Whether the straight line from a to b stays inside the walkable area (checked every half cell).
    public func isSegmentClear(from a: Point2, to b: Point2) -> Bool {
        let d = a.distance(to: b)
        let n = max(Int(d / (cellCm * 0.5)), 1)
        for s in 1...n {
            let t = Double(s) / Double(n)
            if !isWalkable(Point2(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)) { return false }
        }
        return true
    }

    /// Checked cell by cell for grid routing. On diagonal moves (including end points) both sides must satisfy A*'s passability rule.
    func isRouteSegmentClear(from a: Point2, to b: Point2) -> Bool {
        GridTraversal.allCells(from: a, to: b, cellCm: cellCm, cols: cols, rows: rows) { state[$0] != 0 }
    }

    /// A uniformly random point in the walkable area. nil when there are no walkable cells.
    func randomPoint(u1: Double, u2: Double, u3: Double) -> Point2? {
        guard !walkableIndices.isEmpty else { return nil }
        let k = walkableIndices[min(Int(u1 * Double(walkableIndices.count)), walkableIndices.count - 1)]
        let i = k % cols, j = k / cols
        return Point2((Double(i) + u2) * cellCm, (Double(j) + u3) * cellCm)
    }

    /// Centre of the walkable cell nearest p, searched within radiusCm; nil if none.
    public func nearestWalkable(to p: Point2, radiusCm: Double) -> Point2? {
        if isWalkable(p) { return p }
        let r = Int((radiusCm / cellCm).rounded(.up))
        guard let k0 = index(Point2(min(max(p.x, 0), widthCm - 1), min(max(p.y, 0), heightCm - 1))) else { return nil }
        let i0 = k0 % cols, j0 = k0 / cols
        var best: Point2?
        var bd = radiusCm
        for dj in -r...r {
            for di in -r...r {
                let i = i0 + di, j = j0 + dj
                guard i >= 0, i < cols, j >= 0, j < rows, state[j * cols + i] != 0 else { continue }
                let c = Point2((Double(i) + 0.5) * cellCm, (Double(j) + 0.5) * cellCm)
                let d = c.distance(to: p)
                if d < bd { bd = d; best = c }
            }
        }
        return best
    }
}
