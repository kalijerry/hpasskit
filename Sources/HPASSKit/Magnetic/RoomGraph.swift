import Foundation

/// Room constraints for "rooms + corridors + doors" maps such as offices: rasterizes unit polygons into room ids, with walls blocking and doorways opening.
///
/// Inputs (all in map coordinates, cm):
/// - units (map.json `units`; `floorPolygons` when absent, see `StoreMap.roomUnits`): each walkable unit gets a room id,
///   non-walkable units (structure, shaft…) and `obstaclePolygons` block;
/// - walls (MapWall): block. Room-scan walls are only about 10 cm thick, thinner than a cell, so each side is widened by `wallMarginCm` across the thickness, keeping walls continuous on the grid;
/// - doors / openings (MapDoor, MapOpening): the door rectangle is the door width along the wall, widened to `doorDepthCm` across it;
///   covered cells are opened (overriding walls) and recorded as doorway cells that connect the rooms on both sides. An IMDF opening is a segment on a unit boundary and is handled the same way;
/// - furniture (MapShelf): blocks after widening by `furnitureMarginCm` on every side (the widened part does not override doorways).
///
/// Positioning uses it for two things: a particle step from one room to another that does not pass through a doorway connecting the two counts as crossing a wall (see
/// `MagneticConfig.roomConstraints`); estimates carry a room id and room confidence (see `MagneticConfig.reportRoom`).
/// IMDF maps have no walls and adjacent units touch directly, so walls rely entirely on this "no room change without a door" rule.
public final class RoomGraph {
    public struct Config {
        public var cellCm: Double = 25
        public var furnitureMarginCm: Double = 15
        /// Widening around wall rectangles (cm). At ≥ 0.75 cell, slanted walls leave no diagonal gaps on the grid either
        public var wallMarginCm: Double = 20
        /// Total doorway depth across the wall (cm): opens the wall gap and reaches about halfway into each room
        public var doorDepthCm: Double = 80
        /// Doorway narrowed on each side along the wall (cm, door frame)
        public var doorInsetCm: Double = 0
        /// In maps with walls, room boundaries without walls count as invisible doors (see step 7 of init)
        public var openSeams = true
        /// Minimum length of an invisible door (cm); shorter gaps are treated as misaligned wall corners
        public var minOpenSeamCm: Double = 60
        public init() {}
    }

    public let config: Config
    public let widthCm: Double
    public let heightCm: Double
    public let cellCm: Double
    public let cols: Int
    public let rows: Int
    /// Units with room ids (walkable units, in input order); room id = index
    public let rooms: [MapUnit]
    /// Labels such as F1, F2 generated only from floor outlines of old maps are not room geometry evidence.
    private(set) var hasExplicitUnits = true
    /// Room ids connected by each door / opening (ascending; a door on the map edge may connect only one room)
    public private(set) var doorRooms: [[Int]] = []
    public let doors: [MapRect]
    let walls: [MapRect]
    let wallMotionFaces: WallMotionFaces

    private var label: [Int32]       // room id, -1 = not in any room (wall gaps, outside the map, non-walkable units)
    private var door: [Int32]        // door id, -1 = not a doorway
    private var open: [Bool]         // walkable

    public init(units: [MapUnit], doors: [MapRect], walls: [MapRect], obstacles: [ShelfRect],
                obstaclePolygons: [[Point2]] = [], widthCm: Double, heightCm: Double, config: Config = .init()) {
        precondition(widthCm > 0 && heightCm > 0 && config.cellCm > 0)
        self.config = config
        self.widthCm = widthCm
        self.heightCm = heightCm
        cellCm = config.cellCm
        cols = Int((widthCm / cellCm).rounded(.up))
        rows = Int((heightCm / cellCm).rounded(.up))
        let n = cols * rows
        label = [Int32](repeating: -1, count: n)
        door = [Int32](repeating: -1, count: n)
        open = [Bool](repeating: false, count: n)
        let walkUnits = units.filter { $0.polygon.count >= 3 && $0.isWalkable }
        rooms = walkUnits
        self.doors = doors
        self.walls = walls
        wallMotionFaces = WallMotionFaces(floor: walkUnits.map(\.polygon), walls: walls, furniture: obstacles,
            obstaclePolygons: units.filter { !$0.isWalkable }.map(\.polygon) + obstaclePolygons,
            wallMargin: config.wallMarginCm, furnitureMargin: config.furnitureMarginCm)

        // 1. Rooms: cell centre inside the polygon (first come first served on overlap)
        for (r, u) in walkUnits.enumerated() {
            forCells(in: bbox(u.polygon)) { k, p in
                if label[k] < 0, pointInPolygon(p, u.polygon) { label[k] = Int32(r); open[k] = true }
            }
        }
        // 2. Non-walkable units, obstaclePolygons
        let blockPolys = units.filter { $0.polygon.count >= 3 && !$0.isWalkable }.map(\.polygon) + obstaclePolygons.filter { $0.count >= 3 }
        for poly in blockPolys {
            forCells(in: bbox(poly)) { k, p in
                if pointInPolygon(p, poly) { open[k] = false; label[k] = -1 }
            }
        }
        // 3. Walls
        for w in walls {
            forCells(in: rectBox(w.center, w.width / 2 + config.wallMarginCm, w.thickness / 2 + config.wallMarginCm, w.rotationDeg)) { k, p in
                if pointInRotatedRect(p, center: w.center, width: w.width, height: w.thickness,
                                      rotationDeg: w.rotationDeg, margin: config.wallMarginCm) { open[k] = false }
            }
        }
        // 4. Doorways: override walls
        let minHalf = cellCm * 0.5 + 0.01
        for (d, dr) in doors.enumerated() {
            let hw = max(dr.width / 2 - config.doorInsetCm, minHalf)
            let hd = max(dr.thickness, config.doorDepthCm) / 2
            forCells(in: rectBox(dr.center, hw, hd, dr.rotationDeg)) { k, p in
                if pointInRotatedRect(p, center: dr.center, width: 2 * hw, height: 2 * hd, rotationDeg: dr.rotationDeg) {
                    open[k] = true
                    door[k] = Int32(d)
                }
            }
        }
        // 5. Furniture: the body always blocks; the widened edge does not override doorways
        let fm = config.furnitureMarginCm
        for o in obstacles {
            let r = o.rotation * Double.pi / 180
            let hw = o.width / 2 + fm, hh = o.height / 2 + fm
            let ex = abs(cos(r)) * hw + abs(sin(r)) * hh, ey = abs(sin(r)) * hw + abs(cos(r)) * hh
            let c = Point2(o.x, o.y)
            forCells(in: (c.x - ex, c.x + ex, c.y - ey, c.y + ey)) { k, p in
                guard open[k], pointInRotatedRect(p, center: c, width: o.width, height: o.height, rotationDeg: o.rotation, margin: fm) else { return }
                if door[k] < 0 || pointInRotatedRect(p, center: c, width: o.width, height: o.height, rotationDeg: o.rotation) { open[k] = false }
            }
        }
        // 6. Which rooms each door connects: room ids of doorway cells; with fewer than two, widen by two more cells outside the door rectangle
        var dr: [[Int]] = []
        for (d, dd) in doors.enumerated() {
            var s = Set<Int>()
            let hw = max(dd.width / 2 - config.doorInsetCm, minHalf)
            let hd = max(dd.thickness, config.doorDepthCm) / 2
            forCells(in: rectBox(dd.center, hw, hd, dd.rotationDeg)) { k, _ in
                if door[k] == Int32(d), label[k] >= 0 { s.insert(Int(label[k])) }
            }
            if s.count < 2 {
                let ext = hd + 2 * cellCm
                forCells(in: rectBox(dd.center, hw, ext, dd.rotationDeg)) { k, p in
                    if label[k] >= 0, pointInRotatedRect(p, center: dd.center, width: 2 * hw, height: 2 * ext, rotationDeg: dd.rotationDeg) {
                        s.insert(Int(label[k]))
                    }
                }
            }
            dr.append(s.sorted())
        }
        doorRooms = dr
        // 7. Room boundaries without walls (open-plan offices): room scanning split one open space into two units with neither a wall nor a door on the boundary.
        //    In maps with walls (room scans), walls decide passability: boundary cells walkable on both sides that form a run (≥ minOpenSeamCm) count as an
        //    invisible door. IMDF maps have no walls and units touch directly; there rooms can still only change through doors (no invisible doors).
        //    2026-11 office: the R3 / R4 boundary has no wall and people walk through it daily; the old rule blocked every particle following them (leave-one-out replay error 1.2 m → 4 m).
        if config.openSeams && !walls.isEmpty {
            var seam = [Int32](repeating: -1, count: n)          // room pair of each boundary cell (index into pairs)
            var pairs: [[Int]] = []
            func pairId(_ a: Int, _ b: Int) -> Int32 {
                let p = [min(a, b), max(a, b)]
                if let i = pairs.firstIndex(of: p) { return Int32(i) }
                pairs.append(p)
                return Int32(pairs.count - 1)
            }
            for j in 0..<rows {
                for i in 0..<cols {
                    let k = j * cols + i
                    guard open[k], label[k] >= 0, door[k] < 0 else { continue }
                    for (di, dj) in [(1, 0), (0, 1)] {
                        let i2 = i + di, j2 = j + dj
                        guard i2 < cols, j2 < rows else { continue }
                        let k2 = j2 * cols + i2
                        guard open[k2], label[k2] >= 0, label[k2] != label[k], door[k2] < 0 else { continue }
                        let pid = pairId(Int(label[k]), Int(label[k2]))
                        seam[k] = pid
                        seam[k2] = pid
                    }
                }
            }
            // Boundary cells of the same room pair are joined into runs by 8-adjacency; a long enough run = one invisible door
            let minCells = max(Int((config.minOpenSeamCm / cellCm).rounded(.up)), 1)
            var visited = [Bool](repeating: false, count: n)
            for k0 in 0..<n where seam[k0] >= 0 && !visited[k0] {
                var comp = [k0], q = [k0]
                visited[k0] = true
                while let k = q.popLast() {
                    let i = k % cols, j = k / cols
                    for dj in -1...1 {
                        for di in -1...1 {
                            let i2 = i + di, j2 = j + dj
                            guard i2 >= 0, i2 < cols, j2 >= 0, j2 < rows else { continue }
                            let k2 = j2 * cols + i2
                            if !visited[k2], seam[k2] == seam[k0] { visited[k2] = true; comp.append(k2); q.append(k2) }
                        }
                    }
                }
                // Run length: one row of cells on each side of the boundary, so half the cell count
                guard (comp.count + 1) / 2 >= minCells else { continue }
                let id = Int32(dr.count)
                dr.append(pairs[Int(seam[k0])])
                for k in comp { door[k] = id }
                openSeams += 1
            }
            doorRooms = dr
        }
    }

    /// Number of invisible doors added in step 7 (room boundaries without walls); they follow the real doors in `doorRooms` (index ≥ `doors.count`)
    public private(set) var openSeams = 0

    /// Builds from the map: units from `roomUnits`, doors = MapDoor + MapOpening, walls = MapWall, furniture = physical shelves (room-scan furniture).
    /// Returns nil without any units (venue aisle maps do not use room constraints).
    public convenience init?(map: StoreMap, config: Config = .init()) {
        let units = map.roomUnits
        guard units.contains(where: { $0.isWalkable && $0.polygon.count >= 3 }) else { return nil }
        self.init(units: units, doors: map.doors, walls: map.walls, obstacles: map.motionObstacles,
                  obstaclePolygons: map.obstacleFloor, widthCm: map.width, heightCm: map.height, config: config)
        hasExplicitUnits = !map.units.isEmpty
    }

    // MARK: Queries

    func index(_ p: Point2) -> Int? {
        let x = p.x / cellCm, y = p.y / cellCm
        guard p.x >= 0, x < Double(cols), p.y >= 0, y < Double(rows) else { return nil }
        return Int(y) * cols + Int(x)
    }

    /// Whether cell k is walkable
    public func isOpen(index k: Int) -> Bool { k >= 0 && k < open.count && open[k] }
    public func isOpen(_ p: Point2) -> Bool { index(p).map { open[$0] } ?? false }

    /// Room id (index into rooms) of the cell containing p; nil for wall gaps, outside the map and non-walkable units
    public func roomIndex(at p: Point2) -> Int? {
        // Cells blocked by walls and furniture (open = false) are not in a room: the wall / furniture steps do not clear label (door connectivity and nearest room still use it)
        guard let k = index(p), label[k] >= 0, open[k] else { return nil }
        return Int(label[k])
    }

    private static let coastRoomCategories: Set<String> = ["room", "kitchen", "office", "conferenceroom"]
    private static let maxCoastRoomCoverage = 0.05

    /// Counts only native field cells whose centres lie in the room's walkable area; coverage extended through doors by interpolation does not count as room survey.
    func unsurveyedRoomIndices(in field: MagneticFieldMap) -> Set<Int> {
        guard hasExplicitUnits else { return [] }
        var total = [Int](repeating: 0, count: rooms.count)
        var mapped = total
        for j in 0..<field.rows {
            for i in 0..<field.cols {
                let p = Point2((Double(i) + 0.5) * field.cellCm, (Double(j) + 0.5) * field.cellCm)
                guard field.contains(p), let r = roomIndex(at: p),
                      Self.coastRoomCategories.contains(rooms[r].category), pointInPolygon(p, rooms[r].polygon) else { continue }
                total[r] += 1
                let k = j * field.cols + i
                if field.cells[k] != nil && field.sigmas[k] != nil { mapped[r] += 1 }
            }
        }
        return Set(total.indices.filter { total[$0] > 0 && Double(mapped[$0]) <= Self.maxCoastRoomCoverage * Double(total[$0]) })
    }

    /// Room id (map.json unit id) of the cell containing p
    public func roomId(at p: Point2) -> String? { roomIndex(at: p).map { rooms[$0].id } }

    /// Which door's doorway the cell containing p belongs to (index into doors)
    public func doorIndex(at p: Point2) -> Int? {
        guard let k = index(p), door[k] >= 0 else { return nil }
        return Int(door[k])
    }

    /// Room containing p; when p is in a wall gap / doorway without a room id, take the nearest cell with a room id within radiusCm
    public func nearestRoomIndex(to p: Point2, radiusCm: Double) -> Int? {
        if let r = roomIndex(at: p) { return r }
        guard let k0 = index(Point2(min(max(p.x, 0), widthCm - 1), min(max(p.y, 0), heightCm - 1))) else { return nil }
        let i0 = k0 % cols, j0 = k0 / cols, rr = Int((radiusCm / cellCm).rounded(.up))
        var best: Int?, bd = radiusCm
        for dj in -rr...rr {
            for di in -rr...rr {
                let i = i0 + di, j = j0 + dj
                guard i >= 0, i < cols, j >= 0, j < rows else { continue }
                let k = j * cols + i
                guard label[k] >= 0, open[k] else { continue }
                let d = Point2((Double(i) + 0.5) * cellCm, (Double(j) + 0.5) * cellCm).distance(to: p)
                if d < bd { bd = d; best = Int(label[k]) }
            }
        }
        return best
    }

    /// Room ids connected to room r by a door (ascending)
    public func neighbours(ofRoom r: Int) -> [Int] {
        var s = Set<Int>()
        for d in doorRooms where d.contains(r) { for x in d where x != r { s.insert(x) } }
        return s.sorted()
    }

    /// Whether walking straight from a to b "changes room without passing a doorway connecting the two rooms".
    ///
    /// Takes a point every 1/4 cell. On every room id change (skipping wall gap / doorway cells without ids in between), a doorway cell must be touched between the last point of the previous room
    /// and the first point of the new room (inclusive), and that door must connect the two rooms (doors connecting only one room are not strict).
    public func crossesWithoutDoor(from a: Point2, to b: Point2) -> Bool {
        guard let ka = index(a) else { return false }
        var last = Int(label[ka])
        var seen: [Int32] = door[ka] >= 0 ? [door[ka]] : []
        let d = a.distance(to: b)
        let n = max(Int((d / (cellCm * 0.25)).rounded(.up)), 1)
        var prevK = ka
        for s in 1...n {
            let t = Double(s) / Double(n)
            guard let k = index(Point2(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)) else { continue }
            if k == prevK { continue }
            prevK = k
            let r = Int(label[k]), dk = door[k]
            if dk >= 0 && !seen.contains(dk) { seen.append(dk) }
            guard r >= 0 else { continue }
            if last >= 0 && r != last {
                let ok = seen.contains { dd in
                    let rs = doorRooms[Int(dd)]
                    return rs.count < 2 || (rs.contains(last) && rs.contains(r))
                }
                if !ok { return true }
            }
            last = r
            seen = dk >= 0 ? [dk] : []
        }
        return false
    }

    /// Whether walking straight from a to b "changes room without passing a doorway connecting the two rooms".
    ///
    /// Checks every cell in order of traversal. Only grazing a cell corner does not count as passing a side door. Consecutive rooms must be passed through a door connecting them.
    /// When either end is inside a doorway without a room id, the door's room connections are checked too.
    func routeCrossesWithoutDoor(from a: Point2, to b: Point2) -> Bool {
        guard let start = index(a) else {
            // With one mapped endpoint, trace from that endpoint in either direction.
            guard index(b) != nil else { return false }
            return routeCrossesWithoutDoor(from: b, to: a)
        }
        let target: Point2
        if let end = index(b) {
            guard end != start else { return false }
            target = b
        } else {
            target = clippedEndpoint(from: a, toward: b)
            guard let end = index(target), end != start else { return false }
        }
        // Room information for edge doors may be incomplete; keep the lenient rule used when only 0 or 1 rooms are recognized.
        func connects(_ id: Int32, to room: Int32) -> Bool {
            let rooms = doorRooms[Int(id)]
            return rooms.count < 2 || rooms.contains(Int(room))
        }
        var previous = start, lastRoom = label[start]
        var doorsSinceRoom: [Int32] = []
        return !GridTraversal.allCells(from: a, to: target, cellCm: cellCm, cols: cols, rows: rows,
                                       includeCornerSides: false) { k in
            let r = label[k], d = door[k]
            let previousRoom = label[previous], previousDoor = door[previous]
            previous = k
            if r < 0, d >= 0 {
                if previousRoom >= 0, !connects(d, to: previousRoom) { return false }
                if previousRoom < 0, previousDoor >= 0, previousDoor != d {
                    let from = doorRooms[Int(previousDoor)], to = doorRooms[Int(d)]
                    if from.count >= 2, to.count >= 2, !from.contains(where: to.contains) { return false }
                }
            } else if r >= 0, previousRoom < 0, previousDoor >= 0, !connects(previousDoor, to: r) {
                return false
            }
            if d >= 0, doorsSinceRoom.last != d { doorsSinceRoom.append(d) }
            guard r >= 0 else { return true }
            if lastRoom >= 0, r != lastRoom,
               !doorsSinceRoom.contains(where: { connects($0, to: lastRoom) && connects($0, to: r) }) {
                return false
            }
            lastRoom = r
            doorsSinceRoom.removeAll(keepingCapacity: true)
            if d >= 0 { doorsSinceRoom.append(d) }
            return true
        }
    }

    /// Arrival targets can lie just outside the raster. Check the mapped part of the segment
    /// for closed room boundaries; no room labels exist past the point where it exits.
    private func clippedEndpoint(from inside: Point2, toward outside: Point2) -> Point2 {
        guard outside.x.isFinite, outside.y.isFinite else { return inside }
        let dx = outside.x - inside.x, dy = outside.y - inside.y
        let right = (Double(cols).nextDown * cellCm).nextDown
        let bottom = (Double(rows).nextDown * cellCm).nextDown
        func exitFraction(_ start: Double, _ delta: Double, _ limit: Double) -> Double {
            if delta > 0 { return (limit - start) / delta }
            if delta < 0 { return -start / delta }
            return 1
        }
        let t = max(0, min(1, exitFraction(inside.x, dx, right), exitFraction(inside.y, dy, bottom)))
        return Point2(min(max(inside.x + t * dx, 0), right), min(max(inside.y + t * dy, 0), bottom))
    }

    // MARK: Internals

    private func bbox(_ poly: [Point2]) -> (Double, Double, Double, Double) {
        (poly.map(\.x).min()!, poly.map(\.x).max()!, poly.map(\.y).min()!, poly.map(\.y).max()!)
    }

    /// Bounding box of a rotated rectangle (centre, half length hw, half width hh, angle)
    private func rectBox(_ c: Point2, _ hw: Double, _ hh: Double, _ rotDeg: Double) -> (Double, Double, Double, Double) {
        let r = rotDeg * Double.pi / 180
        let ex = abs(cos(r)) * hw + abs(sin(r)) * hh, ey = abs(sin(r)) * hw + abs(cos(r)) * hh
        return (c.x - ex, c.x + ex, c.y - ey, c.y + ey)
    }

    /// Calls body(k, cell centre) for cells whose centres fall inside the bounding box (clipped to the map)
    private func forCells(in box: (Double, Double, Double, Double), _ body: (Int, Point2) -> Void) {
        let (minX, maxX, minY, maxY) = box
        guard minX.isFinite, maxX.isFinite, minY.isFinite, maxY.isFinite,
              maxX >= -cellCm, maxY >= -cellCm, minX <= widthCm + cellCm, minY <= heightCm + cellCm else { return }
        let i0 = max(Int((max(minX, 0) / cellCm).rounded(.down)) - 1, 0), i1 = min(Int((min(maxX, widthCm) / cellCm).rounded(.up)) + 1, cols - 1)
        let j0 = max(Int((max(minY, 0) / cellCm).rounded(.down)) - 1, 0), j1 = min(Int((min(maxY, heightCm) / cellCm).rounded(.up)) + 1, rows - 1)
        guard i0 <= i1, j0 <= j1 else { return }
        for j in j0...j1 {
            for i in i0...i1 { body(j * cols + i, Point2((Double(i) + 0.5) * cellCm, (Double(j) + 0.5) * cellCm)) }
        }
    }
}
