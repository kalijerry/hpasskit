import Foundation

/// A* on the walkable grid: fallback when the aisle graph is missing (room scans) or disconnected.
///
/// 8-neighbourhood, no diagonal moves clipping the corner of a non-walkable cell; the cell path is then "straightened"
/// (connect directly from the current point to the farthest visible next point), giving very few vertices.
///
/// Clearance from walls / furniture (2026-12-09: measured routes hugged wall corners, door frames and furniture edges): first compute each cell's distance to the nearest non-walkable cell,
/// then penalize each A* step by how close it is to obstacles (closer within `desiredClearanceCm` costs more), so routes naturally run down the middle of corridors and doorways;
/// straightening may not get closer to obstacles than the A* path either, or it would hug the corners again.
public struct GridRouter {
    public let walkable: WalkableMap
    /// How far (cm) to search outwards when the start / end is not on a walkable cell
    public var snapRadiusCm: Double = 400
    /// Desired minimum distance from walls / furniture (cm). Closer cells cost more; 0 = no clearance, plain shortest path
    public var desiredClearanceCm: Double = 90
    /// Extra cost of a cell right next to an obstacle (relative to cell length). 2 = one cell along a wall counts as three
    public var clearanceWeight: Double = 2

    /// Distance (cm) from each cell to the nearest non-walkable cell (or map edge); 0 for non-walkable cells
    let clearance: [Float]

    public init(walkable: WalkableMap) {
        self.walkable = walkable
        clearance = Self.distanceField(walkable)
    }

    /// Two-pass chamfer distance transform (orthogonal 1, diagonal √2, in cells), then times cell size.
    static func distanceField(_ w: WalkableMap) -> [Float] {
        let cols = w.cols, rows = w.rows
        let inf = Float.greatestFiniteMagnitude / 4
        var d = [Float](repeating: inf, count: cols * rows)
        for k in 0..<(cols * rows) where !w.isWalkable(index: k) { d[k] = 0 }
        let diag = Float(2.0.squareRoot())
        // The map edge counts as an obstacle: edge cells are 0.5 cell from it
        func at(_ i: Int, _ j: Int) -> Float { (i < 0 || j < 0 || i >= cols || j >= rows) ? -0.5 : d[j * cols + i] }
        for j in 0..<rows {
            for i in 0..<cols {
                let k = j * cols + i
                guard d[k] > 0 else { continue }
                d[k] = min(d[k], at(i - 1, j) + 1, at(i, j - 1) + 1, at(i - 1, j - 1) + diag, at(i + 1, j - 1) + diag)
            }
        }
        for j in stride(from: rows - 1, through: 0, by: -1) {
            for i in stride(from: cols - 1, through: 0, by: -1) {
                let k = j * cols + i
                guard d[k] > 0 else { continue }
                d[k] = min(d[k], at(i + 1, j) + 1, at(i, j + 1) + 1, at(i + 1, j + 1) + diag, at(i - 1, j + 1) + diag)
            }
        }
        let cell = Float(w.cellCm)
        return d.map { $0 * cell }
    }

    /// Distance (cm) from the cell containing the point to obstacles; 0 outside the map
    func clearance(at p: Point2) -> Double {
        let cell = walkable.cellCm
        let i = Int((p.x / cell).rounded(.down)), j = Int((p.y / cell).rounded(.down))
        guard i >= 0, j >= 0, i < walkable.cols, j < walkable.rows else { return 0 }
        return Double(clearance[j * walkable.cols + i])
    }

    /// Closest distance (cm) to obstacles along a segment (sampled every half cell)
    func minClearance(from a: Point2, to b: Point2) -> Double {
        let n = max(Int(a.distance(to: b) / (walkable.cellCm * 0.5)), 1)
        var m = Double.infinity
        for s in 0...n {
            let t = Double(s) / Double(n)
            m = min(m, clearance(at: a + (b - a) * t))
        }
        return m
    }

    /// Cost multiplier per cm for entering a cell c (cm) from obstacles
    private func stepFactor(_ c: Float) -> Double {
        guard desiredClearanceCm > 0, clearanceWeight > 0 else { return 1 }
        let short = max(0, desiredClearanceCm - Double(c)) / desiredClearanceCm
        return 1 + clearanceWeight * short * short
    }

    /// Minimum clearance to keep when straightening a → b: no closer than the original path (where the path itself is narrow, e.g. doorways, follow it), and never more than the desired clearance.
    /// Half a cell of tolerance: sample points on cell edges can be off by one cell.
    private func shortcutOK(_ a: Point2, _ b: Point2, needCm: Double) -> Bool {
        guard isSegmentClear(from: a, to: b) else { return false }
        guard desiredClearanceCm > 0 else { return true }
        return minClearance(from: a, to: b) >= min(needCm, desiredClearanceCm) - walkable.cellCm * 0.5
    }

    private struct Entry { var f: Double; var g: Double; var k: Int }

    /// Adjacent IMDF units may both be marked walkable yet only be passable through the door connecting them.
    func isSegmentClear(from a: Point2, to b: Point2) -> Bool {
        walkable.isRouteSegmentClear(from: a, to: b)
            && !(walkable.rooms?.routeCrossesWithoutDoor(from: a, to: b) ?? false)
    }

    /// Returns the straightened polyline (start and end snapped to walkable cells); nil when unreachable.
    public func path(from a: Point2, to b: Point2) -> [Point2]? {
        guard a.x.isFinite, a.y.isFinite, b.x.isFinite, b.y.isFinite else { return nil }
        guard let s = walkable.nearestWalkable(to: a, radiusCm: snapRadiusCm),
              let g = walkable.nearestWalkable(to: b, radiusCm: snapRadiusCm) else { return nil }
        // A direct line (no closer to obstacles than the two ends) is the best path; open areas need no A* work arrays for the whole map.
        if shortcutOK(s, g, needCm: min(clearance(at: s), clearance(at: g))) { return [s, g] }
        let cols = walkable.cols, rows = walkable.rows, cell = walkable.cellCm
        func idx(_ p: Point2) -> Int {
            min(max(Int(p.x / cell), 0), cols - 1) + min(max(Int(p.y / cell), 0), rows - 1) * cols
        }
        func center(_ k: Int) -> Point2 { Point2((Double(k % cols) + 0.5) * cell, (Double(k / cols) + 0.5) * cell) }
        let sk = idx(s), gk = idx(g)

        let gi = gk % cols, gj = gk / cols
        func h(_ k: Int) -> Double {
            let dx = Double(abs(k % cols - gi)), dy = Double(abs(k / cols - gj))
            return (dx + dy + (2.0.squareRoot() - 2) * min(dx, dy)) * cell
        }
        var best = [Double](repeating: .infinity, count: cols * rows)
        var prev = [Int32](repeating: -1, count: cols * rows)
        var heap = RouteBinaryHeap<Entry> { l, r in l.f != r.f ? l.f < r.f : l.k < r.k }
        best[sk] = 0
        heap.push(Entry(f: h(sk), g: 0, k: sk))
        let diag = 2.0.squareRoot() * cell
        var found = false
        while let e = heap.pop() {
            if e.g > best[e.k] { continue }
            if e.k == gk { found = true; break }
            let ci = e.k % cols, cj = e.k / cols
            for dj in -1...1 {
                for di in -1...1 where di != 0 || dj != 0 {
                    let ni = ci + di, nj = cj + dj
                    guard ni >= 0, ni < cols, nj >= 0, nj < rows else { continue }
                    let nk = nj * cols + ni
                    guard walkable.isWalkable(index: nk) else { continue }
                    if di != 0 && dj != 0 {
                        guard walkable.isWalkable(index: cj * cols + ni),
                              walkable.isWalkable(index: nj * cols + ci) else { continue }
                    }
                    let ng = e.g + (di != 0 && dj != 0 ? diag : cell) * stepFactor(clearance[nk])
                    if ng < best[nk] - 1e-9 {
                        if let rooms = walkable.rooms, rooms.routeCrossesWithoutDoor(from: center(e.k), to: center(nk)) {
                            continue
                        }
                        best[nk] = ng
                        prev[nk] = Int32(e.k)
                        heap.push(Entry(f: ng + h(nk), g: ng, k: nk))
                    }
                }
            }
        }
        guard found else { return nil }
        // Keep the first and last cell centres. If a snapped point sits in a cell corner, the segment to the next cell centre may differ from the centre line A* checked.
        var pts = [g]
        var k = gk
        while k != sk {
            pts.append(center(k))
            k = Int(prev[k])
        }
        pts.append(center(sk))
        pts.append(s)
        pts.reverse()

        // Straighten: connect as far as possible from the current point, but this piece may not get closer to obstacles than the A* path (between i…j)
        let clr = pts.map { clearance(at: $0) }
        var out: [Point2] = [pts[0]]
        var i = 0
        while i < pts.count - 1 {
            var j = pts.count - 1
            while j > i + 1 {
                let need = clr[i...j].min() ?? 0
                if shortcutOK(pts[i], pts[j], needCm: need) { break }
                j -= 1
            }
            guard j > i, isSegmentClear(from: pts[i], to: pts[j]) else { return nil }
            out.append(pts[j])
            i = j
        }
        return out
    }
}
