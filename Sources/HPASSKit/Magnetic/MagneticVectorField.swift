import Foundation

/// Map-frame three-axis magnetic field (map +x, map +y, up; µT) on a 12.5 cm node lattice.
///
/// The production map package carries this beside the scalar `MagneticFieldMap`, so the
/// three-axis sequence matcher can run on the phone. Values are bilinear inside a patch
/// only when the survey builder marked that patch as supported: four adjacent nodes with
/// values do not imply that the same surveys covered all four corners.
///
/// The builder ports `tools/lab/vector_continuous_field.py` (ContinuousField): each short
/// registered survey edge contributes its interpolated value at a perpendicular projection
/// with a compact transverse kernel, surveys are averaged with equal weight, and a node or
/// patch needs at least two supporting surveys.
public struct MagneticVectorField: Equatable {
    public static let cellCm = 12.5
    public let columns: Int
    public let rows: Int
    /// Row-major node values. Zero where no patch uses the node.
    let nodes: [SIMD3<Double>]
    /// (rows - 1) × (columns - 1) patch flags, row-major.
    let supported: [Bool]

    init?(columns: Int, rows: Int, nodes: [SIMD3<Double>], supported: [Bool]) {
        guard columns >= 2, rows >= 2, rows <= 1_000_000 / columns,
              nodes.count == rows * columns, supported.count == (rows - 1) * (columns - 1),
              nodes.allSatisfy({ $0.x.isFinite && $0.y.isFinite && $0.z.isFinite }) else { return nil }
        self.columns = columns
        self.rows = rows
        self.nodes = nodes
        self.supported = supported
    }

    public var supportedPatchCount: Int { supported.lazy.filter { $0 }.count }
    /// Supported area in m².
    public var supportedAreaM2: Double { Double(supportedPatchCount) * Self.cellCm * Self.cellCm / 10_000 }

    public func matches(widthCm: Double, heightCm: Double) -> Bool {
        ceil(widthCm / Self.cellCm) == Double(columns) && ceil(heightCm / Self.cellCm) == Double(rows)
    }

    /// Interpolated field, or nil outside supported patches. No extrapolation.
    public func sample(_ p: Point2) -> SIMD3<Double>? { segmented?.sample(p) }

    /// True when `p` (map cm) lies inside a supported patch, i.e. at least two surveys cover it.
    /// Node (i, j) sits at ((i + 0.5)·cell, (j + 0.5)·cell); patch (i, j) spans nodes i…i+1, j…j+1.
    public func supports(_ p: Point2) -> Bool {
        guard p.x.isFinite, p.y.isFinite else { return false }
        let fx = p.x / Self.cellCm - 0.5, fy = p.y / Self.cellCm - 0.5
        guard fx >= 0, fy >= 0 else { return false }
        let i = Int(fx), j = Int(fy)
        guard i < columns - 1, j < rows - 1 else { return false }
        return supported[j * (columns - 1) + i]
    }

    /// The matcher's view of the same lattice.
    var segmented: SegmentedVectorField? {
        SegmentedVectorField(columns: columns, rows: rows, nodes: nodes, supported: supported)
    }

    /// Node indices used by at least one supported patch, ascending.
    var usedNodeIndices: [Int] {
        var used = [Bool](repeating: false, count: nodes.count)
        for j in 0..<(rows - 1) {
            for i in 0..<(columns - 1) where supported[j * (columns - 1) + i] {
                let a = j * columns + i
                used[a] = true; used[a + 1] = true; used[a + columns] = true; used[a + columns + 1] = true
            }
        }
        return used.indices.filter { used[$0] }
    }
}

// MARK: - Builder

extension MagneticVectorField {
    static let maxEdgeCm = 45.0
    static let radiusCm = 65.0
    static let minSessions = 2
    static let endpointCapCm = 18.75
    static let projectionEps = 1e-9

    /// One registered survey sample: map position (cm) and map-frame field (µT).
    public struct Sample: Equatable {
        public var p: Point2
        public var field: SIMD3<Double>
        public init(p: Point2, field: SIMD3<Double>) { self.p = p; self.field = field }
    }

    /// Build from surveys → continuous tracks → samples. `walkable` must use 12.5 cm cells.
    /// Returns nil when no patch has two supporting surveys.
    static func build(surveys: [[[Sample]]], walkable: WalkableMap) -> MagneticVectorField? {
        guard walkable.cellCm == cellCm else { return nil }
        let cols = walkable.cols, rows = walkable.rows
        guard cols >= 2, rows >= 2, cols * rows <= 1_000_000 else { return nil }
        let size = cols * rows
        var hazard = [Bool](repeating: false, count: size)
        for k in 0..<size { hazard[k] = !walkable.isWalkable(index: k) }
        let riskRadius = Int(ceil(max(maxEdgeCm, radiusCm) / cellCm)) + 1
        let risk = dilate(hazard, cols: cols, rows: rows, radius: riskRadius)
        let stencil = Int(ceil((radiusCm + maxEdgeCm / 2) / cellCm))
        let ctx = Context(walkable: walkable, cols: cols, rows: rows, risk: risk, stencil: stencil)

        var sums = [SIMD3<Double>](repeating: .zero, count: size)
        var surveyCount = [Int](repeating: 0, count: size)
        var patchSurveys = [Int](repeating: 0, count: (rows - 1) * (cols - 1))
        for survey in surveys {
            var s = [SIMD3<Double>](repeating: .zero, count: size)
            var w = [Double](repeating: 0, count: size)
            for track in survey { ctx.accumulate(track, sums: &s, weights: &w) }
            var contributed = [Bool](repeating: false, count: size)
            for k in 0..<size where w[k] > 0 {
                sums[k] += s[k] / w[k]
                surveyCount[k] += 1
                contributed[k] = true
            }
            for j in 0..<(rows - 1) {
                for i in 0..<(cols - 1) {
                    let a = j * cols + i
                    if contributed[a] && contributed[a + 1] && contributed[a + cols] && contributed[a + cols + 1] {
                        patchSurveys[j * (cols - 1) + i] += 1
                    }
                }
            }
        }
        for k in 0..<size {
            if surveyCount[k] >= minSessions { sums[k] /= Double(surveyCount[k]) } else { sums[k] = .zero }
        }
        var patches = patchSurveys.map { $0 >= minSessions }
        let corners = [(0, 0), (1, 0), (0, 1), (1, 1)]
        let edges = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)]
        for j in 0..<(rows - 1) {
            for i in 0..<(cols - 1) where patches[j * (cols - 1) + i] {
                let a = j * cols + i
                guard hazard[a] || hazard[a + 1] || hazard[a + cols] || hazard[a + cols + 1] else { continue }
                let v = corners.map { Point2((Double(i + $0.0) + 0.5) * cellCm, (Double(j + $0.1) + 0.5) * cellCm) }
                patches[j * (cols - 1) + i] = edges.allSatisfy { walkable.vectorMotionIsClear(from: v[$0.0], to: v[$0.1]) }
            }
        }
        guard patches.contains(true),
              var field = MagneticVectorField(columns: cols, rows: rows, nodes: sums, supported: patches) else { return nil }
        // Store only values that a supported patch can read.
        var trimmed = [SIMD3<Double>](repeating: .zero, count: size)
        for k in field.usedNodeIndices { trimmed[k] = sums[k] }
        field = MagneticVectorField(columns: cols, rows: rows, nodes: trimmed, supported: patches)!
        return field
    }

    /// Square safety margin around hazard cells (and the map boundary).
    static func dilate(_ mask: [Bool], cols: Int, rows: Int, radius: Int) -> [Bool] {
        // Padding outside the map counts as no hazard, matching numpy's constant False pad.
        let w = cols + 2 * radius, h = rows + 2 * radius
        var integral = [Int](repeating: 0, count: (w + 1) * (h + 1))
        for y in 0..<h {
            var row = 0
            for x in 0..<w {
                let sx = x - radius, sy = y - radius
                if sx >= 0, sx < cols, sy >= 0, sy < rows, mask[sy * cols + sx] { row += 1 }
                integral[(y + 1) * (w + 1) + x + 1] = integral[y * (w + 1) + x + 1] + row
            }
        }
        let size = 2 * radius + 1
        var out = [Bool](repeating: false, count: cols * rows)
        for y in 0..<rows {
            for x in 0..<cols {
                // Window in padded coordinates is [x, x + size) × [y, y + size).
                let x0 = x, y0 = y, x1 = x + size, y1 = y + size
                let s = integral[y1 * (w + 1) + x1] - integral[y0 * (w + 1) + x1]
                    - integral[y1 * (w + 1) + x0] + integral[y0 * (w + 1) + x0]
                out[y * cols + x] = s > 0
            }
        }
        return out
    }

    private struct Context {
        let walkable: WalkableMap
        let cols: Int
        let rows: Int
        let risk: [Bool]
        let stencil: Int

        func nearHazard(_ p: Point2) -> Bool {
            let x = min(Int((p.x / cellCm).rounded(.down)), cols - 1)
            let y = min(Int((p.y / cellCm).rounded(.down)), rows - 1)
            return risk[y * cols + x]
        }

        func accumulate(_ track: [Sample], sums: inout [SIMD3<Double>], weights: inout [Double]) {
            guard !track.isEmpty else { return }
            guard track.allSatisfy({ $0.p.x.isFinite && $0.p.y.isFinite && $0.field.x.isFinite
                                     && $0.field.y.isFinite && $0.field.z.isFinite }) else { return }
            var data: [Sample] = []
            for s in track where data.last.map({ $0.p != s.p }) ?? true { data.append(s) }
            func inBounds(_ p: Point2) -> Bool {
                p.x >= 0 && p.y >= 0 && p.x <= walkable.widthCm && p.y <= walkable.heightCm
            }
            let n = data.count - 1
            guard n >= 1 else { return }
            var usable = [Bool](repeating: false, count: n)
            for i in 0..<n {
                let a = data[i].p, b = data[i + 1].p
                let sq = (b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y)
                guard inBounds(a), inBounds(b), sq > 1e-12, sq <= maxEdgeCm * maxEdgeCm else { continue }
                usable[i] = (nearHazard(a) || nearHazard(b)) ? walkable.vectorMotionIsClear(from: a, to: b) : true
            }
            for i in 0..<n where usable[i] {
                let capStart = !(i > 0 && usable[i - 1])
                let capEnd = !(i + 1 < n && usable[i + 1])
                let nextIndex = min(i + 2, data.count - 1)
                let next = Point2(data[nextIndex].p.x - data[i + 1].p.x, data[nextIndex].p.y - data[i + 1].p.y)
                splat(data[i], data[i + 1], next: next, capStart: capStart, capEnd: capEnd, sums: &sums, weights: &weights)
            }
        }

        func splat(_ s: Sample, _ e: Sample, next: Point2, capStart: Bool, capEnd: Bool,
                   sums: inout [SIMD3<Double>], weights: inout [Double]) {
            let origin = s.p
            let edge = Point2(e.p.x - origin.x, e.p.y - origin.y)
            let mx = Int(((origin.x + edge.x / 2) / cellCm).rounded(.down))
            let my = Int(((origin.y + edge.y / 2) / cellCm).rounded(.down))
            let sqLen = edge.x * edge.x + edge.y * edge.y
            let length = sqLen.squareRoot()
            let nextNorm = (next.x * next.x + next.y * next.y).squareRoot()
            let turnTolerance = projectionEps * nextNorm
            let r2 = radiusCm * radiusCm
            for di in -stencil...stencil {
                for dj in -stencil...stencil {
                    let i = mx + di, j = my + dj
                    guard i >= 0, i < cols, j >= 0, j < rows else { continue }
                    let k = j * cols + i
                    let node = Point2((Double(i) + 0.5) * cellCm, (Double(j) + 0.5) * cellCm)
                    guard walkable.isWalkable(index: k), node.x <= walkable.widthCm, node.y <= walkable.heightCm else { continue }
                    let dx = node.x - origin.x, dy = node.y - origin.y
                    let fraction = (dx * edge.x + dy * edge.y) / sqLen
                    let bounded = min(max(fraction, 0), 1)
                    let px = dx - bounded * edge.x, py = dy - bounded * edge.y
                    let squared = px * px + py * py
                    let excess = abs(fraction - bounded) * length
                    let afterTurn = (node.x - e.p.x) * next.x + (node.y - e.p.y) * next.y
                    let atEnd = abs(fraction - 1) * length <= projectionEps
                    let interior = !capEnd
                    let corner = interior && fraction > 1 && excess > projectionEps && afterTurn < -turnTolerance
                    let duplicate = interior && atEnd && abs(afterTurn) <= turnTolerance
                    let hasCap = (fraction < 0 && capStart) || (fraction > 1 && capEnd)
                    let onRun = (excess <= projectionEps && !duplicate) || corner || (hasCap && excess < endpointCapCm)
                    guard onRun, squared < r2 else { continue }
                    let target = Point2(origin.x + bounded * edge.x, origin.y + bounded * edge.y)
                    let capDistance = corner ? 0 : excess
                    let base = (1 - squared / r2) * (1 - capDistance / endpointCapCm)
                    let weight = base * base
                    if risk[k] && !walkable.vectorMotionIsClear(from: node, to: target) { continue }
                    let value = s.field + bounded * (e.field - s.field)
                    sums[k] += weight * value
                    weights[k] += weight
                }
            }
        }
    }
}

// MARK: - Production input

extension MagneticVectorField {
    /// Office-sized room maps only (the matcher's limit is 1000 m² of bounding box).
    public static let maxAreaCm2 = 1_000.0 * 10_000

    /// The 12.5 cm room raster with exact wall / door / obstacle crossing checks.
    static func walkable(for map: StoreMap) -> WalkableMap? {
        guard map.crosses.isEmpty, map.width * map.height <= maxAreaCm2 else { return nil }
        var config = RoomGraph.Config()
        config.cellCm = cellCm
        guard var w = WalkableMap(roomsOf: map, config: config), w.walkableCellCount > 0 else { return nil }
        w.vectorMotionGeometry = .init(walls: map.walls, doors: map.doors, obstacles: map.motionObstacles,
                                       obstaclePolygons: map.obstacleFloor)
        return w
    }

    /// Registered survey tracks from the route export: kept, non-deleted segments of eligible sessions,
    /// placed with each segment's current transform. A row without vector columns breaks the track.
    public static func surveys(from export: SurveySegmentExport, excluding: Set<String> = []) -> [[[Sample]]] {
        guard export.vectorFrame == SurveyMagneticVectors.frame else { return [] }
        var order: [String] = []
        var bySession: [String: [[Sample]]] = [:]
        for seg in export.segments where !seg.deleted && seg.vectorReferenceEligible == true && !excluding.contains(seg.session) {
            let t = seg.current
            let rad = (t?.rotDeg ?? 0) * .pi / 180
            var tracks: [[Sample]] = [[]]
            for row in seg.raw {
                guard row.count >= 7 else { if !tracks[tracks.count - 1].isEmpty { tracks.append([]) }; continue }
                var p = Point2(row[0], row[1])
                if let t {
                    let c = cos(rad), s = sin(rad)
                    let x = p.x - t.pivotX, y = p.y - t.pivotY
                    p = Point2(t.pivotX + x * c - y * s + t.dx, t.pivotY + x * s + y * c + t.dy)
                }
                let f = SurveySegments.MapMagneticVector(x: row[4], y: row[5], up: row[6]).rotated(rad)
                tracks[tracks.count - 1].append(Sample(p: p, field: SIMD3(f.x, f.y, f.up)))
            }
            tracks.removeAll { $0.count < 2 }
            guard !tracks.isEmpty else { continue }
            if bySession[seg.session] == nil { order.append(seg.session) }
            bySession[seg.session, default: []] += tracks
        }
        return order.map { bySession[$0]! }
    }

    /// Production build used by hpass-build. nil for store maps, large maps or too little overlap.
    public static func build(map: StoreMap, export: SurveySegmentExport, excluding: Set<String> = []) -> MagneticVectorField? {
        guard let w = walkable(for: map) else { return nil }
        let surveys = surveys(from: export, excluding: excluding)
        guard surveys.count >= minSessions else { return nil }
        return build(surveys: surveys, walkable: w)
    }
}

// MARK: - Package section

extension MagneticVectorField {
    /// f32 cell size, u32 columns, u32 rows, u32 supported patch count, patch indices (u32),
    /// then 3 × i16 (0.01 µT) for every node a supported patch uses, in ascending node order.
    public func encoded() -> Data {
        var d = Data()
        func put<T: FixedWidthInteger>(_ v: T) { withUnsafeBytes(of: v.littleEndian) { d.append(contentsOf: $0) } }
        put(Float32(Self.cellCm).bitPattern)
        put(UInt32(columns)); put(UInt32(rows))
        let patchIndices = supported.indices.filter { supported[$0] }
        put(UInt32(patchIndices.count))
        for k in patchIndices { put(UInt32(k)) }
        for k in usedNodeIndices {
            for v in [nodes[k].x, nodes[k].y, nodes[k].z] { put(UInt16(bitPattern: MapPackage.q(v))) }
        }
        return d
    }

    public static func decoded(_ data: Data) throws -> MagneticVectorField {
        var r = MapPackage.Reader(data)
        let cell = Double(Float32(bitPattern: try r.int()))
        let cols = Int(try r.int() as UInt32), rows = Int(try r.int() as UInt32)
        guard cell == cellCm, cols >= 2, rows >= 2, rows <= 1_000_000 / cols else {
            throw MapPackage.PackageError.badFormat("3-axis map size")
        }
        let n = Int(try r.int() as UInt32)
        let patchCount = (rows - 1) * (cols - 1)
        guard n <= patchCount else { throw MapPackage.PackageError.badFormat("3-axis map cell count") }
        var supported = [Bool](repeating: false, count: patchCount)
        for _ in 0..<n {
            let k = Int(try r.int() as UInt32)
            guard k < patchCount else { throw MapPackage.PackageError.badFormat("3-axis map cell index out of range") }
            supported[k] = true
        }
        let nodes = [SIMD3<Double>](repeating: .zero, count: rows * cols)
        guard var field = MagneticVectorField(columns: cols, rows: rows, nodes: nodes, supported: supported) else {
            throw MapPackage.PackageError.badFormat("3-axis map")
        }
        var values = nodes
        for k in field.usedNodeIndices {
            var v = [Double](repeating: 0, count: 3)
            for i in 0..<3 { v[i] = Double(Int16(bitPattern: try r.int())) / 100 }
            values[k] = SIMD3(v[0], v[1], v[2])
        }
        field = MagneticVectorField(columns: cols, rows: rows, nodes: values, supported: supported)!
        return field
    }
}

// MARK: - Debug export

extension MagneticVectorField {
    /// {"cellCm", "columns", "rows", "patches": [index], "nodes": [[index, x, y, up]]} for offline comparison.
    public func debugJSON() throws -> Data {
        struct Out: Encodable {
            let cellCm: Double
            let columns: Int
            let rows: Int
            let patches: [Int]
            let nodes: [[Double]]
        }
        let out = Out(cellCm: Self.cellCm, columns: columns, rows: rows,
                      patches: supported.indices.filter { supported[$0] },
                      nodes: usedNodeIndices.map { [Double($0), nodes[$0].x, nodes[$0].y, nodes[$0].z] })
        return try JSONEncoder().encode(out)
    }
}
