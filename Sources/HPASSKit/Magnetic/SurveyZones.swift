import Foundation

/// Survey zones: cut the store's aisles into areas that can be surveyed in one go (by default about 1.2 km of walking ≈ 25 minutes per zone),
/// assign one automatically each time survey mode starts; after fusion, compute each zone's progress from the paint and say which zone to do next.
///
/// - aisles are first cut into pieces ≤ pieceCm (main aisles crossing the whole store fall into several zones along the way);
/// - recursively bisect by piece centres (along the more spread-out direction, halving by walking length) until each zone ≤ targetLaneCm,
///   giving spatially compact zones; zones are numbered by position top to bottom, left to right;
/// - next zone: finish one that was started (≥ startedFraction) first; otherwise the one nearest the surveyed part (overlap is needed to align the overall field offset);
///   if nothing has been surveyed, the one nearest to me;
/// - zone entry: while a zone is barely surveyed, give the nearest surveyed place to it: enter from there and first walk 10–20 m along surveyed aisles.
public struct SurveyZones {
    public struct Piece: Codable, Equatable {
        public var corridor: String
        public var t0: Double
        public var t1: Double
        public var a: Point2
        public var b: Point2
        public var widthCm: Double
    }

    public struct Zone: Codable {
        public var id: Int
        public var name: String
        public var pieces: [Piece]
        public var laneCm: Double
        public var center: Point2
        public var corridors: Set<String> { Set(pieces.map(\.corridor)) }
    }

    public struct Status: Codable {
        public var id: Int
        public var name: String
        public var fraction: Double
        public var remainingCm: Double
        public var totalCm: Double
        public var done: Bool
    }

    public let zones: [Zone]
    public let planner: SurveyPlanner
    public var doneFraction = 0.85
    public var startedFraction = 0.15

    public init(crosses: [CrossSegment], radiusCm: Double = 40, targetLaneCm: Double = 120_000, pieceCm: Double = 1500) {
        planner = SurveyPlanner(crosses: crosses, radiusCm: radiusCm)
        var lanesPer: [String: Int] = [:]
        for l in planner.lanes { lanesPer[l.corridor, default: 0] += 1 }
        var items: [(piece: Piece, w: Double, c: Point2)] = []
        for c in crosses {
            guard let nl = lanesPer[c.code] else { continue }
            let len = c.a.distance(to: c.b)
            let n = max(Int((len / pieceCm).rounded(.up)), 1)
            for k in 0..<n {
                let t0 = Double(k) / Double(n), t1 = Double(k + 1) / Double(n)
                let a = c.a + (c.b - c.a) * t0, b = c.a + (c.b - c.a) * t1
                items.append((Piece(corridor: c.code, t0: t0, t1: t1, a: a, b: b, widthCm: c.lineWidth),
                              len / Double(n) * Double(nl), Point2((a.x + b.x) / 2, (a.y + b.y) / 2)))
            }
        }
        var groups: [[Int]] = []
        func split(_ idx: [Int]) {
            let total = idx.reduce(0) { $0 + items[$1].w }
            guard total > targetLaneCm * 1.15, idx.count > 1 else { groups.append(idx); return }
            let xs = idx.map { items[$0].c.x }, ys = idx.map { items[$0].c.y }
            let byX = (xs.max()! - xs.min()!) >= (ys.max()! - ys.min()!)
            let sorted = idx.sorted { byX ? items[$0].c.x < items[$1].c.x : items[$0].c.y < items[$1].c.y }
            let parts = Int((total / targetLaneCm).rounded(.up))
            let leftShare = Double(parts / 2) / Double(parts)
            var acc = 0.0, cut = 1
            for (i, k) in sorted.enumerated() {
                acc += items[k].w
                if acc >= total * leftShare { cut = max(1, min(i + 1, sorted.count - 1)); break }
            }
            split(Array(sorted[..<cut])); split(Array(sorted[cut...]))
        }
        if !items.isEmpty { split(Array(items.indices)) }
        var zs: [Zone] = groups.map { g in
            let w = g.reduce(0) { $0 + items[$1].w }
            let cx = g.reduce(0) { $0 + items[$1].c.x * items[$1].w } / max(w, 1)
            let cy = g.reduce(0) { $0 + items[$1].c.y * items[$1].w } / max(w, 1)
            return Zone(id: 0, name: "", pieces: g.map { items[$0].piece }, laneCm: w, center: Point2(cx, cy))
        }
        // Numbering: rows of 10 m from top to bottom, left to right within a row
        zs.sort { (Int($0.center.y / 1000), $0.center.x) < (Int($1.center.y / 1000), $1.center.x) }
        for i in zs.indices { zs[i].id = i + 1; zs[i].name = L("zones.name", "Zone {0}", i + 1) }
        zones = zs
    }

    public func zone(_ id: Int?) -> Zone? { zones.first { $0.id == id } }

    /// This zone's walking lanes (cut by pieces)
    public func lanes(_ z: Zone) -> [SurveyPlanner.Lane] {
        var out: [SurveyPlanner.Lane] = []
        let byCorridor = Dictionary(grouping: planner.lanes, by: \.corridor)
        for p in z.pieces {
            for l in byCorridor[p.corridor] ?? [] {
                out.append(.init(corridor: l.corridor, a: l.a + (l.b - l.a) * p.t0, b: l.a + (l.b - l.a) * p.t1, side: l.side))
            }
        }
        return out
    }

    /// Plan the next stretch within this zone only
    public func planner(for z: Zone) -> SurveyPlanner { SurveyPlanner(lanes: lanes(z)) }

    public func status(_ paint: CoveragePaint) -> [Status] {
        zones.map { z in
            let ls = lanes(z)
            let total = ls.reduce(0) { $0 + $1.length }
            let rem = ls.reduce(0) { $0 + planner.remainingCm($1, paint) }
            let f = total > 0 ? 1 - rem / total : 1
            return Status(id: z.id, name: z.name, fraction: f, remainingCm: rem, totalCm: total, done: f >= doneFraction)
        }
    }

    /// The surveyed place nearest to the zone (an entry while the zone is barely surveyed); nil if nothing has been surveyed
    public func entry(_ z: Zone, paint: CoveragePaint, stride: Int = 2) -> Point2? {
        var best: (Point2, Double)?
        for j in Swift.stride(from: 0, to: paint.rows, by: stride) {
            for i in Swift.stride(from: 0, to: paint.cols, by: stride) {
                let k = j * paint.cols + i
                guard paint.counts[k] > 0 else { continue }
                let q = Point2((Double(i) + 0.5) * paint.cellCm, (Double(j) + 0.5) * paint.cellCm)
                let d = z.pieces.map { Self.segDist(q, $0.a, $0.b) }.min() ?? .infinity
                if best == nil || d < best!.1 { best = (q, d) }
            }
        }
        return best?.0
    }

    /// The next zone to survey
    public func next(_ paint: CoveragePaint, from pos: Point2? = nil) -> Int? {
        let st = status(paint)
        let todo = st.filter { !$0.done }
        guard !todo.isEmpty else { return nil }
        if let s = todo.filter({ $0.fraction >= startedFraction }).max(by: { $0.fraction < $1.fraction }) { return s.id }
        if paint.paintedCells > 0 {
            var best: (Int, Double)?
            for s in todo {
                guard let z = zone(s.id), let e = entry(z, paint: paint, stride: 4) else { continue }
                let d = z.pieces.map { Self.segDist(e, $0.a, $0.b) }.min() ?? .infinity
                if best == nil || d < best!.1 { best = (s.id, d) }
            }
            if let b = best { return b.0 }
        }
        if let p = pos {
            return todo.min { a, b in
                (zone(a.id)?.center.distance(to: p) ?? .infinity) < (zone(b.id)?.center.distance(to: p) ?? .infinity)
            }?.id
        }
        return todo.first?.id
    }

    public static func segDist(_ p: Point2, _ a: Point2, _ b: Point2) -> Double {
        let d = b - a, l2 = d.x * d.x + d.y * d.y
        guard l2 > 1e-6 else { return p.distance(to: a) }
        let t = min(max(((p.x - a.x) * d.x + (p.y - a.y) * d.y) / l2, 0), 1)
        return p.distance(to: a + d * t)
    }
}
