import Foundation

/// Survey route planning: splits each aisle into "lanes" by width (one along each side of a wide aisle, plus a centre lane for very wide ones, one lane for narrow aisles),
/// computes from the paint how much of each lane is done, and gives "which stretch to walk next" and the remaining work.
///
/// Next stretch = the nearest unfinished lane (enter from its end closer to me and walk to the other end). Greedy, not globally shortest,
/// but recomputed after every stretch, so it walks smoothly in practice and copes with route changes midway.
public struct SurveyPlanner {
    public struct Lane {
        public var corridor: String
        public var a: Point2
        public var b: Point2
        /// Position in the aisle: -1 left / 0 centre / 1 right (relative to the a→b direction)
        public var side: Int
        public var length: Double { a.distance(to: b) }
    }

    public struct Next {
        public var lane: Lane
        /// Which end to enter and which end to walk to
        public var from: Point2
        public var to: Point2
        /// Unpainted length of this lane (cm)
        public var remainingCm: Double
    }

    public let lanes: [Lane]
    /// Aisles wider than this are walked along both sides (the circle is 80 cm across; one pass down the middle does not paint it all)
    public static let wideCm = 100.0

    public init(crosses: [CrossSegment], radiusCm: Double) {
        var out: [Lane] = []
        for c in crosses {
            let d = c.b - c.a
            let len = d.length
            guard len > 150, c.lineWidth >= 50 else { continue }
            let n = Point2(-d.y / len, d.x / len)
            let half = c.lineWidth / 2
            var offs: [(Double, Int)] = []
            if c.lineWidth > Self.wideCm {
                offs = [(half - radiusCm, 1), (-(half - radiusCm), -1)]
                if c.lineWidth > 4 * radiusCm { offs.append((0, 0)) }
            } else {
                offs = [(0, 0)]
            }
            for (o, side) in offs { out.append(Lane(corridor: c.code, a: c.a + n * o, b: c.b + n * o, side: side)) }
        }
        lanes = out
    }

    init(lanes: [Lane]) { self.lanes = lanes }

    /// Only plan these aisles (survey area)
    public func restricted(to corridors: Set<String>) -> SurveyPlanner {
        SurveyPlanner(lanes: lanes.filter { corridors.contains($0.corridor) })
    }

    /// Unpainted length of a lane (cm)
    public func remainingCm(_ l: Lane, _ p: CoveragePaint) -> Double { unpainted(l, p).0 }

    /// Checks a point every 50 cm along the lane for paint: returns (unpainted length, unpainted points)
    private func unpainted(_ l: Lane, _ p: CoveragePaint) -> (Double, [Point2]) {
        let n = max(Int(l.length / 50), 1)
        var pts: [Point2] = []
        for k in 0...n {
            let t = Double(k) / Double(n)
            let q = Point2(l.a.x + (l.b.x - l.a.x) * t, l.a.y + (l.b.y - l.a.y) * t)
            let i = Int(q.x / p.cellCm), j = Int(q.y / p.cellCm)
            guard i >= 0, j >= 0, i < p.cols, j < p.rows else { continue }
            let idx = j * p.cols + i
            if p.mask[idx] && p.counts[idx] == 0 { pts.append(q) }
        }
        return (Double(pts.count) * l.length / Double(n + 1), pts)
    }

    /// Total unpainted length of all lanes (cm)
    public func remainingCm(_ p: CoveragePaint) -> Double {
        lanes.reduce(0) { $0 + unpainted($1, p).0 }
    }

    /// Next stretch: the lane nearest pos with ≥ 1 m unpainted
    public func next(from pos: Point2, paint p: CoveragePaint) -> Next? {
        var best: (Next, Double)?
        for l in lanes {
            let (rem, pts) = unpainted(l, p)
            guard rem >= 100, let first = pts.first, let last = pts.last else { continue }
            // Enter from the end of the unpainted part closer to me
            let dFirst = first.distance(to: pos), dLast = last.distance(to: pos)
            let (from, to) = dFirst <= dLast ? (first, last) : (last, first)
            let d = min(dFirst, dLast)
            if best == nil || d < best!.1 { best = (Next(lane: l, from: from, to: to, remainingCm: rem), d) }
        }
        return best?.0
    }
}
