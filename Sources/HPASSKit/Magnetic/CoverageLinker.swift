import Foundation

/// State of each small piece (1 m by default) in survey progress.
public enum CoverageState: UInt8 {
    /// Not surveyed yet.
    case none
    /// Walked in one direction only: walk it once more the other way (`CoverageLinker` never produces this; callers overlay it from one-way records).
    case partial
    /// Surveyed, but still an isolated stretch: not connected to other surveyed stretches through a junction.
    case isolated
    /// Surveyed and linked to other surveyed stretches (sharing a crossing / T junction, surveyed near the junction on both sides).
    case linked
}

/// Decides whether surveyed aisle stretches are linked to each other.
///
/// Method:
/// 1. consecutive surveyed pieces on each aisle form a stretch;
/// 2. find junctions between aisles (segments intersect, or one aisle's end point lies on another, tolerance `junctionTolCm`);
/// 3. if both sides of a junction have surveyed stretches within `reachCm`, merge the two stretches into one group;
/// 4. a group with two or more stretches is "linked", a single one is "isolated".
///
/// Once everything is surveyed and connected, all surveyed stretches become `linked`.
public enum CoverageLinker {

    public static func link(crosses: [CrossSegment], done: [[Bool]], binCm: Double,
                            junctionTolCm: Double = 80, reachCm: Double = 150) -> [[CoverageState]] {
        precondition(crosses.count == done.count, "done must have one entry per aisle")
        // 1. Stretches
        var runOfBin: [[Int]] = done.map { [Int](repeating: -1, count: $0.count) }
        var runs: [(corridor: Int, from: Int, to: Int)] = []
        for (i, bins) in done.enumerated() {
            var k = 0
            while k < bins.count {
                guard bins[k] else { k += 1; continue }
                var e = k
                while e + 1 < bins.count && bins[e + 1] { e += 1 }
                for b in k...e { runOfBin[i][b] = runs.count }
                runs.append((i, k, e))
                k = e + 1
            }
        }
        // Union-find
        var parent = Array(0..<runs.count)
        func find(_ x: Int) -> Int {
            var r = x
            while parent[r] != r { r = parent[r] }
            var c = x
            while parent[c] != r { let n = parent[c]; parent[c] = r; c = n }
            return r
        }
        func union(_ a: Int, _ b: Int) { let ra = find(a), rb = find(b); if ra != rb { parent[ra] = rb } }

        /// Surveyed stretches on aisle i within reachCm of along-aisle position s (cm).
        func runsNear(_ i: Int, _ s: Double) -> Set<Int> {
            let bins = done[i]
            guard !bins.isEmpty else { return [] }
            let lo = max(Int(((s - reachCm) / binCm).rounded(.down)), 0)
            let hi = min(Int(((s + reachCm) / binCm).rounded(.down)), bins.count - 1)
            guard lo <= hi else { return [] }
            var out = Set<Int>()
            for b in lo...hi where runOfBin[i][b] >= 0 { out.insert(runOfBin[i][b]) }
            return out
        }

        // 2–3. Junctions
        for i in 0..<crosses.count {
            for j in (i + 1)..<crosses.count {
                guard let (si, sj) = junction(crosses[i], crosses[j], tol: junctionTolCm) else { continue }
                let a = runsNear(i, si), b = runsNear(j, sj)
                for x in a { for y in b { union(x, y) } }
            }
        }

        // 4. Stretches per group
        var groupSize: [Int: Int] = [:]
        for r in 0..<runs.count { groupSize[find(r), default: 0] += 1 }
        return done.enumerated().map { i, bins in
            bins.indices.map { b -> CoverageState in
                let r = runOfBin[i][b]
                guard r >= 0 else { return .none }
                return (groupSize[find(r)] ?? 1) >= 2 ? .linked : .isolated
            }
        }
    }

    /// Junction of two aisles: returns the along-aisle positions (cm) of the junction on each aisle. nil when the closest distance between the segments exceeds the tolerance.
    static func junction(_ a: CrossSegment, _ b: CrossSegment, tol: Double) -> (Double, Double)? {
        let d1 = Point2(a.b.x - a.a.x, a.b.y - a.a.y), d2 = Point2(b.b.x - b.a.x, b.b.y - b.a.y)
        let l1 = d1.length, l2 = d2.length
        guard l1 > 1, l2 > 1 else { return nil }
        // Parallel (or nearly parallel) aisles do not intersect
        let cross = d1.cross(d2) / (l1 * l2)
        if abs(cross) < 0.05 { return nil }
        // Intersection parameters of the two infinite lines
        let r = Point2(b.a.x - a.a.x, b.a.y - a.a.y)
        let denom = d1.cross(d2)
        let t = r.cross(d2) / denom          // a.a + t·d1
        let u = r.cross(d1) / denom          // b.a + u·d2
        // Clamp the parameters to the segments, then check the clamped points are close enough (T junctions within tolerance and touching ends count)
        let tc = min(max(t, 0), 1), uc = min(max(u, 0), 1)
        let pa = Point2(a.a.x + d1.x * tc, a.a.y + d1.y * tc)
        let pb = Point2(b.a.x + d2.x * uc, b.a.y + d2.y * uc)
        guard pa.distance(to: pb) <= tol else { return nil }
        return (tc * l1, uc * l2)
    }
}
