import Foundation

/// Fuses multiple sessions (piecewise surveys) into one magnetic map; used in the cloud (hpass-build on GitHub Actions).
///
/// Each session's positions are already aligned to the same venue map (start + aisle snapping); the hard part is that **the overall field level differs each time**
/// (measured 10–16 µT between two visits of the same place). The phone aligns each new session to existing data, so errors propagate as sessions accumulate;
/// here everything is solved at once:
///
/// 1. per-cell means for each session separately;
/// 2. pairwise: with common cells ≥ minCommonCells, one equation "oᵢ − oⱼ = median difference" (weight = √common cells);
/// 3. weighted least squares per connected component, with the session holding the most samples in each component as reference (offset 0);
/// 4. each session minus its own offset is accumulated into one map.
///
/// Sessions without enough overlap with any other (isolated pieces) cannot be aligned: they are still added, but flagged in the report (survey an overlapping stretch).
public final class MultiSessionFusion {
    public struct SessionInfo: Codable {
        public var name: String
        public var samples: Int
        public var cells: Int
        /// Removed offset (µT): |B|, Bz, Bh
        public var offset: [Double]
        /// Connected component (0 = the largest)
        public var component: Int
        /// Sessions with enough overlap (common cell counts)
        public var overlaps: [String: Int]
        public var warnings: [String]
    }

    public struct Result {
        public var field: MagneticFieldMap
        public var builder: MagneticFieldBuilder
        public var sessions: [SessionInfo]
        public var components: Int
        public var tracks: [[(tMs: Int64, p: Point2)]]
        /// Samples of each session (time, position, field with offset removed), for quality screening
        public var samples: [[(tMs: Int64, p: Point2, f: MagneticFeature)]]
        /// Build report of each session (alignment, drop reasons, samples accumulated, removed offset, warnings), same kind as the single-session SurveyMapBuilder.add report
        public var reports: [SurveySessionReport] = []
    }

    public let map: StoreMap
    public var minCommonCells = 20
    /// Minimum common cells under the relaxed rule (used only when two sessions would otherwise be disconnected)
    public var weakMinCommonCells = 4
    public var weakMaxMadUT = 4.0
    public var cellCm = 50.0

    public init(map: StoreMap) { self.map = map }

    /// - filters: which sample times to use per session (quality screening result; nil = all)
    /// - corrections: tag-anchored track correction per session (TagTrajectoryCorrector; nil = none)
    /// - rigid: multi-pass mutual alignment correction per session (SessionRegistration; nil = none), applied as a whole after alignment
    public func fuse(_ sessions: [SurveySession], filters: [((Int64) -> Bool)?]? = nil,
                     corrections: [((Int64) -> Point2)?]? = nil,
                     rigid: [SessionRegistration.Rigid?]? = nil,
                     edits: [SurveySegments.SessionEdits?]? = nil,
                     includeVectorFrames: Bool = false) -> Result {
        // 1. Each session: align, compute samples, per-session statistics
        var prepared: [(rep: SurveySessionReport, samples: [(Point2, MagneticFeature)], snap: MagneticFieldBuilder.Snapshot)] = []
        for (si, s) in sessions.enumerated() {
            let b = SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: map.crosses, cellCm: cellCm)
            b.includeVectorFrames = includeVectorFrames
            if let fs = filters, si < fs.count { b.sampleFilter = fs[si] }
            if let cs = corrections, si < cs.count { b.correction = cs[si] }
            // Manual segment edits (segments dragged / deleted on the dashboard): deleted segments are unused; moved ones use the manual position instead of automatic alignment
            let ed: SurveySegments.SessionEdits? = edits.flatMap { si < $0.count ? $0[si] : nil }
            if let ed {
                let prev = b.sampleFilter
                b.sampleFilter = { t in !ed.deleted(t) && (prev?(t) ?? true) }
            }
            var (rep, samples) = b.prepare(s)
            let r: SessionRegistration.Rigid? = rigid.flatMap { si < $0.count ? $0[si] : nil }.flatMap { $0.isIdentity ? nil : $0 }
            if r != nil || ed != nil {
                func place(_ p: Point2, _ t: Int64) -> Point2 { ed?.pinned(t)?.apply(p) ?? r?.apply(p) ?? p }
                samples = zip(rep.sampleTimes, samples).map { (place($1.0, $0), $1.1) }
                rep.track = rep.track.filter { !(ed?.deleted($0.tMs) ?? false) }.map { ($0.tMs, place($0.p, $0.tMs)) }
            }
            let own = MagneticFieldBuilder(widthCm: map.width, heightCm: map.height, cellCm: cellCm)
            for (p, f) in samples { _ = own.add(position: p, feature: f) }
            prepared.append((rep, samples, own.snapshot()))
        }
        let n = prepared.count
        // 2. Pairwise offset differences
        func pair(_ i: Int, _ j: Int, minCount: Int) -> (d: [Double], common: Int, mad: Double)? {
            let a = prepared[i].snap, b = prepared[j].snap
            var diffs: [[Double]] = [[], [], []]
            for k in a.counts.indices where a.counts[k] >= minCount && b.counts[k] >= minCount {
                for c in 0..<3 { diffs[c].append(a.means[k * 3 + c] - b.means[k * 3 + c]) }
            }
            guard !diffs[0].isEmpty else { return nil }
            // With an even count take the mean of the two middle values: pair(i, j) = −pair(j, i), so the result is independent of session order
            func median(_ x: [Double]) -> Double {
                let s = x.sorted(), h = s.count / 2
                return s.count % 2 == 1 ? s[h] : (s[h - 1] + s[h]) / 2
            }
            let med = diffs.map(median)
            return (med, diffs[0].count, median(diffs[0].map { abs($0 - med[0]) }))
        }
        var edges: [(i: Int, j: Int, d: [Double], w: Double, common: Int)] = []
        for i in 0..<n {
            for j in (i + 1)..<max(n, i + 1) where j < n {
                guard let p = pair(i, j, minCount: 5), p.common >= minCommonCells else { continue }
                edges.append((i, j, p.d, Double(p.common).squareRoot(), p.common))
            }
        }
        // Not enough overlap: connect under a relaxed rule (≥ 2 samples per cell, ≥ weakMinCommonCells cells) with low weight.
        // Unaligned, two sessions differ by 10–16 µT overall, far worse than a slightly coarser offset estimate.
        // Connectivity is judged on normal edges only (not on relaxed edges already added), so which relaxed edges are added does not depend on session order
        var strongRoot = Array(0..<n)
        func root(_ x: Int) -> Int { var x = x; while strongRoot[x] != x { x = strongRoot[x] }; return x }
        for e in edges { let a = root(e.i), b = root(e.j); if a != b { strongRoot[max(a, b)] = min(a, b) } }
        for i in 0..<n {
            for j in (i + 1)..<max(n, i + 1) where j < n && root(i) != root(j) {
                // With few cells, require the per-cell differences to agree closely (median absolute deviation ≤ weakMaxMadUT); disagreement means the positions do not really match
                guard let p = pair(i, j, minCount: 2), p.common >= weakMinCommonCells, p.mad <= weakMaxMadUT else { continue }
                edges.append((i, j, p.d, Double(p.common).squareRoot() * 0.5, p.common))
            }
        }
        // 3. Connected components
        var comp = [Int](repeating: -1, count: n)
        var comps: [[Int]] = []
        for s in 0..<n where comp[s] < 0 {
            var stack = [s], members: [Int] = []
            comp[s] = comps.count
            while let x = stack.popLast() {
                members.append(x)
                for e in edges where e.i == x || e.j == x {
                    let y = e.i == x ? e.j : e.i
                    if comp[y] < 0 { comp[y] = comps.count; stack.append(y) }
                }
            }
            comps.append(members)
        }
        // Sort components by sample count: the largest is number 0
        let order = comps.indices.sorted { comps[$0].reduce(0) { $0 + prepared[$1].samples.count } > comps[$1].reduce(0) { $0 + prepared[$1].samples.count } }
        var remap = [Int](repeating: 0, count: comps.count)
        for (newIdx, old) in order.enumerated() { remap[old] = newIdx }
        // Weighted least squares per component (reference = session with most samples, offset fixed at 0)
        var offsets = [[Double]](repeating: [0, 0, 0], count: n)
        for members in comps where members.count > 1 {
            let ref = members.max { prepared[$0].samples.count < prepared[$1].samples.count }!
            let unknown = members.filter { $0 != ref }
            let idx = Dictionary(uniqueKeysWithValues: unknown.enumerated().map { ($1, $0) })
            let m = unknown.count
            for c in 0..<3 {
                var A = [Double](repeating: 0, count: m * m), rhs = [Double](repeating: 0, count: m)
                for e in edges where members.contains(e.i) {
                    // oᵢ − oⱼ = d
                    let w = e.w
                    let ii = idx[e.i], jj = idx[e.j]
                    if let ii { A[ii * m + ii] += w; rhs[ii] += w * e.d[c] }
                    if let jj { A[jj * m + jj] += w; rhs[jj] -= w * e.d[c] }
                    if let ii, let jj { A[ii * m + jj] -= w; A[jj * m + ii] -= w }
                }
                for k in 0..<m { A[k * m + k] += 1e-6 }          // numerical stability
                guard let L = MagneticFieldBuilder.cholesky(A, m) else { continue }
                let x = MagneticFieldBuilder.cholSolve(L, m, rhs)
                for (s, k) in idx { offsets[s][c] = x[k] }
            }
        }
        // 4. Remove offsets and accumulate
        let builder = MagneticFieldBuilder(widthCm: map.width, heightCm: map.height, cellCm: cellCm)
        var infos: [SessionInfo] = []
        var reports: [SurveySessionReport] = []
        for (s, p) in prepared.enumerated() {
            let o = MagneticFeature(total: offsets[s][0], vertical: offsets[s][1], horizontal: offsets[s][2])
            var used = 0
            for (pt, f) in p.samples where builder.add(position: pt, feature: f - o) { used += 1 }
            var ov: [String: Int] = [:]
            for e in edges where e.i == s || e.j == s { ov[prepared[e.i == s ? e.j : e.i].rep.name] = e.common }
            var w = p.rep.warnings
            if p.samples.isEmpty { w.append(L("fusion.noSamples", "No usable samples (check the start point and heading)")) }
            else if ov.isEmpty && n > 1 { w.append(L("fusion.isolated", "Not enough overlap with any other session (< {0} common cells), so the overall offset cannot be aligned: survey an aisle that overlaps a neighbouring piece", minCommonCells)) }
            var rp = p.rep
            rp.samplesUsed = used
            rp.offsetUT = comps[comp[s]].count > 1 ? o : nil
            rp.warnings = w
            reports.append(rp)
            infos.append(SessionInfo(name: p.rep.name, samples: p.samples.count,
                                     cells: p.snap.counts.filter { $0 >= 5 }.count,
                                     offset: offsets[s].map { ($0 * 100).rounded() / 100 },
                                     component: remap[comp[s]], overlaps: ov, warnings: w))
        }
        return Result(field: builder.build(), builder: builder, sessions: infos, components: comps.count,
                      tracks: prepared.map(\.rep.track),
                      samples: prepared.enumerated().map { s, p in
                          let o = MagneticFeature(total: offsets[s][0], vertical: offsets[s][1], horizontal: offsets[s][2])
                          return zip(p.rep.sampleTimes, p.samples).map { ($0, $1.0, $1.1 - o) }
                      },
                      reports: reports)
    }
}
