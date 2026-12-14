import Foundation

/// Mapping route "segments": each survey pass is split into segments at turns / by length; each segment can be dragged, rotated or deleted by hand on the dashboard,
/// and is coloured by "does its field agree with other routes where they overlap" (gray = no overlap with other routes, cannot be verified; green = agrees; yellow = somewhat off; red = disagrees).
///
/// Principle (the same idea as route colouring in commercial magnetic mapping tools; see docs/survey-route-consistency.md):
/// the field is a function of position, so two walks over the same place should read the same (after removing the phone's overall bias). A single route has nothing to compare with → gray;
/// a second route over the same place can be compared: agree → both green; disagree → at least one is drawn in the wrong place (start off, heading off, ARKit drift),
/// and both turn yellow / red; when a third route arrives, those agreeing with the majority go back to green and the wrong one stays red: this is "yellow / red appearing on the second related route".
public enum SurveySegments {

    // MARK: Segmentation

    /// Segmentation parameters
    public struct SplitConfig {
        /// Turn detection: direction difference of chords this long (cm) before and after above turnDeg counts as a turn
        public var chordCm = 150.0
        public var turnDeg = 55.0
        /// Minimum segment length (cm); shorter ones merge into the previous segment
        public var minCm = 300.0
        /// Maximum segment length (cm): long straight walks are split too, so ARKit's accumulated drift along a long corridor can be fixed piece by piece
        public var maxCm = 2000.0
        /// Split where the track breaks (time gap, ms)
        public var gapMs: Int64 = 3000
        public init() {}
    }

    /// Time range of a segment (inclusive; consecutive segments join end to end, samples belong to the segment with t0 ≤ t < next t0)
    public struct Span: Codable, Equatable {
        public var t0Ms: Int64
        public var t1Ms: Int64
        public var lengthCm: Double
        public init(t0Ms: Int64, t1Ms: Int64, lengthCm: Double) { self.t0Ms = t0Ms; self.t1Ms = t1Ms; self.lengthCm = lengthCm }
    }

    /// Splits one pass's track (time-ordered, about 10 Hz) into segments. Deterministic: the same track always gives the same segments.
    public static func split(_ track: [(tMs: Int64, p: Point2)], config: SplitConfig = SplitConfig()) -> [Span] {
        guard let first = track.first, let last = track.last else { return [] }
        // 1. Take a point every 25 cm of distance (points while standing still do not count)
        var pts: [(t: Int64, p: Point2, s: Double)] = [(first.tMs, first.p, 0)]
        var gaps: [Int64] = []          // breaks: time of the later point
        for i in track.indices.dropFirst() {
            let a = track[i - 1], b = track[i]
            if b.tMs - a.tMs > config.gapMs || a.p.distance(to: b.p) > 300 { gaps.append(b.tMs); pts.append((b.tMs, b.p, pts.last!.s)); continue }
            let d = pts.last!.p.distance(to: b.p)
            if d >= 25 { pts.append((b.tMs, b.p, pts.last!.s + d)) }
        }
        let total = pts.last!.s
        // 2. Turns: direction difference of the chordCm chords before and after each point
        func index(atS s: Double) -> Int {
            var lo = 0, hi = pts.count - 1
            while lo < hi { let m = (lo + hi) / 2; if pts[m].s < s { lo = m + 1 } else { hi = m } }
            return lo
        }
        var turn = [Double](repeating: 0, count: pts.count)
        for i in pts.indices {
            let s = pts[i].s
            guard s - config.chordCm >= 0, s + config.chordCm <= total else { continue }
            let a = pts[index(atS: s - config.chordCm)].p, b = pts[i].p, c = pts[index(atS: s + config.chordCm)].p
            let h1 = atan2(b.y - a.y, b.x - a.x), h2 = atan2(c.y - b.y, c.x - b.x)
            var d = abs(h2 - h1) * 180 / .pi
            if d > 180 { d = 360 - d }
            turn[i] = d
        }
        // Take the local maximum at turns
        var cuts: [(t: Int64, s: Double)] = []
        var i = 0
        while i < pts.count {
            guard turn[i] >= config.turnDeg else { i += 1; continue }
            var j = i, best = i
            while j + 1 < pts.count && turn[j + 1] >= config.turnDeg { j += 1; if turn[j] > turn[best] { best = j } }
            cuts.append((pts[best].t, pts[best].s))
            i = j + 1
        }
        for g in gaps { if let k = pts.firstIndex(where: { $0.t >= g }) { cuts.append((pts[k].t, pts[k].s)) } }
        cuts.sort { $0.s < $1.s }
        // 3. Drop cut points too close (< minCm from the previous cut / start), and those too close to the end
        var kept: [(t: Int64, s: Double)] = []
        for c in cuts where c.s - (kept.last?.s ?? 0) >= config.minCm && total - c.s >= config.minCm { kept.append(c) }
        // 4. Split segments that are too long evenly
        var bounds: [(t: Int64, s: Double)] = [(first.tMs, 0)] + kept + [(last.tMs, total)]
        var out: [(t: Int64, s: Double)] = [bounds[0]]
        for k in 1..<bounds.count {
            let a = bounds[k - 1], b = bounds[k]
            let n = Int(((b.s - a.s) / config.maxCm).rounded(.up))
            if n > 1 {
                for m in 1..<n {
                    let s = a.s + (b.s - a.s) * Double(m) / Double(n)
                    out.append((pts[index(atS: s)].t, s))
                }
            }
            out.append(b)
        }
        bounds = out
        var spans: [Span] = []
        for k in 1..<bounds.count where bounds[k].t > bounds[k - 1].t {
            spans.append(Span(t0Ms: bounds[k - 1].t, t1Ms: bounds[k].t, lengthCm: bounds[k].s - bounds[k - 1].s))
        }
        if spans.isEmpty { spans = [Span(t0Ms: first.tMs, t1Ms: last.tMs, lengthCm: total)] }
        return spans
    }

    // MARK: Manual edits

    /// Rigid edit of a segment: p' = pivot + R(rot)(p − pivot) + shift, applied to the position "before multi-pass alignment"
    /// (hand-placed segments stay fixed; automatic alignment no longer moves them)
    public struct Edit: Codable, Equatable {
        public var session: String
        public var t0Ms: Int64
        public var t1Ms: Int64
        public var dx: Double = 0
        public var dy: Double = 0
        public var rotDeg: Double = 0
        public var pivotX: Double = 0
        public var pivotY: Double = 0
        /// Deleted: this segment's field stays out of the map
        public var deleted: Bool? = nil
        public var updatedMs: Int64? = nil

        public init(session: String, t0Ms: Int64, t1Ms: Int64, dx: Double = 0, dy: Double = 0, rotDeg: Double = 0,
                    pivotX: Double = 0, pivotY: Double = 0, deleted: Bool? = nil) {
            self.session = session; self.t0Ms = t0Ms; self.t1Ms = t1Ms; self.dx = dx; self.dy = dy; self.rotDeg = rotDeg
            self.pivotX = pivotX; self.pivotY = pivotY; self.deleted = deleted
        }

        enum CodingKeys: String, CodingKey { case session, t0Ms, t1Ms, dx, dy, rotDeg, pivotX, pivotY, deleted, updatedMs }
        /// Edits stored by the dashboard may miss keys (no rotDeg if never rotated, etc.); missing ones count as 0
        public init(from decoder: Decoder) throws {
            let c = try decoder.container(keyedBy: CodingKeys.self)
            session = try c.decode(String.self, forKey: .session)
            t0Ms = try c.decode(Int64.self, forKey: .t0Ms)
            t1Ms = try c.decode(Int64.self, forKey: .t1Ms)
            dx = try c.decodeIfPresent(Double.self, forKey: .dx) ?? 0
            dy = try c.decodeIfPresent(Double.self, forKey: .dy) ?? 0
            rotDeg = try c.decodeIfPresent(Double.self, forKey: .rotDeg) ?? 0
            pivotX = try c.decodeIfPresent(Double.self, forKey: .pivotX) ?? 0
            pivotY = try c.decodeIfPresent(Double.self, forKey: .pivotY) ?? 0
            deleted = try c.decodeIfPresent(Bool.self, forKey: .deleted)
            updatedMs = try c.decodeIfPresent(Int64.self, forKey: .updatedMs)
        }

        public var isDeleted: Bool { deleted == true }
        public func contains(_ t: Int64) -> Bool { t >= t0Ms && t <= t1Ms }

        public func apply(_ p: Point2) -> Point2 {
            let th = rotDeg * .pi / 180, c = cos(th), s = sin(th)
            let x = p.x - pivotX, y = p.y - pivotY
            return Point2(pivotX + x * c - y * s + dx, pivotY + x * s + y * c + dy)
        }

        public func inverse(_ p: Point2) -> Point2 {
            let th = -rotDeg * .pi / 180, c = cos(th), s = sin(th)
            let x = p.x - dx - pivotX, y = p.y - dy - pivotY
            return Point2(pivotX + x * c - y * s, pivotY + x * s + y * c)
        }
    }

    /// All manual edits of one map stored on the backend (/api/config/segments/<map>)
    public struct EditSet: Codable {
        public var version: Int = 1
        public var mapId: String?
        public var edits: [Edit] = []
        public init(mapId: String? = nil, edits: [Edit] = []) { self.mapId = mapId; self.edits = edits }
        enum CodingKeys: String, CodingKey { case version, mapId, edits }
        public init(from decoder: Decoder) throws {
            let c = try decoder.container(keyedBy: CodingKeys.self)
            version = try c.decodeIfPresent(Int.self, forKey: .version) ?? 1
            mapId = try c.decodeIfPresent(String.self, forKey: .mapId)
            edits = try c.decodeIfPresent([Edit].self, forKey: .edits) ?? []
        }

        public static func load(_ data: Data) throws -> EditSet { try JSONDecoder().decode(EditSet.self, from: data) }

        /// Edits of this pass (nil if none)
        public func session(_ name: String) -> SessionEdits? {
            let e = edits.filter { $0.session == name }
            return e.isEmpty ? nil : SessionEdits(edits: e)
        }
    }

    /// Edits of one pass: lookup by time
    public struct SessionEdits {
        public var edits: [Edit]
        public init(edits: [Edit]) { self.edits = edits }
        /// This moment falls in a deleted segment
        public func deleted(_ t: Int64) -> Bool { edits.contains { $0.isDeleted && $0.contains(t) } }
        /// This moment falls in a hand-placed segment: that segment's edit (deleted segments excluded)
        public func pinned(_ t: Int64) -> Edit? { edits.first { !$0.isDeleted && $0.contains(t) } }
        public var hasPinned: Bool { edits.contains { !$0.isDeleted } }
    }

    // MARK: Consistency (colouring)

    public enum Grade: String, Codable { case gray, green, yellow, red }

    public struct ConsistencyConfig {
        /// Comparison cell (cm)
        public var cellCm = 50.0
        /// Reference values (other segments) need at least this many samples in this cell (3×3 weighted) to count as overlap
        public var minRefWeight = 2.0
        /// Rated only with at least this much overlap (m), otherwise gray
        public var minOverlapM = 3.0
        /// Residual (µT, median absolute difference averaged over |B| and Bz): ≤ green is green, ≤ yellow is yellow, larger is red
        public var greenUT = 2.0
        public var yellowUT = 3.5
        /// Suggested move: search ±searchCm for the smallest residual; suggest only when it is more than improve times smaller and moves ≥ minSuggestCm
        public var searchCm = 150.0
        public var searchStepCm = 25.0
        public var improve = 0.7
        public var minSuggestCm = 50.0
        /// Before comparing, also subtract the segment's own residual overall offset (median). Measured in the office: without it, slowly varying bias within one pass (2–3 µT)
        /// turned 21 of 26 segments yellow / red; with it, normal segments were 17 green, 6 yellow, 1 red (and quality screening also rejected the red one's pass)
        public var removeSegmentOffset = true
        /// Only judge which is more likely wrong when two segments' distances from truth points differ by at least this much (m)
        public var tieBreakM = 5.0
        /// "Can it be verified": shift this segment probeCm in each of 8 directions; only if the residual against that segment rises (median) by at least minContrastUT does the overlap
        /// really reveal misplacement (the field varies there). An overlap that agrees and still agrees after a 75 cm shift does not count as verification:
        /// in the office, 15 of 19 |B|+Bz green pairs rose by less than 0.5 µT when shifted 75 cm, and a deliberate 1 m shift was flagged for only 49% of those 15,
        /// versus 92% for the other 4 (docs/route-verification-research.md). So "green" requires at least minOverlapM of verifiable overlap,
        /// otherwise it stays gray (flat = true: overlapping and agreeing, but the field there is too flat to verify)
        public var probeCm = 75.0
        public var minContrastUT = 0.5
        /// A suggested move must be "unique": places more than probeCm from the optimum must not have a residual close to it (≤ optimum × ambiguity),
        /// and the optimum must not lie on the edge of the search range (meaning the true minimum is outside or there is no clear minimum at all)
        public var ambiguity = 1.1
        public var vector = VectorConfig()
        public init() {}
    }

    /// A segment being compared: samples (final position, |B| and Bz after removing the session offset), about one per 25 cm
    public struct Piece {
        public var id: String
        public var session: String
        public var samples: [(p: Point2, t: Double, v: Double)]
        public var deleted: Bool
        /// Distance (m) from this segment's midpoint to the nearest truth point of its pass (start / long-press correction): the further, the more ARKit drift and the more likely it is misdrawn
        public var driftM: Double?
        public var vectors: [VectorSample]
        public var vectorReferenceEligible: Bool
        public init(id: String, session: String, samples: [(p: Point2, t: Double, v: Double)], deleted: Bool, driftM: Double? = nil,
                    vectors: [VectorSample] = [], vectorReferenceEligible: Bool = true) {
            self.id = id; self.session = session; self.samples = samples; self.deleted = deleted; self.driftM = driftM
            self.vectors = vectors
            self.vectorReferenceEligible = vectorReferenceEligible
        }
    }

    public struct Verdict: Codable, Equatable {
        public var grade: Grade
        /// Length (m) overlapping other segments
        public var overlapM: Double
        /// Field residual (µT) where overlapping; nil without overlap
        public var residualUT: Double?
        /// The worst disagreeing segments (segment id → residual µT), only those with enough overlap
        public var conflicts: [String: Double]
        /// Suggested move (cm) and the residual after it; nil without a suggestion
        public var suggestDx: Double?
        public var suggestDy: Double?
        public var suggestResidualUT: Double?
        /// Compared with disagreeing segments, which is more likely wrong (by distance from truth points, judged only with a difference ≥ tieBreakM): true = this one is more likely wrong,
        /// false = the other one, nil = cannot tell / nothing disagrees. For reference only; colour still follows the majority
        public var likelyWrong: Bool? = nil
        public var driftM: Double? = nil
        /// true = overlapping and agreeing, but the field there is too flat (shifting probeCm barely raises the residual), so it cannot be verified this time and counts as gray
        public var flat: Bool? = nil
        /// Verifiable overlap length (m): overlap with segments that agree with this one and whose residual rises clearly when shifted probeCm
        public var verifiableM: Double? = nil
        public var vectorCheck: VectorCheck? = nil
    }

    /// Verdict per segment (one-to-one with the input; deleted segments are rated too, to check the deletion was right, but are not a reference for others)
    /// - walkable: walkable area (when present, suggested moves may not move a segment out: positions more than 10% further outside than now are not suggested)
    public static func consistency(_ pieces: [Piece], config: ConsistencyConfig = ConsistencyConfig(),
                                   walkable: ((Point2) -> Bool)? = nil) -> [Verdict] {
        let c = config.cellCm
        var maxX = 0.0, maxY = 0.0
        for pc in pieces { for s in pc.samples { maxX = max(maxX, s.p.x); maxY = max(maxY, s.p.y) } }
        let pad = config.searchCm + c * 2
        let nx = Int((maxX + pad) / c) + 3, ny = Int((maxY + pad) / c) + 3
        // Cell statistics per segment (n, Σ|B|, ΣBz)
        func cells(_ pc: Piece) -> [Int: (n: Double, t: Double, v: Double)] {
            var m: [Int: (n: Double, t: Double, v: Double)] = [:]
            for s in pc.samples {
                let i = Int(floor(s.p.x / c)), j = Int(floor(s.p.y / c))
                guard i >= 0, j >= 0, i < nx, j < ny else { continue }
                let k = j * nx + i
                var e = m[k] ?? (0, 0, 0)
                e.n += 1; e.t += s.t; e.v += s.v
                m[k] = e
            }
            return m
        }
        let own = pieces.map(cells)
        // Sum over all (non-deleted) segments
        var all = [Int: (n: Double, t: Double, v: Double)]()
        for (k, pc) in pieces.enumerated() where !pc.deleted {
            for (cell, e) in own[k] { var a = all[cell] ?? (0, 0, 0); a.n += e.n; a.t += e.t; a.v += e.v; all[cell] = a }
        }
        let wts: [(di: Int, dj: Int, w: Double)] = [(0, 0, 1), (1, 0, 0.5), (-1, 0, 0.5), (0, 1, 0.5), (0, -1, 0.5),
                                                    (1, 1, 0.25), (1, -1, 0.25), (-1, 1, 0.25), (-1, -1, 0.25)]
        /// Reference (other segments) value at p: 3×3 weighted
        func refAt(_ p: Point2, excluding k: Int?, only: Int? = nil) -> (t: Double, v: Double)? {
            let i = Int(floor(p.x / c)), j = Int(floor(p.y / c))
            var n = 0.0, t = 0.0, v = 0.0
            for d in wts {
                let ii = i + d.di, jj = j + d.dj
                guard ii >= 0, jj >= 0, ii < nx, jj < ny else { continue }
                let cell = jj * nx + ii
                var e: (n: Double, t: Double, v: Double)
                if let o = only { e = own[o][cell] ?? (0, 0, 0) }
                else {
                    e = all[cell] ?? (0, 0, 0)
                    if let k, !pieces[k].deleted, let m = own[k][cell] { e.n -= m.n; e.t -= m.t; e.v -= m.v }
                }
                guard e.n > 0.5 else { continue }
                n += d.w * e.n; t += d.w * e.t; v += d.w * e.v
            }
            guard n >= config.minRefWeight else { return nil }
            return (t / n, v / n)
        }
        func median(_ a: [Double]) -> Double { let s = a.sorted(); return s.isEmpty ? 0 : s[s.count / 2] }
        /// Residual and overlapping sample count of segment k against the reference after shifting by (dx, dy)
        func residual(_ k: Int, dx: Double, dy: Double, only: Int? = nil) -> (r: Double, n: Int)? {
            var dt: [Double] = [], dv: [Double] = []
            for s in pieces[k].samples {
                guard let q = refAt(Point2(s.p.x + dx, s.p.y + dy), excluding: k, only: only) else { continue }
                dt.append(s.t - q.t); dv.append(s.v - q.v)
            }
            guard !dt.isEmpty else { return nil }
            // Overall offsets between sessions were already removed in fusion; only the small remainder (median) is subtracted here, comparing shape
            let mt = config.removeSegmentOffset ? median(dt) : 0, mv = config.removeSegmentOffset ? median(dv) : 0
            let e = dt.indices.map { (abs(dt[$0] - mt) + abs(dv[$0] - mv)) / 2 }
            return (median(e), dt.count)
        }
        let step = 0.25   // sample spacing about 25 cm
        /// Whether the overlap between segments k and j "reveals misplacement": shift probeCm in each of 8 directions; how much the residual (median) rises versus no shift (µT).
        /// Directions where the overlap drops below 70% of the original do not count (dodging the comparison does not count)
        func contrast(_ k: Int, _ j: Int, _ r0: (r: Double, n: Int)) -> Double {
            var rs: [Double] = []
            for a in 0..<8 {
                let th = Double(a) * .pi / 4
                guard let r = residual(k, dx: config.probeCm * cos(th), dy: config.probeCm * sin(th), only: j),
                      Double(r.n) >= Double(r0.n) * 0.7 else { continue }
                rs.append(r.r)
            }
            guard rs.count >= 4 else { return 0 }
            return median(rs) - r0.r
        }
        let vectorChecks = vectorConsistency(pieces, config: config.vector)
        return pieces.indices.map { k in
            guard let r0 = residual(k, dx: 0, dy: 0), Double(r0.n) * step >= config.minOverlapM else {
                let n = residual(k, dx: 0, dy: 0)?.n ?? 0
                return Verdict(grade: .gray, overlapM: (Double(n) * step * 10).rounded() / 10, residualUT: nil, conflicts: [:],
                               suggestDx: nil, suggestDy: nil, suggestResidualUT: nil, driftM: pieces[k].driftM.map { ($0 * 10).rounded() / 10 },
                               vectorCheck: vectorChecks[k])
            }
            // Compare with each segment separately (those with enough overlap). The verdict uses "agrees with at least half (by overlap length)":
            // sort by residual and take the one where cumulative overlap reaches half (weighted lower median). So when two disagree both are red;
            // when a third agrees with one of them, those two go back to green and the wrong one stays red (an average over everyone would be dragged to yellow by the wrong one)
            var pair: [(id: String, r: Double, n: Int, contrast: Double)] = []
            for j in pieces.indices where j != k && !pieces[j].deleted {
                guard let r = residual(k, dx: 0, dy: 0, only: j), Double(r.n) * step >= config.minOverlapM else { continue }
                pair.append((pieces[j].id, r.r, r.n, contrast(k, j, r)))
            }
            var score = r0.r
            if !pair.isEmpty {
                let sorted = pair.sorted { $0.r < $1.r }
                let half = Double(sorted.reduce(0) { $0 + $1.n }) / 2
                var acc = 0.0
                for x in sorted { acc += Double(x.n); if acc >= half { score = x.r; break } }
            }
            var grade: Grade = score <= config.greenUT ? .green : score <= config.yellowUT ? .yellow : .red
            // Green must be "verified": among agreeing segments, verifiable overlap must reach minOverlapM; otherwise gray (field too flat)
            let verifiableN = pair.filter { $0.r <= config.greenUT && $0.contrast >= config.minContrastUT }.reduce(0) { $0 + $1.n }
            var flat: Bool?
            if grade == .green && Double(verifiableN) * step < config.minOverlapM { grade = .gray; flat = true }
            var conf: [String: Double] = [:]
            for x in pair.filter({ $0.r > config.greenUT }).sorted(by: { $0.r > $1.r }).prefix(5) { conf[x.id] = (x.r * 10).rounded() / 10 }
            // Suggested move (only looked for when not green)
            var sug: (dx: Double, dy: Double, r: Double)?
            if grade == .yellow || grade == .red {
                let ns = Int((config.searchCm / config.searchStepCm).rounded())
                var best = (dx: 0.0, dy: 0.0, r: r0.r)
                var tried: [(dx: Double, dy: Double, r: Double)] = []
                func inside(_ dx: Double, _ dy: Double) -> Double {
                    guard let w = walkable, !pieces[k].samples.isEmpty else { return 1 }
                    return Double(pieces[k].samples.filter { w(Point2($0.p.x + dx, $0.p.y + dy)) }.count) / Double(pieces[k].samples.count)
                }
                let in0 = inside(0, 0)
                // One extra ring (one cell outside the range) only to judge whether the true minimum lies outside; no suggestion is given there
                var outside = Double.infinity
                for ix in -(ns + 1)...(ns + 1) {
                    for iy in -(ns + 1)...(ns + 1) where ix != 0 || iy != 0 {
                        let dx = Double(ix) * config.searchStepCm, dy = Double(iy) * config.searchStepCm
                        // Overlap after the move must be about the same as now (no "dodging" the comparison by moving where nobody walked)
                        guard let r = residual(k, dx: dx, dy: dy), Double(r.n) >= Double(r0.n) * 0.7, inside(dx, dy) >= in0 - 0.1 else { continue }
                        if abs(ix) > ns || abs(iy) > ns { outside = min(outside, r.r); continue }
                        tried.append((dx, dy, r.r))
                        // A small prior: when equally good, prefer the smaller move
                        let sc = r.r + 0.002 * (dx * dx + dy * dy).squareRoot()
                        if sc < best.r + 0.002 * (best.dx * best.dx + best.dy * best.dy).squareRoot() { best = (dx, dy, r.r) }
                    }
                }
                // A better position outside the range (minimum not inside), or an equally good position more than probeCm from the optimum: the minimum is unclear,
                // no suggestion (they are often wrong)
                let onEdge = outside < best.r
                let ambiguous = tried.contains { x in
                    let d = ((x.dx - best.dx) * (x.dx - best.dx) + (x.dy - best.dy) * (x.dy - best.dy)).squareRoot()
                    return d > config.probeCm && x.r <= best.r * config.ambiguity
                }
                if !onEdge && !ambiguous && best.r <= r0.r * config.improve && best.r <= config.greenUT * 1.5
                    && (best.dx * best.dx + best.dy * best.dy).squareRoot() >= config.minSuggestCm { sug = best }
            }
            // Which is more likely wrong: compare distance from truth points with each disagreeing segment, overlap-weighted vote
            var likely: Bool?
            if grade == .yellow || grade == .red, let dk = pieces[k].driftM {
                var me = 0.0, them = 0.0
                for x in pair where x.r > config.greenUT {
                    guard let j = pieces.firstIndex(where: { $0.id == x.id }), let dj = pieces[j].driftM else { continue }
                    if dk - dj >= config.tieBreakM { me += Double(x.n) } else if dj - dk >= config.tieBreakM { them += Double(x.n) }
                }
                if me > them { likely = true } else if them > me { likely = false }
            }
            return Verdict(grade: grade, overlapM: (Double(r0.n) * step * 10).rounded() / 10, residualUT: (score * 100).rounded() / 100,
                           conflicts: conf, suggestDx: sug?.dx, suggestDy: sug?.dy, suggestResidualUT: sug.map { ($0.r * 100).rounded() / 100 },
                           likelyWrong: likely, driftM: pieces[k].driftM.map { ($0 * 10).rounded() / 10 },
                           flat: flat, verifiableM: (Double(verifiableN) * step * 10).rounded() / 10, vectorCheck: vectorChecks[k])
        }
    }

    /// Takes a sample every stepCm of distance
    public static func thin<T>(_ xs: [T], position: (T) -> Point2, stepCm: Double = 25) -> [T] {
        var out: [T] = []
        var last: Point2?
        for x in xs {
            let p = position(x)
            if let l = last, l.distance(to: p) < stepCm { continue }
            out.append(x); last = p
        }
        return out
    }
}
