import Foundation

/// Mutual alignment of multi-pass surveys: each pass (session) gets a small rigid correction (translation + a small rotation about the start) so the passes' fields agree at the same place and the tracks fall inside the walkable area.
///
/// Why: each pass's position relies only on the start (map position tapped by the user) + initial heading; start points 0.5–1 m off and headings 3–5° off are common in practice,
/// which puts the end of a 20 m corridor 1–2 m off laterally. Without aisle centre lines (room maps such as offices) nothing pulls it back,
/// several passes stacked blur the field map, and positioning on another walk drifts along the corridor.
///
/// Method (the same idea as "scan registration" in multi-session SLAM, with a magnetic cost):
/// 1. the other passes (with their current corrections) accumulate into a smoothed reference field map (25 cm cells, Gaussian smoothing);
/// 2. this pass is grid-searched within ±2 m, ±8°; cost = field residual against the reference (|B|, Bz, after subtracting the pass's median offset, truncated against outliers)
///    + fraction outside the walkable area + a prior on the correction (start error about 0.75 m, heading about 4°);
/// 3. all passes update at once (independent of session order), each round moving only halfway to the optimum, for a few rounds.
/// With too little overlap with other passes, only "walkable area + prior" is used (pulling tracks that cross walls back).
///
/// Only passes whose position relies solely on "start + initial heading" are corrected. Passes positioned again along the way (`Session.fixed`: reanchors besides the start,
/// e.g. public ILC data with a truth landmark every few seconds, or long-press corrections in the App) are already pinned at each anchor and aligned piecewise;
/// their error is not one rigid offset, and moving them as a whole would move the pinned points away. Such passes stay put and only serve as reference for others.
public struct SessionRegistration {
    /// Rigid correction of one pass: p' = pivot + R(rot)(p − pivot) + shift
    public struct Rigid: Codable, Equatable {
        public var dx: Double
        public var dy: Double
        public var rotDeg: Double
        public var pivotX: Double
        public var pivotY: Double
        /// Field residual (µT) against other passes before / after correction; nil with too little overlap
        public var residualBefore: Double?
        public var residualAfter: Double?
        /// Fraction inside the walkable area before / after correction
        public var insideBefore: Double
        public var insideAfter: Double

        public static func identity(pivot: Point2) -> Rigid {
            Rigid(dx: 0, dy: 0, rotDeg: 0, pivotX: pivot.x, pivotY: pivot.y, residualBefore: nil, residualAfter: nil,
                  insideBefore: 1, insideAfter: 1)
        }

        public var isIdentity: Bool { dx == 0 && dy == 0 && rotDeg == 0 }

        public func apply(_ p: Point2) -> Point2 {
            let th = rotDeg * .pi / 180, c = cos(th), s = sin(th)
            let x = p.x - pivotX, y = p.y - pivotY
            return Point2(pivotX + x * c - y * s + dx, pivotY + x * s + y * c + dy)
        }
    }

    public struct Config {
        public var maxShiftCm = 200.0
        public var shiftStepCm = 25.0
        public var maxRotDeg = 8.0
        public var rotStepDeg = 1.0
        public var cellCm = 25.0
        /// Gaussian smoothing of the reference map (cells)
        public var blurCells = 1.5
        /// A reference cell counts as having data only with at least this much (smoothed) sample weight
        public var minRefWeight = 0.5
        /// This pass's samples are taken at this interval (ms)
        public var sampleEveryMs: Int64 = 100
        /// Field terms are used only when at least this many sampled points fall where the reference has data (otherwise walkable area + prior only)
        public var minOverlap = 100
        /// Residual truncation (µT)
        public var capUT = 8.0
        /// Weight of the fraction outside the walkable area (µT / 100%)
        public var outsideWeight = 10.0
        /// Prior: (translation / priorShiftCm)² + (rotation / priorRotDeg)², times priorWeight
        public var priorShiftCm = 75.0
        public var priorRotDeg = 4.0
        public var priorWeight = 0.3
        public var rounds = 4
        /// How far to move towards this round's optimum each round (1 = all the way)
        public var step = 0.5
        public init() {}
    }

    public struct Session {
        public var name: String
        public var samples: [(p: Point2, f: MagneticFeature, tMs: Int64)]
        /// Fixed (segments placed by hand, or passes positioned along the way): reference for others, never moved
        public var fixed: Bool
        public init(name: String, samples: [(p: Point2, f: MagneticFeature, tMs: Int64)], fixed: Bool = false) {
            self.name = name; self.samples = samples; self.fixed = fixed
        }

        /// Positioned beyond the start: start / reanchor anchors include two or more distinct positions (at least minSeparationCm apart)
        public static func isMultiplyAnchored(_ anchors: [SurveySession.Anchor], minSeparationCm: Double = 50) -> Bool {
            let pins = anchors.filter { $0.kind == "start" || $0.kind == "reanchor" }.map(\.map)
            guard let first = pins.first else { return false }
            return pins.contains { $0.distance(to: first) >= minSeparationCm }
        }
    }

    public let widthCm: Double
    public let heightCm: Double
    public let walkable: WalkableMap?
    public var config: Config

    public init(widthCm: Double, heightCm: Double, walkable: WalkableMap?, config: Config = Config()) {
        self.widthCm = widthCm; self.heightCm = heightCm; self.walkable = walkable; self.config = config
    }

    /// One correction per pass (one-to-one with the input; identity for passes without samples)
    public func solve(_ sessions: [Session]) -> [Rigid] {
        // Sample + subtract the overall offset (median)
        let thin: [[(p: Point2, t: Double, v: Double)]] = sessions.map { s in
            var out: [(Point2, MagneticFeature)] = []
            var last: Int64?
            for x in s.samples where last == nil || x.tMs - last! >= config.sampleEveryMs { out.append((x.p, x.f)); last = x.tMs }
            guard !out.isEmpty else { return [] }
            let mt = Self.median(out.map { $0.1.total }), mv = Self.median(out.map { $0.1.vertical })
            return out.map { ($0.0, $0.1.total - mt, $0.1.vertical - mv) }
        }
        let pivots = sessions.map { $0.samples.first?.p ?? .zero }
        var cur = pivots.map { Rigid.identity(pivot: $0) }
        guard sessions.contains(where: { !$0.fixed }), sessions.count > 1 || walkable != nil else { return cur }
        // Before correction: residual against other passes (all uncorrected), walkable fraction
        let before: [(res: Double?, inside: Double)] = sessions.indices.map { k in
            guard !thin[k].isEmpty else { return (nil, 1) }
            return (reference(thin, cur, excluding: k).flatMap { residual(thin[k], cur[k], $0) }, inside(thin[k], cur[k]))
        }
        // All passes update at once (independent of input order), each round going halfway: going all the way makes two passes "swap places" and oscillate;
        // updating in turn (later ones aligning to earlier ones already moved) was measured to make a chain of passes drift away together
        for _ in 0..<config.rounds {
            var next = cur
            for k in sessions.indices where !thin[k].isEmpty && !sessions[k].fixed {
                let b = search(thin[k], pivot: pivots[k], ref: reference(thin, cur, excluding: k))
                next[k].dx += config.step * (b.dx - cur[k].dx)
                next[k].dy += config.step * (b.dy - cur[k].dy)
                next[k].rotDeg += config.step * (b.rotDeg - cur[k].rotDeg)
            }
            cur = next
        }
        for k in sessions.indices where !thin[k].isEmpty && !sessions[k].fixed {
            cur[k].residualBefore = before[k].res
            cur[k].insideBefore = before[k].inside
            cur[k].residualAfter = reference(thin, cur, excluding: k).flatMap { residual(thin[k], cur[k], $0) }
            cur[k].insideAfter = inside(thin[k], cur[k])
        }
        return cur
    }

    // MARK: Reference map

    struct Ref {
        let nx: Int, ny: Int, cell: Double
        let w: [Double], t: [Double], v: [Double]
        func at(_ p: Point2) -> (t: Double, v: Double, w: Double)? {
            let i = Int(p.x / cell), j = Int(p.y / cell)
            guard p.x >= 0, p.y >= 0, i < nx, j < ny else { return nil }
            let k = j * nx + i
            return (t[k], v[k], w[k])
        }
    }

    private func reference(_ thin: [[(p: Point2, t: Double, v: Double)]], _ rig: [Rigid], excluding: Int) -> Ref? {
        let c = config.cellCm
        let nx = Int(widthCm / c) + 2, ny = Int(heightCm / c) + 2
        var w = [Double](repeating: 0, count: nx * ny), st = w, sv = w
        var any = false
        for (k, ss) in thin.enumerated() where k != excluding {
            for x in ss {
                let p = rig[k].apply(x.p)
                let i = Int(p.x / c), j = Int(p.y / c)
                guard p.x >= 0, p.y >= 0, i < nx, j < ny else { continue }
                w[j * nx + i] += 1; st[j * nx + i] += x.t; sv[j * nx + i] += x.v
                any = true
            }
        }
        guard any else { return nil }
        let bw = Self.blur(w, nx, ny, config.blurCells), bt = Self.blur(st, nx, ny, config.blurCells), bv = Self.blur(sv, nx, ny, config.blurCells)
        var mt = bt, mv = bv
        for k in bw.indices {
            if bw[k] > 1e-9 { mt[k] = bt[k] / bw[k]; mv[k] = bv[k] / bw[k] } else { mt[k] = 0; mv[k] = 0 }
        }
        return Ref(nx: nx, ny: ny, cell: c, w: bw, t: mt, v: mv)
    }

    /// Separable Gaussian smoothing
    static func blur(_ a: [Double], _ nx: Int, _ ny: Int, _ sigma: Double) -> [Double] {
        let r = max(1, Int((3 * sigma).rounded(.up)))
        var ker = (-r...r).map { exp(-Double($0 * $0) / (2 * sigma * sigma)) }
        let sum = ker.reduce(0, +)
        ker = ker.map { $0 / sum }
        var tmp = [Double](repeating: 0, count: a.count), out = tmp
        for j in 0..<ny {
            for i in 0..<nx {
                var s = 0.0
                for d in -r...r { let ii = i + d; if ii >= 0 && ii < nx { s += ker[d + r] * a[j * nx + ii] } }
                tmp[j * nx + i] = s
            }
        }
        for j in 0..<ny {
            for i in 0..<nx {
                var s = 0.0
                for d in -r...r { let jj = j + d; if jj >= 0 && jj < ny { s += ker[d + r] * tmp[jj * nx + i] } }
                out[j * nx + i] = s
            }
        }
        return out
    }

    // MARK: Cost

    /// Field residual (µT) against the reference: samples where the reference has data, minus the median offset, truncated and averaged. nil with too little overlap
    func residual(_ s: [(p: Point2, t: Double, v: Double)], _ r: Rigid, _ ref: Ref) -> Double? {
        var dt: [Double] = [], dv: [Double] = []
        dt.reserveCapacity(s.count); dv.reserveCapacity(s.count)
        for x in s {
            guard let q = ref.at(r.apply(x.p)), q.w >= config.minRefWeight else { continue }
            dt.append(x.t - q.t); dv.append(x.v - q.v)
        }
        guard dt.count >= config.minOverlap else { return nil }
        let mt = Self.median(dt), mv = Self.median(dv)
        var e = 0.0
        for i in dt.indices { e += min((abs(dt[i] - mt) + abs(dv[i] - mv)) / 2, config.capUT) }
        return e / Double(dt.count)
    }

    func inside(_ s: [(p: Point2, t: Double, v: Double)], _ r: Rigid) -> Double {
        guard let wm = walkable, !s.isEmpty else { return 1 }
        var n = 0, k = 0
        for i in stride(from: 0, to: s.count, by: 2) { k += 1; if wm.isWalkable(r.apply(s[i].p)) { n += 1 } }
        return Double(n) / Double(max(k, 1))
    }

    private func search(_ s: [(p: Point2, t: Double, v: Double)], pivot: Point2, ref: Ref?) -> Rigid {
        let id = Rigid.identity(pivot: pivot)
        // Does any candidate in the search range overlap the reference enough (if not, use walkable area + prior only)
        var useMag = false
        if let ref {
            let ns = Int((config.maxShiftCm / config.shiftStepCm).rounded())
            outer: for ix in stride(from: -ns, through: ns, by: 2) {
                for iy in stride(from: -ns, through: ns, by: 2) {
                    var r = id
                    r.dx = Double(ix) * config.shiftStepCm; r.dy = Double(iy) * config.shiftStepCm
                    if residual(s, r, ref) != nil { useMag = true; break outer }
                }
            }
        }
        guard useMag || walkable != nil else { return id }
        func cost(_ r: Rigid) -> Double? {
            var c = 0.0
            if useMag, let ref {
                guard let e = residual(s, r, ref) else { return nil }   // candidates with too little overlap are not compared
                c += e
            }
            c += config.outsideWeight * (1 - inside(s, r))
            let sh = (r.dx * r.dx + r.dy * r.dy).squareRoot() / config.priorShiftCm, ro = r.rotDeg / config.priorRotDeg
            return c + config.priorWeight * (sh * sh + ro * ro)
        }
        var best = (cost(id) ?? .infinity, id)
        let ns = Int((config.maxShiftCm / config.shiftStepCm).rounded()), nr = Int((config.maxRotDeg / config.rotStepDeg).rounded())
        for ir in -nr...nr {
            for ix in -ns...ns {
                for iy in -ns...ns {
                    var r = id
                    r.rotDeg = Double(ir) * config.rotStepDeg
                    r.dx = Double(ix) * config.shiftStepCm
                    r.dy = Double(iy) * config.shiftStepCm
                    if let c = cost(r), c < best.0 { best = (c, r) }
                }
            }
        }
        return best.1
    }

    static func median(_ v: [Double]) -> Double {
        guard !v.isEmpty else { return 0 }
        let s = v.sorted()
        return s[s.count / 2]
    }
}
