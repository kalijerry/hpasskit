import Foundation

/// Geometric alignment between two scans (2D rigid: rotation + translation; scale is guaranteed by LiDAR).
///
/// Used for scan segments that "cannot recognize the scanned area" (visual relocalization failed, or iOS 16 without a custom ARSession): the new segment is scanned in its own frame,
/// then aligned to the existing map with walls and doors. `RoomMapBuilder` has already squared each segment to its dominant wall direction, so the rotation between two segments is only
/// {0°, 90°, 180°, 270°} plus a small residual, so:
///
/// - `auto`: 4 rotation candidates × translations from door–door pairs → point-to-line ICP refinement (translation + ≤ 3° rotation) → score.
///   Score = overlapping wall length − 3 × conflicting wall length (walls of one side inside the other side's rooms with no wall nearby), preventing a one-room shift along a corridor;
///   after refinement the starting door pair must still match (≤ 40 cm), otherwise walls elsewhere pulled it away (two equally sized rooms, long corridors).
///   Needs ≥ 3 m overlap and either a matching door or two non-parallel wall groups; flagged "ambiguous" when the runner-up scores ≥ 85% of the best. Returns nil without doors or matches,
///   and the UI switches to manual two-point alignment. A new segment must rescan a short piece of an already scanned place such as a doorway / corridor, otherwise geometric alignment has no solution.
/// - `twoPoints`: manual two points (solves rotation + translation only and reports the scale ratio; more than 5% off 1 usually means a wrong point);
/// - `snapToAxes`: snap to a multiple of 90°, optionally followed by another `refine`.
///
/// Transforms use `MapARTransform`: "AR side" = new segment coordinates, "map side" = target map coordinates.
public enum RigidAlign2D {
    public struct Features {
        public var walls: [MapGeometry.Segment]
        /// Doors and openings (centre + direction + width)
        public var doors: [MapGeometry.Segment]
        /// Unit polygons (for conflict detection)
        public var units: [[Point2]]

        public init(walls: [MapGeometry.Segment], doors: [MapGeometry.Segment], units: [[Point2]] = []) {
            self.walls = walls; self.doors = doors; self.units = units
        }

        public init(mapJSON: Data) throws {
            let r = try MapGeometry.root(mapJSON)
            walls = MapGeometry.segments(r, types: ["MapWall"])
            doors = MapGeometry.segments(r, types: ["MapDoor", "MapOpening"])
            units = MapGeometry.units(r).map(\.polygon)
        }

        func transformed(by t: MapARTransform) -> Features {
            Features(walls: walls.map { $0.transformed(by: t) }, doors: doors.map { $0.transformed(by: t) },
                     units: units.map { $0.map(t.toMap) })
        }
    }

    public struct Config {
        public var sampleStepCm = 20.0
        /// Maximum distance for ICP to match a wall
        public var icpMaxDistCm = 60.0
        public var icpAngleDeg = 10.0
        public var icpIterations = 20
        /// Maximum rotation change by ICP (degrees)
        public var maxRefineRotDeg = 3.0
        /// Scoring: this close to a matching wall counts as overlap
        public var inlierCm = 15.0
        /// Conflict: inside the other side's room and further than this from its walls
        public var conflictCm = 40.0
        public var conflictWeight = 3.0
        public var minOverlapCm = 300.0
        public var doorMatchCm = 40.0
        public var ambiguousRatio = 0.85
        public init() {}
    }

    public struct Result {
        public var transform: MapARTransform
        public var overlapCm: Double
        public var residualCm: Double
        public var conflictCm: Double
        public var score: Double
        public var doorsMatched: Int
        public var ambiguous: Bool
        /// Score of the runner-up (a different solution from the best)
        public var secondScore: Double?
        public var quality: ScanRegistry.Quality {
            .init(overlapCm: overlapCm.rounded(), residualCm: (residualCm * 10).rounded() / 10, ambiguous: ambiguous)
        }
    }

    // MARK: Automatic

    public static func auto(target: Features, source: Features, config c: Config = Config()) -> Result? {
        guard !target.walls.isEmpty, !source.walls.isEmpty else { return nil }
        let base = dominantDeg(target.walls) - dominantDeg(source.walls)
        var sols: [Result] = []
        for k in 0..<4 {
            let phi = (base + Double(k) * 90) * Double.pi / 180
            let rot = MapARTransform(pRef: .zero, aRef: .zero, phi: phi)
            for td in target.doors {
                for sd in source.doors {
                    let sr = sd.transformed(by: rot)
                    guard MapGeometry.lineAngleDiffDeg(sr.rotationDeg, td.rotationDeg) <= 15,
                          max(td.length, sd.length) <= 1.5 * max(min(td.length, sd.length), 1) else { continue }
                    let t0 = MapARTransform(pRef: td.center, aRef: sd.center, phi: phi)
                    let t = refine(t0, target: target, source: source, config: c)
                    // ICP pulled it away from the starting door pair: something elsewhere (a repeated room, a long corridor) attracted it; reject
                    guard t.toMap(sd.center).distance(to: td.center) <= c.doorMatchCm else { continue }
                    if sols.contains(where: { $0.transform.isClose(to: t, tolCm: 30, extentCm: 500) }) { continue }
                    sols.append(evaluate(t, target: target, source: source, config: c))
                }
            }
        }
        let valid = sols.filter { r in
            r.overlapCm >= c.minOverlapCm && r.score >= c.minOverlapCm
                && (r.doorsMatched > 0 || twoDirections(r.transform, target: target, source: source, config: c))
        }.sorted { $0.score != $1.score ? $0.score > $1.score : $0.residualCm < $1.residualCm }
        guard var best = valid.first else { return nil }
        let second = sols.filter { !$0.transform.isClose(to: best.transform, tolCm: 30, extentCm: 500) }.map(\.score).max()
        best.secondScore = second
        best.ambiguous = (second ?? -.infinity) >= c.ambiguousRatio * best.score
        return best
    }

    /// Dominant wall direction weighted by length (degrees, mod 90°)
    public static func dominantDeg(_ walls: [MapGeometry.Segment]) -> Double {
        var s4 = 0.0, c4 = 0.0
        for w in walls { let r = w.rotationDeg * Double.pi / 180; s4 += w.length * sin(4 * r); c4 += w.length * cos(4 * r) }
        return (s4 == 0 && c4 == 0) ? 0 : atan2(s4, c4) / 4 * 180 / Double.pi
    }

    // MARK: Correspondences

    struct Match { var p: Point2; var n: Point2; var r: Double; var w: Double; var dirDeg: Double }

    /// Matches the source's wall sample points (transformed) to the nearest target wall: normal, signed residual
    static func matches(_ t: MapARTransform, target: Features, source: Features, maxDist: Double, config c: Config) -> [Match] {
        var out: [Match] = []
        for s0 in source.walls {
            let s = s0.transformed(by: t)
            let pts = s.samples(step: c.sampleStepCm)
            let h = s.length / Double(max(pts.count, 1))
            for p in pts {
                var best: Match?
                for d in target.walls where MapGeometry.lineAngleDiffDeg(d.rotationDeg, s.rotationDeg) <= c.icpAngleDeg {
                    let u = d.param(of: p)
                    guard u >= -c.sampleStepCm, u <= d.length + c.sampleStepCm else { continue }
                    let dir = d.direction, n = Point2(-dir.y, dir.x)
                    let r = (p - d.a).dot(n)
                    if abs(r) <= maxDist && abs(r) < abs(best?.r ?? .infinity) { best = Match(p: p, n: n, r: r, w: h, dirDeg: d.rotationDeg) }
                }
                if let b = best { out.append(b) }
            }
        }
        return out
    }

    /// Point-to-line ICP: refines translation and a small rotation (total rotation change at most maxRefineRotDeg)
    public static func refine(_ t0: MapARTransform, target: Features, source: Features, config c: Config = Config()) -> MapARTransform {
        var t = t0
        for _ in 0..<c.icpIterations {
            let ms = matches(t, target: target, source: source, maxDist: c.icpMaxDistCm, config: c)
            guard ms.count >= 3 else { break }
            let wsum = ms.reduce(0) { $0 + $1.w }
            let ctr = ms.reduce(Point2.zero) { $0 + $1.p * $1.w } * (1 / wsum)
            // J = [n·perp(p − c), n.x, n.y], minimize Σ w (r + J δ)²
            var A = [[Double]](repeating: [0, 0, 0], count: 3), b = [0.0, 0, 0]
            for m in ms {
                let q = m.p - ctr
                let j = [m.n.x * -q.y + m.n.y * q.x, m.n.x, m.n.y]
                for i in 0..<3 { for k in 0..<3 { A[i][k] += m.w * j[i] * j[k] }; b[i] -= m.w * j[i] * m.r }
            }
            let lam = 1e-3 * wsum
            A[0][0] += lam * 100; A[1][1] += lam; A[2][2] += lam
            guard let d = solve3(A, b) else { break }
            var dphi = d[0]
            let maxR = c.maxRefineRotDeg * Double.pi / 180
            let total = t.phi + dphi - t0.phi
            if abs(total) > maxR { dphi = (total > 0 ? maxR : -maxR) - (t.phi - t0.phi) }
            let delta = MapARTransform(pRef: ctr + Point2(d[1], d[2]), aRef: ctr, phi: dphi)
            t = t.compose(delta)
            if hypot(d[1], d[2]) < 0.05 && abs(dphi) < 1e-5 { break }
        }
        return t
    }

    static func solve3(_ A: [[Double]], _ b: [Double]) -> [Double]? {
        func det(_ m: [[Double]]) -> Double {
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        }
        let d = det(A)
        guard abs(d) > 1e-12 else { return nil }
        return (0..<3).map { col in
            var m = A
            for r in 0..<3 { m[r][col] = b[r] }
            return det(m) / d
        }
    }

    // MARK: Scoring

    public static func evaluate(_ t: MapARTransform, target: Features, source: Features, config c: Config = Config()) -> Result {
        let ms = matches(t, target: target, source: source, maxDist: c.inlierCm, config: c)
        let overlap = ms.reduce(0) { $0 + $1.w }
        let resid = overlap > 0 ? ms.reduce(0) { $0 + abs($1.r) * $1.w } / overlap : 0
        let src = source.transformed(by: t)
        let conflict = conflictLength(walls: src.walls, into: target, config: c) + conflictLength(walls: target.walls, into: src, config: c)
        var doors = 0
        for d in src.doors where target.doors.contains(where: {
            $0.center.distance(to: d.center) <= c.doorMatchCm && MapGeometry.lineAngleDiffDeg($0.rotationDeg, d.rotationDeg) <= 15
        }) { doors += 1 }
        return Result(transform: t, overlapCm: overlap, residualCm: resid, conflictCm: conflict,
                      score: overlap - c.conflictWeight * conflict, doorsMatched: doors, ambiguous: false, secondScore: nil)
    }

    /// Length of `walls` inside `other`'s rooms with no wall of `other` nearby
    static func conflictLength(walls: [MapGeometry.Segment], into other: Features, config c: Config) -> Double {
        guard !other.units.isEmpty else { return 0 }
        var len = 0.0
        for w in walls {
            let pts = w.samples(step: c.sampleStepCm)
            let h = w.length / Double(max(pts.count, 1))
            for p in pts where other.units.contains(where: { pointInPolygon(p, $0) && MapGeometry.distanceToBoundary(p, $0) > c.conflictCm }) {
                if !other.walls.contains(where: { MapGeometry.distanceToSegment(p, $0.a, $0.b) <= c.conflictCm }) { len += h }
            }
        }
        return len
    }

    /// The overlapping walls include two non-parallel directions (at least 1 m each): translation is constrained in both directions
    static func twoDirections(_ t: MapARTransform, target: Features, source: Features, config c: Config) -> Bool {
        let ms = matches(t, target: target, source: source, maxDist: c.inlierCm, config: c)
        guard let first = ms.max(by: { $0.w < $1.w }) else { return false }
        var a = 0.0, b = 0.0
        for m in ms { if MapGeometry.lineAngleDiffDeg(m.dirDeg, first.dirDeg) <= 30 { a += m.w } else { b += m.w } }
        return a >= 100 && b >= 100
    }

    // MARK: Manual

    /// Manual two-point alignment: A, B on the target map correspond to A, B on the new segment. Solves rotation + translation only; scaleRatio = target distance / segment distance.
    /// Returns nil when the two points are too close (< 10 cm).
    public static func twoPoints(targetA: Point2, targetB: Point2, sourceA: Point2, sourceB: Point2) -> (transform: MapARTransform, scaleRatio: Double)? {
        let dt = targetB - targetA, ds = sourceB - sourceA
        guard ds.length >= 10, dt.length >= 10 else { return nil }
        let phi = atan2(dt.y, dt.x) - atan2(ds.y, ds.x)
        let t = MapARTransform(pRef: (targetA + targetB) * 0.5, aRef: (sourceA + sourceB) * 0.5, phi: phi)
        return (t, dt.length / ds.length)
    }

    /// Snaps the rotation to the nearest multiple of 90° when within withinDeg (rotating about pivot, aRef by default, keeping the position)
    public static func snapToAxes(_ t: MapARTransform, withinDeg: Double = 3, pivot: Point2? = nil) -> MapARTransform {
        let deg = t.phi * 180 / Double.pi
        let k = (deg / 90).rounded()
        guard abs(deg - k * 90) <= withinDeg else { return t }
        let p = pivot ?? t.aRef
        return MapARTransform(pRef: t.toMap(p), aRef: p, phi: k * Double.pi / 2)
    }
}
