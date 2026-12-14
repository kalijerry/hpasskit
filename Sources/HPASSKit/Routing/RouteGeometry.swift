import Foundation

// MARK: - Coordinate conventions (global, must be followed)
//
// Venue maps use **screen coordinates**: +x right, +y **down**, in centimetres (cm).
// Under this convention the sign of the 2D cross product v1 × v2 = v1.x*v2.y - v1.y*v2.x means:
//   cross > 0  →  turning from v1 to v2 is a **right turn** (positive angle = right)
//   cross < 0  →  left turn
// Derivation: the "right-hand side" of heading d is d rotated by +90°, i.e. (x, y) → (-y, x);
//       e.g. heading (1,0) (right on screen) has (0,1) (down on screen) on its right, as expected.
// Angles always come from atan2(cross, dot), a signed turn in (-180°, 180°].
//
// Shelf ShelfRect: take the axis-aligned width×height rectangle centred at (x,y), then rotate it about the centre
// by rotation degrees. Local axes: u = (cos r, sin r) along width, v = (-sin r, cos r)
// along height (the two columns of the standard 2D rotation matrix).

/// Pure geometry helpers (a namespace, no module-level free functions).
enum RouteGeometry {

    static let eps = 1e-9

    // MARK: Points / segments

    /// Perpendicular projection of a point onto a segment (t clamped to [0,1]). A degenerate segment returns its end point.
    static func project(_ p: Point2, onto a: Point2, _ b: Point2) -> (point: Point2, t: Double, distance: Double) {
        let ab = b - a
        let len2 = ab.dot(ab)
        if len2 <= eps {
            return (a, 0.0, p.distance(to: a))
        }
        var t = (p - a).dot(ab) / len2
        if t < 0.0 { t = 0.0 } else if t > 1.0 { t = 1.0 }
        let q = a + ab * t
        return (q, t, p.distance(to: q))
    }

    /// Distance from a point to a segment.
    static func distance(_ p: Point2, toSegment a: Point2, _ b: Point2) -> Double {
        project(p, onto: a, b).distance
    }

    /// Signed turn angle (degrees) from incoming v1 to outgoing v2. Positive = right turn in screen coordinates.
    static func signedTurnDeg(_ v1: Point2, _ v2: Point2) -> Double {
        if v1.length <= eps || v2.length <= eps { return 0.0 }
        return atan2(v1.cross(v2), v1.dot(v2)) * 180.0 / Double.pi
    }

    // MARK: Segment intersection (exact analytic + tolerance)

    /// Finds the junction points where two aisle centre lines must be "split".
    ///
    /// Method (standard segment intersection):
    /// - **Not parallel**: solve a1 + t·r = b1 + u·s, clamp t and u to [0,1] and compare the two points' distance;
    ///   distance ≤ tolerance counts as intersecting (including T contacts and end-point contacts), returning the midpoint as representative.
    /// - **Parallel and collinear**: compute the overlap interval on a's parameter axis and return its two ends (overlapping collinear aisles connect).
    /// - **Parallel, not collinear**: return the empty set; never create false connections.
    ///
    /// Coordinates are never rounded; the tolerance is only used for decisions, not for quantization.
    static func junctions(_ a1: Point2, _ a2: Point2,
                          _ b1: Point2, _ b2: Point2,
                          tolerance tol: Double) -> [Point2] {
        let r = a2 - a1
        let s = b2 - b1
        let rLen2 = r.dot(r)
        let sLen2 = s.dot(s)
        if rLen2 <= eps || sLen2 <= eps { return [] }

        let denom = r.cross(s)
        let scale = (rLen2 * sLen2).squareRoot()
        if abs(denom) > 1e-12 * max(scale, 1.0) {
            // Not parallel
            let qp = b1 - a1
            var t = qp.cross(s) / denom
            var u = qp.cross(r) / denom
            t = min(max(t, 0.0), 1.0)
            u = min(max(u, 0.0), 1.0)
            let pa = a1 + r * t
            let pb = b1 + s * u
            if pa.distance(to: pb) <= tol {
                return [(pa + pb) * 0.5]
            }
            return []
        }

        // Parallel: first check collinearity (distance from point to **line**)
        let nLen = rLen2.squareRoot()
        let d1 = abs((b1 - a1).cross(r)) / nLen
        let d2 = abs((b2 - a1).cross(r)) / nLen
        if d1 > tol || d2 > tol { return [] }

        // Collinear: overlap interval on a's parameter axis
        let tb1 = (b1 - a1).dot(r) / rLen2
        let tb2 = (b2 - a1).dot(r) / rLen2
        let lo = max(0.0, min(tb1, tb2))
        let hi = min(1.0, max(tb1, tb2))
        let tolT = tol / nLen
        if lo > hi + tolT { return [] }     // collinear but not overlapping
        let c = min(lo, hi)
        let d = max(lo, hi)
        var out: [Point2] = [a1 + r * c]
        if abs(d - c) * nLen > tol { out.append(a1 + r * d) }
        return out
    }

    /// Parameter t of the intersection of ray o + t·dir (t ≥ 0) with segment [a, b]; nil when they do not intersect.
    static func rayHit(_ o: Point2, _ dir: Point2, _ a: Point2, _ b: Point2) -> Double? {
        let s = b - a
        let dLen = dir.length
        let sLen = s.length
        if dLen <= eps || sLen <= eps { return nil }
        let denom = dir.cross(s)
        if abs(denom) <= 1e-12 * max(dLen * sLen, 1.0) { return nil }   // parallel
        let qp = a - o
        let t = qp.cross(s) / denom
        let u = qp.cross(dir) / denom
        guard t >= -1e-9, u >= -1e-9, u <= 1.0 + 1e-9 else { return nil }
        return max(t, 0.0)
    }

    // MARK: Rotated rectangles (shelves)

    /// Shelf local axes: u along width, v along height. Both unit vectors.
    static func rectAxes(rotationDeg: Double) -> (u: Point2, v: Point2) {
        let r = rotationDeg * Double.pi / 180.0
        let c = cos(r)
        let s = sin(r)
        return (Point2(c, s), Point2(-s, c))
    }

    /// Four corners in polygon order (local --, +-, ++, -+).
    static func rectCorners(center: Point2, width: Double, height: Double, rotationDeg: Double) -> [Point2] {
        let axes = rectAxes(rotationDeg: rotationDeg)
        let hw = width * 0.5
        let hh = height * 0.5
        return [center + axes.u * (-hw) + axes.v * (-hh),
                center + axes.u * hw + axes.v * (-hh),
                center + axes.u * hw + axes.v * hh,
                center + axes.u * (-hw) + axes.v * hh]
    }

    /// Rotated rectangle containment: transform the point to local coordinates and compare with the half sides (margin = outward growth in cm).
    static func rectContains(_ p: Point2, center: Point2, width: Double, height: Double,
                             rotationDeg: Double, margin: Double) -> Bool {
        let axes = rectAxes(rotationDeg: rotationDeg)
        let d = p - center
        return abs(d.dot(axes.u)) <= width * 0.5 + margin
            && abs(d.dot(axes.v)) <= height * 0.5 + margin
    }

    /// Separating-axis test for a segment and a shelf. The shelf's two axes
    /// and the segment normal are the only possible separating directions.
    static func segment(_ a: Point2, _ b: Point2, intersects shelf: ShelfRect, insetCm: Double) -> Bool {
        let hw = shelf.width * 0.5 - insetCm, hh = shelf.height * 0.5 - insetCm
        guard hw >= 0, hh >= 0 else { return false }
        let axes = rectAxes(rotationDeg: shelf.rotation)
        let center = Point2(shelf.x, shelf.y)
        let mid = a * 0.5 + b * 0.5 - center
        let half = b * 0.5 - a * 0.5
        let x = mid.dot(axes.u), y = mid.dot(axes.v)
        let dx = half.dot(axes.u), dy = half.dot(axes.v)
        guard abs(x) <= hw + abs(dx), abs(y) <= hh + abs(dy) else { return false }
        return abs(x * dy - y * dx) <= hw * abs(dy) + hh * abs(dx)
    }

    // MARK: Projection onto the route polyline

    /// Projects a position onto the route polyline: the nearest segment, with ties going to the **lower index** (deterministic).
    static func project(_ p: Point2, onRoute route: Route) -> RouteProjection {
        guard let first = route.nodes.first else {
            return RouteProjection(point: p, segmentIndex: 0, chainage: 0.0, distance: 0.0)
        }
        if route.nodes.count == 1 {
            return RouteProjection(point: first.point, segmentIndex: 0,
                                   chainage: 0.0, distance: p.distance(to: first.point))
        }
        var bestD = Double.greatestFiniteMagnitude
        var bestIdx = 0
        var bestPoint = first.point
        var bestChainage = 0.0
        for i in 0..<(route.nodes.count - 1) {
            let a = route.nodes[i].point
            let b = route.nodes[i + 1].point
            let pr = project(p, onto: a, b)
            if pr.distance < bestD - 1e-9 {
                bestD = pr.distance
                bestIdx = i
                bestPoint = pr.point
                bestChainage = route.nodes[i].distanceFromStart + a.distance(to: pr.point)
            }
        }
        return RouteProjection(point: bestPoint,
                               segmentIndex: bestIdx,
                               chainage: min(max(bestChainage, 0.0), route.length),
                               distance: bestD)
    }
}

/// Projection of a position onto the route polyline.
struct RouteProjection {
    /// Foot of the perpendicular
    var point: Point2
    /// Segment index (nodes[i] → nodes[i+1])
    var segmentIndex: Int
    /// Distance along the route (cm)
    var chainage: Double
    /// Lateral offset (cm)
    var distance: Double
}
