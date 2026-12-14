import Foundation

/// Result of an aisle constraint correction (cm).
struct FusionCorridorProjection {
    /// Corrected target point.
    var point: Point2
    /// Distance (cm) from the original to the target point, used to judge whether the correction is "reasonable".
    var distanceCm: Double
}

/// Walkable area built from `CrossSegment` (aisle centre line + lineWidth, cm).
///
/// Geometry: each aisle is "centre line ⊕ disc of radius h", i.e. a **capsule / stadium**
/// (a rectangle with semicircular caps), h = lineWidth/2 − corridorMargin.
///
/// Why capsules rather than strict rectangles: at crossings the aisles meet at segment end points,
/// and strict rectangles leave triangular gaps there, so a person turning the corner gets pushed back wrongly and "stuck on the corner".
/// The capsule caps extend half an aisle width outwards and naturally cover the crossing.
/// Use `polygon(at:marginCm:)` when a strict rectangle is needed (e.g. drawing debug images).
///
/// Threading: immutable data + pure functions, safe by construction; still used only on FusionEngine's serial queue.
final class FusionCorridorMap {

    /// Lower bound of the half width (cm). Avoids zero / negative widths ("nothing is valid") when lineWidth is tiny or the margin is large.
    /// 20 cm ≈ the minimum lateral room a standing person needs.
    private let minHalfWidthCm: Double = 20.0
    /// Inset ratio of the projected point relative to the boundary. 0.95 puts the point slightly inside the boundary,
    /// so floating-point error does not mark it out of bounds again next frame and make it jitter.
    private let insetFactor: Double = 0.95

    let segments: [CrossSegment]

    init(_ segments: [CrossSegment]) {
        self.segments = segments
    }

    var isEmpty: Bool { segments.isEmpty }

    /// Effective half width (cm) of an aisle for a given margin.
    func halfWidth(_ seg: CrossSegment, marginCm: Double) -> Double {
        max(seg.lineWidth / 2.0 - max(marginCm, 0.0), minHalfWidthCm)
    }

    /// Whether the point lies in any aisle.
    func contains(_ p: Point2, marginCm: Double) -> Bool {
        for seg in segments {
            let c = FusionCorridorMap.closestPoint(on: seg, to: p)
            if p.distance(to: c) <= halfWidth(seg, marginCm: marginCm) { return true }
        }
        return false
    }

    /// Point inside any aisle (or the aisle list is empty) → nil, no correction needed.
    /// Otherwise project to just inside the boundary of the aisle it is least outside of.
    func project(_ p: Point2, marginCm: Double) -> FusionCorridorProjection? {
        guard !segments.isEmpty else { return nil }
        guard p.x.isFinite && p.y.isFinite else { return nil }

        var bestOver = Double.greatestFiniteMagnitude
        var best: FusionCorridorProjection?

        for seg in segments {
            let c = FusionCorridorMap.closestPoint(on: seg, to: p)
            let h = halfWidth(seg, marginCm: marginCm)
            let d = p.distance(to: c)
            if d <= h { return nil }           // already inside an aisle
            let over = d - h
            if over < bestOver {
                bestOver = over
                // d > h ≥ 20, no division by zero
                let dir = (p - c) * (1.0 / d)
                let target = c + dir * (h * insetFactor)
                best = FusionCorridorProjection(point: target, distanceCm: p.distance(to: target))
            }
        }
        return best
    }

    /// For debugging / drawing: the four corners of aisle index's rectangle (without caps), in the order
    /// a+n, b+n, b−n, a−n (n = left normal of the centre line × half width). Empty when index is out of range or the segment is degenerate.
    func polygon(at index: Int, marginCm: Double) -> [Point2] {
        guard index >= 0 && index < segments.count else { return [] }
        let seg = segments[index]
        let ab = seg.b - seg.a
        let len = ab.length
        guard len > 1e-9 else { return [] }
        let n = Point2(-ab.y, ab.x) * (1.0 / len)
        let h = halfWidth(seg, marginCm: marginCm)
        return [seg.a + n * h, seg.b + n * h, seg.b - n * h, seg.a - n * h]
    }

    /// Point on the segment closest to p. A degenerate segment (a == b) is treated as a single point.
    private static func closestPoint(on seg: CrossSegment, to p: Point2) -> Point2 {
        let ab = seg.b - seg.a
        let len2 = ab.dot(ab)
        guard len2 > 1e-9 else { return seg.a }
        let t = FusionMath.clamp((p - seg.a).dot(ab) / len2, 0.0, 1.0)
        return seg.a + ab * t
    }
}
