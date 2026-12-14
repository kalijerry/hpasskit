import Foundation

/// Online "aisle snapping" during map surveys: while walking straight along an aisle, slowly pull the ARKit track's heading and lateral offset back using the aisle direction and centre line.
///
/// Offline map building (SurveyMapBuilder) also snaps to aisles, but only after the walk. Doing it online means:
/// - survey progress is marked on the right aisle, not the neighbouring one because ARKit heading drifted a few degrees;
/// - no long-press correction every 30 m, only a start point and heading;
/// - the position seen in the AR overlay and 3D view stays on the aisle.
///
/// Corrects only when "the last few metres are clearly straight and roughly along a nearby aisle"; nothing changes when turning at crossings or crossing over.
/// Corrections are scaled down by a gain, a little at a time, so nothing jumps. Error along the aisle is unobservable and not corrected.
public final class CorridorLock {
    public struct Correction {
        /// Rotation about the current position (radians, same direction as atan2(y, x))
        public var dPhi: Double
        /// Translation after rotation (cm, map coordinates)
        public var shift: Point2
        public var corridor: String
    }

    public let crosses: [CrossSegment]
    /// Track distance (cm) used to estimate the direction
    public var windowCm = 800.0
    /// Start estimating only after walking at least this far
    public var minWindowCm = 500.0
    /// Minimum distance (cm) walked between corrections
    public var everyCm = 100.0
    /// Maximum difference between track and aisle direction to count as walking along that aisle (radians, about 12°)
    public var maxAngle = 0.21
    /// Straightness: RMS distance of points from the fitted line above this (cm) is not walking straight
    public var maxStraightRmsCm = 30.0
    /// Aisles whose centre line is more than half width + this (cm) from the window centre are not considered
    public var maxOutsideCm = 80.0
    /// Lateral: people do not always walk down the middle, so only pull back when the track leaves the aisle (more than half width − this from the centre line, cm).
    /// Pulling to the centre line adds bias (measured in replay: pulling to the centre line gives 29 cm median error, pulling only when outside 23 cm)
    public var lateralMarginCm = 30.0
    public var angleGain = 0.5
    /// At most this much rotation per correction (radians, about 1.5°): real sideways moves such as stepping around a trolley or making way are not mistaken for a heading error that tilts the whole track.
    /// Real heading error is persistent, and 1.5° per metre fixes it quickly too.
    public var maxStepAngle = 0.026
    /// The aisle already being followed: keep it within half width + this (cm) of its centre line instead of jumping to a short parallel aisle next to it
    public var stickyOutsideCm = 250.0
    public var lateralGain = 0.3

    private var pts: [(p: Point2, s: Double)] = []
    private var path = 0.0
    private var lastFixPath = -Double.infinity
    /// The aisle currently being followed (cleared after turns and corrections)
    private var current: String?

    public private(set) var corrections = 0
    public private(set) var totalAbsAngle = 0.0

    public init(crosses: [CrossSegment]) {
        self.crosses = crosses.filter { $0.a.distance(to: $0.b) > 100 }
    }

    /// Call after a correction (long press) or after tracking is lost: the old track is no longer trustworthy.
    public func reset() {
        pts.removeAll()
        lastFixPath = -Double.infinity
        current = nil
    }

    /// Feeds the current position (already including earlier corrections). Returns a correction when needed; the caller applies it to the alignment.
    public func update(_ p: Point2) -> Correction? {
        if let last = pts.last {
            let d = p.distance(to: last.p)
            guard d >= 10 else { return nil }
            path += d
        }
        pts.append((p, path))
        while let f = pts.first, path - f.s > windowCm { pts.removeFirst() }
        guard let first = pts.first, path - first.s >= minWindowCm, path - lastFixPath >= everyCm,
              pts.count >= 8 else { return nil }

        // Principal direction (PCA) and straightness
        let n = Double(pts.count)
        let c = pts.reduce(Point2.zero) { $0 + $1.p } * (1 / n)
        var sxx = 0.0, syy = 0.0, sxy = 0.0
        for q in pts { let d = q.p - c; sxx += d.x * d.x; syy += d.y * d.y; sxy += d.x * d.y }
        let theta = 0.5 * atan2(2 * sxy, sxx - syy)
        let u = Point2(cos(theta), sin(theta))
        let rms = (pts.reduce(0.0) { let d = $1.p - c; let e = d.x * u.y - d.y * u.x; return $0 + e * e } / n).squareRoot()
        guard rms <= maxStraightRmsCm else { current = nil; return nil }   // turning

        // Find aisles with a similar direction that are close enough
        var best: (cross: CrossSegment, dA: Double, dist: Double)?
        for x in crosses {
            let d = x.b - x.a
            let l2 = d.dot(d)
            let t = (c - x.a).dot(d) / l2
            guard t > -0.05, t < 1.05 else { continue }
            let foot = Point2(x.a.x + d.x * t, x.a.y + d.y * t)
            let dist = c.distance(to: foot)
            let sticky = x.code == current
            guard dist <= max(x.lineWidth, 0) / 2 + (sticky ? stickyOutsideCm : maxOutsideCm) else { continue }
            var dA = atan2(d.y, d.x) - theta                 // rotate the track direction onto the aisle direction
            while dA > Double.pi / 2 { dA -= Double.pi }      // direction sign does not matter
            while dA < -Double.pi / 2 { dA += Double.pi }
            guard abs(dA) <= maxAngle else { continue }
            if sticky { best = (x, dA, -1); break }          // still on the same aisle: keep it
            if best == nil || dist < best!.dist { best = (x, dA, dist) }
        }
        guard let b = best else { return nil }
        current = b.cross.code

        // Rotate about the current position first, then see how far the window centre is from the centre line
        let rot = min(max(angleGain * b.dA, -maxStepAngle), maxStepAngle)
        let co = cos(rot), si = sin(rot)
        func turn(_ q: Point2) -> Point2 { let r = q - p; return Point2(p.x + r.x * co - r.y * si, p.y + r.x * si + r.y * co) }
        let c2 = turn(c)
        let d = b.cross.b - b.cross.a
        let len = d.length
        let nrm = Point2(-d.y / len, d.x / len)
        let off = nrm.dot(c2 - b.cross.a)
        var shift = Point2.zero
        let band = max(b.cross.lineWidth / 2 - lateralMarginCm, 20)
        if abs(off) > band {
            let excess = off - (off > 0 ? band : -band)
            shift = nrm * (-lateralGain * excess)
        }
        for i in pts.indices { pts[i].p = turn(pts[i].p) + shift }
        lastFixPath = path
        corrections += 1
        totalAbsAngle += abs(rot)
        return Correction(dPhi: rot, shift: shift, corridor: b.cross.code)
    }
}
