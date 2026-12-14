import Foundation

/// Positioning from tags only (venue-wide tag location table, no survey): each heard tag gives a circle "the person is within this many metres of it" (BLEAssist.rangeCm),
/// and we look for the place inside the most circles. Used as a floor during surveys: auto start point, detecting drift (magnetics / ARKit give precision, tags a coarse fallback).
public enum TagRangeFix {
    public typealias Tag = (position: Point2, rangeCm: Double)

    /// Mean signal of each tag over the last few seconds → the strongest k tags (those with a known location)
    public static func tags(_ obs: [String: Double], map: BLEFingerprintMap, k: Int = 6, minRssi: Double = -88) -> [Tag] {
        BLEFingerprintMap.strongest(obs, k: k, minRssi: minRssi).compactMap { o in
            map.tags[o.0].map { (Point2($0.x, $0.y), BLEAssist.rangeCm(o.1)) }
        }
    }

    /// Fraction of circles p falls inside
    public static func agreement(_ tags: [Tag], at p: Point2) -> Double {
        tags.isEmpty ? 0 : Double(tags.filter { p.distance(to: $0.position) <= $0.rangeCm }.count) / Double(tags.count)
    }

    static func penalty(_ tags: [Tag], _ p: Point2) -> Double {
        tags.reduce(0) { acc, t in
            let e = p.distance(to: t.position) - t.rangeCm
            return acc + (e > 0 ? min(e * e / (150 * 150), 4) : 0)
        }
    }

    /// Position estimate: search a 50 cm grid inside the circle of the strongest (smallest range) tag for the lowest penalty, and take the centre of the points around the best one;
    /// spread = RMS distance of those points from the centre (cm). With a walkable area, only walkable places are searched.
    public static func fix(_ tags: [Tag], walkable: WalkableMap? = nil) -> (position: Point2, spreadCm: Double)? {
        guard tags.count >= 3, let s = tags.min(by: { $0.rangeCm < $1.rangeCm }) else { return nil }
        var pts: [(Point2, Double)] = []
        let r = s.rangeCm
        for gx in stride(from: -r, through: r, by: 50) {
            for gy in stride(from: -r, through: r, by: 50) where gx * gx + gy * gy <= r * r {
                let p = Point2(s.position.x + gx, s.position.y + gy)
                if let w = walkable, !w.isWalkable(p) { continue }
                pts.append((p, penalty(tags, p)))
            }
        }
        guard let best = pts.map(\.1).min() else { return nil }
        let near = pts.filter { $0.1 <= best + 0.5 }.map(\.0)
        let c = Point2(near.reduce(0) { $0 + $1.x } / Double(near.count), near.reduce(0) { $0 + $1.y } / Double(near.count))
        let rms = (near.reduce(0) { $0 + $1.distance(to: c) * $1.distance(to: c) } / Double(near.count)).squareRoot()
        return (c, max(rms, 100))
    }

    /// Point closest to p that lies inside at least frac of the circles (nil if none)
    public static func nearestConsistent(_ tags: [Tag], to p: Point2, frac: Double = 0.6, searchCm: Double = 2500,
                                         walkable: WalkableMap? = nil) -> Point2? {
        guard !tags.isEmpty else { return nil }
        var best: (Point2, Double)?
        for gx in stride(from: -searchCm, through: searchCm, by: 50) {
            for gy in stride(from: -searchCm, through: searchCm, by: 50) {
                let d = (gx * gx + gy * gy).squareRoot()
                guard d <= searchCm, best == nil || d < best!.1 else { continue }
                let q = Point2(p.x + gx, p.y + gy)
                if let w = walkable, !w.isWalkable(q) { continue }
                if agreement(tags, at: q) >= frac { best = (q, d) }
            }
        }
        return best?.0
    }

    /// Compass true bearing + map orientation (bearing of map up) → heading on the map (radians, 0 = map +y downwards, consistent with atan2(dx, dy))
    public static func mapHeading(compassDeg: Double, mapUpBearingDeg: Double) -> Double {
        let a = (compassDeg - mapUpBearingDeg) * .pi / 180     // clockwise from map up
        var h = Double.pi - a
        while h > .pi { h -= 2 * .pi }
        while h < -.pi { h += 2 * .pi }
        return h
    }
}
