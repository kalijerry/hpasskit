import Foundation

/// Map geometry fingerprint (NAV-001).
///
/// Caches used to decide whether the map changed by "count / id" (number of aisles, shelves, doors and walls, unit ids).
/// Moving a wall, a door or a shelf, or changing an aisle's direction without changing counts, left walkable areas, the room graph, the route planner and the shelf ray model
/// on the old geometry. This computes a stable 64-bit hash (FNV-1a) over the **actual coordinates**, quantized to 0.1 mm,
/// identical across processes and devices (Swift's randomized Hasher is not used).
public struct MapGeometryHasher {
    private var h: UInt64 = 0xcbf2_9ce4_8422_2325

    public init() {}

    public mutating func add(_ v: UInt64) {
        var x = v
        for _ in 0..<8 {
            h ^= x & 0xff
            h = h &* 0x0000_0100_0000_01b3
            x >>= 8
        }
    }

    public mutating func add(_ v: Int) { add(UInt64(bitPattern: Int64(v))) }

    public mutating func add(_ d: Double) {
        guard d.isFinite else { add(UInt64.max); return }
        // 0.1 mm quantization: last-bit float noise (reading JSON, shifting and shifting back) does not count as a change
        add(UInt64(bitPattern: Int64((d * 100).rounded())))
    }

    public mutating func add(_ p: Point2) { add(p.x); add(p.y) }

    public mutating func add(_ s: String) {
        add(s.utf8.count)
        for b in s.utf8 { h ^= UInt64(b); h = h &* 0x0000_0100_0000_01b3 }
    }

    public mutating func add(_ s: String?) {
        if let s { add(1); add(s) } else { add(0) }
    }

    public mutating func add(_ poly: [Point2]) {
        add(poly.count)
        for p in poly { add(p) }
    }

    public var value: UInt64 { h }
    public var hex: String { String(format: "%016llx", h) }
}

extension StoreMap {
    /// Fingerprint of all geometry that affects **positioning and navigation**: size, shelves (position / size / rotation), aisles (end points / width),
    /// floor polygons, units (id / category / polygon), non-walkable polygons, walls / doors / openings and other elements, origin shift, AR transform and frame id.
    /// Any change (even with the same counts) changes the value; caches (walkable area, room graph, planner, ray model) should be keyed on it.
    public var geometryHash: String {
        var g = MapGeometryHasher()
        g.add(width); g.add(height)
        g.add(shelves.count)
        for s in shelves {
            g.add(s.code); g.add(s.x); g.add(s.y); g.add(s.width); g.add(s.height); g.add(s.rotation)
            g.add(s.subsection); g.add(s.heightCm ?? -1)
        }
        g.add(crosses.count)
        for c in crosses { g.add(c.code); g.add(c.a); g.add(c.b); g.add(c.lineWidth) }
        g.add(others.count)
        for o in others { g.add(o.shapeType); g.add(o.x); g.add(o.y); g.add(o.width); g.add(o.height); g.add(o.rotation) }
        g.add(floor.count)
        for p in floor { g.add(p) }
        g.add(units.count)
        for u in units { g.add(u.id); g.add(u.category); g.add(u.polygon) }
        g.add(obstacleFloor.count)
        for p in obstacleFloor { g.add(p) }
        g.add(originOffsetCm)
        if let a = arAlign { g.add(1); g.add(a.pRef); g.add(a.aRef); g.add(a.phi) } else { g.add(0) }
        g.add(frameId)
        return g.hex
    }
}
