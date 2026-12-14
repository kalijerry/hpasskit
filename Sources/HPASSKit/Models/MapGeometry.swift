import Foundation

/// Geometry read/write layer for map.json elements: turns what is in `mapElementList` / `units` into typed geometry (segments, rotated rectangles, polygons),
/// applies rigid transforms and writes it back in the same format (existing keys kept, coordinates to 1 decimal). Used by scan-segment composition (`MapComposer`),
/// geometric alignment (`RigidAlign2D`) and origin shifting (`MapFrameShift`) so none of them hand-write trigonometry.
///
/// Conventions (same as `RoomMapBuilder` / `StoreDataLoader`):
/// - MapWall / MapDoor / MapWindow / MapOpening: (x, y) is the **centre**, `width` the length, `height` the thickness,
///   `rotation` (degrees, clockwise with y down) the length direction;
/// - MapShelf and MapTableFeature / Rect / MapPillar: (x, y) is the **top-left corner**, rotated about it;
/// - other elements with x / y are centres; `points` of MapCross is [x0, y0, x1, y1].
public enum MapGeometry {
    /// Linear elements interpreted by centre, with a length direction
    public static let linearTypes: Set<String> = ["MapWall", "MapDoor", "MapWindow", "MapOpening"]
    /// Rectangle elements interpreted by top-left corner
    public static let topLeftTypes: Set<String> = ["MapShelf", "MapTableFeature", "Rect", "MapPillar"]
    /// Elements derived from units, regenerated on composition
    public static let derivedTypes: Set<String> = ["MapLabel", "MapConnector"]

    // MARK: Numbers / angles

    public static func num(_ v: Any?) -> Double? {
        if let d = v as? Double { return d }
        if let n = v as? NSNumber { return n.doubleValue }
        if let i = v as? Int { return Double(i) }
        return nil
    }

    /// Round to 1 decimal (as written by RoomMapBuilder)
    public static func r1(_ v: Double) -> Double { (v * 10).rounded() / 10 }

    /// Normalise an angle to (−180, 180]
    public static func wrapDeg(_ d: Double) -> Double { MapARTransform.wrapDeg(d) }

    /// Angle between two directions (degrees) as lines, 0…90 (sign ignored)
    public static func lineAngleDiffDeg(_ a: Double, _ b: Double) -> Double {
        var d = abs(a - b).truncatingRemainder(dividingBy: 180)
        if d > 90 { d = 180 - d }
        return d
    }

    // MARK: Segments (walls / doors / windows / openings)

    public struct Segment: Equatable {
        public var type: String
        public var center: Point2
        public var length: Double
        /// Length direction (degrees)
        public var rotationDeg: Double
        /// Thickness (the element's height)
        public var thickness: Double
        public var heightCm: Double?

        public init(type: String, center: Point2, length: Double, rotationDeg: Double, thickness: Double, heightCm: Double? = nil) {
            self.type = type; self.center = center; self.length = length; self.rotationDeg = rotationDeg
            self.thickness = thickness; self.heightCm = heightCm
        }

        /// Both end points
        public init(type: String, a: Point2, b: Point2, thickness: Double, heightCm: Double? = nil) {
            let d = b - a
            self.init(type: type, center: (a + b) * 0.5, length: d.length,
                      rotationDeg: atan2(d.y, d.x) * 180 / Double.pi, thickness: thickness, heightCm: heightCm)
        }

        /// Unit direction vector
        public var direction: Point2 { let r = rotationDeg * Double.pi / 180; return Point2(cos(r), sin(r)) }
        public var a: Point2 { center - direction * (length / 2) }
        public var b: Point2 { center + direction * (length / 2) }

        /// Signed distance from a point to the segment's line (normal = direction turned left 90°)
        public func offset(of p: Point2) -> Double { let u = direction; return (p - a).cross(u) * -1 }
        /// Projection parameter of a point on the line (from a, cm)
        public func param(of p: Point2) -> Double { (p - a).dot(direction) }

        /// Points every step cm along the line (including near both ends)
        public func samples(step: Double) -> [Point2] {
            guard length > 0 else { return [center] }
            let n = max(Int((length / step).rounded(.down)), 1)
            let h = length / Double(n)
            return (0..<n).map { a + direction * (h * (Double($0) + 0.5)) }
        }

        public func transformed(by t: MapARTransform) -> Segment {
            var s = self
            s.center = t.toMap(center)
            s.rotationDeg = MapGeometry.wrapDeg(rotationDeg + t.angleDeg)
            return s
        }
    }

    /// Linear element → segment; nil if not a linear element
    public static func segment(_ e: [String: Any]) -> Segment? {
        guard let type = e["shapeType"] as? String, linearTypes.contains(type),
              let x = num(e["x"]), let y = num(e["y"]) else { return nil }
        return Segment(type: type, center: Point2(x, y), length: num(e["width"]) ?? 0, rotationDeg: num(e["rotation"]) ?? 0,
                       thickness: num(e["height"]) ?? 10, heightCm: num(e["heightCm"]))
    }

    /// Write a segment back to an element: x / y / width / height / rotation / heightCm changed on top of `template`
    public static func element(_ s: Segment, template: [String: Any] = [:]) -> [String: Any] {
        var e = template
        e["shapeType"] = s.type
        e["x"] = r1(s.center.x); e["y"] = r1(s.center.y)
        e["width"] = r1(s.length); e["height"] = s.thickness
        e["rotation"] = r1(wrapDeg(s.rotationDeg))
        if let h = s.heightCm { e["heightCm"] = r1(h) }
        return e
    }

    /// All linear elements in the map (optionally filtered by type)
    public static func segments(_ root: [String: Any], types: Set<String> = linearTypes) -> [Segment] {
        (root["mapElementList"] as? [[String: Any]] ?? []).compactMap(segment).filter { types.contains($0.type) }
    }

    /// Union of the intervals of two segments on one line: project `s` onto the line of `base` and return the merged segment (position, direction, thickness from base, larger height).
    /// nil when the intervals do not overlap and the gap exceeds maxGapCm.
    public static func unionOnLine(_ base: Segment, _ s: Segment, maxGapCm: Double) -> Segment? {
        let t1 = base.param(of: s.a), t2 = base.param(of: s.b)
        let lo = min(t1, t2), hi = max(t1, t2)
        let gap = max(lo - base.length, -hi, 0)
        guard gap <= maxGapCm else { return nil }
        let a = base.a + base.direction * min(0, lo), b = base.a + base.direction * max(base.length, hi)
        var out = base
        out.center = (a + b) * 0.5
        out.length = a.distance(to: b)
        if let h = s.heightCm { out.heightCm = max(base.heightCm ?? h, h) }
        return out
    }

    // MARK: Rotated rectangles (furniture)

    /// Top-left + rotation about top-left → centre
    public static func rectCenter(topLeft p: Point2, width w: Double, height h: Double, rotationDeg: Double) -> Point2 {
        StoreDataLoader.centerOfRect(x: p.x, y: p.y, width: w, height: h, rotationDeg: rotationDeg)
    }

    /// Centre → top-left (inverse of `rectCenter`)
    public static func rectTopLeft(center c: Point2, width w: Double, height h: Double, rotationDeg: Double) -> Point2 {
        let r = rotationDeg * Double.pi / 180
        let cs = cos(r), sn = sin(r)
        return Point2(c.x - (cs * w / 2 - sn * h / 2), c.y - (sn * w / 2 + cs * h / 2))
    }

    public struct RectItem: Equatable {
        public var category: String
        public var center: Point2
        public var width: Double
        public var height: Double
        public var rotationDeg: Double
    }

    /// MapShelf (scanned furniture) → centre representation; category from the middle part of the id `Room-category-n`, otherwise the whole id
    public static func rect(_ e: [String: Any]) -> RectItem? {
        guard let type = e["shapeType"] as? String, topLeftTypes.contains(type),
              let x = num(e["x"]), let y = num(e["y"]) else { return nil }
        let w = num(e["width"]) ?? 0, h = num(e["height"]) ?? 0, rot = num(e["rotation"]) ?? 0
        return RectItem(category: furnitureCategory(e) ?? type, center: rectCenter(topLeft: Point2(x, y), width: w, height: h, rotationDeg: rot),
                        width: w, height: h, rotationDeg: rot)
    }

    /// Category in a room-scan furniture id `Room-category-n`; nil for other ids
    public static func furnitureCategory(_ e: [String: Any]) -> String? {
        guard let code = e["code"] as? String, code.hasPrefix("Room-") else { return nil }
        let parts = code.split(separator: "-")
        guard parts.count >= 3 else { return nil }
        return parts[1..<(parts.count - 1)].joined(separator: "-")
    }

    // MARK: Rigid transforms of elements

    /// Rigid transform of one element (map coordinates → new map coordinates); other keys are kept unchanged
    public static func transform(element e: [String: Any], by t: MapARTransform) -> [String: Any] {
        var e = e
        let type = e["shapeType"] as? String ?? ""
        let dDeg = t.angleDeg
        if let pts = e["points"] as? [Any] {
            let v = pts.compactMap(num)
            var out: [Double] = []
            for i in stride(from: 0, to: v.count - 1, by: 2) {
                let q = t.toMap(Point2(v[i], v[i + 1])); out += [r1(q.x), r1(q.y)]
            }
            e["points"] = out
        }
        guard let x = num(e["x"]), let y = num(e["y"]) else { return e }
        let rot = num(e["rotation"]) ?? 0
        if topLeftTypes.contains(type) {
            let w = num(e["width"]) ?? 0, h = num(e["height"]) ?? 0
            let c = t.toMap(rectCenter(topLeft: Point2(x, y), width: w, height: h, rotationDeg: rot))
            let nr = r1(wrapDeg(rot + dDeg))
            let tl = rectTopLeft(center: c, width: w, height: h, rotationDeg: nr)
            e["x"] = r1(tl.x); e["y"] = r1(tl.y); e["rotation"] = nr
        } else {
            let c = t.toMap(Point2(x, y))
            e["x"] = r1(c.x); e["y"] = r1(c.y)
            if e["rotation"] != nil && dDeg != 0 { e["rotation"] = r1(wrapDeg(rot + dDeg)) }
        }
        return e
    }

    /// Reference point (centre) of an element, for bounds and region tests
    public static func center(_ e: [String: Any]) -> Point2? {
        if let r = rect(e) { return r.center }
        if let pts = e["points"] as? [Any] {
            let v = pts.compactMap(num)
            if v.count >= 4 { return Point2((v[0] + v[2]) / 2, (v[1] + v[3]) / 2) }
        }
        guard let x = num(e["x"]), let y = num(e["y"]) else { return nil }
        return Point2(x, y)
    }

    /// Points an element occupies (segment ends, rectangle corners, centres of other elements), for bounds
    public static func extentPoints(_ e: [String: Any]) -> [Point2] {
        if let s = segment(e) { return [s.a, s.b] }
        if let r = rect(e) {
            let rr = r.rotationDeg * Double.pi / 180
            let u = Point2(cos(rr), sin(rr)) * (r.width / 2), v = Point2(-sin(rr), cos(rr)) * (r.height / 2)
            return [r.center + u + v, r.center + u - v, r.center - u + v, r.center - u - v]
        }
        if let pts = e["points"] as? [Any] {
            let v = pts.compactMap(num)
            return stride(from: 0, to: v.count - 1, by: 2).map { Point2(v[$0], v[$0 + 1]) }
        }
        return center(e).map { [$0] } ?? []
    }

    // MARK: Polygons

    /// [x0, y0, x1, y1, …] → points
    public static func polygon(_ v: Any?) -> [Point2] {
        let f = (v as? [Any] ?? []).compactMap(num)
        return stride(from: 0, to: f.count - 1, by: 2).map { Point2(f[$0], f[$0 + 1]) }
    }

    public static func flat(_ poly: [Point2]) -> [Double] { poly.flatMap { [r1($0.x), r1($0.y)] } }

    /// Area (absolute, cm²)
    public static func area(_ p: [Point2]) -> Double {
        var s = 0.0
        for i in p.indices { let a = p[i], b = p[(i + 1) % p.count]; s += a.x * b.y - b.x * a.y }
        return abs(s) / 2
    }

    public static func centroid(_ p: [Point2]) -> Point2 { RoomMapBuilder.polygonCentroid(p) }

    /// Distance from a point to the polygon boundary
    public static func distanceToBoundary(_ p: Point2, _ poly: [Point2]) -> Double {
        var best = Double.infinity
        for i in poly.indices {
            best = min(best, distanceToSegment(p, poly[i], poly[(i + 1) % poly.count]))
        }
        return best
    }

    public static func distanceToSegment(_ p: Point2, _ a: Point2, _ b: Point2) -> Double {
        let d = b - a, l2 = d.dot(d)
        guard l2 > 1e-12 else { return p.distance(to: a) }
        let t = min(max((p - a).dot(d) / l2, 0), 1)
        return p.distance(to: a + d * t)
    }

    /// The point is inside the polygon, or outside but within marginCm of the boundary (grown polygon test)
    public static func isWithin(_ poly: [Point2], _ p: Point2, marginCm: Double) -> Bool {
        guard poly.count >= 3 else { return false }
        if pointInPolygon(p, poly) { return true }
        return marginCm > 0 && distanceToBoundary(p, poly) <= marginCm
    }

    /// Share of `poly`'s area that falls inside the union of `others` (approximated by sampling a step-cm grid)
    public static func shareInside(_ poly: [Point2], _ others: [[Point2]], step: Double = 20) -> Double {
        guard poly.count >= 3, !others.isEmpty else { return 0 }
        let xs = poly.map(\.x), ys = poly.map(\.y)
        var n = 0, k = 0
        var y = ys.min()! + step / 2
        while y < ys.max()! {
            var x = xs.min()! + step / 2
            while x < xs.max()! {
                let p = Point2(x, y)
                if pointInPolygon(p, poly) {
                    n += 1
                    if others.contains(where: { pointInPolygon(p, $0) }) { k += 1 }
                }
                x += step
            }
            y += step
        }
        return n == 0 ? 0 : Double(k) / Double(n)
    }

    /// Whether two units are the same room: either centroid lies in the other, and the area ratio is within [1/ratio, ratio]
    public static func sameRoom(_ a: [Point2], _ b: [Point2], maxAreaRatio: Double = 2) -> Bool {
        guard a.count >= 3, b.count >= 3 else { return false }
        let aa = area(a), ab = area(b)
        guard aa > 0, ab > 0, max(aa, ab) / min(aa, ab) <= maxAreaRatio else { return false }
        return pointInPolygon(centroid(a), b) || pointInPolygon(centroid(b), a)
    }

    // MARK: Units

    public struct UnitPolygon: Equatable {
        public var id: String
        public var category: String
        public var name: String?
        public var polygon: [Point2]
        public init(id: String, category: String, name: String?, polygon: [Point2]) {
            self.id = id; self.category = category; self.name = name; self.polygon = polygon
        }
    }

    public static func units(_ root: [String: Any]) -> [UnitPolygon] {
        (root["units"] as? [[String: Any]] ?? []).compactMap { u in
            let poly = polygon(u["polygon"])
            guard poly.count >= 3, let id = u["id"] as? String else { return nil }
            return UnitPolygon(id: id, category: u["category"] as? String ?? "room", name: u["name"] as? String, polygon: poly)
        }
    }

    public static func unitDict(_ u: UnitPolygon) -> [String: Any] {
        var d: [String: Any] = ["id": u.id, "category": u.category, "polygon": flat(u.polygon)]
        if let n = u.name, !n.isEmpty { d["name"] = n }
        return d
    }

    // MARK: JSON

    public static func root(_ json: Data) throws -> [String: Any] {
        guard var r = try JSONSerialization.jsonObject(with: json) as? [String: Any] else {
            throw StoreDataError.unsupportedFormat("map root is not an object")
        }
        if let d = r["data"] as? [String: Any], r["mapElementList"] == nil { r = d }
        return r
    }

    public static func data(_ root: [String: Any]) throws -> Data {
        try JSONSerialization.data(withJSONObject: root, options: [.prettyPrinted, .sortedKeys])
    }

    /// arAlign in map.json
    public static func arAlign(_ root: [String: Any]) -> MapARTransform? {
        guard let a = root["arAlign"] as? [String: Any], let phi = num(a["phi"]), let x = num(a["pRefX"]), let y = num(a["pRefY"]) else { return nil }
        return MapARTransform(pRef: Point2(x, y), aRef: Point2(num(a["aRefX"]) ?? 0, num(a["aRefY"]) ?? 0), phi: phi)
    }

    public static func alignDict(_ t: MapARTransform) -> [String: Any] {
        ["phi": t.phi, "pRefX": t.pRef.x, "pRefY": t.pRef.y, "aRefX": t.aRef.x, "aRefY": t.aRef.y]
    }
}

extension GeoRef {
    /// geoRef after a rigid transform of map coordinates (new = t.toMap(old)): the longitude/latitude of a physical point does not change.
    public func transformed(by t: MapARTransform) -> GeoRef {
        var g = self
        g.rotationDeg = GeoRef.wrapDeg(rotationDeg - t.angleDeg)
        let ll = toLonLat(t.toAR(Point2(marginCm, marginCm)))
        g.lon0 = ll.lon
        g.lat0 = ll.lat
        return g
    }
}
