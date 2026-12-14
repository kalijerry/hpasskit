import Foundation

/// Converts a room scan (Apple RoomPlan) into the same JSON as venue maps (`mapElementList` etc.),
/// so 2D / 3D display, walkable area, survey collection and positioning can use it directly.
///
/// Input is in ARKit world coordinates (metres, horizontal plane (x, z), same handedness as map (x, y)); output is map coordinates (cm, y down).
/// The whole room is rotated so that most walls are axis-aligned (RoomPlan's world orientation follows the phone at scan start).
public enum RoomMapBuilder {
    /// One scanned object: wall / door / window / furniture.
    public struct Item {
        /// Category (furniture: bed, table, sofa…; walls etc. are determined by the array they are in)
        public var category: String
        /// Centre, ARKit (x, z), metres
        public var center: Point2
        /// Length along its own x axis (metres): length for walls, doors, windows; width for furniture
        public var width: Double
        /// Length along its own z axis (metres): depth for furniture, thickness for walls (RoomPlan gives 0; drawn as 10 cm)
        public var depth: Double
        /// Height (metres)
        public var height: Double
        /// Direction of its own x axis in the (x, z) plane (radians) = atan2(col0.z, col0.x)
        public var yaw: Double

        public init(category: String, center: Point2, width: Double, depth: Double, height: Double, yaw: Double) {
            self.category = category; self.center = center; self.width = width; self.depth = depth
            self.height = height; self.yaw = yaw
        }
    }

    public struct Input {
        public var walls: [Item] = []
        public var doors: [Item] = []
        public var windows: [Item] = []
        public var openings: [Item] = []
        public var objects: [Item] = []
        /// Floor polygons, ARKit (x, z), metres. RoomPlan provides them since iOS 17; otherwise the convex hull of wall end points
        public var floors: [[Point2]] = []
        /// Multi-room scan (iOS 17 StructureBuilder): one unit per room / corridor. Replaces `floors` when non-empty
        public var rooms: [Room] = []
        /// Level ordinal (IMDF level.ordinal, 0 = ground level)
        public var ordinal: Int?
        /// Venue (multi-level scans of one building are grouped and exported as one IMDF)
        public var venueId: String?
        public var venueName: String?
        /// GPS + true-north heading recorded at the entrance, used to compute `geoRef`
        public var geoAnchor: GeoAnchor?
        public init() {}
    }

    /// A room / corridor / elevator lobby: floor polygon + id; IMDF category and name are chosen on the phone after scanning
    public struct Room {
        public var id: String
        /// Floor polygon, ARKit (x, z), metres
        public var floor: [Point2]
        /// IMDF unit category (room / walkway / restroom / elevator / stairs …)
        public var category: String
        public var name: String?
        public init(id: String, floor: [Point2], category: String = "room", name: String? = nil) {
            self.id = id; self.floor = floor; self.category = category; self.name = name
        }
    }

    /// One GPS + heading record at the entrance (position and phone heading in ARKit world coordinates)
    public struct GeoAnchor {
        /// Phone position when recorded, ARKit (x, z), metres
        public var arPosition: Point2
        /// Direction of the phone heading in the ARKit (x, z) plane (radians) = atan2(dir.z, dir.x)
        public var arYaw: Double
        public var lon: Double
        public var lat: Double
        /// CLHeading.trueHeading (degrees, clockwise from true north)
        public var trueHeadingDeg: Double
        /// GPS horizontal accuracy (metres), recorded only
        public var accuracyM: Double?
        public init(arPosition: Point2, arYaw: Double, lon: Double, lat: Double, trueHeadingDeg: Double, accuracyM: Double? = nil) {
            self.arPosition = arPosition; self.arYaw = arYaw; self.lon = lon; self.lat = lat
            self.trueHeadingDeg = trueHeadingDeg; self.accuracyM = accuracyM
        }
    }

    /// Margin around the content (cm)
    public static let marginCm = 100.0

    /// - Parameters:
    ///   - unitIdPrefix: unit id prefix (e.g. "s2-", so scan segments built separately do not collide); nil = unchanged (R1, R2… or the input room ids)
    ///   - frameId: identity of this scan's AR frame (for the scan registry); `frameId` / `geometryVersion` / `originOffsetCm` are written only when given,
    ///     otherwise the output is exactly as before
    /// - Returns: map JSON (can be saved directly as map.json) and the parsed map.
    public static func build(_ input: Input, name: String, unitIdPrefix: String? = nil, frameId: String? = nil,
                             geometryVersion: Int64? = nil) throws -> (json: Data, map: StoreMap) {
        // 1. Room main direction: wall directions weighted by length (mod 90°), rotated to axis-aligned
        var s4 = 0.0, c4 = 0.0
        for w in input.walls { s4 += w.width * sin(4 * w.yaw); c4 += w.width * cos(4 * w.yaw) }
        let theta = (s4 == 0 && c4 == 0) ? 0 : atan2(s4, c4) / 4
        let ct = cos(-theta), st = sin(-theta)
        func rot(_ p: Point2) -> Point2 { Point2(p.x * ct - p.y * st, p.x * st + p.y * ct) }

        // 2. Floor: one per room for multi-room scans; otherwise the convex hull of wall end points
        var floors = input.rooms.isEmpty ? input.floors : input.rooms.map(\.floor).filter { $0.count >= 3 }
        if floors.isEmpty {
            var pts: [Point2] = []
            for w in input.walls {
                let u = Point2(cos(w.yaw), sin(w.yaw)) * (w.width / 2)
                pts.append(w.center + u); pts.append(w.center - u)
            }
            let hull = convexHull(pts)
            if hull.count >= 3 { floors = [hull] }
        }

        // 3. Bounds (after rotation, metres)
        var minX = Double.infinity, minY = Double.infinity, maxX = -Double.infinity, maxY = -Double.infinity
        func grow(_ p: Point2) { minX = min(minX, p.x); maxX = max(maxX, p.x); minY = min(minY, p.y); maxY = max(maxY, p.y) }
        func corners(_ it: Item) -> [Point2] {
            let u = Point2(cos(it.yaw), sin(it.yaw)), v = Point2(-sin(it.yaw), cos(it.yaw))
            let hw = it.width / 2, hd = max(it.depth, 0.1) / 2
            return [it.center + u * hw + v * hd, it.center + u * hw - v * hd, it.center - u * hw + v * hd, it.center - u * hw - v * hd]
        }
        for it in input.walls + input.doors + input.windows + input.openings + input.objects { corners(it).map(rot).forEach(grow) }
        for f in floors { f.map(rot).forEach(grow) }
        guard minX.isFinite else { throw StoreDataError.unsupportedFormat("the scan has neither walls nor furniture") }

        let m = marginCm
        func toMap(_ p: Point2) -> Point2 { let q = rot(p); return Point2((q.x - minX) * 100 + m, (q.y - minY) * 100 + m) }
        func deg(_ yaw: Double) -> Double {
            var d = (yaw - theta) * 180 / Double.pi
            while d <= -180 { d += 360 }
            while d > 180 { d -= 360 }
            return (d * 10).rounded() / 10
        }
        func r1(_ v: Double) -> Double { (v * 10).rounded() / 10 }

        var elements: [[String: Any]] = []
        // Walls, doors, windows, openings: written by centre (these types are interpreted as centres on load)
        func flat(_ items: [Item], _ type: String, thickness: Double) {
            for it in items {
                let c = toMap(it.center)
                elements.append(["shapeType": type, "x": r1(c.x), "y": r1(c.y), "width": r1(it.width * 100),
                                 "height": thickness, "rotation": deg(it.yaw), "heightCm": r1(it.height * 100)])
            }
        }
        flat(input.walls, "MapWall", thickness: 10)
        flat(input.doors, "MapDoor", thickness: 14)
        flat(input.windows, "MapWindow", thickness: 14)
        flat(input.openings, "MapOpening", thickness: 14)
        // Furniture: written as MapShelf (Konva style: top-left + rotation about top-left), id Room-category-n
        var counter: [String: Int] = [:]
        for it in input.objects {
            let c = toMap(it.center)
            let w = it.width * 100, h = it.depth * 100, rd = deg(it.yaw)
            let r = rd * Double.pi / 180
            let tl = Point2(c.x - (cos(r) * w / 2 - sin(r) * h / 2), c.y - (sin(r) * w / 2 + cos(r) * h / 2))
            counter[it.category, default: 0] += 1
            elements.append(["shapeType": "MapShelf", "code": "Room-\(it.category)-\(counter[it.category]!)",
                             "x": r1(tl.x), "y": r1(tl.y), "width": r1(w), "height": r1(h), "rotation": rd,
                             "heightCm": r1(it.height * 100)])
        }
        func flatPoly(_ f: [Point2]) -> [Double] { f.flatMap { p -> [Double] in let q = toMap(p); return [r1(q.x), r1(q.y)] } }
        // Units: one per room for multi-room scans; for a single room (or old data) one room per floor polygon, ids R1, R2…
        var rooms: [Room] = input.rooms.isEmpty
            ? floors.enumerated().map { Room(id: "R\($0.offset + 1)", floor: $0.element) }
            : input.rooms.filter { $0.floor.count >= 3 }
        if let pre = unitIdPrefix, !pre.isEmpty { for i in rooms.indices { rooms[i].id = pre + rooms[i].id } }
        let units: [[String: Any]] = rooms.map { r in
            var u: [String: Any] = ["id": r.id, "category": r.category, "polygon": flatPoly(r.floor)]
            if let n = r.name, !n.isEmpty { u["name"] = n }
            return u
        }
        var root: [String: Any] = [
            "width": r1((maxX - minX) * 100 + 2 * m), "height": r1((maxY - minY) * 100 + 2 * m),
            "floorName": name, "source": "roomplan", "rotatedDeg": r1(theta * 180 / Double.pi),
            "mapElementList": elements, "units": units,
            // ARKit (x, z) cm → map: map = pRef + R(φ)·a, φ = −θ, pRef = margin − bounds origin
            "arAlign": ["phi": -theta, "pRefX": m - minX * 100, "pRefY": m - minY * 100, "aRefX": 0, "aRefY": 0],
        ]
        if let f = frameId {
            root["frameId"] = f
            root["originOffsetCm"] = [0.0, 0.0]
            root["geometryVersion"] = geometryVersion ?? 1
        }
        if let o = input.ordinal { root["ordinal"] = o }
        if let v = input.venueId { root["venueId"] = v }
        if let v = input.venueName { root["venueName"] = v }
        if let a = input.geoAnchor {
            // A yaw in ARKit is yaw − θ in the map
            let p = toMap(a.arPosition)
            let g = GeoRef.fromAnchor(mapPoint: p, lon: a.lon, lat: a.lat, trueHeadingDeg: a.trueHeadingDeg,
                                      mapDirectionDeg: (a.arYaw - theta) * 180 / Double.pi, marginCm: 0)
            root["geoRef"] = g.dict
            var anchor: [String: Any] = ["lon": a.lon, "lat": a.lat, "trueHeadingDeg": a.trueHeadingDeg,
                                         "x": r1(p.x), "y": r1(p.y)]
            if let acc = a.accuracyM { anchor["accuracyM"] = acc }
            root["geoAnchor"] = anchor
        }
        applyUnits(&root)
        let data = try JSONSerialization.data(withJSONObject: root, options: [.prettyPrinted, .sortedKeys])
        return (data, try StoreDataLoader.loadMap(data))
    }

    // MARK: One scanned room → unit

    /// One scanned room becomes one unit: the largest floor polygon, or the convex hull of wall end points without a floor;
    /// category: stairs if it has stairs, otherwise suggested from the RoomPlan room type (`IMDFUnitCategory.suggest`), otherwise room.
    /// id = prefix + "R" + (index + 1). The app only extracts data from CapturedRoom (ARKit (x, z), metres).
    public static func roomUnit(floors: [[Point2]], walls: [Item], sectionLabel: String?, hasStairs: Bool,
                                index: Int, prefix: String = "") -> Room? {
        var poly = floors.filter { $0.count >= 3 }.max { MapGeometry.area($0) < MapGeometry.area($1) } ?? []
        if poly.count < 3 {
            var pts: [Point2] = []
            for w in walls {
                let u = Point2(cos(w.yaw), sin(w.yaw)) * (w.width / 2)
                pts.append(w.center + u); pts.append(w.center - u)
            }
            poly = convexHull(pts)
        }
        guard poly.count >= 3 else { return nil }
        let cat = hasStairs ? "stairs" : (IMDFUnitCategory.suggest(roomPlanSection: sectionLabel) ?? "room")
        return Room(id: "\(prefix)R\(index + 1)", floor: poly, category: cat)
    }

    // MARK: Units (room category, name)

    /// Regenerate derived fields from `units`: `floorPolygons` (walkable units), `obstaclePolygons` (non-walkable units),
    /// `connectors` (elevator / stairs / escalator…, same format as imdf_convert), MapLabel / MapConnector in `mapElementList`.
    /// Call once after changing a unit's category or name. Old maps without `units` are untouched.
    public static func applyUnits(_ root: inout [String: Any]) {
        guard let units = root["units"] as? [[String: Any]] else { return }
        var walk: [[Double]] = [], obst: [[Double]] = [], conns: [[String: Any]] = []
        var elements = (root["mapElementList"] as? [[String: Any]] ?? []).filter {
            let t = $0["shapeType"] as? String
            return t != "MapLabel" && t != "MapConnector"
        }
        func r1(_ v: Double) -> Double { (v * 10).rounded() / 10 }
        for u in units {
            let flat = numbers(u["polygon"])
            let poly = stride(from: 0, to: flat.count - 1, by: 2).map { Point2(flat[$0], flat[$0 + 1]) }
            guard poly.count >= 3 else { continue }
            let id = u["id"] as? String ?? ""
            let cat = (u["category"] as? String ?? "room").lowercased()
            if !IMDFUnitCategory.isWalkable(cat) { obst.append(flat); continue }
            walk.append(flat)
            let c = polygonCentroid(poly)
            if IMDFUnitCategory.isConnector(cat) {
                var conn: [String: Any] = ["id": id, "category": cat, "x": r1(c.x), "y": r1(c.y), "polygon": flat]
                if let o = root["ordinal"] { conn["ordinal"] = o }
                conns.append(conn)
                elements.append(["shapeType": "MapConnector", "code": id, "category": cat,
                                 "x": r1(c.x), "y": r1(c.y), "width": 0, "height": 0, "rotation": 0])
            }
            if let n = u["name"] as? String, !n.isEmpty {
                elements.append(["shapeType": "MapLabel", "code": id, "text": n, "category": cat,
                                 "x": r1(c.x), "y": r1(c.y), "width": 0, "height": 0, "rotation": 0])
            }
        }
        root["floorPolygons"] = walk
        root["obstaclePolygons"] = obst
        root["connectors"] = conns
        root["mapElementList"] = elements
    }

    /// Numeric arrays in JSON (NSNumber / Double / Int all accepted)
    static func numbers(_ v: Any?) -> [Double] {
        (v as? [Any] ?? []).compactMap { x -> Double? in
            if let d = x as? Double { return d }
            if let n = x as? NSNumber { return n.doubleValue }
            if let i = x as? Int { return Double(i) }
            return nil
        }
    }

    /// Change one unit's category / name (nil = unchanged; empty name = remove the name); returns the new map.json.
    public static func relabel(_ json: Data, unitId: String, category: String? = nil, name: String? = nil) throws -> Data {
        try update(json) { root in
            var units = root["units"] as? [[String: Any]] ?? []
            guard let i = units.firstIndex(where: { ($0["id"] as? String) == unitId }) else { return }
            if let c = category { units[i]["category"] = c }
            if let n = name {
                let t = n.trimmingCharacters(in: .whitespacesAndNewlines)
                if t.isEmpty { units[i].removeValue(forKey: "name") } else { units[i]["name"] = t }
            }
            root["units"] = units
        }
    }

    /// Change map.json fields (level ordinal, level name, venue, geoRef, units…); derived fields are updated too.
    public static func update(_ json: Data, _ change: (inout [String: Any]) -> Void) throws -> Data {
        guard var root = try JSONSerialization.jsonObject(with: json) as? [String: Any] else {
            throw StoreDataError.unsupportedFormat("map root is not an object")
        }
        change(&root)
        if let o = root["ordinal"], var conns = root["connectors"] as? [[String: Any]] {
            for i in conns.indices { conns[i]["ordinal"] = o }
            root["connectors"] = conns
        }
        applyUnits(&root)
        return try JSONSerialization.data(withJSONObject: root, options: [.prettyPrinted, .sortedKeys])
    }

    /// Units in map.json (map coordinates, cm), for tapping rooms on the phone.
    public struct Unit: Identifiable, Equatable {
        public var id: String
        public var category: String
        public var name: String?
        public var polygon: [Point2]
    }

    public static func units(_ json: Data) -> [Unit] {
        guard let root = (try? JSONSerialization.jsonObject(with: json)) as? [String: Any] else { return [] }
        return (root["units"] as? [[String: Any]] ?? []).compactMap { u in
            let f = numbers(u["polygon"])
            let poly = stride(from: 0, to: f.count - 1, by: 2).map { Point2(f[$0], f[$0 + 1]) }
            guard poly.count >= 3, let id = u["id"] as? String else { return nil }
            return Unit(id: id, category: u["category"] as? String ?? "room", name: u["name"] as? String, polygon: poly)
        }
    }

    /// Polygon area centroid (vertex mean when degenerate)
    public static func polygonCentroid(_ p: [Point2]) -> Point2 {
        var a = 0.0, cx = 0.0, cy = 0.0
        for i in p.indices {
            let q = p[i], r = p[(i + 1) % p.count]
            let c = q.x * r.y - r.x * q.y
            a += c; cx += (q.x + r.x) * c; cy += (q.y + r.y) * c
        }
        if abs(a) < 1e-9 {
            let n = Double(max(p.count, 1))
            return Point2(p.reduce(0) { $0 + $1.x } / n, p.reduce(0) { $0 + $1.y } / n)
        }
        return Point2(cx / (3 * a), cy / (3 * a))
    }

    /// Whether a point is inside a polygon (ray casting)
    public static func polygonContains(_ poly: [Point2], _ p: Point2) -> Bool {
        var inside = false
        var j = poly.count - 1
        for i in poly.indices {
            let a = poly[i], b = poly[j]
            if (a.y > p.y) != (b.y > p.y), p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x { inside.toggle() }
            j = i
        }
        return inside
    }

    /// Convex hull (Andrew's monotone chain), counter-clockwise.
    public static func convexHull(_ pts: [Point2]) -> [Point2] {
        let p = pts.sorted { $0.x != $1.x ? $0.x < $1.x : $0.y < $1.y }
        guard p.count >= 3 else { return p }
        func cross(_ o: Point2, _ a: Point2, _ b: Point2) -> Double { (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x) }
        var lower: [Point2] = [], upper: [Point2] = []
        for q in p {
            while lower.count >= 2 && cross(lower[lower.count - 2], lower[lower.count - 1], q) <= 0 { lower.removeLast() }
            lower.append(q)
        }
        for q in p.reversed() {
            while upper.count >= 2 && cross(upper[upper.count - 2], upper[upper.count - 1], q) <= 0 { upper.removeLast() }
            upper.append(q)
        }
        return Array(lower.dropLast() + upper.dropLast())
    }
}
