import Foundation

// MARK: - Map

/// Shelf (map element shapeType == "MapShelf"). x/y/width/height in cm, rotation in degrees.
public struct ShelfRect: Hashable {
    public var code: String
    public var x: Double
    public var y: Double
    public var width: Double
    public var height: Double
    public var rotation: Double
    public var subsection: Int
    /// Physical height (cm). Absent in venue maps (nil; 3D uses a uniform shelf height); present for furniture from room scans.
    public var heightCm: Double?

    public init(code: String, x: Double, y: Double, width: Double, height: Double, rotation: Double, subsection: Int = 1,
                heightCm: Double? = nil) {
        self.heightCm = heightCm
        self.code = code
        self.x = x
        self.y = y
        self.width = width
        self.height = height
        self.rotation = rotation
        self.subsection = subsection
    }
}

/// Aisle (map element shapeType == "MapCross"): centre-line segment a→b, lineWidth is the aisle width. In cm.
public struct CrossSegment: Hashable {
    public var code: String
    public var a: Point2
    public var b: Point2
    public var lineWidth: Double

    public init(code: String, a: Point2, b: Point2, lineWidth: Double) {
        self.code = code
        self.a = a
        self.b = b
        self.lineWidth = lineWidth
    }
}

/// Parsed venue floor map.
public struct StoreMap {
    public var mapId: Int?
    public var floorId: Int?
    public var floorName: String?
    public var width: Double
    public var height: Double
    public var shelves: [ShelfRect]
    public var crosses: [CrossSegment]
    /// Other elements (MapPillar etc.), only for drawing: shapeType + bounding rectangle
    public var others: [(shapeType: String, x: Double, y: Double, width: Double, height: Double, rotation: Double)]
    /// Walkable floor (polygons, cm). Room-scan maps have no aisles and use this as the walkable area; empty for venue maps.
    public var floor: [[Point2]] = []
    /// Room-scan maps: ARKit world coordinates (of the scan, and of the visual feature map) → map coordinates. Used directly to compute the position after visual relocalization.
    public var arAlign: MapARTransform?
    /// Units (room / corridor / restroom…, `units` in map.json): id + IMDF category + floor polygon (cm).
    /// Empty for maps without `units` (older IMDF conversions); see `roomUnits`.
    public var units: [MapUnit] = []
    /// Polygons of non-walkable units (`obstaclePolygons` in map.json: structure, equipment rooms, non-public areas…)
    public var obstacleFloor: [[Point2]] = []
    /// Cumulative shift of the map origin (cm, see `MapFrameShift`). Sessions record the value at recording time; map coordinates are converted by the difference when reading
    public var originOffsetCm: Point2 = .zero
    /// Identity of the reference AR frame (written by the scan registry); missing in old maps
    public var frameId: String?

    public init(mapId: Int? = nil, floorId: Int? = nil, floorName: String? = nil,
                width: Double, height: Double, shelves: [ShelfRect], crosses: [CrossSegment],
                others: [(shapeType: String, x: Double, y: Double, width: Double, height: Double, rotation: Double)] = []) {
        self.mapId = mapId
        self.floorId = floorId
        self.floorName = floorName
        self.width = width
        self.height = height
        self.shelves = shelves
        self.crosses = crosses
        self.others = others
    }
}

/// One unit on the map (room, corridor…). polygon is in map coordinates (cm).
public struct MapUnit: Hashable {
    public var id: String
    /// IMDF unit category (room / walkway / restroom / structure …), lowercase
    public var category: String
    public var name: String?
    public var polygon: [Point2]

    public init(id: String, category: String = "room", name: String? = nil, polygon: [Point2]) {
        self.id = id
        self.category = category.lowercased()
        self.name = name
        self.polygon = polygon
    }

    public var isWalkable: Bool { IMDFUnitCategory.isWalkable(category) }
}

/// Rectangles described by "centre + length + thickness + direction" such as walls / doors / openings (cm, degrees; width along the wall, thickness across it).
public struct MapRect: Hashable {
    public var center: Point2
    public var width: Double
    public var thickness: Double
    public var rotationDeg: Double

    public init(center: Point2, width: Double, thickness: Double, rotationDeg: Double) {
        self.center = center
        self.width = width
        self.thickness = thickness
        self.rotationDeg = rotationDeg
    }
}

extension StoreMap {
    /// Wall (MapWall). Only room-scan maps have walls; IMDF has none, unit boundaries are the walls.
    public var walls: [MapRect] {
        others.filter { $0.shapeType == "MapWall" }
            .map { MapRect(center: Point2($0.x, $0.y), width: $0.width, thickness: $0.height, rotationDeg: $0.rotation) }
    }

    /// Doors and openings (MapDoor, MapOpening): where one can walk between rooms.
    public var doors: [MapRect] {
        others.filter { $0.shapeType == "MapDoor" || $0.shapeType == "MapOpening" }
            .map { MapRect(center: Point2($0.x, $0.y), width: $0.width, thickness: $0.height, rotationDeg: $0.rotation) }
    }

    /// Units for room constraints: `units` when present; otherwise (older IMDF conversions) each walkable floor polygon becomes a room, numbered F1, F2…
    public var roomUnits: [MapUnit] {
        if !units.isEmpty { return units }
        return floor.enumerated().map { MapUnit(id: "F\($0.offset + 1)", category: "room", polygon: $0.element) }
    }
}

// MARK: - Fingerprints

/// RSSI interval of one shelf (distinguished by type) at a fingerprint point.
public struct ShelfRange: Hashable {
    public var shelfCode: String
    public var minRSSI: Int
    public var maxRSSI: Int
    /// 0 = reported by the tag / AP side, 1 = phone BLE scan
    public var type: Int

    public init(shelfCode: String, minRSSI: Int, maxRSSI: Int, type: Int) {
        self.shelfCode = shelfCode
        self.minRSSI = minRSSI
        self.maxRSSI = maxRSSI
        self.type = type
    }
}

/// Fingerprint point. x/y in cm.
public struct FingerprintPoint: Hashable {
    public var id: String
    public var x: Double
    public var y: Double
    public var ranges: [ShelfRange]
    public var neighbours: [String]

    public init(id: String, x: Double, y: Double, ranges: [ShelfRange], neighbours: [String]) {
        self.id = id
        self.x = x
        self.y = y
        self.ranges = ranges
        self.neighbours = neighbours
    }

    public var position: Point2 { Point2(x, y) }
}

// MARK: - Tags / products

/// Tag. shelfCode is normalised (see StoreDataLoader.normalizeShelfCode).
public struct TagItem: Hashable {
    public var id: String
    public var shelfCode: String
    public var rawShelfCode: String?
    public var x: Double?
    public var y: Double?
    public var sku: String?
    public var itemName: String?
    public var ean: String?

    public init(id: String, shelfCode: String, rawShelfCode: String? = nil, x: Double? = nil, y: Double? = nil,
                sku: String? = nil, itemName: String? = nil, ean: String? = nil) {
        self.id = id
        self.shelfCode = shelfCode
        self.rawShelfCode = rawShelfCode
        self.x = x
        self.y = y
        self.sku = sku
        self.itemName = itemName
        self.ean = ean
    }
}

/// A product and all its tag positions (navigation targets).
public struct GoodsItem: Hashable {
    public var sku: String
    public var itemName: String?
    public var ean: String?
    public var positions: [TagItem]

    public init(sku: String, itemName: String? = nil, ean: String? = nil, positions: [TagItem]) {
        self.sku = sku
        self.itemName = itemName
        self.ean = ean
        self.positions = positions
    }
}

// MARK: - Loading

public enum StoreDataError: Error, CustomStringConvertible {
    case invalidJSON(String)
    case unsupportedFormat(String)

    public var description: String {
        switch self {
        case .invalidJSON(let s): return L("data.invalidJSON", "JSON parse error: {0}", s)
        case .unsupportedFormat(let s): return L("data.unsupportedFormat", "Unsupported data format: {0}", s)
        }
    }
}

/// Venue data file parsing. Several formats are accepted:
/// - map: { width, height, mapElementList: [...] }, elements distinguished by shapeType
/// - fingerprints: [FingerprintPoint] or [{floorId, fingerprintList: [FingerprintPoint]}], possibly wrapped once more in a JSON string
/// - tags: [TagItem] (flat list) or [{sku, itemName, ean, eslPositionList: [...]}] (product-position style)
public enum StoreDataLoader {

    /// Shelf code normalisation: replace "#" with "_" if present, otherwise append "_1".
    public static func normalizeShelfCode(_ code: String) -> String {
        code.contains("#") ? code.replacingOccurrences(of: "#", with: "_") : code + "_1"
    }

    // MARK: Map

    /// Which point of a rectangle element (x, y) refers to.
    ///
    /// Map data is Konva style: (x, y) of shelves / counters / blocks is the **top-left corner** of the rectangle,
    /// and `rotation` (degrees, clockwise, y down) is **about that corner**; only circles and waypoints are centres.
    /// Interpreting them as centres pushes whole shelves out onto the aisles (measured: 67 m of aisle covered;
    /// with the top-left interpretation, 0).
    public enum RectAnchor {
        case center
        case topLeft
    }

    /// Convert a "top-left + rotation about top-left" rectangle to "centre + rotation about centre"; the rest of the module uses centres.
    static func centerOfRect(x: Double, y: Double, width w: Double, height h: Double, rotationDeg: Double) -> Point2 {
        let r = rotationDeg * Double.pi / 180
        let c = cos(r), s = sin(r)           // u = (c, s) along width, v = (−s, c) along height
        return Point2(x + c * w / 2 - s * h / 2, y + s * w / 2 + c * h / 2)
    }

    /// "Other element" types interpreted by top-left corner (the rest, such as Circle and MapRoadPoint, are centres already).
    private static let topLeftOtherTypes: Set<String> = ["MapTableFeature", "Rect", "MapPillar"]

    public static func loadMap(_ data: Data, rectAnchor: RectAnchor = .topLeft) throws -> StoreMap {
        guard let root = try unwrap(data) as? [String: Any] else {
            throw StoreDataError.unsupportedFormat("map root is not an object")
        }
        let elements = root["mapElementList"] as? [[String: Any]] ?? []
        var shelves: [ShelfRect] = []
        var crosses: [CrossSegment] = []
        var others: [(shapeType: String, x: Double, y: Double, width: Double, height: Double, rotation: Double)] = []
        for e in elements {
            let type = e["shapeType"] as? String ?? ""
            switch type {
            case "MapShelf":
                let w = num(e["width"]) ?? 0, h = num(e["height"]) ?? 0, rot = num(e["rotation"]) ?? 0
                var c = Point2(num(e["x"]) ?? 0, num(e["y"]) ?? 0)
                if rectAnchor == .topLeft { c = centerOfRect(x: c.x, y: c.y, width: w, height: h, rotationDeg: rot) }
                shelves.append(ShelfRect(code: e["code"] as? String ?? "",
                                         x: c.x, y: c.y, width: w, height: h, rotation: rot,
                                         subsection: Int(num(e["subsection"]) ?? 1),
                                         heightCm: num(e["heightCm"])))
            case "MapCross":
                let pts = (e["points"] as? [Any] ?? []).compactMap(num)
                guard pts.count >= 4 else { continue }
                crosses.append(CrossSegment(code: e["code"] as? String ?? "",
                                            a: Point2(pts[0], pts[1]), b: Point2(pts[2], pts[3]),
                                            lineWidth: num(e["lineWidth"]) ?? 0))
            default:
                if let x = num(e["x"]), let y = num(e["y"]) {
                    let w = num(e["width"]) ?? 0, h = num(e["height"]) ?? 0, rot = num(e["rotation"]) ?? 0
                    var c = Point2(x, y)
                    if rectAnchor == .topLeft && topLeftOtherTypes.contains(type) {
                        c = centerOfRect(x: x, y: y, width: w, height: h, rotationDeg: rot)
                    }
                    others.append((type, c.x, c.y, w, h, rot))
                }
            }
        }
        var map = StoreMap(mapId: (num(root["mapId"])).map { Int($0) },
                           floorId: (num(root["floorId"])).map { Int($0) },
                           floorName: root["floorName"] as? String,
                           width: num(root["width"]) ?? 0, height: num(root["height"]) ?? 0,
                           shelves: shelves, crosses: crosses, others: others)
        // Maps generated by room scans: floorPolygons = [[x0, y0, x1, y1, …], …] (cm)
        if let polys = root["floorPolygons"] as? [[Any]] {
            map.floor = polys.map { arr in
                let v = arr.compactMap(num)
                return stride(from: 0, to: v.count - 1, by: 2).map { Point2(v[$0], v[$0 + 1]) }
            }.filter { $0.count >= 3 }
        }
        func poly(_ v: Any?) -> [Point2] {
            let f = (v as? [Any] ?? []).compactMap(num)
            return stride(from: 0, to: f.count - 1, by: 2).map { Point2(f[$0], f[$0 + 1]) }
        }
        if let us = root["units"] as? [[String: Any]] {
            map.units = us.enumerated().compactMap { k, u in
                let p = poly(u["polygon"])
                guard p.count >= 3 else { return nil }
                let id = (u["id"]).map(str) ?? "U\(k + 1)"
                return MapUnit(id: id, category: u["category"] as? String ?? "room", name: u["name"] as? String, polygon: p)
            }
        }
        if let polys = root["obstaclePolygons"] as? [Any] {
            map.obstacleFloor = polys.map(poly).filter { $0.count >= 3 }
        }
        if let a = root["arAlign"] as? [String: Any], let phi = num(a["phi"]), let x = num(a["pRefX"]), let y = num(a["pRefY"]) {
            map.arAlign = MapARTransform(pRef: Point2(x, y), aRef: Point2(num(a["aRefX"]) ?? 0, num(a["aRefY"]) ?? 0), phi: phi)
        }
        if let o = root["originOffsetCm"] as? [Any], o.count >= 2, let ox = num(o[0]), let oy = num(o[1]) {
            map.originOffsetCm = Point2(ox, oy)
        }
        map.frameId = root["frameId"] as? String
        return map
    }

    // MARK: Fingerprints

    /// - Parameter floorId: for multi-floor files take only this floor; nil merges all.
    public static func loadFingerprints(_ data: Data, floorId: Int? = nil) throws -> [FingerprintPoint] {
        guard let list = try unwrap(data) as? [[String: Any]] else {
            throw StoreDataError.unsupportedFormat("fingerprint root is not an array")
        }
        var rawPoints: [[String: Any]] = []
        for item in list {
            if let fl = item["fingerprintList"] as? [[String: Any]] {
                if let floorId, let f = num(item["floorId"]), Int(f) != floorId { continue }
                rawPoints += fl
            } else {
                rawPoints.append(item)
            }
        }
        return rawPoints.map { p in
            let ranges = (p["data"] as? [[String: Any]] ?? []).map { d in
                ShelfRange(shelfCode: d["shelfCode"] as? String ?? "",
                           minRSSI: Int(num(d["minRSSI"]) ?? -100),
                           maxRSSI: Int(num(d["maxRSSI"]) ?? 0),
                           type: Int(num(d["type"]) ?? 0))
            }
            let neighbours = (p["neighbourIds"] as? [Any] ?? []).map(str)
            return FingerprintPoint(id: str(p["num"] ?? ""), x: num(p["x"]) ?? 0, y: num(p["y"]) ?? 0,
                                    ranges: ranges, neighbours: neighbours)
        }
    }

    // MARK: Tags / products

    /// Read the tag list (both formats return a flat tag list).
    public static func loadTagItems(_ data: Data) throws -> [TagItem] {
        try loadGoods(data).flatMap(\.positions)
    }

    /// Read the product list. The flat tag format is grouped by sku (tags without sku go to sku = "").
    public static func loadGoods(_ data: Data) throws -> [GoodsItem] {
        guard let list = try unwrap(data) as? [[String: Any]] else {
            throw StoreDataError.unsupportedFormat("tag / product root is not an array")
        }
        var goods: [GoodsItem] = []
        var flat: [String: GoodsItem] = [:]
        var flatOrder: [String] = []
        for item in list {
            if let positions = item["eslPositionList"] as? [[String: Any]] {
                let sku = str(item["sku"] ?? "")
                let name = item["itemName"] as? String
                let ean = item["ean"] as? String
                let tags = positions.compactMap { tag($0, sku: sku, name: name, ean: ean) }
                goods.append(GoodsItem(sku: sku, itemName: name, ean: ean, positions: tags))
            } else if let e = tag(item, sku: nil, name: nil, ean: nil) {
                let key = e.sku ?? ""
                if flat[key] == nil {
                    flat[key] = GoodsItem(sku: key, itemName: e.itemName, ean: e.ean, positions: [])
                    flatOrder.append(key)
                }
                flat[key]!.positions.append(e)
            }
        }
        return goods + flatOrder.compactMap { flat[$0] }
    }

    /// Tag ID → normalised shelf code.
    public static func tagToShelf(_ items: [TagItem]) -> [String: String] {
        var m: [String: String] = [:]
        for e in items where !e.id.isEmpty { m[e.id] = e.shelfCode }
        return m
    }

    // MARK: Internals

    private static func tag(_ d: [String: Any], sku: String?, name: String?, ean: String?) -> TagItem? {
        guard let id = d["id"].map(str), !id.isEmpty else { return nil }
        let raw = d["shelfCode"] as? String
        return TagItem(id: id,
                       shelfCode: normalizeShelfCode(raw ?? "null"),
                       rawShelfCode: raw,
                       x: num(d["x"]) ?? num(d["transX"]),
                       y: num(d["y"]) ?? num(d["transY"]),
                       sku: sku ?? (d["sku"].map(str)),
                       itemName: name ?? (d["itemName"] as? String),
                       ean: ean ?? (d["ean"] as? String))
    }

    /// Parse JSON; if the result is a string (encoded once more), parse it again.
    static func unwrap(_ data: Data) throws -> Any {
        var obj: Any
        do {
            obj = try JSONSerialization.jsonObject(with: data, options: [.fragmentsAllowed])
        } catch {
            throw StoreDataError.invalidJSON(error.localizedDescription)
        }
        if let s = obj as? String, let inner = s.trimmingCharacters(in: .whitespacesAndNewlines).data(using: .utf8) {
            do {
                obj = try JSONSerialization.jsonObject(with: inner, options: [.fragmentsAllowed])
            } catch {
                throw StoreDataError.invalidJSON("inner JSON: \(error.localizedDescription)")
            }
        }
        // Server envelope: { code, message, success, data: … }; data may itself be a JSON string.
        if let dict = obj as? [String: Any], let inner = dict["data"],
           dict["success"] != nil || dict["code"] != nil || dict["message"] != nil {
            obj = inner
            if let s = obj as? String, let bytes = s.trimmingCharacters(in: .whitespacesAndNewlines).data(using: .utf8) {
                do {
                    obj = try JSONSerialization.jsonObject(with: bytes, options: [.fragmentsAllowed])
                } catch {
                    throw StoreDataError.invalidJSON("JSON in the data field: \(error.localizedDescription)")
                }
            }
        }
        return obj
    }

    /// Number or numeric string → Double.
    static func num(_ v: Any?) -> Double? {
        switch v {
        case let n as NSNumber: return n.doubleValue
        case let s as String: return Double(s.trimmingCharacters(in: .whitespaces))
        default: return nil
        }
    }

    /// Any scalar → String (integers without a decimal point).
    static func str(_ v: Any) -> String {
        switch v {
        case let s as String: return s
        case let n as NSNumber:
            let d = n.doubleValue
            return d == d.rounded() && abs(d) < 1e15 ? String(Int64(d)) : n.stringValue
        default: return "\(v)"
        }
    }
}
