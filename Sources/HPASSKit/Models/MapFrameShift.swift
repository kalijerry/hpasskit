import Foundation

/// Map origin shift: when new content extends to x < 0 or y < 0 (continued scanning to the left / up), shift the whole map once so coordinates start at the margin again.
///
/// Only the map itself is handled: map.json (elements, units, floor / obstacle polygons, connectors, geoRef lon0/lat0, geoAnchor,
/// arAlign.pRef, width/height, cumulative originOffsetCm) and the feature-map sidecar (`WorldMapSidecar.shifted`, frameId unchanged).
/// Grid-based phone data (magnetic map / paint / BLE) is cleared anyway when the geometry changes (sizes no longer match), so it is not moved;
/// survey session files are not rewritten: session meta records the offset at recording time and readers convert by the difference (`SurveySessionLoader`).
///
/// The shift must be a multiple of `stepCm` (50 cm, a common multiple of the 50 cm field cells and 25 cm paint cells).
public enum MapFrameShift {
    public static let stepCm = 50.0

    public enum ShiftError: Error, CustomStringConvertible {
        case notMultiple(Point2)
        public var description: String {
            switch self { case .notMultiple(let p): return L("frameShift.notMultiple", "Origin shift {0} is not a multiple of {1} cm", p, Int(MapFrameShift.stepCm)) }
        }
    }

    /// The shift needed to leave a marginCm margin when the content's minimum coordinate is (minX, minY) (rounded up to a multiple of stepCm; 0 when not needed)
    public static func requiredShift(minX: Double, minY: Double, marginCm: Double = RoomMapBuilder.marginCm) -> Point2 {
        func need(_ m: Double) -> Double {
            guard m < marginCm - 0.05 else { return 0 }
            return ((marginCm - m) / stepCm).rounded(.up) * stepCm
        }
        return Point2(need(minX), need(minY))
    }

    static func check(_ s: Point2) throws {
        func ok(_ v: Double) -> Bool { abs(v / stepCm - (v / stepCm).rounded()) < 1e-9 }
        guard ok(s.x), ok(s.y) else { throw ShiftError.notMultiple(s) }
    }

    /// Shift the whole map.json (new = old + shift)
    public static func apply(mapJSON: Data, shift: Point2) throws -> Data {
        try check(shift)
        var root = try MapGeometry.root(mapJSON)
        apply(&root, shift: shift)
        return try MapGeometry.data(root)
    }

    /// Same, editing the dictionary directly
    public static func apply(_ root: inout [String: Any], shift s: Point2) {
        let t = MapARTransform(pRef: s, aRef: .zero, phi: 0)
        let r1 = MapGeometry.r1
        func shiftPoly(_ v: Any?) -> [Double] { MapGeometry.flat(MapGeometry.polygon(v).map { $0 + s }) }
        if let els = root["mapElementList"] as? [[String: Any]] {
            root["mapElementList"] = els.map { MapGeometry.transform(element: $0, by: t) }
        }
        if var units = root["units"] as? [[String: Any]] {
            for i in units.indices { units[i]["polygon"] = shiftPoly(units[i]["polygon"]) }
            root["units"] = units
        }
        for k in ["floorPolygons", "obstaclePolygons"] {
            if let polys = root[k] as? [Any] { root[k] = polys.map { shiftPoly($0) } }
        }
        if var conns = root["connectors"] as? [[String: Any]] {
            for i in conns.indices {
                if let x = MapGeometry.num(conns[i]["x"]), let y = MapGeometry.num(conns[i]["y"]) {
                    conns[i]["x"] = r1(x + s.x); conns[i]["y"] = r1(y + s.y)
                }
                if conns[i]["polygon"] != nil { conns[i]["polygon"] = shiftPoly(conns[i]["polygon"]) }
            }
            root["connectors"] = conns
        }
        if let g = GeoRef(dict: root["geoRef"] as? [String: Any]) { root["geoRef"] = g.transformed(by: t).dict }
        if var a = root["geoAnchor"] as? [String: Any], let x = MapGeometry.num(a["x"]), let y = MapGeometry.num(a["y"]) {
            a["x"] = r1(x + s.x); a["y"] = r1(y + s.y)
            root["geoAnchor"] = a
        }
        if let al = MapGeometry.arAlign(root) { root["arAlign"] = MapGeometry.alignDict(al.translated(by: s)) }
        if let w = MapGeometry.num(root["width"]) { root["width"] = r1(w + s.x) }
        if let h = MapGeometry.num(root["height"]) { root["height"] = r1(h + s.y) }
        let o = root["originOffsetCm"] as? [Any] ?? []
        let ox = (o.count >= 2 ? MapGeometry.num(o[0]) : nil) ?? 0, oy = (o.count >= 2 ? MapGeometry.num(o[1]) : nil) ?? 0
        root["originOffsetCm"] = [ox + s.x, oy + s.y]
    }
}
