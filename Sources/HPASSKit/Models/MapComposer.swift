import Foundation

/// Composes several scan segments into one map (deterministic: the same registry and segment data give the same map.json).
///
/// Rules:
/// 1. Enabled segments are processed in time order; each segment's elements go to map coordinates via `toMap` (walls, doors and windows by centre + rotation; furniture by converting the centre and back to the top-left corner;
///    polygons point by point).
/// 2. A `replace` segment first removes old content inside its footprint (its units grown by 30 cm): walls are cut where they enter the footprint; doors, windows, furniture and other elements go by centre;
///    units by centroid. New units inherit the id, category and name of the units they replace. Old walls outside the footprint that are parallel (≤ 5°) to a new wall of this segment
///    and within 60 cm of it are also cut along the new wall's extent (plus 30 cm at each end): an old wall far off is the reason for the rescan, and two parallel walls must not remain.
///    Where a new wall joins a remaining old wall, the new wall wins (they join only when both ends of the old wall are within 25 cm of the new wall's line, and then take that line; otherwise both stay).
/// 3. Dedup (only against earlier segments, never within one segment): walls = parallel ≤ 5°, perpendicular distance ≤ 25 cm, extents overlapping or gap ≤ 20 cm → union of extents;
///    door / window openings = same kind, centres ≤ 40 cm apart, angle ≤ 20°; furniture = same kind, centres ≤ 40 cm apart, width and depth each within ±30%.
/// 4. Units: the same room (centroids inside each other + area ratio 0.5–2) inherits the id; `append` keeps the old polygon, `replace` uses the new one.
///    In `append`, an unmatched new unit with ≥ 60% of its area inside existing units is treated as "half a room rescanned from inside an old one" and dropped (its walls still take part in dedup).
///    Global ids are assigned the first time a segment is composed, stored in `unitIds` and stable afterwards; the user's categories / names (`unitLabels`) are applied last.
/// 5. Furniture ids `Room-<category>-n` are renumbered globally after sorting by position; the canvas only grows. When content reaches past the margin (x or y below 100 cm)
///    everything is shifted by a whole multiple of 50 cm (`MapFrameShift`), and every segment's toMap, arAlign and the accumulated offset change with it.
/// 6. Root fields come from the first segment (floor name, source, floor ordinal, venue); geoRef / geoAnchor come from the first segment that has them, converted to map coordinates;
///    arAlign = the registry's reference AR frame → map. Finally `RoomMapBuilder.applyUnits` derives walkable areas, openings and labels.
public enum MapComposer {
    public struct Thresholds {
        public var wallAngleDeg = 5.0
        public var wallOffsetCm = 25.0
        public var wallGapCm = 20.0
        public var openingDistCm = 40.0
        public var openingAngleDeg = 20.0
        public var furnitureDistCm = 40.0
        public var furnitureSizeTol = 0.3
        public var unitMaxAreaRatio = 2.0
        /// replace: footprint growth
        public var replaceMarginCm = 30.0
        /// append: an unmatched new unit with this much of its area inside old units is dropped
        public var ghostUnitShare = 0.6
        /// replace: old walls outside the footprint, parallel to and this close to a new wall, are old measurements of the same wall along the new wall's extent and get cut
        public var replaceParallelCm = 60.0
        /// Pieces of a cut wall shorter than this are discarded
        public var minWallCm = 20.0
        /// Consistency check: a sample point this close to an existing wall counts as overlapping
        public var consistencyMatchCm = 30.0
        public var consistencyAngleDeg = 10.0
        public var sampleStepCm = 20.0
        /// This much of the composed result's unit area already in the old map → suggest "replace this area"
        public var replaceSuggestShare = 0.6
        public var marginCm = RoomMapBuilder.marginCm
        public init() {}
    }

    public enum ComposeError: Error, CustomStringConvertible {
        case missingScan(String)
        public var description: String {
            switch self { case .missingScan(let id): return L("composer.missingScan", "Map data of scan segment {0} is missing", id) }
        }
    }

    public struct Result {
        public var json: Data
        /// Updated registry (unit ids, replaced units, canvas, origin shift)
        public var registry: ScanRegistry
        /// Origin shift that happened in this composition (map coordinates + this amount); the App uses it to shift annotations and clear per-cell positioning data stored on the device
        public var originShift: Point2?
    }

    enum Kind { case wall, opening, furniture, other }

    struct Item {
        var kind: Kind
        var raw: [String: Any]
        var order: Int
        var seg: MapGeometry.Segment?
        var rect: MapGeometry.RectItem?
    }

    struct UnitW {
        var id: String
        var category: String
        var name: String?
        var poly: [Point2]
    }

    // MARK: Composition

    public static func compose(registry reg0: ScanRegistry, scans: [String: Data],
                               thresholds th: Thresholds = Thresholds()) throws -> Result {
        var reg = reg0
        let ordered = reg.ordered
        var roots: [String: [String: Any]] = [:]
        for s in ordered {
            if let d = scans[s.id] { roots[s.id] = try MapGeometry.root(d) } else if s.enabled { throw ComposeError.missingScan(s.id) }
        }
        var items: [Item] = []
        var units: [UnitW] = []
        var used = reg.reservedUnitIds

        for (k, rec) in ordered.enumerated() where rec.enabled {
            guard let root = roots[rec.id], let ri = reg.scans.firstIndex(where: { $0.id == rec.id }) else { continue }
            let t = rec.transform

            // 1. Units: assign global ids
            let priorEmpty = units.isEmpty
            var ids = rec.unitIds
            var thisScan: [UnitW] = []
            var taken = Set<String>()
            for u in MapGeometry.units(root) {
                let poly = u.polygon.map(t.toMap)
                var gid = ids[u.id]
                if gid == nil {
                    let c = MapGeometry.centroid(poly)
                    let match = units.filter { !taken.contains($0.id) && MapGeometry.sameRoom($0.poly, poly, maxAreaRatio: th.unitMaxAreaRatio) }
                        .min { MapGeometry.centroid($0.poly).distance(to: c) < MapGeometry.centroid($1.poly).distance(to: c) }
                    if let m = match { gid = m.id } else if priorEmpty && !used.contains(u.id) { gid = u.id } else { gid = ScanRegistry.nextUnitId(used: used) }
                }
                if taken.contains(gid!) { gid = ScanRegistry.nextUnitId(used: used.union(taken)) }
                ids[u.id] = gid!
                used.insert(gid!); taken.insert(gid!)
                // Same room: inherit the old category and name
                var nu = UnitW(id: gid!, category: u.category, name: u.name, poly: poly)
                if let old = units.first(where: { $0.id == gid! }) { nu.category = old.category; nu.name = old.name ?? u.name }
                thisScan.append(nu)
            }
            reg.scans[ri].unitIds = ids

            // 2. This segment's elements (derived labels / openings are dropped and regenerated at the end)
            let elements = (root["mapElementList"] as? [[String: Any]] ?? [])
                .filter { !MapGeometry.derivedTypes.contains($0["shapeType"] as? String ?? "") }
                .map { MapGeometry.transform(element: $0, by: t) }

            // 3. Replace: remove old content inside the footprint
            if rec.mode == .replace {
                var fp = thisScan.map(\.poly)
                if fp.isEmpty {
                    let hull = RoomMapBuilder.convexHull(elements.compactMap(MapGeometry.segment).flatMap { [$0.a, $0.b] })
                    if hull.count >= 3 { fp = [hull] }
                }
                func inFP(_ p: Point2) -> Bool { fp.contains { MapGeometry.isWithin($0, p, marginCm: th.replaceMarginCm) } }
                let newIds = Set(thisScan.map(\.id))
                var removed: [String] = []
                units.removeAll { u in
                    let hit = newIds.contains(u.id) || inFP(MapGeometry.centroid(u.poly))
                    if hit { removed.append(u.id) }
                    return hit
                }
                reg.scans[ri].replaces = removed.isEmpty ? nil : removed.sorted()
                var kept: [Item] = []
                for it in items {
                    if it.kind == .wall, let s = it.seg {
                        for piece in clip(s, inside: inFP, step: 5, minLen: th.minWallCm) {
                            var n = it
                            n.seg = piece
                            n.raw = piece == s ? it.raw : MapGeometry.element(piece, template: it.raw)
                            kept.append(n)
                        }
                    } else if let c = MapGeometry.center(it.raw), inFP(c) {
                        continue
                    } else {
                        kept.append(it)
                    }
                }
                items = kept
                // Old walls outside the footprint: the part parallel to and close to a new wall is an old measurement of the same wall (corridor walls, long walls shared by several rooms); cut it
                let newWalls = elements.compactMap(MapGeometry.segment).filter { $0.type == "MapWall" }
                if !newWalls.isEmpty {
                    var out: [Item] = []
                    for it in items {
                        guard it.kind == .wall, it.order < k, let s = it.seg else { out.append(it); continue }
                        let near = newWalls.filter { MapGeometry.lineAngleDiffDeg($0.rotationDeg, s.rotationDeg) <= th.wallAngleDeg }
                        if near.isEmpty { out.append(it); continue }
                        func covered(_ p: Point2) -> Bool {
                            near.contains { n in
                                let u = n.param(of: p)
                                return u >= -th.replaceMarginCm && u <= n.length + th.replaceMarginCm
                                    && abs(n.offset(of: p)) <= th.replaceParallelCm
                            }
                        }
                        for piece in clip(s, inside: covered, step: 5, minLen: th.minWallCm) {
                            var n = it
                            n.seg = piece
                            n.raw = piece == s ? it.raw : MapGeometry.element(piece, template: it.raw)
                            out.append(n)
                        }
                    }
                    items = out
                }
            }

            // 4. Merge units
            let prior = units
            for u in thisScan {
                if units.contains(where: { $0.id == u.id }) { continue }          // append: keep the old one for the same room
                if rec.mode == .append, !prior.isEmpty,
                   MapGeometry.shareInside(u.poly, prior.map(\.poly)) >= th.ghostUnitShare { continue }
                units.append(u)
            }

            // 5. Merge elements (dedup only against earlier segments)
            for e in elements {
                if let s = MapGeometry.segment(e) {
                    if s.type == "MapWall" {
                        // On replace, old walls are cut back at the footprint edge leaving a gap (the growth amount); the new wall must be able to bridge it
                        let gap = th.wallGapCm + (rec.mode == .replace ? th.replaceMarginCm : 0)
                        mergeWall(s, raw: e, order: k, into: &items, th, maxGap: gap, newerWins: rec.mode == .replace)
                    } else {
                        let dup = items.contains { it in
                            guard it.order < k, let o = it.seg, o.type == s.type else { return false }
                            return o.center.distance(to: s.center) <= th.openingDistCm
                                && MapGeometry.lineAngleDiffDeg(o.rotationDeg, s.rotationDeg) <= th.openingAngleDeg
                        }
                        if !dup { items.append(Item(kind: .opening, raw: e, order: k, seg: s, rect: nil)) }
                    }
                } else if MapGeometry.furnitureCategory(e) != nil, let r = MapGeometry.rect(e) {
                    let dup = items.contains { it in
                        guard it.order < k, it.kind == .furniture, let o = it.rect, o.category == r.category,
                              o.center.distance(to: r.center) <= th.furnitureDistCm else { return false }
                        func near(_ a: Double, _ b: Double) -> Bool { abs(a - b) <= th.furnitureSizeTol * max(a, b, 1) }
                        return (near(o.width, r.width) && near(o.height, r.height)) || (near(o.width, r.height) && near(o.height, r.width))
                    }
                    if !dup { items.append(Item(kind: .furniture, raw: e, order: k, seg: nil, rect: r)) }
                } else {
                    items.append(Item(kind: .other, raw: e, order: k, seg: nil, rect: nil))
                }
            }
        }

        // 6. User categories / names
        for i in units.indices {
            guard let l = reg.unitLabels[units[i].id] else { continue }
            if let c = l.category, !c.isEmpty { units[i].category = c }
            if let n = l.name { units[i].name = n.isEmpty ? nil : n }
        }

        // 7. Renumber furniture globally (by category, position)
        renumberFurniture(&items)

        // 8. Bounds, origin shift, canvas
        var pts = items.flatMap { MapGeometry.extentPoints($0.raw) } + units.flatMap(\.poly)
        var shiftOut: Point2?
        if let minX = pts.map(\.x).min(), let minY = pts.map(\.y).min() {
            let s = MapFrameShift.requiredShift(minX: minX, minY: minY, marginCm: th.marginCm)
            if s != .zero {
                let t = MapARTransform(pRef: s, aRef: .zero, phi: 0)
                for i in items.indices {
                    items[i].raw = MapGeometry.transform(element: items[i].raw, by: t)
                    items[i].seg = items[i].seg?.transformed(by: t)
                }
                for i in units.indices { units[i].poly = units[i].poly.map { $0 + s } }
                reg = reg.shifted(by: s)
                pts = pts.map { $0 + s }
                shiftOut = s
            }
        }
        let maxX = pts.map(\.x).max() ?? 0, maxY = pts.map(\.y).max() ?? 0
        let oldW = (reg.canvasCm?.count ?? 0) >= 2 ? reg.canvasCm![0] : 0
        let oldH = (reg.canvasCm?.count ?? 0) >= 2 ? reg.canvasCm![1] : 0
        let w = MapGeometry.r1(max(oldW, pts.isEmpty ? 0 : maxX + th.marginCm))
        let h = MapGeometry.r1(max(oldH, pts.isEmpty ? 0 : maxY + th.marginCm))
        reg.canvasCm = [w, h]

        // 9. Root fields
        let recomputed: Set<String> = ["mapElementList", "units", "floorPolygons", "obstaclePolygons", "connectors", "width", "height",
                                       "geoRef", "geoAnchor", "arAlign", "rotatedDeg", "scans", "frameId", "originOffsetCm", "geometryVersion"]
        var root: [String: Any] = [:]
        if let first = ordered.first, let br = roots[first.id] {
            for (k, v) in br where !recomputed.contains(k) { root[k] = v }
        }
        for key in ["ordinal", "venueId", "venueName"] where root[key] == nil {
            if let v = ordered.lazy.compactMap({ roots[$0.id]?[key] }).first { root[key] = v }
        }
        if let n = reg.name, !n.isEmpty { root["floorName"] = n }
        if let o = reg.ordinal { root["ordinal"] = o }
        if root["floorName"] == nil { root["floorName"] = reg.mapId }
        if root["source"] == nil { root["source"] = "roomplan" }
        // geoRef: look at enabled segments first
        let geoOrder = ordered.filter(\.enabled) + ordered.filter { !$0.enabled }
        for rec in geoOrder {
            guard let r = roots[rec.id], let g = GeoRef(dict: r["geoRef"] as? [String: Any]),
                  let cur = reg.scans.first(where: { $0.id == rec.id }) else { continue }
            let t = cur.transform
            root["geoRef"] = g.transformed(by: t).dict
            if var a = r["geoAnchor"] as? [String: Any], let x = MapGeometry.num(a["x"]), let y = MapGeometry.num(a["y"]) {
                let p = t.toMap(Point2(x, y))
                a["x"] = MapGeometry.r1(p.x); a["y"] = MapGeometry.r1(p.y)
                root["geoAnchor"] = a
            }
            break
        }
        if let f = reg.frameAlign {
            root["arAlign"] = MapGeometry.alignDict(f.transform)
            root["rotatedDeg"] = MapGeometry.r1(MapARTransform.wrapDeg(-f.phi * 180 / Double.pi))
        }
        root["width"] = w
        root["height"] = h
        root["mapElementList"] = items.map(\.raw)
        root["units"] = units.map { MapGeometry.unitDict(.init(id: $0.id, category: $0.category, name: $0.name, polygon: $0.poly)) }
        root["frameId"] = reg.frameId
        root["originOffsetCm"] = reg.originOffsetCm
        root["geometryVersion"] = reg.geometryVersion
        root["scans"] = reg.summary
        RoomMapBuilder.applyUnits(&root)
        return Result(json: try MapGeometry.data(root), registry: reg, originShift: shiftOut)
    }

    // MARK: Walls

    static func canMerge(_ base: MapGeometry.Segment, _ s: MapGeometry.Segment, _ th: Thresholds, maxGap: Double) -> MapGeometry.Segment? {
        guard MapGeometry.lineAngleDiffDeg(base.rotationDeg, s.rotationDeg) <= th.wallAngleDeg,
              abs(base.offset(of: s.center)) <= th.wallOffsetCm else { return nil }
        return MapGeometry.unionOnLine(base, s, maxGapCm: maxGap)
    }

    /// Merge with the new wall winning: join only when both ends of the old wall are within `wallOffsetCm` of the new wall's line and the direction differs by ≤ `wallAngleDeg`; the result takes the new wall's line
    /// (looking only at centres would rotate a long, slightly skewed old corridor wall onto the new line and move its far end too much)
    static func canMergeNewer(_ new: MapGeometry.Segment, _ old: MapGeometry.Segment, _ th: Thresholds, maxGap: Double) -> MapGeometry.Segment? {
        guard MapGeometry.lineAngleDiffDeg(new.rotationDeg, old.rotationDeg) <= th.wallAngleDeg,
              abs(new.offset(of: old.a)) <= th.wallOffsetCm, abs(new.offset(of: old.b)) <= th.wallOffsetCm else { return nil }
        return MapGeometry.unionOnLine(new, old, maxGapCm: maxGap)
    }

    /// Merges a new wall into existing walls. append: the old wall wins (the new one only adds length); replace (`newerWins`): the new wall wins and joined old walls move onto its line
    static func mergeWall(_ s: MapGeometry.Segment, raw: [String: Any], order k: Int, into items: inout [Item], _ th: Thresholds,
                          maxGap: Double, newerWins: Bool = false) {
        func isOld(_ i: Int) -> Bool { items[i].kind == .wall && items[i].order < k }
        func merge(_ base: MapGeometry.Segment, _ other: MapGeometry.Segment, _ gap: Double) -> MapGeometry.Segment? {
            newerWins ? canMergeNewer(base, other, th, maxGap: gap) : canMerge(base, other, th, maxGap: gap)
        }
        var mi: Int?
        for i in items.indices where isOld(i) {
            let u = newerWins ? canMergeNewer(s, items[i].seg!, th, maxGap: maxGap) : canMerge(items[i].seg!, s, th, maxGap: maxGap)
            if let u {
                items[i].seg = u; items[i].raw = MapGeometry.element(u, template: items[i].raw); mi = i
                break
            }
        }
        guard var m = mi else {
            items.append(Item(kind: .wall, raw: raw, order: k, seg: s, rect: nil))
            return
        }
        // The longer union may now join another old wall
        var changed = true
        while changed {
            changed = false
            for j in items.indices where j != m && isOld(j) {
                if let u = merge(items[m].seg!, items[j].seg!, th.wallGapCm) {
                    items[m].seg = u; items[m].raw = MapGeometry.element(u, template: items[m].raw)
                    items.remove(at: j)
                    if j < m { m -= 1 }
                    changed = true
                    break
                }
            }
        }
    }

    /// Cuts the part of a wall inside a region and returns the remaining pieces
    static func clip(_ s: MapGeometry.Segment, inside: (Point2) -> Bool, step: Double, minLen: Double) -> [MapGeometry.Segment] {
        let n = max(Int((s.length / step).rounded(.up)), 1)
        let h = s.length / Double(n)
        let flags = (0..<n).map { inside(s.a + s.direction * (h * (Double($0) + 0.5))) }
        guard flags.contains(true) else { return [s] }
        var out: [MapGeometry.Segment] = []
        var i = 0
        while i < n {
            if flags[i] { i += 1; continue }
            var j = i
            while j + 1 < n && !flags[j + 1] { j += 1 }
            let a = s.a + s.direction * (h * Double(i)), b = s.a + s.direction * (h * Double(j + 1))
            if a.distance(to: b) >= minLen {
                var p = s
                p.center = (a + b) * 0.5
                p.length = a.distance(to: b)
                out.append(p)
            }
            i = j + 1
        }
        return out
    }

    static func renumberFurniture(_ items: inout [Item]) {
        var byCat: [String: [Int]] = [:]
        for i in items.indices where items[i].kind == .furniture {
            if let c = items[i].rect?.category { byCat[c, default: []].append(i) }
        }
        for (cat, idx) in byCat {
            let sorted = idx.sorted { a, b in
                let p = items[a].rect!.center, q = items[b].rect!.center
                let py = (p.y / 10).rounded(), qy = (q.y / 10).rounded()
                if py != qy { return py < qy }
                let px = (p.x / 10).rounded(), qx = (q.x / 10).rounded()
                if px != qx { return px < qx }
                return a < b
            }
            for (n, i) in sorted.enumerated() { items[i].raw["code"] = "Room-\(cat)-\(n + 1)" }
        }
    }

    // MARK: Checks before merging

    /// Wall consistency between a new segment (placed via toMap) and the existing map: overlap length, mean / max perpendicular offset.
    /// Used by the merge preview and the "check after visual relocalization": too little overlap or a large offset asks the user to confirm or align by hand.
    public static func consistency(new: Data, toMap t: MapARTransform, existing: Data,
                                   thresholds th: Thresholds = Thresholds()) throws -> ScanRegistry.Quality {
        let src = MapGeometry.segments(try MapGeometry.root(new), types: ["MapWall"]).map { $0.transformed(by: t) }
        let dst = MapGeometry.segments(try MapGeometry.root(existing), types: ["MapWall"])
        var overlap = 0.0, sum = 0.0, mx = 0.0
        for s in src {
            let pts = s.samples(step: th.sampleStepCm)
            let h = s.length / Double(max(pts.count, 1))
            for p in pts {
                var best = Double.infinity
                for d in dst where MapGeometry.lineAngleDiffDeg(d.rotationDeg, s.rotationDeg) <= th.consistencyAngleDeg {
                    let u = d.param(of: p)
                    guard u >= -10, u <= d.length + 10 else { continue }
                    best = min(best, abs(d.offset(of: p)))
                }
                if best <= th.consistencyMatchCm { overlap += h; sum += best * h; mx = max(mx, best) }
            }
        }
        return ScanRegistry.Quality(overlapCm: overlap.rounded(), residualCm: overlap > 0 ? (sum / overlap * 10).rounded() / 10 : 0,
                                    maxResidualCm: overlap > 0 ? (mx * 10).rounded() / 10 : nil)
    }

    /// Fraction of the new segment's unit area already inside units of the old map (placed via toMap)
    public static func shareInsideExisting(new: Data, toMap t: MapARTransform, existing: Data) throws -> Double {
        let newPolys = MapGeometry.units(try MapGeometry.root(new)).map { $0.polygon.map(t.toMap) }
        let old = MapGeometry.units(try MapGeometry.root(existing)).map(\.polygon)
        let total = newPolys.reduce(0) { $0 + MapGeometry.area($1) }
        guard total > 0 else { return 0 }
        return newPolys.reduce(0) { $0 + MapGeometry.area($1) * MapGeometry.shareInside($1, old) } / total
    }

    /// Suggested composition mode: most of the new segment inside the old map → replace this area (rescan / refine), otherwise append (continue the scan)
    public static func suggestedMode(new: Data, toMap t: MapARTransform, existing: Data,
                                     thresholds th: Thresholds = Thresholds()) throws -> ScanRegistry.Mode {
        try shareInsideExisting(new: new, toMap: t, existing: existing) >= th.replaceSuggestShare ? .replace : .append
    }
}
