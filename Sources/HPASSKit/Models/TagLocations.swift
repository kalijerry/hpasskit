import Foundation

/// Tag location table exported by the venue system (CSV): tag id → aisle / bay / level / sequence / product barcode / planogram.
///
/// Aisle A002 + bay 07 corresponds to map shelf Shelf-002-07 (a few without zero padding are written Shelf-26-14).
/// Most tags have a position matching a map shelf, but some table positions are wrong, so:
/// - as the **base map** for coarse BLE positioning: tag positions exist even where nobody surveyed; positions learned from surveys are more accurate and used when available;
/// - find mode: locate the shelf by tag / barcode / planogram name, then find the tag by its live signal.
public struct TagLocation: Hashable {
    public var id: String
    public var aisle: String
    public var bay: String
    public var level: String
    public var seq: String
    public var productCode: String
    public var plano: String
    /// Matched map shelf (nil = no position in the table or no such shelf in the map)
    public var shelfCode: String?
    public var position: Point2?

    public var label: String {
        aisle.isEmpty ? L("tags.noLocation", "(no location in table)") : L("tags.location", "{0} bay {1} level {2}", aisle, bay, level) + (seq.isEmpty ? "" : " #\(seq)")
    }
}

public enum TagLocations {
    /// Parse the CSV (with or without BOM, \r\n fine; columns found by header name). With a map, shelf positions are matched as well.
    public static func parse(_ text: String, map: StoreMap?) -> [TagLocation] {
        let lines = text.split(whereSeparator: \.isNewline).map(String.init)
        guard let head = lines.first else { return [] }
        let cols = splitCSV(head.replacingOccurrences(of: "\u{FEFF}", with: ""))
        func col(_ keys: [String]) -> Int? { cols.firstIndex { c in keys.contains { c.localizedCaseInsensitiveContains($0) } } }
        guard let iId = col(["ESL_ID", "eslId"]) else { return [] }
        let iAisle = col(["Aisle"]), iBay = col(["Bay"]), iShelf = cols.firstIndex { $0.trimmingCharacters(in: .whitespaces) == "Shelf" }
        let iSeq = col(["ShelfSeq"]), iProd = col(["productCode", LegacyAppText.barcodeHeader]), iPlano = col(["planoName", LegacyAppText.planogramHeader])
        var shelves: [String: ShelfRect] = [:]
        for s in map?.shelves ?? [] { shelves[s.code] = s }
        var out: [TagLocation] = []
        for line in lines.dropFirst() {
            let c = splitCSV(line)
            func v(_ i: Int?) -> String { i.flatMap { $0 < c.count ? c[$0].trimmingCharacters(in: .whitespaces) : nil } ?? "" }
            let id = v(iId).uppercased()
            guard !id.isEmpty else { continue }
            var e = TagLocation(id: id, aisle: v(iAisle), bay: v(iBay), level: v(iShelf), seq: v(iSeq),
                                productCode: v(iProd), plano: v(iPlano), shelfCode: nil, position: nil)
            if let a = Int(e.aisle.filter(\.isNumber)), let b = Int(e.bay.filter(\.isNumber)) {
                for code in [String(format: "Shelf-%03d-%02d", a, b), String(format: "Shelf-%d-%02d", a, b)] {
                    if let s = shelves[code] { e.shelfCode = code; e.position = Point2(s.x, s.y); break }
                }
            }
            out.append(e)
        }
        return out
    }

    /// BLE base map: table positions (shelf centres) by default. Coarse BLE positioning from the table alone measured a 1.6–3.4 m median, better than survey-learned positions (biased towards walked paths);
    /// learned positions are used only when they differ from the table by > mismatchCm with enough readings (the table is probably wrong / the tag moved); tags missing from the table use learned positions.
    public static func seededBLEMap(_ locs: [TagLocation], learned: BLEFingerprintMap?, mismatchCm: Double = 1000,
                                    minSamples: Int = 5) -> BLEFingerprintMap {
        var tags: [String: BLEFingerprintMap.Tag] = [:]
        for e in locs { if let p = e.position { tags[e.id] = .init(x: p.x, y: p.y, maxRssi: -70, samples: 0) } }
        for (id, t) in learned?.tags ?? [:] {
            if let table = tags[id] {
                if t.samples >= minSamples && Point2(table.x, table.y).distance(to: Point2(t.x, t.y)) > mismatchCm { tags[id] = t }
            } else {
                tags[id] = t
            }
        }
        return BLEFingerprintMap(cellCm: learned?.cellCm ?? 200, cells: learned?.cells ?? [], tags: tags)
    }

    /// Tags whose learned position differs a lot from the table (the table may be wrong, or the tag moved)
    public static func mismatches(_ locs: [TagLocation], learned: BLEFingerprintMap, minSamples: Int = 5,
                                  thresholdCm: Double = 1000) -> [(id: String, shelf: String, distanceCm: Double)] {
        locs.compactMap { e in
            guard let p = e.position, let t = learned.tags[e.id], t.samples >= minSamples else { return nil }
            let d = p.distance(to: Point2(t.x, t.y))
            return d > thresholdCm ? (e.id, e.shelfCode ?? "", d) : nil
        }.sorted { $0.distanceCm > $1.distanceCm }
    }

    /// Simple CSV split (supports double-quoted fields)
    static func splitCSV(_ line: String) -> [String] {
        var out: [String] = [], cur = "", q = false
        for ch in line {
            if ch == "\"" { q.toggle() } else if ch == "," && !q { out.append(cur); cur = "" } else { cur.append(ch) }
        }
        out.append(cur)
        return out
    }
}
