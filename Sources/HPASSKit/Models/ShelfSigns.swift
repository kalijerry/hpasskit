import Foundation

/// Yellow location labels on shelf uprights (e.g. "082-20" = aisle 082, section 20, with a barcode below): when the camera reads one, we know which shelf section the person is in front of.
///
/// In the venue map each shelf section is a one-sided rectangle Shelf-082-20 (about 2.8 m long) with only one long side facing the aisle. Location labels sit on the uprights at both ends of the section,
/// so reading one means the person is on the aisle side of this section, within ± half its length + a margin along the shelf, 0.3–2.5 m from the shelf face.
/// Far more certain than Bluetooth tags (about 2 m, guessed from signal strength), and never mistaken.
public struct ShelfSigns {
    public struct Sign: Equatable {
        public var text: String
        public var shelfCode: String
        /// Midpoint of the long side facing the aisle
        public var faceCenter: Point2
        /// Unit normal facing the aisle
        public var normal: Point2
        /// Unit vector along the shelf
        public var along: Point2
        public var halfLength: Double
    }

    public var minOffsetCm = 30.0
    public var maxOffsetCm = 250.0
    /// How far past the section's ends along the shelf is still allowed (the label is on an end upright; the person may stand in front of the neighbouring section)
    public var alongMarginCm = 80.0

    private var byCode: [String: ShelfRect] = [:]
    private let walkable: WalkableMap?

    public init(map: StoreMap, walkable: WalkableMap?) {
        for s in map.shelves where s.code.hasPrefix("Shelf-") { byCode[s.code] = s }
        self.walkable = walkable
    }

    public var count: Int { byCode.count }

    /// "082-20", "082 - 20", "O82-2O" (OCR reads 0 as O) → (82, 20)
    public static func parse(_ raw: String) -> (aisle: Int, bay: Int)? {
        let s = raw.uppercased().replacingOccurrences(of: "O", with: "0").replacingOccurrences(of: "–", with: "-")
            .replacingOccurrences(of: "—", with: "-").replacingOccurrences(of: " ", with: "")
        guard let r = s.range(of: #"(?<![0-9])([0-9]{3})-([0-9]{2})(?![0-9])"#, options: .regularExpression) else { return nil }
        let parts = s[r].split(separator: "-")
        guard parts.count == 2, let a = Int(parts[0]), let b = Int(parts[1]) else { return nil }
        return (a, b)
    }

    /// Label text → the shelf section on the map and its aisle-facing side; nil when the map has no such section
    public func sign(for text: String) -> Sign? {
        guard let (a, b) = Self.parse(text) else { return nil }
        for code in [String(format: "Shelf-%03d-%02d", a, b), String(format: "Shelf-%d-%02d", a, b)] {
            if let s = byCode[code] { return face(s, text: String(format: "%03d-%02d", a, b)) }
        }
        return nil
    }

    /// Looks up by map shelf code (Shelf-082-20); used by TagLocation.shelfCode
    public func sign(forShelfCode code: String) -> Sign? {
        guard let s = byCode[code] else { return nil }
        return face(s, text: String(code.dropFirst("Shelf-".count)))
    }

    func face(_ s: ShelfRect, text: String) -> Sign {
        let r = s.rotation * .pi / 180
        // Rectangle's own frame: width along (cos, sin), height along (-sin, cos)
        let u = Point2(cos(r), sin(r)), v = Point2(-sin(r), cos(r))
        let longIsW = s.width >= s.height
        let along = longIsW ? u : v
        var n = longIsW ? v : u
        let halfDepth = (longIsW ? s.height : s.width) / 2
        let halfLen = (longIsW ? s.width : s.height) / 2
        let c = Point2(s.x, s.y)
        // Which side faces the aisle: the side that is walkable 80 cm out (if both or neither are walkable, take +n)
        if let w = walkable {
            let p1 = c + n * (halfDepth + 80), p2 = c - n * (halfDepth + 80)
            if !w.isWalkable(p1) && w.isWalkable(p2) { n = n * -1 }
        }
        return Sign(text: text, shelfCode: s.code, faceCenter: c + n * halfDepth, normal: n, along: along, halfLength: halfLen)
    }

    /// Standing offsetCm in front of the middle of this section
    public func standPoint(_ s: Sign, offsetCm: Double = 90) -> Point2 { s.faceCenter + s.normal * offsetCm }

    /// The point closest to p in the area where the person may be when reading the label (p itself if already inside)
    public func nearestValid(_ s: Sign, to p: Point2) -> Point2 {
        let d = p - s.faceCenter
        let t = min(max(d.x * s.along.x + d.y * s.along.y, -(s.halfLength + alongMarginCm)), s.halfLength + alongMarginCm)
        let o = min(max(d.x * s.normal.x + d.y * s.normal.y, minOffsetCm), maxOffsetCm)
        return s.faceCenter + s.along * t + s.normal * o
    }

    /// A point in the area: u, v ∈ [0, 1) (along the shelf, away from the shelf face)
    public func randomPoint(_ s: Sign, u: Double, v: Double) -> Point2 {
        let t = (u * 2 - 1) * (s.halfLength + alongMarginCm)
        let o = minOffsetCm + v * (min(maxOffsetCm, 200) - minOffsetCm)
        return s.faceCenter + s.along * t + s.normal * o
    }

    /// How far p is from this area (cm, 0 inside)
    public func distance(_ s: Sign, from p: Point2) -> Double { p.distance(to: nearestValid(s, to: p)) }
}

/// Labels read during a survey (signs.csv: t_ms,text,shelf_code,confidence)
public struct SignSample {
    public var tMs: Int64
    public var text: String
    public init(tMs: Int64, text: String) { self.tMs = tMs; self.text = text }

    public static func load(_ dir: URL) -> [SignSample] {
        guard let t = try? String(contentsOf: dir.appendingPathComponent("signs.csv"), encoding: .utf8) else { return [] }
        return t.split(whereSeparator: \.isNewline).dropFirst().compactMap { line in
            let c = line.split(separator: ",", omittingEmptySubsequences: false)
            guard c.count >= 3, let t = Int64(c[0]), !c[2].isEmpty else { return nil }
            return SignSample(tMs: t, text: String(c[1]))
        }
    }
}
