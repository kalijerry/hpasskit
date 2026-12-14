import Foundation

/// Shelf codes fall into three classes. Not every `MapShelf` in a real venue map is a physical object:
///
/// - **Standard shelves** `Shelf-001-08`: the first part is a zero-padded 3-digit zone, 1...100 (a few missing padding are written `Shelf-26-14`, `Shelf-73-08`),
///   the second part is the position. Only these are physical shelves.
/// - **Virtual shelves** `Virtual-Shelf-…` (any case): thin strips drawn along standard shelves, not physical; they block neither walking nor lasers.
/// - **Other**: zones above 100 (`Shelf-107-…` combined units / end displays, `Shelf-401-…` outdoors),
///   single-digit zones (`Shelf-4-1284` label strips) and so on. None of them count as physical.
public enum ShelfKind {
    case standard
    case virtual
    case other
}

public enum ShelfClassifier {

    public static func kind(code: String) -> ShelfKind {
        let lower = code.lowercased()
        if lower.hasPrefix("virtual") { return .virtual }
        if lower.hasPrefix("room-") { return .standard }     // furniture from room scans is all physical
        let parts = code.split(separator: "-", omittingEmptySubsequences: false)
        guard parts.count >= 2, parts[0] == "Shelf",
              parts[1].allSatisfy({ $0.isASCII && $0.isNumber }), let n = Int(parts[1]) else { return .other }
        guard (1...100).contains(n) else { return .other }
        // A single-digit zone (Shelf-4-1284) is not a standard code; standard zones 1–9 are padded to 3 digits (001...009)
        if n < 10 && parts[1].count < 3 { return .other }
        return .standard
    }
}

extension ShelfClassifier {
    /// Furniture categories in room scans that get moved around casually and that people can squeeze past (the middle part of `Room-<category>-<n>`).
    public static let movableRoomCategories: Set<String> = ["chair"]

    /// Whether this is movable furniture (chairs): still physical (ray ranging uses it as before) but does not block walking.
    public static func isMovable(code: String) -> Bool {
        let parts = code.lowercased().split(separator: "-")
        return parts.count >= 2 && parts[0] == "room" && movableRoomCategories.contains(String(parts[1]))
    }
}

extension ShelfRect {
    public var kind: ShelfKind { ShelfClassifier.kind(code: code) }
    public var isMovable: Bool { ShelfClassifier.isMovable(code: code) }
}

extension StoreMap {
    /// Physical shelves (standard shelves only). For places that need "something really there", such as LiDAR ranging and collisions.
    public var physicalShelves: [ShelfRect] { shelves.filter { $0.kind == .standard } }

    /// Physical objects that block walking: physical shelves minus chairs. Chairs get moved (their scanned position is not where they are now); one blocking a published point makes the blue dot stick and then jump.
    public var motionObstacles: [ShelfRect] { physicalShelves.filter { !$0.isMovable } }

    /// The map with all shelves shifted by (dx, dy) cm. Aisles stay: the aisles are right and the shelf layer as a whole is off.
    public func withShelfOffset(_ d: Point2) -> StoreMap {
        guard d.x != 0 || d.y != 0 else { return self }
        var m = self
        m.shelves = shelves.map { var s = $0; s.x += d.x; s.y += d.y; return s }
        return m
    }
}
