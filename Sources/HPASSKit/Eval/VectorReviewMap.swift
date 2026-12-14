import Foundation

/// Anonymous geometry and a cell-centred vector field for an offline review.
struct VectorReviewMap: Decodable {
    private enum Failure: Error { case invalidMap }

    private struct Key: CodingKey {
        let stringValue: String
        var intValue: Int? { nil }

        init(stringValue: String) { self.stringValue = stringValue }
        init?(intValue: Int) { return nil }
    }

    private static let coordinateLimit = 10_000_000.0
    private static let areaLimit = 10_000_000.0
    private static let nodeLimit = 1_000_000
    private static let polygonLimit = 256
    private static let vertexLimit = 4_096
    private static let rectangleLimit = 1_024

    private let nodes: [SIMD3<Double>]
    private let patches: [Bool]
    private let units: [[Point2]]
    private let blocked: [[Point2]]
    private let walls: [MapRect]
    private let doors: [MapRect]
    private let obstacles: [MapRect]

    func hasSameGeometry(as other: Self) -> Bool {
        units == other.units && blocked == other.blocked && walls == other.walls &&
            doors == other.doors && obstacles == other.obstacles
    }

    init(from decoder: Decoder) throws {
        let map = try decoder.container(keyedBy: Key.self)
        guard map.allKeys.count == 7 else { throw Failure.invalidMap }

        var verticesLeft = Self.vertexLimit
        units = try Self.polygons(map.nestedUnkeyedContainer(forKey: Key(stringValue: "units")),
                                  limit: Self.polygonLimit, verticesLeft: &verticesLeft)
        guard !units.isEmpty else { throw Failure.invalidMap }
        blocked = try Self.polygons(map.nestedUnkeyedContainer(forKey: Key(stringValue: "blocked")),
                                    limit: Self.polygonLimit - units.count, verticesLeft: &verticesLeft)
        walls = try Self.read(map.nestedUnkeyedContainer(forKey: Key(stringValue: "walls")),
                              limit: Self.rectangleLimit, element: Self.rectangle)
        doors = try Self.read(map.nestedUnkeyedContainer(forKey: Key(stringValue: "doors")),
                              limit: Self.rectangleLimit - walls.count, element: Self.rectangle)
        obstacles = try Self.read(map.nestedUnkeyedContainer(forKey: Key(stringValue: "obstacles")),
                                  limit: Self.rectangleLimit - walls.count - doors.count, element: Self.rectangle)
        guard obstacles.allSatisfy({ $0.thickness > 0 }) else { throw Failure.invalidMap }

        nodes = try Self.read(map.nestedUnkeyedContainer(forKey: Key(stringValue: "nodes")),
                              limit: Self.nodeLimit, element: Self.node)
        patches = try Self.read(map.nestedUnkeyedContainer(forKey: Key(stringValue: "patches")),
                                limit: Self.nodeLimit) { try $0.decode(Bool.self) }
    }

    func make(widthCm: Double, heightCm: Double) throws -> (WalkableMap, SegmentedVectorField) {
        guard widthCm > 0, widthCm <= Self.coordinateLimit, heightCm > 0, heightCm <= Self.coordinateLimit,
              widthCm * heightCm <= Self.areaLimit else { throw Failure.invalidMap }
        let columns = Int(ceil(widthCm / 12.5))
        let rows = Int(ceil(heightCm / 12.5))
        guard columns >= 2, rows >= 2, rows <= Self.nodeLimit / columns,
              nodes.count == columns * rows, patches.count == (columns - 1) * (rows - 1) else {
            throw Failure.invalidMap
        }

        func onMap(_ point: Point2) -> Bool { point.x <= widthCm && point.y <= heightCm }
        guard units.allSatisfy({ $0.allSatisfy(onMap) }), blocked.allSatisfy({ $0.allSatisfy(onMap) }) else {
            throw Failure.invalidMap
        }
        let diagonal = hypot(widthCm, heightCm)
        guard (walls + doors + obstacles).allSatisfy({
            onMap($0.center) && $0.width <= diagonal && $0.thickness <= diagonal
        }) else { throw Failure.invalidMap }

        guard let field = SegmentedVectorField(columns: columns, rows: rows, nodes: nodes, supported: patches) else {
            throw Failure.invalidMap
        }
        let rooms = units.enumerated().map { MapUnit(id: String($0.offset), polygon: $0.element) }
        let furniture = obstacles.map { rect in
            ShelfRect(code: "", x: rect.center.x, y: rect.center.y,
                      width: rect.width, height: rect.thickness, rotation: rect.rotationDeg)
        }
        var walkable = WalkableMap(units: rooms, doors: doors, walls: walls, obstacles: furniture,
                                   obstaclePolygons: blocked, widthCm: widthCm, heightCm: heightCm)
        guard walkable.walkableCellCount > 0, walkable.rooms?.rooms.isEmpty == false else {
            throw Failure.invalidMap
        }
        walkable.vectorMotionGeometry = .init(walls: walls, doors: doors, obstacles: furniture,
                                              obstaclePolygons: blocked)
        return (walkable, field)
    }

    /// Bound each array before allocating its decoded elements, including nested rows.
    private static func read<T>(_ source: UnkeyedDecodingContainer, limit: Int,
                                element: (inout UnkeyedDecodingContainer) throws -> T) throws -> [T] {
        var input = source
        var values: [T] = []
        if let count = input.count {
            guard count <= limit else { throw Failure.invalidMap }
            values.reserveCapacity(count)
        }
        while !input.isAtEnd {
            guard values.count < limit else { throw Failure.invalidMap }
            values.append(try element(&input))
        }
        return values
    }

    private static func node(_ input: inout UnkeyedDecodingContainer) throws -> SIMD3<Double> {
        var row = try input.nestedUnkeyedContainer()
        let x = try row.decode(Double.self)
        let y = try row.decode(Double.self)
        let z = try row.decode(Double.self)
        guard row.isAtEnd, abs(x) <= 1e140, abs(y) <= 1e140, abs(z) <= 1e140 else { throw Failure.invalidMap }
        return SIMD3(x, y, z)
    }

    private static func polygons(_ input: UnkeyedDecodingContainer, limit: Int,
                                 verticesLeft: inout Int) throws -> [[Point2]] {
        try read(input, limit: limit) { rows in
            let polygon = try read(rows.nestedUnkeyedContainer(), limit: verticesLeft) { points in
                var row = try points.nestedUnkeyedContainer()
                let point = try Self.point(&row)
                guard row.isAtEnd else { throw Failure.invalidMap }
                return point
            }
            guard polygon.count >= 3 else { throw Failure.invalidMap }
            var twiceArea = 0.0
            var previous = polygon[polygon.count - 1]
            for point in polygon {
                twiceArea += previous.cross(point)
                previous = point
            }
            guard twiceArea != 0 else { throw Failure.invalidMap }
            verticesLeft -= polygon.count
            return polygon
        }
    }

    private static func point(_ row: inout UnkeyedDecodingContainer) throws -> Point2 {
        let x = try row.decode(Double.self)
        let y = try row.decode(Double.self)
        guard (0...coordinateLimit).contains(x), (0...coordinateLimit).contains(y) else { throw Failure.invalidMap }
        return Point2(x, y)
    }

    private static func rectangle(_ input: inout UnkeyedDecodingContainer) throws -> MapRect {
        var row = try input.nestedUnkeyedContainer()
        let center = try point(&row)
        let width = try row.decode(Double.self)
        let thickness = try row.decode(Double.self)
        let rotation = try row.decode(Double.self)
        let maxDiagonal = hypot(coordinateLimit, coordinateLimit)
        guard row.isAtEnd, width > 0, width <= maxDiagonal, thickness >= 0, thickness <= maxDiagonal,
              abs(rotation) <= 360 else { throw Failure.invalidMap }
        return MapRect(center: center, width: width, thickness: thickness, rotationDeg: rotation)
    }
}
