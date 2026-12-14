import Foundation

/// The review map's physical constraints between the centres of its walkability cells.
struct VectorMotionGeometry {
    private static let tolerance = 1e-9

    private struct Polygon {
        let points: [Point2]
        let minimum: Point2
        let maximum: Point2

        init?(_ points: [Point2]) {
            guard points.count >= 3, let first = points.first else { return nil }
            var low = first, high = first
            for p in points.dropFirst() {
                low = Point2(min(low.x, p.x), min(low.y, p.y))
                high = Point2(max(high.x, p.x), max(high.y, p.y))
            }
            self.points = points
            minimum = low
            maximum = high
        }

        func intersects(_ a: Point2, _ b: Point2) -> Bool {
            let tolerance = VectorMotionGeometry.tolerance
            guard max(a.x, b.x) >= minimum.x - tolerance, min(a.x, b.x) <= maximum.x + tolerance,
                  max(a.y, b.y) >= minimum.y - tolerance, min(a.y, b.y) <= maximum.y + tolerance else { return false }
            if pointInPolygon(a, points) || pointInPolygon(b, points) { return true }
            for i in points.indices {
                let c = points[i], d = points[(i + 1) % points.count]
                if RouteGeometry.distance(a, toSegment: c, d) <= tolerance ||
                    RouteGeometry.distance(b, toSegment: c, d) <= tolerance ||
                    !RouteGeometry.junctions(a, b, c, d, tolerance: tolerance).isEmpty { return true }
            }
            return false
        }
    }

    private struct Rectangle {
        let center: Point2
        let u: Point2
        let v: Point2
        let halfWidth: Double
        let halfDepth: Double

        init(_ rect: MapRect, minimumDepth: Double = 0) {
            center = rect.center
            let axes = RouteGeometry.rectAxes(rotationDeg: rect.rotationDeg)
            u = axes.u
            v = axes.v
            halfWidth = rect.width / 2
            halfDepth = max(rect.thickness, minimumDepth) / 2
        }

        /// Closed interval of the movement inside this rectangle, including thin walls.
        func intersection(from a: Point2, to b: Point2) -> ClosedRange<Double>? {
            let start = a - center, displacement = b - a
            let tolerance = VectorMotionGeometry.tolerance
            var lower = 0.0, upper = 1.0
            for (axis, half) in [(u, halfWidth), (v, halfDepth)] {
                let value = start.dot(axis), change = displacement.dot(axis)
                let extent = half + tolerance
                if abs(change) <= tolerance {
                    guard abs(value) <= extent else { return nil }
                    continue
                }
                let near = (-extent - value) / change, far = (extent - value) / change
                lower = max(lower, min(near, far))
                upper = min(upper, max(near, far))
                guard lower <= upper else { return nil }
            }
            return lower...upper
        }
    }

    private let walls: [Rectangle]
    private let doors: [Rectangle]
    private let obstacles: [ShelfRect]
    private let obstaclePolygons: [Polygon]

    init(walls: [MapRect], doors: [MapRect], obstacles: [ShelfRect], obstaclePolygons: [[Point2]]) {
        let doorDepthCm = RoomGraph.Config().doorDepthCm
        self.walls = walls.map { Rectangle($0) }
        self.doors = doors.map { Rectangle($0, minimumDepth: doorDepthCm) }
        self.obstacles = obstacles
        self.obstaclePolygons = obstaclePolygons.compactMap(Polygon.init)
    }

    func isClear(from a: Point2, to b: Point2) -> Bool {
        guard !obstaclePolygons.contains(where: { $0.intersects(a, b) }),
              !obstacles.contains(where: { RouteGeometry.segment(a, b, intersects: $0, insetCm: 0) }) else {
            return false
        }
        let occupied = walls.compactMap { $0.intersection(from: a, to: b) }
        if occupied.isEmpty { return true }
        let openings = doors.compactMap { $0.intersection(from: a, to: b) }
            .sorted { $0.lowerBound < $1.lowerBound }
        return occupied.allSatisfy { wall in
            var uncovered = wall.lowerBound
            for opening in openings {
                if opening.lowerBound > uncovered + Self.tolerance { return false }
                if opening.upperBound < uncovered - Self.tolerance { continue }
                if opening.upperBound >= wall.upperBound - Self.tolerance { return true }
                uncovered = max(uncovered, opening.upperBound)
            }
            return false
        }
    }
}

extension WalkableMap {
    /// Retain the map's raster and genuine room checks, and verify physical crossings.
    func vectorMotionIsClear(from a: Point2, to b: Point2) -> Bool {
        guard a.x >= 0, a.x < widthCm, a.y >= 0, a.y < heightCm,
              b.x >= 0, b.x < widthCm, b.y >= 0, b.y < heightCm else { return false }
        return wallMotionIsClear(from: a, to: b) && (vectorMotionGeometry?.isClear(from: a, to: b) ?? true)
    }
}
