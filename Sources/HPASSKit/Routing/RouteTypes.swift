import Foundation

// This file only holds public data types. Geometry conventions are in the header comment of RouteGeometry.swift:
// screen coordinates, +x right, +y down, in cm; positive signed turn angle = right turn.

/// Turn direction.
public enum TurnDirection: String {
    case straight
    case left
    case right
    case uturn
}

/// A vertex on the route.
public struct RouteNode: Hashable {
    /// Position (cm)
    public var point: Point2
    /// Whether this is a navigation target (aisle point of a product)
    public var isTarget: Bool
    /// Cumulative distance from the start (cm)
    public var distanceFromStart: Double

    public init(point: Point2, isTarget: Bool = false, distanceFromStart: Double = 0) {
        self.point = point
        self.isTarget = isTarget
        self.distanceFromStart = distanceFromStart
    }
}

/// A turn. Only **non-straight** vertices are included.
public struct RouteTurn {
    /// Index into Route.nodes
    public var nodeIndex: Int
    /// Distance of this vertex along the route (cm)
    public var chainage: Double
    /// Signed turn angle (degrees), positive = right
    public var angleDeg: Double
    public var direction: TurnDirection

    public init(nodeIndex: Int, chainage: Double, angleDeg: Double, direction: TurnDirection) {
        self.nodeIndex = nodeIndex
        self.chainage = chainage
        self.angleDeg = angleDeg
        self.direction = direction
    }
}

/// A complete route (collinear points simplified).
public struct Route {
    public var nodes: [RouteNode]
    /// Total polyline length (cm), without turn penalties
    public var length: Double
    public var turns: [RouteTurn]
    /// Targets unreachable on the graph and skipped (original coordinates, not snapped)
    public var unreachableTargets: [Point2]

    public init(nodes: [RouteNode] = [], length: Double = 0,
                turns: [RouteTurn] = [], unreachableTargets: [Point2] = []) {
        self.nodes = nodes
        self.length = length
        self.turns = turns
        self.unreachableTargets = unreachableTargets
    }

    public var points: [Point2] { nodes.map { $0.point } }

    /// Target points in visiting order.
    public var targetPoints: [Point2] { nodes.filter { $0.isTarget }.map { $0.point } }
}

/// Everything needed for one navigation prompt.
public struct NavHint {
    public var route: Route
    /// What to do now (always .straight outside the window)
    public var direction: TurnDirection
    /// Distance along the route of the projected point (cm)
    public var alongDistance: Double
    /// Lateral offset from the route (cm)
    public var distanceToRoute: Double
    /// Remaining distance (cm)
    public var remainingDistance: Double
    /// Distance to the next turn (cm); nil when no turns remain
    public var distanceToNextTurn: Double?
    /// Distance to the next target (cm); nil when no targets remain
    public var distanceToNextTarget: Double?
    public var isOffRoute: Bool
    /// Quality of the fix that produced this prompt (`NavigationSession.onFix`; `onLocation` counts as reliable).
    /// Unless reliable / degraded, direction is always .straight and the UI should not show turns.
    public var quality: FixQuality = .reliable

    public init(route: Route,
                direction: TurnDirection,
                alongDistance: Double,
                distanceToRoute: Double,
                remainingDistance: Double,
                distanceToNextTurn: Double?,
                distanceToNextTarget: Double?,
                isOffRoute: Bool) {
        self.route = route
        self.direction = direction
        self.alongDistance = alongDistance
        self.distanceToRoute = distanceToRoute
        self.remainingDistance = remainingDistance
        self.distanceToNextTurn = distanceToNextTurn
        self.distanceToNextTarget = distanceToNextTarget
        self.isOffRoute = isOffRoute
    }
}

/// Planner parameters. Lengths in cm, angles in degrees.
public struct RoutePlannerConfig {
    /// |Turn angle| below this counts as straight
    public var turnThresholdDeg: Double = 45
    /// |Turn angle| above this counts as a U-turn
    public var uturnThresholdDeg: Double = 135
    /// Search cost penalty added for each vertex that "counts as a turn"
    public var turnPenaltyCm: Double = 200
    /// A vertex counts as a turn (for the penalty count) only when |turn angle| exceeds this
    public var turnPenaltyAngleDeg: Double = 25
    /// Maximum number of targets per plan
    public var maxTargets: Int = 50
    /// How close to a turn before announcing it
    public var hintWindowCm: Double = 200
    /// Lateral offset above this counts as off route
    public var offRouteDistanceCm: Double = 500
    /// Replan only after this many consecutive off-route fixes (do not switch routes on occasional jitter)
    public var offRouteConfirmUpdates: Int = 1
    /// A new route must be at least this much shorter than the "trimmed old route" to replace it
    public var replanLengthDeltaCm: Double = 500
    /// Tolerance for merging nodes / detecting intersections
    public var junctionToleranceCm: Double = 1.0
    /// Collinear simplification tolerance: a middle point within this of the line through its neighbours is removed (not strict equality)
    public var collinearToleranceCm: Double = 1.0

    public init() {}
}
