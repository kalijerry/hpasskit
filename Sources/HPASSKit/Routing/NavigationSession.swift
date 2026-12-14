import Foundation

/// Snaps any position onto an existing route (for the person marker on the map).
public enum RouteSnapper {
    /// Returns the foot of the perpendicular on the route polyline; nil when the lateral offset exceeds maxDistance.
    public static func snap(_ p: Point2, to route: Route, maxDistance: Double = 500) -> Point2? {
        guard !route.nodes.isEmpty else { return nil }
        guard p.x.isFinite, p.y.isFinite else { return nil }
        let pr = RouteGeometry.project(p, onRoute: route)
        return pr.distance <= maxDistance ? pr.point : nil
    }
}

/// A navigation session: holds the target list and current route, and produces guidance on every position update.
///
/// The target list can only be set by start, which forces a fresh plan (lastRoute passed to update is nil).
/// Every later onLocation uses hysteresis (see RoutePlanner.update),
/// so normal progress only trims the same polyline instead of switching routes every second.
public final class NavigationSession {

    private let planner: RoutePlanner

    public private(set) var targets: [Point2] = []
    public private(set) var route: Route? = nil
    /// Most recently received position
    public private(set) var lastLocation: Point2? = nil
    /// Number of consecutive off-route position updates
    public private(set) var offRouteCount = 0

    public init(planner: RoutePlanner) {
        self.planner = planner
    }

    /// Whether navigating (targets remain).
    public var isActive: Bool { !targets.isEmpty }

    /// Starts navigation. With a nil location only the targets are stored, and planning waits for the first fix.
    @discardableResult
    public func start(targets: [Point2], from location: Point2?) -> NavHint? {
        self.targets = targets
        self.route = nil
        self.lastLocation = location
        guard !targets.isEmpty, let loc = location else { return nil }
        guard let r = planner.update(location: loc, targets: targets, lastRoute: nil) else { return nil }
        self.route = r
        return planner.hint(for: loc, on: r)
    }

    /// Plans a trial route without changing session state (for "preview").
    public func preview(targets: [Point2], from location: Point2) -> Route? {
        planner.plan(from: location, targets: targets)
    }

    /// New fix received. Returns the latest guidance; nil when not navigating.
    @discardableResult
    public func onLocation(_ p: Point2) -> NavHint? {
        guard isActive else { return nil }
        guard p.x.isFinite, p.y.isFinite else { return nil }
        lastLocation = p
        if let cur = route, cur.nodes.count >= 2 {
            if RouteGeometry.project(p, onRoute: cur).distance > planner.config.offRouteDistanceCm {
                offRouteCount += 1
                // Not off-route for enough consecutive fixes yet: keep the old route (isOffRoute is already set in the hint)
                if offRouteCount < planner.config.offRouteConfirmUpdates { return planner.hint(for: p, on: cur) }
            } else {
                offRouteCount = 0
            }
        }
        offRouteCount = 0
        guard let r = planner.update(location: p, targets: targets, lastRoute: route) else { return nil }
        route = r
        return planner.hint(for: p, on: r)
    }

    /// Fix with quality (NAV-004). Behaviour depends on `FixQuality`:
    /// - reliable: same as `onLocation` (normal progress, replan after confirmed off-route);
    /// - degraded: guidance (including turns) along the current route, but no off-route counting and no replanning: do not flip routes on jumps / large uncertainty;
    /// - coarse: only the remaining distance on the current route; no turns, no replanning;
    /// - searching / lost: paused; no turns, no replanning (and no planning if there is no route yet).
    /// Route not planned yet (no position at start) and quality not reliable: no planning, returns nil.
    @discardableResult
    public func onFix(_ fix: LocalizationFix) -> NavHint? {
        guard isActive else { return nil }
        let p = fix.position
        guard p.x.isFinite, p.y.isFinite else { return nil }
        if fix.quality == .reliable {
            guard var h = onLocation(p) else { return nil }
            h.quality = .reliable
            return h
        }
        guard let cur = route else { return nil }
        lastLocation = p
        var h = planner.hint(for: p, on: cur)
        h.quality = fix.quality
        if !fix.quality.allowsTurnInstructions { h.direction = .straight }
        // An uncertain position does not trigger "off route": the off-route counter does not increase either
        h.isOffRoute = false
        return h
    }

    /// Ends navigation and clears state.
    public func stop() {
        targets = []
        route = nil
        lastLocation = nil
        offRouteCount = 0
    }
}
