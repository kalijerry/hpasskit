import Foundation

/// Turns a NavHint into one spoken / displayed navigation sentence (localizable via `HPASSLocalization`).
public enum NavInstruction {

    public struct Shelf {
        /// For example "082-20"
        public var name: String
        public var center: Point2
        public init(name: String, center: Point2) { self.name = name; self.center = center }
    }

    /// Distance to the destination that counts as arrived (cm)
    public static let arriveCm = 150.0

    /// Which side the shelf is on while walking the last route leg (screen coordinates, positive turn = right).
    /// nil when it is straight ahead, straight behind, or on the route.
    public static func shelfSide(route: Route, shelfCenter c: Point2) -> TurnDirection? {
        guard route.nodes.count >= 2 else { return nil }
        let end = route.nodes[route.nodes.count - 1].point
        let from = route.nodes[route.nodes.count - 2].point
        let walk = end - from
        let toShelf = c - end
        guard walk.length > 1e-6, toShelf.length > 5 else { return nil }
        let a = RouteGeometry.signedTurnDeg(walk, toShelf)
        if abs(a) < 15 || abs(a) > 165 { return nil }
        return a > 0 ? .right : .left
    }

    /// Distance text: "12 m"; below 1 m, "under 1 m".
    public static func meters(_ cm: Double) -> String {
        let m = cm / 100
        return m < 1 ? L("nav.underOneMeter", "under 1 m") : "\(Int(m.rounded())) m"
    }

    /// The next turn (distance from the current position).
    public static func nextTurn(_ h: NavHint) -> (direction: TurnDirection, distanceCm: Double)? {
        for t in h.route.turns where t.chainage > h.alongDistance + 1e-6 {
            return (t.direction, t.chainage - h.alongDistance)
        }
        return nil
    }

    public static func text(_ h: NavHint, shelf: Shelf? = nil) -> String {
        let remain = h.remainingDistance
        let side = shelf.flatMap { shelfSide(route: h.route, shelfCenter: $0.center) }
        let sideText = side == .left ? L("nav.side.left", "on your left") : (side == .right ? L("nav.side.right", "on your right") : L("nav.side.ahead", "ahead"))
        let name = shelf.map { L("nav.shelf", "shelf {0}", $0.name) } ?? L("nav.target", "the destination")
        // Position not good enough (NAV-004): no turn instructions, never announce arrival
        if h.quality.pausesNavigation { return L("nav.confirming", "Confirming your position, please wait") }
        if h.quality == .coarse { return L("nav.coarse", "Position is still rough. Head towards the destination, about {0} to go", meters(remain)) }
        if h.isOffRoute { return L("nav.offRoute", "Off route, re-planning") }
        if remain <= arriveCm && h.quality == .reliable {
            return shelf == nil ? L("nav.arrived", "You have arrived") : L("nav.arrivedShelf", "You have arrived, {0} is {1}", name, sideText)
        }
        // Skip turns too close to the destination so they do not overlap the arrival message
        if let t = nextTurn(h), remain - t.distanceCm > 100 {
            let dir: String
            switch t.direction {
            case .left: dir = L("nav.turn.left", "turn left")
            case .right: dir = L("nav.turn.right", "turn right")
            case .uturn: dir = L("nav.turn.uturn", "turn around")
            case .straight: dir = L("nav.turn.straight", "go straight")
            }
            let verb = t.distanceCm <= 300 ? dir : L("nav.intoAisle", "{0} into the aisle", dir)
            return L("nav.turnAhead", "In {0}, {1}; {2} to go", meters(t.distanceCm), verb, meters(remain))
        }
        if shelf != nil, remain <= 1500 {
            return L("nav.targetSide", "{1} is {0}, {2} to go", sideText, name, meters(remain))
        }
        return L("nav.straightToTarget", "Go straight {0} to the destination", meters(remain))
    }
}
