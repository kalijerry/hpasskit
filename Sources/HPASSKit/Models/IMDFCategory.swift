import Foundation

/// IMDF unit category: used to pick a category for a room after scanning; rules match the Python IMDF converter (imdf_convert.py).
public enum IMDFUnitCategory {
    /// Not walkable (NON_WALKABLE in imdf_convert)
    public static let nonWalkable: Set<String> = [
        "structure", "column", "shaft", "nonpublic", "opentobelow", "elevator.shaft",
        "mechanical", "electrical", "unenclosedarea.nonpublic", "steps.nonpublic",
    ]
    /// Connectors: elevator / escalator / stairs / ramp (CONNECTOR in imdf_convert)
    public static let connectors: Set<String> = ["elevator", "escalator", "stairs", "steps", "ramp", "movingwalkway"]
    /// Categories exported as occupants when named (same as OCCUPANT_UNIT_CATEGORIES in imdf_export.py)
    public static let occupantCategories: Set<String> = ["room", "retail", "office", "unspecified"]

    /// Categories offered on the phone (common IMDF values), ordered by how often they are used
    public static var common: [(id: String, label: String)] {
        [
            ("room", L("imdf.category.room", "Room")),
            ("walkway", L("imdf.category.walkway", "Corridor / walkway")),
            ("restroom", L("imdf.category.restroom", "Restroom")),
            ("restroom.female", L("imdf.category.restroom.female", "Women's restroom")),
            ("restroom.male", L("imdf.category.restroom.male", "Men's restroom")),
            ("restroom.unisex", L("imdf.category.restroom.unisex", "All-gender restroom")),
            ("elevator", L("imdf.category.elevator", "Elevator")),
            ("stairs", L("imdf.category.stairs", "Stairs")),
            ("escalator", L("imdf.category.escalator", "Escalator")),
            ("ramp", L("imdf.category.ramp", "Ramp")),
            ("lobby", L("imdf.category.lobby", "Lobby")),
            ("conferenceroom", L("imdf.category.conferenceroom", "Conference room")),
            ("office", L("imdf.category.office", "Office")),
            ("retail", L("imdf.category.retail", "Retail")),
            ("kitchen", L("imdf.category.kitchen", "Kitchen")),
            ("storage", L("imdf.category.storage", "Storage")),
            ("parking", L("imdf.category.parking", "Parking")),
            ("auditorium", L("imdf.category.auditorium", "Auditorium")),
            ("classroom", L("imdf.category.classroom", "Classroom")),
            ("laboratory", L("imdf.category.laboratory", "Laboratory")),
            ("library", L("imdf.category.library", "Library")),
            ("lounge", L("imdf.category.lounge", "Lounge")),
            ("fieldofplay", L("imdf.category.fieldofplay", "Field of play")),
            ("foodservice", L("imdf.category.foodservice", "Food service")),
            ("firstaid", L("imdf.category.firstaid", "First aid")),
            ("nonpublic", L("imdf.category.nonpublic", "Non-public")),
            ("structure", L("imdf.category.structure", "Structure / wall")),
            ("opentobelow", L("imdf.category.opentobelow", "Open to below")),
            ("unspecified", L("imdf.category.unspecified", "Unspecified")),
        ]
    }

    public static func label(_ id: String) -> String { common.first { $0.id == id }?.label ?? id }
    public static func isWalkable(_ id: String) -> Bool { !nonWalkable.contains(id.lowercased()) }
    public static func isConnector(_ id: String) -> Bool { connectors.contains(id.lowercased()) }

    /// RoomPlan room type (name of iOS 17 `CapturedRoom.Section.Label`) → suggested IMDF category
    public static func suggest(roomPlanSection label: String?) -> String? {
        switch label?.lowercased() {
        case "bathroom": return "restroom"
        case "kitchen": return "kitchen"
        case "livingroom", "diningroom", "bedroom": return "room"
        default: return nil
        }
    }
}
