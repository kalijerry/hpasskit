import Foundation

/// Small sidecar next to a visual feature map (ARWorldMap): how the feature map's AR frame maps to map coordinates.
///
/// Key point: a feature map only makes sense in the AR frame it was saved in. The room-scan frame and the map's `arAlign` belong together;
/// only a session that loaded this feature map and recognised the room shares that AR frame, so only feature maps refreshed by such sessions
/// can keep the same `arAlign`. A session that did not recognise the room has a different frame, and its feature map cannot replace it.
/// Cloud fusion only accepts feature maps whose `arAlign` is equivalent to the `arAlign` in the map JSON (same rule in the cloud build tool).
///
/// `frameId`: identity of the map's reference AR frame (scan registry `ScanRegistry.frameId`, also written in map.json).
/// When both sides have a frameId only that is compared: after a map origin shift (`MapFrameShift`) the pRef of arAlign changes, but the feature map still belongs
/// to the same AR frame and remains usable; when either side has no frameId, fall back to arAlign equivalence (2 cm). `version` stays 1 (the cloud only accepts 1).
public struct WorldMapSidecar: Codable, Equatable {
    public struct Align: Codable, Equatable {
        public var phi: Double
        public var pRefX: Double
        public var pRefY: Double
        public var aRefX: Double
        public var aRefY: Double

        public init(_ t: MapARTransform) {
            phi = t.phi; pRefX = t.pRef.x; pRefY = t.pRef.y; aRefX = t.aRef.x; aRefY = t.aRef.y
        }
        public var transform: MapARTransform {
            MapARTransform(pRef: Point2(pRefX, pRefY), aRef: Point2(aRefX, aRefY), phi: phi)
        }
    }

    public static let fileName = "worldmap.json"

    public var version: Int = 1
    /// Creation time (Unix ms)
    public var createdMs: Int64
    /// scan = saved during the room scan; refreshed = refreshed by a session that recognised the room; stored = the phone's existing one passed along; cloud = from the cloud package;
    /// scan-append = taken at the end of a continued scan (new rooms after recognising the scanned area), covering more
    public var source: String
    public var mapId: String?
    public var arAlign: Align
    /// Feature map file size (bytes)
    public var bytes: Int?
    /// Phone-side: whether this feature map has already been uploaded with a session (nil = not uploaded)
    public var uploaded: Bool?
    /// Identity of the reference AR frame (see above); missing in old sidecars
    public var frameId: String?

    public init(createdMs: Int64, source: String, mapId: String?, arAlign: MapARTransform, bytes: Int? = nil, uploaded: Bool? = nil,
                frameId: String? = nil) {
        self.createdMs = createdMs; self.source = source; self.mapId = mapId
        self.arAlign = Align(arAlign); self.bytes = bytes; self.uploaded = uploaded; self.frameId = frameId
    }

    /// Sidecar after a map origin shift (all map coordinates + offset): pRef shifts along, frameId stays
    public func shifted(by offset: Point2) -> WorldMapSidecar {
        var s = self
        s.arAlign = Align(arAlign.transform.translated(by: offset))
        return s
    }

    public func encoded() throws -> Data {
        let e = JSONEncoder()
        e.outputFormatting = [.prettyPrinted, .sortedKeys]
        return try e.encode(self)
    }

    public static func decode(_ d: Data) -> WorldMapSidecar? { try? JSONDecoder().decode(WorldMapSidecar.self, from: d) }

    /// Whether this feature map can be used with the map `mapAlign`: both transforms map a few AR-plane points to the same map positions (tolerance in cm).
    /// pRef / aRef are not compared directly, because the same mapping can be written with different anchors.
    public func isCompatible(with mapAlign: MapARTransform, tolCm: Double = 2) -> Bool {
        WorldMapSidecar.equivalent(arAlign.transform, mapAlign, tolCm: tolCm)
    }

    /// Compatibility with frameId: both have one → compatible if equal; otherwise fall back to arAlign equivalence.
    public func isCompatible(with mapAlign: MapARTransform, frameId mapFrameId: String?, tolCm: Double = 2) -> Bool {
        if let a = frameId, !a.isEmpty, let b = mapFrameId, !b.isEmpty { return a == b }
        return isCompatible(with: mapAlign, tolCm: tolCm)
    }

    public static func equivalent(_ a: MapARTransform, _ b: MapARTransform, tolCm: Double = 2) -> Bool {
        // The origin and two points 10 m away: equivalent only if position and rotation both agree
        for p in [Point2(0, 0), Point2(1000, 0), Point2(0, 1000)] where a.toMap(p).distance(to: b.toMap(p)) > tolCm { return false }
        return true
    }
}

/// Whether to save the current visual feature map at the end of a session (refresh the phone's copy + upload with the session), and size limits.
public enum WorldMapPolicy {
    /// Warn in the report above this size
    public static let warnBytes = 8 * 1024 * 1024
    /// Reject above this size (no refresh, not packed)
    public static let maxBytes = 15 * 1024 * 1024
    /// Refresh only after a session of at least this long (s): short sessions add no coverage and waste upload traffic
    public static let minSessionSec = 30.0
    /// Wait at most this long (s) to recognise the room (visual relocalization); on timeout give up the feature map and continue with normal tracking (the scan page switches to "scan first, align later")
    public static let relocalizeTimeoutSec = 45.0
    /// A camera this far (cm) or more outside the map means the room was misrecognised
    public static let insideMarginCm = 300.0

    public struct Input {
        public var isRoom: Bool
        public var hasAlign: Bool
        /// The phone has a feature map for this map
        public var hasStored: Bool
        /// This session loaded it at start
        public var loadedStored: Bool
        /// This session recognised the room (ARKit went from relocalizing to normal)
        public var relocalized: Bool
        /// Tracking is normal right now
        public var trackingNormal: Bool
        /// Whether ARKit's mapping status is sufficient (mapped / extending)
        public var mappedEnough: Bool
        /// The camera, in map coordinates, is inside the map right now
        public var insideMap: Bool
        public var durationSec: Double
        /// The phone's feature map has already been uploaded
        public var storedUploaded: Bool

        public init(isRoom: Bool, hasAlign: Bool, hasStored: Bool, loadedStored: Bool, relocalized: Bool,
                    trackingNormal: Bool, mappedEnough: Bool, insideMap: Bool, durationSec: Double, storedUploaded: Bool) {
            self.isRoom = isRoom; self.hasAlign = hasAlign; self.hasStored = hasStored; self.loadedStored = loadedStored
            self.relocalized = relocalized; self.trackingNormal = trackingNormal; self.mappedEnough = mappedEnough
            self.insideMap = insideMap; self.durationSec = durationSec; self.storedUploaded = storedUploaded
        }
    }

    public enum Decision: Equatable {
        /// Take the current feature map, replace the phone's copy and upload it with the session
        case refresh
        /// No refresh, but the phone's copy has never been uploaded: put it unchanged into the session folder to upload once
        case uploadStored(reason: String)
        case skip(reason: String)
    }

    public static func decide(_ i: Input) -> Decision {
        guard i.isRoom else { return .skip(reason: L("worldMap.notRoom", "Not a room map")) }
        guard i.hasAlign else { return .skip(reason: L("worldMap.noAlign", "Map has no AR alignment")) }
        guard i.hasStored else { return .skip(reason: L("worldMap.noStored", "No visual feature map on this phone")) }
        func fallback(_ why: String) -> Decision {
            i.storedUploaded ? .skip(reason: why) : .uploadStored(reason: why)
        }
        guard i.loadedStored else { return fallback(L("worldMap.notLoaded", "The visual feature map was not loaded this time")) }
        guard i.relocalized else { return fallback(L("worldMap.notRelocalized", "Room not recognised (AR frame differs from the feature map); not refreshing")) }
        guard i.durationSec >= minSessionSec else { return fallback(L("worldMap.tooShort", "Session too short ({0} s)", Int(i.durationSec))) }
        guard i.trackingNormal else { return fallback(L("worldMap.trackingAbnormal", "ARKit tracking not normal at the end")) }
        guard i.mappedEnough else { return fallback(L("worldMap.notMapped", "Not enough ARKit feature points (mapping status insufficient)")) }
        guard i.insideMap else { return fallback(L("worldMap.outsideMap", "Camera ended outside the map; the room may have been misrecognised")) }
        return .refresh
    }

    /// The camera's map coordinates are inside the map bounds (plus margin)
    public static func isInside(_ p: Point2, widthCm: Double, heightCm: Double, marginCm: Double = insideMarginCm) -> Bool {
        p.x >= -marginCm && p.y >= -marginCm && p.x <= widthCm + marginCm && p.y <= heightCm + marginCm
    }

    /// Size check: nil = usable; otherwise the reason it is not
    public static func sizeProblem(_ bytes: Int) -> String? {
        bytes > maxBytes ? L("worldMap.tooLarge", "Too large ({0} MB, limit {1} MB)", String(format: "%.1f", Double(bytes) / 1_048_576), maxBytes / 1024 / 1024) : nil
    }
}
