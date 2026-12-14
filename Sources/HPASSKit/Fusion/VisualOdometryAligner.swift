import Foundation

/// Aligns visual odometry (ARKit) poses to venue map coordinates.
///
/// ARKit world frame: gravity-aligned, the two horizontal axes point anywhere and stay consistent only within one session.
/// Seen from above (looking down from +y), (x, z) has the same handedness as map (x, y), so they differ only by a planar rotation φ and a translation:
///
///     map = pRef + R(φ) · (a − aRef)        a = ARKit (x, z), in cm
///
/// The anchor (pRef, aRef) is the moment of "I am here". φ is solved after walking `alignDistanceCm`
/// from a "known direction of travel", which comes from the heading set by the user or a heading later given by inertial navigation.
///
/// When tracking degrades and recovers we cannot assume the frame is unchanged (an ARKit reset changes both origin and heading),
/// so after recovery we re-anchor and re-align, and the caller fills the gap with inertial displacement.
/// Not thread-safe.
public final class VisualOdometryAligner {

    public enum Output: Equatable {
        /// Not aligned yet (just anchored, not far enough, or tracking lost). The caller fills in with another motion model.
        case unaligned(progress: Double)
        /// Aligned: map coordinates and the displacement since the previous output (cm).
        case aligned(position: Point2, delta: Point2)
    }

    public var alignDistanceCm: Double = 150
    /// After tracking recovers, an ARKit position jump larger than this (cm) from the previous frame means the frame was reset.
    public var jumpCm: Double = 300

    private(set) var aRef = Point2.zero
    private(set) var pRef = Point2.zero
    private(set) var phi: Double?
    private var headingHint: Double?
    private var lastMap: Point2?
    private var lastA: Point2?
    private var wasNormal = true

    public init() {}

    public var isAligned: Bool { phi != nil }
    public var rotationRad: Double? { phi }

    /// Anchors at "I am at map p, ARKit at a". `headingRad` is the current direction of travel (map frame, 0 = +y);
    /// without it we wait for the caller to provide it later via `setHeadingHint`.
    public func anchor(map p: Point2, ar a: Point2, headingRad: Double?) {
        pRef = p
        aRef = a
        headingHint = headingRad
        phi = nil
        lastMap = p
        lastA = a
        wasNormal = true
    }

    public func setHeadingHint(_ h: Double) { headingHint = h }

    /// Sets the full alignment directly (ARKit → map transform known after visual relocalization); no 1.5 m alignment walk needed.
    public func set(_ t: MapARTransform, ar a: Point2) {
        pRef = t.pRef
        aRef = t.aRef
        phi = t.phi
        lastMap = t.toMap(a)
        lastA = a
        wasNormal = true
    }

    /// Keeps the rotation and only pulls the position to p (long-press position correction).
    public func reanchorKeepingRotation(map p: Point2, ar a: Point2) {
        pRef = p
        aRef = a
        lastMap = p
        lastA = a
    }

    /// Feeds one ARKit pose.
    /// - Parameters:
    ///   - headingHint: current direction of travel estimated by inertial navigation (map frame), used to re-align after a frame reset.
    ///   - currentMap: the caller's best current estimate of its position (filled by inertial navigation while tracking is lost), used when re-anchoring.
    public func process(ar a: Point2, trackingNormal: Bool, headingHint hint: Double? = nil,
                        currentMap: Point2? = nil) -> Output {
        defer { lastA = a }
        if !trackingNormal {
            if wasNormal { rotationBeforeLoss = phi }
            wasNormal = false
            return .unaligned(progress: 0)
        }
        if !wasNormal {
            wasNormal = true
            let jumped = lastA.map { $0.distance(to: a) > jumpCm } ?? true
            if jumped || rotationBeforeLoss == nil {
                // The frame may have been reset: do not trust the old rotation; re-anchor at the current position and re-align
                anchor(map: currentMap ?? lastMap ?? pRef, ar: a, headingRad: hint ?? headingHint)
            }
            // No jump: the ARKit frame is unchanged, the old anchor and rotation stay valid, and the position naturally includes distance walked while lost
            rotationBeforeLoss = nil
        }

        if phi == nil {
            let d = a - aRef
            let len = d.length
            guard len >= alignDistanceCm, let h = headingHint else {
                return .unaligned(progress: min(len / alignDistanceCm, 1))
            }
            let hm = Point2(sin(h), cos(h))
            phi = atan2(hm.y, hm.x) - atan2(d.y, d.x)
        }
        guard let rot = phi else { return .unaligned(progress: 0) }
        let d = a - aRef
        let c = cos(rot), s = sin(rot)
        let p = Point2(pRef.x + d.x * c - d.y * s, pRef.y + d.x * s + d.y * c)
        let delta = lastMap.map { p - $0 } ?? .zero
        lastMap = p
        return .aligned(position: p, delta: delta)
    }

    /// Remembers the rotation when tracking degrades, and keeps it after recovery if the position did not jump.
    private var rotationBeforeLoss: Double?
}
