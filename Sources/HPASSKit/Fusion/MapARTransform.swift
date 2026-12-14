import Foundation

/// Map coordinates ↔ ARKit world coordinates.
///
/// ARKit world frame: gravity-aligned, x right, y up, z towards the viewer. The horizontal plane is (x, z), with the same handedness as map (x, y) (y down),
/// so they differ only by a planar rotation φ and a translation:
///
///     map = pRef + R(φ) · (a − aRef)
///
/// This matches the definition in `VisualOdometryAligner` exactly (`aligner.transform` returns this struct directly).
public struct MapARTransform: Equatable {
    /// Anchor: map coordinates (cm).
    public var pRef: Point2
    /// ARKit (x, z) at the same moment (cm).
    public var aRef: Point2
    /// Rotation (radians): ARKit → map.
    public var phi: Double

    public init(pRef: Point2, aRef: Point2, phi: Double) {
        self.pRef = pRef
        self.aRef = aRef
        self.phi = phi
    }

    /// Map coordinates (cm) → ARKit (x, z) (cm).
    public func toAR(_ p: Point2) -> Point2 {
        let d = p - pRef
        let c = cos(phi), s = sin(phi)                  // R(−φ)
        return Point2(aRef.x + d.x * c + d.y * s, aRef.y - d.x * s + d.y * c)
    }

    /// ARKit (x, z) (cm) → map coordinates (cm).
    public func toMap(_ a: Point2) -> Point2 {
        let d = a - aRef
        let c = cos(phi), s = sin(phi)                  // R(φ)
        return Point2(pRef.x + d.x * c - d.y * s, pRef.y + d.x * s + d.y * c)
    }

    /// For SceneKit: places content with "scene coordinates = map cm / 100" into the ARKit world.
    /// The root node rotates about +y by `sceneRotationY`, then translates by `sceneTranslationM` (metres).
    /// SceneKit rotating about +y by α: (x, z) → (x cos α + z sin α, −x sin α + z cos α), which is exactly R(−φ), so α = φ.
    public var sceneRotationY: Double { phi }

    public var sceneTranslationM: (x: Double, z: Double) {
        let px = pRef.x / 100, pz = pRef.y / 100
        let c = cos(phi), s = sin(phi)
        return (aRef.x / 100 - (px * c + pz * s), aRef.y / 100 - (-px * s + pz * c))
    }
}

// MARK: - Rigid transform algebra
//
// The same struct also represents "a scan segment's map.json coordinates → composed map coordinates" (treating the "AR side" as the source frame).
// A scan segment's transform into the map = segment coordinates → (inverse of the segment's arAlign) → AR → (map arAlign) → map,
// i.e. `segAlign.inverse.compose(mapAlign)`, all expressed with the methods below rather than hand-written trigonometry.
extension MapARTransform {
    /// Identity transform
    public static let identity = MapARTransform(pRef: .zero, aRef: .zero, phi: 0)

    /// Inverse: `inverse.toMap(p) == toAR(p)`
    public var inverse: MapARTransform { MapARTransform(pRef: aRef, aRef: pRef, phi: -phi) }

    /// Self first, then `next`: `compose(next).toMap(x) == next.toMap(toMap(x))`
    public func compose(_ next: MapARTransform) -> MapARTransform {
        MapARTransform(pRef: next.toMap(pRef), aRef: aRef, phi: phi + next.phi)
    }

    /// The same mapping after the map origin shifts (map coordinates + offset)
    public func translated(by offset: Point2) -> MapARTransform {
        MapARTransform(pRef: pRef + offset, aRef: aRef, phi: phi)
    }

    /// Rotation angle (degrees, normalized to (−180, 180])
    public var angleDeg: Double { MapARTransform.wrapDeg(phi * 180 / Double.pi) }

    /// Rotates a direction only (no translation)
    public func rotate(_ v: Point2) -> Point2 {
        let c = cos(phi), s = sin(phi)
        return Point2(v.x * c - v.y * s, v.x * s + v.y * c)
    }

    /// Normalizes an angle to (−180, 180]
    public static func wrapDeg(_ d: Double) -> Double {
        var d = d.truncatingRemainder(dividingBy: 360)
        if d <= -180 { d += 360 }
        if d > 180 { d -= 360 }
        return d
    }

    /// Whether two transforms are nearly the same: a few points within `extentCm` of aRef in the source frame map to within tolCm of each other
    public func isClose(to o: MapARTransform, tolCm: Double, extentCm: Double = 1000) -> Bool {
        for p in [aRef, aRef + Point2(extentCm, 0), aRef + Point2(0, extentCm)] where toMap(p).distance(to: o.toMap(p)) > tolCm {
            return false
        }
        return true
    }
}

extension VisualOdometryAligner {
    /// Current alignment transform; nil while not aligned.
    public var transform: MapARTransform? {
        phi.map { MapARTransform(pRef: pRef, aRef: aRef, phi: $0) }
    }
}
