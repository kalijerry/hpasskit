import Foundation

/// Estimates the ARKit → map rotation φ (map ≈ p + R(φ)(a − a0)) from pairs of "ARKit position a and map position m at the same moment".
///
/// Used when the initial heading is unknown: after auto-locate (cold start) converges, magnetics give the map position and ARKit its own position;
/// comparing the two tracks gives the angle between them. Least squares (2D Procrustes): φ = atan2(Σ a×m, Σ a·m), with a and m mean-centred.
/// Needs a recent stretch of enough length (3 m by default) that is not turning on the spot.
public final class ARMapRotationFit {
    /// Only pairs from this much recent distance (cm) are used
    public var windowCm = 1000.0
    /// Gives a result only after at least this much (cm)
    public var minSpanCm = 300.0
    /// Minimum spacing between pairs (cm)
    public var stepCm = 20.0

    private var pairs: [(a: Point2, m: Point2, s: Double)] = []
    private var path = 0.0

    public init() {}

    public func reset() {
        pairs.removeAll()
        path = 0
    }

    public func add(ar a: Point2, map m: Point2) {
        if let last = pairs.last {
            let d = a.distance(to: last.a)
            guard d >= stepCm else { return }
            guard d < 300 else { reset(); pairs.append((a, m, 0)); return }   // ARKit frame reset
            path += d
        }
        pairs.append((a, m, path))
        while let f = pairs.first, path - f.s > windowCm { pairs.removeFirst() }
    }

    /// Bounding size of the ARKit track in the window (cm)
    public var spanCm: Double {
        guard let f = pairs.first, let l = pairs.last else { return 0 }
        return f.a.distance(to: l.a)
    }

    /// ARKit → map rotation (radians); nil without enough data.
    public var phi: Double? {
        guard pairs.count >= 8, spanCm >= minSpanCm else { return nil }
        let n = Double(pairs.count)
        let ca = pairs.reduce(Point2.zero) { $0 + $1.a } * (1 / n)
        let cm = pairs.reduce(Point2.zero) { $0 + $1.m } * (1 / n)
        var sDot = 0.0, sCross = 0.0
        for p in pairs {
            let a = p.a - ca, m = p.m - cm
            sDot += a.dot(m)
            sCross += a.x * m.y - a.y * m.x
        }
        guard sDot * sDot + sCross * sCross > 1 else { return nil }
        return atan2(sCross, sDot)
    }
}
