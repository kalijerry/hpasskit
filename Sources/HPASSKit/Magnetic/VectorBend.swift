import Foundation

/// Signed changes in local PDR direction, in degrees. Positive is counterclockwise.
struct VectorBendMeter {
    private static let minChordCm = 25.0
    private static let deadZoneDeg = 2.0

    private var pending = Point2.zero
    private var previousHeading: Double?

    mutating func update(dxCm: Double, dyCm: Double) -> Double {
        let step = Point2(dxCm, dyCm)
        let distance = step.length
        guard distance.isFinite, distance > 0 else { return 0 }

        // A complete step supplies its own direction, including after a sharp turn.
        let chord = distance >= Self.minChordCm ? step : pending + step
        guard chord.length >= Self.minChordCm else {
            pending = chord
            return 0
        }
        pending = .zero

        let heading = atan2(chord.y, chord.x) * (180 / .pi)
        guard let previousHeading else {
            self.previousHeading = heading
            return 0
        }
        var delta = heading - previousHeading
        if delta <= -180 {
            delta += 360
        } else if delta > 180 {
            delta -= 360
        }
        guard abs(delta) > Self.deadZoneDeg else { return 0 }
        self.previousHeading = heading
        return delta
    }

    mutating func reset() {
        pending = .zero
        previousHeading = nil
    }
}
