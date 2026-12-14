import Foundation

struct LocalVectorSample {
    let tMs: Int64
    let field: SIMD3<Double>
    let segment: Int
}

/// A causal, gravity-aligned frame whose initial heading matches Fusion PDR.
struct LocalVectorStream {
    static let maxIMUGapMs: Int64 = 150

    private var lastTime: Int64? = nil
    private var lastGyro: SIMD3<Double>? = nil
    private var forward: SIMD3<Double>? = nil
    private(set) var segment = 0

    var inertialValid: Bool { lastGyro != nil && forward != nil }

    mutating func update(tMs: Int64, up: SIMD3<Double>?, gyro: SIMD3<Double>?,
                         magnetic: SIMD3<Double>?) -> LocalVectorSample? {
        var elapsed: Int64 = 0
        if let lastTime {
            guard tMs > lastTime else { return nil }
            let difference = tMs.subtractingReportingOverflow(lastTime)
            elapsed = difference.overflow ? .max : difference.partialValue
        }
        lastTime = tMs
        guard let measuredUp = up, let up = Self.unit(measuredUp),
              let gyro, Self.isFinite(gyro) else {
            lastGyro = nil
            return nil
        }

        var heading: SIMD3<Double>?
        if let forward {
            var transported = forward
            if let lastGyro, elapsed <= Self.maxIMUGapMs {
                transported = Self.transport(forward, from: lastGyro, to: gyro, dt: Double(elapsed) / 1_000)
            } else {
                segment += 1
            }
            heading = Self.unit(Self.horizontal(transported, up: up))
        }
        if heading == nil {
            if forward != nil { segment += 1 }
            let projectedY = Self.horizontal(SIMD3(0, 1, 0), up: up)
            if Self.length(projectedY) > 0.2 {
                heading = Self.unit(projectedY)
            } else {
                heading = Self.unit(Self.horizontal(SIMD3(0, 0, -1), up: up))
            }
        }
        forward = heading
        lastGyro = gyro

        guard let heading, let magnetic, (15.0...90.0).contains(Self.length(magnetic)) else { return nil }
        // Up cross forward preserves Fusion's horizontal yaw sign and the survey axis order.
        let left = Self.cross(up, heading)
        let field = SIMD3(Self.dot(magnetic, left), Self.dot(magnetic, heading), Self.dot(magnetic, up))
        return LocalVectorSample(tMs: tMs, field: field, segment: segment)
    }

    private static func isFinite(_ vector: SIMD3<Double>) -> Bool {
        vector.x.isFinite && vector.y.isFinite && vector.z.isFinite
    }

    private static func length(_ vector: SIMD3<Double>) -> Double {
        hypot(hypot(vector.x, vector.y), vector.z)
    }

    private static func unit(_ vector: SIMD3<Double>) -> SIMD3<Double>? {
        let norm = length(vector)
        guard norm.isFinite, norm > 1e-8 else { return nil }
        return vector / norm
    }

    private static func dot(_ a: SIMD3<Double>, _ b: SIMD3<Double>) -> Double {
        a.x * b.x + a.y * b.y + a.z * b.z
    }

    private static func cross(_ a: SIMD3<Double>, _ b: SIMD3<Double>) -> SIMD3<Double> {
        SIMD3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
    }

    private static func horizontal(_ vector: SIMD3<Double>, up: SIMD3<Double>) -> SIMD3<Double> {
        vector - up * dot(vector, up)
    }

    private static func transport(_ vector: SIMD3<Double>, from previous: SIMD3<Double>,
                                  to gyro: SIMD3<Double>, dt: Double) -> SIMD3<Double> {
        // A fixed world axis moves in the opposite sense to the body gyro increment.
        let halfTime = -0.5 * dt
        let increment = previous * halfTime + gyro * halfTime
        let angle = length(increment)
        guard angle >= 1e-9 else { return vector }
        let axis = increment / angle
        let first = cross(axis, vector)
        let second = cross(axis, first)
        let halfSine = sin(angle / 2)
        return vector + first * sin(angle) + second * (2 * halfSine * halfSine)
    }
}
