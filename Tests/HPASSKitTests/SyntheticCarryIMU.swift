import Foundation
@testable import HPASSKit

// Synthesise "person + phone" rigid-body motion producing 50 Hz IMUSample (acceleration with gravity, gyro, field, optional gravity columns / quaternion).
// Fully deterministic, independent of any real recording; used to show heading recovery after carry-mode switches, no particle teleports, stride averaging while swinging, etc.
//
// Frames:
// - World frame F (right-handed): f1 = map +y, f2 = map +x, f3 = up. Map heading θ (0 = +y, dx = sinθ) is the polar angle in the F plane:
//   the walking direction in F is (cosθ, sinθ, 0); counter-clockwise about f3 = θ increasing = ω_up > 0 in the engine convention.
// - Body frame B: b1 forward, b2 left, b3 up.
// - Device frame D: x right, y top, z screen normal (Android convention; flat with screen up gives acceleration ≈ (0, 0, +9.81)).

/// 3×3 rotation matrix, row-major. `rows(r0, r1, r2)`: the new frame's three axes expressed in the old frame → v_new = R·v_old.
struct Rot3 {
    var m: [Double]

    init(_ m: [Double]) { self.m = m.count == 9 ? m : [1, 0, 0, 0, 1, 0, 0, 0, 1] }
    static let identity = Rot3([1, 0, 0, 0, 1, 0, 0, 0, 1])

    static func rows(_ r0: FusionVec3, _ r1: FusionVec3, _ r2: FusionVec3) -> Rot3 {
        Rot3([r0.x, r0.y, r0.z, r1.x, r1.y, r1.z, r2.x, r2.y, r2.z])
    }
    subscript(r: Int, c: Int) -> Double { m[r * 3 + c] }
    func apply(_ v: FusionVec3) -> FusionVec3 {
        FusionVec3(self[0, 0] * v.x + self[0, 1] * v.y + self[0, 2] * v.z,
                   self[1, 0] * v.x + self[1, 1] * v.y + self[1, 2] * v.z,
                   self[2, 0] * v.x + self[2, 1] * v.y + self[2, 2] * v.z)
    }
    func mul(_ b: Rot3) -> Rot3 {
        var o = [Double](repeating: 0, count: 9)
        for r in 0..<3 { for c in 0..<3 { var s = 0.0; for k in 0..<3 { s += self[r, k] * b[k, c] }; o[r * 3 + c] = s } }
        return Rot3(o)
    }
    var transposed: Rot3 { Rot3([self[0, 0], self[1, 0], self[2, 0], self[0, 1], self[1, 1], self[2, 1], self[0, 2], self[1, 2], self[2, 2]]) }

    /// Active rotation of a vector about `axis` (unit) by `angle` (Rodrigues).
    static func axisAngle(_ axis: FusionVec3, _ angle: Double) -> Rot3 {
        let a = axis.normalized, c = cos(angle), s = sin(angle), t = 1 - c
        return Rot3([t * a.x * a.x + c, t * a.x * a.y - s * a.z, t * a.x * a.z + s * a.y,
                     t * a.x * a.y + s * a.z, t * a.y * a.y + c, t * a.y * a.z - s * a.x,
                     t * a.x * a.z - s * a.y, t * a.y * a.z + s * a.x, t * a.z * a.z + c])
    }

    /// Rotation vector (axis × angle): R = exp([v]×).
    var rotationVector: FusionVec3 {
        let tr = self[0, 0] + self[1, 1] + self[2, 2]
        let c = FusionMath.clamp((tr - 1) / 2, -1, 1)
        let ang = acos(c)
        let v = FusionVec3(self[2, 1] - self[1, 2], self[0, 2] - self[2, 0], self[1, 0] - self[0, 1])
        if ang < 1e-9 { return v * 0.5 }
        if ang > Double.pi - 1e-6 {
            // Near 180°: take the axis from the diagonal
            let ax = FusionVec3(max(self[0, 0] + 1, 0).squareRoot(), max(self[1, 1] + 1, 0).squareRoot(), max(self[2, 2] + 1, 0).squareRoot()) * (1 / 2.0.squareRoot())
            return ax.normalized * ang
        }
        return v * (ang / (2 * sin(ang)))
    }

    /// Quaternion (w, x, y, z) for the same active rotation.
    var quaternion: (w: Double, x: Double, y: Double, z: Double) {
        let tr = self[0, 0] + self[1, 1] + self[2, 2]
        var w: Double, x: Double, y: Double, z: Double
        if tr > 0 {
            let s = (tr + 1).squareRoot() * 2
            w = 0.25 * s; x = (self[2, 1] - self[1, 2]) / s; y = (self[0, 2] - self[2, 0]) / s; z = (self[1, 0] - self[0, 1]) / s
        } else if self[0, 0] > self[1, 1] && self[0, 0] > self[2, 2] {
            let s = (1 + self[0, 0] - self[1, 1] - self[2, 2]).squareRoot() * 2
            w = (self[2, 1] - self[1, 2]) / s; x = 0.25 * s; y = (self[0, 1] + self[1, 0]) / s; z = (self[0, 2] + self[2, 0]) / s
        } else if self[1, 1] > self[2, 2] {
            let s = (1 + self[1, 1] - self[0, 0] - self[2, 2]).squareRoot() * 2
            w = (self[0, 2] - self[2, 0]) / s; x = (self[0, 1] + self[1, 0]) / s; y = 0.25 * s; z = (self[1, 2] + self[2, 1]) / s
        } else {
            let s = (1 + self[2, 2] - self[0, 0] - self[1, 1]).squareRoot() * 2
            w = (self[1, 0] - self[0, 1]) / s; x = (self[0, 2] + self[2, 0]) / s; y = (self[1, 2] + self[2, 1]) / s; z = 0.25 * s
        }
        let n = (w * w + x * x + y * y + z * z).squareRoot()
        return (w / n, x / n, y / n, z / n)
    }

    /// Spherical interpolation between two rotations (t ∈ [0, 1]): R(t) = exp(t·log(B·Aᵀ))·A.
    static func slerp(_ a: Rot3, _ b: Rot3, _ t: Double) -> Rot3 {
        let d = b.mul(a.transposed).rotationVector
        guard d.norm > 1e-12 else { return a }
        return Rot3.axisAngle(d.normalized, d.norm * t).mul(a)
    }
}

/// Carry pose (phone relative to body), with the periodic motion specific to that pose.
enum CarryPosture: Equatable {
    /// Looking at the screen: top forward, screen facing up and back, screen tilt tiltDeg (0 = flat)
    case texting(tiltDeg: Double)
    /// Upright (AR pose): screen facing the user, tilted back backDeg
    case upright(backDeg: Double)
    /// At the ear: long axis tilted back tiltDeg, right / left ear; head turns ±headTurnDeg
    case calling(tiltDeg: Double, rightEar: Bool, headTurnDeg: Double)
    /// Front trouser pocket: top down, screen toward the leg (backward), then rotated yawDeg about vertical; the thigh swings ±thighDeg at stride frequency
    case pocket(yawDeg: Double, thighDeg: Double)
    /// Right arm hanging and swinging: arm ±armDeg, wrist yaw ±wristYawDeg (stride frequency)
    case swinging(armDeg: Double, wristYawDeg: Double)
    /// Shoulder bag: phone upright in the bag, rotated yawDeg about vertical, swaying ±swayDeg
    case bag(yawDeg: Double, swayDeg: Double)

    var carryMode: CarryMode {
        switch self {
        case .texting: return .texting
        case .upright: return .upright
        case .calling: return .calling
        case .pocket: return .pocket
        case .swinging: return .swinging
        case .bag: return .bag
        }
    }
}

/// Walking script: heading segments, speed, cadence; pose segments (switches use a 1 s spherical interpolation).
struct CarryScript {
    struct HeadingSeg { var fromS: Double; var headingDeg: Double }
    struct PostureSeg { var fromS: Double; var posture: CarryPosture }
    struct Pause { var fromS: Double; var toS: Double }

    var durationS: Double
    var headings: [HeadingSeg]
    var postures: [PostureSeg]
    var pauses: [Pause] = []
    var speedMS = 1.3
    var stepHz = 2.0
    var turnRampS = 1.0
    var transitionS = 1.0
    /// Start (map cm)
    var startCm = Point2(300, 200)
    /// Whether to write gravity columns / quaternion (format v4)
    var v4 = true
}

/// Truth for one sample.
struct CarryTruth {
    var tMs: Int64
    /// Body position (map cm)
    var position: Point2
    /// Walking heading (rad, map convention)
    var headingRad: Double
    var posture: CarryPosture
    var walking: Bool
}

/// Rigid-body motion synthesiser.
struct CarrySim {
    static let g = FusionMath.gravity
    static let dtS = 0.02
    static let t0: Int64 = 1_700_000_000_000

    let script: CarryScript
    /// World-frame field (µT): (Bz, Bh) by map position, horizontal component toward a fixed bearing `fieldAzimuthRad`
    var field: (Point2) -> (vertical: Double, horizontal: Double) = { _ in (-42, 24) }
    var fieldAzimuthRad = 0.4
    var accNoise = 0.05, gyroNoise = 0.01, magNoise = 0.3
    private var seed: UInt64 = 0x9E3779B97F4A7C15

    init(script: CarryScript) { self.script = script }

    private mutating func noise() -> Double {
        seed = seed &* 6364136223846793005 &+ 1442695040888963407
        let u1 = Double((seed >> 11) & 0x000F_FFFF_FFFF_FFFF) / Double(1 << 52)
        seed = seed &* 6364136223846793005 &+ 1442695040888963407
        let u2 = Double((seed >> 11) & 0x000F_FFFF_FFFF_FFFF) / Double(1 << 52)
        return (-2 * log(max(u1, 1e-12))).squareRoot() * cos(2 * Double.pi * u2)
    }

    // MARK: Body

    func walking(at t: Double) -> Bool { !script.pauses.contains { t >= $0.fromS && t < $0.toS } }

    /// Walking heading (rad), segmented + linear transitions
    func heading(at t: Double) -> Double {
        var h = FusionMath.radians(script.headings.first?.headingDeg ?? 0)
        for (i, seg) in script.headings.enumerated() where i > 0 {
            let target = FusionMath.radians(seg.headingDeg)
            if t >= seg.fromS + script.turnRampS { h = target }
            else if t > seg.fromS {
                let u = (t - seg.fromS) / script.turnRampS
                h = FusionMath.wrapTwoPi(h + FusionMath.wrapPi(target - h) * u)
                break
            } else { break }
        }
        return FusionMath.wrapTwoPi(h)
    }

    /// Position (m) of the body reference point (pelvis) in F, with walking bounce, fore-aft speed variation and side sway. Coarse-grid integration + analytic bounce.
    private func bodyPositions(dt: Double, steps: Int) -> [FusionVec3] {
        var out: [FusionVec3] = []
        out.reserveCapacity(steps)
        var p = FusionVec3(script.startCm.y / 100, script.startCm.x / 100, 0)   // F: (map y, map x, up)
        let fs = script.stepHz, fstride = fs / 2
        for i in 0..<steps {
            let t = Double(i) * dt
            let h = heading(at: t)
            let dir = FusionVec3(cos(h), sin(h), 0)
            let left = FusionVec3(-sin(h), cos(h), 0)
            var q = p
            if walking(at: t) {
                let v = script.speedMS * (1 + 0.08 * sin(2 * Double.pi * fs * t + 0.3))
                p = p + dir * (v * dt)
                q = p + FusionVec3(0, 0, 0.018 * sin(2 * Double.pi * fs * t)) + left * (0.03 * sin(2 * Double.pi * fstride * t))
            }
            out.append(q)
        }
        return out
    }

    // MARK: Phone relative to body

    /// Pose segments + transitions
    private func postureBlend(at t: Double) -> (a: CarryPosture, b: CarryPosture, u: Double) {
        var cur = script.postures.first?.posture ?? .texting(tiltDeg: 40)
        for (i, seg) in script.postures.enumerated() where i > 0 {
            if t >= seg.fromS + script.transitionS { cur = seg.posture }
            else if t >= seg.fromS {
                let u = (t - seg.fromS) / script.transitionS
                return (cur, seg.posture, u * u * (3 - 2 * u))
            } else { break }
        }
        return (cur, cur, 0)
    }

    /// Device axes in the body frame (R_DB: v_D = R·v_B) and phone position relative to the body reference point (m, body frame).
    private func devicePose(_ p: CarryPosture, t: Double, walking: Bool) -> (rot: Rot3, offset: FusionVec3) {
        let fstride = script.stepHz / 2
        let osc = walking ? 1.0 : 0.0
        func frame(y: FusionVec3, z: FusionVec3) -> Rot3 {
            let yn = y.normalized
            let zn = (z - yn * z.dot(yn)).normalized
            let xn = yn.cross(zn)
            return Rot3.rows(xn, yn, zn)
        }
        switch p {
        case .texting(let tilt):
            let r = FusionMath.radians(tilt)
            // A little natural hand jitter (±2.5° pitch, cadence)
            let jitter = FusionMath.radians(2.5) * sin(2 * Double.pi * script.stepHz * t + 1) * osc
            let fr = frame(y: FusionVec3(cos(r + jitter), 0, sin(r + jitter)), z: FusionVec3(-sin(r + jitter), 0, cos(r + jitter)))
            return (fr, FusionVec3(0.3, 0, 0.3))
        case .upright(let back):
            let r = FusionMath.radians(back)
            let fr = frame(y: FusionVec3(-sin(r), 0, cos(r)), z: FusionVec3(-cos(r), 0, -sin(r)))
            return (fr, FusionVec3(0.35, 0, 0.45))
        case .calling(let tilt, let right, let headTurn):
            let r = FusionMath.radians(tilt)
            let side: Double = right ? 1 : -1
            let base = frame(y: FusionVec3(-sin(r), 0, cos(r)), z: FusionVec3(0, side, 0))
            // Head turning left and right: about the vertical axis, slower (0.3 Hz)
            let yaw = FusionMath.radians(headTurn) * sin(2 * Double.pi * 0.3 * t) * osc
            let rot = base.mul(Rot3.axisAngle(FusionVec3(0, 0, 1), -yaw))
            return (rot, FusionVec3(0.05, -side * 0.1, 0.65))
        case .pocket(let yawDeg, let thighDeg):
            // Base: top down, screen backward (against the thigh); the thigh swings about b2; pelvis ±5° yaw
            let base = frame(y: FusionVec3(0, 0, -1), z: FusionVec3(-1, 0, 0))
            let phi = FusionMath.radians(thighDeg) * sin(2 * Double.pi * fstride * t) * osc
            let pelvis = FusionMath.radians(5) * sin(2 * Double.pi * fstride * t + 0.5) * osc
            let yaw = FusionMath.radians(yawDeg) + pelvis
            // Axes in B: pitch then yaw → device axes = Ryaw·Rpitch·base axes ⇒ R_DB = base·Rpitchᵀ·Ryawᵀ
            let rot = base.mul(Rot3.axisAngle(FusionVec3(0, 1, 0), -phi)).mul(Rot3.axisAngle(FusionVec3(0, 0, 1), -yaw))
            // Phone at mid-thigh, swinging with the thigh (= the rotated −y direction)
            let thigh = FusionVec3(-sin(phi), 0, -cos(phi)) * 0.25
            return (rot, FusionVec3(0.05, -0.12, -0.1) + thigh)
        case .swinging(let armDeg, let wristDeg):
            let alpha = FusionMath.radians(armDeg) * sin(2 * Double.pi * fstride * t) * osc
            let wrist = FusionMath.radians(wristDeg) * sin(2 * Double.pi * fstride * t + 0.6) * osc
            let armDir = FusionVec3(sin(alpha), 0, -cos(alpha))
            let base = frame(y: armDir, z: FusionVec3(0, 1, 0))
            let rot = base.mul(Rot3.axisAngle(FusionVec3(0, 0, 1), -wrist))
            return (rot, FusionVec3(0, -0.2, 0.4) + armDir * 0.6)
        case .bag(let yawDeg, let swayDeg):
            let base = frame(y: FusionVec3(0.1, 0, 1), z: FusionVec3(0, -1, 0))
            let sway = FusionMath.radians(swayDeg) * sin(2 * Double.pi * fstride * t + 0.2) * osc
            let rot = base.mul(Rot3.axisAngle(FusionVec3(1, 0, 0), -sway)).mul(Rot3.axisAngle(FusionVec3(0, 0, 1), -FusionMath.radians(yawDeg)))
            // The bag bounces a little more with each step
            let bounce = FusionVec3(0, 0, 0.01 * sin(2 * Double.pi * script.stepHz * t + 0.9)) * osc
            return (rot, FusionVec3(-0.1, -0.25, -0.2) + bounce)
        }
    }

    private func deviceInBody(at t: Double) -> (rot: Rot3, offset: FusionVec3) {
        let w = walking(at: t)
        let b = postureBlend(at: t)
        let pa = devicePose(b.a, t: t, walking: w)
        if b.u <= 0 { return pa }
        let pb = devicePose(b.b, t: t, walking: w)
        return (Rot3.slerp(pa.rot, pb.rot, b.u), pa.offset + (pb.offset - pa.offset) * b.u)
    }

    /// R_BF(θ): F → B
    private func bodyRot(_ h: Double) -> Rot3 {
        Rot3.rows(FusionVec3(cos(h), sin(h), 0), FusionVec3(-sin(h), cos(h), 0), FusionVec3(0, 0, 1))
    }

    // MARK: Generation

    /// Generate samples and truth for the whole run.
    mutating func generate() -> (samples: [IMUSample], truth: [CarryTruth]) {
        let fine = 0.005                       // fine grid for differencing
        let n = Int(script.durationS / fine) + 3
        let body = bodyPositions(dt: fine, steps: n)
        // Phone position and attitude in F (fine grid)
        var phonePos: [FusionVec3] = [], rots: [Rot3] = []
        phonePos.reserveCapacity(n); rots.reserveCapacity(n)
        for i in 0..<n {
            let t = Double(i) * fine
            let h = heading(at: t)
            let rbf = bodyRot(h)
            let (rdb, off) = deviceInBody(at: t)
            rots.append(rdb.mul(rbf))
            phonePos.append(body[i] + rbf.transposed.apply(off))
        }
        var samples: [IMUSample] = [], truth: [CarryTruth] = []
        let stride = Int((CarrySim.dtS / fine).rounded())
        var i = stride
        while i + stride < n {
            let t = Double(i) * fine
            let r = rots[i]
            // Acceleration: second-order central difference + gravity (Android convention: reads +g up at rest)
            let acc = (phonePos[i + 1] - phonePos[i] * 2 + phonePos[i - 1]) * (1 / (fine * fine))
            let aF = acc + FusionVec3(0, 0, CarrySim.g)
            let aD = r.apply(aF)
            // Angular velocity: R(t+h)·R(t−h)ᵀ = exp(−[ω·2h]×)
            let dR = rots[i + 1].mul(rots[i - 1].transposed)
            let w = dR.rotationVector * (-1 / (2 * fine))
            // Field
            let p = body[i]
            let mapPos = Point2(p.y * 100, p.x * 100)
            let f = field(mapPos)
            let bF = FusionVec3(f.horizontal * cos(fieldAzimuthRad), f.horizontal * sin(fieldAzimuthRad), f.vertical)
            let mD = r.apply(bF)
            let gD = r.apply(FusionVec3(0, 0, CarrySim.g))
            let q = r.transposed.quaternion          // device → world
            var s = IMUSample(tMs: CarrySim.t0 + Int64((t * 1000).rounded()),
                              ax: aD.x + noise() * accNoise, ay: aD.y + noise() * accNoise, az: aD.z + noise() * accNoise,
                              gx: w.x + noise() * gyroNoise, gy: w.y + noise() * gyroNoise, gz: w.z + noise() * gyroNoise,
                              mx: mD.x + noise() * magNoise, my: mD.y + noise() * magNoise, mz: mD.z + noise() * magNoise)
            if script.v4 {
                s.gravity = (gD.x, gD.y, gD.z)
                s.attitude = q
            }
            samples.append(s)
            truth.append(CarryTruth(tMs: s.tMs, position: mapPos, headingRad: heading(at: t),
                                    posture: postureBlend(at: t).b, walking: walking(at: t)))
            i += stride
        }
        return (samples, truth)
    }
}
