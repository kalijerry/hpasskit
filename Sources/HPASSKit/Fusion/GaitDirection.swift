import Foundation

/// Which way the person walks relative to the phone: when the phone faces forward but the person walks backwards / sideways, step heading (= phone heading) pushes the position the wrong way.
///
/// Principle: within each step, horizontal acceleration along the walking direction and vertical acceleration have a fixed phase difference at the step frequency
/// (measured ≈ +75° for an iPhone held for reading while walking forward; see docs/gait-direction.md). Walking backwards reverses the walking direction,
/// so the component projected on "phone forward" is 180° off; walking sideways puts it mainly on the phone's left-right axis.
/// So rotating the step-frequency component of horizontal acceleration back by 75° using the vertical component's phase gives a 2D vector pointing in the real walking direction (relative to the phone).
///
/// Only judged when held for reading / upright (where phone forward has geometric meaning).
struct GaitDirectionDetector {
    enum Direction: Equatable {
        case forward, backward, left, right

        /// Offset added to the phone heading (rad, clockwise positive, consistent with FusionEKF's x = sin θ, y = cos θ).
        var offset: Double {
            switch self {
            case .forward: return 0
            case .backward: return Double.pi
            case .left: return -Double.pi / 2
            case .right: return Double.pi / 2
            }
        }

        /// How many consecutive steps of the same evidence before switching. In offline forward-walking data, single-step "backwards" evidence ran at most 2 steps in a row,
        /// and two-step-window "sideways" evidence (quality > 0.5) at most 3.
        var confirmSteps: Int {
            switch self {
            case .forward: return 2
            case .backward: return 3
            case .left, .right: return 5
            }
        }
    }

    /// Decision per step.
    struct Decision: Equatable {
        /// Direction to push the step (relative to the phone heading).
        var offset: Double
        /// First re-push all pending steps (held back, or pushed in the old direction) with offset.
        var flush = false
        /// Hold this step back for now.
        var hold = false
        /// Push this step as usual, but remember it: re-push in the new direction if a direction change is confirmed later.
        var provisional = false
    }

    /// Phase of horizontal (along walking direction) relative to vertical at the step frequency when walking forward.
    static let phaseRad = FusionMath.radians(75)
    private static let windowMs: Int64 = 2_600

    private struct Sample {
        let t: Int64
        let v: Double
        let f: Double
        let r: Double
        let yaw: Double
    }

    private var samples: [Sample] = []
    private var steps: [Int64] = []
    private(set) var state: Direction = .forward
    private var candidate: Direction?
    private var run = 0
    /// Number of pending steps (pushed early + held back).
    private var pending = 0
    private(set) var diagnostics = GaitDirectionDiagnostics()

    var isHolding: Bool { pending > 1 }

    mutating func reset() {
        let d = diagnostics
        self = Self()
        diagnostics = d
    }

    /// Call once per IMU sample (device-frame acceleration including gravity; up / forward are device-frame unit vectors).
    mutating func record(tMs: Int64, accel a: FusionVec3, up: FusionVec3, forward: FusionVec3, yaw: Double) {
        let f = forward.horizontal(up: up)
        guard f.norm > 0.3, a.norm.isFinite else { return }
        let fh = f.normalized
        let rh = fh.cross(up)
        if let last = samples.last, tMs - last.t > 100 {
            samples.removeAll(keepingCapacity: true)
            steps.removeAll(keepingCapacity: true)
        }
        samples.append(Sample(t: tMs, v: a.dot(up), f: a.dot(fh), r: a.dot(rh), yaw: yaw))
        if let i = samples.firstIndex(where: { tMs - $0.t <= Self.windowMs }), i > 0 { samples.removeFirst(i) }
    }

    /// Call when a step is detected. `handheld` = in the current carry mode phone forward is the direction the person faces (reading / upright / unknown).
    mutating func step(tMs: Int64, handheld: Bool) -> Decision {
        let previous = steps.last
        steps.append(tMs)
        if steps.count > 3 { steps.removeFirst(steps.count - 3) }
        // Stopped and walked again, or changed grip: back to the default "forward", pending steps released in the original direction.
        if !handheld || previous.map({ tMs - $0 > 1_500 }) ?? true {
            return fallBack(to: .forward)
        }
        // No evidence (including mid-turn) or consistent with the current direction: not a streak; pending steps released in the current direction.
        // (In Android handheld data, turns show sporadic alternating backwards / sideways evidence.)
        guard let e = evidence(), e != state else { return fallBack(to: state) }
        var flush = false
        if candidate == e {
            run += 1
        } else {
            // New candidate (or changed candidate): release earlier pending steps in the current direction and restart counting from this step.
            flush = pending > 0
            candidate = e
            run = 1
            pending = 0
        }
        pending += 1
        if run >= e.confirmSteps {
            state = e
            candidate = nil
            run = 0
            pending = 0
            diagnostics.switches += 1
            if e != .forward { diagnostics.nonForwardSwitches += 1 }
            return Decision(offset: e.offset, flush: true)
        }
        // Push the first step of evidence as usual (single-step misjudgements are common; do not make the dot hesitate); hold back from the second consecutive step.
        if run == 1 { return Decision(offset: state.offset, flush: flush, provisional: true) }
        diagnostics.holds += 1
        return Decision(offset: state.offset, flush: flush, hold: true)
    }

    private mutating func fallBack(to direction: Direction) -> Decision {
        let had = pending > 0
        state = direction
        candidate = nil
        run = 0
        pending = 0
        return Decision(offset: state.offset, flush: had)
    }

    /// One-step window decides backwards / forward; two-step window (one stride, left/right sway cancels) decides sideways.
    private func evidence() -> Direction? {
        guard steps.count >= 2 else { return nil }
        let one = harmonic(from: steps[steps.count - 2], to: steps[steps.count - 1])
        var two: (angle: Double, quality: Double)?
        if steps.count >= 3, let a = harmonic(from: steps[steps.count - 3], to: steps[steps.count - 2]),
           let b = harmonic(from: steps[steps.count - 2], to: steps[steps.count - 1]) {
            let wf = a.wf + b.wf, wr = a.wr + b.wr
            two = (atan2(wr, wf), hypot(wf, wr) / max(a.power + b.power, 1e-9))
        }
        if let o = one {
            let angle = atan2(o.wr, o.wf), q = hypot(o.wf, o.wr) / max(o.power, 1e-9)
            if q > 0.4 && abs(angle) > FusionMath.radians(135) { return .backward }
        }
        if let s = two, s.quality > 0.5 {
            let a = abs(s.angle)
            if a > FusionMath.radians(50) && a < FusionMath.radians(130) { return s.angle > 0 ? .right : .left }
        }
        if let o = one {
            let angle = atan2(o.wr, o.wf), q = hypot(o.wf, o.wr) / max(o.power, 1e-9)
            if q > 0.3 && abs(angle) < FusionMath.radians(60) { return .forward }
        }
        return nil
    }

    /// First harmonic at the step frequency within [start, end]: returns the walking direction vector (components on phone forward / right axes) and horizontal harmonic amplitude.
    private func harmonic(from start: Int64, to end: Int64) -> (wf: Double, wr: Double, power: Double)? {
        let dur = end - start
        guard (280...1200).contains(dur) else { return nil }
        let rows = samples.filter { $0.t > start && $0.t <= end }
        guard rows.count >= 9, let y0 = rows.first?.yaw, let y1 = rows.last?.yaw else { return nil }
        // The phone turned > 25° within this step (turning, switching hands): the phase relation is unreliable
        if abs(FusionMath.wrapPi(y1 - y0)) > FusionMath.radians(25) { return nil }
        let n = Double(rows.count)
        let mv = rows.reduce(0) { $0 + $1.v } / n
        let mf = rows.reduce(0) { $0 + $1.f } / n
        let mr = rows.reduce(0) { $0 + $1.r } / n
        var vc = 0.0, vs = 0.0, fc = 0.0, fs = 0.0, rc = 0.0, rs = 0.0
        for row in rows {
            let ph = 2 * Double.pi * Double(row.t - start) / Double(dur)
            let c = cos(ph), s = -sin(ph)
            vc += (row.v - mv) * c; vs += (row.v - mv) * s
            fc += (row.f - mf) * c; fs += (row.f - mf) * s
            rc += (row.r - mr) * c; rs += (row.r - mr) * s
        }
        let vAbs = hypot(vc, vs)
        let hAbs = hypot(hypot(fc, fs), hypot(rc, rs))
        // Step-frequency amplitude (2|X|/n, m/s²): vertical < 0.5 does not look like walking; horizontal < 0.25 cannot give a direction
        // (measured walking forward: horizontal amplitude P1 = 0.34, median 1.0; vertical P1 = 1.0).
        guard 2 * vAbs / n > 0.5, 2 * hAbs / n > 0.25 else { return nil }
        // Re(X · conj(V) · e^{-iφ0}) / |V|
        let k = (cos(Self.phaseRad), -sin(Self.phaseRad))
        func project(_ xc: Double, _ xs: Double) -> Double {
            let pr = xc * vc + xs * vs, pi = xs * vc - xc * vs
            return (pr * k.0 - pi * k.1) / vAbs
        }
        return (project(fc, fs), project(rc, rs), hAbs)
    }
}

/// Session statistics (no timestamps).
public struct GaitDirectionDiagnostics: Codable, Equatable {
    init(holds: Int = 0, switches: Int = 0, nonForwardSwitches: Int = 0) {
        self.holds = holds; self.switches = switches; self.nonForwardSwitches = nonForwardSwitches
    }
    public fileprivate(set) var holds = 0
    public fileprivate(set) var switches = 0
    public fileprivate(set) var nonForwardSwitches = 0

    public var line: String {
        "gait_direction: holds=\(holds) switches=\(switches) non_forward_switches=\(nonForwardSwitches)"
    }
}
