import Foundation

/// "Map ↔ ARKit" alignment and display state for AR navigation. **Display only; never fed back into positioning.**
///
/// Input (every UI refresh, about 5 Hz): the map position from the positioning engine (cm, may be nil), whether positioning is trustworthy, ARKit camera position (x, z) (cm),
/// whether ARKit tracking is normal. Output: a smoothed `MapARTransform` (map → ARKit) and what to show now (`Status`).
///
/// Method:
/// - Rotation φ: 2D Procrustes between the walked map track and the ARKit track (`ARMapRotationFit`, needs at least 3 m walked recently).
/// - Translation: map ≈ R(φ)·a + o. Each update computes a target o from the current pair and low-passes it with time constant `smoothingSec`,
///   so when magnetics correct the position, the route in AR glides instead of jumping; when far off (> `snapCm`, e.g. relocalization) it jumps straight there.
/// - When the track fit residual is too large (map and ARKit track shapes disagree), nothing is shown and it goes back to "walk a few more steps".
/// - **Locked after alignment** (2026-12-09 field test: "the route is not locked to the floor"): ARKit itself is very stable over tens of metres; it is the magnetic position that wobbles (± 1 m).
///   So after the first alignment, translation follows slowly with `lockedSmoothingSec` (10 s) and rotation with `lockedRotationSec` (4 s); only when the magnetic position and the view differ by 3 m or more
///   for 3 s (`relockCm`, `relockAfterSec`, e.g. after relocalization) does it jump at once.
///
/// Whenever not aligned, positioning untrustworthy, or ARKit tracking abnormal, **no route is drawn**, only a hint: better to draw nothing than something wrong.
public final class ARNavAligner {
    public enum Status: Equatable {
        /// No position yet (locating)
        case waitingForFix
        /// Have a position, waiting to walk far enough for the rotation; progress 0…1
        case walkToAlign(progress: Double)
        /// Aligned; the route can be drawn
        case ready
        /// Weak positioning signal / position updates paused
        case positionLost
        /// ARKit tracking abnormal (too dark, occluded, moving too fast)
        case trackingLimited
    }

    /// Low-pass time constant (seconds)
    public var smoothingSec = 1.5
    /// Translation differences above this (cm) jump straight there instead of gliding (before locking)
    public var snapCm = 500.0
    /// Time constant (seconds) for following the magnetic position after locking
    public var lockedSmoothingSec = 10.0
    /// Rotation time constant (seconds) after locking: rotation comes from a fit of the last 10 m and is stable; right after alignment only 3 m were walked and it is a few degrees off, so it must keep correcting
    public var lockedRotationSec = 4.0
    /// After locking, a difference above this (cm)…
    public var relockCm = 300.0
    /// …held for this long (seconds) triggers a jump and realignment
    public var relockAfterSec = 3.0
    /// A track fit residual (RMS, cm) above this means not aligned
    public var maxResidualCm = 150.0
    /// ARKit tracking abnormal for this long (seconds) before trackingLimited (a single abnormal frame does not flash)
    public var trackingGraceSec = 1.0

    public let rotFit = ARMapRotationFit()

    public private(set) var status: Status = .waitingForFix
    /// Smoothed transform (map → ARKit); only use it to draw the route when status == .ready
    public private(set) var transform: MapARTransform?
    /// Residual of the latest track fit (cm)
    public private(set) var residualCm: Double?

    private var phi: Double?
    private var offset: Point2?
    private var lastT: Double?
    private var badTrackingSince: Double?
    private var recent: [(a: Point2, m: Point2)] = []
    /// Aligned once already (locked)
    public private(set) var locked = false
    private var farSince: Double?

    public init() {}

    public func reset() {
        rotFit.reset()
        status = .waitingForFix
        transform = nil
        residualCm = nil
        phi = nil
        offset = nil
        lastT = nil
        badTrackingSince = nil
        recent.removeAll()
        locked = false
        farSince = nil
    }

    /// Feeds one update and returns the new status.
    /// - Parameters:
    ///   - tSec: monotonic time (seconds)
    ///   - map: position currently shown by the engine (cm); nil = not located yet
    ///   - positionTrusted: positioning is trustworthy (not "weak signal / paused")
    ///   - ar: ARKit camera position (x, z) (cm); nil = no frame yet
    ///   - trackingNormal: ARKit tracking state is normal
    @discardableResult
    public func update(tSec: Double, map: Point2?, positionTrusted: Bool, ar: Point2?, trackingNormal: Bool) -> Status {
        let dt = lastT.map { max(0, min(tSec - $0, 2)) } ?? 0
        lastT = tSec

        if trackingNormal { badTrackingSince = nil } else if badTrackingSince == nil { badTrackingSince = tSec }
        guard let m = map, let a = ar else {
            status = map == nil ? .waitingForFix : status
            if map == nil { transform = nil }
            return status
        }
        if trackingNormal {
            // Collect pairs only while ARKit tracking is normal: ARKit positions drift otherwise
            rotFit.add(ar: a, map: m)
            recent.append((a, m))
            if recent.count > 150 { recent.removeFirst(recent.count - 150) }
        }
        if let newPhi = rotFit.phi {
            if let p = phi {
                // Rotation is smoothed too: each second it catches up at most 1 − e^(−dt/τ) of the difference
                let d = atan2(sin(newPhi - p), cos(newPhi - p))
                phi = p + d * blend(dt, tau: locked ? lockedRotationSec : smoothingSec)
            } else {
                phi = newPhi
            }
        }
        guard let phi else {
            transform = nil
            status = positionTrusted ? .walkToAlign(progress: min(rotFit.spanCm / rotFit.minSpanCm, 0.99)) : .positionLost
            return status
        }
        let c = cos(phi), s = sin(phi)
        let ra = Point2(a.x * c - a.y * s, a.x * s + a.y * c)
        let target = m - ra
        if let o = offset {
            let gap = o.distance(to: target)
            if locked {
                // Locked: jump only when far off for long enough, otherwise follow slowly
                if gap > relockCm { farSince = farSince ?? tSec } else { farSince = nil }
                if let f = farSince, tSec - f >= relockAfterSec {
                    offset = target
                    farSince = nil
                } else {
                    offset = o + (target - o) * blend(dt, tau: lockedSmoothingSec)
                }
            } else if gap < snapCm {
                offset = o + (target - o) * blend(dt, tau: smoothingSec)
            } else {
                offset = target
            }
        } else {
            offset = target
        }
        let o = offset!
        // Map → ARKit: pRef = R a + o and aRef = a are the same point
        transform = MapARTransform(pRef: ra + o, aRef: a, phi: phi)
        residualCm = fitResidual(phi: phi)

        if let b = badTrackingSince, tSec - b >= trackingGraceSec {
            status = .trackingLimited
        } else if !positionTrusted {
            status = .positionLost
        } else if let r = residualCm, r > maxResidualCm {
            status = .walkToAlign(progress: 0.5)
        } else {
            status = .ready
            locked = true
        }
        return status
    }

    private func blend(_ dt: Double, tau: Double) -> Double {
        tau <= 0 ? 1 : 1 - exp(-dt / tau)
    }

    /// Shape residual of recent pairs under the current rotation (RMS after removing each side's mean), unaffected by translation.
    private func fitResidual(phi: Double) -> Double? {
        guard recent.count >= 8 else { return nil }
        let n = Double(recent.count)
        let ca = recent.reduce(Point2.zero) { $0 + $1.a } * (1 / n)
        let cm = recent.reduce(Point2.zero) { $0 + $1.m } * (1 / n)
        let c = cos(phi), s = sin(phi)
        var sum = 0.0
        for p in recent {
            let a = p.a - ca, m = p.m - cm
            let ra = Point2(a.x * c - a.y * s, a.x * s + a.y * c)
            let d = m - ra
            sum += d.dot(d)
        }
        return (sum / n).squareRoot()
    }
}

/// Cuts a piece of the route ahead of the current position (cm) for AR drawing: only the stretch ahead is drawn, since far route segments drawn through walls mislead.
public enum RouteAhead {
    /// Projects `p` onto the polyline and returns the piece starting at the projection and extending `lengthCm` ahead (including the projection). Empty with fewer than 2 points.
    public static func slice(_ pts: [Point2], from p: Point2, lengthCm: Double) -> [Point2] {
        guard pts.count >= 2 else { return [] }
        var best = (seg: 0, t: 0.0, d: Double.infinity)
        for i in 1..<pts.count {
            let a = pts[i - 1], b = pts[i]
            let ab = b - a
            let l2 = ab.dot(ab)
            let t = l2 < 1e-9 ? 0 : max(0, min(1, (p - a).dot(ab) / l2))
            let q = a + ab * t
            let d = q.distance(to: p)
            if d < best.d { best = (i, t, d) }
        }
        let a = pts[best.seg - 1], b = pts[best.seg]
        var out = [a + (b - a) * best.t]
        var left = lengthCm
        var i = best.seg
        while i < pts.count, left > 0 {
            let from = out.last!
            let to = pts[i]
            let l = from.distance(to: to)
            if l >= left {
                out.append(from + (to - from) * (left / max(l, 1e-9)))
                left = 0
            } else {
                out.append(to)
                left -= l
            }
            i += 1
        }
        return out.count >= 2 && (out.first!.distance(to: out.last!) > 1 || out.count > 2) ? out : []
    }
}
