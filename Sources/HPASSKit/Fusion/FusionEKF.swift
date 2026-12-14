import Foundation

/// 3×3 matrix, row-major. Used only inside the fusion module (no simd).
struct FusionMat3 {
    /// 9 elements, row-major. A wrong length at construction degrades to the zero matrix (no crash).
    private(set) var m: [Double]

    init(_ v: [Double]) {
        m = v.count == 9 ? v : [Double](repeating: 0, count: 9)
    }

    static var zero: FusionMat3 { FusionMat3([Double](repeating: 0, count: 9)) }
    static var identity: FusionMat3 { FusionMat3([1, 0, 0, 0, 1, 0, 0, 0, 1]) }

    subscript(r: Int, c: Int) -> Double {
        get {
            let i = r * 3 + c
            return (i >= 0 && i < 9) ? m[i] : 0
        }
        set {
            let i = r * 3 + c
            if i >= 0 && i < 9 { m[i] = newValue }
        }
    }

    func mul(_ b: FusionMat3) -> FusionMat3 {
        var out = [Double](repeating: 0, count: 9)
        for r in 0..<3 {
            for c in 0..<3 {
                var s = 0.0
                for k in 0..<3 { s += self[r, k] * b[k, c] }
                out[r * 3 + c] = s
            }
        }
        return FusionMat3(out)
    }

    var transposed: FusionMat3 {
        FusionMat3([self[0, 0], self[1, 0], self[2, 0],
                    self[0, 1], self[1, 1], self[2, 1],
                    self[0, 2], self[1, 2], self[2, 2]])
    }
}

/// Extended Kalman filter with state **[x, y, θ]**:
/// - x, y in **metres**, map frame (converted to cm at the call boundary);
/// - θ in rad, map frame, 0 = +y, dx = L·sinθ, dy = L·cosθ (conventions in FusionTypes.swift).
///
/// Why an EKF rather than a particle filter:
/// 1. the only nonlinearity here is the trigonometry of "heading → displacement"; with 0.6 m steps and a heading 1σ of a few degrees,
///    first-order linearization error is far below positioning noise (1–3 m), so an EKF is enough;
/// 2. 3 Hz output, 50 Hz input, long-running on a phone: the EKF's constant cost uses much less power than hundreds of particles;
/// 3. the EKF has an analytic innovation covariance S for chi-square / Mahalanobis outlier gating; a particle filter needs extra design;
/// 4. aisle constraints are a "hard projection" here, not "multiple hypotheses". Only multi-hypothesis tracking between parallel aisles
///    gives particle filters a clear edge; that is a possible later direction.
///
/// Threading: value type, owned exclusively by FusionEngine and used on its serial queue.
struct FusionEKFState {
    var x: Double = 0
    var y: Double = 0
    var th: Double = 0
    /// Covariance, order [x, y, θ], units m² / m·rad / rad².
    var p: FusionMat3 = FusionMat3.identity

    /// Position 1σ (m): RMS of the two position diagonal entries.
    var posSigmaM: Double {
        let v = 0.5 * (p[0, 0] + p[1, 1])
        return v > 0 ? v.squareRoot() : 0
    }

    mutating func reset(posSigmaM: Double, headSigmaRad: Double) {
        x = 0; y = 0; th = 0
        p = FusionMat3.zero
        p[0, 0] = posSigmaM * posSigmaM
        p[1, 1] = posSigmaM * posSigmaM
        p[2, 2] = headSigmaRad * headSigmaRad
    }

    mutating func setPosition(_ xm: Double, _ ym: Double, sigmaM: Double) {
        x = xm; y = ym
        p[0, 0] = sigmaM * sigmaM
        p[1, 1] = sigmaM * sigmaM
        p[0, 1] = 0; p[1, 0] = 0
        // Position was forcibly reset; its previous correlation with heading no longer holds
        p[0, 2] = 0; p[2, 0] = 0
        p[1, 2] = 0; p[2, 1] = 0
    }

    mutating func setHeading(_ t: Double, sigmaRad: Double) {
        th = FusionMath.wrapTwoPi(t)
        p[2, 2] = sigmaRad * sigmaRad
        p[0, 2] = 0; p[2, 0] = 0
        p[1, 2] = 0; p[2, 1] = 0
    }

    /// Heading increment (gyro integration from the attitude complementary filter); the mean is added directly, uncertainty is handled by propagateTime.
    mutating func addHeadingDelta(_ d: Double) {
        guard d.isFinite else { return }
        th = FusionMath.wrapTwoPi(th + d)
    }

    mutating func inflatePosition(addVarM2: Double) {
        p[0, 0] += max(addVarM2, 0)
        p[1, 1] += max(addVarM2, 0)
    }

    /// Time propagation: random walk of position and heading. Rates in m/√s and rad/√s.
    mutating func propagateTime(dt: Double, posRate: Double, headRate: Double) {
        guard dt > 0 else { return }
        p[0, 0] += posRate * posRate * dt
        p[1, 1] += posRate * posRate * dt
        p[2, 2] += headRate * headRate * dt
    }

    /// State propagation on a detected step (PDR dead reckoning).
    /// - Parameters:
    ///   - lengthApplied: displacement actually added to the mean (m). The part already interpolated between steps is subtracted.
    ///   - lengthForNoise: full step length of this step (m), used for the Jacobian and process noise: the covariance should reflect the whole step.
    ///   - sigmaLenRel: relative step length error (1σ).
    ///   - sigmaHeadStep: heading error within one step (1σ, rad).
    /// `directionOffset`: angle of walking direction relative to heading θ (backwards = π, sideways = ±π/2; see GaitDirectionDetector).
    mutating func propagateStep(lengthApplied: Double, lengthForNoise: Double,
                                sigmaLenRel: Double, sigmaHeadStep: Double, directionOffset: Double = 0) {
        let s = sin(th + directionOffset)
        let c = cos(th + directionOffset)
        let la = lengthApplied.isFinite ? max(lengthApplied, 0) : 0
        let ln = lengthForNoise.isFinite ? max(lengthForNoise, 0.05) : 0.05

        x += la * s
        y += la * c

        // F = ∂f/∂[x,y,θ]; use the full step length so the position-heading correlation matches the distance actually walked.
        var f = FusionMat3.identity
        f[0, 2] = ln * c
        f[1, 2] = -ln * s
        p = f.mul(p).mul(f.transposed)

        // Control noise V·M·Vᵀ, M = diag(σ_L², σ_θ²), V = [[sinθ, L·cosθ], [cosθ, −L·sinθ], [0, 1]]
        let sl = max(sigmaLenRel, 0) * ln
        let st = max(sigmaHeadStep, 0)
        addOuter(sl, s, c, 0)
        addOuter(st, ln * c, -ln * s, 1)
        symmetrize()
    }

    /// Squared Mahalanobis distance of a position observation (2 degrees of freedom), for chi-square gating.
    func positionMahalanobis(zx: Double, zy: Double, r: Double) -> Double {
        let s00 = p[0, 0] + r
        let s01 = p[0, 1]
        let s11 = p[1, 1] + r
        let det = s00 * s11 - s01 * s01
        guard det > 1e-12 else { return 0 }
        let nx = zx - x
        let ny = zy - y
        let i00 = s11 / det
        let i01 = -s01 / det
        let i11 = s00 / det
        let d2 = nx * (i00 * nx + i01 * ny) + ny * (i01 * nx + i11 * ny)
        return d2.isFinite ? max(d2, 0) : 0
    }

    /// Position observation update. H = [[1,0,0],[0,1,0]], R = r·I.
    mutating func updatePosition(zx: Double, zy: Double, r: Double) {
        guard zx.isFinite && zy.isFinite else { return }
        let s00 = p[0, 0] + r
        let s01 = p[0, 1]
        let s11 = p[1, 1] + r
        let det = s00 * s11 - s01 * s01
        guard det > 1e-12 else { return }
        let i00 = s11 / det
        let i01 = -s01 / det
        let i11 = s00 / det

        // C = P·Hᵀ (first two columns of P), K = C·S⁻¹
        let c00 = p[0, 0], c01 = p[0, 1]
        let c10 = p[1, 0], c11 = p[1, 1]
        let c20 = p[2, 0], c21 = p[2, 1]
        let k00 = c00 * i00 + c01 * i01, k01 = c00 * i01 + c01 * i11
        let k10 = c10 * i00 + c11 * i01, k11 = c10 * i01 + c11 * i11
        let k20 = c20 * i00 + c21 * i01, k21 = c20 * i01 + c21 * i11

        let nx = zx - x
        let ny = zy - y
        x += k00 * nx + k01 * ny
        y += k10 * nx + k11 * ny
        th = FusionMath.wrapTwoPi(th + k20 * nx + k21 * ny)

        // P ← P − K·(H·P), H·P is the first two rows of P; extract first so the in-place update does not corrupt it.
        let a0 = p[0, 0], a1 = p[0, 1], a2 = p[0, 2]
        let b0 = p[1, 0], b1 = p[1, 1], b2 = p[1, 2]
        p[0, 0] -= k00 * a0 + k01 * b0
        p[0, 1] -= k00 * a1 + k01 * b1
        p[0, 2] -= k00 * a2 + k01 * b2
        p[1, 0] -= k10 * a0 + k11 * b0
        p[1, 1] -= k10 * a1 + k11 * b1
        p[1, 2] -= k10 * a2 + k11 * b2
        p[2, 0] -= k20 * a0 + k21 * b0
        p[2, 1] -= k20 * a1 + k21 * b1
        p[2, 2] -= k20 * a2 + k21 * b2
        symmetrize()
        clampDiagonal()
    }

    /// Scalar heading observation update. H = [0,0,1].
    mutating func updateHeading(z: Double, r: Double) {
        guard z.isFinite else { return }
        let s = p[2, 2] + r
        guard s > 1e-12 else { return }
        let k0 = p[0, 2] / s
        let k1 = p[1, 2] / s
        let k2 = p[2, 2] / s
        let nu = FusionMath.wrapPi(z - th)
        x += k0 * nu
        y += k1 * nu
        th = FusionMath.wrapTwoPi(th + k2 * nu)

        let c0 = p[2, 0], c1 = p[2, 1], c2 = p[2, 2]
        p[0, 0] -= k0 * c0; p[0, 1] -= k0 * c1; p[0, 2] -= k0 * c2
        p[1, 0] -= k1 * c0; p[1, 1] -= k1 * c1; p[1, 2] -= k1 * c2
        p[2, 0] -= k2 * c0; p[2, 1] -= k2 * c1; p[2, 2] -= k2 * c2
        symmetrize()
        clampDiagonal()
    }

    // MARK: - Internals

    /// P += σ²·v⊗v
    private mutating func addOuter(_ sigma: Double, _ v0: Double, _ v1: Double, _ v2: Double) {
        let s2 = sigma * sigma
        guard s2 > 0 else { return }
        p[0, 0] += s2 * v0 * v0
        p[0, 1] += s2 * v0 * v1
        p[0, 2] += s2 * v0 * v2
        p[1, 0] += s2 * v1 * v0
        p[1, 1] += s2 * v1 * v1
        p[1, 2] += s2 * v1 * v2
        p[2, 0] += s2 * v2 * v0
        p[2, 1] += s2 * v2 * v1
        p[2, 2] += s2 * v2 * v2
    }

    private mutating func symmetrize() {
        let a = 0.5 * (p[0, 1] + p[1, 0]); p[0, 1] = a; p[1, 0] = a
        let b = 0.5 * (p[0, 2] + p[2, 0]); p[0, 2] = b; p[2, 0] = b
        let c = 0.5 * (p[1, 2] + p[2, 1]); p[1, 2] = c; p[2, 1] = c
    }

    /// Numerical error can push diagonal entries negative; clamp to a tiny positive value.
    private mutating func clampDiagonal() {
        let floorPos = 1e-6      // (1 mm)²
        let floorAng = 1e-8      // ≈ (0.006°)²
        if !(p[0, 0] > floorPos) { p[0, 0] = floorPos }
        if !(p[1, 1] > floorPos) { p[1, 1] = floorPos }
        if !(p[2, 2] > floorAng) { p[2, 2] = floorAng }
    }
}
