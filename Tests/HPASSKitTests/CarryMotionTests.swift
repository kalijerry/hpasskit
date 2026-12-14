import XCTest
@testable import HPASSKit

/// Carry-agnostic motion model: carry-mode classification, per-mode step length / heading, stride averaging while swinging, gravity columns, particle respawn by mode.
/// All with synthetic IMU (SyntheticCarryIMU.swift): after switching from texting → pocket / call / swinging, heading recovers and particles do not teleport.
final class CarryMotionTests: XCTestCase {

    // MARK: - Tools

    /// Field of a 60 m × 4 m corridor (in m), undulating in both x and y, no repeats within 30 m
    private static func fieldAt(_ p: Point2) -> (vertical: Double, horizontal: Double) {
        let x = p.x / 100, y = p.y / 100
        let bz = -42 + 6 * sin(0.9 * x) + 4 * sin(0.37 * x + 1) + 2 * sin(1.7 * x + 0.5) + 3 * sin(1.1 * y + 0.3 * x)
        let bh = 24 + 5 * sin(0.6 * x + 2) + 3 * sin(1.3 * x) + 2 * sin(0.9 * y - 0.2 * x)
        return (bz, bh)
    }

    private func corridorField() -> MagneticFieldMap {
        let w = 6000.0, h = 400.0, cell = 50.0
        let cols = Int(w / cell), rows = Int(h / cell)
        var cells = [MagneticFeature?](), sig = [MagneticFeature?]()
        for j in 0..<rows {
            for i in 0..<cols {
                let p = Point2((Double(i) + 0.5) * cell, (Double(j) + 0.5) * cell)
                let f = Self.fieldAt(p)
                cells.append(MagneticFeature(total: (f.vertical * f.vertical + f.horizontal * f.horizontal).squareRoot(),
                                             vertical: f.vertical, horizontal: f.horizontal))
                sig.append(MagneticFeature(total: 0.5, vertical: 0.5, horizontal: 0.5))
            }
        }
        return MagneticFieldMap(widthCm: w, heightCm: h, cellCm: cell, cells: cells, sigmas: sig)
    }

    private func corridorWalkable() -> WalkableMap {
        WalkableMap(crosses: [CrossSegment(code: "C", a: Point2(0, 200), b: Point2(6000, 200), lineWidth: 400)], widthCm: 6000, heightCm: 400)
    }

    private func simulate(_ script: CarryScript) -> (samples: [IMUSample], truth: [CarryTruth]) {
        var sim = CarrySim(script: script)
        sim.field = Self.fieldAt
        return sim.generate()
    }

    /// Walk along the corridor toward +x (map heading 90°)
    private func straightScript(durationS: Double, postures: [CarryScript.PostureSeg], pauses: [CarryScript.Pause] = []) -> CarryScript {
        CarryScript(durationS: durationS, headings: [.init(fromS: 0, headingDeg: 90)], postures: postures, pauses: pauses)
    }

    private static func angleDiffDeg(_ a: Double, _ b: Double) -> Double {
        FusionMath.degrees(FusionMath.wrapPi(a - b))
    }

    private static func circularStdDeg(_ degs: [Double]) -> Double {
        guard !degs.isEmpty else { return 0 }
        var s = 0.0, c = 0.0
        for d in degs { s += sin(FusionMath.radians(d)); c += cos(FusionMath.radians(d)) }
        let r = min(max((s * s + c * c).squareRoot() / Double(degs.count), 1e-12), 1)
        return FusionMath.degrees((-2 * log(r)).squareRoot())
    }

    private static func circularMeanDeg(_ degs: [Double]) -> Double {
        var s = 0.0, c = 0.0
        for d in degs { s += sin(FusionMath.radians(d)); c += cos(FusionMath.radians(d)) }
        return FusionMath.degrees(atan2(s, c))
    }

    /// Run the engine once, return every output with its truth
    private func runEngine(_ data: (samples: [IMUSample], truth: [CarryTruth]), motionOn: Bool,
                           configure: ((inout FusionConfig) -> Void)? = nil) -> (engine: FusionEngine, outs: [(FusionOutput, CarryTruth)]) {
        var cfg = FusionConfig()
        cfg.useMagneticHeading = false
        cfg.useCorridorConstraint = false
        cfg.motion.enabled = motionOn
        configure?(&cfg)
        let engine = FusionEngine(corridors: [], config: cfg)
        engine.setInitialPosition(data.truth[0].position, headingRad: data.truth[0].headingRad)
        var outs: [(FusionOutput, CarryTruth)] = []
        for (s, t) in zip(data.samples, data.truth) {
            if let o = engine.process(s) { outs.append((o, t)) }
        }
        return (engine, outs)
    }

    // MARK: - Synthesiser self-check (consistent conventions)

    /// Flat texting, turning left (heading increasing) → gyro gz > 0 (same as FusionTests' ω_up convention); at rest az ≈ +g and gravity columns = acceleration.
    func testSimulatorConventions() {
        var script = CarryScript(durationS: 8, headings: [.init(fromS: 0, headingDeg: 0), .init(fromS: 3, headingDeg: 90)],
                                 postures: [.init(fromS: 0, posture: .texting(tiltDeg: 0))], pauses: [.init(fromS: 0, toS: 2), .init(fromS: 5, toS: 8)])
        script.turnRampS = 2
        let d = simulate(script)
        let still = d.samples.filter { Double($0.tMs - CarrySim.t0) / 1000 < 1.5 }
        XCTAssertGreaterThan(still.count, 50)
        for s in still.prefix(20) {
            XCTAssertEqual(s.az, FusionMath.gravity, accuracy: 0.3)
            XCTAssertEqual(abs(s.ax) + abs(s.ay), 0, accuracy: 0.4)
            XCTAssertEqual(s.gravity!.z, FusionMath.gravity, accuracy: 1e-6)
        }
        let turning = d.samples.filter { let t = Double($0.tMs - CarrySim.t0) / 1000; return t > 3.2 && t < 4.8 }
        let gz = turning.map(\.gz).reduce(0, +) / Double(turning.count)
        XCTAssertEqual(gz, (Double.pi / 2) / 2, accuracy: 0.05, "a 90° left turn over 2 s should give gz of +0.785 rad/s")
        // The quaternion's "up" matches the gravity columns
        for s in d.samples.prefix(200) where s.attitude != nil {
            let u = FusionMath.upFromQuaternion(w: s.attitude!.w, x: s.attitude!.x, y: s.attitude!.y, z: s.attitude!.z)!
            let g = FusionVec3(s.gravity!.x, s.gravity!.y, s.gravity!.z).normalized
            XCTAssertLessThan(FusionMath.degrees(u.angle(to: g)), 0.5)
        }
        // The attitude filter keeps up with this turn from gyro integration alone (the synthesiser's gyro is consistent with its rotation)
        let (_, outs) = runEngine(d, motionOn: false)
        let last = outs.last!.0
        XCTAssertEqual(Self.angleDiffDeg(last.headingRad, FusionMath.radians(90)), 0, accuracy: 6)
    }

    /// While swinging, the hand's centripetal acceleration biases the "low-passed acceleration" up direction; gravity columns are unaffected and Bz error is clearly smaller.
    func testGravityColumnFixesVerticalFeatureWhileSwinging() {
        let d = simulate(straightScript(durationS: 14, postures: [.init(fromS: 0, posture: .swinging(armDeg: 15, wristYawDeg: 20))]))
        func bzError(useGravity: Bool) -> Double {
            let ex = MagneticFeatureExtractor()
            ex.useSampleGravity = useGravity
            var errs: [Double] = []
            for (s, t) in zip(d.samples, d.truth) {
                guard let f = ex.process(s) else { continue }
                if Double(s.tMs - CarrySim.t0) / 1000 > 3 { errs.append(abs(f.vertical - Self.fieldAt(t.position).vertical)) }
            }
            let sorted = errs.sorted()
            return sorted[sorted.count / 2]
        }
        let lpf = bzError(useGravity: false), grav = bzError(useGravity: true)
        XCTAssertLessThan(grav, 1.5, "gravity columns as up: median Bz error \(grav) µT")
        XCTAssertLessThan(grav, lpf * 0.5, "acceleration low-pass \(lpf) µT vs gravity columns \(grav) µT")
        // Old data (no gravity columns): acceleration low-pass as before, no crash
        var v3 = straightScript(durationS: 4, postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40))])
        v3.v4 = false
        let old = simulate(v3)
        XCTAssertNil(old.samples[10].gravity)
        let ex = MagneticFeatureExtractor()
        var f: MagneticFeature?
        for s in old.samples { f = ex.process(s) ?? f }
        XCTAssertNotNil(f)
        XCTAssertFalse(ex.upIsExternal)
    }

    // MARK: - IMUSample: format v4 columns

    func testIMUSampleCSVParsesV3AndV4() {
        let v3 = "1700000000000,0.1,0.2,9.8,0,0,0,20,0,-40,2,1,0,0,0,-1".split(separator: ",")
        let a = IMUSample.fromCSV(v3)!
        XCTAssertNil(a.gravity, "v3 quaternions are placeholders and not read; no gravity columns")
        XCTAssertNil(a.attitude)
        XCTAssertEqual(a.az, 9.8)
        let v4 = "1700000000000,0.1,0.2,9.8,0,0,0,20,0,-40,2,0.7071068,0.7071068,0,0,-1,0,0,9.80".split(separator: ",")
        let b = IMUSample.fromCSV(v4)!
        XCTAssertEqual(b.gravity!.z, 9.80, accuracy: 1e-9)
        XCTAssertEqual(b.attitude!.w, 0.7071068, accuracy: 1e-6)
        XCTAssertEqual(b.upFromSample!.z, 1, accuracy: 1e-6)
        // All-zero gravity columns (unavailable at the time) → nil; absurd quaternion norm → nil
        let bad = "1700000000000,0.1,0.2,9.8,0,0,0,20,0,-40,2,3,0,0,0,-1,0,0,0".split(separator: ",")
        let c = IMUSample.fromCSV(bad)!
        XCTAssertNil(c.gravity)
        XCTAssertNil(c.attitude)
        XCTAssertNil(IMUSample.fromCSV("x,1".split(separator: ",")))
        // Quaternion → up: after rotating the device +90° about x (device → world), device +y points to world z, so world z is +y in the device frame
        let s2 = 0.5.squareRoot()
        let u = FusionMath.upFromQuaternion(w: s2, x: s2, y: 0, z: 0)!
        XCTAssertEqual(u.y, 1, accuracy: 1e-9)
        XCTAssertEqual(u.z, 0, accuracy: 1e-9)
    }

    func testSurveySessionLoaderReadsV4Columns() throws {
        let dir = FileManager.default.temporaryDirectory.appendingPathComponent("hpass-v4-\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        defer { try? FileManager.default.removeItem(at: dir) }
        let header = "t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,mag_acc,qw,qx,qy,qz,heading_deg,gvx,gvy,gvz\n"
        var imu = header
        for i in 0..<5 { imu += "\(1700000000000 + i * 20),0,0,9.81,0,0,0,20,0,-40,2,1,0,0,0,-1,0,0,9.81\n" }
        try imu.write(to: dir.appendingPathComponent("imu.csv"), atomically: true, encoding: .utf8)
        try "t_ms,x_m,y_m,z_m,qx,qy,qz,qw,tracking,limited_reason\n".write(to: dir.appendingPathComponent("arkit_pose.csv"), atomically: true, encoding: .utf8)
        let s = try SurveySessionLoader.load(dir, requireAnchors: false)
        XCTAssertEqual(s.imu.count, 5)
        XCTAssertEqual(s.imu[0].gravity!.z, 9.81, accuracy: 1e-9)
        XCTAssertEqual(s.imu[0].attitude!.w, 1, accuracy: 1e-9)
    }

    // MARK: - Carry-mode classification

    private func classify(_ posture: CarryPosture, proximity: Bool? = nil, stepHz: Double = 2.0,
                          after prior: CarryPosture? = nil) -> (modes: [CarryMode], state: CarryState) {
        // prior: hold like this for 6 s, then switch to posture (upright only comes from handheld); count verdicts from 6 s after the switch
        let off = prior == nil ? 0.0 : 6.0
        var postures: [CarryScript.PostureSeg] = [.init(fromS: off, posture: posture)]
        if let pr = prior { postures.insert(.init(fromS: 0, posture: pr), at: 0) }
        var script = straightScript(durationS: 12 + off, postures: postures)
        script.stepHz = stepHz
        script.speedMS = 0.65 * stepHz
        let d = simulate(script)
        let c = CarryModeClassifier()
        c.proximityNear = proximity
        var modes: [CarryMode] = []
        var last = c.state
        for s in d.samples {
            last = c.process(s)
            if Double(s.tMs - CarrySim.t0) / 1000 > 6 + off { modes.append(last.mode) }
        }
        return (modes, last)
    }

    private func share(_ modes: [CarryMode], _ m: CarryMode) -> Double {
        Double(modes.filter { $0 == m }.count) / Double(max(modes.count, 1))
    }

    func testClassifierRecognisesEachPosture() {
        let cases: [(CarryPosture, CarryMode)] = [
            (.texting(tiltDeg: 40), .texting), (.texting(tiltDeg: 10), .texting),
            (.upright(backDeg: 15), .upright),
            (.calling(tiltDeg: 40, rightEar: true, headTurnDeg: 15), .calling),
            (.pocket(yawDeg: 35, thighDeg: 25), .pocket),
            (.swinging(armDeg: 15, wristYawDeg: 20), .swinging),
            (.bag(yawDeg: 60, swayDeg: 15), .bag),
        ]
        for (p, expected) in cases {
            // Upright only comes from handheld (upright from the start with low gyro is treated as bag)
            let r = expected == .upright ? classify(p, after: .texting(tiltDeg: 40)) : classify(p)
            XCTAssertGreaterThanOrEqual(share(r.modes, expected), 0.8,
                                        "\(p) → \(expected): got \(Dictionary(grouping: r.modes, by: { $0 }).mapValues(\.count)), features \(r.state.features)")
        }
        // Upright from the start with little shaking (bag / chest pocket): δ unknown, must not get the tight upright prior (review: a 1.5 Hz bag was 100% classified upright)
        for hz in [1.5, 2.0] {
            XCTAssertEqual(share(classify(.upright(backDeg: 15), stepHz: hz).modes, .upright), 0, "\(hz) Hz")
            XCTAssertEqual(share(classify(.bag(yawDeg: 60, swayDeg: 15), stepHz: hz).modes, .upright), 0, "\(hz) Hz")
        }
        // Proximity sensor says covered: any vertical phone counts as a call (upright and call have opposite δ priors; prefer call)
        let near = classify(.upright(backDeg: 15), proximity: true, after: .texting(tiltDeg: 40))
        XCTAssertGreaterThanOrEqual(share(near.modes, .calling), 0.8)
        // Proximity sensor says uncovered: a near-vertical phone tilted back counts as upright
        let far = classify(.calling(tiltDeg: 40, rightEar: true, headTurnDeg: 15), proximity: false)
        XCTAssertEqual(share(far.modes, .calling), 0)
    }

    /// Standing still → still, but the "carry pose" is kept (standing a while with it in a pocket does not become unknown)
    func testClassifierStillKeepsActiveMode() {
        let d = simulate(straightScript(durationS: 16, postures: [.init(fromS: 0, posture: .pocket(yawDeg: 35, thighDeg: 25))],
                                        pauses: [.init(fromS: 8, toS: 16)]))
        let c = CarryModeClassifier()
        var sawStill = false
        var st = c.state
        for s in d.samples {
            st = c.process(s)
            let t = Double(s.tMs - CarrySim.t0) / 1000
            if t > 12 {
                XCTAssertEqual(st.mode, .still, "t=\(t)")
                sawStill = true
            }
        }
        XCTAssertTrue(sawStill)
        XCTAssertEqual(st.activeMode, .pocket)
    }

    /// Texting → pocket: the transition triggers a "handled" event, pocket is detected within seconds; mode changes over the run are limited (hysteresis works)
    func testClassifierDetectsSwitchAndHandledEvent() {
        let switchAt = 10.0
        let d = simulate(straightScript(durationS: 24, postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40)),
                                                                   .init(fromS: switchAt, posture: .pocket(yawDeg: 35, thighDeg: 25))]))
        let c = CarryModeClassifier()
        var handledAt: [Double] = []
        var pocketAt: Double?
        var changes = 0
        var prev: CarryMode = .unknown
        for s in d.samples {
            let st = c.process(s)
            let t = Double(s.tMs - CarrySim.t0) / 1000
            if st.handled { handledAt.append(t) }
            if pocketAt == nil, st.mode == .pocket { pocketAt = t }
            if st.mode != prev, st.mode.isCarryPosture, prev.isCarryPosture { changes += 1 }
            if st.mode.isCarryPosture { prev = st.mode }
        }
        XCTAssertFalse(handledAt.isEmpty, "the switch should trigger a handled event")
        XCTAssertTrue(handledAt.allSatisfy { $0 >= switchAt - 0.3 && $0 <= switchAt + 2.5 }, "event times \(handledAt)")
        XCTAssertNotNil(pocketAt)
        XCTAssertLessThan(pocketAt ?? .infinity, switchAt + 6, "pocket should be detected within 6 s of the switch: \(pocketAt ?? -1)")
        XCTAssertLessThanOrEqual(changes, 2, "carry pose flipped back and forth \(changes) times")
    }

    /// Steady pocket / swinging walks must not trigger "handled": sweep cadence 1.4–2.2 Hz and thigh / arm swing 15–40°;
    /// after the mode is first detected (> 5 s) not a single event is allowed (review: at a slow 1.5 Hz walk it false-fired every 2 s, respawning over the full circle and suppressing lost verdicts)
    func testNoHandledEventsInSteadyCarryAcrossCadences() {
        var bad: [String] = []
        for hz in [1.4, 1.5, 1.6, 1.8, 2.0, 2.2] {
            for amp in [15.0, 25.0, 35.0, 40.0] {
                for posture in [CarryPosture.pocket(yawDeg: 35, thighDeg: amp), .swinging(armDeg: amp, wristYawDeg: 20)] {
                    var script = straightScript(durationS: 30, postures: [.init(fromS: 0, posture: posture)])
                    script.stepHz = hz
                    script.speedMS = 0.65 * hz
                    let d = simulate(script)
                    let c = CarryModeClassifier()
                    var n = 0
                    for s in d.samples where c.process(s).handled && Double(s.tMs - CarrySim.t0) / 1000 > 5 { n += 1 }
                    if n > 0 { bad.append("\(posture) @\(hz) Hz: \(n)") }
                }
            }
        }
        XCTAssertTrue(bad.isEmpty, "steady carry falsely reported handling: \(bad)")
    }

    /// HoldClassifier's public API is unchanged: at rest it maps by tilt (original behaviour), while walking it maps the carry mode
    func testHoldClassifierShellMapsCarryModes() {
        let d = simulate(straightScript(durationS: 10, postures: [.init(fromS: 0, posture: .pocket(yawDeg: 35, thighDeg: 25))]))
        let h = HoldClassifier()
        var p: HoldPosture = .unknown
        for s in d.samples { p = h.process(s) }
        XCTAssertEqual(p, .pocket)
        XCTAssertEqual(h.carryMode, .pocket)
        XCTAssertFalse(p.suitsCamera)
        XCTAssertEqual(HoldPosture(carry: .texting, tiltDeg: 10), .flat)
        XCTAssertEqual(HoldPosture(carry: .texting, tiltDeg: 45), .reading)
        XCTAssertEqual(HoldPosture(carry: .still, tiltDeg: 90), .upright)
        XCTAssertEqual(HoldPosture(carry: .still, tiltDeg: 160), .other)
        XCTAssertEqual(HoldPosture(carry: .calling, tiltDeg: 90), .calling)
        h.reset()
        XCTAssertEqual(h.carryMode, .unknown)
    }

    // MARK: - Step counting

    /// Adaptive step counting: millisecond timestamp jitter (19/20/21 ms) does not change the count; after a slow walk (1.0 s/step) a normal cadence (0.55 s/step) counts every step
    /// (review: the σ window was repeatedly cleared when resized by each sample's dt; with the cadence lock's step period stuck at 1.1 s it only ever counted half)
    func testAdaptiveStepDetectorJitterAndCadenceChange() {
        /// Generate a_dyn from a sequence of step periods (one sine period per step, amplitude 3 m/s²), return (samples, true step count)
        func run(periods: [Double], jitter: Bool) -> (steps: Int, truth: Int) {
            let det = FusionStepDetector()
            det.adaptive = true
            var t = 0.0, tMs: Int64 = 0, lastMs: Int64 = 0, steps = 0, k = 0
            var bounds: [Double] = []
            var acc = 0.0
            for p in periods { acc += p; bounds.append(acc) }
            while t < acc {
                let i = bounds.firstIndex { t < $0 } ?? bounds.count - 1
                let start = i == 0 ? 0 : bounds[i - 1]
                let ph = (t - start) / periods[i]
                let d = -3 * sin(2 * Double.pi * ph)
                let s = IMUSample(tMs: tMs, ax: 0, ay: 0, az: FusionMath.gravity + d, gx: 0, gy: 0, gz: 0, mx: 20, my: 0, mz: -40)
                let dt = k == 0 ? 0.02 : Double(tMs - lastMs) / 1000
                if det.update(sample: s, dt: dt, minStepIntervalMs: 250, maxStepLengthM: 1.0) != nil { steps += 1 }
                lastMs = tMs
                let step: Int64 = jitter ? [19, 20, 21, 20, 21, 19][k % 6] : 20
                tMs += step; t = Double(tMs) / 1000; k += 1
            }
            return (steps, periods.count)
        }
        let even = run(periods: Array(repeating: 0.55, count: 40), jitter: false)
        let jit = run(periods: Array(repeating: 0.55, count: 40), jitter: true)
        XCTAssertEqual(Double(jit.steps), Double(even.steps), accuracy: 1, "jitter: \(jit) vs \(even)")
        XCTAssertEqual(Double(jit.steps), 40, accuracy: 2)
        let mixed = run(periods: Array(repeating: 1.0, count: 8) + Array(repeating: 0.55, count: 30), jitter: true)
        XCTAssertEqual(Double(mixed.steps), Double(mixed.truth), accuracy: 2, "slow then normal cadence: \(mixed)")
        let slowStart = run(periods: [1.2] + Array(repeating: 0.55, count: 30), jitter: false)
        XCTAssertEqual(Double(slowStart.steps), Double(slowStart.truth), accuracy: 2, "slow start: \(slowStart)")
    }

    /// Adaptive threshold + cadence lock: a large (pocket) signal has a 1.5 m/s² heel sub-peak after each step; a fixed threshold double-counts, adaptive does not;
    /// for a small (texting) signal both agree
    func testAdaptiveStepDetectorRejectsSecondaryPeaks() {
        /// One 0.7 s step period: big valley → main peak → small valley → flat → heel sub-peak (zero mean so the slow low-pass keeps the amplitude; the fast low-pass flattens narrow peaks somewhat)
        func cycle(main: Double, bump: Double) -> [Double] {
            var v: [Double] = []
            for k in 0..<35 {
                let t = Double(k) * 0.02
                var d = 0.0
                if t < 0.15 { d = -0.8 * main * sin(Double.pi * t / 0.15) }
                else if t < 0.30 { d = main * sin(Double.pi * (t - 0.15) / 0.15) }
                else if t < 0.40 { d = -0.4 * main * sin(Double.pi * (t - 0.30) / 0.10) }
                else if t >= 0.50 { d = bump * sin(Double.pi * (t - 0.50) / 0.20) }
                v.append(d)
            }
            let mean = v.reduce(0, +) / Double(v.count)
            return v.map { $0 - mean }
        }
        func count(main: Double, bump: Double, adaptive: Bool) -> (steps: Int, truth: Int) {
            let det = FusionStepDetector()
            det.adaptive = adaptive
            let c = cycle(main: main, bump: bump)
            var steps = 0
            let cycles = 30
            for i in 0..<(cycles * c.count) {
                let s = IMUSample(tMs: Int64(i * 20), ax: 0, ay: 0, az: FusionMath.gravity + c[i % c.count], gx: 0, gy: 0, gz: 0, mx: 20, my: 0, mz: -40)
                if det.update(sample: s, dt: 0.02, minStepIntervalMs: 250, maxStepLengthM: 1.0) != nil { steps += 1 }
            }
            return (steps, cycles)
        }
        let legacyBig = count(main: 4.5, bump: 1.8, adaptive: false)
        let adaptiveBig = count(main: 4.5, bump: 1.8, adaptive: true)
        XCTAssertGreaterThan(Double(legacyBig.steps), Double(legacyBig.truth) * 1.5, "fixed threshold should over-count: \(legacyBig)")
        XCTAssertEqual(Double(adaptiveBig.steps), Double(adaptiveBig.truth), accuracy: 2, "adaptive: \(adaptiveBig)")
        let legacySmall = count(main: 1.8, bump: 0, adaptive: false)
        let adaptiveSmall = count(main: 1.8, bump: 0, adaptive: true)
        XCTAssertEqual(legacySmall.steps, adaptiveSmall.steps)
        XCTAssertEqual(Double(legacySmall.steps), Double(legacySmall.truth), accuracy: 2)
        // When off, defaults are as before
        XCTAssertFalse(FusionStepDetector().adaptive)
        XCTAssertEqual(FusionStepDetector().weinbergK, 0.45)
        XCTAssertEqual(StepDetectorTuning().peakMin, 0.7)
    }

    /// Adaptive threshold floor 0.7: step peaks of a slow flat-texting walk on iPhone are small (≈ 0.85 m/s² after filtering here, below the old floor of 1.0); adaptive must not miss a step,
    /// the fixed 1.0 threshold misses them; hand jitter while standing still (a_dyn peak ≈ 0.55, measured P90 0.64) counts as no step for either
    func testAdaptiveStepFloorCountsLowAmplitudeWalking() {
        func cycle(main: Double) -> [Double] {
            var v: [Double] = []
            for k in 0..<45 {   // 0.9 s per step (slow walk)
                let t = Double(k) * 0.02
                var d = 0.0
                if t < 0.2 { d = -0.8 * main * sin(Double.pi * t / 0.2) }
                else if t < 0.4 { d = main * sin(Double.pi * (t - 0.2) / 0.2) }
                v.append(d)
            }
            let mean = v.reduce(0, +) / Double(v.count)
            return v.map { $0 - mean }
        }
        func count(_ signal: (Int) -> Double, samples: Int, adaptive: Bool) -> (steps: Int, maxDyn: Double) {
            let det = FusionStepDetector()
            det.adaptive = adaptive
            var steps = 0, maxDyn = 0.0
            for i in 0..<samples {
                let s = IMUSample(tMs: Int64(i * 20), ax: 0, ay: 0, az: FusionMath.gravity + signal(i), gx: 0, gy: 0, gz: 0, mx: 20, my: 0, mz: -40)
                if det.update(sample: s, dt: 0.02, minStepIntervalMs: 250, maxStepLengthM: 1.0) != nil { steps += 1 }
                if i > 150 { maxDyn = max(maxDyn, det.lastDyn) }
            }
            return (steps, maxDyn)
        }
        let c = cycle(main: 1.15)
        let cycles = 30
        let walkA = count({ c[$0 % c.count] }, samples: cycles * c.count, adaptive: true)
        let walkL = count({ c[$0 % c.count] }, samples: cycles * c.count, adaptive: false)
        XCTAssertLessThan(walkA.maxDyn, 1.0, "step peaks should be below the old floor: \(walkA)")
        XCTAssertGreaterThan(walkA.maxDyn, 0.7, "step peaks should be above the new floor: \(walkA)")
        XCTAssertEqual(Double(walkA.steps), Double(cycles), accuracy: 2, "adaptive small steps: \(walkA)")
        XCTAssertLessThan(walkL.steps, cycles / 3, "fixed threshold misses small steps: \(walkL)")
        // Hand jitter: a few 1–4 Hz sines summed, peak ≈ 0.5
        let still: (Int) -> Double = { i in
            let t = Double(i) * 0.02
            return 0.22 * sin(2 * Double.pi * 1.3 * t + 0.4) + 0.18 * sin(2 * Double.pi * 2.1 * t + 1.9) + 0.1 * sin(2 * Double.pi * 3.7 * t + 0.7)
        }
        let stillA = count(still, samples: 1500, adaptive: true)
        XCTAssertLessThan(stillA.maxDyn, 0.7, "\(stillA)")
        XCTAssertEqual(stillA.steps, 0, "hand jitter while standing is not a step: \(stillA)")
    }

    /// The per-mode K table takes over step length, with online calibration write-back and persistence restore; K unchanged when off
    func testPerModeStepLengthAndOnlineCalibration() {
        let d = simulate(straightScript(durationS: 12, postures: [.init(fromS: 0, posture: .pocket(yawDeg: 35, thighDeg: 25))]))
        var table = CarryMotionTable.placeholder
        var pocket = table[.pocket]
        pocket.stepLengthK = 0.37
        table[.pocket] = pocket
        let (engine, outs) = runEngine(d, motionOn: true) { $0.motion.table = table }
        XCTAssertEqual(engine.activeCarryMode, .pocket)
        XCTAssertEqual(engine.effectiveStepLengthK, 0.37, accuracy: 1e-9)
        XCTAssertEqual(outs.last!.0.carryMode, .pocket)
        // With the default K 0.45 the engine's steps are longer
        let (legacy, outsL) = runEngine(d, motionOn: false)
        XCTAssertEqual(legacy.effectiveStepLengthK, 0.45, accuracy: 1e-9)
        XCTAssertEqual(outsL.last!.0.carryMode, .unknown)
        XCTAssertEqual(outsL.last!.0.stepLengthM / outs.last!.0.stepLengthM, 0.45 / 0.37, accuracy: 0.15)
        // Online calibration: the particle filter says median step-scale ratio 1.2 → absorb half → K × 1.1
        var learned: (CarryMode, Double)?
        engine.onStepScaleLearned = { learned = ($0, $1) }
        let applied = engine.applyLearnedStepScale(1.2, for: .pocket)
        XCTAssertEqual(applied, 1.1, accuracy: 1e-9)
        XCTAssertEqual(engine.effectiveStepLengthK, 0.37 * 1.1, accuracy: 1e-9)
        XCTAssertEqual(learned?.0, .pocket)
        XCTAssertEqual(learned?.1 ?? 0, 1.1, accuracy: 1e-9)
        // Absurd ratios are not absorbed; clamped
        XCTAssertEqual(engine.applyLearnedStepScale(3, for: .pocket), 1)
        for _ in 0..<20 { _ = engine.applyLearnedStepScale(1.9, for: .pocket) }
        XCTAssertEqual(engine.learnedStepScales[.pocket]!, 1.7, accuracy: 1e-9)
        // Restore from persistence
        engine.setLearnedStepScales([.pocket: 0.9, .texting: 5])
        XCTAssertEqual(engine.learnedStepScales[.pocket], 0.9)
        XCTAssertNil(engine.learnedStepScales[.texting])
        XCTAssertEqual(engine.effectiveStepLengthK, 0.37 * 0.9, accuracy: 1e-9)
        // No absorption when off
        XCTAssertEqual(legacy.applyLearnedStepScale(1.2, for: .pocket), 1)
    }

    // MARK: - Engine heading geometry

    /// Texting → upright: both modes' forward axis is the walking direction; the axis switch is compensated geometrically, engine heading ≈ walking heading throughout, no respawn needed
    func testTextingToUprightKeepsWalkingHeading() {
        let d = simulate(straightScript(durationS: 24, postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40)),
                                                                   .init(fromS: 10, posture: .upright(backDeg: 15))]))
        for motionOn in [false, true] {
            let (engine, outs) = runEngine(d, motionOn: motionOn)
            var maxErr = 0.0
            for (o, t) in outs {
                let tt = Double(o.tMs - CarrySim.t0) / 1000
                guard tt > 2, tt < 10 || tt > 12 else { continue }
                maxErr = max(maxErr, abs(Self.angleDiffDeg(o.headingRad, t.headingRad)))
            }
            XCTAssertLessThan(maxErr, 8, "motion=\(motionOn): max texting→upright heading error \(maxErr)°")
            if motionOn {
                XCTAssertEqual(engine.activeCarryMode, .upright)
                let kinds = engine.carryEvents.map(\.kind)
                XCTAssertTrue(kinds.contains(.changed), "expected a texting→upright change event: \(kinds)")
                let ev = engine.carryEvents.first { $0.kind == .changed }!
                XCTAssertEqual(ev.from, .texting); XCTAssertEqual(ev.to, .upright)
                // Raised slowly (no "handled" event): δ unchanged (the engine forward axis switches geometrically), only parameters switch and the bias is kept
                XCTAssertTrue(ev.keepBias)
                XCTAssertEqual(ev.lostSuppressCm, 0)
            }
        }
    }

    /// Pocket: engine heading = forward-axis bearing, a constant angle δ (≈ 35° here) from the walking heading, not drifting with the thigh swing
    func testPocketHeadingOffsetIsConstant() {
        let d = simulate(straightScript(durationS: 20, postures: [.init(fromS: 0, posture: .pocket(yawDeg: 35, thighDeg: 25))]))
        let (_, outs) = runEngine(d, motionOn: true)
        // The start heading is the user-given walking direction, so δ is absorbed into the initial value at first; this measures "stability": small circular std of the offset
        let offs = outs.filter { Double($0.0.tMs - CarrySim.t0) / 1000 > 3 }.map { Self.angleDiffDeg($0.0.headingRad, $0.1.headingRad) }
        XCTAssertLessThan(Self.circularStdDeg(offs), 6, "in a pocket the engine heading should be a constant offset from the walking direction, circular std \(Self.circularStdDeg(offs))°")
    }

    /// Call geometry: with the phone near vertical (tilted back 25°) the forward axis −z points sideways, so after the switch the engine heading is off ≈ ±90°;
    /// tilted back 45° the forward axis switches back to +y pointing backward, off ≈ 180°. Hence the call prior has three peaks at ±90° / 180° (see CarryMotionTable).
    func testCallingHeadingGeometry() {
        for (tilt, expectedAbs) in [(25.0, 90.0), (45.0, 180.0)] {
            let d = simulate(straightScript(durationS: 20, postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40)),
                                                                       .init(fromS: 8, posture: .calling(tiltDeg: tilt, rightEar: true, headTurnDeg: 0))]))
            let (_, outs) = runEngine(d, motionOn: true)
            let offs = outs.filter { Double($0.0.tMs - CarrySim.t0) / 1000 > 11 }.map { Self.angleDiffDeg($0.0.headingRad, $0.1.headingRad) }
            let mean = abs(Self.circularMeanDeg(offs))
            XCTAssertEqual(mean, expectedAbs, accuracy: 12, "tilted back \(tilt)°: engine heading error during a call \(mean)°")
            XCTAssertLessThan(Self.circularStdDeg(offs), 8)
        }
        XCTAssertEqual(CarryMotionTable.placeholder[.calling].headingCentersDeg, [90, -90, 180])
    }

    /// Swinging: wrist yaw ±20° with the stride; heading sampled at step events jitters a lot; circular averaging over one stride makes it much smaller
    func testSwingingStrideAverageReducesHeadingJitter() {
        let d = simulate(straightScript(durationS: 24, postures: [.init(fromS: 0, posture: .swinging(armDeg: 15, wristYawDeg: 20))]))
        func jitter(average: Bool) -> (std: Double, steps: Int, engine: FusionEngine) {
            let (engine, outs) = runEngine(d, motionOn: true) { $0.motion.strideAverageHeading = average }
            let offs = outs.filter { Double($0.0.tMs - CarrySim.t0) / 1000 > 4 }.map { Self.angleDiffDeg($0.0.headingRad, $0.1.headingRad) }
            return (Self.circularStdDeg(offs), outs.last!.0.stepCount, engine)
        }
        let inst = jitter(average: false), avg = jitter(average: true)
        XCTAssertEqual(avg.engine.activeCarryMode, .swinging)
        XCTAssertGreaterThan(inst.std, 8, "instant heading should jitter clearly: \(inst.std)°")
        XCTAssertLessThan(avg.std, inst.std * 0.5, "stride average \(avg.std)° vs instant \(inst.std)°")
        XCTAssertLessThan(avg.std, 6)
        // 24 s × 2 Hz = 48 steps; swinging acceleration is messier, allow ±25%
        XCTAssertEqual(Double(avg.steps), 46, accuracy: 12, "swinging step count \(avg.steps)")
    }

    /// Default config: motion off, classifier not running, output carryMode = unknown, K unchanged, no events
    func testMotionPathDisabledByDefault() {
        XCTAssertFalse(FusionConfig().motion.enabled)
        XCTAssertFalse(MagneticConfig().carryModeAdaptive)
        XCTAssertFalse(MagneticConfig.tracking(odometry: .pdr).carryModeAdaptive)
        let d = simulate(straightScript(durationS: 8, postures: [.init(fromS: 0, posture: .pocket(yawDeg: 35, thighDeg: 25))]))
        let (engine, outs) = runEngine(d, motionOn: false)
        XCTAssertEqual(engine.carryMode, .unknown)
        XCTAssertTrue(engine.carryEvents.isEmpty)
        XCTAssertTrue(outs.allSatisfy { $0.0.carryMode == .unknown })
        XCTAssertEqual(engine.effectiveStepLengthK, 0.45)
        // Externally given mode (the App's own classifier)
        var cfg = FusionConfig(); cfg.motion.enabled = true; cfg.motion.internalClassifier = false
        let ext = FusionEngine(corridors: [], config: cfg)
        ext.setInitialPosition(.zero, headingRad: 0)
        ext.setCarryMode(.texting)
        _ = ext.process(d.samples[0])
        XCTAssertEqual(ext.activeCarryMode, .texting)
        XCTAssertEqual(ext.carryEvents.last?.kind, .initial)
        ext.setCarryMode(.pocket)
        _ = ext.process(d.samples[1])
        XCTAssertEqual(ext.carryEvents.last?.kind, .changed)
        XCTAssertNil(ext.carryEvents.last?.headingSpreadDeg, "pocket: full circle")
        ext.setCarryMode(.still)
        _ = ext.process(d.samples[2])
        XCTAssertEqual(ext.activeCarryMode, .pocket, "still does not change the carry pose")
        XCTAssertEqual(ext.carryMode, .still)
    }

    // MARK: - Particle filter: respawn

    /// carryModeChanged: no particle position moves and the estimate is unchanged; heading bias spread out (full circle / bimodal / keep existing bias); step-scale ratio spread;
    /// then no lost verdict for suppressLostCm of walking
    func testCarryModeChangedRespreadsWithoutMovingParticles() {
        var cfg = MagneticConfig.tracking(odometry: .pdr)
        cfg.carryModeAdaptive = true
        let loc = MagneticLocalizer(field: corridorField(), walkable: corridorWalkable(), config: cfg, seed: 3)
        loc.reset(start: Point2(300, 200), spreadCm: TrackingProfile.startSpreadCm)
        let before = loc.estimate(), spreadBefore = loc.weightedSpread()
        XCTAssertLessThan(spreadBefore.headingSpreadDeg, 15)
        loc.carryModeChanged(spreadDeg: nil, suppressLostCm: 1500)
        let after = loc.estimate(), spreadAfter = loc.weightedSpread()
        XCTAssertEqual(after.position.x, before.position.x, accuracy: 1e-9)
        XCTAssertEqual(after.position.y, before.position.y, accuracy: 1e-9)
        XCTAssertEqual(after.uncertaintyCm, before.uncertaintyCm, accuracy: 1e-9)
        XCTAssertGreaterThan(spreadAfter.headingSpreadDeg, 80, "heading spread should be large after a uniform full circle")
        XCTAssertTrue(loc.lostSuppressed)
        XCTAssertEqual(loc.respreadCount, 1)
        // Bimodal ±90°: bias concentrated near ±90°
        loc.carryModeChanged(spreadDeg: 10, centersDeg: [90, -90], suppressLostCm: 0)
        let biases = loc.headingBiasesForTesting().map { FusionMath.degrees($0) }
        let nearPlus = biases.filter { abs(Self.angleDiffDeg(FusionMath.radians($0), FusionMath.radians(90))) < 30 }.count
        let nearMinus = biases.filter { abs(Self.angleDiffDeg(FusionMath.radians($0), FusionMath.radians(-90))) < 30 }.count
        XCTAssertGreaterThan(nearPlus, biases.count / 3)
        XCTAssertGreaterThan(nearMinus, biases.count / 3)
        XCTAssertGreaterThan(nearPlus + nearMinus, biases.count * 9 / 10)
        // Keeping the existing bias only spreads nearby: centres still at ±90°
        loc.carryModeChanged(spreadDeg: 5, keepBias: true, suppressLostCm: 0)
        let kept = loc.headingBiasesForTesting().map { FusionMath.degrees($0) }
        XCTAssertGreaterThan(kept.filter { abs(abs(Self.angleDiffDeg(FusionMath.radians($0), 0)) - 90) < 25 }.count, kept.count * 9 / 10)
        // The protection period is used up by walking (new localizer: the 1500 cm protection above is not used up yet)
        let l2 = MagneticLocalizer(field: corridorField(), walkable: corridorWalkable(), config: cfg, seed: 3)
        l2.reset(start: Point2(300, 200), spreadCm: TrackingProfile.startSpreadCm)
        l2.carryModeChanged(spreadDeg: 10, suppressLostCm: 300)
        XCTAssertTrue(l2.lostSuppressed)
        for _ in 0..<7 { l2.step(delta: Point2(50, 0), feature: nil) }
        XCTAssertFalse(l2.lostSuppressed)
    }

    /// setCarryMode / apply: nothing when off; the first notice only switches parameters; respawn only on a later mode change; visual odometry ignores it; must be notified again after reset
    func testSetCarryModeAndApplyFollowConfig() {
        let off = MagneticLocalizer(field: corridorField(), config: .tracking(odometry: .pdr), seed: 1)
        off.reset(start: Point2(300, 200), spreadCm: 50)
        XCTAssertFalse(off.setCarryMode(.pocket))
        XCTAssertEqual(off.carryMode, .unknown)
        XCTAssertEqual(off.respreadCount, 0)
        let w0 = off.config.featureWeights
        XCTAssertEqual(w0.0, 0.5); XCTAssertEqual(w0.1, 1.0)

        var cfg = MagneticConfig.tracking(odometry: .pdr)
        cfg.carryModeAdaptive = true
        let loc = MagneticLocalizer(field: corridorField(), config: cfg, seed: 1)
        loc.reset(start: Point2(300, 200), spreadCm: 50)
        XCTAssertFalse(loc.setCarryMode(.pocket), "no respawn on the first notice")
        XCTAssertEqual(loc.carryMode, .pocket)
        XCTAssertEqual(loc.config.featureWeights.0, 0.6)
        XCTAssertEqual(loc.config.observationSigmaFloorUT, 5)
        XCTAssertEqual(loc.config.headingBiasWalkDegPerM, 4)
        XCTAssertFalse(loc.setCarryMode(.still), "still is not a carry pose")
        XCTAssertFalse(loc.setCarryMode(.pocket), "no respawn for the same mode")
        XCTAssertTrue(loc.setCarryMode(.texting))
        XCTAssertEqual(loc.respreadCount, 1)
        XCTAssertEqual(loc.config.featureWeights.0, 0.5)
        XCTAssertTrue(loc.lostSuppressed)
        // Events
        let p = CarryMotionTable.placeholder[.swinging]
        let ev = CarryMotionEvent(tMs: 0, kind: .changed, from: .texting, to: .swinging, headingSpreadDeg: p.headingSpreadDeg,
                                  headingCentersDeg: p.headingCentersDeg, keepBias: false, initialScaleSigma: p.initialScaleSigma,
                                  lostSuppressCm: p.lostSuppressCm)
        XCTAssertTrue(loc.apply(ev))
        XCTAssertEqual(loc.carryMode, .swinging)
        XCTAssertEqual(loc.config.featureWeights.0, 1.0)
        XCTAssertEqual(loc.respreadCount, 2)
        let initial = CarryMotionEvent(tMs: 0, kind: .initial, from: .unknown, to: .pocket, headingSpreadDeg: nil, headingCentersDeg: [0],
                                       keepBias: false, initialScaleSigma: 0.1, lostSuppressCm: 0)
        XCTAssertFalse(loc.apply(initial), "initial only switches parameters, no respawn")
        XCTAssertEqual(loc.carryMode, .pocket)
        XCTAssertEqual(loc.respreadCount, 2)
        let handled = CarryMotionEvent(tMs: 0, kind: .handled, from: .pocket, to: .pocket, headingSpreadDeg: 30, headingCentersDeg: [0],
                                       keepBias: true, initialScaleSigma: 0.1, lostSuppressCm: 500)
        XCTAssertTrue(loc.apply(handled))
        XCTAssertEqual(loc.respreadCount, 3)
        // After reset the mode is cleared; notifying again does not respawn
        loc.reset(start: Point2(300, 200), spreadCm: 50)
        XCTAssertEqual(loc.carryMode, .unknown)
        XCTAssertFalse(loc.lostSuppressed)
        XCTAssertFalse(loc.setCarryMode(.pocket))
        // Visual odometry: the carry style does not affect displacement, does nothing
        var vio = MagneticConfig.tracking(odometry: .vio)
        vio.carryModeAdaptive = true
        let v = MagneticLocalizer(field: corridorField(), config: vio, seed: 1)
        v.reset(start: Point2(300, 200), spreadCm: 50)
        XCTAssertFalse(v.setCarryMode(.pocket))
        XCTAssertFalse(v.apply(ev))
        XCTAssertEqual(v.config.initialHeadingBiasSigmaDeg, 5)
        // The cold-start profile is unaffected by default
        XCTAssertFalse(MagneticConfig.liveColdStart(visualOdometry: false).carryModeAdaptive)
        XCTAssertEqual(TrackingProfile.motion(for: .pocket).headingSpreadDeg, nil)
        XCTAssertEqual(TrackingProfile.motion(for: .texting).headingSpreadDeg, 15)
    }

    /// Step-scale statistics / absorption (the other half of online K calibration)
    func testScaleStatisticsAndAbsorb() {
        let loc = MagneticLocalizer(field: corridorField(), config: .tracking(odometry: .pdr), seed: 2)
        loc.reset(start: Point2(300, 200), spreadCm: 50)
        let s0 = loc.scaleStatistics()
        XCTAssertEqual(s0.median, 1, accuracy: 0.02)
        XCTAssertEqual(s0.sigma, 0.06, accuracy: 0.015)
        loc.absorbStepScale(1.25)
        let s1 = loc.scaleStatistics()
        XCTAssertEqual(s1.median, 0.8, accuracy: 0.02)
        loc.absorbStepScale(0)      // absurd values change nothing
        XCTAssertEqual(loc.scaleStatistics().median, 0.8, accuracy: 0.02)
    }

    // MARK: - Whole pipeline: synthetic IMU → FusionEngine → MagneticFeature → MagneticLocalizer

    private struct PipelineRun {
        var errs: [(tMs: Int64, errCm: Double, converged: Bool, mode: CarryMode)] = []
        var respreads = 0
        var lost = 0
        var finalHeadingSpreadDeg = 0.0
        var teleportCm = 0.0          // movement of the estimate in the respawn frame relative to the previous frame
        var events: [CarryMotionEvent] = []
        var suppressedWhileCold = false
        var calibrations = 0
        var finalK = 0.0
        func err(at tS: Double) -> Double? {
            errs.first { Double($0.tMs - CarrySim.t0) / 1000 >= tS }?.errCm
        }
        func maxErr(from a: Double, to b: Double) -> Double {
            errs.filter { let t = Double($0.tMs - CarrySim.t0) / 1000; return t >= a && t <= b }.map(\.errCm).max() ?? 0
        }
        var final: (errCm: Double, converged: Bool) { (errs.last?.errCm ?? .infinity, errs.last?.converged ?? false) }
        /// One error every 2 s (cm), for diagnostics
        var trajectory: String {
            var out: [String] = []
            var next = 0.0
            for e in errs {
                let t = Double(e.tMs - CarrySim.t0) / 1000
                if t >= next { out.append("\(Int(t))s:\(Int(e.errCm))\(e.converged ? "" : "?")"); next += 2 }
            }
            return out.joined(separator: " ")
        }
    }

    private func runPipeline(_ data: (samples: [IMUSample], truth: [CarryTruth]), motionOn: Bool, seed: UInt64 = 7,
                             coldStart: Bool = false, calibrateEveryCm: Double? = nil) -> PipelineRun {
        var fcfg = FusionConfig()
        fcfg.useMagneticHeading = false
        fcfg.useCorridorConstraint = false
        fcfg.motion.enabled = motionOn
        let engine = FusionEngine(corridors: [], config: fcfg)
        engine.setInitialPosition(data.truth[0].position, headingRad: data.truth[0].headingRad)
        var mcfg = MagneticConfig.tracking(odometry: .pdr)
        if coldStart {
            // The App's magnetic-only cold start: unknown start and heading, convergence gate on, no position before a fix
            mcfg = MagneticConfig.liveColdStart(visualOdometry: false)
            mcfg.applyColdStartGate()
            mcfg.uniformHeadingForInjection = true
        }
        mcfg.carryModeAdaptive = motionOn
        let loc = MagneticLocalizer(field: corridorField(), walkable: corridorWalkable(), config: mcfg, seed: seed)
        if coldStart { loc.reset(start: nil, headingUnknown: true) }
        else { loc.reset(start: data.truth[0].position, spreadCm: TrackingProfile.startSpreadCm) }
        var run = PipelineRun()
        var pendingRespread = false
        engine.onCarryEvent = { ev in
            run.events.append(ev)
            if loc.apply(ev) { pendingRespread = true }
        }
        let cal = StepScaleCalibrator()
        if let c = calibrateEveryCm { cal.everyCm = c; cal.learnFromPosterior = true }
        let ex = MagneticFeatureExtractor()
        var feature: MagneticFeature?
        var lastPos: Point2?
        var lastEst: Point2?
        for (s, t) in zip(data.samples, data.truth) {
            feature = ex.process(s) ?? feature
            guard let o = engine.process(s) else { continue }
            let delta = lastPos.map { o.position - $0 } ?? .zero
            lastPos = o.position
            let e = loc.step(delta: delta, feature: feature)
            if calibrateEveryCm != nil { cal.step(deltaCm: delta.distance(to: .zero), engine: engine, localizer: loc) }
            if pendingRespread, let le = lastEst {
                run.teleportCm = max(run.teleportCm, e.position.distance(to: le))
                pendingRespread = false
            }
            lastEst = e.position
            run.errs.append((o.tMs, e.position.distance(to: t.position), e.converged, o.carryMode))
            if loc.lostSuppressed && !loc.isConverged { run.suppressedWhileCold = true }
        }
        run.respreads = loc.respreadCount
        run.calibrations = cal.absorbed
        run.finalK = engine.effectiveStepLengthK
        run.lost = loc.lostCount
        run.finalHeadingSpreadDeg = loc.weightedSpread().headingSpreadDeg
        return run
    }

    /// Texting for 20 m, then into a pocket (δ ≈ 35°), then 30 m more: position recovers within tens of metres after the switch without a lost verdict; no teleport in the respawn frame.
    /// Control: the old path's (no respawn) final error on the same script.
    func testPocketSwitchRecoversWithoutTeleport() {
        let switchAt = 20.0 / 1.3
        let script = straightScript(durationS: switchAt + 30 / 1.3 + 2,
                                    postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40)),
                                               .init(fromS: switchAt, posture: .pocket(yawDeg: 35, thighDeg: 25))])
        let d = simulate(script)
        let r = runPipeline(d, motionOn: true)
        let legacy = runPipeline(d, motionOn: false)
        print("pocket switch: new path final \(Int(r.final.errCm)) cm converged \(r.final.converged) respawns \(r.respreads) lost \(r.lost) heading spread \(Int(r.finalHeadingSpreadDeg))°"
              + "; old path final \(Int(legacy.final.errCm)) cm converged \(legacy.final.converged) lost \(legacy.lost)")
        print("  new path track: " + r.trajectory)
        print("  old path track: " + legacy.trajectory)
        XCTAssertLessThan(r.err(at: switchAt - 1) ?? .infinity, 200, "texting tracking should have converged before the switch")
        XCTAssertGreaterThanOrEqual(r.respreads, 1, "the switch should trigger a respawn")
        XCTAssertTrue(r.events.contains { $0.kind == .changed && $0.to == .pocket }, "expected a texting→pocket event: \(r.events.map { ($0.kind, $0.to) })")
        XCTAssertLessThan(r.teleportCm, 120, "the estimate must not teleport in the respawn frame: \(r.teleportCm) cm")
        XCTAssertEqual(r.lost, 0, "no lost verdict during the protection period after a respawn")
        XCTAssertTrue(r.final.converged)
        XCTAssertLessThan(r.final.errCm, 300, "error after 30 m in a pocket \(r.final.errCm) cm")
        XCTAssertLessThan(r.maxErr(from: switchAt + 12, to: script.durationS), 400, "no large errors 12 s after the switch")
        XCTAssertLessThan(r.finalHeadingSpreadDeg, 45, "heading bias should tighten again: \(r.finalHeadingSpreadDeg)°")
    }

    /// Texting → pocket → texting again (compass off): after taking it out, must not respawn with the tight δ≈0 prior (after the engine heading flipped it no longer equals the forward-axis bearing);
    /// final position and heading must recover (review: texting→pocket→texting)
    func testTextingPocketTextingRoundTrip() {
        let a = 20.0 / 1.3, b = a + 15 / 1.3
        let script = straightScript(durationS: b + 20 / 1.3,
                                    postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40)),
                                               .init(fromS: a, posture: .pocket(yawDeg: 35, thighDeg: 25)),
                                               .init(fromS: b, posture: .texting(tiltDeg: 40))])
        let d = simulate(script)
        let r = runPipeline(d, motionOn: true)
        print("texting→pocket→texting: final \(Int(r.final.errCm)) cm converged \(r.final.converged) respawns \(r.respreads) lost \(r.lost) heading spread \(Int(r.finalHeadingSpreadDeg))°")
        print("  track: " + r.trajectory)
        // The changed (→ texting) after taking it out keeps the bias, not the tight 15° δ≈0 prior
        let back = r.events.filter { $0.kind == .changed && $0.to == .texting && Double($0.tMs - CarrySim.t0) / 1000 > b - 1 }
        XCTAssertFalse(back.isEmpty, "expected a →texting event: \(r.events.map { ($0.kind, $0.to) })")
        XCTAssertTrue(back.allSatisfy { $0.keepBias || $0.headingSpreadDeg == nil }, "must not respawn with the tight prior after handling: \(r.events.map { (Double($0.tMs - CarrySim.t0) / 1000, $0.kind, $0.from, $0.to, $0.keepBias) })")
        XCTAssertEqual(r.lost, 0)
        XCTAssertTrue(r.final.converged)
        XCTAssertLessThan(r.final.errCm, 300, "final error \(r.final.errCm) cm")
    }

    /// Changing carry style midway through a magnetic-only cold start (texting → pocket, with handled / changed events): no "just respawned" protection period,
    /// the convergence gate works as usual, and reported positions (after convergence) must not be wrong (> 5 m)
    func testColdStartCarryEventsDoNotForceWrongFix() {
        let switchAt = 8.0
        let script = straightScript(durationS: 50 / 1.3,
                                    postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40)),
                                               .init(fromS: switchAt, posture: .pocket(yawDeg: 35, thighDeg: 25))])
        let d = simulate(script)
        for seed: UInt64 in [3, 7, 11] {
            let r = runPipeline(d, motionOn: true, seed: seed, coldStart: true)
            XCTAssertTrue(r.events.contains { $0.kind == .handled || $0.kind == .changed }, "expected carry events")
            XCTAssertFalse(r.suppressedWhileCold, "no protection period while cold start has not converged")
            let wrong = r.errs.filter { $0.converged && $0.errCm > 500 }
            XCTAssertTrue(wrong.isEmpty, "seed \(seed): cold start reported wrong positions \(wrong.prefix(3).map { Int($0.errCm) }) cm")
        }
    }

    /// Cadence / speed not matching K=0.45 (step length differs per person): 1.6–2.2 Hz at 1.3 m/s, 55 m texting, measure the final error;
    /// with online K calibration the error is no worse than without, and K moves toward the true step length (review: previously only tested at an exactly matching 2.0 Hz)
    func testStrideMismatchGridWithOnlineCalibration() {
        var lines: [String] = []
        for hz in [1.6, 1.8, 2.2] {
            var script = straightScript(durationS: 55 / 1.3, postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40))])
            script.stepHz = hz
            let d = simulate(script)
            let off = runPipeline(d, motionOn: true)
            let on = runPipeline(d, motionOn: true, calibrateEveryCm: 1500)
            lines.append("\(hz) Hz: uncalibrated final \(Int(off.final.errCm)) cm / calibrated \(Int(on.final.errCm)) cm (\(on.calibrations) times, K \(String(format: "%.3f", on.finalK)))")
            XCTAssertLessThanOrEqual(on.final.errCm, off.final.errCm + 100, "\(hz) Hz")
            if on.calibrations > 0 {
                // Low cadence → true step length (1.3/hz) longer than K=0.45 gives → K should grow; the reverse for high cadence
                let truthStepM = 1.3 / hz
                XCTAssertEqual(on.finalK > 0.45, truthStepM > 0.65, "\(hz) Hz: K \(on.finalK)")
            }
        }
        print("step length mismatch grid: " + lines.joined(separator: "; "))
    }

    /// Visual-odometry K calibration: with cadence and K mismatched (true step length 1.3 m/s ÷ cadence), feeding the same stretch's "ARKit" positions (truth rotated by an arbitrary angle and shifted,
    /// ARKit frame unrelated to the map), K moves toward the truth and after 55 m the dead-reckoned net displacement ratio is much closer to 1 than without calibration
    func testVisualOdometryCalibrationLearnsStride() {
        for hz in [1.6, 2.2] {
            var script = straightScript(durationS: 55 / 1.3, postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40))])
            script.stepHz = hz
            let d = simulate(script)
            // Uncalibrated: dead-reckoned net displacement / true net displacement
            let (plain, outs0) = runEngine(d, motionOn: true)
            let ratio0 = outs0.last!.0.position.distance(to: outs0.first!.0.position)
                / outs0.last!.1.position.distance(to: outs0.first!.1.position)
            XCTAssertEqual(plain.activeCarryMode, .texting)
            // Calibrated: pair each inertial output with the "ARKit" position at that time
            var cfg = FusionConfig()
            cfg.useMagneticHeading = false
            cfg.useCorridorConstraint = false
            cfg.motion.enabled = true
            let engine = FusionEngine(corridors: [], config: cfg)
            engine.setInitialPosition(d.truth[0].position, headingRad: d.truth[0].headingRad)
            var learned: [(CarryMode, Double)] = []
            engine.onStepScaleLearned = { learned.append(($0, $1)) }
            let cal = StepScaleCalibrator()
            let rot = 1.1, off = Point2(-3000, 700)
            for (smp, t) in zip(d.samples, d.truth) {
                guard let o = engine.process(smp) else { continue }
                let ar = Point2(t.position.x * cos(rot) - t.position.y * sin(rot) + off.x,
                                t.position.x * sin(rot) + t.position.y * cos(rot) + off.y)
                cal.observeVisualOdometry(tMs: o.tMs, ar: ar, trackingNormal: true, pdr: o.position, engine: engine)
            }
            let k = engine.learnedStepScales[.texting] ?? 1
            print("visual odometry calibration \(hz) Hz: uncalibrated dead reckoning/truth \(String(format: "%.3f", ratio0)), calibrated \(cal.vioUpdates) times, "
                  + "learned \(String(format: "%.3f", k)) (truth needs \(String(format: "%.3f", 1 / ratio0))), ratio \(cal.lastVIORatio ?? 0)")
            XCTAssertGreaterThanOrEqual(cal.vioUpdates, 2, "\(hz) Hz: 55 m should update at least twice")
            XCTAssertEqual(learned.last?.0, .texting)
            // Right direction, and much closer to the truth than 1 (absorbing half every 20 m: a quarter left after two)
            XCTAssertEqual(k > 1, ratio0 < 1, "\(hz) Hz: learned \(k), uncalibrated ratio \(ratio0)")
            XCTAssertLessThan(abs(k - 1 / ratio0), 0.45 * abs(1 - 1 / ratio0) + 0.02, "\(hz) Hz")
            XCTAssertEqual(engine.effectiveStepLengthK, CarryMotionTable.placeholder[.texting].stepLengthK * k, accuracy: 1e-9)
        }
    }

    /// Visual-odometry calibration gates: nothing is taken when ARKit tracking is abnormal, inertial is projected into a corridor, the window's net displacement ratio is absurd (missed steps / inertial not pushing),
    /// or the carry motion model is off; the particle posterior is not written into K by default (`learnFromPosterior` off)
    func testVisualOdometryCalibrationGating() {
        let d = simulate(straightScript(durationS: 6, postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40))]))
        let (engine, _) = runEngine(d, motionOn: true)
        XCTAssertEqual(engine.activeCarryMode, .texting)
        // ARKit 1 m/s, inertial 0.8 m/s, every 100 ms: ratio 1.25
        func feed(_ cal: StepScaleCalibrator, seconds: Double, pdrSpeed: Double = 80, tracking: Bool = true) -> Int {
            var n = 0
            for i in 0..<Int(seconds * 10) {
                let t = Int64(i * 100)
                let s = Double(i) / 10
                if cal.observeVisualOdometry(tMs: t, ar: Point2(100 * s, 0), trackingNormal: tracking,
                                             pdr: Point2(0, pdrSpeed * s), engine: engine) != nil { n += 1 }
            }
            return n
        }
        // Tracking abnormal: not taken
        let c0 = StepScaleCalibrator()
        XCTAssertEqual(feed(c0, seconds: 30, tracking: false), 0)
        XCTAssertNil(engine.learnedStepScales[.texting])
        // Normal: a 20 m batch, ratio 1.25, absorb half → 1.125
        let c1 = StepScaleCalibrator()
        XCTAssertEqual(feed(c1, seconds: 21), 1)
        XCTAssertEqual(c1.lastVIORatio ?? 0, 1.25, accuracy: 0.02)
        XCTAssertEqual(engine.learnedStepScales[.texting] ?? 0, 1.125, accuracy: 0.015)
        // Inertial barely moves (missed steps / not pushing): absurd window ratio, the whole window is dropped
        let c2 = StepScaleCalibrator()
        XCTAssertEqual(feed(c2, seconds: 40, pdrSpeed: 10), 0)
        XCTAssertEqual(engine.learnedStepScales[.texting] ?? 0, 1.125, accuracy: 0.015)
        // Inertial projected into a corridor: not taken
        let c4 = StepScaleCalibrator()
        engine.config.useCorridorConstraint = true
        XCTAssertEqual(feed(c4, seconds: 30), 0)
        engine.config.useCorridorConstraint = false
        // Carry model off: not taken
        let (legacy, _) = runEngine(d, motionOn: false)
        let c5 = StepScaleCalibrator()
        for i in 0..<300 {
            let s = Double(i) / 10
            XCTAssertNil(c5.observeVisualOdometry(tMs: Int64(i * 100), ar: Point2(100 * s, 0), trackingNormal: true,
                                                  pdr: Point2(80 * s, 0), engine: legacy))
        }
        // The particle posterior is not written into K by default
        XCTAssertFalse(StepScaleCalibrator().learnFromPosterior)
        // Classifier says pocket (but ARKit tracks normally = actually handheld, a misclassification): no K learned for pocket
        let dp = simulate(straightScript(durationS: 6, postures: [.init(fromS: 0, posture: .pocket(yawDeg: 35, thighDeg: 25))]))
        let (pocket, _) = runEngine(dp, motionOn: true)
        XCTAssertEqual(pocket.activeCarryMode, .pocket)
        let c6 = StepScaleCalibrator()
        for i in 0..<300 {
            let s = Double(i) / 10
            XCTAssertNil(c6.observeVisualOdometry(tMs: Int64(i * 100), ar: Point2(100 * s, 0), trackingNormal: true,
                                                  pdr: Point2(80 * s, 0), engine: pocket))
        }
        XCTAssertNil(pocket.learnedStepScales[.pocket])
        XCTAssertEqual(StepScaleCalibrator.vioModes, [.texting, .upright])
    }

    /// In a pocket from the start with known start and heading: no respawn on the first detected mode, track directly with pocket parameters
    func testPocketFromStartTracksWithKnownHeading() {
        let script = straightScript(durationS: 30 / 1.3, postures: [.init(fromS: 0, posture: .pocket(yawDeg: 35, thighDeg: 25))])
        let d = simulate(script)
        let r = runPipeline(d, motionOn: true)
        XCTAssertEqual(r.respreads, 0, "no respawn when the carry pose is first detected")
        XCTAssertTrue(r.events.contains { $0.kind == .initial && $0.to == .pocket })
        XCTAssertEqual(r.lost, 0)
        XCTAssertTrue(r.final.converged)
        XCTAssertLessThan(r.final.errCm, 250, "final error of pocket tracking with known heading \(r.final.errCm) cm")
        XCTAssertLessThan(r.maxErr(from: 3, to: script.durationS), 400)
    }

    /// Texting → call at the ear (tilted back 25°, right ear, head turning ±15°): engine heading off by 90°, recovered after a three-peak prior respawn
    func testCallingSwitchRecovers() {
        let switchAt = 20.0 / 1.3
        let script = straightScript(durationS: switchAt + 30 / 1.3 + 2,
                                    postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40)),
                                               .init(fromS: switchAt, posture: .calling(tiltDeg: 40, rightEar: true, headTurnDeg: 15))])
        let d = simulate(script)
        let r = runPipeline(d, motionOn: true)
        print("call switch: final \(Int(r.final.errCm)) cm converged \(r.final.converged) respawns \(r.respreads) lost \(r.lost) heading spread \(Int(r.finalHeadingSpreadDeg))°")
        print("  track: " + r.trajectory)
        XCTAssertTrue(r.events.contains { $0.kind == .changed && $0.to == .calling }, "expected a texting→calling event: \(r.events.map { ($0.kind, $0.to) })")
        XCTAssertLessThan(r.teleportCm, 120)
        XCTAssertEqual(r.lost, 0)
        XCTAssertTrue(r.final.converged)
        XCTAssertLessThan(r.final.errCm, 300, "error after 30 m on a call \(r.final.errCm) cm")
        XCTAssertLessThan(r.maxErr(from: switchAt + 12, to: script.durationS), 400)
    }

    /// Texting → swinging in hand: δ unknown + periodic jitter; recovered after full-circle respawn + stride averaging + trusting only |B|
    func testSwingingSwitchRecovers() {
        let switchAt = 20.0 / 1.3
        let script = straightScript(durationS: switchAt + 30 / 1.3 + 2,
                                    postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40)),
                                               .init(fromS: switchAt, posture: .swinging(armDeg: 15, wristYawDeg: 20))])
        let d = simulate(script)
        let r = runPipeline(d, motionOn: true)
        print("swinging switch: final \(Int(r.final.errCm)) cm converged \(r.final.converged) respawns \(r.respreads) lost \(r.lost) heading spread \(Int(r.finalHeadingSpreadDeg))°")
        print("  track: " + r.trajectory)
        XCTAssertTrue(r.events.contains { $0.kind == .changed && $0.to == .swinging }, "expected a texting→swinging event: \(r.events.map { ($0.kind, $0.to) })")
        XCTAssertLessThan(r.teleportCm, 120)
        XCTAssertEqual(r.lost, 0)
        XCTAssertTrue(r.final.converged)
        XCTAssertLessThan(r.final.errCm, 350, "error after 30 m swinging \(r.final.errCm) cm")
    }

    /// The old path is unchanged on plain straight texting (regression guard); the new path is no worse on the same script
    func testTextingStraightWalkBothPaths() {
        let d = simulate(straightScript(durationS: 40 / 1.3, postures: [.init(fromS: 0, posture: .texting(tiltDeg: 40))]))
        for on in [false, true] {
            let r = runPipeline(d, motionOn: on)
            XCTAssertTrue(r.final.converged, "motion=\(on)")
            XCTAssertLessThan(r.final.errCm, 200, "motion=\(on): final error \(r.final.errCm) cm")
            XCTAssertEqual(r.lost, 0)
            XCTAssertEqual(r.respreads, 0)
        }
    }
}
