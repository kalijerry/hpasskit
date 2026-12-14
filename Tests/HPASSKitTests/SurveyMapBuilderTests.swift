import XCTest
@testable import HPASSKit

/// Synthesise a survey with "only a start + heading, no correction on the way": the user-set heading is off by 3° and ARKit has a 0.5% scale error.
/// Without corridor snapping the track drifts further and further; with automatic snapping it should return to the corridor and the built field should be closer to the truth.
final class SurveyMapBuilderTests: XCTestCase {
    private let aisleX = 500.0
    private let crosses = [CrossSegment(code: "V", a: Point2(500, 100), b: Point2(500, 4100), lineWidth: 140),
                           CrossSegment(code: "H", a: Point2(100, 4100), b: Point2(900, 4100), lineWidth: 140)]

    private func field(_ p: Point2) -> (Double, Double, Double) {
        // World-frame field (device flat and not rotating, device coordinates = world coordinates)
        let y = p.y / 100, x = p.x / 100
        return (20 + 6 * sin(0.8 * y) + 2 * x, 5 + 4 * sin(1.3 * y + 1), -43 + 5 * sin(0.5 * y + 2))
    }

    private func session() -> SurveySession {
        let phi = 0.6                                       // true ARKit → map rotation
        let a0 = Point2(37, -12), p0 = Point2(aisleX, 300)
        func ar(_ p: Point2) -> Point2 {
            let d = (p - p0) * 1.005                        // ARKit scale error 0.5%
            let c = cos(-phi), s = sin(-phi)
            return Point2(a0.x + d.x * c - d.y * s, a0.y + d.x * s + d.y * c)
        }
        var imu: [IMUSample] = [], raw: [(tMs: Int64, v: (Double, Double, Double))] = [], poses: [SurveySession.Pose] = []
        let bias = (80.0, -110.0, -650.0)
        let T0: Int64 = 1_700_000_000_000
        let speed = 120.0, len = 3600.0
        let n = Int(len / speed * 100)                       // 100 Hz
        for i in 0...n {
            let t = T0 + Int64(i * 10)
            let p = Point2(aisleX, 300 + len * Double(i) / Double(n))
            let f = field(p)
            if i % 2 == 0 {
                // Calibrated field carries iOS drift
                let drift = i > n / 2 ? 3.0 : 0.0
                imu.append(IMUSample(tMs: t, ax: 0, ay: 0, az: 9.81, gx: 0, gy: 0, gz: 0, mx: f.0 + drift, my: f.1, mz: f.2))
            }
            raw.append((t, (f.0 + bias.0, f.1 + bias.1, f.2 + bias.2)))
            if i % 3 == 0 { poses.append(.init(tMs: t, a: ar(p), normal: true)) }
        }
        // User-set heading: walking along +y, θ = 0; but the hand is off by 3°
        let hd = 3 * Double.pi / 180
        let anchors = [SurveySession.Anchor(tMs: T0, kind: "start", map: p0, ar: ar(p0), heading: nil),
                       SurveySession.Anchor(tMs: T0 + 5, kind: "heading", map: p0, ar: ar(p0), heading: hd)]
        return SurveySession(name: "syn", imu: imu, raw: raw, poses: poses, anchors: anchors)
    }

    private func fieldError(_ m: MagneticFieldMap) -> Double {
        var errs: [Double] = []
        for y in stride(from: 500.0, through: 3700, by: 100) {
            let p = Point2(aisleX, y)
            guard let s = m.sample(at: p) else { continue }
            let f = field(p)
            let truthBz = f.2                               // flat: Bz is the z component
            errs.append(abs(s.mean.vertical - truthBz))
        }
        return errs.sorted()[errs.count / 2]
    }

    /// Spans scored poor during collection (quality.json → SurveySession.qualityDrops): samples in them are not used
    func testQualityDropsRemoveSamples() {
        let s = session()
        let all = SurveyMapBuilder(widthCm: 1000, heightCm: 4400, crosses: crosses).prepare(s)
        var d = s
        let T0: Int64 = 1_700_000_000_000
        d.qualityDrops = [(T0 + 10_000)...(T0 + 20_000)]
        let (rep, samples) = SurveyMapBuilder(widthCm: 1000, heightCm: 4400, crosses: crosses).prepare(d)
        XCTAssertGreaterThan(rep.dropped["poor during collection"] ?? 0, 0)
        XCTAssertLessThan(samples.count, all.1.count * 3 / 4)
        XCTAssertFalse(rep.sampleTimes.contains { (T0 + 10_000)...(T0 + 20_000) ~= $0 })
    }

    /// With an App-calibrated bias (appBias): the build subtracts it from the raw magnetometer instead of the median of "raw − iOS calibrated" (which is off by 20 µT when iOS calibration is off by 20 µT)
    func testAppBiasBeatsIOSMedian() {
        var s = session()
        s.imu = s.imu.map { var x = $0; x.mx -= 20; return x }      // iOS calibration off by 20 µT overall → median bias off by +20
        let b = SurveyMapBuilder(widthCm: 1000, heightCm: 4400, crosses: crosses)
        let (old, _) = b.prepare(s)
        XCTAssertEqual(old.magSource, "raw")
        XCTAssertEqual(old.bias?.0 ?? 0, 100, accuracy: 1)
        s.appBias = (80, -110, -650)
        let (rep, _) = b.prepare(s)
        XCTAssertEqual(rep.magSource, "raw:app-bias")
        XCTAssertEqual(rep.bias?.0 ?? 0, 80, accuracy: 1e-9)
        // Bias clearly wrong (|B| of hundreds of µT after subtracting): not used, fall back to the old way
        s.appBias = (380, -110, -650)
        XCTAssertEqual(b.prepare(s).0.magSource, "raw")
    }

    /// Old sessions without a bias in meta: find the latest saved bias in log.txt before "recording started: <session>"; a discard in between voids it
    func testAppBiasFromLog() {
        let log = """
        22:45:44.167 [info] mag: \(LegacyAppText.biasSaved)(calibrated\(LegacyAppText.closeParenColon)-119, -61, -572 µT
        22:45:45.285 [info] survey: \(LegacyAppText.recordingStarted)ios_survey_A, tags only yes
        00:30:56.470 [warn] mag: magnetometer \(LegacyAppText.biasDiscarded) (readings do not match the map field strength), next positioning uses iOS calibration
        00:31:49.657 [info] survey: \(LegacyAppText.recordingStarted)ios_survey_B, tags only yes
        00:31:58.659 [info] mag: \(LegacyAppText.biasSaved)(calibrated\(LegacyAppText.closeParenColon)42, 40, -456 µT
        00:32:49.657 [info] survey: \(LegacyAppText.recordingStarted)ios_survey_C, tags only yes
        """
        let a = SurveySessionLoader.appBias(log: log, session: "ios_survey_A")
        XCTAssertEqual(a?.0, -119); XCTAssertEqual(a?.2, -572)
        XCTAssertNil(SurveySessionLoader.appBias(log: log, session: "ios_survey_B"))
        XCTAssertEqual(SurveySessionLoader.appBias(log: log, session: "ios_survey_C")?.1, 40)
        XCTAssertNil(SurveySessionLoader.appBias(log: log, session: "ios_survey_D"))
    }

    func testSnapPullsTrackBackOntoCorridorAndImprovesField() {
        let s = session()
        let a = SurveyMapBuilder(widthCm: 1000, heightCm: 4400, crosses: crosses)
        a.snapEnabled = false
        let ra = a.add(s)
        let b = SurveyMapBuilder(widthCm: 1000, heightCm: 4400, crosses: crosses)
        let rb = b.add(s)
        XCTAssertEqual(rb.magSource, "raw")
        XCTAssertEqual(rb.bias?.2 ?? 0, -650, accuracy: 0.5)
        XCTAssertGreaterThan(rb.corridorResidualBefore ?? 0, 50)          // 3° off over 36 m drifts more than 1 m sideways
        // Only out-of-bounds parts are pulled back into the corridor (140 cm wide: within 70 − 30 = 40 cm of the centre line is left alone), not forced to the exact centre
        XCTAssertLessThan(rb.corridorResidualAfter ?? 999, 45)
        // Distance of the aligned track from the true route (x = 500): drifts further without snapping, basically on the line with it
        func lateral(_ r: SurveySessionReport) -> Double {
            let d = r.track.map { abs($0.p.x - aisleX) }.sorted()
            return d[d.count / 2]
        }
        XCTAssertGreaterThan(lateral(ra), 50)
        XCTAssertLessThan(lateral(rb), 45)
        XCTAssertLessThan(fieldError(b.build()), 1.0)
        XCTAssertGreaterThan(rb.samplesUsed, 1000)
    }

    func testMissingHeadingWarns() {
        var s = session()
        s.anchors.removeAll { $0.kind == "heading" }
        let b = SurveyMapBuilder(widthCm: 1000, heightCm: 4400, crosses: crosses)
        let r = b.add(s)
        XCTAssertFalse(r.warnings.isEmpty)
        XCTAssertEqual(r.samplesUsed, 0)
    }
}
