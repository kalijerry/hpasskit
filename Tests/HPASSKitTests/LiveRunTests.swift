import Foundation
import XCTest
@testable import HPASSKit

/// Map self-healing: trust screening of live positioning records, positioning magnetometer samples, low-weight merge into the field map (synthetic data)
final class LiveRunTests: XCTestCase {
    // A track along y = 2000 toward +x, 1 m/s, 10 Hz, a tag every 3 m (at y = 2200)
    private let tags: [String: Point2] = Dictionary(uniqueKeysWithValues: (0..<60).map { ("t\($0)", Point2(Double($0) * 300, 2200)) })

    private func truth(_ sec: Double) -> Point2 { Point2(sec * 100, 2000) }

    private func track(seconds: Int, conf: Double = 0.9, shift: (from: Double, to: Double, cm: Double)? = nil) -> [LiveTrackRow] {
        (0...(seconds * 10)).map { i in
            let sec = Double(i) / 10
            var p = truth(sec)
            if let s = shift, sec >= s.from, sec < s.to { p = Point2(p.x + s.cm, p.y) }
            return LiveTrackRow(tMs: 1_000_000 + Int64(i * 100), p: p, uncCm: 100, conf: conf)
        }
    }

    /// Tags near where the user really is (distance ≤ 6 m) give signal by distance
    private func ble(seconds: Int) -> [BLESample] {
        var out: [BLESample] = []
        for i in 0..<(seconds * 2) {
            let sec = Double(i) / 2
            let p = truth(sec)
            for (id, tp) in tags where p.distance(to: tp) <= 600 {
                out.append(BLESample(tMs: 1_000_000 + Int64(i * 500), id: id, rssi: -60 - p.distance(to: tp) / 100 * 4))
            }
        }
        return out
    }

    func testGoodRunIsTrusted() throws {
        let t = try XCTUnwrap(LiveRunLoader.trust(track: track(seconds: 120), ble: ble(seconds: 120), tagPositions: tags))
        XCTAssertEqual(t.badCount, 0)
        XCTAssertTrue(t.trusted.prefix(11).allSatisfy { $0 })
        XCTAssertTrue(t.verified.prefix(11).allSatisfy { $0 })
    }

    func testShiftedStretchIsDroppedWithNeighbours() throws {
        // 40–60 s shifted 10 m as a whole: tags disagree + position jumps at both ends
        let t = try XCTUnwrap(LiveRunLoader.trust(track: track(seconds: 120, shift: (40, 60, 1000)), ble: ble(seconds: 120), tagPositions: tags))
        XCTAssertGreaterThan(t.badCount, 0)
        for w in 3...7 { XCTAssertFalse(t.trusted[w], "window \(w) should be dropped") }       // 40–60 s (including both jumps) plus one window on each side
        XCTAssertTrue(t.trusted[0] && t.trusted[1] && t.trusted[9] && t.trusted[10])
        XCTAssertTrue(t.droppedSpans.contains([30, 80]))
    }

    func testSmoothShiftCaughtByTags() throws {
        // No jump (slow drift), only tags can catch it: the whole stretch shifted 12 m but consistent from start to end
        let t = try XCTUnwrap(LiveRunLoader.trust(track: track(seconds: 60, shift: (0, 60, 1200)), ble: ble(seconds: 60), tagPositions: tags))
        XCTAssertEqual(t.trusted.filter { $0 }.count, 0)
    }

    func testLowConfidenceRejected() throws {
        let t = try XCTUnwrap(LiveRunLoader.trust(track: track(seconds: 60, conf: 0.4), ble: ble(seconds: 60), tagPositions: tags))
        XCTAssertEqual(t.trusted.filter { $0 }.count, 0)
        XCTAssertEqual(t.rejected[LiveRunLoader.Reason.notConfident], t.verdicts.count)
    }

    func testNoEvidenceNotTrusted() throws {
        // Positioning is confident but no BLE tags / shelf signs corroborate it: not used
        let t = try XCTUnwrap(LiveRunLoader.trust(track: track(seconds: 60), ble: [], tagPositions: tags))
        XCTAssertEqual(t.trusted.filter { $0 }.count, 0)
    }

    func testUnverifiedStretchBridgedOnlyNextToGood() throws {
        // Tags in the first 40 s, none in the last 40 s: the 2 adjacent windows (20 s) count as trusted, farther ones do not
        let b = ble(seconds: 80).filter { $0.tMs < 1_040_000 }
        let t = try XCTUnwrap(LiveRunLoader.trust(track: track(seconds: 80), ble: b, tagPositions: tags))
        XCTAssertTrue(t.trusted[3])
        XCTAssertTrue(t.trusted[5])          // right next to good windows
        XCTAssertFalse(t.trusted[7])         // too far from good windows
    }

    func testSignDisagreementDropsWindow() throws {
        // Shelf signs say the user should be far from here
        let signs: [(tMs: Int64, distanceTo: (Point2) -> Double)] = [(1_025_000, { _ in 900 })]
        let t = try XCTUnwrap(LiveRunLoader.trust(track: track(seconds: 60), ble: ble(seconds: 60), tagPositions: tags, signs: signs))
        XCTAssertFalse(t.trusted[2])
        XCTAssertFalse(t.trusted[1])
        XCTAssertTrue(t.trusted[5])
    }

    func testPositionInterpolatesWithARKitMotion() {
        // Two trusted points 3 s apart: standing for the first 2 s, the whole distance in the last 1 s; by ARKit path share it should still be at the start at 2 s
        let fixes = [LiveTrackRow(tMs: 0, p: Point2(0, 0), uncCm: 50, conf: 1), LiveTrackRow(tMs: 3000, p: Point2(300, 0), uncCm: 50, conf: 1)]
        var poses: [SurveySession.Pose] = []
        for i in 0...100 {
            let t = Int64(i * 30)
            let x = t <= 2000 ? 0.0 : Double(t - 2000) / 1000 * 300
            poses.append(SurveySession.Pose(tMs: t, a: Point2(x, 0), normal: true))
        }
        let c = LiveTrustConfig()
        XCTAssertEqual(LiveRunLoader.position(at: 1500, fixes: fixes, poses: poses, config: c)?.x ?? -1, 0, accuracy: 1)
        XCTAssertEqual(LiveRunLoader.position(at: 2500, fixes: fixes, poses: poses, config: c)?.x ?? -1, 150, accuracy: 15)
        // Gap too large: no interpolation
        let far = [fixes[0], LiveTrackRow(tMs: 9000, p: Point2(900, 0), uncCm: 50, conf: 1)]
        XCTAssertNil(LiveRunLoader.position(at: 4000, fixes: far, poses: poses, config: c))
    }

    // MARK: Merge into the field map

    private func f(_ x: Double) -> MagneticFeature { MagneticFeature(total: 50 + 5 * sin(x / 300), vertical: -20 + 3 * cos(x / 250), horizontal: 40 + 2 * sin(x / 400)) }

    private func survey(xMax: Double) -> MagneticFieldBuilder {
        let b = MagneticFieldBuilder(widthCm: 10_000, heightCm: 1000, cellCm: 50)
        var x = 0.0
        while x < xMax { for k in 0..<10 { _ = b.add(position: Point2(x + Double(k) * 4, 500), feature: f(x + Double(k) * 4)) }; x += 50 }
        return b
    }

    private func run(name: String, xMax: Double, offset: Double, usable: Bool = true) -> LiveRunSamples {
        var samples: [(tMs: Int64, p: Point2, f: MagneticFeature)] = []
        var trackPts: [(tMs: Int64, p: Point2)] = []
        var i: Int64 = 0
        var x = 0.0
        while x < xMax {          // 50 Hz magnetometer, 1 m/s
            samples.append((i * 20, Point2(x, 500), f(x) + MagneticFeature(total: offset, vertical: offset, horizontal: offset)))
            if i % 5 == 0 { trackPts.append((i * 20, Point2(x, 500))) }
            x += 2; i += 1
        }
        let rep = LiveTrustReport(name: name, used: usable, reason: usable ? nil : "x", windows: 10, trustedWindows: 10, rejectedWindows: [:],
                                  verifiedWindows: 10, pathM: xMax / 100, trustedPathM: xMax / 100, samples: samples.count, droppedSpans: [])
        return LiveRunSamples(name: name, samples: samples, track: trackPts, ble: [], signs: [], report: rep)
    }

    func testMergeAlignsOffsetFillsNewCellsAndKeepsSurveyDominant() throws {
        let s = survey(xMax: 4000)
        let before = s.snapshot()
        let g = SessionQualityGate(tagPositions: [:])
        let (b, rep) = LiveFieldMerger().merge(survey: s, runs: [run(name: "ok", xMax: 6000, offset: 3)], gate: g)
        XCTAssertEqual(rep.runsUsed, 1)
        XCTAssertEqual(rep.runs[0].offset?[0] ?? 0, 3, accuracy: 0.1)
        XCTAssertGreaterThan(rep.cellsAdded, 20)             // 4000–6000 had no data before
        let after = b.snapshot()
        // Covered cells: the mean barely moves after offset alignment
        let k = try XCTUnwrap(s.cellIndex(Point2(1000, 500)))
        XCTAssertEqual(after.means[k * 3], before.means[k * 3], accuracy: 0.3)
        // New cells are filled with values close to the truth
        let kn = try XCTUnwrap(s.cellIndex(Point2(5000, 500)))
        XCTAssertGreaterThanOrEqual(after.counts[kn], 5)
        XCTAssertEqual(after.means[kn * 3], f(5010).total, accuracy: 1.5)
        // Survey data stays the main body: counts grow by at most half
        XCTAssertLessThanOrEqual(after.counts[k], before.counts[k] + before.counts[k] / 2 + 1)
    }

    func testMergeSkipsRunWithoutOverlapOrUntrusted() {
        let s = survey(xMax: 2000)
        let g = SessionQualityGate(tagPositions: [:])
        var far = run(name: "far", xMax: 3000, offset: 0)
        far.samples = far.samples.map { ($0.tMs, Point2($0.p.x + 5000, $0.p.y), $0.f) }
        far.track = far.track.map { ($0.tMs, Point2($0.p.x + 5000, $0.p.y)) }
        let bad = run(name: "bad", xMax: 3000, offset: 0, usable: false)
        let (_, rep) = LiveFieldMerger().merge(survey: s, runs: [far, bad], gate: g)
        XCTAssertEqual(rep.runsUsed, 0)
        XCTAssertEqual(rep.cellsAdded + rep.cellsUpdated, 0)
        XCTAssertTrue(rep.runs[0].reason?.contains("Not enough overlap") ?? false)
    }

    func testMergeRejectsRunWhoseFieldDoesNotMatch() {
        // Wrong position: field shape disagrees with the survey data
        let s = survey(xMax: 4000)
        var wrong = run(name: "wrong", xMax: 4000, offset: 0)
        wrong.samples = wrong.samples.map { ($0.tMs, Point2(4000 - $0.p.x, $0.p.y), $0.f) }
        let (_, rep) = LiveFieldMerger().merge(survey: s, runs: [wrong], gate: SessionQualityGate(tagPositions: [:]))
        XCTAssertEqual(rep.runsUsed, 0)
    }
}
