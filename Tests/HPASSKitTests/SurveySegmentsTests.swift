import XCTest
@testable import HPASSKit

final class SurveySegmentsTests: XCTestCase {
    /// Synthetic field: |B| and Bz vary on a 1–2 m scale (same as SessionRegistrationTests)
    private func field(_ p: Point2) -> (t: Double, v: Double) {
        (45 + 6 * sin(p.x / 70) + 5 * cos(p.y / 55) + 3 * sin((p.x - p.y) / 90), 30 + 4 * cos(p.x / 60 + p.y / 110))
    }

    /// An L: 12 m right, then 8 m down (10 Hz, 1 m/s)
    private func lTrack(t0: Int64 = 0) -> [(tMs: Int64, p: Point2)] {
        var out: [(tMs: Int64, p: Point2)] = []
        var t = t0
        for i in 0...120 { out.append((t, Point2(200 + Double(i) * 10, 300))); t += 100 }
        for i in 1...80 { out.append((t, Point2(1400, 300 + Double(i) * 10))); t += 100 }
        return out
    }

    func testSplitsAtTurnAndKeepsMinimumLength() {
        let spans = SurveySegments.split(lTrack())
        XCTAssertEqual(spans.count, 2, "\(spans)")
        XCTAssertEqual(spans[0].lengthCm, 1200, accuracy: 60)
        XCTAssertEqual(spans[1].lengthCm, 800, accuracy: 60)
        XCTAssertEqual(spans[0].t1Ms, spans[1].t0Ms)
    }

    func testSplitsLongStraightWalk() {
        let track = (0...500).map { (tMs: Int64($0) * 100, p: Point2(100 + Double($0) * 10, 200)) }   // 50 m
        let spans = SurveySegments.split(track)
        XCTAssertEqual(spans.count, 3)
        XCTAssertTrue(spans.allSatisfy { $0.lengthCm <= 2000 })
    }

    private func piece(_ id: String, _ pts: [Point2], shift: Point2 = .zero, offset: Double = 0, noise: Double = 0, seed: UInt64 = 1) -> SurveySegments.Piece {
        var g = SplitMix(seed)
        return .init(id: id, session: id, samples: pts.map { p in
            let f = field(p)
            let q = Point2(p.x + shift.x, p.y + shift.y)
            return (q, f.t + offset + noise * g.gauss(), f.v + offset + noise * g.gauss())
        }, deleted: false)
    }

    private var corridor: [Point2] { (0...60).map { Point2(300 + Double($0) * 25, 500) } }   // 15 m, one every 25 cm

    func testLonePathIsGrayAndConsistentPairIsGreen() {
        let one = SurveySegments.consistency([piece("a", corridor)])
        XCTAssertEqual(one[0].grade, .gray)
        let two = SurveySegments.consistency([piece("a", corridor, noise: 0.5, seed: 1), piece("b", corridor, offset: 0.3, noise: 0.5, seed: 2)])
        XCTAssertEqual(two.map(\.grade), [.green, .green], "\(two)")
    }

    func testMisplacedSecondPathTurnsBothNonGreenAndThirdPathSingsOutCulprit() {
        // The second pass is drawn 1.5 m off (along the corridor): the two passes disagree
        let a = piece("a", corridor, noise: 0.3, seed: 1)
        let bad = piece("b", corridor, shift: Point2(150, 0), noise: 0.3, seed: 2)
        let two = SurveySegments.consistency([a, bad])
        XCTAssertTrue(two.allSatisfy { $0.grade == .red || $0.grade == .yellow }, "\(two)")
        // A third pass agrees with a: a, c back to green, b stays red, with a suggestion to move it back about 1.5 m
        let c = piece("c", corridor, noise: 0.3, seed: 3)
        let three = SurveySegments.consistency([a, bad, c])
        XCTAssertEqual(three[0].grade, .green, "\(three[0])")
        XCTAssertEqual(three[2].grade, .green, "\(three[2])")
        XCTAssertEqual(three[1].grade, .red, "\(three[1])")
        XCTAssertEqual(three[1].suggestDx ?? 0, -150, accuracy: 30)
        XCTAssertEqual(three[1].suggestDy ?? 0, 0, accuracy: 30)
        XCTAssertNotNil(three[1].conflicts["a"])
    }

    func testTieBreakBlamesPathFartherFromTruthPoint() {
        var a = piece("a", corridor, noise: 0.3, seed: 1); a.driftM = 3
        var b = piece("b", corridor, shift: Point2(150, 0), noise: 0.3, seed: 2); b.driftM = 40
        let r = SurveySegments.consistency([a, b])
        XCTAssertEqual(r[0].likelyWrong, false, "\(r[0])")
        XCTAssertEqual(r[1].likelyWrong, true, "\(r[1])")
        b.driftM = 6   // less than 5 m apart: indistinguishable
        XCTAssertNil(SurveySegments.consistency([a, b])[1].likelyWrong)
    }

    func testFlatFieldOverlapIsGrayNotGreen() {
        // Nearly flat field (only a gentle slope): two passes agree, but shifting 75 cm agrees just as well, unverifiable → gray (flat), not green
        func flat(_ id: String, seed: UInt64) -> SurveySegments.Piece {
            var g = SplitMix(seed)
            return .init(id: id, session: id, samples: corridor.map { p in (p, 45 + 0.002 * p.x + 0.3 * g.gauss(), 30 + 0.3 * g.gauss()) }, deleted: false)
        }
        let r = SurveySegments.consistency([flat("a", seed: 1), flat("b", seed: 2)])
        XCTAssertEqual(r.map(\.grade), [.gray, .gray], "\(r)")
        XCTAssertEqual(r[0].flat, true)
        XCTAssertNotNil(r[0].residualUT, "there is overlap and a residual, it just cannot be verified")
        XCTAssertEqual(r[0].verifiableM ?? -1, 0, accuracy: 0.01)
        // Undulating field: the same two passes are green, and the verifiable overlap is the whole segment
        let ok = SurveySegments.consistency([piece("a", corridor, noise: 0.3, seed: 1), piece("b", corridor, noise: 0.3, seed: 2)])
        XCTAssertEqual(ok.map(\.grade), [.green, .green], "\(ok)")
        XCTAssertNil(ok[0].flat)
        XCTAssertGreaterThan(ok[0].verifiableM ?? 0, 10)
    }

    func testSuggestionWithheldWhenBestFitIsAmbiguous() {
        // A field with a 1 m period along the corridor: the pass shifted 1.5 m disagrees (anti-phase), but shifting back 0.5 m or 1.5 m is equally good → no shift suggestion
        func periodic(_ id: String, shift: Double, seed: UInt64) -> SurveySegments.Piece {
            var g = SplitMix(seed)
            return .init(id: id, session: id, samples: corridor.map { p in
                (Point2(p.x + shift, p.y), 45 + 6 * sin(2 * .pi * p.x / 100) + 0.2 * g.gauss(), 30 + 4 * cos(2 * .pi * p.x / 100) + 0.2 * g.gauss())
            }, deleted: false)
        }
        let r = SurveySegments.consistency([periodic("a", shift: 0, seed: 1), periodic("b", shift: 150, seed: 2), periodic("c", shift: 0, seed: 3)])
        XCTAssertTrue(r[1].grade == .red || r[1].grade == .yellow, "\(r[1])")
        XCTAssertNil(r[1].suggestDx, "minimum not unique, no suggestion expected: \(r[1])")
    }

    func testDeletedPieceIsNotAReference() {
        var bad = piece("b", corridor, shift: Point2(150, 0))
        bad.deleted = true
        let r = SurveySegments.consistency([piece("a", corridor), bad])
        XCTAssertEqual(r[0].grade, .gray, "deleted segments cannot serve as reference")
    }

    func testEditApplyAndInverse() {
        let e = SurveySegments.Edit(session: "s", t0Ms: 0, t1Ms: 10, dx: 30, dy: -20, rotDeg: 12, pivotX: 100, pivotY: 50)
        let p = Point2(321, 654)
        let q = e.inverse(e.apply(p))
        XCTAssertEqual(q.x, p.x, accuracy: 1e-6); XCTAssertEqual(q.y, p.y, accuracy: 1e-6)
        let set = SurveySegments.EditSet(edits: [e, .init(session: "s", t0Ms: 20, t1Ms: 30, deleted: true)])
        let se = set.session("s")!
        XCTAssertNotNil(se.pinned(5)); XCTAssertNil(se.pinned(25)); XCTAssertTrue(se.deleted(25)); XCTAssertFalse(se.deleted(5))
        XCTAssertNil(set.session("other"))
        // The dashboard's stored format: no version, unrotated segments have no rotDeg
        let j = #"{"edits":[{"session":"s","t0Ms":1,"t1Ms":9,"dx":5,"dy":6},{"session":"s","t0Ms":10,"t1Ms":20,"deleted":true}]}"#
        let d = try! SurveySegments.EditSet.load(Data(j.utf8))
        XCTAssertEqual(d.edits.count, 2); XCTAssertEqual(d.edits[0].rotDeg, 0); XCTAssertTrue(d.edits[1].isDeleted)
    }
}

/// Reproducible random numbers (for tests)
private struct SplitMix {
    var s: UInt64
    init(_ seed: UInt64) { s = seed }
    mutating func next() -> Double {
        s &+= 0x9E3779B97F4A7C15
        var z = s
        z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9
        z = (z ^ (z >> 27)) &* 0x94D049BB133111EB
        return Double((z ^ (z >> 31)) >> 11) / Double(1 << 53)
    }
    mutating func gauss() -> Double { (-2 * log(max(next(), 1e-12))).squareRoot() * cos(2 * .pi * next()) }
}
