import XCTest
@testable import HPASSKit

final class SegmentedVectorMatcherTests: XCTestCase {
    private typealias Matcher = SegmentedVectorMatcher
    private let near = Matcher.Pose(endpoint: Point2(1200, 350), yawDeg: 0, scale: 1)
    private let far = Matcher.Pose(endpoint: Point2(1200, 1550), yawDeg: 0, scale: 1)
    private var horizontalSamples: [Matcher.Sample] {
        (0...4).map { .init(position: Point2(50 * Double($0), 0), field: SIMD3(12, 0, 30)) }
    }

    func testFixedTwoLegExampleMatchesLab() throws {
        // Same independent numerical fixture as the lab, including a non-axis-aligned turn.
        let xy = [Point2(10, 15), Point2(100, 15), Point2(160, 65), Point2(220, 80),
                  Point2(260, 140), Point2(280, 210), Point2(330, 280)]
        let samples = xy.enumerated().map { index, p -> Matcher.Sample in
            let i = Double(index)
            return .init(position: p, field: SIMD3(10 + i, 14 - i / 2, 30 + 2 * i))
        }
        let path = try XCTUnwrap(Matcher.Path(samples: samples, split: 3))
        let pose = Matcher.Pose(endpoint: Point2(1200, 730), yawDeg: 30, scale: 1.05)
        let correction = Matcher.Correction(yawDeg: -10, scale: 0.15)
        let expected: [(Double, Double, SIMD3<Double>)] = [
            (8, 3.537601310845918, SIMD3(-3.598680865678394, 3.060461680752964, 2.41073093896052)),
            (2, 4.167168594898535, SIMD3(-1.357061819803783, 1.154099475041788, 0.909086144949485))
        ]
        for (cap, score, bias) in expected {
            let loss = try XCTUnwrap(Matcher.evaluate(path: path, pose: pose, correction: correction,
                                                      biasCapUT: cap) { p in
                SIMD3(0.01 * p.x, 0.025 * p.y, 25 + 0.005 * p.x + 0.004 * p.y)
            })
            XCTAssertEqual(loss.scoreUT, score, accuracy: 1e-10)
            for axis in 0..<3 { XCTAssertEqual(loss.biasUT[axis], bias[axis], accuracy: 1e-10) }
            XCTAssertEqual(loss.biasLimited, cap == 2)
        }
    }

    private func strip(_ point: Point2) -> SIMD3<Double> {
        let x = point.x, y = point.y
        return SIMD3(15 + 1.5 * (7 * sin(x / 30) + 4 * cos(y / 50)),
                     17 + 1.5 * (6 * cos(x / 40) - 5 * sin(y / 50)),
                     38 + 1.5 * (5 * sin(y / 30) + 6 * cos(x / 50)))
    }

    private func observations(bent: Bool = false) -> [Matcher.Sample] {
        // Survey the older leg independently of the implementation under test.
        let theta = Double.pi / 18
        let c = cos(theta), s = sin(theta)
        let knot = Point2(375, 350)
        return (0...14).map { i in
            let position = Point2(150 + 75 * Double(i), 350)
            if !bent || i > 3 { return .init(position: position, field: strip(position)) }
            let d = (position.x - knot.x) * 1.15
            let field = strip(knot + Point2(c * d, s * d))
            let local = SIMD3(c * field.x + s * field.y, -s * field.x + c * field.y, field.z)
            return .init(position: position, field: local)
        }
    }

    func testRefinesBothLegsForEverySeedAndKeepsTheRecentFrame() throws {
        let samples = observations(bent: true)
        func field(_ p: Point2) -> SIMD3<Double>? { p.y > 900 ? SIMD3(0, 0, 75) : strip(p) }
        let rigid = try XCTUnwrap(Matcher.match(samples: samples, seeds: [near, far], field: field).estimate)
        XCTAssertEqual(rigid.loss.scoreUT, 1.737220207549584, accuracy: 1e-9)
        for seeds in [[far, near], [near, far]] {
            let result = Matcher.match(samples: samples, split: 3, seeds: seeds, field: field)
            let winner = try XCTUnwrap(result.estimate)
            XCTAssertEqual(seeds[winner.seedIndex], near)
            XCTAssertEqual(winner.pose, near)
            XCTAssertEqual(winner.correction, .init(yawDeg: 5, scale: 0.075))
            XCTAssertEqual(winner.loss.scoreUT, 1.259109683388878, accuracy: 1e-9)
            XCTAssertLessThan(winner.loss.scoreUT, rigid.loss.scoreUT)
            XCTAssertEqual(result.ranked.count, 2)
        }
    }

    func testRotatedCopyCannotResolveTheMirrorCorridor() {
        let opposite = Matcher.Pose(endpoint: Point2(200, 1550), yawDeg: 180, scale: 1)
        let samples = observations()
        let result = Matcher.match(samples: samples, split: 7, seeds: [near, opposite]) { p in
            guard p.y > 900 else { return self.strip(p) }
            let copy = self.strip(Point2(1400 - p.x, 1900 - p.y))
            return SIMD3(-copy.x, -copy.y, copy.z)
        }
        XCTAssertEqual(result.status, .ambiguous)
        XCTAssertNil(result.estimate)
        XCTAssertEqual(result.ranked.map(\.correction), [.zero, .zero])
        for fit in result.ranked { XCTAssertEqual(fit.loss.scoreUT, 0, accuracy: 1e-10) }
    }

    func testOppositeHeadingsAtTheSameEndpointCompeteDespiteADistantRival() {
        let endpoint = near.endpoint
        let opposite = Matcher.Pose(endpoint: endpoint, yawDeg: 180, scale: 1)
        func verticalField(_ x: Double) -> SIMD3<Double> {
            SIMD3(0, 0, 30 + 6 * cos((x - endpoint.x) / 40))
        }
        let samples = (0...14).map { i -> Matcher.Sample in
            let p = Point2(endpoint.x + 75 * Double(i - 14), endpoint.y)
            return .init(position: p, field: verticalField(p.x))
        }
        // The location-only coarse shortlist can omit the reverse approach.
        let hidden = Matcher.match(samples: samples, seeds: [near, far]) { p in
            p.y > 900 ? SIMD3(0, 0, 50) : verticalField(p.x)
        }
        XCTAssertEqual(hidden.status, .ambiguous)
        XCTAssertNil(hidden.estimate)
        for seeds in [[near, far, opposite], [opposite, far, near]] {
            let result = Matcher.match(samples: samples, seeds: seeds) { p in
                p.y > 900 ? SIMD3(0, 0, 50) : verticalField(p.x)
            }
            XCTAssertEqual(result.status, .ambiguous)
            XCTAssertNil(result.estimate)
            XCTAssertEqual(result.ranked.count, 3)
            XCTAssertEqual(result.ranked.last?.seedIndex, 1)
            for fit in result.ranked.prefix(2) {
                XCTAssertEqual(fit.pose.endpoint, endpoint)
                XCTAssertEqual(fit.loss.scoreUT, 0, accuracy: 1e-10)
            }
        }
    }

    func testDistantRivalThresholdIncludesExactly150Centimetres() {
        let cases: [(Double, Matcher.Status)] = [(149, .noRival), (150, .unique)]
        for (offset, status) in cases {
            let rival = Matcher.Pose(endpoint: near.endpoint + Point2(0, offset), yawDeg: 0, scale: 1)
            let result = Matcher.match(samples: horizontalSamples, seeds: [near, rival]) { p in
                if abs(p.y - 350) <= 10 { return SIMD3(12, 0, 30) }
                if abs(p.y - 500) <= 10 { return SIMD3(12, 0, 55) }
                return nil
            }
            XCTAssertEqual(result.status, status)
            XCTAssertEqual(result.ranked.count, 2)
            XCTAssertEqual(result.ranked.last?.pose, rival)
        }
    }

    func testBiasBoundaryDisqualifiesOnlyAnOtherwiseWinningEstimate() throws {
        func field(_ p: Point2) -> SIMD3<Double>? { SIMD3(12, 0, p.y > 900 ? 50 : 26) }
        let clipped = Matcher.match(samples: horizontalSamples, seeds: [near, far], biasCapUT: 2, field: field)
        XCTAssertEqual(clipped.status, .biasLimited)
        XCTAssertNil(clipped.estimate)
        XCTAssertTrue(try XCTUnwrap(clipped.ranked.first).loss.biasLimited)
        let cases: [(Double, Matcher.Status)] = [(3 + 0.5e-9, .biasLimited), (3 + 2e-9, .unique), (0, .unique)]
        for (cap, status) in cases {
            let result = Matcher.match(samples: horizontalSamples, seeds: [near, far], biasCapUT: cap, field: field)
            XCTAssertEqual(result.status, status)
            XCTAssertEqual(result.estimate != nil, status == .unique)
        }

        let tied = Matcher.match(samples: horizontalSamples, seeds: [near, far], biasCapUT: 0.2) { p in
            SIMD3(12, 0, p.y > 900 ? 29.5 : 30)
        }
        XCTAssertEqual(tied.status, .ambiguous)
        XCTAssertNil(tied.estimate)
        XCTAssertTrue(try XCTUnwrap(tied.ranked.last).loss.biasLimited)
    }

    func testUnknownRivalOrDuplicateCannotConfirm() {
        let samples = observations()
        let missing = Matcher.match(samples: samples, seeds: [near, far]) { p in
            if p.y > 900 && p.x < 450 { return nil }
            return self.strip(p)
        }
        XCTAssertEqual(missing.status, .incompleteCoverage)
        XCTAssertNil(missing.estimate)
        for seeds in [[near], [near, near]] {
            let result = Matcher.match(samples: samples, seeds: seeds) { self.strip($0) }
            XCTAssertEqual(result.status, .noRival)
            XCTAssertNil(result.estimate)
        }
        let poor = Matcher.match(samples: samples, seeds: [near, far]) { _ in SIMD3(0, 0, 85) }
        XCTAssertEqual(poor.status, .poorFit)
        XCTAssertNil(poor.estimate)
    }

    func testMotionKnotUsesSupportedTurnOrHalfDistance() {
        var samples = observations()
        XCTAssertEqual(Matcher.motionKnot(samples: samples), 7)
        for i in 5..<samples.count {
            samples[i] = .init(position: Point2(450, 350 + 75 * Double(i - 4)), field: samples[i].field)
        }
        XCTAssertEqual(Matcher.motionKnot(samples: samples), 4)
        XCTAssertNil(Matcher.motionKnot(samples: Array(samples.prefix(6))))
    }

    func testRejectsBeforeLookupWhenMissingOrOverBudget() {
        var samples = observations()
        func check(_ query: [Matcher.Sample], _ seeds: [Matcher.Pose], _ status: Matcher.Status) {
            let result = Matcher.match(samples: query, seeds: seeds) { _ in
                XCTFail("Rejected request must not sample the map")
                return nil
            }
            XCTAssertEqual(result.status, status)
            XCTAssertNil(result.estimate)
        }
        check(samples + samples, [near, far], .capacityExceeded)
        check(samples, Array(repeating: near, count: Matcher.maxSeeds + 1), .capacityExceeded)
        check(samples, [.init(endpoint: .zero, yawDeg: 0, scale: 0)], .invalidInput)
        check(Array(samples.prefix(4)), [near, far], .insufficientQuery)
        check(Array(repeating: samples[0], count: 7), [near, far], .insufficientQuery)
        var tail = samples
        tail[14] = .init(position: tail[14].position, field: nil)
        check(tail, [near, far], .insufficientQuery)
        for i in 1...3 { samples[i] = .init(position: samples[i].position, field: nil) }
        let boundary = Matcher.match(samples: samples, seeds: [near, far]) { p in
            p.y > 900 ? SIMD3(0, 0, 75) : self.strip(p)
        }
        XCTAssertEqual(boundary.status, .unique)
        samples[4] = .init(position: samples[4].position, field: nil)
        check(samples, [near, far], .insufficientQuery)
    }
}
