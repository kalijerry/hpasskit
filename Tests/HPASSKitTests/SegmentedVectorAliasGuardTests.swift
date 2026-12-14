import XCTest
@testable import HPASSKit

final class SegmentedVectorAliasGuardTests: XCTestCase {
    private typealias Matcher = SegmentedVectorMatcher

    private struct SurveyPoint {
        let position: Point2
        let vector: SIMD3<Double>
    }

    private let widthCm = 1250.0
    private let heightCm = 1000.0
    private let leadPose = Matcher.Pose(endpoint: Point2(400, 425), yawDeg: 0, scale: 1)
    private let knot = 3
    private let positions = [Point2(0, 0), Point2(75, 0), Point2(150, 0), Point2(225, 0),
                             Point2(225, 75), Point2(225, 150), Point2(225, 225)]
    private let vectors: [SIMD3<Double>] = [
        SIMD3(12, 4, 15), SIMD3(14, -4, 25), SIMD3(9, 11, 35), SIMD3(19, 2, 45),
        SIMD3(4, -18, 55), SIMD3(20, 1, 65), SIMD3(32, 11, 75)
    ]

    func testFindsRemoteCopyOutsideTheFiveSuppliedSeeds() throws {
        let reference = referenceSurvey(pose: leadPose, correction: .zero, vectors: vectors)
        let hidden = Point2(1000, 500)
        let rivals = [Point2(725, 350), Point2(400, 875), Point2(800, 875), Point2(1150, 875)]
        var survey = reference + copy(of: reference, from: leadPose.endpoint, to: hidden)
        for rival in rivals {
            survey += copy(of: reference, from: leadPose.endpoint, to: rival, bias: SIMD3(0, 0, 30))
        }
        let field = try makeField(survey)
        let samples = observations(vectors)
        let seeds = [leadPose] + rivals.map { Matcher.Pose(endpoint: $0, yawDeg: 0, scale: 1) }
        let shortlist = Matcher.match(samples: samples, split: knot, seeds: seeds, field: field.sample)
        XCTAssertEqual(shortlist.status, .unique)
        XCTAssertEqual(shortlist.ranked.count, 5)
        let lead = try XCTUnwrap(shortlist.estimate)
        XCTAssertEqual(lead.pose, leadPose)

        let path = try XCTUnwrap(Matcher.Path(samples: samples, split: knot))
        XCTAssertEqual(try makeGuard(field).check(path: path, lead: lead), .equivalent)
    }

    func testRotatesTheCorrectedTurnAndMapVectorsTogether() throws {
        let pose = Matcher.Pose(endpoint: leadPose.endpoint, yawDeg: 20, scale: 1.10)
        let correction = Matcher.Correction(yawDeg: 10, scale: 0.10)
        // The endpoint carries no heading information. Infer yaw from an interior patch.
        var turnVectors = vectors
        turnVectors[turnVectors.count - 1] = SIMD3(0, 0, 75)
        let reference = referenceSurvey(pose: pose, correction: correction, vectors: turnVectors)
        let remote = copy(of: reference, from: pose.endpoint, to: Point2(850, 550), yawDeg: 143)
        let field = try makeField(reference + remote)
        // The guard should use the survey vectors even when the observations and fitted bias differ.
        let bias = SIMD3<Double>(3, -2, 4)
        let lead = fit(pose: pose, correction: correction, bias: bias)
        let path = try XCTUnwrap(Matcher.Path(samples: observations(turnVectors.map { $0 + bias }), split: knot))
        XCTAssertEqual(try makeGuard(field).check(path: path, lead: lead), .equivalent)
    }

    func testFindsRightAngleCopyWithWeakHorizontalField() throws {
        let weak = vectors.map { SIMD3($0.x / 100, $0.y / 100, $0.z) }
        let reference = referenceSurvey(pose: leadPose, correction: .zero, vectors: weak)
        let remote = copy(of: reference, from: leadPose.endpoint, to: Point2(800, 550), yawDeg: 90)
        let field = try makeField(reference + remote)
        let path = try XCTUnwrap(Matcher.Path(samples: observations(weak), split: knot))
        XCTAssertEqual(try makeGuard(field).check(path: path, lead: fit(pose: leadPose)), .equivalent)
    }

    func testRejectsRemoteEndpointMatchWhenTheEarlierSamplesDiffer() throws {
        let reference = referenceSurvey(pose: leadPose, correction: .zero, vectors: vectors)
        var remote = copy(of: reference, from: leadPose.endpoint, to: Point2(1000, 500))
        remote[0] = SurveyPoint(position: remote[0].position, vector: remote[0].vector + SIMD3(0, 0, 20))
        let field = try makeField(reference + remote)
        let path = try XCTUnwrap(Matcher.Path(samples: observations(vectors), split: knot))
        XCTAssertEqual(try makeGuard(field).check(path: path, lead: fit(pose: leadPose)), .noCopyFound)
    }

    func testDoesNotApplySensorBiasToRemoteSurvey() throws {
        let reference = referenceSurvey(pose: leadPose, correction: .zero, vectors: vectors)
        let bias = SIMD3<Double>(0, 0, 2)
        let remote = copy(of: reference, from: leadPose.endpoint, to: Point2(1000, 500), bias: bias)
        let field = try makeField(reference + remote)
        let path = try XCTUnwrap(Matcher.Path(samples: observations(vectors.map { $0 + bias }), split: knot))
        let lead = fit(pose: leadPose, bias: bias)
        XCTAssertEqual(try makeGuard(field).check(path: path, lead: lead), .noCopyFound)
    }

    func testReferenceCoverageIsRequiredAndRemoteGapSkipsTheCandidate() throws {
        let reference = referenceSurvey(pose: leadPose, correction: .zero, vectors: vectors)
        let remote = copy(of: reference, from: leadPose.endpoint, to: Point2(1000, 500))
        let path = try XCTUnwrap(Matcher.Path(samples: observations(vectors), split: knot))
        let lead = fit(pose: leadPose)

        let missingRemote = try makeGuard(makeField(reference + Array(remote.dropFirst())))
        XCTAssertEqual(missingRemote.check(path: path, lead: lead), .noCopyFound)

        let missingReference = try makeGuard(makeField(Array(reference.dropFirst()) + remote))
        XCTAssertEqual(missingReference.check(path: path, lead: lead), .incompleteCoverage)

        var samples = observations(vectors)
        samples[0] = Matcher.Sample(position: positions[0], field: nil)
        let pathWithoutFirstMagneticSample = try XCTUnwrap(Matcher.Path(samples: samples, split: knot))
        XCTAssertEqual(missingReference.check(path: pathWithoutFirstMagneticSample, lead: lead), .equivalent)
    }

    func testSampleBudgetIncludesReferenceAndCandidateLookups() throws {
        let reference = referenceSurvey(pose: leadPose, correction: .zero, vectors: vectors)
        let remote = copy(of: reference, from: leadPose.endpoint, to: Point2(1000, 500))
        let guarder = try makeGuard(makeField(reference + remote))
        let path = try XCTUnwrap(Matcher.Path(samples: observations(vectors), split: knot))
        let lead = fit(pose: leadPose)
        for budget in [0, vectors.count - 1, vectors.count] {
            XCTAssertEqual(guarder.check(path: path, lead: lead, sampleBudget: budget), .budgetExceeded)
        }
        XCTAssertEqual(guarder.check(path: path, lead: lead), .equivalent)
    }

    func testDistanceAndRMSBoundariesAndSubpatchRefinement() throws {
        let samples = (0..<5).map { i in
            Matcher.Sample(position: Point2(25 + 50 * Double(i), 25), field: SIMD3(0, 0, 30 + 10 * Double(i)))
        }
        let path = try XCTUnwrap(Matcher.Path(samples: samples, split: nil))
        let lead = fit(pose: .init(endpoint: Point2(225, 25), yawDeg: 0, scale: 1))

        // Only two lines of five isolated 12.5 cm patches have support. The
        // vertical steps identify each point, so no other translation can win.
        func check(row: Int, residual: Double, ramp: Bool = false) throws -> SegmentedVectorAliasGuard.Verdict {
            var nodes = Array(repeating: SIMD3<Double>.zero, count: 20 * 16)
            var supported = Array(repeating: false, count: 19 * 15)
            for i in samples.indices {
                let base = try XCTUnwrap(samples[i].field)
                let x = 1 + 4 * i
                for y in [1, row] {
                    supported[y * 19 + x] = true
                    for dy in 0...1 {
                        let index = (y + dy) * 20 + x
                        let error: SIMD3<Double> = ramp ? SIMD3(0, 0, dy == 0 ? -7.5 : 2.5) : SIMD3(repeating: residual)
                        let value = y == 1 ? base : base + error
                        nodes[index] = value
                        nodes[index + 1] = value
                    }
                }
            }
            let field = try XCTUnwrap(SegmentedVectorField(columns: 20, rows: 16, nodes: nodes, supported: supported))
            let guardrail = try XCTUnwrap(SegmentedVectorAliasGuard(field: field, widthCm: 250, heightCm: 200))
            return guardrail.check(path: path, lead: lead)
        }

        XCTAssertEqual(try check(row: 12, residual: 0), .noCopyFound) // 137.5 cm before refinement
        XCTAssertEqual(try check(row: 13, residual: 0.5), .equivalent) // exactly 150 cm and 0.5 µT RMS
        XCTAssertEqual(try check(row: 13, residual: 0.5001), .noCopyFound)
        // At the patch centre the RMS is 2.5 / sqrt(3) µT. Move 3.125 cm to match it exactly.
        XCTAssertEqual(try check(row: 13, residual: 0, ramp: true), .equivalent)
    }

    private func observations(_ values: [SIMD3<Double>]) -> [Matcher.Sample] {
        zip(positions, values).map { Matcher.Sample(position: $0.0, field: $0.1) }
    }

    private func fit(pose: Matcher.Pose, correction: Matcher.Correction = .zero,
                     bias: SIMD3<Double> = .zero) -> Matcher.Fit {
        Matcher.Fit(seedIndex: 0, pose: pose, correction: correction,
                    loss: Matcher.Loss(scoreUT: 0, biasUT: bias, biasLimited: false))
    }

    private func referenceSurvey(pose: Matcher.Pose, correction: Matcher.Correction,
                                 vectors: [SIMD3<Double>]) -> [SurveyPoint] {
        let end = positions[positions.count - 1]
        let joint = positions[knot]
        let jointInMap = pose.endpoint + rotate(joint - end, yawDeg: pose.yawDeg) * pose.scale
        return positions.enumerated().map { index, position in
            let mapped: Point2
            if index <= knot {
                mapped = jointInMap + rotate(position - joint, yawDeg: pose.yawDeg + correction.yawDeg)
                    * (pose.scale + correction.scale)
            } else {
                mapped = pose.endpoint + rotate(position - end, yawDeg: pose.yawDeg) * pose.scale
            }
            return SurveyPoint(position: mapped, vector: vectors[index])
        }
    }

    private func copy(of survey: [SurveyPoint], from source: Point2, to endpoint: Point2,
                      yawDeg: Double = 0, bias: SIMD3<Double> = .zero) -> [SurveyPoint] {
        survey.map { sample in
            let horizontal = rotate(Point2(sample.vector.x, sample.vector.y), yawDeg: yawDeg)
            let position = endpoint + rotate(sample.position - source, yawDeg: yawDeg)
            return SurveyPoint(position: position, vector: SIMD3(horizontal.x, horizontal.y, sample.vector.z) + bias)
        }
    }

    private func rotate(_ point: Point2, yawDeg: Double) -> Point2 {
        let radians = yawDeg * Double.pi / 180
        let c = cos(radians), s = sin(radians)
        return Point2(c * point.x - s * point.y, s * point.x + c * point.y)
    }

    private func makeField(_ survey: [SurveyPoint]) throws -> SegmentedVectorField {
        let patchCm = 12.5
        let columns = Int(widthCm / patchCm), rows = Int(heightCm / patchCm)
        var nodes = Array(repeating: SIMD3<Double>.zero, count: columns * rows)
        var supported = Array(repeating: false, count: (columns - 1) * (rows - 1))
        for sample in survey {
            // A 3×3 patch island keeps the fixture supported across patch boundaries.
            let column = Int(floor(sample.position.x / patchCm - 0.5))
            let row = Int(floor(sample.position.y / patchCm - 0.5))
            for y in (row - 1)...(row + 2) {
                for x in (column - 1)...(column + 2) {
                    nodes[y * columns + x] = sample.vector
                }
            }
            for y in (row - 1)...(row + 1) {
                for x in (column - 1)...(column + 1) {
                    supported[y * (columns - 1) + x] = true
                }
            }
        }
        return try XCTUnwrap(SegmentedVectorField(columns: columns, rows: rows, nodes: nodes, supported: supported))
    }

    private func makeGuard(_ field: SegmentedVectorField) throws -> SegmentedVectorAliasGuard {
        try XCTUnwrap(SegmentedVectorAliasGuard(field: field, widthCm: widthCm, heightCm: heightCm))
    }
}
