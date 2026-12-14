import XCTest
@testable import HPASSKit

final class SegmentedVectorLossTests: XCTestCase {
    private let pose = SegmentedVectorMatcher.Pose(endpoint: Point2(1_000, 1_000), yawDeg: 0, scale: 1)

    private func path(_ fields: [SIMD3<Double>?], split: Int? = nil) throws -> SegmentedVectorMatcher.Path {
        let samples = fields.enumerated().map { index, field in
            SegmentedVectorMatcher.Sample(position: Point2(100 * Double(index - fields.count + 1), 0), field: field)
        }
        return try XCTUnwrap(SegmentedVectorMatcher.Path(samples: samples, split: split))
    }

    func testRidgeUsesOneBiasAcrossAllObservationsAndAveragesAllThreeAxes() throws {
        let path = try path([SIMD3(6, -8, 12), SIMD3(2, -8, 12)])
        let fitted = try XCTUnwrap(SegmentedVectorMatcher.evaluate(path: path, pose: pose, correction: .zero,
                                                                   biasCapUT: 20) { _ in .zero })
        XCTAssertEqual(fitted.biasUT, SIMD3(3, -6, 9))
        XCTAssertEqual(fitted.scoreUT, Double(20).squareRoot(), accuracy: 1e-12)
        XCTAssertFalse(fitted.biasLimited)

        let uncorrected = try XCTUnwrap(SegmentedVectorMatcher.evaluate(path: path, pose: pose, correction: .zero,
                                                                        biasCapUT: 0) { _ in .zero })
        XCTAssertEqual(uncorrected.biasUT, .zero)
        XCTAssertEqual(uncorrected.scoreUT, Double(76).squareRoot(), accuracy: 1e-12)
        XCTAssertFalse(uncorrected.biasLimited)
    }

    func testBiasCapIsAppliedToTheVectorLength() throws {
        let path = try path([SIMD3(14, 28, 38), SIMD3(14, 28, 38)])
        let loss = try XCTUnwrap(SegmentedVectorMatcher.evaluate(path: path, pose: pose, correction: .zero,
                                                                 biasCapUT: 3) { _ in SIMD3(10, 20, 30) })
        XCTAssertEqual(loss.biasUT.x, 1, accuracy: 1e-12)
        XCTAssertEqual(loss.biasUT.y, 2, accuracy: 1e-12)
        XCTAssertEqual(loss.biasUT.z, 2, accuracy: 1e-12)
        XCTAssertEqual(loss.scoreUT, Double(28).squareRoot(), accuracy: 1e-12)
        XCTAssertTrue(loss.biasLimited)
    }

    func testOldSegmentCorrectionsEachAddTheirOwnPenalty() throws {
        let field = SIMD3<Double>(0, 0, 30)
        let path = try path([field, field, field, field], split: 1)
        let cases: [(SegmentedVectorMatcher.Correction, Double)] = [
            (.init(yawDeg: 5, scale: 0), 0.5),
            (.init(yawDeg: 0, scale: -0.075), 0.5),
            (.init(yawDeg: 5, scale: -0.075), Double(0.5).squareRoot())
        ]
        for (correction, expected) in cases {
            let loss = try XCTUnwrap(SegmentedVectorMatcher.evaluate(path: path, pose: pose, correction: correction,
                                                                     biasCapUT: 8) { _ in field })
            XCTAssertEqual(loss.scoreUT, expected, accuracy: 1e-12)
            XCTAssertEqual(loss.biasUT, .zero)
        }
    }

    func testRejectsInvalidCapAndAnyUnsupportedObservation() throws {
        let path = try path([SIMD3(1, 2, 3), SIMD3(1, 2, 3)])
        for cap in [-1.0, .infinity, .nan] {
            XCTAssertNil(SegmentedVectorMatcher.evaluate(path: path, pose: pose, correction: .zero,
                                                        biasCapUT: cap) { _ in .zero })
        }
        XCTAssertNil(SegmentedVectorMatcher.evaluate(path: path, pose: pose, correction: .zero, biasCapUT: 8) {
            $0 == self.pose.endpoint ? SIMD3(1, 2, 3) : nil
        })
        XCTAssertNil(SegmentedVectorMatcher.evaluate(path: path, pose: pose, correction: .zero, biasCapUT: 8) {
            _ in SIMD3(1, .infinity, 3)
        })
    }

    func testMagneticHolesAreSkippedAndAnEmptyLossAbstains() throws {
        let observation = SIMD3<Double>(1, 2, 3)
        let partial = try path([nil, observation])
        let loss = try XCTUnwrap(SegmentedVectorMatcher.evaluate(path: partial, pose: pose, correction: .zero,
                                                                 biasCapUT: 8) { position in
            position == self.pose.endpoint ? observation : nil
        })
        XCTAssertEqual(loss.scoreUT, 0)

        let empty = try path([nil, nil])
        XCTAssertNil(SegmentedVectorMatcher.evaluate(path: empty, pose: pose, correction: .zero, biasCapUT: 8) {
            _ in observation
        })
    }

    func testLargeFiniteVarianceSurvivesAndOverflowAbstains() throws {
        let magnitude = 1.5e154
        let large = try path([SIMD3(magnitude, 0, 0), SIMD3(-magnitude, 0, 0)])
        let finite = try XCTUnwrap(SegmentedVectorMatcher.evaluate(path: large, pose: pose, correction: .zero,
                                                                   biasCapUT: 8) { _ in .zero })
        XCTAssertEqual(finite.scoreUT / magnitude, 1 / Double(3).squareRoot(), accuracy: 1e-12)
        XCTAssertEqual(finite.biasUT, .zero)

        let overflow = try path([SIMD3(.greatestFiniteMagnitude, 0, 0)])
        XCTAssertNil(SegmentedVectorMatcher.evaluate(path: overflow, pose: pose, correction: .zero,
                                                    biasCapUT: 8) { _ in .zero })
        XCTAssertNil(SegmentedVectorMatcher.evaluate(path: overflow, pose: pose, correction: .zero,
                                                    biasCapUT: 8) { _ in SIMD3(-.greatestFiniteMagnitude, 0, 0) })
    }
}
