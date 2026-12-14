import XCTest
@testable import HPASSKit

final class VectorPredictiveLossTests: XCTestCase {
    func testSingleHypothesisMatchesTheThreeAxisRMSForEverySubset() throws {
        let actual = try XCTUnwrap(VectorPredictiveLoss.scores(energy: [[3, 12, 27]], prior: [7]))
        let expected = [42.0 / 9, 39.0 / 6, 30.0 / 6, 15.0 / 6].map { $0.squareRoot() }
        XCTAssertEqual(actual.count, expected.count)
        for (result, reference) in zip(actual, expected) {
            XCTAssertEqual(result, reference, accuracy: 1e-12)
        }
        XCTAssertEqual(VectorPredictiveLoss.scores(energy: [[12]], prior: [1]), [2])
    }

    func testZeroWeightAndHypothesisOrderDoNotChangeTheResults() throws {
        let source = [[0.0, 21, 4], [15, 3, 8], [6, 12, 5]]
        let weights = [0.2, 0.7, 3.2]
        let original = try XCTUnwrap(VectorPredictiveLoss.scores(energy: source, prior: weights))
        let reordered = try XCTUnwrap(VectorPredictiveLoss.scores(energy: [source[2], source[0], source[1], [0, 0, 0]],
                                                                 prior: [weights[2], weights[0], weights[1], 0]))
        XCTAssertEqual(original.count, reordered.count)
        for (direct, permuted) in zip(original, reordered) {
            XCTAssertEqual(direct, permuted, accuracy: 1e-12)
        }
        XCTAssertEqual(VectorPredictiveLoss.scores(energy: [[3, 12], [0, 0]], prior: [2, 0]),
                       VectorPredictiveLoss.scores(energy: [[3, 12]], prior: [1]))
    }

    func testAlternatingLocalWinnersCannotExplainTheSequence() throws {
        let energy = [[0.0, 90, 0, 90], [90, 0, 90, 0]]
        let result = try XCTUnwrap(VectorPredictiveLoss.scores(energy: energy, prior: [1, 1]))
        XCTAssertEqual(result.count, 5)
        XCTAssertEqual(result[0], Double(15).squareRoot(), accuracy: 1e-12)
        let reduced = ((90 - 18 * log((1 + exp(-5.0)) / 2)) / 9).squareRoot()
        for value in result.dropFirst() {
            XCTAssertEqual(value, reduced, accuracy: 1e-12)
        }
    }

    func testDeletingASpikePreservesTheRemainingEnergy() throws {
        let energy = [[3.0, 1e280, 12], [3, 1e280, 12]]
        let result = try XCTUnwrap(VectorPredictiveLoss.scores(energy: energy, prior: [3, 1]))
        XCTAssertEqual(result.count, 4)
        XCTAssertGreaterThan(result[0], 1e139)
        XCTAssertEqual(result[2], Double(2.5).squareRoot(), accuracy: 1e-12)
        XCTAssertGreaterThan(result[1], 1e139)
        XCTAssertGreaterThan(result[3], 1e139)
    }

    func testExtremeCostsAndVeryFlatLikelihoodRemainFinite() throws {
        let large = try XCTUnwrap(VectorPredictiveLoss.scores(energy: [[1e300], [1.1e300]], prior: [1, 2]))
        XCTAssertEqual(large.count, 1)
        XCTAssertEqual(large[0] / 1e150, 1 / Double(3).squareRoot(), accuracy: 1e-12)
        let flat = try XCTUnwrap(VectorPredictiveLoss.scores(energy: [[0], [12]], prior: [1, 1], sigmaUT: 1e150))
        XCTAssertEqual(flat[0], Double(2).squareRoot(), accuracy: 1e-12)
    }

    func testRejectsInvalidShapesWeightsAndEnergies() {
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [], prior: []))
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [[]], prior: [1]))
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [[0], [0, 0]], prior: [1, 1]))
        XCTAssertNil(VectorPredictiveLoss.scores(energy: Array(repeating: [0], count: 10),
                                                 prior: Array(repeating: 1, count: 10)))
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [Array(repeating: 0, count: 13)], prior: [1]))
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [[0]], prior: [1, 1]))
        for invalid in [-1.0, .nan, .infinity] {
            XCTAssertNil(VectorPredictiveLoss.scores(energy: [[0], [invalid]], prior: [1, 0]))
            XCTAssertNil(VectorPredictiveLoss.scores(energy: [[0]], prior: [invalid]))
        }
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [[0], [0]], prior: [0, 0]))
    }

    func testRejectsOverflowAndInvalidSigma() {
        let largest = Double.greatestFiniteMagnitude
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [[largest, largest]], prior: [1]))
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [[0, 0], [largest, largest]], prior: [1, 0]))
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [[0], [1]], prior: [largest, largest]))
        XCTAssertNil(VectorPredictiveLoss.scores(energy: [[0], [largest]], prior: [1, 1], sigmaUT: 0.01))
        for invalid in [-1.0, 0, .nan, .infinity, .leastNonzeroMagnitude, largest] {
            XCTAssertNil(VectorPredictiveLoss.scores(energy: [[0]], prior: [1], sigmaUT: invalid))
        }
    }
}
