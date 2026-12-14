import XCTest
@testable import HPASSKit

final class VectorModeFitTests: XCTestCase {
    private typealias Fit = VectorModeFit.Fit
    private typealias Sample = VectorModeFit.Sample
    private typealias Correction = SegmentedVectorMatcher.Correction

    private let oldCorrection = Correction(yawDeg: 8, scale: 0.05)

    private func fit(_ index: Int, x: Double = 300, y: Double = 100, yaw: Double = 0, scale: Double = 1,
                     score: Double = 4.5, bias: SIMD3<Double> = .zero) -> Fit {
        Fit(seedIndex: index, pose: .init(endpoint: Point2(x, y), yawDeg: yaw, scale: scale),
            correction: oldCorrection, loss: .init(scoreUT: score, biasUT: bias, biasLimited: false))
    }

    private func fingerprint(_ index: Double) -> SIMD3<Double> {
        SIMD3(10 + 2 * index, 20 - index, 40 + 3 * index)
    }

    private func samples(count: Int = 6, spacing: Double = 20) -> [Sample] {
        (0..<count).map { index in
            Sample(position: Point2(Double(index) * spacing, 0), field: fingerprint(Double(index)))
        }
    }

    private func field(_ point: Point2) -> SIMD3<Double> {
        let left = point.x < 450
        let start = left ? 200.0 : 550.0
        let penalty = point.y == 100 ? 8.0 : (left ? 2.0 : 0.0)
        return fingerprint((point.x - start) / 20) + SIMD3(penalty, 0, 0)
    }

    func testTakesFirstEightDistinctSpatialRepresentativesInInputOrder() {
        let fits = [fit(0, x: 0), fit(1, x: 150), fit(2, x: 151), fit(3, x: 301), fit(4, x: 302)] +
            (5...11).map { fit($0, x: 302 + Double($0 - 4) * 151) }
        let fitter = VectorModeFit(field: { _ in
            XCTFail("insufficient history")
            return nil
        }, allows: { _, _ in true })
        let modes = fitter.select(samples: [], fits: fits)
        XCTAssertEqual(modes.map(\.raw.seedIndex), [0, 2, 4, 5, 6, 7, 8, 9])
        XCTAssertEqual(modes.map(\.local.seedIndex), modes.map(\.raw.seedIndex))
        XCTAssertTrue(modes.allSatisfy { $0.local.correction == oldCorrection })
    }

    func testChecksWholePoolBeforeScoringAndScoresEachFitOnce() {
        let constant = fingerprint(2.5)
        var sampled = 0
        let fitter = VectorModeFit(field: { _ in
            sampled += 1
            return constant
        }, allows: { _, _ in true })
        let fits = (0..<64).map { fit($0, x: 300 + 151 * Double($0)) }
        let history = samples()
        XCTAssertTrue(fitter.select(samples: history, fits: []).isEmpty)
        XCTAssertTrue(fitter.select(samples: history, fits: fits + [fit(64)]).isEmpty)
        for invalid in [fit(64, x: .infinity), fit(64, yaw: .nan), fit(64, scale: 0.49),
                        fit(64, score: -.infinity), fit(64, score: -0.1), fit(64, bias: SIMD3(0, .nan, 0))] {
            XCTAssertTrue(fitter.select(samples: history, fits: [fits[0], invalid]).isEmpty)
        }
        XCTAssertEqual(sampled, 0)
        let modes = fitter.select(samples: history, fits: fits)
        XCTAssertEqual(sampled, fits.count * history.count)
        XCTAssertEqual(modes.count, 8)
        XCTAssertTrue(modes.allSatisfy { $0.local.correction == .zero })
    }

    func testReestimatesEveryModeAgainstTheSameWindow() {
        let fitter = VectorModeFit(field: field, allows: { _, _ in true })
        let fits = [fit(0), fit(1, y: 120), fit(2, x: 650), fit(3, x: 650, y: 120)]
        let modes = fitter.select(samples: samples(), fits: fits)
        XCTAssertEqual(modes.map(\.raw.seedIndex), [0, 2])
        XCTAssertEqual(modes.map(\.local.seedIndex), [1, 3])
        XCTAssertEqual(modes.map(\.raw.loss.scoreUT), [4.5, 4.5])
        XCTAssertEqual(modes.map(\.local.correction), [.zero, .zero])
        XCTAssertEqual(modes.first?.local.loss.biasUT, SIMD3(-1.5, 0, 0))
        XCTAssertEqual(modes.last?.local.loss.scoreUT, 0)
    }

    func testRotatesMagneticVectorsAndComputesABoundedBiasInTheMapFrame() throws {
        let observedBias = SIMD3(4.0, -2.0, 3.0)
        let history = (0..<6).map { index in
            let observed = fingerprint(Double(index)) + observedBias
            return Sample(position: Point2(Double(index) * 20, 0),
                          field: SIMD3(observed.y, -observed.x, observed.z))
        }
        let fitter = VectorModeFit(field: { point in
            guard abs(point.x - 600) < 1e-9 else { return nil }
            return self.fingerprint((point.y - 375) / 25)
        }, allows: { _, _ in true })
        let candidate = fit(1, x: 600, y: 500, yaw: 450, scale: 1.25)
        let raw = fit(0, x: 550, y: 500, yaw: 65, scale: 0.95)
        let selected = try XCTUnwrap(fitter.select(samples: history, fits: [raw, candidate]).first)
        XCTAssertEqual(selected.raw.correction, oldCorrection)
        XCTAssertEqual(selected.local.pose, candidate.pose)
        XCTAssertEqual(selected.local.seedIndex, candidate.seedIndex)
        XCTAssertEqual(selected.local.correction, .zero)
        XCTAssertEqual(selected.local.loss.biasUT.x, 3, accuracy: 1e-9)
        XCTAssertEqual(selected.local.loss.biasUT.y, -1.5, accuracy: 1e-9)
        XCTAssertEqual(selected.local.loss.biasUT.z, 2.25, accuracy: 1e-9)
        XCTAssertEqual(selected.local.loss.scoreUT, sqrt(29 / 12.0), accuracy: 1e-9)

        let wrongYaw = fit(0, x: 550, y: 500, yaw: 64, scale: 0.95)
        let wrongScale = fit(0, x: 550, y: 500, yaw: 65, scale: 0.94)
        for raw in [wrongYaw, wrongScale] {
            let local = try XCTUnwrap(fitter.select(samples: history, fits: [raw, candidate]).first?.local)
            XCTAssertEqual(local.pose, raw.pose)
            XCTAssertEqual(local.correction, oldCorrection)
        }
    }

    func testStableTiesFollowInputOrderWithinEachMode() {
        let fitter = VectorModeFit(field: field, allows: { _, _ in true })
        let seed = fit(0)
        let first = fit(99, y: 120)
        let second = fit(1, y: 130)
        let history = samples()
        XCTAssertEqual(fitter.select(samples: history, fits: [seed, first, second]).first?.local.seedIndex, 99)
        XCTAssertEqual(fitter.select(samples: history, fits: [seed, second, first]).first?.local.seedIndex, 1)
    }

    func testGeometryChecksConnectorInteriorSegmentsAndWalkability() {
        let seed = fit(0)
        let candidate = fit(1, y: 120)
        let blocked = [
            (seed.pose.endpoint, candidate.pose.endpoint),
            (Point2(220, 120), Point2(240, 120)),
            (Point2(260, 120), Point2(260, 120))
        ]
        for (start, end) in blocked {
            let fitter = VectorModeFit(field: field, allows: { $0 != start || $1 != end })
            let mode = fitter.select(samples: samples(), fits: [seed, candidate]).first
            XCTAssertEqual(mode?.local.pose, seed.pose)
            XCTAssertEqual(mode?.local.correction, .zero)
        }
    }

    func testDefaultsToRawForInsufficientHistoryOrInvalidCandidateScores() {
        var invalidField = samples()
        invalidField[2] = Sample(position: invalidField[2].position, field: SIMD3(0, .infinity, 0))
        var missing = samples()
        missing[2] = Sample(position: missing[2].position, field: nil)
        let flat = samples().map { Sample(position: $0.position, field: SIMD3(1, 2, 3)) }
        let fitter = VectorModeFit(field: { _ in
            XCTFail("invalid history")
            return nil
        }, allows: { _, _ in true })
        let seed = fit(0)
        for history in [samples(count: 5, spacing: 25), samples(count: 25), samples(spacing: 19),
                        invalidField, missing, flat] {
            XCTAssertEqual(fitter.select(samples: history, fits: [seed]).first?.local.correction, oldCorrection)
        }

        let saturated = VectorModeFit(field: { point in
            self.fingerprint((point.x - 200) / 20) - SIMD3(12, 0, 0)
        }, allows: { _, _ in true })
        XCTAssertEqual(saturated.select(samples: samples(), fits: [seed]).first?.local.correction, oldCorrection)

        let noMap = VectorModeFit(field: { $0.x == 240 ? nil : self.field($0) }, allows: { _, _ in true })
        XCTAssertEqual(noMap.select(samples: samples(), fits: [seed]).first?.local.correction, oldCorrection)

        let constant = VectorModeFit(field: { _ in .zero }, allows: { _, _ in true })
        let largeResidual = samples().enumerated().map {
            Sample(position: $0.element.position, field: SIMD3($0.offset.isMultiple(of: 2) ? 12 : -12, 0, 0))
        }
        XCTAssertEqual(constant.select(samples: largeResidual, fits: [seed]).first?.local.correction, oldCorrection)
    }
}
