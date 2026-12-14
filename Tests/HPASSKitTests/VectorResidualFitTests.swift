import XCTest
@testable import HPASSKit

final class VectorResidualFitTests: XCTestCase {
    private typealias Fitter = VectorResidualFit
    private typealias Pose = Fitter.Pose
    private typealias Sample = Fitter.Sample

    private func field(_ point: Point2) -> SIMD3<Double> {
        let x = point.x - 600
        return SIMD3(26 + 0.2 * x, 10, 40 + 0.1 * x)
    }

    private func pose(_ x: Double = 600, yaw: Double = 0, scale: Double = 1) -> Pose {
        Pose(endpoint: Point2(x, 500), yawDeg: yaw, scale: scale)
    }

    private func observations(endpoint: Double, count: Int = 6, spacing: Double = 30) -> [Sample] {
        (0..<count).map { index in
            let x = Double(index) * spacing
            let position = Point2(x, 0)
            let measured = field(Point2(endpoint + x - Double(count - 1) * spacing, 500))
            return Sample(position: position, field: measured)
        }
    }

    private func fitter(allows: @escaping (Point2, Point2) -> Bool = { _, _ in true }) -> Fitter {
        Fitter(field: { self.field($0) }, allows: allows)
    }

    func testAnalyticFieldMovesTheEndpointAndPreservesUnwrappedYaw() throws {
        let seed = pose(yaw: 720)
        let samples = observations(endpoint: 637.5)
        let local = fitter { a, b in abs(a.y - 500) <= 1e-9 && abs(b.y - 500) <= 1e-9 }
        let corrected = try XCTUnwrap(local.refine(samples: samples, seed: seed))
        XCTAssertLessThan(corrected.endpoint.distance(to: Point2(637.5, 500)), 37.5)
        XCTAssertEqual(corrected.endpoint.y, 500, accuracy: 1e-9)
        XCTAssertEqual(corrected.yawDeg, 720, accuracy: 1e-9)

        let path = try XCTUnwrap(SegmentedVectorMatcher.Path(samples: samples, split: nil))
        let original = try XCTUnwrap(SegmentedVectorMatcher.evaluate(path: path, pose: seed, correction: .zero,
                                                                   biasCapUT: 8) { self.field($0) })
        let final = try XCTUnwrap(SegmentedVectorMatcher.evaluate(path: path, pose: corrected, correction: .zero,
                                                                biasCapUT: 8) { self.field($0) })
        XCTAssertGreaterThan(original.scoreUT * original.scoreUT - final.scoreUT * final.scoreUT, 1e-9)
    }

    func testExactSeedCannotBeImproved() {
        XCTAssertNil(fitter().refine(samples: observations(endpoint: 600), seed: pose()))
    }

    func testSeedWithMissingCoverageOrBlockedIntermediateLegCannotBeCorrected() {
        let samples = observations(endpoint: 637.5)
        let unsupported = Fitter(field: { $0.x == 600 ? nil : self.field($0) }, allows: { _, _ in true })
        XCTAssertNil(unsupported.refine(samples: samples, seed: pose()))

        let blocked = fitter { a, b in
            let crosses = a.x < 520 && b.x >= 520
            return !crosses
        }
        XCTAssertNil(blocked.refine(samples: samples, seed: pose()))
    }

    func testMapAndObservationsBothNeedVariation() {
        let samples = observations(endpoint: 637.5)
        let constant = SIMD3(26.0, 10, 40)
        let flatMap = Fitter(field: { _ in constant }, allows: { _, _ in true })
        let varied = samples.enumerated().map { i, sample in
            Sample(position: sample.position, field: constant + SIMD3(0, 0, i.isMultiple(of: 2) ? 2 : -2))
        }
        XCTAssertNil(flatMap.refine(samples: varied, seed: pose()))

        let flatReadings = samples.map { Sample(position: $0.position, field: constant) }
        XCTAssertNil(fitter().refine(samples: flatReadings, seed: pose()))
    }

    func testInvalidSamplesWindowAndSaturatedSeedAreRejected() {
        let local = fitter()
        XCTAssertNil(local.refine(samples: observations(endpoint: 637.5, count: 4, spacing: 50), seed: pose()))
        XCTAssertNil(local.refine(samples: observations(endpoint: 637.5, count: 25), seed: pose()))
        XCTAssertNil(local.refine(samples: observations(endpoint: 637.5, count: 5, spacing: 29.75), seed: pose()))

        var samples = observations(endpoint: 637.5)
        XCTAssertNil(local.refine(samples: samples, seed: pose(scale: 0.49)))
        samples[2] = Sample(position: samples[2].position, field: nil)
        XCTAssertNil(local.refine(samples: samples, seed: pose()))
        samples[2] = Sample(position: Point2(.infinity, 0), field: SIMD3(25, 10, 40))
        XCTAssertNil(local.refine(samples: samples, seed: pose()))
        samples[2] = Sample(position: Point2(60, 0), field: SIMD3(.nan, 10, 40))
        XCTAssertNil(local.refine(samples: samples, seed: pose()))

        let clipped = observations(endpoint: 600).map {
            Sample(position: $0.position, field: $0.field.map { $0 + SIMD3(0, 12, 0) })
        }
        XCTAssertNil(local.refine(samples: clipped, seed: pose()))
    }
}
