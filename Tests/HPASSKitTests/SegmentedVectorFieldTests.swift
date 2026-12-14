import XCTest
@testable import HPASSKit

final class SegmentedVectorFieldTests: XCTestCase {
    private let nodes: [SIMD3<Double>] = [
        SIMD3(10, 0, -40), SIMD3(20, 10, -20), SIMD3(0, 0, 0),
        SIMD3(30, 10, -30), SIMD3(40, 20, -10), SIMD3(0, 0, 0)
    ]

    func testSupportsOnlySurveyedPatchesAndUsesFourCorners() throws {
        let field = try XCTUnwrap(SegmentedVectorField(columns: 3, rows: 2, nodes: nodes,
                                                       supported: [true, false]))
        XCTAssertEqual(field.sample(Point2(6.25, 6.25)), nodes[0])
        XCTAssertEqual(field.sample(Point2(12.5, 12.5)), SIMD3(25, 10, -25))
        XCTAssertEqual(field.sample(Point2(9.375, 12.5)), SIMD3(22.5, 7.5, -30))
        for point in [Point2(6, 7), Point2(18.75, 8), Point2(8, 18.75), Point2(.infinity, 7),
                      Point2(.nan, 9), Point2(7, -.infinity), Point2(.greatestFiniteMagnitude, 7)] {
            XCTAssertNil(field.sample(point))
        }
    }

    func testRejectsMalformedAndOversizedCaches() {
        for (columns, rows) in [(Int.max, 2), (3, Int.max), (0, 0), (1, 6), (2, 2)] {
            XCTAssertNil(SegmentedVectorField(columns: columns, rows: rows, nodes: nodes, supported: [true, true]))
        }
        XCTAssertNil(SegmentedVectorField(columns: 3, rows: 2, nodes: nodes, supported: [true]))
        var invalid = nodes
        invalid[0].y = .nan
        XCTAssertNil(SegmentedVectorField(columns: 3, rows: 2, nodes: invalid, supported: [true, true]))
    }

    func testShortlistProposalChecksActualWalkableMapAndDimensions() throws {
        typealias Matcher = SegmentedVectorMatcher
        let grid = try XCTUnwrap(SegmentedVectorField(columns: 80, rows: 64, nodes: (0..<(80 * 64)).map {
            SIMD3(15, 5, $0 / 80 < 32 ? 30 : 55)
        }, supported: Array(repeating: true, count: 79 * 63)))
        let samples = (0...8).map { i in
            Matcher.Sample(position: Point2(Double(i) * 75, 0), field: SIMD3(15, 5, 30))
        }
        let seeds = [Matcher.Pose(endpoint: Point2(800, 200), yawDeg: 0, scale: 1),
                     Matcher.Pose(endpoint: Point2(800, 600), yawDeg: 0, scale: 1)]
        func rectangle(_ left: Double, _ right: Double) -> [Point2] {
            [Point2(left, 0), Point2(right, 0), Point2(right, 800), Point2(left, 800)]
        }
        func proposal(_ floor: [[Point2]], width: Double = 1000) -> Matcher.Fit? {
            let map = WalkableMap(floor: floor, obstacles: [], widthCm: width, heightCm: 800)
            return Matcher.proposal(samples: samples, seeds: seeds, map: map, field: grid)
        }
        XCTAssertEqual(proposal([rectangle(0, 1000)])?.pose, seeds[0])
        XCTAssertNil(proposal([rectangle(0, 450), rectangle(550, 1000)]))
        XCTAssertNil(proposal([rectangle(0, 1000)], width: 1050))
    }
}
