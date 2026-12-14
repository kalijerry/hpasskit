import Foundation
import XCTest
@testable import HPASSKit

final class VectorCoverageTests: XCTestCase {
    /// 10 m × 2 m corridor, paint cells 25 cm
    private let crosses = [CrossSegment(code: "C", a: Point2(0, 100), b: Point2(1000, 100), lineWidth: 200)]

    /// 3-axis map: values where x < 200 cm
    private func field() -> MagneticVectorField {
        let cols = Int(ceil(1000 / MagneticVectorField.cellCm)), rows = Int(ceil(200 / MagneticVectorField.cellCm))
        var sup = [Bool](repeating: false, count: (rows - 1) * (cols - 1))
        for j in 0..<(rows - 1) {
            for i in 0..<(cols - 1) where (Double(i) + 1) * MagneticVectorField.cellCm < 200 { sup[j * (cols - 1) + i] = true }
        }
        return MagneticVectorField(columns: cols, rows: rows, nodes: .init(repeating: SIMD3(1, 2, 3), count: rows * cols),
                                   supported: sup)!
    }

    func testSupportsUsesPatchLattice() {
        let f = field()
        XCTAssertTrue(f.supports(Point2(100, 100)))
        XCTAssertFalse(f.supports(Point2(600, 100)))
        XCTAssertFalse(f.supports(Point2(-5, 100)))
        XCTAssertFalse(f.supports(Point2(100, 5_000)))
    }

    func testClassify() {
        let p = CoveragePaint(crosses: crosses, widthCm: 1000, heightCm: 200)
        // Cloud: one pass over x 400…600; this phone now walks back from x 1000 to 500
        for x in stride(from: 400.0, through: 600, by: 15) { p.paint(at: Point2(x, 100)) }
        let cloud = p.counts
        for x in stride(from: 600.0, through: 1000, by: 15) { p.paint(at: Point2(x, 100)) }
        for x in stride(from: 1000.0, through: 500, by: -15) { p.paint(at: Point2(x, 100)) }
        let s = VectorCoverage.classify(paint: p, cloud: cloud, field: field())
        func at(_ x: Double) -> VectorCoverage.State {
            s[Int(100 / p.cellCm) * p.cols + Int(x / p.cellCm)]
        }
        XCTAssertEqual(at(100), .covered)       // 3-axis has values (painted or not)
        XCTAssertEqual(at(450), .once)          // cloud confirmed one pass, no 3-axis
        XCTAssertEqual(at(550), .pending)       // one cloud pass + another pass on this phone
        XCTAssertEqual(at(900), .once)          // walked only now (there and back too close together counts as one pass)
        XCTAssertEqual(at(300), .gap)

        let sum = VectorCoverage.summary(s, cellCm: p.cellCm)
        XCTAssertGreaterThan(sum.coveredM2, 2)
        XCTAssertGreaterThan(sum.gapM2, 2)
        XCTAssertEqual(sum.totalM2, p.walkableAreaM2, accuracy: 0.01)

        let need = VectorCoverage.nearestNeed(s, cols: p.cols, rows: p.rows, cellCm: p.cellCm, from: Point2(100, 100))
        XCTAssertNotNil(need)
        XCTAssertGreaterThan(need!.x, 150)
        XCTAssertLessThan(need!.x, 300)
    }

    func testNoFieldNoCloud() {
        let p = CoveragePaint(crosses: crosses, widthCm: 1000, heightCm: 200)
        for x in stride(from: 0.0, through: 600, by: 15) { p.paint(at: Point2(x, 100)) }
        for x in stride(from: 600.0, through: 0, by: -15) { p.paint(at: Point2(x, 100)) }
        let s = VectorCoverage.classify(paint: p, cloud: nil, field: nil)
        XCTAssertFalse(s.contains(.covered))
        XCTAssertEqual(s[Int(100 / p.cellCm) * p.cols + Int(150 / p.cellCm)], .pending)
    }

    func testEncodedRoundTripIsPublic() throws {
        let f = field()
        XCTAssertEqual(try MagneticVectorField.decoded(f.encoded()).supportedPatchCount, f.supportedPatchCount)
    }
}
