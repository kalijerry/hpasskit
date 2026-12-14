import Foundation
import XCTest
@testable import HPASSKit

final class VectorCoverageTests: XCTestCase {
    /// 10 m × 2 m 的通道，涂色 25 cm 一格
    private let crosses = [CrossSegment(code: "C", a: Point2(0, 100), b: Point2(1000, 100), lineWidth: 200)]

    /// 三轴磁图：x < 200 cm 的部分有值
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
        // 云端：x 400…600 走过一趟；本机这次从 x 1000 往回走到 500
        for x in stride(from: 400.0, through: 600, by: 15) { p.paint(at: Point2(x, 100)) }
        let cloud = p.counts
        for x in stride(from: 600.0, through: 1000, by: 15) { p.paint(at: Point2(x, 100)) }
        for x in stride(from: 1000.0, through: 500, by: -15) { p.paint(at: Point2(x, 100)) }
        let s = VectorCoverage.classify(paint: p, cloud: cloud, field: field())
        func at(_ x: Double) -> VectorCoverage.State {
            s[Int(100 / p.cellCm) * p.cols + Int(x / p.cellCm)]
        }
        XCTAssertEqual(at(100), .covered)       // 三轴有值（不管涂没涂）
        XCTAssertEqual(at(450), .once)          // 云端确认一趟，三轴没有
        XCTAssertEqual(at(550), .pending)       // 云端一趟 + 本机又一趟
        XCTAssertEqual(at(900), .once)          // 本机这次才走（一去一回离得太近，算一趟）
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
