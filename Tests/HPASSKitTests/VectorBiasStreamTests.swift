import XCTest
@testable import HPASSKit

final class VectorBiasStreamTests: XCTestCase {
    private typealias Field = SIMD3<Double>
    private let field = Field(40, -10, 20)

    private func pair(_ stream: inout VectorBiasStream, at t: Int64, offset: Field) -> Field? {
        stream.update(tMs: t, calibrated: field, rawMs: t, raw: field + offset)
    }

    func testRefreshesOnPairOneElevenAndTwentyOneUsingIndependentAxisMedians() {
        var stream = VectorBiasStream()
        XCTAssertNil(stream.bias)

        let first = Field(0, -12, -20)
        let eleventh = Field(10, 3, 0)
        for i in 0..<11 {
            // Each axis's median comes from a different sample.
            let offset = Field(Double(2 * i), Double(3 * ((3 * i) % 11) - 12),
                               Double(4 * ((7 * i) % 11) - 20))
            let expected = i == 10 ? eleventh : first
            XCTAssertEqual(pair(&stream, at: Int64(i), offset: offset), field + offset - expected)
            XCTAssertEqual(stream.bias, expected)
        }

        let twentyFirst = Field(20, -12, 20)
        for i in 0..<10 {
            let offset = Field(Double(40 + i), Double(-50 - i), Double(40 + i))
            let expected = i == 9 ? twentyFirst : eleventh
            XCTAssertEqual(pair(&stream, at: Int64(11 + i), offset: offset), field + offset - expected)
            XCTAssertEqual(stream.bias, expected)
        }
    }

    func testFullHistoryEvictsOldestPairAndAveragesTheTwoMiddleValues() {
        var stream = VectorBiasStream()
        func offset(_ i: Double) -> Field { Field(i / 16, -i / 32, i / 64) }

        for i in 1...1491 {
            _ = pair(&stream, at: Int64(i), offset: offset(Double(i)))
        }
        XCTAssertEqual(stream.bias, offset(746))
        for i in 1492...1500 {
            _ = pair(&stream, at: Int64(i), offset: offset(Double(i)))
        }
        XCTAssertEqual(stream.bias, offset(746), "Filling the history does not advance the refresh cadence")

        // Retained pairs are 2...1501, so the middle pair numbers are 751 and 752.
        XCTAssertEqual(pair(&stream, at: 1501, offset: offset(1501)), field + offset(1501) - offset(751.5))
        XCTAssertEqual(stream.bias, offset(751.5))
        for i in 1502...1510 {
            _ = pair(&stream, at: Int64(i), offset: offset(Double(i)))
        }
        XCTAssertEqual(stream.bias, offset(751.5))
        XCTAssertEqual(pair(&stream, at: 1511, offset: offset(1511)), field + offset(1511) - offset(761.5))
        XCTAssertEqual(stream.bias, offset(761.5))
    }

    func testTimestampsAreCausalAndRejectedRowsDoNotMoveTheRawCursor() {
        var stream = VectorBiasStream()
        let offset = Field(3, -5, 7)
        let raw = field + offset
        XCTAssertEqual(pair(&stream, at: 100, offset: offset), field)

        XCTAssertNil(stream.update(tMs: 101, calibrated: field, rawMs: 99, raw: raw))
        XCTAssertNil(stream.update(tMs: 102, calibrated: field, rawMs: 100, raw: raw))
        XCTAssertNil(stream.update(tMs: 103, calibrated: field, rawMs: 104, raw: raw))
        XCTAssertNil(stream.update(tMs: 103, calibrated: field, rawMs: 103, raw: raw))
        XCTAssertEqual(stream.update(tMs: 104, calibrated: field, rawMs: 104, raw: raw), field)

        XCTAssertNil(stream.update(tMs: 105, calibrated: nil, rawMs: 105, raw: raw))
        XCTAssertNil(stream.update(tMs: 105, calibrated: field, rawMs: 105, raw: raw))
        XCTAssertEqual(stream.update(tMs: 106, calibrated: field, rawMs: 105, raw: raw), field)

        XCTAssertEqual(stream.update(tMs: 110, calibrated: field, rawMs: 107, raw: raw), field)
        XCTAssertNil(stream.update(tMs: 108, calibrated: field, rawMs: 108, raw: raw))
        XCTAssertNil(stream.update(tMs: 109, calibrated: field, rawMs: 109, raw: raw))
        XCTAssertNil(stream.update(tMs: 110, calibrated: field, rawMs: 110, raw: raw))
        XCTAssertEqual(stream.update(tMs: 111, calibrated: field, rawMs: 110, raw: raw), field)

        XCTAssertNil(stream.update(tMs: 142, calibrated: field, rawMs: 111, raw: raw))
        let change = Field(4, 1, 2)
        XCTAssertEqual(stream.update(tMs: 143, calibrated: field, rawMs: 113, raw: raw + change), field + change)
        XCTAssertEqual(stream.bias, offset, "Invalid rows do not count toward a median refresh")
        for t in Int64(144)...147 {
            XCTAssertEqual(pair(&stream, at: t, offset: offset + change), field + change)
        }
        XCTAssertEqual(pair(&stream, at: 148, offset: offset + change), field)
        XCTAssertEqual(stream.bias, offset + change)
    }

    func testFieldNormBoundariesAreInclusive() {
        var stream = VectorBiasStream()
        let minField = Field(6, 8, 0)
        let maxRaw = Field(3000, 4000, 0)
        XCTAssertEqual(stream.update(tMs: 20, calibrated: minField, rawMs: 20, raw: maxRaw), minField)
        XCTAssertEqual(stream.bias, maxRaw - minField)

        stream.reset()
        let maxField = Field(0, -90, 120)
        XCTAssertEqual(stream.update(tMs: 20, calibrated: maxField, rawMs: 20, raw: .zero), maxField)
        XCTAssertEqual(stream.bias, Field.zero - maxField)

        stream.reset()
        XCTAssertEqual(pair(&stream, at: 1, offset: .zero), field)
        XCTAssertNil(stream.update(tMs: 2, calibrated: field, rawMs: 2, raw: Field(9.999, 0, 0)))
        XCTAssertEqual(stream.update(tMs: 3, calibrated: field, rawMs: 3, raw: minField), minField)
        XCTAssertEqual(stream.update(tMs: 4, calibrated: field, rawMs: 4, raw: maxField), maxField)
        XCTAssertNil(stream.update(tMs: 5, calibrated: field, rawMs: 5, raw: Field(150.001, 0, 0)))
    }

    func testInvalidInputsLeaveBiasEmptyAndAllowTheNextValidPair() {
        let invalid: [(calibrated: Field?, rawMs: Int64?, raw: Field?)] = [
            (nil, 20, field), (field, 20, nil), (field, nil, field),
            (Field(9.999, 0, 0), 20, field), (Field(150.001, 0, 0), 20, field),
            (Field(.nan, 0, 40), 20, field), (Field(0, 40, .infinity), 20, field),
            (field, 20, Field(0, .nan, 40)), (field, 20, Field(0, 40, -.infinity)),
            (field, 20, Field(5000.001, 0, 0)), (field, 20, Field(4000, 4000, 0))
        ]
        for (i, row) in invalid.enumerated() {
            var stream = VectorBiasStream()
            XCTAssertNil(stream.update(tMs: 20, calibrated: row.calibrated, rawMs: row.rawMs, raw: row.raw),
                         "Invalid row \(i)")
            XCTAssertNil(stream.bias, "Invalid row \(i) must not initialize bias")
            let offset = Field(3, 2, -1)
            XCTAssertEqual(stream.update(tMs: 21, calibrated: field, rawMs: 20, raw: field + offset), field)
            XCTAssertEqual(stream.bias, offset)
        }
    }

    func testOutOfRangeOutputStillConsumesAndLearnsFromAValidPair() {
        var stream = VectorBiasStream()
        XCTAssertEqual(pair(&stream, at: 2, offset: .zero), field)
        let large = Field(200, 0, 0)
        for i in Int64(2)...6 {
            let t = 2 * i
            XCTAssertNil(pair(&stream, at: t, offset: large))
            XCTAssertNil(stream.update(tMs: t + 1, calibrated: field, rawMs: t, raw: field))
        }
        for i in Int64(7)...10 {
            XCTAssertEqual(pair(&stream, at: 2 * i, offset: Field(-10, 0, 0)), field + Field(-10, 0, 0))
        }
        XCTAssertEqual(stream.bias, Field.zero)
        XCTAssertEqual(pair(&stream, at: 22, offset: large), field)
        XCTAssertEqual(stream.bias, large)
    }

    func testInt64ClockExtremesAndExplicitReset() {
        var stream = VectorBiasStream()
        let first = Field(7, -11, 13)
        let change = Field(3, 1, -2)
        let laterRaw = field + first + change
        XCTAssertEqual(pair(&stream, at: .min, offset: first), field)
        XCTAssertEqual(stream.update(tMs: Int64.min + 31, calibrated: field, rawMs: Int64.min + 1,
                                     raw: laterRaw), field + change)

        // This newer raw clock is stale enough to overflow a signed subtraction.
        XCTAssertNil(stream.update(tMs: Int64.max - 31, calibrated: field, rawMs: Int64.min + 2, raw: laterRaw))
        XCTAssertNil(stream.update(tMs: Int64.max - 30, calibrated: field, rawMs: Int64.max, raw: laterRaw))
        XCTAssertEqual(stream.update(tMs: .max, calibrated: field, rawMs: Int64.max - 30, raw: laterRaw),
                       field + change)
        XCTAssertEqual(stream.bias, first, "Elapsed time alone does not reset the stream")

        stream.reset()
        XCTAssertNil(stream.bias)
        let afterReset = Field(-6, 4, -2)
        XCTAssertEqual(pair(&stream, at: .min, offset: afterReset), field)
        XCTAssertEqual(stream.bias, afterReset)
        for i in Int64(1)...9 {
            XCTAssertEqual(pair(&stream, at: Int64.min + i, offset: afterReset + change), field + change)
        }
        XCTAssertEqual(pair(&stream, at: Int64.min + 10, offset: afterReset + change), field)
        XCTAssertEqual(stream.bias, afterReset + change)
    }
}
