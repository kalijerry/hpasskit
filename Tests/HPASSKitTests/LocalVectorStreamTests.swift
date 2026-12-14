import XCTest
@testable import HPASSKit

final class LocalVectorStreamTests: XCTestCase {
    private let field = SIMD3<Double>(13, 18, 39)
    private let up = SIMD3<Double>(0, 0, 1)

    private func assertField(_ sample: LocalVectorSample?, _ expected: SIMD3<Double>,
                             file: StaticString = #filePath, line: UInt = #line) throws {
        let actual = try XCTUnwrap(sample, file: file, line: line).field
        XCTAssertEqual(actual.x, expected.x, accuracy: 1e-12, file: file, line: line)
        XCTAssertEqual(actual.y, expected.y, accuracy: 1e-12, file: file, line: line)
        XCTAssertEqual(actual.z, expected.z, accuracy: 1e-12, file: file, line: line)
    }

    private func yawBodyField(_ angle: Double) -> SIMD3<Double> {
        let c = cos(angle), s = sin(angle)
        return SIMD3(c * field.x + s * field.y, -s * field.x + c * field.y, field.z)
    }

    func testSignedYawIntegratesEvenOnRowsWithoutMagnetometer() throws {
        for sign in [-1.0, 1.0] {
            var stream = LocalVectorStream()
            var window = VectorQueryWindow()
            let rate = sign * .pi / 2
            for ms in stride(from: Int64(0), through: 1_000, by: 50) {
                let hasField = ms % 250 == 0
                let body = yawBodyField(rate * Double(ms) / 1_000)
                let sample = stream.update(tMs: ms, up: up, gyro: SIMD3(0, 0, rate), magnetic: hasField ? body : nil)
                XCTAssertTrue(stream.inertialValid)
                if hasField {
                    try assertField(sample, SIMD3(-13, 18, 39))
                    let i = Double(ms / 250)
                    XCTAssertTrue(window.append(tMs: ms, position: Point2(100 * sign * i, 100 * min(i, 1)),
                                                latest: sample))
                } else {
                    XCTAssertNil(sample)
                }
            }
            let query = window.query()
            XCTAssertNil(query.reason)
            XCTAssertEqual(query.coverage, 1)
            XCTAssertEqual(query.samples.first?.position.x, -400 * sign)
        }
    }

    func testRollAndPitchTransportUsesMeasuredUp() throws {
        for roll in [true, false] {
            var stream = LocalVectorStream()
            let rate = Double.pi / 2
            for ms in stride(from: Int64(0), through: 1_000, by: 50) {
                let angle = rate * Double(ms) / 1_000
                let c = cos(angle), s = sin(angle)
                let up = roll ? SIMD3(0, s, c) : SIMD3(-s, 0, c)
                let gyro = roll ? SIMD3(rate, 0, 0) : SIMD3(0, rate, 0)
                let body = roll ? SIMD3(13, 18 * c + 39 * s, -18 * s + 39 * c)
                                : SIMD3(13 * c - 39 * s, 18, 13 * s + 39 * c)
                try assertField(stream.update(tMs: ms, up: up, gyro: gyro, magnetic: body), SIMD3(-13, 18, 39))
            }
        }
    }

    func testUprightStartupAndDegenerateProjectionUseDeviceNegativeZ() throws {
        var upright = LocalVectorStream()
        try assertField(upright.update(tMs: 0, up: SIMD3(0, 9.81, 0), gyro: .zero, magnetic: field),
                        SIMD3(-13, -39, 18))

        var changing = LocalVectorStream()
        _ = changing.update(tMs: 0, up: up, gyro: .zero, magnetic: nil)
        let restarted = changing.update(tMs: 150, up: SIMD3(0, 1, 0), gyro: .zero, magnetic: field)
        try assertField(restarted, SIMD3(-13, -39, 18))
        XCTAssertEqual(restarted?.segment, 1)
    }

    func testGapRetainsTransportedForwardAndBadInertialInputStartsNewSegment() throws {
        var stream = LocalVectorStream()
        let rate = Double.pi / 2
        let gyro = SIMD3(0, 0, rate)
        for ms in stride(from: Int64(0), through: 1_000, by: 100) {
            _ = stream.update(tMs: ms, up: up, gyro: gyro, magnetic: nil)
        }
        let body = yawBodyField(rate * 1.15)
        let boundary = stream.update(tMs: 1_150, up: up, gyro: gyro, magnetic: body)
        try assertField(boundary, SIMD3(-13, 18, 39))
        XCTAssertEqual(boundary?.segment, 0)

        let afterGap = stream.update(tMs: 1_301, up: up, gyro: gyro, magnetic: body)
        try assertField(afterGap, SIMD3(-13, 18, 39))
        XCTAssertEqual(afterGap?.segment, 1)
        XCTAssertNil(stream.update(tMs: 1_301, up: nil, gyro: nil, magnetic: nil))
        XCTAssertNil(stream.update(tMs: 1_299, up: nil, gyro: nil, magnetic: nil))
        XCTAssertTrue(stream.inertialValid)

        XCTAssertNil(stream.update(tMs: 1_310, up: SIMD3(.nan, 0, 1), gyro: gyro, magnetic: body))
        XCTAssertFalse(stream.inertialValid)
        XCTAssertNil(stream.update(tMs: 1_320, up: up, gyro: SIMD3(.infinity, 0, 0), magnetic: body))
        XCTAssertFalse(stream.inertialValid)
        XCTAssertNil(stream.update(tMs: 1_330, up: up, gyro: gyro, magnetic: nil))
        XCTAssertTrue(stream.inertialValid)
        XCTAssertEqual(stream.segment, 2)
        let recovered = stream.update(tMs: 1_330 + 151, up: up, gyro: gyro, magnetic: body)
        try assertField(recovered, SIMD3(-13, 18, 39))
        XCTAssertEqual(recovered?.segment, 3)
    }

    func testMagneticBoundariesAndExtremeTimestamps() throws {
        var stream = LocalVectorStream()
        XCTAssertFalse(stream.inertialValid)
        try assertField(stream.update(tMs: .min, up: up, gyro: .zero, magnetic: SIMD3(15, 0, 0)),
                        SIMD3(-15, 0, 0))
        XCTAssertNil(stream.update(tMs: .min + 1, up: up, gyro: .zero, magnetic: SIMD3(Double(15).nextDown, 0, 0)))
        XCTAssertNil(stream.update(tMs: .min + 2, up: up, gyro: .zero, magnetic: SIMD3(Double(90).nextUp, 0, 0)))
        XCTAssertNil(stream.update(tMs: .min + 3, up: up, gyro: .zero, magnetic: SIMD3(.nan, 20, 40)))
        XCTAssertTrue(stream.inertialValid)
        let distant = stream.update(tMs: .max, up: up, gyro: .zero, magnetic: SIMD3(90, 0, 0))
        try assertField(distant, SIMD3(-90, 0, 0))
        XCTAssertEqual(distant?.segment, 1)
    }

    func testExtremeFiniteGyroKeepsFieldFinite() throws {
        var stream = LocalVectorStream()
        let gyro = SIMD3<Double>(0, 0, .greatestFiniteMagnitude)
        _ = stream.update(tMs: 0, up: up, gyro: gyro, magnetic: nil)
        let sample = try XCTUnwrap(stream.update(tMs: 150, up: up, gyro: gyro, magnetic: field))
        XCTAssertEqual(hypot(sample.field.x, sample.field.y), hypot(field.x, field.y), accuracy: 1e-12)
        XCTAssertEqual(sample.field.z, field.z, accuracy: 1e-12)
        XCTAssertTrue(stream.inertialValid)
    }
}

final class VectorQueryWindowTests: XCTestCase {
    private func sample(_ tMs: Int64, segment: Int = 0) -> LocalVectorSample {
        LocalVectorSample(tMs: tMs, field: SIMD3(10, 15, 42), segment: segment)
    }

    func testCausalSamplesRetainHolesAndPreferTheEarlierUseOfEachSample() {
        var window = VectorQueryWindow()
        for i in 0..<7 {
            let time = Int64(i * 200)
            let sampleTime = i == 2 || i == 6 ? time - 200 : time
            XCTAssertTrue(window.append(tMs: time, position: Point2(300 + Double(i) * 60, -100),
                                        latest: sample(sampleTime)))
        }
        let result = window.query()
        XCTAssertNotNil(result.samples[1].field)
        XCTAssertNil(result.samples[2].field)
        XCTAssertNotNil(result.samples[5].field)
        XCTAssertNil(result.samples[6].field)
        XCTAssertEqual(result.samples.first?.position, Point2(-360, 0))
        XCTAssertEqual(result.samples.last?.position, .zero)
        XCTAssertEqual(result.coverage, 5.0 / 7)
        XCTAssertEqual(result.reason, .missingEndpointMagnetic)
    }

    func testCoverageAndAgeIncludingReplayThreshold() {
        var window = VectorQueryWindow()
        let ages: [Int64?] = [450, 451, 250, 251, 0, 0, 0]
        for (i, age) in ages.enumerated() {
            let time = Int64(i * 500)
            XCTAssertTrue(window.append(tMs: time, position: Point2(Double(i) * 60, 0),
                                        latest: age.map { sample(time - $0) }))
        }
        let live = window.query()
        XCTAssertEqual(live.coverage, 6.0 / 7)
        XCTAssertNil(live.reason)
        XCTAssertNotNil(live.samples[0].field)
        XCTAssertNil(live.samples[1].field)

        let replay = window.query(maxSampleAgeMs: 250)
        XCTAssertEqual(replay.coverage, 4.0 / 7)
        XCTAssertEqual(replay.reason, .missingMagnetic)
        XCTAssertNotNil(replay.samples[2].field)
        XCTAssertNil(replay.samples[3].field)
        XCTAssertEqual(window.query(maxSampleAgeMs: 0).reason, .invalidSampleAge)
    }

    func testAStaleOccurrenceDoesNotConsumeTheSampleAndNilMeansAMissingReading() {
        var window = VectorQueryWindow()
        // A later query with a larger allowed age can use the first occurrence.
        for i in 0..<6 {
            let time = Int64(i * 100)
            let latest = i == 2 ? nil : sample(i < 2 ? -251 : time)
            XCTAssertTrue(window.append(tMs: time, position: Point2(Double(i) * 50, 0), latest: latest))
        }
        let shortAge = window.query(maxSampleAgeMs: 250)
        XCTAssertNil(shortAge.samples[0].field)
        XCTAssertNil(shortAge.samples[1].field)
        XCTAssertNil(shortAge.samples[2].field)
        let longAge = window.query()
        XCTAssertNotNil(longAge.samples[0].field)
        XCTAssertNil(longAge.samples[1].field)
        XCTAssertNil(longAge.samples[2].field)
    }

    func testGapAndShortPathReasonPrecedence() {
        var window = VectorQueryWindow()
        XCTAssertEqual(window.query().reason, .noPDR)
        window.append(tMs: 0, position: .zero, latest: sample(0))
        XCTAssertEqual(window.query().reason, .shortPDR)
        window.append(tMs: 2_000, position: Point2(50, 0), latest: sample(2_000, segment: 1))
        XCTAssertEqual(window.query().reason, .imuGap)
        window.append(tMs: 4_001, position: Point2(100, 0), latest: sample(4_001, segment: 2))
        XCTAssertEqual(window.query().reason, .pdrGap)
        for i in 1...4 {
            let time = Int64(4_001 + i * 200)
            window.append(tMs: time, position: Point2(Double(100 + i * 50), 0), latest: sample(time, segment: 2))
        }
        XCTAssertNil(window.query().reason)
        XCTAssertEqual(window.query().distanceCm, 200)
    }

    func testDistanceUsesRawStepsAndRecentSpatialLimits() {
        var crooked = VectorQueryWindow()
        for i in 0...8 {
            let time = Int64(i * 100)
            crooked.append(tMs: time, position: Point2(Double(i) * 25, Double(i % 2) * 10), latest: sample(time))
        }
        let result = crooked.query()
        XCTAssertEqual(result.samples.map(\.position), [Point2(-200, 0), Point2(-150, 0), Point2(-100, 0),
                                                          Point2(-50, 0), .zero])
        XCTAssertEqual(result.distanceCm, 8 * hypot(25, 10), accuracy: 1e-9)
        XCTAssertNil(result.reason)

        var long = VectorQueryWindow()
        for i in 0...30 {
            let time = Int64(i * 100)
            long.append(tMs: time, position: Point2(Double(i) * 50, 0), latest: sample(time))
        }
        let tail = long.query()
        XCTAssertEqual(tail.samples.count, 23)
        XCTAssertEqual(tail.samples.first?.position, Point2(-1_100, 0))
        XCTAssertEqual(tail.distanceCm, 1_100)
    }

    func testRetentionByAgeAndCount() {
        var timed = VectorQueryWindow()
        timed.append(tMs: 0, position: .zero, latest: nil)
        for i in 1...60 {
            timed.append(tMs: Int64(i * 1_000), position: Point2(50, 0), latest: nil)
        }
        XCTAssertEqual(timed.query().samples.count, 2)
        timed.append(tMs: 61_000, position: Point2(50, 0), latest: nil)
        XCTAssertEqual(timed.query().samples.count, 1)

        var counted = VectorQueryWindow()
        counted.append(tMs: 0, position: .zero, latest: nil)
        for i in 1..<4_096 {
            counted.append(tMs: Int64(i), position: Point2(50, 0), latest: nil)
        }
        XCTAssertEqual(counted.query().samples.count, 2)
        for i in 4_096...8_500 {
            counted.append(tMs: Int64(i), position: Point2(50, 0), latest: nil)
        }
        XCTAssertEqual(counted.query().samples.count, 1)
        XCTAssertTrue(counted.append(tMs: 8_501, position: Point2(100, 0), latest: sample(8_501)))
        XCTAssertEqual(counted.query().samples.count, 2)
    }

    func testRejectsInvalidInputAtomicallyAndHandlesOverflowingTimestampDifferences() {
        var window = VectorQueryWindow()
        XCTAssertTrue(window.append(tMs: .min, position: .zero, latest: sample(.min)))
        XCTAssertFalse(window.append(tMs: .min, position: .zero, latest: nil))
        XCTAssertFalse(window.append(tMs: .max, position: Point2(.nan, 0), latest: nil))
        XCTAssertFalse(window.append(tMs: 0, position: .zero, latest: sample(1)))
        let invalidField = LocalVectorSample(tMs: 0, field: SIMD3(.nan, 15, 42), segment: 0)
        XCTAssertFalse(window.append(tMs: 0, position: .zero, latest: invalidField))
        XCTAssertFalse(window.append(tMs: 0, position: .zero, latest: sample(0, segment: -1)))
        XCTAssertEqual(window.query().coverage, 1)
        XCTAssertTrue(window.append(tMs: .max, position: Point2(60, 0), latest: sample(.min)))
        XCTAssertFalse(window.append(tMs: .max - 1, position: .zero, latest: nil))
        let result = window.query(maxSampleAgeMs: .max)
        XCTAssertEqual(result.samples.count, 1)
        XCTAssertEqual(result.coverage, 0)
        XCTAssertEqual(result.distanceCm, 0)
        XCTAssertEqual(result.reason, .pdrGap)
    }
}
