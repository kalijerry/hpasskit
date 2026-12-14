import XCTest
@testable import HPASSKit

final class VectorBendTests: XCTestCase {
    private func chord(_ headingDeg: Double) -> Point2 {
        let angle = headingDeg * (.pi / 180)
        return Point2(30 * cos(angle), 30 * sin(angle))
    }

    private func update(_ meter: inout VectorBendMeter, heading: Double) -> Double {
        let step = chord(heading)
        return meter.update(dxCm: step.x, dyCm: step.y)
    }

    func testStraightMotionAndSignedQuarterTurns() {
        var meter = VectorBendMeter()
        XCTAssertEqual(meter.update(dxCm: 30, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 50, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 30), 90, accuracy: 1e-12)
        XCTAssertEqual(meter.update(dxCm: 30, dyCm: 0), -90, accuracy: 1e-12)
    }

    func testShortStepsUseNetDisplacementAndKeepTheirProgressWhileStopped() {
        var meter = VectorBendMeter()
        XCTAssertEqual(meter.update(dxCm: 25, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 15), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: -10), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 19), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 1), 90, accuracy: 1e-12)
    }

    func testAFullChordDiscardsIncompleteMotionFromBeforeTheCorner() {
        var meter = VectorBendMeter()
        XCTAssertEqual(meter.update(dxCm: 25, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 24, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 25), 90, accuracy: 1e-12)
        XCTAssertEqual(meter.update(dxCm: 1, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 24, dyCm: 0), -90, accuracy: 1e-12)
    }

    func testTheDeadZoneKeepsTheReferenceForGradualTurns() {
        var meter = VectorBendMeter()
        XCTAssertEqual(update(&meter, heading: 0), 0)
        XCTAssertEqual(update(&meter, heading: 1), 0)
        XCTAssertEqual(update(&meter, heading: 1.99), 0)
        XCTAssertEqual(update(&meter, heading: 2.5), 2.5, accuracy: 1e-12)
        XCTAssertEqual(update(&meter, heading: 3.5), 0)
        XCTAssertEqual(update(&meter, heading: 5), 2.5, accuracy: 1e-12)
    }

    func testHeadingWrapAndExactReversals() {
        var meter = VectorBendMeter()
        XCTAssertEqual(update(&meter, heading: 178), 0)
        XCTAssertEqual(update(&meter, heading: -178), 4, accuracy: 1e-12)
        XCTAssertEqual(update(&meter, heading: 178), -4, accuracy: 1e-12)
        meter.reset()
        XCTAssertEqual(meter.update(dxCm: 25, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: -25, dyCm: 0), 180, accuracy: 1e-12)
        XCTAssertEqual(meter.update(dxCm: 25, dyCm: 0), 180, accuracy: 1e-12)
    }

    func testInvalidIncrementsLeaveDirectionAndPartialChordIntact() {
        var meter = VectorBendMeter()
        XCTAssertEqual(meter.update(dxCm: 25, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 12), 0)
        XCTAssertEqual(meter.update(dxCm: .nan, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: .infinity), 0)
        XCTAssertEqual(meter.update(dxCm: .greatestFiniteMagnitude, dyCm: .greatestFiniteMagnitude), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 13), 90, accuracy: 1e-12)
    }

    func testResetClearsBothDirectionAndPartialChord() {
        var meter = VectorBendMeter()
        XCTAssertEqual(meter.update(dxCm: 25, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 10), 0)
        meter.reset()
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 20), 0)
        XCTAssertEqual(meter.update(dxCm: 25, dyCm: 0), 0)
        XCTAssertEqual(meter.update(dxCm: 0, dyCm: 25), 90, accuracy: 1e-12)
    }
}
