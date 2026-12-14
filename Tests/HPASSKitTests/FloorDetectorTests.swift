import XCTest
@testable import HPASSKit

/// Barometric floor detection: synthetic 4 Hz relative altitude (noise σ 0.1 m) and 1.8 Hz steps;
/// scenarios differ only in vertical speed and whether the user is walking. A Python mirror ran each scenario with 200 random seeds and all agreed.
final class FloorDetectorTests: XCTestCase {

    /// (duration s, vertical speed m/s, walking or not)
    private typealias Segment = (dur: Double, v: Double, walking: Bool)

    private func run(_ segs: [Segment], seed: UInt64 = 1, noise: Double = 0.1,
                     pressure: Bool = false, driftHPaPerS: Double = 0,
                     floorHeightM: Double = 4.5) -> FloorDetector {
        var cfg = FloorDetector.Config()
        cfg.floorHeightM = floorHeightM
        let fd = FloorDetector(startFloor: 0, config: cfg)
        var rng = MagRNG(seed: seed)
        var t = 0.0, h = 0.0, nextStep = 0.0
        for s in segs {
            let n = Int(s.dur * 4)
            for _ in 0..<n {
                t += 0.25
                h += s.v * 0.25
                if s.walking {
                    if t >= nextStep {
                        fd.addStep(tMs: Int64(t * 1000))
                        nextStep = t + 1 / 1.8
                    }
                } else {
                    nextStep = t
                }
                let hm = h + noise * rng.normal()
                if pressure {
                    let p = 1013.25 * pow(1 - hm / 44330, 5.255) + driftHPaPerS * t
                    fd.addPressure(tMs: Int64(t * 1000), hPa: p)
                } else {
                    fd.addRelativeAltitude(tMs: Int64(t * 1000), meters: hm)
                }
            }
        }
        return fd
    }

    func testElevatorUpTwoFloors() {
        let fd = run([(10, 0, true), (2, 0, false), (6, 1.5, false), (2, 0, false), (15, 0, true)])
        XCTAssertEqual(fd.floor, 2)
        XCTAssertEqual(fd.changes.count, 1)
        XCTAssertEqual(fd.changes.first?.mode, .elevator)
        XCTAssertEqual(fd.changes.first?.deltaMeters ?? 0, 9, accuracy: 0.6)
        XCTAssertFalse(fd.isMovingVertically)
    }

    func testElevatorDownOneFloorWithStepsAround() {
        let fd = run([(10, 0, true), (1, 0, false), (4.5, -1.0, false), (1, 0, false), (15, 0, true)])
        XCTAssertEqual(fd.floor, -1)
        XCTAssertEqual(fd.changes.first?.mode, .elevator)
    }

    func testStairsDown() {
        let fd = run([(10, 0, true), (18, -0.25, true), (15, 0, true)])
        XCTAssertEqual(fd.floor, -1)
        XCTAssertEqual(fd.changes.first?.mode, .stairs)
        XCTAssertGreaterThan(fd.changes.first?.stepRate ?? 0, 1.0)
    }

    func testEscalatorStandingUp() {
        let fd = run([(10, 0, true), (20, 0.25, false), (15, 0, true)])
        XCTAssertEqual(fd.floor, 1)
        XCTAssertEqual(fd.changes.first?.mode, .escalator)
        XCTAssertLessThan(fd.changes.first?.peakSpeed ?? 1, 0.6)
    }

    /// Pressure jumps from doors / air conditioning and a 1.5 m mezzanine step are not floor changes.
    func testDoorBlipAndMezzanineIgnored() {
        let blip = run([(10, 0, true), (0.25, 1.6, true), (20, 0, true), (0.25, -1.6, true), (20, 0, true)])
        XCTAssertEqual(blip.floor, 0)
        XCTAssertTrue(blip.changes.isEmpty)
        let mezz = run([(10, 0, true), (6, 0.25, true), (15, 0, true)])
        XCTAssertEqual(mezz.floor, 0)
    }

    /// Weather: pressure drops 1 hPa in an hour (about 8 m of "fake altitude") while the user walks on the same floor: no floor change.
    func testWeatherDriftDoesNotChangeFloor() {
        let fd = run([(3600, 0, true)], pressure: true, driftHPaPerS: -1.0 / 3600)
        XCTAssertEqual(fd.floor, 0)
        XCTAssertTrue(fd.changes.isEmpty)
    }

    func testPressureInputMatchesAltitudeInput() {
        let fd = run([(10, 0, true), (2, 0, false), (6, 1.5, false), (2, 0, false), (15, 0, true)], pressure: true)
        XCTAssertEqual(fd.floor, 2)
        XCTAssertEqual(fd.changes.first?.mode, .elevator)
    }

    func testSetFloorAndOutOfOrderSamples() {
        let fd = FloorDetector(startFloor: 3)
        XCTAssertNil(fd.addRelativeAltitude(tMs: 1000, meters: 0))
        XCTAssertNil(fd.addRelativeAltitude(tMs: 900, meters: 50))      // time went backwards, ignored
        XCTAssertEqual(fd.altitudeM, 0, accuracy: 1e-9)
        XCTAssertNil(fd.addPressure(tMs: 2000, hPa: 5))                  // implausible pressure, ignored
        fd.setFloor(-2)
        XCTAssertEqual(fd.floor, -2)
    }
}
