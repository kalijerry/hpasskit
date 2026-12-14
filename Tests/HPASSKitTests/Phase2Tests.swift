import Foundation
import XCTest
@testable import HPASSKit

final class Phase2Tests: XCTestCase {
    private let crosses = [CrossSegment(code: "W", a: Point2(100, 500), b: Point2(2100, 500), lineWidth: 200),
                           CrossSegment(code: "N", a: Point2(100, 900), b: Point2(2100, 900), lineWidth: 80)]

    /// A 2 m wide corridor gets three passes (both sides + middle, wider than 4 brush radii), a 0.8 m one gets one; after painting one pass the next goes elsewhere
    func testPlannerLanesAndNext() {
        let p = CoveragePaint(crosses: crosses, widthCm: 2300, heightCm: 1200)
        let plan = SurveyPlanner(crosses: crosses, radiusCm: p.radiusCm)
        XCTAssertEqual(plan.lanes.filter { $0.corridor == "W" }.count, 3)
        XCTAssertEqual(plan.lanes.filter { $0.corridor == "N" }.count, 1)
        let n1 = plan.next(from: Point2(100, 440), paint: p)!
        XCTAssertEqual(n1.lane.corridor, "W")
        XCTAssertEqual(n1.from.distance(to: Point2(100, 440)), 0, accuracy: 60)
        let before = plan.remainingCm(p)
        for x in stride(from: 100.0, through: 2100, by: 15) { p.paint(at: Point2(x, n1.from.y)) }
        XCTAssertLessThan(plan.remainingCm(p), before - 1500)
        let n2 = plan.next(from: Point2(2100, n1.from.y), paint: p)!
        XCTAssertNotEqual(n2.from.y, n1.from.y, accuracy: 10)      // switches to the other side or another corridor
    }

    /// Incremental build: the accumulated state saved and reloaded keeps every BLE tag; the allow-list filter applies
    func testBLEStateRoundTripAndWhitelist() throws {
        let b = BLEFingerprintBuilder(widthCm: 2300, heightCm: 1200)
        b.whitelist = ["AA-AA-AA-AA", "BB-BB-BB-BB"]
        for i in 0..<20 {
            let p = Point2(100 + Double(i) * 50, 500)
            b.add(position: p, id: "AA-AA-AA-AA", rssi: -60)
            b.add(position: p, id: "BB-BB-BB-BB", rssi: -70)
            b.add(position: p, id: "CC-CC-CC-CC", rssi: -65)       // not on the list
        }
        let data = try JSONEncoder().encode(b.state())
        let b2 = BLEFingerprintBuilder(state: try JSONDecoder().decode(BLEFingerprintBuilder.State.self, from: data))
        let m = b2.build()
        XCTAssertEqual(Set(m.tags.keys), ["AA-AA-AA-AA", "BB-BB-BB-BB"])
        XCTAssertEqual(BLEFingerprintBuilder.parseIdList("id\n88-a7-20-91, x\nFE-D7-85-92").count, 2)
    }

    /// "Tags" heard everywhere (devices moving with the user) do not go into the fingerprint
    func testMovingDeviceRejected() {
        let b = BLEFingerprintBuilder(widthCm: 10000, heightCm: 1200)
        for i in 0..<100 {
            let p = Point2(100 + Double(i) * 90, 500)
            b.add(position: p, id: "PHONE", rssi: -50)                // loud for the whole 90 m walk
            if i < 10 { b.add(position: p, id: "TAG", rssi: -60) }    // heard only in the first 9 m
        }
        let m = b.build()
        XCTAssertNil(m.tags["PHONE"])
        XCTAssertNotNil(m.tags["TAG"])
    }
}
