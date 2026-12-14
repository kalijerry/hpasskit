import Foundation
import XCTest
@testable import HPASSKit

final class CorridorLockTests: XCTestCase {
    /// Walk along a vertical corridor with the track heading off by 6° and 150 cm sideways (outside the corridor): after automatic corridor snapping it should return near the centre line.
    func testPullsTiltedWalkBackOntoCorridor() {
        let cross = CrossSegment(code: "C", a: Point2(1000, 0), b: Point2(1000, 4000), lineWidth: 200)
        let lock = CorridorLock(crosses: [cross])
        let err = 6.0 * Double.pi / 180
        var pRef = Point2(1150, 100), aRef = Point2.zero, phi = err
        var last = Point2.zero
        for i in 0...300 {
            let a = Point2(0, Double(i) * 10)         // 30 m straight in ARKit
            let d = a - aRef
            var p = Point2(pRef.x + d.x * cos(phi) - d.y * sin(phi), pRef.y + d.x * sin(phi) + d.y * cos(phi))
            if let fix = lock.update(p) { phi += fix.dPhi; p = p + fix.shift; pRef = p; aRef = a }
            last = p
        }
        XCTAssertLessThan(abs(phi), 1 * Double.pi / 180)
        XCTAssertLessThan(abs(last.x - 1000), 75)   // pulled back inside the corridor (half-width 100 − 30), not forced to the exact centre
        XCTAssertGreaterThan(lock.corrections, 5)
    }

    /// Crossing (direction far from the corridor's) is not corrected.
    func testIgnoresCrossingWalk() {
        let cross = CrossSegment(code: "C", a: Point2(1000, 0), b: Point2(1000, 4000), lineWidth: 200)
        let lock = CorridorLock(crosses: [cross])
        var n = 0
        for i in 0...100 { if lock.update(Point2(500 + Double(i) * 10, 2000)) != nil { n += 1 } }
        XCTAssertEqual(n, 0)
    }
}
