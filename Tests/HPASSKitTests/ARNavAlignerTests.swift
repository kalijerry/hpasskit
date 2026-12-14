import XCTest
@testable import HPASSKit

final class ARNavAlignerTests: XCTestCase {
    /// Map = R(φ)·a + o. Walk an L-shaped route; ARKit coordinates generated from the true transform.
    private func walk(phi: Double, o: Point2, steps: Int = 60, start: Point2 = Point2(1000, 1000)) -> [(m: Point2, a: Point2)] {
        var out: [(Point2, Point2)] = []
        let c = cos(-phi), s = sin(-phi)
        for i in 0..<steps {
            // First half toward +x, second half toward +y, 15 cm per step
            let m = i < steps / 2 ? start + Point2(Double(i) * 15, 0)
                                  : start + Point2(Double(steps / 2) * 15, Double(i - steps / 2) * 15)
            let d = m - o
            out.append((m, Point2(d.x * c - d.y * s, d.x * s + d.y * c)))
        }
        return out
    }

    func testWaitsForFixThenAsksToWalkThenReady() {
        let al = ARNavAligner()
        XCTAssertEqual(al.update(tSec: 0, map: nil, positionTrusted: false, ar: Point2(0, 0), trackingNormal: true), .waitingForFix)
        let pts = walk(phi: 0.7, o: Point2(300, -200))
        var sawWalk = false
        var t = 0.0
        for p in pts {
            t += 0.2
            let st = al.update(tSec: t, map: p.m, positionTrusted: true, ar: p.a, trackingNormal: true)
            if case .walkToAlign = st { sawWalk = true }
        }
        XCTAssertTrue(sawWalk)
        XCTAssertEqual(al.status, .ready)
        let tr = try! XCTUnwrap(al.transform)
        XCTAssertEqual(tr.phi, 0.7, accuracy: 0.02)
        // The transform maps map points to the matching ARKit points
        let last = pts.last!
        XCTAssertLessThan(tr.toAR(last.m).distance(to: last.a), 20)
        XCTAssertLessThan(tr.toAR(pts[10].m).distance(to: pts[10].a), 40)
    }

    func testLockedRouteBarelyMovesThenRelocks() {
        let al = ARNavAligner()
        let pts = walk(phi: -1.2, o: Point2(0, 0))
        var t = 0.0
        for p in pts { t += 0.2; al.update(tSec: t, map: p.m, positionTrusted: true, ar: p.a, trackingNormal: true) }
        XCTAssertTrue(al.locked)
        let a = pts.last!.a, m = pts.last!.m
        // After locking, the magnetic position jitters 1 m: the on-screen route barely moves (< 3 cm within 0.2 s)
        t += 0.2
        al.update(tSec: t, map: m + Point2(100, 0), positionTrusted: true, ar: a, trackingNormal: true)
        XCTAssertLessThan(al.transform!.toMap(a).distance(to: m), 3)
        // Jitters back: still in place
        t += 0.2
        al.update(tSec: t, map: m, positionTrusted: true, ar: a, trackingNormal: true)
        XCTAssertLessThan(al.transform!.toMap(a).distance(to: m), 3)
        // Relocalisation jumps 8 m: no immediate jump
        t += 0.2
        al.update(tSec: t, map: m + Point2(800, 0), positionTrusted: true, ar: a, trackingNormal: true)
        XCTAssertGreaterThan(al.transform!.toMap(a).distance(to: m + Point2(800, 0)), 700)
        // Persists over 3 s: jump
        for _ in 0..<16 {
            t += 0.2
            al.update(tSec: t, map: m + Point2(800, 0), positionTrusted: true, ar: a, trackingNormal: true)
        }
        XCTAssertLessThan(al.transform!.toMap(a).distance(to: m + Point2(800, 0)), 20)
    }

    func testBeforeLockSmallCorrectionSlides() {
        let al = ARNavAligner()
        al.maxResidualCm = 0      // never counts as aligned → no lock
        let pts = walk(phi: 0.4, o: Point2(0, 0))
        var t = 0.0
        for p in pts { t += 0.2; al.update(tSec: t, map: p.m, positionTrusted: true, ar: p.a, trackingNormal: true) }
        XCTAssertFalse(al.locked)
        let a = pts.last!.a, m = pts.last!.m
        t += 0.2
        al.update(tSec: t, map: m + Point2(100, 0), positionTrusted: true, ar: a, trackingNormal: true)
        let moved = al.transform!.toMap(a).distance(to: m)
        XCTAssertGreaterThan(moved, 5)
        XCTAssertLessThan(moved, 40)
    }

    func testLostAndTrackingLimitedHideRoute() {
        let al = ARNavAligner()
        let pts = walk(phi: 0.3, o: Point2(50, 50))
        var t = 0.0
        for p in pts { t += 0.2; al.update(tSec: t, map: p.m, positionTrusted: true, ar: p.a, trackingNormal: true) }
        XCTAssertEqual(al.status, .ready)
        let p = pts.last!
        t += 0.2
        XCTAssertEqual(al.update(tSec: t, map: p.m, positionTrusted: false, ar: p.a, trackingNormal: true), .positionLost)
        // Tracking abnormal: unchanged within a 1 s grace period, limited only after that
        t += 0.2
        XCTAssertEqual(al.update(tSec: t, map: p.m, positionTrusted: true, ar: p.a, trackingNormal: false), .ready)
        t += 1.2
        XCTAssertEqual(al.update(tSec: t, map: p.m, positionTrusted: true, ar: p.a, trackingNormal: false), .trackingLimited)
        t += 0.2
        XCTAssertEqual(al.update(tSec: t, map: p.m, positionTrusted: true, ar: p.a, trackingNormal: true), .ready)
    }

    func testMismatchedShapeIsNotReady() {
        let al = ARNavAligner()
        // ARKit goes +x then −y (left turn) while the map goes +x then +y (right turn): shapes do not match (mirror)
        var t = 0.0
        for i in 0..<60 {
            t += 0.2
            let m = i < 30 ? Point2(Double(i) * 15, 0) : Point2(450, Double(i - 30) * 15)
            al.update(tSec: t, map: m, positionTrusted: true, ar: i < 30 ? Point2(Double(i) * 15, 0) : Point2(450, -Double(i - 30) * 15), trackingNormal: true)
        }
        XCTAssertNotEqual(al.status, .ready)
    }

    /// Real positioning tracks jitter and step length is off: should still align with ±40 cm map-position jitter and 8% overall length error.
    func testNoisyRealisticTrackStillAligns() {
        let al = ARNavAligner()
        let pts = walk(phi: 2.0, o: Point2(-400, 900), steps: 80)
        var t = 0.0
        var seed: UInt64 = 42
        func noise() -> Double {
            seed = seed &* 6364136223846793005 &+ 1442695040888963407
            return Double(seed >> 33) / Double(1 << 31) * 80 - 40
        }
        let start = pts[0].m
        for p in pts {
            t += 0.2
            let m = start + (p.m - start) * 1.08 + Point2(noise(), noise())
            al.update(tSec: t, map: m, positionTrusted: true, ar: p.a, trackingNormal: true)
        }
        XCTAssertEqual(al.status, .ready)
        XCTAssertEqual(al.transform!.phi, 2.0, accuracy: 0.08)
    }

    func testRouteAheadSlice() {
        let route = [Point2(0, 0), Point2(1000, 0), Point2(1000, 1000)]
        let s = RouteAhead.slice(route, from: Point2(400, 30), lengthCm: 800)
        XCTAssertEqual(s.first!.x, 400, accuracy: 0.1)
        XCTAssertEqual(s.first!.y, 0, accuracy: 0.1)
        XCTAssertEqual(s.count, 3)
        XCTAssertEqual(s.last!.x, 1000, accuracy: 0.1)
        XCTAssertEqual(s.last!.y, 200, accuracy: 0.1)
        XCTAssertTrue(RouteAhead.slice([Point2(0, 0)], from: .zero, lengthCm: 100).isEmpty)
        // Already at the destination
        XCTAssertTrue(RouteAhead.slice(route, from: Point2(1000, 1000), lengthCm: 500).isEmpty)
    }
}
