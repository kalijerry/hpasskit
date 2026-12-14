import XCTest
@testable import HPASSKit

/// Quality scoring during survey: synthetic 10 Hz poses + field, walking along x at 1 m/s
final class CollectionQualityTests: XCTestCase {
    private let T0: Int64 = 1_700_000_000_000

    /// Walk for `seconds`. tracking / magShape: whether tracking is normal at sample k (one per 0.1 s), and the extra field shape difference (µT)
    @discardableResult
    private func walk(_ m: CollectionQualityMonitor, seconds: Int, speedMS: Double = 1.0,
                      tracking: (Int) -> Bool = { _ in true }, magShape: (Int) -> Double = { _ in 0 },
                      each: ((Int, Int64) -> Void)? = nil) -> Int64 {
        var t = T0
        for k in 0..<(seconds * 10) {
            t = T0 + Int64(k * 100)
            let x = Double(k) * speedMS * 10
            let ok = tracking(k)
            m.pose(tMs: t, position: ok ? Point2(x, 0) : nil, trackingOK: ok, speedMS: speedMS, imuHz: 100)
            let f = 45 + 5 * sin(x / 200)
            m.mag(tMs: t, totalUT: f + 12 + magShape(k), expectedUT: f)   // overall offset of 12 µT (not a problem)
            each?(k, t)
        }
        return t
    }

    func testGoodWalkKeepsEverything() {
        let m = CollectionQualityMonitor()
        let t = walk(m, seconds: 120)
        XCTAssertNil(m.live.stopReason)
        XCTAssertEqual(m.live.level, .good)
        let q = m.finish(tMs: t)
        XCTAssertTrue(q.kept, q.reason ?? "")
        XCTAssertEqual(q.score, 100)
        XCTAssertEqual(q.grade, "Good")
        XCTAssertEqual(q.counted, 12)
        XCTAssertEqual(q.bad, 0)
        XCTAssertTrue(q.droppedSpansMs.isEmpty)
    }

    func testTrackingLostAutoStopsAndRejects() {
        let m = CollectionQualityMonitor()
        var stoppedAt: Int?
        // First 60 s normal, last 40 s ARKit lost tracking
        let t = walk(m, seconds: 100, tracking: { $0 < 600 }, each: { k, _ in
            if stoppedAt == nil, m.live.stopReason != nil { stoppedAt = k }
        })
        XCTAssertNotNil(m.live.stopReason)
        // Stops only after 3 poor windows in a row (30 s): windows 6, 7, 8 poor, stop at the end of window 8 (90 s)
        XCTAssertEqual(stoppedAt, 900)
        XCTAssertTrue(m.live.stopReason?.contains("Camera lost tracking") ?? false, m.live.stopReason ?? "")
        let q = m.finish(tMs: t, autoStopped: true)
        XCTAssertTrue(q.autoStopped)
        XCTAssertEqual(q.bad, 4)
        XCTAssertFalse(q.kept)                                  // 4 of 10 windows poor > 30%
        XCTAssertEqual(q.issueCounts["tracking"], 4)
        // Poor windows are dropped together with the one before (window 5)
        XCTAssertEqual(q.droppedSpansMs, [[T0 + 50_000, T0 + 100_000]])
    }

    func testShortSessionRejected() {
        let m = CollectionQualityMonitor()
        let q = m.finish(tMs: walk(m, seconds: 10))
        XCTAssertFalse(q.kept)
        XCTAssertTrue(q.reason?.hasPrefix("Too short") ?? false, q.reason ?? "")
    }

    func testMagMismatchDropsOneWindowWithNeighbours() {
        let m = CollectionQualityMonitor()
        // Window 5 (50–60 s): field shape does not match the existing map
        let t = walk(m, seconds: 120, magShape: { k in (500..<600).contains(k) ? 15 * sin(Double(k)) : 0 })
        XCTAssertNil(m.live.stopReason)
        let q = m.finish(tMs: t)
        let w5 = q.windowList[5]
        XCTAssertTrue(w5.bad)
        XCTAssertTrue(w5.issues.contains(.magMismatch))
        XCTAssertEqual(q.bad, 1)
        XCTAssertTrue(q.kept, q.reason ?? "")                   // 1/12 windows poor, used as a whole
        XCTAssertNil(q.mapStale)
        XCTAssertEqual(q.droppedSpansMs, [[T0 + 40_000, T0 + 70_000]])
        XCTAssertEqual(q.droppedSpans, [[40, 70]])
    }

    /// The whole session disagrees with the existing map (stale map / surveyed with a magnetic accessory): no auto stop, no rejection, marked mapStale so the cloud can rebuild from it
    func testWholeSessionMapMismatchMeansStaleMap() {
        let m = CollectionQualityMonitor()
        let t = walk(m, seconds: 120, magShape: { k in 15 * sin(Double(k)) })
        XCTAssertNil(m.live.stopReason)
        let q = m.finish(tMs: t)
        XCTAssertEqual(q.mapStale, true)
        XCTAssertTrue(q.kept, q.reason ?? "")
        XCTAssertEqual(q.bad, 0)
        XCTAssertTrue(q.droppedSpansMs.isEmpty)
        XCTAssertGreaterThan(q.issueCounts["magMismatch"] ?? 0, 6)      // issues are still recorded
    }

    /// A stale map does not excuse other problems: losing tracking still stops
    func testStaleMapStillStopsOnTrackingLoss() {
        let m = CollectionQualityMonitor()
        walk(m, seconds: 100, tracking: { $0 < 600 }, magShape: { k in 15 * sin(Double(k)) })
        XCTAssertTrue(m.live.stopReason?.contains("Camera lost tracking") ?? false, m.live.stopReason ?? "")
    }

    func testBigCorrectionMarksDrift() {
        let m = CollectionQualityMonitor()
        let t = walk(m, seconds: 60, each: { k, t in if k == 350 { m.correction(tMs: t, jumpCm: 800) } })
        let q = m.finish(tMs: t)
        XCTAssertTrue(q.windowList[3].issues.contains(.jump))
        XCTAssertEqual(q.bad, 1)
    }

    func testLiveHintWhileWalkingTooFast() {
        let m = CollectionQualityMonitor()
        walk(m, seconds: 3, speedMS: 2.0)
        XCTAssertTrue(m.live.issues.contains(.tooFast))
        XCTAssertNil(m.live.score)                              // no complete window yet
    }

    func testQualityJSONReadBackByLoader() throws {
        let dir = FileManager.default.temporaryDirectory.appendingPathComponent("cq-\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        defer { try? FileManager.default.removeItem(at: dir) }
        XCTAssertTrue(SurveySessionLoader.qualityDrops(dir).isEmpty)       // old sessions: not scored, nothing dropped
        XCTAssertNil(SurveySessionLoader.qualityRejected(dir))

        let m = CollectionQualityMonitor()
        let q = m.finish(tMs: walk(m, seconds: 100, tracking: { $0 < 600 }))
        try q.write(to: dir)
        XCTAssertEqual(SurveySessionLoader.qualityDrops(dir), [(T0 + 50_000)...(T0 + 100_000)])
        XCTAssertNotNil(SurveySessionLoader.qualityRejected(dir))

        let ok = CollectionQualityMonitor()
        try ok.finish(tMs: walk(ok, seconds: 60)).write(to: dir)
        XCTAssertNil(SurveySessionLoader.qualityRejected(dir))
    }
}
