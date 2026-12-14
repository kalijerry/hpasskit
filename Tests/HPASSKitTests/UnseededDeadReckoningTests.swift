import Foundation
import XCTest
@testable import HPASSKit

final class UnseededDeadReckoningTests: XCTestCase {
    func testStandaloneReplayNeedsOnlyIMUAndIgnoresMagneticHeading() throws {
        let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        defer { try? FileManager.default.removeItem(at: folder) }

        func replay(_ name: String, magnetic: String) throws -> [DeadReckoningDump.Row] {
            let file = folder.appendingPathComponent(name)
            let header = "t_ms,ax,ay,az,gx,gy,gz,mx,my,mz"
            let records = (0..<500).map { i in
                let walking = 9.81 + 3 * sin(Double(i) * 2 * .pi * 2 / 50)
                return "\(1000 + 20 * i),0,0,\(walking),0,0,0,\(magnetic)"
            }
            try ([header] + records).joined(separator: "\n").write(to: file, atomically: true, encoding: .utf8)
            return try DeadReckoningDump.runUnseeded(imuCSV: file)
        }

        let east = try replay("east.csv", magnetic: "50,0,0")
        let west = try replay("west.csv", magnetic: "-50,0,0")
        XCTAssertFalse(east.isEmpty)
        XCTAssertGreaterThan(east.last?.stepCount ?? 0, 0)
        XCTAssertEqual(east.map(\.tMs), west.map(\.tMs))
        XCTAssertEqual(east.map(\.headingRad), west.map(\.headingRad))
        XCTAssertEqual(east.map(\.position), west.map(\.position))
        XCTAssertTrue(east.allSatisfy { $0.reference == nil })
    }

    func testSmallMapProfileMatchesUnseededTurnAwareFusion() throws {
        let file = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        defer { try? FileManager.default.removeItem(at: file) }
        let header = "t_ms,ax,ay,az,gx,gy,gz,mx,my,mz"
        let records = (0..<500).map { i in
            let walking = 9.81 + 3 * sin(Double(i) * 2 * .pi * 2 / 50)
            let turn = (200..<250).contains(i) ? 1.57 : 0
            return "\(1000 + 20 * i),0,0,\(walking),0,0,\(turn),0,0,0"
        }
        try ([header] + records).joined(separator: "\n").write(to: file, atomically: true, encoding: .utf8)
        let fusion = SessionEvaluator.replayFusion(start: .zero, headingRad: 0, carryMotion: true,
                                                   mapAreaM2: 500)
        XCTAssertTrue(fusion.config.turnAwarePDR)
        var positions: [Point2] = []
        for line in records {
            let sample = try XCTUnwrap(IMUSample.fromCSV(line.split(separator: ",")))
            if let tick = fusion.process(sample) { positions.append(tick.position) }
        }
        let small = try DeadReckoningDump.runUnseeded(imuCSV: file, mapAreaM2: 500)
        let legacy = try DeadReckoningDump.runUnseeded(imuCSV: file)
        XCTAssertGreaterThan(small.last?.stepCount ?? 0, 0)
        XCTAssertTrue(small.allSatisfy { $0.reference == nil })
        XCTAssertEqual(small.map(\.position), positions)
        XCTAssertNotEqual(legacy.map(\.position), positions)
    }
}
