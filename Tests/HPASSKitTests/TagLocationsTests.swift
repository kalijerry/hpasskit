import Foundation
import XCTest
@testable import HPASSKit

final class TagLocationsTests: XCTestCase {
    func testParseAndSeed() {
        let map = StoreMap(width: 5000, height: 3000, shelves: [
            ShelfRect(code: "Shelf-002-07", x: 1000, y: 500, width: 120, height: 60, rotation: 0),
            ShelfRect(code: "Shelf-26-14", x: 2000, y: 800, width: 120, height: 60, rotation: 0),
        ], crosses: [])
        let csv = "\u{FEFF}ESL_ID,configuredPlanogramName,Aisle,Bay,Shelf,ShelfSeq,productCode,planoName\r\n"
            + "88-A7-20-91,A002 - 07 - LM - 1023,A002,07,LM,1023,1000000000017,PET CARE\r\n"
            + "88-A9-D9-91,,,,,,1000000000024,\r\n"
            + "9B-00-00-91,A026 - 14 - LM - 1,A026,14,LM,1,123,\"PAINT, WHITE\"\r\n"
        let locs = TagLocations.parse(csv, map: map)
        XCTAssertEqual(locs.count, 3)
        XCTAssertEqual(locs[0].shelfCode, "Shelf-002-07")
        XCTAssertEqual(locs[0].position?.x, 1000)
        XCTAssertNil(locs[1].position)
        XCTAssertEqual(locs[2].shelfCode, "Shelf-26-14")          // map code without zero padding
        XCTAssertEqual(locs[2].plano, "PAINT, WHITE")
        // Base map: table first; learned replaces it only if far off (with enough readings); learned fills tags missing from the table
        let learned = BLEFingerprintMap(cellCm: 200, cells: [], tags: [
            "88-A7-20-91": .init(x: 1200, y: 500, maxRssi: -60, samples: 30),     // 2 m off: keep the table
            "9B-00-00-91": .init(x: 4000, y: 2500, maxRssi: -60, samples: 30),    // > 10 m off: use the learned one
            "FF-FF-FF-FF": .init(x: 10, y: 10, maxRssi: -60, samples: 3),
        ])
        let m = TagLocations.seededBLEMap(locs, learned: learned)
        XCTAssertEqual(m.tags["88-A7-20-91"]?.x, 1000)
        XCTAssertEqual(m.tags["9B-00-00-91"]?.x, 4000)
        XCTAssertNotNil(m.tags["FF-FF-FF-FF"])
        XCTAssertEqual(TagLocations.mismatches(locs, learned: learned).map(\.id), ["9B-00-00-91"])
    }
}
