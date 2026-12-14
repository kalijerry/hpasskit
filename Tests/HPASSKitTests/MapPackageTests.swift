import Foundation
import XCTest
@testable import HPASSKit

final class MapPackageTests: XCTestCase {
    /// Map package compression is raw DEFLATE (no zlib header): data compressed elsewhere (here Python zlib, windowBits = -15) decodes, and our own round-trips
    func testRawDeflateInterop() throws {
        try XCTSkipUnless(MapPackage.compressionAvailable, "map package compression is only available on Apple platforms and Linux")
        let expected = Data(String(repeating: "HPMP raw deflate interop ", count: 40).utf8)
        let foreign = try XCTUnwrap(Data(base64Encoded: "8wjwDVAoSixXSElNy0ksSVXIzCtJLcovUPAYlRiVGJUYLhIA"))
        XCTAssertEqual(try MapPackage.zlib(foreign, compress: false), expected)
        let big = Data((0..<300_000).map { UInt8(truncatingIfNeeded: $0 * 7 + $0 / 977) })
        XCTAssertEqual(try MapPackage.zlib(try MapPackage.zlib(big, compress: true), compress: false), big)
        XCTAssertThrowsError(try MapPackage.zlib(foreign.prefix(10), compress: false))
    }

    func testRoundTrip() throws {
        try XCTSkipUnless(MapPackage.compressionAvailable, "map package compression is only available on Apple platforms and Linux")
        let b = MagneticFieldBuilder(widthCm: 2000, heightCm: 500, cellCm: 50)
        for x in stride(from: 0.0, to: 2000, by: 10) {
            for _ in 0..<6 { _ = b.add(position: Point2(x, 250), feature: MagneticFeature(total: 50 + sin(x / 100), vertical: -38.25, horizontal: 31)) }
        }
        var field = b.build()
        field.trackingTemperature = 3.25
        let ble = BLEFingerprintMap(cellCm: 200, cells: [], tags: ["88-A7-20-91": .init(x: 123.5, y: 456.25, maxRssi: -61, samples: 12)])
        let mapJSON = Data(#"{"width":2000,"height":500,"mapElementList":[]}"#.utf8)
        let meta = MapPackage.Meta(id: "store_x", name: "Test site", kind: "store", version: 1791361225163, source: "2 sessions")
        let pkg = try MapPackage.encode(meta: meta, mapJSON: mapJSON, field: field, ble: ble, worldMap: Data([1, 2, 3]))
        let c = try MapPackage.decode(pkg)
        XCTAssertEqual(c.meta.name, "Test site")
        XCTAssertEqual(c.meta.version, 1791361225163)
        XCTAssertEqual(c.meta.fieldCells, field.coveredCells)
        XCTAssertEqual(c.mapJSON, mapJSON)
        XCTAssertEqual(c.worldMap, Data([1, 2, 3]))
        XCTAssertEqual(c.field?.coveredCells, field.coveredCells)
        // The tracking likelihood calibration travels in the meta and returns to the field map after unpacking
        XCTAssertEqual(c.meta.trackingTemperature, 3.25)
        XCTAssertEqual(c.field?.trackingTemperature, 3.25)
        let p = Point2(725, 250)
        XCTAssertEqual(c.field!.sample(at: p)!.mean.total, field.sample(at: p)!.mean.total, accuracy: 0.01)
        XCTAssertEqual(c.field!.sample(at: p)!.mean.vertical, -38.25, accuracy: 0.01)
        XCTAssertEqual(c.ble?.tags["88-A7-20-91"]?.x ?? 0, 123.5, accuracy: 0.01)
        XCTAssertEqual(c.ble?.tags["88-A7-20-91"]?.maxRssi ?? 0, -61, accuracy: 0.5)
        XCTAssertThrowsError(try MapPackage.decode(Data([1, 2, 3])))
    }

    func testPaintSectionAndMerge() throws {
        try XCTSkipUnless(MapPackage.compressionAvailable, "map package compression is only available on Apple platforms and Linux")
        let cross = CrossSegment(code: "C1", a: Point2(100, 100), b: Point2(900, 100), lineWidth: 200)
        let a = CoveragePaint(crosses: [cross], widthCm: 1000, heightCm: 400)
        for x in stride(from: 100.0, through: 500, by: 20) { a.paint(at: Point2(x, 100)) }
        let meta = MapPackage.Meta(id: "m", name: "M", kind: "store", version: 1)
        let pkg = try MapPackage.encode(meta: meta, mapJSON: Data("{}".utf8), field: nil, ble: nil, worldMap: nil, paint: a.serialized(), tagCSV: Data("ESL_ID,Aisle\nA,1".utf8))
        let c = try MapPackage.decode(pkg)
        XCTAssertEqual(c.paint, a.serialized())
        XCTAssertEqual(c.tagCSV.map { String(decoding: $0, as: UTF8.self) }, "ESL_ID,Aisle\nA,1")
        // Another stretch on this phone + this cloud stretch → both present after merging
        let b = CoveragePaint(crosses: [cross], widthCm: 1000, heightCm: 400)
        for x in stride(from: 600.0, through: 900, by: 20) { b.paint(at: Point2(x, 100)) }
        let before = b.paintedCells
        XCTAssertTrue(b.merge(c.paint!))
        XCTAssertEqual(b.paintedCells, before + a.paintedCells)
        let m = CoveragePaint(crosses: [cross], widthCm: 1000, heightCm: 400)
        XCTAssertTrue(m.load(CoveragePaint.mergeSerialized(a.serialized(), b.serialized())))
        XCTAssertEqual(m.paintedCells, b.paintedCells)
        // Old packages (5 parts, no paint or tag table) still load
        #if canImport(Darwin)
        let old = try MapPackage.encode(meta: meta, mapJSON: Data("{}".utf8), field: nil, ble: nil, worldMap: nil)
        let raw = try (old as NSData).decompressed(using: .zlib) as Data
        let trimmed = try (raw.dropLast(12) as NSData).compressed(using: .zlib) as Data
        let oc = try MapPackage.decode(trimmed)
        XCTAssertNil(oc.paint); XCTAssertNil(oc.tagCSV)
        #endif
    }
}
