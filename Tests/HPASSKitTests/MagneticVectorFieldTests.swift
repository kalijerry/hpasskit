import Foundation
import XCTest
@testable import HPASSKit

final class MagneticVectorFieldTests: XCTestCase {
    /// A 6 m × 3 m open room on the 12.5 cm lattice.
    private func room() -> WalkableMap {
        let floor = [[Point2(0, 0), Point2(600, 0), Point2(600, 300), Point2(0, 300)]]
        return WalkableMap(floor: floor, obstacles: [], widthCm: 600, heightCm: 300, cellCm: 12.5)
    }

    /// Straight walk along y = 150 with a field that varies along x.
    private func walk(offsetCm: Double = 0, scale: Double = 1) -> [MagneticVectorField.Sample] {
        stride(from: 50.0, through: 550, by: 25).map { x in
            .init(p: Point2(x, 150 + offsetCm), field: SIMD3(20 + x / 50 * scale, -5, -40))
        }
    }

    func testNeedsTwoSurveys() {
        XCTAssertNil(MagneticVectorField.build(surveys: [[walk()]], walkable: room()))
    }

    func testTwoSurveysCoverTheCorridor() throws {
        let field = try XCTUnwrap(MagneticVectorField.build(surveys: [[walk()], [walk(offsetCm: 10)]], walkable: room()))
        XCTAssertTrue(field.matches(widthCm: 600, heightCm: 300))
        XCTAssertGreaterThan(field.supportedPatchCount, 100)
        let v = try XCTUnwrap(field.sample(Point2(300, 155)))
        XCTAssertEqual(v.x, 26, accuracy: 0.3)
        XCTAssertEqual(v.y, -5, accuracy: 1e-9)
        XCTAssertEqual(v.z, -40, accuracy: 1e-9)
        // The kernel reaches 65 cm, not the far wall.
        XCTAssertNil(field.sample(Point2(300, 280)))
        // No extrapolation far beyond the run's endpoints.
        XCTAssertNil(field.sample(Point2(5, 150)))
    }

    func testSurveysAverageWithEqualWeight() throws {
        // A survey walking the same line twice must not outweigh the other survey.
        let a = [walk(), walk()], b = [walk(scale: 0)]
        let field = try XCTUnwrap(MagneticVectorField.build(surveys: [a, b], walkable: room()))
        let v = try XCTUnwrap(field.sample(Point2(300, 150)))
        XCTAssertEqual(v.x, (26 + 20) / 2, accuracy: 0.3)
    }

    func testRejectsCoarseRaster() {
        let coarse = WalkableMap(floor: [[Point2(0, 0), Point2(600, 0), Point2(600, 300), Point2(0, 300)]],
                                 obstacles: [], widthCm: 600, heightCm: 300)
        XCTAssertNil(MagneticVectorField.build(surveys: [[walk()], [walk()]], walkable: coarse))
    }

    func testPackageSectionRoundTrip() throws {
        let field = try XCTUnwrap(MagneticVectorField.build(surveys: [[walk()], [walk(offsetCm: 10)]], walkable: room()))
        let back = try MagneticVectorField.decoded(field.encoded())
        XCTAssertEqual(back.columns, field.columns)
        XCTAssertEqual(back.rows, field.rows)
        XCTAssertEqual(back.supportedPatchCount, field.supportedPatchCount)
        for x in stride(from: 100.0, through: 500, by: 37) {
            let p = Point2(x, 152)
            let a = try XCTUnwrap(field.sample(p)), b = try XCTUnwrap(back.sample(p))
            XCTAssertEqual(a.x, b.x, accuracy: 0.01)
            XCTAssertEqual(a.y, b.y, accuracy: 0.01)
            XCTAssertEqual(a.z, b.z, accuracy: 0.01)
        }
    }

    func testDecodeRejectsOutOfRangePatch() {
        var d = Data()
        func put<T: FixedWidthInteger>(_ v: T) { withUnsafeBytes(of: v.littleEndian) { d.append(contentsOf: $0) } }
        put(Float32(12.5).bitPattern); put(UInt32(3)); put(UInt32(3)); put(UInt32(1)); put(UInt32(4))
        XCTAssertThrowsError(try MagneticVectorField.decoded(d))
    }

    func testPackageCarriesVectorField() throws {
        try XCTSkipUnless(MapPackage.compressionAvailable, "map package compression is only available on Apple platforms and Linux")
        let field = try XCTUnwrap(MagneticVectorField.build(surveys: [[walk()], [walk(offsetCm: 10)]], walkable: room()))
        let meta = MapPackage.Meta(id: "room_x", name: "Office", kind: "room", version: 1)
        let pkg = try MapPackage.encode(meta: meta, mapJSON: Data("{}".utf8), field: nil, ble: nil, worldMap: nil,
                                        vectorField: field)
        let c = try MapPackage.decode(pkg)
        XCTAssertEqual(c.meta.vectorPatches, field.supportedPatchCount)
        XCTAssertEqual(c.vectorField?.supportedPatchCount, field.supportedPatchCount)
        let old = try MapPackage.decode(try MapPackage.encode(meta: meta, mapJSON: Data("{}".utf8), field: nil, ble: nil, worldMap: nil))
        XCTAssertNil(old.vectorField)
    }

    func testPriorPoolsCellsSeenByTwoSurveys() throws {
        let field = try XCTUnwrap(MagneticVectorField.build(surveys: [[walk()], [walk(offsetCm: 10)]], walkable: room()))
        let prior = try XCTUnwrap(VectorPrior(field: field, surveys: [[walk()], [walk(offsetCm: 10)]]))
        // 1 m cells along y = 150 from x = 50 … 550: six cells, all seen by both surveys.
        XCTAssertEqual(prior.indexCells.count, 6)
        let single = try XCTUnwrap(VectorPrior(field: field, surveys: [[walk()]]))
        XCTAssertTrue(single.indexCells.isEmpty)
        // The index built from pooled cells equals the one built from the sessions.
        let sessions = [walk(), walk(offsetCm: 10)].map { $0.map { VectorSequenceIndex.Observation(position: $0.p, field: $0.field) } }
        let a = try XCTUnwrap(VectorSequenceIndex(widthCm: 600, heightCm: 300, sessions: sessions))
        let b = try XCTUnwrap(VectorSequenceIndex(widthCm: 600, heightCm: 300, cells: prior.indexCells.map {
            VectorSequenceIndex.Observation(position: $0.p, field: $0.field) }))
        XCTAssertEqual(a.cellCount, b.cellCount)
    }

    func testPriorRoundTripsThroughPackageAndFile() throws {
        let field = try XCTUnwrap(MagneticVectorField.build(surveys: [[walk()], [walk(offsetCm: 10)]], walkable: room()))
        let prior = try XCTUnwrap(VectorPrior(field: field, surveys: [[walk()], [walk(offsetCm: 10)]]))
        let file = try VectorPrior.decoded(prior.encoded())
        XCTAssertEqual(file.field.supportedPatchCount, field.supportedPatchCount)
        XCTAssertEqual(file.indexCells.count, prior.indexCells.count)
        for (x, y) in zip(file.indexCells, prior.indexCells) {
            XCTAssertEqual(x.p.x, y.p.x, accuracy: 1e-3)
            XCTAssertEqual(x.field.x, y.field.x, accuracy: 1e-4)
        }
        XCTAssertThrowsError(try VectorPrior.decodedIndex(Data([1, 0, 0, 0])))
        try XCTSkipUnless(MapPackage.compressionAvailable, "map package compression is only available on Apple platforms and Linux")
        let meta = MapPackage.Meta(id: "room", name: "room", kind: "room", version: 1)
        let data = try MapPackage.encode(meta: meta, mapJSON: Data("{}".utf8), field: nil, ble: nil, worldMap: nil,
                                         vectorField: field, vectorIndex: prior.indexCells)
        let c = try MapPackage.decode(data)
        XCTAssertEqual(c.vectorIndex?.count, prior.indexCells.count)
        XCTAssertNotNil(c.vectorPrior)
        // A package from before section 10 still decodes, without the prior.
        let old = try MapPackage.decode(MapPackage.encode(meta: meta, mapJSON: Data("{}".utf8), field: nil, ble: nil,
                                                          worldMap: nil, vectorField: field))
        XCTAssertNil(old.vectorIndex)
        XCTAssertNil(old.vectorPrior)
    }

    func testSurveysFromRouteExport() throws {
        func seg(_ id: String, _ session: String, rows: [[Double]], current: SurveySegmentExport.Transform? = nil,
                 deleted: Bool = false, eligible: Bool? = true) -> SurveySegmentExport.Segment {
            .init(id: id, session: session, t0Ms: 0, t1Ms: 1, lengthM: 1, raw: rows, current: current, edit: nil, auto: nil,
                  deleted: deleted,
                  verdict: .init(grade: .gray, overlapM: 0, residualUT: nil, conflicts: [:], suggestDx: nil, suggestDy: nil,
                                 suggestResidualUT: nil),
                  driftM: nil, vectorReferenceEligible: eligible)
        }
        let rows: [[Double]] = [[100, 100, 50, -40, 10, 0, -40], [125, 100, 50, -40, 10, 0, -40],
                                [150, 100, 50, -40], [175, 100, 50, -40, 10, 0, -40], [200, 100, 50, -40, 10, 0, -40]]
        let turn = SurveySegmentExport.Transform(dx: 10, dy: 0, rotDeg: 90, pivotX: 100, pivotY: 100)
        let export = SurveySegmentExport(
            mapId: "m", builtMs: 0,
            thresholds: .init(cellCm: 50, minRefWeight: 1, minOverlapM: 1, greenUT: 1, yellowUT: 2),
            sessions: [], segments: [seg("a@0", "a", rows: rows, current: turn), seg("b@0", "b", rows: rows),
                                     seg("c@0", "c", rows: rows, deleted: true), seg("d@0", "d", rows: rows, eligible: false)],
            counts: [:], vectorFrame: SurveyMagneticVectors.frame)
        let surveys = MagneticVectorField.surveys(from: export)
        XCTAssertEqual(surveys.count, 2)
        // A row without vector columns splits the segment into two tracks.
        XCTAssertEqual(surveys[0].count, 2)
        let first = surveys[0][0][1]
        XCTAssertEqual(first.p.x, 110, accuracy: 1e-9)
        XCTAssertEqual(first.p.y, 125, accuracy: 1e-9)
        // The field turns with the segment.
        XCTAssertEqual(first.field.x, 0, accuracy: 1e-9)
        XCTAssertEqual(first.field.y, 10, accuracy: 1e-9)
        XCTAssertEqual(MagneticVectorField.surveys(from: export, excluding: ["a"]).count, 1)
    }
}

final class VectorHandoffTests: XCTestCase {
    private func flatField() -> MagneticFieldMap {
        let w = 4000.0, h = 1000.0, cell = 50.0
        let n = Int(w / cell) * Int(h / cell)
        return MagneticFieldMap(widthCm: w, heightCm: h, cellCm: cell,
                                cells: [MagneticFeature?](repeating: MagneticFeature(total: 50, vertical: 40, horizontal: 30), count: n),
                                sigmas: [MagneticFeature?](repeating: MagneticFeature(total: 1, vertical: 1, horizontal: 1), count: n))
    }

    func testHandoffMovesMostParticlesOnceAndOnlyWhenCold() {
        let loc = MagneticLocalizer(field: flatField(), walkable: nil)
        loc.reset(start: nil, headingUnknown: true)
        let target = Point2(1200, 500)
        XCTAssertTrue(loc.offerVectorHandoff(position: target, headingRad: .pi / 2, poseScale: 1.1))
        XCTAssertTrue(loc.vectorHandoffOccurred)
        let spread = loc.weightedSpread()
        // Three quarters of the mass sits within ~40 cm of the pose; the rest stays global.
        XCTAssertLessThan(spread.mean.distance(to: target), 700)
        XCTAssertLessThan(loc.weightedSpread(around: target), loc.weightedSpread(around: Point2(3500, 100)))

        let tracked = MagneticLocalizer(field: flatField(), walkable: nil)
        tracked.reset(start: Point2(500, 500))
        XCTAssertFalse(tracked.offerVectorHandoff(position: target, headingRad: 0, poseScale: 1))
        XCTAssertFalse(tracked.vectorHandoffOccurred)
    }

    func testResetClearsHandoff() {
        let loc = MagneticLocalizer(field: flatField(), walkable: nil)
        loc.reset(start: nil, headingUnknown: true)
        XCTAssertTrue(loc.offerVectorHandoff(position: Point2(1000, 500), headingRad: 0, poseScale: 1))
        loc.reset(start: nil, headingUnknown: true)
        XCTAssertFalse(loc.vectorHandoffOccurred)
    }
}
