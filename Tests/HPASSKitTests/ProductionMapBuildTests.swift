import XCTest
@testable import HPASSKit

/// The cloud build pipeline (MultiSessionFusion.buildProduction, shared by hpass-build and evaluation):
/// several sessions each with a known overall field offset; check that offsets are solved, the result is order-independent, sessions disconnected from the main body stay out of the cloud field map,
/// and the evaluation default (no screening, no exclusion) and sequential behaviour.
final class ProductionMapBuildTests: XCTestCase {
    /// Four mutually overlapping routes (a is the longest, the reference) + one overlapping none (e, left side of the room x ≤ 110).
    /// Each first leg goes straight along +y for ≥ 2 m (the build uses it to fix the ARKit → map rotation)
    static let routes: [(name: String, waypoints: [Point2], dz: Double)] = [
        ("a", SyntheticRoom.buildRoute, 0),
        ("b", [Point2(250, 150), Point2(250, 400), Point2(600, 400), Point2(600, 300), Point2(250, 300), Point2(250, 200),
               Point2(600, 200)], 8),
        ("c", [Point2(250, 150), Point2(250, 400), Point2(350, 400), Point2(350, 150), Point2(450, 150), Point2(450, 400),
               Point2(550, 400), Point2(550, 150)], -6),
        ("d", [Point2(300, 150), Point2(300, 400), Point2(550, 400), Point2(550, 250), Point2(350, 250)], 12),
        ("e", [Point2(60, 100), Point2(60, 450), Point2(110, 450), Point2(110, 100)], 4),
    ]
    static let all = ["a", "b", "c", "d", "e"]

    var root: URL!
    var map: StoreMap!
    var fusion: MultiSessionFusion!

    override func setUpWithError() throws {
        map = try SyntheticRoom.map()
        fusion = MultiSessionFusion(map: map)
        root = FileManager.default.temporaryDirectory.appendingPathComponent("prodmap_\(UUID().uuidString)")
        for r in Self.routes {
            try SyntheticRoom.writeSession(root.appendingPathComponent("off/\(r.name)"), waypoints: r.waypoints, magOffset: (0, 0, r.dz))
            try SyntheticRoom.writeSession(root.appendingPathComponent("zero/\(r.name)"), waypoints: r.waypoints)
        }
    }

    override func tearDownWithError() throws { try? FileManager.default.removeItem(at: root) }

    func dirs(_ set: String, _ names: [String]) -> [URL] { names.map { root.appendingPathComponent("\(set)/\($0)") } }
    func load(_ set: String, _ names: [String]) throws -> [SurveySession] { try dirs(set, names).map { try SurveySessionLoader.load($0) } }
    func build(_ set: String, _ names: [String] = all,
               _ options: MultiSessionFusion.ProductionOptions = .cloud) throws -> MultiSessionFusion.ProductionBuild {
        let s = try load(set, names)
        // This tests the joint offset solve / component exclusion to 0.05 µT: multi-pass alignment is off (it moves tracks by a few cm); alignment is covered by SessionRegistrationTests
        var opt = options
        if opt.registration == nil { opt.registration = false }
        return try XCTUnwrap(fusion.buildProduction(s, ble: Array(repeating: [], count: s.count), options: opt))
    }
    func offset(_ r: MultiSessionFusion.Result, _ name: String) throws -> MagneticFeature {
        try XCTUnwrap(r.reports.first { $0.name == name }?.offsetUT, name)
    }

    /// Cloud: offsets solved (the solved offset minus the zero-offset one is exactly the injected one), per-cell means same as with no offset, the isolated session stays out of the field map
    func testCloudRemovesOffsetsAndExcludesIsolatedSession() throws {
        let off = try build("off"), zero = try build("zero")
        XCTAssertTrue(off.quality.allSatisfy(\.kept), "\(off.quality.map { ($0.name, $0.reason ?? "") })")
        XCTAssertEqual(off.components, 2)
        XCTAssertEqual(off.offMain, ["e"])
        XCTAssertEqual(off.magExcluded, ["e"])
        XCTAssertEqual(off.magnetic.reports.map(\.name), ["a", "b", "c", "d"])
        // Only cells with real samples (MagneticFieldBuilder.build fills 150 cm outward): e's x ≤ 110 (columns 0–2) has no samples
        let snap = off.magnetic.builder.snapshot(), cols = off.magnetic.builder.cols
        for (k, n) in snap.counts.enumerated() where k % cols < 3 { XCTAssertEqual(n, 0, "cell \(k)") }
        // Offsets: reference a fixed at 0; only the vertical component was added, so compared with no offset, vertical gains dz, horizontal unchanged
        for r in Self.routes where r.name != "e" {
            let o = try offset(off.magnetic, r.name), z = try offset(zero.magnetic, r.name)
            XCTAssertEqual(o.vertical - z.vertical, r.dz, accuracy: 0.05, r.name)
            XCTAssertEqual(o.horizontal - z.horizontal, 0, accuracy: 0.05, r.name)
            XCTAssertGreaterThan(try XCTUnwrap(off.magnetic.reports.first { $0.name == r.name }).samplesUsed, 100, r.name)
        }
        // Per-cell means: after subtracting offsets, same as with no offset. Total |B| = √(Bh² + Bz²) changes differently everywhere with a vertical offset
        // (dz·Bz/|B|, here Bz/|B| is between 0.76 and 0.96), and only one median can be subtracted overall, hence the looser tolerance
        let zs = zero.magnetic.builder.snapshot()
        var compared = 0
        for k in snap.counts.indices where snap.counts[k] >= 5 && zs.counts[k] >= 5 {
            compared += 1
            XCTAssertEqual(snap.means[k * 3], zs.means[k * 3], accuracy: 2.0, "cell \(k) |B|")
            XCTAssertEqual(snap.means[k * 3 + 1], zs.means[k * 3 + 1], accuracy: 0.05, "cell \(k) Bz")
            XCTAssertEqual(snap.means[k * 3 + 2], zs.means[k * 3 + 2], accuracy: 0.05, "cell \(k) Bh")
        }
        XCTAssertGreaterThan(compared, 40)
    }

    /// Evaluation default: no screening, no exclusion. The main body equals "no screening + main body only", and the isolated session's cells are in the map too
    func testEvalFusionKeepsIsolatedComponent() throws {
        let keep = try build("off", Self.all, .init(qualityGate: false, mainComponentOnly: false))
        let main = try build("off", Self.all, .init(qualityGate: false, mainComponentOnly: true))
        XCTAssertTrue(keep.quality.isEmpty)
        XCTAssertEqual(keep.components, 2)
        XCTAssertEqual(keep.offMain, ["e"])
        XCTAssertTrue(keep.magExcluded.isEmpty)
        XCTAssertEqual(keep.magnetic.reports.map(\.name), Self.all)
        XCTAssertNil(try XCTUnwrap(keep.magnetic.reports.last).offsetUT, "a single component on its own, no offset to solve")
        let ks = keep.magnetic.builder.snapshot(), ms = main.magnetic.builder.snapshot(), cols = keep.magnetic.builder.cols
        var eCells = 0
        for k in ks.counts.indices {
            if k % cols < 3 { if ks.counts[k] >= 5 { eCells += 1 }; continue }
            XCTAssertEqual(ks.counts[k], ms.counts[k], "cell \(k)")
            guard ks.counts[k] > 0 else { continue }
            for c in 0..<3 { XCTAssertEqual(ks.means[k * 3 + c], ms.means[k * 3 + c], accuracy: 1e-6, "cell \(k)") }
        }
        XCTAssertGreaterThan(eCells, 5)
    }

    /// The result does not depend on session order (both cloud and evaluation default)
    func testOrderIndependent() throws {
        let perm = ["d", "e", "b", "a", "c"]
        for opt in [MultiSessionFusion.ProductionOptions.cloud, .init(qualityGate: false, mainComponentOnly: false)] {
            let x = try build("off", Self.all, opt), y = try build("off", perm, opt)
            XCTAssertEqual(x.offMain, y.offMain)
            XCTAssertEqual(x.magExcluded, y.magExcluded)
            let xs = x.magnetic.builder.snapshot(), ys = y.magnetic.builder.snapshot()
            XCTAssertEqual(xs.counts, ys.counts)
            for k in xs.counts.indices where xs.counts[k] > 0 {
                for c in 0..<3 { XCTAssertEqual(xs.means[k * 3 + c], ys.means[k * 3 + c], accuracy: 1e-6, "cell \(k)") }
            }
            for r in x.magnetic.reports where r.offsetUT != nil {
                let o = try offset(y.magnetic, r.name), p = try XCTUnwrap(r.offsetUT)
                XCTAssertEqual(o.total, p.total, accuracy: 1e-6, r.name)
                XCTAssertEqual(o.vertical, p.vertical, accuracy: 1e-6, r.name)
                XCTAssertEqual(o.horizontal, p.horizontal, accuracy: 1e-6, r.name)
            }
        }
        // Evaluation API: reports in input order, the same field map
        let a = try SessionEvaluator.buildMaps(sessions: dirs("off", Self.all), map: map)
        let b = try SessionEvaluator.buildMaps(sessions: dirs("off", perm), map: map)
        XCTAssertEqual(b.reports.map(\.name), perm)
        XCTAssertEqual(a.field.coveredCells, b.field.coveredCells)
        for (p, q) in zip(a.field.cells, b.field.cells) {
            XCTAssertEqual(p == nil, q == nil)
            guard let p, let q else { continue }
            XCTAssertEqual(p.vertical, q.vertical, accuracy: 1e-6)
        }
    }

    /// Evaluation API: production = cloud; the default fusion does not exclude but reports whom the cloud would exclude
    func testBuildMapsModes() throws {
        let pr = try SessionEvaluator.buildMaps(sessions: dirs("off", Self.all), map: map, mode: .production)
        XCTAssertEqual(pr.components, 2)
        XCTAssertEqual(pr.magExcluded, ["e"])
        XCTAssertEqual(pr.offMain, ["e"])
        XCTAssertTrue(pr.rejected.isEmpty, "\(pr.rejected)")
        XCTAssertEqual(pr.reports.map(\.name), ["a", "b", "c", "d"])
        let cloud = try build("off", Self.all, .init(registration: true))   // same as buildMaps (this map has no corridors, aligned automatically)
        XCTAssertEqual(pr.field.cells, cloud.magnetic.field.cells)
        let fu = try SessionEvaluator.buildMaps(sessions: dirs("off", Self.all), map: map)
        XCTAssertTrue(fu.magExcluded.isEmpty)
        XCTAssertEqual(fu.offMain, ["e"])
        XCTAssertEqual(fu.reports.map(\.name), Self.all)
        XCTAssertGreaterThan(fu.field.coveredCells, pr.field.coveredCells)
    }

    func testSequentialModeIsOldIncrementalBuilder() throws {
        let ds = dirs("off", ["b", "a", "c", "d"])
        let built = try SessionEvaluator.buildMaps(sessions: ds, map: map, mode: .sequential)
        let b = SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: map.crosses)
        var names: [String] = []
        for d in ds { names.append(b.add(try SurveySessionLoader.load(d)).name) }
        let ref = b.build()
        XCTAssertEqual(built.reports.map(\.name), names)
        XCTAssertEqual(built.components, 1)
        XCTAssertTrue(built.magExcluded.isEmpty)
        XCTAssertEqual(built.field.cells, ref.cells)
    }
}
