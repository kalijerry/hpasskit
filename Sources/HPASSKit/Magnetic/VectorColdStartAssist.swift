import Foundation

/// Three-axis cold-start assist: the map-frame vector field plus the pooled 1 m cells the
/// coarse sequence index searches (every cell at least two registered surveys reached).
public struct VectorPrior {
    public let field: MagneticVectorField
    /// Pooled index cells (map position, map-frame field).
    public let indexCells: [MagneticVectorField.Sample]

    public init(field: MagneticVectorField, indexCells: [MagneticVectorField.Sample]) {
        self.field = field
        self.indexCells = indexCells
    }

    /// Pool per survey continuous registered tracks (map position, map-frame field).
    public init?(field: MagneticVectorField, surveys: [[[MagneticVectorField.Sample]]]) {
        let sessions = surveys.map { survey in
            survey.flatMap { $0 }.map { VectorSequenceIndex.Observation(position: $0.p, field: $0.field) }
        }
        guard let cells = VectorSequenceIndex.pooledCells(sessions: sessions) else { return nil }
        self.init(field: field, indexCells: cells.map { MagneticVectorField.Sample(p: $0.position, field: $0.field) })
    }

    /// Package section 10: u32 cell count, then per cell 5 × f32 (x cm, y cm, field x / y / z µT).
    public func encodedIndex() -> Data {
        var d = Data()
        func put<T: FixedWidthInteger>(_ v: T) { withUnsafeBytes(of: v.littleEndian) { d.append(contentsOf: $0) } }
        put(UInt32(indexCells.count))
        for c in indexCells {
            for v in [c.p.x, c.p.y, c.field.x, c.field.y, c.field.z] { put(Float32(v).bitPattern) }
        }
        return d
    }

    public static func decodedIndex(_ data: Data) throws -> [MagneticVectorField.Sample] {
        var r = MapPackage.Reader(data)
        let n = Int(try r.int() as UInt32)
        guard n <= 4_096, data.count == 4 + n * 20 else { throw MapPackage.PackageError.badFormat("3-axis index") }
        var cells: [MagneticVectorField.Sample] = []
        cells.reserveCapacity(n)
        for _ in 0..<n {
            var v = [Double]()
            for _ in 0..<5 { v.append(Double(Float32(bitPattern: try r.int()))) }
            guard v.allSatisfy(\.isFinite) else { throw MapPackage.PackageError.badFormat("3-axis index") }
            cells.append(.init(p: Point2(v[0], v[1]), field: SIMD3(v[2], v[3], v[4])))
        }
        return cells
    }

    /// One file for the App workspace: u32 field length, field section, then the index section.
    public func encoded() -> Data {
        let f = field.encoded()
        var d = Data()
        withUnsafeBytes(of: UInt32(f.count).littleEndian) { d.append(contentsOf: $0) }
        d.append(f)
        d.append(encodedIndex())
        return d
    }

    public static func decoded(_ data: Data) throws -> VectorPrior {
        var r = MapPackage.Reader(data)
        let n = Int(try r.int() as UInt32)
        let f = try r.bytes(n)
        let rest = data.suffix(from: data.startIndex + 4 + n)
        return VectorPrior(field: try MagneticVectorField.decoded(Data(f)), indexCells: try decodedIndex(Data(rest)))
    }
}

/// Runs the guarded three-axis sequence pipeline (`VectorSequenceStream` → coarse index →
/// segmented matcher → forward check → evidence tracker, with remote-alias review) on the
/// unseeded PDR stream, and returns a pose only once a forecast has been verified by later
/// independent readings. The pose maps the PDR frame into the map: `yawDeg` rotates PDR
/// displacements, `scale` multiplies them and `endpoint` is the current map position.
///
/// This is the cold-start handoff only. It never moves a filter that already reports a fix.
public final class VectorColdStartAssist {
    private let walkable: WalkableMap
    private let index: VectorSequenceIndex
    private var stream: VectorSequenceStream
    private var replay: VectorForwardReplay
    private var pending: [IMUSample] = []
    private var lastTick: Int64?
    private(set) var ticks = 0
    private(set) var tracked = 0

    public init?(prior: VectorPrior, map: StoreMap) {
        guard let walkable = MagneticVectorField.walkable(for: map),
              prior.field.matches(widthCm: walkable.widthCm, heightCm: walkable.heightCm),
              let field = prior.field.segmented,
              let stream = VectorSequenceStream() else { return nil }
        let cells = prior.indexCells.map { VectorSequenceIndex.Observation(position: $0.p, field: $0.field) }
        guard let index = VectorSequenceIndex(widthCm: walkable.widthCm, heightCm: walkable.heightCm,
                                              cells: cells) else { return nil }
        self.walkable = walkable
        self.index = index
        self.stream = stream
        replay = VectorForwardReplay(map: walkable, field: field, trackForecasts: true)
    }

    /// Pipeline stage counts (diagnostics).
    var stages: [String: Int] { replay.report.stages }
    var reviews: [String: Int] { replay.report.reviews }

    /// Queue one IMU row (calibrated or raw − bias field, measured gravity) for the next tick.
    public func imu(_ x: IMUSample) {
        if let last = pending.last?.tMs ?? lastTick, x.tMs <= last { return }
        pending.append(x)
    }

    /// One PDR output. Returns the verified map pose of the current PDR position, if any.
    func tick(tMs: Int64, pdrPosition: Point2, stepCount: Int) -> SegmentedVectorMatcher.Pose? {
        if let last = lastTick, tMs <= last { return nil }
        let rows = pending.filter { $0.tMs <= tMs }
        pending.removeAll { $0.tMs <= tMs }
        lastTick = tMs
        guard let result = stream.update(tMs: tMs, position: pdrPosition, stepCount: stepCount, imu: rows) else {
            return nil
        }
        ticks += 1
        let lane = replay.update(result, count: stepCount, index: index)
        guard !lane.veto, let pose = lane.tracked, pose.isValid, walkable.isWalkable(pose.endpoint) else { return nil }
        tracked += 1
        return pose
    }

    /// Live use: one PDR output. If a verified pose arrives while the cold-start filter has not
    /// converged and has not had a handoff yet, mix it in once. Returns true when it did.
    @discardableResult
    public func step(tMs: Int64, pdrPosition: Point2, stepCount: Int, localizer: MagneticLocalizer,
                     converged: Bool) -> Bool {
        guard let pose = tick(tMs: tMs, pdrPosition: pdrPosition, stepCount: stepCount),
              !converged, !localizer.vectorHandoffOccurred else { return false }
        return localizer.offerVectorHandoff(position: pose.endpoint, headingRad: pose.yawDeg * .pi / 180,
                                            poseScale: pose.scale)
    }
}
