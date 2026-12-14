import Foundation

/// Coarse map-frame vector retrieval, matching tools/lab/blind_vector_sequence.py.
struct VectorSequenceIndex {
    struct Observation {
        let position: Point2
        let field: SIMD3<Double>
    }

    struct Candidate {
        let pose: SegmentedVectorMatcher.Pose
        let scoreUT: Double
        let coverage: Double
    }

    enum Status: String, Equatable {
        case capacityExceeded = "capacity_exceeded"
        case invalidInput = "invalid_input"
        case insufficientQuery = "insufficient_query"
        case noCandidate = "no_candidate"
        case poorFit = "poor_fit"
        case noRival = "no_rival"
        case ambiguous, unique
    }

    struct Result {
        let status: Status
        let candidates: [Candidate]
        var seeds: [SegmentedVectorMatcher.Pose] { candidates.map(\.pose) }
    }

    private static let maxSupportedCells = 2_048
    private static let maxOccupiedCells = 4_096
    private static let maxSessions = 2_048
    private static let maxObservations = 1_000_000
    private static let maxCoordinateCm = 10_000_000.0
    private static let maxFieldComponentUT = 1e140
    private static let scales = [0.85, 1.0, 1.15]
    private static let cellCm = 100.0
    private static let subcellCm = 25.0

    private struct GridKey: Hashable {
        let x: Int
        let y: Int

        init(_ x: Int, _ y: Int) {
            self.x = x
            self.y = y
        }

        init(_ p: Point2, cellCm: Double) {
            self.init(Int(floor(p.x / cellCm)), Int(floor(p.y / cellCm)))
        }
    }

    private struct Pool {
        var position = Point2.zero
        var field = SIMD3<Double>.zero
        var count = 0

        mutating func add(_ row: Observation) {
            position = position + row.position
            field += row.field
            count += 1
        }

        var mean: Observation {
            let n = Double(count)
            return Observation(position: Point2(position.x / n, position.y / n), field: field / n)
        }
    }

    private struct Lookup {
        private struct Assignment {
            let index: Int32
            let distanceSquared: Double
        }

        private let origin: GridKey
        private let width: Int
        private let height: Int
        private let dense: [Int32]
        private let sparse: [GridKey: Assignment]

        init(cells: [Observation]) {
            var assignments: [GridKey: Assignment] = [:]
            var minX = Int.max, minY = Int.max, maxX = Int.min, maxY = Int.min
            for (index, cell) in cells.enumerated() {
                let centerX = cell.position.x / VectorSequenceIndex.subcellCm
                let centerY = cell.position.y / VectorSequenceIndex.subcellCm
                let base = GridKey(cell.position, cellCm: VectorSequenceIndex.subcellCm)
                for y in (base.y - 3)...(base.y + 3) {
                    for x in (base.x - 3)...(base.x + 3) {
                        let dx = Double(x) + 0.5 - centerX
                        let dy = Double(y) + 0.5 - centerY
                        let distance = dx * dx + dy * dy
                        guard distance <= 9 else { continue }
                        let key = GridKey(x, y)
                        if let old = assignments[key], old.distanceSquared <= distance { continue }
                        assignments[key] = Assignment(index: Int32(index), distanceSquared: distance)
                        minX = min(minX, x)
                        minY = min(minY, y)
                        maxX = max(maxX, x)
                        maxY = max(maxY, y)
                    }
                }
            }
            origin = assignments.isEmpty ? GridKey(0, 0) : GridKey(minX, minY)
            width = assignments.isEmpty ? 0 : maxX - minX + 1
            height = assignments.isEmpty ? 0 : maxY - minY + 1
            if height > 0, width <= 500_000 / height {
                var grid = Array(repeating: Int32(-1), count: width * height)
                for (key, assignment) in assignments {
                    grid[(key.y - minY) * width + key.x - minX] = assignment.index
                }
                dense = grid
                sparse = [:]
            } else {
                dense = []
                sparse = assignments
            }
        }

        func anchor(at position: Point2) -> Int? {
            let key = GridKey(position, cellCm: VectorSequenceIndex.subcellCm)
            if dense.isEmpty { return sparse[key].map { Int($0.index) } }
            let x = key.x - origin.x, y = key.y - origin.y
            guard x >= 0, x < width, y >= 0, y < height else { return nil }
            let index = dense[y * width + x]
            return index >= 0 ? Int(index) : nil
        }
    }

    let widthCm: Double
    let heightCm: Double
    private let cells: [Observation]
    private let lookup: Lookup
    var cellCount: Int { cells.count }

    init?(widthCm: Double, heightCm: Double, sessions: [[Observation]]) {
        guard let cells = Self.pooledCells(sessions: sessions) else { return nil }
        self.init(widthCm: widthCm, heightCm: heightCm, cells: cells)
    }

    /// An index over already pooled cells (`pooledCells`), e.g. the cells a map package carries.
    init?(widthCm: Double, heightCm: Double, cells: [Observation]) {
        guard Self.validExtent(widthCm: widthCm, heightCm: heightCm), cells.count <= Self.maxSupportedCells,
              cells.allSatisfy({ Self.safe($0.position) && Self.safe($0.field) }) else { return nil }
        self.widthCm = widthCm
        self.heightCm = heightCm
        self.cells = cells
        lookup = Lookup(cells: cells)
    }

    /// The pooled 1 m cells: per survey one centroid and mean field per cell, then the mean of
    /// those over every cell at least two surveys reached (sorted by cell, x then y).
    static func pooledCells(sessions: [[Observation]]) -> [Observation]? {
        guard sessions.count <= Self.maxSessions else { return nil }
        var pooled: [GridKey: Pool] = [:]
        var remaining = Self.maxObservations
        for session in sessions {
            guard session.count <= remaining else { return nil }
            remaining -= session.count
            var within: [GridKey: Pool] = [:]
            for row in session {
                guard row.position.x.isFinite, row.position.y.isFinite, Self.finite(row.field) else { continue }
                guard Self.safe(row.position), Self.safe(row.field) else { return nil }
                within[GridKey(row.position, cellCm: Self.cellCm), default: Pool()].add(row)
                guard within.count <= Self.maxOccupiedCells else { return nil }
            }
            // Each acquisition contributes one centroid and one field per cell.
            for (key, pool) in within {
                pooled[key, default: Pool()].add(pool.mean)
                guard pooled.count <= Self.maxOccupiedCells else { return nil }
            }
        }

        let ordered = pooled.lazy.filter { $0.value.count >= 2 }.sorted {
            $0.key.x == $1.key.x ? $0.key.y < $1.key.y : $0.key.x < $1.key.x
        }
        guard ordered.count <= Self.maxSupportedCells else { return nil }
        return ordered.map { $0.value.mean }
    }

    private static func validExtent(widthCm: Double, heightCm: Double) -> Bool {
        widthCm.isFinite && widthCm > 0 && heightCm.isFinite && heightCm > 0
            && widthCm <= maxCoordinateCm && heightCm <= maxCoordinateCm && widthCm * heightCm <= 10_000_000
    }

    func search(samples: [SegmentedVectorMatcher.Sample]) -> Result {
        guard samples.count <= SegmentedVectorMatcher.maxSamples else {
            return Result(status: .capacityExceeded, candidates: [])
        }
        guard samples.allSatisfy({ Self.safe($0.position) && ($0.field.map(Self.safe) ?? true) }) else {
            return Result(status: .invalidInput, candidates: [])
        }
        let required = max(5, (4 * samples.count + 4) / 5)
        guard let last = samples.last, last.field != nil else {
            return Result(status: .insufficientQuery, candidates: [])
        }
        let local: [Observation] = samples.compactMap { sample in
            guard let field = sample.field else { return nil }
            return Observation(position: sample.position - last.position, field: field)
        }
        guard local.count >= required else { return Result(status: .insufficientQuery, candidates: []) }
        guard !cells.isEmpty else { return Result(status: .noCandidate, candidates: []) }

        var best = Array<Candidate?>(repeating: nil, count: cells.count)
        var rotated = local
        var scaled = local
        for yaw in stride(from: 0, to: 360, by: 15) {
            let angle = Double(yaw) * (Double.pi / 180)
            let c = cos(angle), s = sin(angle)
            for i in local.indices {
                let p = local[i].position, b = local[i].field
                rotated[i] = Observation(position: Point2(c * p.x - s * p.y, s * p.x + c * p.y),
                                         field: SIMD3(c * b.x - s * b.y, s * b.x + c * b.y, b.z))
            }
            for scale in Self.scales {
                for i in rotated.indices {
                    scaled[i] = Observation(position: rotated[i].position * scale, field: rotated[i].field)
                }
                cell: for i in cells.indices {
                    let endpoint = cells[i].position
                    var squares = SIMD3<Double>.zero
                    var count = 0
                    // Even if every remaining sample matched perfectly, a partial
                    // squared error above this bound could not beat the incumbent.
                    // Use the largest possible denominator and omit the nonnegative
                    // coverage penalty. Keep ties and near-roundoff cases for the
                    // exact score. A hole cannot be repaired once the budget is spent.
                    let incumbent = best[i]?.scoreUT ?? .infinity
                    let limit = incumbent * incumbent * (3 * Double(scaled.count)) * (1 + 1e-12)
                    var holes = scaled.count - required
                    for row in scaled {
                        guard let anchor = lookup.anchor(at: endpoint + row.position) else {
                            holes -= 1
                            if holes < 0 { continue cell }
                            continue
                        }
                        let residual = cells[anchor].field - row.field
                        squares += residual * residual
                        count += 1
                        if count & 3 == 0 && squares.sum() > limit { continue cell }
                    }
                    guard count >= required else { continue }
                    let coverage = Double(count) / Double(samples.count)
                    let loss = sqrt((squares / Double(count)).sum() / 3) + 3 * (1 - coverage)
                    // Equal scores keep the earlier yaw and scale.
                    if loss < (best[i]?.scoreUT ?? .infinity) {
                        let pose = SegmentedVectorMatcher.Pose(endpoint: endpoint, yawDeg: Double(yaw), scale: scale)
                        best[i] = Candidate(pose: pose, scoreUT: loss, coverage: coverage)
                    }
                }
            }
        }

        // Swift sort is stable. Equal scores keep the earlier cell in (x, y) order.
        let ranked = best.compactMap { $0 }.sorted { $0.scoreUT < $1.scoreUT }
        var candidates: [Candidate] = []
        for candidate in ranked {
            let endpoint = candidate.pose.endpoint
            guard !candidates.contains(where: { endpoint.distance(to: $0.pose.endpoint) < 150 }) else { continue }
            candidates.append(candidate)
            if candidates.count == 5 { break }
        }
        guard let winner = candidates.first else { return Result(status: .noCandidate, candidates: []) }
        let status: Status
        if winner.scoreUT > 6 {
            status = .poorFit
        } else if candidates.count == 1 {
            status = .noRival
        } else if candidates[1].scoreUT - winner.scoreUT <= max(0.5, 0.25 * winner.scoreUT) {
            status = .ambiguous
        } else {
            status = .unique
        }
        return Result(status: status, candidates: candidates)
    }

    private static func safe(_ position: Point2) -> Bool {
        abs(position.x) <= maxCoordinateCm && abs(position.y) <= maxCoordinateCm
    }

    private static func finite(_ field: SIMD3<Double>) -> Bool {
        field.x.isFinite && field.y.isFinite && field.z.isFinite
    }

    private static func safe(_ field: SIMD3<Double>) -> Bool {
        abs(field.x) <= maxFieldComponentUT && abs(field.y) <= maxFieldComponentUT && abs(field.z) <= maxFieldComponentUT
    }
}
