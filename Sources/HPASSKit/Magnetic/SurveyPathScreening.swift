import Foundation

/// Re-survey planning for surveyors. It does not update the field map and does not judge customer positioning. It reads only unordered session summaries, never tracks or sensors.
public enum SurveyPathScreening {
    /// Cell numbers are only meaningful within the same map, geometry version and grid.
    /// gridID is bound by the caller to the floor, frame, origin, cell size and row/column layout; a cell count alone is not enough.
    public struct Grid: Equatable, Decodable {
        public let mapID: String
        public let geometryVersion: Int64
        public let gridID: String

        public init(mapID: String, geometryVersion: Int64, gridID: String) {
            self.mapID = mapID
            self.geometryVersion = geometryVersion
            self.gridID = gridID
        }
    }

    /// One per survey actually completed; re-uploads keep the walkID. Callers pass only surveys approved for use;
    /// cell evidence is never inferred from positioning, blind tests, sealed data or accumulated cloud paint. Unknown values in old records stay nil.
    public struct Summary: Equatable, Decodable {
        public let walkID: String
        public var grid: Grid?
        public var capturedAtMs: Int64?
        public var score: Int?
        public var normalShare: Double?    // normal AR frames / all AR frames; nil when the denominator is 0
        /// true only when both the device and the matching build explicitly accepted it; false if either rejected; nil when the evidence is incomplete.
        public var kept: Bool?
        public var excluded: Bool?
        /// Cells actually covered after dropping bad segments, extension segments and unaligned segments; not interpolated, not planned lines. At most one vote per cell per walk.
        public var coveredCells: Set<Int>
        /// Filled only for an explicit supersede relation; a plain re-walk leaves it empty. Superseding applies only to cells both cover.
        public var supersedes: Set<String>

        public init(walkID: String, grid: Grid?, capturedAtMs: Int64?, score: Int?, normalShare: Double?,
                    kept: Bool?, excluded: Bool?, coveredCells: Set<Int>, supersedes: Set<String> = []) {
            self.walkID = walkID
            self.grid = grid
            self.capturedAtMs = capturedAtMs
            self.score = score
            self.normalShare = normalShare
            self.kept = kept
            self.excluded = excluded
            self.coveredCells = coveredCells
            self.supersedes = supersedes
        }
    }

    /// 80 comes from the "good" grade of CollectionQualityMonitor; 0.80 follows its 10-second tracking alarm line.
    /// Using them to screen whole walks, and calling three walks sufficient, are planning thresholds still to be validated. Refresh-vote retention is not survey validity.
    public struct Policy {
        public var minimumScore: Int
        public var minimumNormalShare: Double
        public var wellWalks: Int
        public var maxAgeMs: Int64

        public init(minimumScore: Int = 80, minimumNormalShare: Double = 0.80,
                    wellWalks: Int = 3, maxAgeMs: Int64) {
            self.minimumScore = minimumScore
            self.minimumNormalShare = minimumNormalShare
            self.wellWalks = wellWalks
            self.maxAgeMs = maxAgeMs
        }
    }

    public enum Coverage: Equatable { case uncovered, thin, coveredWell }
    public struct Cell: Equatable {
        public let coverage: Coverage
        /// The representative walk comes first; other qualifying independent walks are kept as corroboration. The order does not depend on input order.
        public let supportingWalkIDs: [String]
        public var bestWalkID: String? { supportingWalkIDs.first }
    }

    public enum Rejection: Equatable {
        case invalidID, conflictingSummary, notKept, excludedOrUnknown, incompatibleGrid
        case invalidQuality, lowScore, lowNormalShare, invalidTime, expired
    }
    /// Shows only this session's qualifying pieces inside these cells, not the whole raw track.
    public struct DisplayPath: Equatable {
        public let walkID: String
        public let cellIDs: Set<Int>
    }
    public struct Report: Equatable {
        public let cells: [Int: Cell]          // all walkable cells in the current target, including never-covered ones
        public let rejected: [String: Rejection]

        /// Sorted by stable ID; a representative walk is returned once even if it wins several cells.
        public var pathsToShow: [DisplayPath] {
            var masks = [String: Set<Int>]()
            for (k, cell) in cells {
                if let id = cell.bestWalkID { masks[id, default: []].insert(k) }
            }
            return masks.map { DisplayPath(walkID: $0.key, cellIDs: $0.value) }
                .sorted { $0.walkID < $1.walkID }
        }
    }
    public enum InputError: Error { case invalidGrid, invalidPolicy, invalidTime, invalidTargetCell }

    private static func validID(_ id: String) -> Bool {
        !id.isEmpty && id == id.trimmingCharacters(in: .whitespacesAndNewlines)
    }

    private struct Candidate {
        let summary: Summary
        let score: Int
        let normalShare: Double
        let time: Int64
    }

    /// Both times are Unix milliseconds; nowMs is fixed by the caller so results can be recomputed. An age equal to the limit is still valid.
    public static func evaluate(summaries: [Summary], targetCells: Set<Int>, grid: Grid,
                                nowMs: Int64, policy: Policy) throws -> Report {
        guard validID(grid.mapID), validID(grid.gridID), grid.geometryVersion > 0 else { throw InputError.invalidGrid }
        guard nowMs >= 0 else { throw InputError.invalidTime }
        guard targetCells.allSatisfy({ $0 >= 0 }) else { throw InputError.invalidTargetCell }
        guard (0...100).contains(policy.minimumScore), policy.minimumNormalShare.isFinite,
              (0.0...1.0).contains(policy.minimumNormalShare),
              policy.wellWalks >= 2, policy.maxAgeMs >= 0 else { throw InputError.invalidPolicy }

        var rejected = [String: Rejection]()
        var candidates = [Candidate]()
        for (id, copies) in Dictionary(grouping: summaries, by: \.walkID) {
            guard validID(id) else { rejected[id] = .invalidID; continue }
            // The same ID can only be a re-upload of the same summary; with conflicting fields (e.g. one marked excluded) we do not guess which is right.
            guard let s = copies.first, copies.dropFirst().allSatisfy({ $0 == s }) else {
                rejected[id] = .conflictingSummary; continue
            }
            guard s.kept == true else { rejected[id] = .notKept; continue }
            guard s.excluded == false else { rejected[id] = .excludedOrUnknown; continue }
            guard s.grid == grid else { rejected[id] = .incompatibleGrid; continue }
            guard let score = s.score, (0...100).contains(score), let share = s.normalShare, share.isFinite,
                  (0.0...1.0).contains(share) else { rejected[id] = .invalidQuality; continue }
            guard score >= policy.minimumScore else { rejected[id] = .lowScore; continue }
            guard share >= policy.minimumNormalShare else { rejected[id] = .lowNormalShare; continue }
            guard let time = s.capturedAtMs, time >= 0, time <= nowMs else { rejected[id] = .invalidTime; continue }
            guard nowMs - time <= policy.maxAgeMs else { rejected[id] = .expired; continue }
            candidates.append(Candidate(summary: s, score: score, normalShare: share, time: time))
        }

        // Quality before freshness; ties on score, AR share and time are broken by stable ID.
        candidates.sort { a, b in
            if a.score != b.score { return a.score > b.score }
            if a.normalShare != b.normalShare { return a.normalShare > b.normalShare }
            if a.time != b.time { return a.time > b.time }
            return a.summary.walkID < b.summary.walkID
        }
        var byCell = [Int: [Candidate]]()
        for candidate in candidates {
            for k in candidate.summary.coveredCells where targetCells.contains(k) {
                byCell[k, default: []].append(candidate)
            }
        }
        var cells = [Int: Cell]()
        for k in targetCells {
            let visits = byCell[k] ?? []
            // Supersedes chain A→B→C; the replacement must be a strictly newer qualifying walk. Walks pointing at each other at the same time cannot erase each other.
            var replacedAt = [String: Int64]()
            for visit in visits {
                for old in visit.summary.supersedes {
                    replacedAt[old] = max(replacedAt[old] ?? .min, visit.time)
                }
            }
            let ids = visits.compactMap { visit -> String? in
                let id = visit.summary.walkID
                if let t = replacedAt[id], t > visit.time { return nil }
                return id
            }
            cells[k] = Cell(coverage: ids.isEmpty ? .uncovered : ids.count < policy.wellWalks ? .thin : .coveredWell,
                            supportingWalkIDs: ids)
        }
        return Report(cells: cells, rejected: rejected)
    }
}
