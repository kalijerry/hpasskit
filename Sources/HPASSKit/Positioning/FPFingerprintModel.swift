import Foundation

// MARK: - Input / output / configuration

/// One BLE advertisement reading.
public struct BLEReading {
    /// Tag ID (same as the key of tagToShelf)
    public var tagId: String
    /// Raw RSSI (dBm, without cross-device correction)
    public var rssi: Int
    /// 0 = reported by infrastructure, 1 = phone scan
    public var type: Int
    /// Unix milliseconds
    public var tMs: Int64

    public init(tagId: String, rssi: Int, type: Int = 1, tMs: Int64) {
        self.tagId = tagId
        self.rssi = rssi
        self.type = type
        self.tMs = tMs
    }
}

/// Positioning parameters. The first 11 are externally agreed fields; the rest are extra tunables exposed by this implementation.
public struct PositioningConfig {
    /// Sliding window length used for one estimate
    public var windowMs: Int64 = 1500
    /// With fewer readings than this in the window, widen it to maxWindowMs
    public var minReadings: Int = 3
    public var maxWindowMs: Int64 = 3000
    /// Readings weaker than this after correction are dropped
    public var minRSSI: Int = -95
    /// k of WKNN
    public var k: Int = 4
    /// Cross-device linear correction rssi' = scale*rssi + offset, applied to **raw readings**
    public var rssiScale: Double = 1.0
    public var rssiOffset: Double = 0.0
    /// Whether to apply HMM/Viterbi smoothing on the neighbour graph
    public var useGraphSmoothing: Bool = true
    /// Maximum walking speed for transition gating
    public var maxSpeedCmPerSec: Double = 180
    /// Lower bound of the sigma derived from ranges
    public var sigmaFloorDb: Double = 3.0

    // --- Extra tunables of this implementation below ---

    /// z truncation of a single shelf residual (contaminated Gaussian / Huber-like). Lower bound of a single log-lik term = -0.5*maxZ²
    public var maxZ: Double = 3.0
    /// "Evidence" cap: the normalized mean log-lik is multiplied by min(terms, evidenceCap).
    /// It sets the maximum dynamic range of a single-frame likelihood = evidenceCap * 0.5 * maxZ².
    public var evidenceCap: Double = 4.0
    /// Penalty (nat) per shelf strongly expected at a point but not scanned at all in this window
    public var missPenalty: Double = 2.0
    /// Penalty (nat) per shelf scanned but absent from that point's fingerprint
    public var unexpectedPenalty: Double = 1.0
    /// Only shelves expected stronger than this take part in the miss penalty (weak shelves drop out randomly anyway)
    public var missExpectThresholdDb: Double = -80
    /// Only observations stronger than this take part in the "unexpected shelf" penalty
    public var strongObsThresholdDb: Double = -85
    /// Log probability penalty for "jump to any point". Must exceed evidenceCap*0.5*maxZ²,
    /// otherwise single-frame noise could teleport the estimate; not too large either, or recovering from real jumps is too slow.
    public var jumpLogPenalty: Double = 25.0
    /// Restart Viterbi after this many consecutive frames where the best point fits very badly
    public var restartAfterBadFrames: Int = 3
    /// Normalized log-lik threshold for "fits very badly"
    public var badFitNormThreshold: Double = -3.6
    /// How many to return in candidates
    public var topCandidates: Int = 5

    public init() {}
}

/// One positioning result.
public struct PositionEstimate {
    public var tMs: Int64
    /// Centimetres, venue map coordinates
    public var position: Point2
    /// Fingerprint point with the largest posterior
    public var pointId: String?
    /// 0...1
    public var confidence: Double
    /// Radius of about 1 sigma (cm)
    public var uncertaintyCm: Double
    public var readingsUsed: Int
    /// Top few, for debugging / heat maps
    public var candidates: [(pointId: String, score: Double)]

    public init(tMs: Int64, position: Point2, pointId: String?, confidence: Double,
                uncertaintyCm: Double, readingsUsed: Int,
                candidates: [(pointId: String, score: Double)]) {
        self.tMs = tMs
        self.position = position
        self.pointId = pointId
        self.confidence = confidence
        self.uncertaintyCm = uncertaintyCm
        self.readingsUsed = readingsUsed
        self.candidates = candidates
    }
}

// MARK: - Range → distribution

/// RSSI range of one (shelf, type) in the fingerprint database, and the Gaussian parameters derived from it.
///
/// Modelling assumption (important):
/// the fingerprint database stores only [min,max], without mean / variance / sample count. We treat the range as a
/// **rough summary** of that point's RSSI distribution for the shelf and invert "range ≈ mean ±2σ (about 95% coverage)":
///   mu    = (min+max)/2
///   sigma = max(sigmaFloorDb, (max-min)/4)
/// This is the minimal-assumption version of the most common Gaussian likelihood model in fingerprint positioning (Gaussian likelihood / probabilistic
/// fingerprinting, see Roos et al. 2002, Youssef & Agrawala Horus 2005).
///
/// Why not a trapezoid / uniform likelihood "flat inside the range + soft tails":
/// measured ranges are often 10–25 dB wide, and a flat top makes neighbouring survey points (1–2 m apart) indistinguishable,
/// throwing resolution away. A Gaussian at the midpoint keeps discrimination inside the range, at the cost of assuming the range is roughly symmetric.
/// The sigma floor (sigmaFloorDb) covers the case "only one or two frames collected, range collapsed to a point";
/// otherwise sigma→0 would make that shelf's likelihood a hard constraint.
///
/// Also, each log-lik term is truncated to -0.5*maxZ² (contaminated Gaussian / Huber-like):
/// in real venues body shadowing and metal shelf reflections cause outliers of 15 dB or more,
/// and without truncation a single outlier shelf could veto a whole point.
struct FPInterval {
    var minV: Double
    var maxV: Double

    var mu: Double { (minV + maxV) * 0.5 }

    func sigma(floor: Double) -> Double {
        max(floor, (maxV - minV) * 0.25)
    }

    /// Union of two ranges (when the same (shelf,type) appears more than once in the database)
    func merged(with o: FPInterval) -> FPInterval {
        FPInterval(minV: Swift.min(minV, o.minV), maxV: Swift.max(maxV, o.maxV))
    }
}

/// Observation aggregated within the window, "one per (shelf, type)".
struct FPObservation {
    var shelfCode: String
    var type: Int
    /// Cross-device correction already applied
    var rssi: Double
}

/// Parameter snapshot for scoring (positioning and calibration use different sets).
struct FPScoreParams {
    var sigmaFloor: Double = 3.0
    var maxZ: Double = 3.0
    var evidenceCap: Double = 4.0
    var usePenalties: Bool = true
    var missPenalty: Double = 2.0
    var unexpectedPenalty: Double = 1.0
    var missExpectThreshold: Double = -80
    var strongObsThreshold: Double = -85
}

// MARK: - Fingerprint database index

/// Preprocesses [FingerprintPoint] into a structure convenient for scoring and collects data problems.
/// Shared by the localizer and the calibrator so the likelihood is implemented once.
struct FPPointIndex {

    struct PointModel {
        var id: String
        var position: Point2
        /// key = "shelfCode|type"
        var byShelfType: [String: FPInterval]
        /// key = shelfCode (union across types), the fallback when the exact type has no match
        var byShelf: [String: FPInterval]
        var typesPresent: Set<Int>
        /// Shelves taking part in the miss penalty (expected RSSI strong enough)
        var strongShelves: [String]
        /// Neighbour indices into models (nonexistent ids removed)
        var neighbours: [Int]
    }

    var models: [PointModel] = []
    var idToIndex: [String: Int] = [:]
    var tagToShelf: [String: String] = [:]

    // Data problems noted while indexing, for validate()
    private(set) var duplicateIds: [String] = []
    private(set) var danglingNeighbours: [(point: String, neighbour: String)] = []
    private(set) var rawPoints: [FingerprintPoint] = []

    init(points: [FingerprintPoint], tagToShelf: [String: String], missExpectThreshold: Double) {
        self.tagToShelf = tagToShelf
        self.rawPoints = points

        // 1) Dedupe: keep only the first entry per id (later ones go into duplicateIds)
        var kept: [FingerprintPoint] = []
        var seen = Set<String>()
        var dup = Set<String>()
        for p in points {
            if seen.contains(p.id) {
                dup.insert(p.id)
                continue
            }
            seen.insert(p.id)
            kept.append(p)
        }
        duplicateIds = dup.sorted()

        // 2) id → index
        for (i, p) in kept.enumerated() { idToIndex[p.id] = i }

        // 3) Range table
        var built: [PointModel] = []
        built.reserveCapacity(kept.count)
        for p in kept {
            var byShelfType: [String: FPInterval] = [:]
            var byShelf: [String: FPInterval] = [:]
            var types = Set<Int>()
            for r in p.ranges {
                guard !r.shelfCode.isEmpty else { continue }
                // Tolerate min/max occasionally swapped in the database
                let lo = Double(Swift.min(r.minRSSI, r.maxRSSI))
                let hi = Double(Swift.max(r.minRSSI, r.maxRSSI))
                let iv = FPInterval(minV: lo, maxV: hi)
                let key = "\(r.shelfCode)|\(r.type)"
                byShelfType[key] = byShelfType[key]?.merged(with: iv) ?? iv
                byShelf[r.shelfCode] = byShelf[r.shelfCode]?.merged(with: iv) ?? iv
                types.insert(r.type)
            }
            let strong = byShelf.filter { $0.value.mu >= missExpectThreshold }.map { $0.key }.sorted()
            built.append(PointModel(id: p.id, position: p.position,
                                    byShelfType: byShelfType, byShelf: byShelf,
                                    typesPresent: types, strongShelves: strong,
                                    neighbours: []))
        }

        // 4) Neighbour indices
        var dangling: [(String, String)] = []
        for (i, p) in kept.enumerated() {
            var nb: [Int] = []
            for n in p.neighbours {
                if n == p.id { continue }
                if let j = idToIndex[n] {
                    if !nb.contains(j) { nb.append(j) }
                } else {
                    dangling.append((p.id, n))
                }
            }
            built[i].neighbours = nb
        }
        danglingNeighbours = dangling.map { (point: $0.0, neighbour: $0.1) }
        models = built
    }

    var count: Int { models.count }

    // MARK: Aggregation

    /// Readings in the window → one observation per (shelf, type).
    ///
    /// Aggregation strategy (two levels):
    /// 1. several readings of one tag take the **mean**: suppresses millisecond fast fading (Rayleigh fading);
    /// 2. several tags on one shelf take the **maximum**: a shelf often carries dozens of tags,
    ///    and the strongest represents the path "closest to the shelf, least obstructed", matching the physical meaning of a "shelf-level fingerprint";
    ///    a mean would be dragged down by distant tags at the far end of the shelf and would depend strongly on how many of its tags were scanned in this window,
    ///    which is unstable across devices / scan duty cycles.
    ///    Cost: max is positively biased by noise (about +0.5–1 dB), absorbed by the sigma floor.
    ///
    /// - Parameter minRSSI: lower bound **after** correction. Calibration passes a very loose value, otherwise offset would change the set of participating readings
    ///   and make the objective discontinuous.
    func aggregate(_ readings: [BLEReading], scale: Double, offset: Double, minRSSI: Double)
        -> (observations: [FPObservation], types: Set<Int>, kept: Int) {

        var sum: [String: Double] = [:]      // key = "tag|shelf|type"
        var cnt: [String: Double] = [:]
        var meta: [String: (shelf: String, type: Int)] = [:]
        var kept = 0

        for r in readings {
            // On iOS 127 means RSSI unavailable; also block obviously invalid values
            if r.rssi >= 0 || r.rssi < -127 { continue }
            guard let shelf = tagToShelf[r.tagId], !shelf.isEmpty else { continue }  // unknown tags are ignored
            let corrected = scale * Double(r.rssi) + offset
            if corrected < minRSSI { continue }
            let key = "\(r.tagId)|\(shelf)|\(r.type)"
            sum[key] = (sum[key] ?? 0) + corrected
            cnt[key] = (cnt[key] ?? 0) + 1
            meta[key] = (shelf, r.type)
            kept += 1
        }

        var best: [String: Double] = [:]     // key = "shelf|type"
        var types = Set<Int>()
        for (key, s) in sum {
            guard let c = cnt[key], c > 0, let m = meta[key] else { continue }
            let mean = s / c
            let k2 = "\(m.shelf)|\(m.type)"
            if let b = best[k2] { best[k2] = Swift.max(b, mean) } else { best[k2] = mean }
            types.insert(m.type)
        }

        var obs: [FPObservation] = []
        obs.reserveCapacity(best.count)
        for (k2, v) in best {
            let parts = k2.split(separator: "|", maxSplits: 1, omittingEmptySubsequences: false)
            guard parts.count == 2, let t = Int(parts[1]) else { continue }
            obs.append(FPObservation(shelfCode: String(parts[0]), type: t, rssi: v))
        }
        // Fixed order for reproducible results
        obs.sort { $0.shelfCode == $1.shelfCode ? $0.type < $1.type : $0.shelfCode < $1.shelfCode }
        return (obs, types, kept)
    }

    // MARK: Likelihood

    private func lookup(_ m: PointModel, _ shelf: String, _ type: Int) -> FPInterval? {
        // Prefer the same type; when the database only has the other type, fall back to the union across types.
        if let iv = m.byShelfType["\(shelf)|\(type)"] { return iv }
        return m.byShelf[shelf]
    }

    /// Log likelihood of a point.
    ///
    /// - Matched shelves: truncated Gaussian -0.5*min(z,maxZ)²
    /// - Shelves strongly expected at the point but not scanned: -missPenalty (**miss evidence**, which cannot be ignored:
    ///   "standing in front of shelf A without hearing A's tags" is itself strong evidence against.
    ///   -2 nat ≈ miss probability 0.135, the same order as "strong tags missed within a 1.5 s window" in measurements;
    ///   a fixed small penalty rather than a true miss likelihood because the database has no sample counts / detection rates to estimate one.)
    /// - Strong shelves scanned but absent from the point's database entry: -unexpectedPenalty (lighter, since database coverage may itself be incomplete)
    ///
    /// Normalization: first average over participating terms (= geometric mean of the term likelihoods), then multiply by
    /// min(term count, evidenceCap). So
    ///   (a) points covering many shelves are not systematically pushed down by multiplying more terms;
    ///   (b) the dynamic range of a single-frame likelihood is pinned by evidenceCap, giving the HMM jump penalty a definite safety margin.
    func logLikelihood(_ obs: [FPObservation], at i: Int, params p: FPScoreParams)
        -> (normalized: Double, scaled: Double, matched: Int, terms: Int) {

        guard i >= 0 && i < models.count else { return (-0.5 * p.maxZ * p.maxZ, 0, 0, 0) }
        let m = models[i]
        var sum = 0.0
        var terms = 0
        var matched = 0
        var seen = Set<String>()

        for o in obs {
            if let iv = lookup(m, o.shelfCode, o.type) {
                let sg = Swift.max(iv.sigma(floor: p.sigmaFloor), 0.5)
                let z = Swift.min(abs(o.rssi - iv.mu) / sg, p.maxZ)
                sum += -0.5 * z * z
                terms += 1
                matched += 1
                seen.insert(o.shelfCode)
            } else if p.usePenalties && o.rssi >= p.strongObsThreshold {
                sum -= p.unexpectedPenalty
                terms += 1
            }
        }

        if p.usePenalties {
            for s in m.strongShelves where !seen.contains(s) {
                sum -= p.missPenalty
                terms += 1
            }
        }

        guard terms > 0 else {
            // No comparable terms at all: give the worst score so "points with empty ranges" cannot win out of nowhere
            let worst = -0.5 * p.maxZ * p.maxZ
            return (worst, worst * p.evidenceCap, 0, 0)
        }
        let norm = sum / Double(terms)
        let evidence = Swift.min(Double(terms), p.evidenceCap)
        return (norm, norm * evidence, matched, terms)
    }
}
