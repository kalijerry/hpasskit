import Foundation

/// One Bluetooth reading (tag advertisement): time, tag id, signal strength (dBm).
public struct BLESample {
    public var tMs: Int64
    public var id: String
    public var rssi: Double
    public init(tMs: Int64, id: String, rssi: Double) { self.tMs = tMs; self.id = id; self.rssi = rssi }
}

/// Automatic Bluetooth fingerprints: during map surveys the position is known (ARKit + aisle snapping), so nearby tag signal strengths are recorded along the way and fingerprints are generated automatically, with no manual point collection.
///
/// Two things are stored:
/// - **cell fingerprints**: one cell per 2 m, holding each tag's mean signal strength in that cell;
/// - **tag positions**: each tag's rough position, weighted by "where it is heard loudest".
/// Positioning takes tags heard in the last 3 seconds; both methods give a position likelihood: cell fingerprints are accurate where surveyed, tag positions extrapolate to places nearby that were not walked.
/// Used as "coarse positioning" for the magnetic particle filter: within seconds of a cold start it corrals particles into the right area, and magnetics refine.
public struct BLEFingerprintMap: Codable {
    public struct Cell: Codable {
        public var x: Double
        public var y: Double
        /// Tag → mean signal strength
        public var tags: [String: Double]
        public var samples: Int
    }
    public struct Tag: Codable {
        public var x: Double
        public var y: Double
        /// Strongest signal ever heard
        public var maxRssi: Double
        public var samples: Int
    }

    /// One learned band of "signal → maximum distance from the tag": for mean signal ≥ minRssi (dBm), range rangeCm.
    public struct RangeBin: Codable, Equatable {
        public var minRssi: Double
        public var rangeCm: Double
        /// Number of readings used for this band
        public var samples: Int
        public init(minRssi: Double, rangeCm: Double, samples: Int) { self.minRssi = minRssi; self.rangeCm = rangeCm; self.samples = samples }
    }

    public var cellCm: Double
    public var cells: [Cell]
    public var tags: [String: Tag]
    /// Tag ranges learned at this venue (mapping data: per signal band, P90 of the distance from mapping track positions to learned tag positions), ordered by minRssi from strong to weak.
    /// nil = not learned (use BLEAssist's fixed table). Base maps synthesized from the tag location table (manual points) do not carry this and use the fixed table.
    public var learnedRanges: [RangeBin]? = nil

    public var isEmpty: Bool { cells.isEmpty }

    /// Mean signal rssi (dBm) → maximum distance from the tag (cm). Uses learned ranges when available, otherwise nil (caller uses the fixed table).
    public func learnedRangeCm(_ rssi: Double) -> Double? {
        guard let bins = learnedRanges, !bins.isEmpty else { return nil }
        if let b = bins.first(where: { rssi >= $0.minRssi }) { return b.rangeCm }
        return nil
    }

    /// Learns tag ranges: each entry is "a tag's mean signal in a cell, distance from cell centre to the learned tag position, reading count",
    /// banded by signal and taking a reading-weighted quantile. A band with fewer than minSamples readings is not a band of its own (merged into the next weaker one); weaker signals never get a smaller range.
    /// - Parameters:
    ///   - edges: lower bounds of the bands (dBm, strong to weak); anything weaker than the last is not learned (fixed table)
    ///   - quantile: which quantile to take (P90 by default)
    public static func learnRanges(_ obs: [(distanceCm: Double, rssi: Double, n: Int)],
                                   edges: [Double] = [-60, -65, -70, -75, -80, -85, -90],
                                   quantile: Double = 0.9, marginCm: Double = 0, minSamples: Int = 200) -> [RangeBin]? {
        var perBin = [[(d: Double, n: Int)]](repeating: [], count: edges.count)
        for o in obs where o.n > 0 {
            guard let k = edges.firstIndex(where: { o.rssi >= $0 }) else { continue }
            perBin[k].append((o.distanceCm, o.n))
        }
        var out: [RangeBin] = []
        var pending: [(d: Double, n: Int)] = []
        for (k, e) in edges.enumerated() {
            pending += perBin[k]
            let total = pending.reduce(0) { $0 + $1.n }
            guard total >= minSamples else { continue }
            let s = pending.sorted { $0.d < $1.d }
            var acc = 0, q = s.last!.d
            for x in s { acc += x.n; if Double(acc) >= quantile * Double(total) { q = x.d; break } }
            out.append(RangeBin(minRssi: e, rangeCm: q + marginCm, samples: total))
            pending = []
        }
        guard !out.isEmpty else { return nil }
        // Weak signal ranges are no smaller than strong ones
        for i in out.indices.dropFirst() { out[i].rangeCm = max(out[i].rangeCm, out[i - 1].rangeCm) }
        return out
    }

    /// Observations used for matching: only the strongest K above minRssi
    public static func strongest(_ obs: [String: Double], k: Int = 12, minRssi: Double = -95) -> [(String, Double)] {
        Array(obs.filter { $0.value >= minRssi }.sorted { $0.value > $1.value }.prefix(k))
    }

    /// Log likelihood of a cell fingerprint (larger is more similar). A strong observed tag absent from this cell is penalized (more for stronger signals).
    public func cellLogLikelihood(_ c: Cell, _ obs: [(String, Double)], sigma: Double = 7) -> Double {
        var ll = 0.0
        for (id, r) in obs {
            if let m = c.tags[id] {
                let d = r - m
                ll -= d * d / (2 * sigma * sigma)
            } else {
                let miss = max(0, r + 95)
                ll -= miss * miss / (2 * 10 * 10)
            }
        }
        return ll
    }

    /// Position from cell fingerprints: softmax over all cells by likelihood, weighted mean (only around the best few cells).
    public func estimateByCells(_ obsAll: [String: Double]) -> (position: Point2, spreadCm: Double)? {
        let obs = Self.strongest(obsAll)
        guard obs.count >= 3, !cells.isEmpty else { return nil }
        var scored = cells.filter { $0.samples >= 5 }.map { ($0, cellLogLikelihood($0, obs)) }
        guard let best = scored.map(\.1).max() else { return nil }
        scored = scored.filter { $0.1 > best - 6 }
        var w = 0.0, x = 0.0, y = 0.0
        for (c, ll) in scored { let e = exp(ll - best); w += e; x += e * c.x; y += e * c.y }
        let p = Point2(x / w, y / w)
        var v = 0.0
        for (c, ll) in scored { let e = exp(ll - best); v += e * Point2(c.x, c.y).distance(to: p) * Point2(c.x, c.y).distance(to: p) }
        return (p, (v / w).squareRoot())
    }

    /// Position from tag positions: positions of the strongest few heard tags, weighted by signal strength.
    public func estimateByTags(_ obsAll: [String: Double], k: Int = 6) -> (position: Point2, spreadCm: Double)? {
        let obs = Self.strongest(obsAll, k: k).compactMap { o in tags[o.0].map { ($0, o.1) } }
        guard obs.count >= 2 else { return nil }
        var w = 0.0, x = 0.0, y = 0.0
        for (t, r) in obs { let e = pow(10, (r + 100) / 10); w += e; x += e * t.x; y += e * t.y }
        let p = Point2(x / w, y / w)
        var v = 0.0
        for (t, r) in obs { let e = pow(10, (r + 100) / 10); let d = Point2(t.x, t.y).distance(to: p); v += e * d * d }
        return (p, max((v / w).squareRoot(), 200))
    }

    /// Combined coarse position: when both are available, weighted by their respective spreads
    public func estimate(_ obs: [String: Double]) -> (position: Point2, spreadCm: Double)? {
        let a = estimateByCells(obs), b = estimateByTags(obs)
        switch (a, b) {
        case let (a?, b?):
            let wa = 1 / max(a.spreadCm, 100), wb = 1 / max(b.spreadCm, 100)
            let p = Point2((a.position.x * wa + b.position.x * wb) / (wa + wb), (a.position.y * wa + b.position.y * wb) / (wa + wb))
            return (p, max(min(a.spreadCm, b.spreadCm), a.position.distance(to: b.position) / 2))
        case let (a?, nil): return a
        case let (nil, b?): return b
        default: return nil
        }
    }
}

/// Accumulates Bluetooth fingerprints from mapping survey sessions (positions from the track aligned and aisle-snapped by SurveyMapBuilder).
public final class BLEFingerprintBuilder {
    public let cellCm: Double
    private var cells: [Int: (x: Double, y: Double, n: Int, tags: [String: (n: Int, sum: Double)])] = [:]
    private var tagAcc: [String: (w: Double, x: Double, y: Double, maxR: Double, n: Int)] = [:]
    /// Second moment of "where each tag is heard" (weighted towards strong signals): a fixed tag is heard only in a small area,
    /// while phones and watches carried by people are equally loud everywhere and get an absurdly large range → not used as tags
    private var tagSpread: [String: (w: Double, xx: Double, yy: Double)] = [:]
    private let cols: Int
    /// Tag list (tag IDs exported from the back-office system). When given, only listed tags are collected
    public var whitelist: Set<String>?
    /// A heard range (std dev of strong-signal positions) above this (cm) means not a fixed device
    public var maxSpreadCm = 1500.0
    /// Also learn this venue's tag ranges when generating (BLEFingerprintMap.learnedRanges)
    public var learnRanges = true

    /// Accumulation state (saved for incremental building, continued next time)
    public struct State: Codable {
        public struct CellAcc: Codable { var x: Double; var y: Double; var n: Int; var tagN: [String: Int]; var tagSum: [String: Double] }
        public struct TagAcc: Codable { var w: Double; var x: Double; var y: Double; var maxR: Double; var n: Int }
        var cellCm: Double
        var cols: Int
        var cells: [Int: CellAcc]
        var tags: [String: TagAcc]
        var spread: [String: [Double]]?
    }

    public func state() -> State {
        State(cellCm: cellCm, cols: cols,
              cells: cells.mapValues { c in .init(x: c.x, y: c.y, n: c.n, tagN: c.tags.mapValues(\.n), tagSum: c.tags.mapValues(\.sum)) },
              tags: tagAcc.mapValues { .init(w: $0.w, x: $0.x, y: $0.y, maxR: $0.maxR, n: $0.n) },
              spread: tagSpread.mapValues { [$0.w, $0.xx, $0.yy] })
    }

    public init(state s: State) {
        cellCm = s.cellCm
        cols = s.cols
        cells = s.cells.mapValues { c in
            (c.x, c.y, c.n, Dictionary(uniqueKeysWithValues: c.tagN.map { ($0.key, (n: $0.value, sum: c.tagSum[$0.key] ?? 0)) }))
        }
        tagAcc = s.tags.mapValues { ($0.w, $0.x, $0.y, $0.maxR, $0.n) }
        tagSpread = (s.spread ?? [:]).compactMapValues { $0.count == 3 ? ($0[0], $0[1], $0[2]) : nil }
    }

    public init(widthCm: Double, heightCm: Double, cellCm: Double = 200) {
        self.cellCm = cellCm
        cols = max(Int((widthCm / cellCm).rounded(.up)), 1)
    }

    /// Only tag readings, with strength above −100 dBm
    public func add(position p: Point2, id: String, rssi: Double) {
        guard rssi >= -100, rssi < 0, p.x >= 0, p.y >= 0 else { return }
        if let wl = whitelist, !wl.contains(id) { return }
        let i = Int(p.x / cellCm), j = Int(p.y / cellCm)
        let k = j * cols + i
        var c = cells[k] ?? ((Double(i) + 0.5) * cellCm, (Double(j) + 0.5) * cellCm, 0, [:])
        c.n += 1
        var t = c.tags[id] ?? (0, 0)
        t.n += 1; t.sum += rssi
        c.tags[id] = t
        cells[k] = c
        // Tag positions: strong signals weigh more (-60 dBm is 1000× -90 dBm)
        let w = pow(10, (rssi + 100) / 10)
        var a = tagAcc[id] ?? (0, 0, 0, -200, 0)
        a.w += w; a.x += w * p.x; a.y += w * p.y; a.maxR = max(a.maxR, rssi); a.n += 1
        tagAcc[id] = a
        if rssi >= -85 {
            var sp = tagSpread[id] ?? (0, 0, 0)
            sp.w += 1; sp.xx += p.x * p.x; sp.yy += p.y * p.y
            tagSpread[id] = sp
        }
    }

    /// One session: Bluetooth readings interpolated onto the track by time (dropped when more than 0.5 s from the nearest track point)
    public func add(samples: [BLESample], track: [(tMs: Int64, p: Point2)]) -> Int {
        guard track.count >= 2 else { return 0 }
        let times = track.map(\.tMs)
        var used = 0
        for s in samples {
            var lo = 0, hi = times.count - 1
            guard s.tMs >= times[lo] - 500, s.tMs <= times[hi] + 500 else { continue }
            while hi - lo > 1 { let m = (lo + hi) / 2; if times[m] <= s.tMs { lo = m } else { hi = m } }
            let a = track[lo], b = track[hi]
            guard min(abs(s.tMs - a.tMs), abs(s.tMs - b.tMs)) <= 500 else { continue }
            let f = b.tMs > a.tMs ? min(max(Double(s.tMs - a.tMs) / Double(b.tMs - a.tMs), 0), 1) : 0
            add(position: Point2(a.p.x + (b.p.x - a.p.x) * f, a.p.y + (b.p.y - a.p.y) * f), id: s.id, rssi: s.rssi)
            used += 1
        }
        return used
    }

    public var sampleCount: Int { cells.values.reduce(0) { $0 + $1.n } }

    /// Std dev (cm) of positions where strong signals (≥ −85 dBm) occur; not judged with fewer than 5 strong readings
    public func spreadCm(_ id: String) -> Double? {
        guard let sp = tagSpread[id], sp.w >= 5, let a = tagAcc[id] else { return nil }
        // Approximated with the mean of the same strong readings: E[x²] − E[x]² (weighted centre as the mean; small bias)
        let mx = a.x / a.w, my = a.y / a.w
        let vx = max(sp.xx / sp.w - mx * mx, 0), vy = max(sp.yy / sp.w - my * my, 0)
        return (vx + vy).squareRoot()
    }

    /// Dropped as "not a fixed device"
    public var rejectedMoving: [String] { tagAcc.keys.filter { (spreadCm($0) ?? 0) > maxSpreadCm } }

    /// Finds tag IDs (XX-XX-XX-XX) in text for the tag list: CSV, TXT, or back-office spreadsheets saved as CSV all work
    public static func parseIdList(_ text: String) -> Set<String> {
        var out = Set<String>()
        let pattern = try! NSRegularExpression(pattern: "\\b[0-9A-Fa-f]{2}-[0-9A-Fa-f]{2}-[0-9A-Fa-f]{2}-[0-9A-Fa-f]{2}\\b")
        let ns = text as NSString
        for m in pattern.matches(in: text, range: NSRange(location: 0, length: ns.length)) {
            out.insert(ns.substring(with: m.range).uppercased())
        }
        return out
    }

    public func build() -> BLEFingerprintMap {
        let cs = cells.values.map { c in
            BLEFingerprintMap.Cell(x: c.x, y: c.y, tags: c.tags.mapValues { $0.sum / Double($0.n) }, samples: c.n)
        }.sorted { ($0.y, $0.x) < ($1.y, $1.x) }
        var tags: [String: BLEFingerprintMap.Tag] = [:]
        for (id, a) in tagAcc where a.w > 0 {
            if let sp = spreadCm(id), sp > maxSpreadCm { continue }   // heard everywhere: most likely a device carried by someone
            tags[id] = .init(x: a.x / a.w, y: a.y / a.w, maxRssi: a.maxR, samples: a.n)
        }
        var m = BLEFingerprintMap(cellCm: cellCm, cells: cs, tags: tags)
        if learnRanges {
            var obs: [(distanceCm: Double, rssi: Double, n: Int)] = []
            for c in cells.values {
                for (id, a) in c.tags {
                    guard let t = tags[id], a.n > 0 else { continue }
                    obs.append((Point2(c.x, c.y).distance(to: Point2(t.x, t.y)), a.sum / Double(a.n), a.n))
                }
            }
            m.learnedRanges = BLEFingerprintMap.learnRanges(obs)
        }
        return m
    }
}

extension SurveySessionLoader {
    /// Reads a session's ble.csv (only rows with a tag id). Returns empty when the file is missing.
    public static func loadBLE(_ dir: URL) -> [BLESample] {
        guard let text = try? String(contentsOf: dir.appendingPathComponent("ble.csv"), encoding: .utf8) else { return [] }
        var out: [BLESample] = []
        for line in text.split(separator: "\n").dropFirst() {
            let r = line.split(separator: ",", omittingEmptySubsequences: false)
            guard r.count >= 4, let t = Int64(r[0]), !r[2].isEmpty, let rssi = Double(r[3]) else { continue }
            out.append(BLESample(tMs: t, id: String(r[2]), rssi: rssi))
        }
        return out
    }
}
