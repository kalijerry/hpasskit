import Foundation

/// Shelf-level RSSI fingerprint positioner.
///
/// Pipeline (all textbook methods):
///   sliding-window aggregation → per-point truncated Gaussian likelihood (with missed-detection penalty) → online Viterbi smoothing on the neighbour graph
///   → posterior-weighted WKNN centroid → confidence / uncertainty
///
/// Threading: not thread-safe. Call on one serial queue (for example the BLE callback queue).
public final class FingerprintPositioner {

    // MARK: State

    private var index: FPPointIndex
    private var buffer: [BLEReading] = []
    private var bufferSorted = true

    /// Best log probability per state for online Viterbi (max subtracted every frame). nil = not initialised yet
    private var delta: [Double]?
    private var lastEstimateMs: Int64?
    private var badFrames = 0

    private var _config: PositioningConfig

    public var config: PositioningConfig {
        get { _config }
        set {
            let needRebuild = newValue.missExpectThresholdDb != _config.missExpectThresholdDb
            _config = newValue
            if needRebuild {
                // strongShelves depends on this threshold; rebuild the index when it changes
                index = FPPointIndex(points: index.rawPoints, tagToShelf: index.tagToShelf,
                                     missExpectThreshold: newValue.missExpectThresholdDb)
                delta = nil
            }
        }
    }

    public init(points: [FingerprintPoint], tagToShelf: [String: String], config: PositioningConfig = .init()) {
        self._config = config
        self.index = FPPointIndex(points: points, tagToShelf: tagToShelf,
                                  missExpectThreshold: config.missExpectThresholdDb)
    }

    // MARK: Input

    public func add(_ readings: [BLEReading]) {
        guard !readings.isEmpty else { return }
        if let last = buffer.last {
            if let first = readings.first, first.tMs < last.tMs { bufferSorted = false }
        }
        for i in 1..<Swift.max(readings.count, 1) where readings[i].tMs < readings[i - 1].tMs {
            bufferSorted = false
        }
        buffer.append(contentsOf: readings)
        // The buffer only needs to cover twice the longest window
        if let newest = readings.map(\.tMs).max() {
            let keepFrom = newest - Swift.max(_config.maxWindowMs, _config.windowMs) * 2
            if buffer.count > 512 || buffer.first.map({ $0.tMs < keepFrom }) == true {
                buffer.removeAll { $0.tMs < keepFrom }
            }
        }
    }

    public func reset() {
        buffer.removeAll()
        bufferSorted = true
        delta = nil
        lastEstimateMs = nil
        badFrames = 0
    }

    /// Give Viterbi a prior when the start is known (Gaussian, sigma on the order of 150 cm).
    public func seed(position: Point2) {
        guard index.count > 0 else { return }
        let sigma = 150.0
        var d = [Double](repeating: 0, count: index.count)
        for i in 0..<index.count {
            let z = index.models[i].position.distance(to: position) / sigma
            d[i] = -0.5 * z * z
        }
        let m = d.max() ?? 0
        for i in 0..<d.count { d[i] = Swift.max(d[i] - m, -_config.jumpLogPenalty) }
        delta = d
        badFrames = 0
    }

    // MARK: Output

    /// Call at about 1 Hz. Returns nil when the window has no usable readings.
    public func estimate(nowMs: Int64) -> PositionEstimate? {
        guard index.count > 0 else { return nil }
        let win = window(nowMs: nowMs)
        let agg = index.aggregate(win, scale: _config.rssiScale, offset: _config.rssiOffset,
                                  minRSSI: Double(_config.minRSSI))
        guard !agg.observations.isEmpty else { return nil }

        let p = scoreParams()
        var ll = [Double](repeating: 0, count: index.count)
        var norms = [Double](repeating: 0, count: index.count)
        var matched = [Int](repeating: 0, count: index.count)
        for i in 0..<index.count {
            let r = index.logLikelihood(agg.observations, at: i, params: p)
            ll[i] = r.scaled
            norms[i] = r.normalized
            matched[i] = r.matched
        }

        // --- Online Viterbi smoothing ---
        var logPost = ll
        if _config.useGraphSmoothing {
            logPost = viterbiStep(ll: ll, norms: norms, nowMs: nowMs)
        } else {
            delta = nil
            badFrames = 0
        }
        lastEstimateMs = nowMs

        let post = Self.softmax(logPost)
        return makeEstimate(tMs: nowMs, posterior: post, norms: norms, matched: matched,
                            readingsUsed: agg.kept)
    }

    /// pointId → normalised posterior (for heat maps). Does not advance the Viterbi state.
    public func scores(nowMs: Int64) -> [String: Double] {
        guard index.count > 0 else { return [:] }
        let win = window(nowMs: nowMs)
        let agg = index.aggregate(win, scale: _config.rssiScale, offset: _config.rssiOffset,
                                  minRSSI: Double(_config.minRSSI))
        guard !agg.observations.isEmpty else { return [:] }
        let p = scoreParams()
        var ll = [Double](repeating: 0, count: index.count)
        for i in 0..<index.count {
            ll[i] = index.logLikelihood(agg.observations, at: i, params: p).scaled
        }
        if _config.useGraphSmoothing, let d = delta {
            // Only one "prior + likelihood" step; delta is not written back
            let prior = transitionPrior(from: d, dtSec: dtSeconds(nowMs: nowMs))
            for i in 0..<ll.count { ll[i] += prior[i] }
        }
        let post = Self.softmax(ll)
        var out: [String: Double] = [:]
        out.reserveCapacity(post.count)
        for i in 0..<post.count { out[index.models[i].id] = post[i] }
        return out
    }

    // MARK: Data check

    /// Returns a human-readable list of data problems; empty = none found.
    public func validate() -> [String] {
        var msgs: [String] = []
        let models = index.models

        if models.isEmpty {
            msgs.append("Fingerprint database is empty: no fingerprint points")
            return msgs
        }
        if models.count < 2 {
            msgs.append("Fewer than 2 fingerprint points: graph smoothing impossible")
        }
        for id in index.duplicateIds {
            msgs.append("Duplicate fingerprint point id: \(id) (only the first kept)")
        }
        if index.tagToShelf.isEmpty {
            msgs.append("Tag → shelf mapping is empty: every reading will be dropped as an unknown tag")
        }

        // Problems in the intervals themselves (use the raw data to see anomalies hidden by merging)
        var dbShelves = Set<String>()
        for p in index.rawPoints {
            if p.ranges.isEmpty {
                msgs.append("Fingerprint point \(p.id) has no RSSI interval (it can never be matched)")
            }
            for r in p.ranges {
                if r.shelfCode.isEmpty {
                    msgs.append("Fingerprint point \(p.id) has an interval with an empty shelfCode")
                    continue
                }
                dbShelves.insert(r.shelfCode)
                if r.minRSSI > r.maxRSSI {
                    msgs.append("Fingerprint point \(p.id) shelf \(r.shelfCode)(type=\(r.type)): minRSSI(\(r.minRSSI)) > maxRSSI(\(r.maxRSSI))")
                }
                let lo = Swift.min(r.minRSSI, r.maxRSSI), hi = Swift.max(r.minRSSI, r.maxRSSI)
                if lo < -110 || hi > -10 {
                    msgs.append("Fingerprint point \(p.id) shelf \(r.shelfCode)(type=\(r.type)): RSSI out of range [\(lo), \(hi)]")
                }
                if hi - lo > 40 {
                    msgs.append("Fingerprint point \(p.id) shelf \(r.shelfCode)(type=\(r.type)): interval too wide, \(hi - lo) dB, weak discrimination")
                }
            }
        }

        // Neighbour graph
        for (pid, nid) in index.danglingNeighbours {
            msgs.append("Fingerprint point \(pid): neighbour \(nid) does not exist")
        }
        for m in models where m.neighbours.isEmpty {
            msgs.append("Fingerprint point \(m.id) has no neighbours (isolated; graph smoothing would lock it)")
        }
        for m in models {
            for j in m.neighbours where !index.models[j].neighbours.contains(where: { index.models[$0].id == m.id }) {
                msgs.append("Asymmetric neighbours: \(m.id) → \(models[j].id), but not the reverse")
            }
        }

        // Coordinates
        for i in 0..<models.count {
            for j in (i + 1)..<models.count where models[i].position.distance(to: models[j].position) < 1.0 {
                msgs.append("Fingerprint points \(models[i].id) and \(models[j].id) share coordinates: \(models[i].position)")
            }
        }

        // Coverage
        let mappedShelves = Set(index.tagToShelf.values)
        let unmapped = dbShelves.subtracting(mappedShelves).sorted()
        if !unmapped.isEmpty {
            let shown = unmapped.prefix(8).joined(separator: ", ")
            msgs.append("\(unmapped.count) shelves in the fingerprint database are missing from the tag mapping (never scanned): \(shown)")
        }
        let unused = mappedShelves.subtracting(dbShelves).sorted()
        if !unused.isEmpty {
            let shown = unused.prefix(8).joined(separator: ", ")
            msgs.append("\(unused.count) shelves in the tag mapping have no interval in the fingerprint database (readings will be treated as unexpected shelves): \(shown)")
        }
        return msgs
    }

    // MARK: - Internals

    private func scoreParams() -> FPScoreParams {
        FPScoreParams(sigmaFloor: Swift.max(_config.sigmaFloorDb, 0.5),
                      maxZ: Swift.max(_config.maxZ, 0.5),
                      evidenceCap: Swift.max(_config.evidenceCap, 1.0),
                      usePenalties: true,
                      missPenalty: _config.missPenalty,
                      unexpectedPenalty: _config.unexpectedPenalty,
                      missExpectThreshold: _config.missExpectThresholdDb,
                      strongObsThreshold: _config.strongObsThresholdDb)
    }

    /// Take a window; widen to maxWindowMs when there are too few readings (still output if not enough, just with low confidence).
    private func window(nowMs: Int64) -> [BLEReading] {
        if !bufferSorted {
            buffer.sort { $0.tMs < $1.tMs }
            bufferSorted = true
        }
        let w1 = Swift.max(_config.windowMs, 1)
        var sel = buffer.filter { $0.tMs <= nowMs && $0.tMs > nowMs - w1 }
        if sel.count < _config.minReadings {
            let w2 = Swift.max(_config.maxWindowMs, w1)
            if w2 > w1 {
                sel = buffer.filter { $0.tMs <= nowMs && $0.tMs > nowMs - w2 }
            }
        }
        return sel
    }

    private func dtSeconds(nowMs: Int64) -> Double {
        guard let last = lastEstimateMs else { return 1.0 }
        let dt = Double(nowMs - last) / 1000.0
        return Swift.min(Swift.max(dt, 0.2), 5.0)
    }

    /// Transition prior: max over {self ∪ neighbours} (with a speed-gated penalty), plus a lower bound for every state
    /// "jump from the global best": the small-probability arbitrary jump of an HMM, which lets a real jump recover.
    private func transitionPrior(from d: [Double], dtSec: Double) -> [Double] {
        let n = index.count
        var prior = [Double](repeating: -Double.greatestFiniteMagnitude, count: n)
        guard d.count == n, n > 0 else { return [Double](repeating: 0, count: n) }
        let best = d.max() ?? 0
        let jumpFloor = best - Swift.max(_config.jumpLogPenalty, 1.0)
        // Speed-gate sigma: how far one can "normally" walk in one sampling interval
        let sigmaMove = Swift.max(_config.maxSpeedCmPerSec * dtSec, 10.0)
        for j in 0..<n {
            var b = d[j]                                  // self transition, no penalty
            for i in index.models[j].neighbours {
                let dist = index.models[i].position.distance(to: index.models[j].position)
                let z = dist / sigmaMove
                let cand = d[i] - 0.5 * z * z
                if cand > b { b = cand }
            }
            prior[j] = Swift.max(b, jumpFloor)
        }
        return prior
    }

    /// Online Viterbi: keep only the best log probability per state, no paths (bounded storage).
    private func viterbiStep(ll: [Double], norms: [Double], nowMs: Int64) -> [Double] {
        let n = index.count
        // Persistently very poor fit → assume an unknown area and restart
        let bestNorm = norms.max() ?? 0
        if bestNorm < _config.badFitNormThreshold {
            badFrames += 1
            if badFrames >= Swift.max(_config.restartAfterBadFrames, 1) {
                delta = nil
                badFrames = 0
            }
        } else {
            badFrames = 0
        }

        guard let d = delta, d.count == n else {
            var nd = ll
            Self.normalizeInPlace(&nd, lowerBound: -(_config.jumpLogPenalty + 40))
            delta = nd
            return nd
        }
        let prior = transitionPrior(from: d, dtSec: dtSeconds(nowMs: nowMs))
        var nd = [Double](repeating: 0, count: n)
        for i in 0..<n { nd[i] = prior[i] + ll[i] }
        Self.normalizeInPlace(&nd, lowerBound: -(_config.jumpLogPenalty + 40))
        delta = nd
        return nd
    }

    /// Subtract the maximum and clip the lower bound to prevent numerical drift.
    private static func normalizeInPlace(_ v: inout [Double], lowerBound: Double) {
        guard let m = v.max() else { return }
        for i in 0..<v.count { v[i] = Swift.max(v[i] - m, lowerBound) }
    }

    private static func softmax(_ logv: [Double]) -> [Double] {
        guard let m = logv.max() else { return [] }
        var e = logv.map { exp(Swift.max($0 - m, -60.0)) }
        let s = e.reduce(0, +)
        if s > 0 { for i in 0..<e.count { e[i] /= s } }
        else { for i in 0..<e.count { e[i] = 1.0 / Double(e.count) } }
        return e
    }

    /// WKNN centroid + confidence / uncertainty
    private func makeEstimate(tMs: Int64, posterior: [Double], norms: [Double], matched: [Int],
                              readingsUsed: Int) -> PositionEstimate {
        let n = posterior.count
        var order = Array(0..<n)
        order.sort { a, b in
            posterior[a] == posterior[b] ? index.models[a].id < index.models[b].id : posterior[a] > posterior[b]
        }
        guard let bestIdx = order.first else {
            return PositionEstimate(tMs: tMs, position: .zero, pointId: nil, confidence: 0,
                                    uncertaintyCm: 1e4, readingsUsed: readingsUsed, candidates: [])
        }

        // --- WKNN centroid: the k points with the largest posterior, weighted by normalised posterior ---
        let k = Swift.min(Swift.max(_config.k, 1), n)
        let top = Array(order.prefix(k))
        var wsum = 0.0
        var cx = 0.0, cy = 0.0
        for i in top {
            let w = posterior[i]
            wsum += w
            cx += index.models[i].position.x * w
            cy += index.models[i].position.y * w
        }
        if wsum <= 1e-12 {
            // All posteriors zero (numerical degeneration): fall back to an equal-weight centroid
            wsum = Double(top.count)
            cx = 0; cy = 0
            for i in top { cx += index.models[i].position.x; cy += index.models[i].position.y }
        }
        let centroid = Point2(cx / wsum, cy / wsum)

        // --- Posterior sharpness: normalised entropy of the top m ---
        let m = Swift.min(8, n)
        let headRaw = order.prefix(m).map { posterior[$0] }
        let headSum = headRaw.reduce(0, +)
        var sharp = 1.0
        if m > 1 && headSum > 1e-12 {
            var h = 0.0
            for v in headRaw {
                let pv = v / headSum
                if pv > 1e-12 { h -= pv * log(pv) }
            }
            sharp = Swift.max(0.0, Swift.min(1.0, 1.0 - h / log(Double(m))))
        }

        // --- Spatial spread of the top k (weighted standard deviation) ---
        var varSum = 0.0
        if wsum > 1e-12 {
            for i in top {
                let dd = index.models[i].position.distance(to: centroid)
                varSum += posterior[i] * dd * dd
            }
            varSum /= wsum
        }
        let spread = sqrt(Swift.max(varSum, 0))
        let spreadTerm = 1.0 / (1.0 + spread / 150.0)

        // --- Fit quality: mean per-shelf log-lik of the best point (≤0), exp back to 0..1 ---
        let fitTerm = exp(Swift.max(Swift.min(norms[bestIdx], 0.0), -8.0))
        // --- Amount of evidence: number of matched shelves ---
        let evidenceTerm = Swift.min(1.0, Double(matched[bestIdx]) / 3.0)

        let confidence = Swift.max(0.0, Swift.min(1.0,
            (0.5 * sharp + 0.3 * spreadTerm + 0.2 * fitTerm) * evidenceTerm))
        // Lower confidence → larger 1-sigma radius; floor 30 cm (the accuracy of the survey points themselves)
        let uncertaintyCm = Swift.max(spread, 30.0) * (1.0 + 1.5 * (1.0 - confidence))

        let cands: [(pointId: String, score: Double)] = order
            .prefix(Swift.min(Swift.max(_config.topCandidates, 1), n))
            .map { (pointId: index.models[$0].id, score: posterior[$0]) }

        return PositionEstimate(tMs: tMs, position: centroid, pointId: index.models[bestIdx].id,
                                confidence: confidence, uncertaintyCm: uncertaintyCm,
                                readingsUsed: readingsUsed, candidates: cands)
    }
}
