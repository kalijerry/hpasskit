import Foundation

/// The whole cloud magnetic map building pipeline (hpass-build and evaluation SessionEvaluator.buildMaps share this code):
///
/// 1. fusion pass 1: align each session as is (start + aisle snapping) and solve the overall offsets;
/// 2. with a tag location table or shelf labels, TagTrajectoryCorrector pulls each track towards the tag anchors;
/// 3. fusion pass 2 (with corrections); SessionQualityGate checks each 10-second piece with tags / magnetics (against other sessions),
///    failing pieces are dropped, and sessions untrustworthy overall or too short are dropped entirely;
/// 4. fusion pass 3: only qualifying sessions and pieces;
/// 5. when split into several connected components (some sessions overlap the main body too little to align offsets), the field map is re-fused from the main body (component 0) only,
///    and other sessions stay out of the field map (their Bluetooth readings are still used).
///
/// Cloud builds (ProductionOptions.cloud) do every step. Evaluation turns off step 3's quality screening and step 5's exclusion by default (see ProductionOptions),
/// keeping only the global offset solve + tag correction; offMain still lists the sessions the cloud would exclude.
extension MultiSessionFusion {
    public struct ProductionOptions {
        /// SessionQualityGate quality screening (off = every session and piece is used)
        public var qualityGate: Bool
        /// Field map uses only the main connected component (off = each component aligned on its own and all kept, without aligning components to each other)
        public var mainComponentOnly: Bool
        /// Multi-pass mutual alignment (SessionRegistration): nil = automatic (only for maps without aisle centre lines; maps with aisles rely on aisle snapping)
        public var registration: Bool?
        /// Per-segment automatic alignment (SegmentRefinement, after multi-pass alignment): nil = done when the environment variable HPASS_SEGMENT_REFINE=1 (experimental)
        public var segmentRefine: Bool?
        /// Experimental raw magnetometer bias fit from geometrically matched revisits.
        /// nil enables the fit only when HPASS_SAME_PLACE_BIAS=1.
        public var samePlaceBias: Bool?
        public init(qualityGate: Bool = true, mainComponentOnly: Bool = true, registration: Bool? = nil,
                    segmentRefine: Bool? = nil, samePlaceBias: Bool? = nil) {
            self.qualityGate = qualityGate; self.mainComponentOnly = mainComponentOnly; self.registration = registration
            self.segmentRefine = segmentRefine
            self.samePlaceBias = samePlaceBias
        }
        /// Used by hpass-build for cloud map packages
        public static let cloud = ProductionOptions()
    }

    public struct ProductionBuild {
        /// Fusion result used for the field map (only sessions of the main component; equals all when there is a single component)
        public var magnetic: Result
        /// Fusion pass 3 result: all qualifying sessions (including those not connected to the main body); tracks used for Bluetooth fingerprints and map orientation
        public var all: Result
        /// Input indices of qualifying sessions (one-to-one with all.tracks / keptBLE)
        public var keptIndices: [Int]
        /// Bluetooth readings of qualifying sessions (failing pieces removed by quality screening)
        public var keptBLE: [[BLESample]]
        /// Sessions that qualified but are not connected to the main body and were not used in the field map (empty when not excluding)
        public var magExcluded: [String]
        /// Sessions that qualified but are outside the main component (listed whether or not excluded; cloud builds exclude them from the field map)
        public var offMain: [String]
        /// Quality screening result per session (empty when qualityGate is off)
        public var quality: [SessionQualityGate.Report]
        public var corrections: [String: TagTrajectoryCorrector.Stats]
        /// Number of connected components in fusion pass 3
        public var components: Int { all.components }
        /// Gate used for quality screening (the same standard is used when map self-healing merges live recordings)
        public var gate: SessionQualityGate
        /// Number of shelf label observations used
        public var signObservations: Int
        /// Multi-pass alignment corrections (session name → correction; empty when not aligned)
        public var registration: [String: SessionRegistration.Rigid] = [:]
        /// Automatic alignment actually applied per pass (one-to-one with the input, nil when not done; with hand-placed segments it applies only to unplaced parts), for the dashboard segment export
        public var rigid: [SessionRegistration.Rigid?] = []
        /// Whole-pass automatic alignment regardless of manual placement (for the dashboard "reset to automatic"; same as rigid without manual placement)
        public var autoRigid: [SessionRegistration.Rigid?] = []
        /// Per-segment automatic alignment result (session name → segment edits applied to raw positions; empty when not done)
        public var segmentAuto: [String: [SurveySegments.Edit]] = [:]
        public var samePlaceBias: SamePlaceBiasCalibration.Report?
        /// Accepted device-frame biases by original input index. Reuse for segment export.
        public var samePlaceBiases: [Int: (Double, Double, Double)] = [:]
    }

    /// Cloud map building pipeline (see the type description). Returns nil without qualifying sessions (the cloud builds no map).
    /// - ble / signs: one-to-one with sessions (missing ones count as empty)
    /// - tagPositions: tag location table (tag id → map position); empty = no table
    /// - options: which steps to run (cloud = .cloud, all of them)
    public func buildProduction(_ inputSessions: [SurveySession], ble: [[BLESample]], signs: [[SignSample]] = [],
                                tagPositions: [String: Point2] = [:], options: ProductionOptions = .cloud,
                                edits: [String: SurveySegments.SessionEdits] = [:],
                                onAllRejected: (([SessionQualityGate.Report]) -> Void)? = nil) -> ProductionBuild? {
        guard options.samePlaceBias ?? (ProcessInfo.processInfo.environment["HPASS_SAME_PLACE_BIAS"] == "1") else {
            return productionPass(inputSessions, ble: ble, signs: signs, tagPositions: tagPositions,
                                  options: options, edits: edits, onAllRejected: onAllRejected)
        }

        var admission: ProductionAdmission?
        guard var baseline = productionPass(inputSessions, ble: ble, signs: signs, tagPositions: tagPositions,
                                            options: options, edits: edits, onAdmission: { admission = $0 },
                                            onAllRejected: onAllRejected), let admission else { return nil }
        // Keep quality eligibility independent of the candidate bias. Fit on the admitted sessions
        // and intervals, then rebuild the field at the same placements that passed the baseline gate.
        let survey = SurveyMapBuilder(widthCm: map.width, heightCm: map.height, crosses: [], cellCm: cellCm)
        let walkable = SessionEvaluator.walkable(map)
        let inputs = admission.indices.enumerated().map { admittedIndex, inputIndex in
            let session = inputSessions[inputIndex]
            let points = survey.biasObservations(session, index: inputIndex, edits: edits[session.name],
                                                 keep: admission.filters[admittedIndex])
            let reference = points.isEmpty ? nil : survey.baselineRawBias(session).map { FusionVec3($0.0, $0.1, $0.2) }
            return SamePlaceBiasCalibration.Input(index: inputIndex, device: session.magneticCalibrationDevice,
                                                   observations: points, baseline: reference)
        }
        let (summary, biases) = SamePlaceBiasCalibration.fit(inputs) { a, b in walkable?.isSegmentClear(from: a, to: b) ?? true }
        baseline.samePlaceBias = summary
        guard !biases.isEmpty else { return baseline }

        var sessions = inputSessions
        let applied = biases.mapValues { ($0.x, $0.y, $0.z) }
        for (index, bias) in applied { sessions[index].samePlaceBias = bias }
        var candidate = admission.rebuild(sessions)
        candidate.samePlaceBias = summary
        candidate.samePlaceBiases = applied
        return candidate
    }

    private struct ProductionAdmission {
        let filters: [((Int64) -> Bool)?]
        let indices: [Int]
        let rebuild: ([SurveySession]) -> ProductionBuild
    }

    private func productionPass(_ sessions: [SurveySession], ble: [[BLESample]], signs: [[SignSample]],
                                tagPositions: [String: Point2], options: ProductionOptions,
                                edits: [String: SurveySegments.SessionEdits],
                                onAdmission: ((ProductionAdmission) -> Void)? = nil,
                                onAllRejected: (([SessionQualityGate.Report]) -> Void)? = nil) -> ProductionBuild? {
        let n = sessions.count
        // Bluetooth readings from periods the survey quality score marked bad are not used either (field samples are dropped in SurveyMapBuilder.prepare)
        let bleIn: [[BLESample]] = (0..<n).map { k in
            let b = k < ble.count ? ble[k] : []
            return sessions[k].qualityDrops.isEmpty ? b : b.filter { !sessions[k].qualityDropped($0.tMs) }
        }
        func bleOf(_ k: Int) -> [BLESample] { bleIn[k] }
        // Manual segment edits (segments dragged / deleted on the dashboard, see SurveySegments): applied in every fusion pass
        var ed: [SurveySegments.SessionEdits?] = sessions.map { edits[$0.name] }
        // Pass 1: align each session as is
        var r1 = fuse(sessions, edits: ed)
        // Multi-pass alignment: fine-tune each pass's position and heading by magnetics + walkable area (see SessionRegistration), applied in every later fusion pass
        var rigid: [SessionRegistration.Rigid?] = Array(repeating: nil, count: n)
        var autoRigid = rigid
        var segmentAuto: [String: [SurveySegments.Edit]] = [:]
        var registration: [String: SessionRegistration.Rigid] = [:]
        if options.registration ?? map.crosses.isEmpty, n > 0 {
            let reg = SessionRegistration(widthCm: map.width, heightCm: map.height, walkable: SessionEvaluator.walkable(map))
            // pins: hand-placed segments stay fixed (as reference); the rest is aligned automatically as usual
            func solve(_ r: Result, pins: Bool) -> [SessionRegistration.Rigid?] {
                var input: [SessionRegistration.Session] = []
                var owner: [Int] = []
                for (k, ss) in r.samples.enumerated() {
                    let isPinned: (Int64) -> Bool = { t in pins && ed[k]?.pinned(t) != nil }
                    let pinned = ss.filter { isPinned($0.tMs) }
                    let free = ss.filter { !isPinned($0.tMs) }
                    // Passes positioned along the way (reanchors beyond the start) are not moved as a whole; they only serve as reference
                    input.append(.init(name: sessions[k].name, samples: free.map { ($0.p, $0.f, $0.tMs) },
                                       fixed: SessionRegistration.Session.isMultiplyAnchored(sessions[k].anchors))); owner.append(k)
                    if !pinned.isEmpty { input.append(.init(name: sessions[k].name + "#pinned", samples: pinned.map { ($0.p, $0.f, $0.tMs) }, fixed: true)); owner.append(-1) }
                }
                var out: [SessionRegistration.Rigid?] = Array(repeating: nil, count: n)
                for (i, x) in reg.solve(input).enumerated() where owner[i] >= 0 && !x.isIdentity { out[owner[i]] = x }
                return out
            }
            rigid = solve(r1, pins: true)
            // The dashboard "reset to automatic" needs to know where automatic alignment would put things without manual placement: with placed segments, solve once more without them (dashboard only)
            if ed.contains(where: { $0?.hasPinned == true }) {
                let delOnly = ed.map { $0.map { SurveySegments.SessionEdits(edits: $0.edits.filter(\.isDeleted)) } }
                autoRigid = solve(fuse(sessions, edits: delOnly), pins: false)
            } else {
                autoRigid = rigid
            }
            for (k, r) in rigid.enumerated() { if let r { registration[sessions[k].name] = r } }
            if !registration.isEmpty { r1 = fuse(sessions, rigid: rigid, edits: ed) }
            // Per-segment automatic alignment: after whole-pass alignment, fine-tune each segment a little (consecutive segments joined end to end), applied as "automatically placed" segment edits
            if options.segmentRefine ?? (ProcessInfo.processInfo.environment["HPASS_SEGMENT_REFINE"] == "1") {
                var pieces: [SegmentRefinement.Piece] = []
                for (k, ss) in r1.samples.enumerated() {
                    for sp in SurveySegments.split(r1.tracks[k]) {
                        let mine = ss.filter { $0.tMs >= sp.t0Ms && $0.tMs <= sp.t1Ms }
                        let th = SurveySegments.thin(mine, position: { $0.p })
                        guard th.count >= 2 else { continue }
                        let mid = sp.t0Ms + (sp.t1Ms - sp.t0Ms) / 2
                        pieces.append(.init(session: k, t0Ms: sp.t0Ms, t1Ms: sp.t1Ms, samples: th.map { ($0.p, $0.f.total, $0.f.vertical) },
                                            fixed: ed[k]?.pinned(mid) != nil))
                    }
                }
                let moves = SegmentRefinement(walkable: SessionEvaluator.walkable(map)).solve(pieces)
                var added: [Int: [SurveySegments.Edit]] = [:]
                for (i, pc) in pieces.enumerated() where !pc.fixed && !moves[i].isIdentity {
                    // Raw position → whole-pass alignment → this segment's fine-tuning, combined into one (rotation + translation, pivot 0)
                    let r = rigid[pc.session], mv = moves[i]
                    func f(_ p: Point2) -> Point2 { mv.apply(r?.apply(p) ?? p) }
                    let o = f(.zero)
                    added[pc.session, default: []].append(.init(session: sessions[pc.session].name, t0Ms: pc.t0Ms, t1Ms: pc.t1Ms,
                                                                dx: o.x, dy: o.y, rotDeg: (r?.rotDeg ?? 0) + mv.rotDeg))
                    segmentAuto[sessions[pc.session].name, default: []].append(added[pc.session]!.last!)
                }
                if !added.isEmpty {
                    for (k, a) in added { ed[k] = SurveySegments.SessionEdits(edits: (ed[k]?.edits ?? []) + a) }
                    r1 = fuse(sessions, rigid: rigid, edits: ed)
                }
            }
        }
        // Shelf labels: each becomes the region "the person should be in front of that shelf section"
        let shelfSigns = ShelfSigns(map: map, walkable: SessionEvaluator.walkable(map))
        let signObs: [[TagTrajectoryCorrector.SignObservation]] = (0..<n).map { k in
            (k < signs.count ? signs[k] : []).compactMap { x in
                shelfSigns.sign(for: x.text).map { sg in .init(tMs: x.tMs, region: { shelfSigns.nearestValid(sg, to: $0) }) }
            }
        }
        let signDist: [[(tMs: Int64, distanceTo: (Point2) -> Double)]] = (0..<n).map { k in
            (k < signs.count ? signs[k] : []).compactMap { x in
                shelfSigns.sign(for: x.text).map { sg in (x.tMs, { shelfSigns.distance(sg, from: $0) }) }
            }
        }
        let nSigns = signObs.reduce(0) { $0 + $1.count }
        // Tag-anchored correction
        var corrections: [((Int64) -> Point2)?] = Array(repeating: nil, count: n)
        var corrStats: [String: TagTrajectoryCorrector.Stats] = [:]
        if (!tagPositions.isEmpty || nSigns > 0) && !map.crosses.isEmpty {
            let corr = TagTrajectoryCorrector(tagPositions: tagPositions)
            for (k, s) in sessions.enumerated() {
                guard let (fn, st) = corr.solve(track: r1.tracks[k], ble: bleOf(k), signs: signObs[k]) else { continue }
                corrections[k] = fn
                corrStats[s.name] = st
            }
        }
        let gate = SessionQualityGate(tagPositions: tagPositions)
        if map.crosses.isEmpty { gate.minPathCm = 500; gate.minGoodSamples = 150 }   // rooms are small; a few metres are enough
        var quality: [SessionQualityGate.Report] = []
        var filters: [((Int64) -> Bool)?] = []
        var keepIdx: [Int] = []
        if !options.qualityGate {
            filters = Array(repeating: nil, count: n); keepIdx = Array(0..<n)
        } else {
        // Pass 2: aligned with corrections, quality check
        let r2 = fuse(sessions, corrections: corrections, rigid: rigid, edits: ed)
        for (k, s) in sessions.enumerated() {
            let others = MagneticFieldBuilder(widthCm: map.width, heightCm: map.height, cellCm: cellCm)
            var any = false
            for (j, ss) in r2.samples.enumerated() where j != k { for x in ss { _ = others.add(position: x.p, feature: x.f); any = true } }
            let v = gate.evaluate(name: s.name, track: r2.tracks[k], ble: bleOf(k), mag: r2.samples[k],
                                  others: any ? others.snapshot() : nil, othersBuilder: any ? others : nil,
                                  signs: signDist[k])
            quality.append(v.report)
            if let keep = v.keep { filters.append(keep); keepIdx.append(k) }
        }
        }
        // Nothing passed: hand each session's screening result to the caller (cloud builds print it; otherwise all you see is "no qualifying sessions")
        guard !keepIdx.isEmpty else { onAllRejected?(quality); return nil }
        // Pass 3: only qualifying sessions and pieces
        let keptCorr = keepIdx.map { corrections[$0] }
        let keptRigid = keepIdx.map { rigid[$0] }
        let keptEd = keepIdx.map { ed[$0] }
        let keptBLE = keepIdx.enumerated().map { j, k in filters[j].map { f in bleOf(k).filter { f($0.tMs) } } ?? bleOf(k) }
        func finish(_ input: [SurveySession], reusing previous: Result? = nil) -> ProductionBuild {
            let kept = keepIdx.map { input[$0] }
            let all = previous ?? fuse(kept, filters: filters, corrections: keptCorr, rigid: keptRigid, edits: keptEd)
            // Sessions not connected to the main body: overall offsets cannot be aligned (may differ by 10–16 µT); the field map uses only the main body (component 0)
            var magnetic = all
            let offMain = all.sessions.filter { $0.component != 0 }.map(\.name)
            var excluded: [String] = []
            if all.components > 1 && options.mainComponentOnly {
                let main = all.sessions.indices.filter { all.sessions[$0].component == 0 }
                excluded = offMain
                magnetic = fuse(main.map { kept[$0] }, filters: main.map { filters[$0] }, corrections: main.map { keptCorr[$0] },
                                rigid: main.map { keptRigid[$0] }, edits: main.map { keptEd[$0] })
            }
            return ProductionBuild(magnetic: magnetic, all: all, keptIndices: keepIdx, keptBLE: keptBLE, magExcluded: excluded,
                                   offMain: offMain, quality: quality, corrections: corrStats, gate: gate, signObservations: nSigns,
                                   registration: registration, rigid: rigid, autoRigid: autoRigid, segmentAuto: segmentAuto)
        }
        onAdmission?(ProductionAdmission(filters: filters, indices: keepIdx, rebuild: { finish($0) }))
        // Without screening or corrections, pass 3 equals pass 1; reuse it
        return finish(sessions, reusing: !options.qualityGate && corrStats.isEmpty ? r1 : nil)
    }
}
