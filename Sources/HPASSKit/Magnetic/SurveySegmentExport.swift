import Foundation

/// Segment data for the dashboard "routes" page (exported during cloud map building, uploaded to the backend /api/segments/<map>).
///
/// Each segment gives samples at their "raw position" (only start / heading alignment; no multi-pass automatic alignment, no manual edits),
/// and the transform actually in use now (manual if placed by hand, otherwise automatic). The dashboard draws transform(raw position);
/// dragging / rotating adds a layer on top of the current transform and saves it as a new manual edit (also applied to the raw position, see SurveySegments.Edit).
/// Colouring is recomputed live in the dashboard with the same rules (SurveySegments.consistency); a copy is computed and written here as well.
public struct SurveySegmentExport: Codable {
    public struct Transform: Codable, Equatable {
        public var dx: Double
        public var dy: Double
        public var rotDeg: Double
        public var pivotX: Double
        public var pivotY: Double
    }

    public struct Segment: Codable {
        /// Session name @ start time (ms)
        public var id: String
        public var session: String
        public var t0Ms: Int64
        public var t1Ms: Int64
        public var lengthM: Double
        /// Samples at the raw position: [x cm, y cm, |B| µT, Bz µT] (session offset removed), about one per 25 cm
        public var raw: [[Double]]
        /// Transform actually applied now (placed by hand = the manual one, otherwise = this build's automatic alignment; nil = as is)
        public var current: Transform?
        /// The edit, if placed by hand
        public var edit: Transform?
        /// Where automatic alignment would put it regardless of manual placement (for the dashboard "reset")
        public var auto: Transform?
        public var deleted: Bool
        public var verdict: SurveySegments.Verdict
        /// Distance travelled (m) from the midpoint to this pass's nearest truth point (start / long-press correction)
        public var driftM: Double?
        public var vectorReferenceEligible: Bool? = nil
    }

    public struct Session: Codable {
        public var name: String
        /// Quality screening result (false + reason when the whole pass is unused)
        public var kept: Bool
        public var reason: String?
    }

    public struct Thresholds: Codable {
        public var cellCm: Double
        public var minRefWeight: Double
        public var minOverlapM: Double
        public var greenUT: Double
        public var yellowUT: Double
        /// Trial shift distance (cm) and minimum residual increase (µT) for "can it be verified"; see SurveySegments.ConsistencyConfig
        public var probeCm: Double? = nil
        public var minContrastUT: Double? = nil
        public var vector: SurveySegments.VectorConfig? = nil
    }

    public var version = 1
    public var mapId: String
    public var builtMs: Int64
    public var thresholds: Thresholds
    public var sessions: [Session]
    public var segments: [Segment]
    /// Segment count per colour
    public var counts: [String: Int]
    /// When present, rows with three extra columns append map +x, map +y and up in µT.
    public var vectorFrame: String? = nil

    /// - rigid: per-pass automatic alignment corrections (cloud build result ProductionBuild.rigid; pass empty when none passed quality screening)
    /// - quality: quality screening result
    /// - edits: manual edits stored on the backend
    public static func build(mapId: String, fusion: MultiSessionFusion, sessions: [SurveySession],
                             rigid allRigid: [SessionRegistration.Rigid?], autoRigid: [SessionRegistration.Rigid?]? = nil,
                             segmentAuto: [String: [SurveySegments.Edit]] = [:],
                             quality qualityReports: [SessionQualityGate.Report],
                             edits: SurveySegments.EditSet?, walkable: WalkableMap? = nil,
                             split: SurveySegments.SplitConfig = .init(),
                             consistency: SurveySegments.ConsistencyConfig = .init(),
                             samePlaceBiases: [Int: (Double, Double, Double)] = [:]) -> SurveySegmentExport {
        // Raw positions (no correction applied; deleted segments included)
        var rawSessions = sessions
        for (k, bias) in samePlaceBiases where rawSessions.indices.contains(k) {
            rawSessions[k].samePlaceBias = bias
        }
        let raw = fusion.fuse(rawSessions, includeVectorFrames: true)
        let quality = Dictionary(qualityReports.map { ($0.name, $0) }, uniquingKeysWith: { a, _ in a })
        var segs: [Segment] = []
        var pieces: [SurveySegments.Piece] = []
        for (k, s) in sessions.enumerated() {
            let ed = edits?.session(s.name)
            let rigid = k < allRigid.count ? allRigid[k] : nil
            func tr(_ r: SessionRegistration.Rigid?) -> Transform? {
                r.flatMap { $0.isIdentity ? nil : Transform(dx: $0.dx, dy: $0.dy, rotDeg: $0.rotDeg, pivotX: $0.pivotX, pivotY: $0.pivotY) }
            }
            let cur = tr(rigid)
            let auto = autoRigid.map { k < $0.count ? tr($0[k]) : nil } ?? cur
            let samples = raw.samples[k]
            let spans = SurveySegments.split(raw.tracks[k], config: split)
            let sampledSpans = spans.enumerated().map { i, sp in
                let last = i == spans.count - 1
                let mine = samples.filter { $0.tMs >= sp.t0Ms && ($0.tMs < sp.t1Ms || (last && $0.tMs <= sp.t1Ms)) }
                return SurveySegments.thin(mine, position: { $0.p })
            }
            let vectors = SurveyMagneticVectors.build(s, report: raw.reports[k], times: sampledSpans.flatMap { $0.map(\.tMs) })
            let referenceEligible = quality[s.name].map { $0.kept && $0.droppedSpans.isEmpty } ?? true
            // Distance to the nearest truth point (start / long-press correction along the way): accumulated along the raw track
            let truth = s.anchors.filter { $0.kind == "start" || $0.kind == "reanchor" }.map(\.tMs).sorted()
            let track = raw.tracks[k]
            var cum: [Double] = [0]
            for i in track.indices.dropFirst() { let d = track[i].p.distance(to: track[i - 1].p); cum.append(cum.last! + (d < 300 ? d : 0)) }
            func pathAt(_ t: Int64) -> Double? {
                guard let i = track.lastIndex(where: { $0.tMs <= t }) ?? (track.isEmpty ? nil : 0) else { return nil }
                return cum[i]
            }
            func drift(_ t: Int64) -> Double? {
                guard let a = truth.last(where: { $0 <= t }) ?? truth.first, let pa = pathAt(a), let pt = pathAt(t) else { return nil }
                return max(0, pt - pa) / 100
            }
            for (i, sp) in spans.enumerated() {
                let th = sampledSpans[i]
                guard th.count >= 2 else { continue }
                let mid = sp.t0Ms + (sp.t1Ms - sp.t0Ms) / 2
                let pin = ed?.pinned(mid)
                let deleted = ed?.deleted(mid) ?? false
                let editT = pin.map { Transform(dx: $0.dx, dy: $0.dy, rotDeg: $0.rotDeg, pivotX: $0.pivotX, pivotY: $0.pivotY) }
                let segAuto = segmentAuto[s.name]?.first { $0.contains(mid) }
                let segAutoT = segAuto.map { Transform(dx: $0.dx, dy: $0.dy, rotDeg: $0.rotDeg, pivotX: $0.pivotX, pivotY: $0.pivotY) }
                let current = editT ?? segAutoT ?? cur
                func place(_ p: Point2) -> Point2 {
                    if let e = pin { return e.apply(p) }
                    if let e = segAuto { return e.apply(p) }
                    if let r = rigid, !r.isIdentity { return r.apply(p) }
                    return p
                }
                var rows: [[Double]] = []
                var placedVectors: [SurveySegments.VectorSample] = []
                func roundedUT(_ value: Double) -> Double { (value * 100).rounded() / 100 }
                for a in th {
                    let x = (a.p.x * 10).rounded() / 10, y = (a.p.y * 10).rounded() / 10
                    var row = [x, y, roundedUT(a.f.total), roundedUT(a.f.vertical)]
                    if let b = vectors[a.tMs] {
                        let vector = SurveySegments.MapMagneticVector(x: roundedUT(b.x), y: roundedUT(b.y), up: roundedUT(b.up))
                        row += [vector.x, vector.y, vector.up]
                        placedVectors.append(.init(p: place(Point2(x, y)), field: vector.rotated((current?.rotDeg ?? 0) * .pi / 180)))
                    }
                    rows.append(row)
                }
                let id = "\(s.name)@\(sp.t0Ms)"
                pieces.append(.init(id: id, session: s.name, samples: th.map { (place($0.p), $0.f.total, $0.f.vertical) }, deleted: deleted,
                                driftM: drift(mid), vectors: placedVectors, vectorReferenceEligible: referenceEligible))
                segs.append(Segment(id: id, session: s.name, t0Ms: sp.t0Ms, t1Ms: sp.t1Ms, lengthM: (sp.lengthCm / 10).rounded() / 10,
                                    raw: rows, current: current, edit: editT, auto: segAutoT ?? auto, deleted: deleted,
                                    verdict: .init(grade: .gray, overlapM: 0, residualUT: nil, conflicts: [:], suggestDx: nil, suggestDy: nil, suggestResidualUT: nil),
                                    driftM: drift(mid).map { ($0 * 10).rounded() / 10 },
                                    vectorReferenceEligible: placedVectors.isEmpty ? nil : referenceEligible))
            }
        }
        let verdicts = SurveySegments.consistency(pieces, config: consistency, walkable: walkable.map { w in { w.isWalkable($0) } })
        var counts: [String: Int] = [:]
        for i in segs.indices {
            segs[i].verdict = verdicts[i]
            if !segs[i].deleted {
                counts[verdicts[i].grade.rawValue, default: 0] += 1
                if verdicts[i].flat == true { counts["flat", default: 0] += 1 }   // gray ones that "agree but cannot be verified"
            } else { counts["deleted", default: 0] += 1 }
        }
        let ss = sessions.map { s -> Session in
            let q = quality[s.name]
            return Session(name: s.name, kept: q?.kept ?? true, reason: q?.reason)
        }
        let hasVectors = pieces.contains { !$0.vectors.isEmpty }
        return SurveySegmentExport(mapId: mapId, builtMs: Int64((Date().timeIntervalSince1970 * 1000).rounded()),
                                   thresholds: .init(cellCm: consistency.cellCm, minRefWeight: consistency.minRefWeight,
                                                     minOverlapM: consistency.minOverlapM, greenUT: consistency.greenUT, yellowUT: consistency.yellowUT,
                                                     probeCm: consistency.probeCm, minContrastUT: consistency.minContrastUT,
                                                     vector: hasVectors ? consistency.vector : nil),
                                   sessions: ss, segments: segs, counts: counts,
                                   vectorFrame: hasVectors ? SurveyMagneticVectors.frame : nil)
    }
}
