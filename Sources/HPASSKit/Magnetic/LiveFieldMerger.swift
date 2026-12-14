import Foundation

/// Map self-healing: merge trustworthy magnetic samples from live-positioning recordings into the surveyed magnetic map at low weight.
///
/// - Each recording is first aligned to the survey data's overall offset (common cells ≥ minCommonCells; unused without overlap, or if the residual stays large after alignment),
///   then passes the same quality screening as survey sessions (SessionQualityGate: BLE tags / shelf signs / field residual; bad windows dropped with their neighbours);
/// - cells not covered by survey data (< 5 samples): filled only with enough live data (≥ fillMinSamples), variance inflated by liveSigmaInflate;
/// - cells already covered: each live sample counts as only `weight` (default 0.3) samples, and the total weight is at most half the survey sample count,
///   so survey data always dominates and live data only corrects slowly; cells differing too much from the survey mean (> maxCellShiftUT) are left alone and recorded as conflicts.
public final class LiveFieldMerger {
    public struct RunInfo: Codable {
        public var name: String
        public var used: Bool
        public var reason: String?
        public var trust: LiveTrustReport
        /// Offset removed when aligning (µT): |B|, Bz, Bh
        public var offset: [Double]?
        public var commonCells: Int
        public var samplesUsed: Int
    }

    public struct Report: Codable {
        public var runsGiven: Int
        public var runsUsed: Int
        public var samplesUsed: Int
        public var cellsAdded: Int
        public var cellsUpdated: Int
        public var cellsConflict: Int
        /// Median / maximum shift of the mean in updated cells (µT, |B|)
        public var medianShiftUT: Double?
        public var maxShiftUT: Double?
        public var runs: [RunInfo]
    }

    public var weight = 0.3
    public var maxLiveShare = 0.5
    public var fillMinSamples = 8
    public var liveSigmaInflate = 1.5
    public var minCommonCells = 20
    public var alignMinSurveyCount = 5
    public var alignMinLiveCount = 3
    public var maxAlignMadUT = 4.0
    public var maxCellShiftUT = 8.0

    public init() {}

    public func merge(survey: MagneticFieldBuilder, runs: [LiveRunSamples], gate: SessionQualityGate) -> (builder: MagneticFieldBuilder, report: Report) {
        let base = survey.snapshot()
        let acc = MagneticFieldBuilder(widthCm: base.widthCm, heightCm: base.heightCm, cellCm: base.cellCm)
        var infos: [RunInfo] = []
        func med(_ a: [Double]) -> Double { let s = a.sorted(); return s[s.count / 2] }
        for r in runs {
            var info = RunInfo(name: r.name, used: false, reason: r.report.reason, trust: r.report, offset: nil, commonCells: 0, samplesUsed: 0)
            defer { infos.append(info) }
            guard r.report.used, !r.samples.isEmpty else { continue }
            // 1. Align the overall offset
            let own = MagneticFieldBuilder(widthCm: base.widthCm, heightCm: base.heightCm, cellCm: base.cellCm)
            for x in r.samples { _ = own.add(position: x.p, feature: x.f) }
            let s = own.snapshot()
            var d: [[Double]] = [[], [], []]
            for k in s.counts.indices where s.counts[k] >= alignMinLiveCount && base.counts[k] >= alignMinSurveyCount {
                for c in 0..<3 { d[c].append(s.means[k * 3 + c] - base.means[k * 3 + c]) }
            }
            info.commonCells = d[0].count
            guard d[0].count >= minCommonCells else {
                info.reason = L("liveMerge.noOverlap", "Not enough overlap with survey data ({0} < {1} common cells); cannot align the overall offset", d[0].count, minCommonCells)
                continue
            }
            let off = d.map(med)
            info.offset = off.map { ($0 * 100).rounded() / 100 }
            let mad = med(d[0].map { abs($0 - off[0]) })
            guard mad <= maxAlignMadUT else {
                info.reason = L("liveMerge.mismatch", "Field does not match (median cell residual after alignment {0} µT > {1})", String(format: "%.1f", mad), String(format: "%.1f", maxAlignMadUT))
                continue
            }
            let o = MagneticFeature(total: off[0], vertical: off[1], horizontal: off[2])
            let mag = r.samples.map { (tMs: $0.tMs, p: $0.p, f: $0.f - o) }
            // 2. Same quality screening as survey sessions
            let v = gate.evaluate(name: r.name, track: r.track, ble: r.ble, mag: mag, others: base, othersBuilder: survey, signs: r.signs)
            guard let keep = v.keep else {
                info.reason = L("liveMerge.screened", "Failed quality screening: {0}", v.report.reason ?? "")
                continue
            }
            var n = 0
            for x in mag where keep(x.tMs) { if acc.add(position: x.p, feature: x.f) { n += 1 } }
            info.samplesUsed = n
            info.used = n > 0
            if n == 0 { info.reason = L("liveMerge.empty", "No samples left after quality screening") }
        }
        // 3. Merge into the survey data
        var out = base
        let live = acc.snapshot()
        var added = 0, updated = 0, conflict = 0
        var shifts: [Double] = []
        for k in live.counts.indices where live.counts[k] > 0 {
            let nl = live.counts[k], c0 = base.counts[k]
            if c0 >= alignMinSurveyCount {
                // Covered: low weight, slow update
                let nbEff = min(weight * Double(nl), maxLiveShare * Double(c0))
                guard nbEff >= 0.5 else { continue }
                var ok = true
                for c in 0..<3 where abs(live.means[k * 3 + c] - base.means[k * 3 + c]) > maxCellShiftUT { ok = false }
                guard ok else { conflict += 1; continue }
                let na = Double(c0), tot = na + nbEff
                for c in 0..<3 {
                    let i = k * 3 + c
                    let delta = live.means[i] - base.means[i]
                    out.means[i] = base.means[i] + delta * nbEff / tot
                    out.m2s[i] = base.m2s[i] + live.m2s[i] * (nbEff / Double(nl)) + delta * delta * na * nbEff / tot
                }
                out.counts[k] = c0 + Int(nbEff.rounded())
                shifts.append(abs(out.means[k * 3] - base.means[k * 3]))
                updated += 1
            } else if nl >= fillMinSamples {
                // Not covered: fill in. Count set to 5 (just enough to make a cell); variance inflated by the spread of the live samples
                let cnt = max(alignMinSurveyCount, Int((weight * Double(nl)).rounded()))
                for c in 0..<3 {
                    let i = k * 3 + c
                    let var1 = live.m2s[i] / Double(max(nl - 1, 1))
                    out.means[i] = live.means[i]
                    out.m2s[i] = var1 * liveSigmaInflate * liveSigmaInflate * Double(cnt - 1)
                }
                out.counts[k] = cnt
                added += 1
            }
        }
        let builder = MagneticFieldBuilder(snapshot: out) ?? survey
        let sorted = shifts.sorted()
        let rep = Report(runsGiven: runs.count, runsUsed: infos.filter(\.used).count, samplesUsed: infos.reduce(0) { $0 + $1.samplesUsed },
                         cellsAdded: added, cellsUpdated: updated, cellsConflict: conflict,
                         medianShiftUT: sorted.isEmpty ? nil : sorted[sorted.count / 2], maxShiftUT: sorted.last, runs: infos)
        return (builder, rep)
    }
}
