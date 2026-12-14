import Foundation

/// While positioning, also checks "is the map still right":
///
/// - **Change detection**: on each confident fix, compare the field reading at that moment with the map's value at that position, normalized by the map's standard deviation (z).
///   When a cell has enough readings and mean |z| is still large → the field there differs from when the map was built (shelves moved, displays changed); flag it for a re-survey;
/// - **Positioning as survey (record only for now)**: also accumulate these readings per cell and compare with the surveyed field map. If the difference is small and stable,
///   low-weight merging into the map can be considered later; for now we only look and never merge, so readings from wrong fixes never get written into the map.
///
/// Saved per map workspace (live-monitor.json). Not thread-safe.
public final class LiveFieldMonitor: Codable {
    public struct Acc: Codable {
        public var n = 0
        public var sumAbsZ = 0.0
        public var sum = [0.0, 0.0, 0.0]
        /// Reading − map, summed with sign: a real change is a systematic offset, noise cancels out
        public var sumRes = [0.0, 0.0, 0.0]
        /// Map standard deviation in this cell (last value)
        public var sigma = [1.0, 1.0, 1.0]
    }

    public let cellCm: Double
    public let cols: Int
    public let rows: Int
    public private(set) var cells: [Int: Acc] = [:]

    /// - Parameter blockCm: block size for statistics. While positioning there is a reading only every ~20 cm, so a 50 cm cell gets two or three per pass;
    ///   1 m blocks need only two or three passes to judge.
    public init(field: MagneticFieldMap, blockCm: Double = 100) {
        cellCm = blockCm
        cols = Int((field.widthCm / blockCm).rounded(.up))
        rows = Int((field.heightCm / blockCm).rounded(.up))
    }

    public func matches(_ f: MagneticFieldMap) -> Bool {
        cols == Int((f.widthCm / cellCm).rounded(.up)) && rows == Int((f.heightCm / cellCm).rounded(.up))
    }

    /// A confident fix + the field features at that moment
    public func add(position p: Point2, feature f: MagneticFeature, field: MagneticFieldMap) {
        guard let m = field.sample(at: p), p.x >= 0, p.y >= 0 else { return }
        let i = Int(p.x / cellCm), j = Int(p.y / cellCm)
        guard i < cols, j < rows else { return }
        let z0: Double = abs(f.total - m.mean.total) / max(m.sigma.total, 0.5)
        let z1: Double = abs(f.vertical - m.mean.vertical) / max(m.sigma.vertical, 0.5)
        let z2: Double = abs(f.horizontal - m.mean.horizontal) / max(m.sigma.horizontal, 0.5)
        let z = (z0 + z1 + z2) / 3
        var a = cells[j * cols + i] ?? Acc()
        a.n += 1
        a.sumAbsZ += min(z, 10)
        a.sum[0] += f.total; a.sum[1] += f.vertical; a.sum[2] += f.horizontal
        a.sumRes[0] += f.total - m.mean.total
        a.sumRes[1] += f.vertical - m.mean.vertical
        a.sumRes[2] += f.horizontal - m.mean.horizontal
        a.sigma = [m.sigma.total, m.sigma.vertical, m.sigma.horizontal]
        cells[j * cols + i] = a
    }

    /// Cells that may have changed: enough readings, and the mean signed offset of some feature (noise cancels) above max(minShiftUT, map standard deviation).
    /// shiftUT in the result is the feature with the largest offset.
    public func changed(minCount: Int = 8, minShiftUT: Double = 2.0) -> [(center: Point2, shiftUT: Double, n: Int)] {
        cells.compactMap { k, a in
            guard a.n >= minCount else { return nil }
            var worst = 0.0
            for c in 0..<3 {
                let bias = abs(a.sumRes[c] / Double(a.n))
                if bias > max(minShiftUT, a.sigma[c]) { worst = max(worst, bias) }
            }
            guard worst > 0 else { return nil }
            return (Point2((Double(k % cols) + 0.5) * cellCm, (Double(k / cols) + 0.5) * cellCm), worst, a.n)
        }.sorted { $0.shiftUT > $1.shiftUT }
    }

    /// How far the field collected while positioning is from the surveyed field map: median |difference| over cells with enough readings (µT, mean of the three features)
    public func liveVsMap(_ field: MagneticFieldMap, minCount: Int = 8) -> (medianUT: Double, cells: Int)? {
        var d: [Double] = []
        for (k, a) in cells where a.n >= minCount {
            let p = Point2((Double(k % cols) + 0.5) * cellCm, (Double(k / cols) + 0.5) * cellCm)
            guard let m = field.sample(at: p) else { continue }
            let n = Double(a.n)
            let d0: Double = abs(a.sum[0] / n - m.mean.total)
            let d1: Double = abs(a.sum[1] / n - m.mean.vertical)
            let d2: Double = abs(a.sum[2] / n - m.mean.horizontal)
            d.append((d0 + d1 + d2) / 3)
        }
        guard !d.isEmpty else { return nil }
        d.sort()
        return (d[d.count / 2], d.count)
    }

    public var totalSamples: Int { cells.values.reduce(0) { $0 + $1.n } }
}
