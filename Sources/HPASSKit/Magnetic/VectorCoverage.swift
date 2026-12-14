import Foundation

/// 采集时「三轴磁图哪里还空着」：把涂色网格的每一格分成四类，给 2D / AR 画图和找下一个空白用。
///
/// 三轴磁图（`MagneticVectorField`）一格要至少两次不同的采集都走过才算有值；涂色只记「走过几趟」。
/// 所以这里把两者合起来：
/// - `covered`：地图包里的三轴磁图在这里有值（云端已确认，至少两次采集）
/// - `pending`：三轴还没有，但上次云端融合之后本机又走过、累计已有两趟（等云端重新生成后多半会变绿）
/// - `once`：走过，但三轴还不够（只一趟，或者两趟都是同一次采集、云端没认）→ 换一次采集再走一趟
/// - `gap`：可走区域里完全没走过
public enum VectorCoverage {
    public enum State: UInt8 {
        case outside = 0, gap, once, pending, covered
    }

    public struct Summary: Equatable {
        public var coveredM2 = 0.0
        public var pendingM2 = 0.0
        public var onceM2 = 0.0
        public var gapM2 = 0.0
        public var totalM2: Double { coveredM2 + pendingM2 + onceM2 + gapM2 }
        /// 三轴已覆盖的比例（0...1）
        public var coveredFraction: Double { totalM2 > 0 ? coveredM2 / totalM2 : 0 }
        public init() {}
    }

    /// 每格的状态（和 `paint` 同一网格，行优先）。
    /// - Parameters:
    ///   - cloud: 云端确认的每格趟数；nil = 没有云端涂色（这时只看本机趟数）
    ///   - field: 地图包里的三轴磁图；nil = 包里没有（这时没有格子是 `covered`）
    public static func classify(paint: CoveragePaint, cloud: [UInt8]?, field: MagneticVectorField?) -> [State] {
        let n = paint.cols * paint.rows
        let cloud = cloud.flatMap { $0.count == n ? $0 : nil }
        let c = paint.cellCm
        var out = [State](repeating: .outside, count: n)
        for k in 0..<n where paint.mask[k] {
            let i = k % paint.cols, j = k / paint.cols
            if let f = field, supported(f, i: i, j: j, cellCm: c) {
                out[k] = .covered
                continue
            }
            let total = paint.counts[k]
            let confirmed = cloud?[k] ?? 0
            if total == 0 {
                out[k] = .gap
            } else if total >= 2 && (cloud == nil || total > confirmed) {
                out[k] = .pending
            } else {
                out[k] = .once
            }
        }
        return out
    }

    /// 一格里取四个点（各四分之一处），至少两个点在三轴磁图有值才算覆盖。
    static func supported(_ f: MagneticVectorField, i: Int, j: Int, cellCm c: Double) -> Bool {
        var hits = 0
        for (dx, dy) in [(0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)] {
            if f.supports(Point2((Double(i) + dx) * c, (Double(j) + dy) * c)) {
                hits += 1
                if hits >= 2 { return true }
            }
        }
        return false
    }

    public static func summary(_ states: [State], cellCm: Double) -> Summary {
        var s = Summary()
        let a = cellCm * cellCm / 10_000
        for st in states {
            switch st {
            case .covered: s.coveredM2 += a
            case .pending: s.pendingM2 += a
            case .once: s.onceM2 += a
            case .gap: s.gapM2 += a
            case .outside: break
            }
        }
        return s
    }

    /// 离 p 最近的还需要补的格子中心（`gap` 或 `once`），只在 maxCm 以内找；按圈往外找。
    public static func nearestNeed(_ states: [State], cols: Int, rows: Int, cellCm: Double,
                                   from p: Point2, maxCm: Double = 3000) -> Point2? {
        guard states.count == cols * rows, cols > 0, rows > 0 else { return nil }
        let ci = Int(p.x / cellCm), cj = Int(p.y / cellCm)
        let maxR = Int(maxCm / cellCm)
        for r in 0...maxR {
            var best: (Point2, Double)?
            for j in (cj - r)...(cj + r) where j >= 0 && j < rows {
                for i in (ci - r)...(ci + r) where i >= 0 && i < cols {
                    guard abs(i - ci) == r || abs(j - cj) == r else { continue }
                    let st = states[j * cols + i]
                    guard st == .gap || st == .once else { continue }
                    let q = Point2((Double(i) + 0.5) * cellCm, (Double(j) + 0.5) * cellCm)
                    let d = q.distance(to: p)
                    if d <= maxCm && (best == nil || d < best!.1) { best = (q, d) }
                }
            }
            if let b = best { return b.0 }
        }
        return nil
    }
}
