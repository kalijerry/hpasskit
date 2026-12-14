import Foundation

/// "Where the 3-axis magnetic map is still empty" during surveys: splits each cell of the paint grid into four classes, for the 2D / AR drawing and finding the next gap.
///
/// A cell of the 3-axis map (`MagneticVectorField`) has a value only after at least two different surveys walked it; paint only records "how many passes".
/// So this combines the two:
/// - `covered`: the map package's 3-axis map has a value here (confirmed in the cloud, at least two surveys)
/// - `pending`: no 3-axis value yet, but the device walked here again after the last cloud fusion and has two passes in total (likely to turn green after the cloud regenerates)
/// - `once`: walked, but not enough for 3-axis (only one pass, or both passes from the same survey, which the cloud does not accept) → walk it again in another survey
/// - `gap`: never walked, inside the walkable area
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
        /// Fraction covered in 3-axis (0...1)
        public var coveredFraction: Double { totalM2 > 0 ? coveredM2 / totalM2 : 0 }
        public init() {}
    }

    /// State of each cell (same grid as `paint`, row-major).
    /// - Parameters:
    ///   - cloud: per-cell passes confirmed in the cloud; nil = no cloud paint (only device passes count then)
    ///   - field: the map package's 3-axis map; nil = not in the package (then no cell is `covered`)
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

    /// Takes four points in a cell (at the quarter positions); the cell is covered when at least two of them have a 3-axis value.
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

    /// Centre of the nearest cell that still needs work (`gap` or `once`) within maxCm of p; searched ring by ring outwards.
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
