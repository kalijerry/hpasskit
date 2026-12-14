import Foundation

/// Ray casting against shelf rectangles in the venue map: from a position along a direction, how far until a shelf is hit.
///
/// Used to predict how far LiDAR / the depth camera should see shelves on the left and right of an aisle, and compare with measurements,
/// giving a strong observation of "where across the aisle we are". Shelves come from `StoreMap.shelves` (centre + rotation,
/// with the top-left anchor already converted by `StoreDataLoader`).
/// Not thread-safe to build; read-only after construction and can be queried from several threads at once.
public final class ShelfRaycaster {
    private struct Box {
        var cx, cy, hw, hh, c, s: Double       // u = (c, s) along width, v = (−s, c) along height
    }

    private let boxes: [Box]
    private let cell: Double
    private let cols: Int, rows: Int
    private let grid: [[Int32]]

    /// - Parameter excludingCodePrefixes: shelves whose code starts with these prefixes are left out (e.g. virtual shelves that are not physical).
    public init(shelves: [ShelfRect], widthCm: Double, heightCm: Double,
                excludingCodePrefixes: [String] = [], cellCm: Double = 200) {
        cell = cellCm
        cols = max(Int((widthCm / cellCm).rounded(.up)), 1)
        rows = max(Int((heightCm / cellCm).rounded(.up)), 1)
        var bx: [Box] = []
        var g = [[Int32]](repeating: [], count: cols * rows)
        for s in shelves where !excludingCodePrefixes.contains(where: { s.code.hasPrefix($0) }) {
            let r = s.rotation * Double.pi / 180
            let b = Box(cx: s.x, cy: s.y, hw: s.width / 2, hh: s.height / 2, c: cos(r), s: sin(r))
            let ex = abs(b.c) * b.hw + abs(b.s) * b.hh, ey = abs(b.s) * b.hw + abs(b.c) * b.hh
            let i0 = max(Int((b.cx - ex) / cellCm), 0), i1 = min(Int((b.cx + ex) / cellCm), cols - 1)
            let j0 = max(Int((b.cy - ey) / cellCm), 0), j1 = min(Int((b.cy + ey) / cellCm), rows - 1)
            guard i0 <= i1, j0 <= j1 else { continue }
            let idx = Int32(bx.count)
            bx.append(b)
            for j in j0...j1 { for i in i0...i1 { g[j * cols + i].append(idx) } }
        }
        boxes = bx
        grid = g
    }

    public var shelfCount: Int { boxes.count }

    /// Distance (cm) from p along `angleRad` (map frame, 0 = +y, dx = sin, dy = cos) to the nearest shelf.
    /// Returns nil with no hit within `maxCm`; 0 when the start is inside a shelf.
    public func distance(from p: Point2, angleRad: Double, maxCm: Double) -> Double? {
        let dx = sin(angleRad), dy = cos(angleRad)
        var best: Double?
        var seen = Set<Int32>()
        let step = cell / 2
        var t = 0.0
        while t <= maxCm + step {
            let x = p.x + dx * t, y = p.y + dy * t
            if x >= 0, y >= 0 {
                let i = Int(x / cell), j = Int(y / cell)
                if i < cols, j < rows {
                    for idx in grid[j * cols + i] where seen.insert(idx).inserted {
                        if let h = hit(boxes[Int(idx)], p, dx, dy), h <= maxCm, h < (best ?? .infinity) { best = h }
                    }
                }
            }
            if let b = best, b <= t { break }          // already found a hit closer than the current sample; later cells cannot be closer
            t += step
        }
        return best
    }

    /// Nearest shelf distance on the left and right when walking facing `headingRad`.
    /// Map y points down and increasing θ turns left, so the left-hand direction is θ + 90°.
    public func lateral(from p: Point2, headingRad: Double, maxCm: Double = 500) -> (left: Double?, right: Double?) {
        (distance(from: p, angleRad: headingRad + Double.pi / 2, maxCm: maxCm),
         distance(from: p, angleRad: headingRad - Double.pi / 2, maxCm: maxCm))
    }

    private func hit(_ b: Box, _ p: Point2, _ dx: Double, _ dy: Double) -> Double? {
        let ox = p.x - b.cx, oy = p.y - b.cy
        let lox = ox * b.c + oy * b.s, loy = -ox * b.s + oy * b.c
        let ldx = dx * b.c + dy * b.s, ldy = -dx * b.s + dy * b.c
        var tmin = -Double.infinity, tmax = Double.infinity
        for (o, d, h) in [(lox, ldx, b.hw), (loy, ldy, b.hh)] {
            if abs(d) < 1e-12 {
                if abs(o) > h { return nil }
            } else {
                var t1 = (-h - o) / d, t2 = (h - o) / d
                if t1 > t2 { swap(&t1, &t2) }
                tmin = max(tmin, t1)
                tmax = min(tmax, t2)
                if tmin > tmax { return nil }
            }
        }
        if tmax < 0 { return nil }
        return max(tmin, 0)
    }
}

/// One lateral distance observation: shelf distances on the left and right measured by the depth camera.
public struct LateralObservation {
    public var leftCm: Double?
    public var rightCm: Double?
    /// Direction of travel when measuring (map frame, 0 = +y).
    public var headingRad: Double

    public init(leftCm: Double?, rightCm: Double?, headingRad: Double) {
        self.leftCm = leftCm
        self.rightCm = rightCm
        self.headingRad = headingRad
    }
}
