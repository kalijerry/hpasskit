import Foundation

/// Immutable map used by the experimental sequence matcher. The survey builder
/// supplies a separate support bit for each patch. Four adjacent non-empty
/// nodes do not imply that the same surveys covered all four corners.
struct SegmentedVectorField {
    private let columns: Int
    private let rows: Int
    private let nodes: [SIMD3<Double>]
    private let supported: [Bool]

    /// Row-major values in µT and (rows - 1) × (columns - 1) patch flags.
    init?(columns: Int, rows: Int, nodes: [SIMD3<Double>], supported: [Bool]) {
        guard columns >= 2, rows >= 2, rows <= 1_000_000 / columns,
              nodes.count == rows * columns, supported.count == (rows - 1) * (columns - 1),
              nodes.allSatisfy({ $0.x.isFinite && $0.y.isFinite && $0.z.isFinite }) else { return nil }
        self.columns = columns
        self.rows = rows
        self.nodes = nodes
        self.supported = supported
    }

    func matches(widthCm: Double, heightCm: Double) -> Bool {
        ceil(widthCm / 12.5) == Double(columns) && ceil(heightCm / 12.5) == Double(rows)
    }

    /// Match the cell-centred lattice of vector_continuous_field.py.
    /// Do not clamp to the nearest covered point or extrapolate at a wall.
    func sample(_ position: Point2) -> SIMD3<Double>? {
        let x = position.x / 12.5 - 0.5
        let y = position.y / 12.5 - 0.5
        guard x >= 0, y >= 0, x < Double(columns - 1), y < Double(rows - 1) else { return nil }
        let i = Int(x), j = Int(y)
        guard supported[j * (columns - 1) + i] else { return nil }
        let u = x - Double(i), v = y - Double(j)
        let a = j * columns + i
        let b = a + columns
        let top = nodes[a] * (1 - u) + nodes[a + 1] * u
        let bottom = nodes[b] * (1 - u) + nodes[b + 1] * u
        return top * (1 - v) + bottom * v
    }
}
