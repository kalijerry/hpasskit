import Foundation

/// Manually set points (`markPoints` in the map JSON), in cm.
public struct MarkPoint: Hashable {
    public var id: String
    public var x: Double
    public var y: Double

    public init(id: String, x: Double, y: Double) {
        self.id = id
        self.x = x
        self.y = y
    }

    public var position: Point2 { Point2(x, y) }
}

/// Gridded geomagnetic map: each cell stores the mean and standard deviation of three features. Same coordinates as the venue map (cm, y down).
///
/// Stored in the map JSON under the root's `magField`, produced by the offline map builder:
/// `{ "cellCm": 50, "cols": 20, "rows": 20, "cells": [[|B|,Bz,Bh] | null, …], "sigma": [[…] | null, …] }`
/// Arrays are row-major, index = row * cols + col.
public struct MagneticFieldMap {
    public let widthCm: Double
    public let heightCm: Double
    public let cellCm: Double
    public let cols: Int
    public let rows: Int
    let cells: [MagneticFeature?]
    let sigmas: [MagneticFeature?]
    /// Map calibration of the tracking likelihood (`TrackingCalibration`, measured at build time by cross-validation over survey sessions): the temperature
    /// to divide the "each particle estimates its own offset" likelihood by on this map. nil = not calibrated (old map / too few sessions / no metre-level information); tracking uses the original likelihood.
    /// Stored in magField.trackingTemperature of the map JSON and in the map package metadata.
    public var trackingTemperature: Double?

    /// |B| quantile range of cells with data (lo, hi in 0–1). nil with fewer than 20 cells. The app uses it to check this phone's magnetometer bias (magnetic accessories / cases)
    public func totalPercentiles(_ lo: Double, _ hi: Double) -> ClosedRange<Double>? {
        let v = cells.compactMap { $0?.total }.sorted()
        guard v.count >= 20 else { return nil }
        func q(_ p: Double) -> Double { v[min(max(Int(Double(v.count - 1) * p + 0.5), 0), v.count - 1)] }
        let a = q(min(lo, hi)), b = q(max(lo, hi))
        return a...b
    }

    public init(widthCm: Double, heightCm: Double, cellCm: Double,
                cells: [MagneticFeature?], sigmas: [MagneticFeature?]) {
        precondition(cellCm > 0 && widthCm > 0 && heightCm > 0)
        self.widthCm = widthCm
        self.heightCm = heightCm
        self.cellCm = cellCm
        self.cols = Int((widthCm / cellCm).rounded(.up))
        self.rows = Int((heightCm / cellCm).rounded(.up))
        precondition(cells.count == cols * rows && sigmas.count == cols * rows,
                     "magField cell count does not match cols×rows")
        self.cells = cells
        self.sigmas = sigmas
    }

    /// Number of cells with data.
    public var coveredCells: Int { cells.reduce(0) { $0 + ($1 == nil ? 0 : 1) } }
    public var totalCells: Int { cols * rows }

    public func contains(_ p: Point2) -> Bool {
        p.x >= 0 && p.x <= widthCm && p.y >= 0 && p.y <= heightCm
    }

    /// Bilinear interpolation at p (cell centres are the sample points). Returns nil when the weight of valid surrounding cells is below 0.25.
    /// The map's 1 m contrast at p (µT): mean over directions of the RMS difference of the three components between this cell and the cells 1 m away in 8 directions (at least 2 directions with data).
    /// Measures "how much the reading changes when moving 1 m": smaller means flatter and less distinguishable by geomagnetism. nil without data.
    /// Cells at the edge of the data region have neighbours on one side only and look flatter (about 1.9 µT on the outermost ring of a uniform 4 µT/m gradient)
    public func localContrast(at p: Point2) -> Double? {
        guard p.x >= 0, p.y >= 0 else { return nil }
        let i = Int(p.x / cellCm), j = Int(p.y / cellCm)
        guard i < cols, j < rows, let f = cells[j * cols + i] else { return nil }
        let n = max(Int((100 / cellCm).rounded()), 1)
        var sum = 0.0, cnt = 0
        for (di, dj) in [(n, 0), (-n, 0), (0, n), (0, -n), (n, n), (-n, -n), (n, -n), (-n, n)] {
            let ii = i + di, jj = j + dj
            guard ii >= 0, jj >= 0, ii < cols, jj < rows, let g = cells[jj * cols + ii] else { continue }
            let l = (Double(di * di + dj * dj)).squareRoot() * cellCm / 100
            let d0 = g.total - f.total, d1 = g.vertical - f.vertical, d2 = g.horizontal - f.horizontal
            sum += ((d0 * d0 + d1 * d1 + d2 * d2) / 3).squareRoot() / max(l, 1)
            cnt += 1
        }
        return cnt >= 2 ? sum / Double(cnt) : nil
    }

    /// Flatness of the whole map: median of each cell's 1 m contrast (`localContrast`) and the share of cells with contrast < `flatThresholdUT`.
    /// Measured: office median 4.4 µT, 11% flat; test store A 1.2 µT, 84%; an earlier store 1.8 µT, 57%.
    /// On maps with a median contrast < 2 µT geomagnetism barely helps tracking (leave-one-out error unchanged with it off), and cold start needs ~20 m of walking. nil with fewer than 20 cells
    public static let flatThresholdUT: Double = 2
    public func flatness() -> (contrastMedianUT: Double, flatShare: Double, cells: Int)? {
        var cs: [Double] = []
        for j in 0..<rows {
            for i in 0..<cols where cells[j * cols + i] != nil {
                if let c = localContrast(at: Point2((Double(i) + 0.5) * cellCm, (Double(j) + 0.5) * cellCm)) { cs.append(c) }
            }
        }
        guard cs.count >= 20 else { return nil }
        cs.sort()
        let flat = Double(cs.filter { $0 < Self.flatThresholdUT }.count) / Double(cs.count)
        return (cs[cs.count / 2], flat, cs.count)
    }

    public func sample(at p: Point2) -> (mean: MagneticFeature, sigma: MagneticFeature)? {
        guard contains(p) else { return nil }
        let fx = p.x / cellCm - 0.5
        let fy = p.y / cellCm - 0.5
        let i0 = Int(fx.rounded(.down)), j0 = Int(fy.rounded(.down))
        let tx = fx - Double(i0), ty = fy - Double(j0)

        var wsum = 0.0
        var mean = MagneticFeature(total: 0, vertical: 0, horizontal: 0)
        var sig = MagneticFeature(total: 0, vertical: 0, horizontal: 0)
        for (di, wx) in [(0, 1 - tx), (1, tx)] {
            for (dj, wy) in [(0, 1 - ty), (1, ty)] {
                let w = wx * wy
                guard w > 0 else { continue }
                let i = min(max(i0 + di, 0), cols - 1)
                let j = min(max(j0 + dj, 0), rows - 1)
                let k = j * cols + i
                guard let m = cells[k], let s = sigmas[k] else { continue }
                mean = mean + m * w
                sig = sig + s * w
                wsum += w
            }
        }
        guard wsum >= 0.25 else { return nil }
        return (mean * (1 / wsum), sig * (1 / wsum))
    }
}

// MARK: - Parsing

extension StoreDataLoader {

    /// Read the geomagnetic field from map JSON. Returns nil without `magField`; throws when present but malformed.
    public static func loadMagneticField(_ data: Data) throws -> MagneticFieldMap? {
        guard let root = try unwrap(data) as? [String: Any] else {
            throw StoreDataError.unsupportedFormat("map root is not an object")
        }
        guard let mf = root["magField"] as? [String: Any] else { return nil }
        guard let w = num(root["width"]), let h = num(root["height"]), w > 0, h > 0 else {
            throw StoreDataError.unsupportedFormat("map lacks width / height")
        }
        guard let cell = num(mf["cellCm"]), cell > 0 else {
            throw StoreDataError.unsupportedFormat("magField lacks cellCm")
        }
        func feats(_ key: String) throws -> [MagneticFeature?] {
            guard let arr = mf[key] as? [Any] else {
                throw StoreDataError.unsupportedFormat("magField lacks the \(key) array")
            }
            return try arr.map { item -> MagneticFeature? in
                if item is NSNull { return nil }
                guard let v = item as? [Any], v.count == 3,
                      let a = num(v[0]), let b = num(v[1]), let c = num(v[2]) else {
                    throw StoreDataError.unsupportedFormat("elements of magField.\(key) must be [|B|, Bz, Bh] or null")
                }
                return MagneticFeature(total: a, vertical: b, horizontal: c)
            }
        }
        let cells = try feats("cells")
        let sigmas = try feats("sigma")
        let cols = Int((w / cell).rounded(.up)), rows = Int((h / cell).rounded(.up))
        guard cells.count == cols * rows, sigmas.count == cols * rows else {
            throw StoreDataError.unsupportedFormat("magField has \(cells.count) cells, expected \(cols)×\(rows)")
        }
        var field = MagneticFieldMap(widthCm: w, heightCm: h, cellCm: cell, cells: cells, sigmas: sigmas)
        field.trackingTemperature = num(mf["trackingTemperature"]).flatMap { $0.isFinite && $0 > 0 ? $0 : nil }
        return field
    }

    /// Source of the field in the map: `raw` (raw magnetometer minus the session median bias) or `calibrated` (iOS calibrated, old maps).
    public static func loadMagSource(_ data: Data) -> String {
        guard let root = try? unwrap(data) as? [String: Any] else { return "calibrated" }
        return root["magSource"] as? String ?? "calibrated"
    }

    /// Read manually set points (`markPoints`) from map JSON. Empty array when absent.
    public static func loadMarkPoints(_ data: Data) throws -> [MarkPoint] {
        guard let root = try unwrap(data) as? [String: Any] else {
            throw StoreDataError.unsupportedFormat("map root is not an object")
        }
        let list = root["markPoints"] as? [[String: Any]] ?? []
        return list.compactMap { e in
            guard let id = e["id"].map({ str($0) }), let x = num(e["x"]), let y = num(e["y"]) else { return nil }
            return MarkPoint(id: id, x: x, y: y)
        }
    }
}
