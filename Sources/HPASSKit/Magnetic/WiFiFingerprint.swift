import Foundation

/// One Wi-Fi reading (a row of wifi.csv, format in docs/data-format.md): scan report time, AP BSSID, signal strength (dBm), frequency (MHz).
/// Only Android can scan Wi-Fi (third-party iOS apps cannot); positioning uses it only when evaluation passes `--wifi`.
public struct WiFiSample: Equatable {
    public var tMs: Int64
    public var bssid: String
    public var rssi: Double
    public var freqMHz: Int
    public init(tMs: Int64, bssid: String, rssi: Double, freqMHz: Int = 0) {
        self.tMs = tMs; self.bssid = bssid; self.rssi = rssi; self.freqMHz = freqMHz
    }
}

/// One Wi-Fi scan: all APs with the same report time.
public struct WiFiScan: Equatable {
    public var tMs: Int64
    /// BSSID → dBm (an AP appearing more than once in a scan keeps the strongest)
    public var rssi: [String: Double]
    public init(tMs: Int64, rssi: [String: Double]) { self.tMs = tMs; self.rssi = rssi }

    /// Readings grouped into scans by report time, sorted by time
    public static func group(_ samples: [WiFiSample]) -> [WiFiScan] {
        var by: [Int64: [String: Double]] = [:]
        for s in samples { by[s.tMs, default: [:]][s.bssid] = max(by[s.tMs]?[s.bssid] ?? -.infinity, s.rssi) }
        return by.keys.sorted().map { WiFiScan(tMs: $0, rssi: by[$0]!) }
    }
}

extension SurveySessionLoader {
    /// Reads a session's wifi.csv (t_ms,bssid,rssi,freq). Returns empty when the file is missing; bad rows are skipped.
    public static func loadWiFi(_ dir: URL) -> [WiFiSample] {
        guard let text = try? String(contentsOf: dir.appendingPathComponent("wifi.csv"), encoding: .utf8) else { return [] }
        var out: [WiFiSample] = []
        for line in text.split(whereSeparator: \.isNewline).dropFirst() {
            let r = line.split(separator: ",", omittingEmptySubsequences: false)
            guard r.count >= 3, let t = Int64(r[0].trimmingCharacters(in: .whitespaces)), !r[1].isEmpty,
                  let rssi = Double(r[2].trimmingCharacters(in: .whitespaces)) else { continue }
            let f = r.count >= 4 ? Int(r[3].trimmingCharacters(in: .whitespaces)) ?? 0 : 0
            out.append(WiFiSample(tMs: t, bssid: r[1].trimmingCharacters(in: .whitespaces).lowercased(), rssi: rssi, freqMHz: f))
        }
        return out
    }
}

/// Wi-Fi fingerprints: each scan in a mapping session is stored with the position at scan time (interpolated on the aligned track, like Bluetooth fingerprints);
/// positioning uses kNN: compare signal strengths with each fingerprint (an AP not heard on either side counts as `missingDbm`) and take the k most similar, weighted by 1/(distance+1).
public struct WiFiFingerprintMap {
    public struct Entry {
        public var position: Point2
        /// (AP index, dBm), sorted by index
        var aps: [(Int, Double)]
    }
    public private(set) var entries: [Entry]
    /// BSSID → index
    private var index: [String: Int]
    /// Strength assumed for an AP not heard (dBm)
    public var missingDbm: Double = -100
    /// Scans with fewer APs than this are not positioned (nor collected when mapping)
    public var minAPs: Int = 3

    init(entries: [Entry], index: [String: Int]) { self.entries = entries; self.index = index }

    public var isEmpty: Bool { entries.isEmpty }

    /// Distance between two scans: RMS signal difference (dB) over the union of APs heard on either side.
    /// `extra` = APs heard only by a and never heard by any fingerprint (sum of squares, count); same for every fingerprint but still part of the union.
    static func distance(_ a: [(Int, Double)], _ b: [(Int, Double)], missing: Double,
                         extra: (sum: Double, n: Int) = (0, 0)) -> Double {
        var i = 0, j = 0, n = extra.n, s = extra.sum
        while i < a.count || j < b.count {
            let d: Double
            if j >= b.count || (i < a.count && a[i].0 < b[j].0) { d = a[i].1 - missing; i += 1 }
            else if i >= a.count || b[j].0 < a[i].0 { d = b[j].1 - missing; j += 1 }
            else { d = a[i].1 - b[j].1; i += 1; j += 1 }
            s += d * d; n += 1
        }
        return n > 0 ? (s / Double(n)).squareRoot() : .infinity
    }

    /// kNN positioning. Returns the weighted position and the RMS distance of the k neighbours from it (cm, a rough uncertainty); nil when there are too few APs or none is known.
    public func locate(_ scan: WiFiScan, k: Int = 5) -> (position: Point2, spreadCm: Double)? {
        guard scan.rssi.count >= minAPs, !entries.isEmpty else { return nil }
        // APs never heard while mapping: the difference to every fingerprint is (rssi − missing); compute it once
        var obs: [(Int, Double)] = [], extra = (sum: 0.0, n: 0)
        for (b, r) in scan.rssi {
            if let k = index[b] { obs.append((k, r)) } else { extra.sum += (r - missingDbm) * (r - missingDbm); extra.n += 1 }
        }
        guard !obs.isEmpty else { return nil }
        obs.sort { $0.0 < $1.0 }
        let kk = max(1, min(k, entries.count))
        var best: [(d: Double, i: Int)] = []
        best.reserveCapacity(kk + 1)
        for (i, e) in entries.enumerated() {
            let d = Self.distance(obs, e.aps, missing: missingDbm, extra: extra)
            if best.count < kk || d < best[best.count - 1].d {
                let at = best.firstIndex { d < $0.d } ?? best.count
                best.insert((d, i), at: at)
                if best.count > kk { best.removeLast() }
            }
        }
        var w = 0.0, x = 0.0, y = 0.0
        for b in best { let wi = 1 / (b.d + 1); w += wi; x += wi * entries[b.i].position.x; y += wi * entries[b.i].position.y }
        let p = Point2(x / w, y / w)
        var v = 0.0
        for b in best { let q = entries[b.i].position; v += (q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y) }
        return (p, (v / Double(best.count)).squareRoot())
    }
}

/// Accumulates Wi-Fi fingerprints from mapping sessions. Positions are interpolated in time on the aligned track, like Bluetooth fingerprints (BLEFingerprintBuilder).
public final class WiFiFingerprintBuilder {
    private var entries: [WiFiFingerprintMap.Entry] = []
    private var index: [String: Int] = [:]
    public var minAPs = 3
    /// Scans further than this (ms) from the nearest track point are dropped
    public var maxGapMs: Int64 = 500

    public init() {}

    @discardableResult
    public func add(position p: Point2, scan: WiFiScan) -> Bool {
        guard scan.rssi.count >= minAPs else { return false }
        var aps: [(Int, Double)] = []
        for (b, r) in scan.rssi {
            let id: Int
            if let k = index[b] { id = k } else { id = index.count; index[b] = id }
            aps.append((id, r))
        }
        entries.append(.init(position: p, aps: aps.sorted { $0.0 < $1.0 }))
        return true
    }

    /// One session: each scan is interpolated onto the track by time. Returns the number of scans collected.
    @discardableResult
    public func add(scans: [WiFiScan], track: [(tMs: Int64, p: Point2)]) -> Int {
        guard track.count >= 2 else { return 0 }
        let times = track.map(\.tMs)
        var used = 0
        for s in scans {
            var lo = 0, hi = times.count - 1
            guard s.tMs >= times[lo] - maxGapMs, s.tMs <= times[hi] + maxGapMs else { continue }
            while hi - lo > 1 { let m = (lo + hi) / 2; if times[m] <= s.tMs { lo = m } else { hi = m } }
            let a = track[lo], b = track[hi]
            guard min(abs(s.tMs - a.tMs), abs(s.tMs - b.tMs)) <= maxGapMs else { continue }
            let f = b.tMs > a.tMs ? min(max(Double(s.tMs - a.tMs) / Double(b.tMs - a.tMs), 0), 1) : 0
            if add(position: Point2(a.p.x + (b.p.x - a.p.x) * f, a.p.y + (b.p.y - a.p.y) * f), scan: s) { used += 1 }
        }
        return used
    }

    public var count: Int { entries.count }

    public func build() -> WiFiFingerprintMap {
        var m = WiFiFingerprintMap(entries: entries, index: index)
        m.minAPs = minAPs
        return m
    }
}
