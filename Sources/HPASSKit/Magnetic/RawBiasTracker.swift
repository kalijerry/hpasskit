import Foundation

/// Estimates the fixed "phone's own magnetic field" bias: raw magnetometer − iOS calibrated field, averaged per second, then the median.
///
/// iOS's calibrated field drifts with its own bias estimate (measured 3–4 µT within a minute, occasionally jumping).
/// Using "raw − this median" instead, the same place reads the same at different times. Map building (tools/magmap.py) uses the whole-session median;
/// live uses the median since start (at most the last `windowSeconds` seconds); both are the same quantity.
/// Not thread-safe.
public final class RawBiasTracker {
    public var windowSeconds = 180
    /// Ready only after at least this many seconds of data.
    public var minSeconds = 5

    private var currentSecond: Int64?
    private var acc = (0.0, 0.0, 0.0)
    private var n = 0
    private var perSecond: [(Double, Double, Double)] = []
    public private(set) var bias: (Double, Double, Double)?
    /// Total seconds of data collected (not limited by windowSeconds). Checked before saving a device bias
    public private(set) var secondsSeen = 0

    public init() {}

    /// A very large windowSeconds = whole-session median (same definition as cloud map building)
    public convenience init(windowSeconds: Int, minSeconds: Int = 5) {
        self.init()
        self.windowSeconds = windowSeconds
        self.minSeconds = minSeconds
    }

    public func reset() {
        currentSecond = nil
        acc = (0, 0, 0)
        n = 0
        perSecond = []
        bias = nil
        secondsSeen = 0
    }

    public var isReady: Bool { bias != nil }

    /// Feeds raw and calibrated readings from about the same moment.
    public func add(tMs: Int64, raw: (Double, Double, Double), calibrated: (Double, Double, Double)) {
        // A zero "calibrated" field (what the App writes as 0,0,0 / mag_acc = -1 when the live reference frame has no magnetometer and there is no device bias yet) is not a calibrated value:
        // "raw − calibrated" from it gives the mean field in the device frame, not the hard-iron bias
        guard IMUSample.calibratedFieldValid(calibrated) else { return }
        let sec = tMs / 1000
        if let c = currentSecond, c != sec, n > 0 {
            perSecond.append((acc.0 / Double(n), acc.1 / Double(n), acc.2 / Double(n)))
            secondsSeen += 1
            if perSecond.count > windowSeconds { perSecond.removeFirst(perSecond.count - windowSeconds) }
            acc = (0, 0, 0)
            n = 0
            if perSecond.count >= minSeconds {
                func med(_ k: KeyPath<(Double, Double, Double), Double>) -> Double {
                    let v = perSecond.map { $0[keyPath: k] }.sorted()
                    return v[v.count / 2]
                }
                bias = (med(\.0), med(\.1), med(\.2))
            }
        }
        currentSecond = sec
        acc.0 += raw.0 - calibrated.0
        acc.1 += raw.1 - calibrated.1
        acc.2 += raw.2 - calibrated.2
        n += 1
    }

    /// Raw reading minus bias; nil while not ready.
    public func corrected(_ raw: (Double, Double, Double)) -> (Double, Double, Double)? {
        guard let b = bias else { return nil }
        return (raw.0 - b.0, raw.1 - b.1, raw.2 - b.2)
    }
}
