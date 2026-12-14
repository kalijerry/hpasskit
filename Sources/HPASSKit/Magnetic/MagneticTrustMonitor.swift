import Foundation

/// Decides whether the current magnetic reading can still be trusted, as a 0...1 trust value.
///
/// Three sources:
/// 1. iOS field accuracy (−1 uncalibrated, 0 low, 1 medium, 2 high);
/// 2. raw magnetometer minus calibrated field = the system's current hard-iron bias estimate. A sudden change within 1 second means the system recalibrated,
///    and readings over the next few seconds will not match the map (recorded before the recalibration);
/// 3. clearly implausible total strength.
///
/// Not thread-safe; like other HPASSKit objects, use it on one serial queue.
public final class MagneticTrustMonitor {
    public struct Config {
        /// A bias change above this (µT) within `windowMs` counts as a recalibration.
        public var jumpUT: Double = 2.0
        /// How long readings are fully distrusted after a recalibration; then trust recovers linearly.
        public var cooldownMs: Int64 = 3000
        public var rampMs: Int64 = 1500
        public var minNormUT: Double = 10
        public var maxNormUT: Double = 150
        /// Length of the two windows used to compare the bias; the windows are `gapMs` apart.
        public var windowMs: Int64 = 500
        public var gapMs: Int64 = 500
        public init() {}
    }

    public var config: Config
    public private(set) var jumpCount = 0
    public private(set) var lastJumpMs: Int64?

    private var history: [(t: Int64, b: (Double, Double, Double))] = []

    public init(config: Config = .init()) { self.config = config }

    public func reset() {
        history.removeAll()
        lastJumpMs = nil
        jumpCount = 0
    }

    /// - Parameters:
    ///   - calibrated: calibrated field (µT)
    ///   - raw: raw magnetometer reading from about the same moment; pass nil if unavailable and jump detection is skipped
    ///   - accuracy: iOS field accuracy (−1...2)
    public func update(tMs: Int64, calibrated: (Double, Double, Double),
                       raw: (Double, Double, Double)?, accuracy: Int) -> Double {
        let norm = (calibrated.0 * calibrated.0 + calibrated.1 * calibrated.1 + calibrated.2 * calibrated.2).squareRoot()
        guard norm.isFinite, norm >= config.minNormUT, norm <= config.maxNormUT else { return 0 }

        var trust: Double
        switch accuracy {
        case ..<0: trust = 0
        case 0: trust = 0.25
        case 1: trust = 0.6
        default: trust = 1
        }

        if let r = raw {
            history.append((tMs, (r.0 - calibrated.0, r.1 - calibrated.1, r.2 - calibrated.2)))
            let horizon = config.windowMs * 2 + config.gapMs
            history.removeAll { tMs - $0.t > horizon }
            if let jump = detectJump(now: tMs) {
                lastJumpMs = jump
                jumpCount += 1
                history.removeAll()                                   // start over so one jump does not alarm repeatedly
                history.append((tMs, (r.0 - calibrated.0, r.1 - calibrated.1, r.2 - calibrated.2)))
            }
        }
        if let j = lastJumpMs {
            let since = tMs - j
            if since < config.cooldownMs {
                trust = 0
            } else if since < config.cooldownMs + config.rampMs {
                trust *= Double(since - config.cooldownMs) / Double(config.rampMs)
            }
        }
        return trust
    }

    /// Compares the mean bias over the last windowMs with the mean of an earlier window.
    private func detectJump(now: Int64) -> Int64? {
        let recent = history.filter { now - $0.t <= config.windowMs }
        let older = history.filter {
            let age = now - $0.t
            return age >= config.windowMs + config.gapMs && age <= config.windowMs * 2 + config.gapMs
        }
        guard recent.count >= 5, older.count >= 5 else { return nil }
        func mean(_ a: [(t: Int64, b: (Double, Double, Double))]) -> (Double, Double, Double) {
            let n = Double(a.count)
            return (a.reduce(0) { $0 + $1.b.0 } / n, a.reduce(0) { $0 + $1.b.1 } / n, a.reduce(0) { $0 + $1.b.2 } / n)
        }
        let m1 = mean(recent), m0 = mean(older)
        let d = ((m1.0 - m0.0) * (m1.0 - m0.0) + (m1.1 - m0.1) * (m1.1 - m0.1) + (m1.2 - m0.2) * (m1.2 - m0.2)).squareRoot()
        return d > config.jumpUT ? now : nil
    }
}
