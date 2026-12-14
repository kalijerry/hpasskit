import Foundation

/// Retain a local posterior briefly when recent motion and the global path agree.
/// This policy cannot seed a posterior or feed a displayed position back into it.
struct VectorTrackConfidence {
    private struct Check {
        let time: Int64
        let arc: Double
        let count: Int
        let verdict: Int
    }

    private let allows: (Point2, Point2) -> Bool
    private var lastFrame: (time: Int64, segment: Int)?
    private var previous: Point2?
    private var arc = 0.0
    private var checks: [Check] = []
    private var agreement: [Bool] = []
    private var grant: Check?
    private var contradictions = 0
    private var lastReported: (time: Int64, point: Point2)?

    init(allows: @escaping (Point2, Point2) -> Bool) {
        self.allows = allows
    }

    private static func within(_ time: Int64, of start: Int64, limit: Int64) -> Bool {
        let age = time.subtractingReportingOverflow(start)
        return !age.overflow && age.partialValue >= 0 && age.partialValue <= limit
    }

    private mutating func observe(_ time: Int64, count: Int, verdict: Int) {
        while let first = checks.first,
              !Self.within(time, of: first.time, limit: 6_000) || arc - first.arc > 480 {
            checks.removeFirst()
        }
        if verdict > 0 {
            contradictions = 0
        } else if verdict < 0 {
            contradictions = min(2, contradictions + 1)
        }
        let slot = Check(time: time, arc: arc, count: count, verdict: verdict)
        if checks.last.map({ arc - $0.arc >= 25 }) ?? true {
            if checks.count == 12 { checks.removeFirst() }
            checks.append(slot)
        }
        // A fresh win between slots may renew existing proof after a new step.
        guard verdict > 0 else { return }
        if let grant, arc - grant.arc < 25 || count <= grant.count { return }
        let wins = checks.filter { $0.verdict > 0 }
        let losses = checks.filter { $0.verdict < 0 }.count
        if let first = wins.first, let last = wins.last, wins.count >= 3, wins.count > losses,
           last.arc - first.arc >= 70, last.count > first.count {
            grant = slot
        }
    }

    private func canExtend(_ time: Int64, gap: Double, update: VectorPosteriorTracker.Transition) -> Bool {
        guard let grant, agreement.last == true else { return false }
        let error = update.errorUT ?? 0
        let brief = Self.within(time, of: grant.time, limit: 2_000) && arc - grant.arc <= 200
            && update.sigma <= 80 && error <= 6
        let consistent = Self.within(time, of: grant.time, limit: 3_000) && arc - grant.arc <= 300
            && gap <= 120 && agreement.filter { $0 }.count >= 4
            && update.sigma < 100 && update.biasNorm < 8 && update.innovation <= 75 && error <= 8
        return brief || consistent
    }

    /// Call after each tracker update, including resets. The leader is the
    /// first candidate in the same ordered pool passed to the posterior.
    mutating func update(tMs: Int64, position: Point2, count: Int, anchor: Point2?, leader: Point2?,
                         local: Point2?, checked: Point2?, transition: VectorPosteriorTracker.Transition?,
                         segment: Int = 0) -> Point2? {
        if let lastFrame, tMs < lastFrame.time || segment != lastFrame.segment {
            lastReported = nil
            previous = nil
        }
        lastFrame = (tMs, segment)
        var result = checked
        if let update = transition, let previous {
            arc += position.distance(to: previous)
            let gap = leader.map { $0.distance(to: update.point) } ?? .infinity
            if agreement.count == 5 { agreement.removeFirst() }
            agreement.append(gap <= 145 && leader.map { allows($0, update.point) } == true)
            observe(tMs, count: count, verdict: update.verdict)
            if update.supported, let local, local == update.point {
                if canExtend(tMs, gap: gap, update: update) {
                    // Do not replace an existing fix by a metre or more after
                    // two contrary forecasts until there is a fresh win.
                    if contradictions < 2 || (checked?.distance(to: local) ?? 0) < 100 {
                        result = local
                    }
                } else if gap > 220 && (update.sigma > 65 || update.biasNorm > 8 ||
                                       (update.errorUT ?? .infinity) > 6) {
                    result = anchor
                }
            }
        } else {
            arc = 0
            agreement.removeAll(keepingCapacity: true)
            checks.removeAll(keepingCapacity: true)
            grant = nil
            contradictions = 0
        }
        previous = position
        guard let result else { return nil }
        if let last = lastReported, Self.within(tMs, of: last.time, limit: 500),
           last.point.distance(to: result) > 300 || !allows(last.point, result) { return nil }
        lastReported = (tMs, result)
        return result
    }
}
