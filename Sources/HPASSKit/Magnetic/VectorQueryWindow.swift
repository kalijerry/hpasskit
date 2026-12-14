import Foundation

/// Keeps causal PDR and magnetic associations for a recent spatial query.
struct VectorQueryWindow {
    enum Reason: String {
        case invalidSampleAge = "invalid_sample_age"
        case noPDR = "no_pdr"
        case imuGap = "imu_gap"
        case pdrGap = "pdr_gap"
        case shortPDR = "short_pdr"
        case missingEndpointMagnetic = "missing_endpoint_magnetic"
        case missingMagnetic = "missing_magnetic"
    }

    struct Query {
        let samples: [SegmentedVectorMatcher.Sample]
        let coverage: Double
        let distanceCm: Double
        let reason: Reason?
    }

    private struct Step {
        let tMs: Int64
        let position: Point2
        let latest: LocalVectorSample?
    }

    private static let maxAgeMs: Int64 = 60_000
    private static let maxSteps = 4_096
    private static let maxPDRGapMs: Int64 = 2_000
    private static let minSpacingCm = 50.0
    private static let maxDistanceCm = 1_100.0
    private static let maxPoints = SegmentedVectorMatcher.maxSamples
    private static let minPoints = 5
    private static let minDistanceCm = 200.0
    private static let minCoverage = 0.8

    private var steps: [Step] = []
    private var firstIndex = 0
    private var precedingTime: Int64? = nil

    @discardableResult
    mutating func append(tMs: Int64, position: Point2, latest: LocalVectorSample?) -> Bool {
        guard position.x.isFinite, position.y.isFinite else { return false }
        if let last = steps.last, tMs <= last.tMs { return false }
        if let latest {
            guard latest.tMs <= tMs, latest.segment >= 0,
                  latest.field.x.isFinite, latest.field.y.isFinite, latest.field.z.isFinite else { return false }
        }

        steps.append(Step(tMs: tMs, position: position, latest: latest))
        while steps.count - firstIndex > Self.maxSteps ||
                !Self.isWithin(tMs, of: steps[firstIndex].tMs, limit: Self.maxAgeMs) {
            precedingTime = steps[firstIndex].tMs
            firstIndex += 1
        }
        // Advance the logical head on each eviction and move the retained entries in batches.
        if firstIndex >= 256, firstIndex >= steps.count / 2 {
            steps.removeFirst(firstIndex)
            firstIndex = 0
        }
        return true
    }

    func query(maxSampleAgeMs: Int64 = 450) -> Query {
        guard maxSampleAgeMs > 0 else {
            return Query(samples: [], coverage: 0, distanceCm: 0, reason: .invalidSampleAge)
        }
        guard let endpoint = steps.last else {
            return Query(samples: [], coverage: 0, distanceCm: 0, reason: .noPDR)
        }

        let endIndex = steps.count - 1
        var kept = [endIndex]
        var walked = 0.0
        var pdrGap = false
        var cursor = endIndex
        while cursor > firstIndex {
            let i = cursor - 1
            let earlier = steps[i]
            let later = steps[cursor]
            guard Self.isWithin(later.tMs, of: earlier.tMs, limit: Self.maxPDRGapMs) else {
                pdrGap = true
                break
            }
            walked += earlier.position.distance(to: later.position)
            guard walked <= Self.maxDistanceCm else { break }
            if let last = kept.last, earlier.position.distance(to: steps[last].position) >= Self.minSpacingCm {
                kept.append(i)
            }
            cursor = i
            if kept.count == Self.maxPoints { break }
        }
        if cursor == firstIndex, let precedingTime,
           !Self.isWithin(steps[firstIndex].tMs, of: precedingTime, limit: Self.maxPDRGapMs) {
            pdrGap = true
        }

        // Measure all raw motion between the oldest selected point and the endpoint.
        let startIndex = kept.last ?? endIndex
        var distance = 0.0
        for i in startIndex..<endIndex {
            distance += steps[i].position.distance(to: steps[i + 1].position)
        }

        var lastUsedTime: Int64?
        var firstSegment: Int?
        var hasIMUGap = false
        var validCount = 0
        var samples: [SegmentedVectorMatcher.Sample] = []
        samples.reserveCapacity(kept.count)
        for i in kept.reversed() {
            let step = steps[i]
            var field: SIMD3<Double>?
            if let sample = step.latest, lastUsedTime.map({ sample.tMs > $0 }) ?? true,
               Self.isWithin(step.tMs, of: sample.tMs, limit: maxSampleAgeMs) {
                field = sample.field
                lastUsedTime = sample.tMs
                if let firstSegment {
                    hasIMUGap = hasIMUGap || sample.segment != firstSegment
                } else {
                    firstSegment = sample.segment
                }
                validCount += 1
            }
            samples.append(.init(position: step.position - endpoint.position, field: field))
        }

        let coverage = Double(validCount) / Double(samples.count)
        let reason: Reason?
        if hasIMUGap {
            reason = .imuGap
        } else if samples.count < Self.minPoints || distance < Self.minDistanceCm {
            reason = pdrGap ? .pdrGap : .shortPDR
        } else if samples.last?.field == nil {
            reason = .missingEndpointMagnetic
        } else if validCount < Self.minPoints || coverage < Self.minCoverage {
            reason = .missingMagnetic
        } else {
            reason = nil
        }
        return Query(samples: samples, coverage: coverage, distanceCm: distance, reason: reason)
    }

    private static func isWithin(_ newer: Int64, of older: Int64, limit: Int64) -> Bool {
        let age = newer.subtractingReportingOverflow(older)
        return !age.overflow && age.partialValue >= 0 && age.partialValue <= limit
    }
}
