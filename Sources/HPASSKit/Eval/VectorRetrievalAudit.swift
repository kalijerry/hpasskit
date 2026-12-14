import Foundation

package enum VectorRetrievalAudit {
    private enum Failure: Error {
        case invalidWindow
    }

    private static let maxInputBytes = 64 * 1_024 * 1_024
    private static let maxTicks = 60_001
    private static let maxCoordinate = 10_000_000.0
    private static let maxComponent = 1e140

    private struct Window: Decodable {
        let width: Double
        let height: Double
        let surveys: [[[Double]]]
        let review: VectorReviewMap?
        let bridgeMagneticGap: Bool?
        let trackForecasts: Bool?
        let stabilizeBias: Bool?
        let association: SystemMap?
        let ticks: [Tick]
    }

    private struct SystemMap: Decodable {
        let surveys: [[[Double]]]
        let review: VectorReviewMap
    }

    private struct Tick: Decodable {
        let t: Int64
        let p: [Double]
        let count: Int
        let imu: [Sensor]
    }

    private struct Sensor: Decodable {
        let t: Int64
        let up: [Double]
        let gyro: [Double]
        let mag: [Double]?
        let raw: [Double]?
        let rawMs: Int64?
        let paired: Bool

        private enum CodingKeys: String, CodingKey {
            case t, up, gyro, mag, raw, rawMs
        }

        init(from decoder: Decoder) throws {
            let row = try decoder.container(keyedBy: CodingKeys.self)
            t = try row.decode(Int64.self, forKey: .t)
            up = try row.decode([Double].self, forKey: .up)
            gyro = try row.decode([Double].self, forKey: .gyro)
            guard row.contains(.mag) else { throw Failure.invalidWindow }
            mag = try row.decodeIfPresent([Double].self, forKey: .mag)
            paired = row.contains(.raw)
            guard paired == row.contains(.rawMs) else { throw Failure.invalidWindow }
            raw = try row.decodeIfPresent([Double].self, forKey: .raw)
            rawMs = try row.decodeIfPresent(Int64.self, forKey: .rawMs)
            guard (raw == nil) == (rawMs == nil) else { throw Failure.invalidWindow }
        }

        func sample(using estimator: inout VectorBiasStream?) throws -> IMUSample {
            let limit = VectorRetrievalAudit.maxComponent
            guard VectorRetrievalAudit.valid(up, length: 3, limit: limit),
                  VectorRetrievalAudit.valid(gyro, length: 3, limit: limit) else {
                throw Failure.invalidWindow
            }
            let gravity = hypot(hypot(up[0], up[1]), up[2])
            guard gravity > 5, gravity < 15 else { throw Failure.invalidWindow }
            guard paired == (estimator != nil) else { throw Failure.invalidWindow }
            func triple(_ values: [Double]?) throws -> SIMD3<Double>? {
                guard let values else { return nil }
                guard VectorRetrievalAudit.valid(values, length: 3, limit: limit) else {
                    throw Failure.invalidWindow
                }
                return SIMD3(values[0], values[1], values[2])
            }
            let calibrated = try triple(mag)
            let field: SIMD3<Double>
            if paired {
                field = try estimator?.update(tMs: t, calibrated: calibrated, rawMs: rawMs,
                                              raw: triple(raw)) ?? .zero
            } else {
                field = calibrated ?? .zero
            }
            return IMUSample(tMs: t, ax: 0, ay: 0, az: 0, gx: gyro[0], gy: gyro[1], gz: gyro[2],
                             mx: field[0], my: field[1], mz: field[2], gravity: (up[0], up[1], up[2]))
        }

        // The corrected sample already passed the timestamp, vector and IMU checks.
        // Keep even rows without a magnetic value so both gyro frames evolve together.
        func original(from checked: IMUSample) -> IMUSample {
            var original = checked
            original.mx = mag?[0] ?? 0
            original.my = mag?[1] ?? 0
            original.mz = mag?[2] ?? 0
            return original
        }
    }

    private struct BiasReport<T: Encodable>: Encodable {
        let stabilized = true
        let acceptedPairs: Int
        let corrected: Int
        let result: T
    }

    private struct Output: Encodable {
        let reason: String
        let xy: [[Double]]
        let vectors: [[Double]?]
        let coarse: [[Double]]
        let fresh: Bool

        init(_ tick: VectorSequenceStream.Tick, index: VectorSequenceIndex) {
            reason = tick.query.reason?.rawValue ?? ""
            xy = tick.query.samples.map { [$0.position.x, $0.position.y] }
            vectors = tick.query.samples.map { sample in sample.field.map { [$0.x, $0.y, $0.z] } }
            coarse = index.search(query: tick.query).candidates.map { candidate in
                let pose = candidate.pose
                return [pose.endpoint.x, pose.endpoint.y, pose.yawDeg, pose.scale,
                        candidate.scoreUT, candidate.coverage]
            }
            fresh = tick.hasFreshEndpoint
        }
    }

    package static func run(forward: Bool = false) throws {
        do {
            var input = Data()
            while let chunk = try FileHandle.standardInput.read(upToCount: min(65_536, maxInputBytes + 1 - input.count)),
                  !chunk.isEmpty {
                input.append(chunk)
                guard input.count <= maxInputBytes else { throw Failure.invalidWindow }
            }
            try FileHandle.standardOutput.write(contentsOf: evaluate(input, forward: forward))
        } catch {
            throw Failure.invalidWindow
        }
    }

    private static func makeIndex(_ rows: [[[Double]]], in window: Window) throws -> VectorSequenceIndex {
        guard rows.count <= 2_048 else { throw Failure.invalidWindow }
        var remaining = 1_000_000
        let surveys = try rows.map { session in
            guard session.count <= remaining else { throw Failure.invalidWindow }
            remaining -= session.count
            return try session.map { row in
                guard row.count == 5 else { throw Failure.invalidWindow }
                return VectorSequenceIndex.Observation(position: Point2(row[0], row[1]),
                                                       field: SIMD3(row[2], row[3], row[4]))
            }
        }
        guard let index = VectorSequenceIndex(widthCm: window.width, heightCm: window.height, sessions: surveys) else {
            throw Failure.invalidWindow
        }
        return index
    }

    static func evaluate(_ input: Data, forward: Bool = false) throws -> Data {
        do {
            guard !input.isEmpty, input.count <= maxInputBytes else { throw Failure.invalidWindow }
            let window = try JSONDecoder().decode(Window.self, from: input)
            guard !window.ticks.isEmpty, window.ticks.count <= maxTicks, var stream = VectorSequenceStream() else {
                throw Failure.invalidWindow
            }
            let index = try makeIndex(window.surveys, in: window)
            guard forward == (window.review != nil), forward == (window.bridgeMagneticGap != nil),
                  forward || window.trackForecasts == nil else { throw Failure.invalidWindow }
            var review = try window.review.map { spec in
                let (map, field) = try spec.make(widthCm: window.width, heightCm: window.height)
                return VectorForwardReplay(map: map, field: field, bridgeMagneticGap: window.bridgeMagneticGap == true,
                                           trackForecasts: window.trackForecasts == true)
            }
            var estimator: VectorBiasStream? = window.stabilizeBias == true ? VectorBiasStream() : nil
            var paired = try window.association.map { system in
                guard forward, estimator != nil, window.trackForecasts == true,
                      let corrected = window.review, system.review.hasSameGeometry(as: corrected),
                      system.surveys.count == window.surveys.count,
                      let other = VectorSequenceStream() else { throw Failure.invalidWindow }
                let (map, field) = try system.review.make(widthCm: window.width, heightCm: window.height)
                return VectorAssociationReplay(map: map, index: try makeIndex(system.surveys, in: window),
                                               stream: other, field: field,
                                               bridgeMagneticGap: window.bridgeMagneticGap == true)
            }
            var output: [Output] = []
            for tick in window.ticks {
                guard valid(tick.p, length: 2, limit: maxCoordinate), tick.count >= 0,
                      tick.imu.count <= 60_001 else { throw Failure.invalidWindow }
                let imu = try tick.imu.map { try $0.sample(using: &estimator) }
                guard let result = stream.update(tMs: tick.t, position: Point2(tick.p[0], tick.p[1]),
                                                 stepCount: tick.count, imu: imu) else {
                    throw Failure.invalidWindow
                }
                if let lane = review?.update(result, count: tick.count, index: index) {
                    if paired != nil {
                        let original = zip(tick.imu, imu).map { $0.original(from: $1) }
                        try paired?.update(corrected: lane, count: tick.count, imu: original)
                    }
                } else {
                    output.append(Output(result, index: index))
                }
            }
            func encode<T: Encodable>(_ result: T) throws -> Data {
                if let estimator {
                    return try JSONEncoder().encode(BiasReport(acceptedPairs: estimator.acceptedPairs,
                                                               corrected: estimator.corrected, result: result))
                }
                return try JSONEncoder().encode(result)
            }
            if let review {
                if let paired { return try encode(paired.report(corrected: review.report)) }
                return try encode(review.report)
            }
            return try encode(output)
        } catch {
            throw Failure.invalidWindow
        }
    }

    private static func valid(_ values: [Double], length: Int, limit: Double) -> Bool {
        values.count == length && values.allSatisfy { abs($0) <= limit }
    }
}
