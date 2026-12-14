import XCTest
@testable import HPASSKit

final class VectorSequenceIndexTests: XCTestCase {
    private typealias Index = VectorSequenceIndex
    private typealias Sample = SegmentedVectorMatcher.Sample

    private var training: [Index.Observation] {
        let positions = [Point2(20, 20), Point2(20, 120), Point2(20, 220), Point2(20, 320),
                         Point2(120, 320), Point2(220, 320), Point2(320, 320),
                         Point2(320, 420), Point2(320, 520)]
        let fields: [SIMD3<Double>] = [SIMD3(11, 4, 42), SIMD3(12, -4, 39), SIMD3(18, 5, 42),
                                       SIMD3(1, 8, 41), SIMD3(-10, 7, 41), SIMD3(11, 13, 40),
                                       SIMD3(20, 5, 39), SIMD3(13, -5, 42), SIMD3(21, 2, 46)]
        return zip(positions, fields).map { Index.Observation(position: $0.0, field: $0.1) }
    }

    private func samples(_ rows: [Index.Observation]) -> [Sample] {
        rows.map { Sample(position: $0.position, field: $0.field) }
    }

    func testSurveyMeansBalanceRowsAndCentroidsAcrossSessions() throws {
        let survey = training
        let first = survey + Array(repeating: survey[0], count: 99)
        var second = survey
        second[0] = .init(position: Point2(60, 60), field: survey[0].field + SIMD3(6, 0, 0))
        second.append(.init(position: Point2(920, 20), field: survey[0].field))
        let index = try XCTUnwrap(Index(widthCm: 1_000, heightCm: 1_000, sessions: [first, second]))
        XCTAssertEqual(index.cellCount, survey.count)

        var balanced = survey
        balanced[0] = .init(position: Point2(40, 40), field: survey[0].field + SIMD3(3, 0, 0))
        let result = index.search(samples: samples(Array(balanced.reversed())))
        let winner = try XCTUnwrap(result.candidates.first)
        XCTAssertEqual(winner.pose.endpoint, Point2(40, 40))
        XCTAssertEqual(winner.scoreUT, 0, accuracy: 1e-12)
        XCTAssertEqual(winner.coverage, 1)
        XCTAssertEqual(result.seeds.first, winner.pose)
    }

    func testJointRotationAndStrideRecoverUniquePose() throws {
        let survey = training
        let rival = survey.map {
            Index.Observation(position: $0.position + Point2(1_200, 0), field: $0.field + SIMD3(0, 0, 15))
        }
        let all = survey + rival
        let index = try XCTUnwrap(Index(widthCm: 2_000, heightCm: 1_000, sessions: [all, all]))
        let endpoint = try XCTUnwrap(survey.last?.position)
        let query = survey.map { row in
            let relative = row.position - endpoint
            return Sample(position: Point2(relative.y / 1.15, -relative.x / 1.15),
                          field: SIMD3(row.field.y, -row.field.x, row.field.z))
        }
        let result = index.search(samples: query)
        let winner = try XCTUnwrap(result.candidates.first)
        XCTAssertEqual(result.status, .unique)
        XCTAssertEqual(winner.pose.endpoint, endpoint)
        XCTAssertEqual(winner.pose.yawDeg, 90)
        XCTAssertEqual(winner.pose.scale, 1.15)
        XCTAssertEqual(winner.scoreUT, 0, accuracy: 1e-12)
        XCTAssertEqual(winner.coverage, 1)
    }

    func testTiesKeepEarlierPoseAndNegativeEndpoint() throws {
        let field = SIMD3<Double>(13, 18, 39)
        let line = (0..<9).map { i in
            Index.Observation(position: Point2(20 + 100 * Double(i), 20), field: field)
        }
        let twin = line.map { Index.Observation(position: $0.position - Point2(1_200, 0), field: $0.field) }
        let all = line + twin
        let index = try XCTUnwrap(Index(widthCm: 2_100, heightCm: 1_000, sessions: [all, all]))
        let result = index.search(samples: samples(line))
        XCTAssertEqual(result.status, .ambiguous)
        XCTAssertEqual(result.candidates.prefix(2).map(\.pose.endpoint), [Point2(-480, 20), Point2(720, 20)])
        for candidate in result.candidates.prefix(2) {
            XCTAssertEqual(candidate.pose.yawDeg, 0)
            XCTAssertEqual(candidate.pose.scale, 0.85)
            XCTAssertEqual(candidate.scoreUT, 0)
        }
        XCTAssertLessThanOrEqual(result.candidates.count, 5)
        for (i, candidate) in result.candidates.enumerated() {
            for earlier in result.candidates.prefix(i) {
                XCTAssertGreaterThanOrEqual(candidate.pose.endpoint.distance(to: earlier.pose.endpoint), 150)
            }
        }
    }

    func testCoverageIncludesMagneticHolesAndRequiresAnEndpoint() throws {
        let survey = training
        let index = try XCTUnwrap(Index(widthCm: 1_000, heightCm: 1_000, sessions: [survey, survey]))
        var query = samples(survey)
        query[2] = Sample(position: query[2].position, field: nil)
        let partial = try XCTUnwrap(index.search(samples: query).candidates.first)
        XCTAssertEqual(partial.coverage, 8.0 / 9)
        XCTAssertEqual(partial.scoreUT, 3.0 / 9, accuracy: 1e-12)

        query[8] = Sample(position: query[8].position, field: nil)
        XCTAssertEqual(index.search(samples: query).status, .insufficientQuery)

        let isolated = [survey[0]]
        let sparse = try XCTUnwrap(Index(widthCm: 1_000, heightCm: 1_000, sessions: [isolated, isolated]))
        XCTAssertEqual(sparse.search(samples: samples(survey)).status, .noCandidate)
    }

    func testCapacityAndInvalidCoordinatesRejectWholeInput() throws {
        let survey = training
        XCTAssertNil(Index(widthCm: 5_001, heightCm: 2_000, sessions: [survey, survey]))
        XCTAssertNil(Index(widthCm: .infinity, heightCm: 2_000, sessions: [survey, survey]))
        let outlier = Index.Observation(position: Point2(.greatestFiniteMagnitude, 0), field: SIMD3(1, 2, 40))
        XCTAssertNil(Index(widthCm: 5_000, heightCm: 2_000, sessions: [survey, survey + [outlier]]))
        let huge = (0...2_048).map { i in
            Index.Observation(position: Point2(100 * Double(i), 0), field: SIMD3(1, 2, 40))
        }
        XCTAssertNil(Index(widthCm: 5_000, heightCm: 2_000, sessions: [huge, huge]))

        let index = try XCTUnwrap(Index(widthCm: 5_000, heightCm: 2_000, sessions: [survey, survey]))
        let query = samples(survey)
        let oversized = Array(repeating: query[0], count: 25)
        XCTAssertEqual(index.search(samples: oversized).status, .capacityExceeded)
        XCTAssertTrue(index.search(samples: oversized).seeds.isEmpty)
        XCTAssertEqual(index.search(samples: query + samples([outlier])).status, .invalidInput)
        let nonfinite = Sample(position: query[0].position, field: SIMD3(.nan, 2, 40))
        XCTAssertEqual(index.search(samples: query + [nonfinite]).status, .invalidInput)
    }

    func testSparseLookupKeepsDistantRivals() throws {
        let survey = training
        let far = survey.map {
            Index.Observation(position: $0.position + Point2(30_000, 30_000), field: $0.field)
        }
        let all = survey + far
        let index = try XCTUnwrap(Index(widthCm: 2_000, heightCm: 1_000, sessions: [all, all]))
        let result = index.search(samples: samples(survey))
        XCTAssertEqual(result.status, .ambiguous)
        XCTAssertEqual(result.candidates.prefix(2).map(\.pose.endpoint),
                       [Point2(320, 520), Point2(30_320, 30_520)])
    }
}
