import Foundation
import XCTest
@testable import HPASSKit

final class VectorRetrievalAuditTests: XCTestCase {
    private struct Tick: Decodable {
        let reason: String
        let xy: [[Double]]
        let vectors: [[Double]?]
        let coarse: [[Double]]
        let fresh: Bool
    }

    private struct BiasResponse: Decodable {
        let stabilized: Bool
        let acceptedPairs: Int
        let corrected: Int
        let result: [Tick]
    }

    func testReturnsInvalidSamplesAndCoarseCandidatesInOrder() throws {
        var survey = [[Double]]()
        var ticks = [[String: Any]]()
        for i in 0...8 {
            let y = Double(i * 100)
            let xField = 12.0 + Double(i)
            let zField = 30.0 + 2 * Double(i)
            for x in [50.0, 750.0] {
                survey.append([x, y + 50, xField, 6, zField])
            }
            ticks.append(["t": i * 100, "p": [-100, y], "count": i,
                          "imu": [["t": i * 100, "up": [0, 0, 9.81], "gyro": [0, 0, 0],
                                   "mag": [-xField, 6, zField]]]])
        }
        ticks.append(["t": 1_000, "p": [-100, 900], "count": 9,
                      "imu": [["t": 900, "up": [0, 0, 9.81], "gyro": [0, 0, 0], "mag": NSNull()],
                              ["t": 1_000, "up": [0, 0, 9.81], "gyro": [0, 0, 0], "mag": NSNull()]]])
        let data = try JSONSerialization.data(withJSONObject: ["width": 900, "height": 1_000,
                                                                "surveys": [survey, [], survey], "ticks": ticks])
        let response = try VectorRetrievalAudit.evaluate(data)
        let output = try JSONDecoder().decode([Tick].self, from: response)
        XCTAssertEqual(output.count, ticks.count)
        XCTAssertEqual(output[0].reason, "short_pdr")
        XCTAssertEqual(output[0].xy, [[0, 0]])
        XCTAssertEqual(output[0].vectors, [[12, 6, 30]])
        XCTAssertTrue(output[0].coarse.isEmpty)
        XCTAssertTrue(output[0].fresh)
        XCTAssertEqual(output[8].reason, "")
        XCTAssertEqual(output[8].coarse.prefix(2).map { Array($0.prefix(2)) }, [[50, 850], [750, 850]])
        XCTAssertEqual(output[8].coarse.first?.count, 6)
        XCTAssertLessThanOrEqual(output[8].coarse.count, 5)
        XCTAssertEqual(output[9].reason, "missing_endpoint_magnetic")
        XCTAssertEqual(output[9].xy.last, [0, 0])
        let endpointVector: [Double]? = try XCTUnwrap(output[9].vectors.last)
        XCTAssertNil(endpointVector)
        XCTAssertTrue(output[9].coarse.isEmpty)
        XCTAssertFalse(output[9].fresh)
    }

    func testRawPairModeIsExplicitAndWindowLocal() throws {
        func request(_ extra: String, enabled: Bool = true) throws -> BiasResponse {
            let ticks = (0...1).map { i in
                #"{"t":\#(100 + i),"count":0,"p":[0,0],"imu":[{"t":\#(100 + i),"up":[0,0,9.81],"gyro":[0,0,0],"mag":[30,0,40]\#(extra)}]}"#
            }.joined(separator: ",")
            let json = #"{"width":900,"height":900,"surveys":[],"stabilizeBias":\#(enabled),"ticks":[\#(ticks)]}"#
            let response = try VectorRetrievalAudit.evaluate(Data(json.utf8))
            let envelope = try JSONDecoder().decode(BiasResponse.self, from: response)
            XCTAssertTrue(envelope.stabilized)
            return envelope
        }
        let pair = #","rawMs":100,"raw":[630,10,44]"#
        for _ in 0..<2 {
            let response = try request(pair)
            XCTAssertEqual(response.acceptedPairs, 1)
            XCTAssertEqual(response.corrected, 1)
            let rows = response.result
            XCTAssertEqual(rows[0].vectors, [[-30, 0, 40]])
            XCTAssertTrue(rows[0].fresh)
            XCTAssertFalse(rows[1].fresh)
        }
        XCTAssertThrowsError(try request(pair, enabled: false))
        XCTAssertThrowsError(try request(""))
        XCTAssertThrowsError(try request(#","rawMs":100"#))
        XCTAssertThrowsError(try request(#","rawMs":100,"raw":null"#))
        XCTAssertThrowsError(try request(#","rawMs":100,"raw":[1,2]"#))
        for rejected in [#","rawMs":null,"raw":null"#, #","rawMs":120,"raw":[30,0,40]"#] {
            let response = try request(rejected)
            XCTAssertEqual(response.acceptedPairs, 0)
            XCTAssertEqual(response.corrected, 0)
            XCTAssertFalse(response.result[0].fresh)
        }
    }

    func testAcceptedPairCanProduceAnInvalidCorrection() throws {
        let ticks = [630, 1_200].enumerated().map { i, rawX in
            let time = 100 + 20 * i
            return #"{"t":\#(time),"count":0,"p":[0,0],"imu":[{"t":\#(time),"up":[0,0,9.81],"gyro":[0,0,0],"mag":[30,0,40],"rawMs":\#(time),"raw":[\#(rawX),0,40]}]}"#
        }.joined(separator: ",")
        let json = #"{"width":900,"height":900,"surveys":[],"stabilizeBias":true,"ticks":[\#(ticks)]}"#
        let output = try VectorRetrievalAudit.evaluate(Data(json.utf8))
        let response = try JSONDecoder().decode(BiasResponse.self, from: output)
        XCTAssertEqual(response.acceptedPairs, 2)
        XCTAssertEqual(response.corrected, 1)
        XCTAssertTrue(response.result[0].fresh)
        XCTAssertFalse(response.result[1].fresh)
    }

    func testRejectsMalformedOversizedAndOutOfOrderWindows() throws {
        let valid = #"{"t":10,"p":[0,0],"count":0,"imu":[]}"#
        let badTicks = [
            "",
            #"{"t":10,"p":[0],"count":0,"imu":[]}"#,
            #"{"t":10,"p":[10000001,0],"count":0,"imu":[]}"#,
            #"{"t":10,"p":[0,0],"count":-1,"imu":[]}"#,
            #"{"t":10,"p":[0,0],"count":0,"imu":[{"t":11,"up":[0,0,9.81],"gyro":[0,0,0],"mag":null}]}"#,
            #"{"t":10,"p":[0,0],"count":0,"imu":[{"t":10,"up":[0,0,9.81],"gyro":[0,0,0]}]}"#,
            valid + "," + valid
        ]
        for ticks in badTicks {
            let input = Data("{\"width\":900,\"height\":900,\"surveys\":[],\"ticks\":[\(ticks)]}".utf8)
            XCTAssertThrowsError(try VectorRetrievalAudit.evaluate(input))
        }
        XCTAssertThrowsError(try VectorRetrievalAudit.evaluate(Data("no JSON".utf8)))
        XCTAssertThrowsError(try VectorRetrievalAudit.evaluate(Data(count: 64 * 1_024 * 1_024 + 1)))
    }
}
