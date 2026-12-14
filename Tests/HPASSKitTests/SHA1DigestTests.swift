import XCTest
@testable import HPASSKit

final class SHA1DigestTests: XCTestCase {
    private func hex(_ b: [UInt8]) -> String { b.map { String(format: "%02x", $0) }.joined() }

    /// The pure-Swift implementation must match the standard test vectors (used when building the evaluation tools on Windows / Linux).
    func testPortableMatchesKnownVectors() {
        XCTAssertEqual(hex(SHA1Digest.portable(Array("abc".utf8))), "a9993e364706816aba3e25717850c26c9cd0d89d")
        XCTAssertEqual(hex(SHA1Digest.portable([])), "da39a3ee5e6b4b0d3255bfef95601890afd80709")
        let long = Array("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq".utf8)
        XCTAssertEqual(hex(SHA1Digest.portable(long)), "84983e441c3bd26ebaae4aa1f95129e5e54670f1")
        XCTAssertEqual(SHA1Digest.portable(long), SHA1Digest.hash(long))
    }
}
