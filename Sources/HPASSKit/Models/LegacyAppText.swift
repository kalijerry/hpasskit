import Foundation

/// Text that the HPASS iOS app writes into recorded sessions (its UI and logs are Chinese).
/// HPASSKit matches these exact strings when reading recordings, so they are kept verbatim,
/// spelled as Unicode escapes to keep the source ASCII. The English meaning is in each comment.
enum LegacyAppText {
    /// Anchor note: "compass" (heading set from the compass, not ground truth)
    static let compassNote = "\u{7F57}\u{76D8}"
    /// Anchor note: "automatic start" (start found by magnetic positioning)
    static let autoStartNote = "\u{81EA}\u{52A8}\u{8D77}\u{70B9}"
    /// Anchor note: "visual relocalization"
    static let visualRelocNote = "\u{89C6}\u{89C9}\u{91CD}\u{5B9A}\u{4F4D}"
    /// log.txt line prefix: "Recording started: <session>"
    static let recordingStarted = "\u{5F00}\u{59CB}\u{5F55}\u{5236}\u{FF1A}"
    /// log.txt: "saved bias discarded"
    static let biasDiscarded = "\u{504F}\u{7F6E}\u{5B58}\u{6863}\u{4F5C}\u{5E9F}"
    /// log.txt: "saved this phone's magnetometer bias (<source>): x, y, z µT"
    static let biasSaved = "\u{5B58}\u{4E0B}\u{672C}\u{673A}\u{78C1}\u{529B}\u{8BA1}\u{504F}\u{7F6E}"
    /// Full-width ")" + ":" that ends the source in `biasSaved` lines
    static let closeParenColon = "\u{FF09}\u{FF1A}"
    /// Tag location CSV header: "barcode"
    static let barcodeHeader = "\u{6761}\u{7801}"
    /// Tag location CSV header: "planogram"
    static let planogramHeader = "\u{8D27}\u{67B6}\u{56FE}"
}
