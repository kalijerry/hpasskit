import Foundation

/// Human-readable text produced by HPASSKit (navigation instructions, survey quality hints,
/// error descriptions) is English by default. An app can supply translations keyed by the
/// identifiers passed to `L(_:_:_:)`.
///
/// Placeholders are positional: `{0}`, `{1}`, ... A translation may reorder them.
public enum HPASSLocalization {
    /// key → template. Set once at app start, before any HPASSKit text is produced.
    public static var table: [String: String] = [:]

    /// Load a JSON object of key → template strings (for example a file shipped with the app).
    public static func load(json data: Data) throws {
        table = try JSONDecoder().decode([String: String].self, from: data)
    }

    static func format(_ template: String, _ args: [String]) -> String {
        guard !args.isEmpty else { return template }
        var out = template
        for (i, a) in args.enumerated() { out = out.replacingOccurrences(of: "{\(i)}", with: a) }
        return out
    }
}

/// Localizable text. `english` is the default template; `args` fill `{0}`, `{1}`, ...
func L(_ key: String, _ english: String, _ args: CustomStringConvertible...) -> String {
    HPASSLocalization.format(HPASSLocalization.table[key] ?? english, args.map { $0.description })
}
