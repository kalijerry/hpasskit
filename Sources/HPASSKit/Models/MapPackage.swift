import Foundation
#if !canImport(Darwin) && canImport(CZlib)
import CZlib
#endif

/// Cloud map package: everything needed to position on one map, packed into one compressed file the client can download and use.
///
/// Contents: metadata (name, version, origin…) + venue / room map JSON + magnetic map (only cells with data; mean and standard deviation quantised to
/// int16 in 0.01 µT) + BLE tag positions + the room's visual feature map (optional). Compressed with zlib as a whole.
/// Estimate for a fully surveyed venue of over 10,000 m²: field about 350 KB, tags about 300 KB, map about 50 KB; under 1 MB compressed.
///
/// Format (before compression, little endian): "HPMP" + u16 version + 5 sections (u32 length + content): metadata JSON, map JSON, field, BLE, visual feature map,
/// then optional section 6: coverage paint (CoveragePaint.serialized, where has been surveyed, so another phone can continue);
/// section 7: raw tag location table (CSV: tag → aisle / bay / level / product barcode / planogram, for finding tags);
/// section 8: direction map JSON (DirectionCoverage.File);
/// section 9: 3-axis magnetic map (MagneticVectorField, map frame +x / +y / up, 12.5 cm nodes);
/// section 10: 1 m cells for the coarse 3-axis sequence search (VectorPrior.encodedIndex, cells reached by at least two surveys).
/// Old packages lack these sections; old clients stop reading at section 8 / 9 and are unaffected.
public enum MapPackage {
    public struct Meta: Codable, Equatable {
        public var id: String
        public var name: String
        /// store / room
        public var kind: String
        /// Version: creation time (Unix ms); larger is newer
        public var version: Int64
        public var source: String?
        public var mapUpBearingDeg: Double?
        public var magSource: String?
        public var fieldCells: Int?
        public var bleTags: Int?
        /// Who generated it: cloud = official version fused in the cloud (GitHub Actions); phone = generated on a phone and uploaded manually
        public var origin: String?
        /// Number of sessions fused
        public var sessions: Int?
        /// Tracking-likelihood calibration of the magnetic map (`MagneticFieldMap.trackingTemperature`; the binary field section is unchanged, so it lives in the metadata)
        public var trackingTemperature: Double?
        /// Number of 12.5 cm cells with data in the 3-axis map (nil without one)
        public var vectorPatches: Int?

        public init(id: String, name: String, kind: String, version: Int64, source: String? = nil,
                    mapUpBearingDeg: Double? = nil, magSource: String? = nil) {
            self.id = id; self.name = name; self.kind = kind; self.version = version; self.source = source
            self.mapUpBearingDeg = mapUpBearingDeg; self.magSource = magSource
        }
    }

    public struct Contents {
        public var meta: Meta
        public var mapJSON: Data
        public var field: MagneticFieldMap?
        public var ble: BLEFingerprintMap?
        public var worldMap: Data?
        /// Coverage paint (CoveragePaint.serialized)
        public var paint: Data?
        /// Raw tag location table CSV
        public var tagCSV: Data?
        /// Direction map JSON (DirectionCoverage.File)
        public var direction: Data?
        /// 3-axis magnetic map (section 9)
        public var vectorField: MagneticVectorField? = nil
        /// 3-axis coarse search cells (section 10)
        public var vectorIndex: [MagneticVectorField.Sample]? = nil

        /// Present only when both parts needed by the live 3-axis cold-start handoff exist
        public var vectorPrior: VectorPrior? {
            guard let f = vectorField, let c = vectorIndex, !c.isEmpty else { return nil }
            return VectorPrior(field: f, indexCells: c)
        }
    }

    public enum PackageError: Error, CustomStringConvertible {
        case badFormat(String)
        /// No zlib on this platform (Apple platforms use Foundation, Linux uses system zlib, others have none)
        case unsupportedPlatform
        public var description: String {
            switch self {
            case .badFormat(let s): return L("package.badFormat", "Bad map package format: {0}", s)
            case .unsupportedPlatform: return L("package.unsupportedPlatform", "Map package compression is not supported on this platform (Apple platforms and Linux only)")
            }
        }
    }

    static let magic = Array("HPMP".utf8)
    static let formatVersion: UInt16 = 1

    // MARK: Packing

    public static func encode(meta m: Meta, mapJSON: Data, field: MagneticFieldMap?, ble: BLEFingerprintMap?,
                              worldMap: Data?, paint: Data? = nil, tagCSV: Data? = nil, direction: Data? = nil,
                              vectorField: MagneticVectorField? = nil,
                              vectorIndex: [MagneticVectorField.Sample]? = nil) throws -> Data {
        var meta = m
        meta.fieldCells = field?.coveredCells
        meta.trackingTemperature = field?.trackingTemperature
        meta.bleTags = ble?.tags.count
        meta.vectorPatches = vectorField?.supportedPatchCount
        var out = Data(magic)
        out.append(le(formatVersion))
        func section(_ d: Data) { out.append(le(UInt32(d.count))); out.append(d) }
        section(try JSONEncoder().encode(meta))
        section(mapJSON)
        section(field.map(encodeField) ?? Data())
        section(ble.map(encodeBLE) ?? Data())
        section(worldMap ?? Data())
        section(paint ?? Data())
        section(tagCSV ?? Data())
        section(direction ?? Data())
        section(vectorField?.encoded() ?? Data())
        section(vectorField.flatMap { f in vectorIndex.map { VectorPrior(field: f, indexCells: $0).encodedIndex() } } ?? Data())
        return try zlib(out, compress: true)
    }

    /// Apple platforms use Foundation's zlib and Linux uses system zlib; both are raw DEFLATE (RFC 1951, no zlib header), so packages are interchangeable.
    /// Other platforms (Windows) do not support map packages.
    static var compressionAvailable: Bool {
        #if canImport(Darwin) || canImport(CZlib)
        return true
        #else
        return false
        #endif
    }

    static func zlib(_ data: Data, compress: Bool) throws -> Data {
        #if canImport(Darwin)
        return compress ? try (data as NSData).compressed(using: .zlib) as Data
                        : try (data as NSData).decompressed(using: .zlib) as Data
        #elseif canImport(CZlib)
        return try rawDeflate(data, compress: compress)
        #else
        throw PackageError.unsupportedPlatform
        #endif
    }

    #if !canImport(Darwin) && canImport(CZlib)
    /// Same format as NSData.compressed(using: .zlib): raw DEFLATE (windowBits = -15).
    private static func rawDeflate(_ input: Data, compress: Bool) throws -> Data {
        var stream = z_stream()
        let size = Int32(MemoryLayout<z_stream>.size)
        let initStatus = compress
            ? deflateInit2_(&stream, Z_DEFAULT_COMPRESSION, Z_DEFLATED, -15, 8, Z_DEFAULT_STRATEGY, zlibVersion(), size)
            : inflateInit2_(&stream, -15, zlibVersion(), size)
        guard initStatus == Z_OK else { throw PackageError.badFormat("zlib init failed (\(initStatus))") }
        defer { _ = compress ? deflateEnd(&stream) : inflateEnd(&stream) }
        var output = Data()
        let chunk = 64 * 1024
        var buffer = [UInt8](repeating: 0, count: chunk)
        var source = [UInt8](input)
        var status = Z_OK
        try source.withUnsafeMutableBufferPointer { src in
            stream.next_in = src.baseAddress
            stream.avail_in = uInt(src.count)
            repeat {
                try buffer.withUnsafeMutableBufferPointer { dst in
                    stream.next_out = dst.baseAddress
                    stream.avail_out = uInt(chunk)
                    status = compress ? deflate(&stream, Z_FINISH) : inflate(&stream, Z_NO_FLUSH)
                    guard status == Z_OK || status == Z_STREAM_END || (status == Z_BUF_ERROR && stream.avail_out == 0) else {
                        throw PackageError.badFormat("corrupt zlib data (\(status))")
                    }
                    output.append(dst.baseAddress!, count: chunk - Int(stream.avail_out))
                }
                if !compress, status == Z_OK, stream.avail_in == 0, stream.avail_out != 0 {
                    throw PackageError.badFormat("incomplete zlib data")
                }
            } while status != Z_STREAM_END
        }
        return output
    }
    #endif

    public static func decode(_ compressed: Data) throws -> Contents {
        let d = try zlib(compressed, compress: false)
        var r = Reader(d)
        guard try r.bytes(4) == Data(magic) else { throw PackageError.badFormat("does not start with HPMP") }
        let v: UInt16 = try r.int()
        guard v == formatVersion else { throw PackageError.badFormat("unknown version \(v)") }
        func section() throws -> Data { let n: UInt32 = try r.int(); return try r.bytes(Int(n)) }
        let meta = try JSONDecoder().decode(Meta.self, from: try section())
        let mapJSON = try section()
        let f = try section(), b = try section(), w = try section()
        let p = r.atEnd ? Data() : try section()
        let e = r.atEnd ? Data() : try section()
        let dc = r.atEnd ? Data() : try section()
        let vf = r.atEnd ? Data() : try section()
        let vi = r.atEnd ? Data() : try section()
        var field = f.isEmpty ? nil : try decodeField(f)
        field?.trackingTemperature = meta.trackingTemperature.flatMap { $0.isFinite && $0 > 0 ? $0 : nil }
        return Contents(meta: meta, mapJSON: mapJSON,
                        field: field,
                        ble: b.isEmpty ? nil : try decodeBLE(b),
                        worldMap: w.isEmpty ? nil : w,
                        paint: p.isEmpty ? nil : p,
                        tagCSV: e.isEmpty ? nil : e,
                        direction: dc.isEmpty ? nil : dc,
                        vectorField: vf.isEmpty ? nil : try MagneticVectorField.decoded(vf),
                        vectorIndex: vi.isEmpty ? nil : try VectorPrior.decodedIndex(vi))
    }

    // MARK: Field: width, height, cell size (f32) + number of cells with data (u32) + per cell: index u32 + 6 × i16 (means, standard deviations, in 0.01 µT)

    static func q(_ v: Double) -> Int16 { Int16(clamping: Int((v * 100).rounded())) }

    static func encodeField(_ f: MagneticFieldMap) -> Data {
        var d = Data()
        d.append(le(Float32(f.widthCm).bitPattern)); d.append(le(Float32(f.heightCm).bitPattern)); d.append(le(Float32(f.cellCm).bitPattern))
        let idx = f.cells.indices.filter { f.cells[$0] != nil && f.sigmas[$0] != nil }
        d.append(le(UInt32(idx.count)))
        for k in idx {
            let m = f.cells[k]!, s = f.sigmas[k]!
            d.append(le(UInt32(k)))
            for v in [m.total, m.vertical, m.horizontal, s.total, s.vertical, s.horizontal] { d.append(le(UInt16(bitPattern: q(v)))) }
        }
        return d
    }

    static func decodeField(_ d: Data) throws -> MagneticFieldMap {
        var r = Reader(d)
        let w = Double(Float32(bitPattern: try r.int())), h = Double(Float32(bitPattern: try r.int()))
        let c = Double(Float32(bitPattern: try r.int()))
        guard w > 0, h > 0, c > 0 else { throw PackageError.badFormat("field size") }
        let cols = Int((w / c).rounded(.up)), rows = Int((h / c).rounded(.up))
        var cells = [MagneticFeature?](repeating: nil, count: cols * rows), sig = cells
        let n: UInt32 = try r.int()
        for _ in 0..<n {
            let k = Int(try r.int() as UInt32)
            var v = [Double](repeating: 0, count: 6)
            for i in 0..<6 { v[i] = Double(Int16(bitPattern: try r.int())) / 100 }
            guard k < cells.count else { throw PackageError.badFormat("field cell index out of range") }
            cells[k] = MagneticFeature(total: v[0], vertical: v[1], horizontal: v[2])
            sig[k] = MagneticFeature(total: v[3], vertical: v[4], horizontal: v[5])
        }
        return MagneticFieldMap(widthCm: w, heightCm: h, cellCm: c, cells: cells, sigmas: sig)
    }

    // MARK: BLE: tag count u32 + each: id (u8 length + UTF-8), x, y (f32 cm), strongest signal i8, sample count u16
    // Positioning uses only tag positions (grid fingerprints are too sparse; not packed)

    static func encodeBLE(_ b: BLEFingerprintMap) -> Data {
        var d = Data()
        d.append(le(Float32(b.cellCm).bitPattern))
        d.append(le(UInt32(b.tags.count)))
        for (id, t) in b.tags.sorted(by: { $0.key < $1.key }) {
            let s = Data(id.utf8.prefix(255))
            d.append(UInt8(s.count)); d.append(s)
            d.append(le(Float32(t.x).bitPattern)); d.append(le(Float32(t.y).bitPattern))
            d.append(UInt8(bitPattern: Int8(clamping: Int(t.maxRssi.rounded()))))
            d.append(le(UInt16(clamping: t.samples)))
        }
        return d
    }

    static func decodeBLE(_ d: Data) throws -> BLEFingerprintMap {
        var r = Reader(d)
        let cell = Double(Float32(bitPattern: try r.int()))
        let n: UInt32 = try r.int()
        var tags: [String: BLEFingerprintMap.Tag] = [:]
        for _ in 0..<n {
            let len = Int(try r.int() as UInt8)
            guard let id = String(data: try r.bytes(len), encoding: .utf8) else { throw PackageError.badFormat("tag id") }
            let x = Double(Float32(bitPattern: try r.int())), y = Double(Float32(bitPattern: try r.int()))
            let rssi = Double(Int8(bitPattern: try r.int()))
            let samples = Int(try r.int() as UInt16)
            tags[id] = .init(x: x, y: y, maxRssi: rssi, samples: samples)
        }
        return BLEFingerprintMap(cellCm: cell, cells: [], tags: tags)
    }

    // MARK: Utilities

    static func le<T: FixedWidthInteger>(_ v: T) -> Data { withUnsafeBytes(of: v.littleEndian) { Data($0) } }

    struct Reader {
        let d: Data
        var o: Int
        init(_ d: Data) { self.d = d; o = d.startIndex }
        var atEnd: Bool { o >= d.endIndex }
        mutating func bytes(_ n: Int) throws -> Data {
            guard n >= 0, o + n <= d.endIndex else { throw PackageError.badFormat("truncated data") }
            defer { o += n }
            return d.subdata(in: o..<o + n)
        }
        mutating func int<T: FixedWidthInteger>() throws -> T {
            let b = try bytes(MemoryLayout<T>.size)
            var v: T = 0
            _ = withUnsafeMutableBytes(of: &v) { b.copyBytes(to: $0) }
            return T(littleEndian: v)
        }
    }
}
