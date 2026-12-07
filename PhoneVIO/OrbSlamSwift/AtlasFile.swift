//
//  AtlasFile.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The atlas file of OrbSlamSwift (README.md E6): what ORB-SLAM3's Boost archives
//  (binary_oarchive / text_oarchive in System::SaveAtlas) write, in phonevio's own format, and the
//  vocabulary checksum of System::CalculateCheckSum (MD5 of the vocabulary file).
//  Format (version 1): magic "OSSA", UInt32 format version, the vocabulary's file name and MD5 hex
//  string (as SaveAtlas stores strVocabularyName and strVocabularyChecksum), then the atlas: the
//  members of Atlas::serialize, and for each map, keyframe, map point, camera and preintegration the
//  members their serialize() templates name, in that order, little-endian (Int as Int64, Float and
//  Double bitwise). Every record starts with a tag and its length so that a reader can stop with a
//  clear error on a wrong or truncated file. A later version may add members at the end of a record.
//  Changes: Boost's archive format is not reproduced (the Mac C++ build cannot write one: its Boost
//  serialization is a shim that never instantiates serialize()); the members are the same.
//  MD5: RFC 1321, ported because the port imports only Foundation, simd and Accelerate (MD5Context
//  is MD5_Init / MD5_Update / MD5_Final; atlasFileMD5 hashes the whole file, as CalculateCheckSum does
//  with libstdc++; with Apple's libc++ the C++ hashes nothing, see atlasFileMD5).
//  Details: the pointer sets of the C++ archive are written as the id vectors PreSave made (Boost's
//  object tracking is not needed: no object is shared between records; cameras are stored once in the
//  atlas and referred to by id). Exception: a second Atlas::PreSave in one process appends every map
//  to mvpBackupMaps again (upstream bug, kept in the plain port, MapSerialization.swift); Boost would
//  store such a map once and load one object, this format writes and reads it twice.
//  serializeSophusSE3 writes the unit quaternion (w, x, y, z) and the
//  translation and reads them back through Sophus::SE3f(q, t), which normalises: a pose read back
//  can differ from the saved one by one ulp in the quaternion, as with the C++ archive. The cv::Mats
//  keep rows, cols, type and the bytes; mHalfBaseline (F.mb / 2, a viewer member the port drops) is
//  written and ignored on reading; the keyframe's backup preintegration is always written (the C++
//  member object exists even without IMU data). Beyond the C++ archive: the camera records of
//  KannalaBrandt8 end with mvLappingArea (the C++ leaves it empty after a load, which breaks the
//  stereo fisheye matcher); a reader ignores members it does not know at the end of a record. A
//  damaged file throws (counts are checked against the bytes left, KeyFrame's arrays against N);
//  the static id counters are set only when the whole file has been read. Atlas(0), which the port
//  has in place of the C++ default constructor Atlas(), prints "Creation of new map" while reading
//  (the map is dropped at once).
//  Verified by scripts/oss_check/atlas-files (README there): RFC 1321 vectors and 16 file lengths
//  against /sbin/md5, synthetic atlases of random members (bit-exact round trip), 1300 damaged files
//  (no crash), real runs saved, read and loaded into a fresh System (every member, every restored
//  reference, derived state and the rebuilt keyframe database identical); exact continuation: a second
//  recording after System.LoadAtlasFromFile is byte-identical to the same recording in a fresh System
//  that gets the live atlas with the members serialize() leaves out as a load leaves them (all other
//  differences to continuing in memory traced to state the C++ does not store either); a second session
//  in the loaded atlas behaves as the C++ with ChangeDataset (merge, localisation only).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

/// Version of the atlas file format written by AtlasFile.write.
let atlasFileVersion: UInt32 = 1

/// Errors when an atlas file cannot be read.
enum AtlasFileError: Error, Equatable {
    case cannotOpen(String)
    case notAnAtlasFile
    case unsupportedVersion(UInt32)
    case vocabularyMismatch(expected: String, found: String)
    case corrupt(String)
    /// System.LoadAtlas on a System that has tracked a frame already (the C++ loads only in the constructor)
    case systemHasTracked
}

// MARK: - MD5 (RFC 1321)

/// MD5 state (MD5_CTX of OpenSSL: MD5_Init / MD5_Update / MD5_Final).
struct MD5Context {
    private var a: UInt32 = 0x67452301
    private var b: UInt32 = 0xefcdab89
    private var c: UInt32 = 0x98badcfe
    private var d: UInt32 = 0x10325476
    private var buffer: [UInt8] = []
    private var length: UInt64 = 0

    /// K[i] = floor(2^32 * abs(sin(i + 1))), RFC 1321 section 3.4.
    private static let K: [UInt32] = (0..<64).map { UInt32(truncatingIfNeeded: Int64(abs(sin(Double($0 + 1))) * 4294967296.0)) }
    private static let S: [UInt32] = [7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22,
                                      5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20,
                                      4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23,
                                      6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21]

    init() { buffer.reserveCapacity(64) }

    /// MD5_Update
    mutating func update<C: Collection>(_ bytes: C) where C.Element == UInt8 {
        length &+= UInt64(bytes.count)
        for byte in bytes {
            buffer.append(byte)
            if buffer.count == 64 {
                processBlock(buffer)
                buffer.removeAll(keepingCapacity: true)
            }
        }
    }

    /// MD5_Final: the 16 digest bytes.
    mutating func final() -> [UInt8] {
        let bitLength = length &* 8
        var pad: [UInt8] = [0x80]
        let rem = (Int(length % 64) + 1) % 64
        let zeros = rem <= 56 ? 56 - rem : 120 - rem
        pad.append(contentsOf: [UInt8](repeating: 0, count: zeros))
        for i in 0..<8 { pad.append(UInt8(truncatingIfNeeded: bitLength >> (8 * UInt64(i)))) }
        update(pad)
        var out = [UInt8]()
        out.reserveCapacity(16)
        for word in [a, b, c, d] {
            for i in 0..<4 { out.append(UInt8(truncatingIfNeeded: word >> (8 * UInt32(i)))) }
        }
        return out
    }

    private mutating func processBlock(_ block: [UInt8]) {
        var M = [UInt32](repeating: 0, count: 16)
        for i in 0..<16 {
            M[i] = UInt32(block[4 * i]) | UInt32(block[4 * i + 1]) << 8 | UInt32(block[4 * i + 2]) << 16
                | UInt32(block[4 * i + 3]) << 24
        }
        var A = a, B = b, C = c, D = d
        for i in 0..<64 {
            var F: UInt32
            var g: Int
            switch i / 16 {
            case 0: F = (B & C) | (~B & D); g = i
            case 1: F = (D & B) | (~D & C); g = (5 * i + 1) % 16
            case 2: F = B ^ C ^ D; g = (3 * i + 5) % 16
            default: F = C ^ (B | ~D); g = (7 * i) % 16
            }
            F = F &+ A &+ MD5Context.K[i] &+ M[g]
            A = D
            D = C
            C = B
            B = B &+ ((F << MD5Context.S[i]) | (F >> (32 - MD5Context.S[i])))
        }
        a = a &+ A
        b = b &+ B
        c = c &+ C
        d = d &+ D
    }
}

private func md5Hex(_ digest: [UInt8]) -> String {
    // sprintf(aux, "%02x", c[i]) for every byte
    var s = ""
    for byte in digest {
        let h = String(byte, radix: 16)
        s += byte < 16 ? "0" + h : h
    }
    return s
}

/// System::CalculateCheckSum(filename, TEXT_FILE / BINARY_FILE): the MD5 of the whole file as 32
/// lowercase hex digits ("" if it cannot be opened, as the C++ returns an empty string). Read in blocks
/// of 1 MiB (the C++ uses 1024 bytes; the digest does not depend on the block size).
/// The C++ loop `while (int count = f.readsome(buffer, 1024))` hashes the whole file with libstdc++
/// (Linux: readsome gets the bytes left in the file from filebuf::showmanyc); with Apple's libc++,
/// whose basic_filebuf has no showmanyc, readsome returns 0 at once and the C++ hashes nothing (the MD5
/// of the empty string, d41d8cd98f00b204e9800998ecf8427e, for every vocabulary: measured with a verbatim
/// copy, scripts/oss_check/atlas-files/oracle.cpp "checksum"). The port hashes the whole file, as
/// upstream does on its own platform; otherwise the vocabulary check could never fail.
func atlasFileMD5(ofFile path: String) -> String {
    guard let f = FileHandle(forReadingAtPath: path) else {
        print("[E] Unable to open the in file \(path) for Md5 hash.")
        return ""
    }
    defer { try? f.close() }
    var ctx = MD5Context()
    while true {
        let chunk: Data
        do {
            guard let d = try f.read(upToCount: 1 << 20) else { break }
            chunk = d
        } catch {
            break
        }
        if chunk.isEmpty { break }
        ctx.update(chunk)
    }
    return md5Hex(ctx.final())
}

/// MD5 (RFC 1321) of bytes, 16 bytes.
func md5Digest(_ bytes: [UInt8]) -> [UInt8] {
    var ctx = MD5Context()
    ctx.update(bytes)
    return ctx.final()
}

// MARK: - Byte writer and reader

/// Little-endian writer: Int as Int64, Float and Double bitwise, strings and arrays with an Int64 count.
/// A record is a four-letter tag, its payload length (Int64) and the payload.
private struct AtlasWriter {
    var bytes: [UInt8] = []

    mutating func u8(_ v: UInt8) { bytes.append(v) }
    mutating func bool(_ v: Bool) { bytes.append(v ? 1 : 0) }
    mutating func u32(_ v: UInt32) {
        for i in 0..<4 { bytes.append(UInt8(truncatingIfNeeded: v >> (8 * UInt32(i)))) }
    }
    mutating func int(_ v: Int) {
        let u = UInt64(bitPattern: Int64(v))
        for i in 0..<8 { bytes.append(UInt8(truncatingIfNeeded: u >> (8 * UInt64(i)))) }
    }
    mutating func f32(_ v: Float) { u32(v.bitPattern) }
    mutating func f64(_ v: Double) {
        let u = v.bitPattern
        for i in 0..<8 { bytes.append(UInt8(truncatingIfNeeded: u >> (8 * UInt64(i)))) }
    }
    mutating func string(_ s: String) {
        let u = Array(s.utf8)
        int(u.count)
        bytes.append(contentsOf: u)
    }
    mutating func tag(_ t: String) {
        let u = Array(t.utf8)
        precondition(u.count == 4, "AtlasFile: a tag has four letters")
        bytes.append(contentsOf: u)
    }
    mutating func ints(_ v: [Int]) {
        int(v.count)
        for x in v { int(x) }
    }
    mutating func floats(_ v: [Float]) {
        int(v.count)
        for x in v { f32(x) }
    }
    /// make_array: the values without a count (the size is fixed by the member).
    mutating func floatsFixed(_ v: [Float]) { for x in v { f32(x) } }
    mutating func vec3(_ v: Vector3f) { f32(v.x); f32(v.y); f32(v.z) }
    /// A 3x3 matrix in Eigen's storage order (column-major).
    mutating func mat3(_ m: Matrix3f) {
        for c in 0..<3 { for r in 0..<3 { f32(m[c][r]) } }
    }
    /// serializeSophusSE3: the unit quaternion (w, x, y, z), then the translation.
    mutating func se3(_ T: Sophus.SE3f) {
        let q = T.unit_quaternion()
        f32(q.w); f32(q.x); f32(q.y); f32(q.z)
        vec3(T.translation())
    }
    /// serializeMatrix(cv::Mat): rows, cols, type, continuous flag, then the bytes.
    mutating func mat(rows: Int, cols: Int, type: Int, data: [UInt8]) {
        int(cols); int(rows); int(type); bool(true)
        bytes.append(contentsOf: data)
    }
    mutating func matU8(rows: Int, cols: Int, _ data: [UInt8]) {
        mat(rows: rows, cols: cols, type: 0, data: data)   // CV_8U
    }
    mutating func matF32Column(_ v: [Float]) {
        var w = AtlasWriter()
        w.floatsFixed(v)
        mat(rows: v.count, cols: v.isEmpty ? 0 : 1, type: 5, data: w.bytes)   // CV_32F
    }
    /// serializeVectorKeyPoints: the count, then angle, response, size, pt.x, pt.y, class_id, octave.
    mutating func keyPoints(_ kps: [ORBKeyPoint]) {
        int(kps.count)
        for kp in kps {
            f32(kp.angle); f32(kp.response); f32(kp.size); f32(kp.x); f32(kp.y)
            int(-1)   // class_id
            int(kp.octave)
        }
    }
    /// std::vector<std::vector<std::vector<size_t>>> (the keyframe grids)
    mutating func grid(_ g: [[[Int]]]) {
        int(g.count)
        for col in g {
            int(col.count)
            for cell in col { ints(cell) }
        }
    }
    mutating func bias(_ b: IMU.Bias) {
        f32(b.bax); f32(b.bay); f32(b.baz); f32(b.bwx); f32(b.bwy); f32(b.bwz)
    }
    mutating func bow(_ v: DBoW2.BowVector) {
        int(v.count)
        for i in 0..<v.count { int(v.keys[i]); f64(v.values[i]) }
    }
    mutating func feat(_ v: DBoW2.FeatureVector) {
        int(v.count)
        for i in 0..<v.count { int(v.keys[i]); ints(v.values[i]) }
    }
    mutating func intMap(_ m: SortedMap<Int, Int>) {
        int(m.count)
        for (k, v) in m { int(k); int(v) }
    }

    /// A record: tag, payload length, payload (built by `body`).
    mutating func record(_ t: String, _ body: (inout AtlasWriter) -> Void) {
        var inner = AtlasWriter()
        body(&inner)
        tag(t)
        int(inner.bytes.count)
        bytes.append(contentsOf: inner.bytes)
    }
}

/// Reader over a byte range; every read is bounds-checked and a violation throws AtlasFileError.corrupt.
private struct AtlasReader {
    let bytes: [UInt8]
    var pos: Int
    let end: Int
    /// What the reader is reading, for the error messages.
    let what: String

    init(_ bytes: [UInt8], pos: Int, end: Int, what: String) {
        self.bytes = bytes
        self.pos = pos
        self.end = end
        self.what = what
    }

    var remaining: Int { end - pos }

    private func fail(_ detail: String) -> AtlasFileError {
        .corrupt("\(what): \(detail) at byte \(pos)")
    }
    private mutating func take(_ n: Int) throws -> Int {
        guard n >= 0, n <= remaining else { throw fail("truncated (needs \(n) bytes, \(remaining) left)") }
        let p = pos
        pos += n
        return p
    }

    mutating func u8() throws -> UInt8 { bytes[try take(1)] }
    mutating func bool() throws -> Bool {
        let v = try u8()
        guard v <= 1 else { throw fail("not a boolean (\(v))") }
        return v == 1
    }
    mutating func u32() throws -> UInt32 {
        let p = try take(4)
        var v: UInt32 = 0
        for i in 0..<4 { v |= UInt32(bytes[p + i]) << (8 * UInt32(i)) }
        return v
    }
    mutating func int() throws -> Int {
        let p = try take(8)
        var v: UInt64 = 0
        for i in 0..<8 { v |= UInt64(bytes[p + i]) << (8 * UInt64(i)) }
        return Int(Int64(bitPattern: v))
    }
    mutating func f32() throws -> Float { Float(bitPattern: try u32()) }
    mutating func f64() throws -> Double {
        let p = try take(8)
        var v: UInt64 = 0
        for i in 0..<8 { v |= UInt64(bytes[p + i]) << (8 * UInt64(i)) }
        return Double(bitPattern: v)
    }
    /// An element count whose elements take at least `elementSize` bytes each.
    mutating func count(elementSize: Int = 1) throws -> Int {
        let n = try int()
        let (size, overflow) = n.multipliedReportingOverflow(by: elementSize)
        guard n >= 0, !overflow, size <= remaining else { throw fail("implausible count \(n)") }
        return n
    }
    mutating func string() throws -> String {
        let n = try count()
        let p = try take(n)
        return String(decoding: bytes[p..<(p + n)], as: UTF8.self)
    }
    mutating func ints() throws -> [Int] {
        let n = try count(elementSize: 8)
        var v = [Int]()
        v.reserveCapacity(n)
        for _ in 0..<n { v.append(try int()) }
        return v
    }
    mutating func floats() throws -> [Float] {
        let n = try count(elementSize: 4)
        return try floatsFixed(n)
    }
    mutating func floatsFixed(_ n: Int) throws -> [Float] {
        guard n >= 0, n <= remaining / 4 else { throw fail("truncated float array") }
        var v = [Float]()
        v.reserveCapacity(n)
        for _ in 0..<n { v.append(try f32()) }
        return v
    }
    mutating func vec3() throws -> Vector3f {
        let x = try f32(), y = try f32(), z = try f32()
        return Vector3f(x, y, z)
    }
    mutating func mat3() throws -> Matrix3f {
        var m = Matrix3f()
        for c in 0..<3 { for r in 0..<3 { m[c][r] = try f32() } }
        return m
    }
    /// serializeSophusSE3 on load: Eigen::Quaternionf q(w, x, y, z); T = SE3f(q, transl) (normalises).
    mutating func se3() throws -> Sophus.SE3f {
        let w = try f32(), x = try f32(), y = try f32(), z = try f32()
        let t = try vec3()
        return Sophus.SE3f(Quaternionf(w: w, x: x, y: y, z: z), t)
    }
    /// serializeMatrix(cv::Mat) on load: the bytes of a matrix of the given type (0 = CV_8U, 5 = CV_32F).
    mutating func mat(expectedType: Int) throws -> (rows: Int, cols: Int, data: [UInt8]) {
        let cols = try int(), rows = try int(), type = try int()
        _ = try bool()
        guard cols >= 0, rows >= 0, type == expectedType else { throw fail("bad matrix header") }
        let elem = type == 5 ? 4 : 1
        let (n, o1) = rows.multipliedReportingOverflow(by: cols)
        let (size, o2) = n.multipliedReportingOverflow(by: elem)
        guard !o1, !o2, size <= remaining else { throw fail("truncated matrix") }
        let p = try take(size)
        return (rows, cols, Array(bytes[p..<(p + size)]))
    }
    mutating func matU8() throws -> [UInt8] { try mat(expectedType: 0).data }
    mutating func matF32() throws -> [Float] {
        let m = try mat(expectedType: 5)
        var r = AtlasReader(m.data, pos: 0, end: m.data.count, what: what)
        return try r.floatsFixed(m.data.count / 4)
    }
    mutating func keyPoints() throws -> [ORBKeyPoint] {
        let n = try count(elementSize: 5 * 4 + 16)
        var v = [ORBKeyPoint]()
        v.reserveCapacity(n)
        for _ in 0..<n {
            let angle = try f32(), response = try f32(), size = try f32(), x = try f32(), y = try f32()
            _ = try int()   // class_id
            let octave = try int()
            v.append(ORBKeyPoint(x: x, y: y, angle: angle, octave: octave, response: response, size: size))
        }
        return v
    }
    mutating func grid() throws -> [[[Int]]] {
        let nc = try count(elementSize: 8)
        var g = [[[Int]]]()
        g.reserveCapacity(nc)
        for _ in 0..<nc {
            let nr = try count(elementSize: 8)
            var col = [[Int]]()
            col.reserveCapacity(nr)
            for _ in 0..<nr { col.append(try ints()) }
            g.append(col)
        }
        return g
    }
    mutating func bias() throws -> IMU.Bias {
        let a = try f32(), b = try f32(), c = try f32(), d = try f32(), e = try f32(), f = try f32()
        return IMU.Bias(a, b, c, d, e, f)
    }
    mutating func bow() throws -> DBoW2.BowVector {
        let n = try count(elementSize: 16)
        var v = DBoW2.BowVector()
        for _ in 0..<n {
            let k = try int(), val = try f64()
            v.addIfNotExist(k, val)
        }
        return v
    }
    mutating func feat() throws -> DBoW2.FeatureVector {
        let n = try count(elementSize: 16)
        var v = DBoW2.FeatureVector()
        for _ in 0..<n {
            let k = try int()
            for i in try ints() { v.addFeature(k, i) }
            // a node without features is not representable and never written
        }
        return v
    }
    mutating func intMap() throws -> SortedMap<Int, Int> {
        let n = try count(elementSize: 16)
        var m = SortedMap<Int, Int>()
        for _ in 0..<n {
            let k = try int(), v = try int()
            m[k] = v
        }
        return m
    }

    /// The reader of the next record, which must carry `tag`; this reader moves past the record.
    mutating func record(_ tag: String) throws -> AtlasReader {
        guard remaining >= 12 else { throw fail("truncated before record \(tag)") }
        let p = try take(4)
        let found = String(decoding: bytes[p..<(p + 4)], as: UTF8.self)
        guard found == tag else { throw fail("expected record \(tag), found \(found)") }
        let n = try int()
        guard n >= 0, n <= remaining else { throw fail("record \(tag) is truncated") }
        let start = try take(n)
        return AtlasReader(bytes, pos: start, end: start + n, what: "record \(tag)")
    }
}

// MARK: - The atlas file

enum AtlasFile {
    /// The static id counters Atlas::serialize stores (Map::nNextId, Frame::nNextId, KeyFrame::nNextId,
    /// MapPoint::nNextId, GeometricCamera::nNextId).
    struct IdCounters: Equatable {
        var map = 0, frame = 0, keyFrame = 0, mapPoint = 0, camera = 0
        /// The counters as they are now.
        static func current() -> IdCounters {
            IdCounters(map: Map.nNextId, frame: Frame.nNextId, keyFrame: KeyFrame.nNextId,
                       mapPoint: MapPoint.nNextId, camera: GeometricCamera.nNextId)
        }
        /// Sets the counters (what loading the archive does with `ar & Map::nNextId` ...).
        func apply() {
            Map.nNextId = map
            Frame.nNextId = frame
            KeyFrame.nNextId = keyFrame
            MapPoint.nNextId = mapPoint
            GeometricCamera.nNextId = camera
        }
    }

    static let magic: [UInt8] = Array("OSSA".utf8)

    /// Writes the atlas after Atlas::PreSave, with the vocabulary's name and checksum. An existing
    /// file is replaced (the C++ removes it first).
    static func write(_ atlas: Atlas, vocabularyName: String, vocabularyChecksum: String, to path: String) throws {
        var w = AtlasWriter()
        w.bytes.append(contentsOf: magic)
        w.u32(atlasFileVersion)
        w.string(vocabularyName)
        w.string(vocabularyChecksum)
        w.record("ATLS") { a in
            // Atlas::serialize
            a.int(atlas.mvpBackupMaps.count)
            for map in atlas.mvpBackupMaps { writeMap(map, &a) }
            a.int(atlas.mvpCameras.count)
            for cam in atlas.mvpCameras { writeCamera(cam, &a) }
            // Need to save/load the static Id from Frame, KeyFrame, MapPoint and Map
            a.int(Map.nNextId)
            a.int(Frame.nNextId)
            a.int(KeyFrame.nNextId)
            a.int(MapPoint.nNextId)
            a.int(GeometricCamera.nNextId)
            a.int(atlas.mnLastInitKFidMap)
        }
        do {
            try Data(w.bytes).write(to: URL(fileURLWithPath: path), options: .atomic)
        } catch {
            throw AtlasFileError.cannotOpen("\(path): \(error.localizedDescription)")
        }
    }

    /// Reads an atlas file: the atlas before Atlas::PostLoad, and the stored vocabulary name and checksum.
    /// The static id counters are set from the file when the whole file has been read; on an error
    /// they are as they were.
    static func read(from path: String) throws -> (atlas: Atlas, vocabularyName: String, vocabularyChecksum: String) {
        guard let data = FileManager.default.contents(atPath: path) else {
            throw AtlasFileError.cannotOpen(path)
        }
        let bytes = [UInt8](data)
        guard bytes.count >= 8, Array(bytes[0..<4]) == magic else { throw AtlasFileError.notAnAtlasFile }
        var r = AtlasReader(bytes, pos: 4, end: bytes.count, what: "atlas file")
        let version = try r.u32()
        guard version == atlasFileVersion else { throw AtlasFileError.unsupportedVersion(version) }
        let vocabularyName = try r.string()
        let vocabularyChecksum = try r.string()
        var a = try r.record("ATLS")

        let before = IdCounters.current()
        do {
            // Atlas(): no current map; Atlas(0) of the port creates one, dropped here.
            let atlas = Atlas(0)
            atlas.mspMaps.removeAll()
            atlas.mspBadMaps.removeAll()
            atlas.mpCurrentMap = nil

            let nMaps = try a.count()
            atlas.mvpBackupMaps = []
            for _ in 0..<nMaps { atlas.mvpBackupMaps.append(try readMap(&a)) }
            let nCams = try a.count()
            atlas.mvpCameras = []
            for _ in 0..<nCams { atlas.mvpCameras.append(try readCamera(&a)) }
            var counters = IdCounters()
            counters.map = try a.int()
            counters.frame = try a.int()
            counters.keyFrame = try a.int()
            counters.mapPoint = try a.int()
            counters.camera = try a.int()
            atlas.mnLastInitKFidMap = try a.int()
            counters.apply()
            return (atlas, vocabularyName, vocabularyChecksum)
        } catch {
            before.apply()
            throw error
        }
    }

    // MARK: Map (Map::serialize)

    private static func writeMap(_ m: Map, _ w: inout AtlasWriter) {
        w.record("MAP_") { w in
            w.int(m.mnId)
            w.int(m.mnInitKFid)
            w.int(m.mnMaxKFid)
            w.int(m.mnBigChangeIdx)
            w.int(m.mvpBackupKeyFrames.count)
            for kf in m.mvpBackupKeyFrames { writeKeyFrame(kf, &w) }
            w.int(m.mvpBackupMapPoints.count)
            for mp in m.mvpBackupMapPoints { writeMapPoint(mp, &w) }
            w.ints(m.mvBackupKeyFrameOriginsId)
            w.int(m.mnBackupKFinitialID)
            w.int(m.mnBackupKFlowerID)
            w.bool(m.mbImuInitialized)
            w.bool(m.mbIsInertial)
            w.bool(m.mbIMU_BA1)
            w.bool(m.mbIMU_BA2)
        }
    }

    private static func readMap(_ outer: inout AtlasReader) throws -> Map {
        var r = try outer.record("MAP_")
        let m = Map()
        m.mnId = try r.int()
        m.mnCreationId = m.mnId
        m.mnInitKFid = try r.int()
        m.mnMaxKFid = try r.int()
        m.mnBigChangeIdx = try r.int()
        let nKF = try r.count()
        m.mvpBackupKeyFrames = []
        for _ in 0..<nKF { m.mvpBackupKeyFrames.append(try readKeyFrame(&r)) }
        let nMP = try r.count()
        m.mvpBackupMapPoints = []
        for _ in 0..<nMP { m.mvpBackupMapPoints.append(try readMapPoint(&r)) }
        m.mvBackupKeyFrameOriginsId = try r.ints()
        m.mnBackupKFinitialID = try r.int()
        m.mnBackupKFlowerID = try r.int()
        m.mbImuInitialized = try r.bool()
        m.mbIsInertial = try r.bool()
        m.mbIMU_BA1 = try r.bool()
        m.mbIMU_BA2 = try r.bool()
        return m
    }

    // MARK: Cameras (GeometricCamera, Pinhole, KannalaBrandt8::serialize)

    private static func writeCamera(_ cam: GeometricCamera, _ w: inout AtlasWriter) {
        let isFisheye = cam.mnType == GeometricCamera.CAM_FISHEYE
        w.record(isFisheye ? "CAMK" : "CAMP") { w in
            w.int(cam.mnId)
            w.int(cam.mnType)
            w.floats(cam.mvParameters)
            if let kb = cam as? KannalaBrandt8 {
                w.f32(kb.GetPrecision())
                // Beyond the C++ archive (which leaves it empty on load): the lapping area of a
                // stereo fisheye camera, so that a loaded camera is as usable as the saved one.
                w.ints(kb.mvLappingArea)
            }
        }
    }

    private static func readCamera(_ outer: inout AtlasReader) throws -> GeometricCamera {
        // the tag tells the class (Boost's register_type / class tracking)
        guard outer.remaining >= 4 else { throw AtlasFileError.corrupt("camera record missing") }
        let tag = String(decoding: outer.bytes[outer.pos..<(outer.pos + 4)], as: UTF8.self)
        if tag == "CAMK" {
            var r = try outer.record("CAMK")
            let id = try r.int(), type = try r.int()
            let params = try r.floats()
            guard type == GeometricCamera.CAM_FISHEYE, params.count == 8 else {
                throw AtlasFileError.corrupt("record CAMK: not a fisheye camera with 8 parameters")
            }
            let precision = try r.f32()
            let cam = KannalaBrandt8(params, precision)
            cam.mnId = id
            cam.mnType = type
            if r.remaining > 0 { cam.mvLappingArea = try r.ints() }
            return cam
        }
        var r = try outer.record("CAMP")
        let id = try r.int(), type = try r.int()
        let params = try r.floats()
        guard type == GeometricCamera.CAM_PINHOLE, params.count == 4 else {
            throw AtlasFileError.corrupt("record CAMP: not a pinhole camera with 4 parameters")
        }
        let cam = Pinhole(params)
        cam.mnId = id
        cam.mnType = type
        return cam
    }

    // MARK: IMU (Preintegrated, Bias, Calib::serialize)

    private static func writePreintegrated(_ p: IMU.Preintegrated, _ w: inout AtlasWriter) {
        w.record("IMUP") { w in
            w.f32(p.dT)
            w.floatsFixed(p.C.data)
            w.floatsFixed(p.Info.data)
            w.floatsFixed(p.Nga)
            w.floatsFixed(p.NgaWalk)
            w.bias(p.b)
            w.mat3(p.dR)
            w.vec3(p.dV)
            w.vec3(p.dP)
            w.mat3(p.JRg)
            w.mat3(p.JVg)
            w.mat3(p.JVa)
            w.mat3(p.JPg)
            w.mat3(p.JPa)
            w.vec3(p.avgA)
            w.vec3(p.avgW)
            w.bias(p.bu)
            w.floatsFixed(p.db)
            w.int(p.mvMeasurements.count)
            for m in p.mvMeasurements {
                w.vec3(m.a)
                w.vec3(m.w)
                w.f32(m.t)
            }
        }
    }

    private static func readPreintegrated(_ outer: inout AtlasReader) throws -> IMU.Preintegrated {
        var r = try outer.record("IMUP")
        let p = IMU.Preintegrated()
        p.dT = try r.f32()
        p.C.data = try r.floatsFixed(225)
        p.Info.data = try r.floatsFixed(225)
        p.Nga = try r.floatsFixed(6)
        p.NgaWalk = try r.floatsFixed(6)
        p.b = try r.bias()
        p.dR = try r.mat3()
        p.dV = try r.vec3()
        p.dP = try r.vec3()
        p.JRg = try r.mat3()
        p.JVg = try r.mat3()
        p.JVa = try r.mat3()
        p.JPg = try r.mat3()
        p.JPa = try r.mat3()
        p.avgA = try r.vec3()
        p.avgW = try r.vec3()
        p.bu = try r.bias()
        p.db = try r.floatsFixed(6)
        let n = try r.count(elementSize: 28)
        p.mvMeasurements = []
        p.mvMeasurements.reserveCapacity(n)
        for _ in 0..<n {
            let a = try r.vec3(), wv = try r.vec3(), t = try r.f32()
            p.mvMeasurements.append(IMU.Integrable(a: a, w: wv, t: t))
        }
        return p
    }

    // MARK: MapPoint (MapPoint::serialize)

    private static func writeMapPoint(_ mp: MapPoint, _ w: inout AtlasWriter) {
        w.record("MPNT") { w in
            w.int(mp.mnId)
            w.int(mp.mnFirstKFid)
            w.int(mp.mnFirstFrame)
            w.int(mp.nObs)
            w.vec3(mp.mWorldPos)
            w.vec3(mp.mNormalVector)
            w.intMap(mp.mBackupObservationsId1)
            w.intMap(mp.mBackupObservationsId2)
            w.matU8(rows: mp.mDescriptor.isEmpty ? 0 : 1, cols: mp.mDescriptor.count, mp.mDescriptor)
            w.int(mp.mBackupRefKFId)
            w.bool(mp.mbBad)
            w.int(mp.mBackupReplacedId)
            w.f32(mp.mfMinDistance)
            w.f32(mp.mfMaxDistance)
        }
    }

    private static func readMapPoint(_ outer: inout AtlasReader) throws -> MapPoint {
        var r = try outer.record("MPNT")
        let mp = MapPoint(restoringId: try r.int())
        mp.mnFirstKFid = try r.int()
        mp.mnFirstFrame = try r.int()
        mp.nObs = try r.int()
        mp.mWorldPos = try r.vec3()
        mp.mNormalVector = try r.vec3()
        mp.mBackupObservationsId1 = try r.intMap()
        mp.mBackupObservationsId2 = try r.intMap()
        // Swift trap fix (T: G3-1): MapPoint::PostLoad dereferences mBackupObservationsId2.find(id) for every
        // id of mBackupObservationsId1 unchecked (end() on a damaged archive: undefined); a file in which an
        // id of the first map is missing from the second is rejected here instead of trapping in PostLoad.
        for id in mp.mBackupObservationsId1.keys where !mp.mBackupObservationsId2.contains(id) {
            throw AtlasFileError.corrupt("record MPNT \(mp.mnId): observation \(id) has no second index")
        }
        mp.mDescriptor = try r.matU8()
        mp.mBackupRefKFId = try r.int()
        mp.mbBad = try r.bool()
        mp.mBackupReplacedId = try r.int()
        mp.mfMinDistance = try r.f32()
        mp.mfMaxDistance = try r.f32()
        return mp
    }

    // MARK: KeyFrame (KeyFrame::serialize)

    private static func writeKeyFrame(_ kf: KeyFrame, _ w: inout AtlasWriter) {
        let c = kf.constants()
        w.record("KFRM") { w in
            w.int(kf.mnId)
            w.int(c.mnFrameId)
            w.f64(c.mTimeStamp)
            // Grid
            w.int(c.mnGridCols)
            w.int(c.mnGridRows)
            w.f32(c.mfGridElementWidthInv)
            w.f32(c.mfGridElementHeightInv)
            // Scale
            w.f32(kf.mfScale)
            // Calibration parameters
            w.f32(c.fx); w.f32(c.fy); w.f32(c.invfx); w.f32(c.invfy); w.f32(c.cx); w.f32(c.cy)
            w.f32(c.mbf); w.f32(c.mb); w.f32(c.mThDepth)
            w.matF32Column(kf.mDistCoef)
            // Number of Keypoints
            w.int(c.N)
            // KeyPoints
            w.keyPoints(c.mvKeys)
            w.keyPoints(c.mvKeysUn)
            w.floats(c.mvuRight)
            w.floats(c.mvDepth)
            w.matU8(rows: c.mDescriptors.isEmpty ? 0 : c.mDescriptors.count / 32, cols: c.mDescriptors.isEmpty ? 0 : 32,
                    c.mDescriptors)
            // BOW
            w.bow(kf.mBowVec)
            w.feat(kf.mFeatVec)
            // Pose relative to parent
            w.se3(kf.mTcp)
            // Scale
            w.int(c.mnScaleLevels)
            w.f32(c.mfScaleFactor)
            w.f32(c.mfLogScaleFactor)
            w.floats(c.mvScaleFactors)
            w.floats(c.mvLevelSigma2)
            w.floats(c.mvInvLevelSigma2)
            // Image bounds and calibration
            w.int(c.mnMinX); w.int(c.mnMinY); w.int(c.mnMaxX); w.int(c.mnMaxY)
            w.mat3(kf.mK_)
            // Pose
            w.se3(kf.mTcw)
            // MapPointsId associated to keypoints
            w.ints(kf.mvBackupMapPointsId)
            // Grid
            w.grid(kf.mGrid)
            // Connected KeyFrameWeight
            w.intMap(kf.mBackupConnectedKeyFrameIdWeights)
            // Spanning Tree and Loop Edges
            w.bool(kf.mbFirstConnection)
            w.int(kf.mBackupParentId)
            w.ints(kf.mvBackupChildrensId)
            w.ints(kf.mvBackupLoopEdgesId)
            w.ints(kf.mvBackupMergeEdgesId)
            // Bad flags
            w.bool(kf.mbNotErase)
            w.bool(kf.mbToBeErased)
            w.bool(kf.mbBad)
            // mHalfBaseline (F.mb / 2; the port drops the member, which only the viewer reads)
            w.f32(c.mb / 2)
            w.int(kf.mnOriginMapId)
            // Camera variables
            w.int(kf.mnBackupIdCamera)
            w.int(kf.mnBackupIdCamera2)
            // Fisheye variables
            w.ints(kf.mvLeftToRightMatch)
            w.ints(kf.mvRightToLeftMatch)
            w.int(c.NLeft)
            w.int(c.NRight)
            w.se3(kf.mTlr)
            w.keyPoints(c.mvKeysRight)
            w.grid(kf.mGridRight)
            // Inertial variables
            w.bias(kf.mImuBias)
            // mBackupImuPreintegrated is a member object in the C++ (default constructed if unused)
            writePreintegrated(kf.mBackupImuPreintegrated ?? IMU.Preintegrated(), &w)
            let calib = kf.mImuCalib
            w.se3(calib.mTcb)
            w.se3(calib.mTbc)
            w.floatsFixed(calib.Cov)
            w.floatsFixed(calib.CovWalk)
            w.bool(calib.mbIsSet)
            w.int(kf.mBackupPrevKFId)
            w.int(kf.mBackupNextKFId)
            w.bool(kf.bImu)
            w.vec3(kf.mVw)
            w.vec3(kf.mOwb)
            w.bool(kf.mbHasVelocity)
        }
    }

    private static func readKeyFrame(_ outer: inout AtlasReader) throws -> KeyFrame {
        var r = try outer.record("KFRM")
        var c = KeyFrame.Constants()
        let mnId = try r.int()
        c.mnFrameId = try r.int()
        c.mTimeStamp = try r.f64()
        c.mnGridCols = try r.int()
        c.mnGridRows = try r.int()
        c.mfGridElementWidthInv = try r.f32()
        c.mfGridElementHeightInv = try r.f32()
        let mfScale = try r.f32()
        c.fx = try r.f32(); c.fy = try r.f32(); c.invfx = try r.f32(); c.invfy = try r.f32()
        c.cx = try r.f32(); c.cy = try r.f32()
        c.mbf = try r.f32(); c.mb = try r.f32(); c.mThDepth = try r.f32()
        let distCoef = try r.matF32()
        c.N = try r.int()
        c.mvKeys = try r.keyPoints()
        c.mvKeysUn = try r.keyPoints()
        c.mvuRight = try r.floats()
        c.mvDepth = try r.floats()
        c.mDescriptors = try r.matU8()
        let bow = try r.bow()
        let feat = try r.feat()
        let tcp = try r.se3()
        c.mnScaleLevels = try r.int()
        c.mfScaleFactor = try r.f32()
        c.mfLogScaleFactor = try r.f32()
        c.mvScaleFactors = try r.floats()
        c.mvLevelSigma2 = try r.floats()
        c.mvInvLevelSigma2 = try r.floats()
        c.mnMinX = try r.int(); c.mnMinY = try r.int(); c.mnMaxX = try r.int(); c.mnMaxY = try r.int()
        let K = try r.mat3()
        let tcw = try r.se3()
        let backupMapPointsId = try r.ints()
        let grid = try r.grid()
        let weights = try r.intMap()
        let firstConnection = try r.bool()
        let parentId = try r.int()
        let childrensId = try r.ints()
        let loopEdgesId = try r.ints()
        let mergeEdgesId = try r.ints()
        let notErase = try r.bool()
        let toBeErased = try r.bool()
        let bad = try r.bool()
        _ = try r.f32()   // mHalfBaseline
        let originMapId = try r.int()
        let idCamera = try r.int()
        let idCamera2 = try r.int()
        let leftToRight = try r.ints()
        let rightToLeft = try r.ints()
        c.NLeft = try r.int()
        c.NRight = try r.int()
        let tlr = try r.se3()
        c.mvKeysRight = try r.keyPoints()
        let gridRight = try r.grid()
        let imuBias = try r.bias()
        let imuPre = try readPreintegrated(&r)
        var calib = IMU.Calib()
        calib.mTcb = try r.se3()
        calib.mTbc = try r.se3()
        calib.Cov = try r.floatsFixed(6)
        calib.CovWalk = try r.floatsFixed(6)
        calib.mbIsSet = try r.bool()
        let prevId = try r.int()
        let nextId = try r.int()
        let imu = try r.bool()
        let vw = try r.vec3()
        let owb = try r.vec3()
        let hasVelocity = try r.bool()

        // Consistency of what the keyframe indexes by N, so that a damaged file throws here and
        // does not trap later.
        guard c.N >= 0, c.N <= 1 << 24, c.mvKeys.count == c.N, c.mvKeysUn.count == c.N, backupMapPointsId.count == c.N,
              c.mDescriptors.count == c.N * 32, c.mvScaleFactors.count == c.mnScaleLevels,
              c.mvLevelSigma2.count == c.mnScaleLevels, c.mvInvLevelSigma2.count == c.mnScaleLevels else {
            throw AtlasFileError.corrupt("record KFRM \(mnId): sizes of the keypoint arrays do not match N")
        }

        let kf = KeyFrame(restoring: c)
        kf.mnId = mnId
        kf.mfScale = mfScale
        kf.mDistCoef = distCoef
        kf.mBowVec = bow
        kf.mFeatVec = feat
        kf.mTcp = tcp
        kf.mK_ = K
        kf.mTcw = tcw
        kf.mvBackupMapPointsId = backupMapPointsId
        kf.mGrid = grid
        kf.mBackupConnectedKeyFrameIdWeights = weights
        kf.mbFirstConnection = firstConnection
        kf.mBackupParentId = parentId
        kf.mvBackupChildrensId = childrensId
        kf.mvBackupLoopEdgesId = loopEdgesId
        kf.mvBackupMergeEdgesId = mergeEdgesId
        kf.mbNotErase = notErase
        kf.mbToBeErased = toBeErased
        kf.mbBad = bad
        kf.mnOriginMapId = originMapId
        kf.mnBackupIdCamera = idCamera
        kf.mnBackupIdCamera2 = idCamera2
        kf.mvLeftToRightMatch = leftToRight
        kf.mvRightToLeftMatch = rightToLeft
        kf.mTlr = tlr
        kf.mGridRight = gridRight
        kf.mImuBias = imuBias
        kf.mBackupImuPreintegrated = imuPre
        kf.mImuCalib = calib
        kf.mBackupPrevKFId = prevId
        kf.mBackupNextKFId = nextId
        kf.bImu = imu
        kf.mVw = vw
        kf.mOwb = owb
        kf.mbHasVelocity = hasVelocity
        return kf
    }
}
