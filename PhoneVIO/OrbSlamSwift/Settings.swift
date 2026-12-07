//
//  Settings.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's Settings (src/Settings.cc, include/Settings.h, commit 4452a3c) for
//  all six sensors: readParameter<float / int / string / cv::Mat>, the constructor in the C++ order,
//  readIMU, readORB, readViewer, readLoadAndSave, readOtherParameters (thFarPoints), and every getter
//  of Settings.h; readCamera1 (PinHole, Rectified, KannalaBrandt8), readCamera2, readImageInfo (with
//  the newWidth / newHeight resize of both cameras and the lapping areas), readRGBD and
//  precomputeRectificationMaps call the functions of SettingsStereo.swift / CVStereoRectify.swift.
//  Also the part of OpenCV 4.10's cv::FileStorage / cv::FileNode that reads these files
//  (modules/core/src/persistence_yml.cpp: YAMLParser::skipSpaces, parseKey, parseValue, parse;
//  persistence.cpp: FileStorage::Impl::open's format check, strtod / processSpecialDouble, FileNode's
//  type tests and conversions, operator[]; persistence_types.cpp: cv::read(FileNode, Mat) with
//  readRaw). The parser is a port of OpenCV's, not a generic YAML reader, so that a settings file
//  is accepted or rejected as by OpenCV and every value gets the same type and value: strtol base 0
//  (010 is octal 8, 0x1F is 31, an int is (int)strtol), strtod with .inf / .nan, "1E3" or "1.5x"
//  rejected, '#' inside an unquoted string kept, the first of duplicate keys found, "a:b" a key,
//  tabs rejected, the "%YAML" signature required (a BOM rejected by the parser), OpenCV's escape
//  handling in double-quoted strings. (int) of a real node is cvRound(double) as OpenCV compiles it
//  on arm64, (int)lrint. Checked against the C++ on 167 documents (scripts/oss_check/camera-imu).
//  The class itself (every member and getter, the camera ids, the rectification maps, the stops) is
//  checked bit for bit against ORB_SLAM3::Settings on 137 yaml cases of every sensor by
//  scripts/oss_check/cameras-settings.
//  Changes:
//  - a document that OpenCV rejects (its constructor throws a cv::Exception that ORB-SLAM3 does not
//    catch) sets FileStorage.parseError, and Settings stops with fatalError and that message;
//  - not ported: JSON / XML / gzip storage, base64 (!!binary) nodes, the "!<tag:...>" heading, matrices
//    other than one-channel "dt: f" / "dt: d" with rows and cols (they stop with a message);
//  - readParameter<cv::Mat> returns the Matrix4f that Converter::toSophus reads from the cv::Mat
//    with at<float> (FileStorageMat.toSophusView): for "dt: f" the values, for "dt: d" the same
//    float reinterpretations of the double bytes the C++ reads (IMU.T_b_c1 here, Stereo.T_c1_c2 in
//    SettingsStereo.swift);
//  - the class takes all six sensors (README.md E5, E11): readCamera1 (incl. KannalaBrandt8),
//    readCamera2, readImageInfo (stereo resize), readRGBD and precomputeRectificationMaps delegate to
//    the functions of SettingsStereo.swift / CVStereoRectify.swift, in the C++ order; readViewer is
//    read as in the C++ (the Viewer.* entries are required, as in ORB-SLAM3); the cv::Mat maps
//    M1l_ ... M2r_ are kept in rectification_ (SettingsRectification, with the stereoRectify outputs);
//    members the C++ leaves uninitialised for a sensor (calibration2_, b_, bf_, the IMU values for a
//    non-inertial sensor ...) are nil / 0 / identity; operator<< is out of scope;
//  - the messages of the C++ are kept: the cout progress lines on stdout, the cerr messages of
//    missing optional parameters on stderr, the exit(-1) messages as the text of fatalError;
//  - strings are decoded as UTF-8 (OpenCV keeps bytes; differs only for invalid UTF-8).
//  The class is ORB_SLAM3.Settings (not a top-level Settings): scripts/orb_check, which compiles
//  this folder, has a top-level struct Settings of its own.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  OpenCV (persistence: FileStorage, FileNode, the YAML parser): Apache 2 licence, Copyright (C)
//  2000-2024 Intel Corporation, Willow Garage, Itseez, OpenCV Foundation and contributors.
//

import Foundation
import simd

// MARK: - cv::FileStorage subset (OpenCV 4.10 persistence.cpp, persistence_yml.cpp)

/// Writes a line to std::cerr.
private func settingsCerr(_ message: String) {
    FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
}

/// The cv::Exception that OpenCV's YAML parser or cv::read(FileNode, Mat) throws (CV_PARSE_ERROR_CPP,
/// CV_Assert, CV_Error). ORB-SLAM3 does not catch it, so the C++ program terminates; the port's
/// Settings stops with fatalError and this message.
struct FileStorageError: Error {
    let message: String
}

/// cv::FileNode. The node types and their numbers are OpenCV's (FileNode::NONE ... MAP).
struct FileNode {
    static let NONE = 0, INT = 1, REAL = 2, STRING = 3, SEQ = 4, MAP = 5

    indirect enum Kind {
        case none
        /// the int as OpenCV stores it ((int)strtol, 32 bits)
        case int(Int)
        case real(Double)
        case string(String)
        case seq([FileNode])
        /// keys in file order; duplicates are kept, lookups return the first (FileNode::operator[])
        case map([(String, FileNode)])
    }
    var kind: Kind = .none
    /// false for FileNode() (fs == 0), the node a missing key gives.
    var exists = false

    init() {}
    init(_ kind: Kind) { self.kind = kind; exists = true }

    /// FileNode::type()
    func type() -> Int {
        switch kind {
        case .none: return FileNode.NONE
        case .int: return FileNode.INT
        case .real: return FileNode.REAL
        case .string: return FileNode.STRING
        case .seq: return FileNode.SEQ
        case .map: return FileNode.MAP
        }
    }
    /// FileNode::empty(): fs == 0, i.e. the node of a missing key.
    func empty() -> Bool { !exists }
    func isNone() -> Bool { type() == FileNode.NONE }
    func isInt() -> Bool { type() == FileNode.INT }
    func isReal() -> Bool { type() == FileNode.REAL }
    func isString() -> Bool { type() == FileNode.STRING }
    func isSeq() -> Bool { type() == FileNode.SEQ }
    func isMap() -> Bool { type() == FileNode.MAP }
    /// FileNode::size(): elements of a collection, 1 for a scalar, 0 for none.
    func size() -> Int {
        switch kind {
        case .none: return 0
        case .seq(let a): return a.count
        case .map(let a): return a.count
        default: return 1
        }
    }
    /// FileNode::operator double() / real(): 0 for an empty node, DBL_MAX for a non-number.
    func real() -> Double {
        if !exists { return 0 }
        switch kind {
        case .int(let i): return Double(i)
        case .real(let d): return d
        default: return Double.greatestFiniteMagnitude
        }
    }
    /// FileNode::operator int(): an int node's value, cvRound of a real one, INT_MAX otherwise, 0
    /// for an empty node.
    func toInt() -> Int {
        if !exists { return 0 }
        switch kind {
        case .int(let i): return i
        case .real(let d): return cvRoundToInt(d)   // (int)lrint (CppSupport.swift)
        default: return Int(Int32.max)
        }
    }
    /// FileNode::operator float(): 0 for an empty node, FLT_MAX for a non-number.
    func toFloat() -> Float {
        if !exists { return 0 }
        switch kind {
        case .int(let i): return Float(i)
        case .real(let d): return Float(d)
        default: return Float.greatestFiniteMagnitude
        }
    }
    /// FileNode::string(): the string of a string node, "" otherwise.
    func string() -> String {
        if case .string(let s) = kind { return s }
        return ""
    }
    /// FileNode::operator[](name): the first element of a map with that key; FileNode() if none.
    /// On a node that is not a map OpenCV fails CV_Assert(isMap()).
    func child(_ name: String) throws -> FileNode {
        if !exists { return FileNode() }
        guard case .map(let entries) = kind else {
            throw FileStorageError(message: "OpenCV(4.10.0) error: (-215:Assertion failed) isMap() in function 'operator[]'")
        }
        for (k, v) in entries where k == name { return v }
        return FileNode()
    }
    /// The elements FileNodeIterator visits: a sequence's or map's elements, a scalar itself.
    func elements() -> [FileNode] {
        switch kind {
        case .none: return []
        case .seq(let a): return a
        case .map(let a): return a.map { $0.1 }
        default: return [self]
        }
    }

    /// node.mat() (cv::read(const FileNode&, Mat&, const Mat&), persistence_types.cpp) as far as
    /// ORB-SLAM3 needs it: a 2-D matrix of one channel with dt "f" or "d" (other formats and the
    /// "sizes" form abort as not ported). The data come back as the bytes cv::Mat holds.
    func mat() throws -> FileStorageMat {
        if !exists { return FileStorageMat(rows: 0, cols: 0, elemSize: 4, bytes: []) }  // default Mat()
        let dt = try child("dt").string()
        if dt.isEmpty {
            throw FileStorageError(message: "OpenCV(4.10.0) error: (-215:Assertion failed) !dt.empty() in function 'read'")
        }
        let elemSize: Int
        switch dt {
        case "f", "1f": elemSize = 4
        case "d", "1d": elemSize = 8
        default:
            throw FileStorageError(message: "matrix element type dt: \(dt) is not supported by the Swift port (only f and d)")
        }
        let rowsNode = try child("rows")
        let rows = rowsNode.empty() ? -1 : rowsNode.toInt()
        if rows < 0 {
            throw FileStorageError(message: "a matrix without rows (the 'sizes' form) is not supported by the Swift port")
        }
        let colsNode = try child("cols")
        let cols = colsNode.empty() ? -1 : colsNode.toInt()
        if cols < 0 {
            throw FileStorageError(message: "OpenCV(4.10.0) error: (-215:Assertion failed) 0 <= _sizes[i] in function 'create'")
        }
        let dataNode = try child("data")
        if dataNode.empty() {
            throw FileStorageError(message: "OpenCV(4.10.0) error: (-215:Assertion failed) !data_node.empty() in function 'read'")
        }
        let elems = dataNode.elements()
        if elems.count != rows * cols {
            throw FileStorageError(message: "OpenCV(4.10.0) error: (-215:Assertion failed) nelems == m.total()*m.channels() in function 'read'")
        }
        // FileNodeIterator::readRaw: an int element is converted with (float) / (double), a real one
        // with (float) / as is; anything else is an error.
        var bytes: [UInt8] = []
        bytes.reserveCapacity(rows * cols * elemSize)
        for e in elems {
            let v: Double
            switch e.kind {
            case .int(let i): v = Double(i)
            case .real(let d): v = d
            default:
                throw FileStorageError(message: "OpenCV(4.10.0) error: (-2:Unspecified error) readRawData can only be used to read plain sequences of numbers in function 'readRaw'")
            }
            if elemSize == 4 {
                withUnsafeBytes(of: Float(v).bitPattern.littleEndian) { bytes.append(contentsOf: $0) }
            } else {
                withUnsafeBytes(of: v.bitPattern.littleEndian) { bytes.append(contentsOf: $0) }
            }
        }
        return FileStorageMat(rows: rows, cols: cols, elemSize: elemSize, bytes: bytes)
    }
}

/// The cv::Mat that FileNode::mat() returns (one channel, row-major, CV_32F or CV_64F).
struct FileStorageMat {
    let rows: Int
    let cols: Int
    let elemSize: Int
    let bytes: [UInt8]

    /// The float at byte offset `offset` (as cv::Mat::at<float> reads it, whatever the type).
    private func float(at offset: Int) -> Float? {
        if offset < 0 || offset + 4 > bytes.count { return nil }
        var u: UInt32 = 0
        for k in 0..<4 { u |= UInt32(bytes[offset + k]) << (8 * k) }
        return Float(bitPattern: u)
    }

    /// The 3x4 block that Converter::toSophus(const cv::Mat&) reads, as a Matrix4f with the last row
    /// (0, 0, 0, 1): T.rowRange(0,3).colRange(0,3).at<float>(r, c) at byte r*step + c*4, and
    /// T.rowRange(0,3).col(3).at<float>(r) at byte 3*elemSize + r*step (step = cols*elemSize).
    /// For a "dt: f" matrix these are its values; for "dt: d" they are the float reinterpretations
    /// of the double's bytes, exactly what the C++ reads. rowRange / colRange / col need rows >= 3
    /// and cols >= 4 (CV_Assert).
    func toSophusView() throws -> Matrix4f {
        if rows < 3 || cols < 4 {
            throw FileStorageError(message: "OpenCV(4.10.0) error: (-215:Assertion failed) the matrix must be at least 3x4 for Converter::toSophus")
        }
        let step = cols * elemSize
        var m = Matrix4f.identity
        for r in 0..<3 {
            for c in 0..<3 { m[r: r, c: c] = float(at: r * step + c * 4)! }
            m[r: r, c: 3] = float(at: 3 * elemSize + r * step)!
        }
        return m
    }
}

/// Port of OpenCV 4.10's YAMLParser (persistence_yml.cpp) over a line buffer, for what ORB-SLAM3's
/// settings files can contain: directives, comments, block maps and sequences, flow sequences and
/// maps, plain / quoted strings, ints and reals, explicit tags (!!opencv-matrix, !!str ...). The
/// structure follows the C++ (skipSpaces, parseKey, parseValue, parse) so that the same files are
/// accepted and rejected and every scalar gets the same type and value. Not ported: base64 binary
/// nodes (!!binary) and the YAML 1.2 "!<tag:...>" heading, which throw "not supported".
private struct YAMLParser {
    static let CV_FS_MAX_LEN = 4096

    /// the lines of the input, each with its line end
    let lines: [[UInt8]]
    var nextLine = 0
    /// the current line (fs->bufferStart() is index 0), followed by NUL bytes
    var buf: [UInt8] = []
    var eofFlag = false

    init(_ text: [UInt8]) {
        var ls: [[UInt8]] = []
        var cur: [UInt8] = []
        for b in text {
            cur.append(b)
            if b == 10 { ls.append(cur); cur = [] }
        }
        if !cur.isEmpty { ls.append(cur) }
        lines = ls
    }

    static func isprint(_ c: UInt8) -> Bool { c >= 32 }
    static func isalnum(_ c: UInt8) -> Bool { (c >= 48 && c <= 57) || (c >= 97 && c <= 122) || (c >= 65 && c <= 90) }
    static func isalpha(_ c: UInt8) -> Bool { (c >= 97 && c <= 122) || (c >= 65 && c <= 90) }
    static func isdigit(_ c: UInt8) -> Bool { c >= 48 && c <= 57 }

    func at(_ p: Int) -> UInt8 { p < buf.count ? buf[p] : 0 }

    func error(_ msg: String) -> FileStorageError {
        FileStorageError(message: "OpenCV(4.10.0) error: (-212:Parsing error) (\(nextLine)): \(msg)")
    }

    /// fs->gets(): the next line into the buffer; false at the end of the input. eof() as for a
    /// file (feof after fgets): set when a read runs into the end, i.e. at a last line without a
    /// line end or when no line is left.
    mutating func gets() -> Bool {
        if nextLine >= lines.count { eofFlag = true; return false }
        buf = lines[nextLine] + [0, 0, 0, 0]
        nextLine += 1
        if nextLine >= lines.count && lines[nextLine - 1].last != 10 { eofFlag = true }
        return true
    }

    /// YAMLParser::skipSpaces
    mutating func skipSpaces(_ p0: Int, _ min_indent: Int, _ max_comment_indent: Int) throws -> Int {
        var p = p0
        while true {
            while at(p) == 32 { p += 1 }
            let c = at(p)
            if c == UInt8(ascii: "#") {
                if p > max_comment_indent { return p }
                buf[p] = 0
            } else if YAMLParser.isprint(c) {
                if p < min_indent { throw error("Incorrect indentation") }
                break
            } else if c == 0 || c == 10 || c == 13 {
                if !gets() {
                    // emulate end of stream
                    buf = [46, 46, 46, 0, 0, 0, 0]
                    eofFlag = true
                    p = 0
                    break
                }
                p = 0
            } else {
                throw error(c == 9 ? "Tabs are prohibited in YAML!" : "Invalid character")
            }
        }
        return p
    }

    /// YAMLParser::parseKey: the key is everything up to the first ':' (trailing spaces removed).
    mutating func parseKey(_ p0: Int) throws -> (key: String, next: Int) {
        if at(p0) == UInt8(ascii: "-") { throw error("Key may not start with '-'") }
        var e = p0
        while YAMLParser.isprint(at(e)) && at(e) != UInt8(ascii: ":") { e += 1 }
        if at(e) != UInt8(ascii: ":") { throw error("Missing ':'") }
        let saveptr = e + 1
        var end = e
        while end > p0 && at(end - 1) == 32 { end -= 1 }
        // C++: do c = *--endptr; while (c == ' ');  ++endptr;  (it may run before ptr only if the
        // key is all blanks, which skipSpaces excludes)
        if end == p0 { throw error("An empty key") }
        return (String(decoding: buf[p0..<end], as: UTF8.self), saveptr)
    }

    /// strtol(ptr, &endptr, 0) / strtod(ptr, &endptr) on the buffer from p (C library, so the
    /// same digits are accepted as in the C++).
    func cNumber(_ p: Int, real: Bool) -> (value: Double, int: Int, end: Int) {
        var bytes = Array(buf[p...])
        if bytes.last != 0 { bytes.append(0) }
        return bytes.withUnsafeMutableBufferPointer { bp -> (Double, Int, Int) in
            let base = UnsafeMutableRawPointer(bp.baseAddress!).assumingMemoryBound(to: CChar.self)
            var endp: UnsafeMutablePointer<CChar>? = nil
            if real {
                let v = strtod(base, &endp)
                return (v, 0, endp! - base)
            } else {
                let v = strtol(base, &endp, 0)
                return (0, Int(Int32(truncatingIfNeeded: v)), endp! - base)
            }
        }
    }

    /// FileStorage::Impl::strtod: strtod with OpenCV's decimal-comma retry and the special values
    /// .inf / .nan (processSpecialDouble).
    mutating func fsStrtod(_ p: Int) throws -> (Double, Int) {
        var (fval, _, len) = cNumber(p, real: true)
        var endp = p + len
        if at(endp) == UInt8(ascii: ".") {
            let dot = endp
            buf[dot] = UInt8(ascii: ",")
            let (fval2, _, len2) = cNumber(p, real: true)
            buf[dot] = UInt8(ascii: ".")
            if p + len2 > dot { fval = fval2; endp = p + len2 } else { endp = dot }
        }
        if endp == p || YAMLParser.isalpha(at(endp)) {
            // processSpecialDouble
            var q = p
            var c = at(q)
            var inf_hi: UInt64 = 0x7ff0_0000
            if c == UInt8(ascii: "-") || c == UInt8(ascii: "+") {
                inf_hi = c == UInt8(ascii: "-") ? 0xfff0_0000 : 0x7ff0_0000
                q += 1
                c = at(q)
            }
            if c != UInt8(ascii: ".") { throw error("Bad format of floating-point constant") }
            func up(_ b: UInt8) -> UInt8 { (b >= 97 && b <= 122) ? b - 32 : b }
            if up(at(q + 1)) == UInt8(ascii: "I") && up(at(q + 2)) == UInt8(ascii: "N") && up(at(q + 3)) == UInt8(ascii: "F") {
                fval = Double(bitPattern: inf_hi << 32)
            } else if up(at(q + 1)) == UInt8(ascii: "N") && up(at(q + 2)) == UInt8(ascii: "A") && up(at(q + 3)) == UInt8(ascii: "N") {
                fval = Double(bitPattern: UInt64.max)
            } else {
                throw error("Bad format of floating-point constant")
            }
            endp = q + 4
        }
        return (fval, endp)
    }

    /// YAMLParser::parseValue
    mutating func parseValue(_ p0: Int, _ node: inout FileNode, _ min_indent: Int, _ is_parent_flow: Bool) throws -> Int {
        var p = p0
        var c = at(p), d = at(p + 1)
        var value_type = FileNode.NONE
        var is_user = false

        if c == UInt8(ascii: "!") {  // handle explicit type specification
            if d == UInt8(ascii: "!") || d == UInt8(ascii: "^") {
                p += 1
                is_user = true
            }
            if d == UInt8(ascii: "<") {
                throw FileStorageError(message: "YAML 1.2 type headings (!<...>) are not supported by the Swift port")
            }
            var e = p
            p += 1
            repeat { e += 1; d = at(e) } while YAMLParser.isprint(d) && d != 32
            let len = e - p
            if len == 0 { throw error("Empty type name") }
            let name = String(decoding: buf[p..<e], as: UTF8.self)
            if len == 3 && !is_user {
                if name == "str" { value_type = FileNode.STRING }
                else if name == "int" { value_type = FileNode.INT }
                else if name == "seq" { value_type = FileNode.SEQ }
                else if name == "map" { value_type = FileNode.MAP }
            } else if len == 5 && !is_user {
                if name == "float" { value_type = FileNode.REAL }
            } else if len == 6 && is_user {
                if name == "binary" { throw FileStorageError(message: "!!binary nodes are not supported by the Swift port") }
            }
            p = try skipSpaces(e, min_indent, Int.max)
            c = at(p)
            if !is_user {
                if value_type == FileNode.STRING && c != UInt8(ascii: "'") && c != UInt8(ascii: "\"") {
                    return try parsePlain(p, &node, min_indent, is_parent_flow, value_type)
                }
                if value_type == FileNode.INT { return try parseInt(p, &node) }
                if value_type == FileNode.REAL { return try parseReal(p, &node) }
            }
            // d keeps the character after the type name, as in the C++ (used by the number test)
        }

        if YAMLParser.isdigit(c) ||
            ((c == UInt8(ascii: "-") || c == UInt8(ascii: "+")) && (YAMLParser.isdigit(d) || d == UInt8(ascii: "."))) ||
            (c == UInt8(ascii: ".") && YAMLParser.isalnum(d)) {  // a number
            var e = p + ((c == UInt8(ascii: "-") || c == UInt8(ascii: "+")) ? 1 : 0)
            while YAMLParser.isdigit(at(e)) { e += 1 }
            if at(e) == UInt8(ascii: ".") || at(e) == UInt8(ascii: "e") {
                return try parseReal(p, &node)
            }
            return try parseInt(p, &node)
        } else if c == UInt8(ascii: "'") || c == UInt8(ascii: "\"") {  // an explicit string
            var out: [UInt8] = []
            if c == UInt8(ascii: "'") {
                while out.count < YAMLParser.CV_FS_MAX_LEN {
                    p += 1
                    c = at(p)
                    if YAMLParser.isalnum(c) || (c != UInt8(ascii: "'") && YAMLParser.isprint(c)) {
                        out.append(c)
                    } else if c == UInt8(ascii: "'") {
                        p += 1
                        c = at(p)
                        if c != UInt8(ascii: "'") { break }
                        out.append(c)
                    } else {
                        throw error("Invalid character")
                    }
                }
            } else {
                while out.count < YAMLParser.CV_FS_MAX_LEN {
                    p += 1
                    c = at(p)
                    if YAMLParser.isalnum(c) || (c != UInt8(ascii: "\\") && c != UInt8(ascii: "\"") && YAMLParser.isprint(c)) {
                        out.append(c)
                    } else if c == UInt8(ascii: "\"") {
                        p += 1
                        break
                    } else if c == UInt8(ascii: "\\") {
                        p += 1
                        d = at(p)
                        if d == UInt8(ascii: "'") || d == UInt8(ascii: "\"") || d == UInt8(ascii: "\\") {
                            out.append(d)
                        } else if d == UInt8(ascii: "n") {
                            out.append(10)
                        } else if d == UInt8(ascii: "r") {
                            out.append(13)
                        } else if d == UInt8(ascii: "t") {
                            out.append(9)
                        } else if d == UInt8(ascii: "x") || (YAMLParser.isdigit(d) && d < UInt8(ascii: "8")) {
                            // OpenCV reads the (at most) 3 - is_hex digits with the bases swapped
                            let is_hex = d == UInt8(ascii: "x") ? 1 : 0
                            let saved = at(p + 3)
                            if p + 3 < buf.count { buf[p + 3] = 0 }
                            var digits = Array(buf[(p + is_hex)...])
                            digits.append(0)
                            let (val, used) = digits.withUnsafeMutableBufferPointer { bp -> (Int, Int) in
                                let base = UnsafeMutableRawPointer(bp.baseAddress!).assumingMemoryBound(to: CChar.self)
                                var endp: UnsafeMutablePointer<CChar>? = nil
                                let v = strtol(base, &endp, is_hex == 1 ? 8 : 16)
                                return (Int(Int32(truncatingIfNeeded: v)), endp! - base)
                            }
                            if p + 3 < buf.count { buf[p + 3] = saved }
                            if used == 0 {
                                out.append(UInt8(ascii: "x"))
                            } else {
                                out.append(UInt8(truncatingIfNeeded: val))
                                p = p + is_hex + used
                            }
                        }
                        // any other escaped character is dropped
                    } else {
                        throw error("Invalid character")
                    }
                }
            }
            if out.count >= YAMLParser.CV_FS_MAX_LEN { throw error("Too long string literal") }
            node = FileNode(.string(String(decoding: out, as: UTF8.self)))
            return p
        } else if c == UInt8(ascii: "[") || c == UInt8(ascii: "{") {  // collection as a flow
            let new_min_indent = min_indent + (is_parent_flow ? 0 : 1)
            let isMap = c == UInt8(ascii: "{")
            let close = isMap ? UInt8(ascii: "}") : UInt8(ascii: "]")
            var seq: [FileNode] = []
            var map: [(String, FileNode)] = []
            var nelems = 0
            p += 1
            while true {
                p = try skipSpaces(p, new_min_indent, Int.max)
                if at(p) == UInt8(ascii: "}") || at(p) == UInt8(ascii: "]") {
                    if at(p) != close { throw error("The wrong closing bracket") }
                    p += 1
                    break
                }
                if nelems != 0 {
                    if at(p) != UInt8(ascii: ",") { throw error("Missing , between the elements") }
                    p = try skipSpaces(p + 1, new_min_indent, Int.max)
                }
                var elem = FileNode(.none)
                if isMap {
                    let (key, q) = try parseKey(p)
                    p = try skipSpaces(q, new_min_indent, Int.max)
                    p = try parseValue(p, &elem, new_min_indent, true)
                    map.append((key, elem))
                } else {
                    if at(p) == UInt8(ascii: "]") { break }
                    p = try parseValue(p, &elem, new_min_indent, true)
                    seq.append(elem)
                }
                nelems += 1
            }
            node = isMap ? FileNode(.map(map)) : FileNode(.seq(seq))
            return p
        } else {
            if is_parent_flow || c != UInt8(ascii: "-") {
                // implicit (one-line) string or nested block-style collection
                if !is_parent_flow {
                    if c == UInt8(ascii: "?") { throw error("Complex keys are not supported") }
                    if c == UInt8(ascii: "|") || c == UInt8(ascii: ">") { throw error("Multi-line text literals are not supported") }
                }
                return try parsePlain(p, &node, min_indent, is_parent_flow, value_type)
            }
            return try parseBlock(p, &node, isMap: false)
        }
    }

    /// force_int: (int)strtol(ptr, &endptr, 0)
    mutating func parseInt(_ p: Int, _ node: inout FileNode) throws -> Int {
        let (_, ival, len) = cNumber(p, real: false)
        if len == 0 { throw error("Invalid numeric value (inconsistent explicit type specification?)") }
        node = FileNode(.int(ival))
        return p + len
    }
    /// force_real: fs->strtod(ptr, &endptr)
    mutating func parseReal(_ p: Int, _ node: inout FileNode) throws -> Int {
        let (fval, e) = try fsStrtod(p)
        if e == p { throw error("Invalid numeric value (inconsistent explicit type specification?)") }
        node = FileNode(.real(fval))
        return e
    }

    /// force_string: a plain string up to ':' (block context) or ',' '}' ']' (flow context), or
    /// the start of a block map if it stops at ':'.
    mutating func parsePlain(_ p: Int, _ node: inout FileNode, _ min_indent: Int, _ is_parent_flow: Bool,
                             _ value_type: Int) throws -> Int {
        var e = p
        var c = at(e)
        while YAMLParser.isprint(c) &&
                (!is_parent_flow || (c != UInt8(ascii: ",") && c != UInt8(ascii: "}") && c != UInt8(ascii: "]"))) &&
                (is_parent_flow || c != UInt8(ascii: ":") || value_type == FileNode.STRING) {
            e += 1
            c = at(e)
        }
        if e == p { throw error("Invalid character") }
        if is_parent_flow || c != UInt8(ascii: ":") {
            var strEnd = e
            while strEnd - 1 > p && at(strEnd - 1) == 32 { strEnd -= 1 }
            node = FileNode(.string(String(decoding: buf[p..<strEnd], as: UTF8.self)))
            return e
        }
        return try parseBlock(p, &node, isMap: true)
    }

    /// The block-style collection part of parseValue (a map of "key: value" lines or a sequence of
    /// "- value" lines at the indentation of p).
    mutating func parseBlock(_ p0: Int, _ node: inout FileNode, isMap: Bool) throws -> Int {
        var p = p0
        let indent = p
        var seq: [FileNode] = []
        var map: [(String, FileNode)] = []
        while true {
            var elem = FileNode(.none)
            var key = ""
            if isMap {
                (key, p) = try parseKey(p)
            } else {
                let c = at(p)
                p += 1
                if c != UInt8(ascii: "-") { throw error("Block sequence elements must be preceded with '-'") }
            }
            p = try skipSpaces(p, indent + 1, Int.max)
            p = try parseValue(p, &elem, indent + 1, false)
            if isMap { map.append((key, elem)) } else { seq.append(elem) }
            p = try skipSpaces(p, 0, Int.max)
            if p != indent {
                if p < indent { break }
                throw error("Incorrect indentation")
            }
            if at(p) == 46 && at(p + 1) == 46 && at(p + 2) == 46 { break }  // "..."
        }
        node = isMap ? FileNode(.map(map)) : FileNode(.seq(seq))
        return p
    }

    /// YAMLParser::parse: the root collections of the streams; the first one is returned (root()).
    mutating func parse() throws -> FileNode {
        var first = true
        var root: FileNode? = nil
        var p = 0
        _ = gets()
        if lines.isEmpty { buf = [0, 0, 0, 0] }
        while true {
            // 0. skip leading comments and directives and ...
            // 1. reach the first item
            var reached = false
            while true {
                p = try skipSpaces(p, 0, Int.max)
                let c = at(p)
                if c == 0 { break }
                if c == UInt8(ascii: "%") {
                    let line = Array(buf[p...])
                    if line.starts(with: Array("%YAML".utf8)) && !line.starts(with: Array("%YAML:1.".utf8)) &&
                        !line.starts(with: Array("%YAML 1.".utf8)) {
                        throw error("Unsupported YAML version (it must be 1.x)")
                    }
                    buf[p] = 0
                } else if c == UInt8(ascii: "-") {
                    if at(p + 1) == 45 && at(p + 2) == 45 {
                        p += 3
                        reached = true
                        break
                    } else if first {
                        reached = true
                        break
                    }
                    // the C++ loops forever here; the port stops with an error instead
                    throw error("Invalid or unsupported syntax")
                } else if YAMLParser.isalnum(c) || c == UInt8(ascii: "_") {
                    if !first { throw error("The YAML streams must start with '---', except the first one") }
                    reached = true
                    break
                } else if eofFlag {
                    reached = true
                    break
                } else {
                    throw error("Invalid or unsupported syntax")
                }
            }
            if !reached && at(p) == 0 { break }
            p = try skipSpaces(p, 0, Int.max)
            if at(p) == 0 { break }
            if !(at(p) == 46 && at(p + 1) == 46 && at(p + 2) == 46) {
                // 2. parse the collection
                var rootNode = FileNode(.none)
                p = try parseValue(p, &rootNode, 0, false)
                if !rootNode.isMap() && !rootNode.isSeq() {
                    throw error("Only collections as YAML streams are supported by this parser")
                }
                if root == nil { root = rootNode }
                // 3. parse until the end of file or next collection
                p = try skipSpaces(p, 0, Int.max)
            }
            if eofFlag { break }
            p += 3
            first = false
        }
        return root ?? FileNode()
    }
}

/// cv::FileStorage(source, FileStorage::READ), YAML only. The constructor never stops the program:
/// a file that cannot be read gives isOpened() == false (as in OpenCV), a document that OpenCV's
/// parser rejects sets parseError (OpenCV throws a cv::Exception from its constructor).
final class FileStorage {
    private(set) var root = FileNode()
    private(set) var opened = false
    /// The message of the cv::Exception the C++ constructor would throw; nil if it parses.
    private(set) var parseError: String? = nil

    /// FileStorage(filename, READ)
    convenience init(_ path: String) {
        guard let data = FileManager.default.contents(atPath: path) else {
            self.init()
            return
        }
        self.init(bytes: [UInt8](data))
    }
    /// FileStorage(text, READ | MEMORY)
    convenience init(text: String) {
        self.init(bytes: Array(text.utf8))
    }
    private init() {}
    private init(bytes: [UInt8]) {
        // FileStorage::Impl::open: the format signature is looked for after a UTF-8 BOM
        // (cv_skip_BOM), but the parser then reads the file from its first byte, BOM included
        // (so OpenCV rejects a file with a BOM: "Invalid or unsupported syntax").
        var b = bytes
        if b.starts(with: [0xEF, 0xBB, 0xBF]) { b.removeFirst(3) }
        if b.isEmpty {
            parseError = "OpenCV(4.10.0) error: (-5:Bad argument) Input file is invalid in function 'open'"
            return
        }
        if !b.starts(with: Array("%YAML".utf8)) {
            parseError = "OpenCV(4.10.0) error: (-5:Bad argument) Unsupported file storage format in function 'open'" +
                " (only YAML is ported)"
            return
        }
        var parser = YAMLParser(bytes)
        do {
            root = try parser.parse()
            opened = true
        } catch let e as FileStorageError {
            parseError = e.message
        } catch {
            parseError = "\(error)"
        }
    }
    func isOpened() -> Bool { opened }
    /// fs[name]: root()[name]; an empty node if the key is missing.
    subscript(_ name: String) -> FileNode {
        if !opened { return FileNode() }
        do { return try root.child(name) } catch let e as FileStorageError { fatalError(e.message) } catch { fatalError("\(error)") }
    }
    /// The top-level keys in file order (root().keys()).
    func keys() -> [String] {
        if case .map(let entries) = root.kind { return entries.map { $0.0 } }
        return []
    }
}

// MARK: - Settings

/// namespace ORB_SLAM3, used only where a plain Swift name would collide with a name in the
/// tools that compile this folder (scripts/orb_check declares its own `Settings`).
enum ORB_SLAM3 {}

extension ORB_SLAM3 {
/// ORB_SLAM3::Settings
final class Settings {
    enum CameraType: Int {
        case PinHole = 0, Rectified = 1, KannalaBrandt = 2
    }

    var sensor_: Int
    var cameraType_: CameraType = .PinHole
    var calibration1_: GeometricCamera?
    var originalCalib1_: GeometricCamera?
    var vPinHoleDistorsion1_: [Float] = []
    var originalImSize_: (width: Int, height: Int) = (0, 0)
    var newImSize_: (width: Int, height: Int) = (0, 0)
    var fps_: Float = 0
    var bRGB_: Bool = false
    var bNeedToUndistort_: Bool = false
    var bNeedToRectify_: Bool = false
    var bNeedToResize1_: Bool = false

    var noiseGyro_: Float = 0, noiseAcc_: Float = 0
    var gyroWalk_: Float = 0, accWalk_: Float = 0
    var imuFrequency_: Float = 0
    var Tbc_ = Sophus.SE3f()
    var insertKFsWhenLost_: Bool = true

    var nFeatures_: Int = 0
    var scaleFactor_: Float = 0
    var nLevels_: Int = 0
    var initThFAST_: Int = 0, minThFAST_: Int = 0

    var sLoadFrom_: String = ""
    var sSaveto_: String = ""
    var thFarPoints_: Float = 0

    // Stereo / RGB-D / fisheye members (E1-E5, E11; read by SettingsStereo.swift's readers once the
    // constructor takes all six sensors). 0 / nil / identity until then, as for the monocular sensors.
    var calibration2_: GeometricCamera?
    var originalCalib2_: GeometricCamera?
    var vPinHoleDistorsion2_: [Float] = []
    var bNeedToResize2_: Bool = false
    var Tlr_ = Sophus.SE3f()
    var b_: Float = 0
    var bf_: Float = 0
    var thDepth_: Float = 0
    var depthMapFactor_: Float = 0
    /// cv::Mat M1l_, M2l_, M1r_, M2r_: the rectification maps (bNeedToRectify_)
    var rectification_: SettingsRectification?
    // Viewer (readViewer; E13a)
    var keyFrameSize_: Float = 0, keyFrameLineWidth_: Float = 0, graphLineWidth_: Float = 0
    var pointSize_: Float = 0, cameraSize_: Float = 0, cameraLineWidth_: Float = 0
    var viewPointX_: Float = 0, viewPointY_: Float = 0, viewPointZ_: Float = 0, viewPointF_: Float = 0
    var imageViewerScale_: Float = 1

    /// Settings(configFile, sensor): reads everything for all six sensors (System::eSensor raw
    /// values MONOCULAR = 0, STEREO = 1, RGBD = 2, IMU_MONOCULAR = 3, IMU_STEREO = 4, IMU_RGBD = 5), in
    /// the C++ order; aborts (fatalError) like the C++ exit(-1) when a required parameter is missing.
    /// The stereo, RGB-D and fisheye readers are in SettingsStereo.swift.
    init(_ configFile: String, _ sensor: Int) {
        sensor_ = sensor
        precondition(sensor >= 0 && sensor <= 5, "Settings: unknown sensor \(sensor)")

        // Open settings file
        let fSettings = FileStorage(configFile)
        if let message = fSettings.parseError {
            // cv::FileStorage's constructor throws; ORB-SLAM3 does not catch the exception.
            fatalError(message)
        }
        if !fSettings.isOpened() {
            fatalError("[ERROR]: could not open configuration file at: \(configFile)\nAborting...")
        } else {
            print("Loading settings from \(configFile)")
        }

        // Read first camera
        readCamera1(fSettings)
        print("\t-Loaded camera 1")

        // Read second camera if stereo (not rectified)
        if sensor_ == 1 || sensor_ == 4 {
            readCamera2(fSettings)
            print("\t-Loaded camera 2")
        }

        // Read image info
        readImageInfo(fSettings)
        print("\t-Loaded image info")

        if sensor_ == 3 || sensor_ == 4 || sensor_ == 5 {
            readIMU(fSettings)
            print("\t-Loaded IMU calibration")
        }

        if sensor_ == 2 || sensor_ == 5 {
            readRGBD(fSettings)
            print("\t-Loaded RGB-D calibration")
        }

        readORB(fSettings)
        print("\t-Loaded ORB settings")
        readViewer(fSettings)
        print("\t-Loaded viewer settings")
        readLoadAndSave(fSettings)
        print("\t-Loaded Atlas settings")
        readOtherParameters(fSettings)
        print("\t-Loaded misc parameters")

        if bNeedToRectify_ {
            precomputeRectificationMaps()
            print("\t-Computed rectification maps")
        }

        print("----------------------------------")
    }

    // Private readers (Settings.cc).

    /// Settings::readParameter<float>
    func readParameterFloat(_ fSettings: FileStorage, _ name: String, _ found: inout Bool, _ required: Bool = true) -> Float {
        let node = fSettings[name]
        if node.empty() {
            if required {
                fatalError("\(name) required parameter does not exist, aborting...")
            } else {
                settingsCerr("\(name) optional parameter does not exist...")
                found = false
                return 0.0
            }
        } else if !node.isReal() {
            fatalError("\(name) parameter must be a real number, aborting...")
        } else {
            found = true
            return Float(node.real())
        }
    }
    /// Settings::readParameter<int>
    func readParameterInt(_ fSettings: FileStorage, _ name: String, _ found: inout Bool, _ required: Bool = true) -> Int {
        let node = fSettings[name]
        if node.empty() {
            if required {
                fatalError("\(name) required parameter does not exist, aborting...")
            } else {
                settingsCerr("\(name) optional parameter does not exist...")
                found = false
                return 0
            }
        } else if !node.isInt() {
            fatalError("\(name) parameter must be an integer number, aborting...")
        } else {
            found = true
            return node.toInt()
        }
    }
    /// Settings::readParameter<string>
    func readParameterString(_ fSettings: FileStorage, _ name: String, _ found: inout Bool, _ required: Bool = true) -> String {
        let node = fSettings[name]
        if node.empty() {
            if required {
                fatalError("\(name) required parameter does not exist, aborting...")
            } else {
                settingsCerr("\(name) optional parameter does not exist...")
                found = false
                return String()
            }
        } else if !node.isString() {
            fatalError("\(name) parameter must be a string, aborting...")
        } else {
            found = true
            return node.string()
        }
    }
    /// Settings::readParameter<cv::Mat> followed by Converter::toSophus's reads, for IMU.T_b_c1 (the
    /// only matrix ORB-SLAM3's monocular settings read): node.mat() as OpenCV reads it, returned as
    /// the Matrix4f of what toSophus reads with at<float> (FileStorageMat.toSophusView; for "dt: f"
    /// simply the matrix). An optional matrix that is missing returns the identity (the C++ returns
    /// an empty cv::Mat, which toSophus could not read either).
    func readParameterMat(_ fSettings: FileStorage, _ name: String, _ found: inout Bool, _ required: Bool = true) -> Matrix4f {
        let node = fSettings[name]
        if node.empty() {
            if required {
                fatalError("\(name) required parameter does not exist, aborting...")
            } else {
                settingsCerr("\(name) optional parameter does not exist...")
                found = false
                return Matrix4f.identity
            }
        } else {
            found = true
            do {
                return try node.mat().toSophusView()
            } catch let e as FileStorageError {
                fatalError("\(name): \(e.message)")
            } catch {
                fatalError("\(name): \(error)")
            }
        }
    }

    /// Settings::readCamera1 (PinHole, Rectified and KannalaBrandt8): settingsReadCamera1 in
    /// SettingsStereo.swift, stored in the members.
    func readCamera1(_ fSettings: FileStorage) {
        let r = settingsReadCamera1(fSettings, sensor_)
        cameraType_ = r.cameraType
        calibration1_ = r.calibration1
        originalCalib1_ = r.originalCalib1
        vPinHoleDistorsion1_ = r.vPinHoleDistorsion1
        bNeedToUndistort_ = r.bNeedToUndistort
    }

    /// Settings::readCamera2 (STEREO and IMU_STEREO).
    func readCamera2(_ fSettings: FileStorage) {
        let r = settingsReadCamera2(fSettings, cameraType_, calibration1_!)
        bNeedToRectify_ = r.bNeedToRectify
        calibration2_ = r.calibration2
        originalCalib2_ = r.originalCalib2
        vPinHoleDistorsion2_ = r.vPinHoleDistorsion2
        Tlr_ = r.Tlr
        b_ = r.b
        bf_ = r.bf
        thDepth_ = r.thDepth
    }

    /// Settings::readImageInfo (with the stereo branches of the resize; the camera objects are
    /// scaled in place, as the C++ does through its pointers).
    func readImageInfo(_ fSettings: FileStorage) {
        let r = settingsReadImageInfo(fSettings, sensor_, cameraType_, bNeedToRectify_, calibration1_!, calibration2_)
        originalImSize_ = r.originalImSize
        newImSize_ = r.newImSize
        bNeedToResize1_ = r.bNeedToResize1
        fps_ = r.fps
        bRGB_ = r.bRGB
    }

    /// Settings::readRGBD (RGBD and IMU_RGBD).
    func readRGBD(_ fSettings: FileStorage) {
        let r = settingsReadRGBD(fSettings, calibration1_!)
        depthMapFactor_ = r.depthMapFactor
        thDepth_ = r.thDepth
        b_ = r.b
        bf_ = r.bf
    }

    /// Settings::readViewer
    func readViewer(_ fSettings: FileStorage) {
        var found = false
        keyFrameSize_ = readParameterFloat(fSettings, "Viewer.KeyFrameSize", &found)
        keyFrameLineWidth_ = readParameterFloat(fSettings, "Viewer.KeyFrameLineWidth", &found)
        graphLineWidth_ = readParameterFloat(fSettings, "Viewer.GraphLineWidth", &found)
        pointSize_ = readParameterFloat(fSettings, "Viewer.PointSize", &found)
        cameraSize_ = readParameterFloat(fSettings, "Viewer.CameraSize", &found)
        cameraLineWidth_ = readParameterFloat(fSettings, "Viewer.CameraLineWidth", &found)
        viewPointX_ = readParameterFloat(fSettings, "Viewer.ViewpointX", &found)
        viewPointY_ = readParameterFloat(fSettings, "Viewer.ViewpointY", &found)
        viewPointZ_ = readParameterFloat(fSettings, "Viewer.ViewpointZ", &found)
        viewPointF_ = readParameterFloat(fSettings, "Viewer.ViewpointF", &found)
        imageViewerScale_ = readParameterFloat(fSettings, "Viewer.imageViewScale", &found, false)

        if !found {
            imageViewerScale_ = 1.0
        }
    }

    /// Settings::precomputeRectificationMaps (STEREO / IMU_STEREO with a PinHole camera pair).
    /// calibration1_'s fx, fy, cx, cy become the rectified ones, bf_ and (IMU_STEREO) Tbc_ are updated.
    func precomputeRectificationMaps() {
        let r = settingsPrecomputeRectificationMaps(sensor_, calibration1_!, calibration2_!, vPinHoleDistorsion1_,
                                                    vPinHoleDistorsion2_, Tlr_, newImSize_, b_, Tbc_)
        bf_ = r.bf
        Tbc_ = r.Tbc
        rectification_ = r
    }

    /// Settings::readIMU
    func readIMU(_ fSettings: FileStorage) {
        var found = false
        noiseGyro_ = readParameterFloat(fSettings, "IMU.NoiseGyro", &found)
        noiseAcc_ = readParameterFloat(fSettings, "IMU.NoiseAcc", &found)
        gyroWalk_ = readParameterFloat(fSettings, "IMU.GyroWalk", &found)
        accWalk_ = readParameterFloat(fSettings, "IMU.AccWalk", &found)
        imuFrequency_ = readParameterFloat(fSettings, "IMU.Frequency", &found)

        let cvTbc = readParameterMat(fSettings, "IMU.T_b_c1", &found)
        Tbc_ = Converter.toSophus(cvTbc)

        _ = readParameterInt(fSettings, "IMU.InsertKFsWhenLost", &found, false)
        if found {
            insertKFsWhenLost_ = readParameterInt(fSettings, "IMU.InsertKFsWhenLost", &found, false) != 0
        } else {
            insertKFsWhenLost_ = true
        }
    }

    /// Settings::readORB
    func readORB(_ fSettings: FileStorage) {
        var found = false

        nFeatures_ = readParameterInt(fSettings, "ORBextractor.nFeatures", &found)
        scaleFactor_ = readParameterFloat(fSettings, "ORBextractor.scaleFactor", &found)
        nLevels_ = readParameterInt(fSettings, "ORBextractor.nLevels", &found)
        initThFAST_ = readParameterInt(fSettings, "ORBextractor.iniThFAST", &found)
        minThFAST_ = readParameterInt(fSettings, "ORBextractor.minThFAST", &found)
    }

    /// Settings::readLoadAndSave
    func readLoadAndSave(_ fSettings: FileStorage) {
        var found = false

        sLoadFrom_ = readParameterString(fSettings, "System.LoadAtlasFromFile", &found, false)
        sSaveto_ = readParameterString(fSettings, "System.SaveAtlasToFile", &found, false)
    }

    /// Settings::readOtherParameters
    func readOtherParameters(_ fSettings: FileStorage) {
        var found = false

        thFarPoints_ = readParameterFloat(fSettings, "System.thFarPoints", &found, false)
    }

    // Getters (Settings.h).
    func cameraType() -> CameraType { cameraType_ }
    func camera1() -> GeometricCamera? { calibration1_ }
    func camera1DistortionCoef() -> [Float] { vPinHoleDistorsion1_ }
    func needToUndistort() -> Bool { bNeedToUndistort_ }
    func newImSize() -> (width: Int, height: Int) { newImSize_ }
    func fps() -> Float { fps_ }
    func rgb() -> Bool { bRGB_ }
    func needToResize() -> Bool { bNeedToResize1_ }
    func needToRectify() -> Bool { bNeedToRectify_ }
    func noiseGyro() -> Float { noiseGyro_ }
    func noiseAcc() -> Float { noiseAcc_ }
    func gyroWalk() -> Float { gyroWalk_ }
    func accWalk() -> Float { accWalk_ }
    func imuFrequency() -> Float { imuFrequency_ }
    func Tbc() -> Sophus.SE3f { Tbc_ }
    func insertKFsWhenLost() -> Bool { insertKFsWhenLost_ }
    func nFeatures() -> Int { nFeatures_ }
    func nLevels() -> Int { nLevels_ }
    func initThFAST() -> Float { Float(initThFAST_) }
    func minThFAST() -> Float { Float(minThFAST_) }
    func scaleFactor() -> Float { scaleFactor_ }
    func atlasLoadFile() -> String { sLoadFrom_ }
    func atlasSaveFile() -> String { sSaveto_ }
    func thFarPoints() -> Float { thFarPoints_ }

    // Second camera, RGB-D and viewer getters (Settings.h)
    func camera2() -> GeometricCamera? { calibration2_ }
    func camera2DistortionCoef() -> [Float] { settingsCamera2DistortionCoef(vPinHoleDistorsion1_, vPinHoleDistorsion2_) }
    func Tlr() -> Sophus.SE3f { Tlr_ }
    func bf() -> Float { bf_ }
    func b() -> Float { b_ }
    func thDepth() -> Float { thDepth_ }
    func depthMapFactor() -> Float { depthMapFactor_ }
    func rectification() -> SettingsRectification? { rectification_ }
    /// cv::Mat M1l() ... M2r(): the rectification maps; an empty map (0 x 0, as the C++'s empty
    /// cv::Mat) when the settings do not rectify.
    func M1l() -> CVFloatMap { rectification_?.M1l ?? CVFloatMap(width: 0, height: 0, data: []) }
    func M2l() -> CVFloatMap { rectification_?.M2l ?? CVFloatMap(width: 0, height: 0, data: []) }
    func M1r() -> CVFloatMap { rectification_?.M1r ?? CVFloatMap(width: 0, height: 0, data: []) }
    func M2r() -> CVFloatMap { rectification_?.M2r ?? CVFloatMap(width: 0, height: 0, data: []) }
    func keyFrameSize() -> Float { keyFrameSize_ }
    func keyFrameLineWidth() -> Float { keyFrameLineWidth_ }
    func graphLineWidth() -> Float { graphLineWidth_ }
    func pointSize() -> Float { pointSize_ }
    func cameraSize() -> Float { cameraSize_ }
    func cameraLineWidth() -> Float { cameraLineWidth_ }
    func viewPointX() -> Float { viewPointX_ }
    func viewPointY() -> Float { viewPointY_ }
    func viewPointZ() -> Float { viewPointZ_ }
    func viewPointF() -> Float { viewPointF_ }
    func imageViewerScale() -> Float { imageViewerScale_ }
}
}
