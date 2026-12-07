//
//  ROSCDR.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge)
//
//  The byte format ROS 2 messages travel in: CDR, little endian, XCDR1 (plain CDR) as
//  ROS 2's rmw layers (Fast DDS, Cyclone) write it, with the 4-byte encapsulation header
//  00 01 00 00 (CDR_LE). The same bytes go into ROS 2 bags (MCAP, encoding "cdr") and over
//  the Foxglove WebSocket protocol. New code, written from the OMG CDR rules; no ROS code.
//
//  Rules used: every primitive is aligned to its own size (float64 and int64 to 8),
//  counted from the first byte after the encapsulation header; a string is a uint32 length
//  that counts the closing NUL, then the bytes, then NUL; a sequence (T[]) is a uint32
//  count, then the elements; a fixed array (T[n]) is the n elements without a count;
//  structs are their fields in order, with no padding of their own.
//

import Foundation

/// Writes one CDR message. Start with `CDRWriter()`, write the fields in order, take `data`.
struct CDRWriter {
    /// The encapsulation header followed by the body.
    private(set) var bytes: [UInt8]

    init(capacity: Int = 256) {
        bytes = [0x00, 0x01, 0x00, 0x00]  // CDR_LE, options 0
        bytes.reserveCapacity(capacity + 4)
    }

    var data: Data { Data(bytes) }

    /// Position in the body (alignment origin is the byte after the header).
    var bodyCount: Int { bytes.count - 4 }

    mutating func align(_ n: Int) {
        let rem = bodyCount % n
        if rem != 0 { bytes.append(contentsOf: repeatElement(0, count: n - rem)) }
    }

    private mutating func appendLE<T: FixedWidthInteger>(_ v: T) {
        align(MemoryLayout<T>.size)
        withUnsafeBytes(of: v.littleEndian) { bytes.append(contentsOf: $0) }
    }

    mutating func uint8(_ v: UInt8) { bytes.append(v) }
    mutating func int8(_ v: Int8) { bytes.append(UInt8(bitPattern: v)) }
    mutating func bool(_ v: Bool) { bytes.append(v ? 1 : 0) }
    mutating func uint16(_ v: UInt16) { appendLE(v) }
    mutating func int16(_ v: Int16) { appendLE(v) }
    mutating func uint32(_ v: UInt32) { appendLE(v) }
    mutating func int32(_ v: Int32) { appendLE(v) }
    mutating func uint64(_ v: UInt64) { appendLE(v) }
    mutating func int64(_ v: Int64) { appendLE(v) }
    mutating func float32(_ v: Float) { appendLE(v.bitPattern) }
    mutating func float64(_ v: Double) { appendLE(v.bitPattern) }

    mutating func string(_ s: String) {
        let utf8 = Array(s.utf8)
        uint32(UInt32(utf8.count + 1))
        bytes.append(contentsOf: utf8)
        bytes.append(0)
    }

    /// uint8[] (also used for byte blobs: image data, point cloud data).
    mutating func uint8Sequence<C: Collection>(_ v: C) where C.Element == UInt8 {
        uint32(UInt32(v.count))
        bytes.append(contentsOf: v)
    }

    mutating func uint8Sequence(_ v: Data) {
        uint32(UInt32(v.count))
        bytes.append(contentsOf: v)
    }

    /// float64[] with a count.
    mutating func float64Sequence(_ v: [Double]) {
        uint32(UInt32(v.count))
        for x in v { float64(x) }
    }

    /// float64[n]: exactly n values, no count. Missing values are written as 0.
    mutating func float64Array(_ v: [Double], count n: Int) {
        precondition(v.count <= n, "float64[\(n)] given \(v.count) values")
        for i in 0..<n { float64(i < v.count ? v[i] : 0) }
    }

    /// A sequence of structs: the count, then each element written by `body`.
    mutating func sequence<T>(_ v: [T], _ body: (inout CDRWriter, T) -> Void) {
        uint32(UInt32(v.count))
        for e in v { body(&self, e) }
    }
}
