//
//  MCAPWriter.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge)
//
//  Writes MCAP files (https://mcap.dev/spec, format version 0), the storage format of ROS 2
//  bags since Iron and the file format Foxglove opens. New code, written from the spec.
//
//  Layout written: magic, Header, then the data section: Schema and Channel records (outside
//  chunks), Chunk records (uncompressed) each followed by its Message Index records; Data End
//  with the CRC-32 of everything before it (from the first magic byte on); the summary section
//  (Schema, Channel, Statistics, Chunk Index records), Summary Offset records, Footer, magic.
//  With `chunked = false` the Message records go straight into the data section and the
//  summary has no Chunk Index records.
//
//  Chunks are not compressed: MCAP allows only lz4 (frame format) and zstd, and neither is in
//  Apple's frameworks. Images are JPEG already, so little would be gained.
//

import Foundation

/// CRC-32 (ISO-HDLC, as zlib: reflected polynomial 0xEDB88320, start and final xor 0xFFFFFFFF).
struct CRC32 {
    private static let table: [UInt32] = (0..<256).map { i -> UInt32 in
        var c = UInt32(i)
        for _ in 0..<8 { c = (c & 1) != 0 ? (0xEDB8_8320 ^ (c >> 1)) : (c >> 1) }
        return c
    }

    private var state: UInt32 = 0xFFFF_FFFF

    mutating func update<C: Collection>(_ bytes: C) where C.Element == UInt8 {
        var c = state
        Self.table.withUnsafeBufferPointer { t in
            for b in bytes { c = t[Int((c ^ UInt32(b)) & 0xFF)] ^ (c >> 8) }
        }
        state = c
    }

    var value: UInt32 { state ^ 0xFFFF_FFFF }

    static func of<C: Collection>(_ bytes: C) -> UInt32 where C.Element == UInt8 {
        var c = CRC32()
        c.update(bytes)
        return c.value
    }
}

/// Little-endian field writers for MCAP records.
private extension Array where Element == UInt8 {
    mutating func u8(_ v: UInt8) { append(v) }
    mutating func u16(_ v: UInt16) { Swift.withUnsafeBytes(of: v.littleEndian) { append(contentsOf: $0) } }
    mutating func u32(_ v: UInt32) { Swift.withUnsafeBytes(of: v.littleEndian) { append(contentsOf: $0) } }
    mutating func u64(_ v: UInt64) { Swift.withUnsafeBytes(of: v.littleEndian) { append(contentsOf: $0) } }
    mutating func str(_ s: String) { let b = Array(s.utf8); u32(UInt32(b.count)); append(contentsOf: b) }
    mutating func bytes32<C: Collection>(_ b: C) where C.Element == UInt8 { u32(UInt32(b.count)); append(contentsOf: b) }
    /// A record: opcode, uint64 content length, content.
    mutating func record(_ op: UInt8, _ content: [UInt8]) { u8(op); u64(UInt64(content.count)); append(contentsOf: content) }
}

enum MCAPError: Error, CustomStringConvertible {
    case cannotCreate(URL)
    case closed
    case unknownChannel(UInt16)

    var description: String {
        switch self {
        case .cannotCreate(let u): return "cannot create \(u.path)"
        case .closed: return "the MCAP writer is closed"
        case .unknownChannel(let c): return "no channel \(c)"
        }
    }
}

final class MCAPWriter {
    enum Op {
        static let header: UInt8 = 0x01, footer: UInt8 = 0x02, schema: UInt8 = 0x03, channel: UInt8 = 0x04
        static let message: UInt8 = 0x05, chunk: UInt8 = 0x06, messageIndex: UInt8 = 0x07, chunkIndex: UInt8 = 0x08
        static let statistics: UInt8 = 0x0B, summaryOffset: UInt8 = 0x0E, dataEnd: UInt8 = 0x0F
    }
    static let magic: [UInt8] = [0x89, 0x4D, 0x43, 0x41, 0x50, 0x30, 0x0D, 0x0A]  // \x89 MCAP0 \r \n

    struct Options {
        var profile = "ros2"
        var library = "PhoneVIO ROSBridge"
        var chunked = true
        /// A chunk is closed once its records reach this many bytes.
        var chunkSize = 1 << 20
    }

    private struct SchemaInfo { let id: UInt16; let name: String; let encoding: String; let data: [UInt8] }
    private struct ChannelInfo { let id: UInt16; let schemaId: UInt16; let topic: String; let encoding: String; let metadata: [String: String] }

    let options: Options
    private let handle: FileHandle
    private var buffer: [UInt8] = []
    private var offset: UInt64 = 0          // bytes of the file so far (written + buffered)
    private var dataCRC = CRC32()           // over every byte before the Data End record
    private var isClosed = false

    private var schemas: [SchemaInfo] = []
    private var channels: [ChannelInfo] = []
    private var sequence: [UInt16: UInt32] = [:]

    // Open chunk.
    private var chunk: [UInt8] = []
    private var chunkStart: UInt64 = .max
    private var chunkEnd: UInt64 = 0
    private var chunkIndex: [UInt16: [(UInt64, UInt64)]] = [:]
    private var chunkIndexRecords: [[UInt8]] = []

    // Statistics.
    private(set) var messageCount: UInt64 = 0
    private var perChannel: [UInt16: UInt64] = [:]
    private var startTime: UInt64 = .max
    private var endTime: UInt64 = 0

    init(url: URL, options: Options = Options()) throws {
        self.options = options
        FileManager.default.createFile(atPath: url.path, contents: nil)
        guard let h = FileHandle(forWritingAtPath: url.path) else { throw MCAPError.cannotCreate(url) }
        handle = h
        h.truncateFile(atOffset: 0)
        emit(Self.magic)
        var c: [UInt8] = []
        c.str(options.profile)
        c.str(options.library)
        var r: [UInt8] = []
        r.record(Op.header, c)
        emit(r)
    }

    deinit { if !isClosed { try? close() } }

    // MARK: Writing

    private func emit(_ bytes: [UInt8], crc: Bool = true) {
        if crc { dataCRC.update(bytes) }
        buffer.append(contentsOf: bytes)
        offset += UInt64(bytes.count)
        if buffer.count >= 4 << 20 { flushBuffer() }
    }

    private func flushBuffer() {
        guard !buffer.isEmpty else { return }
        handle.write(Data(buffer))
        buffer.removeAll(keepingCapacity: true)
    }

    private static func schemaRecord(_ s: SchemaInfo) -> [UInt8] {
        var c: [UInt8] = []
        c.u16(s.id); c.str(s.name); c.str(s.encoding); c.bytes32(s.data)
        var r: [UInt8] = []
        r.record(Op.schema, c)
        return r
    }

    private static func channelRecord(_ ch: ChannelInfo) -> [UInt8] {
        var c: [UInt8] = []
        c.u16(ch.id); c.u16(ch.schemaId); c.str(ch.topic); c.str(ch.encoding)
        var m: [UInt8] = []
        for k in ch.metadata.keys.sorted() { m.str(k); m.str(ch.metadata[k]!) }
        c.bytes32(m)
        var r: [UInt8] = []
        r.record(Op.channel, c)
        return r
    }

    /// Adds a schema (ids start at 1; 0 means "no schema" in MCAP). The same name, encoding
    /// and data give back the existing id.
    @discardableResult
    func addSchema(name: String, encoding: String, data: Data) throws -> UInt16 {
        guard !isClosed else { throw MCAPError.closed }
        let bytes = [UInt8](data)
        if let s = schemas.first(where: { $0.name == name && $0.encoding == encoding && $0.data == bytes }) { return s.id }
        let s = SchemaInfo(id: UInt16(schemas.count + 1), name: name, encoding: encoding, data: bytes)
        schemas.append(s)
        try closeChunk()  // Schema and Channel records go outside chunks, before their messages.
        emit(Self.schemaRecord(s))
        return s.id
    }

    /// Adds a channel (ids start at 0).
    @discardableResult
    func addChannel(topic: String, messageEncoding: String, schemaId: UInt16, metadata: [String: String] = [:]) throws -> UInt16 {
        guard !isClosed else { throw MCAPError.closed }
        let ch = ChannelInfo(id: UInt16(channels.count), schemaId: schemaId, topic: topic, encoding: messageEncoding, metadata: metadata)
        channels.append(ch)
        try closeChunk()
        emit(Self.channelRecord(ch))
        return ch.id
    }

    /// Adds a ROS 2 topic: schema "pkg/msg/Type" in ros2msg, messages in cdr, and the QoS
    /// metadata rosbag2 writes (`ROSQoS`).
    @discardableResult
    func addROS2Channel<T: ROSMessage>(topic: String, type: T.Type, qos: ROSQoS = .sensor) throws -> UInt16 {
        let sid = try addSchema(name: T.schemaName, encoding: "ros2msg", data: Data(T.schemaText.utf8))
        return try addChannel(topic: topic, messageEncoding: "cdr", schemaId: sid,
                              metadata: ["offered_qos_profiles": qos.yaml])
    }

    /// Writes one message. Times in nanoseconds; `publishTime` defaults to `logTime`.
    func write(channel: UInt16, logTime: UInt64, publishTime: UInt64? = nil, data: Data) throws {
        guard !isClosed else { throw MCAPError.closed }
        guard Int(channel) < channels.count else { throw MCAPError.unknownChannel(channel) }
        let seq = sequence[channel, default: 0]
        sequence[channel] = seq &+ 1
        var r: [UInt8] = []
        r.reserveCapacity(data.count + 31)
        var c: [UInt8] = []
        c.u16(channel); c.u32(seq); c.u64(logTime); c.u64(publishTime ?? logTime)
        r.u8(Op.message); r.u64(UInt64(c.count + data.count)); r.append(contentsOf: c); r.append(contentsOf: data)

        messageCount += 1
        perChannel[channel, default: 0] += 1
        startTime = min(startTime, logTime)
        endTime = max(endTime, logTime)

        if options.chunked {
            chunkIndex[channel, default: []].append((logTime, UInt64(chunk.count)))
            chunk.append(contentsOf: r)
            chunkStart = min(chunkStart, logTime)
            chunkEnd = max(chunkEnd, logTime)
            if chunk.count >= options.chunkSize { try closeChunk() }
        } else {
            emit(r)
        }
    }

    /// Writes a ROS 2 message on a channel made by `addROS2Channel`.
    func write<T: ROSMessage>(channel: UInt16, logTime: UInt64, publishTime: UInt64? = nil, message: T) throws {
        try write(channel: channel, logTime: logTime, publishTime: publishTime, data: message.cdr())
    }

    private func closeChunk() throws {
        guard !chunk.isEmpty else { return }
        let chunkOffset = offset
        var c: [UInt8] = []
        c.reserveCapacity(chunk.count + 48)
        c.u64(chunkStart); c.u64(chunkEnd); c.u64(UInt64(chunk.count)); c.u32(CRC32.of(chunk)); c.str("")
        c.u64(UInt64(chunk.count)); c.append(contentsOf: chunk)
        var r: [UInt8] = []
        r.record(Op.chunk, c)
        emit(r)
        let chunkLength = offset - chunkOffset

        let indexStart = offset
        var indexOffsets: [(UInt16, UInt64)] = []
        for ch in chunkIndex.keys.sorted() {
            indexOffsets.append((ch, offset))
            var m: [UInt8] = []
            m.u16(ch)
            var entries: [UInt8] = []
            for (t, o) in chunkIndex[ch]! { entries.u64(t); entries.u64(o) }
            m.bytes32(entries)
            var mr: [UInt8] = []
            mr.record(Op.messageIndex, m)
            emit(mr)
        }
        let indexLength = offset - indexStart

        var ci: [UInt8] = []
        ci.u64(chunkStart); ci.u64(chunkEnd); ci.u64(chunkOffset); ci.u64(chunkLength)
        var map: [UInt8] = []
        for (ch, o) in indexOffsets { map.u16(ch); map.u64(o) }
        ci.bytes32(map)
        ci.u64(indexLength); ci.str(""); ci.u64(UInt64(chunk.count)); ci.u64(UInt64(chunk.count))
        var cir: [UInt8] = []
        cir.record(Op.chunkIndex, ci)
        chunkIndexRecords.append(cir)

        chunk.removeAll(keepingCapacity: true)
        chunkIndex.removeAll()
        chunkStart = .max
        chunkEnd = 0
    }

    /// Finishes the file: last chunk, Data End, summary, Summary Offsets, Footer, magic.
    func close() throws {
        guard !isClosed else { return }
        try closeChunk()
        var de: [UInt8] = []
        de.u32(dataCRC.value)
        var der: [UInt8] = []
        der.record(Op.dataEnd, de)
        emit(der, crc: false)

        var summaryCRC = CRC32()
        func put(_ b: [UInt8]) { summaryCRC.update(b); emit(b, crc: false) }
        let summaryStart = offset
        var groups: [(UInt8, UInt64, UInt64)] = []
        func group(_ op: UInt8, _ records: [[UInt8]]) {
            guard !records.isEmpty else { return }
            let s = offset
            for r in records { put(r) }
            groups.append((op, s, offset - s))
        }
        group(Op.schema, schemas.map(Self.schemaRecord))
        group(Op.channel, channels.map(Self.channelRecord))
        var st: [UInt8] = []
        st.u64(messageCount); st.u16(UInt16(schemas.count)); st.u32(UInt32(channels.count))
        st.u32(0); st.u32(0); st.u32(UInt32(chunkIndexRecords.count))
        st.u64(messageCount == 0 ? 0 : startTime); st.u64(messageCount == 0 ? 0 : endTime)
        var counts: [UInt8] = []
        for ch in perChannel.keys.sorted() { counts.u16(ch); counts.u64(perChannel[ch]!) }
        st.bytes32(counts)
        var str: [UInt8] = []
        str.record(Op.statistics, st)
        group(Op.statistics, [str])
        group(Op.chunkIndex, chunkIndexRecords)

        let summaryOffsetStart = offset
        for (op, s, l) in groups {
            var c: [UInt8] = []
            c.u8(op); c.u64(s); c.u64(l)
            var r: [UInt8] = []
            r.record(Op.summaryOffset, c)
            put(r)
        }
        var f: [UInt8] = [Op.footer]
        f.u64(20); f.u64(summaryStart); f.u64(summaryOffsetStart)
        summaryCRC.update(f)
        f.u32(summaryCRC.value)
        emit(f, crc: false)
        emit(Self.magic, crc: false)
        flushBuffer()
        handle.closeFile()
        isClosed = true
    }
}

/// The QoS a rosbag2 channel records as `offered_qos_profiles` (rosbag2 Humble YAML layout).
/// `ros2 bag play` offers the topic with it again; /tf_static and latched map data need
/// transient local so that late subscribers still get them.
struct ROSQoS {
    var reliable = true
    var transientLocal = false
    var depth = 0

    static let sensor = ROSQoS()
    static let latched = ROSQoS(reliable: true, transientLocal: true, depth: 1)

    var yaml: String {
        // history 3 = unknown (rosbag2 writes it so), reliability 1 reliable / 2 best effort,
        // durability 1 transient local / 2 volatile, liveliness 1 automatic.
        let inf = "\n    sec: 2147483647\n    nsec: 4294967295"
        return """
            - history: \(depth > 0 ? 1 : 3)
              depth: \(depth)
              reliability: \(reliable ? 1 : 2)
              durability: \(transientLocal ? 1 : 2)
              deadline:\(inf)
              lifespan:\(inf)
              liveliness: 1
              liveliness_lease_duration:\(inf)
              avoid_ros_namespace_conventions: false
            """
    }
}
