//
//  DepthFiles.swift
//  PhoneVIO odometry on the phone
//
//  The depth pictures of a recording as files, for Our VIO's LiDAR term (its
//  `LidarDepth`, OurVIO/WholeFit.swift, which reads them through `DepthSource`): depth/000123.png
//  (millimetres in 16 bits) or depth/000123.d16z (`DepthFile`), and confidence/ beside them.
//

import Compression
import Foundation
import ImageIO

/// A depth picture stored as packed millimetres instead of a PNG (Settings, recording: "Depth
/// as compressed numbers"; written by Helpers/DepthEncoder.swift). File depth/000123.d16z:
///
///     bytes  0-3   "P2VD"
///            4     version, 1
///            5     packing: 1 = LZ4 raw blocks (Apple's Compression framework, COMPRESSION_LZ4_RAW)
///            6     filter: 1 = each value minus its left neighbour (0 before the first column),
///                  modulo 65536; then the high bytes of all values, then the low bytes
///            7     bytes per value, 2
///            8-11  width, 12-15 height, 16-19 packed size in bytes (UInt32, little-endian)
///            20-   the packed values
///
/// After unpacking and undoing the filter: width x height millimetres (UInt16), row by row,
/// 0 where the LiDAR gave nothing; the same values the PNG holds (depthMillimetres).
enum DepthFile {
    static let fileExtension = "d16z"
    static let magic: [UInt8] = Array("P2VD".utf8)
    static let version: UInt8 = 1
    static let lz4: UInt8 = 1
    static let deltaPlanes: UInt8 = 1
    static let headerSize = 20

    /// The millimetres of such a file, row by row; nil if it is not one or is damaged.
    static func decode(_ data: Data) -> (width: Int, height: Int, values: [UInt16])? {
        let bytes = [UInt8](data)
        guard bytes.count >= headerSize, Array(bytes[0..<4]) == magic, bytes[4] == version, bytes[5] == lz4,
              bytes[6] == deltaPlanes, bytes[7] == 2 else { return nil }
        func number(_ at: Int) -> Int { (0..<4).reduce(0) { $0 | Int(bytes[at + $1]) << (8 * $1) } }
        let width = number(8), height = number(12), packed = number(16)
        let n = width * height
        // a damaged header must not ask for gigabytes (a LiDAR picture is 256 x 192)
        guard width > 0, height > 0, n <= 1 << 24, packed > 0, headerSize + packed <= bytes.count else { return nil }
        var planes = [UInt8](repeating: 0, count: 2 * n)
        let got = bytes.withUnsafeBufferPointer { source in
            compression_decode_buffer(&planes, planes.count, source.baseAddress! + headerSize, packed, nil, COMPRESSION_LZ4_RAW)
        }
        guard got == planes.count else { return nil }
        var values = [UInt16](repeating: 0, count: n)
        for y in 0..<height {
            var left: UInt16 = 0
            for x in 0..<width {
                let i = y * width + x
                left = left &+ (UInt16(planes[i]) << 8 | UInt16(planes[n + i]))
                values[i] = left
            }
        }
        return (width, height, values)
    }
}

/// The depth pictures of a recording (depth/000123.png, millimetres in 16 bits, or the same as
/// depth/000123.d16z, `DepthFile`, and confidence/ beside them, 0 low to 2 high).
struct DepthFiles: DepthSource {
    let directory: URL

    func picture(_ folder: String, _ number: Int) -> DepthPicture? {
        // Depth stored as packed millimetres (`DepthFile`), if this recording has it so.
        if folder == "depth",
           let data = try? Data(contentsOf: directory.appendingPathComponent(folder).appendingPathComponent(String(format: "%06d.", number) + DepthFile.fileExtension)),
           let d = DepthFile.decode(data) {
            var out = [UInt8](repeating: 0, count: 2 * d.values.count)
            for (i, v) in d.values.enumerated() { out[2 * i] = UInt8(v & 0xff); out[2 * i + 1] = UInt8(v >> 8) }
            return DepthPicture(width: d.width, height: d.height, bits: 16, bytes: out, big: false)
        }
        let url = directory.appendingPathComponent(folder).appendingPathComponent(String(format: "%06d.png", number))
        guard let source = CGImageSourceCreateWithURL(url as CFURL, nil), let image = CGImageSourceCreateImageAtIndex(source, 0, nil),
              let data = image.dataProvider?.data, let pointer = CFDataGetBytePtr(data) else { return nil }
        let bits = image.bitsPerComponent, per = image.bitsPerPixel / 8, row = image.bytesPerRow
        guard bits == 8 || bits == 16, per >= bits / 8 else { return nil }
        var out = [UInt8](repeating: 0, count: image.width * image.height * bits / 8)
        for y in 0..<image.height { for x in 0..<image.width { for b in 0..<(bits / 8) {
            out[(y * image.width + x) * (bits / 8) + b] = pointer[y * row + x * per + b]
        } } }
        let order = image.bitmapInfo.intersection(.byteOrderMask)
        return DepthPicture(width: image.width, height: image.height, bits: bits, bytes: out, big: !(order == .byteOrder16Little))
    }
}

extension LidarDepth {
    /// The depth pictures in the folder of a recording.
    init(directory: URL) { self.init(source: DepthFiles(directory: directory)) }

    /// Why the LiDAR term is left out of a recording that has depth pictures.
    static let needsConfidence = "the LiDAR term needs confidence pictures, which only a recording made with ARKit has"
    /// True if the recording has depth pictures but no confidence pictures beside them: one made
    /// with the camera alone (5 Dec 2026; AVDepthData has no confidence per pixel, and none is made
    /// up). `ranges` gives 0 for every point there, so the term would add nothing; the pass leaves
    /// it out instead of reading every depth picture for nothing. A recording made with ARKit has
    /// both or neither, and is not touched by this.
    static func lacksConfidence(_ directory: URL) -> Bool {
        func has(_ folder: String) -> Bool {
            ((try? FileManager.default.contentsOfDirectory(atPath: directory.appendingPathComponent(folder).path))?.isEmpty == false)
        }
        return has("depth") && !has("confidence")
    }
}
