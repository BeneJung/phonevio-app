//
//  DepthEncoder.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 1/24/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//

import Foundation
import CoreGraphics
import CoreVideo
import ImageIO
import Compression

class DepthEncoder {
    enum Status {
        case allGood
        case frameEncodingError
    }
    private let baseDirectory: URL
    public var status: Status = Status.allGood
    // PhoneVIO: packed millimetres (DepthFile, .d16z) instead of PNG (Settings, recording).
    private let compressed: Bool

    init(outDirectory: URL, compressed: Bool = false) {
        self.baseDirectory = outDirectory
        self.compressed = compressed
        do {
            try FileManager.default.createDirectory(at: outDirectory.absoluteURL, withIntermediateDirectories: true, attributes: nil)
        } catch let error {
            print("Could not create folder. \(error.localizedDescription)")
            status = Status.frameEncodingError
        }
    }

    func encodeFrame(frame: CVPixelBuffer, frameNumber: Int) {
        let filename = String(format: "%06d", frameNumber)
        assert(CVPixelBufferGetPixelFormatType(frame) == kCVPixelFormatType_DepthFloat32)
        // PhoneVIO: 16-bit grey PNG of millimetres through ImageIO (depthPNG below),
        // in place of CCode/PngEncoder.mm + lodepng; same pixel values.
        let started = Markers.now
        let made = compressed ? DepthFile.encode(pixelBuffer: frame) : depthPNG(pixelBuffer: frame)
        Markers.live.emitEvent("depth frame written", "\(1000 * (Markers.now - started)) ms")
        guard let data = made else {
            print("Could not encode depth image \(frameNumber).")
            return
        }
        let framePath = self.baseDirectory.absoluteURL.appendingPathComponent(filename, isDirectory: false)
            .appendingPathExtension(compressed ? DepthFile.fileExtension : "png")
        do {
            try data.write(to: framePath)
        } catch let error {
            print("Could not save depth image \(frameNumber). \(error.localizedDescription)")
        }
    }
}

// MARK: - PhoneVIO: depth pictures as 16-bit PNG through ImageIO
//
//  Writes a depth map (Float32 metres, as ARKit's sceneDepth gives it) as a PNG of
//  millimetres: 16-bit greyscale, no alpha, one value per pixel. Replaces
//  CCode/PngEncoder.mm + lodepng.cpp (Stray Scanner), which wrote the same pixel values;
//  checked file by file with scripts/depth_png_check.
//
//  What changed against the lodepng version:
//  - The file is always 16-bit grey. lodepng picked a smaller type by itself when every
//    value was a multiple of 257 (an all-zero frame became a 1-bit PNG, a few such values a
//    palette PNG), which readers that expect 16 bits reject or misread. Not seen in real
//    frames.
//  - Values outside 0 to 65.535 m are clamped (NaN and negative to 0, beyond to 65535).
//    The old cast was undefined there; on arm64 it wrapped around (-1 mm became 65535,
//    65.536 m became 0). NaN (0) and infinity (65535) come out as before.
//  - Rows of the pixel buffer are read with its own row length (the old code assumed none
//    was padded).

/// Metres to millimetres as the old encoder did (Float32 times 1000, rounded half away from
/// zero), clamped to 0...65535.
@inline(__always)
func depthMillimetres(_ metres: Float32) -> UInt16 {
    let mm = (metres * 1000).rounded(.toNearestOrAwayFromZero)
    if !(mm > 0) { return 0 }               // also NaN
    if mm >= 65535 { return 65535 }
    return UInt16(mm)
}

/// PNG file contents for a depth map of `width` x `height` metres; `rowLength` values per
/// row in memory (at least `width`). nil if ImageIO fails.
func depthPNG(metres: UnsafePointer<Float32>, width: Int, height: Int, rowLength: Int) -> Data? {
    guard width > 0, height > 0, rowLength >= width else { return nil }
    // Big-endian 16-bit values, as they go into the PNG.
    var bytes = Data(count: width * height * 2)
    bytes.withUnsafeMutableBytes { raw in
        let out = raw.bindMemory(to: UInt16.self)
        for y in 0..<height {
            let row = metres + y * rowLength
            for x in 0..<width {
                out[y * width + x] = depthMillimetres(row[x]).bigEndian
            }
        }
    }
    guard let provider = CGDataProvider(data: bytes as CFData),
          let image = CGImage(width: width, height: height, bitsPerComponent: 16, bitsPerPixel: 16,
                              bytesPerRow: width * 2, space: CGColorSpaceCreateDeviceGray(),
                              bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.none.rawValue
                                                       | CGBitmapInfo.byteOrder16Big.rawValue),
                              provider: provider, decode: nil, shouldInterpolate: false, intent: .defaultIntent)
    else { return nil }
    let file = NSMutableData()
    guard let destination = CGImageDestinationCreateWithData(file as CFMutableData, "public.png" as CFString, 1, nil)
    else { return nil }
    CGImageDestinationAddImage(destination, image, nil)
    guard CGImageDestinationFinalize(destination) else { return nil }
    return file as Data
}

/// PNG file contents for an ARKit depth map (kCVPixelFormatType_DepthFloat32).
func depthPNG(pixelBuffer frame: CVPixelBuffer) -> Data? {
    guard CVPixelBufferGetPixelFormatType(frame) == kCVPixelFormatType_DepthFloat32 else { return nil }
    CVPixelBufferLockBaseAddress(frame, .readOnly)
    defer { CVPixelBufferUnlockBaseAddress(frame, .readOnly) }
    guard let base = CVPixelBufferGetBaseAddress(frame) else { return nil }
    return depthPNG(metres: base.assumingMemoryBound(to: Float32.self),
                    width: CVPixelBufferGetWidth(frame), height: CVPixelBufferGetHeight(frame),
                    rowLength: CVPixelBufferGetBytesPerRow(frame) / MemoryLayout<Float32>.stride)
}

// MARK: - PhoneVIO: depth as packed millimetres
//
//  The same millimetres as the PNG (depthMillimetres), packed with LZ4 from Apple's Compression
//  framework after a filter: each value minus its left neighbour, high bytes before low bytes.
//  The layout of the file (depth/000123.d16z) is described at `DepthFile` in
//  OurVIO/WholeFit.swift, beside the one reader in the app. Measured on the 1150 depth
//  pictures of 5027634d8d on a Mac: 0.3 to 0.4 ms per picture against 2.0 to 2.2 ms for the PNG
//  written here, 40 kB against 28 kB (the phone's own PNGs of it: 23 kB). LZFSE: 2.3 ms and
//  23 kB, but Python cannot read it without a library; without the filter LZ4 gives 59 kB.
//  scripts/depth_d16z_check compares the values.

extension DepthFile {
    /// File contents for a depth map of `width` x `height` metres; `rowLength` values per row
    /// in memory (at least `width`). nil if the packing fails.
    static func encode(metres: UnsafePointer<Float32>, width: Int, height: Int, rowLength: Int) -> Data? {
        guard width > 0, height > 0, rowLength >= width else { return nil }
        let n = width * height
        var planes = [UInt8](repeating: 0, count: 2 * n)
        for y in 0..<height {
            let row = metres + y * rowLength
            var left: UInt16 = 0
            for x in 0..<width {
                let value = depthMillimetres(row[x])
                let step = value &- left
                left = value
                planes[y * width + x] = UInt8(step >> 8)
                planes[n + y * width + x] = UInt8(step & 0xff)
            }
        }
        var packed = [UInt8](repeating: 0, count: 2 * n + 2 * n / 255 + 64)
        let size = compression_encode_buffer(&packed, packed.count, planes, planes.count, nil, COMPRESSION_LZ4_RAW)
        guard size > 0 else { return nil }
        var file = Data(magic + [version, lz4, deltaPlanes, 2])
        for value in [UInt32(width), UInt32(height), UInt32(size)] { withUnsafeBytes(of: value.littleEndian) { file.append(contentsOf: $0) } }
        file.append(contentsOf: packed[0..<size])
        return file
    }

    /// File contents for an ARKit depth map (kCVPixelFormatType_DepthFloat32).
    static func encode(pixelBuffer frame: CVPixelBuffer) -> Data? {
        guard CVPixelBufferGetPixelFormatType(frame) == kCVPixelFormatType_DepthFloat32 else { return nil }
        CVPixelBufferLockBaseAddress(frame, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(frame, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(frame) else { return nil }
        return encode(metres: base.assumingMemoryBound(to: Float32.self),
                      width: CVPixelBufferGetWidth(frame), height: CVPixelBufferGetHeight(frame),
                      rowLength: CVPixelBufferGetBytesPerRow(frame) / MemoryLayout<Float32>.stride)
    }
}
