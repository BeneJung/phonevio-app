//
//  main.swift (depth_png_check)
//  PhoneVIO: the new depth PNG encoder (depthPNG in Helpers/DepthEncoder.swift) and an ImageIO decoder
//
//  Built by run.sh together with Helpers/DepthEncoder.swift.
//    depth_png_swift list <list file>     each line: in.f32 width height out.png
//    depth_png_swift time <in.f32> <width> <height> <repeats>
//    depth_png_swift pixelbuffer           encodes through CVPixelBuffers (padded rows) too
//    depth_png_swift decode <list file>   each line: in.png out.u16; prints per file
//        "<in.png> <bits per component> <width> <height> <colour components>" and writes the
//        values as little-endian UInt16 (8-bit files: the stored 8-bit values). Reads the
//        picture the way the app's depth reader (DepthFiles, Odometry/DepthFiles.swift) does.
//

import Foundation
import CoreGraphics
import CoreVideo
import ImageIO

func readFloats(_ path: String, _ count: Int) -> [Float32] {
    let data = FileManager.default.contents(atPath: path)!
    precondition(data.count >= count * 4, "short file \(path)")
    return data.withUnsafeBytes { Array($0.bindMemory(to: Float32.self).prefix(count)) }
}

func lines(_ path: String) -> [[String]] {
    try! String(contentsOfFile: path, encoding: .utf8).split(separator: "\n")
        .map { $0.split(separator: " ").map(String.init) }.filter { !$0.isEmpty }
}

let args = CommandLine.arguments
switch args.count > 1 ? args[1] : "" {
case "list":
    var n = 0
    for f in lines(args[2]) {
        let w = Int(f[1])!, h = Int(f[2])!
        let depth = readFloats(f[0], w * h)
        let png = depth.withUnsafeBufferPointer { depthPNG(metres: $0.baseAddress!, width: w, height: h, rowLength: w) }!
        try! png.write(to: URL(fileURLWithPath: f[3]))
        n += 1
    }
    print("imageio: \(n) files")
case "time":
    let w = Int(args[3])!, h = Int(args[4])!, repeats = Int(args[5])!
    let depth = readFloats(args[2], w * h)
    var bytes = 0
    let start = DispatchTime.now().uptimeNanoseconds
    for _ in 0..<repeats {
        autoreleasepool {
            bytes = depth.withUnsafeBufferPointer { depthPNG(metres: $0.baseAddress!, width: w, height: h, rowLength: w) }!.count
        }
    }
    let ms = Double(DispatchTime.now().uptimeNanoseconds - start) / 1e6
    print(String(format: "imageio: %.3f ms per frame, %d bytes", ms / Double(repeats), bytes))
case "decode":
    for f in lines(args[2]) {
        let url = URL(fileURLWithPath: f[0])
        guard let source = CGImageSourceCreateWithURL(url as CFURL, nil),
              let image = CGImageSourceCreateImageAtIndex(source, 0, nil),
              let data = image.dataProvider?.data, let pointer = CFDataGetBytePtr(data) else {
            print("\(f[0]) unreadable"); continue
        }
        let bits = image.bitsPerComponent, per = image.bitsPerPixel / 8, row = image.bytesPerRow
        let big = image.bitmapInfo.intersection(.byteOrderMask) != .byteOrder16Little
        var out = [UInt16](repeating: 0, count: image.width * image.height)
        for y in 0..<image.height {
            for x in 0..<image.width {
                let p = pointer + y * row + x * per
                if bits == 16 {
                    out[y * image.width + x] = big ? UInt16(p[0]) << 8 | UInt16(p[1]) : UInt16(p[1]) << 8 | UInt16(p[0])
                } else {
                    out[y * image.width + x] = UInt16(p[0])
                }
            }
        }
        try! out.withUnsafeBytes { Data($0) }.write(to: URL(fileURLWithPath: f[1]))
        print("\(f[0]) \(bits) \(image.width) \(image.height) \(image.colorSpace?.numberOfComponents ?? -1)")
    }
case "pixelbuffer":
    // The app's path: a kCVPixelFormatType_DepthFloat32 buffer (rows may be padded) gives the
    // same file as the plain array.
    var failures = 0
    for (w, h) in [(256, 192), (255, 191), (3, 5), (1, 1), (641, 479)] {
        let values = (0..<(w * h)).map { Float32(($0 * 7919) % 65536) / 1000 }
        var buffer: CVPixelBuffer?
        CVPixelBufferCreate(nil, w, h, kCVPixelFormatType_DepthFloat32, nil, &buffer)
        let pb = buffer!
        CVPixelBufferLockBaseAddress(pb, [])
        let rowLength = CVPixelBufferGetBytesPerRow(pb) / 4
        let base = CVPixelBufferGetBaseAddress(pb)!.assumingMemoryBound(to: Float32.self)
        for y in 0..<h { for x in 0..<w { base[y * rowLength + x] = values[y * w + x] } }
        CVPixelBufferUnlockBaseAddress(pb, [])
        let a = depthPNG(pixelBuffer: pb)!
        let b = values.withUnsafeBufferPointer { depthPNG(metres: $0.baseAddress!, width: w, height: h, rowLength: w) }!
        let same = a == b
        if !same { failures += 1 }
        print("pixel buffer \(w)x\(h), row length \(rowLength): \(same ? "same file" : "DIFFERENT")")
    }
    exit(failures == 0 ? 0 : 1)
default:
    print("usage: depth_png_swift list <file> | time <in.f32> <w> <h> <repeats> | decode <file> | pixelbuffer")
    exit(2)
}
