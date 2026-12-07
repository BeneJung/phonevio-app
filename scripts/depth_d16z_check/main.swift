//
//  Checks the packed depth files (depth/NNNNNN.d16z, DepthFile in Odometry/DepthFiles.swift,
//  written by Helpers/DepthEncoder.swift) against the PNG path, on the depth pictures of a
//  real recording and on made-up values at the edges (NaN, infinity, negative, beyond
//  65.535 m, padded rows). For each picture: metres from the stored PNG, then both writers;
//  both files read back must give the same millimetres, and the app's reader (LidarDepth)
//  the same distances at a grid of points. Times and sizes per picture.
//
//  build:  ../our_vio_build.sh depth_d16z_check ../../StrayScanner/Helpers/DepthEncoder.swift main.swift
//          (Our VIO's sources, StrayScanner/OurVIO, with the app's readers)
//  usage:  depth_d16z_check <recording folder with depth/ and confidence/> <out folder>
//  output: <out>/depth/*.d16z and <out>/confidence (a link), for the Python importer's check
//
import Foundation
import ImageIO
import simd

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: depth_d16z_check <recording> <out folder>"); exit(1) }
let recording = URL(fileURLWithPath: args[1]), out = URL(fileURLWithPath: args[2])
let fm = FileManager.default
try? fm.removeItem(at: out)
try fm.createDirectory(at: out.appendingPathComponent("depth"), withIntermediateDirectories: true)
try fm.createSymbolicLink(at: out.appendingPathComponent("confidence"), withDestinationURL: recording.appendingPathComponent("confidence"))

/// A 16-bit grey PNG read as ImageIO gives it (as LidarDepth reads it).
func readPNG(_ data: Data) -> (Int, Int, [UInt16])? {
    guard let src = CGImageSourceCreateWithData(data as CFData, nil), let img = CGImageSourceCreateImageAtIndex(src, 0, nil),
          img.bitsPerComponent == 16, let d = img.dataProvider?.data, let p = CFDataGetBytePtr(d) else { return nil }
    let row = img.bytesPerRow, per = img.bitsPerPixel / 8
    let big = img.bitmapInfo.intersection(.byteOrderMask) != .byteOrder16Little
    var v = [UInt16](repeating: 0, count: img.width * img.height)
    for y in 0..<img.height { for x in 0..<img.width {
        let a = UInt16(p[y * row + x * per]), b = UInt16(p[y * row + x * per + 1])
        v[y * img.width + x] = big ? (a << 8 | b) : (b << 8 | a)
    } }
    return (img.width, img.height, v)
}

let names = try fm.contentsOfDirectory(atPath: recording.appendingPathComponent("depth").path).filter { $0.hasSuffix(".png") }.sorted()
var tPNG = 0.0, tPacked = 0.0, tReadPNG = 0.0, tReadPacked = 0.0, sizePNG = 0, sizePacked = 0, bad = 0, comparedRanges = 0
for name in names {
    let stored = try Data(contentsOf: recording.appendingPathComponent("depth").appendingPathComponent(name))
    guard let (w, h, mm) = readPNG(stored) else { print("cannot read \(name)"); bad += 1; continue }
    let metres = mm.map { Float32($0) / 1000 }
    var t = Markers.now
    let png = metres.withUnsafeBufferPointer { depthPNG(metres: $0.baseAddress!, width: w, height: h, rowLength: w)! }
    tPNG += Markers.now - t; t = Markers.now
    let packed = metres.withUnsafeBufferPointer { DepthFile.encode(metres: $0.baseAddress!, width: w, height: h, rowLength: w)! }
    tPacked += Markers.now - t
    sizePNG += png.count; sizePacked += packed.count
    t = Markers.now
    let a = readPNG(png)
    tReadPNG += Markers.now - t; t = Markers.now
    let b = DepthFile.decode(packed)
    tReadPacked += Markers.now - t
    if a?.2 != mm || b?.values != mm || b?.width != w || b?.height != h { print("DIFFERENT values in \(name)"); bad += 1 }
    try packed.write(to: out.appendingPathComponent("depth").appendingPathComponent(name.replacingOccurrences(of: ".png", with: "." + DepthFile.fileExtension)))
}
// The app's reader on both folders: the same distance at every point of a grid.
let original = LidarDepth(directory: recording), repacked = LidarDepth(directory: out)
var grid: [SIMD2<Float>] = [], rays: [SIMD3<Float>] = []
for i in 0..<40 { for j in 0..<30 {
    grid.append(SIMD2<Float>((Float(i) + 0.5) / 40, (Float(j) + 0.5) / 30))
    rays.append(simd_normalize(SIMD3<Float>(Float(i) / 40 - 0.5, Float(j) / 30 - 0.5, 1)))
} }
for k in stride(from: 0, to: names.count, by: 10) {
    let x = original.ranges(frame: k, at: grid, rays: rays), y = repacked.ranges(frame: k, at: grid, rays: rays)
    if x != y { print("DIFFERENT distances in frame \(k)"); bad += 1 }
    comparedRanges += x.filter { $0 > 0 }.count
}
// Made-up values at the edges, with padded rows.
var generator = SystemRandomNumberGenerator()
for trial in 0..<200 {
    let w = Int.random(in: 1...300, using: &generator), h = Int.random(in: 1...200, using: &generator), pad = Int.random(in: 0...8, using: &generator)
    let special: [Float32] = [.nan, .infinity, -.infinity, -1, -0.0004, 0, 0.0004, 0.0005, 0.0015, 65.5344, 65.5345, 65.535, 65.536, 1e9, .leastNonzeroMagnitude]
    let metres = (0..<(h * (w + pad))).map { _ in Bool.random() ? special.randomElement()! : Float32.random(in: -1...70) }
    let png = metres.withUnsafeBufferPointer { depthPNG(metres: $0.baseAddress!, width: w, height: h, rowLength: w + pad)! }
    let packed = metres.withUnsafeBufferPointer { DepthFile.encode(metres: $0.baseAddress!, width: w, height: h, rowLength: w + pad)! }
    if readPNG(png)?.2 != DepthFile.decode(packed)?.values { print("DIFFERENT on made-up values, trial \(trial) (\(w) x \(h))"); bad += 1 }
}
let n = Double(max(names.count, 1))
print(String(format: "%d pictures: PNG %.2f ms to write, %.2f ms to read, %.1f kB; packed %.2f ms to write, %.2f ms to read, %.1f kB",
             names.count, 1000 * tPNG / n, 1000 * tReadPNG / n, Double(sizePNG) / n / 1000,
             1000 * tPacked / n, 1000 * tReadPacked / n, Double(sizePacked) / n / 1000))
print("distances compared at \(comparedRanges) points; 200 made-up pictures")
print(bad == 0 ? "all the same" : "\(bad) DIFFERENCES")
exit(bad == 0 ? 0 : 1)
