//
//  main.swift (depth_resize check)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), unit "system": System.resizeLinear(DepthImage, size)
//  against cv::resize(INTER_LINEAR) of the OpenCV the C++ is built with (cases.bin from oracle.cpp: 13
//  size pairs, up / down / 2x / same / odd sizes, CV_16UC1 and CV_32FC1 random images; bit for bit).
//
//  usage: depth_resize_check <cases.bin>      prints "DEPTH RESIZE CHECK PASSED" and exits 0 if every pixel is identical
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//
import Foundation

// OSS_OPTIONS: OrbSlamOptions for the port by name (threads, registerTimes), comma-separated as in
// scripts/oss_run (default: every option off).
let ossEnvOptions: OrbSlamOptions = {
    var o = OrbSlamOptions()
    let unknown = o.apply(ProcessInfo.processInfo.environment["OSS_OPTIONS"] ?? "")
    if !unknown.isEmpty {
        FileHandle.standardError.write("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))\n".data(using: .utf8)!)
        exit(2)
    }
    return o
}()
OrbSlamOptions.current = ossEnvOptions

let d = try! Data(contentsOf: URL(fileURLWithPath: CommandLine.arguments[1]))
var pos = 0
func rd<T>(_ n: Int, _ t: T.Type) -> [T] {
    let sz = MemoryLayout<T>.stride * n
    let a = d.subdata(in: pos..<pos + sz).withUnsafeBytes { Array($0.bindMemory(to: T.self)) }
    pos += sz
    return a
}
var cases = 0, bad = 0, pixels = 0
while pos < d.count {
    let h = rd(5, Int32.self).map { Int($0) }
    let sw = h[0], sh = h[1], dw = h[2], dh = h[3], type = h[4]
    var mism = 0
    if type == 0 {
        let src = rd(sw * sh, UInt16.self), ref = rd(dw * dh, UInt16.self)
        guard case .u16(let w, let hh, let o) = System.resizeLinear(.u16(width: sw, height: sh, pixels: src), (dw, dh)),
              w == dw, hh == dh else { print("wrong type or size"); exit(1) }
        for i in 0..<ref.count where o[i] != ref[i] { mism += 1 }
    } else {
        let src = rd(sw * sh, Float.self), ref = rd(dw * dh, Float.self)
        guard case .f32(let f) = System.resizeLinear(.f32(FloatImage(width: sw, height: sh, pixels: src)), (dw, dh)),
              f.width == dw, f.height == dh else { print("wrong type or size"); exit(1) }
        for i in 0..<ref.count where f.pixels[i].bitPattern != ref[i].bitPattern { mism += 1 }
    }
    cases += 1; pixels += dw * dh; bad += mism
    if mism > 0 { print("case \(cases - 1): \(sw)x\(sh) -> \(dw)x\(dh) type \(type): \(mism) pixels differ") }
}
print("\(cases) cases, \(pixels) pixels, \(bad) different")
if bad == 0 { print("DEPTH RESIZE CHECK PASSED"); exit(0) } else { print("DEPTH RESIZE CHECK FAILED"); exit(1) }
