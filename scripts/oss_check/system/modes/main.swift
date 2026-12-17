//
//  main.swift (system modes driver)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), unit "system": drives System.TrackStereo / TrackRGBD /
//  TrackMonocular on the public datasets in one run, to check the sensor modes, localisation-only mode, threads
//  mode, the drawers and the timing statistics at once. It is a check driver, not the end-to-end runner
//  (scripts/oss_run, which the savers-runner unit extends).
//
//  usage: modes_run <mode> <vocabulary> <settings.yaml> <dataset folder> <list file> <out prefix> [frames]
//    mode: stereo | stereo_inertial | rgbd | mono
//    list file: EuRoC time stamps (one ns time per line; cam0/cam1/imu0 from <dataset>/mav0), or for rgbd the
//               TUM association file (rgb time, rgb file, depth time, depth file)
//    frames: only the first n frames (default all)
//  environment:
//    OSS_OPTIONS=<names>      OrbSlamOptions by name (e.g. threads, registerTimes)
//    LOCALIZE_AT=<n> / MAPPING_AT=<m>   ActivateLocalizationMode before frame n, DeactivateLocalizationMode before m
//    START_AT=<n>             skip the first n frames (e.g. to continue in a loaded atlas)
//    MAPPER_LATENCY=<n>       System.mMapperLatencyFrames
//    DRAWERS=1                read FrameDrawer / MapDrawer snapshots every 10th frame (they must not change anything)
//  writes: <prefix>_f.txt, <prefix>_kf.txt (SaveTrajectoryEuRoC, SaveKeyFrameTrajectoryEuRoC), prints a summary line:
//    "frames n, located n, maps n, keyframes n, map points n, track median ms, kf during localisation: n"
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//
import Foundation
import ImageIO
import CoreGraphics

func fail(_ m: String) -> Never { FileHandle.standardError.write((m + "\n").data(using: .utf8)!); exit(1) }

func readGray(_ path: String) -> OrbGrayImage? {
    guard let src = CGImageSourceCreateWithURL(URL(fileURLWithPath: path) as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? OrbGrayImage(width: w, height: h, pixels: buf) : nil
}

/// A colour PNG as cv::imread + cv::cvtColor(COLOR_RGB2GRAY) give it (the image's own colour space, so the
/// samples are the file's; 8-bit fixed point (r * 4899 + g * 9617 + b * 1868 + 8192) >> 14)
func readGrayFromColour(_ path: String) -> OrbGrayImage? {
    guard let src = CGImageSourceCreateWithURL(URL(fileURLWithPath: path) as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    if img.bitsPerPixel < 24 { return readGray(path) }
    var buf = [UInt8](repeating: 0, count: w * h * 4)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: 4 * w,
                                  space: img.colorSpace ?? CGColorSpaceCreateDeviceRGB(),
                                  bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    if !ok { return nil }
    var g = [UInt8](repeating: 0, count: w * h)
    for i in 0..<w * h {
        g[i] = UInt8((Int(buf[4 * i]) * 4899 + Int(buf[4 * i + 1]) * 9617 + Int(buf[4 * i + 2]) * 1868 + 8192) >> 14)
    }
    return OrbGrayImage(width: w, height: h, pixels: g)
}

/// 16-bit grey PNG (TUM depth) as CV_16UC1
func readDepth16(_ path: String) -> DepthImage? {
    guard let src = CGImageSourceCreateWithURL(URL(fileURLWithPath: path) as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt16](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 16, bytesPerRow: 2 * w,
                                  space: CGColorSpaceCreateDeviceGray(),
                                  bitmapInfo: CGImageAlphaInfo.none.rawValue | CGBitmapInfo.byteOrder16Little.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? .u16(width: w, height: h, pixels: buf) : nil
}

let args = CommandLine.arguments
if args.count < 7 { fail("usage: modes_run <mode> <vocabulary> <settings.yaml> <dataset folder> <list file> <out prefix> [frames]") }
let modeName = args[1], voc = args[2], yaml = args[3], root = args[4], listFile = args[5], prefix = args[6]
let maxFrames = args.count > 7 ? Int(args[7]) ?? Int.max : Int.max
let env = ProcessInfo.processInfo.environment

var options: OrbSlamOptions? = nil
if let list = env["OSS_OPTIONS"] {
    var o = OrbSlamOptions()
    let unknown = o.apply(list)
    if !unknown.isEmpty { fail("unknown option(s) \(unknown)") }
    options = o
}
let localizeAt = Int(env["LOCALIZE_AT"] ?? "") ?? -1
let mappingAt = Int(env["MAPPING_AT"] ?? "") ?? -1
let drawers = env["DRAWERS"] == "1"
let latency = Int(env["MAPPER_LATENCY"] ?? "")
let startAt = Int(env["START_AT"] ?? "") ?? 0

let sensor: System.eSensor
switch modeName {
case "stereo": sensor = .STEREO
case "stereo_inertial": sensor = .IMU_STEREO
case "rgbd": sensor = .RGBD
case "mono": sensor = .MONOCULAR
default: fail("unknown mode \(modeName)")
}

// frames
struct FrameIn { var t: Double; var left: String; var right: String; var depth: String }
var frames: [FrameIn] = []
guard let listText = try? String(contentsOfFile: listFile, encoding: .utf8) else { fail("cannot read \(listFile)") }
if sensor == .RGBD {
    for line in listText.split(whereSeparator: { $0.isNewline }) {
        let f = line.split(separator: " ").map(String.init)
        if f.count < 4 { continue }
        frames.append(FrameIn(t: Double(f[0])!, left: root + "/" + f[1], right: "", depth: root + "/" + f[3]))
    }
} else {
    for line in listText.split(whereSeparator: { $0.isNewline }) {
        guard let ns = Int64(line.trimmingCharacters(in: .whitespaces)) else { continue }
        frames.append(FrameIn(t: Double(ns) * 1e-9, left: "\(root)/mav0/cam0/data/\(ns).png",
                              right: "\(root)/mav0/cam1/data/\(ns).png", depth: ""))
    }
}
if startAt > 0 { frames = Array(frames[min(startAt, frames.count)...]) }
if frames.count > maxFrames { frames = Array(frames[0..<maxFrames]) }

// IMU (EuRoC csv: t[ns], w xyz, a xyz)
var imu: [IMU.Point] = []
if sensor == .IMU_STEREO {
    guard let text = try? String(contentsOfFile: root + "/mav0/imu0/data.csv", encoding: .utf8) else { fail("no imu") }
    for line in text.split(whereSeparator: { $0.isNewline }) where line.first != "#" {
        let v: [Double] = line.split(separator: ",").compactMap { Double($0) }
        if v.count < 7 { continue }
        let tt: Double = v[0] * 1e-9
        imu.append(IMU.Point(Float(v[4]), Float(v[5]), Float(v[6]), Float(v[1]), Float(v[2]), Float(v[3]), tt))
    }
}

let t0 = Date()
guard let slam = System(voc, yaml, sensor, false, options: options) else { fail("System init failed") }
let loadSeconds = Date().timeIntervalSince(t0)
if let n = latency { slam.mMapperLatencyFrames = n }

var nextImu = 0
// stereo_inertial_euroc.cc: start at the last IMU sample at or before the first image
if sensor == .IMU_STEREO {
    while nextImu < imu.count && imu[nextImu].t <= frames[0].t { nextImu += 1 }
    nextImu = max(nextImu - 1, 0)
}
var located = 0
var times: [Double] = []
var kfAtLocalize = -1, kfAfterLocalize = -1
var snapshots = 0
for (k, fr) in frames.enumerated() {
    if k == localizeAt { slam.ActivateLocalizationMode(); kfAtLocalize = slam.GetAtlas()!.KeyFramesInMap() }
    if k == mappingAt {
        kfAfterLocalize = slam.GetAtlas()!.KeyFramesInMap()
        slam.DeactivateLocalizationMode()
    }
    var samples: [IMU.Point] = []
    if sensor == .IMU_STEREO {
        while nextImu < imu.count && imu[nextImu].t <= fr.t { samples.append(imu[nextImu]); nextImu += 1 }
    }
    guard let left = (sensor == .RGBD ? readGrayFromColour(fr.left) : readGray(fr.left)) else { fail("cannot read \(fr.left)") }
    let a = Date()
    switch sensor {
    case .STEREO, .IMU_STEREO:
        guard let right = readGray(fr.right) else { fail("cannot read \(fr.right)") }
        _ = slam.TrackStereo(left, right, fr.t, samples)
    case .RGBD:
        guard let depth = readDepth16(fr.depth) else { fail("cannot read \(fr.depth)") }
        _ = slam.TrackRGBD(left, depth, fr.t)
    default:
        _ = slam.TrackMonocular(left, fr.t)
    }
    times.append(Date().timeIntervalSince(a))
    slam.InsertTrackTime(1000 * times[times.count - 1])   // only recorded with registerTimes
    if slam.GetTrackingState() == Tracking.eTrackingState.OK.rawValue { located += 1 }
    if drawers && k % 10 == 0 {
        _ = slam.mpFrameDrawer!.Snapshot()
        _ = slam.mpMapDrawer!.Snapshot()
        snapshots += 1
    }
}
slam.Shutdown()
_ = slam.WaitForThreads(5)
// counted after Shutdown: with OSS_OPTIONS=threads the mapper thread has finished by then
let atlas = slam.GetAtlas()!
let maps = atlas.CountMaps()
let keyframes = atlas.KeyFramesInMap()
var points = 0
var biggest: Map? = nil, most = 0
for m in atlas.GetAllMaps() where m.GetAllKeyFrames().count > most { most = m.GetAllKeyFrames().count; biggest = m }
if let b = biggest { for p in b.GetAllMapPoints() where !p.isBad() { points += 1 } }
if most > 0 {
    slam.SaveTrajectoryEuRoC("\(prefix)_f.txt")
    slam.SaveKeyFrameTrajectoryEuRoC("\(prefix)_kf.txt")
}
let stats = slam.GetTimingStats()
times.sort()
print(String(format: "SUMMARY mode %@ frames %d, located %d, maps %d, keyframes %d, map points %d, load %.1f s, track median %.1f ms, snapshots %d, timing vdTrackTotal %d vdLMTotal %d",
             modeName, frames.count, located, maps, keyframes, points, loadSeconds, 1000 * (times.isEmpty ? 0 : times[times.count / 2]),
             snapshots, stats.vdTrackTotal_ms.count, stats.vdLMTotal_ms.count))
if localizeAt >= 0 { print("LOCALISATION keyframes at start \(kfAtLocalize), at the switch back \(kfAfterLocalize) (equal = none created)") }
slam.Release()
