//
//  main.swift (oss_run)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Runs the Swift port of ORB-SLAM3 on a recording in EuRoC layout the way the C++ runner
//  of the build folder (mono_inertial.cpp, through its C interface) does:
//  timestamps.txt, mav0/cam0/data/<t>.png, mav0/imu0/data.csv (t[ns], gx, gy, gz, ax, ay, az);
//  each frame gets the IMU samples with t <= frame time since the previous frame (none for the
//  first); with the IMU, a frame with fewer than two samples is held back and its samples go to
//  the next frame (orbslam3_track). Images are read with Core Graphics into 8-bit DeviceGray,
//  interpolation none, as the C++ runner reads them.
//  Changes: no real-time pacing (the port runs its mapping and loop closing sequentially after
//  each frame, PORTING.md), so "fast" is accepted and ignored. The text files are split at any line
//  ending ("\r\n" is one Swift Character) and at any white space, as operator>> reads them. An
//  image scale other than 1 (Camera.newWidth / newHeight) stops the runner. The summary line is the
//  C++ runner's; <name>_stats.json is added.
//  OSS_RUN_DUMP_INPUTS=<file> (verification): writes what each TrackMonocular call would receive and
//  exits without tracking; scripts/oss_check/system compares it byte for byte with the C++ runner's
//  input code (scripts/oss_check/system/oracle.cpp).
//  OSS_OPTIONS=<names>: options of OrbSlamOptions (threads, registerTimes), comma separated; unset keeps
//  every option off (the default port, which the regression runs).
//
//  usage:  oss_run <vocabulary> <settings.yaml> <euroc folder> <name> [mono] [fast]
//          oss_run <vocabulary> <settings.yaml> <folder> <name> --sensor <s> [--dataset <d>] ...  (the
//          dataset modes of ORB-SLAM3's Examples: DatasetRun.swift, DatasetReaders.swift)
//  writes: f_<name>.txt and kf_<name>.txt (System::SaveTrajectoryEuRoC / SaveKeyFrameTrajectoryEuRoC
//          formats) and <name>_stats.json into the current folder.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import ImageIO
import CoreGraphics

/// The PNG as 8-bit DeviceGray (mono_inertial.cpp readGray).
func readGray(_ path: String) -> OrbGrayImage? {
    let url = URL(fileURLWithPath: path)
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue)
        else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? OrbGrayImage(width: w, height: h, pixels: buf) : nil
}

func fail(_ message: String) -> Never {
    FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
    exit(1)
}

let args = CommandLine.arguments
if args.count < 5 { fail("usage: oss_run <vocabulary> <settings.yaml> <euroc folder> <name> [mono] [fast]") }
// Dataset modes (--sensor, --dataset, ...; DatasetRun.swift): the positional call below is unchanged.
if args.dropFirst(5).contains(where: { $0.hasPrefix("--") }) { runDatasetMode(args) }
let vocPath = args[1], settingsPath = args[2], root = args[3], name = args[4]
let mono = args.dropFirst(5).contains("mono")

// Frames and IMU samples.
guard let stampText = try? String(contentsOfFile: root + "/timestamps.txt", encoding: .utf8) else {
    fail("no frames or no IMU in \(root)")
}
// Character.isNewline also covers "\r\n", which Swift keeps as one Character (CRLF files).
let stamps: [Int64] = stampText.split(whereSeparator: { $0.isNewline || $0 == " " || $0 == "\t" })
    .compactMap { Int64($0) }
/// t[s], ax, ay, az, gx, gy, gz (as mono_inertial.cpp stores them)
var imu: [[Double]] = []
if let imuText = try? String(contentsOfFile: root + "/mav0/imu0/data.csv", encoding: .utf8) {
    for line in imuText.split(whereSeparator: { $0.isNewline }) {
        if line.first == "#" { continue }
        // std::replace(',' -> ' ') and operator>> (which skips any white space)
        let v = line.split(whereSeparator: { $0 == "," || $0 == " " || $0 == "\t" || $0 == "\r" }).compactMap { Double($0) }
        if v.count < 7 { continue }
        imu.append([v[0] * 1e-9, v[4], v[5], v[6], v[1], v[2], v[3]])
    }
}
if stamps.isEmpty || imu.isEmpty { fail("no frames or no IMU in \(root)") }

// OSS_RUN_DUMP_INPUTS=<file>: write what each TrackMonocular call would get (frame, time, image hash,
// IMU samples; layout in scripts/oss_check/system/oracle.cpp) and exit without tracking. The system
// check compares it byte for byte with the C++ runner's input code.
let dumpPath = ProcessInfo.processInfo.environment["OSS_RUN_DUMP_INPUTS"]
var dump = Data()
func put<T>(_ v: T) { withUnsafeBytes(of: v) { dump.append(contentsOf: $0) } }
if dumpPath != nil { dump.append(contentsOf: Array("OSSIN1\0\0".utf8)) }

// OSS_OPTIONS=<names>: options of OrbSlamOptions, comma separated (e.g. "threads,registerTimes");
// unset: every option off, the default port (OrbSlamOptions.swift).
var runOptions: OrbSlamOptions? = nil
if let list = ProcessInfo.processInfo.environment["OSS_OPTIONS"] {
    var o = OrbSlamOptions()
    let unknown = o.apply(list)
    if !unknown.isEmpty { fail("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))") }
    runOptions = o
}

let clock0 = Date()
guard FileManager.default.isReadableFile(atPath: vocPath), FileManager.default.isReadableFile(atPath: settingsPath),
      let slam = System(vocPath, settingsPath, mono ? .MONOCULAR : .IMU_MONOCULAR, false, options: runOptions) else {
    fail("vocabulary or settings not readable")
}
let loadSeconds = Date().timeIntervalSince(clock0)
if let v = ProcessInfo.processInfo.environment["OSS_MAPPER_LATENCY"], let n = Int(v) { slam.mMapperLatencyFrames = n }
if slam.GetImageScale() != 1 { fail("image resizing (Camera.newWidth / newHeight) is not supported by the port") }

var next = 0
while next < imu.count && imu[next][0] <= Double(stamps[0]) * 1e-9 { next += 1 }
if next > 0 { next -= 1 }
var times: [Double] = []
var located = 0
// orbslam3_track's hold-back of frames with fewer than two IMU samples.
var held: [IMU.Point] = []
var started = false
var state = -1
for k in 0..<stamps.count {
    guard let im = readGray(root + "/mav0/cam0/data/\(stamps[k]).png") else { fail("cannot read image \(stamps[k])") }
    let t = Double(stamps[k]) * 1e-9
    var samples: [IMU.Point] = []
    if k > 0 {
        while next < imu.count && imu[next][0] <= t {
            let s = imu[next]
            samples.append(IMU.Point(Float(s[1]), Float(s[2]), Float(s[3]), Float(s[4]), Float(s[5]), Float(s[6]), s[0]))
            next += 1
        }
    }
    let a = Date()
    var skip = false
    if !mono {
        held.append(contentsOf: samples)
        if started && held.count < 2 {
            skip = true
        } else {
            samples = held
            held.removeAll()
            started = true
        }
    } else {
        samples = []
    }
    if dumpPath != nil {
        put(Int64(k)); put(stamps[k]); put(t.bitPattern); put(Int32(im.width)); put(Int32(im.height))
        var h: UInt64 = 14695981039346656037
        for p in im.pixels { h ^= UInt64(p); h = h &* 1099511628211 }
        put(h); put(Int32(skip ? 0 : 1)); put(Int32(skip ? 0 : samples.count))
        if !skip {
            for s in samples {
                for x in [s.a.x, s.a.y, s.a.z, s.w.x, s.w.y, s.w.z] { put(x.bitPattern) }
                put(s.t.bitPattern)
            }
        }
        continue
    }
    if !skip {
        _ = slam.TrackMonocular(im, t, samples)
        state = slam.GetTrackingState()
    }
    times.append(Date().timeIntervalSince(a))
    if state == Tracking.eTrackingState.OK.rawValue { located += 1 }
}

if let path = dumpPath {
    if (try? dump.write(to: URL(fileURLWithPath: path))) == nil { fail("cannot write \(path)") }
    exit(0)
}

// Counts as orbslam3_map_points / orbslam3_map_count / orbslam3_keyframe_count.
let atlas = slam.GetAtlas()!
let maps = atlas.CountMaps()
let keyframes = atlas.KeyFramesInMap()
var points = 0
do {
    var biggest: Map? = nil
    var most = 0
    for map in atlas.GetAllMaps() {
        let n = map.GetAllKeyFrames().count
        if n > most { most = n; biggest = map }
    }
    if let b = biggest {
        for p in b.GetAllMapPoints() where !p.isBad() { points += 1 }
    }
}
slam.Shutdown()
_ = slam.WaitForThreads(5)
// orbslam3_save_trajectory: nothing is written without a keyframe.
var most = 0
for map in atlas.GetAllMaps() { most = max(most, map.GetAllKeyFrames().count) }
if most > 0 {
    slam.SaveTrajectoryEuRoC("f_\(name).txt")
    slam.SaveKeyFrameTrajectoryEuRoC("kf_\(name).txt")
}
let totalSeconds = Date().timeIntervalSince(clock0)
times.sort()
let median = times.isEmpty ? 0 : times[times.count / 2]
let longest = times.last ?? 0
print(String(format: "\nframes %d, located %d, maps %d, keyframes %d, map points %d; loading %.1f s; tracking median %.1f ms, longest %.1f ms",
             stamps.count, located, maps, keyframes, points, loadSeconds, 1000 * median, 1000 * longest))
let stats: [String: Any] = [
    "name": name, "sensor": mono ? "mono" : "mono_inertial",
    "frames": stamps.count, "located": located, "maps": maps, "keyframes": keyframes, "map_points": points,
    "load_seconds": loadSeconds, "total_seconds": totalSeconds,
    "tracking_median_ms": 1000 * median, "tracking_max_ms": 1000 * longest,
]
if let data = try? JSONSerialization.data(withJSONObject: stats, options: [.prettyPrinted, .sortedKeys]) {
    try? data.write(to: URL(fileURLWithPath: "\(name)_stats.json"))
}
slam.Release()
