//
//  main.swift (ros_export)
//  PhoneVIO: ROS 2 bridge (ROSBridge), Mac command line
//
//  Exports a recording in EuRoC layout, with a trajectory and a map if given, as one ROS 2
//  bag in MCAP (StrayScanner/ROSBridge/ROSBagExport.swift). `--selftest` writes a small bag
//  with one message of every type and known values, for checking with other readers.
//
//  build:  scripts/ros_export/build.sh <output file>
//  usage:  ros_export <recording> <out.mcap> [--trajectory <file>] [--pose-frame auto|camera|imu]
//              [--world gravity|file] [--time-unit auto|s|ns] [--ply <file>]
//              [--jpeg-quality 0.9] [--raw-images] [--path-rate 1] [--chunk-size 1048576 (0: no chunks)]
//          ros_export --selftest <out.mcap>
//    <recording>: the EuRoC folder (holding mav0) or its parent, e.g. code/runs/<rec>.
//

import CoreGraphics
import Foundation
import simd

func fail(_ s: String) -> Never {
    FileHandle.standardError.write(Data((s + "\n").utf8))
    exit(1)
}

func selftest(_ out: URL) throws {
    let w = try MCAPWriter(url: out)
    let t: Int64 = 1_700_000_000_123_456_789
    let gw = 64, gh = 48
    let gradient = (0..<(gw * gh)).map { UInt8(truncatingIfNeeded: ($0 % gw) * 4 + ($0 / gw)) }
    let cg = ROSImageCoding.grayImage(width: gw, height: gh, pixels: gradient)!

    let c1 = try w.addROS2Channel(topic: "/test/compressed", type: ROSCompressedImage.self)
    try w.write(channel: c1, logTime: UInt64(t), message: ROSCompressedImage(header: ROSHeader(nanoseconds: t, frameId: "a"),
                                                                            format: "jpeg", data: ROSImageCoding.jpeg(cg, quality: 0.95)!))
    let c2 = try w.addROS2Channel(topic: "/test/mono8", type: ROSImage.self)
    try w.write(channel: c2, logTime: UInt64(t), message: ROSImage.mono8(header: ROSHeader(nanoseconds: t, frameId: "abc"),
                                                                       width: gw, height: gh, pixels: ROSImageCoding.grayPixels(cg)!))
    let c3 = try w.addROS2Channel(topic: "/test/depth", type: ROSImage.self)
    let depth: [UInt16] = (0..<12).map { UInt16(truncatingIfNeeded: $0 * 5461 + 7) }
    try w.write(channel: c3, logTime: UInt64(t), message: ROSImage.depth16(header: ROSHeader(nanoseconds: t, frameId: "depth"),
                                                                         width: 4, height: 3, millimetres: depth))
    let c4 = try w.addROS2Channel(topic: "/test/camera_info", type: ROSCameraInfo.self)
    try w.write(channel: c4, logTime: UInt64(t), message: ROSCameraInfo.pinhole(header: ROSHeader(nanoseconds: t, frameId: "camera_optical_frame"),
                                                                              width: 640, height: 480, fx: 500.5, fy: 501.25, cx: 320.125, cy: 240.0625,
                                                                              distortion: [0.1, -0.2, 0.001, 0.002]))
    let c5 = try w.addROS2Channel(topic: "/test/imu", type: ROSImu.self)
    try w.write(channel: c5, logTime: UInt64(t), message: ROSImu(header: ROSHeader(nanoseconds: t, frameId: "imu_link"),
                                                               angularVelocity: SIMD3(0.1, -0.2, 0.3), linearAcceleration: SIMD3(0.5, 9.81, -1.25),
                                                               gyroVariance: 1e-4, accelVariance: 2e-3))
    let q = simd_normalize(simd_quatd(ix: 0.1, iy: 0.2, iz: 0.3, r: 0.9))
    let c6 = try w.addROS2Channel(topic: "/test/pose", type: ROSPoseStamped.self)
    try w.write(channel: c6, logTime: UInt64(t), message: ROSPoseStamped(header: ROSHeader(nanoseconds: t, frameId: "map"),
                                                                       pose: ROSPose(position: SIMD3(1, 2, 3), orientation: q)))
    let c7 = try w.addROS2Channel(topic: "/test/tf", type: ROSTFMessage.self)
    try w.write(channel: c7, logTime: UInt64(t), message: ROSTFMessage(transforms: [
        ROSFrames.T_link_optical.transformStamped(stamp: t, parent: "camera_link", child: "camera_optical_frame"),
        RigidTransform(rotation: q, translation: SIMD3(-1, 0.5, 2)).transformStamped(stamp: t + 1, parent: "map", child: "camera_link"),
    ]))
    let c8 = try w.addROS2Channel(topic: "/test/path", type: ROSPath.self)
    let poses = (0..<3).map { i in ROSPoseStamped(header: ROSHeader(nanoseconds: t + Int64(i), frameId: "map"),
                                                  pose: ROSPose(position: SIMD3(Double(i), Double(2 * i), -Double(i)), orientation: q)) }
    try w.write(channel: c8, logTime: UInt64(t), message: ROSPath(header: ROSHeader(nanoseconds: t, frameId: "map"), poses: poses))
    let c9 = try w.addROS2Channel(topic: "/test/points", type: ROSPointCloud2.self, qos: .latched)
    let pts: [SIMD3<Float>] = (0..<5).map { i in SIMD3(Float(i) * 0.5, -Float(i), Float(i * i) + 0.25) }
    try w.write(channel: c9, logTime: UInt64(t), message: ROSPointCloud2.xyz(header: ROSHeader(nanoseconds: t, frameId: "map"), points: pts))
    try w.close()
    print("selftest: wrote \(out.path), \(w.messageCount) messages")
}

var args = Array(CommandLine.arguments.dropFirst())
if args.first == "--selftest" {
    guard args.count == 2 else { fail("usage: ros_export --selftest <out.mcap>") }
    do { try selftest(URL(fileURLWithPath: args[1])) } catch { fail("error: \(error)") }
    exit(0)
}
guard args.count >= 2 else {
    fail("""
        usage: ros_export <recording> <out.mcap> [--trajectory <file>] [--pose-frame auto|camera|imu]
                   [--world gravity|file] [--time-unit auto|s|ns] [--ply <file>]
                   [--jpeg-quality 0.9] [--raw-images] [--path-rate 1] [--chunk-size 1048576 (0: no chunks)]
               ros_export --selftest <out.mcap>
        """)
}
let recording = URL(fileURLWithPath: args[0])
let output = URL(fileURLWithPath: args[1])
var o = ROSBagExportOptions()
var i = 2
func value() -> String {
    i += 1
    guard i < args.count else { fail("\(args[i - 1]) needs a value") }
    return args[i]
}
while i < args.count {
    switch args[i] {
    case "--trajectory": o.trajectory = URL(fileURLWithPath: value())
    case "--pose-frame": o.poseFrame = ROSBagExportOptions.PoseFrame(rawValue: value()) ?? { fail("--pose-frame: auto, camera or imu") }()
    case "--world": o.world = ROSBagExportOptions.World(rawValue: value()) ?? { fail("--world: gravity or file") }()
    case "--time-unit": o.timeUnit = TrajectoryTimeUnit(rawValue: value()) ?? { fail("--time-unit: auto, s or ns") }()
    case "--ply": o.ply = URL(fileURLWithPath: value())
    case "--jpeg-quality": o.jpegQuality = Double(value()) ?? { fail("--jpeg-quality: a number 0...1") }()
    case "--raw-images": o.rawImages = true
    case "--path-rate": o.pathRateHz = Double(value()) ?? { fail("--path-rate: a number (Hz)") }()
    case "--chunk-size": o.chunkSize = Int(value()) ?? { fail("--chunk-size: bytes") }()
    default: fail("unknown option \(args[i])")
    }
    i += 1
}

let started = Date()
do {
    var last = -1
    let report = try exportROSBag(recording: recording, to: output, options: o) { f in
        let pct = Int(f * 100)
        if pct / 10 != last / 10 { last = pct; FileHandle.standardError.write(Data("\r\(pct)%".utf8)) }
    }
    FileHandle.standardError.write(Data("\n".utf8))
    for n in report.notes { print(n) }
    print("wrote \(output.path): \(report.bytes) bytes in \(String(format: "%.1f", Date().timeIntervalSince(started))) s")
    for t in report.topics { print("  \(t.topic.padding(toLength: 26, withPad: " ", startingAt: 0)) \(t.type.padding(toLength: 30, withPad: " ", startingAt: 0)) \(t.count)") }
} catch {
    fail("error: \(error)")
}
