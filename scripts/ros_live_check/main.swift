//
//  main.swift (ros_live_replay)
//  PhoneVIO: ROS 2 bridge (ROSBridge), Mac test tool for the live part
//
//  Replays a recording in EuRoC layout (with a trajectory and a map if given) in real time
//  through ROSLivePublisher into the Foxglove WebSocket server and/or the rosbridge client,
//  exactly as the app will feed them. Used by run_check.sh with the Python checkers, and by
//  hand to look at a recording in Foxglove or ROS 2 without the phone. New code.
//
//  build:  scripts/ros_live_check/build.sh <output file>
//  usage:  ros_live_replay --selftest   (checks without a recording, selftest.swift)
//          ros_live_replay <recording> [--trajectory f] [--pose-frame auto|camera|imu]
//              [--world gravity|file] [--time-unit auto|s|ns] [--ply f]
//              [--foxglove-port 8765 | --no-foxglove] [--rosbridge ws://host:9090]
//              [--speed 1] [--max-seconds s] [--wait-subscribers n] [--wait-rosbridge]
//              [--linger 2] [--now] [--map-every 2]
//              [--image-hz 10] [--imu-hz 200] [--pose-hz 30] [--path-hz 1] [--map-hz 0.5]
//              [--max-width 640] [--jpeg-quality 0.75]
//    Stamps are the recording's own ns, or with --now shifted so the replay starts at the
//    current Unix time (what ROS 2 tools on a laptop expect).
//    At the end one line "STATS {json}" gives sent/dropped counts.
//

import CoreGraphics
import Foundation
import simd

func die(_ s: String) -> Never {
    FileHandle.standardError.write(Data((s + "\n").utf8))
    exit(1)
}

func orDie<T>(_ v: T?, _ message: String) -> T {
    guard let v = v else { die(message) }
    return v
}

func say(_ s: String) {
    FileHandle.standardError.write(Data((s + "\n").utf8))
}

var args = Array(CommandLine.arguments.dropFirst())
if args.first == "--selftest" { exit(runSelftest() ? 0 : 1) }
guard let recArg = args.first, !recArg.hasPrefix("--") else {
    die("usage: ros_live_replay <recording> [options]  (see the header of scripts/ros_live_check/main.swift)")
}
args.removeFirst()

var trajectory: URL?
var poseFrame = ROSBagExportOptions.PoseFrame.auto
var world = ROSBagExportOptions.World.gravity
var timeUnit = TrajectoryTimeUnit.auto
var ply: URL?
var foxPort: UInt16? = 8765
var rosbridgeURL: URL?
var speed = 1.0
var maxSeconds = Double.infinity
var waitSubscribers = 0
var waitRosbridge = false
var linger = 2.0
var useNow = false
var mapEvery = 2.0
var po = ROSLivePublisher.Options()

var i = 0
func next() -> String {
    i += 1
    guard i < args.count else { die("missing value after \(args[i - 1])") }
    return args[i]
}
func num(_ s: String) -> Double { orDie(Double(s), "not a number: \(s)") }
while i < args.count {
    switch args[i] {
    case "--trajectory": trajectory = URL(fileURLWithPath: next())
    case "--pose-frame": poseFrame = orDie(ROSBagExportOptions.PoseFrame(rawValue: next()), "--pose-frame auto|camera|imu")
    case "--world": world = orDie(ROSBagExportOptions.World(rawValue: next()), "--world gravity|file")
    case "--time-unit": timeUnit = orDie(TrajectoryTimeUnit(rawValue: next()), "--time-unit auto|s|ns")
    case "--ply": ply = URL(fileURLWithPath: next())
    case "--foxglove-port": foxPort = orDie(UInt16(next()), "bad port")
    case "--no-foxglove": foxPort = nil
    case "--rosbridge": rosbridgeURL = orDie(URL(string: next()), "bad URL")
    case "--speed": speed = num(next())
    case "--max-seconds": maxSeconds = num(next())
    case "--wait-subscribers": waitSubscribers = Int(num(next()))
    case "--wait-rosbridge": waitRosbridge = true
    case "--linger": linger = num(next())
    case "--now": useNow = true
    case "--map-every": mapEvery = num(next())
    case "--image-hz": po.imageMaxHz = num(next())
    case "--imu-hz": po.imuMaxHz = num(next())
    case "--pose-hz": po.poseMaxHz = num(next())
    case "--path-hz": po.pathMaxHz = num(next())
    case "--map-hz": po.mapMaxHz = num(next())
    case "--max-width": po.maxImageWidth = Int(num(next()))
    case "--jpeg-quality": po.jpegQuality = num(next())
    default: die("unknown option \(args[i])")
    }
    i += 1
}

// Recording, trajectory and map, as the bag export reads them.
let rec: EurocRecording
do { rec = try EurocRecording.load(URL(fileURLWithPath: recArg)) } catch { die("error: \(error)") }

var poses: [TrajectoryPose] = []
var poseBody = ROSLivePublisher.PoseBody.camera
var T_map_world = RigidTransform.identity
if let t = trajectory {
    do {
        poses = try readTrajectory(t, unit: timeUnit, imageTimes: rec.images.map(\.ns)).poses
    } catch { die("error: \(error)") }
    guard !poses.isEmpty else { die("no poses in \(t.path)") }
    var frame = poseFrame
    if frame == .auto { frame = t.lastPathComponent.lowercased().contains("inertial") ? .imu : .camera }
    poseBody = frame == .imu ? .imu : .camera
    let T_x_cam = frame == .imu ? rec.T_imu_cam : .identity
    let camPoses = poses.map { TrajectoryPose(ns: $0.ns, pose: $0.pose * T_x_cam) }
    if world == .gravity, let est = estimateWorldUp(poses: camPoses, imu: rec.imu, T_x_imu: rec.T_imu_cam.inverse) {
        T_map_world = gravityAlignedMap(up: est.up, firstCamera: camPoses[0].pose)
        say(String(format: "map: turned to z up (per-pose spread %.1f deg)", est.medianSpreadDeg))
    }
}
var mapPoints: [SIMD3<Float>] = []
if let p = ply {
    do { mapPoints = try readPLYPoints(p) } catch { die("error: \(error)") }
}

enum Kind: Int { case map, imu, pose, image }
var events: [(ns: Int64, kind: Kind, i: Int)] = []
for (k, im) in rec.images.enumerated() { events.append((im.ns, .image, k)) }
for (k, s) in rec.imu.enumerated() { events.append((s.ns, .imu, k)) }
for (k, p) in poses.enumerated() { events.append((p.ns, .pose, k)) }
guard let t0 = events.map(\.ns).min(), let tEnd = events.map(\.ns).max() else { die("nothing to replay") }
if !mapPoints.isEmpty {
    var t = t0
    while t <= tEnd { events.append((t, .map, 0)); t += Int64(mapEvery * 1e9) }
}
events.sort { ($0.ns, $0.kind.rawValue, $0.i) < ($1.ns, $1.kind.rawValue, $1.i) }
if maxSeconds.isFinite { events = events.filter { Double($0.ns - t0) <= maxSeconds * 1e9 } }

if useNow { po.stampOffsetNs = Int64(Date().timeIntervalSince1970 * 1e9) - t0 }
let publisher = ROSLivePublisher(options: po)
publisher.setMapFromWorld(T_map_world)

// Sinks.
var fox: FoxgloveServer?
if let port = foxPort {
    var fo = FoxgloveServer.Options()
    fo.port = port
    let s = FoxgloveServer(options: fo)
    s.onLog = { say($0) }
    s.onFailure = { die("foxglove: \($0)") }
    do { try s.start() } catch { die("foxglove: \(error)") }
    publisher.add(s)
    fox = s
}
var bridge: ROSBridgeClient?
if let u = rosbridgeURL {
    let b = ROSBridgeClient(url: u)
    b.onLog = { say($0) }
    b.connect()
    publisher.add(b)
    bridge = b
}
publisher.setCalibration(ROSLiveCalibration(camera: rec.camera, T_imu_cam: rec.T_imu_cam, gyroNoise: rec.gyroNoise,
                                            accelNoise: rec.accelNoise, imuRateHz: rec.imuRateHz), stampNs: t0)

// Wait for listeners.
let waitStart = Date()
while true {
    let foxOK = waitSubscribers == 0 || (fox?.subscribedClientCount ?? 0) >= waitSubscribers
    let rbOK = !waitRosbridge || bridge?.currentState == .connected
    if foxOK && rbOK { break }
    if Date().timeIntervalSince(waitStart) > 120 { die("gave up waiting for clients") }
    Thread.sleep(forTimeInterval: 0.05)
}
if waitSubscribers > 0 || waitRosbridge { Thread.sleep(forTimeInterval: 0.5) }
say("replaying \(events.count) events, \(String(format: "%.1f", Double(tEnd - t0) / 1e9)) s at speed \(speed)")

// Replay in real time (scaled by speed).
let wall0 = DispatchTime.now().uptimeNanoseconds
for e in events {
    let due = wall0 + UInt64(Double(e.ns - t0) / speed)
    let now = DispatchTime.now().uptimeNanoseconds
    if due > now { usleep(useconds_t(min(Double(due - now) / 1000, 1e6))) }
    switch e.kind {
    case .imu:
        let s = rec.imu[e.i]
        publisher.publishIMU(ns: s.ns, gyro: s.gyro, accel: s.accel)
    case .pose:
        let p = poses[e.i]
        publisher.publishPose(ns: p.ns, T_world_body: p.pose, body: poseBody)
    case .map:
        publisher.publishMapPoints(ns: e.ns, points: mapPoints)
    case .image:
        let im = rec.images[e.i]
        // ImageIO decodes lazily: frames the publisher drops are never decoded.
        guard let cg = ROSImageCoding.load(im.url) else { die("cannot read \(im.url.path)") }
        publisher.publishCameraFrame(ns: im.ns, image: cg)
    }
}
Thread.sleep(forTimeInterval: linger)

// Statistics.
var stats: [String: Any] = [:]
var pub: [String: Any] = [:]
for (k, v) in publisher.statistics() { pub[k] = ["sent": v.sent, "dropped": v.dropped, "busy": v.busy] }
stats["publisher"] = pub
if let f = fox { stats["foxglove"] = f.clientStatistics().map { ["client": $0.name, "sent": $0.sent, "dropped": $0.dropped] } }
if let b = bridge { let s = b.statistics(); stats["rosbridge"] = ["sent": s.sent, "dropped": s.dropped] }
stats["t0"] = t0
stats["stampOffsetNs"] = po.stampOffsetNs
let data = try! JSONSerialization.data(withJSONObject: stats, options: [.sortedKeys])
print("STATS " + String(decoding: data, as: UTF8.self))
fflush(stdout)
bridge?.disconnect()
fox?.stop()
Thread.sleep(forTimeInterval: 0.3)
