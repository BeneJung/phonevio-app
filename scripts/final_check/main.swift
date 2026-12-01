//
//  Runs the app's pass over a finished recording (RecordingPass.swift) on a recording
//  folder as the app stores it: rgb.mp4, odometry.csv, imu.csv. The Mac check of what the
//  phone computes after a recording.
//
//  build:  swiftc -O ../../StrayScanner/Guidance/LiveTracker.swift ../../StrayScanner/Guidance/RecordingPass.swift \
//              ../../StrayScanner/Odometry/*.swift main.swift -o final_check
//  usage:  final_check <recording folder> <out.txt> [name=value ...]
//  output: <out.txt>      time [ns, IMU clock] x y z qx qy qz qw
//          <out.txt>.log  last line: summary, as scripts/vio_check writes it
//
import Foundation
import simd

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: final_check <recording folder> <out.txt> [name=value ...]"); exit(1) }
var cfg = RecordingPassConfig()
var resultFolder: String?   // write trajectory.txt and map.ply there, as the app does, and a picture of the map
for a in args.dropFirst(3) {
    let kv = a.split(separator: "=")
    if kv[0] == "tracks" { cfg.dumpTracks = URL(fileURLWithPath: String(kv[1])); continue }
    if kv[0] == "folder" { resultFolder = String(kv[1]); continue }
    let v = Double(kv[1])!
    switch kv[0] {
    case "seed": cfg.odometry.seed = UInt64(v)
    case "height": cfg.tracker.workingHeight = Int(v)
    case "minDistance": cfg.tracker.minDistance = Float(v)
    case "window": cfg.tracker.window = Int(v)
    case "fb": cfg.tracker.forwardBackward = Float(v)
    case "border": cfg.tracker.border = Int(v)
    case "gainRadius": cfg.tracker.gainRadius = Int(v)
    case "maxPoints": cfg.tracker.maxPoints = Int(v)
    case "levels": cfg.tracker.levels = Int(v)
    case "fps": cfg.frameRate = v
    case "assumed": cfg.assumedDelay = v
    case "estimate": cfg.estimateDelay = v > 0
    case "search": cfg.delaySearch = v
    case "linear": cfg.linear = v > 0
    case "everyNth": cfg.everyNth = Int(v)
    case "preroll": cfg.usePreroll = v > 0
    case "perFrame": cfg.perFrameIntrinsics = v > 0
    case "odometryEvery": cfg.odometryEvery = Int(v)
    case "segSigma": InertialAlignConfig.checkSegmentStepSigma = v
    case "scaleStep": InertialAlignConfig.checkScaleStepSigma = v
    case "pathSide": InertialAlignConfig.checkPathSide = v
    case "pathSideWeak": InertialAlignConfig.checkPathSideWeak = v
    case "weakBelow": InertialAlignConfig.checkWeakBelow = v
    case "strongAbove": InertialAlignConfig.checkStrongAbove = v
    case "kfMaxGap": cfg.odometry.kfMaxGap = Int(v)
    case "baWindow": cfg.odometry.window = Int(v)
    // for the search over settings (docs/OWN_VIO.md, "A few settings to choose from")
    case "quality": cfg.tracker.quality = Float(v)
    case "iterations": cfg.tracker.iterations = Int(v)
    case "detectOver": cfg.tracker.detectOver = Float(v)
    case "outlier": cfg.tracker.outlier = Float(v)
    case "minTexture": cfg.tracker.minTexture = Float(v)
    case "verify": cfg.tracker.verify = v > 0
    case "initParallax": cfg.odometry.initParallaxDeg = v
    case "triParallax": cfg.odometry.triParallaxDeg = v
    case "trace": cfg.odometry.trace = v > 0
    case "stuckBelow": cfg.tracker.stuckBelow = Float(v)
    case "stuckAfter": cfg.tracker.stuckAfter = Float(v)
    case "stuckShare": cfg.tracker.stuckShare = Float(v)
    case "perCell": cfg.odometry.perCell = Int(v)
    case "cellSize": cfg.odometry.cellSize = v
    case "loop": cfg.loopClosing = v > 0
    case "loopTight": cfg.loop.tightPx = v
    case "loopShare": cfg.loop.minShare = v
    case "loopMatches": cfg.loop.minMatches = Int(v)
    case "loopWindow": cfg.loop.windowDeg = v
    case "loopCorners": cfg.loop.corners = Int(v)
    case "loopRatio": cfg.loop.ratio = v
    case "loopRadius": cfg.loop.radius = v
    case "loopGap": cfg.loop.minGap = v
    case "loopInliers": cfg.loop.minInliers = Int(v)
    case "loopHamming": cfg.loop.maxHamming = Int(v)
    case "loopAngle": cfg.loop.maxAngleDeg = v
    case "bundle": cfg.odometry.bundleAdjust = v > 0
    case "reprojPx": cfg.odometry.reprojPx = v
    case "minPoseInliers": cfg.odometry.minPoseInliers = Int(v)
    case "kfParallax": cfg.odometry.kfParallaxDeg = v
    case "kfMinShared": cfg.odometry.kfMinShared = v
    case "ransac": cfg.odometry.ransacIterations = Int(v)
    case "baEvaluations": cfg.odometry.baEvaluations = Int(v)
    case "anchors": cfg.odometry.anchors = Int(v)
    case "inertial": cfg.odometry.inertial = v > 0
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}
do {
    let out = try runRecordingPass(directory: URL(fileURLWithPath: args[1]), config: cfg)
    let res = out.result
    try trajectoryText(res, clockOffset: out.clockOffset).write(toFile: args[2], atomically: true, encoding: .utf8)
    if let folder = resultFolder {
        try FileManager.default.createDirectory(atPath: folder, withIntermediateDirectories: true)
        try trajectoryText(res, clockOffset: out.clockOffset).write(toFile: folder + "/trajectory.txt", atomically: true, encoding: .utf8)
        try plyText(out.points, colors: out.colors).write(toFile: folder + "/map.ply", atomically: true, encoding: .utf8)
        if let up = res.up {
            try JSONSerialization.data(withJSONObject: ["up": [up.x, up.y, up.z]]).write(to: URL(fileURLWithPath: folder + "/summary.json"))
        }
        let s = mapSnapshot(res, points: out.points, colors: out.colors, pathLength: out.pathLength)
        func v(_ a: SIMD3<Float>) -> [Float] { [a.x, a.y, a.z] }
        let d: [String: Any] = ["time": s.time, "frames": s.frames, "points": s.points.map(v), "path": s.path.map(v),
                                "colors": s.colors.map { [Int($0.x), Int($0.y), Int($0.z)] },
                                "position": v(s.position), "forward": v(s.forward), "up": v(s.up), "located": s.located,
                                "hasMap": s.hasMap, "metric": s.metric, "pathLength": s.pathLength, "maps": s.maps]
        try JSONSerialization.data(withJSONObject: d).write(to: URL(fileURLWithPath: folder + "/shot.json"))
    }
    let n = res.t.count
    let vision = Double(res.fromVision.filter { $0 }.count) / Double(max(n, 1))
    let maps = (res.odometry.segment.max() ?? -1) + 1
    var report = res.odometry.log.joined(separator: "\n") + "\n"
    if let e = out.delayEstimate {
        report += String(format: "camera delay %.2f ms (%@; halves %.2f and %.2f ms, correlation %.3f, residual %.4f rad/s, %d pairs); used %.2f ms\n",
                         1000 * e.delay, e.trusted ? "trusted" : "not trusted", 1000 * e.halves.0, 1000 * e.halves.1, e.correlation,
                         e.residual, e.pairs, 1000 * out.delay)
    } else {
        report += String(format: "camera delay not estimated; used %.2f ms\n", 1000 * out.delay)
    }
    report += String(format: "%d frames at %d rows; tracking %.1f s (%.1f ms per frame), odometry and fit %.2f s; path %.2f m\n",
                     n, out.rows, out.trackSeconds, 1000 * out.trackSeconds / Double(max(n, 1)), out.odometrySeconds, out.pathLength)
    report += String(format: "metres from %@, maps %d, by vision %.1f %%, points %d, keyframes %d, %.2f s\n", res.metresFrom, maps,
                     100 * vision, res.odometry.points.count, res.odometry.keyframes.count, out.odometrySeconds)
    try report.write(toFile: args[2] + ".log", atomically: true, encoding: .utf8)
    try zip(res.t, res.odometry.fitting).map { String(format: "%.3f %d", $0.0, $0.1) }.joined(separator: "\n").write(toFile: args[2] + ".fit", atomically: true, encoding: .utf8)
    print(report.split(separator: "\n").suffix(3).joined(separator: "\n"))
} catch {
    print("failed: \(error)")
    exit(2)
}
