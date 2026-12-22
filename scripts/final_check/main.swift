//
//  Runs the app's pass over a finished recording (OurVIO/RecordingPass.swift) on a recording
//  folder as the app stores it: rgb.mp4, odometry.csv, imu.csv. The Mac check of what the
//  phone computes after a recording.
//
//  build:  ./build.sh [<out binary>]   (../our_vio_build.sh)
//  usage:  final_check <recording folder> <out.txt> [name=value ...]
//          TUM-VI recordings need their lens: $(cat <recording>/lens.txt)
//  output: <out.txt>      time [ns, IMU clock] x y z qx qy qz qw
//          <out.txt>.log  the pass's log; last lines: summary
//          <out.txt>.seg  per frame: located, map segment, position from vision
//          <out.txt>.fit  per frame: time, fitting points
//
import Foundation
import simd

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: final_check <recording folder> <out.txt> [name=value ...]"); exit(1) }
var cfg = RecordingPassConfig()
// The app's place vocabulary, from the repository (the app has it in its bundle).
if cfg.localMap.vocabulary == nil {
    cfg.localMap.vocabulary = try? PlaceVocabulary.load(from: URL(fileURLWithPath: #filePath).deletingLastPathComponent()
        .appendingPathComponent("../../PhoneVIO/places.pvoc").standardizedFileURL)
}
var resultFolder: String?   // also write trajectory.txt and map.ply there, as the app does
var byTheLight = false      // join=1: runRecordingPassByTheLight, as the app runs it; else one run at fps
for a in args.dropFirst(3) {
    let kv = a.split(separator: "=")
    if kv[0] == "folder" { resultFolder = String(kv[1]); continue }
    if kv[0] == "vocab" {   // the place vocabulary for relocalisation (scripts/vocab_train)
        cfg.localMap.vocabulary = try! PlaceVocabulary.load(from: URL(fileURLWithPath: String(kv[1]))); continue
    }
    if setTrackerOption(&cfg.tracker, String(kv[0]), String(kv[1])) { continue }
    let v = Double(kv[1])!
    switch kv[0] {
    case "seed": cfg.odometry.seed = UInt64(v)
    case "fps": cfg.frameRate = v
    case "assumed": cfg.assumedDelay = v                  // s
    case "estimate": cfg.estimateDelay = v > 0
    case "loop": cfg.loopClosing = v > 0
    case "loopWeight": cfg.wholeFitConfig.loopWeight = v
    case "windowDeg": cfg.loop.windowDeg = v
    case "wholeFit": cfg.wholeFit = v > 0
    case "features": cfg.features.on = v > 0                // keyframe features (KeyframeFeatures.swift)
    case "localMap": cfg.localMap.on = v > 0                // tracking against the local map (LocalMapSearch.swift)
    case "refind": cfg.localMap.refind = v > 0
    case "recover": cfg.localMap.recover = v > 0
    case "recoverSeconds": cfg.localMap.recoverSeconds = v
    case "recoverWindowPx": cfg.localMap.recoverWindowPx = Int(v)
    case "windowPx": cfg.localMap.windowPx = Int(v)
    case "mapAdopt": cfg.localMap.adopt = v > 0
    case "recoverMinInliers": cfg.localMap.recoverMinInliers = Int(v)
    case "mapRows": cfg.localMap.detailRows = Int(v)
    case "reloc": cfg.localMap.relocate = v > 0
    case "join": cfg.localMap.join = v > 0
    case "joinAfter": cfg.localMap.joinAfter = Int(v)
    case "joinMinInliers": cfg.localMap.joinMinInliers = Int(v)
    case "joinTolerance": cfg.localMap.joinTolerance = v
    case "joinMaxScale": cfg.localMap.joinMaxScale = v
    case "joinSameTracks": cfg.localMap.joinSameTracks = v > 0
    case "joinApply": cfg.localMap.joinApply = v > 0
    case "reread": cfg.localMap.reread = v > 0
    case "ringFrames": cfg.localMap.ringFrames = Int(v)
    case "release": cfg.localMap.releaseOlder = v > 0
    case "fuse": cfg.localMap.fuse = v > 0
    case "fuseRadius": cfg.localMap.fuseRadiusPx = Float(v)
    case "fuseDepth": cfg.localMap.fuseDepthShare = v
    case "relocSeconds": cfg.localMap.relocSeconds = v
    case "relocHold": cfg.localMap.relocHoldSeconds = v
    case "relocMinMatches": cfg.localMap.relocMinMatches = Int(v)
    case "relocCandidates": cfg.localMap.relocCandidates = Int(v)
    case "relocCorners": cfg.localMap.relocMatchCorners = v > 0
    case "maxHamming": cfg.localMap.maxHamming = Int(v)
    case "ratio": cfg.localMap.ratio = Float(v)
    case "refine": cfg.localMap.refine = v > 0
    case "minNCC": cfg.localMap.minNCC = Float(v)
    case "mapFast": cfg.localMap.fastThreshold = Float(v)
    case "recoverBelow": cfg.tracker.recoverBelow = Float(v)
    case "lowAngleBelow": cfg.odometry.lowAngleBelow = Int(v)
    case "holdDeg": cfg.odometry.holdDeg = v
    case "minPoseInliers": cfg.odometry.minPoseInliers = Int(v)
    case "meshSeed": cfg.odometry.meshSeed = Int(v)                 // depth for new points from the mesh (OurVIO/MeshDepth.swift)
    case "meshSeedBelow": cfg.odometry.meshSeedBelow = Int(v)
    case "meshLocate": cfg.odometry.meshLocate = Int(v)
    case "meshLongest": cfg.odometry.meshKnobs.longestEdge = v
    case "meshJump": cfg.odometry.meshKnobs.depthJump = v
    case "meshNarrowest": cfg.odometry.meshKnobs.narrowestDeg = v
    case "meshPrune": cfg.odometry.meshPrune = v
    case "meshChain": cfg.odometry.meshChain = Int(v)
    case "cullBelow": cfg.odometry.cullBelow = v
    case "cullAfter": cfg.odometry.cullAfter = Int(v)
    case "lowAngleDeg": cfg.odometry.lowAngleDeg = v
    case "wfMeshOutlier": cfg.wholeFitConfig.meshOutlier = v   // the mesh in the whole fit (OurVIO/WholeFit.swift)
    case "wfMeshFlat": cfg.wholeFitConfig.meshFlat = v
    case "wfMeshFlatTol": cfg.wholeFitConfig.meshFlatTol = v
    case "wfMeshLow": cfg.wholeFitConfig.meshLowParallax = v
    case "wfMeshEvery": cfg.wholeFitConfig.meshEvery = Int(v)
    case "preroll": cfg.usePreroll = v > 0                 // what was kept from before the recording (preroll/)
    case "join": byTheLight = v > 0                      // the rate by the light, as the app runs the pass
    case "k1": cfg.distortionK1 = Float(v)
    case "k2": cfg.distortionK2 = Float(v)
    case "fisheye1", "fisheye2", "fisheye3", "fisheye4":   // equidistant fisheye k1-k4, TUM-VI
        if cfg.fisheye.count != 4 { cfg.fisheye = [0, 0, 0, 0] }
        cfg.fisheye[Int(String(kv[0].last!))! - 1] = Float(v)
    case "fisheyeMaxDeg": cfg.fisheyeMaxDeg = Float(v)
    case "leverX": cfg.leverArm.x = v                     // m, accelerometer from the camera centre, camera axes
    case "leverY": cfg.leverArm.y = v
    case "leverZ": cfg.leverArm.z = v
    case "leverEstimate": cfg.estimateLeverArm = v > 0
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}
do {
    let directory = URL(fileURLWithPath: args[1])
    let out = byTheLight ? try runRecordingPassByTheLight(directory: directory, config: cfg).out
                         : try runRecordingPass(directory: directory, config: cfg)
    let res = out.result
    try trajectoryText(res, clockOffset: out.clockOffset).write(toFile: args[2], atomically: true, encoding: .utf8)
    var segText = "# time_ns located segment from_vision\n"
    for k in 0..<res.t.count {
        segText += String(format: "%.0f %d %d %d\n", (res.t[k] + out.clockOffset) * 1e9, res.odometry.posed[k] ? 1 : 0,
                          k < res.odometry.segment.count ? res.odometry.segment[k] : -1, res.fromVision[k] ? 1 : 0)
    }
    try segText.write(toFile: args[2] + ".seg", atomically: true, encoding: .utf8)
    if let folder = resultFolder {
        try FileManager.default.createDirectory(atPath: folder, withIntermediateDirectories: true)
        try trajectoryText(res, clockOffset: out.clockOffset).write(toFile: folder + "/trajectory.txt", atomically: true, encoding: .utf8)
        try plyText(out.points, colors: out.colors).write(toFile: folder + "/map.ply", atomically: true, encoding: .utf8)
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
    if let first = res.valid.firstIndex(of: true), let last = res.valid.lastIndex(of: true), last > first {
        report += String(format: "start to end %.3f m", simd_length(res.p[last] - res.p[first]))
        if let plain = out.plain, plain.count == res.p.count {
            report += String(format: " with loop closing (%d places recognised), %.3f m without, from the same run", out.loops.count, simd_length(plain[last] - plain[first]))
        }
        report += "\n"
    }
    report += String(format: "fitting points in all frames %d, located frames %d\n", res.odometry.fitting.reduce(0, +), res.odometry.posed.filter { $0 }.count)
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
