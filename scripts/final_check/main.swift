//
//  Runs the app's pass over a finished recording (OurVIO/RecordingPass.swift) on a recording
//  folder as the app stores it: rgb.mp4, odometry.csv, imu.csv. The Mac check of what the
//  phone computes after a recording.
//
//  build:  ./build.sh [<out binary>]   (Our VIO's sources, StrayScanner/OurVIO, with the app's readers of a
//          recording; ../our_vio_build.sh)
//  usage:  final_check <recording folder> <out.txt> [name=value ...]
//  output: <out.txt>      time [ns, IMU clock] x y z qx qy qz qw
//          <out.txt>.log  last line: summary, as scripts/vio_check writes it
//          <out.txt>.mounting.json  with mounting=1 or 2: the camera-IMU rotation from the recording
//                         (MountingCalibration.swift; its line is also the first of the .log)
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
    if kv[0] == "residuals" { cfg.wholeFitConfig.residualDump = URL(fileURLWithPath: String(kv[1])); continue }   // whole fit: misfit per observation
    if kv[0] == "dumpOdometry" { cfg.dumpOdometry = URL(fileURLWithPath: String(kv[1])); continue }
    let v = Double(kv[1])!
    switch kv[0] {
    case "seed": cfg.odometry.seed = UInt64(v)
    case "triUnc": cfg.odometry.triUncertaintyPx = v   // px at 480 rows, 0 off (OdometryConfig.triUncertaintyPx)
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
    case "segSigma": cfg.align.segmentStepSigma = v
    case "scaleStep": cfg.align.scaleStepSigma = v
    case "pathSide": cfg.align.pathSide = v
    case "shortSpan": cfg.align.shortSpan = v   // s, an extra shorter stencil (InertialAlignConfig.shortSpan)
    case "stencilVis": cfg.align.stencilVisualSigma = v   // m, stencils weighted by the accelerometer noise (InertialAlignConfig.stencilVisualSigma)
    case "lever": cfg.align.leverArm = v > 0   // lever arm as unknowns of the alignment (InertialAlignConfig.leverArm)
    case "pathSideWeak": cfg.align.pathSideWeak = v
    case "weakBelow": cfg.align.weakBelow = v
    case "strongAbove": cfg.align.strongAbove = v
    case "kfMaxGap": cfg.odometry.kfMaxGap = Int(v)
    case "baWindow": cfg.odometry.window = Int(v)
    // for the search over settings (docs/OWN_VIO.md, "A few settings to choose from")
    case "quality": cfg.tracker.quality = Float(v)
    case "iterations": cfg.tracker.iterations = Int(v)
    case "detectOver": cfg.tracker.detectOver = Float(v)
    case "outlier": cfg.tracker.outlier = Float(v)
    case "geoGate": cfg.tracker.geometricGate = Float(v)   // px at 240 rows, 0 off (LiveTrackerConfig.geometricGate)
    case "minTexture": cfg.tracker.minTexture = Float(v)
    case "verify": cfg.tracker.verify = v > 0
    case "initParallax": cfg.odometry.initParallaxDeg = v
    case "triParallax": cfg.odometry.triParallaxDeg = v
    case "trace": cfg.odometry.trace = v > 0
    case "readout": cfg.readout = v / 1000   // ms
    case "estimateReadout": cfg.estimateReadout = v > 0
    case "inject": cfg.injectReadout = v / 1000   // ms
    case "readoutColumns": cfg.readoutAlongColumns = v > 0
    case "stuckBelow": cfg.tracker.stuckBelow = Float(v)
    case "stuckAfter": cfg.tracker.stuckAfter = Float(v)
    case "stuckShare": cfg.tracker.stuckShare = Float(v)
    case "stuckCount": cfg.tracker.stuckCountOnly = v > 0
    case "countAbove": cfg.tracker.countAbove = Float(v)
    case "probation": cfg.probation = v   // s
    case "probationBelow": cfg.probationBelow = Float(v)
    case "stitchSeed": cfg.stitchSeed = Int(v)
    case "stitchEvery": cfg.stitchEvery = v
    case "stitchJoin": cfg.stitchJoin = v > 0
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
    case "biasSigma": cfg.odometry.biasSigma = v   // rad/s: how far vision may turn a frame's orientation away from the gyro's
    case "biasGain": cfg.odometry.biasGain = v
    case "k1": cfg.distortionK1 = Float(v)
    case "k2": cfg.distortionK2 = Float(v)
    case "fisheye1", "fisheye2", "fisheye3", "fisheye4":   // equidistant fisheye k1-k4 (RecordingPassConfig.fisheye), TUM-VI
        if cfg.fisheye.count != 4 { cfg.fisheye = [0, 0, 0, 0] }
        cfg.fisheye[Int(String(kv[0].last!))! - 1] = Float(v)
    case "fisheyeMaxDeg": cfg.fisheyeMaxDeg = Float(v)
    case "leverX": cfg.leverArm.x = v   // m, accelerometer from the camera centre in camera axes (RecordingPassConfig.leverArm); lever_arm.txt of make_recording.py
    case "leverY": cfg.leverArm.y = v
    case "leverZ": cfg.leverArm.z = v
    case "leverEstimate": cfg.estimateLeverArm = v > 0   // estimated by the alignment when not given (RecordingPassConfig.estimateLeverArm)
    case "zeroVelocity": cfg.align.zeroVelocity = v   // m/s; 0 off
    case "rejoin": cfg.rejoin = v > 0
    case "wholeFit": cfg.wholeFit = v > 0            // one fit over the whole recording after the pass
    case "wholeFitEvery": cfg.wholeFitEvery = Int(v)
    case "wholeFitLoops": cfg.wholeFitLoops = v > 0   // with loop=1: a place seen again as a tie in the fit
    case "wholeFitArkit": cfg.wholeFitArkit = v > 0   // ARKit's motion between frames as a term of the fit
    case "wholeFitDepth": cfg.wholeFitDepth = v > 0   // the LiDAR's distance to the tracked points as a term of the fit
    case "depthFloor": cfg.wholeFitConfig.depthFloor = v
    case "depthRelative": cfg.wholeFitConfig.depthRelative = v
    case "loopSigma": cfg.wholeFitConfig.loopSigma = v
    case "arkitStep": cfg.wholeFitConfig.arkitStep = v
    case "arkitRelative": cfg.wholeFitConfig.arkitRelative = v
    case "arkitDeg": cfg.wholeFitConfig.arkitDeg = v
    case "tieHuber": cfg.wholeFitConfig.tieHuber = v
    case "frameWeight": cfg.wholeFitConfig.frameWeight = Int(v)   // 1 by brightness, 2 by brightness and number of points, 3 per track by its length
    case "frameWeightShuffle": cfg.wholeFitConfig.frameWeightShuffle = UInt64(v)   // the null: the same factors on random frames
    case "frameWeightMost": cfg.wholeFitConfig.frameWeightMost = v
    case "pixelSigma": cfg.wholeFitConfig.pixelSigma = v
    case "estimateCamera": cfg.wholeFitConfig.estimateCamera = v > 0   // readout time and k1 as unknowns of the whole fit
    case "dropRow": cfg.dropRowOfLostFrame = v > 0   // 0: pictures paired with the rows as before the fix of 2 Dec
    case "trackEvery": cfg.wholeFitConfig.trackEvery = Int(v)   // every n-th observation of a long track
    case "trackEveryFrom": cfg.wholeFitConfig.trackEveryFrom = Int(v)
    case "trackEveryShuffle": cfg.wholeFitConfig.trackEveryShuffle = UInt64(v)   // the null: as many left out, at random
    case "delayOffset": cfg.delayOffset = v / 1000   // ms, added to the delay found
    case "handover": cfg.odometry.handover = v > 0
    case "handoverSame": cfg.odometry.handoverSameMap = v > 0
    case "handoverMin": cfg.odometry.handoverMinPoints = Int(v)
    case "handoverMisfit": cfg.odometry.handoverMisfit = v
    case "lowAngleBelow": cfg.odometry.lowAngleBelow = Int(v)
    case "lowAngle": cfg.odometry.lowAngleDeg = v
    case "rotationOnly": cfg.odometry.rotationOnlyLongest = v   // s; 0 off
    case "rotationOnlyDeg": cfg.odometry.rotationOnlyDeg = v
    case "dimBelow": cfg.dimBelow = Float(v)
    case "dimHysteresis": cfg.dimHysteresis = Float(v)
    case "dimDwell": cfg.dimDwell = v
    case "rotationOnlyDim": cfg.odometry.rotationOnlyDimBelow = Float(v)
    case "handoverShare": cfg.odometry.handoverMinShare = v
    case "handoverFitted": cfg.odometry.handoverFittedOnly = v > 0
    case "rejoinWindow": cfg.rejoinConfig.windowDeg = v
    case "rejoinBefore": cfg.rejoinConfig.before = v
    case "rejoinAfter": cfg.rejoinConfig.after = v
    case "rejoinKeep": cfg.rejoinConfig.keepMaps = v > 0
    case "rejoinMin": cfg.rejoinConfig.minLocated = Int(v)
    case "stillGyro": cfg.align.stillGyro = v
    case "stillAccel": cfg.align.stillAccel = v
    case "mounting": cfg.mountingCalibration = MountingCalibration(rawValue: Int(v)) ?? .off   // 0 off, 1 measure, 2 apply when trusted
    case "mountingMinPairs": cfg.mountingCheck.minPairs = Int(v)
    case "mountingMinExcitation": cfg.mountingCheck.minExcitation = v
    case "mountingMaxHalves": cfg.mountingCheck.maxHalvesDeg = v
    case "mountingMaxResidual": cfg.mountingCheck.maxResidual = v
    case "mountingSpan": cfg.mountingCheck.span = v
    case "mountingRounds": cfg.mountingCheck.rounds = Int(v)
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}
do {
    let out = try runRecordingPass(directory: URL(fileURLWithPath: args[1]), config: cfg)
    let res = out.result
    try trajectoryText(res, clockOffset: out.clockOffset).write(toFile: args[2], atomically: true, encoding: .utf8)
    if let m = out.mounting {
        var d = m.json
        d["applied"] = out.mountingApplied
        try JSONSerialization.data(withJSONObject: d, options: [.prettyPrinted, .sortedKeys]).write(to: URL(fileURLWithPath: args[2] + ".mounting.json"))
    }
    // Beside the path, per frame on the path's clock: located by the map, map segment, and position
    // from vision (1) or carried (0); for the bridgeability check of step 4e.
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
    if out.readoutScan != nil || out.readout != 0 {
        report += String(format: "readout time used %.2f ms", 1000 * out.readout)
        if let s = out.readoutScan {
            report += String(format: "; measured %.2f ms (%@); fitting points per candidate:", 1000 * s.readout, s.trusted ? "a peak inside the range" : "no peak, not used")
            for c in s.counts { report += String(format: " %.0f:%d", 1000 * c.readout, c.fitting) }
        }
        report += "\n"
    }
    if let first = res.valid.firstIndex(of: true), let last = res.valid.lastIndex(of: true), last > first {
        report += String(format: "start to end %.3f m", simd_length(res.p[last] - res.p[first]))
        if let plain = out.plain, plain.count == res.p.count {
            report += String(format: " with loop closing (%d places recognised), %.3f m without, from the same run", out.loops.count, simd_length(plain[last] - plain[first]))
        }
        report += "\n"
    }
    report += String(format: "fitting points in all frames %d, located frames %d\n", res.odometry.fitting.reduce(0, +), res.odometry.posed.filter { $0 }.count)
    // Back at the mark: marks.csv (header `timestamp`, the recording's start, then one line per tap on
    // the marked spot, on the frames' clock, as odometry.csv) gives the truth from the floor: the
    // distance of the path at each later mark from the path at the first mark, which should be zero.
    let marksURL = URL(fileURLWithPath: args[1]).appendingPathComponent("marks.csv")
    if let text = try? String(contentsOf: marksURL, encoding: .utf8) {
        let marks = text.split(whereSeparator: \.isNewline).dropFirst().compactMap { Double($0.split(separator: ",")[0].trimmingCharacters(in: .whitespaces)) }
        let valid = res.t.indices.filter { res.valid[$0] }
        func pose(at tq: Double) -> (V3, Double)? {
            guard let k = valid.min(by: { abs(res.t[$0] + out.clockOffset - tq) < abs(res.t[$1] + out.clockOffset - tq) }) else { return nil }
            return (res.p[k], abs(res.t[k] + out.clockOffset - tq))
        }
        if marks.count >= 2, let (p0, d0) = pose(at: marks[0]) {
            var line = String(format: "marks: %d; first at %.2f s (nearest pose %.0f ms away); distance from the first mark at the later ones:", marks.count, marks[0] - marks[0], 1000 * d0)
            for tm in marks.dropFirst() {
                if let (p, d) = pose(at: tm) {
                    line += String(format: " %.2f s: %.3f m%@", tm - marks[0], simd_length(p - p0), d > 0.1 ? String(format: " (pose %.0f ms away)", 1000 * d) : "")
                }
            }
            report += line + "\n"
        } else {
            report += "marks: \(marks.count), too few to compare\n"
        }
    }
    do {   // the fit's size per map segment, for checks (stitching, choosing among runs)
        let sc = res.scale
        // the fit's size per map segment (median over its frames), for the stitching check
        var per: [Int: [Double]] = [:]
        for k in 0..<min(sc.count, res.odometry.segment.count) where res.odometry.segment[k] >= 0 && sc[k].isFinite {
            per[res.odometry.segment[k], default: []].append(sc[k])
        }
        report += "scale per map segment:" + per.keys.sorted().map { s in String(format: " %d:%.3f", s, median(per[s]!)) }.joined() + "\n"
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
