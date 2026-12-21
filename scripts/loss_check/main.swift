//
//  Replays a recording as the app stores it (rgb.mp4, odometry.csv, imu.csv) through the live
//  odometry and lists every loss of the map with what was going on before it. The video is tracked
//  once (the tracker and the 30 pictures per second are the same live and in the pass), then the
//  live odometry runs on those tracks once per variant and seed, so many settings cost little.
//
//  build:  ./build.sh [<out binary>]
//  usage:  loss_check <recording folder> <out prefix> [seeds=3] [fisheye1=..]... [<variant>:<name>=<value>,...]...
//          "base" (no changes) always runs; TUM-VI recordings need $(cat <recording>/lens.txt)
//  output: <prefix>_<variant>_s<seed>.txt   the live path, time [ns] x y z qx qy qz qw
//          <prefix>_losses.csv              one line per loss
//          <prefix>_runs.csv                one line per run
//          <prefix>_trace.csv               per frame of base, seed 0: what the odometry had to work with
//
import Foundation
import simd

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: loss_check <recording folder> <out prefix> [seeds=3] [<variant>:<name>=<value>,...]..."); exit(1) }
let name = URL(fileURLWithPath: args[1]).lastPathComponent, prefix = args[2]
var pass = RecordingPassConfig()
pass.loopClosing = false      // no pictures described: the live chain closes no loops
var seeds = 3
var variants: [(name: String, set: [(String, Double)])] = [("base", [])]
for a in args.dropFirst(3) {
    if let colon = a.firstIndex(of: ":") {
        let set = a[a.index(after: colon)...].split(separator: ",").map { s -> (String, Double) in
            let kv = s.split(separator: "=")
            return (String(kv[0]), Double(kv[1])!)
        }
        variants.append((String(a[..<colon]), set))
        continue
    }
    let kv = a.split(separator: "="), v = Double(kv[1])!
    switch kv[0] {
    case "seeds": seeds = Int(v)
    case "recoverBelow": pass.tracker.recoverBelow = Float(v)
    case "fps": pass.frameRate = v
    case "k1": pass.distortionK1 = Float(v)
    case "k2": pass.distortionK2 = Float(v)
    case "fisheye1", "fisheye2", "fisheye3", "fisheye4":
        if pass.fisheye.count != 4 { pass.fisheye = [0, 0, 0, 0] }
        pass.fisheye[Int(String(kv[0].last!))! - 1] = Float(v)
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}

func apply(_ set: [(String, Double)], to o: inout OdometryConfig) {
    for (key, v) in set {
        switch key {
        case "lowAngleBelow": o.lowAngleBelow = Int(v)
        case "lowAngleDeg": o.lowAngleDeg = v
        case "holdDeg": o.holdDeg = v
        case "minPoseInliers": o.minPoseInliers = Int(v)
        case "triParallaxDeg": o.triParallaxDeg = v
        case "initParallaxDeg": o.initParallaxDeg = v
        case "initMinTracks": o.initMinTracks = Int(v)
        case "reprojPx": o.reprojPx = v
        case "biasSigma": o.biasSigma = v
        case "ransacIterations": o.ransacIterations = Int(v)
        case "kfMaxGap": o.kfMaxGap = Int(v)
        case "window": o.window = Int(v)
        default: print("unknown setting \(key)"); exit(1)
        }
    }
}

let lane = try trackRecording(directory: URL(fileURLWithPath: args[1]), config: pass)
let N = lane.t.count
let ids = lane.ids.map { $0.map { Int($0) } }
let tracks = (0..<N).map { k in
    zip(ids[k], lane.rays[k]).map { (id: $0, x: $1.x / $1.z * Float(lane.focal), y: $1.y / $1.z * Float(lane.focal)) }
}

var lossText = "recording,variant,seed,lost_s,gap_s,turn_deg_1s,moved_m_1s,tracked,in_map,in_map_1s_before,fitting_before,fitting_1s_before,shared_1s\n"
var runText = "recording,variant,seed,seconds,losses,long_losses,maps,located_pct,longest_gap_s,no_map_s\n"
let output = NSLock()

func run(_ variant: (name: String, set: [(String, Double)]), _ seed: Int) throws {
    var cfg = LiveOdometryConfig()
    cfg.mounting = pass.mounting
    cfg.dropBeforeRecording = false
    cfg.odometry.seed = UInt64(seed)
    apply(variant.set, to: &cfg.odometry)
    let live = LiveOdometry(config: cfg)
    var next = 0
    var inMap: [Int] = []       // tracks with a place in the map after each frame
    for k in 0..<N {
        while next < lane.kept.count && lane.kept[next].t <= lane.t[k] + 0.1 {
            let s = lane.kept[next]
            live.addGyro(t: s.t, x: s.w.x, y: s.w.y, z: s.w.z)
            live.addAccel(t: s.t, x: -9.80665 * s.a.x, y: -9.80665 * s.a.y, z: -9.80665 * s.a.z)
            next += 1
        }
        _ = live.addFrame(t: lane.t[k], tracks: tracks[k], fx: Float(lane.focal), fy: Float(lane.focal), cx: 0, cy: 0,
                          rows: Int(cfg.referenceRows))
        inMap.append(live.inMap(ids[k]).filter { $0 }.count)
    }
    guard let final = live.finish() else { print("\(name) \(variant.name) s\(seed): no result"); return }
    let res = final.result, od = res.odometry
    // The live odometry leaves out a few frames at the start; the rest are the last ones.
    let n = res.t.count, off = N - n
    let tag = "\(name),\(variant.name),\(seed)"
    var lines = "", losses = 0, long = 0, longest = 0.0, without = 0.0
    let from = max(1, lane.firstRecorded - off)
    // Lost: a frame that is not located after one that was. In the live chain a frame is located as
    // it comes in or not at all; `posed` is filled in afterwards for the frames a new map reaches
    // back to, so the log is read instead.
    var lostAt: [Int] = [], startedAt: [Int] = []
    for l in od.log {
        let w = l.split(separator: " ")
        guard w.count > 2, w[0] == "frame", let f = Int(w[1]) else { continue }
        if l.contains("map lost") { lostAt.append(f) } else if l.contains("map segment") { startedAt.append(f) }
    }
    for f in lostAt where f >= from {
        let back = startedAt.first { $0 > f } ?? n - 1
        let gap = res.t[back] - res.t[f]
        let a = max(0, f - 30)
        let turn = angle(res.R[a].act(V3(0, 0, 1)), res.R[f].act(V3(0, 0, 1))) * 180 / .pi
        let moved = simd_length(res.p[f - 1] - res.p[a])
        func fit(_ k: Int) -> Int { k >= 0 && k < od.fitting.count ? od.fitting[k] : 0 }
        let shared = Set(ids[a + off]).intersection(ids[f + off]).count
        lines += "\(tag),\(String(format: "%.2f,%.2f,%.1f,%.3f", res.t[f] - res.t[from], gap, turn, moved)),"
            + "\(ids[f + off].count),\(inMap[f + off]),\(inMap[a + off]),\(fit(f - 1)),\(fit(a)),\(shared)\n"
        losses += 1; without += gap; longest = max(longest, gap)
        if gap > 1 { long += 1 }
    }
    if variant.name == "base" && seed == 0 {
        var trace = "time_s,tracked,new,died,in_map,fitting,turn_deg_s,speed_m_s,lost\n"
        for k in from..<n {
            let now = Set(ids[k + off]), before = Set(ids[k + off - 1]), dt = res.t[k] - res.t[k - 1]
            let turn = angle(res.R[k - 1].act(V3(0, 0, 1)), res.R[k].act(V3(0, 0, 1))) * 180 / .pi / dt
            trace += String(format: "%.3f,%d,%d,%d,%d,%d,%.1f,%.2f,%d\n", res.t[k] - res.t[from], now.count, now.subtracting(before).count,
                            before.subtracting(now).count, inMap[k + off], k < od.fitting.count ? od.fitting[k] : 0, turn,
                            simd_length(res.p[k] - res.p[k - 1]) / dt, lostAt.contains(k) ? 1 : 0)
        }
        try trace.write(toFile: prefix + "_trace.csv", atomically: true, encoding: .utf8)
    }
    let located = 100 * (1 - without / max(res.t[n - 1] - res.t[from], 1e-9))
    try trajectoryText(res.frames(from: from), clockOffset: final.clockOffset)
        .write(toFile: "\(prefix)_\(variant.name)_s\(seed).txt", atomically: true, encoding: .utf8)
    output.lock()
    lossText += lines
    runText += "\(tag),\(String(format: "%.1f", res.t[n - 1] - res.t[from])),\(losses),\(long),\((od.segment.max() ?? -1) + 1),"
        + "\(String(format: "%.1f,%.2f,%.2f", located, longest, without))\n"
    output.unlock()
}

let jobs = variants.flatMap { v in (0..<seeds).map { (v, $0) } }
DispatchQueue.concurrentPerform(iterations: jobs.count) { i in
    do { try run(jobs[i].0, jobs[i].1) } catch { print("\(error)") }
}
try lossText.write(toFile: prefix + "_losses.csv", atomically: true, encoding: .utf8)
try runText.write(toFile: prefix + "_runs.csv", atomically: true, encoding: .utf8)
print("\(name): \(N) frames, tracked in \(String(format: "%.1f", lane.trackSeconds)) s, \(lane.tracker.recovered) frames recovered, \(jobs.count) runs")
