//
//  Replays a recording exported by phonevio (a EuRoC folder) through the live chain of
//  the app the way the phone would see it: image by image through the tracker and the
//  live odometry, with the IMU arriving in between. Writes what the phone would have at
//  the end and what it would have shown on the way.
//
//  build:  ./build.sh [<out binary>]   (Our VIO's sources with the app's readers; ../our_vio_build.sh)
//  usage:  live_check <euroc folder> <out.txt> [seed=<n>] [lag=<s>] [meshSeed=1 ...]
//  output: <out.txt>       final trajectory, time [ns] x y z qx qy qz qw
//          <out.txt>.live  the same frames at the scale known when each came in
//          <out.txt>.log   the odometry's log and a summary
//
import Foundation
import ImageIO
import CoreGraphics
import simd

/// The image as stored (no colour conversion).
func gray(_ url: URL) -> (data: [UInt8], width: Int, height: Int)? {
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpace(name: CGColorSpace.genericGrayGamma2_2)!, bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? (buf, w, h) : nil
}

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: live_check <euroc folder> <out.txt> [seed=<n>] [lag=<s>] [meshSeed=1 ...]"); exit(1) }
let root = URL(fileURLWithPath: args[1])
let calib = try JSONSerialization.jsonObject(with: Data(contentsOf: root.appendingPathComponent("calibration.json"))) as! [String: Any]
let cam = calib["camera"] as! [String: Any]
func num(_ k: String) -> Float { Float(truncating: cam[k] as! NSNumber) }
let M = (calib["R_imu_cam"] as! [[NSNumber]]).map { $0.map { Double(truncating: $0) } }

var tcfg = LiveTrackerConfig()
tcfg.cameraDelay = 0           // the export already put the image stamps on the IMU clock
tcfg.gyroBuffer = Int.max / 2
var cfg = LiveOdometryConfig()
cfg.cameraDelay = 0
cfg.mounting = M3(rows: [V3(M[0][0], M[0][1], M[0][2]), V3(M[1][0], M[1][1], M[1][2]), V3(M[2][0], M[2][1], M[2][2])])
tcfg.mounting = cfg.mounting      // the tracker turns the gyro into the camera's axes; its default is the iPhone's
cfg.dropBeforeRecording = false   // the whole run is the recording
// Lens distortion of calibration.json (k1 k2 p1 p2, radial-tangential, normalised coordinates;
// zeros for the phone's own recordings, a dataset's Kalibr values for EuRoC and ADVIO). Used only
// with lens=1, as the bench runs it; back as it was before the clean-up of the app (c5852e6).
let lensK = ((calib["distortion"] as? [NSNumber]) ?? []).map { Double(truncating: $0) } + [0, 0, 0, 0]
var useLens = false
/// The point seen at (xd, yd) in focal lengths, distortion taken out (fixed-point iteration).
func undistortNormalised(_ xd: Double, _ yd: Double) -> (Double, Double) {
    let (k1, k2, p1, p2) = (lensK[0], lensK[1], lensK[2], lensK[3])
    if !useLens || (k1 == 0 && k2 == 0 && p1 == 0 && p2 == 0) { return (xd, yd) }
    var x = xd, y = yd
    for _ in 0..<20 {
        let r2 = x * x + y * y
        let radial = 1 + k1 * r2 + k2 * r2 * r2
        x = (xd - (2 * p1 * x * y + p2 * (r2 + 2 * x * x))) / radial
        y = (yd - (p1 * (r2 + 2 * y * y) + 2 * p2 * x * y)) / radial
    }
    return (x, y)
}
var lag = 0.03      // s of IMU beyond a frame's time that is in when the frame is worked on
for a in args.dropFirst(3) {
    let kv = a.split(separator: "=")
    guard kv.count == 2 else { print("bad setting \(a)"); exit(1) }
    if setTrackerOption(&tcfg, String(kv[0]), String(kv[1])) { continue }
    guard let v = Double(kv[1]) else { print("bad setting \(a)"); exit(1) }
    switch kv[0] {
    case "seed": cfg.odometry.seed = UInt64(v)
    case "lag": lag = v
    case "localMap": cfg.localMap.on = v > 0             // tracking against the local map (LocalMapSearch.swift)
    case "adopt": cfg.localMap.adopt = v > 0
    case "windowPx": cfg.localMap.windowPx = Int(v)
    case "maxHamming": cfg.localMap.maxHamming = Int(v)
    case "ratio": cfg.localMap.ratio = Float(v)
    case "mapFast": cfg.localMap.fastThreshold = Float(v)
    case "refine": cfg.localMap.refine = v > 0
    case "refind": cfg.localMap.refind = v > 0
    case "recover": cfg.localMap.recover = v > 0
    case "recoverSeconds": cfg.localMap.recoverSeconds = v
    case "recoverWindowPx": cfg.localMap.recoverWindowPx = Int(v)
    case "minNCC": cfg.localMap.minNCC = Float(v)
    case "patchRadius": cfg.localMap.patchRadius = Int(v)
    case "lens": useLens = v > 0   // the bench's lens=1: take the lens distortion of calibration.json out of the tracks
    case "meshSeed": cfg.odometry.meshSeed = Int(v)                 // depth for new points from the mesh (OurVIO/MeshDepth.swift)
    case "meshSeedBelow": cfg.odometry.meshSeedBelow = Int(v)
    case "meshLocate": cfg.odometry.meshLocate = Int(v)
    case "meshLongest": cfg.odometry.meshKnobs.longestEdge = v
    case "meshJump": cfg.odometry.meshKnobs.depthJump = v
    case "meshNarrowest": cfg.odometry.meshKnobs.narrowestDeg = v
    case "meshPrune": cfg.odometry.meshPrune = v
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}

var imu: [(t: Double, v: [Double])] = []
for line in try String(contentsOf: root.appendingPathComponent("mav0/imu0/data.csv"), encoding: .utf8).split(separator: "\n") where !line.hasPrefix("#") {
    let v = line.split(separator: ",").map { Double($0.trimmingCharacters(in: .whitespaces))! }
    imu.append((v[0] * 1e-9, Array(v[1...])))
}
let dir = root.appendingPathComponent("mav0/cam0/data")
let files = try FileManager.default.contentsOfDirectory(at: dir, includingPropertiesForKeys: nil)
    .filter { $0.pathExtension == "png" }
    .sorted { Int($0.deletingPathExtension().lastPathComponent)! < Int($1.deletingPathExtension().lastPathComponent)! }
let stamps = files.map { Double(Int($0.deletingPathExtension().lastPathComponent)!) * 1e-9 }

let tracker = LiveTracker(config: tcfg)
let live = LiveOdometry(config: cfg)
var next = 0
var trackMs = 0.0, used = 0
var frameMs: [Double] = []   // tracker and odometry together, per frame
for (k, f) in files.enumerated() {
    guard let g = gray(f) else { continue }
    let t = stamps[k]
    while next < imu.count && imu[next].t <= t + lag {
        let s = imu[next]
        tracker.addGyro(timestamp: s.t, x: s.v[0], y: s.v[1], z: s.v[2])
        live.addGyro(t: s.t, x: s.v[0], y: s.v[1], z: s.v[2])
        live.addAccel(t: s.t, x: s.v[3], y: s.v[4], z: s.v[5])
        next += 1
    }
    let factor = max(1, g.height / tcfg.workingHeight)
    let s = Float(1) / Float(factor)
    let tic = Date()
    let image = g.data.withUnsafeBufferPointer {
        GrayImage(luma: $0.baseAddress!, width: g.width, height: g.height, bytesPerRow: g.width, factor: factor, linear: false)
    }
    let half = 0.5 * (1 - s)
    let fx = num("fx") * s, fy = num("fy") * s, cx = num("cx") * s - half, cy = num("cy") * s - half
    _ = tracker.process(image: image, timestamp: t, fx: fx, fy: fy, cx: cx, cy: cy)
    if let map = live.localMap {   // the finer picture: blocks down to about 480 rows
        let F = max(1, g.height / map.cfg.detailRows)
        let fine = F == factor ? image : g.data.withUnsafeBufferPointer {
            GrayImage(luma: $0.baseAddress!, width: g.width, height: g.height, bytesPerRow: g.width, factor: F, linear: false)
        }
        let sF = Float(1) / Float(F), halfF = 0.5 * (1 - sF)
        map.addPicture(t: t, image: fine, fx: num("fx") * sF, fy: num("fy") * sF, cx: num("cx") * sF - halfF, cy: num("cy") * sF - halfF)
    }
    trackMs += Date().timeIntervalSince(tic) * 1000
    used += 1
    defer { frameMs.append(Date().timeIntervalSince(tic) * 1000) }
    // The tracker works on the image as it is; the odometry gets the positions without the lens.
    let seen = tracker.tracks.map { tr -> (Int, Float, Float) in
        let (xu, yu) = undistortNormalised(Double((tr.x - cx) / fx), Double((tr.y - cy) / fy))
        return (tr.id, Float(xu) * fx + cx, Float(yu) * fy + cy)
    }
    _ = live.addFrame(t: t, tracks: seen, fx: fx, fy: fy, cx: cx, cy: cy, rows: image.height)
}
guard let final = live.finish() else { print("no result"); exit(2) }
let res = final.result
try trajectoryText(res, clockOffset: final.clockOffset).write(toFile: args[2], atomically: true, encoding: .utf8)

// What was shown on the way: the odometry's steps at the scale in use when each frame
// came in (before the first scale: the first one).
let n = res.t.count
let od = res.odometry
let off = max(0, live.liveScale.count - n)
let bridge = Array(live.bridge.dropFirst(off))
let sc = filledScale(Array(live.liveScale.dropFirst(off)), count: n, fallback: 1)
var pm = [V3](repeating: V3(0, 0, 0), count: n)
for k in 1..<n { pm[k] = pm[k - 1] + (od.segment[k] >= 0 || k >= bridge.count ? sc[k] * (od.p[k] - od.p[k - 1]) : bridge[k]) }
var shown = res
shown.p = pm
var begun = false
shown.valid = od.segment.map { begun = begun || $0 >= 0; return begun }
try trajectoryText(shown, clockOffset: final.clockOffset).write(toFile: args[2] + ".live", atomically: true, encoding: .utf8)

let steps = live.stepSeconds.sorted()
let frameSorted = frameMs.sorted()
let vision = Double(res.fromVision.filter { $0 }.count) / Double(max(n, 1))
var report = od.log.joined(separator: "\n") + "\n"
report += String(format: "tracker %.1f ms per frame; odometry step median %.2f ms; %d live fits; final fit %.2f s\n",
                 trackMs / Double(max(used, 1)), 1000 * (steps.isEmpty ? 0 : steps[steps.count / 2]), live.fits.count, final.seconds)
report += String(format: "metres from %@, maps %d, by vision %.1f %%, points %d, path %.2f m\n", res.metresFrom,
                 (od.segment.max() ?? -1) + 1, 100 * vision, od.points.count, final.pathLength)
report += String(format: "per frame (tracker and odometry) median %.2f ms, p95 %.2f ms\n",
                 frameSorted.isEmpty ? 0 : frameSorted[frameSorted.count / 2], frameSorted.isEmpty ? 0 : frameSorted[min(frameSorted.count * 95 / 100, frameSorted.count - 1)])
if let map = live.localMap { report += map.summary().joined(separator: "\n") + "\n" }
if let map = live.localMap {   // per frame searched: points found, and the points that fitted its position
    let fit = res.odometry.fitting
    let rows = map.foundPerFrame.enumerated().map { "\($0.offset) \($0.element)" }
    try (rows.joined(separator: "\n") + "\n").write(toFile: args[2] + ".found", atomically: true, encoding: .utf8)
    try (fit.map { String($0) }.joined(separator: "\n") + "\n").write(toFile: args[2] + ".fit", atomically: true, encoding: .utf8)
    try (map.hitErrors.map { "\($0.px) \($0.level)" }.joined(separator: "\n") + "\n").write(toFile: args[2] + ".err", atomically: true, encoding: .utf8)
    try (map.lostFrames.map { "\($0.frame) \($0.mappedTracks) \($0.wanted) \($0.found)" }.joined(separator: "\n") + "\n").write(toFile: args[2] + ".lost", atomically: true, encoding: .utf8)
}
try report.write(toFile: args[2] + ".log", atomically: true, encoding: .utf8)
print(report.split(separator: "\n").suffix(2).joined(separator: "\n"))
