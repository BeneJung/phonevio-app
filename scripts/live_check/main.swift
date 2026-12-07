//
//  Replays a recording exported by phonevio (a EuRoC folder) through the live chain of
//  the app the way the phone would see it: image by image through the tracker and the
//  live odometry, with the IMU arriving in between. Writes what the phone would have at
//  the end and what it would have shown on the way.
//
//  build:  ./build.sh [<out binary>]   (Our VIO's sources, StrayScanner/OurVIO, with the app's readers of a
//          recording; ../our_vio_build.sh)
//  usage:  live_check <euroc folder> <out.txt> [name=value ...]
//  output: <out.txt>       final trajectory, time [ns] x y z qx qy qz qw
//          <out.txt>.live  the same frames at the scale known when each came in
//          <out.txt>.fits  the fits of the live scale: time, scale, final scale, |g|, stencils, seconds, relative scale sigma
//          <out.txt>.log   last line: summary
//          <out.txt>.shot_<n>.json  with shots=1: the pictures of the map at a third, two thirds, the end, and the final one
//          <out.txt>.mounting.json  with mounting=1: the camera-IMU rotation from the whole recording's tracks
//                                   (MountingCalibration.swift; measured only, the live chain keeps calibration.json's)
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

func residentMegabytes() -> Double {
    var info = mach_task_basic_info()
    var count = mach_msg_type_number_t(MemoryLayout<mach_task_basic_info>.size / MemoryLayout<natural_t>.size)
    let kr = withUnsafeMutablePointer(to: &info) {
        $0.withMemoryRebound(to: integer_t.self, capacity: Int(count)) { task_info(mach_task_self_, task_flavor_t(MACH_TASK_BASIC_INFO), $0, &count) }
    }
    return kr == KERN_SUCCESS ? Double(info.resident_size) / 1e6 : 0
}

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: live_check <euroc folder> <out.txt> [name=value ...]"); exit(1) }
let root = URL(fileURLWithPath: args[1])
let calib = try JSONSerialization.jsonObject(with: Data(contentsOf: root.appendingPathComponent("calibration.json"))) as! [String: Any]
let cam = calib["camera"] as! [String: Any]
func num(_ k: String) -> Float { Float(truncating: cam[k] as! NSNumber) }
let M = (calib["R_imu_cam"] as! [[NSNumber]]).map { $0.map { Double(truncating: $0) } }

// Lens distortion of calibration.json (k1 k2 p1 p2, radial-tangential, normalised coordinates;
// zeros for the phone's own recordings, a dataset's Kalibr values for ADVIO). Used only with
// lens=1: on advio-15 it moved our result away from ARKit although it fits the gyro better
// (docs/OWN_VIO.md, "ADVIO's lens", 4 Dec 2026); off reproduces all runs before that day.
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

/// The point at (x, y) in focal lengths without distortion as the lens shows it (lens=1).
func distortNormalised(_ x: Double, _ y: Double) -> (Double, Double) {
    let (k1, k2, p1, p2) = (lensK[0], lensK[1], lensK[2], lensK[3])
    if !useLens || (k1 == 0 && k2 == 0 && p1 == 0 && p2 == 0) { return (x, y) }
    let r2 = x * x + y * y, radial = 1 + k1 * r2 + k2 * r2 * r2
    return (x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y)
}

var tcfg = LiveTrackerConfig()
var refound = 0, hinted = 0, relabelled = 0   // lost map points found again, and hints given (refind=)
tcfg.cameraDelay = 0           // the export already put the image stamps on the IMU clock
tcfg.gyroBuffer = Int.max / 2
var cfg = LiveOdometryConfig()
cfg.cameraDelay = 0
cfg.mounting = M3(rows: [V3(M[0][0], M[0][1], M[0][2]), V3(M[1][0], M[1][1], M[1][2]), V3(M[2][0], M[2][1], M[2][2])])
var lag = 0.03      // s of IMU beyond a frame's time that is in when the frame is worked on
var delay = 0.0     // s added to the image times: an error in the assumed camera delay
var shots = false   // write pictures of the map, for scripts/map_render
var linear = false  // turn the image values into light intensities first
var loops = 1       // play the recording this often, back and forth, to make a long one
var recordAt = -1.0 // s: "record" pressed this long after the first image; what came before is the warm-up the app has now
var every = 1       // only every n-th image (as the full pass's frame choice at half the rate)
var startAt = 0.0   // s: images before this are left out (the app before the warm-up: the odometry starts with the recording)
var measureMounting = false   // the camera-IMU rotation from the tracks at the end, logged only (MountingCalibration.swift)
var mountingDump: String?     // with mounting=1, for the Python twin: <path>.rays (t id x y z ... per frame), <path>.json
for a in args.dropFirst(3) {
    let kv = a.split(separator: "=")
    if kv[0] == "mountingDump" { mountingDump = String(kv[1]); continue }
    let v = Double(kv[1])!
    switch kv[0] {
    case "lens": useLens = v > 0
    case "mounting": measureMounting = v > 0
    case "height": tcfg.workingHeight = Int(v)
    case "refind": tcfg.refindRadius = Float(v)   // px at working resolution, 0 off: lost map points found again (LiveTrackerConfig.refindRadius)
    case "refindNCC": tcfg.refindMinNCC = Float(v)
    case "refindMargin": tcfg.refindMargin = Float(v)
    case "refindAge": tcfg.refindRelabelAge = Double(v)
    case "geoGate": tcfg.geometricGate = Float(v)   // px at 240 rows, 0 off (LiveTrackerConfig.geometricGate)
    case "minDistance": tcfg.minDistance = Float(v)
    case "window": tcfg.window = Int(v)
    case "fb": tcfg.forwardBackward = Float(v)
    case "border": tcfg.border = Int(v)
    case "gainRadius": tcfg.gainRadius = Int(v)
    case "seed": cfg.odometry.seed = UInt64(v)
    case "triUnc": cfg.odometry.triUncertaintyPx = v   // px at 480 rows, 0 off (OdometryConfig.triUncertaintyPx)
    case "alignWindow": cfg.alignWindow = v
    case "alignEvery": cfg.alignEvery = v
    case "alignAfter": cfg.alignAfter = v
    case "minStencils": cfg.minStencils = Int(v)
    case "certain": cfg.scaleCertainty = v   // relative sigma of the scale a fit must reach, 0 off (LiveOdometryConfig.scaleCertainty)
    case "certainAfter": cfg.certainAfter = v
    case "certainMin": cfg.certainMinStencils = Int(v)
    case "keep": cfg.odometry.keepSeconds = v
    case "lag": lag = v
    case "delay": delay = v
    case "loops": loops = Int(v)
    case "linear": linear = v > 0
    case "shots": shots = v > 0
    case "liveDelay": cfg.estimateDelay = v > 0
    case "delayAfter": cfg.delayAfter = v
    case "delayMinimum": cfg.delayMinimum = v
    case "bridge": cfg.bridge = v > 0
    case "bridgeLongest": cfg.bridgeLongest = v
    case "record": recordAt = v
    case "from": startAt = v
    case "drop": cfg.dropBeforeRecording = v > 0
    case "segSigma": cfg.align.segmentStepSigma = v
    case "scaleStep": cfg.align.scaleStepSigma = v
    case "pathSide": cfg.align.pathSide = v
    case "shortSpan": cfg.align.shortSpan = v   // s, an extra shorter stencil (InertialAlignConfig.shortSpan)
    case "stencilVis": cfg.align.stencilVisualSigma = v   // m, stencils weighted by the accelerometer noise (InertialAlignConfig.stencilVisualSigma)
    case "lever": cfg.align.leverArm = v > 0   // lever arm as unknowns of the alignment (InertialAlignConfig.leverArm)
    case "pathSideWeak": cfg.align.pathSideWeak = v
    case "weakBelow": cfg.align.weakBelow = v
    case "strongAbove": cfg.align.strongAbove = v
    case "every": every = Int(v)
    case "keepLongest": cfg.keepLongest = v
    case "dropBatch": cfg.dropBatch = Int(v)
    case "triParallax": cfg.odometry.triParallaxDeg = v
    case "trace": cfg.odometry.trace = v > 0
    case "stuckBelow": tcfg.stuckBelow = Float(v)
    case "stuckAfter": tcfg.stuckAfter = Float(v)
    case "stuckShare": tcfg.stuckShare = Float(v)
    case "perCell": cfg.odometry.perCell = Int(v)
    case "cellSize": cfg.odometry.cellSize = v
    case "bundle": cfg.odometry.bundleAdjust = v > 0
    case "kfMaxGap": cfg.odometry.kfMaxGap = Int(v)
    case "kfMinShared": cfg.odometry.kfMinShared = v
    case "minPoseInliers": cfg.odometry.minPoseInliers = Int(v)
    case "reprojPx": cfg.odometry.reprojPx = v
    case "baWindow": cfg.odometry.window = Int(v)
    case "maxPoints": tcfg.maxPoints = Int(v)
    case "kfParallax": cfg.odometry.kfParallaxDeg = v
    case "initParallax": cfg.odometry.initParallaxDeg = v
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}

// Without "record=" the whole run is the recording, as in the app once record is pressed:
// nothing is given up at the back (LiveOdometryConfig.dropBeforeRecording).
if recordAt < 0 { cfg.dropBeforeRecording = false }

var imu: [(t: Double, v: [Double])] = []
for line in try String(contentsOf: root.appendingPathComponent("mav0/imu0/data.csv"), encoding: .utf8).split(separator: "\n") where !line.hasPrefix("#") {
    let v = line.split(separator: ",").map { Double($0.trimmingCharacters(in: .whitespaces))! }
    imu.append((v[0] * 1e-9, Array(v[1...])))
}
let dir = root.appendingPathComponent("mav0/cam0/data")
var files = try FileManager.default.contentsOfDirectory(at: dir, includingPropertiesForKeys: nil)
    .filter { $0.pathExtension == "png" }
    .sorted { Int($0.deletingPathExtension().lastPathComponent)! < Int($1.deletingPathExtension().lastPathComponent)! }
var stamps = files.map { Double(Int($0.deletingPathExtension().lastPathComponent)!) * 1e-9 }

// A long recording out of a short one: played forwards, backwards, forwards ... The IMU of
// a backward pass is the forward one mirrored in time: rotation rates change sign, the
// accelerometer does not.
if loops > 1 {
    let f0 = files, s0 = stamps, i0 = imu
    let start = s0[0], end = s0[s0.count - 1], span = end - start
    for l in 1..<loops {
        let off = Double(l) * span
        if l % 2 == 1 {
            for k in stride(from: f0.count - 2, through: 0, by: -1) { files.append(f0[k]); stamps.append(off + start + (end - s0[k])) }
            for s in i0.reversed() where s.t > start && s.t <= end {
                imu.append((off + start + (end - s.t), [-s.v[0], -s.v[1], -s.v[2], s.v[3], s.v[4], s.v[5]]))
            }
        } else {
            for k in 1..<f0.count { files.append(f0[k]); stamps.append(off + s0[k]) }
            for s in i0 where s.t > start && s.t <= end { imu.append((off + s.t, s.v)) }
        }
    }
    imu.sort { $0.t < $1.t }
}

let tracker = LiveTracker(config: tcfg)
let live = LiveOdometry(config: cfg)
var next = 0
var trackMs = 0.0, used = 0, peak = 0.0
var lastShot: LiveMapSnapshot?
func save(_ s: LiveMapSnapshot, _ name: String) {
    func v(_ a: SIMD3<Float>) -> [Float] { [a.x, a.y, a.z] }
    let d: [String: Any] = ["time": s.time, "frames": s.frames, "points": s.points.map(v), "path": s.path.map(v),
                            "position": v(s.position), "forward": v(s.forward), "up": v(s.up), "located": s.located,
                            "hasMap": s.hasMap, "metric": s.metric, "pathLength": s.pathLength, "maps": s.maps]
    try? JSONSerialization.data(withJSONObject: d).write(to: URL(fileURLWithPath: args[2] + ".shot_\(name).json"))
}
var pressed = false
var previousT = -Double.infinity
// With mounting=1: every frame's tracks as rays, for the estimate at the end.
var mountT: [Double] = [], mountIds: [[Int32]] = [], mountRays: [[SIMD3<Float>]] = [], mountFocal = 0.0
for (k, f) in files.enumerated() {
    if stamps[k] < stamps[0] + startAt { continue }
    if every > 1 && k % every != 0 { continue }
    if recordAt >= 0 && !pressed && stamps[k] >= stamps[0] + recordAt {
        // As the app: the warm-up kept back to where the current map started (2 s margin, 60 s at most).
        pressed = true
        let keep = max(previousT - 60, (live.neededSince ?? previousT) - 2)
        live.markRecordingStart(frameTime: previousT, keepSince: keep)
    }
    guard let g = gray(f) else { continue }
    let t = stamps[k] + delay
    previousT = t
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
        GrayImage(luma: $0.baseAddress!, width: g.width, height: g.height, bytesPerRow: g.width, factor: factor, linear: linear)
    }
    let half = 0.5 * (1 - s)
    let fx = num("fx") * s, fy = num("fy") * s, cx = num("cx") * s - half, cy = num("cy") * s - half
    var hintCount = 0
    if tcfg.refindRadius > 0 {   // where the map puts its lost points, on the image as the lens shows it
        tracker.refindHints = live.lostPointsSeen(t: t, following: tracker.tracks.map { $0.id }).map { h in
            let (xd, yd) = distortNormalised(h.x, h.y)
            return (h.id, Float(xd) * fx + cx, Float(yd) * fy + cy)
        }
        hintCount = tracker.refindHints.count
    }
    let stats = tracker.process(image: image, timestamp: t, fx: fx, fy: fy, cx: cx, cy: cy)
    refound += stats.refound; hinted += hintCount; relabelled += stats.relabelled
    trackMs += Date().timeIntervalSince(tic) * 1000
    used += 1
    // The tracker works on the image as it is; the odometry gets the positions without the lens.
    let seen = tracker.tracks.map { tr -> (id: Int, x: Float, y: Float) in
        let (xu, yu) = undistortNormalised(Double((tr.x - cx) / fx), Double((tr.y - cy) / fy))
        return (tr.id, Float(xu) * fx + cx, Float(yu) * fy + cy)
    }
    if measureMounting {
        mountT.append(t); mountIds.append(seen.map { Int32(truncatingIfNeeded: $0.id) })
        mountRays.append(seen.map { simd_normalize(SIMD3<Float>(($0.x - cx) / fx, ($0.y - cy) / fy, 1)) })
        mountFocal = Double((fx * fy).squareRoot()) * cfg.referenceRows / Double(max(image.height, 1))
    }
    if let shot = live.addFrame(t: t, tracks: seen, fx: fx, fy: fy, cx: cx, cy: cy, rows: image.height) {
        if shots, let before = lastShot {
            for (i, share) in [1.0 / 3, 2.0 / 3].enumerated() where before.frames < Int(share * Double(files.count)) && shot.frames >= Int(share * Double(files.count)) {
                save(shot, "\(i + 1)")
            }
        }
        lastShot = shot
    }
    if k % 100 == 0 { peak = max(peak, residentMegabytes()) }
}
guard let final = live.finish() else { print("no result"); exit(2) }
peak = max(peak, residentMegabytes())
let res = final.result
if shots { if let s = lastShot { save(s, "3") }; save(live.snapshot(of: final), "final") }
try trajectoryText(res, clockOffset: final.clockOffset - delay).write(toFile: args[2], atomically: true, encoding: .utf8)

// What was shown on the way: the odometry's steps at the scale in use when each frame
// came in (before the first scale: the first one).
let n = res.t.count
let od = res.odometry
// The live arrays cover the warm-up too; the result starts with the recording.
let off = max(0, live.liveScale.count - n)
let bridge = Array(live.bridge.dropFirst(off))
let sc = filledScale(Array(live.liveScale.dropFirst(off)), count: n, fallback: 1)
var pm = [V3](repeating: V3(0, 0, 0), count: n)
for k in 1..<n { pm[k] = pm[k - 1] + (od.segment[k] >= 0 || k >= bridge.count ? sc[k] * (od.p[k] - od.p[k - 1]) : bridge[k]) }
var shown = res
shown.p = pm
var begun = false
shown.valid = od.segment.map { begun = begun || $0 >= 0; return begun }
try trajectoryText(shown, clockOffset: final.clockOffset - delay).write(toFile: args[2] + ".live", atomically: true, encoding: .utf8)

var fitText = "time,scale,final_scale,gravity_norm,stencils,seconds,scale_sigma\n"
for f in live.fits {
    let fs = f.frame >= off && f.frame - off < res.scale.count ? res.scale[f.frame - off] : .nan
    fitText += String(format: "%.2f,%.5f,%.5f,%.3f,%d,%.4f,%.4f\n", f.time, f.scale, fs, f.gravityNorm, f.stencils, f.seconds, f.scaleSigma)
}
try fitText.write(toFile: args[2] + ".fits", atomically: true, encoding: .utf8)

let steps = live.stepSeconds.sorted()
let fitS = live.fits.map { $0.seconds }.sorted()
let firstScale = live.fits.first { $0.scale.isFinite }.map { live.sinceRecordingStart($0.time) } ?? .nan
let vision = Double(res.fromVision.filter { $0 }.count) / Double(max(n, 1))
let maps = (od.segment.max() ?? -1) + 1
let total = steps.reduce(0, +)
var report = od.log.joined(separator: "\n") + "\n"
for (time, e) in live.delayTries {
    if let e = e {
        report += String(format: "camera delay at %.1f s: %.1f ms left (halves %.1f and %.1f, correlation %.2f, %d pairs)%@\n", time, 1000 * e.delay,
                         1000 * e.halves.0, 1000 * e.halves.1, e.correlation, e.pairs, e.trusted ? ", trusted" : "")
    } else {
        report += String(format: "camera delay at %.1f s: no estimate\n", time)
    }
}
let gapSteps = (0..<min(n, bridge.count)).filter { simd_length(bridge[$0]) > 0 }
report += String(format: "carried by the accelerometer while shown: %d frames, %.2f m; camera delay measured %.1f ms%@\n", gapSteps.count,
                 gapSteps.reduce(0.0) { $0 + simd_length(bridge[$1]) }, 1000 * ((live.delayFound?.delay ?? 0)), live.delayApplied ? ", applied" : "")
report += String(format: "tracker %.1f ms per frame; odometry step median %.2f ms, longest %.1f ms; live fit median %.1f ms, longest %.1f ms (%d fits); picture of the map up to %.1f ms (%d); final fit %.2f s (%.1f s of warm-up in it); peak memory %.0f MB; first live scale at %.1f s from the recording's start; duration %.1f s; path %.2f m; shown points %d\n",
                 trackMs / Double(max(used, 1)), 1000 * (steps.isEmpty ? 0 : steps[steps.count / 2]), 1000 * (steps.last ?? 0),
                 1000 * (fitS.isEmpty ? 0 : fitS[fitS.count / 2]), 1000 * (fitS.last ?? 0), fitS.count,
                 1000 * (live.snapshotSeconds.max() ?? 0), live.snapshotSeconds.count, final.seconds, final.preroll, peak, firstScale, res.t[n - 1] - res.t[0], final.pathLength,
                 lastShot?.points.count ?? 0)
report += String(format: "frames given up before the recording: %d\n", live.droppedFrames)
if tcfg.refindRadius > 0 { report += String(format: "lost map points found again: %d of %d hints (%d by a young track taking the old id)\n", refound, hinted, relabelled) }
report += String(format: "metres from %@, maps %d, by vision %.1f %%, points %d, keyframes %d, %.2f s\n", res.metresFrom, maps,
                 100 * vision, od.points.count, od.keyframes.count, total + final.seconds)
if loops > 1 {
    // At the end of every pass the camera is back where an earlier pass ended.
    let span = stamps[files.count / loops] - stamps[0]
    var line = "position at the end of each pass against the same place before [cm]:"
    func at(_ tq: Double) -> V3 { res.p[res.t.firstIndex { $0 >= tq } ?? (n - 1)] }
    for l in 2...loops { line += String(format: " %.1f", 100 * simd_length(at(Double(l) * span - 0.02) - at(Double(l % 2) * span - (l % 2 == 1 ? 0.02 : 0)))) }
    report = line + "\n" + report
    print(line)
}
if measureMounting {
    // The frames are on the IMU clock already (cameraDelay 0): the delay is searched around 0.
    let imuT = imu.map { $0.t }, gyro = imu.map { V3($0.v[0], $0.v[1], $0.v[2]) }
    var delay0 = 0.0
    if let path = mountingDump {
        var text = ""
        for k in 0..<mountT.count {
            text += String(format: "%.9f", mountT[k])
            for (i, id) in mountIds[k].enumerated() {
                let r = mountRays[k][i]
                text += String(format: " %d %.9g %.9g %.9g", id, r.x, r.y, r.z)
            }
            text += "\n"
        }
        try text.write(toFile: path + ".rays", atomically: true, encoding: .utf8)
        let rows = (0..<3).map { r in (0..<3).map { c in cfg.mounting[c][r] } }
        try JSONSerialization.data(withJSONObject: ["focal": mountFocal, "R_imu_cam": rows, "seed": Int(cfg.odometry.seed)])
            .write(to: URL(fileURLWithPath: path + ".json"))
    }
    if let e = estimateCameraDelay(t: mountT, ids: mountIds, rays: mountRays, imuT: imuT, gyro: gyro.map { cfg.mounting.transpose * $0 }), e.trusted { delay0 = e.delay }
    if let m = estimateMounting(t: mountT, ids: mountIds, rays: mountRays, imuT: imuT, deviceGyro: gyro, start: cfg.mounting, delay: delay0,
                                focal: mountFocal, dim: [], odometry: cfg.odometry, assumedDelay: 0, estimateDelay: true, delaySearch: 0.06) {
        report += m.logLines(applied: false).joined(separator: "\n") + "\n"
        try JSONSerialization.data(withJSONObject: m.json, options: [.prettyPrinted, .sortedKeys]).write(to: URL(fileURLWithPath: args[2] + ".mounting.json"))
    } else {
        report += "camera-IMU rotation not estimated: too few located pairs of frames\n"
    }
}
try report.write(toFile: args[2] + ".log", atomically: true, encoding: .utf8)
print(report.split(separator: "\n").suffix(2).joined(separator: "\n"))
