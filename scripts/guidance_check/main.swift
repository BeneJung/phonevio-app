//
//  Runs the live tracker and the guidance rules of the app on a recording exported by
//  phonevio (a EuRoC folder), so both can be checked against what the offline odometry
//  did on the same data.
//
//  build:  ./build.sh [<out binary>]   (Our VIO's sources, StrayScanner/OurVIO, with the app's readers of a
//          recording; ../our_vio_build.sh)
//  usage:  guidance_check <euroc folder> <out.csv>
//
import Foundation
import ImageIO
import CoreGraphics

func gray(_ url: URL) -> (data: [UInt8], width: Int, height: Int)? {
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpace(name: CGColorSpace.linearGray)!, bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? (buf, w, h) : nil
}

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: guidance_check <euroc folder> <out.csv> [name=value ...]"); exit(1) }
let root = URL(fileURLWithPath: args[1])
let calib = try JSONSerialization.jsonObject(with: Data(contentsOf: root.appendingPathComponent("calibration.json"))) as! [String: Any]
let cam = calib["camera"] as! [String: Any]
func num(_ k: String) -> Float { Float(truncating: cam[k] as! NSNumber) }

var cfg = LiveTrackerConfig()
cfg.cameraDelay = 0          // the export already put the image stamps on the gyro clock
cfg.gyroBuffer = Int.max / 2  // all gyro samples are loaded in advance here
var monitorConfig = GuidanceConfig()
// Optional settings for experiments: name=value
for a in args.dropFirst(3) {
    let kv = a.split(separator: "="); let v = Double(kv[1])!
    switch kv[0] {
    case "iterations": cfg.iterations = Int(v)
    case "fb": cfg.forwardBackward = Float(v)
    case "quality": cfg.quality = Float(v)
    case "over": cfg.detectOver = Float(v)
    case "window": cfg.window = Int(v)
    case "outlier": cfg.outlier = Float(v)
    case "minDistance": cfg.minDistance = Float(v)
    case "verify": cfg.verify = v > 0
    case "levels": cfg.levels = Int(v)
    case "warn": monitorConfig.warnBelow = Int(v)
    case "error": monitorConfig.errorBelow = Int(v)
    case "hold": monitorConfig.holdFor = v
    case "errorAfter": monitorConfig.errorAfter = v
    case "recover": monitorConfig.recoverAt = Int(v)
    case "collectFrom": monitorConfig.collectFrom = Int(v)
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}
let live = LiveTracker(config: cfg)
let monitor = GuidanceMonitor(config: monitorConfig)
for line in try String(contentsOf: root.appendingPathComponent("mav0/imu0/data.csv"), encoding: .utf8).split(separator: "\n") where !line.hasPrefix("#") {
    let v = line.split(separator: ",").map { Double($0.trimmingCharacters(in: .whitespaces))! }
    live.addGyro(timestamp: v[0] * 1e-9, x: v[1], y: v[2], z: v[3])
}
let dir = root.appendingPathComponent("mav0/cam0/data")
let files = try FileManager.default.contentsOfDirectory(at: dir, includingPropertiesForKeys: nil)
    .filter { $0.pathExtension == "png" }
    .sorted { Int($0.deletingPathExtension().lastPathComponent)! < Int($1.deletingPathExtension().lastPathComponent)! }
var out = "t,tracked,established,mappable,corners,added,turn_rate_deg,flow,brightness,level,code,ms,collected\n"
var total = 0.0
for f in files {
    guard let g = gray(f) else { continue }
    let t = Double(Int(f.deletingPathExtension().lastPathComponent)!) * 1e-9
    let factor = max(1, g.height / cfg.workingHeight)
    let s = Float(1) / Float(factor)
    let tic = Date()
    let image = g.data.withUnsafeBufferPointer {
        GrayImage(luma: $0.baseAddress!, width: g.width, height: g.height, bytesPerRow: g.width, factor: factor)
    }
    let st = live.process(image: image, timestamp: t, fx: num("fx") * s, fy: num("fy") * s, cx: num("cx") * s, cy: num("cy") * s)
    let state = monitor.update(st)
    let ms = Date().timeIntervalSince(tic) * 1000
    total += ms
    out += String(format: "%.6f,%d,%d,%d,%d,%d,%.1f,%.2f,%.1f,%d,%@,%.2f,%.2f\n", t, st.tracked, st.established, st.mappable, st.corners, st.added,
                  st.turnRate * 180 / .pi, st.flow, st.brightness, state.level.rawValue, state.code, ms, monitor.collected)
}
try out.write(toFile: args[2], atomically: true, encoding: .utf8)
print(String(format: "%d frames, %.1f ms per frame", files.count, total / Double(max(files.count, 1))))
