//
//  Runs the tracker of the app on a recording exported by phonevio (a EuRoC folder) and
//  writes its tracks, so the offline odometry can be run on them
//  (code/scripts/eval_own_vio.py --tracks-dir): the test of whether the phone's tracker
//  is good enough to be the front end of an odometry on the phone.
//
//  build:  ./build.sh [<out binary>]   (Our VIO's sources, StrayScanner/OurVIO, with the app's readers of a
//          recording; ../our_vio_build.sh)
//  usage:  track_dump <euroc folder> <out.csv> [name=value ...]
//  output: frame,id,x,y   (frame: index of the image; x, y: pixels of the exported image)
//
import Foundation
import ImageIO
import CoreGraphics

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
guard args.count >= 3 else { print("usage: track_dump <euroc folder> <out.csv> [name=value ...]"); exit(1) }
let root = URL(fileURLWithPath: args[1])
let calib = try JSONSerialization.jsonObject(with: Data(contentsOf: root.appendingPathComponent("calibration.json"))) as! [String: Any]
let cam = calib["camera"] as! [String: Any]
func num(_ k: String) -> Float { Float(truncating: cam[k] as! NSNumber) }

var cfg = LiveTrackerConfig()
cfg.cameraDelay = 0           // the export already put the image stamps on the gyro clock
cfg.gyroBuffer = Int.max / 2  // all gyro samples are loaded in advance here
var linear = false            // turn the image values into light intensities first
var every = 1                 // use every n-th image
for a in args.dropFirst(3) {
    let kv = a.split(separator: "="); let v = Double(kv[1])!
    switch kv[0] {
    case "height": cfg.workingHeight = Int(v)
    case "maxPoints": cfg.maxPoints = Int(v)
    case "minDistance": cfg.minDistance = Float(v)
    case "window": cfg.window = Int(v)
    case "iterations": cfg.iterations = Int(v)
    case "fb": cfg.forwardBackward = Float(v)
    case "border": cfg.border = Int(v)
    case "gainRadius": cfg.gainRadius = Int(v)
    case "outlier": cfg.outlier = Float(v)
    case "levels": cfg.levels = Int(v)
    case "every": every = Int(v)
    case "linear": linear = v > 0
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}
let live = LiveTracker(config: cfg)
for line in try String(contentsOf: root.appendingPathComponent("mav0/imu0/data.csv"), encoding: .utf8).split(separator: "\n") where !line.hasPrefix("#") {
    let v = line.split(separator: ",").map { Double($0.trimmingCharacters(in: .whitespaces))! }
    live.addGyro(timestamp: v[0] * 1e-9, x: v[1], y: v[2], z: v[3])
}
let dir = root.appendingPathComponent("mav0/cam0/data")
let files = try FileManager.default.contentsOfDirectory(at: dir, includingPropertiesForKeys: nil)
    .filter { $0.pathExtension == "png" }
    .sorted { Int($0.deletingPathExtension().lastPathComponent)! < Int($1.deletingPathExtension().lastPathComponent)! }
var out = "frame,id,x,y\n"
var total = 0.0, used = 0
for (k, f) in files.enumerated() where k % every == 0 {
    guard let g = gray(f) else { continue }
    let t = Double(Int(f.deletingPathExtension().lastPathComponent)!) * 1e-9
    let factor = max(1, g.height / cfg.workingHeight)
    let s = Float(1) / Float(factor)
    let tic = Date()
    let image = g.data.withUnsafeBufferPointer {
        GrayImage(luma: $0.baseAddress!, width: g.width, height: g.height, bytesPerRow: g.width, factor: factor, linear: linear)
    }
    // A block of factor x factor pixels becomes one: the centre of working pixel x is at
    // (x + 0.5) * factor - 0.5 of the exported image, and the principal point moves alike.
    let half = 0.5 * (1 - s)
    _ = live.process(image: image, timestamp: t, fx: num("fx") * s, fy: num("fy") * s,
                     cx: num("cx") * s - half, cy: num("cy") * s - half)
    total += Date().timeIntervalSince(tic) * 1000
    used += 1
    let F = Float(factor)
    for p in live.tracks {
        out += String(format: "%d,%d,%.3f,%.3f\n", k, p.id, (p.x + 0.5) * F - 0.5, (p.y + 0.5) * F - 0.5)
    }
}
try out.write(toFile: args[2], atomically: true, encoding: .utf8)
print(String(format: "%d frames, %.1f ms per frame", used, total / Double(max(used, 1))))
