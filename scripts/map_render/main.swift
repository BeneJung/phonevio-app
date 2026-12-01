//
//  Draws the map views of the app into image files, from pictures of the map written by
//  scripts/live_check (shots=1). Runs inside the iOS simulator, where UIKit exists:
//
//  build:  xcrun -sdk iphonesimulator swiftc -O -target arm64-apple-ios15.0-simulator \
//              ../../StrayScanner/Guidance/MapView.swift ../../StrayScanner/Guidance/RecordingPass.swift ../../StrayScanner/Guidance/OrbSlamPass.swift \
//              ../../StrayScanner/Guidance/LiveTracker.swift ../../StrayScanner/Odometry/*.swift stubs.swift main.swift -o map_render
//  usage:  xcrun simctl spawn booted map_render <shot.json> <out.png> [small|large|result|progress|button]
//          xcrun simctl spawn booted map_render <recording folder> <out.png> stored [own|orbslam3|arkit]
//
import UIKit
import simd

let args = CommandLine.arguments
func write(_ view: UIView, to path: String) throws {
    view.layoutIfNeeded()
    let image = UIGraphicsImageRenderer(bounds: view.bounds, format: { let f = UIGraphicsImageRendererFormat(); f.scale = 2; return f }()).image { ctx in
        UIColor(white: 0.35, alpha: 1).setFill()
        ctx.fill(view.bounds)
        view.layer.render(in: ctx.cgContext)
    }
    try image.pngData()!.write(to: URL(fileURLWithPath: path))
    print("wrote \(path)")
}
// A result as stored in a recording's folder: map_render <recording folder> <out.png> stored
if args.count > 3 && args[3] == "stored" {
    let engine: ResultEngine = args.count > 4 && args[4] == "arkit" ? .arkit : args.count > 4 && args[4] == "orbslam3" ? .orbSlam3 : .own
    guard let summary = storedSummary(URL(fileURLWithPath: args[1]), engine: engine) else { print("no stored result"); exit(2) }
    let result = MapResultView(frame: CGRect(x: 0, y: 0, width: 390, height: 760))
    let host = UIView(frame: result.frame)
    host.addSubview(result)
    result.directory = URL(fileURLWithPath: args[1])
    result.show(summary, engine: engine)
    result.select(engine)
    result.layout(in: host.bounds, orientation: .portrait)
    try write(host, to: args[2])
    exit(0)
}
let d = try JSONSerialization.jsonObject(with: Data(contentsOf: URL(fileURLWithPath: args[1]))) as! [String: Any]
func vec(_ a: Any) -> SIMD3<Float> { let v = (a as! [NSNumber]).map { $0.floatValue }; return SIMD3<Float>(v[0], v[1], v[2]) }
var shot = LiveMapSnapshot()
shot.time = (d["time"] as! NSNumber).doubleValue
shot.frames = (d["frames"] as! NSNumber).intValue
shot.points = (d["points"] as! [Any]).map(vec)
shot.path = (d["path"] as! [Any]).map(vec)
if let c = d["colors"] as? [[NSNumber]] { shot.colors = c.map { SIMD3<UInt8>(UInt8($0[0].intValue), UInt8($0[1].intValue), UInt8($0[2].intValue)) } }
shot.position = vec(d["position"]!); shot.forward = vec(d["forward"]!); shot.up = vec(d["up"]!)
shot.located = d["located"] as! Bool; shot.hasMap = d["hasMap"] as! Bool; shot.metric = d["metric"] as! Bool
shot.pathLength = (d["pathLength"] as! NSNumber).doubleValue
shot.maps = (d["maps"] as! NSNumber).intValue

let mode = args.count > 3 ? args[3] : "small"
let view: UIView
if mode == "result" || mode == "progress" || mode == "button" {
    let result = MapResultView(frame: CGRect(x: 0, y: 0, width: 390, height: 760))
    let host = UIView(frame: result.frame)
    host.addSubview(result)
    var summary = MapSummary(shot: shot)
    summary.duration = shot.time; summary.pathLength = shot.pathLength; summary.points = shot.points.count
    summary.byVision = 0.94; summary.maps = shot.maps; summary.metric = shot.metric; summary.saved = true
    result.show(summary, engine: .own)   // the preview
    if mode == "progress" {
        result.show(progress: 0.37, engine: .own)
    } else if mode == "result" {
        summary.preview = false; summary.delay = 0.0168; summary.seconds = 14
        result.show(summary, engine: .own)
    }
    result.layout(in: host.bounds, orientation: .portrait)
    view = host
} else {
    let side: CGFloat = mode == "large" ? 370 : 150
    let map = MapView(frame: CGRect(x: 0, y: 0, width: side, height: mode == "large" ? 480 : side))
    map.large = mode == "large"
    map.show(shot)
    view = map
}
view.layoutIfNeeded()
let image = UIGraphicsImageRenderer(bounds: view.bounds, format: { let f = UIGraphicsImageRendererFormat(); f.scale = 2; return f }()).image { ctx in
    UIColor(white: 0.35, alpha: 1).setFill()
    ctx.fill(view.bounds)
    view.layer.render(in: ctx.cgContext)
}
try image.pngData()!.write(to: URL(fileURLWithPath: args[2]))
print("wrote \(args[2])")
