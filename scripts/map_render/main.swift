//
//  Draws the map views of the app into image files, from pictures of the map written by
//  scripts/live_check (shots=1). Runs inside the iOS simulator, where UIKit exists:
//
//  build:  xcrun -sdk iphonesimulator swiftc -O -target arm64-apple-ios17.0-simulator -wmo \
//              ../../StrayScanner/OurVIO/*.swift ../../StrayScanner/OrbSlamSwift/*.swift \
//              ../../StrayScanner/Guidance/MapView.swift ../../StrayScanner/Guidance/DuringRecording.swift ../../StrayScanner/Guidance/OrbSlamPass.swift \
//              ../../StrayScanner/Guidance/RecordingReader.swift ../../StrayScanner/Guidance/OurVIOAdapter.swift ../../StrayScanner/Guidance/Tuning.swift \
//              ../../StrayScanner/Helpers/VideoEncoder.swift ../../StrayScanner/Helpers/FrameSource.swift ../../StrayScanner/Odometry/*.swift \
//              stubs.swift main.swift -o map_render
//  usage:  xcrun simctl spawn booted map_render <shot.json> <out.png> [small|large]
//
//  The recording's page around the map (Views/SessionDetail.swift) is SwiftUI and is looked
//  at in the simulator itself: build the app for it and copy a recording into its documents.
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
do {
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
