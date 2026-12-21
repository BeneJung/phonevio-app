// dense_check <recording folder> [out.ply]: the result page's dense cloud (Guidance/DenseCloud.swift) from a
// recording's stored result (phone_vio/map.ply, trajectory.txt) and its frames (odometry.csv), as the page makes it.
// Prints the points, the moments filled, the cell, the time and the held-out depth error; writes the cloud if asked.

import Foundation
import simd

let args = CommandLine.arguments
guard args.count >= 2 else { print("dense_check <recording folder> [out.ply]"); exit(1) }
let dir = URL(fileURLWithPath: args[1])
let result = dir.appendingPathComponent("phone_vio")

// map.ply (ascii, x y z [r g b])
let ply = try String(contentsOf: result.appendingPathComponent("map.ply"), encoding: .utf8)
var points: [SIMD3<Float>] = [], colors: [SIMD3<UInt8>] = []
var body = false
for line in ply.split(separator: "\n") {
    if !body { if line == "end_header" { body = true }; continue }
    let v = line.split(separator: " ").compactMap { Double($0) }
    guard v.count >= 3 else { continue }
    points.append(SIMD3<Float>(Float(v[0]), Float(v[1]), Float(v[2])))
    if v.count >= 6 { colors.append(SIMD3<UInt8>(UInt8(v[3]), UInt8(v[4]), UInt8(v[5]))) }
}

// trajectory.txt: ns x y z qx qy qz qw (world <- camera)
let traj = try String(contentsOf: result.appendingPathComponent("trajectory.txt"), encoding: .utf8)
var poses: [(t: Double, p: V3, q: simd_quatd)] = []
for line in traj.split(separator: "\n") {
    let v = line.split(separator: " ").compactMap { Double($0) }
    if v.count == 8 { poses.append((v[0] * 1e-9, V3(v[1], v[2], v[3]), simd_quatd(ix: v[4], iy: v[5], iz: v[6], r: v[7]))) }
}

// odometry.csv: the intrinsics of each frame
let table = readNumberTable(dir.appendingPathComponent("odometry.csv"))
guard let ft = table["timestamp"], let fx = table["fx"], let fy = table["fy"], let cx = table["cx"], let cy = table["cy"] else {
    print("no intrinsics"); exit(1)
}
func frame(at t: Double) -> Int {
    var lo = 0, hi = ft.count - 1
    while hi - lo > 1 { let m = (lo + hi) / 2; if ft[m] <= t { lo = m } else { hi = m } }
    return abs(ft[lo] - t) <= abs(ft[hi] - t) ? lo : hi
}
let views = poses.map { pose -> DenseCloud.View in
    let f = frame(at: pose.t)
    return DenseCloud.View(p: pose.p, q: pose.q, fx: fx[f], fy: fy[f], cx: cx[f], cy: cy[f])
}
let summary = (try? JSONSerialization.jsonObject(with: Data(contentsOf: result.appendingPathComponent("summary.json")))) as? [String: Any]
let metric = (summary?["metres_from"] as? String).map { $0 != "none" } ?? true

let out = DenseCloud.build(points: points, colors: colors, views: views, metric: metric)
print(String(format: "map %d points, %d poses -> dense %d points, %d moments, cell %.4f, %.3f s, held-out depth error %@ (%d points)",
             points.count, poses.count, out.points.count, out.moments, out.cell, out.seconds,
             out.heldOutError.map { String(format: "%.1f %%", 100 * $0) } ?? "n/a", out.heldOut))
if args.count >= 3 {
    try plyText(out.points.map { V3($0) }, colors: out.colors).write(toFile: args[2], atomically: true, encoding: .utf8)
}
