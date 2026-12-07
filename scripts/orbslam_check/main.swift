//
//  Runs the app's ORB-SLAM3 pass (OrbSlamPass.swift) on a recording folder as the app
//  stores it, on the Mac, with the Swift port compiled in (scripts/orbslam_check/build.sh).
//
//  build:  see scripts/orbslam_check/build.sh
//  usage:  orbslam_check <recording folder> <ORBvoc.bin> <out folder> [delay=0] [pace=0] [repeat=1]
//  output: <out>/orbslam3_trajectory.txt (time [ns] x y z qx qy qz qw, camera in the world),
//          orbslam3_map.ply, shot.json (for scripts/map_render)
//
import Foundation
import simd

let args = CommandLine.arguments
guard args.count >= 4 else { print("usage: orbslam_check <recording folder> <ORBvoc.bin> <out folder> [delay=0]"); exit(1) }
var delay = 0.0
var pace = 0.0
var repeats = 1
for a in args.dropFirst(4) {
    let kv = a.split(separator: "=")
    if kv[0] == "delay" { delay = Double(kv[1])! }
    if kv[0] == "pace" { pace = Double(kv[1])! }
    if kv[0] == "repeat" { repeats = Int(kv[1])! }
}
/// Memory this process holds [MB], as Activity Monitor counts it.
func memoryNow() -> Double {
    var info = task_vm_info_data_t()
    var count = mach_msg_type_number_t(MemoryLayout<task_vm_info_data_t>.size / MemoryLayout<natural_t>.size)
    let ok = withUnsafeMutablePointer(to: &info) { $0.withMemoryRebound(to: integer_t.self, capacity: Int(count)) {
        task_info(mach_task_self_, task_flavor_t(TASK_VM_INFO), $0, &count) } }
    return ok == KERN_SUCCESS ? Double(info.phys_footprint) / 1_048_576 : -1
}
// repeat=n: the pass n times in this process, to see what memory each run leaves behind.
for run in 1..<repeats {
    _ = try? runOrbSlamPass(directory: URL(fileURLWithPath: args[1]), vocabulary: URL(fileURLWithPath: args[2]), delay: delay, pace: pace)
    print(String(format: "after run %d: %.0f MB held", run, memoryNow()))
}
do {
    let out = try runOrbSlamPass(directory: URL(fileURLWithPath: args[1]), vocabulary: URL(fileURLWithPath: args[2]), delay: delay, pace: pace)
    let folder = args[3]
    try FileManager.default.createDirectory(atPath: folder, withIntermediateDirectories: true)
    var text = ""
    for k in 0..<out.ns.count {
        let q = out.q[k]
        text += String(format: "%.0f %.7f %.7f %.7f %.7f %.7f %.7f %.7f\n", out.ns[k], out.p[k].x, out.p[k].y, out.p[k].z,
                       q.imag.x, q.imag.y, q.imag.z, q.real)
    }
    try text.write(toFile: folder + "/orbslam3_trajectory.txt", atomically: true, encoding: .utf8)
    try plyText(out.points).write(toFile: folder + "/orbslam3_map.ply", atomically: true, encoding: .utf8)
    func v(_ a: V3) -> [Double] { [a.x, a.y, a.z] }
    if let last = out.p.last, let q = out.q.last {
        let d: [String: Any] = ["time": (out.ns.last! - out.ns[0]) * 1e-9, "frames": out.frames, "points": out.points.map(v),
                                "path": out.p.map(v), "position": v(last), "forward": v(q.act(V3(0, 0, 1))),
                                "up": v(out.up ?? V3(0, -1, 0)), "located": true, "hasMap": true, "metric": true,
                                "pathLength": out.pathLength, "maps": out.maps]
        try JSONSerialization.data(withJSONObject: d).write(to: URL(fileURLWithPath: folder + "/shot.json"))
    }
    print(String(format: "frames %d, located %d, poses %d, maps %d, keyframes %d, map points %d; loading %.1f s, tracking %.1f s (%.1f ms per frame); path %.2f m, fastest %.2f m/s",
                 out.frames, out.located, out.ns.count, out.maps, out.keyframes, out.points.count, out.loadSeconds, out.trackSeconds,
                 1000 * out.trackSeconds / Double(max(out.frames, 1)), out.pathLength, out.fastest))
    print(String(format: "decoder %.2f ms, working image %.2f ms, ORB-SLAM3 %.2f ms per frame (%d decoded, %d handed)",
                 1000 * out.decodeSeconds / Double(max(out.framesDecoded, 1)), 1000 * out.reduceSeconds / Double(max(out.frames, 1)),
                 1000 * out.slamSeconds / Double(max(out.frames, 1)), out.framesDecoded, out.frames))
    if let reference = readArkitPath(URL(fileURLWithPath: args[1])), let c = compareToArkit(ns: out.ns, p: out.p, reference: reference) {
        print(String(format: "from ARKit %.4f m (scaled %.4f m), covered %.3f", c.rmse, c.rmseScaled, c.covered))
    }
    if repeats > 1 { print(String(format: "after run %d: %.0f MB held", repeats, memoryNow())) }
} catch {
    print("failed: \(error)")
    exit(2)
}
