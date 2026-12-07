//
//  Runs the odometry of the app on a recording exported by phonevio (a EuRoC folder) with
//  tracks from a file, and writes the trajectory in the form the offline tools read. With
//  it the Swift odometry is compared against the Python one on the same tracks.
//
//  build:  ./build.sh [<out binary>]   (Our VIO's sources, StrayScanner/OurVIO, with the app's readers of a
//          recording; ../our_vio_build.sh)
//  usage:  vio_check <euroc folder> <tracks.csv> <out.txt> [seed=0] [inertial=1] [minS=12] [lens=0]
//  tracks: frame,id,x,y  (scripts/track_dump, or the Python front end written out)
//  output: time [ns] x y z qx qy qz qw per frame with a position; <out>.log beside it
//
import Foundation
import simd

let args = CommandLine.arguments
guard args.count >= 4 else { print("usage: vio_check <euroc folder> <tracks.csv> <out.txt> [name=value ...]"); exit(1) }
let root = URL(fileURLWithPath: args[1])
let calib = try JSONSerialization.jsonObject(with: Data(contentsOf: root.appendingPathComponent("calibration.json"))) as! [String: Any]
let cam = calib["camera"] as! [String: Any]
func num(_ k: String) -> Double { Double(truncating: cam[k] as! NSNumber) }
let fx = num("fx"), fy = num("fy"), cx = num("cx"), cy = num("cy")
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

var cfg = OdometryConfig()
var core = 60.0, margin = 15.0   // s, pieces of the alignment (Pipeline.swift)
var readout = 0.0   // s; rolling shutter: 0 treats the image as taken at one instant
var readoutAxis = (calib["readout_axis"] as? String) ?? "+v"
let height = num("height"), width = num("width")
for a in args.dropFirst(4) {
    let kv = a.split(separator: "="); let v = Double(kv[1])!
    switch kv[0] {
    case "seed": cfg.seed = UInt64(v)
    case "inertial": cfg.inertial = v > 0
    case "minS": cfg.metricMinSeconds = v
    case "ba": cfg.bundleAdjust = v > 0
    case "baEvaluations": cfg.baEvaluations = Int(v)
    case "window": cfg.window = Int(v)
    case "anchors": cfg.anchors = Int(v)
    case "core": core = v
    case "margin": margin = v
    case "keep": cfg.keepSeconds = v
    case "lens": useLens = v > 0
    case "readout": readout = v < 0 ? Double(truncating: (calib["readout_s"] as? NSNumber) ?? 0) : v
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}

let dir = root.appendingPathComponent("mav0/cam0/data")
let stamps = try FileManager.default.contentsOfDirectory(at: dir, includingPropertiesForKeys: nil)
    .filter { $0.pathExtension == "png" }.map { Int($0.deletingPathExtension().lastPathComponent)! }.sorted()
var imuNs: [Int] = [], gyro: [V3] = [], accel: [V3] = []
for line in try String(contentsOf: root.appendingPathComponent("mav0/imu0/data.csv"), encoding: .utf8).split(separator: "\n") where !line.hasPrefix("#") {
    let f = line.split(separator: ",").map { $0.trimmingCharacters(in: .whitespaces) }
    let v = f.dropFirst().map { Double($0)! }
    imuNs.append(Int(Double(f[0])!))
    // Row vector times R_imu_cam: the sample in the camera frame.
    func turned(_ x: Double, _ y: Double, _ z: Double) -> V3 {
        V3(x * M[0][0] + y * M[1][0] + z * M[2][0], x * M[0][1] + y * M[1][1] + z * M[2][1], x * M[0][2] + y * M[1][2] + z * M[2][2])
    }
    gyro.append(turned(v[0], v[1], v[2]))
    accel.append(turned(v[3], v[4], v[5]))
}
let t0 = min(stamps[0], imuNs[0])
var input = OdometryInput()
input.t = stamps.map { Double($0 - t0) * 1e-9 }
input.imuT = imuNs.map { Double($0 - t0) * 1e-9 }
input.gyro = gyro
input.accel = accel
input.focal = (fx * fy).squareRoot()
input.ids = [[Int]](repeating: [], count: stamps.count)
let rowGyro = GyroRotation(t: input.imuT, rate: gyro)
input.rays = [[V3]](repeating: [], count: stamps.count)
for line in try String(contentsOfFile: args[2], encoding: .utf8).split(separator: "\n").dropFirst() {
    let f = line.split(separator: ",")
    let k = Int(f[0])!
    input.ids[k].append(Int(f[1])!)
    let (xu, yu) = undistortNormalised((Double(f[2])! - cx) / fx, (Double(f[3])! - cy) / fy)
    input.rays[k].append(simd_normalize(V3(xu, yu, 1)))
    if readout != 0 {
        // Rolling shutter: a point in row v is seen at t_frame + (v / height - 0.5) * readout.
        // Its ray is turned by the gyro rotation over that time, so that all rays of a
        // frame refer to the frame time.
        let frac = readoutAxis.hasSuffix("v") ? Double(f[3])! / height : Double(f[2])! / width
        let tRow = input.t[k] + (readoutAxis.hasPrefix("-") ? -1.0 : 1.0) * (frac - 0.5) * readout
        let last = input.rays[k].count - 1
        input.rays[k][last] = (rowGyro.at(input.t[k]).inverse * rowGyro.at(tRow)).act(input.rays[k][last])
    }
}

// The camera delay as the app estimates it (CameraDelay.swift). The export has already put
// the image times on the IMU clock, so the answer here should be zero.
if let e = estimateCameraDelay(t: input.t, ids: input.ids.map { $0.map { Int32($0) } },
                               rays: input.rays.map { $0.map { SIMD3<Float>($0) } }, imuT: input.imuT, gyro: gyro) {
    print(String(format: "camera delay left in the export: %.2f ms (halves %.2f and %.2f, correlation %.3f, %d pairs, %@)",
                 1000 * e.delay, 1000 * e.halves.0, 1000 * e.halves.1, e.correlation, e.pairs, e.trusted ? "trusted" : "not trusted"))
}
let tic = Date()
let res = runVio(input, config: cfg, core: core, margin: margin)
let seconds = Date().timeIntervalSince(tic)
var out = ""
for k in 0..<res.t.count where res.valid[k] {
    let q = res.R[k].vector  // x y z w
    out += String(format: "%.0f %.7f %.7f %.7f %.7f %.7f %.7f %.7f\n", (res.t[k] * 1e9).rounded() + Double(t0),
                  res.p[k].x, res.p[k].y, res.p[k].z, q.x, q.y, q.z, q.w)
}
try out.write(toFile: args[3], atomically: true, encoding: .utf8)
let vision = Double(res.fromVision.filter { $0 }.count) / Double(max(res.t.count, 1))
let maps = (res.odometry.segment.max() ?? -1) + 1
var report = res.odometry.log.joined(separator: "\n") + "\n"
report += String(format: "metres from %@, maps %d, by vision %.1f %%, points %d, keyframes %d, %.2f s\n", res.metresFrom, maps,
              100 * vision, res.odometry.points.count, res.odometry.keyframes.count, seconds)
try report.write(toFile: args[3] + ".log", atomically: true, encoding: .utf8)
print(String(format: "%d frames in %.2f s (%.1f ms per frame), metres from %@, maps %d, by vision %.1f %%, %d points",
             res.t.count, seconds, 1000 * seconds / Double(max(res.t.count, 1)), res.metresFrom, maps, 100 * vision, res.odometry.points.count))
// The odometry's own result before any alignment, for checks of the two halves apart:
// frame, located, segment, x y z, qx qy qz qw.
var raw = ""
let od = res.odometry
for k in 0..<od.t.count {
    let q = od.R[k].vector
    raw += String(format: "%d %d %d %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", k, od.posed[k] ? 1 : 0, od.segment[k],
                  od.p[k].x, od.p[k].y, od.p[k].z, q.x, q.y, q.z, q.w)
}
try raw.write(toFile: args[3] + ".vo", atomically: true, encoding: .utf8)
