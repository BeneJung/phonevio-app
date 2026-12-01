//
//  ResultExport.swift
//  phone2vio odometry on the phone
//
//  What the phone computed, written in the formats other tools read. The result is stored
//  once (phone_vio/trajectory.txt, map.ply); the files handed out are made from that when
//  they are asked for, so any stored result can be exported in any format.
//
//  A pose is that of the camera in the world: position in metres and the rotation that
//  takes camera coordinates to world coordinates. Camera axes as in OpenCV: x right,
//  y down, z forward.
//

import Foundation
import simd

enum TrajectoryFormat: String, CaseIterable {
    case tum, euroc, kitti

    var title: String {
        switch self {
        case .tum: return "TUM"
        case .euroc: return "EuRoC"
        case .kitti: return "KITTI"
        }
    }

    var detail: String {
        switch self {
        case .tum: return "time [s] x y z qx qy qz qw; read by evo and most tools"
        case .euroc: return "CSV: time [ns], position, quaternion with w first"
        case .kitti: return "3x4 matrix per line, times in a second file"
        }
    }
}

enum MapFormat: String, CaseIterable {
    case ply, pcd, xyz
}

enum WorldFrame: String, CaseIterable {
    case gravity      // z up, x along the first viewing direction (horizontal part), origin at the first pose
    case firstCamera  // as computed: the axes of the first camera frame
}

struct ExportOptions {
    var result = true                 // what the phone computed
    var recording = false             // video, intrinsics, frame times, motion sensors, logs
    var pathFormats: [TrajectoryFormat] = [.tum]
    var mapFormats: [MapFormat] = [.ply]
    var frame = WorldFrame.gravity
    var preview = false               // also the result computed while recording
}

/// One pose of the stored trajectory: time [ns], position, quaternion x y z w.
struct StoredPose {
    var ns: Double
    var p: V3
    var q: simd_quatd
}

func readStoredTrajectory(_ url: URL) -> [StoredPose] {
    guard let text = try? String(contentsOf: url, encoding: .utf8) else { return [] }
    var out: [StoredPose] = []
    for line in text.split(separator: "\n") {
        let v = line.split(separator: " ").compactMap { Double($0) }
        if v.count == 8 { out.append(StoredPose(ns: v[0], p: V3(v[1], v[2], v[3]), q: simd_quatd(ix: v[4], iy: v[5], iz: v[6], r: v[7]))) }
    }
    return out
}

/// TUM: time [s] x y z qx qy qz qw, separated by spaces.
func tumText(_ poses: [StoredPose]) -> String {
    var out = ""
    for s in poses {
        out += String(format: "%.9f %.7f %.7f %.7f %.7f %.7f %.7f %.7f\n", s.ns * 1e-9, s.p.x, s.p.y, s.p.z,
                      s.q.imag.x, s.q.imag.y, s.q.imag.z, s.q.real)
    }
    return out
}

/// EuRoC: time [ns], position, quaternion with w first, separated by commas, one header line.
func eurocText(_ poses: [StoredPose]) -> String {
    var out = "#timestamp [ns],p_RS_R_x [m],p_RS_R_y [m],p_RS_R_z [m],q_RS_w [],q_RS_x [],q_RS_y [],q_RS_z []\n"
    for s in poses {
        out += String(format: "%.0f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f\n", s.ns, s.p.x, s.p.y, s.p.z,
                      s.q.real, s.q.imag.x, s.q.imag.y, s.q.imag.z)
    }
    return out
}

/// KITTI: per pose the upper three rows of the 4x4 matrix, row by row; the times [s since
/// the first pose] go into a file of their own.
func kittiText(_ poses: [StoredPose]) -> (poses: String, times: String) {
    var out = "", times = ""
    let t0 = poses.first?.ns ?? 0
    for s in poses {
        let R = simd_double3x3(simd_normalize(s.q))
        var row: [String] = []
        for r in 0..<3 {
            for c in 0..<3 { row.append(String(format: "%.9f", R[c, r])) }
            row.append(String(format: "%.7f", s.p[r]))
        }
        out += row.joined(separator: " ") + "\n"
        times += String(format: "%.6f\n", (s.ns - t0) * 1e-9)
    }
    return (out, times)
}

/// The points of a text PLY file as written by `plyText`: position and, if there, colour.
func readStoredMap(_ url: URL) -> [(x: V3, rgb: SIMD3<UInt8>?)] {
    guard let text = try? String(contentsOf: url, encoding: .utf8) else { return [] }
    var out: [(x: V3, rgb: SIMD3<UInt8>?)] = []
    var inHeader = true
    for line in text.split(separator: "\n") {
        if inHeader {
            if line == "end_header" { inHeader = false }
            continue
        }
        let v = line.split(separator: " ").compactMap { Double($0) }
        if v.count >= 6 {
            out.append((V3(v[0], v[1], v[2]), SIMD3<UInt8>(UInt8(max(0, min(255, v[3]))), UInt8(max(0, min(255, v[4]))), UInt8(max(0, min(255, v[5]))))))
        } else if v.count >= 3 {
            out.append((V3(v[0], v[1], v[2]), nil))
        }
    }
    return out
}

/// PCD (Point Cloud Library), text. The colour is one number: red, green, blue packed into 24 bits.
func pcdText(_ points: [(x: V3, rgb: SIMD3<UInt8>?)]) -> String {
    let coloured = !points.isEmpty && points.allSatisfy { $0.rgb != nil }
    var out = "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
    out += coloured ? "FIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\n" : "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
    out += "WIDTH \(points.count)\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS \(points.count)\nDATA ascii\n"
    for p in points {
        out += String(format: "%.4f %.4f %.4f", p.x.x, p.x.y, p.x.z)
        if coloured, let c = p.rgb { out += " \(UInt32(c.x) << 16 | UInt32(c.y) << 8 | UInt32(c.z))" }
        out += "\n"
    }
    return out
}

/// XYZ: one point per line, x y z and, if there, red green blue.
func xyzText(_ points: [(x: V3, rgb: SIMD3<UInt8>?)]) -> String {
    var out = ""
    for p in points {
        out += String(format: "%.4f %.4f %.4f", p.x.x, p.x.y, p.x.z)
        if let c = p.rgb { out += " \(c.x) \(c.y) \(c.z)" }
        out += "\n"
    }
    return out
}

/// PLY, text, from points read back.
func plyText(_ points: [(x: V3, rgb: SIMD3<UInt8>?)]) -> String {
    let coloured = !points.isEmpty && points.allSatisfy { $0.rgb != nil }
    var out = "ply\nformat ascii 1.0\nelement vertex \(points.count)\nproperty float x\nproperty float y\nproperty float z\n"
    if coloured { out += "property uchar red\nproperty uchar green\nproperty uchar blue\n" }
    out += "end_header\n" + xyzText(points)
    return out
}

/// The turn and shift into the frame with z up: z against gravity, x along the horizontal
/// part of the first viewing direction, y to the left, origin at the first pose.
func gravityFrame(up: V3, first: StoredPose) -> (A: simd_double3x3, origin: V3)? {
    let z = simd_normalize(up)
    guard z.x.isFinite else { return nil }
    var x = simd_normalize(first.q).act(V3(0, 0, 1))
    x -= simd_dot(x, z) * z
    if simd_length(x) < 0.05 {  // looking straight up or down: take the camera's "up" in the image instead
        x = simd_normalize(first.q).act(V3(0, -1, 0))
        x -= simd_dot(x, z) * z
    }
    guard simd_length(x) > 1e-6 else { return nil }
    x = simd_normalize(x)
    let y = simd_cross(z, x)
    // Rows are the new axes in old coordinates.
    return (simd_double3x3(rows: [x, y, z]), first.p)
}

/// Whether a recording's folder holds a result of the phone.
func hasStoredResult(_ directory: URL) -> (full: Bool, preview: Bool, orbSlam3: Bool) {
    let folder = directory.appendingPathComponent("phone_vio")
    func there(_ name: String) -> Bool { FileManager.default.fileExists(atPath: folder.appendingPathComponent(name).path) }
    return (there("trajectory.txt"), there("live_trajectory.txt"), there("orbslam3_trajectory.txt"))
}

/// Writes an export of the recording in `directory` into the new folder `target`: the
/// phone's result in the chosen formats (folder `result`) and, if asked for, the recording
/// itself as the app stored it. Returns the files written, relative to `target`.
@discardableResult
func exportRecording(_ directory: URL, options: ExportOptions, to target: URL) throws -> [String] {
    let fm = FileManager.default
    try? fm.removeItem(at: target)
    try fm.createDirectory(at: target, withIntermediateDirectories: true)
    var written: [String] = []
    var readme = "Export from phone2vio.\n"

    if options.recording {
        // The recording as stored, by hard links where possible: no second copy of the video.
        for name in try fm.contentsOfDirectory(atPath: directory.path).sorted() {
            let source = directory.appendingPathComponent(name), goal = target.appendingPathComponent(name)
            do { try fm.linkItem(at: source, to: goal) } catch { try fm.copyItem(at: source, to: goal) }
            written.append(name)
        }
        readme += "\nThe recording as the app stored it:\n"
        readme += "rgb.mp4            the video\n"
        readme += "odometry.csv       per frame: time [s], ARKit pose, focal lengths and principal point [px]\n"
        readme += "camera_matrix.csv  the intrinsics of the last frame\n"
        readme += "imu.csv            time [s], accelerometer [g, Core Motion's sign], gyro [rad/s]\n"
        readme += "guidance.csv, camera.csv   what the app showed and how the camera was set\n"
        readme += "phone_vio          the phone's result as stored (first camera frame, time in ns)\n"
        if fm.fileExists(atPath: directory.appendingPathComponent("preroll").path) {
            readme += "preroll/000, ...   what the camera and IMU saw before the record button, oldest first, in pieces of 5 s:\n"
            readme += "                   rgb.mp4 smaller than the camera image (the size the passes track at), odometry.csv with the\n"
            readme += "                   camera's own intrinsics (scale them by the video's height over the camera's), imu.csv; no depth.\n"
            readme += "                   Only what the odometry still built on when recording started is kept (at most 60 s).\n"
            readme += "                   The results start at the record button all the same.\n"
        }
    }

    if options.result {
        let folder = directory.appendingPathComponent("phone_vio")
        let stored = hasStoredResult(directory)
        var sets: [String] = []
        if stored.full { sets.append("") }
        if stored.orbSlam3 { sets.append("orbslam3_") }
        if stored.preview && (options.preview || !(stored.full || stored.orbSlam3)) { sets.append("live_") }
        if sets.isEmpty && !options.recording {
            throw NSError(domain: "phone2vio", code: 1, userInfo: [NSLocalizedDescriptionKey: "No result is stored for this recording."])
        }
        let out = target.appendingPathComponent("result")
        if !sets.isEmpty { try fm.createDirectory(at: out, withIntermediateDirectories: true) }
        func write(_ text: String, _ name: String) throws {
            try text.write(to: out.appendingPathComponent(name), atomically: true, encoding: .utf8)
            written.append("result/" + name)
        }
        var turned = true
        for prefix in sets {
            var poses = readStoredTrajectory(folder.appendingPathComponent(prefix + "trajectory.txt"))
            if poses.isEmpty { continue }
            var points = readStoredMap(folder.appendingPathComponent(prefix + "map.ply"))
            if options.frame == .gravity {
                var up: V3?
                if let data = try? Data(contentsOf: folder.appendingPathComponent(prefix + "summary.json")),
                   let info = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
                   let u = info["up"] as? [NSNumber], u.count == 3 {
                    up = V3(u[0].doubleValue, u[1].doubleValue, u[2].doubleValue)
                }
                if let up = up, let frame = gravityFrame(up: up, first: poses[0]) {
                    let turn = simd_quatd(frame.A)
                    poses = poses.map { StoredPose(ns: $0.ns, p: frame.A * ($0.p - frame.origin), q: simd_normalize(turn * $0.q)) }
                    points = points.map { (frame.A * ($0.x - frame.origin), $0.rgb) }
                } else {
                    turned = false
                }
            }
            for format in options.pathFormats {
                switch format {
                case .tum: try write(tumText(poses), prefix + "trajectory_tum.txt")
                case .euroc: try write(eurocText(poses), prefix + "trajectory_euroc.csv")
                case .kitti:
                    let k = kittiText(poses)
                    try write(k.poses, prefix + "trajectory_kitti.txt")
                    try write(k.times, prefix + "trajectory_kitti_times.txt")
                }
            }
            if !points.isEmpty {
                for format in options.mapFormats {
                    switch format {
                    case .ply: try write(plyText(points), prefix + "map.ply")
                    case .pcd: try write(pcdText(points), prefix + "map.pcd")
                    case .xyz: try write(xyzText(points), prefix + "map.xyz")
                    }
                }
            }
            let summary = folder.appendingPathComponent(prefix + "summary.json")
            if fm.fileExists(atPath: summary.path) {
                try fm.copyItem(at: summary, to: out.appendingPathComponent(prefix + "summary.json"))
                written.append("result/" + prefix + "summary.json")
            }
        }
        if !sets.isEmpty {
            readme += "\nresult: path and map computed on the phone.\n"
            readme += "Poses are those of the camera in the world: position in metres, rotation from camera to world.\n"
            readme += "Camera axes: x right, y down, z forward.\n"
            if options.frame == .gravity && turned {
                readme += "World: z up (against gravity), x along the horizontal part of the first viewing direction, y to the left, origin at the first pose.\n"
            } else {
                readme += "World: the axes of the first camera frame; gravity is not along an axis (summary.json gives the direction \"up\" in this frame).\n"
                if options.frame == .gravity { readme += "(The frame with z up was asked for, but this result holds no direction of gravity.)\n" }
            }
            readme += "Files without a prefix are the full result of our own odometry from the stored video; live_ is its preview computed while recording; orbslam3_ is ORB-SLAM3 run on the phone on the same recording.\n"
            if options.pathFormats.contains(.tum) { readme += "trajectory_tum.txt     time [s] x y z qx qy qz qw\n" }
            if options.pathFormats.contains(.euroc) { readme += "trajectory_euroc.csv   time [ns], x, y, z, qw, qx, qy, qz\n" }
            if options.pathFormats.contains(.kitti) { readme += "trajectory_kitti.txt   3x4 pose matrix per line, row by row; times in trajectory_kitti_times.txt\n" }
            readme += "map.\(options.mapFormats.map { $0.rawValue }.joined(separator: " / ."))  the map points in the same world, with colour where known\n"
            readme += "summary.json           numbers of the computation; its \"up\" refers to the first camera frame\n"
            readme += "                       \"arkit\": how far the engine's own path is from ARKit's (odometry.csv of the recording).\n"
            readme += "                       \"arkit_assisted\", if present: ARKit was set as the reference, so it chose between several runs and\n"
            readme += "                       set the size of the stored path. That path is then not the engine's own.\n"
        }
    }
    try readme.write(to: target.appendingPathComponent("README.txt"), atomically: true, encoding: .utf8)
    written.append("README.txt")
    return written
}
