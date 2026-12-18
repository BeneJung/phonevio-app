//
//  ResultExport.swift
//  PhoneVIO odometry on the phone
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

/// The name our method is shown by, in this one place. Only what a person reads: UserDefaults
/// keys, file names and the values the Python reads (summary.json keys) never take it.
enum MethodNames {
    static let own = OurVIOName.own
}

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
    /// A trimmed recording (RecordingTrim.swift) as it was recorded, with its first result, instead
    /// of its stretch. No effect on a recording that is not trimmed.
    var original = false
    /// Writes the stretch of the video (the recording's folder, the target file, the trim) and returns
    /// the times of the first and last row whose pictures it wrote (Helpers/TrimmedVideo.swift, the
    /// app's). Nil (the checks): the whole video goes along, and the README says so.
    var cutVideo: ((URL, URL, RecordingTrim) throws -> RecordingTrim)? = nil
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
/// `original`: of a trimmed recording, the result of the whole recording instead of its stretch's.
func hasStoredResult(_ directory: URL, original: Bool = false) -> (full: Bool, preview: Bool) {
    let folder = original ? directory.appendingPathComponent("phone_vio") : resultsFolder(directory)
    func there(_ name: String) -> Bool { FileManager.default.fileExists(atPath: folder.appendingPathComponent(name).path) }
    return (there("trajectory.txt"), there("live_trajectory.txt"))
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
    var readme = "Export from PhoneVIO.\n"
    // The stretch of a trimmed recording, unless the original is asked for.
    let trim = options.original ? nil : RecordingTrim.of(directory)
    let results = options.original ? directory.appendingPathComponent("phone_vio") : resultsFolder(directory)

    if options.recording, let trim = trim {
        written += try exportStretch(directory, trim: trim, results: results, cutVideo: options.cutVideo, to: target, readme: &readme)
    } else if options.recording {
        // The recording as stored, by hard links where possible: no second copy of the video.
        for name in try fm.contentsOfDirectory(atPath: directory.path).sorted() {
            if name == RecordingTrim.fileName { continue }   // the trim is the app's, not the recording's
            let source = directory.appendingPathComponent(name), goal = target.appendingPathComponent(name)
            do { try fm.linkItem(at: source, to: goal) } catch { try fm.copyItem(at: source, to: goal) }
            written.append(name)
        }
        // The result of a stretch is not the recording's.
        try? fm.removeItem(at: RecordingTrim.resultsFolder(target))
        readme += "\nThe recording as the app stored it:\n"
        readme += "rgb.mp4            the video\n"
        readme += "odometry.csv       per frame: time [s], ARKit pose, focal lengths and principal point [px]\n"
        readme += "camera_matrix.csv  the intrinsics of the last frame\n"
        readme += "imu.csv            time [s], accelerometer [g, Core Motion's sign], gyro [rad/s]\n"
        readme += "guidance.csv, camera.csv   what the app showed and how the camera was set\n"
        if fm.fileExists(atPath: directory.appendingPathComponent("phone_vio").path) {
            readme += "phone_vio          the phone's result as stored (first camera frame, time in ns)\n"
        }
        if fm.fileExists(atPath: directory.appendingPathComponent("preroll").path) {
            readme += "preroll/000, ...   what the camera and IMU saw before the record button, oldest first, in pieces of 5 s:\n"
            readme += "                   rgb.mp4 smaller than the camera image (the size the passes track at), odometry.csv with the\n"
            readme += "                   camera's own intrinsics (scale them by the video's height over the camera's), imu.csv.\n"
            readme += "                   The results start at the record button all the same.\n"
        }
    }

    if options.result {
        let folder = results
        let stored = hasStoredResult(directory, original: options.original)
        var sets: [String] = []
        if stored.full { sets.append("") }
        if stored.preview && (options.preview || !stored.full) { sets.append("live_") }
        if sets.isEmpty && !options.recording {
            throw NSError(domain: "PhoneVIO", code: 1, userInfo: [NSLocalizedDescriptionKey: "No result is stored for this recording."])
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
            readme += "Files without a prefix are the full result of \(MethodNames.own) from the stored video; live_ is its preview computed while recording.\n"
            if options.pathFormats.contains(.tum) { readme += "trajectory_tum.txt     time [s] x y z qx qy qz qw\n" }
            if options.pathFormats.contains(.euroc) { readme += "trajectory_euroc.csv   time [ns], x, y, z, qw, qx, qy, qz\n" }
            if options.pathFormats.contains(.kitti) { readme += "trajectory_kitti.txt   3x4 pose matrix per line, row by row; times in trajectory_kitti_times.txt\n" }
            readme += "map.\(options.mapFormats.map { $0.rawValue }.joined(separator: " / ."))  the map points in the same world, with colour where known\n"
            readme += "summary.json           numbers of the computation; its \"up\" refers to the first camera frame\n"
            readme += "                       \"arkit\": how far the engine's own path is from ARKit's (odometry.csv of the recording).\n"
        }
    }
    try readme.write(to: target.appendingPathComponent("README.txt"), atomically: true, encoding: .utf8)
    written.append("README.txt")
    return written
}

/// The stretch of a trimmed recording (RecordingTrim.swift) as a recording of its own, made now in
/// `target`: the video's pictures of the stretch (`cutVideo`), the rows of every table with times in
/// it (imu.csv from `RecordingTrim.imuLead` s before), the depth files of its frames, the result of
/// the stretch as phone_vio. Files are hard links where they are kept whole. Returns the files written.
func exportStretch(_ directory: URL, trim given: RecordingTrim, results: URL, cutVideo: ((URL, URL, RecordingTrim) throws -> RecordingTrim)?,
                   to target: URL, readme: inout String) throws -> [String] {
    let fm = FileManager.default
    var written: [String] = []
    func link(_ source: URL, _ goal: URL) throws {
        do { try fm.linkItem(at: source, to: goal) } catch { try fm.copyItem(at: source, to: goal) }
    }
    // The video first: the rows kept are those whose pictures it wrote.
    var trim = given
    let video = directory.appendingPathComponent("rgb.mp4")
    var wholeVideo = false
    if fm.fileExists(atPath: video.path) {
        if let cut = cutVideo {
            trim = try cut(directory, target.appendingPathComponent("rgb.mp4"), given)
        } else {
            try link(video, target.appendingPathComponent("rgb.mp4"))
            wholeVideo = true
        }
        written.append("rgb.mp4")
    } else {
        throw NSError(domain: "PhoneVIO", code: 2, userInfo: [NSLocalizedDescriptionKey:
            fm.fileExists(atPath: directory.appendingPathComponent("rgb.parts").path)
                ? "The video of this recording is still in pieces, so its trimmed stretch cannot be exported. Export the original instead."
                : "This recording has no video, so its trimmed stretch cannot be exported. Export the original instead."])
    }
    // The frame numbers kept (`frame` of odometry.csv): the names of the depth files.
    var kept = Set<Int>()
    var firstFrame = Double.infinity
    if let text = try? String(contentsOf: directory.appendingPathComponent("odometry.csv"), encoding: .utf8) {
        let table = readNumberLinesForTrim(text)
        if let t = table["timestamp"] {
            firstFrame = t.filter { $0.isFinite }.min() ?? .infinity
            if let frame = table["frame"] {
                for k in t.indices where k < frame.count && t[k].isFinite && t[k] >= trim.start - 1e-6 && t[k] <= trim.end + 1e-6 && frame[k].isFinite {
                    kept.insert(Int(frame[k]))
                }
            }
        }
    }
    let cutsStart = trim.start > firstFrame + 1e-6
    for name in try fm.contentsOfDirectory(atPath: directory.path).sorted() {
        let source = directory.appendingPathComponent(name), goal = target.appendingPathComponent(name)
        switch name {
        case "rgb.mp4", "rgb.joining.mp4", "rgb.parts", "phone_vio", RecordingTrim.fileName:
            continue
        case "preroll":
            // What was kept from before the record button (older recordings) lies before the stretch if its start is cut.
            if cutsStart { continue }
            try link(source, goal)
        case "depth", "confidence", "distortion":
            try fm.createDirectory(at: goal, withIntermediateDirectories: true)
            for file in (try? fm.contentsOfDirectory(atPath: source.path)) ?? [] {
                guard let number = Int(file.split(separator: ".").first ?? ""), kept.contains(number) else { continue }
                try link(source.appendingPathComponent(file), goal.appendingPathComponent(file))
            }
        default:
            if name.hasSuffix(".csv"), let text = try? String(contentsOf: source, encoding: .utf8),
               let cut = RecordingTrim.lines(text, from: name == "imu.csv" ? trim.start - RecordingTrim.imuLead : trim.start - 1e-6,
                                             to: name == "imu.csv" ? trim.end + RecordingTrim.imuLead : trim.end + 1e-6) {
                try cut.write(to: goal, atomically: true, encoding: .utf8)
            } else {
                try link(source, goal)
            }
        }
        written.append(name)
    }
    // The result of the stretch, as the recording's phone_vio.
    let files = ((try? fm.contentsOfDirectory(atPath: results.path)) ?? []).filter { !$0.hasPrefix(".") }
    let resultFiles = files.filter { var folder: ObjCBool = false
        return fm.fileExists(atPath: results.appendingPathComponent($0).path, isDirectory: &folder) && !folder.boolValue }
    if !resultFiles.isEmpty {
        let out = target.appendingPathComponent("phone_vio")
        try fm.createDirectory(at: out, withIntermediateDirectories: true)
        for file in resultFiles { try link(results.appendingPathComponent(file), out.appendingPathComponent(file)) }
        written.append("phone_vio")
    }
    readme += "\nThe recording, trimmed on the phone to " + String(format: "%.3f s to %.3f s", trim.start, trim.end)
    readme += String(format: " (%.1f s; host clock, as every time in it):\n", trim.duration)
    readme += wholeVideo ? "rgb.mp4            the whole video (this build cannot cut it): use the rows of odometry.csv by their frame numbers\n"
                         : "rgb.mp4            the video's pictures of the stretch, one per row of odometry.csv, in order\n"
    readme += "odometry.csv       the rows of the stretch, as recorded (the frame numbers are kept: they name the depth files)\n"
    readme += String(format: "imu.csv            the IMU from %.1f s before the stretch to as long after it, so a method starts as on a whole recording\n", RecordingTrim.imuLead)
    readme += "other .csv files   their lines with times in the stretch; depth/, confidence/: the files of its frames\n"
    readme += "phone_vio          the phone's result of the stretch\n"
    if cutsStart { readme += "preroll/           left out: what came before the record button lies before the stretch\n" }
    readme += "The original recording stays on the phone; export it with \"Original\" on the export page.\n"
    return written
}

/// A table's text as `readNumberTable` reads it (that function is not compiled into export_check).
private func readNumberLinesForTrim(_ text: String) -> [String: [Double]] {
    var lines = text.split(whereSeparator: { $0 == "\n" || $0 == "\r\n" }).makeIterator()
    guard let head = lines.next() else { return [:] }
    let names = head.split(separator: ",", omittingEmptySubsequences: false).map { $0.trimmingCharacters(in: .whitespaces) }
    var columns = [[Double]](repeating: [], count: names.count)
    while let line = lines.next() {
        let cells = line.split(separator: ",", omittingEmptySubsequences: false)
        if cells.count < names.count { continue }
        for i in 0..<names.count { columns[i].append(Double(cells[i].trimmingCharacters(in: .whitespaces)) ?? .nan) }
    }
    var out: [String: [Double]] = [:]
    for (i, name) in names.enumerated() where !name.isEmpty { out[name] = columns[i] }
    return out
}
