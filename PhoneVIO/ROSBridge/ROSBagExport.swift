//
//  ROSBagExport.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge)
//
//  Turns a recording in EuRoC layout (mav0/cam0 images, mav0/imu0/data.csv, calibration.json
//  or EuRoC's sensor.yaml files) and, if given, a trajectory and a map (.ply) into one ROS 2
//  bag in MCAP (MCAPWriter.swift). New code.
//
//  Topics (frames: ROSFrames.swift):
//    /camera/image/compressed  sensor_msgs/CompressedImage  camera_optical_frame, JPEG
//    /camera/image_raw         sensor_msgs/Image (mono8)    camera_optical_frame, only with rawImages
//    /camera/camera_info       sensor_msgs/CameraInfo       camera_optical_frame, one per image
//    /imu                      sensor_msgs/Imu              imu_link, no orientation
//    /pose                     geometry_msgs/PoseStamped    camera_link in map, one per trajectory pose
//    /path                     nav_msgs/Path                the poses so far, at pathRateHz and at the last pose
//    /tf                       tf2_msgs/TFMessage           map -> camera_link, one per trajectory pose
//    /tf_static                tf2_msgs/TFMessage           camera_link -> camera_optical_frame -> imu_link, once
//    /map_points               sensor_msgs/PointCloud2      map, x y z float32, once (from the .ply)
//
//  Times: header stamps and MCAP log times are the recording's nanoseconds as they are (the
//  phone's clock, not Unix time). The trajectory's poses are the final estimate written after
//  the run (loop closures included), not what was known at that moment.
//
//  Trajectory files: TUM order "t x y z qx qy qz qw" separated by spaces (t in seconds or
//  nanoseconds; ORB-SLAM3's SaveTrajectoryEuRoC writes nanoseconds in this order), or EuRoC
//  CSV "t[ns],px,py,pz,qw,qx,qy,qz". A pose is the camera (monocular) or the IMU body
//  (visual-inertial, ORB-SLAM3's Twb). ORB-SLAM3's SaveTrajectoryEuRoC writes the poses relative
//  to the first keyframe's camera (monocular) or IMU body (visual-inertial), so that world has
//  no z up even after the IMU initialisation; by default the exporter turns it so that z is up
//  (gravity from the accelerometer, see estimateWorldUp). The map .ply must be in the
//  trajectory file's frame; it is turned with it.
//
//  Opening the file: Foxglove opens it as it is; ROS 2 Iron and later play it with
//  `ros2 bag play x.mcap`. Humble wants it inside a bag folder with a metadata.yaml, which
//  `ros2 bag reindex <folder> -s mcap` writes (not tried here: no ROS on this Mac).
//

import Foundation
import simd

// MARK: - Recording

struct ROSCameraCalibration {
    var width: Int
    var height: Int
    var fx: Double, fy: Double, cx: Double, cy: Double
    var distortion: [Double]  // k1 k2 p1 p2 [k3]
}

struct EurocRecording {
    var root: URL
    var images: [(ns: Int64, url: URL)]
    var imu: [(ns: Int64, gyro: SIMD3<Double>, accel: SIMD3<Double>)]
    var camera: ROSCameraCalibration
    /// The camera's pose in the IMU frame (maps camera coordinates to IMU coordinates).
    var T_imu_cam: RigidTransform
    /// Continuous-time noise densities (rad/s/√Hz, m/s²/√Hz) and the IMU rate, if known.
    var gyroNoise: Double?
    var accelNoise: Double?
    var imuRateHz: Double?

    enum LoadError: Error, CustomStringConvertible {
        case notFound(String)
        case bad(String)
        var description: String {
            switch self {
            case .notFound(let s): return "not found: \(s)"
            case .bad(let s): return s
            }
        }
    }

    /// `dir` may be the EuRoC folder (holding mav0), its parent, or mav0 itself.
    static func load(_ dir: URL) throws -> EurocRecording {
        let fm = FileManager.default
        let root: URL
        if fm.fileExists(atPath: dir.appendingPathComponent("mav0").path) { root = dir }
        else if fm.fileExists(atPath: dir.appendingPathComponent("euroc/mav0").path) { root = dir.appendingPathComponent("euroc") }
        else if fm.fileExists(atPath: dir.appendingPathComponent("cam0").path) { root = dir.deletingLastPathComponent() }
        else { throw LoadError.notFound("mav0 in \(dir.path)") }
        let mav0 = root.appendingPathComponent("mav0")

        // Images.
        let camDir = mav0.appendingPathComponent("cam0")
        var images: [(Int64, URL)] = []
        if let csv = try? String(contentsOf: camDir.appendingPathComponent("data.csv"), encoding: .utf8) {
            for line in csv.split(whereSeparator: \.isNewline) where !line.hasPrefix("#") {
                let f = line.split(separator: ",").map { $0.trimmingCharacters(in: .whitespaces) }
                guard f.count >= 2, let t = Int64(f[0]) else { continue }
                images.append((t, camDir.appendingPathComponent("data").appendingPathComponent(f[1])))
            }
        } else {
            let names = (try? fm.contentsOfDirectory(atPath: camDir.appendingPathComponent("data").path)) ?? []
            for n in names {
                guard let t = Int64((n as NSString).deletingPathExtension) else { continue }
                images.append((t, camDir.appendingPathComponent("data").appendingPathComponent(n)))
            }
        }
        images.sort { $0.0 < $1.0 }
        guard !images.isEmpty else { throw LoadError.notFound("images in \(camDir.path)") }

        // IMU.
        var imu: [(Int64, SIMD3<Double>, SIMD3<Double>)] = []
        let imuCSV = mav0.appendingPathComponent("imu0/data.csv")
        if let csv = try? String(contentsOf: imuCSV, encoding: .utf8) {
            for line in csv.split(whereSeparator: \.isNewline) where !line.hasPrefix("#") {
                let f = line.split(separator: ",").map { $0.trimmingCharacters(in: .whitespaces) }
                guard f.count >= 7, let t = Int64(f[0]) else { continue }
                let v = f[1...6].compactMap(Double.init)
                guard v.count == 6 else { continue }
                imu.append((t, SIMD3(v[0], v[1], v[2]), SIMD3(v[3], v[4], v[5])))
            }
        }
        imu.sort { $0.0 < $1.0 }

        var rec = EurocRecording(root: root, images: images.map { (ns: $0.0, url: $0.1) },
                                 imu: imu.map { (ns: $0.0, gyro: $0.1, accel: $0.2) },
                                 camera: ROSCameraCalibration(width: 0, height: 0, fx: 0, fy: 0, cx: 0, cy: 0, distortion: []),
                                 T_imu_cam: .identity)
        let calib = root.appendingPathComponent("calibration.json")
        if fm.fileExists(atPath: calib.path) {
            try rec.readCalibrationJSON(calib)
        } else {
            try rec.readEurocYAML(mav0)
        }
        return rec
    }

    /// phonevio's calibration.json (code/src/phonevio: camera, distortion, R_imu_cam, t_imu_cam, imu_noise).
    private mutating func readCalibrationJSON(_ url: URL) throws {
        guard let j = try JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any],
              let cam = j["camera"] as? [String: Any] else { throw LoadError.bad("calibration.json has no camera") }
        func num(_ d: [String: Any], _ k: String) -> Double? { (d[k] as? NSNumber)?.doubleValue }
        guard let fx = num(cam, "fx"), let fy = num(cam, "fy"), let cx = num(cam, "cx"), let cy = num(cam, "cy"),
              let w = num(cam, "width"), let h = num(cam, "height") else { throw LoadError.bad("calibration.json: camera incomplete") }
        let dist = (j["distortion"] as? [NSNumber])?.map(\.doubleValue) ?? []
        camera = ROSCameraCalibration(width: Int(w), height: Int(h), fx: fx, fy: fy, cx: cx, cy: cy, distortion: dist)
        if let R = j["R_imu_cam"] as? [[NSNumber]], R.count == 3, R.allSatisfy({ $0.count == 3 }) {
            let m = simd_double3x3(rows: R.map { SIMD3($0[0].doubleValue, $0[1].doubleValue, $0[2].doubleValue) })
            let t = (j["t_imu_cam"] as? [NSNumber]).map { SIMD3($0[0].doubleValue, $0[1].doubleValue, $0[2].doubleValue) } ?? .zero
            T_imu_cam = RigidTransform(R: m, translation: t)
        }
        if let n = j["imu_noise"] as? [String: Any] {
            gyroNoise = num(n, "gyro_noise")
            accelNoise = num(n, "accel_noise")
        }
        imuRateHz = num(j, "imu_rate_hz")
    }

    /// EuRoC's own mav0/cam0/sensor.yaml and mav0/imu0/sensor.yaml.
    private mutating func readEurocYAML(_ mav0: URL) throws {
        guard let cam = try? String(contentsOf: mav0.appendingPathComponent("cam0/sensor.yaml"), encoding: .utf8) else {
            throw LoadError.notFound("calibration.json or mav0/cam0/sensor.yaml")
        }
        let intr = yamlNumbers(cam, "intrinsics"), res = yamlNumbers(cam, "resolution")
        guard intr.count == 4, res.count == 2 else { throw LoadError.bad("cam0/sensor.yaml: intrinsics or resolution missing") }
        camera = ROSCameraCalibration(width: Int(res[0]), height: Int(res[1]), fx: intr[0], fy: intr[1], cx: intr[2], cy: intr[3],
                                      distortion: yamlNumbers(cam, "distortion_coefficients"))
        let T_b_cam = yamlTBS(cam) ?? .identity
        var T_b_imu = RigidTransform.identity
        if let imuYAML = try? String(contentsOf: mav0.appendingPathComponent("imu0/sensor.yaml"), encoding: .utf8) {
            T_b_imu = yamlTBS(imuYAML) ?? .identity
            gyroNoise = yamlNumbers(imuYAML, "gyroscope_noise_density").first
            accelNoise = yamlNumbers(imuYAML, "accelerometer_noise_density").first
            imuRateHz = yamlNumbers(imuYAML, "rate_hz").first
        }
        T_imu_cam = T_b_imu.inverse * T_b_cam
    }
}

/// The numbers after "key:" (a single value or a [list], possibly over several lines).
private func yamlNumbers(_ text: String, _ key: String) -> [Double] {
    guard let r = text.range(of: "\n\(key):") ?? (text.hasPrefix("\(key):") ? text.range(of: "\(key):") : nil) else { return [] }
    var rest = text[r.upperBound...]
    if let lb = rest.firstIndex(of: "["), rest[..<lb].allSatisfy({ $0 == " " }), let rb = rest.firstIndex(of: "]") {
        rest = rest[rest.index(after: lb)..<rb]
    } else {
        rest = rest.prefix { $0 != "\n" && $0 != "#" }
    }
    return rest.split(whereSeparator: { ", \n\t".contains($0) }).compactMap { Double($0.split(separator: "#").first ?? "") }
}

/// EuRoC's T_BS (the sensor's pose in the body frame): "T_BS: ... data: [16 values]".
private func yamlTBS(_ text: String) -> RigidTransform? {
    guard let r = text.range(of: "T_BS:") else { return nil }
    let v = yamlNumbers(String(text[r.upperBound...]).replacingOccurrences(of: "  data:", with: "\ndata:"), "data")
    guard v.count == 16 else { return nil }
    let R = simd_double3x3(rows: [SIMD3(v[0], v[1], v[2]), SIMD3(v[4], v[5], v[6]), SIMD3(v[8], v[9], v[10])])
    return RigidTransform(R: R, translation: SIMD3(v[3], v[7], v[11]))
}

// MARK: - Trajectory

struct TrajectoryPose {
    var ns: Int64
    var pose: RigidTransform
}

enum TrajectoryTimeUnit: String { case auto, s, ns }

/// Reads a TUM-order or EuRoC-CSV trajectory (see the header). With `.auto` the unit of a
/// TUM-order file is the one whose times hit more image times (within 1 ms); without image
/// times, values above 1e11 count as nanoseconds.
func readTrajectory(_ url: URL, unit: TrajectoryTimeUnit = .auto, imageTimes: [Int64] = []) throws -> (poses: [TrajectoryPose], unit: TrajectoryTimeUnit) {
    let text = try String(contentsOf: url, encoding: .utf8)
    struct Row { var intPart: Int64; var frac: String; var p: SIMD3<Double>; var q: simd_quatd; var csv: Bool }
    var rows: [Row] = []
    for line in text.split(whereSeparator: \.isNewline) {
        let s = line.trimmingCharacters(in: .whitespaces)
        if s.isEmpty || s.hasPrefix("#") { continue }
        let csv = s.contains(",")
        let f = s.split(whereSeparator: { csv ? $0 == "," : ($0 == " " || $0 == "\t") }).map { $0.trimmingCharacters(in: .whitespaces) }
        guard f.count >= 8 else { continue }
        let v = f[1...7].compactMap(Double.init)
        guard v.count == 7 else { continue }
        // Time: keep the digits exact (nanoseconds do not fit a Double's fraction in seconds).
        let tparts = f[0].split(separator: ".", maxSplits: 1)
        guard let ip = Int64(tparts[0]) else { continue }
        let frac = tparts.count > 1 ? String(tparts[1]) : ""
        guard frac.allSatisfy(\.isNumber) else { continue }
        let p = SIMD3(v[0], v[1], v[2])
        let q = csv ? simd_quatd(ix: v[4], iy: v[5], iz: v[6], r: v[3]) : simd_quatd(ix: v[3], iy: v[4], iz: v[5], r: v[6])
        rows.append(Row(intPart: ip, frac: frac, p: p, q: q, csv: csv))
    }
    func asNs(_ r: Row) -> Int64 {
        let roundUp = (r.frac.first.map { $0 >= "5" } ?? false)
        return r.intPart + (roundUp ? 1 : 0)
    }
    func asS(_ r: Row) -> Int64 {
        let digits = String((r.frac + "000000000").prefix(9))
        let (whole, overflow) = r.intPart.multipliedReportingOverflow(by: 1_000_000_000)
        return overflow ? .max / 2 : whole + (Int64(digits) ?? 0)  // too large for seconds: matches nothing
    }
    var chosen = unit
    if chosen == .auto {
        if rows.first?.csv == true {
            chosen = .ns
        } else if !imageTimes.isEmpty {
            let sorted = imageTimes.sorted()
            func hits(_ conv: (Row) -> Int64) -> Int {
                rows.reduce(0) { n, r in
                    let t = conv(r)
                    var lo = 0, hi = sorted.count
                    while lo < hi { let m = (lo + hi) / 2; if sorted[m] < t { lo = m + 1 } else { hi = m } }
                    let near = [lo - 1, lo].filter { $0 >= 0 && $0 < sorted.count }.map { abs(sorted[$0] - t) }.min() ?? .max
                    return n + (near <= 1_000_000 ? 1 : 0)
                }
            }
            let hn = hits(asNs), hs = hits(asS)
            chosen = hn == hs ? (rows.contains { $0.intPart > 100_000_000_000 } ? .ns : .s) : (hn > hs ? .ns : .s)
        } else {
            chosen = rows.contains { $0.intPart > 100_000_000_000 } ? .ns : .s
        }
    }
    let poses = rows.map { r in
        TrajectoryPose(ns: chosen == .ns ? asNs(r) : asS(r), pose: RigidTransform(rotation: r.q, translation: r.p))
    }.sorted { $0.ns < $1.ns }
    return (poses, chosen)
}

// MARK: - PLY

enum PLYError: Error, CustomStringConvertible {
    case bad(String)
    var description: String { if case .bad(let s) = self { return "PLY: \(s)" }; return "PLY" }
}

/// The x y z of the vertices of a PLY file (ascii, binary_little_endian or binary_big_endian).
func readPLYPoints(_ url: URL) throws -> [SIMD3<Float>] {
    let data = try Data(contentsOf: url)
    guard let endRange = data.range(of: Data("end_header".utf8)) else { throw PLYError.bad("no end_header") }
    var bodyStart = endRange.upperBound
    if bodyStart < data.endIndex, data[bodyStart] == 0x0D { bodyStart += 1 }
    if bodyStart < data.endIndex, data[bodyStart] == 0x0A { bodyStart += 1 }
    guard let header = String(data: data[data.startIndex..<endRange.lowerBound], encoding: .ascii) else { throw PLYError.bad("header not ASCII") }
    var format = ""
    var elements: [(name: String, count: Int, props: [(type: String, name: String)])] = []
    for line in header.split(whereSeparator: \.isNewline) {
        let w = line.split(separator: " ").map(String.init)
        guard let k = w.first else { continue }
        switch k {
        case "format": format = w.count > 1 ? w[1] : ""
        case "element": if w.count >= 3, let n = Int(w[2]) { elements.append((w[1], n, [])) }
        case "property":
            guard !elements.isEmpty else { continue }
            if w.count >= 2, w[1] == "list" { elements[elements.count - 1].props.append(("list", w.last ?? "")) }
            else if w.count >= 3 { elements[elements.count - 1].props.append((w[1], w[2])) }
        default: break
        }
    }
    guard let vi = elements.firstIndex(where: { $0.name == "vertex" }) else { throw PLYError.bad("no vertex element") }
    guard vi == 0 || format == "ascii" else { throw PLYError.bad("vertex must be the first element in a binary PLY") }
    let v = elements[vi]
    guard let ix = v.props.firstIndex(where: { $0.name == "x" }), let iy = v.props.firstIndex(where: { $0.name == "y" }),
          let iz = v.props.firstIndex(where: { $0.name == "z" }) else { throw PLYError.bad("vertex has no x y z") }
    var pts: [SIMD3<Float>] = []
    pts.reserveCapacity(v.count)
    if format == "ascii" {
        guard let body = String(data: data[bodyStart...], encoding: .ascii) else { throw PLYError.bad("body not ASCII") }
        var lines = body.split(whereSeparator: \.isNewline).makeIterator()
        for e in elements[..<vi] { for _ in 0..<e.count { _ = lines.next() } }
        for _ in 0..<v.count {
            guard let l = lines.next() else { throw PLYError.bad("too few vertices") }
            let f = l.split(separator: " ")
            guard f.count > max(ix, iy, iz), let x = Float(f[ix]), let y = Float(f[iy]), let z = Float(f[iz]) else { throw PLYError.bad("bad vertex line") }
            pts.append(SIMD3(x, y, z))
        }
        return pts
    }
    let big: Bool
    switch format {
    case "binary_little_endian": big = false
    case "binary_big_endian": big = true
    default: throw PLYError.bad("format \(format)")
    }
    let sizes: [String: Int] = ["char": 1, "int8": 1, "uchar": 1, "uint8": 1, "short": 2, "int16": 2, "ushort": 2, "uint16": 2,
                                "int": 4, "int32": 4, "uint": 4, "uint32": 4, "float": 4, "float32": 4, "double": 8, "float64": 8]
    var offsets: [Int] = []
    var stride = 0
    for p in v.props {
        guard let s = sizes[p.type] else { throw PLYError.bad("vertex property type \(p.type)") }
        offsets.append(stride)
        stride += s
    }
    guard data.count - (bodyStart - data.startIndex) >= stride * v.count else { throw PLYError.bad("file too short") }
    func value(_ base: Int, _ k: Int) -> Float {
        let o = base + offsets[k]
        let n = sizes[v.props[k].type]!
        var raw: UInt64 = 0
        for b in 0..<n {
            let byte = UInt64(data[data.startIndex + o + b])
            raw |= big ? byte << UInt64(8 * (n - 1 - b)) : byte << UInt64(8 * b)
        }
        switch v.props[k].type {
        case "float", "float32": return Float(bitPattern: UInt32(raw))
        case "double", "float64": return Float(Double(bitPattern: raw))
        case "char", "int8": return Float(Int8(bitPattern: UInt8(raw)))
        case "short", "int16": return Float(Int16(bitPattern: UInt16(raw)))
        case "int", "int32": return Float(Int32(bitPattern: UInt32(raw)))
        default: return Float(raw)
        }
    }
    for i in 0..<v.count {
        let base = bodyStart - data.startIndex + i * stride
        pts.append(SIMD3(value(base, ix), value(base, iy), value(base, iz)))
    }
    return pts
}

// MARK: - Export

struct ROSBagExportOptions {
    enum PoseFrame: String { case auto, camera, imu }
    enum World: String { case gravity, file }

    var trajectory: URL?
    /// What the trajectory's poses are: the camera or the IMU body. auto: from the file name
    /// ("inertial" -> imu, otherwise camera).
    var poseFrame: PoseFrame = .auto
    /// map = the trajectory file's frame turned so that z is up (gravity from the
    /// accelerometer; origin at the first camera, x its viewing direction made horizontal),
    /// or the file's frame as it is.
    var world: World = .gravity
    var timeUnit: TrajectoryTimeUnit = .auto
    var ply: URL?
    var jpegQuality = 0.9
    var rawImages = false
    var pathRateHz = 1.0
    /// Bytes per MCAP chunk; 0 = no chunks (messages straight in the data section).
    var chunkSize = 1 << 20
}

struct ROSBagExportReport {
    var topics: [(topic: String, type: String, count: Int)] = []
    var notes: [String] = []
    var bytes: UInt64 = 0
}

enum ROSBagExportError: Error, CustomStringConvertible {
    case image(URL)
    case trajectory(String)
    var description: String {
        switch self {
        case .image(let u): return "cannot read or encode \(u.path)"
        case .trajectory(let s): return "trajectory: \(s)"
        }
    }
}

/// The up direction (against gravity) in the trajectory's world: the mean accelerometer
/// reading around each pose (±0.25 s; at rest it points up), turned into the world by that
/// pose, averaged over all poses. `T_x_imu` maps IMU coordinates into the pose's frame.
/// Also gives the median angle (degrees) between each pose's own estimate and the mean: a few
/// degrees when the poses, the extrinsics and the IMU agree; tens of degrees when not.
func estimateWorldUp(poses: [TrajectoryPose], imu: [(ns: Int64, gyro: SIMD3<Double>, accel: SIMD3<Double>)],
                     T_x_imu: RigidTransform) -> (up: SIMD3<Double>, medianSpreadDeg: Double)? {
    guard !imu.isEmpty else { return nil }
    let times = imu.map(\.ns)
    func lowerBound(_ t: Int64) -> Int {
        var lo = 0, hi = times.count
        while lo < hi { let m = (lo + hi) / 2; if times[m] < t { lo = m + 1 } else { hi = m } }
        return lo
    }
    var sum = SIMD3<Double>.zero
    var each: [SIMD3<Double>] = []
    for p in poses {
        let a = lowerBound(p.ns - 250_000_000), b = lowerBound(p.ns + 250_000_000)
        guard b > a else { continue }
        var acc = SIMD3<Double>.zero
        for i in a..<b { acc += imu[i].accel }
        let upImu = simd_normalize(acc)
        let u = p.pose.rotation.act(T_x_imu.rotation.act(upImu))
        each.append(u)
        sum += u
    }
    guard simd_length(sum) > 1e-9 else { return nil }
    let up = simd_normalize(sum)
    let angles = each.map { acos(max(-1, min(1, simd_dot($0, up)))) * 180 / .pi }.sorted()
    return (up, angles[angles.count / 2])
}

/// The turn into a frame with z = up, x = the first camera's viewing direction made
/// horizontal, origin at the first camera. Returns T_map_world.
func gravityAlignedMap(up: SIMD3<Double>, firstCamera T_w_c: RigidTransform) -> RigidTransform {
    let z = simd_normalize(up)
    var x = T_w_c.rotation.act(SIMD3(0, 0, 1))
    x -= simd_dot(x, z) * z
    if simd_length(x) < 0.05 {  // looking straight up or down: use the image's up instead
        x = T_w_c.rotation.act(SIMD3(0, -1, 0))
        x -= simd_dot(x, z) * z
    }
    x = simd_normalize(x)
    let y = simd_cross(z, x)
    let A = simd_double3x3(rows: [x, y, z])
    let R = RigidTransform(R: A, translation: .zero)
    return RigidTransform(R: A, translation: -R.apply(T_w_c.translation))
}

/// Writes the bag. `progress` gets the fraction done (0...1) now and then.
@discardableResult
func exportROSBag(recording dir: URL, to out: URL, options: ROSBagExportOptions = ROSBagExportOptions(),
                  progress: ((Double) -> Void)? = nil) throws -> ROSBagExportReport {
    let rec = try EurocRecording.load(dir)
    var report = ROSBagExportReport()

    // Trajectory -> camera_link poses in map.
    var linkPoses: [(ns: Int64, T: RigidTransform)] = []
    var T_map_world = RigidTransform.identity
    if let tURL = options.trajectory {
        let (poses, unit) = try readTrajectory(tURL, unit: options.timeUnit, imageTimes: rec.images.map(\.ns))
        guard !poses.isEmpty else { throw ROSBagExportError.trajectory("no poses in \(tURL.lastPathComponent)") }
        var frame = options.poseFrame
        if frame == .auto { frame = tURL.lastPathComponent.lowercased().contains("inertial") ? .imu : .camera }
        // T_x_cam: camera in the pose's frame x.
        let T_x_cam = frame == .imu ? rec.T_imu_cam : .identity
        let camPoses = poses.map { TrajectoryPose(ns: $0.ns, pose: $0.pose * T_x_cam) }
        let est = estimateWorldUp(poses: camPoses, imu: rec.imu, T_x_imu: rec.T_imu_cam.inverse)
        if let (up, spread) = est {
            let tilt = acos(max(-1, min(1, up.z))) * 180 / .pi
            report.notes.append(String(format: "up (from the accelerometer) in the file's frame: (%.3f, %.3f, %.3f), %.1f deg from +z; per-pose median spread %.1f deg",
                                       up.x, up.y, up.z, tilt, spread))
            if spread > 15 { report.notes.append("warning: the poses and the accelerometer disagree by more than 15 deg; check --pose-frame and the extrinsics") }
        }
        let turned = options.world == .gravity && est != nil
        if turned {
            T_map_world = gravityAlignedMap(up: est!.up, firstCamera: camPoses[0].pose)
        } else if options.world == .gravity {
            report.notes.append("no IMU data: map is the trajectory file's frame as it is")
        }
        report.notes.append("trajectory \(tURL.lastPathComponent): \(poses.count) poses of the \(frame == .imu ? "IMU body" : "camera"), times in \(unit.rawValue); map = \(turned ? "file's frame turned to z up" : "file's frame as it is")")
        let T_optical_link = ROSFrames.T_link_optical.inverse
        linkPoses = camPoses.map { (ns: $0.ns, T: T_map_world * $0.pose * T_optical_link) }
    }

    // Map points.
    var mapPoints: [SIMD3<Float>] = []
    if let ply = options.ply {
        let pts = try readPLYPoints(ply)
        let R = simd_float3x3(T_map_world.matrix.columns.0.toFloat, T_map_world.matrix.columns.1.toFloat, T_map_world.matrix.columns.2.toFloat)
        let t = T_map_world.translation.toFloat
        mapPoints = pts.map { R * $0 + t }
        report.notes.append("map \(ply.lastPathComponent): \(pts.count) points")
    }

    // Writer and channels.
    var mo = MCAPWriter.Options()
    mo.chunkSize = options.chunkSize
    mo.chunked = options.chunkSize > 0
    let w = try MCAPWriter(url: out, options: mo)
    let chImage = try w.addROS2Channel(topic: "/camera/image/compressed", type: ROSCompressedImage.self)
    let chRaw = options.rawImages ? try w.addROS2Channel(topic: "/camera/image_raw", type: ROSImage.self) : nil
    let chInfo = try w.addROS2Channel(topic: "/camera/camera_info", type: ROSCameraInfo.self)
    let chImu = rec.imu.isEmpty ? nil : try w.addROS2Channel(topic: "/imu", type: ROSImu.self)
    let chPose = linkPoses.isEmpty ? nil : try w.addROS2Channel(topic: "/pose", type: ROSPoseStamped.self)
    let chPath = linkPoses.isEmpty ? nil : try w.addROS2Channel(topic: "/path", type: ROSPath.self)
    let chTF = linkPoses.isEmpty ? nil : try w.addROS2Channel(topic: "/tf", type: ROSTFMessage.self)
    let chStatic = try w.addROS2Channel(topic: "/tf_static", type: ROSTFMessage.self, qos: .latched)
    let chMap = options.ply == nil ? nil : try w.addROS2Channel(topic: "/map_points", type: ROSPointCloud2.self, qos: .latched)

    // Events in time order. Kind order at equal times: static, map, imu, pose, tf, path, image.
    enum Kind: Int { case tfStatic, map, imu, pose, tf, path, image }
    var events: [(ns: Int64, kind: Kind, i: Int)] = []
    for (i, im) in rec.images.enumerated() { events.append((im.ns, .image, i)) }
    if chImu != nil { for (i, s) in rec.imu.enumerated() { events.append((s.ns, .imu, i)) } }
    if !linkPoses.isEmpty {
        var nextPath = linkPoses[0].ns
        let step = Int64(1e9 / max(options.pathRateHz, 1e-6))
        for (i, p) in linkPoses.enumerated() {
            events.append((p.ns, .pose, i))
            events.append((p.ns, .tf, i))
            if p.ns >= nextPath || i == linkPoses.count - 1 {
                events.append((p.ns, .path, i))
                while nextPath <= p.ns { nextPath += step }
            }
        }
    }
    let t0 = events.map(\.ns).min() ?? 0
    events.append((t0, .tfStatic, 0))
    if chMap != nil { events.append((t0, .map, 0)) }
    events.sort { ($0.ns, $0.kind.rawValue, $0.i) < ($1.ns, $1.kind.rawValue, $1.i) }

    let cam = rec.camera
    let gyroVar = rec.gyroNoise.flatMap { n in rec.imuRateHz.map { n * n * $0 } } ?? 0
    let accelVar = rec.accelNoise.flatMap { n in rec.imuRateHz.map { n * n * $0 } } ?? 0
    var counts: [String: Int] = [:]
    var sizeWarned = false
    func put<T: ROSMessage>(_ ch: UInt16?, _ topic: String, _ ns: Int64, _ m: T) throws {
        guard let ch = ch else { return }
        try w.write(channel: ch, logTime: UInt64(max(0, ns)), message: m)
        counts[topic, default: 0] += 1
    }

    for (k, e) in events.enumerated() {
        switch e.kind {
        case .tfStatic:
            let T_opt_imu = rec.T_imu_cam.inverse
            let m = ROSTFMessage(transforms: [
                ROSFrames.T_link_optical.transformStamped(stamp: e.ns, parent: ROSFrames.cameraLink, child: ROSFrames.cameraOptical),
                T_opt_imu.transformStamped(stamp: e.ns, parent: ROSFrames.cameraOptical, child: ROSFrames.imu),
            ])
            try put(chStatic, "/tf_static", e.ns, m)
        case .map:
            try put(chMap, "/map_points", e.ns, ROSPointCloud2.xyz(header: ROSHeader(nanoseconds: e.ns, frameId: ROSFrames.map), points: mapPoints))
        case .imu:
            let s = rec.imu[e.i]
            try put(chImu, "/imu", e.ns, ROSImu(header: ROSHeader(nanoseconds: s.ns, frameId: ROSFrames.imu),
                                                 angularVelocity: s.gyro, linearAcceleration: s.accel,
                                                 gyroVariance: gyroVar, accelVariance: accelVar))
        case .pose:
            let p = linkPoses[e.i]
            try put(chPose, "/pose", e.ns, ROSPoseStamped(header: ROSHeader(nanoseconds: p.ns, frameId: ROSFrames.map), pose: p.T.pose()))
        case .tf:
            let p = linkPoses[e.i]
            try put(chTF, "/tf", e.ns, ROSTFMessage(transforms: [p.T.transformStamped(stamp: p.ns, parent: ROSFrames.map, child: ROSFrames.cameraLink)]))
        case .path:
            let poses = linkPoses[0...e.i].map { ROSPoseStamped(header: ROSHeader(nanoseconds: $0.ns, frameId: ROSFrames.map), pose: $0.T.pose()) }
            try put(chPath, "/path", e.ns, ROSPath(header: ROSHeader(nanoseconds: e.ns, frameId: ROSFrames.map), poses: poses))
        case .image:
            let im = rec.images[e.i]
            guard let cg = ROSImageCoding.load(im.url) else { throw ROSBagExportError.image(im.url) }
            if !sizeWarned, cam.width > 0, cg.width != cam.width || cg.height != cam.height {
                report.notes.append("images are \(cg.width)x\(cg.height), the calibration says \(cam.width)x\(cam.height)")
                sizeWarned = true
            }
            let header = ROSHeader(nanoseconds: im.ns, frameId: ROSFrames.cameraOptical)
            let gray = ROSImageCoding.isGray(cg)
            guard let jpg = ROSImageCoding.jpeg(cg, quality: options.jpegQuality) else { throw ROSBagExportError.image(im.url) }
            try put(chImage, "/camera/image/compressed", e.ns,
                    ROSCompressedImage(header: header, format: ROSImageCoding.jpegFormat(gray: gray), data: jpg))
            if chRaw != nil {
                guard let px = ROSImageCoding.grayPixels(cg) else { throw ROSBagExportError.image(im.url) }
                try put(chRaw, "/camera/image_raw", e.ns, ROSImage.mono8(header: header, width: cg.width, height: cg.height, pixels: px))
            }
            try put(chInfo, "/camera/camera_info", e.ns,
                    ROSCameraInfo.pinhole(header: header, width: cam.width > 0 ? cam.width : cg.width, height: cam.height > 0 ? cam.height : cg.height,
                                          fx: cam.fx, fy: cam.fy, cx: cam.cx, cy: cam.cy, distortion: cam.distortion))
        }
        if k % 200 == 0 { progress?(Double(k) / Double(events.count)) }
    }
    try w.close()
    progress?(1)

    let types: [(String, String)] = [
        ("/camera/image/compressed", ROSCompressedImage.typeName), ("/camera/image_raw", ROSImage.typeName),
        ("/camera/camera_info", ROSCameraInfo.typeName), ("/imu", ROSImu.typeName), ("/pose", ROSPoseStamped.typeName),
        ("/path", ROSPath.typeName), ("/tf", ROSTFMessage.typeName), ("/tf_static", ROSTFMessage.typeName),
        ("/map_points", ROSPointCloud2.typeName),
    ]
    report.topics = types.compactMap { t in counts[t.0].map { (t.0, t.1, $0) } }
    report.bytes = ((try? FileManager.default.attributesOfItem(atPath: out.path)[.size]) as? NSNumber)?.uint64Value ?? 0
    return report
}

private extension SIMD3 where Scalar == Double {
    var toFloat: SIMD3<Float> { SIMD3<Float>(Float(x), Float(y), Float(z)) }
}
