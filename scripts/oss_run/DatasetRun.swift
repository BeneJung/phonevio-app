//
//  DatasetRun.swift (oss_run)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The dataset modes of the runner (OrbSlamSwift/README.md E12, PORTING.md X9): the main loops of ORB-SLAM3's
//  Examples (mono_euroc, mono_inertial_euroc, stereo_euroc, stereo_inertial_euroc, mono_tum_vi,
//  mono_inertial_tum_vi, stereo_tum_vi (CLAHE as in the example), stereo_inertial_tum_vi, rgbd_tum,
//  mono_tum, mono_kitti, stereo_kitti) on the Swift port, with the readers of DatasetReaders.swift.
//
//  usage:  oss_run <vocabulary> <settings.yaml> <folder> <name> --sensor <s> [--dataset <d>] [options]
//    --sensor   mono | mono_inertial | stereo | stereo_inertial | rgbd | rgbd_inertial
//    --dataset  euroc | tumvi | tumrgbd | kitti   (default: euroc for the inertial and mono / stereo
//               sensors, tumrgbd for rgbd, as the first listed that fits)
//    --times <file>   time file (EuRoC: names of the images; TUM-VI: first item of each line); default
//                     <folder>/timestamps.txt, else the first column of <folder>/mav0/cam0/data.csv
//    --imu <file>     IMU file; default <folder>/mav0/imu0/data.csv
//    --assoc <file>   association file of TUM RGB-D (rgbd); default <folder>/associations.txt
//    --depth <folder> depth images of rgbd_inertial (euroc layout): default <folder>/mav0/depth0/data
//    --max-frames <n> only the first n frames
//  folder layouts: euroc / tumvi: <folder>/mav0/cam0/data/<name>.png (cam1 for the right image);
//  tumrgbd: <folder>/rgb/..., <folder>/depth/... named in the association file (rgb.txt for mono);
//  kitti: <folder>/image_0, image_1, times.txt.
//  OSS_RUN_DUMP_INPUTS=<file> (verification): writes one text line per frame with what the Track* call
//  would receive (size and FNV-1a hash of each picture, time bits, number and hash of the IMU samples) and
//  exits without tracking; scripts/oss_check/savers-runner/inputs_oracle.cpp prints the same lines
//  from the examples' own code (cv::imread, cv::createCLAHE, cv::cvtColor).
//  OSS_OPTIONS=<names>: options of OrbSlamOptions as in main.swift.
//  OSS_MAPPER_LATENCY=<n>: System.mMapperLatencyFrames, as in main.swift (sequential schedule).
//  writes: f_<name>.txt and kf_<name>.txt (EuRoC format for euroc / tumvi: SaveTrajectoryEuRoC and
//  SaveKeyFrameTrajectoryEuRoC; TUM format for tumrgbd: SaveTrajectoryTUM (rgbd) and
//  SaveKeyFrameTrajectoryTUM; KITTI: SaveTrajectoryKITTI (stereo) and SaveKeyFrameTrajectoryTUM as the
//  examples save), <name>_stats.json, and the summary line of main.swift.
//  Changes: as main.swift (no pacing, sequential threads; an image scale other than 1 stops the run).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

private func fnv(_ bytes: [UInt8], _ h0: UInt64 = 14695981039346656037) -> UInt64 {
    var h = h0
    for p in bytes { h ^= UInt64(p); h = h &* 1099511628211 }
    return h
}

private func fnv16(_ px: [UInt16]) -> UInt64 {
    var h: UInt64 = 14695981039346656037
    for v in px {
        h ^= UInt64(v & 0xff); h = h &* 1099511628211
        h ^= UInt64(v >> 8); h = h &* 1099511628211
    }
    return h
}

/// FNV-1a over the samples: six floats (4 bytes each, little endian bit patterns) and the time (8 bytes).
private func fnvDoubles(_ s: [IMU.Point]) -> UInt64 {
    var h: UInt64 = 14695981039346656037
    func put(_ v: UInt64, _ bytes: Int) { for i in 0..<bytes { h ^= (v >> UInt64(8 * i)) & 0xff; h = h &* 1099511628211 } }
    for p in s {
        for x in [p.a.x, p.a.y, p.a.z, p.w.x, p.w.y, p.w.z] { put(UInt64(x.bitPattern), 4) }
        put(p.t.bitPattern, 8)
    }
    return h
}

/// The dataset modes. Never returns.
func runDatasetMode(_ args: [String]) -> Never {
    var sensorName: String? = nil, datasetName: String? = nil
    var timesFile: String? = nil, imuFile: String? = nil, assocFile: String? = nil, depthFolder: String? = nil
    var maxFrames = Int.max
    var i = 5
    while i < args.count {
        let a = args[i]
        func value() -> String {
            if i + 1 >= args.count { fail("\(a) needs a value") }
            i += 1
            return args[i]
        }
        switch a {
        case "--sensor": sensorName = value()
        case "--dataset": datasetName = value()
        case "--times": timesFile = value()
        case "--imu": imuFile = value()
        case "--assoc": assocFile = value()
        case "--depth": depthFolder = value()
        case "--max-frames":
            guard let n = Int(value()) else { fail("--max-frames needs a number") }
            maxFrames = n
        case "mono", "fast": break   // the positional words of the monocular call are accepted
        default: fail("unknown argument \(a)")
        }
        i += 1
    }
    let vocPath = args[1], settingsPath = args[2], root = args[3], name = args[4]

    let sensors: [String: System.eSensor] = [
        "mono": .MONOCULAR, "mono_inertial": .IMU_MONOCULAR, "stereo": .STEREO, "stereo_inertial": .IMU_STEREO,
        "rgbd": .RGBD, "rgbd_inertial": .IMU_RGBD,
    ]
    let sensorKey = sensorName ?? (datasetName == "tumrgbd" ? "rgbd" : (datasetName == "kitti" ? "stereo" : "mono_inertial"))
    guard let sensor = sensors[sensorKey] else { fail("unknown sensor \(sensorKey)") }
    let dataset = datasetName ?? (sensor == .RGBD ? "tumrgbd" : "euroc")
    guard ["euroc", "tumvi", "tumrgbd", "kitti"].contains(dataset) else { fail("unknown dataset \(dataset)") }
    let isStereo = sensor == .STEREO || sensor == .IMU_STEREO
    let isRGBD = sensor == .RGBD || sensor == .IMU_RGBD
    let isInertial = sensor == .IMU_MONOCULAR || sensor == .IMU_STEREO || sensor == .IMU_RGBD
    if isInertial && dataset != "euroc" && dataset != "tumvi" { fail("\(sensorKey) needs the euroc or tumvi dataset") }
    if isRGBD && dataset != "tumrgbd" && !(sensor == .IMU_RGBD && dataset == "euroc") { fail("\(sensorKey) needs the tumrgbd dataset (rgbd_inertial: euroc)") }
    if isStereo && dataset == "tumrgbd" { fail("stereo has no tumrgbd dataset") }

    // Load the sequence as the example of the mode does.
    var seq = DatasetSequence()
    let cam0 = root + "/mav0/cam0/data", cam1 = root + "/mav0/cam1/data"
    switch dataset {
    case "euroc", "tumvi":
        var timeNames: [String]
        if let t = timesFile {
            guard let lines = cppLines(t) else { fail("cannot read \(t)") }
            timeNames = lines
        } else if let lines = cppLines(root + "/timestamps.txt") {
            timeNames = lines
        } else if let lines = timesFromCamCSV(root + "/mav0/cam0/data.csv") {
            timeNames = lines
        } else { fail("no time file (--times) in \(root)") }
        // The loaders read a file; write the names to a scratch file only when taken from the folder.
        let tmp = NSTemporaryDirectory() + "/oss_run_times_\(getpid()).txt"
        try? (timeNames.joined(separator: "\n") + "\n").write(toFile: tmp, atomically: true, encoding: .utf8)
        defer { try? FileManager.default.removeItem(atPath: tmp) }
        let loaded = dataset == "euroc"
            ? loadImagesEuRoC(cam0, isStereo ? cam1 : "", tmp, into: &seq, monoEuRoC: sensor == .MONOCULAR)
            : loadImagesTUMVI(cam0, isStereo ? cam1 : "", tmp, into: &seq)
        if !loaded { fail("cannot read the time file") }
        if isInertial {
            let imuPath = imuFile ?? (root + "/mav0/imu0/data.csv")
            if !loadIMU(imuPath, into: &seq) { fail("cannot read \(imuPath)") }
            if seq.imuT.isEmpty { fail("no IMU in \(imuPath)") }
        }
        if sensor == .IMU_RGBD {
            let dfolder = depthFolder ?? (root + "/mav0/depth0/data")
            seq.depth = seq.left.map { dfolder + "/" + (($0 as NSString).lastPathComponent) }
        }
    case "tumrgbd":
        if isRGBD {
            let a = assocFile ?? (root + "/associations.txt")
            if !loadAssociations(a, into: &seq) { fail("cannot read \(a)") }
            if seq.depth.count != seq.left.count { fail("Different number of images for rgb and depth.") }
        } else {
            if !loadImagesTUMMono(root + "/rgb.txt", into: &seq) { fail("cannot read \(root)/rgb.txt") }
        }
    default:   // kitti
        if !loadImagesKITTI(root, stereo: isStereo, into: &seq) { fail("cannot read \(root)/times.txt") }
    }
    if seq.left.isEmpty { fail("No images found in provided path.") }
    let nImages = min(seq.left.count, maxFrames)
    let useCLAHE = dataset == "tumvi"
    let readGrayscaleMode = dataset == "tumvi"   // IMREAD_GRAYSCALE in the TUM-VI examples, IMREAD_UNCHANGED elsewhere

    var firstImu = 0
    if isInertial {
        while firstImu < seq.imuT.count && seq.imuT[firstImu] <= seq.times[0] { firstImu += 1 }
        firstImu -= 1   // first imu measurement to be considered
        if firstImu < 0 { firstImu = 0 }
    }

    let dumpPath = ProcessInfo.processInfo.environment["OSS_RUN_DUMP_INPUTS"]
    var dump = ""
    var runOptions: OrbSlamOptions? = nil
    if let list = ProcessInfo.processInfo.environment["OSS_OPTIONS"] {
        var o = OrbSlamOptions()
        let unknown = o.apply(list)
        if !unknown.isEmpty { fail("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))") }
        runOptions = o
    }

    let clock0 = Date()
    var slamOpt: System? = nil
    var rgbFlag = false
    if dumpPath == nil {
        guard FileManager.default.isReadableFile(atPath: vocPath), FileManager.default.isReadableFile(atPath: settingsPath),
              let s = System(vocPath, settingsPath, sensor, false, options: runOptions) else {
            fail("vocabulary or settings not readable")
        }
        slamOpt = s
        // OSS_MAPPER_LATENCY=<n>: the sequential mapper latency (System.mMapperLatencyFrames), as in main.swift
        if let v = ProcessInfo.processInfo.environment["OSS_MAPPER_LATENCY"], let n = Int(v) { s.mMapperLatencyFrames = n }
        if s.GetImageScale() != 1 { fail("image resizing (Camera.newWidth / newHeight) is not supported by the port") }
        rgbFlag = s.settings_?.rgb() ?? false
    } else {
        // The dump needs Camera.RGB only: read it from the settings file text (the line "Camera.RGB: 1").
        if let text = try? String(contentsOfFile: settingsPath, encoding: .utf8) {
            for line in text.split(whereSeparator: { $0 == "\n" || $0 == "\r" }) {
                let t = line.trimmingCharacters(in: .whitespaces)
                if t.hasPrefix("Camera.RGB:") || t.hasPrefix("Camera.RGB :") {
                    rgbFlag = t.split(separator: ":")[1].trimmingCharacters(in: .whitespaces).prefix(1) == "1"
                }
            }
        }
    }
    let loadSeconds = Date().timeIntervalSince(clock0)

    /// One picture as the example hands it to Track* (and CLAHE for TUM-VI).
    func loadGray(_ path: String) -> OrbGrayImage {
        if readGrayscaleMode {
            guard var g = imreadGrayscale(path) else { fail("Failed to load image at: \(path)") }
            if useCLAHE { g = claheApply(g) }
            return g
        }
        guard let raw = imreadUnchanged(path), let g = trackingGray(raw, rgb: rgbFlag) else { fail("Failed to load image at: \(path)") }
        return g
    }

    var times: [Double] = []
    var located = 0
    for ni in 0..<nImages {
        let tframe = seq.times[ni]
        var imuMeas: [IMU.Point] = []
        if isInertial && ni > 0 {
            while firstImu < seq.imuT.count && seq.imuT[firstImu] <= tframe {
                let a = seq.acc[firstImu], g = seq.gyro[firstImu]
                imuMeas.append(IMU.Point(a.0, a.1, a.2, g.0, g.1, g.2, seq.imuT[firstImu]))
                firstImu += 1
            }
        }
        let path0 = dataset == "tumrgbd" ? root + "/" + seq.left[ni] : seq.left[ni]
        let imLeft = loadGray(path0)
        var imRight: OrbGrayImage? = nil
        var depth: DepthImage? = nil
        if isStereo { imRight = loadGray(seq.right[ni]) }
        if isRGBD {
            let dpath = dataset == "tumrgbd" ? root + "/" + seq.depth[ni] : seq.depth[ni]
            guard case .gray16(let w, let h, let px)? = imreadUnchanged(dpath) else { fail("Failed to load depth image at: \(dpath)") }
            depth = .u16(width: w, height: h, pixels: px)
        }
        if dumpPath != nil {
            var line = "\(ni) \(String(tframe.bitPattern, radix: 16)) \(imLeft.width)x\(imLeft.height) \(String(fnv(imLeft.pixels), radix: 16))"
            if let r = imRight { line += " \(r.width)x\(r.height) \(String(fnv(r.pixels), radix: 16))" }
            if case .u16(let w, let h, let px)? = depth { line += " \(w)x\(h) \(String(fnv16(px), radix: 16))" }
            line += " \(imuMeas.count) \(String(fnvDoubles(imuMeas), radix: 16))\n"
            dump += line
            continue
        }
        let slam = slamOpt!
        let a = Date()
        switch sensor {
        case .MONOCULAR, .IMU_MONOCULAR: _ = slam.TrackMonocular(imLeft, tframe, imuMeas)
        case .STEREO, .IMU_STEREO: _ = slam.TrackStereo(imLeft, imRight!, tframe, imuMeas)
        case .RGBD, .IMU_RGBD: _ = slam.TrackRGBD(imLeft, depth!, tframe, imuMeas)
        }
        times.append(Date().timeIntervalSince(a))
        if slam.GetTrackingState() == Tracking.eTrackingState.OK.rawValue { located += 1 }
    }

    if let path = dumpPath {
        if (try? dump.write(toFile: path, atomically: true, encoding: .utf8)) == nil { fail("cannot write \(path)") }
        exit(0)
    }

    let slam = slamOpt!
    let atlas = slam.GetAtlas()!
    let maps = atlas.CountMaps()
    let keyframes = atlas.KeyFramesInMap()
    var points = 0
    do {
        var biggest: Map? = nil
        var most = 0
        for map in atlas.GetAllMaps() {
            let n = map.GetAllKeyFrames().count
            if n > most { most = n; biggest = map }
        }
        if let b = biggest { for p in b.GetAllMapPoints() where !p.isBad() { points += 1 } }
    }
    slam.Shutdown()
    _ = slam.WaitForThreads(5)
    var most = 0
    for map in atlas.GetAllMaps() { most = max(most, map.GetAllKeyFrames().count) }
    if most > 0 {
        switch dataset {
        case "euroc", "tumvi":
            slam.SaveTrajectoryEuRoC("f_\(name).txt")
            slam.SaveKeyFrameTrajectoryEuRoC("kf_\(name).txt")
        case "tumrgbd":
            if isRGBD { slam.SaveTrajectoryTUM("f_\(name).txt") }
            slam.SaveKeyFrameTrajectoryTUM("kf_\(name).txt")
        default:
            if isStereo { slam.SaveTrajectoryKITTI("f_\(name).txt") }
            if !isStereo { slam.SaveKeyFrameTrajectoryTUM("kf_\(name).txt") }
        }
    }
    let totalSeconds = Date().timeIntervalSince(clock0)
    times.sort()
    let median = times.isEmpty ? 0 : times[times.count / 2]
    let longest = times.last ?? 0
    print(String(format: "\nframes %d, located %d, maps %d, keyframes %d, map points %d; loading %.1f s; tracking median %.1f ms, longest %.1f ms",
                 nImages, located, maps, keyframes, points, loadSeconds, 1000 * median, 1000 * longest))
    let stats: [String: Any] = [
        "name": name, "sensor": sensorKey, "dataset": dataset,
        "frames": nImages, "located": located, "maps": maps, "keyframes": keyframes, "map_points": points,
        "load_seconds": loadSeconds, "total_seconds": totalSeconds,
        "tracking_median_ms": 1000 * median, "tracking_max_ms": 1000 * longest,
    ]
    if let data = try? JSONSerialization.data(withJSONObject: stats, options: [.prettyPrinted, .sortedKeys]) {
        try? data.write(to: URL(fileURLWithPath: "\(name)_stats.json"))
    }
    slam.Release()
    exit(0)
}
