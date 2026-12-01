//
//  OrbSlamPass.swift
//  phone2vio
//
//  ORB-SLAM3 on a finished recording, on the phone: the stored video and IMU are read
//  back as in RecordingPass.swift and handed to ORB-SLAM3 (monocular-inertial) through
//  the framework built in the folder orbslam3-ios. What comes back is put in the same
//  form as the result of our own odometry, so the same views and the same export show it.
//
//  What was kept from before the recording (preroll/, see PrerollRecorder.swift) goes in
//  first, as in RecordingPass.swift: ORB-SLAM3 then starts the recording with the map and
//  the IMU initialisation it built while the phone was aimed. The path starts with the
//  recording all the same.
//
//  The framework is under the GPLv3; this file is only compiled in when it is linked.
//

import Foundation
import AVFoundation
import CoreVideo
import simd
#if canImport(ORBSLAM3)
import ORBSLAM3
#endif

struct OrbSlamPassResult {
    var ns: [Double]                 // frame times on the IMU clock
    var p: [V3]                      // camera in the world, metres
    var q: [simd_quatd]              // world <- camera
    var points: [V3]
    var up: V3?
    var frames: Int                  // frames of the recording handed over
    var located: Int                 // of those, located by ORB-SLAM3 when they came in
    var preroll = 0.0                // s from before the recording that went in
    var maps: Int
    var keyframes: Int
    var delay: Double
    var loadSeconds: Double
    var trackSeconds: Double
    var pathLength: Double
    var fastest = 0.0                // m/s, the highest speed over half a second of the path
}

let orbSlamAvailable: Bool = {
    #if canImport(ORBSLAM3)
    return Bundle.main.url(forResource: "ORBvoc", withExtension: "bin") != nil
    #else
    return false
    #endif
}()

/// The settings file ORB-SLAM3 reads, for a pinhole camera of the given size (as
/// phone2vio writes it on the Mac; noise values are its generic ones for phones).
func orbSlamSettings(width: Int, height: Int, fx: Double, fy: Double, cx: Double, cy: Double, fps: Double,
                     imuRate: Double, mounting: M3, loopClosing: Bool = true) -> String {
    // Camera to body (IMU): the columns of `mounting` are the camera axes in device axes.
    var rows: [String] = []
    for r in 0..<3 { rows.append(String(format: "%.8f, %.8f, %.8f, 0.00000000", mounting[0, r], mounting[1, r], mounting[2, r])) }
    rows.append("0.00000000, 0.00000000, 0.00000000, 1.00000000")
    return """
    %YAML:1.0
    File.version: "1.0"

    Camera.type: "PinHole"
    Camera1.fx: \(String(format: "%.4f", fx))
    Camera1.fy: \(String(format: "%.4f", fy))
    Camera1.cx: \(String(format: "%.4f", cx))
    Camera1.cy: \(String(format: "%.4f", cy))
    Camera1.k1: 0.0
    Camera1.k2: 0.0
    Camera1.p1: 0.0
    Camera1.p2: 0.0

    Camera.width: \(width)
    Camera.height: \(height)
    Camera.fps: \(Int(fps.rounded()))
    Camera.RGB: 1

    loopClosing: \(loopClosing ? 1 : 0)

    IMU.T_b_c1: !!opencv-matrix
       rows: 4
       cols: 4
       dt: f
       data: [\(rows.joined(separator: ",\n         "))]

    IMU.NoiseGyro: 2.4e-03
    IMU.NoiseAcc: 1.6e-02
    IMU.GyroWalk: 2.0e-05
    IMU.AccWalk: 5.5e-05
    IMU.Frequency: \(String(format: "%.1f", imuRate))

    ORBextractor.nFeatures: 1500
    ORBextractor.scaleFactor: 1.2
    ORBextractor.nLevels: 8
    ORBextractor.iniThFAST: 20
    ORBextractor.minThFAST: 7

    Viewer.KeyFrameSize: 0.05
    Viewer.KeyFrameLineWidth: 1.0
    Viewer.GraphLineWidth: 0.9
    Viewer.PointSize: 2.0
    Viewer.CameraSize: 0.08
    Viewer.CameraLineWidth: 3.0
    Viewer.ViewpointX: 0.0
    Viewer.ViewpointY: -0.7
    Viewer.ViewpointZ: -3.5
    Viewer.ViewpointF: 500.0

    """.split(separator: "\n", omittingEmptySubsequences: false).map { $0.hasPrefix("    ") ? String($0.dropFirst(4)) : String($0) }
        .joined(separator: "\n")
}

/// `keepYoungMaps`: see orbslam3_set_keep_young_maps in the framework's header.
/// `vocabulary`: the ORB vocabulary in its binary form. `delay`: frame timestamps behind
/// the IMU clock [s]. `progress` gets the share done and returns false to stop.
func runOrbSlamPass(directory: URL, vocabulary: URL, delay: Double = 0.015, rows: Int = 480, frameRate: Double = 30,
                    mounting: M3 = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1)), waitForVideo: Double = 0,
                    loopClosing: Bool = true, pace: Double = 0, usePreroll: Bool = true, keepYoungMaps: Bool = true,
                    progress: ((Double) -> Bool)? = nil) throws -> OrbSlamPassResult {
    #if canImport(ORBSLAM3)
    let frames = readNumberTable(directory.appendingPathComponent("odometry.csv"))
    guard let frameT = frames["timestamp"], frameT.count >= 10 else { throw RecordingPassError.missing("odometry.csv") }
    func middle(_ name: String) -> Double? { frames[name].map { median($0.filter { $0.isFinite }) } }
    guard let fx = middle("fx"), let fy = middle("fy"), let cx = middle("cx"), let cy = middle("cy"), fx.isFinite else {
        throw RecordingPassError.missing("the intrinsics in odometry.csv")
    }
    var parts = usePreroll ? prerollParts(of: directory, before: frameT[0], wait: waitForVideo) : []
    let merged = mergedImu(parts.map { $0.imu } + [readNumberTable(directory.appendingPathComponent("imu.csv"))])
    guard merged.count >= 10 else { throw RecordingPassError.missing("imu.csv") }
    parts.append(RecordingPart(video: directory.appendingPathComponent("rgb.mp4"), frames: frames, frameT: frameT,
                               imu: [:], recording: true))
    let imuT = merged.map { $0.t }
    let ax = merged.map { $0.a.x }, ay = merged.map { $0.a.y }, az = merged.map { $0.a.z }
    let gx = merged.map { $0.w.x }, gy = merged.map { $0.w.y }, gz = merged.map { $0.w.z }
    // ORB-SLAM3 takes the IMU in its own (device) axes; Core Motion's accelerometer value is
    // minus the specific force, in g.
    let force = -9.80665
    var imuDts: [Double] = []
    for i in 1..<imuT.count { imuDts.append(imuT[i] - imuT[i - 1]) }

    var asset = AVURLAsset(url: directory.appendingPathComponent("rgb.mp4"))
    let patience = Date().addingTimeInterval(waitForVideo)
    while asset.tracks(withMediaType: .video).isEmpty && Date() < patience {
        Thread.sleep(forTimeInterval: 0.25)
        asset = AVURLAsset(url: directory.appendingPathComponent("rgb.mp4"))
    }
    guard let mainTrack = asset.tracks(withMediaType: .video).first else { throw RecordingPassError.video("no video track") }
    // ORB-SLAM3 takes one image size for all frames: that of the recording made smaller by a
    // whole factor. The pieces from before it are stored at that size; one that is not is left out.
    let cameraSize = mainTrack.naturalSize
    let factor = max(1, Int(abs(cameraSize.height)) / rows)
    let workingRows = Int(abs(cameraSize.height)) / factor, workingColumns = Int(abs(cameraSize.width)) / factor

    var dts: [Double] = []
    for k in 1..<frameT.count { dts.append(frameT[k] - frameT[k - 1]) }
    // Frames are chosen by their time, not by counting: a recording that lost frames has
    // some 17 ms and some 50 ms apart, and every second one is then no even 30 per second.
    // ORB-SLAM3 also needs two IMU samples between frames (see orbslam3_track). The choice
    // runs on across the pieces into the recording.
    let spacing = max(0.8 / frameRate, 2.5 * median(imuDts))
    var lastHanded = -Double.infinity
    var firstTime: Double?
    var paceStart = Date()

    var slam: OpaquePointer?
    defer { if let slam = slam { orbslam3_destroy(slam) } }
    var loadSeconds = 0.0
    var nextImu = 0
    var handed = 0, located = 0, handedBefore = 0
    var firstHanded: Double?, firstRecorded: Double?
    var samples: [Double] = []
    let totalFrames = Double(parts.reduce(0) { $0 + $1.frameT.count })
    var framesBefore = 0
    let tic = Date()
    for part in parts {
    let partT = part.frameT
    defer { framesBefore += partT.count }
    let partAsset = part.recording ? asset : AVURLAsset(url: part.video)
    guard let track = partAsset.tracks(withMediaType: .video).first else {
        if part.recording { throw RecordingPassError.video("no video track") }
        continue
    }
    if !part.recording && (Int(abs(track.naturalSize.height)) != workingRows || Int(abs(track.naturalSize.width)) != workingColumns) { continue }
    let reader: AVAssetReader
    do { reader = try AVAssetReader(asset: partAsset) } catch {
        if part.recording { throw RecordingPassError.video("\(error)") }
        continue
    }
    let output = AVAssetReaderTrackOutput(track: track, outputSettings: [
        kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange])
    output.alwaysCopiesSampleData = false
    reader.add(output)
    guard reader.startReading() else {
        if part.recording { throw RecordingPassError.video("\(String(describing: reader.error))") }
        continue
    }
    var index = 0
    while let sample = output.copyNextSampleBuffer() {
        defer { index += 1 }
        if index >= partT.count { break }
        let t = partT[index] + delay
        if t - lastHanded < spacing { continue }
        if t < imuT[0] + 0.005 || t > imuT[imuT.count - 1] - 0.005 { continue }
        guard let buffer = CMSampleBufferGetImageBuffer(sample) else { continue }
        CVPixelBufferLockBaseAddress(buffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) else { continue }
        let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
        let image = GrayImage(luma: base.assumingMemoryBound(to: UInt8.self), width: width, height: height,
                              bytesPerRow: CVPixelBufferGetBytesPerRowOfPlane(buffer, 0), factor: max(1, height / rows))
        if image.height != workingRows || image.width != workingColumns { continue }
        lastHanded = t
        let gray = image.data.map { UInt8(max(0, min(255, $0.rounded()))) }
        if slam == nil {
            // A block of `factor` pixels became one: the principal point moves with it.
            let s = 1 / Double(factor)
            let text = orbSlamSettings(width: image.width, height: image.height, fx: fx * s, fy: fy * s,
                                       cx: (cx + 0.5) * s - 0.5, cy: (cy + 0.5) * s - 0.5, fps: min(frameRate, 1 / median(dts)),
                                       imuRate: 1 / median(imuDts), mounting: mounting, loopClosing: loopClosing)
            let settings = FileManager.default.temporaryDirectory.appendingPathComponent("orbslam3_settings.yaml")
            try text.write(to: settings, atomically: true, encoding: .utf8)
            let start = Date()
            // Without this ORB-SLAM3 clears each young map at the first difficulty, and on
            // hand-held recordings it then has no path for half of them (see orbslam3-ios).
            orbslam3_set_keep_young_maps(keepYoungMaps ? 1 : 0)
            slam = orbslam3_create(vocabulary.path, settings.path, Int32(ORBSLAM3_IMU_MONOCULAR))
            loadSeconds = Date().timeIntervalSince(start)
            guard slam != nil else { throw RecordingPassError.missing("the vocabulary or the settings of ORB-SLAM3") }
            // The IMU sample just before the first frame starts the first interval.
            while nextImu < imuT.count && imuT[nextImu] <= t { nextImu += 1 }
            if nextImu > 0 { nextImu -= 1 }
        }
        samples.removeAll(keepingCapacity: true)
        if handed + handedBefore > 0 {
            while nextImu < imuT.count && imuT[nextImu] <= t {
                samples += [imuT[nextImu], force * ax[nextImu], force * ay[nextImu], force * az[nextImu], gx[nextImu], gy[nextImu], gz[nextImu]]
                nextImu += 1
            }
        }
        // ORB-SLAM3 builds its map on threads of its own while the frames come in. With
        // `pace` the frames come no faster than that many times the recording's own speed,
        // so those threads get the time they would have had live. 0: as fast as it goes.
        if pace > 0 {
            if firstTime == nil { firstTime = t; paceStart = Date() }
            let due = (t - (firstTime ?? t)) / pace - Date().timeIntervalSince(paceStart)
            if due > 0 { Thread.sleep(forTimeInterval: due) }
        }
        let state = orbslam3_track(slam, gray, Int32(image.width), Int32(image.height), Int32(image.width), t,
                                   samples, Int32(samples.count / 7), nil)
        if firstHanded == nil { firstHanded = t }
        if part.recording {
            if firstRecorded == nil { firstRecorded = t }
            handed += 1
            if state == Int32(ORBSLAM3_OK) { located += 1 }
        } else {
            handedBefore += 1
        }
        if let report = progress, (handed + handedBefore) % 10 == 0,
           !report(0.97 * Double(framesBefore + index) / max(totalFrames, 1)) {
            reader.cancelReading()
            throw RecordingPassError.stopped
        }
    }
    }
    guard let system = slam, handed >= 10 else { throw RecordingPassError.tooShort }
    let trackSeconds = Date().timeIntervalSince(tic) - loadSeconds

    // The map, then the path as ORB-SLAM3 writes it once its threads have stopped: the
    // pose of the device (IMU) per frame, in a world that starts at its first keyframe.
    let maps = Int(orbslam3_map_count(system)), keyframes = Int(orbslam3_keyframe_count(system))
    orbslam3_shutdown(system)
    let file = FileManager.default.temporaryDirectory.appendingPathComponent("orbslam3_frames.txt")
    try? FileManager.default.removeItem(at: file)
    guard orbslam3_save_trajectory(system, file.path, nil) == 0 else { throw RecordingPassError.noMap }
    let count = Int(orbslam3_map_points(system, nil, 0))
    var xyz = [Float](repeating: 0, count: 3 * max(count, 1))
    let got = min(count, Int(orbslam3_map_points(system, &xyz, Int32(count))))
    let body = readStoredTrajectory(file)
    // Camera pose from device pose: the camera sits in the device as `mounting` says.
    let cameraInBody = simd_quatd(mounting)
    var out = OrbSlamPassResult(ns: [], p: [], q: [], points: [], up: nil, frames: handed, located: located, maps: maps,
                                keyframes: keyframes, delay: delay, loadSeconds: loadSeconds, trackSeconds: trackSeconds, pathLength: 0)
    // The path starts with the recording; the map keeps what was built before it.
    let from = (firstRecorded ?? 0) * 1e9 - 1000
    out.preroll = (firstRecorded ?? 0) - (firstHanded ?? firstRecorded ?? 0)
    // Which way is up: hand-held, the accelerometer shows gravity on average.
    var forceSum = V3(0, 0, 0)
    var j = 0
    var seen = Set<Double>()
    for pose in body where pose.ns >= from && !seen.contains(pose.ns) {
        seen.insert(pose.ns)
        let qb = simd_normalize(pose.q)
        out.ns.append(pose.ns); out.p.append(pose.p); out.q.append(simd_normalize(qb * cameraInBody))
        let t = pose.ns * 1e-9
        while j + 1 < imuT.count && imuT[j + 1] <= t { j += 1 }
        forceSum += qb.act(force * V3(ax[j], ay[j], az[j]))
    }
    if simd_length(forceSum) > 0 { out.up = simd_normalize(forceSum) }
    // Map points come in the same frame, that of the device at the first keyframe.
    for i in 0..<got { out.points.append(V3(Double(xyz[3 * i]), Double(xyz[3 * i + 1]), Double(xyz[3 * i + 2]))) }
    for k in 1..<max(1, out.p.count) { out.pathLength += simd_length(out.p[k] - out.p[k - 1]) }
    // A map kept young can have a wrong scale or run off on the motion sensors alone. Such a
    // path shows speeds nobody walks at; the highest over half a second is handed on.
    var a = 0
    for b in 0..<out.p.count {
        while a < b && out.ns[b] - out.ns[a] > 0.5e9 { a += 1 }
        let span = (out.ns[b] - out.ns[max(a - 1, 0)]) * 1e-9
        if a > 0 && span >= 0.4 && span <= 1.0 { out.fastest = max(out.fastest, simd_length(out.p[b] - out.p[a - 1]) / span) }
    }
    _ = progress?(1)
    return out
    #else
    throw RecordingPassError.missing("ORB-SLAM3 (this app was built without it)")
    #endif
}
