//
//  RecordingPass.swift
//  phone2vio odometry on the phone
//
//  The careful pass over a finished recording, apart from the live preview: reads the
//  stored video and IMU back, tracks with the preview's settings on every frame the
//  odometry is meant for (the preview may have skipped some), estimates the delay between
//  camera and IMU from the recording itself, and only then runs the odometry and the fit
//  to the accelerometer.
//
//  It reads what the offline pipeline on the Mac reads (rgb.mp4, odometry.csv for the
//  frame times and intrinsics, imu.csv), so the two can be compared on one recording.
//  Before that it reads what was kept from before the recording (preroll/000, 001, ...;
//  PrerollRecorder.swift): the live odometry started when the screen opened, and this pass
//  must not have less to work from. Its result starts with the recording all the same.
//  Nothing here has to keep up with the camera.
//
//  Foundation, simd and AVFoundation only, with the tracker and the Odometry folder: the
//  same file is compiled into the command line check in scripts/final_check.
//

import Foundation
import AVFoundation
import CoreVideo
import simd

struct RecordingPassConfig {
    // The live tracker's own settings (240 rows). Until 1 Dec 2026 this pass tracked at 480
    // rows with the image values turned into light: better on bright recordings (9.1 against
    // 9.2 and 7.0 against 8.4 cm), but in dim light it broke into maps of 1-2 s and fell far
    // behind live (74f9907916: 53 against 39.6 cm, 5027634d8d: 122 against 99). With live's
    // settings the pass cannot fall behind live by its tracking (docs/OWN_VIO.md, "Full pass
    // against live: where it loses").
    var tracker = LiveTrackerConfig()
    var odometry = OdometryConfig()
    var mounting = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))  // as in LiveOdometryConfig
    var frameRate = 30.0           // frames per second used; a faster video is thinned
    var assumedDelay = 0.015       // s, used for tracking and whenever the estimate is not trusted
    var estimateDelay = true
    var delaySearch = 0.06         // s around the assumed delay
    var referenceRows = 480.0      // image height the odometry's pixel thresholds refer to
    // Image values turned into light intensities before tracking: worth it at 480 rows on
    // bright recordings, no difference at 240 rows (6.0 against 5.9 cm), harmful in dim light.
    var linear = false
    var waitForVideo = 0.0         // s to wait for a video that is still being closed
    // The focal length of each frame as ARKit reports it, instead of one value for the
    // recording: with autofocus the lens moves, and the focal length with it (2.6 % within
    // one recording of 30 Nov 2026).
    var perFrameIntrinsics = true
    var usePreroll = true          // read what was kept from before the recording, if there is any
    var everyNth = 0               // for checks: take frames by counting instead of by time
    var odometryEvery = 1          // for checks: track all frames, give the odometry every n-th
    var dumpTracks: URL? = nil     // for checks: the tracks as frame,id,x,y in working pixels
    // Loop closing (Odometry/LoopClosing.swift): places seen twice are recognised and the
    // drift between the visits is taken out of the path. Off gives the plain odometry.
    var loopClosing = false
    var loop = LoopConfig()
    var darkBelow: Float = 12      // mean brightness (0-255) under which a frame counts as too dark to see by
}

struct RecordingPassResult {
    var result: VioResult
    var points: [V3]               // the map in the frame of the result
    var colors: [SIMD3<UInt8>]     // one per point: its colour where it was first seen
    var clockOffset: Double        // add to the result's times for the IMU clock
    var pathLength: Double
    var delay: Double              // s, the one used
    var delayEstimate: CameraDelayEstimate?
    var framesUsed: Int
    var trackSeconds: Double
    var odometrySeconds: Double
    var rows: Int
    var preroll = 0.0              // s from before the recording that went in
    var loops: [LoopClosure] = []  // places recognised, if loop closing was on
    // Share of the recording's frames too dark to see by: there the tracked points sit on the
    // sensor's own pattern and the path comes out too short (docs/OWN_VIO.md, "Fixing the three").
    var darkShare = 0.0
}

enum RecordingPassError: Error, CustomStringConvertible {
    case missing(String)
    case video(String)
    case tooShort
    case stopped
    case noMap

    var description: String {
        switch self {
        case .missing(let name): return "\(name) is missing or empty"
        case .video(let why): return "the video cannot be read: \(why)"
        case .tooShort: return "the recording is too short"
        case .stopped: return "stopped"
        case .noMap: return "ORB-SLAM3 never built a map from this recording (it needs a few seconds of varied motion at the start)"
        }
    }
}

/// A table of numbers with a header line; cells that are not numbers become nan.
func readNumberTable(_ url: URL) -> [String: [Double]] {
    guard let text = try? String(contentsOf: url, encoding: .utf8) else { return [:] }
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

/// A piece of what was kept from before the recording (PrerollRecorder), or the recording itself.
struct RecordingPart {
    var video: URL
    var frames: [String: [Double]]   // its odometry.csv
    var frameT: [Double]
    var imu: [String: [Double]]      // its imu.csv (empty for the recording: read on its own)
    var recording: Bool
}

/// The pieces kept from before the recording in `directory`, oldest first: each like a small
/// recording, with a video smaller than the camera image and the camera's own intrinsics.
/// Waits up to `wait` s while they are still being moved in (preroll.partial).
func prerollParts(of directory: URL, before firstFrame: Double, wait: Double) -> [RecordingPart] {
    let fm = FileManager.default
    let preroll = directory.appendingPathComponent("preroll", isDirectory: true)
    let partial = directory.appendingPathComponent("preroll.partial").path
    let waitUntil = Date().addingTimeInterval(max(wait, 0))
    while fm.fileExists(atPath: partial) && Date() < waitUntil { Thread.sleep(forTimeInterval: 0.25) }
    var parts: [RecordingPart] = []
    let names = ((try? fm.contentsOfDirectory(atPath: preroll.path)) ?? []).filter { !$0.hasPrefix(".") }.sorted()
    for name in names {
        let piece = preroll.appendingPathComponent(name, isDirectory: true)
        let table = readNumberTable(piece.appendingPathComponent("odometry.csv"))
        guard let times = table["timestamp"], !times.isEmpty, times[0] < firstFrame,
              fm.fileExists(atPath: piece.appendingPathComponent("rgb.mp4").path) else { continue }
        parts.append(RecordingPart(video: piece.appendingPathComponent("rgb.mp4"), frames: table, frameT: times,
                                   imu: readNumberTable(piece.appendingPathComponent("imu.csv")), recording: false))
    }
    return parts
}

/// The IMU of several imu.csv tables in one sequence of strictly increasing times, as
/// stored: accelerometer in g (Core Motion's sign), gyro in rad/s, device axes.
func mergedImu(_ tables: [[String: [Double]]]) -> [(t: Double, a: V3, w: V3)] {
    var samples: [(t: Double, a: V3, w: V3)] = []
    for table in tables {
        guard let tt = table["timestamp"], let ax = table["a_x"], let ay = table["a_y"], let az = table["a_z"],
              let gx = table["alpha_x"], let gy = table["alpha_y"], let gz = table["alpha_z"] else { continue }
        for i in 0..<tt.count where tt[i].isFinite {
            samples.append((tt[i], V3(ax[i], ay[i], az[i]), V3(gx[i], gy[i], gz[i])))
        }
    }
    samples.sort { $0.t < $1.t }
    var kept: [(t: Double, a: V3, w: V3)] = []
    for sample in samples where kept.isEmpty || sample.t > kept[kept.count - 1].t { kept.append(sample) }
    return kept
}

/// `progress` gets the share done (0 to 1) and returns false to stop.
func runRecordingPass(directory: URL, config cfg: RecordingPassConfig = RecordingPassConfig(),
                      progress: ((Double) -> Bool)? = nil) throws -> RecordingPassResult {
    // Frame times and intrinsics.
    let frames = readNumberTable(directory.appendingPathComponent("odometry.csv"))
    guard let frameT = frames["timestamp"], frameT.count >= 10 else { throw RecordingPassError.missing("odometry.csv") }
    func middle(_ name: String) -> Double? { frames[name].map { median($0.filter { $0.isFinite }) } }
    guard let fx = middle("fx"), let fy = middle("fy"), let cx = middle("cx"), let cy = middle("cy"), fx.isFinite else {
        throw RecordingPassError.missing("the intrinsics in odometry.csv")
    }

    // The video of the recording; waited for while it is still being closed.
    var asset = AVURLAsset(url: directory.appendingPathComponent("rgb.mp4"))
    let patience = Date().addingTimeInterval(cfg.waitForVideo)
    while asset.tracks(withMediaType: .video).isEmpty && Date() < patience {
        Thread.sleep(forTimeInterval: 0.25)
        asset = AVURLAsset(url: directory.appendingPathComponent("rgb.mp4"))
    }
    guard let mainTrack = asset.tracks(withMediaType: .video).first else { throw RecordingPassError.video("no video track") }
    let cameraRows = Double(abs(mainTrack.naturalSize.height))

    // What was kept from before the recording: pieces like small recordings, oldest first.
    // Their videos are smaller than the camera image; their intrinsics are the camera's.
    var parts = cfg.usePreroll ? prerollParts(of: directory, before: frameT[0], wait: cfg.waitForVideo) : []
    var imuTables = parts.map { $0.imu }
    parts.append(RecordingPart(video: directory.appendingPathComponent("rgb.mp4"), frames: frames, frameT: frameT,
                               imu: [:], recording: true))

    // IMU in the camera frame: rotation rate, and specific force in m/s^2 (the app stores
    // Core Motion's value, which is minus the specific force in g). That of the pieces and
    // of the recording in one sequence of strictly increasing times.
    let recordingImu = readNumberTable(directory.appendingPathComponent("imu.csv"))
    guard let recordingImuT = recordingImu["timestamp"], recordingImuT.count >= 10 else { throw RecordingPassError.missing("imu.csv") }
    imuTables.append(recordingImu)
    let kept = mergedImu(imuTables)
    guard kept.count >= 10 else { throw RecordingPassError.missing("imu.csv") }
    let imuT = kept.map { $0.t }
    let toCamera = cfg.mounting.transpose
    let force = -9.80665
    let gyro = kept.map { toCamera * $0.w }
    let accel = kept.map { toCamera * (force * $0.a) }

    // Frames are chosen by their time, not by counting: a recording that lost frames has
    // some 17 ms and some 50 ms apart, and every second one is then no even 30 per second.
    // On a recording without losses this takes the same frames as every second one. The
    // choice runs on across the pieces into the recording.
    let spacing = 0.8 / cfg.frameRate
    var lastChosen = -Double.infinity

    let tracker = LiveTracker(config: { var c = cfg.tracker; c.cameraDelay = cfg.assumedDelay; return c }())
    var nextGyro = 0
    var t: [Double] = [], ids: [[Int32]] = [], rays: [[SIMD3<Float>]] = []
    var focal = 0.0, rows = 0
    var colour: [Int: SIMD3<UInt8>] = [:]  // per track, from the frame it was first seen in
    var places: [PlaceRecord] = []         // for loop closing
    var recorded = 0, dark = 0             // frames of the recording, and those too dark
    var lastPlace = -Double.infinity
    var dump = "frame,id,x,y\n"
    var dumpFrames = "frame,timestamp,fx,fy,cx,cy\n"   // beside the tracks: <file>.frames
    var firstRecorded = 0                  // the recording's first frame among those used
    let totalFrames = Double(parts.reduce(0) { $0 + $1.frameT.count })
    var framesBefore = 0
    let tic = Date()
    for part in parts {
    if part.recording { firstRecorded = t.count }
    let frameT = part.frameT, frames = part.frames
    let partAsset = part.recording ? asset : AVURLAsset(url: part.video)
    guard let track = partAsset.tracks(withMediaType: .video).first else {
        if part.recording { throw RecordingPassError.video("no video track") }
        continue
    }
    // Intrinsics of the camera image, to the pixels of this video.
    let partRows = Double(abs(track.naturalSize.height))
    let toVideo = part.recording || cameraRows <= 0 || partRows <= 0 ? 1.0 : partRows / cameraRows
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
    defer { framesBefore += frameT.count }
    var index = 0
    while let sample = output.copyNextSampleBuffer() {
        defer { index += 1 }
        if index >= frameT.count { break }
        if cfg.everyNth > 0 {
            if index % cfg.everyNth != 0 { continue }   // for checks: as before 30 Nov 2026
        } else {
            if frameT[index] - lastChosen < spacing { continue }
            lastChosen = frameT[index]
        }
        // Only frames with IMU samples on both sides (the recording's IMU starts a little
        // after its first frame).
        let onImuClock = frameT[index] + cfg.assumedDelay
        if onImuClock < imuT[0] + 0.005 + cfg.delaySearch || onImuClock > imuT[imuT.count - 1] - 0.005 - cfg.delaySearch { continue }
        guard let buffer = CMSampleBufferGetImageBuffer(sample) else { continue }
        // The gyro up to a little past the frame, as the tracker has it while recording.
        while nextGyro < imuT.count && imuT[nextGyro] <= frameT[index] + 0.2 {
            let w = kept[nextGyro].w
            tracker.addGyro(timestamp: imuT[nextGyro], x: w.x, y: w.y, z: w.z)
            nextGyro += 1
        }
        CVPixelBufferLockBaseAddress(buffer, .readOnly)
        guard let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) else {
            CVPixelBufferUnlockBaseAddress(buffer, .readOnly)
            continue
        }
        let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
        let factor = max(1, height / cfg.tracker.workingHeight)
        let luma = base.assumingMemoryBound(to: UInt8.self)
        let lumaStride = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0)
        let image = GrayImage(luma: luma, width: width, height: height, bytesPerRow: lumaStride, factor: factor,
                              linear: cfg.linear)
        defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
        if let url = cfg.dumpTracks, t.count == 0 || t.count == 300 {
            var pgm = Data("P5 \(image.width) \(image.height) 255\n".utf8)
            pgm.append(contentsOf: image.data.map { UInt8(max(0, min(255, $0.rounded()))) })
            try? pgm.write(to: url.appendingPathExtension("frame\(t.count).pgm"))
        }
        // A block of `factor` pixels became one: the centre of working pixel x is at
        // (x + 0.5) * factor - 0.5 of the frame, and the principal point moves alike.
        let s = Float(1) / Float(factor)
        let half = 0.5 * (1 - s)
        var kfx = fx, kfy = fy, kcx = cx, kcy = cy
        if cfg.perFrameIntrinsics, let a = frames["fx"], let b = frames["fy"], let c = frames["cx"], let d = frames["cy"],
           index < a.count, index < b.count, index < c.count, index < d.count,
           a[index].isFinite, b[index].isFinite, c[index].isFinite, d[index].isFinite, a[index] > 0 {
            kfx = a[index]; kfy = b[index]; kcx = c[index]; kcy = d[index]
        }
        if toVideo != 1 {
            kfx *= toVideo; kfy *= toVideo
            kcx = (kcx + 0.5) * toVideo - 0.5; kcy = (kcy + 0.5) * toVideo - 0.5
        }
        let wfx = Float(kfx) * s, wfy = Float(kfy) * s, wcx = Float(kcx) * s - half, wcy = Float(kcy) * s - half
        let seen = tracker.process(image: image, timestamp: frameT[index], fx: wfx, fy: wfy, cx: wcx, cy: wcy)
        if part.recording { recorded += 1; if seen.brightness < cfg.darkBelow { dark += 1 } }
        let tracks = tracker.tracks
        // The colour of every new track, from the frame's colour planes (full range, BT.709).
        if CVPixelBufferGetPlaneCount(buffer) >= 2, let chromaBase = CVPixelBufferGetBaseAddressOfPlane(buffer, 1) {
            let chroma = chromaBase.assumingMemoryBound(to: UInt8.self)
            let chromaStride = CVPixelBufferGetBytesPerRowOfPlane(buffer, 1)
            let cw = CVPixelBufferGetWidthOfPlane(buffer, 1), ch = CVPixelBufferGetHeightOfPlane(buffer, 1)
            for p in tracks where colour[p.id] == nil {
                let px = min(max(Int(((p.x + 0.5) * Float(factor)).rounded(.down)), 0), width - 1)
                let py = min(max(Int(((p.y + 0.5) * Float(factor)).rounded(.down)), 0), height - 1)
                let y = Float(luma[py * lumaStride + px])
                let c = chroma + min(py / 2, ch - 1) * chromaStride + 2 * min(px / 2, cw - 1)
                let cb = Float(c[0]) - 128, cr = Float(c[1]) - 128
                func byte(_ v: Float) -> UInt8 { UInt8(max(0, min(255, v.rounded()))) }
                colour[p.id] = SIMD3<UInt8>(byte(y + 1.5748 * cr), byte(y - 0.1873 * cb - 0.4681 * cr), byte(y + 1.8556 * cb))
            }
        }
        if cfg.dumpTracks != nil {
            for p in tracks { dump += String(format: "%d,%d,%.3f,%.3f\n", t.count, p.id, p.x, p.y) }
            dumpFrames += String(format: "%d,%.6f,%.4f,%.4f,%.4f,%.4f\n", t.count, frameT[index], wfx, wfy, wcx, wcy)
        }
        let frameRays = tracks.map { p -> SIMD3<Float> in
            let ray = SIMD3<Float>((p.x - wcx) / wfx, (p.y - wcy) / wfy, 1)
            return simd_normalize(ray)
        }
        if cfg.loopClosing && frameT[index] - lastPlace >= cfg.loop.every {
            lastPlace = frameT[index]
            let desc = Brief.describe(image, tracks.map { ($0.x, $0.y) })
            let has = desc.indices.filter { desc[$0] != nil }
            let corners = Brief.corners(image, count: cfg.loop.corners, minDistance: cfg.loop.cornerDistance)
            let cornerDesc = Brief.describe(image, corners)
            let hasCorner = cornerDesc.indices.filter { cornerDesc[$0] != nil }
            places.append(PlaceRecord(frame: t.count, ids: has.map { Int32(truncatingIfNeeded: tracks[$0].id) },
                                      rays: has.map { frameRays[$0] }, desc: has.map { desc[$0]! },
                                      cornerRays: hasCorner.map { simd_normalize(SIMD3<Float>((corners[$0].x - wcx) / wfx, (corners[$0].y - wcy) / wfy, 1)) },
                                      cornerDesc: hasCorner.map { cornerDesc[$0]! }))
        }
        t.append(frameT[index])
        ids.append(tracks.map { Int32(truncatingIfNeeded: $0.id) })
        rays.append(frameRays)
        rows = image.height
        focal = Double((wfx * wfy).squareRoot()) * cfg.referenceRows / Double(max(rows, 1))
        if let report = progress, t.count % 15 == 0, !report(0.9 * Double(framesBefore + index) / max(totalFrames, 1)) {
            reader.cancelReading()
            throw RecordingPassError.stopped
        }
    }
    if reader.status == .failed && !part.recording { continue }   // a damaged piece is left out
    if reader.status == .failed { throw RecordingPassError.video("\(String(describing: reader.error))") }
    }
    let trackSeconds = Date().timeIntervalSince(tic)
    if let url = cfg.dumpTracks {
        try? dump.write(to: url, atomically: true, encoding: .utf8)
        try? dumpFrames.write(to: URL(fileURLWithPath: url.path + ".frames"), atomically: true, encoding: .utf8)
    }
    guard t.count - firstRecorded >= 10 else { throw RecordingPassError.tooShort }

    if cfg.odometryEvery > 1 {
        let keep = (0..<t.count).filter { $0 % cfg.odometryEvery == 0 || $0 == firstRecorded }
        firstRecorded = keep.firstIndex(of: firstRecorded) ?? 0
        t = keep.map { t[$0] }; ids = keep.map { ids[$0] }; rays = keep.map { rays[$0] }
        let number = Dictionary(uniqueKeysWithValues: keep.enumerated().map { ($1, $0) })
        places = places.compactMap { r in number[r.frame].map { var o = r; o.frame = $0; return o } }
    }

    // The delay, from the same tracks.
    var delay = cfg.assumedDelay
    var estimate: CameraDelayEstimate?
    if cfg.estimateDelay {
        estimate = estimateCameraDelay(t: t, ids: ids, rays: rays, imuT: imuT, gyro: gyro, start: cfg.assumedDelay,
                                       search: cfg.delaySearch)
        if let e = estimate, e.trusted { delay = e.delay }
    }

    // The odometry on the IMU clock, times counted from the first frame.
    let tic2 = Date()
    let t0 = t[0] + delay
    let odometry = Odometry(config: cfg.odometry, focal: focal)
    let imuRel = imuT.map { $0 - t0 }
    for i in 0..<imuT.count { odometry.addGyro(t: imuRel[i], rate: gyro[i]) }
    for k in 0..<t.count {
        odometry.add(t: t[k] + delay - t0, ids: ids[k].map { Int($0) }, rays: rays[k].map { V3($0) })
        ids[k] = []; rays[k] = []
        if let report = progress, k % 200 == 0, !report(0.9 + 0.08 * Double(k) / Double(t.count)) { throw RecordingPassError.stopped }
    }
    var whole = metres(odometry.result(), inertial: false, imuT: imuRel, gyro: gyro, accel: accel)
    let pointIDs = odometry.mapIDs
    let placed = odometry.mapPoints(pointIDs)
    var points = metricPoints(placed, odometry: whole.odometry.p, metric: whole.p,
                              scale: filledScale(whole.scale, count: whole.t.count, fallback: 1))
    var loops: [LoopClosure] = []
    if cfg.loopClosing && whole.metresFrom == "alignment" {
        let point = Dictionary(uniqueKeysWithValues: zip(pointIDs, placed.map { $0.X }))
        let closed = closeLoops(records: places, t: whole.t, R: whole.R, p: whole.p, valid: whole.valid,
                                fromVision: whole.fromVision, point: point, odometry: whole.odometry.p,
                                scale: filledScale(whole.scale, count: whole.t.count, fallback: 1), focal: focal, config: cfg.loop,
                                seed: cfg.odometry.seed)
        whole.odometry.log += closed.log
        if !closed.loops.isEmpty {
            for k in 0..<whole.p.count { whole.p[k] += closed.shift[k] }
            for i in 0..<points.count { points[i] += closed.shift[min(max(placed[i].born, 0), closed.shift.count - 1)] }
            loops = closed.loops.map { var l = $0; l.a -= firstRecorded; l.b -= firstRecorded; return l }
        }
    }
    let colors = pointIDs.map { colour[$0] ?? SIMD3<UInt8>(255, 255, 255) }
    // The result starts with the recording; what came before went into the map and the scale.
    let res = whole.frames(from: firstRecorded)
    _ = progress?(1)
    return RecordingPassResult(result: res, points: points, colors: colors, clockOffset: t0, pathLength: pathLength(res),
                               delay: delay, delayEstimate: estimate, framesUsed: res.t.count, trackSeconds: trackSeconds,
                               odometrySeconds: Date().timeIntervalSince(tic2), rows: rows,
                               preroll: firstRecorded > 0 ? t[firstRecorded] - t[0] : 0, loops: loops,
                               darkShare: Double(dark) / Double(max(recorded, 1)))
}
