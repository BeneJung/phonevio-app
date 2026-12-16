//
//  RecordingReader.swift
//  PhoneVIO odometry on the phone
//
//  Reads a finished recording for Our VIO's pass (OurVIO/RecordingPass.swift): the stored
//  video, decoded with AVAssetReader, the frame times and intrinsics (odometry.csv), the IMU
//  (imu.csv) and what was kept from before the recording (preroll/000, 001, ...;
//  PrerollRecorder.swift): the live odometry started when the screen opened, and the pass must
//  not have less to work from. Its result starts with the recording all the same. The pictures
//  go to Our VIO's `TrackingLane`, the rest of the pass is its `finishRecordingPass`.
//
//  It reads what the offline pipeline on the Mac reads (rgb.mp4, odometry.csv for the frame
//  times and intrinsics, imu.csv), so the two can be compared on one recording. Foundation,
//  simd and AVFoundation only, with OurVIO/: the same file is compiled into the command
//  line check in scripts/final_check.
//

import Foundation
import AVFoundation
import CoreVideo
import simd

/// How long one computation after a recording took, stage by stage, and the state of the
/// phone: stored beside the result as <prefix>timing.json, shown on the recording's page
/// under "Camera and computation", gathered on the Mac by scripts/profiling/timing_table.py.
struct PassTiming {
    struct Stage {
        var name: String
        var seconds: Double
        var frames: Int?           // frames the stage worked on, for the time per frame
    }
    var engine: String
    var started = Date()
    var stages: [Stage] = []
    var total = 0.0                // s, from start to end of the whole computation
    var frames = 0                 // frames in the result
    var runs = 1                   // complete runs computed (ARKit as reference, two rates)
    var thermalStart = PassTiming.thermal()
    var thermalEnd = ""
    var lowPower = ProcessInfo.processInfo.isLowPowerModeEnabled
    var device = PassTiming.model()
    var system = ProcessInfo.processInfo.operatingSystemVersionString
    var cores = ProcessInfo.processInfo.activeProcessorCount
    var tracker: String?           // our own method: which way the points were followed (processor, vImage, GPU)
    // What was computed while recording ("Compute during the recording"; `DuringRecordingTracker`):
    // the input, the backlog at the stop, from the stop to the result, the recorder's state. nil: off.
    var during: [String: Any]?
    // "Points followed on the GPU": times and s its work waited for the app to be in the foreground
    // again (iOS refuses the GPU in the background; `ForegroundGate`). nil: it never waited.
    var gpuWaited: (times: Int, seconds: Double)?

    init(engine: String) { self.engine = engine }

    mutating func add(_ name: String, _ seconds: Double, frames: Int? = nil) {
        stages.append(Stage(name: name, seconds: seconds, frames: frames))
    }

    /// The end: total time and the phone's state now.
    mutating func finish() {
        total = Date().timeIntervalSince(started)
        thermalEnd = PassTiming.thermal()
        lowPower = lowPower || ProcessInfo.processInfo.isLowPowerModeEnabled
    }

    static func thermal() -> String {
        switch ProcessInfo.processInfo.thermalState {
        case .nominal: return "nominal"
        case .fair: return "fair"
        case .serious: return "serious"
        case .critical: return "critical"
        @unknown default: return "unknown"
        }
    }

    /// The model's identifier, as "iPhone18,1" (the Mac's on the Mac).
    static func model() -> String {
        var info = utsname()
        uname(&info)
        return withUnsafeBytes(of: &info.machine) { String(decoding: $0.prefix { $0 != 0 }, as: UTF8.self) }
    }

    var json: [String: Any] {
        ["version": 1, "engine": engine, "started": ISO8601DateFormatter().string(from: started), "total_s": total,
         "frames": frames, "runs": runs, "thermal_start": thermalStart, "thermal_end": thermalEnd, "low_power_mode": lowPower,
         "device": device, "system": system, "cores": cores,
         "stages": stages.map { stage -> [String: Any] in
             var d: [String: Any] = ["name": stage.name, "seconds": stage.seconds]
             if let n = stage.frames { d["frames"] = n }
             return d
         }].merging(tracker.map { ["tracker": $0] } ?? [:]) { a, _ in a }
            .merging(during.map { ["during_recording": $0] } ?? [:]) { a, _ in a }
            .merging(gpuWaited.map { ["gpu_waited_for_foreground": ["times": $0.times, "s": $0.seconds]] } ?? [:]) { a, _ in a }
    }

    init?(json: [String: Any]?) {
        guard let j = json, let engine = j["engine"] as? String else { return nil }
        self.engine = engine
        if let d = (j["started"] as? String).flatMap({ ISO8601DateFormatter().date(from: $0) }) { started = d }
        total = (j["total_s"] as? NSNumber)?.doubleValue ?? 0
        frames = (j["frames"] as? NSNumber)?.intValue ?? 0
        runs = (j["runs"] as? NSNumber)?.intValue ?? 1
        thermalStart = j["thermal_start"] as? String ?? ""
        thermalEnd = j["thermal_end"] as? String ?? ""
        lowPower = (j["low_power_mode"] as? NSNumber)?.boolValue ?? false
        device = j["device"] as? String ?? ""
        system = j["system"] as? String ?? ""
        cores = (j["cores"] as? NSNumber)?.intValue ?? 0
        tracker = j["tracker"] as? String
        during = j["during_recording"] as? [String: Any]
        stages = (j["stages"] as? [[String: Any]] ?? []).compactMap { d in
            guard let name = d["name"] as? String, let seconds = (d["seconds"] as? NSNumber)?.doubleValue else { return nil }
            return Stage(name: name, seconds: seconds, frames: (d["frames"] as? NSNumber)?.intValue)
        }
    }

    init?(contentsOf url: URL) {
        guard let data = try? Data(contentsOf: url) else { return nil }
        self.init(json: (try? JSONSerialization.jsonObject(with: data)) as? [String: Any])
    }

    func write(to url: URL) {
        try? JSONSerialization.data(withJSONObject: json, options: [.prettyPrinted, .sortedKeys]).write(to: url)
    }

    /// One short line per stage, as the recording's page shows them: name and value.
    var lines: [(String, String)] {
        var out = stages.map { stage -> (String, String) in
            var value = String(format: stage.seconds < 10 ? "%.1f s" : "%.0f s", stage.seconds)
            if let n = stage.frames, n > 0 { value += String(format: ", %.1f ms per frame", 1000 * stage.seconds / Double(n)) }
            return (stage.name.prefix(1).uppercased() + stage.name.dropFirst(), value)
        }
        if let way = tracker { out.append(("Tracker ran on", way)) }
        if let d = during {
            let used = (d["used"] as? NSNumber)?.boolValue ?? false
            var what = (d["input"] as? String ?? "") + (used ? ", used" : ", not used: " + (d["not_used_because"] as? String ?? ""))
            if let b = d["backlog_at_stop"] as? [String: Any], let s = (b["video_s"] as? NSNumber)?.doubleValue {
                what += String(format: "; %.1f s of video left at the stop", s)
            }
            out.append(("During the recording", what))
            if let s = (d["stop_to_result_s"] as? NSNumber)?.doubleValue { out.append(("From the stop to the result", String(format: "%.1f s", s))) }
        }
        out.append(("Phone", (thermalStart == thermalEnd ? thermalStart : thermalStart + " to " + thermalEnd)
                    + (lowPower ? ", low power mode" : "") + ", \(cores) cores"))
        return out
    }
}

/// odometry.csv as the passes after the recording read it: within the recording's trim, if it
/// has one (`RecordingTrim.framesForPass`), else as stored.
func readPassFrames(_ directory: URL) -> [String: [Double]] {
    let table = readNumberTable(directory.appendingPathComponent("odometry.csv"))
    return RecordingTrim.of(directory).map { $0.framesForPass(table) } ?? table
}

/// imu.csv as the passes after the recording read it: within the recording's trim and the IMU
/// kept before it (`RecordingTrim.imuForPass`), else as stored.
func readPassImu(_ directory: URL) -> [String: [Double]] {
    let table = readNumberTable(directory.appendingPathComponent("imu.csv"))
    return RecordingTrim.of(directory).map { $0.imuForPass(table) } ?? table
}

/// A table of numbers with a header line; cells that are not numbers become nan.
func readNumberTable(_ url: URL) -> [String: [Double]] {
    guard let text = try? String(contentsOf: url, encoding: .utf8) else { return [:] }
    var names: [String] = [], columns: [[Double]] = []
    readNumberLines(text, names: &names, columns: &columns)
    return numberTable(names, columns)
}

/// The lines of `text` into the columns of a number table; the first line is the header if
/// there is none yet. One parser for whole files and for files read as they grow (`GrowingTable`).
func readNumberLines(_ text: String, names: inout [String], columns: inout [[Double]]) {
    var lines = text.split(whereSeparator: { $0 == "\n" || $0 == "\r\n" }).makeIterator()
    if names.isEmpty {
        guard let head = lines.next() else { return }
        names = head.split(separator: ",", omittingEmptySubsequences: false).map { $0.trimmingCharacters(in: .whitespaces) }
        columns = [[Double]](repeating: [], count: names.count)
    }
    while let line = lines.next() {
        let cells = line.split(separator: ",", omittingEmptySubsequences: false)
        if cells.count < names.count { continue }
        for i in 0..<names.count { columns[i].append(Double(cells[i].trimmingCharacters(in: .whitespaces)) ?? .nan) }
    }
}

func numberTable(_ names: [String], _ columns: [[Double]]) -> [String: [Double]] {
    var out: [String: [Double]] = [:]
    for (i, name) in names.enumerated() where !name.isEmpty { out[name] = columns[i] }
    return out
}

/// A table of numbers (as `readNumberTable` reads it) that is still being written: each
/// `refresh` takes the complete lines added since, the last one only once the file is done.
final class GrowingTable {
    let url: URL
    private var offset: UInt64 = 0
    private var rest = Data()              // bytes after the last complete line
    private(set) var names: [String] = []
    private(set) var columns: [[Double]] = []
    var rows: Int { columns.first?.count ?? 0 }
    var table: [String: [Double]] { numberTable(names, columns) }

    init(_ url: URL) { self.url = url }

    /// Reads what was added; `done`: the file is closed, so a last line without its end counts too.
    func refresh(done: Bool = false) {
        guard let handle = try? FileHandle(forReadingFrom: url) else { return }
        defer { try? handle.close() }
        handle.seek(toFileOffset: offset)
        let added = handle.readDataToEndOfFile()
        offset += UInt64(added.count)
        rest.append(added)
        let end = done ? rest.count : (rest.lastIndex(of: 0x0A).map { $0 + 1 } ?? rest.startIndex)
        guard end > rest.startIndex else { return }
        let text = String(decoding: rest[rest.startIndex..<end], as: UTF8.self)
        rest = Data(rest[end...])
        readNumberLines(text, names: &names, columns: &columns)
    }
}

/// True if AVAssetReader does not return the first frame of this video: recordings made
/// before 2 Dec 2026 (and Stray Scanner's) gave it the time -1/60 s, before the start of the
/// video, and the file's edit list begins 1/60 s into the track. At 60 frames per second the
/// first frame ends there and is left out; the k-th picture read then belongs to row k + 1 of
/// odometry.csv, not to row k (docs/OWN_VIO.md, "Every picture one frame late"). At 30 per
/// second (the pieces from before the recording) the first frame reaches past the start and
/// AVAssetReader returns it (checked: as many pictures as rows), so nothing is left out.
/// ffmpeg and OpenCV leave it out in both cases; the Python reader has its own test.
func firstVideoFrameLost(_ track: AVAssetTrack) -> Bool {
    guard let first = track.segments.first else { return false }
    let start = first.timeMapping.source.start.seconds, frame = track.minFrameDuration.seconds
    return start.isFinite && frame.isFinite && frame > 0 && start > frame - 1e-4
}

extension RecordingPart {
    /// The part without the row of a first frame that cannot be read, so that the k-th
    /// picture and the k-th row belong together.
    func pairedWithPictures(_ track: AVAssetTrack) -> RecordingPart {
        pairedWithPictures(firstFrameLost: firstVideoFrameLost(track))
    }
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

/// `progress` gets the share done (0 to 1) and returns false to stop. `stage`, if given, gets a
/// line on a long step while it runs (the whole fit's rounds) and nil when it is over.
func runRecordingPass(directory: URL, config cfg: RecordingPassConfig = RecordingPassConfig(),
                      progress: ((Double) -> Bool)? = nil, stage: ((String?) -> Void)? = nil) throws -> RecordingPassResult {
    let lane = try trackRecording(directory: directory, configs: [cfg], progress: progress)[0]
    return try finishRecordingPass(directory: directory, lane: lane, config: cfg, progress: progress, stage: stage)
}

// MARK: - Our VIO's pass on a recording's files

extension PassContext {
    /// What a pass with `cfg` reads of the recording in `directory` besides the pictures and the
    /// IMU: the LiDAR's depth pictures if the LiDAR term is asked for (none for a recording made
    /// with the camera alone, which has no confidence pictures: the reason goes into the log), and
    /// ARKit's path if the whole fit is to start from it (`arkit`: false for a lane made while
    /// recording, whose odometry.csv is not complete yet; the pass reads it at the end).
    init(directory: URL, config cfg: RecordingPassConfig, arkit: Bool = true) {
        let lacks = cfg.wholeFitDepth && LidarDepth.lacksConfidence(directory)
        let wantsArkit = arkit && cfg.wholeFitArkit
        self.init(depth: cfg.wholeFit && cfg.wholeFitDepth && !lacks ? LidarDepth(directory: directory) : nil,
                  depthMissingReason: lacks ? LidarDepth.needsConfidence : nil,
                  arkitPath: wantsArkit ? readArkitPath(directory) : nil,
                  hasArkitPath: wantsArkit && RecordingCapture(directory: directory).hasArkitPath)
    }
}

extension TrackingLane {
    /// A lane for the recording in `directory` (its depth pictures, `PassContext`).
    convenience init(config cfg: RecordingPassConfig, kept: [(t: Double, a: V3, w: V3)], directory: URL,
                     fx: Double, fy: Double, cx: Double, cy: Double) {
        self.init(config: cfg, kept: kept, context: PassContext(directory: directory, config: cfg, arkit: false),
                  fx: fx, fy: fy, cx: cx, cy: cy)
    }

    /// A part begins, its video as AVAssetReader reads it: its height, and whether its first
    /// picture is lost (`firstVideoFrameLost`).
    func begin(_ part: RecordingPart, track: AVAssetTrack, cameraRows: Double) {
        begin(part, videoRows: Double(abs(track.naturalSize.height)), firstFrameLost: firstVideoFrameLost(track), cameraRows: cameraRows)
    }
}

/// The rest of a pass after the tracking (Our VIO's `finishRecordingPass`), with what it reads
/// of the recording in `directory` (`PassContext`), read now.
func finishRecordingPass(directory: URL, lane: TrackingLane, config cfg: RecordingPassConfig,
                         progress: ((Double) -> Bool)? = nil, stage: ((String?) -> Void)? = nil) throws -> RecordingPassResult {
    try finishRecordingPass(context: PassContext(directory: directory, config: cfg), lane: lane, config: cfg,
                            progress: progress, stage: stage)
}

/// The tracking part of a pass for several configs, from one reading of the video: configs
/// that track alike (`trackingKey`) share a lane, and the lanes that take a frame work on it
/// at the same time. Each lane keeps exactly what a pass with its config alone keeps. One lane
/// per config comes back, in order. `progress` as for `runRecordingPass` (0 to 0.9).
/// `prepared`: lanes tracked already (while recording, `DuringRecordingTracker`); a config with
/// one's key takes it as it is, and the video is read only for the others.
func trackRecording(directory: URL, configs: [RecordingPassConfig], prepared: [TrackingLane] = [],
                    progress: ((Double) -> Bool)? = nil) throws -> [TrackingLane] {
    let wait = configs.map { $0.waitForVideo }.max() ?? 0
    // Frame times and intrinsics, within the recording's trim (`readPassFrames`).
    let frames = readPassFrames(directory)
    guard let frameT = frames["timestamp"], frameT.count >= 10 else { throw RecordingPassError.missing("odometry.csv") }
    func middle(_ name: String) -> Double? { frames[name].map { median($0.filter { $0.isFinite }) } }
    guard let fx = middle("fx"), let fy = middle("fy"), let cx = middle("cx"), let cy = middle("cy"), fx.isFinite else {
        throw RecordingPassError.missing("the intrinsics in odometry.csv")
    }

    // The video of the recording; waited for while it is still being closed (or its pieces joined).
    var asset = AVURLAsset(url: directory.appendingPathComponent("rgb.mp4"))
    let patience = Date().addingTimeInterval(wait)
    while asset.tracks(withMediaType: .video).isEmpty && (Date() < patience || (wait > 0 && VideoEncoder.piecesBeingWritten(directory)))
            && !VideoEncoder.isLeftInPieces(directory) {
        Thread.sleep(forTimeInterval: 0.25)
        asset = AVURLAsset(url: directory.appendingPathComponent("rgb.mp4"))
    }
    // A video left in pieces (VideoEncoder.swift): its pieces are read in its place.
    let pieces = asset.tracks(withMediaType: .video).isEmpty && VideoEncoder.isLeftInPieces(directory) ? VideoEncoder.readablePieces(in: directory) : []
    guard let mainTrack = asset.tracks(withMediaType: .video).first ?? pieces.first?.track else { throw RecordingPassError.video("no video track") }
    let cameraRows = Double(abs(mainTrack.naturalSize.height))
    // A lane tracked while recording paired every picture with its own row; it cannot stand
    // for a video whose first picture is lost (a recorder before 2 Dec 2026).
    let ready = firstVideoFrameLost(mainTrack) ? [] : prepared

    // What was kept from before the recording: pieces like small recordings, oldest first.
    // Their videos are smaller than the camera image; their intrinsics are the camera's.
    var parts = configs.contains(where: { $0.usePreroll }) ? prerollParts(of: directory, before: frameT[0], wait: wait) : []
    let prerollImu = parts.map { $0.imu }
    parts.append(RecordingPart(video: directory.appendingPathComponent("rgb.mp4"), frames: frames, frameT: frameT,
                               imu: [:], recording: true))

    // IMU of the pieces and of the recording in one sequence of strictly increasing times.
    let recordingImu = readPassImu(directory)
    guard let recordingImuT = recordingImu["timestamp"], recordingImuT.count >= 10 else { throw RecordingPassError.missing("imu.csv") }
    var lanes: [TrackingLane] = [], keys: [String] = [], laneOf: [Int] = []
    var toTrack: [TrackingLane] = []
    for cfg in configs {
        let key = cfg.trackingKey
        if let k = keys.firstIndex(of: key) { laneOf.append(k); continue }
        keys.append(key)
        laneOf.append(lanes.count)
        if let done = ready.first(where: { $0.cfg.trackingKey == key }) { lanes.append(done); continue }
        let kept = mergedImu((cfg.usePreroll ? prerollImu : []) + [recordingImu])
        guard kept.count >= 10 else { throw RecordingPassError.missing("imu.csv") }
        lanes.append(TrackingLane(config: cfg, kept: kept, directory: directory, fx: fx, fy: fy, cx: cx, cy: cy))
        lanes[lanes.count - 1].tracker.parallel = true   // the same tracks, sooner (`LiveTracker.parallel`)
        toTrack.append(lanes[lanes.count - 1])
    }

    // One reading of the video per size asked of the decoder (`scaledDecode`); the lanes that
    // read the frames at full size share one.
    var groups: [[TrackingLane]] = []
    var sizes: [Int] = []
    for lane in toTrack {
        let size = lane.cfg.scaledDecode ? lane.cfg.tracker.workingHeight : 0
        if let g = sizes.firstIndex(of: size) { groups[g].append(lane) } else { sizes.append(size); groups.append([lane]) }
    }
    let totalFrames = Double(parts.reduce(0) { $0 + $1.frameT.count })
    let tic = Date()
    let times = TrackingTimes()
    var firstFrameLost = false
    for (g, group) in groups.enumerated() {
    var framesBefore = 0
    for part in parts {
    let members = group.filter { part.recording || $0.cfg.usePreroll }
    if members.isEmpty { continue }
    if part.recording { for lane in members { lane.firstRecorded = lane.t.count } }
    let partAsset = part.recording ? asset : AVURLAsset(url: part.video)
    guard let track = partAsset.tracks(withMediaType: .video).first ?? (part.recording ? pieces.first?.track : nil) else {
        if part.recording { throw RecordingPassError.video("no video track") }
        continue
    }
    if part.recording { firstFrameLost = firstVideoFrameLost(track) }
    for lane in members { lane.begin(part, track: track, cameraRows: cameraRows) }
    if part.recording && !pieces.isEmpty {
        // Piece by piece, each picture with its row; one that cannot be read is left out.
        for p in pieces {
            _ = try trackPart(asset: p.asset, track: p.track, lanes: members, size: sizes[g], recording: false,
                              firstIndex: p.piece.firstFrame, times: times) { index in
                guard let report = progress else { return true }
                return report(0.9 * (Double(g) + Double(framesBefore + p.piece.firstFrame + index) / max(totalFrames, 1)) / Double(groups.count))
            }
        }
        framesBefore += part.frameT.count
        continue
    }
    let read = try trackPart(asset: partAsset, track: track, lanes: members, size: sizes[g], recording: part.recording, times: times) { index in
        guard let report = progress else { return true }
        return report(0.9 * (Double(g) + Double(framesBefore + index) / max(totalFrames, 1)) / Double(groups.count))
    }
    if read { framesBefore += part.frameT.count }
    }
    }
    let trackSeconds = Date().timeIntervalSince(tic)
    times.wall = trackSeconds
    for lane in toTrack {
        lane.trackSeconds = trackSeconds
        lane.times = times
        lane.firstFrameLost = firstFrameLost
        if let url = lane.cfg.dumpTracks {
            try? lane.dump.write(to: url, atomically: true, encoding: .utf8)
            try? lane.dumpFrames.write(to: URL(fileURLWithPath: url.path + ".frames"), atomically: true, encoding: .utf8)
        }
    }
    return laneOf.map { lanes[$0] }
}

/// The pictures of one part (a piece from before the recording, the recording, or a piece of
/// its video) for `lanes`, which `begin` it first; picture k of the part is picture
/// `firstIndex` + k of their rows. `size`: rows asked of the decoder (0: full size). Returns
/// false if a piece from before the recording cannot be read (it is left out); a recording
/// that cannot be read throws. `report` gets the picture's index every 30 and returns false to stop.
func trackPart(asset partAsset: AVAsset, track: AVAssetTrack, lanes members: [TrackingLane], size: Int, recording: Bool,
               firstIndex: Int = 0, times: TrackingTimes, report: ((Int) -> Bool)? = nil) throws -> Bool {
    let reader: AVAssetReader
    do { reader = try AVAssetReader(asset: partAsset) } catch {
        if recording { throw RecordingPassError.video("\(error)") }
        return false
    }
    var settings: [String: Any] = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange]
    // `scaledDecode`: the decoder gives the frame already made smaller by the factor the
    // tracker would average by, instead of the CPU averaging blocks of pixels.
    var shrunk = 1
    let fullRows = Int(abs(track.naturalSize.height))
    if size > 0 {
        let rows = Int(abs(track.naturalSize.height)), columns = Int(abs(track.naturalSize.width))
        shrunk = max(1, rows / size)
        settings[kCVPixelBufferWidthKey as String] = columns / shrunk
        settings[kCVPixelBufferHeightKey as String] = rows / shrunk
    }
    let output = AVAssetReaderTrackOutput(track: track, outputSettings: settings)
    output.alwaysCopiesSampleData = false
    reader.add(output)
    guard reader.startReading() else {
        if recording { throw RecordingPassError.video("\(String(describing: reader.error))") }
        return false
    }
    var index = firstIndex
    while let sample = Markers.measure("video decode", into: &times.decode, { output.copyNextSampleBuffer() }) {
        defer { index += 1 }
        times.framesDecoded += 1
        let open = members.filter { index < $0.frameT.count }
        if open.isEmpty { break }
        let taking = open.filter { $0.chooses(index) }
        if !taking.isEmpty, let buffer = CMSampleBufferGetImageBuffer(sample) {
            CVPixelBufferLockBaseAddress(buffer, .readOnly)
            defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
            let luma = CVPixelBufferGetBaseAddressOfPlane(buffer, 0).map { UnsafePointer($0.assumingMemoryBound(to: UInt8.self)) }
            // One working image per factor and kind, shared by the lanes that ask for it.
            var images: [String: GrayImage] = [:]
            if let luma = luma {
                let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
                let lumaStride = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0)
                for lane in taking where images[lane.imageKey(height: height)] == nil {
                    images[lane.imageKey(height: height)] = Markers.measure("working image", into: &times.reduce) {
                        GrayImage(luma: luma, width: width, height: height, bytesPerRow: lumaStride,
                                  factor: max(1, height / lane.cfg.tracker.workingHeight), linear: lane.cfg.linear)
                    }
                }
            }
            let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
            // by how much the decoder did make it smaller (it may give another size than asked)
            let made = shrunk == 1 ? 1 : max(1, fullRows / max(height, 1))
            let colour = luma.map { TrackFrame.colourLookup(buffer, luma: $0) }
            func track(_ lane: TrackingLane) {
                let picture = colour.flatMap { c in images[lane.imageKey(height: height)].map {
                    TrackFrame(width: width, height: height, image: $0, shrunk: made, colour: c) } }
                Markers.measure("tracker frame", into: &lane.trackerSeconds) {
                    lane.take(index, picture: picture)
                }
            }
            if taking.count == 1 { track(taking[0]) } else { DispatchQueue.concurrentPerform(iterations: taking.count) { track(taking[$0]) } }
        }
        if let report = report, (index - firstIndex) % 30 == 0, !report(index - firstIndex) {
            reader.cancelReading()
            throw RecordingPassError.stopped
        }
    }
    if reader.status == .failed && !recording { return true }   // a damaged piece is left out
    if reader.status == .failed { throw RecordingPassError.video("\(String(describing: reader.error))") }
    return true
}
