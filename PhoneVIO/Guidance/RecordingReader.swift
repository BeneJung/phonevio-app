//
//  RecordingReader.swift
//  PhoneVIO odometry on the phone
//
//  Reads a finished recording for Our VIO's pass (OurVIO/RecordingPass.swift): the stored video,
//  decoded with AVAssetReader, the frame times and K (odometry.csv) and the IMU (imu.csv). The
//  pictures go to Our VIO's `TrackingLane`, the rest of the pass is its `finishRecordingPass`.
//
//  It reads what the offline pipeline on the Mac reads, so the two can be compared on one
//  recording. Foundation, simd and AVFoundation only, with OurVIO/: the same file is compiled
//  into the command line check in scripts/final_check.
//

import Foundation
import AVFoundation
import CoreVideo
import simd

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
/// there is none yet.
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

/// A table (odometry.csv, imu.csv, guidance.csv) read as it grows while recording: each
/// `refresh` parses the complete lines added since, with the same parser as `readNumberTable`.
final class GrowingTable {
    let url: URL
    private var offset: UInt64 = 0
    private var rest = Data()              // bytes after the last complete line
    private(set) var names: [String] = []
    private(set) var columns: [[Double]] = []
    var rows: Int { columns.first?.count ?? 0 }
    var table: [String: [Double]] { numberTable(names, columns) }
    func column(_ name: String) -> [Double]? { names.firstIndex(of: name).map { columns[$0] } }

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
/// odometry.csv, not to row k (docs/OWN_VIO.md, "Every picture one frame late"). ffmpeg and
/// OpenCV leave it out too; the Python reader has its own test.
func firstVideoFrameLost(_ track: AVAssetTrack) -> Bool {
    guard let first = track.segments.first else { return false }
    let start = first.timeMapping.source.start.seconds, frame = track.minFrameDuration.seconds
    return start.isFinite && frame.isFinite && frame > 0 && start > frame - 1e-4
}

/// The IMU of several imu.csv tables (the pieces from before the recording and the recording) in one sequence of strictly increasing times, as stored: accelerometer in g (Core Motion's sign), gyro in rad/s, device axes.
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

/// Our VIO's pass over the recording in `directory`. `progress` gets the share done (0 to 1)
/// and returns false to stop. `stage`, if given, gets a line on a long step while it runs (the
/// whole fit's rounds) and nil when it is over.
/// `prepared`: the tracking done while recording (DuringRecording.swift), the pass's own to the
/// bit; with it the video is not read again.
func runRecordingPass(directory: URL, config cfg: RecordingPassConfig = RecordingPassConfig(), prepared: TrackingLane? = nil,
                      progress: ((Double) -> Bool)? = nil, stage: ((String?) -> Void)? = nil) throws -> RecordingPassResult {
    let lane = try prepared ?? trackRecording(directory: directory, config: cfg, progress: progress)
    attachPictureReader(lane, directory: directory)
    return try finishRecordingPass(lane: lane, config: cfg, progress: progress, stage: stage)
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

/// The pass as the app runs it after a recording, following the light (RateJoin.swift): a
/// recording dim for more than a fifth of its pictures is run at every second picture
/// (`frameRate` 15) as a whole; one with dim stretches but not dim as a whole is run twice,
/// at every picture and at every second one, and the dim stretches come from the second run.
/// `cfg.frameRate` is set here. `progress` and `stage` as for `runRecordingPass`; with two runs
/// the first reports up to 0.5 and the second from there. Returns the result and what was done.
/// `prepared`: lanes tracked while recording (DuringRecording.swift); a run takes the one made
/// with its own config (`sameTracking`) and reads the video only if there is none.
func runRecordingPassByTheLight(directory: URL, config: RecordingPassConfig, prepared: [TrackingLane] = [],
                                progress: ((Double) -> Bool)? = nil, stage: ((String?) -> Void)? = nil) throws -> (out: RecordingPassResult, note: String) {
    let table = readNumberTable(directory.appendingPathComponent("guidance.csv"))
    let share = RateJoin.dimShare(table)
    let dim = RateJoin.dimStretches(table)
    var cfg = config
    cfg.frameRate = (share ?? 0) > 0.2 ? 15 : 30
    let second = !dim.isEmpty && (share ?? 0) <= 0.2
    let out = try runRecordingPass(directory: directory, config: cfg, prepared: prepared.first { sameTracking($0.cfg, cfg) },
                                   progress: progress.map { report in { report(second ? 0.5 * $0 : $0) } }, stage: stage)
    guard second else {
        return (out, share.map { String(format: "%.0f %% of the recording dim: %@", 100 * $0, $0 > 0.2 ? "every second picture" : "every picture") }
                ?? "no brightness log: every picture")
    }
    var half = cfg
    half.frameRate = 15
    half.waitForVideo = 0
    let h = try runRecordingPass(directory: directory, config: half, prepared: prepared.first { sameTracking($0.cfg, half) },
                                 progress: progress.map { report in { report(0.5 + 0.5 * $0) } }, stage: stage)
    guard let joined = RateJoin.join(out, half: h, dim: dim) else { return (out, "dim stretches, none could be joined: every picture") }
    return (joined.out, String(format: "every picture, %.1f s of dim stretches from every second picture (%d cuts)", joined.seconds, joined.joins))
}

/// Whether a lane tracked with config `a` is what a pass with config `b` tracks: the same
/// config, but for how long the pass waits for the video.
func sameTracking(_ a: RecordingPassConfig, _ b: RecordingPassConfig) -> Bool {
    var x = a, y = b
    x.waitForVideo = 0; y.waitForVideo = 0
    return String(reflecting: x) == String(reflecting: y)
}

/// The tracking part of a pass: every picture the lane chooses, tracked; first those of the
/// pieces kept from before the recording (`usePreroll`), then those of the recording's video.
/// `progress` as for `runRecordingPass` (0 to 0.9).
func trackRecording(directory: URL, config cfg: RecordingPassConfig, progress: ((Double) -> Bool)? = nil) throws -> TrackingLane {
    // Frame times and intrinsics, within the recording's trim (`readPassFrames`).
    let frames = readPassFrames(directory)
    guard let frameT = frames["timestamp"], frameT.count >= 10 else { throw RecordingPassError.missing("odometry.csv") }
    func middle(_ name: String) -> Double? { frames[name].map { median($0.filter { $0.isFinite }) } }
    guard let fx = middle("fx"), let fy = middle("fy"), let cx = middle("cx"), let cy = middle("cy"), fx.isFinite else {
        throw RecordingPassError.missing("the intrinsics in odometry.csv")
    }

    // The video of the recording; waited for while it is still being closed (right after a recording).
    let url = directory.appendingPathComponent("rgb.mp4")
    var asset = AVURLAsset(url: url)
    // A video in pieces is waited for as long as they are joined (a long recording can take longer).
    let patience = Date().addingTimeInterval(cfg.waitForVideo)
    while asset.tracks(withMediaType: .video).isEmpty && (Date() < patience || (cfg.waitForVideo > 0 && VideoEncoder.piecesBeingWritten(directory))) {
        Thread.sleep(forTimeInterval: 0.25)
        asset = AVURLAsset(url: url)
    }
    guard let mainTrack = asset.tracks(withMediaType: .video).first else { throw RecordingPassError.video("no video track") }
    let cameraRows = Double(abs(mainTrack.naturalSize.height))

    // What was kept from before the recording: pieces like small recordings, oldest first.
    var parts = cfg.usePreroll ? prerollParts(of: directory, before: frameT[0], wait: cfg.waitForVideo) : []
    let imu = mergedImu(parts.map { $0.imu } + [readPassImu(directory)])
    guard imu.count >= 10 else { throw RecordingPassError.missing("imu.csv") }
    parts.append(RecordingPart(video: url, frames: frames, frameT: frameT, imu: [:], recording: true))

    let lane = TrackingLane(config: cfg, kept: imu, fx: fx, fy: fy, cx: cx, cy: cy)
    lane.tracker.parallel = true   // the same tracks, sooner (`LiveTracker.parallel`)
    let totalFrames = Double(parts.reduce(0) { $0 + $1.frameT.count })
    let tic = Date()
    var framesBefore = 0
    for part in parts {
        let partAsset = part.recording ? asset : AVURLAsset(url: part.video)
        guard let track = partAsset.tracks(withMediaType: .video).first else { continue }
        lane.begin(part, videoRows: Double(abs(track.naturalSize.height)), firstFrameLost: firstVideoFrameLost(track),
                   cameraRows: cameraRows)
        let read = try trackPart(asset: partAsset, track: track, lanes: [lane], recording: part.recording) { index in
            guard let report = progress else { return true }
            return report(0.9 * Double(framesBefore + index) / max(totalFrames, 1))
        }
        if read { framesBefore += part.frameT.count }
    }
    lane.trackSeconds = Date().timeIntervalSince(tic)
    return lane
}

/// Lets the pass read the local map's pictures from the videos again (`LocalMapConfig.reread`):
/// those of the parts the lane began, the recording's own video for a part begun growing.
func attachPictureReader(_ lane: TrackingLane, directory: URL) {
    guard lane.cfg.localMap.on, lane.cfg.localMap.reread, lane.pictureReader == nil else { return }
    let recording = directory.appendingPathComponent("rgb.mp4")
    let videos = lane.partVideos.map { AVURLAsset(url: $0 ?? recording) as AVAsset }
    lane.pictureReader = { refs, rows in PictureRereader(videos: videos, refs: refs, rows: rows).iterator() }
}

/// The local map's pictures read from the videos a second time (`LocalMapConfig.reread`): the
/// pictures of `refs`, in their order, made as `TrackingLane.take` made them while tracking, so
/// that the pass need not keep one per frame. A picture that cannot be read is nil.
final class PictureRereader {
    private let videos: [AVAsset], refs: [TrackingLane.PictureRef], rows: Int
    private var next = 0, part = -1, index = -1
    private var reader: AVAssetReader?, output: AVAssetReaderTrackOutput?

    init(videos: [AVAsset], refs: [TrackingLane.PictureRef], rows: Int) { self.videos = videos; self.refs = refs; self.rows = rows }

    func iterator() -> AnyIterator<LocalMapPicture?> {
        AnyIterator { [self] in
            guard next < refs.count else { return nil }
            let r = refs[next]
            next += 1
            return .some(picture(r))
        }
    }

    private func open(_ p: Int) {
        reader?.cancelReading(); reader = nil; output = nil
        part = p; index = -1
        guard p < videos.count, let track = videos[p].tracks(withMediaType: .video).first,
              let made = try? AVAssetReader(asset: videos[p]) else { return }
        let out = AVAssetReaderTrackOutput(track: track, outputSettings: [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange])
        out.alwaysCopiesSampleData = false
        made.add(out)
        guard made.startReading() else { return }
        reader = made; output = out
    }

    private func picture(_ r: TrackingLane.PictureRef) -> LocalMapPicture? {
        if r.part != part || r.index <= index { open(r.part) }
        guard let output = output else { return nil }
        while let sample = output.copyNextSampleBuffer() {
            index += 1
            guard index == r.index else { continue }
            guard let buffer = CMSampleBufferGetImageBuffer(sample) else { return nil }
            CVPixelBufferLockBaseAddress(buffer, .readOnly)
            defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
            guard let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) else { return nil }
            let luma = UnsafePointer(base.assumingMemoryBound(to: UInt8.self))
            let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
            let bytesPerRow = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0)
            // As trackPart makes it: the working image only where the local map's rows are its rows.
            let F = max(1, height / max(rows, 1))
            let image = F == r.factor
                ? GrayImage(luma: luma, width: width, height: height, bytesPerRow: bytesPerRow, factor: r.factor, linear: false)
                : GrayImage(width: 1, height: 1)
            let frame = TrackFrame(width: width, height: height, image: image, colour: { _, _ in nil },
                                   detail: { GrayImage(luma: luma, width: width, height: height, bytesPerRow: bytesPerRow, factor: $0) })
            return LocalMapPicture(frame, factor: r.factor, rows: rows, fx: r.fx, fy: r.fy, cx: r.cx, cy: r.cy)
        }
        return nil
    }
}

/// The pictures of one part (a piece from before the recording, the recording, or a piece of
/// its video while recording) for `lanes`, which `begin` it first; picture k of the part is
/// picture `firstIndex` + k of their rows. The lanes that take a picture share its working
/// image when they make it alike. Returns false if a piece from before the recording cannot be
/// read (it is left out); a recording that cannot be read throws. `report` gets the picture's
/// index in the part every 30 and returns false to stop.
func trackPart(asset: AVAsset, track: AVAssetTrack, lanes: [TrackingLane], recording: Bool, firstIndex: Int = 0,
               report: ((Int) -> Bool)? = nil) throws -> Bool {
    let reader: AVAssetReader
    do { reader = try AVAssetReader(asset: asset) } catch {
        if recording { throw RecordingPassError.video("\(error)") }
        return false
    }
    let output = AVAssetReaderTrackOutput(track: track, outputSettings: [
        kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange])
    output.alwaysCopiesSampleData = false
    reader.add(output)
    guard reader.startReading() else {
        if recording { throw RecordingPassError.video("\(String(describing: reader.error))") }
        return false
    }
    var index = firstIndex
    while let sample = output.copyNextSampleBuffer() {
        defer { index += 1 }
        let open = lanes.filter { index < $0.frameT.count }
        if open.isEmpty { break }
        let taking = open.filter { $0.chooses(index) }
        if !taking.isEmpty, let buffer = CMSampleBufferGetImageBuffer(sample) {
            CVPixelBufferLockBaseAddress(buffer, .readOnly)
            defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
            var pictures: [Int: TrackFrame] = [:]   // by the factor the working image is made with
            if let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) {
                let luma = UnsafePointer(base.assumingMemoryBound(to: UInt8.self))
                let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
                let colour = TrackFrame.colourLookup(buffer, luma: luma)
                for lane in taking {
                    let factor = max(1, height / lane.cfg.tracker.workingHeight)
                    if pictures[factor] != nil { continue }
                    let image = GrayImage(luma: luma, width: width, height: height, bytesPerRow: CVPixelBufferGetBytesPerRowOfPlane(buffer, 0),
                                          factor: factor, linear: false)
                    let bytesPerRow = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0)
                    pictures[factor] = TrackFrame(width: width, height: height, image: image, colour: colour,
                                                  detail: { GrayImage(luma: luma, width: width, height: height, bytesPerRow: bytesPerRow, factor: $0) })
                }
            }
            let height = CVPixelBufferGetHeightOfPlane(buffer, 0)
            func track(_ lane: TrackingLane) {
                let picture = pictures[max(1, height / lane.cfg.tracker.workingHeight)]
                Markers.interval("tracker frame") { lane.take(index, picture: picture) }
            }
            if taking.count == 1 { track(taking[0]) } else { DispatchQueue.concurrentPerform(iterations: taking.count) { track(taking[$0]) } }
        }
        if let report = report, (index - firstIndex) % 30 == 0, !report(index - firstIndex) {
            reader.cancelReading()
            throw RecordingPassError.stopped
        }
    }
    if reader.status == .failed {
        if recording { throw RecordingPassError.video("\(String(describing: reader.error))") }
        return false
    }
    return true
}
