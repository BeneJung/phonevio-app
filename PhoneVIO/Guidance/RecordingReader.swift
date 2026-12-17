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

/// The IMU of imu.csv in one sequence of strictly increasing times, as stored: accelerometer in g (Core Motion's sign), gyro in rad/s, device axes.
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
func runRecordingPass(directory: URL, config cfg: RecordingPassConfig = RecordingPassConfig(),
                      progress: ((Double) -> Bool)? = nil, stage: ((String?) -> Void)? = nil) throws -> RecordingPassResult {
    let lane = try trackRecording(directory: directory, config: cfg, progress: progress)
    return try finishRecordingPass(lane: lane, config: cfg, progress: progress, stage: stage)
}

/// The tracking part of a pass: every picture of the video the lane chooses, tracked.
/// `progress` as for `runRecordingPass` (0 to 0.9).
func trackRecording(directory: URL, config cfg: RecordingPassConfig, progress: ((Double) -> Bool)? = nil) throws -> TrackingLane {
    // Frame times and intrinsics, within the recording's trim (`readPassFrames`).
    let frames = readPassFrames(directory)
    guard let frameT = frames["timestamp"], frameT.count >= 10 else { throw RecordingPassError.missing("odometry.csv") }
    func middle(_ name: String) -> Double? { frames[name].map { median($0.filter { $0.isFinite }) } }
    guard let fx = middle("fx"), let fy = middle("fy"), let cx = middle("cx"), let cy = middle("cy"), fx.isFinite else {
        throw RecordingPassError.missing("the intrinsics in odometry.csv")
    }
    let imu = mergedImu([readPassImu(directory)])
    guard imu.count >= 10 else { throw RecordingPassError.missing("imu.csv") }

    // The video of the recording; waited for while it is still being closed (right after a recording).
    let url = directory.appendingPathComponent("rgb.mp4")
    var asset = AVURLAsset(url: url)
    let patience = Date().addingTimeInterval(cfg.waitForVideo)
    while asset.tracks(withMediaType: .video).isEmpty && Date() < patience {
        Thread.sleep(forTimeInterval: 0.25)
        asset = AVURLAsset(url: url)
    }
    guard let track = asset.tracks(withMediaType: .video).first else { throw RecordingPassError.video("no video track") }

    let lane = TrackingLane(config: cfg, kept: imu, frames: frames, firstFrameLost: firstVideoFrameLost(track),
                            fx: fx, fy: fy, cx: cx, cy: cy)
    lane.tracker.parallel = true   // the same tracks, sooner (`LiveTracker.parallel`)
    let reader: AVAssetReader
    do { reader = try AVAssetReader(asset: asset) } catch { throw RecordingPassError.video("\(error)") }
    let output = AVAssetReaderTrackOutput(track: track, outputSettings: [
        kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange])
    output.alwaysCopiesSampleData = false
    reader.add(output)
    guard reader.startReading() else { throw RecordingPassError.video("\(String(describing: reader.error))") }
    let tic = Date()
    var index = 0
    while let sample = output.copyNextSampleBuffer() {
        defer { index += 1 }
        if index >= lane.frameT.count { break }
        if lane.chooses(index), let buffer = CMSampleBufferGetImageBuffer(sample) {
            CVPixelBufferLockBaseAddress(buffer, .readOnly)
            defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
            var picture: TrackFrame?
            if let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) {
                let luma = UnsafePointer(base.assumingMemoryBound(to: UInt8.self))
                let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
                let image = GrayImage(luma: luma, width: width, height: height, bytesPerRow: CVPixelBufferGetBytesPerRowOfPlane(buffer, 0),
                                      factor: max(1, height / cfg.tracker.workingHeight), linear: false)
                picture = TrackFrame(width: width, height: height, image: image, colour: TrackFrame.colourLookup(buffer, luma: luma))
            }
            Markers.interval("tracker frame") { lane.take(index, picture: picture) }
        }
        if let report = progress, index % 30 == 0, !report(0.9 * Double(index) / Double(max(lane.frameT.count, 1))) {
            reader.cancelReading()
            throw RecordingPassError.stopped
        }
    }
    if reader.status == .failed { throw RecordingPassError.video("\(String(describing: reader.error))") }
    lane.trackSeconds = Date().timeIntervalSince(tic)
    return lane
}
