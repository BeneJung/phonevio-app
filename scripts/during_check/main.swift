//
//  Checks computing during the recording (Guidance/DuringRecording.swift) on a Mac: a stored
//  recording is recorded again, as the phone records it, while the app's tracker follows it,
//  and the pass from the tracker's lanes is compared with the pass after the recording.
//
//  build:  ./build.sh [<out binary>]
//  usage:  during_check <recording folder> <new folder> [pace=1] [seed=0]
//
//  The replay writes odometry.csv, imu.csv and guidance.csv line by line in the order of their
//  time stamps, and the video through the app's VideoEncoder in pieces of 2 s (decoded from the
//  stored rgb.mp4 and coded again, so the new folder has pictures of its own). `pace` 1 at the
//  recording's own speed, 0 as fast as it goes. preroll/ is moved in after 1 s, as
//  PrerollRecorder moves it in. At the stop the files are closed, the tracker is told, and the
//  pieces are joined into rgb.mp4. Then the pass as the app runs it (two rates joined by the
//  light) from the tracker's lanes (<new folder>/during.txt) and from the video
//  (<new folder>/after.txt); the two must be the same bytes.
//
import Foundation
import AVFoundation

let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: during_check <recording folder> <new folder> [pace=1] [seed=0]"); exit(1) }
let source = URL(fileURLWithPath: args[1]), folder = URL(fileURLWithPath: args[2])
var pace = 1.0
var cfg = RecordingPassConfig()
// The app's place vocabulary, from the repository (the app has it in its bundle).
if cfg.localMap.vocabulary == nil {
    cfg.localMap.vocabulary = try? PlaceVocabulary.load(from: URL(fileURLWithPath: #filePath).deletingLastPathComponent()
        .appendingPathComponent("../../PhoneVIO/places.pvoc").standardizedFileURL)
}
for a in args.dropFirst(3) {
    let kv = a.split(separator: "=")
    switch kv[0] {
    case "pace": pace = Double(kv[1])!
    case "seed": cfg.odometry.seed = UInt64(kv[1])!
    default: print("unknown setting \(kv[0])"); exit(1)
    }
}
let fm = FileManager.default
try? fm.removeItem(at: folder)
try! fm.createDirectory(at: folder, withIntermediateDirectories: true)

/// A table as lines with their time stamps (the first column), and its heading.
func lines(_ name: String) -> (head: String, rows: [(t: Double, text: String)]) {
    guard let text = try? String(contentsOf: source.appendingPathComponent(name), encoding: .utf8) else { return ("", []) }
    var all = text.split(separator: "\n", omittingEmptySubsequences: true).map(String.init)
    let head = all.removeFirst()
    return (head, all.compactMap { l in Double(l.split(separator: ",")[0].trimmingCharacters(in: .whitespaces)).map { ($0, l) } })
}
let odo = lines("odometry.csv"), imu = lines("imu.csv"), guide = lines("guidance.csv")
func open(_ name: String, _ head: String) -> FileHandle {
    let url = folder.appendingPathComponent(name)
    fm.createFile(atPath: url.path, contents: Data((head + "\n").utf8))
    let h = try! FileHandle(forWritingTo: url)
    h.seekToEndOfFile()
    return h
}
let odoFile = open("odometry.csv", odo.head), imuFile = open("imu.csv", imu.head)
let guideFile: FileHandle? = guide.head.isEmpty ? nil : open("guidance.csv", guide.head)
try? fm.copyItem(at: source.appendingPathComponent("camera_matrix.csv"), to: folder.appendingPathComponent("camera_matrix.csv"))

// The video, decoded.
let asset = AVURLAsset(url: source.appendingPathComponent("rgb.mp4"))
let track = asset.tracks(withMediaType: .video).first!
// A recorder before 2 Dec 2026 gave the first picture a time no reader returns: picture k
// belongs to row k + 1, and row 0 is left out of the new recording (its video is new anyway).
let lost = firstVideoFrameLost(track) ? 1 : 0
let reader = try! AVAssetReader(asset: asset)
let output = AVAssetReaderTrackOutput(track: track, outputSettings: [
    kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange])
reader.add(output)
reader.startReading()
let size = track.naturalSize
let encoder = VideoEncoder(file: folder.appendingPathComponent("rgb.mp4"), width: abs(size.width), height: abs(size.height),
                           pieceSeconds: DuringRecordingTracker.pieceSeconds)

// The preroll, moved in after 1 s.
let hasPreroll = fm.fileExists(atPath: source.appendingPathComponent("preroll").path)
let tracker = DuringRecordingTracker(directory: folder, config: cfg, cameraRows: Int(abs(size.height)), expectsPreroll: hasPreroll)
tracker.writerWaited = { encoder.writerWaited }
encoder.keepsPieces = true
encoder.onPieceClosed = { tracker.pieceClosed($0) }
encoder.onJoined = { tracker.videoJoined($0) }
DuringRecording.add(tracker)
tracker.start()
if hasPreroll {
    DispatchQueue.global().asyncAfter(deadline: .now() + 1) {
        let partial = folder.appendingPathComponent("preroll.partial")
        try! fm.copyItem(at: source.appendingPathComponent("preroll"), to: partial)
        try! fm.moveItem(at: partial, to: folder.appendingPathComponent("preroll"))
    }
}

// The recording, in the order of its time stamps.
let wall0 = Date(), t0 = odo.rows[lost].t
var ii = 0, gi = 0, frame = lost, taken = 0
func catchUp(to t: Double) {
    while ii < imu.rows.count && imu.rows[ii].t <= t { imuFile.write(Data((imu.rows[ii].text + "\n").utf8)); ii += 1 }
    while gi < guide.rows.count && guide.rows[gi].t <= t { guideFile?.write(Data((guide.rows[gi].text + "\n").utf8)); gi += 1 }
}
while let sample = output.copyNextSampleBuffer() {
    guard let buffer = CMSampleBufferGetImageBuffer(sample) else { continue }
    guard frame < odo.rows.count else { break }
    let t = odo.rows[frame].t
    if pace > 0 {
        let due = wall0.addingTimeInterval((t - t0) / pace)
        if due > Date() { Thread.sleep(until: due) }
    }
    catchUp(to: t)
    let number = Int((CMSampleBufferGetPresentationTimeStamp(sample).seconds * 60).rounded())
    if encoder.add(image: buffer, frameNumber: number, time: t) {
        odoFile.write(Data((odo.rows[frame].text + "\n").utf8))
        taken += 1
    }
    frame += 1
}
catchUp(to: .infinity)
try? odoFile.close(); try? imuFile.close(); try? guideFile?.close()
let stopped = Date()
tracker.stop()
let joined = DispatchSemaphore(value: 0)
encoder.finish { joined.signal() }
print("recorded \(taken) of \(frame) pictures in \(String(format: "%.1f", stopped.timeIntervalSince(wall0))) s; video joined: \(encoder.join?.checked ?? false)")

// The pass from the tracker, then after the recording.
func write(_ out: RecordingPassResult, _ name: String) {
    try! trajectoryText(out.result, clockOffset: out.clockOffset).write(to: folder.appendingPathComponent(name), atomically: true, encoding: .utf8)
}
let taken0 = DuringRecording.take(folder)!
let got = taken0.finish()
_ = joined.wait(timeout: .now() + 120)
let stopToTracked = Date().timeIntervalSince(stopped)
let info = try! JSONSerialization.data(withJSONObject: got.info, options: [.prettyPrinted, .sortedKeys])
try! info.write(to: folder.appendingPathComponent("during.json"))
print(String(decoding: info, as: UTF8.self))
let lanes = taken0.lanes(got.lane)
print("lanes from the recording: \(lanes.map { $0.cfg.frameRate }), stop to tracked \(String(format: "%.1f", stopToTracked)) s")
var tic = Date()
let during = try! runRecordingPassByTheLight(directory: folder, config: cfg, prepared: lanes)
print("pass from the lanes: \(String(format: "%.1f", Date().timeIntervalSince(tic))) s; \(during.note)")
write(during.out, "during.txt")
tic = Date()
let after = try! runRecordingPassByTheLight(directory: folder, config: cfg)
print("pass after the recording: \(String(format: "%.1f", Date().timeIntervalSince(tic))) s; \(after.note)")
write(after.out, "after.txt")
let same = (try? Data(contentsOf: folder.appendingPathComponent("during.txt"))) == (try? Data(contentsOf: folder.appendingPathComponent("after.txt")))
print(same ? "SAME" : "DIFFERENT")
exit(same ? 0 : 2)
