//  semilive_check: computing during the recording, on a Mac (README.md).
//
//  semilive_check pass <folder> [settings]
//      The app's RecordingPassRunner on a recording folder, as after a recording; phone_vio in it.
//  semilive_check replay <recording> <new folder> [pace=1] [pieces=2] [own=0|1] [camera=0|1] [stop=s] [load=n] [keep=1]
//                        [nodrop=1] [delaystop=s] [settings]
//      A stand-in recorder: the recording's video decoded is the "camera", handed at camera pace
//      (pace 1; 0: flat out) to the app's own VideoEncoder (pieces of `pieces` s, 0: one file) on
//      an encoder queue with DatasetEncoder's rule (at most 3 frames queued, else the frame is
//      left out); each odometry.csv line copied after its frame, each imu.csv line at its time,
//      preroll/ moved in after 1 s as PrerollRecorder does. With own=1 the app's
//      DuringRecordingTracker follows it (input pieces if pieces > 0, camera frames if camera=1,
//      both: camera frames beside). At the stop: files closed, join, then RecordingPassRunner as on
//      the phone (phone_vio_during), and once more with nothing tracked before (phone_vio: the
//      reference, the pass after the recording). `load`: threads kept busy meanwhile (ARKit, preview).
//      `nodrop`: the encoder's queue is waited for instead of leaving frames out (to compare videos).
//      `delaystop`: the camera delay kept on the phone changes at the stop (a setting changed meanwhile).
//      With orb=1 the app's DuringRecordingOrbSlam follows it too (pieces if pieces > 0, else camera frames;
//      the camera delay from own=1's tracker); at the stop ORB-SLAM3's pass runs after our own, as the page
//      runs them, into phone_vio_during, and both again after the recording into phone_vio. `samestart=1`:
//      once more ORB-SLAM3 after the recording, started exactly as it started while recording
//      (orbslam3_samestart_trajectory.txt), to compare results (engine=port).
//  semilive_check samestart <folder> [orbengine=port]
//      Only that, in a process of its own (the port seeds its random numbers once per process).
//  semilive_check orbpass <folder> [orbpace=x]
//      ORB-SLAM3's pass alone (the delay of phone_vio/summary.json), its frames handed no faster than x times
//      the recording's speed (0: as fast as it goes, as after a recording); prints what it built.
//      orbview=replay: through ORB-SLAM3's viewer replay instead (OrbSlamReplay, E13b), as fast as it goes, a
//      picture of the viewer taken after every frame; orbview=live: the pass with the live viewer's tap
//      (OrbSlamLiveTap) watched. Both write orbout as the pass does (the viewer must change nothing).
//      replay with orb=1 orbwatch=1: DuringRecordingOrbSlam's viewer watched all along.
//  semilive_check delayprefix <folder>
//      The camera delay from the tracks of the first 10, 12, ... s against the one from all of them.
//  orbengine=port: accepted and ignored; since 5 Dec 2026 ORB-SLAM3 is always the Swift port, compiled in (build.sh).
//  semilive_check pixels <joined.mp4> <pieces folder>
//      Every picture of the joined file against the pieces', all planes, at full size, 480 and 240 rows.
//
//  replay also: frag=<s> (the one file in fragments of s), crash=<s> (SIGKILL after s of video),
//  orbfromdisk=1 (ORB-SLAM3's work while recording taken from disk, as after the app ended),
//  half=0 (no lane at every second picture while recording; otherwise as the settings choose it).
//  leave=<s> (the recording screen left after s of video: what follows is cancelled, the files closed and
//  the video finished or joined as RecordSessionViewController.finishLeftRecording does, no pass; then the
//  pictures readable against the rows), leave=<s> unfinished=1 (as before 4 Dec 2026, evening: the video
//  never finished, the process ends), failjoin=1 (no room for the join at the stop, injected through
//  VideoEncoder.freeSpace). After the stop: "video at the end:" the encoder's status and the join's failure
//  once the video is complete, which DatasetEncoder.wrapUp turns into the recording's status.
//  guidance.csv is written line by line at its time, as on the phone (before 4 Dec 2026, afternoon: at the stop).
//  settings: arkit=0|1 join=0|1 measure=0|1 correct=0|1 loop=0|1, udb.<key>=0|1, ud.<key>=<number>
import UIKit
import AVFoundation
import ImageIO

let args = CommandLine.arguments
var opts: [String: String] = [:]
func number(_ key: String, _ standard: Double) -> Double { opts[key].flatMap { Double($0) } ?? standard }

func applySettings() {
    let d = UserDefaults.standard
    for k in [ResultSettings.cameraDelayKey, ResultSettings.readoutKey] { d.removeObject(forKey: k) }
    d.set(opts["arkit"] == "1", forKey: ResultSettings.arkitReferenceKey)
    d.set(opts["join"] != "0", forKey: ResultSettings.joinRatesKey)
    d.set(opts["measure"] == "1", forKey: ResultSettings.measureReadoutKey)
    d.set(opts["correct"] == "1", forKey: ResultSettings.correctReadoutKey)
    d.set(opts["loop"] == "1", forKey: ResultSettings.ownLoopClosingKey)
    for (k, v) in opts where k.hasPrefix("ud.") { d.set(Double(v) ?? 0, forKey: String(k.dropFirst(3))) }
    for (k, v) in opts where k.hasPrefix("udb.") { d.set(v == "1", forKey: String(k.dropFirst(4))) }
}

/// The app's runner on `folder`; returns the seconds it took and its failure.
func runPass(_ folder: URL, wait: Double = 0, engine: ResultEngine = .own) -> (Double, String?) {
    let runner = RecordingPassRunner()
    let tic = Date()
    var shares: [Double] = []
    var failed: String?
    let done = DispatchSemaphore(value: 0)
    runner.start(directory: folder, waitForVideo: wait, engine: engine, progress: { shares.append($0) }) { summary, failure in
        let mono = zip(shares, shares.dropFirst()).allSatisfy { $0 <= $1 }
        print(String(format: "pass: wall %.2f s, %d progress reports, monotonic %@", Date().timeIntervalSince(tic), shares.count, mono ? "yes" : "NO"))
        failed = failure
        if let f = failure { print("failure: \(f)") }
        if let s = summary { print(String(format: "path %.3f m, arkit %@", s.pathLength, s.arkit.map { String(format: "%.4f", $0.rmse) } ?? "-")) }
        done.signal()
    }
    // The runner reports on the main queue: keep it turning while waiting.
    while done.wait(timeout: .now()) == .timedOut { RunLoop.main.run(until: Date().addingTimeInterval(0.01)) }
    return (Date().timeIntervalSince(tic), failed)
}

func lines(_ url: URL) -> [Substring] {
    guard let text = try? String(contentsOf: url, encoding: .utf8) else { return [] }
    return text.split(separator: "\n", omittingEmptySubsequences: false).filter { !$0.isEmpty }
}
func time(_ line: Substring) -> Double { Double(line.prefix { $0 != "," }.trimmingCharacters(in: .whitespaces)) ?? .nan }

// MARK: replay

func replay(_ source: URL, _ target: URL) {
    let fm = FileManager.default
    try? fm.removeItem(at: target)
    try! fm.createDirectory(at: target, withIntermediateDirectories: true)
    applySettings()
    let pace = number("pace", 1), pieceSeconds = number("pieces", 2), leaveAt = opts["leave"].flatMap { Double($0) }
    let stopAt = leaveAt ?? opts["stop"].flatMap { Double($0) }
    let own = opts["own"] == "1", camera = opts["camera"] == "1", orb = opts["orb"] == "1"
    // The "camera": the stored video, paired with its rows as the pass pairs them.
    let asset = AVURLAsset(url: source.appendingPathComponent("rgb.mp4"))
    let track = asset.tracks(withMediaType: .video).first!
    let lost = firstVideoFrameLost(track)
    let reader = try! AVAssetReader(asset: asset)
    let output = AVAssetReaderTrackOutput(track: track, outputSettings: [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange])
    output.alwaysCopiesSampleData = false
    reader.add(output)
    reader.startReading()
    let odoLines = lines(source.appendingPathComponent("odometry.csv"))
    let imuLines = lines(source.appendingPathComponent("imu.csv"))
    var rows = Array(odoLines.dropFirst())
    if lost { rows.removeFirst() }   // the row of the picture no decoder returns
    let odo = target.appendingPathComponent("odometry.csv"), imu = target.appendingPathComponent("imu.csv")
    fm.createFile(atPath: odo.path, contents: Data((odoLines[0] + "\n").utf8))
    fm.createFile(atPath: imu.path, contents: Data((imuLines[0] + "\n").utf8))
    let odoHandle = try! FileHandle(forWritingTo: odo), imuHandle = try! FileHandle(forWritingTo: imu)
    odoHandle.seekToEndOfFile(); imuHandle.seekToEndOfFile()
    // guidance.csv line by line at its time, as LiveGuidance writes it (the half-rate lane looks at it).
    let guideLines = lines(source.appendingPathComponent("guidance.csv"))
    var guideNext = 1
    let guideHandle: FileHandle? = guideLines.isEmpty ? nil : {
        let url = target.appendingPathComponent("guidance.csv")
        fm.createFile(atPath: url.path, contents: Data((guideLines[0] + "\n").utf8))
        let h = try? FileHandle(forWritingTo: url); h?.seekToEndOfFile(); return h
    }()
    let width = CGFloat(abs(track.naturalSize.width)), height = CGFloat(abs(track.naturalSize.height))
    let encoder = VideoEncoder(file: target.appendingPathComponent("rgb.mp4"), width: width, height: height,
                               pieceSeconds: pieceSeconds > 0 ? pieceSeconds : nil, fragmentSeconds: opts["frag"].flatMap { Double($0) })
    encoder.keepsPieces = pieceSeconds > 0   // kept for the picture check; removed by the tracker or below
    // Preroll: moved in after 1 s, as PrerollRecorder.handOver does it.
    let hasPreroll = fm.fileExists(atPath: source.appendingPathComponent("preroll").path)
    // The trackers, as the record button starts them.
    var trackers: [DuringRecordingTracker] = []
    var dropped = 0
    let droppedLock = NSLock()
    if own {
        let cfg = RecordingPassRunner.settingsConfig(RecordingPassRunner.ownVariants[0], first: true)
        if pieceSeconds > 0 {
            trackers.append(DuringRecordingTracker(directory: target, config: cfg, input: .pieces, cameraRows: Int(height), expectsPreroll: hasPreroll,
                                                   halfRate: opts["half"] == "0" ? .no : RecordingPassRunner.duringHalfRate))
        }
        if camera {
            trackers.append(DuringRecordingTracker(directory: target, config: cfg, input: .cameraFrames, cameraRows: Int(height), expectsPreroll: hasPreroll))
        }
        for t in trackers {
            t.pressure = { droppedLock.lock(); defer { droppedLock.unlock() }; return RecorderPressure(dropped: dropped, writerWaited: encoder.writerWaited) }
            DuringRecording.add(t)
            t.start()
        }
    }
    // ORB-SLAM3, as the record button starts it: the pieces if there are, else the camera frames.
    var orbDuring: DuringRecordingOrbSlam?
    if orb, pieceSeconds > 0 || camera, let vocabulary = Bundle.main.url(forResource: "ORBvoc", withExtension: "bin") {
        let o = DuringRecordingOrbSlam(directory: target, input: pieceSeconds > 0 ? .pieces : .cameraFrames, vocabulary: vocabulary,
                                       cameraSize: (Int(width), Int(height)), expectsPreroll: hasPreroll,
                                       keptDelay: ResultSettings.cameraDelay, loopClosing: ResultSettings.loopClosing,
                                       earlyIntrinsics: ResultSettings.orbSlam3EarlyIntrinsics)
        o.pressure = { droppedLock.lock(); defer { droppedLock.unlock() }; return RecorderPressure(dropped: dropped, writerWaited: encoder.writerWaited) }
        o.own = trackers.first { $0.input == .pieces }
        if opts["orbwatch"] == "1" { o.viewer.watch { shot in viewerShots += 1; viewerKeyFrames = shot.map.keyFrames.count } }
        DuringRecording.add(o)
        o.start()
        orbDuring = o
    }
    let readers: [DuringWork] = trackers.filter { $0.input == .pieces } + (orbDuring?.input == .pieces ? [orbDuring!] : [])
    if !readers.isEmpty {
        encoder.onPieceClosed = { p in for r in readers { (r as? DuringRecordingTracker)?.pieceClosed(p); (r as? DuringRecordingOrbSlam)?.pieceClosed(p) } }
        encoder.onJoined = { j in for r in readers { (r as? DuringRecordingTracker)?.videoJoined(j); (r as? DuringRecordingOrbSlam)?.videoJoined(j) } }
    }
    var joinResult: VideoJoin?
    let joinedAt = DispatchSemaphore(value: 0)
    let previous = encoder.onJoined
    encoder.onJoined = { j in previous?(j); joinResult = j; joinedAt.signal() }
    // Load: threads kept busy at the priority of ARKit and the live preview.
    var loadOn = true
    for _ in 0..<Int(number("load", 0)) {
        let busy = Thread {
            var x = 0.0
            while loadOn { for i in 0..<100_000 { x += sin(Double(i)) } }
            if x == 42 { print(x) }
        }
        busy.qualityOfService = .userInitiated
        busy.start()
    }
    let encoderQueue = DispatchQueue(label: "encoderQueue")
    let semaphore = DispatchSemaphore(value: 3)
    let group = DispatchGroup()
    let cameraQueue = DispatchQueue(label: "cameraFrames", qos: .utility)
    let orbQueue = DispatchQueue(label: "cameraFrames ORB-SLAM3", qos: .utility)
    var cameraBusy = false, orbBusy = false
    let cameraLock = NSLock()
    var k = 0, imuNext = 1
    let t0 = time(rows[0])
    let w0 = Markers.now
    var stopTime = t0
    var prerollMoved = !hasPreroll
    print("replay: \(rows.count) rows, first picture lost in the source: \(lost), pieces \(pieceSeconds) s, pace \(pace)")
    while let sample = output.copyNextSampleBuffer() {
        guard let buffer = CMSampleBufferGetImageBuffer(sample), k < rows.count else { continue }
        let row = rows[k]
        let t = time(row)
        if let s = stopAt, t - t0 > s { break }
        // The app brought down while recording (a method computing during it, say): nothing is closed.
        if let c = opts["crash"].flatMap({ Double($0) }), t - t0 > c { print("crash at \(t - t0) s"); kill(getpid(), SIGKILL) }
        k += 1
        if pace > 0 { let due = w0 + (t - t0) / pace; let now = Markers.now; if due > now { Thread.sleep(forTimeInterval: due - now) } }
        // The IMU up to now, at its own pace.
        let imuBatch = imuNext
        while imuNext < imuLines.count && time(imuLines[imuNext]) <= t { imuNext += 1 }
        if imuNext > imuBatch { imuHandle.write(Data((imuLines[imuBatch..<imuNext].joined(separator: "\n") + "\n").utf8)) }
        let guideBatch = guideNext
        while guideNext < guideLines.count && !(time(guideLines[guideNext]) > t) { guideNext += 1 }
        if guideNext > guideBatch { guideHandle?.write(Data((guideLines[guideBatch..<guideNext].joined(separator: "\n") + "\n").utf8)) }
        if !prerollMoved && Markers.now - w0 > 1 {
            prerollMoved = true
            let partial = target.appendingPathComponent("preroll.partial")
            try? fm.copyItem(at: source.appendingPathComponent("preroll"), to: partial)
            try? fm.moveItem(at: partial, to: target.appendingPathComponent("preroll"))
        }
        stopTime = t
        // DatasetEncoder: a frame is left out while three wait.
        if opts["nodrop"] == "1" { semaphore.wait() }
        else if semaphore.wait(timeout: .now()) != .success { droppedLock.lock(); dropped += 1; droppedLock.unlock(); continue }
        let counter = Int(((t - t0) * 60).rounded())
        group.enter()
        encoderQueue.async {
            defer { semaphore.signal(); group.leave() }
            autoreleasepool {
                // The row only for a picture the video took, as DatasetEncoder does.
                if encoder.add(frame: VideoEncoderInput(buffer: buffer, time: t), currentFrame: counter) {
                    odoHandle.write(Data((row + "\n").utf8))
                }
            }
        }
        // Camera frames while recording: the tap of LiveGuidance, at most one picture in the making each.
        if let o = orbDuring, o.input == .cameraFrames, o.wantsCameraFrame(time: t) {
            cameraLock.lock(); let busy = orbBusy; if !busy { orbBusy = true }; cameraLock.unlock()
            if !busy {
                orbQueue.async {
                    o.add(camera: buffer, time: t)
                    cameraLock.lock(); orbBusy = false; cameraLock.unlock()
                }
            }
        }
        if let a = trackers.first(where: { $0.input == .cameraFrames }), a.wantsCameraFrame(time: t) {
            cameraLock.lock(); let busy = cameraBusy; if !busy { cameraBusy = true }; cameraLock.unlock()
            if !busy {
                let workingHeight = a.cfg.tracker.workingHeight, linear = a.cfg.linear
                cameraQueue.async {
                    if let picture = TrackFrame(camera: buffer, workingHeight: workingHeight, linear: linear) { a.add(picture: picture, time: t) }
                    cameraLock.lock(); cameraBusy = false; cameraLock.unlock()
                }
            }
        }
    }
    reader.cancelReading()
    // The stop: the IMU up to it, files closed, the video completed; then the trackers are told.
    let stopWall = Markers.now
    let imuBatch = imuNext
    while imuNext < imuLines.count && (stopAt == nil || time(imuLines[imuNext]) <= stopTime + 1.0 / 60) { imuNext += 1 }
    if imuNext > imuBatch { imuHandle.write(Data((imuLines[imuBatch..<imuNext].joined(separator: "\n") + "\n").utf8)) }
    group.wait()
    if !prerollMoved {
        try? fm.copyItem(at: source.appendingPathComponent("preroll"), to: target.appendingPathComponent("preroll"))
    }
    if leaveAt != nil {
        // The screen left: what follows the recording is cancelled first, as the app does.
        for t in trackers { t.cancel() }
        orbDuring?.cancel()
        DuringRecording.cancel(target)
        if opts["unfinished"] == "1" {
            // Before 4 Dec 2026 (evening): the encoder was let go, the video never finished.
            try? odoHandle.close(); try? imuHandle.close()
            print(String(format: "left at %.2f s: %d frames, the video not finished; the process ends", stopTime - t0, k))
            exit(0)
        }
    }
    if opts["failjoin"] == "1" { VideoEncoder.freeSpace = { _ in 0 } }   // injected: no room for the join
    let videoDone = DispatchSemaphore(value: 0)
    encoder.finishEncoding { videoDone.signal() }
    // What DatasetEncoder.wrapUp took as the video's status before 4 Dec 2026 (evening): read at once.
    print("video when finishEncoding returns: status \(encoder.status == .error ? "error" : "fine"), join \(encoder.join == nil ? "not done" : "done")")
    try? odoHandle.close(); try? imuHandle.close()
    if guideNext < guideLines.count { guideHandle?.write(Data((guideLines[guideNext...].joined(separator: "\n") + "\n").utf8)) }
    try? guideHandle?.close()
    for name in ["camera_matrix.csv", "camera.csv"] {
        try? fm.copyItem(at: source.appendingPathComponent(name), to: target.appendingPathComponent(name))
    }
    if leaveAt == nil {
        for t in trackers { t.stop(pressure: RecorderPressure(dropped: dropped, writerWaited: encoder.writerWaited)) }
        orbDuring?.stop(pressure: RecorderPressure(dropped: dropped, writerWaited: encoder.writerWaited))
    }
    loadOn = false
    print(String(format: "recorded: %d frames, %d left out, writer waited %.2f s, pieces made late %d, wall %.1f s",
                 k, dropped, encoder.writerWaited, encoder.piecesMadeLate, stopWall - w0))
    func videoAtTheEnd() {
        videoDone.wait()
        print("video at the end: status \(encoder.status == .error ? "error" : "fine"), join failure \(encoder.join?.failure ?? "none")")
    }
    if leaveAt != nil {
        // No pass: the recording goes into the list; is all of its video readable, paired with its rows?
        videoAtTheEnd()
        if opts["keep"] != "1" { VideoEncoder.removeJoinedPieces(in: target) }   // nothing reads them any more
        let asset = AVURLAsset(url: target.appendingPathComponent("rgb.mp4"))
        var pictures = 0
        if let track = asset.tracks(withMediaType: .video).first, let r = try? AVAssetReader(asset: asset) {
            let out = AVAssetReaderTrackOutput(track: track, outputSettings: nil)
            r.add(out)
            r.startReading()
            while let sample = out.copyNextSampleBuffer() { pictures += CMSampleBufferGetNumSamples(sample) }
        }
        print(String(format: "left at %.2f s: rgb.mp4 %@, %d pictures readable, %d rows in odometry.csv, pieces left %@",
                     stopTime - t0, fm.fileExists(atPath: target.appendingPathComponent("rgb.mp4").path) ? "there" : "missing", pictures,
                     lines(odo).count - 1, fm.fileExists(atPath: target.appendingPathComponent("rgb.parts").path) ? "yes" : "no"))
        return
    }
    if let d = opts["delaystop"].flatMap({ Double($0) }) { UserDefaults.standard.set(d, forKey: ResultSettings.cameraDelayKey) }
    // As on the phone: the page starts the pass at once; it waits for the video and takes the lane.
    let (during, failure) = runPass(target, wait: 20)
    if pieceSeconds > 0 { joinedAt.wait() }
    if let j = joinResult { print("join: \(j.json)") }
    videoAtTheEnd()
    print(String(format: "stop to result: %.2f s (pass %.2f s)%@", Markers.now - stopWall, during, failure.map { ", failed: " + $0 } ?? ""))
    if orb, opts["orbfromdisk"] == "1", let o = orbDuring {
        // As if the app had ended after the work: the result only on disk (OrbSlamDuringStore).
        // Its round trip is checked against the result in memory, bit for bit.
        let file = OrbSlamDuringStore.url(target)
        let mem = o.finish()
        let disk = OrbSlamDuringStore.load(target)
        func bits(_ r: OrbSlamPassResult?) -> [UInt64] {
            guard let r = r else { return [] }
            var v = r.ns + r.p.flatMap { [$0.x, $0.y, $0.z] } + r.q.flatMap { [$0.imag.x, $0.imag.y, $0.imag.z, $0.real] }
            v += r.points.flatMap { [$0.x, $0.y, $0.z] } + [Double(r.frames), Double(r.located), r.preroll, Double(r.maps), Double(r.keyframes), r.delay]
            return v.map { $0.bitPattern }
        }
        print("store: file \(FileManager.default.fileExists(atPath: file.path)), result in memory \(mem.result != nil), on disk \(disk?.result != nil), same bits \(bits(mem.result) == bits(disk?.result))")
        _ = DuringRecording.takeOrbSlam(target)
    }
    if orb {
        // Then ORB-SLAM3, as the page starts it after our own.
        let (orbPass, orbFailure) = runPass(target, wait: 20, engine: .orbSlam3)
        print(String(format: "stop to ORB-SLAM3's result: %.2f s (pass %.2f s)%@", Markers.now - stopWall, orbPass,
                     orbFailure.map { ", failed: " + $0 } ?? ""))
    }
    try? fm.moveItem(at: target.appendingPathComponent("phone_vio"), to: target.appendingPathComponent("phone_vio_during"))
    // The pieces for the picture check (the tracker deleted them if it read them).
    if opts["keep"] != "1" { VideoEncoder.removeJoinedPieces(in: target) }
    // The reference: the pass after the recording, as without the switch.
    applySettings()
    if let d = opts["delaystop"].flatMap({ Double($0) }) { UserDefaults.standard.set(d, forKey: ResultSettings.cameraDelayKey) }
    let (after, _) = runPass(target)
    print(String(format: "reference pass: %.2f s", after))
    if orb {
        let (orbAfter, _) = runPass(target, engine: .orbSlam3)
        print(String(format: "reference ORB-SLAM3 pass: %.2f s", orbAfter))
    }
    if opts["samestart"] == "1" { sameStart(target) }
}

/// Pictures of ORB-SLAM3's viewer taken (orbview, orbwatch) and the keyframes in the last one.
var viewerShots = 0, viewerKeyFrames = 0

func orbPass(_ target: URL) {
    var delay = ResultSettings.cameraDelay
    if let data = try? Data(contentsOf: target.appendingPathComponent("phone_vio/summary.json")),
       let info = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any], let used = info["camera_delay_used_s"] as? NSNumber {
        delay = used.doubleValue
    }
    // orbdelay=<s>: this camera delay instead (e.g. the one ORB-SLAM3 started with while recording).
    if let d = opts["orbdelay"].flatMap({ Double($0) }) { delay = d }
    guard let vocabulary = Bundle.main.url(forResource: "ORBvoc", withExtension: "bin") else { print("orbpass: no vocabulary"); return }
    // orbrepeat=n: the pass n times in this one process; orbout=<folder>: each path written there (orbpass_<k>.txt,
    // the format of orbslam3_trajectory.txt), to show that runs in one process are the same to the bit.
    for k in 0..<max(1, Int(opts["orbrepeat"] ?? "1") ?? 1) {
    let tic = Markers.now
    do {
        let out: OrbSlamPassResult
        if opts["orbview"] == "replay" {
            let replay = OrbSlamReplay(OrbSlamReplay.Setup(directory: target, vocabulary: vocabulary, delay: delay,
                                                           loopClosing: ResultSettings.loopClosing,
                                                           earlyIntrinsics: ResultSettings.orbSlam3EarlyIntrinsics))
            OrbSlamReplay.shotsPerSecond = .infinity
            replay.setRealTime(false)
            let done = DispatchSemaphore(value: 0)
            var got: (OrbSlamPassResult?, String?)
            replay.onShot = { shot in viewerShots += 1; viewerKeyFrames = shot.map.keyFrames.count }
            replay.onEnd = { result, failure in got = (result, failure); done.signal() }
            replay.start()
            done.wait()
            guard let result = got.0 else { throw RecordingPassError.missing(got.1 ?? "the replay's result") }
            out = result
        } else {
            let tap = OrbSlamLiveTap()
            if opts["orbview"] == "live" { tap.watch { shot in viewerShots += 1; viewerKeyFrames = shot.map.keyFrames.count } }
            out = try runOrbSlamPass(directory: target, vocabulary: vocabulary, delay: delay, loopClosing: ResultSettings.loopClosing,
                                     pace: Double(opts["orbpace"] ?? "0") ?? 0,
                                     earlyIntrinsics: ResultSettings.orbSlam3EarlyIntrinsics, progress: { _ in true },
                                     afterFrame: opts["orbview"] == "live" ? { tap.frame($0, $1, $2, $3, $4, $5) } : nil)
        }
        if opts["orbview"] != nil { print("orbview: \(viewerShots) pictures of the viewer, the last with \(viewerKeyFrames) keyframes") }
        print(String(format: "orbpass: %d frames, %d located, %d maps, %d keyframes, %d poses, %.1f s (tracking %.1f s)", out.frames, out.located,
                     out.maps, out.keyframes, out.ns.count, Markers.now - tic, out.trackSeconds))
        if let folder = opts["orbout"] {
            var text = ""
            for i in 0..<out.ns.count {
                let q = out.q[i]
                text += String(format: "%.0f %.7f %.7f %.7f %.7f %.7f %.7f %.7f\n", out.ns[i], out.p[i].x, out.p[i].y, out.p[i].z,
                               q.imag.x, q.imag.y, q.imag.z, q.real)
            }
            try? FileManager.default.createDirectory(atPath: folder, withIntermediateDirectories: true)
            try? text.write(toFile: folder + "/orbpass_\(k).txt", atomically: true, encoding: .utf8)
            try? plyText(out.points).write(toFile: folder + "/orbpass_\(k).ply", atomically: true, encoding: .utf8)
        }
    } catch { print(String(format: "orbpass: failed after %.1f s, \(error)", Markers.now - tic)) }
    }
}

extension OrbSlamStart {
    /// From `json` (orbslam3_timing.json, during_recording.start).
    init(json d: [String: Double]) {
        fx = d["fx"]!; fy = d["fy"]!; cx = d["cx"]!; cy = d["cy"]!
        frameSpacing = d["frame_spacing_s"]!; imuSpacing = d["imu_spacing_s"]!; delay = d["delay_s"]!
    }
}

/// ORB-SLAM3 after the recording, started exactly as it started while recording (the start in
/// phone_vio_during/orbslam3_timing.json), its path written as the runner writes it.
func sameStart(_ target: URL) {
    guard let timing = try? Data(contentsOf: target.appendingPathComponent("phone_vio_during/orbslam3_timing.json")),
          let json = (try? JSONSerialization.jsonObject(with: timing)) as? [String: Any],
          let d = (json["during_recording"] as? [String: Any])?["start"] as? [String: Double],
          let vocabulary = Bundle.main.url(forResource: "ORBvoc", withExtension: "bin") else { print("same start: no start recorded"); return }
    let start = OrbSlamStart(json: d)
    do {
        let out = try runOrbSlamPass(directory: target, vocabulary: vocabulary, loopClosing: ResultSettings.loopClosing,
                                     start: start)
        var text = ""
        for k in 0..<out.ns.count {
            let q = out.q[k]
            text += String(format: "%.0f %.7f %.7f %.7f %.7f %.7f %.7f %.7f\n", out.ns[k], out.p[k].x, out.p[k].y, out.p[k].z,
                           q.imag.x, q.imag.y, q.imag.z, q.real)
        }
        try text.write(to: target.appendingPathComponent("phone_vio/orbslam3_samestart_trajectory.txt"), atomically: true, encoding: .utf8)
        print("same start: \(out.frames) frames, \(out.ns.count) poses, \(out.points.count) points")
    } catch { print("same start: failed, \(error)") }
}

// MARK: pixels

func pixels(_ joined: URL, _ dir: URL) {
    func frames(_ url: URL, rows: Int, _ body: (CVPixelBuffer) -> Void) -> Int {
        let asset = AVURLAsset(url: url); let track = asset.tracks(withMediaType: .video).first!
        let r = try! AVAssetReader(asset: asset)
        var settings: [String: Any] = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange]
        if rows > 0 {
            let h = Int(abs(track.naturalSize.height)), w = Int(abs(track.naturalSize.width)), f = max(1, h / rows)
            settings[kCVPixelBufferWidthKey as String] = w / f; settings[kCVPixelBufferHeightKey as String] = h / f
        }
        let o = AVAssetReaderTrackOutput(track: track, outputSettings: settings); o.alwaysCopiesSampleData = false
        r.add(o); r.startReading(); var n = 0
        while let s = o.copyNextSampleBuffer() { if let b = CMSampleBufferGetImageBuffer(s) { body(b); n += 1 } }
        return n
    }
    func planes(_ b: CVPixelBuffer) -> [Data] {
        CVPixelBufferLockBaseAddress(b, .readOnly); defer { CVPixelBufferUnlockBaseAddress(b, .readOnly) }
        return (0..<CVPixelBufferGetPlaneCount(b)).map { p in
            let base = CVPixelBufferGetBaseAddressOfPlane(b, p)!.assumingMemoryBound(to: UInt8.self)
            let stride = CVPixelBufferGetBytesPerRowOfPlane(b, p), h = CVPixelBufferGetHeightOfPlane(b, p)
            let w = CVPixelBufferGetWidthOfPlane(b, p) * (p == 0 ? 1 : 2)
            var d = Data(capacity: w * h); for y in 0..<h { d.append(base + y * stride, count: w) }; return d
        }
    }
    let pieces = VideoEncoder.pieces(in: dir).map { $0.url }
    let jt = AVURLAsset(url: joined).tracks(withMediaType: .video).first!
    print("joined: first picture lost \(firstVideoFrameLost(jt)), \(jt.segments.count) edit segments, \(pieces.count) pieces")
    for rows in [0, 480, 240] {
        var fromPieces: [[Data]] = []
        for p in pieces { _ = frames(p, rows: rows) { fromPieces.append(planes($0)) } }
        var k = 0, bad = 0, size = ""
        let n = frames(joined, rows: rows) { b in
            if size.isEmpty { size = "\(CVPixelBufferGetWidth(b))x\(CVPixelBufferGetHeight(b))" }
            if k >= fromPieces.count || planes(b) != fromPieces[k] { bad += 1 }
            k += 1
        }
        print("pictures at \(rows == 0 ? "full size" : "\(rows) rows") (\(size)): joined \(n), pieces \(fromPieces.count), differing \(bad + abs(n - fromPieces.count))")
    }
}

// MARK: delayprefix

/// The camera delay from the tracks of the first 10, 12, 14, ... s of the recording against the
/// one from all of them: what ORB-SLAM3 following the recording can start with.
func delayPrefix(_ folder: URL) {
    applySettings()
    let cfg = RecordingPassRunner.settingsConfig(RecordingPassRunner.ownVariants[0], first: true)
    let lane = try! trackRecording(directory: folder, configs: [cfg])[0]
    let t0 = lane.t[lane.firstRecorded]
    func line(_ label: String, _ e: CameraDelayEstimate?) -> String {
        guard let e = e else { return "\(label): none" }
        return String(format: "%@: %.2f ms, halves %.2f %.2f, correlation %.2f, pairs %d, trusted %@", label, e.delay * 1000,
                      e.halves.0 * 1000, e.halves.1 * 1000, e.correlation, e.pairs, e.trusted ? "yes" : "no")
    }
    let whole = lane.delayEstimate()
    print(line(String(format: "whole (%.1f s)", lane.t.last! - t0), whole))
    var s = 10.0
    while t0 + s < lane.t.last! {
        let n = lane.t.firstIndex { $0 > t0 + s } ?? lane.t.count
        print(line(String(format: "first %.0f s", s), lane.delayEstimate(frames: n)))
        s += s < 30 ? 2 : 10
    }
}

// MARK: main

guard args.count >= 3 else { print("usage: see the head of main.swift"); exit(1) }
let mode = args[1]
let rest = args.dropFirst(mode == "replay" || mode == "pixels" ? 4 : 3)
for a in rest { let kv = a.split(separator: "=", maxSplits: 1); if kv.count == 2 { opts[String(kv[0])] = String(kv[1]) } }
// orbengine=port: since 5 Dec 2026 the app's engine is the Swift port, compiled in (build.sh); nothing to choose.
// ORB_RESIZE=carotene (environment): the port's picture pyramid as in OpenCV's Mac build, as scripts/oss_run takes
// it (a Mac Catalyst build otherwise takes the iPhone's, OrbCV.swift), to compare with that runner.
if ProcessInfo.processInfo.environment["ORB_RESIZE"] == "carotene" { orbcvSwiftResizeFlavour = .carotene }
// ORB_SETTINGS="old=>new;old=>new": lines of ORB-SLAM3's settings replaced (sensitivity checks;
// the settings text is printed). ORB_SETTINGS_PRINT=1 prints it only.
if let edits = ProcessInfo.processInfo.environment["ORB_SETTINGS"] ?? ProcessInfo.processInfo.environment["ORB_SETTINGS_PRINT"].map({ _ in "" }) {
    let made = orbSlamEngineMaker
    orbSlamEngineMaker = { vocabulary, settings, wait in
        var text = settings
        for e in edits.split(separator: ";") {
            let p = e.components(separatedBy: "=>")
            if p.count == 2 { text = text.replacingOccurrences(of: p[0], with: p[1]) }
        }
        print("ORB-SLAM3 settings:\n\(text)")
        return try made(vocabulary, text, wait)
    }
}
// ORB_EUROC=<folder> (environment): every call the app's pass makes to ORB-SLAM3, written as a recording in EuRoC
// layout (timestamps.txt, mav0/cam0/data/<ns>.png, mav0/imu0/data.csv, settings.yaml) that scripts/oss_run reads, and
// the path the app's engine saved (app_f.txt): proof that the app's pass is the port's own runner. The times are
// rounded to whole ns before the engine gets them, as the EuRoC layout keeps them (oss_run: ns * 1e-9).
if let folder = ProcessInfo.processInfo.environment["ORB_EUROC"] {
    let made = orbSlamEngineMaker
    orbSlamEngineMaker = { vocabulary, settings, wait in
        guard let inner = try made(vocabulary, settings, wait) else { return nil }
        return EuRoCWriter(inner, folder: URL(fileURLWithPath: folder), settings: settings)
    }
}
// GPU_LIB=<shaders.metallib> (environment): the Metal kernels of "Points followed on the GPU", compiled
// from Shaders/Shaders.metal; without it the tracker asked for the GPU falls back to the processor.
if let lib = ProcessInfo.processInfo.environment["GPU_LIB"] { TrackerGPU.libraryURL = URL(fileURLWithPath: lib) }
switch mode {
case "pass":
    applySettings()
    let engine: ResultEngine = opts["engine"] == "variant" ? .variant : (opts["engine"] == "orb" ? .orbSlam3 : .own)
    let (_, failure) = runPass(URL(fileURLWithPath: args[2]), engine: engine)
    exit(failure == nil ? 0 : 2)
case "replay":
    replay(URL(fileURLWithPath: args[2]), URL(fileURLWithPath: args[3]))
    exit(0)
case "pixels":
    pixels(URL(fileURLWithPath: args[2]), URL(fileURLWithPath: args[3]))
    exit(0)
case "delayprefix":
    delayPrefix(URL(fileURLWithPath: args[2]))
    exit(0)
case "samestart":
    sameStart(URL(fileURLWithPath: args[2]))
    exit(0)
case "orbpass":
    applySettings()
    orbPass(URL(fileURLWithPath: args[2]))
    exit(0)
default:
    print("unknown mode \(mode)"); exit(1)
}

/// ORB_EUROC: the engine's calls written as an EuRoC recording for scripts/oss_run (see above).
final class EuRoCWriter: OrbSlamEngine {
    let inner: OrbSlamEngine
    let folder: URL
    var stamps = "", imu = "#timestamp [ns],w_x,w_y,w_z,a_x,a_y,a_z\n"
    init(_ inner: OrbSlamEngine, folder: URL, settings: String) {
        self.inner = inner; self.folder = folder
        try? FileManager.default.createDirectory(at: folder.appendingPathComponent("mav0/cam0/data"), withIntermediateDirectories: true)
        try? FileManager.default.createDirectory(at: folder.appendingPathComponent("mav0/imu0"), withIntermediateDirectories: true)
        try? settings.write(to: folder.appendingPathComponent("settings.yaml"), atomically: true, encoding: .utf8)
    }
    func track(_ gray: [UInt8], width: Int, height: Int, time: Double, imu samples: [Double]) -> Bool {
        let ns = Int64((time * 1e9).rounded())
        stamps += "\(ns)\n"
        var rounded = samples
        for i in stride(from: 0, to: samples.count - 6, by: 7) {
            let n = Int64((samples[i] * 1e9).rounded())
            rounded[i] = Double(n) * 1e-9
            imu += "\(n)," + [4, 5, 6, 1, 2, 3].map { String(format: "%.17g", samples[i + $0]) }.joined(separator: ",") + "\n"
        }
        let url = folder.appendingPathComponent("mav0/cam0/data/\(ns).png")
        let data = Data(gray) as CFData
        if let provider = CGDataProvider(data: data),
           let image = CGImage(width: width, height: height, bitsPerComponent: 8, bitsPerPixel: 8, bytesPerRow: width,
                               space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.none.rawValue),
                               provider: provider, decode: nil, shouldInterpolate: false, intent: .defaultIntent),
           let dest = CGImageDestinationCreateWithURL(url as CFURL, "public.png" as CFString, 1, nil) {
            CGImageDestinationAddImage(dest, image, nil)
            CGImageDestinationFinalize(dest)
        }
        return inner.track(gray, width: width, height: height, time: Double(ns) * 1e-9, imu: rounded)
    }
    var mapCount: Int { inner.mapCount }
    var keyframeCount: Int { inner.keyframeCount }
    func shutdown() {
        inner.shutdown()
        try? stamps.write(to: folder.appendingPathComponent("timestamps.txt"), atomically: true, encoding: .utf8)
        try? imu.write(to: folder.appendingPathComponent("mav0/imu0/data.csv"), atomically: true, encoding: .utf8)
    }
    func saveTrajectory(to url: URL) -> Bool {
        let ok = inner.saveTrajectory(to: url)
        if ok { try? FileManager.default.removeItem(at: folder.appendingPathComponent("app_f.txt"))
                try? FileManager.default.copyItem(at: url, to: folder.appendingPathComponent("app_f.txt")) }
        return ok
    }
    func mapPoints() -> [Float] { inner.mapPoints() }
}
