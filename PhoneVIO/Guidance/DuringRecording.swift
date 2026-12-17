//
//  DuringRecording.swift
//  PhoneVIO odometry on the phone
//
//  Our VIO's tracking while recording (`DuringRecordingTracker`) and what follows the
//  recordings being made (`DuringRecording`). The pass after a recording is Our VIO's
//  (OurVIO/RecordingPass.swift), read by Guidance/RecordingReader.swift.
//

import Foundation
import AVFoundation
import CoreVideo
import simd
import os

// MARK: - Computing during the recording

/// Where a method takes its pictures from while recording (settings, "Recording: computing during it").
enum DuringInput: String {
    case pieces = "pieces"                 // the video in pieces, each read once closed: the pictures of the pass after it
    case cameraFrames = "camera frames"    // the camera's own pictures, before compression: other pixels
}

/// What follows a recording while it is made: our own method's tracker (`DuringRecordingTracker`)
/// or ORB-SLAM3 (`DuringRecordingOrbSlam`, OrbSlamPass.swift).
protocol DuringWork: AnyObject {
    var directory: URL { get }
    var input: DuringInput { get }
    /// Starts its worker thread (after `DuringRecording.add`).
    func start()
    /// The recording stopped and its files (rows, IMU) are complete; the pieces still come.
    func stop(pressure: RecorderPressure)
    /// The recording's page closes before the work was taken: it stops.
    func cancel()
}

/// How much the recorder struggles, as the recording screen counts it.
struct RecorderPressure {
    var dropped = 0                        // frames left out because the encoder was behind
    var writerWaited = 0.0                 // s the video's writer kept the encoder waiting
    var skippedDepth = 0
}

/// Our own method's tracking while recording ("Compute during the recording", own method): one
/// lane with the pass's own config, fed in order from the recording as it is written, at low
/// priority and paused when the recorder struggles, so that the recording never waits for it.
/// At the stop it takes what is left at the priority of someone waiting; the pass after the
/// recording (`RecordingPassRunner`) then takes the lane through `trackRecording(prepared:)` and
/// only does what needs the whole recording (the camera delay, the odometry, the fit, choosing).
///
/// With the video in pieces (`DuringInput.pieces`) the lane is the pass's own, to the bit: the
/// same pictures (the join copies the pieces' samples and is checked), the rows and the IMU read
/// as text from the growing files with the pass's parser, and a picture taken only once the IMU
/// reaches past what the tracker reads for it (the gyro to 0.2 s after the picture). The tracker
/// predicts with the camera delay kept on the phone, as the pass does (the recording's own
/// delay is estimated afterwards, from all tracks, and only for the odometry), so nothing waits
/// for a delay. What cannot be known while recording is checked at the end (the IMU against the
/// complete files bit for bit, the pieces from before the recording, the intrinsics' medians,
/// the GPU staying on); if any differs, the lane is not used and the pass tracks as before.
/// With the camera's pictures (`DuringInput.cameraFrames`) the pixels differ from the stored
/// video's, and so does the result.
///
/// With the pieces a second lane at every second picture can follow too (`HalfRate`): the run
/// "every second frame" of ARKit as reference, the second run of "Two rates joined by the
/// light" and the first run of a dim recording track exactly so. It reads the same pieces in the
/// same order from the first one on, so it is the pass's own as well; started late, it first
/// reads alone what the other has done (the pieces stay on disk until the end), then both read
/// each piece once.
final class DuringRecordingTracker: DuringWork {
    static let pieceSeconds = 2.0          // length of the video's pieces
    static let imuMargin = 0.5             // s: IMU rows may come this much out of time order
    static let missingAllowed = 0.05       // camera frames: share of chosen pictures that may be missing

    /// When the lane at every second picture is followed too (pieces only). `fromStart`: with the
    /// recording (ARKit as reference, whose run "every second frame" is always wanted); `whenDim`:
    /// once guidance.csv so far has a dim stretch or is a fifth dim (the rule of the joined rates);
    /// `no`: it is tracked after the stop, as before 4 Dec 2026.
    enum HalfRate { case no, fromStart, whenDim }

    let directory: URL
    let cfg: RecordingPassConfig
    let input: DuringInput
    let cameraRows: Int                    // the video's height
    let expectsPreroll: Bool               // pieces from before the recording are being moved in
    let halfRate: HalfRate
    let lowPower = ProcessInfo.processInfo.isLowPowerModeEnabled
    /// Read between pieces and frames: frames the recorder left out and its writer's waits.
    var pressure: (() -> RecorderPressure)?

    private let lock = NSLock()
    private let wake = DispatchSemaphore(value: 0)
    private let finished = DispatchSemaphore(value: 0)
    private var thread: Thread?
    // under lock
    private var closed: [VideoPiece] = []
    private var piecesFinished = false
    private var join: VideoJoin?
    private var stoppedAt: Double?
    private var stopPressure = RecorderPressure()
    private var cancelled = false
    private var isDone = false
    private var pictures: [Double: TrackFrame] = [:]
    private var leftOut = 0                // camera pictures not kept (the queue full or paused)
    private var chain = -Double.infinity   // the last camera frame the lane is expected to choose
    private var saved: [Double] = []       // times of the last saved camera frames
    private var paused = false
    private var progressShare = 0.0
    // the worker's own
    private var lane: TrackingLane?
    private var failure: String?
    private let times = TrackingTimes()
    private var rows: GrowingTable
    private var imuRows: GrowingTable
    private var pending: [(t: Double, a: V3, w: V3)] = []
    private var newest = -Double.infinity
    private var imuComplete = false
    private var preroll: [RecordingPart] = []
    private var piecesDone = 0, picturesDone = 0, nextRow = 0
    private var chosen = 0, missing = 0
    private var busy = 0.0                 // s the worker was at work
    private var atStop: (pieces: Int, frames: Int, rows: Int)?
    private var backlogDoneAt: Double?
    private var pauses = 0, pausedSeconds = 0.0, pauseReasons: [String: Int] = [:]
    private var lastPressure = RecorderPressure(), pausedUntil = 0.0
    private var thermal = (start: PassTiming.thermal(), highest: PassTiming.thermal(), stop: "")
    private var freeLowest = Double.infinity
    // The camera delay from the tracks so far, for ORB-SLAM3 following the recording: tried
    // every 2 s of frames from 10 s on, taken once two tries in a row are trusted and within
    // 1 ms (measured on 8 recordings: then 0.1 to 1.1 ms from the whole recording's).
    private var delayWanted = false        // under lock
    private var delayFound: (delay: Double, seconds: Double)?   // under lock
    private var delayNextTry = 10.0, delayBefore: Double?
    // The lane at every second picture (`HalfRate`), the worker's own: how far it is in the pieces
    // from before the recording and in the recording's, and since when it runs.
    private var half: TrackingLane?
    private var halfPreroll = 0, halfGrowing = false, halfPieces = 0, halfPictures = 0
    private var halfFrom: Double?, halfAtStop: Int?
    private var guidance: GrowingTable
    private var nextDimLook = 0.0
    /// After `finish`: the lane at every second picture, if it can stand for the pass's.
    private(set) var halfLane: TrackingLane?
    let started = Markers.now

    init(directory: URL, config: RecordingPassConfig, input: DuringInput, cameraRows: Int, expectsPreroll: Bool,
         halfRate: HalfRate = .no) {
        self.directory = directory
        self.cfg = config
        self.input = input
        self.cameraRows = cameraRows
        self.expectsPreroll = expectsPreroll
        self.halfRate = input == .pieces && config.frameRate != 15 ? halfRate : .no
        rows = GrowingTable(directory.appendingPathComponent("odometry.csv"))
        imuRows = GrowingTable(directory.appendingPathComponent("imu.csv"))
        guidance = GrowingTable(directory.appendingPathComponent("guidance.csv"))
        if cfg.wholeFit && cfg.wholeFitDepth { failure = "the LiDAR term reads depth pictures that are still being written" }
        if input == .cameraFrames && cfg.scaledDecode { failure = "small pictures from the decoder need the stored video" }
        if cfg.dumpTracks != nil || cfg.everyNth > 0 { failure = "a setting for checks" }
    }

    /// Starts the worker thread, at low priority (lower still in low power mode).
    func start() {
        let worker = Thread { [weak self] in self?.run() }
        worker.qualityOfService = lowPower ? .background : .utility
        worker.stackSize = 4 << 20
        worker.name = "\(MethodNames.own) during the recording"
        thread = worker
        worker.start()
    }

    // MARK: From the recorder

    /// A piece of the video is closed (VideoEncoder, on its queue).
    func pieceClosed(_ piece: VideoPiece) {
        lock.lock(); closed.append(piece); lock.unlock()
        wake.signal()
    }

    /// The video is complete: the last piece closed and the pieces joined into rgb.mp4.
    func videoJoined(_ joined: VideoJoin) {
        lock.lock(); piecesFinished = true; join = joined; lock.unlock()
        wake.signal()
    }

    /// Whether the lane will want the camera frame of time stamp `time`, saved by the recorder
    /// (main thread): it takes frames by their time, as the pass does over the saved rows.
    func wantsCameraFrame(time: Double) -> Bool {
        lock.lock(); defer { lock.unlock() }
        saved.append(time)
        if saved.count > 240 { saved.removeFirst(saved.count - 180) }
        guard time - chain >= 0.8 / cfg.frameRate else { return false }
        chain = time
        return true
    }

    /// A camera picture made into the lane's working image (`TrackFrame(camera:)`); left out if
    /// too many wait or the work is paused.
    func add(picture: TrackFrame, time: Double) {
        lock.lock(); defer { lock.unlock() }
        if pictures.count >= 60 || (paused && stoppedAt == nil) { leftOut += 1; return }
        pictures[time] = picture
    }

    /// The recording stopped and its files (rows, IMU) are complete; the pieces still come.
    func stop(pressure: RecorderPressure) {
        lock.lock()
        stoppedAt = Markers.now
        stopPressure = pressure
        if input == .cameraFrames { piecesFinished = true }
        lock.unlock()
        wake.signal()
    }

    /// The recording's page closes before the lane was taken: the work stops.
    func cancel() {
        lock.lock(); cancelled = true; lock.unlock()
        wake.signal()
    }

    /// The camera delay of this recording once it can be told from the tracks so far, and from
    /// how many seconds of frames; asking starts the estimates (`DuringRecordingOrbSlam`).
    func cameraDelay() -> (delay: Double, seconds: Double)? {
        lock.lock(); defer { lock.unlock() }
        delayWanted = true
        return delayFound
    }

    /// ORB-SLAM3 started (or will not): no more estimates. Each runs over all tracks so far, so
    /// on a recording whose delay is never trusted they would cost more and more while recording.
    func cameraDelayNotWanted() {
        lock.lock(); delayWanted = false; lock.unlock()
    }

    // MARK: The worker

    private var isCancelled: Bool { lock.lock(); defer { lock.unlock() }; return cancelled }
    private var stopTime: Double? { lock.lock(); defer { lock.unlock() }; return stoppedAt }
    /// When the recording stopped, on `Markers.now`'s clock; nil while it goes on.
    var stoppedTime: Double? { stopTime }

    private func run() {
        defer {
            if input == .pieces && DuringRecording.donePieces(directory) { VideoEncoder.removeJoinedPieces(in: directory) }
            lock.lock(); isDone = true; lock.unlock()
            finished.signal()
        }
        do { try work() } catch {
            if failure == nil { failure = "\(error)" }
        }
    }

    /// Waits for something new: a piece, rows, or the stop.
    private func idle() {
        _ = wake.wait(timeout: .now() + 0.1)
        noteStop()
    }

    /// At the first look after the stop: what was done by then, and from now on what is left
    /// at the priority of someone waiting for it.
    private func noteStop() {
        guard stopTime != nil, atStop == nil else { return }
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0)
        // What is left, with the cores the recording no longer needs (the same tracks).
        lane?.tracker.parallel = true
        half?.tracker.parallel = true
        rows.refresh(done: true)
        atStop = (piecesDone, input == .pieces ? picturesDone : nextRow, rows.rows)
        if half != nil { halfAtStop = halfPictures }
    }

    /// Takes the IMU rows written since, and gives the lane the samples now safe to use: those
    /// the newest leads by `imuMargin` (all of them once the file is complete), sorted, each
    /// time once, as `mergedImu` takes them.
    private func refreshImu() {
        let before = imuRows.rows
        imuRows.refresh(done: stopTime != nil)
        if stopTime != nil { imuComplete = true }
        if imuRows.rows > before, let tt = imuRows.column("timestamp"), let ax = imuRows.column("a_x"), let ay = imuRows.column("a_y"),
           let az = imuRows.column("a_z"), let gx = imuRows.column("alpha_x"), let gy = imuRows.column("alpha_y"),
           let gz = imuRows.column("alpha_z") {
            for i in before..<tt.count where tt[i].isFinite {
                pending.append((tt[i], V3(ax[i], ay[i], az[i]), V3(gx[i], gy[i], gz[i])))
                newest = max(newest, tt[i])
            }
        }
        guard let lane = lane, !pending.isEmpty else { return }
        pending.sort { $0.t < $1.t }
        let cut = imuComplete ? Double.infinity : newest - DuringRecordingTracker.imuMargin
        let n = pending.firstIndex { $0.t >= cut } ?? pending.count
        guard n > 0 else { return }
        var out: [(t: Double, a: V3, w: V3)] = []
        var last = lane.imuT.last ?? -Double.infinity
        for sample in pending[0..<n] {
            if sample.t > last { out.append(sample); last = sample.t }
            else if sample.t < last && failure == nil { failure = "an IMU sample came later than \(DuringRecordingTracker.imuMargin) s" }
        }
        pending.removeFirst(n)
        lane.extendImu(out[...])
        half?.extendImu(out[...])
    }

    /// Whether everything the tracker reads for a picture at `time` is final: the gyro to 0.2 s
    /// after it and the IMU's end well past it (`TrackingLane.chooses`).
    private func imuReady(past time: Double) -> Bool {
        // `chooses` reads the first and the last sample; the pass needs 10 (`imuMissing`).
        guard let lane = lane, lane.imuT.count >= 10, let last = lane.imuT.last else { return false }
        return imuComplete || last > time + 0.2 + 0.01
    }

    /// The recording is complete with fewer IMU samples than the pass takes: nothing to track.
    private var imuMissing: Bool { imuComplete && (lane?.imuT.count ?? 0) < 10 }

    /// Pauses while the recorder struggled in the last seconds or the phone is hot; only
    /// before the stop.
    private func pauseIfNeeded() {
        let now = Markers.now
        var reason: String?
        if let p = pressure?() {
            if p.dropped > lastPressure.dropped { reason = "the recorder left out frames" }
            else if p.writerWaited - lastPressure.writerWaited > 0.05 { reason = "the video's writer waited" }
            lastPressure = p
        }
        let state = PassTiming.thermal()
        if ["serious", "critical"].contains(state) { reason = "the phone is " + state }
        let order = ["nominal", "fair", "serious", "critical"]
        if (order.firstIndex(of: state) ?? 0) > (order.firstIndex(of: thermal.highest) ?? 0) { thermal.highest = state }
        #if os(iOS)
        let free = Double(os_proc_available_memory()) / 1e6
        if free > 0 { freeLowest = min(freeLowest, free) }   // 0 where it is not known (a Mac)
        #endif
        if let r = reason {
            if now >= pausedUntil { pauses += 1; pauseReasons[r, default: 0] += 1 }
            pausedUntil = state == "critical" ? .infinity : now + 3
        }
        guard now < pausedUntil, stopTime == nil else { return }
        lock.lock(); paused = true; lock.unlock()
        let pauseStarted = Markers.now
        Markers.interval("paused", in: Markers.live) {
            while Markers.now < pausedUntil && stopTime == nil && !isCancelled { _ = wake.wait(timeout: .now() + 0.2) }
        }
        pausedSeconds += Markers.now - pauseStarted
        lock.lock(); paused = false; lock.unlock()
    }

    private func work() throws {
        // The start: the first row of the recording, and the pieces from before it moved in.
        let fm = FileManager.default
        let partial = directory.appendingPathComponent("preroll.partial").path
        let moved = directory.appendingPathComponent("preroll").path
        let waitedFrom = Markers.now
        while !isCancelled {
            rows.refresh(done: stopTime != nil)
            let prerollIn = !cfg.usePreroll || !expectsPreroll || (fm.fileExists(atPath: moved) && !fm.fileExists(atPath: partial))
            if rows.rows > 0 && (prerollIn || Markers.now - waitedFrom > 20) { break }
            if stopTime != nil && rows.rows == 0 { throw RecordingPassError.tooShort }
            idle()
        }
        if isCancelled || failure != nil { return }
        let lane = TrackingLane(config: cfg, kept: [], directory: directory, fx: .nan, fy: .nan, cx: .nan, cy: .nan)
        lane.tracker.markers = Markers.live
        lane.times = times
        self.lane = lane
        if halfRate == .fromStart { startHalf(lane) }
        if cfg.usePreroll, let first = rows.column("timestamp")?.first {
            preroll = prerollParts(of: directory, before: first, wait: 0)
        }
        // The IMU in the order `mergedImu` takes it: the pieces' tables first, then the recording's.
        for table in preroll.map({ $0.imu }) {
            guard let tt = table["timestamp"], let ax = table["a_x"], let ay = table["a_y"], let az = table["a_z"],
                  let gx = table["alpha_x"], let gy = table["alpha_y"], let gz = table["alpha_z"] else { continue }
            for i in 0..<tt.count where tt[i].isFinite {
                pending.append((tt[i], V3(ax[i], ay[i], az[i]), V3(gx[i], gy[i], gz[i])))
                newest = max(newest, tt[i])
            }
        }
        let size = cfg.scaledDecode ? cfg.tracker.workingHeight : 0
        // The pieces from before the recording, from their files, as the pass reads them.
        for part in preroll {
            while !isCancelled && !imuReady(past: part.frameT.last ?? 0) {
                refreshImu()
                if imuMissing { throw RecordingPassError.missing("imu.csv") }
                if !imuReady(past: part.frameT.last ?? 0) { idle() }
            }
            if isCancelled { return }
            let asset = AVURLAsset(url: part.video)
            if half != nil { halfPreroll += 1 }
            guard let track = asset.tracks(withMediaType: .video).first else { continue }
            lane.begin(part, track: track, cameraRows: Double(cameraRows))
            half?.begin(part, track: track, cameraRows: Double(cameraRows))
            let tic = Markers.now
            _ = try trackPart(asset: asset, track: track, lanes: [lane] + (half.map { [$0] } ?? []), size: size, recording: false, times: times)
            busy += Markers.now - tic
        }
        lane.beginGrowing(rows.table)
        if let h = half { h.beginGrowing(rows.table); halfGrowing = true }
        if input == .cameraFrames { reseed() }
        // The recording, as it is written.
        while !isCancelled && failure == nil {
            noteStop()
            rows.refresh(done: stopTime != nil)
            refreshImu()
            if imuMissing { throw RecordingPassError.missing("imu.csv") }
            lane.grow(rows.table)
            if halfGrowing { half?.grow(rows.table) }
            lookForDim(lane)
            var advanced = input == .pieces ? try trackPieces(lane, size: size) : trackCameraFrames(lane)
            if advanced { estimateDelay(lane) }
            // The lane at every second picture catches up when the other has nothing to do.
            if !advanced && half != nil { advanced = try catchUpHalf(size: size) }
            if let stopped = stopTime, imuComplete {
                lock.lock(); let last = piecesFinished, waiting = closed.count - piecesDone; lock.unlock()
                let halfDone = half == nil || (halfGrowing && halfPieces == piecesDone)
                if input == .cameraFrames ? nextRow >= rows.rows : (last && waiting == 0 && halfDone) {
                    backlogDoneAt = Markers.now
                    break
                }
                if !advanced && waiting == 0 && Markers.now - stopped > 60 {
                    failure = "the video was not completed within 60 s of the stop"
                }
            }
            if !advanced { idle() }
            pauseIfNeeded()
        }
    }

    /// The camera delay from the tracks so far, if asked for (`cameraDelay`).
    private func estimateDelay(_ lane: TrackingLane) {
        lock.lock(); let wanted = delayWanted && delayFound == nil; lock.unlock()
        guard wanted, lane.t.count > lane.firstRecorded, lane.t[lane.t.count - 1] - lane.t[lane.firstRecorded] >= delayNextTry else { return }
        let seconds = lane.t[lane.t.count - 1] - lane.t[lane.firstRecorded]
        delayNextTry = seconds + 2
        let e = lane.delayEstimate()
        if let e = e, e.trusted, let before = delayBefore, abs(e.delay - before) <= 0.001 {
            lock.lock(); delayFound = (e.delay, seconds); lock.unlock()
        }
        delayBefore = e.flatMap { $0.trusted ? $0.delay : nil }
    }

    /// The lane at every second picture, made with the IMU so far (`HalfRate`).
    private func startHalf(_ lane: TrackingLane) {
        var c = cfg
        c.frameRate = 15
        let h = TrackingLane(config: c, kept: lane.kept, directory: directory, fx: .nan, fy: .nan, cx: .nan, cy: .nan)
        h.tracker.markers = Markers.live
        h.times = times
        half = h
        halfFrom = lane.frameT.last.map { $0 - (lane.frameT.first ?? $0) } ?? 0
    }

    /// `HalfRate.whenDim`: every 2 s while recording, whether guidance.csv so far calls for the lane
    /// at every second picture as the pass would (`Tuning.dimStretches`, `Tuning.dimShare`).
    private func lookForDim(_ lane: TrackingLane) {
        guard halfRate == .whenDim, half == nil, stopTime == nil, Markers.now >= nextDimLook else { return }
        nextDimLook = Markers.now + 2
        guidance.refresh()
        let table = guidance.table
        if (Tuning.dimShare(table) ?? 0) > 0.2 || !Tuning.dimStretches(table).isEmpty { startHalf(lane) }
    }

    /// One step of the lane at every second picture towards the other: a piece from before the
    /// recording, or one of the recording's the other has read. Whether it moved.
    private func catchUpHalf(size: Int) throws -> Bool {
        guard let h = half else { return false }
        if halfPreroll < preroll.count {
            let part = preroll[halfPreroll]
            halfPreroll += 1
            let asset = AVURLAsset(url: part.video)
            guard let track = asset.tracks(withMediaType: .video).first else { return true }
            h.begin(part, track: track, cameraRows: Double(cameraRows))
            let tic = Markers.now
            _ = try trackPart(asset: asset, track: track, lanes: [h], size: size, recording: false, times: times)
            busy += Markers.now - tic
            return true
        }
        if !halfGrowing { h.beginGrowing(rows.table); halfGrowing = true }
        guard halfPieces < piecesDone else { return false }
        lock.lock(); let p = closed[halfPieces]; lock.unlock()
        if p.frames == 0 { halfPieces += 1; return true }
        let asset = AVURLAsset(url: p.url)
        guard let track = asset.tracks(withMediaType: .video).first else { failure = "piece \(p.index) has no video track"; return false }
        let tic = Markers.now
        let before = times.framesDecoded
        try Markers.interval("during: piece", in: Markers.live) {
            _ = try trackPart(asset: asset, track: track, lanes: [h], size: size, recording: true, firstIndex: halfPictures, times: times)
        }
        busy += Markers.now - tic
        halfPictures += times.framesDecoded - before
        halfPieces += 1
        return true
    }

    /// The closed pieces whose rows and IMU are all there, in order. Whether one was tracked.
    /// The lane at every second picture reads along once it is at the same piece.
    private func trackPieces(_ lane: TrackingLane, size: Int) throws -> Bool {
        lock.lock()
        let piece = piecesDone < closed.count ? closed[piecesDone] : nil
        lock.unlock()
        guard let p = piece, let tt = rows.column("timestamp") else { return false }
        let along = halfGrowing && halfPieces == piecesDone ? half : nil
        if p.frames == 0 { piecesDone += 1; if along != nil { halfPieces += 1 }; return true }   // no picture went in (the join leaves it out too)
        let lastRow = picturesDone + p.frames - 1
        guard lastRow < tt.count, imuReady(past: tt[lastRow]) else { return false }
        let asset = AVURLAsset(url: p.url)
        guard let track = asset.tracks(withMediaType: .video).first else { failure = "piece \(p.index) has no video track"; return false }
        if firstVideoFrameLost(track) { failure = "the first picture of piece \(p.index) cannot be read"; return false }
        if Int(abs(track.naturalSize.height)) != cameraRows { failure = "piece \(p.index) is not of the camera's size"; return false }
        let tic = Markers.now
        let before = times.framesDecoded
        try Markers.interval("during: piece", in: Markers.live) {
            _ = try trackPart(asset: asset, track: track, lanes: [lane] + (along.map { [$0] } ?? []), size: size, recording: true,
                              firstIndex: picturesDone, times: times)
        }
        busy += Markers.now - tic
        picturesDone += times.framesDecoded - before
        piecesDone += 1
        if along != nil { halfPieces = piecesDone; halfPictures = picturesDone }
        lock.lock(); progressShare = Double(picturesDone) / Double(max(rows.rows, 1)); lock.unlock()
        return true
    }

    /// The camera pictures of the rows whose IMU is there, in order. Whether one was taken.
    private func trackCameraFrames(_ lane: TrackingLane) -> Bool {
        var advanced = false
        while nextRow < lane.frameT.count && imuReady(past: lane.frameT[nextRow]) && !isCancelled {
            let i = nextRow
            nextRow += 1
            advanced = true
            times.framesDecoded += 1
            guard lane.chooses(i) else { continue }
            chosen += 1
            let time = lane.frameT[i]
            lock.lock()
            let picture = pictures.removeValue(forKey: time)
            for old in pictures.keys where old < time { pictures.removeValue(forKey: old) }
            lock.unlock()
            if picture == nil { missing += 1; reseed() }
            let tic = Markers.now
            Markers.measure("tracker frame", into: &lane.trackerSeconds, in: Markers.live) { lane.take(i, picture: picture) }
            busy += Markers.now - tic
            if i % 30 == 0 { lock.lock(); progressShare = Double(nextRow) / Double(max(rows.rows, 1)); lock.unlock() }
        }
        return advanced
    }

    /// The camera side's choice of frames brought back in step with the lane's: from the last
    /// frame the lane chose, over the frames saved since.
    private func reseed() {
        guard let lane = lane else { return }
        lock.lock()
        chain = lane.lastChosen
        for time in saved where time > lane.lastChosen && time - chain >= 0.8 / cfg.frameRate { chain = time }
        lock.unlock()
    }

    // MARK: At the end

    /// Waits for the work left after the stop and checks the lane against the complete
    /// recording. Returns it if it is the pass's own tracking (or, for camera frames, close
    /// enough by its rules), and what happened for timing.json. `progress` gets the share
    /// done and returns false to stop.
    func finish(progress: ((Double) -> Bool)? = nil) -> (lane: TrackingLane?, info: [String: Any]) {
        while finished.wait(timeout: .now() + 0.25) == .timedOut {
            lock.lock(); let share = progressShare; lock.unlock()
            if let report = progress, !report(share) { cancel() }
        }
        finished.signal()   // a second call returns at once
        lock.lock()
        let joined = join, stopped = stoppedAt ?? Markers.now, pressure = stopPressure, out = leftOut
        lock.unlock()
        var why = failure
        var halfWhy: String?
        halfLane = nil
        if isCancelled && why == nil { why = "stopped" }
        if let lane = lane, why == nil {
            if input == .pieces, joined?.checked != true { why = "the pieces were not joined: " + (joined?.failure ?? "no join") }
            if input == .pieces, let j = joined, j.checked, j.frames != picturesDone { why = "\(picturesDone) pictures read from the pieces, \(j.frames) in the video" }
            if lane.medianFrames > 0 { why = "\(lane.medianFrames) rows without their own intrinsics" }
            if cfg.tracker.metal && lane.tracker.path.contains("failed") { why = "the GPU failed: " + lane.tracker.path }
            if input == .cameraFrames && Double(missing) > DuringRecordingTracker.missingAllowed * Double(max(chosen, 1)) {
                why = "\(missing) of \(chosen) camera pictures missing"
            }
            // The IMU and the pieces from before the recording as the pass reads them, now that all is written.
            let now = cfg.usePreroll ? prerollParts(of: directory, before: rows.column("timestamp")?.first ?? 0, wait: 0) : []
            if now.map({ $0.video.path }) != preroll.map({ $0.video.path }) || now.map({ $0.frameT.count }) != preroll.map({ $0.frameT.count }) {
                why = "the pieces from before the recording changed"
            }
            let all = mergedImu(now.map { $0.imu } + [readNumberTable(directory.appendingPathComponent("imu.csv"))])
            func bits(_ s: (t: Double, a: V3, w: V3)) -> [UInt64] { [s.t, s.a.x, s.a.y, s.a.z, s.w.x, s.w.y, s.w.z].map { $0.bitPattern } }
            let same = lane.kept.count <= all.count && zip(lane.kept, all).allSatisfy { bits($0) == bits($1) }
            if !same { why = "the IMU read while recording differs from the file" }
            if why == nil { lane.replaceImu(all) }
            // The lane at every second picture: only with the other, every piece read, and its own checks.
            if let h = half, why == nil {
                var hw: String?
                if !halfGrowing || halfPieces != piecesDone || halfPictures != picturesDone { hw = "it had not caught up" }
                if h.medianFrames > 0 { hw = "\(h.medianFrames) rows without their own intrinsics" }
                if cfg.tracker.metal && h.tracker.path.contains("failed") { hw = "the GPU failed: " + h.tracker.path }
                if !(h.kept.count <= all.count && zip(h.kept, all).allSatisfy { bits($0) == bits($1) }) { hw = "the IMU read while recording differs from the file" }
                if hw == nil { h.replaceImu(all); halfLane = h }
                halfWhy = hw
            }
        } else if why == nil { why = "nothing was tracked" }
        let stopToDone = (backlogDoneAt ?? Markers.now) - stopped
        if let lane = lane {
            lane.trackSeconds = busy
            lane.firstFrameLost = false
            times.wall = busy
        }
        if let h = half { h.trackSeconds = busy; h.firstFrameLost = false }
        var info: [String: Any] = [
            "input": input.rawValue, "used": why == nil, "tracking_s": busy, "low_power_mode": lowPower,
            "frames_total": rows.rows, "frames_done_before_stop": atStop?.frames ?? 0,
            "backlog_at_stop": ["frames": rows.rows - (atStop?.frames ?? 0),
                                "video_s": backlogSeconds(from: atStop?.frames ?? 0)],
            "stop_to_backlog_done_s": stopToDone,
            "recorder_dropped_frames": pressure.dropped, "writer_waited_s": pressure.writerWaited,
            "skipped_depth_frames": pressure.skippedDepth,
            "pauses": ["count": pauses, "s": pausedSeconds, "reasons": pauseReasons],
            "thermal": ["at_start": thermal.start, "highest": thermal.highest, "at_stop": PassTiming.thermal()],
            "started_s_before_stop": stopped - started,
        ]
        if let w = why { info["not_used_because"] = w }
        if freeLowest.isFinite { info["free_memory_lowest_mb"] = freeLowest }
        if let h = half {
            var about: [String: Any] = ["started_s_into_recording": halfFrom ?? 0, "frames": h.t.count,
                                        "frames_done_before_stop": halfAtStop ?? 0, "usable": halfLane != nil]
            if let w = halfWhy ?? why { about["not_usable_because"] = w }
            info["half_rate_lane"] = about
        }
        if input == .pieces {
            lock.lock(); let n = closed.count; lock.unlock()
            info["piece_s"] = DuringRecordingTracker.pieceSeconds
            info["pieces"] = n
            info["pieces_done_before_stop"] = atStop?.pieces ?? 0
            if var b = info["backlog_at_stop"] as? [String: Any] { b["pieces"] = n - (atStop?.pieces ?? 0); info["backlog_at_stop"] = b }
            if let j = joined { info["join"] = j.json }
        } else {
            info["camera_frames_chosen"] = chosen
            info["camera_frames_missing"] = missing
            info["camera_frames_left_out"] = out
        }
        let frameT = rows.column("timestamp") ?? []
        if frameT.count > 2 {
            let steps = zip(frameT.dropFirst(), frameT).map { $0 - $1 }.filter { $0.isFinite }
            let typical = median(steps)
            info["camera_gaps"] = steps.filter { $0 > 1.5 * typical }.count
        }
        if let hints = readNumberTable(directory.appendingPathComponent("guidance.csv"))["timestamp"], hints.count > 1,
           let a = hints.first, let b = hints.last, b > a {
            info["live_preview_fps"] = Double(hints.count - 1) / (b - a)
        }
        return (why == nil ? lane : nil, info)
    }

    /// s of the recording in the rows from `row` on.
    private func backlogSeconds(from row: Int) -> Double {
        guard let tt = rows.column("timestamp"), row < tt.count, let last = tt.last else { return 0 }
        return last - tt[row]
    }
}

extension GrowingTable {
    func column(_ name: String) -> [Double]? { names.firstIndex(of: name).map { columns[$0] } }
}

/// What follows the recordings being made (`DuringWork`), by folder, from the record button
/// until the pass takes it or the recording's page closes; and how many still read the video's
/// pieces (the last one deletes them once they are joined).
enum DuringRecording {
    private static let lock = NSLock()
    private static var trackers: [String: [DuringWork]] = [:]
    private static var pieceReaders: [String: Int] = [:]

    static func add(_ work: DuringWork) {
        let key = work.directory.standardizedFileURL.path
        lock.lock()
        trackers[key, default: []].append(work)
        if work.input == .pieces { pieceReaders[key, default: 0] += 1 }
        lock.unlock()
    }

    private static func take(_ directory: URL, where match: (DuringWork) -> Bool) -> DuringWork? {
        lock.lock(); defer { lock.unlock() }
        let key = directory.standardizedFileURL.path
        guard let i = trackers[key]?.firstIndex(where: match) else { return nil }
        return trackers[key]!.remove(at: i)
    }

    /// Our own method's tracker of `directory` with this input, taken out of the list.
    static func take(_ directory: URL, input: DuringInput) -> DuringRecordingTracker? {
        take(directory) { $0 is DuringRecordingTracker && $0.input == input } as? DuringRecordingTracker
    }

    #if !STORE_BUILD
    /// ORB-SLAM3 following `directory`, taken out of the list.
    static func takeOrbSlam(_ directory: URL) -> DuringRecordingOrbSlam? {
        take(directory) { $0 is DuringRecordingOrbSlam } as? DuringRecordingOrbSlam
    }
    #endif

    /// Whether something still follows `directory` or reads its pieces.
    static func holds(_ directory: URL) -> Bool {
        let key = directory.standardizedFileURL.path
        lock.lock(); defer { lock.unlock() }
        return !(trackers[key] ?? []).isEmpty || (pieceReaders[key] ?? 0) > 0
    }

    /// Whether something still reads the pieces of `directory`.
    static func readsPieces(_ directory: URL) -> Bool {
        let key = directory.standardizedFileURL.path
        lock.lock(); defer { lock.unlock() }
        return (pieceReaders[key] ?? 0) > 0
    }

    /// A reader of the pieces of `directory` is done with them; true if it was the last.
    static func donePieces(_ directory: URL) -> Bool {
        let key = directory.standardizedFileURL.path
        lock.lock(); defer { lock.unlock() }
        let left = (pieceReaders[key] ?? 1) - 1
        pieceReaders[key] = left > 0 ? left : nil
        return left <= 0
    }

    /// The recording's page closed: what was not taken stops.
    static func cancel(_ directory: URL) {
        lock.lock()
        let left = trackers.removeValue(forKey: directory.standardizedFileURL.path) ?? []
        lock.unlock()
        for t in left { t.cancel() }
    }
}
