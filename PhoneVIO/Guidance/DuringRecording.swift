//
//  DuringRecording.swift
//  PhoneVIO
//
//  Our VIO's tracking while recording (`DuringRecordingTracker`), and the trackers of the
//  recordings being made (`DuringRecording`). The pass after a recording is Our VIO's
//  (OurVIO/RecordingPass.swift), read by Guidance/RecordingReader.swift; with this it only does
//  what needs the whole recording (the camera delay, the odometry, the fit, loop closing).
//

import Foundation
import AVFoundation
import simd
import os

/// Our VIO's tracking while recording: a lane with the pass's own config, fed in order from the
/// recording as it is written (the video in pieces, VideoEncoder.swift; the rows and the IMU as
/// text from the growing files), at low priority and paused while the video's writer waits or
/// the phone is hot, so that the recording never waits for it. At the stop it takes what is
/// left at the priority of someone waiting; the pass (`RecordingPassRunner`) then takes the
/// lane in place of reading the video again.
///
/// The lane is the pass's own, to the bit: the same pictures (the join copies the pieces'
/// samples and is checked sample by sample), the rows and the IMU read with the pass's parser,
/// and a picture taken only once the IMU reaches past what the tracker reads for it (the gyro
/// to 0.2 s after the picture). What cannot be known while recording is checked at the end: the
/// IMU against the complete files bit for bit, the pieces from before the recording, every row
/// with its own intrinsics. If anything differs, the lane is not used and the pass tracks the
/// video as without this.
///
/// A second lane at every second picture follows once guidance.csv so far has a dim stretch or
/// is a fifth dim (the rule of the two rates joined by the light, RateJoin.swift): the second
/// run of a recording dim in places, or the only run of a dim one. It reads the same pieces in
/// the same order from the first one on (the pieces stay on disk until the end), so it is the
/// pass's own as well.
final class DuringRecordingTracker {
    static let pieceSeconds = 2.0          // length of the video's pieces
    static let imuMargin = 0.5             // s: IMU rows may come this much out of time order

    let directory: URL
    let cfg: RecordingPassConfig
    let cameraRows: Int                    // the video's height
    let expectsPreroll: Bool               // pieces from before the recording are being moved in
    let lowPower = ProcessInfo.processInfo.isLowPowerModeEnabled
    /// s the video's writer waited so far (VideoEncoder.writerWaited), read between pieces.
    var writerWaited: (() -> Double)?

    private let lock = NSLock()
    private let wake = DispatchSemaphore(value: 0)
    private let finished = DispatchSemaphore(value: 0)
    // under lock
    private var closed: [VideoPiece] = []
    private var piecesFinished = false
    private var join: VideoJoin?
    private var stoppedAt: Double?
    private var cancelled = false
    private var progressShare = 0.0
    // the worker's own
    private var lane: TrackingLane?
    private var failure: String?
    private let rows: GrowingTable
    private let imuRows: GrowingTable
    private let guidance: GrowingTable
    private var pending: [(t: Double, a: V3, w: V3)] = []
    private var newest = -Double.infinity
    private var imuComplete = false
    private var preroll: [RecordingPart] = []
    private var piecesDone = 0, picturesDone = 0
    private var busy = 0.0                 // s the worker was at work
    private var atStop: (pieces: Int, frames: Int)?
    private var backlogDoneAt: Double?
    private var pauses = 0, pausedSeconds = 0.0, pauseReasons: [String: Int] = [:]
    private var lastWaited = 0.0, pausedUntil = 0.0
    private var thermalHighest = ProcessInfo.processInfo.thermalState
    private var freeLowest = Double.infinity
    // The lane at every second picture: how far it is in the pieces from before the recording
    // and in the recording's, and since when it runs.
    private var half: TrackingLane?
    private var halfPreroll = 0, halfGrowing = false, halfPieces = 0, halfPictures = 0
    private var halfFrom: Double?
    private var nextDimLook = 0.0
    /// After `finish`: the lane at every second picture, if it can stand for the pass's.
    private(set) var halfLane: TrackingLane?
    private let started = DuringRecordingTracker.now

    static var now: Double { ProcessInfo.processInfo.systemUptime }

    init(directory: URL, config: RecordingPassConfig, cameraRows: Int, expectsPreroll: Bool) {
        self.directory = directory
        self.cfg = config
        self.cameraRows = cameraRows
        self.expectsPreroll = expectsPreroll
        rows = GrowingTable(directory.appendingPathComponent("odometry.csv"))
        imuRows = GrowingTable(directory.appendingPathComponent("imu.csv"))
        guidance = GrowingTable(directory.appendingPathComponent("guidance.csv"))
    }

    /// Starts the worker thread, at low priority (lower still in low power mode).
    func start() {
        let worker = Thread { [weak self] in self?.run() }
        worker.qualityOfService = lowPower ? .background : .utility
        worker.stackSize = 4 << 20
        worker.name = "\(OurVIOName.own) during the recording"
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

    /// The recording stopped and its files (rows, IMU) are complete; the pieces still come.
    func stop() {
        lock.lock(); stoppedAt = DuringRecordingTracker.now; lock.unlock()
        wake.signal()
    }

    /// The recording's page closes (or the recording is deleted) before the lane was taken: the work stops.
    func cancel() {
        lock.lock(); cancelled = true; lock.unlock()
        wake.signal()
    }

    // MARK: The worker

    private var isCancelled: Bool { lock.lock(); defer { lock.unlock() }; return cancelled }
    private var stopTime: Double? { lock.lock(); defer { lock.unlock() }; return stoppedAt }

    private func run() {
        defer {
            if DuringRecording.donePieces(directory) { VideoEncoder.removeJoinedPieces(in: directory) }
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

    /// At the first look after the stop: what was done by then, and from now on what is left at
    /// the priority of someone waiting for it, with the cores the recording no longer needs.
    private func noteStop() {
        guard stopTime != nil, atStop == nil else { return }
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0)
        lane?.tracker.parallel = true   // the same tracks, sooner (`LiveTracker.parallel`)
        half?.tracker.parallel = true
        atStop = (piecesDone, picturesDone)
    }

    /// Takes the IMU rows written since, and gives the lanes the samples now safe to use: those
    /// the newest leads by `imuMargin` (all of them once the file is complete), sorted, each time
    /// once, as `mergedImu` takes them.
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
        guard let lane = lane, lane.imuT.count >= 10, let last = lane.imuT.last else { return false }
        return imuComplete || last > time + 0.2 + 0.01
    }

    /// The recording is complete with fewer IMU samples than the pass takes: nothing to track.
    private var imuMissing: Bool { imuComplete && (lane?.imuT.count ?? 0) < 10 }

    /// Pauses for 3 s after the video's writer waited, and while the phone is hot; only before the stop.
    private func pauseIfNeeded() {
        let now = DuringRecordingTracker.now
        var reason: String?
        if let w = writerWaited?() {
            if w - lastWaited > 0.05 { reason = "the video's writer waited" }
            lastWaited = w
        }
        let state = ProcessInfo.processInfo.thermalState
        if state.rawValue > thermalHighest.rawValue { thermalHighest = state }
        if state == .serious || state == .critical { reason = "the phone is hot" }
        #if os(iOS)
        let free = Double(os_proc_available_memory()) / 1e6
        if free > 0 { freeLowest = min(freeLowest, free) }
        #endif
        if let r = reason {
            if now >= pausedUntil { pauses += 1; pauseReasons[r, default: 0] += 1 }
            pausedUntil = state == .critical ? .infinity : now + 3
        }
        guard now < pausedUntil, stopTime == nil else { return }
        let pauseStarted = now
        while DuringRecordingTracker.now < pausedUntil && stopTime == nil && !isCancelled { _ = wake.wait(timeout: .now() + 0.2) }
        pausedSeconds += DuringRecordingTracker.now - pauseStarted
    }

    private func work() throws {
        // The start: the first row of the recording, and the pieces from before it moved in.
        let fm = FileManager.default
        let partial = directory.appendingPathComponent("preroll.partial").path
        let moved = directory.appendingPathComponent("preroll").path
        let waitedFrom = DuringRecordingTracker.now
        while !isCancelled {
            rows.refresh(done: stopTime != nil)
            let prerollIn = !cfg.usePreroll || !expectsPreroll || (fm.fileExists(atPath: moved) && !fm.fileExists(atPath: partial))
            if rows.rows > 0 && (prerollIn || DuringRecordingTracker.now - waitedFrom > 20) { break }
            if stopTime != nil && rows.rows == 0 { throw RecordingPassError.tooShort }
            idle()
        }
        if isCancelled { return }
        let lane = TrackingLane(config: cfg, kept: [], fx: .nan, fy: .nan, cx: .nan, cy: .nan)
        lane.tracker.markers = Markers.live
        self.lane = lane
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
            lane.begin(part, videoRows: Double(abs(track.naturalSize.height)), firstFrameLost: firstVideoFrameLost(track),
                       cameraRows: Double(cameraRows))
            let tic = DuringRecordingTracker.now
            _ = try trackPart(asset: asset, track: track, lanes: [lane], recording: false)
            busy += DuringRecordingTracker.now - tic
        }
        lane.beginGrowing(rows.table)
        // The recording, as it is written.
        while !isCancelled && failure == nil {
            noteStop()
            rows.refresh(done: stopTime != nil)
            refreshImu()
            if imuMissing { throw RecordingPassError.missing("imu.csv") }
            lane.grow(rows.table)
            if halfGrowing { half?.grow(rows.table) }
            lookForDim(lane)
            var advanced = try trackPieces(lane)
            // The lane at every second picture catches up when the other has nothing to do.
            if !advanced && half != nil { advanced = try catchUpHalf() }
            if let stopped = stopTime, imuComplete {
                lock.lock(); let last = piecesFinished, waiting = closed.count - piecesDone; lock.unlock()
                let halfDone = half == nil || (halfGrowing && halfPieces == piecesDone)
                if last && waiting == 0 && halfDone {
                    backlogDoneAt = DuringRecordingTracker.now
                    break
                }
                if !advanced && waiting == 0 && DuringRecordingTracker.now - stopped > 60 {
                    failure = "the video was not completed within 60 s of the stop"
                }
            }
            if !advanced { idle() }
            pauseIfNeeded()
        }
    }

    /// Every 2 s while recording: whether guidance.csv so far calls for the lane at every second
    /// picture, by the rule of the two rates (`RateJoin.dimStretches`, `RateJoin.dimShare`).
    private func lookForDim(_ lane: TrackingLane) {
        guard half == nil, stopTime == nil, DuringRecordingTracker.now >= nextDimLook else { return }
        nextDimLook = DuringRecordingTracker.now + 2
        guidance.refresh()
        let table = guidance.table
        guard (RateJoin.dimShare(table) ?? 0) > 0.2 || !RateJoin.dimStretches(table).isEmpty else { return }
        var c = cfg
        c.frameRate = 15
        let h = TrackingLane(config: c, kept: lane.kept, fx: .nan, fy: .nan, cx: .nan, cy: .nan)
        h.tracker.markers = Markers.live
        half = h
        halfFrom = lane.frameT.last.map { $0 - (lane.frameT.first ?? $0) } ?? 0
    }

    /// One step of the lane at every second picture towards the other: a piece from before the
    /// recording, or one of the recording's the other has read. Whether it moved.
    private func catchUpHalf() throws -> Bool {
        guard let h = half else { return false }
        if halfPreroll < preroll.count {
            let part = preroll[halfPreroll]
            halfPreroll += 1
            let asset = AVURLAsset(url: part.video)
            guard let track = asset.tracks(withMediaType: .video).first else { return true }
            h.begin(part, videoRows: Double(abs(track.naturalSize.height)), firstFrameLost: firstVideoFrameLost(track),
                    cameraRows: Double(cameraRows))
            let tic = DuringRecordingTracker.now
            _ = try trackPart(asset: asset, track: track, lanes: [h], recording: false)
            busy += DuringRecordingTracker.now - tic
            return true
        }
        if !halfGrowing { h.beginGrowing(rows.table); halfGrowing = true }
        guard halfPieces < piecesDone else { return false }
        lock.lock(); let p = closed[halfPieces]; lock.unlock()
        if p.frames == 0 { halfPieces += 1; return true }
        let asset = AVURLAsset(url: p.url)
        guard let track = asset.tracks(withMediaType: .video).first else { failure = "piece \(p.index) has no video track"; return false }
        let tic = DuringRecordingTracker.now
        _ = try trackPart(asset: asset, track: track, lanes: [h], recording: true, firstIndex: halfPictures)
        busy += DuringRecordingTracker.now - tic
        halfPictures += p.frames
        halfPieces += 1
        return true
    }

    /// The next closed piece, once its rows and IMU are all there. Whether it was tracked. The
    /// lane at every second picture reads along once it is at the same piece.
    private func trackPieces(_ lane: TrackingLane) throws -> Bool {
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
        let tic = DuringRecordingTracker.now
        try Markers.interval("during: piece", in: Markers.live) {
            _ = try trackPart(asset: asset, track: track, lanes: [lane] + (along.map { [$0] } ?? []), recording: true,
                              firstIndex: picturesDone)
        }
        busy += DuringRecordingTracker.now - tic
        picturesDone += p.frames
        piecesDone += 1
        if along != nil { halfPieces = piecesDone; halfPictures = picturesDone }
        lock.lock(); progressShare = Double(picturesDone) / Double(max(rows.rows, 1)); lock.unlock()
        return true
    }

    // MARK: At the end

    /// Waits for the work left after the stop and checks the lane against the complete
    /// recording. Returns it if it is the pass's own tracking, and what happened (for
    /// summary.json). `progress` gets the share done and returns false to stop.
    func finish(progress: ((Double) -> Bool)? = nil) -> (lane: TrackingLane?, info: [String: Any]) {
        while finished.wait(timeout: .now() + 0.25) == .timedOut {
            lock.lock(); let share = progressShare; lock.unlock()
            if let report = progress, !report(share) { cancel() }
        }
        finished.signal()   // a second call returns at once
        lock.lock()
        let joined = join, stopped = stoppedAt ?? DuringRecordingTracker.now
        lock.unlock()
        var why = failure
        var halfWhy: String?
        halfLane = nil
        if isCancelled && why == nil { why = "stopped" }
        if let lane = lane, why == nil {
            if joined?.checked != true { why = "the pieces were not joined: " + (joined?.failure ?? "no join") }
            if let j = joined, j.checked, j.frames != picturesDone { why = "\(picturesDone) pictures read from the pieces, \(j.frames) in the video" }
            if lane.medianFrames > 0 { why = "\(lane.medianFrames) rows without their own intrinsics" }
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
                if !(h.kept.count <= all.count && zip(h.kept, all).allSatisfy { bits($0) == bits($1) }) { hw = "the IMU read while recording differs from the file" }
                if hw == nil { h.replaceImu(all); halfLane = h }
                halfWhy = hw
            }
        } else if why == nil { why = "nothing was tracked" }
        if let lane = lane { lane.trackSeconds = busy; lane.firstFrameLost = false }
        if let h = half { h.trackSeconds = busy; h.firstFrameLost = false }
        let thermal = ["nominal", "fair", "serious", "critical"]
        var info: [String: Any] = [
            "used": why == nil, "tracking_s": busy, "low_power_mode": lowPower,
            "frames_total": rows.rows, "frames_done_before_stop": atStop?.frames ?? 0,
            "stop_to_tracking_done_s": (backlogDoneAt ?? DuringRecordingTracker.now) - stopped,
            "pauses": ["count": pauses, "s": pausedSeconds, "reasons": pauseReasons],
            "thermal_highest": thermal[min(thermalHighest.rawValue, 3)],
            "started_s_before_stop": stopped - started,
        ]
        if let w = why { info["not_used_because"] = w }
        if freeLowest.isFinite { info["free_memory_lowest_mb"] = freeLowest }
        if let h = half {
            var about: [String: Any] = ["started_s_into_recording": halfFrom ?? 0, "frames": h.t.count, "usable": halfLane != nil]
            if let w = halfWhy ?? why { about["not_usable_because"] = w }
            info["half_rate_lane"] = about
        }
        lock.lock(); let n = closed.count; lock.unlock()
        info["piece_s"] = DuringRecordingTracker.pieceSeconds
        info["pieces"] = n
        info["pieces_done_before_stop"] = atStop?.pieces ?? 0
        if let j = joined { info["join"] = j.json }
        return (why == nil ? lane : nil, info)
    }

    /// The lanes the pass can take: the one at every picture and, if it was followed, the one at
    /// every second (`runRecordingPassByTheLight` takes the one made with its own config).
    func lanes(_ lane: TrackingLane?) -> [TrackingLane] {
        guard let lane = lane else { return [] }
        return [lane] + (halfLane.map { [$0] } ?? [])
    }
}

/// The trackers of the recordings being made, by folder, from the record button until the pass
/// takes them or the recording's page closes; and how many still read the video's pieces (the
/// last one deletes them once they are joined).
enum DuringRecording {
    private static let lock = NSLock()
    private static var trackers: [String: DuringRecordingTracker] = [:]
    private static var pieceReaders: [String: Int] = [:]

    static func add(_ tracker: DuringRecordingTracker) {
        let key = tracker.directory.standardizedFileURL.path
        lock.lock()
        trackers[key] = tracker
        pieceReaders[key, default: 0] += 1
        lock.unlock()
    }

    /// The tracker of `directory`, taken out of the list.
    static func take(_ directory: URL) -> DuringRecordingTracker? {
        lock.lock(); defer { lock.unlock() }
        return trackers.removeValue(forKey: directory.standardizedFileURL.path)
    }

    /// Whether something still follows `directory` or reads its pieces.
    static func holds(_ directory: URL) -> Bool {
        let key = directory.standardizedFileURL.path
        lock.lock(); defer { lock.unlock() }
        return trackers[key] != nil || (pieceReaders[key] ?? 0) > 0
    }

    /// A reader of the pieces of `directory` is done with them; true if it was the last.
    static func donePieces(_ directory: URL) -> Bool {
        let key = directory.standardizedFileURL.path
        lock.lock(); defer { lock.unlock() }
        let left = (pieceReaders[key] ?? 1) - 1
        pieceReaders[key] = left > 0 ? left : nil
        return left <= 0
    }

    /// The recording's page closed: a tracker not taken stops.
    static func cancel(_ directory: URL) {
        lock.lock()
        let left = trackers.removeValue(forKey: directory.standardizedFileURL.path)
        lock.unlock()
        left?.cancel()
    }
}
