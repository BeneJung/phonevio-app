//
//  VideoEncoder.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 12/30/20.
//  Copyright © 2020 Stray Robots. All rights reserved.
//
//  With `pieceSeconds` set ("Video in pieces", settings; off unless switched on) the video is
//  written in pieces of a few seconds, rgb.parts/000000.mp4, 000001.mp4, ..., each a small
//  video of its own that can be read as soon as it is closed, so that a method can follow the
//  recording with the very pictures it reads afterwards. At the end the pieces are joined into
//  rgb.mp4 without coding them again and the join is checked sample by sample
//  (`VideoEncoder.joinPieces`); the recording then looks as it always did.
//
//  AVFoundation only (no ARKit), so that the same file is compiled into the Mac check
//  in scripts/semilive_check.
//

import Foundation
import AVFoundation

struct VideoEncoderInput {
    let buffer: CVPixelBuffer
    let time: TimeInterval // Relative to boot time.
}

/// A piece of the video closed while recording (`VideoEncoder` in pieces).
struct VideoPiece {
    let index: Int
    let url: URL
    let firstFrame: Int            // pictures in the pieces before it
    let frames: Int                // pictures in it
    let firstPts: Int64            // where it starts in the whole video, in 1/60 s
    let firstTime: Double          // camera time stamps of its first and last picture
    let lastTime: Double
}

/// How the pieces were joined into rgb.mp4 (`VideoEncoder.joinPieces`).
struct VideoJoin {
    var seconds = 0.0
    var bytes: Int64 = 0
    var pieces = 0
    var frames = 0
    var checked = false            // every sample of rgb.mp4 compared with the pieces': the same
    var failure: String?           // why the pieces were kept, if they were
    var splitStoppedAt: Int?       // the disk ran short while recording: no new piece after this one

    var json: [String: Any] {
        var d: [String: Any] = ["s": seconds, "bytes": bytes, "pieces": pieces, "frames": frames, "checked": checked,
                                "kept_pieces": failure != nil]
        if let f = failure { d["failure"] = f }
        if let k = splitStoppedAt { d["split_stopped_after_piece"] = k }
        return d
    }
}

class VideoEncoder {
    enum EncodingStatus {
        case allGood
        case error
    }

    private var videoWriter: AVAssetWriter?
    private var videoWriterInput: AVAssetWriterInput?
    private var videoAdapter: AVAssetWriterInputPixelBufferAdaptor?
    private let timeScale = CMTimeScale(60)
    public let width: CGFloat
    public let height: CGFloat
    private let systemBootedAt: TimeInterval
    private var done: Bool = false
    private var previousFrame: Int = -1
    public var filePath: URL
    public var status: EncodingStatus = EncodingStatus.allGood
    /// s spent waiting for the writer to take the next picture (the "Sleeping" loop): the first
    /// sign that something else competes with the recording for the video engine. Raised on the
    /// encoder's queue, read by the methods following the recording: under `waitedLock`.
    public var writerWaited: Double { waitedLock.lock(); defer { waitedLock.unlock() }; return waited }
    private var waited: Double = 0
    private let waitedLock = NSLock()

    // In pieces: the folder, the piece being written, the next piece's writer made ahead (on
    // `piecesQueue`, so that the encoder's queue only switches to it), and what was closed.
    public let pieceSeconds: Double?
    /// s between movie fragments of the one file (nil: none, as always). With them, a video whose
    /// app ends before the stop (a crash, say) can be read up to its last fragment; without, the
    /// file has no index and nothing of it can be read. The pictures are coded as without.
    public let fragmentSeconds: Double?
    public var onPieceClosed: ((VideoPiece) -> Void)?    // on the pieces' queue, in order
    public var onJoined: ((VideoJoin) -> Void)?          // on the pieces' queue, after the last piece
    // The pieces are still read after the join (a method following the recording): they stay,
    // marked as joined, and whoever reads them deletes them (`removeJoinedPieces`).
    public var keepsPieces = false
    public var partsDirectory: URL { filePath.deletingLastPathComponent().appendingPathComponent("rgb.parts", isDirectory: true) }
    private struct Writer {
        let url: URL
        let writer: AVAssetWriter
        let input: AVAssetWriterInput
        let adapter: AVAssetWriterInputPixelBufferAdaptor
    }
    private struct Current {
        let index: Int
        let firstFrame: Int
        let firstPts: Int64
        let firstTime: Double
        var lastTime: Double
        var frames: Int
    }
    private var current: Current?                       // encoder's queue
    private var piecesClosed = 0, framesClosed = 0      // encoder's queue
    private var ahead: Writer?                          // under aheadLock
    private var wantedAhead = 0                         // under aheadLock: the piece the writer ahead is for, -1 none
    private let aheadLock = NSLock()
    // At the encoder's own priority, above the methods following the recording (utility): a
    // writer not made ahead in time is made on the encoder's queue, which the recording waits for.
    private let piecesQueue = DispatchQueue(label: "videoPieces", qos: .default)
    public private(set) var piecesMadeLate = 0          // the writer made ahead was not ready in time
    private var piecesBytes: Int64 = 0                  // pieces' queue: bytes of the pieces closed
    private var splitStopped: Int?                      // under aheadLock: no new piece after this one (`roomLeft`)
    public private(set) var join: VideoJoin?

    init(file: URL, width: CGFloat, height: CGFloat, pieceSeconds: Double? = nil, fragmentSeconds: Double? = nil) {
        self.systemBootedAt = ProcessInfo.processInfo.systemUptime
        self.filePath = file
        self.width = width
        self.height = height
        self.pieceSeconds = pieceSeconds
        self.fragmentSeconds = pieceSeconds == nil ? fragmentSeconds : nil
        if pieceSeconds != nil {
            try? FileManager.default.createDirectory(at: partsDirectory, withIntermediateDirectories: true)
            FileManager.default.createFile(atPath: partsDirectory.appendingPathComponent("index.csv").path,
                                           contents: Data("piece, first_frame, frames, first_pts_60, first_time, last_time\n".utf8))
            VideoEncoder.writing(filePath.deletingLastPathComponent(), true)
            ahead = makeWriter(url: pieceURL(0))   // here, as the one file is made here without pieces
        } else {
            initializeFile()
        }
    }

    /// `then`: called once the file is complete (or could not be written), on any thread; `status`
    /// and, in pieces, `join` are final then (the last piece closed, the pieces joined).
    func finishEncoding(then: (() -> Void)? = nil) {
        if pieceSeconds != nil {
            finishPieces(then: then)
            return
        }
        self.doneRecording(then: then)
    }

    /// Whether the picture went into the video: the recorder writes its row only then, so that
    /// pictures and rows stay paired by their order (a writer that failed, in the background say,
    /// takes none).
    @discardableResult
    func add(frame: VideoEncoderInput, currentFrame: Int) -> Bool {
        previousFrame = currentFrame
        var frameNumber = currentFrame
        if let seconds = pieceSeconds {
            if current == nil || (frame.time - current!.firstTime >= seconds && !splitting(stopped: false)) {
                startPiece(frame: currentFrame, time: frame.time)
            }
            current!.lastTime = frame.time
            frameNumber = currentFrame - Int(current!.firstPts)
        }
        guard videoWriterInput != nil else { return false }   // a piece whose writer could not be made
        let waitStarted = ProcessInfo.processInfo.systemUptime
        while !videoWriterInput!.isReadyForMoreMediaData {
            // A writer that failed (the disk full, say) never gets ready: the picture is left
            // out instead of the encoder's queue waiting for ever (and the stop with it).
            if videoWriter?.status == .failed { status = .error; return false }
            print("Sleeping.")
            Thread.sleep(until: Date() + TimeInterval(0.01))
        }
        waitedLock.lock(); waited += ProcessInfo.processInfo.systemUptime - waitStarted; waitedLock.unlock()
        let taken = encode(frame: frame, frameNumber: frameNumber)
        if taken, pieceSeconds != nil { current!.frames += 1 }
        return taken
    }

    private func initializeFile() {
        guard let made = makeWriter(url: self.filePath) else { status = .error; return }
        videoWriter = made.writer
        videoWriterInput = made.input
        videoAdapter = made.adapter
    }

    private func makeWriter(url: URL) -> Writer? {
        do {
            let videoWriter = try AVAssetWriter(outputURL: url, fileType: .mp4)
            if let f = fragmentSeconds { videoWriter.movieFragmentInterval = CMTime(seconds: f, preferredTimescale: 600) }
            let settings: [String : Any] = [
                AVVideoCodecKey: AVVideoCodecType.hevc,
                AVVideoWidthKey: self.width,
                AVVideoHeightKey: self.height,
                // A camera image larger than the video is scaled down to it.
                AVVideoScalingModeKey: AVVideoScalingModeResize,
            ]
            let input = AVAssetWriterInput(mediaType: .video, outputSettings: settings)
            input.expectsMediaDataInRealTime = true
            input.mediaTimeScale = timeScale
            input.performsMultiPassEncodingIfSupported = false
            let videoAdapter = createVideoAdapter(input)
            if videoWriter.canAdd(input) {
                videoWriter.add(input)
                // A writer that cannot start would never take a picture (see `add`).
                guard videoWriter.startWriting() else {
                    print("Can't start writer. \(String(describing: videoWriter.error))")
                    return nil
                }
                videoWriter.startSession(atSourceTime: .zero)
                return Writer(url: url, writer: videoWriter, input: input, adapter: videoAdapter)
            } else {
                print("Can't create writer.")
            }
        } catch let error as NSError {
            print("Creating AVAssetWriter failed. \(error), \(error.userInfo)")
        }
        return nil
    }

    /// Whether the picture went in.
    @discardableResult
    private func encode(frame: VideoEncoderInput, frameNumber: Int) -> Bool {
        let image: CVPixelBuffer = frame.buffer
        let time = CMTime(value: Int64(frameNumber), timescale: timeScale)
        let success = videoAdapter!.append(image, withPresentationTime: time)
        if !success {
            print("Pixel buffer could not be appended. \(videoWriter!.error!.localizedDescription)")
        }
        return success
    }

    private func doneRecording(then: (() -> Void)?) {
        if videoWriter?.status == .failed {
            let error = videoWriter!.error
            print("Something went wrong when writing video. \(error!.localizedDescription)")
            self.status = .error
            then?()
        } else if let writer = videoWriter {
            videoWriterInput?.markAsFinished()
            // The encoder is held until the file is complete (the recording screen may be gone by
            // then), and a file that could not be completed is said. Before 4 Dec 2026 (evening)
            // the status was not looked at again here: a failed finish counted as fine.
            writer.finishWriting { [self] in
                if writer.status != .completed {
                    print("The video could not be completed. \(String(describing: writer.error))")
                    status = .error
                }
                videoWriter = nil
                videoWriterInput = nil
                videoAdapter = nil
                then?()
            }
        } else {
            then?()
        }
    }

    private func createVideoAdapter(_ input: AVAssetWriterInput) -> AVAssetWriterInputPixelBufferAdaptor {
        return AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: input, sourcePixelBufferAttributes: nil)
    }

    // MARK: - Pieces

    private func pieceURL(_ index: Int) -> URL { partsDirectory.appendingPathComponent(String(format: "%06d.mp4", index)) }

    /// The writer of piece `index`, made on the pieces' queue while the one before is written.
    /// Made under the lock and only while still wanted: a piece made late on the encoder's queue
    /// must not get a second writer on its file.
    private func makeAhead(index: Int) {
        piecesQueue.async {
            self.aheadLock.lock()
            if self.wantedAhead == index && self.ahead == nil { self.ahead = self.makeWriter(url: self.pieceURL(index)) }
            self.aheadLock.unlock()
        }
    }

    /// On the encoder's queue: the piece being written is closed and the next begins with this picture.
    private func startPiece(frame: Int, time: Double) {
        let index = current.map { $0.index + 1 } ?? 0
        if current != nil { closePiece() }
        aheadLock.lock()
        var made = ahead
        ahead = nil
        wantedAhead = -1
        aheadLock.unlock()
        if made == nil || made!.url != pieceURL(index) {
            // Not ready in time (or not made): made here, which the recording then waits for.
            piecesMadeLate += 1
            made?.writer.cancelWriting()
            made = makeWriter(url: pieceURL(index))
        }
        videoWriter = made?.writer
        videoWriterInput = made?.input
        videoAdapter = made?.adapter
        if made == nil { status = .error }
        current = Current(index: index, firstFrame: framesClosed, firstPts: Int64(frame), firstTime: time, lastTime: time, frames: 0)
        aheadLock.lock()
        wantedAhead = index + 1
        aheadLock.unlock()
        makeAhead(index: index + 1)
    }

    /// On the encoder's queue: the piece being written takes no more pictures; it is completed
    /// on the pieces' queue, which then notes it in index.csv and says so.
    private func closePiece() {
        guard let piece = current, let writer = videoWriter, let input = videoWriterInput else { return }
        current = nil
        videoWriter = nil; videoWriterInput = nil; videoAdapter = nil
        piecesClosed += 1
        framesClosed += piece.frames
        if writer.status == .failed { status = .error }
        input.markAsFinished()
        let url = pieceURL(piece.index), index = partsDirectory.appendingPathComponent("index.csv")
        piecesQueue.async {
            let finished = DispatchSemaphore(value: 0)
            Markers.interval("piece closed", in: Markers.live) {
                writer.finishWriting { finished.signal() }
                finished.wait()
            }
            if writer.status != .completed { self.status = .error }
            let line = "\(piece.index), \(piece.firstFrame), \(piece.frames), \(piece.firstPts), \(piece.firstTime), \(piece.lastTime)\n"
            if let handle = try? FileHandle(forWritingTo: index) {
                handle.seekToEndOfFile()
                handle.write(Data(line.utf8))
                try? handle.close()
            }
            self.onPieceClosed?(VideoPiece(index: piece.index, url: url, firstFrame: piece.firstFrame, frames: piece.frames,
                                           firstPts: piece.firstPts, firstTime: piece.firstTime, lastTime: piece.lastTime))
            self.roomLeft(after: piece.index, url: url, seconds: piece.lastTime - piece.firstTime)
        }
    }

    /// Whether no new piece is to be started (`roomLeft`); `stopped` true: from now on.
    private func splitting(stopped: Bool, after index: Int = 0) -> Bool {
        aheadLock.lock(); defer { aheadLock.unlock() }
        if stopped && splitStopped == nil { splitStopped = index }
        return splitStopped != nil
    }

    /// After each piece: if the disk could no longer hold the pieces once more (the join copies
    /// them) and a minute more of video, the rest of the recording goes into the piece being
    /// written, one file to the stop; the join at the stop then finds no room and the pieces stay
    /// as the video (every reader takes them), to be joined when there is room.
    private func roomLeft(after index: Int, url: URL, seconds: Double) {
        let bytes = ((try? FileManager.default.attributesOfItem(atPath: url.path))?[.size] as? NSNumber)?.int64Value ?? 0
        piecesBytes += bytes
        let rate = seconds > 0.5 ? Double(bytes) / seconds : VideoEncoder.bytesPerSecond(width: width, height: height, fps: 60)
        let needed = piecesBytes + Int64(60 * rate) + VideoEncoder.reserve
        if VideoEncoder.freeSpace(partsDirectory) < needed && !splitting(stopped: false) {
            _ = splitting(stopped: true, after: index)
            print("Video in pieces: the disk runs short, the rest goes into one piece.")
        }
    }

    // MARK: - Room on the disk

    /// Bytes a second of video: 1.17 to 1.26 MB/s measured on 8 recordings at 1920 x 1440 and
    /// 60 pictures a second (4 Dec 2026), the pieces 2 to 4 % more; other sizes by their pixels.
    static func bytesPerSecond(width: CGFloat, height: CGFloat, fps: Double) -> Double {
        1.3e6 * Double(width * height) * fps / (1920 * 1440 * 60)
    }
    /// Kept free besides the video.
    static let reserve: Int64 = 300_000_000
    /// "Video in pieces" starts only with room for this much video twice (the pieces, and their
    /// join at the stop) and the reserve: 1.08 GB at 1920 x 1440 and 60 a second. A longer
    /// recording is safe all the same (`roomLeft`, and the join checks for room).
    static let roomSeconds = 300.0
    /// Free bytes on the volume of `url` (for checks it can be replaced).
    static var freeSpace: (URL) -> Int64 = { url in
        (try? url.resourceValues(forKeys: [.volumeAvailableCapacityForImportantUsageKey]))?.volumeAvailableCapacityForImportantUsage ?? 0
    }
    /// Whether a recording at this size may be written in pieces (asked at the record button).
    static func roomForPieces(in directory: URL, width: CGFloat, height: CGFloat, fps: Double) -> Bool {
        freeSpace(directory) >= Int64(2 * roomSeconds * bytesPerSecond(width: width, height: height, fps: fps)) + reserve
    }

    /// After the last picture (the encoder's queue is idle): the last piece is closed and the
    /// pieces are joined into `filePath`, at the priority of someone waiting for it.
    private func finishPieces(then: (() -> Void)?) {
        closePiece()
        let directory = filePath.deletingLastPathComponent()
        piecesQueue.async(qos: .userInitiated, flags: .enforceQoS) {
            self.aheadLock.lock()
            let spare = self.ahead
            self.ahead = nil
            self.wantedAhead = -1
            self.aheadLock.unlock()
            if let w = spare { w.writer.cancelWriting(); try? FileManager.default.removeItem(at: w.url) }
            var joined = VideoEncoder.joinPieces(in: directory, recording: true, keep: self.keepsPieces)
            self.aheadLock.lock(); joined.splitStoppedAt = self.splitStopped; self.aheadLock.unlock()
            self.join = joined
            VideoEncoder.writing(directory, false)
            self.onJoined?(joined)
            then?()
        }
    }

    // MARK: - Joining the pieces

    private static let joinLock = NSLock()
    private static var beingWritten = Set<String>()     // under joinLock: folders whose pieces are still written

    private static func writing(_ directory: URL, _ on: Bool) {
        joinLock.lock()
        if on { beingWritten.insert(directory.standardizedFileURL.path) } else { beingWritten.remove(directory.standardizedFileURL.path) }
        joinLock.unlock()
    }

    /// Whether `directory` holds a video in pieces that is not joined yet (rgb.parts without rgb.mp4).
    static func hasUnjoinedPieces(_ directory: URL) -> Bool {
        let fm = FileManager.default
        return fm.fileExists(atPath: directory.appendingPathComponent("rgb.parts").path)
            && !fm.fileExists(atPath: directory.appendingPathComponent("rgb.mp4").path)
    }

    // MARK: - A video left in pieces

    // When the join fails for good (a piece that cannot be read, one of another format) or finds
    // no room, rgb.parts is the recording's video: every reader of the app, its export and the
    // Python importer (importers/stray.py) take the pieces in its place. Picture k of a piece
    // belongs to row `firstFrame` + k of odometry.csv, as the join would have paired them; a
    // piece that cannot be read leaves its rows without pictures and the others in place.

    /// The closed pieces of rgb.parts in their order, as index.csv lists them (one without pictures left out).
    static func closedPieces(in directory: URL) -> [VideoPiece] {
        let parts = directory.appendingPathComponent("rgb.parts", isDirectory: true)
        guard let text = try? String(contentsOf: parts.appendingPathComponent("index.csv"), encoding: .utf8) else { return [] }
        return text.split(separator: "\n").dropFirst().compactMap { line in
            let c = line.split(separator: ",").map { $0.trimmingCharacters(in: .whitespaces) }
            guard c.count >= 6, let index = Int(c[0]), let first = Int(c[1]), let frames = Int(c[2]), frames > 0,
                  let pts = Int64(c[3]), let t0 = Double(c[4]), let t1 = Double(c[5]) else { return nil }
            return VideoPiece(index: index, url: parts.appendingPathComponent(String(format: "%06d.mp4", index)), firstFrame: first,
                              frames: frames, firstPts: pts, firstTime: t0, lastTime: t1)
        }
    }

    /// Whether the video of `directory` is left in pieces: rgb.parts without rgb.mp4, and no
    /// recording of this app session still writing or joining them.
    static func isLeftInPieces(_ directory: URL) -> Bool {
        hasUnjoinedPieces(directory) && !piecesBeingWritten(directory)
    }

    /// The pieces of a video left in pieces that can be read, in order, with their video track.
    static func readablePieces(in directory: URL) -> [(piece: VideoPiece, asset: AVURLAsset, track: AVAssetTrack)] {
        closedPieces(in: directory).compactMap { piece in
            let asset = AVURLAsset(url: piece.url)
            return asset.tracks(withMediaType: .video).first.map { (piece, asset, $0) }
        }
    }

    /// The pieces one after the other, each at its place in the recording: for watching a video
    /// left in pieces (the passes read the pieces themselves). nil if none can be read.
    static func piecesComposition(in directory: URL) -> AVAsset? {
        let composition = AVMutableComposition()
        guard let out = composition.addMutableTrack(withMediaType: .video, preferredTrackID: kCMPersistentTrackID_Invalid) else { return nil }
        var end = CMTime.zero
        for (piece, _, track) in readablePieces(in: directory) {
            let at = CMTimeMaximum(CMTime(value: piece.firstPts, timescale: 60), end)
            let range = CMTimeRange(start: .zero, duration: track.timeRange.duration)
            guard (try? out.insertTimeRange(range, of: track, at: at)) != nil else { continue }
            if out.preferredTransform == .identity { out.preferredTransform = track.preferredTransform }
            end = at + range.duration
        }
        return end > .zero ? composition : nil
    }

    /// Whether a recording still writes the pieces of `directory` or joins them (rgb.mp4 comes
    /// once it is done): a pass waiting for the video waits as long as that, the join of a long
    /// recording can take longer than its usual patience.
    static func piecesBeingWritten(_ directory: URL) -> Bool {
        joinLock.lock()
        defer { joinLock.unlock() }
        return beingWritten.contains(directory.standardizedFileURL.path)
    }

    /// The pieces of rgb.parts in their order, with where each starts in the whole video
    /// (index.csv; a piece the recording could not close is not in it, nor one without pictures).
    static func pieces(in parts: URL) -> [(url: URL, firstPts: Int64)] {
        guard let text = try? String(contentsOf: parts.appendingPathComponent("index.csv"), encoding: .utf8) else { return [] }
        return text.split(separator: "\n").dropFirst().compactMap { line in
            let cells = line.split(separator: ",").map { $0.trimmingCharacters(in: .whitespaces) }
            guard cells.count >= 4, let index = Int(cells[0]), let pts = Int64(cells[3]), Int(cells[2]) != 0 else { return nil }
            return (parts.appendingPathComponent(String(format: "%06d.mp4", index)), pts)
        }
    }

    /// Joins rgb.parts of `directory` into rgb.mp4 without coding the pictures again: every
    /// compressed sample is copied with its times moved by where its piece starts. The result
    /// is read back and compared with the pieces sample by sample (bytes, times, key frames,
    /// format); only then is it named rgb.mp4 and the pieces deleted. Otherwise the pieces stay
    /// and the join is tried again when the recording is opened next (`recording` false:
    /// that try, which waits while a recording still writes its pieces). `keep`: the pieces stay
    /// after a join that checked out, marked as joined, for whoever still reads them.
    static func joinPieces(in directory: URL, recording: Bool = false, keep: Bool = false) -> VideoJoin {
        joinLock.lock()
        defer { joinLock.unlock() }
        let started = ProcessInfo.processInfo.systemUptime
        var out = joinLocked(directory, recording: recording, keep: keep)
        out.seconds = ProcessInfo.processInfo.systemUptime - started
        return out
    }

    /// Pieces that were joined and are no longer read are deleted (`inUse`: still read).
    static func removeJoinedPieces(in directory: URL, inUse: Bool = false) {
        joinLock.lock()
        defer { joinLock.unlock() }
        let fm = FileManager.default
        let parts = directory.appendingPathComponent("rgb.parts", isDirectory: true)
        if !inUse && !beingWritten.contains(directory.standardizedFileURL.path)
            && fm.fileExists(atPath: parts.appendingPathComponent("joined").path)
            && fm.fileExists(atPath: directory.appendingPathComponent("rgb.mp4").path) {
            try? fm.removeItem(at: parts)
        }
    }

    /// When a recording is opened: pieces that were never joined (the app ended first) are
    /// joined now, pieces joined and left over are deleted. `inUse`: they are still read.
    static func recoverPieces(in directory: URL, inUse: Bool) {
        // Without pieces (nearly always) nothing waits for the lock, which a join elsewhere holds.
        if inUse || !FileManager.default.fileExists(atPath: directory.appendingPathComponent("rgb.parts").path) { return }
        if hasUnjoinedPieces(directory) { _ = joinPieces(in: directory) }
        removeJoinedPieces(in: directory)
    }

    private static func joinLocked(_ directory: URL, recording: Bool, keep: Bool) -> VideoJoin {
        var out = VideoJoin()
        let fm = FileManager.default
        let parts = directory.appendingPathComponent("rgb.parts", isDirectory: true)
        let final = directory.appendingPathComponent("rgb.mp4")
        if !recording && (beingWritten.contains(directory.standardizedFileURL.path) || !hasUnjoinedPieces(directory)) {
            out.failure = "nothing to join"
            return out
        }
        let list = pieces(in: parts)
        out.pieces = list.count
        guard !list.isEmpty else { out.failure = "no piece was closed"; return out }
        // The join copies the pieces: without room for them and the reserve the pieces stay the
        // video (every reader takes them) and are joined when the recording is opened with room.
        let bytes = list.reduce(Int64(0)) { $0 + (((try? fm.attributesOfItem(atPath: $1.url.path))?[.size] as? NSNumber)?.int64Value ?? 0) }
        let free = freeSpace(directory)
        if free < bytes + reserve {
            out.failure = String(format: "no room to join: %.0f MB free, %.0f MB needed", Double(free) / 1e6, Double(bytes + reserve) / 1e6)
            return out
        }
        let temp = directory.appendingPathComponent("rgb.joining.mp4")
        try? fm.removeItem(at: temp)
        do {
            try Markers.interval("join", in: Markers.live) {
                try copySamples(list, to: temp)
                out.frames = try compareSamples(list, with: temp)
            }
            try fm.moveItem(at: temp, to: final)
            out.checked = true
            out.bytes = ((try? fm.attributesOfItem(atPath: final.path))?[.size] as? NSNumber)?.int64Value ?? 0
            if keep { fm.createFile(atPath: parts.appendingPathComponent("joined").path, contents: Data()) }
            else { try? fm.removeItem(at: parts) }
        } catch {
            out.failure = "\(error)"
            try? fm.removeItem(at: temp)
        }
        return out
    }

    private struct JoinError: Error, CustomStringConvertible {
        let description: String
        init(_ d: String) { description = d }
    }

    /// The compressed samples of a video track, one after the other in decode order.
    private static func samples(of url: URL) throws -> (AVAssetReader, AVAssetReaderTrackOutput, CMFormatDescription?) {
        let asset = AVURLAsset(url: url)
        guard let track = asset.tracks(withMediaType: .video).first else { throw JoinError("\(url.lastPathComponent) has no video track") }
        let reader = try AVAssetReader(asset: asset)
        let output = AVAssetReaderTrackOutput(track: track, outputSettings: nil)
        output.alwaysCopiesSampleData = false
        reader.add(output)
        guard reader.startReading() else { throw JoinError("\(url.lastPathComponent): \(String(describing: reader.error))") }
        return (reader, output, track.formatDescriptions.first.map { $0 as! CMFormatDescription })
    }

    private static func timings(_ sample: CMSampleBuffer) -> [CMSampleTimingInfo] {
        var count: CMItemCount = 0
        CMSampleBufferGetSampleTimingInfoArray(sample, entryCount: 0, arrayToFill: nil, entriesNeededOut: &count)
        var info = [CMSampleTimingInfo](repeating: CMSampleTimingInfo(), count: count)
        CMSampleBufferGetSampleTimingInfoArray(sample, entryCount: count, arrayToFill: &info, entriesNeededOut: &count)
        return info
    }

    private static func copySamples(_ list: [(url: URL, firstPts: Int64)], to temp: URL) throws {
        let writer = try AVAssetWriter(outputURL: temp, fileType: .mp4)
        var input: AVAssetWriterInput?
        for piece in list {
            let (reader, output, format) = try samples(of: piece.url)
            if input == nil {
                let made = AVAssetWriterInput(mediaType: .video, outputSettings: nil, sourceFormatHint: format)
                made.expectsMediaDataInRealTime = false
                made.mediaTimeScale = 60
                guard writer.canAdd(made) else { throw JoinError("the writer does not take the pieces' samples") }
                writer.add(made)
                guard writer.startWriting() else { throw JoinError("\(String(describing: writer.error))") }
                writer.startSession(atSourceTime: .zero)
                input = made
            }
            let shift = CMTime(value: piece.firstPts, timescale: 60)
            while let sample = output.copyNextSampleBuffer() {
                guard CMSampleBufferGetNumSamples(sample) > 0 else { continue }
                var info = timings(sample)
                for i in info.indices {
                    if info[i].presentationTimeStamp.isValid { info[i].presentationTimeStamp = info[i].presentationTimeStamp + shift }
                    if info[i].decodeTimeStamp.isValid { info[i].decodeTimeStamp = info[i].decodeTimeStamp + shift }
                }
                var moved: CMSampleBuffer?
                guard CMSampleBufferCreateCopyWithNewTiming(allocator: nil, sampleBuffer: sample, sampleTimingEntryCount: info.count,
                                                            sampleTimingArray: &info, sampleBufferOut: &moved) == noErr, let copy = moved else {
                    throw JoinError("a sample of \(piece.url.lastPathComponent) could not be moved")
                }
                while !input!.isReadyForMoreMediaData { Thread.sleep(forTimeInterval: 0.002) }
                guard input!.append(copy) else { throw JoinError("\(String(describing: writer.error))") }
            }
            if reader.status == .failed { throw JoinError("\(piece.url.lastPathComponent): \(String(describing: reader.error))") }
        }
        input?.markAsFinished()
        let finished = DispatchSemaphore(value: 0)
        writer.finishWriting { finished.signal() }
        finished.wait()
        guard writer.status == .completed else { throw JoinError("\(String(describing: writer.error))") }
    }

    private static func bytes(_ sample: CMSampleBuffer) -> Data? {
        guard let block = CMSampleBufferGetDataBuffer(sample) else { return nil }
        let length = CMBlockBufferGetDataLength(block)
        var data = Data(count: length)
        let ok = data.withUnsafeMutableBytes { CMBlockBufferCopyDataBytes(block, atOffset: 0, dataLength: length, destination: $0.baseAddress!) }
        return ok == noErr ? data : nil
    }

    private static func isSync(_ sample: CMSampleBuffer) -> Bool {
        guard let attachments = CMSampleBufferGetSampleAttachmentsArray(sample, createIfNecessary: false) as? [[CFString: Any]],
              let first = attachments.first else { return true }
        return !((first[kCMSampleAttachmentKey_NotSync] as? Bool) ?? false)
    }

    /// Every sample of the joined file against the pieces': the same bytes, times moved by the
    /// piece's start, the same key frames and format. Returns the number of samples.
    private static func compareSamples(_ list: [(url: URL, firstPts: Int64)], with temp: URL) throws -> Int {
        let (joinedReader, joined, joinedFormat) = try samples(of: temp)
        var count = 0
        for piece in list {
            let (reader, output, format) = try samples(of: piece.url)
            if let a = format, let b = joinedFormat, !CMFormatDescriptionEqual(a, otherFormatDescription: b) {
                throw JoinError("\(piece.url.lastPathComponent) has another format")
            }
            let shift = CMTime(value: piece.firstPts, timescale: 60)
            while let sample = output.copyNextSampleBuffer() {
                guard CMSampleBufferGetNumSamples(sample) > 0 else { continue }
                var other: CMSampleBuffer?
                repeat { other = joined.copyNextSampleBuffer() } while other.map { CMSampleBufferGetNumSamples($0) == 0 } ?? false
                guard let copy = other else { throw JoinError("the joined file ends early, at sample \(count)") }
                let a = timings(sample), b = timings(copy)
                guard a.count == b.count, zip(a, b).allSatisfy({ CMTimeCompare($0.presentationTimeStamp + shift, $1.presentationTimeStamp) == 0
                                                                  && (!$0.decodeTimeStamp.isValid || CMTimeCompare($0.decodeTimeStamp + shift, $1.decodeTimeStamp) == 0) }) else {
                    throw JoinError("sample \(count) has other times")
                }
                if let a = CMSampleBufferGetFormatDescription(sample), let b = CMSampleBufferGetFormatDescription(copy),
                   !CMFormatDescriptionEqual(a, otherFormatDescription: b) { throw JoinError("sample \(count) has another format") }
                guard isSync(sample) == isSync(copy) else { throw JoinError("sample \(count) is a key frame in one file only") }
                guard let x = bytes(sample), let y = bytes(copy), x == y else { throw JoinError("sample \(count) has other bytes") }
                count += 1
            }
            if reader.status == .failed { throw JoinError("\(piece.url.lastPathComponent): \(String(describing: reader.error))") }
        }
        if let extra = joined.copyNextSampleBuffer(), CMSampleBufferGetNumSamples(extra) > 0 { throw JoinError("the joined file has more samples") }
        if joinedReader.status == .failed { throw JoinError("\(String(describing: joinedReader.error))") }
        return count
    }
}
