//
//  DatasetEncoder.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 1/2/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//

import Foundation
import CoreVideo
import simd
import CryptoKit
import CoreMotion

class DatasetEncoder {
    enum Status {
        case allGood
        case videoEncodingError
        case directoryCreationError
        case depthEncodingError     // some depth or confidence pictures are missing; the rest is complete
        case videoLeftInPieces      // the pieces could not be joined (`videoJoinFailure`): they are the video
    }
    private let rgbEncoder: VideoEncoder
    private let depthEncoder: DepthEncoder
    private let confidenceEncoder: ConfidenceEncoder
    private let datasetDirectory: URL
    private let odometryEncoder: OdometryEncoder
    private let imuEncoder: IMUEncoder
    private let distortionEncoder: DistortionEncoder
    private var lastIntrinsics: simd_float3x3?  // not the frame: a kept frame keeps its image
    private var dispatchGroup = DispatchGroup()
    private var currentFrame: Int = -1
    private var savedFrames: Int = 0
    /// Frames left out because the encoder was behind. Raised on the main thread, read also by
    /// the methods following the recording (`RecorderPressure`): under `countLock`.
    public var droppedFrames: Int { countLock.lock(); defer { countLock.unlock() }; return dropped }
    private var dropped = 0
    private let countLock = NSLock()
    private let frameInterval: Int // Only save every frameInterval-th frame.
    private let expectsDepth: Bool // False on devices without LiDAR.
    private let encodingSemaphore = DispatchSemaphore(value: 3) // Limit queued frames to avoid holding on to the camera's buffers
    // Depth and confidence images are written as PNG files, which takes longer than a frame
    // lasts at 60 per second. On the video's queue that made the video lose more than half
    // of its frames (1571 of 2720 in a recording of 30 Nov 2026). They have a queue of their
    // own now, several at a time; a depth image is left out when it is behind, the video
    // frame never. The files keep the number of their video frame.
    private let depthQueue = DispatchQueue(label: "depthEncoderQueue", qos: .utility, attributes: .concurrent)
    private let depthSemaphore = DispatchSemaphore(value: 4)
    public var skippedDepthFrames: Int { countLock.lock(); defer { countLock.unlock() }; return skippedDepth }
    private var skippedDepth = 0
    public let id: UUID
    public var directory: URL { datasetDirectory }
    public let rgbFilePath: URL // Relative to app document directory.
    public let depthFilePath: URL // Relative to app document directory.
    public let cameraMatrixPath: URL
    public let odometryPath: URL
    public let imuPath: URL
    /// Final once `wrapUp`'s `then` is called (the video's end included).
    public private(set) var status = Status.allGood
    /// Why the video's pieces could not be joined at the stop, if they could not (`VideoJoin.failure`).
    public private(set) var videoJoinFailure: String?
    private let queue: DispatchQueue
    
    // What the recording lost, for recorder.json (`writeLosses`): pictures the video refused
    // (encoder's queue) and gaps between camera frames of more than 0.5 s (main thread), as when
    // the app was in the background.
    private var refused: [Double] = []
    private var gaps: [(Double, Double)] = []
    private var lastFrameTime: Double?

    private var latestAccelerometerData: (timestamp: Double, data: simd_double3)?
    private var latestGyroscopeData: (timestamp: Double, data: simd_double3)?

    // The camera alone only (5 Dec 2026): capture.json from the source (`FrameSource.captureInfo`)
    // and depth.csv. A recording made with ARKit has neither.
    private let kind: CaptureSourceKind
    private let captureInfo: (() -> [String: Any]?)?
    private let fpsDivider: Int
    private var depthTable: FileHandle?     // the thread of `add` (main), closed in `wrapUp`

    /// `format`, `kind`: what the frame source delivers and which source it is (FrameSource.swift).
    /// `captureInfo`: the source's capture.json content, asked at the start and at the wrap-up;
    /// written only for the camera alone (ARKit's is nil).
    /// `directory`: where to write; by default a new folder in the app's documents.
    /// `depth`: whether LiDAR depth is written when the source delivers it.
    /// `videoRows`: the video's height if it is to be smaller than the camera image (the
    /// width follows the image's shape); the intrinsics in odometry.csv stay the camera's.
    /// `videoPieces`: seconds per piece if the video is written in pieces (VideoEncoder.swift,
    /// "Video in pieces"), joined into rgb.mp4 at the end; nil: one file, as always.
    /// `videoFragments`: s between the video's fragments (VideoEncoder.fragmentSeconds), so that it
    /// survives an app that ends before the stop; nil: none, as always.
    init(format: FrameSourceFormat, kind: CaptureSourceKind, captureInfo: (() -> [String: Any]?)? = nil,
         fpsDivider: Int = 1, directory: URL? = nil, depth: Bool = true, videoRows: Int? = nil,
         videoPieces: Double? = nil, videoFragments: Double? = nil) {
        self.frameInterval = fpsDivider
        self.expectsDepth = depth && format.depth
        self.queue = DispatchQueue(label: "encoderQueue")
        self.kind = kind
        self.captureInfo = captureInfo
        self.fpsDivider = fpsDivider
        
        var width = CGFloat(format.width)
        var height = CGFloat(format.height)
        if let rows = videoRows, CGFloat(rows) < height {
            width = 2 * (width * CGFloat(rows) / height / 2).rounded()
            height = CGFloat(rows)
        }
        var theId: UUID = UUID()
        if let directory = directory {
            try? FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true, attributes: nil)
            datasetDirectory = directory
        } else {
            datasetDirectory = DatasetEncoder.createDirectory(id: &theId)
            DatasetEncoder.markOpen(datasetDirectory, id: theId)
        }
        self.id = theId
        self.rgbFilePath = datasetDirectory.appendingPathComponent("rgb.mp4")
        self.rgbEncoder = VideoEncoder(file: self.rgbFilePath, width: width, height: height, pieceSeconds: videoPieces,
                                       fragmentSeconds: videoFragments)
        self.depthFilePath = datasetDirectory.appendingPathComponent("depth", isDirectory: true)
        self.depthEncoder = DepthEncoder(outDirectory: self.depthFilePath,
                                         compressed: UserDefaults.standard.bool(forKey: CompressedDepthUserDefaultsKey))
        let confidenceFilePath = datasetDirectory.appendingPathComponent("confidence", isDirectory: true)
        self.confidenceEncoder = ConfidenceEncoder(outDirectory: confidenceFilePath, create: kind == .arkit)
        self.cameraMatrixPath = datasetDirectory.appendingPathComponent("camera_matrix.csv", isDirectory: false)
        self.odometryPath = datasetDirectory.appendingPathComponent("odometry.csv", isDirectory: false)
        self.odometryEncoder = OdometryEncoder(url: self.odometryPath, arkitPoses: kind == .arkit)
        self.imuPath = datasetDirectory.appendingPathComponent("imu.csv", isDirectory: false)
        self.imuEncoder = IMUEncoder(url: self.imuPath)
        self.distortionEncoder = DistortionEncoder(datasetDirectory: datasetDirectory)
        if kind == .direct {
            writeCapture(captureInfo?(), framesSaved: 0)
            if expectsDepth {
                let url = datasetDirectory.appendingPathComponent(FrameSourceFiles.depthTable, isDirectory: false)
                let header = "frame, timestamp, depth_timestamp, accuracy_absolute, quality_high, filtered\n"
                FileManager.default.createFile(atPath: url.path, contents: Data(header.utf8), attributes: nil)
                depthTable = try? FileHandle(forWritingTo: url)
                depthTable?.seekToEndOfFile()
            }
        }
    }

    /// The video in pieces: each piece as it is closed, and the join at the end (on the pieces' queue).
    var onPieceClosed: ((VideoPiece) -> Void)? {
        get { rgbEncoder.onPieceClosed }
        set { rgbEncoder.onPieceClosed = newValue }
    }
    var onVideoJoined: ((VideoJoin) -> Void)? {
        get { rgbEncoder.onJoined }
        set { rgbEncoder.onJoined = newValue }
    }
    /// The pieces are read by a method after the join: they stay until it is done with them.
    var keepsVideoPieces: Bool {
        get { rgbEncoder.keepsPieces }
        set { rgbEncoder.keepsPieces = newValue }
    }
    /// s the video's writer kept the encoder's queue waiting; the video's height and width.
    var writerWaited: Double { rgbEncoder.writerWaited }
    var videoRows: Int { Int(rgbEncoder.height) }
    var videoColumns: Int { Int(rgbEncoder.width) }

    /// Whether the frame is saved (not left out by the frame rate or because the encoder is behind).
    @discardableResult
    func add(frame: CameraFrame) -> Bool {
        // The video frame's number is the counter after it is raised, so the first one is 0.
        // Before 2 Dec 2026 (and in Stray Scanner since Feb 2022) it was the counter before:
        // the first frame got the time -1/60 s, ahead of the writer's start at 0, and no
        // decoder returns it, so every picture was read with the row of the frame before it
        // (docs/OWN_VIO.md, "Every picture one frame late").
        currentFrame = currentFrame + 1
        let totalFrames: Int = currentFrame
        if let before = lastFrameTime, frame.timestamp - before > 0.5 { gaps.append((before, frame.timestamp)) }
        lastFrameTime = frame.timestamp
        if (currentFrame % frameInterval != 0) {
            return false
        }
        // Drop frame if encoding is backed up to avoid accumulating the camera's buffers.
        guard encodingSemaphore.wait(timeout: .now()) == .success else {
            countLock.lock(); dropped += 1; countLock.unlock()
            return false
        }
        let frameNumber: Int = savedFrames
        savedFrames = savedFrames + 1
        if expectsDepth, let sceneDepth = frame.depth {
            if depthSemaphore.wait(timeout: .now()) == .success {
                let depth = sceneDepth.depthMap, confidence = sceneDepth.confidenceMap   // only these are kept, not the frame
                writeDepthRow(frame, sceneDepth, frameNumber: frameNumber)
                dispatchGroup.enter()
                depthQueue.async {
                    defer {
                        self.depthSemaphore.signal()
                        self.dispatchGroup.leave()
                    }
                    autoreleasepool {
                        self.depthEncoder.encodeFrame(frame: depth, frameNumber: frameNumber)
                        if let confidence = confidence {
                            self.confidenceEncoder.encodeFrame(frame: confidence, frameNumber: frameNumber)
                        }
                    }
                }
            } else {
                countLock.lock(); skippedDepth += 1; countLock.unlock()
            }
        } else if expectsDepth && kind == .arkit {
            // The camera alone delivers depth at its own rate: a frame without it is expected there.
            print("warning: scene depth missing.")
        }
        dispatchGroup.enter()
        queue.async {
            defer {
                self.encodingSemaphore.signal()
                self.dispatchGroup.leave()
            }
            // Temporary objects of one frame are freed before the next one.
            autoreleasepool {
            // The row only for a picture the video took: pictures and rows are paired by their
            // order everywhere (the passes, the join, Python). Before 4 Dec 2026 a picture the
            // writer refused (it failed, in the background say) kept its row, and every later
            // picture was read with the row of another.
            if self.rgbEncoder.add(frame: VideoEncoderInput(buffer: frame.image, time: frame.timestamp), currentFrame: totalFrames) {
                self.odometryEncoder.add(frame: frame, currentFrame: frameNumber)
                self.distortionEncoder.add(frame: frame, currentFrame: frameNumber)
                self.lastIntrinsics = frame.intrinsics
            } else {
                self.refused.append(frame.timestamp)
            }
            }
        }
        return true
    }

    /// depth.csv (the camera alone): one row per depth picture handed to the depth queue, with
    /// when the depth was measured and what AVFoundation says of it; 1 or 0, empty if not known.
    private func writeDepthRow(_ frame: CameraFrame, _ depth: FrameDepth, frameNumber: Int) {
        guard let table = depthTable else { return }
        func flag(_ value: Bool?) -> String { value.map { $0 ? "1" : "0" } ?? "" }
        let measured = depth.timestamp.map { "\($0)" } ?? ""
        let line = "\(String(format: "%06d", frameNumber)), \(frame.timestamp), \(measured), \(flag(depth.accuracyAbsolute)), \(flag(depth.qualityHigh)), \(flag(depth.filtered))\n"
        table.write(Data(line.utf8))
    }

    /// capture.json (the camera alone): the source's content (`FrameSource.captureInfo`) with what
    /// this encoder adds as "recording". Written at the start and again at the wrap-up, when the
    /// source's counts and `frames_saved` are final. Nothing without the camera alone or without content.
    private func writeCapture(_ content: [String: Any]?, framesSaved: Int) {
        guard kind == .direct, var info = content else { return }
        info["recording"] = [
            "fps_divider": fpsDivider,
            "video_width": Int(rgbEncoder.width),
            "video_height": Int(rgbEncoder.height),
            "frames_saved": framesSaved,
        ] as [String: Any]
        guard JSONSerialization.isValidJSONObject(info),
              let data = try? JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted, .sortedKeys]) else {
            print("Could not write \(FrameSourceFiles.capture).")
            return
        }
        try? data.write(to: datasetDirectory.appendingPathComponent(FrameSourceFiles.capture))
    }
    
   func addRawAccelerometer(data: CMAccelerometerData) {
        let acceleration = simd_double3(data.acceleration.x, data.acceleration.y, data.acceleration.z)
        latestAccelerometerData = (timestamp: data.timestamp, data: acceleration)
        tryWritingIMUData()
    }

    func addRawGyroscope(data: CMGyroData) {
        let rotationRate = simd_double3(data.rotationRate.x, data.rotationRate.y, data.rotationRate.z)
        latestGyroscopeData = (timestamp: data.timestamp, data: rotationRate)
        tryWritingIMUData()
    }

    private func tryWritingIMUData() {
        guard
            let accelerometer = latestAccelerometerData,
            let gyroscope = latestGyroscopeData
        else {
            return
        }

        // Write the row to the CSV with the most recent timestamp
        let timestamp = max(accelerometer.timestamp, gyroscope.timestamp)
        imuEncoder.add(
            timestamp: timestamp,
            linear: accelerometer.data,
            angular: gyroscope.data
        )

        // Clear the buffers after writing
        latestAccelerometerData = nil
        latestGyroscopeData = nil
    }

    /// `then`: called once the video is complete (the one file finished, or the last piece closed
    /// and the pieces joined), on any thread; `status` and recorder.json include the video's end
    /// then. The rows, the IMU and the intrinsics are complete when this returns. Before 4 Dec 2026
    /// (evening) the status was taken at once, while the video was still being finished, and did
    /// not see a last piece, a finish or a join that failed. The encoder is held until then.
    func wrapUp(then: (() -> Void)? = nil) {
        dispatchGroup.wait()
        // The source's capture.json content now, while the source is surely alive (the recording
        // screen holds it only weakly for us, and may be gone by the time the video is finished
        // or its pieces joined): no more frames come, so its counts are final.
        let capture = kind == .direct ? captureInfo?() : nil
        self.rgbEncoder.finishEncoding { [self] in
            settleStatus()
            writeLosses()
            writeCapture(capture, framesSaved: savedFrames)
            then?()
        }
        self.imuEncoder.done()
        self.odometryEncoder.done()
        self.distortionEncoder.done()
        try? depthTable?.close()
        depthTable = nil
        writeIntrinsics()
    }

    /// The video's fault first, then pieces that could not be joined; a depth or confidence
    /// picture that could not be written is reported only if the video is fine. Before 4 Dec 2026
    /// each line set the status again, so only the confidence pictures' counted and a failed video
    /// was reported as fine.
    private func settleStatus() {
        let join = rgbEncoder.join
        videoJoinFailure = join?.failure
        if self.rgbEncoder.status == .error || (join?.failure != nil && join?.pieces == 0) {
            status = .videoEncodingError    // no piece closed: there is no video at all
        } else if join?.failure != nil {
            status = .videoLeftInPieces
            print("The video's pieces were not joined: \(join!.failure!)")
        } else if self.depthEncoder.status == .frameEncodingError {
            status = .depthEncodingError
            print("Something went wrong encoding depth.")
        } else if self.confidenceEncoder.status == .encodingError {
            status = .depthEncodingError
            print("Something went wrong encoding confidence values.")
        } else {
            status = .allGood
        }
    }

    /// recorder.json, only if the recording lost something: pictures the video refused (their
    /// rows are left out too), the camera's gaps, whether the video failed (to its end: the last
    /// piece or the one file's finish) and why its pieces were not joined. A recording without it
    /// lost nothing of the sort. Written once the video is complete.
    private func writeLosses() {
        let failed = status == .videoEncodingError
        guard !refused.isEmpty || !gaps.isEmpty || failed || videoJoinFailure != nil else { return }
        var info: [String: Any] = [
            "pictures_refused": refused.count, "first_refused_s": refused.first ?? 0, "last_refused_s": refused.last ?? 0,
            "camera_gaps_s": gaps.map { [$0.0, $0.1] }, "video_failed": failed, "frames_saved": savedFrames,
            "note": "rows are written only for pictures in the video, so they stay paired; a gap is a time without camera frames (the app in the background, say)",
        ]
        if let why = videoJoinFailure {
            info["video_join_failed"] = why
            info["video_in_pieces"] = "rgb.parts is the video (every reader takes it); it is joined when the recording is opened with room"
        }
        if let data = try? JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted, .sortedKeys]) {
            try? data.write(to: datasetDirectory.appendingPathComponent("recorder.json"))
        }
    }

    private func writeIntrinsics() {
        if let cameraMatrix = lastIntrinsics {
            let rows = cameraMatrix.transpose.columns
            var csv: [String] = []
            for row in [rows.0, rows.1, rows.2] {
                let csvLine = "\(row.x), \(row.y), \(row.z)"
                csv.append(csvLine)
            }
            let contents = csv.joined(separator: "\n")
            do {
                try contents.write(to: self.cameraMatrixPath, atomically: true, encoding: String.Encoding.utf8)
            } catch let error {
                print("Could not write camera matrix. \(error.localizedDescription)")
            }
        }
    }

    // MARK: - A recording the app did not come to save

    /// recording.open in a recording's folder from its start until it is in the list
    /// (`markSaved`). If the app ends before (a crash, in a method computing during the
    /// recording say), the folder would be in no list: `recoverOpen` puts it there, at the list's
    /// next appearance. Before 4 Dec 2026 such a recording was lost from the app.
    static let openMark = "recording.open"
    private static var openNow = Set<String>()   // main thread: folders being recorded in this run

    private static func markOpen(_ directory: URL, id: UUID) {
        let info: [String: Any] = ["id": id.uuidString, "started": Date().timeIntervalSince1970]
        if let data = try? JSONSerialization.data(withJSONObject: info) {
            try? data.write(to: directory.appendingPathComponent(openMark))
        }
        DispatchQueue.main.async { openNow.insert(directory.standardizedFileURL.path) }
    }

    static func markSaved(_ directory: URL) {
        try? FileManager.default.removeItem(at: directory.appendingPathComponent(openMark))
        openNow.remove(directory.standardizedFileURL.path)
    }

    /// Folders with recording.open that no recording of this run writes and the list does not
    /// hold (`known`: the ids in the list): id, start and length (from odometry.csv), for the list.
    /// Their mark becomes recording.recovered, which stays as the sign.
    static func recoverOpen(known: Set<UUID>) -> [(directory: URL, id: UUID, started: Date, duration: Double)] {
        let fm = FileManager.default
        guard let documents = fm.urls(for: .documentDirectory, in: .userDomainMask).first,
              let folders = try? fm.contentsOfDirectory(at: documents, includingPropertiesForKeys: nil) else { return [] }
        var out: [(directory: URL, id: UUID, started: Date, duration: Double)] = []
        for folder in folders where !openNow.contains(folder.standardizedFileURL.path) {
            let mark = folder.appendingPathComponent(openMark)
            guard let data = try? Data(contentsOf: mark),
                  let info = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any],
                  let id = (info["id"] as? String).flatMap(UUID.init(uuidString:)) else { continue }
            let done = folder.appendingPathComponent("recording.recovered")
            try? fm.removeItem(at: done)
            try? fm.moveItem(at: mark, to: done)
            if known.contains(id) { continue }
            let started = Date(timeIntervalSince1970: (info["started"] as? NSNumber)?.doubleValue ?? 0)
            var duration = 0.0
            if let text = try? String(contentsOf: folder.appendingPathComponent("odometry.csv"), encoding: .utf8) {
                let times = text.split(separator: "\n").dropFirst().compactMap { Double($0.prefix { $0 != "," }.trimmingCharacters(in: .whitespaces)) }
                if let a = times.first, let b = times.last { duration = b - a }
            }
            out.append((folder, id, started, duration))
        }
        return out
    }

    static private func createDirectory(id: inout UUID) -> URL {
        let directoryId = hashUUID(id: id)
        let url = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first!
        var directory = URL(fileURLWithPath: directoryId, relativeTo: url)
        if FileManager.default.fileExists(atPath: directory.absoluteString) {
            // Just in case the first 5 characters clash, try again.
            id = UUID()
            directory = DatasetEncoder.createDirectory(id: &id)
        }
        do {
            try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true, attributes: nil)
        } catch let error as NSError {
            print("Error creating directory. \(error), \(error.userInfo)")
        }
        return directory
    }

    static private func hashUUID(id: UUID) -> String {
        var hasher: SHA256 = SHA256()
        hasher.update(data: id.uuidString.data(using: .ascii)!)
        let digest = hasher.finalize()
        var string = ""
        digest.makeIterator().prefix(5).forEach { (byte: UInt8) in
            string += String(format: "%02x", byte)
        }
        print("Hash: \(string)")
        return string
    }
}
