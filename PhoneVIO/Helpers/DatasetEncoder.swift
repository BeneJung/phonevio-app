//
//  DatasetEncoder.swift
//  PhoneVIO
//
//  Writes one recording into its folder: the video (rgb.mp4), one row per picture with ARKit's
//  pose and K (odometry.csv), the IMU (imu.csv), the last K (camera_matrix.csv) and, if the
//  recording lost pictures, recorder.json. Based on Stray Scanner's encoder by Kenneth
//  Blomqvist (Stray Robots, 2021).
//

import Foundation
import CoreVideo
import simd
import CryptoKit
import CoreMotion

final class DatasetEncoder {
    enum Status {
        case allGood
        case videoEncodingError
    }
    /// The video's writer; in pieces (`pieceSeconds`) its pieces are said to the tracker following
    /// the recording (DuringRecording.swift).
    let rgbEncoder: VideoEncoder
    private let datasetDirectory: URL
    private let odometryEncoder: OdometryEncoder
    private let imuEncoder: IMUEncoder
    private var lastIntrinsics: simd_float3x3?  // not the frame: a kept frame keeps its image
    private var dispatchGroup = DispatchGroup()
    private var currentFrame: Int = -1
    private let frameInterval: Int
    private var savedFrames: Int = 0
    /// Frames left out because the encoder was behind. Raised on the main thread, read once a
    /// second for camera.csv: under `countLock`.
    var droppedFrames: Int { countLock.lock(); defer { countLock.unlock() }; return dropped }
    private var dropped = 0
    private let countLock = NSLock()
    private let encodingSemaphore = DispatchSemaphore(value: 3) // Limit queued frames to avoid holding on to the camera's buffers
    let id: UUID
    var directory: URL { datasetDirectory }
    let rgbFilePath: URL
    let cameraMatrixPath: URL
    let odometryPath: URL
    let imuPath: URL
    /// Final once `wrapUp`'s `then` is called.
    private(set) var status = Status.allGood
    private let queue = DispatchQueue(label: "encoderQueue")

    // What the recording lost, for recorder.json (`writeLosses`): pictures the video refused
    // (encoder's queue) and gaps between camera frames of more than 0.5 s (main thread), as when
    // the app was in the background.
    private var refused: [Double] = []
    private var gaps: [(Double, Double)] = []
    private var lastFrameTime: Double?

    private var latestAccelerometerData: (timestamp: Double, data: simd_double3)?
    private var latestGyroscopeData: (timestamp: Double, data: simd_double3)?

    /// `imageSize`: the camera picture's size; the video has the same unless `videoRows` makes
    /// it smaller (the width follows the image's shape; the intrinsics in odometry.csv stay the
    /// camera's). `directory`: where to write; by default a new folder in the app's documents.
    /// `fpsDivider`: only every n-th frame is kept. The last three are for the pieces kept
    /// from before the recording (PrerollRecorder). `pieceSeconds`: the video in pieces of that
    /// length (VideoEncoder.swift), for computing during the recording.
    init(imageSize: CGSize, directory: URL? = nil, videoRows: Int? = nil, fpsDivider: Int = 1, pieceSeconds: Double? = nil) {
        var theId = UUID()
        if let directory = directory {
            try? FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true, attributes: nil)
            datasetDirectory = directory
        } else {
            datasetDirectory = DatasetEncoder.createDirectory(id: &theId)
            DatasetEncoder.markOpen(datasetDirectory, id: theId)
        }
        id = theId
        frameInterval = max(1, fpsDivider)
        var width = imageSize.width, height = imageSize.height
        if let rows = videoRows, CGFloat(rows) < height {
            width = 2 * (width * CGFloat(rows) / height / 2).rounded()
            height = CGFloat(rows)
        }
        rgbFilePath = datasetDirectory.appendingPathComponent("rgb.mp4")
        rgbEncoder = VideoEncoder(file: rgbFilePath, width: width, height: height, pieceSeconds: pieceSeconds)
        cameraMatrixPath = datasetDirectory.appendingPathComponent("camera_matrix.csv", isDirectory: false)
        odometryPath = datasetDirectory.appendingPathComponent("odometry.csv", isDirectory: false)
        odometryEncoder = OdometryEncoder(url: odometryPath)
        imuPath = datasetDirectory.appendingPathComponent("imu.csv", isDirectory: false)
        imuEncoder = IMUEncoder(url: imuPath)
    }

    /// Whether the frame is saved (not left out because the encoder is behind).
    @discardableResult
    func add(frame: CameraFrame) -> Bool {
        // The video frame's number is the counter after it is raised, so the first one is 0.
        // Before 2 Dec 2026 (and in Stray Scanner since Feb 2022) it was the counter before:
        // the first frame got the time -1/60 s, ahead of the writer's start at 0, and no
        // decoder returns it, so every picture was read with the row of the frame before it
        // (docs/OWN_VIO.md, "Every picture one frame late").
        currentFrame += 1
        let totalFrames = currentFrame
        if let before = lastFrameTime, frame.timestamp - before > 0.5 { gaps.append((before, frame.timestamp)) }
        lastFrameTime = frame.timestamp
        if currentFrame % frameInterval != 0 { return false }
        // Drop frame if encoding is backed up to avoid accumulating the camera's buffers.
        guard encodingSemaphore.wait(timeout: .now()) == .success else {
            countLock.lock(); dropped += 1; countLock.unlock()
            return false
        }
        let frameNumber = savedFrames
        savedFrames += 1
        dispatchGroup.enter()
        queue.async {
            defer {
                self.encodingSemaphore.signal()
                self.dispatchGroup.leave()
            }
            // Temporary objects of one frame are freed before the next one.
            autoreleasepool {
                // The row only for a picture the video took: pictures and rows are paired by
                // their order everywhere (the pass after the recording, Python).
                if self.rgbEncoder.add(image: frame.image, frameNumber: totalFrames, time: frame.timestamp) {
                    self.odometryEncoder.add(frame: frame, currentFrame: frameNumber)
                    self.lastIntrinsics = frame.intrinsics
                } else {
                    self.refused.append(frame.timestamp)
                }
            }
        }
        return true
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

    /// `then`: called once the video is complete, on any thread; `status` and recorder.json
    /// include the video's end then. The rows, the IMU and K are complete when this returns.
    /// The encoder is held until then.
    func wrapUp(then: (() -> Void)? = nil) {
        dispatchGroup.wait()
        rgbEncoder.finish { [self] in
            status = rgbEncoder.status == .error ? .videoEncodingError : .allGood
            writeLosses()
            then?()
        }
        imuEncoder.done()
        odometryEncoder.done()
        writeIntrinsics()
    }

    /// recorder.json, only if the recording lost something: pictures the video refused (their
    /// rows are left out too), the camera's gaps and whether the video failed. A recording without it
    /// lost nothing of the sort. Written once the video is complete.
    private func writeLosses() {
        let failed = status == .videoEncodingError
        guard !refused.isEmpty || !gaps.isEmpty || failed else { return }
        let info: [String: Any] = [
            "pictures_refused": refused.count, "first_refused_s": refused.first ?? 0, "last_refused_s": refused.last ?? 0,
            "camera_gaps_s": gaps.map { [$0.0, $0.1] }, "video_failed": failed, "frames_saved": savedFrames,
            "note": "rows are written only for pictures in the video, so they stay paired; a gap is a time without camera frames (the app in the background, say)",
        ]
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
        return string
    }
}
