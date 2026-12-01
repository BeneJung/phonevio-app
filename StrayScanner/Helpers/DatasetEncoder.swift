//
//  DatasetEncoder.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 1/2/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//

import Foundation
import ARKit
import CryptoKit
import CoreMotion

class DatasetEncoder {
    enum Status {
        case allGood
        case videoEncodingError
        case directoryCreationError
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
    /// Frames left out because the encoder was behind. Main thread only.
    public private(set) var droppedFrames: Int = 0
    private let frameInterval: Int // Only save every frameInterval-th frame.
    private let expectsDepth: Bool // False on devices without LiDAR.
    private let encodingSemaphore = DispatchSemaphore(value: 3) // Limit queued frames to avoid ARFrame retention
    // Depth and confidence images are written as PNG files, which takes longer than a frame
    // lasts at 60 per second. On the video's queue that made the video lose more than half
    // of its frames (1571 of 2720 in a recording of 30 Nov 2026). They have a queue of their
    // own now, several at a time; a depth image is left out when it is behind, the video
    // frame never. The files keep the number of their video frame.
    private let depthQueue = DispatchQueue(label: "depthEncoderQueue", qos: .utility, attributes: .concurrent)
    private let depthSemaphore = DispatchSemaphore(value: 4)
    public private(set) var skippedDepthFrames: Int = 0
    public let id: UUID
    public var directory: URL { datasetDirectory }
    public let rgbFilePath: URL // Relative to app document directory.
    public let depthFilePath: URL // Relative to app document directory.
    public let cameraMatrixPath: URL
    public let odometryPath: URL
    public let imuPath: URL
    public var status = Status.allGood
    private let queue: DispatchQueue
    
    private var latestAccelerometerData: (timestamp: Double, data: simd_double3)?
    private var latestGyroscopeData: (timestamp: Double, data: simd_double3)?


    /// `directory`: where to write; by default a new folder in the app's documents.
    /// `depth`: whether LiDAR depth is written when the session delivers it.
    /// `videoRows`: the video's height if it is to be smaller than the camera image (the
    /// width follows the image's shape); the intrinsics in odometry.csv stay the camera's.
    init(arConfiguration: ARWorldTrackingConfiguration, fpsDivider: Int = 1, directory: URL? = nil,
         depth: Bool = true, videoRows: Int? = nil) {
        self.frameInterval = fpsDivider
        self.expectsDepth = depth && arConfiguration.frameSemantics.contains(.sceneDepth)
        self.queue = DispatchQueue(label: "encoderQueue")
        
        var width = arConfiguration.videoFormat.imageResolution.width
        var height = arConfiguration.videoFormat.imageResolution.height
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
        }
        self.id = theId
        self.rgbFilePath = datasetDirectory.appendingPathComponent("rgb.mp4")
        self.rgbEncoder = VideoEncoder(file: self.rgbFilePath, width: width, height: height)
        self.depthFilePath = datasetDirectory.appendingPathComponent("depth", isDirectory: true)
        self.depthEncoder = DepthEncoder(outDirectory: self.depthFilePath)
        let confidenceFilePath = datasetDirectory.appendingPathComponent("confidence", isDirectory: true)
        self.confidenceEncoder = ConfidenceEncoder(outDirectory: confidenceFilePath)
        self.cameraMatrixPath = datasetDirectory.appendingPathComponent("camera_matrix.csv", isDirectory: false)
        self.odometryPath = datasetDirectory.appendingPathComponent("odometry.csv", isDirectory: false)
        self.odometryEncoder = OdometryEncoder(url: self.odometryPath)
        self.imuPath = datasetDirectory.appendingPathComponent("imu.csv", isDirectory: false)
        self.imuEncoder = IMUEncoder(url: self.imuPath)
        self.distortionEncoder = DistortionEncoder(datasetDirectory: datasetDirectory)
    }

    func add(frame: ARFrame) {
        let totalFrames: Int = currentFrame
        currentFrame = currentFrame + 1
        if (currentFrame % frameInterval != 0) {
            return
        }
        // Drop frame if encoding is backed up to avoid accumulating ARFrame references.
        guard encodingSemaphore.wait(timeout: .now()) == .success else {
            droppedFrames += 1
            return
        }
        let frameNumber: Int = savedFrames
        savedFrames = savedFrames + 1
        if expectsDepth, let sceneDepth = frame.sceneDepth {
            if depthSemaphore.wait(timeout: .now()) == .success {
                let depth = sceneDepth.depthMap, confidence = sceneDepth.confidenceMap   // only these are kept, not the frame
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
                skippedDepthFrames += 1
            }
        } else if expectsDepth {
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
            self.rgbEncoder.add(frame: VideoEncoderInput(buffer: frame.capturedImage, time: frame.timestamp), currentFrame: totalFrames)
            self.odometryEncoder.add(frame: frame, currentFrame: frameNumber)
            self.distortionEncoder.add(frame: frame, currentFrame: frameNumber)
            self.lastIntrinsics = frame.camera.intrinsics
            }
        }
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

    /// `then`: called once the video file is complete, on any thread.
    func wrapUp(then: (() -> Void)? = nil) {
        dispatchGroup.wait()
        self.rgbEncoder.finishEncoding(then: then)
        self.imuEncoder.done()
        self.odometryEncoder.done()
        self.distortionEncoder.done()
        writeIntrinsics()
        switch self.rgbEncoder.status {
            case .allGood:
                status = .allGood
            case .error:
                status = .videoEncodingError
        }
        switch self.depthEncoder.status {
            case .allGood:
                status = .allGood
            case .frameEncodingError:
                status = .videoEncodingError
                print("Something went wrong encoding depth.")
        }
        switch self.confidenceEncoder.status {
            case .allGood:
                status = .allGood
            case .encodingError:
                status = .videoEncodingError
                print("Something went wrong encoding confidence values.")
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
