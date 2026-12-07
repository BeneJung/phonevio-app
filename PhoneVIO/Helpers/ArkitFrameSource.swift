//
//  ArkitFrameSource.swift
//  PhoneVIO
//
//  The camera's frames from an ARKit world-tracking session: the default source, and until
//  5 Dec 2026 the only one (FrameSource.swift). What it hands on is taken from the ARFrame by
//  the same expressions the encoders, the renderer and the live guidance used on the frame
//  itself before, so a recording made this way is byte for byte what it was: the same files,
//  columns and values, and no file of the camera-only mode (no capture.json, no depth.csv).
//
//  The only file after the capture that imports ARKit.
//

import Foundation
import UIKit
import ARKit
import AVFoundation

final class ArkitFrameSource: NSObject, FrameSource, ARSessionDelegate {
    let kind: CaptureSourceKind = .arkit
    weak var delegate: FrameSourceDelegate?
    let isAvailable: Bool
    let format: FrameSourceFormat

    private let session = ARSession()
    private let configuration = ARWorldTrackingConfiguration()
    // The frame last delivered, for the display transform (ARKit gives it per frame). Not kept
    // here: ARKit keeps its current frame, and a kept frame would keep its pictures.
    private weak var lastFrame: ARFrame?

    /// `depth`: record the LiDAR's depth where the phone has one (LidarDepthUserDefaultsKey).
    init(depth: Bool) {
        isAvailable = ARWorldTrackingConfiguration.isSupported
        // Depth is optional: devices without LiDAR record RGB, odometry and IMU only.
        if depth && ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
            configuration.frameSemantics.insert(.sceneDepth)
        }
        // Where ARKit does not run (the simulator), its video format is 0 x 0.
        let video = configuration.videoFormat
        format = FrameSourceFormat(width: Int(video.imageResolution.width), height: Int(video.imageResolution.height),
                                   framesPerSecond: video.framesPerSecond,
                                   depth: configuration.frameSemantics.contains(.sceneDepth))
        super.init()
    }

    /// The camera ARKit records from, whose focus and exposure CameraControl holds.
    var captureDevice: AVCaptureDevice? {
        ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera
    }

    /// The configuration is run at every start, as it was at every appearance of the recording
    /// screen before 5 Dec 2026.
    func start() {
        session.delegate = self
        session.run(configuration)
    }

    func stop() {
        session.pause()
    }

    func displayTransform(for orientation: FrameDisplayOrientation, viewportSize: CGSize) -> CGAffineTransform {
        if let frame = lastFrame {
            return frame.displayTransform(for: UIInterfaceOrientation(rawValue: orientation.rawValue) ?? .portrait,
                                          viewportSize: viewportSize)
        }
        return FrameDisplay.transform(imageSize: format.size, orientation: orientation, viewportSize: viewportSize)
    }

    /// An ARKit recording has no capture.json.
    func captureInfo() -> [String: Any]? { nil }

    /// On the main thread (the session's delegate queue is not set), in ARKit's order. ARKit's
    /// errors are not reported: none were handled before 5 Dec 2026 either.
    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        lastFrame = frame
        let calibration = frame.capturedDepthData?.cameraCalibrationData
        let camera = CameraFrame(
            image: frame.capturedImage,
            timestamp: frame.timestamp,
            intrinsics: frame.camera.intrinsics,
            exposureDuration: frame.camera.exposureDuration,
            iso: nil,
            lensPosition: nil,
            depth: frame.sceneDepth.map {
                FrameDepth(depthMap: $0.depthMap, confidenceMap: $0.confidenceMap, timestamp: nil,
                           accuracyAbsolute: nil, qualityHigh: nil, filtered: nil)
            },
            arkitPose: frame.camera.transform,
            lensDistortionCenter: calibration?.lensDistortionCenter,
            lensDistortionLookupTable: calibration?.lensDistortionLookupTable)
        delegate?.frameSource(self, didOutput: camera)
    }
}
