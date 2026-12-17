//
//  ArkitCamera.swift
//  PhoneVIO
//
//  Where the camera's pictures come from: an ARKit world-tracking session. ARKit gives the
//  picture, its time stamp on the host clock (the clock of Core Motion), the intrinsics K of
//  this very picture and ARKit's own pose, which is recorded as the reference path.
//
//  Everything after the capture (the encoders, the camera picture on the screen, the live
//  guidance) takes a `CameraFrame` and does not import ARKit.
//

import UIKit
import ARKit

/// One camera frame as everything after the capture sees it. Holds the pixel buffer, not the
/// ARFrame: whoever keeps a frame keeps only the picture.
struct CameraFrame {
    /// The picture as the sensor sees it (landscape), 420YpCbCr8BiPlanarFullRange.
    let image: CVPixelBuffer
    /// Host clock, seconds (the clock of Core Motion and ProcessInfo.systemUptime).
    let timestamp: TimeInterval
    /// K in pixels of `image` (columns.0.x fx, columns.1.y fy, columns.2.x cx, columns.2.y cy).
    let intrinsics: simd_float3x3
    /// How long this picture was exposed [s].
    let exposureDuration: TimeInterval
    /// ARKit's camera pose T_world_cam (ARFrame.camera.transform): the reference path.
    let arkitPose: simd_float4x4
}

final class ArkitCamera: NSObject, ARSessionDelegate {
    /// Every frame, on the main thread, in the order taken.
    var onFrame: ((CameraFrame) -> Void)?

    /// Whether this phone runs ARKit world tracking (not the simulator).
    let isAvailable = ARWorldTrackingConfiguration.isSupported
    /// The picture's size in the sensor's orientation (landscape); 0 x 0 where ARKit does not run.
    let imageSize: CGSize
    let framesPerSecond: Int

    private let session = ARSession()
    private let configuration = ARWorldTrackingConfiguration()
    // For the display transform (ARKit gives it per frame). Weak: ARKit keeps its current frame,
    // and a kept frame would keep its pictures.
    private weak var lastFrame: ARFrame?

    override init() {
        imageSize = configuration.videoFormat.imageResolution
        framesPerSecond = configuration.videoFormat.framesPerSecond
        super.init()
    }

    /// The camera ARKit records from, whose focus CameraControl holds while recording.
    var captureDevice: AVCaptureDevice? {
        ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera
    }

    func start() {
        session.delegate = self
        session.run(configuration)
    }

    func stop() {
        session.pause()
    }

    /// Maps normalised picture coordinates (0...1, sensor orientation) to normalised coordinates
    /// of a view of `viewportSize` on a screen turned as `orientation`, filling the view.
    func displayTransform(for orientation: UIInterfaceOrientation, viewportSize: CGSize) -> CGAffineTransform {
        lastFrame?.displayTransform(for: orientation == .unknown ? .portrait : orientation, viewportSize: viewportSize) ?? .identity
    }

    /// On the main thread (the session's delegate queue is not set), in ARKit's order.
    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        lastFrame = frame
        onFrame?(CameraFrame(image: frame.capturedImage, timestamp: frame.timestamp, intrinsics: frame.camera.intrinsics,
                             exposureDuration: frame.camera.exposureDuration, arkitPose: frame.camera.transform))
    }
}
