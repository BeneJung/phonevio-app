//
//  FrameSource.swift
//  PhoneVIO
//
//  Where the camera's pictures come from. Everything after the capture (the encoders, the
//  pre-recording, the camera picture on the screen, the live guidance and the methods that
//  follow the recording) takes its frames through this interface and does not import ARKit.
//
//  Two sources (5 Dec 2026):
//  - ARKit (ArkitFrameSource.swift), the default: an ARKit world-tracking session, as every
//    recording was made until 5 Dec 2026. Its recordings stay byte for byte as they were.
//  - The camera alone (DirectFrameSource.swift): an AVCaptureSession on the rear wide camera,
//    optionally with the LiDAR's depth, with the camera settings of DirectCameraSettings.swift.
//    No ARKit, so no ARKit pose: such a recording has none, and nothing may stand in for one.
//
//  Both deliver the picture as the sensor sees it (landscape, neither turned nor mirrored, as
//  ARKit's capturedImage), 8-bit YCbCr 4:2:0 bi-planar full range, and time stamps on the host
//  clock in seconds (the clock of ARFrame.timestamp, Core Motion and ProcessInfo.systemUptime).
//
//  Only Foundation, CoreVideo, CoreGraphics, simd and AVFoundation here, so that the interface
//  can be used where ARKit is not.
//

import Foundation
import CoreVideo
import CoreGraphics
import AVFoundation
import simd

/// Which source the recording screen opens with (Settings, "Camera"). Read each time the
/// recording screen opens; a change takes effect the next time.
let CaptureSourceUserDefaultsKey: String = "CaptureSource"

enum CaptureSourceKind: String, CaseIterable {
    case arkit      // default: an ARKit session, as until 5 Dec 2026
    case direct     // the camera alone (AVCaptureSession), no ARKit

    /// The choice in the settings; ARKit unless the camera alone was chosen.
    static var current: CaptureSourceKind {
        UserDefaults.standard.string(forKey: CaptureSourceUserDefaultsKey).flatMap(CaptureSourceKind.init(rawValue:)) ?? .arkit
    }

    var title: String {
        switch self {
        case .arkit: return "ARKit"
        case .direct: return "Camera only"
        }
    }
}

/// The files that only a recording made with the camera alone has (RECORDING_FORMAT.md).
/// A recording made with ARKit has neither, as before 5 Dec 2026.
enum FrameSourceFiles {
    /// The source and every camera setting chosen and applied, as JSON. Written when the
    /// recording starts and again, with the final counts, when it is wrapped up.
    static let capture = "capture.json"
    /// Per frame with depth: when the depth was measured and what AVFoundation says of it.
    static let depthTable = "depth.csv"
    /// The version of capture.json's layout.
    static let captureFormatVersion = 1
}

/// How the screen is turned, as UIInterfaceOrientation's raw values, so that
/// `FrameDisplayOrientation(rawValue: orientation.rawValue)` converts and back. ARKit is handed
/// the orientation as it is (unknown included); `FrameDisplay` takes unknown as portrait.
enum FrameDisplayOrientation: Int {
    case unknown = 0
    case portrait = 1
    case portraitUpsideDown = 2
    case landscapeRight = 3     // home button (bottom of the phone) on the right: the sensor's own orientation
    case landscapeLeft = 4
}

/// A depth picture that belongs to a camera frame.
struct FrameDepth {
    /// Metres, kCVPixelFormatType_DepthFloat32 (as ARKit's sceneDepth.depthMap). 0 or NaN: no depth.
    let depthMap: CVPixelBuffer
    /// ARKit only: 0 low, 1 medium, 2 high per pixel, kCVPixelFormatType_OneComponent8. The camera
    /// alone has none (AVDepthData has no confidence per pixel): nil, never made up.
    let confidenceMap: CVPixelBuffer?
    /// The camera alone: when the depth was measured, host clock [s]. nil for ARKit (its depth
    /// belongs to the frame's time stamp).
    let timestamp: TimeInterval?
    /// The camera alone: AVDepthData.depthDataAccuracy is absolute (true) or relative (false).
    let accuracyAbsolute: Bool?
    /// The camera alone: AVDepthData.depthDataQuality is high (true) or low (false).
    let qualityHigh: Bool?
    /// The camera alone: AVDepthData.isDepthDataFiltered (holes filled and smoothed over time).
    let filtered: Bool?
}

/// One camera frame as every consumer after the capture sees it. Holds the pixel buffers, not
/// the frame object of the source (ARFrame, CMSampleBuffer): whoever keeps a frame keeps only these.
struct CameraFrame {
    /// The picture as the sensor sees it, 420YpCbCr8BiPlanarFullRange (like ARKit's capturedImage).
    let image: CVPixelBuffer
    /// Host clock, seconds (the clock of ARFrame.timestamp and Core Motion).
    let timestamp: TimeInterval
    /// Pinhole intrinsics in pixels of `image` (columns.0.x fx, columns.1.y fy, columns.2.x cx,
    /// columns.2.y cy), as ARKit's camera.intrinsics.
    let intrinsics: simd_float3x3
    /// How long this picture was exposed [s]; ARKit always gives it, the camera alone where
    /// AVFoundation says (the picture's Exif attachment, else the device's value at delivery).
    let exposureDuration: TimeInterval?
    /// The camera alone: ISO of this picture (Exif attachment, else the device's value). nil for ARKit.
    let iso: Float?
    /// The camera alone: the lens position 0...1 at delivery (AVCaptureDevice.lensPosition). nil for ARKit.
    let lensPosition: Float?
    /// Depth for this frame, if depth is recorded and this frame has it.
    let depth: FrameDepth?
    /// ARKit only: the camera's pose as ARKit tracked it (ARFrame.camera.transform), so that
    /// odometry.csv keeps ARKit's poses byte for byte. Always nil from the camera alone, and
    /// nothing may put another pose here: a recording without it has no ARKit path.
    let arkitPose: simd_float4x4?
    /// The lens distortion centre of the source's calibration, in pixels of its reference size:
    /// ARKit from capturedDepthData (none on the rear camera), the camera alone from the depth's
    /// calibration when depth is recorded. nil: none given.
    let lensDistortionCenter: CGPoint?
    /// The lens distortion lookup table of the same calibration (AVCameraCalibrationData), as written
    /// to distortion/NNNNNN.bin. nil: none given.
    let lensDistortionLookupTable: Data?
}

/// What a source delivers: the picture's size in the sensor's orientation (landscape), the
/// frame rate it is set to, and whether depth comes with the frames.
struct FrameSourceFormat: Equatable {
    var width: Int
    var height: Int
    var framesPerSecond: Int
    var depth: Bool

    /// Not known (ARKit in the simulator, a camera that could not be set up).
    static let unknown = FrameSourceFormat(width: 0, height: 0, framesPerSecond: 0, depth: false)

    var isKnown: Bool { width > 0 && height > 0 }
    var size: CGSize { CGSize(width: width, height: height) }
}

/// Told about frames and failures, always on the main thread.
protocol FrameSourceDelegate: AnyObject {
    /// A camera frame, in the order taken. Main thread, as ARKit's session delegate was.
    func frameSource(_ source: FrameSource, didOutput frame: CameraFrame)
    /// The source cannot deliver (no camera, access denied, the session failed). Main thread.
    func frameSource(_ source: FrameSource, didFail message: String)
}

/// A source of camera frames for the recording screen.
protocol FrameSource: AnyObject {
    var kind: CaptureSourceKind { get }
    var delegate: FrameSourceDelegate? { get set }
    /// Whether this phone can deliver frames this way at all (ARKit world tracking supported;
    /// a rear camera found with a usable format). Valid right after init.
    var isAvailable: Bool { get }
    /// What the frames will be like. Valid right after init (`FrameSourceFormat.unknown` where
    /// nothing can be delivered), and the same for the source's whole life.
    var format: FrameSourceFormat { get }
    /// The camera whose focus, exposure and white balance may be held while recording
    /// (CameraControl), and whose state camera.csv logs. ARKit's configurable primary camera,
    /// or the device the camera alone runs.
    var captureDevice: AVCaptureDevice? { get }
    /// Starts delivering frames (again, after `stop`). Returns at once; the frames and any
    /// failure come to the delegate on the main thread.
    func start()
    /// Stops delivering frames; `start` may follow.
    func stop()
    /// Maps normalised coordinates of the picture (0...1, sensor orientation) to normalised
    /// coordinates of a view of `viewportSize` on a screen turned as `orientation`, filling the
    /// view (as ARFrame.displayTransform). For the frame last delivered.
    func displayTransform(for orientation: FrameDisplayOrientation, viewportSize: CGSize) -> CGAffineTransform
    /// The content of capture.json (`FrameSourceFiles.capture`): the source and every setting
    /// chosen and applied, with the counts so far. nil for ARKit, whose recordings have no such file.
    func captureInfo() -> [String: Any]?
}

/// The display transform worked out from the picture's size, as ARKit's displayTransform gives
/// it: a quarter turn for portrait (the fixed `vertexData` of CameraRenderer before 4 Dec 2026),
/// none for landscapeRight, half a turn for landscapeLeft, then scaled about the centre so that
/// the picture fills the view (aspect fill: what does not fit is cut off evenly on two sides).
/// Used by the camera alone; ARKit gives its own.
enum FrameDisplay {
    static func transform(imageSize: CGSize, orientation: FrameDisplayOrientation, viewportSize: CGSize) -> CGAffineTransform {
        // Picture (u, v) to the picture as shown on the turned screen (x, y), both 0...1:
        // x = a u + c v + tx, y = b u + d v + ty.
        let turn: CGAffineTransform
        let upright: Bool
        switch orientation {
        case .landscapeRight:
            turn = .identity
            upright = false
        case .portrait, .unknown:
            turn = CGAffineTransform(a: 0, b: 1, c: -1, d: 0, tx: 1, ty: 0)            // (1 - v, u)
            upright = true
        case .landscapeLeft:
            turn = CGAffineTransform(a: -1, b: 0, c: 0, d: -1, tx: 1, ty: 1)           // (1 - u, 1 - v)
            upright = false
        case .portraitUpsideDown:
            turn = CGAffineTransform(a: 0, b: -1, c: 1, d: 0, tx: 0, ty: 1)            // (v, 1 - u)
            upright = true
        }
        guard imageSize.width > 0, imageSize.height > 0, viewportSize.width > 0, viewportSize.height > 0 else { return turn }
        let shown = upright ? CGSize(width: imageSize.height, height: imageSize.width) : imageSize
        let shownAspect = shown.width / shown.height
        let viewAspect = viewportSize.width / viewportSize.height
        // The picture fills the view: across if the view is wider than the picture, else top to
        // bottom; the other direction reaches past the view by the factor k.
        var kx: CGFloat = 1, ky: CGFloat = 1
        if viewAspect > shownAspect {
            ky = viewAspect / shownAspect
        } else {
            kx = shownAspect / viewAspect
        }
        let fill = CGAffineTransform(a: kx, b: 0, c: 0, d: ky, tx: 0.5 * (1 - kx), ty: 0.5 * (1 - ky))
        return turn.concatenating(fill)
    }

    /// A time stamp of `clock` (an AVCaptureSession's synchronizationClock) on the host clock, in
    /// seconds: the clock of ARFrame.timestamp, Core Motion and ProcessInfo.systemUptime. Without
    /// a clock the time is taken as already on the host clock.
    static func hostSeconds(_ time: CMTime, from clock: CMClock?) -> TimeInterval {
        guard let clock = clock else { return CMTimeGetSeconds(time) }
        return CMTimeGetSeconds(CMSyncConvertTime(time, from: clock, to: CMClockGetHostTimeClock()))
    }
}
