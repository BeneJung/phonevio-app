//
//  Inputs.swift
//  Our VIO
//
//  What Our VIO takes and what it gives. In: camera pictures (grey values, time, intrinsics), IMU
//  samples, the calibration between the two, and the settings, all as values; out: the poses and
//  the map (`RecordingPassResult` after a recording, `LiveOdometry.Final` live) with their log.
//  The method reads no files and no settings of its own: the app reads the recording
//  (Guidance/RecordingReader.swift) and maps its settings keys onto `OurVIOSettings`
//  (Guidance/Tuning.swift, MapView.swift's ResultSettings).
//
//  Two ways in, both the app's:
//    after a recording  `TrackingLane(config:kept:context:fx:fy:cx:cy:)`, then per part of the
//                       recording `begin`, per picture `take`, then `finishRecordingPass(context:...)`;
//    live               `LiveTracker` (`addGyro`, `process`) and `LiveOdometry` (`addGyro`,
//                       `addAccel`, `addFrame`, `finish`).
//

import Foundation
import CoreVideo
import simd

/// The method's name in logs and results (the app's `MethodNames.own` is this).
public enum OurVIOName {
    public static let own = "Our VIO"
}

/// Every setting of the method as one value: the pass's settings, with the tracker's
/// (`tracker`), the odometry's (`odometry`, with the fit to the accelerometer's in `align`), the
/// whole fit's (`wholeFitConfig`) and loop closing's (`loop`) inside. The defaults are the method's.
public typealias OurVIOSettings = RecordingPassConfig

/// One camera picture as Our VIO takes it: the app's `CameraFrame` (Helpers/FrameSource.swift)
/// without what only the capture needs.
public struct OurVIOFrame {
    public let image: CVPixelBuffer            // 420YpCbCr8BiPlanar, full range; the grey values are its first plane
    public let timestamp: TimeInterval         // s, on the IMU's clock
    public let intrinsics: simd_float3x3       // in pixels of `image`, as ARKit gives them (columns)
    public let exposureDuration: TimeInterval?

    public init(image: CVPixelBuffer, timestamp: TimeInterval, intrinsics: simd_float3x3, exposureDuration: TimeInterval? = nil) {
        self.image = image
        self.timestamp = timestamp
        self.intrinsics = intrinsics
        self.exposureDuration = exposureDuration
    }
}

/// One sample of the IMU in the device's axes, as Core Motion gives it and the recordings store
/// it (imu.csv): accelerometer in g with Core Motion's sign (minus the specific force), gyro in rad/s.
public struct OurVIOImu {
    public var t: Double                       // s, the IMU's clock
    public var accel: V3
    public var gyro: V3

    public init(t: Double, accel: V3, gyro: V3) { self.t = t; self.accel = accel; self.gyro = gyro }

    /// As a pass keeps its IMU (`TrackingLane.kept`).
    public var sample: (t: Double, a: V3, w: V3) { (t, accel, gyro) }
}

/// The camera against the IMU, and its lens: what the pass assumes unless it estimates it.
public struct OurVIOCalibration {
    /// Camera axes in the device axes, as columns: an iPhone's back camera (the default).
    public var mounting = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))
    public var leverArm = V3(0, 0, 0)          // m, the accelerometer from the camera centre, camera axes; zero: estimated
    public var delay = 0.0                     // s, from a picture's time to the IMU's clock, before it is estimated
    public var readout = 0.0                   // s, rolling shutter; 0: the picture is one instant
    public var distortionK1: Float = 0         // radial, about the principal point
    public var distortionK2: Float = 0
    public var fisheye: [Float] = []           // Kannala-Brandt k1...k4; empty: none

    public init() {}
}

extension RecordingPassConfig {
    /// The calibration part of the settings (`mounting`, `leverArm`, `assumedDelay`, `readout`,
    /// the lens).
    public var calibration: OurVIOCalibration {
        get {
            var c = OurVIOCalibration()
            c.mounting = mounting; c.leverArm = leverArm; c.delay = assumedDelay; c.readout = readout
            c.distortionK1 = distortionK1; c.distortionK2 = distortionK2; c.fisheye = fisheye
            return c
        }
        set {
            mounting = newValue.mounting; leverArm = newValue.leverArm; assumedDelay = newValue.delay; readout = newValue.readout
            distortionK1 = newValue.distortionK1; distortionK2 = newValue.distortionK2; fisheye = newValue.fisheye
        }
    }
}

/// What a pass reads of a recording besides its pictures and its IMU, read by the app from the
/// recording's files (Guidance/RecordingReader.swift, `PassContext(directory:config:)`).
public struct PassContext {
    /// The LiDAR's depth pictures, if the LiDAR term is asked for and the recording can give it.
    public var depth: LidarDepth?
    /// Why the LiDAR term was left out although asked for (for the log), nil if it was not.
    public var depthMissingReason: String?
    /// ARKit's path, if the whole fit is to start from it and the recording has one.
    public var arkitPath: ArkitPath?
    /// Whether the recording was made with ARKit and has its path (read when the whole fit is to start from it).
    public var hasArkitPath: Bool

    public init(depth: LidarDepth? = nil, depthMissingReason: String? = nil, arkitPath: ArkitPath? = nil, hasArkitPath: Bool = false) {
        self.depth = depth
        self.depthMissingReason = depthMissingReason
        self.arkitPath = arkitPath
        self.hasArkitPath = hasArkitPath
    }
}

extension TrackFrame {
    /// A camera picture as a lane takes it (`TrackFrame(camera:workingHeight:linear:)`).
    public init?(_ frame: OurVIOFrame, workingHeight: Int, linear: Bool) {
        self.init(camera: frame.image, workingHeight: workingHeight, linear: linear)
    }
}
