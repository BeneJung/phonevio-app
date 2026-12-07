//
//  ROSFrames.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge)
//
//  Frame names and axis conventions of everything the bridge publishes, and a small rigid
//  transform type. New code.
//
//  The TF tree (REP 103 axes, REP 105 names):
//
//    map                      world, z up (against gravity). ORB-SLAM3's saved trajectories
//      |                      are relative to the first keyframe's camera or IMU body, so the
//      |                      exporter turns them with the accelerometer's gravity (see
//      |                      ROSBagExport). Origin at the first camera, x its viewing
//      |                      direction made horizontal, y left. Metres; a monocular result
//      |                      has an unknown scale.
//      |  /tf, per pose
//    camera_link              the phone's camera as a body: x forward (along the optical axis),
//      |                      y left, z up (in the image). /pose and /path are this frame in map.
//      |  /tf_static
//    camera_optical_frame     the same point, optical axes (OpenCV): x right, y down,
//      |                      z forward. Images and CameraInfo carry this frame id.
//      |  /tf_static
//    imu_link                 the IMU's axes as recorded (T_imu_cam of the calibration).
//                             /imu carries this frame id.
//
//  camera_link -> camera_optical_frame is the fixed turn with quaternion
//  (x, y, z, w) = (-0.5, 0.5, -0.5, 0.5), as in every ROS camera driver.
//

import Foundation
import simd

enum ROSFrames {
    static let map = "map"
    static let cameraLink = "camera_link"
    static let cameraOptical = "camera_optical_frame"
    static let imu = "imu_link"

    /// Columns: the optical axes (x right, y down, z forward) in camera_link coordinates.
    static let R_link_optical = simd_double3x3(columns: (SIMD3(0, -1, 0), SIMD3(0, 0, -1), SIMD3(1, 0, 0)))

    /// The pose of camera_optical_frame in camera_link.
    static let T_link_optical = RigidTransform(rotation: simd_quatd(R_link_optical), translation: .zero)
}

/// A rigid transform T_ab: maps coordinates in frame b to frame a (equivalently, the pose of
/// b in a). Composition reads left to right: T_ac = T_ab * T_bc.
struct RigidTransform {
    var rotation: simd_quatd
    var translation: SIMD3<Double>

    init(rotation: simd_quatd, translation: SIMD3<Double>) {
        self.rotation = simd_normalize(rotation)
        self.translation = translation
    }

    init(R: simd_double3x3, translation: SIMD3<Double>) {
        self.init(rotation: simd_quatd(R), translation: translation)
    }

    static let identity = RigidTransform(rotation: simd_quatd(ix: 0, iy: 0, iz: 0, r: 1), translation: .zero)

    var matrix: simd_double3x3 { simd_double3x3(rotation) }

    var inverse: RigidTransform {
        let qi = rotation.inverse
        return RigidTransform(rotation: qi, translation: -qi.act(translation))
    }

    static func * (a: RigidTransform, b: RigidTransform) -> RigidTransform {
        RigidTransform(rotation: a.rotation * b.rotation, translation: a.translation + a.rotation.act(b.translation))
    }

    func apply(_ p: SIMD3<Double>) -> SIMD3<Double> { rotation.act(p) + translation }

    /// The quaternion with w >= 0 (the same rotation; makes files easier to compare).
    var canonicalRotation: simd_quatd { rotation.real < 0 ? simd_quatd(vector: -rotation.vector) : rotation }

    func pose() -> ROSPose { ROSPose(position: translation, orientation: canonicalRotation) }

    func transformStamped(stamp ns: Int64, parent: String, child: String) -> ROSTransformStamped {
        ROSTransformStamped(header: ROSHeader(nanoseconds: ns, frameId: parent), childFrameId: child,
                            translation: translation, rotation: canonicalRotation)
    }
}
