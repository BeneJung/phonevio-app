//
//  SettingsStereo.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The parts of ORB-SLAM3's Settings (src/Settings.cc, include/Settings.h, commit 4452a3c) that
//  the stereo, stereo-inertial, RGB-D and fisheye modes need (README.md E11, and the camera
//  reading for E5), as free functions over the port's YAML reader (FileStorage / FileNode in
//  Settings.swift), so that wiring them into ORB_SLAM3.Settings is mechanical:
//  readCamera1 (all three models: PinHole, Rectified, KannalaBrandt8 with the lapping area),
//  readCamera2 (second pinhole or KannalaBrandt8 camera, Stereo.T_c1_c2 / Stereo.b, baseline, bf,
//  Stereo.ThDepth), readImageInfo with the stereo branches of the resize (Camera.newWidth /
//  newHeight for both cameras and the lapping areas), readRGBD, precomputeRectificationMaps and the
//  image preprocessing of System::TrackStereo (rectification with cv::remap). The OpenCV functions
//  are in CVStereoRectify.swift. The constructor's call order is in ORB_SLAM3.Settings.init
//  (Settings.swift).
//  What was changed: C++ members become fields of plain structs; cv::Mat maps become CVFloatMap;
//  cv::Size a (width, height) tuple; exit(-1) is fatalError with the C++ message.
//  Kept on purpose: Settings::camera2DistortionCoef() returns a cv::Mat of vPinHoleDistorsion2_.size()
//  rows over vPinHoleDistorsion1_.data(), so camera 2 is rectified with camera 1's distortion
//  coefficients (an upstream bug); settingsCamera2DistortionCoef reproduces it (when camera 1 has no
//  coefficients and camera 2 has some, the C++ throws an uncaught cv::Exception and aborts: the port
//  stops; when camera 2 has more coefficients than camera 1 the C++ reads past the vector, which is
//  undefined; the port then pads with zeros). Likewise, for a KannalaBrandt8 camera 2,
//  Settings::readCamera2 reads Camera1.k1 ... k4 (not Camera2.k*) as the second camera's distortion
//  (Settings.cc readCamera2, an upstream bug); settingsReadCamera2 reproduces it.
//  bNeedToResize2_ is never set by the C++ and stays false.
//
//  Wired in (4 Dec 2026): ORB_SLAM3.Settings.init (Settings.swift) calls these functions in the order
//  of the C++ constructor and stores their results in its members of the C++ names:
//  - settingsReadCamera1(fs, sensor) -> SettingsCamera1: Settings::readCamera1. Reads Camera.type,
//    Camera1.*. Writes cameraType_, calibration1_, originalCalib1_, vPinHoleDistorsion1_,
//    bNeedToUndistort_ (and, for KannalaBrandt8 with STEREO / IMU_STEREO, calibration1_'s
//    mvLappingArea).
//  - settingsReadCamera2(fs, cameraType_, calibration1_) -> SettingsCamera2: Settings::readCamera2,
//    called for STEREO and IMU_STEREO. Writes bNeedToRectify_, calibration2_, originalCalib2_,
//    vPinHoleDistorsion2_, Tlr_, b_, bf_, thDepth_.
//  - settingsReadImageInfo(fs, sensor_, cameraType_, bNeedToRectify_, calibration1_, calibration2_)
//    -> SettingsImageInfo: Settings::readImageInfo with the stereo branches. Writes originalImSize_,
//    newImSize_, bNeedToResize1_, fps_, bRGB_, and the scaled parameters and lapping areas of the
//    camera objects in place (reference types, as the C++ pointers).
//  - settingsReadRGBD(fs, calibration1_) -> SettingsRGBD: Settings::readRGBD, for RGBD and IMU_RGBD.
//    Writes depthMapFactor_, thDepth_, b_, bf_.
//  - settingsPrecomputeRectificationMaps(sensor_, calibration1_, calibration2_, vPinHoleDistorsion1_,
//    vPinHoleDistorsion2_, Tlr_, newImSize_, b_, Tbc_) -> SettingsRectification: when
//    bNeedToRectify_. Gives M1l_, M2l_, M1r_, M2r_ (the class keeps the whole result in
//    rectification_; getters M1l() ... M2r()), bf_, Tbc_ (IMU_STEREO only) and overwrites
//    calibration1_'s fx, fy, cx, cy in place.
//  - settingsRectifyStereo(imLeft, imRight, rect): the needToRectify() branch of System::TrackStereo
//    (cv::remap INTER_LINEAR of both images). The needToResize() branch there uses cv::resize, which
//    OrbCV.swift (E19) ports.
//  - settingsCamera2DistortionCoef: the class's camera2DistortionCoef().
//  scripts/oss_check/cameras-settings verifies that the class gives the same members and maps as the C++.
//
//  Exactness: the same float / double operations as the C++ (int lapping area *= float scale is
//  (int)((float)lap * scale)). scripts/settings_stereo_check found every Settings member identical to
//  the C++ for 59 yaml cases (19 with rectification maps, all four maps bit-exact), and the port stops
//  wherever the C++ stops (18 cases); see CVStereoRectify.swift for the OpenCV parts.
//  Input images: System::TrackStereo remaps the images before any grey conversion; only 8-bit grey
//  images are ported (cvRemapLinear8u). Colour stereo input would need the 3-channel remap.
//
//  settingsReadCamera2 and settingsCamera2DistortionCoef reproduce the upstream camera-1 coefficients
//  described under "Kept on purpose" above.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

// MARK: - readParameter (Settings.cc), private copies of the class's readers

private func ssCerr(_ message: String) {
    FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
}

/// Settings::readParameter<float>
private func ssReadFloat(_ fs: FileStorage, _ name: String, _ found: inout Bool, _ required: Bool = true) -> Float {
    let node = fs[name]
    if node.empty() {
        if required { fatalError("\(name) required parameter does not exist, aborting...") }
        ssCerr("\(name) optional parameter does not exist...")
        found = false
        return 0.0
    } else if !node.isReal() {
        fatalError("\(name) parameter must be a real number, aborting...")
    }
    found = true
    return Float(node.real())
}

/// Settings::readParameter<int>
private func ssReadInt(_ fs: FileStorage, _ name: String, _ found: inout Bool, _ required: Bool = true) -> Int {
    let node = fs[name]
    if node.empty() {
        if required { fatalError("\(name) required parameter does not exist, aborting...") }
        ssCerr("\(name) optional parameter does not exist...")
        found = false
        return 0
    } else if !node.isInt() {
        fatalError("\(name) parameter must be an integer number, aborting...")
    }
    found = true
    return node.toInt()
}

/// Settings::readParameter<string>
private func ssReadString(_ fs: FileStorage, _ name: String, _ found: inout Bool, _ required: Bool = true) -> String {
    let node = fs[name]
    if node.empty() {
        if required { fatalError("\(name) required parameter does not exist, aborting...") }
        ssCerr("\(name) optional parameter does not exist...")
        found = false
        return String()
    } else if !node.isString() {
        fatalError("\(name) parameter must be a string, aborting...")
    }
    found = true
    return node.string()
}

/// Settings::readParameter<cv::Mat> followed by Converter::toSophus (the only use of a matrix):
/// the Matrix4f that toSophus reads with at<float> (FileStorageMat.toSophusView).
private func ssReadMatToSophus(_ fs: FileStorage, _ name: String, _ found: inout Bool) -> Sophus.SE3f {
    let node = fs[name]
    if node.empty() { fatalError("\(name) required parameter does not exist, aborting...") }
    found = true
    do {
        return Converter.toSophus(try node.mat().toSophusView())
    } catch let e as FileStorageError {
        fatalError("\(name): \(e.message)")
    } catch {
        fatalError("\(name): \(error)")
    }
}

// MARK: - readCamera1

/// What Settings::readCamera1 writes.
struct SettingsCamera1 {
    var cameraType: ORB_SLAM3.Settings.CameraType
    var calibration1: GeometricCamera
    var originalCalib1: GeometricCamera
    var vPinHoleDistorsion1: [Float]
    var bNeedToUndistort: Bool
}

/// Settings::readCamera1 for PinHole, Rectified and KannalaBrandt8. sensor: System::eSensor raw value.
func settingsReadCamera1(_ fSettings: FileStorage, _ sensor: Int) -> SettingsCamera1 {
    var found = false
    let MONOCULAR = 0, STEREO = 1, IMU_MONOCULAR = 3, IMU_STEREO = 4

    // Read camera model
    let cameraModel = ssReadString(fSettings, "Camera.type", &found)

    var vCalibration: [Float] = []
    var vPinHoleDistorsion1: [Float] = []
    var bNeedToUndistort = false
    if cameraModel == "PinHole" {
        // Read intrinsic parameters
        let fx = ssReadFloat(fSettings, "Camera1.fx", &found)
        let fy = ssReadFloat(fSettings, "Camera1.fy", &found)
        let cx = ssReadFloat(fSettings, "Camera1.cx", &found)
        let cy = ssReadFloat(fSettings, "Camera1.cy", &found)

        vCalibration = [fx, fy, cx, cy]

        let calibration1 = Pinhole(vCalibration)
        let originalCalib1 = Pinhole(vCalibration)

        // Check if it is a distorted PinHole
        _ = ssReadFloat(fSettings, "Camera1.k1", &found, false)
        if found {
            _ = ssReadFloat(fSettings, "Camera1.k3", &found, false)
            if found {
                vPinHoleDistorsion1 = [Float](repeating: 0, count: 5)
                vPinHoleDistorsion1[4] = ssReadFloat(fSettings, "Camera1.k3", &found)
            } else {
                vPinHoleDistorsion1 = [Float](repeating: 0, count: 4)
            }
            vPinHoleDistorsion1[0] = ssReadFloat(fSettings, "Camera1.k1", &found)
            vPinHoleDistorsion1[1] = ssReadFloat(fSettings, "Camera1.k2", &found)
            vPinHoleDistorsion1[2] = ssReadFloat(fSettings, "Camera1.p1", &found)
            vPinHoleDistorsion1[3] = ssReadFloat(fSettings, "Camera1.p2", &found)
        }

        // Check if we need to correct distortion from the images
        if (sensor == MONOCULAR || sensor == IMU_MONOCULAR) && vPinHoleDistorsion1.count != 0 {
            bNeedToUndistort = true
        }
        return SettingsCamera1(cameraType: .PinHole, calibration1: calibration1, originalCalib1: originalCalib1,
                               vPinHoleDistorsion1: vPinHoleDistorsion1, bNeedToUndistort: bNeedToUndistort)
    } else if cameraModel == "Rectified" {
        // Read intrinsic parameters
        let fx = ssReadFloat(fSettings, "Camera1.fx", &found)
        let fy = ssReadFloat(fSettings, "Camera1.fy", &found)
        let cx = ssReadFloat(fSettings, "Camera1.cx", &found)
        let cy = ssReadFloat(fSettings, "Camera1.cy", &found)

        vCalibration = [fx, fy, cx, cy]

        // Rectified images are assumed to be ideal PinHole images (no distortion)
        return SettingsCamera1(cameraType: .Rectified, calibration1: Pinhole(vCalibration),
                               originalCalib1: Pinhole(vCalibration), vPinHoleDistorsion1: [],
                               bNeedToUndistort: false)
    } else if cameraModel == "KannalaBrandt8" {
        // Read intrinsic parameters
        let fx = ssReadFloat(fSettings, "Camera1.fx", &found)
        let fy = ssReadFloat(fSettings, "Camera1.fy", &found)
        let cx = ssReadFloat(fSettings, "Camera1.cx", &found)
        let cy = ssReadFloat(fSettings, "Camera1.cy", &found)

        let k0 = ssReadFloat(fSettings, "Camera1.k1", &found)
        let k1 = ssReadFloat(fSettings, "Camera1.k2", &found)
        let k2 = ssReadFloat(fSettings, "Camera1.k3", &found)
        let k3 = ssReadFloat(fSettings, "Camera1.k4", &found)

        vCalibration = [fx, fy, cx, cy, k0, k1, k2, k3]

        let calibration1 = KannalaBrandt8(vCalibration)
        let originalCalib1 = KannalaBrandt8(vCalibration)

        if sensor == STEREO || sensor == IMU_STEREO {
            let colBegin = ssReadInt(fSettings, "Camera1.overlappingBegin", &found)
            let colEnd = ssReadInt(fSettings, "Camera1.overlappingEnd", &found)
            let vOverlapping = [colBegin, colEnd]

            calibration1.mvLappingArea = vOverlapping
        }
        return SettingsCamera1(cameraType: .KannalaBrandt, calibration1: calibration1, originalCalib1: originalCalib1,
                               vPinHoleDistorsion1: [], bNeedToUndistort: false)
    } else {
        fatalError("Error: \(cameraModel) not known")
    }
}

// MARK: - readCamera2

/// What Settings::readCamera2 writes. For a Rectified camera there is no second camera object and
/// Tlr stays the identity (Sophus' default).
struct SettingsCamera2 {
    var bNeedToRectify: Bool = false
    var calibration2: GeometricCamera? = nil
    var originalCalib2: GeometricCamera? = nil
    var vPinHoleDistorsion2: [Float] = []
    var Tlr = Sophus.SE3f()
    var b: Float = 0
    var bf: Float = 0
    var thDepth: Float = 0
}

/// Settings::readCamera2 (STEREO and IMU_STEREO).
func settingsReadCamera2(_ fSettings: FileStorage, _ cameraType: ORB_SLAM3.Settings.CameraType,
                         _ calibration1: GeometricCamera) -> SettingsCamera2 {
    var found = false
    var out = SettingsCamera2()
    var vCalibration: [Float] = []
    if cameraType == .PinHole {
        out.bNeedToRectify = true

        // Read intrinsic parameters
        let fx = ssReadFloat(fSettings, "Camera2.fx", &found)
        let fy = ssReadFloat(fSettings, "Camera2.fy", &found)
        let cx = ssReadFloat(fSettings, "Camera2.cx", &found)
        let cy = ssReadFloat(fSettings, "Camera2.cy", &found)

        vCalibration = [fx, fy, cx, cy]

        out.calibration2 = Pinhole(vCalibration)
        out.originalCalib2 = Pinhole(vCalibration)

        // Check if it is a distorted PinHole
        _ = ssReadFloat(fSettings, "Camera2.k1", &found, false)
        if found {
            _ = ssReadFloat(fSettings, "Camera2.k3", &found, false)
            if found {
                out.vPinHoleDistorsion2 = [Float](repeating: 0, count: 5)
                out.vPinHoleDistorsion2[4] = ssReadFloat(fSettings, "Camera2.k3", &found)
            } else {
                out.vPinHoleDistorsion2 = [Float](repeating: 0, count: 4)
            }
            out.vPinHoleDistorsion2[0] = ssReadFloat(fSettings, "Camera2.k1", &found)
            out.vPinHoleDistorsion2[1] = ssReadFloat(fSettings, "Camera2.k2", &found)
            out.vPinHoleDistorsion2[2] = ssReadFloat(fSettings, "Camera2.p1", &found)
            out.vPinHoleDistorsion2[3] = ssReadFloat(fSettings, "Camera2.p2", &found)
        }
    } else if cameraType == .KannalaBrandt {
        // Read intrinsic parameters
        let fx = ssReadFloat(fSettings, "Camera2.fx", &found)
        let fy = ssReadFloat(fSettings, "Camera2.fy", &found)
        let cx = ssReadFloat(fSettings, "Camera2.cx", &found)
        let cy = ssReadFloat(fSettings, "Camera2.cy", &found)

        // the C++ reads camera 1's distortion here (Camera1.k1 ... k4)
        let k0 = ssReadFloat(fSettings, "Camera1.k1", &found)
        let k1 = ssReadFloat(fSettings, "Camera1.k2", &found)
        let k2 = ssReadFloat(fSettings, "Camera1.k3", &found)
        let k3 = ssReadFloat(fSettings, "Camera1.k4", &found)

        vCalibration = [fx, fy, cx, cy, k0, k1, k2, k3]

        let calibration2 = KannalaBrandt8(vCalibration)
        out.calibration2 = calibration2
        out.originalCalib2 = KannalaBrandt8(vCalibration)

        let colBegin = ssReadInt(fSettings, "Camera2.overlappingBegin", &found)
        let colEnd = ssReadInt(fSettings, "Camera2.overlappingEnd", &found)
        let vOverlapping = [colBegin, colEnd]

        calibration2.mvLappingArea = vOverlapping
    }

    // Load stereo extrinsic calibration
    if cameraType == .Rectified {
        out.b = ssReadFloat(fSettings, "Stereo.b", &found)
        out.bf = out.b * calibration1.getParameter(0)
    } else {
        out.Tlr = ssReadMatToSophus(fSettings, "Stereo.T_c1_c2", &found)

        // TODO (C++): also search for Trl and invert if necessary

        out.b = eigenNorm(out.Tlr.translation())
        out.bf = out.b * calibration1.getParameter(0)
    }

    out.thDepth = ssReadFloat(fSettings, "Stereo.ThDepth", &found)
    return out
}

// MARK: - readImageInfo

/// What Settings::readImageInfo writes (besides the camera parameters it scales in place).
struct SettingsImageInfo {
    var originalImSize: (width: Int, height: Int)
    var newImSize: (width: Int, height: Int)
    var bNeedToResize1: Bool
    var fps: Float
    var bRGB: Bool
}

/// (int) lapping *= float scale: (int)((float)lapping * scale)
@inline(__always) private func scaleLapping(_ v: Int, _ s: Float) -> Int { cppInt(Float(v) * s) }

/// Settings::readImageInfo, with the stereo branches (second camera, lapping areas).
func settingsReadImageInfo(_ fSettings: FileStorage, _ sensor: Int, _ cameraType: ORB_SLAM3.Settings.CameraType,
                           _ bNeedToRectify: Bool, _ calibration1: GeometricCamera,
                           _ calibration2: GeometricCamera?) -> SettingsImageInfo {
    var found = false
    let STEREO = 1, IMU_STEREO = 4
    var bNeedToResize1 = false
    // Read original and desired image dimensions
    let originalRows = ssReadInt(fSettings, "Camera.height", &found)
    let originalCols = ssReadInt(fSettings, "Camera.width", &found)
    let originalImSize = (width: originalCols, height: originalRows)

    var newImSize = originalImSize
    let newHeigh = ssReadInt(fSettings, "Camera.newHeight", &found, false)
    if found {
        bNeedToResize1 = true
        newImSize.height = newHeigh

        if !bNeedToRectify {
            // Update calibration
            let scaleRowFactor = Float(newImSize.height) / Float(originalImSize.height)
            calibration1.setParameter(calibration1.getParameter(1) * scaleRowFactor, 1)
            calibration1.setParameter(calibration1.getParameter(3) * scaleRowFactor, 3)

            if (sensor == STEREO || sensor == IMU_STEREO) && cameraType != .Rectified {
                calibration2!.setParameter(calibration2!.getParameter(1) * scaleRowFactor, 1)
                calibration2!.setParameter(calibration2!.getParameter(3) * scaleRowFactor, 3)
            }
        }
    }

    let newWidth = ssReadInt(fSettings, "Camera.newWidth", &found, false)
    if found {
        bNeedToResize1 = true
        newImSize.width = newWidth

        if !bNeedToRectify {
            // Update calibration
            let scaleColFactor = Float(newImSize.width) / Float(originalImSize.width)
            calibration1.setParameter(calibration1.getParameter(0) * scaleColFactor, 0)
            calibration1.setParameter(calibration1.getParameter(2) * scaleColFactor, 2)

            if (sensor == STEREO || sensor == IMU_STEREO) && cameraType != .Rectified {
                calibration2!.setParameter(calibration2!.getParameter(0) * scaleColFactor, 0)
                calibration2!.setParameter(calibration2!.getParameter(2) * scaleColFactor, 2)

                if cameraType == .KannalaBrandt {
                    let kb1 = calibration1 as! KannalaBrandt8
                    let kb2 = calibration2 as! KannalaBrandt8
                    kb1.mvLappingArea[0] = scaleLapping(kb1.mvLappingArea[0], scaleColFactor)
                    kb1.mvLappingArea[1] = scaleLapping(kb1.mvLappingArea[1], scaleColFactor)

                    kb2.mvLappingArea[0] = scaleLapping(kb2.mvLappingArea[0], scaleColFactor)
                    kb2.mvLappingArea[1] = scaleLapping(kb2.mvLappingArea[1], scaleColFactor)
                }
            }
        }
    }

    let fps = Float(ssReadInt(fSettings, "Camera.fps", &found))
    let bRGB = ssReadInt(fSettings, "Camera.RGB", &found) != 0
    return SettingsImageInfo(originalImSize: originalImSize, newImSize: newImSize, bNeedToResize1: bNeedToResize1,
                             fps: fps, bRGB: bRGB)
}

// MARK: - readRGBD

/// What Settings::readRGBD writes.
struct SettingsRGBD {
    var depthMapFactor: Float
    var thDepth: Float
    var b: Float
    var bf: Float
}

/// Settings::readRGBD (RGBD and IMU_RGBD).
func settingsReadRGBD(_ fSettings: FileStorage, _ calibration1: GeometricCamera) -> SettingsRGBD {
    var found = false
    let depthMapFactor = ssReadFloat(fSettings, "RGBD.DepthMapFactor", &found)
    let thDepth = ssReadFloat(fSettings, "Stereo.ThDepth", &found)
    let b = ssReadFloat(fSettings, "Stereo.b", &found)
    let bf = b * calibration1.getParameter(0)
    return SettingsRGBD(depthMapFactor: depthMapFactor, thDepth: thDepth, b: b, bf: bf)
}

// MARK: - precomputeRectificationMaps

/// Settings::camera2DistortionCoef(): vPinHoleDistorsion2_.size() values read from
/// vPinHoleDistorsion1_.data(). If camera 1 has no coefficients but camera 2 has some, data() is
/// nullptr and cv::Mat(rows, 1, CV_32F, nullptr) throws (CV_Assert(total() == 0 || data != NULL),
/// uncaught: the C++ aborts); the port stops there too. If camera 1 has fewer coefficients than
/// camera 2 (4 and 5), the C++ reads past the vector (undefined); the port uses 0 there.
func settingsCamera2DistortionCoef(_ vPinHoleDistorsion1: [Float], _ vPinHoleDistorsion2: [Float]) -> [Float] {
    if vPinHoleDistorsion1.isEmpty && !vPinHoleDistorsion2.isEmpty {
        fatalError("OpenCV(4.10.0) error: (-215:Assertion failed) total() == 0 || data != NULL in function 'Mat' " +
                   "(Settings::camera2DistortionCoef: camera 2 has distortion coefficients but camera 1 has none)")
    }
    return (0..<vPinHoleDistorsion2.count).map { $0 < vPinHoleDistorsion1.count ? vPinHoleDistorsion1[$0] : 0 }
}

/// What Settings::precomputeRectificationMaps writes, and the stereoRectify outputs it computes
/// on the way (not stored by the C++; kept here for the check and for E1).
struct SettingsRectification {
    var M1l: CVFloatMap
    var M2l: CVFloatMap
    var M1r: CVFloatMap
    var M2r: CVFloatMap
    var R_r1_u1: [Double]   // 3x3
    var R_r2_u2: [Double]   // 3x3
    var P1: [Double]        // 3x4
    var P2: [Double]        // 3x4
    var Q: [Double]         // 4x4
    var bf: Float
    var Tbc: Sophus.SE3f    // updated for IMU_STEREO, unchanged otherwise
}

/// Settings::precomputeRectificationMaps. calibration1 / calibration2 are Pinhole cameras;
/// calibration1's fx, fy, cx, cy are overwritten with P1's (as the C++).
func settingsPrecomputeRectificationMaps(_ sensor: Int, _ calibration1: GeometricCamera, _ calibration2: GeometricCamera,
                                         _ vPinHoleDistorsion1: [Float], _ vPinHoleDistorsion2: [Float],
                                         _ Tlr: Sophus.SE3f, _ newImSize: (width: Int, height: Int), _ b: Float,
                                         _ Tbc: Sophus.SE3f) -> SettingsRectification {
    let IMU_STEREO = 4
    // Precompute rectification maps, new calibrations, ...
    // static_cast<Pinhole*>(calibration_)->toK() (CV_32F), convertTo(CV_64F)
    func Kd(_ c: GeometricCamera) -> [Double] {
        return [Double(c.getParameter(0)), 0, Double(c.getParameter(2)),
                0, Double(c.getParameter(1)), Double(c.getParameter(3)),
                0, 0, 1]
    }
    let K1 = Kd(calibration1)
    let K2 = Kd(calibration2)

    // cv::eigen2cv(Tlr_.inverse().matrix3x4(), cvTlr): R12 = rows 0..2, cols 0..2; t12 = col 3 (CV_64F)
    let T12 = Tlr.inverse().matrix3x4()
    var R12 = [Double](repeating: 0, count: 9)
    var t12 = [0.0, 0.0, 0.0]
    for r in 0..<3 {
        for c in 0..<3 { R12[r * 3 + c] = Double(T12[c][r]) }
        t12[r] = Double(T12[3][r])
    }

    let D1: [Float]? = vPinHoleDistorsion1.isEmpty ? nil : vPinHoleDistorsion1   // camera1DistortionCoef()
    let D2raw = settingsCamera2DistortionCoef(vPinHoleDistorsion1, vPinHoleDistorsion2)   // camera2DistortionCoef()
    let D2: [Float]? = D2raw.isEmpty ? nil : D2raw

    let rect = cvStereoRectify(K1, D1, K2, D2, newImSize.width, newImSize.height, R12, t12,
                               CV_CALIB_ZERO_DISPARITY, -1, newImSize.width, newImSize.height)
    let (M1l, M2l) = cvInitUndistortRectifyMap(K1, D1, rect.R1, rect.P1, 4, newImSize.width, newImSize.height)
    let (M1r, M2r) = cvInitUndistortRectifyMap(K2, D2, rect.R2, rect.P2, 4, newImSize.width, newImSize.height)

    // Update calibration
    calibration1.setParameter(Float(rect.P1[0]), 0)
    calibration1.setParameter(Float(rect.P1[5]), 1)
    calibration1.setParameter(Float(rect.P1[2]), 2)
    calibration1.setParameter(Float(rect.P1[6]), 3)

    // Update bf
    let bf = Float(Double(b) * rect.P1[0])

    // Update relative pose between camera 1 and IMU if necessary
    var TbcOut = Tbc
    if sensor == IMU_STEREO {
        // cv::cv2eigen(R_r1_u1, Matrix3f): each double rounded to float
        var eigenR_r1_u1 = Matrix3f()
        for r in 0..<3 { for c in 0..<3 { eigenR_r1_u1[r: r, c: c] = Float(rect.R1[r * 3 + c]) } }
        let T_r1_u1 = Sophus.SE3f(eigenR_r1_u1, Vector3f(repeating: 0))
        TbcOut = Tbc * T_r1_u1.inverse()
    }
    return SettingsRectification(M1l: M1l, M2l: M2l, M1r: M1r, M2r: M2r, R_r1_u1: rect.R1, R_r2_u2: rect.R2,
                                 P1: rect.P1, P2: rect.P2, Q: rect.Q, bf: bf, Tbc: TbcOut)
}

/// System::TrackStereo, the needToRectify() branch: cv::remap(im, out, M1, M2, cv::INTER_LINEAR) of
/// both images (8-bit grey).
func settingsRectifyStereo(_ imLeft: OrbGrayImage, _ imRight: OrbGrayImage, _ rect: SettingsRectification) -> (OrbGrayImage, OrbGrayImage) {
    return (cvRemapLinear8u(imLeft, rect.M1l, rect.M2l), cvRemapLinear8u(imRight, rect.M1r, rect.M2r))
}
