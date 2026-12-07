//
//  Converter.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of the parts of ORB-SLAM3's Converter (src/Converter.cc, include/Converter.h,
//  commit 4452a3c) that the monocular / monocular-inertial code paths call:
//  toSE3Quat(Sophus::SE3f), toSophus(cv::Mat 4x4) (used by Settings for IMU.T_b_c1),
//  toSophus(g2o::Sim3), toMatrix3f / toVector3f (MLPnPsolver's double arrays).
//  Changes: the cv::Mat <-> Eigen conversions are gone (no cv::Mat in the port); a 4x4 CV_32F
//  cv::Mat becomes Matrix4f, and MLPnP's CV_64F matrices converted with convertTo(CV_32F) are passed
//  as their double values (rounded to float here, as convertTo does). toDescriptorVector is not
//  needed (descriptors are contiguous rows already). toSE3Quat(g2o::Sim3) is declared in Converter.h
//  of this copy but has no definition in Converter.cc and no caller, so it is not provided.
//  toCvMat / toQuaternion / toEuler / isRotationMatrix / tocvSkewMatrix are unused here.
//  Checked bit for bit against the library's Converter by scripts/oss_check/lie.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

enum Converter {
    /// Converter::toSE3Quat(const Sophus::SE3f&):
    /// g2o::SE3Quat(T.unit_quaternion().cast<double>(), T.translation().cast<double>())
    static func toSE3Quat(_ T: Sophus.SE3f) -> g2o.SE3Quat {
        g2o.SE3Quat(T.unit_quaternion().toDouble(), Vector3d(T.translation()))
    }
    /// Converter::toSophus(const cv::Mat& T) for a 4x4 float matrix: Quaternionf of the double
    /// rotation block cast to float, translation through double.
    /// C++: toMatrix3d(T.rowRange(0,3).colRange(0,3)) (float -> double), Eigen::Quaternionf q(eigMat.cast<float>()),
    /// toVector3d(T.rowRange(0,3).col(3)).cast<float>(), Sophus::SE3<float>(q, t) (normalises q).
    static func toSophus(_ T: Matrix4f) -> Sophus.SE3f {
        let eigMat: Matrix3d = T.topLeft3x3().toDouble()
        let q = Quaternionf(eigMat.toFloat())
        let t = Vector3f(Vector3d(T.topRight3x1()))
        return Sophus.SE3f(q, t)
    }
    /// Converter::toSophus(const g2o::Sim3&):
    /// Sim3f(RxSO3d((float)S.scale(), S.rotation().matrix()).cast<float>(), S.translation().cast<float>())
    static func toSophus(_ S: g2o.Sim3) -> Sophus.Sim3f {
        let rx = Sophus.RxSO3d(Double(Float(S.scale())), S.rotation().toRotationMatrix())
        return Sophus.Sim3f(rx.toFloat(), Vector3f(S.translation()))
    }
    /// Converter::toMatrix3f(const cv::Mat&): the 3x3 CV_32F matrix read with at<float>(i, j). The port takes
    /// the values as a row-major [[Double]] and rounds each to float.
    static func toMatrix3f(_ m: [[Double]]) -> Matrix3f {
        var M = Matrix3f()
        for i in 0..<3 {
            for j in 0..<3 { M[r: i, c: j] = Float(m[i][j]) }
        }
        return M
    }
    /// Converter::toVector3f(const cv::Mat&): at<float>(0..2); the values are rounded to float.
    static func toVector3f(_ v: [Double]) -> Vector3f {
        Vector3f(Float(v[0]), Float(v[1]), Float(v[2]))
    }
}
