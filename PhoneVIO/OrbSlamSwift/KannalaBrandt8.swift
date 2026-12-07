//
//  KannalaBrandt8.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's fisheye camera model (include/CameraModels/KannalaBrandt8.h,
//  src/CameraModels/KannalaBrandt8.cpp, commit 4452a3c): the four constructors, project (all
//  overloads), projectMat, uncertainty2, unproject (Newton iterations), unprojectEig, projectJac,
//  ReconstructWithTwoViews, toK_, epipolarConstrain, TriangulateMatches, matchAndtriangulate,
//  Triangulate (private), IsEqual, GetPrecision and the lapping area mvLappingArea.
//  Also OpenCV's cv::fisheye::undistortPoints (modules/calib3d/src/fisheye.cpp of OpenCV 4.10.0) as
//  ReconstructWithTwoViews calls it: K and D as CV_32F, R = identity, P = K, the default criteria
//  (MAX_ITER + EPS, 10, 1e-8); float points only (as ORB-SLAM3 calls it).
//  And a private copy of Eigen's JacobiSVD<Matrix4f>(A, ComputeFullV), the same code as in
//  GeometricTools.swift (there it is private), because KannalaBrandt8::Triangulate divides by
//  x3Dh(3) without GeometricTools::Triangulate's test for zero.
//  Changes: the cv::Point3f overload of project is projectPoint (as in Pinhole). toK() (cv::Mat) is
//  dropped; the undistortion takes toK_(). The constructors that the C++ leaves without tvr (default
//  and with precision) start with tvr = nil; the default constructor leaves mvLappingArea empty, as
//  in the C++. If the 4x4 system of Triangulate is not finite (only with a NaN keypoint or an
//  all-zero camera), Eigen leaves V uninitialised; the port returns a NaN point then, so
//  TriangulateMatches returns NaN (rejected by epipolarConstrain and Frame's depth test) and
//  matchAndtriangulate returns true with the NaN point (the C++ returns true with an undefined
//  one; nothing calls it). Serialization and operator<< / >> are left out.
//  Exactness: clang contracts a*b + c within one C++ expression into a fused multiply-add
//  (-ffp-contract=on); the expressions below spell those fusions out with addingProduct. Products
//  3x3 * 3-vector follow Eigen's order (lieMatMul), Vector3f dot / norm the eigen* helpers, a row of
//  a 3x3 matrix dotted with a vector the scalar sum p0 + (p1 + p2) (kb8RowDot). Checked bit for bit
//  against the compiled C++ by scripts/kb8_check.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  OpenCV (fisheye::undistortPoints): Apache 2 licence, Copyright (C) 2000-2022 Intel Corporation
//  and others, OpenCV Foundation.
//  Eigen (JacobiSVD, Jacobi rotations): MPL 2.0, Copyright (C) 2009-2010 Benoit Jacob,
//  Copyright (C) 2013-2014 Gael Guennebaud.
//

import Foundation
import simd

/// ORB_SLAM3::KannalaBrandt8: parameters fx, fy, cx, cy, k0, k1, k2, k3.
final class KannalaBrandt8: GeometricCamera {
    private let precision: Float

    /// Lapping area [begin, end] in pixel columns (stereo fisheye); set by Settings and Tracking.
    var mvLappingArea: [Int]

    /// TwoViewReconstruction created on first use (KannalaBrandt8::tvr).
    var tvr: TwoViewReconstruction?

    /// KannalaBrandt8(): 8 zero parameters, precision 1e-6 (mvLappingArea stays empty, as in the C++).
    override init() {
        precision = 1e-6
        mvLappingArea = []
        super.init()
        mvParameters = [Float](repeating: 0, count: 8)
        mnId = GeometricCamera.nNextId
        GeometricCamera.nNextId += 1
        mnType = GeometricCamera.CAM_FISHEYE
    }
    /// KannalaBrandt8(const std::vector<float> _vParameters)
    override init(_ vParameters: [Float]) {
        precision = 1e-6
        mvLappingArea = [0, 0]
        super.init(vParameters)
        precondition(mvParameters.count == 8, "KannalaBrandt8: 8 parameters")
        mnId = GeometricCamera.nNextId
        GeometricCamera.nNextId += 1
        mnType = GeometricCamera.CAM_FISHEYE
    }
    /// KannalaBrandt8(const std::vector<float> _vParameters, const float _precision)
    init(_ vParameters: [Float], _ precision: Float) {
        self.precision = precision
        mvLappingArea = [0, 0]
        super.init(vParameters)
        precondition(mvParameters.count == 8, "KannalaBrandt8: 8 parameters")
        mnId = GeometricCamera.nNextId
        GeometricCamera.nNextId += 1
        mnType = GeometricCamera.CAM_FISHEYE
    }
    /// KannalaBrandt8(KannalaBrandt8* pKannala): parameters and precision; new id, lapping area
    /// [0, 0], no tvr.
    convenience init(_ pKannala: KannalaBrandt8) {
        self.init(pKannala.mvParameters, pKannala.precision)
    }

    /// KannalaBrandt8::project(const cv::Point3f&)
    func projectPoint(_ p3D: Point3f) -> Point2f {
        let x2_plus_y2: Float = (p3D.y * p3D.y).addingProduct(p3D.x, p3D.x)
        let theta: Float = atan2(x2_plus_y2.squareRoot(), p3D.z)
        let psi: Float = atan2(p3D.y, p3D.x)

        let theta2 = theta * theta
        let theta3 = theta * theta2
        let theta5 = theta3 * theta2
        let theta7 = theta5 * theta2
        let theta9 = theta7 * theta2
        let r: Float = theta.addingProduct(mvParameters[4], theta3).addingProduct(mvParameters[5], theta5)
            .addingProduct(mvParameters[6], theta7).addingProduct(mvParameters[7], theta9)

        return Point2f(mvParameters[2].addingProduct(mvParameters[0] * r, cos(psi)),
                       mvParameters[3].addingProduct(mvParameters[1] * r, sin(psi)))
    }
    /// KannalaBrandt8::project(const Eigen::Vector3d&): theta and psi come from atan2f / sqrtf (float),
    /// the rest is double with the float parameters promoted.
    override func project(_ v3D: Vector3d) -> Vector2d {
        let x2_plus_y2: Double = (v3D[1] * v3D[1]).addingProduct(v3D[0], v3D[0])
        let theta = Double(atan2(Float(x2_plus_y2).squareRoot(), Float(v3D[2])))
        let psi = Double(atan2(Float(v3D[1]), Float(v3D[0])))

        let theta2 = theta * theta
        let theta3 = theta * theta2
        let theta5 = theta3 * theta2
        let theta7 = theta5 * theta2
        let theta9 = theta7 * theta2
        let r: Double = theta.addingProduct(Double(mvParameters[4]), theta3)
            .addingProduct(Double(mvParameters[5]), theta5)
            .addingProduct(Double(mvParameters[6]), theta7).addingProduct(Double(mvParameters[7]), theta9)

        var res = Vector2d(repeating: 0)
        res[0] = Double(mvParameters[2]).addingProduct(Double(mvParameters[0]) * r, cos(psi))
        res[1] = Double(mvParameters[3]).addingProduct(Double(mvParameters[1]) * r, sin(psi))
        return res
    }
    /// KannalaBrandt8::project(const Eigen::Vector3f&): the same float computation as projectPoint.
    override func project(_ v3D: Vector3f) -> Vector2f {
        let p = projectPoint(v3D)
        return Vector2f(p.x, p.y)
    }
    /// KannalaBrandt8::projectMat
    override func projectMat(_ p3D: Point3f) -> Vector2f {
        let point = projectPoint(p3D)
        return Vector2f(point.x, point.y)
    }
    /// KannalaBrandt8::uncertainty2 (the radius test in the C++ is commented out)
    override func uncertainty2(_ p2D: Vector2d) -> Float { 1.0 }

    /// KannalaBrandt8::unprojectEig
    override func unprojectEig(_ p2D: Point2f) -> Vector3f {
        let ray = unproject(p2D)
        return Vector3f(ray.x, ray.y, ray.z)
    }
    /// KannalaBrandt8::unproject: Newton's method for theta (at most 10 steps, until the step is
    /// below precision), all in float.
    override func unproject(_ p2D: Point2f) -> Point3f {
        let pw = Point2f((p2D.x - mvParameters[2]) / mvParameters[0], (p2D.y - mvParameters[3]) / mvParameters[1])
        var scale: Float = 1.0
        var theta_d: Float = ((pw.y * pw.y).addingProduct(pw.x, pw.x)).squareRoot()
        // fminf(fmaxf(-CV_PI / 2.f, theta_d), CV_PI / 2.f): the bounds are double, rounded to float.
        theta_d = Float.minimum(Float.maximum(Float(-Double.pi / 2.0), theta_d), Float(Double.pi / 2.0))

        if Double(theta_d) > 1e-8 {
            // Compensate distortion iteratively
            var theta = theta_d

            for _ in 0..<10 {
                let theta2 = theta * theta, theta4 = theta2 * theta2, theta6 = theta4 * theta2,
                    theta8 = theta4 * theta4
                let k0_theta2 = mvParameters[4] * theta2, k1_theta4 = mvParameters[5] * theta4
                let k2_theta6 = mvParameters[6] * theta6, k3_theta8 = mvParameters[7] * theta8
                // (theta * (1 + k0 + k1 + k2 + k3) - theta_d) / (1 + 3*k0 + 5*k1 + 7*k2 + 9*k3), contracted
                let sum: Float = (((1 + k0_theta2) + k1_theta4) + k2_theta6) + k3_theta8
                let num: Float = (-theta_d).addingProduct(theta, sum)
                let den: Float = Float(1).addingProduct(3, k0_theta2).addingProduct(5, k1_theta4)
                    .addingProduct(7, k2_theta6).addingProduct(9, k3_theta8)
                let theta_fix = num / den
                theta = theta - theta_fix
                if abs(theta_fix) < precision {
                    break
                }
            }
            scale = tan(theta) / theta_d
        }

        return Point3f(pw.x * scale, pw.y * scale, 1.0)
    }

    /// KannalaBrandt8::projectJac: double, with the float parameters promoted; `3 * mvParameters[4]`
    /// and the like are float products.
    override func projectJac(_ v3D: Vector3d) -> Matrix23d {
        let x2 = v3D[0] * v3D[0], y2 = v3D[1] * v3D[1], z2 = v3D[2] * v3D[2]
        let r2 = x2 + y2
        let r = r2.squareRoot()
        let r3 = r2 * r
        let theta = atan2(r, v3D[2])

        let theta2 = theta * theta, theta3 = theta2 * theta
        let theta4 = theta2 * theta2, theta5 = theta4 * theta
        let theta6 = theta2 * theta4, theta7 = theta6 * theta
        let theta8 = theta4 * theta4, theta9 = theta8 * theta

        let f: Double = theta.addingProduct(theta3, Double(mvParameters[4]))
            .addingProduct(theta5, Double(mvParameters[5]))
            .addingProduct(theta7, Double(mvParameters[6])).addingProduct(theta9, Double(mvParameters[7]))
        let fd: Double = (1.0).addingProduct(Double(3 * mvParameters[4]), theta2)
            .addingProduct(Double(5 * mvParameters[5]), theta4)
            .addingProduct(Double(7 * mvParameters[6]), theta6).addingProduct(Double(9 * mvParameters[7]), theta8)

        let den = r2 * (r2 + z2)
        var JacGood = Matrix23d()
        JacGood[r: 0, c: 0] = Double(mvParameters[0]) * (fd * v3D[2] * x2 / den + f * y2 / r3)
        JacGood[r: 1, c: 0] =
            Double(mvParameters[1]) * (fd * v3D[2] * v3D[1] * v3D[0] / den - f * v3D[1] * v3D[0] / r3)

        JacGood[r: 0, c: 1] =
            Double(mvParameters[0]) * (fd * v3D[2] * v3D[1] * v3D[0] / den - f * v3D[1] * v3D[0] / r3)
        JacGood[r: 1, c: 1] = Double(mvParameters[1]) * (fd * v3D[2] * y2 / den + f * x2 / r3)

        JacGood[r: 0, c: 2] = Double(-mvParameters[0]) * fd * v3D[0] / (r2 + z2)
        JacGood[r: 1, c: 2] = Double(-mvParameters[1]) * fd * v3D[1] / (r2 + z2)

        return JacGood
    }

    /// KannalaBrandt8::ReconstructWithTwoViews: undistorts the keypoints with
    /// cv::fisheye::undistortPoints (P = K) and runs the pinhole TwoViewReconstruction on them.
    override func ReconstructWithTwoViews(_ vKeys1: [ORBKeyPoint], _ vKeys2: [ORBKeyPoint], _ vMatches12: [Int],
                                          _ T21: inout Sophus.SE3f, _ vP3D: inout [Point3f],
                                          _ vbTriangulated: inout [Bool]) -> Bool {
        if tvr == nil {
            let K = toK_()
            tvr = TwoViewReconstruction(K)
        }

        // Correct FishEye distortion
        var vKeysUn1 = vKeys1, vKeysUn2 = vKeys2
        var vPts1 = vKeys1.map { Point2f($0.x, $0.y) }
        var vPts2 = vKeys2.map { Point2f($0.x, $0.y) }

        let D = [mvParameters[4], mvParameters[5], mvParameters[6], mvParameters[7]]
        let K = toK_()
        vPts1 = cvFisheyeUndistortPoints(vPts1, K, D)
        vPts2 = cvFisheyeUndistortPoints(vPts2, K, D)

        for i in 0..<vKeys1.count { vKeysUn1[i].x = vPts1[i].x; vKeysUn1[i].y = vPts1[i].y }
        for i in 0..<vKeys2.count { vKeysUn2[i].x = vPts2[i].x; vKeysUn2[i].y = vPts2[i].y }

        return tvr!.Reconstruct(vKeysUn1, vKeysUn2, vMatches12, &T21, &vP3D, &vbTriangulated)
    }

    /// KannalaBrandt8::toK_
    override func toK_() -> Matrix3f {
        var K = Matrix3f()
        K[r: 0, c: 0] = mvParameters[0]; K[r: 0, c: 1] = 0.0; K[r: 0, c: 2] = mvParameters[2]
        K[r: 1, c: 0] = 0.0; K[r: 1, c: 1] = mvParameters[1]; K[r: 1, c: 2] = mvParameters[3]
        K[r: 2, c: 0] = 0.0; K[r: 2, c: 1] = 0.0; K[r: 2, c: 2] = 1.0
        return K
    }

    /// KannalaBrandt8::epipolarConstrain: a match is valid if it triangulates in front of both cameras
    /// with small reprojection errors.
    override func epipolarConstrain(_ pCamera2: GeometricCamera, _ kp1: ORBKeyPoint, _ kp2: ORBKeyPoint,
                                    _ R12: Matrix3f, _ t12: Vector3f, _ sigmaLevel: Float, _ unc: Float) -> Bool {
        var p3D = Vector3f(repeating: 0)
        return TriangulateMatches(pCamera2, kp1, kp2, R12, t12, sigmaLevel, unc, &p3D) > 0.0001
    }

    /// KannalaBrandt8::matchAndtriangulate
    override func matchAndtriangulate(_ kp1: ORBKeyPoint, _ kp2: ORBKeyPoint, _ pOther: GeometricCamera,
                                      _ Tcw1: Sophus.SE3f, _ Tcw2: Sophus.SE3f, _ sigmaLevel1: Float,
                                      _ sigmaLevel2: Float, _ x3Dtriangulated: inout Vector3f) -> Bool {
        let eigTcw1 = Tcw1.matrix3x4()
        let Rcw1 = Matrix3f(eigTcw1[0], eigTcw1[1], eigTcw1[2])
        let Rwc1 = Rcw1.transpose
        let eigTcw2 = Tcw2.matrix3x4()
        let Rcw2 = Matrix3f(eigTcw2[0], eigTcw2[1], eigTcw2[2])
        let Rwc2 = Rcw2.transpose

        let ray1c = unproject(Point2f(kp1.x, kp1.y))
        let ray2c = pOther.unproject(Point2f(kp2.x, kp2.y))

        let r1 = Vector3f(ray1c.x, ray1c.y, ray1c.z)
        let r2 = Vector3f(ray2c.x, ray2c.y, ray2c.z)

        // Check parallax between rays
        let ray1 = lieMatMul(Rwc1, r1)
        let ray2 = lieMatMul(Rwc2, r2)

        let cosParallaxRays: Float = eigenDot(ray1, ray2) / (eigenNorm(ray1) * eigenNorm(ray2))

        // If parallax is lower than 0.9998, reject this match
        if Double(cosParallaxRays) > 0.9998 {
            return false
        }

        // Parallax is good, so we try to triangulate
        let p11 = Point2f(ray1c.x, ray1c.y)
        let p22 = Point2f(ray2c.x, ray2c.y)

        var x3D = Vector3f(repeating: 0)

        Triangulate(p11, p22, eigTcw1, eigTcw2, &x3D)

        // Check triangulation in front of cameras
        let z1: Float = kb8RowDot(Rcw1, 2, x3D) + Tcw1.translation()[2]
        if z1 <= 0 {  // Point is not in front of the first camera
            return false
        }

        let z2: Float = kb8RowDot(Rcw2, 2, x3D) + Tcw2.translation()[2]
        if z2 <= 0 {  // Point is not in front of the first camera
            return false
        }

        // Check reprojection error in first keyframe
        //  -Transform point into camera reference system
        let x3D1 = lieMatMul(Rcw1, x3D) + Tcw1.translation()
        let uv1 = project(x3D1)

        let errX1 = uv1[0] - kp1.x
        let errY1 = uv1[1] - kp1.y

        if Double((errY1 * errY1).addingProduct(errX1, errX1)) > 5.991 * Double(sigmaLevel1) {
            // Reprojection error is high
            return false
        }

        // Check reprojection error in second keyframe;
        //  -Transform point into camera reference system
        let x3D2 = lieMatMul(Rcw2, x3D) + Tcw2.translation()  // avoid using q
        let uv2 = pOther.project(x3D2)

        let errX2 = uv2[0] - kp2.x
        let errY2 = uv2[1] - kp2.y

        if Double((errY2 * errY2).addingProduct(errX2, errX2)) > 5.991 * Double(sigmaLevel2) {
            // Reprojection error is high
            return false
        }

        // Since parallax is big enough and reprojection errors are low, this pair of points
        // can be considered as a match
        x3Dtriangulated = x3D

        return true
    }

    /// KannalaBrandt8::TriangulateMatches: z of the point in camera 1 if it triangulates, otherwise
    /// -1 (low parallax), -2 / -3 (behind camera 1 / 2), -4 / -5 (reprojection error in 1 / 2).
    func TriangulateMatches(_ pCamera2: GeometricCamera, _ kp1: ORBKeyPoint, _ kp2: ORBKeyPoint,
                            _ R12: Matrix3f, _ t12: Vector3f, _ sigmaLevel: Float, _ unc: Float,
                            _ p3D: inout Vector3f) -> Float {
        let r1 = unprojectEig(Point2f(kp1.x, kp1.y))
        let r2 = pCamera2.unprojectEig(Point2f(kp2.x, kp2.y))

        // Check parallax
        let r21 = lieMatMul(R12, r2)

        let cosParallaxRays: Float = eigenDot(r1, r21) / (eigenNorm(r1) * eigenNorm(r21))

        if Double(cosParallaxRays) > 0.9998 {
            return -1
        }

        // Parallax is good, so we try to triangulate
        let p11 = Point2f(r1[0], r1[1])
        let p22 = Point2f(r2[0], r2[1])

        var x3D = Vector3f(repeating: 0)
        // Tcw1 << Identity, Zero
        let Tcw1 = Matrix34f(Vector3f(1, 0, 0), Vector3f(0, 1, 0), Vector3f(0, 0, 1), Vector3f(0, 0, 0))

        // Tcw2 << R21, -R21 * t12
        let R21 = R12.transpose
        let tcw2 = lieMatMul(Float(-1) * R21, t12)
        let Tcw2 = Matrix34f(R21[0], R21[1], R21[2], tcw2)

        Triangulate(p11, p22, Tcw1, Tcw2, &x3D)

        let z1 = x3D[2]
        if z1 <= 0 {
            return -2
        }

        let z2: Float = kb8RowDot(R21, 2, x3D) + Tcw2[r: 2, c: 3]
        if z2 <= 0 {
            return -3
        }

        // Check reprojection error
        let uv1 = project(x3D)

        let errX1 = uv1[0] - kp1.x
        let errY1 = uv1[1] - kp1.y

        if Double((errY1 * errY1).addingProduct(errX1, errX1)) > 5.991 * Double(sigmaLevel) {
            // Reprojection error is high
            return -4
        }

        let x3D2 = lieMatMul(R21, x3D) + tcw2
        let uv2 = pCamera2.project(x3D2)

        let errX2 = uv2[0] - kp2.x
        let errY2 = uv2[1] - kp2.y

        if Double((errY2 * errY2).addingProduct(errX2, errX2)) > 5.991 * Double(unc) {
            // Reprojection error is high
            return -5
        }

        p3D = x3D

        return z1
    }

    /// KannalaBrandt8::GetPrecision
    func GetPrecision() -> Float { precision }

    /// KannalaBrandt8::IsEqual: same type and precision, same number of parameters, each within 1e-6
    /// (the differences are floats, the tolerance a double literal).
    override func IsEqual(_ pCam: GeometricCamera) -> Bool {
        if pCam.GetType() != GeometricCamera.CAM_FISHEYE {
            return false
        }

        let pKBCam = pCam as! KannalaBrandt8

        if Double(abs(precision - pKBCam.GetPrecision())) > 1e-6 {
            return false
        }

        if size() != pKBCam.size() {
            return false
        }

        var is_same_camera = true
        for i in 0..<size() {
            if Double(abs(mvParameters[i] - pKBCam.getParameter(i))) > 1e-6 {
                is_same_camera = false
                break
            }
        }
        return is_same_camera
    }

    /// KannalaBrandt8::Triangulate (private): linear triangulation by the SVD of the 4x4 system; unlike
    /// GeometricTools::Triangulate there is no test for x3Dh(3) == 0.
    private func Triangulate(_ p1: Point2f, _ p2: Point2f, _ Tcw1: Matrix34f, _ Tcw2: Matrix34f,
                             _ x3D: inout Vector3f) {
        // A.row(i) = p.x * Tcw.row(2) - Tcw.row(0) and so on (Eigen functors: not contracted)  (A[col][row])
        var A = simd_float4x4()
        for c in 0..<4 {
            A[c][0] = p1.x * Tcw1[r: 2, c: c] - Tcw1[r: 0, c: c]
            A[c][1] = p1.y * Tcw1[r: 2, c: c] - Tcw1[r: 1, c: c]
            A[c][2] = p2.x * Tcw2[r: 2, c: c] - Tcw2[r: 0, c: c]
            A[c][3] = p2.y * Tcw2[r: 2, c: c] - Tcw2[r: 1, c: c]
        }

        // Eigen::JacobiSVD<Eigen::Matrix4f> svd(A, Eigen::ComputeFullV);
        guard let V = kb8JacobiSVD4fV(A) else {
            // Eigen stops with InvalidInput and leaves V uninitialised.
            x3D = Vector3f(repeating: .nan)
            return
        }
        let x3Dh = V[3]
        x3D = Vector3f(x3Dh.x / x3Dh.w, x3Dh.y / x3Dh.w, x3Dh.z / x3Dh.w)
    }
}

/// M.row(row).dot(v) for a 3x3 float matrix: the row is not contiguous, so Eigen's reduction is the
/// scalar unrolled sum p0 + (p1 + p2), not contracted (internal so that scripts/kb8_check can test it).
@inline(__always) func kb8RowDot(_ M: Matrix3f, _ row: Int, _ v: Vector3f) -> Float {
    let p0 = M[r: row, c: 0] * v.x
    let p1 = M[r: row, c: 1] * v.y
    let p2 = M[r: row, c: 2] * v.z
    return p0 + (p1 + p2)
}

// MARK: - cv::fisheye::undistortPoints

/// cv::fisheye::undistortPoints(distorted, undistorted, K, D, R = eye, P = K) with the default
/// criteria (MAX_ITER + EPS, 10, 1e-8), K and D as CV_32F, as KannalaBrandt8::ReconstructWithTwoViews
/// calls it. Everything is computed in double; RR = P * R = K (the product with the identity is exact).
private struct CvFisheyeUndistortPoints {
    let f: Vector2d, c: Vector2d
    let k: [Double]
    let RR: [[Double]]
    let maxCount = 10
    let epsilon = 1e-8

    init(_ K: Matrix3f, _ D: [Float]) {
        precondition(D.count == 4, "fisheye::undistortPoints: 4 distortion coefficients")
        f = Vector2d(Double(K[r: 0, c: 0]), Double(K[r: 1, c: 1]))
        c = Vector2d(Double(K[r: 0, c: 2]), Double(K[r: 1, c: 2]))
        k = D.map { Double($0) }
        var M = [[Double]](repeating: [Double](repeating: 0, count: 3), count: 3)
        for r in 0..<3 { for cc in 0..<3 { M[r][cc] = Double(K[r: r, c: cc]) } }
        RR = M
    }

    /// The body of the per-point loop: image point -> undistorted point in pixels of P.
    func point(_ u: Double, _ v: Double) -> (Double, Double) {
        let pw = Vector2d((u - c[0]) / f[0], (v - c[1]) / f[1])  // world point

        var theta_d = ((pw[1] * pw[1]).addingProduct(pw[0], pw[0])).squareRoot()

        // the current camera model is only valid up to 180 FOV
        // theta_d = min(max(-CV_PI/2., theta_d), CV_PI/2.) with std::max(a, b) = a < b ? b : a and
        // std::min(a, b) = b < a ? b : a
        let lo = -Double.pi / 2.0, hi = Double.pi / 2.0
        theta_d = lo < theta_d ? theta_d : lo
        theta_d = hi < theta_d ? hi : theta_d

        var converged = false
        var theta = theta_d

        var scale = 0.0

        if abs(theta_d) > epsilon {
            // compensate distortion iteratively using Newton method
            for _ in 0..<maxCount {
                let theta2 = theta * theta, theta4 = theta2 * theta2, theta6 = theta4 * theta2,
                    theta8 = theta6 * theta2
                let k0_theta2 = k[0] * theta2, k1_theta4 = k[1] * theta4, k2_theta6 = k[2] * theta6,
                    k3_theta8 = k[3] * theta8
                // new_theta = theta - theta_fix, theta_fix = f0(theta) / f0'(theta), contracted
                let sum = (((1 + k0_theta2) + k1_theta4) + k2_theta6) + k3_theta8
                let num = (-theta_d).addingProduct(theta, sum)
                let den = (1.0).addingProduct(3, k0_theta2).addingProduct(5, k1_theta4)
                    .addingProduct(7, k2_theta6).addingProduct(9, k3_theta8)
                let theta_fix = num / den
                theta = theta - theta_fix

                if abs(theta_fix) < epsilon {
                    converged = true
                    break
                }
            }

            scale = tan(theta) / theta_d
        } else {
            converged = true
        }

        // if theta has flipped, it might converge due to symmetry but on the opposite of the camera center
        let theta_flipped = (theta_d < 0 && theta > 0) || (theta_d > 0 && theta < 0)

        if converged && !theta_flipped {
            let pu0 = pw[0] * scale, pu1 = pw[1] * scale  // undistorted point

            // pr = RR * Vec3d(pu0, pu1, 1): Matx product, s = 0; s += a * b (contracted)
            var pr = [0.0, 0.0, 0.0]
            for i in 0..<3 {
                var s = 0.0
                s = s.addingProduct(RR[i][0], pu0)
                s = s.addingProduct(RR[i][1], pu1)
                s = s.addingProduct(RR[i][2], 1.0)
                pr[i] = s
            }
            return (pr[0] / pr[2], pr[1] / pr[2])
        } else {
            return (-1000000.0, -1000000.0)
        }
    }
}

/// cv::fisheye::undistortPoints for CV_32FC2 points (as ORB-SLAM3 calls it): the double results
/// stored as float.
func cvFisheyeUndistortPoints(_ points: [Point2f], _ K: Matrix3f, _ D: [Float]) -> [Point2f] {
    let und = CvFisheyeUndistortPoints(K, D)
    var dst = [Point2f](repeating: Point2f(0, 0), count: points.count)
    for i in 0..<points.count {
        let (x, y) = und.point(Double(points[i].x), Double(points[i].y))
        dst[i] = Point2f(Float(x), Float(y))
    }
    return dst
}

// MARK: - Eigen::JacobiSVD<Matrix4f> with ComputeFullV (private copy of GeometricTools.swift's port)

/// Eigen::JacobiRotation<float>
private struct KB8JacobiRotation {
    var c: Float
    var s: Float
    /// JacobiRotation::transpose()
    func transpose() -> KB8JacobiRotation { KB8JacobiRotation(c: c, s: -s) }
    /// JacobiRotation::operator*, contracted: fma(c, oc, -(s * os)), fma(c, os, s * oc).
    func mul(_ other: KB8JacobiRotation) -> KB8JacobiRotation {
        KB8JacobiRotation(c: (-(s * other.s)).addingProduct(c, other.c),
                          s: (s * other.c).addingProduct(c, other.s))
    }
    /// JacobiRotation::makeJacobi(x, y, z)
    static func makeJacobi(_ x: Float, _ y: Float, _ z: Float) -> KB8JacobiRotation {
        let deno = 2 * abs(y)
        if deno < Float.leastNormalMagnitude {
            return KB8JacobiRotation(c: 1, s: 0)
        }
        let tau = (x - z) / deno
        let w = (tau * tau + 1).squareRoot()        // numext::abs2(tau) + 1: not contracted
        let t: Float
        if tau > 0 {
            t = 1 / (tau + w)
        } else {
            t = 1 / (tau - w)
        }
        let sign_t: Float = t > 0 ? 1 : -1
        let n = 1 / (t * t + 1).squareRoot()
        let s = -sign_t * (y / abs(y)) * abs(t) * n
        return KB8JacobiRotation(c: n, s: s)
    }
}

/// apply_rotation_in_the_plane, scalar path, contracted: fma(c, xi, s*yi), fma(-s, xi, c*yi).
@inline(__always) private func kb8RotateScalar(_ x: inout Float, _ y: inout Float, _ c: Float, _ s: Float) {
    let xi = x
    let yi = y
    x = (s * yi).addingProduct(c, xi)
    y = (c * yi).addingProduct(-s, xi)
}

/// MatrixBase::applyOnTheLeft(p, q, j) on a 4x4 matrix (rows p and q).
@inline(__always) private func kb8ApplyOnTheLeft(_ M: inout simd_float4x4, _ p: Int, _ q: Int, _ j: KB8JacobiRotation) {
    let c = j.c, s = j.s
    if c == 1 && s == 0 { return }
    for i in 0..<4 {
        var x = M[i][p], y = M[i][q]
        kb8RotateScalar(&x, &y, c, s)
        M[i][p] = x
        M[i][q] = y
    }
}

/// MatrixBase::applyOnTheRight(p, q, j) on a 4x4 matrix: apply_rotation_in_the_plane(col(p), col(q),
/// j.transpose()), scalar path.
@inline(__always) private func kb8ApplyOnTheRight(_ M: inout simd_float4x4, _ p: Int, _ q: Int, _ j: KB8JacobiRotation) {
    let jt = j.transpose()
    let c = jt.c, s = jt.s
    if c == 1 && s == 0 { return }
    for i in 0..<4 {
        var x = M[p][i], y = M[q][i]
        kb8RotateScalar(&x, &y, c, s)
        M[p][i] = x
        M[q][i] = y
    }
}

/// internal::real_2x2_jacobi_svd(matrix, p, q, &j_left, &j_right) on the 4x4 work matrix.
private func kb8Real2x2JacobiSVD(_ W: simd_float4x4, _ p: Int, _ q: Int) -> (left: KB8JacobiRotation, right: KB8JacobiRotation) {
    var m00 = W[p][p], m01 = W[q][p], m10 = W[p][q], m11 = W[q][q]
    var rot1 = KB8JacobiRotation(c: 1, s: 0)
    let t = m00 + m11
    let d = m10 - m01
    if abs(d) < Float.leastNormalMagnitude {
        rot1.s = 0
        rot1.c = 1
    } else {
        let u = t / d
        let tmp = (1 + u * u).squareRoot()          // RealScalar(1) + numext::abs2(u): not contracted
        rot1.s = 1 / tmp
        rot1.c = u / tmp
    }
    if !(rot1.c == 1 && rot1.s == 0) {
        kb8RotateScalar(&m00, &m10, rot1.c, rot1.s)
        kb8RotateScalar(&m01, &m11, rot1.c, rot1.s)
    }
    let j_right = KB8JacobiRotation.makeJacobi(m00, m01, m11)
    let j_left = rot1.mul(j_right.transpose())
    return (j_left, j_right)
}

/// Eigen::JacobiSVD<Eigen::Matrix4f>(A, Eigen::ComputeFullV).matrixV(); nil where Eigen stops with
/// InvalidInput (A not finite).
private func kb8JacobiSVD4fV(_ A: simd_float4x4) -> simd_float4x4? {
    let precision: Float = 2 * Float.ulpOfOne
    let considerAsZero = Float.leastNormalMagnitude

    // scale = matrix.cwiseAbs().maxCoeff<PropagateNaN>()
    var scale: Float = 0
    for c in 0..<4 {
        for r in 0..<4 {
            let a = abs(A[c][r])
            if a.isNaN { scale = a } else if !scale.isNaN && a > scale { scale = a }
        }
    }
    if !scale.isFinite { return nil }
    if scale == 0 { scale = 1 }

    var W = simd_float4x4()
    for c in 0..<4 { W[c] = A[c] / scale }
    var V = matrix_identity_float4x4

    var maxDiagEntry = abs(W[0][0])
    for i in 1..<4 where abs(W[i][i]) > maxDiagEntry { maxDiagEntry = abs(W[i][i]) }

    var finished = false
    while !finished {
        finished = true
        for p in 1..<4 {
            for q in 0..<p {
                let threshold = max(considerAsZero, precision * maxDiagEntry)
                if abs(W[q][p]) > threshold || abs(W[p][q]) > threshold {
                    finished = false
                    let (j_left, j_right) = kb8Real2x2JacobiSVD(W, p, q)
                    kb8ApplyOnTheLeft(&W, p, q, j_left)
                    kb8ApplyOnTheRight(&W, p, q, j_right)
                    kb8ApplyOnTheRight(&V, p, q, j_right)
                    maxDiagEntry = max(maxDiagEntry, max(abs(W[p][p]), abs(W[q][q])))
                }
            }
        }
    }

    var sv = SIMD4<Float>(abs(W[0][0]), abs(W[1][1]), abs(W[2][2]), abs(W[3][3]))
    sv *= scale

    for i in 0..<4 {
        var pos = 0
        var maxRemaining = sv[i]
        for k in 1..<(4 - i) where sv[i + k] > maxRemaining {
            maxRemaining = sv[i + k]
            pos = k
        }
        if maxRemaining == 0 { break }
        if pos != 0 {
            pos += i
            let ts = sv[i]; sv[i] = sv[pos]; sv[pos] = ts
            let tv = V[pos]; V[pos] = V[i]; V[i] = tv
        }
    }
    return V
}
