//
//  GeometricCamera.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's camera models (include/CameraModels/GeometricCamera.h,
//  include/CameraModels/Pinhole.h, src/CameraModels/Pinhole.cpp, commit 4452a3c): GeometricCamera
//  (parameters, id, type) and Pinhole (project, projectMat, uncertainty2, unprojectEig, unproject,
//  projectJac, ReconstructWithTwoViews, toK_, epipolarConstrain, matchAndtriangulate, IsEqual).
//  Also OpenCV's cv::undistortPoints for the radial-tangential model (modules/calib3d/src/
//  undistort.dispatch.cpp of OpenCV 4.10.0, cvUndistortPointsInternal with no R and P = K, the
//  default criteria of 5 iterations), which Frame::UndistortKeyPoints / ComputeImageBounds call:
//  cvUndistortPoints for float points (CV_32FC2, as ORB-SLAM3 calls it; ORB-SLAM3 never undistorts
//  double points, so that overload is not ported).
//  Changes: the Eigen overloads are the Swift overloads on Vector3f / Vector3d; the cv::Point3f
//  overload of project is projectPoint (Swift cannot overload on Point3f = Vector3f). toK() (cv::Mat)
//  is dropped, toK_() stays. The fisheye model KannalaBrandt8 is in KannalaBrandt8.swift.
//  Boost serialization and operator<< / >> are left out (the atlas file of AtlasFile.swift stores
//  the members of serialize()).
//  Bit-exactness (checked bit for bit against the compiled C++ by scripts/oss_check/camera-imu, on
//  real ORB keypoints and seeded points; epipolarConstrain's internal dsqr included): clang contracts
//  a*b + c within one C++ expression into a fused multiply-add (-ffp-contract=on), in this file and in
//  OpenCV; the expressions of epipolarConstrain and cvUndistortPoints spell the fusions out
//  (addingProduct). The 3x3 products of epipolarConstrain follow Eigen's evaluation (rows 0 and 1
//  fused, row 2 as p0 + (p1 + p2)); see ImuTypes.swift. camera-imu also compares the removed double
//  cvUndistortPoints (its UNDD records), so it must drop that comparison before it builds against this
//  plain port.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  OpenCV (undistortPoints): Apache 2 licence, Copyright (C) 2000-2024 Intel Corporation, Willow
//  Garage, Itseez, OpenCV Foundation and contributors.
//

import Foundation
import simd

/// ORB_SLAM3::GeometricCamera (abstract; Pinhole below, KannalaBrandt8 in KannalaBrandt8.swift).
class GeometricCamera {
    static var nNextId: Int = 0
    static let CAM_PINHOLE: Int = 0
    static let CAM_FISHEYE: Int = 1

    var mvParameters: [Float]
    var mnId: Int = 0
    var mnType: Int = 0

    init() { mvParameters = [] }
    init(_ vParameters: [Float]) { mvParameters = vParameters }

    func project(_ v3D: Vector3f) -> Vector2f { fatalError("GeometricCamera.project is abstract") }
    func project(_ v3D: Vector3d) -> Vector2d { fatalError("GeometricCamera.project is abstract") }
    func projectMat(_ p3D: Point3f) -> Vector2f { fatalError("GeometricCamera.projectMat is abstract") }
    func uncertainty2(_ p2D: Vector2d) -> Float { fatalError("GeometricCamera.uncertainty2 is abstract") }
    func unprojectEig(_ p2D: Point2f) -> Vector3f { fatalError("GeometricCamera.unprojectEig is abstract") }
    func unproject(_ p2D: Point2f) -> Point3f { fatalError("GeometricCamera.unproject is abstract") }
    func projectJac(_ v3D: Vector3d) -> Matrix23d { fatalError("GeometricCamera.projectJac is abstract") }
    func ReconstructWithTwoViews(_ vKeys1: [ORBKeyPoint], _ vKeys2: [ORBKeyPoint], _ vMatches12: [Int],
                                 _ T21: inout Sophus.SE3f, _ vP3D: inout [Point3f],
                                 _ vbTriangulated: inout [Bool]) -> Bool {
        fatalError("GeometricCamera.ReconstructWithTwoViews is abstract")
    }
    func toK_() -> Matrix3f { fatalError("GeometricCamera.toK_ is abstract") }
    func epipolarConstrain(_ otherCamera: GeometricCamera, _ kp1: ORBKeyPoint, _ kp2: ORBKeyPoint,
                           _ R12: Matrix3f, _ t12: Vector3f, _ sigmaLevel: Float, _ unc: Float) -> Bool {
        fatalError("GeometricCamera.epipolarConstrain is abstract")
    }
    func matchAndtriangulate(_ kp1: ORBKeyPoint, _ kp2: ORBKeyPoint, _ pOther: GeometricCamera,
                             _ Tcw1: Sophus.SE3f, _ Tcw2: Sophus.SE3f, _ sigmaLevel1: Float, _ sigmaLevel2: Float,
                             _ x3Dtriangulated: inout Vector3f) -> Bool {
        fatalError("GeometricCamera.matchAndtriangulate is abstract")
    }
    func IsEqual(_ pCam: GeometricCamera) -> Bool { fatalError("GeometricCamera.IsEqual is abstract") }

    func getParameter(_ i: Int) -> Float { mvParameters[i] }
    func setParameter(_ p: Float, _ i: Int) { mvParameters[i] = p }
    func size() -> Int { mvParameters.count }
    func GetId() -> Int { mnId }
    func GetType() -> Int { mnType }
}

/// ORB_SLAM3::Pinhole: parameters fx, fy, cx, cy.
final class Pinhole: GeometricCamera {
    /// TwoViewReconstruction created on first use (Pinhole::tvr).
    var tvr: TwoViewReconstruction?

    /// Pinhole(const std::vector<float> _vParameters)
    override init(_ vParameters: [Float]) {
        super.init(vParameters)
        precondition(mvParameters.count == 4, "Pinhole: 4 parameters")
        mnId = GeometricCamera.nNextId
        GeometricCamera.nNextId += 1
        mnType = GeometricCamera.CAM_PINHOLE
    }
    /// Pinhole(Pinhole* pPinhole)
    convenience init(_ pPinhole: Pinhole) { self.init(pPinhole.mvParameters) }

    /// Pinhole::project(const cv::Point3f&): float arithmetic (the Point3f and Vector3f overloads
    /// are the same computation).
    func projectPoint(_ p3D: Point3f) -> Point2f {
        return Point2f(mvParameters[0] * p3D.x / p3D.z + mvParameters[2],
                       mvParameters[1] * p3D.y / p3D.z + mvParameters[3])
    }
    /// Pinhole::project(const Eigen::Vector3f&)
    override func project(_ v3D: Vector3f) -> Vector2f {
        var res = Vector2f(repeating: 0)
        res[0] = mvParameters[0] * v3D[0] / v3D[2] + mvParameters[2]
        res[1] = mvParameters[1] * v3D[1] / v3D[2] + mvParameters[3]
        return res
    }
    /// Pinhole::project(const Eigen::Vector3d&): the float parameters are promoted to double.
    override func project(_ v3D: Vector3d) -> Vector2d {
        var res = Vector2d(repeating: 0)
        res[0] = Double(mvParameters[0]) * v3D[0] / v3D[2] + Double(mvParameters[2])
        res[1] = Double(mvParameters[1]) * v3D[1] / v3D[2] + Double(mvParameters[3])
        return res
    }
    /// Pinhole::projectMat
    override func projectMat(_ p3D: Point3f) -> Vector2f {
        let point = projectPoint(p3D)
        return Vector2f(point.x, point.y)
    }
    override func uncertainty2(_ p2D: Vector2d) -> Float { 1.0 }
    /// Pinhole::unprojectEig
    override func unprojectEig(_ p2D: Point2f) -> Vector3f {
        return Vector3f((p2D.x - mvParameters[2]) / mvParameters[0], (p2D.y - mvParameters[3]) / mvParameters[1],
                        1.0)
    }
    /// Pinhole::unproject
    override func unproject(_ p2D: Point2f) -> Point3f {
        return Point3f((p2D.x - mvParameters[2]) / mvParameters[0], (p2D.y - mvParameters[3]) / mvParameters[1],
                       1.0)
    }
    /// Pinhole::projectJac: float parameters promoted to double, as in the C++ expressions.
    override func projectJac(_ v3D: Vector3d) -> Matrix23d {
        var Jac = Matrix23d()
        Jac[r: 0, c: 0] = Double(mvParameters[0]) / v3D[2]
        Jac[r: 0, c: 1] = 0.0
        Jac[r: 0, c: 2] = Double(-mvParameters[0]) * v3D[0] / (v3D[2] * v3D[2])
        Jac[r: 1, c: 0] = 0.0
        Jac[r: 1, c: 1] = Double(mvParameters[1]) / v3D[2]
        Jac[r: 1, c: 2] = Double(-mvParameters[1]) * v3D[1] / (v3D[2] * v3D[2])
        return Jac
    }
    /// Pinhole::ReconstructWithTwoViews
    override func ReconstructWithTwoViews(_ vKeys1: [ORBKeyPoint], _ vKeys2: [ORBKeyPoint], _ vMatches12: [Int],
                                          _ T21: inout Sophus.SE3f, _ vP3D: inout [Point3f],
                                          _ vbTriangulated: inout [Bool]) -> Bool {
        if tvr == nil {
            let K = toK_()
            tvr = TwoViewReconstruction(K)
        }
        return tvr!.Reconstruct(vKeys1, vKeys2, vMatches12, &T21, &vP3D, &vbTriangulated)
    }
    /// Pinhole::toK_
    override func toK_() -> Matrix3f {
        var K = Matrix3f()
        K[r: 0, c: 0] = mvParameters[0]; K[r: 0, c: 1] = 0.0; K[r: 0, c: 2] = mvParameters[2]
        K[r: 1, c: 0] = 0.0; K[r: 1, c: 1] = mvParameters[1]; K[r: 1, c: 2] = mvParameters[3]
        K[r: 2, c: 0] = 0.0; K[r: 2, c: 1] = 0.0; K[r: 2, c: 2] = 1.0
        return K
    }
    /// Pinhole::epipolarConstrain
    override func epipolarConstrain(_ pCamera2: GeometricCamera, _ kp1: ORBKeyPoint, _ kp2: ORBKeyPoint,
                                    _ R12: Matrix3f, _ t12: Vector3f, _ sigmaLevel: Float, _ unc: Float) -> Bool {
        // Compute Fundamental Matrix
        let t12x = Sophus.SO3f.hat(t12)
        let K1 = toK_()
        let K2 = pCamera2.toK_()
        // K1.transpose().inverse() * t12x * R12 * K2.inverse(): evaluated left to right, each
        // 3x3 product with Eigen's coefficient order (sum over k from 0).
        let F12 = pinholeMul3(pinholeMul3(pinholeMul3(eigenInverse(K1.transpose), t12x), R12), eigenInverse(K2))

        // Epipolar line in second image l = x1'F12 = [a b c]
        // clang contracts the multiplications that feed an addition into fused multiply-adds:
        // x*F0 + y*F1 + F2 is fma(x, F0, y*F1) + F2.
        let a: Float = (kp1.y * F12[r: 1, c: 0]).addingProduct(kp1.x, F12[r: 0, c: 0]) + F12[r: 2, c: 0]
        let b: Float = (kp1.y * F12[r: 1, c: 1]).addingProduct(kp1.x, F12[r: 0, c: 1]) + F12[r: 2, c: 1]
        let c: Float = (kp1.y * F12[r: 1, c: 2]).addingProduct(kp1.x, F12[r: 0, c: 2]) + F12[r: 2, c: 2]

        let num: Float = (b * kp2.y).addingProduct(a, kp2.x) + c

        let den: Float = (b * b).addingProduct(a, a)

        if den == 0 {
            return false
        }

        let dsqr: Float = num * num / den

        // 3.84 is a double literal: the comparison is done in double.
        return Double(dsqr) < 3.84 * Double(unc)
    }
    /// Pinhole::matchAndtriangulate (inline in Pinhole.h: always false)
    override func matchAndtriangulate(_ kp1: ORBKeyPoint, _ kp2: ORBKeyPoint, _ pOther: GeometricCamera,
                                      _ Tcw1: Sophus.SE3f, _ Tcw2: Sophus.SE3f, _ sigmaLevel1: Float,
                                      _ sigmaLevel2: Float, _ x3Dtriangulated: inout Vector3f) -> Bool {
        false
    }
    /// Pinhole::IsEqual: same type, same number of parameters, each within 1e-6 (the difference is a
    /// float, the tolerance a double literal).
    override func IsEqual(_ pCam: GeometricCamera) -> Bool {
        if pCam.GetType() != GeometricCamera.CAM_PINHOLE {
            return false
        }

        let pPinholeCam = pCam as! Pinhole

        if size() != pPinholeCam.size() {
            return false
        }

        var is_same_camera = true
        for i in 0..<size() {
            if Double(abs(mvParameters[i] - pPinholeCam.getParameter(i))) > 1e-6 {
                is_same_camera = false
                break
            }
        }
        return is_same_camera
    }
}

/// Eigen's 3x3 float product A * B as Eigen 3.4 evaluates it on arm64 (see ImuTypes.swift): rows 0
/// and 1 are computed as 2-float packets with fused multiply-adds over k = 0, 1, 2; row 2 is the
/// scalar sum p0 + (p1 + p2) of the products.
private func pinholeMul3(_ A: Matrix3f, _ B: Matrix3f) -> Matrix3f {
    var C = Matrix3f()
    for c in 0..<3 {
        for r in 0..<3 {
            let a0 = A[r: r, c: 0], a1 = A[r: r, c: 1], a2 = A[r: r, c: 2]
            let b0 = B[r: 0, c: c], b1 = B[r: 1, c: c], b2 = B[r: 2, c: c]
            if r < 2 {
                C[r: r, c: c] = (a0 * b0).addingProduct(a1, b1).addingProduct(a2, b2)
            } else {
                let p0 = a0 * b0
                let p1 = a1 * b1
                let p2 = a2 * b2
                C[r: r, c: c] = p0 + (p1 + p2)
            }
        }
    }
    return C
}

/// OpenCV's cvUndistortPointsInternal (undistort.dispatch.cpp, 4.10.0) for the call
/// cv::undistortPoints(src, dst, K, distCoeffs, noArray(), P = K): criteria MAX_ITER 5, no R, the
/// radial-tangential model with 4 (k1 k2 p1 p2) or 5 (+ k3) coefficients. K and the coefficients are
/// converted to double (cvConvert), RR = P * I = P (cvMatMul with the identity is exact), the tilt
/// matrix is the identity (k[12] == k[13] == 0), and every point is computed in double.
private struct CvUndistortPointsInternal {
    var RR = [[Double]](repeating: [Double](repeating: 0, count: 3), count: 3)
    var k = [Double](repeating: 0, count: 14)
    let fx: Double, fy: Double, ifx: Double, ify: Double, cx: Double, cy: Double
    let maxCount = 5

    init(_ K: Matrix3f, _ distCoef: [Float]) {
        precondition(distCoef.count == 4 || distCoef.count == 5, "undistortPoints: 4 or 5 distortion coefficients")
        var A = [[Double]](repeating: [Double](repeating: 0, count: 3), count: 3)
        for r in 0..<3 { for c in 0..<3 { A[r][c] = Double(K[r: r, c: c]); RR[r][c] = A[r][c] } }
        for i in 0..<distCoef.count { k[i] = Double(distCoef[i]) }
        fx = A[0][0]
        fy = A[1][1]
        ifx = 1.0 / fx
        ify = 1.0 / fy
        cx = A[0][2]
        cy = A[1][2]
    }

    /// The body of the per-point loop: (u, v) -> undistorted (x, y) in pixels of P, in double.
    func point(_ u: Double, _ v: Double) -> (Double, Double) {
        var x = (u - cx) * ifx
        var y = (v - cy) * ify

        // compensate tilt distortion: invMatTilt is the identity, so vecUntilt = (x, y, 1)
        // (Matx33d * Vec3d with the entries 0 and 1 is exact) and invProj = 1.
        let vu0 = 1.0 * x + 0.0 * y + 0.0 * 1.0
        let vu1 = 0.0 * x + 1.0 * y + 0.0 * 1.0
        let vu2 = 0.0 * x + 0.0 * y + 1.0 * 1.0
        let invProj = vu2 != 0 ? 1.0 / vu2 : 1.0
        let x0 = invProj * vu0
        let y0 = invProj * vu1
        x = x0
        y = y0

        // compensate distortion iteratively
        var j = 0
        while true {
            if j >= maxCount { break }
            // The OpenCV sources are compiled with clang's -ffp-contract=on: every multiplication
            // that feeds an addition within one expression is a fused multiply-add (the left
            // product where both operands of + are products). The expressions below spell those
            // fusions out (a.addingProduct(b, c) = fma(b, c, a), one rounding).
            let r2 = (y * y).addingProduct(x, x)  // x*x + y*y
            // (1 + ((k[7]*r2 + k[6])*r2 + k[5])*r2) / (1 + ((k[4]*r2 + k[1])*r2 + k[0])*r2)
            let n1 = k[6].addingProduct(k[7], r2)
            let n2 = k[5].addingProduct(n1, r2)
            let num = (1.0).addingProduct(n2, r2)
            let d1 = k[1].addingProduct(k[4], r2)
            let d2 = k[0].addingProduct(d1, r2)
            let den = (1.0).addingProduct(d2, r2)
            let icdist = num / den
            if icdist < 0 {  // test: undistortPoints.regression_14583
                x = (u - cx) * ifx
                y = (v - cy) * ify
                break
            }
            // 2*k[2]*x*y + k[3]*(r2 + 2*x*x) + k[8]*r2 + k[9]*r2*r2
            let Px = r2.addingProduct(2 * x, x)
            var deltaX = (k[3] * Px).addingProduct(2 * k[2] * x, y)
            deltaX = deltaX.addingProduct(k[8], r2)
            deltaX = deltaX.addingProduct(k[9] * r2, r2)
            // k[2]*(r2 + 2*y*y) + 2*k[3]*x*y + k[10]*r2 + k[11]*r2*r2
            let Qy = r2.addingProduct(2 * y, y)
            var deltaY = (2 * k[3] * x * y).addingProduct(k[2], Qy)
            deltaY = deltaY.addingProduct(k[10], r2)
            deltaY = deltaY.addingProduct(k[11] * r2, r2)
            x = (x0 - deltaX) * icdist
            y = (y0 - deltaY) * icdist
            j += 1
        }

        let xx = (RR[0][1] * y).addingProduct(RR[0][0], x) + RR[0][2]
        let yy = (RR[1][1] * y).addingProduct(RR[1][0], x) + RR[1][2]
        let ww = 1.0 / ((RR[2][1] * y).addingProduct(RR[2][0], x) + RR[2][2])
        return (xx * ww, yy * ww)
    }
}

/// cv::undistortPoints(src, dst, K, distCoeffs, noArray(), K) for CV_32FC2 points, as
/// Frame::UndistortKeyPoints and Frame::ComputeImageBounds call it: the double results of
/// cvUndistortPointsInternal stored as float.
func cvUndistortPoints(_ points: [Point2f], _ K: Matrix3f, _ distCoef: [Float]) -> [Point2f] {
    let und = CvUndistortPointsInternal(K, distCoef)
    var dst = [Point2f](repeating: Point2f(0, 0), count: points.count)
    for i in 0..<points.count {
        let (x, y) = und.point(Double(points[i].x), Double(points[i].y))
        dst[i] = Point2f(Float(x), Float(y))
    }
    return dst
}
