//
//  CVStereoRectify.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The three OpenCV 4.10.0 functions that ORB-SLAM3 uses for a stereo pinhole pair that must be
//  rectified (Settings::precomputeRectificationMaps, System::TrackStereo), translated from the
//  OpenCV sources as the Mac / iOS arm64 build compiles them (NEON baseline, no IPP, no OpenCL,
//  Carotene on, which has no remap or undistort entry):
//  - cvStereoRectify (modules/calib3d/src/calibration.cpp: cv::stereoRectify, cvStereoRectify,
//    icvGetRectangles, cvRodrigues2 without the Jacobian, cvProjectPoints2Internal without
//    derivatives) with the pieces of core it calls: the Jacobi SVD of a 3x3 matrix
//    (modules/core/src/lapack.cpp: JacobiSVDImpl_<double>, VBLAS<double>::givens, _SVDcompute, cv::RNG),
//    cv::gemm for 3x3 matrices (modules/core/src/matmul.simd.hpp: the small-matrix path and
//    GEMMSingleMul with GEMM_2_T), cv::norm L2 of a 3-vector (norm.cpp, normL2Sqr), Mat::cross
//    (matrix_operations.cpp), cv::mean of 4 two-channel float points (mean.dispatch.cpp,
//    sum.simd.hpp Sum_SIMD<float, double>), cvConvertScale, Matx products (matx.inl.hpp),
//    cvUndistortPointsInternal with R and P (modules/calib3d/src/undistort.dispatch.cpp) and
//    detail::computeTiltProjectionMatrix (distortion_model.hpp);
//  - cvInitUndistortRectifyMap for CV_32FC1 maps (undistort.dispatch.cpp: initUndistortRectifyMap,
//    getDefaultNewCameraMatrix; undistort.simd.hpp: initUndistortRectifyMapComputer, the 2 x
//    v_float64x2 NEON loop and the scalar tail) with the 3x3 cv::invert(DECOMP_LU) of lapack.cpp;
//  - cvRemapLinear8u: cv::remap(src, dst, map1, map2, INTER_LINEAR) for an 8UC1 image with two
//    CV_32FC1 maps and the default border (BORDER_CONSTANT, 0) (modules/imgproc/src/imgwarp.cpp:
//    cv::remap, RemapInvoker's planar float -> fixed-point conversion, both the v_float32x4 path
//    and the scalar one, remapBilinear with FixedPtCast<int, uchar, 15> and RemapVec_8u,
//    initInterTab2D(INTER_LINEAR, fixpt)). On arm64 without IPP cv::remap takes exactly this path:
//    CALL_HAL(remap32f) is not implemented by Carotene, so the float maps are converted block by
//    block (128 x 128 for 752 x 480) to 16-bit integer coordinates and 5+5-bit fractions, and the
//    pixel is the fixed-point bilinear sum (S00 w0 + S01 w1 + S10 w2 + S11 w3 + 2^14) >> 15 with
//    the 2^15-scaled weights.
//  What was changed: CvMat / cv::Mat become arrays (row-major [Double] of 9 for 3x3, 12 for 3x4,
//  16 for 4x4; maps and images as width x height row-major arrays). Only the paths ORB-SLAM3 can
//  reach are ported: double matrices, float distortion (as camera1DistortionCoef returns it, or none),
//  CV_32FC1 maps, 8UC1 images, INTER_LINEAR, BORDER_CONSTANT 0, no WARP_RELATIVE_MAP. Rodrigues'
//  Jacobian and projectPoints' derivatives are not computed (cvStereoRectify asks for neither; the
//  Rodrigues round trip in cvProjectPoints2 is skipped: it only feeds the Jacobian and is then
//  overwritten by cvCopy(r_vec, &matR)). icvGetRectangles runs only for alpha >= 0: with alpha < 0
//  (ORB-SLAM3 passes -1) its results are not read and no roi is requested.
//  Exactness: bit-exact with the compiled OpenCV is the aim and is checked by
//  scripts/settings_stereo_check. clang compiles OpenCV with -ffp-contract=on: a*b + c within one
//  C++ expression is one fused multiply-add (the left product when both operands are products,
//  a*b - c*d = fma(a, b, -(c*d)), s += a*b = fma(a, b, s)); the expressions below spell these out
//  with addingProduct. NEON intrinsics are not contracted (v_add(v_mul(a, b), ...) stays two
//  roundings); v_muladd / v_fma on float64x2 is vfmaq_f64 (fused). acos, cos, sin and sqrt
//  are the system libm, the same calls as the C++; the Jacobi SVD uses lapack.cpp's own hypot.
//  scripts/settings_stereo_check: 200 random cases each of Rodrigues, undistortPoints,
//  stereoRectify + initUndistortRectifyMap and remap, 188 targeted edge cases (singular and
//  out-of-range Rodrigues inputs, half turns, icdist < 0, 8 / 12 / 14 coefficients, tiny and singular
//  maps, exact-axis baselines, remap column blocks with infinite / NaN coordinates), and 2 x 100 EuRoC
//  stereo pairs, all bit-exact.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  OpenCV (calib3d/src/calibration.cpp, calib3d/src/undistort.dispatch.cpp, calib3d/src/
//  undistort.simd.hpp, calib3d/src/distortion_model.hpp, imgproc/src/imgwarp.cpp, core/src/lapack.cpp,
//  core/src/matmul.simd.hpp, core/src/norm.cpp, core/src/sum.simd.hpp, core/src/mean.dispatch.cpp,
//  core/src/matrix_operations.cpp, core/include/opencv2/core/matx.inl.hpp): Apache 2 licence,
//  Copyright (C) 2000-2022 Intel Corporation and others, OpenCV Foundation.
//

import Foundation
import simd

// MARK: - Small helpers (core)

/// OpenCV's flags of stereoRectify (calib3d.hpp).
let CV_CALIB_ZERO_DISPARITY = 0x00400

/// A float map of initUndistortRectifyMap (CV_32FC1), row-major.
struct CVFloatMap {
    var width: Int
    var height: Int
    var data: [Float]
}

/// Matx<double,3,3> * Matx<double,3,3> (Matx_MatMulOp): s = 0; s += a(i,k)*b(k,j), fused.
@inline(__always) private func matxMul33(_ a: [Double], _ b: [Double]) -> [Double] {
    var c = [Double](repeating: 0, count: 9)
    for i in 0..<3 {
        for j in 0..<3 {
            var s = 0.0
            for k in 0..<3 { s = s.addingProduct(a[i * 3 + k], b[k * 3 + j]) }
            c[i * 3 + j] = s
        }
    }
    return c
}

/// Matx<double,3,3> * Vec3d (Matx_MatMulOp).
@inline(__always) private func matxMul33v(_ a: [Double], _ v: (Double, Double, Double)) -> (Double, Double, Double) {
    var r = [0.0, 0.0, 0.0]
    let b = [v.0, v.1, v.2]
    for i in 0..<3 {
        var s = 0.0
        for k in 0..<3 { s = s.addingProduct(a[i * 3 + k], b[k]) }
        r[i] = s
    }
    return (r[0], r[1], r[2])
}

/// cv::gemm(A, B, 1, noArray(), 0, D, 0) for 3x3 * 3x3 double: gemmImpl's small-matrix path
/// (len 3 == d_size.width): t = a0*b0 + a1*b1 + a2*b2, d = t*alpha + c*beta with c = zero.
private func cvGemm33(_ a: [Double], _ b: [Double]) -> [Double] {
    let alpha = 1.0, beta = 0.0, c = 0.0
    var d = [Double](repeating: 0, count: 9)
    for i in 0..<3 {
        for j in 0..<3 {
            // a[0]*b[0] + a[1]*b[b_step] + a[2]*b[b_step*2]
            let t = (a[i * 3 + 1] * b[3 + j]).addingProduct(a[i * 3 + 0], b[j]).addingProduct(a[i * 3 + 2], b[6 + j])
            d[i * 3 + j] = (c * beta).addingProduct(t, alpha)
        }
    }
    return d
}

/// cv::gemm(A, b, 1, noArray(), 0, d, 0) for 3x3 * 3x1 double (cvMatMul): the small-matrix path's
/// column branch (len 3 == d_size.height, c_step0 = 0).
private func cvGemm33x31(_ a: [Double], _ b: [Double]) -> [Double] {
    let alpha = 1.0, beta = 0.0, c = 0.0
    var d = [0.0, 0.0, 0.0]
    for r in 0..<3 {
        let t = (a[r * 3 + 1] * b[1]).addingProduct(a[r * 3 + 0], b[0]).addingProduct(a[r * 3 + 2], b[2])
        d[r] = (c * beta).addingProduct(t, alpha)
    }
    return d
}

/// cv::gemm(A, B, 1, noArray(), 0, D, GEMM_2_T) for 3x3 double: GEMMSingleMul<double,double>,
/// the A * Bt branch (s0 += a[k]*b[k] fused from 0; s0 = (s0+s1+s2+s3)*alpha with s1..s3 = 0).
private func cvGemm33BT(_ a: [Double], _ b: [Double]) -> [Double] {
    let alpha = 1.0
    var d = [Double](repeating: 0, count: 9)
    for i in 0..<3 {
        for j in 0..<3 {
            var s0 = 0.0
            let s1 = 0.0, s2 = 0.0, s3 = 0.0
            for k in 0..<3 { s0 = s0.addingProduct(a[i * 3 + k], b[j * 3 + k]) }
            s0 = (((s0 + s1) + s2) + s3) * alpha
            d[i * 3 + j] = s0
        }
    }
    return d
}

/// cv::norm(x, NORM_L2) of a continuous 3x1 double: normL2Sqr (s += v*v fused), result 0 + s, sqrt.
private func cvNormL2(_ v: [Double]) -> Double {
    var s = 0.0
    for x in v { s = s.addingProduct(x, x) }
    let result = 0.0 + s
    return result.squareRoot()
}

/// cv::norm(Point3d): sqrt(x*x + y*y + z*z) with clang's fusion.
@inline(__always) private func cvNormPoint3d(_ x: Double, _ y: Double, _ z: Double) -> Double {
    return (y * y).addingProduct(x, x).addingProduct(z, z).squareRoot()
}

/// Mat::cross for 3x1 double.
private func cvCross(_ a: [Double], _ b: [Double]) -> [Double] {
    // c[0] = a[1]*b[2] - a[2]*b[1] = fma(a[1], b[2], -(a[2]*b[1])), and so on
    return [(-(a[2] * b[1])).addingProduct(a[1], b[2]),
            (-(a[0] * b[2])).addingProduct(a[2], b[0]),
            (-(a[1] * b[0])).addingProduct(a[0], b[1])]
}

/// The cv::RNG of JacobiSVDImpl_ (core/src/rand.cpp, RNG::next): state = (unsigned)state *
/// CV_RNG_COEFF + (state >> 32).
private struct CVRNG {
    var state: UInt64
    mutating func next() -> UInt32 {
        state = UInt64(UInt32(truncatingIfNeeded: state)) &* 4164903690 &+ (state >> 32)
        return UInt32(truncatingIfNeeded: state)
    }
}

/// lapack.cpp's own static hypot<double> (not libm's): a*sqrt(1 + b*b) with b /= a, the larger first.
@inline(__always) private func cvLapackHypot(_ aIn: Double, _ bIn: Double) -> Double {
    var a = abs(aIn), b = abs(bIn)
    if a > b {
        b /= a
        return a * (1.0).addingProduct(b, b).squareRoot()
    }
    if b > 0 {
        a /= b
        return b * (1.0).addingProduct(a, a).squareRoot()
    }
    return 0
}

/// JacobiSVDImpl_<double>(At, astep, W, Vt, vstep, m, n, n1, DBL_MIN, DBL_EPSILON*10)
/// (core/src/lapack.cpp). At: n rows of length m (row-major, step m); Vt: n x n. The Givens
/// update of Vt runs VBLAS<double>::givens (NEON, 2 lanes, not fused) for k <= n - 2 in steps of 2,
/// the rest in the scalar fused loop.
private func jacobiSVDImplDouble(_ At: inout [Double], _ W_out: inout [Double], _ Vt: inout [Double],
                                 _ m: Int, _ n: Int, _ n1: Int) {
    let minval = Double.leastNormalMagnitude   // DBL_MIN
    let eps = Double.ulpOfOne * 10             // DBL_EPSILON*10
    let astep = m, vstep = n
    var W = [Double](repeating: 0, count: n)
    let max_iter = max(m, 30)

    for i in 0..<n {
        var sd = 0.0
        for k in 0..<m {
            let t = At[i * astep + k]
            sd = sd.addingProduct(t, t)
        }
        W[i] = sd
        for k in 0..<n { Vt[i * vstep + k] = 0 }
        Vt[i * vstep + i] = 1
    }

    for _ in 0..<max_iter {
        var changed = false
        for i in 0..<(n - 1) {
            for j in (i + 1)..<n {
                var a = W[i], p = 0.0, b = W[j]
                for k in 0..<m { p = p.addingProduct(At[i * astep + k], At[j * astep + k]) }

                if abs(p) <= eps * (a * b).squareRoot() { continue }

                p *= 2
                let beta = a - b, gamma = cvLapackHypot(p, beta)
                let c: Double, s: Double
                if beta < 0 {
                    let delta = (gamma - beta) * 0.5
                    s = (delta / gamma).squareRoot()
                    c = p / (gamma * s * 2)
                } else {
                    c = ((gamma + beta) / (gamma * 2)).squareRoot()
                    s = p / (gamma * c * 2)
                }

                a = 0; b = 0
                for k in 0..<m {
                    let Ai = At[i * astep + k], Aj = At[j * astep + k]
                    let t0 = (s * Aj).addingProduct(c, Ai)       // c*Ai[k] + s*Aj[k]
                    let t1 = (c * Aj).addingProduct(-s, Ai)      // -s*Ai[k] + c*Aj[k]
                    At[i * astep + k] = t0; At[j * astep + k] = t1
                    a = a.addingProduct(t0, t0); b = b.addingProduct(t1, t1)
                }
                W[i] = a; W[j] = b
                changed = true

                // vblas.givens(Vi, Vj, n, c, s): v_add(v_mul(a0, c2), v_mul(b0, s2)),
                // v_sub(v_mul(b0, c2), v_mul(a0, s2)), two lanes at a time, no fusion.
                var k = 0
                while k <= n - 2 {
                    for l in k..<(k + 2) {
                        let vi = Vt[i * vstep + l], vj = Vt[j * vstep + l]
                        let t0 = vi * c + vj * s
                        let t1 = vj * c - vi * s
                        Vt[i * vstep + l] = t0; Vt[j * vstep + l] = t1
                    }
                    k += 2
                }
                while k < n {
                    let vi = Vt[i * vstep + k], vj = Vt[j * vstep + k]
                    let t0 = (s * vj).addingProduct(c, vi)
                    let t1 = (c * vj).addingProduct(-s, vi)
                    Vt[i * vstep + k] = t0; Vt[j * vstep + k] = t1
                    k += 1
                }
            }
        }
        if !changed { break }
    }

    for i in 0..<n {
        var sd = 0.0
        for k in 0..<m {
            let t = At[i * astep + k]
            sd = sd.addingProduct(t, t)
        }
        W[i] = sd.squareRoot()
    }

    for i in 0..<(n - 1) {
        var j = i
        for k in (i + 1)..<n where W[j] < W[k] { j = k }
        if i != j {
            W.swapAt(i, j)
            for k in 0..<m { At.swapAt(i * astep + k, j * astep + k) }
            for k in 0..<n { Vt.swapAt(i * vstep + k, j * vstep + k) }
        }
    }

    for i in 0..<n { W_out[i] = W[i] }

    var rng = CVRNG(state: 0x12345678)
    for i in 0..<n1 {
        var sd = i < n ? W[i] : 0
        var ii = 0
        while ii < 100 && sd <= minval {
            // a zero singular value: a random vector, orthogonalised against the previous ones
            let val0 = 1.0 / Double(m)
            for k in 0..<m {
                let v = (rng.next() & 256) != 0 ? val0 : -val0
                At[i * astep + k] = v
            }
            for _ in 0..<2 {
                for j in 0..<i {
                    sd = 0
                    for k in 0..<m { sd = sd.addingProduct(At[i * astep + k], At[j * astep + k]) }
                    var asum = 0.0
                    for k in 0..<m {
                        // (_Tp)(At[i,k] - sd*At[j,k]): the product is the right operand, fused
                        let tf = At[i * astep + k].addingProduct(-sd, At[j * astep + k])
                        At[i * astep + k] = tf
                        asum += abs(tf)
                    }
                    asum = asum > eps * 100 ? 1 / asum : 0
                    for k in 0..<m { At[i * astep + k] *= asum }
                }
            }
            sd = 0
            for k in 0..<m {
                let t = At[i * astep + k]
                sd = sd.addingProduct(t, t)
            }
            sd = sd.squareRoot()
            ii += 1
        }
        let s = sd > minval ? 1 / sd : 0.0
        for k in 0..<m { At[i * astep + k] *= s }
    }
}

/// SVD::compute(Matx33d R, W, U, Vt) (flags 0): _SVDcompute transposes R into At, runs
/// JacobiSVD (m = n = n1 = 3), U = At^T, Vt as computed.
private func cvSVD33(_ R: [Double]) -> (W: [Double], U: [Double], Vt: [Double]) {
    var At = [Double](repeating: 0, count: 9)
    for r in 0..<3 { for c in 0..<3 { At[c * 3 + r] = R[r * 3 + c] } }
    var W = [0.0, 0.0, 0.0]
    var Vt = [Double](repeating: 0, count: 9)
    jacobiSVDImplDouble(&At, &W, &Vt, 3, 3, 3)
    var U = [Double](repeating: 0, count: 9)
    for r in 0..<3 { for c in 0..<3 { U[r * 3 + c] = At[c * 3 + r] } }
    return (W, U, Vt)
}

// MARK: - cvRodrigues2 (calib3d/src/calibration.cpp), without the Jacobian

/// cvRodrigues2 for a rotation vector (3x1 double) -> 3x3 rotation matrix (double).
func cvRodriguesVecToMat(_ rv: [Double]) -> [Double] {
    var rx = rv[0], ry = rv[1], rz = rv[2]
    let theta = cvNormPoint3d(rx, ry, rz)
    if theta < Double.ulpOfOne {
        return [1, 0, 0, 0, 1, 0, 0, 0, 1]
    }
    let c = cos(theta)
    let s = sin(theta)
    let c1 = 1.0 - c
    let itheta = theta != 0 ? 1.0 / theta : 0.0
    rx *= itheta; ry *= itheta; rz *= itheta

    let rrt = [rx * rx, rx * ry, rx * rz, rx * ry, ry * ry, ry * rz, rx * rz, ry * rz, rz * rz]
    let r_x = [0, -rz, ry, rz, 0, -rx, -ry, rx, 0]
    let eye: [Double] = [1, 0, 0, 0, 1, 0, 0, 0, 1]
    // R = c*Matx33d::eye() + c1*rrt + s*r_x, each Matx operation element by element
    var R = [Double](repeating: 0, count: 9)
    for i in 0..<9 {
        let a = eye[i] * c
        let b = rrt[i] * c1
        let ab = a + b
        R[i] = ab + r_x[i] * s
    }
    return R
}

/// cvRodrigues2 for a 3x3 rotation matrix (double) -> rotation vector (3x1 double).
func cvRodriguesMatToVec(_ src: [Double]) -> [Double] {
    // checkRange(R, true, NULL, -100, 100): finite and in [-100, 100)
    for v in src where !(v.isFinite && v >= -100 && v < 100) { return [0, 0, 0] }

    let svd = cvSVD33(src)
    let R = matxMul33(svd.U, svd.Vt)

    var rx = R[7] - R[5], ry = R[2] - R[6], rz = R[3] - R[1]

    let s = ((ry * ry).addingProduct(rx, rx).addingProduct(rz, rz) * 0.25).squareRoot()
    var c = (R[0] + R[4] + R[8] - 1) * 0.5
    c = c > 1.0 ? 1.0 : c < -1.0 ? -1.0 : c
    var theta = acos(c)

    if s < 1e-5 {
        if c > 0 {
            rx = 0; ry = 0; rz = 0
        } else {
            var t = (R[0] + 1) * 0.5
            rx = max(t, 0.0).squareRoot()
            t = (R[4] + 1) * 0.5
            ry = max(t, 0.0).squareRoot() * (R[1] < 0 ? -1.0 : 1.0)
            t = (R[8] + 1) * 0.5
            rz = max(t, 0.0).squareRoot() * (R[2] < 0 ? -1.0 : 1.0)
            if abs(rx) < abs(ry) && abs(rx) < abs(rz) && (R[5] > 0) != (ry * rz > 0) {
                rz = -rz
            }
            theta /= cvNormPoint3d(rx, ry, rz)
            rx *= theta; ry *= theta; rz *= theta
        }
    } else {
        var vth = 1 / (2 * s)
        vth *= theta
        rx *= vth; ry *= vth; rz *= vth
    }
    return [rx, ry, rz]
}

// MARK: - detail::computeTiltProjectionMatrix (calib3d/src/distortion_model.hpp)

/// matTilt and invMatTilt for tauX, tauY (double).
private func cvComputeTiltProjectionMatrix(_ tauX: Double, _ tauY: Double) -> (matTilt: [Double], invMatTilt: [Double]) {
    let cTauX = cos(tauX)
    let sTauX = sin(tauX)
    let cTauY = cos(tauY)
    let sTauY = sin(tauY)
    let matRotX: [Double] = [1, 0, 0, 0, cTauX, sTauX, 0, -sTauX, cTauX]
    let matRotY: [Double] = [cTauY, 0, -sTauY, 0, 1, 0, sTauY, 0, cTauY]
    let matRotXY = matxMul33(matRotY, matRotX)
    let matProjZ: [Double] = [matRotXY[8], 0, -matRotXY[2], 0, matRotXY[8], -matRotXY[5], 0, 0, 1]
    let matTilt = matxMul33(matProjZ, matRotXY)
    let inv = 1.0 / matRotXY[8]
    let invMatProjZ: [Double] = [inv, 0, inv * matRotXY[2], 0, inv, inv * matRotXY[5], 0, 0, 1]
    var rt = [Double](repeating: 0, count: 9)
    for r in 0..<3 { for c in 0..<3 { rt[r * 3 + c] = matRotXY[c * 3 + r] } }
    let invMatTilt = matxMul33(rt, invMatProjZ)
    return (matTilt, invMatTilt)
}

// MARK: - cvUndistortPointsInternal (calib3d/src/undistort.dispatch.cpp)

/// cvUndistortPoints(src, dst, A, distCoeffs, R, P) (criteria COUNT, 5 iterations) for double
/// points. A: 3x3 double; dist: float coefficients (4, 5, 8, 12 or 14) or nil; R: 3x3 or nil;
/// P: 3x3 or 3x4 (only the first 3 columns are used) or nil. Float points are given as
/// Double(float) and the caller rounds the result to float (CV_32FC2).
func cvUndistortPointsRP(_ pts: [(Double, Double)], _ A: [Double], _ dist: [Float]?,
                         _ matR: [Double]?, _ matP: [Double]?, _ matPCols: Int = 3) -> [(Double, Double)] {
    var k = [Double](repeating: 0, count: 14)
    var invMatTilt: [Double] = [1, 0, 0, 0, 1, 0, 0, 0, 1]
    if let d = dist {
        precondition([4, 5, 8, 12, 14].contains(d.count), "undistortPoints: 4, 5, 8, 12 or 14 coefficients")
        for i in 0..<d.count { k[i] = Double(d[i]) }
        if k[12] != 0 || k[13] != 0 {
            invMatTilt = cvComputeTiltProjectionMatrix(k[12], k[13]).invMatTilt
        }
    }
    var RR: [Double] = matR ?? [1, 0, 0, 0, 1, 0, 0, 0, 1]
    if let P = matP {
        var PP = [Double](repeating: 0, count: 9)
        for r in 0..<3 { for c in 0..<3 { PP[r * 3 + c] = P[r * matPCols + c] } }
        RR = cvGemm33(PP, RR)
    }

    let fx = A[0], fy = A[4]
    let ifx = 1.0 / fx, ify = 1.0 / fy
    let cx = A[2], cy = A[5]
    let maxCount = 5

    var out = [(Double, Double)]()
    out.reserveCapacity(pts.count)
    for (u, v) in pts {
        var x = (u - cx) * ifx
        var y = (v - cy) * ify

        if dist != nil {
            let vu = matxMul33v(invMatTilt, (x, y, 1))
            let invProj = vu.2 != 0 ? 1.0 / vu.2 : 1.0
            x = invProj * vu.0
            y = invProj * vu.1
            let x0 = x, y0 = y

            var j = 0
            while true {
                if j >= maxCount { break }
                let r2 = (y * y).addingProduct(x, x)
                let n1 = k[6].addingProduct(k[7], r2)
                let n2 = k[5].addingProduct(n1, r2)
                let num = (1.0).addingProduct(n2, r2)
                let d1 = k[1].addingProduct(k[4], r2)
                let d2 = k[0].addingProduct(d1, r2)
                let den = (1.0).addingProduct(d2, r2)
                let icdist = num / den
                if icdist < 0 {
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
        }

        let xx = (RR[1] * y).addingProduct(RR[0], x) + RR[2]
        let yy = (RR[4] * y).addingProduct(RR[3], x) + RR[5]
        let ww = 1.0 / ((RR[7] * y).addingProduct(RR[6], x) + RR[8])
        out.append((xx * ww, yy * ww))
    }
    return out
}

// MARK: - cvProjectPoints2Internal (calib3d/src/calibration.cpp), no derivatives

/// cvProjectPoints2(objectPoints (CV_32FC3), R (3x3 double), t (3x1 double), A, distCoeffs = NULL,
/// imagePoints (CV_32FC2)): the generic double loop; the result is rounded to float by the final
/// cvConvert. Only fx = a[0], fy = a[4], cx = a[2], cy = a[5] of A are read.
private func cvProjectPointsNoDist(_ obj: [(Float, Float, Float)], _ R: [Double], _ t: [Double],
                                   _ fx: Double, _ fy: Double, _ cx: Double, _ cy: Double) -> [(Float, Float)] {
    let k = [Double](repeating: 0, count: 14)
    let matTilt: [Double] = [1, 0, 0, 0, 1, 0, 0, 0, 1]
    var out = [(Float, Float)]()
    for p in obj {
        let X = Double(p.0), Y = Double(p.1), Z = Double(p.2)
        var x = (R[1] * Y).addingProduct(R[0], X).addingProduct(R[2], Z) + t[0]
        var y = (R[4] * Y).addingProduct(R[3], X).addingProduct(R[5], Z) + t[1]
        var z = (R[7] * Y).addingProduct(R[6], X).addingProduct(R[8], Z) + t[2]
        z = z != 0 ? 1.0 / z : 1
        x *= z; y *= z

        let r2 = (y * y).addingProduct(x, x)
        let r4 = r2 * r2
        let r6 = r4 * r2
        let a1 = 2 * x * y
        let a2 = r2.addingProduct(2 * x, x)
        let a3 = r2.addingProduct(2 * y, y)
        let cdist = (1.0).addingProduct(k[0], r2).addingProduct(k[1], r4).addingProduct(k[4], r6)
        let icdist2 = 1.0 / (1.0).addingProduct(k[5], r2).addingProduct(k[6], r4).addingProduct(k[7], r6)
        let xd0 = (k[2] * a1).addingProduct(x * cdist, icdist2).addingProduct(k[3], a2)
            .addingProduct(k[8], r2).addingProduct(k[9], r4)
        let yd0 = (k[2] * a3).addingProduct(y * cdist, icdist2).addingProduct(k[3], a1)
            .addingProduct(k[10], r2).addingProduct(k[11], r4)

        let vt = matxMul33v(matTilt, (xd0, yd0, 1))
        let invProj = vt.2 != 0 ? 1.0 / vt.2 : 1.0
        let xd = invProj * vt.0
        let yd = invProj * vt.1

        out.append((Float(cx.addingProduct(xd, fx)), Float(cy.addingProduct(yd, fy))))
    }
    return out
}

/// cvAvg of a 1x4 CV_32FC2 array: cv::mean, Sum_SIMD<float, double> (one iteration of two
/// float32x4 loads), then s * (1./4).
private func cvAvg4(_ p: [(Float, Float)]) -> (Double, Double) {
    let ar0 = 0.0 + (Double(p[0].0) + Double(p[2].0))
    let ar1 = 0.0 + (Double(p[0].1) + Double(p[2].1))
    let ar2 = 0.0 + (Double(p[1].0) + Double(p[3].0))
    let ar3 = 0.0 + (Double(p[1].1) + Double(p[3].1))
    var s0 = 0.0, s1 = 0.0
    s0 += ar0; s1 += ar1; s0 += ar2; s1 += ar3
    let scale = 1.0 / 4.0
    return (s0 * scale, s1 * scale)
}

// MARK: - icvGetRectangles

private struct CVRectD { var x, y, width, height: Double }

private func icvGetRectangles(_ A: [Double], _ dist: [Float]?, _ R: [Double], _ P: [Double],
                              _ width: Int, _ height: Int) -> (inner: CVRectD, outer: CVRectD) {
    let N = 9
    var pts = [(Double, Double)]()
    for y in 0..<N {
        for x in 0..<N {
            pts.append((Double(x) * Double(width - 1) / Double(N - 1), Double(y) * Double(height - 1) / Double(N - 1)))
        }
    }
    pts = cvUndistortPointsRP(pts, A, dist, R, P, 4)

    let FLT_MAX = Double(Float.greatestFiniteMagnitude)
    var iX0 = -FLT_MAX, iX1 = FLT_MAX, iY0 = -FLT_MAX, iY1 = FLT_MAX
    var oX0 = FLT_MAX, oX1 = -FLT_MAX, oY0 = FLT_MAX, oY1 = -FLT_MAX
    // MIN(a,b) = ((a) > (b) ? (b) : (a)), MAX(a,b) = ((a) < (b) ? (b) : (a))
    @inline(__always) func MIN(_ a: Double, _ b: Double) -> Double { a > b ? b : a }
    @inline(__always) func MAX(_ a: Double, _ b: Double) -> Double { a < b ? b : a }
    var k = 0
    for y in 0..<N {
        for x in 0..<N {
            let p = pts[k]; k += 1
            oX0 = MIN(oX0, p.0)
            oX1 = MAX(oX1, p.0)
            oY0 = MIN(oY0, p.1)
            oY1 = MAX(oY1, p.1)
            if x == 0 { iX0 = MAX(iX0, p.0) }
            if x == N - 1 { iX1 = MIN(iX1, p.0) }
            if y == 0 { iY0 = MAX(iY0, p.1) }
            if y == N - 1 { iY1 = MIN(iY1, p.1) }
        }
    }
    return (CVRectD(x: iX0, y: iY0, width: iX1 - iX0, height: iY1 - iY0),
            CVRectD(x: oX0, y: oY0, width: oX1 - oX0, height: oY1 - oY0))
}

// MARK: - cv::stereoRectify

/// The outputs of cv::stereoRectify (all CV_64F, row-major).
struct CVStereoRectifyResult {
    var R1: [Double]    // 3x3
    var R2: [Double]    // 3x3
    var P1: [Double]    // 3x4
    var P2: [Double]    // 3x4
    var Q: [Double]     // 4x4
}

/// cv::stereoRectify(K1, D1, K2, D2, imageSize, R, T, R1, R2, P1, P2, Q, flags, alpha, newImageSize)
/// with no roi pointers (cvStereoRectify). K1, K2: 3x3 double; D1, D2: float coefficients or nil
/// (an empty cv::Mat); R: 3x3 double (a 3x1 rotation vector is not ported); T: 3 doubles.
func cvStereoRectify(_ K1: [Double], _ D1: [Float]?, _ K2: [Double], _ D2: [Float]?,
                     _ imageWidth: Int, _ imageHeight: Int, _ matR: [Double], _ matT: [Double],
                     _ flags: Int, _ alphaIn: Double, _ newWidthIn: Int, _ newHeightIn: Int) -> CVStereoRectifyResult {
    var alpha = alphaIn
    let nx = Double(imageWidth), ny = Double(imageHeight)

    var om = cvRodriguesMatToVec(matR)                // get vector rotation
    for i in 0..<3 { om[i] = 0.0.addingProduct(om[i], -0.5) }   // cvConvertScale(&om, &om, -0.5)
    let r_r = cvRodriguesVecToMat(om)                 // rotate cameras to same orientation by averaging
    var t = cvGemm33x31(r_r, matT)

    let idx = abs(t[0]) > abs(t[1]) ? 0 : 1
    let c = t[idx], nt = cvNormL2(t)
    var uu = [0.0, 0.0, 0.0]
    uu[idx] = c > 0 ? 1 : -1
    precondition(nt > 0.0, "stereoRectify: nt > 0")

    // calculate global Z rotation
    var ww = cvCross(t, uu)
    let nw = cvNormL2(ww)
    if nw > 0.0 {
        let scale = acos(abs(c) / nt) / nw
        for i in 0..<3 { ww[i] = 0.0.addingProduct(ww[i], scale) }
    }
    let wR = cvRodriguesVecToMat(ww)

    // apply to both views
    let R1 = cvGemm33BT(wR, r_r)
    let Ri = cvGemm33(wR, r_r)
    let R2 = Ri
    t = cvGemm33x31(Ri, matT)

    // calculate projection/camera matrices
    var fc_new = Double.greatestFiniteMagnitude
    var cc_new: [(Double, Double)] = [(0, 0), (0, 0)]

    var newW = newWidthIn, newH = newHeightIn
    if newW * newH == 0 { newW = imageWidth; newH = imageHeight }
    let ratio_x = Double(newW) / Double(imageWidth) / 2
    let ratio_y = Double(newH) / Double(imageHeight) / 2
    let ratio = idx == 1 ? ratio_x : ratio_y
    let i2 = idx ^ 1
    fc_new = (K1[i2 * 3 + i2] + K2[i2 * 3 + i2]) * ratio

    for k in 0..<2 {
        let A = k == 0 ? K1 : K2
        let Dk = k == 0 ? D1 : D2
        var p32 = [(Float, Float)]()
        for i in 0..<4 {
            let j = i < 2 ? 0 : 1
            p32.append((Float(Double(i % 2) * (nx - 1)), Float(Double(j) * (ny - 1))))
        }
        let und = cvUndistortPointsRP(p32.map { (Double($0.0), Double($0.1)) }, A, Dk, nil, nil)
        let pts3 = und.map { (Float($0.0), Float($0.1), Float(1)) }   // cvConvertPointsHomogeneous
        let proj = cvProjectPointsNoDist(pts3, k == 0 ? R1 : R2, [0, 0, 0], fc_new, fc_new, 0.0, 0.0)
        let avg = cvAvg4(proj)
        cc_new[k].0 = (nx - 1) / 2 - avg.0
        cc_new[k].1 = (ny - 1) / 2 - avg.1
    }

    if (flags & CV_CALIB_ZERO_DISPARITY) != 0 {
        let mx = (cc_new[0].0 + cc_new[1].0) * 0.5
        cc_new[0].0 = mx; cc_new[1].0 = mx
        let my = (cc_new[0].1 + cc_new[1].1) * 0.5
        cc_new[0].1 = my; cc_new[1].1 = my
    } else if idx == 0 {
        let my = (cc_new[0].1 + cc_new[1].1) * 0.5
        cc_new[0].1 = my; cc_new[1].1 = my
    } else {
        let mx = (cc_new[0].0 + cc_new[1].0) * 0.5
        cc_new[0].0 = mx; cc_new[1].0 = mx
    }

    var pp = [Double](repeating: 0, count: 12)
    pp[0] = fc_new; pp[5] = fc_new
    pp[2] = cc_new[0].0
    pp[6] = cc_new[0].1
    pp[10] = 1
    var P1 = pp
    pp[2] = cc_new[1].0
    pp[6] = cc_new[1].1
    pp[idx * 4 + 3] = t[idx] * fc_new
    var P2 = pp

    alpha = min(alpha, 1.0)   // MIN(alpha, 1.)

    newW = newWidthIn; newH = newHeightIn
    if newW * newH == 0 { newW = imageWidth; newH = imageHeight }
    let cx1_0 = cc_new[0].0
    let cy1_0 = cc_new[0].1
    let cx2_0 = cc_new[1].0
    let cy2_0 = cc_new[1].1
    let cx1 = Double(newW) * cx1_0 / Double(imageWidth)
    let cy1 = Double(newH) * cy1_0 / Double(imageHeight)
    let cx2 = Double(newW) * cx2_0 / Double(imageWidth)
    let cy2 = Double(newH) * cy2_0 / Double(imageHeight)
    var s = 1.0

    if alpha >= 0 {
        let r1 = icvGetRectangles(K1, D1, R1, P1, imageWidth, imageHeight)
        let r2 = icvGetRectangles(K2, D2, R2, P2, imageWidth, imageHeight)
        let inner1 = r1.inner, outer1 = r1.outer, inner2 = r2.inner, outer2 = r2.outer
        @inline(__always) func smax(_ a: Double, _ b: Double) -> Double { a < b ? b : a }   // std::max
        @inline(__always) func smin(_ a: Double, _ b: Double) -> Double { b < a ? b : a }   // std::min
        let W1 = Double(newW - 1), H1 = Double(newH - 1)
        var s0 = smax(smax(smax(cx1 / (cx1_0 - inner1.x), cy1 / (cy1_0 - inner1.y)),
                           (W1 - cx1) / (inner1.x + inner1.width - cx1_0)),
                      (H1 - cy1) / (inner1.y + inner1.height - cy1_0))
        s0 = smax(smax(smax(smax(cx2 / (cx2_0 - inner2.x), cy2 / (cy2_0 - inner2.y)),
                            (W1 - cx2) / (inner2.x + inner2.width - cx2_0)),
                       (H1 - cy2) / (inner2.y + inner2.height - cy2_0)),
                  s0)
        var s1 = smin(smin(smin(cx1 / (cx1_0 - outer1.x), cy1 / (cy1_0 - outer1.y)),
                           (W1 - cx1) / (outer1.x + outer1.width - cx1_0)),
                      (H1 - cy1) / (outer1.y + outer1.height - cy1_0))
        s1 = smin(smin(smin(smin(cx2 / (cx2_0 - outer2.x), cy2 / (cy2_0 - outer2.y)),
                            (W1 - cx2) / (outer2.x + outer2.width - cx2_0)),
                       (H1 - cy2) / (outer2.y + outer2.height - cy2_0)),
                  s1)
        s = (s1 * alpha).addingProduct(s0, 1 - alpha)   // s0*(1 - alpha) + s1*alpha
    }

    fc_new *= s
    cc_new[0] = (cx1, cy1)
    cc_new[1] = (cx2, cy2)

    P1[0] = fc_new
    P1[5] = fc_new
    P1[2] = cx1
    P1[6] = cy1

    P2[0] = fc_new
    P2[5] = fc_new
    P2[2] = cx2
    P2[6] = cy2
    P2[idx * 4 + 3] = s * P2[idx * 4 + 3]

    let Q: [Double] = [1, 0, 0, -cc_new[0].0,
                       0, 1, 0, -cc_new[0].1,
                       0, 0, 0, fc_new,
                       0, 0, -1.0 / t[idx],
                       (idx == 0 ? cc_new[0].0 - cc_new[1].0 : cc_new[0].1 - cc_new[1].1) / t[idx]]
    return CVStereoRectifyResult(R1: R1, R2: R2, P1: P1, P2: P2, Q: Q)
}

// MARK: - cv::invert(DECOMP_LU) for 3x3 double (core/src/lapack.cpp)

/// Returns nil if the determinant is 0 (cv::invert then sets dst to zeros and returns 0).
private func cvInvert33(_ S: [Double]) -> [Double]? {
    @inline(__always) func Sd(_ y: Int, _ x: Int) -> Double { S[y * 3 + x] }
    // det3: m00*(m11*m22 - m12*m21) - m01*(m10*m22 - m12*m20) + m02*(m10*m21 - m11*m20)
    let c0 = (-(Sd(1, 2) * Sd(2, 1))).addingProduct(Sd(1, 1), Sd(2, 2))
    let c1 = (-(Sd(1, 2) * Sd(2, 0))).addingProduct(Sd(1, 0), Sd(2, 2))
    let c2 = (-(Sd(1, 1) * Sd(2, 0))).addingProduct(Sd(1, 0), Sd(2, 1))
    var d = (-(Sd(0, 1) * c1)).addingProduct(Sd(0, 0), c0).addingProduct(Sd(0, 2), c2)
    if d == 0 { return nil }
    d = 1.0 / d
    @inline(__always) func m(_ a: Double, _ b: Double, _ c: Double, _ e: Double) -> Double {
        (-(c * e)).addingProduct(a, b)   // a*b - c*e
    }
    var t = [Double](repeating: 0, count: 9)
    t[0] = m(Sd(1, 1), Sd(2, 2), Sd(1, 2), Sd(2, 1)) * d
    t[1] = m(Sd(0, 2), Sd(2, 1), Sd(0, 1), Sd(2, 2)) * d
    t[2] = m(Sd(0, 1), Sd(1, 2), Sd(0, 2), Sd(1, 1)) * d

    t[3] = m(Sd(1, 2), Sd(2, 0), Sd(1, 0), Sd(2, 2)) * d
    t[4] = m(Sd(0, 0), Sd(2, 2), Sd(0, 2), Sd(2, 0)) * d
    t[5] = m(Sd(0, 2), Sd(1, 0), Sd(0, 0), Sd(1, 2)) * d

    t[6] = m(Sd(1, 0), Sd(2, 1), Sd(1, 1), Sd(2, 0)) * d
    t[7] = m(Sd(0, 1), Sd(2, 0), Sd(0, 0), Sd(2, 1)) * d
    t[8] = m(Sd(0, 0), Sd(1, 1), Sd(0, 1), Sd(1, 0)) * d
    return t
}

// MARK: - cv::initUndistortRectifyMap, m1type = CV_32FC1

/// cv::initUndistortRectifyMap(A, distCoeffs, R, newCameraMatrix, size, CV_32F, map1, map2).
/// A: 3x3 double; dist: float coefficients (4, 5, 8, 12 or 14) or nil (14 zeros); R: 3x3 double or
/// nil (identity); newCameraMatrix: 3x3 (3x4 with newCols = 4: the first 3 columns) or nil
/// (getDefaultNewCameraMatrix(A, size, true)).
func cvInitUndistortRectifyMap(_ A: [Double], _ dist: [Float]?, _ matR: [Double]?, _ newCameraMatrix: [Double]?,
                               _ newCols: Int, _ width: Int, _ height: Int) -> (map1: CVFloatMap, map2: CVFloatMap) {
    var Ar = [Double](repeating: 0, count: 9)
    if let P = newCameraMatrix {
        for r in 0..<3 { for c in 0..<3 { Ar[r * 3 + c] = P[r * newCols + c] } }
    } else {
        Ar = A
        Ar[2] = Double(width - 1) * 0.5
        Ar[5] = Double(height - 1) * 0.5
    }
    let R = matR ?? [1, 0, 0, 0, 1, 0, 0, 0, 1]
    var k = [Double](repeating: 0, count: 14)
    var ncoef = 14
    if let d = dist {
        precondition([4, 5, 8, 12, 14].contains(d.count), "initUndistortRectifyMap: 4, 5, 8, 12 or 14 coefficients")
        for i in 0..<d.count { k[i] = Double(d[i]) }
        ncoef = d.count
    }
    // (Ar*R).inv(DECOMP_LU): for a singular matrix cv::invert sets the result to zeros
    // (dst = Scalar(0)) and the maps become NaN, as in the C++ (e.g. a yaml with fy = 0).
    let ir = cvInvert33(cvGemm33(Ar, R)) ?? [Double](repeating: 0, count: 9)

    let u0 = A[2], v0 = A[5]
    let fx = A[0], fy = A[4]
    let k1 = k[0], k2 = k[1], p1 = k[2], p2 = k[3]
    let k3 = ncoef >= 5 ? k[4] : 0.0
    let k4 = ncoef >= 8 ? k[5] : 0.0
    let k5 = ncoef >= 8 ? k[6] : 0.0
    let k6 = ncoef >= 8 ? k[7] : 0.0
    let s1 = ncoef >= 12 ? k[8] : 0.0
    let s2 = ncoef >= 12 ? k[9] : 0.0
    let s3 = ncoef >= 12 ? k[10] : 0.0
    let s4 = ncoef >= 12 ? k[11] : 0.0
    let tauX = ncoef >= 14 ? k[12] : 0.0
    let tauY = ncoef >= 14 ? k[13] : 0.0
    let matTilt = cvComputeTiltProjectionMatrix(tauX, tauY).matTilt

    // constructor: s_x[i] = ir[0]*i, s_y[i] = ir[3]*i, s_w[i] = ir[6]*i, i < 2*vlanes = 4
    var s_x = [Double](repeating: 0, count: 4), s_y = s_x, s_w = s_x
    for i in 0..<4 {
        s_x[i] = ir[0] * Double(i)
        s_y[i] = ir[3] * Double(i)
        s_w[i] = ir[6] * Double(i)
    }

    var m1 = [Float](repeating: 0, count: width * height)
    var m2 = [Float](repeating: 0, count: width * height)
    for i in 0..<height {
        var _x = ir[2].addingProduct(Double(i), ir[1])
        var _y = ir[5].addingProduct(Double(i), ir[4])
        var _w = ir[8].addingProduct(Double(i), ir[7])
        var j = 0
        // NEON: two float64x2 vectors (4 pixels) per step
        while j <= width - 4 {
            for l in 0..<4 {
                let mw = 1.0 / (_w + s_w[l])
                var x = (_x + s_x[l]) * mw
                var y = (_y + s_y[l]) * mw
                var xd = x * x
                var yd = y * y
                let r2 = xd + yd
                // v_muladd(v_muladd(v_muladd(k3, r2, k2), r2, k1), r2, 1) / the same with k6 k5 k4
                var m0 = k2.addingProduct(k3, r2)
                m0 = k1.addingProduct(m0, r2)
                m0 = (1.0).addingProduct(m0, r2)
                var den = k5.addingProduct(k6, r2)
                den = k4.addingProduct(den, r2)
                den = (1.0).addingProduct(den, r2)
                m0 = m0 / den
                xd = r2.addingProduct(2.0, xd)
                yd = r2.addingProduct(2.0, yd)
                let m2v = (x * y) * 2.0
                x = x * m0; y = y * m0
                xd = x.addingProduct(xd, p2)
                yd = y.addingProduct(yd, p1)
                xd = xd.addingProduct(p1, m2v)
                yd = yd.addingProduct(p2, m2v)
                let r4 = r2 * r2
                xd = xd.addingProduct(s2, r4).addingProduct(s1, r2)
                yd = yd.addingProduct(s4, r4).addingProduct(s3, r2)
                let tx = matTilt[2].addingProduct(matTilt[1], yd).addingProduct(matTilt[0], xd)
                let ty = matTilt[5].addingProduct(matTilt[4], yd).addingProduct(matTilt[3], xd)
                var tw = matTilt[8].addingProduct(matTilt[7], yd).addingProduct(matTilt[6], xd)
                let inv = 1.0 / tw
                tw = tw == 0 ? 1.0 : inv
                let u = u0.addingProduct(fx * tw, tx)
                let v = v0.addingProduct(fy * tw, ty)
                m1[i * width + j + l] = Float(u)
                m2[i * width + j + l] = Float(v)
            }
            j += 4
            _x = _x.addingProduct(4.0, ir[0])
            _y = _y.addingProduct(4.0, ir[3])
            _w = _w.addingProduct(4.0, ir[6])
        }
        // scalar tail
        while j < width {
            let w = 1.0 / _w, x = _x * w, y = _y * w
            let x2 = x * x, y2 = y * y
            let r2 = x2 + y2, _2xy = 2 * x * y
            let kr = (1.0).addingProduct(k1.addingProduct(k2.addingProduct(k3, r2), r2), r2)
                / (1.0).addingProduct(k4.addingProduct(k5.addingProduct(k6, r2), r2), r2)
            let xd = (p1 * _2xy).addingProduct(x, kr).addingProduct(p2, r2.addingProduct(2, x2))
                .addingProduct(s1, r2).addingProduct(s2 * r2, r2)
            let yd = (p1 * r2.addingProduct(2, y2)).addingProduct(y, kr).addingProduct(p2, _2xy)
                .addingProduct(s3, r2).addingProduct(s4 * r2, r2)
            let vt = matxMul33v(matTilt, (xd, yd, 1))
            let invProj = vt.2 != 0 ? 1.0 / vt.2 : 1.0
            let u = u0.addingProduct(fx * invProj, vt.0)
            let v = v0.addingProduct(fy * invProj, vt.1)
            m1[i * width + j] = Float(u)
            m2[i * width + j] = Float(v)
            j += 1
            _x += ir[0]; _y += ir[3]; _w += ir[6]
        }
    }
    return (CVFloatMap(width: width, height: height, data: m1), CVFloatMap(width: width, height: height, data: m2))
}

// MARK: - cv::remap, INTER_LINEAR, 8UC1, CV_32FC1 maps, BORDER_CONSTANT 0 (imgproc/src/imgwarp.cpp)

private let INTER_BITS = 5
private let INTER_TAB_SIZE = 1 << 5
private let INTER_REMAP_COEF_BITS = 15
private let INTER_REMAP_COEF_SCALE = 1 << 15

/// BilinearTab_i of initInterTab2D(INTER_LINEAR, true): 32 x 32 entries of 2 x 2 weights scaled by 2^15.
private let cvBilinearTabI: [Int32] = {
    var tab1 = [Float](repeating: 0, count: 2 * INTER_TAB_SIZE)
    let scale: Float = 1.0 / Float(INTER_TAB_SIZE)
    for i in 0..<INTER_TAB_SIZE {
        let x = Float(i) * scale
        tab1[i * 2] = 1.0 - x
        tab1[i * 2 + 1] = x
    }
    var itab = [Int32](repeating: 0, count: INTER_TAB_SIZE * INTER_TAB_SIZE * 4)
    let ksize = 2
    for i in 0..<INTER_TAB_SIZE {
        for j in 0..<INTER_TAB_SIZE {
            let base = (i * INTER_TAB_SIZE + j) * 4
            var isum = 0
            for k1 in 0..<ksize {
                let vy = tab1[i * ksize + k1]
                for k2 in 0..<ksize {
                    let v = vy * tab1[j * ksize + k2]
                    // saturate_cast<short>(float): cvRound, then clamped
                    let r = max(-32768, min(32767, cvRoundToInt(v * Float(INTER_REMAP_COEF_SCALE))))
                    itab[base + k1 * ksize + k2] = Int32(r)
                    isum += r
                }
            }
            if isum != INTER_REMAP_COEF_SCALE {
                let diff = isum - INTER_REMAP_COEF_SCALE
                let ksize2 = ksize / 2
                var Mk1 = ksize2, Mk2 = ksize2, mk1 = ksize2, mk2 = ksize2
                for k1 in ksize2..<(ksize2 + 2) {
                    for k2 in ksize2..<(ksize2 + 2) {
                        if itab[base + k1 * ksize + k2] < itab[base + mk1 * ksize + mk2] {
                            mk1 = k1; mk2 = k2
                        } else if itab[base + k1 * ksize + k2] > itab[base + Mk1 * ksize + Mk2] {
                            Mk1 = k1; Mk2 = k2
                        }
                    }
                }
                // note: k1, k2 run over ksize2 ..< ksize2+2 as in the C++ (for ksize 2: 1, 2)
                if diff < 0 {
                    itab[base + Mk1 * ksize + Mk2] = Int32(Int16(truncatingIfNeeded: Int(itab[base + Mk1 * ksize + Mk2]) - diff))
                } else {
                    itab[base + mk1 * ksize + mk2] = Int32(Int16(truncatingIfNeeded: Int(itab[base + mk1 * ksize + mk2]) - diff))
                }
            }
        }
    }
    return itab
}()

/// saturate_cast<short>(int)
@inline(__always) private func satShort(_ v: Int) -> Int { max(-32768, min(32767, v)) }

/// fcvtns (v_round of a float32x4): round half to even, saturated to Int32, NaN -> 0.
@inline(__always) private func neonRoundF32(_ x: Float) -> Int {
    if x.isNaN { return 0 }
    let r = x.rounded(.toNearestOrEven)
    if r >= 2147483648.0 { return Int(Int32.max) }
    if r < -2147483648.0 { return Int(Int32.min) }
    return Int(r)
}

/// cv::remap(src, dst, map1, map2, INTER_LINEAR) for an 8UC1 image and CV_32FC1 maps, border
/// BORDER_CONSTANT with value 0. The destination has the size of the maps.
func cvRemapLinear8u(_ src: OrbGrayImage, _ map1: CVFloatMap, _ map2: CVFloatMap) -> OrbGrayImage {
    precondition(map1.width == map2.width && map1.height == map2.height, "remap: map sizes differ")
    precondition(src.width > 0 && src.height > 0, "remap: empty source")
    let dw = map1.width, dh = map1.height
    let sw = src.width, sh = src.height
    precondition(dw < 32767 && dh < 32767 && sw < 32767 && sh < 32767, "remap: size limit SHRT_MAX")
    var dst = [UInt8](repeating: 0, count: dw * dh)
    if dw == 0 || dh == 0 { return OrbGrayImage(width: dw, height: dh, pixels: dst) }
    let wtab = cvBilinearTabI
    let width1 = UInt32(max(sw - 1, 0)), height1 = UInt32(max(sh - 1, 0))
    let cval: Int = 0

    // RemapInvoker's block layout (only the column layout matters: it decides which pixels the
    // float32x4 conversion handles and which the scalar cvRound; both agree unless |map*32| >= 2^31).
    let buf_size = 1 << 14
    var brows0 = min(128, dh)
    let bcols0 = min(buf_size / brows0, dw)
    brows0 = min(buf_size / bcols0, dh)
    _ = brows0

    src.pixels.withUnsafeBufferPointer { S0 in
        map1.data.withUnsafeBufferPointer { mx in
            map2.data.withUnsafeBufferPointer { my in
                var x = 0
                while x < dw {
                    let bcols = min(bcols0, dw - x)
                    let simdEnd = bcols - bcols % 8   // x1 <= bcols - 8 in steps of 8
                    for dy in 0..<dh {
                        for x1 in 0..<bcols {
                            let dx = x + x1
                            let fx = mx[dy * dw + dx], fy = my[dy * dw + dx]
                            let sxr: Int, syr: Int
                            if x1 < simdEnd {
                                sxr = neonRoundF32(Float(INTER_TAB_SIZE) * fx)
                                syr = neonRoundF32(Float(INTER_TAB_SIZE) * fy)
                            } else {
                                sxr = cvRoundToInt(fx * Float(INTER_TAB_SIZE))
                                syr = cvRoundToInt(fy * Float(INTER_TAB_SIZE))
                            }
                            let a = (syr & (INTER_TAB_SIZE - 1)) * INTER_TAB_SIZE + (sxr & (INTER_TAB_SIZE - 1))
                            let sx = satShort(sxr >> INTER_BITS)
                            let sy = satShort(syr >> INTER_BITS)
                            let w = a * 4
                            let D: Int
                            let inlier = UInt32(truncatingIfNeeded: sx) < width1 && UInt32(truncatingIfNeeded: sy) < height1
                            if inlier {
                                let p = sy * sw + sx
                                let v = Int(S0[p]) * Int(wtab[w]) + Int(S0[p + 1]) * Int(wtab[w + 1])
                                    + Int(S0[p + sw]) * Int(wtab[w + 2]) + Int(S0[p + sw + 1]) * Int(wtab[w + 3])
                                D = (v + (1 << (INTER_REMAP_COEF_BITS - 1))) >> INTER_REMAP_COEF_BITS
                            } else if sx >= sw || sx + 1 < 0 || sy >= sh || sy + 1 < 0 {
                                D = cval
                            } else {
                                // borderInterpolate(p, len, BORDER_CONSTANT): p inside, else -1
                                let sx0 = (sx >= 0 && sx < sw) ? sx : -1
                                let sx1 = (sx + 1 >= 0 && sx + 1 < sw) ? sx + 1 : -1
                                let sy0 = (sy >= 0 && sy < sh) ? sy : -1
                                let sy1 = (sy + 1 >= 0 && sy + 1 < sh) ? sy + 1 : -1
                                let v0 = sx0 >= 0 && sy0 >= 0 ? Int(S0[sy0 * sw + sx0]) : cval
                                let v1 = sx1 >= 0 && sy0 >= 0 ? Int(S0[sy0 * sw + sx1]) : cval
                                let v2 = sx0 >= 0 && sy1 >= 0 ? Int(S0[sy1 * sw + sx0]) : cval
                                let v3 = sx1 >= 0 && sy1 >= 0 ? Int(S0[sy1 * sw + sx1]) : cval
                                let v = v0 * Int(wtab[w]) + v1 * Int(wtab[w + 1]) + v2 * Int(wtab[w + 2]) + v3 * Int(wtab[w + 3])
                                D = (v + (1 << (INTER_REMAP_COEF_BITS - 1))) >> INTER_REMAP_COEF_BITS
                            }
                            dst[dy * dw + dx] = UInt8(max(0, min(255, D)))   // saturate_cast<uchar>
                        }
                    }
                    x += bcols0
                }
            }
        }
    }
    return OrbGrayImage(width: dw, height: dh, pixels: dst)
}
