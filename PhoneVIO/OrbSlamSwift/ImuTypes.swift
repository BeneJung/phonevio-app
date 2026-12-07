//
//  ImuTypes.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's IMU types (src/ImuTypes.cc, include/ImuTypes.h, commit 4452a3c):
//  IMU::Point, Bias, Calib (Set), IntegratedRotation, Preintegrated (constructors, CopyFrom,
//  Initialize, Reintegrate, IntegrateNewMeasurement, MergePrevious, SetNewBias, GetDeltaBias,
//  GetDelta/Updated/Original Rotation/Velocity/Position, GetOriginalBias, GetUpdatedBias) and the
//  free functions RightJacobianSO3, InverseRightJacobianSO3, NormalizeRotation (float versions).
//  Changes: namespace IMU becomes the enum IMU. Point / Bias / Calib are value types (the C++
//  copies them by value); Preintegrated is a class because ORB-SLAM3 shares it by pointer between
//  frames, keyframes and edges (`Preintegrated(Preintegrated*)` becomes copy()). The mutex goes
//  (sequential port). Eigen::DiagonalMatrix<float,6> is stored as its 6 diagonal values.
//  The 15x15 float matrices C and Info are MatrixXf (DenseMatrix.swift). Serialization is left out.
//  Evaluation order: the arithmetic follows how Eigen 3.4 evaluates each expression, so that the
//  floats come out bit for bit as in the C++ (arm64, clang -O3):
//  - products with a dimension below 8 (3x3 * 3x3, 3x3 * 3x1) are coefficient based: rows 0 and 1
//    of a product A * B accumulate as 2-float packets with fused multiply-adds, row 2 is the
//    scalar sum p0 + (p1 + p2) (see imuDot3); A^T * B is the sequential sum (p0 + p1) + p2;
//  - scalar expressions of the C++ source (x*x+y*y+z*z) are contracted by clang into fused
//    multiply-adds (-ffp-contract=on), and so are the rotation updates inside Eigen's JacobiSVD
//    (which, as Eigen's apply_rotation_in_the_plane, skip the identity rotation c == 1, s == 0);
//  - the 9x9 * 9x9 and 9x6 * 6x9 products of the covariance update go through Eigen's GEMM
//    (gebp kernel): packet rows accumulate over k with fused multiply-adds, the remainder row
//    uses four accumulators over k (see imuGemm); in the in-place assignment of the covariance
//    the kernel runs on the transposed problem (see imuGemmTransposed);
//  - NormalizeRotation is Eigen's JacobiSVD<Matrix3f> (two-sided Jacobi, ported below as
//    imuJacobiSVD3f) followed by U * V^T, instead of a LAPACK SVD, because the preintegration is
//    checked bit for bit.
//  Sophus::SO3f::hat is written out here (it only places the entries).
//  Checked bit for bit against the compiled C++ (scripts/oss_check/camera-imu) with the real IMU of
//  eight recordings: every member of Preintegrated (C and Info included) after
//  IntegrateNewMeasurement, SetNewBias, Reintegrate, MergePrevious, CopyFrom, all getters, and the
//  free functions.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Eigen (JacobiSVD<Matrix3f> in imuJacobiSVD3f): MPL 2.0, Copyright (C) 2009-2010 Benoit Jacob,
//  Gael Guennebaud and others.
//  Sophus (SO3::hat in imuHat): MIT licence, Copyright (c) 2011-2017 Hauke Strasdat, 2012-2017
//  Steven Lovegrove.
//

import Foundation
import simd


// MARK: - Eigen evaluation order helpers (private)

/// Sophus::SO3f::hat(v): the skew-symmetric matrix [0 -z y; z 0 -x; -y x 0].
@inline(__always) private func imuHat(_ v: Vector3f) -> Matrix3f {
    var W = Matrix3f()
    W[r: 0, c: 0] = 0;    W[r: 0, c: 1] = -v.z; W[r: 0, c: 2] = v.y
    W[r: 1, c: 0] = v.z;  W[r: 1, c: 1] = 0;    W[r: 1, c: 2] = -v.x
    W[r: 2, c: 0] = -v.y; W[r: 2, c: 1] = v.x;  W[r: 2, c: 2] = 0
    return W
}

/// `x*x+y*y+z*z` as clang compiles the C++ statement (-ffp-contract=on): the multiplications that
/// feed an addition are fused, fma(z, z, fma(x, x, y*y)).
@inline(__always) private func imuSumSq(_ x: Float, _ y: Float, _ z: Float) -> Float {
    return (y * y).addingProduct(x, x).addingProduct(z, z)
}

/// One coefficient of a 3x3 * 3x3 (or 3x3 * 3x1) product as Eigen 3.4 evaluates it on arm64.
/// The lazy product evaluates rows 0 and 1 as 2-float packets, which accumulate with fused
/// multiply-adds in the order k = 0, 1, 2 (etor_product_packet_impl, pmadd), and row 2 as a
/// scalar through coeff() = (lhs.row(2).transpose().cwiseProduct(rhs.col(c))).sum(), whose
/// unrolled redux adds p0 + (p1 + p2) without FMA.
@inline(__always) private func imuDot3(_ r: Int, _ a0: Float, _ a1: Float, _ a2: Float,
                                       _ b0: Float, _ b1: Float, _ b2: Float) -> Float {
    if r < 2 {
        return (a0 * b0).addingProduct(a1, b1).addingProduct(a2, b2)
    }
    let p0 = a0 * b0
    let p1 = a1 * b1
    let p2 = a2 * b2
    return p0 + (p1 + p2)
}

/// Eigen's product A * B of two 3x3 float matrices (see imuDot3).
private func imuMul3(_ A: Matrix3f, _ B: Matrix3f) -> Matrix3f {
    var C = Matrix3f()
    for c in 0..<3 {
        for r in 0..<3 {
            C[r: r, c: c] = imuDot3(r, A[r: r, c: 0], A[r: r, c: 1], A[r: r, c: 2],
                                    B[r: 0, c: c], B[r: 1, c: c], B[r: 2, c: c])
        }
    }
    return C
}

/// Eigen's product A^T * B (a transposed left operand is row-major: no packets, each coefficient
/// is the linear redux (p0 + p1) + p2 without FMA).
private func imuMul3TN(_ A: Matrix3f, _ B: Matrix3f) -> Matrix3f {
    var C = Matrix3f()
    for c in 0..<3 {
        for r in 0..<3 {
            // (A^T)(r,k) = A(k,r)
            let p0 = A[r: 0, c: r] * B[r: 0, c: c]
            let p1 = A[r: 1, c: r] * B[r: 1, c: c]
            let p2 = A[r: 2, c: r] * B[r: 2, c: c]
            C[r: r, c: c] = (p0 + p1) + p2
        }
    }
    return C
}

/// Eigen's product A * v (3x3 * 3x1, see imuDot3).
private func imuMulV3(_ A: Matrix3f, _ v: Vector3f) -> Vector3f {
    var o = Vector3f(repeating: 0)
    for r in 0..<3 {
        o[r] = imuDot3(r, A[r: r, c: 0], A[r: r, c: 1], A[r: r, c: 2], v[0], v[1], v[2])
    }
    return o
}

/// s * M and M * s, element by element.
private func imuScale(_ M: Matrix3f, _ s: Float) -> Matrix3f {
    return Matrix3f(M[0] * s, M[1] * s, M[2] * s)
}
/// M / s, element by element (true division).
private func imuDiv(_ M: Matrix3f, _ s: Float) -> Matrix3f {
    return Matrix3f(M[0] / s, M[1] / s, M[2] / s)
}
private func imuNeg(_ M: Matrix3f) -> Matrix3f {
    return Matrix3f(-M[0], -M[1], -M[2])
}
private func imuAdd(_ A: Matrix3f, _ B: Matrix3f) -> Matrix3f {
    return Matrix3f(A[0] + B[0], A[1] + B[1], A[2] + B[2])
}
private func imuSub(_ A: Matrix3f, _ B: Matrix3f) -> Matrix3f {
    return Matrix3f(A[0] - B[0], A[1] - B[1], A[2] - B[2])
}

/// Eigen's GEMM for float matrices (gebp kernel, NEON packets of 4, mr = 12, nr = 4), result
/// A (m x depth) * B (depth x n), column-major arrays, as the kernel accumulates it:
/// - rows handled as packets (blocks of 3*4, 2*4 and 1*4 rows), in any column: a fused
///   multiply-add chain over k = 0, 1, ...;
/// - the remaining rows, one by one, in the columns of the groups of 4 (n / 4 * 4): the four
///   columns form a packet and the row's values are broadcast; k is processed in blocks of four
///   with four accumulators C0..C3 (k mod 4), then C0 = (C0 + C1) + (C2 + C3), then the last k
///   continue in C0; all with fused multiply-adds;
/// - the remaining rows in the remaining columns: a plain multiply and add chain (no FMA).
private func imuGemm(_ A: [Float], _ m: Int, _ depth: Int, _ B: [Float], _ n: Int) -> [Float] {
    let peeled_mc3 = (m / 12) * 12
    let peeled_mc2 = peeled_mc3 + ((m - peeled_mc3) / 8) * 8
    let peeled_mc1 = peeled_mc2 + ((m - peeled_mc2) / 4) * 4
    let packet_cols4 = (n / 4) * 4
    let endk4 = (depth / 4) * 4
    var R = [Float](repeating: 0, count: m * n)
    for c in 0..<n {
        for r in 0..<m {
            var acc: Float = 0
            if r < peeled_mc1 {
                for k in 0..<depth { acc = acc.addingProduct(A[k * m + r], B[c * depth + k]) }
            } else if c < packet_cols4 {
                var C0: Float = 0, C1: Float = 0, C2: Float = 0, C3: Float = 0
                var k = 0
                while k < endk4 {
                    C0 = C0.addingProduct(A[k * m + r], B[c * depth + k])
                    C1 = C1.addingProduct(A[(k + 1) * m + r], B[c * depth + k + 1])
                    C2 = C2.addingProduct(A[(k + 2) * m + r], B[c * depth + k + 2])
                    C3 = C3.addingProduct(A[(k + 3) * m + r], B[c * depth + k + 3])
                    k += 4
                }
                C0 = (C0 + C1) + (C2 + C3)
                while k < depth {
                    C0 = C0.addingProduct(A[k * m + r], B[c * depth + k])
                    k += 1
                }
                acc = C0
            } else {
                for k in 0..<depth { acc = acc + A[k * m + r] * B[c * depth + k] }
            }
            // res = alpha * acc + dst, with alpha = 1 and dst = 0
            R[c * m + r] = acc * 1 + 0
        }
    }
    return R
}

/// The products of the in-place assignment `C.block<9,9>(0,0) = A * C.block<9,9>(0,0) * A.transpose()
/// + B*Nga*B.transpose()` are evaluated by Eigen with the kernel on the transposed problem
/// ((X * Y)^T = Y^T * X^T): the remainder row and column swap their roles (found by comparing
/// with the C++, see the header). Result X * Y, column-major.
private func imuGemmTransposed(_ A: [Float], _ m: Int, _ depth: Int, _ B: [Float], _ n: Int) -> [Float] {
    var At = [Float](repeating: 0, count: depth * m)
    for c in 0..<depth { for r in 0..<m { At[r * depth + c] = A[c * m + r] } }
    var Bt = [Float](repeating: 0, count: n * depth)
    for c in 0..<n { for r in 0..<depth { Bt[r * n + c] = B[c * depth + r] } }
    let Rt = imuGemm(Bt, n, depth, At, m)
    var R = [Float](repeating: 0, count: m * n)
    for c in 0..<n { for r in 0..<m { R[c * m + r] = Rt[r * n + c] } }
    return R
}

// MARK: - Eigen::JacobiSVD<Matrix3f> (private port)

/// Eigen::JacobiRotation<float>
private struct ImuJacobiRotation {
    var c: Float
    var s: Float
    /// transpose()
    func transpose() -> ImuJacobiRotation { ImuJacobiRotation(c: c, s: -s) }
    /// operator*
    func mul(_ other: ImuJacobiRotation) -> ImuJacobiRotation {
        // m_c * other.m_c - m_s * other.m_s and m_c * other.m_s + m_s * other.m_c, contracted
        // by clang to fma(a, b, -(c * d)) and fma(a, b, c * d)
        return ImuJacobiRotation(c: (-(s * other.s)).addingProduct(c, other.c),
                                 s: (s * other.c).addingProduct(c, other.s))
    }
    /// makeJacobi(x, y, z)
    static func makeJacobi(_ x: Float, _ y: Float, _ z: Float) -> ImuJacobiRotation {
        let deno = 2 * abs(y)
        if deno < Float.leastNormalMagnitude {
            return ImuJacobiRotation(c: 1, s: 0)
        }
        let tau = (x - z) / deno
        let w = (tau * tau + 1).squareRoot()
        var t: Float
        if tau > 0 {
            t = 1 / (tau + w)
        } else {
            t = 1 / (tau - w)
        }
        let sign_t: Float = t > 0 ? 1 : -1
        let n = 1 / (t * t + 1).squareRoot()
        let s = -sign_t * (y / abs(y)) * abs(t) * n
        return ImuJacobiRotation(c: n, s: s)
    }
}

/// apply_rotation_in_the_plane on two entries (scalar path): x' = c x + s y, y' = -s x + c y.
/// `j` is the rotation apply_rotation_in_the_plane receives (for applyOnTheRight(p, q, r) that is
/// r.transpose()). Eigen returns early for the identity rotation (`if (c==1 && s==0) return;`,
/// Jacobi.h); c and s are the same for every entry of the row / column pair, so skipping here is
/// that early return. Without it fma(1, x, 0*y) would turn x = -0 into +0, and a finite x into NaN
/// when y is inf / NaN.
@inline(__always) private func imuRotate(_ x: inout Float, _ y: inout Float, _ j: ImuJacobiRotation) {
    if j.c == 1 && j.s == 0 { return }
    let xi = x
    let yi = y
    // *x = c*xi + s*yi; *y = -s*xi + c*yi; contracted to fma(c, xi, s*yi) and fma(-s, xi, c*yi)
    x = (j.s * yi).addingProduct(j.c, xi)
    y = (j.c * yi).addingProduct(-j.s, xi)
}

/// internal::real_2x2_jacobi_svd for the 2x2 block (p, q) of W (3x3, element (r, c) is W[r][c]).
private func imuReal2x2JacobiSVD(_ W: [[Float]], _ p: Int, _ q: Int) -> (left: ImuJacobiRotation, right: ImuJacobiRotation) {
    var m = [[W[p][p], W[p][q]], [W[q][p], W[q][q]]]
    var rot1 = ImuJacobiRotation(c: 1, s: 0)
    let t = m[0][0] + m[1][1]
    let d = m[1][0] - m[0][1]
    if abs(d) < Float.leastNormalMagnitude {
        rot1.s = 0
        rot1.c = 1
    } else {
        // If d!=0, then t/d cannot overflow because the magnitude of the entries forming d are
        // not too small compared to the ones forming t.
        let u = t / d
        let tmp = (1 + u * u).squareRoot()
        rot1.s = 1 / tmp
        rot1.c = u / tmp
    }
    // m.applyOnTheLeft(0, 1, rot1)
    for i in 0..<2 {
        var x = m[0][i], y = m[1][i]
        imuRotate(&x, &y, rot1)
        m[0][i] = x; m[1][i] = y
    }
    let j_right = ImuJacobiRotation.makeJacobi(m[0][0], m[0][1], m[1][1])
    let j_left = rot1.mul(j_right.transpose())
    return (j_left, j_right)
}

/// Eigen::JacobiSVD<Eigen::Matrix3f>(R, ComputeFullU | ComputeFullV): returns U and V (3x3,
/// Eigen's matrixU() and matrixV()), after the singular values have been sorted in descending
/// order as Eigen does (the column order matters for the rounding of U * V^T).
private func imuJacobiSVD3f(_ R: Matrix3f) -> (U: Matrix3f, V: Matrix3f) {
    let precision: Float = 2 * Float.ulpOfOne
    let considerAsZero = Float.leastNormalMagnitude

    var scale: Float = 0
    for r in 0..<3 { for c in 0..<3 {
        let a = abs(R[r: r, c: c])
        if a.isNaN { scale = a } else if !scale.isNaN && a > scale { scale = a }
    } }
    if !scale.isFinite {
        // m_info = InvalidInput: Eigen leaves U and V uninitialised.
        return (Matrix3f.identity, Matrix3f.identity)
    }
    if scale == 0 { scale = 1 }

    var W = [[Float]](repeating: [Float](repeating: 0, count: 3), count: 3)
    for r in 0..<3 { for c in 0..<3 { W[r][c] = R[r: r, c: c] / scale } }
    var U = Matrix3f.identity
    var V = Matrix3f.identity

    var maxDiagEntry = abs(W[0][0])
    if abs(W[1][1]) > maxDiagEntry { maxDiagEntry = abs(W[1][1]) }
    if abs(W[2][2]) > maxDiagEntry { maxDiagEntry = abs(W[2][2]) }

    var finished = false
    while !finished {
        finished = true
        for p in 1..<3 {
            for q in 0..<p {
                let threshold = max(considerAsZero, precision * maxDiagEntry)
                if abs(W[p][q]) > threshold || abs(W[q][p]) > threshold {
                    finished = false
                    let (j_left, j_right) = imuReal2x2JacobiSVD(W, p, q)

                    // m_workMatrix.applyOnTheLeft(p, q, j_left): rows p and q
                    for i in 0..<3 {
                        var x = W[p][i], y = W[q][i]
                        imuRotate(&x, &y, j_left)
                        W[p][i] = x; W[q][i] = y
                    }
                    // m_matrixU.applyOnTheRight(p, q, j_left.transpose()): columns p and q, with
                    // the rotation (j_left.transpose()).transpose() = j_left
                    for i in 0..<3 {
                        var x = U[q: p][i], y = U[q: q][i]
                        imuRotate(&x, &y, j_left)
                        U[q: p][i] = x; U[q: q][i] = y
                    }
                    // m_workMatrix.applyOnTheRight(p, q, j_right): columns p and q with
                    // j_right.transpose()
                    let jr = j_right.transpose()
                    for i in 0..<3 {
                        var x = W[i][p], y = W[i][q]
                        imuRotate(&x, &y, jr)
                        W[i][p] = x; W[i][q] = y
                    }
                    for i in 0..<3 {
                        var x = V[q: p][i], y = V[q: q][i]
                        imuRotate(&x, &y, jr)
                        V[q: p][i] = x; V[q: q][i] = y
                    }

                    // keep track of the largest diagonal coefficient
                    maxDiagEntry = max(maxDiagEntry, max(abs(W[p][p]), abs(W[q][q])))
                }
            }
        }
    }

    // step 3: make the singular values positive (flip the columns of U)
    var sv = [Float](repeating: 0, count: 3)
    for i in 0..<3 {
        let a = W[i][i]
        sv[i] = abs(a)
        if a < 0 { U[i] = -U[i] }
    }
    for i in 0..<3 { sv[i] = sv[i] * scale }

    // step 4: sort the singular values in descending order
    for i in 0..<3 {
        var pos = 0
        var maxRemaining = sv[i]
        for k in 1..<(3 - i) where sv[i + k] > maxRemaining {
            maxRemaining = sv[i + k]
            pos = k
        }
        if maxRemaining == 0 { break }
        if pos != 0 {
            pos += i
            sv.swapAt(i, pos)
            let tu = U[pos]; U[pos] = U[i]; U[i] = tu
            let tv = V[pos]; V[pos] = V[i]; V[i] = tv
        }
    }
    return (U, V)
}

private extension simd_float3x3 {
    /// Column access with a label that cannot be confused with simd's subscript.
    subscript(q col: Int) -> Vector3f {
        get { self[col] }
        set { self[col] = newValue }
    }
}

// MARK: - namespace IMU

/// namespace IMU
enum IMU {
    /// IMU::GRAVITY_VALUE
    static let GRAVITY_VALUE: Float = 9.81

    /// const float eps = 1e-4 (ImuTypes.cc)
    static let eps: Float = 1e-4

    /// IMU::Point: one measurement (acceleration, angular velocity, time).
    struct Point {
        var a: Vector3f
        var w: Vector3f
        var t: Double

        /// Point(acc_x, acc_y, acc_z, ang_vel_x, ang_vel_y, ang_vel_z, timestamp)
        init(_ acc_x: Float, _ acc_y: Float, _ acc_z: Float, _ ang_vel_x: Float, _ ang_vel_y: Float,
             _ ang_vel_z: Float, _ timestamp: Double) {
            a = Vector3f(acc_x, acc_y, acc_z)
            w = Vector3f(ang_vel_x, ang_vel_y, ang_vel_z)
            t = timestamp
        }
    }

    /// IMU::Bias
    struct Bias: Equatable {
        var bax: Float = 0, bay: Float = 0, baz: Float = 0
        var bwx: Float = 0, bwy: Float = 0, bwz: Float = 0

        init() {}
        init(_ b_acc_x: Float, _ b_acc_y: Float, _ b_acc_z: Float, _ b_ang_vel_x: Float, _ b_ang_vel_y: Float,
             _ b_ang_vel_z: Float) {
            bax = b_acc_x; bay = b_acc_y; baz = b_acc_z
            bwx = b_ang_vel_x; bwy = b_ang_vel_y; bwz = b_ang_vel_z
        }
        /// Bias::CopyFrom
        mutating func CopyFrom(_ b: Bias) { self = b }
    }

    /// IMU::Calib
    struct Calib {
        var mTcb = Sophus.SE3f()
        var mTbc = Sophus.SE3f()
        /// Cov.diagonal(): ng^2 x3, na^2 x3
        var Cov: [Float] = [Float](repeating: 0, count: 6)
        /// CovWalk.diagonal(): ngw^2 x3, naw^2 x3
        var CovWalk: [Float] = [Float](repeating: 0, count: 6)
        var mbIsSet = false

        /// Calib(): not set.
        init() {}
        /// Calib(Tbc, ng, na, ngw, naw)
        init(_ Tbc: Sophus.SE3f, _ ng: Float, _ na: Float, _ ngw: Float, _ naw: Float) {
            Set(Tbc, ng, na, ngw, naw)
        }
        /// Calib::Set
        mutating func Set(_ sophTbc: Sophus.SE3f, _ ng: Float, _ na: Float, _ ngw: Float, _ naw: Float) {
            mbIsSet = true
            let ng2 = ng * ng
            let na2 = na * na
            let ngw2 = ngw * ngw
            let naw2 = naw * naw

            // Sophus/Eigen
            mTbc = sophTbc
            mTcb = mTbc.inverse()
            Cov = [ng2, ng2, ng2, na2, na2, na2]
            CovWalk = [ngw2, ngw2, ngw2, naw2, naw2, naw2]
        }
    }

    /// IMU::IntegratedRotation
    struct IntegratedRotation {
        /// integration time: never assigned by the C++ constructors (uninitialised there) and never
        /// read; 0 here.
        var deltaT: Float = 0
        var deltaR = Matrix3f.identity
        var rightJ = Matrix3f.identity

        init() {}
        /// IntegratedRotation(angVel, imuBias, time)
        init(_ angVel: Vector3f, _ imuBias: Bias, _ time: Float) {
            let x = (angVel[0] - imuBias.bwx) * time
            let y = (angVel[1] - imuBias.bwy) * time
            let z = (angVel[2] - imuBias.bwz) * time

            let d2 = imuSumSq(x, y, z)
            let d = sqrt(d2)

            let v = Vector3f(x, y, z)
            let W = imuHat(v)
            let I = Matrix3f.identity
            if d < IMU.eps {
                deltaR = imuAdd(I, W)
                rightJ = Matrix3f.identity
            } else {
                let sind = sin(d)
                let omc = 1.0 - cos(d)
                let dmsin = d - sin(d)
                // Eigen::Matrix3f::Identity() + W*sin(d)/d + W*W*(1.0f-cos(d))/d2
                let WW = imuMul3(W, W)
                deltaR = imuAdd(imuAdd(I, imuDiv(imuScale(W, sind), d)),
                                imuDiv(imuScale(WW, omc), d2))
                // Eigen::Matrix3f::Identity() - W*(1.0f-cos(d))/d2 + W*W*(d-sin(d))/(d2*d)
                rightJ = imuAdd(imuSub(I, imuDiv(imuScale(W, omc), d2)),
                                imuDiv(imuScale(WW, dmsin), d2 * d))
            }
        }
    }

    /// IMU::Preintegrated::integrable
    struct Integrable {
        var a: Vector3f
        var w: Vector3f
        var t: Float
    }

    /// IMU::Preintegrated
    final class Preintegrated {
        var dT: Float = 0
        /// Eigen::Matrix<float,15,15>
        var C = MatrixXf(15, 15)
        var Info = MatrixXf(15, 15)
        /// Nga, NgaWalk: Eigen::DiagonalMatrix<float,6> as 6 values.
        var Nga: [Float] = [Float](repeating: 0, count: 6)
        var NgaWalk: [Float] = [Float](repeating: 0, count: 6)
        /// Values for the original bias (when integration was computed)
        var b = Bias()
        var dR = Matrix3f.identity
        var dV = Vector3f(repeating: 0)
        var dP = Vector3f(repeating: 0)
        var JRg = Matrix3f(), JVg = Matrix3f(), JVa = Matrix3f(), JPg = Matrix3f(), JPa = Matrix3f()
        var avgA = Vector3f(repeating: 0)
        var avgW = Vector3f(repeating: 0)

        /// Updated bias
        var bu = Bias()
        /// Dif between original and updated bias (Eigen::Matrix<float,6,1>)
        var db: [Float] = [Float](repeating: 0, count: 6)
        var mvMeasurements: [Integrable] = []

        /// Preintegrated(const Bias&, const Calib&)
        init(_ b_: Bias, _ calib: Calib) {
            Nga = calib.Cov
            NgaWalk = calib.CovWalk
            Initialize(b_)
        }
        /// Preintegrated() (empty)
        init() {}
        /// Preintegrated(Preintegrated* pImuPre): a copy.
        func copy() -> Preintegrated {
            let p = Preintegrated()
            p.dT = dT
            p.C = C
            p.Info = Info
            p.Nga = Nga
            p.NgaWalk = NgaWalk
            p.b = b
            p.dR = dR
            p.dV = dV
            p.dP = dP
            p.JRg = JRg
            p.JVg = JVg
            p.JVa = JVa
            p.JPg = JPg
            p.JPa = JPa
            p.avgA = avgA
            p.avgW = avgW
            p.bu = bu
            p.db = db
            p.mvMeasurements = mvMeasurements
            return p
        }
        /// CopyFrom(Preintegrated*)
        func CopyFrom(_ pImuPre: Preintegrated) {
            dT = pImuPre.dT
            C = pImuPre.C
            Info = pImuPre.Info
            Nga = pImuPre.Nga
            NgaWalk = pImuPre.NgaWalk
            b.CopyFrom(pImuPre.b)
            dR = pImuPre.dR
            dV = pImuPre.dV
            dP = pImuPre.dP
            JRg = pImuPre.JRg
            JVg = pImuPre.JVg
            JVa = pImuPre.JVa
            JPg = pImuPre.JPg
            JPa = pImuPre.JPa
            avgA = pImuPre.avgA
            avgW = pImuPre.avgW
            bu.CopyFrom(pImuPre.bu)
            db = pImuPre.db
            mvMeasurements = pImuPre.mvMeasurements
        }
        /// Preintegrated::Initialize
        func Initialize(_ b_: Bias) {
            dR = Matrix3f.identity
            dV = Vector3f(repeating: 0)
            dP = Vector3f(repeating: 0)
            JRg = Matrix3f()
            JVg = Matrix3f()
            JVa = Matrix3f()
            JPg = Matrix3f()
            JPa = Matrix3f()
            C.setZero()
            Info.setZero()
            db = [Float](repeating: 0, count: 6)
            b = b_
            bu = b_
            avgA = Vector3f(repeating: 0)
            avgW = Vector3f(repeating: 0)
            dT = 0.0
            mvMeasurements.removeAll()
        }
        /// Preintegrated::IntegrateNewMeasurement
        func IntegrateNewMeasurement(_ acceleration: Vector3f, _ angVel: Vector3f, _ dt: Float) {
            mvMeasurements.append(Integrable(a: acceleration, w: angVel, t: dt))

            // Position is updated firstly, as it depends on previously computed velocity and rotation.
            // Velocity is updated secondly, as it depends on previously computed rotation.
            // Rotation is the last to be updated.

            // Matrices to compute covariance: A (9x9) = identity, B (9x6) = 0, column-major
            var A = [Float](repeating: 0, count: 81)
            for i in 0..<9 { A[i * 9 + i] = 1 }
            var B = [Float](repeating: 0, count: 54)

            let acc = Vector3f(acceleration[0] - b.bax, acceleration[1] - b.bay, acceleration[2] - b.baz)
            let accW = Vector3f(angVel[0] - b.bwx, angVel[1] - b.bwy, angVel[2] - b.bwz)

            // avgA = (dT*avgA + dR*acc*dt)/(dT+dt)
            let dRacc = imuMulV3(dR, acc)
            avgA = (dT * avgA + dRacc * dt) / (dT + dt)
            avgW = (dT * avgW + accW * dt) / (dT + dt)

            // Update delta position dP and velocity dV (rely on no-updated delta rotation)
            // dP = dP + dV*dt + 0.5f*dR*acc*dt*dt
            let halfdR = imuScale(dR, 0.5)
            dP = (dP + dV * dt) + (imuMulV3(halfdR, acc) * dt) * dt
            dV = dV + dRacc * dt

            // Compute velocity and position parts of matrices A and B (rely on non-updated delta rotation)
            let Wacc = imuHat(acc)

            // A.block<3,3>(3,0) = -dR*dt*Wacc
            let A30 = imuMul3(imuScale(imuNeg(dR), dt), Wacc)
            // A.block<3,3>(6,0) = -0.5f*dR*dt*dt*Wacc
            let A60 = imuMul3(imuScale(imuScale(imuScale(dR, -0.5), dt), dt), Wacc)
            // B.block<3,3>(3,3) = dR*dt, B.block<3,3>(6,3) = 0.5f*dR*dt*dt
            let dRdt = imuScale(dR, dt)
            let B33 = dRdt
            let B63 = imuScale(imuScale(halfdR, dt), dt)
            for c in 0..<3 {
                for r in 0..<3 {
                    A[c * 9 + (3 + r)] = A30[r: r, c: c]
                    A[c * 9 + (6 + r)] = A60[r: r, c: c]
                    B[(3 + c) * 9 + (3 + r)] = B33[r: r, c: c]
                    B[(3 + c) * 9 + (6 + r)] = B63[r: r, c: c]
                }
            }
            // A.block<3,3>(6,3) = Eigen::DiagonalMatrix<float,3>(dt, dt, dt)
            for c in 0..<3 {
                for r in 0..<3 { A[(3 + c) * 9 + (6 + r)] = (r == c) ? dt : 0 }
            }

            // Update position and velocity jacobians wrt bias correction
            // JPa = JPa + JVa*dt -0.5f*dR*dt*dt
            let h2 = imuScale(imuScale(halfdR, dt), dt)
            let newJPa = imuSub(imuAdd(JPa, imuScale(JVa, dt)), h2)
            // JPg = JPg + JVg*dt -0.5f*dR*dt*dt*Wacc*JRg
            let newJPg = imuSub(imuAdd(JPg, imuScale(JVg, dt)), imuMul3(imuMul3(h2, Wacc), JRg))
            // JVa = JVa - dR*dt
            let newJVa = imuSub(JVa, dRdt)
            // JVg = JVg - dR*dt*Wacc*JRg
            let newJVg = imuSub(JVg, imuMul3(imuMul3(dRdt, Wacc), JRg))
            JPa = newJPa
            JPg = newJPg
            JVa = newJVa
            JVg = newJVg

            // Update delta rotation
            let dRi = IntegratedRotation(angVel, b, dt)
            dR = IMU.NormalizeRotation(imuMul3(dR, dRi.deltaR))

            // Compute rotation parts of matrices A and B
            // A.block<3,3>(0,0) = dRi.deltaR.transpose(), B.block<3,3>(0,0) = dRi.rightJ*dt
            let dRT = dRi.deltaR.transpose
            let Bdr = imuScale(dRi.rightJ, dt)
            for c in 0..<3 {
                for r in 0..<3 {
                    A[c * 9 + r] = dRT[r: r, c: c]
                    B[c * 9 + r] = Bdr[r: r, c: c]
                }
            }

            // Update covariance
            // C.block<9,9>(0,0) = A * C.block<9,9>(0,0) * A.transpose() + B*Nga*B.transpose()
            var Cb = [Float](repeating: 0, count: 81)
            for c in 0..<9 { for r in 0..<9 { Cb[c * 9 + r] = C[r, c] } }
            var At = [Float](repeating: 0, count: 81)
            for c in 0..<9 { for r in 0..<9 { At[c * 9 + r] = A[r * 9 + c] } }
            let ACb = imuGemm(A, 9, 9, Cb, 9)
            let ACAt = imuGemmTransposed(ACb, 9, 9, At, 9)
            // B*Nga: diagonal product, B(r,c) * Nga(c)
            var BN = [Float](repeating: 0, count: 54)
            for c in 0..<6 { for r in 0..<9 { BN[c * 9 + r] = B[c * 9 + r] * Nga[c] } }
            var Bt = [Float](repeating: 0, count: 54)
            for c in 0..<9 { for r in 0..<6 { Bt[c * 6 + r] = B[r * 9 + c] } }
            let BNBt = imuGemmTransposed(BN, 9, 6, Bt, 9)
            for c in 0..<9 { for r in 0..<9 { C[r, c] = ACAt[c * 9 + r] + BNBt[c * 9 + r] } }
            // C.block<6,6>(9,9) += NgaWalk
            for i in 0..<6 { C[9 + i, 9 + i] = C[9 + i, 9 + i] + NgaWalk[i] }

            // Update rotation jacobian wrt bias correction
            // JRg = dRi.deltaR.transpose()*JRg - dRi.rightJ*dt
            JRg = imuSub(imuMul3TN(dRi.deltaR, JRg), Bdr)

            // Total integrated time
            dT += dt
        }
        /// Preintegrated::Reintegrate
        func Reintegrate() {
            let aux = mvMeasurements
            Initialize(bu)
            for i in 0..<aux.count {
                IntegrateNewMeasurement(aux[i].a, aux[i].w, aux[i].t)
            }
        }
        /// Preintegrated::MergePrevious
        func MergePrevious(_ pPrev: Preintegrated) {
            if pPrev === self {
                return
            }

            var bav = Bias()
            bav.bwx = bu.bwx
            bav.bwy = bu.bwy
            bav.bwz = bu.bwz
            bav.bax = bu.bax
            bav.bay = bu.bay
            bav.baz = bu.baz

            let aux1 = pPrev.mvMeasurements
            let aux2 = mvMeasurements

            Initialize(bav)
            for i in 0..<aux1.count {
                IntegrateNewMeasurement(aux1[i].a, aux1[i].w, aux1[i].t)
            }
            for i in 0..<aux2.count {
                IntegrateNewMeasurement(aux2[i].a, aux2[i].w, aux2[i].t)
            }
        }
        /// Preintegrated::SetNewBias
        func SetNewBias(_ bu_: Bias) {
            bu = bu_

            db[0] = bu_.bwx - b.bwx
            db[1] = bu_.bwy - b.bwy
            db[2] = bu_.bwz - b.bwz
            db[3] = bu_.bax - b.bax
            db[4] = bu_.bay - b.bay
            db[5] = bu_.baz - b.baz
        }
        /// Preintegrated::GetDeltaBias(const Bias&)
        func GetDeltaBias(_ b_: Bias) -> Bias {
            return Bias(b_.bax - b.bax, b_.bay - b.bay, b_.baz - b.baz, b_.bwx - b.bwx, b_.bwy - b.bwy, b_.bwz - b.bwz)
        }
        /// Preintegrated::GetDeltaRotation
        func GetDeltaRotation(_ b_: Bias) -> Matrix3f {
            let dbg = Vector3f(b_.bwx - b.bwx, b_.bwy - b.bwy, b_.bwz - b.bwz)
            return IMU.NormalizeRotation(imuMul3(dR, Sophus.SO3f.exp(imuMulV3(JRg, dbg)).matrix()))
        }
        /// Preintegrated::GetDeltaVelocity
        func GetDeltaVelocity(_ b_: Bias) -> Vector3f {
            let dbg = Vector3f(b_.bwx - b.bwx, b_.bwy - b.bwy, b_.bwz - b.bwz)
            let dba = Vector3f(b_.bax - b.bax, b_.bay - b.bay, b_.baz - b.baz)
            return (dV + imuMulV3(JVg, dbg)) + imuMulV3(JVa, dba)
        }
        /// Preintegrated::GetDeltaPosition
        func GetDeltaPosition(_ b_: Bias) -> Vector3f {
            let dbg = Vector3f(b_.bwx - b.bwx, b_.bwy - b.bwy, b_.bwz - b.bwz)
            let dba = Vector3f(b_.bax - b.bax, b_.bay - b.bay, b_.baz - b.baz)
            return (dP + imuMulV3(JPg, dbg)) + imuMulV3(JPa, dba)
        }
        /// Preintegrated::GetUpdatedDeltaRotation
        func GetUpdatedDeltaRotation() -> Matrix3f {
            let dbh = Vector3f(db[0], db[1], db[2])
            return IMU.NormalizeRotation(imuMul3(dR, Sophus.SO3f.exp(imuMulV3(JRg, dbh)).matrix()))
        }
        /// Preintegrated::GetUpdatedDeltaVelocity
        func GetUpdatedDeltaVelocity() -> Vector3f {
            let dbh = Vector3f(db[0], db[1], db[2])
            let dbt = Vector3f(db[3], db[4], db[5])
            return (dV + imuMulV3(JVg, dbh)) + imuMulV3(JVa, dbt)
        }
        /// Preintegrated::GetUpdatedDeltaPosition
        func GetUpdatedDeltaPosition() -> Vector3f {
            let dbh = Vector3f(db[0], db[1], db[2])
            let dbt = Vector3f(db[3], db[4], db[5])
            return (dP + imuMulV3(JPg, dbh)) + imuMulV3(JPa, dbt)
        }
        func GetOriginalDeltaRotation() -> Matrix3f { dR }
        func GetOriginalDeltaVelocity() -> Vector3f { dV }
        func GetOriginalDeltaPosition() -> Vector3f { dP }
        /// GetDeltaBias(): Eigen::Matrix<float,6,1> (gyro, acc).
        func GetDeltaBias() -> [Float] { db }
        func GetOriginalBias() -> Bias { b }
        func GetUpdatedBias() -> Bias { bu }
    }

    // MARK: - Free functions (float)

    /// IMU::RightJacobianSO3(x, y, z)
    static func RightJacobianSO3(_ x: Float, _ y: Float, _ z: Float) -> Matrix3f {
        let I = Matrix3f.identity
        let d2 = imuSumSq(x, y, z)
        let d = sqrt(d2)
        let v = Vector3f(x, y, z)
        let W = imuHat(v)
        if d < eps {
            return I
        } else {
            // I - W*(1.0f-cos(d))/d2 + W*W*(d-sin(d))/(d2*d)
            return imuAdd(imuSub(I, imuDiv(imuScale(W, 1.0 - cos(d)), d2)),
                          imuDiv(imuScale(imuMul3(W, W), d - sin(d)), d2 * d))
        }
    }
    static func RightJacobianSO3(_ v: Vector3f) -> Matrix3f { RightJacobianSO3(v.x, v.y, v.z) }
    /// IMU::InverseRightJacobianSO3(x, y, z)
    static func InverseRightJacobianSO3(_ x: Float, _ y: Float, _ z: Float) -> Matrix3f {
        let I = Matrix3f.identity
        let d2 = imuSumSq(x, y, z)
        let d = sqrt(d2)
        let v = Vector3f(x, y, z)
        let W = imuHat(v)

        if d < eps {
            return I
        } else {
            // I + W/2 + W*W*(1.0f/d2 - (1.0f+cos(d))/(2.0f*d*sin(d)))
            let k: Float = 1.0 / d2 - (1.0 + cos(d)) / (2.0 * d * sin(d))
            return imuAdd(imuAdd(I, imuDiv(W, 2)), imuScale(imuMul3(W, W), k))
        }
    }
    static func InverseRightJacobianSO3(_ v: Vector3f) -> Matrix3f { InverseRightJacobianSO3(v.x, v.y, v.z) }
    /// IMU::NormalizeRotation: U * V^T of Eigen::JacobiSVD<Matrix3f> (full U and V).
    static func NormalizeRotation(_ R: Matrix3f) -> Matrix3f {
        let (U, V) = imuJacobiSVD3f(R)
        return imuMul3(U, V.transpose)
    }
}
