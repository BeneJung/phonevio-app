//
//  GeometricTools.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's GeometricTools (src/GeometricTools.cc, include/GeometricTools.h,
//  commit 4452a3c): ComputeF12 and Triangulate, and of the part of Eigen 3.4.0 that Triangulate
//  runs: JacobiSVD<Matrix4f>(A, ComputeFullV) (Eigen/src/SVD/JacobiSVD.h compute(),
//  Eigen/src/misc/RealSvd2x2.h real_2x2_jacobi_svd, Eigen/src/Jacobi/Jacobi.h makeJacobi,
//  JacobiRotation::operator*, applyOnTheLeft / applyOnTheRight, apply_rotation_in_the_plane).
//  Changes: KeyFrame*& becomes a KeyFrame reference; Triangulate returns its point through inout.
//  ComputeF12 is split into the KeyFrame overload and an overload on the poses and calibrations
//  (same operations), so that it can be checked without KeyFrame objects. Eigen's two-sided Jacobi
//  SVD of the 4x4 float matrix is ported (private, V only, as ComputeFullV) instead of using a LAPACK
//  SVD, so that Triangulate is bit-exact (a LAPACK SVD differs by up to a few hundred ulp in the
//  triangulated point; checked by scripts/oss_check/lie). The port follows Eigen's arithmetic on
//  arm64 (clang -O3, -ffp-contract=on): the row and the column rotations both take Eigen's scalar
//  path of apply_rotation_in_the_plane, whose two products are contracted into fused multiply-adds
//  (fma(c, x, s*y), fma(-s, x, c*y)). If A contains a NaN or an infinity, Eigen returns with V
//  uninitialised (m_info = InvalidInput); the port returns false then (no point). CheckMatrices
//  (debug helper) is left out.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Eigen (JacobiSVD, Jacobi rotations): MPL 2.0, Copyright (C) 2009-2010 Benoit Jacob,
//  Copyright (C) 2013-2014 Gael Guennebaud.
//

import Foundation
import simd

enum GeometricTools {
    /// GeometricTools::ComputeF12(KeyFrame*&, KeyFrame*&)
    static func ComputeF12(_ pKF1: KeyFrame, _ pKF2: KeyFrame) -> Matrix3f {
        ComputeF12(pKF1.GetPose(), pKF1.mpCamera!.toK_(), pKF2.GetPose(), pKF2.mpCamera!.toK_())
    }
    /// The body of GeometricTools::ComputeF12 on the keyframes' poses Tc1w, Tc2w and calibrations
    /// K1 = pKF1->mpCamera->toK_(), K2 = pKF2->mpCamera->toK_() (split off so that it can be checked
    /// without KeyFrame objects; same operations in the same order).
    static func ComputeF12(_ Tc1w: Sophus.SE3f, _ K1: Matrix3f, _ Tc2w: Sophus.SE3f, _ K2: Matrix3f) -> Matrix3f {
        let Rc1w = Tc1w.rotationMatrix()
        let tc1w = Tc1w.translation()

        let Rc2w = Tc2w.rotationMatrix()
        let tc2w = Tc2w.translation()

        // Rc1c2 = Rc1w * Rc2w.transpose(); tc1c2 = -Rc1c2 * tc2w + tc1w
        let Rc1c2 = lieMatMul(Rc1w, Rc2w.transpose)
        let tc1c2 = lieMatMul(Float(-1) * Rc1c2, tc2w) + tc1w

        let tc1c2x = Sophus.SO3f.hat(tc1c2)

        // K1.transpose().inverse() * tc1c2x * Rc1c2 * K2.inverse(), evaluated left to right
        let a = lieMatMul(eigenInverse(K1.transpose), tc1c2x)
        let b = lieMatMul(a, Rc1c2)
        return lieMatMul(b, eigenInverse(K2))
    }
    /// GeometricTools::Triangulate: false if the solution is at infinity (x3Dh(3) == 0).
    static func Triangulate(_ x_c1: Vector3f, _ x_c2: Vector3f, _ Tc1w: Matrix34f, _ Tc2w: Matrix34f,
                            _ x3D: inout Vector3f) -> Bool {
        // A.block<1,4>(i,0) = x(k) * Tw.block<1,4>(2,0) - Tw.block<1,4>(m,0)   (A[col][row])
        var A = simd_float4x4()
        for c in 0..<4 {
            A[c][0] = x_c1.x * Tc1w[r: 2, c: c] - Tc1w[r: 0, c: c]
            A[c][1] = x_c1.y * Tc1w[r: 2, c: c] - Tc1w[r: 1, c: c]
            A[c][2] = x_c2.x * Tc2w[r: 2, c: c] - Tc2w[r: 0, c: c]
            A[c][3] = x_c2.y * Tc2w[r: 2, c: c] - Tc2w[r: 1, c: c]
        }
        // Eigen::JacobiSVD<Eigen::Matrix4f> svd(A, Eigen::ComputeFullV);
        guard let V = jacobiSVD4fV(A) else { return false }
        // Eigen::Vector4f x3Dh = svd.matrixV().col(3);
        let x3Dh = V[3]

        if x3Dh.w == 0 { return false }

        // Euclidean coordinates
        x3D = Vector3f(x3Dh.x / x3Dh.w, x3Dh.y / x3Dh.w, x3Dh.z / x3Dh.w)
        return true
    }
}

// MARK: - Eigen::JacobiSVD<Matrix4f> with ComputeFullV (private port)

/// Eigen::JacobiRotation<float>
private struct TriJacobiRotation {
    var c: Float
    var s: Float
    /// JacobiRotation::transpose()
    func transpose() -> TriJacobiRotation { TriJacobiRotation(c: c, s: -s) }
    /// JacobiRotation::operator*: (m_c * other.m_c - m_s * other.m_s, m_c * other.m_s + m_s * other.m_c),
    /// contracted by clang to fma(a, b, -(c * d)) and fma(a, b, c * d).
    func mul(_ other: TriJacobiRotation) -> TriJacobiRotation {
        TriJacobiRotation(c: (-(s * other.s)).addingProduct(c, other.c),
                          s: (s * other.c).addingProduct(c, other.s))
    }
    /// JacobiRotation::makeJacobi(x, y, z)
    static func makeJacobi(_ x: Float, _ y: Float, _ z: Float) -> TriJacobiRotation {
        let deno = 2 * abs(y)
        if deno < Float.leastNormalMagnitude {
            return TriJacobiRotation(c: 1, s: 0)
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
        return TriJacobiRotation(c: n, s: s)
    }
}

/// apply_rotation_in_the_plane, scalar path (a row of a column-major matrix, inner stride != 1):
/// *x = c*xi + s*yi; *y = -s*xi + c*yi, contracted to fma(c, xi, s*yi) and fma(-s, xi, c*yi).
@inline(__always) private func triRotateScalar(_ x: inout Float, _ y: inout Float, _ c: Float, _ s: Float) {
    let xi = x
    let yi = y
    x = (s * yi).addingProduct(c, xi)
    y = (c * yi).addingProduct(-s, xi)
}

/// MatrixBase::applyOnTheLeft(p, q, j) on a 4x4 matrix (rows p and q; scalar path, contracted).
@inline(__always) private func triApplyOnTheLeft(_ M: inout simd_float4x4, _ p: Int, _ q: Int, _ j: TriJacobiRotation) {
    let c = j.c, s = j.s
    if c == 1 && s == 0 { return }
    for i in 0..<4 {
        var x = M[i][p], y = M[i][q]
        triRotateScalar(&x, &y, c, s)
        M[i][p] = x
        M[i][q] = y
    }
}

/// MatrixBase::applyOnTheRight(p, q, j) on a 4x4 matrix: apply_rotation_in_the_plane(col(p), col(q),
/// j.transpose()). Measured against the library: Eigen 3.4 takes the scalar path here as well (not the
/// fixed-size Packet4f branch), contracted like the rows; the unfused packet formula
/// (c*x + s*y, c*y - s*x) differs in the last bits.
@inline(__always) private func triApplyOnTheRight(_ M: inout simd_float4x4, _ p: Int, _ q: Int, _ j: TriJacobiRotation) {
    let jt = j.transpose()
    let c = jt.c, s = jt.s
    if c == 1 && s == 0 { return }
    for i in 0..<4 {
        var x = M[p][i], y = M[q][i]
        triRotateScalar(&x, &y, c, s)
        M[p][i] = x
        M[q][i] = y
    }
}

/// internal::real_2x2_jacobi_svd(matrix, p, q, &j_left, &j_right) on the 4x4 work matrix.
private func triReal2x2JacobiSVD(_ W: simd_float4x4, _ p: Int, _ q: Int) -> (left: TriJacobiRotation, right: TriJacobiRotation) {
    // m << W(p,p), W(p,q), W(q,p), W(q,q)   (W[col][row])
    var m00 = W[p][p], m01 = W[q][p], m10 = W[p][q], m11 = W[q][q]
    var rot1 = TriJacobiRotation(c: 1, s: 0)
    let t = m00 + m11
    let d = m10 - m01
    if abs(d) < Float.leastNormalMagnitude {
        rot1.s = 0
        rot1.c = 1
    } else {
        // If d!=0, then t/d cannot overflow because the magnitude of the entries forming d are not too
        // small compared to the ones forming t.
        let u = t / d
        let tmp = (1 + u * u).squareRoot()          // RealScalar(1) + numext::abs2(u): not contracted
        rot1.s = 1 / tmp
        rot1.c = u / tmp
    }
    // m.applyOnTheLeft(0, 1, rot1): rows of the 2x2 matrix (scalar path)
    if !(rot1.c == 1 && rot1.s == 0) {
        triRotateScalar(&m00, &m10, rot1.c, rot1.s)
        triRotateScalar(&m01, &m11, rot1.c, rot1.s)
    }
    // j_right->makeJacobi(m, 0, 1)
    let j_right = TriJacobiRotation.makeJacobi(m00, m01, m11)
    // *j_left = rot1 * j_right->transpose()
    let j_left = rot1.mul(j_right.transpose())
    return (j_left, j_right)
}

/// Eigen::JacobiSVD<Eigen::Matrix4f>(A, Eigen::ComputeFullV).matrixV() (JacobiSVD::compute for a
/// square matrix: no QR preconditioning). nil where Eigen stops with InvalidInput (A not finite) and
/// leaves V uninitialised.
private func jacobiSVD4fV(_ A: simd_float4x4) -> simd_float4x4? {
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

    // step 1: m_workMatrix = matrix / scale; m_matrixV.setIdentity()
    var W = simd_float4x4()
    for c in 0..<4 { W[c] = A[c] / scale }
    var V = matrix_identity_float4x4

    // step 2: the main Jacobi SVD iteration
    var maxDiagEntry = abs(W[0][0])
    for i in 1..<4 where abs(W[i][i]) > maxDiagEntry { maxDiagEntry = abs(W[i][i]) }

    var finished = false
    while !finished {
        finished = true
        for p in 1..<4 {
            for q in 0..<p {
                let threshold = max(considerAsZero, precision * maxDiagEntry)
                // W(p,q) = W[q][p], W(q,p) = W[p][q]
                if abs(W[q][p]) > threshold || abs(W[p][q]) > threshold {
                    finished = false
                    let (j_left, j_right) = triReal2x2JacobiSVD(W, p, q)
                    triApplyOnTheLeft(&W, p, q, j_left)
                    triApplyOnTheRight(&W, p, q, j_right)
                    triApplyOnTheRight(&V, p, q, j_right)
                    // keep track of the largest diagonal coefficient
                    maxDiagEntry = max(maxDiagEntry, max(abs(W[p][p]), abs(W[q][q])))
                }
            }
        }
    }

    // step 3: singular values (U is not computed, so no column flips)
    var sv = SIMD4<Float>(abs(W[0][0]), abs(W[1][1]), abs(W[2][2]), abs(W[3][3]))
    sv *= scale

    // step 4: sort the singular values in descending order (maxCoeff(&pos): first maximum)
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
