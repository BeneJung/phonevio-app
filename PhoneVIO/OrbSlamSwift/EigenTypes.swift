//
//  EigenTypes.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The fixed-size Eigen types ORB-SLAM3 (commit 4452a3c) uses, mapped onto simd, plus Eigen's
//  quaternion (Eigen/src/Geometry/Quaternion.h: the product, _transformVector, toRotationMatrix,
//  the constructor from a rotation matrix, normalized), the 3x3 inverse of
//  Eigen/src/LU/InverseImpl.h, the 4x4 inverse of Eigen/src/LU/arch/InverseSize4.h (its NEON packet
//  algorithm, emulated lane by lane), the cross product and the Vector3 squaredNorm / norm / dot, so
//  that rotations are computed with Eigen's formulas. All of these are bit-exact against Eigen 3.4.0 as
//  the app's ORB-SLAM3 build compiles it (clang -O3, arm64), including rotations of 180 degrees and the
//  trace-0 branch of the quaternion constructor (scripts/oss_check/math).
//  Changes: Eigen::Vector3f etc. become simd vectors and matrices (column-major like Eigen).
//  simd's subscript m[i, j] means (column i, row j); the port always uses m[r: i, c: j] (Eigen's
//  m(i, j)) defined here. simd_quatf is not used: its product, act and matrix conversion are not
//  Eigen's, and neither is simd's 3x3 inverse (simd's cross, dot and length of a Vector3 are).
//  cv::Point2f / cv::Point3f become SIMD2<Float> / SIMD3<Float>.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Eigen (formulas of the quaternion, cross product, 3x3 and 4x4 inverse): MPL 2.0,
//  Copyright (C) 2008-2010 Gael Guennebaud, Benoit Jacob and others.
//

import Foundation
import simd

// MARK: - Type names

typealias Vector2f = SIMD2<Float>
typealias Vector3f = SIMD3<Float>
typealias Vector4f = SIMD4<Float>
typealias Vector2d = SIMD2<Double>
typealias Vector3d = SIMD3<Double>
typealias Vector4d = SIMD4<Double>
typealias Matrix2f = simd_float2x2
typealias Matrix3f = simd_float3x3
typealias Matrix4f = simd_float4x4
typealias Matrix2d = simd_double2x2
typealias Matrix3d = simd_double3x3
typealias Matrix4d = simd_double4x4
/// Eigen::Matrix<float,3,4> (3 rows, 4 columns): simd's "4x3" is 4 columns of 3 rows.
typealias Matrix34f = simd_float4x3
typealias Matrix34d = simd_double4x3
/// Eigen::Matrix<double,2,3> (2 rows, 3 columns).
typealias Matrix23d = simd_double3x2
/// cv::Point2f, cv::Point3f
typealias Point2f = SIMD2<Float>
typealias Point3f = SIMD3<Float>

// MARK: - Eigen-style element access (row, column)

extension simd_float2x2 {
    /// Eigen m(r, c).
    subscript(r r: Int, c c: Int) -> Float {
        get { self[c][r] }
        set { self[c][r] = newValue }
    }
}
extension simd_float3x3 {
    /// Eigen m(r, c).
    subscript(r r: Int, c c: Int) -> Float {
        get { self[c][r] }
        set { self[c][r] = newValue }
    }
    func row(_ r: Int) -> Vector3f { Vector3f(self[0][r], self[1][r], self[2][r]) }
    func col(_ c: Int) -> Vector3f { self[c] }
    func toDouble() -> Matrix3d {
        Matrix3d(Vector3d(self[0]), Vector3d(self[1]), Vector3d(self[2]))
    }
    static var identity: Matrix3f { matrix_identity_float3x3 }
    static var zero: Matrix3f { Matrix3f() }
}
extension simd_double2x2 {
    subscript(r r: Int, c c: Int) -> Double {
        get { self[c][r] }
        set { self[c][r] = newValue }
    }
}
extension simd_double3x3 {
    /// Eigen m(r, c).
    subscript(r r: Int, c c: Int) -> Double {
        get { self[c][r] }
        set { self[c][r] = newValue }
    }
    func row(_ r: Int) -> Vector3d { Vector3d(self[0][r], self[1][r], self[2][r]) }
    func col(_ c: Int) -> Vector3d { self[c] }
    func toFloat() -> Matrix3f {
        Matrix3f(Vector3f(self[0]), Vector3f(self[1]), Vector3f(self[2]))
    }
    static var identity: Matrix3d { matrix_identity_double3x3 }
    static var zero: Matrix3d { Matrix3d() }
}
extension simd_float4x4 {
    subscript(r r: Int, c c: Int) -> Float {
        get { self[c][r] }
        set { self[c][r] = newValue }
    }
    /// block<3,3>(0,0)
    func topLeft3x3() -> Matrix3f {
        Matrix3f(Vector3f(self[0].x, self[0].y, self[0].z), Vector3f(self[1].x, self[1].y, self[1].z),
                 Vector3f(self[2].x, self[2].y, self[2].z))
    }
    /// block<3,1>(0,3)
    func topRight3x1() -> Vector3f { Vector3f(self[3].x, self[3].y, self[3].z) }
    func toDouble() -> Matrix4d {
        Matrix4d(Vector4d(self[0]), Vector4d(self[1]), Vector4d(self[2]), Vector4d(self[3]))
    }
    static var identity: Matrix4f { matrix_identity_float4x4 }
    /// [R t; 0 0 0 1]
    init(R: Matrix3f, t: Vector3f) {
        self.init(Vector4f(R[0], 0), Vector4f(R[1], 0), Vector4f(R[2], 0), Vector4f(t, 1))
    }
}
extension simd_double4x4 {
    subscript(r r: Int, c c: Int) -> Double {
        get { self[c][r] }
        set { self[c][r] = newValue }
    }
    func topLeft3x3() -> Matrix3d {
        Matrix3d(Vector3d(self[0].x, self[0].y, self[0].z), Vector3d(self[1].x, self[1].y, self[1].z),
                 Vector3d(self[2].x, self[2].y, self[2].z))
    }
    func topRight3x1() -> Vector3d { Vector3d(self[3].x, self[3].y, self[3].z) }
    func toFloat() -> Matrix4f {
        Matrix4f(Vector4f(self[0]), Vector4f(self[1]), Vector4f(self[2]), Vector4f(self[3]))
    }
    static var identity: Matrix4d { matrix_identity_double4x4 }
    init(R: Matrix3d, t: Vector3d) {
        self.init(Vector4d(R[0], 0), Vector4d(R[1], 0), Vector4d(R[2], 0), Vector4d(t, 1))
    }
}
extension simd_float4x3 {
    /// Eigen m(r, c) of a 3x4 matrix.
    subscript(r r: Int, c c: Int) -> Float {
        get { self[c][r] }
        set { self[c][r] = newValue }
    }
}
extension simd_double4x3 {
    subscript(r r: Int, c c: Int) -> Double {
        get { self[c][r] }
        set { self[c][r] = newValue }
    }
}
extension simd_double3x2 {
    /// Eigen m(r, c) of a 2x3 matrix.
    subscript(r r: Int, c c: Int) -> Double {
        get { self[c][r] }
        set { self[c][r] = newValue }
    }
}

// MARK: - Eigen expressions that simd does not compute the same way

/// Eigen's squaredNorm() of a Vector3: cwiseAbs2().sum(), (x*x + y*y) + z*z without FMA (the first two
/// squares as one 2-wide packet and predux, then the scalar tail; Eigen's functors are not contracted).
@inline(__always) func eigenSquaredNorm(_ v: Vector3f) -> Float { (v.x * v.x + v.y * v.y) + v.z * v.z }
@inline(__always) func eigenSquaredNorm(_ v: Vector3d) -> Double { (v.x * v.x + v.y * v.y) + v.z * v.z }
/// Eigen's norm(): sqrt(squaredNorm()).
@inline(__always) func eigenNorm(_ v: Vector3f) -> Float { eigenSquaredNorm(v).squareRoot() }
@inline(__always) func eigenNorm(_ v: Vector3d) -> Double { eigenSquaredNorm(v).squareRoot() }
@inline(__always) func eigenDot(_ a: Vector3f, _ b: Vector3f) -> Float { a.x * b.x + a.y * b.y + a.z * b.z }
@inline(__always) func eigenDot(_ a: Vector3d, _ b: Vector3d) -> Double { a.x * b.x + a.y * b.y + a.z * b.z }
/// Eigen's a.cross(b) (OrthoMethods.h): the products a*b - c*d are fused (clang -ffp-contract=on).
@inline(__always) func eigenCross(_ a: Vector3f, _ b: Vector3f) -> Vector3f {
    let r = cross3((a.x, a.y, a.z), (b.x, b.y, b.z))
    return Vector3f(r.0, r.1, r.2)
}
@inline(__always) func eigenCross(_ a: Vector3d, _ b: Vector3d) -> Vector3d {
    let r = cross3((a.x, a.y, a.z), (b.x, b.y, b.z))
    return Vector3d(r.0, r.1, r.2)
}


// MARK: - Contracted multiply-add helpers (clang -ffp-contract=on, arm64)

/// a*b - c*d as clang -ffp-contract=on compiles it: fma(a, b, -(c*d)).
@inline(__always) private func fmsub<T: FloatingPoint>(_ a: T, _ b: T, _ c: T, _ d: T) -> T {
    (-(c * d)).addingProduct(a, b)
}
// MARK: - Eigen's inverse() of fixed 3x3 and 4x4 matrices

/// compute_inverse<Matrix3, Matrix3, 3>::run (InverseImpl.h) on a row/column accessor.
@inline(__always) private func inverse3<T: FloatingPoint>(_ m: (Int, Int) -> T, _ set: (Int, Int, T) -> Void) {
    // cofactor_3x3<MatrixType,i,j>
    func cof(_ i: Int, _ j: Int) -> T {
        let i1 = (i + 1) % 3, i2 = (i + 2) % 3, j1 = (j + 1) % 3, j2 = (j + 2) % 3
        return fmsub(m(i1, j1), m(i2, j2), m(i1, j2), m(i2, j1))
    }
    let c0 = cof(0, 0), c1 = cof(1, 0), c2 = cof(2, 0)
    // (cofactors_col0.cwiseProduct(matrix.col(0))).sum(): summed left to right
    let det = ((c0 * m(0, 0)) + (c1 * m(1, 0))) + (c2 * m(2, 0))
    let invdet = T(1) / det
    // compute_inverse_size3_helper
    let c01 = cof(0, 1) * invdet
    let c11 = cof(1, 1) * invdet
    let c02 = cof(0, 2) * invdet
    set(1, 2, cof(2, 1) * invdet)
    set(2, 1, cof(1, 2) * invdet)
    set(2, 2, cof(2, 2) * invdet)
    set(1, 0, c01)
    set(1, 1, c11)
    set(2, 0, c02)
    set(0, 0, c0 * invdet)
    set(0, 1, c1 * invdet)
    set(0, 2, c2 * invdet)
}

/// Eigen's Matrix3f::inverse() (InverseImpl.h, compute_inverse for 3x3: cofactors over the determinant).
func eigenInverse(_ m: Matrix3f) -> Matrix3f {
    var r = Matrix3f()
    inverse3({ m[r: $0, c: $1] }, { r[r: $0, c: $1] = $2 })
    return r
}
/// Eigen's Matrix3d::inverse() (InverseImpl.h, 3x3 cofactors).
func eigenInverse(_ m: Matrix3d) -> Matrix3d {
    var r = Matrix3d()
    inverse3({ m[r: $0, c: $1] }, { r[r: $0, c: $1] = $2 })
    return r
}

// Lane helpers for the NEON packet algorithms of arch/InverseSize4.h.
@inline(__always) private func sw2(_ a: Vector4f, _ b: Vector4f, _ p: Int, _ q: Int, _ r: Int, _ s: Int) -> Vector4f {
    Vector4f(a[p], a[q], b[r], b[s])
}
@inline(__always) private func movelh(_ a: Vector4f, _ b: Vector4f) -> Vector4f { Vector4f(a[0], a[1], b[0], b[1]) }
@inline(__always) private func movehl(_ a: Vector4f, _ b: Vector4f) -> Vector4f { Vector4f(b[2], b[3], a[2], a[3]) }
@inline(__always) private func dup(_ a: Vector4f, _ p: Int) -> Vector4f { Vector4f(repeating: a[p]) }

/// Eigen's Matrix4f::inverse(): compute_inverse_size4<Architecture::Target, float, ...> of
/// InverseSize4.h (the packet algorithm, with NEON's shuffles), operating on the column-major storage.
func eigenInverse(_ m: Matrix4f) -> Matrix4f {
    let L1 = m[0], L2 = m[1], L3 = m[2], L4 = m[3]
    let A = movelh(L1, L2)
    let B = movehl(L2, L1)
    let C = movelh(L3, L4)
    let D = movehl(L4, L3)

    var AB = sw2(A, A, 3, 3, 0, 0) * B
    AB = AB - (sw2(A, A, 1, 1, 2, 2) * sw2(B, B, 2, 3, 0, 1))
    var DC = sw2(D, D, 3, 3, 0, 0) * C
    DC = DC - (sw2(D, D, 1, 1, 2, 2) * sw2(C, C, 2, 3, 0, 1))

    var dA = sw2(A, A, 3, 3, 1, 1) * A
    dA = dA - movehl(dA, dA)
    var dB = sw2(B, B, 3, 3, 1, 1) * B
    dB = dB - movehl(dB, dB)
    var dC = sw2(C, C, 3, 3, 1, 1) * C
    dC = dC - movehl(dC, dC)
    var dD = sw2(D, D, 3, 3, 1, 1) * D
    dD = dD - movehl(dD, dD)

    var d = sw2(DC, DC, 0, 2, 1, 3) * AB
    d = d + movehl(d, d)
    d = d + sw2(d, d, 1, 0, 0, 0)
    let d1 = dA * dD
    let d2 = dB * dC

    let det = dup((d1 + d2) - d, 0)
    var rd = Vector4f(repeating: 1.0) / det

    var iD = sw2(C, C, 0, 0, 2, 2) * movelh(AB, AB)
    iD = iD + (sw2(C, C, 1, 1, 3, 3) * movehl(AB, AB))
    iD = (D * dup(dA, 0)) - iD

    var iA = sw2(B, B, 0, 0, 2, 2) * movelh(DC, DC)
    iA = iA + (sw2(B, B, 1, 1, 3, 3) * movehl(DC, DC))
    iA = (A * dup(dD, 0)) - iA

    var iB = D * sw2(AB, AB, 3, 0, 3, 0)
    iB = iB - (sw2(D, D, 1, 0, 3, 2) * sw2(AB, AB, 2, 1, 2, 1))
    iB = (C * dup(dB, 0)) - iB

    var iC = A * sw2(DC, DC, 3, 0, 3, 0)
    iC = iC - (sw2(A, A, 1, 0, 3, 2) * sw2(DC, DC, 2, 1, 2, 1))
    iC = (B * dup(dC, 0)) - iC

    // pxor with the sign mask {0, -0, -0, 0}
    rd = Vector4f(rd[0], -rd[1], -rd[2], rd[3])
    iA = iA * rd
    iB = iB * rd
    iC = iC * rd
    iD = iD * rd

    return Matrix4f(sw2(iA, iB, 3, 1, 3, 1), sw2(iA, iB, 2, 0, 2, 0), sw2(iC, iD, 3, 1, 3, 1), sw2(iC, iD, 2, 0, 2, 0))
}

/// Eigen's Matrix4d::inverse(): compute_inverse_size4<Architecture::Target, double, ...> of
/// InverseSize4.h (the Packet2d algorithm of arm64), operating on the column-major storage.
func eigenInverse(_ m: Matrix4d) -> Matrix4d {
    typealias P = SIMD2<Double>
    @inline(__always) func swz(_ a: P, _ b: P, _ mask: Int) -> P { P(a[mask & 1], b[(mask >> 1) & 1]) }
    @inline(__always) func dupl(_ a: P, _ p: Int) -> P { P(repeating: a[p]) }
    // data + stride*k loads two consecutive doubles of the column-major storage
    @inline(__always) func ld(_ k: Int) -> P { P(m[k / 4][k % 4], m[k / 4][k % 4 + 1]) }
    var A1 = ld(0), B1 = ld(2), A2 = ld(4), B2 = ld(6)
    var C1 = ld(8), D1 = ld(10), C2 = ld(12), D2 = ld(14)

    var dA = swz(A2, A2, 1)
    dA = A1 * dA
    dA = dA - dupl(dA, 1)
    var dB = swz(B2, B2, 1)
    dB = B1 * dB
    dB = dB - dupl(dB, 1)
    var dC = swz(C2, C2, 1)
    dC = C1 * dC
    dC = dC - dupl(dC, 1)
    var dD = swz(D2, D2, 1)
    dD = D1 * dD
    dD = dD - dupl(dD, 1)

    var AB1 = B1 * dupl(A2, 1)
    var AB2 = B2 * dupl(A1, 0)
    AB1 = AB1 - (B2 * dupl(A1, 1))
    AB2 = AB2 - (B1 * dupl(A2, 0))

    var DC1 = C1 * dupl(D2, 1)
    var DC2 = C2 * dupl(D1, 0)
    DC1 = DC1 - (C2 * dupl(D1, 1))
    DC2 = DC2 - (C1 * dupl(D2, 0))

    var d1 = AB1 * swz(DC1, DC2, 0)
    var d2 = AB2 * swz(DC1, DC2, 3)
    var rd = d1 + d2
    rd = rd + dupl(rd, 1)

    d1 = dA * dD
    d2 = dB * dC
    var det = d1 + d2
    det = det - rd
    det = dupl(det, 0)
    rd = P(repeating: 1.0) / det

    var iD1 = AB1 * dupl(C1, 0)
    var iD2 = AB1 * dupl(C2, 0)
    iD1 = iD1 + (AB2 * dupl(C1, 1))
    iD2 = iD2 + (AB2 * dupl(C2, 1))
    dA = dupl(dA, 0)
    iD1 = (D1 * dA) - iD1
    iD2 = (D2 * dA) - iD2

    var iA1 = DC1 * dupl(B1, 0)
    var iA2 = DC1 * dupl(B2, 0)
    iA1 = iA1 + (DC2 * dupl(B1, 1))
    iA2 = iA2 + (DC2 * dupl(B2, 1))
    dD = dupl(dD, 0)
    iA1 = (A1 * dD) - iA1
    iA2 = (A2 * dD) - iA2

    var iB1 = D1 * swz(AB2, AB1, 1)
    var iB2 = D2 * swz(AB2, AB1, 1)
    iB1 = iB1 - (swz(D1, D1, 1) * swz(AB2, AB1, 2))
    iB2 = iB2 - (swz(D2, D2, 1) * swz(AB2, AB1, 2))
    dB = dupl(dB, 0)
    iB1 = (C1 * dB) - iB1
    iB2 = (C2 * dB) - iB2

    var iC1 = A1 * swz(DC2, DC1, 1)
    var iC2 = A2 * swz(DC2, DC1, 1)
    iC1 = iC1 - (swz(A1, A1, 1) * swz(DC2, DC1, 2))
    iC2 = iC2 - (swz(A2, A2, 1) * swz(DC2, DC1, 2))
    dC = dupl(dC, 0)
    iC1 = (B1 * dC) - iC1
    iC2 = (B2 * dC) - iC2

    // pxor with the sign masks {0, -0} and {-0, 0}
    let s1 = P(rd[0], -rd[1])
    let s2 = P(-rd[0], rd[1])
    // res + 0, res + 4, res + 2, res + 6, res + 8, res + 12, res + 10, res + 14 (stride 4)
    let r0 = swz(iA2, iA1, 3) * s1
    let r4 = swz(iA2, iA1, 0) * s2
    let r2 = swz(iB2, iB1, 3) * s1
    let r6 = swz(iB2, iB1, 0) * s2
    let r8 = swz(iC2, iC1, 3) * s1
    let r12 = swz(iC2, iC1, 0) * s2
    let r10 = swz(iD2, iD1, 3) * s1
    let r14 = swz(iD2, iD1, 0) * s2
    A1 = r0; A2 = r4; B1 = r2; B2 = r6; C1 = r8; C2 = r12; D1 = r10; D2 = r14
    return Matrix4d(Vector4d(r0[0], r0[1], r2[0], r2[1]), Vector4d(r4[0], r4[1], r6[0], r6[1]),
                    Vector4d(r8[0], r8[1], r10[0], r10[1]), Vector4d(r12[0], r12[1], r14[0], r14[1]))
}

// MARK: - Eigen cross product (OrthoMethods.h cross3_impl, generic) with contracted a*b - c*d

@inline(__always) private func cross3<T: FloatingPoint>(_ l: (T, T, T), _ r: (T, T, T)) -> (T, T, T) {
    (fmsub(l.1, r.2, l.2, r.1), fmsub(l.2, r.0, l.0, r.2), fmsub(l.0, r.1, l.1, r.0))
}

/// Quaternion: _transformVector, shared by both precisions.
@inline(__always) private func transformVector<T: FloatingPoint>(_ q: (T, T, T, T), _ v: (T, T, T)) -> (T, T, T) {
    // Vector3 uv = this->vec().cross(v); uv += uv;
    var uv = cross3((q.0, q.1, q.2), v)
    uv = (uv.0 + uv.0, uv.1 + uv.1, uv.2 + uv.2)
    // return v + this->w() * uv + this->vec().cross(uv);   (coefficient-wise, Eigen's expression tree)
    let cr = cross3((q.0, q.1, q.2), uv)
    return ((v.0 + q.3 * uv.0) + cr.0, (v.1 + q.3 * uv.1) + cr.1, (v.2 + q.3 * uv.2) + cr.2)
}

/// quaternionbase_assign_impl<Matrix3,3,3>::run (Quaternion.h), on an accessor; returns (x, y, z, w).
@inline(__always) private func quaternionFromMatrix<T: FloatingPoint>(_ m: (Int, Int) -> T) -> (T, T, T, T) {
    var c: [T] = [0, 0, 0, 0]  // coeffs x, y, z, w
    // mat.trace(): diagonal().sum(), unrolled redux p0 + (p1 + p2)
    var t = m(0, 0) + (m(1, 1) + m(2, 2))
    let half = T(1) / T(2)
    if t > 0 {
        t = (t + 1).squareRoot()
        c[3] = half * t
        t = half / t
        c[0] = (m(2, 1) - m(1, 2)) * t
        c[1] = (m(0, 2) - m(2, 0)) * t
        c[2] = (m(1, 0) - m(0, 1)) * t
    } else {
        var i = 0
        if m(1, 1) > m(0, 0) { i = 1 }
        if m(2, 2) > m(i, i) { i = 2 }
        let j = (i + 1) % 3
        let k = (j + 1) % 3
        t = (m(i, i) - m(j, j) - m(k, k) + 1).squareRoot()
        c[i] = half * t
        t = half / t
        c[3] = (m(k, j) - m(j, k)) * t
        c[j] = (m(j, i) + m(i, j)) * t
        c[k] = (m(k, i) + m(i, k)) * t
    }
    return (c[0], c[1], c[2], c[3])
}

/// Quaternion::toRotationMatrix (QuaternionBase::toRotationMatrix, Quaternion.h): 9 values row-major.
@inline(__always) private func rotationFromQuaternion<T: FloatingPoint>(_ x: T, _ y: T, _ z: T, _ w: T) -> [T] {
    let tx = T(2) * x
    let ty = T(2) * y
    let tz = T(2) * z
    let twx = tx * w
    let twy = ty * w
    let twz = tz * w
    let txx = tx * x
    let txy = ty * x
    let txz = tz * x
    let tyy = ty * y
    let tyz = tz * y
    let tzz = tz * z
    return [T(1) - (tyy + tzz), txy - twz, txz + twy,
            txy + twz, T(1) - (txx + tzz), tyz - twx,
            txz - twy, tyz + twx, T(1) - (txx + tyy)]
}

// MARK: - Quaternion (Eigen::Quaternionf / Quaterniond)

/// Eigen::Quaternionf, coefficients stored (x, y, z, w) like Eigen.
struct Quaternionf: Equatable {
    var x: Float
    var y: Float
    var z: Float
    var w: Float

    /// Eigen::Quaternionf(w, x, y, z)
    init(w: Float, x: Float, y: Float, z: Float) {
        self.x = x; self.y = y; self.z = z; self.w = w
    }
    /// Identity (Eigen's default constructor leaves it uninitialised; the port never relies on that).
    init() { x = 0; y = 0; z = 0; w = 1 }
    static var identity: Quaternionf { Quaternionf() }

    /// Eigen::Quaternionf(const Matrix3f&): quaternion_assign_impl<Matrix3,3,3> (Shepperd's method).
    init(_ R: Matrix3f) {
        let q = quaternionFromMatrix { R[r: $0, c: $1] }
        x = q.0; y = q.1; z = q.2; w = q.3
    }

    var vec: Vector3f {
        get { Vector3f(x, y, z) }
        set { x = newValue.x; y = newValue.y; z = newValue.z }
    }
    /// coeffs().squaredNorm(): vectorised redux of 4 floats, (x0 + x2) + (x1 + x3) on squares.
    func squaredNorm() -> Float {
        let a = x * x, b = y * y, c = z * z, d = w * w
        return (a + c) + (b + d)
    }
    func norm() -> Float { squaredNorm().squareRoot() }
    /// Quaternion(coeffs().normalized()): MatrixBase::normalized (z > 0 ? *this / sqrt(z) : *this).
    func normalized() -> Quaternionf {
        let z2 = squaredNorm()
        if z2 > 0 {
            let s = z2.squareRoot()
            return Quaternionf(w: w / s, x: x / s, y: y / s, z: z / s)
        }
        return self
    }
    mutating func normalize() { self = normalized() }
    func conjugate() -> Quaternionf { Quaternionf(w: w, x: -x, y: -y, z: -z) }
    /// Eigen Quaternion::inverse (conjugate / squaredNorm; zero quaternion if squaredNorm is not positive).
    func inverse() -> Quaternionf {
        let n2 = squaredNorm()
        if n2 > 0 {
            let c = conjugate()
            return Quaternionf(w: c.w / n2, x: c.x / n2, y: c.y / n2, z: c.z / n2)
        }
        return Quaternionf(w: 0, x: 0, y: 0, z: 0)
    }
    /// Eigen Quaternion::toRotationMatrix (QuaternionBase::toRotationMatrix).
    func toRotationMatrix() -> Matrix3f {
        let r = rotationFromQuaternion(x, y, z, w)
        var m = Matrix3f()
        for i in 0..<3 { for j in 0..<3 { m[r: i, c: j] = r[i * 3 + j] } }
        return m
    }
    /// Eigen quat_product (Geometry_SIMD.h, float specialisation, NEON lanes: no fused operations).
    static func * (a: Quaternionf, b: Quaternionf) -> Quaternionf {
        // res = a*b.w - swz(a,2,0,1,0)*swz(b,1,2,0,0) + xor(mask, swz(a,1,2,0,2)*swz(b,2,0,1,2) + swz(a,3,3,3,1)*swz(b,0,1,2,1))
        let s1x = a.y * b.z, s1y = a.z * b.x, s1z = a.x * b.y, s1w = a.z * b.z
        let s2x = a.w * b.x, s2y = a.w * b.y, s2z = a.w * b.z, s2w = a.y * b.y
        let rx = (a.x * b.w - a.z * b.y) + (s1x + s2x)
        let ry = (a.y * b.w - a.x * b.z) + (s1y + s2y)
        let rz = (a.z * b.w - a.y * b.x) + (s1z + s2z)
        let rw = (a.w * b.w - a.x * b.x) + (-(s1w + s2w))
        return Quaternionf(w: rw, x: rx, y: ry, z: rz)
    }
    /// Eigen QuaternionBase::_transformVector (q * v).
    static func * (q: Quaternionf, v: Vector3f) -> Vector3f {
        let r = transformVector((q.x, q.y, q.z, q.w), (v.x, v.y, v.z))
        return Vector3f(r.0, r.1, r.2)
    }
    /// .cast<double>()
    func toDouble() -> Quaterniond { Quaterniond(w: Double(w), x: Double(x), y: Double(y), z: Double(z)) }
}

/// Eigen::Quaterniond, coefficients stored (x, y, z, w).
struct Quaterniond: Equatable {
    var x: Double
    var y: Double
    var z: Double
    var w: Double

    init(w: Double, x: Double, y: Double, z: Double) {
        self.x = x; self.y = y; self.z = z; self.w = w
    }
    init() { x = 0; y = 0; z = 0; w = 1 }
    static var identity: Quaterniond { Quaterniond() }

    /// Eigen::Quaterniond(const Matrix3d&): quaternion_assign_impl<Matrix3,3,3>.
    init(_ R: Matrix3d) {
        let q = quaternionFromMatrix { R[r: $0, c: $1] }
        x = q.0; y = q.1; z = q.2; w = q.3
    }

    var vec: Vector3d {
        get { Vector3d(x, y, z) }
        set { x = newValue.x; y = newValue.y; z = newValue.z }
    }
    func squaredNorm() -> Double {
        let a = x * x, b = y * y, c = z * z, d = w * w
        return (a + c) + (b + d)
    }
    func norm() -> Double { squaredNorm().squareRoot() }
    func normalized() -> Quaterniond {
        let z2 = squaredNorm()
        if z2 > 0 {
            let s = z2.squareRoot()
            return Quaterniond(w: w / s, x: x / s, y: y / s, z: z / s)
        }
        return self
    }
    mutating func normalize() { self = normalized() }
    func conjugate() -> Quaterniond { Quaterniond(w: w, x: -x, y: -y, z: -z) }
    func inverse() -> Quaterniond {
        let n2 = squaredNorm()
        if n2 > 0 {
            let c = conjugate()
            return Quaterniond(w: c.w / n2, x: c.x / n2, y: c.y / n2, z: c.z / n2)
        }
        return Quaterniond(w: 0, x: 0, y: 0, z: 0)
    }
    func toRotationMatrix() -> Matrix3d {
        let r = rotationFromQuaternion(x, y, z, w)
        var m = Matrix3d()
        for i in 0..<3 { for j in 0..<3 { m[r: i, c: j] = r[i * 3 + j] } }
        return m
    }
    /// Eigen quat_product (Geometry_SIMD.h, double specialisation: Packet2d with paddsub; no fused operations).
    static func * (a: Quaterniond, b: Quaterniond) -> Quaterniond {
        let rx = (a.w * b.x + a.y * b.z) - (a.z * b.y - a.x * b.w)
        let ry = (a.w * b.y + a.y * b.w) + (a.z * b.x - a.x * b.z)
        let rz = (a.w * b.z - a.y * b.x) + (a.z * b.w + a.x * b.y)
        let rw = (a.w * b.w - a.y * b.y) - (a.z * b.z + a.x * b.x)
        return Quaterniond(w: rw, x: rx, y: ry, z: rz)
    }
    static func * (q: Quaterniond, v: Vector3d) -> Vector3d {
        let r = transformVector((q.x, q.y, q.z, q.w), (v.x, v.y, v.z))
        return Vector3d(r.0, r.1, r.2)
    }
    /// .cast<float>()
    func toFloat() -> Quaternionf { Quaternionf(w: Float(w), x: Float(x), y: Float(y), z: Float(z)) }
}
