//
//  Sophus.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The part of Sophus (Thirdparty/Sophus/sophus: so3.hpp, se3.hpp, rxso3.hpp, sim3.hpp) that
//  ORB-SLAM3 (commit 4452a3c) uses: SO3f/SO3d (constructors, exp, log, hat, matrix, inverse,
//  products, cast), SE3f/SE3d (constructors, inverse, log, products, matrix, matrix3x4, cast),
//  RxSO3f/RxSO3d and Sim3f (as built by Converter::toSophus and used by ORBmatcher / LoopClosing).
//  Changes: Sophus' templates become concrete float / double structs (the double and float code is
//  the same text with the scalar type replaced); storage is Sophus' (a unit quaternion and a
//  translation; RxSO3 keeps a non-unit quaternion whose squared norm is the scale). The code
//  follows this copy of Sophus exactly, including where it normalises: SO3(Quaternion) always
//  normalises (so the group product, inverse and cast do), SO3(Matrix3) does not. The
//  SOPHUS_ENSURE checks are dropped: the library is built without SOPHUS_DISABLE_ENSURES, so the
//  C++ prints a message and calls std::abort() when one fails (for example SO3(R) with a rotation
//  matrix that is not orthogonal to 1e-5, or RxSO3's saturated product whose squared norm rounds
//  below epsilon); the port goes on with the same arithmetic instead of stopping the app. Matrix
//  products are written out as Eigen 3.4 evaluates them on arm64 (see lieMatMul), and the scalar
//  expressions that clang contracts into fused multiply-adds (-ffp-contract=on) are fused too.
//  Only the functions ORB-SLAM3 calls are provided. Checked bit for bit against the C++ (Sophus as
//  ORB-SLAM3 instantiates it, Eigen 3.4.0, clang -O3) by scripts/oss_check/lie.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Sophus: MIT licence, Copyright (c) 2011-2017 Hauke Strasdat, 2012-2017 Steven Lovegrove.
//

import Foundation
import simd

enum Sophus {}

extension Sophus {
    /// Sophus::Constants<float>::epsilon() = static_cast<float>(1e-5)
    static let epsilonf: Float = Float(1e-5)
    /// Sophus::Constants<double>::epsilon() = 1e-10
    static let epsilond: Double = 1e-10
    static let pif: Float = 3.141592653589793238462643383279502884
    static let pid: Double = 3.141592653589793238462643383279502884
}

extension Sophus {
    /// Sophus::isOrthogonal(R) for float (rotation_matrix.hpp:17): (R * R^T - I).norm() < epsilon. Used only by
    /// the port guard of OptimizerInertial.swift (tcwOf). The product is Eigen's (lieMatMul); the nine squares
    /// are summed in column order, not in Eigen's packet order, so the decision can differ from the C++ only when
    /// the norm is within rounding of 1e-5.
    static func isOrthogonal(_ R: Matrix3f) -> Bool {
        let P = lieMatMul(R, R.transpose)
        var s: Float = 0
        for j in 0..<3 { for i in 0..<3 { let d = P[j][i] - (i == j ? 1 : 0); s += d * d } }
        return s.squareRoot() < epsilonf
    }
}

// MARK: - Small Eigen-order matrix helpers

/// Eigen's 3x3 * 3x3 product as it evaluates on arm64 (verified bit for bit against Eigen 3.4.0 built
/// with clang -O3): the first two rows of each column are computed as a 2-wide packet, a multiply
/// followed by two fused multiply-adds (pmadd = fmla); the third row is scalar, p0 + (p1 + p2).
func lieMatMul(_ a: Matrix3f, _ b: Matrix3f) -> Matrix3f {
    var r = Matrix3f()
    for j in 0..<3 {
        for i in 0..<3 {
            let p0 = a[0][i] * b[j][0]
            if i < 2 {
                r[j][i] = p0.addingProduct(a[1][i], b[j][1]).addingProduct(a[2][i], b[j][2])
            } else {
                r[j][i] = p0 + (a[1][i] * b[j][1] + a[2][i] * b[j][2])
            }
        }
    }
    return r
}
func lieMatMul(_ a: Matrix3d, _ b: Matrix3d) -> Matrix3d {
    var r = Matrix3d()
    for j in 0..<3 {
        for i in 0..<3 {
            let p0 = a[0][i] * b[j][0]
            if i < 2 {
                r[j][i] = p0.addingProduct(a[1][i], b[j][1]).addingProduct(a[2][i], b[j][2])
            } else {
                r[j][i] = p0 + (a[1][i] * b[j][1] + a[2][i] * b[j][2])
            }
        }
    }
    return r
}
/// Note: Eigen evaluates `c * (A * B)` as `(c * A) * B`; callers write lieMatMul(c * A, B).
/// 3x3 matrix times 3-vector, same evaluation as the matrix product above.
func lieMatMul(_ a: Matrix3f, _ v: Vector3f) -> Vector3f {
    var r = Vector3f()
    for i in 0..<3 {
        let p0 = a[0][i] * v.x
        if i < 2 {
            r[i] = p0.addingProduct(a[1][i], v.y).addingProduct(a[2][i], v.z)
        } else {
            r[i] = p0 + (a[1][i] * v.y + a[2][i] * v.z)
        }
    }
    return r
}
func lieMatMul(_ a: Matrix3d, _ v: Vector3d) -> Vector3d {
    var r = Vector3d()
    for i in 0..<3 {
        let p0 = a[0][i] * v.x
        if i < 2 {
            r[i] = p0.addingProduct(a[1][i], v.y).addingProduct(a[2][i], v.z)
        } else {
            r[i] = p0 + (a[1][i] * v.y + a[2][i] * v.z)
        }
    }
    return r
}

// MARK: - SO3 and SE3

extension Sophus {
    /// Sophus::SO3f: unit_quaternion_
    struct SO3f: Equatable {
        /// unit_quaternion_
        var q: Quaternionf

        /// SO3(): identity.
        init() { q = Quaternionf() }
        /// SO3(Eigen::QuaternionBase const&): stores the quaternion, then SO3Base::normalize():
        /// `coeffs() /= norm()` (SOPHUS_ENSURE on the length dropped: a release build would not stop either).
        init(_ quat: Quaternionf) {
            q = quat
            normalize()
        }
        /// SO3(Transformation const& R): unit_quaternion_(R), Eigen's conversion, NOT normalised
        /// (the SOPHUS_ENSURE checks on orthogonality are dropped).
        init(_ R: Matrix3f) { q = Quaternionf(R) }

        /// SO3Base::normalize()
        mutating func normalize() {
            let length = q.norm()
            q.x = q.x / length
            q.y = q.y / length
            q.z = q.z / length
            q.w = q.w / length
        }

        /// SO3::exp(omega) (expAndTheta without the theta output).
        static func exp(_ omega: Vector3f) -> SO3f {
            var theta: Float = 0
            return expAndTheta(omega, &theta)
        }
        /// SO3::expAndTheta(omega, theta)
        static func expAndTheta(_ omega: Vector3f, _ theta: inout Float) -> SO3f {
            let theta_sq: Float = omega.x * omega.x + omega.y * omega.y + omega.z * omega.z
            let imag_factor: Float
            let real_factor: Float
            if theta_sq < Sophus.epsilonf * Sophus.epsilonf {
                theta = 0
                let theta_po4 = theta_sq * theta_sq
                // clang -ffp-contract=on fuses a - b*c + d*e as fma(d, e, fma(-b, c, a))
                imag_factor = Float(0.5).addingProduct(-Float(1.0 / 48.0), theta_sq).addingProduct(Float(1.0 / 3840.0), theta_po4)
                real_factor = Float(1).addingProduct(-Float(1.0 / 8.0), theta_sq).addingProduct(Float(1.0 / 384.0), theta_po4)
            } else {
                theta = theta_sq.squareRoot()
                let half_theta = Float(0.5) * theta
                let sin_half_theta = sin(half_theta)
                imag_factor = sin_half_theta / theta
                real_factor = cos(half_theta)
            }
            var r = SO3f()
            r.q = Quaternionf(w: real_factor, x: imag_factor * omega.x, y: imag_factor * omega.y,
                               z: imag_factor * omega.z)
            return r
        }
        /// SO3::log()
        func log() -> Vector3f { logAndTheta().tangent }
        /// SO3Base::logAndTheta(): the atan-based logarithm.
        func logAndTheta() -> (tangent: Vector3f, theta: Float) {
            let squared_n: Float = q.x * q.x + q.y * q.y + q.z * q.z
            let w = q.w
            let two_atan_nbyw_by_n: Float
            let theta: Float
            if squared_n < Sophus.epsilonf * Sophus.epsilonf {
                let squared_w = w * w
                two_atan_nbyw_by_n = Float(2) / w - Float(2.0 / 3.0) * (squared_n) / (w * squared_w)
                theta = Float(2) * squared_n / w
            } else {
                let n = squared_n.squareRoot()
                if abs(w) < Sophus.epsilonf {
                    if w > Float(0) {
                        two_atan_nbyw_by_n = Sophus.pif / n
                    } else {
                        two_atan_nbyw_by_n = -Sophus.pif / n
                    }
                } else {
                    two_atan_nbyw_by_n = Float(2) * atan(n / w) / n
                }
                theta = two_atan_nbyw_by_n * n
            }
            return (Vector3f(two_atan_nbyw_by_n * q.x, two_atan_nbyw_by_n * q.y, two_atan_nbyw_by_n * q.z), theta)
        }
        /// SO3::hat(omega)
        static func hat(_ omega: Vector3f) -> Matrix3f {
            Matrix3f(Vector3f(0, omega.z, -omega.y),
                      Vector3f(-omega.z, 0, omega.x),
                      Vector3f(omega.y, -omega.x, 0))
        }
        /// SO3Base::matrix() (unit_quaternion().toRotationMatrix())
        func matrix() -> Matrix3f { q.toRotationMatrix() }
        func unit_quaternion() -> Quaternionf { q }
        /// SO3::inverse(): SO3(unit_quaternion().conjugate()), which normalises.
        func inverse() -> SO3f { SO3f(q.conjugate()) }
        /// SO3Base::operator*: the quaternion product written out (not Eigen's), then SO3(Quaternion)
        /// which normalises. The scalar expressions are contracted by clang (-ffp-contract=on): for
        /// `a*b + c*d - e*f` it emits fma(-e, f, fma(a, b, c*d)), the left product being fused first.
        static func * (a: SO3f, b: SO3f) -> SO3f {
            let a = a.q, b = b.q
            let w = (-(a.x * b.x)).addingProduct(a.w, b.w).addingProduct(-a.y, b.y).addingProduct(-a.z, b.z)
            let x = (a.x * b.w).addingProduct(a.w, b.x).addingProduct(a.y, b.z).addingProduct(-a.z, b.y)
            let y = (a.y * b.w).addingProduct(a.w, b.y).addingProduct(a.z, b.x).addingProduct(-a.x, b.z)
            let z = (a.z * b.w).addingProduct(a.w, b.z).addingProduct(a.x, b.y).addingProduct(-a.y, b.x)
            return SO3f(Quaternionf(w: w, x: x, y: y, z: z))
        }
        /// SO3Base::operator*(Point): uv = q.vec().cross(p); uv += uv; p + q.w() * uv + q.vec().cross(uv)
        static func * (a: SO3f, p: Vector3f) -> Vector3f {
            let v = a.q.vec
            var uv = eigenCross(v, p)
            uv += uv
            return p + a.q.w * uv + eigenCross(v, uv)
        }
        /// SO3Base::cast<Double>(): SO3<Double>(unit_quaternion().cast<Double>()), which normalises.
        func toDouble() -> SO3d { SO3d(q.toDouble()) }
    }

    /// Sophus::SE3f: so3_ and translation_.
    struct SE3f: Equatable {
        var so3_: SO3f
        /// translation_ (C++ code that writes T.translation() writes this).
        var t: Vector3f

        /// SE3(): identity.
        init() { so3_ = SO3f(); t = Vector3f(repeating: 0) }
        /// SE3(Matrix3 R, Point t): so3_(R) (no normalisation).
        init(_ R: Matrix3f, _ t: Vector3f) { so3_ = SO3f(R); self.t = t }
        /// SE3(Quaternion q, Point t): so3_(q) (normalises).
        init(_ q: Quaternionf, _ t: Vector3f) { so3_ = SO3f(q); self.t = t }
        /// SE3(SO3 so3, Point t)
        init(_ so3: SO3f, _ t: Vector3f) { self.so3_ = so3; self.t = t }
        /// SE3(Matrix4 T): so3_(T.topLeftCorner<3,3>()), translation_(T.block<3,1>(0,3)).
        init(_ T: Matrix4f) { so3_ = SO3f(T.topLeft3x3()); t = T.topRight3x1() }

        func translation() -> Vector3f { t }
        func so3() -> SO3f { so3_ }
        func rotationMatrix() -> Matrix3f { so3_.matrix() }
        func unit_quaternion() -> Quaternionf { so3_.q }
        /// SE3Base::inverse(): invR = so3().inverse(); SE3(invR, invR * (translation() * Scalar(-1)))
        func inverse() -> SE3f {
            let invR = so3_.inverse()
            return SE3f(invR, invR * (t * Float(-1)))
        }
        /// SE3Base::matrix(): 4x4 homogeneous.
        func matrix() -> Matrix4f { Matrix4f(R: rotationMatrix(), t: t) }
        /// SE3Base::matrix3x4(): [R t].
        func matrix3x4() -> Matrix34f {
            let R = rotationMatrix()
            return Matrix34f(R[0], R[1], R[2], t)
        }
        /// SE3Base::log(): 6 values (upsilon, omega).
        func log() -> [Float] {
            let omega_and_theta = so3_.logAndTheta()
            let theta = omega_and_theta.theta
            let omega = omega_and_theta.tangent
            let Omega = SO3f.hat(omega)
            let V_inv: Matrix3f
            if abs(theta) < Sophus.epsilonf {
                // Eigen evaluates c * (Omega * Omega) as (c * Omega) * Omega
                V_inv = Matrix3f.identity - Float(0.5) * Omega + lieMatMul(Float(1.0 / 12.0) * Omega, Omega)
            } else {
                let half_theta = Float(0.5) * theta
                let coeff: Float = (Float(1) - theta * cos(half_theta) / (Float(2) * sin(half_theta))) / (theta * theta)
                V_inv = Matrix3f.identity - Float(0.5) * Omega + lieMatMul(coeff * Omega, Omega)
            }
            let upsilon = lieMatMul(V_inv, t)
            return [upsilon.x, upsilon.y, upsilon.z, omega.x, omega.y, omega.z]
        }
        /// SE3Base::operator*: SE3(so3() * other.so3(), translation() + so3() * other.translation())
        static func * (a: SE3f, b: SE3f) -> SE3f {
            SE3f(a.so3_ * b.so3_, a.t + a.so3_ * b.t)
        }
        /// SE3Base::operator*(Point): so3() * p + translation()
        static func * (a: SE3f, p: Vector3f) -> Vector3f { a.so3_ * p + a.t }
        /// SE3Base::cast<Double>(): SE3<Double>(so3().cast<Double>(), translation().cast<Double>())
        func toDouble() -> SE3d { SE3d(so3_.toDouble(), Vector3d(t)) }
    }

    /// Sophus::SO3d: unit_quaternion_
    struct SO3d: Equatable {
        /// unit_quaternion_
        var q: Quaterniond

        /// SO3(): identity.
        init() { q = Quaterniond() }
        /// SO3(Eigen::QuaternionBase const&): stores the quaternion, then SO3Base::normalize():
        /// `coeffs() /= norm()` (SOPHUS_ENSURE on the length dropped: a release build would not stop either).
        init(_ quat: Quaterniond) {
            q = quat
            normalize()
        }
        /// SO3(Transformation const& R): unit_quaternion_(R), Eigen's conversion, NOT normalised
        /// (the SOPHUS_ENSURE checks on orthogonality are dropped).
        init(_ R: Matrix3d) { q = Quaterniond(R) }

        /// SO3Base::normalize()
        mutating func normalize() {
            let length = q.norm()
            q.x = q.x / length
            q.y = q.y / length
            q.z = q.z / length
            q.w = q.w / length
        }

        /// SO3::exp(omega) (expAndTheta without the theta output).
        static func exp(_ omega: Vector3d) -> SO3d {
            var theta: Double = 0
            return expAndTheta(omega, &theta)
        }
        /// SO3::expAndTheta(omega, theta)
        static func expAndTheta(_ omega: Vector3d, _ theta: inout Double) -> SO3d {
            let theta_sq: Double = omega.x * omega.x + omega.y * omega.y + omega.z * omega.z
            let imag_factor: Double
            let real_factor: Double
            if theta_sq < Sophus.epsilond * Sophus.epsilond {
                theta = 0
                let theta_po4 = theta_sq * theta_sq
                // clang -ffp-contract=on fuses a - b*c + d*e as fma(d, e, fma(-b, c, a))
                imag_factor = Double(0.5).addingProduct(-Double(1.0 / 48.0), theta_sq).addingProduct(Double(1.0 / 3840.0), theta_po4)
                real_factor = Double(1).addingProduct(-Double(1.0 / 8.0), theta_sq).addingProduct(Double(1.0 / 384.0), theta_po4)
            } else {
                theta = theta_sq.squareRoot()
                let half_theta = Double(0.5) * theta
                let sin_half_theta = sin(half_theta)
                imag_factor = sin_half_theta / theta
                real_factor = cos(half_theta)
            }
            var r = SO3d()
            r.q = Quaterniond(w: real_factor, x: imag_factor * omega.x, y: imag_factor * omega.y,
                               z: imag_factor * omega.z)
            return r
        }
        /// SO3::log()
        func log() -> Vector3d { logAndTheta().tangent }
        /// SO3Base::logAndTheta(): the atan-based logarithm.
        func logAndTheta() -> (tangent: Vector3d, theta: Double) {
            let squared_n: Double = q.x * q.x + q.y * q.y + q.z * q.z
            let w = q.w
            let two_atan_nbyw_by_n: Double
            let theta: Double
            if squared_n < Sophus.epsilond * Sophus.epsilond {
                let squared_w = w * w
                two_atan_nbyw_by_n = Double(2) / w - Double(2.0 / 3.0) * (squared_n) / (w * squared_w)
                theta = Double(2) * squared_n / w
            } else {
                let n = squared_n.squareRoot()
                if abs(w) < Sophus.epsilond {
                    if w > Double(0) {
                        two_atan_nbyw_by_n = Sophus.pid / n
                    } else {
                        two_atan_nbyw_by_n = -Sophus.pid / n
                    }
                } else {
                    two_atan_nbyw_by_n = Double(2) * atan(n / w) / n
                }
                theta = two_atan_nbyw_by_n * n
            }
            return (Vector3d(two_atan_nbyw_by_n * q.x, two_atan_nbyw_by_n * q.y, two_atan_nbyw_by_n * q.z), theta)
        }
        /// SO3::hat(omega)
        static func hat(_ omega: Vector3d) -> Matrix3d {
            Matrix3d(Vector3d(0, omega.z, -omega.y),
                      Vector3d(-omega.z, 0, omega.x),
                      Vector3d(omega.y, -omega.x, 0))
        }
        /// SO3Base::matrix() (unit_quaternion().toRotationMatrix())
        func matrix() -> Matrix3d { q.toRotationMatrix() }
        func unit_quaternion() -> Quaterniond { q }
        /// SO3::inverse(): SO3(unit_quaternion().conjugate()), which normalises.
        func inverse() -> SO3d { SO3d(q.conjugate()) }
        /// SO3Base::operator*: the quaternion product written out (not Eigen's), then SO3(Quaternion)
        /// which normalises. The scalar expressions are contracted by clang (-ffp-contract=on): for
        /// `a*b + c*d - e*f` it emits fma(-e, f, fma(a, b, c*d)), the left product being fused first.
        static func * (a: SO3d, b: SO3d) -> SO3d {
            let a = a.q, b = b.q
            let w = (-(a.x * b.x)).addingProduct(a.w, b.w).addingProduct(-a.y, b.y).addingProduct(-a.z, b.z)
            let x = (a.x * b.w).addingProduct(a.w, b.x).addingProduct(a.y, b.z).addingProduct(-a.z, b.y)
            let y = (a.y * b.w).addingProduct(a.w, b.y).addingProduct(a.z, b.x).addingProduct(-a.x, b.z)
            let z = (a.z * b.w).addingProduct(a.w, b.z).addingProduct(a.x, b.y).addingProduct(-a.y, b.x)
            return SO3d(Quaterniond(w: w, x: x, y: y, z: z))
        }
        /// SO3Base::operator*(Point): uv = q.vec().cross(p); uv += uv; p + q.w() * uv + q.vec().cross(uv)
        static func * (a: SO3d, p: Vector3d) -> Vector3d {
            let v = a.q.vec
            var uv = eigenCross(v, p)
            uv += uv
            return p + a.q.w * uv + eigenCross(v, uv)
        }
        /// SO3Base::cast<Float>(): SO3<Float>(unit_quaternion().cast<Float>()), which normalises.
        func toFloat() -> SO3f { SO3f(q.toFloat()) }
    }

    /// Sophus::SE3d: so3_ and translation_.
    struct SE3d: Equatable {
        var so3_: SO3d
        /// translation_ (C++ code that writes T.translation() writes this).
        var t: Vector3d

        /// SE3(): identity.
        init() { so3_ = SO3d(); t = Vector3d(repeating: 0) }
        /// SE3(Matrix3 R, Point t): so3_(R) (no normalisation).
        init(_ R: Matrix3d, _ t: Vector3d) { so3_ = SO3d(R); self.t = t }
        /// SE3(Quaternion q, Point t): so3_(q) (normalises).
        init(_ q: Quaterniond, _ t: Vector3d) { so3_ = SO3d(q); self.t = t }
        /// SE3(SO3 so3, Point t)
        init(_ so3: SO3d, _ t: Vector3d) { self.so3_ = so3; self.t = t }
        /// SE3(Matrix4 T): so3_(T.topLeftCorner<3,3>()), translation_(T.block<3,1>(0,3)).
        init(_ T: Matrix4d) { so3_ = SO3d(T.topLeft3x3()); t = T.topRight3x1() }

        func translation() -> Vector3d { t }
        func so3() -> SO3d { so3_ }
        func rotationMatrix() -> Matrix3d { so3_.matrix() }
        func unit_quaternion() -> Quaterniond { so3_.q }
        /// SE3Base::inverse(): invR = so3().inverse(); SE3(invR, invR * (translation() * Scalar(-1)))
        func inverse() -> SE3d {
            let invR = so3_.inverse()
            return SE3d(invR, invR * (t * Double(-1)))
        }
        /// SE3Base::matrix(): 4x4 homogeneous.
        func matrix() -> Matrix4d { Matrix4d(R: rotationMatrix(), t: t) }
        /// SE3Base::matrix3x4(): [R t].
        func matrix3x4() -> Matrix34d {
            let R = rotationMatrix()
            return Matrix34d(R[0], R[1], R[2], t)
        }
        /// SE3Base::log(): 6 values (upsilon, omega).
        func log() -> [Double] {
            let omega_and_theta = so3_.logAndTheta()
            let theta = omega_and_theta.theta
            let omega = omega_and_theta.tangent
            let Omega = SO3d.hat(omega)
            let V_inv: Matrix3d
            if abs(theta) < Sophus.epsilond {
                // Eigen evaluates c * (Omega * Omega) as (c * Omega) * Omega
                V_inv = Matrix3d.identity - Double(0.5) * Omega + lieMatMul(Double(1.0 / 12.0) * Omega, Omega)
            } else {
                let half_theta = Double(0.5) * theta
                let coeff: Double = (Double(1) - theta * cos(half_theta) / (Double(2) * sin(half_theta))) / (theta * theta)
                V_inv = Matrix3d.identity - Double(0.5) * Omega + lieMatMul(coeff * Omega, Omega)
            }
            let upsilon = lieMatMul(V_inv, t)
            return [upsilon.x, upsilon.y, upsilon.z, omega.x, omega.y, omega.z]
        }
        /// SE3Base::operator*: SE3(so3() * other.so3(), translation() + so3() * other.translation())
        static func * (a: SE3d, b: SE3d) -> SE3d {
            SE3d(a.so3_ * b.so3_, a.t + a.so3_ * b.t)
        }
        /// SE3Base::operator*(Point): so3() * p + translation()
        static func * (a: SE3d, p: Vector3d) -> Vector3d { a.so3_ * p + a.t }
        /// SE3Base::cast<Float>(): SE3<Float>(so3().cast<Float>(), translation().cast<Float>())
        func toFloat() -> SE3f { SE3f(so3_.toFloat(), Vector3f(t)) }
    }
}

// MARK: - RxSO3 and Sim3

extension Sophus {
    /// Sophus::RxSO3f: quaternion_ with squaredNorm() == scale.
    struct RxSO3f: Equatable {
        var quaternion: Quaternionf
        /// RxSO3(): identity.
        init() { quaternion = Quaternionf() }
        /// RxSO3(Eigen::QuaternionBase const&): stored as is (no normalisation).
        init(_ quat: Quaternionf) { quaternion = quat }
        /// RxSO3(Scalar scale, Transformation R): quaternion_(R); coeffs() *= sqrt(scale).
        init(_ scale: Float, _ R: Matrix3f) {
            quaternion = Quaternionf(R)
            let s = scale.squareRoot()
            quaternion.x *= s; quaternion.y *= s; quaternion.z *= s; quaternion.w *= s
        }
        /// RxSO3Base::scale(): quaternion().squaredNorm()
        func scale() -> Float { quaternion.squaredNorm() }
        /// RxSO3Base::rotationMatrix(): normalised copy of the quaternion, toRotationMatrix().
        func rotationMatrix() -> Matrix3f {
            var norm_quad = quaternion
            norm_quad.normalize()
            return norm_quad.toRotationMatrix()
        }
        /// RxSO3Base::so3(): SO3(quaternion()) (normalises).
        func so3() -> SO3f { SO3f(quaternion) }
        /// RxSO3Base::inverse(): RxSO3(quaternion().inverse())
        func inverse() -> RxSO3f { RxSO3f(quaternion.inverse()) }
        /// RxSO3Base::operator*: quaternion product, with saturation of tiny scales.
        static func * (a: RxSO3f, b: RxSO3f) -> RxSO3f {
            var result_quaternion = a.quaternion * b.quaternion
            let scale = result_quaternion.squaredNorm()
            if scale < Sophus.epsilonf {
                result_quaternion.normalize()
                let s = Sophus.epsilonf.squareRoot()
                result_quaternion.x *= s; result_quaternion.y *= s
                result_quaternion.z *= s; result_quaternion.w *= s
            }
            return RxSO3f(result_quaternion)
        }
        /// RxSO3Base::operator*(Point): scale * p + (w * 2 vec x p + vec x (2 vec x p))
        static func * (a: RxSO3f, p: Vector3f) -> Vector3f {
            let q = a.quaternion
            let scale = q.squaredNorm()
            let v = q.vec
            var two_vec_cross_p = eigenCross(v, p)
            two_vec_cross_p += two_vec_cross_p
            return scale * p + (q.w * two_vec_cross_p + eigenCross(v, two_vec_cross_p))
        }
        /// cast<double>(): RxSO3<double>(quaternion().cast<double>())
        func toDouble() -> RxSO3d { RxSO3d(quaternion.toDouble()) }
    }

    /// Sophus::RxSO3d
    struct RxSO3d: Equatable {
        var quaternion: Quaterniond
        init() { quaternion = Quaterniond() }
        init(_ quat: Quaterniond) { quaternion = quat }
        init(_ scale: Double, _ R: Matrix3d) {
            quaternion = Quaterniond(R)
            let s = scale.squareRoot()
            quaternion.x *= s; quaternion.y *= s; quaternion.z *= s; quaternion.w *= s
        }
        func scale() -> Double { quaternion.squaredNorm() }
        func rotationMatrix() -> Matrix3d {
            var norm_quad = quaternion
            norm_quad.normalize()
            return norm_quad.toRotationMatrix()
        }
        func so3() -> SO3d { SO3d(quaternion) }
        func inverse() -> RxSO3d { RxSO3d(quaternion.inverse()) }
        static func * (a: RxSO3d, b: RxSO3d) -> RxSO3d {
            var result_quaternion = a.quaternion * b.quaternion
            let scale = result_quaternion.squaredNorm()
            if scale < Sophus.epsilond {
                result_quaternion.normalize()
                let s = Sophus.epsilond.squareRoot()
                result_quaternion.x *= s; result_quaternion.y *= s
                result_quaternion.z *= s; result_quaternion.w *= s
            }
            return RxSO3d(result_quaternion)
        }
        static func * (a: RxSO3d, p: Vector3d) -> Vector3d {
            let q = a.quaternion
            let scale = q.squaredNorm()
            let v = q.vec
            var two_vec_cross_p = eigenCross(v, p)
            two_vec_cross_p += two_vec_cross_p
            return scale * p + (q.w * two_vec_cross_p + eigenCross(v, two_vec_cross_p))
        }
        /// cast<float>(): RxSO3<float>(quaternion().cast<float>())
        func toFloat() -> RxSO3f { RxSO3f(quaternion.toFloat()) }
    }

    /// Sophus::Sim3f: rxso3_ and translation_.
    struct Sim3f: Equatable {
        var rxso3_: RxSO3f
        var t: Vector3f

        init() { rxso3_ = RxSO3f(); t = Vector3f(repeating: 0) }
        init(_ rxso3: RxSO3f, _ t: Vector3f) { self.rxso3_ = rxso3; self.t = t }
        /// Sim3(Quaternion q, Point t): rxso3_(q), i.e. the quaternion is kept as is and its
        /// squared norm is the scale (1 for a unit quaternion).
        init(_ q: Quaternionf, _ t: Vector3f) { rxso3_ = RxSO3f(q); self.t = t }

        func scale() -> Float { rxso3_.scale() }
        func rotationMatrix() -> Matrix3f { rxso3_.rotationMatrix() }
        func translation() -> Vector3f { t }
        /// Sim3Base::inverse(): invR = rxso3().inverse(); Sim3(invR, invR * (translation() * Scalar(-1)))
        func inverse() -> Sim3f {
            let invR = rxso3_.inverse()
            return Sim3f(invR, invR * (t * Float(-1)))
        }
        /// Sim3Base::operator*: Sim3(rxso3() * other.rxso3(), translation() + rxso3() * other.translation())
        static func * (a: Sim3f, b: Sim3f) -> Sim3f {
            Sim3f(a.rxso3_ * b.rxso3_, a.t + a.rxso3_ * b.t)
        }
        /// Sim3Base::operator*(Point): rxso3() * p + translation()  (s R p + t)
        static func * (a: Sim3f, p: Vector3f) -> Vector3f { a.rxso3_ * p + a.t }
    }
}
