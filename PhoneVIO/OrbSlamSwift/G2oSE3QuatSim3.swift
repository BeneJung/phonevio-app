//
//  G2oSE3QuatSim3.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  g2o's value types for rigid and similarity transforms as ORB-SLAM3 (commit 4452a3c) ships them:
//  g2o::SE3Quat (Thirdparty/g2o/g2o/types/se3quat.h: constructors, product, inverse, map, exp, log,
//  normalizeRotation) and g2o::Sim3 (sim3.h: constructors incl. the exponential map from a
//  7-vector, log, map, inverse, product, accessors).
//  Changes: the namespace g2o becomes the Swift enum `g2o` (declared here, extended by the solver
//  and g2o-types files). Vector6d / Vector7d arguments are [Double] of 6 / 7 values in g2o's order.
//  Header-only code, ported as is (double precision throughout). skew() and deltaR() of
//  se3_ops.hpp are provided as g2o.skew / g2o.deltaR. Sim3::log solves W x = t with Eigen's
//  PartialPivLU (3x3, ported); the matrix products are written as Eigen evaluates them (lieMatMul in
//  Sophus.swift), and scalar expressions that clang contracts (-ffp-contract=on) are fused. Checked
//  bit for bit against the C++ by scripts/oss_check/lie (as in the C++, SE3Quat::log and Sim3::log
//  return NaN for a rotation of exactly pi whose trace rounds below -1: acos of d < -1).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard.
//

import Foundation
import simd

/// namespace g2o
enum g2o {}

extension g2o {
    /// se3_ops.hpp skew(v)
    static func skew(_ v: Vector3d) -> Matrix3d {
        // m(0,1) = -v2, m(0,2) = v1, m(1,2) = -v0, m(1,0) = v2, m(2,0) = -v1, m(2,1) = v0
        Matrix3d(Vector3d(0, v.z, -v.y), Vector3d(-v.z, 0, v.x), Vector3d(v.y, -v.x, 0))
    }
    /// se3_ops.hpp deltaR(R)
    static func deltaR(_ R: Matrix3d) -> Vector3d {
        Vector3d(R[r: 2, c: 1] - R[r: 1, c: 2], R[r: 0, c: 2] - R[r: 2, c: 0], R[r: 1, c: 0] - R[r: 0, c: 1])
    }

    /// g2o::SE3Quat
    struct SE3Quat: Equatable {
        var _r: Quaterniond
        var _t: Vector3d

        /// SE3Quat(): identity.
        init() { _r = Quaterniond(); _t = Vector3d(repeating: 0) }
        /// SE3Quat(const Matrix3d& R, const Vector3d& t): _r = Quaterniond(R), normalizeRotation().
        init(_ R: Matrix3d, _ t: Vector3d) {
            _r = Quaterniond(R)
            _t = t
            normalizeRotation()
        }
        /// SE3Quat(const Quaterniond& q, const Vector3d& t): normalizeRotation().
        init(_ q: Quaterniond, _ t: Vector3d) {
            _r = q
            _t = t
            normalizeRotation()
        }

        func translation() -> Vector3d { _t }
        mutating func setTranslation(_ t: Vector3d) { _t = t }
        func rotation() -> Quaterniond { _r }
        mutating func setRotation(_ r: Quaterniond) { _r = r }

        /// SE3Quat::operator*(SE3Quat): result._t += _r * tr2._t; result._r *= tr2._r; normalizeRotation()
        static func * (a: SE3Quat, b: SE3Quat) -> SE3Quat {
            var result = a
            result._t += a._r * b._t
            result._r = result._r * b._r
            result.normalizeRotation()
            return result
        }
        /// SE3Quat::operator*(Vector3d): _t + _r * v
        static func * (a: SE3Quat, v: Vector3d) -> Vector3d { a._t + a._r * v }
        /// SE3Quat::inverse(): ret._r = _r.conjugate(); ret._t = ret._r * (_t * -1.)
        func inverse() -> SE3Quat {
            var ret = SE3Quat()
            ret._r = _r.conjugate()
            ret._t = ret._r * (_t * -1.0)
            return ret
        }
        /// map(xyz) = _r * xyz + _t
        func map(_ xyz: Vector3d) -> Vector3d { _r * xyz + _t }
        /// SE3Quat::log(): 6 values (omega, upsilon).
        func log() -> [Double] {
            let _R = _r.toRotationMatrix()
            let d = 0.5 * (_R[r: 0, c: 0] + _R[r: 1, c: 1] + _R[r: 2, c: 2] - 1)
            let omega: Vector3d
            let dR = g2o.deltaR(_R)
            let V_inv: Matrix3d
            if d > 0.99999 {
                omega = 0.5 * dR
                let Omega = g2o.skew(omega)
                // Eigen evaluates c * (Omega * Omega) as (c * Omega) * Omega
                V_inv = Matrix3d.identity - 0.5 * Omega + lieMatMul((1.0 / 12.0) * Omega, Omega)
            } else {
                let theta = acos(d)
                omega = (theta / (2 * (1.0).addingProduct(-d, d).squareRoot())) * dR
                let Omega = g2o.skew(omega)
                V_inv = Matrix3d.identity - 0.5 * Omega
                    + lieMatMul(((1 - theta / (2 * tan(theta / 2))) / (theta * theta)) * Omega, Omega)
            }
            let upsilon = lieMatMul(V_inv, _t)
            return [omega.x, omega.y, omega.z, upsilon.x, upsilon.y, upsilon.z]
        }
        /// SE3Quat::exp(update): update = (omega, upsilon), 6 values.
        static func exp(_ update: [Double]) -> SE3Quat {
            let omega = Vector3d(update[0], update[1], update[2])
            let upsilon = Vector3d(update[3], update[4], update[5])
            let theta = eigenNorm(omega)
            let Omega = g2o.skew(omega)
            let I = Matrix3d.identity
            let R: Matrix3d
            let V: Matrix3d
            if theta < 0.00001 {
                R = I + Omega + lieMatMul(Omega, Omega)
                V = R
            } else {
                let Omega2 = lieMatMul(Omega, Omega)
                R = I + (sin(theta) / theta) * Omega + ((1 - cos(theta)) / (theta * theta)) * Omega2
                V = I + ((1 - cos(theta)) / (theta * theta)) * Omega
                    + ((theta - sin(theta)) / pow(theta, 3)) * Omega2
            }
            return SE3Quat(Quaterniond(R), lieMatMul(V, upsilon))
        }
        /// SE3Quat::to_homogeneous_matrix()
        func to_homogeneous_matrix() -> Matrix4d { Matrix4d(R: _r.toRotationMatrix(), t: _t) }
        /// SE3Quat::normalizeRotation(): flip the sign if w < 0, then normalize.
        mutating func normalizeRotation() {
            if _r.w < 0 {
                _r.x *= -1; _r.y *= -1; _r.z *= -1; _r.w *= -1
            }
            _r.normalize()
        }
    }

    /// g2o::Sim3
    struct Sim3: Equatable {
        var r: Quaterniond
        var t: Vector3d
        var s: Double

        /// Sim3(): identity, scale 1.
        init() { r = Quaterniond(); t = Vector3d(repeating: 0); s = 1 }
        /// Sim3(const Quaterniond& r, const Vector3d& t, double s)
        init(_ r: Quaterniond, _ t: Vector3d, _ s: Double) { self.r = r; self.t = t; self.s = s }
        /// Sim3(const Matrix3d& R, const Vector3d& t, double s)
        init(_ R: Matrix3d, _ t: Vector3d, _ s: Double) { self.r = Quaterniond(R); self.t = t; self.s = s }
        /// Sim3(const Vector7d& update): the exponential map (omega, upsilon, sigma), 7 values.
        init(_ update: [Double]) {
            let omega = Vector3d(update[0], update[1], update[2])
            let upsilon = Vector3d(update[3], update[4], update[5])
            let sigma = update[6]
            let theta = eigenNorm(omega)
            let Omega = g2o.skew(omega)
            let s = Foundation.exp(sigma)
            let Omega2 = lieMatMul(Omega, Omega)
            let I = Matrix3d.identity
            let R: Matrix3d

            let eps = 0.00001
            let A: Double, B: Double, C: Double
            if abs(sigma) < eps {
                C = 1
                if theta < eps {
                    A = 1.0 / 2.0
                    B = 1.0 / 6.0
                    R = I + Omega + lieMatMul(Omega, Omega)
                } else {
                    let theta2 = theta * theta
                    A = (1 - cos(theta)) / theta2
                    B = (theta - sin(theta)) / (theta2 * theta)
                    R = I + (sin(theta) / theta) * Omega + ((1 - cos(theta)) / (theta * theta)) * Omega2
                }
            } else {
                C = (s - 1) / sigma
                if theta < eps {
                    let sigma2 = sigma * sigma
                    A = (1.0).addingProduct(sigma - 1, s) / sigma2
                    B = (((-sigma).addingProduct(0.5, sigma2) + 1) * s) / (sigma2 * sigma)
                    R = I + Omega + Omega2
                } else {
                    R = I + (sin(theta) / theta) * Omega + ((1 - cos(theta)) / (theta * theta)) * Omega2

                    let a = s * sin(theta)
                    let b = s * cos(theta)
                    let theta2 = theta * theta
                    let sigma2 = sigma * sigma

                    let c = theta2 + sigma2
                    A = (((1 - b) * theta).addingProduct(a, sigma)) / (theta * c)
                    B = (C - (((a * theta).addingProduct(b - 1, sigma)) / (c))) * 1.0 / (theta2)
                }
            }
            self.r = Quaterniond(R)
            self.s = s

            let W = A * Omega + B * Omega2 + C * I
            self.t = lieMatMul(W, upsilon)
        }

        func rotation() -> Quaterniond { r }
        func translation() -> Vector3d { t }
        func scale() -> Double { s }
        mutating func setScale(_ v: Double) { s = v }
        mutating func setRotation(_ q: Quaterniond) { r = q }
        mutating func setTranslation(_ v: Vector3d) { t = v }

        /// Sim3::map(xyz) = s * (r * xyz) + t
        func map(_ xyz: Vector3d) -> Vector3d { s * (r * xyz) + t }
        /// Sim3::log(): 7 values (omega, upsilon, sigma).
        func log() -> [Double] {
            let sigma = Foundation.log(s)

            let omega: Vector3d
            let R = r.toRotationMatrix()
            let d = 0.5 * (R[r: 0, c: 0] + R[r: 1, c: 1] + R[r: 2, c: 2] - 1)

            let Omega: Matrix3d

            let eps = 0.00001
            let I = Matrix3d.identity

            let A: Double, B: Double, C: Double
            if abs(sigma) < eps {
                C = 1
                if d > 1 - eps {
                    omega = 0.5 * g2o.deltaR(R)
                    Omega = g2o.skew(omega)
                    A = 1.0 / 2.0
                    B = 1.0 / 6.0
                } else {
                    let theta = acos(d)
                    let theta2 = theta * theta
                    omega = (theta / (2 * (1.0).addingProduct(-d, d).squareRoot())) * g2o.deltaR(R)
                    Omega = g2o.skew(omega)
                    A = (1 - cos(theta)) / theta2
                    B = (theta - sin(theta)) / (theta2 * theta)
                }
            } else {
                C = (s - 1) / sigma
                if d > 1 - eps {
                    let sigma2 = sigma * sigma
                    omega = 0.5 * g2o.deltaR(R)
                    Omega = g2o.skew(omega)
                    A = (1.0).addingProduct(sigma - 1, s) / (sigma2)
                    B = (((-sigma).addingProduct(0.5, sigma2) + 1) * s) / (sigma2 * sigma)
                } else {
                    let theta = acos(d)
                    omega = (theta / (2 * (1.0).addingProduct(-d, d).squareRoot())) * g2o.deltaR(R)
                    Omega = g2o.skew(omega)
                    let theta2 = theta * theta
                    let a = s * sin(theta)
                    let b = s * cos(theta)
                    let c = theta2.addingProduct(sigma, sigma)
                    A = (((1 - b) * theta).addingProduct(a, sigma)) / (theta * c)
                    B = (C - (((a * theta).addingProduct(b - 1, sigma)) / (c))) * 1.0 / (theta2)
                }
            }

            // A*Omega + B*Omega*Omega + C*I: B*Omega*Omega is (B*Omega)*Omega
            let W = A * Omega + lieMatMul(B * Omega, Omega) + C * I

            let upsilon = g2o.partialPivLUSolve3(W, t)

            return [omega.x, omega.y, omega.z, upsilon.x, upsilon.y, upsilon.z, sigma]
        }
        /// Sim3::inverse(): Sim3(r.conjugate(), r.conjugate()*((-1./s)*t), 1./s)
        func inverse() -> Sim3 {
            Sim3(r.conjugate(), r.conjugate() * ((-1.0 / s) * t), 1.0 / s)
        }
        /// Sim3::operator*: ret.r = r*other.r; ret.t = s*(r*other.t)+t; ret.s = s*other.s
        static func * (a: Sim3, b: Sim3) -> Sim3 {
            var ret = Sim3()
            ret.r = a.r * b.r
            ret.t = a.s * (a.r * b.t) + a.t
            ret.s = a.s * b.s
            return ret
        }
        /// Sim3::operator[] (0..3 the quaternion coefficients x y z w, 4..6 the translation, 7 the scale).
        subscript(_ i: Int) -> Double {
            get {
                if i < 4 {
                    switch i {
                    case 0: return r.x
                    case 1: return r.y
                    case 2: return r.z
                    default: return r.w
                    }
                }
                if i < 7 { return t[i - 4] }
                return s
            }
            set {
                if i < 4 {
                    switch i {
                    case 0: r.x = newValue
                    case 1: r.y = newValue
                    case 2: r.z = newValue
                    default: r.w = newValue
                    }
                } else if i < 7 {
                    t[i - 4] = newValue
                } else {
                    s = newValue
                }
            }
        }
    }

    /// Eigen's `Matrix3d::lu().solve(b)`: MatrixBase::lu() is PartialPivLU (partial pivoting by the
    /// largest |entry| of the column, first maximum; the sub-diagonal column is divided by the
    /// pivot; the trailing block is updated with an unfused outer product). The solve permutes b,
    /// then runs the unrolled unit-lower and upper substitutions with dot-product updates.
    static func partialPivLUSolve3(_ A: Matrix3d, _ b: Vector3d) -> Vector3d {
        var lu = [[Double]](repeating: [0, 0, 0], count: 3)   // lu[row][col]
        for i in 0..<3 { for j in 0..<3 { lu[i][j] = A[j][i] } }
        var trans = [0, 1, 2]
        for k in 0..<2 {
            var best = -1.0, row = k
            for i in k..<3 {
                let v = abs(lu[i][k])
                if v > best { best = v; row = i }
            }
            trans[k] = row
            if best != 0 {
                if k != row { lu.swapAt(k, row) }
                for i in (k + 1)..<3 { lu[i][k] /= lu[k][k] }
            }
            for j in (k + 1)..<3 {
                for i in (k + 1)..<3 { lu[i][j] -= lu[i][k] * lu[k][j] }
            }
        }
        var c = [b.x, b.y, b.z]
        // c = P * b: the row transpositions in increasing order
        for k in 0..<3 { c.swapAt(k, trans[k]) }
        // unit lower: x(i) -= sum_{j<i} L(i,j) x(j), the products summed in order
        c[1] -= lu[1][0] * c[0]
        c[2] -= lu[2][0] * c[0] + lu[2][1] * c[1]
        // upper
        c[2] /= lu[2][2]
        c[1] -= lu[1][2] * c[2]
        c[1] /= lu[1][1]
        c[0] -= lu[0][1] * c[1] + lu[0][2] * c[2]
        c[0] /= lu[0][0]
        return Vector3d(c[0], c[1], c[2])
    }
}
