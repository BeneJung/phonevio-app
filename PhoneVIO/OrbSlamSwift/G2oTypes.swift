//
//  G2oTypes.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's inertial optimisation types (src/G2oTypes.cc, include/G2oTypes.h,
//  commit 4452a3c): ImuCamPose (constructors from KeyFrame / Frame / Rwc twc, SetParam, Update,
//  UpdateW, Project, isDepthPositive), GDirection, the vertices VertexPose, VertexPose4DoF,
//  VertexVelocity, VertexGyroBias, VertexAccBias, VertexGDir, VertexScale, the edges EdgeMono,
//  EdgeMonoOnlyPose, EdgeInertial, EdgeInertialGS, EdgeGyroRW, EdgeAccRW, EdgePriorPoseImu,
//  EdgePriorAcc, EdgePriorGyro, Edge4DoF, ConstraintPoseImu, and the double-precision helpers
//  ExpSO3, LogSO3, RightJacobianSO3, InverseRightJacobianSO3, Skew, NormalizeRotation<double>.
//  Changes: the vertices / edges derive from this port's g2o.BaseVertex / g2o.Edge
//  (G2oCore.swift); _measurement is a stored property of each edge. Fixed-size Eigen matrices
//  that are only stored or multiplied stay simd (Matrix3d / Vector3d); the 9-, 15-, 24- and
//  27-dimensional ones are MatrixXd. Eigen's evaluation order is followed (PORTING.md §6): the
//  3x3 products are written out as Eigen 3.4 evaluates them on arm64 (g2oMulNN, g2oMulTN, g2oMulTT,
//  g2oMulTV: the lazy coefficient-based product, with the kernel Eigen picks for a plain or a
//  transposed operand), the 2x3 * 3x3 / 3x6 products of the projection Jacobians are fused
//  multiply-add chains over the two rows, and the GetHessian* products Jt * Info * J use DMatrix's
//  GEMM where Eigen's product_type_selector picks GEMM (sizes >= 20) and dedicated kernels where it
//  picks the lazy product (EdgeMonoOnlyPose, EdgeGyroRW, EdgeAccRW). NormalizeRotation<double>
//  is Eigen's two-sided JacobiSVD<Matrix3d> (private port, like IMU.NormalizeRotation for float)
//  followed by U * V^T. ImuCamPose::Update / UpdateW call NormalizeRotation and drop the result in
//  the C++ (the return value is not assigned), so the Swift code does not compute it; the iteration
//  counter `its` and the DR(0,2) = DR(1,2) = DR(2,0) = DR(2,1) = 0 reset are kept. EdgePriorAcc /
//  EdgePriorGyro keep upstream's +Identity Jacobian. The edges read the vertices' estimates as
//  upstream does (VPose->estimate().Project, a copy of the ImuCamPose per edge). The
//  multi-camera branches (mpCamera2, Trl) are in (see Stereo below). ConstraintPoseImu:
//  H = (H + H) / 2 is H (literal, no symmetrisation), then the eigen-decomposition of the lower
//  triangle with the bit-exact port of SelfAdjointEigenSolver<Matrix<double,15,15>> (DenseMatrix.swift
//  eigenSelfAdjointEigenFixed). EdgeInertial(GS): the 9x9 inverse of the preintegration covariance is
//  the bit-exact port of Matrix<double,9,9>::inverse() (PartialPivLU with the panel-split triangular
//  solves, eigenFixedInverse) and its eigen-decomposition SelfAdjointEigenSolver<Matrix<double,9,9>>.
//  V diag(eigs) V^T is evaluated as Eigen evaluates the aliased assignment: the GEMM of the transposed
//  product (g2oEigenRecompose). (Until the layer-3 integration these were LAPACK getrf / getri and
//  dsyevd, which left 1-ulp differences in the IMU bias of the tracking optimisations.)
//  Stereo (README.md E1, E2, E5): the second-camera block of ImuCamPose, ProjectStereo, EdgeStereo and
//  EdgeStereoOnlyPose (end of file). InvDepthPoint / VertexInvDepth (never used by ORB-SLAM3) are not ported.
//  stereoProjJac is @inline(never): inlined into linearizeOplus under -wmo, LLVM fused the negation
//  of -proj_jac with the fused multiply-add of proj_jac(2,2) into one FNMADD, which turns the C++'s
//  -0.0 into +0.0 in J point when proj_jac(2,2) is a zero (found by stereo_edges_check built -wmo).
//  Left out: read / write, and the Hessian accessors that no ORB-SLAM3 code calls
//  (EdgeMono::GetJacobian / GetHessian, EdgeInertial::GetHessianNoPose1, all GetHessian* of
//  EdgeInertialGS, EdgePriorPoseImu::GetHessianNoPose, EdgePriorAcc / EdgePriorGyro::GetHessian).
//  Verified against the C++ (scripts/oss_check/g2o-types, real camera and IMU of 8 recordings):
//  the helpers, ImuCamPose, every vertex's oplus, every edge's error, chi2, Jacobians and the
//  GetHessian* products bit-exact; the EdgeInertial(GS) information and the ConstraintPoseImu H
//  bit-exact as well since the layer-3 integration (642 9x9 cases, 42 of them the library's
//  EdgeInertial on real preintegrations, and 600 15x15 cases against Eigen 3.4.0). The stereo and
//  two-camera parts (E1, E2, E5): scripts/stereo_edges_check (random and border cases) and, on real
//  EuRoC / TUM-VI frames, scripts/oss_check/g2o-types (oracle_ext.cpp: ImuCamPose(Frame / KeyFrame)
//  with one and two cameras, ProjectStereo, EdgeStereo(OnlyPose), EdgeMono(OnlyPose) with cam_idx 1),
//  Swift built -wmo: bit-exact.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard.
//  Eigen (JacobiSVD<Matrix3d> in g2oJacobiSVD3d): MPL 2.0, Copyright (C) 2009-2010 Benoit Jacob.
//  Sophus (SO3::hat): MIT licence, Copyright (C) 2011-2017 Hauke Strasdat.
//

import Foundation
import simd

// MARK: - Eigen evaluation order helpers (internal; also used by OptimizableTypes.swift)

/// The skew-symmetric matrix W << 0.0, -z, y,  z, 0.0, -x,  -y, x, 0.0 (row by row).
@inline(__always) func g2oHat(_ x: Double, _ y: Double, _ z: Double) -> Matrix3d {
    return Matrix3d(Vector3d(0.0, z, -y), Vector3d(-z, 0.0, x), Vector3d(y, -x, 0.0))
}

/// `x*x+y*y+z*z` as clang compiles the C++ statement (-ffp-contract=on): fma(z, z, fma(x, x, y*y)).
@inline(__always) func g2oSumSq(_ x: Double, _ y: Double, _ z: Double) -> Double {
    return (y * y).addingProduct(x, x).addingProduct(z, z)
}

/// Column-wise element operations on simd matrices (element by element, exact).
@inline(__always) func g2oScale(_ M: Matrix3d, _ s: Double) -> Matrix3d { Matrix3d(M[0] * s, M[1] * s, M[2] * s) }
@inline(__always) func g2oDiv(_ M: Matrix3d, _ s: Double) -> Matrix3d { Matrix3d(M[0] / s, M[1] / s, M[2] / s) }
@inline(__always) func g2oAdd(_ A: Matrix3d, _ B: Matrix3d) -> Matrix3d { Matrix3d(A[0] + B[0], A[1] + B[1], A[2] + B[2]) }
@inline(__always) func g2oSub(_ A: Matrix3d, _ B: Matrix3d) -> Matrix3d { Matrix3d(A[0] - B[0], A[1] - B[1], A[2] - B[2]) }
/// Unary minus of an Eigen expression: every coefficient is negated (-0.0 stays a signed zero; Swift's
/// SIMD prefix minus is 0 - x and would turn 0.0 into +0.0).
@inline(__always) func g2oNegV(_ v: Vector3d) -> Vector3d { Vector3d(-v.x, -v.y, -v.z) }
@inline(__always) func g2oNeg(_ M: Matrix3d) -> Matrix3d { Matrix3d(g2oNegV(M[0]), g2oNegV(M[1]), g2oNegV(M[2])) }

/// A * B of two 3x3 double matrices: Eigen's lazy product, rows 0 and 1 as a 2-wide packet (a
/// multiply and two fused multiply-adds), row 2 scalar p0 + (p1 + p2). Same as lieMatMul.
@inline(__always) func g2oMulNN(_ a: Matrix3d, _ b: Matrix3d) -> Matrix3d { lieMatMul(a, b) }
/// A * v (3x3 * 3x1), same evaluation.
@inline(__always) func g2oMulNV(_ a: Matrix3d, _ v: Vector3d) -> Vector3d { lieMatMul(a, v) }

/// A^T * B: the transposed left operand is row-major, so there are no packets; each coefficient is
/// the redux of the products of two contiguous 3-vectors: (p0 + p1) + p2, without FMA.
@inline(__always) func g2oMulTN(_ a: Matrix3d, _ b: Matrix3d) -> Matrix3d {
    var c = Matrix3d()
    for j in 0..<3 {
        for i in 0..<3 {
            let p0 = a[i][0] * b[j][0]
            let p1 = a[i][1] * b[j][1]
            let p2 = a[i][2] * b[j][2]
            c[j][i] = (p0 + p1) + p2
        }
    }
    return c
}
/// A^T * v (3x3 transposed * 3x1): (p0 + p1) + p2, without FMA.
@inline(__always) func g2oMulTV(_ a: Matrix3d, _ v: Vector3d) -> Vector3d {
    var c = Vector3d()
    for i in 0..<3 {
        let p0 = a[i][0] * v[0]
        let p1 = a[i][1] * v[1]
        let p2 = a[i][2] * v[2]
        c[i] = (p0 + p1) + p2
    }
    return c
}
/// A^T * B^T: both operands row-major; the coefficient is the scalar redux p0 + (p1 + p2) (the row
/// of B^T is a strided column slice, so the product is not vectorizable), without FMA.
@inline(__always) func g2oMulTT(_ a: Matrix3d, _ b: Matrix3d) -> Matrix3d {
    var c = Matrix3d()
    for j in 0..<3 {
        for i in 0..<3 {
            // (A^T)(i,k) = A(k,i) = a[i][k]; (B^T)(k,j) = B(j,k) = b[k][j]
            let p0 = a[i][0] * b[0][j]
            let p1 = a[i][1] * b[1][j]
            let p2 = a[i][2] * b[2][j]
            c[j][i] = p0 + (p1 + p2)
        }
    }
    return c
}

/// (2x3) * (3x1 column) as Eigen's lazy product of a column-major 2-row lhs: one packet,
/// fma(a2, b2, fma(a1, b1, a0 * b0)).
@inline(__always) func g2oChain23(_ a: Matrix23d, _ i: Int, _ b0: Double, _ b1: Double, _ b2: Double) -> Double {
    return (a[0][i] * b0).addingProduct(a[1][i], b1).addingProduct(a[2][i], b2)
}
/// (2x3) * (3x3): result column j.
@inline(__always) func g2oMul23(_ a: Matrix23d, _ b: Matrix3d) -> Matrix23d {
    var r = Matrix23d()
    for j in 0..<3 {
        for i in 0..<2 { r[j][i] = g2oChain23(a, i, b[j][0], b[j][1], b[j][2]) }
    }
    return r
}
/// -J (the unary minus of an Eigen expression).
@inline(__always) func g2oNeg23(_ a: Matrix23d) -> Matrix23d {
    Matrix23d(Vector2d(-a[0].x, -a[0].y), Vector2d(-a[1].x, -a[1].y), Vector2d(-a[2].x, -a[2].y))
}

/// SE3deriv << 0, z, -y, 1, 0, 0,  -z, 0, x, 0, 1, 0,  y, -x, 0, 0, 0, 1 (Matrix<double,3,6>) as its
/// 6 columns.
@inline(__always) func g2oSE3Deriv(_ x: Double, _ y: Double, _ z: Double) -> (Vector3d, Vector3d, Vector3d, Vector3d, Vector3d, Vector3d) {
    return (Vector3d(0.0, -z, y), Vector3d(z, 0.0, -x), Vector3d(-y, x, 0.0),
            Vector3d(1.0, 0.0, 0.0), Vector3d(0.0, 1.0, 0.0), Vector3d(0.0, 0.0, 1.0))
}
/// out(2 x 6) = a(2x3) * SE3deriv (Eigen's lazy product, one packet per column).
@inline(__always) func g2oStoreMul23SE3(_ a: Matrix23d, _ x: Double, _ y: Double, _ z: Double, _ out: inout MatrixXd) {
    let s = g2oSE3Deriv(x, y, z)
    let cols = [s.0, s.1, s.2, s.3, s.4, s.5]
    for j in 0..<6 {
        for i in 0..<2 { out.data[j * 2 + i] = g2oChain23(a, i, cols[j][0], cols[j][1], cols[j][2]) }
    }
}
/// out(2 x 3) = a(2x3) * R (3x3).
@inline(__always) func g2oStoreMul23(_ a: Matrix23d, _ R: Matrix3d, _ out: inout MatrixXd) {
    let r = g2oMul23(a, R)
    for j in 0..<3 { for i in 0..<2 { out.data[j * 2 + i] = r[j][i] } }
}

/// Redux of the products q[0..<k] of two contiguous vectors, as Eigen's vectorized linear redux
/// (2-double packets summed as a recursive halving tree, then lane 0 + lane 1, then the odd last
/// product): (q0 + q1) + q2 for k = 3.
func g2oVecRedux(_ q: UnsafePointer<Double>, _ k: Int) -> Double {
    if k == 1 { return q[0] }
    let L = k / 2
    var res = g2o.eigenVecTree(q, 0, L, 0) + g2o.eigenVecTree(q, 0, L, 1)
    if k % 2 == 1 { res = res + q[k - 1] }
    return res
}

/// A^T * B for small fixed-size matrices (A is k x m, B is k x n, the lazy product with a
/// transposed left operand: no packets, every coefficient is the vectorized redux of two
/// contiguous columns).
func g2oMulTNSmall(_ A: MatrixXd, _ B: MatrixXd) -> MatrixXd {
    let k = A.rows, m = A.cols, n = B.cols
    var C = MatrixXd(m, n)
    var q = [Double](repeating: 0, count: k)
    for j in 0..<n {
        for i in 0..<m {
            for t in 0..<k { q[t] = A.data[i * k + t] * B.data[j * k + t] }
            C.data[j * m + i] = q.withUnsafeBufferPointer { g2oVecRedux($0.baseAddress!, k) }
        }
    }
    return C
}

/// A * B for small fixed-size matrices (A is m x p column-major, B is p x n): Eigen's lazy product,
/// rows in pairs as 2-double packets (a multiply and p - 1 fused multiply-adds), an odd last row as
/// the scalar redux (recursive halves) without FMA.
func g2oMulNNSmall(_ A: MatrixXd, _ B: MatrixXd) -> MatrixXd {
    let m = A.rows, p = A.cols, n = B.cols
    var C = MatrixXd(m, n)
    var q = [Double](repeating: 0, count: p)
    for j in 0..<n {
        let paired = m - m % 2
        for i in 0..<paired {
            var acc = A.data[i] * B.data[j * p]
            if p > 1 { for t in 1..<p { acc = acc.addingProduct(A.data[t * m + i], B.data[j * p + t]) } }
            C.data[j * m + i] = acc
        }
        if m % 2 == 1 {
            let i = m - 1
            for t in 0..<p { q[t] = A.data[t * m + i] * B.data[j * p + t] }
            C.data[j * m + i] = q.withUnsafeBufferPointer { g2o.eigenNovecTree($0.baseAddress!, 0, p) }
        }
    }
    return C
}

// MARK: - Helpers (G2oTypes.cc, double)

func ExpSO3(_ w: Vector3d) -> Matrix3d { ExpSO3(w.x, w.y, w.z) }
/// ExpSO3(x, y, z)
func ExpSO3(_ x: Double, _ y: Double, _ z: Double) -> Matrix3d {
    let d2 = g2oSumSq(x, y, z)
    let d = d2.squareRoot()
    let W = g2oHat(x, y, z)
    let I = Matrix3d.identity
    if d < 1e-5 {
        // Identity + W + 0.5*W*W   (0.5*W*W is (0.5*W)*W)
        let res = g2oAdd(g2oAdd(I, W), g2oMulNN(g2oScale(W, 0.5), W))
        return NormalizeRotation(res)
    } else {
        // Identity + W*sin(d)/d + W*W*(1.0-cos(d))/d2
        let sd = sin(d)
        let cd = cos(d)
        let A = g2oDiv(g2oScale(W, sd), d)
        let B = g2oDiv(g2oScale(g2oMulNN(W, W), 1.0 - cd), d2)
        let res = g2oAdd(g2oAdd(I, A), B)
        return NormalizeRotation(res)
    }
}
/// LogSO3
func LogSO3(_ R: Matrix3d) -> Vector3d {
    let tr = (R[0][0] + R[1][1]) + R[2][2]
    let w = Vector3d((R[1][2] - R[2][1]) / 2, (R[2][0] - R[0][2]) / 2, (R[0][1] - R[1][0]) / 2)
    let costheta = (tr - 1.0) * 0.5
    if costheta > 1 || costheta < -1 {
        return w
    }
    let theta = acos(costheta)
    let s = sin(theta)
    if abs(s) < 1e-5 {
        return w
    } else {
        return Vector3d((theta * w.x) / s, (theta * w.y) / s, (theta * w.z) / s)
    }
}
func InverseRightJacobianSO3(_ v: Vector3d) -> Matrix3d { InverseRightJacobianSO3(v.x, v.y, v.z) }
/// InverseRightJacobianSO3(x, y, z)
func InverseRightJacobianSO3(_ x: Double, _ y: Double, _ z: Double) -> Matrix3d {
    let d2 = g2oSumSq(x, y, z)
    let d = d2.squareRoot()
    let W = g2oHat(x, y, z)
    if d < 1e-5 {
        return Matrix3d.identity
    } else {
        // Identity + W/2 + W*W*(1.0/d2 - (1.0+cos(d))/(2.0*d*sin(d)))
        let k = 1.0 / d2 - (1.0 + cos(d)) / (2.0 * d * sin(d))
        return g2oAdd(g2oAdd(Matrix3d.identity, g2oDiv(W, 2)), g2oScale(g2oMulNN(W, W), k))
    }
}
func RightJacobianSO3(_ v: Vector3d) -> Matrix3d { RightJacobianSO3(v.x, v.y, v.z) }
/// RightJacobianSO3(x, y, z)
func RightJacobianSO3(_ x: Double, _ y: Double, _ z: Double) -> Matrix3d {
    let d2 = g2oSumSq(x, y, z)
    let d = d2.squareRoot()
    let W = g2oHat(x, y, z)
    if d < 1e-5 {
        return Matrix3d.identity
    } else {
        // Identity - W*(1.0-cos(d))/d2 + W*W*(d-sin(d))/(d2*d)
        return g2oAdd(g2oSub(Matrix3d.identity, g2oDiv(g2oScale(W, 1.0 - cos(d)), d2)),
                      g2oDiv(g2oScale(g2oMulNN(W, W), d - sin(d)), d2 * d))
    }
}
/// Skew
func Skew(_ w: Vector3d) -> Matrix3d { g2oHat(w[0], w[1], w[2]) }
/// NormalizeRotation<double>: U * V^T of Eigen's JacobiSVD<Matrix3d> (ComputeFullU | ComputeFullV).
func NormalizeRotation(_ R: Matrix3d) -> Matrix3d {
    let (U, V) = g2oJacobiSVD3d(R)
    return g2oMulNN(U, V.transpose)
}

// MARK: - Eigen::JacobiSVD<Matrix3d> (private port, as imuJacobiSVD3f of ImuTypes.swift)

/// Eigen::JacobiRotation<double>
private struct G2oJacobiRotation {
    var c: Double
    var s: Double
    /// transpose()
    func transpose() -> G2oJacobiRotation { G2oJacobiRotation(c: c, s: -s) }
    /// operator*: m_c * other.m_c - m_s * other.m_s and m_c * other.m_s + m_s * other.m_c, contracted
    /// by clang to fma(a, b, -(c * d)) and fma(a, b, c * d)
    func mul(_ other: G2oJacobiRotation) -> G2oJacobiRotation {
        return G2oJacobiRotation(c: (-(s * other.s)).addingProduct(c, other.c),
                                 s: (s * other.c).addingProduct(c, other.s))
    }
    /// makeJacobi(x, y, z)
    static func makeJacobi(_ x: Double, _ y: Double, _ z: Double) -> G2oJacobiRotation {
        let deno = 2 * abs(y)
        if deno < Double.leastNormalMagnitude {
            return G2oJacobiRotation(c: 1, s: 0)
        }
        let tau = (x - z) / deno
        let w = (tau * tau + 1).squareRoot()
        var t: Double
        if tau > 0 {
            t = 1 / (tau + w)
        } else {
            t = 1 / (tau - w)
        }
        let sign_t: Double = t > 0 ? 1 : -1
        let n = 1 / (t * t + 1).squareRoot()
        let s = -sign_t * (y / abs(y)) * abs(t) * n
        return G2oJacobiRotation(c: n, s: s)
    }
}

/// apply_rotation_in_the_plane on two entries (scalar path; a 3-element column of a double 3x3 is
/// not packet-accessible): x' = c x + s y, y' = -s x + c y, contracted to fma(c, xi, s*yi) and
/// fma(-s, xi, c*yi); the early return for the identity rotation is Eigen's.
@inline(__always) private func g2oRotate(_ x: inout Double, _ y: inout Double, _ j: G2oJacobiRotation) {
    if j.c == 1 && j.s == 0 { return }
    let xi = x
    let yi = y
    x = (j.s * yi).addingProduct(j.c, xi)
    y = (j.c * yi).addingProduct(-j.s, xi)
}

/// internal::real_2x2_jacobi_svd for the 2x2 block (p, q) of W (3x3, element (r, c) is W[r][c]).
private func g2oReal2x2JacobiSVD(_ W: [[Double]], _ p: Int, _ q: Int) -> (left: G2oJacobiRotation, right: G2oJacobiRotation) {
    var m = [[W[p][p], W[p][q]], [W[q][p], W[q][q]]]
    var rot1 = G2oJacobiRotation(c: 1, s: 0)
    let t = m[0][0] + m[1][1]
    let d = m[1][0] - m[0][1]
    if abs(d) < Double.leastNormalMagnitude {
        rot1.s = 0
        rot1.c = 1
    } else {
        let u = t / d
        let tmp = (1 + u * u).squareRoot()
        rot1.s = 1 / tmp
        rot1.c = u / tmp
    }
    // m.applyOnTheLeft(0, 1, rot1)
    for i in 0..<2 {
        var x = m[0][i], y = m[1][i]
        g2oRotate(&x, &y, rot1)
        m[0][i] = x; m[1][i] = y
    }
    let j_right = G2oJacobiRotation.makeJacobi(m[0][0], m[0][1], m[1][1])
    let j_left = rot1.mul(j_right.transpose())
    return (j_left, j_right)
}

/// Eigen::JacobiSVD<Eigen::Matrix3d>(R, ComputeFullU | ComputeFullV): U and V (matrixU(),
/// matrixV()) after the singular values have been sorted in descending order.
private func g2oJacobiSVD3d(_ R: Matrix3d) -> (U: Matrix3d, V: Matrix3d) {
    let precision: Double = 2 * Double.ulpOfOne
    let considerAsZero = Double.leastNormalMagnitude

    var scale: Double = 0
    for r in 0..<3 { for c in 0..<3 {
        let a = abs(R[c][r])
        if a.isNaN { scale = a } else if !scale.isNaN && a > scale { scale = a }
    } }
    if !scale.isFinite {
        // m_info = InvalidInput: Eigen leaves U and V uninitialised.
        return (Matrix3d.identity, Matrix3d.identity)
    }
    if scale == 0 { scale = 1 }

    var W = [[Double]](repeating: [Double](repeating: 0, count: 3), count: 3)
    for r in 0..<3 { for c in 0..<3 { W[r][c] = R[c][r] / scale } }
    var U = Matrix3d.identity
    var V = Matrix3d.identity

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
                    let (j_left, j_right) = g2oReal2x2JacobiSVD(W, p, q)

                    // m_workMatrix.applyOnTheLeft(p, q, j_left): rows p and q
                    for i in 0..<3 {
                        var x = W[p][i], y = W[q][i]
                        g2oRotate(&x, &y, j_left)
                        W[p][i] = x; W[q][i] = y
                    }
                    // m_matrixU.applyOnTheRight(p, q, j_left.transpose()): columns p and q
                    for i in 0..<3 {
                        var x = U[p][i], y = U[q][i]
                        g2oRotate(&x, &y, j_left)
                        U[p][i] = x; U[q][i] = y
                    }
                    // m_workMatrix.applyOnTheRight(p, q, j_right): columns p and q with j_right.transpose()
                    let jr = j_right.transpose()
                    for i in 0..<3 {
                        var x = W[i][p], y = W[i][q]
                        g2oRotate(&x, &y, jr)
                        W[i][p] = x; W[i][q] = y
                    }
                    for i in 0..<3 {
                        var x = V[p][i], y = V[q][i]
                        g2oRotate(&x, &y, jr)
                        V[p][i] = x; V[q][i] = y
                    }

                    // keep track of the largest diagonal coefficient
                    maxDiagEntry = max(maxDiagEntry, max(abs(W[p][p]), abs(W[q][q])))
                }
            }
        }
    }

    // step 3: make the singular values positive (flip the columns of U)
    var sv = [Double](repeating: 0, count: 3)
    for i in 0..<3 {
        let a = W[i][i]
        sv[i] = abs(a)
        if a < 0 { U[i] = g2oNegV(U[i]) }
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

// MARK: - ImuCamPose

struct ImuCamPose {
    // For IMU
    var Rwb = Matrix3d.identity
    var twb = Vector3d(repeating: 0)
    // For set of cameras (one for monocular)
    var Rcw: [Matrix3d] = []
    var tcw: [Vector3d] = []
    var Rcb: [Matrix3d] = [], Rbc: [Matrix3d] = []
    var tcb: [Vector3d] = [], tbc: [Vector3d] = []
    var bf: Double = 0
    /// pCamera[0] = pKF->mpCamera: the C++ copies the pointer even if it is null (size 1 either way,
    /// the Update loops run over it); only Project / projectJac dereference it.
    var pCamera: [GeometricCamera?] = []
    // For posegraph 4DoF
    var Rwb0 = Matrix3d.identity
    var DR = Matrix3d.identity
    var its: Int = 0

    init() {}

    /// ImuCamPose::ImuCamPose(KeyFrame*) (one camera, two with mpCamera2)
    init(_ pKF: KeyFrame) {
        // Load IMU pose
        twb = Vector3d(pKF.GetImuPosition())
        Rwb = pKF.GetImuRotation().toDouble()

        // Left camera
        Rcw = [pKF.GetRotation().toDouble()]
        tcw = [Vector3d(pKF.GetTranslation())]
        Rcb = [pKF.mImuCalib.mTcb.rotationMatrix().toDouble()]
        tcb = [Vector3d(pKF.mImuCalib.mTcb.translation())]
        Rbc = [Rcb[0].transpose]
        tbc = [Vector3d(pKF.mImuCalib.mTbc.translation())]
        pCamera = [pKF.mpCamera]
        bf = Double(pKF.mbf)

        // Right camera (two-camera rigs): the `if(num_cams>1)` block
        if let c2 = pKF.mpCamera2 {
            imuCamPoseAddCamera2(&self, pKF.GetRelativePoseTrl(), c2)
        }

        // For posegraph 4DoF
        Rwb0 = Rwb
        DR = Matrix3d.identity
    }

    /// ImuCamPose::ImuCamPose(Frame*) (one camera, two with mpCamera2)
    init(_ pF: Frame) {
        // Load IMU pose
        twb = Vector3d(pF.GetImuPosition())
        Rwb = pF.GetImuRotation().toDouble()

        // Left camera
        tcw = [Vector3d(pF.GetPose().translation())]
        Rcw = [pF.GetPose().rotationMatrix().toDouble()]
        tcb = [Vector3d(pF.mImuCalib.mTcb.translation())]
        Rcb = [pF.mImuCalib.mTcb.rotationMatrix().toDouble()]
        Rbc = [Rcb[0].transpose]
        tbc = [Vector3d(pF.mImuCalib.mTbc.translation())]
        pCamera = [pF.mpCamera]
        bf = Double(pF.mbf)

        // Right camera (two-camera rigs): the `if(num_cams>1)` block
        if let c2 = pF.mpCamera2 {
            imuCamPoseAddCamera2(&self, pF.GetRelativePoseTrl(), c2)
        }

        // For posegraph 4DoF
        Rwb0 = Rwb
        DR = Matrix3d.identity
    }

    /// ImuCamPose::ImuCamPose(Rwc, twc, KeyFrame*): only for the posegraph, one camera.
    init(_ Rwc: Matrix3d, _ twc: Vector3d, _ pKF: KeyFrame) {
        tcb = [Vector3d(pKF.mImuCalib.mTcb.translation())]
        Rcb = [pKF.mImuCalib.mTcb.rotationMatrix().toDouble()]
        Rbc = [Rcb[0].transpose]
        tbc = [Vector3d(pKF.mImuCalib.mTbc.translation())]
        twb = g2oMulNV(Rwc, tcb[0]) + twc
        Rwb = g2oMulNN(Rwc, Rcb[0])
        Rcw = [Rwc.transpose]
        tcw = [g2oMulNV(g2oNeg(Rcw[0]), twc)]
        pCamera = [pKF.mpCamera]
        bf = Double(pKF.mbf)

        // For posegraph 4DoF
        Rwb0 = Rwb
        DR = Matrix3d.identity
    }

    /// ImuCamPose::SetParam
    mutating func SetParam(_ Rcw: [Matrix3d], _ tcw: [Vector3d], _ Rbc: [Matrix3d], _ tbc: [Vector3d], _ bf: Double) {
        self.Rbc = Rbc
        self.tbc = tbc
        self.Rcw = Rcw
        self.tcw = tcw
        let num_cams = Rbc.count
        Rcb = [Matrix3d](repeating: Matrix3d.zero, count: num_cams)
        tcb = [Vector3d](repeating: Vector3d(repeating: 0), count: num_cams)

        for i in 0..<tcb.count {
            Rcb[i] = Rbc[i].transpose
            tcb[i] = g2oMulNV(g2oNeg(Rcb[i]), tbc[i])
        }
        Rwb = g2oMulTN(Rcw[0], Rcb[0])
        twb = g2oMulTV(Rcw[0], tcb[0] - tcw[0])

        self.bf = bf
    }

    /// ImuCamPose::Update: update in the IMU reference (6 values).
    mutating func Update(_ pu: UnsafePointer<Double>) {
        let ur = Vector3d(pu[0], pu[1], pu[2])
        let ut = Vector3d(pu[3], pu[4], pu[5])

        // Update body pose
        twb = twb + g2oMulNV(Rwb, ut)
        Rwb = g2oMulNN(Rwb, ExpSO3(ur))

        // Normalize rotation after 5 updates: the C++ calls NormalizeRotation(Rwb) and drops the
        // returned matrix, so Rwb is not changed; only the counter is kept.
        its += 1
        if its >= 3 {
            its = 0
        }

        // Update camera poses
        let Rbw = Rwb.transpose
        let tbw = g2oMulNV(g2oNeg(Rbw), twb)

        for i in 0..<pCamera.count {
            Rcw[i] = g2oMulNN(Rcb[i], Rbw)
            tcw[i] = g2oMulNV(Rcb[i], tbw) + tcb[i]
        }
    }

    /// ImuCamPose::UpdateW: update in the world reference (6 values).
    mutating func UpdateW(_ pu: UnsafePointer<Double>) {
        let ur = Vector3d(pu[0], pu[1], pu[2])
        let ut = Vector3d(pu[3], pu[4], pu[5])

        let dR = ExpSO3(ur)
        DR = g2oMulNN(dR, DR)
        Rwb = g2oMulNN(DR, Rwb0)
        // Update body pose
        twb = twb + ut

        // Normalize rotation after 5 updates (NormalizeRotation(DR) has no effect: its result is dropped)
        its += 1
        if its >= 5 {
            DR[2][0] = 0.0   // DR(0,2)
            DR[2][1] = 0.0   // DR(1,2)
            DR[0][2] = 0.0   // DR(2,0)
            DR[1][2] = 0.0   // DR(2,1)
            its = 0
        }

        // Update camera pose
        let Rbw = Rwb.transpose
        let tbw = g2oMulNV(g2oNeg(Rbw), twb)

        for i in 0..<pCamera.count {
            Rcw[i] = g2oMulNN(Rcb[i], Rbw)
            tcw[i] = g2oMulNV(Rcb[i], tbw) + tcb[i]
        }
    }

    /// ImuCamPose::Project (Mono)
    func Project(_ Xw: Vector3d, _ cam_idx: Int = 0) -> Vector2d {
        let Xc = g2oMulNV(Rcw[cam_idx], Xw) + tcw[cam_idx]
        return pCamera[cam_idx]!.project(Xc)
    }

    /// ImuCamPose::isDepthPositive: (Rcw.row(2) * Xw + tcw(2)) > 0.0
    func isDepthPositive(_ Xw: Vector3d, _ cam_idx: Int = 0) -> Bool {
        let R = Rcw[cam_idx]
        // the 1x3 * 3x1 inner product: scalar redux p0 + (p1 + p2) (a row of a column-major matrix is strided)
        let p0 = R[0][2] * Xw[0]
        let p1 = R[1][2] * Xw[1]
        let p2 = R[2][2] * Xw[2]
        return (p0 + (p1 + p2)) + tcw[cam_idx][2] > 0.0
    }

    /// ImuCamPose::ProjectStereo: (u, v) of camera cam_idx and the virtual right coordinate u - bf / z.
    func ProjectStereo(_ Xw: Vector3d, _ cam_idx: Int = 0) -> Vector3d {
        let Pc = g2oMulNV(Rcw[cam_idx], Xw) + tcw[cam_idx]
        let invZ = 1 / Pc[2]
        let uv = pCamera[cam_idx]!.project(Pc)
        // pc(2) = pc(0) - bf*invZ (contracted)
        return Vector3d(uv.x, uv.y, uv.x.addingProduct(-bf, invZ))
    }
}

/// Second-camera block of the ImuCamPose constructors (a free function: used by init(KeyFrame) / init(Frame) above).

/// The `if(num_cams>1)` block of ImuCamPose::ImuCamPose(KeyFrame*) / ImuCamPose(Frame*):
///   Trl = pKF->GetRelativePoseTrl().matrix().cast<double>();
///   Rcw[1] = Trl.block<3,3>(0,0) * Rcw[0];  tcw[1] = Trl.block<3,3>(0,0) * tcw[0] + Trl.block<3,1>(0,3);
///   tcb[1] = Trl.block<3,3>(0,0) * tcb[0] + Trl.block<3,1>(0,3);  Rcb[1] = Trl.block<3,3>(0,0) * Rcb[0];
///   Rbc[1] = Rcb[1].transpose();  tbc[1] = -Rbc[1] * tcb[1];  pCamera[1] = mpCamera2;
func imuCamPoseAddCamera2(_ pose: inout ImuCamPose, _ TrlSE3: Sophus.SE3f, _ pCamera2: GeometricCamera?) {
    precondition(pose.Rcw.count == 1, "imuCamPoseAddCamera2: the pose must hold camera 0 only")
    let Trl = TrlSE3.matrix().toDouble()
    let R = Trl.topLeft3x3()
    let t = Trl.topRight3x1()
    let Rcw1 = g2oMulNN(R, pose.Rcw[0])
    let tcw1 = g2oMulNV(R, pose.tcw[0]) + t
    let tcb1 = g2oMulNV(R, pose.tcb[0]) + t
    let Rcb1 = g2oMulNN(R, pose.Rcb[0])
    let Rbc1 = Rcb1.transpose
    let tbc1 = g2oMulNV(g2oNeg(Rbc1), tcb1)
    pose.Rcw.append(Rcw1)
    pose.tcw.append(tcw1)
    pose.tcb.append(tcb1)
    pose.Rcb.append(Rcb1)
    pose.Rbc.append(Rbc1)
    pose.tbc.append(tbc1)
    pose.pCamera.append(pCamera2)
}

struct GDirection {
    var Rwg = Matrix3d.identity
    var Rgw = Matrix3d.identity
    var its: Int = 0
    init() {}
    init(_ pRwg: Matrix3d) { Rwg = pRwg }
    /// GDirection::Update: Rwg = Rwg * ExpSO3(pu[0], pu[1], 0.0)
    mutating func Update(_ pu: UnsafePointer<Double>) { Rwg = g2oMulNN(Rwg, ExpSO3(pu[0], pu[1], 0.0)) }
}

// MARK: - Vertices

/// VertexPose: optimizable parameters are the IMU pose.
final class VertexPose: g2o.BaseVertex<ImuCamPose> {
    init() { super.init(dimension: 6, estimate: ImuCamPose()) }
    convenience init(_ pKF: KeyFrame) { self.init(); setEstimate(ImuCamPose(pKF)) }
    convenience init(_ pF: Frame) { self.init(); setEstimate(ImuCamPose(pF)) }
    /// VertexPose::oplusImpl
    override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
        _estimate.Update(update)
        updateCache()
    }
}

/// VertexPose4DoF: translation and yaw are the only optimizable variables.
final class VertexPose4DoF: g2o.BaseVertex<ImuCamPose> {
    init() { super.init(dimension: 4, estimate: ImuCamPose()) }
    convenience init(_ pKF: KeyFrame) { self.init(); setEstimate(ImuCamPose(pKF)) }
    convenience init(_ pF: Frame) { self.init(); setEstimate(ImuCamPose(pF)) }
    convenience init(_ Rwc: Matrix3d, _ twc: Vector3d, _ pKF: KeyFrame) { self.init(); setEstimate(ImuCamPose(Rwc, twc, pKF)) }
    /// VertexPose4DoF::oplusImpl: update6DoF = (0, 0, u0, u1, u2, u3), UpdateW.
    override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
        var update6DoF: [Double] = [0, 0, update[0], update[1], update[2], update[3]]
        update6DoF.withUnsafeMutableBufferPointer { _estimate.UpdateW(UnsafePointer($0.baseAddress!)) }
        updateCache()
    }
}

final class VertexVelocity: g2o.BaseVertex<Vector3d> {
    init() { super.init(dimension: 3, estimate: Vector3d(repeating: 0)) }
    /// VertexVelocity::VertexVelocity(KeyFrame*)
    convenience init(_ pKF: KeyFrame) { self.init(); setEstimate(Vector3d(pKF.GetVelocity())) }
    /// VertexVelocity::VertexVelocity(Frame*)
    convenience init(_ pF: Frame) { self.init(); setEstimate(Vector3d(pF.GetVelocity())) }
    override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
        setEstimate(estimate() + Vector3d(update[0], update[1], update[2]))
    }
}

final class VertexGyroBias: g2o.BaseVertex<Vector3d> {
    init() { super.init(dimension: 3, estimate: Vector3d(repeating: 0)) }
    /// VertexGyroBias::VertexGyroBias(KeyFrame*)
    convenience init(_ pKF: KeyFrame) { self.init(); setEstimate(Vector3d(pKF.GetGyroBias())) }
    /// VertexGyroBias::VertexGyroBias(Frame*)
    convenience init(_ pF: Frame) {
        self.init()
        setEstimate(Vector3d(Double(pF.mImuBias.bwx), Double(pF.mImuBias.bwy), Double(pF.mImuBias.bwz)))
    }
    override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
        setEstimate(estimate() + Vector3d(update[0], update[1], update[2]))
    }
}

final class VertexAccBias: g2o.BaseVertex<Vector3d> {
    init() { super.init(dimension: 3, estimate: Vector3d(repeating: 0)) }
    /// VertexAccBias::VertexAccBias(KeyFrame*)
    convenience init(_ pKF: KeyFrame) { self.init(); setEstimate(Vector3d(pKF.GetAccBias())) }
    /// VertexAccBias::VertexAccBias(Frame*)
    convenience init(_ pF: Frame) {
        self.init()
        setEstimate(Vector3d(Double(pF.mImuBias.bax), Double(pF.mImuBias.bay), Double(pF.mImuBias.baz)))
    }
    override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
        setEstimate(estimate() + Vector3d(update[0], update[1], update[2]))
    }
}

/// Gravity direction vertex
final class VertexGDir: g2o.BaseVertex<GDirection> {
    init() { super.init(dimension: 2, estimate: GDirection()) }
    convenience init(_ pRwg: Matrix3d) { self.init(); setEstimate(GDirection(pRwg)) }
    override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
        _estimate.Update(update)
        updateCache()
    }
}

/// Scale vertex
final class VertexScale: g2o.BaseVertex<Double> {
    init() { super.init(dimension: 1, estimate: 1.0) }
    convenience init(_ ps: Double) { self.init(); setEstimate(ps) }
    override func setToOriginImpl() { setEstimate(1.0) }
    /// setEstimate(estimate() * exp(*update_))
    override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
        setEstimate(estimate() * Foundation.exp(update[0]))
    }
}

// MARK: - Edges

/// EdgeMono: BaseBinaryEdge<2, Vector2d, VertexSBAPointXYZ, VertexPose>
final class EdgeMono: g2o.Edge {
    var _measurement = Vector2d(repeating: 0)
    let cam_idx: Int
    init(_ cam_idx_: Int = 0) {
        cam_idx = cam_idx_
        super.init(dimension: 2, vertexCount: 2)
    }
    func setMeasurement(_ m: Vector2d) { _measurement = m }
    func measurement() -> Vector2d { _measurement }

    /// EdgeMono::computeError: _error = obs - VPose->estimate().Project(VPoint->estimate(), cam_idx)
    override func computeError() {
        let VPoint = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let VPose = unsafeDowncast(_vertices[1]!, to: VertexPose.self)
        let obs = _measurement
        let p = VPose._estimate.Project(VPoint._estimate, cam_idx)
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
    }

    /// EdgeMono::linearizeOplus
    override func linearizeOplus() {
        let VPose = unsafeDowncast(_vertices[1]!, to: VertexPose.self)
        let VPoint = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let est = VPose._estimate

        let Rcw = est.Rcw[cam_idx]
        let tcw = est.tcw[cam_idx]
        let Xc = g2oMulNV(Rcw, VPoint._estimate) + tcw
        let Xb = g2oMulNV(est.Rbc[cam_idx], Xc) + est.tbc[cam_idx]
        let Rcb = est.Rcb[cam_idx]

        let proj_jac = est.pCamera[cam_idx]!.projectJac(Xc)
        // _jacobianOplusXi = -proj_jac * Rcw;
        g2oStoreMul23(g2oNeg23(proj_jac), Rcw, &_jacobianOplus[0])

        // _jacobianOplusXj = proj_jac * Rcb * SE3deriv;
        g2oStoreMul23SE3(g2oMul23(proj_jac, Rcb), Xb.x, Xb.y, Xb.z, &_jacobianOplus[1])
    }

    /// EdgeMono::isDepthPositive
    func isDepthPositive() -> Bool {
        let VPoint = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let VPose = unsafeDowncast(_vertices[1]!, to: VertexPose.self)
        return VPose._estimate.isDepthPositive(VPoint._estimate, cam_idx)
    }
}

/// EdgeMonoOnlyPose: BaseUnaryEdge<2, Vector2d, VertexPose>
final class EdgeMonoOnlyPose: g2o.Edge {
    var _measurement = Vector2d(repeating: 0)
    let Xw: Vector3d
    let cam_idx: Int
    init(_ Xw_: Vector3f, _ cam_idx_: Int = 0) {
        Xw = Vector3d(Double(Xw_.x), Double(Xw_.y), Double(Xw_.z))
        cam_idx = cam_idx_
        super.init(dimension: 2, vertexCount: 1)
    }
    func setMeasurement(_ m: Vector2d) { _measurement = m }
    func measurement() -> Vector2d { _measurement }

    /// EdgeMonoOnlyPose::computeError: _error = obs - VPose->estimate().Project(Xw, cam_idx)
    override func computeError() {
        let VPose = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let obs = _measurement
        let p = VPose._estimate.Project(Xw, cam_idx)
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
    }

    /// EdgeMonoOnlyPose::linearizeOplus
    override func linearizeOplus() {
        let VPose = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let est = VPose._estimate

        let Rcw = est.Rcw[cam_idx]
        let tcw = est.tcw[cam_idx]
        let Xc = g2oMulNV(Rcw, Xw) + tcw
        let Xb = g2oMulNV(est.Rbc[cam_idx], Xc) + est.tbc[cam_idx]
        let Rcb = est.Rcb[cam_idx]

        let proj_jac = est.pCamera[cam_idx]!.projectJac(Xc)
        // _jacobianOplusXi = proj_jac * Rcb * SE3deriv;
        g2oStoreMul23SE3(g2oMul23(proj_jac, Rcb), Xb.x, Xb.y, Xb.z, &_jacobianOplus[0])
    }

    /// EdgeMonoOnlyPose::isDepthPositive
    func isDepthPositive() -> Bool {
        let VPose = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        return VPose._estimate.isDepthPositive(Xw, cam_idx)
    }

    /// EdgeMonoOnlyPose::GetHessian(): _jacobianOplusXi.transpose() * information() * _jacobianOplusXi (6 x 6).
    func GetHessian() -> MatrixXd {
        linearizeOplus()
        let J = _jacobianOplus[0]
        // (J^T * Info) * J: both products are coefficient based (6x2 * 2x2, 6x2 * 2x6, sums < 20)
        return g2oMulNNSmall(g2oMulTNSmall(J, information()), J)
    }
}

/// `M = es.eigenvectors() * eigs.asDiagonal() * es.eigenvectors().transpose()` assigned to an existing
/// fixed-size matrix, as EdgeInertial / ConstraintPoseImu write it (eigenvalues < 1e-12 set to 0 first).
/// The assignment assumes aliasing and evaluates the product into a temporary of the product's plain
/// type, which is row-major (the right factor is a transpose): Eigen's GEMM then runs on the transposed
/// problem, M^T = V * (V D)^T, so the rows and columns that GEBP handles in its edge kernels are
/// swapped compared with (V D) * V^T (measured: only the result of the transposed product is
/// bit-identical to the C++).
private func g2oEigenRecompose(_ es: SelfAdjointEigenResult<Double>) -> MatrixXd {
    let n = es.eigenvalues.count
    var eigs = es.eigenvalues
    for i in 0..<n where eigs[i] < 1e-12 { eigs[i] = 0 }
    var VD = es.eigenvectors
    for j in 0..<n { for i in 0..<n { VD.data[j * n + i] = es.eigenvectors.data[j * n + i] * eigs[j] } }
    return (es.eigenvectors * VD.transpose()).transpose()
}

/// Information matrix of the preintegration: the inverse of the 9x9 covariance block, symmetrised,
/// with the eigenvalues < 1e-12 set to 0 (shared by the EdgeInertial constructors). The inverse is
/// Eigen's `Matrix<double,9,9>::inverse()` (PartialPivLU, eigenFixedInverse) and the eigen-decomposition
/// `SelfAdjointEigenSolver<Matrix<double,9,9>>` (eigenSelfAdjointEigenFixed), both ported bit-exactly.
private func g2oInertialInfo(_ pInt: IMU.Preintegrated) -> MatrixXd {
    var Info = pInt.C.block(0, 0, 9, 9).toDouble().eigenFixedInverse()
    Info = (Info + Info.transpose()) / 2
    return g2oEigenRecompose(Info.eigenSelfAdjointEigenFixed())
}

/// EdgeInertial: BaseMultiEdge<9, Vector9d>; vertices VP1, VV1, VG1, VA1, VP2, VV2.
final class EdgeInertial: g2o.Edge {
    let JRg: Matrix3d, JVg: Matrix3d, JPg: Matrix3d
    let JVa: Matrix3d, JPa: Matrix3d
    let mpInt: IMU.Preintegrated
    let dt: Double
    var g = Vector3d(repeating: 0)

    /// EdgeInertial::EdgeInertial(IMU::Preintegrated*)
    init(_ pInt: IMU.Preintegrated) {
        JRg = pInt.JRg.toDouble()
        JVg = pInt.JVg.toDouble()
        JPg = pInt.JPg.toDouble()
        JVa = pInt.JVa.toDouble()
        JPa = pInt.JPa.toDouble()
        mpInt = pInt
        dt = Double(pInt.dT)
        // This edge links 6 vertices
        super.init(dimension: 9, vertexCount: 6)
        g = Vector3d(0, 0, Double(-IMU.GRAVITY_VALUE))
        setInformation(g2oInertialInfo(pInt))
    }

    /// EdgeInertial::computeError
    override func computeError() {
        let VP1 = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let VV1 = unsafeDowncast(_vertices[1]!, to: VertexVelocity.self)
        let VG1 = unsafeDowncast(_vertices[2]!, to: VertexGyroBias.self)
        let VA1 = unsafeDowncast(_vertices[3]!, to: VertexAccBias.self)
        let VP2 = unsafeDowncast(_vertices[4]!, to: VertexPose.self)
        let VV2 = unsafeDowncast(_vertices[5]!, to: VertexVelocity.self)
        let a = VA1._estimate, w = VG1._estimate
        let b1 = IMU.Bias(Float(a[0]), Float(a[1]), Float(a[2]), Float(w[0]), Float(w[1]), Float(w[2]))
        let dR = mpInt.GetDeltaRotation(b1).toDouble()
        let dV = Vector3d(mpInt.GetDeltaVelocity(b1))
        let dP = Vector3d(mpInt.GetDeltaPosition(b1))

        let Rwb1 = VP1._estimate.Rwb
        let Rwb2 = VP2._estimate.Rwb
        // LogSO3(dR.transpose()*VP1->estimate().Rwb.transpose()*VP2->estimate().Rwb)
        let er = LogSO3(g2oMulNN(g2oMulTT(dR, Rwb1), Rwb2))
        // VP1->estimate().Rwb.transpose()*(VV2->estimate() - VV1->estimate() - g*dt) - dV
        let ev = g2oMulTV(Rwb1, (VV2._estimate - VV1._estimate) - dt * g) - dV
        // VP1->estimate().Rwb.transpose()*(VP2->estimate().twb - VP1->estimate().twb
        //                                  - VV1->estimate()*dt - g*dt*dt/2) - dP
        let ep = g2oMulTV(Rwb1, ((VP2._estimate.twb - VP1._estimate.twb) - VV1._estimate * dt) - ((g * dt) * dt) / 2) - dP

        _error[0] = er.x; _error[1] = er.y; _error[2] = er.z
        _error[3] = ev.x; _error[4] = ev.y; _error[5] = ev.z
        _error[6] = ep.x; _error[7] = ep.y; _error[8] = ep.z
    }

    /// EdgeInertial::linearizeOplus
    override func linearizeOplus() {
        let VP1 = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let VV1 = unsafeDowncast(_vertices[1]!, to: VertexVelocity.self)
        let VG1 = unsafeDowncast(_vertices[2]!, to: VertexGyroBias.self)
        let VA1 = unsafeDowncast(_vertices[3]!, to: VertexAccBias.self)
        let VP2 = unsafeDowncast(_vertices[4]!, to: VertexPose.self)
        let VV2 = unsafeDowncast(_vertices[5]!, to: VertexVelocity.self)
        let a = VA1._estimate, w = VG1._estimate
        let b1 = IMU.Bias(Float(a[0]), Float(a[1]), Float(a[2]), Float(w[0]), Float(w[1]), Float(w[2]))
        let db = mpInt.GetDeltaBias(b1)
        let dbg = Vector3d(Double(db.bwx), Double(db.bwy), Double(db.bwz))

        let Rwb1 = VP1._estimate.Rwb
        let Rbw1 = Rwb1.transpose
        let Rwb2 = VP2._estimate.Rwb

        let dR = mpInt.GetDeltaRotation(b1).toDouble()
        let eR = g2oMulNN(g2oMulTN(dR, Rbw1), Rwb2)
        let er = LogSO3(eR)
        let invJr = InverseRightJacobianSO3(er)

        // Jacobians wrt Pose 1
        _jacobianOplus[0].setZero()
        // rotation
        _jacobianOplus[0].setBlock(0, 0, g2oMulNN(g2oMulNN(g2oNeg(invJr), Rwb2.transpose), Rwb1))
        _jacobianOplus[0].setBlock(3, 0, Sophus.SO3d.hat(g2oMulNV(Rbw1, (VV2._estimate - VV1._estimate) - dt * g)))
        _jacobianOplus[0].setBlock(6, 0, Sophus.SO3d.hat(g2oMulNV(Rbw1, ((VP2._estimate.twb - VP1._estimate.twb)
                                                                         - VV1._estimate * dt) - ((0.5 * g) * dt) * dt)))
        // translation
        _jacobianOplus[0].setBlock(6, 3, g2oNeg(Matrix3d.identity))

        // Jacobians wrt Velocity 1
        _jacobianOplus[1].setZero()
        _jacobianOplus[1].setBlock(3, 0, g2oNeg(Rbw1))
        _jacobianOplus[1].setBlock(6, 0, g2oScale(g2oNeg(Rbw1), dt))

        // Jacobians wrt Gyro 1
        _jacobianOplus[2].setZero()
        // -invJr*eR.transpose()*RightJacobianSO3(JRg*dbg)*JRg = (((-invJr)*eR^T)*RightJacobian)*JRg
        _jacobianOplus[2].setBlock(0, 0, g2oMulNN(g2oMulNN(g2oMulNN(g2oNeg(invJr), eR.transpose),
                                                           RightJacobianSO3(g2oMulNV(JRg, dbg))), JRg))
        _jacobianOplus[2].setBlock(3, 0, g2oNeg(JVg))
        _jacobianOplus[2].setBlock(6, 0, g2oNeg(JPg))

        // Jacobians wrt Accelerometer 1
        _jacobianOplus[3].setZero()
        _jacobianOplus[3].setBlock(3, 0, g2oNeg(JVa))
        _jacobianOplus[3].setBlock(6, 0, g2oNeg(JPa))

        // Jacobians wrt Pose 2
        _jacobianOplus[4].setZero()
        // rotation
        _jacobianOplus[4].setBlock(0, 0, invJr)
        // translation
        _jacobianOplus[4].setBlock(6, 3, g2oMulNN(Rbw1, Rwb2))

        // Jacobians wrt Velocity 2
        _jacobianOplus[5].setZero()
        _jacobianOplus[5].setBlock(3, 0, Rbw1)
    }

    /// EdgeInertial::GetHessian(): J^T * information() * J (24 x 24).
    func GetHessian() -> MatrixXd {
        linearizeOplus()
        var J = MatrixXd(9, 24)
        J.setBlock(0, 0, _jacobianOplus[0])
        J.setBlock(0, 6, _jacobianOplus[1])
        J.setBlock(0, 9, _jacobianOplus[2])
        J.setBlock(0, 12, _jacobianOplus[3])
        J.setBlock(0, 15, _jacobianOplus[4])
        J.setBlock(0, 21, _jacobianOplus[5])
        return J.transpose() * information() * J
    }

    /// EdgeInertial::GetHessian2(): J^T * information() * J (9 x 9; VP2, VV2).
    func GetHessian2() -> MatrixXd {
        linearizeOplus()
        var J = MatrixXd(9, 9)
        J.setBlock(0, 0, _jacobianOplus[4])
        J.setBlock(0, 6, _jacobianOplus[5])
        return J.transpose() * information() * J
    }
}

/// EdgeInertialGS: BaseMultiEdge<9, Vector9d>; vertices VP1, VV1, VG, VA, VP2, VV2, VGDir, VS.
final class EdgeInertialGS: g2o.Edge {
    let JRg: Matrix3d, JVg: Matrix3d, JPg: Matrix3d
    let JVa: Matrix3d, JPa: Matrix3d
    let mpInt: IMU.Preintegrated
    let dt: Double
    var g = Vector3d(repeating: 0)
    var gI = Vector3d(repeating: 0)

    /// EdgeInertialGS::EdgeInertialGS(IMU::Preintegrated*)
    init(_ pInt: IMU.Preintegrated) {
        JRg = pInt.JRg.toDouble()
        JVg = pInt.JVg.toDouble()
        JPg = pInt.JPg.toDouble()
        JVa = pInt.JVa.toDouble()
        JPa = pInt.JPa.toDouble()
        mpInt = pInt
        dt = Double(pInt.dT)
        // This edge links 8 vertices
        super.init(dimension: 9, vertexCount: 8)
        gI = Vector3d(0, 0, Double(-IMU.GRAVITY_VALUE))
        setInformation(g2oInertialInfo(pInt))
    }

    /// EdgeInertialGS::computeError
    override func computeError() {
        let VP1 = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let VV1 = unsafeDowncast(_vertices[1]!, to: VertexVelocity.self)
        let VG = unsafeDowncast(_vertices[2]!, to: VertexGyroBias.self)
        let VA = unsafeDowncast(_vertices[3]!, to: VertexAccBias.self)
        let VP2 = unsafeDowncast(_vertices[4]!, to: VertexPose.self)
        let VV2 = unsafeDowncast(_vertices[5]!, to: VertexVelocity.self)
        let VGDir = unsafeDowncast(_vertices[6]!, to: VertexGDir.self)
        let VS = unsafeDowncast(_vertices[7]!, to: VertexScale.self)
        let a = VA._estimate, w = VG._estimate
        let b = IMU.Bias(Float(a[0]), Float(a[1]), Float(a[2]), Float(w[0]), Float(w[1]), Float(w[2]))
        g = g2oMulNV(VGDir._estimate.Rwg, gI)
        let s = VS._estimate
        let dR = mpInt.GetDeltaRotation(b).toDouble()
        let dV = Vector3d(mpInt.GetDeltaVelocity(b))
        let dP = Vector3d(mpInt.GetDeltaPosition(b))

        let Rwb1 = VP1._estimate.Rwb
        let Rwb2 = VP2._estimate.Rwb
        let er = LogSO3(g2oMulNN(g2oMulTT(dR, Rwb1), Rwb2))
        // VP1->estimate().Rwb.transpose()*(s*(VV2->estimate() - VV1->estimate()) - g*dt) - dV
        let ev = g2oMulTV(Rwb1, s * (VV2._estimate - VV1._estimate) - dt * g) - dV
        // VP1->estimate().Rwb.transpose()*(s*(VP2->estimate().twb - VP1->estimate().twb - VV1->estimate()*dt) - g*dt*dt/2) - dP
        let ep = g2oMulTV(Rwb1, s * ((VP2._estimate.twb - VP1._estimate.twb) - VV1._estimate * dt)
                                - ((g * dt) * dt) / 2) - dP

        _error[0] = er.x; _error[1] = er.y; _error[2] = er.z
        _error[3] = ev.x; _error[4] = ev.y; _error[5] = ev.z
        _error[6] = ep.x; _error[7] = ep.y; _error[8] = ep.z
    }

    /// EdgeInertialGS::linearizeOplus
    override func linearizeOplus() {
        let VP1 = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let VV1 = unsafeDowncast(_vertices[1]!, to: VertexVelocity.self)
        let VG = unsafeDowncast(_vertices[2]!, to: VertexGyroBias.self)
        let VA = unsafeDowncast(_vertices[3]!, to: VertexAccBias.self)
        let VP2 = unsafeDowncast(_vertices[4]!, to: VertexPose.self)
        let VV2 = unsafeDowncast(_vertices[5]!, to: VertexVelocity.self)
        let VGDir = unsafeDowncast(_vertices[6]!, to: VertexGDir.self)
        let VS = unsafeDowncast(_vertices[7]!, to: VertexScale.self)
        let a = VA._estimate, w = VG._estimate
        let b = IMU.Bias(Float(a[0]), Float(a[1]), Float(a[2]), Float(w[0]), Float(w[1]), Float(w[2]))
        let db = mpInt.GetDeltaBias(b)

        let dbg = Vector3d(Double(db.bwx), Double(db.bwy), Double(db.bwz))

        let Rwb1 = VP1._estimate.Rwb
        let Rbw1 = Rwb1.transpose
        let Rwb2 = VP2._estimate.Rwb
        let Rwg = VGDir._estimate.Rwg
        // Gm = MatrixXd::Zero(3,2); Gm(0,1) = -GRAVITY_VALUE; Gm(1,0) = GRAVITY_VALUE
        var Gcols: [Vector3d] = [Vector3d(0, Double(IMU.GRAVITY_VALUE), 0), Vector3d(Double(-IMU.GRAVITY_VALUE), 0, 0)]
        let s = VS._estimate
        // dGdTheta = Rwg*Gm (3 x 2, coefficient-based lazy product)
        Gcols[0] = g2oMulNV(Rwg, Gcols[0])
        Gcols[1] = g2oMulNV(Rwg, Gcols[1])
        let dGdTheta = Gcols
        let dR = mpInt.GetDeltaRotation(b).toDouble()
        let eR = g2oMulNN(g2oMulTN(dR, Rbw1), Rwb2)
        let er = LogSO3(eR)
        let invJr = InverseRightJacobianSO3(er)

        // Jacobians wrt Pose 1
        _jacobianOplus[0].setZero()
        // rotation
        _jacobianOplus[0].setBlock(0, 0, g2oMulNN(g2oMulNN(g2oNeg(invJr), Rwb2.transpose), Rwb1))
        _jacobianOplus[0].setBlock(3, 0, Sophus.SO3d.hat(g2oMulNV(Rbw1, s * (VV2._estimate - VV1._estimate) - dt * g)))
        _jacobianOplus[0].setBlock(6, 0, Sophus.SO3d.hat(g2oMulNV(Rbw1, s * ((VP2._estimate.twb - VP1._estimate.twb)
                                                                             - VV1._estimate * dt) - ((0.5 * g) * dt) * dt)))
        // translation: Eigen::DiagonalMatrix<double,3>(-s,-s,-s)
        _jacobianOplus[0].setBlock(6, 3, Matrix3d(diagonal: Vector3d(-s, -s, -s)))

        // Jacobians wrt Velocity 1
        _jacobianOplus[1].setZero()
        _jacobianOplus[1].setBlock(3, 0, g2oScale(Rbw1, -s))
        _jacobianOplus[1].setBlock(6, 0, g2oScale(g2oScale(Rbw1, -s), dt))

        // Jacobians wrt Gyro bias
        _jacobianOplus[2].setZero()
        _jacobianOplus[2].setBlock(0, 0, g2oMulNN(g2oMulNN(g2oMulNN(g2oNeg(invJr), eR.transpose),
                                                           RightJacobianSO3(g2oMulNV(JRg, dbg))), JRg))
        _jacobianOplus[2].setBlock(3, 0, g2oNeg(JVg))
        _jacobianOplus[2].setBlock(6, 0, g2oNeg(JPg))

        // Jacobians wrt Accelerometer bias
        _jacobianOplus[3].setZero()
        _jacobianOplus[3].setBlock(3, 0, g2oNeg(JVa))
        _jacobianOplus[3].setBlock(6, 0, g2oNeg(JPa))

        // Jacobians wrt Pose 2
        _jacobianOplus[4].setZero()
        // rotation
        _jacobianOplus[4].setBlock(0, 0, invJr)
        // translation
        _jacobianOplus[4].setBlock(6, 3, g2oMulNN(g2oScale(Rbw1, s), Rwb2))

        // Jacobians wrt Velocity 2
        _jacobianOplus[5].setZero()
        _jacobianOplus[5].setBlock(3, 0, g2oScale(Rbw1, s))

        // Jacobians wrt Gravity direction
        _jacobianOplus[6].setZero()
        // _jacobianOplus[6].block<3,2>(3,0) = -Rbw1*dGdTheta*dt; block<3,2>(6,0) = -0.5*Rbw1*dGdTheta*dt*dt
        let nRbw1 = g2oNeg(Rbw1)
        let hRbw1 = g2oScale(Rbw1, -0.5)
        for c in 0..<2 {
            let p = g2oMulNV(nRbw1, dGdTheta[c])
            let q = g2oMulNV(hRbw1, dGdTheta[c])
            _jacobianOplus[6].setSegment(3, p * dt, col: c)
            _jacobianOplus[6].setSegment(6, (q * dt) * dt, col: c)
        }

        // Jacobians wrt scale factor
        _jacobianOplus[7].setZero()
        _jacobianOplus[7].setSegment(3, g2oMulNV(Rbw1, VV2._estimate - VV1._estimate), col: 0)
        _jacobianOplus[7].setSegment(6, g2oMulNV(Rbw1, (VP2._estimate.twb - VP1._estimate.twb) - VV1._estimate * dt), col: 0)
    }
}

/// EdgeGyroRW: BaseBinaryEdge<3, Vector3d, VertexGyroBias, VertexGyroBias>
final class EdgeGyroRW: g2o.Edge {
    init() { super.init(dimension: 3, vertexCount: 2) }
    /// EdgeGyroRW::computeError: _error = VG2->estimate() - VG1->estimate()
    override func computeError() {
        let VG1 = unsafeDowncast(_vertices[0]!, to: VertexGyroBias.self)
        let VG2 = unsafeDowncast(_vertices[1]!, to: VertexGyroBias.self)
        setError(VG2._estimate - VG1._estimate)
    }
    /// EdgeGyroRW::linearizeOplus: Xi = -I, Xj = I
    override func linearizeOplus() {
        _jacobianOplus[0].setBlock(0, 0, g2oNeg(Matrix3d.identity))
        _jacobianOplus[1].setBlock(0, 0, Matrix3d.identity)
    }
    /// EdgeGyroRW::GetHessian(): J^T * information() * J, J = [Xi Xj] (6 x 6).
    func GetHessian() -> MatrixXd {
        linearizeOplus()
        var J = MatrixXd(3, 6)
        J.setBlock(0, 0, _jacobianOplus[0])
        J.setBlock(0, 3, _jacobianOplus[1])
        return g2oMulNNSmall(g2oMulTNSmall(J, information()), J)
    }
    /// EdgeGyroRW::GetHessian2(): Xj^T * information() * Xj (3 x 3).
    func GetHessian2() -> Matrix3d {
        linearizeOplus()
        let Xj = _jacobianOplus[1]
        return g2oMulNNSmall(g2oMulTNSmall(Xj, information()), Xj).toMatrix3d()
    }
}

/// EdgeAccRW: BaseBinaryEdge<3, Vector3d, VertexAccBias, VertexAccBias>
final class EdgeAccRW: g2o.Edge {
    init() { super.init(dimension: 3, vertexCount: 2) }
    /// EdgeAccRW::computeError: _error = VA2->estimate() - VA1->estimate()
    override func computeError() {
        let VA1 = unsafeDowncast(_vertices[0]!, to: VertexAccBias.self)
        let VA2 = unsafeDowncast(_vertices[1]!, to: VertexAccBias.self)
        setError(VA2._estimate - VA1._estimate)
    }
    /// EdgeAccRW::linearizeOplus: Xi = -I, Xj = I
    override func linearizeOplus() {
        _jacobianOplus[0].setBlock(0, 0, g2oNeg(Matrix3d.identity))
        _jacobianOplus[1].setBlock(0, 0, Matrix3d.identity)
    }
    /// EdgeAccRW::GetHessian(): J^T * information() * J, J = [Xi Xj] (6 x 6).
    func GetHessian() -> MatrixXd {
        linearizeOplus()
        var J = MatrixXd(3, 6)
        J.setBlock(0, 0, _jacobianOplus[0])
        J.setBlock(0, 3, _jacobianOplus[1])
        return g2oMulNNSmall(g2oMulTNSmall(J, information()), J)
    }
    /// EdgeAccRW::GetHessian2(): Xj^T * information() * Xj (3 x 3).
    func GetHessian2() -> Matrix3d {
        linearizeOplus()
        let Xj = _jacobianOplus[1]
        return g2oMulNNSmall(g2oMulTNSmall(Xj, information()), Xj).toMatrix3d()
    }
}

/// ConstraintPoseImu: prior from the marginalised last keyframe / frame.
final class ConstraintPoseImu {
    var Rwb: Matrix3d
    var twb: Vector3d
    var vwb: Vector3d
    var bg: Vector3d
    var ba: Vector3d
    /// Matrix15d
    var H: MatrixXd

    /// ConstraintPoseImu(Rwb, twb, vwb, bg, ba, H): `H = (H+H)/2` (which is H, the C++ does not
    /// symmetrise), then the eigenvalues < 1e-12 are set to 0 and H = V diag(eigs) V^T
    /// (SelfAdjointEigenSolver<Matrix<double,15,15>>, eigenSelfAdjointEigenFixed, bit-exact).
    init(_ Rwb_: Matrix3d, _ twb_: Vector3d, _ vwb_: Vector3d, _ bg_: Vector3d, _ ba_: Vector3d, _ H_: MatrixXd) {
        Rwb = Rwb_; twb = twb_; vwb = vwb_; bg = bg_; ba = ba_; H = H_
        H = (H + H) / 2
        // Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,15,15>> es(H), then
        // H = es.eigenvectors()*eigs.asDiagonal()*es.eigenvectors().transpose()
        H = g2oEigenRecompose(H.eigenSelfAdjointEigenFixed())
    }
}

/// EdgePriorPoseImu: BaseMultiEdge<15, Vector15d>; vertices VP, VV, VG, VA.
final class EdgePriorPoseImu: g2o.Edge {
    var Rwb = Matrix3d.identity
    var twb = Vector3d(repeating: 0), vwb = Vector3d(repeating: 0)
    var bg = Vector3d(repeating: 0), ba = Vector3d(repeating: 0)

    /// EdgePriorPoseImu::EdgePriorPoseImu(ConstraintPoseImu*)
    init(_ c: ConstraintPoseImu) {
        super.init(dimension: 15, vertexCount: 4)
        Rwb = c.Rwb
        twb = c.twb
        vwb = c.vwb
        bg = c.bg
        ba = c.ba
        setInformation(c.H)
    }
    /// EdgePriorPoseImu::computeError
    override func computeError() {
        let VP = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let VV = unsafeDowncast(_vertices[1]!, to: VertexVelocity.self)
        let VG = unsafeDowncast(_vertices[2]!, to: VertexGyroBias.self)
        let VA = unsafeDowncast(_vertices[3]!, to: VertexAccBias.self)

        let er = LogSO3(g2oMulTN(Rwb, VP._estimate.Rwb))
        let et = g2oMulTV(Rwb, VP._estimate.twb - twb)
        let ev = VV._estimate - vwb
        let ebg = VG._estimate - bg
        let eba = VA._estimate - ba

        _error[0] = er.x; _error[1] = er.y; _error[2] = er.z
        _error[3] = et.x; _error[4] = et.y; _error[5] = et.z
        _error[6] = ev.x; _error[7] = ev.y; _error[8] = ev.z
        _error[9] = ebg.x; _error[10] = ebg.y; _error[11] = ebg.z
        _error[12] = eba.x; _error[13] = eba.y; _error[14] = eba.z
    }
    /// EdgePriorPoseImu::linearizeOplus
    override func linearizeOplus() {
        let VP = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let er = LogSO3(g2oMulTN(Rwb, VP._estimate.Rwb))
        _jacobianOplus[0].setZero()
        _jacobianOplus[0].setBlock(0, 0, InverseRightJacobianSO3(er))
        _jacobianOplus[0].setBlock(3, 3, g2oMulTN(Rwb, VP._estimate.Rwb))
        _jacobianOplus[1].setZero()
        _jacobianOplus[1].setBlock(6, 0, Matrix3d.identity)
        _jacobianOplus[2].setZero()
        _jacobianOplus[2].setBlock(9, 0, Matrix3d.identity)
        _jacobianOplus[3].setZero()
        _jacobianOplus[3].setBlock(12, 0, Matrix3d.identity)
    }
    /// EdgePriorPoseImu::GetHessian(): J^T * information() * J (15 x 15).
    func GetHessian() -> MatrixXd {
        linearizeOplus()
        var J = MatrixXd(15, 15)
        J.setBlock(0, 0, _jacobianOplus[0])
        J.setBlock(0, 6, _jacobianOplus[1])
        J.setBlock(0, 9, _jacobianOplus[2])
        J.setBlock(0, 12, _jacobianOplus[3])
        return J.transpose() * information() * J
    }
}

/// EdgePriorAcc: BaseUnaryEdge<3, Vector3d, VertexAccBias>
final class EdgePriorAcc: g2o.Edge {
    let bprior: Vector3d
    init(_ bprior_: Vector3f) {
        bprior = Vector3d(Double(bprior_.x), Double(bprior_.y), Double(bprior_.z))
        super.init(dimension: 3, vertexCount: 1)
    }
    /// EdgePriorAcc::computeError: _error = bprior - VA->estimate()
    override func computeError() {
        let VA = unsafeDowncast(_vertices[0]!, to: VertexAccBias.self)
        setError(bprior - VA._estimate)
    }
    /// EdgePriorAcc::linearizeOplus: _jacobianOplusXi.block<3,3>(0,0) = Identity
    override func linearizeOplus() {
        _jacobianOplus[0].setBlock(0, 0, Matrix3d.identity)
    }
}

/// EdgePriorGyro: BaseUnaryEdge<3, Vector3d, VertexGyroBias>
final class EdgePriorGyro: g2o.Edge {
    let bprior: Vector3d
    init(_ bprior_: Vector3f) {
        bprior = Vector3d(Double(bprior_.x), Double(bprior_.y), Double(bprior_.z))
        super.init(dimension: 3, vertexCount: 1)
    }
    /// EdgePriorGyro::computeError: _error = bprior - VG->estimate()
    override func computeError() {
        let VG = unsafeDowncast(_vertices[0]!, to: VertexGyroBias.self)
        setError(bprior - VG._estimate)
    }
    /// EdgePriorGyro::linearizeOplus: _jacobianOplusXi.block<3,3>(0,0) = Identity
    override func linearizeOplus() {
        _jacobianOplus[0].setBlock(0, 0, Matrix3d.identity)
    }
}

/// Edge4DoF: BaseBinaryEdge<6, Vector6d, VertexPose4DoF, VertexPose4DoF>; numeric Jacobian.
final class Edge4DoF: g2o.Edge {
    var dTij: Matrix4d
    var dRij: Matrix3d
    var dtij: Vector3d
    /// Edge4DoF::Edge4DoF(deltaT)
    init(_ deltaT: Matrix4d) {
        dTij = deltaT
        dRij = deltaT.topLeft3x3()
        dtij = deltaT.topRight3x1()
        super.init(dimension: 6, vertexCount: 2)
    }
    /// Edge4DoF::computeError
    override func computeError() {
        let VPi = unsafeDowncast(_vertices[0]!, to: VertexPose4DoF.self)
        let VPj = unsafeDowncast(_vertices[1]!, to: VertexPose4DoF.self)
        let Rcwi = VPi._estimate.Rcw[0], Rcwj = VPj._estimate.Rcw[0]
        // LogSO3(Rcw_i*Rcw_j.transpose()*dRij.transpose())
        let r = LogSO3(g2oMulNN(g2oMulNN(Rcwi, Rcwj.transpose), dRij.transpose))
        // Rcw_i*(-Rcw_j.transpose()*tcw_j) + tcw_i - dtij
        let inner = g2oMulTV(g2oNeg(Rcwj), VPj._estimate.tcw[0])
        let t = (g2oMulNV(Rcwi, inner) + VPi._estimate.tcw[0]) - dtij
        _error[0] = r.x; _error[1] = r.y; _error[2] = r.z
        _error[3] = t.x; _error[4] = t.y; _error[5] = t.z
    }
}

// MARK: - shared pieces of the stereo Jacobians

/// proj_jac (3x3): rows 0-1 = projectJac(Xc), row 2 = row 0, then proj_jac(2,2) += bf * inv_z2 (contracted).
/// Not inlined on purpose: inlined (swiftc -O -wmo), the caller's -proj_jac and this fused
/// multiply-add were selected as one FNMADD, -(a*b) - c, which differs from -(a*b + c) in the sign
/// of a zero result (C++: -0.0, Swift then +0.0).
@inline(never) private func stereoProjJac(_ pCamera: GeometricCamera, _ Xc: Vector3d, _ bf: Double) -> Matrix3d {
    let inv_z2 = 1.0 / (Xc[2] * Xc[2])
    let j = pCamera.projectJac(Xc)
    var pj = Matrix3d()
    for c in 0..<3 {
        pj[c][0] = j[c][0]
        pj[c][1] = j[c][1]
        pj[c][2] = j[c][0]
    }
    pj[2][2] = pj[2][2].addingProduct(bf, inv_z2)
    return pj
}

/// out (3x3, column-major) = M.
@inline(__always) private func storeMat3(_ M: Matrix3d, _ out: inout MatrixXd) {
    for c in 0..<3 { for r in 0..<3 { out.data[c * 3 + r] = M[c][r] } }
}

/// out (3x6) = A (3x3) * SE3deriv(x, y, z): Eigen's lazy product, every column as lieMatMul
/// (rows 0-1 a fused chain, row 2 p0 + (p1 + p2)).
@inline(__always) private func storeMul33SE3(_ A: Matrix3d, _ x: Double, _ y: Double, _ z: Double, _ out: inout MatrixXd) {
    let s = g2oSE3Deriv(x, y, z)
    let cols = [s.0, s.1, s.2, s.3, s.4, s.5]
    for j in 0..<6 {
        let v = g2oMulNV(A, cols[j])
        for r in 0..<3 { out.data[j * 3 + r] = v[r] }
    }
}

// MARK: - G2oTypes.cc: EdgeStereo, EdgeStereoOnlyPose

/// EdgeStereo: BaseBinaryEdge<3, Vector3d, g2o::VertexSBAPointXYZ, VertexPose>
final class EdgeStereo: g2o.Edge {
    var _measurement = Vector3d(repeating: 0)
    let cam_idx: Int
    /// EdgeStereo(int cam_idx_=0)
    init(_ cam_idx_: Int = 0) {
        cam_idx = cam_idx_
        super.init(dimension: 3, vertexCount: 2)
    }
    func setMeasurement(_ m: Vector3d) { _measurement = m }
    func measurement() -> Vector3d { _measurement }

    /// EdgeStereo::computeError: _error = obs - VPose->estimate().ProjectStereo(VPoint->estimate(), cam_idx)
    override func computeError() {
        let VPoint = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let VPose = unsafeDowncast(_vertices[1]!, to: VertexPose.self)
        let obs = _measurement
        let p = VPose._estimate.ProjectStereo(VPoint._estimate, cam_idx)
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
        _error[2] = obs.z - p.z
    }

    /// EdgeStereo::linearizeOplus
    override func linearizeOplus() {
        let VPose = unsafeDowncast(_vertices[1]!, to: VertexPose.self)
        let VPoint = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let est = VPose._estimate

        let Rcw = est.Rcw[cam_idx]
        let tcw = est.tcw[cam_idx]
        let Xc = g2oMulNV(Rcw, VPoint._estimate) + tcw
        let Xb = g2oMulNV(est.Rbc[cam_idx], Xc) + est.tbc[cam_idx]
        let Rcb = est.Rcb[cam_idx]

        let proj_jac = stereoProjJac(est.pCamera[cam_idx]!, Xc, est.bf)

        // _jacobianOplusXi = -proj_jac * Rcw;
        storeMat3(g2oMulNN(g2oNeg(proj_jac), Rcw), &_jacobianOplus[0])

        // _jacobianOplusXj = proj_jac * Rcb * SE3deriv;
        storeMul33SE3(g2oMulNN(proj_jac, Rcb), Xb.x, Xb.y, Xb.z, &_jacobianOplus[1])
    }
}

/// EdgeStereoOnlyPose: BaseUnaryEdge<3, Vector3d, VertexPose>
final class EdgeStereoOnlyPose: g2o.Edge {
    var _measurement = Vector3d(repeating: 0)
    let Xw: Vector3d
    let cam_idx: Int
    /// EdgeStereoOnlyPose(const Eigen::Vector3f &Xw_, int cam_idx_=0): Xw(Xw_.cast<double>())
    init(_ Xw_: Vector3f, _ cam_idx_: Int = 0) {
        Xw = Vector3d(Double(Xw_.x), Double(Xw_.y), Double(Xw_.z))
        cam_idx = cam_idx_
        super.init(dimension: 3, vertexCount: 1)
    }
    func setMeasurement(_ m: Vector3d) { _measurement = m }
    func measurement() -> Vector3d { _measurement }

    /// EdgeStereoOnlyPose::computeError: _error = obs - VPose->estimate().ProjectStereo(Xw, cam_idx)
    override func computeError() {
        let VPose = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let obs = _measurement
        let p = VPose._estimate.ProjectStereo(Xw, cam_idx)
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
        _error[2] = obs.z - p.z
    }

    /// EdgeStereoOnlyPose::linearizeOplus
    override func linearizeOplus() {
        let VPose = unsafeDowncast(_vertices[0]!, to: VertexPose.self)
        let est = VPose._estimate

        let Rcw = est.Rcw[cam_idx]
        let tcw = est.tcw[cam_idx]
        let Xc = g2oMulNV(Rcw, Xw) + tcw
        let Xb = g2oMulNV(est.Rbc[cam_idx], Xc) + est.tbc[cam_idx]
        let Rcb = est.Rcb[cam_idx]

        let proj_jac = stereoProjJac(est.pCamera[cam_idx]!, Xc, est.bf)

        // _jacobianOplusXi = proj_jac * Rcb * SE3deriv;
        storeMul33SE3(g2oMulNN(proj_jac, Rcb), Xb.x, Xb.y, Xb.z, &_jacobianOplus[0])
    }

    /// EdgeStereoOnlyPose::GetHessian(): _jacobianOplusXi.transpose() * information() * _jacobianOplusXi (6 x 6).
    func GetHessian() -> MatrixXd {
        linearizeOplus()
        let J = _jacobianOplus[0]
        // (J^T * Info) * J: both coefficient based (6x3 * 3x3, 6x3 * 3x6)
        return g2oMulNNSmall(g2oMulTNSmall(J, information()), J)
    }
}
