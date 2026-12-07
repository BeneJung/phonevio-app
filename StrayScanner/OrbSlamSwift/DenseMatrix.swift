//
//  DenseMatrix.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The dense matrices ORB-SLAM3 (commit 4452a3c) takes from Eigen beyond 4x4: Eigen::MatrixXd /
//  MatrixXf, the fixed sizes Matrix<double,9,9>, <double,15,15>, <float,15,15>, <double,2,9>, ...,
//  Vector6d/7d/9d/15d, and the decompositions ORB-SLAM3 and g2o call on them: JacobiSVD,
//  SelfAdjointEigenSolver, EigenSolver (4x4, Sim3Solver), LDLT (g2o's dense linear solver, MLPnP),
//  inverse, determinant. Translated from Eigen 3.4.0: Core/products/GeneralMatrixMatrix.h,
//  GeneralBlockPanelKernel.h and GeneralMatrixVector.h (the product), Core/Redux.h (squaredNorm),
//  Cholesky/LDLT.h (compute, solve), Core/products/TriangularSolverVector.h (the solves of LDLT),
//  SVD/JacobiSVD.h + QR/HouseholderQR.h + Householder/Householder.h (the 1 x n HouseholderQR case).
//  Changes: one column-major dynamic type DMatrix<Scalar> for all those sizes (vectors are n x 1).
//  SVD, the eigen-decompositions and the general inverse / determinant use Accelerate's LAPACK instead of
//  Eigen's own algorithms; results agree with Eigen up to rounding, but singular / eigen vectors may have
//  the opposite sign, and their order may differ for EigenSolver (each caller that reads a vector's sign is
//  listed in PORTING.md). Bit-exact ports (verified by scripts/oss_check/math against Eigen 3.4.0 built
//  with clang -O3 for arm64): the dynamic product (Eigen's kernel per element position: lazy
//  coefficient product, GEMV for one-row / one-column results, GEBP), squaredNorm / norm, LDLT
//  (diagonal pivoting, factors, isPositive, info, and solve() of a vector right-hand side, as g2o's
//  LinearSolverDense and MLPnP call it), and the V of JacobiSVD<MatrixXd, HouseholderQRPreconditioner>
//  of a 1 x n row (MLPnP's nullspaces, whose basis LAPACK would choose differently). LDLT.solve with
//  several right-hand sides agrees to rounding only (Eigen uses its blocked triangular_solve_matrix).
//  Also bit-exact (added in the layer-3 integration for the inertial edges, checked against Eigen 3.4.0
//  and the library's EdgeInertial / ConstraintPoseImu): eigenFixedInverse = Matrix<double,N,N>::inverse()
//  for a fixed N from 5 to 12 (PartialPivLU, LU/PartialPivLU.h, with triangular_solve_matrix's panel
//  split and GEBP update, Core/products/TriangularSolverMatrix.h) and eigenSelfAdjointEigenFixed =
//  SelfAdjointEigenSolver<Matrix<double,N,N>> for N >= 4 (Eigenvalues/SelfAdjointEigenSolver.h,
//  Tridiagonalization.h, Core/products/SelfadjointMatrixVector.h, SelfadjointRank2Update.h,
//  Householder/HouseholderSequence.h, Jacobi/Jacobi.h). The dynamic inverse() and selfAdjointEigen()
//  stay LAPACK.
//  Eigen's LLT is not used by ORB-SLAM3 or by the g2o code it runs, and is not provided.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Eigen (the product kernels, the LDLT algorithm, the triangular solves, the Householder reflection,
//  PartialPivLU, the tridiagonalisation and the symmetric QR of SelfAdjointEigenSolver): MPL 2.0,
//  Copyright (C) 2008-2011 Gael Guennebaud, Keir Mierle, Benoit Jacob and others.
//

import Foundation
import simd
import Accelerate

/// A dense column-major matrix (Eigen::Matrix<Scalar, Dynamic, Dynamic>); vectors are n x 1.
/// Unlike Eigen, a new matrix is filled with zeros.
struct DMatrix<Scalar: BinaryFloatingPoint>: Equatable {
    private(set) var rows: Int
    private(set) var cols: Int
    /// Column-major storage: element (r, c) is data[c * rows + r].
    var data: [Scalar]

    /// Zeros (Eigen: uninitialised; the port always initialises).
    init(_ rows: Int, _ cols: Int) {
        self.rows = rows
        self.cols = cols
        data = [Scalar](repeating: 0, count: rows * cols)
    }
    /// A column vector of the given values.
    init(vector values: [Scalar]) {
        rows = values.count
        cols = 1
        data = values
    }
    /// From values given row by row (Eigen's comma initializer `m << a, b, c, ...`).
    init(rows: Int, cols: Int, rowMajor values: [Scalar]) {
        precondition(values.count == rows * cols, "DMatrix: wrong number of values")
        self.init(rows, cols)
        for r in 0..<rows { for c in 0..<cols { data[c * rows + r] = values[r * cols + c] } }
    }

    static func zeros(_ rows: Int, _ cols: Int) -> DMatrix { DMatrix(rows, cols) }
    static func identity(_ n: Int) -> DMatrix {
        var m = DMatrix(n, n)
        for i in 0..<n { m.data[i * n + i] = 1 }
        return m
    }

    /// Eigen m(r, c).
    subscript(_ r: Int, _ c: Int) -> Scalar {
        get { data[c * rows + r] }
        set { data[c * rows + r] = newValue }
    }
    /// Eigen v(i) / v[i] for vectors (linear index into the column-major storage).
    subscript(_ i: Int) -> Scalar {
        get { data[i] }
        set { data[i] = newValue }
    }

    var count: Int { rows * cols }
    mutating func setZero() { for i in 0..<data.count { data[i] = 0 } }
    mutating func setIdentity() {
        setZero()
        for i in 0..<min(rows, cols) { data[i * rows + i] = 1 }
    }
    /// Eigen resize (contents are zero afterwards).
    mutating func resize(_ rows: Int, _ cols: Int) {
        self.rows = rows
        self.cols = cols
        data = [Scalar](repeating: 0, count: rows * cols)
    }

    /// Eigen block(r0, c0, nr, nc) as a copy.
    func block(_ r0: Int, _ c0: Int, _ nr: Int, _ nc: Int) -> DMatrix {
        var b = DMatrix(nr, nc)
        for c in 0..<nc { for r in 0..<nr { b.data[c * nr + r] = data[(c0 + c) * rows + r0 + r] } }
        return b
    }
    /// Eigen block(r0, c0, m.rows, m.cols) = m
    mutating func setBlock(_ r0: Int, _ c0: Int, _ m: DMatrix) {
        for c in 0..<m.cols { for r in 0..<m.rows { data[(c0 + c) * rows + r0 + r] = m.data[c * m.rows + r] } }
    }
    func col(_ c: Int) -> DMatrix { block(0, c, rows, 1) }
    func row(_ r: Int) -> DMatrix { block(r, 0, 1, cols) }
    func diagonal() -> [Scalar] { (0..<min(rows, cols)).map { data[$0 * rows + $0] } }

    func transpose() -> DMatrix {
        var t = DMatrix(cols, rows)
        for c in 0..<cols { for r in 0..<rows { t.data[r * cols + c] = data[c * rows + r] } }
        return t
    }

    /// Eigen's product (MatrixXd * MatrixXd on arm64 Neon): the summation of each element follows the
    /// kernel Eigen uses for its position, found by comparing with Eigen 3.4.0 compiled by clang:
    ///  - rows + cols + depth < 20 (coefficient based product, assigned packet-wise along each column):
    ///    fma chain over k (starting with the plain product of k = 0) for the elements of the aligned
    ///    packets of a column (column c starts at scalar offset c*rows of a 16-byte aligned buffer),
    ///    mul + add in index order for the head and tail elements.
    ///  - otherwise, a result with one column: the column-major GEMV kernel (GeneralMatrixVector.h).
    ///  - otherwise, a result with one row: the row-major GEMV kernel on the transposed problem.
    ///  - otherwise (GEBP): rows are in blocks of 3 packets, then 2 packets, then 1 packet, then (floats)
    ///    a half packet, then single rows (packet = 2 doubles / 4 floats); columns in blocks of 4, then
    ///    single columns. Blocks of 3 and 2 packets, and every block with single columns: fma chain
    ///    over k. One-packet and half-packet blocks with 4 columns: two accumulators (even / odd k over
    ///    the first 8*floor(depth/8) terms, summed, then the rest). Single rows: doubles use mul + add,
    ///    floats with 4 columns use four accumulators (k mod 4, fused), else mul + add.
    ///  Not modelled: depth or row counts beyond Eigen's cache blocking (kc, mc), which only matter for
    ///  matrices of several hundred rows. This is Eigen's dynamic-size product; fixed-size Eigen products
    ///  with a dimension below 8 use the coefficient-based kernels instead (scripts/oss_check/math).
    static func * (a: DMatrix, b: DMatrix) -> DMatrix {
        precondition(a.cols == b.rows, "DMatrix *: size mismatch")
        var m = DMatrix(a.rows, b.cols)
        let rows = a.rows, cols = b.cols, depth = a.cols
        if rows == 0 || cols == 0 || depth == 0 { return m }
        let isFloat = Scalar.self == Float.self
        let P = isFloat ? 4 : 2
        let hasHalf = isFloat
        let small = rows + cols + depth < 20
        if !small && cols == 1 {
            // GeneralMatrixMatrix.h scaleAndAddTo: "Fallback to GEMV" (dst.cols() == 1), y = 0 + 1 * A x
            a.data.withUnsafeBufferPointer { ap in
                b.data.withUnsafeBufferPointer { xp in
                    m.data.withUnsafeMutableBufferPointer { yp in
                        gemvColMajor(rows, depth, ap.baseAddress!, rows, xp.baseAddress!, yp.baseAddress!, 1)
                    }
                }
            }
            return m
        }
        if !small && rows == 1 {
            // dst.rows() == 1: y^T = B^T a^T with B^T row-major (gemv_dense_selector<OnTheLeft>)
            a.data.withUnsafeBufferPointer { ap in
                b.data.withUnsafeBufferPointer { bp in
                    m.data.withUnsafeMutableBufferPointer { yp in
                        gemvRowMajor(cols, depth, bp.baseAddress!, depth, ap.baseAddress!, yp.baseAddress!, 1)
                    }
                }
            }
            return m
        }
        let c4 = (cols / 4) * 4
        // row category: 0 = 3P blocks, 1 = 2P block, 2 = P block, 3 = half block, 4 = single rows
        let full = (rows / (3 * P)) * (3 * P)
        var cat1End = full, cat2End = full, cat3End = full
        if rows - cat1End >= 2 * P { cat1End += 2 * P }
        cat2End = cat1End
        if rows - cat2End >= P { cat2End += P }
        cat3End = cat2End
        if hasHalf && rows - cat3End >= P / 2 { cat3End += P / 2 }
        let peeled = (depth / 8) * 8
        let endk4 = (depth / 4) * 4
        for c in 0..<cols {
            for r in 0..<rows {
                @inline(__always) func A(_ k: Int) -> Scalar { a.data[k * rows + r] }
                @inline(__always) func B(_ k: Int) -> Scalar { b.data[c * depth + k] }
                var acc: Scalar = 0
                // 0: fma chain, 1: even/odd accumulators, 2: mul + add, 3: four accumulators
                var kind = 0
                if small {
                    // Lazy coefficient product assigned with packets along the column: the elements before
                    // the first aligned one and after the last full packet use mul + add.
                    let offset = c * rows
                    let alignedStart = min(rows, (P - offset % P) % P)
                    let alignedEnd = alignedStart + ((rows - alignedStart) / P) * P
                    kind = (r >= alignedStart && r < alignedEnd) ? 0 : 2
                } else {
                    let cat = r < full ? 0 : (r < cat1End ? 1 : (r < cat2End ? 2 : (r < cat3End ? 3 : 4)))
                    let inBlock = c < c4
                    switch cat {
                    case 2, 3: kind = inBlock ? 1 : 0
                    case 4: kind = (isFloat && inBlock) ? 3 : 2
                    default: kind = 0
                    }
                }
                switch kind {
                case 0:
                    if small {
                        // lazy product packet: pmul for k = 0, then pmadd
                        acc = A(0) * B(0)
                        for k in 1..<max(1, depth) { acc = acc.addingProduct(A(k), B(k)) }
                    } else {
                        for k in 0..<depth { acc = acc.addingProduct(A(k), B(k)) }
                    }
                case 1:
                    var even: Scalar = 0, odd: Scalar = 0
                    for k in 0..<peeled {
                        if k % 2 == 0 { even = even.addingProduct(A(k), B(k)) } else { odd = odd.addingProduct(A(k), B(k)) }
                    }
                    acc = even + odd
                    for k in peeled..<depth { acc = acc.addingProduct(A(k), B(k)) }
                case 2:
                    if small {
                        // lazy coefficient: scalar redux res = p0; res += p_k
                        acc = A(0) * B(0)
                        for k in 1..<max(1, depth) { acc = acc + A(k) * B(k) }
                    } else {
                        // GEBP single row: C = 0; C = padd(pmul(a, b), C) (the scalar pmadd is not fused)
                        for k in 0..<depth { acc = acc + A(k) * B(k) }
                    }
                default:
                    var q: [Scalar] = [0, 0, 0, 0]
                    var k = 0
                    while k < endk4 {
                        for l in 0..<4 { q[l] = q[l].addingProduct(A(k + l), B(k + l)) }
                        k += 4
                    }
                    acc = (q[0] + q[1]) + (q[2] + q[3])
                    while k < depth { acc = acc.addingProduct(A(k), B(k)); k += 1 }
                }
                m.data[c * rows + r] = acc
            }
        }
        return m
    }
    static func * (a: DMatrix, s: Scalar) -> DMatrix {
        var m = a
        for i in 0..<m.data.count { m.data[i] *= s }
        return m
    }
    static func * (s: Scalar, a: DMatrix) -> DMatrix { a * s }
    static func / (a: DMatrix, s: Scalar) -> DMatrix {
        var m = a
        for i in 0..<m.data.count { m.data[i] /= s }
        return m
    }
    static func + (a: DMatrix, b: DMatrix) -> DMatrix {
        precondition(a.rows == b.rows && a.cols == b.cols, "DMatrix +: size mismatch")
        var m = a
        for i in 0..<m.data.count { m.data[i] += b.data[i] }
        return m
    }
    static func - (a: DMatrix, b: DMatrix) -> DMatrix {
        precondition(a.rows == b.rows && a.cols == b.cols, "DMatrix -: size mismatch")
        var m = a
        for i in 0..<m.data.count { m.data[i] -= b.data[i] }
        return m
    }
    static prefix func - (a: DMatrix) -> DMatrix { a * -1 }
    static func += (a: inout DMatrix, b: DMatrix) { a = a + b }
    static func -= (a: inout DMatrix, b: DMatrix) { a = a - b }

    /// Eigen squaredNorm(): cwiseAbs2().sum() with Eigen's linear-vectorised redux (alignedStart 0):
    /// two packet accumulators, then predux, then the scalar tail. Packet = 2 doubles / 4 floats.
    func squaredNorm() -> Scalar {
        let size = data.count
        if size == 0 { return 0 }
        let ps = Scalar.self == Float.self ? 4 : 2
        let alignedSize = (size / ps) * ps
        let alignedSize2 = (size / (2 * ps)) * (2 * ps)
        var res: Scalar
        if alignedSize > 0 {
            var p0 = [Scalar](repeating: 0, count: ps)
            for l in 0..<ps { p0[l] = data[l] * data[l] }
            if alignedSize > ps {
                var p1 = [Scalar](repeating: 0, count: ps)
                for l in 0..<ps { p1[l] = data[ps + l] * data[ps + l] }
                var index = 2 * ps
                while index < alignedSize2 {
                    for l in 0..<ps {
                        p0[l] = p0[l] + data[index + l] * data[index + l]
                        p1[l] = p1[l] + data[index + ps + l] * data[index + ps + l]
                    }
                    index += 2 * ps
                }
                for l in 0..<ps { p0[l] = p0[l] + p1[l] }
                if alignedSize > alignedSize2 {
                    for l in 0..<ps { p0[l] = p0[l] + data[alignedSize2 + l] * data[alignedSize2 + l] }
                }
            }
            // predux: Packet2d l0 + l1; Packet4f (l0 + l2) + (l1 + l3)
            res = ps == 2 ? p0[0] + p0[1] : (p0[0] + p0[2]) + (p0[1] + p0[3])
            for index in alignedSize..<size { res = res + data[index] * data[index] }
        } else {
            res = data[0] * data[0]
            for index in 1..<size { res = res + data[index] * data[index] }
        }
        return res
    }
    func norm() -> Scalar { squaredNorm().squareRoot() }
}

typealias MatrixXd = DMatrix<Double>
typealias MatrixXf = DMatrix<Float>
/// Eigen::VectorXd etc.: n x 1 DMatrix.
typealias VectorXd = DMatrix<Double>
typealias VectorXf = DMatrix<Float>

// MARK: - simd conversions

extension DMatrix where Scalar == Double {
    init(_ m: Matrix3d) {
        self.init(3, 3)
        for c in 0..<3 { for r in 0..<3 { self[r, c] = m[c][r] } }
    }
    init(_ v: Vector3d) { self.init(vector: [v.x, v.y, v.z]) }
    func toMatrix3d() -> Matrix3d {
        precondition(rows == 3 && cols == 3, "DMatrix: not 3x3")
        return Matrix3d(Vector3d(self[0, 0], self[1, 0], self[2, 0]), Vector3d(self[0, 1], self[1, 1], self[2, 1]),
                        Vector3d(self[0, 2], self[1, 2], self[2, 2]))
    }
    /// The 3x3 block at (r0, c0) as simd.
    func block3x3(_ r0: Int, _ c0: Int) -> Matrix3d { block(r0, c0, 3, 3).toMatrix3d() }
    /// The 3 x 1 segment at row r0 of column c as simd.
    func segment3(_ r0: Int, _ c: Int = 0) -> Vector3d { Vector3d(self[r0, c], self[r0 + 1, c], self[r0 + 2, c]) }
    mutating func setBlock(_ r0: Int, _ c0: Int, _ m: Matrix3d) {
        for c in 0..<3 { for r in 0..<3 { self[r0 + r, c0 + c] = m[c][r] } }
    }
    mutating func setSegment(_ r0: Int, _ v: Vector3d, col c: Int = 0) {
        self[r0, c] = v.x; self[r0 + 1, c] = v.y; self[r0 + 2, c] = v.z
    }
    func toFloat() -> MatrixXf {
        var m = MatrixXf(rows, cols)
        for i in 0..<data.count { m.data[i] = Float(data[i]) }
        return m
    }
}

extension DMatrix where Scalar == Float {
    init(_ m: Matrix3f) {
        self.init(3, 3)
        for c in 0..<3 { for r in 0..<3 { self[r, c] = m[c][r] } }
    }
    init(_ v: Vector3f) { self.init(vector: [v.x, v.y, v.z]) }
    func toMatrix3f() -> Matrix3f {
        precondition(rows == 3 && cols == 3, "DMatrix: not 3x3")
        return Matrix3f(Vector3f(self[0, 0], self[1, 0], self[2, 0]), Vector3f(self[0, 1], self[1, 1], self[2, 1]),
                        Vector3f(self[0, 2], self[1, 2], self[2, 2]))
    }
    func block3x3(_ r0: Int, _ c0: Int) -> Matrix3f { block(r0, c0, 3, 3).toMatrix3f() }
    func segment3(_ r0: Int, _ c: Int = 0) -> Vector3f { Vector3f(self[r0, c], self[r0 + 1, c], self[r0 + 2, c]) }
    mutating func setBlock(_ r0: Int, _ c0: Int, _ m: Matrix3f) {
        for c in 0..<3 { for r in 0..<3 { self[r0 + r, c0 + c] = m[c][r] } }
    }
    mutating func setSegment(_ r0: Int, _ v: Vector3f, col c: Int = 0) {
        self[r0, c] = v.x; self[r0 + 1, c] = v.y; self[r0 + 2, c] = v.z
    }
    func toDouble() -> MatrixXd {
        var m = MatrixXd(rows, cols)
        for i in 0..<data.count { m.data[i] = Double(data[i]) }
        return m
    }
}

// MARK: - Decompositions

/// Result of Eigen::JacobiSVD: U (rows x rows, or thin rows x min), singular values in decreasing
/// order, V (cols x cols, or thin). Eigen returns V, not V^T.
struct SVDResult<Scalar: BinaryFloatingPoint> {
    var U: DMatrix<Scalar>
    var singularValues: [Scalar]
    var V: DMatrix<Scalar>
}

/// Result of Eigen::SelfAdjointEigenSolver: eigenvalues increasing, eigenvectors as columns.
struct SelfAdjointEigenResult<Scalar: BinaryFloatingPoint> {
    var eigenvalues: [Scalar]
    var eigenvectors: DMatrix<Scalar>
}

/// Result of Eigen::EigenSolver (real parts only; ORB-SLAM3 reads .real()).
struct EigenSolverResult<Scalar: BinaryFloatingPoint> {
    var eigenvaluesReal: [Scalar]
    var eigenvectorsReal: DMatrix<Scalar>
}

// MARK: - LAPACK wrappers

/// The LAPACK calls, one thin wrapper per precision (Accelerate's CLAPACK interface).
protocol LapackReal: BinaryFloatingPoint {
    static func lapackGesvd(_ jobu: Character, _ jobvt: Character, _ m: Int, _ n: Int, _ a: inout [Self],
                            _ s: inout [Self], _ u: inout [Self], _ ldu: Int, _ vt: inout [Self], _ ldvt: Int) -> Int
    static func lapackGetrf(_ n: Int, _ a: inout [Self], _ ipiv: inout [Int32]) -> Int
    static func lapackGetri(_ n: Int, _ a: inout [Self], _ ipiv: inout [Int32]) -> Int
}

private func lapackChar(_ c: Character) -> CChar { CChar(c.asciiValue!) }

extension Double: LapackReal {
    static func lapackGesvd(_ jobu: Character, _ jobvt: Character, _ m: Int, _ n: Int, _ a: inout [Double],
                            _ s: inout [Double], _ u: inout [Double], _ ldu: Int, _ vt: inout [Double], _ ldvt: Int) -> Int {
        var ju = lapackChar(jobu), jv = lapackChar(jobvt)
        var mm = __CLPK_integer(m), nn = __CLPK_integer(n), lda = __CLPK_integer(max(1, m))
        var lu = __CLPK_integer(max(1, ldu)), lvt = __CLPK_integer(max(1, ldvt))
        var info: __CLPK_integer = 0
        var lwork: __CLPK_integer = -1
        var wq: Double = 0
        dgesvd_(&ju, &jv, &mm, &nn, &a, &lda, &s, &u, &lu, &vt, &lvt, &wq, &lwork, &info)
        lwork = __CLPK_integer(wq)
        var work = [Double](repeating: 0, count: Int(max(1, lwork)))
        dgesvd_(&ju, &jv, &mm, &nn, &a, &lda, &s, &u, &lu, &vt, &lvt, &work, &lwork, &info)
        return Int(info)
    }
    static func lapackGetrf(_ n: Int, _ a: inout [Double], _ ipiv: inout [Int32]) -> Int {
        var mm = __CLPK_integer(n), nn = __CLPK_integer(n), lda = __CLPK_integer(max(1, n)), info: __CLPK_integer = 0
        dgetrf_(&mm, &nn, &a, &lda, &ipiv, &info)
        return Int(info)
    }
    static func lapackGetri(_ n: Int, _ a: inout [Double], _ ipiv: inout [Int32]) -> Int {
        var nn = __CLPK_integer(n), lda = __CLPK_integer(max(1, n)), info: __CLPK_integer = 0
        var lwork: __CLPK_integer = -1
        var wq: Double = 0
        dgetri_(&nn, &a, &lda, &ipiv, &wq, &lwork, &info)
        lwork = __CLPK_integer(wq)
        var work = [Double](repeating: 0, count: Int(max(1, lwork)))
        dgetri_(&nn, &a, &lda, &ipiv, &work, &lwork, &info)
        return Int(info)
    }
}

extension Float: LapackReal {
    static func lapackGesvd(_ jobu: Character, _ jobvt: Character, _ m: Int, _ n: Int, _ a: inout [Float],
                            _ s: inout [Float], _ u: inout [Float], _ ldu: Int, _ vt: inout [Float], _ ldvt: Int) -> Int {
        var ju = lapackChar(jobu), jv = lapackChar(jobvt)
        var mm = __CLPK_integer(m), nn = __CLPK_integer(n), lda = __CLPK_integer(max(1, m))
        var lu = __CLPK_integer(max(1, ldu)), lvt = __CLPK_integer(max(1, ldvt))
        var info: __CLPK_integer = 0
        var lwork: __CLPK_integer = -1
        var wq: Float = 0
        sgesvd_(&ju, &jv, &mm, &nn, &a, &lda, &s, &u, &lu, &vt, &lvt, &wq, &lwork, &info)
        lwork = __CLPK_integer(wq)
        var work = [Float](repeating: 0, count: Int(max(1, lwork)))
        sgesvd_(&ju, &jv, &mm, &nn, &a, &lda, &s, &u, &lu, &vt, &lvt, &work, &lwork, &info)
        return Int(info)
    }
    static func lapackGetrf(_ n: Int, _ a: inout [Float], _ ipiv: inout [Int32]) -> Int {
        var mm = __CLPK_integer(n), nn = __CLPK_integer(n), lda = __CLPK_integer(max(1, n)), info: __CLPK_integer = 0
        sgetrf_(&mm, &nn, &a, &lda, &ipiv, &info)
        return Int(info)
    }
    static func lapackGetri(_ n: Int, _ a: inout [Float], _ ipiv: inout [Int32]) -> Int {
        var nn = __CLPK_integer(n), lda = __CLPK_integer(max(1, n)), info: __CLPK_integer = 0
        var lwork: __CLPK_integer = -1
        var wq: Float = 0
        sgetri_(&nn, &a, &lda, &ipiv, &wq, &lwork, &info)
        lwork = __CLPK_integer(wq)
        var work = [Float](repeating: 0, count: Int(max(1, lwork)))
        sgetri_(&nn, &a, &lda, &ipiv, &work, &lwork, &info)
        return Int(info)
    }
}

extension DMatrix where Scalar: LapackReal {
    /// JacobiSVD through gesvd: full (jobu/jobvt 'A') or thin ('S') U and V, singular values descending.
    fileprivate func svdImpl(computeU: Bool, computeV: Bool, thin: Bool) -> SVDResult<Scalar> {
        let m = rows, n = cols, k = Swift.min(m, n)
        var a = data
        var s = [Scalar](repeating: 0, count: k)
        let ucols = thin ? k : m
        let vtrows = thin ? k : n
        var u = [Scalar](repeating: 0, count: computeU ? m * ucols : 1)
        var vt = [Scalar](repeating: 0, count: computeV ? vtrows * n : 1)
        let info = Scalar.lapackGesvd(computeU ? (thin ? "S" : "A") : "N", computeV ? (thin ? "S" : "A") : "N",
                                      m, n, &a, &s, &u, m, &vt, computeV ? vtrows : 1)
        precondition(info >= 0, "gesvd: illegal argument")
        var U = DMatrix(0, 0)
        if computeU { U = DMatrix(m, ucols); U.data = u }
        var V = DMatrix(0, 0)
        if computeV {
            // V = VT^T: VT is vtrows x n (column-major, leading dimension vtrows)
            V = DMatrix(n, vtrows)
            for r in 0..<vtrows { for c in 0..<n { V.data[r * n + c] = vt[c * vtrows + r] } }
        }
        return SVDResult(U: U, singularValues: s, V: V)
    }

    /// Eigen inverse() of a dynamic square matrix: PartialPivLU, here getrf + getri.
    /// A singular matrix gives NaN (Eigen: inf / NaN from the zero pivot).
    fileprivate func inverseImpl() -> DMatrix {
        precondition(rows == cols, "inverse: not square")
        let n = rows
        var a = data
        var ipiv = [Int32](repeating: 0, count: n)
        var info = Scalar.lapackGetrf(n, &a, &ipiv)
        if info == 0 { info = Scalar.lapackGetri(n, &a, &ipiv) }
        var r = DMatrix(n, n)
        if info != 0 { for i in 0..<r.data.count { r.data[i] = Scalar.nan } } else { r.data = a }
        return r
    }

    /// PartialPivLU::determinant: sign of the permutation times the product of the diagonal of U.
    fileprivate func determinantImpl() -> Scalar {
        precondition(rows == cols, "determinant: not square")
        let n = rows
        if n == 0 { return 1 }
        var a = data
        var ipiv = [Int32](repeating: 0, count: n)
        _ = Scalar.lapackGetrf(n, &a, &ipiv)
        var detP: Scalar = 1
        for i in 0..<n where Int(ipiv[i]) != i + 1 { detP = -detP }
        var prod = a[0]
        for i in 1..<n { prod = prod * a[i * n + i] }
        return detP * prod
    }
}

// MARK: - LDLT (Eigen/src/Cholesky/LDLT.h)

/// Eigen::LDLT<MatrixXd> (Eigen/src/Cholesky/LDLT.h), ported: diagonal pivoting, isPositive(), solve().
struct LDLTDecomposition {
    /// internal::SignMatrix
    enum SignMatrix { case PositiveSemiDef, NegativeSemiDef, ZeroSign, Indefinite }

    var n: Int = 0
    /// m_matrix: the strictly lower part is L (unit diagonal not stored), the diagonal is D.
    var matrix = MatrixXd(0, 0)
    /// m_transpositions
    var transpositions: [Int] = []
    var sign: SignMatrix = .ZeroSign
    /// m_info == Success
    var success: Bool = true
    /// m_l1_norm
    var l1Norm: Double = 0

    /// LDLT::isPositive(): no negative pivot.
    func isPositive() -> Bool { sign == .PositiveSemiDef || sign == .ZeroSign }
    /// LDLT::info() == Success
    func succeeded() -> Bool { success }

    /// LDLT::compute (uses the lower triangle only).
    init(_ a: MatrixXd) {
        precondition(a.rows == a.cols, "LDLT: not square")
        n = a.rows
        matrix = a
        // m_l1_norm: max abs column sum of the selfadjoint matrix (lower triangle)
        l1Norm = 0
        for col in 0..<n {
            var colSum = 0.0
            if n - col > 0 {
                var acc = 0.0
                var first = true
                for r in col..<n {
                    let v = abs(matrix[r, col])
                    if first { acc = v; first = false } else { acc = acc + v }
                }
                colSum = acc
            }
            var rowSum = 0.0
            if col > 0 {
                var acc = abs(matrix[col, 0])
                for c in 1..<col { acc = acc + abs(matrix[col, c]) }
                rowSum = acc
            }
            let absColSum = colSum + rowSum
            if absColSum > l1Norm { l1Norm = absColSum }
        }
        transpositions = [Int](repeating: 0, count: n)
        sign = .ZeroSign
        success = LDLTDecomposition.unblocked(&matrix, &transpositions, &sign)
    }
    init() {}

    /// ldlt_inplace<Lower>::unblocked (LDLT.h).
    private static func unblocked(_ mat: inout MatrixXd, _ transpositions: inout [Int], _ sign: inout SignMatrix) -> Bool {
        let size = mat.rows
        var foundZeroPivot = false
        var ret = true

        if size <= 1 {
            for i in 0..<transpositions.count { transpositions[i] = i }
            if size == 0 { sign = .ZeroSign }
            else if mat[0, 0] > 0 { sign = .PositiveSemiDef }
            else if mat[0, 0] < 0 { sign = .NegativeSemiDef }
            else { sign = .ZeroSign }
            return true
        }

        for k in 0..<size {
            // Find largest diagonal element (maxCoeff: first maximum, "value > res")
            var indexOfBiggest = k
            var best = abs(mat[k, k])
            if k + 1 < size {
                for i in (k + 1)..<size {
                    let v = abs(mat[i, i])
                    if v > best { best = v; indexOfBiggest = i }
                }
            }
            transpositions[k] = indexOfBiggest
            if k != indexOfBiggest {
                // apply the transposition while taking care to consider only the lower triangular part
                let s = size - indexOfBiggest - 1
                for j in 0..<k {
                    let t = mat[k, j]; mat[k, j] = mat[indexOfBiggest, j]; mat[indexOfBiggest, j] = t
                }
                // mat.col(k).tail(s) swap mat.col(biggest).tail(s)
                for j in (size - s)..<size where s > 0 {
                    let t = mat[j, k]; mat[j, k] = mat[j, indexOfBiggest]; mat[j, indexOfBiggest] = t
                }
                let t = mat[k, k]; mat[k, k] = mat[indexOfBiggest, indexOfBiggest]; mat[indexOfBiggest, indexOfBiggest] = t
                var i = k + 1
                while i < indexOfBiggest {
                    let tmp = mat[i, k]
                    mat[i, k] = mat[indexOfBiggest, i]
                    mat[indexOfBiggest, i] = tmp
                    i += 1
                }
            }

            // partition the matrix: A21 = mat(k+1.., k), A10 = mat(k, 0..<k), A20 = mat(k+1.., 0..<k)
            let rs = size - k - 1
            if k > 0 {
                // temp.head(k) = mat.diagonal().head(k).asDiagonal() * A10.adjoint()
                var temp = [Double](repeating: 0, count: k)
                for j in 0..<k { temp[j] = mat[j, j] * mat[k, j] }
                // mat(k,k) -= (A10 * temp.head(k)).value(): inner product summed in index order
                var dot = mat[k, 0] * temp[0]
                for j in 1..<k { dot = dot + mat[k, j] * temp[j] }
                mat[k, k] = mat[k, k] - dot
                if rs > 0 {
                    // A21.noalias() -= A20 * temp.head(k): column-major GEMV kernel with alpha = -1
                    let ld = mat.rows
                    mat.data.withUnsafeMutableBufferPointer { mp in
                        let base = mp.baseAddress!
                        temp.withUnsafeBufferPointer { tp in
                            gemvColMajor(rs, k, UnsafePointer(base + (k + 1)), ld, tp.baseAddress!, base + (k * ld + k + 1), -1.0)
                        }
                    }
                }
            }

            // In some previous versions of Eigen the scaling was omitted if the pivot was small.
            let realAkk = mat[k, k]
            let pivotIsValid = abs(realAkk) > 0

            if k == 0 && !pivotIsValid {
                // The entire diagonal is zero, there is nothing more to do except filling the
                // transpositions, and checking whether the matrix is zero.
                sign = .ZeroSign
                for j in 0..<size {
                    transpositions[j] = j
                    var allZero = true
                    if j + 1 < size { for r in (j + 1)..<size where !(mat[r, j] == 0) { allZero = false } }
                    ret = ret && allZero
                }
                return ret
            }

            if rs > 0 && pivotIsValid {
                for r in (k + 1)..<size { mat[r, k] = mat[r, k] / realAkk }
            } else if rs > 0 {
                var allZero = true
                for r in (k + 1)..<size where !(mat[r, k] == 0) { allZero = false }
                ret = ret && allZero
            }

            if foundZeroPivot && pivotIsValid { ret = false }  // factorization failed
            else if !pivotIsValid { foundZeroPivot = true }

            switch sign {
            case .PositiveSemiDef:
                if realAkk < 0 { sign = .Indefinite }
            case .NegativeSemiDef:
                if realAkk > 0 { sign = .Indefinite }
            case .ZeroSign:
                if realAkk > 0 { sign = .PositiveSemiDef }
                else if realAkk < 0 { sign = .NegativeSemiDef }
            case .Indefinite:
                break
            }
        }
        return ret
    }

    /// LDLT::solve(b) = _solve_impl_transposed<true>: dst = P b; L^-1; pseudo-inverse of D; L^-T; P^T.
    /// The triangular solves are Eigen's triangular_solve_vector (panels of 8, GEMV kernels for the
    /// rest), applied to each column of b: bit-exact for a vector b (g2o's LinearSolverDense, MLPnP).
    /// For several columns Eigen uses the blocked triangular_solve_matrix instead, which agrees only to
    /// rounding.
    func solve(_ b: MatrixXd) -> MatrixXd {
        precondition(b.rows == n, "LDLT solve: size mismatch")
        var dst = b
        if n == 0 { return dst }
        let nc = dst.cols
        // dst = P b
        for i in 0..<transpositions.count where transpositions[i] != i {
            for c in 0..<nc { let t = dst[i, c]; dst[i, c] = dst[transpositions[i], c]; dst[transpositions[i], c] = t }
        }
        let tolerance = Double.leastNormalMagnitude   // (std::numeric_limits<RealScalar>::min)()
        matrix.data.withUnsafeBufferPointer { lp in
            let L = lp.baseAddress!
            dst.data.withUnsafeMutableBufferPointer { dp in
                for c in 0..<nc {
                    let x = dp.baseAddress! + c * n
                    // dst = L^-1 (P b): matrixL() is unit lower, column-major
                    triangularSolveColMajorUnitLower(n, L, n, x)
                    // dst = D^-1 (...): pseudo-inverse of D
                    for i in 0..<n {
                        let d = L[i * n + i]
                        if abs(d) > tolerance { x[i] = x[i] / d } else { x[i] = 0 }
                    }
                    // dst = L^-T (...): matrixL().transpose() is unit upper, row-major over the same storage
                    triangularSolveRowMajorUnitUpper(n, L, n, x)
                }
            }
        }
        // dst = P^T (...)
        var i = transpositions.count - 1
        while i >= 0 {
            if transpositions[i] != i {
                for c in 0..<nc { let t = dst[i, c]; dst[i, c] = dst[transpositions[i], c]; dst[transpositions[i], c] = t }
            }
            i -= 1
        }
        return dst
    }
}

/// EIGEN_TUNE_TRIANGULAR_PANEL_WIDTH
private let triangularPanelWidth = 8

/// triangular_solve_vector<..., OnTheLeft, UnitLower, false, ColMajor>::run (TriangularSolverVector.h):
/// solves L x = rhs in place; L(i, j) = lhs[j * lhsStride + i].
private func triangularSolveColMajorUnitLower(_ size: Int, _ lhs: UnsafePointer<Double>, _ lhsStride: Int,
                                              _ rhs: UnsafeMutablePointer<Double>) {
    var pi = 0
    while pi < size {
        let actualPanelWidth = min(size - pi, triangularPanelWidth)
        let startBlock = pi
        let endBlock = pi + actualPanelWidth
        for k in 0..<actualPanelWidth {
            let i = pi + k
            if rhs[i] != 0 {   // numext::not_equal_strict
                let r = actualPanelWidth - k - 1
                let s = i + 1
                // Map(rhs+s, r) -= rhs[i] * lhs.col(i).segment(s, r): element-wise, not fused
                if r > 0 { for q in 0..<r { rhs[s + q] = rhs[s + q] - rhs[i] * lhs[i * lhsStride + s + q] } }
            }
        }
        let r = size - endBlock
        if r > 0 {
            gemvColMajor(r, actualPanelWidth, lhs + (startBlock * lhsStride + endBlock), lhsStride,
                         UnsafePointer(rhs + startBlock), rhs + endBlock, -1)
        }
        pi += triangularPanelWidth
    }
}

/// triangular_solve_vector<..., OnTheLeft, UnitUpper, false, RowMajor>::run (TriangularSolverVector.h)
/// for U = L^T stored as the column-major L: U(i, j) = lhs[i * lhsStride + j]; solves U x = rhs in place.
private func triangularSolveRowMajorUnitUpper(_ size: Int, _ lhs: UnsafePointer<Double>, _ lhsStride: Int,
                                              _ rhs: UnsafeMutablePointer<Double>) {
    var pi = size
    while pi > 0 {
        let actualPanelWidth = min(pi, triangularPanelWidth)
        let r = size - pi
        if r > 0 {
            let startRow = pi - actualPanelWidth
            let startCol = pi
            gemvRowMajor(actualPanelWidth, r, lhs + (startRow * lhsStride + startCol), lhsStride,
                         UnsafePointer(rhs + startCol), rhs + startRow, -1)
        }
        for k in 0..<actualPanelWidth {
            let i = pi - k - 1
            let s = i + 1
            if k > 0 {
                // rhs[i] -= (lhs.row(i).segment(s,k).transpose().cwiseProduct(rhs.segment(s,k))).sum()
                rhs[i] = rhs[i] - reduxSumOfProducts(k, lhs + (i * lhsStride + s), UnsafePointer(rhs + s))
            }
            // unit diagonal: no division
        }
        pi -= triangularPanelWidth
    }
}

/// (a.cwiseProduct(b)).sum() over two contiguous double vectors: redux_impl<LinearVectorizedTraversal,
/// NoUnrolling> (Redux.h) with Packet2d, alignedStart 0: two packet accumulators, predux, scalar tail;
/// products and sums are not fused.
private func reduxSumOfProducts(_ size: Int, _ a: UnsafePointer<Double>, _ b: UnsafePointer<Double>) -> Double {
    let ps = 2
    let alignedSize2 = (size / (2 * ps)) * (2 * ps)
    let alignedSize = (size / ps) * ps
    var res: Double
    if alignedSize > 0 {
        var p00 = a[0] * b[0], p01 = a[1] * b[1]
        if alignedSize > ps {
            var p10 = a[2] * b[2], p11 = a[3] * b[3]
            var index = 2 * ps
            while index < alignedSize2 {
                p00 = p00 + a[index] * b[index]; p01 = p01 + a[index + 1] * b[index + 1]
                p10 = p10 + a[index + 2] * b[index + 2]; p11 = p11 + a[index + 3] * b[index + 3]
                index += 2 * ps
            }
            p00 = p00 + p10; p01 = p01 + p11
            if alignedSize > alignedSize2 {
                p00 = p00 + a[alignedSize2] * b[alignedSize2]
                p01 = p01 + a[alignedSize2 + 1] * b[alignedSize2 + 1]
            }
        }
        res = p00 + p01   // predux<Packet2d>
        var index = alignedSize
        while index < size { res = res + a[index] * b[index]; index += 1 }
    } else {
        res = a[0] * b[0]
        var index = 1
        while index < size { res = res + a[index] * b[index]; index += 1 }
    }
    return res
}

/// general_matrix_vector_product<ColMajor>::run (GeneralMatrixVector.h): res += alpha * A x, with
/// A(i, j) = lhs[j * lhsStride + i]. Packet = 2 doubles / 4 floats (plus a 2-float half packet). Rows in
/// (half) packets: c = fma chain over the columns of a block from zero, res = fma(c, alpha, res); the
/// remaining rows: c += a * x (not fused), res = fma(alpha, c, res). Columns in blocks of block_cols.
func gemvColMajor<T: BinaryFloatingPoint>(_ rows: Int, _ cols: Int, _ lhs: UnsafePointer<T>, _ lhsStride: Int,
                                          _ x: UnsafePointer<T>, _ res: UnsafeMutablePointer<T>, _ alpha: T) {
    let isFloat = T.self == Float.self
    let P = isFloat ? 4 : 2
    let blockCols = cols < 128 ? cols : (lhsStride * MemoryLayout<T>.size < 32000 ? 16 : 4)
    let packetRows = (rows / P) * P
    var vectorRows = packetRows
    if isFloat && rows - packetRows >= 2 { vectorRows += 2 }   // HasHalf (Packet2f)
    var j2 = 0
    while j2 < cols {
        let jend = min(j2 + blockCols, cols)
        for i in 0..<rows {
            var c: T = 0
            if i < vectorRows {
                for j in j2..<jend { c = c.addingProduct(lhs[j * lhsStride + i], x[j]) }
                res[i] = res[i].addingProduct(c, alpha)
            } else {
                for j in j2..<jend { c = c + lhs[j * lhsStride + i] * x[j] }
                res[i] = res[i].addingProduct(alpha, c)
            }
        }
        j2 += blockCols
    }
}

/// general_matrix_vector_product<RowMajor>::run (GeneralMatrixVector.h): res += alpha * A x, with
/// A(i, j) = lhs[i * lhsStride + j]. Per row: P lanes of fma over the full packets of x (lane l takes
/// j = l mod P), predux ((l0 + l2) + (l1 + l3) for floats), for a single trailing row (not in a group
/// of 8, 4 or 2 rows) of floats also a half packet, then the scalar tail c += a * x (not fused), and
/// res = fma(alpha, c, res).
func gemvRowMajor<T: BinaryFloatingPoint>(_ rows: Int, _ cols: Int, _ lhs: UnsafePointer<T>, _ lhsStride: Int,
                                          _ x: UnsafePointer<T>, _ res: UnsafeMutablePointer<T>, _ alpha: T) {
    let isFloat = T.self == Float.self
    let P = isFloat ? 4 : 2
    let n8 = lhsStride * MemoryLayout<T>.size > 32000 ? 0 : rows - 7
    let n4 = rows - 3, n2 = rows - 1
    // first row that is processed on its own (after the groups of 8, 4 and 2 rows)
    var i = 0
    while i < n8 { i += 8 }
    while i < n4 { i += 4 }
    while i < n2 { i += 2 }
    let firstSingle = i
    for r in 0..<rows {
        let row = lhs + r * lhsStride
        var l0: T = 0, l1: T = 0, l2: T = 0, l3: T = 0
        var j = 0
        while j + P <= cols {
            l0 = l0.addingProduct(row[j], x[j])
            l1 = l1.addingProduct(row[j + 1], x[j + 1])
            if isFloat {
                l2 = l2.addingProduct(row[j + 2], x[j + 2])
                l3 = l3.addingProduct(row[j + 3], x[j + 3])
            }
            j += P
        }
        var cc: T = isFloat ? (l0 + l2) + (l1 + l3) : l0 + l1
        if isFloat && r >= firstSingle {
            var h0: T = 0, h1: T = 0
            while j + 2 <= cols {
                h0 = h0.addingProduct(row[j], x[j]); h1 = h1.addingProduct(row[j + 1], x[j + 1])
                j += 2
            }
            cc = cc + (h0 + h1)
        }
        while j < cols { cc = cc + row[j] * x[j]; j += 1 }
        res[r] = res[r].addingProduct(alpha, cc)
    }
}

// MARK: - Dense decompositions

extension DMatrix where Scalar == Double {
    /// Eigen::JacobiSVD<MatrixXd>(A, ComputeFullU|ComputeFullV) or thin; LAPACK dgesvd.
    func jacobiSVD(computeU: Bool, computeV: Bool, thin: Bool = false) -> SVDResult<Double> {
        svdImpl(computeU: computeU, computeV: computeV, thin: thin)
    }
    /// Eigen::SelfAdjointEigenSolver (LAPACK dsyevd; uses the lower triangle like Eigen).
    func selfAdjointEigen() -> SelfAdjointEigenResult<Double> {
        precondition(rows == cols, "selfAdjointEigen: not square")
        let n = rows
        var jobz = lapackChar("V"), uplo = lapackChar("L")
        var nn = __CLPK_integer(n), lda = __CLPK_integer(max(1, n)), info: __CLPK_integer = 0
        var a = data
        var w = [Double](repeating: 0, count: n)
        var lwork: __CLPK_integer = -1, liwork: __CLPK_integer = -1
        var wq: Double = 0, iwq: __CLPK_integer = 0
        dsyevd_(&jobz, &uplo, &nn, &a, &lda, &w, &wq, &lwork, &iwq, &liwork, &info)
        lwork = __CLPK_integer(wq)
        liwork = iwq
        var work = [Double](repeating: 0, count: Int(max(1, lwork)))
        var iwork = [__CLPK_integer](repeating: 0, count: Int(max(1, liwork)))
        dsyevd_(&jobz, &uplo, &nn, &a, &lda, &w, &work, &lwork, &iwork, &liwork, &info)
        var v = MatrixXd(n, n)
        v.data = a
        return SelfAdjointEigenResult(eigenvalues: w, eigenvectors: v)
    }
    /// Eigen::LDLT (port of Eigen's algorithm, not LAPACK).
    func ldlt() -> LDLTDecomposition { LDLTDecomposition(self) }
    /// Eigen::JacobiSVD<MatrixXd, HouseholderQRPreconditioner>(row, ComputeFullV).matrixV() for a 1 x n
    /// row (MLPnPsolver: the nullspace of a bearing vector is columns 1..n-1). The null space has no
    /// unique basis, so LAPACK would give a different one; this is Eigen's computation, bit-exact:
    /// the row is scaled by its largest |entry|, the preconditioner takes the HouseholderQR of its adjoint
    /// (makeHouseholderInPlace: beta = -sign(c0) sqrt(c0^2 + |tail|^2), essential = tail / (c0 - beta),
    /// tau = (beta - c0) / beta), and V = householderQ() = I - tau [1; e] [1; e]^T evaluated as Eigen's
    /// applyHouseholderOnTheLeft does on the identity. There is no Jacobi sweep for a 1 x n matrix, and
    /// the sign fix of step 3 changes only U.
    static func jacobiSVDHouseholderQRFullV(row v: [Double]) -> MatrixXd {
        let n = v.count
        precondition(n >= 1, "jacobiSVDHouseholderQRFullV: empty row")
        var V = MatrixXd.identity(n)
        // RealScalar scale = matrix.cwiseAbs().maxCoeff(); if (scale == 0) scale = 1
        var scale = abs(v[0])
        for i in 1..<max(1, n) where abs(v[i]) > scale { scale = abs(v[i]) }
        if scale == 0 { scale = 1 }
        if n == 1 { return V }
        let a = v.map { $0 / scale }   // m_scaledMatrix = matrix / scale; m_adjoint = its adjoint
        // makeHouseholder: tail.squaredNorm() (linear vectorised redux), c0
        let c0 = a[0]
        let tailSqNorm: Double = a.withUnsafeBufferPointer { p in
            reduxSumOfProducts(n - 1, p.baseAddress! + 1, p.baseAddress! + 1)
        }
        if tailSqNorm <= Double.leastNormalMagnitude { return V }   // tau = 0: householderQ() = I
        var beta = (c0 * c0 + tailSqNorm).squareRoot()
        if c0 >= 0 { beta = -beta }
        let denom = c0 - beta
        let e = (1..<n).map { a[$0] / denom }
        let tau = (beta - c0) / beta
        // applyHouseholderOnTheLeft(essential, tau) on dst = I: tmp = e^T * bottom + row(0) = [1, e];
        // row(0) -= tau * tmp; bottom -= (tau * essential) * tmp
        var tmp = [Double](repeating: 0, count: n)
        tmp[0] = 1
        for j in 1..<n { tmp[j] = e[j - 1] }
        for j in 0..<n { V[0, j] = V[0, j] - tau * tmp[j] }
        let te = e.map { tau * $0 }
        for j in 0..<n { for i in 1..<n { V[i, j] = V[i, j] - tmp[j] * te[i - 1] } }
        return V
    }

    /// Eigen inverse() of a dynamic matrix (PartialPivLU): LAPACK dgetrf + dgetri.
    func inverse() -> MatrixXd { inverseImpl() }
    /// determinant() via LU.
    func determinant() -> Double { determinantImpl() }
}

extension DMatrix where Scalar == Float {
    /// Eigen::JacobiSVD<MatrixXf / Matrix3f / Matrix4f>: LAPACK sgesvd (single precision like Eigen).
    func jacobiSVD(computeU: Bool, computeV: Bool, thin: Bool = false) -> SVDResult<Float> {
        svdImpl(computeU: computeU, computeV: computeV, thin: thin)
    }
    /// Eigen::EigenSolver<Matrix4f> (Sim3Solver): LAPACK sgeev, real parts.
    /// A complex pair of eigenvalues (wr +- i wi) has the eigenvectors re +- i im in columns j, j+1 of
    /// LAPACK's VR; the real part of both is column j.
    func eigenSolver() -> EigenSolverResult<Float> {
        precondition(rows == cols, "eigenSolver: not square")
        let n = rows
        var jobvl = lapackChar("N"), jobvr = lapackChar("V")
        var nn = __CLPK_integer(n), lda = __CLPK_integer(max(1, n)), info: __CLPK_integer = 0
        var ldvl: __CLPK_integer = 1, ldvr = __CLPK_integer(max(1, n))
        var a = data
        var wr = [Float](repeating: 0, count: n), wi = [Float](repeating: 0, count: n)
        var vl: Float = 0
        var vr = [Float](repeating: 0, count: n * n)
        var lwork: __CLPK_integer = -1
        var wq: Float = 0
        sgeev_(&jobvl, &jobvr, &nn, &a, &lda, &wr, &wi, &vl, &ldvl, &vr, &ldvr, &wq, &lwork, &info)
        lwork = __CLPK_integer(wq)
        var work = [Float](repeating: 0, count: Int(max(1, lwork)))
        sgeev_(&jobvl, &jobvr, &nn, &a, &lda, &wr, &wi, &vl, &ldvl, &vr, &ldvr, &work, &lwork, &info)
        var vecs = MatrixXf(n, n)
        var j = 0
        while j < n {
            if wi[j] == 0 {
                for r in 0..<n { vecs[r, j] = vr[j * n + r] }
                j += 1
            } else {
                for r in 0..<n {
                    vecs[r, j] = vr[j * n + r]
                    if j + 1 < n { vecs[r, j + 1] = vr[j * n + r] }
                }
                j += 2
            }
        }
        return EigenSolverResult(eigenvaluesReal: wr, eigenvectorsReal: vecs)
    }
    func inverse() -> MatrixXf { inverseImpl() }
}

// MARK: - Fixed-size PartialPivLU inverse and SelfAdjointEigenSolver (Eigen 3.4.0, bit-exact ports)

extension DMatrix where Scalar == Double {
    /// Eigen 3.4 `Matrix<double, N, N>::inverse()` for a fixed N from 5 to 12 (EdgeInertial's 9 x 9
    /// information): compute_inverse<.., Dynamic size> = `partialPivLu().inverse()`.
    /// - partial_lu_impl<.., N>::unblocked_lu (N <= 16: no blocking): for k < N - 1 the first largest
    ///   |a_ik| as pivot, the row swap, the column divided by the pivot, the rank-1 update
    ///   a_ij - a_ik * a_kj (not fused); the last pivot is k itself.
    /// - solve(Identity): P * I, then triangular_solve_matrix<OnTheLeft> for the unit lower and the upper
    ///   factor with kc = N (gemm_blocking_space of a fixed size) and SmallPanelWidth = max(mr, nr) = 6
    ///   (gebp_traits<double, double> on arm64: mr = 3 packets of 2, nr = 4): inside a panel
    ///   x_i *= 1 / u_ii (1 for the unit diagonal) and r_t = fma(-x_i, l_ti, r_t); the rows below
    ///   (lower) / above (upper) a panel are updated by gebp_kernel with alpha = -1: the accumulator of
    ///   rows in 2-row packets is a fused chain over the panel columns, the accumulator of a single
    ///   remaining row a plain multiply-then-add chain (the scalar conj_helper::pmadd is pmul + padd),
    ///   and res = res - acc. Panels have depth <= 6 < pk = 8, so gebp's split accumulators never occur.
    /// A zero pivot gives inf / NaN, as in Eigen.
    func eigenFixedInverse() -> MatrixXd {
        precondition(rows == cols && rows >= 1 && rows <= 12, "eigenFixedInverse: N x N with N <= 12")
        let n = rows
        var lu = data
        var transp = [Int](repeating: 0, count: n)
        // unblocked_lu (UnBlockedAtCompileTime: endk = size - 1)
        for k in 0..<(n - 1) {
            var best = abs(lu[k * n + k])
            var rowOfBiggest = k
            var r = k + 1
            while r < n {
                let v = abs(lu[k * n + r])
                if v > best { best = v; rowOfBiggest = r }
                r += 1
            }
            transp[k] = rowOfBiggest
            if best != 0 {
                if k != rowOfBiggest {
                    for c in 0..<n { lu.swapAt(c * n + k, c * n + rowOfBiggest) }
                }
                let piv = lu[k * n + k]
                for i in (k + 1)..<n { lu[k * n + i] = lu[k * n + i] / piv }
            }
            for j in (k + 1)..<n {
                let rj = lu[j * n + k]
                for i in (k + 1)..<n { lu[j * n + i] = lu[j * n + i] - rj * lu[k * n + i] }
            }
        }
        transp[n - 1] = n - 1
        // dst = P * Identity
        var x = [Double](repeating: 0, count: n * n)
        for i in 0..<n { x[i * n + i] = 1 }
        for k in 0..<n where transp[k] != k {
            let t2 = transp[k]
            for c in 0..<n { x.swapAt(c * n + k, c * n + t2) }
        }
        let panelWidth = 6
        // gebp update: x(t, j) -= sum_{k in kr} tri(t, k) * x(k, j) for t in tr; rows in 2-row packets fused.
        func gebpSub(_ tr: Range<Int>, _ kr: Range<Int>) {
            let packetRows = (tr.count / 2) * 2
            for (q, t) in tr.enumerated() {
                let fused = q < packetRows
                for j in 0..<n {
                    var acc = 0.0
                    for k in kr {
                        acc = fused ? acc.addingProduct(lu[k * n + t], x[j * n + k]) : acc + lu[k * n + t] * x[j * n + k]
                    }
                    x[j * n + t] = x[j * n + t] - acc
                }
            }
        }
        // unit lower solve
        var k1 = 0
        while k1 < n {
            let pw = Swift.min(n - k1, panelWidth)
            for k in 0..<pw {
                let i = k1 + k
                for j in 0..<n {
                    let b = x[j * n + i]
                    var t = i + 1
                    while t < k1 + pw { x[j * n + t] = x[j * n + t].addingProduct(-b, lu[i * n + t]); t += 1 }
                }
            }
            if n - k1 - pw > 0 { gebpSub((k1 + pw)..<n, k1..<(k1 + pw)) }
            k1 += pw
        }
        // upper solve
        k1 = 0
        while k1 < n {
            let pw = Swift.min(n - k1, panelWidth)
            for k in 0..<pw {
                let i = n - k1 - k - 1
                let rs = pw - k - 1
                let s = i - rs
                let a = 1.0 / lu[i * n + i]
                for j in 0..<n {
                    x[j * n + i] *= a
                    let b = x[j * n + i]
                    for t in s..<i { x[j * n + t] = x[j * n + t].addingProduct(-b, lu[i * n + t]) }
                }
            }
            let lengthTarget = n - k1 - pw
            if lengthTarget > 0 { gebpSub(0..<lengthTarget, lengthTarget..<(lengthTarget + pw)) }
            k1 += pw
        }
        var res = MatrixXd(n, n)
        res.data = x
        return res
    }

    /// Eigen 3.4 `SelfAdjointEigenSolver<Matrix<double, N, N>>(A)` (ComputeEigenvectors) for a fixed
    /// N >= 4 (EdgeInertial N = 9, ConstraintPoseImu N = 15), operation by operation
    /// (Eigenvalues/SelfAdjointEigenSolver.h, Tridiagonalization.h, Householder/*.h):
    /// - the lower triangle scaled by its largest |entry|;
    /// - tridiagonalization_inplace: per column makeHouseholderInPlace (squaredNorm as Redux.h's
    ///   vectorised sum), the selfadjoint_matrix_vector_product (SelfadjointMatrixVector.h: column pairs
    ///   for j < (size - 8) & ~1 with the packet part fused and aligned on the destination, single
    ///   columns plain), the dot product correction and the rank-2 update (not fused);
    /// - the in-place HouseholderSequence evaluation (Q from the reflectors, applyHouseholderOnTheLeft
    ///   per reflector from the last one);
    /// - computeFromTridiagonal_impl: the implicit symmetric QR steps with Wilkinson shift, Q = Q * G as
    ///   a rotation of two columns (dmRotateQColumns), at most 30 N iterations, then the selection
    ///   sort of the eigenvalues (first minimum) and the scaling back.
    /// `hcoeffsAligned`: whether the solver's m_hcoeffs member is 16-byte aligned (it is for N = 9 and
    /// N = 15: Matrix<double, N-1, 1> is a multiple of 16 bytes); it decides where the packet part of
    /// the matrix-vector product starts, which only matters for N >= 11.
    func eigenSelfAdjointEigenFixed(hcoeffsAligned: Bool = true) -> SelfAdjointEigenResult<Double> {
        precondition(rows == cols && rows >= 4, "eigenSelfAdjointEigenFixed: N x N with N >= 4")
        let n = rows
        // mat = matrix.triangularView<Lower>(); scale = mat.cwiseAbs().maxCoeff()
        var mat = [Double](repeating: 0, count: n * n)
        for c in 0..<n { for r in c..<n { mat[c * n + r] = data[c * n + r] } }
        var scale = abs(mat[0])
        for q in 1..<(n * n) { let v = abs(mat[q]); if v > scale { scale = v } }
        if scale == 0 { scale = 1 }
        for c in 0..<n { for r in c..<n { mat[c * n + r] = mat[c * n + r] / scale } }

        // tridiagonalization_inplace(mat, hCoeffs)
        var hc = [Double](repeating: 0, count: n - 1)
        for i in 0..<(n - 1) {
            let rs = n - i - 1
            let v0 = i * n + i + 1          // matA.col(i).tail(rs)
            // makeHouseholderInPlace(h, beta)
            let c0 = mat[v0]
            let tailLen = rs - 1
            let tailSqNorm: Double = tailLen == 0 ? 0 : mat.withUnsafeBufferPointer { p in
                reduxSumOfProducts(tailLen, p.baseAddress! + v0 + 1, p.baseAddress! + v0 + 1)
            }
            var h: Double, beta: Double
            if tailSqNorm <= Double.leastNormalMagnitude {
                h = 0
                beta = c0
                for q in 0..<tailLen { mat[v0 + 1 + q] = 0 }
            } else {
                beta = (c0 * c0 + tailSqNorm).squareRoot()
                if c0 >= 0 { beta = -beta }
                let den = c0 - beta
                for q in 0..<tailLen { mat[v0 + 1 + q] = mat[v0 + 1 + q] / den }
                h = (beta - c0) / beta
            }
            mat[v0] = 1
            // hCoeffs.tail(rs) = corner.selfadjointView<Lower>() * (h * v)
            for q in i..<(n - 1) { hc[q] = 0 }
            mat.withUnsafeBufferPointer { mp in
                hc.withUnsafeMutableBufferPointer { hp in
                    dmSelfadjointMatVecLower(rs, mp.baseAddress! + ((i + 1) * n + i + 1), n, mp.baseAddress! + v0,
                                             hp.baseAddress! + i, h,
                                             firstAligned: { idx in ((i + idx) % 2 == 0) == hcoeffsAligned })
                }
            }
            // hCoeffs.tail(rs) += (h * -0.5 * hCoeffs.tail(rs).dot(v)) * v
            let d = hc.withUnsafeBufferPointer { hp in
                mat.withUnsafeBufferPointer { mp in reduxSumOfProducts(rs, hp.baseAddress! + i, mp.baseAddress! + v0) }
            }
            let sc = (h * -0.5) * d
            for q in 0..<rs { hc[i + q] = hc[i + q] + sc * mat[v0 + q] }
            // corner.selfadjointView<Lower>().rankUpdate(v, hCoeffs.tail(rs), -1)
            let cb = (i + 1) * n + i + 1
            for c in 0..<rs {
                let a1 = -mat[v0 + c]          // conj(alpha) * conj(u(c))
                let a2 = -hc[i + c]            // alpha * conj(v(c))
                for r in c..<rs {
                    let idx = cb + c * n + r
                    mat[idx] = mat[idx] + (a1 * hc[i + r] + a2 * mat[v0 + r])
                }
            }
            mat[v0] = beta
            hc[i] = h
        }
        var diag = [Double](repeating: 0, count: n)
        var subdiag = [Double](repeating: 0, count: n - 1)
        for q in 0..<n { diag[q] = mat[q * n + q] }
        for q in 0..<(n - 1) { subdiag[q] = mat[q * n + q + 1] }

        // mat = HouseholderSequence(mat, hCoeffs).setLength(n - 1).setShift(1), in place
        for q in 0..<n { mat[q * n + q] = 1 }
        for c in 1..<n { for r in 0..<c { mat[c * n + r] = 0 } }
        var k = n - 2
        while k >= 0 {
            let cs = n - k - 1
            dmApplyHouseholderOnTheLeft(&mat, n, k + 1, k + 1, cs, cs, k * n + k + 2, hc[k])
            for r in (k + 1)..<n { mat[k * n + r] = 0 }
            k -= 1
        }

        // computeFromTridiagonal_impl
        let maxIterations = 30
        var end = n - 1
        var start = 0
        var iter = 0
        let considerAsZero = Double.leastNormalMagnitude
        let precision_inv = 1 / Double.ulpOfOne
        while end > 0 {
            for i in start..<end {
                if abs(subdiag[i]) < considerAsZero {
                    subdiag[i] = 0
                } else {
                    let scaled_subdiag = precision_inv * subdiag[i]
                    if scaled_subdiag * scaled_subdiag <= (abs(diag[i]) + abs(diag[i + 1])) {
                        subdiag[i] = 0
                    }
                }
            }
            while end > 0 && subdiag[end - 1] == 0 { end -= 1 }
            if end <= 0 { break }
            iter += 1
            if iter > maxIterations * n { break }
            start = end - 1
            while start > 0 && subdiag[start - 1] != 0 { start -= 1 }
            dmTridiagonalQRStep(&diag, &subdiag, start, end, &mat, n)
        }
        if iter <= maxIterations * n {
            for i in 0..<(n - 1) {
                var kmin = 0
                var vmin = diag[i]
                for j in 1..<(n - i) where diag[i + j] < vmin { vmin = diag[i + j]; kmin = j }
                if kmin > 0 {
                    diag.swapAt(i, kmin + i)
                    for r in 0..<n { mat.swapAt(i * n + r, (kmin + i) * n + r) }
                }
            }
        }
        for q in 0..<n { diag[q] = diag[q] * scale }
        var V = MatrixXd(n, n)
        V.data = mat
        return SelfAdjointEigenResult(eigenvalues: diag, eigenvectors: V)
    }
}

/// selfadjoint_matrix_vector_product<double, Index, ColMajor, Lower, false, false>::run
/// (SelfadjointMatrixVector.h): res += alpha * A * rhs with the lower triangle of A (column-major,
/// stride lhsStride). Column pairs j < bound = max(0, size - 8) & ~1: the scalar products of the head
/// and tail are not fused, the 2-double packets between the first index whose res address is
/// 16-byte aligned (firstAligned) and the last full packet are (Xi = fma(A0, t0, fma(A1, t1, Xi)),
/// t2 / t3 lanes fma(A, rhs, .)); res[j] = fma(alpha, t2 + predux, res[j]). Single columns: plain
/// products and sums, res[j] = fma(alpha, t2, res[j]).
private func dmSelfadjointMatVecLower(_ size: Int, _ lhs: UnsafePointer<Double>, _ lhsStride: Int,
                                      _ rhs: UnsafePointer<Double>, _ res: UnsafeMutablePointer<Double>,
                                      _ alpha: Double, firstAligned: (Int) -> Bool) {
    let bound = Swift.max(0, size - 8) & ~1
    var j = 0
    while j < bound {
        let A0 = lhs + j * lhsStride
        let A1 = lhs + (j + 1) * lhsStride
        let t0 = alpha * rhs[j]
        let t1 = alpha * rhs[j + 1]
        var t2 = 0.0, t3 = 0.0
        var p20 = 0.0, p21 = 0.0, p30 = 0.0, p31 = 0.0
        let starti = j + 2
        let endi = size
        let alignedStart = starti + Swift.min(firstAligned(starti) ? 0 : 1, endi - starti)
        let alignedEnd = alignedStart + ((endi - alignedStart) / 2) * 2
        res[j] = res[j] + A0[j] * t0
        res[j + 1] = res[j + 1] + A1[j + 1] * t1
        res[j + 1] = res[j + 1] + A0[j + 1] * t0
        t2 = t2 + A0[j + 1] * rhs[j + 1]
        var i = starti
        while i < alignedStart {
            res[i] = res[i] + (A0[i] * t0 + A1[i] * t1)
            t2 = t2 + A0[i] * rhs[i]
            t3 = t3 + A1[i] * rhs[i]
            i += 1
        }
        while i < alignedEnd {
            for l in 0..<2 {
                res[i + l] = res[i + l].addingProduct(A1[i + l], t1).addingProduct(A0[i + l], t0)
            }
            p20 = p20.addingProduct(A0[i], rhs[i]); p21 = p21.addingProduct(A0[i + 1], rhs[i + 1])
            p30 = p30.addingProduct(A1[i], rhs[i]); p31 = p31.addingProduct(A1[i + 1], rhs[i + 1])
            i += 2
        }
        while i < endi {
            res[i] = res[i] + (A0[i] * t0 + A1[i] * t1)
            t2 = t2 + A0[i] * rhs[i]
            t3 = t3 + A1[i] * rhs[i]
            i += 1
        }
        res[j] = res[j].addingProduct(alpha, t2 + (p20 + p21))
        res[j + 1] = res[j + 1].addingProduct(alpha, t3 + (p30 + p31))
        j += 2
    }
    while j < size {
        let A0 = lhs + j * lhsStride
        let t1 = alpha * rhs[j]
        var t2 = 0.0
        res[j] = res[j] + A0[j] * t1
        var i = j + 1
        while i < size {
            res[i] = res[i] + A0[i] * t1
            t2 = t2 + A0[i] * rhs[i]
            i += 1
        }
        res[j] = res[j].addingProduct(alpha, t2)
        j += 1
    }
}

/// MatrixBase::applyHouseholderOnTheLeft(essential, tau, workspace) (Householder.h) on the nr x nc block
/// of the column-major `a` (leading dimension ld) at (r0, c0), essential part a[essOff ..< essOff + nr - 1]:
/// a single row is scaled by 1 - tau; otherwise tmp = essential^T * bottom (row-major GEMV of bottom^T),
/// tmp += row(0), row(0) -= tau * tmp, bottom -= (tau * essential) * tmp (outer product); not fused
/// except inside the GEMV.
private func dmApplyHouseholderOnTheLeft(_ a: inout [Double], _ ld: Int, _ r0: Int, _ c0: Int,
                                         _ nr: Int, _ nc: Int, _ essOff: Int, _ tau: Double) {
    if nc == 0 { return }
    if nr == 1 {
        let f = 1 - tau
        for j in 0..<nc { a[(c0 + j) * ld + r0] = a[(c0 + j) * ld + r0] * f }
        return
    }
    if tau == 0 { return }
    let m = nr - 1
    let ess = [Double](a[essOff..<(essOff + m)])
    var tmp = [Double](repeating: 0, count: nc)
    a.withUnsafeBufferPointer { ap in
        ess.withUnsafeBufferPointer { e in
            tmp.withUnsafeMutableBufferPointer { tp in
                if nc == 1 {
                    tp[0] = tp[0].addingProduct(1, reduxSumOfProducts(m, e.baseAddress!, ap.baseAddress! + (c0 * ld + r0 + 1)))
                } else {
                    gemvRowMajor(nc, m, ap.baseAddress! + (c0 * ld + r0 + 1), ld, e.baseAddress!, tp.baseAddress!, 1)
                }
            }
        }
    }
    for j in 0..<nc { tmp[j] = tmp[j] + a[(c0 + j) * ld + r0] }
    for j in 0..<nc { a[(c0 + j) * ld + r0] = a[(c0 + j) * ld + r0] - tau * tmp[j] }
    var te = [Double](repeating: 0, count: m)
    for i in 0..<m { te[i] = tau * ess[i] }
    for j in 0..<nc {
        let base = (c0 + j) * ld + r0 + 1
        for i in 0..<m { a[base + i] = a[base + i] - tmp[j] * te[i] }
    }
}

/// tridiagonal_qr_step<ColMajor> (SelfAdjointEigenSolver.h): Wilkinson shift, then makeGivens and the
/// bulge chase from start to end, each rotation applied to the columns k, k+1 of Q (n x n).
private func dmTridiagonalQRStep(_ diag: inout [Double], _ subdiag: inout [Double], _ start: Int, _ end: Int,
                                 _ Q: inout [Double], _ n: Int) {
    let td = (diag[end - 1] - diag[end]) * 0.5
    let e = subdiag[end - 1]
    var mu = diag[end]
    if td == 0 {
        mu -= abs(e)
    } else if e != 0 {
        let e2 = e * e
        // numext::hypot(td, e) = positive_real_hypot(|td|, |e|): p * sqrt(1 + qp*qp) -> fma(qp, qp, 1)
        let atd = abs(td), ae = abs(e)
        var h: Double
        if atd.isInfinite || ae.isInfinite {
            h = .infinity
        } else if atd.isNaN || ae.isNaN {
            h = .nan
        } else {
            let pp = atd < ae ? ae : atd
            if pp == 0 {
                h = 0
            } else {
                let qp = (ae < atd ? ae : atd) / pp
                h = pp * (1.0).addingProduct(qp, qp).squareRoot()
            }
        }
        if e2 == 0 {
            mu -= e / ((td + (td > 0 ? h : -h)) / e)
        } else {
            mu -= e2 / (td + (td > 0 ? h : -h))
        }
    }
    var x = diag[start] - mu
    var z = subdiag[start]
    var k = start
    while k < end && z != 0 {
        // rot.makeGivens(x, z)
        var c: Double, s: Double
        if z == 0 {
            c = x < 0 ? -1 : 1
            s = 0
        } else if x == 0 {
            c = 0
            s = z < 0 ? 1 : -1
        } else if abs(x) > abs(z) {
            let t = z / x
            var u = (1 + t * t).squareRoot()
            if x < 0 { u = -u }
            c = 1 / u
            s = -t * c
        } else {
            let t = x / z
            var u = (1 + t * t).squareRoot()
            if z < 0 { u = -u }
            s = -1 / u
            c = -t * s
        }
        // T = G' T G
        let dk = diag[k], sk = subdiag[k], dk1 = diag[k + 1]
        let sdk = (c * sk).addingProduct(s, dk)
        let dkp1 = (c * dk1).addingProduct(s, sk)
        let inner1 = (-(s * sk)).addingProduct(c, dk)
        let inner2 = (-(s * dk1)).addingProduct(c, sk)
        diag[k] = (-(s * inner2)).addingProduct(c, inner1)
        diag[k + 1] = (c * dkp1).addingProduct(s, sdk)
        subdiag[k] = (-(s * dkp1)).addingProduct(c, sdk)
        if k > start {
            subdiag[k - 1] = (-(s * z)).addingProduct(c, subdiag[k - 1])
        }
        x = subdiag[k]
        if k < end - 1 {
            z = -s * subdiag[k + 1]
            subdiag[k + 1] = c * subdiag[k + 1]
        }
        // q.applyOnTheRight(k, k+1, rot): apply_rotation_in_the_plane(col k, col k+1, rot.transpose())
        dmRotateQColumns(&Q, n, k, c, -s)
        k += 1
    }
}

/// apply_rotation_in_the_plane (Jacobi.h) on the columns x = Q.col(k), y = Q.col(k+1) of the n x n
/// eigenvector matrix (q.applyOnTheRight(k, k+1, rot) passes rot.transpose()): every element comes out
/// of the compiled library as x = fma(c, xi, s*yi), y = fma(-s, xi, c*yi), the 16-byte aligned middle
/// part that Jacobi.h hands to its packet path included (measured against SelfAdjointEigenSolver<
/// Matrix<double, 9, 9>> and <15, 15>: with the unfused packet arithmetic the eigenvectors differ),
/// as for JacobiSVD<MatrixX..> (eigenRotScalar, TwoViewReconstruction.swift).
private func dmRotateQColumns(_ Q: inout [Double], _ n: Int, _ k: Int, _ c: Double, _ s: Double) {
    if c == 1 && s == 0 { return }
    let xo = k * n, yo = (k + 1) * n
    for i in 0..<n {
        let xi = Q[xo + i], yi = Q[yo + i]
        Q[xo + i] = (s * yi).addingProduct(c, xi)
        Q[yo + i] = (c * yi).addingProduct(-s, xi)
    }
}
