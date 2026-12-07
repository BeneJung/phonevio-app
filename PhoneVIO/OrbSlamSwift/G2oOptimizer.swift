//
//  G2oOptimizer.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The optimiser of this port's g2o replacement, with the behaviour of g2o as ORB-SLAM3 (commit
//  4452a3c) ships it (Thirdparty/g2o/g2o): SparseOptimizer (addVertex / addEdge / removeVertex /
//  removeEdge, initializeOptimization(level) with its choice of active edges and vertices,
//  sorting by id, the index mapping with marginalized vertices last, optimize, computeActiveErrors,
//  activeChi2, activeRobustChi2, the force-stop flag), OptimizationAlgorithmLevenberg (solve,
//  computeLambdaInit, computeScale, the lambda rule with goodStepUpper/LowerScale and ni, the
//  maxTrialsAfterFailure = 10 loop, Raul's stop criterion with _nBad), OptimizationAlgorithmGaussNewton,
//  BlockSolver (buildSystem, setLambda / restoreDiagonal, the Schur complement over marginalized
//  vertices and back-substitution of solve()) and the linear solvers LinearSolverDense (Eigen LDLT,
//  isPositive) and LinearSolverEigen (Eigen's SimplicialLDLT with AMD ordering; fails on a zero pivot).
//  Changes: one BlockSolver for BlockSolver_6_3 / BlockSolver_7_3 / <4,4> (block sizes come from
//  the vertices) and its subclass BlockSolverX, which differs only in the landmark inverse (see
//  below); use g2o.BlockSolverX where the C++ uses BlockSolverX. g2o's SparseBlockMatrix (std::map columns, Eigen blocks) is
//  replaced by block-CCS storage over one flat buffer (BlockCCS), whose offsets are computed once
//  per optimize() in buildStructure and stored per active edge, so buildSystem does no lookups and
//  no allocation; the vertices' b and diagonal blocks live in that storage directly (g2o's
//  mapHessianMemory / copyB). The pattern of the Schur complement is g2o's: Hpp's blocks plus, for
//  every marginalized vertex, all pairs of vertices on any of its edges (inactive ones included). The
//  Schur complement keeps g2o's loop order. The Hll inverse is
//  Eigen's fixed-size 3x3 cofactor formula (fused cofactors, as compiled) for fixed landmark
//  size 3, and Eigen's dynamic-size inverse (PartialPivLU) for BlockSolverX, whose Dynamic
//  blocks Eigen inverts that way; both bit-exact against Eigen. computeScale follows the compiled
//  order of operations (FMA). BaseUnaryEdge / BaseBinaryEdge::constructQuadraticForm follow Eigen's
//  evaluation order of the fixed-size products (vectorised redux sums for J^T * Omega and J^T * vector,
//  fused 2-row packets for the lazy products, see eigenXtM; measured bit for bit with
//  scripts/oss_check/optimizer-visual/probe_offdiag.cpp); BaseMultiEdge::computeQuadraticForm
//  follows Eigen's evaluation of its dynamic-size products (lazy product, GEMV or GEBP by size, see
//  eigenDynProduct; measured bit for bit against an oracle of base_multi_edge.hpp for D = 9 / 15);
//  the products of the Schur complement in solve() follow Eigen's evaluation order as well (schurCoeff;
//  applied 5 Dec 2026 from scripts/oss_check/optimizer/schur_eigen_order.patch, with the rebaselined
//  regression): before, they summed in k order without FMA, which differed from Eigen's sums in about
//  20 % of the coefficients (scripts/oss_check/optimizer/probe_schur.cpp) and made 20 of 411 optimizer
//  calls (ill-conditioned merge LBA / GBA points, FullInertialBA) and long multi-GBA loop-closing
//  replays differ from the C++; with Eigen's order the patch measured all 411 calls and all loop-closing
//  cases bit-identical.
//  LinearSolverDense uses DenseMatrix.swift's LDLT. LinearSolverEigen is g2o's (no block ordering)
//  with Eigen 3.4's SimplicialLDLT<SparseMatrix<double>, Upper, AMDOrdering<int>> ported operation
//  for operation (EigenSimplicialLDLT: minimum_degree_ordering, permute_symm_to_symm,
//  analyzePattern_preordered, factorize_preordered, the sparse triangular solves); bit-identical to
//  the C++ (permutation, D and x) and deterministic: single-threaded, no Accelerate. Edges between two
//  marginalized vertices (g2o's "should we ever reach this here") are not supported. No OpenMP, no
//  statistics, no verbose output, no marginals, no updateInitialization / initializeOptimization(eset).
//  Verified against the C++ (scripts/oss_check/solver, 40 problems): result codes, iteration
//  counts, lambda and outlier decisions identical; chi2 per iteration and estimates within 1e-12
//  relative (at the time neither the Schur complement products nor the multi-edge assembly were in Eigen's order).
//  Integration of layer 2 (2026-12-03): LinearSolverEigen's dense / Accelerate sparse LDLT replaced by
//  the SimplicialLDLT port (the Accelerate path was multithreaded and not reproducible from run to
//  run); the Schur pattern and the unary / binary assembly made Eigen's.
//  Integration of layer 3 (2026-12-04): the multi-edge assembly (EdgeInertial, EdgeInertialGS,
//  EdgePriorPoseImu) made Eigen's; with the bit-exact information matrices of G2oTypes.swift the
//  inertial tracking prints the same bits as the C++.
//  LinearSolverEigen.solve is the SimplicialLDLT port only (no other solver, no verification hook). The
//  k-order dense kernels that schurCoeff replaced (gemmNN, gemmNT, gemmNTSub, gemvN, gemvT) are deleted.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard.
//  Eigen (SimplicialCholesky, OrderingMethods/Amd.h; the evaluation order of its products, GeneralProduct.h,
//  GeneralMatrixVector.h, Redux.h): MPL2, Copyright (C) 2008-2012 Gael Guennebaud;
//  Amd.h is derived from CSparse, Copyright (C) 2006 Timothy A. Davis.
//

import Foundation

// MARK: - Eigen's evaluation order of the products of BlockSolver::solve (scripts/oss_check/optimizer/probe_schur.cpp)
/// one coefficient of a column-major product L * r, row i: Eigen's packet rows are a fused chain from the plain
/// product of k = 0; its scalar rows a redux of the products, the unrolled tree (fixed sizes) or sequential (dynamic).
@inline(__always)
fileprivate func schurCoeff(_ l: UnsafePointer<Double>, _ lr: Int, _ i: Int, _ r: UnsafePointer<Double>, _ rs: Int,
                            _ depth: Int, _ packetRow: Bool, _ fixed: Bool) -> Double {
    if packetRow {
        var s = l[i] * r[0]
        var k = 1
        while k < depth { s = s.addingProduct(l[i + k * lr], r[k * rs]); k += 1 }
        return s
    }
    if fixed {
        func tree(_ lo: Int, _ n: Int) -> Double {
            if n == 1 { return l[i + lo * lr] * r[lo * rs] }
            let h = n / 2
            return tree(lo, h) + tree(lo + h, n - h)
        }
        return tree(0, depth)
    }
    var s = l[i] * r[0]
    var k = 1
    while k < depth { s = s + l[i + k * lr] * r[k * rs]; k += 1 }
    return s
}

// MARK: - Eigen's evaluation order for the fixed-size products of BaseUnaryEdge / BaseBinaryEdge
// (measured bit for bit with scripts/oss_check/optimizer-visual/probe_offdiag.cpp, Eigen 3.4, clang -O3,
// arm64, for D = 2 / 3 / 6 / 7, diagonal and full information matrices, robust and not):
//  * X^T * M with a stored Jacobian X (D x N) or X^T * vector: X^T is row-major, so every coefficient is
//    a vectorised redux sum (Packet2d) of the products x_k * m_k: eigenVecReduxSum;
//  * T * Y with T a column-major temporary (r x D) or Omega: the output rows in 2-wide packets are a
//    fused chain s = t_0 y_0, s = fma(t_k, y_k, s) in k order; when r is odd the last row is the
//    unrolled scalar redux tree without FMA (eigenTreeSum): eigenLazyMul;
//  * B^T * AtO^T (both operands row-major): every coefficient a redux tree without FMA: eigenTreeMul.

/// Eigen's redux_novec_unroller sum of p[0..<n]: halves combined recursively (p0 + p1; p0 + (p1 + p2); ...).
fileprivate func eigenTreeSum(_ p: UnsafePointer<Double>, _ n: Int) -> Double {
    if n == 1 { return p[0] }
    let h = n / 2
    return eigenTreeSum(p, h) + eigenTreeSum(p + h, n - h)
}

/// redux_vec_unroller over the packets start ..< start + n of p (packet q = (p[2q], p[2q+1])).
fileprivate func eigenVecTree(_ p: UnsafePointer<Double>, _ start: Int, _ n: Int) -> (Double, Double) {
    if n == 1 { return (p[2 * start], p[2 * start + 1]) }
    let h = n / 2
    let a = eigenVecTree(p, start, h)
    let b = eigenVecTree(p, start + h, n - h)
    return (a.0 + b.0, a.1 + b.1)
}

/// Eigen's LinearVectorizedTraversal redux sum (Packet2d, complete unrolling) of p[0..<n]: the packets
/// as a tree, predux = lane0 + lane1, then + the odd remainder.
fileprivate func eigenVecReduxSum(_ p: UnsafePointer<Double>, _ n: Int) -> Double {
    let np = n / 2
    if np == 0 { return eigenTreeSum(p, n) }
    let l = eigenVecTree(p, 0, np)
    var r = l.0 + l.1
    if 2 * np != n { r = r + eigenTreeSum(p + 2 * np, n - 2 * np) }
    return r
}

/// out (N x c) = X^T * M, X: D x N, M: D x c (column-major); prod: scratch of D doubles.
fileprivate func eigenXtM(_ x: UnsafePointer<Double>, _ D: Int, _ N: Int, _ m: UnsafePointer<Double>, _ c: Int,
                          _ out: UnsafeMutablePointer<Double>, _ prod: UnsafeMutablePointer<Double>) {
    for j in 0..<c {
        for i in 0..<N {
            for k in 0..<D { prod[k] = x[k + D * i] * m[k + D * j] }
            out[i + N * j] = eigenVecReduxSum(UnsafePointer(prod), D)
        }
    }
}

/// out (r x c) = T * Y, T: r x D, Y: D x c (column-major), Eigen's lazy coefficient-based product.
fileprivate func eigenLazyMul(_ t: UnsafePointer<Double>, _ r: Int, _ D: Int, _ y: UnsafePointer<Double>, _ c: Int,
                              _ out: UnsafeMutablePointer<Double>, _ prod: UnsafeMutablePointer<Double>) {
    let rp = r - (r % 2)
    for j in 0..<c {
        let yj = y + D * j
        for i in 0..<rp {
            var s = t[i] * yj[0]
            var k = 1
            while k < D { s = s.addingProduct(t[i + r * k], yj[k]); k += 1 }
            out[i + r * j] = s
        }
        if rp < r {
            let i = r - 1
            for k in 0..<D { prod[k] = t[i + r * k] * yj[k] }
            out[i + r * j] = eigenTreeSum(UnsafePointer(prod), D)
        }
    }
}

/// out (Nj x Ni) = B^T * AtO^T, B: D x Nj, AtO: Ni x D (column-major), every coefficient a redux tree.
fileprivate func eigenTreeMul(_ b: UnsafePointer<Double>, _ D: Int, _ Nj: Int, _ atO: UnsafePointer<Double>, _ Ni: Int,
                              _ out: UnsafeMutablePointer<Double>, _ prod: UnsafeMutablePointer<Double>) {
    for ii in 0..<Ni {
        for jj in 0..<Nj {
            for k in 0..<D { prod[k] = b[k + D * jj] * atO[ii + Ni * k] }
            out[jj + Nj * ii] = eigenTreeSum(UnsafePointer(prod), D)
        }
    }
}

// MARK: - Eigen's evaluation order for the dynamic-size products of BaseMultiEdge::computeQuadraticForm
// (MatrixXd Jacobians, fixed D x D information; measured bit for bit against Eigen 3.4, clang -O3, arm64,
// D = 9 / 15, vertex sizes 1, 2, 3, 6, robust and not, with an oracle of base_multi_edge.hpp)

/// How Eigen evaluates a small product (rows + cols + depth < 20, the lazy coefficient-based product).
fileprivate enum EigenLazyKind {
    /// column-major lhs: 2-row packets along each destination column where the column is 16-byte aligned
    /// (SliceVectorizedTraversal; columns at c * rows of an aligned block): fused chain from the plain
    /// product of k = 0; the head / tail rows are an unfused sequential redux (DefaultTraversal).
    case packetColumns
    /// row-major operands (transposed MatrixXd): every coefficient an unfused sequential redux.
    case sequentialRedux
    /// row-major lhs with contiguous rows and a contiguous rhs column: every coefficient the dynamic
    /// LinearVectorized redux (reduxSumOfProducts).
    case linearRedux
}

/// dst (rows x cols, column-major, column c at dst + c * rows, base 16-byte aligned in the C++)
/// = (assign) or += L * R, with L(r, k) = l[r * lRS + k * lKS] and R(k, c) = rr[k * rKS + c * rCS]:
/// Eigen 3.4's product of dynamic-size operands (GeneralProduct.h, ProductEvaluators.h) on arm64:
/// rows + cols + depth < 20: the lazy product (see EigenLazyKind); else a single result column: the
/// column-major GEMV kernel; a single result row: the row-major GEMV kernel on the transposed problem;
/// else GEBP (see DMatrix's *: 3- and 2-packet row blocks fused, 1-packet blocks with 4 columns in
/// even / odd accumulators over the first 8 * floor(depth / 8) terms, single rows mul + add), then
/// res + acc.
fileprivate func eigenDynProduct(_ rows: Int, _ cols: Int, _ depth: Int,
                     _ l: UnsafePointer<Double>, _ lRS: Int, _ lKS: Int,
                     _ rr: UnsafePointer<Double>, _ rKS: Int, _ rCS: Int,
                     _ lazy: EigenLazyKind, _ dst: UnsafeMutablePointer<Double>, _ accumulate: Bool) {
    if rows == 0 || cols == 0 { return }
    @inline(__always) func L(_ r: Int, _ k: Int) -> Double { l[r * lRS + k * lKS] }
    @inline(__always) func R(_ k: Int, _ c: Int) -> Double { rr[k * rKS + c * rCS] }
    if rows + cols + depth < 20 && depth > 0 {
        for c in 0..<cols {
            let alignedStart: Int, alignedEnd: Int
            if lazy == .packetColumns {
                let offset = c * rows
                alignedStart = min(rows, (2 - offset % 2) % 2)
                alignedEnd = alignedStart + ((rows - alignedStart) / 2) * 2
            } else {
                alignedStart = 0; alignedEnd = 0
            }
            for r in 0..<rows {
                var s: Double
                if r >= alignedStart && r < alignedEnd {
                    s = L(r, 0) * R(0, c)
                    var k = 1
                    while k < depth { s = s.addingProduct(L(r, k), R(k, c)); k += 1 }
                } else if lazy == .linearRedux {
                    s = eigenDynReduxSumOfProducts(depth, { L(r, $0) }, { R($0, c) })
                } else {
                    s = L(r, 0) * R(0, c)
                    var k = 1
                    while k < depth { s = s + L(r, k) * R(k, c); k += 1 }
                }
                if accumulate { dst[c * rows + r] += s } else { dst[c * rows + r] = s }
            }
        }
        return
    }
    if !accumulate { for q in 0..<(rows * cols) { dst[q] = 0 } }
    if depth == 0 { return }
    if cols == 1 {
        // GEMV fallback, column-major kernel: rows in packets a fused chain over k, then res + c;
        // remaining rows c = c + a * x (not fused), res + c.
        let packetRows = (rows / 2) * 2
        for r in 0..<rows {
            var s = 0.0
            if r < packetRows {
                for k in 0..<depth { s = s.addingProduct(L(r, k), R(k, 0)) }
            } else {
                for k in 0..<depth { s = s + L(r, k) * R(k, 0) }
            }
            dst[r] += s
        }
        return
    }
    if rows == 1 {
        // row-major GEMV of the transposed problem: two lanes of fma over the full pairs of k,
        // lane0 + lane1, the odd tail c = c + a * x (not fused), res + c.
        for c in 0..<cols {
            var l0 = 0.0, l1 = 0.0
            var k = 0
            while k + 2 <= depth {
                l0 = l0.addingProduct(R(k, c), L(0, k))
                l1 = l1.addingProduct(R(k + 1, c), L(0, k + 1))
                k += 2
            }
            var s = l0 + l1
            while k < depth { s = s + R(k, c) * L(0, k); k += 1 }
            dst[c] += s
        }
        return
    }
    let c4 = (cols / 4) * 4
    let full = (rows / 6) * 6
    var cat1End = full
    if rows - cat1End >= 4 { cat1End += 4 }
    var cat2End = cat1End
    if rows - cat2End >= 2 { cat2End += 2 }
    let peeled = (depth / 8) * 8
    for c in 0..<cols {
        for r in 0..<rows {
            var acc = 0.0
            if r < cat1End || (r < cat2End && c >= c4) {
                for k in 0..<depth { acc = acc.addingProduct(L(r, k), R(k, c)) }
            } else if r < cat2End {
                var even = 0.0, odd = 0.0
                var k = 0
                while k < peeled {
                    even = even.addingProduct(L(r, k), R(k, c))
                    odd = odd.addingProduct(L(r, k + 1), R(k + 1, c))
                    k += 2
                }
                acc = even + odd
                while k < depth { acc = acc.addingProduct(L(r, k), R(k, c)); k += 1 }
            } else {
                for k in 0..<depth { acc = acc + L(r, k) * R(k, c) }
            }
            dst[c * rows + r] += acc
        }
    }
}

/// The dynamic LinearVectorized redux of (a .* b).sum() (Redux.h, Packet2d, alignedStart 0).
@inline(__always)
fileprivate func eigenDynReduxSumOfProducts(_ size: Int, _ a: (Int) -> Double, _ b: (Int) -> Double) -> Double {
    let ps = 2
    let alignedSize2 = (size / (2 * ps)) * (2 * ps)
    let alignedSize = (size / ps) * ps
    var res: Double
    if alignedSize > 0 {
        var p00 = a(0) * b(0), p01 = a(1) * b(1)
        if alignedSize > ps {
            var p10 = a(2) * b(2), p11 = a(3) * b(3)
            var index = 2 * ps
            while index < alignedSize2 {
                p00 = p00 + a(index) * b(index); p01 = p01 + a(index + 1) * b(index + 1)
                p10 = p10 + a(index + 2) * b(index + 2); p11 = p11 + a(index + 3) * b(index + 3)
                index += 2 * ps
            }
            p00 = p00 + p10; p01 = p01 + p11
            if alignedSize > alignedSize2 {
                p00 = p00 + a(alignedSize2) * b(alignedSize2)
                p01 = p01 + a(alignedSize2 + 1) * b(alignedSize2 + 1)
            }
        }
        res = p00 + p01
        var index = alignedSize
        while index < size { res = res + a(index) * b(index); index += 1 }
    } else {
        res = a(0) * b(0)
        var index = 1
        while index < size { res = res + a(index) * b(index); index += 1 }
    }
    return res
}

extension g2o {
    /// Eigen's Matrix3d::inverse() (InverseImpl.h compute_inverse<.., 3> and
    /// compute_inverse_size3_helper), the landmark inverse of BlockSolver_6_3 / BlockSolver_7_3.
    /// cofactor_3x3 is one C++ expression a*b - c*d, which clang -O3 contracts to fma(a, b, -(c*d));
    /// det = (c0 m00 + c1 m10) + c2 m20 (a vectorised reduction: one packet, then the tail);
    /// invdet = 1 / det; every entry is cofactor * invdet. m and out are column-major.
    static func eigenInverse3x3Fixed(_ m: UnsafePointer<Double>, _ out: UnsafeMutablePointer<Double>) {
        // m(i, j) = m[j * 3 + i]
        @inline(__always) func cof(_ i: Int, _ j: Int) -> Double {
            let i1 = (i + 1) % 3, i2 = (i + 2) % 3, j1 = (j + 1) % 3, j2 = (j + 2) % 3
            return (-(m[j2 * 3 + i1] * m[j1 * 3 + i2])).addingProduct(m[j1 * 3 + i1], m[j2 * 3 + i2])
        }
        let c0 = cof(0, 0), c1 = cof(1, 0), c2 = cof(2, 0)
        let det = (c0 * m[0] + c1 * m[1]) + c2 * m[2]
        let invdet = 1.0 / det
        let c01 = cof(0, 1) * invdet
        let c11 = cof(1, 1) * invdet
        let c02 = cof(0, 2) * invdet
        out[2 * 3 + 1] = cof(2, 1) * invdet   // result(1, 2)
        out[1 * 3 + 2] = cof(1, 2) * invdet   // result(2, 1)
        out[2 * 3 + 2] = cof(2, 2) * invdet   // result(2, 2)
        out[0 * 3 + 1] = c01                  // result(1, 0)
        out[1 * 3 + 1] = c11                  // result(1, 1)
        out[0 * 3 + 2] = c02                  // result(2, 0)
        out[0 * 3 + 0] = c0 * invdet          // result.row(0) = cofactors_col0 * invdet
        out[1 * 3 + 0] = c1 * invdet
        out[2 * 3 + 0] = c2 * invdet
    }

    /// Eigen's MatrixXd::inverse() for a small n x n matrix (n <= 6), the landmark inverse of
    /// BlockSolverX: PartialPivLU (partial_lu_impl::unblocked_lu, used for n <= 16: the first
    /// largest |a_ik| as pivot, the column divided by the pivot, the rank-1 update
    /// a_ij - a_ik * a_kj without fused multiply-add), then solve(Identity): the row transpositions,
    /// the unit-lower and the upper triangular solve as triangular_solve_matrix does them inside
    /// one small panel (n <= SmallPanelWidth = 6 on arm64): x_i *= 1 / u_ii, then
    /// r_t = fma(-x_i, l_ti, r_t). Larger n fall back to DenseMatrix's inverse (LAPACK). m and out
    /// are column-major.
    static func eigenInverseDynamic(_ m: UnsafePointer<Double>, _ n: Int, _ out: UnsafeMutablePointer<Double>) {
        if n > 6 {
            var a = MatrixXd(n, n)
            for q in 0..<(n * n) { a.data[q] = m[q] }
            let inv = a.inverse()
            for q in 0..<(n * n) { out[q] = inv.data[q] }
            return
        }
        withUnsafeTemporaryAllocation(of: Double.self, capacity: n * n) { luBuf in
            let lu = luBuf.baseAddress!
            for q in 0..<(n * n) { lu[q] = m[q] }
            var transp = [Int](repeating: 0, count: n)
            // unblocked_lu
            for k in 0..<n {
                let rrows = n - k - 1
                // maxCoeff(&row) of |lu.col(k).tail(n - k)|: first maximum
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
                        for c in 0..<n {
                            let t = lu[c * n + k]; lu[c * n + k] = lu[c * n + rowOfBiggest]; lu[c * n + rowOfBiggest] = t
                        }
                    }
                    let piv = lu[k * n + k]
                    for i in (k + 1)..<(k + 1 + rrows) { lu[k * n + i] = lu[k * n + i] / piv }
                }
                if k < n - 1 {
                    // bottomRightCorner -= col(k).tail * row(k).tail (outer product, per column)
                    for j in (k + 1)..<n {
                        let rj = lu[j * n + k]
                        for i in (k + 1)..<n { lu[j * n + i] = lu[j * n + i] - rj * lu[k * n + i] }
                    }
                }
            }
            // dst = P * Identity
            for q in 0..<(n * n) { out[q] = 0 }
            for i in 0..<n { out[i * n + i] = 1 }
            for k in 0..<n where transp[k] != k {
                let t2 = transp[k]
                for c in 0..<n { let t = out[c * n + k]; out[c * n + k] = out[c * n + t2]; out[c * n + t2] = t }
            }
            // unit lower solve (column-major triangle): for i = 0 ..< n, rows below i
            for i in 0..<n {
                for j in 0..<n {
                    let b = out[j * n + i]
                    var t = i + 1
                    while t < n { out[j * n + t] = out[j * n + t].addingProduct(-b, lu[i * n + t]); t += 1 }
                }
            }
            // upper solve: i = n-1 ... 0, a = 1 / u_ii, rows above i
            var i = n - 1
            while i >= 0 {
                let a = 1.0 / lu[i * n + i]
                for j in 0..<n {
                    out[j * n + i] *= a
                    let b = out[j * n + i]
                    for t in 0..<i { out[j * n + t] = out[j * n + t].addingProduct(-b, lu[i * n + t]) }
                }
                i -= 1
            }
        }
    }
}

extension g2o {

    // MARK: - Storage helpers

    /// A zero-initialised raw buffer of doubles that only grows (the solver's x, b, Hessian values ...).
    final class DBuffer {
        private(set) var ptr: UnsafeMutablePointer<Double>
        private(set) var capacity: Int
        init(_ capacity: Int = 0) {
            self.capacity = max(capacity, 1)
            ptr = UnsafeMutablePointer<Double>.allocate(capacity: self.capacity)
            ptr.initialize(repeating: 0, count: self.capacity)
        }
        deinit { ptr.deallocate() }
        /// Makes room for n doubles (the content is zeroed when the buffer has to grow).
        func ensure(_ n: Int) {
            if n <= capacity { return }
            ptr.deallocate()
            capacity = n
            ptr = UnsafeMutablePointer<Double>.allocate(capacity: n)
            ptr.initialize(repeating: 0, count: n)
        }
        func zero(_ n: Int) {
            if n > 0 { ptr.update(repeating: 0, count: n) }
        }
    }

    /// Block-column-compressed matrix over one flat value buffer. Stands for g2o's SparseBlockMatrix
    /// (Hpp / Hschur: upper block triangle, row <= column; Hpl: all blocks). The rows of a column are
    /// sorted, a block (r, c) is rowDim[r] x colDim[c], column-major, at values + valOff[block index].
    final class BlockCCS {
        var rowDim: [Int] = []
        var colDim: [Int] = []
        var rowBase: [Int] = []
        var colBase: [Int] = []
        var colPtr: [Int] = [0]
        var rowIdx: [Int] = []
        var valOff: [Int] = []
        var totalValues = 0
        let values = DBuffer()

        var numCols: Int { colDim.count }
        /// Scalar number of rows / columns.
        var rows: Int { rowDim.isEmpty ? 0 : rowBase[rowBase.count - 1] + rowDim[rowDim.count - 1] }
        var cols: Int { colDim.isEmpty ? 0 : colBase[colBase.count - 1] + colDim[colDim.count - 1] }

        func setPattern(rowDim: [Int], colDim: [Int], colPtr: [Int], rowIdx: [Int]) {
            self.rowDim = rowDim
            self.colDim = colDim
            self.colPtr = colPtr
            self.rowIdx = rowIdx
            rowBase = [Int](repeating: 0, count: rowDim.count)
            var s = 0
            for i in 0..<rowDim.count { rowBase[i] = s; s += rowDim[i] }
            colBase = [Int](repeating: 0, count: colDim.count)
            s = 0
            for i in 0..<colDim.count { colBase[i] = s; s += colDim[i] }
            valOff = [Int](repeating: 0, count: rowIdx.count)
            var off = 0
            for c in 0..<colDim.count {
                for t in colPtr[c]..<colPtr[c + 1] {
                    valOff[t] = off
                    off += rowDim[rowIdx[t]] * colDim[c]
                }
            }
            totalValues = off
            values.ensure(off)
            values.zero(off)
        }

        /// Index of the block (r, c) in rowIdx / valOff, -1 if the pattern has none.
        func find(_ r: Int, _ c: Int) -> Int {
            var lo = colPtr[c]
            var hi = colPtr[c + 1] - 1
            while lo <= hi {
                let mid = (lo + hi) >> 1
                let rr = rowIdx[mid]
                if rr == r { return mid }
                if rr < r { lo = mid + 1 } else { hi = mid - 1 }
            }
            return -1
        }

        /// SparseBlockMatrix::clear(): all blocks to zero.
        func clear() { values.zero(totalValues) }
    }

    /// Collects (row, column) block pairs and produces the sorted, duplicate-free CCS pattern
    /// (g2o: SparseBlockMatrixHashMap + takePatternFromHash). A bitmap is used while it is small.
    struct BlockPatternBuilder {
        let rowsCount: Int
        let colsCount: Int
        let upper: Bool
        private var useBitmap: Bool
        private var bitmap: [UInt8]
        private var pr: [Int32] = []
        private var pc: [Int32] = []

        init(rows: Int, cols: Int, upper: Bool) {
            rowsCount = rows
            colsCount = cols
            self.upper = upper
            useBitmap = rows * cols <= 32_000_000
            bitmap = useBitmap ? [UInt8](repeating: 0, count: rows * cols) : []
        }

        @inline(__always)
        mutating func add(_ r: Int, _ c: Int) {
            if useBitmap {
                bitmap[c * rowsCount + r] = 1
            } else {
                pr.append(Int32(truncatingIfNeeded: r))
                pc.append(Int32(truncatingIfNeeded: c))
            }
        }

        func finish() -> (colPtr: [Int], rowIdx: [Int]) {
            var colPtr = [Int](repeating: 0, count: colsCount + 1)
            var rowIdx: [Int] = []
            if useBitmap {
                for c in 0..<colsCount {
                    let rmax = upper ? min(c, rowsCount - 1) : rowsCount - 1
                    if rmax >= 0 {
                        for r in 0...rmax where bitmap[c * rowsCount + r] != 0 { rowIdx.append(r) }
                    }
                    colPtr[c + 1] = rowIdx.count
                }
            } else {
                var counts = [Int](repeating: 0, count: colsCount + 1)
                for c in pc { counts[Int(c) + 1] += 1 }
                for c in 0..<colsCount { counts[c + 1] += counts[c] }
                var fill = counts
                var rowsSorted = [Int](repeating: 0, count: pr.count)
                for t in 0..<pr.count {
                    let c = Int(pc[t])
                    rowsSorted[fill[c]] = Int(pr[t])
                    fill[c] += 1
                }
                rowIdx.reserveCapacity(pr.count)
                for c in 0..<colsCount {
                    let a = counts[c], b = counts[c + 1]
                    if b > a {
                        rowsSorted.withUnsafeMutableBufferPointer { buf in
                            var seg = UnsafeMutableBufferPointer(rebasing: buf[a..<b])
                            seg.sort()
                        }
                        var last = -1
                        for t in a..<b where rowsSorted[t] != last {
                            last = rowsSorted[t]
                            rowIdx.append(last)
                        }
                    }
                    colPtr[c + 1] = rowIdx.count
                }
            }
            return (colPtr, rowIdx)
        }
    }

    // MARK: - Linear solvers

    /// g2o::LinearSolver (the solve of A x = b for a symmetric matrix given by its upper block triangle).
    class LinearSolver {
        init() {}
        /// g2o: init(), called by the solver at the start of every optimize().
        func initialize() {}
        /// A: upper block triangle (rows <= columns). x gets the solution; false on failure.
        func solve(_ A: BlockCCS, _ x: UnsafeMutablePointer<Double>, _ b: UnsafePointer<Double>) -> Bool {
            fatalError("g2o.LinearSolver.solve is abstract")
        }
    }

    /// g2o::LinearSolverDense<MatrixType>: Eigen::LDLT of the dense matrix, fails if !isPositive().
    final class LinearSolverDense: LinearSolver {
        private var _reset = true
        private var _H = MatrixXd(0, 0)

        override init() { super.init() }
        override func initialize() { _reset = true }

        /// LinearSolverDense::solve
        override func solve(_ A: BlockCCS, _ x: UnsafeMutablePointer<Double>, _ b: UnsafePointer<Double>) -> Bool {
            let n = A.cols
            if _H.cols != n {
                _H = MatrixXd(n, n)
                _reset = true
            }
            if _reset {
                _reset = false
                _H.setZero()
            }

            // copy the sparse block matrix into a dense matrix (only the upper triangular blocks are processed)
            do {
                let vals = A.values.ptr
                for c in 0..<A.numCols {
                    let cSize = A.colDim[c]
                    let cIdx = A.colBase[c]
                    for t in A.colPtr[c]..<A.colPtr[c + 1] {
                        let r = A.rowIdx[t]
                        if r > c { continue }
                        let rSize = A.rowDim[r]
                        let rIdx = A.rowBase[r]
                        let off = A.valOff[t]
                        for jj in 0..<cSize {
                            for ii in 0..<rSize {
                                let v = vals[off + jj * rSize + ii]
                                _H.data[(cIdx + jj) * n + rIdx + ii] = v
                                if rIdx != cIdx { // write the lower triangular block
                                    _H.data[(rIdx + ii) * n + cIdx + jj] = v
                                }
                            }
                        }
                    }
                }
            }

            // solving via Cholesky decomposition
            let cholesky = _H.ldlt()
            if cholesky.isPositive() {
                var bvec = MatrixXd(n, 1)
                for i in 0..<n { bvec.data[i] = b[i] }
                let xs = cholesky.solve(bvec)
                for i in 0..<n { x[i] = xs.data[i] }
                return true
            }
            return false
        }
    }

    /// g2o::LinearSolverEigen<MatrixType> of the ORB-SLAM3 copy (_blockOrdering = false): the upper
    /// triangle of A as a scalar column-compressed matrix (fillSparseMatrix: setFromTriplets once per
    /// init(), the values only afterwards; rows sorted, explicit zeros of allocated blocks kept),
    /// `_cholesky.analyzePattern` once per init(), then `factorize` and `solve` on every call. The
    /// Cholesky object is Eigen 3.4's SimplicialLDLT<SparseMatrix<double>, Upper, AMDOrdering<int>>,
    /// ported operation for operation in EigenSimplicialLDLT below. Fails if D(k,k) == 0.
    final class LinearSolverEigen: LinearSolver {
        private var _init = true
        private var _n = 0
        // _sparseMatrix: pattern of the scalar upper triangle and, per entry, its offset in A.values
        private var _colPtr: [Int] = []
        private var _rowIdx: [Int] = []
        private var _src: [Int] = []
        private var _values: [Double] = []
        /// g2o: _cholesky (readable for the checks)
        let _cholesky = EigenSimplicialLDLT()

        override init() { super.init() }

        /// LinearSolverEigen::init
        override func initialize() { _init = true }

        /// LinearSolverEigen::solve: the SimplicialLDLT port.
        override func solve(_ A: BlockCCS, _ x: UnsafeMutablePointer<Double>, _ b: UnsafePointer<Double>) -> Bool {
            let n = A.cols
            if _init || n != _n {
                fillSparsePattern(A)
            }
            let vals = A.values.ptr
            let nnz = _src.count
            _values.withUnsafeMutableBufferPointer { v in
                _src.withUnsafeBufferPointer { s in
                    for t in 0..<nnz { v[t] = vals[s[t]] }
                }
            }
            if _init || n != _n {
                // compute the symbolic composition once
                _n = n
                _cholesky.analyzePattern(n, _colPtr, _rowIdx)
            }
            _init = false

            _values.withUnsafeBufferPointer { v in _cholesky.factorize(v.baseAddress!) }
            if !_cholesky.ok { // the matrix is not positive definite
                return false
            }
            // Solving the system
            _cholesky.solve(b, x)
            return true
        }

        /// LinearSolverEigen::fillSparseMatrix(A, false): the triplets of the upper triangle (block
        /// columns in order, block rows in order, then column cc and row rr of the block with
        /// aux_r <= aux_c), turned into a sorted CCS matrix by setFromTriplets.
        private func fillSparsePattern(_ A: BlockCCS) {
            let n = A.cols
            var colPtr = [Int](repeating: 0, count: n + 1)
            var rowIdx: [Int] = []
            var src: [Int] = []
            for c in 0..<A.numCols {
                let cSize = A.colDim[c]
                let cIdx = A.colBase[c]
                for jj in 0..<cSize {
                    for t in A.colPtr[c]..<A.colPtr[c + 1] {
                        let r = A.rowIdx[t]
                        let rSize = A.rowDim[r]
                        let rIdx = A.rowBase[r]
                        let off = A.valOff[t]
                        for ii in 0..<rSize {
                            if rIdx + ii > cIdx + jj { break }
                            rowIdx.append(rIdx + ii)
                            src.append(off + jj * rSize + ii)
                        }
                    }
                    colPtr[cIdx + jj + 1] = rowIdx.count
                }
            }
            _colPtr = colPtr
            _rowIdx = rowIdx
            _src = src
            _values = [Double](repeating: 0, count: src.count)
        }
    }

    /// Eigen 3.4.0's SimplicialLDLT<SparseMatrix<double, ColMajor, int>, Upper, AMDOrdering<int>>, as
    /// g2o's LinearSolverEigen calls it (analyzePattern, factorize, solve with a dense vector):
    ///  - analyzePattern = SimplicialCholeskyBase::ordering (C = a.selfadjointView<Upper>(), the full
    ///    symmetric pattern; AMDOrdering: ordering_helper_at_plus_a gives the same pattern, then
    ///    internal::minimum_degree_ordering; m_Pinv = its result, m_P = m_Pinv.inverse();
    ///    ap = a.selfadjointView<Upper>().twistedBy(m_P) by permute_symm_to_symm<Upper, Upper>, whose
    ///    columns are NOT sorted) and analyzePattern_preordered (elimination tree, column counts);
    ///  - factorize = the same twistedBy copy of the new values, then factorize_preordered<true>
    ///    (up-looking LDL^T: per row k the pattern of L(k,:) in the elimination tree's topological
    ///    order, a sparse triangular solve; fails if D(k,k) == 0);
    ///  - solve = SimplicialCholeskyBase::_solve_impl: dest = P b; L (unit lower, column-major
    ///    sparse_solve_triangular_selector, skipping zero entries of dest); dest = D^-1 dest
    ///    ((1 / d_i) * dest_i); L^T (unit upper, row-major selector); dest = Pinv dest.
    /// Scalar statements as clang -O3 contracts them (-ffp-contract=on): y[Li[p]] -= Lx[p] * yi and
    /// the updates of both triangular solves are fused multiply-adds; d -= real(l_ki * conj(yi)) is
    /// not (the product is an argument of real()). Measured bit for bit against g2o's
    /// LinearSolverEigen (600 random block systems of 1 to 220 blocks of size 3/6/7/9/15, first and
    /// repeated solve: permutation, D and x identical). Indices are Int; Eigen's int
    /// arithmetic cannot overflow for the system sizes of ORB-SLAM3 (AMD's mark / hash stay far below
    /// 2^31 for n < 10^4).
    final class EigenSimplicialLDLT {
        private(set) var n = 0
        /// m_P.indices(): the new index of old index i; m_Pinv.indices(): the old index at new index k.
        private(set) var permP: [Int] = []
        private(set) var permPinv: [Int] = []
        // ap: the permuted upper triangle; per entry its row and its index in the input value array
        private var apColPtr: [Int] = []
        private var apRow: [Int] = []
        private var apSrc: [Int] = []
        // the factor: elimination tree, column counts, L (strictly lower, column-major), D
        private var parent: [Int] = []
        private var nonZerosPerCol: [Int] = []
        private var Lp: [Int] = []
        private var Li: [Int] = []
        private var Lx: [Double] = []
        /// m_diag (D of L D L^T)
        private(set) var diag: [Double] = []
        // work arrays of factorize_preordered
        private var y: [Double] = []
        private var pattern: [Int] = []
        private var tags: [Int] = []
        /// m_info == Success after factorize
        private(set) var ok = false

        init() {}

        /// SimplicialLDLT::analyzePattern(a) for the upper triangle a (n x n, CCS with sorted rows).
        func analyzePattern(_ n: Int, _ colPtr: [Int], _ rowIdx: [Int]) {
            self.n = n
            // --- ordering(): C = a.selfadjointView<Upper>() (permute_symm_to_fullsymm, no permutation)
            var count = [Int](repeating: 0, count: n)
            for j in 0..<n {
                for p in colPtr[j]..<colPtr[j + 1] {
                    let i = rowIdx[p]
                    if i == j { count[i] += 1 } else if i < j { count[i] += 1; count[j] += 1 }
                }
            }
            var Cp = [Int](repeating: 0, count: n + 1)
            for j in 0..<n { Cp[j + 1] = Cp[j] + count[j] }
            for j in 0..<n { count[j] = Cp[j] }
            var Ci = [Int](repeating: 0, count: Cp[n])
            for j in 0..<n {
                for p in colPtr[j]..<colPtr[j + 1] {
                    let i = rowIdx[p]
                    if i == j {
                        Ci[count[i]] = i; count[i] += 1
                    } else if i < j {
                        Ci[count[j]] = i; count[j] += 1
                        Ci[count[i]] = j; count[i] += 1
                    }
                }
            }
            // AMDOrdering: symm = C^T + C has the pattern of C (symmetric, sorted)
            permPinv = EigenSimplicialLDLT.minimumDegreeOrdering(n, &Cp, &Ci)
            permP = [Int](repeating: 0, count: n)
            for k in 0..<n { permP[permPinv[k]] = k }

            // ap = a.selfadjointView<Upper>().twistedBy(m_P) (permute_symm_to_symm<Upper, Upper>)
            var cnt = [Int](repeating: 0, count: n)
            for j in 0..<n {
                let jp = permP[j]
                for p in colPtr[j]..<colPtr[j + 1] {
                    let i = rowIdx[p]
                    if i > j { continue }
                    let ip = permP[i]
                    cnt[max(ip, jp)] += 1
                }
            }
            apColPtr = [Int](repeating: 0, count: n + 1)
            for j in 0..<n { apColPtr[j + 1] = apColPtr[j] + cnt[j] }
            for j in 0..<n { cnt[j] = apColPtr[j] }
            apRow = [Int](repeating: 0, count: apColPtr[n])
            apSrc = [Int](repeating: 0, count: apColPtr[n])
            for j in 0..<n {
                for p in colPtr[j]..<colPtr[j + 1] {
                    let i = rowIdx[p]
                    if i > j { continue }
                    let jp = permP[j]
                    let ip = permP[i]
                    let k = cnt[max(ip, jp)]
                    cnt[max(ip, jp)] += 1
                    apRow[k] = min(ip, jp)
                    apSrc[k] = p
                }
            }

            // --- analyzePattern_preordered(ap, doLDLT = true)
            parent = [Int](repeating: 0, count: n)
            nonZerosPerCol = [Int](repeating: 0, count: n)
            tags = [Int](repeating: 0, count: n)
            for k in 0..<n {
                // L(k,:) pattern: all nodes reachable in etree from nz in A(0:k-1,k)
                parent[k] = -1             // parent of k is not yet known
                tags[k] = k                // mark node k as visited
                nonZerosPerCol[k] = 0      // count of nonzeros in column k of L
                for p in apColPtr[k]..<apColPtr[k + 1] {
                    var i = apRow[p]
                    if i < k {
                        // follow path from i to root of etree, stop at flagged node
                        while tags[i] != k {
                            // find parent of i if not yet determined
                            if parent[i] == -1 { parent[i] = k }
                            nonZerosPerCol[i] += 1   // L (k,i) is nonzero
                            tags[i] = k              // mark i as visited
                            i = parent[i]
                        }
                    }
                }
            }
            // construct Lp index array from m_nonZerosPerCol column counts
            Lp = [Int](repeating: 0, count: n + 1)
            for k in 0..<n { Lp[k + 1] = Lp[k] + nonZerosPerCol[k] }
            Li = [Int](repeating: 0, count: Lp[n])
            Lx = [Double](repeating: 0, count: Lp[n])
            diag = [Double](repeating: 0, count: n)
            y = [Double](repeating: 0, count: n)
            pattern = [Int](repeating: 0, count: n)
            ok = false
        }

        /// SimplicialLDLT::factorize(a): ap = the permuted copy of the values a (same pattern as in
        /// analyzePattern), then factorize_preordered<true>(ap).
        func factorize(_ a: UnsafePointer<Double>) {
            let n = self.n
            var okLocal = true
            apColPtr.withUnsafeBufferPointer { apCp in
            apRow.withUnsafeBufferPointer { apRi in
            apSrc.withUnsafeBufferPointer { apS in
            parent.withUnsafeBufferPointer { par in
            Lp.withUnsafeBufferPointer { lp in
            Li.withUnsafeMutableBufferPointer { li in
            Lx.withUnsafeMutableBufferPointer { lx in
            diag.withUnsafeMutableBufferPointer { dg in
            nonZerosPerCol.withUnsafeMutableBufferPointer { nz in
            y.withUnsafeMutableBufferPointer { yy in
            pattern.withUnsafeMutableBufferPointer { pat in
            tags.withUnsafeMutableBufferPointer { tg in
                for k in 0..<n {
                    // compute nonzero pattern of kth row of L, in topological order
                    yy[k] = 0                 // Y(0:k) is now all zero
                    var top = n               // stack for pattern is empty
                    tg[k] = k                 // mark node k as visited
                    nz[k] = 0                 // count of nonzeros in column k of L
                    for p in apCp[k]..<apCp[k + 1] {
                        var i = apRi[p]
                        if i <= k {
                            yy[i] += a[apS[p]]    // scatter A(i,k) into Y (sum duplicates)
                            var len = 0
                            while tg[i] != k {
                                pat[len] = i      // L(k,i) is nonzero
                                len += 1
                                tg[i] = k         // mark i as visited
                                i = par[i]
                            }
                            while len > 0 {
                                top -= 1; len -= 1
                                pat[top] = pat[len]
                            }
                        }
                    }

                    // compute numerical values kth row of L (a sparse triangular solve)
                    var d = yy[k] * 1.0 + 0.0  // get D(k,k), apply the shift function (scale 1, offset 0), and clear Y(k)
                    yy[k] = 0
                    while top < n {
                        let i = pat[top]       // pattern[top:n-1] is pattern of L(:,k)
                        let yi = yy[i]         // get and clear Y(i)
                        yy[i] = 0
                        // the nonzero entry L(k,i)
                        let l_ki = yi / dg[i]
                        let p2 = lp[i] + nz[i]
                        var p = lp[i]
                        while p < p2 {
                            yy[li[p]] = yy[li[p]].addingProduct(-lx[p], yi)
                            p += 1
                        }
                        d = d - l_ki * yi      // d -= real(l_ki * conj(yi)): the product is inside real(), not fused
                        li[p] = k              // store L(k,i) in column form of L
                        lx[p] = l_ki
                        nz[i] += 1             // increment count of nonzeros in col i
                        top += 1
                    }
                    dg[k] = d
                    if d == 0 {
                        okLocal = false        // failure, D(k,k) is zero
                        break
                    }
                }
            }}}}}}}}}}}}
            ok = okLocal
        }

        /// SimplicialCholeskyBase::_solve_impl(b, dest) for one dense vector.
        func solve(_ b: UnsafePointer<Double>, _ dest: UnsafeMutablePointer<Double>) {
            let n = self.n
            if !ok { return }
            withUnsafeTemporaryAllocation(of: Double.self, capacity: max(n, 1)) { buf in
                let x = buf.baseAddress!
                permP.withUnsafeBufferPointer { P in
                    for i in 0..<n { x[P[i]] = b[i] }       // dest = m_P * b
                }
                let nnzL = Lp[n]
                Lp.withUnsafeBufferPointer { lp in
                Li.withUnsafeBufferPointer { li in
                Lx.withUnsafeBufferPointer { lx in
                    if nnzL > 0 {
                        // matrixL().solveInPlace(dest): unit lower, column-major
                        for i in 0..<n {
                            let tmp = x[i]
                            if tmp != 0 {
                                for p in lp[i]..<lp[i + 1] { x[li[p]] = x[li[p]].addingProduct(-tmp, lx[p]) }
                            }
                        }
                    }
                    // dest = m_diag.asDiagonal().inverse() * dest
                    diag.withUnsafeBufferPointer { dg in
                        for i in 0..<n { x[i] = (1.0 / dg[i]) * x[i] }
                    }
                    if nnzL > 0 {
                        // matrixU().solveInPlace(dest): unit upper = L^T, row-major
                        var i = n - 1
                        while i >= 0 {
                            var tmp = x[i]
                            for p in lp[i]..<lp[i + 1] { tmp = tmp.addingProduct(-lx[p], x[li[p]]) }
                            x[i] = tmp
                            i -= 1
                        }
                    }
                }}}
                permPinv.withUnsafeBufferPointer { Pinv in
                    for k in 0..<n { dest[Pinv[k]] = x[k] }   // dest = m_Pinv * dest
                }
            }
        }

        /// Eigen::internal::minimum_degree_ordering (OrderingMethods/Amd.h, Eigen 3.4.0; CSparse's
        /// cs_amd by T. Davis, LGPL in CSparse, MPL2 in Eigen). C (Cp: n + 1, Ci) is the full
        /// symmetric pattern including the diagonal; it is destroyed. Returns perm.indices() (n).
        static func minimumDegreeOrdering(_ n: Int, _ CpIn: inout [Int], _ CiIn: inout [Int]) -> [Int] {
            @inline(__always) func amd_flip(_ i: Int) -> Int { -i - 2 }
            var dense = max(16, Int(10 * Double(n).squareRoot()))   // find dense threshold
            dense = min(n - 2, dense)

            var cnz = CpIn[n]
            let t = cnz + cnz / 5 + 2 * n                            // add elbow room to C
            var perm = [Int](repeating: 0, count: n + 1)
            CiIn.append(contentsOf: [Int](repeating: 0, count: max(0, t - CiIn.count)))
            var Wv = [Int](repeating: 0, count: 8 * (n + 1))

            var d = 0, dk = 0, dext = 0, lemax = 0, e = 0, elenk = 0, eln = 0, i = 0, j = 0, k = 0
            var jlast = 0, ln = 0, nzmax = 0, mindeg = 0, nvi = 0, nvj = 0, nvk = 0, mark = 0, wnvi = 0
            var nel = 0, p = 0, p1 = 0, p2 = 0, p3 = 0, p4 = 0, pj = 0, pk = 0, pk1 = 0, pk2 = 0, pn = 0, q = 0, h = 0
            var okFlag = false

            Wv.withUnsafeMutableBufferPointer { Wb in
            perm.withUnsafeMutableBufferPointer { permB in
            CpIn.withUnsafeMutableBufferPointer { CpB in
            CiIn.withUnsafeMutableBufferPointer { CiB in
                let W = Wb.baseAddress!
                let len = W, nv = W + (n + 1), next = W + 2 * (n + 1), head = W + 3 * (n + 1)
                let elen = W + 4 * (n + 1), degree = W + 5 * (n + 1), w = W + 6 * (n + 1), hhead = W + 7 * (n + 1)
                let last = permB.baseAddress!                          // use P as workspace for last
                let Cp = CpB.baseAddress!, Ci = CiB.baseAddress!

                /* cs_wclear: clear w */
                func wclear(_ markIn: Int, _ lemax: Int) -> Int {
                    var mark = markIn
                    if mark < 2 || (mark + lemax < 0) {
                        for kk in 0..<n where w[kk] != 0 { w[kk] = 1 }
                        mark = 2
                    }
                    return mark   // at this point, w[0..n-1] < mark holds
                }

                // --- Initialize quotient graph
                for kk in 0..<n { len[kk] = Cp[kk + 1] - Cp[kk] }
                len[n] = 0
                nzmax = t

                for ii in 0...n {
                    head[ii] = -1          // degree list i is empty
                    last[ii] = -1
                    next[ii] = -1
                    hhead[ii] = -1         // hash list i is empty
                    nv[ii] = 1             // node i is just one node
                    w[ii] = 1              // node i is alive
                    elen[ii] = 0           // Ek of node i is empty
                    degree[ii] = len[ii]   // degree of node i
                }
                mark = wclear(0, 0)        // clear w

                // --- Initialize degree lists
                for ii in 0..<n {
                    var has_diag = false
                    var pp = Cp[ii]
                    while pp < Cp[ii + 1] {
                        if Ci[pp] == ii { has_diag = true; break }
                        pp += 1
                    }
                    d = degree[ii]
                    if d == 1 && has_diag {              // node i is empty
                        elen[ii] = -2                    // element i is dead
                        nel += 1
                        Cp[ii] = -1                      // i is a root of assembly tree
                        w[ii] = 0
                    } else if d > dense || !has_diag {   // node i is dense or has no structural diagonal element
                        nv[ii] = 0                       // absorb i into element n
                        elen[ii] = -1                    // node i is dead
                        nel += 1
                        Cp[ii] = amd_flip(n)
                        nv[n] += 1
                    } else {
                        if head[d] != -1 { last[head[d]] = ii }
                        next[ii] = head[d]               // put node i in degree list d
                        head[d] = ii
                    }
                }

                elen[n] = -2                             // n is a dead element
                Cp[n] = -1                               // n is a root of assembly tree
                w[n] = 0                                 // n is a dead element

                while nel < n {                          // while (selecting pivots) do
                    // --- Select node of minimum approximate degree
                    k = -1
                    while mindeg < n {
                        k = head[mindeg]
                        if k != -1 { break }
                        mindeg += 1
                    }
                    if next[k] != -1 { last[next[k]] = -1 }
                    head[mindeg] = next[k]               // remove k from degree list
                    elenk = elen[k]                      // elenk = |Ek|
                    nvk = nv[k]                          // # of nodes k represents
                    nel += nvk                           // nv[k] nodes of A eliminated

                    // --- Garbage collection
                    if elenk > 0 && cnz + mindeg >= nzmax {
                        for jj in 0..<n {
                            p = Cp[jj]
                            if p >= 0 {                  // j is a live node or element
                                Cp[jj] = Ci[p]           // save first entry of object
                                Ci[p] = amd_flip(jj)     // first entry is now amd_flip(j)
                            }
                        }
                        q = 0; p = 0
                        while p < cnz {                  // scan all of memory
                            j = amd_flip(Ci[p]); p += 1
                            if j >= 0 {                  // found object j
                                Ci[q] = Cp[j]            // restore first entry of object
                                Cp[j] = q; q += 1        // new pointer to object j
                                var k3 = 0
                                while k3 < len[j] - 1 { Ci[q] = Ci[p]; q += 1; p += 1; k3 += 1 }
                            }
                        }
                        cnz = q                          // Ci[cnz...nzmax-1] now free
                    }

                    // --- Construct new element
                    dk = 0
                    nv[k] = -nvk                         // flag k as in Lk
                    p = Cp[k]
                    pk1 = (elenk == 0) ? p : cnz         // do in place if elen[k] == 0
                    pk2 = pk1
                    var k1 = 1
                    while k1 <= elenk + 1 {
                        if k1 > elenk {
                            e = k                        // search the nodes in k
                            pj = p                       // list of nodes starts at Ci[pj]
                            ln = len[k] - elenk          // length of list of nodes in k
                        } else {
                            e = Ci[p]; p += 1            // search the nodes in e
                            pj = Cp[e]
                            ln = len[e]                  // length of list of nodes in e
                        }
                        var k2 = 1
                        while k2 <= ln {
                            i = Ci[pj]; pj += 1
                            k2 += 1
                            nvi = nv[i]
                            if nvi <= 0 { continue }     // node i dead, or seen
                            dk += nvi                    // degree[Lk] += size of node i
                            nv[i] = -nvi                 // negate nv[i] to denote i in Lk
                            Ci[pk2] = i; pk2 += 1        // place i in Lk
                            if next[i] != -1 { last[next[i]] = last[i] }
                            if last[i] != -1 {           // remove i from degree list
                                next[last[i]] = next[i]
                            } else {
                                head[degree[i]] = next[i]
                            }
                        }
                        if e != k {
                            Cp[e] = amd_flip(k)          // absorb e into k
                            w[e] = 0                     // e is now a dead element
                        }
                        k1 += 1
                    }
                    if elenk != 0 { cnz = pk2 }          // Ci[cnz...nzmax] is free
                    degree[k] = dk                       // external degree of k - |Lk\i|
                    Cp[k] = pk1                          // element k is in Ci[pk1..pk2-1]
                    len[k] = pk2 - pk1
                    elen[k] = -2                         // k is now an element

                    // --- Find set differences
                    mark = wclear(mark, lemax)           // clear w if necessary
                    pk = pk1
                    while pk < pk2 {                     // scan 1: find |Le\Lk|
                        i = Ci[pk]
                        pk += 1
                        eln = elen[i]
                        if eln <= 0 { continue }         // skip if elen[i] empty
                        nvi = -nv[i]                     // nv[i] was negated
                        wnvi = mark - nvi
                        p = Cp[i]
                        while p <= Cp[i] + eln - 1 {     // scan Ei
                            e = Ci[p]
                            if w[e] >= mark {
                                w[e] -= nvi              // decrement |Le\Lk|
                            } else if w[e] != 0 {        // ensure e is a live element
                                w[e] = degree[e] + wnvi  // 1st time e seen in scan 1
                            }
                            p += 1
                        }
                    }

                    // --- Degree update
                    pk = pk1
                    while pk < pk2 {                     // scan2: degree update
                        i = Ci[pk]                       // consider node i in Lk
                        pk += 1
                        p1 = Cp[i]
                        p2 = p1 + elen[i] - 1
                        pn = p1
                        h = 0; d = 0
                        p = p1
                        while p <= p2 {                  // scan Ei
                            e = Ci[p]
                            if w[e] != 0 {               // e is an unabsorbed element
                                dext = w[e] - mark       // dext = |Le\Lk|
                                if dext > 0 {
                                    d += dext            // sum up the set differences
                                    Ci[pn] = e; pn += 1  // keep e in Ei
                                    h += e               // compute the hash of node i
                                } else {
                                    Cp[e] = amd_flip(k)  // aggressive absorb. e->k
                                    w[e] = 0             // e is a dead element
                                }
                            }
                            p += 1
                        }
                        elen[i] = pn - p1 + 1            // elen[i] = |Ei|
                        p3 = pn
                        p4 = p1 + len[i]
                        p = p2 + 1
                        while p < p4 {                   // prune edges in Ai
                            j = Ci[p]
                            p += 1
                            nvj = nv[j]
                            if nvj <= 0 { continue }     // node j dead or in Lk
                            d += nvj                     // degree(i) += |j|
                            Ci[pn] = j; pn += 1          // place j in node list of i
                            h += j                       // compute hash for node i
                        }
                        if d == 0 {                      // check for mass elimination
                            Cp[i] = amd_flip(k)          // absorb i into k
                            nvi = -nv[i]
                            dk -= nvi                    // |Lk| -= |i|
                            nvk += nvi                   // |k| += nv[i]
                            nel += nvi
                            nv[i] = 0
                            elen[i] = -1                 // node i is dead
                        } else {
                            degree[i] = min(degree[i], d)  // update degree(i)
                            Ci[pn] = Ci[p3]              // move first node to end
                            Ci[p3] = Ci[p1]              // move 1st el. to end of Ei
                            Ci[p1] = k                   // add k as 1st element in of Ei
                            len[i] = pn - p1 + 1         // new len of adj. list of node i
                            h %= n                       // finalize hash of i
                            next[i] = hhead[h]           // place i in hash bucket
                            hhead[h] = i
                            last[i] = h                  // save hash of i in last[i]
                        }
                    }                                    // scan2 is done
                    degree[k] = dk                       // finalize |Lk|
                    lemax = max(lemax, dk)
                    mark = wclear(mark + lemax, lemax)   // clear w

                    // --- Supernode detection
                    pk = pk1
                    while pk < pk2 {
                        i = Ci[pk]
                        pk += 1
                        if nv[i] >= 0 { continue }       // skip if i is dead
                        h = last[i]                      // scan hash bucket of node i
                        i = hhead[h]
                        hhead[h] = -1                    // hash bucket will be empty
                        while i != -1 && next[i] != -1 {
                            ln = len[i]
                            eln = elen[i]
                            p = Cp[i] + 1
                            while p <= Cp[i] + ln - 1 { w[Ci[p]] = mark; p += 1 }
                            jlast = i
                            j = next[i]
                            while j != -1 {              // compare i with all j
                                okFlag = (len[j] == ln) && (elen[j] == eln)
                                p = Cp[j] + 1
                                while okFlag && p <= Cp[j] + ln - 1 {
                                    if w[Ci[p]] != mark { okFlag = false }   // compare i and j
                                    p += 1
                                }
                                if okFlag {              // i and j are identical
                                    Cp[j] = amd_flip(i)  // absorb j into i
                                    nv[i] += nv[j]
                                    nv[j] = 0
                                    elen[j] = -1         // node j is dead
                                    j = next[j]          // delete j from hash bucket
                                    next[jlast] = j
                                } else {
                                    jlast = j            // j and i are different
                                    j = next[j]
                                }
                            }
                            i = next[i]
                            mark += 1
                        }
                    }

                    // --- Finalize new element
                    p = pk1
                    pk = pk1
                    while pk < pk2 {                     // finalize Lk
                        i = Ci[pk]
                        pk += 1
                        nvi = -nv[i]
                        if nvi <= 0 { continue }         // skip if i is dead
                        nv[i] = nvi                      // restore nv[i]
                        d = degree[i] + dk - nvi         // compute external degree(i)
                        d = min(d, n - nel - nvi)
                        if head[d] != -1 { last[head[d]] = i }
                        next[i] = head[d]                // put i back in degree list
                        last[i] = -1
                        head[d] = i
                        mindeg = min(mindeg, d)          // find new minimum degree
                        degree[i] = d
                        Ci[p] = i; p += 1                // place i in Lk
                    }
                    nv[k] = nvk                          // # nodes absorbed into k
                    len[k] = p - pk1
                    if len[k] == 0 {                     // length of adj list of element k
                        Cp[k] = -1                       // k is a root of the tree
                        w[k] = 0                         // k is now a dead element
                    }
                    if elenk != 0 { cnz = p }            // free unused space in Lk
                }

                // --- Postordering
                for ii in 0..<n { Cp[ii] = amd_flip(Cp[ii]) }   // fix assembly tree
                for jj in 0...n { head[jj] = -1 }
                var jj = n
                while jj >= 0 {                          // place unordered nodes in lists
                    if nv[jj] <= 0 {                     // skip if j is an element
                        next[jj] = head[Cp[jj]]          // place j in list of its parent
                        head[Cp[jj]] = jj
                    }
                    jj -= 1
                }
                var ee = n
                while ee >= 0 {                          // place elements in lists
                    if nv[ee] > 0 && Cp[ee] != -1 {      // skip unless e is an element
                        next[ee] = head[Cp[ee]]          // place e in list of its parent
                        head[Cp[ee]] = ee
                    }
                    ee -= 1
                }
                let post = permB.baseAddress!, stack = w
                var kk = 0
                for ii in 0...n {                        // postorder the assembly tree
                    if Cp[ii] == -1 {
                        // cs_tdfs: depth-first search and postorder of a tree rooted at node ii
                        var top = 0
                        stack[0] = ii                    // place j on the stack
                        while top >= 0 {                 // while (stack is not empty)
                            let pp = stack[top]          // p = top of stack
                            let ic = head[pp]            // i = youngest child of p
                            if ic == -1 {
                                top -= 1                 // p has no unordered children left
                                post[kk] = pp; kk += 1   // node p is the kth postordered node
                            } else {
                                head[pp] = next[ic]      // remove i from children of p
                                top += 1
                                stack[top] = ic          // start dfs on child node i
                            }
                        }
                    }
                }
            }}}}
            _ = (dext, q, wnvi, nvj, okFlag)
            perm.removeLast(perm.count - n)              // perm.indices().conservativeResize(n)
            return perm
        }
    }

    // MARK: - Block solver

    /// g2o::BlockSolver<Traits> (Schur complement over the marginalized vertices). One class for
    /// BlockSolver_6_3 / BlockSolver_7_3 (fixed-size blocks) and, through the subclass
    /// BlockSolverX, for BlockSolverX (dynamic blocks): the block sizes come from the vertices;
    /// `fixedBlockSizes` selects Eigen's fixed 3x3 or dynamic (PartialPivLU) landmark inverse.
    class BlockSolver {
        let linearSolver: LinearSolver
        /// true: BlockSolver<BlockSolverTraits<P, L>> with fixed sizes; false: BlockSolverX.
        let fixedBlockSizes: Bool
        /// g2o: Solver::_optimizer (set by init()).
        weak var optimizer: SparseOptimizer?
        /// g2o: _doSchur (setSchur / schur()).
        var doSchur = true

        private(set) var numPoses = 0
        private(set) var numLandmarks = 0
        private(set) var sizePoses = 0
        private(set) var sizeLandmarks = 0

        // g2o: _x, _b, _coefficients, _bschur
        private let xBuf = DBuffer()
        private let bBuf = DBuffer()
        private let coefBuf = DBuffer()
        private let bschurBuf = DBuffer()
        // g2o: _Hpp, _Hschur, _Hpl, _Hll, _DInvSchur
        private let Hpp = BlockCCS()
        private let Hschur = BlockCCS()
        private let Hpl = BlockCCS()
        private var hllOff: [Int] = []
        private var hllDim: [Int] = []
        private var hllBase: [Int] = []
        private var hllTotal = 0
        private let hllVals = DBuffer()
        private let dInvVals = DBuffer()
        private var poseDim: [Int] = []
        private var poseDiagOff: [Int] = []
        // Hpp block -> Hschur value offset, and the block rows of Hschur (g2o: _HschurTransposedCCS)
        private var hppToSchur: [Int] = []
        private var schurRowPtr: [Int] = []
        private var schurRowCol: [Int] = []
        private var schurRowOff: [Int] = []
        // per active edge: first slot of its vertex pairs; per slot: target block (kind, offset)
        private var pairStart: [Int] = []
        private var pairKind: [UInt8] = []
        private var pairOff: [Int] = []
        private var pairR: [Int32] = []
        private var pairC: [Int32] = []
        // diagonal backups of setLambda
        private let diagBackup = DBuffer()
        // scratch
        private var scratchDim = 0
        private var jacobianScratch = 0
        private let sA = DBuffer(), sB = DBuffer(), sC = DBuffer(), sD = DBuffer(), sE = DBuffer(), sF = DBuffer()
        private let sJ = DBuffer(), sOmega = DBuffer(), sW = DBuffer(), sErr = DBuffer(), sOR = DBuffer(), sP = DBuffer()

        /// BlockSolver_6_3 / BlockSolver_7_3 (fixed block sizes).
        init(_ linearSolver: LinearSolver) {
            self.linearSolver = linearSolver
            self.fixedBlockSizes = true
        }
        init(_ linearSolver: LinearSolver, fixedBlockSizes: Bool) {
            self.linearSolver = linearSolver
            self.fixedBlockSizes = fixedBlockSizes
        }

        /// g2o: Solver::x() / b() / vectorSize()
        func x() -> UnsafeMutablePointer<Double> { xBuf.ptr }
        func b() -> UnsafeMutablePointer<Double> { bBuf.ptr }
        func vectorSize() -> Int { sizePoses + sizeLandmarks }
        func schur() -> Bool { doSchur }
        func setSchur(_ s: Bool) { doSchur = s }

        /// BlockSolver::init(optimizer, online)
        func initialize(_ optimizer: SparseOptimizer, _ online: Bool) -> Bool {
            self.optimizer = optimizer
            if !online {
                Hpp.clear()
                Hpl.clear()
                hllVals.zero(hllTotal)
            }
            linearSolver.initialize()
            return true
        }

        /// BlockSolver::buildStructure
        func buildStructure() -> Bool {
            guard let optimizer = optimizer else { return false }
            let mapping = optimizer.indexMapping()
            numPoses = 0
            numLandmarks = 0
            sizePoses = 0
            sizeLandmarks = 0
            poseDim.removeAll(keepingCapacity: true)
            hllDim.removeAll(keepingCapacity: true)
            hllBase.removeAll(keepingCapacity: true)
            var maxDim = 1
            for v in mapping {
                let dim = v.dimension
                if dim > maxDim { maxDim = dim }
                if !v._marginalized {
                    v._colInHessian = sizePoses
                    sizePoses += dim
                    poseDim.append(dim)
                    numPoses += 1
                } else {
                    v._colInHessian = sizeLandmarks
                    hllBase.append(sizeLandmarks)
                    sizeLandmarks += dim
                    hllDim.append(dim)
                    numLandmarks += 1
                }
            }
            let sparseDim = sizePoses + sizeLandmarks
            xBuf.ensure(sparseDim); xBuf.zero(sparseDim)
            bBuf.ensure(sparseDim); bBuf.zero(sparseDim)
            diagBackup.ensure(sparseDim)
            if doSchur {
                coefBuf.ensure(sparseDim)
                bschurBuf.ensure(sizePoses)
            }

            let edges = optimizer.activeEdges()
            // vertex pairs of every active edge (the loops of g2o's buildStructure), classified
            //   kind 0: Hpp block (ind1, ind2); 1: Hpp block (ind2, ind1), the edge writes it transposed;
            //   kind 2: Hpl block (pose ind1, landmark ind2); 3: Hpl block (pose ind2, landmark ind1), transposed;
            //   kind 255: no block (a fixed vertex, or two marginalized vertices).
            var hppB = BlockPatternBuilder(rows: numPoses, cols: numPoses, upper: true)
            var hplB = BlockPatternBuilder(rows: numPoses, cols: numLandmarks, upper: false)
            for i in 0..<numPoses { hppB.add(i, i) }
            pairStart.removeAll(keepingCapacity: true)
            pairKind.removeAll(keepingCapacity: true)
            pairR.removeAll(keepingCapacity: true)
            pairC.removeAll(keepingCapacity: true)
            pairStart.reserveCapacity(edges.count)
            var maxEdgeDim = 0
            var maxJacobianTotal = 0
            for e in edges {
                let nv = e._vertices.count
                if e._dimension > maxEdgeDim { maxEdgeDim = e._dimension }
                var jt = 0
                for v in e._vertices { jt += e._dimension * v!.dimension }
                if jt > maxJacobianTotal { maxJacobianTotal = jt }
                pairStart.append(pairKind.count)
                let nPairs = nv * (nv - 1) / 2
                for _ in 0..<nPairs {
                    pairKind.append(255)
                    pairR.append(-1)
                    pairC.append(-1)
                }
                let base = pairStart[pairStart.count - 1]
                for viIdx in 0..<nv {
                    let v1 = e._vertices[viIdx]!
                    let ind1 = v1._hessianIndex
                    if ind1 == -1 { continue }
                    for vjIdx in (viIdx + 1)..<nv {
                        let v2 = e._vertices[vjIdx]!
                        let ind2 = v2._hessianIndex
                        if ind2 == -1 { continue }
                        let slot = base + viIdx * nv - viIdx * (viIdx + 1) / 2 + (vjIdx - viIdx - 1)
                        if !v1._marginalized && !v2._marginalized {
                            if ind1 > ind2 {
                                pairKind[slot] = 1; pairR[slot] = Int32(ind2); pairC[slot] = Int32(ind1)
                                hppB.add(ind2, ind1)
                            } else {
                                pairKind[slot] = 0; pairR[slot] = Int32(ind1); pairC[slot] = Int32(ind2)
                                hppB.add(ind1, ind2)
                            }
                        } else if v1._marginalized && v2._marginalized {
                            // RAINER hmm.... should we ever reach this here????  (not supported: no block)
                        } else if v1._marginalized {
                            pairKind[slot] = 3; pairR[slot] = Int32(ind2); pairC[slot] = Int32(ind1 - numPoses)
                            hplB.add(ind2, ind1 - numPoses)
                        } else {
                            pairKind[slot] = 2; pairR[slot] = Int32(ind1); pairC[slot] = Int32(ind2 - numPoses)
                            hplB.add(ind1, ind2 - numPoses)
                        }
                    }
                }
            }
            scratchDim = max(maxDim, maxEdgeDim)
            jacobianScratch = maxJacobianTotal
            ensureScratch()

            // Hpp
            let hppPat = hppB.finish()
            Hpp.setPattern(rowDim: poseDim, colDim: poseDim, colPtr: hppPat.colPtr, rowIdx: hppPat.rowIdx)
            // Hll (diagonal blocks)
            hllOff.removeAll(keepingCapacity: true)
            var off = 0
            for d in hllDim { hllOff.append(off); off += d * d }
            hllTotal = off
            hllVals.ensure(off); hllVals.zero(off)
            dInvVals.ensure(off)
            // Hpl
            let hplPat = hplB.finish()
            Hpl.setPattern(rowDim: poseDim, colDim: hllDim, colPtr: hplPat.colPtr, rowIdx: hplPat.rowIdx)

            // vertex diagonal blocks (mapHessianMemory) and the diagonal offsets for setLambda
            poseDiagOff.removeAll(keepingCapacity: true)
            for i in 0..<numPoses {
                poseDiagOff.append(Hpp.valOff[Hpp.colPtr[i + 1] - 1])
            }
            for (idx, v) in mapping.enumerated() {
                if idx < numPoses { v._hOffset = poseDiagOff[idx] } else { v._hOffset = hllOff[idx - numPoses] }
            }

            // the offsets of the edges' blocks (mapHessianMemory of the edges)
            pairOff = [Int](repeating: -1, count: pairKind.count)
            for s in 0..<pairKind.count {
                let kind = pairKind[s]
                if kind == 255 { continue }
                if kind < 2 {
                    pairOff[s] = Hpp.valOff[Hpp.find(Int(pairR[s]), Int(pairC[s]))]
                } else {
                    pairOff[s] = Hpl.valOff[Hpl.find(Int(pairR[s]), Int(pairC[s]))]
                }
            }

            if !doSchur || numLandmarks == 0 {
                hppToSchur.removeAll(keepingCapacity: true)
                return true
            }

            // pattern of the Schur complement, as g2o builds it: schurMatrixLookup gets the pose-pose
            // blocks of the active edges and, for every marginalized vertex v, the pairs i1 <= i2 of the
            // vertices with a Hessian index on ALL edges of v (v->edges(), inactive ones included, e.g.
            // outliers moved to level 1); solve()'s _Hpp->add(_Hschur) then allocates Hpp's remaining
            // blocks (the diagonal). Blocks that stay zero matter: LinearSolverEigen's AMD ordering
            // depends on the pattern.
            var schurB = BlockPatternBuilder(rows: numPoses, cols: numPoses, upper: true)
            for c in 0..<numPoses {
                for t in Hpp.colPtr[c]..<Hpp.colPtr[c + 1] { schurB.add(Hpp.rowIdx[t], c) }
            }
            var adjacent: [Int] = []
            for l in 0..<numLandmarks {
                let v = mapping[numPoses + l]
                adjacent.removeAll(keepingCapacity: true)
                for e in v._edges {
                    for vv in e._vertices {
                        guard let v1 = vv, v1 !== v else { continue }
                        let i1 = v1._hessianIndex
                        if i1 == -1 || i1 >= numPoses { continue } // (a second marginalized vertex: not supported)
                        adjacent.append(i1)
                    }
                }
                for i1 in adjacent {
                    for i2 in adjacent where i1 <= i2 { schurB.add(i1, i2) }
                }
            }
            let schurPat = schurB.finish()
            Hschur.setPattern(rowDim: poseDim, colDim: poseDim, colPtr: schurPat.colPtr, rowIdx: schurPat.rowIdx)
            hppToSchur = [Int](repeating: 0, count: Hpp.rowIdx.count)
            for c in 0..<numPoses {
                for t in Hpp.colPtr[c]..<Hpp.colPtr[c + 1] {
                    hppToSchur[t] = Hschur.valOff[Hschur.find(Hpp.rowIdx[t], c)]
                }
            }
            // block rows of Hschur (columns of the transposed CCS), sorted by column
            schurRowPtr = [Int](repeating: 0, count: numPoses + 1)
            for t in 0..<Hschur.rowIdx.count { schurRowPtr[Hschur.rowIdx[t] + 1] += 1 }
            for i in 0..<numPoses { schurRowPtr[i + 1] += schurRowPtr[i] }
            var fill = schurRowPtr
            schurRowCol = [Int](repeating: 0, count: Hschur.rowIdx.count)
            schurRowOff = [Int](repeating: 0, count: Hschur.rowIdx.count)
            for c in 0..<numPoses {
                for t in Hschur.colPtr[c]..<Hschur.colPtr[c + 1] {
                    let r = Hschur.rowIdx[t]
                    schurRowCol[fill[r]] = c
                    schurRowOff[fill[r]] = Hschur.valOff[t]
                    fill[r] += 1
                }
            }
            return true
        }

        /// BlockSolver::solve
        func solve() -> Bool {
            if !doSchur || numLandmarks == 0 {
                // without marginalized vertices the Schur complement is Hpp itself
                if sizePoses == 0 { return true }
                return linearSolver.solve(Hpp, xBuf.ptr, bBuf.ptr)
            }

            // schur thing
            // local copies of the index arrays (no exclusivity checks in the loops)
            let numPoses = self.numPoses, numLandmarks = self.numLandmarks
            let sizePoses = self.sizePoses, sizeLandmarks = self.sizeLandmarks
            let poseDim = self.poseDim, hllDim = self.hllDim, hllOff = self.hllOff, hllBase = self.hllBase
            let poseBase = Hpp.rowBase
            let hppColPtr = Hpp.colPtr, hppRowIdx = Hpp.rowIdx, hppValOff = Hpp.valOff, hppToSchur = self.hppToSchur
            let hplColPtr = Hpl.colPtr, hplRowIdx = Hpl.rowIdx, hplValOff = Hpl.valOff
            let schurRowPtr = self.schurRowPtr, schurRowCol = self.schurRowCol, schurRowOff = self.schurRowOff

            // _Hschur = _Hpp, but keeping the pattern of _Hschur
            Hschur.clear()
            let hs = Hschur.values.ptr
            let hp = Hpp.values.ptr
            for c in 0..<numPoses {
                let dc = poseDim[c]
                for t in hppColPtr[c]..<hppColPtr[c + 1] {
                    let n = poseDim[hppRowIdx[t]] * dc
                    let src = hp + hppValOff[t]
                    let dst = hs + hppToSchur[t]
                    for q in 0..<n { dst[q] += src[q] }
                }
            }
            let coef = coefBuf.ptr
            coef.update(repeating: 0, count: sizePoses)
            let bv = bBuf.ptr
            let hpl = Hpl.values.ptr
            let hll = hllVals.ptr
            let dinvAll = dInvVals.ptr
            let s1 = sA.ptr, s3 = sC.ptr

            for landmarkIndex in 0..<numLandmarks {
                // calculate inverse block for the landmark
                let L = hllDim[landmarkIndex]
                let D = hll + hllOff[landmarkIndex]
                let Dinv = dinvAll + hllOff[landmarkIndex]
                // Dinv = D->inverse(): Matrix3d (BlockSolver_6_3 / _7_3) or MatrixXd (BlockSolverX)
                if L == 3 && fixedBlockSizes {
                    g2o.eigenInverse3x3Fixed(D, Dinv)
                } else {
                    g2o.eigenInverseDynamic(D, L, Dinv)
                }

                // db = Dinv * b_l
                let db = s3
                let blp = bv + (sizePoses + hllBase[landmarkIndex])
                for i in 0..<L { db[i] = schurCoeff(Dinv, L, i, blp, 1, L, i < (L / 2) * 2, fixedBlockSizes) }

                let c0 = hplColPtr[landmarkIndex], c1 = hplColPtr[landmarkIndex + 1]
                var itOuter = c0
                while itOuter < c1 {
                    let i1 = hplRowIdx[itOuter]
                    let P = poseDim[i1]
                    let Bi = hpl + hplValOff[itOuter]

                    // BDinv = Bi * Dinv (lazy product; the MatrixXd temporary of BlockSolverX is aligned, P even)
                    for c in 0..<L {
                        let dc = UnsafePointer(Dinv + c * L)
                        for i in 0..<P { s1[c * P + i] = schurCoeff(Bi, P, i, dc, 1, L, i < (P / 2) * 2, fixedBlockSizes) }
                    }
                    // Bb += Bi * db (fixed: lazy product, unaligned packets from row 0; dynamic: GEMV kernel)
                    let cp = coef + poseBase[i1]
                    for i in 0..<P { cp[i] += schurCoeff(Bi, P, i, UnsafePointer(db), 1, L, i < (P / 2) * 2, fixedBlockSizes) }

                    // walk the row i1 of Hschur in step with the landmark column
                    var target = schurRowPtr[i1]
                    var itInner = itOuter
                    while itInner < c1 {
                        let i2 = hplRowIdx[itInner]
                        let P2 = poseDim[i2]
                        let Bj = hpl + hplValOff[itInner]
                        while schurRowCol[target] < i2 { target += 1 }
                        let Hi1i2 = hs + schurRowOff[target]
                        // Hi1i2 -= BDinv * Bj^T
                        for c in 0..<P2 {
                            for i in 0..<P { Hi1i2[c * P + i] -= schurCoeff(UnsafePointer(s1), P, i, Bj + c, P2, L, i < (P / 2) * 2, fixedBlockSizes) }
                        }
                        itInner += 1
                    }
                    itOuter += 1
                }
            }

            // _bschur = _b for calling solver, and not touching _b
            let bs = bschurBuf.ptr
            for i in 0..<sizePoses { bs[i] = bv[i] }
            for i in 0..<sizePoses { bs[i] -= coef[i] }

            let xp = xBuf.ptr
            let solvedPoses = linearSolver.solve(Hschur, xp, bs)
            if !solvedPoses { return false }

            // _x contains the solution for the poses, now applying it to the landmarks
            let xl = xp + sizePoses
            let cp = coef
            let cl = coef + sizePoses
            let bl = bv + sizePoses

            // cp = -xp
            for i in 0..<sizePoses { cp[i] = -xp[i] }
            // cl = bl
            for i in 0..<sizeLandmarks { cl[i] = bl[i] }
            // cl = bl - Bt * xp   (_HplCCS->rightMultiply: cl_l += B^T * cp_p)
            for l in 0..<numLandmarks {
                let L = hllDim[l]
                for t in hplColPtr[l]..<hplColPtr[l + 1] {
                    let p = hplRowIdx[t]
                    let P = poseDim[p]
                    let A = hpl + hplValOff[t], xv = cp + poseBase[p]
                    let clp = cl + hllBase[l]
                    for j in 0..<L {
                        let col = A + j * P
                        var r: Double
                        if fixedBlockSizes {
                            // vectorised redux of the P products (packets as a tree, lane0 + lane1, odd rest)
                            func vtree(_ q: Int, _ n: Int) -> (Double, Double) {
                                if n == 1 { return (col[2 * q] * xv[2 * q], col[2 * q + 1] * xv[2 * q + 1]) }
                                let h = n / 2
                                let a = vtree(q, h), b = vtree(q + h, n - h)
                                return (a.0 + b.0, a.1 + b.1)
                            }
                            let np = P / 2
                            if np == 0 { r = col[0] * xv[0] } else {
                                let v = vtree(0, np)
                                r = v.0 + v.1
                                if 2 * np != P { r = r + col[P - 1] * xv[P - 1] }
                            }
                        } else {
                            // row-major GEMV kernel: two lanes of fma over the pairs, lane0 + lane1, odd tail
                            var l0 = 0.0, l1 = 0.0
                            var k = 0
                            while k + 2 <= P { l0 = l0.addingProduct(col[k], xv[k]); l1 = l1.addingProduct(col[k + 1], xv[k + 1]); k += 2 }
                            r = l0 + l1
                            while k < P { r = r + col[k] * xv[k]; k += 1 }
                        }
                        clp[j] += r
                    }
                }
            }
            // xl = Dinv * cl   (_DInvSchur->multiply)
            for i in 0..<sizeLandmarks { xl[i] = 0 }
            for l in 0..<numLandmarks {
                let L = hllDim[l]
                let xlp = xl + hllBase[l]
                for i in 0..<L { xlp[i] += schurCoeff(UnsafePointer(dinvAll + hllOff[l]), L, i, UnsafePointer(cl + hllBase[l]), 1, L, i < (L / 2) * 2, fixedBlockSizes) }
            }
            return true
        }

        private func ensureScratch() {
            let n = scratchDim * scratchDim + 16
            sA.ensure(n); sB.ensure(n); sC.ensure(n); sD.ensure(n); sE.ensure(n); sF.ensure(n)
            sJ.ensure(jacobianScratch + 16); sOmega.ensure(n); sW.ensure(n); sErr.ensure(scratchDim + 4); sOR.ensure(scratchDim + 4); sP.ensure(scratchDim + 4)
        }

        /// BlockSolver::buildSystem
        @discardableResult
        func buildSystem() -> Bool {
            guard let optimizer = optimizer else { return false }
            // clear b vector, Hpp, Hll, Hpl
            bBuf.zero(sizePoses + sizeLandmarks)
            Hpp.clear()
            if doSchur {
                hllVals.zero(hllTotal)
                Hpl.clear()
            }

            let edges = optimizer.activeEdges()
            let pairStart = self.pairStart, pairKind = self.pairKind, pairOff = self.pairOff
            let ctx = FormContext(sizePoses: sizePoses, hpp: Hpp.values.ptr, hpl: Hpl.values.ptr, hll: hllVals.ptr,
                                  b: bBuf.ptr, omega: sOmega.ptr, err: sErr.ptr, w: sW.ptr, jac: sJ.ptr,
                                  AtO: sA.ptr, tmp: sB.ptr, vec: sC.ptr, tmp2: sD.ptr, omegaR: sOR.ptr,
                                  tmp3: sE.ptr, prod: sP.ptr)
            for k in 0..<edges.count {
                let e = edges[k]
                e.linearizeOplus() // jacobian of the nodes' oplus (manifold)
                constructQuadraticForm(e, k, ctx, pairStart, pairKind, pairOff)
            }
            return false
        }

        /// Pointers used by constructQuadraticForm (fixed for the whole buildSystem).
        private struct FormContext {
            let sizePoses: Int
            let hpp: UnsafeMutablePointer<Double>
            let hpl: UnsafeMutablePointer<Double>
            let hll: UnsafeMutablePointer<Double>
            let b: UnsafeMutablePointer<Double>
            let omega: UnsafeMutablePointer<Double>
            let err: UnsafeMutablePointer<Double>
            let w: UnsafeMutablePointer<Double>
            let jac: UnsafeMutablePointer<Double>
            let AtO: UnsafeMutablePointer<Double>
            let tmp: UnsafeMutablePointer<Double>
            let vec: UnsafeMutablePointer<Double>
            let tmp2: UnsafeMutablePointer<Double>
            let omegaR: UnsafeMutablePointer<Double>
            let tmp3: UnsafeMutablePointer<Double>
            let prod: UnsafeMutablePointer<Double>
        }

        /// BaseUnaryEdge / BaseBinaryEdge / BaseMultiEdge::constructQuadraticForm
        private func constructQuadraticForm(_ e: Edge, _ k: Int, _ c: FormContext,
                                            _ pairStart: [Int], _ pairKind: [UInt8], _ pairOff: [Int]) {
            let nv = e._vertices.count
            let D = e._dimension
            let omega = c.omega
            let err = c.err
            e._information.data.withUnsafeBufferPointer { om in
                for q in 0..<(D * D) { omega[q] = om[q] }
            }
            e._error.withUnsafeBufferPointer { ep in
                for q in 0..<D { err[q] = ep[q] }
            }

            var rho1 = 1.0
            let robust = e._robustKernel != nil
            if let rk = e._robustKernel {
                let error = e.chi2()
                rho1 = rk.robustify(error)[1]
            }
            // robustInformation: rho[1] * _information (the rho[2] term is commented out in this copy)
            var omegaEff = omega
            if robust {
                let w = c.w
                for q in 0..<(D * D) { w[q] = rho1 * omega[q] }
                omegaEff = w
            }

            // Jacobians of the free vertices, copied into one contiguous scratch (vertex i after D * dimension of the previous ones)
            let jb = c.jac
            var jOff = 0
            for i in 0..<nv {
                let v = e._vertices[i].unsafelyUnwrapped
                let d = v.dimension
                if !v._fixed {
                    e._jacobianOplus[i].data.withUnsafeBufferPointer { jp in
                        for q in 0..<(D * d) { jb[jOff + q] = jp[q] }
                    }
                }
                jOff += D * d
            }

            let bv = c.b
            let prod = c.prod
            if nv == 1 {
                // BaseUnaryEdge::constructQuadraticForm (Eigen's fixed-size evaluation order, see eigenXtM)
                let from = e._vertices[0].unsafelyUnwrapped
                if from._fixed { return }
                let d = from.dimension
                let A = UnsafePointer(jb)
                let AtO = c.AtO, tmp = c.tmp, vec = c.vec
                let hdiag = (from._marginalized ? c.hll : c.hpp) + from._hOffset
                let bidx = from._colInHessian + (from._marginalized ? c.sizePoses : 0)
                if robust {
                    // from->b() -= rho[1] * A^T * omega * _error: ((rho[1] * A^T) * omega) * _error
                    let sA = c.tmp2
                    for q in 0..<(D * d) { sA[q] = rho1 * A[q] }
                    eigenXtM(UnsafePointer(sA), D, d, omega, D, AtO, prod)
                    eigenLazyMul(AtO, d, D, err, 1, vec, prod)
                    for q in 0..<d { bv[bidx + q] -= vec[q] }
                    // from->A() += A^T * weightedOmega * A
                    eigenXtM(A, D, d, omegaEff, D, AtO, prod)
                } else {
                    // from->b() -= A^T * omega * _error ; from->A() += A^T * omega * A
                    eigenXtM(A, D, d, omega, D, AtO, prod)
                    eigenLazyMul(AtO, d, D, err, 1, vec, prod)
                    for q in 0..<d { bv[bidx + q] -= vec[q] }
                }
                eigenLazyMul(AtO, d, D, A, d, tmp, prod)
                for q in 0..<(d * d) { hdiag[q] += tmp[q] }
                return
            }

            if nv == 2 {
                // BaseBinaryEdge::constructQuadraticForm (Eigen's fixed-size evaluation order, see eigenXtM)
                let from = e._vertices[0].unsafelyUnwrapped
                let to = e._vertices[1].unsafelyUnwrapped
                let fromNotFixed = !from._fixed
                let toNotFixed = !to._fixed
                if !fromNotFixed && !toNotFixed { return }
                let di = from.dimension, dj = to.dimension
                let A = UnsafePointer(jb), B = UnsafePointer(jb + D * di)
                let AtO = c.AtO, tmp = c.tmp, vec = c.vec, BtO = c.tmp2, negO = c.tmp3
                // Matrix<double, D, 1> omega_r = - omega * _error  ((-omega) * _error)
                let omega_r = c.omegaR
                for q in 0..<(D * D) { negO[q] = -omega[q] }
                eigenLazyMul(UnsafePointer(negO), D, D, err, 1, omega_r, prod)
                if robust { for q in 0..<D { omega_r[q] *= rho1 } }   // omega_r *= rho[1]
                // the off-diagonal block, if allocated: kind 0 / 2 _hessian (di x dj), 1 / 3 _hessianTransposed (dj x di)
                let slot = pairStart[k]
                let kind = pairKind[slot]
                let target: UnsafeMutablePointer<Double>? = kind == 255 ? nil : (kind < 2 ? c.hpp : c.hpl) + pairOff[slot]
                let hessianRowMajor = kind == 1 || kind == 3
                if fromNotFixed {
                    let hdiag = (from._marginalized ? c.hll : c.hpp) + from._hOffset
                    let bidx = from._colInHessian + (from._marginalized ? c.sizePoses : 0)
                    // AtO = A^T * omega (non-robust) / A^T * weightedOmega (robust)
                    eigenXtM(A, D, di, omegaEff, D, AtO, prod)
                    // from->b() += A^T * omega_r
                    eigenXtM(A, D, di, UnsafePointer(omega_r), 1, vec, prod)
                    for q in 0..<di { bv[bidx + q] += vec[q] }
                    // from->A() += AtO * A  /  A^T * weightedOmega * A
                    eigenLazyMul(AtO, di, D, A, di, tmp, prod)
                    for q in 0..<(di * di) { hdiag[q] += tmp[q] }
                    if toNotFixed, let target = target {
                        if hessianRowMajor { // we have to write to the block as transposed
                            if robust {
                                // _hessianTransposed += B^T * weightedOmega * A
                                eigenXtM(B, D, dj, omegaEff, D, BtO, prod)
                                eigenLazyMul(BtO, dj, D, A, di, tmp, prod)
                            } else {
                                // _hessianTransposed += B^T * AtO^T
                                eigenTreeMul(B, D, dj, AtO, di, tmp, prod)
                            }
                        } else {
                            // _hessian += AtO * B  /  A^T * weightedOmega * B
                            eigenLazyMul(AtO, di, D, B, dj, tmp, prod)
                        }
                        for q in 0..<(di * dj) { target[q] += tmp[q] }
                    }
                }
                if toNotFixed {
                    let hdiag = (to._marginalized ? c.hll : c.hpp) + to._hOffset
                    let bidx = to._colInHessian + (to._marginalized ? c.sizePoses : 0)
                    // to->b() += B^T * omega_r
                    eigenXtM(B, D, dj, UnsafePointer(omega_r), 1, vec, prod)
                    for q in 0..<dj { bv[bidx + q] += vec[q] }
                    // to->A() += B^T * omega * B  /  B^T * weightedOmega * B
                    eigenXtM(B, D, dj, omegaEff, D, BtO, prod)
                    eigenLazyMul(BtO, dj, D, B, dj, tmp, prod)
                    for q in 0..<(dj * dj) { hdiag[q] += tmp[q] }
                }
                return
            }

            // BaseMultiEdge::constructQuadraticForm / computeQuadraticForm(weightedOmega, omega_r), with
            // Eigen's evaluation order of the dynamic-size products (eigenDynProduct):
            // omega_r = - _information * _error: the fixed D x D GEMV (column-major kernel, alpha -1):
            // rows in packets a fused chain over k, the odd last row mul + add; then * rho[1] when robust.
            let omega_r = c.omegaR
            let packetRows = (D / 2) * 2
            for r in 0..<D {
                var s = 0.0
                if r < packetRows {
                    for q in 0..<D { s = s.addingProduct(omega[q * D + r], err[q]) }
                } else {
                    for q in 0..<D { s = s + omega[q * D + r] * err[q] }
                }
                omega_r[r] = -s
            }
            if robust { for q in 0..<D { omega_r[q] *= rho1 } }

            let AtO = c.AtO
            let slotBase = pairStart[k]
            var iOff = 0
            for i in 0..<nv {
                let from = e._vertices[i].unsafelyUnwrapped
                let di = from.dimension
                let Ai = UnsafePointer(jb + iOff)
                let iOffThis = iOff
                iOff += D * di
                if from._fixed { continue }
                let hdiag = (from._marginalized ? c.hll : c.hpp) + from._hOffset
                let bidx = from._colInHessian + (from._marginalized ? c.sizePoses : 0)
                // MatrixXd AtO = A.transpose() * omega   (A^T is row-major: L(r, k) = A[r * D + k])
                eigenDynProduct(di, D, D, Ai, D, 1, omegaEff, 1, D, .linearRedux, AtO, false)
                // fromMap.noalias() += AtO * A
                eigenDynProduct(di, di, D, UnsafePointer(AtO), 1, di, Ai, 1, D, .packetColumns, hdiag, true)
                // fromB.noalias() += A.transpose() * weightedError: a dot product (redux) for one row,
                // else the row-major GEMV (two fused lanes over the pairs of k, lane0 + lane1, odd tail mul + add)
                let fromB = bv + bidx
                if di == 1 {
                    fromB[0] += eigenDynReduxSumOfProducts(D, { Ai[$0] }, { omega_r[$0] })
                } else {
                    for r in 0..<di {
                        let row = Ai + r * D
                        var l0 = 0.0, l1 = 0.0
                        var q = 0
                        while q + 2 <= D {
                            l0 = l0.addingProduct(row[q], omega_r[q])
                            l1 = l1.addingProduct(row[q + 1], omega_r[q + 1])
                            q += 2
                        }
                        var s = l0 + l1
                        while q < D { s = s + row[q] * omega_r[q]; q += 1 }
                        fromB[r] += s
                    }
                }

                // off-diagonal blocks ij for all j > i
                var jOffLocal = iOffThis + D * di
                var j = i + 1
                while j < nv {
                    let to = e._vertices[j].unsafelyUnwrapped
                    let dj = to.dimension
                    let Bj = UnsafePointer(jb + jOffLocal)
                    jOffLocal += D * dj
                    if !to._fixed {
                        let slot = slotBase + i * nv - i * (i + 1) / 2 + (j - i - 1)
                        let kind = pairKind[slot]
                        if kind != 255 {
                            let target = (kind < 2 ? c.hpp : c.hpl) + pairOff[slot]
                            if kind == 1 || kind == 3 {
                                // we have to write to the block as transposed: += B.transpose() * AtO.transpose()
                                eigenDynProduct(dj, di, D, Bj, D, 1, UnsafePointer(AtO), di, 1, .sequentialRedux, target, true)
                            } else {
                                // += AtO * B
                                eigenDynProduct(di, dj, D, UnsafePointer(AtO), 1, di, Bj, 1, D, .packetColumns, target, true)
                            }
                        }
                    }
                    j += 1
                }
            }
        }

        /// BlockSolver::setLambda(lambda, backup): adds lambda to the diagonal of every Hpp and Hll block.
        @discardableResult
        func setLambda(_ lambda: Double, _ backup: Bool) -> Bool {
            let hp = Hpp.values.ptr
            let bk = diagBackup.ptr
            var bi = 0
            for i in 0..<numPoses {
                let dim = poseDim[i]
                let base = hp + poseDiagOff[i]
                for j in 0..<dim {
                    if backup { bk[bi + j] = base[j * dim + j] }
                    base[j * dim + j] += lambda
                }
                bi += dim
            }
            let hl = hllVals.ptr
            for i in 0..<numLandmarks {
                let dim = hllDim[i]
                let base = hl + hllOff[i]
                for j in 0..<dim {
                    if backup { bk[bi + j] = base[j * dim + j] }
                    base[j * dim + j] += lambda
                }
                bi += dim
            }
            return true
        }

        /// BlockSolver::restoreDiagonal
        func restoreDiagonal() {
            let hp = Hpp.values.ptr
            let bk = diagBackup.ptr
            var bi = 0
            for i in 0..<numPoses {
                let dim = poseDim[i]
                let base = hp + poseDiagOff[i]
                for j in 0..<dim { base[j * dim + j] = bk[bi + j] }
                bi += dim
            }
            let hl = hllVals.ptr
            for i in 0..<numLandmarks {
                let dim = hllDim[i]
                let base = hl + hllOff[i]
                for j in 0..<dim { base[j * dim + j] = bk[bi + j] }
                bi += dim
            }
        }

        /// max |hessian(j, j)| over the diagonal of all vertices' blocks (OptimizationAlgorithmLevenberg::computeLambdaInit).
        func maxAbsHessianDiagonal() -> Double {
            var maxDiagonal = 0.0
            let hp = Hpp.values.ptr
            for i in 0..<numPoses {
                let dim = poseDim[i]
                let base = hp + poseDiagOff[i]
                for j in 0..<dim { maxDiagonal = max(abs(base[j * dim + j]), maxDiagonal) }
            }
            let hl = hllVals.ptr
            for i in 0..<numLandmarks {
                let dim = hllDim[i]
                let base = hl + hllOff[i]
                for j in 0..<dim { maxDiagonal = max(abs(base[j * dim + j]), maxDiagonal) }
            }
            return maxDiagonal
        }
    }
    /// g2o::BlockSolverX (BlockSolverTraits<Eigen::Dynamic, Eigen::Dynamic>): dynamic blocks, the
    /// landmark inverse is MatrixXd::inverse() (PartialPivLU).
    final class BlockSolverX: BlockSolver {
        override init(_ linearSolver: LinearSolver) { super.init(linearSolver, fixedBlockSizes: false) }
    }
    typealias BlockSolver_6_3 = BlockSolver
    typealias BlockSolver_7_3 = BlockSolver

    // MARK: - Optimisation algorithms

    /// g2o::OptimizationAlgorithm::SolverResult
    enum SolverResult { case OK, Terminate, Fail }

    /// g2o::OptimizationAlgorithm (with OptimizationAlgorithmWithHessian: the solver is a BlockSolver)
    class OptimizationAlgorithm {
        let solver: BlockSolver
        /// g2o: _optimizer
        weak var optimizer: SparseOptimizer?
        init(_ solver: BlockSolver) { self.solver = solver }

        func setOptimizer(_ optimizer: SparseOptimizer?) {
            self.optimizer = optimizer
            solver.optimizer = optimizer
        }
        /// OptimizationAlgorithmWithHessian::init(online)
        func initialize(_ online: Bool) -> Bool {
            guard let optimizer = optimizer else { return false }
            return solver.initialize(optimizer, online)
        }
        /// solve(iteration, online) of the concrete algorithm.
        func solve(_ iteration: Int, _ online: Bool) -> SolverResult {
            fatalError("g2o.OptimizationAlgorithm.solve is abstract")
        }
    }

    /// g2o::OptimizationAlgorithmLevenberg (as modified in ORB-SLAM3: tau 1e-5, _nBad stop rule).
    final class OptimizationAlgorithmLevenberg: OptimizationAlgorithm {
        private(set) var _userLambdaInit: Double = 0
        private(set) var _maxTrialsAfterFailure: Int = 10
        private var _currentLambda: Double = -1
        private let _tau: Double = 1e-5
        private let _goodStepUpperScale: Double = 2.0 / 3.0
        private let _goodStepLowerScale: Double = 1.0 / 3.0
        private var _ni: Double = 2
        private var _levenbergIterations = 0
        private var _nBad = 0

        override init(_ solver: BlockSolver) { super.init(solver) }
        func setUserLambdaInit(_ lambda: Double) { _userLambdaInit = lambda }
        func setMaxTrialsAfterFailure(_ maxTrials: Int) { _maxTrialsAfterFailure = maxTrials }
        /// currentLambda()
        func currentLambda() -> Double { _currentLambda }
        /// levenbergIteration(): the number of trials of the last solve (qmax).
        func levenbergIteration() -> Int { _levenbergIterations }

        /// OptimizationAlgorithmLevenberg::solve
        override func solve(_ iteration: Int, _ online: Bool) -> SolverResult {
            guard let optimizer = optimizer else { return .Fail }

            if iteration == 0 && !online { // built up the CCS structure
                let ok = solver.buildStructure()
                if !ok { return .Fail }
            }

            optimizer.computeActiveErrors()

            var currentChi = optimizer.activeRobustChi2()
            var tempChi = currentChi
            let iniChi = currentChi

            solver.buildSystem()

            // core part of the Levenbarg algorithm
            if iteration == 0 {
                _currentLambda = computeLambdaInit()
                _ni = 2
                _nBad = 0
            }

            var rho = 0.0
            var qmax = 0
            _levenbergIterations = 0
            repeat {
                optimizer.push()
                // update the diagonal of the system matrix
                solver.setLambda(_currentLambda, true)
                let ok2 = solver.solve()
                optimizer.update(solver.x())

                // restore the diagonal
                solver.restoreDiagonal()

                optimizer.computeActiveErrors()
                tempChi = optimizer.activeRobustChi2()
                if !ok2 { tempChi = Double.greatestFiniteMagnitude }

                rho = currentChi - tempChi
                var scale = computeScale()
                scale += 1e-3 // make sure it's non-zero :)
                rho /= scale

                if rho > 0 && tempChi.isFinite { // last step was good
                    var alpha = 1.0 - pow(2 * rho - 1, 3)
                    // crop lambda between minimum and maximum factors
                    alpha = (_goodStepUpperScale < alpha) ? _goodStepUpperScale : alpha  // std::min(alpha, upper)
                    let scaleFactor = (_goodStepLowerScale < alpha) ? alpha : _goodStepLowerScale // std::max(lower, alpha)
                    _currentLambda *= scaleFactor
                    _ni = 2
                    currentChi = tempChi
                    optimizer.discardTop()
                } else {
                    _currentLambda *= _ni
                    _ni *= 2
                    optimizer.pop() // restore the last state before trying to optimize
                }
                qmax += 1
                _levenbergIterations = qmax
            } while rho < 0 && qmax < _maxTrialsAfterFailure && !optimizer.terminate()

            if qmax == _maxTrialsAfterFailure || rho == 0 {
                return .Terminate
            }

            // Stop criterium (Raul)
            if (iniChi - currentChi) * 1e3 < iniChi {
                _nBad += 1
            } else {
                _nBad = 0
            }

            if _nBad >= 3 {
                return .Terminate
            }

            return .OK
        }

        /// OptimizationAlgorithmLevenberg::computeLambdaInit
        func computeLambdaInit() -> Double {
            if _userLambdaInit > 0 { return _userLambdaInit }
            let maxDiagonal = solver.maxAbsHessianDiagonal()
            return _tau * maxDiagonal
        }

        /// OptimizationAlgorithmLevenberg::computeScale (reads x after oplus has modified it).
        /// scale += x_j * (lambda * x_j + b_j) as liborbslam3 has it compiled (clang -O3, arm64):
        /// the inner a*b + c is always fused; the loop runs vectorised over blocks of 8 elements
        /// (there x_j * t is a separate multiply, then added in index order) and the remaining
        /// n mod 8 elements are scale = fma(x_j, t, scale).
        func computeScale() -> Double {
            var scale = 0.0
            let x = solver.x()
            let b = solver.b()
            let lambda = _currentLambda
            let n = solver.vectorSize()
            let n8 = n & ~7
            var j = 0
            while j < n8 {
                let t = b[j].addingProduct(x[j], lambda)
                scale = scale + x[j] * t
                j += 1
            }
            while j < n {
                let t = b[j].addingProduct(lambda, x[j])
                scale = scale.addingProduct(x[j], t)
                j += 1
            }
            return scale
        }
    }

    /// g2o::OptimizationAlgorithmGaussNewton
    final class OptimizationAlgorithmGaussNewton: OptimizationAlgorithm {
        override init(_ solver: BlockSolver) { super.init(solver) }

        /// OptimizationAlgorithmGaussNewton::solve
        override func solve(_ iteration: Int, _ online: Bool) -> SolverResult {
            guard let optimizer = optimizer else { return .Fail }
            var ok = true

            // here so that correct component for max-mixtures can be computed before the build structure
            optimizer.computeActiveErrors()

            if iteration == 0 && !online { // built up the CCS structure
                ok = solver.buildStructure()
                if !ok { return .Fail }
            }

            solver.buildSystem()
            ok = solver.solve()
            optimizer.update(solver.x())
            return ok ? .OK : .Fail
        }
    }

    // MARK: - SparseOptimizer

    /// g2o::SparseOptimizer (with the parts of HyperGraph / OptimizableGraph it needs)
    final class SparseOptimizer {
        private var _vertexMap: [Int: Vertex] = [:]   // lookup only, never iterated
        private var _vertexList: [Vertex] = []          // insertion order
        private var _edgeList: [Edge] = []              // insertion order
        private var _nextEdgeId = 0
        private var _activeVertices: [Vertex] = []
        private var _activeEdges: [Edge] = []
        private var _ivMap: [Vertex] = []
        private var _stamp = 0
        private var _algorithm: OptimizationAlgorithm?
        private var _forceStopFlag: BoolRef?
        private var _verbose = false

        init() {}
        deinit { clear() }

        func setVerbose(_ verbose: Bool) { _verbose = verbose }
        /// setAlgorithm
        func setAlgorithm(_ algorithm: OptimizationAlgorithm) {
            if let old = _algorithm { old.setOptimizer(nil) } // reset the optimizer for the formerly used solver
            _algorithm = algorithm
            algorithm.setOptimizer(self)
        }
        /// setForceStopFlag(bool*): optimize stops between iterations once the flag is true.
        func setForceStopFlag(_ flag: BoolRef?) { _forceStopFlag = flag }
        /// terminate(): the force-stop flag's value.
        func terminate() -> Bool { _forceStopFlag?.value ?? false }

        // MARK: graph

        /// HyperGraph::addVertex / OptimizableGraph::addVertex: false if a vertex with this id exists.
        @discardableResult
        func addVertex(_ v: Vertex) -> Bool {
            if _vertexMap[v._id] != nil { return false }
            if v._inGraph { return false }
            v._inGraph = true
            _vertexMap[v._id] = v
            _vertexList.append(v)
            return true
        }

        /// HyperGraph::addEdge / OptimizableGraph::addEdge: false if a vertex is missing or the edge is
        /// already in the graph; assigns the internal id (order of addition).
        @discardableResult
        func addEdge(_ e: Edge) -> Bool {
            if e._inGraph { return false }
            for v in e._vertices where v == nil { return false }
            e._inGraph = true
            _edgeList.append(e)
            let nv = e._vertices.count
            for i in 0..<nv {
                let v = e._vertices[i]!
                // v->edges() is a set: an edge is entered once even if it uses the vertex twice
                var seen = false
                for j in 0..<i where e._vertices[j] === v { seen = true; break }
                if !seen { v._edges.append(e) }
            }
            e._internalId = _nextEdgeId
            _nextEdgeId += 1
            return true
        }

        /// HyperGraph::removeEdge (SparseOptimizer does not override it).
        @discardableResult
        func removeEdge(_ e: Edge) -> Bool {
            if !e._inGraph { return false }
            guard let idx = _edgeList.firstIndex(where: { $0 === e }) else { return false }
            _edgeList.remove(at: idx)
            for v in e._vertices {
                if let v = v, let k = v._edges.firstIndex(where: { $0 === e }) { v._edges.remove(at: k) }
            }
            e._inGraph = false
            if let k = _activeEdges.firstIndex(where: { $0 === e }) { _activeEdges.remove(at: k) }
            return true
        }

        /// SparseOptimizer::removeVertex: also removes its edges.
        @discardableResult
        func removeVertex(_ v: Vertex) -> Bool {
            if v._hessianIndex >= 0 {
                clearIndexMapping()
                _ivMap.removeAll()
            }
            if !v._inGraph || _vertexMap[v._id] !== v { return false }
            // remove all edges which are entering or leaving v
            let tmp = v._edges
            for e in tmp { _ = removeEdge(e) }
            _vertexMap[v._id] = nil
            if let k = _vertexList.firstIndex(where: { $0 === v }) { _vertexList.remove(at: k) }
            if let k = _activeVertices.firstIndex(where: { $0 === v }) { _activeVertices.remove(at: k) }
            v._inGraph = false
            return true
        }

        /// vertex(id): lookup only
        func vertex(_ id: Int) -> Vertex? { _vertexMap[id] }
        /// All vertices, by id (g2o: std::map<int, Vertex*>).
        func vertices() -> [Vertex] { _vertexList.sorted { $0._id < $1._id } }
        /// All edges in the order they were added (g2o: a std::set by address; only its size and
        /// membership are used by ORB-SLAM3).
        func edges() -> [Edge] { _edgeList }
        /// The active edges / vertices after initializeOptimization, sorted as g2o sorts them.
        func activeEdges() -> [Edge] { _activeEdges }
        func activeVertices() -> [Vertex] { _activeVertices }
        /// _ivMap: the vertices with a Hessian index, non-marginalized first.
        func indexMapping() -> [Vertex] { _ivMap }

        // MARK: initialisation

        /// SparseOptimizer::clearIndexMapping
        private func clearIndexMapping() {
            for v in _ivMap { v._hessianIndex = -1 }
            _ivMap.removeAll(keepingCapacity: true)
        }

        /// SparseOptimizer::buildIndexMapping
        private func buildIndexMapping() -> Bool {
            if _activeVertices.isEmpty {
                _ivMap.removeAll()
                return false
            }
            _ivMap.removeAll(keepingCapacity: true)
            _ivMap.reserveCapacity(_activeVertices.count)
            var i = 0
            for k in 0..<2 {
                for v in _activeVertices {
                    if !v._fixed {
                        if (v._marginalized ? 1 : 0) == k {
                            v._hessianIndex = i
                            _ivMap.append(v)
                            i += 1
                        }
                    } else {
                        v._hessianIndex = -1
                    }
                }
            }
            return true
        }

        /// initializeOptimization(level): active edges are those of this level whose vertices are not
        /// all fixed; active vertices are those with at least one active edge; index mapping with
        /// non-marginalized vertices first, both in id order. false if nothing to optimise.
        @discardableResult
        func initializeOptimization(_ level: Int = 0) -> Bool {
            if _edgeList.isEmpty { return false } // Attempt to initialize an empty graph
            clearIndexMapping()
            _activeVertices.removeAll(keepingCapacity: true)
            _activeEdges.removeAll(keepingCapacity: true)
            _stamp += 1
            for v in _vertexList {
                // count if there are edges in that level. If not remove from the pool
                var levelEdges = 0
                for e in v._edges {
                    if level < 0 || e._level == level {
                        var allVerticesOK = true
                        for w in e._vertices {
                            if w == nil || !w!._inGraph { allVerticesOK = false; break }
                        }
                        if allVerticesOK && !e.allVerticesFixed() {
                            if e._activeStamp != _stamp {
                                e._activeStamp = _stamp
                                _activeEdges.append(e)
                            }
                            levelEdges += 1
                        }
                    }
                }
                if levelEdges > 0 { _activeVertices.append(v) }
            }
            // sortVectorContainers: deterministic ordering based on IDs
            _activeVertices.sort { $0._id < $1._id }
            _activeEdges.sort { $0._internalId < $1._internalId }
            return buildIndexMapping()
        }

        // MARK: optimisation

        /// optimize(iterations): number of iterations done (0 if the algorithm failed, -1 if not initialised).
        @discardableResult
        func optimize(_ iterations: Int, _ online: Bool = false) -> Int {
            if _ivMap.count == 0 { return -1 } // 0 vertices to optimize, maybe forgot to call initializeOptimization()
            guard let algorithm = _algorithm else { return -1 }

            var cjIterations = 0
            var ok = algorithm.initialize(online)
            if !ok { return -1 } // Error while initializing

            var result = SolverResult.OK
            var i = 0
            while i < iterations && !terminate() && ok {
                result = algorithm.solve(i, online)
                ok = (result == .OK)
                cjIterations += 1
                i += 1
            }
            if result == .Fail { return 0 }
            return cjIterations
        }

        /// SparseOptimizer::update: oplus on every vertex of the index mapping, walking through x.
        func update(_ update: UnsafeMutablePointer<Double>) {
            var p = update
            for v in _ivMap {
                v.oplus(p)
                p += v.dimension
            }
        }

        func push() { for v in _activeVertices { v.push() } }
        func pop() { for v in _activeVertices { v.pop() } }
        func discardTop() { for v in _activeVertices { v.discardTop() } }

        /// SparseOptimizer::computeActiveErrors
        func computeActiveErrors() {
            for e in _activeEdges { e.computeError() }
        }

        /// SparseOptimizer::activeChi2
        func activeChi2() -> Double {
            var chi = 0.0
            for e in _activeEdges { chi += e.chi2() }
            return chi
        }

        /// SparseOptimizer::activeRobustChi2
        func activeRobustChi2() -> Double {
            var chi = 0.0
            for e in _activeEdges {
                if let rk = e._robustKernel {
                    chi += rk.robustify(e.chi2())[0]
                } else {
                    chi += e.chi2()
                }
            }
            return chi
        }

        /// clear(): removes all vertices and edges (also breaks the vertex <-> edge reference cycles).
        func clear() {
            _ivMap.removeAll()
            _activeVertices.removeAll()
            _activeEdges.removeAll()
            for v in _vertexList { v._edges.removeAll(); v._inGraph = false; v._hessianIndex = -1 }
            for e in _edgeList { e._inGraph = false }
            _vertexList.removeAll()
            _edgeList.removeAll()
            _vertexMap.removeAll()
        }
    }
}
