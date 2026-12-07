//
//  G2oCore.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The graph elements of the small least-squares optimiser that replaces g2o in this port, with
//  the behaviour of g2o as ORB-SLAM3 (commit 4452a3c) ships it (Thirdparty/g2o/g2o/core):
//  OptimizableGraph::Vertex / BaseVertex (id, fixed, marginalized, oplus, push/pop of the estimate),
//  OptimizableGraph::Edge / BaseUnaryEdge / BaseBinaryEdge / BaseMultiEdge (vertices, error,
//  information, level, robust kernel, chi2, the numeric Jacobian of linearizeOplus with
//  delta = 1e-9 and central differences, constructQuadraticForm with the robust weight rho[1]),
//  RobustKernelHuber (robust_kernel_impl.cpp).
//  Changes: a much smaller design than g2o's (no factories, no hyper-graph actions, no caches or
//  parameters); one Edge class for unary / binary / multi edges (the vertex count is given at
//  construction). Errors and Jacobians are stored in arrays allocated once per edge and
//  overwritten in place. oplus receives a mutable pointer into the solver's update vector because
//  g2o's VertexSim3Expmap writes into it (update[6] = 0 with a fixed scale), which g2o's
//  computeScale then sees.
//  Rounding as in the compiled library (clang -O3, fp-contract on, Eigen 3.4 NEON): chi2() is
//  e^T (Omega e) in Eigen's order (eigenChi2: fused row accumulation, Eigen's reduction trees for
//  the dot product and an odd last row), bit-exact for D = 1, 2, 3, 4, 6, 7, 9, 15 against
//  BaseUnaryEdge::chi2. RobustKernelHuber keeps g2o's `float dsqr` (setDelta rounds delta^2 to
//  float, robustify compares e with that float) and computes rho[0] = 2 sqrt(e) delta - dsqr
//  with one fused multiply-subtract, as compiled.
//  Verified against the C++ (scripts/oss_check/solver): chi2 bit-exact, solver runs within 1e-12.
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

extension g2o {

    // MARK: - Vertex

    /// g2o::OptimizableGraph::Vertex (+ the parts of HyperGraph::Vertex the port needs).
    class Vertex {
        /// Dimension of the update (the D of BaseVertex<D, T>).
        let dimension: Int
        var _id: Int = -1
        var _fixed: Bool = false
        var _marginalized: Bool = false
        /// Position in the solver's index mapping (-1: fixed or not active). Set by the optimiser.
        var _hessianIndex: Int = -1
        /// Scalar column of the vertex in the Hessian (HyperGraph colInHessian), set by BlockSolver.buildStructure.
        var _colInHessian: Int = 0
        /// Offset of the vertex's diagonal Hessian block in the solver's block storage (g2o: mapHessianMemory).
        var _hOffset: Int = 0
        /// true while the vertex belongs to a SparseOptimizer (g2o: _graph != 0).
        var _inGraph: Bool = false
        /// Edges attached to this vertex, in the order they were added (HyperGraph::Vertex::edges()).
        var _edges: [Edge] = []

        init(dimension: Int) { self.dimension = dimension }

        func id() -> Int { _id }
        func setId(_ id: Int) { _id = id }
        func fixed() -> Bool { _fixed }
        func setFixed(_ fixed: Bool) { _fixed = fixed }
        func marginalized() -> Bool { _marginalized }
        func setMarginalized(_ marginalized: Bool) { _marginalized = marginalized }
        func edges() -> [Edge] { _edges }

        /// oplusImpl of the concrete vertex type (abstract here).
        func oplusImpl(_ update: UnsafeMutablePointer<Double>) { fatalError("g2o.Vertex.oplusImpl is abstract") }
        /// OptimizableGraph::Vertex::oplus: oplusImpl, then updateCache.
        func oplus(_ update: UnsafeMutablePointer<Double>) {
            oplusImpl(update)
            updateCache()
        }
        /// updateCache (nothing to do without g2o caches).
        func updateCache() {}
        /// setToOriginImpl of the concrete vertex type.
        func setToOriginImpl() {}
        /// push(): saves the estimate on a stack (BaseVertex::push).
        func push() { fatalError("g2o.Vertex.push is abstract") }
        /// pop(): restores the last saved estimate (BaseVertex::pop).
        func pop() { fatalError("g2o.Vertex.pop is abstract") }
        /// discardTop(): drops the last saved estimate (BaseVertex::discardTop).
        func discardTop() { fatalError("g2o.Vertex.discardTop is abstract") }
        /// stackSize()
        func stackSize() -> Int { fatalError("g2o.Vertex.stackSize is abstract") }
    }

    /// g2o::BaseVertex<D, EstimateType>
    class BaseVertex<EstimateType>: Vertex {
        var _estimate: EstimateType
        var _backup: [EstimateType] = []

        init(dimension: Int, estimate: EstimateType) {
            _estimate = estimate
            super.init(dimension: dimension)
        }

        func estimate() -> EstimateType { _estimate }
        /// setEstimate(e): sets the estimate and calls updateCache.
        func setEstimate(_ e: EstimateType) {
            _estimate = e
            updateCache()
        }

        override func push() { _backup.append(_estimate) }
        override func pop() {
            precondition(!_backup.isEmpty, "g2o.BaseVertex.pop: empty stack")
            _estimate = _backup.removeLast()
            updateCache()
        }
        override func discardTop() {
            precondition(!_backup.isEmpty, "g2o.BaseVertex.discardTop: empty stack")
            _backup.removeLast()
        }
        override func stackSize() -> Int { _backup.count }
    }

    // MARK: - Robust kernel

    /// g2o::RobustKernelHuber (robust_kernel_impl.h/.cpp of ORB-SLAM3's g2o). In this copy the
    /// squared threshold `dsqr` is a float member: setDelta stores (float)(delta * delta), and
    /// robustify compares e with that float widened to double. rho[0] = 2 sqrt(e) delta - dsqr is
    /// one fused multiply-subtract in the library (clang -O3, fp-contract on).
    final class RobustKernelHuber {
        /// RobustKernel::_delta
        private(set) var _delta: Double = 1
        /// RobustKernelHuber::dsqr (float; uninitialised in the C++ until setDelta / setDeltaSqr)
        private(set) var dsqr: Float = 1

        init() {}
        /// RobustKernelHuber::setDelta: dsqr = delta * delta (rounded to float); _delta = delta.
        func setDelta(_ delta: Double) {
            dsqr = Float(delta * delta)
            _delta = delta
        }
        /// RobustKernel::delta()
        func delta() -> Double { _delta }
        /// RobustKernelHuber::setDeltaSqr(delta, deltaSqr): dsqr = (float)deltaSqr; _delta = delta.
        func setDeltaSqr(_ delta: Double, _ deltaSqr: Double) {
            dsqr = Float(deltaSqr)
            _delta = delta
        }
        /// RobustKernelHuber::robustify(e, rho): rho = (rho(e), rho'(e), rho''(e)).
        func robustify(_ e: Double) -> Vector3d {
            let ds = Double(dsqr)
            if e <= ds { // inlier
                return Vector3d(e, 1.0, 0.0)
            } else { // outlier
                let sqrte = e.squareRoot()                       // absolut value of the error
                let r0 = (-ds).addingProduct(2 * sqrte, _delta)  // rho(e)   = 2 * delta * e^(1/2) - delta^2 (fused)
                let r1 = _delta / sqrte                          // rho'(e)  = delta / sqrt(e)
                let r2 = -0.5 * r1 / e                           // rho''(e) = -1 / (2*e^(3/2)) = -1/2 * (delta/e) / e
                return Vector3d(r0, r1, r2)
            }
        }
    }

    // MARK: - Edge

    /// g2o::OptimizableGraph::Edge with BaseUnaryEdge / BaseBinaryEdge / BaseMultiEdge behaviour.
    class Edge {
        /// D: dimension of the error.
        let _dimension: Int
        var _id: Int = -1
        /// Order of addition to the optimiser (EdgeIDCompare sorts active edges by it).
        var _internalId: Int = -1
        var _vertices: [Vertex?]
        /// _error (D values), overwritten in place by computeError.
        var _error: [Double]
        /// _information (D x D).
        var _information: MatrixXd
        var _level: Int = 0
        var _robustKernel: RobustKernelHuber?
        /// _jacobianOplus[i]: D x dimension of vertex i, allocated by setVertex.
        var _jacobianOplus: [MatrixXd]
        /// true while the edge belongs to a SparseOptimizer.
        var _inGraph: Bool = false
        /// Marks the edge as already collected in initializeOptimization (replaces g2o's temporary std::set).
        var _activeStamp: Int = 0
        /// Scratch of the numeric Jacobian (allocated on first use): errorBak, errorBeforeNumeric, step.
        var _numericScratch: [Double] = []

        init(dimension: Int, vertexCount: Int) {
            _dimension = dimension
            _vertices = [Vertex?](repeating: nil, count: vertexCount)
            _error = [Double](repeating: 0, count: dimension)
            _information = MatrixXd.identity(dimension)
            _jacobianOplus = [MatrixXd](repeating: MatrixXd(dimension, 0), count: vertexCount)
        }

        func dimension() -> Int { _dimension }
        func id() -> Int { _id }
        func setId(_ id: Int) { _id = id }

        /// setVertex(i, v); allocates the Jacobian block D x v.dimension.
        func setVertex(_ i: Int, _ v: Vertex) {
            _vertices[i] = v
            if _jacobianOplus[i].cols != v.dimension || _jacobianOplus[i].rows != _dimension {
                _jacobianOplus[i] = MatrixXd(_dimension, v.dimension)
            }
        }
        func vertex(_ i: Int) -> Vertex { _vertices[i]! }
        func vertices() -> [Vertex?] { _vertices }

        func setInformation(_ m: MatrixXd) {
            precondition(m.rows == _dimension && m.cols == _dimension, "g2o.Edge.setInformation: wrong size")
            _information = m
        }
        func setInformation(_ m: Matrix2d) { setInformation(MatrixXd(rows: 2, cols: 2, rowMajor: [m[0][0], m[1][0], m[0][1], m[1][1]])) }
        func setInformation(_ m: Matrix3d) { setInformation(MatrixXd(m)) }
        func information() -> MatrixXd { _information }

        func setLevel(_ l: Int) { _level = l }
        func level() -> Int { _level }
        func setRobustKernel(_ k: RobustKernelHuber?) { _robustKernel = k }
        func robustKernel() -> RobustKernelHuber? { _robustKernel }

        /// The error of the concrete edge type (abstract here).
        func computeError() { fatalError("g2o.Edge.computeError is abstract") }
        /// linearizeOplus: the numeric Jacobian of BaseUnaryEdge / BaseBinaryEdge / BaseMultiEdge
        /// (central differences, delta 1e-9, fixed vertices skipped). Edge types with an analytic
        /// Jacobian override it.
        func linearizeOplus() {
            let nv = _vertices.count
            // BaseUnaryEdge / BaseBinaryEdge: return if all vertices are fixed.
            var anyFree = false
            var maxVertexDim = 0
            for i in 0..<nv {
                let v = _vertices[i]!
                if !v._fixed { anyFree = true }
                if v.dimension > maxVertexDim { maxVertexDim = v.dimension }
            }
            if !anyFree { return }

            let D = _dimension
            let delta = 1e-9
            let scalar = 1.0 / (2 * delta)
            if _numericScratch.count < 2 * D + maxVertexDim {
                _numericScratch = [Double](repeating: 0, count: 2 * D + maxVertexDim)
            }
            // errorBeforeNumeric = _error (scratch [D, 2D)), errorBak (scratch [0, D)), add_vi (scratch [2D, ...))
            for r in 0..<D { _numericScratch[D + r] = _error[r] }

            for i in 0..<nv {
                let vi = _vertices[i]!
                if vi._fixed { continue }
                let vi_dim = vi.dimension
                for d in 0..<vi_dim { _numericScratch[2 * D + d] = 0.0 }
                // add small step along the unit vector in each dimension
                for d in 0..<vi_dim {
                    vi.push()
                    _numericScratch[2 * D + d] = delta
                    _numericScratch.withUnsafeMutableBufferPointer { sp in
                        vi.oplus(sp.baseAddress! + 2 * D)
                    }
                    computeError()
                    for r in 0..<D { _numericScratch[r] = _error[r] }
                    vi.pop()
                    vi.push()
                    _numericScratch[2 * D + d] = -delta
                    _numericScratch.withUnsafeMutableBufferPointer { sp in
                        vi.oplus(sp.baseAddress! + 2 * D)
                    }
                    computeError()
                    for r in 0..<D { _numericScratch[r] -= _error[r] }
                    vi.pop()
                    _numericScratch[2 * D + d] = 0.0

                    // _jacobianOplus[i].col(d) = scalar * errorBak
                    for r in 0..<D { _jacobianOplus[i].data[d * D + r] = scalar * _numericScratch[r] }
                } // end dimension
            }
            for r in 0..<D { _error[r] = _numericScratch[D + r] }
        }
        /// BaseEdge<D, E>::chi2() = _error.dot(information() * _error), computed from the cached
        /// error, with Eigen 3.4's evaluation order for the fixed-size types (arm64, Packet2d):
        ///  - w = information * error: D = 1 is the scalar product. For 2 <= D < 8 Eigen uses the
        ///    lazy coefficient-based product: rows in pairs (packets) are fused multiply-add chains
        ///    over the columns, w_i = fma(o_i,D-1, e_D-1, ... fma(o_i1, e_1, o_i0 * e_0)); the last row
        ///    of an odd D is the unvectorised reduction of o_ik * e_k (recursive halves). For D >= 8
        ///    it is the GEMV kernel: the same fused chains for the paired rows, the last row of an
        ///    odd D summed left to right.
        ///  - the dot product: products in pairs (packets), the packets summed as a recursive halving
        ///    tree, then lane 0 + lane 1, then + e_D-1 * w_D-1 for an odd D.
        /// Bit-exact with the C++ for D = 1, 2, 3, 4, 6, 7, 9, 15 (scripts/oss_check/solver micro check).
        func chi2() -> Double {
            let D = _dimension
            return _information.data.withUnsafeBufferPointer { om in
                _error.withUnsafeBufferPointer { e in
                    g2o.eigenChi2(D, e.baseAddress!, om.baseAddress!)
                }
            }
        }
        func error() -> [Double] { _error }
        func allVerticesFixed() -> Bool {
            for v in _vertices where !(v?.fixed() ?? true) { return false }
            return true
        }

        /// Error helpers for computeError of the concrete types.
        func setError(_ e: Vector2d) { _error[0] = e.x; _error[1] = e.y }
        func setError(_ e: Vector3d) { _error[0] = e.x; _error[1] = e.y; _error[2] = e.z }
        /// _jacobianOplusXi / _jacobianOplusXj of the binary and unary edges.
        var _jacobianOplusXi: MatrixXd {
            get { _jacobianOplus[0] }
            _modify { yield &_jacobianOplus[0] }
        }
        var _jacobianOplusXj: MatrixXd {
            get { _jacobianOplus[1] }
            _modify { yield &_jacobianOplus[1] }
        }
    }
}

extension g2o {
    /// Sum of t[start ..< start + length] as Eigen's redux_novec_unroller: recursive halves.
    @inline(__always)
    static func eigenNovecTree(_ t: UnsafePointer<Double>, _ start: Int, _ length: Int) -> Double {
        if length == 1 { return t[start] }
        let half = length / 2
        return eigenNovecTree(t, start, half) + eigenNovecTree(t, start + half, length - half)
    }

    /// Lane `lane` of Eigen's redux_vec_unroller over the packets [start, start + length) of the
    /// products p (packet k holds p[2k], p[2k + 1]): recursive halves, lane-wise sums.
    @inline(__always)
    static func eigenVecTree(_ p: UnsafePointer<Double>, _ start: Int, _ length: Int, _ lane: Int) -> Double {
        if length == 1 { return p[2 * start + lane] }
        let half = length / 2
        return eigenVecTree(p, start, half, lane) + eigenVecTree(p, start + half, length - half, lane)
    }

    /// BaseEdge<D, E>::chi2() = e.dot(Omega * e) with Eigen's evaluation order (see Edge.chi2).
    /// Omega is D x D column-major.
    static func eigenChi2(_ D: Int, _ e: UnsafePointer<Double>, _ om: UnsafePointer<Double>) -> Double {
        if D == 1 { return e[0] * (om[0] * e[0]) }
        return withUnsafeTemporaryAllocation(of: Double.self, capacity: 2 * D) { buf -> Double in
            let w = buf.baseAddress!
            let p = w + D
            // w = Omega * e
            let paired = D - D % 2
            for i in 0..<paired {
                var acc = om[i] * e[0]
                for k in 1..<D { acc = acc.addingProduct(om[k * D + i], e[k]) }
                w[i] = acc
            }
            if D % 2 == 1 {
                let i = D - 1
                for k in 0..<D { p[k] = om[k * D + i] * e[k] }
                if D < 8 {
                    w[i] = eigenNovecTree(UnsafePointer(p), 0, D)
                } else {
                    var acc = p[0]
                    for k in 1..<D { acc = acc + p[k] }
                    w[i] = acc
                }
            }
            // e.dot(w)
            for k in 0..<D { p[k] = e[k] * w[k] }
            let L = D / 2
            let lane0 = eigenVecTree(UnsafePointer(p), 0, L, 0)
            let lane1 = eigenVecTree(UnsafePointer(p), 0, L, 1)
            var res = lane0 + lane1
            if D % 2 == 1 { res = res + p[D - 1] }
            return res
        }
    }
}

