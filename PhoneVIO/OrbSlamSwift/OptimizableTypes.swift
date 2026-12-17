//
//  OptimizableTypes.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's own g2o types (src/OptimizableTypes.cpp, include/OptimizableTypes.h,
//  commit 4452a3c): EdgeSE3ProjectXYZOnlyPose, EdgeSE3ProjectXYZ (analytic Jacobians through the
//  camera's projectJac), VertexSim3Expmap (ORB_SLAM3 namespace, with the two cameras of Sim3
//  optimisation), EdgeSim3ProjectXYZ and EdgeInverseSim3ProjectXYZ (numeric Jacobians: the
//  linearizeOplus of g2o.Edge, which the C++ leaves commented out).
//  Changes: derived from this port's g2o.BaseVertex / g2o.Edge; _measurement is a stored property.
//  ORB_SLAM3::VertexSim3Expmap is the top-level VertexSim3Expmap, g2o::VertexSim3Expmap is
//  g2o.VertexSim3Expmap (G2oStandardTypes.swift). The ...ToBody edges (second camera of a
//  two-camera rig, E5) are at the end; read / write are out of scope. The 2x3 * 3x3 and 2x3 * 3x6 products of the Jacobians
//  are written as Eigen 3.4 evaluates them on arm64 (one 2-double packet per column, a multiply and
//  two fused multiply-adds: g2oMul23 / g2oStoreMul23SE3 of G2oTypes.swift). In
//  EdgeSE3ProjectXYZ::linearizeOplus the C++ keeps `auto projectJac = -pCamera->projectJac(...)`,
//  an Eigen expression that refers to a temporary; the Swift code uses the negated matrix.
//  VertexSim3Expmap::oplusImpl writes update[6] = 0 into the solver's vector when _fix_scale is set.
//  Verified against the C++ (scripts/oss_check/g2o-types): oplus, errors, chi2, isDepthPositive,
//  the analytic and the numeric Jacobians (fixed vertices, _fix_scale) bit-exact. The ...ToBody edges:
//  bit-exact on random / border cases (scripts/stereo_edges_check) and on the right-camera
//  observations of real TUM-VI frames (scripts/oss_check/g2o-types, oracle_ext.cpp).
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

/// EdgeSE3ProjectXYZOnlyPose: BaseUnaryEdge<2, Vector2d, g2o::VertexSE3Expmap>
final class EdgeSE3ProjectXYZOnlyPose: g2o.Edge {
    var _measurement = Vector2d(repeating: 0)
    var Xw = Vector3d(repeating: 0)
    var pCamera: GeometricCamera?
    init() { super.init(dimension: 2, vertexCount: 1) }
    func setMeasurement(_ m: Vector2d) { _measurement = m }
    func measurement() -> Vector2d { _measurement }
    /// EdgeSE3ProjectXYZOnlyPose::computeError: _error = obs - pCamera->project(v1->estimate().map(Xw))
    override func computeError() {
        let v1 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSE3Expmap.self)
        let obs = _measurement
        let p = pCamera!.project(v1._estimate.map(Xw))
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
    }
    /// EdgeSE3ProjectXYZOnlyPose::isDepthPositive: (v1->estimate().map(Xw))(2) > 0.0
    func isDepthPositive() -> Bool {
        let v1 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSE3Expmap.self)
        return v1._estimate.map(Xw)[2] > 0.0
    }
    /// EdgeSE3ProjectXYZOnlyPose::linearizeOplus
    override func linearizeOplus() {
        let vi = unsafeDowncast(_vertices[0]!, to: g2o.VertexSE3Expmap.self)
        let xyz_trans = vi._estimate.map(Xw)

        let x = xyz_trans[0]
        let y = xyz_trans[1]
        let z = xyz_trans[2]

        // _jacobianOplusXi = -pCamera->projectJac(xyz_trans) * SE3deriv;
        g2oStoreMul23SE3(g2oNeg23(pCamera!.projectJac(xyz_trans)), x, y, z, &_jacobianOplus[0])
    }
}

/// EdgeSE3ProjectXYZ: BaseBinaryEdge<2, Vector2d, g2o::VertexSBAPointXYZ, g2o::VertexSE3Expmap>
final class EdgeSE3ProjectXYZ: g2o.Edge {
    var _measurement = Vector2d(repeating: 0)
    var pCamera: GeometricCamera?
    init() { super.init(dimension: 2, vertexCount: 2) }
    func setMeasurement(_ m: Vector2d) { _measurement = m }
    func measurement() -> Vector2d { _measurement }
    /// EdgeSE3ProjectXYZ::computeError: _error = obs - pCamera->project(v1->estimate().map(v2->estimate()))
    override func computeError() {
        let v1 = unsafeDowncast(_vertices[1]!, to: g2o.VertexSE3Expmap.self)
        let v2 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let obs = _measurement
        let p = pCamera!.project(v1._estimate.map(v2._estimate))
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
    }
    /// EdgeSE3ProjectXYZ::isDepthPositive
    func isDepthPositive() -> Bool {
        let v1 = unsafeDowncast(_vertices[1]!, to: g2o.VertexSE3Expmap.self)
        let v2 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        return v1._estimate.map(v2._estimate)[2] > 0.0
    }
    /// EdgeSE3ProjectXYZ::linearizeOplus
    override func linearizeOplus() {
        let vj = unsafeDowncast(_vertices[1]!, to: g2o.VertexSE3Expmap.self)
        let T = vj._estimate
        let vi = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let xyz = vi._estimate
        let xyz_trans = T.map(xyz)

        let x = xyz_trans[0]
        let y = xyz_trans[1]
        let z = xyz_trans[2]

        let projectJac = g2oNeg23(pCamera!.projectJac(xyz_trans))

        // _jacobianOplusXi = projectJac * T.rotation().toRotationMatrix();
        g2oStoreMul23(projectJac, T.rotation().toRotationMatrix(), &_jacobianOplus[0])

        // _jacobianOplusXj = projectJac * SE3deriv;
        g2oStoreMul23SE3(projectJac, x, y, z, &_jacobianOplus[1])
    }
}

/// ORB_SLAM3::VertexSim3Expmap: BaseVertex<7, g2o::Sim3>
final class VertexSim3Expmap: g2o.BaseVertex<g2o.Sim3> {
    var pCamera1: GeometricCamera?
    var pCamera2: GeometricCamera?
    var _fix_scale: Bool = false
    /// VertexSim3Expmap::VertexSim3Expmap(): _marginalized = false; _fix_scale = false
    init() { super.init(dimension: 7, estimate: g2o.Sim3()) }
    override func setToOriginImpl() { _estimate = g2o.Sim3() }
    /// oplusImpl: if _fix_scale, update[6] = 0 (written into the solver's vector); setEstimate(Sim3(update) * estimate())
    override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
        if _fix_scale {
            update[6] = 0
        }
        let s = g2o.Sim3([update[0], update[1], update[2], update[3], update[4], update[5], update[6]])
        setEstimate(s * estimate())
    }
}

/// EdgeSim3ProjectXYZ: BaseBinaryEdge<2, Vector2d, g2o::VertexSBAPointXYZ, VertexSim3Expmap>; numeric Jacobian.
final class EdgeSim3ProjectXYZ: g2o.Edge {
    var _measurement = Vector2d(repeating: 0)
    init() { super.init(dimension: 2, vertexCount: 2) }
    func setMeasurement(_ m: Vector2d) { _measurement = m }
    func measurement() -> Vector2d { _measurement }
    /// EdgeSim3ProjectXYZ::computeError: _error = obs - v1->pCamera1->project(v1->estimate().map(v2->estimate()))
    override func computeError() {
        let v1 = unsafeDowncast(_vertices[1]!, to: VertexSim3Expmap.self)
        let v2 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let obs = _measurement
        let p = v1.pCamera1!.project(v1._estimate.map(v2._estimate))
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
    }
}

/// EdgeInverseSim3ProjectXYZ: BaseBinaryEdge<2, Vector2d, g2o::VertexSBAPointXYZ, VertexSim3Expmap>; numeric Jacobian.
final class EdgeInverseSim3ProjectXYZ: g2o.Edge {
    var _measurement = Vector2d(repeating: 0)
    init() { super.init(dimension: 2, vertexCount: 2) }
    func setMeasurement(_ m: Vector2d) { _measurement = m }
    func measurement() -> Vector2d { _measurement }
    /// EdgeInverseSim3ProjectXYZ::computeError: _error = obs - v1->pCamera2->project(v1->estimate().inverse().map(v2->estimate()))
    override func computeError() {
        let v1 = unsafeDowncast(_vertices[1]!, to: VertexSim3Expmap.self)
        let v2 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let obs = _measurement
        let p = v1.pCamera2!.project(v1._estimate.inverse().map(v2._estimate))
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
    }
}

// MARK: - OptimizableTypes.cpp: the ...ToBody edges (right camera of a rig)

/// EdgeSE3ProjectXYZOnlyPoseToBody: BaseUnaryEdge<2, Vector2d, g2o::VertexSE3Expmap>
final class EdgeSE3ProjectXYZOnlyPoseToBody: g2o.Edge {
    var _measurement = Vector2d(repeating: 0)
    var Xw = Vector3d(repeating: 0)
    var pCamera: GeometricCamera?
    var mTrl = g2o.SE3Quat()
    init() { super.init(dimension: 2, vertexCount: 1) }
    func setMeasurement(_ m: Vector2d) { _measurement = m }
    func measurement() -> Vector2d { _measurement }

    /// computeError: _error = obs - pCamera->project((mTrl * v1->estimate()).map(Xw))
    override func computeError() {
        let v1 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSE3Expmap.self)
        let obs = _measurement
        let p = pCamera!.project((mTrl * v1._estimate).map(Xw))
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
    }

    /// isDepthPositive: ((mTrl * v1->estimate()).map(Xw))(2) > 0.0
    func isDepthPositive() -> Bool {
        let v1 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSE3Expmap.self)
        return (mTrl * v1._estimate).map(Xw)[2] > 0.0
    }

    /// EdgeSE3ProjectXYZOnlyPoseToBody::linearizeOplus
    override func linearizeOplus() {
        let vi = unsafeDowncast(_vertices[0]!, to: g2o.VertexSE3Expmap.self)
        let T_lw = vi._estimate
        let X_l = T_lw.map(Xw)
        let X_r = mTrl.map(T_lw.map(Xw))

        let x_w = X_l[0]
        let y_w = X_l[1]
        let z_w = X_l[2]

        // _jacobianOplusXi = -pCamera->projectJac(X_r) * mTrl.rotation().toRotationMatrix() * SE3deriv;
        let A = g2oMul23(g2oNeg23(pCamera!.projectJac(X_r)), mTrl.rotation().toRotationMatrix())
        g2oStoreMul23SE3(A, x_w, y_w, z_w, &_jacobianOplus[0])
    }
}

/// EdgeSE3ProjectXYZToBody: BaseBinaryEdge<2, Vector2d, g2o::VertexSBAPointXYZ, g2o::VertexSE3Expmap>
final class EdgeSE3ProjectXYZToBody: g2o.Edge {
    var _measurement = Vector2d(repeating: 0)
    var pCamera: GeometricCamera?
    var mTrl = g2o.SE3Quat()
    init() { super.init(dimension: 2, vertexCount: 2) }
    func setMeasurement(_ m: Vector2d) { _measurement = m }
    func measurement() -> Vector2d { _measurement }

    /// computeError: _error = obs - pCamera->project((mTrl * v1->estimate()).map(v2->estimate()))
    override func computeError() {
        let v1 = unsafeDowncast(_vertices[1]!, to: g2o.VertexSE3Expmap.self)
        let v2 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let obs = _measurement
        let p = pCamera!.project((mTrl * v1._estimate).map(v2._estimate))
        _error[0] = obs.x - p.x
        _error[1] = obs.y - p.y
    }

    /// isDepthPositive: ((mTrl * v1->estimate()).map(v2->estimate()))(2) > 0.0
    func isDepthPositive() -> Bool {
        let v1 = unsafeDowncast(_vertices[1]!, to: g2o.VertexSE3Expmap.self)
        let v2 = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        return (mTrl * v1._estimate).map(v2._estimate)[2] > 0.0
    }

    /// EdgeSE3ProjectXYZToBody::linearizeOplus
    override func linearizeOplus() {
        let vj = unsafeDowncast(_vertices[1]!, to: g2o.VertexSE3Expmap.self)
        let T_lw = vj._estimate
        let T_rw = mTrl * T_lw
        let vi = unsafeDowncast(_vertices[0]!, to: g2o.VertexSBAPointXYZ.self)
        let X_w = vi._estimate
        let X_l = T_lw.map(X_w)
        let X_r = mTrl.map(T_lw.map(X_w))

        // _jacobianOplusXi = -pCamera->projectJac(X_r) * T_rw.rotation().toRotationMatrix();
        let negJ = g2oNeg23(pCamera!.projectJac(X_r))
        g2oStoreMul23(negJ, T_rw.rotation().toRotationMatrix(), &_jacobianOplus[0])

        let x = X_l[0]
        let y = X_l[1]
        let z = X_l[2]

        // _jacobianOplusXj = -pCamera->projectJac(X_r) * mTrl.rotation().toRotationMatrix() * SE3deriv;
        let A = g2oMul23(negJ, mTrl.rotation().toRotationMatrix())
        g2oStoreMul23SE3(A, x, y, z, &_jacobianOplus[1])
    }
}
