//
//  G2oStandardTypes.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The g2o vertex and edge types from ORB-SLAM3's copy of g2o (commit 4452a3c) that its
//  monocular code paths use: g2o::VertexSE3Expmap (types_six_dof_expmap: oplus = exp(update) *
//  estimate), g2o::VertexSBAPointXYZ (types_sba: oplus = estimate + update),
//  g2o::VertexSim3Expmap and g2o::EdgeSim3 (types_seven_dof_expmap: the essential-graph /
//  loop-closing pose graph, error = log(measurement * v1 * v2^-1), numeric Jacobian).
//  Changes: derived from this port's g2o.BaseVertex / g2o.Edge. VertexSim3Expmap::oplusImpl writes
//  update[6] = 0 into the solver's vector when _fix_scale is set (computeScale sees it). The stereo edges
//  g2o::EdgeStereoSE3ProjectXYZ and ...OnlyPose (E1, E2; their cam_project rounds bf to float in
//  the first, uses the double in the second, as the C++ does) are at the end of the file. g2o's own
//  projection edges (ORB-SLAM3 uses its own, OptimizableTypes.swift), the _principle_point /
//  focal members and read / write are left out.
//  Verified against the C++ (scripts/oss_check/g2o-types): the oplus of the three vertices (with the
//  update[6] write-back) and EdgeSim3's error, chi2 and numeric Jacobians bit-exact. The stereo edges:
//  bit-exact on random / border cases (scripts/stereo_edges_check) and on real rectified EuRoC frames
//  (scripts/oss_check/g2o-types, oracle_ext.cpp).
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
    /// g2o::VertexSE3Expmap: BaseVertex<6, SE3Quat>
    final class VertexSE3Expmap: BaseVertex<SE3Quat> {
        init() { super.init(dimension: 6, estimate: SE3Quat()) }
        override func setToOriginImpl() { _estimate = SE3Quat() }
        /// setEstimate(SE3Quat::exp(update) * estimate())
        override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
            setEstimate(SE3Quat.exp([update[0], update[1], update[2], update[3], update[4], update[5]]) * estimate())
        }
    }

    /// g2o::VertexSBAPointXYZ: BaseVertex<3, Vector3d>
    final class VertexSBAPointXYZ: BaseVertex<Vector3d> {
        init() { super.init(dimension: 3, estimate: Vector3d(repeating: 0)) }
        override func setToOriginImpl() { _estimate = Vector3d(repeating: 0) }
        override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
            _estimate += Vector3d(update[0], update[1], update[2])
        }
    }

    /// g2o::VertexSim3Expmap: BaseVertex<7, Sim3>
    final class VertexSim3Expmap: BaseVertex<Sim3> {
        var _fix_scale: Bool = false
        init() { super.init(dimension: 7, estimate: Sim3()) }
        override func setToOriginImpl() { _estimate = Sim3() }
        /// if _fix_scale, update[6] = 0 (written into the solver's vector); setEstimate(Sim3(update) * estimate())
        override func oplusImpl(_ update: UnsafeMutablePointer<Double>) {
            if _fix_scale {
                update[6] = 0
            }
            let s = Sim3([update[0], update[1], update[2], update[3], update[4], update[5], update[6]])
            setEstimate(s * estimate())
        }
    }

    /// g2o::EdgeSim3: BaseBinaryEdge<7, Sim3, VertexSim3Expmap, VertexSim3Expmap>; numeric Jacobian.
    final class EdgeSim3: Edge {
        var _measurement = Sim3()
        init() { super.init(dimension: 7, vertexCount: 2) }
        func setMeasurement(_ m: Sim3) { _measurement = m }
        func measurement() -> Sim3 { _measurement }
        /// EdgeSim3::computeError: error_ = C * v1->estimate() * v2->estimate().inverse(); _error = error_.log()
        override func computeError() {
            let v1 = unsafeDowncast(_vertices[0]!, to: VertexSim3Expmap.self)
            let v2 = unsafeDowncast(_vertices[1]!, to: VertexSim3Expmap.self)
            let C = _measurement
            let error_ = C * v1._estimate * v2._estimate.inverse()
            let e = error_.log()
            for i in 0..<7 { _error[i] = e[i] }
        }
    }
}

// MARK: - types_six_dof_expmap.cpp: g2o's stereo edges

extension g2o {
    /// g2o::EdgeStereoSE3ProjectXYZ: BaseBinaryEdge<3, Vector3d, VertexSBAPointXYZ, VertexSE3Expmap>
    final class EdgeStereoSE3ProjectXYZ: Edge {
        var _measurement = Vector3d(repeating: 0)
        var fx: Double = 0, fy: Double = 0, cx: Double = 0, cy: Double = 0, bf: Double = 0
        init() { super.init(dimension: 3, vertexCount: 2) }
        func setMeasurement(_ m: Vector3d) { _measurement = m }
        func measurement() -> Vector3d { _measurement }

        /// computeError: _error = obs - cam_project(v1->estimate().map(v2->estimate()), bf)
        /// (bf goes to a `const float&` parameter: rounded to float).
        override func computeError() {
            let v1 = unsafeDowncast(_vertices[1]!, to: VertexSE3Expmap.self)
            let v2 = unsafeDowncast(_vertices[0]!, to: VertexSBAPointXYZ.self)
            let obs = _measurement
            let p = cam_project(v1._estimate.map(v2._estimate), Float(bf))
            _error[0] = obs.x - p.x
            _error[1] = obs.y - p.y
            _error[2] = obs.z - p.z
        }

        /// isDepthPositive: (v1->estimate().map(v2->estimate()))(2) > 0.0
        func isDepthPositive() -> Bool {
            let v1 = unsafeDowncast(_vertices[1]!, to: VertexSE3Expmap.self)
            let v2 = unsafeDowncast(_vertices[0]!, to: VertexSBAPointXYZ.self)
            return v1._estimate.map(v2._estimate)[2] > 0.0
        }

        /// EdgeStereoSE3ProjectXYZ::cam_project(const Vector3d&, const float& bf)
        func cam_project(_ trans_xyz: Vector3d, _ bf: Float) -> Vector3d {
            let invz = Float(1.0 / trans_xyz[2])            // const float invz = 1.0f/trans_xyz[2]
            let res0 = cx.addingProduct(trans_xyz[0] * Double(invz), fx)
            let res1 = cy.addingProduct(trans_xyz[1] * Double(invz), fy)
            let res2 = res0 - Double(bf * invz)             // float product, then double subtraction
            return Vector3d(res0, res1, res2)
        }

        /// EdgeStereoSE3ProjectXYZ::linearizeOplus (no fused multiply-adds: every sum adds quotients)
        override func linearizeOplus() {
            let vj = unsafeDowncast(_vertices[1]!, to: VertexSE3Expmap.self)
            let T = vj._estimate
            let vi = unsafeDowncast(_vertices[0]!, to: VertexSBAPointXYZ.self)
            let xyz = vi._estimate
            let xyz_trans = T.map(xyz)

            let R = T.rotation().toRotationMatrix()

            let x = xyz_trans[0]
            let y = xyz_trans[1]
            let z = xyz_trans[2]
            let z_2 = z * z

            // element (r, c) of R is R[c][r]
            var Ji = [Double](repeating: 0, count: 9)   // row-major here, stored column-major below
            Ji[0] = -fx * R[0][0] / z + fx * x * R[0][2] / z_2
            Ji[1] = -fx * R[1][0] / z + fx * x * R[1][2] / z_2
            Ji[2] = -fx * R[2][0] / z + fx * x * R[2][2] / z_2

            Ji[3] = -fy * R[0][1] / z + fy * y * R[0][2] / z_2
            Ji[4] = -fy * R[1][1] / z + fy * y * R[1][2] / z_2
            Ji[5] = -fy * R[2][1] / z + fy * y * R[2][2] / z_2

            Ji[6] = Ji[0] - bf * R[0][2] / z_2
            Ji[7] = Ji[1] - bf * R[1][2] / z_2
            Ji[8] = Ji[2] - bf * R[2][2] / z_2
            for r in 0..<3 { for c in 0..<3 { _jacobianOplus[0].data[c * 3 + r] = Ji[r * 3 + c] } }

            var Jj = [Double](repeating: 0, count: 18)  // row-major 3 x 6
            Jj[0] = x * y / z_2 * fx
            Jj[1] = -(1 + (x * x / z_2)) * fx
            Jj[2] = y / z * fx
            Jj[3] = -1.0 / z * fx
            Jj[4] = 0
            Jj[5] = x / z_2 * fx

            Jj[6] = (1 + y * y / z_2) * fy
            Jj[7] = -x * y / z_2 * fy
            Jj[8] = -x / z * fy
            Jj[9] = 0
            Jj[10] = -1.0 / z * fy
            Jj[11] = y / z_2 * fy

            Jj[12] = Jj[0] - bf * y / z_2
            Jj[13] = Jj[1] + bf * x / z_2
            Jj[14] = Jj[2]
            Jj[15] = Jj[3]
            Jj[16] = 0
            Jj[17] = Jj[5] - bf / z_2
            for r in 0..<3 { for c in 0..<6 { _jacobianOplus[1].data[c * 3 + r] = Jj[r * 6 + c] } }
        }
    }

    /// g2o::EdgeStereoSE3ProjectXYZOnlyPose: BaseUnaryEdge<3, Vector3d, VertexSE3Expmap>
    final class EdgeStereoSE3ProjectXYZOnlyPose: Edge {
        var _measurement = Vector3d(repeating: 0)
        var Xw = Vector3d(repeating: 0)
        var fx: Double = 0, fy: Double = 0, cx: Double = 0, cy: Double = 0, bf: Double = 0
        init() { super.init(dimension: 3, vertexCount: 1) }
        func setMeasurement(_ m: Vector3d) { _measurement = m }
        func measurement() -> Vector3d { _measurement }

        /// computeError: _error = obs - cam_project(v1->estimate().map(Xw))
        override func computeError() {
            let v1 = unsafeDowncast(_vertices[0]!, to: VertexSE3Expmap.self)
            let obs = _measurement
            let p = cam_project(v1._estimate.map(Xw))
            _error[0] = obs.x - p.x
            _error[1] = obs.y - p.y
            _error[2] = obs.z - p.z
        }

        /// isDepthPositive: (v1->estimate().map(Xw))(2) > 0.0
        func isDepthPositive() -> Bool {
            let v1 = unsafeDowncast(_vertices[0]!, to: VertexSE3Expmap.self)
            return v1._estimate.map(Xw)[2] > 0.0
        }

        /// EdgeStereoSE3ProjectXYZOnlyPose::cam_project (bf is the double member here)
        func cam_project(_ trans_xyz: Vector3d) -> Vector3d {
            let invz = Float(1.0 / trans_xyz[2])            // const float invz = 1.0f/trans_xyz[2]
            let res0 = cx.addingProduct(trans_xyz[0] * Double(invz), fx)
            let res1 = cy.addingProduct(trans_xyz[1] * Double(invz), fy)
            let res2 = res0.addingProduct(-bf, Double(invz)) // res[0] - bf*invz (contracted)
            return Vector3d(res0, res1, res2)
        }

        /// EdgeStereoSE3ProjectXYZOnlyPose::linearizeOplus
        override func linearizeOplus() {
            let vi = unsafeDowncast(_vertices[0]!, to: VertexSE3Expmap.self)
            let xyz_trans = vi._estimate.map(Xw)

            let x = xyz_trans[0]
            let y = xyz_trans[1]
            let invz = 1.0 / xyz_trans[2]
            let invz_2 = invz * invz

            var J = [Double](repeating: 0, count: 18)   // row-major 3 x 6
            J[0] = x * y * invz_2 * fx
            J[1] = -((1.0).addingProduct(x * x, invz_2)) * fx       // -(1+(x*x*invz_2)) *fx
            J[2] = y * invz * fx
            J[3] = -invz * fx
            J[4] = 0
            J[5] = x * invz_2 * fx

            J[6] = (1.0).addingProduct(y * y, invz_2) * fy          // (1+y*y*invz_2) *fy
            J[7] = -x * y * invz_2 * fy
            J[8] = -x * invz * fy
            J[9] = 0
            J[10] = -invz * fy
            J[11] = y * invz_2 * fy

            J[12] = J[0].addingProduct(-(bf * y), invz_2)           // J(0,0) - bf*y*invz_2
            J[13] = J[1].addingProduct(bf * x, invz_2)              // J(0,1) + bf*x*invz_2
            J[14] = J[2]
            J[15] = J[3]
            J[16] = 0
            J[17] = J[5].addingProduct(-bf, invz_2)                 // J(0,5) - bf*invz_2
            for r in 0..<3 { for c in 0..<6 { _jacobianOplus[0].data[c * 3 + r] = J[r * 6 + c] } }
        }
    }
}
