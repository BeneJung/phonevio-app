//
//  OptimizerInertial.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of the inertial part of ORB-SLAM3's Optimizer (src/Optimizer.cc, commit 4452a3c;
//  port guards: README.md, "Guards"): FullInertialBA, LocalInertialBA, MergeInertialBA, Marginalize,
//  the three InertialOptimization overloads (inertial initialisation with gravity direction and
//  scale; biases only; gravity and scale only), PoseInertialOptimizationLastKeyFrame,
//  PoseInertialOptimizationLastFrame.
//  Changes: as in Optimizer.swift (this port's g2o, BoolRef? stop flags, arrays for std::list).
//  Stereo and two-camera (second layer, 4 Dec 2026): EdgeStereo / EdgeStereoOnlyPose branches and
//  the right-camera observations (EdgeMono(1), EdgeMonoOnlyPose(_, 1)) are in FullInertialBA,
//  LocalInertialBA, MergeInertialBA and both PoseInertialOptimization functions, in the C++ order
//  (for monocular input mvuRight is -1 and nothing changes). LocalInertialBA keeps a C++ quirk of
//  the right-camera edge: its uncertainty comes from the left camera (mpCamera) and its pyramid
//  level from kpUn, the left keypoint of the same observation (octave 0 when there is none). The
//  merge BA (MergeInertialBA) skips observations whose left index is -1 (the C++ reads index
//  (size_t)-1, undefined behaviour). The unique_locks of pMap->mMutexMapUpdate and
//  MapPoint::mGlobalMutex are written where the C++ has them (they lock only in threads mode).
//  FullInertialBA's unused vSingVal / bHess parameters are dropped; its bFixLocal test
//  `mnBALocalForKF >= maxKFid-1` is on unsigned long in the C++ and fixes nothing for
//  maxKFid == 0 (the wrap is reproduced). Marginalize's JacobiSVD<MatrixXd> (thin U and V of a
//  square block, singular values > 1e-6 inverted, as in this copy of the C++) is eigenJacobiSVD
//  (TwoViewReconstruction.swift), Eigen's algorithm operation by operation, and the products
//  follow Eigen's GEMM (DMatrix *), so Marginalize is bit-exact (LAPACK dgesvd differed by up to
//  1e-2 relative on matrices with singular values near the 1e-6 threshold). Eigen's fixed 15x15 /
//  24x24 / 30x30 Hessians are MatrixXd. Containers keyed by pointer in the C++ (the map
//  mLocalObs of MergeInertialBA) are RefMaps in mnId order, and the std::sort of its pairs by
//  value is the libc++ introsort port (libcxxSort), so ties come out as in the C++ for the
//  same input order. mVisEdges of LocalInertialBA is only used in an assert (compiled out by NDEBUG) and is
//  left out; the unused locals (vSingVal, err_end of the third InertialOptimization, vpei,
//  vppUsedKF, setEdges, bNonFixed, nExpectedSize, tot_in / tot_out) are left out as well, apart from
//  the computeActiveErrors calls, which are kept. The first InertialOptimization ignores
//  covInertial and bGauss in this copy of the C++ (they are accepted and unused).
//  PoseInertialOptimizationLastKeyFrame / LastFrame share the construction of the
//  EdgeMonoOnlyPose / EdgeStereoOnlyPose edges, the 4-pass classification and the "recover not too
//  bad points" step in private functions (identical code in the C++).
//  Stereo-inertial and two-camera branches: verified with Optimizer.swift's (scripts/oss_check/optimizer,
//  see there), bit-identical on EuRoC and TUM-VI except, at the time, where G2oOptimizer.swift's Schur
//  complement products (then summed in k order) rounded differently (FullInertialBA). BlockSolver.solve now
//  uses Eigen's order (schurCoeff, applied 5 Dec 2026 from schur_eigen_order.patch), with which
//  FullInertialBA was bit-identical too. The merge BA
//  input there has no right-camera-only observations (the C++ reads index -1 for them).
//  Verified against the C++ (scripts/oss_check/optimizer-inertial, dump and replay of a live
//  IMU_MONOCULAR run of iphone-lego1): PoseInertialOptimizationLastKeyFrame / LastFrame bit-exact
//  (pose, velocity, biases, inliers, outlier flags; the new ConstraintPoseImu within 2e-14, from
//  G2oTypes' LAPACK inverse / eigen-decomposition), LocalInertialBA and MergeInertialBA bit-exact
//  (poses, velocities, biases, map points, erased observations), Marginalize bit-exact,
//  InertialOptimization within 1e-12; FullInertialBA within 1e-5 to 3e-4. That FullInertialBA figure
//  is a measurement from before the layer-3 integration and the Schur patch: the multi-edge assembly,
//  the Schur complement products and the EdgeInertial information (LAPACK) were then not in Eigen's
//  order, and the initialisation-time FullInertialBA calls amplify rounding (the C++ itself moves up
//  to 9e-5 when one input value changes by 1 ulp). Since then the multi-edge assembly (layer 3,
//  4 Dec 2026) and the information matrices of G2oTypes.swift are Eigen's / bit-exact, BlockSolver.solve
//  uses Eigen's order for the Schur products (schurCoeff, 5 Dec 2026), and LinearSolverEigen is
//  Eigen's SimplicialLDLT bit for bit (layer 2); see the G2oOptimizer.swift header.
//
//  As upstream: FullInertialBA tests the right observation's joint index against mvKeysRight.count,
//  LocalInertialBA sets the stop flag after optimize(), PoseInertialOptimizationLastFrame takes the
//  random-walk information from mpImuPreintegrated and always adds the EdgePriorPoseImu of pFp->mpcpi;
//  a nil mpcpi traps where the C++ dereferences NULL.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard.
//  Eigen (JacobiSVD in Marginalize): MPL 2.0, Copyright (C) 2009-2010 Benoit Jacob.
//

import Foundation
import simd

// MARK: - Helpers (file private)

/// optimizer.vertex(id) downcast as the C++ static_cast does (a missing vertex is a crash in both).
@inline(__always) private func vertexPose(_ o: g2o.SparseOptimizer, _ id: Int) -> VertexPose {
    return unsafeDowncast(o.vertex(id)!, to: VertexPose.self)
}
@inline(__always) private func vertexVelocity(_ o: g2o.SparseOptimizer, _ id: Int) -> VertexVelocity {
    return unsafeDowncast(o.vertex(id)!, to: VertexVelocity.self)
}
@inline(__always) private func vertexGyroBias(_ o: g2o.SparseOptimizer, _ id: Int) -> VertexGyroBias {
    return unsafeDowncast(o.vertex(id)!, to: VertexGyroBias.self)
}
@inline(__always) private func vertexAccBias(_ o: g2o.SparseOptimizer, _ id: Int) -> VertexAccBias {
    return unsafeDowncast(o.vertex(id)!, to: VertexAccBias.self)
}
@inline(__always) private func vertexPoint(_ o: g2o.SparseOptimizer, _ id: Int) -> g2o.VertexSBAPointXYZ {
    return unsafeDowncast(o.vertex(id)!, to: g2o.VertexSBAPointXYZ.self)
}

/// BlockSolverX + LinearSolverEigen + Levenberg, as the C++ builds it; lambdaInit is the argument of
/// setUserLambdaInit (nil: not called).
private func makeLevenbergOptimizer(_ lambdaInit: Double?) -> g2o.SparseOptimizer {
    let optimizer = g2o.SparseOptimizer()
    let linearSolver = g2o.LinearSolverEigen()
    let solver_ptr = g2o.BlockSolverX(linearSolver)
    let solver = g2o.OptimizationAlgorithmLevenberg(solver_ptr)
    if let l = lambdaInit { solver.setUserLambdaInit(l) }
    optimizer.setAlgorithm(solver)
    return optimizer
}

/// Eigen::Matrix3d::Identity() * s
@inline(__always) private func identity3d(times s: Double) -> Matrix3d {
    return Matrix3d(diagonal: Vector3d(s, s, s))
}

/// Eigen::Matrix2d::Identity() * s
@inline(__always) private func identity2d(times s: Double) -> Matrix2d {
    return Matrix2d(diagonal: Vector2d(s, s))
}

/// C.block<3,3>(r,r).cast<double>().inverse() (fixed-size 3x3 inverse of the float covariance block)
@inline(__always) private func covBlockInverse(_ pInt: IMU.Preintegrated, _ r: Int) -> Matrix3d {
    return eigenInverse(pInt.C.block3x3(r, r).toDouble())
}

/// H.block(r, c, M.rows, M.cols) += M
@inline(__always) private func addBlock(_ H: inout MatrixXd, _ r: Int, _ c: Int, _ M: MatrixXd) {
    H.setBlock(r, c, H.block(r, c, M.rows, M.cols) + M)
}

/// IMU::Bias b(vb[3], vb[4], vb[5], vb[0], vb[1], vb[2]) with vb = (bg, ba) in double.
@inline(__always) private func imuBias(_ bg: Vector3d, _ ba: Vector3d) -> IMU.Bias {
    return IMU.Bias(Float(ba.x), Float(ba.y), Float(ba.z), Float(bg.x), Float(bg.y), Float(bg.z))
}

/// Sophus::SE3f Tcw(VP->estimate().Rcw[0].cast<float>(), VP->estimate().tcw[0].cast<float>())
/// Port guard (README.md, "Guards"; where upstream aborts on Sophus's SO3 orthogonality check): a pose vertex
/// the BA never updated keeps a rotation rebuilt from an unnormalised quaternion, whose error grows over round
/// trips. Where Sophus's SO3(Matrix3f) would abort in the C++ ("SO3: R is not orthogonal", ||R R^T - I|| >= 1e-5),
/// R becomes its nearest rotation; otherwise it is unchanged, so every result upstream defines stays the same.
@inline(__always) private func tcwOf(_ VP: VertexPose) -> Sophus.SE3f {
    var R = VP.estimate().Rcw[0].toFloat()
    if !Sophus.isOrthogonal(R) { R = IMU.NormalizeRotation(R) }
    return Sophus.SE3f(R, Vector3f(VP.estimate().tcw[0]))
}

extension Optimizer {
    /// FullInertialBA(pMap, its, bFixLocal, nLoopKF, pbStopFlag, bInit, priorG, priorA)
    static func FullInertialBA(_ pMap: Map, _ its: Int, _ bFixLocal: Bool = false, _ nLoopKF: Int = 0,
                               _ pbStopFlag: BoolRef? = nil, _ bInit: Bool = false, _ priorG: Float = 1e2,
                               _ priorA: Float = 1e6) {
        let maxKFid = pMap.GetMaxKFid()
        let vpKFs = pMap.GetAllKeyFrames()
        let vpMPs = pMap.GetAllMapPoints()

        // Setup optimizer
        let optimizer = makeLevenbergOptimizer(1e-5)
        optimizer.setVerbose(false)

        if let f = pbStopFlag { optimizer.setForceStopFlag(f) }

        var nNonFixed = 0

        // Set KeyFrame vertices
        var pIncKF: KeyFrame? = nil
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]
            if pKFi.mnId > maxKFid { continue }
            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            pIncKF = pKFi
            var bFixed = false
            if bFixLocal {
                // unsigned long in the C++: maxKFid - 1 wraps to ULONG_MAX for maxKFid == 0 (nothing fixed)
                bFixed = maxKFid > 0
                    && ((pKFi.mnBALocalForKF >= (maxKFid - 1)) || (pKFi.mnBAFixedForKF >= (maxKFid - 1)))
                if !bFixed { nNonFixed += 1 }
                VP.setFixed(bFixed)
            }
            optimizer.addVertex(VP)

            if pKFi.bImu {
                let VV = VertexVelocity(pKFi)
                VV.setId(maxKFid + 3 * pKFi.mnId + 1)
                VV.setFixed(bFixed)
                optimizer.addVertex(VV)
                if !bInit {
                    let VG = VertexGyroBias(pKFi)
                    VG.setId(maxKFid + 3 * pKFi.mnId + 2)
                    VG.setFixed(bFixed)
                    optimizer.addVertex(VG)
                    let VA = VertexAccBias(pKFi)
                    VA.setId(maxKFid + 3 * pKFi.mnId + 3)
                    VA.setFixed(bFixed)
                    optimizer.addVertex(VA)
                }
            }
        }

        if bInit {
            let VG = VertexGyroBias(pIncKF!)
            VG.setId(4 * maxKFid + 2)
            VG.setFixed(false)
            optimizer.addVertex(VG)
            let VA = VertexAccBias(pIncKF!)
            VA.setId(4 * maxKFid + 3)
            VA.setFixed(false)
            optimizer.addVertex(VA)
        }

        if bFixLocal {
            if nNonFixed < 3 { return }
        }

        // IMU links
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]

            guard let pPrev = pKFi.mPrevKF else {
                Verbose.PrintMess("NOT INERTIAL LINK TO PREVIOUS FRAME!", .VERBOSITY_NORMAL)
                continue
            }

            if pKFi.mnId <= maxKFid {
                if pKFi.isBad() || pPrev.mnId > maxKFid { continue }
                if pKFi.bImu && pPrev.bImu {
                    pKFi.mpImuPreintegrated!.SetNewBias(pPrev.GetImuBias())
                    let VP1 = optimizer.vertex(pPrev.mnId)
                    let VV1 = optimizer.vertex(maxKFid + 3 * pPrev.mnId + 1)

                    var VG1: g2o.Vertex?
                    var VA1: g2o.Vertex?
                    var VG2: g2o.Vertex?
                    var VA2: g2o.Vertex?
                    if !bInit {
                        VG1 = optimizer.vertex(maxKFid + 3 * pPrev.mnId + 2)
                        VA1 = optimizer.vertex(maxKFid + 3 * pPrev.mnId + 3)
                        VG2 = optimizer.vertex(maxKFid + 3 * pKFi.mnId + 2)
                        VA2 = optimizer.vertex(maxKFid + 3 * pKFi.mnId + 3)
                    } else {
                        VG1 = optimizer.vertex(4 * maxKFid + 2)
                        VA1 = optimizer.vertex(4 * maxKFid + 3)
                    }

                    let VP2 = optimizer.vertex(pKFi.mnId)
                    let VV2 = optimizer.vertex(maxKFid + 3 * pKFi.mnId + 1)

                    if !bInit {
                        if VP1 == nil || VV1 == nil || VG1 == nil || VA1 == nil || VP2 == nil || VV2 == nil
                            || VG2 == nil || VA2 == nil {
                            print("Error")
                            continue
                        }
                    } else {
                        if VP1 == nil || VV1 == nil || VG1 == nil || VA1 == nil || VP2 == nil || VV2 == nil {
                            print("Error")
                            continue
                        }
                    }

                    let ei = EdgeInertial(pKFi.mpImuPreintegrated!)
                    ei.setVertex(0, VP1!)
                    ei.setVertex(1, VV1!)
                    ei.setVertex(2, VG1!)
                    ei.setVertex(3, VA1!)
                    ei.setVertex(4, VP2!)
                    ei.setVertex(5, VV2!)

                    let rki = g2o.RobustKernelHuber()
                    ei.setRobustKernel(rki)
                    rki.setDelta(sqrt(16.92))

                    optimizer.addEdge(ei)

                    if !bInit {
                        let egr = EdgeGyroRW()
                        egr.setVertex(0, VG1!)
                        egr.setVertex(1, VG2!)
                        let InfoG = covBlockInverse(pKFi.mpImuPreintegrated!, 9)
                        egr.setInformation(InfoG)
                        egr.computeError()
                        optimizer.addEdge(egr)

                        let ear = EdgeAccRW()
                        ear.setVertex(0, VA1!)
                        ear.setVertex(1, VA2!)
                        let InfoA = covBlockInverse(pKFi.mpImuPreintegrated!, 12)
                        ear.setInformation(InfoA)
                        ear.computeError()
                        optimizer.addEdge(ear)
                    }
                } else {
                    print("\(pKFi.mnId) or \(pPrev.mnId) no imu")
                }
            }
        }

        if bInit {
            let VG = optimizer.vertex(4 * maxKFid + 2)!
            let VA = optimizer.vertex(4 * maxKFid + 3)!

            // Add prior to comon biases
            let bprior = Vector3f(repeating: 0)

            let epa = EdgePriorAcc(bprior)
            epa.setVertex(0, VA)
            let infoPriorA = Double(priorA)
            epa.setInformation(identity3d(times: infoPriorA))
            optimizer.addEdge(epa)

            let epg = EdgePriorGyro(bprior)
            epg.setVertex(0, VG)
            let infoPriorG = Double(priorG)
            epg.setInformation(identity3d(times: infoPriorG))
            optimizer.addEdge(epg)
        }

        let thHuberMono = Float(sqrt(5.991))
        let thHuberStereo = Float(sqrt(7.815))

        let iniMPid = maxKFid * 5

        var vbNotIncludedMP = [Bool](repeating: false, count: vpMPs.count)

        for i in 0..<vpMPs.count {
            let pMP = vpMPs[i]
            let vPoint = g2o.VertexSBAPointXYZ()
            vPoint.setEstimate(Vector3d(pMP.GetWorldPos()))
            let id = pMP.mnId + iniMPid + 1
            vPoint.setId(id)
            vPoint.setMarginalized(true)
            optimizer.addVertex(vPoint)

            let observations = pMP.GetObservations()

            var bAllFixed = true

            // Set edges
            for mit in observations {
                let pKFi = mit.key

                if pKFi.mnId > maxKFid { continue }

                if !pKFi.isBad() {
                    let leftIndex = mit.value.0

                    if leftIndex != -1 && pKFi.mvuRight[leftIndex] < 0 { // Monocular observation
                        let kpUn = pKFi.mvKeysUn[leftIndex]
                        let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                        let e = EdgeMono(0)

                        let VP = optimizer.vertex(pKFi.mnId)!
                        if bAllFixed {
                            if !VP.fixed() { bAllFixed = false }
                        }

                        e.setVertex(0, optimizer.vertex(id)!)
                        e.setVertex(1, VP)
                        e.setMeasurement(obs)
                        let invSigma2 = pKFi.mvInvLevelSigma2[kpUn.octave]

                        e.setInformation(identity2d(times: Double(invSigma2)))

                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuberMono))

                        optimizer.addEdge(e)
                    } else if leftIndex != -1 && pKFi.mvuRight[leftIndex] >= 0 { // stereo observation
                        let kpUn = pKFi.mvKeysUn[leftIndex]
                        let kp_ur = pKFi.mvuRight[leftIndex]
                        let obs = Vector3d(Double(kpUn.x), Double(kpUn.y), Double(kp_ur))

                        let e = EdgeStereo(0)

                        let VP = optimizer.vertex(pKFi.mnId)!
                        if bAllFixed {
                            if !VP.fixed() { bAllFixed = false }
                        }

                        e.setVertex(0, optimizer.vertex(id)!)
                        e.setVertex(1, VP)
                        e.setMeasurement(obs)
                        let invSigma2 = pKFi.mvInvLevelSigma2[kpUn.octave]

                        e.setInformation(identity3d(times: Double(invSigma2)))

                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuberStereo))

                        optimizer.addEdge(e)
                    }

                    if pKFi.mpCamera2 != nil { // Monocular right observation
                        var rightIndex = mit.value.1

                        if rightIndex != -1 && rightIndex < pKFi.mvKeysRight.count {
                            rightIndex -= pKFi.NLeft

                            let kpUn = pKFi.mvKeysRight[rightIndex]
                            let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                            let e = EdgeMono(1)

                            let VP = optimizer.vertex(pKFi.mnId)!
                            if bAllFixed {
                                if !VP.fixed() { bAllFixed = false }
                            }

                            e.setVertex(0, optimizer.vertex(id)!)
                            e.setVertex(1, VP)
                            e.setMeasurement(obs)
                            let invSigma2 = pKFi.mvInvLevelSigma2[kpUn.octave]
                            e.setInformation(identity2d(times: Double(invSigma2)))

                            let rk = g2o.RobustKernelHuber()
                            e.setRobustKernel(rk)
                            rk.setDelta(Double(thHuberMono))

                            optimizer.addEdge(e)
                        }
                    }
                }
            }

            if bAllFixed {
                optimizer.removeVertex(vPoint)
                vbNotIncludedMP[i] = true
            }
        }

        if let f = pbStopFlag {
            if f.value { return }
        }

        optimizer.initializeOptimization()
        optimizer.optimize(its)

        // Recover optimized data
        // Keyframes
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]
            if pKFi.mnId > maxKFid { continue }
            let VP = vertexPose(optimizer, pKFi.mnId)
            if nLoopKF == 0 {
                let Tcw = tcwOf(VP)
                pKFi.SetPose(Tcw)
            } else {
                pKFi.mTcwGBA = tcwOf(VP)
                pKFi.mnBAGlobalForKF = nLoopKF
            }
            if pKFi.bImu {
                let VV = vertexVelocity(optimizer, maxKFid + 3 * pKFi.mnId + 1)
                if nLoopKF == 0 {
                    pKFi.SetVelocity(Vector3f(VV.estimate()))
                } else {
                    pKFi.mVwbGBA = Vector3f(VV.estimate())
                }

                let VG: VertexGyroBias
                let VA: VertexAccBias
                if !bInit {
                    VG = vertexGyroBias(optimizer, maxKFid + 3 * pKFi.mnId + 2)
                    VA = vertexAccBias(optimizer, maxKFid + 3 * pKFi.mnId + 3)
                } else {
                    VG = vertexGyroBias(optimizer, 4 * maxKFid + 2)
                    VA = vertexAccBias(optimizer, 4 * maxKFid + 3)
                }

                let b = imuBias(VG.estimate(), VA.estimate())
                if nLoopKF == 0 {
                    pKFi.SetNewBias(b)
                } else {
                    pKFi.mBiasGBA = b
                }
            }
        }

        // Points
        for i in 0..<vpMPs.count {
            if vbNotIncludedMP[i] { continue }

            let pMP = vpMPs[i]
            let vPoint = vertexPoint(optimizer, pMP.mnId + iniMPid + 1)

            if nLoopKF == 0 {
                pMP.SetWorldPos(Vector3f(vPoint.estimate()))
                pMP.UpdateNormalAndDepth()
            } else {
                pMP.mPosGBA = Vector3f(vPoint.estimate())
                pMP.mnBAGlobalForKF = nLoopKF
            }
        }

        pMap.IncreaseChangeIndex()
    }

    /// LocalInertialBA(pKF, pbStopFlag, pMap, num_fixedKF, num_OptKF, num_MPs, num_edges, bLarge, bRecInit)
    static func LocalInertialBA(_ pKF: KeyFrame, _ pbStopFlag: BoolRef?, _ pMap: Map, _ num_fixedKF: inout Int,
                                _ num_OptKF: inout Int, _ num_MPs: inout Int, _ num_edges: inout Int,
                                _ bLarge: Bool = false, _ bRecInit: Bool = false) {
        let pCurrentMap = pKF.GetMap()!

        var maxOpt = 10
        var opt_it = 10
        if bLarge {
            maxOpt = 25
            opt_it = 4
        }
        let Nd = min(pCurrentMap.KeyFramesInMap() - 2, maxOpt)
        let maxKFid = pKF.mnId

        var vpOptimizableKFs: [KeyFrame] = []
        let vpNeighsKFs = pKF.GetVectorCovisibleKeyFrames()
        var lpOptVisKFs: [KeyFrame] = []

        vpOptimizableKFs.append(pKF)
        pKF.mnBALocalForKF = pKF.mnId
        var iNd = 1
        while iNd < Nd {
            if let prev = vpOptimizableKFs.last!.mPrevKF {
                vpOptimizableKFs.append(prev)
                vpOptimizableKFs.last!.mnBALocalForKF = pKF.mnId
            } else {
                break
            }
            iNd += 1
        }

        var N = vpOptimizableKFs.count

        // Optimizable points seen by temporal optimizable keyframes
        var lLocalMapPoints: [MapPoint] = []
        for i in 0..<N {
            let vpMPs = vpOptimizableKFs[i].GetMapPointMatches()
            for vit in vpMPs {
                if let pMP = vit {
                    if !pMP.isBad() {
                        if pMP.mnBALocalForKF != pKF.mnId {
                            lLocalMapPoints.append(pMP)
                            pMP.mnBALocalForKF = pKF.mnId
                        }
                    }
                }
            }
        }

        // Fixed Keyframe: First frame previous KF to optimization window)
        var lFixedKeyFrames: [KeyFrame] = []
        if let prevOfBack = vpOptimizableKFs.last!.mPrevKF {
            lFixedKeyFrames.append(prevOfBack)
            prevOfBack.mnBAFixedForKF = pKF.mnId
        } else {
            vpOptimizableKFs.last!.mnBALocalForKF = 0
            vpOptimizableKFs.last!.mnBAFixedForKF = pKF.mnId
            lFixedKeyFrames.append(vpOptimizableKFs.last!)
            vpOptimizableKFs.removeLast()
        }

        // Optimizable visual KFs
        let maxCovKF = 0
        for i in 0..<vpNeighsKFs.count {
            if lpOptVisKFs.count >= maxCovKF { break }

            let pKFi = vpNeighsKFs[i]
            if pKFi.mnBALocalForKF == pKF.mnId || pKFi.mnBAFixedForKF == pKF.mnId { continue }
            pKFi.mnBALocalForKF = pKF.mnId
            if !pKFi.isBad() && pKFi.GetMap() === pCurrentMap {
                lpOptVisKFs.append(pKFi)

                let vpMPs = pKFi.GetMapPointMatches()
                for vit in vpMPs {
                    if let pMP = vit {
                        if !pMP.isBad() {
                            if pMP.mnBALocalForKF != pKF.mnId {
                                lLocalMapPoints.append(pMP)
                                pMP.mnBALocalForKF = pKF.mnId
                            }
                        }
                    }
                }
            }
        }

        // Fixed KFs which are not covisible optimizable
        let maxFixKF = 200

        for lit in lLocalMapPoints {
            let observations = lit.GetObservations()
            for mit in observations {
                let pKFi = mit.key

                if pKFi.mnBALocalForKF != pKF.mnId && pKFi.mnBAFixedForKF != pKF.mnId {
                    pKFi.mnBAFixedForKF = pKF.mnId
                    if !pKFi.isBad() {
                        lFixedKeyFrames.append(pKFi)
                        break
                    }
                }
            }
            if lFixedKeyFrames.count >= maxFixKF { break }
        }

        // Setup optimizer
        let optimizer: g2o.SparseOptimizer
        if bLarge {
            optimizer = makeLevenbergOptimizer(1e-2) // to avoid iterating for finding optimal lambda
        } else {
            optimizer = makeLevenbergOptimizer(1e0)
        }

        // Set Local temporal KeyFrame vertices
        N = vpOptimizableKFs.count
        for i in 0..<N {
            let pKFi = vpOptimizableKFs[i]

            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            VP.setFixed(false)
            optimizer.addVertex(VP)

            if pKFi.bImu {
                let VV = VertexVelocity(pKFi)
                VV.setId(maxKFid + 3 * pKFi.mnId + 1)
                VV.setFixed(false)
                optimizer.addVertex(VV)
                let VG = VertexGyroBias(pKFi)
                VG.setId(maxKFid + 3 * pKFi.mnId + 2)
                VG.setFixed(false)
                optimizer.addVertex(VG)
                let VA = VertexAccBias(pKFi)
                VA.setId(maxKFid + 3 * pKFi.mnId + 3)
                VA.setFixed(false)
                optimizer.addVertex(VA)
            }
        }

        // Set Local visual KeyFrame vertices
        for pKFi in lpOptVisKFs {
            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            VP.setFixed(false)
            optimizer.addVertex(VP)
        }

        // Set Fixed KeyFrame vertices
        for pKFi in lFixedKeyFrames {
            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            VP.setFixed(true)
            optimizer.addVertex(VP)

            if pKFi.bImu { // This should be done only for keyframe just before temporal window
                let VV = VertexVelocity(pKFi)
                VV.setId(maxKFid + 3 * pKFi.mnId + 1)
                VV.setFixed(true)
                optimizer.addVertex(VV)
                let VG = VertexGyroBias(pKFi)
                VG.setId(maxKFid + 3 * pKFi.mnId + 2)
                VG.setFixed(true)
                optimizer.addVertex(VG)
                let VA = VertexAccBias(pKFi)
                VA.setId(maxKFid + 3 * pKFi.mnId + 3)
                VA.setFixed(true)
                optimizer.addVertex(VA)
            }
        }

        // Create intertial constraints
        for i in 0..<N {
            let pKFi = vpOptimizableKFs[i]

            guard let pPrev = pKFi.mPrevKF else {
                print("NOT INERTIAL LINK TO PREVIOUS FRAME!!!!")
                continue
            }
            if pKFi.bImu && pPrev.bImu, let pInt = pKFi.mpImuPreintegrated {
                pInt.SetNewBias(pPrev.GetImuBias())
                let VP1 = optimizer.vertex(pPrev.mnId)
                let VV1 = optimizer.vertex(maxKFid + 3 * pPrev.mnId + 1)
                let VG1 = optimizer.vertex(maxKFid + 3 * pPrev.mnId + 2)
                let VA1 = optimizer.vertex(maxKFid + 3 * pPrev.mnId + 3)
                let VP2 = optimizer.vertex(pKFi.mnId)
                let VV2 = optimizer.vertex(maxKFid + 3 * pKFi.mnId + 1)
                let VG2 = optimizer.vertex(maxKFid + 3 * pKFi.mnId + 2)
                let VA2 = optimizer.vertex(maxKFid + 3 * pKFi.mnId + 3)

                if VP1 == nil || VV1 == nil || VG1 == nil || VA1 == nil || VP2 == nil || VV2 == nil
                    || VG2 == nil || VA2 == nil {
                    print("Error")
                    continue
                }

                let vei = EdgeInertial(pInt)

                vei.setVertex(0, VP1!)
                vei.setVertex(1, VV1!)
                vei.setVertex(2, VG1!)
                vei.setVertex(3, VA1!)
                vei.setVertex(4, VP2!)
                vei.setVertex(5, VV2!)

                if i == N - 1 || bRecInit {
                    // All inertial residuals are included without robust cost function, but not that one linking the
                    // last optimizable keyframe inside of the local window and the first fixed keyframe out. The
                    // information matrix for this measurement is also downweighted. This is done to avoid accumulating
                    // error due to fixing variables.
                    let rki = g2o.RobustKernelHuber()
                    vei.setRobustKernel(rki)
                    if i == N - 1 {
                        vei.setInformation(vei.information() * 1e-2)
                    }
                    rki.setDelta(sqrt(16.92))
                }
                optimizer.addEdge(vei)

                let vegr = EdgeGyroRW()
                vegr.setVertex(0, VG1!)
                vegr.setVertex(1, VG2!)
                let InfoG = covBlockInverse(pInt, 9)
                vegr.setInformation(InfoG)
                optimizer.addEdge(vegr)

                let vear = EdgeAccRW()
                vear.setVertex(0, VA1!)
                vear.setVertex(1, VA2!)
                let InfoA = covBlockInverse(pInt, 12)
                vear.setInformation(InfoA)

                optimizer.addEdge(vear)
            } else {
                print("ERROR building inertial edge")
            }
        }

        // Set MapPoint vertices
        // Mono
        var vpEdgesMono: [EdgeMono] = []
        var vpEdgeKFMono: [KeyFrame] = []
        var vpMapPointEdgeMono: [MapPoint] = []

        // Stereo
        var vpEdgesStereo: [EdgeStereo] = []
        var vpEdgeKFStereo: [KeyFrame] = []
        var vpMapPointEdgeStereo: [MapPoint] = []

        let thHuberMono = Float(sqrt(5.991))
        let chi2Mono2: Float = 5.991
        let thHuberStereo = Float(sqrt(7.815))
        let chi2Stereo2: Float = 7.815

        let iniMPid = maxKFid * 5

        for pMP in lLocalMapPoints {
            let vPoint = g2o.VertexSBAPointXYZ()
            vPoint.setEstimate(Vector3d(pMP.GetWorldPos()))

            let id = pMP.mnId + iniMPid + 1
            vPoint.setId(id)
            vPoint.setMarginalized(true)
            optimizer.addVertex(vPoint)
            let observations = pMP.GetObservations()

            // Create visual constraints
            for mit in observations {
                let pKFi = mit.key

                if pKFi.mnBALocalForKF != pKF.mnId && pKFi.mnBAFixedForKF != pKF.mnId { continue }

                if !pKFi.isBad() && pKFi.GetMap() === pCurrentMap {
                    let leftIndex = mit.value.0

                    // cv::KeyPoint kpUn; (default octave 0; the right-camera branch reads kpUn.octave too)
                    var kpUnOctave = 0

                    // Monocular left observation
                    if leftIndex != -1 && pKFi.mvuRight[leftIndex] < 0 {
                        let kpUn = pKFi.mvKeysUn[leftIndex]
                        kpUnOctave = kpUn.octave
                        let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                        let e = EdgeMono(0)

                        e.setVertex(0, optimizer.vertex(id)!)
                        e.setVertex(1, optimizer.vertex(pKFi.mnId)!)
                        e.setMeasurement(obs)

                        // Add here uncerteinty
                        let unc2 = pKFi.mpCamera!.uncertainty2(obs)

                        let invSigma2 = pKFi.mvInvLevelSigma2[kpUn.octave] / unc2
                        e.setInformation(identity2d(times: Double(invSigma2)))

                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuberMono))

                        optimizer.addEdge(e)
                        vpEdgesMono.append(e)
                        vpEdgeKFMono.append(pKFi)
                        vpMapPointEdgeMono.append(pMP)
                    }
                    // Stereo-observation
                    else if leftIndex != -1 { // Stereo observation
                        let kpUn = pKFi.mvKeysUn[leftIndex]
                        kpUnOctave = kpUn.octave

                        let kp_ur = pKFi.mvuRight[leftIndex]
                        let obs = Vector3d(Double(kpUn.x), Double(kpUn.y), Double(kp_ur))

                        let e = EdgeStereo(0)

                        e.setVertex(0, optimizer.vertex(id)!)
                        e.setVertex(1, optimizer.vertex(pKFi.mnId)!)
                        e.setMeasurement(obs)

                        // Add here uncerteinty
                        let unc2 = pKFi.mpCamera!.uncertainty2(Vector2d(obs.x, obs.y))

                        let invSigma2 = pKFi.mvInvLevelSigma2[kpUn.octave] / unc2
                        e.setInformation(identity3d(times: Double(invSigma2)))

                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuberStereo))

                        optimizer.addEdge(e)
                        vpEdgesStereo.append(e)
                        vpEdgeKFStereo.append(pKFi)
                        vpMapPointEdgeStereo.append(pMP)
                    }

                    // Monocular right observation
                    if pKFi.mpCamera2 != nil {
                        var rightIndex = mit.value.1

                        if rightIndex != -1 {
                            rightIndex -= pKFi.NLeft

                            let kp = pKFi.mvKeysRight[rightIndex]
                            let obs = Vector2d(Double(kp.x), Double(kp.y))

                            let e = EdgeMono(1)

                            e.setVertex(0, optimizer.vertex(id)!)
                            e.setVertex(1, optimizer.vertex(pKFi.mnId)!)
                            e.setMeasurement(obs)

                            // Add here uncerteinty (the C++ asks the left camera and takes the octave of kpUn)
                            let unc2 = pKFi.mpCamera!.uncertainty2(obs)

                            let invSigma2 = pKFi.mvInvLevelSigma2[kpUnOctave] / unc2
                            e.setInformation(identity2d(times: Double(invSigma2)))

                            let rk = g2o.RobustKernelHuber()
                            e.setRobustKernel(rk)
                            rk.setDelta(Double(thHuberMono))

                            optimizer.addEdge(e)
                            vpEdgesMono.append(e)
                            vpEdgeKFMono.append(pKFi)
                            vpMapPointEdgeMono.append(pMP)
                        }
                    }
                }
            }
        }

        optimizer.initializeOptimization()
        optimizer.computeActiveErrors()
        let err = Float(optimizer.activeRobustChi2())
        optimizer.optimize(opt_it) // Originally to 2
        let err_end = Float(optimizer.activeRobustChi2())
        if let f = pbStopFlag { optimizer.setForceStopFlag(f) }

        var vToErase: [(KeyFrame, MapPoint)] = []

        // Check inlier observations
        // Mono
        for i in 0..<vpEdgesMono.count {
            let e = vpEdgesMono[i]
            let pMP = vpMapPointEdgeMono[i]
            let bClose = pMP.mTrackDepth < 10.0

            if pMP.isBad() { continue }

            if (e.chi2() > Double(chi2Mono2) && !bClose) || (e.chi2() > Double(1.5 * chi2Mono2) && bClose)
                || !e.isDepthPositive() {
                let pKFi = vpEdgeKFMono[i]
                vToErase.append((pKFi, pMP))
            }
        }

        // Stereo
        for i in 0..<vpEdgesStereo.count {
            let e = vpEdgesStereo[i]
            let pMP = vpMapPointEdgeStereo[i]

            if pMP.isBad() { continue }

            if e.chi2() > Double(chi2Stereo2) {
                let pKFi = vpEdgeKFStereo[i]
                vToErase.append((pKFi, pMP))
            }
        }

        // Get Map Mutex and erase outliers
        pMap.mMutexMapUpdate.lock(); defer { pMap.mMutexMapUpdate.unlock() }

        // TODO (C++): some convergence problems have been detected here
        if (2 * err < err_end || err.isNaN || err_end.isNaN) && !bLarge { // bGN
            print("FAIL LOCAL-INERTIAL BA!!!!")
            return
        }

        if !vToErase.isEmpty {
            for i in 0..<vToErase.count {
                let pKFi = vToErase[i].0
                let pMPi = vToErase[i].1
                pKFi.EraseMapPointMatch(pMPi)
                pMPi.EraseObservation(pKFi)
            }
        }

        for lit in lFixedKeyFrames { lit.mnBAFixedForKF = 0 }

        // Recover optimized data
        // Local temporal Keyframes
        N = vpOptimizableKFs.count
        for i in 0..<N {
            let pKFi = vpOptimizableKFs[i]

            let VP = vertexPose(optimizer, pKFi.mnId)
            let Tcw = tcwOf(VP)
            pKFi.SetPose(Tcw)
            pKFi.mnBALocalForKF = 0

            if pKFi.bImu {
                let VV = vertexVelocity(optimizer, maxKFid + 3 * pKFi.mnId + 1)
                pKFi.SetVelocity(Vector3f(VV.estimate()))
                let VG = vertexGyroBias(optimizer, maxKFid + 3 * pKFi.mnId + 2)
                let VA = vertexAccBias(optimizer, maxKFid + 3 * pKFi.mnId + 3)
                pKFi.SetNewBias(imuBias(VG.estimate(), VA.estimate()))
            }
        }

        // Local visual KeyFrame
        for pKFi in lpOptVisKFs {
            let VP = vertexPose(optimizer, pKFi.mnId)
            let Tcw = tcwOf(VP)
            pKFi.SetPose(Tcw)
            pKFi.mnBALocalForKF = 0
        }

        // Points
        for pMP in lLocalMapPoints {
            let vPoint = vertexPoint(optimizer, pMP.mnId + iniMPid + 1)
            pMP.SetWorldPos(Vector3f(vPoint.estimate()))
            pMP.UpdateNormalAndDepth()
        }

        pMap.IncreaseChangeIndex()
    }

    /// MergeInertialBA(pCurrKF, pMergeKF, pbStopFlag, pMap, corrPoses)
    static func MergeInertialBA(_ pCurrKF: KeyFrame, _ pMergeKF: KeyFrame, _ pbStopFlag: BoolRef?, _ pMap: Map,
                                _ corrPoses: inout LoopClosing.KeyFrameAndPose) {
        let Nd = 6
        let maxKFid = pCurrKF.mnId

        var vpOptimizableKFs: [KeyFrame] = []

        // For cov KFS, inertial parameters are not optimized
        let maxCovKF = 30
        var vpOptimizableCovKFs: [KeyFrame] = []

        // Add sliding window for current KF
        vpOptimizableKFs.append(pCurrKF)
        pCurrKF.mnBALocalForKF = pCurrKF.mnId
        var iNd = 1
        while iNd < Nd {
            if let prev = vpOptimizableKFs.last!.mPrevKF {
                vpOptimizableKFs.append(prev)
                vpOptimizableKFs.last!.mnBALocalForKF = pCurrKF.mnId
            } else {
                break
            }
            iNd += 1
        }

        var lFixedKeyFrames: [KeyFrame] = []
        if let prevOfBack = vpOptimizableKFs.last!.mPrevKF {
            vpOptimizableCovKFs.append(prevOfBack)
            prevOfBack.mnBALocalForKF = pCurrKF.mnId
        } else {
            vpOptimizableCovKFs.append(vpOptimizableKFs.last!)
            vpOptimizableKFs.removeLast()
        }

        // Add temporal neighbours to merge KF (previous and next KFs)
        vpOptimizableKFs.append(pMergeKF)
        pMergeKF.mnBALocalForKF = pCurrKF.mnId

        // Previous KFs
        iNd = 1
        while iNd < (Nd / 2) {
            if let prev = vpOptimizableKFs.last!.mPrevKF {
                vpOptimizableKFs.append(prev)
                vpOptimizableKFs.last!.mnBALocalForKF = pCurrKF.mnId
            } else {
                break
            }
            iNd += 1
        }

        // We fix just once the old map
        if let prevOfBack = vpOptimizableKFs.last!.mPrevKF {
            lFixedKeyFrames.append(prevOfBack)
            prevOfBack.mnBAFixedForKF = pCurrKF.mnId
        } else {
            vpOptimizableKFs.last!.mnBALocalForKF = 0
            vpOptimizableKFs.last!.mnBAFixedForKF = pCurrKF.mnId
            lFixedKeyFrames.append(vpOptimizableKFs.last!)
            vpOptimizableKFs.removeLast()
        }

        // Next KFs
        if let next = pMergeKF.mNextKF {
            vpOptimizableKFs.append(next)
            vpOptimizableKFs.last!.mnBALocalForKF = pCurrKF.mnId
        }

        while vpOptimizableKFs.count < (2 * Nd) {
            if let next = vpOptimizableKFs.last!.mNextKF {
                vpOptimizableKFs.append(next)
                vpOptimizableKFs.last!.mnBALocalForKF = pCurrKF.mnId
            } else {
                break
            }
        }

        var N = vpOptimizableKFs.count

        // Optimizable points seen by optimizable keyframes
        var lLocalMapPoints: [MapPoint] = []
        var mLocalObs = RefMap<MapPoint, Int>()
        for i in 0..<N {
            let vpMPs = vpOptimizableKFs[i].GetMapPointMatches()
            for vit in vpMPs {
                // Using mnBALocalForKF we avoid redundance here, one MP can not be added several times to lLocalMapPoints
                if let pMP = vit {
                    if !pMP.isBad() {
                        if pMP.mnBALocalForKF != pCurrKF.mnId {
                            mLocalObs[pMP] = 1
                            lLocalMapPoints.append(pMP)
                            pMP.mnBALocalForKF = pCurrKF.mnId
                        } else {
                            mLocalObs[pMP, default: 0] += 1
                        }
                    }
                }
            }
        }

        // std::map<MapPoint*,int> in address order (here mnId order), then std::sort by value
        var pairs: [(MapPoint, Int)] = []
        pairs.reserveCapacity(mLocalObs.count)
        for itr in mLocalObs { pairs.append((itr.key, itr.value)) }
        libcxxSort(&pairs) { $0.1 < $1.1 } // sortByVal

        // Fixed Keyframes. Keyframes that see Local MapPoints but that are not Local Keyframes
        var iPair = 0
        for lit in pairs {
            let observations = lit.0.GetObservations()
            if iPair >= maxCovKF { break }
            for mit in observations {
                let pKFi = mit.key

                if pKFi.mnBALocalForKF != pCurrKF.mnId && pKFi.mnBAFixedForKF != pCurrKF.mnId { // If optimizable or already included...
                    pKFi.mnBALocalForKF = pCurrKF.mnId
                    if !pKFi.isBad() {
                        vpOptimizableCovKFs.append(pKFi)
                        break
                    }
                }
            }
            iPair += 1
        }

        let optimizer = makeLevenbergOptimizer(1e3)
        optimizer.setVerbose(false)

        // Set Local KeyFrame vertices
        N = vpOptimizableKFs.count
        for i in 0..<N {
            let pKFi = vpOptimizableKFs[i]

            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            VP.setFixed(false)
            optimizer.addVertex(VP)

            if pKFi.bImu {
                let VV = VertexVelocity(pKFi)
                VV.setId(maxKFid + 3 * pKFi.mnId + 1)
                VV.setFixed(false)
                optimizer.addVertex(VV)
                let VG = VertexGyroBias(pKFi)
                VG.setId(maxKFid + 3 * pKFi.mnId + 2)
                VG.setFixed(false)
                optimizer.addVertex(VG)
                let VA = VertexAccBias(pKFi)
                VA.setId(maxKFid + 3 * pKFi.mnId + 3)
                VA.setFixed(false)
                optimizer.addVertex(VA)
            }
        }

        // Set Local cov keyframes vertices
        let Ncov = vpOptimizableCovKFs.count
        for i in 0..<Ncov {
            let pKFi = vpOptimizableCovKFs[i]

            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            VP.setFixed(false)
            optimizer.addVertex(VP)

            if pKFi.bImu {
                let VV = VertexVelocity(pKFi)
                VV.setId(maxKFid + 3 * pKFi.mnId + 1)
                VV.setFixed(false)
                optimizer.addVertex(VV)
                let VG = VertexGyroBias(pKFi)
                VG.setId(maxKFid + 3 * pKFi.mnId + 2)
                VG.setFixed(false)
                optimizer.addVertex(VG)
                let VA = VertexAccBias(pKFi)
                VA.setId(maxKFid + 3 * pKFi.mnId + 3)
                VA.setFixed(false)
                optimizer.addVertex(VA)
            }
        }

        // Set Fixed KeyFrame vertices
        for pKFi in lFixedKeyFrames {
            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            VP.setFixed(true)
            optimizer.addVertex(VP)

            if pKFi.bImu {
                let VV = VertexVelocity(pKFi)
                VV.setId(maxKFid + 3 * pKFi.mnId + 1)
                VV.setFixed(true)
                optimizer.addVertex(VV)
                let VG = VertexGyroBias(pKFi)
                VG.setId(maxKFid + 3 * pKFi.mnId + 2)
                VG.setFixed(true)
                optimizer.addVertex(VG)
                let VA = VertexAccBias(pKFi)
                VA.setId(maxKFid + 3 * pKFi.mnId + 3)
                VA.setFixed(true)
                optimizer.addVertex(VA)
            }
        }

        // Create intertial constraints
        for i in 0..<N {
            let pKFi = vpOptimizableKFs[i]

            guard let pPrev = pKFi.mPrevKF else {
                Verbose.PrintMess("NOT INERTIAL LINK TO PREVIOUS FRAME!!!!", .VERBOSITY_NORMAL)
                continue
            }
            if pKFi.bImu && pPrev.bImu, let pInt = pKFi.mpImuPreintegrated {
                pInt.SetNewBias(pPrev.GetImuBias())
                let VP1 = optimizer.vertex(pPrev.mnId)
                let VV1 = optimizer.vertex(maxKFid + 3 * pPrev.mnId + 1)
                let VG1 = optimizer.vertex(maxKFid + 3 * pPrev.mnId + 2)
                let VA1 = optimizer.vertex(maxKFid + 3 * pPrev.mnId + 3)
                let VP2 = optimizer.vertex(pKFi.mnId)
                let VV2 = optimizer.vertex(maxKFid + 3 * pKFi.mnId + 1)
                let VG2 = optimizer.vertex(maxKFid + 3 * pKFi.mnId + 2)
                let VA2 = optimizer.vertex(maxKFid + 3 * pKFi.mnId + 3)

                if VP1 == nil || VV1 == nil || VG1 == nil || VA1 == nil || VP2 == nil || VV2 == nil
                    || VG2 == nil || VA2 == nil {
                    print("Error")
                    continue
                }

                let vei = EdgeInertial(pInt)

                vei.setVertex(0, VP1!)
                vei.setVertex(1, VV1!)
                vei.setVertex(2, VG1!)
                vei.setVertex(3, VA1!)
                vei.setVertex(4, VP2!)
                vei.setVertex(5, VV2!)

                // TODO Uncomment
                let rki = g2o.RobustKernelHuber()
                vei.setRobustKernel(rki)
                rki.setDelta(sqrt(16.92))
                optimizer.addEdge(vei)

                let vegr = EdgeGyroRW()
                vegr.setVertex(0, VG1!)
                vegr.setVertex(1, VG2!)
                let InfoG = covBlockInverse(pInt, 9)
                vegr.setInformation(InfoG)
                optimizer.addEdge(vegr)

                let vear = EdgeAccRW()
                vear.setVertex(0, VA1!)
                vear.setVertex(1, VA2!)
                let InfoA = covBlockInverse(pInt, 12)
                vear.setInformation(InfoA)
                optimizer.addEdge(vear)
            } else {
                print("ERROR building inertial edge")
            }
        }

        // Set MapPoint vertices
        // Mono
        var vpEdgesMono: [EdgeMono] = []
        var vpEdgeKFMono: [KeyFrame] = []
        var vpMapPointEdgeMono: [MapPoint] = []

        // Stereo
        var vpEdgesStereo: [EdgeStereo] = []
        var vpEdgeKFStereo: [KeyFrame] = []
        var vpMapPointEdgeStereo: [MapPoint] = []

        let thHuberMono = Float(sqrt(5.991))
        let chi2Mono2: Float = 5.991
        let thHuberStereo = Float(sqrt(7.815))
        let chi2Stereo2: Float = 7.815

        let iniMPid = maxKFid * 5

        for pMP in lLocalMapPoints {
            let vPoint = g2o.VertexSBAPointXYZ()
            vPoint.setEstimate(Vector3d(pMP.GetWorldPos()))

            let id = pMP.mnId + iniMPid + 1
            vPoint.setId(id)
            vPoint.setMarginalized(true)
            optimizer.addVertex(vPoint)

            let observations = pMP.GetObservations()

            // Create visual constraints
            for mit in observations {
                let pKFi = mit.key

                if (pKFi.mnBALocalForKF != pCurrKF.mnId) && (pKFi.mnBAFixedForKF != pCurrKF.mnId) { continue }

                if pKFi.mnId > maxKFid { continue }

                if optimizer.vertex(id) == nil || optimizer.vertex(pKFi.mnId) == nil { continue }

                if !pKFi.isBad() {
                    // leftIndex == -1 (a point seen only by the right camera of a two-camera keyframe): the C++
                    // indexes mvKeysUn / mvuRight with (size_t)-1, undefined behaviour; the port skips it.
                    if mit.value.0 == -1 { continue }
                    let kpUn = pKFi.mvKeysUn[mit.value.0]

                    if pKFi.mvuRight[mit.value.0] < 0 { // Monocular observation
                        let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                        let e = EdgeMono()
                        e.setVertex(0, optimizer.vertex(id)!)
                        e.setVertex(1, optimizer.vertex(pKFi.mnId)!)
                        e.setMeasurement(obs)
                        let invSigma2 = pKFi.mvInvLevelSigma2[kpUn.octave]
                        e.setInformation(identity2d(times: Double(invSigma2)))

                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuberMono))
                        optimizer.addEdge(e)
                        vpEdgesMono.append(e)
                        vpEdgeKFMono.append(pKFi)
                        vpMapPointEdgeMono.append(pMP)
                    }
                    else { // stereo observation
                        let kp_ur = pKFi.mvuRight[mit.value.0]
                        let obs = Vector3d(Double(kpUn.x), Double(kpUn.y), Double(kp_ur))

                        let e = EdgeStereo()

                        e.setVertex(0, optimizer.vertex(id)!)
                        e.setVertex(1, optimizer.vertex(pKFi.mnId)!)
                        e.setMeasurement(obs)
                        let invSigma2 = pKFi.mvInvLevelSigma2[kpUn.octave]
                        e.setInformation(identity3d(times: Double(invSigma2)))

                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuberStereo))

                        optimizer.addEdge(e)
                        vpEdgesStereo.append(e)
                        vpEdgeKFStereo.append(pKFi)
                        vpMapPointEdgeStereo.append(pMP)
                    }
                }
            }
        }

        if let f = pbStopFlag { optimizer.setForceStopFlag(f) }

        if let f = pbStopFlag {
            if f.value { return }
        }

        optimizer.initializeOptimization()
        optimizer.optimize(8)

        var vToErase: [(KeyFrame, MapPoint)] = []

        // Check inlier observations
        // Mono
        for i in 0..<vpEdgesMono.count {
            let e = vpEdgesMono[i]
            let pMP = vpMapPointEdgeMono[i]

            if pMP.isBad() { continue }

            if e.chi2() > Double(chi2Mono2) {
                let pKFi = vpEdgeKFMono[i]
                vToErase.append((pKFi, pMP))
            }
        }

        // Stereo
        for i in 0..<vpEdgesStereo.count {
            let e = vpEdgesStereo[i]
            let pMP = vpMapPointEdgeStereo[i]

            if pMP.isBad() { continue }

            if e.chi2() > Double(chi2Stereo2) {
                let pKFi = vpEdgeKFStereo[i]
                vToErase.append((pKFi, pMP))
            }
        }

        // Get Map Mutex and erase outliers
        pMap.mMutexMapUpdate.lock(); defer { pMap.mMutexMapUpdate.unlock() }
        // Erase outliers
        if !vToErase.isEmpty {
            for i in 0..<vToErase.count {
                let pKFi = vToErase[i].0
                let pMPi = vToErase[i].1
                pKFi.EraseMapPointMatch(pMPi)
                pMPi.EraseObservation(pKFi)
            }
        }

        // Recover optimized data
        // Keyframes
        for i in 0..<N {
            let pKFi = vpOptimizableKFs[i]

            let VP = vertexPose(optimizer, pKFi.mnId)
            let Tcw = tcwOf(VP)
            pKFi.SetPose(Tcw)

            let Tiw = pKFi.GetPose().toDouble()
            let g2oSiw = g2o.Sim3(Tiw.unit_quaternion(), Tiw.translation(), 1.0)
            corrPoses[pKFi] = g2oSiw

            if pKFi.bImu {
                let VV = vertexVelocity(optimizer, maxKFid + 3 * pKFi.mnId + 1)
                pKFi.SetVelocity(Vector3f(VV.estimate()))
                let VG = vertexGyroBias(optimizer, maxKFid + 3 * pKFi.mnId + 2)
                let VA = vertexAccBias(optimizer, maxKFid + 3 * pKFi.mnId + 3)
                pKFi.SetNewBias(imuBias(VG.estimate(), VA.estimate()))
            }
        }

        for i in 0..<Ncov {
            let pKFi = vpOptimizableCovKFs[i]

            let VP = vertexPose(optimizer, pKFi.mnId)
            let Tcw = tcwOf(VP)
            pKFi.SetPose(Tcw)

            let Tiw = pKFi.GetPose().toDouble()
            let g2oSiw = g2o.Sim3(Tiw.unit_quaternion(), Tiw.translation(), 1.0)
            corrPoses[pKFi] = g2oSiw

            if pKFi.bImu {
                let VV = vertexVelocity(optimizer, maxKFid + 3 * pKFi.mnId + 1)
                pKFi.SetVelocity(Vector3f(VV.estimate()))
                let VG = vertexGyroBias(optimizer, maxKFid + 3 * pKFi.mnId + 2)
                let VA = vertexAccBias(optimizer, maxKFid + 3 * pKFi.mnId + 3)
                pKFi.SetNewBias(imuBias(VG.estimate(), VA.estimate()))
            }
        }

        // Points
        for pMP in lLocalMapPoints {
            let vPoint = vertexPoint(optimizer, pMP.mnId + iniMPid + 1)
            pMP.SetWorldPos(Vector3f(vPoint.estimate()))
            pMP.UpdateNormalAndDepth()
        }

        pMap.IncreaseChangeIndex()
    }

    /// Marginalize(H, start, end): Schur complement of the block [start, end].
    static func Marginalize(_ H: MatrixXd, _ start: Int, _ end: Int) -> MatrixXd {
        // Goal
        // a  | ab | ac       a*  | 0 | ac*
        // ba | b  | bc  -->  0   | 0 | 0
        // ca | cb | c        ca* | 0 | c*

        // Size of block before block to marginalize
        let a = start
        // Size of block to marginalize
        let b = end - start + 1
        // Size of block after block to marginalize
        let c = H.cols - (end + 1)

        // Reorder as follows:
        // a  | ab | ac       a  | ac | ab
        // ba | b  | bc  -->  ca | c  | cb
        // ca | cb | c        ba | bc | b

        var Hn = MatrixXd(H.rows, H.cols)
        if a > 0 {
            Hn.setBlock(0, 0, H.block(0, 0, a, a))
            Hn.setBlock(0, a + c, H.block(0, a, a, b))
            Hn.setBlock(a + c, 0, H.block(a, 0, b, a))
        }
        if a > 0 && c > 0 {
            Hn.setBlock(0, a, H.block(0, a + b, a, c))
            Hn.setBlock(a, 0, H.block(a + b, 0, c, a))
        }
        if c > 0 {
            Hn.setBlock(a, a, H.block(a + b, a + b, c, c))
            Hn.setBlock(a, a + c, H.block(a + b, a, c, b))
            Hn.setBlock(a + c, a, H.block(a, a + b, b, c))
        }
        Hn.setBlock(a + c, a + c, H.block(a, a, b, b))

        // Perform marginalization (Schur complement)
        // Eigen::JacobiSVD<Eigen::MatrixXd> svd(Hb, ComputeThinU | ComputeThinV): Hb is square, so thin
        // U and V are the full ones; eigenJacobiSVD is Eigen's algorithm operation by operation.
        let svd = eigenJacobiSVD(Hn.block(a + c, a + c, b, b).data, b, b, computeU: true)
        var singularValues_inv = svd.singularValues
        for i in 0..<b {
            if singularValues_inv[i] > 1e-6 {
                singularValues_inv[i] = 1.0 / singularValues_inv[i]
            } else {
                singularValues_inv[i] = 0
            }
        }
        // svd.matrixV()*singularValues_inv.asDiagonal()*svd.matrixU().transpose(): the diagonal product
        // V(i,j) * s(j) is evaluated first, then the GEMM with U^T
        var VD = MatrixXd(b, b)
        for j in 0..<b { for i in 0..<b { VD.data[j * b + i] = svd.V[j * b + i] * singularValues_inv[j] } }
        var U = MatrixXd(b, b)
        U.data = svd.U
        let invHb = VD * U.transpose()
        let n = a + c
        let Hab = Hn.block(0, n, n, b)
        let Hba = Hn.block(n, 0, b, n)
        // Eigen evaluates dst = A - P*Q*R as dst = A; dst -= (P*Q)*R (the product is subtracted by the GEMM
        // with alpha = -1, fma(acc, -1, A) = A - acc), which is the subtraction below.
        Hn.setBlock(0, 0, Hn.block(0, 0, n, n) - ((Hab * invHb) * Hba))
        Hn.setBlock(n, n, MatrixXd(b, b))
        Hn.setBlock(0, n, MatrixXd(n, b))
        Hn.setBlock(n, 0, MatrixXd(b, n))

        // Inverse reorder
        // a*  | ac* | 0       a*  | 0 | ac*
        // ca* | c*  | 0  -->  0   | 0 | 0
        // 0   | 0   | 0       ca* | 0 | c*
        var res = MatrixXd(H.rows, H.cols)
        if a > 0 {
            res.setBlock(0, 0, Hn.block(0, 0, a, a))
            res.setBlock(0, a, Hn.block(0, a + c, a, b))
            res.setBlock(a, 0, Hn.block(a + c, 0, b, a))
        }
        if a > 0 && c > 0 {
            res.setBlock(0, a + b, Hn.block(0, a, a, c))
            res.setBlock(a + b, 0, Hn.block(a, 0, c, a))
        }
        if c > 0 {
            res.setBlock(a + b, a + b, Hn.block(a, a, c, c))
            res.setBlock(a + b, a, Hn.block(a, a + c, c, b))
            res.setBlock(a, a + b, Hn.block(a + c, a, b, c))
        }

        res.setBlock(a, a, Hn.block(a + c, a + c, b, b))

        return res
    }

    /// InertialOptimization(pMap, Rwg, scale, bg, ba, bMono, covInertial, bFixedVel, bGauss, priorG, priorA)
    /// (covInertial and bGauss are not used in this copy of the C++).
    static func InertialOptimization(_ pMap: Map, _ Rwg: inout Matrix3d, _ scale: inout Double, _ bg: inout Vector3d,
                                     _ ba: inout Vector3d, _ bMono: Bool, _ covInertial: inout MatrixXd,
                                     _ bFixedVel: Bool = false, _ bGauss: Bool = false, _ priorG: Float = 1e2,
                                     _ priorA: Float = 1e6) {
        let its = 200
        let maxKFid = pMap.GetMaxKFid()
        let vpKFs = pMap.GetAllKeyFrames()

        // Setup optimizer
        let optimizer = makeLevenbergOptimizer(priorG != 0.0 ? 1e3 : nil)

        // Set KeyFrame vertices (fixed poses and optimizable velocities)
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]
            if pKFi.mnId > maxKFid { continue }
            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            VP.setFixed(true)
            optimizer.addVertex(VP)

            let VV = VertexVelocity(pKFi)
            VV.setId(maxKFid + pKFi.mnId + 1)
            if bFixedVel {
                VV.setFixed(true)
            } else {
                VV.setFixed(false)
            }

            optimizer.addVertex(VV)
        }

        // Biases
        let VG = VertexGyroBias(vpKFs.first!)
        VG.setId(maxKFid * 2 + 2)
        if bFixedVel {
            VG.setFixed(true)
        } else {
            VG.setFixed(false)
        }
        optimizer.addVertex(VG)
        let VA = VertexAccBias(vpKFs.first!)
        VA.setId(maxKFid * 2 + 3)
        if bFixedVel {
            VA.setFixed(true)
        } else {
            VA.setFixed(false)
        }

        optimizer.addVertex(VA)
        // prior acc bias
        let bprior = Vector3f(repeating: 0)

        let epa = EdgePriorAcc(bprior)
        epa.setVertex(0, VA)
        let infoPriorA = Double(priorA)
        epa.setInformation(identity3d(times: infoPriorA))
        optimizer.addEdge(epa)
        let epg = EdgePriorGyro(bprior)
        epg.setVertex(0, VG)
        let infoPriorG = Double(priorG)
        epg.setInformation(identity3d(times: infoPriorG))
        optimizer.addEdge(epg)

        // Gravity and scale
        let VGDir = VertexGDir(Rwg)
        VGDir.setId(maxKFid * 2 + 4)
        VGDir.setFixed(false)
        optimizer.addVertex(VGDir)
        let VS = VertexScale(scale)
        VS.setId(maxKFid * 2 + 5)
        VS.setFixed(!bMono) // Fixed for stereo case
        optimizer.addVertex(VS)

        // Graph edges
        // IMU links with gravity and scale
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]

            if let pPrev = pKFi.mPrevKF, pKFi.mnId <= maxKFid {
                if pKFi.isBad() || pPrev.mnId > maxKFid { continue }
                if pKFi.mpImuPreintegrated == nil { print("Not preintegrated measurement") }

                pKFi.mpImuPreintegrated!.SetNewBias(pPrev.GetImuBias())
                let VP1 = optimizer.vertex(pPrev.mnId)
                let VV1 = optimizer.vertex(maxKFid + pPrev.mnId + 1)
                let VP2 = optimizer.vertex(pKFi.mnId)
                let VV2 = optimizer.vertex(maxKFid + pKFi.mnId + 1)
                let VGv = optimizer.vertex(maxKFid * 2 + 2)
                let VAv = optimizer.vertex(maxKFid * 2 + 3)
                let VGDirv = optimizer.vertex(maxKFid * 2 + 4)
                let VSv = optimizer.vertex(maxKFid * 2 + 5)
                if VP1 == nil || VV1 == nil || VGv == nil || VAv == nil || VP2 == nil || VV2 == nil
                    || VGDirv == nil || VSv == nil {
                    print("Error")
                    continue
                }
                let ei = EdgeInertialGS(pKFi.mpImuPreintegrated!)
                ei.setVertex(0, VP1!)
                ei.setVertex(1, VV1!)
                ei.setVertex(2, VGv!)
                ei.setVertex(3, VAv!)
                ei.setVertex(4, VP2!)
                ei.setVertex(5, VV2!)
                ei.setVertex(6, VGDirv!)
                ei.setVertex(7, VSv!)

                optimizer.addEdge(ei)
            }
        }

        // Compute error for different scales
        optimizer.setVerbose(false)
        optimizer.initializeOptimization()
        optimizer.optimize(its)

        scale = VS.estimate()

        // Recover optimized data
        // Biases
        let VGr = vertexGyroBias(optimizer, maxKFid * 2 + 2)
        let VAr = vertexAccBias(optimizer, maxKFid * 2 + 3)
        bg = VGr.estimate()
        ba = VAr.estimate()
        scale = VS.estimate()

        let b = imuBias(VGr.estimate(), VAr.estimate())
        Rwg = VGDir.estimate().Rwg

        // Keyframes velocities and biases
        let N = vpKFs.count
        for i in 0..<N {
            let pKFi = vpKFs[i]
            if pKFi.mnId > maxKFid { continue }

            let VV = vertexVelocity(optimizer, maxKFid + pKFi.mnId + 1)
            let Vw = VV.estimate() // Velocity is scaled after
            pKFi.SetVelocity(Vector3f(Vw))

            if Double(eigenNorm(pKFi.GetGyroBias() - Vector3f(bg))) > 0.01 {
                pKFi.SetNewBias(b)
                if let pInt = pKFi.mpImuPreintegrated {
                    pInt.Reintegrate()
                }
            } else {
                pKFi.SetNewBias(b)
            }
        }
    }

    /// InertialOptimization(pMap, bg, ba, priorG, priorA)
    static func InertialOptimization(_ pMap: Map, _ bg: inout Vector3d, _ ba: inout Vector3d, _ priorG: Float = 1e2,
                                     _ priorA: Float = 1e6) {
        let its = 200 // Check number of iterations
        let maxKFid = pMap.GetMaxKFid()
        let vpKFs = pMap.GetAllKeyFrames()

        // Setup optimizer
        let optimizer = makeLevenbergOptimizer(1e3)

        // Set KeyFrame vertices (fixed poses and optimizable velocities)
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]
            if pKFi.mnId > maxKFid { continue }
            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            VP.setFixed(true)
            optimizer.addVertex(VP)

            let VV = VertexVelocity(pKFi)
            VV.setId(maxKFid + pKFi.mnId + 1)
            VV.setFixed(false)

            optimizer.addVertex(VV)
        }

        // Biases
        let VG = VertexGyroBias(vpKFs.first!)
        VG.setId(maxKFid * 2 + 2)
        VG.setFixed(false)
        optimizer.addVertex(VG)

        let VA = VertexAccBias(vpKFs.first!)
        VA.setId(maxKFid * 2 + 3)
        VA.setFixed(false)

        optimizer.addVertex(VA)
        // prior acc bias
        let bprior = Vector3f(repeating: 0)

        let epa = EdgePriorAcc(bprior)
        epa.setVertex(0, VA)
        let infoPriorA = Double(priorA)
        epa.setInformation(identity3d(times: infoPriorA))
        optimizer.addEdge(epa)
        let epg = EdgePriorGyro(bprior)
        epg.setVertex(0, VG)
        let infoPriorG = Double(priorG)
        epg.setInformation(identity3d(times: infoPriorG))
        optimizer.addEdge(epg)

        // Gravity and scale
        let VGDir = VertexGDir(Matrix3d.identity)
        VGDir.setId(maxKFid * 2 + 4)
        VGDir.setFixed(true)
        optimizer.addVertex(VGDir)
        let VS = VertexScale(1.0)
        VS.setId(maxKFid * 2 + 5)
        VS.setFixed(true) // Fixed since scale is obtained from already well initialized map
        optimizer.addVertex(VS)

        // Graph edges
        // IMU links with gravity and scale
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]

            if let pPrev = pKFi.mPrevKF, pKFi.mnId <= maxKFid {
                if pKFi.isBad() || pPrev.mnId > maxKFid { continue }

                pKFi.mpImuPreintegrated!.SetNewBias(pPrev.GetImuBias())
                let VP1 = optimizer.vertex(pPrev.mnId)
                let VV1 = optimizer.vertex(maxKFid + pPrev.mnId + 1)
                let VP2 = optimizer.vertex(pKFi.mnId)
                let VV2 = optimizer.vertex(maxKFid + pKFi.mnId + 1)
                let VGv = optimizer.vertex(maxKFid * 2 + 2)
                let VAv = optimizer.vertex(maxKFid * 2 + 3)
                let VGDirv = optimizer.vertex(maxKFid * 2 + 4)
                let VSv = optimizer.vertex(maxKFid * 2 + 5)
                if VP1 == nil || VV1 == nil || VGv == nil || VAv == nil || VP2 == nil || VV2 == nil
                    || VGDirv == nil || VSv == nil {
                    print("Error")
                    continue
                }
                let ei = EdgeInertialGS(pKFi.mpImuPreintegrated!)
                ei.setVertex(0, VP1!)
                ei.setVertex(1, VV1!)
                ei.setVertex(2, VGv!)
                ei.setVertex(3, VAv!)
                ei.setVertex(4, VP2!)
                ei.setVertex(5, VV2!)
                ei.setVertex(6, VGDirv!)
                ei.setVertex(7, VSv!)

                optimizer.addEdge(ei)
            }
        }

        // Compute error for different scales
        optimizer.setVerbose(false)
        optimizer.initializeOptimization()
        optimizer.optimize(its)

        // Recover optimized data
        // Biases
        let VGr = vertexGyroBias(optimizer, maxKFid * 2 + 2)
        let VAr = vertexAccBias(optimizer, maxKFid * 2 + 3)
        bg = VGr.estimate()
        ba = VAr.estimate()

        let b = imuBias(VGr.estimate(), VAr.estimate())

        // Keyframes velocities and biases
        let N = vpKFs.count
        for i in 0..<N {
            let pKFi = vpKFs[i]
            if pKFi.mnId > maxKFid { continue }

            let VV = vertexVelocity(optimizer, maxKFid + pKFi.mnId + 1)
            let Vw = VV.estimate()
            pKFi.SetVelocity(Vector3f(Vw))

            if Double(eigenNorm(pKFi.GetGyroBias() - Vector3f(bg))) > 0.01 {
                pKFi.SetNewBias(b)
                if let pInt = pKFi.mpImuPreintegrated {
                    pInt.Reintegrate()
                }
            } else {
                pKFi.SetNewBias(b)
            }
        }
    }

    /// InertialOptimization(pMap, Rwg, scale)
    static func InertialOptimization(_ pMap: Map, _ Rwg: inout Matrix3d, _ scale: inout Double) {
        let its = 10
        let maxKFid = pMap.GetMaxKFid()
        let vpKFs = pMap.GetAllKeyFrames()

        // Setup optimizer
        let optimizer = g2o.SparseOptimizer()
        let linearSolver = g2o.LinearSolverEigen()
        let solver_ptr = g2o.BlockSolverX(linearSolver)
        let solver = g2o.OptimizationAlgorithmGaussNewton(solver_ptr)
        optimizer.setAlgorithm(solver)

        // Set KeyFrame vertices (all variables are fixed)
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]
            if pKFi.mnId > maxKFid { continue }
            let VP = VertexPose(pKFi)
            VP.setId(pKFi.mnId)
            VP.setFixed(true)
            optimizer.addVertex(VP)

            let VV = VertexVelocity(pKFi)
            VV.setId(maxKFid + 1 + pKFi.mnId)
            VV.setFixed(true)
            optimizer.addVertex(VV)

            // Vertex of fixed biases
            let VG = VertexGyroBias(vpKFs.first!)
            VG.setId(2 * (maxKFid + 1) + pKFi.mnId)
            VG.setFixed(true)
            optimizer.addVertex(VG)
            let VA = VertexAccBias(vpKFs.first!)
            VA.setId(3 * (maxKFid + 1) + pKFi.mnId)
            VA.setFixed(true)
            optimizer.addVertex(VA)
        }

        // Gravity and scale
        let VGDir = VertexGDir(Rwg)
        VGDir.setId(4 * (maxKFid + 1))
        VGDir.setFixed(false)
        optimizer.addVertex(VGDir)
        let VS = VertexScale(scale)
        VS.setId(4 * (maxKFid + 1) + 1)
        VS.setFixed(false)
        optimizer.addVertex(VS)

        // Graph edges
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]

            if let pPrev = pKFi.mPrevKF, pKFi.mnId <= maxKFid {
                if pKFi.isBad() || pPrev.mnId > maxKFid { continue }

                let VP1 = optimizer.vertex(pPrev.mnId)
                let VV1 = optimizer.vertex((maxKFid + 1) + pPrev.mnId)
                let VP2 = optimizer.vertex(pKFi.mnId)
                let VV2 = optimizer.vertex((maxKFid + 1) + pKFi.mnId)
                let VGv = optimizer.vertex(2 * (maxKFid + 1) + pPrev.mnId)
                let VAv = optimizer.vertex(3 * (maxKFid + 1) + pPrev.mnId)
                let VGDirv = optimizer.vertex(4 * (maxKFid + 1))
                let VSv = optimizer.vertex(4 * (maxKFid + 1) + 1)
                if VP1 == nil || VV1 == nil || VGv == nil || VAv == nil || VP2 == nil || VV2 == nil
                    || VGDirv == nil || VSv == nil {
                    print("Error: a vertex of the inertial optimization is missing")
                    continue
                }
                let ei = EdgeInertialGS(pKFi.mpImuPreintegrated!)
                ei.setVertex(0, VP1!)
                ei.setVertex(1, VV1!)
                ei.setVertex(2, VGv!)
                ei.setVertex(3, VAv!)
                ei.setVertex(4, VP2!)
                ei.setVertex(5, VV2!)
                ei.setVertex(6, VGDirv!)
                ei.setVertex(7, VSv!)
                let rk = g2o.RobustKernelHuber()
                ei.setRobustKernel(rk)
                rk.setDelta(1.0)
                optimizer.addEdge(ei)
            }
        }

        // Compute error for different scales
        optimizer.setVerbose(false)
        optimizer.initializeOptimization()
        optimizer.computeActiveErrors()
        _ = Float(optimizer.activeRobustChi2()) // err (unused in the C++)
        optimizer.optimize(its)
        optimizer.computeActiveErrors()
        _ = Float(optimizer.activeRobustChi2()) // err_end (unused in the C++)
        // Recover optimized data
        scale = VS.estimate()
        Rwg = VGDir.estimate().Rwg
    }

    /// The loop "Set MapPoint vertices" shared by PoseInertialOptimizationLastKeyFrame and
    /// PoseInertialOptimizationLastFrame (identical in the C++): one EdgeMonoOnlyPose per monocular
    /// observation (left camera, or the right camera of a two-camera frame with camera index 1), one
    /// EdgeStereoOnlyPose per stereo / RGB-D observation, vertex VP, all under MapPoint::mGlobalMutex.
    /// Returns (nInitialMonoCorrespondences, nInitialStereoCorrespondences).
    private static func addOnlyPoseEdges(_ pFrame: Frame, _ optimizer: g2o.SparseOptimizer, _ VP: VertexPose,
                                         _ vpEdgesMono: inout [EdgeMonoOnlyPose],
                                         _ vpEdgesStereo: inout [EdgeStereoOnlyPose],
                                         _ vnIndexEdgeMono: inout [Int],
                                         _ vnIndexEdgeStereo: inout [Int]) -> (Int, Int) {
        var nInitialMonoCorrespondences = 0
        var nInitialStereoCorrespondences = 0
        let N = pFrame.N
        let Nleft = pFrame.Nleft
        let bRight = (Nleft != -1)

        let thHuberMono = Float(sqrt(5.991))
        let thHuberStereo = Float(sqrt(7.815))

        MapPoint.mGlobalMutex.lock(); defer { MapPoint.mGlobalMutex.unlock() }

        for i in 0..<N {
            if let pMP = pFrame.mvpMapPoints[i] {
                // Left monocular observation
                if (!bRight && pFrame.mvuRight[i] < 0) || i < Nleft {
                    let kpUn: ORBKeyPoint
                    if i < Nleft { // pair left-right
                        kpUn = pFrame.mvKeys[i]
                    } else {
                        kpUn = pFrame.mvKeysUn[i]
                    }

                    nInitialMonoCorrespondences += 1
                    pFrame.mvbOutlier[i] = false

                    let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                    let e = EdgeMonoOnlyPose(pMP.GetWorldPos(), 0)

                    e.setVertex(0, VP)
                    e.setMeasurement(obs)

                    // Add here uncerteinty
                    let unc2 = pFrame.mpCamera!.uncertainty2(obs)

                    let invSigma2 = pFrame.mvInvLevelSigma2[kpUn.octave] / unc2
                    e.setInformation(identity2d(times: Double(invSigma2)))

                    let rk = g2o.RobustKernelHuber()
                    e.setRobustKernel(rk)
                    rk.setDelta(Double(thHuberMono))

                    optimizer.addEdge(e)

                    vpEdgesMono.append(e)
                    vnIndexEdgeMono.append(i)
                }
                // Stereo observation
                else if !bRight {
                    nInitialStereoCorrespondences += 1
                    pFrame.mvbOutlier[i] = false

                    let kpUn = pFrame.mvKeysUn[i]
                    let kp_ur = pFrame.mvuRight[i]
                    let obs = Vector3d(Double(kpUn.x), Double(kpUn.y), Double(kp_ur))

                    let e = EdgeStereoOnlyPose(pMP.GetWorldPos())

                    e.setVertex(0, VP)
                    e.setMeasurement(obs)

                    // Add here uncerteinty
                    let unc2 = pFrame.mpCamera!.uncertainty2(Vector2d(obs.x, obs.y))

                    let invSigma2 = pFrame.mvInvLevelSigma2[kpUn.octave] / unc2
                    e.setInformation(identity3d(times: Double(invSigma2)))

                    let rk = g2o.RobustKernelHuber()
                    e.setRobustKernel(rk)
                    rk.setDelta(Double(thHuberStereo))

                    optimizer.addEdge(e)

                    vpEdgesStereo.append(e)
                    vnIndexEdgeStereo.append(i)
                }

                // Right monocular observation
                if bRight && i >= Nleft {
                    nInitialMonoCorrespondences += 1
                    pFrame.mvbOutlier[i] = false

                    let kpUn = pFrame.mvKeysRight[i - Nleft]
                    let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                    let e = EdgeMonoOnlyPose(pMP.GetWorldPos(), 1)

                    e.setVertex(0, VP)
                    e.setMeasurement(obs)

                    // Add here uncerteinty
                    let unc2 = pFrame.mpCamera!.uncertainty2(obs)

                    let invSigma2 = pFrame.mvInvLevelSigma2[kpUn.octave] / unc2
                    e.setInformation(identity2d(times: Double(invSigma2)))

                    let rk = g2o.RobustKernelHuber()
                    e.setRobustKernel(rk)
                    rk.setDelta(Double(thHuberMono))

                    optimizer.addEdge(e)

                    vpEdgesMono.append(e)
                    vnIndexEdgeMono.append(i)
                }
            }
        }
        return (nInitialMonoCorrespondences, nInitialStereoCorrespondences)
    }

    /// The 4 x (initializeOptimization(0), optimize(10)) loop with the inlier / outlier
    /// classification, shared by both PoseInertialOptimization functions (the two C++ loops differ
    /// only in chi2Mono, whose values are passed in, and in the order of two statements that do not
    /// depend on each other). Returns (nBad, nInliers) of the last iteration.
    private static func poseInertialIterations(_ pFrame: Frame, _ optimizer: g2o.SparseOptimizer,
                                               _ vpEdgesMono: [EdgeMonoOnlyPose], _ vnIndexEdgeMono: [Int],
                                               _ vpEdgesStereo: [EdgeStereoOnlyPose], _ vnIndexEdgeStereo: [Int],
                                               _ chi2Mono: [Float]) -> (Int, Int) {
        let chi2Stereo: [Float] = [15.6, 9.8, 7.815, 7.815]
        let its = [10, 10, 10, 10]

        var nBad = 0
        var nBadMono = 0
        var nBadStereo = 0
        var nInliersMono = 0
        var nInliersStereo = 0
        var nInliers = 0
        for it in 0..<4 {
            optimizer.initializeOptimization(0)
            optimizer.optimize(its[it])

            nBad = 0
            nBadMono = 0
            nBadStereo = 0
            nInliers = 0
            nInliersMono = 0
            nInliersStereo = 0
            let chi2close = Float(1.5 * Double(chi2Mono[it]))

            // For monocular observations
            for i in 0..<vpEdgesMono.count {
                let e = vpEdgesMono[i]

                let idx = vnIndexEdgeMono[i]

                if pFrame.mvbOutlier[idx] {
                    e.computeError()
                }

                let chi2 = Float(e.chi2())
                let bClose = pFrame.mvpMapPoints[idx]!.mTrackDepth < 10.0

                if (chi2 > chi2Mono[it] && !bClose) || (bClose && chi2 > chi2close) || !e.isDepthPositive() {
                    pFrame.mvbOutlier[idx] = true
                    e.setLevel(1)
                    nBadMono += 1
                } else {
                    pFrame.mvbOutlier[idx] = false
                    e.setLevel(0)
                    nInliersMono += 1
                }

                if it == 2 {
                    e.setRobustKernel(nil)
                }
            }

            // For stereo observations
            for i in 0..<vpEdgesStereo.count {
                let e = vpEdgesStereo[i]

                let idx = vnIndexEdgeStereo[i]

                if pFrame.mvbOutlier[idx] {
                    e.computeError()
                }

                let chi2 = Float(e.chi2())

                if chi2 > chi2Stereo[it] {
                    pFrame.mvbOutlier[idx] = true
                    e.setLevel(1) // not included in next optimization
                    nBadStereo += 1
                } else {
                    pFrame.mvbOutlier[idx] = false
                    e.setLevel(0)
                    nInliersStereo += 1
                }

                if it == 2 {
                    e.setRobustKernel(nil)
                }
            }

            nInliers = nInliersMono + nInliersStereo
            nBad = nBadMono + nBadStereo

            if optimizer.edges().count < 10 {
                break
            }
        }
        return (nBad, nInliers)
    }

    /// "If not too much tracks, recover not too bad points" (both PoseInertialOptimization functions):
    /// returns the new nBad.
    private static func recoverNotTooBadPoints(_ pFrame: Frame,
                                               _ vpEdgesMono: [EdgeMonoOnlyPose], _ vnIndexEdgeMono: [Int],
                                               _ vpEdgesStereo: [EdgeStereoOnlyPose], _ vnIndexEdgeStereo: [Int]) -> Int {
        var nBad = 0
        let chi2MonoOut: Float = 18.0
        let chi2StereoOut: Float = 24.0
        for i in 0..<vnIndexEdgeMono.count {
            let idx = vnIndexEdgeMono[i]
            let e1 = vpEdgesMono[i]
            e1.computeError()
            if e1.chi2() < Double(chi2MonoOut) {
                pFrame.mvbOutlier[idx] = false
            } else {
                nBad += 1
            }
        }
        for i in 0..<vnIndexEdgeStereo.count {
            let idx = vnIndexEdgeStereo[i]
            let e2 = vpEdgesStereo[i]
            e2.computeError()
            if e2.chi2() < Double(chi2StereoOut) {
                pFrame.mvbOutlier[idx] = false
            } else {
                nBad += 1
            }
        }
        return nBad
    }

    /// PoseInertialOptimizationLastKeyFrame(pFrame, bRecInit): inliers.
    static func PoseInertialOptimizationLastKeyFrame(_ pFrame: Frame, _ bRecInit: Bool = false) -> Int {
        let optimizer = g2o.SparseOptimizer()
        let linearSolver = g2o.LinearSolverDense()
        let solver_ptr = g2o.BlockSolverX(linearSolver)
        let solver = g2o.OptimizationAlgorithmGaussNewton(solver_ptr)
        optimizer.setVerbose(false)
        optimizer.setAlgorithm(solver)

        var nInitialMonoCorrespondences = 0
        var nInitialStereoCorrespondences = 0
        var nInitialCorrespondences = 0

        // Set Frame vertex
        let VP = VertexPose(pFrame)
        VP.setId(0)
        VP.setFixed(false)
        optimizer.addVertex(VP)
        let VV = VertexVelocity(pFrame)
        VV.setId(1)
        VV.setFixed(false)
        optimizer.addVertex(VV)
        let VG = VertexGyroBias(pFrame)
        VG.setId(2)
        VG.setFixed(false)
        optimizer.addVertex(VG)
        let VA = VertexAccBias(pFrame)
        VA.setId(3)
        VA.setFixed(false)
        optimizer.addVertex(VA)

        // Set MapPoint vertices
        var vpEdgesMono: [EdgeMonoOnlyPose] = []
        var vpEdgesStereo: [EdgeStereoOnlyPose] = []
        var vnIndexEdgeMono: [Int] = []
        var vnIndexEdgeStereo: [Int] = []

        (nInitialMonoCorrespondences, nInitialStereoCorrespondences) =
            addOnlyPoseEdges(pFrame, optimizer, VP, &vpEdgesMono, &vpEdgesStereo, &vnIndexEdgeMono, &vnIndexEdgeStereo)
        nInitialCorrespondences = nInitialMonoCorrespondences + nInitialStereoCorrespondences

        let pKF = pFrame.mpLastKeyFrame!
        let VPk = VertexPose(pKF)
        VPk.setId(4)
        VPk.setFixed(true)
        optimizer.addVertex(VPk)
        let VVk = VertexVelocity(pKF)
        VVk.setId(5)
        VVk.setFixed(true)
        optimizer.addVertex(VVk)
        let VGk = VertexGyroBias(pKF)
        VGk.setId(6)
        VGk.setFixed(true)
        optimizer.addVertex(VGk)
        let VAk = VertexAccBias(pKF)
        VAk.setId(7)
        VAk.setFixed(true)
        optimizer.addVertex(VAk)

        let ei = EdgeInertial(pFrame.mpImuPreintegrated!)

        ei.setVertex(0, VPk)
        ei.setVertex(1, VVk)
        ei.setVertex(2, VGk)
        ei.setVertex(3, VAk)
        ei.setVertex(4, VP)
        ei.setVertex(5, VV)
        optimizer.addEdge(ei)

        let egr = EdgeGyroRW()
        egr.setVertex(0, VGk)
        egr.setVertex(1, VG)
        let InfoG = covBlockInverse(pFrame.mpImuPreintegrated!, 9)
        egr.setInformation(InfoG)
        optimizer.addEdge(egr)

        let ear = EdgeAccRW()
        ear.setVertex(0, VAk)
        ear.setVertex(1, VA)
        let InfoA = covBlockInverse(pFrame.mpImuPreintegrated!, 12)
        ear.setInformation(InfoA)
        optimizer.addEdge(ear)

        // We perform 4 optimizations, after each optimization we classify observation as inlier/outlier
        // At the next optimization, outliers are not included, but at the end they can be classified as inliers again.
        let chi2Mono: [Float] = [12, 7.5, 5.991, 5.991]

        var (nBad, nInliers) = poseInertialIterations(pFrame, optimizer, vpEdgesMono, vnIndexEdgeMono,
                                                      vpEdgesStereo, vnIndexEdgeStereo, chi2Mono)

        // If not too much tracks, recover not too bad points
        if nInliers < 30 && !bRecInit {
            nBad = recoverNotTooBadPoints(pFrame, vpEdgesMono, vnIndexEdgeMono, vpEdgesStereo, vnIndexEdgeStereo)
        }

        // Recover optimized pose, velocity and biases
        pFrame.SetImuPoseVelocity(VP.estimate().Rwb.toFloat(), Vector3f(VP.estimate().twb), Vector3f(VV.estimate()))
        pFrame.mImuBias = imuBias(VG.estimate(), VA.estimate())

        // Recover Hessian, marginalize keyFframe states and generate new prior for frame
        var H = MatrixXd(15, 15)

        addBlock(&H, 0, 0, ei.GetHessian2())
        addBlock(&H, 9, 9, MatrixXd(egr.GetHessian2()))
        addBlock(&H, 12, 12, MatrixXd(ear.GetHessian2()))

        for i in 0..<vpEdgesMono.count {
            let e = vpEdgesMono[i]

            let idx = vnIndexEdgeMono[i]

            if !pFrame.mvbOutlier[idx] {
                addBlock(&H, 0, 0, e.GetHessian())
            }
        }

        for i in 0..<vpEdgesStereo.count {
            let e = vpEdgesStereo[i]

            let idx = vnIndexEdgeStereo[i]

            if !pFrame.mvbOutlier[idx] {
                addBlock(&H, 0, 0, e.GetHessian())
            }
        }

        pFrame.mpcpi = ConstraintPoseImu(VP.estimate().Rwb, VP.estimate().twb, VV.estimate(), VG.estimate(),
                                         VA.estimate(), H)

        return nInitialCorrespondences - nBad
    }

    /// PoseInertialOptimizationLastFrame(pFrame, bRecInit): inliers.
    static func PoseInertialOptimizationLastFrame(_ pFrame: Frame, _ bRecInit: Bool = false) -> Int {
        let optimizer = g2o.SparseOptimizer()
        let linearSolver = g2o.LinearSolverDense()
        let solver_ptr = g2o.BlockSolverX(linearSolver)
        let solver = g2o.OptimizationAlgorithmGaussNewton(solver_ptr)
        optimizer.setAlgorithm(solver)
        optimizer.setVerbose(false)

        var nInitialMonoCorrespondences = 0
        var nInitialStereoCorrespondences = 0
        var nInitialCorrespondences = 0

        // Set Current Frame vertex
        let VP = VertexPose(pFrame)
        VP.setId(0)
        VP.setFixed(false)
        optimizer.addVertex(VP)
        let VV = VertexVelocity(pFrame)
        VV.setId(1)
        VV.setFixed(false)
        optimizer.addVertex(VV)
        let VG = VertexGyroBias(pFrame)
        VG.setId(2)
        VG.setFixed(false)
        optimizer.addVertex(VG)
        let VA = VertexAccBias(pFrame)
        VA.setId(3)
        VA.setFixed(false)
        optimizer.addVertex(VA)

        // Set MapPoint vertices
        var vpEdgesMono: [EdgeMonoOnlyPose] = []
        var vpEdgesStereo: [EdgeStereoOnlyPose] = []
        var vnIndexEdgeMono: [Int] = []
        var vnIndexEdgeStereo: [Int] = []

        (nInitialMonoCorrespondences, nInitialStereoCorrespondences) =
            addOnlyPoseEdges(pFrame, optimizer, VP, &vpEdgesMono, &vpEdgesStereo, &vnIndexEdgeMono, &vnIndexEdgeStereo)
        nInitialCorrespondences = nInitialMonoCorrespondences + nInitialStereoCorrespondences

        // Set Previous Frame Vertex
        let pFp = pFrame.mpPrevFrame!

        let VPk = VertexPose(pFp)
        VPk.setId(4)
        VPk.setFixed(false)
        optimizer.addVertex(VPk)
        let VVk = VertexVelocity(pFp)
        VVk.setId(5)
        VVk.setFixed(false)
        optimizer.addVertex(VVk)
        let VGk = VertexGyroBias(pFp)
        VGk.setId(6)
        VGk.setFixed(false)
        optimizer.addVertex(VGk)
        let VAk = VertexAccBias(pFp)
        VAk.setId(7)
        VAk.setFixed(false)
        optimizer.addVertex(VAk)

        let ei = EdgeInertial(pFrame.mpImuPreintegratedFrame!)

        ei.setVertex(0, VPk)
        ei.setVertex(1, VVk)
        ei.setVertex(2, VGk)
        ei.setVertex(3, VAk)
        ei.setVertex(4, VP)
        ei.setVertex(5, VV)
        optimizer.addEdge(ei)

        let egr = EdgeGyroRW()
        egr.setVertex(0, VGk)
        egr.setVertex(1, VG)
        let InfoG = covBlockInverse(pFrame.mpImuPreintegrated!, 9)
        egr.setInformation(InfoG)
        optimizer.addEdge(egr)

        let ear = EdgeAccRW()
        ear.setVertex(0, VAk)
        ear.setVertex(1, VA)
        let InfoA = covBlockInverse(pFrame.mpImuPreintegrated!, 12)
        ear.setInformation(InfoA)
        optimizer.addEdge(ear)

        if pFp.mpcpi == nil {
            print("pFp->mpcpi does not exist!!!\nPrevious Frame \(pFp.mnId)")
        }

        let ep = EdgePriorPoseImu(pFp.mpcpi!)

        ep.setVertex(0, VPk)
        ep.setVertex(1, VVk)
        ep.setVertex(2, VGk)
        ep.setVertex(3, VAk)
        let rkp = g2o.RobustKernelHuber()
        ep.setRobustKernel(rkp)
        rkp.setDelta(5)
        optimizer.addEdge(ep)

        // We perform 4 optimizations, after each optimization we classify observation as inlier/outlier
        // At the next optimization, outliers are not included, but at the end they can be classified as inliers again.
        let chi2Mono: [Float] = [5.991, 5.991, 5.991, 5.991]

        var (nBad, nInliers) = poseInertialIterations(pFrame, optimizer, vpEdgesMono, vnIndexEdgeMono,
                                                      vpEdgesStereo, vnIndexEdgeStereo, chi2Mono)
        // (the C++ re-assigns nInliers = nInliersMono + nInliersStereo here; it is not used afterwards)

        if nInliers < 30 && !bRecInit {
            nBad = recoverNotTooBadPoints(pFrame, vpEdgesMono, vnIndexEdgeMono, vpEdgesStereo, vnIndexEdgeStereo)
        }

        // Recover optimized pose, velocity and biases
        pFrame.SetImuPoseVelocity(VP.estimate().Rwb.toFloat(), Vector3f(VP.estimate().twb), Vector3f(VV.estimate()))
        pFrame.mImuBias = imuBias(VG.estimate(), VA.estimate())

        // Recover Hessian, marginalize previous frame states and generate new prior for frame
        var H = MatrixXd(30, 30)

        addBlock(&H, 0, 0, ei.GetHessian())

        let Hgr = egr.GetHessian()
        addBlock(&H, 9, 9, Hgr.block(0, 0, 3, 3))
        addBlock(&H, 9, 24, Hgr.block(0, 3, 3, 3))
        addBlock(&H, 24, 9, Hgr.block(3, 0, 3, 3))
        addBlock(&H, 24, 24, Hgr.block(3, 3, 3, 3))

        let Har = ear.GetHessian()
        addBlock(&H, 12, 12, Har.block(0, 0, 3, 3))
        addBlock(&H, 12, 27, Har.block(0, 3, 3, 3))
        addBlock(&H, 27, 12, Har.block(3, 0, 3, 3))
        addBlock(&H, 27, 27, Har.block(3, 3, 3, 3))

        addBlock(&H, 0, 0, ep.GetHessian())

        for i in 0..<vpEdgesMono.count {
            let e = vpEdgesMono[i]

            let idx = vnIndexEdgeMono[i]

            if !pFrame.mvbOutlier[idx] {
                addBlock(&H, 15, 15, e.GetHessian())
            }
        }

        for i in 0..<vpEdgesStereo.count {
            let e = vpEdgesStereo[i]

            let idx = vnIndexEdgeStereo[i]

            if !pFrame.mvbOutlier[idx] {
                addBlock(&H, 15, 15, e.GetHessian())
            }
        }

        H = Marginalize(H, 0, 14)

        pFrame.mpcpi = ConstraintPoseImu(VP.estimate().Rwb, VP.estimate().twb, VV.estimate(), VG.estimate(),
                                         VA.estimate(), H.block(15, 15, 15, 15))
        pFp.mpcpi = nil

        return nInitialCorrespondences - nBad
    }
}
