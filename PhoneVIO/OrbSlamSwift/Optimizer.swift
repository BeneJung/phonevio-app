//
//  Optimizer.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of the visual (non-inertial) part of ORB-SLAM3's Optimizer (src/Optimizer.cc,
//  include/Optimizer.h, commit 4452a3c): GlobalBundleAdjustemnt, BundleAdjustment,
//  PoseOptimization, LocalBundleAdjustment (the local mapping one and the merge one with
//  vpAdjustKF / vpFixedKF), OptimizeSim3. Declares the enum Optimizer that OptimizerInertial.swift
//  and OptimizerGraph.swift extend.
//  Changes: the g2o graph is built with this port's g2o replacement (G2oCore.swift,
//  G2oOptimizer.swift) with the same vertex ids, edge insertion order, levels, robust kernels,
//  solver types and iteration counts. bool* pbStopFlag becomes BoolRef?. std::list<KeyFrame*> /
//  std::list<MapPoint*> (lLocalKeyFrames, lFixedCameras, lLocalMapPoints) become arrays in the
//  same insertion order. Container iteration follows RefSet / RefMap (mnId order, PORTING.md).
//  Stereo and two-camera (second layer, 4 Dec 2026): the stereo edges (g2o.EdgeStereoSE3ProjectXYZ,
//  EdgeStereoSE3ProjectXYZOnlyPose) and the right-camera edges (EdgeSE3ProjectXYZToBody,
//  EdgeSE3ProjectXYZOnlyPoseToBody, mTrl from GetRelativePoseTrl, pCamera = mpCamera2) are in
//  BundleAdjustment, PoseOptimization and both LocalBundleAdjustment, in the C++ order. The
//  unique_locks of pMap->mMutexMapUpdate and MapPoint::mGlobalMutex are written where the C++ has
//  them (CppMutex: they lock only in threads mode, OrbSlamOptions.threads). The local-mapping
//  LocalBundleAdjustment builds the DEBUG LBA sets (msOptKFs / msFixedKFs) in local sets and assigns them
//  to the map once, under mMutexMap, after the fixed keyframes (the C++ clears and fills the map's sets in
//  place with no lock; a viewer thread copying them meanwhile is memory-unsafe in Swift; same contents).
//  Deviation: the merge
//  LocalBundleAdjustment skips an observation whose left index is -1 (a point seen only by the right
//  camera of a two-camera keyframe); the C++ indexes mvpMapPoints / mvKeysUn with (size_t)-1 there
//  (undefined behaviour; when the word before mvpMapPoints' buffer is NULL the C++ skips it too, which is
//  how scripts/oss_check/optimizer compares it). Deviation: OptimizeSim3 leaves out a match at a
//  right-camera index of a two-camera pKF1 (i >= mvKeysUn.count, the C++ reads mvKeysUn[i] past its
//  end: undefined behaviour, a SIGBUS in the C++ oracle); its fixed point vertices stay without edges.
//  Stereo, RGB-D and two-camera branches verified against the original C++ (scripts/oss_check/optimizer,
//  4 Dec 2026): live STEREO / IMU_STEREO / RGBD runs on EuRoC, TUM-VI (two KannalaBrandt8 cameras) and
//  TUM RGB-D, every function of this file and OptimizerInertial.swift, 411 calls. Counts, flags, erased
//  observations and float results were identical in 391 of them at the time. The other 20 (merge
//  LocalBundleAdjustment / GBA on ill-conditioned points, FullInertialBA) differed only through the order
//  of G2oOptimizer.swift's Schur complement products, which then summed in k order. Those products now
//  follow Eigen's order (G2oOptimizer.swift schurCoeff, applied 5 Dec 2026 from
//  scripts/oss_check/optimizer/schur_eigen_order.patch); with that order all 411 calls were bit-identical
//  (scripts/oss_check/optimizer/probe_schur.cpp). The locks were checked with real mutexes (OSS_LOCKS=1): no lock is taken twice and the
//  results are the same.
//  Statistics and verbose output are left out, as are the counters whose values the C++ never
//  reads (mpObsKFs, mpObsMPs, mWrongObsKF, spErasedMPs, the per-KeyFrame inlier / outlier
//  bookkeeping loops after the optimisation, and the dist > 1 block of BundleAdjustment, which
//  only counts). The float / double types follow the C++: the Huber deltas are floats
//  (sqrt(5.99) in BundleAdjustment and the merge LocalBundleAdjustment, sqrt(5.991) elsewhere),
//  chi2 thresholds in the tests are the double literals 5.991, only PoseOptimization compares a
//  float chi2 with float thresholds. In OptimizeSim3 the keypoint of an observation outside
//  KF2 is cv::KeyPoint(pt, size), whose octave is 0.
//  Verified against the original C++ (scripts/oss_check/optimizer-visual) on real maps that
//  ORB_SLAM3::System (MONOCULAR) built from iphone-lego1, iphone-pots1 and advio-15, including the bad
//  keyframes / map points the threaded C++ leaves referenced: graph sizes (num_fixedKF, num_OptKF,
//  num_edges, msOptKFs / msFixedKFs), inlier counts, mvbOutlier flags, vpMatches1 and the observation
//  erasures identical in every case; LocalBundleAdjustment (both), GlobalBundleAdjustemnt (both
//  recovery paths, robust / non-robust, stop flag): the float poses and points bit-identical.
//  PoseOptimization and OptimizeSim3 come out bit-identical (S12 in double) when G2oOptimizer.swift
//  assembles Jᵀ Ω J the way Eigen compiles it (fused multiply-adds; it does since the layer-2
//  integration of 3 Dec 2026); with the plain sums (before) they differed
//  by up to 3e-8 (PoseOptimization) and, in ill-conditioned Sim3 problems, up to 6e-5. Normals and
//  min/max distances after UpdateNormalAndDepth differ only for map points whose C++ observation map
//  iterates in address order != mnId order (MapPoint.swift, PORTING.md section 4).
//  As upstream: BundleAdjustment tests the right observation's joint index against mvKeysRight.count,
//  and OptimizeSim3 uses normalised coordinates for a point not seen in KF2.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Sophus: MIT licence.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard.
//

import Foundation
import simd

enum Optimizer {
    /// Sophus::SE3f(SE3quat.rotation().cast<float>(), SE3quat.translation().cast<float>())
    private static func toSE3f(_ SE3quat: g2o.SE3Quat) -> Sophus.SE3f {
        Sophus.SE3f(SE3quat.rotation().toFloat(), Vector3f(SE3quat.translation()))
    }

    /// GlobalBundleAdjustemnt(pMap, nIterations, pbStopFlag, nLoopKF, bRobust)
    static func GlobalBundleAdjustemnt(_ pMap: Map, _ nIterations: Int = 5, _ pbStopFlag: BoolRef? = nil,
                                       _ nLoopKF: Int = 0, _ bRobust: Bool = true) {
        let vpKFs = pMap.GetAllKeyFrames()
        let vpMP = pMap.GetAllMapPoints()
        BundleAdjustment(vpKFs, vpMP, nIterations, pbStopFlag, nLoopKF, bRobust)
    }

    /// BundleAdjustment(vpKFs, vpMP, nIterations, pbStopFlag, nLoopKF, bRobust)
    static func BundleAdjustment(_ vpKFs: [KeyFrame], _ vpMP: [MapPoint], _ nIterations: Int = 5,
                                 _ pbStopFlag: BoolRef? = nil, _ nLoopKF: Int = 0, _ bRobust: Bool = true) {
        var vbNotIncludedMP = [Bool](repeating: false, count: vpMP.count)

        let pMap = vpKFs[0].GetMap()!

        let optimizer = g2o.SparseOptimizer()
        let linearSolver = g2o.LinearSolverEigen()
        let solver_ptr = g2o.BlockSolver_6_3(linearSolver)
        let solver = g2o.OptimizationAlgorithmLevenberg(solver_ptr)
        optimizer.setAlgorithm(solver)
        optimizer.setVerbose(false)

        if pbStopFlag != nil {
            optimizer.setForceStopFlag(pbStopFlag)
        }

        var maxKFid = 0

        var vpEdgesMono: [EdgeSE3ProjectXYZ] = []

        // Set KeyFrame vertices
        for i in 0..<vpKFs.count {
            let pKF = vpKFs[i]
            if pKF.isBad() {
                continue
            }
            let vSE3 = g2o.VertexSE3Expmap()
            let Tcw = pKF.GetPose()
            vSE3.setEstimate(g2o.SE3Quat(Tcw.unit_quaternion().toDouble(), Vector3d(Tcw.translation())))
            vSE3.setId(pKF.mnId)
            vSE3.setFixed(pKF.mnId == pMap.GetInitKFid())
            optimizer.addVertex(vSE3)
            if pKF.mnId > maxKFid {
                maxKFid = pKF.mnId
            }
        }

        let thHuber2D = Float((5.99).squareRoot())
        let thHuber3D = Float((7.815).squareRoot())

        // Set MapPoint vertices
        for i in 0..<vpMP.count {
            let pMP = vpMP[i]
            if pMP.isBad() {
                continue
            }
            let vPoint = g2o.VertexSBAPointXYZ()
            vPoint.setEstimate(Vector3d(pMP.GetWorldPos()))
            let id = pMP.mnId + maxKFid + 1
            vPoint.setId(id)
            vPoint.setMarginalized(true)
            optimizer.addVertex(vPoint)

            let observations = pMP.GetObservations()

            var nEdges = 0
            // SET EDGES
            for mit in observations {
                let pKF = mit.key
                if pKF.isBad() || pKF.mnId > maxKFid {
                    continue
                }
                if optimizer.vertex(id) == nil || optimizer.vertex(pKF.mnId) == nil {
                    continue
                }
                nEdges += 1

                let leftIndex = mit.value.0

                if leftIndex != -1 && pKF.mvuRight[mit.value.0] < 0 {
                    let kpUn = pKF.mvKeysUn[leftIndex]

                    let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                    let e = EdgeSE3ProjectXYZ()

                    e.setVertex(0, optimizer.vertex(id)!)
                    e.setVertex(1, optimizer.vertex(pKF.mnId)!)
                    e.setMeasurement(obs)
                    let invSigma2 = pKF.mvInvLevelSigma2[kpUn.octave]
                    e.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigma2))))

                    if bRobust {
                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuber2D))
                    }

                    e.pCamera = pKF.mpCamera

                    optimizer.addEdge(e)

                    vpEdgesMono.append(e)
                } else if leftIndex != -1 && pKF.mvuRight[leftIndex] >= 0 { // Stereo observation
                    let kpUn = pKF.mvKeysUn[leftIndex]

                    let kp_ur = pKF.mvuRight[mit.value.0]
                    let obs = Vector3d(Double(kpUn.x), Double(kpUn.y), Double(kp_ur))

                    let e = g2o.EdgeStereoSE3ProjectXYZ()

                    e.setVertex(0, optimizer.vertex(id)!)
                    e.setVertex(1, optimizer.vertex(pKF.mnId)!)
                    e.setMeasurement(obs)
                    let invSigma2 = pKF.mvInvLevelSigma2[kpUn.octave]
                    let Info = Matrix3d(diagonal: Vector3d(repeating: Double(invSigma2)))
                    e.setInformation(Info)

                    if bRobust {
                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuber3D))
                    }

                    e.fx = Double(pKF.fx)
                    e.fy = Double(pKF.fy)
                    e.cx = Double(pKF.cx)
                    e.cy = Double(pKF.cy)
                    e.bf = Double(pKF.mbf)

                    optimizer.addEdge(e)
                }

                if pKF.mpCamera2 != nil {
                    var rightIndex = mit.value.1

                    if rightIndex != -1 && rightIndex < pKF.mvKeysRight.count {
                        rightIndex -= pKF.NLeft

                        let kp = pKF.mvKeysRight[rightIndex]
                        let obs = Vector2d(Double(kp.x), Double(kp.y))

                        let e = EdgeSE3ProjectXYZToBody()

                        e.setVertex(0, optimizer.vertex(id)!)
                        e.setVertex(1, optimizer.vertex(pKF.mnId)!)
                        e.setMeasurement(obs)
                        let invSigma2 = pKF.mvInvLevelSigma2[kp.octave]
                        e.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigma2))))

                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuber2D))

                        let Trl = pKF.GetRelativePoseTrl()
                        e.mTrl = g2o.SE3Quat(Trl.unit_quaternion().toDouble(), Vector3d(Trl.translation()))

                        e.pCamera = pKF.mpCamera2

                        optimizer.addEdge(e)
                    }
                }
            }

            if nEdges == 0 {
                optimizer.removeVertex(vPoint)
                vbNotIncludedMP[i] = true
            } else {
                vbNotIncludedMP[i] = false
            }
        }

        // Optimize!
        optimizer.setVerbose(false)
        optimizer.initializeOptimization()
        optimizer.optimize(nIterations)

        // Recover optimized data
        // Keyframes
        for i in 0..<vpKFs.count {
            let pKF = vpKFs[i]
            if pKF.isBad() {
                continue
            }
            let vSE3 = unsafeDowncast(optimizer.vertex(pKF.mnId)!, to: g2o.VertexSE3Expmap.self)

            let SE3quat = vSE3.estimate()
            if nLoopKF == pMap.GetOriginKF()!.mnId {
                pKF.SetPose(toSE3f(SE3quat))
            } else {
                pKF.mTcwGBA = Sophus.SE3d(SE3quat.rotation(), SE3quat.translation()).toFloat()
                pKF.mnBAGlobalForKF = nLoopKF
                // The C++ then computes the distance between mTcwGBA and the current pose and, when it
                // is > 1, counts the bad / good edges of this KeyFrame; nothing is stored or returned.
            }
        }

        // Points
        for i in 0..<vpMP.count {
            if vbNotIncludedMP[i] {
                continue
            }

            let pMP = vpMP[i]

            if pMP.isBad() {
                continue
            }
            let vPoint = unsafeDowncast(optimizer.vertex(pMP.mnId + maxKFid + 1)!, to: g2o.VertexSBAPointXYZ.self)

            if nLoopKF == pMap.GetOriginKF()!.mnId {
                pMP.SetWorldPos(Vector3f(vPoint.estimate()))
                pMP.UpdateNormalAndDepth()
            } else {
                pMP.mPosGBA = Vector3f(vPoint.estimate())
                pMP.mnBAGlobalForKF = nLoopKF
            }
        }
    }

    /// PoseOptimization(pFrame): number of inliers.
    static func PoseOptimization(_ pFrame: Frame) -> Int {
        let optimizer = g2o.SparseOptimizer()
        let linearSolver = g2o.LinearSolverDense()
        let solver_ptr = g2o.BlockSolver_6_3(linearSolver)
        let solver = g2o.OptimizationAlgorithmLevenberg(solver_ptr)
        optimizer.setAlgorithm(solver)

        var nInitialCorrespondences = 0

        // Set Frame vertex
        let vSE3 = g2o.VertexSE3Expmap()
        var Tcw = pFrame.GetPose()
        vSE3.setEstimate(g2o.SE3Quat(Tcw.unit_quaternion().toDouble(), Vector3d(Tcw.translation())))
        vSE3.setId(0)
        vSE3.setFixed(false)
        optimizer.addVertex(vSE3)

        // Set MapPoint vertices
        let N = pFrame.N

        var vpEdgesMono: [EdgeSE3ProjectXYZOnlyPose] = []
        var vpEdgesMono_FHR: [EdgeSE3ProjectXYZOnlyPoseToBody] = []
        var vnIndexEdgeMono: [Int] = []
        var vnIndexEdgeRight: [Int] = []
        vpEdgesMono.reserveCapacity(N)
        vpEdgesMono_FHR.reserveCapacity(N)
        vnIndexEdgeMono.reserveCapacity(N)
        vnIndexEdgeRight.reserveCapacity(N)

        var vpEdgesStereo: [g2o.EdgeStereoSE3ProjectXYZOnlyPose] = []
        var vnIndexEdgeStereo: [Int] = []
        vpEdgesStereo.reserveCapacity(N)
        vnIndexEdgeStereo.reserveCapacity(N)

        let deltaMono = Float((5.991).squareRoot())
        let deltaStereo = Float((7.815).squareRoot())

        do {
            MapPoint.mGlobalMutex.lock(); defer { MapPoint.mGlobalMutex.unlock() }

            for i in 0..<N {
                if let pMP = pFrame.mvpMapPoints[i] {
                    // Conventional SLAM
                    if pFrame.mpCamera2 == nil {
                        // Monocular observation
                        if pFrame.mvuRight[i] < 0 {
                            nInitialCorrespondences += 1
                            pFrame.mvbOutlier[i] = false

                            let kpUn = pFrame.mvKeysUn[i]
                            let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                            let e = EdgeSE3ProjectXYZOnlyPose()

                            e.setVertex(0, optimizer.vertex(0)!)
                            e.setMeasurement(obs)
                            let invSigma2 = pFrame.mvInvLevelSigma2[kpUn.octave]
                            e.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigma2))))

                            let rk = g2o.RobustKernelHuber()
                            e.setRobustKernel(rk)
                            rk.setDelta(Double(deltaMono))

                            e.pCamera = pFrame.mpCamera
                            e.Xw = Vector3d(pMP.GetWorldPos())

                            optimizer.addEdge(e)

                            vpEdgesMono.append(e)
                            vnIndexEdgeMono.append(i)
                        } else { // Stereo observation
                            nInitialCorrespondences += 1
                            pFrame.mvbOutlier[i] = false

                            let kpUn = pFrame.mvKeysUn[i]
                            let kp_ur = pFrame.mvuRight[i]
                            let obs = Vector3d(Double(kpUn.x), Double(kpUn.y), Double(kp_ur))

                            let e = g2o.EdgeStereoSE3ProjectXYZOnlyPose()

                            e.setVertex(0, optimizer.vertex(0)!)
                            e.setMeasurement(obs)
                            let invSigma2 = pFrame.mvInvLevelSigma2[kpUn.octave]
                            let Info = Matrix3d(diagonal: Vector3d(repeating: Double(invSigma2)))
                            e.setInformation(Info)

                            let rk = g2o.RobustKernelHuber()
                            e.setRobustKernel(rk)
                            rk.setDelta(Double(deltaStereo))

                            e.fx = Double(Frame.fx)
                            e.fy = Double(Frame.fy)
                            e.cx = Double(Frame.cx)
                            e.cy = Double(Frame.cy)
                            e.bf = Double(pFrame.mbf)
                            e.Xw = Vector3d(pMP.GetWorldPos())

                            optimizer.addEdge(e)

                            vpEdgesStereo.append(e)
                            vnIndexEdgeStereo.append(i)
                        }
                    } else {
                        // SLAM with respect a rigid body
                        nInitialCorrespondences += 1

                        if i < pFrame.Nleft { // Left camera observation
                            let kpUn = pFrame.mvKeys[i]

                            pFrame.mvbOutlier[i] = false

                            let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                            let e = EdgeSE3ProjectXYZOnlyPose()

                            e.setVertex(0, optimizer.vertex(0)!)
                            e.setMeasurement(obs)
                            let invSigma2 = pFrame.mvInvLevelSigma2[kpUn.octave]
                            e.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigma2))))

                            let rk = g2o.RobustKernelHuber()
                            e.setRobustKernel(rk)
                            rk.setDelta(Double(deltaMono))

                            e.pCamera = pFrame.mpCamera
                            e.Xw = Vector3d(pMP.GetWorldPos())

                            optimizer.addEdge(e)

                            vpEdgesMono.append(e)
                            vnIndexEdgeMono.append(i)
                        } else {
                            let kpUn = pFrame.mvKeysRight[i - pFrame.Nleft]

                            let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                            pFrame.mvbOutlier[i] = false

                            let e = EdgeSE3ProjectXYZOnlyPoseToBody()

                            e.setVertex(0, optimizer.vertex(0)!)
                            e.setMeasurement(obs)
                            let invSigma2 = pFrame.mvInvLevelSigma2[kpUn.octave]
                            e.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigma2))))

                            let rk = g2o.RobustKernelHuber()
                            e.setRobustKernel(rk)
                            rk.setDelta(Double(deltaMono))

                            e.pCamera = pFrame.mpCamera2
                            e.Xw = Vector3d(pMP.GetWorldPos())

                            let Trl = pFrame.GetRelativePoseTrl()
                            e.mTrl = g2o.SE3Quat(Trl.unit_quaternion().toDouble(), Vector3d(Trl.translation()))

                            optimizer.addEdge(e)

                            vpEdgesMono_FHR.append(e)
                            vnIndexEdgeRight.append(i)
                        }
                    }
                }
            }
        }

        if nInitialCorrespondences < 3 {
            return 0
        }

        // We perform 4 optimizations, after each optimization we classify observation as inlier/outlier
        // At the next optimization, outliers are not included, but at the end they can be classified as inliers again.
        let chi2Mono: [Float] = [5.991, 5.991, 5.991, 5.991]
        let chi2Stereo: [Float] = [7.815, 7.815, 7.815, 7.815]
        let its = [10, 10, 10, 10]

        var nBad = 0
        for it in 0..<4 {
            Tcw = pFrame.GetPose()
            vSE3.setEstimate(g2o.SE3Quat(Tcw.unit_quaternion().toDouble(), Vector3d(Tcw.translation())))

            optimizer.initializeOptimization(0)
            optimizer.optimize(its[it])

            nBad = 0
            for i in 0..<vpEdgesMono.count {
                let e = vpEdgesMono[i]

                let idx = vnIndexEdgeMono[i]

                if pFrame.mvbOutlier[idx] {
                    e.computeError()
                }

                let chi2 = Float(e.chi2())   // const float chi2 = e->chi2()

                if chi2 > chi2Mono[it] {
                    pFrame.mvbOutlier[idx] = true
                    e.setLevel(1)
                    nBad += 1
                } else {
                    pFrame.mvbOutlier[idx] = false
                    e.setLevel(0)
                }

                if it == 2 {
                    e.setRobustKernel(nil)
                }
            }

            for i in 0..<vpEdgesMono_FHR.count {
                let e = vpEdgesMono_FHR[i]

                let idx = vnIndexEdgeRight[i]

                if pFrame.mvbOutlier[idx] {
                    e.computeError()
                }

                let chi2 = Float(e.chi2())

                if chi2 > chi2Mono[it] {
                    pFrame.mvbOutlier[idx] = true
                    e.setLevel(1)
                    nBad += 1
                } else {
                    pFrame.mvbOutlier[idx] = false
                    e.setLevel(0)
                }

                if it == 2 {
                    e.setRobustKernel(nil)
                }
            }

            for i in 0..<vpEdgesStereo.count {
                let e = vpEdgesStereo[i]

                let idx = vnIndexEdgeStereo[i]

                if pFrame.mvbOutlier[idx] {
                    e.computeError()
                }

                let chi2 = Float(e.chi2())

                if chi2 > chi2Stereo[it] {
                    pFrame.mvbOutlier[idx] = true
                    e.setLevel(1)
                    nBad += 1
                } else {
                    e.setLevel(0)
                    pFrame.mvbOutlier[idx] = false
                }

                if it == 2 {
                    e.setRobustKernel(nil)
                }
            }

            if optimizer.edges().count < 10 {
                break
            }
        }

        // Recover optimized pose and return number of inliers
        let vSE3_recov = unsafeDowncast(optimizer.vertex(0)!, to: g2o.VertexSE3Expmap.self)
        let SE3quat_recov = vSE3_recov.estimate()
        let pose = toSE3f(SE3quat_recov)
        pFrame.SetPose(pose)

        return nInitialCorrespondences - nBad
    }

    /// LocalBundleAdjustment(pKF, pbStopFlag, pMap, num_fixedKF, num_OptKF, num_MPs, num_edges)
    static func LocalBundleAdjustment(_ pKF: KeyFrame, _ pbStopFlag: BoolRef?, _ pMap: Map, _ num_fixedKF: inout Int,
                                      _ num_OptKF: inout Int, _ num_MPs: inout Int, _ num_edges: inout Int) {
        // Local KeyFrames: First Breath Search from Current Keyframe
        var lLocalKeyFrames: [KeyFrame] = []

        lLocalKeyFrames.append(pKF)
        pKF.mnBALocalForKF = pKF.mnId
        let pCurrentMap = pKF.GetMap()!

        let vNeighKFs = pKF.GetVectorCovisibleKeyFrames()
        for i in 0..<vNeighKFs.count {
            let pKFi = vNeighKFs[i]
            pKFi.mnBALocalForKF = pKF.mnId
            if !pKFi.isBad() && pKFi.GetMap() === pCurrentMap {
                lLocalKeyFrames.append(pKFi)
            }
        }

        // Local MapPoints seen in Local KeyFrames
        num_fixedKF = 0
        var lLocalMapPoints: [MapPoint] = []
        for pKFi in lLocalKeyFrames {
            if pKFi.mnId == pMap.GetInitKFid() {
                num_fixedKF = 1
            }
            let vpMPs = pKFi.GetMapPointMatches()
            for vit in vpMPs {
                if let pMP = vit {
                    if !pMP.isBad() && pMP.GetMap() === pCurrentMap {
                        if pMP.mnBALocalForKF != pKF.mnId {
                            lLocalMapPoints.append(pMP)
                            pMP.mnBALocalForKF = pKF.mnId
                        }
                    }
                }
            }
        }

        // Fixed Keyframes. Keyframes that see Local MapPoints but that are not Local Keyframes
        var lFixedCameras: [KeyFrame] = []
        for lit in lLocalMapPoints {
            let observations = lit.GetObservations()
            for mit in observations {
                let pKFi = mit.key

                if pKFi.mnBALocalForKF != pKF.mnId && pKFi.mnBAFixedForKF != pKF.mnId {
                    pKFi.mnBAFixedForKF = pKF.mnId
                    if !pKFi.isBad() && pKFi.GetMap() === pCurrentMap {
                        lFixedCameras.append(pKFi)
                    }
                }
            }
        }
        num_fixedKF = lFixedCameras.count + num_fixedKF

        if num_fixedKF == 0 {
            // LM-LBA: There are 0 fixed KF in the optimizations, LBA aborted
            return
        }

        // Setup optimizer
        let optimizer = g2o.SparseOptimizer()
        let linearSolver = g2o.LinearSolverEigen()
        let solver_ptr = g2o.BlockSolver_6_3(linearSolver)
        let solver = g2o.OptimizationAlgorithmLevenberg(solver_ptr)
        if pMap.IsInertial() {
            solver.setUserLambdaInit(100.0)
        }

        optimizer.setAlgorithm(solver)
        optimizer.setVerbose(false)

        if pbStopFlag != nil {
            optimizer.setForceStopFlag(pbStopFlag)
        }

        var maxKFid = 0

        // DEBUG LBA (threads mode: built here and assigned whole under mMutexMap below, Map.swift header)
        var sOptKFs = SortedSet<Int>()
        var sFixedKFs = SortedSet<Int>()

        // Set Local KeyFrame vertices
        for pKFi in lLocalKeyFrames {
            let vSE3 = g2o.VertexSE3Expmap()
            let Tcw = pKFi.GetPose()
            vSE3.setEstimate(g2o.SE3Quat(Tcw.unit_quaternion().toDouble(), Vector3d(Tcw.translation())))
            vSE3.setId(pKFi.mnId)
            vSE3.setFixed(pKFi.mnId == pMap.GetInitKFid())
            optimizer.addVertex(vSE3)
            if pKFi.mnId > maxKFid {
                maxKFid = pKFi.mnId
            }
            // DEBUG LBA
            sOptKFs.insert(pKFi.mnId)
        }
        num_OptKF = lLocalKeyFrames.count

        // Set Fixed KeyFrame vertices
        for pKFi in lFixedCameras {
            let vSE3 = g2o.VertexSE3Expmap()
            let Tcw = pKFi.GetPose()
            vSE3.setEstimate(g2o.SE3Quat(Tcw.unit_quaternion().toDouble(), Vector3d(Tcw.translation())))
            vSE3.setId(pKFi.mnId)
            vSE3.setFixed(true)
            optimizer.addVertex(vSE3)
            if pKFi.mnId > maxKFid {
                maxKFid = pKFi.mnId
            }
            // DEBUG LBA
            sFixedKFs.insert(pKFi.mnId)
        }
        pCurrentMap.mMutexMap.sync {
            pCurrentMap.msOptKFs = sOptKFs
            pCurrentMap.msFixedKFs = sFixedKFs
        }

        // Set MapPoint vertices
        var vpEdgesMono: [EdgeSE3ProjectXYZ] = []
        var vpEdgesBody: [EdgeSE3ProjectXYZToBody] = []
        var vpEdgeKFMono: [KeyFrame] = []
        var vpEdgeKFBody: [KeyFrame] = []
        var vpMapPointEdgeMono: [MapPoint] = []
        var vpMapPointEdgeBody: [MapPoint] = []
        var vpEdgesStereo: [g2o.EdgeStereoSE3ProjectXYZ] = []
        var vpEdgeKFStereo: [KeyFrame] = []
        var vpMapPointEdgeStereo: [MapPoint] = []

        let thHuberMono = Float((5.991).squareRoot())
        let thHuberStereo = Float((7.815).squareRoot())

        var nPoints = 0

        var nEdges = 0

        for pMP in lLocalMapPoints {
            let vPoint = g2o.VertexSBAPointXYZ()
            vPoint.setEstimate(Vector3d(pMP.GetWorldPos()))
            let id = pMP.mnId + maxKFid + 1
            vPoint.setId(id)
            vPoint.setMarginalized(true)
            optimizer.addVertex(vPoint)
            nPoints += 1

            let observations = pMP.GetObservations()

            // Set edges
            for mit in observations {
                let pKFi = mit.key

                if !pKFi.isBad() && pKFi.GetMap() === pCurrentMap {
                    let leftIndex = mit.value.0

                    // Monocular observation
                    if leftIndex != -1 && pKFi.mvuRight[mit.value.0] < 0 {
                        let kpUn = pKFi.mvKeysUn[leftIndex]
                        let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                        let e = EdgeSE3ProjectXYZ()

                        e.setVertex(0, optimizer.vertex(id)!)
                        e.setVertex(1, optimizer.vertex(pKFi.mnId)!)
                        e.setMeasurement(obs)
                        let invSigma2 = pKFi.mvInvLevelSigma2[kpUn.octave]
                        e.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigma2))))

                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuberMono))

                        e.pCamera = pKFi.mpCamera

                        optimizer.addEdge(e)
                        vpEdgesMono.append(e)
                        vpEdgeKFMono.append(pKFi)
                        vpMapPointEdgeMono.append(pMP)

                        nEdges += 1
                    } else if leftIndex != -1 && pKFi.mvuRight[mit.value.0] >= 0 { // Stereo observation
                        let kpUn = pKFi.mvKeysUn[leftIndex]
                        let kp_ur = pKFi.mvuRight[mit.value.0]
                        let obs = Vector3d(Double(kpUn.x), Double(kpUn.y), Double(kp_ur))

                        let e = g2o.EdgeStereoSE3ProjectXYZ()

                        e.setVertex(0, optimizer.vertex(id)!)
                        e.setVertex(1, optimizer.vertex(pKFi.mnId)!)
                        e.setMeasurement(obs)
                        let invSigma2 = pKFi.mvInvLevelSigma2[kpUn.octave]
                        let Info = Matrix3d(diagonal: Vector3d(repeating: Double(invSigma2)))
                        e.setInformation(Info)

                        let rk = g2o.RobustKernelHuber()
                        e.setRobustKernel(rk)
                        rk.setDelta(Double(thHuberStereo))

                        e.fx = Double(pKFi.fx)
                        e.fy = Double(pKFi.fy)
                        e.cx = Double(pKFi.cx)
                        e.cy = Double(pKFi.cy)
                        e.bf = Double(pKFi.mbf)

                        optimizer.addEdge(e)
                        vpEdgesStereo.append(e)
                        vpEdgeKFStereo.append(pKFi)
                        vpMapPointEdgeStereo.append(pMP)

                        nEdges += 1
                    }

                    if pKFi.mpCamera2 != nil {
                        var rightIndex = mit.value.1

                        if rightIndex != -1 {
                            rightIndex -= pKFi.NLeft

                            let kp = pKFi.mvKeysRight[rightIndex]
                            let obs = Vector2d(Double(kp.x), Double(kp.y))

                            let e = EdgeSE3ProjectXYZToBody()

                            e.setVertex(0, optimizer.vertex(id)!)
                            e.setVertex(1, optimizer.vertex(pKFi.mnId)!)
                            e.setMeasurement(obs)
                            let invSigma2 = pKFi.mvInvLevelSigma2[kp.octave]
                            e.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigma2))))

                            let rk = g2o.RobustKernelHuber()
                            e.setRobustKernel(rk)
                            rk.setDelta(Double(thHuberMono))

                            let Trl = pKFi.GetRelativePoseTrl()
                            e.mTrl = g2o.SE3Quat(Trl.unit_quaternion().toDouble(), Vector3d(Trl.translation()))

                            e.pCamera = pKFi.mpCamera2

                            optimizer.addEdge(e)
                            vpEdgesBody.append(e)
                            vpEdgeKFBody.append(pKFi)
                            vpMapPointEdgeBody.append(pMP)

                            nEdges += 1
                        }
                    }
                }
            }
        }
        num_edges = nEdges

        if let f = pbStopFlag, f.value {
            return
        }

        optimizer.initializeOptimization()
        optimizer.optimize(10)

        var vToErase: [(KeyFrame, MapPoint)] = []
        vToErase.reserveCapacity(vpEdgesMono.count + vpEdgesBody.count + vpEdgesStereo.count)

        // Check inlier observations
        for i in 0..<vpEdgesMono.count {
            let e = vpEdgesMono[i]
            let pMP = vpMapPointEdgeMono[i]

            if pMP.isBad() {
                continue
            }

            if e.chi2() > 5.991 || !e.isDepthPositive() {
                let pKFi = vpEdgeKFMono[i]
                vToErase.append((pKFi, pMP))
            }
        }

        for i in 0..<vpEdgesBody.count {
            let e = vpEdgesBody[i]
            let pMP = vpMapPointEdgeBody[i]

            if pMP.isBad() {
                continue
            }

            if e.chi2() > 5.991 || !e.isDepthPositive() {
                let pKFi = vpEdgeKFBody[i]
                vToErase.append((pKFi, pMP))
            }
        }

        for i in 0..<vpEdgesStereo.count {
            let e = vpEdgesStereo[i]
            let pMP = vpMapPointEdgeStereo[i]

            if pMP.isBad() {
                continue
            }

            if e.chi2() > 7.815 || !e.isDepthPositive() {
                let pKFi = vpEdgeKFStereo[i]
                vToErase.append((pKFi, pMP))
            }
        }

        // Get Map Mutex
        pMap.mMutexMapUpdate.lock(); defer { pMap.mMutexMapUpdate.unlock() }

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
        for pKFi in lLocalKeyFrames {
            let vSE3 = unsafeDowncast(optimizer.vertex(pKFi.mnId)!, to: g2o.VertexSE3Expmap.self)
            let SE3quat = vSE3.estimate()
            let Tiw = toSE3f(SE3quat)
            pKFi.SetPose(Tiw)
        }

        // Points
        for pMP in lLocalMapPoints {
            let vPoint = unsafeDowncast(optimizer.vertex(pMP.mnId + maxKFid + 1)!, to: g2o.VertexSBAPointXYZ.self)
            pMP.SetWorldPos(Vector3f(vPoint.estimate()))
            pMP.UpdateNormalAndDepth()
        }

        pMap.IncreaseChangeIndex()
    }

    /// LocalBundleAdjustment(pMainKF, vpAdjustKF, vpFixedKF, pbStopFlag): merge (non-inertial).
    static func LocalBundleAdjustment(_ pMainKF: KeyFrame, _ vpAdjustKF: [KeyFrame], _ vpFixedKF: [KeyFrame],
                                      _ pbStopFlag: BoolRef?) {
        var vpMPs: [MapPoint] = []

        let optimizer = g2o.SparseOptimizer()
        let linearSolver = g2o.LinearSolverEigen()
        let solver_ptr = g2o.BlockSolver_6_3(linearSolver)
        let solver = g2o.OptimizationAlgorithmLevenberg(solver_ptr)
        optimizer.setAlgorithm(solver)

        optimizer.setVerbose(false)

        if pbStopFlag != nil {
            optimizer.setForceStopFlag(pbStopFlag)
        }

        var maxKFid = 0

        let pCurrentMap = pMainKF.GetMap()

        // Set fixed KeyFrame vertices
        for pKFi in vpFixedKF {
            if pKFi.isBad() || pKFi.GetMap() !== pCurrentMap {
                // ERROR LBA: KF is bad or is not in the current map
                continue
            }

            pKFi.mnBALocalForMerge = pMainKF.mnId

            let vSE3 = g2o.VertexSE3Expmap()
            let Tcw = pKFi.GetPose()
            vSE3.setEstimate(g2o.SE3Quat(Tcw.unit_quaternion().toDouble(), Vector3d(Tcw.translation())))
            vSE3.setId(pKFi.mnId)
            vSE3.setFixed(true)
            optimizer.addVertex(vSE3)
            if pKFi.mnId > maxKFid {
                maxKFid = pKFi.mnId
            }

            let spViewMPs = pKFi.GetMapPoints()
            for pMPi in spViewMPs {
                if !pMPi.isBad() && pMPi.GetMap() === pCurrentMap {
                    if pMPi.mnBALocalForMerge != pMainKF.mnId {
                        vpMPs.append(pMPi)
                        pMPi.mnBALocalForMerge = pMainKF.mnId
                    }
                }
            }
        }

        // Set non fixed Keyframe vertices
        for pKFi in vpAdjustKF {
            if pKFi.isBad() || pKFi.GetMap() !== pCurrentMap {
                continue
            }

            pKFi.mnBALocalForMerge = pMainKF.mnId

            let vSE3 = g2o.VertexSE3Expmap()
            let Tcw = pKFi.GetPose()
            vSE3.setEstimate(g2o.SE3Quat(Tcw.unit_quaternion().toDouble(), Vector3d(Tcw.translation())))
            vSE3.setId(pKFi.mnId)
            optimizer.addVertex(vSE3)
            if pKFi.mnId > maxKFid {
                maxKFid = pKFi.mnId
            }

            let spViewMPs = pKFi.GetMapPoints()
            for pMPi in spViewMPs {
                if !pMPi.isBad() && pMPi.GetMap() === pCurrentMap {
                    if pMPi.mnBALocalForMerge != pMainKF.mnId {
                        vpMPs.append(pMPi)
                        pMPi.mnBALocalForMerge = pMainKF.mnId
                    }
                }
            }
        }

        var vpEdgesMono: [EdgeSE3ProjectXYZ] = []
        var vpEdgeKFMono: [KeyFrame] = []
        var vpMapPointEdgeMono: [MapPoint] = []

        var vpEdgesStereo: [g2o.EdgeStereoSE3ProjectXYZ] = []
        var vpEdgeKFStereo: [KeyFrame] = []
        var vpMapPointEdgeStereo: [MapPoint] = []

        let thHuber2D = Float((5.99).squareRoot())
        let thHuber3D = Float((7.815).squareRoot())

        // Set MapPoint vertices
        for i in 0..<vpMPs.count {
            let pMPi = vpMPs[i]
            if pMPi.isBad() {
                continue
            }

            let vPoint = g2o.VertexSBAPointXYZ()
            vPoint.setEstimate(Vector3d(pMPi.GetWorldPos()))
            let id = pMPi.mnId + maxKFid + 1
            vPoint.setId(id)
            vPoint.setMarginalized(true)
            optimizer.addVertex(vPoint)

            let observations = pMPi.GetObservations()
            // SET EDGES
            for mit in observations {
                let pKF = mit.key
                // leftIndex == -1 (a point seen only by the right camera of a two-camera keyframe): the C++
                // indexes mvpMapPoints / mvKeysUn / mvuRight with (size_t)-1, undefined behaviour; the port skips it.
                if pKF.isBad() || pKF.mnId > maxKFid || pKF.mnBALocalForMerge != pMainKF.mnId
                    || mit.value.0 == -1 || pKF.GetMapPoint(mit.value.0) == nil {
                    continue
                }

                let kpUn = pKF.mvKeysUn[mit.value.0]

                if pKF.mvuRight[mit.value.0] < 0 { // Monocular
                    let obs = Vector2d(Double(kpUn.x), Double(kpUn.y))

                    let e = EdgeSE3ProjectXYZ()

                    e.setVertex(0, optimizer.vertex(id)!)
                    e.setVertex(1, optimizer.vertex(pKF.mnId)!)
                    e.setMeasurement(obs)
                    let invSigma2 = pKF.mvInvLevelSigma2[kpUn.octave]
                    e.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigma2))))

                    let rk = g2o.RobustKernelHuber()
                    e.setRobustKernel(rk)
                    rk.setDelta(Double(thHuber2D))

                    e.pCamera = pKF.mpCamera

                    optimizer.addEdge(e)

                    vpEdgesMono.append(e)
                    vpEdgeKFMono.append(pKF)
                    vpMapPointEdgeMono.append(pMPi)
                }
                else { // RGBD or Stereo
                    let kp_ur = pKF.mvuRight[mit.value.0]
                    let obs = Vector3d(Double(kpUn.x), Double(kpUn.y), Double(kp_ur))

                    let e = g2o.EdgeStereoSE3ProjectXYZ()

                    e.setVertex(0, optimizer.vertex(id)!)
                    e.setVertex(1, optimizer.vertex(pKF.mnId)!)
                    e.setMeasurement(obs)
                    let invSigma2 = pKF.mvInvLevelSigma2[kpUn.octave]
                    let Info = Matrix3d(diagonal: Vector3d(repeating: Double(invSigma2)))
                    e.setInformation(Info)

                    let rk = g2o.RobustKernelHuber()
                    e.setRobustKernel(rk)
                    rk.setDelta(Double(thHuber3D))

                    e.fx = Double(pKF.fx)
                    e.fy = Double(pKF.fy)
                    e.cx = Double(pKF.cx)
                    e.cy = Double(pKF.cy)
                    e.bf = Double(pKF.mbf)

                    optimizer.addEdge(e)

                    vpEdgesStereo.append(e)
                    vpEdgeKFStereo.append(pKF)
                    vpMapPointEdgeStereo.append(pMPi)
                }
            }
        }

        if let f = pbStopFlag, f.value {
            return
        }

        optimizer.initializeOptimization()
        optimizer.optimize(5)

        var bDoMore = true

        if let f = pbStopFlag, f.value {
            bDoMore = false
        }

        if bDoMore {
            // Check inlier observations
            for i in 0..<vpEdgesMono.count {
                let e = vpEdgesMono[i]
                let pMP = vpMapPointEdgeMono[i]

                if pMP.isBad() {
                    continue
                }

                if e.chi2() > 5.991 || !e.isDepthPositive() {
                    e.setLevel(1)
                }
                e.setRobustKernel(nil)
            }

            for i in 0..<vpEdgesStereo.count {
                let e = vpEdgesStereo[i]
                let pMP = vpMapPointEdgeStereo[i]

                if pMP.isBad() {
                    continue
                }

                if e.chi2() > 7.815 || !e.isDepthPositive() {
                    e.setLevel(1)
                }

                e.setRobustKernel(nil)
            }

            optimizer.initializeOptimization(0)
            optimizer.optimize(10)
        }

        var vToErase: [(KeyFrame, MapPoint)] = []
        vToErase.reserveCapacity(vpEdgesMono.count + vpEdgesStereo.count)

        // Check inlier observations
        for i in 0..<vpEdgesMono.count {
            let e = vpEdgesMono[i]
            let pMP = vpMapPointEdgeMono[i]

            if pMP.isBad() {
                continue
            }

            if e.chi2() > 5.991 || !e.isDepthPositive() {
                let pKFi = vpEdgeKFMono[i]
                vToErase.append((pKFi, pMP))
            }
        }

        for i in 0..<vpEdgesStereo.count {
            let e = vpEdgesStereo[i]
            let pMP = vpMapPointEdgeStereo[i]

            if pMP.isBad() {
                continue
            }

            if e.chi2() > 7.815 || !e.isDepthPositive() {
                let pKFi = vpEdgeKFStereo[i]
                vToErase.append((pKFi, pMP))
            }
        }

        // Get Map Mutex
        pMainKF.GetMap()!.mMutexMapUpdate.lock(); defer { pMainKF.GetMap()!.mMutexMapUpdate.unlock() }

        if !vToErase.isEmpty {
            for i in 0..<vToErase.count {
                let pKFi = vToErase[i].0
                let pMPi = vToErase[i].1
                pKFi.EraseMapPointMatch(pMPi)
                pMPi.EraseObservation(pKFi)
            }
        }
        // (mpObsFinalKFs: counters that are never read.)

        // Recover optimized data
        // Keyframes
        for pKFi in vpAdjustKF {
            if pKFi.isBad() {
                continue
            }

            let vSE3 = unsafeDowncast(optimizer.vertex(pKFi.mnId)!, to: g2o.VertexSE3Expmap.self)
            let SE3quat = vSE3.estimate()
            let Tiw = toSE3f(SE3quat)

            pKFi.SetPose(Tiw)
        }

        // Points
        for pMPi in vpMPs {
            if pMPi.isBad() {
                continue
            }

            let vPoint = unsafeDowncast(optimizer.vertex(pMPi.mnId + maxKFid + 1)!, to: g2o.VertexSBAPointXYZ.self)
            pMPi.SetWorldPos(Vector3f(vPoint.estimate()))
            pMPi.UpdateNormalAndDepth()
        }
    }

    /// OptimizeSim3(pKF1, pKF2, vpMatches1, g2oS12, th2, bFixScale, mAcumHessian, bAllPoints): inliers.
    /// mAcumHessian is 7 x 7.
    static func OptimizeSim3(_ pKF1: KeyFrame, _ pKF2: KeyFrame, _ vpMatches1: inout [MapPoint?], _ g2oS12: inout g2o.Sim3,
                             _ th2: Float, _ bFixScale: Bool, _ mAcumHessian: inout MatrixXd, _ bAllPoints: Bool = false) -> Int {
        let optimizer = g2o.SparseOptimizer()
        let linearSolver = g2o.LinearSolverDense()
        let solver_ptr = g2o.BlockSolverX(linearSolver)
        let solver = g2o.OptimizationAlgorithmLevenberg(solver_ptr)
        optimizer.setAlgorithm(solver)

        // Camera poses
        let R1w = pKF1.GetRotation()
        let t1w = pKF1.GetTranslation()
        let R2w = pKF2.GetRotation()
        let t2w = pKF2.GetTranslation()

        // Set Sim3 vertex
        let vSim3 = VertexSim3Expmap()
        vSim3._fix_scale = bFixScale
        vSim3.setEstimate(g2oS12)
        vSim3.setId(0)
        vSim3.setFixed(false)
        vSim3.pCamera1 = pKF1.mpCamera
        vSim3.pCamera2 = pKF2.mpCamera
        optimizer.addVertex(vSim3)

        // Set MapPoint vertices
        let N = vpMatches1.count
        let vpMapPoints1 = pKF1.GetMapPointMatches()
        var vpEdges12: [EdgeSim3ProjectXYZ?] = []
        var vpEdges21: [EdgeInverseSim3ProjectXYZ?] = []
        var vnIndexEdge: [Int] = []
        var vbIsInKF2: [Bool] = []

        vnIndexEdge.reserveCapacity(2 * N)
        vpEdges12.reserveCapacity(2 * N)
        vpEdges21.reserveCapacity(2 * N)
        vbIsInKF2.reserveCapacity(2 * N)

        let deltaHuber = th2.squareRoot()

        var nCorrespondences = 0
        var nBadMPs = 0
        var nInKF2 = 0
        var nOutKF2 = 0
        var nMatchWithoutMP = 0

        var vIdsOnlyInKF2: [Int] = []

        for i in 0..<N {
            guard let pMP2 = vpMatches1[i] else {
                continue
            }

            let pMP1 = vpMapPoints1[i]

            let id1 = 2 * i + 1
            let id2 = 2 * (i + 1)

            let i2 = pMP2.GetIndexInKeyFrame(pKF2).0

            var P3D2c = Vector3f(repeating: 0)

            if let pMP1 = pMP1 {
                if !pMP1.isBad() && !pMP2.isBad() {
                    let vPoint1 = g2o.VertexSBAPointXYZ()
                    let P3D1w = pMP1.GetWorldPos()
                    let P3D1c = lieMatMul(R1w, P3D1w) + t1w
                    vPoint1.setEstimate(Vector3d(P3D1c))
                    vPoint1.setId(id1)
                    vPoint1.setFixed(true)
                    optimizer.addVertex(vPoint1)

                    let vPoint2 = g2o.VertexSBAPointXYZ()
                    let P3D2w = pMP2.GetWorldPos()
                    P3D2c = lieMatMul(R2w, P3D2w) + t2w
                    vPoint2.setEstimate(Vector3d(P3D2c))
                    vPoint2.setId(id2)
                    vPoint2.setFixed(true)
                    optimizer.addVertex(vPoint2)
                } else {
                    nBadMPs += 1
                    continue
                }
            } else {
                nMatchWithoutMP += 1

                // TODO The 3D position in KF1 doesn't exist
                if !pMP2.isBad() {
                    let vPoint2 = g2o.VertexSBAPointXYZ()
                    let P3D2w = pMP2.GetWorldPos()
                    P3D2c = lieMatMul(R2w, P3D2w) + t2w
                    vPoint2.setEstimate(Vector3d(P3D2c))
                    vPoint2.setId(id2)
                    vPoint2.setFixed(true)
                    optimizer.addVertex(vPoint2)

                    vIdsOnlyInKF2.append(id2)
                }
                continue
            }

            if i2 < 0 && !bAllPoints {
                // Remove point
                continue
            }

            if P3D2c.z < 0 {
                // Sim3: Z coordinate is negative
                continue
            }

            // A match at a right-camera index of a two-camera KF1 (i >= NLeft = mvKeysUn.count): the C++ reads
            // mvKeysUn[i] past its end (undefined behaviour; it crashed the C++ oracle with SIGBUS). The port leaves
            // the match out here: its two fixed point vertices stay without edges (inactive), vpMatches1[i] is kept.
            if i >= pKF1.mvKeysUn.count {
                continue
            }

            nCorrespondences += 1

            // Set edge x1 = S12*X2
            let kpUn1 = pKF1.mvKeysUn[i]
            let obs1 = Vector2d(Double(kpUn1.x), Double(kpUn1.y))

            let e12 = EdgeSim3ProjectXYZ()

            e12.setVertex(0, optimizer.vertex(id2)!)
            e12.setVertex(1, optimizer.vertex(0)!)
            e12.setMeasurement(obs1)
            let invSigmaSquare1 = pKF1.mvInvLevelSigma2[kpUn1.octave]
            e12.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigmaSquare1))))

            let rk1 = g2o.RobustKernelHuber()
            e12.setRobustKernel(rk1)
            rk1.setDelta(Double(deltaHuber))
            optimizer.addEdge(e12)

            // Set edge x2 = S21*X1
            var obs2 = Vector2d(repeating: 0)
            var kpUn2Octave = 0   // cv::KeyPoint(pt, size) has octave 0
            let inKF2: Bool
            if i2 >= 0 {
                let kpUn2 = pKF2.mvKeysUn[i2]
                obs2 = Vector2d(Double(kpUn2.x), Double(kpUn2.y))
                kpUn2Octave = kpUn2.octave
                inKF2 = true

                nInKF2 += 1
            } else {
                let invz: Float = 1 / P3D2c.z
                let x: Float = P3D2c.x * invz
                let y: Float = P3D2c.y * invz

                obs2 = Vector2d(Double(x), Double(y))
                kpUn2Octave = 0

                inKF2 = false
                nOutKF2 += 1
            }

            let e21 = EdgeInverseSim3ProjectXYZ()

            e21.setVertex(0, optimizer.vertex(id1)!)
            e21.setVertex(1, optimizer.vertex(0)!)
            e21.setMeasurement(obs2)
            let invSigmaSquare2 = pKF2.mvInvLevelSigma2[kpUn2Octave]
            e21.setInformation(Matrix2d(diagonal: Vector2d(repeating: Double(invSigmaSquare2))))

            let rk2 = g2o.RobustKernelHuber()
            e21.setRobustKernel(rk2)
            rk2.setDelta(Double(deltaHuber))
            optimizer.addEdge(e21)

            vpEdges12.append(e12)
            vpEdges21.append(e21)
            vnIndexEdge.append(i)

            vbIsInKF2.append(inKF2)
        }
        _ = (nBadMPs, nInKF2, nOutKF2, nMatchWithoutMP, vIdsOnlyInKF2)

        // Optimize!
        optimizer.initializeOptimization()
        optimizer.optimize(5)

        // Check inliers
        var nBad = 0
        for i in 0..<vpEdges12.count {
            guard let e12 = vpEdges12[i], let e21 = vpEdges21[i] else {
                continue
            }

            if e12.chi2() > Double(th2) || e21.chi2() > Double(th2) {
                let idx = vnIndexEdge[i]
                vpMatches1[idx] = nil
                optimizer.removeEdge(e12)
                optimizer.removeEdge(e21)
                vpEdges12[i] = nil
                vpEdges21[i] = nil
                nBad += 1
                continue
            }

            // Check if remove the robust adjustment improve the result
            e12.setRobustKernel(nil)
            e21.setRobustKernel(nil)
        }

        let nMoreIterations: Int
        if nBad > 0 {
            nMoreIterations = 10
        } else {
            nMoreIterations = 5
        }

        if nCorrespondences - nBad < 10 {
            return 0
        }

        // Optimize again only with inliers
        optimizer.initializeOptimization()
        optimizer.optimize(nMoreIterations)

        var nIn = 0
        mAcumHessian = MatrixXd(7, 7)
        for i in 0..<vpEdges12.count {
            guard let e12 = vpEdges12[i], let e21 = vpEdges21[i] else {
                continue
            }

            e12.computeError()
            e21.computeError()

            if e12.chi2() > Double(th2) || e21.chi2() > Double(th2) {
                let idx = vnIndexEdge[i]
                vpMatches1[idx] = nil
            } else {
                nIn += 1
            }
        }

        // Recover optimized Sim3
        let vSim3_recov = unsafeDowncast(optimizer.vertex(0)!, to: VertexSim3Expmap.self)
        g2oS12 = vSim3_recov.estimate()

        return nIn
    }
}
