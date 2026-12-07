//
//  OptimizerGraph.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of the pose-graph part of ORB-SLAM3's Optimizer (src/Optimizer.cc, commit 4452a3c):
//  OptimizeEssentialGraph (loop closing, Sim3 vertices and edges: loop connections, spanning
//  tree, loop edges, covisibility >= 100, inertial edges, then map point correction),
//  OptimizeEssentialGraph for the merge (vpFixedKFs / vpFixedCorrectedKFs / vpNonFixedKFs /
//  vpNonCorrectedMPs), OptimizeEssentialGraph4DoF (inertial loop closing with VertexPose4DoF /
//  Edge4DoF).
//  Changes: as in Optimizer.swift (the Verbose::PrintMess debug lines are dropped; the lock of
//  pMap->mMutexMapUpdate after the optimisation is kept, it only locks in threads mode; vZvectors, a debug-only vector, is not computed).
//  sInsertedEdges, a std::set<pair<unsigned long, unsigned long>> that is only queried with
//  count(), is a SortedSet<Int> of the key (min << 32) | max, which orders like the pair. LoopClosing::KeyFrameAndPose is RefMap<KeyFrame, g2o.Sim3>
//  and map<KeyFrame*, set<KeyFrame*>> LoopConnections is RefMap<KeyFrame, RefSet<KeyFrame>>,
//  iterated in mnId order (C++: address order, PORTING.md). The per-keyframe vectors indexed by
//  mnId (vScw, vCorrectedSwc, vpVertices) are arrays of size nMaxKFid + 1 as in the C++, except in
//  the merge OptimizeEssentialGraph (G4-1 below).
//  Merge map point loop `while(pRefKF->isBad()) { EraseObservation(pRefKF); ... }`: the C++ never
//  leaves it when EraseObservation does not change the reference keyframe (the bad keyframe does not
//  observe the point, or the point was set bad and its new reference keyframe is bad too; the second
//  was seen on a real map in scripts/oss_check/optimizer-graph) and so blocks its loop closing
//  thread; the port leaves the loop then (the point is reported as in the C++ "another map" branch,
//  not corrected). The new reference keyframe of EraseObservation is the observer with the smallest
//  mnId (C++: smallest address).
//  OptimizeEssentialGraph4DoF keeps upstream's repeated matLambda(0,0) = 1e3 (as written upstream).
//  The merge loop exit above and the two guards below are port guards (README.md, "Guards"):
//  - G4-1 (merge OptimizeEssentialGraph): nMaxKFid is raised to the largest mnId of the three input
//    lists (vpFixedKFs, vpFixedCorrectedKFs, vpNonFixedKFs), so the per-keyframe vectors hold every
//    keyframe passed in, and vpBadPose is read only within bounds for a map point's reference keyframe
//    (an id past the end counts as not bad). Acts only where the C++ writes / reads past the end of its
//    vectors (undefined behaviour); with every id <= GetMaxKFid nothing changes.
//  - Null reference keyframe: a map point with no reference keyframe left is skipped in the map-point
//    correction of OptimizeEssentialGraph and OptimizeEssentialGraph4DoF (the C++ reads the reference
//    keyframe from an empty observation map) and in the merge version (the C++ dereferences NULL).
//    Acts only there.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Sophus: MIT licence. g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard.
//

import Foundation
import simd

extension Optimizer {
    /// (min << 32) | max: orders like std::pair<unsigned long, unsigned long>(min, max) for ids below 2^32.
    private static func edgeKey(_ a: Int, _ b: Int) -> Int { (min(a, b) << 32) | max(a, b) }

    /// optimizer.vertex(id) as the VertexSim3Expmap the C++ dynamic_casts it to (C++ passes null if missing).
    private static func sim3Vertex(_ optimizer: g2o.SparseOptimizer, _ id: Int) -> g2o.VertexSim3Expmap {
        unsafeDowncast(optimizer.vertex(id)!, to: g2o.VertexSim3Expmap.self)
    }

    /// OptimizeEssentialGraph(pMap, pLoopKF, pCurKF, NonCorrectedSim3, CorrectedSim3, LoopConnections, bFixScale)
    static func OptimizeEssentialGraph(_ pMap: Map, _ pLoopKF: KeyFrame, _ pCurKF: KeyFrame,
                                       _ NonCorrectedSim3: LoopClosing.KeyFrameAndPose,
                                       _ CorrectedSim3: LoopClosing.KeyFrameAndPose,
                                       _ LoopConnections: RefMap<KeyFrame, RefSet<KeyFrame>>, _ bFixScale: Bool) {
        // Setup optimizer
        let optimizer = g2o.SparseOptimizer()
        optimizer.setVerbose(false)
        let solver_ptr = g2o.BlockSolver_7_3(g2o.LinearSolverEigen())
        let solver = g2o.OptimizationAlgorithmLevenberg(solver_ptr)

        solver.setUserLambdaInit(1e-16)
        optimizer.setAlgorithm(solver)

        let vpKFs = pMap.GetAllKeyFrames()
        let vpMPs = pMap.GetAllMapPoints()

        let nMaxKFid = pMap.GetMaxKFid()

        var vScw = [g2o.Sim3](repeating: g2o.Sim3(), count: nMaxKFid + 1)
        var vCorrectedSwc = [g2o.Sim3](repeating: g2o.Sim3(), count: nMaxKFid + 1)
        var vpVertices = [g2o.VertexSim3Expmap?](repeating: nil, count: nMaxKFid + 1)

        let minFeat = 100

        // Set KeyFrame vertices
        for i in 0..<vpKFs.count {
            let pKF = vpKFs[i]
            if pKF.isBad() {
                continue
            }
            let VSim3 = g2o.VertexSim3Expmap()

            let nIDi = pKF.mnId

            if let it = CorrectedSim3[pKF] {
                vScw[nIDi] = it
                VSim3.setEstimate(it)
            } else {
                let Tcw = pKF.GetPose().toDouble()
                let Siw = g2o.Sim3(Tcw.unit_quaternion(), Tcw.translation(), 1.0)
                vScw[nIDi] = Siw
                VSim3.setEstimate(Siw)
            }

            if pKF.mnId == pMap.GetInitKFid() {
                VSim3.setFixed(true)
            }

            VSim3.setId(nIDi)
            VSim3.setMarginalized(false)
            VSim3._fix_scale = bFixScale

            _ = optimizer.addVertex(VSim3)

            vpVertices[nIDi] = VSim3
        }

        var sInsertedEdges = SortedSet<Int>()

        let matLambda = MatrixXd.identity(7)

        // Set Loop edges
        var count_loop = 0
        for (pKF, spConnections) in LoopConnections {
            let nIDi = pKF.mnId
            let Siw = vScw[nIDi]
            let Swi = Siw.inverse()

            for sit in spConnections {
                let nIDj = sit.mnId
                if (nIDi != pCurKF.mnId || nIDj != pLoopKF.mnId) && pKF.GetWeight(sit) < minFeat {
                    continue
                }

                let Sjw = vScw[nIDj]
                let Sji = Sjw * Swi

                let e = g2o.EdgeSim3()
                e.setVertex(1, sim3Vertex(optimizer, nIDj))
                e.setVertex(0, sim3Vertex(optimizer, nIDi))
                e.setMeasurement(Sji)

                e.setInformation(matLambda)

                _ = optimizer.addEdge(e)
                count_loop += 1
                _ = sInsertedEdges.insert(edgeKey(nIDi, nIDj))
            }
        }

        // Set normal edges
        for i in 0..<vpKFs.count {
            let pKF = vpKFs[i]

            let nIDi = pKF.mnId

            let Swi: g2o.Sim3
            if let iti = NonCorrectedSim3[pKF] {
                Swi = iti.inverse()
            } else {
                Swi = vScw[nIDi].inverse()
            }

            let pParentKF = pKF.GetParent()

            // Spanning tree edge
            if let pParentKF = pParentKF {
                let nIDj = pParentKF.mnId

                let Sjw: g2o.Sim3
                if let itj = NonCorrectedSim3[pParentKF] {
                    Sjw = itj
                } else {
                    Sjw = vScw[nIDj]
                }

                let Sji = Sjw * Swi

                let e = g2o.EdgeSim3()
                e.setVertex(1, sim3Vertex(optimizer, nIDj))
                e.setVertex(0, sim3Vertex(optimizer, nIDi))
                e.setMeasurement(Sji)
                e.setInformation(matLambda)
                _ = optimizer.addEdge(e)
            }

            // Loop edges
            let sLoopEdges = pKF.GetLoopEdges()
            for pLKF in sLoopEdges {
                if pLKF.mnId < pKF.mnId {
                    let Slw: g2o.Sim3
                    if let itl = NonCorrectedSim3[pLKF] {
                        Slw = itl
                    } else {
                        Slw = vScw[pLKF.mnId]
                    }

                    let Sli = Slw * Swi
                    let el = g2o.EdgeSim3()
                    el.setVertex(1, sim3Vertex(optimizer, pLKF.mnId))
                    el.setVertex(0, sim3Vertex(optimizer, nIDi))
                    el.setMeasurement(Sli)
                    el.setInformation(matLambda)
                    _ = optimizer.addEdge(el)
                }
            }

            // Covisibility graph edges
            let vpConnectedKFs = pKF.GetCovisiblesByWeight(minFeat)
            for pKFn in vpConnectedKFs {
                if pKFn !== pParentKF && !pKF.hasChild(pKFn) /*&& !sLoopEdges.count(pKFn)*/ {
                    if !pKFn.isBad() && pKFn.mnId < pKF.mnId {
                        if sInsertedEdges.contains(edgeKey(pKF.mnId, pKFn.mnId)) {
                            continue
                        }

                        let Snw: g2o.Sim3
                        if let itn = NonCorrectedSim3[pKFn] {
                            Snw = itn
                        } else {
                            Snw = vScw[pKFn.mnId]
                        }

                        let Sni = Snw * Swi

                        let en = g2o.EdgeSim3()
                        en.setVertex(1, sim3Vertex(optimizer, pKFn.mnId))
                        en.setVertex(0, sim3Vertex(optimizer, nIDi))
                        en.setMeasurement(Sni)
                        en.setInformation(matLambda)
                        _ = optimizer.addEdge(en)
                    }
                }
            }

            // Inertial edges if inertial
            if pKF.bImu, let mPrevKF = pKF.mPrevKF {
                let Spw: g2o.Sim3
                if let itp = NonCorrectedSim3[mPrevKF] {
                    Spw = itp
                } else {
                    Spw = vScw[mPrevKF.mnId]
                }

                let Spi = Spw * Swi
                let ep = g2o.EdgeSim3()
                ep.setVertex(1, sim3Vertex(optimizer, mPrevKF.mnId))
                ep.setVertex(0, sim3Vertex(optimizer, nIDi))
                ep.setMeasurement(Spi)
                ep.setInformation(matLambda)
                _ = optimizer.addEdge(ep)
            }
        }

        _ = optimizer.initializeOptimization()
        optimizer.computeActiveErrors()
        _ = optimizer.optimize(20)
        optimizer.computeActiveErrors()

        pMap.mMutexMapUpdate.lock(); defer { pMap.mMutexMapUpdate.unlock() }

        // SE3 Pose Recovering. Sim3:[sR t;0 1] -> SE3:[R t/s;0 1]
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]

            let nIDi = pKFi.mnId

            let VSim3 = sim3Vertex(optimizer, nIDi)
            let CorrectedSiw = VSim3.estimate()
            vCorrectedSwc[nIDi] = CorrectedSiw.inverse()
            let s = CorrectedSiw.scale()

            // CorrectedSiw.translation().cast<float>() / s: s is converted to float by Eigen
            let Tiw = Sophus.SE3f(CorrectedSiw.rotation().toFloat(), Vector3f(CorrectedSiw.translation()) / Float(s))
            pKFi.SetPose(Tiw)
        }

        // Correct points. Transform to "non-optimized" reference keyframe pose and transform back with optimized pose
        for i in 0..<vpMPs.count {
            let pMP = vpMPs[i]

            if pMP.isBad() {
                continue
            }

            let nIDr: Int
            if pMP.mnCorrectedByKF == pCurKF.mnId {
                nIDr = pMP.mnCorrectedReference
            } else {
                // Crash guard (adversarial check; on in both modes): a point without a reference keyframe
                // (CorrectLoop's double-counted observation, LoopClosing.swift) is left as it is; the C++
                // reads a reference keyframe from an empty observation map (undefined behaviour).
                guard let pRefKF = pMP.GetReferenceKeyFrame() else { continue }
                nIDr = pRefKF.mnId
            }

            let Srw = vScw[nIDr]
            let correctedSwr = vCorrectedSwc[nIDr]

            let eigP3Dw = Vector3d(pMP.GetWorldPos())
            let eigCorrectedP3Dw = correctedSwr.map(Srw.map(eigP3Dw))
            pMP.SetWorldPos(Vector3f(eigCorrectedP3Dw))

            pMP.UpdateNormalAndDepth()
        }

        // TODO Check this changeindex
        pMap.IncreaseChangeIndex()
    }

    /// OptimizeEssentialGraph(pCurKF, vpFixedKFs, vpFixedCorrectedKFs, vpNonFixedKFs, vpNonCorrectedMPs) (merge)
    static func OptimizeEssentialGraph(_ pCurKF: KeyFrame, _ vpFixedKFs: inout [KeyFrame], _ vpFixedCorrectedKFs: inout [KeyFrame],
                                       _ vpNonFixedKFs: inout [KeyFrame], _ vpNonCorrectedMPs: inout [MapPoint]) {
        let optimizer = g2o.SparseOptimizer()
        optimizer.setVerbose(false)
        let solver_ptr = g2o.BlockSolver_7_3(g2o.LinearSolverEigen())
        let solver = g2o.OptimizationAlgorithmLevenberg(solver_ptr)

        solver.setUserLambdaInit(1e-16)
        optimizer.setAlgorithm(solver)

        let pMap = pCurKF.GetMap()!
        var nMaxKFid = pMap.GetMaxKFid()
        // Swift trap fix (T: G4-1): a keyframe of the input lists (vpNonFixedKFs: the current map's keyframes
        // outside the welding window, threads mode with a lagging loop closer) can have an mnId above the merged
        // map's GetMaxKFid; the C++ then writes / reads its vectors past the end (undefined behaviour). The
        // vectors are made large enough for every keyframe passed in; with all ids <= GetMaxKFid nothing changes.
        for pKFi in vpFixedKFs where pKFi.mnId > nMaxKFid { nMaxKFid = pKFi.mnId }
        for pKFi in vpFixedCorrectedKFs where pKFi.mnId > nMaxKFid { nMaxKFid = pKFi.mnId }
        for pKFi in vpNonFixedKFs where pKFi.mnId > nMaxKFid { nMaxKFid = pKFi.mnId }

        var vScw = [g2o.Sim3](repeating: g2o.Sim3(), count: nMaxKFid + 1)
        var vCorrectedSwc = [g2o.Sim3](repeating: g2o.Sim3(), count: nMaxKFid + 1)
        var vpVertices = [g2o.VertexSim3Expmap?](repeating: nil, count: nMaxKFid + 1)

        var vpGoodPose = [Bool](repeating: false, count: nMaxKFid + 1)
        var vpBadPose = [Bool](repeating: false, count: nMaxKFid + 1)

        let minFeat = 100

        for pKFi in vpFixedKFs {
            if pKFi.isBad() {
                continue
            }

            let VSim3 = g2o.VertexSim3Expmap()

            let nIDi = pKFi.mnId

            let Tcw = pKFi.GetPose().toDouble()
            let Siw = g2o.Sim3(Tcw.unit_quaternion(), Tcw.translation(), 1.0)

            vCorrectedSwc[nIDi] = Siw.inverse()
            VSim3.setEstimate(Siw)

            VSim3.setFixed(true)

            VSim3.setId(nIDi)
            VSim3.setMarginalized(false)
            VSim3._fix_scale = true

            _ = optimizer.addVertex(VSim3)

            vpVertices[nIDi] = VSim3

            vpGoodPose[nIDi] = true
            vpBadPose[nIDi] = false
        }

        var sIdKF = SortedSet<Int>()
        for pKFi in vpFixedCorrectedKFs {
            if pKFi.isBad() {
                continue
            }

            let VSim3 = g2o.VertexSim3Expmap()

            let nIDi = pKFi.mnId

            let Tcw = pKFi.GetPose().toDouble()
            let Siw = g2o.Sim3(Tcw.unit_quaternion(), Tcw.translation(), 1.0)

            vCorrectedSwc[nIDi] = Siw.inverse()
            VSim3.setEstimate(Siw)

            let Tcw_bef = pKFi.mTcwBefMerge.toDouble()
            vScw[nIDi] = g2o.Sim3(Tcw_bef.unit_quaternion(), Tcw_bef.translation(), 1.0)

            VSim3.setFixed(true)

            VSim3.setId(nIDi)
            VSim3.setMarginalized(false)

            _ = optimizer.addVertex(VSim3)

            vpVertices[nIDi] = VSim3

            _ = sIdKF.insert(nIDi)

            vpGoodPose[nIDi] = true
            vpBadPose[nIDi] = true
        }

        for pKFi in vpNonFixedKFs {
            if pKFi.isBad() {
                continue
            }

            let nIDi = pKFi.mnId

            if sIdKF.contains(nIDi) { // It has already added in the corrected merge KFs
                continue
            }

            let VSim3 = g2o.VertexSim3Expmap()

            let Tcw = pKFi.GetPose().toDouble()
            let Siw = g2o.Sim3(Tcw.unit_quaternion(), Tcw.translation(), 1.0)

            vScw[nIDi] = Siw
            VSim3.setEstimate(Siw)

            VSim3.setFixed(false)

            VSim3.setId(nIDi)
            VSim3.setMarginalized(false)

            _ = optimizer.addVertex(VSim3)

            vpVertices[nIDi] = VSim3

            _ = sIdKF.insert(nIDi)

            vpGoodPose[nIDi] = false
            vpBadPose[nIDi] = true
        }

        var vpKFs = [KeyFrame]()
        vpKFs.reserveCapacity(vpFixedKFs.count + vpFixedCorrectedKFs.count + vpNonFixedKFs.count)
        vpKFs.append(contentsOf: vpFixedKFs)
        vpKFs.append(contentsOf: vpFixedCorrectedKFs)
        vpKFs.append(contentsOf: vpNonFixedKFs)
        let spKFs = RefSet<KeyFrame>(vpKFs)

        let matLambda = MatrixXd.identity(7)

        for pKFi in vpKFs {
            var num_connections = 0
            let nIDi = pKFi.mnId

            var correctedSwi = g2o.Sim3()
            var Swi = g2o.Sim3()

            if vpGoodPose[nIDi] {
                correctedSwi = vCorrectedSwc[nIDi]
            }
            if vpBadPose[nIDi] {
                Swi = vScw[nIDi].inverse()
            }
            _ = correctedSwi

            let pParentKFi = pKFi.GetParent()

            // Spanning tree edge
            if let pParentKFi = pParentKFi, spKFs.contains(pParentKFi) {
                let nIDj = pParentKFi.mnId

                var Sjw = g2o.Sim3()
                var bHasRelation = false

                if vpGoodPose[nIDi] && vpGoodPose[nIDj] {
                    Sjw = vCorrectedSwc[nIDj].inverse()
                    bHasRelation = true
                } else if vpBadPose[nIDi] && vpBadPose[nIDj] {
                    Sjw = vScw[nIDj]
                    bHasRelation = true
                }

                if bHasRelation {
                    let Sji = Sjw * Swi

                    let e = g2o.EdgeSim3()
                    e.setVertex(1, sim3Vertex(optimizer, nIDj))
                    e.setVertex(0, sim3Vertex(optimizer, nIDi))
                    e.setMeasurement(Sji)

                    e.setInformation(matLambda)
                    _ = optimizer.addEdge(e)
                    num_connections += 1
                }
            }

            // Loop edges
            let sLoopEdges = pKFi.GetLoopEdges()
            for pLKF in sLoopEdges {
                if spKFs.contains(pLKF) && pLKF.mnId < pKFi.mnId {
                    var Slw = g2o.Sim3()
                    var bHasRelation = false

                    if vpGoodPose[nIDi] && vpGoodPose[pLKF.mnId] {
                        Slw = vCorrectedSwc[pLKF.mnId].inverse()
                        bHasRelation = true
                    } else if vpBadPose[nIDi] && vpBadPose[pLKF.mnId] {
                        Slw = vScw[pLKF.mnId]
                        bHasRelation = true
                    }

                    if bHasRelation {
                        let Sli = Slw * Swi
                        let el = g2o.EdgeSim3()
                        el.setVertex(1, sim3Vertex(optimizer, pLKF.mnId))
                        el.setVertex(0, sim3Vertex(optimizer, nIDi))
                        el.setMeasurement(Sli)
                        el.setInformation(matLambda)
                        _ = optimizer.addEdge(el)
                        num_connections += 1
                    }
                }
            }

            // Covisibility graph edges
            let vpConnectedKFs = pKFi.GetCovisiblesByWeight(minFeat)
            for pKFn in vpConnectedKFs {
                if pKFn !== pParentKFi && !pKFi.hasChild(pKFn) && !sLoopEdges.contains(pKFn) && spKFs.contains(pKFn) {
                    if !pKFn.isBad() && pKFn.mnId < pKFi.mnId {
                        var Snw = vScw[pKFn.mnId]
                        var bHasRelation = false

                        if vpGoodPose[nIDi] && vpGoodPose[pKFn.mnId] {
                            Snw = vCorrectedSwc[pKFn.mnId].inverse()
                            bHasRelation = true
                        } else if vpBadPose[nIDi] && vpBadPose[pKFn.mnId] {
                            Snw = vScw[pKFn.mnId]
                            bHasRelation = true
                        }

                        if bHasRelation {
                            let Sni = Snw * Swi

                            let en = g2o.EdgeSim3()
                            en.setVertex(1, sim3Vertex(optimizer, pKFn.mnId))
                            en.setVertex(0, sim3Vertex(optimizer, nIDi))
                            en.setMeasurement(Sni)
                            en.setInformation(matLambda)
                            _ = optimizer.addEdge(en)
                            num_connections += 1
                        }
                    }
                }
            }

            _ = num_connections  // C++: debug message if 0
        }

        // Optimize!
        _ = optimizer.initializeOptimization()
        _ = optimizer.optimize(20)

        pMap.mMutexMapUpdate.lock(); defer { pMap.mMutexMapUpdate.unlock() }

        // SE3 Pose Recovering. Sim3:[sR t;0 1] -> SE3:[R t/s;0 1]
        for pKFi in vpNonFixedKFs {
            if pKFi.isBad() {
                continue
            }

            let nIDi = pKFi.mnId

            let VSim3 = sim3Vertex(optimizer, nIDi)
            let CorrectedSiw = VSim3.estimate()
            vCorrectedSwc[nIDi] = CorrectedSiw.inverse()
            let s = CorrectedSiw.scale()
            let Tiw = Sophus.SE3d(CorrectedSiw.rotation(), CorrectedSiw.translation() / s)

            pKFi.mTcwBefMerge = pKFi.GetPose()
            pKFi.mTwcBefMerge = pKFi.GetPoseInverse()
            pKFi.SetPose(Tiw.toFloat())
        }

        // Correct points. Transform to "non-optimized" reference keyframe pose and transform back with optimized pose
        for pMPi in vpNonCorrectedMPs {
            if pMPi.isBad() {
                continue
            }

            // C++ dereferences a null reference KF (crash); here the point is skipped.
            guard var pRefKF = pMPi.GetReferenceKeyFrame() else { continue }
            var noRef = false
            while pRefKF.isBad() {
                pMPi.EraseObservation(pRefKF)
                guard let next = pMPi.GetReferenceKeyFrame() else { noRef = true; break }
                // The reference did not change (the bad keyframe does not observe the point, or the
                // point was set bad and its new reference is bad too, seen on a real map): the
                // C++ loops forever here (and blocks its loop closing thread). The port leaves the
                // loop; the bad keyframe has no vertex, so vpBadPose is false and the point is
                // reported, not corrected.
                if next === pRefKF { break }
                pRefKF = next
            }
            if noRef {
                continue
            }

            // Swift trap fix (T: G4-1): a reference keyframe beyond the vectors is read past the end in the C++
            // (undefined); it is in none of the three lists, so its vpBadPose entry would be false.
            if pRefKF.mnId < vpBadPose.count && vpBadPose[pRefKF.mnId] {
                let TNonCorrectedwr = pRefKF.mTwcBefMerge
                let Twr = pRefKF.GetPoseInverse()

                let eigCorrectedP3Dw = (Twr * TNonCorrectedwr.inverse()) * pMPi.GetWorldPos()
                pMPi.SetWorldPos(eigCorrectedP3Dw)

                pMPi.UpdateNormalAndDepth()
            } else {
                print("ERROR: MapPoint has a reference KF from another map")
            }
        }
    }

    /// OptimizeEssentialGraph4DoF(pMap, pLoopKF, pCurKF, NonCorrectedSim3, CorrectedSim3, LoopConnections)
    static func OptimizeEssentialGraph4DoF(_ pMap: Map, _ pLoopKF: KeyFrame, _ pCurKF: KeyFrame,
                                           _ NonCorrectedSim3: LoopClosing.KeyFrameAndPose,
                                           _ CorrectedSim3: LoopClosing.KeyFrameAndPose,
                                           _ LoopConnections: RefMap<KeyFrame, RefSet<KeyFrame>>) {
        // Setup optimizer
        let optimizer = g2o.SparseOptimizer()
        optimizer.setVerbose(false)
        let solver_ptr = g2o.BlockSolverX(g2o.LinearSolverEigen())

        let solver = g2o.OptimizationAlgorithmLevenberg(solver_ptr)

        optimizer.setAlgorithm(solver)

        let vpKFs = pMap.GetAllKeyFrames()
        let vpMPs = pMap.GetAllMapPoints()

        let nMaxKFid = pMap.GetMaxKFid()

        var vScw = [g2o.Sim3](repeating: g2o.Sim3(), count: nMaxKFid + 1)
        var vCorrectedSwc = [g2o.Sim3](repeating: g2o.Sim3(), count: nMaxKFid + 1)

        var vpVertices = [VertexPose4DoF?](repeating: nil, count: nMaxKFid + 1)

        let minFeat = 100
        // Set KeyFrame vertices
        for i in 0..<vpKFs.count {
            let pKF = vpKFs[i]
            if pKF.isBad() {
                continue
            }

            let V4DoF: VertexPose4DoF

            let nIDi = pKF.mnId

            if let it = CorrectedSim3[pKF] {
                vScw[nIDi] = it
                let Swc = it.inverse()
                let Rwc = Swc.rotation().toRotationMatrix()
                let twc = Swc.translation()
                V4DoF = VertexPose4DoF(Rwc, twc, pKF)
            } else {
                let Tcw = pKF.GetPose().toDouble()
                let Siw = g2o.Sim3(Tcw.unit_quaternion(), Tcw.translation(), 1.0)

                vScw[nIDi] = Siw
                V4DoF = VertexPose4DoF(pKF)
            }

            if pKF === pLoopKF {
                V4DoF.setFixed(true)
            }

            V4DoF.setId(nIDi)
            V4DoF.setMarginalized(false)

            _ = optimizer.addVertex(V4DoF)
            vpVertices[nIDi] = V4DoF
        }
        var sInsertedEdges = SortedSet<Int>()

        // Edge used in posegraph has still 6Dof, even if updates of camera poses are just in 4DoF
        var matLambda = MatrixXd.identity(6)
        matLambda[0, 0] = 1e3
        matLambda[1, 1] = 1e3
        matLambda[0, 0] = 1e3

        func vertex4(_ id: Int) -> VertexPose4DoF {
            unsafeDowncast(optimizer.vertex(id)!, to: VertexPose4DoF.self)
        }
        /// Tij.block<3,3>(0,0) = S.rotation().toRotationMatrix(); Tij.block<3,1>(0,3) = S.translation(); Tij(3,3) = 1.
        func makeT(_ S: g2o.Sim3) -> Matrix4d {
            Matrix4d(R: S.rotation().toRotationMatrix(), t: S.translation())
        }

        // Set Loop edges
        for (pKF, spConnections) in LoopConnections {
            let nIDi = pKF.mnId
            let Siw = vScw[nIDi]

            for sit in spConnections {
                let nIDj = sit.mnId
                if (nIDi != pCurKF.mnId || nIDj != pLoopKF.mnId) && pKF.GetWeight(sit) < minFeat {
                    continue
                }

                let Sjw = vScw[nIDj]
                let Sij = Siw * Sjw.inverse()
                let Tij = makeT(Sij)

                let e = Edge4DoF(Tij)
                e.setVertex(1, vertex4(nIDj))
                e.setVertex(0, vertex4(nIDi))

                e.setInformation(matLambda)
                _ = optimizer.addEdge(e)

                _ = sInsertedEdges.insert(edgeKey(nIDi, nIDj))
            }
        }

        // 1. Set normal edges
        for i in 0..<vpKFs.count {
            let pKF = vpKFs[i]

            let nIDi = pKF.mnId

            let Siw: g2o.Sim3

            // Use noncorrected poses for posegraph edges
            if let iti = NonCorrectedSim3[pKF] {
                Siw = iti
            } else {
                Siw = vScw[nIDi]
            }

            // 1.1.0 Spanning tree edge: pParentKF is a NULL pointer in the C++ (the branch is dead code)
            let pParentKF: KeyFrame? = nil

            // 1.1.1 Inertial edges
            let prevKF = pKF.mPrevKF
            if let prevKF = prevKF {
                let nIDj = prevKF.mnId

                let Swj: g2o.Sim3
                if let itj = NonCorrectedSim3[prevKF] {
                    Swj = itj.inverse()
                } else {
                    Swj = vScw[nIDj].inverse()
                }

                let Sij = Siw * Swj
                let Tij = makeT(Sij)

                let e = Edge4DoF(Tij)
                e.setVertex(0, vertex4(nIDi))
                e.setVertex(1, vertex4(nIDj))
                e.setInformation(matLambda)
                _ = optimizer.addEdge(e)
            }

            // 1.2 Loop edges
            let sLoopEdges = pKF.GetLoopEdges()
            for pLKF in sLoopEdges {
                if pLKF.mnId < pKF.mnId {
                    let Swl: g2o.Sim3
                    if let itl = NonCorrectedSim3[pLKF] {
                        Swl = itl.inverse()
                    } else {
                        Swl = vScw[pLKF.mnId].inverse()
                    }

                    let Sil = Siw * Swl
                    let Til = makeT(Sil)

                    let e = Edge4DoF(Til)
                    e.setVertex(0, vertex4(nIDi))
                    e.setVertex(1, vertex4(pLKF.mnId))
                    e.setInformation(matLambda)
                    _ = optimizer.addEdge(e)
                }
            }

            // 1.3 Covisibility graph edges
            let vpConnectedKFs = pKF.GetCovisiblesByWeight(minFeat)
            for pKFn in vpConnectedKFs {
                if pKFn !== pParentKF && pKFn !== prevKF && pKFn !== pKF.mNextKF && !pKF.hasChild(pKFn) && !sLoopEdges.contains(pKFn) {
                    if !pKFn.isBad() && pKFn.mnId < pKF.mnId {
                        if sInsertedEdges.contains(edgeKey(pKF.mnId, pKFn.mnId)) {
                            continue
                        }

                        let Swn: g2o.Sim3
                        if let itn = NonCorrectedSim3[pKFn] {
                            Swn = itn.inverse()
                        } else {
                            Swn = vScw[pKFn.mnId].inverse()
                        }

                        let Sin = Siw * Swn
                        let Tin = makeT(Sin)
                        let e = Edge4DoF(Tin)
                        e.setVertex(0, vertex4(nIDi))
                        e.setVertex(1, vertex4(pKFn.mnId))
                        e.setInformation(matLambda)
                        _ = optimizer.addEdge(e)
                    }
                }
            }
        }

        _ = optimizer.initializeOptimization()
        optimizer.computeActiveErrors()
        _ = optimizer.optimize(20)

        pMap.mMutexMapUpdate.lock(); defer { pMap.mMutexMapUpdate.unlock() }

        // SE3 Pose Recovering. Sim3:[sR t;0 1] -> SE3:[R t/s;0 1]
        for i in 0..<vpKFs.count {
            let pKFi = vpKFs[i]

            let nIDi = pKFi.mnId

            let Vi = vertex4(nIDi)
            let Ri = Vi.estimate().Rcw[0]
            let ti = Vi.estimate().tcw[0]

            let CorrectedSiw = g2o.Sim3(Ri, ti, 1.0)
            vCorrectedSwc[nIDi] = CorrectedSiw.inverse()

            let Tiw = Sophus.SE3d(CorrectedSiw.rotation(), CorrectedSiw.translation())
            pKFi.SetPose(Tiw.toFloat())
        }

        // Correct points. Transform to "non-optimized" reference keyframe pose and transform back with optimized pose
        for i in 0..<vpMPs.count {
            let pMP = vpMPs[i]

            if pMP.isBad() {
                continue
            }

            // Crash guard (adversarial check; on in both modes): see OptimizeEssentialGraph above.
            guard let pRefKF = pMP.GetReferenceKeyFrame() else { continue }
            let nIDr = pRefKF.mnId

            let Srw = vScw[nIDr]
            let correctedSwr = vCorrectedSwc[nIDr]

            let eigP3Dw = Vector3d(pMP.GetWorldPos())
            let eigCorrectedP3Dw = correctedSwr.map(Srw.map(eigP3Dw))
            pMP.SetWorldPos(Vector3f(eigCorrectedP3Dw))

            pMP.UpdateNormalAndDepth()
        }
        pMap.IncreaseChangeIndex()
    }
}
