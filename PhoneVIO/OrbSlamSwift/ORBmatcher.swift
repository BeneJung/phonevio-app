//
//  ORBmatcher.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's ORBmatcher (src/ORBmatcher.cc, include/ORBmatcher.h, commit 4452a3c):
//  DescriptorDistance, the five SearchByProjection overloads (local map, last frame, keyframe for
//  relocalisation, Sim3 for loop / merge with and without keyframes), SearchByBoW (keyframe-frame,
//  keyframe-keyframe), SearchForInitialization, SearchForTriangulation, SearchBySim3, both Fuse
//  overloads, RadiusByViewingCos, ComputeThreeMaxima.
//  Changes: Frame& / KeyFrame* become class references; vector<MapPoint*> with NULLs is
//  [MapPoint?]; std::set<MapPoint*> sAlreadyFound is a RefSet; vector<pair<size_t,size_t>> is
//  [(Int, Int)]; the rotation histograms are [[Int]] of HISTO_LENGTH bins. The FeatureVector walks
//  use two indices into the sorted arrays (DBoW2.swift) as the C++ uses two map iterators with
//  lower_bound. The right-camera branches (Nleft != -1 / mpCamera2 / bRight: SearchByProjection local map and last
//  frame, SearchByBoW keyframe-frame, SearchForTriangulation with two cameras, Fuse with bRight) are translated
//  (E1-E5); the monocular paths are unchanged. SearchByProjection(CurrentFrame, LastFrame) projects the right
//  camera's points with mpCamera, as the C++ does. The descriptor distance
//  is the 256-bit popcount of ORBMapPoint.swift (orbDescriptorDistance, checked in step 1), called on
//  row offsets of the descriptor arrays so that no slice is allocated per candidate. Mixed int / float /
//  double expressions keep the C++ promotions (for example `viewCos>0.998` and `PO.dot(Pn)<0.5*dist` are
//  double comparisons, `bestDist>mfNNratio*bestDist2` is a float one); sums of products that clang
//  contracts into fused multiply-adds are written with addingProduct (PORTING.md section 6). NULL map
//  points in the candidate lists of the projection searches are skipped where the C++ would crash.
//  Two reads past the end of a vector in the C++ with two cameras (undefined there, a trap in Swift) are
//  given a value: Fuse(bRight) reads mvuRight[idx] with the right image's index (taken as -1, no stereo
//  measurement), and SearchByProjection(CurrentFrame, pKF, ...) for relocalisation reads
//  pKF->mvKeysUn[i].angle for a right-image index i >= NLeft (taken from mvKeysRight[i - NLeft], the
//  keypoint the index names). Both oracle-checked by scripts/oss_check/matcher-geometry, which pins the
//  C++ reads to these values; neither occurs with one camera.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez (the FeatureVector walks).
//

import Foundation
import simd

/// Hamming distance of descriptor row `ia` of `a` and row `ib` of `b` (rows of 32 bytes), no allocation.
@inline(__always)
private func rowDistance(_ a: [UInt8], _ ia: Int, _ b: [UInt8], _ ib: Int) -> Int {
    a.withUnsafeBufferPointer { pa in
        b.withUnsafeBufferPointer { pb in
            orbDescriptorDistance(pa.baseAddress! + ia * 32, pb.baseAddress! + ib * 32)
        }
    }
}

/// The histogram bin of the C++ idiom
///   float rot = a1-a2; if(rot<0.0) rot+=360.0f; int bin = round(rot*factor); if(bin==HISTO_LENGTH) bin=0;
@inline(__always)
private func rotationBin(_ angle1: Float, _ angle2: Float, _ factor: Float) -> Int {
    var rot = angle1 - angle2
    if rot < 0.0 { rot += 360.0 }
    var bin = cppInt((rot * factor).rounded(.toNearestOrAwayFromZero))
    if bin == ORBmatcher.HISTO_LENGTH { bin = 0 }
    return bin
}

/// The `factor` of the rotation histograms: ORB-SLAM3's `const float factor = 1.0f/HISTO_LENGTH;`
/// (13 bins of 30 degrees in use).
@inline(__always)
private func rotationHistogramFactor() -> Float {
    1.0 / Float(ORBmatcher.HISTO_LENGTH)
}

final class ORBmatcher {
    static let TH_HIGH = 100
    static let TH_LOW = 50
    static let HISTO_LENGTH = 30

    let mfNNratio: Float
    let mbCheckOrientation: Bool

    /// ORBmatcher(float nnratio=0.6, bool checkOri=true)
    init(_ nnratio: Float = 0.6, _ checkOri: Bool = true) {
        mfNNratio = nnratio
        mbCheckOrientation = checkOri
    }

    /// DescriptorDistance(a, b): Hamming distance of two 32-byte descriptors.
    static func DescriptorDistance(_ a: ArraySlice<UInt8>, _ b: ArraySlice<UInt8>) -> Int { orbDescriptorDistance(a, b) }
    static func DescriptorDistance(_ a: [UInt8], _ b: ArraySlice<UInt8>) -> Int { orbDescriptorDistance(a[...], b) }

    /// An array of HISTO_LENGTH empty rotation histogram bins (vector<int> rotHist[HISTO_LENGTH]).
    @inline(__always)
    private func makeRotHist() -> [[Int]] {
        [[Int]](repeating: [], count: ORBmatcher.HISTO_LENGTH)
    }

    /// SearchByProjection(Frame &F, vpMapPoints, th, bFarPoints, thFarPoints): local map tracking.
    func SearchByProjection(_ F: Frame, _ vpMapPoints: [MapPoint?], _ th: Float = 3, _ bFarPoints: Bool = false,
                            _ thFarPoints: Float = 50.0) -> Int {
        var nmatches = 0

        let bFactor = Double(th) != 1.0

        for iMP in 0..<vpMapPoints.count {
            guard let pMP = vpMapPoints[iMP] else { continue }
            if !pMP.mbTrackInView && !pMP.mbTrackInViewR {
                continue
            }

            if bFarPoints && pMP.mTrackDepth > thFarPoints {
                continue
            }

            if pMP.isBad() {
                continue
            }

            if pMP.mbTrackInView {
                let nPredictedLevel = pMP.mnTrackScaleLevel

                // The size of the window will depend on the viewing direction
                var r = RadiusByViewingCos(pMP.mTrackViewCos)

                if bFactor {
                    r *= th
                }

                let vIndices = F.GetFeaturesInArea(pMP.mTrackProjX, pMP.mTrackProjY,
                                                   r * F.mvScaleFactors[nPredictedLevel],
                                                   nPredictedLevel - 1, nPredictedLevel)

                if !vIndices.isEmpty {
                    let MPdescriptor = pMP.GetDescriptor()

                    var bestDist = 256
                    var bestLevel = -1
                    var bestDist2 = 256
                    var bestLevel2 = -1
                    var bestIdx = -1

                    // Get best and second matches with near keypoints
                    for idx in vIndices {
                        if let mp = F.mvpMapPoints[idx] {
                            if mp.Observations() > 0 {
                                continue
                            }
                        }

                        if F.Nleft == -1 && F.mvuRight[idx] > 0 {
                            let er = abs(pMP.mTrackProjXR - F.mvuRight[idx])
                            if er > r * F.mvScaleFactors[nPredictedLevel] {
                                continue
                            }
                        }

                        let dist = rowDistance(MPdescriptor, 0, F.mDescriptors, idx)

                        if dist < bestDist {
                            bestDist2 = bestDist
                            bestDist = dist
                            bestLevel2 = bestLevel
                            bestLevel = (F.Nleft == -1) ? F.mvKeysUn[idx].octave
                                : (idx < F.Nleft) ? F.mvKeys[idx].octave
                                : F.mvKeysRight[idx - F.Nleft].octave
                            bestIdx = idx
                        } else if dist < bestDist2 {
                            bestLevel2 = (F.Nleft == -1) ? F.mvKeysUn[idx].octave
                                : (idx < F.Nleft) ? F.mvKeys[idx].octave
                                : F.mvKeysRight[idx - F.Nleft].octave
                            bestDist2 = dist
                        }
                    }

                    // Apply ratio to second match (only if best and second are in the same scale level)
                    if bestDist <= ORBmatcher.TH_HIGH {
                        if bestLevel == bestLevel2 && Float(bestDist) > mfNNratio * Float(bestDist2) {
                            continue
                        }

                        if bestLevel != bestLevel2 || Float(bestDist) <= mfNNratio * Float(bestDist2) {
                            F.mvpMapPoints[bestIdx] = pMP

                            if F.Nleft != -1 && F.mvLeftToRightMatch[bestIdx] != -1 {
                                // Also match with the stereo observation at right camera
                                F.mvpMapPoints[F.mvLeftToRightMatch[bestIdx] + F.Nleft] = pMP
                                nmatches += 1
                            }

                            nmatches += 1
                        }
                    }
                }
            }

            if F.Nleft != -1 && pMP.mbTrackInViewR {
                let nPredictedLevel = pMP.mnTrackScaleLevelR
                if nPredictedLevel != -1 {
                    let r = RadiusByViewingCos(pMP.mTrackViewCosR)

                    let vIndices = F.GetFeaturesInArea(pMP.mTrackProjXR, pMP.mTrackProjYR,
                                                       r * F.mvScaleFactors[nPredictedLevel],
                                                       nPredictedLevel - 1, nPredictedLevel, true)

                    if vIndices.isEmpty {
                        continue
                    }

                    let MPdescriptor = pMP.GetDescriptor()

                    var bestDist = 256
                    var bestLevel = -1
                    var bestDist2 = 256
                    var bestLevel2 = -1
                    var bestIdx = -1

                    // Get best and second matches with near keypoints
                    for idx in vIndices {
                        if let mp = F.mvpMapPoints[idx + F.Nleft] {
                            if mp.Observations() > 0 {
                                continue
                            }
                        }

                        let dist = rowDistance(MPdescriptor, 0, F.mDescriptors, idx + F.Nleft)

                        if dist < bestDist {
                            bestDist2 = bestDist
                            bestDist = dist
                            bestLevel2 = bestLevel
                            bestLevel = F.mvKeysRight[idx].octave
                            bestIdx = idx
                        } else if dist < bestDist2 {
                            bestLevel2 = F.mvKeysRight[idx].octave
                            bestDist2 = dist
                        }
                    }

                    // Apply ratio to second match (only if best and second are in the same scale level)
                    if bestDist <= ORBmatcher.TH_HIGH {
                        if bestLevel == bestLevel2 && Float(bestDist) > mfNNratio * Float(bestDist2) {
                            continue
                        }

                        if F.Nleft != -1 && F.mvRightToLeftMatch[bestIdx] != -1 {
                            // Also match with the stereo observation at right camera
                            F.mvpMapPoints[F.mvRightToLeftMatch[bestIdx]] = pMP
                            nmatches += 1
                        }

                        F.mvpMapPoints[bestIdx + F.Nleft] = pMP
                        nmatches += 1
                    }
                }
            }
        }
        return nmatches
    }

    /// RadiusByViewingCos(viewCos)
    func RadiusByViewingCos(_ viewCos: Float) -> Float {
        // viewCos>0.998 compares in double (0.998 is a double literal)
        if Double(viewCos) > 0.998 {
            return 2.5
        } else {
            return 4.0
        }
    }

    /// SearchByBoW(pKF, F, vpMapPointMatches): relocalisation and reference keyframe tracking.
    func SearchByBoW(_ pKF: KeyFrame, _ F: Frame, _ vpMapPointMatches: inout [MapPoint?]) -> Int {
        let vpMapPointsKF = pKF.GetMapPointMatches()

        vpMapPointMatches = [MapPoint?](repeating: nil, count: F.N)

        let vFeatVecKF = pKF.mFeatVec
        let FFeatVec = F.mFeatVec

        var nmatches = 0

        var rotHist = makeRotHist()
        let factor = rotationHistogramFactor()

        // We perform the matching over ORB that belong to the same vocabulary node (at a certain level)
        var KFit = 0
        var Fit = 0
        let KFend = vFeatVecKF.count
        let Fend = FFeatVec.count

        while KFit != KFend && Fit != Fend {
            if vFeatVecKF.keys[KFit] == FFeatVec.keys[Fit] {
                let vIndicesKF = vFeatVecKF.values[KFit]
                let vIndicesF = FFeatVec.values[Fit]

                for iKF in 0..<vIndicesKF.count {
                    let realIdxKF = vIndicesKF[iKF]

                    guard let pMP = vpMapPointsKF[realIdxKF] else { continue }

                    if pMP.isBad() {
                        continue
                    }

                    var bestDist1 = 256
                    var bestIdxF = -1
                    var bestDist2 = 256

                    var bestDist1R = 256
                    var bestIdxFR = -1
                    var bestDist2R = 256

                    for iF in 0..<vIndicesF.count {
                        if F.Nleft == -1 {
                            let realIdxF = vIndicesF[iF]

                            if vpMapPointMatches[realIdxF] != nil {
                                continue
                            }

                            let dist = rowDistance(pKF.mDescriptors, realIdxKF, F.mDescriptors, realIdxF)

                            if dist < bestDist1 {
                                bestDist2 = bestDist1
                                bestDist1 = dist
                                bestIdxF = realIdxF
                            } else if dist < bestDist2 {
                                bestDist2 = dist
                            }
                        } else {
                            let realIdxF = vIndicesF[iF]

                            if vpMapPointMatches[realIdxF] != nil {
                                continue
                            }

                            let dist = rowDistance(pKF.mDescriptors, realIdxKF, F.mDescriptors, realIdxF)

                            if realIdxF < F.Nleft && dist < bestDist1 {
                                bestDist2 = bestDist1
                                bestDist1 = dist
                                bestIdxF = realIdxF
                            } else if realIdxF < F.Nleft && dist < bestDist2 {
                                bestDist2 = dist
                            }

                            if realIdxF >= F.Nleft && dist < bestDist1R {
                                bestDist2R = bestDist1R
                                bestDist1R = dist
                                bestIdxFR = realIdxF
                            } else if realIdxF >= F.Nleft && dist < bestDist2R {
                                bestDist2R = dist
                            }
                        }
                    }

                    if bestDist1 <= ORBmatcher.TH_LOW {
                        if Float(bestDist1) < mfNNratio * Float(bestDist2) {
                            vpMapPointMatches[bestIdxF] = pMP

                            let kp = (pKF.mpCamera2 == nil) ? pKF.mvKeysUn[realIdxKF]
                                : (realIdxKF >= pKF.NLeft) ? pKF.mvKeysRight[realIdxKF - pKF.NLeft]
                                : pKF.mvKeys[realIdxKF]

                            if mbCheckOrientation {
                                let Fkp = (pKF.mpCamera2 == nil || F.Nleft == -1) ? F.mvKeys[bestIdxF]
                                    : (bestIdxF >= F.Nleft) ? F.mvKeysRight[bestIdxF - F.Nleft]
                                    : F.mvKeys[bestIdxF]

                                let bin = rotationBin(kp.angle, Fkp.angle, factor)
                                rotHist[bin].append(bestIdxF)
                            }
                            nmatches += 1
                        }

                        // C++: `if(bestDist1R<=TH_LOW)` and `if(bestDist1R < mfNNratio*bestDist2R || true)`,
                        // inside the left camera's `if(bestDist1<=TH_LOW)`
                        if bestDist1R <= ORBmatcher.TH_LOW {
                            vpMapPointMatches[bestIdxFR] = pMP

                            let kp = (pKF.mpCamera2 == nil) ? pKF.mvKeysUn[realIdxKF]
                                : (realIdxKF >= pKF.NLeft) ? pKF.mvKeysRight[realIdxKF - pKF.NLeft]
                                : pKF.mvKeys[realIdxKF]

                            if mbCheckOrientation {
                                let Fkp = (F.mpCamera2 == nil) ? F.mvKeys[bestIdxFR]
                                    : (bestIdxFR >= F.Nleft) ? F.mvKeysRight[bestIdxFR - F.Nleft]
                                    : F.mvKeys[bestIdxFR]

                                let bin = rotationBin(kp.angle, Fkp.angle, factor)
                                rotHist[bin].append(bestIdxFR)
                            }
                            nmatches += 1
                        }
                    }
                }

                KFit += 1
                Fit += 1
            } else if vFeatVecKF.keys[KFit] < FFeatVec.keys[Fit] {
                KFit = vFeatVecKF.lowerBound(FFeatVec.keys[Fit])
            } else {
                Fit = FFeatVec.lowerBound(vFeatVecKF.keys[KFit])
            }
        }

        if mbCheckOrientation {
            var ind1 = -1
            var ind2 = -1
            var ind3 = -1

            ComputeThreeMaxima(rotHist, ORBmatcher.HISTO_LENGTH, &ind1, &ind2, &ind3)

            for i in 0..<ORBmatcher.HISTO_LENGTH {
                if i == ind1 || i == ind2 || i == ind3 {
                    continue
                }
                for j in 0..<rotHist[i].count {
                    vpMapPointMatches[rotHist[i][j]] = nil
                    nmatches -= 1
                }
            }
        }

        return nmatches
    }

    /// SearchByProjection(pKF, Scw, vpPoints, vpMatched, th, ratioHamming): loop closing.
    func SearchByProjection(_ pKF: KeyFrame, _ Scw: Sophus.Sim3f, _ vpPoints: [MapPoint?], _ vpMatched: inout [MapPoint?],
                            _ th: Int, _ ratioHamming: Float = 1.0) -> Int {
        // Get Calibration Parameters for later projection (fx, fy, cx, cy are unused in this overload)

        let Tcw = Sophus.SE3f(Scw.rotationMatrix(), Scw.translation() / Scw.scale())
        let Ow = Tcw.inverse().translation()

        // Set of MapPoints already found in the KeyFrame
        var spAlreadyFound = RefSet<MapPoint>()
        for mp in vpMatched {
            if let mp = mp { spAlreadyFound.insert(mp) }
        }

        var nmatches = 0

        // For each Candidate MapPoint Project and Match
        for iMP in 0..<vpPoints.count {
            guard let pMP = vpPoints[iMP] else { continue }

            // Discard Bad MapPoints and already found
            if pMP.isBad() || spAlreadyFound.contains(pMP) {
                continue
            }

            // Get 3D Coords.
            let p3Dw = pMP.GetWorldPos()

            // Transform into Camera Coords.
            let p3Dc = Tcw * p3Dw

            // Depth must be positive
            if p3Dc.z < 0.0 {
                continue
            }

            // Project into Image
            let uv = pKF.mpCamera!.project(p3Dc)

            // Point must be inside the image
            if !pKF.IsInImage(uv.x, uv.y) {
                continue
            }

            // Depth must be inside the scale invariance region of the point
            let maxDistance = pMP.GetMaxDistanceInvariance()
            let minDistance = pMP.GetMinDistanceInvariance()
            let PO = p3Dw - Ow
            let dist = eigenNorm(PO)

            if dist < minDistance || dist > maxDistance {
                continue
            }

            // Viewing angle must be less than 60 deg
            let Pn = pMP.GetNormal()

            if Double(eigenDot(PO, Pn)) < 0.5 * Double(dist) {
                continue
            }

            let nPredictedLevel = pMP.PredictScale(dist, pKF)

            // Search in a radius
            let radius = Float(th) * pKF.mvScaleFactors[nPredictedLevel]

            let vIndices = pKF.GetFeaturesInArea(uv.x, uv.y, radius)

            if vIndices.isEmpty {
                continue
            }

            // Match to the most similar keypoint in the radius
            let dMP = pMP.GetDescriptor()

            var bestDist = 256
            var bestIdx = -1
            for idx in vIndices {
                if vpMatched[idx] != nil {
                    continue
                }

                let kpLevel = pKF.mvKeysUn[idx].octave

                if kpLevel < nPredictedLevel - 1 || kpLevel > nPredictedLevel {
                    continue
                }

                let dist = rowDistance(dMP, 0, pKF.mDescriptors, idx)

                if dist < bestDist {
                    bestDist = dist
                    bestIdx = idx
                }
            }

            // TH_LOW*ratioHamming is an int * float product
            if Float(bestDist) <= Float(ORBmatcher.TH_LOW) * ratioHamming {
                vpMatched[bestIdx] = pMP
                nmatches += 1
            }
        }

        return nmatches
    }

    /// SearchByProjection(pKF, Scw, vpPoints, vpPointsKFs, vpMatched, vpMatchedKF, th, ratioHamming): place recognition.
    func SearchByProjection(_ pKF: KeyFrame, _ Scw: Sophus.Sim3f, _ vpPoints: [MapPoint?], _ vpPointsKFs: [KeyFrame?],
                            _ vpMatched: inout [MapPoint?], _ vpMatchedKF: inout [KeyFrame?], _ th: Int,
                            _ ratioHamming: Float = 1.0) -> Int {
        // Get Calibration Parameters for later projection
        let fx = pKF.fx
        let fy = pKF.fy
        let cx = pKF.cx
        let cy = pKF.cy

        let Tcw = Sophus.SE3f(Scw.rotationMatrix(), Scw.translation() / Scw.scale())
        let Ow = Tcw.inverse().translation()

        // Set of MapPoints already found in the KeyFrame
        var spAlreadyFound = RefSet<MapPoint>()
        for mp in vpMatched {
            if let mp = mp { spAlreadyFound.insert(mp) }
        }

        var nmatches = 0

        // For each Candidate MapPoint Project and Match
        for iMP in 0..<vpPoints.count {
            guard let pMP = vpPoints[iMP] else { continue }
            let pKFi = vpPointsKFs[iMP]

            // Discard Bad MapPoints and already found
            if pMP.isBad() || spAlreadyFound.contains(pMP) {
                continue
            }

            // Get 3D Coords.
            let p3Dw = pMP.GetWorldPos()

            // Transform into Camera Coords.
            let p3Dc = Tcw * p3Dw

            // Depth must be positive
            if p3Dc.z < 0.0 {
                continue
            }

            // Project into Image
            let invz: Float = 1 / p3Dc.z
            let x = p3Dc.x * invz
            let y = p3Dc.y * invz

            // fx*x+cx is contracted into a fused multiply-add
            let u = cx.addingProduct(fx, x)
            let v = cy.addingProduct(fy, y)

            // Point must be inside the image
            if !pKF.IsInImage(u, v) {
                continue
            }

            // Depth must be inside the scale invariance region of the point
            let maxDistance = pMP.GetMaxDistanceInvariance()
            let minDistance = pMP.GetMinDistanceInvariance()
            let PO = p3Dw - Ow
            let dist = eigenNorm(PO)

            if dist < minDistance || dist > maxDistance {
                continue
            }

            // Viewing angle must be less than 60 deg
            let Pn = pMP.GetNormal()

            if Double(eigenDot(PO, Pn)) < 0.5 * Double(dist) {
                continue
            }

            let nPredictedLevel = pMP.PredictScale(dist, pKF)

            // Search in a radius
            let radius = Float(th) * pKF.mvScaleFactors[nPredictedLevel]

            let vIndices = pKF.GetFeaturesInArea(u, v, radius)

            if vIndices.isEmpty {
                continue
            }

            // Match to the most similar keypoint in the radius
            let dMP = pMP.GetDescriptor()

            var bestDist = 256
            var bestIdx = -1
            for idx in vIndices {
                if vpMatched[idx] != nil {
                    continue
                }

                let kpLevel = pKF.mvKeysUn[idx].octave

                if kpLevel < nPredictedLevel - 1 || kpLevel > nPredictedLevel {
                    continue
                }

                let dist = rowDistance(dMP, 0, pKF.mDescriptors, idx)

                if dist < bestDist {
                    bestDist = dist
                    bestIdx = idx
                }
            }

            if Float(bestDist) <= Float(ORBmatcher.TH_LOW) * ratioHamming {
                vpMatched[bestIdx] = pMP
                vpMatchedKF[bestIdx] = pKFi
                nmatches += 1
            }
        }

        return nmatches
    }

    /// SearchForInitialization(F1, F2, vbPrevMatched, vnMatches12, windowSize)
    func SearchForInitialization(_ F1: Frame, _ F2: Frame, _ vbPrevMatched: inout [Point2f], _ vnMatches12: inout [Int],
                                 _ windowSize: Int = 10) -> Int {
        var nmatches = 0
        vnMatches12 = [Int](repeating: -1, count: F1.mvKeysUn.count)

        var rotHist = makeRotHist()
        let factor = rotationHistogramFactor()

        var vMatchedDistance = [Int](repeating: Int(Int32.max), count: F2.mvKeysUn.count)
        var vnMatches21 = [Int](repeating: -1, count: F2.mvKeysUn.count)

        for i1 in 0..<F1.mvKeysUn.count {
            let kp1 = F1.mvKeysUn[i1]
            let level1 = kp1.octave
            if level1 > 0 {
                continue
            }

            let vIndices2 = F2.GetFeaturesInArea(vbPrevMatched[i1].x, vbPrevMatched[i1].y, Float(windowSize), level1, level1)

            if vIndices2.isEmpty {
                continue
            }

            var bestDist = Int(Int32.max)
            var bestDist2 = Int(Int32.max)
            var bestIdx2 = -1

            for i2 in vIndices2 {
                let dist = rowDistance(F1.mDescriptors, i1, F2.mDescriptors, i2)

                if vMatchedDistance[i2] <= dist {
                    continue
                }

                if dist < bestDist {
                    bestDist2 = bestDist
                    bestDist = dist
                    bestIdx2 = i2
                } else if dist < bestDist2 {
                    bestDist2 = dist
                }
            }

            if bestDist <= ORBmatcher.TH_LOW {
                if Float(bestDist) < Float(bestDist2) * mfNNratio {
                    if vnMatches21[bestIdx2] >= 0 {
                        vnMatches12[vnMatches21[bestIdx2]] = -1
                        nmatches -= 1
                    }
                    vnMatches12[i1] = bestIdx2
                    vnMatches21[bestIdx2] = i1
                    vMatchedDistance[bestIdx2] = bestDist
                    nmatches += 1

                    if mbCheckOrientation {
                        let bin = rotationBin(F1.mvKeysUn[i1].angle, F2.mvKeysUn[bestIdx2].angle, factor)
                        rotHist[bin].append(i1)
                    }
                }
            }
        }

        if mbCheckOrientation {
            var ind1 = -1
            var ind2 = -1
            var ind3 = -1

            ComputeThreeMaxima(rotHist, ORBmatcher.HISTO_LENGTH, &ind1, &ind2, &ind3)

            for i in 0..<ORBmatcher.HISTO_LENGTH {
                if i == ind1 || i == ind2 || i == ind3 {
                    continue
                }
                for j in 0..<rotHist[i].count {
                    let idx1 = rotHist[i][j]
                    if vnMatches12[idx1] >= 0 {
                        vnMatches12[idx1] = -1
                        nmatches -= 1
                    }
                }
            }
        }

        // Update prev matched
        for i1 in 0..<vnMatches12.count {
            if vnMatches12[i1] >= 0 {
                let kp = F2.mvKeysUn[vnMatches12[i1]]
                vbPrevMatched[i1] = Point2f(kp.x, kp.y)
            }
        }

        return nmatches
    }

    /// SearchByBoW(pKF1, pKF2, vpMatches12): loop / merge detection.
    func SearchByBoW(_ pKF1: KeyFrame, _ pKF2: KeyFrame, _ vpMatches12: inout [MapPoint?]) -> Int {
        let vKeysUn1 = pKF1.mvKeysUn
        let vFeatVec1 = pKF1.mFeatVec
        let vpMapPoints1 = pKF1.GetMapPointMatches()
        let Descriptors1 = pKF1.mDescriptors

        let vKeysUn2 = pKF2.mvKeysUn
        let vFeatVec2 = pKF2.mFeatVec
        let vpMapPoints2 = pKF2.GetMapPointMatches()
        let Descriptors2 = pKF2.mDescriptors

        vpMatches12 = [MapPoint?](repeating: nil, count: vpMapPoints1.count)
        var vbMatched2 = [Bool](repeating: false, count: vpMapPoints2.count)

        var rotHist = makeRotHist()

        let factor = rotationHistogramFactor()

        var nmatches = 0

        var f1it = 0
        var f2it = 0
        let f1end = vFeatVec1.count
        let f2end = vFeatVec2.count

        while f1it != f1end && f2it != f2end {
            if vFeatVec1.keys[f1it] == vFeatVec2.keys[f2it] {
                let list1 = vFeatVec1.values[f1it]
                let list2 = vFeatVec2.values[f2it]
                for i1 in 0..<list1.count {
                    let idx1 = list1[i1]
                    if pKF1.NLeft != -1 && idx1 >= vKeysUn1.count {
                        continue
                    }

                    guard let pMP1 = vpMapPoints1[idx1] else { continue }
                    if pMP1.isBad() {
                        continue
                    }

                    var bestDist1 = 256
                    var bestIdx2 = -1
                    var bestDist2 = 256

                    for i2 in 0..<list2.count {
                        let idx2 = list2[i2]

                        if pKF2.NLeft != -1 && idx2 >= vKeysUn2.count {
                            continue
                        }

                        let pMP2 = vpMapPoints2[idx2]

                        if vbMatched2[idx2] || pMP2 == nil {
                            continue
                        }

                        if pMP2!.isBad() {
                            continue
                        }

                        let dist = rowDistance(Descriptors1, idx1, Descriptors2, idx2)

                        if dist < bestDist1 {
                            bestDist2 = bestDist1
                            bestDist1 = dist
                            bestIdx2 = idx2
                        } else if dist < bestDist2 {
                            bestDist2 = dist
                        }
                    }

                    if bestDist1 < ORBmatcher.TH_LOW {
                        if Float(bestDist1) < mfNNratio * Float(bestDist2) {
                            vpMatches12[idx1] = vpMapPoints2[bestIdx2]
                            vbMatched2[bestIdx2] = true

                            if mbCheckOrientation {
                                let bin = rotationBin(vKeysUn1[idx1].angle, vKeysUn2[bestIdx2].angle, factor)
                                rotHist[bin].append(idx1)
                            }
                            nmatches += 1
                        }
                    }
                }

                f1it += 1
                f2it += 1
            } else if vFeatVec1.keys[f1it] < vFeatVec2.keys[f2it] {
                f1it = vFeatVec1.lowerBound(vFeatVec2.keys[f2it])
            } else {
                f2it = vFeatVec2.lowerBound(vFeatVec1.keys[f1it])
            }
        }

        if mbCheckOrientation {
            var ind1 = -1
            var ind2 = -1
            var ind3 = -1

            ComputeThreeMaxima(rotHist, ORBmatcher.HISTO_LENGTH, &ind1, &ind2, &ind3)

            for i in 0..<ORBmatcher.HISTO_LENGTH {
                if i == ind1 || i == ind2 || i == ind3 {
                    continue
                }
                for j in 0..<rotHist[i].count {
                    vpMatches12[rotHist[i][j]] = nil
                    nmatches -= 1
                }
            }
        }

        return nmatches
    }

    /// SearchForTriangulation(pKF1, pKF2, vMatchedPairs, bOnlyStereo, bCoarse)
    func SearchForTriangulation(_ pKF1: KeyFrame, _ pKF2: KeyFrame, _ vMatchedPairs: inout [(Int, Int)],
                                _ bOnlyStereo: Bool, _ bCoarse: Bool = false) -> Int {
        let vFeatVec1 = pKF1.mFeatVec
        let vFeatVec2 = pKF2.mFeatVec

        // Compute epipole in second image
        let T1w = pKF1.GetPose()
        let T2w = pKF2.GetPose()
        let Tw2 = pKF2.GetPoseInverse() // for convenience
        let Cw = pKF1.GetCameraCenter()
        let C2 = T2w * Cw

        let ep = pKF2.mpCamera!.project(C2)

        // The C++ declares these before the loops and assigns them per candidate pair (two cameras),
        // so they keep their last value between candidates: var, declared here.
        var T12 = Sophus.SE3f()
        var Tll = Sophus.SE3f(), Tlr = Sophus.SE3f(), Trl = Sophus.SE3f(), Trr = Sophus.SE3f()
        var R12 = Matrix3f.identity // for fastest computation
        var t12 = Vector3f(repeating: 0) // for fastest computation

        var pCamera1 = pKF1.mpCamera!
        var pCamera2 = pKF2.mpCamera!

        if pKF1.mpCamera2 == nil && pKF2.mpCamera2 == nil {
            T12 = T1w * Tw2
            R12 = T12.rotationMatrix()
            t12 = T12.translation()
        } else {
            let Tr1w = pKF1.GetRightPose()
            let Twr2 = pKF2.GetRightPoseInverse()
            Tll = T1w * Tw2
            Tlr = T1w * Twr2
            Trl = Tr1w * Tw2
            Trr = Tr1w * Twr2
        }

        let Rll = Tll.rotationMatrix(), Rlr = Tlr.rotationMatrix(), Rrl = Trl.rotationMatrix(), Rrr = Trr.rotationMatrix()
        let tll = Tll.translation(), tlr = Tlr.translation(), trl = Trl.translation(), trr = Trr.translation()

        // Find matches between not tracked keypoints
        // Matching speed-up by ORB Vocabulary
        // Compare only ORB that share the same node
        var nmatches = 0
        let vbMatched2 = [Bool](repeating: false, count: pKF2.N)   // the C++ never sets it (let in Swift)
        var vMatches12 = [Int](repeating: -1, count: pKF1.N)

        var rotHist = makeRotHist()

        let factor = rotationHistogramFactor()

        var f1it = 0
        var f2it = 0
        let f1end = vFeatVec1.count
        let f2end = vFeatVec2.count

        while f1it != f1end && f2it != f2end {
            if vFeatVec1.keys[f1it] == vFeatVec2.keys[f2it] {
                let list1 = vFeatVec1.values[f1it]
                let list2 = vFeatVec2.values[f2it]
                for i1 in 0..<list1.count {
                    let idx1 = list1[i1]

                    let pMP1 = pKF1.GetMapPoint(idx1)

                    // If there is already a MapPoint skip
                    if pMP1 != nil {
                        continue
                    }

                    let bStereo1 = (pKF1.mpCamera2 == nil && pKF1.mvuRight[idx1] >= 0)

                    if bOnlyStereo {
                        if !bStereo1 {
                            continue
                        }
                    }

                    let kp1 = (pKF1.NLeft == -1) ? pKF1.mvKeysUn[idx1]
                        : (idx1 < pKF1.NLeft) ? pKF1.mvKeys[idx1]
                        : pKF1.mvKeysRight[idx1 - pKF1.NLeft]

                    let bRight1 = (pKF1.NLeft == -1 || idx1 < pKF1.NLeft) ? false : true

                    var bestDist = ORBmatcher.TH_LOW
                    var bestIdx2 = -1

                    for i2 in 0..<list2.count {
                        let idx2 = list2[i2]

                        let pMP2 = pKF2.GetMapPoint(idx2)

                        // If we have already matched or there is a MapPoint skip
                        if vbMatched2[idx2] || pMP2 != nil {
                            continue
                        }

                        let bStereo2 = (pKF2.mpCamera2 == nil && pKF2.mvuRight[idx2] >= 0)

                        if bOnlyStereo {
                            if !bStereo2 {
                                continue
                            }
                        }

                        let dist = rowDistance(pKF1.mDescriptors, idx1, pKF2.mDescriptors, idx2)

                        if dist > ORBmatcher.TH_LOW || dist > bestDist {
                            continue
                        }

                        let kp2 = (pKF2.NLeft == -1) ? pKF2.mvKeysUn[idx2]
                            : (idx2 < pKF2.NLeft) ? pKF2.mvKeys[idx2]
                            : pKF2.mvKeysRight[idx2 - pKF2.NLeft]
                        let bRight2 = (pKF2.NLeft == -1 || idx2 < pKF2.NLeft) ? false : true

                        if !bStereo1 && !bStereo2 && pKF1.mpCamera2 == nil {
                            let distex = ep.x - kp2.x
                            let distey = ep.y - kp2.y
                            // distex*distex+distey*distey is contracted into a fused multiply-add
                            if (distey * distey).addingProduct(distex, distex) < 100 * pKF2.mvScaleFactors[kp2.octave] {
                                continue
                            }
                        }

                        if pKF1.mpCamera2 != nil && pKF2.mpCamera2 != nil {
                            if bRight1 && bRight2 {
                                R12 = Rrr
                                t12 = trr
                                T12 = Trr

                                pCamera1 = pKF1.mpCamera2!
                                pCamera2 = pKF2.mpCamera2!
                            } else if bRight1 && !bRight2 {
                                R12 = Rrl
                                t12 = trl
                                T12 = Trl

                                pCamera1 = pKF1.mpCamera2!
                                pCamera2 = pKF2.mpCamera!
                            } else if !bRight1 && bRight2 {
                                R12 = Rlr
                                t12 = tlr
                                T12 = Tlr

                                pCamera1 = pKF1.mpCamera!
                                pCamera2 = pKF2.mpCamera2!
                            } else {
                                R12 = Rll
                                t12 = tll
                                T12 = Tll

                                pCamera1 = pKF1.mpCamera!
                                pCamera2 = pKF2.mpCamera!
                            }
                        }

                        // MODIFICATION_2
                        if bCoarse || pCamera1.epipolarConstrain(pCamera2, kp1, kp2, R12, t12,
                                                                 pKF1.mvLevelSigma2[kp1.octave],
                                                                 pKF2.mvLevelSigma2[kp2.octave]) {
                            bestIdx2 = idx2
                            bestDist = dist
                        }
                    }

                    if bestIdx2 >= 0 {
                        let kp2 = (pKF2.NLeft == -1) ? pKF2.mvKeysUn[bestIdx2]
                            : (bestIdx2 < pKF2.NLeft) ? pKF2.mvKeys[bestIdx2]
                            : pKF2.mvKeysRight[bestIdx2 - pKF2.NLeft]
                        vMatches12[idx1] = bestIdx2
                        nmatches += 1

                        if mbCheckOrientation {
                            let bin = rotationBin(kp1.angle, kp2.angle, factor)
                            rotHist[bin].append(idx1)
                        }
                    }
                }

                f1it += 1
                f2it += 1
            } else if vFeatVec1.keys[f1it] < vFeatVec2.keys[f2it] {
                f1it = vFeatVec1.lowerBound(vFeatVec2.keys[f2it])
            } else {
                f2it = vFeatVec2.lowerBound(vFeatVec1.keys[f1it])
            }
        }

        if mbCheckOrientation {
            var ind1 = -1
            var ind2 = -1
            var ind3 = -1

            ComputeThreeMaxima(rotHist, ORBmatcher.HISTO_LENGTH, &ind1, &ind2, &ind3)

            for i in 0..<ORBmatcher.HISTO_LENGTH {
                if i == ind1 || i == ind2 || i == ind3 {
                    continue
                }
                for j in 0..<rotHist[i].count {
                    vMatches12[rotHist[i][j]] = -1
                    nmatches -= 1
                }
            }
        }

        vMatchedPairs.removeAll(keepingCapacity: true)
        vMatchedPairs.reserveCapacity(nmatches)

        for i in 0..<vMatches12.count {
            if vMatches12[i] < 0 {
                continue
            }
            vMatchedPairs.append((i, vMatches12[i]))
        }

        return nmatches
    }

    /// SearchBySim3(pKF1, pKF2, vpMatches12, S12, th)
    func SearchBySim3(_ pKF1: KeyFrame, _ pKF2: KeyFrame, _ vpMatches12: inout [MapPoint?], _ S12: Sophus.Sim3f,
                      _ th: Float) -> Int {
        let fx = pKF1.fx
        let fy = pKF1.fy
        let cx = pKF1.cx
        let cy = pKF1.cy

        // Camera 1 & 2 from world
        let T1w = pKF1.GetPose()
        let T2w = pKF2.GetPose()

        // Transformation between cameras
        let S21 = S12.inverse()

        let vpMapPoints1 = pKF1.GetMapPointMatches()
        let N1 = vpMapPoints1.count

        let vpMapPoints2 = pKF2.GetMapPointMatches()
        let N2 = vpMapPoints2.count

        var vbAlreadyMatched1 = [Bool](repeating: false, count: N1)
        var vbAlreadyMatched2 = [Bool](repeating: false, count: N2)

        for i in 0..<N1 {
            if let pMP = vpMatches12[i] {
                vbAlreadyMatched1[i] = true
                let idx2 = pMP.GetIndexInKeyFrame(pKF2).0
                if idx2 >= 0 && idx2 < N2 {
                    vbAlreadyMatched2[idx2] = true
                }
            }
        }

        var vnMatch1 = [Int](repeating: -1, count: N1)
        var vnMatch2 = [Int](repeating: -1, count: N2)

        // Transform from KF1 to KF2 and search
        for i1 in 0..<N1 {
            guard let pMP = vpMapPoints1[i1], !vbAlreadyMatched1[i1] else { continue }

            if pMP.isBad() {
                continue
            }

            let p3Dw = pMP.GetWorldPos()
            let p3Dc1 = T1w * p3Dw
            let p3Dc2 = S21 * p3Dc1

            // Depth must be positive
            if p3Dc2.z < 0.0 {
                continue
            }

            // 1.0/p3Dc2(2) is a double division
            let invz = Float(1.0 / Double(p3Dc2.z))
            let x = p3Dc2.x * invz
            let y = p3Dc2.y * invz

            let u = cx.addingProduct(fx, x)
            let v = cy.addingProduct(fy, y)

            // Point must be inside the image
            if !pKF2.IsInImage(u, v) {
                continue
            }

            let maxDistance = pMP.GetMaxDistanceInvariance()
            let minDistance = pMP.GetMinDistanceInvariance()
            let dist3D = eigenNorm(p3Dc2)

            // Depth must be inside the scale invariance region
            if dist3D < minDistance || dist3D > maxDistance {
                continue
            }

            // Compute predicted octave
            let nPredictedLevel = pMP.PredictScale(dist3D, pKF2)

            // Search in a radius
            let radius = th * pKF2.mvScaleFactors[nPredictedLevel]

            let vIndices = pKF2.GetFeaturesInArea(u, v, radius)

            if vIndices.isEmpty {
                continue
            }

            // Match to the most similar keypoint in the radius
            let dMP = pMP.GetDescriptor()

            var bestDist = Int(Int32.max)
            var bestIdx = -1
            for idx in vIndices {
                let kp = pKF2.mvKeysUn[idx]

                if kp.octave < nPredictedLevel - 1 || kp.octave > nPredictedLevel {
                    continue
                }

                let dist = rowDistance(dMP, 0, pKF2.mDescriptors, idx)

                if dist < bestDist {
                    bestDist = dist
                    bestIdx = idx
                }
            }

            if bestDist <= ORBmatcher.TH_HIGH {
                vnMatch1[i1] = bestIdx
            }
        }

        // Transform from KF2 to KF2 and search
        for i2 in 0..<N2 {
            guard let pMP = vpMapPoints2[i2], !vbAlreadyMatched2[i2] else { continue }

            if pMP.isBad() {
                continue
            }

            let p3Dw = pMP.GetWorldPos()
            let p3Dc2 = T2w * p3Dw
            let p3Dc1 = S12 * p3Dc2

            // Depth must be positive
            if p3Dc1.z < 0.0 {
                continue
            }

            let invz = Float(1.0 / Double(p3Dc1.z))
            let x = p3Dc1.x * invz
            let y = p3Dc1.y * invz

            let u = cx.addingProduct(fx, x)
            let v = cy.addingProduct(fy, y)

            // Point must be inside the image
            if !pKF1.IsInImage(u, v) {
                continue
            }

            let maxDistance = pMP.GetMaxDistanceInvariance()
            let minDistance = pMP.GetMinDistanceInvariance()
            let dist3D = eigenNorm(p3Dc1)

            // Depth must be inside the scale pyramid of the image
            if dist3D < minDistance || dist3D > maxDistance {
                continue
            }

            // Compute predicted octave
            let nPredictedLevel = pMP.PredictScale(dist3D, pKF1)

            // Search in a radius of 2.5*sigma(ScaleLevel)
            let radius = th * pKF1.mvScaleFactors[nPredictedLevel]

            let vIndices = pKF1.GetFeaturesInArea(u, v, radius)

            if vIndices.isEmpty {
                continue
            }

            // Match to the most similar keypoint in the radius
            let dMP = pMP.GetDescriptor()

            var bestDist = Int(Int32.max)
            var bestIdx = -1
            for idx in vIndices {
                let kp = pKF1.mvKeysUn[idx]

                if kp.octave < nPredictedLevel - 1 || kp.octave > nPredictedLevel {
                    continue
                }

                let dist = rowDistance(dMP, 0, pKF1.mDescriptors, idx)

                if dist < bestDist {
                    bestDist = dist
                    bestIdx = idx
                }
            }

            if bestDist <= ORBmatcher.TH_HIGH {
                vnMatch2[i2] = bestIdx
            }
        }

        // Check agreement
        var nFound = 0

        for i1 in 0..<N1 {
            let idx2 = vnMatch1[i1]

            if idx2 >= 0 {
                let idx1 = vnMatch2[idx2]
                if idx1 == i1 {
                    vpMatches12[i1] = vpMapPoints2[idx2]
                    nFound += 1
                }
            }
        }

        return nFound
    }

    /// SearchByProjection(CurrentFrame, LastFrame, th, bMono): motion model tracking.
    func SearchByProjection(_ CurrentFrame: Frame, _ LastFrame: Frame, _ th: Float, _ bMono: Bool) -> Int {
        var nmatches = 0

        // Rotation Histogram (to check rotation consistency)
        var rotHist = makeRotHist()
        let factor = rotationHistogramFactor()

        let Tcw = CurrentFrame.GetPose()
        let twc = Tcw.inverse().translation()

        let Tlw = LastFrame.GetPose()
        let tlc = Tlw * twc

        let bForward = tlc.z > CurrentFrame.mb && !bMono
        let bBackward = -tlc.z > CurrentFrame.mb && !bMono

        for i in 0..<LastFrame.N {
            guard let pMP = LastFrame.mvpMapPoints[i] else { continue }
            if !LastFrame.mvbOutlier[i] {
                // Project
                let x3Dw = pMP.GetWorldPos()
                let x3Dc = Tcw * x3Dw

                // 1.0/x3Dc(2) is a double division
                let invzc = Float(1.0 / Double(x3Dc.z))

                if invzc < 0 {
                    continue
                }

                let uv = CurrentFrame.mpCamera!.project(x3Dc)

                if uv.x < Frame.mnMinX || uv.x > Frame.mnMaxX {
                    continue
                }
                if uv.y < Frame.mnMinY || uv.y > Frame.mnMaxY {
                    continue
                }

                let nLastOctave = (LastFrame.Nleft == -1 || i < LastFrame.Nleft) ? LastFrame.mvKeys[i].octave
                    : LastFrame.mvKeysRight[i - LastFrame.Nleft].octave

                // Search in a window. Size depends on scale
                let radius = th * CurrentFrame.mvScaleFactors[nLastOctave]

                let vIndices2: [Int]

                if bForward {
                    vIndices2 = CurrentFrame.GetFeaturesInArea(uv.x, uv.y, radius, nLastOctave)
                } else if bBackward {
                    vIndices2 = CurrentFrame.GetFeaturesInArea(uv.x, uv.y, radius, 0, nLastOctave)
                } else {
                    vIndices2 = CurrentFrame.GetFeaturesInArea(uv.x, uv.y, radius, nLastOctave - 1, nLastOctave + 1)
                }

                if vIndices2.isEmpty {
                    continue
                }

                let dMP = pMP.GetDescriptor()

                var bestDist = 256
                var bestIdx2 = -1

                for i2 in vIndices2 {
                    if let mp = CurrentFrame.mvpMapPoints[i2] {
                        if mp.Observations() > 0 {
                            continue
                        }
                    }

                    if CurrentFrame.Nleft == -1 && CurrentFrame.mvuRight[i2] > 0 {
                        // uv(0) - mbf*invzc is contracted into a fused multiply-add
                        let ur = uv.x.addingProduct(-CurrentFrame.mbf, invzc)
                        let er = abs(ur - CurrentFrame.mvuRight[i2])
                        if er > radius {
                            continue
                        }
                    }

                    let dist = rowDistance(dMP, 0, CurrentFrame.mDescriptors, i2)

                    if dist < bestDist {
                        bestDist = dist
                        bestIdx2 = i2
                    }
                }

                if bestDist <= ORBmatcher.TH_HIGH {
                    CurrentFrame.mvpMapPoints[bestIdx2] = pMP
                    nmatches += 1

                    if mbCheckOrientation {
                        let kpLF = (LastFrame.Nleft == -1) ? LastFrame.mvKeysUn[i]
                            : (i < LastFrame.Nleft) ? LastFrame.mvKeys[i]
                            : LastFrame.mvKeysRight[i - LastFrame.Nleft]

                        let kpCF = (CurrentFrame.Nleft == -1) ? CurrentFrame.mvKeysUn[bestIdx2]
                            : (bestIdx2 < CurrentFrame.Nleft) ? CurrentFrame.mvKeys[bestIdx2]
                            : CurrentFrame.mvKeysRight[bestIdx2 - CurrentFrame.Nleft]
                        let bin = rotationBin(kpLF.angle, kpCF.angle, factor)
                        rotHist[bin].append(bestIdx2)
                    }
                }
                if CurrentFrame.Nleft != -1 {
                    let x3Dr = CurrentFrame.GetRelativePoseTrl() * x3Dc
                    // (the C++ projects with mpCamera here, the left camera, not mpCamera2: kept)
                    let uv = CurrentFrame.mpCamera!.project(x3Dr)

                    let nLastOctave = (LastFrame.Nleft == -1 || i < LastFrame.Nleft) ? LastFrame.mvKeys[i].octave
                        : LastFrame.mvKeysRight[i - LastFrame.Nleft].octave

                    // Search in a window. Size depends on scale
                    let radius = th * CurrentFrame.mvScaleFactors[nLastOctave]

                    let vIndices2: [Int]

                    if bForward {
                        vIndices2 = CurrentFrame.GetFeaturesInArea(uv.x, uv.y, radius, nLastOctave, -1, true)
                    } else if bBackward {
                        vIndices2 = CurrentFrame.GetFeaturesInArea(uv.x, uv.y, radius, 0, nLastOctave, true)
                    } else {
                        vIndices2 = CurrentFrame.GetFeaturesInArea(uv.x, uv.y, radius, nLastOctave - 1, nLastOctave + 1, true)
                    }

                    let dMP = pMP.GetDescriptor()

                    var bestDist = 256
                    var bestIdx2 = -1

                    for i2 in vIndices2 {
                        if let mp = CurrentFrame.mvpMapPoints[i2 + CurrentFrame.Nleft] {
                            if mp.Observations() > 0 {
                                continue
                            }
                        }

                        let dist = rowDistance(dMP, 0, CurrentFrame.mDescriptors, i2 + CurrentFrame.Nleft)

                        if dist < bestDist {
                            bestDist = dist
                            bestIdx2 = i2
                        }
                    }

                    if bestDist <= ORBmatcher.TH_HIGH {
                        CurrentFrame.mvpMapPoints[bestIdx2 + CurrentFrame.Nleft] = pMP
                        nmatches += 1
                        if mbCheckOrientation {
                            let kpLF = (LastFrame.Nleft == -1) ? LastFrame.mvKeysUn[i]
                                : (i < LastFrame.Nleft) ? LastFrame.mvKeys[i]
                                : LastFrame.mvKeysRight[i - LastFrame.Nleft]

                            let kpCF = CurrentFrame.mvKeysRight[bestIdx2]

                            let bin = rotationBin(kpLF.angle, kpCF.angle, factor)
                            rotHist[bin].append(bestIdx2 + CurrentFrame.Nleft)
                        }
                    }
                }
            }
        }

        // Apply rotation consistency
        if mbCheckOrientation {
            var ind1 = -1
            var ind2 = -1
            var ind3 = -1

            ComputeThreeMaxima(rotHist, ORBmatcher.HISTO_LENGTH, &ind1, &ind2, &ind3)

            for i in 0..<ORBmatcher.HISTO_LENGTH {
                if i != ind1 && i != ind2 && i != ind3 {
                    for j in 0..<rotHist[i].count {
                        CurrentFrame.mvpMapPoints[rotHist[i][j]] = nil
                        nmatches -= 1
                    }
                }
            }
        }

        return nmatches
    }

    /// SearchByProjection(CurrentFrame, pKF, sAlreadyFound, th, ORBdist): relocalisation.
    func SearchByProjection(_ CurrentFrame: Frame, _ pKF: KeyFrame, _ sAlreadyFound: RefSet<MapPoint>, _ th: Float,
                            _ ORBdist: Int) -> Int {
        var nmatches = 0

        let Tcw = CurrentFrame.GetPose()
        let Ow = Tcw.inverse().translation()

        // Rotation Histogram (to check rotation consistency)
        var rotHist = makeRotHist()
        let factor = rotationHistogramFactor()

        let vpMPs = pKF.GetMapPointMatches()

        for i in 0..<vpMPs.count {
            guard let pMP = vpMPs[i] else { continue }

            if !pMP.isBad() && !sAlreadyFound.contains(pMP) {
                // Project
                let x3Dw = pMP.GetWorldPos()
                let x3Dc = Tcw * x3Dw

                let uv = CurrentFrame.mpCamera!.project(x3Dc)

                if uv.x < Frame.mnMinX || uv.x > Frame.mnMaxX {
                    continue
                }
                if uv.y < Frame.mnMinY || uv.y > Frame.mnMaxY {
                    continue
                }

                // Compute predicted scale level
                let PO = x3Dw - Ow
                let dist3D = eigenNorm(PO)

                let maxDistance = pMP.GetMaxDistanceInvariance()
                let minDistance = pMP.GetMinDistanceInvariance()

                // Depth must be inside the scale pyramid of the image
                if dist3D < minDistance || dist3D > maxDistance {
                    continue
                }

                let nPredictedLevel = pMP.PredictScale(dist3D, CurrentFrame)

                // Search in a window
                let radius = th * CurrentFrame.mvScaleFactors[nPredictedLevel]

                let vIndices2 = CurrentFrame.GetFeaturesInArea(uv.x, uv.y, radius, nPredictedLevel - 1, nPredictedLevel + 1)

                if vIndices2.isEmpty {
                    continue
                }

                let dMP = pMP.GetDescriptor()

                var bestDist = 256
                var bestIdx2 = -1

                for i2 in vIndices2 {
                    if CurrentFrame.mvpMapPoints[i2] != nil {
                        continue
                    }

                    let dist = rowDistance(dMP, 0, CurrentFrame.mDescriptors, i2)

                    if dist < bestDist {
                        bestDist = dist
                        bestIdx2 = i2
                    }
                }

                if bestDist <= ORBdist {
                    CurrentFrame.mvpMapPoints[bestIdx2] = pMP
                    nmatches += 1

                    if mbCheckOrientation {
                        // C++: pKF->mvKeysUn[i].angle, past the end for a right-image index (two cameras)
                        let angleKF = i < pKF.mvKeysUn.count ? pKF.mvKeysUn[i].angle : pKF.mvKeysRight[i - pKF.NLeft].angle
                        let bin = rotationBin(angleKF, CurrentFrame.mvKeysUn[bestIdx2].angle, factor)
                        rotHist[bin].append(bestIdx2)
                    }
                }
            }
        }

        if mbCheckOrientation {
            var ind1 = -1
            var ind2 = -1
            var ind3 = -1

            ComputeThreeMaxima(rotHist, ORBmatcher.HISTO_LENGTH, &ind1, &ind2, &ind3)

            for i in 0..<ORBmatcher.HISTO_LENGTH {
                if i != ind1 && i != ind2 && i != ind3 {
                    for j in 0..<rotHist[i].count {
                        CurrentFrame.mvpMapPoints[rotHist[i][j]] = nil
                        nmatches -= 1
                    }
                }
            }
        }

        return nmatches
    }

    /// Fuse(pKF, vpMapPoints, th, bRight): project map points into a keyframe and fuse duplicates.
    /// bRight: project into the right camera of a two-camera keyframe (E5).
    @discardableResult
    func Fuse(_ pKF: KeyFrame, _ vpMapPoints: [MapPoint?], _ th: Float = 3.0, _ bRight: Bool = false) -> Int {
        let pCamera: GeometricCamera
        let Tcw: Sophus.SE3f
        let Ow: Vector3f

        if bRight {
            Tcw = pKF.GetRightPose()
            Ow = pKF.GetRightCameraCenter()
            pCamera = pKF.mpCamera2!
        } else {
            Tcw = pKF.GetPose()
            Ow = pKF.GetCameraCenter()
            pCamera = pKF.mpCamera!
        }

        let bf = pKF.mbf

        var nFused = 0

        let nMPs = vpMapPoints.count

        for i in 0..<nMPs {
            guard let pMP = vpMapPoints[i] else { continue }

            if pMP.isBad() {
                continue
            } else if pMP.IsInKeyFrame(pKF) {
                continue
            }

            let p3Dw = pMP.GetWorldPos()
            let p3Dc = Tcw * p3Dw

            // Depth must be positive
            if p3Dc.z < 0.0 {
                continue
            }

            let invz: Float = 1 / p3Dc.z

            let uv = pCamera.project(p3Dc)

            // Point must be inside the image
            if !pKF.IsInImage(uv.x, uv.y) {
                continue
            }

            // uv(0)-bf*invz is contracted into a fused multiply-add
            let ur = uv.x.addingProduct(-bf, invz)

            let maxDistance = pMP.GetMaxDistanceInvariance()
            let minDistance = pMP.GetMinDistanceInvariance()
            let PO = p3Dw - Ow
            let dist3D = eigenNorm(PO)

            // Depth must be inside the scale pyramid of the image
            if dist3D < minDistance || dist3D > maxDistance {
                continue
            }

            // Viewing angle must be less than 60 deg
            let Pn = pMP.GetNormal()

            if Double(eigenDot(PO, Pn)) < 0.5 * Double(dist3D) {
                continue
            }

            let nPredictedLevel = pMP.PredictScale(dist3D, pKF)

            // Search in a radius
            let radius = th * pKF.mvScaleFactors[nPredictedLevel]

            let vIndices = pKF.GetFeaturesInArea(uv.x, uv.y, radius, bRight)

            if vIndices.isEmpty {
                continue
            }

            // Match to the most similar keypoint in the radius

            let dMP = pMP.GetDescriptor()

            var bestDist = 256
            var bestIdx = -1
            for var idx in vIndices {
                let kp = (pKF.NLeft == -1) ? pKF.mvKeysUn[idx]
                    : (!bRight) ? pKF.mvKeys[idx]
                    : pKF.mvKeysRight[idx]

                let kpLevel = kp.octave

                if kpLevel < nPredictedLevel - 1 || kpLevel > nPredictedLevel {
                    continue
                }

                // C++ reads pKF->mvuRight[idx] with the right camera's own index (before idx += NLeft);
                // the vector has Nleft entries in a two-camera keyframe, so an index past it is an
                // out-of-range read there: treated as "no stereo measurement" here.
                if idx < pKF.mvuRight.count && pKF.mvuRight[idx] >= 0 {
                    // Check reprojection error in stereo
                    let kpx = kp.x
                    let kpy = kp.y
                    let kpr = pKF.mvuRight[idx]
                    let ex = uv.x - kpx
                    let ey = uv.y - kpy
                    let er = ur - kpr
                    // ex*ex+ey*ey+er*er is fma(er, er, fma(ex, ex, ey*ey))
                    let e2 = (ey * ey).addingProduct(ex, ex).addingProduct(er, er)

                    if Double(e2 * pKF.mvInvLevelSigma2[kpLevel]) > 7.8 {
                        continue
                    }
                } else {
                    let kpx = kp.x
                    let kpy = kp.y
                    let ex = uv.x - kpx
                    let ey = uv.y - kpy
                    let e2 = (ey * ey).addingProduct(ex, ex)

                    if Double(e2 * pKF.mvInvLevelSigma2[kpLevel]) > 5.99 {
                        continue
                    }
                }

                if bRight { idx += pKF.NLeft }

                let dist = rowDistance(dMP, 0, pKF.mDescriptors, idx)

                if dist < bestDist {
                    bestDist = dist
                    bestIdx = idx
                }
            }

            // If there is already a MapPoint replace otherwise add new measurement
            if bestDist <= ORBmatcher.TH_LOW {
                if let pMPinKF = pKF.GetMapPoint(bestIdx) {
                    if !pMPinKF.isBad() {
                        if pMPinKF.Observations() > pMP.Observations() {
                            pMP.Replace(pMPinKF)
                        } else {
                            pMPinKF.Replace(pMP)
                        }
                    }
                } else {
                    pMP.AddObservation(pKF, bestIdx)
                    pKF.AddMapPoint(pMP, bestIdx)
                }
                nFused += 1
            }
        }

        return nFused
    }

    /// Fuse(pKF, Scw, vpPoints, th, vpReplacePoint): loop fusion with a Sim3.
    @discardableResult
    func Fuse(_ pKF: KeyFrame, _ Scw: Sophus.Sim3f, _ vpPoints: [MapPoint?], _ th: Float,
              _ vpReplacePoint: inout [MapPoint?]) -> Int {
        // Decompose Scw
        let Tcw = Sophus.SE3f(Scw.rotationMatrix(), Scw.translation() / Scw.scale())
        let Ow = Tcw.inverse().translation()

        // Set of MapPoints already found in the KeyFrame
        let spAlreadyFound = pKF.GetMapPoints()

        var nFused = 0

        let nPoints = vpPoints.count

        // For each candidate MapPoint project and match
        for iMP in 0..<nPoints {
            guard let pMP = vpPoints[iMP] else { continue }

            // Discard Bad MapPoints and already found
            if pMP.isBad() || spAlreadyFound.contains(pMP) {
                continue
            }

            // Get 3D Coords.
            let p3Dw = pMP.GetWorldPos()

            // Transform into Camera Coords.
            let p3Dc = Tcw * p3Dw

            // Depth must be positive
            if p3Dc.z < 0.0 {
                continue
            }

            // Project into Image
            let uv = pKF.mpCamera!.project(p3Dc)

            // Point must be inside the image
            if !pKF.IsInImage(uv.x, uv.y) {
                continue
            }

            // Depth must be inside the scale pyramid of the image
            let maxDistance = pMP.GetMaxDistanceInvariance()
            let minDistance = pMP.GetMinDistanceInvariance()
            let PO = p3Dw - Ow
            let dist3D = eigenNorm(PO)

            if dist3D < minDistance || dist3D > maxDistance {
                continue
            }

            // Viewing angle must be less than 60 deg
            let Pn = pMP.GetNormal()

            if Double(eigenDot(PO, Pn)) < 0.5 * Double(dist3D) {
                continue
            }

            // Compute predicted scale level
            let nPredictedLevel = pMP.PredictScale(dist3D, pKF)

            // Search in a radius
            let radius = th * pKF.mvScaleFactors[nPredictedLevel]

            let vIndices = pKF.GetFeaturesInArea(uv.x, uv.y, radius)

            if vIndices.isEmpty {
                continue
            }

            // Match to the most similar keypoint in the radius

            let dMP = pMP.GetDescriptor()

            var bestDist = Int(Int32.max)
            var bestIdx = -1
            for idx in vIndices {
                let kpLevel = pKF.mvKeysUn[idx].octave

                if kpLevel < nPredictedLevel - 1 || kpLevel > nPredictedLevel {
                    continue
                }

                let dist = rowDistance(dMP, 0, pKF.mDescriptors, idx)

                if dist < bestDist {
                    bestDist = dist
                    bestIdx = idx
                }
            }

            // If there is already a MapPoint replace otherwise add new measurement
            if bestDist <= ORBmatcher.TH_LOW {
                if let pMPinKF = pKF.GetMapPoint(bestIdx) {
                    if !pMPinKF.isBad() {
                        vpReplacePoint[iMP] = pMPinKF
                    }
                } else {
                    pMP.AddObservation(pKF, bestIdx)
                    pKF.AddMapPoint(pMP, bestIdx)
                }
                nFused += 1
            }
        }

        return nFused
    }

    /// ComputeThreeMaxima(histo, L, ind1, ind2, ind3)
    func ComputeThreeMaxima(_ histo: [[Int]], _ L: Int, _ ind1: inout Int, _ ind2: inout Int, _ ind3: inout Int) {
        var max1 = 0
        var max2 = 0
        var max3 = 0

        for i in 0..<L {
            let s = histo[i].count
            if s > max1 {
                max3 = max2
                max2 = max1
                max1 = s
                ind3 = ind2
                ind2 = ind1
                ind1 = i
            } else if s > max2 {
                max3 = max2
                max2 = s
                ind3 = ind2
                ind2 = i
            } else if s > max3 {
                max3 = s
                ind3 = i
            }
        }

        // 0.1f*(float)max1: float product, int converted to float for the comparison
        if Float(max2) < Float(0.1) * Float(max1) {
            ind2 = -1
            ind3 = -1
        } else if Float(max3) < Float(0.1) * Float(max1) {
            ind3 = -1
        }
    }
}
