//
//  FrameStereo.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The per-frame stereo and depth association of ORB-SLAM3's Frame (src/Frame.cc, commit 4452a3c),
//  as free functions, so that wiring them into Frame / Tracking is mechanical (README.md E1-E5):
//  Frame::ComputeStereoMatches, Frame::ComputeStereoFishEyeMatches (with the cv::BFMatcher
//  knnMatch it calls), Frame::ComputeStereoFromRGBD, Frame::UnprojectStereo,
//  Frame::UnprojectStereoFishEye, Frame::isInFrustumChecks, the Nleft != -1 branches of
//  Frame::AssignFeaturesToGrid and Frame::GetFeaturesInArea, the stereo-fisheye constructor's
//  left / right split, and the depth conversion of Tracking::GrabImageRGBD / newParameterLoader.
//  Changes: methods become free functions that take the members they read and return what they
//  write (list below). Pyramids are the port's tight levels (ORBExtractor.pyramid); the C++
//  mvImagePyramid[level] is the ROI inside the padded buffer, so the coordinates are the same and
//  no offset is needed. The C++ cuts the SAD patches with rowRange / colRange, which throw
//  (CV_Assert) outside the ROI, so the padding is never read; for extractor keypoints the patches
//  are always inside (a keypoint lies >= 19 px from the border of its level, a right keypoint of
//  level l +- 1 therefore >= 15.8 px at level l, and the patches reach 10 px), the port skips a
//  keypoint where the C++ would throw. ComputeStereoMatches: the C++ reads vDistIdx[size / 2] of an
//  empty vector when no pair survives (undefined; the value is then unused because the loop after
//  it does not run): the port skips that step. ComputeStereoFishEyeMatches: unmatched entries of
//  mvStereo3Dpoints are uninitialised Eigen vectors in the C++, zero here; the knnMatch of OpenCV
//  throws when the right image has no keypoints in its lapping area while the left has some
//  (rowRange gives a 0 x 0 Mat, batchDistance asserts on its 0 columns), the port returns no
//  matches then. The constructor's vconcat throws as well when the left image has no keypoints
//  and the right has some; the port's concatenation does not.
//  Exactness: same operation order and float / double as the C++ (FMA contraction where clang
//  contracts); checked bit for bit against the compiled C++ by scripts/stereo_check.
//
//  ---- Functions, C++ members they map, and wiring --------------------------------------------
//
//  frameComputeStereoMatches            Frame::ComputeStereoMatches()
//      reads  mvKeys, mDescriptors, mvKeysRight, mDescriptorsRight, mpORBextractorLeft/Right
//             ->mvImagePyramid (ORBExtractor.pyramid), mvScaleFactors, mvInvScaleFactors, mb, mbf
//      writes mvuRight, mvDepth (N entries)
//      wiring: stereo constructor, after UndistortKeyPoints(): (mvuRight, mvDepth) = ...
//      mb: the C++ constructor runs ComputeStereoMatches before `mb = mbf / fx`, so maxD = mbf / mb
//      reads an uninitialised member (undefined; in Tracking it usually still holds the previous
//      frame's value, on the first frame it is garbage). The stereo constructor passes 0 on the very
//      first frame (maxD infinite, what the C++ does there in practice: zero-filled memory) and
//      mbf / K(0,0), the previous frame's value, after that (Frame.swift, 5 Dec 2026; before, it passed
//      mbf / K(0,0) on the first frame too and had one stereo point more than the C++ there).
//  frameComputeStereoFromRGBD           Frame::ComputeStereoFromRGBD(imDepth)
//      reads  mvKeys, mvKeysUn, mbf, imDepth (CV_32F, metres)
//      writes mvuRight, mvDepth
//      wiring: RGB-D constructor, after UndistortKeyPoints(). The depth image must have the grey
//      image's size (the C++ at<float>(v, u) does not check; a phone LiDAR map of 256 x 192 has to
//      be resized first). Depth is looked up at mvKeys (distorted), mvuRight uses mvKeysUn.
//      +inf passes `d > 0` as in the C++ (map points at infinity follow): give non-finite depth
//      as 0. NaN and <= 0 are rejected.
//  trackingDepthMapFactor / trackingConvertDepth
//             Tracking::newParameterLoader (mDepthMapFactor = 1 / RGBD.DepthMapFactor) and
//             Tracking::GrabImageRGBD (imDepth.convertTo(CV_32F, mDepthMapFactor)) for 16-bit
//             depth. A CV_32F depth (metres, as ARKit gives it) is converted only when
//             |mDepthMapFactor - 1| > 1e-5, as fma(x, mDepthMapFactor, 0) (OpenCV's scaled
//             convert; equal to the product except that -0 becomes +0), else used as it is.
//  frameUnprojectStereo                 Frame::UnprojectStereo(i, x3D)
//      reads  mvDepth, mvKeysUn, cx, cy, invfx, invfy (statics), mRwc, mOw. Frame.swift already
//      has the same method (Frame.UnprojectStereo); this copy is the checked reference.
//  frameComputeStereoFishEyeMatches     Frame::ComputeStereoFishEyeMatches()
//      reads  mvKeys, mvKeysRight, mDescriptors, mDescriptorsRight (left / right rows, before the
//             vconcat), monoLeft, monoRight, mvLevelSigma2, mpCamera (KannalaBrandt8), mpCamera2,
//             mRlr, mtlr
//      writes mvLeftToRightMatch (Nleft), mvRightToLeftMatch (Nright), mvDepth (Nleft),
//             mvuRight (Nleft, all -1), mvStereo3Dpoints (Nleft), mnCloseMPs = 0
//      wiring: fisheye stereo constructor (frameStereoFishEyeConstructorSteps lists the order).
//  cvBFMatcherKnnMatchHamming           cv::BFMatcher(NORM_HAMMING).knnMatch(q, t, matches, k)
//                                       (Frame::BFmatcher, static)
//  frameAssignFeaturesToGrid            Frame::AssignFeaturesToGrid() incl. Nleft != -1
//      reads  N, Nleft, mvKeys, mvKeysUn, mvKeysRight, mnMinX, mnMinY, mfGridElementWidthInv,
//             mfGridElementHeightInv (statics)
//      writes mGrid, mGridRight (cells i * FRAME_GRID_ROWS + j, as Frame.swift)
//      wiring: Frame.AssignFeaturesToGrid calls it.
//  frameGetFeaturesInArea               Frame::GetFeaturesInArea(x, y, r, minLevel, maxLevel, bRight)
//      reads  N, Nleft, mvKeys, mvKeysUn, mvKeysRight, mGrid, mGridRight, the grid statics
//      wiring: Frame.GetFeaturesInArea calls it (both branches).
//  frameIsInFrustumChecks               Frame::isInFrustumChecks(pMP, viewingCosLimit, bRight)
//      reads  frame.mRcw, mtcw, mRwc, mOw, mpCamera, the bound statics, mnScaleLevels,
//             mfLogScaleFactor (through MapPoint.PredictScale), mpCamera2, mTlr, mTrl
//      writes the MapPoint's mTrackProj{X,Y}[R], mnTrackScaleLevel[R], mTrackViewCos[R],
//             mTrackDepth[R]
//  frameIsInFrustumStereo               the Nleft != -1 branch of Frame::isInFrustum. (The
//                                       Nleft == -1 branch, with mTrackProjXR = u - mbf / z, is
//                                       Frame.isInFrustum already.)
//  frameUnprojectStereoFishEye          Frame::UnprojectStereoFishEye(i): mRwc * p + mOw
//  frameStereoRelativePose              Frame fisheye constructor: mTlr = Tlr, mTrl = mTlr.inverse(),
//                                       mRlr = mTlr.rotationMatrix(), mtlr = mTlr.translation()
//
//  Constructor order to keep when wiring (Frame.cc):
//   stereo:  ExtractORB(0, imLeft, 0, 0) and ExtractORB(1, imRight, 0, 0) (lapping area {0, 0},
//            not the monocular {0, 1000}); N = mvKeys.size; return if empty; UndistortKeyPoints;
//            ComputeStereoMatches; mvpMapPoints, mvbOutlier; first frame: ComputeImageBounds and the
//            statics; mb = mbf / fx; velocity; Nleft = Nright = -1, empty match vectors,
//            monoLeft = monoRight = -1; AssignFeaturesToGrid.
//   RGB-D:   ExtractORB(0, imGray, 0, 0); N; return if empty; UndistortKeyPoints;
//            ComputeStereoFromRGBD(imDepth); then as stereo (no mnCloseMPs reset).
//   fisheye: ExtractORB per camera with KannalaBrandt8.mvLappingArea of camera 1 / camera 2;
//            Nleft = mvKeys.size, Nright = mvKeysRight.size, N = Nleft + Nright; return if N == 0;
//            first frame: ComputeImageBounds and statics; mb = mbf / fx; frameStereoRelativePose;
//            ComputeStereoFishEyeMatches; mDescriptors = left rows + right rows (vconcat);
//            mvpMapPoints, mvbOutlier (N); AssignFeaturesToGrid (Nleft branch: mvKeys / mvKeysRight,
//            not mvKeysUn); UndistortKeyPoints. With the zero distortion that Tracking passes for
//            KannalaBrandt8 (Settings::needToUndistort is false for stereo) this sets
//            mvKeysUn = mvKeys, i.e. Nleft entries, not N (as the C++; nothing reads more).
//
//  Wired (4 Dec 2026): Frame.swift holds the second-camera members (mvKeysRight, mDescriptorsRight,
//  mpORBextractorRight, mpCamera2, mTlr / mTrl / mRlr / mtlr, the match vectors, mvStereo3Dpoints,
//  mGridRight, imgLeft / imgRight) and the GetRelativePose* getters, and calls these functions from
//  its stereo, RGB-D and two-camera constructors, AssignFeaturesToGrid, GetFeaturesInArea,
//  isInFrustum(Checks) and UnprojectStereoFishEye; MapPoint.swift has the Nleft != -1 branch of
//  MapPoint(Pos, pMap, pFrame, idxF). The wired Frame is checked against the C++ Frame (whole
//  frame life: constructors with and without pPrevF, copy, BoW, queries, map points, isInFrustum)
//  by scripts/oss_check/frame (`build.sh <folder> <out> stereo`).
//
//  frameGetFeaturesInArea copies each grid cell as the C++ does (`const vector<size_t> vCell = ...`).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  OpenCV (cv::BFMatcher::knnMatch, cv::batchDistance, Mat::convertTo; modules/features2d/src/
//  matchers.cpp, modules/core/src/batch_distance.cpp, modules/core/src/convert_scale.simd.hpp of
//  OpenCV 4.10.0): Apache 2 licence, Copyright (C) 2000-2022 Intel Corporation and others,
//  OpenCV Foundation.
//

import Foundation
import simd

/// One level of an ORBExtractor pyramid (tight, row stride = width).
typealias FramePyramidLevel = (width: Int, height: Int, pixels: [UInt8])

// MARK: - Pinhole stereo

/// Frame::ComputeStereoMatches. Returns (mvuRight, mvDepth), N = mvKeys.count entries.
func frameComputeStereoMatches(_ mvKeys: [ORBKeyPoint], _ mDescriptors: [UInt8],
                               _ mvKeysRight: [ORBKeyPoint], _ mDescriptorsRight: [UInt8],
                               _ leftPyramid: [FramePyramidLevel], _ rightPyramid: [FramePyramidLevel],
                               _ mvScaleFactors: [Float], _ mvInvScaleFactors: [Float],
                               _ mb: Float, _ mbf: Float) -> (mvuRight: [Float], mvDepth: [Float]) {
    let N = mvKeys.count
    var mvuRight = [Float](repeating: -1.0, count: N)
    var mvDepth = [Float](repeating: -1.0, count: N)

    let thOrbDist = (ORBmatcher.TH_HIGH + ORBmatcher.TH_LOW) / 2

    let nRows = leftPyramid[0].height

    // Assign keypoints to row table
    var vRowIndices = [[Int]](repeating: [], count: nRows)

    let Nr = mvKeysRight.count

    for iR in 0..<Nr {
        let kp = mvKeysRight[iR]
        let kpY = kp.y
        let r: Float = 2.0 * mvScaleFactors[mvKeysRight[iR].octave]
        let maxr = cppInt((kpY + r).rounded(.up))
        let minr = cppInt((kpY - r).rounded(.down))

        var yi = minr
        while yi <= maxr {
            vRowIndices[yi].append(iR)
            yi += 1
        }
    }

    // Set limits for search
    let minZ = mb
    let minD: Float = 0
    let maxD = mbf / minZ

    // For each left keypoint search a match in the right image
    var vDistIdx: [(Int, Int)] = []
    vDistIdx.reserveCapacity(N)

    for iL in 0..<N {
        let kpL = mvKeys[iL]
        let levelL = kpL.octave
        let vL = kpL.y
        let uL = kpL.x

        let vCandidates = vRowIndices[cppInt(vL)]

        if vCandidates.isEmpty {
            continue
        }

        let minU = uL - maxD
        let maxU = uL - minD

        if maxU < 0 {
            continue
        }

        var bestDist = ORBmatcher.TH_HIGH
        var bestIdxR = 0

        let dL = mDescriptors[(iL * 32)..<(iL * 32 + 32)]

        // Compare descriptor to right keypoints
        for iC in 0..<vCandidates.count {
            let iR = vCandidates[iC]
            let kpR = mvKeysRight[iR]

            if kpR.octave < levelL - 1 || kpR.octave > levelL + 1 {
                continue
            }

            let uR = kpR.x

            if uR >= minU && uR <= maxU {
                let dR = mDescriptorsRight[(iR * 32)..<(iR * 32 + 32)]
                let dist = orbDescriptorDistance(dL, dR)

                if dist < bestDist {
                    bestDist = dist
                    bestIdxR = iR
                }
            }
        }

        // Subpixel match by correlation
        if bestDist < thOrbDist {
            // coordinates in image pyramid at keypoint scale
            let uR0 = mvKeysRight[bestIdxR].x
            let scaleFactor = mvInvScaleFactors[kpL.octave]
            let scaleduL = (kpL.x * scaleFactor).rounded(.toNearestOrAwayFromZero)
            let scaledvL = (kpL.y * scaleFactor).rounded(.toNearestOrAwayFromZero)
            let scaleduR0 = (uR0 * scaleFactor).rounded(.toNearestOrAwayFromZero)

            // sliding window search
            let w = 5
            let levL = leftPyramid[kpL.octave]
            let levR = rightPyramid[kpL.octave]
            // IL = rows [scaledvL - w, scaledvL + w], cols [scaleduL - w, scaleduL + w]
            let ilRow0 = cppInt(scaledvL - Float(w)), ilRow1 = cppInt(scaledvL + Float(w + 1))
            let ilCol0 = cppInt(scaleduL - Float(w)), ilCol1 = cppInt(scaleduL + Float(w + 1))
            // The C++ rowRange / colRange throw outside the level (never for extractor keypoints).
            if ilRow0 < 0 || ilRow1 > levL.height || ilCol0 < 0 || ilCol1 > levL.width || ilRow1 > levR.height {
                continue
            }

            var bestDist2 = Int(Int32.max)  // the C++ inner `int bestDist = INT_MAX` (shadows the outer one)
            var bestincR = 0
            let L = 5
            var vDists = [Float](repeating: 0, count: 2 * L + 1)

            let iniu = scaleduR0 + Float(L) - Float(w)
            let endu = scaleduR0 + Float(L) + Float(w) + 1
            if iniu < 0 || endu >= Float(levR.width) {
                continue
            }
            // Lowest column read: scaleduR0 - L - w (the C++ colRange would throw below 0).
            if cppInt(scaleduR0 + Float(-L) - Float(w)) < 0 {
                continue
            }

            for incR in -L...L {
                let c0 = cppInt(scaleduR0 + Float(incR) - Float(w))
                // cv::norm(IL, IR, NORM_L1) of 8-bit patches: an exact integer sum, returned as double.
                var sum = 0
                levL.pixels.withUnsafeBufferPointer { pl in
                    levR.pixels.withUnsafeBufferPointer { pr in
                        for rr in ilRow0..<ilRow1 {
                            let ol = rr * levL.width + ilCol0
                            let orr = rr * levR.width + c0
                            for cc in 0..<(2 * w + 1) {
                                let a = Int(pl[ol + cc]), b = Int(pr[orr + cc])
                                sum += a > b ? a - b : b - a
                            }
                        }
                    }
                }
                let dist = Float(Double(sum))
                if dist < Float(bestDist2) {
                    bestDist2 = cppInt(dist)
                    bestincR = incR
                }

                vDists[L + incR] = dist
            }

            if bestincR == -L || bestincR == L {
                continue
            }

            // Sub-pixel match (Parabola fitting)
            let dist1 = vDists[L + bestincR - 1]
            let dist2 = vDists[L + bestincR]
            let dist3 = vDists[L + bestincR + 1]

            // dist1 + dist3 - 2 * dist2 is contracted by clang (fma(-2, dist2, dist1 + dist3)).
            let deltaR: Float = (dist1 - dist3) / (2.0 * (dist1 + dist3).addingProduct(-2.0, dist2))

            if deltaR < -1 || deltaR > 1 {
                continue
            }

            // Re-scaled coordinate
            var bestuR: Float = mvScaleFactors[kpL.octave] * ((scaleduR0 + Float(bestincR)) + deltaR)

            var disparity: Float = (uL - bestuR)

            if disparity >= minD && disparity < maxD {
                if disparity <= 0 {
                    disparity = Float(0.01)
                    bestuR = Float(Double(uL) - 0.01)  // uL - 0.01 is a double expression
                }
                mvDepth[iL] = mbf / disparity
                mvuRight[iL] = bestuR
                vDistIdx.append((bestDist2, iL))
            }
        }
    }

    // std::sort of pair<int,int>: the second members are distinct, so any correct sort gives this order.
    vDistIdx.sort { $0.0 != $1.0 ? $0.0 < $1.0 : $0.1 < $1.1 }
    if vDistIdx.isEmpty {
        return (mvuRight, mvDepth)  // the C++ reads vDistIdx[0] of an empty vector here; unused
    }
    let median = Float(vDistIdx[vDistIdx.count / 2].0)
    let thDist: Float = (Float(1.5) * Float(1.4)) * median

    var i = vDistIdx.count - 1
    while i >= 0 {
        if Float(vDistIdx[i].0) < thDist {
            break
        } else {
            mvuRight[vDistIdx[i].1] = -1
            mvDepth[vDistIdx[i].1] = -1
        }
        i -= 1
    }
    return (mvuRight, mvDepth)
}

// MARK: - RGB-D

/// Tracking::newParameterLoader: mDepthMapFactor from Settings::depthMapFactor().
func trackingDepthMapFactor(_ settingsDepthMapFactor: Float) -> Float {
    if abs(settingsDepthMapFactor) < 1e-5 {
        return 1
    }
    return Float(1.0) / settingsDepthMapFactor
}

/// Tracking::GrabImageRGBD: imDepth.convertTo(imDepth, CV_32F, mDepthMapFactor) for a 16-bit depth
/// image (TUM / LiDAR PNG). OpenCV's cvt_32f computes fma(src, a, 0) in float, which equals the
/// rounded product.
func trackingConvertDepth(_ raw: [UInt16], _ mDepthMapFactor: Float) -> [Float] {
    raw.map { Float($0) * mDepthMapFactor }
}

/// Frame::ComputeStereoFromRGBD. imDepth: CV_32F depth (row stride = width). Returns (mvuRight, mvDepth).
func frameComputeStereoFromRGBD(_ mvKeys: [ORBKeyPoint], _ mvKeysUn: [ORBKeyPoint],
                                _ imDepth: [Float], _ width: Int, _ mbf: Float) -> (mvuRight: [Float], mvDepth: [Float]) {
    let N = mvKeys.count
    var mvuRight = [Float](repeating: -1, count: N)
    var mvDepth = [Float](repeating: -1, count: N)

    for i in 0..<N {
        let kp = mvKeys[i]
        let kpU = mvKeysUn[i]

        let v = kp.y
        let u = kp.x

        // imDepth.at<float>(v, u): the float coordinates are converted to int (truncation).
        // The C++ does not check the bounds (undefined behaviour for a depth image smaller than the
        // grey image); the port treats such a pixel as having no depth.
        let idx = cppInt(v) * width + cppInt(u)
        if idx < 0 || idx >= imDepth.count { continue }
        let d = imDepth[idx]

        if d > 0 {
            mvDepth[i] = d
            mvuRight[i] = kpU.x - mbf / d
        }
    }
    return (mvuRight, mvDepth)
}

/// Frame::UnprojectStereo. Returns the world point, or nil where the C++ returns false.
func frameUnprojectStereo(_ i: Int, _ mvDepth: [Float], _ mvKeysUn: [ORBKeyPoint],
                          _ cx: Float, _ cy: Float, _ invfx: Float, _ invfy: Float,
                          _ mRwc: Matrix3f, _ mOw: Vector3f) -> Vector3f? {
    let z = mvDepth[i]
    if z > 0 {
        let u = mvKeysUn[i].x
        let v = mvKeysUn[i].y
        let x = (u - cx) * z * invfx
        let y = (v - cy) * z * invfy
        let x3Dc = Vector3f(x, y, z)
        return lieMatMul(mRwc, x3Dc) + mOw
    } else {
        return nil
    }
}

// MARK: - Fisheye stereo

/// cv::DMatch, as knnMatch fills it (imgIdx is 0: one train set).
struct CvDMatch: Equatable {
    var queryIdx: Int
    var trainIdx: Int
    var imgIdx: Int
    var distance: Float
}

/// cv::BFMatcher(NORM_HAMMING).knnMatch(query, train, matches, k) with one train set, no mask,
/// compactResult false (OpenCV 4.10: DescriptorMatcher::knnMatch -> BFMatcher::knnMatchImpl ->
/// batchDistance with K = min(k, train rows) and BatchDistInvoker's insertion into the K best:
/// strict `<`, so of equal distances the lower train index comes first). Descriptors are rows of
/// 32 bytes. An empty query gives no lists (OpenCV returns early). An empty train set gives one
/// empty list per query, as OpenCV does for a 0 x 32 train Mat; for a 0 x 0 Mat (what rowRange and
/// ORBextractor produce when there are no rows) OpenCV throws in batchDistance instead.
func cvBFMatcherKnnMatchHamming(_ query: ArraySlice<UInt8>, _ train: ArraySlice<UInt8>, _ k: Int) -> [[CvDMatch]] {
    let nq = query.count / 32, nt = train.count / 32
    if nq == 0 { return [] }
    if nt == 0 { return [[CvDMatch]](repeating: [], count: nq) }
    let K = min(k, nt)
    var matches: [[CvDMatch]] = []
    matches.reserveCapacity(nq)
    let q0 = query.startIndex, t0 = train.startIndex
    for qi in 0..<nq {
        var dist = [Int](repeating: Int(Int32.max), count: K)
        var nidx = [Int](repeating: -1, count: K)
        let dq = query[(q0 + qi * 32)..<(q0 + qi * 32 + 32)]
        for j in 0..<nt {
            let d = orbDescriptorDistance(dq, train[(t0 + j * 32)..<(t0 + j * 32 + 32)])
            if d < dist[K - 1] {
                var kk = K - 2
                while kk >= 0 && dist[kk] > d {
                    nidx[kk + 1] = nidx[kk]
                    dist[kk + 1] = dist[kk]
                    kk -= 1
                }
                nidx[kk + 1] = j
                dist[kk + 1] = d
            }
        }
        var mq: [CvDMatch] = []
        for kk in 0..<K {
            if nidx[kk] < 0 { break }
            mq.append(CvDMatch(queryIdx: qi, trainIdx: nidx[kk], imgIdx: 0, distance: Float(dist[kk])))
        }
        matches.append(mq)
    }
    return matches
}

/// Result of Frame::ComputeStereoFishEyeMatches (the members it writes).
struct FrameFishEyeStereo {
    var mvLeftToRightMatch: [Int]
    var mvRightToLeftMatch: [Int]
    var mvDepth: [Float]
    var mvuRight: [Float]
    var mvStereo3Dpoints: [Vector3f]
    var mnCloseMPs: Int
}

/// Frame::ComputeStereoFishEyeMatches. mDescriptors / mDescriptorsRight are the left and right rows
/// before the vconcat of the constructor.
func frameComputeStereoFishEyeMatches(_ mvKeys: [ORBKeyPoint], _ mvKeysRight: [ORBKeyPoint],
                                      _ mDescriptors: [UInt8], _ mDescriptorsRight: [UInt8],
                                      _ monoLeft: Int, _ monoRight: Int, _ mvLevelSigma2: [Float],
                                      _ mpCamera: KannalaBrandt8, _ mpCamera2: GeometricCamera,
                                      _ mRlr: Matrix3f, _ mtlr: Vector3f) -> FrameFishEyeStereo {
    let Nleft = mvKeys.count, Nright = mvKeysRight.count

    //Speed it up by matching keypoints in the lapping area
    let stereoDescLeft = mDescriptors[(monoLeft * 32)..<(Nleft * 32)]
    let stereoDescRight = mDescriptorsRight[(monoRight * 32)..<(Nright * 32)]

    var r = FrameFishEyeStereo(mvLeftToRightMatch: [Int](repeating: -1, count: Nleft),
                               mvRightToLeftMatch: [Int](repeating: -1, count: Nright),
                               mvDepth: [Float](repeating: -1.0, count: Nleft),
                               mvuRight: [Float](repeating: -1, count: Nleft),
                               mvStereo3Dpoints: [Vector3f](repeating: Vector3f(repeating: 0), count: Nleft),
                               mnCloseMPs: 0)

    //Perform a brute force between Keypoint in the left and right image
    let matches = cvBFMatcherKnnMatchHamming(stereoDescLeft, stereoDescRight, 2)

    var nMatches = 0
    var descMatches = 0

    //Check matches using Lowe's ratio
    for m in matches {
        // (*it)[1].distance * 0.7 is a double product
        if m.count >= 2 && Double(m[0].distance) < Double(m[1].distance) * 0.7 {
            //For every good match, check parallax and reprojection error to discard spurious matches
            var p3D = Vector3f(repeating: 0)
            descMatches += 1
            let iL = m[0].queryIdx + monoLeft, iR = m[0].trainIdx + monoRight
            let sigma1 = mvLevelSigma2[mvKeys[iL].octave], sigma2 = mvLevelSigma2[mvKeysRight[iR].octave]
            let depth = mpCamera.TriangulateMatches(mpCamera2, mvKeys[iL], mvKeysRight[iR], mRlr, mtlr, sigma1, sigma2, &p3D)
            if depth > 0.0001 {
                r.mvLeftToRightMatch[iL] = iR
                r.mvRightToLeftMatch[iR] = iL
                r.mvStereo3Dpoints[iL] = p3D
                r.mvDepth[iL] = depth
                nMatches += 1
            }
        }
    }
    _ = nMatches
    _ = descMatches
    return r
}

/// The fisheye constructor's relative pose: (mTlr, mTrl, mRlr, mtlr).
func frameStereoRelativePose(_ Tlr: Sophus.SE3f) -> (mTlr: Sophus.SE3f, mTrl: Sophus.SE3f, mRlr: Matrix3f, mtlr: Vector3f) {
    let mTlr = Tlr
    let mTrl = mTlr.inverse()
    let mRlr = mTlr.rotationMatrix()
    let mtlr = mTlr.translation()
    return (mTlr, mTrl, mRlr, mtlr)
}

/// Frame::UnprojectStereoFishEye(i): mRwc * mvStereo3Dpoints[i] + mOw.
func frameUnprojectStereoFishEye(_ i: Int, _ mvStereo3Dpoints: [Vector3f], _ mRwc: Matrix3f, _ mOw: Vector3f) -> Vector3f {
    lieMatMul(mRwc, mvStereo3Dpoints[i]) + mOw
}

// MARK: - Grid

/// Frame::PosInGrid with the statics as arguments (round = std::round, half away from zero).
@inline(__always) private func framePosInGrid(_ kp: ORBKeyPoint, _ mnMinX: Float, _ mnMinY: Float,
                                              _ widthInv: Float, _ heightInv: Float) -> (Int, Int)? {
    let posX = cppInt(((kp.x - mnMinX) * widthInv).rounded(.toNearestOrAwayFromZero))
    let posY = cppInt(((kp.y - mnMinY) * heightInv).rounded(.toNearestOrAwayFromZero))

    //Keypoint's coordinates are undistorted, which could cause to go out of the image
    if posX < 0 || posX >= FRAME_GRID_COLS || posY < 0 || posY >= FRAME_GRID_ROWS {
        return nil
    }
    return (posX, posY)
}

/// Frame::AssignFeaturesToGrid, both branches. Returns (mGrid, mGridRight), each with all
/// FRAME_GRID_COLS * FRAME_GRID_ROWS cells (cell i * FRAME_GRID_ROWS + j); mGridRight stays empty
/// for Nleft == -1.
func frameAssignFeaturesToGrid(_ N: Int, _ Nleft: Int, _ mvKeys: [ORBKeyPoint], _ mvKeysUn: [ORBKeyPoint],
                               _ mvKeysRight: [ORBKeyPoint], _ mnMinX: Float, _ mnMinY: Float,
                               _ mfGridElementWidthInv: Float, _ mfGridElementHeightInv: Float)
    -> (mGrid: [[Int]], mGridRight: [[Int]]) {
    var mGrid = [[Int]](repeating: [], count: FRAME_GRID_COLS * FRAME_GRID_ROWS)
    var mGridRight = [[Int]](repeating: [], count: FRAME_GRID_COLS * FRAME_GRID_ROWS)

    for i in 0..<N {
        let kp = (Nleft == -1) ? mvKeysUn[i] : (i < Nleft) ? mvKeys[i] : mvKeysRight[i - Nleft]

        if let (nGridPosX, nGridPosY) = framePosInGrid(kp, mnMinX, mnMinY, mfGridElementWidthInv, mfGridElementHeightInv) {
            if Nleft == -1 || i < Nleft {
                mGrid[nGridPosX * FRAME_GRID_ROWS + nGridPosY].append(i)
            } else {
                mGridRight[nGridPosX * FRAME_GRID_ROWS + nGridPosY].append(i - Nleft)
            }
        }
    }
    return (mGrid, mGridRight)
}

/// Frame::GetFeaturesInArea, both branches (Nleft == -1: mvKeysUn; otherwise mvKeys / mvKeysRight).
func frameGetFeaturesInArea(_ x: Float, _ y: Float, _ r: Float, _ minLevel: Int, _ maxLevel: Int, _ bRight: Bool,
                            _ N: Int, _ Nleft: Int, _ mvKeys: [ORBKeyPoint], _ mvKeysUn: [ORBKeyPoint],
                            _ mvKeysRight: [ORBKeyPoint], _ mGrid: [[Int]], _ mGridRight: [[Int]],
                            _ mnMinX: Float, _ mnMinY: Float,
                            _ mfGridElementWidthInv: Float, _ mfGridElementHeightInv: Float) -> [Int] {
    var vIndices: [Int] = []
    vIndices.reserveCapacity(N)

    let factorX = r
    let factorY = r

    let nMinCellX = max(0, cppInt(((x - mnMinX - factorX) * mfGridElementWidthInv).rounded(.down)))
    if nMinCellX >= FRAME_GRID_COLS {
        return vIndices
    }

    let nMaxCellX = min(FRAME_GRID_COLS - 1, cppInt(((x - mnMinX + factorX) * mfGridElementWidthInv).rounded(.up)))
    if nMaxCellX < 0 {
        return vIndices
    }

    let nMinCellY = max(0, cppInt(((y - mnMinY - factorY) * mfGridElementHeightInv).rounded(.down)))
    if nMinCellY >= FRAME_GRID_ROWS {
        return vIndices
    }

    let nMaxCellY = min(FRAME_GRID_ROWS - 1, cppInt(((y - mnMinY + factorY) * mfGridElementHeightInv).rounded(.up)))
    if nMaxCellY < 0 {
        return vIndices
    }

    let bCheckLevels = (minLevel > 0) || (maxLevel >= 0)

    var ix = nMinCellX
    while ix <= nMaxCellX {
        var iy = nMinCellY
        while iy <= nMaxCellY {
            // The C++ mGridRight is a fixed array of empty vectors for a frame with Nleft == -1; the port's
            // Frame keeps it empty (no cells) then, so a right-camera query finds nothing.
            let vCell = (!bRight) ? mGrid[ix * FRAME_GRID_ROWS + iy]
                                  : (mGridRight.isEmpty ? [] : mGridRight[ix * FRAME_GRID_ROWS + iy])
            if vCell.isEmpty {
                iy += 1
                continue
            }

            for j in 0..<vCell.count {
                let kpUn = (Nleft == -1) ? mvKeysUn[vCell[j]] : (!bRight) ? mvKeys[vCell[j]] : mvKeysRight[vCell[j]]
                if bCheckLevels {
                    if kpUn.octave < minLevel {
                        continue
                    }
                    if maxLevel >= 0 {
                        if kpUn.octave > maxLevel {
                            continue
                        }
                    }
                }

                let distx = kpUn.x - x
                let disty = kpUn.y - y

                if abs(distx) < factorX && abs(disty) < factorY {
                    vIndices.append(vCell[j])
                }
            }
            iy += 1
        }
        ix += 1
    }

    return vIndices
}

// MARK: - Frustum (two cameras)

/// Frame::isInFrustumChecks(pMP, viewingCosLimit, bRight). frame supplies mRcw, mtcw, mRwc, mOw,
/// mpCamera, the bound statics and (for PredictScale) mnScaleLevels / mfLogScaleFactor.
func frameIsInFrustumChecks(_ pMP: MapPoint, _ viewingCosLimit: Float, _ bRight: Bool, _ frame: Frame,
                            _ mpCamera2: GeometricCamera, _ mTlr: Sophus.SE3f, _ mTrl: Sophus.SE3f) -> Bool {
    // 3D in absolute coordinates
    let P = pMP.GetWorldPos()

    let mR: Matrix3f
    let mt: Vector3f, twc: Vector3f
    if bRight {
        let Rrl = mTrl.rotationMatrix()
        let trl = mTrl.translation()
        mR = lieMatMul(Rrl, frame.mRcw)
        mt = lieMatMul(Rrl, frame.mtcw) + trl
        twc = lieMatMul(frame.mRwc, mTlr.translation()) + frame.mOw
    } else {
        mR = frame.mRcw
        mt = frame.mtcw
        twc = frame.mOw
    }

    // 3D in camera coordinates
    let Pc = lieMatMul(mR, P) + mt
    let Pc_dist = eigenNorm(Pc)
    let PcZ = Pc.z

    // Check positive depth
    if PcZ < 0.0 {
        return false
    }

    // Project in image and check it is not outside
    let uv: Vector2f
    if bRight { uv = mpCamera2.project(Pc) } else { uv = frame.mpCamera!.project(Pc) }

    if uv.x < Frame.mnMinX || uv.x > Frame.mnMaxX {
        return false
    }
    if uv.y < Frame.mnMinY || uv.y > Frame.mnMaxY {
        return false
    }

    // Check distance is in the scale invariance region of the MapPoint
    let maxDistance = pMP.GetMaxDistanceInvariance()
    let minDistance = pMP.GetMinDistanceInvariance()
    let PO = P - twc
    let dist = eigenNorm(PO)

    if dist < minDistance || dist > maxDistance {
        return false
    }

    // Check viewing angle
    let Pn = pMP.GetNormal()

    let viewCos = eigenDot(PO, Pn) / dist

    if viewCos < viewingCosLimit {
        return false
    }

    // Predict scale in the image
    let nPredictedLevel = pMP.PredictScale(dist, frame)

    if bRight {
        pMP.mTrackProjXR = uv.x
        pMP.mTrackProjYR = uv.y
        pMP.mnTrackScaleLevelR = nPredictedLevel
        pMP.mTrackViewCosR = viewCos
        pMP.mTrackDepthR = Pc_dist
    } else {
        pMP.mTrackProjX = uv.x
        pMP.mTrackProjY = uv.y
        pMP.mnTrackScaleLevel = nPredictedLevel
        pMP.mTrackViewCos = viewCos
        pMP.mTrackDepth = Pc_dist
    }

    return true
}

/// The Nleft != -1 branch of Frame::isInFrustum.
func frameIsInFrustumStereo(_ pMP: MapPoint, _ viewingCosLimit: Float, _ frame: Frame,
                            _ mpCamera2: GeometricCamera, _ mTlr: Sophus.SE3f, _ mTrl: Sophus.SE3f) -> Bool {
    pMP.mbTrackInView = false
    pMP.mbTrackInViewR = false
    pMP.mnTrackScaleLevel = -1
    pMP.mnTrackScaleLevelR = -1

    pMP.mbTrackInView = frameIsInFrustumChecks(pMP, viewingCosLimit, false, frame, mpCamera2, mTlr, mTrl)
    pMP.mbTrackInViewR = frameIsInFrustumChecks(pMP, viewingCosLimit, true, frame, mpCamera2, mTlr, mTrl)

    return pMP.mbTrackInView || pMP.mbTrackInViewR
}
