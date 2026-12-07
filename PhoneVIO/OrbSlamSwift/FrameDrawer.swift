//
//  FrameDrawer.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of the data part of ORB-SLAM3's FrameDrawer (src/FrameDrawer.cc, include/FrameDrawer.h,
//  commit 4452a3c; README.md E13a): FrameDrawer::Update(Tracking*), which copies what the
//  viewer shows of the current frame (keypoints, which of them track map points or VO points, the
//  initialisation matches, the projected local map, the state), under the FrameDrawer mutex.
//  Changes: no drawing. DrawFrame / DrawRightFrame / DrawTextInfo (OpenCV drawing) become
//  Snapshot(), a value-type copy of the members DrawFrame reads (FrameDrawerSnapshot), which the
//  app draws itself (E13b, not in OrbSlamSwift). The FrameDrawer keeps no image (mIm): the app has
//  the camera image. Map points are given as their ids and positions (value types), never as
//  references, so that the app holds nothing of the map.
//  - The initialisation matches: Tracking::Track calls FrameDrawer::Update only in its tracking branch (the call in
//    the initialisation branch is commented out in Tracking.cc), so in a real run mLastProcessedState is never
//    NOT_INITIALIZED at Update, mvIniKeys / mvIniMatches stay empty and the snapshot's state is never
//    NOT_INITIALIZED: the C++ viewer shows no initialisation lines either. The branch is translated and checked
//    (the check calls Update itself on a tracker that is initialising).
//  - Two-camera frames: the C++ loop reads mvCurrentKeys[i] for i >= the left count (past the left keys); here the
//    right keypoint of index i - left count is taken (mmMatchedInImage only; DrawFrame does not draw it).
//  - Threads: Update and Snapshot take mMutex as the C++. In the sequential mode (OrbSlamOptions.threads off)
//    CppMutex does nothing, so the caller must not call Snapshot while System.Track* runs on another thread: call
//    it on the tracking thread (e.g. after Track* returns) or serialise the two. With threads on, a viewer thread
//    may call it.
//  Checked while the port was written (Update and DrawFrame / DrawRightFrame of the ORIGINAL C++ FrameDrawer on
//  the dumped tracker state of 5 real runs: identical). That check needs a verification hook at the end of Update,
//  which is not part of the C++ and not in this port, so it is not among scripts/oss_check.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

/// What FrameDrawer::DrawFrame reads, copied at the time of the call (E13a).
struct FrameDrawerSnapshot {
    /// Tracking::eTrackingState of the frame (mState)
    var state: Int = 0
    var onlyTracking = false
    /// both: two-camera frames (mvCurrentKeysRight is set)
    var both = false
    var currentKeys: [ORBKeyPoint] = []
    var currentKeysRight: [ORBKeyPoint] = []
    /// mvbMap / mvbVO: the keypoint tracks a map point / a VO point (localisation mode)
    var isMap: [Bool] = []
    var isVO: [Bool] = []
    var nTracked = 0
    var nTrackedVO = 0
    /// mvIniKeys, mvIniMatches (initialisation: the lines DrawFrame draws)
    var iniKeys: [ORBKeyPoint] = []
    var iniMatches: [Int] = []
    var currentDepth: [Float] = []
    var thDepth: Float = 0
    /// mmProjectPoints / mmMatchedInImage of the frame, keyed by map point id
    var projectPoints: [(id: Int, point: Point2f)] = []
    var matchedInImage: [(id: Int, point: Point2f)] = []
    /// The atlas' map count and the current map's keyframes and points (DrawTextInfo)
    var nMaps = 0
    var nKFs = 0
    var nMPs = 0
    init() {}
}

/// FrameDrawer (data only).
final class FrameDrawer {
    /// std::mutex mMutex (E9)
    let mMutex = CppMutex()
    weak var mpAtlas: Atlas?
    var both = false

    var N = 0
    var mvCurrentKeys: [ORBKeyPoint] = []
    var mvCurrentKeysRight: [ORBKeyPoint] = []
    var mvbMap: [Bool] = []
    var mvbVO: [Bool] = []
    var mbOnlyTracking = false
    var mnTracked = 0
    var mnTrackedVO = 0
    var mvIniKeys: [ORBKeyPoint] = []
    var mvIniMatches: [Int] = []
    var mState: Int = Tracking.eTrackingState.SYSTEM_NOT_READY.rawValue
    var mvCurrentDepth: [Float] = []
    var mThDepth: Float = 0
    var mmProjectPoints = SortedMap<Int, Point2f>()
    var mmMatchedInImage = SortedMap<Int, Point2f>()

    /// FrameDrawer(Atlas* pAtlas)
    init(_ pAtlas: Atlas) {
        mpAtlas = pAtlas
    }

    /// FrameDrawer::Update(Tracking *pTracker): called by Tracking::Track after each frame.
    /// (Not copied: mIm / mImRight; mCurrentFrame / mvpLocalMap / mvMatchedKeys / mvpMatchedMPs / mvOutlierKeys /
    /// mvpOutlierMPs, which the C++ copies but DrawFrame never draws; mvTracks, declared in FrameDrawer.h but never
    /// written in this ORB-SLAM3 version, so always empty.)
    func Update(_ pTracker: Tracking) {
        mMutex.lock()
        defer { mMutex.unlock() }
        mvCurrentKeys = pTracker.mCurrentFrame.mvKeys
        mThDepth = pTracker.mCurrentFrame.mThDepth
        mvCurrentDepth = pTracker.mCurrentFrame.mvDepth

        if both {
            mvCurrentKeysRight = pTracker.mCurrentFrame.mvKeysRight
            N = mvCurrentKeys.count + mvCurrentKeysRight.count
        } else {
            N = mvCurrentKeys.count
        }

        mvbVO = [Bool](repeating: false, count: N)
        mvbMap = [Bool](repeating: false, count: N)
        mbOnlyTracking = pTracker.mbOnlyTracking

        // Variables for the new visualization
        mmProjectPoints = pTracker.mCurrentFrame.mmProjectPoints
        mmMatchedInImage = SortedMap<Int, Point2f>()

        if pTracker.mLastProcessedState == .NOT_INITIALIZED {
            mvIniKeys = pTracker.mInitialFrame.mvKeys
            mvIniMatches = pTracker.mvIniMatches
        } else if pTracker.mLastProcessedState == .OK {
            let mps = pTracker.mCurrentFrame.mvpMapPoints
            let outliers = pTracker.mCurrentFrame.mvbOutlier
            // C++: for i < N, with mvCurrentKeys[i] (for two-camera frames i >= left count would read past
            // the left keys: here it reads the right keys, the keypoint of that map point).
            let nLeft = mvCurrentKeys.count
            for i in 0..<min(N, mps.count) {
                if let pMP = mps[i] {
                    if !(i < outliers.count && outliers[i]) {
                        if pMP.Observations() > 0 {
                            mvbMap[i] = true
                        } else {
                            mvbVO[i] = true
                        }
                        let k = i < nLeft ? mvCurrentKeys[i] : mvCurrentKeysRight[i - nLeft]
                        mmMatchedInImage[pMP.mnId] = Point2f(k.x, k.y)
                    }
                }
            }
        }
        mState = pTracker.mLastProcessedState.rawValue
    }

    /// What DrawFrame / DrawRightFrame / DrawTextInfo would draw, as values. Like DrawFrame it turns
    /// SYSTEM_NOT_READY into NO_IMAGES_YET after reading it, and it counts the tracked keypoints of the
    /// left image (mnTracked / mnTrackedVO; the right image's are isMap / isVO at index i + left count).
    /// Only the members DrawFrame copies in the given state are filled.
    func Snapshot() -> FrameDrawerSnapshot {
        var s = FrameDrawerSnapshot()
        mMutex.lock()
        s.state = mState
        if mState == Tracking.eTrackingState.SYSTEM_NOT_READY.rawValue {
            mState = Tracking.eTrackingState.NO_IMAGES_YET.rawValue
        }
        s.onlyTracking = mbOnlyTracking
        s.both = both
        if mState == Tracking.eTrackingState.NOT_INITIALIZED.rawValue {
            s.currentKeys = mvCurrentKeys
            s.iniKeys = mvIniKeys
            s.iniMatches = mvIniMatches
            if both { s.currentKeysRight = mvCurrentKeysRight }
        } else if mState == Tracking.eTrackingState.OK.rawValue {
            s.currentKeys = mvCurrentKeys
            s.isVO = mvbVO
            s.isMap = mvbMap
            s.projectPoints = mmProjectPoints.map { (id: $0.key, point: $0.value) }
            s.matchedInImage = mmMatchedInImage.map { (id: $0.key, point: $0.value) }
            s.currentDepth = mvCurrentDepth
            s.thDepth = mThDepth
            if both { s.currentKeysRight = mvCurrentKeysRight }
        } else if mState == Tracking.eTrackingState.LOST.rawValue {
            s.currentKeys = mvCurrentKeys
            if both { s.currentKeysRight = mvCurrentKeysRight }
        }
        mMutex.unlock()

        if s.state == Tracking.eTrackingState.OK.rawValue {
            // DrawFrame's counting loop (n = number of left keypoints)
            mnTracked = 0
            mnTrackedVO = 0
            for i in 0..<s.currentKeys.count where s.isVO[i] || s.isMap[i] {
                if s.isMap[i] { mnTracked += 1 } else { mnTrackedVO += 1 }
            }
            s.nTracked = mnTracked
            s.nTrackedVO = mnTrackedVO
            // DrawTextInfo
            if let atlas = mpAtlas {
                s.nMaps = atlas.CountMaps()
                s.nKFs = atlas.KeyFramesInMap()
                s.nMPs = atlas.MapPointsInMap()
            }
        }
        return s
    }
}
