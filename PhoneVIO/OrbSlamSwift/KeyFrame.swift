//
//  KeyFrame.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's KeyFrame (src/KeyFrame.cc, include/KeyFrame.h, commit 4452a3c):
//  the constructor from a Frame, pose / velocity / IMU accessors, ComputeBoW, the covisibility
//  graph (AddConnection, EraseConnection, UpdateConnections, UpdateBestCovisibles,
//  GetConnectedKeyFrames, GetVectorCovisibleKeyFrames, GetBestCovisibilityKeyFrames,
//  GetCovisiblesByWeight, GetWeight), the spanning tree (AddChild, EraseChild, ChangeParent,
//  GetChilds, GetParent, hasChild), loop / merge edges, map point associations, GetFeaturesInArea,
//  IsInImage, SetNotErase / SetErase / SetBadFlag / isBad, ComputeSceneMedianDepth, map access,
//  SetNewBias / biases, ProjectPointDistort / ProjectPointUnDistort.
//  Changes: the mutexes are CppMutex members, locked where the C++ has its unique_lock (threads mode
//  only, E9; no-ops in the sequential default). std::set<KeyFrame*> / std::map<KeyFrame*, int>
//  become RefSet / RefMap ordered by mnId (C++: by address, PORTING.md). Read-only members that
//  are const in C++ are `let` where the constructor sets them. The right camera (NLeft / NRight,
//  mvKeysRight, mGridRight, GetRightPose / PoseInverse / CameraCenter / Rotation / Translation,
//  GetFeaturesInArea with bRight) is in (E1-E5); the atlas-file backups are members (E6); the
//  viewer's mHalfBaseline is dropped. ComputeSceneMedianDepth reads its map points from the copy
//  taken under the locks (the C++ re-reads the member: the same in sequential mode).
//  ReplaceMapPointMatch and EraseMapPointMatch(MapPoint) take mMutexFeatures, which the C++ does not
//  (integration of layer 3, PORTING.md X5): a mapper-thread write into the copy-on-write mvpMapPoints
//  while Tracking copies it (GetMapPointMatches in UpdateLocalPoints) can free the buffer under the
//  reader (Thread Sanitizer, RGB-D threads mode). No-op in the sequential default.
//  The static KeyFrame.mMutexInertialLinks (new, not in the C++) guards the writes of mPrevKF / mNextKF
//  and the viewer's read of mNextKF (the C++ reads and writes them unlocked; Thread Sanitizer reported
//  MapDrawer.Snapshot against KeyFrameCulling and CreateNewKeyFrame in a Thread Sanitizer run made while the
//  port was written; that check is not among scripts/oss_check).
//  Deviations: (1) UpdateBestCovisibles / UpdateConnections sort vector<pair<int,KeyFrame*>> with
//  std::sort; pairs compare (weight, pointer) in C++, here (weight, mnId) with libcxxSort. (2)
//  ComputeSceneMedianDepth returns 0 when the keyframe has keypoints but no map point (the C++
//  reads vDepths[(size_t)(0 - 1) / q], i.e. the 4 bytes before the reserved buffer, undefined; on
//  glibc that is the upper half of the chunk size field, 0.0f, and zero-filled memory gives 0.0f
//  too; with -1 LocalMapping::CreateNewMapPoints skipped neighbours that the C++ uses, advio-15).
//  (3) mpImuPreintegrated is shared with the frame (pointer copy as in the C++). (4) Members the
//  C++ constructor leaves uninitialised (mLoopScore, mRelocScore, mMergeScore, mnMergeQuery,
//  mnMergeWords, mnMergeForKF, mfScaleMerge, mfScale) start at 0, as zero-filled memory gives;
//  KeyFrameDatabase::DetectRelocalizationCandidates reads mRelocScore before any query wrote it
//  (see KeyFrameDatabase.swift). Float expressions follow clang's fma contraction rules of
//  PORTING.md section 6.
//  Verified bit for bit against the original C++ (scripts/oss_check/keyframe): construction from real
//  frames, poses / IMU pose, GetFeaturesInArea, IsInImage, ProjectPoint(Un)Distort, the covisibility
//  graph, spanning-tree repair in SetBadFlag, ComputeSceneMedianDepth. Where weights are equal, the
//  order of the tied keyframes (covisibility lists, pKFmax in UpdateConnections, the child chosen in
//  SetBadFlag) follows mnId; the C++ follows the address (deviation (1), PORTING.md section 4).
//  The right camera (E1-E5) verified bit for bit by scripts/oss_check/keyframe-mappoint (4 Dec 2026): the
//  keyframe members copied from real stereo, fisheye and RGB-D frames (mvKeysRight, mGridRight, matches,
//  mTlr / mTrl, ...), GetRight* poses, GetFeaturesInArea(bRight), UnprojectStereo, the covisibility graph
//  of right observations, SetBadFlag; also with CppMutex locking and with an error-checking mutex (no
//  unique_lock is taken twice on these paths). A right-camera GetFeaturesInArea on a keyframe with
//  NLeft == -1 traps (mGridRight is empty; the C++ indexes an empty vector, undefined); no caller does it.
//  A frame with Nleft != -1 and an empty mGridRight (two-camera frame without keypoints) gives a
//  keyframe with empty right cells, as the C++ (finish review, 5 Dec 2026: was an index trap).
//  (5) Port guard (README.md, "Guards"; the Mac build of the checks has the same null guard):
//  ChangeParent(nil) sets mpParent without calling AddChild, where upstream 4452a3c calls
//  pKF->AddChild(this) on NULL (crash). Acts only for a nil parent.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

final class KeyFrame: IdKeyed {
    static var nNextId: Int = 0

    var bImu: Bool = false
    var mnId: Int = 0
    /// IdKeyed: ordered by mnId (never changes).
    var refKey: Int { mnId }
    let mnFrameId: Int
    let mTimeStamp: Double
    let mnGridCols: Int
    let mnGridRows: Int
    let mfGridElementWidthInv: Float
    let mfGridElementHeightInv: Float

    // Tracking / local mapping / loop closing markers.
    var mnTrackReferenceForFrame: Int = 0
    var mnFuseTargetForKF: Int = 0
    var mnBALocalForKF: Int = 0
    var mnBAFixedForKF: Int = 0
    var mnNumberOfOpt: Int = 0
    var mnLoopQuery: Int = 0
    var mnLoopWords: Int = 0
    var mLoopScore: Float = 0
    var mnRelocQuery: Int = 0
    var mnRelocWords: Int = 0
    var mRelocScore: Float = 0
    var mnMergeQuery: Int = 0
    var mnMergeWords: Int = 0
    var mMergeScore: Float = 0
    var mnPlaceRecognitionQuery: Int = 0
    var mnPlaceRecognitionWords: Int = 0
    var mPlaceRecognitionScore: Float = 0
    var mbCurrentPlaceRecognition: Bool = false

    // Global BA / merge.
    var mTcwGBA = Sophus.SE3f()
    var mTcwBefGBA = Sophus.SE3f()
    var mVwbGBA = Vector3f(repeating: 0)
    var mVwbBefGBA = Vector3f(repeating: 0)
    var mBiasGBA = IMU.Bias()
    var mnBAGlobalForKF: Int = 0
    var mTcwMerge = Sophus.SE3f()
    var mTcwBefMerge = Sophus.SE3f()
    var mTwcBefMerge = Sophus.SE3f()
    var mVwbMerge = Vector3f(repeating: 0)
    var mVwbBefMerge = Vector3f(repeating: 0)
    var mBiasMerge = IMU.Bias()
    var mnMergeCorrectedForKF: Int = 0
    var mnMergeForKF: Int = 0
    var mfScaleMerge: Float = 0
    var mnBALocalForMerge: Int = 0
    var mfScale: Float = 0

    // Calibration.
    let fx: Float, fy: Float, cx: Float, cy: Float, invfx: Float, invfy: Float
    let mbf: Float, mb: Float, mThDepth: Float
    var mDistCoef: [Float]

    // Features.
    let N: Int
    let mvKeys: [ORBKeyPoint]
    let mvKeysUn: [ORBKeyPoint]
    let mvuRight: [Float]
    let mvDepth: [Float]
    /// N rows of 32 bytes.
    let mDescriptors: [UInt8]
    var mBowVec = DBoW2.BowVector()
    var mFeatVec = DBoW2.FeatureVector()
    /// Pose relative to parent (computed when bad flag is activated).
    var mTcp = Sophus.SE3f()

    // Scale.
    let mnScaleLevels: Int
    let mfScaleFactor: Float
    let mfLogScaleFactor: Float
    let mvScaleFactors: [Float]
    let mvLevelSigma2: [Float]
    let mvInvLevelSigma2: [Float]

    // Image bounds.
    let mnMinX: Int, mnMinY: Int, mnMaxX: Int, mnMaxY: Int

    // IMU.
    var mPrevKF: KeyFrame?
    var mNextKF: KeyFrame?
    var mpImuPreintegrated: IMU.Preintegrated?
    var mImuCalib = IMU.Calib()

    var mnOriginMapId: Int = 0
    var mNameFile: String = ""
    var mnDataset: Int = 0
    var mvpLoopCandKFs: [KeyFrame] = []
    var mvpMergeCandKFs: [KeyFrame] = []

    // Protected in C++.
    var mTcw = Sophus.SE3f()
    var mRcw = Matrix3f.identity
    var mTwc = Sophus.SE3f()
    var mRwc = Matrix3f.identity
    var mOwb = Vector3f(repeating: 0)
    var mVw = Vector3f(repeating: 0)
    var mbHasVelocity = false
    var mImuBias = IMU.Bias()
    var mvpMapPoints: [MapPoint?] = []
    var mpKeyFrameDB: KeyFrameDatabase?
    var mpORBvocabulary: ORBVocabulary?
    /// mGrid[i][j]: feature indices in cell (i, j).
    var mGrid: [[[Int]]] = []
    var mConnectedKeyFrameWeights = RefMap<KeyFrame, Int>()
    var mvpOrderedConnectedKeyFrames: [KeyFrame] = []
    var mvOrderedWeights: [Int] = []
    var mbFirstConnection = true
    var mpParent: KeyFrame?
    var mspChildrens = RefSet<KeyFrame>()
    var mspLoopEdges = RefSet<KeyFrame>()
    var mspMergeEdges = RefSet<KeyFrame>()
    var mbNotErase = false
    var mbToBeErased = false
    var mbBad = false
    var mpMap: Map?
    var mK_ = Matrix3f()

    var mpCamera: GeometricCamera?
    /// const int NLeft, NRight: from the frame (-1 for monocular, pinhole stereo and RGB-D keyframes).
    let NLeft: Int
    let NRight: Int

    // MARK: Second camera (E1-E5)
    /// GeometricCamera* mpCamera2
    var mpCamera2: GeometricCamera?
    /// const std::vector<cv::KeyPoint> mvKeysRight
    let mvKeysRight: [ORBKeyPoint]
    /// std::vector<int> mvLeftToRightMatch, mvRightToLeftMatch
    var mvLeftToRightMatch: [Int] = []
    var mvRightToLeftMatch: [Int] = []
    /// Sophus::SE3f mTlr, mTrl
    var mTlr = Sophus.SE3f()
    var mTrl = Sophus.SE3f()
    /// mGridRight[i][j] (only when NLeft != -1)
    var mGridRight: [[[Int]]] = []

    // MARK: Mutexes (E9; lock only in threads mode, CppThreads.swift)
    let mMutexPose = CppMutex()
    let mMutexConnections = CppMutex()
    let mMutexFeatures = CppMutex()
    let mMutexMap = CppMutex()
    /// phonevio, no C++ counterpart (threads mode, PORTING.md X5): guards the writes of the inertial
    /// links mPrevKF / mNextKF (Tracking.CreateInitialMapMonocular / CreateNewKeyFrame,
    /// LocalMapping.KeyFrameCulling) and MapDrawer.Snapshot's read of mNextKF on a viewer thread. A leaf
    /// lock: nothing else is locked while it is held. The other readers (mapper, tracking, loop closing)
    /// read the links without it, as the C++ does.
    static let mMutexInertialLinks = CppMutex()

    // MARK: Atlas file backups (E6; KeyFrame::PreSave writes them, PostLoad reads them)
    var mvBackupMapPointsId: [Int] = []
    var mBackupConnectedKeyFrameIdWeights = SortedMap<Int, Int>()
    var mBackupParentId: Int = -1
    var mvBackupChildrensId: [Int] = []
    var mvBackupLoopEdgesId: [Int] = []
    var mvBackupMergeEdgesId: [Int] = []
    var mBackupPrevKFId: Int = -1
    var mBackupNextKFId: Int = -1
    var mBackupImuPreintegrated: IMU.Preintegrated?
    var mnBackupIdCamera: Int = 0
    var mnBackupIdCamera2: Int = -1

    /// The const members of a KeyFrame, as the atlas file restores them (E6, MapSerialization.swift).
    struct Constants {
        var mnFrameId: Int = 0
        var mTimeStamp: Double = 0
        var mnGridCols: Int = FRAME_GRID_COLS
        var mnGridRows: Int = FRAME_GRID_ROWS
        var mfGridElementWidthInv: Float = 0
        var mfGridElementHeightInv: Float = 0
        var fx: Float = 0, fy: Float = 0, cx: Float = 0, cy: Float = 0, invfx: Float = 0, invfy: Float = 0
        var mbf: Float = 0, mb: Float = 0, mThDepth: Float = 0
        var N: Int = 0
        var mvKeys: [ORBKeyPoint] = []
        var mvKeysUn: [ORBKeyPoint] = []
        var mvuRight: [Float] = []
        var mvDepth: [Float] = []
        var mDescriptors: [UInt8] = []
        var mnScaleLevels: Int = 0
        var mfScaleFactor: Float = 0
        var mfLogScaleFactor: Float = 0
        var mvScaleFactors: [Float] = []
        var mvLevelSigma2: [Float] = []
        var mvInvLevelSigma2: [Float] = []
        var mnMinX: Int = 0, mnMinY: Int = 0, mnMaxX: Int = 0, mnMaxY: Int = 0
        var NLeft: Int = 0, NRight: Int = 0
        var mvKeysRight: [ORBKeyPoint] = []
        init() {}
    }

    /// KeyFrame::KeyFrame(), the empty keyframe Boost creates before it reads one from an atlas
    /// file, with its const members restored at once (Swift cannot assign a `let` later). Every
    /// other member keeps the C++ default constructor's value; the atlas loader (E6) sets them and
    /// KeyFrame::PostLoad restores the pointers. mnId is not drawn from nNextId (it is read).
    init(restoring c: Constants) {
        mnFrameId = c.mnFrameId
        mTimeStamp = c.mTimeStamp
        mnGridCols = c.mnGridCols
        mnGridRows = c.mnGridRows
        mfGridElementWidthInv = c.mfGridElementWidthInv
        mfGridElementHeightInv = c.mfGridElementHeightInv
        fx = c.fx; fy = c.fy; cx = c.cx; cy = c.cy; invfx = c.invfx; invfy = c.invfy
        mbf = c.mbf; mb = c.mb; mThDepth = c.mThDepth
        N = c.N
        mvKeys = c.mvKeys
        mvKeysUn = c.mvKeysUn
        mvuRight = c.mvuRight
        mvDepth = c.mvDepth
        mDescriptors = c.mDescriptors
        mnScaleLevels = c.mnScaleLevels
        mfScaleFactor = c.mfScaleFactor
        mfLogScaleFactor = c.mfLogScaleFactor
        mvScaleFactors = c.mvScaleFactors
        mvLevelSigma2 = c.mvLevelSigma2
        mvInvLevelSigma2 = c.mvInvLevelSigma2
        mnMinX = c.mnMinX; mnMinY = c.mnMinY; mnMaxX = c.mnMaxX; mnMaxY = c.mnMaxY
        NLeft = c.NLeft
        NRight = c.NRight
        mvKeysRight = c.mvKeysRight
        mDistCoef = []
    }

    /// The const members of this keyframe (for the atlas file, E6).
    func constants() -> Constants {
        var c = Constants()
        c.mnFrameId = mnFrameId
        c.mTimeStamp = mTimeStamp
        c.mnGridCols = mnGridCols
        c.mnGridRows = mnGridRows
        c.mfGridElementWidthInv = mfGridElementWidthInv
        c.mfGridElementHeightInv = mfGridElementHeightInv
        c.fx = fx; c.fy = fy; c.cx = cx; c.cy = cy; c.invfx = invfx; c.invfy = invfy
        c.mbf = mbf; c.mb = mb; c.mThDepth = mThDepth
        c.N = N
        c.mvKeys = mvKeys
        c.mvKeysUn = mvKeysUn
        c.mvuRight = mvuRight
        c.mvDepth = mvDepth
        c.mDescriptors = mDescriptors
        c.mnScaleLevels = mnScaleLevels
        c.mfScaleFactor = mfScaleFactor
        c.mfLogScaleFactor = mfLogScaleFactor
        c.mvScaleFactors = mvScaleFactors
        c.mvLevelSigma2 = mvLevelSigma2
        c.mvInvLevelSigma2 = mvInvLevelSigma2
        c.mnMinX = mnMinX; c.mnMinY = mnMinY; c.mnMaxX = mnMaxX; c.mnMaxY = mnMaxY
        c.NLeft = NLeft
        c.NRight = NRight
        c.mvKeysRight = mvKeysRight
        return c
    }

    /// KeyFrame(Frame &F, Map* pMap, KeyFrameDatabase* pKFDB)
    init(_ F: Frame, _ pMap: Map?, _ pKFDB: KeyFrameDatabase?) {
        bImu = pMap!.isImuInitialized()
        mnFrameId = F.mnId
        mTimeStamp = F.mTimeStamp
        mnGridCols = FRAME_GRID_COLS
        mnGridRows = FRAME_GRID_ROWS
        mfGridElementWidthInv = Frame.mfGridElementWidthInv
        mfGridElementHeightInv = Frame.mfGridElementHeightInv
        fx = Frame.fx; fy = Frame.fy; cx = Frame.cx; cy = Frame.cy
        invfx = Frame.invfx; invfy = Frame.invfy
        mbf = F.mbf; mb = F.mb; mThDepth = F.mThDepth
        N = F.N
        mvKeys = F.mvKeys
        mvKeysUn = F.mvKeysUn
        mvuRight = F.mvuRight
        mvDepth = F.mvDepth
        mDescriptors = F.mDescriptors
        mBowVec = F.mBowVec
        mFeatVec = F.mFeatVec
        mnScaleLevels = F.mnScaleLevels
        mfScaleFactor = F.mfScaleFactor
        mfLogScaleFactor = F.mfLogScaleFactor
        mvScaleFactors = F.mvScaleFactors
        mvLevelSigma2 = F.mvLevelSigma2
        mvInvLevelSigma2 = F.mvInvLevelSigma2
        // const int mnMinX etc. are initialised from the static floats: truncation.
        mnMinX = cppInt(Frame.mnMinX)
        mnMinY = cppInt(Frame.mnMinY)
        mnMaxX = cppInt(Frame.mnMaxX)
        mnMaxY = cppInt(Frame.mnMaxY)
        mK_ = F.mK_
        mpImuPreintegrated = F.mpImuPreintegrated
        mImuCalib = F.mImuCalib
        mvpMapPoints = F.mvpMapPoints
        mpKeyFrameDB = pKFDB
        mpORBvocabulary = F.mpORBvocabulary
        mDistCoef = F.mDistCoef
        mnDataset = F.mnDataset
        mpMap = pMap
        mNameFile = F.mNameFile
        mpCamera = F.mpCamera
        mpCamera2 = F.mpCamera2
        mvLeftToRightMatch = F.mvLeftToRightMatch
        mvRightToLeftMatch = F.mvRightToLeftMatch
        mTlr = F.GetRelativePoseTlr()
        mvKeysRight = F.mvKeysRight
        NLeft = F.Nleft
        NRight = F.Nright
        mTrl = F.GetRelativePoseTrl()

        mnId = KeyFrame.nNextId
        KeyFrame.nNextId += 1

        mGrid = [[[Int]]](repeating: [[Int]](repeating: [], count: mnGridRows), count: mnGridCols)
        if F.Nleft != -1 {
            mGridRight = [[[Int]]](repeating: [[Int]](repeating: [], count: mnGridRows), count: mnGridCols)
        }
        for i in 0..<mnGridCols {
            for j in 0..<mnGridRows {
                mGrid[i][j] = F.mGrid[i * FRAME_GRID_ROWS + j]
                // An empty F.mGridRight (a two-camera frame with N == 0, or a copy of one with Nleft == 0)
                // stands for the C++ fixed array of empty cells (finish review, 5 Dec 2026).
                if F.Nleft != -1 && !F.mGridRight.isEmpty {
                    mGridRight[i][j] = F.mGridRight[i * FRAME_GRID_ROWS + j]
                }
            }
        }

        if !F.HasVelocity() {
            mVw = Vector3f(repeating: 0)
            mbHasVelocity = false
        } else {
            mVw = F.GetVelocity()
            mbHasVelocity = true
        }

        mImuBias = F.mImuBias
        SetPose(F.GetPose())

        mnOriginMapId = pMap!.GetId()
    }

    /// KeyFrame::GetRightPose: Trl * Tcw
    func GetRightPose() -> Sophus.SE3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mTrl * mTcw
    }
    /// KeyFrame::GetRightPoseInverse: Twc * Tlr
    func GetRightPoseInverse() -> Sophus.SE3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mTwc * mTlr
    }
    /// KeyFrame::GetRightCameraCenter
    func GetRightCameraCenter() -> Vector3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return (mTwc * mTlr).translation()
    }
    /// KeyFrame::GetRightRotation
    func GetRightRotation() -> Matrix3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return (mTrl.so3() * mTcw.so3()).matrix()
    }
    /// KeyFrame::GetRightTranslation
    func GetRightTranslation() -> Vector3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return (mTrl * mTcw).translation()
    }
    /// KeyFrame::GetRelativePoseTrl
    func GetRelativePoseTrl() -> Sophus.SE3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mTrl
    }
    /// KeyFrame::GetRelativePoseTlr
    func GetRelativePoseTlr() -> Sophus.SE3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mTlr
    }

    /// KeyFrame::SetPose
    func SetPose(_ Tcw: Sophus.SE3f) {
        mMutexPose.lock(); defer { mMutexPose.unlock() }

        mTcw = Tcw
        mRcw = mTcw.rotationMatrix()
        mTwc = mTcw.inverse()
        mRwc = mTwc.rotationMatrix()

        if mImuCalib.mbIsSet {
            mOwb = lieMatMul(mRwc, mImuCalib.mTcb.translation()) + mTwc.translation()
        }
    }
    /// KeyFrame::SetVelocity
    func SetVelocity(_ Vw_: Vector3f) {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        mVw = Vw_
        mbHasVelocity = true
    }
    func GetPose() -> Sophus.SE3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mTcw
    }
    func GetPoseInverse() -> Sophus.SE3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mTwc
    }
    func GetCameraCenter() -> Vector3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mTwc.translation()
    }
    func GetImuPosition() -> Vector3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mOwb
    }
    /// KeyFrame::GetImuRotation
    func GetImuRotation() -> Matrix3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return (mTwc * mImuCalib.mTcb).rotationMatrix()
    }
    /// KeyFrame::GetImuPose
    func GetImuPose() -> Sophus.SE3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mTwc * mImuCalib.mTcb
    }
    func GetRotation() -> Matrix3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mRcw
    }
    func GetTranslation() -> Vector3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mTcw.translation()
    }
    func GetVelocity() -> Vector3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mVw
    }
    func isVelocitySet() -> Bool {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mbHasVelocity
    }

    /// KeyFrame::ComputeBoW (Converter::toDescriptorVector is not needed: the descriptors are one
    /// array of N rows; feature vector at the 4th level from the leaves).
    func ComputeBoW() {
        if mBowVec.isEmpty || mFeatVec.isEmpty {
            mpORBvocabulary!.transform(mDescriptors, N, &mBowVec, &mFeatVec, 4)
        }
    }

    // Covisibility graph.
    /// KeyFrame::AddConnection
    func AddConnection(_ pKF: KeyFrame, _ weight: Int) {
        do {
            mMutexConnections.lock(); defer { mMutexConnections.unlock() }
            if !mConnectedKeyFrameWeights.contains(pKF) {
                mConnectedKeyFrameWeights[pKF] = weight
            } else if mConnectedKeyFrameWeights[pKF]! != weight {
                mConnectedKeyFrameWeights[pKF] = weight
            } else {
                return
            }
        }

        UpdateBestCovisibles()
    }

    /// KeyFrame::EraseConnection
    func EraseConnection(_ pKF: KeyFrame) {
        var bUpdate = false
        do {
            mMutexConnections.lock(); defer { mMutexConnections.unlock() }
            if mConnectedKeyFrameWeights.contains(pKF) {
                mConnectedKeyFrameWeights.removeValue(forKey: pKF)
                bUpdate = true
            }
        }

        if bUpdate {
            UpdateBestCovisibles()
        }
    }

    /// std::sort of vector<pair<int,KeyFrame*>> (pair operator<), the pointer replaced by mnId.
    private static func sortPairs(_ vPairs: inout [(Int, KeyFrame)]) {
        libcxxSort(&vPairs) { a, b in
            if a.0 != b.0 { return a.0 < b.0 }
            return a.1.mnId < b.1.mnId
        }
    }

    /// KeyFrame::UpdateConnections
    func UpdateConnections(_ upParent: Bool = true) {
        var KFcounter = RefMap<KeyFrame, Int>()

        var vpMP: [MapPoint?] = []

        do {
            mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
            vpMP = mvpMapPoints
        }

        // For all map points in keyframe check in which other keyframes are they seen
        // Increase counter for those keyframes
        for pMPopt in vpMP {
            guard let pMP = pMPopt else { continue }
            if pMP.isBad() { continue }

            let observations = pMP.GetObservations()
            for (kf, _) in observations {
                if kf.mnId == mnId || kf.isBad() || kf.GetMap() !== mpMap {
                    continue
                }
                KFcounter[kf, default: 0] += 1
            }
        }

        // This should not happen
        if KFcounter.isEmpty {
            return
        }

        // If the counter is greater than threshold add connection
        // In case no keyframe counter is over threshold add the one with maximum counter
        var nmax = 0
        var pKFmax: KeyFrame? = nil
        let th = 15

        var vPairs: [(Int, KeyFrame)] = []
        vPairs.reserveCapacity(KFcounter.count)
        if !upParent {
            print("UPDATE_CONN: current KF \(mnId)")
        }
        for (kf, cnt) in KFcounter {
            if !upParent {
                print("  UPDATE_CONN: KF \(kf.mnId) ; num matches: \(cnt)")
            }
            if cnt > nmax {
                nmax = cnt
                pKFmax = kf
            }
            if cnt >= th {
                vPairs.append((cnt, kf))
                kf.AddConnection(self, cnt)
            }
        }

        if vPairs.isEmpty {
            vPairs.append((nmax, pKFmax!))
            pKFmax!.AddConnection(self, nmax)
        }

        KeyFrame.sortPairs(&vPairs)
        // push_front of every element = reversed order
        var lKFs: [KeyFrame] = []
        var lWs: [Int] = []
        lKFs.reserveCapacity(vPairs.count)
        lWs.reserveCapacity(vPairs.count)
        for i in stride(from: vPairs.count - 1, through: 0, by: -1) {
            lKFs.append(vPairs[i].1)
            lWs.append(vPairs[i].0)
        }

        do {
            mMutexConnections.lock(); defer { mMutexConnections.unlock() }

            mConnectedKeyFrameWeights = KFcounter
            mvpOrderedConnectedKeyFrames = lKFs
            mvOrderedWeights = lWs

            if mbFirstConnection && mnId != mpMap!.GetInitKFid() {
                mpParent = mvpOrderedConnectedKeyFrames.first!
                mpParent!.AddChild(self)
                mbFirstConnection = false
            }
        }
    }

    /// KeyFrame::UpdateBestCovisibles
    func UpdateBestCovisibles() {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        var vPairs: [(Int, KeyFrame)] = []
        vPairs.reserveCapacity(mConnectedKeyFrameWeights.count)
        for (kf, w) in mConnectedKeyFrameWeights {
            vPairs.append((w, kf))
        }

        KeyFrame.sortPairs(&vPairs)
        var lKFs: [KeyFrame] = []
        var lWs: [Int] = []
        for i in stride(from: vPairs.count - 1, through: 0, by: -1) {
            if !vPairs[i].1.isBad() {
                lKFs.append(vPairs[i].1)
                lWs.append(vPairs[i].0)
            }
        }

        mvpOrderedConnectedKeyFrames = lKFs
        mvOrderedWeights = lWs
    }

    /// KeyFrame::GetConnectedKeyFrames
    func GetConnectedKeyFrames() -> RefSet<KeyFrame> {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        var s = RefSet<KeyFrame>()
        for (kf, _) in mConnectedKeyFrameWeights {
            s.insert(kf)
        }
        return s
    }
    func GetVectorCovisibleKeyFrames() -> [KeyFrame] {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        return mvpOrderedConnectedKeyFrames
    }
    /// KeyFrame::GetBestCovisibilityKeyFrames
    func GetBestCovisibilityKeyFrames(_ N: Int) -> [KeyFrame] {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        if mvpOrderedConnectedKeyFrames.count < N {
            return mvpOrderedConnectedKeyFrames
        } else {
            return Array(mvpOrderedConnectedKeyFrames[0..<N])
        }
    }
    /// KeyFrame::GetCovisiblesByWeight: upper_bound(mvOrderedWeights, w, weightComp).
    func GetCovisiblesByWeight(_ w: Int) -> [KeyFrame] {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }

        if mvpOrderedConnectedKeyFrames.isEmpty {
            return []
        }

        // std::upper_bound: first element for which comp(w, element) is true
        var lo = 0, hi = mvOrderedWeights.count
        while lo < hi {
            let mid = (lo + hi) >> 1
            if KeyFrame.weightComp(w, mvOrderedWeights[mid]) { hi = mid } else { lo = mid + 1 }
        }
        let it = lo

        if it == mvOrderedWeights.count && mvOrderedWeights.last! < w {
            return []
        } else {
            let n = it
            return Array(mvpOrderedConnectedKeyFrames[0..<n])
        }
    }
    /// KeyFrame::GetWeight
    func GetWeight(_ pKF: KeyFrame) -> Int {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        if let w = mConnectedKeyFrameWeights[pKF] {
            return w
        } else {
            return 0
        }
    }

    // Spanning tree.
    func AddChild(_ pKF: KeyFrame) {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        mspChildrens.insert(pKF)
    }
    func EraseChild(_ pKF: KeyFrame) {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        mspChildrens.remove(pKF)
    }
    /// KeyFrame::ChangeParent (the C++ throws std::invalid_argument when pKF == this)
    func ChangeParent(_ pKF: KeyFrame?) {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        if pKF === self {
            print("ERROR: Change parent KF, the parent and child are the same KF")
            fatalError("The parent and child can not be the same")
        }

        mpParent = pKF
        if let pKF = pKF {
            pKF.AddChild(self)
        }
    }
    func GetChilds() -> RefSet<KeyFrame> {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        return mspChildrens
    }
    func GetParent() -> KeyFrame? {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        return mpParent
    }
    func hasChild(_ pKF: KeyFrame) -> Bool {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        return mspChildrens.contains(pKF)
    }
    func SetFirstConnection(_ bFirst: Bool) {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        mbFirstConnection = bFirst
    }

    // Loop / merge edges.
    /// KeyFrame::AddLoopEdge
    func AddLoopEdge(_ pKF: KeyFrame) {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        mbNotErase = true
        mspLoopEdges.insert(pKF)
    }
    func GetLoopEdges() -> RefSet<KeyFrame> {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        return mspLoopEdges
    }
    /// KeyFrame::AddMergeEdge
    func AddMergeEdge(_ pKF: KeyFrame) {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        mbNotErase = true
        mspMergeEdges.insert(pKF)
    }
    func GetMergeEdges() -> RefSet<KeyFrame> {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        return mspMergeEdges
    }

    // Map point observation functions.
    /// KeyFrame::GetNumberMPs
    func GetNumberMPs() -> Int {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        var numberMPs = 0
        for i in 0..<mvpMapPoints.count {
            if mvpMapPoints[i] == nil {
                continue
            }
            numberMPs += 1
        }
        return numberMPs
    }
    func AddMapPoint(_ pMP: MapPoint, _ idx: Int) {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        mvpMapPoints[idx] = pMP
    }
    func EraseMapPointMatch(_ idx: Int) {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        mvpMapPoints[idx] = nil
    }
    /// KeyFrame::EraseMapPointMatch(MapPoint*)
    func EraseMapPointMatch(_ pMP: MapPoint) {
        let indexes = pMP.GetIndexInKeyFrame(self)
        let leftIndex = indexes.0, rightIndex = indexes.1
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() } // phonevio: lock added (header, X5)
        if leftIndex != -1 {
            mvpMapPoints[leftIndex] = nil
        }
        if rightIndex != -1 {
            mvpMapPoints[rightIndex] = nil
        }
    }
    func ReplaceMapPointMatch(_ idx: Int, _ pMP: MapPoint?) {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() } // phonevio: lock added (header, X5)
        mvpMapPoints[idx] = pMP
    }
    /// KeyFrame::GetMapPoints
    func GetMapPoints() -> RefSet<MapPoint> {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        var s = RefSet<MapPoint>()
        for i in 0..<mvpMapPoints.count {
            guard let pMP = mvpMapPoints[i] else { continue }
            if !pMP.isBad() {
                s.insert(pMP)
            }
        }
        return s
    }
    func GetMapPointMatches() -> [MapPoint?] {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        return cppUnsharedCopy(mvpMapPoints) // threads mode: storage of its own (CppThreads.swift)
    }
    /// KeyFrame::TrackedMapPoints
    func TrackedMapPoints(_ minObs: Int) -> Int {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }

        var nPoints = 0
        let bCheckObs = minObs > 0
        for i in 0..<N {
            if let pMP = mvpMapPoints[i] {
                if !pMP.isBad() {
                    if bCheckObs {
                        if pMP.Observations() >= minObs {
                            nPoints += 1
                        }
                    } else {
                        nPoints += 1
                    }
                }
            }
        }
        return nPoints
    }
    func GetMapPoint(_ idx: Int) -> MapPoint? {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        return mvpMapPoints[idx]
    }

    func GetFeaturesInArea(_ x: Float, _ y: Float, _ r: Float, _ bRight: Bool = false) -> [Int] {
        // KeyFrame::GetFeaturesInArea (NLeft == -1: mvKeysUn; two cameras: mvKeys / mvKeysRight by bRight)
        var vIndices: [Int] = []
        vIndices.reserveCapacity(N)

        let factorX = r
        let factorY = r

        let nMinCellX = max(0, cppInt(((x - Float(mnMinX) - factorX) * mfGridElementWidthInv).rounded(.down)))
        if nMinCellX >= mnGridCols {
            return vIndices
        }

        let nMaxCellX = min(mnGridCols - 1, cppInt(((x - Float(mnMinX) + factorX) * mfGridElementWidthInv).rounded(.up)))
        if nMaxCellX < 0 {
            return vIndices
        }

        let nMinCellY = max(0, cppInt(((y - Float(mnMinY) - factorY) * mfGridElementHeightInv).rounded(.down)))
        if nMinCellY >= mnGridRows {
            return vIndices
        }

        let nMaxCellY = min(mnGridRows - 1, cppInt(((y - Float(mnMinY) + factorY) * mfGridElementHeightInv).rounded(.up)))
        if nMaxCellY < 0 {
            return vIndices
        }

        if nMinCellX > nMaxCellX || nMinCellY > nMaxCellY { return vIndices }
        for ix in nMinCellX...nMaxCellX {
            for iy in nMinCellY...nMaxCellY {
                let vCell = (!bRight) ? mGrid[ix][iy] : mGridRight[ix][iy]
                for j in 0..<vCell.count {
                    let kpUn = (NLeft == -1) ? mvKeysUn[vCell[j]]
                                             : (!bRight) ? mvKeys[vCell[j]]
                                                         : mvKeysRight[vCell[j]]
                    let distx = kpUn.x - x
                    let disty = kpUn.y - y

                    if abs(distx) < r && abs(disty) < r {
                        vIndices.append(vCell[j])
                    }
                }
            }
        }

        return vIndices
    }
    /// KeyFrame::UnprojectStereo: false for monocular keyframes (mvDepth < 0).
    func UnprojectStereo(_ i: Int, _ x3D: inout Vector3f) -> Bool {
        let z = mvDepth[i]
        if z > 0 {
            let u = mvKeys[i].x
            let v = mvKeys[i].y
            let x = (u - cx) * z * invfx
            let y = (v - cy) * z * invfy
            let x3Dc = Vector3f(x, y, z)

            mMutexPose.lock(); defer { mMutexPose.unlock() }
            x3D = lieMatMul(mRwc, x3Dc) + mTwc.translation()
            return true
        } else {
            return false
        }
    }
    /// KeyFrame::IsInImage
    func IsInImage(_ x: Float, _ y: Float) -> Bool {
        return (x >= Float(mnMinX) && x < Float(mnMaxX) && y >= Float(mnMinY) && y < Float(mnMaxY))
    }

    // Enable/Disable bad flag changes.
    func SetNotErase() {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        mbNotErase = true
    }
    /// KeyFrame::SetErase
    func SetErase() {
        do {
            mMutexConnections.lock(); defer { mMutexConnections.unlock() }
            if mspLoopEdges.isEmpty {
                mbNotErase = false
            }
        }

        if mbToBeErased {
            SetBadFlag()
        }
    }
    /// KeyFrame::SetBadFlag
    func SetBadFlag() {
        do {
            mMutexConnections.lock(); defer { mMutexConnections.unlock() }
            if mnId == mpMap!.GetInitKFid() {
                return
            } else if mbNotErase {
                mbToBeErased = true
                return
            }
        }

        for (kf, _) in mConnectedKeyFrameWeights {
            kf.EraseConnection(self)
        }

        for i in 0..<mvpMapPoints.count {
            if let pMP = mvpMapPoints[i] {
                pMP.EraseObservation(self)
            }
        }

        do {
            mMutexConnections.lock(); defer { mMutexConnections.unlock() }
            mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }

            mConnectedKeyFrameWeights.removeAll()
            mvpOrderedConnectedKeyFrames.removeAll()

            // Update Spanning Tree
            var sParentCandidates = RefSet<KeyFrame>()
            if let pParent = mpParent {
                sParentCandidates.insert(pParent)
            }

            // Assign at each iteration one children with a parent (the pair with highest covisibility weight)
            // Include that children as new parent candidate for the rest
            while !mspChildrens.isEmpty {
                var bContinue = false

                var max = -1
                var pC: KeyFrame? = nil
                var pP: KeyFrame? = nil

                for pKF in mspChildrens {
                    if pKF.isBad() {
                        continue
                    }

                    // Check if a parent candidate is connected to the keyframe
                    let vpConnected = pKF.GetVectorCovisibleKeyFrames()
                    for i in 0..<vpConnected.count {
                        for spc in sParentCandidates {
                            if vpConnected[i].mnId == spc.mnId {
                                let w = pKF.GetWeight(vpConnected[i])
                                if w > max {
                                    pC = pKF
                                    pP = vpConnected[i]
                                    max = w
                                    bContinue = true
                                }
                            }
                        }
                    }
                }

                if bContinue {
                    pC!.ChangeParent(pP)
                    sParentCandidates.insert(pC!)
                    mspChildrens.remove(pC!)
                } else {
                    break
                }
            }

            // If a children has no covisibility links with any parent candidate, assign to the original parent of this KF
            if !mspChildrens.isEmpty {
                for kf in mspChildrens {
                    kf.ChangeParent(mpParent)
                }
            }

            if let pParent = mpParent {
                pParent.EraseChild(self)
                mTcp = mTcw * pParent.GetPoseInverse()
            }
            mbBad = true
        }

        mpMap?.EraseKeyFrame(self)
        mpKeyFrameDB?.erase(self)
    }
    func isBad() -> Bool {
        mMutexConnections.lock(); defer { mMutexConnections.unlock() }
        return mbBad
    }

    /// KeyFrame::ComputeSceneMedianDepth
    func ComputeSceneMedianDepth(_ q: Int) -> Float {
        if N == 0 {
            return -1.0
        }

        var vpMapPoints: [MapPoint?] = []
        var Rcw = Matrix3f.identity
        var tcw = Vector3f(repeating: 0)
        do {
            mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
            mMutexPose.lock(); defer { mMutexPose.unlock() }
            vpMapPoints = mvpMapPoints
            tcw = mTcw.translation()
            Rcw = mRcw
        }

        var vDepths: [Float] = []
        vDepths.reserveCapacity(N)
        let Rcw2 = Rcw.row(2)
        let zcw = tcw.z
        for i in 0..<N {
            if let pMP = vpMapPoints[i] {
                let x3Dw = pMP.GetWorldPos()
                let z = eigenDot(Rcw2, x3Dw) + zcw
                vDepths.append(z)
            }
        }

        // The C++ reads vDepths[(size_t)(0 - 1) / q] = vDepths[-1] (undefined) when there is no map
        // point: the 4 bytes before the buffer, 0.0f on the reference platforms (glibc chunk header,
        // zero-filled memory). LocalMapping::CreateNewMapPoints (monocular) calls this on neighbours
        // without map points; 0 gives baseline / 0 = inf there, i.e. the neighbour is used, as in the C++.
        if vDepths.isEmpty { return 0.0 }

        vDepths.sort()

        return vDepths[(vDepths.count - 1) / q]
    }

    static func weightComp(_ a: Int, _ b: Int) -> Bool { a > b }
    static func lId(_ pKF1: KeyFrame, _ pKF2: KeyFrame) -> Bool { pKF1.mnId < pKF2.mnId }

    func GetMap() -> Map? {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mpMap
    }
    func UpdateMap(_ pMap: Map?) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mpMap = pMap
    }

    /// KeyFrame::SetNewBias
    func SetNewBias(_ b: IMU.Bias) {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        mImuBias = b
        mpImuPreintegrated?.SetNewBias(b)
    }
    func GetGyroBias() -> Vector3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return Vector3f(mImuBias.bwx, mImuBias.bwy, mImuBias.bwz)
    }
    func GetAccBias() -> Vector3f {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return Vector3f(mImuBias.bax, mImuBias.bay, mImuBias.baz)
    }
    func GetImuBias() -> IMU.Bias {
        mMutexPose.lock(); defer { mMutexPose.unlock() }
        return mImuBias
    }

    func ProjectPointDistort(_ pMP: MapPoint, _ kp: inout Point2f, _ u: inout Float, _ v: inout Float) -> Bool {
        // 3D in absolute coordinates
        let P = pMP.GetWorldPos()

        // 3D in camera coordinates
        let Pc = lieMatMul(mRcw, P) + mTcw.translation()
        let PcX = Pc.x
        let PcY = Pc.y
        let PcZ = Pc.z

        // Check positive depth
        if PcZ < 0.0 {
            print("Negative depth: \(PcZ)")
            return false
        }

        // Project in image and check it is not outside
        let invz: Float = 1.0 / PcZ
        u = cx.addingProduct(fx * PcX, invz)
        v = cy.addingProduct(fy * PcY, invz)

        if u < Float(mnMinX) || u > Float(mnMaxX) {
            return false
        }
        if v < Float(mnMinY) || v > Float(mnMaxY) {
            return false
        }

        let x = (u - cx) * invfx
        let y = (v - cy) * invfy
        let r2 = (y * y).addingProduct(x, x)
        let k1 = mDistCoef[0]
        let k2 = mDistCoef[1]
        let p1 = mDistCoef[2]
        let p2 = mDistCoef[3]
        var k3: Float = 0
        if mDistCoef.count == 5 {
            k3 = mDistCoef[4]
        }

        // Radial distorsion: x * (1 + k1*r2 + k2*r2*r2 + k3*r2*r2*r2), contracted by clang
        let t1 = Float(1).addingProduct(k1, r2)
        let t2 = t1.addingProduct(k2 * r2, r2)
        let t3 = t2.addingProduct((k3 * r2) * r2, r2)
        var x_distort = x * t3
        var y_distort = y * t3

        // Tangential distorsion
        // x_distort + (2*p1*x*y + p2*(r2 + 2*x*x))
        let sx = r2.addingProduct(2 * x, x)
        x_distort = x_distort + (p2 * sx).addingProduct((2 * p1) * x, y)
        // y_distort + (p1*(r2 + 2*y*y) + 2*p2*x*y)
        let sy = r2.addingProduct(2 * y, y)
        y_distort = y_distort + (((2 * p2) * x) * y).addingProduct(p1, sy)

        let u_distort = cx.addingProduct(x_distort, fx)
        let v_distort = cy.addingProduct(y_distort, fy)

        u = u_distort
        v = v_distort

        kp = Point2f(u, v)

        return true
    }
    func ProjectPointUnDistort(_ pMP: MapPoint, _ kp: inout Point2f, _ u: inout Float, _ v: inout Float) -> Bool {
        // 3D in absolute coordinates
        let P = pMP.GetWorldPos()

        // 3D in camera coordinates
        let Pc = lieMatMul(mRcw, P) + mTcw.translation()
        let PcX = Pc.x
        let PcY = Pc.y
        let PcZ = Pc.z

        // Check positive depth
        if PcZ < 0.0 {
            print("Negative depth: \(PcZ)")
            return false
        }

        // Project in image and check it is not outside
        let invz: Float = 1.0 / PcZ
        u = cx.addingProduct(fx * PcX, invz)
        v = cy.addingProduct(fy * PcY, invz)

        if u < Float(mnMinX) || u > Float(mnMaxX) {
            return false
        }
        if v < Float(mnMinY) || v > Float(mnMaxY) {
            return false
        }

        kp = Point2f(u, v)

        return true
    }
    func SetORBVocabulary(_ pORBVoc: ORBVocabulary?) { mpORBvocabulary = pORBVoc }
    func SetKeyFrameDatabase(_ pKFDB: KeyFrameDatabase?) { mpKeyFrameDB = pKFDB }

    /// Descriptor row i (32 bytes) of mDescriptors.
    func descriptor(_ i: Int) -> ArraySlice<UInt8> { mDescriptors[(i * 32)..<(i * 32 + 32)] }

    /// Breaks the reference cycles (parent / children / connections / map points / prev-next)
    /// when the System is released (PORTING.md: strong references, explicit release).
    func releaseReferences() {
        mConnectedKeyFrameWeights.removeAll()
        mvpOrderedConnectedKeyFrames.removeAll()
        mpParent = nil
        mspChildrens.removeAll()
        mspLoopEdges.removeAll()
        mspMergeEdges.removeAll()
        mvpMapPoints.removeAll()
        mPrevKF = nil
        mNextKF = nil
        mpMap = nil
        mvpLoopCandKFs.removeAll()
        mvpMergeCandKFs.removeAll()
    }
}
