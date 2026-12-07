//
//  Frame.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's Frame (src/Frame.cc, include/Frame.h, commit 4452a3c) for the
//  monocular constructor: the copy constructor, Frame(imGray, timeStamp, extractor, voc, pCamera,
//  distCoef, bf, thDepth, pPrevF, ImuCalib), ExtractORB, ComputeBoW, SetPose / velocity / IMU pose
//  accessors, SetNewBias, isInFrustum, ProjectPointDistort, inRefCoordinates, PosInGrid,
//  GetFeaturesInArea, UndistortKeyPoints, ComputeImageBounds, AssignFeaturesToGrid,
//  imuIsPreintegrated / setIntegrated, UpdatePoseMatrices.
//  Changes: Frame is a class (Tracking copies it with copy() where the C++ copies by value:
//  `mLastFrame = Frame(mCurrentFrame)`); mpPrevFrame is weak, and Tracking sets it where the C++
//  pointer would point at its own mLastFrame member (PORTING.md). Images are OrbGrayImage, keypoints
//  ORBKeyPoint, descriptors one [UInt8] of N rows of 32 bytes. The 64 x 48 grid is one array of
//  cells indexed i * FRAME_GRID_ROWS + j; like the C++ fixed array it always has all cells, also
//  for a frame without keypoints (empty cells). mGridRight is empty (no cells) for a frame with
//  one camera and for a copy of a frame with Nleft == 0, where the C++ fixed array has empty cells:
//  GetFeaturesInArea treats both the same. The static calibration members stay static.
//  Second workflow (4 Dec 2026, README.md E1-E5, E10, E13a): the stereo, RGB-D and two-camera
//  (fisheye) constructors, ExtractORB for the right image, ComputeStereoMatches,
//  ComputeStereoFromRGBD, ComputeStereoFishEyeMatches, isInFrustum's Nleft != -1 branch,
//  isInFrustumChecks, UnprojectStereoFishEye, AssignFeaturesToGrid / GetFeaturesInArea with the
//  right grid, and the REGISTER_TIMES members (mTimeORB_Ext, mTimeStereoMatch; recorded only under
//  OrbSlamOptions.registerTimes) are in. The numerical parts are the free functions of
//  FrameStereo.swift (checked bit for bit by scripts/stereo_check); this file is their wiring.
//  The constructors follow the C++ order of steps (also where it only matters for the statics).
//  The two extractor calls of the stereo and fisheye constructors (two std::threads in the C++, joined
//  at once) run one after the other, or on two threads when OrbSlamOptions.threads is on: the
//  extractors are separate objects and the output is the same. The stereo constructor passes
//  mb = mbf / K(0,0) to ComputeStereoMatches, because the C++ reads mb before it assigns it
//  (undefined; FrameStereo.swift). imgLeft / imgRight (fisheye constructor, viewer only) are
//  kept as the C++ keeps them (cv::Mat clone: a copy-on-write array here); the copy constructor
//  does not copy them, as in the C++.
//  The monocular constructor sets monoLeft = -1 after ExtractORB, as the C++ does (it is not N).
//  fx, fy, cx, cy come from pCamera.toK_(). The IMU mutex is dropped (sequential threads).
//  Intentional deviation: the C++ monocular constructor leaves mVw uninitialised when pPrevF has no
//  velocity (and the copy constructor when the source has none), so `mCurrentFrame = Frame(...)`
//  copies stack garbage (undefined behaviour); the port uses zero. No result depends on it: mVw is
//  only read when mbHasVelocity is set. Float
//  arithmetic follows clang's multiply-add contraction (PORTING.md section 6; checked against the
//  disassembly of Frame.cc, e.g. r2 = fma(x, x, y*y) in ProjectPointDistort); matrix-vector
//  products use lieMatMul, norms and dots eigenNorm / eigenDot. Verified bit for bit against the
//  C++ Frame by scripts/oss_check/frame (`build.sh <folder> <out> run` for the monocular constructor,
//  `stereo` for the stereo, RGB-D and two-camera ones: constructors with and without pPrevF, the
//  copy, ComputeBoW, GetFeaturesInArea of both cameras, map points and isInFrustum, on EuRoC, TUM-VI
//  and TUM RGB-D frames and synthetic cases; with OrbSlamOptions.threads / registerTimes as well).
//  Undefined in the C++ and unreachable from Tracking: UndistortKeyPoints of a fisheye frame with
//  non-zero distortion reads mvKeys[i] for i up to N = Nleft + Nright (Tracking passes zeros for
//  KannalaBrandt8); the port would trap there.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

/// self * b + c as one fused multiply-add (clang's contraction of `a * b + c` within one expression).
private extension Float {
    @inline(__always) func multipliedAdding(_ b: Float, _ c: Float) -> Float { c.addingProduct(self, b) }
}

let FRAME_GRID_ROWS = 48
let FRAME_GRID_COLS = 64

final class Frame {
    // MARK: Static calibration (Frame.h statics)
    static var nNextId: Int = 0
    static var fx: Float = 0, fy: Float = 0, cx: Float = 0, cy: Float = 0
    static var invfx: Float = 0, invfy: Float = 0
    static var mfGridElementWidthInv: Float = 0
    static var mfGridElementHeightInv: Float = 0
    static var mnMinX: Float = 0, mnMaxX: Float = 0, mnMinY: Float = 0, mnMaxY: Float = 0
    static var mbInitialComputations: Bool = true

    // MARK: Pose (private in C++)
    var mTcw = Sophus.SE3f()
    var mRwc = Matrix3f.identity
    var mOw = Vector3f(repeating: 0)
    var mRcw = Matrix3f.identity
    var mtcw = Vector3f(repeating: 0)
    var mbHasPose = false
    var mVw = Vector3f(repeating: 0)
    var mbHasVelocity = false

    // MARK: Public members
    var mpORBvocabulary: ORBVocabulary?
    var mpORBextractorLeft: ORBExtractor?
    var mTimeStamp: Double = 0
    var mK_ = Matrix3f()
    var mDistCoef: [Float] = []
    var mbf: Float = 0
    var mb: Float = 0
    var mThDepth: Float = 0
    var N: Int = 0
    var mvKeys: [ORBKeyPoint] = []
    var mvKeysUn: [ORBKeyPoint] = []
    var mvpMapPoints: [MapPoint?] = []
    var mvuRight: [Float] = []
    var mvDepth: [Float] = []
    var mBowVec = DBoW2.BowVector()
    var mFeatVec = DBoW2.FeatureVector()
    /// N rows of 32 bytes.
    var mDescriptors: [UInt8] = []
    var mvbOutlier: [Bool] = []
    var mnCloseMPs: Int = 0
    /// mGrid[i][j] as mGrid[i * FRAME_GRID_ROWS + j]. Always FRAME_GRID_COLS * FRAME_GRID_ROWS
    /// cells, as the C++ fixed array: a frame without keypoints (the constructor returns before
    /// AssignFeaturesToGrid) has empty cells, and GetFeaturesInArea on it returns nothing.
    var mGrid: [[Int]] = [[Int]](repeating: [], count: FRAME_GRID_COLS * FRAME_GRID_ROWS)

    var mPredBias = IMU.Bias()
    var mImuBias = IMU.Bias()
    var mImuCalib = IMU.Calib()
    var mpImuPreintegrated: IMU.Preintegrated?
    var mpLastKeyFrame: KeyFrame?
    /// Frame* mpPrevFrame (weak: points at Tracking's mLastFrame, PORTING.md).
    weak var mpPrevFrame: Frame?
    var mpImuPreintegratedFrame: IMU.Preintegrated?
    var mpcpi: ConstraintPoseImu?

    var mnId: Int = 0
    var mpReferenceKF: KeyFrame?
    var mnScaleLevels: Int = 0
    var mfScaleFactor: Float = 0
    var mfLogScaleFactor: Float = 0
    var mvScaleFactors: [Float] = []
    var mvInvScaleFactors: [Float] = []
    var mvLevelSigma2: [Float] = []
    var mvInvLevelSigma2: [Float] = []
    var mNameFile: String = ""
    var mnDataset: Int = 0

    var mbIsSet = false
    var mbImuPreintegrated = false

    var mpCamera: GeometricCamera?
    /// Monocular: Nleft = Nright = -1, monoLeft = N.
    var Nleft: Int = -1
    var Nright: Int = -1
    var monoLeft: Int = 0
    var monoRight: Int = 0

    // MARK: Second camera (E1-E5; skeleton of the extensions, filled by the stereo / RGB-D / fisheye constructors)
    /// ORBextractor* mpORBextractorRight
    var mpORBextractorRight: ORBExtractor?
    /// mvKeysRight: the right image's keypoints (fisheye: the right camera's; pinhole stereo: also,
    /// for the stereo search only)
    var mvKeysRight: [ORBKeyPoint] = []
    /// mDescriptorsRight: N right rows of 32 bytes
    var mDescriptorsRight: [UInt8] = []
    /// GeometricCamera* mpCamera2 (fisheye stereo / two-camera rigs; nil otherwise)
    var mpCamera2: GeometricCamera?
    /// Sophus::SE3f mTlr, mTrl; Eigen mRlr, mtlr: the right camera relative to the left
    var mTlr = Sophus.SE3f()
    var mTrl = Sophus.SE3f()
    var mRlr = Matrix3f.identity
    var mtlr = Vector3f(repeating: 0)
    /// mvLeftToRightMatch / mvRightToLeftMatch (fisheye stereo)
    var mvLeftToRightMatch: [Int] = []
    var mvRightToLeftMatch: [Int] = []
    /// mvStereo3Dpoints: triangulated points of the fisheye matches, in the left camera
    var mvStereo3Dpoints: [Vector3f] = []
    /// mGridRight[i][j] as mGridRight[i * FRAME_GRID_ROWS + j] (only when Nleft != -1)
    var mGridRight: [[Int]] = []
    /// std::mutex* mpMutexImu (shared by copies, as the C++ pointer)
    var mpMutexImu = CppMutex()

    // MARK: Viewer data (E13a)
    /// map<long unsigned int, cv::Point2f> mmProjectPoints (Tracking::SearchLocalPoints fills it)
    var mmProjectPoints = SortedMap<Int, Point2f>()
    /// map<long unsigned int, cv::Point2f> mmMatchedInImage
    var mmMatchedInImage = SortedMap<Int, Point2f>()

    /// cv::Mat imgLeft, imgRight (fisheye constructor; read by the viewer only; not copied by copy())
    var imgLeft = OrbGrayImage()
    var imgRight = OrbGrayImage()

    // MARK: REGISTER_TIMES (E10)
    var mTimeORB_Ext: Double = 0
    var mTimeStereoMatch: Double = 0

    /// Frame(): an empty frame (mpcpi NULL, no pose).
    init() {}

    /// Frame(const Frame &frame): the copy constructor (shares vocabulary, extractor, camera,
    /// preintegration and map point pointers, copies the vectors). As in the C++, mPredBias is
    /// not copied, the pose matrices are only set when the source has a pose (SetPose), and the
    /// velocity only when the source has one.
    func copy() -> Frame {
        let f = Frame()
        f.mpcpi = mpcpi
        f.mpORBvocabulary = mpORBvocabulary
        f.mpORBextractorLeft = mpORBextractorLeft
        f.mTimeStamp = mTimeStamp
        f.mK_ = mK_
        f.mDistCoef = mDistCoef
        f.mbf = mbf
        f.mb = mb
        f.mThDepth = mThDepth
        f.N = N
        f.mvKeys = mvKeys
        f.mvKeysUn = mvKeysUn
        f.mvuRight = mvuRight
        f.mvDepth = mvDepth
        f.mBowVec = mBowVec
        f.mFeatVec = mFeatVec
        f.mDescriptors = mDescriptors
        f.mvpMapPoints = mvpMapPoints
        f.mvbOutlier = mvbOutlier
        f.mImuCalib = mImuCalib
        f.mnCloseMPs = mnCloseMPs
        f.mpImuPreintegrated = mpImuPreintegrated
        f.mpImuPreintegratedFrame = mpImuPreintegratedFrame
        f.mImuBias = mImuBias
        f.mnId = mnId
        f.mpReferenceKF = mpReferenceKF
        f.mnScaleLevels = mnScaleLevels
        f.mfScaleFactor = mfScaleFactor
        f.mfLogScaleFactor = mfLogScaleFactor
        f.mvScaleFactors = mvScaleFactors
        f.mvInvScaleFactors = mvInvScaleFactors
        f.mNameFile = mNameFile
        f.mnDataset = mnDataset
        f.mvLevelSigma2 = mvLevelSigma2
        f.mvInvLevelSigma2 = mvInvLevelSigma2
        f.mpPrevFrame = mpPrevFrame
        f.mpLastKeyFrame = mpLastKeyFrame
        f.mbIsSet = mbIsSet
        f.mbImuPreintegrated = mbImuPreintegrated
        f.mpCamera = mpCamera
        f.Nleft = Nleft
        f.Nright = Nright
        f.monoLeft = monoLeft
        f.monoRight = monoRight
        f.mTcw = mTcw
        f.mbHasPose = false
        f.mbHasVelocity = false
        f.mGrid = mGrid
        // Second camera (E1-E5): copied as the C++ copy constructor does (mGridRight only if Nleft > 0).
        f.mpORBextractorRight = mpORBextractorRight
        f.mvKeysRight = mvKeysRight
        f.mDescriptorsRight = mDescriptorsRight
        f.mpCamera2 = mpCamera2
        f.mTlr = mTlr
        f.mRlr = mRlr
        f.mtlr = mtlr
        f.mTrl = mTrl
        f.mvLeftToRightMatch = mvLeftToRightMatch
        f.mvRightToLeftMatch = mvRightToLeftMatch
        f.mvStereo3Dpoints = mvStereo3Dpoints
        f.mpMutexImu = mpMutexImu
        if Nleft > 0 {
            f.mGridRight = mGridRight
        }
        f.mmProjectPoints = mmProjectPoints
        f.mmMatchedInImage = mmMatchedInImage
        f.mTimeStereoMatch = mTimeStereoMatch
        f.mTimeORB_Ext = mTimeORB_Ext

        if mbHasPose {
            f.SetPose(GetPose())
        }
        if HasVelocity() {
            f.SetVelocity(GetVelocity())
        }
        return f
    }

    /// Frame(imLeft, imRight, timeStamp, extractorLeft, extractorRight, voc, K, distCoef, bf, thDepth,
    /// pCamera, pPrevF, ImuCalib): the stereo constructor for rectified pinhole pairs (E1, E2).
    /// ComputeStereoMatches gets mb = mbf / K(0,0) explicitly (FrameStereo.swift: the C++ reads mb
    /// before it sets it).
    init(_ imLeft: OrbGrayImage, _ imRight: OrbGrayImage, _ timeStamp: Double, _ extractorLeft: ORBExtractor,
         _ extractorRight: ORBExtractor, _ voc: ORBVocabulary, _ K: Matrix3f, _ distCoef: [Float], _ bf: Float,
         _ thDepth: Float, _ pCamera: GeometricCamera, _ pPrevF: Frame?, _ ImuCalib: IMU.Calib) {
        mpcpi = nil
        mpORBvocabulary = voc
        mpORBextractorLeft = extractorLeft
        mpORBextractorRight = extractorRight
        mTimeStamp = timeStamp
        mK_ = K
        mDistCoef = distCoef
        mbf = bf
        mThDepth = thDepth
        mImuCalib = ImuCalib
        mpImuPreintegrated = nil
        mpPrevFrame = pPrevF
        mpImuPreintegratedFrame = nil
        mpReferenceKF = nil
        mbIsSet = false
        mbImuPreintegrated = false
        mpCamera = pCamera
        mpCamera2 = nil
        mbHasPose = false
        mbHasVelocity = false

        // Frame ID
        mnId = Frame.nNextId
        Frame.nNextId += 1

        // Scale Level Info
        setScaleLevelInfo(extractorLeft)

        // ORB extraction (left and right, lapping area {0, 0})
        let registerTimes = OrbSlamOptions.current.registerTimes
        let time_StartExtORB = registerTimes ? cppSteadyNow() : 0
        extractLeftAndRight(imLeft, 0, 0, imRight, 0, 0)
        if registerTimes {
            mTimeORB_Ext = cppDurationMs(time_StartExtORB, cppSteadyNow())
        }

        N = mvKeys.count
        if mvKeys.isEmpty {
            return
        }

        UndistortKeyPoints()

        let time_StartStereoMatches = registerTimes ? cppSteadyNow() : 0
        // mb is read here before the C++ assigns it (see ComputeStereoMatches): the stale value of the
        // previous frame's temporary, mbf / fx, and on the very first frame 0 (zero-filled memory, known
        // deviation 4: maxD = mbf / 0 = +inf). Checked 5 Dec 2026: with 0 on the first frame the port equals
        // the C++ (oracle, --sync, keyframes and map points in creation order) on EuRoC V1_01 and MH_01
        // stereo for 1000 frames; with mbf / fx it had one stereo point more on frame 0 (545 vs 544).
        ComputeStereoMatches(mbOverride: Frame.mbInitialComputations ? 0 : mbf / K[r: 0, c: 0])
        if registerTimes {
            mTimeStereoMatch = cppDurationMs(time_StartStereoMatches, cppSteadyNow())
        }

        mvpMapPoints = [MapPoint?](repeating: nil, count: N)
        mvbOutlier = [Bool](repeating: false, count: N)
        mmProjectPoints = SortedMap<Int, Point2f>()
        mmMatchedInImage = SortedMap<Int, Point2f>()

        // This is done only for the first Frame (or after a change in the calibration)
        if Frame.mbInitialComputations {
            firstFrameComputations(imLeft, K)
        }

        mb = mbf / Frame.fx

        if let pPrevF = pPrevF {
            if pPrevF.HasVelocity() {
                SetVelocity(pPrevF.GetVelocity())
            }
        } else {
            mVw = Vector3f(repeating: 0)
        }

        // Set no stereo fisheye information
        Nleft = -1
        Nright = -1
        mvLeftToRightMatch = []
        mvRightToLeftMatch = []
        mvStereo3Dpoints = []
        monoLeft = -1
        monoRight = -1

        AssignFeaturesToGrid()
    }

    /// Frame(imGray, imDepth, timeStamp, extractor, voc, K, distCoef, bf, thDepth, pCamera, pPrevF,
    /// ImuCalib): the RGB-D constructor (E3, E4). imDepth is the CV_32F depth after
    /// Tracking::GrabImageRGBD's conversion, of the grey image's size.
    init(_ imGray: OrbGrayImage, _ imDepth: FloatImage, _ timeStamp: Double, _ extractor: ORBExtractor,
         _ voc: ORBVocabulary, _ K: Matrix3f, _ distCoef: [Float], _ bf: Float, _ thDepth: Float,
         _ pCamera: GeometricCamera, _ pPrevF: Frame?, _ ImuCalib: IMU.Calib) {
        mpcpi = nil
        mpORBvocabulary = voc
        mpORBextractorLeft = extractor
        mpORBextractorRight = nil
        mTimeStamp = timeStamp
        mK_ = K
        mDistCoef = distCoef
        mbf = bf
        mThDepth = thDepth
        mImuCalib = ImuCalib
        mpImuPreintegrated = nil
        mpPrevFrame = pPrevF
        mpImuPreintegratedFrame = nil
        mpReferenceKF = nil
        mbIsSet = false
        mbImuPreintegrated = false
        mpCamera = pCamera
        mpCamera2 = nil
        mbHasPose = false
        mbHasVelocity = false

        // Frame ID
        mnId = Frame.nNextId
        Frame.nNextId += 1

        // Scale Level Info
        setScaleLevelInfo(extractor)

        // ORB extraction
        let registerTimes = OrbSlamOptions.current.registerTimes
        let time_StartExtORB = registerTimes ? cppSteadyNow() : 0
        ExtractORB(0, imGray, 0, 0)
        if registerTimes {
            mTimeORB_Ext = cppDurationMs(time_StartExtORB, cppSteadyNow())
        }

        N = mvKeys.count

        if mvKeys.isEmpty {
            return
        }

        UndistortKeyPoints()

        ComputeStereoFromRGBD(imDepth)

        mvpMapPoints = [MapPoint?](repeating: nil, count: N)

        mmProjectPoints = SortedMap<Int, Point2f>()
        mmMatchedInImage = SortedMap<Int, Point2f>()

        mvbOutlier = [Bool](repeating: false, count: N)

        // This is done only for the first Frame (or after a change in the calibration)
        if Frame.mbInitialComputations {
            firstFrameComputations(imGray, K)
        }

        mb = mbf / Frame.fx

        if let pPrevF = pPrevF {
            if pPrevF.HasVelocity() {
                SetVelocity(pPrevF.GetVelocity())
            }
        } else {
            mVw = Vector3f(repeating: 0)
        }

        // Set no stereo fisheye information
        Nleft = -1
        Nright = -1
        mvLeftToRightMatch = []
        mvRightToLeftMatch = []
        mvStereo3Dpoints = []
        monoLeft = -1
        monoRight = -1

        AssignFeaturesToGrid()
    }

    /// Frame(imLeft, imRight, timeStamp, extractorLeft, extractorRight, voc, K, distCoef, bf, thDepth,
    /// pCamera, pCamera2, Tlr, pPrevF, ImuCalib): the two-camera constructor (fisheye stereo with
    /// lapping areas, KannalaBrandt8; E5).
    init(_ imLeft: OrbGrayImage, _ imRight: OrbGrayImage, _ timeStamp: Double, _ extractorLeft: ORBExtractor,
         _ extractorRight: ORBExtractor, _ voc: ORBVocabulary, _ K: Matrix3f, _ distCoef: [Float], _ bf: Float,
         _ thDepth: Float, _ pCamera: GeometricCamera, _ pCamera2: GeometricCamera, _ Tlr: Sophus.SE3f,
         _ pPrevF: Frame?, _ ImuCalib: IMU.Calib) {
        mpcpi = nil
        mpORBvocabulary = voc
        mpORBextractorLeft = extractorLeft
        mpORBextractorRight = extractorRight
        mTimeStamp = timeStamp
        mK_ = K
        mDistCoef = distCoef
        mbf = bf
        mThDepth = thDepth
        mImuCalib = ImuCalib
        mpImuPreintegrated = nil
        mpPrevFrame = pPrevF
        mpImuPreintegratedFrame = nil
        mpReferenceKF = nil
        mbImuPreintegrated = false
        mpCamera = pCamera
        mpCamera2 = pCamera2
        mbHasPose = false
        mbHasVelocity = false

        imgLeft = imLeft
        imgRight = imRight

        // Frame ID
        mnId = Frame.nNextId
        Frame.nNextId += 1

        // Scale Level Info
        setScaleLevelInfo(extractorLeft)

        // ORB extraction (the lapping areas of the two cameras)
        let registerTimes = OrbSlamOptions.current.registerTimes
        let time_StartExtORB = registerTimes ? cppSteadyNow() : 0
        let lapping1 = (pCamera as! KannalaBrandt8).mvLappingArea
        let lapping2 = (pCamera2 as! KannalaBrandt8).mvLappingArea
        extractLeftAndRight(imLeft, lapping1[0], lapping1[1], imRight, lapping2[0], lapping2[1])
        if registerTimes {
            mTimeORB_Ext = cppDurationMs(time_StartExtORB, cppSteadyNow())
        }

        Nleft = mvKeys.count
        Nright = mvKeysRight.count
        N = Nleft + Nright

        if N == 0 {
            return
        }

        // This is done only for the first Frame (or after a change in the calibration)
        if Frame.mbInitialComputations {
            firstFrameComputations(imLeft, K)
        }

        mb = mbf / Frame.fx

        // Sophus/Eigen
        let rel = frameStereoRelativePose(Tlr)
        mTlr = rel.mTlr
        mTrl = rel.mTrl
        mRlr = rel.mRlr
        mtlr = rel.mtlr

        let time_StartStereoMatches = registerTimes ? cppSteadyNow() : 0
        ComputeStereoFishEyeMatches()
        if registerTimes {
            mTimeStereoMatch = cppDurationMs(time_StartStereoMatches, cppSteadyNow())
        }

        // Put all descriptors in the same matrix
        mDescriptors += mDescriptorsRight

        mvpMapPoints = [MapPoint?](repeating: nil, count: N)
        mvbOutlier = [Bool](repeating: false, count: N)

        AssignFeaturesToGrid()

        UndistortKeyPoints()
    }

    /// Frame::GetRelativePoseTrl
    func GetRelativePoseTrl() -> Sophus.SE3f { mTrl }
    /// Frame::GetRelativePoseTlr
    func GetRelativePoseTlr() -> Sophus.SE3f { mTlr }
    /// Frame::GetRelativePoseTlr_rotation
    func GetRelativePoseTlr_rotation() -> Matrix3f { mTlr.rotationMatrix() }
    /// Frame::GetRelativePoseTlr_translation
    func GetRelativePoseTlr_translation() -> Vector3f { mTlr.translation() }

    /// The "Scale Level Info" block shared by every constructor.
    private func setScaleLevelInfo(_ extractor: ORBExtractor) {
        mnScaleLevels = extractor.nLevels
        mfScaleFactor = extractor.scaleFactor
        mfLogScaleFactor = log(mfScaleFactor)
        mvScaleFactors = extractor.scaleFactors
        mvInvScaleFactors = extractor.invScaleFactors
        mvLevelSigma2 = extractor.levelSigma2
        mvInvLevelSigma2 = extractor.invLevelSigma2
    }

    /// The `if(mbInitialComputations)` block of the stereo, RGB-D and fisheye constructors
    /// (fx = K.at<float>(0,0) ... from the K argument).
    private func firstFrameComputations(_ imLeft: OrbGrayImage, _ K: Matrix3f) {
        ComputeImageBounds(imLeft)

        Frame.mfGridElementWidthInv = Float(FRAME_GRID_COLS) / Float(Frame.mnMaxX - Frame.mnMinX)
        Frame.mfGridElementHeightInv = Float(FRAME_GRID_ROWS) / Float(Frame.mnMaxY - Frame.mnMinY)

        Frame.fx = K[r: 0, c: 0]
        Frame.fy = K[r: 1, c: 1]
        Frame.cx = K[r: 0, c: 2]
        Frame.cy = K[r: 1, c: 2]
        Frame.invfx = 1.0 / Frame.fx
        Frame.invfy = 1.0 / Frame.fy

        Frame.mbInitialComputations = false
    }

    /// `thread threadLeft(&Frame::ExtractORB, this, 0, imLeft, x0, x1); thread threadRight(...1...);
    /// join both`. Sequential by default; two threads with OrbSlamOptions.threads (the two writes go
    /// to disjoint members and the extractors are separate objects, so the output is the same).
    private func extractLeftAndRight(_ imLeft: OrbGrayImage, _ lx0: Int, _ lx1: Int,
                                     _ imRight: OrbGrayImage, _ rx0: Int, _ rx1: Int) {
        if OrbSlamOptions.current.threads {
            var right: (keypoints: [ORBKeyPoint], descriptors: [UInt8], monoCount: Int) = ([], [], -1)
            let rightThread = CppThread(name: "Frame.ExtractORB.right") { [self] in
                right = self.runExtractor(self.mpORBextractorRight!, imRight, rx0, rx1)
            }
            ExtractORB(0, imLeft, lx0, lx1)
            rightThread.join()
            mvKeysRight = right.keypoints
            mDescriptorsRight = right.descriptors
            monoRight = right.monoCount
        } else {
            ExtractORB(0, imLeft, lx0, lx1)
            ExtractORB(1, imRight, rx0, rx1)
        }
    }

    private func runExtractor(_ extractor: ORBExtractor, _ im: OrbGrayImage, _ x0: Int, _ x1: Int)
        -> (keypoints: [ORBKeyPoint], descriptors: [UInt8], monoCount: Int) {
        im.pixels.withUnsafeBufferPointer { buf in
            if buf.baseAddress == nil { return ([], [], -1) }
            return extractor.extract(gray: buf.baseAddress!, width: im.width, height: im.height,
                                     stride: im.width, lappingArea: (x0, x1))
        }
    }

    /// Frame::ComputeStereoMatches (pinhole stereo; calls frameComputeStereoMatches of FrameStereo.swift).
    /// `mbOverride`: the C++ constructor calls this before it assigns mb, so it reads an uninitialised
    /// member; the constructor passes what the C++ reads in practice: 0 on the first frame, then the
    /// previous frame's mbf / K(0,0).
    func ComputeStereoMatches(mbOverride: Float? = nil) {
        let r = frameComputeStereoMatches(mvKeys, mDescriptors, mvKeysRight, mDescriptorsRight,
                                          mpORBextractorLeft!.pyramid, mpORBextractorRight!.pyramid,
                                          mvScaleFactors, mvInvScaleFactors, mbOverride ?? mb, mbf)
        mvuRight = r.mvuRight
        mvDepth = r.mvDepth
    }
    /// Frame::ComputeStereoFromRGBD
    func ComputeStereoFromRGBD(_ imDepth: FloatImage) {
        let r = frameComputeStereoFromRGBD(mvKeys, mvKeysUn, imDepth.pixels, imDepth.width, mbf)
        mvuRight = r.mvuRight
        mvDepth = r.mvDepth
    }
    /// Frame::ComputeStereoFishEyeMatches (mDescriptors holds the left rows only here: the
    /// constructor concatenates the right rows afterwards)
    func ComputeStereoFishEyeMatches() {
        let r = frameComputeStereoFishEyeMatches(mvKeys, mvKeysRight, mDescriptors, mDescriptorsRight,
                                                 monoLeft, monoRight, mvLevelSigma2,
                                                 mpCamera as! KannalaBrandt8, mpCamera2!, mRlr, mtlr)
        mvLeftToRightMatch = r.mvLeftToRightMatch
        mvRightToLeftMatch = r.mvRightToLeftMatch
        mvDepth = r.mvDepth
        mvuRight = r.mvuRight
        mvStereo3Dpoints = r.mvStereo3Dpoints
        mnCloseMPs = r.mnCloseMPs
    }
    /// Frame::isInFrustumChecks (the per-camera test of the two-camera isInFrustum)
    func isInFrustumChecks(_ pMP: MapPoint, _ viewingCosLimit: Float, _ bRight: Bool = false) -> Bool {
        // mpCamera2 is read only for bRight, as in the C++.
        frameIsInFrustumChecks(pMP, viewingCosLimit, bRight, self, mpCamera2 ?? mpCamera!, mTlr, mTrl)
    }
    /// Frame::UnprojectStereoFishEye
    func UnprojectStereoFishEye(_ i: Int) -> Vector3f {
        frameUnprojectStereoFishEye(i, mvStereo3Dpoints, mRwc, mOw)
    }

    /// Frame(imGray, timeStamp, extractor, voc, pCamera, distCoef, bf, thDepth, pPrevF, ImuCalib)
    init(_ imGray: OrbGrayImage, _ timeStamp: Double, _ extractor: ORBExtractor, _ voc: ORBVocabulary,
         _ pCamera: GeometricCamera, _ distCoef: [Float], _ bf: Float, _ thDepth: Float,
         _ pPrevF: Frame?, _ ImuCalib: IMU.Calib) {
        mpcpi = nil
        mpORBvocabulary = voc
        mpORBextractorLeft = extractor
        mTimeStamp = timeStamp
        mK_ = pCamera.toK_()
        mDistCoef = distCoef
        mbf = bf
        mThDepth = thDepth
        mImuCalib = ImuCalib
        mpImuPreintegrated = nil
        mpPrevFrame = pPrevF
        mpImuPreintegratedFrame = nil
        mpReferenceKF = nil
        mbIsSet = false
        mbImuPreintegrated = false
        mpCamera = pCamera
        mbHasPose = false
        mbHasVelocity = false

        // Frame ID
        mnId = Frame.nNextId
        Frame.nNextId += 1

        // Scale Level Info
        mnScaleLevels = extractor.nLevels
        mfScaleFactor = extractor.scaleFactor
        mfLogScaleFactor = log(mfScaleFactor)
        mvScaleFactors = extractor.scaleFactors
        mvInvScaleFactors = extractor.invScaleFactors
        mvLevelSigma2 = extractor.levelSigma2
        mvInvLevelSigma2 = extractor.invLevelSigma2

        // ORB extraction
        let registerTimes = OrbSlamOptions.current.registerTimes
        let time_StartExtORB = registerTimes ? cppSteadyNow() : 0
        ExtractORB(0, imGray, 0, 1000)
        if registerTimes {
            mTimeORB_Ext = cppDurationMs(time_StartExtORB, cppSteadyNow())
        }

        N = mvKeys.count
        if mvKeys.isEmpty {
            return
        }

        UndistortKeyPoints()

        // Set no stereo information
        mvuRight = [Float](repeating: -1, count: N)
        mvDepth = [Float](repeating: -1, count: N)
        mnCloseMPs = 0

        mvpMapPoints = [MapPoint?](repeating: nil, count: N)

        mvbOutlier = [Bool](repeating: false, count: N)

        // This is done only for the first Frame (or after a change in the calibration)
        if Frame.mbInitialComputations {
            ComputeImageBounds(imGray)

            Frame.mfGridElementWidthInv = Float(FRAME_GRID_COLS) / Float(Frame.mnMaxX - Frame.mnMinX)
            Frame.mfGridElementHeightInv = Float(FRAME_GRID_ROWS) / Float(Frame.mnMaxY - Frame.mnMinY)

            let K = pCamera.toK_()
            Frame.fx = K[r: 0, c: 0]
            Frame.fy = K[r: 1, c: 1]
            Frame.cx = K[r: 0, c: 2]
            Frame.cy = K[r: 1, c: 2]
            Frame.invfx = 1.0 / Frame.fx
            Frame.invfy = 1.0 / Frame.fy

            Frame.mbInitialComputations = false
        }

        mb = mbf / Frame.fx

        // Set no stereo fisheye information
        Nleft = -1
        Nright = -1
        monoLeft = -1
        monoRight = -1

        AssignFeaturesToGrid()

        if let pPrevF = pPrevF {
            if pPrevF.HasVelocity() {
                SetVelocity(pPrevF.GetVelocity())
            }
        } else {
            mVw = Vector3f(repeating: 0)
        }
    }

    /// Frame::ExtractORB(flag, im, x0, x1): flag 0 the left extractor, otherwise the right one.
    func ExtractORB(_ flag: Int, _ im: OrbGrayImage, _ x0: Int, _ x1: Int) {
        if flag == 0 {
            let r = runExtractor(mpORBextractorLeft!, im, x0, x1)
            mvKeys = r.keypoints
            mDescriptors = r.descriptors
            monoLeft = r.monoCount
        } else {
            let r = runExtractor(mpORBextractorRight!, im, x0, x1)
            mvKeysRight = r.keypoints
            mDescriptorsRight = r.descriptors
            monoRight = r.monoCount
        }
    }

    /// Frame::ComputeBoW (Converter::toDescriptorVector is the row split of mDescriptors).
    func ComputeBoW() {
        if mBowVec.isEmpty {
            mpORBvocabulary!.transform(mDescriptors, mDescriptors.count / 32, &mBowVec, &mFeatVec, 4)
        }
    }

    /// Frame::SetPose
    func SetPose(_ Tcw: Sophus.SE3f) {
        mTcw = Tcw

        UpdatePoseMatrices()
        mbIsSet = true
        mbHasPose = true
    }

    /// Frame::SetVelocity
    func SetVelocity(_ Vwb: Vector3f) {
        mVw = Vwb
        mbHasVelocity = true
    }
    /// Frame::GetVelocity
    func GetVelocity() -> Vector3f { mVw }

    /// Frame::SetImuPoseVelocity
    func SetImuPoseVelocity(_ Rwb: Matrix3f, _ twb: Vector3f, _ Vwb: Vector3f) {
        mVw = Vwb
        mbHasVelocity = true

        let Twb = Sophus.SE3f(Rwb, twb)
        let Tbw = Twb.inverse()

        mTcw = mImuCalib.mTcb * Tbw

        UpdatePoseMatrices()
        mbIsSet = true
        mbHasPose = true
    }

    /// Frame::GetImuPosition: mRwc * mImuCalib.mTcb.translation() + mOw
    func GetImuPosition() -> Vector3f {
        lieMatMul(mRwc, mImuCalib.mTcb.translation()) + mOw
    }
    /// Frame::GetImuRotation: mRwc * mImuCalib.mTcb.rotationMatrix()
    func GetImuRotation() -> Matrix3f {
        lieMatMul(mRwc, mImuCalib.mTcb.rotationMatrix())
    }
    /// Frame::GetImuPose: mTcw.inverse() * mImuCalib.mTcb
    func GetImuPose() -> Sophus.SE3f {
        mTcw.inverse() * mImuCalib.mTcb
    }

    /// Frame::SetNewBias
    func SetNewBias(_ b: IMU.Bias) {
        mImuBias = b
        if let p = mpImuPreintegrated {
            p.SetNewBias(b)
        }
    }

    /// Frame::isInFrustum (the Nleft == -1 branch; isInFrustumChecks for the left camera is the
    /// same computation, written once here as in the monocular C++ branch).
    func isInFrustum(_ pMP: MapPoint, _ viewingCosLimit: Float) -> Bool {
        if Nleft != -1 {
            return frameIsInFrustumStereo(pMP, viewingCosLimit, self, mpCamera2!, mTlr, mTrl)
        }
        pMP.mbTrackInView = false
        pMP.mTrackProjX = -1
        pMP.mTrackProjY = -1

        // 3D in absolute coordinates
        let P = pMP.GetWorldPos()

        // 3D in camera coordinates
        let Pc = lieMatMul(mRcw, P) + mtcw
        let Pc_dist = eigenNorm(Pc)

        // Check positive depth
        let PcZ = Pc.z
        let invz = 1.0 / PcZ
        if PcZ < 0.0 {
            return false
        }

        let uv = mpCamera!.project(Pc)

        if uv.x < Frame.mnMinX || uv.x > Frame.mnMaxX {
            return false
        }
        if uv.y < Frame.mnMinY || uv.y > Frame.mnMaxY {
            return false
        }

        pMP.mTrackProjX = uv.x
        pMP.mTrackProjY = uv.y

        // Check distance is in the scale invariance region of the MapPoint
        let maxDistance = pMP.GetMaxDistanceInvariance()
        let minDistance = pMP.GetMinDistanceInvariance()
        let PO = P - mOw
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
        let nPredictedLevel = pMP.PredictScale(dist, self)

        // Data used by the tracking
        pMP.mbTrackInView = true
        pMP.mTrackProjX = uv.x
        pMP.mTrackProjXR = uv.x.addingProduct(-mbf, invz)

        pMP.mTrackDepth = Pc_dist

        pMP.mTrackProjY = uv.y
        pMP.mnTrackScaleLevel = nPredictedLevel
        pMP.mTrackViewCos = viewCos

        return true
    }

    /// Frame::ProjectPointDistort (float arithmetic, with clang's multiply-add contraction).
    func ProjectPointDistort(_ pMP: MapPoint, _ kp: inout Point2f, _ u: inout Float, _ v: inout Float) -> Bool {
        // 3D in absolute coordinates
        let P = pMP.GetWorldPos()

        // 3D in camera coordinates
        let Pc = lieMatMul(mRcw, P) + mtcw
        let PcX = Pc.x
        let PcY = Pc.y
        let PcZ = Pc.z

        // Check positive depth
        if PcZ < 0.0 {
            print("Negative depth: \(PcZ)")
            return false
        }

        // Project in image and check it is not outside
        let invz = 1.0 / PcZ
        u = (Frame.fx * PcX).multipliedAdding(invz, Frame.cx)
        v = (Frame.fy * PcY).multipliedAdding(invz, Frame.cy)

        if u < Frame.mnMinX || u > Frame.mnMaxX {
            return false
        }
        if v < Frame.mnMinY || v > Frame.mnMaxY {
            return false
        }

        let x = (u - Frame.cx) * Frame.invfx
        let y = (v - Frame.cy) * Frame.invfy
        let r2 = (y * y).addingProduct(x, x)  // x * x + y * y contracted: fma(x, x, y * y)
        let k1 = mDistCoef[0]
        let k2 = mDistCoef[1]
        let p1 = mDistCoef[2]
        let p2 = mDistCoef[3]
        var k3: Float = 0
        if mDistCoef.count == 5 {
            k3 = mDistCoef[4]
        }

        // Radial distorsion: 1 + k1*r2 + k2*r2*r2 + k3*r2*r2*r2
        let rad0 = k1.multipliedAdding(r2, 1)
        let rad1 = (k2 * r2).multipliedAdding(r2, rad0)
        let rad = ((k3 * r2) * r2).multipliedAdding(r2, rad1)
        var x_distort = x * rad
        var y_distort = y * rad

        // Tangential distorsion
        let tx = (2 * x).multipliedAdding(x, r2)
        let ty = (2 * y).multipliedAdding(y, r2)
        x_distort = x_distort + (((2 * p1) * x).multipliedAdding(y, p2 * tx))
        y_distort = y_distort + (p1.multipliedAdding(ty, ((2 * p2) * x) * y))

        let u_distort = x_distort.multipliedAdding(Frame.fx, Frame.cx)
        let v_distort = y_distort.multipliedAdding(Frame.fy, Frame.cy)

        u = u_distort
        v = v_distort

        kp = Point2f(u, v)

        return true
    }

    /// Frame::inRefCoordinates: mRcw * pCw + mtcw
    func inRefCoordinates(_ pCw: Vector3f) -> Vector3f { lieMatMul(mRcw, pCw) + mtcw }

    /// Frame::PosInGrid: round() is std::round (half away from zero).
    func PosInGrid(_ kp: ORBKeyPoint, _ posX: inout Int, _ posY: inout Int) -> Bool {
        posX = cppInt(((kp.x - Frame.mnMinX) * Frame.mfGridElementWidthInv).rounded(.toNearestOrAwayFromZero))
        posY = cppInt(((kp.y - Frame.mnMinY) * Frame.mfGridElementHeightInv).rounded(.toNearestOrAwayFromZero))

        // Keypoint's coordinates are undistorted, which could cause to go out of the image
        if posX < 0 || posX >= FRAME_GRID_COLS || posY < 0 || posY >= FRAME_GRID_ROWS {
            return false
        }

        return true
    }

    /// Frame::GetFeaturesInArea (both branches: Nleft == -1 searches mvKeysUn, otherwise mvKeys /
    /// mvKeysRight with the grid of the camera bRight selects).
    func GetFeaturesInArea(_ x: Float, _ y: Float, _ r: Float, _ minLevel: Int = -1, _ maxLevel: Int = -1,
                           _ bRight: Bool = false) -> [Int] {
        frameGetFeaturesInArea(x, y, r, minLevel, maxLevel, bRight, N, Nleft, mvKeys, mvKeysUn, mvKeysRight,
                               mGrid, mGridRight, Frame.mnMinX, Frame.mnMinY,
                               Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv)
    }

    /// Frame::UnprojectStereo: monocular frames have no depth (mvDepth < 0), returns false.
    func UnprojectStereo(_ i: Int, _ x3D: inout Vector3f) -> Bool {
        let z = mvDepth[i]
        if z > 0 {
            let u = mvKeysUn[i].x
            let v = mvKeysUn[i].y
            let x = (u - Frame.cx) * z * Frame.invfx
            let y = (v - Frame.cy) * z * Frame.invfy
            let x3Dc = Vector3f(x, y, z)
            x3D = lieMatMul(mRwc, x3Dc) + mOw
            return true
        } else {
            return false
        }
    }
    /// Frame::imuIsPreintegrated (the mutex is dropped, PORTING.md section 2)
    func imuIsPreintegrated() -> Bool { mbImuPreintegrated }
    /// Frame::setIntegrated
    func setIntegrated() { mbImuPreintegrated = true }
    func isSet() -> Bool { mbIsSet }

    /// Frame::UpdatePoseMatrices
    func UpdatePoseMatrices() {
        let Twc = mTcw.inverse()
        mRwc = Twc.rotationMatrix()
        mOw = Twc.translation()
        mRcw = mTcw.rotationMatrix()
        mtcw = mTcw.translation()
    }

    func GetCameraCenter() -> Vector3f { mOw }
    func GetRotationInverse() -> Matrix3f { mRwc }
    func GetPose() -> Sophus.SE3f { mTcw }
    func GetRwc() -> Matrix3f { mRwc }
    func GetOw() -> Vector3f { mOw }
    func HasPose() -> Bool { mbHasPose }
    func HasVelocity() -> Bool { mbHasVelocity }

    /// Descriptor row i (32 bytes) of mDescriptors.
    func descriptor(_ i: Int) -> ArraySlice<UInt8> { mDescriptors[(i * 32)..<(i * 32 + 32)] }

    // Private in C++.
    /// Frame::UndistortKeyPoints
    func UndistortKeyPoints() {
        if mDistCoef[0] == 0.0 {
            mvKeysUn = mvKeys
            return
        }

        // Fill matrix with points
        var pts = [Point2f](repeating: Point2f(0, 0), count: N)
        for i in 0..<N {
            pts[i] = Point2f(mvKeys[i].x, mvKeys[i].y)
        }

        // Undistort points
        let und = cvUndistortPoints(pts, mK_, mDistCoef)

        // Fill undistorted keypoint vector
        mvKeysUn = [ORBKeyPoint](repeating: ORBKeyPoint(x: 0, y: 0, angle: 0, octave: 0, response: 0, size: 0), count: N)
        for i in 0..<N {
            var kp = mvKeys[i]
            kp.x = und[i].x
            kp.y = und[i].y
            mvKeysUn[i] = kp
        }
    }

    /// Frame::ComputeImageBounds
    func ComputeImageBounds(_ imLeft: OrbGrayImage) {
        if mDistCoef[0] != 0.0 {
            let w = Float(imLeft.width), h = Float(imLeft.height)
            let pts = [Point2f(0.0, 0.0), Point2f(w, 0.0), Point2f(0.0, h), Point2f(w, h)]
            let m = cvUndistortPoints(pts, mK_, mDistCoef)

            // Undistort corners (std::min(a, b) = (b < a) ? b : a, std::max(a, b) = (a < b) ? b : a)
            Frame.mnMinX = m[2].x < m[0].x ? m[2].x : m[0].x
            Frame.mnMaxX = m[1].x < m[3].x ? m[3].x : m[1].x
            Frame.mnMinY = m[1].y < m[0].y ? m[1].y : m[0].y
            Frame.mnMaxY = m[2].y < m[3].y ? m[3].y : m[2].y
        } else {
            Frame.mnMinX = 0.0
            Frame.mnMaxX = Float(imLeft.width)
            Frame.mnMinY = 0.0
            Frame.mnMaxY = Float(imLeft.height)
        }
    }

    /// Frame::AssignFeaturesToGrid (Nleft != -1: the left keypoints go to mGrid, the right ones to mGridRight)
    func AssignFeaturesToGrid() {
        let g = frameAssignFeaturesToGrid(N, Nleft, mvKeys, mvKeysUn, mvKeysRight, Frame.mnMinX, Frame.mnMinY,
                                          Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv)
        mGrid = g.mGrid
        if Nleft != -1 {
            mGridRight = g.mGridRight
        }
    }
}
