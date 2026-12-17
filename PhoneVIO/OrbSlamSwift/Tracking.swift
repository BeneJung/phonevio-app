//
//  Tracking.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's Tracking (src/Tracking.cc, include/Tracking.h, commit 4452a3c) for
//  every sensor (MONOCULAR, STEREO, RGBD, IMU_MONOCULAR, IMU_STEREO, IMU_RGBD; the stereo / RGB-D
//  grab functions, StereoInitialization and the stereo part of newParameterLoader are in
//  TrackingStereo.swift): the constructor with newParameterLoader (Settings),
//  GrabImageMonocular, GrabImuData, PreintegrateIMU, PredictStateIMU, ResetFrameIMU, Track,
//  MonocularInitialization, CreateInitialMapMonocular, CreateMapInAtlas, CheckReplacedInLastFrame,
//  TrackReferenceKeyFrame, UpdateLastFrame, TrackWithMotionModel, TrackLocalMap, NeedNewKeyFrame,
//  CreateNewKeyFrame, SearchLocalPoints, UpdateLocalMap / Points / KeyFrames, Relocalization,
//  Reset, ResetActiveMap, GetLocalMapMPS, UpdateFrameIMU, NewDataset / GetNumberDataset,
//  GetMatchesInliers, the stop flags (RequestStop, isStopped, Release, stopRequested, Stop).
//  Changes:
//  - Sequential threads (PORTING.md): Tracking asks the LocalMapping object for its state, and the
//    sequential LocalMapping answers as an idle mapper would (AcceptKeyFrames true,
//    KeyframesInQueue 0, isStopped / stopRequested false, IsInitializing false). Keyframes are
//    inserted into the mapper's queue and processed by System after Track returns.
//  - The wait `while(!mCurrentFrame.imuIsPreintegrated())` of UpdateFrameIMU is dropped (the
//    preintegration runs inside Track before the frame is used); the IMU queue mutex goes.
//  - Frame is a class: `mLastFrame = Frame(mCurrentFrame)` is `mLastFrame = mCurrentFrame.copy()`;
//    Frame* pointers to these members (mpPrevFrame) are set explicitly where the C++ pointer
//    would see the member (PORTING.md). std::list members are arrays.
//  - mnFramesToResetIMU, never set by newParameterLoader, is 0 (PORTING.md). In the C++ it is
//    uninitialised heap memory: Tracking has EIGEN_MAKE_ALIGNED_OPERATOR_NEW, i.e. it is allocated
//    with malloc, which does not zero (measured on the Mac, 4 Dec 2026: 0 in most runs, garbage
//    such as -783091208 in others, which switches off PredictStateIMU in TrackWithMotionModel);
//    0 is the value of zero-filled memory, which the tracking check's oracles enforce.
//  - mbBadImu: Tracking reads LocalMapping.mbBadImuForTracking (a latch, PORTING.md) where the
//    C++ reads mpLocalMapper->mbBadImu.
//  - MonocularInitialization / CreateInitialMapMonocular as upstream: TwoViewReconstruction::ReconstructH
//    computes bestP3D but never assigns vP3D (kept as is in TwoViewReconstruction.swift), so after a
//    homography-based initialisation mvIniP3D holds the stale points of an earlier initialisation
//    (read as the C++ reads them) or is empty. Where the C++ indexes past the end of mvIniP3D (the
//    empty vector: null dereference; a shorter stale vector: out-of-bounds read, undefined behaviour)
//    the Swift array index traps.
//  - Port guards (README.md, "Guards"; act only where upstream crashes or is undefined): the
//    duplicate-IMU-stamp midpoint of PreintegrateIMU (r = 0 where tab == 0, which gives inf / NaN in
//    the C++): it acts only on duplicate IMU stamps and nowhere else (the 16 regression runs have none
//    and stayed byte-identical). The empty-range loop for n = -1, the null guards (UpdateFrameIMU: last / current frame without a last keyframe or
//    preintegration; TrackReferenceKeyFrame without a reference keyframe).
//  - Frame.mpPrevFrame is weak: assignLastFrame (new) re-points the frames whose C++ Frame*
//    would see the new mLastFrame member (mCurrentFrame, mInitialFrame, and the copy itself).
//  - Dropped: the "Saving pointer to frame. imu needs reset..." copies of Track (leaked in the C++,
//    never used; the condition is false with mnFramesToResetIMU = 0), the `#ifdef REGISTER_LOOP`
//    Stop() wait at the end of Track (the macro is not defined in the build; RequestStop / Stop /
//    Release themselves are ported), the unused `phi` / sMPs locals of CreateInitialMapMonocular,
//    the aux1 / aux2 counters of TrackLocalMap (never read), the old settings readers.
//  - As upstream: mFastInit stays false (newParameterLoader leaves it), ResetFrameIMU is empty, Track
//    tests GetIniertialBA2, and mmProjectPoints is always filled.
//  Beyond the monocular core (README.md feature ids, PORTING.md part "Extensions"; every one off or
//  without effect on results by default, the monocular and mono-inertial results are byte-identical
//  to the core):
//  - E1-E5: the stereo / RGB-D branches of Track (StereoInitialization), UpdateLastFrame (visual
//    odometry points in localisation-only mode), NeedNewKeyFrame (close points), CreateNewKeyFrame
//    (map points from depth), TrackLocalMap, TrackWithMotionModel, the two-camera (Nleft != -1) branches.
//  - E7: localisation-only mode (mbOnlyTracking branches, set by InformOnlyTracking).
//  - E9 (OrbSlamOptions.threads): the mutexes of the C++ (mMutexImuQueue, mMutexStop, the map update
//    mutex Track holds for the whole frame) are locked where the C++ locks them (CppMutex: no-op in
//    the sequential mode); Track reads LocalMapping.mbBadImu itself instead of the latch; UpdateFrameIMU
//    waits for the preintegration of the current frame as the C++ does. The mapper queries
//    (AcceptKeyFrames, isStopped, ...) and the reset handshakes (RequestReset) are LocalMapping's: they
//    answer at once in the sequential mode and read the real flags / block in the threads mode.
//    CreateInitialMapMonocular and CreateNewKeyFrame write mPrevKF / mNextKF under
//    KeyFrame.mMutexInertialLinks (new, threads mode only; KeyFrame.swift header).
//  - E10 (OrbSlamOptions.registerTimes): the REGISTER_TIMES blocks of Tracking (vdORBExtract_ms,
//    vdStereoMatch_ms, vdIMUInteg_ms, vdPosePred_ms, vdLMTrack_ms, vdNewKF_ms; vdTrackTotal_ms,
//    vdRectStereo_ms and vdResizeImage_ms are pushed by System, as in the C++). No effect on results.
//  - E13a: mpFrameDrawer.Update / mpMapDrawer.SetCurrentCameraPose calls of Track,
//    CreateInitialMapMonocular and StereoInitialization (nil-safe: only when System has created the
//    drawers; they never change tracking).
//  - Container order (PORTING.md section 4): map<KeyFrame*,int> keyframeCounter of
//    UpdateLocalKeyFrames is a RefMap (ordered by mnId, C++: by address); std::set<MapPoint*>
//    sFound of Relocalization is a RefSet.
//  - ParseCamParamFile / ParseORBParamFile / ParseIMUParamFile (the old settings format: System
//    requires File.version "1.0"), step-by-step mode, the Pangolin viewer, ChangeCalibration,
//    and the statistics files (TimingStats.swift has them) are out of scope. SaveSubTrajectory (E12)
//    is in: it calls System's savers.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

final class Tracking {
    enum eTrackingState: Int {
        case SYSTEM_NOT_READY = -1
        case NO_IMAGES_YET = 0
        case NOT_INITIALIZED = 1
        case OK = 2
        case RECENTLY_LOST = 3
        case LOST = 4
        case OK_KLT = 5
    }

    /// Port guard for threads mode (README.md, "Guards"; acts only where threads mode races).
    /// In threads mode LocalMapping.InitializeIMU writes mState (C++ LocalMapping.cc:1422,
    /// `mpTracker->mState=Tracking::OK`) and LocalMapping.Run reads it (:203, :465) while tracking reads and
    /// writes it, and System reads it (System.cc:317, 389, 465): a data race, undefined behaviour in the C++ and in
    /// Swift (TSan: LocalMapping.swift InitializeIMU / Run against Tracking.Track, System.TrackMonocular).
    /// Every read and write is now indivisible: a leaf lock held for that access only (the C++: relaxed atomic
    /// loads and stores). Each value read is one some interleaving of the unfixed code could give, so results do
    /// not change; the sequential mode's lock is a no-op (CppMutex).
    var mState: eTrackingState {
        get { mMutexRaceFree.lock(); defer { mMutexRaceFree.unlock() }; return _mState }
        set { mMutexRaceFree.lock(); defer { mMutexRaceFree.unlock() }; _mState = newValue }
    }
    private var _mState: eTrackingState = .NO_IMAGES_YET
    /// Leaf lock of mState and mnMatchesInliers (port guards for threads mode): held for one read or one write, never while
    /// calling out. A no-op unless threads mode is on.
    private let mMutexRaceFree = CppMutex()
    var mLastProcessedState: eTrackingState = .NO_IMAGES_YET
    /// System::eSensor raw value.
    var mSensor: Int

    // Current Frame
    var mCurrentFrame = Frame()
    var mLastFrame = Frame()
    var mImGray = OrbGrayImage()

    // Initialization Variables (Monocular)
    var mvIniLastMatches: [Int] = []
    var mvIniMatches: [Int] = []
    var mvbPrevMatched: [Point2f] = []
    var mvIniP3D: [Point3f] = []
    var mInitialFrame = Frame()

    // Lists used to recover the full camera trajectory at the end of the execution.
    var mlRelativeFramePoses: [Sophus.SE3f] = []
    var mlpReferences: [KeyFrame?] = []
    var mlFrameTimes: [Double] = []
    var mlbLost: [Bool] = []

    var mTrackedFr: Int = 0
    var mbStep = false
    /// True if local mapping is deactivated and we are performing only localization (always false here).
    var mbOnlyTracking = false

    var mMeanTrack: Float = 0
    var mbInitWith3KFs = false
    var t0: Double = 0
    var t0vis: Double = 0
    var t0IMU: Double = 0
    var mFastInit = false

    // Protected in C++.
    var mbMapUpdated = false
    var mpImuPreintegratedFromLastKF: IMU.Preintegrated?
    /// std::list<IMU::Point> mlQueueImuData
    var mlQueueImuData: [IMU.Point] = []
    var mvImuFromLastFrame: [IMU.Point] = []

    /// IMU::Calib *mpImuCalib (nil until newParameterLoader for inertial sensors).
    var mpImuCalib: IMU.Calib?
    var mLastBias = IMU.Bias()
    var mbVO = false

    var mpLocalMapper: LocalMapping?
    var mpLoopClosing: LoopClosing?
    var mpORBextractorLeft: ORBExtractor?
    var mpIniORBextractor: ORBExtractor?
    var mpORBVocabulary: ORBVocabulary
    var mpKeyFrameDB: KeyFrameDatabase

    var mbReadyToInitializate = false
    var mbSetInit = false

    // Local Map
    var mpReferenceKF: KeyFrame?
    var mvpLocalKeyFrames: [KeyFrame] = []
    var mvpLocalMapPoints: [MapPoint] = []

    /// System* mpSystem (weak: System owns Tracking).
    weak var mpSystem: System?
    var mpAtlas: Atlas

    // Calibration matrix
    var mK_ = Matrix3f()
    var mDistCoef: [Float] = []
    var mbf: Float = 0
    var mImageScale: Float = 1
    var mImuFreq: Float = 0
    var mImuPer: Double = 0
    var mInsertKFsLost = true

    // New KeyFrame rules (according to fps)
    var mMinFrames: Int = 0
    var mMaxFrames: Int = 0
    var mnFirstImuFrameId: Int = 0
    var mnFramesToResetIMU: Int = 0

    var mThDepth: Float = 0
    var mDepthMapFactor: Float = 1

    // Current matches in frame
    /// Port guard for threads mode (README.md, "Guards"):
    /// LocalMapping.Run reads it through GetMatchesInliers (C++ LocalMapping.cc:149, the bLarge test of the local
    /// inertial BA) while TrackLocalMap counts it up (Tracking.cc:3017-3033): a data race in threads mode. Each read
    /// and write is now indivisible (see mState). Only the tracking thread writes it, so `+= 1` (a read, then a
    /// write) loses nothing. The mapper may read a partial count, as in the C++.
    var mnMatchesInliers: Int {
        get { mMutexRaceFree.lock(); defer { mMutexRaceFree.unlock() }; return _mnMatchesInliers }
        set { mMutexRaceFree.lock(); defer { mMutexRaceFree.unlock() }; _mnMatchesInliers = newValue }
    }
    private var _mnMatchesInliers: Int = 0

    // Last Frame, KeyFrame and Relocalisation Info
    var mpLastKeyFrame: KeyFrame?
    var mnLastKeyFrameId: Int = 0
    var mnLastRelocFrameId: Int = 0
    var mTimeStampLost: Double = 0
    var time_recently_lost: Double = 5.0
    var mnFirstFrameId: Int = 0
    var mnInitialFrameId: Int = 0
    var mnLastInitFrameId: Int = 0
    var mbCreatedMap = false

    // Motion Model
    var mbVelocity = false
    var mVelocity = Sophus.SE3f()

    // Color order (true RGB, false BGR, ignored if grayscale)
    var mbRGB = false

    var mlpTemporalPoints: [MapPoint] = []
    var mnNumDataset: Int = 0

    var mpCamera: GeometricCamera?
    var mpCamera2: GeometricCamera?

    // MARK: Extensions (PORTING.md part "Extensions"; skeleton)
    /// ORBextractor* mpORBextractorRight (stereo, E1/E2/E5)
    var mpORBextractorRight: ORBExtractor?
    /// Sophus::SE3f mTlr (two-camera rigs, E5)
    var mTlr = Sophus.SE3f()
    /// cv::Mat mImRight (the right grey image of the frame being tracked)
    var mImRight = OrbGrayImage()
    /// FrameDrawer* mpFrameDrawer, MapDrawer* mpMapDrawer (E13a; nil until System creates them)
    var mpFrameDrawer: FrameDrawer? {
        // mpFrameDrawer->both = true (newParameterLoader, two cameras): System creates the drawer after
        // Tracking, so the flag is applied when the drawer arrives.
        didSet { if mbDrawerBoth { mpFrameDrawer?.both = true } }
    }
    var mpMapDrawer: MapDrawer?
    /// newParameterLoader found two cameras (FrameDrawer.both)
    var mbDrawerBoth = false
    /// std::mutex mMutexImuQueue, mMutexStop (E9)
    let mMutexImuQueue = CppMutex()
    let mMutexStop = CppMutex()
    /// phonevio, no C++ counterpart (threads mode, PORTING.md X5; finish review 5 Dec 2026): guards the
    /// replacement of mCurrentFrame by the tracking thread against the mapper's and loop closer's reads
    /// (UpdateFrameIMU, t0IMU). The C++ member is a value; in Swift replacing it frees the old Frame.
    let mMutexCurrentFrame = CppMutex()
    /// mCurrentFrame = f, under mMutexCurrentFrame (a no-op lock in the sequential mode)
    @inline(__always) func setCurrentFrame(_ f: Frame) {
        mMutexCurrentFrame.lock(); defer { mMutexCurrentFrame.unlock() }
        mCurrentFrame = f
    }
    /// mCurrentFrame read by another thread (under mMutexCurrentFrame): a strong reference that stays valid
    func currentFrameShared() -> Frame {
        mMutexCurrentFrame.lock(); defer { mMutexCurrentFrame.unlock() }
        return mCurrentFrame
    }
    // REGISTER_TIMES (E10; filled only with OrbSlamOptions.registerTimes)
    var vdRectStereo_ms: [Double] = []
    var vdResizeImage_ms: [Double] = []
    var vdORBExtract_ms: [Double] = []
    var vdStereoMatch_ms: [Double] = []
    var vdIMUInteg_ms: [Double] = []
    var vdPosePred_ms: [Double] = []
    var vdLMTrack_ms: [Double] = []
    var vdNewKF_ms: [Double] = []
    var vdTrackTotal_ms: [Double] = []

    var initID: Int = 0
    var lastID: Int = 0

    var mbStopped = false
    var mbStopRequested = false
    var mbNotStop = false

    /// Tracking(pSys, pVoc, pFrameDrawer, pMapDrawer, pAtlas, pKFDB, strSettingPath, sensor, settings, _nameSeq)
    /// (the settings != NULL path: newParameterLoader).
    init(_ pSys: System, _ pVoc: ORBVocabulary, _ pAtlas: Atlas, _ pKFDB: KeyFrameDatabase, _ strSettingPath: String,
         _ sensor: Int, _ settings: ORB_SLAM3.Settings, _ nameSeq: String = "") {
        mpSystem = pSys
        mpORBVocabulary = pVoc
        mpAtlas = pAtlas
        mpKeyFrameDB = pKFDB
        mSensor = sensor

        mState = .NO_IMAGES_YET
        mTrackedFr = 0
        mbStep = false
        mbOnlyTracking = false
        mbMapUpdated = false
        mbVO = false
        mbReadyToInitializate = false
        mnLastRelocFrameId = 0
        time_recently_lost = 5.0
        mnInitialFrameId = 0
        mbCreatedMap = false
        mnFirstFrameId = 0
        mpCamera2 = nil
        mpLastKeyFrame = nil

        mFastInit = false
        mbSetInit = false
        mnFirstImuFrameId = 0
        mTimeStampLost = 0
        mnMatchesInliers = 0
        mnLastKeyFrameId = 0
        mnLastInitFrameId = 0
        mpReferenceKF = nil

        // Load camera parameters from settings file
        newParameterLoader(settings)

        initID = 0
        lastID = 0
        mbInitWith3KFs = false
        mnNumDataset = 0

        let vpCams = mpAtlas.GetAllCameras()
        print("There are \(vpCams.count) cameras in the atlas")
        for pCam in vpCams {
            if pCam.GetType() == GeometricCamera.CAM_PINHOLE {
                print("Camera \(pCam.GetId()) is pinhole")
            } else if pCam.GetType() == GeometricCamera.CAM_FISHEYE {
                print("Camera \(pCam.GetId()) is fisheye")
            } else {
                print("Camera \(pCam.GetId()) is unknown")
            }
        }
    }

    /// GrabImuData(imuMeasurement)
    func GrabImuData(_ imuMeasurement: IMU.Point) {
        mMutexImuQueue.lock()
        defer { mMutexImuQueue.unlock() }
        mlQueueImuData.append(imuMeasurement)
    }

    func SetLocalMapper(_ pLocalMapper: LocalMapping) { mpLocalMapper = pLocalMapper }
    func SetLoopClosing(_ pLoopClosing: LoopClosing) { mpLoopClosing = pLoopClosing }
    func InformOnlyTracking(_ flag: Bool) { mbOnlyTracking = flag }

    /// newParameterLoader(settings)
    func newParameterLoader(_ settings: ORB_SLAM3.Settings) {
        mpCamera = settings.camera1()
        mpCamera = mpAtlas.AddCamera(mpCamera!)

        if settings.needToUndistort() {
            mDistCoef = settings.camera1DistortionCoef()
        } else {
            mDistCoef = [Float](repeating: 0, count: 4)
        }

        // TODO: missing image scaling and rectification
        mImageScale = 1.0

        mK_ = Matrix3f.identity
        mK_[r: 0, c: 0] = mpCamera!.getParameter(0)
        mK_[r: 1, c: 1] = mpCamera!.getParameter(1)
        mK_[r: 0, c: 2] = mpCamera!.getParameter(2)
        mK_[r: 1, c: 2] = mpCamera!.getParameter(3)

        mMinFrames = 0
        mMaxFrames = cppInt(Double(settings.fps()))
        mbRGB = settings.rgb()

        // ORB parameters
        let nFeatures = settings.nFeatures()
        let nLevels = settings.nLevels()
        let fIniThFAST = cppInt(Double(settings.initThFAST()))
        let fMinThFAST = cppInt(Double(settings.minThFAST()))
        let fScaleFactor = settings.scaleFactor()

        mpORBextractorLeft = ORBExtractor(nFeatures: nFeatures, scaleFactor: fScaleFactor, nLevels: nLevels,
                                          iniThFAST: fIniThFAST, minThFAST: fMinThFAST)

        // Stereo / RGB-D parameters (mpCamera2, mTlr, mbf, mThDepth, mDepthMapFactor, mpORBextractorRight)
        newParameterLoaderStereo(settings)

        if mSensor == System.eSensor.MONOCULAR.rawValue || mSensor == System.eSensor.IMU_MONOCULAR.rawValue {
            mpIniORBextractor = ORBExtractor(nFeatures: 5 * nFeatures, scaleFactor: fScaleFactor, nLevels: nLevels,
                                             iniThFAST: fIniThFAST, minThFAST: fMinThFAST)
        }

        // IMU parameters
        let Tbc = settings.Tbc()
        mInsertKFsLost = settings.insertKFsWhenLost()
        mImuFreq = settings.imuFrequency()
        mImuPer = 0.001 // 1.0 / (double) mImuFreq;
        let Ng = settings.noiseGyro()
        let Na = settings.noiseAcc()
        let Ngw = settings.gyroWalk()
        let Naw = settings.accWalk()

        let sf: Float = mImuFreq.squareRoot()
        mpImuCalib = IMU.Calib(Tbc, Ng * sf, Na * sf, Ngw / sf, Naw / sf)

        mpImuPreintegratedFromLastKF = IMU.Preintegrated(IMU.Bias(), mpImuCalib!)
    }

    // MARK: sensor helpers

    var mbMonoSensor: Bool {
        mSensor == System.eSensor.MONOCULAR.rawValue || mSensor == System.eSensor.IMU_MONOCULAR.rawValue
    }
    /// mSensor == System::IMU_MONOCULAR || IMU_STEREO || IMU_RGBD
    var mbImuSensor: Bool {
        mSensor == System.eSensor.IMU_MONOCULAR.rawValue || mSensor == System.eSensor.IMU_STEREO.rawValue
            || mSensor == System.eSensor.IMU_RGBD.rawValue
    }

    /// `mLastFrame = f` where the C++ Frame* pointers (mpPrevFrame) point at the mLastFrame member:
    /// every frame that has such a pointer sees the new object (PORTING.md, section 3).
    func assignLastFrame(_ f: Frame) {
        if f.mpPrevFrame != nil { f.mpPrevFrame = f }
        mLastFrame = f
        if mCurrentFrame.mpPrevFrame != nil { mCurrentFrame.mpPrevFrame = f }
        if mInitialFrame.mpPrevFrame != nil { mInitialFrame.mpPrevFrame = f }
    }

    /// GrabImageMonocular(im, timestamp, filename): returns mCurrentFrame.GetPose().
    func GrabImageMonocular(_ im: OrbGrayImage, _ timestamp: Double, _ filename: String) -> Sophus.SE3f {
        mImGray = im
        // The runner passes grey images (the colour conversions of the C++ are not needed).

        if mSensor == System.eSensor.MONOCULAR.rawValue {
            if mState == .NOT_INITIALIZED || mState == .NO_IMAGES_YET || (lastID - initID) < mMaxFrames {
                setCurrentFrame(Frame(mImGray, timestamp, mpIniORBextractor!, mpORBVocabulary, mpCamera!, mDistCoef,
                                      mbf, mThDepth, nil, IMU.Calib()))
            } else {
                setCurrentFrame(Frame(mImGray, timestamp, mpORBextractorLeft!, mpORBVocabulary, mpCamera!, mDistCoef,
                                      mbf, mThDepth, nil, IMU.Calib()))
            }
        } else if mSensor == System.eSensor.IMU_MONOCULAR.rawValue {
            if mState == .NOT_INITIALIZED || mState == .NO_IMAGES_YET {
                setCurrentFrame(Frame(mImGray, timestamp, mpIniORBextractor!, mpORBVocabulary, mpCamera!, mDistCoef,
                                      mbf, mThDepth, mLastFrame, mpImuCalib!))
            } else {
                setCurrentFrame(Frame(mImGray, timestamp, mpORBextractorLeft!, mpORBVocabulary, mpCamera!, mDistCoef,
                                      mbf, mThDepth, mLastFrame, mpImuCalib!))
            }
        }

        if mState == .NO_IMAGES_YET {
            t0 = timestamp
        }

        mCurrentFrame.mNameFile = filename
        mCurrentFrame.mnDataset = mnNumDataset

        if OrbSlamOptions.current.registerTimes {
            cppTimingAppend(mCurrentFrame.mTimeORB_Ext) { vdORBExtract_ms.append($0) }
        }

        lastID = mCurrentFrame.mnId
        Track()

        return mCurrentFrame.GetPose()
    }

    /// Tracking::PreintegrateIMU
    func PreintegrateIMU() {
        guard let prevFrame = mCurrentFrame.mpPrevFrame else {
            Verbose.PrintMess("non prev frame ", .VERBOSITY_NORMAL)
            mCurrentFrame.setIntegrated()
            return
        }

        mvImuFromLastFrame.removeAll()
        mvImuFromLastFrame.reserveCapacity(mlQueueImuData.count)
        if mlQueueImuData.count == 0 {
            Verbose.PrintMess("Not IMU data in mlQueueImuData!!", .VERBOSITY_NORMAL)
            mCurrentFrame.setIntegrated()
            return
        }

        while true {
            mMutexImuQueue.lock() // unique_lock<mutex> lock(mMutexImuQueue), released at the end of each pass
            if !mlQueueImuData.isEmpty {
                let m = mlQueueImuData[0]
                if m.t < prevFrame.mTimeStamp - mImuPer {
                    mlQueueImuData.removeFirst()
                } else if m.t < mCurrentFrame.mTimeStamp - mImuPer {
                    mvImuFromLastFrame.append(m)
                    mlQueueImuData.removeFirst()
                } else {
                    mvImuFromLastFrame.append(m)
                    mMutexImuQueue.unlock()
                    break
                }
            } else {
                mMutexImuQueue.unlock()
                break
            }
            mMutexImuQueue.unlock()
        }

        let n = mvImuFromLastFrame.count - 1
        if n == 0 {
            print("Empty IMU measurements vector!!!")
            return
        }

        let pImuPreintegratedFromLastFrame = IMU.Preintegrated(mLastFrame.mImuBias, mCurrentFrame.mImuCalib)

        // Swift trap fix (T: G1-1): every queued sample older than the previous frame leaves
        // mvImuFromLastFrame empty, n = -1; the C++ `for(int i=0;i<n;i++)` does not run.
        for i in 0..<max(n, 0) {
            var tstep: Float = 0
            var acc = Vector3f(repeating: 0), angVel = Vector3f(repeating: 0)
            let mi = mvImuFromLastFrame[i]
            let mi1 = mvImuFromLastFrame[i + 1]
            if (i == 0) && (i < (n - 1)) {
                let tab = Float(mi1.t - mi.t)
                let tini = Float(mi.t - prevFrame.mTimeStamp)
                // Port guard (file header): tab == 0 (duplicate IMU stamps) gives
                // inf / NaN in the C++; r = 0 takes the plain midpoint there. Acts only where upstream is non-finite.
                let r = tab == 0 ? 0 : tini / tab
                acc = ((mi.a + mi1.a) - ((mi1.a - mi.a) * r)) * 0.5
                angVel = ((mi.w + mi1.w) - ((mi1.w - mi.w) * r)) * 0.5
                tstep = Float(mi1.t - prevFrame.mTimeStamp)
            } else if i < (n - 1) {
                acc = (mi.a + mi1.a) * 0.5
                angVel = (mi.w + mi1.w) * 0.5
                tstep = Float(mi1.t - mi.t)
            } else if (i > 0) && (i == (n - 1)) {
                let tab = Float(mi1.t - mi.t)
                let tend = Float(mi1.t - mCurrentFrame.mTimeStamp)
                // Port guard (file header): tab == 0 (duplicate IMU stamps) gives
                // inf / NaN in the C++; r = 0 takes the plain midpoint there. Acts only where upstream is non-finite.
                let r = tab == 0 ? 0 : tend / tab
                acc = ((mi.a + mi1.a) - ((mi1.a - mi.a) * r)) * 0.5
                angVel = ((mi.w + mi1.w) - ((mi1.w - mi.w) * r)) * 0.5
                tstep = Float(mCurrentFrame.mTimeStamp - mi.t)
            } else if (i == 0) && (i == (n - 1)) {
                acc = mi.a
                angVel = mi.w
                tstep = Float(mCurrentFrame.mTimeStamp - prevFrame.mTimeStamp)
            }

            if mpImuPreintegratedFromLastKF == nil {
                print("mpImuPreintegratedFromLastKF does not exist")
            }
            mpImuPreintegratedFromLastKF!.IntegrateNewMeasurement(acc, angVel, tstep)
            pImuPreintegratedFromLastFrame.IntegrateNewMeasurement(acc, angVel, tstep)
        }

        mCurrentFrame.mpImuPreintegratedFrame = pImuPreintegratedFromLastFrame
        mCurrentFrame.mpImuPreintegrated = mpImuPreintegratedFromLastKF
        mCurrentFrame.mpLastKeyFrame = mpLastKeyFrame

        mCurrentFrame.setIntegrated()
    }

    /// Tracking::PredictStateIMU
    func PredictStateIMU() -> Bool {
        if mCurrentFrame.mpPrevFrame == nil {
            Verbose.PrintMess("No last frame", .VERBOSITY_NORMAL)
            return false
        }

        if mbMapUpdated && mpLastKeyFrame != nil {
            let lastKF = mpLastKeyFrame!
            let twb1 = lastKF.GetImuPosition()
            let Rwb1 = lastKF.GetImuRotation()
            let Vwb1 = lastKF.GetVelocity()

            let Gz = Vector3f(0, 0, -IMU.GRAVITY_VALUE)
            let t12 = mpImuPreintegratedFromLastKF!.dT

            let Rwb2 = IMU.NormalizeRotation(lieMatMul(Rwb1, mpImuPreintegratedFromLastKF!.GetDeltaRotation(lastKF.GetImuBias())))
            let twb2 = ((twb1 + Vwb1 * t12) + Gz * ((0.5 * t12) * t12))
                + lieMatMul(Rwb1, mpImuPreintegratedFromLastKF!.GetDeltaPosition(lastKF.GetImuBias()))
            let Vwb2 = (Vwb1 + Gz * t12) + lieMatMul(Rwb1, mpImuPreintegratedFromLastKF!.GetDeltaVelocity(lastKF.GetImuBias()))
            mCurrentFrame.SetImuPoseVelocity(Rwb2, twb2, Vwb2)

            mCurrentFrame.mImuBias = lastKF.GetImuBias()
            mCurrentFrame.mPredBias = mCurrentFrame.mImuBias
            return true
        } else if !mbMapUpdated {
            let twb1 = mLastFrame.GetImuPosition()
            let Rwb1 = mLastFrame.GetImuRotation()
            let Vwb1 = mLastFrame.GetVelocity()
            let Gz = Vector3f(0, 0, -IMU.GRAVITY_VALUE)
            let pre = mCurrentFrame.mpImuPreintegratedFrame!
            let t12 = pre.dT

            let Rwb2 = IMU.NormalizeRotation(lieMatMul(Rwb1, pre.GetDeltaRotation(mLastFrame.mImuBias)))
            let twb2 = ((twb1 + Vwb1 * t12) + Gz * ((0.5 * t12) * t12))
                + lieMatMul(Rwb1, pre.GetDeltaPosition(mLastFrame.mImuBias))
            let Vwb2 = (Vwb1 + Gz * t12) + lieMatMul(Rwb1, pre.GetDeltaVelocity(mLastFrame.mImuBias))

            mCurrentFrame.SetImuPoseVelocity(Rwb2, twb2, Vwb2)

            mCurrentFrame.mImuBias = mLastFrame.mImuBias
            mCurrentFrame.mPredBias = mCurrentFrame.mImuBias
            return true
        } else {
            print("not IMU prediction!!")
        }

        return false
    }

    /// Tracking::ResetFrameIMU (empty in the C++: "TODO To implement...")
    func ResetFrameIMU() {
        // TODO To implement...
    }

    /// Tracking::UpdateFrameIMU
    func UpdateFrameIMU(_ s: Float, _ b: IMU.Bias, _ pCurrentKeyFrame: KeyFrame) {
        let pMap = pCurrentKeyFrame.GetMap()
        for k in 0..<mlRelativeFramePoses.count {
            if mlbLost[k] {
                continue
            }

            var pKF = mlpReferences[k]

            while pKF != nil && pKF!.isBad() {
                pKF = pKF!.GetParent()
            }

            if pKF != nil && pKF!.GetMap() === pMap {
                mlRelativeFramePoses[k].t *= s
            }
        }

        mLastBias = b

        mpLastKeyFrame = pCurrentKeyFrame

        mLastFrame.SetNewBias(mLastBias)
        // mCurrentFrame is read through currentFrameShared: the mapper and the loop closer call this
        // while the tracking thread may replace the frame (threads mode; identical when sequential)
        currentFrameShared().SetNewBias(mLastBias)

        // while(!mCurrentFrame.imuIsPreintegrated()) usleep(500): in the sequential mode the preintegration
        // of the frame has run before the mapper's pass; with threads the mapper waits for the tracker.
        if OrbSlamOptions.current.threads {
            while !currentFrameShared().imuIsPreintegrated() {
                cppUsleep(500)
            }
        }

        let cur = currentFrameShared()
        if mLastFrame.mpLastKeyFrame == nil {
        } else if mLastFrame.mnId == mLastFrame.mpLastKeyFrame!.mnFrameId {
            mLastFrame.SetImuPoseVelocity(mLastFrame.mpLastKeyFrame!.GetImuRotation(),
                                          mLastFrame.mpLastKeyFrame!.GetImuPosition(),
                                          mLastFrame.mpLastKeyFrame!.GetVelocity())
        } else if mLastFrame.mpImuPreintegrated != nil {
            let Gz = Vector3f(0, 0, -IMU.GRAVITY_VALUE)
            let twb1 = mLastFrame.mpLastKeyFrame!.GetImuPosition()
            let Rwb1 = mLastFrame.mpLastKeyFrame!.GetImuRotation()
            let Vwb1 = mLastFrame.mpLastKeyFrame!.GetVelocity()
            let pre = mLastFrame.mpImuPreintegrated!
            let t12 = pre.dT

            mLastFrame.SetImuPoseVelocity(IMU.NormalizeRotation(lieMatMul(Rwb1, pre.GetUpdatedDeltaRotation())),
                                          ((twb1 + Vwb1 * t12) + Gz * ((0.5 * t12) * t12))
                                            + lieMatMul(Rwb1, pre.GetUpdatedDeltaPosition()),
                                          (Vwb1 + Gz * t12) + lieMatMul(Rwb1, pre.GetUpdatedDeltaVelocity()))
        }

        if cur.mpImuPreintegrated != nil && cur.mpLastKeyFrame != nil {
            let Gz = Vector3f(0, 0, -IMU.GRAVITY_VALUE)

            let twb1 = cur.mpLastKeyFrame!.GetImuPosition()
            let Rwb1 = cur.mpLastKeyFrame!.GetImuRotation()
            let Vwb1 = cur.mpLastKeyFrame!.GetVelocity()
            let pre = cur.mpImuPreintegrated!
            let t12 = pre.dT

            cur.SetImuPoseVelocity(IMU.NormalizeRotation(lieMatMul(Rwb1, pre.GetUpdatedDeltaRotation())),
                                             ((twb1 + Vwb1 * t12) + Gz * ((0.5 * t12) * t12))
                                                + lieMatMul(Rwb1, pre.GetUpdatedDeltaPosition()),
                                             (Vwb1 + Gz * t12) + lieMatMul(Rwb1, pre.GetUpdatedDeltaVelocity()))
        }

        mnFirstImuFrameId = cur.mnId
    }

    func GetLastKeyFrame() -> KeyFrame? { mpLastKeyFrame }

    /// Tracking::CreateMapInAtlas
    func CreateMapInAtlas() {
        mnLastInitFrameId = mCurrentFrame.mnId
        mpAtlas.CreateNewMap()
        if mSensor == System.eSensor.IMU_STEREO.rawValue || mSensor == System.eSensor.IMU_MONOCULAR.rawValue
            || mSensor == System.eSensor.IMU_RGBD.rawValue {
            mpAtlas.SetInertialSensor()
        }
        mbSetInit = false

        mnInitialFrameId = mCurrentFrame.mnId + 1
        mState = .NO_IMAGES_YET

        // Restart the variable with information about the last KF
        mbVelocity = false
        // mnLastRelocFrameId = mnLastInitFrameId; // The last relocation KF_id is the current id, because it is the new starting point for new map
        Verbose.PrintMess("First frame id in map: " + String(mnLastInitFrameId + 1), .VERBOSITY_NORMAL)
        mbVO = false // Init value for know if there are enough MapPoints in the last KF
        if mbMonoSensor {
            mbReadyToInitializate = false
        }

        if mbImuSensor && mpImuPreintegratedFromLastKF != nil {
            mpImuPreintegratedFromLastKF = IMU.Preintegrated(IMU.Bias(), mpImuCalib!)
        }

        if mpLastKeyFrame != nil {
            mpLastKeyFrame = nil
        }

        if mpReferenceKF != nil {
            mpReferenceKF = nil
        }

        assignLastFrame(Frame())
        setCurrentFrame(Frame())
        mvIniMatches.removeAll()

        mbCreatedMap = true
    }

    func NewDataset() { mnNumDataset += 1 }
    func GetNumberDataset() -> Int { mnNumDataset }
    func GetMatchesInliers() -> Int { mnMatchesInliers }
    func GetImageScale() -> Float { mImageScale }

    /// Tracking::SaveSubTrajectory(strNameFile_frames, strNameFile_kf, strFolder): the keyframe line is
    /// commented out in the C++ (E12; nothing in ORB-SLAM3 calls it).
    func SaveSubTrajectory(_ strNameFile_frames: String, _ strNameFile_kf: String, _ strFolder: String = "") {
        mpSystem?.SaveTrajectoryEuRoC(strFolder + strNameFile_frames)
        //mpSystem->SaveKeyFrameTrajectoryEuRoC(strFolder + strNameFile_kf);
    }

    /// Tracking::SaveSubTrajectory(strNameFile_frames, strNameFile_kf, pMap) (E12)
    func SaveSubTrajectory(_ strNameFile_frames: String, _ strNameFile_kf: String, _ pMap: Map) {
        mpSystem?.SaveTrajectoryEuRoC(strNameFile_frames, pMap)
        if !strNameFile_kf.isEmpty {
            mpSystem?.SaveKeyFrameTrajectoryEuRoC(strNameFile_kf, pMap)
        }
    }

    /// Tracking::RequestStop (REGISTER_LOOP in the C++)
    func RequestStop() {
        mMutexStop.lock()
        defer { mMutexStop.unlock() }
        mbStopRequested = true
    }
    func isStopped() -> Bool {
        mMutexStop.lock()
        defer { mMutexStop.unlock() }
        return mbStopped
    }
    /// Tracking::Release (REGISTER_LOOP in the C++)
    func Release() {
        mMutexStop.lock()
        defer { mMutexStop.unlock() }
        mbStopped = false
        mbStopRequested = false
    }
    func stopRequested() -> Bool {
        mMutexStop.lock()
        defer { mMutexStop.unlock() }
        return mbStopRequested
    }
    /// Tracking::Stop (REGISTER_LOOP in the C++)
    func Stop() -> Bool {
        mMutexStop.lock()
        defer { mMutexStop.unlock() }
        if mbStopRequested && !mbNotStop {
            mbStopped = true
            print("Tracking STOP")
            return true
        }

        return false
    }

    /// Reset(bLocMap): resets the whole atlas (sequentially: the mapper and loop closer reset at once).
    func Reset(_ bLocMap: Bool = false) {
        Verbose.PrintMess("System Reseting", .VERBOSITY_NORMAL)

        // Reset Local Mapping
        if !bLocMap {
            Verbose.PrintMess("Reseting Local Mapper...", .VERBOSITY_NORMAL)
            mpLocalMapper!.RequestReset()
            Verbose.PrintMess("done", .VERBOSITY_NORMAL)
        }

        // Reset Loop Closing
        Verbose.PrintMess("Reseting Loop Closing...", .VERBOSITY_NORMAL)
        mpLoopClosing!.RequestReset()
        Verbose.PrintMess("done", .VERBOSITY_NORMAL)

        // Clear BoW Database
        Verbose.PrintMess("Reseting Database...", .VERBOSITY_NORMAL)
        mpKeyFrameDB.clear()
        Verbose.PrintMess("done", .VERBOSITY_NORMAL)

        // Clear Map (this erase MapPoints and KeyFrames)
        mpAtlas.clearAtlas()
        mpAtlas.CreateNewMap()
        if mSensor == System.eSensor.IMU_STEREO.rawValue || mSensor == System.eSensor.IMU_MONOCULAR.rawValue
            || mSensor == System.eSensor.IMU_RGBD.rawValue {
            mpAtlas.SetInertialSensor()
        }
        mnInitialFrameId = 0

        KeyFrame.nNextId = 0
        Frame.nNextId = 0
        mState = .NO_IMAGES_YET

        mbReadyToInitializate = false
        mbSetInit = false

        mlRelativeFramePoses.removeAll()
        mlpReferences.removeAll()
        mlFrameTimes.removeAll()
        mlbLost.removeAll()
        setCurrentFrame(Frame())
        mnLastRelocFrameId = 0
        assignLastFrame(Frame())
        mpReferenceKF = nil
        mpLastKeyFrame = nil
        mvIniMatches.removeAll()

        Verbose.PrintMess("   End reseting! ", .VERBOSITY_NORMAL)
    }

    /// ResetActiveMap(bLocMap)
    func ResetActiveMap(_ bLocMap: Bool = false) {
        Verbose.PrintMess("Active map Reseting", .VERBOSITY_NORMAL)

        let pMap = mpAtlas.GetCurrentMap()

        if !bLocMap {
            Verbose.PrintMess("Reseting Local Mapper...", .VERBOSITY_VERY_VERBOSE)
            mpLocalMapper!.RequestResetActiveMap(pMap)
            Verbose.PrintMess("done", .VERBOSITY_VERY_VERBOSE)
        }

        // Reset Loop Closing
        Verbose.PrintMess("Reseting Loop Closing...", .VERBOSITY_NORMAL)
        mpLoopClosing!.RequestResetActiveMap(pMap)
        Verbose.PrintMess("done", .VERBOSITY_NORMAL)

        // Clear BoW Database
        Verbose.PrintMess("Reseting Database", .VERBOSITY_NORMAL)
        mpKeyFrameDB.clearMap(pMap) // Only clear the active map references
        Verbose.PrintMess("done", .VERBOSITY_NORMAL)

        // Clear Map (this erase MapPoints and KeyFrames)
        mpAtlas.clearMap()

        // KeyFrame::nNextId = mpAtlas->GetLastInitKFid();
        // Frame::nNextId = mnLastInitFrameId;
        mnLastInitFrameId = Frame.nNextId
        // mnLastRelocFrameId = mnLastInitFrameId;
        mState = .NO_IMAGES_YET // NOT_INITIALIZED;

        mbReadyToInitializate = false

        var lbLost: [Bool] = []
        var index = mnFirstFrameId // unsigned int in the C++
        print("mnFirstFrameId = \(mnFirstFrameId)")
        for pMapi in mpAtlas.GetAllMaps() {
            if pMapi.GetAllKeyFrames().count > 0 {
                if index > pMapi.GetLowerKFID() {
                    index = pMapi.GetLowerKFID()
                }
            }
        }

        var num_lost = 0
        print("mnInitialFrameId = \(mnInitialFrameId)")

        for lost in mlbLost {
            if index < mnInitialFrameId {
                lbLost.append(lost)
            } else {
                lbLost.append(true)
                num_lost += 1
            }

            index += 1
        }
        print("\(num_lost) Frames set to lost")

        mlbLost = lbLost

        mnInitialFrameId = mCurrentFrame.mnId
        mnLastRelocFrameId = mCurrentFrame.mnId

        setCurrentFrame(Frame())
        assignLastFrame(Frame())
        mpReferenceKF = nil
        mpLastKeyFrame = nil
        mvIniMatches.removeAll()

        mbVelocity = false

        Verbose.PrintMess("   End reseting! ", .VERBOSITY_NORMAL)
    }
    func GetLocalMapMPS() -> [MapPoint] { mvpLocalMapPoints }

    // MARK: Track

    /// Tracking::Track
    func Track() {
        // C++: mpLocalMapper->mbBadImu. Sequential: Tracking reads the latch and clears it (PORTING.md);
        // threads: the flag itself, which the mapper's ResetIfRequested clears (E9).
        let bBadImu: Bool
        if OrbSlamOptions.current.threads {
            bBadImu = mpLocalMapper!.mbBadImu
        } else {
            bBadImu = mpLocalMapper!.mbBadImuForTracking
            if bBadImu { mpLocalMapper!.mbBadImuForTracking = false }
        }
        if bBadImu {
            print("TRACK: Reset map because local mapper set the bad imu flag ")
            mpSystem?.ResetActiveMap()
            return
        }

        let pCurrentMap = mpAtlas.GetCurrentMap()

        if mState != .NO_IMAGES_YET {
            if mLastFrame.mTimeStamp > mCurrentFrame.mTimeStamp {
                fputs("ERROR: Frame with a timestamp older than previous frame detected!\n", stderr)
                mMutexImuQueue.lock()
                mlQueueImuData.removeAll()
                mMutexImuQueue.unlock()
                CreateMapInAtlas()
                return
            } else if mCurrentFrame.mTimeStamp > mLastFrame.mTimeStamp + 1.0 {
                if mpAtlas.isInertial() {
                    if mpAtlas.isImuInitialized() {
                        print("Timestamp jump detected. State set to LOST. Reseting IMU integration...")
                        if !pCurrentMap.GetIniertialBA2() {
                            mpSystem?.ResetActiveMap()
                        } else {
                            CreateMapInAtlas()
                        }
                    } else {
                        print("Timestamp jump detected, before IMU initialization. Reseting...")
                        mpSystem?.ResetActiveMap()
                    }
                    return
                }
            }
        }

        if mbImuSensor && mpLastKeyFrame != nil {
            mCurrentFrame.SetNewBias(mpLastKeyFrame!.GetImuBias())
        }

        if mState == .NO_IMAGES_YET {
            mState = .NOT_INITIALIZED
        }

        mLastProcessedState = mState

        if mbImuSensor && !mbCreatedMap {
            let time_StartPreIMU = OrbSlamOptions.current.registerTimes ? cppSteadyNow() : 0
            PreintegrateIMU()
            if OrbSlamOptions.current.registerTimes {
                cppTimingAppend(cppDurationMs(time_StartPreIMU, cppSteadyNow())) { vdIMUInteg_ms.append($0) }
            }
        }
        mbCreatedMap = false

        // Get Map Mutex -> Map cannot be changed (a CppMutex: no lock in the sequential mode)
        pCurrentMap.mMutexMapUpdate.lock()
        defer { pCurrentMap.mMutexMapUpdate.unlock() }

        mbMapUpdated = false

        let nCurMapChangeIndex = pCurrentMap.GetMapChangeIndex()
        let nMapChangeIndex = pCurrentMap.GetLastMapChange()
        if nCurMapChangeIndex > nMapChangeIndex {
            pCurrentMap.SetLastMapChange(nCurMapChangeIndex)
            mbMapUpdated = true
        }

        if mState == .NOT_INITIALIZED {
            if mSensor == System.eSensor.STEREO.rawValue || mSensor == System.eSensor.RGBD.rawValue
                || mSensor == System.eSensor.IMU_STEREO.rawValue || mSensor == System.eSensor.IMU_RGBD.rawValue {
                StereoInitialization()
            } else {
                MonocularInitialization()
            }

            if mState != .OK { // If rightly initialized, mState=OK
                assignLastFrame(mCurrentFrame.copy())
                return
            }

            if mpAtlas.GetAllMaps().count == 1 {
                mnFirstFrameId = mCurrentFrame.mnId
            }
        } else {
            // System is initialized. Track Frame.
            var bOK = false

            let time_StartPosePred = OrbSlamOptions.current.registerTimes ? cppSteadyNow() : 0

            // Initial camera pose estimation using motion model or relocalization (if tracking is lost)
            if !mbOnlyTracking {
                // State OK
                // Local Mapping is activated. This is the normal behaviour, unless
                // you explicitly activate the "only tracking" mode.
                if mState == .OK {
                    // Local Mapping might have changed some MapPoints tracked in last frame
                    CheckReplacedInLastFrame()

                    if (!mbVelocity && !pCurrentMap.isImuInitialized()) || mCurrentFrame.mnId < mnLastRelocFrameId + 2 {
                        Verbose.PrintMess("TRACK: Track with respect to the reference KF ", .VERBOSITY_DEBUG)
                        bOK = TrackReferenceKeyFrame()
                    } else {
                        Verbose.PrintMess("TRACK: Track with motion model", .VERBOSITY_DEBUG)
                        bOK = TrackWithMotionModel()
                        if !bOK {
                            bOK = TrackReferenceKeyFrame()
                        }
                    }

                    if !bOK {
                        if mCurrentFrame.mnId <= (mnLastRelocFrameId + mnFramesToResetIMU) && mbImuSensor {
                            mState = .LOST
                        } else if pCurrentMap.KeyFramesInMap() > 10 {
                            mState = .RECENTLY_LOST
                            mTimeStampLost = mCurrentFrame.mTimeStamp
                        } else {
                            mState = .LOST
                        }
                    }
                } else {
                    if mState == .RECENTLY_LOST {
                        Verbose.PrintMess("Lost for a short time", .VERBOSITY_NORMAL)

                        bOK = true
                        if mbImuSensor {
                            if pCurrentMap.isImuInitialized() {
                                _ = PredictStateIMU()
                            } else {
                                bOK = false
                            }

                            if mCurrentFrame.mTimeStamp - mTimeStampLost > time_recently_lost {
                                mState = .LOST
                                Verbose.PrintMess("Track Lost...", .VERBOSITY_NORMAL)
                                bOK = false
                            }
                        } else {
                            // Relocalization
                            bOK = Relocalization()
                            if mCurrentFrame.mTimeStamp - mTimeStampLost > Double(3.0 as Float) && !bOK {
                                mState = .LOST
                                Verbose.PrintMess("Track Lost...", .VERBOSITY_NORMAL)
                                bOK = false
                            }
                        }
                    } else if mState == .LOST {
                        Verbose.PrintMess("A new map is started...", .VERBOSITY_NORMAL)

                        if pCurrentMap.KeyFramesInMap() < 10 {
                            mpSystem?.ResetActiveMap()
                            Verbose.PrintMess("Reseting current map...", .VERBOSITY_NORMAL)
                        } else {
                            CreateMapInAtlas()
                        }

                        if mpLastKeyFrame != nil {
                            mpLastKeyFrame = nil
                        }

                        Verbose.PrintMess("done", .VERBOSITY_NORMAL)

                        return
                    }
                }
            } else {
                // Localization Mode: Local Mapping is deactivated (TODO Not available in inertial mode)
                if mState == .LOST {
                    if mbImuSensor {
                        Verbose.PrintMess("IMU. State LOST", .VERBOSITY_NORMAL)
                    }
                    bOK = Relocalization()
                } else {
                    if !mbVO {
                        // In last frame we tracked enough MapPoints in the map
                        if mbVelocity {
                            bOK = TrackWithMotionModel()
                        } else {
                            bOK = TrackReferenceKeyFrame()
                        }
                    } else {
                        // In last frame we tracked mainly "visual odometry" points.

                        // We compute two camera poses, one from motion model and one doing relocalization.
                        // If relocalization is sucessfull we choose that solution, otherwise we retain
                        // the "visual odometry" solution.

                        var bOKMM = false
                        var bOKReloc = false
                        var vpMPsMM: [MapPoint?] = []
                        var vbOutMM: [Bool] = []
                        var TcwMM = Sophus.SE3f()
                        if mbVelocity {
                            bOKMM = TrackWithMotionModel()
                            vpMPsMM = mCurrentFrame.mvpMapPoints
                            vbOutMM = mCurrentFrame.mvbOutlier
                            TcwMM = mCurrentFrame.GetPose()
                        }
                        bOKReloc = Relocalization()

                        if bOKMM && !bOKReloc {
                            mCurrentFrame.SetPose(TcwMM)
                            mCurrentFrame.mvpMapPoints = vpMPsMM
                            mCurrentFrame.mvbOutlier = vbOutMM

                            if mbVO {
                                for i in 0..<mCurrentFrame.N {
                                    if mCurrentFrame.mvpMapPoints[i] != nil && !mCurrentFrame.mvbOutlier[i] {
                                        mCurrentFrame.mvpMapPoints[i]!.IncreaseFound()
                                    }
                                }
                            }
                        } else if bOKReloc {
                            mbVO = false
                        }

                        bOK = bOKReloc || bOKMM
                    }
                }
            }

            if mCurrentFrame.mpReferenceKF == nil {
                mCurrentFrame.mpReferenceKF = mpReferenceKF
            }

            if OrbSlamOptions.current.registerTimes {
                cppTimingAppend(cppDurationMs(time_StartPosePred, cppSteadyNow())) { vdPosePred_ms.append($0) }
            }

            let time_StartLMTrack = OrbSlamOptions.current.registerTimes ? cppSteadyNow() : 0
            // If we have an initial estimation of the camera pose and matching. Track the local map.
            if !mbOnlyTracking {
                if bOK {
                    bOK = TrackLocalMap()
                }
                if !bOK {
                    print("Fail to track local map!")
                }
            } else {
                // mbVO true means that there are few matches to MapPoints in the map. We cannot retrieve
                // a local map and therefore we do not perform TrackLocalMap(). Once the system relocalizes
                // the camera we will use the local map again.
                if bOK && !mbVO {
                    bOK = TrackLocalMap()
                }
            }

            if bOK {
                mState = .OK
            } else if mState == .OK {
                if mbImuSensor {
                    Verbose.PrintMess("Track lost for less than one second...", .VERBOSITY_NORMAL)
                    if !pCurrentMap.isImuInitialized() || !pCurrentMap.GetIniertialBA2() {
                        print("IMU is not or recently initialized. Reseting active map...")
                        mpSystem?.ResetActiveMap()
                    }

                    mState = .RECENTLY_LOST
                } else {
                    mState = .RECENTLY_LOST // visual to lost
                }

                // if(mCurrentFrame.mnId>mnLastRelocFrameId+mMaxFrames)
                mTimeStampLost = mCurrentFrame.mTimeStamp
            }

            // Save frame if recent relocalization, since they are used for IMU reset (as we are making copy,
            // it shluld be once mCurrFrame is completely modified)
            if (mCurrentFrame.mnId < (mnLastRelocFrameId + mnFramesToResetIMU)) && (mCurrentFrame.mnId > mnFramesToResetIMU)
                && mbImuSensor && pCurrentMap.isImuInitialized() {
                // TODO check this situation
                Verbose.PrintMess("Saving pointer to frame. imu needs reset...", .VERBOSITY_NORMAL)
                // The C++ copies the frames into leaked objects that are never used: nothing to do.
            }

            if pCurrentMap.isImuInitialized() {
                if bOK {
                    if mCurrentFrame.mnId == (mnLastRelocFrameId + mnFramesToResetIMU) {
                        print("RESETING FRAME!!!")
                        ResetFrameIMU()
                    } else if mCurrentFrame.mnId > (mnLastRelocFrameId + 30) {
                        mLastBias = mCurrentFrame.mImuBias
                    }
                }
            }

            if OrbSlamOptions.current.registerTimes {
                cppTimingAppend(cppDurationMs(time_StartLMTrack, cppSteadyNow())) { vdLMTrack_ms.append($0) }
            }

            // Update drawer (E13a: nil unless System created the drawers; they only copy data)
            if let fd = mpFrameDrawer {
                fd.Update(self)
            }
            if let md = mpMapDrawer, mCurrentFrame.isSet() {
                md.SetCurrentCameraPose(mCurrentFrame.GetPose())
            }

            if bOK || mState == .RECENTLY_LOST {
                // Update motion model
                if mLastFrame.isSet() && mCurrentFrame.isSet() {
                    let LastTwc = mLastFrame.GetPose().inverse()
                    mVelocity = mCurrentFrame.GetPose() * LastTwc
                    mbVelocity = true
                } else {
                    mbVelocity = false
                }

                if mbImuSensor {
                    mpMapDrawer?.SetCurrentCameraPose(mCurrentFrame.GetPose())
                }

                // Clean VO matches
                for i in 0..<mCurrentFrame.N {
                    if let pMP = mCurrentFrame.mvpMapPoints[i] {
                        if pMP.Observations() < 1 {
                            mCurrentFrame.mvbOutlier[i] = false
                            mCurrentFrame.mvpMapPoints[i] = nil
                        }
                    }
                }

                // Delete temporal MapPoints
                mlpTemporalPoints.removeAll()

                let time_StartNewKF = OrbSlamOptions.current.registerTimes ? cppSteadyNow() : 0
                let bNeedKF = NeedNewKeyFrame()

                // Check if we need to insert a new keyframe
                // if(bNeedKF && bOK)
                if bNeedKF && (bOK || (mInsertKFsLost && mState == .RECENTLY_LOST && mbImuSensor)) {
                    CreateNewKeyFrame()
                }

                if OrbSlamOptions.current.registerTimes {
                    cppTimingAppend(cppDurationMs(time_StartNewKF, cppSteadyNow())) { vdNewKF_ms.append($0) }
                }

                // We allow points with high innovation (considererd outliers by the Huber Function)
                // pass to the new keyframe, so that bundle adjustment will finally decide
                // if they are outliers or not. We don't want next frame to estimate its position
                // with those points so we discard them in the frame. Only has effect if lastframe is tracked
                for i in 0..<mCurrentFrame.N {
                    if mCurrentFrame.mvpMapPoints[i] != nil && mCurrentFrame.mvbOutlier[i] {
                        mCurrentFrame.mvpMapPoints[i] = nil
                    }
                }
            }

            // Reset if the camera get lost soon after initialization
            if mState == .LOST {
                if pCurrentMap.KeyFramesInMap() <= 10 {
                    mpSystem?.ResetActiveMap()
                    return
                }
                if mbImuSensor {
                    if !pCurrentMap.isImuInitialized() {
                        Verbose.PrintMess("Track lost before IMU initialisation, reseting...", .VERBOSITY_QUIET)
                        mpSystem?.ResetActiveMap()
                        return
                    }
                }

                CreateMapInAtlas()

                return
            }

            if mCurrentFrame.mpReferenceKF == nil {
                mCurrentFrame.mpReferenceKF = mpReferenceKF
            }

            assignLastFrame(mCurrentFrame.copy())
        }

        if mState == .OK || mState == .RECENTLY_LOST {
            // Store frame pose information to retrieve the complete camera trajectory afterwards.
            if mCurrentFrame.isSet() {
                let Tcr_ = mCurrentFrame.GetPose() * mCurrentFrame.mpReferenceKF!.GetPoseInverse()
                mlRelativeFramePoses.append(Tcr_)
                mlpReferences.append(mCurrentFrame.mpReferenceKF)
                mlFrameTimes.append(mCurrentFrame.mTimeStamp)
                mlbLost.append(mState == .LOST)
            } else {
                // This can happen if tracking is lost
                mlRelativeFramePoses.append(mlRelativeFramePoses.last!)
                mlpReferences.append(mlpReferences.last!)
                mlFrameTimes.append(mlFrameTimes.last!)
                mlbLost.append(mState == .LOST)
            }
        }

        // #ifdef REGISTER_LOOP: if (Stop()) { while(isStopped()) usleep(3000); } is not compiled in.
    }

    /// Tracking::MonocularInitialization
    func MonocularInitialization() {
        if !mbReadyToInitializate {
            // Set Reference Frame
            if mCurrentFrame.mvKeys.count > 100 {
                mInitialFrame = mCurrentFrame.copy()
                assignLastFrame(mCurrentFrame.copy())
                mvbPrevMatched = [Point2f](repeating: Point2f(0, 0), count: mCurrentFrame.mvKeysUn.count)
                for i in 0..<mCurrentFrame.mvKeysUn.count {
                    mvbPrevMatched[i] = Point2f(mCurrentFrame.mvKeysUn[i].x, mCurrentFrame.mvKeysUn[i].y)
                }

                for i in 0..<mvIniMatches.count {
                    mvIniMatches[i] = -1
                }

                if mSensor == System.eSensor.IMU_MONOCULAR.rawValue {
                    mpImuPreintegratedFromLastKF = IMU.Preintegrated(IMU.Bias(), mpImuCalib!)
                    mCurrentFrame.mpImuPreintegrated = mpImuPreintegratedFromLastKF
                }

                mbReadyToInitializate = true

                return
            }
        } else {
            if mCurrentFrame.mvKeys.count <= 100
                || (mSensor == System.eSensor.IMU_MONOCULAR.rawValue && mLastFrame.mTimeStamp - mInitialFrame.mTimeStamp > 1.0) {
                mbReadyToInitializate = false

                return
            }

            // Find correspondences
            let matcher = ORBmatcher(0.9, true)
            var nmatches = matcher.SearchForInitialization(mInitialFrame, mCurrentFrame, &mvbPrevMatched, &mvIniMatches, 100)

            // Check if there are enough correspondences
            if nmatches < 100 {
                mbReadyToInitializate = false
                return
            }

            var Tcw = Sophus.SE3f()
            var vbTriangulated: [Bool] = [] // Triangulated Correspondences (mvIniMatches)

            if mpCamera!.ReconstructWithTwoViews(mInitialFrame.mvKeysUn, mCurrentFrame.mvKeysUn, mvIniMatches,
                                                &Tcw, &mvIniP3D, &vbTriangulated) {
                for i in 0..<mvIniMatches.count {
                    if mvIniMatches[i] >= 0 && !vbTriangulated[i] {
                        mvIniMatches[i] = -1
                        nmatches -= 1
                    }
                }

                // Set Frame Poses
                mInitialFrame.SetPose(Sophus.SE3f())
                mCurrentFrame.SetPose(Tcw)

                CreateInitialMapMonocular()
            }
        }
    }

    /// Tracking::CreateInitialMapMonocular
    func CreateInitialMapMonocular() {
        // Create KeyFrames
        let pKFini = KeyFrame(mInitialFrame, mpAtlas.GetCurrentMap(), mpKeyFrameDB)
        let pKFcur = KeyFrame(mCurrentFrame, mpAtlas.GetCurrentMap(), mpKeyFrameDB)

        if mSensor == System.eSensor.IMU_MONOCULAR.rawValue {
            pKFini.mpImuPreintegrated = nil
        }

        pKFini.ComputeBoW()
        pKFcur.ComputeBoW()

        // Insert KFs in the map
        mpAtlas.AddKeyFrame(pKFini)
        mpAtlas.AddKeyFrame(pKFcur)

        for i in 0..<mvIniMatches.count {
            if mvIniMatches[i] < 0 {
                continue
            }

            // Create MapPoint. mvIniP3D may be stale or empty after a homography initialisation (file
            // header); an index past its end traps where the C++ reads out of bounds.
            let worldPos = Vector3f(mvIniP3D[i].x, mvIniP3D[i].y, mvIniP3D[i].z)
            let pMP = MapPoint(worldPos, pKFcur, mpAtlas.GetCurrentMap())

            pKFini.AddMapPoint(pMP, i)
            pKFcur.AddMapPoint(pMP, mvIniMatches[i])

            pMP.AddObservation(pKFini, i)
            pMP.AddObservation(pKFcur, mvIniMatches[i])

            pMP.ComputeDistinctiveDescriptors()
            pMP.UpdateNormalAndDepth()

            // Fill Current Frame structure
            mCurrentFrame.mvpMapPoints[mvIniMatches[i]] = pMP
            mCurrentFrame.mvbOutlier[mvIniMatches[i]] = false

            // Add to Map
            mpAtlas.AddMapPoint(pMP)
        }

        // Update Connections
        pKFini.UpdateConnections()
        pKFcur.UpdateConnections()

        // Bundle Adjustment
        Verbose.PrintMess("New Map created with " + String(mpAtlas.MapPointsInMap()) + " points", .VERBOSITY_QUIET)
        Optimizer.GlobalBundleAdjustemnt(mpAtlas.GetCurrentMap(), 20)

        let medianDepth = pKFini.ComputeSceneMedianDepth(2)
        let invMedianDepth: Float
        if mSensor == System.eSensor.IMU_MONOCULAR.rawValue {
            invMedianDepth = 4.0 / medianDepth // 4.0f
        } else {
            invMedianDepth = 1.0 / medianDepth
        }

        if medianDepth < 0 || pKFcur.TrackedMapPoints(1) < 50 { // TODO Check, originally 100 tracks
            Verbose.PrintMess("Wrong initialization, reseting...", .VERBOSITY_QUIET)
            mpSystem?.ResetActiveMap()
            return
        }

        // Scale initial baseline
        var Tc2w = pKFcur.GetPose()
        Tc2w.t *= invMedianDepth
        pKFcur.SetPose(Tc2w)

        // Scale points
        let vpAllMapPoints = pKFini.GetMapPointMatches()
        for iMP in 0..<vpAllMapPoints.count {
            if let pMP = vpAllMapPoints[iMP] {
                pMP.SetWorldPos(pMP.GetWorldPos() * invMedianDepth)
                pMP.UpdateNormalAndDepth()
            }
        }

        if mSensor == System.eSensor.IMU_MONOCULAR.rawValue {
            KeyFrame.mMutexInertialLinks.sync { // threads mode only (KeyFrame.swift)
                pKFcur.mPrevKF = pKFini
                pKFini.mNextKF = pKFcur
            }
            pKFcur.mpImuPreintegrated = mpImuPreintegratedFromLastKF

            mpImuPreintegratedFromLastKF = IMU.Preintegrated(pKFcur.mpImuPreintegrated!.GetUpdatedBias(), pKFcur.mImuCalib)
        }

        mpLocalMapper!.InsertKeyFrame(pKFini)
        mpLocalMapper!.InsertKeyFrame(pKFcur)
        mpLocalMapper!.mFirstTs = pKFcur.mTimeStamp

        mCurrentFrame.SetPose(pKFcur.GetPose())
        mnLastKeyFrameId = mCurrentFrame.mnId
        mpLastKeyFrame = pKFcur
        // mnLastRelocFrameId = mInitialFrame.mnId;

        mvpLocalKeyFrames.append(pKFcur)
        mvpLocalKeyFrames.append(pKFini)
        mvpLocalMapPoints = mpAtlas.GetAllMapPoints()
        mpReferenceKF = pKFcur
        mCurrentFrame.mpReferenceKF = pKFcur

        // Compute here initial velocity (deltaT / phi / aux of the C++ are never used)
        mbVelocity = false

        assignLastFrame(mCurrentFrame.copy())

        mpAtlas.SetReferenceMapPoints(mvpLocalMapPoints.map { Optional($0) })

        mpMapDrawer?.SetCurrentCameraPose(pKFcur.GetPose())

        mpAtlas.GetCurrentMap().mvpKeyFrameOrigins.append(pKFini)

        mState = .OK

        initID = pKFcur.mnId
    }

    /// Tracking::CheckReplacedInLastFrame
    func CheckReplacedInLastFrame() {
        for i in 0..<mLastFrame.N {
            if let pMP = mLastFrame.mvpMapPoints[i] {
                if let pRep = pMP.GetReplaced() {
                    mLastFrame.mvpMapPoints[i] = pRep
                }
            }
        }
    }

    /// Tracking::TrackReferenceKeyFrame
    func TrackReferenceKeyFrame() -> Bool {
        // Compute Bag of Words vector
        mCurrentFrame.ComputeBoW()

        // We perform first an ORB matching with the reference keyframe
        // If enough matches are found we setup a PnP solver
        let matcher = ORBmatcher(0.7, true)
        var vpMapPointMatches: [MapPoint?] = []

        if mpReferenceKF == nil {
            return false
        }

        var nmatches = matcher.SearchByBoW(mpReferenceKF!, mCurrentFrame, &vpMapPointMatches)

        if nmatches < 15 {
            print("TRACK_REF_KF: Less than 15 matches!!")
            return false
        }

        mCurrentFrame.mvpMapPoints = vpMapPointMatches
        mCurrentFrame.SetPose(mLastFrame.GetPose())

        _ = Optimizer.PoseOptimization(mCurrentFrame)

        // Discard outliers
        var nmatchesMap = 0
        for i in 0..<mCurrentFrame.N {
            if let pMP = mCurrentFrame.mvpMapPoints[i] {
                if mCurrentFrame.mvbOutlier[i] {
                    mCurrentFrame.mvpMapPoints[i] = nil
                    mCurrentFrame.mvbOutlier[i] = false
                    if i < mCurrentFrame.Nleft {
                        pMP.mbTrackInView = false
                    } else {
                        pMP.mbTrackInViewR = false
                    }
                    pMP.mbTrackInView = false
                    pMP.mnLastFrameSeen = mCurrentFrame.mnId
                    nmatches -= 1
                } else if pMP.Observations() > 0 {
                    nmatchesMap += 1
                }
            }
        }

        if mbImuSensor {
            return true
        } else {
            return nmatchesMap >= 10
        }
    }

    /// Tracking::UpdateLastFrame
    func UpdateLastFrame() {
        // Update pose according to reference keyframe
        let pRef = mLastFrame.mpReferenceKF!
        let Tlr = mlRelativeFramePoses.last!
        mLastFrame.SetPose(Tlr * pRef.GetPose())

        if mnLastKeyFrameId == mLastFrame.mnId || mbMonoSensor || !mbOnlyTracking {
            return
        }

        // Create "visual odometry" MapPoints
        // We sort points according to their measured depth by the stereo/RGB-D sensor
        var vDepthIdx: [(Float, Int)] = []
        let Nfeat = mLastFrame.Nleft == -1 ? mLastFrame.N : mLastFrame.Nleft
        vDepthIdx.reserveCapacity(Nfeat)
        for i in 0..<Nfeat {
            let z = mLastFrame.mvDepth[i]
            if z > 0 {
                vDepthIdx.append((z, i))
            }
        }

        if vDepthIdx.isEmpty {
            return
        }

        // std::sort of pair<float,int>: lexicographic (the index makes the order total)
        vDepthIdx.sort { $0.0 != $1.0 ? $0.0 < $1.0 : $0.1 < $1.1 }

        // We insert all close points (depth<mThDepth)
        // If less than 100 close points, we insert the 100 closest ones.
        var nPoints = 0
        for j in 0..<vDepthIdx.count {
            let i = vDepthIdx[j].1

            var bCreateNew = false

            let pMP = mLastFrame.mvpMapPoints[i]

            if pMP == nil {
                bCreateNew = true
            } else if pMP!.Observations() < 1 {
                bCreateNew = true
            }

            if bCreateNew {
                var x3D = Vector3f(repeating: 0)

                if mLastFrame.Nleft == -1 {
                    _ = mLastFrame.UnprojectStereo(i, &x3D)
                } else {
                    x3D = mLastFrame.UnprojectStereoFishEye(i)
                }

                let pNewMP = MapPoint(x3D, mpAtlas.GetCurrentMap(), mLastFrame, i)
                mLastFrame.mvpMapPoints[i] = pNewMP

                mlpTemporalPoints.append(pNewMP)
                nPoints += 1
            } else {
                nPoints += 1
            }

            if vDepthIdx[j].0 > mThDepth && nPoints > 100 {
                break
            }
        }
    }

    /// Tracking::TrackWithMotionModel
    func TrackWithMotionModel() -> Bool {
        let matcher = ORBmatcher(0.9, true)

        // Update last frame pose according to its reference keyframe
        // Create "visual odometry" points if in Localization Mode
        UpdateLastFrame()

        if mpAtlas.isImuInitialized() && (mCurrentFrame.mnId > mnLastRelocFrameId + mnFramesToResetIMU) {
            // Predict state with IMU if it is initialized and it doesnt need reset
            _ = PredictStateIMU()
            return true
        } else {
            mCurrentFrame.SetPose(mVelocity * mLastFrame.GetPose())
        }

        for i in 0..<mCurrentFrame.mvpMapPoints.count {
            mCurrentFrame.mvpMapPoints[i] = nil
        }

        // Project points seen in previous frame
        let th: Int
        if mSensor == System.eSensor.STEREO.rawValue {
            th = 7
        } else {
            th = 15
        }

        var nmatches = matcher.SearchByProjection(mCurrentFrame, mLastFrame, Float(th), mbMonoSensor)

        // If few matches, uses a wider window search
        if nmatches < 20 {
            Verbose.PrintMess("Not enough matches, wider window search!!", .VERBOSITY_NORMAL)
            for i in 0..<mCurrentFrame.mvpMapPoints.count {
                mCurrentFrame.mvpMapPoints[i] = nil
            }

            nmatches = matcher.SearchByProjection(mCurrentFrame, mLastFrame, Float(2 * th), mbMonoSensor)
            Verbose.PrintMess("Matches with wider search: " + String(nmatches), .VERBOSITY_NORMAL)
        }

        if nmatches < 20 {
            Verbose.PrintMess("Not enough matches!!", .VERBOSITY_NORMAL)
            if mbImuSensor {
                return true
            } else {
                return false
            }
        }

        // Optimize frame pose with all matches
        _ = Optimizer.PoseOptimization(mCurrentFrame)

        // Discard outliers
        var nmatchesMap = 0
        for i in 0..<mCurrentFrame.N {
            if let pMP = mCurrentFrame.mvpMapPoints[i] {
                if mCurrentFrame.mvbOutlier[i] {
                    mCurrentFrame.mvpMapPoints[i] = nil
                    mCurrentFrame.mvbOutlier[i] = false
                    if i < mCurrentFrame.Nleft {
                        pMP.mbTrackInView = false
                    } else {
                        pMP.mbTrackInViewR = false
                    }
                    pMP.mnLastFrameSeen = mCurrentFrame.mnId
                    nmatches -= 1
                } else if pMP.Observations() > 0 {
                    nmatchesMap += 1
                }
            }
        }

        if mbOnlyTracking {
            mbVO = nmatchesMap < 10
            return nmatches > 20
        }

        if mbImuSensor {
            return true
        } else {
            return nmatchesMap >= 10
        }
    }

    /// Tracking::Relocalization
    func Relocalization() -> Bool {
        Verbose.PrintMess("Starting relocalization", .VERBOSITY_NORMAL)
        // Compute Bag of Words Vector
        mCurrentFrame.ComputeBoW()

        // Relocalization is performed when tracking is lost
        // Track Lost: Query KeyFrame Database for keyframe candidates for relocalisation
        let vpCandidateKFs = mpKeyFrameDB.DetectRelocalizationCandidates(mCurrentFrame, mpAtlas.GetCurrentMap())

        if vpCandidateKFs.isEmpty {
            Verbose.PrintMess("There are not candidates", .VERBOSITY_NORMAL)
            return false
        }

        let nKFs = vpCandidateKFs.count

        // We perform first an ORB matching with each candidate
        // If enough matches are found we setup a PnP solver
        let matcher = ORBmatcher(0.75, true)

        var vpMLPnPsolvers = [MLPnPsolver?](repeating: nil, count: nKFs)

        var vvpMapPointMatches = [[MapPoint?]](repeating: [], count: nKFs)

        var vbDiscarded = [Bool](repeating: false, count: nKFs)

        var nCandidates = 0

        for i in 0..<nKFs {
            let pKF = vpCandidateKFs[i]
            if pKF.isBad() {
                vbDiscarded[i] = true
            } else {
                let nmatches = matcher.SearchByBoW(pKF, mCurrentFrame, &vvpMapPointMatches[i])
                if nmatches < 15 {
                    vbDiscarded[i] = true
                    continue
                } else {
                    let pSolver = MLPnPsolver(mCurrentFrame, vvpMapPointMatches[i])
                    pSolver.SetRansacParameters(0.99, 10, 300, 6, 0.5, 5.991) // This solver needs at least 6 points
                    vpMLPnPsolvers[i] = pSolver
                    nCandidates += 1
                }
            }
        }

        // Alternatively perform some iterations of P4P RANSAC
        // Until we found a camera pose supported by enough inliers
        var bMatch = false
        let matcher2 = ORBmatcher(0.9, true)

        while nCandidates > 0 && !bMatch {
            for i in 0..<nKFs {
                if vbDiscarded[i] {
                    continue
                }

                // Perform 5 Ransac Iterations
                var vbInliers: [Bool] = []
                var nInliers = 0
                var bNoMore = false

                let pSolver = vpMLPnPsolvers[i]!
                var eigTcw = Matrix4f()
                let bTcw = pSolver.iterate(5, &bNoMore, &vbInliers, &nInliers, &eigTcw)

                // If Ransac reachs max. iterations discard keyframe
                if bNoMore {
                    vbDiscarded[i] = true
                    nCandidates -= 1
                }

                // If a Camera Pose is computed, optimize
                if bTcw {
                    let Tcw = Sophus.SE3f(eigTcw)
                    mCurrentFrame.SetPose(Tcw)

                    var sFound = RefSet<MapPoint>()

                    let np = vbInliers.count

                    for j in 0..<np {
                        if vbInliers[j] {
                            mCurrentFrame.mvpMapPoints[j] = vvpMapPointMatches[i][j]
                            if let pMP = vvpMapPointMatches[i][j] {
                                sFound.insert(pMP)
                            }
                        } else {
                            mCurrentFrame.mvpMapPoints[j] = nil
                        }
                    }

                    var nGood = Optimizer.PoseOptimization(mCurrentFrame)

                    if nGood < 10 {
                        continue
                    }

                    for io in 0..<mCurrentFrame.N {
                        if mCurrentFrame.mvbOutlier[io] {
                            mCurrentFrame.mvpMapPoints[io] = nil
                        }
                    }

                    // If few inliers, search by projection in a coarse window and optimize again
                    if nGood < 50 {
                        var nadditional = matcher2.SearchByProjection(mCurrentFrame, vpCandidateKFs[i], sFound, 10, 100)

                        if nadditional + nGood >= 50 {
                            nGood = Optimizer.PoseOptimization(mCurrentFrame)

                            // If many inliers but still not enough, search by projection again in a narrower window
                            // the camera has been already optimized with many points
                            if nGood > 30 && nGood < 50 {
                                sFound.removeAll()
                                for ip in 0..<mCurrentFrame.N {
                                    if let pMP = mCurrentFrame.mvpMapPoints[ip] {
                                        sFound.insert(pMP)
                                    }
                                }
                                nadditional = matcher2.SearchByProjection(mCurrentFrame, vpCandidateKFs[i], sFound, 3, 64)

                                // Final optimization
                                if nGood + nadditional >= 50 {
                                    nGood = Optimizer.PoseOptimization(mCurrentFrame)

                                    for io in 0..<mCurrentFrame.N {
                                        if mCurrentFrame.mvbOutlier[io] {
                                            mCurrentFrame.mvpMapPoints[io] = nil
                                        }
                                    }
                                }
                            }
                        }
                    }

                    // If the pose is supported by enough inliers stop ransacs and continue
                    if nGood >= 50 {
                        bMatch = true
                        break
                    }
                }
            }
        }

        if !bMatch {
            return false
        } else {
            mnLastRelocFrameId = mCurrentFrame.mnId
            print("Relocalized!!")
            return true
        }
    }

    /// Tracking::UpdateLocalMap
    func UpdateLocalMap() {
        // This is for visualization
        mpAtlas.SetReferenceMapPoints(mvpLocalMapPoints.map { Optional($0) })

        // Update
        UpdateLocalKeyFrames()
        UpdateLocalPoints()
    }

    /// Tracking::UpdateLocalPoints
    func UpdateLocalPoints() {
        mvpLocalMapPoints.removeAll()

        for pKF in mvpLocalKeyFrames.reversed() {
            let vpMPs = pKF.GetMapPointMatches()

            for pMPopt in vpMPs {
                guard let pMP = pMPopt else { continue }
                if pMP.mnTrackReferenceForFrame == mCurrentFrame.mnId {
                    continue
                }
                if !pMP.isBad() {
                    mvpLocalMapPoints.append(pMP)
                    pMP.mnTrackReferenceForFrame = mCurrentFrame.mnId
                }
            }
        }
    }

    /// Tracking::UpdateLocalKeyFrames
    func UpdateLocalKeyFrames() {
        // Each map point vote for the keyframes in which it has been observed
        var keyframeCounter = RefMap<KeyFrame, Int>()
        if !mpAtlas.isImuInitialized() || (mCurrentFrame.mnId < mnLastRelocFrameId + 2) {
            for i in 0..<mCurrentFrame.N {
                if let pMP = mCurrentFrame.mvpMapPoints[i] {
                    if !pMP.isBad() {
                        let observations = pMP.GetObservations()
                        for (kf, _) in observations {
                            keyframeCounter[kf, default: 0] += 1
                        }
                    } else {
                        mCurrentFrame.mvpMapPoints[i] = nil
                    }
                }
            }
        } else {
            for i in 0..<mLastFrame.N {
                // Using lastframe since current frame has not matches yet
                if let pMP = mLastFrame.mvpMapPoints[i] {
                    if !pMP.isBad() {
                        let observations = pMP.GetObservations()
                        for (kf, _) in observations {
                            keyframeCounter[kf, default: 0] += 1
                        }
                    } else {
                        // MODIFICATION
                        mLastFrame.mvpMapPoints[i] = nil
                    }
                }
            }
        }

        var max = 0
        var pKFmax: KeyFrame? = nil

        mvpLocalKeyFrames.removeAll()
        mvpLocalKeyFrames.reserveCapacity(3 * keyframeCounter.count)

        // All keyframes that observe a map point are included in the local map. Also check which keyframe shares most points
        for (pKF, counter) in keyframeCounter {
            if pKF.isBad() {
                continue
            }

            if counter > max {
                max = counter
                pKFmax = pKF
            }

            mvpLocalKeyFrames.append(pKF)
            pKF.mnTrackReferenceForFrame = mCurrentFrame.mnId
        }

        // Include also some not-already-included keyframes that are neighbors to already-included keyframes
        // (the C++ end iterator is taken before the loop: only the keyframes included above are expanded)
        let nIncluded = mvpLocalKeyFrames.count
        for idx in 0..<nIncluded {
            // Limit the number of keyframes
            if mvpLocalKeyFrames.count > 80 { // 80
                break
            }

            let pKF = mvpLocalKeyFrames[idx]

            let vNeighs = pKF.GetBestCovisibilityKeyFrames(10)

            for pNeighKF in vNeighs {
                if !pNeighKF.isBad() {
                    if pNeighKF.mnTrackReferenceForFrame != mCurrentFrame.mnId {
                        mvpLocalKeyFrames.append(pNeighKF)
                        pNeighKF.mnTrackReferenceForFrame = mCurrentFrame.mnId
                        break
                    }
                }
            }

            let spChilds = pKF.GetChilds()
            for pChildKF in spChilds {
                if !pChildKF.isBad() {
                    if pChildKF.mnTrackReferenceForFrame != mCurrentFrame.mnId {
                        mvpLocalKeyFrames.append(pChildKF)
                        pChildKF.mnTrackReferenceForFrame = mCurrentFrame.mnId
                        break
                    }
                }
            }

            if let pParent = pKF.GetParent() {
                if pParent.mnTrackReferenceForFrame != mCurrentFrame.mnId {
                    mvpLocalKeyFrames.append(pParent)
                    pParent.mnTrackReferenceForFrame = mCurrentFrame.mnId
                    break
                }
            }
        }

        // Add 10 last temporal KFs (mainly for IMU)
        if mbImuSensor && mvpLocalKeyFrames.count < 80 {
            var tempKeyFrame = mCurrentFrame.mpLastKeyFrame

            let Nd = 20
            for _ in 0..<Nd {
                guard let tkf = tempKeyFrame else { break }
                if tkf.mnTrackReferenceForFrame != mCurrentFrame.mnId {
                    mvpLocalKeyFrames.append(tkf)
                    tkf.mnTrackReferenceForFrame = mCurrentFrame.mnId
                    tempKeyFrame = tkf.mPrevKF
                }
            }
        }

        if let pKFmax = pKFmax {
            mpReferenceKF = pKFmax
            mCurrentFrame.mpReferenceKF = mpReferenceKF
        }
    }

    /// Tracking::TrackLocalMap
    func TrackLocalMap() -> Bool {
        // We have an estimation of the camera pose and some map points tracked in the frame.
        // We retrieve the local map and try to find matches to points in the local map.
        mTrackedFr += 1

        UpdateLocalMap()
        SearchLocalPoints()

        // (the aux1 / aux2 outlier counters of the C++ are never read)

        if !mpAtlas.isImuInitialized() {
            _ = Optimizer.PoseOptimization(mCurrentFrame)
        } else {
            if mCurrentFrame.mnId <= mnLastRelocFrameId + mnFramesToResetIMU {
                Verbose.PrintMess("TLM: PoseOptimization ", .VERBOSITY_DEBUG)
                _ = Optimizer.PoseOptimization(mCurrentFrame)
            } else {
                // if(!mbMapUpdated && mState == OK) //  && (mnMatchesInliers>30))
                if !mbMapUpdated { //  && (mnMatchesInliers>30))
                    Verbose.PrintMess("TLM: PoseInertialOptimizationLastFrame ", .VERBOSITY_DEBUG)
                    _ = Optimizer.PoseInertialOptimizationLastFrame(mCurrentFrame)
                } else {
                    Verbose.PrintMess("TLM: PoseInertialOptimizationLastKeyFrame ", .VERBOSITY_DEBUG)
                    _ = Optimizer.PoseInertialOptimizationLastKeyFrame(mCurrentFrame)
                }
            }
        }

        mnMatchesInliers = 0

        // Update MapPoints Statistics
        for i in 0..<mCurrentFrame.N {
            if let pMP = mCurrentFrame.mvpMapPoints[i] {
                if !mCurrentFrame.mvbOutlier[i] {
                    pMP.IncreaseFound()
                    if !mbOnlyTracking {
                        if pMP.Observations() > 0 {
                            mnMatchesInliers += 1
                        }
                    } else {
                        mnMatchesInliers += 1
                    }
                } else if mSensor == System.eSensor.STEREO.rawValue {
                    mCurrentFrame.mvpMapPoints[i] = nil
                }
            }
        }

        // Decide if the tracking was succesful
        // More restrictive if there was a relocalization recently
        mpLocalMapper!.mnMatchesInliers = mnMatchesInliers
        if mCurrentFrame.mnId < mnLastRelocFrameId + mMaxFrames && mnMatchesInliers < 50 {
            return false
        }

        if mnMatchesInliers > 10 && mState == .RECENTLY_LOST {
            return true
        }

        if mSensor == System.eSensor.IMU_MONOCULAR.rawValue {
            if (mnMatchesInliers < 15 && mpAtlas.isImuInitialized()) || (mnMatchesInliers < 50 && !mpAtlas.isImuInitialized()) {
                return false
            } else {
                return true
            }
        } else if mSensor == System.eSensor.IMU_STEREO.rawValue || mSensor == System.eSensor.IMU_RGBD.rawValue {
            if mnMatchesInliers < 15 {
                return false
            } else {
                return true
            }
        } else {
            if mnMatchesInliers < 30 {
                return false
            } else {
                return true
            }
        }
    }

    /// Tracking::NeedNewKeyFrame
    func NeedNewKeyFrame() -> Bool {
        if mbImuSensor && !mpAtlas.GetCurrentMap().isImuInitialized() {
            if mSensor == System.eSensor.IMU_MONOCULAR.rawValue && (mCurrentFrame.mTimeStamp - mpLastKeyFrame!.mTimeStamp) >= 0.25 {
                return true
            } else if (mSensor == System.eSensor.IMU_STEREO.rawValue || mSensor == System.eSensor.IMU_RGBD.rawValue)
                        && (mCurrentFrame.mTimeStamp - mpLastKeyFrame!.mTimeStamp) >= 0.25 {
                return true
            } else {
                return false
            }
        }

        if mbOnlyTracking {
            return false
        }

        // If Local Mapping is freezed by a Loop Closure do not insert keyframes
        if mpLocalMapper!.isStopped() || mpLocalMapper!.stopRequested() {
            return false
        }

        let nKFs = mpAtlas.KeyFramesInMap()

        // Do not insert keyframes if not enough frames have passed from last relocalisation
        if mCurrentFrame.mnId < mnLastRelocFrameId + mMaxFrames && nKFs > mMaxFrames {
            return false
        }

        // Tracked MapPoints in the reference keyframe
        var nMinObs = 3
        if nKFs <= 2 {
            nMinObs = 2
        }
        let nRefMatches = mpReferenceKF!.TrackedMapPoints(nMinObs)

        // Local Mapping accept keyframes?
        let bLocalMappingIdle = mpLocalMapper!.AcceptKeyFrames()

        // Check how many "close" points are being tracked and how many could be potentially created.
        var nNonTrackedClose = 0
        var nTrackedClose = 0

        if mSensor != System.eSensor.MONOCULAR.rawValue && mSensor != System.eSensor.IMU_MONOCULAR.rawValue {
            let N = (mCurrentFrame.Nleft == -1) ? mCurrentFrame.N : mCurrentFrame.Nleft
            for i in 0..<N {
                if mCurrentFrame.mvDepth[i] > 0 && mCurrentFrame.mvDepth[i] < mThDepth {
                    if mCurrentFrame.mvpMapPoints[i] != nil && !mCurrentFrame.mvbOutlier[i] {
                        nTrackedClose += 1
                    } else {
                        nNonTrackedClose += 1
                    }
                }
            }
        }

        let bNeedToInsertClose = (nTrackedClose < 100) && (nNonTrackedClose > 70)

        // Thresholds
        var thRefRatio: Float = 0.75
        if nKFs < 2 {
            thRefRatio = 0.4
        }

        if mSensor == System.eSensor.MONOCULAR.rawValue {
            thRefRatio = 0.9
        }

        if mpCamera2 != nil { thRefRatio = 0.75 }

        if mSensor == System.eSensor.IMU_MONOCULAR.rawValue {
            if mnMatchesInliers > 350 { // Points tracked from the local map
                thRefRatio = 0.75
            } else {
                thRefRatio = 0.90
            }
        }

        // Condition 1a: More than "MaxFrames" have passed from last keyframe insertion
        let c1a = mCurrentFrame.mnId >= mnLastKeyFrameId + mMaxFrames
        // Condition 1b: More than "MinFrames" have passed and Local Mapping is idle
        let c1b = (mCurrentFrame.mnId >= mnLastKeyFrameId + mMinFrames) && bLocalMappingIdle // mpLocalMapper->KeyframesInQueue() < 2);
        // Condition 1c: tracking is weak
        let c1c = mSensor != System.eSensor.MONOCULAR.rawValue && mSensor != System.eSensor.IMU_MONOCULAR.rawValue
            && mSensor != System.eSensor.IMU_STEREO.rawValue && mSensor != System.eSensor.IMU_RGBD.rawValue
            && (Double(mnMatchesInliers) < Double(nRefMatches) * 0.25 || bNeedToInsertClose)
        // Condition 2: Few tracked points compared to reference keyframe. Lots of visual odometry compared to map matches.
        let c2 = ((Float(mnMatchesInliers) < Float(nRefMatches) * thRefRatio || bNeedToInsertClose)) && mnMatchesInliers > 15

        // Temporal condition for Inertial cases
        var c3 = false
        if let lastKF = mpLastKeyFrame {
            if mSensor == System.eSensor.IMU_MONOCULAR.rawValue {
                if (mCurrentFrame.mTimeStamp - lastKF.mTimeStamp) >= 0.5 {
                    c3 = true
                }
            } else if mSensor == System.eSensor.IMU_STEREO.rawValue || mSensor == System.eSensor.IMU_RGBD.rawValue {
                if (mCurrentFrame.mTimeStamp - lastKF.mTimeStamp) >= 0.5 {
                    c3 = true
                }
            }
        }

        var c4 = false
        if (((mnMatchesInliers < 75) && (mnMatchesInliers > 15)) || mState == .RECENTLY_LOST)
            && (mSensor == System.eSensor.IMU_MONOCULAR.rawValue) { // MODIFICATION_2
            c4 = true
        } else {
            c4 = false
        }

        if ((c1a || c1b || c1c) && c2) || c3 || c4 {
            // If the mapping accepts keyframes, insert keyframe.
            // Otherwise send a signal to interrupt BA
            if bLocalMappingIdle || mpLocalMapper!.IsInitializing() {
                return true
            } else {
                mpLocalMapper!.InterruptBA()
                if mSensor != System.eSensor.MONOCULAR.rawValue && mSensor != System.eSensor.IMU_MONOCULAR.rawValue {
                    if mpLocalMapper!.KeyframesInQueue() < 3 {
                        return true
                    } else {
                        return false
                    }
                } else {
                    return false
                }
            }
        } else {
            return false
        }
    }

    /// Tracking::CreateNewKeyFrame
    func CreateNewKeyFrame() {
        if mpLocalMapper!.IsInitializing() && !mpAtlas.isImuInitialized() {
            return
        }

        if !mpLocalMapper!.SetNotStop(true) {
            return
        }

        let pKF = KeyFrame(mCurrentFrame, mpAtlas.GetCurrentMap(), mpKeyFrameDB)

        if mpAtlas.isImuInitialized() { //  || mpLocalMapper->IsInitializing())
            pKF.bImu = true
        }

        pKF.SetNewBias(mCurrentFrame.mImuBias)
        mpReferenceKF = pKF
        mCurrentFrame.mpReferenceKF = pKF

        if let lastKF = mpLastKeyFrame {
            KeyFrame.mMutexInertialLinks.sync { // threads mode only (KeyFrame.swift)
                pKF.mPrevKF = lastKF
                lastKF.mNextKF = pKF
            }
        } else {
            Verbose.PrintMess("No last KF in KF creation!!", .VERBOSITY_NORMAL)
        }

        // Reset preintegration from last KF (Create new object)
        if mbImuSensor {
            mpImuPreintegratedFromLastKF = IMU.Preintegrated(pKF.GetImuBias(), pKF.mImuCalib)
        }

        if mSensor != System.eSensor.MONOCULAR.rawValue && mSensor != System.eSensor.IMU_MONOCULAR.rawValue { // TODO check if incluide imu_stereo
            mCurrentFrame.UpdatePoseMatrices()
            // We sort points by the measured depth by the stereo/RGBD sensor.
            // We create all those MapPoints whose depth < mThDepth.
            // If there are less than 100 close points we create the 100 closest.
            let maxPoint = 100

            var vDepthIdx: [(Float, Int)] = []
            let N = (mCurrentFrame.Nleft != -1) ? mCurrentFrame.Nleft : mCurrentFrame.N
            vDepthIdx.reserveCapacity(mCurrentFrame.N)
            for i in 0..<N {
                let z = mCurrentFrame.mvDepth[i]
                if z > 0 {
                    vDepthIdx.append((z, i))
                }
            }

            if !vDepthIdx.isEmpty {
                // std::sort of pair<float,int>: lexicographic (the index makes the order total)
                vDepthIdx.sort { $0.0 != $1.0 ? $0.0 < $1.0 : $0.1 < $1.1 }

                var nPoints = 0
                for j in 0..<vDepthIdx.count {
                    let i = vDepthIdx[j].1

                    var bCreateNew = false

                    let pMP = mCurrentFrame.mvpMapPoints[i]
                    if pMP == nil {
                        bCreateNew = true
                    } else if pMP!.Observations() < 1 {
                        bCreateNew = true
                        mCurrentFrame.mvpMapPoints[i] = nil
                    }

                    if bCreateNew {
                        var x3D = Vector3f(repeating: 0)

                        if mCurrentFrame.Nleft == -1 {
                            _ = mCurrentFrame.UnprojectStereo(i, &x3D)
                        } else {
                            x3D = mCurrentFrame.UnprojectStereoFishEye(i)
                        }

                        let pNewMP = MapPoint(x3D, pKF, mpAtlas.GetCurrentMap())
                        pNewMP.AddObservation(pKF, i)

                        // Check if it is a stereo observation in order to not
                        // duplicate mappoints
                        if mCurrentFrame.Nleft != -1 && mCurrentFrame.mvLeftToRightMatch[i] >= 0 {
                            mCurrentFrame.mvpMapPoints[mCurrentFrame.Nleft + mCurrentFrame.mvLeftToRightMatch[i]] = pNewMP
                            pNewMP.AddObservation(pKF, mCurrentFrame.Nleft + mCurrentFrame.mvLeftToRightMatch[i])
                            pKF.AddMapPoint(pNewMP, mCurrentFrame.Nleft + mCurrentFrame.mvLeftToRightMatch[i])
                        }

                        pKF.AddMapPoint(pNewMP, i)
                        pNewMP.ComputeDistinctiveDescriptors()
                        pNewMP.UpdateNormalAndDepth()
                        mpAtlas.AddMapPoint(pNewMP)

                        mCurrentFrame.mvpMapPoints[i] = pNewMP
                        nPoints += 1
                    } else {
                        nPoints += 1
                    }

                    if vDepthIdx[j].0 > mThDepth && nPoints > maxPoint {
                        break
                    }
                }
            }
        }

        mpLocalMapper!.InsertKeyFrame(pKF)

        _ = mpLocalMapper!.SetNotStop(false)

        mnLastKeyFrameId = mCurrentFrame.mnId
        mpLastKeyFrame = pKF
    }

    /// Tracking::SearchLocalPoints
    func SearchLocalPoints() {
        // Do not search map points already matched
        for i in 0..<mCurrentFrame.mvpMapPoints.count {
            if let pMP = mCurrentFrame.mvpMapPoints[i] {
                if pMP.isBad() {
                    mCurrentFrame.mvpMapPoints[i] = nil
                } else {
                    pMP.IncreaseVisible()
                    pMP.mnLastFrameSeen = mCurrentFrame.mnId
                    pMP.mbTrackInView = false
                    pMP.mbTrackInViewR = false
                }
            }
        }

        var nToMatch = 0

        // Project points in frame and check its visibility
        for pMP in mvpLocalMapPoints {
            if pMP.mnLastFrameSeen == mCurrentFrame.mnId {
                continue
            }
            if pMP.isBad() {
                continue
            }
            // Project (this fills MapPoint variables for matching)
            if mCurrentFrame.isInFrustum(pMP, 0.5) {
                pMP.IncreaseVisible()
                nToMatch += 1
            }
            if pMP.mbTrackInView {
                mCurrentFrame.mmProjectPoints[pMP.mnId] = Point2f(pMP.mTrackProjX, pMP.mTrackProjY)
            }
        }

        if nToMatch > 0 {
            let matcher = ORBmatcher(0.8)
            var th = 1
            if mSensor == System.eSensor.RGBD.rawValue || mSensor == System.eSensor.IMU_RGBD.rawValue {
                th = 3
            }
            if mpAtlas.isImuInitialized() {
                if mpAtlas.GetCurrentMap().GetIniertialBA2() {
                    th = 2
                } else {
                    th = 6
                }
            } else if !mpAtlas.isImuInitialized() && mbImuSensor {
                th = 10
            }

            // If the camera has been relocalised recently, perform a coarser search
            if mCurrentFrame.mnId < mnLastRelocFrameId + 2 {
                th = 5
            }

            if mState == .LOST || mState == .RECENTLY_LOST { // Lost for less than 1 second
                th = 15 // 15
            }

            _ = matcher.SearchByProjection(mCurrentFrame, mvpLocalMapPoints.map { Optional($0) }, Float(th),
                                           mpLocalMapper!.mbFarPoints, mpLocalMapper!.mThFarPoints)
        }
    }
}
