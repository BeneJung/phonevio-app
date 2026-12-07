//
//  LocalMapping.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's LocalMapping (src/LocalMapping.cc, include/LocalMapping.h, commit
//  4452a3c): Run (one sequential pass, see below), InsertKeyFrame, CheckNewKeyFrames,
//  ProcessNewKeyFrame, EmptyQueue, MapPointCulling, CreateNewMapPoints, SearchInNeighbors,
//  KeyFrameCulling, RequestStop / Stop / Release / isStopped / stopRequested, AcceptKeyFrames /
//  SetAcceptKeyFrames / SetNotStop / InterruptBA, RequestReset / RequestResetActiveMap /
//  ResetIfRequested, RequestFinish / isFinished, InitializeIMU, ScaleRefinement, IsInitializing,
//  GetCurrKFTime, GetCurrKF.
//  Changes:
//  - Sequential threads (PORTING.md): Run() does not loop forever. System calls it after each
//    Tracking::GrabImageMonocular; it repeats the body of the C++ while(1) loop (SetAcceptKeyFrames
//    (false); process one keyframe; mpLoopCloser->InsertKeyFrame; ResetIfRequested;
//    SetAcceptKeyFrames(true)) while keyframes are queued or a reset is pending, then returns.
//    The "Safe area to stop" branch and usleep go. As seen from Tracking between two frames the
//    mapper is idle: AcceptKeyFrames() true, KeyframesInQueue() 0, isStopped() / stopRequested()
//    false, IsInitializing() false (bInitializing is only true inside InitializeIMU).
//    RequestStop / Release / RequestReset / RequestResetActiveMap act at once.
//  - Mapper latency (System.mMapperLatencyFrames / mMapperImmediateSteps, PORTING.md section 2):
//    RunHead(steps) (no C++ counterpart) runs the start of the next pass when System's mapper takes
//    a new keyframe (ProcessNewKeyFrame, and with steps 2 also MapPointCulling and
//    CreateNewMapPoints) and leaves AcceptKeyFrames() false; Run() later continues that pass with
//    SearchInNeighbors, the local BA, InitializeIMU and KeyFrameCulling. HasPendingPass() tells
//    System whether such a pass or queued keyframes remain. With the latency, Tracking sees
//    AcceptKeyFrames() false and KeyframesInQueue() as the C++ does while its mapper is busy.
//  - mbBadImu: the C++ sets mbBadImu with a reset request and its own ResetIfRequested clears it
//    again in the same pass; Tracking, in its thread, can see it in between. Here
//    mbBadImuForTracking latches the value set during Run until Tracking reads and clears it, or
//    until a reset that Tracking / System requests (RequestReset / RequestResetActiveMap: the C++
//    returns from these only after ResetIfRequested has cleared mbBadImu) (PORTING.md).
//  - RequestStop sets the flags and then gives the mapper its turn (Run): as the C++ thread, it first
//    finishes the pass that RunHead started and the queued keyframes (stopRequested() true: no local
//    BA, InitializeIMU or KeyFrameCulling), then takes the loop's `Stop()` branch, so isStopped() is
//    true until Release, and Release finds the queue empty as in the C++. A stop requested while SetNotStop(true) holds the mapper
//    takes effect in the next Run(), after the queued keyframes (the loop's `else if(Stop() &&
//    !mbBadImu)`), as in the C++. The idle mapper's thread would see RequestFinish within 3 ms and
//    call SetFinish: RequestFinish therefore calls SetFinish at once, and Run / RunHead do nothing
//    after it (the C++ thread has left its loop). mbFinished starts false (the C++ thread has been
//    started by the System constructor; Release returns early when mbFinished is true).
//    AcceptKeyFrames() stays true while the sequential mapper is stopped (the C++ loop leaves it
//    false); Tracking reads it only after isStopped() / stopRequested() (NeedNewKeyFrame).
//    Checked step by step against the threaded C++ (oss_check/local-mapping "stop").
//  - Stereo / RGB-D / fisheye (E1-E5): CreateNewMapPoints has the stereo triangulation (bStereo1 /
//    bStereo2, UnprojectStereo, the right-coordinate reprojection test with fused multiply-adds as
//    clang contracts them) and the two-camera branches (right poses, camera centres, mpCamera2);
//    KeyFrameCulling the NLeft / right-index scale levels; SearchInNeighbors the NLeft != -1 Fuse
//    calls. In the C++, `matcher.Fuse(pKFi,vpMapPointMatches,true)` passes true as th (1.0f) and leaves
//    bRight false (upstream slip): kept. KeyFrameCulling indexes mvKeysRight[i] (not i - NLeft) for
//    i >= NLeft: the port reads the same element while i < NRight and the intended i - NLeft past the
//    end of the vector (the C++ reads garbage there).
//    For a two-camera keyframe mvuRight and mvDepth have NLeft entries, but the C++ reads
//    mvuRight[idx1] (CreateNewMapPoints) and mvDepth[i] (KeyFrameCulling) with right-camera indices
//    too, past the end: the port reads -1 for mvuRight (unused there, bStereo is false with mpCamera2)
//    and 0 for mvDepth (counted as a close point, as the C++'s garbage is in practice; 5 Dec 2026,
//    see KeyFrameCulling).
//    Monocular keyframes have mvuRight = -1 and NLeft = -1, so they take the old path unchanged.
//  - Stop for localisation-only mode (E7): Run / RunHead do nothing while the mapper is stopped
//    (the C++ thread waits in Stop()); Release clears the queue.
//  - Threads mode (E9): RunThread is the C++ Run loop (usleep 3000, stop / reset / finish handshakes);
//    every unique_lock of the C++ is a CppMutex (no-ops in the sequential default); RequestStop,
//    RequestReset, RequestResetActiveMap and RequestFinish act at once only when cppThreadsActive is
//    false. RunPass is the body of the C++ loop's keyframe branch, shared by Run and RunThread.
//    RunThread's stopped loop only sleeps, as the C++ (a reset requested in localisation-only mode
//    waits forever there: upstream deadlock, kept). KeyFrameCulling writes mPrevKF / mNextKF under
//    KeyFrame.mMutexInertialLinks (new; threads mode only, KeyFrame.swift header).
//  - Timing (E10): with OrbSlamOptions.registerTimes the REGISTER_TIMES vectors are filled (the
//    sequential pass split between RunHead and Run accumulates its segments).
//  - In InitializeIMU and ScaleRefinement, the std::list lpKF (only written, never read after
//    building vpKF), the timing code (t0 ... t5) and Sophus::SO3d so3wg (unused) are left out.
//  - Float expressions that clang contracts into fused multiply-adds (err*err + err*err) use
//    addingProduct (PORTING.md section 6).
//  - std::list<KeyFrame*> mlNewKeyFrames / std::list<MapPoint*> mlpRecentAddedMapPoints become
//    arrays (pop front by removeFirst, erase in index loops). The mutexes are CppMutex (E9, above).
//    The local counters that are only written (MapPointCulling's borrar, CreateNewMapPoints'
//    countStereo / countStereoGoodProj / countStereoAttempt / totalStereoPts), mIdxIteration and the
//    unused ofstream f_lm are left out.
//
//  - Port guard (README.md, "Guards"; as in ORBLoopClosing.swift):
//    in InitializeIMU's map-point update after the full inertial BA (bFIBA, "Update according to the
//    correction of its reference keyframe"), a point with no reference keyframe left is skipped, where
//    the C++ dereferences a NULL keyframe (undefined behaviour). Acts only there; every other point is
//    updated as in the C++.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

final class LocalMapping {
    // MARK: Extensions (PORTING.md part "Extensions"; skeleton)
    /// std::mutex members (E9; lock only in threads mode)
    let mMutexImuInit = CppMutex()
    let mMutexReset = CppMutex()
    let mMutexFinish = CppMutex()
    let mMutexNewKFs = CppMutex()
    let mMutexStop = CppMutex()
    let mMutexAccept = CppMutex()
    // REGISTER_TIMES (E10; filled only with OrbSlamOptions.registerTimes)
    var vdKFInsert_ms: [Double] = []
    var vdMPCulling_ms: [Double] = []
    var vdMPCreation_ms: [Double] = []
    var vdLBA_ms: [Double] = []
    var vdKFCulling_ms: [Double] = []
    var vdLMTotal_ms: [Double] = []
    var vdLBASync_ms: [Double] = []
    var vdKFCullingSync_ms: [Double] = []
    var vnLBA_edges: [Int] = []
    var vnLBA_KFopt: [Int] = []
    var vnLBA_KFfixed: [Int] = []
    var vnLBA_MPs: [Int] = []
    var nLBA_exec: Int = 0
    var nLBA_abort: Int = 0

    /// Eigen::MatrixXd mcovInertial
    var mcovInertial = MatrixXd(0, 0)
    var mRwg = Matrix3d.identity
    var mbg = Vector3d(repeating: 0)
    var mba = Vector3d(repeating: 0)
    var mScale: Double = 1
    var mInitTime: Double = 0
    var mCostTime: Double = 0
    var mInitSect: Int = 0
    var mIdxInit: Int = 0
    var mnKFs: Int = 0
    var mFirstTs: Double = 0
    var mnMatchesInliers: Int = 0

    var mbNotBA1 = true
    var mbNotBA2 = true
    var mbBadImu = false
    /// Latched mbBadImu for Tracking (PORTING.md): set together with mbBadImu, cleared by Tracking.
    var mbBadImuForTracking = false
    var mbWriteStats = false

    // not consider far points (clouds)
    var mbFarPoints = false
    var mThFarPoints: Float = 0

    // Protected in C++.
    /// System* mpSystem (weak: System owns LocalMapping).
    weak var mpSystem: System?
    var mbMonocular: Bool
    var mbInertial: Bool

    var mbResetRequested = false
    var mbResetRequestedActiveMap = false
    var mpMapToReset: Map?

    var mbFinishRequested = false
    var mbFinished = true

    var mpAtlas: Atlas
    var mpLoopCloser: LoopClosing?
    var mpTracker: Tracking?

    var mlNewKeyFrames: [KeyFrame] = []
    var mpCurrentKeyFrame: KeyFrame?
    var mlpRecentAddedMapPoints: [MapPoint] = []

    /// &mbAbortBA is passed to the local BAs as their stop flag.
    let mbAbortBA = BoolRef(false)
    var mbStopped = false
    var mbStopRequested = false
    var mbNotStop = false
    var mbAcceptKeyFrames = true

    var bInitializing = false
    var infoInertial = MatrixXd(0, 0)
    var mNumLM: Int = 0
    var mNumKFCulling: Int = 0
    var mTinit: Float = 0
    var countRefinement: Int = 0

    /// LocalMapping::LocalMapping(pSys, pAtlas, bMonocular, bInertial, _strSeqName)
    init(_ pSys: System, _ pAtlas: Atlas, _ bMonocular: Bool, _ bInertial: Bool, _ strSeqName: String = "") {
        mpSystem = pSys
        mpAtlas = pAtlas
        mbMonocular = bMonocular
        mbInertial = bInertial
        mbResetRequested = false
        mbResetRequestedActiveMap = false
        mbFinishRequested = false
        // The C++ constructor sets mbFinished(true) and Run() clears it when the thread starts; the
        // thread is started right after construction, so the port starts with false (see the header).
        mbFinished = false
        bInitializing = false
        mbAbortBA.value = false
        mbStopped = false
        mbStopRequested = false
        mbNotStop = false
        mbAcceptKeyFrames = true
        mIdxInit = 0
        mScale = 1.0
        mInitSect = 0
        mbNotBA1 = true
        mbNotBA2 = true
        infoInertial = MatrixXd(9, 9)
        mnMatchesInliers = 0
        mbBadImu = false
        mbBadImuForTracking = false
        mTinit = 0
        mNumLM = 0
        mNumKFCulling = 0
    }

    func SetLoopCloser(_ pLoopCloser: LoopClosing) { mpLoopCloser = pLoopCloser }
    func SetTracker(_ pTracker: Tracking) { mpTracker = pTracker }

    /// LocalMapping::Run(): processes every queued keyframe (sequential pass, see the header). Each
    /// iteration is the body of the C++ while(1) loop. While the mapper is stopped (RequestStop, E7:
    /// localisation-only mode, loop closing) it does nothing, as the C++ thread waits in Stop(), and
    /// after RequestFinish it does nothing, as the C++ thread has ended.
    func Run() {
        // The C++ loop sits in `while(isStopped() && !CheckFinish()) usleep(3000)` while stopped, and
        // has left the loop (SetFinish) after RequestFinish.
        if mbFinished || mbStopped {
            return
        }

        while true {
            // Tracking will see that Local Mapping is busy
            SetAcceptKeyFrames(false)

            // Check if there are keyframes in the queue (or the start of this pass already ran in
            // RunHead, System's mapper latency model)
            if mnHeadStepsDone > 0 || (CheckNewKeyFrames() && !mbBadImu) {
                let headDone = mnHeadStepsDone
                mnHeadStepsDone = 0
                RunPass(headDone)
            } else if Stop() && !mbBadImu {
                // Safe area to stop: a stop requested while SetNotStop(true) held the mapper takes
                // effect here, after the queued keyframes, as in the C++ loop. Sequential: the mapper
                // stays stopped until Release (Run returns at once until then).
                SetAcceptKeyFrames(true)
                return
            } else if !(mbResetRequested || mbResetRequestedActiveMap) {
                // Sequential: nothing queued (or the mapper is blocked by mbBadImu without a pending
                // reset) and nothing pending: the pass ends. The usleep goes.
                SetAcceptKeyFrames(true)
                return
            }

            ResetIfRequested()

            // Tracking will see that Local Mapping is busy
            SetAcceptKeyFrames(true)
        }
    }

    /// Accumulated REGISTER_TIMES of the current pass (sequential schedule: the start of the pass runs in
    /// RunHead, the rest in Run; the C++ takes differences of time points of one thread).
    private var tmTotal_ms = 0.0
    private var tmCreation_ms = 0.0

    /// The body of the C++ `if(CheckNewKeyFrames() && !mbBadImu) { ... }` of Run: one pass for one
    /// keyframe. headDone: how much of its start RunHead already did (0 nothing, 1 ProcessNewKeyFrame,
    /// 2 also MapPointCulling and CreateNewMapPoints); always 0 in threads mode.
    private func RunPass(_ headDone: Int) {
        let rt = OrbSlamOptions.current.registerTimes
        var timeLBA_ms = 0.0
        var timeKFCulling_ms = 0.0
        var tPrev: UInt64 = rt ? cppSteadyNow() : 0

        if headDone == 0 {
            tmTotal_ms = 0
            tmCreation_ms = 0
            // BoW conversion and insertion in Map
            ProcessNewKeyFrame()
            if rt {
                let t = cppSteadyNow()
                let d = cppDurationMs(tPrev, t)
                cppTimingAppend(d) { vdKFInsert_ms.append($0) }
                tmTotal_ms += d
                tPrev = t
            }
        }

        if headDone < 2 {
            // Check recent MapPoints
            MapPointCulling()
            if rt {
                let t = cppSteadyNow()
                let d = cppDurationMs(tPrev, t)
                cppTimingAppend(d) { vdMPCulling_ms.append($0) }
                tmTotal_ms += d
                tPrev = t
            }

            // Triangulate new MapPoints
            CreateNewMapPoints()
            if rt {
                let t = cppSteadyNow()
                let d = cppDurationMs(tPrev, t)
                tmCreation_ms += d
                tmTotal_ms += d
                tPrev = t
            }
        }

        mbAbortBA.value = false

        if !CheckNewKeyFrames() {
            // Find more matches in neighbor keyframes and fuse point duplications
            SearchInNeighbors()
        }

        if rt {
            let t = cppSteadyNow()
            let d = cppDurationMs(tPrev, t)
            tmCreation_ms += d
            tmTotal_ms += d
            cppTimingAppend(tmCreation_ms) { vdMPCreation_ms.append($0) }
            tPrev = t
        }

        var b_doneLBA = false
        var num_FixedKF_BA = 0
        var num_OptKF_BA = 0
        var num_MPs_BA = 0
        var num_edges_BA = 0

        if !CheckNewKeyFrames() && !stopRequested() {
            let cur = mpCurrentKeyFrame!
            if mpAtlas.KeyFramesInMap() > 2 {
                if mbInertial && cur.GetMap()!.isImuInitialized() {
                    let dist: Float = eigenNorm(cur.mPrevKF!.GetCameraCenter() - cur.GetCameraCenter()) +
                        eigenNorm(cur.mPrevKF!.mPrevKF!.GetCameraCenter() - cur.mPrevKF!.GetCameraCenter())

                    if Double(dist) > 0.05 {
                        // float += double: computed in double, then rounded to float
                        mTinit = Float(Double(mTinit) + (cur.mTimeStamp - cur.mPrevKF!.mTimeStamp))
                    }
                    if !cur.GetMap()!.GetIniertialBA2() {
                        if (mTinit < 10.0) && (Double(dist) < 0.02) {
                            print("Not enough motion for initializing. Reseting...")
                            mMutexReset.lock(); defer { mMutexReset.unlock() }
                            mbResetRequestedActiveMap = true
                            mpMapToReset = cur.GetMap()
                            mbBadImu = true
                            mbBadImuForTracking = true
                        }
                    }

                    let bLarge = ((mpTracker!.GetMatchesInliers() > 75) && mbMonocular) ||
                        ((mpTracker!.GetMatchesInliers() > 100) && !mbMonocular)
                    Optimizer.LocalInertialBA(cur, mbAbortBA, cur.GetMap()!, &num_FixedKF_BA, &num_OptKF_BA,
                                              &num_MPs_BA, &num_edges_BA, bLarge, !cur.GetMap()!.GetIniertialBA2())
                    b_doneLBA = true
                } else {
                    Optimizer.LocalBundleAdjustment(cur, mbAbortBA, cur.GetMap()!, &num_FixedKF_BA,
                                                    &num_OptKF_BA, &num_MPs_BA, &num_edges_BA)
                    b_doneLBA = true
                }
            }
            var tEndLBA: UInt64 = 0
            if rt {
                tEndLBA = cppSteadyNow()
                if b_doneLBA {
                    timeLBA_ms = cppDurationMs(tPrev, tEndLBA)
                    cppTimingAppend(timeLBA_ms) { vdLBA_ms.append($0) }

                    nLBA_exec += 1
                    if mbAbortBA.value {
                        nLBA_abort += 1
                    }
                    cppTimingAppend(num_edges_BA) { vnLBA_edges.append($0) }
                    cppTimingAppend(num_OptKF_BA) { vnLBA_KFopt.append($0) }
                    cppTimingAppend(num_FixedKF_BA) { vnLBA_KFfixed.append($0) }
                    cppTimingAppend(num_MPs_BA) { vnLBA_MPs.append($0) }
                }
            }

            // Initialize IMU here
            if !cur.GetMap()!.isImuInitialized() && mbInertial {
                if mbMonocular {
                    InitializeIMU(1e2, 1e10, true)
                } else {
                    InitializeIMU(1e2, 1e5, true)
                }
            }

            // Check redundant local Keyframes
            KeyFrameCulling()

            if rt {
                let t = cppSteadyNow()
                timeKFCulling_ms = cppDurationMs(tEndLBA, t)
                cppTimingAppend(timeKFCulling_ms) { vdKFCulling_ms.append($0) }
            }

            if (mTinit < 50.0) && mbInertial {
                // Enter here everytime local-mapping is called
                if cur.GetMap()!.isImuInitialized() && mpTracker!.mState == .OK {
                    if !cur.GetMap()!.GetIniertialBA1() {
                        if mTinit > 5.0 {
                            print("start VIBA 1")
                            cur.GetMap()!.SetIniertialBA1()
                            if mbMonocular {
                                InitializeIMU(1.0, 1e5, true)
                            } else {
                                InitializeIMU(1.0, 1e5, true)
                            }

                            print("end VIBA 1")
                        }
                    } else if !cur.GetMap()!.GetIniertialBA2() {
                        if mTinit > 15.0 {
                            print("start VIBA 2")
                            cur.GetMap()!.SetIniertialBA2()
                            if mbMonocular {
                                InitializeIMU(0.0, 0.0, true)
                            } else {
                                InitializeIMU(0.0, 0.0, true)
                            }

                            print("end VIBA 2")
                        }
                    }

                    // scale refinement
                    if (mpAtlas.KeyFramesInMap() <= 200) &&
                        ((mTinit > 25.0 && mTinit < 25.5) ||
                         (mTinit > 35.0 && mTinit < 35.5) ||
                         (mTinit > 45.0 && mTinit < 45.5) ||
                         (mTinit > 55.0 && mTinit < 55.5) ||
                         (mTinit > 65.0 && mTinit < 65.5) ||
                         (mTinit > 75.0 && mTinit < 75.5)) {
                        if mbMonocular {
                            ScaleRefinement()
                        }
                    }
                }
            }
        }

        if rt {
            // (upstream pushes the culling time into both vectors)
            cppTimingAppend(timeKFCulling_ms) { vdLBASync_ms.append($0) }
            cppTimingAppend(timeKFCulling_ms) { vdKFCullingSync_ms.append($0) }
        }

        mpLoopCloser!.InsertKeyFrame(mpCurrentKeyFrame!)

        if rt {
            // time_EndLocalMap - time_StartProcessKF: the parts before tPrev (the end of
            // MapPointCreation, already in tmTotal_ms) plus everything after it
            cppTimingAppend(tmTotal_ms + cppDurationMs(tPrev, cppSteadyNow())) { vdLMTotal_ms.append($0) }
        }
    }

    /// LocalMapping::Run as the C++ thread runs it (E9, OrbSlamOptions.threads): the endless loop
    /// with CheckNewKeyFrames, the stop / reset / finish handshakes and usleep(3000), until
    /// CheckFinish. System starts it on a CppThread. The sequential Run() / RunHead stay the default.
    func RunThread() {
        mbFinished = false

        while true {
            // Tracking will see that Local Mapping is busy
            SetAcceptKeyFrames(false)

            // Check if there are keyframes in the queue
            if CheckNewKeyFrames() && !mbBadImu {
                RunPass(0)
            } else if Stop() && !mbBadImu {
                // Safe area to stop
                while isStopped() && !CheckFinish() {
                    cppUsleep(3000)
                }
                if CheckFinish() {
                    break
                }
            }

            ResetIfRequested()

            // Tracking will see that Local Mapping is busy
            SetAcceptKeyFrames(true)

            if CheckFinish() {
                break
            }

            cppUsleep(3000)
        }

        SetFinish()
    }

    /// Sequential port, System's mapper latency model: how much of the next pass RunHead already did
    /// (0 nothing, 1 ProcessNewKeyFrame, 2 also MapPointCulling and CreateNewMapPoints).
    private(set) var mnHeadStepsDone = 0

    /// Sequential port (no C++ counterpart): the start of the pass that Run() would do next, run at
    /// once when System's mapper takes a new keyframe; Run() later continues with the rest of the
    /// same pass. The threaded C++ mapper pops a new keyframe within about 3 ms and finishes
    /// ProcessNewKeyFrame (BoW, observations, connections, insertion in the map), MapPointCulling and
    /// CreateNewMapPoints well within the next frame interval; SearchInNeighbors, the local BA,
    /// InitializeIMU and KeyFrameCulling take longer. steps: 1 = ProcessNewKeyFrame, 2 = also
    /// MapPointCulling and CreateNewMapPoints; 0 does nothing.
    func RunHead(_ steps: Int) {
        if steps <= 0 || mnHeadStepsDone > 0 { return }
        // Stopped (E7) or finished mapper: it takes no keyframe
        if mbFinished || mbStopped { return }
        SetAcceptKeyFrames(false)
        if CheckNewKeyFrames() && !mbBadImu {
            let rt = OrbSlamOptions.current.registerTimes
            var tPrev: UInt64 = rt ? cppSteadyNow() : 0
            tmTotal_ms = 0
            tmCreation_ms = 0
            ProcessNewKeyFrame()
            if rt {
                let t = cppSteadyNow()
                let d = cppDurationMs(tPrev, t)
                cppTimingAppend(d) { vdKFInsert_ms.append($0) }
                tmTotal_ms += d
                tPrev = t
            }
            if steps >= 2 {
                MapPointCulling()
                if rt {
                    let t = cppSteadyNow()
                    let d = cppDurationMs(tPrev, t)
                    cppTimingAppend(d) { vdMPCulling_ms.append($0) }
                    tmTotal_ms += d
                    tPrev = t
                }
                CreateNewMapPoints()
                if rt {
                    let t = cppSteadyNow()
                    let d = cppDurationMs(tPrev, t)
                    tmCreation_ms += d
                    tmTotal_ms += d
                }
            }
            mnHeadStepsDone = steps >= 2 ? 2 : 1
        }
    }

    /// Sequential port: true while the mapper has work for its next pass (queued keyframes or a pass
    /// that RunHead started).
    func HasPendingPass() -> Bool { mnHeadStepsDone > 0 || CheckNewKeyFrames() }

    /// LocalMapping::InsertKeyFrame
    func InsertKeyFrame(_ pKF: KeyFrame) {
        mMutexNewKFs.lock(); defer { mMutexNewKFs.unlock() }
        mlNewKeyFrames.append(pKF)
        mbAbortBA.value = true
    }

    /// LocalMapping::EmptyQueue
    func EmptyQueue() {
        while CheckNewKeyFrames() {
            ProcessNewKeyFrame()
        }
    }

    // Thread synch (sequential answers, PORTING.md)

    /// LocalMapping::RequestStop. Sequential: the flags are set, then the mapper has its turn (Run):
    /// as the C++ thread, it first finishes the pass that RunHead started and the queued keyframes
    /// (with stopRequested() true: no local BA, no InitializeIMU, no KeyFrameCulling) and then takes
    /// the loop's `Stop()` branch, so that isStopped() is true when the caller's wait starts (unless
    /// SetNotStop(true) holds the mapper or it has finished). Threads mode: the flags only; the mapper
    /// thread stops by itself.
    func RequestStop() {
        do {
            mMutexStop.lock(); defer { mMutexStop.unlock() }
            mbStopRequested = true
            mMutexNewKFs.lock(); defer { mMutexNewKFs.unlock() }
            mbAbortBA.value = true
        }
        if !cppThreadsActive {
            Run()
        }
    }

    /// LocalMapping::RequestReset: Sequential: the reset runs at once (it is the mapper's own
    /// ResetIfRequested). The C++ returns only after the mapper thread's ResetIfRequested has set
    /// mbBadImu = false, so Tracking cannot see a bad-IMU flag set before the request: the latch is
    /// cleared as well. Threads mode: waits for the mapper thread as the C++.
    func RequestReset() {
        do {
            mMutexReset.lock(); defer { mMutexReset.unlock() }
            print("LM: Map reset recieved")
            mbResetRequested = true
        }
        print("LM: Map reset, waiting...")

        if !cppThreadsActive {
            ResetIfRequested()
            mbBadImuForTracking = false
        } else {
            while true {
                do {
                    mMutexReset.lock(); defer { mMutexReset.unlock() }
                    if !mbResetRequested {
                        break
                    }
                }
                cppUsleep(3000)
            }
        }
        print("LM: Map reset, Done!!!")
    }

    /// LocalMapping::RequestResetActiveMap: as RequestReset (clears the latch in sequential mode: the
    /// C++ waits until ResetIfRequested has set mbBadImu = false).
    /// Upstream deadlock: while the mapper is stopped (localisation-only mode) the C++ thread never runs
    /// ResetIfRequested, so the wait below never ends (the C++ hung in mono-inertial and RGB-D-inertial
    /// localisation runs). Threads mode copies it. The sequential mode resets at once.
    func RequestResetActiveMap(_ pMap: Map) {
        do {
            mMutexReset.lock(); defer { mMutexReset.unlock() }
            print("LM: Active map reset recieved")
            mbResetRequestedActiveMap = true
            mpMapToReset = pMap
        }
        print("LM: Active map reset, waiting...")

        if !cppThreadsActive {
            ResetIfRequested()
            mbBadImuForTracking = false
        } else {
            while true {
                do {
                    mMutexReset.lock(); defer { mMutexReset.unlock() }
                    if !mbResetRequestedActiveMap {
                        break
                    }
                }
                cppUsleep(3000)
            }
        }
        print("LM: Active map reset, Done!!!")
    }

    /// LocalMapping::Stop
    func Stop() -> Bool {
        mMutexStop.lock(); defer { mMutexStop.unlock() }
        if mbStopRequested && !mbNotStop {
            mbStopped = true
            print("Local Mapping STOP")
            return true
        }

        return false
    }

    /// LocalMapping::Release (the C++ deletes the queued keyframes, which were never inserted in a map).
    func Release() {
        mMutexStop.lock(); defer { mMutexStop.unlock() }
        mMutexFinish.lock(); defer { mMutexFinish.unlock() }
        if mbFinished {
            return
        }
        mbStopped = false
        mbStopRequested = false
        mlNewKeyFrames.removeAll()

        print("Local Mapping RELEASE")
    }

    func isStopped() -> Bool {
        mMutexStop.lock(); defer { mMutexStop.unlock() }
        return mbStopped
    }
    func stopRequested() -> Bool {
        mMutexStop.lock(); defer { mMutexStop.unlock() }
        return mbStopRequested
    }
    func AcceptKeyFrames() -> Bool {
        mMutexAccept.lock(); defer { mMutexAccept.unlock() }
        return mbAcceptKeyFrames
    }
    func SetAcceptKeyFrames(_ flag: Bool) {
        mMutexAccept.lock(); defer { mMutexAccept.unlock() }
        mbAcceptKeyFrames = flag
    }

    /// LocalMapping::SetNotStop
    func SetNotStop(_ flag: Bool) -> Bool {
        mMutexStop.lock(); defer { mMutexStop.unlock() }
        if flag && mbStopped {
            return false
        }

        mbNotStop = flag

        return true
    }

    /// LocalMapping::InterruptBA
    func InterruptBA() { mbAbortBA.value = true }

    /// LocalMapping::RequestFinish: Sequential: the idle mapper thread would notice at once and call
    /// SetFinish. Threads mode: the flag only.
    func RequestFinish() {
        do {
            mMutexFinish.lock(); defer { mMutexFinish.unlock() }
            mbFinishRequested = true
        }
        if !cppThreadsActive {
            SetFinish()
        }
    }
    func isFinished() -> Bool {
        mMutexFinish.lock(); defer { mMutexFinish.unlock() }
        return mbFinished
    }
    func KeyframesInQueue() -> Int {
        mMutexNewKFs.lock(); defer { mMutexNewKFs.unlock() }
        return mlNewKeyFrames.count
    }
    func IsInitializing() -> Bool { bInitializing }
    func GetCurrKFTime() -> Double { mpCurrentKeyFrame?.mTimeStamp ?? 0.0 }
    func GetCurrKF() -> KeyFrame? { mpCurrentKeyFrame }

    // Protected in C++.
    func CheckNewKeyFrames() -> Bool {
        mMutexNewKFs.lock(); defer { mMutexNewKFs.unlock() }
        return !mlNewKeyFrames.isEmpty
    }

    /// LocalMapping::ProcessNewKeyFrame
    func ProcessNewKeyFrame() {
        mMutexNewKFs.lock()
        mpCurrentKeyFrame = mlNewKeyFrames.removeFirst()
        mMutexNewKFs.unlock()
        let cur = mpCurrentKeyFrame!

        // Compute Bags of Words structures
        cur.ComputeBoW()

        // Associate MapPoints to the new keyframe and update normal and descriptor
        let vpMapPointMatches = cur.GetMapPointMatches()

        for i in 0..<vpMapPointMatches.count {
            if let pMP = vpMapPointMatches[i] {
                if !pMP.isBad() {
                    if !pMP.IsInKeyFrame(cur) {
                        pMP.AddObservation(cur, i)
                        pMP.UpdateNormalAndDepth()
                        pMP.ComputeDistinctiveDescriptors()
                    } else {
                        // this can only happen for new stereo points inserted by the Tracking
                        mlpRecentAddedMapPoints.append(pMP)
                    }
                }
            }
        }

        // Update links in the Covisibility Graph
        cur.UpdateConnections()

        // Insert Keyframe in Map
        mpAtlas.AddKeyFrame(cur)
    }

    /// LocalMapping::MapPointCulling
    func MapPointCulling() {
        // Check Recent Added MapPoints
        let nCurrentKFid = mpCurrentKeyFrame!.mnId

        let nThObs: Int
        if mbMonocular {
            nThObs = 2
        } else {
            nThObs = 3
        }
        let cnThObs = nThObs

        var lit = 0
        while lit < mlpRecentAddedMapPoints.count {
            let pMP = mlpRecentAddedMapPoints[lit]

            if pMP.isBad() {
                mlpRecentAddedMapPoints.remove(at: lit)
            } else if pMP.GetFoundRatio() < 0.25 {
                pMP.SetBadFlag()
                mlpRecentAddedMapPoints.remove(at: lit)
            } else if (nCurrentKFid - pMP.mnFirstKFid) >= 2 && pMP.Observations() <= cnThObs {
                pMP.SetBadFlag()
                mlpRecentAddedMapPoints.remove(at: lit)
            } else if (nCurrentKFid - pMP.mnFirstKFid) >= 3 {
                mlpRecentAddedMapPoints.remove(at: lit)
            } else {
                lit += 1
            }
        }
    }

    /// LocalMapping::CreateNewMapPoints (monocular, stereo, RGB-D, fisheye / two cameras)
    func CreateNewMapPoints() {
        let cur = mpCurrentKeyFrame!
        // Retrieve neighbor keyframes in covisibility graph
        var nn = 10
        // For stereo inertial case
        if mbMonocular {
            nn = 30
        }
        var vpNeighKFs = cur.GetBestCovisibilityKeyFrames(nn)

        if mbInertial {
            var pKF = cur
            var count = 0
            while vpNeighKFs.count <= nn && pKF.mPrevKF != nil && count < nn {
                count += 1
                let prev = pKF.mPrevKF!
                if !vpNeighKFs.contains(where: { $0 === prev }) {
                    vpNeighKFs.append(prev)
                }
                pKF = prev
            }
        }

        let th: Float = 0.6

        let matcher = ORBmatcher(th, false)

        // These are reassigned for two-camera keyframes inside the match loop and keep the last value
        // into the next neighbour, as in the C++.
        var sophTcw1 = cur.GetPose()
        var eigTcw1 = sophTcw1.matrix3x4()
        var Rcw1 = Matrix3f(eigTcw1[0], eigTcw1[1], eigTcw1[2])
        var Rwc1 = Rcw1.transpose
        var tcw1 = sophTcw1.translation()
        var Ow1 = cur.GetCameraCenter()

        let fx1 = cur.fx
        let fy1 = cur.fy
        let cx1 = cur.cx
        let cy1 = cur.cy

        let ratioFactor: Float = 1.5 * cur.mfScaleFactor
        // Search matches with epipolar restriction and triangulate
        for i in 0..<vpNeighKFs.count {
            if i > 0 && CheckNewKeyFrames() {
                return
            }

            let pKF2 = vpNeighKFs[i]

            var pCamera1 = cur.mpCamera!
            var pCamera2 = pKF2.mpCamera!

            // Check first that baseline is not too short
            var Ow2 = pKF2.GetCameraCenter()
            let vBaseline = Ow2 - Ow1
            let baseline = eigenNorm(vBaseline)

            if !mbMonocular {
                if baseline < pKF2.mb {
                    continue
                }
            } else {
                let medianDepthKF2 = pKF2.ComputeSceneMedianDepth(2)
                let ratioBaselineDepth = baseline / medianDepthKF2

                if Double(ratioBaselineDepth) < 0.01 {
                    continue
                }
            }

            // Search matches that fullfil epipolar constraint
            var vMatchedIndices: [(Int, Int)] = []
            let bCoarse = mbInertial && mpTracker!.mState == .RECENTLY_LOST && cur.GetMap()!.GetIniertialBA2()

            _ = matcher.SearchForTriangulation(cur, pKF2, &vMatchedIndices, false, bCoarse)

            var sophTcw2 = pKF2.GetPose()
            var eigTcw2 = sophTcw2.matrix3x4()
            var Rcw2 = Matrix3f(eigTcw2[0], eigTcw2[1], eigTcw2[2])
            var Rwc2 = Rcw2.transpose
            var tcw2 = sophTcw2.translation()

            let fx2 = pKF2.fx
            let fy2 = pKF2.fy
            let cx2 = pKF2.cx
            let cy2 = pKF2.cy

            // Triangulate each match
            let nmatches = vMatchedIndices.count
            for ikp in 0..<nmatches {
                let idx1 = vMatchedIndices[ikp].0
                let idx2 = vMatchedIndices[ikp].1

                let kp1: ORBKeyPoint = (cur.NLeft == -1) ? cur.mvKeysUn[idx1]
                    : (idx1 < cur.NLeft) ? cur.mvKeys[idx1]
                    : cur.mvKeysRight[idx1 - cur.NLeft]
                let kp1_pt = Point2f(kp1.x, kp1.y)
                // Two-camera keyframe: mvuRight has NLeft entries (Frame::ComputeStereoFishEyeMatches) and the
                // C++ reads mvuRight[idx1] past its end for a right keypoint; bStereo1 is false there anyway
                // (mpCamera2 set), so the port reads -1 instead of trapping.
                let kp1_ur: Float = idx1 < cur.mvuRight.count ? cur.mvuRight[idx1] : -1
                let bStereo1 = (cur.mpCamera2 == nil && kp1_ur >= 0)
                let bRight1 = (cur.NLeft == -1 || idx1 < cur.NLeft) ? false : true

                let kp2: ORBKeyPoint = (pKF2.NLeft == -1) ? pKF2.mvKeysUn[idx2]
                    : (idx2 < pKF2.NLeft) ? pKF2.mvKeys[idx2]
                    : pKF2.mvKeysRight[idx2 - pKF2.NLeft]
                let kp2_pt = Point2f(kp2.x, kp2.y)

                let kp2_ur: Float = idx2 < pKF2.mvuRight.count ? pKF2.mvuRight[idx2] : -1 // as kp1_ur
                let bStereo2 = (pKF2.mpCamera2 == nil && kp2_ur >= 0)
                let bRight2 = (pKF2.NLeft == -1 || idx2 < pKF2.NLeft) ? false : true

                if cur.mpCamera2 != nil && pKF2.mpCamera2 != nil {
                    if bRight1 && bRight2 {
                        sophTcw1 = cur.GetRightPose()
                        Ow1 = cur.GetRightCameraCenter()

                        sophTcw2 = pKF2.GetRightPose()
                        Ow2 = pKF2.GetRightCameraCenter()

                        pCamera1 = cur.mpCamera2!
                        pCamera2 = pKF2.mpCamera2!
                    } else if bRight1 && !bRight2 {
                        sophTcw1 = cur.GetRightPose()
                        Ow1 = cur.GetRightCameraCenter()

                        sophTcw2 = pKF2.GetPose()
                        Ow2 = pKF2.GetCameraCenter()

                        pCamera1 = cur.mpCamera2!
                        pCamera2 = pKF2.mpCamera!
                    } else if !bRight1 && bRight2 {
                        sophTcw1 = cur.GetPose()
                        Ow1 = cur.GetCameraCenter()

                        sophTcw2 = pKF2.GetRightPose()
                        Ow2 = pKF2.GetRightCameraCenter()

                        pCamera1 = cur.mpCamera!
                        pCamera2 = pKF2.mpCamera2!
                    } else {
                        sophTcw1 = cur.GetPose()
                        Ow1 = cur.GetCameraCenter()

                        sophTcw2 = pKF2.GetPose()
                        Ow2 = pKF2.GetCameraCenter()

                        pCamera1 = cur.mpCamera!
                        pCamera2 = pKF2.mpCamera!
                    }
                    eigTcw1 = sophTcw1.matrix3x4()
                    Rcw1 = Matrix3f(eigTcw1[0], eigTcw1[1], eigTcw1[2])
                    Rwc1 = Rcw1.transpose
                    tcw1 = sophTcw1.translation()

                    eigTcw2 = sophTcw2.matrix3x4()
                    Rcw2 = Matrix3f(eigTcw2[0], eigTcw2[1], eigTcw2[2])
                    Rwc2 = Rcw2.transpose
                    tcw2 = sophTcw2.translation()
                }

                // Check parallax between rays
                let xn1 = pCamera1.unprojectEig(kp1_pt)
                let xn2 = pCamera2.unprojectEig(kp2_pt)

                let ray1 = lieMatMul(Rwc1, xn1)
                let ray2 = lieMatMul(Rwc2, xn2)
                let cosParallaxRays = eigenDot(ray1, ray2) / (eigenNorm(ray1) * eigenNorm(ray2))

                var cosParallaxStereo = cosParallaxRays + 1
                var cosParallaxStereo1 = cosParallaxStereo
                var cosParallaxStereo2 = cosParallaxStereo

                // cos / atan2 on floats (libc++ overloads: cosf, atan2f)
                if bStereo1 {
                    cosParallaxStereo1 = cos(2 * atan2(cur.mb / 2, cur.mvDepth[idx1]))
                } else if bStereo2 {
                    cosParallaxStereo2 = cos(2 * atan2(pKF2.mb / 2, pKF2.mvDepth[idx2]))
                }

                // std::min(a, b)
                cosParallaxStereo = cosParallaxStereo2 < cosParallaxStereo1 ? cosParallaxStereo2 : cosParallaxStereo1

                var x3D = Vector3f(repeating: 0)

                var goodProj = false
                var bPointStereo = false
                if cosParallaxRays < cosParallaxStereo && cosParallaxRays > 0 &&
                    (bStereo1 || bStereo2 ||
                     (Double(cosParallaxRays) < 0.9996 && mbInertial) || (Double(cosParallaxRays) < 0.9998 && !mbInertial)) {
                    goodProj = GeometricTools.Triangulate(xn1, xn2, eigTcw1, eigTcw2, &x3D)
                    if !goodProj {
                        continue
                    }
                } else if bStereo1 && cosParallaxStereo1 < cosParallaxStereo2 {
                    bPointStereo = true
                    goodProj = cur.UnprojectStereo(idx1, &x3D)
                } else if bStereo2 && cosParallaxStereo2 < cosParallaxStereo1 {
                    bPointStereo = true
                    goodProj = pKF2.UnprojectStereo(idx2, &x3D)
                } else {
                    continue // No stereo and very low parallax
                }

                if !goodProj {
                    continue
                }

                // Check triangulation in front of cameras
                let z1 = eigenDot(Rcw1.row(2), x3D) + tcw1.z
                if z1 <= 0 {
                    continue
                }

                let z2 = eigenDot(Rcw2.row(2), x3D) + tcw2.z
                if z2 <= 0 {
                    continue
                }

                // Check reprojection error in first keyframe
                let sigmaSquare1 = cur.mvLevelSigma2[kp1.octave]
                let x1 = eigenDot(Rcw1.row(0), x3D) + tcw1.x
                let y1 = eigenDot(Rcw1.row(1), x3D) + tcw1.y
                // const float invz1 = 1.0/z1: double division rounded to float
                let invz1 = Float(1.0 / Double(z1))

                if !bStereo1 {
                    let uv1 = pCamera1.project(Vector3f(x1, y1, z1))
                    let errX1 = uv1.x - kp1.x
                    let errY1 = uv1.y - kp1.y

                    // errX1*errX1+errY1*errY1 is contracted: fma(errX1, errX1, errY1*errY1)
                    if Double((errY1 * errY1).addingProduct(errX1, errX1)) > 5.991 * Double(sigmaSquare1) {
                        continue
                    }
                } else {
                    // fx1*x1*invz1+cx1 and u1 - mbf*invz1 are contracted into fused multiply-adds
                    let u1 = cx1.addingProduct(fx1 * x1, invz1)
                    let u1_r = u1.addingProduct(-cur.mbf, invz1)
                    let v1 = cy1.addingProduct(fy1 * y1, invz1)
                    let errX1 = u1 - kp1.x
                    let errY1 = v1 - kp1.y
                    let errX1_r = u1_r - kp1_ur
                    let sum = (errY1 * errY1).addingProduct(errX1, errX1).addingProduct(errX1_r, errX1_r)
                    if Double(sum) > 7.8 * Double(sigmaSquare1) {
                        continue
                    }
                }

                // Check reprojection error in second keyframe
                let sigmaSquare2 = pKF2.mvLevelSigma2[kp2.octave]
                let x2 = eigenDot(Rcw2.row(0), x3D) + tcw2.x
                let y2 = eigenDot(Rcw2.row(1), x3D) + tcw2.y
                let invz2 = Float(1.0 / Double(z2))
                if !bStereo2 {
                    let uv2 = pCamera2.project(Vector3f(x2, y2, z2))
                    let errX2 = uv2.x - kp2.x
                    let errY2 = uv2.y - kp2.y
                    if Double((errY2 * errY2).addingProduct(errX2, errX2)) > 5.991 * Double(sigmaSquare2) {
                        continue
                    }
                } else {
                    let u2 = cx2.addingProduct(fx2 * x2, invz2)
                    // (sic) the C++ uses mpCurrentKeyFrame->mbf here
                    let u2_r = u2.addingProduct(-cur.mbf, invz2)
                    let v2 = cy2.addingProduct(fy2 * y2, invz2)
                    let errX2 = u2 - kp2.x
                    let errY2 = v2 - kp2.y
                    let errX2_r = u2_r - kp2_ur
                    let sum = (errY2 * errY2).addingProduct(errX2, errX2).addingProduct(errX2_r, errX2_r)
                    if Double(sum) > 7.8 * Double(sigmaSquare2) {
                        continue
                    }
                }

                // Check scale consistency
                let normal1 = x3D - Ow1
                let dist1 = eigenNorm(normal1)

                let normal2 = x3D - Ow2
                let dist2 = eigenNorm(normal2)

                if dist1 == 0 || dist2 == 0 {
                    continue
                }

                if mbFarPoints && (dist1 >= mThFarPoints || dist2 >= mThFarPoints) { // MODIFICATION
                    continue
                }

                let ratioDist = dist2 / dist1
                let ratioOctave = cur.mvScaleFactors[kp1.octave] / pKF2.mvScaleFactors[kp2.octave]

                if ratioDist * ratioFactor < ratioOctave || ratioDist > ratioOctave * ratioFactor {
                    continue
                }

                // Triangulation is succesfull
                let pMP = MapPoint(x3D, cur, mpAtlas.GetCurrentMap())
                _ = bPointStereo

                pMP.AddObservation(cur, idx1)
                pMP.AddObservation(pKF2, idx2)

                cur.AddMapPoint(pMP, idx1)
                pKF2.AddMapPoint(pMP, idx2)

                pMP.ComputeDistinctiveDescriptors()

                pMP.UpdateNormalAndDepth()

                mpAtlas.AddMapPoint(pMP)
                mlpRecentAddedMapPoints.append(pMP)
            }
        }
    }

    /// LocalMapping::SearchInNeighbors
    func SearchInNeighbors() {
        let cur = mpCurrentKeyFrame!
        // Retrieve neighbor keyframes
        var nn = 10
        if mbMonocular {
            nn = 30
        }
        let vpNeighKFs = cur.GetBestCovisibilityKeyFrames(nn)
        var vpTargetKFs: [KeyFrame] = []
        for pKFi in vpNeighKFs {
            if pKFi.isBad() || pKFi.mnFuseTargetForKF == cur.mnId {
                continue
            }
            vpTargetKFs.append(pKFi)
            pKFi.mnFuseTargetForKF = cur.mnId
        }

        // Add some covisible of covisible
        // Extend to some second neighbors if abort is not requested
        let imax = vpTargetKFs.count
        for i in 0..<imax {
            let vpSecondNeighKFs = vpTargetKFs[i].GetBestCovisibilityKeyFrames(20)
            for pKFi2 in vpSecondNeighKFs {
                if pKFi2.isBad() || pKFi2.mnFuseTargetForKF == cur.mnId || pKFi2.mnId == cur.mnId {
                    continue
                }
                vpTargetKFs.append(pKFi2)
                pKFi2.mnFuseTargetForKF = cur.mnId
            }
            if mbAbortBA.value {
                break
            }
        }

        // Extend to temporal neighbors
        if mbInertial {
            var pKFi = cur.mPrevKF
            while vpTargetKFs.count < 20 && pKFi != nil {
                let k = pKFi!
                if k.isBad() || k.mnFuseTargetForKF == cur.mnId {
                    pKFi = k.mPrevKF
                    continue
                }
                vpTargetKFs.append(k)
                k.mnFuseTargetForKF = cur.mnId
                pKFi = k.mPrevKF
            }
        }

        // Search matches by projection from current KF in target KFs
        let matcher = ORBmatcher()
        var vpMapPointMatches = cur.GetMapPointMatches()
        for pKFi in vpTargetKFs {
            _ = matcher.Fuse(pKFi, vpMapPointMatches)
            // C++ `matcher.Fuse(pKFi,vpMapPointMatches,true)`: the `true` lands in the third
            // parameter, th (= 1.0f), and bRight stays false (an upstream slip, kept).
            if pKFi.NLeft != -1 {
                _ = matcher.Fuse(pKFi, vpMapPointMatches, 1.0)
            }
        }

        if mbAbortBA.value {
            return
        }

        // Search matches by projection from target KFs in current KF
        var vpFuseCandidates: [MapPoint?] = []
        vpFuseCandidates.reserveCapacity(vpTargetKFs.count * vpMapPointMatches.count)

        for pKFi in vpTargetKFs {
            let vpMapPointsKFi = pKFi.GetMapPointMatches()

            for pMPopt in vpMapPointsKFi {
                guard let pMP = pMPopt else { continue }
                if pMP.isBad() || pMP.mnFuseCandidateForKF == cur.mnId {
                    continue
                }
                pMP.mnFuseCandidateForKF = cur.mnId
                vpFuseCandidates.append(pMP)
            }
        }

        _ = matcher.Fuse(cur, vpFuseCandidates)
        // (same slip as above: th = 1.0f, bRight false)
        if cur.NLeft != -1 {
            _ = matcher.Fuse(cur, vpFuseCandidates, 1.0)
        }

        // Update points
        vpMapPointMatches = cur.GetMapPointMatches()
        for i in 0..<vpMapPointMatches.count {
            if let pMP = vpMapPointMatches[i] {
                if !pMP.isBad() {
                    pMP.ComputeDistinctiveDescriptors()
                    pMP.UpdateNormalAndDepth()
                }
            }
        }

        // Update connections in covisibility graph
        cur.UpdateConnections()
    }

    /// LocalMapping::KeyFrameCulling
    func KeyFrameCulling() {
        let cur = mpCurrentKeyFrame!
        // Check redundant keyframes (only local keyframes)
        // A keyframe is considered redundant if the 90% of the MapPoints it sees, are seen
        // in at least other 3 keyframes (in the same or finer scale)
        // We only consider close stereo points
        let Nd = 21
        cur.UpdateBestCovisibles()
        let vpLocalKeyFrames = cur.GetVectorCovisibleKeyFrames()

        let redundant_th: Float
        if !mbInertial {
            redundant_th = 0.9
        } else if mbMonocular {
            redundant_th = 0.9
        } else {
            redundant_th = 0.5
        }

        let bInitImu = mpAtlas.isImuInitialized()
        var count = 0

        // Compoute last KF from optimizable window:
        var last_ID = 0
        if mbInertial {
            var count = 0
            var aux_KF = cur
            while count < Nd && aux_KF.mPrevKF != nil {
                aux_KF = aux_KF.mPrevKF!
                count += 1
            }
            last_ID = aux_KF.mnId
        }

        for pKF in vpLocalKeyFrames {
            count += 1

            if (pKF.mnId == pKF.GetMap()!.GetInitKFid()) || pKF.isBad() {
                continue
            }
            let vpMapPoints = pKF.GetMapPointMatches()

            let nObs = 3
            let thObs = nObs
            var nRedundantObservations = 0
            var nMPs = 0
            for i in 0..<vpMapPoints.count {
                if let pMP = vpMapPoints[i] {
                    if !pMP.isBad() {
                        if !mbMonocular {
                            // Two-camera keyframe: mvDepth has NLeft entries and the C++ reads past its end for
                            // i >= NLeft (undefined). The port reads 0 there, as zero-filled memory gives
                            // (known deviation 4), so the point is counted, which is what the C++ does in
                            // practice: measured in the C++ (oracle, TUM-VI room1, 60 keyframes) the garbage
                            // is NaN, 0 or within [0, mThDepth] for 80 to 99 % of these points, and every such
                            // value passes the test below. Reading -1 (skip, the port until 5 Dec 2026)
                            // made the port cull two-camera keyframes more often than the C++ (stereo TUM-VI:
                            // 53 keyframes at frame 1500 against 64 for the C++ on the same schedule).
                            let depth: Float = i < pKF.mvDepth.count ? pKF.mvDepth[i] : 0
                            if depth > pKF.mThDepth || depth < 0 {
                                continue
                            }
                        }

                        nMPs += 1
                        if pMP.Observations() > thObs {
                            // (the C++ indexes mvKeysRight with i, not i - NLeft, for i >= NLeft: the port
                            // reads the same element while i < NRight, where the C++ is defined, and the
                            // intended i - NLeft past the end, where the C++ reads garbage)
                            let scaleLevel = (pKF.NLeft == -1) ? pKF.mvKeysUn[i].octave
                                : (i < pKF.NLeft) ? pKF.mvKeys[i].octave
                                : (i < pKF.mvKeysRight.count ? pKF.mvKeysRight[i].octave
                                                             : pKF.mvKeysRight[i - pKF.NLeft].octave)
                            let observations = pMP.GetObservations()
                            var nObs = 0
                            for mit in observations {
                                let pKFi = mit.key
                                if pKFi === pKF {
                                    continue
                                }
                                let leftIndex = mit.value.0
                                let rightIndex = mit.value.1
                                var scaleLeveli = -1
                                if pKFi.NLeft == -1 {
                                    scaleLeveli = pKFi.mvKeysUn[leftIndex].octave
                                } else {
                                    if leftIndex != -1 {
                                        scaleLeveli = pKFi.mvKeys[leftIndex].octave
                                    }
                                    if rightIndex != -1 {
                                        let rightLevel = pKFi.mvKeysRight[rightIndex - pKFi.NLeft].octave
                                        scaleLeveli = (scaleLeveli == -1 || scaleLeveli > rightLevel) ? rightLevel
                                                                                                      : scaleLeveli
                                    }
                                }

                                if scaleLeveli <= scaleLevel + 1 {
                                    nObs += 1
                                    if nObs > thObs {
                                        break
                                    }
                                }
                            }
                            if nObs > thObs {
                                nRedundantObservations += 1
                            }
                        }
                    }
                }
            }

            if Float(nRedundantObservations) > redundant_th * Float(nMPs) {
                if mbInertial {
                    if mpAtlas.KeyFramesInMap() <= Nd {
                        continue
                    }

                    // C++: pKF->mnId > (mpCurrentKeyFrame->mnId - 2) in unsigned long arithmetic
                    if UInt(bitPattern: pKF.mnId) > UInt(bitPattern: cur.mnId &- 2) {
                        continue
                    }

                    if pKF.mPrevKF != nil && pKF.mNextKF != nil {
                        let t = Float(pKF.mNextKF!.mTimeStamp - pKF.mPrevKF!.mTimeStamp)

                        if (bInitImu && (pKF.mnId < last_ID) && Double(t) < 3.0) || (Double(t) < 0.5) {
                            pKF.mNextKF!.mpImuPreintegrated!.MergePrevious(pKF.mpImuPreintegrated!)
                            KeyFrame.mMutexInertialLinks.sync { // threads mode only (KeyFrame.swift)
                                pKF.mNextKF!.mPrevKF = pKF.mPrevKF
                                pKF.mPrevKF!.mNextKF = pKF.mNextKF
                                pKF.mNextKF = nil
                                pKF.mPrevKF = nil
                            }
                            pKF.SetBadFlag()
                        } else if !cur.GetMap()!.GetIniertialBA2() &&
                                    (Double(eigenNorm(pKF.GetImuPosition() - pKF.mPrevKF!.GetImuPosition())) < 0.02) &&
                                    (Double(t) < 3) {
                            pKF.mNextKF!.mpImuPreintegrated!.MergePrevious(pKF.mpImuPreintegrated!)
                            KeyFrame.mMutexInertialLinks.sync { // threads mode only (KeyFrame.swift)
                                pKF.mNextKF!.mPrevKF = pKF.mPrevKF
                                pKF.mPrevKF!.mNextKF = pKF.mNextKF
                                pKF.mNextKF = nil
                                pKF.mPrevKF = nil
                            }
                            pKF.SetBadFlag()
                        }
                    }
                } else {
                    pKF.SetBadFlag()
                }
            }
            if (count > 20 && mbAbortBA.value) || count > 100 {
                break
            }
        }
    }

    /// LocalMapping::ResetIfRequested
    func ResetIfRequested() {
        var executed_reset = false
        mMutexReset.lock()
        if mbResetRequested || mbResetRequestedActiveMap {
            // Sequential port: a pass that RunHead started is dropped with the queue.
            mnHeadStepsDone = 0
        }
        if mbResetRequested {
            executed_reset = true

            print("LM: Reseting Atlas in Local Mapping...")
            mlNewKeyFrames.removeAll()
            mlpRecentAddedMapPoints.removeAll()
            mbResetRequested = false
            mbResetRequestedActiveMap = false

            // Inertial parameters
            mTinit = 0
            mbNotBA2 = true
            mbNotBA1 = true
            mbBadImu = false

            mIdxInit = 0

            print("LM: End reseting Local Mapping...")
        }

        if mbResetRequestedActiveMap {
            executed_reset = true
            print("LM: Reseting current map in Local Mapping...")
            mlNewKeyFrames.removeAll()
            mlpRecentAddedMapPoints.removeAll()

            // Inertial parameters
            mTinit = 0
            mbNotBA2 = true
            mbNotBA1 = true
            mbBadImu = false

            mbResetRequested = false
            mbResetRequestedActiveMap = false
            print("LM: End reseting Local Mapping...")
        }
        mMutexReset.unlock()
        if executed_reset {
            print("LM: Reset free the mutex")
        }
    }

    /// LocalMapping::CheckFinish
    func CheckFinish() -> Bool {
        mMutexFinish.lock(); defer { mMutexFinish.unlock() }
        return mbFinishRequested
    }
    /// LocalMapping::SetFinish
    func SetFinish() {
        mMutexFinish.lock(); defer { mMutexFinish.unlock() }
        mbFinished = true
        mMutexStop.lock(); defer { mMutexStop.unlock() }
        mbStopped = true
    }

    /// LocalMapping::InitializeIMU(priorG, priorA, bFIBA)
    func InitializeIMU(_ priorG: Float = 1e2, _ priorA: Float = 1e6, _ bFIBA: Bool = false) {
        if mbResetRequested {
            return
        }

        let minTime: Float
        let nMinKF: Int
        if mbMonocular {
            minTime = 2.0
            nMinKF = 10
        } else {
            minTime = 1.0
            nMinKF = 10
        }

        if mpAtlas.KeyFramesInMap() < nMinKF {
            return
        }

        // Retrieve all keyframe in temporal order (oldest first)
        var vpKF: [KeyFrame] = []
        var pKF = mpCurrentKeyFrame!
        while pKF.mPrevKF != nil {
            vpKF.append(pKF)
            pKF = pKF.mPrevKF!
        }
        vpKF.append(pKF)
        vpKF.reverse()

        if vpKF.count < nMinKF {
            return
        }

        mFirstTs = vpKF[0].mTimeStamp
        if mpCurrentKeyFrame!.mTimeStamp - mFirstTs < Double(minTime) {
            return
        }

        bInitializing = true

        while CheckNewKeyFrames() {
            ProcessNewKeyFrame()
            vpKF.append(mpCurrentKeyFrame!)
        }

        let N = vpKF.count
        var cur = mpCurrentKeyFrame!

        // Compute and KF velocities mRwg estimation
        if !cur.GetMap()!.isImuInitialized() {
            var dirG = Vector3f(repeating: 0)
            for itKF in vpKF {
                if itKF.mpImuPreintegrated == nil {
                    continue
                }
                if itKF.mPrevKF == nil {
                    continue
                }

                dirG -= lieMatMul(itKF.mPrevKF!.GetImuRotation(), itKF.mpImuPreintegrated!.GetUpdatedDeltaVelocity())
                let _vel = (itKF.GetImuPosition() - itKF.mPrevKF!.GetImuPosition()) / itKF.mpImuPreintegrated!.dT
                itKF.SetVelocity(_vel)
                itKF.mPrevKF!.SetVelocity(_vel)
            }

            dirG = dirG / eigenNorm(dirG)
            let gI = Vector3f(0.0, 0.0, -1.0)
            let v = eigenCross(gI, dirG)
            let nv = eigenNorm(v)
            let cosg = eigenDot(gI, dirG)
            let ang = acos(cosg)
            let vzg = v * ang / nv
            let Rwg = Sophus.SO3f.exp(vzg).matrix()
            mRwg = Rwg.toDouble()
            mTinit = Float(cur.mTimeStamp - mFirstTs)
        } else {
            mRwg = Matrix3d.identity
            mbg = Vector3d(cur.GetGyroBias())
            mba = Vector3d(cur.GetAccBias())
        }

        mScale = 1.0

        mInitTime = mpTracker!.mLastFrame.mTimeStamp - vpKF[0].mTimeStamp

        Optimizer.InertialOptimization(mpAtlas.GetCurrentMap(), &mRwg, &mScale, &mbg, &mba, mbMonocular,
                                       &infoInertial, false, false, priorG, priorA)

        if mScale < 1e-1 {
            print("scale too small")
            bInitializing = false
            return
        }

        // Before this line we are not changing the map
        do {
            let mapUpdate = mpAtlas.GetCurrentMap().mMutexMapUpdate
            mapUpdate.lock(); defer { mapUpdate.unlock() }
            if (abs(mScale - Double(Float(1.0))) > 0.00001) || !mbMonocular {
                let Twg = Sophus.SE3f(mRwg.toFloat().transpose, Vector3f(repeating: 0))
                mpAtlas.GetCurrentMap().ApplyScaledRotation(Twg, Float(mScale), true)
                mpTracker!.UpdateFrameIMU(Float(mScale), vpKF[0].GetImuBias(), mpCurrentKeyFrame!)
            }

            // Check if initialization OK
            if !mpAtlas.isImuInitialized() {
                for i in 0..<N {
                    let pKF2 = vpKF[i]
                    pKF2.bImu = true
                }
            }
        }

        // phonevio (threads mode, PORTING.md X5; finish review 5 Dec 2026): the C++ calls this after
        // releasing the map lock while Tracking appends to its lists and replaces mLastFrame under that
        // lock; in Swift that can free the arrays and frames under this call, so the port holds the map
        // lock here (a no-op lock in the sequential mode) and reads mCurrentFrame under its own lock.
        do {
            let mapUpdate = mpAtlas.GetCurrentMap().mMutexMapUpdate
            mapUpdate.lock(); defer { mapUpdate.unlock() }
            mpTracker!.UpdateFrameIMU(1.0, vpKF[0].GetImuBias(), mpCurrentKeyFrame!)
            if !mpAtlas.isImuInitialized() {
                mpAtlas.SetImuInitialized()
                mpTracker!.t0IMU = mpTracker!.currentFrameShared().mTimeStamp
                mpCurrentKeyFrame!.bImu = true
            }
        }

        if bFIBA {
            if priorA != 0.0 {
                Optimizer.FullInertialBA(mpAtlas.GetCurrentMap(), 100, false, mpCurrentKeyFrame!.mnId, nil, true, priorG, priorA)
            } else {
                Optimizer.FullInertialBA(mpAtlas.GetCurrentMap(), 100, false, mpCurrentKeyFrame!.mnId, nil, false)
            }
        }

        Verbose.PrintMess("Global Bundle Adjustment finished\nUpdating map ...", .VERBOSITY_NORMAL)

        // Get Map Mutex (held until the function returns)
        let mapUpdate = mpAtlas.GetCurrentMap().mMutexMapUpdate
        mapUpdate.lock(); defer { mapUpdate.unlock() }

        let GBAid = mpCurrentKeyFrame!.mnId

        // Process keyframes in the queue
        while CheckNewKeyFrames() {
            ProcessNewKeyFrame()
            vpKF.append(mpCurrentKeyFrame!)
        }

        // Correct keyframes starting at map first keyframe
        var lpKFtoCheck: [KeyFrame] = mpAtlas.GetCurrentMap().mvpKeyFrameOrigins

        while !lpKFtoCheck.isEmpty {
            let pKF = lpKFtoCheck[0]
            let sChilds = pKF.GetChilds()
            let Twc = pKF.GetPoseInverse()
            for pChild in sChilds {
                if pChild.isBad() {
                    continue
                }

                if pChild.mnBAGlobalForKF != GBAid {
                    let Tchildc = pChild.GetPose() * Twc
                    pChild.mTcwGBA = Tchildc * pKF.mTcwGBA

                    let Rcor = pChild.mTcwGBA.so3().inverse() * pChild.GetPose().so3()
                    if pChild.isVelocitySet() {
                        pChild.mVwbGBA = Rcor * pChild.GetVelocity()
                    } else {
                        Verbose.PrintMess("Child velocity empty!! ", .VERBOSITY_NORMAL)
                    }

                    pChild.mBiasGBA = pChild.GetImuBias()
                    pChild.mnBAGlobalForKF = GBAid
                }
                lpKFtoCheck.append(pChild)
            }

            pKF.mTcwBefGBA = pKF.GetPose()
            pKF.SetPose(pKF.mTcwGBA)

            if pKF.bImu {
                pKF.mVwbBefGBA = pKF.GetVelocity()
                pKF.SetVelocity(pKF.mVwbGBA)
                pKF.SetNewBias(pKF.mBiasGBA)
            } else {
                print("KF \(pKF.mnId) not set to inertial!! ")
            }

            lpKFtoCheck.removeFirst()
        }

        // Correct MapPoints
        let vpMPs = mpAtlas.GetCurrentMap().GetAllMapPoints()

        for i in 0..<vpMPs.count {
            let pMP = vpMPs[i]

            if pMP.isBad() {
                continue
            }

            if pMP.mnBAGlobalForKF == GBAid {
                // If optimized by Global BA, just update
                pMP.SetWorldPos(pMP.mPosGBA)
            } else {
                // Update according to the correction of its reference keyframe
                // Crash guard (adversarial check; on in both modes): no reference keyframe left (see
                // LoopClosing.RunGlobalBundleAdjustment); the C++ has undefined behaviour there.
                guard let pRefKF = pMP.GetReferenceKeyFrame() else { continue }

                if pRefKF.mnBAGlobalForKF != GBAid {
                    continue
                }

                // Map to non-corrected camera
                let Xc = pRefKF.mTcwBefGBA * pMP.GetWorldPos()

                // Backproject using corrected camera
                pMP.SetWorldPos(pRefKF.GetPoseInverse() * Xc)
            }
        }

        Verbose.PrintMess("Map updated!", .VERBOSITY_NORMAL)

        mnKFs = vpKF.count
        mIdxInit += 1

        for lit in mlNewKeyFrames {
            lit.SetBadFlag()
        }
        mlNewKeyFrames.removeAll()

        mpTracker!.mState = .OK
        bInitializing = false

        cur = mpCurrentKeyFrame!
        cur.GetMap()!.IncreaseChangeIndex()

        return
    }

    /// LocalMapping::ScaleRefinement
    func ScaleRefinement() {
        // Minimum number of keyframes to compute a solution
        // Minimum time (seconds) between first and last keyframe to compute a solution. Make the difference between monocular and stereo
        if mbResetRequested {
            return
        }

        // Retrieve all keyframes in temporal order
        var vpKF: [KeyFrame] = []
        var pKF = mpCurrentKeyFrame!
        while pKF.mPrevKF != nil {
            vpKF.append(pKF)
            pKF = pKF.mPrevKF!
        }
        vpKF.append(pKF)
        vpKF.reverse()

        while CheckNewKeyFrames() {
            ProcessNewKeyFrame()
            vpKF.append(mpCurrentKeyFrame!)
        }

        mRwg = Matrix3d.identity
        mScale = 1.0

        Optimizer.InertialOptimization(mpAtlas.GetCurrentMap(), &mRwg, &mScale)

        if mScale < 1e-1 { // 1e-1
            print("scale too small")
            bInitializing = false
            return
        }

        // Before this line we are not changing the map
        let mapUpdate = mpAtlas.GetCurrentMap().mMutexMapUpdate
        mapUpdate.lock(); defer { mapUpdate.unlock() }
        if (abs(mScale - 1.0) > 0.002) || !mbMonocular {
            let Tgw = Sophus.SE3f(mRwg.toFloat().transpose, Vector3f(repeating: 0))
            mpAtlas.GetCurrentMap().ApplyScaledRotation(Tgw, Float(mScale), true)
            mpTracker!.UpdateFrameIMU(Float(mScale), mpCurrentKeyFrame!.GetImuBias(), mpCurrentKeyFrame!)
        }

        for lit in mlNewKeyFrames {
            lit.SetBadFlag()
        }
        mlNewKeyFrames.removeAll()

        // To perform pose-inertial opt w.r.t. last keyframe
        mpCurrentKeyFrame!.GetMap()!.IncreaseChangeIndex()

        return
    }
}
