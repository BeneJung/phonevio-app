//
//  ORBLoopClosing.swift (LoopClosing.swift until 5 Dec 2026: renamed because the app has its own Odometry/LoopClosing.swift and one module cannot hold two files of one name)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's LoopClosing (src/LoopClosing.cc, include/LoopClosing.h, commit
//  4452a3c): Run (one sequential pass, see below), InsertKeyFrame, CheckNewKeyFrames,
//  NewDetectCommonRegions, DetectAndReffineSim3FromLastKF, DetectCommonRegionsFromBoW,
//  DetectCommonRegionsFromLastKF, FindMatchesByProjection, both SearchAndFuse overloads,
//  CorrectLoop, MergeLocal, MergeLocal2, CheckObservations, RequestReset / RequestResetActiveMap /
//  ResetIfRequested, RunGlobalBundleAdjustment, RequestFinish / isFinished, isRunningGBA /
//  isFinishedGBA, CheckFinish / SetFinish.
//  Changes:
//  - Sequential threads (PORTING.md, the default): Run() repeats the body of the C++ while(1) loop
//    (runIteration) while keyframes are queued (a `continue` of the C++ loop goes to the next queued
//    keyframe without ResetIfRequested, as in the C++), then returns. The Global BA thread of
//    CorrectLoop / MergeLocal runs inline: RunGlobalBundleAdjustment is called directly, so
//    isRunningGBA() is false afterwards and mbStopGBA is never set while it runs. Waits for
//    LocalMapping (`while(!mpLocalMapper->isStopped())`) return at once (the mapper is idle when
//    LoopClosing runs). Requests to reset act at once.
//  - Threads mode (E9, OrbSlamOptions.threads, cppThreadsActive): RunThread() is the C++ Run loop
//    (mbFinished = false, ResetIfRequested, CheckFinish, usleep(5000), SetFinish). Every
//    unique_lock of the C++ is written where the C++ has it (mMutexLoopQueue, mMutexReset,
//    mMutexFinish, mMutexGBA, and Map::mMutexMapUpdate in CorrectLoop / MergeLocal / MergeLocal2 /
//    SearchAndFuse / RunGlobalBundleAdjustment); a CppMutex does nothing in the sequential mode.
//    The Global BA after a loop or merge runs on mpThreadGBA (CppThread); the C++ detach of a
//    running one (`mpThreadGBA->detach(); delete mpThreadGBA`) drops the reference after mbStopGBA
//    is set (DetachGBAThread); the waits for the mapper (usleep(1000) loops) poll isStopped() /
//    isFinished(); RequestReset / RequestResetActiveMap wait for the loop thread to act (usleep
//    5000 / 3000). As in the C++, mbStopGBA, mbRunningGBA, mnFullBAIdx ... are plain members read
//    and written across threads (a documented race of the C++, PORTING.md X5). The C++ runs its
//    threads on a big stack (orbslam3_stack::run); CppThread has 8 MB.
//  - E10 (OrbSlamOptions.registerTimes, the C++ REGISTER_TIMES): the statistics vectors of the
//    skeleton are filled at the places of the C++ (Run, NewDetectCommonRegions, CorrectLoop,
//    MergeLocal, RunGlobalBundleAdjustment); nothing else changes.
//  - E8 (several sessions in one atlas): the C++ needs nothing here; a merge into the map of a
//    loaded session is the ordinary MergeLocal / MergeLocal2 (the maps of other sessions are
//    reached through mpMergeMatchedKF->GetMap()).
//  - KeyFrameAndPose (std::map<KeyFrame*, g2o::Sim3>) is RefMap<KeyFrame, g2o.Sim3>;
//    std::set<KeyFrame*> / std::set<MapPoint*> / map<KeyFrame*, set<KeyFrame*>> are RefSet /
//    RefMap ordered by mnId (C++: by address, PORTING.md). std::list mlpLoopKeyFrameQueue is an
//    array. mbStopGBA is a BoolRef (passed as the GBA's stop flag).
//  - The old loop detector (ConsistentGroup, mvConsistentGroups, mvpEnoughConsistentCandidates),
//    the viewer, the statistics vectors vdPR_* / vnPR_TypeRecogn and the debug output folders are
//    left out. mbFinished is not touched by the sequential Run (no thread to finish). Where the C++ passes a member by reference to a member function
//    (mvpLoopMPs, mg2oLoopSlw ...), a local copy is passed and written back (Swift exclusivity).
//  - DetectCommonRegionsFromBoW: the vnStage / vnMatchesStage bookkeeping and the min / max
//    coordinate loop never reach a result and are left out.
//  - Sophus::Sim3f::setScale (not in Sophus.swift) is a private helper of this file.
//  - MergeLocal's inertial branch is translated as written, including the C++'s own slips
//    (pKFi = mpCurrentKF->mPrevKF / mNextKF; a null dereference or an endless loop if those
//    pointers are set). MergeLocal is only called for non-IMU sensors, whose maps are not
//    inertial, so the branch is not reached.
//  - Run() also returns when mbActiveLC is false (place recognition off, `loopClosing: 0`): the
//    keyframes stay queued, as in the C++, whose thread spins over them.
//  - mnFullBAIdx keeps the C++ type bool (`++` sets it to true).
//  - Port guard (README.md, "Guards"): in
//    RunGlobalBundleAdjustment a map point that is not bad but has no reference keyframe (no
//    observation left, nObs counted twice by CorrectLoop's loop fusion) is skipped; the C++ reads
//    from an empty observation map there (undefined behaviour). Acts only where the C++ is undefined.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Sophus: MIT licence, Copyright (C) 2011 Hauke Strasdat.
//

import Foundation
import simd

final class LoopClosing {
    // MARK: Extensions (PORTING.md part "Extensions"; skeleton)
    /// std::mutex members (E9; lock only in threads mode)
    let mMutexReset = CppMutex()
    let mMutexFinish = CppMutex()
    let mMutexLoopQueue = CppMutex()
    let mMutexGBA = CppMutex()
    /// std::thread* mpThreadGBA (E9: the global BA after a loop or merge runs on its own thread)
    var mpThreadGBA: CppThread?
    // REGISTER_TIMES (E10; filled only with OrbSlamOptions.registerTimes)
    var vdDataQuery_ms: [Double] = []
    var vdEstSim3_ms: [Double] = []
    var vdPRTotal_ms: [Double] = []
    var vdMergeMaps_ms: [Double] = []
    var vdWeldingBA_ms: [Double] = []
    var vdMergeOptEss_ms: [Double] = []
    var vdMergeTotal_ms: [Double] = []
    var vnMergeKFs: [Int] = []
    var vnMergeMPs: [Int] = []
    var nMerges: Int = 0
    var vdLoopFusion_ms: [Double] = []
    var vdLoopOptEss_ms: [Double] = []
    var vdLoopTotal_ms: [Double] = []
    var vnLoopKFs: [Int] = []
    var nLoop: Int = 0
    var vdGBA_ms: [Double] = []
    var vdUpdateMap_ms: [Double] = []
    var vdFGBATotal_ms: [Double] = []
    var vnGBAKFs: [Int] = []
    var vnGBAMPs: [Int] = []
    var nFGBA_exec: Int = 0
    var nFGBA_abort: Int = 0

    /// typedef map<KeyFrame*, g2o::Sim3> KeyFrameAndPose
    typealias KeyFrameAndPose = RefMap<KeyFrame, g2o.Sim3>

    var mbResetRequested = false
    var mbResetActiveMapRequested = false
    var mpMapToReset: Map?

    var mbFinishRequested = false
    var mbFinished = true

    var mpAtlas: Atlas
    var mpTracker: Tracking?
    var mpKeyFrameDB: KeyFrameDatabase
    var mpORBVocabulary: ORBVocabulary
    var mpLocalMapper: LocalMapping?

    var mlpLoopKeyFrameQueue: [KeyFrame] = []

    // Loop detector parameters
    var mnCovisibilityConsistencyTh: Float = 3

    // Loop detector variables
    var mpCurrentKF: KeyFrame?
    var mpLastCurrentKF: KeyFrame?
    var mpMatchedKF: KeyFrame?
    var mvpCurrentConnectedKFs: [KeyFrame] = []
    var mvpCurrentMatchedPoints: [MapPoint?] = []
    var mvpLoopMapPoints: [MapPoint?] = []
    var mg2oScw = g2o.Sim3()

    // Variables related to Place Recognition
    var mpLastMap: Map?

    var mbLoopDetected = false
    var mnLoopNumCoincidences: Int = 0
    var mnLoopNumNotFound: Int = 0
    var mpLoopLastCurrentKF: KeyFrame?
    var mg2oLoopSlw = g2o.Sim3()
    var mg2oLoopScw = g2o.Sim3()
    var mpLoopMatchedKF: KeyFrame?
    var mvpLoopMPs: [MapPoint?] = []
    var mvpLoopMatchedMPs: [MapPoint?] = []

    var mbMergeDetected = false
    var mnMergeNumCoincidences: Int = 0
    var mnMergeNumNotFound: Int = 0
    var mpMergeLastCurrentKF: KeyFrame?
    var mg2oMergeSlw = g2o.Sim3()
    var mg2oMergeSmw = g2o.Sim3()
    var mg2oMergeScw = g2o.Sim3()
    var mpMergeMatchedKF: KeyFrame?
    var mvpMergeMPs: [MapPoint?] = []
    var mvpMergeMatchedMPs: [MapPoint?] = []
    var mvpMergeConnectedKFs: [KeyFrame] = []

    var mSold_new = g2o.Sim3()

    var mLastLoopKFid: Int = 0

    // Variables related to Global Bundle Adjustment
    var mbRunningGBA = false
    var mbFinishedGBA = true
    /// &mbStopGBA is the GBA's stop flag.
    let mbStopGBA = BoolRef(false)

    // Fix scale in the stereo/RGB-D case
    var mbFixScale: Bool
    /// `bool mnFullBAIdx` in the C++ header: its `++` sets it to true.
    var mnFullBAIdx: Bool = false
    var mnNumCorrection: Int = 0
    var mnCorrectionGBA: Int = 0

    // To (de)activate LC
    var mbActiveLC: Bool = true


    /// LoopClosing::LoopClosing(pAtlas, pDB, pVoc, bFixScale, bActiveLC)
    init(_ pAtlas: Atlas, _ pDB: KeyFrameDatabase, _ pVoc: ORBVocabulary, _ bFixScale: Bool, _ bActiveLC: Bool) {
        mpAtlas = pAtlas
        mpKeyFrameDB = pDB
        mpORBVocabulary = pVoc
        mbFixScale = bFixScale
        mbActiveLC = bActiveLC
        // mbResetRequested(false), mbResetActiveMapRequested(false), mbFinishRequested(false),
        // mbFinished(true), mpMatchedKF(NULL), mLastLoopKFid(0), mbRunningGBA(false),
        // mbFinishedGBA(true), mbStopGBA(false), mnFullBAIdx(0), mnLoopNumCoincidences(0),
        // mnMergeNumCoincidences(0), mbLoopDetected(false), mbMergeDetected(false),
        // mnLoopNumNotFound(0), mnMergeNumNotFound(0): the member initialisers above.
        mnCovisibilityConsistencyTh = 3
        mpLastCurrentKF = nil
        mnNumCorrection = 0
        mnCorrectionGBA = 0
    }

    func SetTracker(_ pTracker: Tracking) { mpTracker = pTracker }
    func SetLocalMapper(_ pLocalMapper: LocalMapping) { mpLocalMapper = pLocalMapper }

    /// mpTracker->mSensor==System::IMU_MONOCULAR || IMU_STEREO || IMU_RGBD
    private var mbImuSensor: Bool {
        let s = mpTracker!.mSensor
        return s == System.eSensor.IMU_MONOCULAR.rawValue || s == System.eSensor.IMU_STEREO.rawValue
            || s == System.eSensor.IMU_RGBD.rawValue
    }

    /// LoopClosing::Run(): one sequential pass. The body of the C++ `while(1)` loop runs while
    /// keyframes are queued (header). `continue` of the C++ (merge scale abort) skips
    /// `mpLastCurrentKF = mpCurrentKF` and ResetIfRequested.
    func Run() {
        while true {
            // `continue` of the C++ loop: next queued keyframe, without ResetIfRequested
            if runIteration() { continue }

            ResetIfRequested()

            // C++: CheckFinish() -> break; usleep(5000). Sequential: leave when nothing is queued, or
            // when place recognition is off (mbActiveLC false: NewDetectCommonRegions leaves the
            // queue as it is, the C++ thread spins until it finishes; here that would never end).
            if !CheckNewKeyFrames() || !mbActiveLC { break }
        }
    }

    /// LoopClosing::Run as the C++ thread runs it (E9, OrbSlamOptions.threads): the endless loop,
    /// `mbFinished = false` at the start, ResetIfRequested, CheckFinish, usleep(5000), SetFinish at
    /// the end. System starts it on a CppThread. The sequential Run() stays the default.
    func RunThread() {
        mbFinished = false

        while true {
            if runIteration() { continue }

            ResetIfRequested()

            if CheckFinish() {
                break
            }

            cppUsleep(5000)
        }

        SetFinish()
    }

    /// The body of the C++ `while(1)` loop of Run() up to ResetIfRequested (shared by Run and
    /// RunThread). Returns true where the C++ does `continue` (merge scale abort).
    private func runIteration() -> Bool {
        let reg = OrbSlamOptions.current.registerTimes
        //NEW LOOP AND MERGE DETECTION ALGORITHM
        //----------------------------
        if CheckNewKeyFrames() {
            if let pLast = mpLastCurrentKF {
                pLast.mvpLoopCandKFs.removeAll()
                pLast.mvpMergeCandKFs.removeAll()
            }

            let time_StartPR: UInt64 = reg ? cppSteadyNow() : 0

            let bFindedRegion = NewDetectCommonRegions()

            if reg {
                cppTimingAppend(cppDurationMs(time_StartPR, cppSteadyNow())) { vdPRTotal_ms.append($0) }
            }

            if bFindedRegion {
                let pCurrentKF = mpCurrentKF!
                if mbMergeDetected {
                    if mbImuSensor && !pCurrentKF.GetMap()!.isImuInitialized() {
                        print("IMU is not initilized, merge is aborted")
                    } else {
                        let mTmw = mpMergeMatchedKF!.GetPose().toDouble()
                        let gSmw2 = g2o.Sim3(mTmw.unit_quaternion(), mTmw.translation(), 1.0)
                        let mTcw = pCurrentKF.GetPose().toDouble()
                        let gScw1 = g2o.Sim3(mTcw.unit_quaternion(), mTcw.translation(), 1.0)
                        let gSw2c = mg2oMergeSlw.inverse()
                        // g2o::Sim3 gSw1m = mg2oMergeSlw; (unused)

                        mSold_new = (gSw2c * gScw1)

                        if pCurrentKF.GetMap()!.IsInertial() && mpMergeMatchedKF!.GetMap()!.IsInertial() {
                            print("Merge check transformation with IMU")
                            if mSold_new.scale() < 0.90 || mSold_new.scale() > 1.1 {
                                mpMergeLastCurrentKF!.SetErase()
                                mpMergeMatchedKF!.SetErase()
                                mnMergeNumCoincidences = 0
                                mvpMergeMatchedMPs.removeAll()
                                mvpMergeMPs.removeAll()
                                mnMergeNumNotFound = 0
                                mbMergeDetected = false
                                Verbose.PrintMess("scale bad estimated. Abort merging", .VERBOSITY_NORMAL)
                                return true
                            }
                            // If inertial, force only yaw
                            if mbImuSensor && pCurrentKF.GetMap()!.GetIniertialBA1() {
                                var phi = LogSO3(mSold_new.rotation().toRotationMatrix())
                                phi.x = 0
                                phi.y = 0
                                mSold_new = g2o.Sim3(ExpSO3(phi), mSold_new.translation(), 1.0)
                            }
                        }

                        mg2oMergeSmw = gSmw2 * gSw2c * gScw1

                        mg2oMergeScw = mg2oMergeSlw

                        Verbose.PrintMess("*Merge detected", .VERBOSITY_QUIET)

                        let time_StartMerge: UInt64 = reg ? cppSteadyNow() : 0
                        if reg {
                            nMerges += 1
                        }
                        if mbImuSensor {
                            MergeLocal2()
                        } else {
                            MergeLocal()
                        }
                        if reg {
                            cppTimingAppend(cppDurationMs(time_StartMerge, cppSteadyNow())) { vdMergeTotal_ms.append($0) }
                        }

                        Verbose.PrintMess("Merge finished!", .VERBOSITY_QUIET)
                    }

                    // Reset all variables
                    mpMergeLastCurrentKF!.SetErase()
                    mpMergeMatchedKF!.SetErase()
                    mnMergeNumCoincidences = 0
                    mvpMergeMatchedMPs.removeAll()
                    mvpMergeMPs.removeAll()
                    mnMergeNumNotFound = 0
                    mbMergeDetected = false

                    if mbLoopDetected {
                        // Reset Loop variables
                        mpLoopLastCurrentKF!.SetErase()
                        mpLoopMatchedKF!.SetErase()
                        mnLoopNumCoincidences = 0
                        mvpLoopMatchedMPs.removeAll()
                        mvpLoopMPs.removeAll()
                        mnLoopNumNotFound = 0
                        mbLoopDetected = false
                    }
                }

                if mbLoopDetected {
                    var bGoodLoop = true

                    Verbose.PrintMess("*Loop detected", .VERBOSITY_QUIET)

                    mg2oLoopScw = mg2oLoopSlw //*mvg2oSim3LoopTcw[nCurrentIndex];
                    if pCurrentKF.GetMap()!.IsInertial() {
                        let Twc = pCurrentKF.GetPoseInverse().toDouble()
                        let g2oTwc = g2o.Sim3(Twc.unit_quaternion(), Twc.translation(), 1.0)
                        var g2oSww_new = g2oTwc * mg2oLoopScw

                        var phi = LogSO3(g2oSww_new.rotation().toRotationMatrix())
                        // cout << "phi = " << phi.transpose() << endl;
                        print("phi = " + String(format: "%g %g %g", phi.x, phi.y, phi.z))
                        // 0.008f, 0.349f are floats promoted to double
                        if abs(phi.x) < Double(Float(0.008)) && abs(phi.y) < Double(Float(0.008))
                            && abs(phi.z) < Double(Float(0.349)) {
                            if pCurrentKF.GetMap()!.IsInertial() {
                                // If inertial, force only yaw
                                if mbImuSensor && pCurrentKF.GetMap()!.GetIniertialBA2() {
                                    phi.x = 0
                                    phi.y = 0
                                    g2oSww_new = g2o.Sim3(ExpSO3(phi), g2oSww_new.translation(), 1.0)
                                    mg2oLoopScw = g2oTwc.inverse() * g2oSww_new
                                }
                            }
                        } else {
                            print("BAD LOOP!!!")
                            bGoodLoop = false
                        }
                    }

                    if bGoodLoop {
                        mvpLoopMapPoints = mvpLoopMPs

                        let time_StartLoop: UInt64 = reg ? cppSteadyNow() : 0
                        if reg {
                            nLoop += 1
                        }
                        CorrectLoop()
                        if reg {
                            cppTimingAppend(cppDurationMs(time_StartLoop, cppSteadyNow())) { vdLoopTotal_ms.append($0) }
                        }

                        mnNumCorrection += 1
                    }

                    // Reset all variables
                    mpLoopLastCurrentKF!.SetErase()
                    mpLoopMatchedKF!.SetErase()
                    mnLoopNumCoincidences = 0
                    mvpLoopMatchedMPs.removeAll()
                    mvpLoopMPs.removeAll()
                    mnLoopNumNotFound = 0
                    mbLoopDetected = false
                }
            }
            mpLastCurrentKF = mpCurrentKF
        }
        return false
    }

    /// LoopClosing::InsertKeyFrame(pKF)
    func InsertKeyFrame(_ pKF: KeyFrame) {
        mMutexLoopQueue.lock()
        defer { mMutexLoopQueue.unlock() }
        if pKF.mnId != 0 {
            mlpLoopKeyFrameQueue.append(pKF)
        }
    }

    /// LoopClosing::RequestReset(): the reset acts at once (it is the loop closer's own
    /// ResetIfRequested, which the C++ waits for).
    func RequestReset() {
        mMutexReset.lock()
        mbResetRequested = true
        mMutexReset.unlock()

        if !cppThreadsActive {
            ResetIfRequested()
            return
        }

        // Threads (E9): wait until the loop closer's thread has done it.
        while true {
            mMutexReset.lock()
            let bPending = mbResetRequested
            mMutexReset.unlock()
            if !bPending {
                break
            }
            cppUsleep(5000)
        }
    }

    /// LoopClosing::RequestResetActiveMap(pMap): acts at once.
    func RequestResetActiveMap(_ pMap: Map) {
        mMutexReset.lock()
        mbResetActiveMapRequested = true
        mpMapToReset = pMap
        mMutexReset.unlock()

        if !cppThreadsActive {
            ResetIfRequested()
            return
        }

        // Threads (E9): wait until the loop closer's thread has done it.
        while true {
            mMutexReset.lock()
            let bPending = mbResetActiveMapRequested
            mMutexReset.unlock()
            if !bPending {
                break
            }
            cppUsleep(3000)
        }
    }

    /// LoopClosing::ResetIfRequested()
    func ResetIfRequested() {
        mMutexReset.lock()
        defer { mMutexReset.unlock() }
        if mbResetRequested {
            print("Loop closer reset requested...")
            mlpLoopKeyFrameQueue.removeAll()
            mLastLoopKFid = 0 //TODO old variable, it is not use in the new algorithm
            mbResetRequested = false
            mbResetActiveMapRequested = false
        } else if mbResetActiveMapRequested {
            var i = 0
            while i < mlpLoopKeyFrameQueue.count {
                let pKFi = mlpLoopKeyFrameQueue[i]
                if pKFi.GetMap() === mpMapToReset {
                    mlpLoopKeyFrameQueue.remove(at: i)
                } else {
                    i += 1
                }
            }

            mLastLoopKFid = mpAtlas.GetLastInitKFid() //TODO old variable, it is not use in the new algorithm
            mbResetActiveMapRequested = false
        }
    }

    /// LoopClosing::RunGlobalBundleAdjustment(pActiveMap, nLoopKF): runs inline (header), or on
    /// mpThreadGBA in threads mode (LaunchGBA).
    func RunGlobalBundleAdjustment(_ pActiveMap: Map, _ nLoopKF: Int) {
        Verbose.PrintMess("Starting Global Bundle Adjustment", .VERBOSITY_NORMAL)

        let reg = OrbSlamOptions.current.registerTimes
        let time_StartFGBA: UInt64 = reg ? cppSteadyNow() : 0
        if reg {
            nFGBA_exec += 1

            cppTimingAppend(pActiveMap.GetAllKeyFrames().count) { vnGBAKFs.append($0) }
            cppTimingAppend(pActiveMap.GetAllMapPoints().count) { vnGBAMPs.append($0) }
        }

        let bImuInit = pActiveMap.isImuInitialized()

        if !bImuInit {
            Optimizer.GlobalBundleAdjustemnt(pActiveMap, 10, mbStopGBA, nLoopKF, false)
        } else {
            Optimizer.FullInertialBA(pActiveMap, 7, false, nLoopKF, mbStopGBA)
        }

        var time_EndGBA: UInt64 = 0
        if reg {
            time_EndGBA = cppSteadyNow()

            cppTimingAppend(cppDurationMs(time_StartFGBA, time_EndGBA)) { vdGBA_ms.append($0) }

            if mbStopGBA.value {
                nFGBA_abort += 1
            }
        }

        let idx = mnFullBAIdx
        // Optimizer::GlobalBundleAdjustemnt(mpMap,10,&mbStopGBA,nLoopKF,false);

        // Update all MapPoints and KeyFrames
        // Local Mapping was active during BA, that means that there might be new keyframes
        // not included in the Global BA and they are not consistent with the updated map.
        // We need to propagate the correction through the spanning tree
        do {
            mMutexGBA.lock()
            defer { mMutexGBA.unlock() }
            if idx != mnFullBAIdx {
                return
            }

            if !bImuInit && pActiveMap.isImuInitialized() {
                return
            }

            if !mbStopGBA.value {
                Verbose.PrintMess("Global Bundle Adjustment finished", .VERBOSITY_NORMAL)
                Verbose.PrintMess("Updating map ...", .VERBOSITY_NORMAL)

                mpLocalMapper!.RequestStop()
                // Wait until Local Mapping has effectively stopped:
                // while(!isStopped() && !isFinished()) usleep(1000); sequential: returns at once.
                if cppThreadsActive {
                    while !mpLocalMapper!.isStopped() && !mpLocalMapper!.isFinished() {
                        cppUsleep(1000)
                    }
                }

                // Get Map Mutex
                pActiveMap.mMutexMapUpdate.lock()
                defer { pActiveMap.mMutexMapUpdate.unlock() }

                // Correct keyframes starting at map first keyframe
                // list<KeyFrame*> lpKFtoCheck: an array with a head index (push_back / pop_front).
                var lpKFtoCheck: [KeyFrame] = pActiveMap.mvpKeyFrameOrigins
                var head = 0

                while head < lpKFtoCheck.count {
                    let pKF = lpKFtoCheck[head]
                    let sChilds = pKF.GetChilds()
                    let Twc = pKF.GetPoseInverse()
                    for pChild in sChilds {
                        if pChild.isBad() {
                            continue
                        }

                        if pChild.mnBAGlobalForKF != nLoopKF {
                            let Tchildc = pChild.GetPose() * Twc
                            pChild.mTcwGBA = Tchildc * pKF.mTcwGBA //*Tcorc*pKF->mTcwGBA;

                            let Rcor = pChild.mTcwGBA.so3().inverse() * pChild.GetPose().so3()
                            if pChild.isVelocitySet() {
                                pChild.mVwbGBA = Rcor * pChild.GetVelocity()
                            } else {
                                Verbose.PrintMess("Child velocity empty!! ", .VERBOSITY_NORMAL)
                            }

                            pChild.mBiasGBA = pChild.GetImuBias()

                            pChild.mnBAGlobalForKF = nLoopKF
                        }
                        lpKFtoCheck.append(pChild)
                    }

                    pKF.mTcwBefGBA = pKF.GetPose()
                    pKF.SetPose(pKF.mTcwGBA)

                    if pKF.bImu {
                        pKF.mVwbBefGBA = pKF.GetVelocity()
                        pKF.SetVelocity(pKF.mVwbGBA)
                        pKF.SetNewBias(pKF.mBiasGBA)
                    }

                    head += 1
                }

                // Correct MapPoints
                let vpMPs = pActiveMap.GetAllMapPoints()

                for i in 0..<vpMPs.count {
                    let pMP = vpMPs[i]

                    if pMP.isBad() {
                        continue
                    }

                    if pMP.mnBAGlobalForKF == nLoopKF {
                        // If optimized by Global BA, just update
                        pMP.SetWorldPos(pMP.mPosGBA)
                    } else {
                        // Update according to the correction of its reference keyframe
                        // Port guard (file header): a point that is not bad but has no observation
                        // left (nObs counted twice when CorrectLoop's loop fusion re-adds a point the current
                        // keyframe already observes) has no reference keyframe; the C++ reads one from an
                        // empty observation map (undefined behaviour) and the port would trap.
                        guard let pRefKF = pMP.GetReferenceKeyFrame() else { continue }

                        if pRefKF.mnBAGlobalForKF != nLoopKF {
                            continue
                        }

                        // Map to non-corrected camera
                        let Xc = pRefKF.mTcwBefGBA * pMP.GetWorldPos()

                        // Backproject using corrected camera
                        pMP.SetWorldPos(pRefKF.GetPoseInverse() * Xc)
                    }
                }

                pActiveMap.InformNewBigChange()
                pActiveMap.IncreaseChangeIndex()

                // TODO Check this update
                // mpTracker->UpdateFrameIMU(1.0f, mpTracker->GetLastKeyFrame()->GetImuBias(), mpTracker->GetLastKeyFrame());

                mpLocalMapper!.Release()

                if reg {
                    let time_EndUpdateMap = cppSteadyNow()

                    cppTimingAppend(cppDurationMs(time_EndGBA, time_EndUpdateMap)) { vdUpdateMap_ms.append($0) }

                    cppTimingAppend(cppDurationMs(time_StartFGBA, time_EndUpdateMap)) { vdFGBATotal_ms.append($0) }
                }
                Verbose.PrintMess("Map updated!", .VERBOSITY_NORMAL)
            }

            mbFinishedGBA = true
            mbRunningGBA = false
        }
    }

    func isRunningGBA() -> Bool {
        mMutexGBA.lock()
        defer { mMutexGBA.unlock() }
        return mbRunningGBA
    }
    func isFinishedGBA() -> Bool {
        mMutexGBA.lock()
        defer { mMutexGBA.unlock() }
        return mbFinishedGBA
    }
    func RequestFinish() {
        mMutexFinish.lock()
        defer { mMutexFinish.unlock() }
        mbFinishRequested = true
    }
    func isFinished() -> Bool {
        mMutexFinish.lock()
        defer { mMutexFinish.unlock() }
        return mbFinished
    }

    // Protected in C++.
    func CheckNewKeyFrames() -> Bool {
        mMutexLoopQueue.lock()
        defer { mMutexLoopQueue.unlock() }
        return !mlpLoopKeyFrameQueue.isEmpty
    }

    /// while(!mpLocalMapper->isStopped()) usleep(1000): the wait of the C++ for the mapper's thread.
    /// Sequential: returns at once (the mapper is idle when LoopClosing runs).
    private func WaitForLocalMapperStopped() {
        if cppThreadsActive {
            while !mpLocalMapper!.isStopped() {
                cppUsleep(1000)
            }
        }
    }

    /// The E9 detach of a running GBA thread (`mpThreadGBA->detach(); delete mpThreadGBA`): the
    /// port drops its reference; the thread ends on its own (its closure keeps the objects alive).
    private func DetachGBAThread() {
        if mpThreadGBA != nil {
            mpThreadGBA = nil
        }
    }

    /// `mpThreadGBA = new thread(RunGlobalBundleAdjustment(pMap, nKF))`. Sequential: runs inline.
    func LaunchGBA(_ pMap: Map, _ nKF: Int) {
        if cppThreadsActive {
            mpThreadGBA = CppThread(name: "LoopClosing.GBA") { [self] in
                RunGlobalBundleAdjustment(pMap, nKF)
            }
        } else {
            RunGlobalBundleAdjustment(pMap, nKF)
        }
    }

    /// LoopClosing::NewDetectCommonRegions()
    func NewDetectCommonRegions() -> Bool {
        // To deactivate placerecognition. No loopclosing nor merging will be performed
        if !mbActiveLC {
            return false
        }

        do {
            mMutexLoopQueue.lock()
            defer { mMutexLoopQueue.unlock() }
            mpCurrentKF = mlpLoopKeyFrameQueue.removeFirst()
            // Avoid that a keyframe can be erased while it is being process by this thread
            mpCurrentKF!.SetNotErase()
            mpCurrentKF!.mbCurrentPlaceRecognition = true

            mpLastMap = mpCurrentKF!.GetMap()
        }
        let pCurrentKF = mpCurrentKF!
        let pLastMap = mpLastMap!

        if pLastMap.IsInertial() && !pLastMap.GetIniertialBA2() {
            mpKeyFrameDB.add(pCurrentKF)
            pCurrentKF.SetErase()
            return false
        }

        if mpTracker!.mSensor == System.eSensor.STEREO.rawValue && pLastMap.GetAllKeyFrames().count < 5 { //12
            mpKeyFrameDB.add(pCurrentKF)
            pCurrentKF.SetErase()
            return false
        }

        if pLastMap.GetAllKeyFrames().count < 12 {
            mpKeyFrameDB.add(pCurrentKF)
            pCurrentKF.SetErase()
            return false
        }


        //Check the last candidates with geometric validation
        // Loop candidates
        var bLoopDetectedInKF = false

        let reg = OrbSlamOptions.current.registerTimes
        let time_StartEstSim3_1: UInt64 = reg ? cppSteadyNow() : 0

        if mnLoopNumCoincidences > 0 {
            // Find from the last KF candidates
            let mTcl = (pCurrentKF.GetPose() * mpLoopLastCurrentKF!.GetPoseInverse()).toDouble()
            let gScl = g2o.Sim3(mTcl.unit_quaternion(), mTcl.translation(), 1.0)
            var gScw = gScl * mg2oLoopSlw
            var numProjMatches = 0
            var vpMatchedMPs: [MapPoint?] = []
            // mvpLoopMPs is a reference parameter of the C++ call: a local copy, written back.
            var vpLoopMPs = mvpLoopMPs
            let bCommonRegion = DetectAndReffineSim3FromLastKF(pCurrentKF, mpLoopMatchedKF!, &gScw, &numProjMatches,
                                                               &vpLoopMPs, &vpMatchedMPs)
            mvpLoopMPs = vpLoopMPs
            if bCommonRegion {
                bLoopDetectedInKF = true

                mnLoopNumCoincidences += 1
                mpLoopLastCurrentKF!.SetErase()
                mpLoopLastCurrentKF = pCurrentKF
                mg2oLoopSlw = gScw
                mvpLoopMatchedMPs = vpMatchedMPs

                mbLoopDetected = mnLoopNumCoincidences >= 3
                mnLoopNumNotFound = 0

                if !mbLoopDetected {
                    print("PR: Loop detected with Reffine Sim3")
                }
            } else {
                bLoopDetectedInKF = false

                mnLoopNumNotFound += 1
                if mnLoopNumNotFound >= 2 {
                    mpLoopLastCurrentKF!.SetErase()
                    mpLoopMatchedKF!.SetErase()
                    mnLoopNumCoincidences = 0
                    mvpLoopMatchedMPs.removeAll()
                    mvpLoopMPs.removeAll()
                    mnLoopNumNotFound = 0
                }
            }
        }

        //Merge candidates
        var bMergeDetectedInKF = false
        if mnMergeNumCoincidences > 0 {
            // Find from the last KF candidates
            let mTcl = (pCurrentKF.GetPose() * mpMergeLastCurrentKF!.GetPoseInverse()).toDouble()

            let gScl = g2o.Sim3(mTcl.unit_quaternion(), mTcl.translation(), 1.0)
            var gScw = gScl * mg2oMergeSlw
            var numProjMatches = 0
            var vpMatchedMPs: [MapPoint?] = []
            var vpMergeMPs = mvpMergeMPs
            let bCommonRegion = DetectAndReffineSim3FromLastKF(pCurrentKF, mpMergeMatchedKF!, &gScw, &numProjMatches,
                                                               &vpMergeMPs, &vpMatchedMPs)
            mvpMergeMPs = vpMergeMPs
            if bCommonRegion {
                bMergeDetectedInKF = true

                mnMergeNumCoincidences += 1
                mpMergeLastCurrentKF!.SetErase()
                mpMergeLastCurrentKF = pCurrentKF
                mg2oMergeSlw = gScw
                mvpMergeMatchedMPs = vpMatchedMPs

                mbMergeDetected = mnMergeNumCoincidences >= 3
            } else {
                mbMergeDetected = false
                bMergeDetectedInKF = false

                mnMergeNumNotFound += 1
                if mnMergeNumNotFound >= 2 {
                    mpMergeLastCurrentKF!.SetErase()
                    mpMergeMatchedKF!.SetErase()
                    mnMergeNumCoincidences = 0
                    mvpMergeMatchedMPs.removeAll()
                    mvpMergeMPs.removeAll()
                    mnMergeNumNotFound = 0
                }
            }
        }

        var timeEstSim3: Double = 0
        if reg {
            timeEstSim3 = cppDurationMs(time_StartEstSim3_1, cppSteadyNow())
        }

        if mbMergeDetected || mbLoopDetected {
            if reg {
                cppTimingAppend(timeEstSim3) { vdEstSim3_ms.append($0) }
            }
            mpKeyFrameDB.add(pCurrentKF)
            return true
        }

        //TODO: This is only necessary if we use a minimun score for pick the best candidates
        // const vector<KeyFrame*> vpConnectedKeyFrames = mpCurrentKF->GetVectorCovisibleKeyFrames();
        // (unused in ORB-SLAM3)

        // Extract candidates from the bag of words
        var vpMergeBowCand: [KeyFrame] = []
        var vpLoopBowCand: [KeyFrame] = []
        if !bMergeDetectedInKF || !bLoopDetectedInKF {
            // Search in BoW
            let time_StartQuery: UInt64 = reg ? cppSteadyNow() : 0
            mpKeyFrameDB.DetectNBestCandidates(pCurrentKF, &vpLoopBowCand, &vpMergeBowCand, 3)
            if reg {
                cppTimingAppend(cppDurationMs(time_StartQuery, cppSteadyNow())) { vdDataQuery_ms.append($0) }
            }
        }

        let time_StartEstSim3_2: UInt64 = reg ? cppSteadyNow() : 0

        // Check the BoW candidates if the geometric candidate list is empty
        //Loop candidates
        if !bLoopDetectedInKF && !vpLoopBowCand.isEmpty {
            var pMatchedKF = mpLoopMatchedKF
            var pLastCurrentKF = mpLoopLastCurrentKF
            var g2oScw = mg2oLoopSlw
            var nNumCoincidences = mnLoopNumCoincidences
            var vpMPs = mvpLoopMPs
            var vpMatchedMPs = mvpLoopMatchedMPs
            mbLoopDetected = DetectCommonRegionsFromBoW(vpLoopBowCand, &pMatchedKF, &pLastCurrentKF, &g2oScw,
                                                        &nNumCoincidences, &vpMPs, &vpMatchedMPs)
            mpLoopMatchedKF = pMatchedKF
            mpLoopLastCurrentKF = pLastCurrentKF
            mg2oLoopSlw = g2oScw
            mnLoopNumCoincidences = nNumCoincidences
            mvpLoopMPs = vpMPs
            mvpLoopMatchedMPs = vpMatchedMPs
        }
        // Merge candidates
        if !bMergeDetectedInKF && !vpMergeBowCand.isEmpty {
            var pMatchedKF = mpMergeMatchedKF
            var pLastCurrentKF = mpMergeLastCurrentKF
            var g2oScw = mg2oMergeSlw
            var nNumCoincidences = mnMergeNumCoincidences
            var vpMPs = mvpMergeMPs
            var vpMatchedMPs = mvpMergeMatchedMPs
            mbMergeDetected = DetectCommonRegionsFromBoW(vpMergeBowCand, &pMatchedKF, &pLastCurrentKF, &g2oScw,
                                                         &nNumCoincidences, &vpMPs, &vpMatchedMPs)
            mpMergeMatchedKF = pMatchedKF
            mpMergeLastCurrentKF = pLastCurrentKF
            mg2oMergeSlw = g2oScw
            mnMergeNumCoincidences = nNumCoincidences
            mvpMergeMPs = vpMPs
            mvpMergeMatchedMPs = vpMatchedMPs
        }

        if reg {
            timeEstSim3 += cppDurationMs(time_StartEstSim3_2, cppSteadyNow())
            cppTimingAppend(timeEstSim3) { vdEstSim3_ms.append($0) }
        }

        mpKeyFrameDB.add(pCurrentKF)

        if mbMergeDetected || mbLoopDetected {
            return true
        }

        pCurrentKF.SetErase()
        pCurrentKF.mbCurrentPlaceRecognition = false

        return false
    }

    /// LoopClosing::DetectAndReffineSim3FromLastKF
    func DetectAndReffineSim3FromLastKF(_ pCurrentKF: KeyFrame, _ pMatchedKF: KeyFrame, _ gScw: inout g2o.Sim3,
                                        _ nNumProjMatches: inout Int, _ vpMPs: inout [MapPoint?],
                                        _ vpMatchedMPs: inout [MapPoint?]) -> Bool {
        var spAlreadyMatchedMPs = RefSet<MapPoint>()
        nNumProjMatches = FindMatchesByProjection(pCurrentKF, pMatchedKF, &gScw, &spAlreadyMatchedMPs, &vpMPs, &vpMatchedMPs)

        let nProjMatches = 30
        let nProjOptMatches = 50
        let nProjMatchesRep = 100

        if nNumProjMatches >= nProjMatches {
            let mTwm = pMatchedKF.GetPoseInverse().toDouble()
            let gSwm = g2o.Sim3(mTwm.unit_quaternion(), mTwm.translation(), 1.0)
            var gScm = gScw * gSwm
            var mHessian7x7 = MatrixXd(7, 7)

            var bFixedScale = mbFixScale // TODO CHECK; Solo para el monocular inertial
            if mpTracker!.mSensor == System.eSensor.IMU_MONOCULAR.rawValue && !pCurrentKF.GetMap()!.GetIniertialBA2() {
                bFixedScale = false
            }
            let numOptMatches = Optimizer.OptimizeSim3(mpCurrentKF!, pMatchedKF, &vpMatchedMPs, &gScm, 10, bFixedScale,
                                                       &mHessian7x7, true)

            if numOptMatches > nProjOptMatches {
                var gScw_estimation = g2o.Sim3(gScw.rotation(), gScw.translation(), 1.0)

                // vector<MapPoint*> vpMatchedMP(mpCurrentKF->GetMapPointMatches().size(), NULL): unused

                nNumProjMatches = FindMatchesByProjection(pCurrentKF, pMatchedKF, &gScw_estimation, &spAlreadyMatchedMPs,
                                                          &vpMPs, &vpMatchedMPs)
                if nNumProjMatches >= nProjMatchesRep {
                    gScw = gScw_estimation
                    return true
                }
            }
        }
        return false
    }

    /// LoopClosing::DetectCommonRegionsFromBoW
    /// (Dead code of the C++ left out: the vnStage / vnMatchesStage bookkeeping and the min / max
    /// image coordinates of the matched points, which never reach a result.)
    func DetectCommonRegionsFromBoW(_ vpBowCand: [KeyFrame], _ pMatchedKF2: inout KeyFrame?, _ pLastCurrentKF: inout KeyFrame?,
                                    _ g2oScw: inout g2o.Sim3, _ nNumCoincidences: inout Int, _ vpMPs: inout [MapPoint?],
                                    _ vpMatchedMPs: inout [MapPoint?]) -> Bool {
        let nBoWMatches = 20
        let nBoWInliers = 15
        let nSim3Inliers = 20
        let nProjMatches = 50
        let nProjOptMatches = 80

        let pCurrentKF = mpCurrentKF!
        let spConnectedKeyFrames = pCurrentKF.GetConnectedKeyFrames()

        let nNumCovisibles = 10

        let matcherBoW = ORBmatcher(0.9, true)
        let matcher = ORBmatcher(0.75, true)

        // Varibles to select the best numbe
        var pBestMatchedKF: KeyFrame? = nil
        var nBestMatchesReproj = 0
        var nBestNumCoindicendes = 0
        var g2oBestScw = g2o.Sim3()
        var vpBestMapPoints: [MapPoint?] = []
        var vpBestMatchedMapPoints: [MapPoint?] = []

        for pKFi in vpBowCand {
            if pKFi.isBad() {
                continue
            }

            // Current KF against KF with covisibles version
            var vpCovKFi = pKFi.GetBestCovisibilityKeyFrames(nNumCovisibles)
            if vpCovKFi.isEmpty {
                print("Covisible list empty")
                vpCovKFi.append(pKFi)
            } else {
                vpCovKFi.append(vpCovKFi[0])
                vpCovKFi[0] = pKFi
            }

            var bAbortByNearKF = false
            for j in 0..<vpCovKFi.count {
                if spConnectedKeyFrames.contains(vpCovKFi[j]) {
                    bAbortByNearKF = true
                    break
                }
            }
            if bAbortByNearKF {
                continue
            }

            var vvpMatchedMPs = [[MapPoint?]](repeating: [], count: vpCovKFi.count)
            var spMatchedMPi = RefSet<MapPoint>()
            var numBoWMatches = 0

            let pMostBoWMatchesKF = pKFi
            var nMostBoWNumMatches = 0

            let nMPs = pCurrentKF.GetMapPointMatches().count
            var vpMatchedPoints = [MapPoint?](repeating: nil, count: nMPs)
            var vpKeyFrameMatchedMP = [KeyFrame?](repeating: nil, count: nMPs)

            var nIndexMostBoWMatchesKF = 0
            for j in 0..<vpCovKFi.count {
                if vpCovKFi[j].isBad() {
                    continue
                }

                let num = matcherBoW.SearchByBoW(pCurrentKF, vpCovKFi[j], &vvpMatchedMPs[j])
                if num > nMostBoWNumMatches {
                    nMostBoWNumMatches = num
                    nIndexMostBoWMatchesKF = j
                }
            }
            _ = nIndexMostBoWMatchesKF

            for j in 0..<vpCovKFi.count {
                for k in 0..<vvpMatchedMPs[j].count {
                    guard let pMPi_j = vvpMatchedMPs[j][k] else { continue }
                    if pMPi_j.isBad() {
                        continue
                    }

                    if !spMatchedMPi.contains(pMPi_j) {
                        spMatchedMPi.insert(pMPi_j)
                        numBoWMatches += 1

                        vpMatchedPoints[k] = pMPi_j
                        vpKeyFrameMatchedMP[k] = vpCovKFi[j]
                    }
                }
            }

            if numBoWMatches >= nBoWMatches { // TODO pick a good threshold
                // Geometric validation
                var bFixedScale = mbFixScale
                if mpTracker!.mSensor == System.eSensor.IMU_MONOCULAR.rawValue && !pCurrentKF.GetMap()!.GetIniertialBA2() {
                    bFixedScale = false
                }

                let solver = Sim3Solver(pCurrentKF, pMostBoWMatchesKF, vpMatchedPoints, bFixedScale, vpKeyFrameMatchedMP)
                solver.SetRansacParameters(0.99, nBoWInliers, 300) // at least 15 inliers

                var bNoMore = false
                var vbInliers: [Bool] = []
                var nInliers = 0
                var bConverge = false
                while !bConverge && !bNoMore {
                    _ = solver.iterate(20, &bNoMore, &vbInliers, &nInliers, &bConverge)
                }

                if bConverge {
                    // Match by reprojection
                    vpCovKFi.removeAll()
                    vpCovKFi = pMostBoWMatchesKF.GetBestCovisibilityKeyFrames(nNumCovisibles)
                    vpCovKFi.append(pMostBoWMatchesKF)

                    var spMapPoints = RefSet<MapPoint>()
                    var vpMapPoints: [MapPoint?] = []
                    var vpKeyFrames: [KeyFrame?] = []
                    for pCovKFi in vpCovKFi {
                        for pCovMPij in pCovKFi.GetMapPointMatches() {
                            guard let pCovMPij = pCovMPij else { continue }
                            if pCovMPij.isBad() {
                                continue
                            }

                            if !spMapPoints.contains(pCovMPij) {
                                spMapPoints.insert(pCovMPij)
                                vpMapPoints.append(pCovMPij)
                                vpKeyFrames.append(pCovKFi)
                            }
                        }
                    }

                    var gScm = g2o.Sim3(solver.GetEstimatedRotation().toDouble(),
                                        Vector3d(solver.GetEstimatedTranslation()),
                                        Double(solver.GetEstimatedScale()))
                    let gSmw = g2o.Sim3(pMostBoWMatchesKF.GetRotation().toDouble(),
                                        Vector3d(pMostBoWMatchesKF.GetTranslation()), 1.0)
                    let gScw = gScm * gSmw // Similarity matrix of current from the world position
                    let mScw = Converter.toSophus(gScw)

                    var vpMatchedMP = [MapPoint?](repeating: nil, count: nMPs)
                    var vpMatchedKF = [KeyFrame?](repeating: nil, count: nMPs)
                    let numProjMatches = matcher.SearchByProjection(pCurrentKF, mScw, vpMapPoints, vpKeyFrames,
                                                                    &vpMatchedMP, &vpMatchedKF, 8, 1.5)

                    if numProjMatches >= nProjMatches {
                        // Optimize Sim3 transformation with every matches
                        var mHessian7x7 = MatrixXd(7, 7)

                        // bool bFixedScale (recomputed in the C++, but OptimizeSim3 gets mbFixScale)

                        let numOptMatches = Optimizer.OptimizeSim3(pCurrentKF, pKFi, &vpMatchedMP, &gScm, 10, mbFixScale,
                                                                   &mHessian7x7, true)

                        if numOptMatches >= nSim3Inliers {
                            let gSmw = g2o.Sim3(pMostBoWMatchesKF.GetRotation().toDouble(),
                                                Vector3d(pMostBoWMatchesKF.GetTranslation()), 1.0)
                            let gScw = gScm * gSmw // Similarity matrix of current from the world position
                            let mScw = Converter.toSophus(gScw)

                            var vpMatchedMP = [MapPoint?](repeating: nil, count: nMPs)
                            let numProjOptMatches = matcher.SearchByProjection(pCurrentKF, mScw, vpMapPoints, &vpMatchedMP,
                                                                               5, 1.0)

                            if numProjOptMatches >= nProjOptMatches {
                                var nNumKFs = 0
                                // Check the Sim3 transformation with the current KeyFrame covisibles
                                let vpCurrentCovKFs = pCurrentKF.GetBestCovisibilityKeyFrames(nNumCovisibles)

                                var j = 0
                                while nNumKFs < 3 && j < vpCurrentCovKFs.count {
                                    let pKFj = vpCurrentCovKFs[j]
                                    let mTjc = (pKFj.GetPose() * pCurrentKF.GetPoseInverse()).toDouble()
                                    let gSjc = g2o.Sim3(mTjc.unit_quaternion(), mTjc.translation(), 1.0)
                                    var gSjw = gSjc * gScw
                                    var numProjMatches_j = 0
                                    var vpMatchedMPs_j: [MapPoint?] = []
                                    // vpMapPoints is passed by reference: FindMatchesByProjection rewrites it.
                                    let bValid = DetectCommonRegionsFromLastKF(pKFj, pMostBoWMatchesKF, &gSjw,
                                                                               &numProjMatches_j, &vpMapPoints,
                                                                               &vpMatchedMPs_j)

                                    if bValid {
                                        // Tc_w, Tw_cj, Tc_cj, vector_dist: unused
                                        nNumKFs += 1
                                    }
                                    j += 1
                                }

                                if nBestMatchesReproj < numProjOptMatches {
                                    nBestMatchesReproj = numProjOptMatches
                                    nBestNumCoindicendes = nNumKFs
                                    pBestMatchedKF = pMostBoWMatchesKF
                                    g2oBestScw = gScw
                                    vpBestMapPoints = vpMapPoints
                                    vpBestMatchedMapPoints = vpMatchedMP
                                }
                            }
                        }
                    }
                }
            }
        }

        if nBestMatchesReproj > 0 {
            pLastCurrentKF = pCurrentKF
            nNumCoincidences = nBestNumCoindicendes
            pMatchedKF2 = pBestMatchedKF
            pMatchedKF2!.SetNotErase()
            g2oScw = g2oBestScw
            vpMPs = vpBestMapPoints
            vpMatchedMPs = vpBestMatchedMapPoints

            return nNumCoincidences >= 3
        }
        return false
    }

    /// LoopClosing::DetectCommonRegionsFromLastKF
    func DetectCommonRegionsFromLastKF(_ pCurrentKF: KeyFrame, _ pMatchedKF: KeyFrame, _ gScw: inout g2o.Sim3,
                                       _ nNumProjMatches: inout Int, _ vpMPs: inout [MapPoint?],
                                       _ vpMatchedMPs: inout [MapPoint?]) -> Bool {
        // set<MapPoint*> spAlreadyMatchedMPs(vpMatchedMPs.begin(), vpMatchedMPs.end()) (a NULL is a set member
        // in the C++, nobody looks it up)
        var spAlreadyMatchedMPs = RefSet<MapPoint>()
        for pMP in vpMatchedMPs {
            if let pMP = pMP { spAlreadyMatchedMPs.insert(pMP) }
        }
        nNumProjMatches = FindMatchesByProjection(pCurrentKF, pMatchedKF, &gScw, &spAlreadyMatchedMPs, &vpMPs, &vpMatchedMPs)

        let nProjMatches = 30
        if nNumProjMatches >= nProjMatches {
            return true
        }

        return false
    }

    /// LoopClosing::FindMatchesByProjection
    func FindMatchesByProjection(_ pCurrentKF: KeyFrame, _ pMatchedKFw: KeyFrame, _ g2oScw: inout g2o.Sim3,
                                 _ spMatchedMPinOrigin: inout RefSet<MapPoint>, _ vpMapPoints: inout [MapPoint?],
                                 _ vpMatchedMapPoints: inout [MapPoint?]) -> Int {
        let nNumCovisibles = 10
        var vpCovKFm = pMatchedKFw.GetBestCovisibilityKeyFrames(nNumCovisibles)
        let nInitialCov = vpCovKFm.count
        vpCovKFm.append(pMatchedKFw)
        var spCheckKFs = RefSet<KeyFrame>(vpCovKFm)
        let spCurrentCovisbles = pCurrentKF.GetConnectedKeyFrames()
        if nInitialCov < nNumCovisibles {
            for i in 0..<nInitialCov {
                let vpKFs = vpCovKFm[i].GetBestCovisibilityKeyFrames(nNumCovisibles)
                var nInserted = 0
                var j = 0
                while j < vpKFs.count && nInserted < nNumCovisibles {
                    if !spCheckKFs.contains(vpKFs[j]) && !spCurrentCovisbles.contains(vpKFs[j]) {
                        spCheckKFs.insert(vpKFs[j])
                        nInserted += 1
                    }
                    j += 1
                }
                vpCovKFm.append(contentsOf: vpKFs)
            }
        }
        var spMapPoints = RefSet<MapPoint>()
        vpMapPoints.removeAll()
        vpMatchedMapPoints.removeAll()
        for pKFi in vpCovKFm {
            for pMPij in pKFi.GetMapPointMatches() {
                guard let pMPij = pMPij else { continue }
                if pMPij.isBad() {
                    continue
                }

                if !spMapPoints.contains(pMPij) {
                    spMapPoints.insert(pMPij)
                    vpMapPoints.append(pMPij)
                }
            }
        }

        let mScw = Converter.toSophus(g2oScw)
        let matcher = ORBmatcher(0.9, true)

        vpMatchedMapPoints = [MapPoint?](repeating: nil, count: pCurrentKF.GetMapPointMatches().count)
        let num_matches = matcher.SearchByProjection(pCurrentKF, mScw, vpMapPoints, &vpMatchedMapPoints, 3, 1.5)

        return num_matches
    }

    /// Sophus::Sim3f::setScale(1.f) on the Sim3f(q, t) of SearchAndFuse(vector<KeyFrame*>):
    /// RxSO3Base::setScale: quaternion_nonconst().normalize(); coeffs() *= sqrt(scale).
    private static func sim3fSetScale(_ S: inout Sophus.Sim3f, _ scale: Float) {
        S.rxso3_.quaternion.normalize()
        let s = scale.squareRoot()
        S.rxso3_.quaternion.x *= s
        S.rxso3_.quaternion.y *= s
        S.rxso3_.quaternion.z *= s
        S.rxso3_.quaternion.w *= s
    }

    /// LoopClosing::SearchAndFuse(CorrectedPosesMap, vpMapPoints)
    func SearchAndFuse(_ CorrectedPosesMap: KeyFrameAndPose, _ vpMapPoints: inout [MapPoint?]) {
        let matcher = ORBmatcher(0.8)

        var total_replaces = 0

        for iPose in 0..<CorrectedPosesMap.count {
            var num_replaces = 0
            let (pKFi, g2oScw) = CorrectedPosesMap.element(at: iPose)

            let Scw = Converter.toSophus(g2oScw)

            var vpReplacePoints = [MapPoint?](repeating: nil, count: vpMapPoints.count)
            matcher.Fuse(pKFi, Scw, vpMapPoints, 4, &vpReplacePoints)

            // Get Map Mutex
            let pMap = pKFi.GetMap()!
            pMap.mMutexMapUpdate.lock()
            defer { pMap.mMutexMapUpdate.unlock() }
            let nLP = vpMapPoints.count
            for i in 0..<nLP {
                if let pRep = vpReplacePoints[i] {
                    num_replaces += 1
                    pRep.Replace(vpMapPoints[i]!)
                }
            }

            total_replaces += num_replaces
        }
        _ = total_replaces
    }

    /// LoopClosing::SearchAndFuse(vConectedKFs, vpMapPoints)
    func SearchAndFuse(_ vConectedKFs: [KeyFrame], _ vpMapPoints: inout [MapPoint?]) {
        let matcher = ORBmatcher(0.8)

        for pKF in vConectedKFs {
            var num_replaces = 0
            let Tcw = pKF.GetPose()
            var Scw = Sophus.Sim3f(Tcw.unit_quaternion(), Tcw.translation())
            LoopClosing.sim3fSetScale(&Scw, 1.0)
            var vpReplacePoints = [MapPoint?](repeating: nil, count: vpMapPoints.count)
            matcher.Fuse(pKF, Scw, vpMapPoints, 4, &vpReplacePoints)

            // Get Map Mutex
            let pMap = pKF.GetMap()!
            pMap.mMutexMapUpdate.lock()
            defer { pMap.mMutexMapUpdate.unlock() }
            let nLP = vpMapPoints.count
            for i in 0..<nLP {
                if let pRep = vpReplacePoints[i] {
                    num_replaces += 1
                    pRep.Replace(vpMapPoints[i]!)
                }
            }
            _ = num_replaces
        }
    }

    /// LoopClosing::CorrectLoop()
    func CorrectLoop() {
        let pCurrentKF = mpCurrentKF!

        // Send a stop signal to Local Mapping
        // Avoid new keyframes are inserted while correcting the loop
        mpLocalMapper!.RequestStop()
        mpLocalMapper!.EmptyQueue() // Proccess keyframes in the queue

        // If a Global Bundle Adjustment is running, abort it
        if isRunningGBA() {
            print("Stoping Global Bundle Adjustment...", terminator: "")
            do {
                mMutexGBA.lock()
                defer { mMutexGBA.unlock() }
                mbStopGBA.value = true

                mnFullBAIdx = true   // C++: mnFullBAIdx++ on a bool

                // mpThreadGBA->detach(); delete mpThreadGBA (sequential: no thread)
                DetachGBAThread()
            }
            print("  Done!!")
        }

        // Wait until Local Mapping has effectively stopped:
        // while(!mpLocalMapper->isStopped()) usleep(1000) (sequential: returns at once).
        WaitForLocalMapperStopped()

        // Ensure current keyframe is updated
        pCurrentKF.UpdateConnections()

        // Retrive keyframes connected to the current keyframe and compute corrected Sim3 pose by propagation
        mvpCurrentConnectedKFs = pCurrentKF.GetVectorCovisibleKeyFrames()
        mvpCurrentConnectedKFs.append(pCurrentKF)

        var CorrectedSim3 = KeyFrameAndPose()
        var NonCorrectedSim3 = KeyFrameAndPose()
        CorrectedSim3[pCurrentKF] = mg2oLoopScw
        let Twc = pCurrentKF.GetPoseInverse()
        let Tcw = pCurrentKF.GetPose()
        let g2oScw = g2o.Sim3(Tcw.unit_quaternion().toDouble(), Vector3d(Tcw.translation()), 1.0)
        NonCorrectedSim3[pCurrentKF] = g2oScw

        // Update keyframe pose with corrected Sim3. First transform Sim3 to SE3 (scale translation)
        let correctedTcw = Sophus.SE3d(mg2oLoopScw.rotation(), mg2oLoopScw.translation() / mg2oLoopScw.scale())
        pCurrentKF.SetPose(correctedTcw.toFloat())

        let pLoopMap = pCurrentKF.GetMap()!

        let reg = OrbSlamOptions.current.registerTimes
        let time_StartFusion: UInt64 = reg ? cppSteadyNow() : 0

        do {
            // Get Map Mutex
            pLoopMap.mMutexMapUpdate.lock()
            defer { pLoopMap.mMutexMapUpdate.unlock() }

            let bImuInit = pLoopMap.isImuInitialized()

            for pKFi in mvpCurrentConnectedKFs {
                if pKFi !== pCurrentKF {
                    let Tiw = pKFi.GetPose()
                    let Tic = (Tiw * Twc).toDouble()
                    let g2oSic = g2o.Sim3(Tic.unit_quaternion(), Tic.translation(), 1.0)
                    let g2oCorrectedSiw = g2oSic * mg2oLoopScw
                    //Pose corrected with the Sim3 of the loop closure
                    CorrectedSim3[pKFi] = g2oCorrectedSiw

                    // Update keyframe pose with corrected Sim3. First transform Sim3 to SE3 (scale translation)
                    let correctedTiw = Sophus.SE3d(g2oCorrectedSiw.rotation(),
                                                   g2oCorrectedSiw.translation() / g2oCorrectedSiw.scale())
                    pKFi.SetPose(correctedTiw.toFloat())

                    //Pose without correction
                    let g2oSiw = g2o.Sim3(Tiw.unit_quaternion().toDouble(), Vector3d(Tiw.translation()), 1.0)
                    NonCorrectedSim3[pKFi] = g2oSiw
                }
            }

            // Correct all MapPoints obsrved by current keyframe and neighbors, so that they align with the other side of the loop
            for iMap in 0..<CorrectedSim3.count {
                let (pKFi, g2oCorrectedSiw) = CorrectedSim3.element(at: iMap)
                let g2oCorrectedSwi = g2oCorrectedSiw.inverse()

                let g2oSiw = NonCorrectedSim3[pKFi]!

                let vpMPsi = pKFi.GetMapPointMatches()
                for iMP in 0..<vpMPsi.count {
                    guard let pMPi = vpMPsi[iMP] else { continue }
                    if pMPi.isBad() {
                        continue
                    }
                    if pMPi.mnCorrectedByKF == pCurrentKF.mnId {
                        continue
                    }

                    // Project with non-corrected pose and project back with corrected pose
                    let P3Dw = Vector3d(pMPi.GetWorldPos())
                    let eigCorrectedP3Dw = g2oCorrectedSwi.map(g2oSiw.map(P3Dw))

                    pMPi.SetWorldPos(Vector3f(eigCorrectedP3Dw))
                    pMPi.mnCorrectedByKF = pCurrentKF.mnId
                    pMPi.mnCorrectedReference = pKFi.mnId
                    pMPi.UpdateNormalAndDepth()
                }

                // Correct velocity according to orientation correction
                if bImuInit {
                    let Rcor = (g2oCorrectedSiw.rotation().inverse() * g2oSiw.rotation()).toFloat()
                    pKFi.SetVelocity(Rcor * pKFi.GetVelocity())
                }

                // Make sure connections are updated
                pKFi.UpdateConnections()
            }
            // TODO Check this index increasement
            mpAtlas.GetCurrentMap().IncreaseChangeIndex()

            // Start Loop Fusion
            // Update matched map points and replace if duplicated
            for i in 0..<mvpLoopMatchedMPs.count {
                if let pLoopMP = mvpLoopMatchedMPs[i] {
                    if let pCurMP = pCurrentKF.GetMapPoint(i) {
                        pCurMP.Replace(pLoopMP)
                    } else {
                        pCurrentKF.AddMapPoint(pLoopMP, i)
                        pLoopMP.AddObservation(pCurrentKF, i)
                        pLoopMP.ComputeDistinctiveDescriptors()
                    }
                }
            }
        }

        // Project MapPoints observed in the neighborhood of the loop keyframe
        // into the current keyframe and neighbors using corrected poses.
        // Fuse duplications.
        var vpLoopMapPoints = mvpLoopMapPoints
        SearchAndFuse(CorrectedSim3, &vpLoopMapPoints)
        mvpLoopMapPoints = vpLoopMapPoints

        // After the MapPoint fusion, new links in the covisibility graph will appear attaching both sides of the loop
        var LoopConnections = RefMap<KeyFrame, RefSet<KeyFrame>>()

        for pKFi in mvpCurrentConnectedKFs {
            let vpPreviousNeighbors = pKFi.GetVectorCovisibleKeyFrames()

            // Update connections. Detect new links.
            pKFi.UpdateConnections()
            var sConnections = pKFi.GetConnectedKeyFrames()
            for vit_prev in vpPreviousNeighbors {
                sConnections.remove(vit_prev)
            }
            for vit2 in mvpCurrentConnectedKFs {
                sConnections.remove(vit2)
            }
            LoopConnections[pKFi] = sConnections
        }

        // Optimize graph
        var bFixedScale = mbFixScale
        // TODO CHECK; Solo para el monocular inertial
        if mpTracker!.mSensor == System.eSensor.IMU_MONOCULAR.rawValue && !pCurrentKF.GetMap()!.GetIniertialBA2() {
            bFixedScale = false
        }

        var time_EndFusion: UInt64 = 0
        if reg {
            time_EndFusion = cppSteadyNow()

            cppTimingAppend(cppDurationMs(time_StartFusion, time_EndFusion)) { vdLoopFusion_ms.append($0) }
        }

        if pLoopMap.IsInertial() && pLoopMap.isImuInitialized() {
            Optimizer.OptimizeEssentialGraph4DoF(pLoopMap, mpLoopMatchedKF!, pCurrentKF, NonCorrectedSim3, CorrectedSim3,
                                                 LoopConnections)
        } else {
            Optimizer.OptimizeEssentialGraph(pLoopMap, mpLoopMatchedKF!, pCurrentKF, NonCorrectedSim3, CorrectedSim3,
                                             LoopConnections, bFixedScale)
        }
        if reg {
            let time_EndOpt = cppSteadyNow()

            cppTimingAppend(cppDurationMs(time_EndFusion, time_EndOpt)) { vdLoopOptEss_ms.append($0) }
        }

        mpAtlas.InformNewBigChange()

        // Add loop edge
        mpLoopMatchedKF!.AddLoopEdge(pCurrentKF)
        pCurrentKF.AddLoopEdge(mpLoopMatchedKF!)

        // Launch a new thread to perform Global Bundle Adjustment (Only if few keyframes, if not it would take too much time)
        if !pLoopMap.isImuInitialized() || (pLoopMap.KeyFramesInMap() < 200 && mpAtlas.CountMaps() == 1) {
            mbRunningGBA = true
            mbFinishedGBA = false
            mbStopGBA.value = false
            mnCorrectionGBA = mnNumCorrection

            // mpThreadGBA = new thread(RunGlobalBundleAdjustment(pLoopMap, mpCurrentKF->mnId));
            // sequential: inline
            LaunchGBA(pLoopMap, pCurrentKF.mnId)
        }

        // Loop closed. Release Local Mapping.
        mpLocalMapper!.Release()

        mLastLoopKFid = pCurrentKF.mnId //TODO old varible, it is not use in the new algorithm
    }

    /// LoopClosing::MergeLocal()
    func MergeLocal() {
        let numTemporalKFs = 25 //Temporal KFs in the local window if the map is inertial.
        let pCurrentKF = mpCurrentKF!
        let pMergeMatchedKF = mpMergeMatchedKF!

        //Relationship to rebuild the essential graph, it is used two times, first in the local window and later in the rest of the map
        var pNewChild: KeyFrame?
        var pNewParent: KeyFrame?

        var vpLocalCurrentWindowKFs: [KeyFrame] = []
        var vpMergeConnectedKFs: [KeyFrame] = []

        // Flag that is true only when we stopped a running BA, in this case we need relaunch at the end of the merge
        var bRelaunchBA = false

        // If a Global Bundle Adjustment is running, abort it
        if isRunningGBA() {
            mMutexGBA.lock()
            defer { mMutexGBA.unlock() }
            mbStopGBA.value = true

            mnFullBAIdx = true   // C++: mnFullBAIdx++ on a bool

            // mpThreadGBA->detach(); delete mpThreadGBA (sequential: no thread)
            DetachGBAThread()
            bRelaunchBA = true
        }

        mpLocalMapper!.RequestStop()
        // Wait until Local Mapping has effectively stopped (sequential: returns at once).
        WaitForLocalMapperStopped()

        mpLocalMapper!.EmptyQueue()

        // Merge map will become in the new active map with the local window of KFs and MPs from the current map.
        // Later, the elements of the current map will be transform to the new active map reference, in order to keep real time tracking
        let pCurrentMap = pCurrentKF.GetMap()!
        let pMergeMap = pMergeMatchedKF.GetMap()!

        let reg = OrbSlamOptions.current.registerTimes
        let time_StartMerge: UInt64 = reg ? cppSteadyNow() : 0

        // Ensure current keyframe is updated
        pCurrentKF.UpdateConnections()

        //Get the current KF and its neighbors(visual->covisibles; inertial->temporal+covisibles)
        var spLocalWindowKFs = RefSet<KeyFrame>()
        //Get MPs in the welding area from the current map
        var spLocalWindowMPs = RefSet<MapPoint>()
        if pCurrentMap.IsInertial() && pMergeMap.IsInertial() { //TODO Check the correct initialization
            var pKFi: KeyFrame? = pCurrentKF
            var nInserted = 0
            while pKFi != nil && nInserted < numTemporalKFs {
                spLocalWindowKFs.insert(pKFi!)
                pKFi = pCurrentKF.mPrevKF // (sic: the C++ walks mpCurrentKF->mPrevKF, not pKFi->mPrevKF)
                nInserted += 1

                let spMPi = pKFi!.GetMapPoints() // (null dereference in the C++ if mPrevKF is NULL)
                for pMP in spMPi { spLocalWindowMPs.insert(pMP) }
            }

            pKFi = pCurrentKF.mNextKF
            while pKFi != nil {
                spLocalWindowKFs.insert(pKFi!)

                let spMPi = pKFi!.GetMapPoints()
                for pMP in spMPi { spLocalWindowMPs.insert(pMP) }

                pKFi = pCurrentKF.mNextKF // (sic: as the C++)
            }
        } else {
            spLocalWindowKFs.insert(pCurrentKF)
        }

        var vpCovisibleKFs = pCurrentKF.GetBestCovisibilityKeyFrames(numTemporalKFs)
        for pKF in vpCovisibleKFs { spLocalWindowKFs.insert(pKF) }
        spLocalWindowKFs.insert(pCurrentKF)
        let nMaxTries = 5
        var nNumTries = 0
        while spLocalWindowKFs.count < numTemporalKFs && nNumTries < nMaxTries {
            var vpNewCovKFs: [KeyFrame] = []
            for pKFi in spLocalWindowKFs {
                let vpKFiCov = pKFi.GetBestCovisibilityKeyFrames(numTemporalKFs / 2)
                for pKFcov in vpKFiCov {
                    if !pKFcov.isBad() && !spLocalWindowKFs.contains(pKFcov) {
                        vpNewCovKFs.append(pKFcov)
                    }
                }
            }

            for pKF in vpNewCovKFs { spLocalWindowKFs.insert(pKF) }
            nNumTries += 1
        }

        for pKFi in spLocalWindowKFs {
            if pKFi.isBad() {
                continue
            }

            let spMPs = pKFi.GetMapPoints()
            for pMP in spMPs { spLocalWindowMPs.insert(pMP) }
        }

        var spMergeConnectedKFs = RefSet<KeyFrame>()
        if pCurrentMap.IsInertial() && pMergeMap.IsInertial() { //TODO Check the correct initialization
            var pKFi: KeyFrame? = pMergeMatchedKF
            var nInserted = 0
            while pKFi != nil && nInserted < numTemporalKFs / 2 {
                spMergeConnectedKFs.insert(pKFi!)
                pKFi = pCurrentKF.mPrevKF // (sic)
                nInserted += 1
            }

            pKFi = pMergeMatchedKF.mNextKF
            while pKFi != nil && nInserted < numTemporalKFs {
                spMergeConnectedKFs.insert(pKFi!)
                pKFi = pCurrentKF.mNextKF // (sic; nInserted is not incremented in the C++ either)
            }
        } else {
            spMergeConnectedKFs.insert(pMergeMatchedKF)
        }
        vpCovisibleKFs = pMergeMatchedKF.GetBestCovisibilityKeyFrames(numTemporalKFs)
        for pKF in vpCovisibleKFs { spMergeConnectedKFs.insert(pKF) }
        spMergeConnectedKFs.insert(pMergeMatchedKF)
        nNumTries = 0
        while spMergeConnectedKFs.count < numTemporalKFs && nNumTries < nMaxTries {
            var vpNewCovKFs: [KeyFrame] = []
            for pKFi in spMergeConnectedKFs {
                let vpKFiCov = pKFi.GetBestCovisibilityKeyFrames(numTemporalKFs / 2)
                for pKFcov in vpKFiCov {
                    if !pKFcov.isBad() && !spMergeConnectedKFs.contains(pKFcov) {
                        vpNewCovKFs.append(pKFcov)
                    }
                }
            }

            for pKF in vpNewCovKFs { spMergeConnectedKFs.insert(pKF) }
            nNumTries += 1
        }

        var spMapPointMerge = RefSet<MapPoint>()
        for pKFi in spMergeConnectedKFs {
            let vpMPs = pKFi.GetMapPoints()
            for pMP in vpMPs { spMapPointMerge.insert(pMP) }
        }

        var vpCheckFuseMapPoint: [MapPoint?] = []
        vpCheckFuseMapPoint.reserveCapacity(spMapPointMerge.count)
        for pMP in spMapPointMerge { vpCheckFuseMapPoint.append(pMP) }

        //
        let Twc = pCurrentKF.GetPoseInverse().toDouble()
        let g2oNonCorrectedSwc = g2o.Sim3(Twc.unit_quaternion(), Twc.translation(), 1.0)
        let g2oNonCorrectedScw = g2oNonCorrectedSwc.inverse()
        let g2oCorrectedScw = mg2oMergeScw //TODO Check the transformation

        var vCorrectedSim3 = KeyFrameAndPose()
        var vNonCorrectedSim3 = KeyFrameAndPose()
        vCorrectedSim3[pCurrentKF] = g2oCorrectedScw
        vNonCorrectedSim3[pCurrentKF] = g2oNonCorrectedScw

        if reg {
            cppTimingAppend(spLocalWindowKFs.count + spMergeConnectedKFs.count) { vnMergeKFs.append($0) }
            cppTimingAppend(spLocalWindowMPs.count + spMapPointMerge.count) { vnMergeMPs.append($0) }
        }
        for pKFi in spLocalWindowKFs {
            if pKFi.isBad() {
                Verbose.PrintMess("Bad KF in correction", .VERBOSITY_DEBUG)
                continue
            }

            if pKFi.GetMap() !== pCurrentMap {
                Verbose.PrintMess("Other map KF, this should't happen", .VERBOSITY_DEBUG)
            }

            var g2oCorrectedSiw = g2o.Sim3()

            if pKFi !== pCurrentKF {
                let Tiw = pKFi.GetPose().toDouble()
                let g2oSiw = g2o.Sim3(Tiw.unit_quaternion(), Tiw.translation(), 1.0)
                //Pose without correction
                vNonCorrectedSim3[pKFi] = g2oSiw

                let Tic = Tiw * Twc
                let g2oSic = g2o.Sim3(Tic.unit_quaternion(), Tic.translation(), 1.0)
                g2oCorrectedSiw = g2oSic * mg2oMergeScw
                vCorrectedSim3[pKFi] = g2oCorrectedSiw
            } else {
                g2oCorrectedSiw = g2oCorrectedScw
            }
            pKFi.mTcwMerge = pKFi.GetPose()

            // Update keyframe pose with corrected Sim3. First transform Sim3 to SE3 (scale translation)
            let s = g2oCorrectedSiw.scale()
            pKFi.mfScale = Float(s)
            let correctedTiw = Sophus.SE3d(g2oCorrectedSiw.rotation(), g2oCorrectedSiw.translation() / s)

            pKFi.mTcwMerge = correctedTiw.toFloat()

            if pCurrentMap.isImuInitialized() {
                let Rcor = (g2oCorrectedSiw.rotation().inverse() * vNonCorrectedSim3[pKFi]!.rotation()).toFloat()
                pKFi.mVwbMerge = Rcor * pKFi.GetVelocity()
            }

            //TODO DEBUG to know which are the KFs that had been moved to the other map
        }

        var numPointsWithCorrection = 0

        // set<MapPoint*>::iterator itMP with erase: iterate a snapshot, erase from the set.
        for pMPi in spLocalWindowMPs.array {
            if pMPi.isBad() {
                spLocalWindowMPs.remove(pMPi)
                continue
            }

            let pKFref = pMPi.GetReferenceKeyFrame()
            guard let pKFref = pKFref, vCorrectedSim3.contains(pKFref) else {
                spLocalWindowMPs.remove(pMPi)
                numPointsWithCorrection += 1
                continue
            }
            let g2oCorrectedSwi = vCorrectedSim3[pKFref]!.inverse()
            let g2oNonCorrectedSiw = vNonCorrectedSim3[pKFref] ?? g2o.Sim3() // operator[]: the C++ inserts Sim3()

            // Project with non-corrected pose and project back with corrected pose
            let P3Dw = Vector3d(pMPi.GetWorldPos())
            let eigCorrectedP3Dw = g2oCorrectedSwi.map(g2oNonCorrectedSiw.map(P3Dw))
            let Rcor = g2oCorrectedSwi.rotation() * g2oNonCorrectedSiw.rotation()

            pMPi.mPosMerge = Vector3f(eigCorrectedP3Dw)
            pMPi.mNormalVectorMerge = Rcor.toFloat() * pMPi.GetNormal()
        }
        _ = numPointsWithCorrection

        do {
            pCurrentMap.mMutexMapUpdate.lock() // We update the current map with the Merge information
            defer { pCurrentMap.mMutexMapUpdate.unlock() }
            pMergeMap.mMutexMapUpdate.lock() // We remove the Kfs and MPs in the merged area from the old map
            defer { pMergeMap.mMutexMapUpdate.unlock() }

            //std::cout << "Merge local window: " << spLocalWindowKFs.size() << std::endl;
            for pKFi in spLocalWindowKFs {
                if pKFi.isBad() {
                    continue
                }

                pKFi.mTcwBefMerge = pKFi.GetPose()
                pKFi.mTwcBefMerge = pKFi.GetPoseInverse()
                pKFi.SetPose(pKFi.mTcwMerge)

                // Make sure connections are updated
                pKFi.UpdateMap(pMergeMap)
                pKFi.mnMergeCorrectedForKF = pCurrentKF.mnId
                pMergeMap.AddKeyFrame(pKFi)
                pCurrentMap.EraseKeyFrame(pKFi)

                if pCurrentMap.isImuInitialized() {
                    pKFi.SetVelocity(pKFi.mVwbMerge)
                }
            }

            for pMPi in spLocalWindowMPs {
                if pMPi.isBad() {
                    continue
                }

                pMPi.SetWorldPos(pMPi.mPosMerge)
                pMPi.SetNormalVector(pMPi.mNormalVectorMerge)
                pMPi.UpdateMap(pMergeMap)
                pMergeMap.AddMapPoint(pMPi)
                pCurrentMap.EraseMapPoint(pMPi)
            }

            mpAtlas.ChangeMap(pMergeMap)
            mpAtlas.SetMapBad(pCurrentMap)
            pMergeMap.IncreaseChangeIndex()
            //TODO for debug
            pMergeMap.ChangeId(pCurrentMap.GetId())
        }

        //Rebuild the essential graph in the local window
        pCurrentMap.GetOriginKF()!.SetFirstConnection(false)
        pNewChild = pCurrentKF.GetParent() // Old parent, it will be the new child of this KF
        pNewParent = pCurrentKF // Old child, now it will be the parent of its own parent(we need eliminate this KF from children list in its old parent)
        pCurrentKF.ChangeParent(pMergeMatchedKF)
        while let pChild = pNewChild {
            pChild.EraseChild(pNewParent!) // We remove the relation between the old parent and the new for avoid loop
            let pOldParent = pChild.GetParent()

            pChild.ChangeParent(pNewParent)

            pNewParent = pChild
            pNewChild = pOldParent
        }

        //Update the connections between the local window
        pMergeMatchedKF.UpdateConnections()

        vpMergeConnectedKFs = pMergeMatchedKF.GetVectorCovisibleKeyFrames()
        vpMergeConnectedKFs.append(pMergeMatchedKF)

        // Project MapPoints observed in the neighborhood of the merge keyframe
        // into the current keyframe and neighbors using corrected poses.
        // Fuse duplications.
        SearchAndFuse(vCorrectedSim3, &vpCheckFuseMapPoint)

        // Update connectivity
        for pKFi in spLocalWindowKFs {
            if pKFi.isBad() {
                continue
            }

            pKFi.UpdateConnections()
        }
        for pKFi in spMergeConnectedKFs {
            if pKFi.isBad() {
                continue
            }

            pKFi.UpdateConnections()
        }

        var time_StartWeldingBA: UInt64 = 0
        if reg {
            time_StartWeldingBA = cppSteadyNow()

            cppTimingAppend(cppDurationMs(time_StartMerge, time_StartWeldingBA)) { vdMergeMaps_ms.append($0) }
        }

        let bStop = BoolRef(false)
        vpLocalCurrentWindowKFs.removeAll()
        vpMergeConnectedKFs.removeAll()
        vpLocalCurrentWindowKFs.append(contentsOf: spLocalWindowKFs.array)
        vpMergeConnectedKFs.append(contentsOf: spMergeConnectedKFs.array)
        if mbImuSensor {
            Optimizer.MergeInertialBA(pCurrentKF, pMergeMatchedKF, bStop, pCurrentMap, &vCorrectedSim3)
        } else {
            Optimizer.LocalBundleAdjustment(pCurrentKF, vpLocalCurrentWindowKFs, vpMergeConnectedKFs, bStop)
        }

        var time_EndWeldingBA: UInt64 = 0
        if reg {
            time_EndWeldingBA = cppSteadyNow()

            cppTimingAppend(cppDurationMs(time_StartWeldingBA, time_EndWeldingBA)) { vdWeldingBA_ms.append($0) }
        }

        // Loop closed. Release Local Mapping.
        mpLocalMapper!.Release()

        //Update the non critical area from the current map to the merged map
        var vpCurrentMapKFs = pCurrentMap.GetAllKeyFrames()
        var vpCurrentMapMPs = pCurrentMap.GetAllMapPoints()

        if vpCurrentMapKFs.count == 0 {
        } else {
            if mpTracker!.mSensor == System.eSensor.MONOCULAR.rawValue {
                pCurrentMap.mMutexMapUpdate.lock() // We update the current map with the Merge information
                defer { pCurrentMap.mMutexMapUpdate.unlock() }

                for pKFi in vpCurrentMapKFs {
                    if pKFi.isBad() || pKFi.GetMap() !== pCurrentMap {
                        continue
                    }

                    var g2oCorrectedSiw = g2o.Sim3()

                    let Tiw = pKFi.GetPose().toDouble()
                    let g2oSiw = g2o.Sim3(Tiw.unit_quaternion(), Tiw.translation(), 1.0)
                    //Pose without correction
                    vNonCorrectedSim3[pKFi] = g2oSiw

                    let Tic = Tiw * Twc
                    let g2oSim = g2o.Sim3(Tic.unit_quaternion(), Tic.translation(), 1.0)
                    g2oCorrectedSiw = g2oSim * mg2oMergeScw
                    vCorrectedSim3[pKFi] = g2oCorrectedSiw

                    // Update keyframe pose with corrected Sim3. First transform Sim3 to SE3 (scale translation)
                    let s = g2oCorrectedSiw.scale()

                    pKFi.mfScale = Float(s)

                    let correctedTiw = Sophus.SE3d(g2oCorrectedSiw.rotation(), g2oCorrectedSiw.translation() / s)

                    pKFi.mTcwBefMerge = pKFi.GetPose()
                    pKFi.mTwcBefMerge = pKFi.GetPoseInverse()

                    pKFi.SetPose(correctedTiw.toFloat())

                    if pCurrentMap.isImuInitialized() {
                        let Rcor = (g2oCorrectedSiw.rotation().inverse() * vNonCorrectedSim3[pKFi]!.rotation()).toFloat()
                        pKFi.SetVelocity(Rcor * pKFi.GetVelocity()) // TODO: should add here scale s
                    }
                }
                for pMPi in vpCurrentMapMPs {
                    if pMPi.isBad() || pMPi.GetMap() !== pCurrentMap {
                        continue
                    }

                    let pKFref = pMPi.GetReferenceKeyFrame()
                    // operator[] of the C++: a missing key (also NULL) gives Sim3() (and is inserted)
                    let g2oCorrectedSwi = (pKFref.flatMap { vCorrectedSim3[$0] } ?? g2o.Sim3()).inverse()
                    let g2oNonCorrectedSiw = pKFref.flatMap { vNonCorrectedSim3[$0] } ?? g2o.Sim3()

                    // Project with non-corrected pose and project back with corrected pose
                    let P3Dw = Vector3d(pMPi.GetWorldPos())
                    let eigCorrectedP3Dw = g2oCorrectedSwi.map(g2oNonCorrectedSiw.map(P3Dw))
                    pMPi.SetWorldPos(Vector3f(eigCorrectedP3Dw))

                    pMPi.UpdateNormalAndDepth()
                }
            }

            mpLocalMapper!.RequestStop()
            // Wait until Local Mapping has effectively stopped (sequential: returns at once).
            WaitForLocalMapperStopped()

            // Optimize graph (and update the loop position for each element form the begining to the end)
            if mpTracker!.mSensor != System.eSensor.MONOCULAR.rawValue {
                Optimizer.OptimizeEssentialGraph(pCurrentKF, &vpMergeConnectedKFs, &vpLocalCurrentWindowKFs,
                                                 &vpCurrentMapKFs, &vpCurrentMapMPs)
            }

            do {
                // Get Merge Map Mutex
                pCurrentMap.mMutexMapUpdate.lock() // We update the current map with the Merge information
                defer { pCurrentMap.mMutexMapUpdate.unlock() }
                pMergeMap.mMutexMapUpdate.lock() // We remove the Kfs and MPs in the merged area from the old map
                defer { pMergeMap.mMutexMapUpdate.unlock() }

                //std::cout << "Merge outside KFs: " << vpCurrentMapKFs.size() << std::endl;
                for pKFi in vpCurrentMapKFs {
                    if pKFi.isBad() || pKFi.GetMap() !== pCurrentMap {
                        continue
                    }

                    // Make sure connections are updated
                    pKFi.UpdateMap(pMergeMap)
                    pMergeMap.AddKeyFrame(pKFi)
                    pCurrentMap.EraseKeyFrame(pKFi)
                }

                for pMPi in vpCurrentMapMPs {
                    if pMPi.isBad() {
                        continue
                    }

                    pMPi.UpdateMap(pMergeMap)
                    pMergeMap.AddMapPoint(pMPi)
                    pCurrentMap.EraseMapPoint(pMPi)
                }
            }
        }

        if reg {
            let time_EndOptEss = cppSteadyNow()

            cppTimingAppend(cppDurationMs(time_EndWeldingBA, time_EndOptEss)) { vdMergeOptEss_ms.append($0) }
        }

        mpLocalMapper!.Release()

        if bRelaunchBA && (!pCurrentMap.isImuInitialized() || (pCurrentMap.KeyFramesInMap() < 200 && mpAtlas.CountMaps() == 1)) {
            // Launch a new thread to perform Global Bundle Adjustment (sequential: inline)
            mbRunningGBA = true
            mbFinishedGBA = false
            mbStopGBA.value = false
            LaunchGBA(pMergeMap, pCurrentKF.mnId)
        }

        pMergeMatchedKF.AddMergeEdge(pCurrentKF)
        pCurrentKF.AddMergeEdge(pMergeMatchedKF)

        pCurrentMap.IncreaseChangeIndex()
        pMergeMap.IncreaseChangeIndex()

        mpAtlas.RemoveBadMaps()
    }

    /// LoopClosing::MergeLocal2()
    func MergeLocal2() {
        let pCurrentKF = mpCurrentKF!
        let pMergeMatchedKF = mpMergeMatchedKF!

        var pNewChild: KeyFrame?
        var pNewParent: KeyFrame?

        var CorrectedSim3 = KeyFrameAndPose()
        var NonCorrectedSim3 = KeyFrameAndPose()
        // NonCorrectedSim3[mpCurrentKF]=mg2oLoopScw;

        // Flag that is true only when we stopped a running BA, in this case we need relaunch at the end of the merge
        // (bRelaunchBA is set, but never read, in MergeLocal2)
        if isRunningGBA() {
            mMutexGBA.lock()
            defer { mMutexGBA.unlock() }
            mbStopGBA.value = true

            mnFullBAIdx = true   // C++: mnFullBAIdx++ on a bool

            // mpThreadGBA->detach(); delete mpThreadGBA (sequential: no thread)
            DetachGBAThread()
        }

        mpLocalMapper!.RequestStop()
        // Wait until Local Mapping has effectively stopped (sequential: returns at once).
        WaitForLocalMapperStopped()

        let pCurrentMap = pCurrentKF.GetMap()!
        let pMergeMap = pMergeMatchedKF.GetMap()!

        do {
            let s_on = Float(mSold_new.scale())
            let T_on = Sophus.SE3f(mSold_new.rotation().toFloat(), Vector3f(mSold_new.translation()))

            let pAtlasMap = mpAtlas.GetCurrentMap()
            pAtlasMap.mMutexMapUpdate.lock()
            defer { pAtlasMap.mMutexMapUpdate.unlock() }

            mpLocalMapper!.EmptyQueue()

            var bScaleVel = false
            if s_on != 1 {
                bScaleVel = true
            }
            mpAtlas.GetCurrentMap().ApplyScaledRotation(T_on, s_on, bScaleVel)
            mpTracker!.UpdateFrameIMU(s_on, pCurrentKF.GetImuBias(), mpTracker!.GetLastKeyFrame()!)
        }

        let numKFnew = pCurrentMap.KeyFramesInMap()

        if mbImuSensor && !pCurrentMap.GetIniertialBA2() {
            // Map is not completly initialized
            var bg = Vector3d(repeating: 0)
            var ba = Vector3d(repeating: 0)
            Optimizer.InertialOptimization(pCurrentMap, &bg, &ba)
            let b = IMU.Bias(Float(ba[0]), Float(ba[1]), Float(ba[2]), Float(bg[0]), Float(bg[1]), Float(bg[2]))
            let pAtlasMap = mpAtlas.GetCurrentMap()
            pAtlasMap.mMutexMapUpdate.lock()
            defer { pAtlasMap.mMutexMapUpdate.unlock() }
            mpTracker!.UpdateFrameIMU(1.0, b, mpTracker!.GetLastKeyFrame()!)

            // Set map initialized
            pCurrentMap.SetIniertialBA2()
            pCurrentMap.SetIniertialBA1()
            pCurrentMap.SetImuInitialized()
        }

        // Load KFs and MPs from merge map
        do {
            // Get Merge Map Mutex (This section stops tracking!!)
            pCurrentMap.mMutexMapUpdate.lock() // We update the current map with the Merge information
            defer { pCurrentMap.mMutexMapUpdate.unlock() }
            pMergeMap.mMutexMapUpdate.lock() // We remove the Kfs and MPs in the merged area from the old map
            defer { pMergeMap.mMutexMapUpdate.unlock() }

            let vpMergeMapKFs = pMergeMap.GetAllKeyFrames()
            let vpMergeMapMPs = pMergeMap.GetAllMapPoints()

            for pKFi in vpMergeMapKFs {
                if pKFi.isBad() || pKFi.GetMap() !== pMergeMap {
                    continue
                }

                // Make sure connections are updated
                pKFi.UpdateMap(pCurrentMap)
                pCurrentMap.AddKeyFrame(pKFi)
                pMergeMap.EraseKeyFrame(pKFi)
            }

            for pMPi in vpMergeMapMPs {
                if pMPi.isBad() || pMPi.GetMap() !== pMergeMap {
                    continue
                }

                pMPi.UpdateMap(pCurrentMap)
                pCurrentMap.AddMapPoint(pMPi)
                pMergeMap.EraseMapPoint(pMPi)
            }

            // Save non corrected poses (already merged maps)
            let vpKFs = pCurrentMap.GetAllKeyFrames()
            for pKFi in vpKFs {
                let Tiw = pKFi.GetPose().toDouble()
                let g2oSiw = g2o.Sim3(Tiw.unit_quaternion(), Tiw.translation(), 1.0)
                NonCorrectedSim3[pKFi] = g2oSiw
            }
        }

        // Critical zone
        // mpCurrentKF->UpdateConnections(); // to put at false mbFirstConnection
        pMergeMap.GetOriginKF()!.SetFirstConnection(false)
        pNewChild = pMergeMatchedKF.GetParent() // Old parent, it will be the new child of this KF
        pNewParent = pMergeMatchedKF // Old child, now it will be the parent of its own parent(we need eliminate this KF from children list in its old parent)
        pMergeMatchedKF.ChangeParent(pCurrentKF)
        while let pChild = pNewChild {
            pChild.EraseChild(pNewParent!) // We remove the relation between the old parent and the new for avoid loop
            let pOldParent = pChild.GetParent()
            pChild.ChangeParent(pNewParent)
            pNewParent = pChild
            pNewChild = pOldParent
        }

        var vpCheckFuseMapPoint: [MapPoint?] = [] // MapPoint vector from current map to allow to fuse duplicated points with the old map (merge)
        var vpCurrentConnectedKFs: [KeyFrame] = []

        mvpMergeConnectedKFs.append(pMergeMatchedKF)
        var aux = pMergeMatchedKF.GetVectorCovisibleKeyFrames()
        mvpMergeConnectedKFs.append(contentsOf: aux)
        if mvpMergeConnectedKFs.count > 6 {
            mvpMergeConnectedKFs.removeSubrange(6..<mvpMergeConnectedKFs.count)
        }

        pCurrentKF.UpdateConnections()
        vpCurrentConnectedKFs.append(pCurrentKF)
        aux = pCurrentKF.GetVectorCovisibleKeyFrames()
        vpCurrentConnectedKFs.append(contentsOf: aux)
        if vpCurrentConnectedKFs.count > 6 {
            vpCurrentConnectedKFs.removeSubrange(6..<vpCurrentConnectedKFs.count)
        }

        var spMapPointMerge = RefSet<MapPoint>()
        for pKFi in mvpMergeConnectedKFs {
            let vpMPs = pKFi.GetMapPoints()
            for pMP in vpMPs { spMapPointMerge.insert(pMP) }
            if spMapPointMerge.count > 1000 {
                break
            }
        }

        vpCheckFuseMapPoint.reserveCapacity(spMapPointMerge.count)
        for pMP in spMapPointMerge { vpCheckFuseMapPoint.append(pMP) }

        SearchAndFuse(vpCurrentConnectedKFs, &vpCheckFuseMapPoint)

        for pKFi in vpCurrentConnectedKFs {
            if pKFi.isBad() {
                continue
            }

            pKFi.UpdateConnections()
        }
        for pKFi in mvpMergeConnectedKFs {
            if pKFi.isBad() {
                continue
            }

            pKFi.UpdateConnections()
        }

        // TODO Check: If new map is too small, we suppose that not informaiton can be propagated from new to old map
        if numKFnew < 10 {
            mpLocalMapper!.Release()
            return
        }

        // Perform BA
        let bStopFlag = BoolRef(false)
        let pCurrKF = mpTracker!.GetLastKeyFrame()!
        Optimizer.MergeInertialBA(pCurrKF, pMergeMatchedKF, bStopFlag, pCurrentMap, &CorrectedSim3)

        // Release Local Mapping.
        mpLocalMapper!.Release()

        return
    }

    /// LoopClosing::CheckObservations(spKFsMap1, spKFsMap2): prints only.
    func CheckObservations(_ spKFsMap1: RefSet<KeyFrame>, _ spKFsMap2: RefSet<KeyFrame>) {
        print("----------------------")
        for pKFi1 in spKFsMap1 {
            var mMatchedMP = RefMap<KeyFrame, Int>()
            let spMPs = pKFi1.GetMapPoints()

            for pMPij in spMPs {
                if pMPij.isBad() {
                    continue
                }

                let mMPijObs = pMPij.GetObservations()
                for pKFi2 in spKFsMap2 {
                    if mMPijObs.contains(pKFi2) {
                        if mMatchedMP.contains(pKFi2) {
                            mMatchedMP[pKFi2] = mMatchedMP[pKFi2]! + 1
                        } else {
                            mMatchedMP[pKFi2] = 1
                        }
                    }
                }
            }

            if mMatchedMP.count == 0 {
                print("CHECK-OBS: KF \(pKFi1.mnId) has not any matched MP with the other map")
            } else {
                print("CHECK-OBS: KF \(pKFi1.mnId) has matched MP with \(mMatchedMP.count) KF from the other map")
                for i in 0..<mMatchedMP.count {
                    let matchedKF = mMatchedMP.element(at: i)
                    print("   -KF: \(matchedKF.key.mnId), Number of matches: \(matchedKF.value)")
                }
            }
        }
        print("----------------------")
    }

    func CheckFinish() -> Bool {
        mMutexFinish.lock()
        defer { mMutexFinish.unlock() }
        return mbFinishRequested
    }
    func SetFinish() {
        mMutexFinish.lock()
        defer { mMutexFinish.unlock() }
        mbFinished = true
    }
}
