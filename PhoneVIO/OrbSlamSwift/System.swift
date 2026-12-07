//
//  System.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's System (src/System.cc, include/System.h, commit 4452a3c): the constructor (settings
//  with File.version "1.0", loopClosing, the binary vocabulary loader of the Mac build, keyframe database,
//  atlas (from scratch or loaded from System.LoadAtlasFromFile, E6 / E8), drawers (E13a), Tracking / LocalMapping /
//  LoopClosing and their links, their threads with OrbSlamOptions.threads, E9), TrackMonocular, TrackStereo
//  (E1, E2, E5: rectification or resize of the grey pair), TrackRGBD (E3, E4: resize of image and depth),
//  Activate / DeactivateLocalizationMode (E7), Reset / ResetActiveMap, Shutdown / isShutDown (the atlas save,
//  the threads' finish), SaveTrajectoryEuRoC, SaveKeyFrameTrajectoryEuRoC, GetTrackingState, GetAtlas,
//  GetTrackedMapPoints, GetTrackedKeyPointsUn, MapChanged, GetTimeFromIMUInit, isLost, isFinished, ChangeDataset,
//  GetImageScale, InsertRectTime / InsertResizeTime / InsertTrackTime and GetTimingStats (E10), and the Mac
//  build's WaitForThreads / Release (README.md "Reference").
//  Changes:
//  - Sequential threads (PORTING.md): no std::thread. TrackMonocular feeds the IMU samples,
//    runs Tracking::GrabImageMonocular, then LocalMapping::Run() and LoopClosing::Run(), which
//    process everything queued and return. WaitForThreads is therefore true at once; Release
//    breaks the reference cycles of keyframes, map points and maps so that memory is freed.
//  - Mapper latency (mMapperLatencyFrames, default 2): the threaded C++ mapper needs longer than one
//    frame interval for a keyframe (ProcessNewKeyFrame ... LocalBA, KeyFrameCulling), and Tracking
//    does not insert keyframes while it is busy (NeedNewKeyFrame: AcceptKeyFrames() false). Run
//    right after every frame (0, PORTING.md section 2 as first written) made the mapper look always
//    idle: keyframes on consecutive frames (the C++ never inserts two keyframes one frame apart),
//    1.3 to 2.1 times the C++ keyframes in mono, and other reset sequences with the IMU (system
//    check). With 2 the keyframes a frame inserted are processed after the next two frames, which
//    are tracked with AcceptKeyFrames() false, as the C++ (on the Mac) typically is. Deterministic;
//    0 restores the former schedule. Shutdown first finishes the keyframes the mapper still holds,
//    as the C++ mapper finishes its current keyframe before it stops.
//  - Immediate head of the mapper's pass (mMapperImmediateSteps, default 2, integration of layer 3):
//    when the mapper takes a keyframe, LocalMapping.RunHead runs ProcessNewKeyFrame, MapPointCulling
//    and CreateNewMapPoints at once, as the threaded C++ mapper does within the next frame interval;
//    the rest of the pass follows after the latency. Deferring the whole pass (0) left the new map
//    points of a keyframe out of the next two frames' tracking: in IMU-monocular mode tracking
//    collapsed on iphone-pots2 and the IMU initialised at 4.87 s (C++ 3.07 to 3.13 s); with 2 it
//    initialises at 3.13 s and the local-mapping end-to-end check passes on all recordings.
//  - Image resize (Settings' Camera.newWidth / newHeight, which also scale the calibration): cv::resize
//    INTER_LINEAR is OrbCV.swift's orbcvSwift_resize_linear (E19, bit-exact). The port receives grey
//    images (OrbGrayImage), so a caller with colour images converts before the resize; the C++ resizes the
//    colour image and converts afterwards in Tracking::GrabImageMonocular (only colour input differs).
//  - Localisation-only mode (E7, gate of layer 2): the mode-change block of System::Track* as in the C++
//    (RequestStop, wait for isStopped, InformOnlyTracking(true); InformOnlyTracking(false), Release). In the
//    sequential schedule RequestStop runs the mapper's turn itself (LocalMapping.swift), so the mapper has
//    stopped when it returns; the wait loop only waits while a mapper thread exists (E9), where the C++ would
//    wait forever for a mapper that cannot stop any more.
//  - Extensions (second workflow, PORTING.md part "Extensions", unit "system"):
//    * Threads (E9, OrbSlamOptions.threads): the constructor starts LocalMapping.RunThread and LoopClosing.RunThread
//      on CppThreads after the links are set (the C++ starts them as it creates the objects; a thread must not read
//      members the constructor still writes), Track* do not run the sequential schedule, Shutdown waits (at most
//      30 s) for both threads to finish (the C++ has that loop commented out) and Release joins them;
//      WaitForThreads polls as the C++. The getters of the tracking state take mMutexState as the C++ does.
//    * Stereo (E1, E2, E5): TrackStereo rectifies with Settings' maps (cv::remap, CVStereoRectify.swift) or resizes,
//      as System::TrackStereo; RGB-D (E3, E4): TrackRGBD resizes the grey image and the depth image (cv::resize
//      INTER_LINEAR of CV_16U / CV_32F: System.resizeLinear(DepthImage, size), bit-exact with the OpenCV of the C++,
//      scripts/oss_check/system/depth_resize). The grey images arrive converted (the runner or the app converts
//      colour before; the C++ resizes the colour image first, only colour input differs).
//    * Atlas (E6, E8): System.LoadAtlasFromFile / SaveAtlasToFile of the settings load in the constructor
//      (LoadAtlas, then CreateNewMap: a new session) and save in Shutdown (SaveAtlas, SystemAtlas.swift); the
//      file is "./" + name + ".osa" as upstream, except that a name starting with "/" is used as it is (+ ".osa"),
//      which the app needs; an error loading makes init return nil, an error saving is printed.
//    * Drawers (E13a): FrameDrawer and MapDrawer are created as in the C++ and handed to Tracking; the app reads
//      their Snapshot(). The viewer thread (bUseViewer) is not ported (E13b is the app's).
//    * Timing (E10): GetTimingStats copies the REGISTER_TIMES vectors of the three classes; the Insert*Time
//      functions append only with OrbSlamOptions.registerTimes; Shutdown prints PrintTimeStats to the console
//      then (the C++ also writes ExecMean.txt and the other files into the working folder; the app has
//      TimingStats.PrintTimeStats(folder) for that). Nothing in System pushes the three per-frame times: as in the
//      C++, the caller does (Insert*Time).
//    * The C++'s `cout << (*settings_)` (Settings::operator<<) is not printed.
//  - MapChanged keeps the C++ function-local static `n` in mnLastBigChangeIdx (per System, not per process).
//  - The settings file is opened once with FileStorage for the File.version and loopClosing entries.
//  - Port guards of the savers (README.md, "Guards"; the Mac build of the checks has the same, README.md "How the port is checked"): in
//    SaveTrajectoryEuRoC, an atlas with no map holding a keyframe prints "There is not a map!!" and
//    returns, where upstream dereferences the uninitialised pBiggerMap (and then vpKFs[0] of an empty
//    vector); the spanning-tree walk stops at a nil parent (the Mac build: `while(pKF && pKF->isBad())`,
//    upstream dereferences NULL) and that frame is skipped by the following `!pKF` test, as upstream.
//    Both act only where upstream's behaviour is undefined. SaveKeyFrameTrajectoryEuRoC's own
//    "There is not a map!!" return is upstream's.
//  - `initFr` (LocalMapping.mInitFr, debug-data only) is not stored: LocalMapping has no such member.
//  - The text vocabulary is also accepted (loadFromTextFile) when the file does not end in .bin.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

final class System {
    enum eSensor: Int {
        case MONOCULAR = 0
        case STEREO = 1
        case RGBD = 2
        case IMU_MONOCULAR = 3
        case IMU_STEREO = 4
        case IMU_RGBD = 5
    }

    var mSensor: eSensor
    var mpVocabulary: ORBVocabulary?
    var mpKeyFrameDatabase: KeyFrameDatabase?
    var mpAtlas: Atlas?
    var mpTracker: Tracking?
    var mpLocalMapper: LocalMapping?
    var mpLoopCloser: LoopClosing?

    var mbReset = false
    var mbResetActiveMap = false
    var mbShutDown = false

    // Tracking state
    var mTrackingState: Int = 0
    var mTrackedMapPoints: [MapPoint?] = []
    var mTrackedKeyPointsUn: [ORBKeyPoint] = []

    var mStrVocabularyFilePath: String = ""

    // MARK: Extensions (PORTING.md part "Extensions"; skeleton)
    /// FrameDrawer* mpFrameDrawer, MapDrawer* mpMapDrawer (E13a; created by the constructor)
    var mpFrameDrawer: FrameDrawer?
    var mpMapDrawer: MapDrawer?
    /// std::thread* mptLocalMapping, mptLoopClosing (E9, OrbSlamOptions.threads only)
    var mptLocalMapping: CppThread?
    var mptLoopClosing: CppThread?
    /// Localisation-only mode requests (E7)
    var mbActivateLocalizationMode = false
    var mbDeactivateLocalizationMode = false
    /// std::mutex mMutexReset, mMutexMode, mMutexState (E9)
    let mMutexReset = CppMutex()
    let mMutexMode = CppMutex()
    let mMutexState = CppMutex()
    /// mStrLoadAtlasFromFile / mStrSaveAtlasToFile (Settings: System.LoadAtlasFromFile / SaveAtlasToFile, E6)
    var mStrLoadAtlasFromFile: String = ""
    var mStrSaveAtlasToFile: String = ""
    var settings_: ORB_SLAM3.Settings?

    /// System(strVocFile, strSettingsFile, sensor, bUseViewer, initFr, strSequence). Returns nil
    /// where the C++ exits (settings or vocabulary not readable, wrong settings version).
    /// `options`: the behaviours that differ from ORB-SLAM3 (OrbSlamOptions); nil keeps
    /// OrbSlamOptions.current as it is (e.g. set by a check before), the default
    /// keeps the defaults (OrbSlamOptions(): ORB-SLAM3 as it is) unless set before.
    init?(_ strVocFile: String, _ strSettingsFile: String, _ sensor: eSensor, _ bUseViewer: Bool = false,
          _ initFr: Int = 0, _ strSequence: String = "", options: OrbSlamOptions? = nil) {
        mSensor = sensor
        // Extensions: the options of this System, fixed for its lifetime (OrbSlamOptions.swift).
        if let options = options {
            OrbSlamOptions.current = options
        }
        cppThreadsActive = OrbSlamOptions.current.threads
        mMapperLatencyFrames = OrbSlamOptions.current.mapperLatencyFrames
        mMapperImmediateSteps = OrbSlamOptions.current.mapperImmediateSteps
        // Output welcome message
        print("\nORB-SLAM3 Copyright (C) 2017-2020 Carlos Campos, Richard Elvira, Juan J. Gómez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.")
        print("ORB-SLAM2 Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.")
        print("This program comes with ABSOLUTELY NO WARRANTY;")
        print("This is free software, and you are welcome to redistribute it")
        print("under certain conditions. See LICENSE.txt.\n")

        var sensorName = ""
        switch mSensor {
        case .MONOCULAR: sensorName = "Monocular"
        case .STEREO: sensorName = "Stereo"
        case .RGBD: sensorName = "RGB-D"
        case .IMU_MONOCULAR: sensorName = "Monocular-Inertial"
        case .IMU_STEREO: sensorName = "Stereo-Inertial"
        case .IMU_RGBD: sensorName = "RGB-D-Inertial"
        }
        print("Input sensor was set to: \(sensorName)")

        // Check settings file
        let fsSettings = FileStorage(strSettingsFile)
        if let message = fsSettings.parseError { fatalError(message) }
        if !fsSettings.isOpened() {
            print("Failed to open settings file at: \(strSettingsFile)")
            return nil
        }

        var node = fsSettings["File.version"]
        guard !node.empty() && node.isString() && node.string() == "1.0" else {
            print("Settings file without File.version \"1.0\": the old format is not supported")
            return nil
        }
        let settings = ORB_SLAM3.Settings(strSettingsFile, mSensor.rawValue)
        settings_ = settings

        mStrLoadAtlasFromFile = settings.atlasLoadFile()
        mStrSaveAtlasToFile = settings.atlasSaveFile()

        node = fsSettings["loopClosing"]
        var activeLC = true
        if !node.empty() {
            activeLC = node.toInt() != 0
        }

        mStrVocabularyFilePath = strVocFile

        // Load ORB Vocabulary (the same in the C++'s two branches, with and without an atlas file)
        print("\nLoading ORB Vocabulary. This could take a while...")
        let voc = ORBVocabulary()
        let bVocLoad = (strVocFile.utf8.count > 4 && strVocFile.hasSuffix(".bin"))
            ? voc.loadFromBinaryFile(strVocFile) : voc.loadFromTextFile(strVocFile)
        if !bVocLoad {
            print("Wrong path to vocabulary. ")
            print("Falied to open at: \(strVocFile)")
            return nil
        }
        print("Vocabulary loaded!\n")
        mpVocabulary = voc

        // Create KeyFrame Database
        let kfdb = KeyFrameDatabase(voc)
        mpKeyFrameDatabase = kfdb

        // Create the Atlas
        if mStrLoadAtlasFromFile.isEmpty {
            print("Initialization of Atlas from scratch ")
            mpAtlas = Atlas(0)
        } else {
            print("Load File")

            // Load the file with an earlier session (E6): LoadAtlas puts the loaded atlas in mpAtlas
            print("Initialization of Atlas from file: \(mStrLoadAtlasFromFile)")
            var isRead = false
            do {
                try LoadAtlas(System.atlasPath(mStrLoadAtlasFromFile))
                isRead = mpAtlas != nil
            } catch {
                print("\(error)")
            }
            if !isRead {
                print("Error to load the file, please try with other session file or vocabulary file")
                return nil
            }

            // A new session in the loaded atlas (E8)
            mpAtlas!.CreateNewMap()
        }
        let atlas = mpAtlas!

        if mSensor == .IMU_STEREO || mSensor == .IMU_MONOCULAR || mSensor == .IMU_RGBD {
            atlas.SetInertialSensor()
        }

        // Create Drawers. These are used by the viewer (E13a: the app reads their Snapshot())
        let frameDrawer = FrameDrawer(atlas)
        let mapDrawer = MapDrawer(atlas, settings)
        mpFrameDrawer = frameDrawer
        mpMapDrawer = mapDrawer

        // Initialize the Tracking (it lives in the calling thread)
        print("Seq. Name: \(strSequence)")
        let tracker = Tracking(self, voc, atlas, kfdb, strSettingsFile, mSensor.rawValue, settings, strSequence)
        tracker.mpFrameDrawer = frameDrawer   // after newParameterLoader: the drawer's `both` follows (didSet)
        tracker.mpMapDrawer = mapDrawer
        mpTracker = tracker

        // Initialize the Local Mapping (run sequentially from Track*, or on its thread: E9)
        let localMapper = LocalMapping(self, atlas, mSensor == .MONOCULAR || mSensor == .IMU_MONOCULAR,
                                       mSensor == .IMU_MONOCULAR || mSensor == .IMU_STEREO || mSensor == .IMU_RGBD,
                                       strSequence)
        mpLocalMapper = localMapper
        localMapper.mThFarPoints = settings.thFarPoints()
        if localMapper.mThFarPoints != 0 {
            print("Discard points further than \(localMapper.mThFarPoints) m from current camera")
            localMapper.mbFarPoints = true
        } else {
            localMapper.mbFarPoints = false
        }

        // Initialize the Loop Closing (run sequentially from Track*, or on its thread: E9)
        let loopCloser = LoopClosing(atlas, kfdb, voc, mSensor != .MONOCULAR, activeLC)
        mpLoopCloser = loopCloser

        // Set pointers between threads
        tracker.SetLocalMapper(localMapper)
        tracker.SetLoopClosing(loopCloser)

        localMapper.SetTracker(tracker)
        localMapper.SetLoopCloser(loopCloser)

        loopCloser.SetTracker(tracker)
        loopCloser.SetLocalMapper(localMapper)

        // Launch the Local Mapping and Loop Closing threads (E9, OrbSlamOptions.threads). The C++ starts them
        // as it creates the two objects; here after the links and thFarPoints are set, so that no thread
        // reads a member the constructor still writes (Swift would race on it). No visible difference.
        if cppThreadsActive {
            mptLocalMapping = CppThread(name: "LocalMapping") { localMapper.RunThread() }
            mptLoopClosing = CppThread(name: "LoopClosing") { loopCloser.RunThread() }
        }

        // The viewer thread (bUseViewer) is not ported: the app draws from FrameDrawer / MapDrawer snapshots (E13b).

        // Fix verbosity
        Verbose.SetTh(.VERBOSITY_QUIET)
    }

    /// The file a settings' System.LoadAtlasFromFile / SaveAtlasToFile name stands for: "./" + name + ".osa"
    /// (System.atlasFileName, as the C++ builds it). Deviation: a name starting with "/" (an absolute path,
    /// which the app needs, as the C++'s ".//abs" is relative to the working folder) gives name + ".osa".
    static func atlasPath(_ name: String) -> String {
        name.hasPrefix("/") ? name + ".osa" : atlasFileName(name)
    }

    /// System::TrackStereo(imLeft, imRight, timestamp, vImuMeas, filename) (E1, E2, E5): rectifies
    /// (Settings' maps) or resizes the grey pair, then as TrackMonocular. Tcw of the frame.
    func TrackStereo(_ imLeft: OrbGrayImage, _ imRight: OrbGrayImage, _ timestamp: Double, _ vImuMeas: [IMU.Point] = [],
                     _ filename: String = "") -> Sophus.SE3f {
        if mSensor != .STEREO && mSensor != .IMU_STEREO {
            fatalError("ERROR: you called TrackStereo but input sensor was not set to Stereo nor Stereo-Inertial.")
        }

        var imLeftToFeed: OrbGrayImage, imRightToFeed: OrbGrayImage
        if let settings = settings_, settings.needToRectify() {
            guard let rectification = settings.rectification() else {
                fatalError("System::TrackStereo: the settings ask for rectification but have no maps")
            }
            (imLeftToFeed, imRightToFeed) = settingsRectifyStereo(imLeft, imRight, rectification)
        } else if let settings = settings_, settings.needToResize() {
            imLeftToFeed = System.resizeLinear(imLeft, settings.newImSize())
            imRightToFeed = System.resizeLinear(imRight, settings.newImSize())
        } else {
            imLeftToFeed = imLeft
            imRightToFeed = imRight
        }
        let tracker = mpTracker!

        // Check mode change
        checkModeChange()

        // Check reset
        checkReset(false)

        if mSensor == .IMU_STEREO {
            for i_imu in 0..<vImuMeas.count {
                tracker.GrabImuData(vImuMeas[i_imu])
            }
        }

        let Tcw = tracker.GrabImageStereo(imLeftToFeed, imRightToFeed, timestamp, filename)

        if !cppThreadsActive { runSequentialThreads() }

        mMutexState.lock()
        defer { mMutexState.unlock() }
        mTrackingState = tracker.mState.rawValue
        mTrackedMapPoints = tracker.mCurrentFrame.mvpMapPoints
        mTrackedKeyPointsUn = tracker.mCurrentFrame.mvKeysUn

        return Tcw
    }

    /// System::TrackRGBD(im, depthmap, timestamp, vImuMeas, filename) (E3, E4). Tcw of the frame.
    func TrackRGBD(_ im: OrbGrayImage, _ depthmap: DepthImage, _ timestamp: Double, _ vImuMeas: [IMU.Point] = [],
                   _ filename: String = "") -> Sophus.SE3f {
        if mSensor != .RGBD && mSensor != .IMU_RGBD {
            fatalError("ERROR: you called TrackRGBD but input sensor was not set to RGBD.")
        }

        var imToFeed = im
        var imDepthToFeed = depthmap
        if let settings = settings_, settings.needToResize() {
            imToFeed = System.resizeLinear(im, settings.newImSize())
            imDepthToFeed = System.resizeLinear(depthmap, settings.newImSize())
        }
        let tracker = mpTracker!

        // Check mode change
        checkModeChange()

        // Check reset
        checkReset(false)

        if mSensor == .IMU_RGBD {
            for i_imu in 0..<vImuMeas.count {
                tracker.GrabImuData(vImuMeas[i_imu])
            }
        }

        let Tcw = tracker.GrabImageRGBD(imToFeed, imDepthToFeed, timestamp, filename)

        if !cppThreadsActive { runSequentialThreads() }

        mMutexState.lock()
        defer { mMutexState.unlock() }
        mTrackingState = tracker.mState.rawValue
        mTrackedMapPoints = tracker.mCurrentFrame.mvpMapPoints
        mTrackedKeyPointsUn = tracker.mCurrentFrame.mvKeysUn
        return Tcw
    }

    /// System::ActivateLocalizationMode (E7): from the next frame on, track without mapping.
    func ActivateLocalizationMode() {
        mMutexMode.lock()
        defer { mMutexMode.unlock() }
        mbActivateLocalizationMode = true
    }

    /// System::DeactivateLocalizationMode (E7)
    func DeactivateLocalizationMode() {
        mMutexMode.lock()
        defer { mMutexMode.unlock() }
        mbDeactivateLocalizationMode = true
    }

    /// The REGISTER_TIMES statistics of the run so far (E10; empty unless OrbSlamOptions.registerTimes): a
    /// copy of the vectors of Tracking, LocalMapping and LoopClosing under their C++ names. Call it when the
    /// threads are at rest (after Shutdown) or accept values that are a moment old (the copy and every
    /// append take timingStatsMutex, so this is safe while the threads run).
    func GetTimingStats() -> TimingStats {
        timingStatsMutex.lock(); defer { timingStatsMutex.unlock() }
        var t = TimingStats()
        if let tr = mpTracker {
            t.vdRectStereo_ms = tr.vdRectStereo_ms
            t.vdResizeImage_ms = tr.vdResizeImage_ms
            t.vdORBExtract_ms = tr.vdORBExtract_ms
            t.vdStereoMatch_ms = tr.vdStereoMatch_ms
            t.vdIMUInteg_ms = tr.vdIMUInteg_ms
            t.vdPosePred_ms = tr.vdPosePred_ms
            t.vdLMTrack_ms = tr.vdLMTrack_ms
            t.vdNewKF_ms = tr.vdNewKF_ms
            t.vdTrackTotal_ms = tr.vdTrackTotal_ms
        }
        if let lm = mpLocalMapper {
            t.vdKFInsert_ms = lm.vdKFInsert_ms
            t.vdMPCulling_ms = lm.vdMPCulling_ms
            t.vdMPCreation_ms = lm.vdMPCreation_ms
            t.vdLBA_ms = lm.vdLBA_ms
            t.vdKFCulling_ms = lm.vdKFCulling_ms
            t.vdLMTotal_ms = lm.vdLMTotal_ms
            t.vdLBASync_ms = lm.vdLBASync_ms
            t.vdKFCullingSync_ms = lm.vdKFCullingSync_ms
            t.vnLBA_edges = lm.vnLBA_edges
            t.vnLBA_KFopt = lm.vnLBA_KFopt
            t.vnLBA_KFfixed = lm.vnLBA_KFfixed
            t.vnLBA_MPs = lm.vnLBA_MPs
            t.nLBA_exec = lm.nLBA_exec
            t.nLBA_abort = lm.nLBA_abort
        }
        if let lc = mpLoopCloser {
            t.vdDataQuery_ms = lc.vdDataQuery_ms
            t.vdEstSim3_ms = lc.vdEstSim3_ms
            t.vdPRTotal_ms = lc.vdPRTotal_ms
            t.vdMergeMaps_ms = lc.vdMergeMaps_ms
            t.vdWeldingBA_ms = lc.vdWeldingBA_ms
            t.vdMergeOptEss_ms = lc.vdMergeOptEss_ms
            t.vdMergeTotal_ms = lc.vdMergeTotal_ms
            t.vnMergeKFs = lc.vnMergeKFs
            t.vnMergeMPs = lc.vnMergeMPs
            t.nMerges = lc.nMerges
            t.vdLoopFusion_ms = lc.vdLoopFusion_ms
            t.vdLoopOptEss_ms = lc.vdLoopOptEss_ms
            t.vdLoopTotal_ms = lc.vdLoopTotal_ms
            t.vnLoopKFs = lc.vnLoopKFs
            t.nLoop = lc.nLoop
            t.vdGBA_ms = lc.vdGBA_ms
            t.vdUpdateMap_ms = lc.vdUpdateMap_ms
            t.vdFGBATotal_ms = lc.vdFGBATotal_ms
            t.vnGBAKFs = lc.vnGBAKFs
            t.vnGBAMPs = lc.vnGBAMPs
            t.nFGBA_exec = lc.nFGBA_exec
            t.nFGBA_abort = lc.nFGBA_abort
        }
        return t
    }

    /// System::InsertRectTime(time): the caller (the example programs of the C++, the app) measures the
    /// time of its own rectification and hands it in. Like the three below, only with
    /// OrbSlamOptions.registerTimes (the C++ has them under #ifdef REGISTER_TIMES), so a caller may call
    /// them always.
    func InsertRectTime(_ time: Double) {
        if OrbSlamOptions.current.registerTimes { cppTimingAppend(time) { mpTracker!.vdRectStereo_ms.append($0) } }
    }

    /// System::InsertResizeTime(time)
    func InsertResizeTime(_ time: Double) {
        if OrbSlamOptions.current.registerTimes { cppTimingAppend(time) { mpTracker!.vdResizeImage_ms.append($0) } }
    }

    /// System::InsertTrackTime(time): one value per frame (vdTrackTotal_ms; TrackStats2File reads it per frame)
    func InsertTrackTime(_ time: Double) {
        if OrbSlamOptions.current.registerTimes { cppTimingAppend(time) { mpTracker!.vdTrackTotal_ms.append($0) } }
    }

    /// TrackMonocular(im, timestamp, vImuMeas, filename): Tcw of the frame (identity if not tracked).
    func TrackMonocular(_ im: OrbGrayImage, _ timestamp: Double, _ vImuMeas: [IMU.Point] = [], _ filename: String = "") -> Sophus.SE3f {
        do {
            mMutexReset.lock()
            defer { mMutexReset.unlock() }
            if mbShutDown {
                return Sophus.SE3f()
            }
        }

        if mSensor != .MONOCULAR && mSensor != .IMU_MONOCULAR {
            fatalError("ERROR: you called TrackMonocular but input sensor was not set to Monocular nor Monocular-Inertial.")
        }

        // imToFeed = im.clone() (OrbGrayImage is a value), resized when the settings ask for it.
        var imToFeed = im
        if let settings = settings_, settings.needToResize() {
            imToFeed = System.resizeLinear(im, settings.newImSize())
        }
        let tracker = mpTracker!

        // Check mode change
        checkModeChange()

        // Check reset
        checkReset(true)

        if mSensor == .IMU_MONOCULAR {
            for i_imu in 0..<vImuMeas.count {
                tracker.GrabImuData(vImuMeas[i_imu])
            }
        }

        let Tcw = tracker.GrabImageMonocular(imToFeed, timestamp, filename)

        if !cppThreadsActive { runSequentialThreads() }

        mMutexState.lock()
        defer { mMutexState.unlock() }
        mTrackingState = tracker.mState.rawValue
        mTrackedMapPoints = tracker.mCurrentFrame.mvpMapPoints
        mTrackedKeyPointsUn = tracker.mCurrentFrame.mvKeysUn

        return Tcw
    }

    /// cv::resize(im, dst, size) (INTER_LINEAR) of System::TrackMonocular / TrackStereo's needToResize branch.
    static func resizeLinear(_ im: OrbGrayImage, _ size: (width: Int, height: Int)) -> OrbGrayImage {
        if im.isEmpty || size.width <= 0 || size.height <= 0 { return OrbGrayImage() }
        var out = [UInt8](repeating: 0, count: size.width * size.height)
        im.pixels.withUnsafeBufferPointer { src in
            out.withUnsafeMutableBufferPointer { dst in
                orbcvSwift_resize_linear(src.baseAddress!, Int32(im.width), Int32(im.height), Int32(im.width),
                                         dst.baseAddress!, Int32(size.width), Int32(size.height), Int32(size.width))
            }
        }
        return OrbGrayImage(width: size.width, height: size.height, pixels: out)
    }

    /// cv::resize(depthmap, dst, size) (INTER_LINEAR) of System::TrackRGBD's needToResize branch, for a CV_16UC1 or
    /// CV_32FC1 depth image. The result is bit-exact with the OpenCV the C++ is built with (arm64, no IPP; checked
    /// by scripts/oss_check/system/depth_resize): OpenCV's generic resize with float weights (resizeGeneric_:
    /// xofs / alpha / beta as `(float)((d + 0.5) * scale - 0.5)`, borders clamped as it does) and the way the
    /// compiled code rounds: the horizontal pass is plain products and a sum in the 4-wide vector part
    /// (columns below xmax / 4 * 4) and a fused multiply-add in the scalar tail, the vertical pass is fused
    /// everywhere, 16-bit output is rounded to nearest even and clamped (saturate_cast<ushort>); a
    /// reduction by exactly 2 in both directions takes OpenCV's INTER_AREA path (the sum of four pixels
    /// times 0.25f, or (sum + 2) >> 2 for 16 bit); the same size is a copy.
    static func resizeLinear(_ im: DepthImage, _ size: (width: Int, height: Int)) -> DepthImage {
        let sw = im.width, sh = im.height
        if sw == 0 || sh == 0 || size.width <= 0 || size.height <= 0 {
            return .f32(FloatImage())
        }
        switch im {
        case .u16(_, _, let px):
            if sw == size.width && sh == size.height { return im }
            let out = resizeLinearFloat(px.map { Float($0) }, sw, sh, size.width, size.height, ushortOut: true)
            return .u16(width: size.width, height: size.height, pixels: out.map { UInt16($0) })
        case .f32(let f):
            if sw == size.width && sh == size.height { return im }
            let out = resizeLinearFloat(f.pixels, sw, sh, size.width, size.height, ushortOut: false)
            return .f32(FloatImage(width: size.width, height: size.height, pixels: out))
        }
    }

    /// The single-channel INTER_LINEAR core of resizeLinear(DepthImage): float samples in, float samples out
    /// (whole numbers in 0...65535 with ushortOut).
    static func resizeLinearFloat(_ src: [Float], _ sw: Int, _ sh: Int, _ dw: Int, _ dh: Int,
                                  ushortOut: Bool) -> [Float] {
        let scaleX = Double(sw) / Double(dw), scaleY = Double(sh) / Double(dh)
        var out = [Float](repeating: 0, count: dw * dh)

        // is_area_fast with a reduction by 2: `interpolation = INTER_AREA` (ResizeAreaFast_)
        if sw == 2 * dw && sh == 2 * dh {
            for y in 0..<dh {
                for x in 0..<dw {
                    let a = src[(2 * y) * sw + 2 * x], b = src[(2 * y) * sw + 2 * x + 1]
                    let c = src[(2 * y + 1) * sw + 2 * x], e = src[(2 * y + 1) * sw + 2 * x + 1]
                    if ushortOut {
                        out[y * dw + x] = Float((Int(a) + Int(b) + Int(c) + Int(e) + 2) >> 2)
                    } else {
                        out[y * dw + x] = ((a + b) + (c + e)) * 0.25
                    }
                }
            }
            return out
        }

        // xofs, alpha (ksize 2) and xmax, as resize() computes them
        var xofs = [Int](repeating: 0, count: dw)
        var alpha0 = [Float](repeating: 0, count: dw)
        var alpha1 = [Float](repeating: 0, count: dw)
        var xmax = dw
        for dx in 0..<dw {
            var fx = Float((Double(dx) + 0.5) * scaleX - 0.5)
            var sx = Int(floor(Double(fx)))
            fx -= Float(sx)
            if sx < 0 {
                fx = 0
                sx = 0
            }
            if sx + 1 >= sw {
                xmax = min(xmax, dx)
                if sx >= sw - 1 {
                    fx = 0
                    sx = sw - 1
                }
            }
            xofs[dx] = sx
            alpha0[dx] = 1 - fx
            alpha1[dx] = fx
        }
        let xvec = (xmax / 4) * 4

        // HResizeLinear of one source row
        func hresize(_ sy: Int, _ d: inout [Float]) {
            let base = sy * sw
            for dx in 0..<dw {
                let sx = xofs[dx]
                if dx < xvec {
                    d[dx] = src[base + sx] * alpha0[dx] + src[base + sx + 1] * alpha1[dx]
                } else if dx < xmax {
                    d[dx] = (src[base + sx] as Float).fusedMultiplyAdd(alpha0[dx], src[base + sx + 1] * alpha1[dx])
                } else {
                    d[dx] = src[base + sx]
                }
            }
        }

        var rows = [[Float]](repeating: [Float](repeating: 0, count: dw), count: 2)
        var prevSy = [-1, -1]
        for dy in 0..<dh {
            var fy = Float((Double(dy) + 0.5) * scaleY - 0.5)
            let sy0 = Int(floor(Double(fy)))
            fy -= Float(sy0)
            let b0 = 1 - fy, b1 = fy
            // the two source rows (clipped to the image), reusing the one computed last time
            let sy = [min(max(sy0, 0), sh - 1), min(max(sy0 + 1, 0), sh - 1)]
            var fresh = [[Float]?](repeating: nil, count: 2)
            for k in 0..<2 {
                if prevSy[k] == sy[k] { fresh[k] = rows[k] }
                else if k == 0 && prevSy[1] == sy[0] { fresh[k] = rows[1] }
            }
            for k in 0..<2 where fresh[k] == nil {
                var r = [Float](repeating: 0, count: dw)
                hresize(sy[k], &r)
                fresh[k] = r
            }
            rows = [fresh[0]!, fresh[1]!]
            prevSy = sy
            // VResizeLinear: fused everywhere
            for x in 0..<dw {
                var v = rows[0][x].fusedMultiplyAdd(b0, rows[1][x] * b1)
                if ushortOut {
                    v = Float(min(max(Int(v.rounded(.toNearestOrEven)), 0), 65535))
                }
                out[dy * dw + x] = v
            }
        }
        return out
    }

    /// The "Check mode change" block of System::TrackMonocular / TrackStereo / TrackRGBD (E7).
    private func checkModeChange() {
        mMutexMode.lock()
        defer { mMutexMode.unlock() }
        if mbActivateLocalizationMode {
            let lm = mpLocalMapper!
            lm.RequestStop()

            // Wait until Local Mapping has effectively stopped (sequential: RequestStop has already run the
            // mapper's turn, see the header; only a mapper thread can still change isStopped).
            while !lm.isStopped() && cppThreadsActive && mptLocalMapping != nil {
                usleep(1000)
            }

            mpTracker!.InformOnlyTracking(true)
            mbActivateLocalizationMode = false
        }
        if mbDeactivateLocalizationMode {
            mpTracker!.InformOnlyTracking(false)
            mpLocalMapper!.Release()
            mbDeactivateLocalizationMode = false
        }
    }

    /// The "Check reset" block of System::Track* (`monocular`: TrackMonocular's message).
    private func checkReset(_ monocular: Bool) {
        mMutexReset.lock()
        defer { mMutexReset.unlock() }
        if mbReset {
            mpTracker!.Reset()
            mbReset = false
            mbResetActiveMap = false
        } else if mbResetActiveMap {
            if monocular { print("SYSTEM-> Reseting active map in monocular case") }
            mpTracker!.ResetActiveMap()
            mbResetActiveMap = false
        }
    }

    /// After the grab: the "threads" run one pass each (PORTING.md section 2), the local mapper with the
    /// latency of mMapperLatencyFrames.
    private func runSequentialThreads() {
        let lm = mpLocalMapper!
        if mnMapperBusyFrames > 0 && lm.HasPendingPass() {
            mnMapperBusyFrames -= 1
        } else {
            mnMapperBusyFrames = 0
        }
        if mnMapperBusyFrames == 0 && mMapperLatencyFrames > 0 && lm.KeyframesInQueue() > 0 && !mbMapperTookQueue {
            // The mapper takes the new keyframe(s) and is busy while the next frames are tracked
            // (LocalMapping::Run's SetAcceptKeyFrames(false)); the start of its pass runs at once.
            mnMapperBusyFrames = mMapperLatencyFrames
            mbMapperTookQueue = true
            lm.RunHead(mMapperImmediateSteps)
        }
        if mnMapperBusyFrames > 0 {
            lm.SetAcceptKeyFrames(false)
        } else {
            lm.Run()
            mbMapperTookQueue = false
        }
        mpLoopCloser!.Run()
    }

    /// How many frames the local mapper's work on new keyframes overlaps with tracking: 0 runs the
    /// mapper right after the frame that inserted them (PORTING.md section 2 as first written); n > 0
    /// runs it after the next n frames, which Tracking tracks with AcceptKeyFrames() false, as the
    /// threaded C++ does while its mapper processes a keyframe (about 70 to 150 ms on the Mac; frames
    /// come every 33 ms). 2 matched the C++ keyframe counts best (system check, scripts/oss_check/system).
    var mMapperLatencyFrames: Int = 2
    /// With mMapperLatencyFrames > 0: the part of the mapper's pass that runs at once when it takes a
    /// keyframe (LocalMapping.RunHead): 0 nothing, 1 ProcessNewKeyFrame, 2 also MapPointCulling and
    /// CreateNewMapPoints. The rest (SearchInNeighbors, local BA, InitializeIMU, KeyFrameCulling, the
    /// loop closer's queue) follows after the latency.
    var mMapperImmediateSteps: Int = 2
    /// Frames the mapper is still busy with the keyframes it took (0: idle).
    private var mnMapperBusyFrames = 0
    private var mbMapperTookQueue = false

    /// MapChanged(): true if there was a big map change (loop closure, global BA) since the last call.
    var mnLastBigChangeIdx: Int = 0
    func MapChanged() -> Bool {
        let curn = mpAtlas!.GetLastBigChangeIdx()
        if mnLastBigChangeIdx < curn {
            mnLastBigChangeIdx = curn
            return true
        } else {
            return false
        }
    }
    func Reset() { mMutexReset.sync { mbReset = true } }
    func ResetActiveMap() { mMutexReset.sync { mbResetActiveMap = true } }
    func Shutdown() {
        mMutexReset.sync { mbShutDown = true }
        print("Shutdown")
        // Sequential: the keyframe the mapper is still working on (mMapperLatencyFrames) is finished first.
        if !cppThreadsActive, let lm = mpLocalMapper, lm.HasPendingPass() {
            lm.Run()
            mpLoopCloser?.Run()
        }
        mpLocalMapper?.RequestFinish()
        mpLoopCloser?.RequestFinish()

        // Wait until all threads have effectively stopped. The C++ has this loop commented out (it would not
        // end while a global BA runs); here it is needed before the atlas is saved or the threads are joined.
        // Bounded (30 s) so that a thread that never ends does not hang the caller; Release then keeps
        // everything alive. Sequential: both are finished at once.
        if cppThreadsActive {
            var waited = 0
            while waited < 6000 {
                let lmFinished = mpLocalMapper?.isFinished() ?? true
                let lcFinished = mpLoopCloser?.isFinished() ?? true
                // a running global BA only matters when the atlas is saved (it changes the map)
                let gbaRunning = !mStrSaveAtlasToFile.isEmpty && (mpLoopCloser?.isRunningGBA() ?? false)
                if lmFinished && lcFinished && !gbaRunning { break }
                cppUsleep(5000)
                waited += 1
            }
            if waited >= 6000 { print("Shutdown: the mapping or loop closing thread did not finish within 30 s") }
        }

        if !mStrSaveAtlasToFile.isEmpty {
            Verbose.PrintMess("Atlas saving to file " + mStrSaveAtlasToFile, .VERBOSITY_NORMAL)
            do {
                try SaveAtlas(System.atlasPath(mStrSaveAtlasToFile))
            } catch {
                // the C++ prints and goes on
                print("Error to save the atlas: \(error)")
            }
        }

        // #ifdef REGISTER_TIMES: mpTracker->PrintTimeStats() (prints to the console, no files; the app reads
        // GetTimingStats)
        if OrbSlamOptions.current.registerTimes {
            GetTimingStats().PrintTimeStats(nil, atlas: mpAtlas)
        }
    }
    func isShutDown() -> Bool { mbShutDown }

    /// The "biggest map" of the savers: the first of GetAllMaps with the most keyframes (strict >).
    private func biggestMap(_ verbose: Bool) -> Map? {
        let vpMaps = mpAtlas!.GetAllMaps()
        var numMaxKFs = 0
        var pBiggerMap: Map? = nil
        if verbose { print("There are \(vpMaps.count) maps in the atlas") }
        for pMap in vpMaps {
            if verbose { print("  Map \(pMap.GetId()) has \(pMap.GetAllKeyFrames().count) KFs") }
            if pMap.GetAllKeyFrames().count > numMaxKFs {
                numMaxKFs = pMap.GetAllKeyFrames().count
                pBiggerMap = pMap
            }
        }
        return pBiggerMap
    }

    /// One line "%.6f(1e9*t) x y z qx qy qz qw": setprecision(6) for the time, setprecision(9) for the pose.
    private static func poseLine(_ time: Double, _ T: Sophus.SE3f) -> String {
        let q = T.unit_quaternion()
        let t = T.translation()
        return String(format: "%.6f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", time,
                      Double(t.x), Double(t.y), Double(t.z), Double(q.x), Double(q.y), Double(q.z), Double(q.w))
    }

    /// SaveTrajectoryEuRoC(filename): every tracked frame relative to its reference keyframe, in the
    /// biggest map, expressed relative to its first keyframe (Twb0).
    func SaveTrajectoryEuRoC(_ filename: String) {
        print("\nSaving trajectory to \(filename) ...")

        guard let pBiggerMap = biggestMap(true) else {
            // The C++ dereferences an uninitialised pointer here.
            print("There is not a map!!")
            return
        }

        var vpKFs = pBiggerMap.GetAllKeyFrames()
        vpKFs.sort(by: KeyFrame.lId)   // unique ids: any sort gives the C++ order

        // Transform all keyframes so that the first keyframe is at the origin.
        let inertial = mSensor == .IMU_MONOCULAR || mSensor == .IMU_STEREO || mSensor == .IMU_RGBD
        let Twb0: Sophus.SE3f
        if inertial {
            Twb0 = vpKFs[0].GetImuPose()
        } else {
            Twb0 = vpKFs[0].GetPoseInverse()
        }

        var out = ""
        let tracker = mpTracker!
        for i in 0..<tracker.mlRelativeFramePoses.count {
            if tracker.mlbLost[i] { continue }

            var pKF = tracker.mlpReferences[i]
            var Trw = Sophus.SE3f()

            // If the reference keyframe was culled, traverse the spanning tree to get a suitable keyframe.
            if pKF == nil { continue }

            while let k = pKF, k.isBad() {
                Trw = Trw * k.mTcp
                pKF = k.GetParent()
            }

            guard let kf = pKF, kf.GetMap() === pBiggerMap else { continue }

            Trw = Trw * kf.GetPose() * Twb0   // Tcp*Tpw*Twb0=Tcb0 where b0 is the new world reference

            if inertial {
                let Twb = (kf.mImuCalib.mTbc * tracker.mlRelativeFramePoses[i] * Trw).inverse()
                out += System.poseLine(1e9 * tracker.mlFrameTimes[i], Twb)
            } else {
                let Twc = (tracker.mlRelativeFramePoses[i] * Trw).inverse()
                out += System.poseLine(1e9 * tracker.mlFrameTimes[i], Twc)
            }
        }
        FileManager.default.createFile(atPath: filename, contents: out.data(using: .utf8))
        print("\nEnd of saving trajectory to \(filename) ...")
    }

    /// SaveKeyFrameTrajectoryEuRoC(filename): the keyframes of the biggest map.
    func SaveKeyFrameTrajectoryEuRoC(_ filename: String) {
        print("\nSaving keyframe trajectory to \(filename) ...")

        guard let pBiggerMap = biggestMap(false) else {
            print("There is not a map!!")
            return
        }

        var vpKFs = pBiggerMap.GetAllKeyFrames()
        vpKFs.sort(by: KeyFrame.lId)

        var out = ""
        for pKF in vpKFs {
            if pKF.isBad() { continue }
            if mSensor == .IMU_MONOCULAR || mSensor == .IMU_STEREO || mSensor == .IMU_RGBD {
                out += System.poseLine(1e9 * pKF.mTimeStamp, pKF.GetImuPose())
            } else {
                out += System.poseLine(1e9 * pKF.mTimeStamp, pKF.GetPoseInverse())
            }
        }
        FileManager.default.createFile(atPath: filename, contents: out.data(using: .utf8))
    }

    func GetTrackingState() -> Int {
        mMutexState.lock(); defer { mMutexState.unlock() }
        return mTrackingState
    }
    func GetAtlas() -> Atlas? { mpAtlas }
    /// WaitForThreads(seconds): true once the mapper and the loop closer have finished and no global BA runs
    /// (polled every 5 ms for `seconds`). Sequentially the "threads" are always at rest.
    func WaitForThreads(_ seconds: Double) -> Bool {
        if !cppThreadsActive { return true }
        for _ in 0..<Int(seconds * 200) {
            if mpLocalMapper!.isFinished() && mpLoopCloser!.isFinished() && !mpLoopCloser!.isRunningGBA() {
                return true
            }
            cppUsleep(5000)
        }
        return false
    }
    /// Release(): joins the threads (E9), frees keyframes, map points, maps (breaks their reference cycles),
    /// database and vocabulary.
    func Release() {
        // Only with the threads at rest: otherwise everything stays, as upstream leaves it.
        if !mbShutDown || !WaitForThreads(2) { return }
        mptLocalMapping?.join()
        mptLoopClosing?.join()
        mptLocalMapping = nil
        mptLoopClosing = nil
        mpAtlas?.releaseAll()
        mpTracker?.Release()
        // The links between the three "threads" are strong references: cut them.
        mpTracker?.mpLocalMapper = nil
        mpTracker?.mpLoopClosing = nil
        mpLocalMapper?.mpTracker = nil
        mpLocalMapper?.mpLoopCloser = nil
        mpLoopCloser?.mpTracker = nil
        mpLoopCloser?.mpLocalMapper = nil
        mpKeyFrameDatabase = nil
        mpVocabulary = nil
    }

    func GetTrackedMapPoints() -> [MapPoint?] {
        mMutexState.lock(); defer { mMutexState.unlock() }
        return mTrackedMapPoints
    }
    func GetTrackedKeyPointsUn() -> [ORBKeyPoint] {
        mMutexState.lock(); defer { mMutexState.unlock() }
        return mTrackedKeyPointsUn
    }
    func GetTimeFromIMUInit() -> Double {
        let aux = mpLocalMapper!.GetCurrKFTime() - mpLocalMapper!.mFirstTs
        if aux > 0.0 && mpAtlas!.isImuInitialized() {
            return mpLocalMapper!.GetCurrKFTime() - mpLocalMapper!.mFirstTs
        } else {
            return 0.0
        }
    }
    func isLost() -> Bool {
        if !mpAtlas!.isImuInitialized() {
            return false
        } else {
            return mpTracker!.mState == .LOST
        }
    }
    func isFinished() -> Bool { GetTimeFromIMUInit() > 0.1 }
    func ChangeDataset() {
        if mpAtlas!.GetCurrentMap().KeyFramesInMap() < 12 {
            mpTracker!.ResetActiveMap()
        } else {
            mpTracker!.CreateMapInAtlas()
        }
        mpTracker!.NewDataset()
    }
    func GetImageScale() -> Float { mpTracker?.GetImageScale() ?? 1 }
}

private extension Float {
    /// self * a + c in one rounding (fmaf)
    @inline(__always) func fusedMultiplyAdd(_ a: Float, _ c: Float) -> Float { c.addingProduct(self, a) }
}
