//
//  OrbSlamPass.swift
//  PhoneVIO
//
//  ORB-SLAM3 on a finished recording, on the phone: the stored video and IMU are read
//  back as for our own pass (RecordingReader.swift) and handed to ORB-SLAM3 (monocular-inertial), its Swift
//  port in OrbSlamSwift/ (until 5 Dec 2026 a C++ build of ORB-SLAM3 as a framework; no C++ is
//  left in the app). What comes back is put in the same form as the
//  result of our own odometry, so the same views and the same export show it.
//
//  What was kept from before the recording (preroll/, see PrerollRecorder.swift) goes in
//  first, as in our own pass: ORB-SLAM3 then starts the recording with the map and
//  the IMU initialisation it built while the phone was aimed. The path starts with the
//  recording all the same.
//
//  ORB-SLAM3 runs as it is: our plain 1:1 Swift port of upstream ORB-SLAM3 (commit 4452a3c),
//  every option of OrbSlamOptions off (OrbSlamSwift/README.md). Results stored by earlier versions
//  of the port stay readable and are shown as "ORB-SLAM3 (older port)" (`MethodNames.orbSlamShown`).
//
//  The port is under the GPLv3, as ORB-SLAM3.
//

import Foundation
import AVFoundation
import CoreVideo
import CoreGraphics
import simd

struct OrbSlamPassResult {
    var ns: [Double]                 // frame times on the IMU clock
    var p: [V3]                      // camera in the world, metres
    var q: [simd_quatd]              // world <- camera
    var points: [V3]
    var up: V3?
    var frames: Int                  // frames of the recording handed over
    var located: Int                 // of those, located by ORB-SLAM3 when they came in
    var preroll = 0.0                // s from before the recording that went in
    var maps: Int
    var keyframes: Int
    var delay: Double
    var loadSeconds: Double
    var trackSeconds: Double
    var pathLength: Double
    var fastest = 0.0                // m/s, the highest speed over half a second of the path
    // Time spent [s], for the timing beside the result (PassTiming): in the decoder, making the
    // 8-bit working images, in ORB-SLAM3 per frame, and in its shutdown and saving at the end.
    var decodeSeconds = 0.0
    var reduceSeconds = 0.0
    var slamSeconds = 0.0
    var finishSeconds = 0.0
    var framesDecoded = 0
}

let orbSlamAvailable: Bool = Bundle.main.url(forResource: "ORBvoc", withExtension: "bin") != nil

/// The settings file ORB-SLAM3 reads, for a pinhole camera of the given size (as
/// phonevio writes it on the Mac; noise values are its generic ones for phones).
func orbSlamSettings(width: Int, height: Int, fx: Double, fy: Double, cx: Double, cy: Double, fps: Double,
                     imuRate: Double, mounting: M3, loopClosing: Bool = true) -> String {
    // Camera to body (IMU): the columns of `mounting` are the camera axes in device axes.
    var rows: [String] = []
    for r in 0..<3 { rows.append(String(format: "%.8f, %.8f, %.8f, 0.00000000", mounting[0, r], mounting[1, r], mounting[2, r])) }
    rows.append("0.00000000, 0.00000000, 0.00000000, 1.00000000")
    return """
    %YAML:1.0
    File.version: "1.0"

    Camera.type: "PinHole"
    Camera1.fx: \(String(format: "%.4f", fx))
    Camera1.fy: \(String(format: "%.4f", fy))
    Camera1.cx: \(String(format: "%.4f", cx))
    Camera1.cy: \(String(format: "%.4f", cy))
    Camera1.k1: 0.0
    Camera1.k2: 0.0
    Camera1.p1: 0.0
    Camera1.p2: 0.0

    Camera.width: \(width)
    Camera.height: \(height)
    Camera.fps: \(Int(fps.rounded()))
    Camera.RGB: 1

    loopClosing: \(loopClosing ? 1 : 0)

    IMU.T_b_c1: !!opencv-matrix
       rows: 4
       cols: 4
       dt: f
       data: [\(rows.joined(separator: ",\n         "))]

    IMU.NoiseGyro: 2.4e-03
    IMU.NoiseAcc: 1.6e-02
    IMU.GyroWalk: 2.0e-05
    IMU.AccWalk: 5.5e-05
    IMU.Frequency: \(String(format: "%.1f", imuRate))

    ORBextractor.nFeatures: 1500
    ORBextractor.scaleFactor: 1.2
    ORBextractor.nLevels: 8
    ORBextractor.iniThFAST: 20
    ORBextractor.minThFAST: 7

    Viewer.KeyFrameSize: 0.05
    Viewer.KeyFrameLineWidth: 1.0
    Viewer.GraphLineWidth: 0.9
    Viewer.PointSize: 2.0
    Viewer.CameraSize: 0.08
    Viewer.CameraLineWidth: 3.0
    Viewer.ViewpointX: 0.0
    Viewer.ViewpointY: -0.7
    Viewer.ViewpointZ: -3.5
    Viewer.ViewpointF: 500.0

    """.split(separator: "\n", omittingEmptySubsequences: false).map { $0.hasPrefix("    ") ? String($0.dropFirst(4)) : String($0) }
        .joined(separator: "\n")
}

/// What ORB-SLAM3 is started with, before its first frame: the camera's intrinsics (median
/// of the rows, camera pixels), the median spacing of the rows and of the IMU samples (its
/// settings' rates, and how far apart the frames handed over are), and the camera delay
/// (frame times behind the IMU clock [s]). After the recording they come from the whole
/// recording; while recording (`DuringRecordingOrbSlam`) from what is written so far.
struct OrbSlamStart: Equatable {
    var fx: Double, fy: Double, cx: Double, cy: Double
    var frameSpacing: Double
    var imuSpacing: Double
    var delay: Double

    /// "ORB-SLAM3 intrinsics from the first seconds" (ResultSettings.orbSlam3EarlyIntrinsics): the
    /// rows and IMU samples up to this many s after the recording's first row (the whole recording
    /// if shorter), in both the pass after the recording and the work during it.
    static let earlySeconds = 10.0

    /// From the rows of odometry.csv and the IMU's times, as the pass after the recording takes them.
    /// `firstSeconds`: only the rows (and IMU samples) up to that many s after the first row
    /// (`earlySeconds`, the same in the work during the recording); nil: all of them.
    init?(frames all: [String: [Double]], imuT allImuT: [Double], delay: Double, firstSeconds: Double? = nil) {
        var frames = all, imuT = allImuT
        // A trimmed recording's rows before its stretch have the time -infinity (`RecordingTrim.framesForPass`):
        // they are left out here, so that the start is taken from the stretch.
        if let t = all["timestamp"], let kept = t.firstIndex(where: { $0.isFinite }), kept > 0 {
            for (k, v) in all where v.count == t.count { frames[k] = Array(v[kept...]) }
        }
        if let s = firstSeconds, let t = frames["timestamp"], let t0 = t.first {
            let n = t.firstIndex { $0 > t0 + s } ?? t.count
            for (k, v) in frames where v.count == t.count { frames[k] = Array(v[0..<n]) }
            imuT = allImuT.filter { $0 <= t0 + s }
        }
        guard let frameT = frames["timestamp"], frameT.count >= 10, imuT.count >= 10 else { return nil }
        func middle(_ name: String) -> Double? { frames[name].map { median($0.filter { $0.isFinite }) } }
        guard let fx = middle("fx"), let fy = middle("fy"), let cx = middle("cx"), let cy = middle("cy"), fx.isFinite else { return nil }
        var dts: [Double] = [], imuDts: [Double] = []
        for k in 1..<frameT.count { dts.append(frameT[k] - frameT[k - 1]) }
        for i in 1..<imuT.count { imuDts.append(imuT[i] - imuT[i - 1]) }
        self.fx = fx; self.fy = fy; self.cx = cx; self.cy = cy
        frameSpacing = median(dts); imuSpacing = median(imuDts)
        self.delay = delay
    }

    var json: [String: Any] {
        ["fx": fx, "fy": fy, "cx": cx, "cy": cy, "frame_spacing_s": frameSpacing, "imu_spacing_s": imuSpacing, "delay_s": delay]
    }
}

/// ORB-SLAM3 as the passes use it (monocular-inertial): the Swift port (`OrbSlamPort`), made by
/// `makeOrbSlamEngine`. Until 5 Dec 2026 the C++ framework stood behind these calls.
protocol OrbSlamEngine: AnyObject {
    /// One frame: 8 bit, `width` x `height`, rows packed; `imu`: the samples since the frame
    /// before, 7 numbers each (time, specific force x y z [m/s^2], gyro x y z [rad/s]).
    /// Returns whether the frame was located when it came in.
    func track(_ gray: [UInt8], width: Int, height: Int, time: Double, imu: [Double]) -> Bool
    var mapCount: Int { get }
    var keyframeCount: Int { get }
    /// Stops its threads and waits for them; then the path and the map can be read.
    func shutdown()
    /// The path of all frames, as ORB-SLAM3's examples write it (time [ns] x y z qx qy qz qw);
    /// false if no map was ever built.
    func saveTrajectory(to url: URL) -> Bool
    /// The points of the map the path is saved for, x y z each, in the path's frame.
    func mapPoints() -> [Float]
}

/// Whether this build has an ORB-SLAM3 to run (always, since the Swift port is part of the app).
let orbSlamEngineBuilt = true

/// Makes the engine that runs ORB-SLAM3 in this build; replaced for checks on a Mac
/// (scripts/semilive_check). Arguments: vocabulary, settings file text, and s to wait while another
/// engine runs (nil: as long as it takes); nil comes back if it still runs.
var orbSlamEngineMaker: (URL, String, Double?) throws -> OrbSlamEngine? = makeOrbSlamEngine

/// The engine of this build, started with ORB-SLAM3's settings (the text of its YAML file).
/// One runs at a time (the port keeps its options and some state per process): this waits up to
/// `wait` s for the one before to end and returns nil if it has not. Throws if the vocabulary or
/// the settings cannot be read.
func makeOrbSlamEngine(vocabulary: URL, settings: String, wait: Double?) throws -> OrbSlamEngine? {
    try OrbSlamPort(vocabulary: vocabulary, settings: settings, wait: wait)
}

/// The Swift port of ORB-SLAM3 (OrbSlamSwift/), called as the pass called the C++ framework until
/// 5 Dec 2026, with what the C interface of the C++ framework the app used until 5 Dec 2026 did
/// around ORB-SLAM3:
/// - before each System, everything ORB-SLAM3 keeps per process is set back (`OrbSlamProcess.reset`:
///   random numbers, the ids, Frame's intrinsics), so that each run equals a run in a fresh process
///   (the C interface set back only Frame's intrinsics);
/// - a frame with fewer than two IMU samples since the frame handed before it is held back and its
///   samples go to the next one (ORB-SLAM3, C++ and port alike, skips the preintegration of such a
///   frame and then reads the one never made, after the IMU initialisation: a crash). The very first
///   frame comes without samples;
/// - nothing is saved without a keyframe (ORB-SLAM3's saver reads the first keyframe unchecked);
/// - the map points are those of the map with the most keyframes, in the frame of the saved path
///   (the device at that map's first keyframe).
final class OrbSlamPort: OrbSlamEngine {
    private static let one = DispatchSemaphore(value: 1)
    private let slam: System
    private var held: [IMU.Point] = []    // IMU samples of frames held back, for the next frame
    private var started = false, stopped = false
    private var state = -1                // Tracking's state after the last frame tracked (-1: not ready)

    init?(vocabulary: URL, settings text: String, wait: Double?) throws {
        if let w = wait {
            guard OrbSlamPort.one.wait(timeout: .now() + w) == .success else { return nil }
        } else {
            OrbSlamPort.one.wait()
        }
        let settings = FileManager.default.temporaryDirectory.appendingPathComponent("orbslam3_settings_\(getpid()).yaml")
        do { try text.write(to: settings, atomically: true, encoding: .utf8) } catch { OrbSlamPort.one.signal(); throw error }
        OrbSlamProcess.reset()
        // ORB-SLAM3 as it is: every option of the port off (the plain port, 5 Dec 2026).
        guard let made = System(vocabulary.path, settings.path, .IMU_MONOCULAR, false, options: OrbSlamOptions()) else {
            OrbSlamPort.one.signal()
            throw RecordingPassError.missing("the vocabulary or the settings of ORB-SLAM3")
        }
        slam = made
    }

    deinit {
        shutdown()
        // Release leaves the keyframes of maps cleared by a reset and the keyframe database's (with the
        // vocabulary) behind: some 70-100 MB per run (app phase check, 5 Dec 2026). Cut them first.
        OrbSlamProcess.releaseCycles(slam)
        slam.Release()
        OrbSlamPort.one.signal()
    }

    func track(_ gray: [UInt8], width: Int, height: Int, time: Double, imu: [Double]) -> Bool {
        if stopped { return false }
        for i in stride(from: 0, to: imu.count - 6, by: 7) {
            held.append(IMU.Point(Float(imu[i + 1]), Float(imu[i + 2]), Float(imu[i + 3]),
                                  Float(imu[i + 4]), Float(imu[i + 5]), Float(imu[i + 6]), imu[i]))
        }
        if started && held.count < 2 { return state == 2 }
        let samples = held
        held = []
        started = true
        _ = slam.TrackMonocular(OrbGrayImage(width: width, height: height, pixels: gray), time, samples)
        state = slam.GetTrackingState()
        return state == 2   // Tracking::OK
    }

    var mapCount: Int { slam.GetAtlas()?.CountMaps() ?? 0 }
    // Atlas.KeyFramesInMap unwraps the current map (the C++ reads it through a null pointer).
    var keyframeCount: Int { slam.GetAtlas().map { $0.mpCurrentMap == nil ? 0 : $0.KeyFramesInMap() } ?? 0 }

    /// What ORB-SLAM3's viewer would draw now (FrameDrawer and MapDrawer, OrbSlamSwift E13a), for the
    /// app's views. Only on the thread that calls `track`, between two frames: in the sequential default
    /// the port's mutexes do nothing (CppMutex), so a snapshot taken meanwhile on another thread races
    /// the tracker on its arrays. Nil while the atlas has no current map: MapDrawer.Snapshot would then
    /// create one (Atlas.GetCurrentMap), which counts the map ids on and so changes the result, and
    /// FrameDrawer.Snapshot would unwrap it (Atlas.KeyFramesInMap). Taking snapshots changes nothing
    /// else of ORB-SLAM3 (the drawers only copy). The map's snapshot has everything the viewer's menu can
    /// show (keyframes, the three graphs, the inertial links, the last local BA's keyframes); the views
    /// choose (E13b, `OrbSlamMapCanvas`).
    func drawings() -> (frame: FrameDrawerSnapshot, map: MapDrawerSnapshot)? {
        guard !stopped, let atlas = slam.GetAtlas(), atlas.mpCurrentMap != nil,
              let frame = slam.mpFrameDrawer, let map = slam.mpMapDrawer else { return nil }
        return (frame.Snapshot(), map.Snapshot(true, true, true, true))
    }

    /// ORB-SLAM3's viewer after the frame just tracked (E13b, `OrbSlamViewerShot`), with the same rule as
    /// `drawings`: only on the thread that calls `track`, between two frames. Besides the drawers' data it
    /// reads what the C++ viewer reads of the tracker (its state, the localisation mode, whether the IMU is
    /// initialised, for the top view) and the tracker's reference keyframe, which the app marks. While
    /// ORB-SLAM3 initialises, the initialisation matches are read from the tracker as FrameDrawer::Update
    /// reads them: the C++ calls Update only in its tracking branch (the call in the initialisation branch is
    /// commented out in Tracking.cc), so its own viewer says "WAITING FOR IMAGES" then and draws no lines.
    /// `gray`: the frame as handed over, drawn as DrawFrame draws it (`orbSlamFramePicture`).
    func viewerShot(gray: [UInt8], width: Int, height: Int) -> OrbSlamViewerShot? {
        guard let d = drawings(), let tracker = slam.mpTracker, let atlas = slam.GetAtlas() else { return nil }
        var shot = OrbSlamViewerShot()
        shot.frame = d.frame
        shot.map = d.map
        shot.state = tracker.mState.rawValue
        if tracker.mState == .NOT_INITIALIZED {
            shot.frame.state = Tracking.eTrackingState.NOT_INITIALIZED.rawValue
            shot.frame.currentKeys = tracker.mCurrentFrame.mvKeys
            shot.frame.iniKeys = tracker.mbReadyToInitializate ? tracker.mInitialFrame.mvKeys : []
            shot.frame.iniMatches = tracker.mbReadyToInitializate ? tracker.mvIniMatches : []
        }
        shot.referenceKF = tracker.mpReferenceKF?.mnId
        shot.imuInitialised = atlas.isImuInitialized()
        shot.onlyTracking = tracker.mbOnlyTracking
        if let md = slam.mpMapDrawer {
            shot.keyFrameSize = md.mKeyFrameSize
            shot.cameraSize = md.mCameraSize
        }
        shot.picture = orbSlamFramePicture(gray, width: width, height: height, shot.frame)
        shot.width = width
        shot.height = height
        return shot
    }

    /// The viewer's "Localization Mode" (System::ActivateLocalizationMode / DeactivateLocalizationMode): takes
    /// effect at the next frame. Only between frames on the thread that calls `track` (the port's flags are
    /// not locked in the sequential mode).
    func setLocalizationMode(_ on: Bool) {
        if on { slam.ActivateLocalizationMode() } else { slam.DeactivateLocalizationMode() }
    }

    /// The viewer's "Reset" (System::ResetActiveMap): the active map is cleared at the next frame. As
    /// `setLocalizationMode`, between frames only.
    func resetActiveMap() { slam.ResetActiveMap() }

    func shutdown() {
        if stopped { return }
        slam.Shutdown()
        // Shutdown only asks the threads (threads mode) to stop; the map and the path are read after it.
        _ = slam.WaitForThreads(5)
        stopped = true
    }

    /// The map with the most keyframes (the first of them if several have as many), as the C interface chose it.
    private func biggest() -> Map? {
        var most = 0, map: Map?
        for m in slam.GetAtlas()?.GetAllMaps() ?? [] where m.GetAllKeyFrames().count > most { most = m.GetAllKeyFrames().count; map = m }
        return map
    }

    func saveTrajectory(to url: URL) -> Bool {
        guard biggest() != nil else { return false }
        slam.SaveTrajectoryEuRoC(url.path)
        return true
    }

    func mapPoints() -> [Float] {
        guard let map = biggest() else { return [] }
        let keyframes = map.GetAllKeyFrames().sorted { $0.mnId < $1.mnId }
        let toStart = keyframes[0].GetImuPose().inverse()
        var out: [Float] = []
        for p in map.GetAllMapPoints() where !p.isBad() {
            let x = toStart * p.GetWorldPos()
            out += [x.x, x.y, x.z]
        }
        return out
    }
}

/// The frames of a recording handed to ORB-SLAM3 one after the other, and what comes back:
/// the state of the pass's loop over the frames, so that the pass after the recording
/// (`runOrbSlamPass`) and the one following the recording (`DuringRecordingOrbSlam`) make the
/// same calls in the same order. The IMU may grow while frames come (`extendImu`).
final class OrbSlamFeed {
    let start: OrbSlamStart
    let vocabulary: URL
    let frameRate: Double, mounting: M3, loopClosing: Bool
    let factor: Int                        // the frames made smaller by this, to `rows`
    let spacing: Double                    // s between frames handed over at least
    var engineWait: Double?                // s to wait for another ORB-SLAM3 to end (nil: as long as it takes)
    /// ORB-SLAM3's viewer (OrbSlamSwift/README.md E13b; `OrbSlamReplay`, `OrbSlamLiveTap`): called on the thread that hands
    /// the frames over, after each frame ORB-SLAM3 tracked, with the engine, the frame and whether it was from the
    /// recording. Nil in the passes. It only looks (`OrbSlamPort.viewerShot`), or in a replay gives the viewer's
    /// controls between two frames; throwing stops the feed.
    var afterFrame: ((_ engine: OrbSlamEngine, _ gray: [UInt8], _ width: Int, _ height: Int, _ time: Double, _ recording: Bool) throws -> Void)?
    private(set) var imuT: [Double] = []
    private var ax: [Double] = [], ay: [Double] = [], az: [Double] = [], gx: [Double] = [], gy: [Double] = [], gz: [Double] = []
    private(set) var engine: OrbSlamEngine?
    private var nextImu = 0
    private var samples: [Double] = []
    private(set) var lastHanded = -Double.infinity
    private(set) var handed = 0, located = 0, handedBefore = 0
    private(set) var firstHanded: Double?, firstRecorded: Double?
    // Time spent [s], for the timing beside the result (PassTiming).
    var loadSeconds = 0.0, decodeSeconds = 0.0, reduceSeconds = 0.0, slamSeconds = 0.0, finishSeconds = 0.0
    var framesDecoded = 0
    // ORB-SLAM3 takes the IMU in its own (device) axes; Core Motion's accelerometer value is
    // minus the specific force, in g.
    static let force = -9.80665

    init(start: OrbSlamStart, vocabulary: URL, frameRate: Double, mounting: M3, loopClosing: Bool, factor: Int) {
        self.start = start
        self.vocabulary = vocabulary
        self.frameRate = frameRate
        self.mounting = mounting
        self.loopClosing = loopClosing
        self.factor = factor
        // Frames are chosen by their time, not by counting: a recording that lost frames has
        // some 17 ms and some 50 ms apart, and every second one is then no even 30 per second.
        // ORB-SLAM3 also needs two IMU samples between frames (see orbslam3_track). The choice
        // runs on across the pieces into the recording.
        spacing = max(0.8 / frameRate, 2.5 * start.imuSpacing)
    }

    /// Frames handed over so far, from before the recording and of it.
    var handedAll: Int { handed + handedBefore }

    /// More IMU samples at the end (all of them after the recording, as `mergedImu` gives them).
    func extendImu(_ more: [(t: Double, a: V3, w: V3)]) {
        imuT += more.map { $0.t }
        ax += more.map { $0.a.x }; ay += more.map { $0.a.y }; az += more.map { $0.a.z }
        gx += more.map { $0.w.x }; gy += more.map { $0.w.y }; gz += more.map { $0.w.z }
    }

    /// Whether the frame at `t` (on the IMU clock) is handed over: far enough from the one
    /// before, and with IMU samples on both sides.
    /// A chosen frame that is not there (a camera picture left out): the next is chosen from it
    /// on, as the camera side chose, and not from the frame before it.
    func skip(_ t: Double) { lastHanded = t }

    func chooses(_ t: Double) -> Bool {
        if t - lastHanded < spacing { return false }
        if t < imuT[0] + 0.005 || t > imuT[imuT.count - 1] - 0.005 { return false }
        return true
    }

    /// Hands a frame over (8 bit, `width` x `height`, at `t` on the IMU clock); the first one
    /// starts ORB-SLAM3. False if ORB-SLAM3 could not start because another one still runs
    /// (`engineWait`).
    func add(_ gray: [UInt8], width: Int, height: Int, time t: Double, recording: Bool) throws -> Bool {
        if engine == nil {
            // A block of `factor` pixels became one: the principal point moves with it. An even
            // factor from 4 on reads its block half a pixel before the centre (`sampleShift`;
            // 0 at 480 of 1440 rows).
            let s = 1 / Double(factor)
            let read = Double(GrayImage.sampleShift(factor: factor)) * s
            let text = orbSlamSettings(width: width, height: height, fx: start.fx * s, fy: start.fy * s,
                                       cx: (start.cx + 0.5) * s - 0.5 - read,
                                       cy: (start.cy + 0.5) * s - 0.5 - read,
                                       fps: min(frameRate, 1 / start.frameSpacing), imuRate: 1 / start.imuSpacing, mounting: mounting,
                                       loopClosing: loopClosing)
            let begun = Date()
            guard let made = try orbSlamEngineMaker(vocabulary, text, engineWait) else { return false }
            engine = made
            loadSeconds = Date().timeIntervalSince(begun)
            // The IMU sample just before the first frame starts the first interval.
            while nextImu < imuT.count && imuT[nextImu] <= t { nextImu += 1 }
            if nextImu > 0 { nextImu -= 1 }
        }
        lastHanded = t
        samples.removeAll(keepingCapacity: true)
        if handedAll > 0 {
            let force = OrbSlamFeed.force
            while nextImu < imuT.count && imuT[nextImu] <= t {
                samples += [imuT[nextImu], force * ax[nextImu], force * ay[nextImu], force * az[nextImu], gx[nextImu], gy[nextImu], gz[nextImu]]
                nextImu += 1
            }
        }
        let engine = self.engine!, imu = samples
        let ok = Markers.measure("ORB-SLAM3 frame", into: &slamSeconds) { engine.track(gray, width: width, height: height, time: t, imu: imu) }
        if firstHanded == nil { firstHanded = t }
        if recording {
            if firstRecorded == nil { firstRecorded = t }
            handed += 1
            if ok { located += 1 }
        } else {
            handedBefore += 1
        }
        try afterFrame?(engine, gray, width, height, t, recording)
        return true
    }

    /// The end, once every frame is in and the IMU complete: ORB-SLAM3's threads stopped, its
    /// path and map read and put in the form of our own result; then ORB-SLAM3 is let go.
    func finish(trackSeconds: Double) throws -> OrbSlamPassResult {
        guard let system = engine, handed >= 10 else { throw RecordingPassError.tooShort }
        defer { engine = nil }
        // The map, then the path as ORB-SLAM3 writes it once its threads have stopped: the
        // pose of the device (IMU) per frame, in a world that starts at its first keyframe.
        let maps = system.mapCount, keyframes = system.keyframeCount
        // Named by the process: on a Mac several checks run at once and share the temporary folder.
        let file = FileManager.default.temporaryDirectory.appendingPathComponent("orbslam3_frames_\(getpid()).txt")
        let saved = Markers.measure("ORB-SLAM3 shutdown", into: &finishSeconds) { () -> Bool in
            system.shutdown()
            try? FileManager.default.removeItem(at: file)
            return system.saveTrajectory(to: file)
        }
        guard saved else { throw RecordingPassError.noMap }
        let xyz = system.mapPoints()
        let body = readStoredTrajectory(file)
        // Camera pose from device pose: the camera sits in the device as `mounting` says.
        let cameraInBody = simd_quatd(mounting)
        var out = OrbSlamPassResult(ns: [], p: [], q: [], points: [], up: nil, frames: handed, located: located, maps: maps,
                                    keyframes: keyframes, delay: start.delay, loadSeconds: loadSeconds, trackSeconds: trackSeconds, pathLength: 0)
        out.decodeSeconds = decodeSeconds; out.reduceSeconds = reduceSeconds; out.slamSeconds = slamSeconds
        out.finishSeconds = finishSeconds; out.framesDecoded = framesDecoded
        // The path starts with the recording; the map keeps what was built before it.
        let from = (firstRecorded ?? 0) * 1e9 - 1000
        out.preroll = (firstRecorded ?? 0) - (firstHanded ?? firstRecorded ?? 0)
        // Which way is up: hand-held, the accelerometer shows gravity on average.
        let force = OrbSlamFeed.force
        var forceSum = V3(0, 0, 0)
        var j = 0
        var seen = Set<Double>()
        for pose in body where pose.ns >= from && !seen.contains(pose.ns) {
            seen.insert(pose.ns)
            let qb = simd_normalize(pose.q)
            out.ns.append(pose.ns); out.p.append(pose.p); out.q.append(simd_normalize(qb * cameraInBody))
            let t = pose.ns * 1e-9
            while j + 1 < imuT.count && imuT[j + 1] <= t { j += 1 }
            forceSum += qb.act(force * V3(ax[j], ay[j], az[j]))
        }
        if simd_length(forceSum) > 0 { out.up = simd_normalize(forceSum) }
        // Map points come in the same frame, that of the device at the first keyframe.
        for i in 0..<(xyz.count / 3) { out.points.append(V3(Double(xyz[3 * i]), Double(xyz[3 * i + 1]), Double(xyz[3 * i + 2]))) }
        for k in 1..<max(1, out.p.count) { out.pathLength += simd_length(out.p[k] - out.p[k - 1]) }
        // A map can have a wrong scale or run off on the motion sensors alone. Such a path shows
        // speeds nobody walks at; the highest over half a second is handed on.
        var a = 0
        for b in 0..<out.p.count {
            while a < b && out.ns[b] - out.ns[a] > 0.5e9 { a += 1 }
            let span = (out.ns[b] - out.ns[max(a - 1, 0)]) * 1e-9
            if a > 0 && span >= 0.4 && span <= 1.0 { out.fastest = max(out.fastest, simd_length(out.p[b] - out.p[a - 1]) / span) }
        }
        return out
    }
}

/// The pictures of one video (a piece from before the recording, the recording, or a piece of
/// its video while recording) through `feed`, in order: picture k belongs to `frameT[k]` (the
/// rows' times, paired with the pictures). `rows`: the working height. False if the video
/// cannot be read (nothing was handed over). `before`: called before each frame handed over
/// (the pass's pace); `progress`: every 10 frames handed over, with the pictures read so far
/// of this video, returns false to stop.
func feedOrbSlamPart(asset: AVAsset, track: AVAssetTrack, feed: OrbSlamFeed, frameT partT: [Double], recording: Bool, rows: Int,
                     workingRows: Int, workingColumns: Int, before: ((Double) -> Void)? = nil,
                     progress: ((Int) -> Bool)? = nil) throws -> Bool {
    guard let reader = try? AVAssetReader(asset: asset) else { return false }
    let settings: [String: Any] = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange]
    let output = AVAssetReaderTrackOutput(track: track, outputSettings: settings)
    output.alwaysCopiesSampleData = false
    reader.add(output)
    guard reader.startReading() else { return false }
    let delay = feed.start.delay
    var index = 0
    while let sample = Markers.measure("video decode", into: &feed.decodeSeconds, { output.copyNextSampleBuffer() }) {
        defer { index += 1 }
        feed.framesDecoded += 1
        if index >= partT.count { break }
        let t = partT[index] + delay
        guard feed.chooses(t) else { continue }
        guard let buffer = CMSampleBufferGetImageBuffer(sample) else { continue }
        CVPixelBufferLockBaseAddress(buffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) else { continue }
        let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
        let image = Markers.measure("working image", into: &feed.reduceSeconds) {
            GrayImage(luma: base.assumingMemoryBound(to: UInt8.self), width: width, height: height,
                      bytesPerRow: CVPixelBufferGetBytesPerRowOfPlane(buffer, 0), factor: max(1, height / rows))
        }
        if image.height != workingRows || image.width != workingColumns { continue }
        let gray = Markers.measure("working image", into: &feed.reduceSeconds) { image.data.map { UInt8(max(0, min(255, $0.rounded()))) } }
        before?(t)
        guard try feed.add(gray, width: image.width, height: image.height, time: t, recording: recording) else {
            reader.cancelReading()
            throw RecordingPassError.missing("ORB-SLAM3: another computation of it still runs")
        }
        if let report = progress, feed.handedAll % 10 == 0, !report(index) {
            reader.cancelReading()
            throw RecordingPassError.stopped
        }
    }
    return true
}

/// ORB-SLAM3 as it is, every option of the port off (`OrbSlamPort`). `earlyIntrinsics`: the start
/// from the first `OrbSlamStart.earlySeconds` of the recording, as the work during the recording takes it.
/// `vocabulary`: the ORB vocabulary in its binary form. `delay`: frame timestamps behind
/// the IMU clock [s]. `start`: what ORB-SLAM3 is started with, if not from this recording
/// (checks: as it started while recording). `progress` gets the share done and returns false to stop.
/// `afterFrame`: ORB-SLAM3's viewer replaying the recording (`OrbSlamFeed.afterFrame`, `OrbSlamReplay`).
func runOrbSlamPass(directory: URL, vocabulary: URL, delay: Double = 0, rows: Int = 480, frameRate: Double = 30,
                    mounting: M3 = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1)), waitForVideo: Double = 0,
                    loopClosing: Bool = true, pace: Double = 0, usePreroll: Bool = true, earlyIntrinsics: Bool = false,
                    start givenStart: OrbSlamStart? = nil, progress: ((Double) -> Bool)? = nil,
                    afterFrame: ((OrbSlamEngine, [UInt8], Int, Int, Double, Bool) throws -> Void)? = nil) throws -> OrbSlamPassResult {
    guard orbSlamEngineBuilt else { throw RecordingPassError.missing("ORB-SLAM3 (this app was built without it)") }
    // Within the recording's trim, if it has one (`readPassFrames`, `readPassImu`).
    let frames = readPassFrames(directory)
    guard let frameT = frames["timestamp"], frameT.count >= 10 else { throw RecordingPassError.missing("odometry.csv") }
    var parts = usePreroll ? prerollParts(of: directory, before: frameT[0], wait: waitForVideo) : []
    let merged = mergedImu(parts.map { $0.imu } + [readPassImu(directory)])
    guard merged.count >= 10 else { throw RecordingPassError.missing("imu.csv") }
    parts.append(RecordingPart(video: directory.appendingPathComponent("rgb.mp4"), frames: frames, frameT: frameT,
                               imu: [:], recording: true))
    guard let start = givenStart ?? OrbSlamStart(frames: frames, imuT: merged.map { $0.t }, delay: delay,
                                                 firstSeconds: earlyIntrinsics ? OrbSlamStart.earlySeconds : nil) else {
        throw RecordingPassError.missing("the intrinsics in odometry.csv")
    }

    var asset = AVURLAsset(url: directory.appendingPathComponent("rgb.mp4"))
    let patience = Date().addingTimeInterval(waitForVideo)
    while asset.tracks(withMediaType: .video).isEmpty && (Date() < patience || (waitForVideo > 0 && VideoEncoder.piecesBeingWritten(directory)))
            && !VideoEncoder.isLeftInPieces(directory) {
        Thread.sleep(forTimeInterval: 0.25)
        asset = AVURLAsset(url: directory.appendingPathComponent("rgb.mp4"))
    }
    // A video left in pieces (VideoEncoder.swift): its pieces are read in its place.
    let pieces = asset.tracks(withMediaType: .video).isEmpty && VideoEncoder.isLeftInPieces(directory) ? VideoEncoder.readablePieces(in: directory) : []
    guard let mainTrack = asset.tracks(withMediaType: .video).first ?? pieces.first?.track else { throw RecordingPassError.video("no video track") }
    // ORB-SLAM3 takes one image size for all frames: that of the recording made smaller by a
    // whole factor. The pieces from before it are stored at that size; one that is not is left out.
    let cameraSize = mainTrack.naturalSize
    let factor = max(1, Int(abs(cameraSize.height)) / rows)
    let workingRows = Int(abs(cameraSize.height)) / factor, workingColumns = Int(abs(cameraSize.width)) / factor

    let feed = OrbSlamFeed(start: start, vocabulary: vocabulary, frameRate: frameRate, mounting: mounting, loopClosing: loopClosing,
                           factor: factor)
    feed.afterFrame = afterFrame
    feed.extendImu(merged)
    var firstTime: Double?
    var paceStart = Date()
    let totalFrames = Double(parts.reduce(0) { $0 + $1.frameT.count })
    var framesBefore = 0
    let tic = Date()
    for part in parts {
        defer { framesBefore += part.frameT.count }
        // ORB-SLAM3 builds its map on threads of its own while the frames come in. With
        // `pace` the frames come no faster than that many times the recording's own speed,
        // so those threads get the time they would have had live. 0: as fast as it goes.
        func paced(_ t: Double) {
            guard pace > 0 else { return }
            if firstTime == nil { firstTime = t; paceStart = Date() }
            let due = (t - (firstTime ?? t)) / pace - Date().timeIntervalSince(paceStart)
            if due > 0 { Thread.sleep(forTimeInterval: due) }
        }
        if part.recording && !pieces.isEmpty {
            // Piece by piece, each picture with its row; one that cannot be read (or of another size) is left out.
            for p in pieces where p.piece.firstFrame < frameT.count && Int(abs(p.track.naturalSize.height)) / factor == workingRows {
                let partT = Array(frameT[p.piece.firstFrame..<min(p.piece.firstFrame + p.piece.frames, frameT.count)])
                _ = try feedOrbSlamPart(asset: p.asset, track: p.track, feed: feed, frameT: partT, recording: true, rows: rows,
                                        workingRows: workingRows, workingColumns: workingColumns, before: paced,
                                        progress: progress.map { report in { index in report(0.97 * Double(framesBefore + p.piece.firstFrame + index) / max(totalFrames, 1)) } })
            }
            continue
        }
        let partAsset = part.recording ? asset : AVURLAsset(url: part.video)
        guard let track = partAsset.tracks(withMediaType: .video).first else {
            if part.recording { throw RecordingPassError.video("no video track") }
            continue
        }
        let partT = part.pairedWithPictures(track).frameT   // without the row of a first frame that cannot be read
        if !part.recording && (Int(abs(track.naturalSize.height)) != workingRows || Int(abs(track.naturalSize.width)) != workingColumns) { continue }
        let read = try feedOrbSlamPart(asset: partAsset, track: track, feed: feed, frameT: partT, recording: part.recording, rows: rows,
                                       workingRows: workingRows, workingColumns: workingColumns, before: paced,
                                       progress: progress.map { report in { index in report(0.97 * Double(framesBefore + index) / max(totalFrames, 1)) } })
        if !read && part.recording { throw RecordingPassError.video("the video cannot be read") }
    }
    guard feed.engine != nil, feed.handed >= 10 else { throw RecordingPassError.tooShort }
    let out = try feed.finish(trackSeconds: Date().timeIntervalSince(tic) - feed.loadSeconds)
    _ = progress?(1)
    return out
}

// MARK: - The camera-IMU rotation from the recording

/// The mounting ORB-SLAM3 is given with "Camera turn from the recording"
/// (`ResultSettings.orbSlam3MountingCalibration`): the camera-IMU rotation Our VIO finds from the
/// recording (its MountingCalibration.swift) where it is trusted, else the iPhone's. ORB-SLAM3
/// takes it as a setting (`IMU.T_b_c1` of its settings and the axes of the IMU it is fed), so its
/// own code does not change.
struct OrbSlamMounting {
    var mounting: M3                 // camera axes in device axes (columns)
    // s, the camera delay found with `mounting` where it is applied (trusted), as Our VIO's pass then
    // takes it (OurVIO/RecordingPass.swift, `m.delay`); nil: the iPhone's mounting, and the pass's delay.
    var delay: Double? = nil
    var record: [String: Any]        // for orbslam3_summary.json ("mounting")
    var log: [String]                // the lines Our VIO writes for it, and where it came from
}

/// Our VIO's estimate for the recording in `directory`: from phone_vio/mounting.json if our own
/// pass wrote one (its Experiments setting, `variant_` too), else measured now (tracked once
/// more, then the delay and the estimate; `measureMounting`). A failure keeps the iPhone's.
func orbSlamMounting(directory: URL, waitForVideo: Double = 0) -> OrbSlamMounting {
    let folder = resultsFolder(directory)
    for name in ["mounting.json", "variant_mounting.json"] {
        guard let data = try? Data(contentsOf: folder.appendingPathComponent(name)),
              let d = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any],
              let m = MountingEstimate(json: d), simd_length(m.start[0] - iPhoneMounting[0]) + simd_length(m.start[1] - iPhoneMounting[1])
                + simd_length(m.start[2] - iPhoneMounting[2]) < 1e-9 else { continue }
        var record = m.json
        record["from"] = "phone_vio/" + name
        record["applied"] = m.trusted
        return OrbSlamMounting(mounting: m.trusted ? m.mounting : iPhoneMounting, delay: m.trusted ? m.delay : nil, record: record,
                               log: m.logLines(applied: m.trusted) + ["camera-IMU rotation from \(MethodNames.own)'s phone_vio/\(name)"])
    }
    var cfg = RecordingPassConfig()
    cfg.assumedDelay = ResultSettings.cameraDelay
    cfg.waitForVideo = waitForVideo
    cfg.loopClosing = false; cfg.wholeFit = false   // the tracks alone: nothing described for later
    do {
        let lane = try trackRecording(directory: directory, configs: [cfg])[0]
        guard let m = measureMounting(lane: lane, config: cfg) else {
            return OrbSlamMounting(mounting: iPhoneMounting, record: ["from": "measured", "applied": false, "reason": "too few located pairs of frames"],
                                   log: ["camera-IMU rotation not estimated: too few located pairs of frames"])
        }
        var record = m.json
        record["from"] = "measured"
        record["applied"] = m.trusted
        return OrbSlamMounting(mounting: m.trusted ? m.mounting : iPhoneMounting, delay: m.trusted ? m.delay : nil, record: record,
                               log: m.logLines(applied: m.trusted) + ["camera-IMU rotation measured for ORB-SLAM3 with \(MethodNames.own)'s tracker and odometry"])
    } catch {
        return OrbSlamMounting(mounting: iPhoneMounting, record: ["from": "measured", "applied": false, "reason": "\(error)"],
                               log: ["camera-IMU rotation not estimated: \(error)"])
    }
}

// MARK: - During the recording

/// ORB-SLAM3 following the recording ("Compute during the recording", ORB-SLAM3 group): the
/// frames go to ORB-SLAM3 in order, a little behind, from a thread of low priority that pauses
/// when the recorder struggles, exactly as the pass after the recording hands them over
/// (`OrbSlamFeed`, `feedOrbSlamPart`). At the stop it takes what is left at the priority of
/// someone waiting, then does ORB-SLAM3's end (its threads stopped, path and map read). The pass
/// after the recording (`RecordingPassRunner.runOrbSlam`) takes the result as its first run.
///
/// ORB-SLAM3 needs the camera delay, the intrinsics and the rates before its first frame, so it
/// starts before the recording is complete: with the video in pieces once our own method,
/// following the same recording, can tell the delay from its tracks (`cameraDelay`), or after
/// `startAfter` s of recording with the delay kept on the phone; with the camera's frames at
/// once with the kept delay. Intrinsics and rates are the medians of what is written by then.
/// If our own pass then ends with a delay more than `delayTolerance` from it, or a setting
/// changed, the result is not used and ORB-SLAM3 runs after the recording as before. A
/// recording stopped before it started is computed after the recording as before.
///
/// With the pieces, ORB-SLAM3 gets the very calls the pass after the recording makes when
/// started the same way (checked on a Mac). The C++ framework still differs from run to run
/// (its mapping runs on threads that race the frames); the Swift port (E20) does not.
final class DuringRecordingOrbSlam: DuringWork {
    static let delayTolerance = 0.002      // s between the delay used and our own pass's
    static let startAfter = 20.0           // s of recording: start with the kept delay
    static let memoryToStart = 1_500_000_000.0, memoryToGoOn = 600_000_000.0
    static let picturesHeld = 150          // camera frames waiting (480 rows, 8 bit: 46 MB; 5 s)

    let directory: URL
    let input: DuringInput
    let vocabulary: URL
    let keptDelay: Double
    let loopClosing: Bool
    let earlyIntrinsics: Bool              // "intrinsics from the first seconds" (OrbSlamStart.earlySeconds)
    let rows = 480, frameRate = 30.0
    let mounting = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))   // as runOrbSlamPass's
    let factor: Int, workingRows: Int, workingColumns: Int
    let expectsPreroll: Bool
    let lowPower = ProcessInfo.processInfo.isLowPowerModeEnabled
    /// Read between pieces and frames: frames the recorder left out and its writer's waits.
    var pressure: (() -> RecorderPressure)?
    /// Our own method following the same recording, for the camera delay (pieces only).
    weak var own: DuringRecordingTracker?
    /// ORB-SLAM3's viewer while it follows (E13b): looks only, and only while someone watches.
    let viewer = OrbSlamLiveTap()

    private let lock = NSLock()
    private let wake = DispatchSemaphore(value: 0)
    private let finished = DispatchSemaphore(value: 0)
    // under lock
    private var closed: [VideoPiece] = []
    private var piecesFinished = false
    private var join: VideoJoin?
    private var stoppedAt: Double?
    private var stopPressure = RecorderPressure()
    private var cancelled = false
    private var pictures: [Double: [UInt8]] = [:]
    private var leftOut = 0
    private var wrongSize = false          // camera pictures not of the video's size
    private var chain = -Double.infinity
    private var saved: [Double] = []
    private var spacing = 0.8 / 30
    private var paused = false
    private var progressShare = 0.0
    // the worker's own
    private var feed: OrbSlamFeed?
    private var usedStart: OrbSlamStart?
    private var result: OrbSlamPassResult?
    private var failure: String?
    private var rowsTable: GrowingTable
    private var imuRows: GrowingTable
    private var pending: [(t: Double, a: V3, w: V3)] = []
    private var released: [(t: Double, a: V3, w: V3)] = []
    private var newest = -Double.infinity
    private var imuComplete = false
    private var preroll: [RecordingPart] = []
    private var prerollLoaded = false      // its IMU in before any sample is released
    private var piecesDone = 0, picturesDone = 0, nextRow = 0
    private var chosen = 0, missing = 0
    private var busy = 0.0
    private var delayFrom = ""
    private var startedAt: Double?          // s of recording when ORB-SLAM3 started
    private var atStop: (pieces: Int, frames: Int)?
    private var backlogDoneAt: Double?, endDoneAt: Double?
    private var pauses = 0, pausedSeconds = 0.0, pauseReasons: [String: Int] = [:]
    private var lastPressure = RecorderPressure(), pausedUntil = 0.0
    private var thermal = (start: PassTiming.thermal(), highest: PassTiming.thermal())
    private var freeLowest = Double.infinity
    let started = Markers.now

    /// `cameraSize`: the video's width and height. The settings are those of the record button
    /// (ResultSettings, handed in so that this file needs nothing of the app's pages). ORB-SLAM3 runs
    /// as it is, every option of the port off (`OrbSlamPort`).
    init(directory: URL, input: DuringInput, vocabulary: URL, cameraSize: (width: Int, height: Int), expectsPreroll: Bool,
         keptDelay: Double, loopClosing: Bool, earlyIntrinsics: Bool = false) {
        self.directory = directory
        self.input = input
        self.vocabulary = vocabulary
        self.keptDelay = keptDelay
        self.loopClosing = loopClosing
        self.earlyIntrinsics = earlyIntrinsics
        factor = max(1, cameraSize.height / rows)
        workingRows = cameraSize.height / factor
        workingColumns = cameraSize.width / factor
        self.expectsPreroll = expectsPreroll
        rowsTable = GrowingTable(directory.appendingPathComponent("odometry.csv"))
        imuRows = GrowingTable(directory.appendingPathComponent("imu.csv"))
        // The camera's frames start at once, long before the first seconds' rows are all there.
        if input == .cameraFrames && earlyIntrinsics { failure = "intrinsics from the first seconds need the video pieces" }
    }

    /// Starts the worker thread, at low priority (lower still in low power mode), with a stack
    /// as the pass's (ORB-SLAM3 puts more than 512 kB on it when it builds its first map).
    func start() {
        let worker = Thread { [weak self] in self?.run() }
        worker.qualityOfService = lowPower ? .background : .utility
        worker.stackSize = 16 << 20
        worker.name = "orbslam3 during the recording"
        worker.start()
    }

    // MARK: From the recorder

    func pieceClosed(_ piece: VideoPiece) {
        lock.lock(); closed.append(piece); lock.unlock()
        wake.signal()
    }

    func videoJoined(_ joined: VideoJoin) {
        lock.lock(); piecesFinished = true; join = joined; lock.unlock()
        wake.signal()
    }

    /// Whether ORB-SLAM3 will want the camera frame of time stamp `time` (main thread): it
    /// takes frames by their time, as the pass does over the saved rows.
    func wantsCameraFrame(time: Double) -> Bool {
        lock.lock(); defer { lock.unlock() }
        saved.append(time)
        if saved.count > 240 { saved.removeFirst(saved.count - 180) }
        guard time - chain >= spacing else { return false }
        chain = time
        return true
    }

    /// A camera picture (420f), made into ORB-SLAM3's 8-bit working image as the pass makes it of
    /// a decoded picture; left out if too many wait or the work is paused (`CameraFrameTap`).
    func add(camera buffer: CVPixelBuffer, time: Double) {
        CVPixelBufferLockBaseAddress(buffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) else { return }
        let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
        let image = GrayImage(luma: base.assumingMemoryBound(to: UInt8.self), width: width, height: height,
                              bytesPerRow: CVPixelBufferGetBytesPerRowOfPlane(buffer, 0), factor: max(1, height / rows))
        let fits = image.height == workingRows && image.width == workingColumns
        let gray = fits ? image.data.map { UInt8(max(0, min(255, $0.rounded()))) } : []
        lock.lock(); defer { lock.unlock() }
        if !fits { wrongSize = true }
        if !fits || pictures.count >= DuringRecordingOrbSlam.picturesHeld || (paused && stoppedAt == nil) { leftOut += 1; return }
        pictures[time] = gray
    }

    func stop(pressure: RecorderPressure) {
        lock.lock()
        stoppedAt = Markers.now
        stopPressure = pressure
        if input == .cameraFrames { piecesFinished = true }
        lock.unlock()
        wake.signal()
    }

    func cancel() {
        lock.lock(); cancelled = true; lock.unlock()
        wake.signal()
    }

    // MARK: The worker

    private var isCancelled: Bool { lock.lock(); defer { lock.unlock() }; return cancelled }
    private var stopTime: Double? { lock.lock(); defer { lock.unlock() }; return stoppedAt }
    /// When the recording stopped, on `Markers.now`'s clock; nil while it goes on.
    var stoppedTime: Double? { stopTime }

    private func run() {
        defer {
            feed = nil   // ORB-SLAM3 let go, if it did not come to its end
            if input == .pieces && DuringRecording.donePieces(directory) { VideoEncoder.removeJoinedPieces(in: directory) }
            // Kept on disk before anyone is told it is done: with "Run after a recording" off it
            // waits until ORB-SLAM3 is started from the page, and the app may end meanwhile.
            if !isCancelled, result != nil {
                let got = outcome()
                OrbSlamDuringStore.save(got.result, info: got.info, loopClosing: loopClosing, earlyIntrinsics: earlyIntrinsics,
                                        to: directory)
            }
            finished.signal()
        }
        do { try work() } catch {
            if failure == nil { failure = "\(error)" }
        }
    }

    private func idle() {
        _ = wake.wait(timeout: .now() + 0.1)
        noteStop()
    }

    private func noteStop() {
        guard stopTime != nil, atStop == nil else { return }
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0)
        rowsTable.refresh(done: true)
        atStop = (piecesDone, input == .pieces ? picturesDone : nextRow)
    }

    /// Takes the IMU rows written since; the samples the newest leads by
    /// `DuringRecordingTracker.imuMargin` (all once the file is complete) are released in time
    /// order, each time once, as `mergedImu` takes them, and go to ORB-SLAM3 once it runs.
    private func refreshImu() {
        let before = imuRows.rows
        imuRows.refresh(done: stopTime != nil)
        if stopTime != nil { imuComplete = true }
        if imuRows.rows > before, let tt = imuRows.column("timestamp"), let ax = imuRows.column("a_x"), let ay = imuRows.column("a_y"),
           let az = imuRows.column("a_z"), let gx = imuRows.column("alpha_x"), let gy = imuRows.column("alpha_y"),
           let gz = imuRows.column("alpha_z") {
            for i in before..<tt.count where tt[i].isFinite {
                pending.append((tt[i], V3(ax[i], ay[i], az[i]), V3(gx[i], gy[i], gz[i])))
                newest = max(newest, tt[i])
            }
        }
        guard prerollLoaded, !pending.isEmpty else { return }
        pending.sort { $0.t < $1.t }
        let cut = imuComplete ? Double.infinity : newest - DuringRecordingTracker.imuMargin
        let n = pending.firstIndex { $0.t >= cut } ?? pending.count
        guard n > 0 else { return }
        var out: [(t: Double, a: V3, w: V3)] = []
        var last = released.last?.t ?? -Double.infinity
        for sample in pending[0..<n] {
            if sample.t > last { out.append(sample); last = sample.t }
            else if sample.t < last && failure == nil { failure = "an IMU sample came later than \(DuringRecordingTracker.imuMargin) s" }
        }
        pending.removeFirst(n)
        released += out
        feed?.extendImu(out)
    }

    /// Whether the IMU is final up to `time` on the IMU clock and reaches past it (`OrbSlamFeed.chooses`).
    private func imuReady(past time: Double) -> Bool {
        imuComplete || (released.last.map { $0.t > time + 0.01 } ?? false)
    }

    /// Pauses while the recorder struggled in the last seconds or the phone is hot, only before
    /// the stop; stops ORB-SLAM3 if the phone runs short of memory.
    private func pauseIfNeeded() {
        let now = Markers.now
        var reason: String?
        if let p = pressure?() {
            if p.dropped > lastPressure.dropped { reason = "the recorder left out frames" }
            else if p.writerWaited - lastPressure.writerWaited > 0.05 { reason = "the video's writer waited" }
            lastPressure = p
        }
        let state = PassTiming.thermal()
        if ["serious", "critical"].contains(state) { reason = "the phone is " + state }
        let order = ["nominal", "fair", "serious", "critical"]
        if (order.firstIndex(of: state) ?? 0) > (order.firstIndex(of: thermal.highest) ?? 0) { thermal.highest = state }
        #if os(iOS)
        let free = Double(os_proc_available_memory())
        if free > 0 {   // 0 where it is not known (a Mac)
            freeLowest = min(freeLowest, free / 1e6)
            if feed != nil && free < DuringRecordingOrbSlam.memoryToGoOn && failure == nil {
                failure = String(format: "the phone ran short of memory (%.0f MB free)", free / 1e6)
            }
        }
        #endif
        if let r = reason {
            if now >= pausedUntil { pauses += 1; pauseReasons[r, default: 0] += 1 }
            pausedUntil = state == "critical" ? .infinity : now + 3
        }
        guard now < pausedUntil, stopTime == nil else { return }
        lock.lock(); paused = true; lock.unlock()
        let pauseStarted = Markers.now
        Markers.interval("paused", in: Markers.live) {
            while Markers.now < pausedUntil && stopTime == nil && !isCancelled { _ = wake.wait(timeout: .now() + 0.2) }
        }
        pausedSeconds += Markers.now - pauseStarted
        lock.lock(); paused = false; lock.unlock()
    }

    /// With "intrinsics from the first seconds": whether the rows and the released IMU reach
    /// `OrbSlamStart.earlySeconds` past the first row (or the recording stopped and all is in), so that
    /// the start is the one the pass after the recording takes. True without that setting.
    private func earlyRowsIn() -> Bool {
        guard earlyIntrinsics else { return true }
        guard let tt = rowsTable.column("timestamp"), let first = tt.first, let last = tt.last else { return false }
        let until = first + OrbSlamStart.earlySeconds
        return (last > until && imuReady(past: until)) || (stopTime != nil && imuComplete && atStop != nil)
    }

    /// The camera delay ORB-SLAM3 starts with, once it can start (nil: not yet).
    private func delayToStart() -> Double? {
        if input == .cameraFrames { delayFrom = "kept on the phone"; return keptDelay }
        if let found = own?.cameraDelay() {
            delayFrom = String(format: "%@, first %.0f s", MethodNames.own, found.seconds)
            return found.delay
        }
        guard let tt = rowsTable.column("timestamp"), let first = tt.first, let last = tt.last,
              last - first >= DuringRecordingOrbSlam.startAfter else { return nil }
        delayFrom = "kept on the phone"
        return keptDelay
    }

    private func work() throws {
        // The start: the first rows, the pieces from before the recording moved in, the delay.
        let fm = FileManager.default
        let partial = directory.appendingPathComponent("preroll.partial").path
        let moved = directory.appendingPathComponent("preroll").path
        let waitedFrom = Markers.now
        var delay: Double?
        while !isCancelled && failure == nil {
            noteStop()
            rowsTable.refresh(done: stopTime != nil)
            refreshImu()
            let prerollIn = !expectsPreroll || (fm.fileExists(atPath: moved) && !fm.fileExists(atPath: partial)) || Markers.now - waitedFrom > 20
            if prerollIn && !prerollLoaded, let first = rowsTable.column("timestamp")?.first {
                // The IMU in the order `mergedImu` takes it: the pieces' tables first, then the recording's.
                preroll = prerollParts(of: directory, before: first, wait: 0)
                for table in preroll.map({ $0.imu }) {
                    guard let tt = table["timestamp"], let ax = table["a_x"], let ay = table["a_y"], let az = table["a_z"],
                          let gx = table["alpha_x"], let gy = table["alpha_y"], let gz = table["alpha_z"] else { continue }
                    for i in 0..<tt.count where tt[i].isFinite {
                        pending.append((tt[i], V3(ax[i], ay[i], az[i]), V3(gx[i], gy[i], gz[i])))
                        newest = max(newest, tt[i])
                    }
                }
                prerollLoaded = true
                refreshImu()
            }
            if rowsTable.rows >= 10 && released.count >= 10 && prerollLoaded && earlyRowsIn(), let d = delayToStart() { delay = d; break }
            if stopTime != nil { failure = "it had not started by the stop"; own?.cameraDelayNotWanted(); return }
            idle()
            pauseIfNeeded()
        }
        own?.cameraDelayNotWanted()
        guard let delay = delay, !isCancelled, failure == nil else { return }
        #if os(iOS)
        let free = Double(os_proc_available_memory())
        if free > 0 && free < DuringRecordingOrbSlam.memoryToStart {
            failure = String(format: "less than 1.5 GB free at its start (%.0f MB)", free / 1e6)
            return
        }
        #endif
        guard let tt = rowsTable.column("timestamp"),
              let start = OrbSlamStart(frames: rowsTable.table, imuT: released.map { $0.t }, delay: delay,
                                       firstSeconds: earlyIntrinsics ? OrbSlamStart.earlySeconds : nil) else {
            failure = "no intrinsics in the rows"
            return
        }
        startedAt = tt[tt.count - 1] - tt[0]
        usedStart = start
        let feed = OrbSlamFeed(start: start, vocabulary: vocabulary, frameRate: frameRate, mounting: mounting, loopClosing: loopClosing,
                               factor: factor)
        feed.engineWait = 0
        feed.afterFrame = { [viewer] engine, gray, width, height, t, recording in
            viewer.frame(engine, gray, width, height, t, recording)
        }
        feed.extendImu(released)
        self.feed = feed
        lock.lock(); spacing = feed.spacing; lock.unlock()
        // The pieces from before the recording, from their files, as the pass reads them.
        for part in preroll {
            let asset = AVURLAsset(url: part.video)
            guard let track = asset.tracks(withMediaType: .video).first else { continue }
            if Int(abs(track.naturalSize.height)) != workingRows || Int(abs(track.naturalSize.width)) != workingColumns { continue }
            let tic = Markers.now
            _ = try feedOrbSlamPart(asset: asset, track: track, feed: feed, frameT: part.pairedWithPictures(track).frameT, recording: false,
                                    rows: rows, workingRows: workingRows, workingColumns: workingColumns)
            busy += Markers.now - tic
        }
        // The recording, as it is written.
        while !isCancelled && failure == nil {
            noteStop()
            rowsTable.refresh(done: stopTime != nil)
            refreshImu()
            let advanced = input == .pieces ? try feedPieces(feed) : try feedCameraFrames(feed)
            if stopTime != nil, imuComplete {
                lock.lock(); let last = piecesFinished, waiting = closed.count - piecesDone; lock.unlock()
                if input == .cameraFrames ? nextRow >= rowsTable.rows : (last && waiting == 0) {
                    backlogDoneAt = Markers.now
                    break
                }
                if !advanced && waiting == 0, let stopped = stopTime, Markers.now - stopped > 60 {
                    failure = "the video was not completed within 60 s of the stop"
                }
            }
            if !advanced { idle() }
            pauseIfNeeded()
        }
        if isCancelled || failure != nil { return }
        // ORB-SLAM3's end, as after the recording.
        result = try feed.finish(trackSeconds: busy)
        endDoneAt = Markers.now
        self.feed = nil
    }

    /// The next closed piece whose rows and IMU are all there. Whether one was read.
    private func feedPieces(_ feed: OrbSlamFeed) throws -> Bool {
        lock.lock()
        let piece = piecesDone < closed.count ? closed[piecesDone] : nil
        lock.unlock()
        guard let p = piece, let tt = rowsTable.column("timestamp") else { return false }
        if p.frames == 0 { piecesDone += 1; return true }   // no picture went in (the join leaves it out too)
        let lastRow = picturesDone + p.frames - 1
        guard lastRow < tt.count, imuReady(past: tt[lastRow] + feed.start.delay + 0.005) else { return false }
        let asset = AVURLAsset(url: p.url)
        guard let track = asset.tracks(withMediaType: .video).first else { failure = "piece \(p.index) has no video track"; return false }
        if firstVideoFrameLost(track) { failure = "the first picture of piece \(p.index) cannot be read"; return false }
        if Int(abs(track.naturalSize.height)) / factor != workingRows { failure = "piece \(p.index) is not of the video's size"; return false }
        if p.firstFrame != picturesDone { failure = "piece \(p.index) starts at picture \(p.firstFrame), not \(picturesDone)"; return false }
        let tic = Markers.now
        let before = feed.framesDecoded
        let read = try Markers.interval("during: ORB-SLAM3 piece", in: Markers.live) {
            try feedOrbSlamPart(asset: asset, track: track, feed: feed, frameT: Array(tt[picturesDone...lastRow]), recording: true,
                                rows: rows, workingRows: workingRows, workingColumns: workingColumns)
        }
        busy += Markers.now - tic
        if !read { failure = "piece \(p.index) cannot be read"; return false }
        picturesDone += feed.framesDecoded - before
        piecesDone += 1
        lock.lock(); progressShare = Double(picturesDone) / Double(max(rowsTable.rows, 1)); lock.unlock()
        return true
    }

    /// The camera pictures of the rows whose IMU is there, in order. Whether a row was looked at.
    private func feedCameraFrames(_ feed: OrbSlamFeed) throws -> Bool {
        guard let tt = rowsTable.column("timestamp") else { return false }
        var advanced = false
        while nextRow < tt.count && imuReady(past: tt[nextRow] + feed.start.delay + 0.005) && !isCancelled {
            let i = nextRow
            nextRow += 1
            advanced = true
            feed.framesDecoded += 1
            let t = tt[i] + feed.start.delay
            guard feed.chooses(t) else { continue }
            chosen += 1
            lock.lock()
            let picture = pictures.removeValue(forKey: tt[i])
            for old in pictures.keys where old < tt[i] { pictures.removeValue(forKey: old) }
            lock.unlock()
            guard let gray = picture else {
                // Left out on the camera side, or chosen differently there (at the start): both sides go on from it.
                missing += 1
                feed.skip(t)
                reseed(after: tt[i])
                continue
            }
            let tic = Markers.now
            guard try feed.add(gray, width: workingColumns, height: workingRows, time: t, recording: true) else {
                failure = "another computation of ORB-SLAM3 still runs"
                return advanced
            }
            busy += Markers.now - tic
            if i % 30 == 0 { lock.lock(); progressShare = Double(nextRow) / Double(max(rowsTable.rows, 1)); lock.unlock() }
        }
        return advanced
    }

    /// The camera side's choice of frames brought back in step with ORB-SLAM3's: from the last
    /// frame handed over, over the frames saved since.
    private func reseed(after last: Double) {
        lock.lock()
        chain = last
        for time in saved where time > last && time - chain >= spacing { chain = time }
        lock.unlock()
    }

    // MARK: At the end

    /// Waits for the work left after the stop and ORB-SLAM3's end, and checks what it was started
    /// with against the complete recording. Returns the result if it stands for ORB-SLAM3's
    /// first run, and what happened for orbslam3_timing.json. `progress` gets the share done and
    /// returns false to stop.
    func finish(progress: ((Double) -> Bool)? = nil) -> (result: OrbSlamPassResult?, info: [String: Any]) {
        while finished.wait(timeout: .now() + 0.25) == .timedOut {
            lock.lock(); let share = progressShare; lock.unlock()
            if let report = progress, !report(share) { cancel() }
        }
        finished.signal()   // a second call returns at once
        return outcome()
    }

    /// What `finish` returns, once the work is over.
    private func outcome() -> (result: OrbSlamPassResult?, info: [String: Any]) {
        lock.lock()
        let joined = join, stopped = stoppedAt ?? Markers.now, pressure = stopPressure, out = leftOut, wrong = wrongSize
        lock.unlock()
        var why = failure
        if isCancelled && why == nil { why = "stopped" }
        if wrong && why == nil { why = "the camera's pictures are not of the video's size" }
        let frames = readNumberTable(directory.appendingPathComponent("odometry.csv"))
        let now = prerollParts(of: directory, before: frames["timestamp"]?.first ?? 0, wait: 0)
        let all = mergedImu(now.map { $0.imu } + [readNumberTable(directory.appendingPathComponent("imu.csv"))])
        let whole = OrbSlamStart(frames: frames, imuT: all.map { $0.t }, delay: usedStart?.delay ?? keptDelay)
        if result != nil, why == nil {
            if input == .pieces, joined?.checked != true { why = "the pieces were not joined: " + (joined?.failure ?? "no join") }
            if input == .pieces, let j = joined, j.checked, j.frames != picturesDone { why = "\(picturesDone) pictures read from the pieces, \(j.frames) in the video" }
            if input == .cameraFrames && Double(missing) > DuringRecordingTracker.missingAllowed * Double(max(chosen, 1)) {
                why = "\(missing) of \(chosen) camera pictures missing"
            }
            // What the pass after the recording reads, now that all is written.
            if now.map({ $0.video.path }) != preroll.map({ $0.video.path }) || now.map({ $0.frameT.count }) != preroll.map({ $0.frameT.count }) {
                why = "the pieces from before the recording changed"
            }
            func bits(_ s: (t: Double, a: V3, w: V3)) -> [UInt64] { [s.t, s.a.x, s.a.y, s.a.z, s.w.x, s.w.y, s.w.z].map { $0.bitPattern } }
            if released.count != all.count || !zip(released, all).allSatisfy({ bits($0) == bits($1) }) {
                why = "the IMU read while recording differs from the file"
            }
        } else if why == nil { why = "nothing was computed" }
        var info: [String: Any] = [
            "input": input.rawValue, "used": why == nil, "tracking_s": busy, "low_power_mode": lowPower,
            "frames_total": frames["timestamp"]?.count ?? 0, "frames_done_before_stop": atStop?.frames ?? 0,
            "stop_to_backlog_done_s": (backlogDoneAt ?? Markers.now) - stopped,
            "stop_to_end_done_s": (endDoneAt ?? Markers.now) - stopped,
            "recorder_dropped_frames": pressure.dropped, "writer_waited_s": pressure.writerWaited,
            "pauses": ["count": pauses, "s": pausedSeconds, "reasons": pauseReasons],
            "thermal": ["at_start": thermal.start, "highest": thermal.highest, "at_stop": PassTiming.thermal()],
            "started_s_before_stop": stopped - started,
            "delay_kept_s": keptDelay,
        ]
        if let w = why { info["not_used_because"] = w }
        if freeLowest.isFinite { info["free_memory_lowest_mb"] = freeLowest }
        if let tt = frames["timestamp"], let first = tt.first, let row = atStop?.frames, row < tt.count {
            info["backlog_at_stop"] = ["frames": tt.count - row, "video_s": tt[tt.count - 1] - tt[row]]
        }
        if let s = startedAt, let used = usedStart {
            info["started_at_s"] = s
            info["intrinsics_from_s"] = s
            info["delay_from"] = delayFrom
            info["delay_used_s"] = used.delay
            info["start"] = used.json
        }
        if let r = result { info["frames_handed"] = r.frames }
        if let w = whole { info["start_of_whole"] = w.json }
        if input == .pieces {
            lock.lock(); let n = closed.count; lock.unlock()
            info["piece_s"] = DuringRecordingTracker.pieceSeconds
            info["pieces"] = n
            info["pieces_done_before_stop"] = atStop?.pieces ?? 0
            if let j = joined { info["join"] = j.json }
        } else {
            info["camera_frames_chosen"] = chosen
            info["camera_frames_missing"] = missing
            info["camera_frames_left_out"] = out
        }
        return (why == nil ? result : nil, info)
    }
}

/// ORB-SLAM3's result from the recording (`DuringRecordingOrbSlam`), kept on disk until the pass
/// after the recording takes it or decides against it: phone_vio/orbslam3_during_recording.json,
/// the numbers as their bits (base64), so that the result is the one computed. Before 4 Dec 2026
/// it waited in memory only and was lost when the app ended.
enum OrbSlamDuringStore {
    struct Stored {
        var result: OrbSlamPassResult?
        var info: [String: Any]
        var loopClosing: Bool
        var earlyIntrinsics = false
        /// Computed by the plain port. A result stored by an earlier app version (no "plain_port" in
        /// its record) is not taken by the pass after the recording, which computes it again.
        var plainPort = false
    }

    static func url(_ directory: URL) -> URL {
        directory.appendingPathComponent("phone_vio").appendingPathComponent("orbslam3_during_recording.json")
    }

    private static func pack(_ values: [Double]) -> String { values.withUnsafeBytes { Data($0) }.base64EncodedString() }
    private static func unpack(_ text: Any?) -> [Double]? {
        guard let s = text as? String, let data = Data(base64Encoded: s), data.count % 8 == 0 else { return nil }
        return data.withUnsafeBytes { Array($0.bindMemory(to: Double.self)) }
    }

    static func save(_ result: OrbSlamPassResult?, info: [String: Any], loopClosing: Bool, earlyIntrinsics: Bool = false, to directory: URL) {
        var d: [String: Any] = ["info": info, "loop_closing": loopClosing, "plain_port": true]
        if earlyIntrinsics { d["early_intrinsics"] = true }
        if let r = result {
            d["result"] = [
                "ns": pack(r.ns), "p": pack(r.p.flatMap { [$0.x, $0.y, $0.z] }),
                "q": pack(r.q.flatMap { [$0.imag.x, $0.imag.y, $0.imag.z, $0.real] }),
                "points": pack(r.points.flatMap { [$0.x, $0.y, $0.z] }), "up": r.up.map { pack([$0.x, $0.y, $0.z]) } ?? "",
                "numbers": pack([Double(r.frames), Double(r.located), r.preroll, Double(r.maps), Double(r.keyframes), r.delay,
                                 r.loadSeconds, r.trackSeconds, r.pathLength, r.fastest, r.decodeSeconds, r.reduceSeconds,
                                 r.slamSeconds, r.finishSeconds, Double(r.framesDecoded)]),
            ]
        }
        guard JSONSerialization.isValidJSONObject(d), let data = try? JSONSerialization.data(withJSONObject: d) else { return }
        try? FileManager.default.createDirectory(at: url(directory).deletingLastPathComponent(), withIntermediateDirectories: true)
        try? data.write(to: url(directory), options: .atomic)
    }

    static func load(_ directory: URL) -> Stored? {
        guard let data = try? Data(contentsOf: url(directory)),
              let d = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any] else { return nil }
        var out = Stored(result: nil, info: d["info"] as? [String: Any] ?? [:],
                         loopClosing: (d["loop_closing"] as? NSNumber)?.boolValue ?? true,
                         earlyIntrinsics: (d["early_intrinsics"] as? NSNumber)?.boolValue ?? false,
                         plainPort: (d["plain_port"] as? NSNumber)?.boolValue ?? false)
        if let r = d["result"] as? [String: Any], let ns = unpack(r["ns"]), let p = unpack(r["p"]), let q = unpack(r["q"]),
           let points = unpack(r["points"]), let n = unpack(r["numbers"]), n.count == 15,
           p.count == 3 * ns.count, q.count == 4 * ns.count, points.count % 3 == 0 {
            let up = unpack(r["up"]).flatMap { $0.count == 3 ? V3($0[0], $0[1], $0[2]) : nil }
            var result = OrbSlamPassResult(ns: ns, p: (0..<ns.count).map { V3(p[3 * $0], p[3 * $0 + 1], p[3 * $0 + 2]) },
                                           q: (0..<ns.count).map { simd_quatd(ix: q[4 * $0], iy: q[4 * $0 + 1], iz: q[4 * $0 + 2], r: q[4 * $0 + 3]) },
                                           points: (0..<points.count / 3).map { V3(points[3 * $0], points[3 * $0 + 1], points[3 * $0 + 2]) },
                                           up: up, frames: Int(n[0]), located: Int(n[1]), preroll: n[2], maps: Int(n[3]), keyframes: Int(n[4]),
                                           delay: n[5], loadSeconds: n[6], trackSeconds: n[7], pathLength: n[8], fastest: n[9])
            result.decodeSeconds = n[10]; result.reduceSeconds = n[11]; result.slamSeconds = n[12]; result.finishSeconds = n[13]
            result.framesDecoded = Int(n[14])
            out.result = result
        }
        return out
    }

    static func remove(_ directory: URL) { try? FileManager.default.removeItem(at: url(directory)) }
}

// MARK: - ORB-SLAM3's viewer (OrbSlamSwift/README.md E13b)

/// One picture of ORB-SLAM3's viewer, taken after a frame (`OrbSlamPort.viewerShot`): what
/// FrameDrawer::DrawFrame / DrawTextInfo and MapDrawer::DrawKeyFrames / DrawMapPoints / DrawCurrentCamera
/// read (OrbSlamSwift E13a), as values, and the camera picture with its points. The views of MapView.swift
/// (`OrbSlamViewerPage`) draw it.
struct OrbSlamViewerShot {
    var frame = FrameDrawerSnapshot()
    var map = MapDrawerSnapshot()
    /// Tracking::mState after the frame (the picture's state is the drawer's, `frame.state`)
    var state = Tracking.eTrackingState.SYSTEM_NOT_READY.rawValue
    /// The tracker's reference keyframe (mpReferenceKF), marked in the map
    var referenceKF: Int?
    var imuInitialised = false
    var onlyTracking = false
    /// MapDrawer's sizes (the settings' Viewer.KeyFrameSize and Viewer.CameraSize)
    var keyFrameSize: Float = 0.05
    var cameraSize: Float = 0.08
    /// The frame as DrawFrame draws it (8 bit grey with the coloured marks), `width` x `height`
    var picture: CGImage?
    var width = 0, height = 0
    /// Its time on the IMU clock [s], frames handed over so far, and whether it is of the recording (not before it)
    var time = 0.0
    var handed = 0
    var recording = true
}

/// FrameDrawer::DrawFrame (imageScale 1, as the app's settings have no resize): the frame in grey, and
///  - initialising: a line from each keypoint of the initial frame to its match in this one, green;
///  - tracking: a square of 10 pixels and a dot of radius 2 at each keypoint that tracks a map point (green)
///    or a point of visual odometry only (blue, localisation mode);
///  - lost: the frame alone.
/// The colours are the C++'s (OpenCV's BGR (0,255,0) and (255,0,0)). The initialisation's index into the
/// current keys is checked here; the C++ reads it unchecked (FrameDrawer.cc:123, :128).
func orbSlamFramePicture(_ gray: [UInt8], width: Int, height: Int, _ s: FrameDrawerSnapshot) -> CGImage? {
    guard width > 0, height > 0, gray.count >= width * height,
          let ctx = CGContext(data: nil, width: width, height: height, bitsPerComponent: 8, bytesPerRow: 0,
                              space: CGColorSpaceCreateDeviceRGB(), bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue) else { return nil }
    let data = gray.withUnsafeBufferPointer { Data(buffer: UnsafeBufferPointer(rebasing: $0[0..<(width * height)])) } as CFData
    if let provider = CGDataProvider(data: data),
       let image = CGImage(width: width, height: height, bitsPerComponent: 8, bitsPerPixel: 8, bytesPerRow: width,
                           space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGBitmapInfo(rawValue: 0), provider: provider,
                           decode: nil, shouldInterpolate: false, intent: .defaultIntent) {
        ctx.draw(image, in: CGRect(x: 0, y: 0, width: width, height: height))
    }
    // Pixel coordinates as OpenCV's, from the top left
    ctx.translateBy(x: 0, y: CGFloat(height))
    ctx.scaleBy(x: 1, y: -1)
    ctx.setLineWidth(1)
    let standard = CGColor(red: 0, green: 1, blue: 0, alpha: 1), odometry = CGColor(red: 0, green: 0, blue: 1, alpha: 1)
    if s.state == Tracking.eTrackingState.NOT_INITIALIZED.rawValue {
        ctx.setStrokeColor(standard)
        for i in 0..<min(s.iniMatches.count, s.iniKeys.count) where s.iniMatches[i] >= 0 && s.iniMatches[i] < s.currentKeys.count {
            let a = s.iniKeys[i], b = s.currentKeys[s.iniMatches[i]]
            ctx.move(to: CGPoint(x: CGFloat(a.x), y: CGFloat(a.y)))
            ctx.addLine(to: CGPoint(x: CGFloat(b.x), y: CGFloat(b.y)))
        }
        ctx.strokePath()
    } else if s.state == Tracking.eTrackingState.OK.rawValue {
        let r: CGFloat = 5
        for i in 0..<min(s.currentKeys.count, s.isMap.count, s.isVO.count) where s.isVO[i] || s.isMap[i] {
            let k = s.currentKeys[i], x = CGFloat(k.x), y = CGFloat(k.y)
            let colour = s.isMap[i] ? standard : odometry
            ctx.setStrokeColor(colour)
            ctx.setFillColor(colour)
            ctx.stroke(CGRect(x: x - r, y: y - r, width: 2 * r, height: 2 * r))
            ctx.fillEllipse(in: CGRect(x: x - 2, y: y - 2, width: 4, height: 4))
        }
    }
    return ctx.makeImage()
}

/// FrameDrawer::DrawTextInfo's line under the picture, word for word (its leading and trailing spaces
/// too). RECENTLY_LOST has no line in the C++; here it says so (the app's words, in the C++'s manner).
func orbSlamStatusLine(_ s: FrameDrawerSnapshot) -> String {
    switch Tracking.eTrackingState(rawValue: s.state) {
    case .NO_IMAGES_YET: return " WAITING FOR IMAGES"
    case .NOT_INITIALIZED: return " TRYING TO INITIALIZE "
    case .OK:
        var line = s.onlyTracking ? "LOCALIZATION | " : "SLAM MODE |  "
        line += "Maps: \(s.nMaps), KFs: \(s.nKFs), MPs: \(s.nMPs), Matches: \(s.nTracked)"
        if s.nTrackedVO > 0 { line += ", + VO matches: \(s.nTrackedVO)" }
        return line
    case .LOST: return " TRACK LOST. TRYING TO RELOCALIZE "
    case .SYSTEM_NOT_READY: return " LOADING ORB VOCABULARY. PLEASE WAIT..."
    case .RECENTLY_LOST: return " RECENTLY LOST: ON THE IMU ALONE "
    default: return ""
    }
}

/// ORB-SLAM3's viewer on a stored recording (OrbSlamSwift/README.md E13b): the recording replayed through the Swift
/// port exactly as the pass after the recording hands it over (`runOrbSlamPass`, with the settings the page's
/// pass takes, `Setup`), with the viewer's menu (Viewer::Run): step by step, at the recording's speed or as
/// fast as it goes, localisation mode, reset of the active map, stop. After a frame, on the replay's thread (the
/// only one that may look into the port while it runs sequentially, `OrbSlamPort.drawings`), a picture of the
/// viewer is taken (`onShot`): every frame when stepping, else at most `shotsPerSecond`. Nothing is written into
/// the recording: its result is the pass's, and localisation mode or a reset change only this replay. One
/// ORB-SLAM3 runs at a time (`OrbSlamPort`): the replay waits for a pass that runs.
final class OrbSlamReplay {
    struct Setup {
        var directory: URL
        var vocabulary: URL
        var delay: Double
        var loopClosing: Bool
        var earlyIntrinsics: Bool
    }
    let setup: Setup
    static var shotsPerSecond = 15.0      // a check on a Mac takes one after every frame (scripts/semilive_check)
    /// On the replay's thread: a picture of the viewer.
    var onShot: ((OrbSlamViewerShot) -> Void)?
    /// On the replay's thread: the share of the recording done.
    var onProgress: ((Double) -> Void)?
    /// On the replay's thread, at the end: the path ORB-SLAM3 saved at the end of the recording, or why it ended
    /// before ("stopped" for Stop).
    var onEnd: ((_ result: OrbSlamPassResult?, _ failure: String?) -> Void)?

    private let condition = NSCondition()
    // under condition
    private var paused: Bool
    private var steps = 0
    private var stopping = false
    private var realTime = true
    private var commands: [(OrbSlamPort) -> Void] = []
    // the replay thread's own
    private var lastShot = -Double.infinity
    private var clock: (wall: Double, t: Double)?
    private var handed = 0

    /// `paused`: starts with the first frame and waits for `play` or `step`.
    init(_ setup: Setup, paused: Bool = false) {
        self.setup = setup
        self.paused = paused
    }

    /// Starts the replay's thread (with a stack as the pass's: ORB-SLAM3 puts more than 512 kB on it).
    func start() {
        let worker = Thread { self.run() }
        worker.qualityOfService = .userInitiated
        worker.stackSize = 16 << 20
        worker.name = "orbslam3 viewer"
        worker.start()
    }

    func play() { change { self.paused = false } }
    func pause() { change { self.paused = true } }
    /// Step By Step: one frame more, then it waits.
    func step() { change { self.paused = true; self.steps += 1 } }
    /// Stop: ORB-SLAM3 shut down after the frame it is in; nothing is saved.
    func stop() { change { self.stopping = true } }
    /// At the recording's speed, or as fast as it goes.
    func setRealTime(_ on: Bool) { change { self.realTime = on } }
    func setLocalizationMode(_ on: Bool) { change { self.commands.append { $0.setLocalizationMode(on) } } }
    func resetActiveMap() { change { self.commands.append { $0.resetActiveMap() } } }

    private func change(_ what: @escaping () -> Void) {
        condition.lock()
        what()
        condition.signal()
        condition.unlock()
    }

    private func run() {
        var result: OrbSlamPassResult?, failure: String?
        do {
            result = try runOrbSlamPass(directory: setup.directory, vocabulary: setup.vocabulary, delay: setup.delay,
                                        loopClosing: setup.loopClosing, earlyIntrinsics: setup.earlyIntrinsics, progress: { share in
                                            self.onProgress?(share)
                                            self.condition.lock(); defer { self.condition.unlock() }
                                            return !self.stopping
                                        }, afterFrame: { engine, gray, width, height, t, recording in
                                            try self.frame(engine, gray, width, height, t, recording)
                                        })
        } catch {
            failure = "\(error)"
        }
        onEnd?(result, failure)
    }

    /// After each frame: the picture, the pace, the pause, then the viewer's commands, so that they take
    /// effect at the next frame as in the C++ (System::Track* reads the requests before tracking).
    private func frame(_ engine: OrbSlamEngine, _ gray: [UInt8], _ width: Int, _ height: Int, _ t: Double, _ recording: Bool) throws {
        handed += 1
        condition.lock()
        let stepping = paused, paced = realTime
        condition.unlock()
        let now = ProcessInfo.processInfo.systemUptime
        if let port = engine as? OrbSlamPort, stepping || now - lastShot >= 1 / OrbSlamReplay.shotsPerSecond,
           var shot = port.viewerShot(gray: gray, width: width, height: height) {
            lastShot = now
            shot.time = t
            shot.handed = handed
            shot.recording = recording
            onShot?(shot)
        }
        if paced && !stepping {
            if let c = clock {
                let due = (t - c.t) - (ProcessInfo.processInfo.systemUptime - c.wall)
                if due > 0 { Thread.sleep(forTimeInterval: min(due, 1)) }
            } else {
                clock = (now, t)
            }
        }
        condition.lock()
        var waited = false
        while paused && steps == 0 && !stopping {
            waited = true
            condition.wait()
        }
        if steps > 0 { steps -= 1; waited = true }
        if !realTime { waited = true }
        let todo = commands
        commands = []
        let stop = stopping
        condition.unlock()
        if waited { clock = nil }   // the recording's speed counts again from the next frame
        if let port = engine as? OrbSlamPort { for c in todo { c(port) } }
        if stop { throw RecordingPassError.stopped }
    }
}

/// ORB-SLAM3's viewer while ORB-SLAM3 follows the recording (`DuringRecordingOrbSlam`, "Compute during the
/// recording"): it only looks, at most `shotsPerSecond` while someone watches, on the worker's thread between two
/// frames. The replay's controls (localisation mode, reset, step) would change the result the pass after the
/// recording takes from this work, so it has none.
final class OrbSlamLiveTap {
    static let shotsPerSecond = 5.0
    private let lock = NSLock()
    private var watcher: ((OrbSlamViewerShot) -> Void)?
    private var lastShot = -Double.infinity   // the worker's own
    private var handed = 0

    /// Called on the worker's thread with each picture; nil stops looking.
    func watch(_ onShot: ((OrbSlamViewerShot) -> Void)?) {
        lock.lock(); watcher = onShot; lock.unlock()
    }

    func frame(_ engine: OrbSlamEngine, _ gray: [UInt8], _ width: Int, _ height: Int, _ t: Double, _ recording: Bool) {
        handed += 1
        lock.lock(); let watcher = self.watcher; lock.unlock()
        guard let watcher = watcher else { return }
        let now = ProcessInfo.processInfo.systemUptime
        guard now - lastShot >= 1 / OrbSlamLiveTap.shotsPerSecond, let port = engine as? OrbSlamPort,
              var shot = port.viewerShot(gray: gray, width: width, height: height) else { return }
        lastShot = now
        shot.time = t
        shot.handed = handed
        shot.recording = recording
        watcher(shot)
    }
}
