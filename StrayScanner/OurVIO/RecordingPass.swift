//
//  RecordingPass.swift
//  Our VIO
//
//  The careful pass over a finished recording, apart from the live preview: tracks with the
//  preview's settings on every frame the odometry is meant for (the preview may have skipped
//  some; `TrackingLane`), estimates the delay between camera and IMU from the recording itself,
//  and only then runs the odometry and the fit to the accelerometer (`finishRecordingPass`).
//
//  Its settings come in as a value (`RecordingPassConfig`, also `OurVIOSettings`), and what it
//  reads of the recording besides the pictures and the IMU as another (`PassContext`): the app
//  reads the files (Guidance/RecordingReader.swift in the app: the video, odometry.csv, imu.csv,
//  the pieces from before the recording), so the same pass runs on the phone and on the Mac
//  (scripts/final_check).
//

import Foundation
import CoreVideo
import simd
import os

// MARK: - Time markers

/// Time markers for Instruments (os_signpost) and the timing stored with each result
/// (`PassTiming`). Subsystem io.github.benejung.phonevio; category "pass" for the computations
/// after a recording, "live" for what runs while recording (scripts/profiling/README.md).
public enum Markers {
    public static let subsystem = "io.github.benejung.phonevio"
    public static let pass = OSSignposter(subsystem: subsystem, category: "pass")
    public static let live = OSSignposter(subsystem: subsystem, category: "live")

    /// Seconds on a clock that only runs forward.
    public static var now: Double { Double(DispatchTime.now().uptimeNanoseconds) * 1e-9 }

    /// Runs `body` as an interval `name` of `log` and adds the time it took to `total`.
    public static func measure<T>(_ name: StaticString, into total: inout Double, in log: OSSignposter = pass, _ body: () throws -> T) rethrows -> T {
        let state = log.beginInterval(name, id: log.makeSignpostID())
        let started = now
        defer { total += now - started; log.endInterval(name, state) }
        return try body()
    }

    /// Runs `body` as an interval `name` of `log`.
    public static func interval<T>(_ name: StaticString, in log: OSSignposter = pass, _ body: () throws -> T) rethrows -> T {
        let state = log.beginInterval(name, id: log.makeSignpostID())
        defer { log.endInterval(name, state) }
        return try body()
    }
}


public struct RecordingPassConfig {
    // The live tracker's own settings (240 rows). Until 1 Dec 2026 this pass tracked at 480
    // rows with the image values turned into light: better on bright recordings (9.1 against
    // 9.2 and 7.0 against 8.4 cm), but in dim light it broke into maps of 1-2 s and fell far
    // behind live (74f9907916: 53 against 39.6 cm, 5027634d8d: 122 against 99). With live's
    // settings the pass cannot fall behind live by its tracking (docs/OWN_VIO.md, "Full pass
    // against live: where it loses").
    public var tracker = LiveTrackerConfig()
    // The pass trusts the gyro four times more than the live odometry does (biasSigma 0.0025
    // against 0.01 rad/s): measured on eight recordings, five draws, nearer to ARKit on the long
    // and bright ones (loop 11.4 -> 7.0 cm, ae44866562 28.6 -> 14.7, SE 8.1 -> 4.8), farther on
    // the dark 5027634d8d at half rate (59.3 -> 77.8). docs/OWN_VIO.md, "Sweep of the gyro prior".
    public var odometry: OdometryConfig = { var c = OdometryConfig(); c.biasSigma = 0.0025; return c }()
    public var mounting = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))  // as in LiveOdometryConfig
    public var frameRate = 30.0           // frames per second used; a faster video is thinned
    // Pictures weighed by their light: a frame darker than `weighFullAt` (mean, 0-255) counts as
    // noisier by sqrt(weighFullAt / brightness), up to `weighMost` times, when its position and
    // orientation are fitted; the gyro then carries more of the orientation there.
    public var weighByLight = false
    public var weighFullAt: Float = 60
    public var weighMost = 3.0
    // s, used for tracking and whenever the estimate is not trusted. 0 since 2 Dec 2026: the 15 ms before were the video's lost first frame (docs/OWN_VIO.md, "Every picture one frame late"); measured without it: -3 to +4 ms
    public var assumedDelay = 0.0
    public var estimateDelay = true
    public var delaySearch = 0.06         // s around the assumed delay
    // The video's first frame cannot be read in recordings made before 3 Dec 2026, and the row of
    // odometry.csv that belongs to it is left out (docs/OWN_VIO.md, "Every picture one frame
    // late"). false: every picture gets the row before its own, as until 2 Dec; to compare only.
    public var dropRowOfLostFrame = true
    // For checks (docs/OWN_VIO.md, "Fitting points against misfit"): added to the delay after it
    // was estimated, so that the tracking is the same for every value tried.
    public var delayOffset = 0.0          // s
    public var referenceRows = 480.0      // image height the odometry's pixel thresholds refer to
    // Image values turned into light intensities before tracking: worth it at 480 rows on
    // bright recordings, no difference at 240 rows (6.0 against 5.9 cm), harmful in dim light.
    public var linear = false
    public var waitForVideo = 0.0         // s to wait for a video that is still being closed
    // The focal length of each frame as ARKit reports it, instead of one value for the
    // recording: with autofocus the lens moves, and the focal length with it (2.6 % within
    // one recording of 30 Nov 2026).
    public var perFrameIntrinsics = true
    public var usePreroll = true          // read what was kept from before the recording, if there is any
    public var everyNth = 0               // for checks: take frames by counting instead of by time
    public var odometryEvery = 1          // for checks: track all frames, give the odometry every n-th
    public var dumpTracks: URL? = nil     // for checks: the tracks as frame,id,x,y in working pixels
    // Loop closing (LoopClosing.swift): places seen twice are recognised and the
    // drift between the visits is taken out of the path. Off gives the plain odometry.
    // On by default since 4 Dec 2026 (user: the defaults as good as possible): with the whole
    // fit, EuRoC MH_01 26.6 to 8.5 cm, V1_01 17.0 to 3.9 cm from ground truth (OWN_VIO "Our own
    // method against real ground truth"). Off until then: neutral against ARKit. The app sets it
    // from its setting (ResultSettings.ownLoopClosing).
    public var loopClosing = true
    public var loop = LoopConfig()
    // Rejoining the map from before a loss by the pictures (LoopClosing.swift,
    // `rejoinMaps`): uses the same described frames as loop closing.
    public var rejoin = false
    public var rejoinConfig = RejoinConfig()
    /// The lever arm (5 Dec 2026; docs/OWN_VIO.md, "The lever arm"): the accelerometer does not sit
    /// at the camera centre, so when the phone turns it feels accelerations the camera does not.
    /// Left out, the scale comes out wrong (TUM-VI room1 4.4 % short, 7.33 cm; with it 4.32 cm).
    /// `leverArm`: where the accelerometer sits from the camera centre, m, in camera axes (x right,
    /// y down, z forward in the picture), if known (datasets: from their calibration); zero: not
    /// given. Given, the accelerometer is moved to the camera centre before anything uses it
    /// (`accelMovedToCamera`).
    public var leverArm = V3(0, 0, 0)
    /// Not given: the alignment estimates it (three more unknowns, `InertialAlignConfig.leverArm`),
    /// and the whole fit gets the accelerometer moved by that estimate. An estimate longer than
    /// `leverArmLimit` is not used. On by default since 5 Dec 2026 (defaults are chosen by accuracy
    /// against real ground truth): 5 runs each, MH_01 8.5 to 6.3 cm, room1 7.3
    /// to 4.3, V1_01 3.9 to 4.6 (a known `leverArm`: 6.0, 3.6, 4.3). On phones not yet steady:
    /// three recordings of one iPhone 17 Pro gave 3.7, 3.3 and 8.4 cm.
    public var estimateLeverArm = true
    public var leverArmLimit = 0.25       // m
    /// One fit over the whole recording after the pass (WholeFit.swift; docs/OWN_VIO.md, "One fit
    /// over the whole recording"): the path and the map are replaced by the fitted ones. On by
    /// default since 4 Dec 2026, with loop closing (see `loopClosing`).
    public var wholeFit = true
    public var wholeFitEvery = 3          // the fit uses every n-th frame of the pass
    public var wholeFitConfig = WholeFitConfig()
    // With loop closing on, a place seen again goes into a second fit as a tie between the two
    // frames instead of a shift spread over the path afterwards.
    public var wholeFitLoops = true
    // ARKit's motion between neighbouring frames as one more term of the fit. Off: our own
    // odometry never reads ARKit. On, the result is ARKit's path refined by our points and
    // has to be marked as such.
    public var wholeFitArkit = false
    // The LiDAR's distance to every tracked point as one more term of the fit, where the
    // recording has depth pictures. Off: our own odometry never reads the LiDAR. On, the
    // result is LiDAR-assisted and has to be marked as such.
    public var wholeFitDepth = false
    public var dumpOdometry: URL? = nil    // for checks: <url>.frames and <url>.imu, the raw odometry and the IMU (step 4e)
    public var stitchSeed = -1            // for checks: a second odometry run with this seed, stitched in (step 4c)
    public var stitchEvery = 0.0          // s per piece
    public var stitchJoin = false         // step 4d-1: bring each piece into the unit of the one before, same segment
    // Rolling shutter. The sensor reads the picture row by row: a point in row v was seen at
    // the frame's time + (v / rows - 0.5) * readout. With a readout time given, every ray is
    // turned by what the gyro measured over that time, so that all rays of a frame refer to
    // one instant (rotation only; the camera moves under a millimetre in that time). Signed:
    // negative if the sensor reads from the bottom row up. 0: off, the picture is taken as
    // one instant. Off by default: on hand-held recordings the readout time cannot be
    // measured and the correction changes nothing that can be told from the spread between
    // runs (docs/OWN_VIO.md, "Rolling shutter in the app").
    public var readout = 0.0              // s
    public var readoutAlongColumns = false  // the sensor reads column by column (a picture stored turned)
    // The readout time measured from the recording by the odometry itself (RollingShutter.swift):
    // the odometry runs once for every candidate readout time, and the one with the most
    // fitting points is used. Costs one run of the odometry per candidate (not of the
    // tracker), so it is for measuring a phone once, not for every recording.
    public var estimateReadout = false
    public var useMeasuredReadout = true  // correct with what was measured (if a peak was found); false: measure only
    public var readoutCandidates: [Double] = stride(from: -0.030, through: 0.0401, by: 0.005).map { $0 }
    public var injectReadout = 0.0        // s; for checks: a rolling shutter of this readout time put into the rays first
    public var darkBelow: Float = 12      // mean brightness (0-255) under which a frame counts as too dark to see by
    // Following the brightness (docs/OWN_VIO.md, "Settings that follow the conditions", step 2):
    // while the picture is dimmer than `dimBelow` (mean image value), only every second frame is
    // tracked; above `dimBelow` x `dimHysteresis` every frame again; each state held at least
    // `dimDwell` s. In the dark every second frame won 31 of 42 windows and the standard none;
    // in bright light it fails on regular patterns, which this keeps it away from. 0: off.
    public var dimBelow: Float = 0
    // Probation in the dark (step 4, last test): in frames darker than `probationBelow`, a track
    // is handed to the odometry only after it has been followed for `probation` s. Points on the
    // sensor's pattern live a frame or two before the forward-backward check removes them. 0: off.
    public var probation = 0.0
    public var probationBelow: Float = 30
    public var dimHysteresis: Float = 1.3
    public var dimDwell = 1.0
    // Lens distortion, radial, about ARKit's principal point: a point at (x, y) in focal lengths
    // without distortion is seen at (x, y) (1 + k1 r^2 + k2 r^4). ARKit gives none for the back
    // camera (odometry.csv has its columns, empty). 0, 0: the rays are taken as they are.
    public var distortionK1: Float = 0
    public var distortionK2: Float = 0
    // Equidistant fisheye (Kannala-Brandt, ORB-SLAM3's KannalaBrandt8), for TUM-VI's cameras: a
    // ray at angle theta from the axis is seen at radius theta (1 + k1 theta^2 + k2 theta^4 +
    // k3 theta^6 + k4 theta^8) in focal lengths. Empty: no fisheye (the radial model above).
    // Points farther than `fisheyeMaxDeg` from the axis are not handed to the odometry: the
    // odometry's grid and the whole fit measure misfit on the image plane, which weights a
    // point by 1 / cos^2 theta (4 at 60 deg) and fails at 90. (4 Dec 2026, for TUM-VI.)
    public var fisheye: [Float] = []
    public var fisheyeMaxDeg: Float = 60
    // The decoder gives each frame at the tracker's size (the output size of AVAssetReader)
    // instead of the full frame averaged in blocks on the CPU (GrayImage). Other pixels, so
    // another result; off: as measured until 3 Dec 2026. Settings, own method.
    public var scaledDecode = false
    // How the camera sits in the phone from the recording itself (MountingCalibration.swift;
    // the method's design notes, section 3): off, `mounting` as given; measure,
    // the estimate goes into the log (and the result's `mounting`) only; apply, it replaces
    // `mounting` when its gates hold. Off by default: hand-held phone recordings mostly turn about
    // one axis, and then the rotation about it cannot be seen.
    public var mountingCalibration = MountingCalibration.off
    public var mountingCheck = MountingConfig()

    /// The fit to the accelerometer's settings (`OdometryConfig.align`).
    public var align: InertialAlignConfig {
        get { odometry.align }
        set { odometry.align = newValue }
    }

    /// The angle from the axis of a ray the fisheye shows at radius `rd` (focal lengths), by
    /// Newton's method, as ORB-SLAM3's KannalaBrandt8::unproject.
    public func fisheyeAngle(_ rd: Float) -> Float {
        let (k1, k2, k3, k4) = (fisheye[0], fisheye[1], fisheye[2], fisheye[3])
        var theta = rd
        for _ in 0..<10 {
            let t2 = theta * theta
            let f = theta * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4)))) - rd
            let df = 1 + t2 * (3 * k1 + t2 * (5 * k2 + t2 * (7 * k3 + t2 * 9 * k4)))
            let step = f / df
            theta -= step
            if abs(step) < 1e-7 { break }
        }
        return theta
    }

    /// Whether a point seen at (x, y) in focal lengths is close enough to the axis to be used.
    public func usable(_ x: Float, _ y: Float) -> Bool {
        guard fisheye.count == 4 else { return true }
        return fisheyeAngle((x * x + y * y).squareRoot()) <= fisheyeMaxDeg * .pi / 180
    }

    /// The ray (not normalised) of a point seen at (x, y) in focal lengths, distortion taken out.
    public func undistorted(_ x: Float, _ y: Float) -> SIMD3<Float> {
        if fisheye.count == 4 {
            let rd = (x * x + y * y).squareRoot()
            if rd < 1e-9 { return SIMD3<Float>(x, y, 1) }
            let theta = fisheyeAngle(rd)
            let r = tan(min(theta, 1.5))   // beyond 86 deg only for points that are dropped anyway
            return SIMD3<Float>(x / rd * r, y / rd * r, 1)
        }
        if distortionK1 == 0 && distortionK2 == 0 { return SIMD3<Float>(x, y, 1) }
        let rd2 = x * x + y * y
        var s: Float = 1   // undistorted = seen * s, found by fixed-point iteration
        for _ in 0..<5 {
            let r2 = rd2 * s * s
            s = 1 / (1 + distortionK1 * r2 + distortionK2 * r2 * r2)
        }
        return SIMD3<Float>(x * s, y * s, 1)
    }

    public init() {}
}

public struct RecordingPassResult {
    public var result: VioResult
    public var points: [V3]               // the map in the frame of the result
    public var colors: [SIMD3<UInt8>]     // one per point: its colour where it was first seen
    public var clockOffset: Double        // add to the result's times for the IMU clock
    public var pathLength: Double
    public var delay: Double              // s, the one used
    public var delayEstimate: CameraDelayEstimate?
    public var framesUsed: Int
    public var trackSeconds: Double
    public var odometrySeconds: Double
    public var rows: Int
    public var preroll = 0.0              // s from before the recording that went in
    public var loops: [LoopClosure] = []  // places recognised, if loop closing was on
    // The positions before loop closing moved them (same frames as the result), if it moved
    // any: the plain odometry of the same run, to compare the two on one recording.
    public var plain: [V3]?
    // Share of the recording's frames too dark to see by: there the tracked points sit on the
    // sensor's own pattern and the path comes out too short (docs/OWN_VIO.md, "Fixing the three").
    public var darkShare = 0.0
    public var readout = 0.0              // s, the readout time the rays were corrected with
    public var readoutScan: ReadoutScan?  // set if the readout time was measured from this recording
    // with `wholeFitConfig.estimateCamera`: readout time [s] and k1 as the whole fit found them (and used them)
    public var fitReadout: Double?
    public var fitK1: Double?
    // Time spent [s], for the timing beside the result (`PassTiming`): in the tracking (shared
    // with the runs tracked together), measuring the readout time, the whole fit, loop closing.
    public var tracking: TrackingTimes?
    public var trackerSeconds = 0.0
    public var framesTracked = 0
    public var readoutSeconds = 0.0
    public var wholeFitSeconds = 0.0
    public var loopSeconds = 0.0
    // The camera-IMU rotation from the recording, if `mountingCalibration` asked for it, and
    // whether the pass used it.
    public var mounting: MountingEstimate?
    public var mountingApplied = false
}

/// Time spent in the tracking part of a pass by the lanes read together [s].
public final class TrackingTimes {
    public var decode = 0.0               // in the decoder
    public var reduce = 0.0               // making the working images from the frames
    public var framesDecoded = 0
    public var wall = 0.0                 // from the start of the tracking to its end

    public init() {}
}

public enum RecordingPassError: Error, CustomStringConvertible {
    case missing(String)
    case video(String)
    case tooShort
    case stopped
    case noMap

    public var description: String {
        switch self {
        case .missing(let name): return "\(name) is missing or empty"
        case .video(let why): return "the video cannot be read: \(why)"
        case .tooShort: return "the recording is too short"
        case .stopped: return "stopped"
        case .noMap: return "ORB-SLAM3 never built a map from this recording (it needs a few seconds of varied motion at the start)"
        }
    }
}


/// A piece of what was kept from before the recording (PrerollRecorder), or the recording itself.
public struct RecordingPart {
    public var video: URL
    public var frames: [String: [Double]]   // its odometry.csv
    public var frameT: [Double]
    public var imu: [String: [Double]]      // its imu.csv (empty for the recording: read on its own)
    public var recording: Bool

    public init(video: URL, frames: [String: [Double]], frameT: [Double], imu: [String: [Double]], recording: Bool) {
        self.video = video; self.frames = frames; self.frameT = frameT; self.imu = imu; self.recording = recording
    }
}

extension RecordingPart {
    /// The part without the row of a first frame that cannot be read (`firstFrameLost`: the
    /// reader's `firstVideoFrameLost`), so that the k-th picture and the k-th row belong together.
    public func pairedWithPictures(firstFrameLost: Bool) -> RecordingPart {
        guard firstFrameLost, frameT.count > 1 else { return self }
        var out = self
        out.frameT = Array(frameT.dropFirst())
        out.frames = frames.mapValues { $0.count == frameT.count ? Array($0.dropFirst()) : $0 }
        return out
    }
}

extension RecordingPassConfig {
    /// Everything the tracking part of a pass reads from its config, in words: two configs
    /// with the same key track alike, and one tracking serves both (`trackRecording`).
    public var trackingKey: String {
        String(describing: (tracker, assumedDelay, delaySearch, frameRate, everyNth, usePreroll, dropRowOfLostFrame,
                            perFrameIntrinsics, linear, referenceRows, darkBelow, [dimBelow, dimHysteresis, probationBelow],
                            dimDwell, probation, distortionK1, distortionK2, fisheye, fisheyeMaxDeg, loopClosing || rejoin, loop.every, loop.corners,
                            loop.cornerDistance, wholeFit, wholeFit && wholeFitDepth, dumpTracks, scaledDecode))
    }
}

/// Runs `body` for 0..<n at the same time on the cores; the results come back in order.
public func concurrentResults<T>(_ n: Int, _ body: (Int) -> T) -> [T] {
    var out = [T?](repeating: nil, count: n)
    out.withUnsafeMutableBufferPointer { slots in
        DispatchQueue.concurrentPerform(iterations: n) { i in slots[i] = body(i) }
    }
    return out.map { $0! }
}


/// The rest of a pass after the tracking: the delay, the odometry, the fit to the
/// accelerometer and what follows. `lane` is left as it is, so that one tracking can serve
/// several configs that differ only here. Progress from 0.9: the readout scan to 0.91, the
/// odometry to 0.92, the whole fit (and its second fit with the loops) to 1, as the time goes
/// (phone recording 74f9907916 on the Mac: whole fit 19.1 s of 19.9 s after the tracking);
/// `stage` as for `runRecordingPass`. `context`: what the pass reads of the recording besides the
/// tracks (`PassContext`), made by the app's reader at the end of the recording.
public func finishRecordingPass(context: PassContext, lane: TrackingLane, config cfg: RecordingPassConfig,
                         progress: ((Double) -> Bool)? = nil, stage: ((String?) -> Void)? = nil) throws -> RecordingPassResult {
    var t = lane.t, ids = lane.ids, rays = lane.rays, ranges = lane.ranges, perUnit = lane.perUnit
    var brightness = lane.brightness, sharpness = lane.sharpness, places = lane.places, firstRecorded = lane.firstRecorded
    let colour = lane.colour, focal = lane.focal, rows = lane.rows, recorded = lane.recorded, dark = lane.dark
    let trackSeconds = lane.trackSeconds, firstFrameLost = lane.firstFrameLost
    let dimSwitches = lane.dimSwitches, dimSkipped = lane.dimSkipped, probationCount = lane.probationCount
    let stuckCount = lane.stuckCount, lossAll = lane.lossAll, lossYoung = lane.lossYoung, lossOld = lane.lossOld
    let newYoung = lane.newYoung, newOld = lane.newOld, verifyRejected = lane.verifyRejected
    // IMU in the camera frame: rotation rate, and specific force in m/s^2 (the app stores
    // Core Motion's value, which is minus the specific force in g).
    let kept = lane.kept
    let imuT = lane.imuT
    let toCamera = cfg.mounting.transpose
    let force = -9.80665
    var gyro = kept.map { toCamera * $0.w }
    var accel = kept.map { toCamera * (force * $0.a) }
    // A known lever arm: the accelerometer moved to the camera centre for everything after.
    let leverKnown = simd_length(cfg.leverArm) > 0
    if leverKnown { accel = accelMovedToCamera(imuT: imuT, gyro: gyro, accel: accel, leverArm: cfg.leverArm) }
    guard t.count - firstRecorded >= 10 else { throw RecordingPassError.tooShort }

    if cfg.odometryEvery > 1 {
        let keep = (0..<t.count).filter { $0 % cfg.odometryEvery == 0 || $0 == firstRecorded }
        firstRecorded = keep.firstIndex(of: firstRecorded) ?? 0
        t = keep.map { t[$0] }; ids = keep.map { ids[$0] }; rays = keep.map { rays[$0] }
        if !ranges.isEmpty { ranges = keep.map { ranges[$0] } }
        perUnit = keep.map { perUnit[$0] }
        brightness = keep.map { brightness[$0] }
        if !sharpness.isEmpty { sharpness = keep.map { sharpness[$0] } }
        let number = Dictionary(uniqueKeysWithValues: keep.enumerated().map { ($1, $0) })
        places = places.compactMap { r in number[r.frame].map { var o = r; o.frame = $0; return o } }
    }

    // The delay, from the same tracks.
    var delay = cfg.assumedDelay
    var estimate: CameraDelayEstimate?
    if cfg.estimateDelay {
        estimate = estimateCameraDelay(t: t, ids: ids, rays: rays, imuT: imuT, gyro: gyro, start: cfg.assumedDelay,
                                       search: cfg.delaySearch)
        if let e = estimate, e.trusted { delay = e.delay }
    }
    // The camera-IMU rotation from the same tracks (MountingCalibration.swift), if asked for.
    // Applied, the IMU is turned into the camera's axes with it and the delay is the one found
    // with it, as if the pass had been given that mounting.
    var mountingEstimate: MountingEstimate?
    var mountingApplied = false
    var mountingLog: [String] = []
    if cfg.mountingCalibration != .off {
        mountingEstimate = estimateMounting(t: t, ids: ids, rays: rays, imuT: imuT, deviceGyro: kept.map { $0.w }, start: cfg.mounting,
                                            delay: delay, focal: focal, dim: brightness.map { $0 < cfg.odometry.rotationOnlyDimBelow },
                                            odometry: cfg.odometry, assumedDelay: cfg.assumedDelay, estimateDelay: cfg.estimateDelay,
                                            delaySearch: cfg.delaySearch, config: cfg.mountingCheck)
        if let m = mountingEstimate {
            mountingApplied = cfg.mountingCalibration == .apply && m.trusted
            if mountingApplied {
                let turn = m.mounting.transpose
                gyro = kept.map { turn * $0.w }
                accel = kept.map { turn * (force * $0.a) }
                if leverKnown { accel = accelMovedToCamera(imuT: imuT, gyro: gyro, accel: accel, leverArm: cfg.leverArm) }
                if cfg.estimateDelay { estimate = m.delayEstimate }
                delay = m.delay
            }
            mountingLog = m.logLines(applied: mountingApplied)
        } else {
            mountingLog = ["camera-IMU rotation not estimated: too few located pairs of frames"]
        }
    }
    delay += cfg.delayOffset

    // The odometry on the IMU clock, times counted from the first frame.
    let tic2 = Date()
    let t0 = t[0] + delay
    let imuRel = imuT.map { $0 - t0 }
    let tRel = t.map { $0 + delay - t0 }
    let shareScale = perUnit.map { Double(cfg.readoutAlongColumns ? $0.x : $0.y) }
    let needGyro = cfg.readout != 0 || cfg.estimateReadout || cfg.injectReadout != 0
    let rowGyro = needGyro ? GyroRotation(t: imuRel, rate: gyro) : nil
    /// The rays of frame k turned by what the gyro measured over each ray's row time, for a
    /// readout time `value`: all rays then refer to the frame's time.
    func turned(_ k: Int, _ source: [SIMD3<Float>], by value: Double) -> [SIMD3<Float>] {
        guard let g = rowGyro, value != 0 else { return source }
        let atFrame = g.at(tRel[k]).inverse
        return source.map { ray in
            let share = Double((cfg.readoutAlongColumns ? ray.x : ray.y) / ray.z) * shareScale[k]
            return SIMD3<Float>(simd_normalize((atFrame * g.at(tRel[k] + share * value)).act(V3(ray))))
        }
    }
    if cfg.injectReadout != 0 { for k in 0..<t.count { rays[k] = turned(k, rays[k], by: -cfg.injectReadout) } }
    /// The odometry on all frames, with the rays corrected for a readout time. It reports its
    /// progress from `progressFrom` to 0.92; nil: it does not report.
    func runOdometry(readout: Double, progressFrom: Double?, config: OdometryConfig? = nil) throws -> Odometry {
        let odometry = Odometry(config: config ?? cfg.odometry, focal: focal)
        // Turning on the spot is not trusted in dim frames: points stuck to the sensor's own
        // pattern stay put there while the phone moves, which looks like turning.
        odometry.dim = brightness.map { $0 < cfg.odometry.rotationOnlyDimBelow }
        if cfg.weighByLight {
            odometry.rayNoise = brightness.map { min(cfg.weighMost, Double(max(1, cfg.weighFullAt / max($0, 1))).squareRoot()) }
        }
        for i in 0..<imuT.count { odometry.addGyro(t: imuRel[i], rate: gyro[i]) }
        for k in 0..<t.count {
            odometry.add(t: tRel[k], ids: ids[k].map { Int($0) }, rays: turned(k, rays[k], by: readout).map { V3($0) })
            if let report = progress, let from = progressFrom, k % 200 == 0,
               !report(from + (0.92 - from) * Double(k) / Double(t.count)) { throw RecordingPassError.stopped }
        }
        return odometry
    }
    var readout = cfg.readout
    var scan: ReadoutScan?
    var readoutSeconds = 0.0, wholeFitSeconds = 0.0, loopSeconds = 0.0
    if cfg.estimateReadout {
        let scanStarted = Markers.now
        defer { readoutSeconds = Markers.now - scanStarted }
        // The runs for the candidates do not depend on one another: they run at the same time,
        // and the counts keep the candidates' order.
        let candidates = cfg.readoutCandidates
        let doneLock = NSLock()
        var done = 0
        let runs = concurrentResults(candidates.count) { i -> Result<(readout: Double, fitting: Int), Error> in
            Result { try Markers.interval("readout candidate") {
                let one = try runOdometry(readout: candidates[i], progressFrom: nil)
                let fitting = one.result().fitting.reduce(0, +)
                doneLock.lock(); done += 1; let finished = done; doneLock.unlock()
                if let report = progress, !report(0.9 + 0.01 * Double(finished) / Double(candidates.count)) { throw RecordingPassError.stopped }
                return (candidates[i], fitting)
            } }
        }
        let counts = try runs.map { try $0.get() }
        let found = readoutPeak(counts)
        scan = found
        if found.trusted && cfg.useMeasuredReadout { readout = found.readout }
    }
    let odometry = try Markers.interval("odometry") { try runOdometry(readout: readout, progressFrom: cfg.estimateReadout ? 0.91 : 0.9) }
    // For checks (step 4c): the second run needs the tracks, so it runs before they are given up.
    var stitchSecond: OdometryResult?
    if cfg.stitchSeed >= 0 && cfg.stitchEvery > 0 {
        var other = cfg.odometry
        other.seed = UInt64(cfg.stitchSeed)
        stitchSecond = try runOdometry(readout: readout, progressFrom: nil, config: other).result()
    }
    if !cfg.wholeFit { for k in 0..<t.count { ids[k] = []; rays[k] = [] } }
    // the whole fit sees the rays as the odometry saw them
    else if readout != 0 { for k in 0..<t.count { rays[k] = turned(k, rays[k], by: readout) } }
    var odometryResult = odometry.result()
    odometryResult.log.insert(contentsOf: mountingLog, at: 0)
    if let url = cfg.dumpOdometry {
        // For checks (the unified fit, step 4e): the odometry as it comes (its own unit), and the IMU in
        // the camera's axes (m/s^2, rad/s), all on one clock: the IMU clock, as the paths' time stamps.
        var fr = "# t_s qx qy qz qw px py pz located segment\n"
        for k in 0..<odometryResult.t.count {
            let q = odometryResult.R[k].vector, pk = odometryResult.p[k]
            fr += String(format: "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f %d %d\n", odometryResult.t[k] + t0, q.x, q.y, q.z, q.w,
                         pk.x, pk.y, pk.z, odometryResult.posed[k] ? 1 : 0, odometryResult.segment[k])
        }
        var im = "# t_s gx gy gz ax ay az\n"
        for i in 0..<imuRel.count {
            im += String(format: "%.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", imuRel[i] + t0, gyro[i].x, gyro[i].y, gyro[i].z, accel[i].x, accel[i].y, accel[i].z)
        }
        try? fr.write(to: url.appendingPathExtension("frames"), atomically: true, encoding: .utf8)
        try? im.write(to: url.appendingPathExtension("imu"), atomically: true, encoding: .utf8)
    }
    if stitchSecond != nil {
        // For checks (docs/OWN_VIO.md, "Settings that follow the conditions", step 4c): the odometry
        // once more with another seed on the same tracks, and the result assembled from pieces of
        // the two runs, alternating every `stitchEvery` s, each piece its own map segment, before
        // the one fit to the accelerometer, which ties the pieces like map breaks of no length.
        if let second = stitchSecond {
            let (joined, notes) = stitchedResult([odometryResult, second], every: cfg.stitchEvery, join: cfg.stitchJoin)
            odometryResult = joined
            odometryResult.log += notes
        }
        odometryResult.log.append(String(format: "stitched: seeds %d and %d alternating every %.0f s, %d map segments",
                                         Int(cfg.odometry.seed), cfg.stitchSeed, cfg.stitchEvery, (odometryResult.segment.max() ?? -1) + 1))
    }
    if firstFrameLost { odometryResult.log.append("the video's first frame cannot be read (recorder before 2 Dec 2026): pictures paired with the rows from the second on") }
    if cfg.dimBelow > 0 { odometryResult.log.append("dim: \(dimSwitches) switches, \(dimSkipped) frames left out") }
    if cfg.probation > 0 {
        let dimIdx = brightness.indices.filter { brightness[$0] < cfg.probationBelow }
        let starved = dimIdx.filter { $0 >= odometryResult.fitting.count || odometryResult.fitting[$0] < cfg.odometry.minPoseInliers }.count
        odometryResult.log.append(String(format: "probation: %d dim frames, %.1f %% of their tracks withheld; %d of them with fewer than %d fitting points",
                                         probationCount.dimFrames, 100 * Double(probationCount.withheld) / Double(max(probationCount.tracks, 1)),
                                         starved, cfg.odometry.minPoseInliers))
    }
    if cfg.tracker.stuckCountOnly {
        odometryResult.log.append(String(format: "stuck: in %d frames under %.0f, %d stuck points found among %d tracked (%.2f per frame), %d rejected by the outlier gate (%.2f per frame)",
                                         stuckCount.frames, cfg.tracker.stuckBelow, stuckCount.stuck, stuckCount.tracked,
                                         Double(stuckCount.stuck) / Double(max(stuckCount.frames, 1)), stuckCount.gate,
                                         Double(stuckCount.gate) / Double(max(stuckCount.frames, 1))))
        let f = Double(max(stuckCount.frames, 1))
        func per(_ v: [Int]) -> String { v.map { String(format: "%.2f", Double($0) / f) }.joined(separator: "/") }
        odometryResult.log.append(String(format: "stages per frame (border/KLT/forward-backward/gate): all points %@; stuck points younger than 0.5 s %@, older %@; newly stuck per frame young %.2f, old %.2f; new corners failing verification %.2f",
                                         per(lossAll), per(lossYoung), per(lossOld), Double(newYoung) / f, Double(newOld) / f, Double(verifyRejected) / f))
    }
    if cfg.odometry.lowAngleBelow > 0 { odometryResult.log.append("low angle used in \(odometry.lowAngleFrames) frames") }
    let pointIDs = odometry.mapIDs
    var placed = odometry.mapPoints(pointIDs)
    if cfg.rejoin {
        // A new map after a loss is put into the old one's frame where the pictures allow it
        // (LoopClosing.swift, `rejoinMaps`), before the fit to the accelerometer.
        let born = Dictionary(uniqueKeysWithValues: zip(pointIDs, placed.map { $0.born }))
        let joined = Markers.measure("loop closing", into: &loopSeconds) {
            rejoinMaps(odometryResult, born: born, records: places, focal: focal, loop: cfg.loop,
                       config: cfg.rejoinConfig, seed: cfg.odometry.seed)
        }
        odometryResult = joined.result
        odometryResult.log += joined.log
        let moved = Dictionary(uniqueKeysWithValues: zip(odometryResult.pointIDs, odometryResult.points))
        placed = zip(pointIDs, placed).map { (X: moved[$0.0] ?? $0.1.X, born: $0.1.born) }
    }
    var alignConfig = cfg.align
    if cfg.estimateLeverArm && !leverKnown { alignConfig.leverArm = true }
    var whole = metres(odometryResult, inertial: false, imuT: imuRel, gyro: gyro, accel: accel, align: alignConfig)
    if leverKnown {
        whole.odometry.log.append(String(format: "lever arm given: %.3f %.3f %.3f m (%.1f cm), accelerometer moved to the camera centre",
                                         cfg.leverArm.x, cfg.leverArm.y, cfg.leverArm.z, 100 * simd_length(cfg.leverArm)))
    } else if alignConfig.leverArm && whole.metresFrom == "alignment" {
        // The estimate moves the accelerometer for the whole fit (the alignment has already used it).
        let r = whole.leverArm
        if simd_length(r) > 0 && simd_length(r) <= cfg.leverArmLimit {
            accel = accelMovedToCamera(imuT: imuRel, gyro: gyro, accel: accel, leverArm: r)
            whole.odometry.log.append(String(format: "lever arm estimated: %.3f %.3f %.3f m (%.1f cm), accelerometer moved to the camera centre for the whole fit",
                                             r.x, r.y, r.z, 100 * simd_length(r)))
        } else {
            whole.odometry.log.append(String(format: "lever arm estimated: %.1f cm, not used (over %.0f cm)", 100 * simd_length(r), 100 * cfg.leverArmLimit))
        }
    }
    var points = metricPoints(placed, odometry: whole.odometry.p, metric: whole.p,
                              scale: filledScale(whole.scale, count: whole.t.count, fallback: 1))
    var loops: [LoopClosure] = []
    var plain: [V3]?
    var fitted: (ids: [Int32], X: [V3], readout: Double?, k1: Double?)?
    if cfg.wholeFit && whole.metresFrom == "alignment" {
        // Asked for, but the recording has nothing for it (made with the camera alone): said in the log.
        if cfg.wholeFitDepth, let why = context.depthMissingReason {
            whole.odometry.log.append("whole fit: the LiDAR's distance was left out: " + why)
        }
        // nil for a recording without ARKit's path (the app's `readArkitPath`): the fit then starts from our own path.
        let arkit = cfg.wholeFitArkit ? context.arkitPath : nil
        if cfg.wholeFitArkit && !context.hasArkitPath {
            whole.odometry.log.append("whole fit: started from \(OurVIOName.own)'s own path: recorded without ARKit, so there is no ARKit path to start from")
        }
        let frameInfo = sharpness.count == t.count && brightness.count == t.count
            ? zip(brightness, sharpness).map { WholeFitFrameInfo(brightness: $0, sharpness: $1) } : nil
        // Progress over the fit's rounds, from 0.92 to 1, the second fit (2 rounds) counted in
        // if it may come; a line per round for the page; Stop ends the fit at the next round.
        // None of it changes the fit (byte-identical results, 5 Dec 2026).
        let loopFitMayCome = cfg.loopClosing && cfg.wholeFitLoops && arkit == nil
        let fitRounds = cfg.wholeFitConfig.rounds + (loopFitMayCome ? 2 : 0)
        var roundsBefore = 0, fitStopped = false
        func reporting(_ config: WholeFitConfig, _ what: String) -> WholeFitConfig {
            var c = config
            c.onRound = { k, n in
                stage?(String(format: "%@, round %d of %d", what, k + 1, n))
                guard let report = progress else { return true }
                if !report(0.92 + 0.08 * Double(roundsBefore + k) / Double(max(fitRounds, 1))) { fitStopped = true }
                return !fitStopped
            }
            return c
        }
        defer { stage?(nil) }
        fitted = Markers.measure("whole fit", into: &wholeFitSeconds) {
            refineWithWholeFit(&whole, ids: ids, rays: rays, focal: focal, imuT: imuRel, gyro: gyro, accel: accel,
                               every: cfg.wholeFitEvery, arkit: arkit, clockOffset: t0,
                               ranges: ranges.count == t.count ? ranges : nil, frameInfo: frameInfo,
                               rowScale: shareScale, rowsAlongX: cfg.readoutAlongColumns,
                               config: reporting(cfg.wholeFitConfig, "fitting the whole recording"))
        }
        if fitStopped { throw RecordingPassError.stopped }
        roundsBefore = cfg.wholeFitConfig.rounds
        if let f = fitted { points = f.X }
        if let f = fitted, cfg.loopClosing, cfg.wholeFitLoops, arkit == nil {
            // Places seen again are looked for on the fitted path, with the fit's own points
            // (already in metres, so no size per frame), and go into a second, shorter fit as
            // ties between the two frames. Looked for on the path from before the fit, a
            // wrong size there makes the tie wrong: in dim light that cost 3 to 6 cm.
            let point = Dictionary(zip(f.ids.map { Int($0) }, f.X), uniquingKeysWith: { a, _ in a })
            let found = Markers.measure("loop closing", into: &loopSeconds) {
                closeLoops(records: places, t: whole.t, R: whole.R, p: whole.p, valid: whole.valid,
                           fromVision: whole.fromVision, point: point, odometry: whole.p,
                           scale: [Double](repeating: 1, count: whole.t.count), focal: focal, config: cfg.loop,
                           seed: cfg.odometry.seed)
            }
            whole.odometry.log += found.log.filter { !$0.contains("left after the correction") }
            if !found.loops.isEmpty {
                let before = whole.p
                var again = cfg.wholeFitConfig
                again.rounds = 2; again.loosen = []
                again = reporting(again, "fitting again with the places seen twice")
                let second = Markers.measure("whole fit", into: &wholeFitSeconds) {
                    refineWithWholeFit(&whole, ids: ids, rays: rays, focal: focal, imuT: imuRel, gyro: gyro, accel: accel,
                                       every: cfg.wholeFitEvery, loops: found.loops,
                                       ranges: ranges.count == t.count ? ranges : nil, frameInfo: frameInfo,
                                       rowScale: shareScale, rowsAlongX: cfg.readoutAlongColumns, config: again)
                }
                if fitStopped { throw RecordingPassError.stopped }
                if let g = second {
                    fitted = g; points = g.X
                    loops = found.loops.map { var l = $0; l.a -= firstRecorded; l.b -= firstRecorded; return l }
                    let left = found.loops.map { abs(simd_length(whole.p[$0.b] - whole.p[$0.a]) - simd_length(before[$0.b] + $0.drift - before[$0.a])) }
                    whole.odometry.log.append(String(format: "whole fit: drift between the visits median %.3f m; after the second fit the two visits are off from what the pictures found by median %.3f m, largest %.3f m",
                                                     median(found.loops.map { simd_length($0.drift) }), median(left), left.max()!))
                }
            }
        }
    }
    if cfg.loopClosing && fitted == nil && whole.metresFrom == "alignment" {
        let point = Dictionary(uniqueKeysWithValues: zip(pointIDs, placed.map { $0.X }))
        let closed = Markers.measure("loop closing", into: &loopSeconds) {
            closeLoops(records: places, t: whole.t, R: whole.R, p: whole.p, valid: whole.valid,
                       fromVision: whole.fromVision, point: point, odometry: whole.odometry.p,
                       scale: filledScale(whole.scale, count: whole.t.count, fallback: 1), focal: focal, config: cfg.loop,
                       seed: cfg.odometry.seed)
        }
        whole.odometry.log += closed.log
        if !closed.loops.isEmpty {
            plain = Array(whole.p[max(0, min(firstRecorded, whole.p.count))...])
            for k in 0..<whole.p.count { whole.p[k] += closed.shift[k] }
            for i in 0..<points.count { points[i] += closed.shift[min(max(placed[i].born, 0), closed.shift.count - 1)] }
            loops = closed.loops.map { var l = $0; l.a -= firstRecorded; l.b -= firstRecorded; return l }
        }
    }
    let colors = (fitted.map { $0.ids.map { Int($0) } } ?? pointIDs).map { colour[$0] ?? SIMD3<UInt8>(255, 255, 255) }
    // The result starts with the recording; what came before went into the map and the scale.
    let res = whole.frames(from: firstRecorded)
    _ = progress?(1)
    var out = RecordingPassResult(result: res, points: points, colors: colors, clockOffset: t0, pathLength: pathLength(res),
                               delay: delay, delayEstimate: estimate, framesUsed: res.t.count, trackSeconds: trackSeconds,
                               odometrySeconds: Date().timeIntervalSince(tic2), rows: rows,
                               preroll: firstRecorded > 0 ? t[firstRecorded] - t[0] : 0, loops: loops, plain: plain,
                               darkShare: Double(dark) / Double(max(recorded, 1)), readout: readout, readoutScan: scan,
                               fitReadout: fitted?.readout, fitK1: fitted?.k1)
    out.tracking = lane.times; out.trackerSeconds = lane.trackerSeconds; out.framesTracked = lane.t.count
    out.readoutSeconds = readoutSeconds; out.wholeFitSeconds = wholeFitSeconds; out.loopSeconds = loopSeconds
    out.mounting = mountingEstimate; out.mountingApplied = mountingApplied
    return out
}


/// Pieces of several odometry results on the same frames, alternating every `every` s (for
/// checks, step 4 of "Settings that follow the conditions"). Without `join` each piece's map
/// segments get their own numbers, so a piece starts a new segment (step 4c). With `join` (step
/// 4d-1) the incoming piece is brought into the outgoing piece's unit at the cut: its positions
/// times the ratio of the two units, from the poses both runs have within 1 s of the cut (median
/// over pairs at least 0.5 s apart of the outgoing displacement's length against the incoming
/// one's), shifted onto those poses, and it keeps the outgoing segment's number, so the fit sees
/// one map. The cut slides within +-2 s to where the overlap covers the longest path, and never
/// across a map break of either run. Only what the fit reads is assembled.
public func stitchedResult(_ runs: [OdometryResult], every: Double, join: Bool = false) -> (OdometryResult, [String]) {
    var out = runs[0]
    var notes: [String] = []
    let n = out.t.count
    guard n > 0, runs.count > 1, runs.allSatisfy({ $0.t.count == n }) else { return (out, notes) }
    let t = out.t
    func index(_ tq: Double) -> Int { t.firstIndex { $0 >= tq } ?? n }
    var nominal: [Int] = []
    var c = t[0] + every
    while c < t[n - 1] { nominal.append(index(c)); c += every }
    var labels = 0
    /// Writes frames from..<to of run `r`, positions as ratio * p + shift; the raw segment `keep`
    /// (if any) gets the label `inherit`, the others new labels.
    func write(_ r: OdometryResult, _ from: Int, _ to: Int, ratio: Double, shift: V3, keep: Int?, inherit: Int?) {
        var map: [Int: Int] = [:]
        if let kseg = keep, let lab = inherit { map[kseg] = lab }
        for k in from..<to {
            out.R[k] = r.R[k]; out.p[k] = ratio * r.p[k] + shift; out.posed[k] = r.posed[k]
            if k < r.fitting.count, k < out.fitting.count { out.fitting[k] = r.fitting[k] }
            if r.segment[k] >= 0 {
                if map[r.segment[k]] == nil { map[r.segment[k]] = labels; labels += 1 }
                out.segment[k] = map[r.segment[k]]!
            } else {
                out.segment[k] = -1
            }
        }
    }
    func extended(_ i: Int) -> Int { i < nominal.count ? index(t[nominal[i]] + 2.0) : n }
    write(runs[0], 0, extended(0), ratio: 1, shift: V3(0, 0, 0), keep: nil, inherit: nil)
    for (i, c0) in nominal.enumerated() {
        let r = runs[(i + 1) % runs.count]
        var cut = c0, ratio = 1.0, shift = V3(0, 0, 0), keep: Int? = nil, inherit: Int? = nil
        if join {
            var best: (length: Double, cut: Int, w: [Int])? = nil
            for cand in stride(from: index(t[c0] - 2.0), to: min(index(t[c0] + 2.0), n), by: 4) {
                let w = (index(t[cand] - 1.0)..<index(t[cand] + 1.0)).filter { out.posed[$0] && r.posed[$0] }
                guard w.count >= 8, Set(w.map { out.segment[$0] }).count == 1, Set(w.map { r.segment[$0] }).count == 1 else { continue }
                var length = 0.0
                for (a, b) in zip(w, w.dropFirst()) { length += simd_length(out.p[b] - out.p[a]) }
                if best == nil || length > best!.length { best = (length, cand, w) }
            }
            if let b = best {
                var ratios: [Double] = []
                for (x, ka) in b.w.enumerated() {
                    for kb in b.w[(x + 1)...] where t[kb] - t[ka] >= 0.5 {
                        let din = simd_length(r.p[kb] - r.p[ka])
                        if din > 1e-9 { ratios.append(simd_length(out.p[kb] - out.p[ka]) / din) }
                    }
                }
                if ratios.count >= 5 {
                    ratios.sort()
                    ratio = ratios[ratios.count / 2]
                    let spread = (ratios[3 * ratios.count / 4] - ratios[ratios.count / 4]) / max(ratio, 1e-12)
                    var sh = V3(0, 0, 0)
                    for k in b.w { sh += out.p[k] - ratio * r.p[k] }
                    shift = sh / Double(b.w.count)
                    cut = b.cut
                    keep = r.segment[b.w[0]]; inherit = out.segment[b.w[0]]
                    notes.append(String(format: "join at %.2f s (moved %+.2f s): ratio %.4f, scatter %.1f %% over %d pairs, %d shared poses",
                                        t[cut], t[cut] - t[c0], ratio, 100 * spread, ratios.count, b.w.count))
                } else {
                    notes.append(String(format: "join at %.2f s: the camera hardly moved in the overlap, new segment", t[c0]))
                }
            } else {
                notes.append(String(format: "join at %.2f s: no overlap without a map break, new segment", t[c0]))
            }
        }
        write(r, cut, extended(i + 1), ratio: ratio, shift: shift, keep: keep, inherit: inherit)
    }
    // Segments numbered in the order they start, without gaps (overwritten pieces leave some).
    var order: [Int: Int] = [:]
    for k in 0..<n where out.segment[k] >= 0 {
        if order[out.segment[k]] == nil { order[out.segment[k]] = order.count }
        out.segment[k] = order[out.segment[k]]!
    }
    return (out, notes)
}
