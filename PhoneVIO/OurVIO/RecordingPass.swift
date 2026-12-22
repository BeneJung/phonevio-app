//
//  RecordingPass.swift
//  Our VIO
//
//  The careful pass over a finished recording, apart from the live preview: tracks every frame
//  the odometry is meant for (`TrackingLane`), estimates the delay between camera and IMU from
//  the recording itself, then runs the odometry, the fit to the accelerometer (scale, gravity,
//  lever arm), one fit over the whole recording and loop closing (`finishRecordingPass`).
//
//  The app reads the files (Guidance/RecordingReader.swift: the video, odometry.csv, imu.csv),
//  so the same pass runs on the phone and on the Mac (scripts/final_check).
//

import Foundation
import CoreVideo
import simd
import os

// MARK: - Time markers

/// Time markers for Instruments (os_signpost). Subsystem io.github.benejung.phonevio; category
/// "pass" for the computation after a recording, "live" for what runs while recording.
public enum Markers {
    public static let subsystem = "io.github.benejung.phonevio"
    public static let pass = OSSignposter(subsystem: subsystem, category: "pass")
    public static let live = OSSignposter(subsystem: subsystem, category: "live")

    /// Runs `body` as an interval `name` of `log`.
    public static func interval<T>(_ name: StaticString, in log: OSSignposter = pass, _ body: () throws -> T) rethrows -> T {
        let state = log.beginInterval(name, id: log.makeSignpostID())
        defer { log.endInterval(name, state) }
        return try body()
    }
}


/// The method's name in logs and results.
public enum OurVIOName {
    public static let own = "Our VIO"
}

public struct RecordingPassConfig {
    // The live tracker's own settings (240 rows): with them the pass cannot fall behind live by
    // its tracking (docs/OWN_VIO.md, "Full pass against live: where it loses").
    public var tracker: LiveTrackerConfig = {
        var c = LiveTrackerConfig()
        c.adaptiveQuality = true; c.tileColumns = 4; c.tileRows = 3; c.tileMinimum = 5
        c.fineRows = 480   // since 22 Dec 2026 (docs/COARSE_TO_FINE.md)
        return c
    }()
    // The pass trusts the gyro four times more than the live odometry does (biasSigma 0.0025
    // against 0.01 rad/s): measured on eight recordings, five draws, nearer to ARKit on the long
    // and bright ones (loop 11.4 -> 7.0 cm, ae44866562 28.6 -> 14.7, SE 8.1 -> 4.8), farther on
    // the dark 5027634d8d at half rate (59.3 -> 77.8). docs/OWN_VIO.md, "Sweep of the gyro prior".
    // The pass's own settings since 22 Dec 2026 ("everything + join", docs/LOCAL_MAP.md): depth
    // for new points from the mesh in every frame; the front end's adaptive threshold and tile
    // quota (`tracker`); re-finding, relocalisation and joining maps (`localMap`). The live
    // chain keeps its own defaults.
    public var odometry: OdometryConfig = { var c = OdometryConfig(); c.biasSigma = 0.0025; c.meshSeed = 1; return c }()
    /// Camera axes in the device axes, as columns: an iPhone's back camera.
    public var mounting = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))
    public var frameRate = 30.0           // frames per second used; a faster video is thinned
    // s, used for tracking and whenever the estimate is not trusted (measured on iPhones: -3 to +4 ms).
    public var assumedDelay = 0.0
    public var estimateDelay = true
    public var delaySearch = 0.06         // s around the assumed delay
    public var referenceRows = 480.0      // image height the odometry's pixel thresholds refer to
    public var waitForVideo = 0.0         // s to wait for a video that is still being closed
    // What was kept from before the recording (the app's PrerollRecorder, preroll/ in the
    // recording's folder) goes in first: the map and the scale start there, the result with the
    // recording (`finishRecordingPass`).
    public var usePreroll = true
    // Loop closing (LoopClosing.swift): places seen twice are recognised and the drift between
    // the visits is taken out of the path. With the whole fit, EuRoC MH_01 26.6 to 8.5 cm, V1_01
    // 17.0 to 3.9 cm from ground truth (OWN_VIO "Our own method against real ground truth").
    public var loopClosing = true
    public var loop = LoopConfig()
    // Binary features at keyframes (KeyframeFeatures.swift; docs/LOCAL_MAP.md). Off: nothing reads them yet.
    public var features = KeyframeFeatureConfig()
    // Tracking against the local map in the pass's odometry (LocalMapSearch.swift; docs/LOCAL_MAP.md, P2).
    // Off: the lane keeps no pictures. On, it keeps every frame's finer picture (bytes) for the odometry.
    public var localMap: LocalMapConfig = {
        var c = LocalMapConfig()
        c.on = true; c.relocate = true; c.join = true; c.recoverMinInliers = 8
        c.vocabulary = PlaceVocabulary.bundled
        return c
    }()
    /// The lever arm (docs/OWN_VIO.md, "The lever arm"): the accelerometer does not sit at the
    /// camera centre, so when the phone turns it feels accelerations the camera does not. Left
    /// out, the scale comes out wrong (TUM-VI room1 4.4 % short). `leverArm`: where the
    /// accelerometer sits from the camera centre, m, in camera axes, if known (datasets: from
    /// their calibration); zero: not given, and the alignment estimates it (`estimateLeverArm`).
    /// An estimate longer than `leverArmLimit` is not used.
    public var leverArm = V3(0, 0, 0)
    public var estimateLeverArm = true
    public var leverArmLimit = 0.25       // m
    /// One fit over the whole recording after the odometry (WholeFit.swift; docs/OWN_VIO.md, "One
    /// fit over the whole recording"): the path and the map are replaced by the fitted ones.
    /// With loop closing, a place seen again goes into a second fit (`WholeFitConfig.loopWeight`).
    public var wholeFit = true
    public var wholeFitEvery = 3          // the fit uses every n-th frame of the pass
    public var wholeFitConfig = WholeFitConfig()
    public var darkBelow: Float = 12      // mean brightness (0-255) under which a frame counts as too dark to see by
    // Lens distortion, radial, about the principal point: a point at (x, y) in focal lengths
    // without distortion is seen at (x, y) (1 + k1 r^2 + k2 r^4). ARKit gives none for the back
    // camera; for datasets. 0, 0: the rays are taken as they are.
    public var distortionK1: Float = 0
    public var distortionK2: Float = 0
    // Equidistant fisheye (Kannala-Brandt), for TUM-VI's cameras: a ray at angle theta from the
    // axis is seen at radius theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8) in
    // focal lengths. Empty: no fisheye. Points farther than `fisheyeMaxDeg` from the axis are not
    // handed to the odometry: it measures misfit on the image plane, which fails near 90 deg.
    public var fisheye: [Float] = []
    public var fisheyeMaxDeg: Float = 60

    /// The fit to the accelerometer's settings (`OdometryConfig.align`).
    public var align: InertialAlignConfig {
        get { odometry.align }
        set { odometry.align = newValue }
    }

    /// The angle from the axis of a ray the fisheye shows at radius `rd` (focal lengths), by
    /// Newton's method on the Kannala-Brandt model.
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
    public var trackSeconds: Double
    public var odometrySeconds: Double
    public var rows: Int
    public var loops: [LoopClosure] = []  // places recognised, if loop closing was on
    // The positions before loop closing moved them (same frames as the result), if it moved
    // any: the plain odometry of the same run, to compare the two on one recording.
    public var plain: [V3]?
    public var preroll = 0.0              // s from before the recording that went in
    // Share of the recording's frames too dark to see by: there the tracked points sit on the
    // sensor's own pattern and the path comes out too short (docs/OWN_VIO.md, "Fixing the three").
    public var darkShare = 0.0
    public var features: KeyframeFeatureMap?   // with `RecordingPassConfig.features` on (lane frame numbers)
}

/// A piece of what was kept from before the recording (the app's PrerollRecorder), or the recording itself.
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

public enum RecordingPassError: Error, CustomStringConvertible {
    case missing(String)
    case video(String)
    case tooShort
    case stopped

    public var description: String {
        switch self {
        case .missing(let name): return "\(name) is missing or empty"
        case .video(let why): return "the video cannot be read: \(why)"
        case .tooShort: return "the recording is too short"
        case .stopped: return "stopped"
        }
    }
}

/// The rest of a pass after the tracking: the delay, the odometry, the fit to the accelerometer,
/// the whole fit and loop closing. Progress from 0.9: the odometry to 0.92, the whole fit (and
/// its second fit with the loops) to 1, as the time goes. `stage` gets a line on the whole fit's
/// rounds while they run and nil when they are over.
public func finishRecordingPass(lane: TrackingLane, config cfg: RecordingPassConfig,
                                progress: ((Double) -> Bool)? = nil, stage: ((String?) -> Void)? = nil) throws -> RecordingPassResult {
    let t = lane.t, ids = lane.ids, rays = lane.rays, places = lane.places, firstRecorded = lane.firstRecorded
    let colour = lane.colour, focal = lane.focal, rows = lane.rows
    // IMU in the camera frame: rotation rate, and specific force in m/s^2 (the app stores
    // Core Motion's value, which is minus the specific force in g).
    let imuT = lane.imuT
    let toCamera = cfg.mounting.transpose
    let force = -9.80665
    let gyro = lane.kept.map { toCamera * $0.w }
    var accel = lane.kept.map { toCamera * (force * $0.a) }
    // A known lever arm: the accelerometer moved to the camera centre for everything after.
    let leverKnown = simd_length(cfg.leverArm) > 0
    if leverKnown { accel = accelMovedToCamera(imuT: imuT, gyro: gyro, accel: accel, leverArm: cfg.leverArm) }
    guard t.count - firstRecorded >= 10 else { throw RecordingPassError.tooShort }

    // The delay, from the same tracks.
    var delay = cfg.assumedDelay
    var estimate: CameraDelayEstimate?
    if cfg.estimateDelay {
        estimate = estimateCameraDelay(t: t, ids: ids, rays: rays, imuT: imuT, gyro: gyro, start: cfg.assumedDelay,
                                       search: cfg.delaySearch)
        if let e = estimate, e.trusted { delay = e.delay }
    }

    // The odometry on the IMU clock, times counted from the first frame.
    let tic2 = Date()
    let t0 = t[0] + delay
    let imuRel = imuT.map { $0 - t0 }
    let tRel = t.map { $0 + delay - t0 }
    let odometry = Odometry(config: cfg.odometry, focal: focal)
    let reread = lane.rereads && lane.pictureReader != nil && lane.pictureRefs.count == t.count && !t.isEmpty
    let mapSearch = lane.finePictures.count == t.count || reread ? LocalMapSearch(config: cfg.localMap) : nil
    let again = reread ? lane.pictureReader!(lane.pictureRefs, cfg.localMap.detailRows) : nil
    if let m = mapSearch { m.keepHits = true; m.attach(odometry) }
    try Markers.interval("odometry") {
        for i in 0..<imuT.count { odometry.addGyro(t: imuRel[i], rate: gyro[i]) }
        for k in 0..<t.count {
            if let m = mapSearch {
                if let again = again {
                    if let picture = again.next() ?? nil { picture.hand(to: m, at: tRel[k], lens: cfg.lens) }
                } else { lane.finePictures[k].hand(to: m, at: tRel[k], lens: cfg.lens) }
            }
            odometry.add(t: tRel[k], ids: ids[k].map { Int($0) }, rays: rays[k].map { V3($0) })
            if let report = progress, k % 200 == 0, !report(0.9 + 0.02 * Double(k) / Double(t.count)) { throw RecordingPassError.stopped }
        }
    }
    var odometryResult = odometry.result()
    if lane.firstFrameLost { odometryResult.log.append("the video's first frame cannot be read (recorder before 2 Dec 2026): pictures paired with the rows from the second on") }
    if cfg.tracker.fineRows > 0 {
        let k = lane.tracker
        odometryResult.log.append(String(format: "coarse to fine: %d places from the finer picture (%.3f working px from the working one's motion on average), %d kept the working one's",
                                         k.refined, k.refinedBy / Double(max(k.refined, 1)), k.unrefined))
    }
    if cfg.odometry.lowAngleBelow > 0 { odometryResult.log.append("low angle used in \(odometry.lowAngleFrames) frames") }
    if cfg.odometry.cullBelow > 0 { odometryResult.log.append("culling: \(odometry.culled) points dropped") }
    if odometry.heldFrames > 0 { odometryResult.log.append("position held in \(odometry.heldFrames) frames") }
    if cfg.odometry.meshPrune > 0 { odometryResult.log.append("mesh prune: \(odometry.meshPruned) points dropped") }
    if cfg.odometry.meshSeed > 0 {
        odometryResult.log.append("mesh depth: \(odometry.meshSeeded) provisional points, \(odometry.meshConfirmed) triangulated later, \(odometry.meshDropped) dropped")
    }
    let pointIDs = odometry.mapIDs
    // The points found again go into the whole fit as sightings like the tracks'.
    let (fitIds, fitRays) = mapSearch.map { withFound(ids, rays, tRel, $0, odometry) } ?? (ids, rays)
    if let m = mapSearch { odometryResult.log += m.summary() }
    let placed = odometry.mapPoints(pointIDs)
    let featureMap = lane.features.map { keyframeFeatureMap($0, odometry: odometryResult) }

    // Scale, gravity and the lever arm from the accelerometer.
    var alignConfig = cfg.align
    if cfg.estimateLeverArm && !leverKnown { alignConfig.leverArm = true }
    var whole = metres(odometryResult, imuT: imuRel, gyro: gyro, accel: accel, align: alignConfig)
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
    whole.odometry.log += featureMap?.log ?? []
    var points = metricPoints(placed, odometry: whole.odometry.p, metric: whole.p,
                              scale: filledScale(whole.scale, count: whole.t.count, fallback: 1))
    var loops: [LoopClosure] = []
    var plain: [V3]?
    var fitted: (ids: [Int32], X: [V3])?
    if cfg.wholeFit && whole.metresFrom == "alignment" {
        // Progress over the fit's rounds, from 0.92 to 1, the second fit (2 rounds) counted in
        // if it may come; a line per round for the page; Stop ends the fit at the next round.
        let fitRounds = cfg.wholeFitConfig.rounds + (cfg.loopClosing ? 2 : 0)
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
        fitted = Markers.interval("whole fit") {
            refineWithWholeFit(&whole, ids: fitIds, rays: fitRays, focal: focal, imuT: imuRel, gyro: gyro, accel: accel,
                               every: cfg.wholeFitEvery, config: reporting(cfg.wholeFitConfig, "fitting the whole recording"))
        }
        if fitStopped { throw RecordingPassError.stopped }
        roundsBefore = cfg.wholeFitConfig.rounds
        if let f = fitted { points = f.X }
        if let f = fitted, cfg.loopClosing {
            // Places seen again are looked for on the fitted path, with the fit's own points
            // (already in metres, so no size per frame), and go into a second, shorter fit.
            // Looked for on the path from before the fit, a wrong size there makes the loop
            // wrong: in dim light that cost 3 to 6 cm.
            let point = Dictionary(zip(f.ids.map { Int($0) }, f.X), uniquingKeysWith: { a, _ in a })
            let found = Markers.interval("loop closing") {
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
                let second = Markers.interval("whole fit") {
                    refineWithWholeFit(&whole, ids: fitIds, rays: fitRays, focal: focal, imuT: imuRel, gyro: gyro, accel: accel,
                                       every: cfg.wholeFitEvery, loops: found.loops, config: again)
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
    // Without the whole fit (or where it failed): loop closing shifts the path afterwards.
    if cfg.loopClosing && fitted == nil && whole.metresFrom == "alignment" {
        let point = Dictionary(uniqueKeysWithValues: zip(pointIDs, placed.map { $0.X }))
        let closed = Markers.interval("loop closing") {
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
    return RecordingPassResult(result: res, points: points, colors: colors, clockOffset: t0, pathLength: pathLength(res),
                               delay: delay, delayEstimate: estimate, trackSeconds: lane.trackSeconds,
                               odometrySeconds: Date().timeIntervalSince(tic2), rows: rows, loops: loops, plain: plain,
                               preroll: firstRecorded > 0 ? t[firstRecorded] - t[0] : 0,
                               darkShare: Double(lane.dark) / Double(max(lane.recorded, 1)), features: featureMap)
}
