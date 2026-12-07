//
//  LiveOdometry.swift
//  Our VIO
//
//  The odometry while recording: takes the points of the live tracker frame by frame and
//  the IMU as it arrives, and gives back the path and the map as they grow.
//
//  The odometry itself (Odometry.swift) works without a scale. Metres come from the
//  accelerometer: about once a second the last half minute of the path is fitted to it
//  (InertialAlign.swift), on a queue of its own so that no frame waits for it. What is
//  shown is always the path and map so far at the scale known by then. When the recording
//  stops, the whole path is fitted once more; that is the result that is kept.
//
//  In the app it starts before the recording, when the recording screen opens, so that the
//  map is there when the recording starts (`markRecordingStart`). What came before the
//  recording counts for the map and the scale only: the result starts with the recording.
//
//  No dependencies besides Foundation and simd, so the same file is compiled into the
//  command line check in scripts/live_check and run on recorded data.
//

import Foundation
import simd

public struct LiveOdometryConfig {
    public var odometry = OdometryConfig()
    // Camera axes in the device axes of CoreMotion, as columns: the back camera image of
    // an iPhone has x along -y of the device, y along -x and z along -z (LiveTracker.swift).
    public var mounting = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))
    public var cameraDelay = 0.0          // s, frame timestamp to IMU clock (15 ms until 2 Dec 2026: the recordings' lost first frame)
    public var referenceRows = 480.0      // image height the odometry's pixel thresholds refer to
    public var alignWindow = 30.0         // s of path the live scale is fitted to
    public var alignEvery = 1.0           // s between two fits
    public var alignAfter = 4.0           // s of located path before the first fit
    public var minStencils = 40           // equations of the current map a fit must rest on
    // Scale taken over only when the motion fixes it (survey candidate 6, 4 Dec 2026; Campos
    // et al. 2020, Cerezo et al. 2025): fits start after `certainAfter` s instead of
    // `alignAfter`, and one is taken when its scale is known to this fraction (relative
    // standard deviation of the linear fit). 0: off, `alignAfter` alone decides, as until 4 Dec.
    public var scaleCertainty = 0.0
    public var certainAfter = 1.5         // s of located path before the first fit, with `scaleCertainty`
    public var certainMinStencils = 10    // replaces `minStencils` with `scaleCertainty`: the test decides
    public var snapshotEvery = 0.2        // s between two pictures of the map
    public var maxWaiting = 45            // frames held back for the IMU before they go ahead without it
    // The camera delay measured while recording (CameraDelay.swift): tried after this many
    // seconds of frames, and again as often until an estimate can be trusted.
    public var estimateDelay = true
    public var delayAfter = 10.0
    public var delaySearch = 0.06
    public var delayMinimum = 0.003       // s; a smaller correction is within the estimate's own spread and is not applied
    // Across a stretch without a map the shown position is carried by the accelerometer,
    // for at most this long; after that it is held.
    public var bridge = true
    public var bridgeLongest = 3.0
    public var bridgeVelocitySpan = 0.3   // s of path before the loss the starting velocity is taken from
    // Before the recording, frames flow out at the back as in PrerollRecorder: those more
    // than `keepLongest` s back and those before `keepMargin` s ahead of the frame the
    // odometry still builds on, but never one of the current map. Given up in batches of
    // `dropBatch` frames, as each costs a pass over what is kept.
    public var dropBeforeRecording = true
    public var keepLongest = 60.0
    public var keepMargin = 2.0
    public var dropBatch = 150

    /// The fit to the accelerometer's settings (`OdometryConfig.align`).
    public var align: InertialAlignConfig {
        get { odometry.align }
        set { odometry.align = newValue }
    }

    public init() {}
}

/// The path and the map at one moment, for drawing. In metres once `metric` is true,
/// in the odometry's own unit before.
public struct LiveMapSnapshot {
    public var time = 0.0                       // s since the first frame
    public var frames = 0
    public var points: [SIMD3<Float>] = []
    public var colors: [SIMD3<UInt8>] = []      // one per point (red, green, blue), or none: drawn white
    public var path: [SIMD3<Float>] = []        // where the camera was, oldest first
    public var position = SIMD3<Float>(0, 0, 0)
    public var forward = SIMD3<Float>(0, 0, 1)  // viewing direction of the camera
    public var up = SIMD3<Float>(0, -1, 0)      // against gravity
    public var located = false                  // the current frame was located against the map
    public var hasMap = false
    public var metric = false
    public var pathLength = 0.0                 // metres if metric
    public var maps = 0                         // how often a map was started
    // Points that fit the position of the newest frame, and the fewest of any frame since the
    // previous snapshot: what the odometry actually needs (it loses the map under
    // `OdometryConfig.minPoseInliers`, 12). For hints that warn before a loss; the tracker's
    // "mappable" count can be high while this runs out (docs/OWN_VIO.md, "Do the hints warn before
    // a loss?").
    public var fitting = 0
    public var fittingLeast = 0

    public init() {}
}

/// One fit of the live scale, for the record.
public struct LiveFit {
    public var time: Double       // s since the first frame, when the fit was asked for
    public var frame: Int
    public var scale: Double      // metres per unit at the end of the window (nan: fit refused)
    public var gravityNorm: Double
    public var stencils: Int
    public var seconds: Double    // time the fit took
    public var scaleSigma = Double.nan   // relative uncertainty of the current map's scale (InertialAlignment.scaleSigma)
}

public final class LiveOdometry {
    public let cfg: LiveOdometryConfig
    private var odometry: Odometry?

    // IMU, filled from the motion thread.
    private let lock = NSLock()
    private var gyroWaiting: [(t: Double, w: V3)] = []
    private var accelWaiting: [(t: Double, a: V3)] = []
    private var incoming: [(t: Double, w: V3, a: V3)] = []

    // Everything below belongs to the thread that adds frames.
    public private(set) var imuT: [Double] = []
    public private(set) var gyro: [V3] = []     // camera frame, rad/s
    public private(set) var accel: [V3] = []    // camera frame, specific force in m/s^2
    private var waiting: [(t: Double, ids: [Int], rays: [V3], shift: Double)] = []
    private var shiftAt: [Double] = []   // the correction of the camera delay each frame's time was given with
    private var t0 = 0.0                 // time of the first frame on the IMU clock
    private var accelUsed = 0
    private var forceSum = V3(0, 0, 0)   // accelerometer in the odometry's world frame, summed
    private var frameScale: [Double] = [] // metres per unit at each frame, from the fits (nan: none)
    public private(set) var liveScale: [Double] = [] // the scale in use when each frame came in (nan: none yet)
    private var scaleNow = Double.nan
    private var upNow: V3?
    private var lastFit = -Double.infinity
    private var lastSnapshot = -Double.infinity
    private var snapshotFrom = 0   // first frame not yet covered by a snapshot's `fittingLeast`
    public private(set) var fits: [LiveFit] = []
    public private(set) var stepSeconds: [Double] = []  // time each frame took in the odometry
    public private(set) var snapshotSeconds: [Double] = []

    // Camera delay: the frames kept for the estimate, and what came of it.
    private var shift = 0.0              // s added to the frame times on top of cfg.cameraDelay
    private var delayT: [Double] = []
    private var delayIds: [[Int32]] = []
    private var delayRays: [[SIMD3<Float>]] = []
    private var delaying = false         // (lock)
    private var delayDone: CameraDelayEstimate??   // (lock) outer nil: nothing waiting
    public private(set) var delayTries: [(time: Double, estimate: CameraDelayEstimate?)] = []
    /// The camera delay as measured `at` seconds into the recording. It is in use from then
    /// on if it differs from the starting value by `delayMinimum` or more (`delayApplied`).
    public private(set) var delayFound: (delay: Double, at: Double)?
    public private(set) var delayApplied = false

    // Carrying the position across a stretch without a map.
    private var gravityNow: V3?
    private var biasNow = V3(0, 0, 0)
    private var carried: (v: V3, since: Double, imu: Int)?
    /// Step into each frame carried by the accelerometer, in metres (zero outside gaps).
    public private(set) var bridge: [V3] = []

    // Before the recording. Times on the odometry's clock; nil: from the first frame.
    private var recordFrom: Double?      // the recording's first frame
    private var keepFrom: Double?        // the oldest frame the final fit takes
    private var needed: Double?          // (lock) neededSince, on the frames' clock
    private var kept: Double?            // (lock) keptSince, on the frames' clock
    public private(set) var droppedFrames = 0   // given up before the recording

    // A fit in progress (lock).
    private var fitting = false
    private var fitted: (a: Int, b: Int, dropped: Int, at: Double, seconds: Double, fit: InertialAlignment?)?
    /// How a fit is run: at once by default; the app passes a queue of its own.
    public var runFit: (@escaping () -> Void) -> Void = { $0() }

    public init(config: LiveOdometryConfig = LiveOdometryConfig()) {
        cfg = config
    }

    // MARK: IMU (any thread)

    /// Gyro sample in the device frame [rad/s].
    public func addGyro(t: Double, x: Double, y: Double, z: Double) {
        lock.lock()
        gyroWaiting.append((t, cfg.mounting.transpose * V3(x, y, z)))
        pair()
        lock.unlock()
    }

    /// Accelerometer sample in the device frame as specific force [m/s^2] (CoreMotion's
    /// value in g times -9.80665).
    public func addAccel(t: Double, x: Double, y: Double, z: Double) {
        lock.lock()
        accelWaiting.append((t, cfg.mounting.transpose * V3(x, y, z)))
        pair()
        lock.unlock()
    }

    /// Gyro and accelerometer are sampled on their own: every gyro sample gets the
    /// accelerometer value at its time, once the accelerometer has reached it.
    private func pair() {
        guard let last = accelWaiting.last else { return }
        var used = 0
        while used < gyroWaiting.count && gyroWaiting[used].t <= last.t {
            let tg = gyroWaiting[used].t
            var first = 0
            while first + 1 < accelWaiting.count && accelWaiting[first + 1].t <= tg { first += 1 }
            if first > 0 { accelWaiting.removeFirst(first) }
            var a = accelWaiting[0].a
            if accelWaiting.count >= 2 && tg > accelWaiting[0].t && accelWaiting[1].t > accelWaiting[0].t {
                let w = (tg - accelWaiting[0].t) / (accelWaiting[1].t - accelWaiting[0].t)
                a += w * (accelWaiting[1].a - a)
            }
            incoming.append((tg, gyroWaiting[used].w, a))
            used += 1
        }
        if used > 0 { gyroWaiting.removeFirst(used) }
    }

    // MARK: before the recording

    /// The oldest frame (its time stamp as the camera gave it) the odometry still builds on:
    /// where the current map was started from, or without a map the oldest frame a new map
    /// could still start from. Nil before the first frame went through. Any thread.
    public var neededSince: Double? {
        lock.lock()
        defer { lock.unlock() }
        return needed
    }

    /// The oldest frame (camera time stamp) the final fit would take if the recording
    /// started now, or the one it will take once it has started. Nil before the first frame. Any thread.
    public var keptSince: Double? {
        lock.lock()
        defer { lock.unlock() }
        return kept
    }

    /// The recording starts after the frame with time stamp `frameTime` (the camera's
    /// clock); frames from before `keepSince` are left out of the final fit. Call on the
    /// thread that adds the frames.
    public func markRecordingStart(frameTime: Double, keepSince: Double?) {
        guard odometry != nil else { return }   // nothing before: the recording is all there is
        let toOdometry = cfg.cameraDelay + shift - t0
        recordFrom = frameTime + toOdometry + 1e-4   // after that frame, which was before the recording
        keepFrom = keepSince.map { min($0 + toOdometry, frameTime + toOdometry) }
    }

    /// Seconds from the recording's start to `time` on the odometry's clock (negative: before it).
    public func sinceRecordingStart(_ time: Double) -> Double { time - (recordFrom ?? 0) }

    /// The first frame at or after `time` (odometry clock), or n.
    private func frameIndex(atOrAfter time: Double?) -> Int {
        guard let time = time, let odo = odometry else { return 0 }
        var lo = 0, hi = odo.n
        while lo < hi { let mid = (lo + hi) / 2; if odo.input.t[mid] < time { lo = mid + 1 } else { hi = mid } }
        return lo
    }

    // MARK: frames (one thread)

    /// The points of one frame as the tracker has them: pixels of an image with `rows`
    /// rows and the given intrinsics. Returns a picture of the map when one is due.
    public func addFrame(t: Double, tracks: [(id: Int, x: Float, y: Float)], fx: Float, fy: Float, cx: Float, cy: Float,
                  rows: Int) -> LiveMapSnapshot? {
        if odometry == nil {
            let focal = Double((fx * fy).squareRoot()) * cfg.referenceRows / Double(max(rows, 1))
            odometry = Odometry(config: cfg.odometry, focal: focal)
            t0 = t + cfg.cameraDelay
        }
        let rays = tracks.map { simd_normalize(V3(Double(($0.x - cx) / fx), Double(($0.y - cy) / fy), 1)) }
        takeDelay()
        let tf = t + cfg.cameraDelay + shift - t0
        // A newly measured delay may move the clock back by less than a frame; a frame that
        // would land before the one before it is left out.
        if let last = waiting.last?.t ?? odometry.flatMap({ $0.n > 0 ? $0.input.t[$0.n - 1] : nil }), tf <= last { return nil }
        waiting.append((tf, tracks.map { $0.id }, rays, shift))
        if cfg.estimateDelay && delayFound == nil {
            delayT.append(tf); delayIds.append(tracks.map { Int32($0.id) }); delayRays.append(rays.map { SIMD3<Float>($0) })
            startDelay(tf)
        }
        process(all: false)
        guard let odo = odometry, odo.n > 0 else { return nil }
        let now = odo.input.t[odo.n - 1]
        if now - lastSnapshot < cfg.snapshotEvery { return nil }
        lastSnapshot = now
        let tic = Date()
        let shot = snapshot()
        snapshotSeconds.append(Date().timeIntervalSince(tic))
        return shot
    }

    /// Where the points of the current map that the tracker does not follow now should be seen
    /// in the frame of time `t` (as `addFrame` gets it), in normalised image coordinates: the
    /// hints for `LiveTracker.refindHints`, asked for before the frame is tracked (survey
    /// candidate 11, 4 Dec 2026). Empty without a map.
    public func lostPointsSeen(t: Double, following: [Int]) -> [(id: Int, x: Double, y: Double)] {
        guard let odo = odometry else { return [] }
        drainIMU()
        return odo.lostPointsSeen(at: t + cfg.cameraDelay + shift - t0, following: Set(following))
    }

    private func drainIMU() {
        lock.lock()
        let new = incoming
        incoming.removeAll(keepingCapacity: true)
        lock.unlock()
        guard let odo = odometry else { return }
        for s in new where imuT.isEmpty || s.t - t0 > imuT[imuT.count - 1] {
            imuT.append(s.t - t0); gyro.append(s.w); accel.append(s.a)
            odo.addGyro(t: s.t - t0, rate: s.w)
        }
    }

    /// Frames go to the odometry once the IMU has reached their time.
    private func process(all: Bool) {
        drainIMU()
        guard let odo = odometry else { return }
        while let frame = waiting.first {
            let covered = (imuT.last ?? -.infinity) >= frame.t
            if !covered && !all && waiting.count <= cfg.maxWaiting { break }
            waiting.removeFirst()
            // A frame from before the first IMU sample has nothing to stand on.
            if odo.n == 0, let first = imuT.first, frame.t < first, !all { continue }
            let tic = Date()
            let k = odo.add(t: frame.t, ids: frame.ids, rays: frame.rays)
            shiftAt.append(frame.shift)
            stepSeconds.append(Date().timeIntervalSince(tic))
            // Which way is up, before any fit: hand-held, the accelerometer shows gravity on average.
            while accelUsed < imuT.count && imuT[accelUsed] <= frame.t {
                forceSum += odo.R[k].act(accel[accelUsed])
                accelUsed += 1
            }
            takeFit()
            frameScale.append(.nan)
            liveScale.append(scaleNow)
            bridge.append(carriedStep(k))
            startFit(k)
        }
        if recordFrom == nil { dropOld() }
        if odo.n > 0 {
            let toCamera = { (k: Int) in odo.input.t[k] - self.cfg.cameraDelay - self.shiftAt[k] + self.t0 }
            let since = toCamera(odo.neededFrom)
            let a = min(frameIndex(atOrAfter: keepFrom), odo.n - 1)
            let first = toCamera(a)
            lock.lock()
            needed = since
            kept = first
            lock.unlock()
        }
    }

    /// Before the recording: gives up what the recording would not keep (see LiveOdometryConfig.keepLongest).
    private func dropOld() {
        guard cfg.dropBeforeRecording, let odo = odometry, odo.n > 2 else { return }
        let now = odo.input.t[odo.n - 1]
        let cut = max(now - cfg.keepLongest, odo.input.t[odo.neededFrom] - cfg.keepMargin)
        let m = min(frameIndex(atOrAfter: cut), odo.neededFrom)
        guard m >= cfg.dropBatch else { return }
        odo.dropFrames(m)
        guard odo.dropped == droppedFrames + m else { return }   // refused
        droppedFrames += m
        shiftAt.removeFirst(m); frameScale.removeFirst(m); liveScale.removeFirst(m); bridge.removeFirst(m)
        stepSeconds.removeFirst(min(m, stepSeconds.count))
        // The IMU from a second before the first frame kept: the fits look half a second
        // further back than their first frame.
        var i = 0
        while i < imuT.count && imuT[i] < odo.input.t[0] - 1.0 { i += 1 }
        if i > 0 {
            imuT.removeFirst(i); gyro.removeFirst(i); accel.removeFirst(i)
            accelUsed = max(accelUsed - i, 0)
            if var c = carried { c.imu = max(c.imu - i, 0); carried = c }
        }
        for j in fits.indices { fits[j].frame -= m }
    }

    /// The times of frames a..<b with the camera delay as it is known now. A frame from
    /// before the delay was measured went through the odometry with the old one; its pose
    /// stays, but the fit against the accelerometer gets the time it really had.
    private func times(_ a: Int, _ b: Int) -> [Double] {
        guard let odo = odometry else { return [] }
        return (a..<b).map { odo.input.t[$0] + (shift - shiftAt[$0]) }
    }

    // MARK: live scale

    private func startFit(_ k: Int) {
        guard let odo = odometry else { return }
        let now = odo.input.t[k]
        let after = cfg.scaleCertainty > 0 ? cfg.certainAfter : cfg.alignAfter
        guard now - lastFit >= cfg.alignEvery, odo.locatedSeconds >= after, odo.posed[k] else { return }
        lock.lock()
        let busy = fitting
        if !busy { fitting = true }
        lock.unlock()
        if busy { return }
        lastFit = now
        var a = k
        while a > 0 && odo.input.t[a - 1] >= now - cfg.alignWindow { a -= 1 }
        let b = k + 1
        // Copies: the fit runs while the odometry goes on.
        let t = times(a, b), R = Array(odo.R[a..<b]), p = Array(odo.p[a..<b])
        let posed = Array(odo.posed[a..<b]), segment = Array(odo.segment[a..<b])
        var i0 = imuT.count
        while i0 > 0 && imuT[i0 - 1] >= t[0] - 0.5 { i0 -= 1 }
        let it = Array(imuT[i0...]), ig = Array(gyro[i0...]), ia = Array(accel[i0...])
        let dropped = droppedFrames
        let align = cfg.align
        runFit { [weak self] in
            let tic = Date()
            let fit = inertialAlign(frames: 0, t.count, t: t, R: R, p: p, posed: posed, segment: segment,
                                    imuT: it, gyro: ig, accel: ia, config: align)
            let seconds = Date().timeIntervalSince(tic)
            guard let self = self else { return }
            self.lock.lock()
            self.fitted = (a, b, dropped, now, seconds, fit)
            self.fitting = false
            self.lock.unlock()
        }
    }

    /// Takes over a finished fit, if it can be trusted: enough equations in the current
    /// map and a gravity of the right size when its size is left free.
    private func takeFit() {
        lock.lock()
        let done = fitted
        fitted = nil
        lock.unlock()
        guard let (a0, b0, dropped, at, seconds, fitOpt) = done, let odo = odometry else { return }
        // Frames given up while the fit ran: its frames moved down by as many.
        let a = a0 - (droppedFrames - dropped), b = b0 - (droppedFrames - dropped)
        guard a >= 0 else { return }
        var record = LiveFit(time: at, frame: b - 1, scale: .nan, gravityNorm: .nan, stencils: 0, seconds: seconds)
        defer { fits.append(record) }
        guard let fit = fitOpt else { return }
        record.gravityNorm = fit.gravityFreeNorm
        // The segment numbers of the fit count from the first one in its window.
        let last = b - 1
        var number: [Int: Int] = [:]
        for k in a..<b where odo.posed[k] && odo.segment[k] >= 0 && number[odo.segment[k]] == nil { number[odo.segment[k]] = number.count }
        guard let own = number[odo.segment[last]], own < fit.stencils.count else { return }
        record.stencils = fit.stencils[own]
        if own < fit.scaleSigma.count { record.scaleSigma = fit.scaleSigma[own] }
        // The scale of the current map as one number: the median over its part of the
        // window. The fit's value at the newest frame alone is the one with the least data
        // behind it; on the eight test recordings it was off by up to 77 % against 16 %.
        let inMap = (a..<b).filter { odo.posed[$0] && odo.segment[$0] == odo.segment[last] }
        let s = median(inMap.map { fit.scale[$0 - a] }.filter { !$0.isNaN })
        let minStencils = cfg.scaleCertainty > 0 ? cfg.certainMinStencils : cfg.minStencils
        guard s.isFinite, s > 0, record.stencils >= minStencils, fit.gravityFreeNorm > 9.3, fit.gravityFreeNorm < 10.3 else { return }
        if cfg.scaleCertainty > 0 {
            let sigma = own < fit.scaleSigma.count ? fit.scaleSigma[own] : .nan
            guard sigma.isFinite, sigma < cfg.scaleCertainty else { return }
        }
        record.scale = s
        for k in a..<b where fit.scale[k - a].isFinite { frameScale[k] = fit.scale[k - a] }
        scaleNow = s
        let g = fit.gravity[last - a]
        upNow = -g / simd_length(g)
        gravityNow = g
        biasNow = fit.accelBias
    }

    // MARK: camera delay

    private func startDelay(_ now: Double) {
        guard let first = delayT.first, now - first >= cfg.delayAfter else { return }
        lock.lock()
        let busy = delaying
        if !busy { delaying = true }
        lock.unlock()
        if busy { return }
        let t = delayT, ids = delayIds, rays = delayRays
        delayT.removeAll(); delayIds.removeAll(); delayRays.removeAll()
        var i0 = imuT.count
        while i0 > 0 && imuT[i0 - 1] >= t[0] - cfg.delaySearch - 0.5 { i0 -= 1 }
        let it = Array(imuT[i0...]), ig = Array(gyro[i0...])
        let search = cfg.delaySearch
        runFit { [weak self] in
            // The frames' own times already carry the delay in use: what is found is what is left.
            let found = estimateCameraDelay(t: t, ids: ids, rays: rays, imuT: it, gyro: ig, start: 0, search: search)
            guard let self = self else { return }
            self.lock.lock()
            self.delayDone = .some(found)
            self.delaying = false
            self.lock.unlock()
        }
    }

    private func takeDelay() {
        lock.lock()
        let done = delayDone
        delayDone = nil
        lock.unlock()
        guard let result = done, delayFound == nil else { return }
        let now = odometry.flatMap { $0.n > 0 ? $0.input.t[$0.n - 1] : nil } ?? 0
        delayTries.append((now, result))
        // The IMU must have reached past the frames by the search range, or the estimate
        // stops at the edge of what it could see.
        guard let e = result, e.trusted, abs(e.delay) < cfg.delaySearch - 0.004 else { return }
        delayFound = (cfg.cameraDelay + e.delay, now)
        if abs(e.delay) >= cfg.delayMinimum {
            shift = e.delay
            delayApplied = true
        }
        delayT.removeAll(); delayIds.removeAll(); delayRays.removeAll()
    }

    // MARK: across a stretch without a map

    /// The step from frame k-1 to k when k has no place in a map: from the velocity the
    /// path had before the loss and the accelerometer since. Needs a scale and a gravity
    /// from a fit; without them, and after `bridgeLongest`, the position is held.
    private func carriedStep(_ k: Int) -> V3 {
        guard cfg.bridge, k > 0, let odo = odometry else { return V3(0, 0, 0) }
        if odo.posed[k] { carried = nil; return V3(0, 0, 0) }
        guard let g = gravityNow, scaleNow.isFinite else { return V3(0, 0, 0) }
        let t = odo.input.t
        if carried == nil {
            let j = k - 1
            guard odo.posed[j] else { return V3(0, 0, 0) }
            var i = j
            while i > 0 && odo.posed[i - 1] && odo.segment[i - 1] == odo.segment[j] && t[j] - t[i] < cfg.bridgeVelocitySpan { i -= 1 }
            guard t[j] - t[i] >= 0.1 else { return V3(0, 0, 0) }
            // The mean velocity of that span belongs to its middle; half a span of
            // acceleration lies between it and the loss, which is left out.
            var m = imuT.count
            while m > 0 && imuT[m - 1] > t[j] { m -= 1 }
            carried = (scaleNow * (odo.p[j] - odo.p[i]) / (t[j] - t[i]), t[j], m)
        }
        guard var c = carried, t[k] - c.since <= cfg.bridgeLongest else { return V3(0, 0, 0) }
        var step = V3(0, 0, 0)
        var before = t[k - 1]
        let span = max(t[k] - t[k - 1], 1e-9)
        while c.imu < imuT.count && imuT[c.imu] <= t[k] {
            let ti = imuT[c.imu]
            if ti > before {
                let R = simd_slerp(odo.R[k - 1], odo.R[k], (ti - t[k - 1]) / span)
                let dt = ti - before
                c.v += (R.act(accel[c.imu] - biasNow) + g) * dt
                step += c.v * dt
                before = ti
            }
            c.imu += 1
        }
        step += c.v * max(t[k] - before, 0)
        carried = c
        return step
    }

    // MARK: what is shown

    /// For each of these tracks, whether it is a point of the map now. Call on the thread
    /// that adds the frames.
    public func inMap(_ ids: [Int]) -> [Bool] {
        guard let odo = odometry else { return [Bool](repeating: false, count: ids.count) }
        return ids.map { odo.hasPoint($0) }
    }

    private func snapshot() -> LiveMapSnapshot? {
        guard let odo = odometry, odo.n > 0 else { return nil }
        let n = odo.n
        var shot = LiveMapSnapshot()
        shot.time = odo.input.t[n - 1]
        shot.frames = n
        shot.metric = scaleNow.isFinite
        shot.hasMap = odo.isMapped
        shot.located = odo.posed[n - 1]
        shot.maps = (odo.segment.max() ?? -1) + 1
        // `fitting` only reaches the last frame that was located; frames after it fitted none.
        func fit(_ k: Int) -> Int { k < odo.fitting.count ? odo.fitting[k] : 0 }
        shot.fitting = fit(n - 1)
        shot.fittingLeast = (max(0, min(snapshotFrom, n - 1))..<n).map(fit).min() ?? 0
        snapshotFrom = n
        var sc = frameScale
        if scaleNow.isFinite { for k in stride(from: n - 1, through: 0, by: -1) { if sc[k].isNaN { sc[k] = scaleNow } else { break } } }
        sc = filledScale(sc, count: n, fallback: 1)
        var pm = [V3](repeating: V3(0, 0, 0), count: n)
        var length = 0.0
        // The path shown: from the recording's start, before it from where the current map started.
        let from = recordFrom != nil ? min(frameIndex(atOrAfter: recordFrom), n - 1) : odo.neededFrom
        for k in 1..<max(1, n) {
            let inMap = odo.segment[k] >= 0
            let step = inMap || k >= bridge.count ? 0.5 * (sc[k] + sc[k - 1]) * (odo.p[k] - odo.p[k - 1]) : bridge[k]
            pm[k] = pm[k - 1] + step
            if k > from { length += simd_length(step) }
        }
        shot.pathLength = length
        let every = max(1, (n - from) / 1500)
        var k = from
        var started = false
        while k < n {
            started = started || odo.segment[k] >= 0
            if started { shot.path.append(SIMD3<Float>(pm[k])) }
            k += every
        }
        shot.position = SIMD3<Float>(pm[n - 1])
        if shot.path.isEmpty || every > 1 { shot.path.append(shot.position) }
        shot.forward = SIMD3<Float>(odo.R[n - 1].act(V3(0, 0, 1)))
        let up = upNow ?? (simd_length(forceSum) > 0 ? simd_normalize(forceSum) : V3(0, -1, 0))
        shot.up = SIMD3<Float>(up)
        shot.points = metricPoints(odo.map, odometry: odo.p, metric: pm, scale: sc).map { SIMD3<Float>($0) }
        return shot
    }

    // MARK: the end

    public struct Final {
        public var result: VioResult
        public var points: [V3]          // the map in the frame of the result
        public var clockOffset: Double   // add to the result's times for the IMU clock
        public var pathLength: Double
        public var seconds: Double       // time the final fit took
        public var preroll: Double       // s before the recording that went into the fit
    }

    /// The whole recording in metres. The fit takes the frames from `keepSince` on (see
    /// `markRecordingStart`), the result starts with the recording. Call on the thread
    /// that added the frames.
    public func finish() -> Final? {
        process(all: true)
        guard let odo = odometry, odo.n >= 3 else { return nil }
        let a = min(frameIndex(atOrAfter: keepFrom), odo.n - 1)
        let r = max(a, frameIndex(atOrAfter: recordFrom))
        guard odo.n - r >= 3 else { return nil }
        let tic = Date()
        var whole = odo.result()
        whole.t = times(0, odo.n)
        let part = whole.frames(from: a)
        // The IMU from half a second before the first frame fitted.
        var i0 = 0
        if a > 0 { while i0 < imuT.count && imuT[i0] < part.t[0] - 0.5 { i0 += 1 } }
        let fitted = metres(part, inertial: false, imuT: Array(imuT[i0...]), gyro: Array(gyro[i0...]), accel: Array(accel[i0...]),
                            align: cfg.align)
        let seconds = Date().timeIntervalSince(tic)
        let sc = filledScale(fitted.scale, count: fitted.t.count, fallback: 1)
        // The points placed in the part fitted; older ones belong to maps the part does not hold.
        let map = odo.map.filter { $0.born >= a }.map { (X: $0.X, born: $0.born - a) }
        let points = metricPoints(map, odometry: fitted.odometry.p, metric: fitted.p, scale: sc)
        let res = fitted.frames(from: r - a)
        return Final(result: res, points: points, clockOffset: t0, pathLength: pathLength(res), seconds: seconds,
                     preroll: part.t[r - a] - part.t[0])
    }

    /// The last picture of the map in the frame of the final result.
    public func snapshot(of final: Final) -> LiveMapSnapshot {
        mapSnapshot(final.result, points: final.points, pathLength: final.pathLength,
                    upIfUnknown: simd_length(forceSum) > 0 ? simd_normalize(forceSum) : V3(0, -1, 0))
    }
}

/// A finished result as a picture of the map.
public func mapSnapshot(_ res: VioResult, points: [V3], colors: [SIMD3<UInt8>] = [], pathLength: Double,
                 upIfUnknown: V3 = V3(0, -1, 0)) -> LiveMapSnapshot {
    let n = res.t.count
    var shot = LiveMapSnapshot()
    shot.time = res.t[n - 1]
    shot.frames = n
    shot.metric = res.metresFrom != "none"
    shot.maps = (res.odometry.segment.max() ?? -1) + 1
    shot.pathLength = pathLength
    let every = max(1, n / 3000)
    var k = 0
    while k < n {
        if res.valid[k] { shot.path.append(SIMD3<Float>(res.p[k])) }
        k += every
    }
    shot.position = SIMD3<Float>(res.p[n - 1])
    shot.forward = SIMD3<Float>(res.R[n - 1].act(V3(0, 0, 1)))
    shot.up = SIMD3<Float>(res.up ?? upIfUnknown)
    shot.points = points.map { SIMD3<Float>($0) }
    shot.colors = colors.count == points.count ? colors : []
    shot.located = res.fromVision[n - 1]
    shot.hasMap = true
    return shot
}
