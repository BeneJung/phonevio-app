//
//  LiveGuidance.swift
//  phone2vio live guidance
//
//  Connects the live tracker and the guidance rules to the recording screen: feeds them
//  camera frames and gyro samples, shows a banner (yellow for a warning, red for an error),
//  offers the on/off setting and writes what was shown into the recording.
//
//  From the moment the screen opens it also runs the odometry on the tracker's points
//  (LiveOdometry.swift) and shows the path and the map as they grow (MapView.swift), so
//  that the map is there when the recording starts; when the recording stops, the result
//  (from the recording's start on) goes into the recording's folder.
//
//  Deliberately no vibration: it would be measured by the accelerometer being recorded.
//
//  The screen itself stays in portrait, as in the system camera: the camera picture is then
//  right for any way of holding the phone. Only texts and buttons are turned to face the
//  person. How the phone is held comes from the accelerometer, which also works with the
//  rotation lock on.
//

import UIKit
import ARKit
import CoreMotion

let GuidanceUserDefaultsKey: String = "LiveGuidance"

/// How the phone is held. The camera delivers its picture upright in `landscape` (top of
/// the phone to the left); in `landscapeFlipped` the stored video is upside down, which
/// makes no difference to the odometry.
enum HoldOrientation: String {
    case portrait
    case landscape
    case landscapeFlipped = "landscape_flipped"

    /// Turn that makes content on the portrait screen face the person.
    var angle: CGFloat {
        switch self {
        case .portrait: return 0
        case .landscape: return .pi / 2
        case .landscapeFlipped: return -.pi / 2
        }
    }
}

/// Whether the tracked points are drawn into the camera picture (green once in the map).
let MapPointsUserDefaultsKey: String = "ShowMapPoints"
var showsMapPoints: Bool {
    UserDefaults.standard.object(forKey: MapPointsUserDefaultsKey) == nil ? true : UserDefaults.standard.bool(forKey: MapPointsUserDefaultsKey)
}

/// The points the tracker follows right now, drawn where they are in the camera picture:
/// green when they have a place in the map, small and white while they have none yet (before
/// the recording, and until the camera has moved enough for them). Lies exactly over the
/// picture and takes no touches.
final class MapPointsView: UIView {
    private let dots = CAShapeLayer()      // in the map
    private let pending = CAShapeLayer()   // tracked, not in the map
    private var places: [CGPoint] = []
    private var tracked: [CGPoint] = []

    override init(frame: CGRect) {
        super.init(frame: frame)
        isUserInteractionEnabled = false
        backgroundColor = .clear
        pending.fillColor = UIColor.white.withAlphaComponent(0.75).cgColor
        pending.strokeColor = UIColor.black.withAlphaComponent(0.5).cgColor
        pending.lineWidth = 0.5
        dots.fillColor = UIColor.systemGreen.cgColor
        dots.strokeColor = UIColor.black.withAlphaComponent(0.6).cgColor
        dots.lineWidth = 0.5
        layer.addSublayer(pending)
        layer.addSublayer(dots)
    }

    required init?(coder: NSCoder) { fatalError("not used") }

    /// Positions in the camera image, each coordinate from 0 to 1 (x along the image's rows
    /// as the sensor stores them, y down its columns). `places`: points of the map;
    /// `tracked`: the other tracked points.
    func show(_ places: [CGPoint], tracked: [CGPoint] = []) {
        if places.isEmpty && tracked.isEmpty && self.places.isEmpty && self.tracked.isEmpty { return }
        self.places = places
        self.tracked = tracked
        redraw()
    }

    override func layoutSubviews() {
        super.layoutSubviews()
        redraw()
    }

    private func path(_ points: [CGPoint], radius r: CGFloat) -> CGPath {
        // The picture is shown turned: the image's x runs down the screen, its y from right to left.
        let path = CGMutablePath()
        for p in points {
            let x = (1 - p.y) * bounds.width, y = p.x * bounds.height
            path.addEllipse(in: CGRect(x: x - r, y: y - r, width: 2 * r, height: 2 * r))
        }
        return path
    }

    private func redraw() {
        CATransaction.begin()
        CATransaction.setDisableActions(true)
        dots.frame = bounds
        pending.frame = bounds
        dots.path = path(places, radius: 2.5)
        pending.path = path(tracked, radius: 1.75)
        CATransaction.commit()
    }
}

final class LiveGuidance: NSObject {
    private let tracker = LiveTracker()
    private let monitor = GuidanceMonitor()
    private let queue = DispatchQueue(label: "guidanceQueue", qos: .userInitiated)
    // Set on the main thread when a frame is handed to `queue`, cleared on `queue` when it is
    // done. It used to be cleared on the main thread, which is busy drawing the camera
    // picture: frames then waited for it, and the tracker got 14 to 19 a second instead of 30.
    private var busy = false               // under busyLock
    private let busyLock = NSLock()
    private var lastProcessed: Double = 0  // main thread only
    private let banner = BannerLabel()
    // Always visible while hints are on: how much the odometry has to hold on to right now.
    // It lets the person see the reserve shrink before any message is due.
    private let meter = UIProgressView(progressViewStyle: .bar)
    private let meterFull: Float = 120  // mappable points shown as a full bar (twice the warning level)
    private let toggle = UIButton(type: .system)
    // While recording: how much of what the odometry needs for a reliable scale is in.
    private let progress = BannerLabel()
    private var recording = false          // main thread only
    private let overlay = PassThroughView()  // holds banner, meter and map; turned as a whole
    // The odometry of the current recording. Frames reach it on `queue`, the IMU from the
    // motion thread; `liveLock` guards the variable itself.
    private var live: LiveOdometry?
    private let liveLock = NSLock()
    private let fitQueue = DispatchQueue(label: "scaleFitQueue", qos: .utility)
    private let map = MapView()
    private let mapPoints = MapPointsView()
    private var mapLarge = false
    private var mapConstraints: [NSLayoutConstraint] = []
    /// The setting button, so the screen can place it with its other controls.
    var settingButton: UIView { toggle }
    /// Called on the main thread when the phone is held differently.
    var onOrientation: ((HoldOrientation) -> Void)?
    private let holdLock = NSLock()
    private var hold: HoldOrientation = .portrait  // under holdLock
    private var gravityX: Double = 0               // smoothed, under holdLock
    private var gravityY: Double = -1
    private var log: FileHandle?
    private let logLock = NSLock()
    private let frameSpacing: Double = 1.0 / 31.0  // the tracker is tuned for about 30 frames per second
    // If the tracker cannot keep up (an unoptimised build is about 45 times slower), frames are
    // skipped, points are lost for that reason alone and the messages would be wrong. Then
    // nothing is shown.
    private let slowLimit: Double = 0.05  // s per frame
    private var slowFrames = 0             // main thread only
    private var tooSlow = false            // main thread only

    override init() {
        super.init()
        // Shown unless switched off.
        UserDefaults.standard.register(defaults: [GuidanceUserDefaultsKey: true])
    }

    var enabled: Bool {
        get { UserDefaults.standard.bool(forKey: GuidanceUserDefaultsKey) }
        set { UserDefaults.standard.set(newValue, forKey: GuidanceUserDefaultsKey) }
    }

    /// Adds the banner at the top of `view` and the setting button above `anchor`.
    func install(in view: UIView, above anchor: UIView) {
        banner.translatesAutoresizingMaskIntoConstraints = false
        banner.isHidden = true
        banner.numberOfLines = 0
        banner.textAlignment = .center
        banner.font = UIFont.systemFont(ofSize: 17, weight: .semibold)
        banner.layer.cornerRadius = 10
        banner.layer.masksToBounds = true
        banner.isAccessibilityElement = true
        view.addSubview(mapPoints)
        view.addSubview(overlay)
        overlay.addSubview(banner)

        meter.translatesAutoresizingMaskIntoConstraints = false
        meter.trackTintColor = UIColor.black.withAlphaComponent(0.35)
        meter.isHidden = true
        meter.accessibilityLabel = "Tracking reserve"
        meter.isUserInteractionEnabled = false
        overlay.addSubview(meter)

        map.translatesAutoresizingMaskIntoConstraints = false
        map.isHidden = true
        map.onTap = { [weak self] in self?.toggleMapSize() }
        overlay.insertSubview(map, at: 0)
        placeMap()

        progress.translatesAutoresizingMaskIntoConstraints = false
        progress.isHidden = true
        progress.font = UIFont.systemFont(ofSize: 14, weight: .medium)
        progress.textColor = .white
        progress.layer.cornerRadius = 10
        progress.layer.masksToBounds = true
        overlay.addSubview(progress)

        toggle.translatesAutoresizingMaskIntoConstraints = false
        toggle.titleLabel?.font = UIFont(name: "CourierNewPSMT", size: 15)
        toggle.setTitleColor(.white, for: .normal)
        toggle.backgroundColor = UIColor.black.withAlphaComponent(0.55)
        toggle.layer.cornerRadius = 12
        toggle.layer.masksToBounds = true
        toggle.contentEdgeInsets = UIEdgeInsets(top: 5, left: 12, bottom: 5, right: 12)
        toggle.addTarget(self, action: #selector(toggleTapped), for: .touchUpInside)
        view.addSubview(toggle)

        NSLayoutConstraint.activate([
            meter.topAnchor.constraint(equalTo: overlay.topAnchor),
            meter.leadingAnchor.constraint(equalTo: overlay.leadingAnchor),
            meter.trailingAnchor.constraint(equalTo: overlay.trailingAnchor),
            meter.heightAnchor.constraint(equalToConstant: 6),
            banner.topAnchor.constraint(equalTo: overlay.topAnchor, constant: 18),
            banner.centerXAnchor.constraint(equalTo: overlay.centerXAnchor),
            banner.widthAnchor.constraint(lessThanOrEqualTo: overlay.widthAnchor, constant: -32),
            progress.trailingAnchor.constraint(equalTo: overlay.trailingAnchor, constant: -12),
            progress.bottomAnchor.constraint(equalTo: overlay.bottomAnchor, constant: -12),
            toggle.leadingAnchor.constraint(equalTo: anchor.leadingAnchor),
            toggle.bottomAnchor.constraint(equalTo: anchor.topAnchor, constant: -17),
        ])
        updateToggle()
    }

    /// Places banner and meter over `rect` (the visible camera picture, in the coordinates
    /// of the view given to `install`), with their top where the person sees the top.
    func layout(over rect: CGRect, whole: CGRect, orientation: HoldOrientation) {
        mapPoints.frame = whole   // the whole camera picture, also where it reaches past the screen
        let turned = orientation != .portrait
        overlay.transform = .identity
        overlay.bounds = CGRect(x: 0, y: 0, width: turned ? rect.height : rect.width,
                                height: turned ? rect.width : rect.height)
        overlay.center = CGPoint(x: rect.midX, y: rect.midY)
        overlay.transform = CGAffineTransform(rotationAngle: orientation.angle)
        overlay.layoutIfNeeded()
    }

    private var currentLive: LiveOdometry? {
        liveLock.lock()
        defer { liveLock.unlock() }
        return live
    }

    /// Small in the lower left corner of the picture, or over all of it; a tap changes it.
    private func placeMap() {
        NSLayoutConstraint.deactivate(mapConstraints)
        if mapLarge {
            mapConstraints = [
                map.leadingAnchor.constraint(equalTo: overlay.leadingAnchor, constant: 10),
                map.trailingAnchor.constraint(equalTo: overlay.trailingAnchor, constant: -10),
                map.topAnchor.constraint(equalTo: overlay.topAnchor, constant: 70),
                map.bottomAnchor.constraint(equalTo: overlay.bottomAnchor, constant: -50),
            ]
        } else {
            mapConstraints = [
                map.leadingAnchor.constraint(equalTo: overlay.leadingAnchor, constant: 10),
                map.bottomAnchor.constraint(equalTo: overlay.bottomAnchor, constant: -50),
                map.widthAnchor.constraint(equalToConstant: 150),
                map.heightAnchor.constraint(equalToConstant: 150),
            ]
        }
        NSLayoutConstraint.activate(mapConstraints)
        map.large = mapLarge
    }

    private func toggleMapSize() {
        mapLarge = !mapLarge
        placeMap()
        UIView.animate(withDuration: 0.2) { self.overlay.layoutIfNeeded() }
    }

    /// Call for every accelerometer sample (in g, device axes), from any thread.
    func add(accelerometer data: CMAccelerometerData) {
        // CoreMotion gives the negative of the specific force, in g.
        let f = -9.80665
        currentLive?.addAccel(t: data.timestamp, x: f * data.acceleration.x, y: f * data.acceleration.y, z: f * data.acceleration.z)
        holdLock.lock()
        gravityX += 0.05 * (data.acceleration.x - gravityX)
        gravityY += 0.05 * (data.acceleration.y - gravityY)
        let x = gravityX, y = gravityY
        var now = hold
        // Decided only when the phone is clearly on one side: nothing changes while it lies
        // nearly flat or is held diagonally.
        if x * x + y * y > 0.25 {
            if abs(x) > 1.5 * abs(y) {
                now = x < 0 ? .landscape : .landscapeFlipped
            } else if abs(y) > 1.5 * abs(x) {
                now = .portrait
            }
        }
        let changed = now != hold
        hold = now
        holdLock.unlock()
        if changed {
            DispatchQueue.main.async { self.onOrientation?(now) }
        }
    }

    @objc private func toggleTapped() {
        enabled = !enabled
        updateToggle()
        if !enabled {
            show(GuidanceState())
            meter.isHidden = true
            progress.isHidden = true
            // The tracker goes on: the odometry builds its map on it, also before the recording.
            if !recording { queue.async { self.monitor.reset() } }
        }
    }

    private func updateToggle() {
        toggle.setTitle(tooSlow ? "Hints n/a" : (enabled ? "Hints on" : "Hints off"), for: .normal)
        toggle.accessibilityLabel = enabled ? "Recording hints are on" : "Recording hints are off"
    }

    func add(gyro data: CMGyroData) {
        tracker.addGyro(timestamp: data.timestamp, x: data.rotationRate.x, y: data.rotationRate.y, z: data.rotationRate.z)
        currentLive?.addGyro(t: data.timestamp, x: data.rotationRate.x, y: data.rotationRate.y, z: data.rotationRate.z)
    }

    /// Call for every camera frame, on the main thread. Frames are skipped while the
    /// previous one is still being worked on, so the camera view never waits for this.
    func add(frame: ARFrame) {
        // Always: the odometry runs from the moment the screen opens, hints on or off.
        guard frame.timestamp - lastProcessed >= frameSpacing else { return }
        busyLock.lock()
        let stillBusy = busy
        busyLock.unlock()
        if stillBusy { return }
        let buffer = frame.capturedImage
        guard CVPixelBufferGetPlaneCount(buffer) >= 1 else { return }
        CVPixelBufferLockBaseAddress(buffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) else { return }
        let width = CVPixelBufferGetWidthOfPlane(buffer, 0)
        let height = CVPixelBufferGetHeightOfPlane(buffer, 0)
        let factor = max(1, height / tracker.config.workingHeight)
        // The small copy is made here; the frame itself is not kept.
        let image = GrayImage(luma: base.assumingMemoryBound(to: UInt8.self), width: width, height: height,
                              bytesPerRow: CVPixelBufferGetBytesPerRowOfPlane(buffer, 0), factor: factor)
        let K = frame.camera.intrinsics
        let s = Float(1) / Float(factor)
        let t = frame.timestamp
        busyLock.lock()
        busy = true
        busyLock.unlock()
        lastProcessed = t
        queue.async {
            let started = CACurrentMediaTime()
            let stats = self.tracker.process(image: image, timestamp: t, fx: K.columns.0.x * s, fy: K.columns.1.y * s,
                                             cx: K.columns.2.x * s, cy: K.columns.2.y * s)
            if let since = self.currentLive?.keptSince { self.monitor.forget(before: since) }
            let state = self.monitor.update(stats)
            let collected = self.monitor.collected
            let enough = self.monitor.config.enoughAfter
            let took = CACurrentMediaTime() - started
            // The odometry takes the same points. A block of `factor` pixels became one:
            // the centre of working pixel x is at (x + 0.5) * factor - 0.5 of the frame,
            // and the principal point moves alike.
            var shot: LiveMapSnapshot?
            if let live = self.currentLive {
                let half = 0.5 * (1 - s)
                shot = live.addFrame(t: t, tracks: self.tracker.tracks, fx: K.columns.0.x * s, fy: K.columns.1.y * s,
                                     cx: K.columns.2.x * s - half, cy: K.columns.2.y * s - half, rows: image.height)
            }
            // The tracked points of this frame for the camera picture, split into those with
            // a place in the map and the rest. Before the recording there is no map: all are
            // the rest.
            var seen: [CGPoint] = [], other: [CGPoint] = []
            let drawPoints = showsMapPoints
            if drawPoints {
                let tracks = self.tracker.tracks
                let inMap = self.currentLive?.inMap(tracks.map { $0.id }) ?? [Bool](repeating: false, count: tracks.count)
                let w = CGFloat(image.width), h = CGFloat(image.height)
                for (i, track) in tracks.enumerated() {
                    let place = CGPoint(x: (CGFloat(track.x) + 0.5) / w, y: (CGFloat(track.y) + 0.5) / h)
                    if inMap[i] { seen.append(place) } else { other.append(place) }
                }
            }
            let tookAll = CACurrentMediaTime() - started
            self.write(stats, state, took, collected, tookAll - took)
            self.busyLock.lock()
            self.busy = false
            self.busyLock.unlock()
            DispatchQueue.main.async {
                if let shot = shot { self.map.show(shot) }
                self.mapPoints.show(seen, tracked: other)
                self.slowFrames = took > self.slowLimit ? self.slowFrames + 1 : 0
                if self.slowFrames >= 30 && !self.tooSlow {
                    self.tooSlow = true
                    self.updateToggle()
                }
                if self.enabled {
                    self.show(self.tooSlow ? GuidanceState() : state)
                    self.showMeter(self.tooSlow ? nil : stats.mappable, state.level)
                    self.showProgress(self.tooSlow ? nil : collected, enough)
                }
            }
        }
    }

    private func showMeter(_ mappable: Int?, _ level: GuidanceLevel) {
        guard let mappable = mappable else {
            meter.isHidden = true
            return
        }
        meter.isHidden = false
        meter.progress = min(Float(mappable) / meterFull, 1)
        switch level {
        case .ok: meter.progressTintColor = .systemGreen
        case .warning: meter.progressTintColor = .systemYellow
        case .error: meter.progressTintColor = .systemRed
        }
    }

    /// Shown while recording, so that stopping too early is a choice made knowingly: until
    /// enough is in, how many more seconds of tracked motion the scale needs.
    private func showProgress(_ collected: Double?, _ enough: Double) {
        guard recording, let collected = collected else {
            progress.isHidden = true
            return
        }
        progress.isHidden = false
        if collected >= enough {
            progress.text = "Scale ready"
            progress.backgroundColor = UIColor.systemGreen.withAlphaComponent(0.8)
        } else {
            progress.text = "Keep recording: \(Int((enough - collected).rounded(.up))) s more for the scale"
            progress.backgroundColor = UIColor.black.withAlphaComponent(0.55)
        }
    }

    private func show(_ state: GuidanceState) {
        switch state.level {
        case .ok:
            banner.isHidden = true
        case .warning:
            banner.backgroundColor = .systemYellow
            banner.textColor = .black
        case .error:
            banner.backgroundColor = .systemRed
            banner.textColor = .white
        }
        if state.level != .ok {
            if banner.text != state.message {
                banner.text = state.message
                UIAccessibility.post(notification: .announcement, argument: state.message)
            }
            banner.isHidden = false
        } else {
            banner.text = nil
        }
    }

    // MARK: - Odometry and log of the recording

    private func makeLive() -> LiveOdometry {
        var config = LiveOdometryConfig()
        config.cameraDelay = ResultSettings.cameraDelay   // as last measured on this phone by a full pass
        // Not while recording: on the phone the live estimate came out 14 ms below the full
        // pass's on the same recordings (30 Nov 2026), for a reason not yet found.
        config.estimateDelay = false
        let new = LiveOdometry(config: config)
        new.runFit = { [fitQueue] job in fitQueue.async(execute: job) }
        return new
    }

    /// Starts the odometry when the screen opens: the map builds up while the phone is
    /// aimed, and is there when the recording starts. Main thread.
    func startWarmup() {
        let new = makeLive()
        map.reset()
        map.isHidden = false
        queue.async {
            self.tracker.reset()
            self.monitor.reset()
            self.liveLock.lock()
            self.live = new
            self.liveLock.unlock()
        }
    }

    /// The oldest frame (camera time stamp) the odometry still builds on; see LiveOdometry.neededSince. Any thread.
    var neededSince: Double? { currentLive?.neededSince }

    /// The recording starts after the frame with time stamp `frameTime`; what was kept from
    /// before it starts at `keepSince` (PrerollRecorder). Writes guidance.csv in its folder:
    /// one line per frame looked at, so the rules can be compared with what the offline
    /// odometry did on the same recording.
    func startLog(in directory: URL, recordingFrom frameTime: Double, keepSince: Double?) {
        let url = directory.appendingPathComponent("guidance.csv")
        let header = "timestamp, level, code, tracked, established, mappable, turn_rate, flow, brightness, seconds, orientation, collected_s, odometry_s\n"
        FileManager.default.createFile(atPath: url.path, contents: Data(header.utf8), attributes: nil)
        logLock.lock()
        log = try? FileHandle(forWritingTo: url)
        log?.seekToEndOfFile()
        logLock.unlock()
        recording = true
        map.isHidden = false
        // The odometry, tracker and map go on: the recording only marks where the result starts.
        let fresh = makeLive()
        queue.async {
            self.liveLock.lock()
            if self.live == nil { self.live = fresh }   // no warm-up (should not happen): the recording alone
            let live = self.live
            self.liveLock.unlock()
            live?.markRecordingStart(frameTime: frameTime, keepSince: keepSince)
        }
    }

    /// Ends the odometry of the recording: fits the whole path, writes path and map into
    /// `directory`/phone_vio (as live_...; the pass over the stored video writes the rest) and reports on the main thread (nil if there is no path).
    /// Call on the main thread, before `stopLog`.
    func finishMap(in directory: URL, completion: @escaping (MapSummary?) -> Void) {
        liveLock.lock()
        let live = self.live
        self.live = nil
        liveLock.unlock()
        mapPoints.show([])
        // After the frames still being worked on.
        queue.async {
            guard let live = live, let final = live.finish() else {
                DispatchQueue.main.async { completion(nil) }
                return
            }
            let res = final.result
            let n = res.t.count
            var summary = MapSummary(shot: live.snapshot(of: final))
            summary.duration = res.t[n - 1] - res.t[0]
            summary.pathLength = final.pathLength
            summary.points = final.points.count
            summary.byVision = Double(res.fromVision.filter { $0 }.count) / Double(max(n, 1))
            summary.maps = (res.odometry.segment.max() ?? -1) + 1
            summary.metric = res.metresFrom != "none"
            // Times as in the rest of the recording: those of the frames.
            let folder = directory.appendingPathComponent("phone_vio")
            do {
                try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
                try trajectoryText(res, clockOffset: final.clockOffset - live.cfg.cameraDelay)
                    .write(to: folder.appendingPathComponent("live_trajectory.txt"), atomically: true, encoding: .utf8)
                try plyText(final.points).write(to: folder.appendingPathComponent("live_map.ply"), atomically: true, encoding: .utf8)
                let steps = live.stepSeconds.sorted()
                let fits = live.fits.map { $0.seconds }.sorted()
                var info: [String: Any] = [
                    "metres_from": res.metresFrom, "duration_s": summary.duration, "path_m": summary.pathLength,
                    "points": summary.points, "located_share": summary.byVision, "maps": summary.maps, "frames": n,
                    "odometry_step_median_s": steps.isEmpty ? 0 : steps[steps.count / 2], "odometry_step_max_s": steps.last ?? 0,
                    "live_fit_median_s": fits.isEmpty ? 0 : fits[fits.count / 2], "live_fit_max_s": fits.last ?? 0,
                    "live_fits": fits.count, "final_fit_s": final.seconds,
                    // From the recording's start; negative: the scale was known before it.
                    "first_live_scale_s": live.fits.first { $0.scale.isFinite }.map { live.sinceRecordingStart($0.time) } ?? NSNull(),
                    "preroll_s": final.preroll,
                    "log": res.odometry.log,
                ]
                if let up = res.up { info["up"] = [up.x, up.y, up.z] }
                if let gap = summary.startToEnd { info["start_to_end_m"] = gap }
                info["camera_delay_start_s"] = live.cfg.cameraDelay
                if let found = live.delayFound {
                    info["camera_delay_measured_s"] = found.delay
                    info["camera_delay_measured_at_s"] = found.at
                }
                info["carried_frames"] = live.bridge.filter { simd_length($0) > 0 }.count
                try JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted, .sortedKeys])
                    .write(to: folder.appendingPathComponent("live_summary.json"))
                summary.saved = true
            } catch {
                print("Could not write the phone's result: \(error)")
            }
            DispatchQueue.main.async { completion(summary) }
        }
    }

    func stopLog() {
        recording = false
        progress.isHidden = true
        map.isHidden = true
        liveLock.lock()
        live = nil
        liveLock.unlock()
        logLock.lock()
        try? log?.close()
        log = nil
        logLock.unlock()
    }

    private func write(_ stats: LiveTrackerStats, _ state: GuidanceState, _ took: Double, _ collected: Double,
                       _ odometry: Double) {
        holdLock.lock()
        let held = hold.rawValue
        holdLock.unlock()
        logLock.lock()
        defer { logLock.unlock() }
        guard let log = log else { return }
        let line = "\(stats.timestamp), \(state.level.rawValue), \(state.code), \(stats.tracked), \(stats.established), \(stats.mappable), \(stats.turnRate), \(stats.flow), \(stats.brightness), \(took), \(held), \(collected), \(odometry)\n"
        log.write(Data(line.utf8))
    }
}

/// Label with room around the text.
final class BannerLabel: UILabel {
    private let insets = UIEdgeInsets(top: 8, left: 14, bottom: 8, right: 14)

    override func drawText(in rect: CGRect) {
        super.drawText(in: rect.inset(by: insets))
    }

    override var intrinsicContentSize: CGSize {
        let size = super.intrinsicContentSize
        return CGSize(width: size.width + insets.left + insets.right, height: size.height + insets.top + insets.bottom)
    }
}

/// A view that lets touches through to what is behind it, except on its subviews that take touches.
final class PassThroughView: UIView {
    override func hitTest(_ point: CGPoint, with event: UIEvent?) -> UIView? {
        let hit = super.hitTest(point, with: event)
        return hit === self ? nil : hit
    }
}
