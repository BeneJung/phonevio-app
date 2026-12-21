//
//  LiveGuidance.swift
//  PhoneVIO live guidance
//
//  Connects the live tracker and the guidance rules to the recording screen: feeds them
//  camera frames and gyro samples, shows one message at the top of the picture (`showMessage`),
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
import CoreVideo
import simd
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

/// The tracked-point dots' size (a factor on 2.5 pt for map points, 1.75 pt for the others)
/// and whether a new dot fades in (0.2 s) or shows at once; a lost one always goes at once.
/// Settings to compare the two (21 Dec 2026).
let DotSizeUserDefaultsKey = "DotSize"
let DotFadeInUserDefaultsKey = "DotFadeIn"
var dotSize: Double { UserDefaults.standard.object(forKey: DotSizeUserDefaultsKey) as? Double ?? 0.65 }
var dotsFadeIn: Bool { UserDefaults.standard.bool(forKey: DotFadeInUserDefaultsKey) }
/// A point is drawn once the tracker has followed it in this many frames in a row (drawing
/// only: points that come and go at once do not flicker on the screen; 21 Dec 2026).
let DotMinFramesUserDefaultsKey = "DotMinFrames"
var dotsMinFrames: Int { UserDefaults.standard.object(forKey: DotMinFramesUserDefaultsKey) as? Int ?? 3 }
/// Whether the dots are moved with the gyro between two tracker results (Oscar's smoothing).
let DotGyroUserDefaultsKey = "DotGyro"
var dotsFollowGyro: Bool { UserDefaults.standard.object(forKey: DotGyroUserDefaultsKey) as? Bool ?? true }

/// The points the tracker follows right now, drawn where they are in the camera picture:
/// green when they have a place in the map, small and white while they have none yet (before
/// the recording, and until the camera has moved enough for them). Lies exactly over the
/// picture and takes no touches.
final class MapPointsView: UIView {
    private let dots = CAShapeLayer()      // in the map
    private let pending = CAShapeLayer()   // tracked, not in the map
    private var places: [CGPoint] = []
    private var tracked: [CGPoint] = []
    private var placeIDs: [Int] = []
    private var trackedIDs: [Int] = []
    // Fading in: the same two layers at three lower opacities, and when each dot was first shown.
    private static let fadeSteps: [Float] = [0.25, 0.5, 0.75]
    private static let fadeSeconds: CFTimeInterval = 0.2
    private var fadingDots: [CAShapeLayer] = []
    private var fadingPending: [CAShapeLayer] = []
    private var firstShown: [Int: CFTimeInterval] = [:]
    /// How the system has turned the screen, which turns the camera picture (CameraRenderer):
    /// the dots are turned the same way. (Until 21 Dec 2026 always as on a portrait screen, so
    /// on a screen turned sideways they lay crosswise to the picture and moved the wrong way.)
    var screenOrientation: UIInterfaceOrientation = .portrait {
        didSet { if screenOrientation != oldValue { redraw() } }
    }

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
        for step in MapPointsView.fadeSteps {
            for (list, model) in [(0, pending), (1, dots)] {
                let l = CAShapeLayer()
                l.fillColor = model.fillColor; l.strokeColor = model.strokeColor; l.lineWidth = model.lineWidth
                l.opacity = step
                layer.addSublayer(l)
                if list == 0 { fadingPending.append(l) } else { fadingDots.append(l) }
            }
        }
    }

    required init?(coder: NSCoder) { fatalError("not used") }

    /// Positions in the camera image, each coordinate from 0 to 1 (x along the image's rows
    /// as the sensor stores them, y down its columns). `places`: points of the map;
    /// `tracked`: the other tracked points.
    /// `placeIDs`, `trackedIDs`: the tracker's ids of the same points, for fading in (empty: no fading).
    func show(_ places: [CGPoint], tracked: [CGPoint] = [], placeIDs: [Int] = [], trackedIDs: [Int] = []) {
        if places.isEmpty && tracked.isEmpty && self.places.isEmpty && self.tracked.isEmpty { return }
        self.places = places
        self.tracked = tracked
        self.placeIDs = placeIDs.count == places.count ? placeIDs : []
        self.trackedIDs = trackedIDs.count == tracked.count ? trackedIDs : []
        redraw()
    }

    override func layoutSubviews() {
        super.layoutSubviews()
        redraw()
    }

    private func path(_ points: [CGPoint], radius r: CGFloat) -> CGPath {
        // The image as the sensor stores it is the picture of a screen turned to landscapeRight;
        // the picture fills this view in its own shape (no part cut off), so only a turn is left.
        let o = screenOrientation
        let path = CGMutablePath()
        for p in points {
            let u: CGPoint
            switch o {
            case .landscapeRight: u = p
            case .landscapeLeft: u = CGPoint(x: 1 - p.x, y: 1 - p.y)
            case .portraitUpsideDown: u = CGPoint(x: p.y, y: 1 - p.x)
            default: u = CGPoint(x: 1 - p.y, y: p.x)   // portrait: the image's x runs down the screen, its y from right to left
            }
            let x = u.x * bounds.width, y = u.y * bounds.height
            path.addEllipse(in: CGRect(x: x - r, y: y - r, width: 2 * r, height: 2 * r))
        }
        return path
    }

    private func redraw() {
        CATransaction.begin()
        CATransaction.setDisableActions(true)
        let k = CGFloat(dotSize)
        let fade = dotsFadeIn
        let now = CACurrentMediaTime()
        // Each dot's step: 0 to 2 while fading in, 3 shown fully. A lost dot is forgotten at once.
        var seenNow: [Int: CFTimeInterval] = [:]
        func split(_ points: [CGPoint], _ ids: [Int]) -> [[CGPoint]] {
            var out = [[CGPoint]](repeating: [], count: MapPointsView.fadeSteps.count + 1)
            guard fade, ids.count == points.count else { out[out.count - 1] = points; return out }
            for (p, id) in zip(points, ids) {
                let first = firstShown[id] ?? now
                seenNow[id] = first
                let u = (now - first) / MapPointsView.fadeSeconds
                out[min(Int(u * Double(out.count - 1)), out.count - 1)].append(p)
            }
            return out
        }
        let d = split(places, placeIDs), q = split(tracked, trackedIDs)
        firstShown = seenNow
        for l in [dots, pending] + fadingDots + fadingPending { l.frame = bounds }
        dots.path = path(d[d.count - 1], radius: 2.5 * k)
        pending.path = path(q[q.count - 1], radius: 1.75 * k)
        for i in 0..<MapPointsView.fadeSteps.count {
            fadingDots[i].path = path(d[i], radius: 2.5 * k)
            fadingPending[i].path = path(q[i], radius: 1.75 * k)
        }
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
    // Always visible while hints are on: how much the odometry has to hold on to right now.
    // It lets the person see the reserve shrink before any message is due.
    private let meter = UIProgressView(progressViewStyle: .bar)
    private let meterFull: Float = 120  // mappable points shown as a full bar (twice the warning level)
    // Below this mean image value (0-255) only points that have been seen to move with the
    // scene are drawn: in a dark picture many sit on the sensor's own pattern (LiveTracker,
    // `stuckBelow`). Drawing only; the odometry gets every point (docs/OWN_VIO.md, "The size
    // in the dark": dropping them made the path worse). Tracking was patchy at 30-40.
    private let dimBelow: Float = 40
    private let toggle = GlassToggleButton(type: .system)
    private var recording = false          // main thread only
    private let overlay = PassThroughView()  // holds messages, meter and map; turned as a whole
    // The screen's one message, at the top of the picture (11 Dec 2026): never two at once.
    // What it says is chosen in `showMessage`, by priority.
    private let message = BannerLabel()
    private var alert = GuidanceState()       // what the rules or a lost map say now (main thread)
    private var status: (text: String, kind: BannerLabel.Kind)?   // ready / scale: what the state is
    private var statusSince: CFTimeInterval = 0   // when `status` last changed
    private var statusForSeconds: CFTimeInterval?  // a status that goes again after a while (nil: stays)
    // The odometry of the current recording. Frames reach it on `queue`, the IMU from the
    // motion thread; `liveLock` guards the variable itself.
    private var live: LiveOdometry?
    private let liveLock = NSLock()
    private let fitQueue = DispatchQueue(label: "scaleFitQueue", qos: .utility)
    private let map = MapView()
    private let mapPoints = MapPointsView()
    // The dots between two pictures of the tracker (17 Dec 2026). The tracker gives new
    // positions only for the frames it gets to (often 10-20 a second, and late), so the dots
    // stepped. In between, each shown frame moves them by the rotation the gyro measured since
    // their frame (x' = K R^T K^-1 x, rotation only): on a recording this halved the distance
    // to where the points really were three frames later (11 to 6 px median). Drawing only.
    private var dotAge: [Int: Int] = [:]   // tracker frames in a row each point was followed; on `queue`
    private var dotsBase: (t: Double, seen: [CGPoint], other: [CGPoint], seenIDs: [Int], otherIDs: [Int])?   // main thread only
    private var dotGyro: [(t: Double, w: SIMD3<Double>)] = []   // camera axes, rad/s; under dotGyroLock
    private let dotGyroLock = NSLock()
    private var mapLarge = false
    private var mapConstraints: [NSLayoutConstraint] = []
    /// The setting button.
    var settingButton: UIView { toggle }

    /// Puts a button of the screen over the hints switch, in the picture's lower right corner,
    /// so that it turns with the picture as the switch does.
    /// The dots' size, set live on the recording screen (21 Dec 2026): a slider left of the
    /// switches, right of the small map, turned with the picture.
    private let sizeSlider = UISlider()

    func installSizeSlider() {
        sizeSlider.translatesAutoresizingMaskIntoConstraints = false
        sizeSlider.minimumValue = 0.3
        sizeSlider.maximumValue = 1.5
        sizeSlider.value = Float(dotSize)
        sizeSlider.minimumTrackTintColor = .systemGreen
        sizeSlider.accessibilityLabel = "Size of the tracked points"
        sizeSlider.addTarget(self, action: #selector(sizeChanged), for: .valueChanged)
        overlay.addSubview(sizeSlider)
        NSLayoutConstraint.activate([
            sizeSlider.centerYAnchor.constraint(equalTo: toggle.centerYAnchor),
            sizeSlider.trailingAnchor.constraint(equalTo: toggle.leadingAnchor, constant: -12),
            sizeSlider.leadingAnchor.constraint(greaterThanOrEqualTo: overlay.leadingAnchor, constant: 170),
            sizeSlider.widthAnchor.constraint(lessThanOrEqualToConstant: 160),
            { let c = sizeSlider.widthAnchor.constraint(equalToConstant: 160); c.priority = .defaultHigh; return c }(),
        ])
        sizeSlider.isHidden = !showsMapPoints
    }

    func showSizeSlider(_ on: Bool) { sizeSlider.isHidden = !on }

    @objc private func sizeChanged() {
        UserDefaults.standard.set(Double(sizeSlider.value), forKey: DotSizeUserDefaultsKey)
        mapPoints.setNeedsLayout()
    }

    func addAboveToggle(_ button: UIView) {
        button.translatesAutoresizingMaskIntoConstraints = false
        overlay.addSubview(button)
        NSLayoutConstraint.activate([
            button.trailingAnchor.constraint(equalTo: toggle.trailingAnchor),
            button.bottomAnchor.constraint(equalTo: toggle.topAnchor, constant: -8),
        ])
    }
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
    // Before a recording: whether the odometry has a map and finds the camera in it. A
    // recording started then has a path from its first frame. The record button waits for this.
    // Main thread only.
    private(set) var ready = false
    // Counted in pictures of the map, which the odometry gives every 0.2 s, not in frames:
    // most frames come without one, and counting those as "no map" (as the first version
    // did, 1 Dec 2026) kept the button locked for good.
    private var readyFrames = 0            // pictures of the map in a row with the camera located in it
    private var lostFrames = 0             // pictures in a row without
    private let readyAfter = 2             // 0.4 s: not on the first one that happens to fit
    private let lostAfter = 4              // 0.8 s: a short loss does not lock the button again
    private var lastShot: LiveMapSnapshot? // the newest picture of the map, for the frames between two
    private var loggedShot: LiveMapSnapshot?   // the same for the log; used on `queue` only
    /// Called on the main thread when `ready` changes.
    var onReady: ((Bool) -> Void)?
    // A loss of the map is said when it happens, with its cause and a count. It cannot be
    // said earlier: measured on 55 losses, neither the tracker's count of points nor the
    // odometry's own falls more than a tenth of a second before the map is gone
    // (docs/OWN_VIO.md, "Hints from the odometry itself"). Main thread only.
    private var wasLocated = false
    private var mapsBefore = 0
    private var losses = 0                 // in this recording
    private var lossText = ""
    private var lossUntil: CFTimeInterval = 0
    private var lastCause: (code: String, at: CFTimeInterval)?

    override init() {
        super.init()
        // Shown unless switched off.
        UserDefaults.standard.register(defaults: [GuidanceUserDefaultsKey: true])
    }

    var enabled: Bool {
        get { UserDefaults.standard.bool(forKey: GuidanceUserDefaultsKey) }
        set { UserDefaults.standard.set(newValue, forKey: GuidanceUserDefaultsKey) }
    }

    /// Adds the message, meter, map and hints switch over the picture in `view`.
    func install(in view: UIView, above anchor: UIView) {
        view.addSubview(mapPoints)
        view.addSubview(overlay)
        // What lies on the picture stays dark in light mode too: white on dark glass reads on
        // any camera image.
        overlay.overrideUserInterfaceStyle = .dark
        message.translatesAutoresizingMaskIntoConstraints = false
        message.setUp()
        overlay.addSubview(message)

        meter.translatesAutoresizingMaskIntoConstraints = false
        meter.trackTintColor = UIColor.black.withAlphaComponent(0.35)
        meter.isHidden = true
        meter.accessibilityLabel = "Tracking reserve"
        meter.isUserInteractionEnabled = false
        overlay.addSubview(meter)


        map.translatesAutoresizingMaskIntoConstraints = false
        map.isHidden = true
        map.showsLegend = true
        map.onTap = { [weak self] in self?.toggleMapSize() }
        overlay.insertSubview(map, at: 0)
        placeMap()


        toggle.setUp()
        toggle.addTarget(self, action: #selector(toggleTapped), for: .touchUpInside)
        overlay.addSubview(toggle)   // with the picture: turned with it, as the map

        NSLayoutConstraint.activate([
            meter.topAnchor.constraint(equalTo: overlay.topAnchor),
            meter.leadingAnchor.constraint(equalTo: overlay.leadingAnchor),
            meter.trailingAnchor.constraint(equalTo: overlay.trailingAnchor),
            meter.heightAnchor.constraint(equalToConstant: 6),
            message.topAnchor.constraint(greaterThanOrEqualTo: overlay.topAnchor, constant: 18),
            { let c = message.topAnchor.constraint(equalTo: overlay.topAnchor, constant: 18); c.priority = .defaultHigh; return c }(),
            message.centerXAnchor.constraint(equalTo: overlay.centerXAnchor),
            message.widthAnchor.constraint(lessThanOrEqualTo: overlay.widthAnchor, constant: -32),
            // In the lower right corner of the picture as the person holds the phone (11 Dec 2026;
            // the lower left is the map's).
            toggle.trailingAnchor.constraint(equalTo: overlay.trailingAnchor, constant: -10),
            toggle.bottomAnchor.constraint(equalTo: overlay.bottomAnchor, constant: -10),
        ])
        updateToggle()
    }

    /// Places message, meter, map and switches over `rect` (the visible camera picture, in the coordinates
    /// of the view given to `install`), with their top where the person sees the top.
    func layout(over rect: CGRect, whole: CGRect, orientation: HoldOrientation, screen: UIInterfaceOrientation = .portrait) {
        mapPoints.frame = whole   // the whole camera picture, also where it reaches past the screen
        mapPoints.screenOrientation = screen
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

    /// Small in the lower left corner of the picture (right in the corner), or over all of it; a tap changes it at once
    /// (turning and zooming are swipes and pinches, so a tap can mean only this).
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
                map.bottomAnchor.constraint(equalTo: overlay.bottomAnchor, constant: -10),
                map.widthAnchor.constraint(equalToConstant: 150),
                map.heightAnchor.constraint(equalToConstant: 150),
            ]
        }
        NSLayoutConstraint.activate(mapConstraints)
        map.large = mapLarge
    }

    private func toggleMapSize() {
        mapLarge = !mapLarge
        if !mapLarge { map.resetView() }   // small, it shows the standard view again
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
            alert = GuidanceState()
            if recording { setStatus(nil) }
            showMessage()
            meter.isHidden = true
            // The tracker goes on: the odometry builds its map on it, also before the recording.
            if !recording { queue.async { self.monitor.reset() } }
        }
    }

    private func updateToggle() {
        // An "i": filled while the hints are shown, an outline while not, faint where they cannot be
        // given. (A lamp until 11 Dec 2026, which read as a torch.)
        toggle.show(on: enabled && !tooSlow, symbol: "info.circle", onSymbol: "info.circle.fill")
        toggle.alpha = tooSlow ? 0.5 : 1
        toggle.accessibilityLabel = tooSlow ? "Recording hints are not available" : enabled ? "Recording hints are on" : "Recording hints are off"
    }

    func add(gyro data: CMGyroData) {
        // The iPhone's back camera: x along -y of the device, y along -x, z along -z (as LiveTracker.addGyro).
        let r = data.rotationRate
        dotGyroLock.lock()
        dotGyro.append((data.timestamp, SIMD3<Double>(-r.y, -r.x, -r.z)))
        if dotGyro.count > 400 { dotGyro.removeFirst(dotGyro.count - 200) }
        dotGyroLock.unlock()
        tracker.addGyro(timestamp: data.timestamp, x: data.rotationRate.x, y: data.rotationRate.y, z: data.rotationRate.z)
        currentLive?.addGyro(t: data.timestamp, x: data.rotationRate.x, y: data.rotationRate.y, z: data.rotationRate.z)
    }

    /// Call for every camera frame, on the main thread. Frames are skipped while the
    /// previous one is still being worked on, so the camera view never waits for this.
    func add(frame: CameraFrame) {
        if dotsFollowGyro { moveDots(to: frame) }
        // Always: the odometry runs from the moment the screen opens, hints on or off.
        guard frame.timestamp - lastProcessed >= frameSpacing else { return }
        busyLock.lock()
        let stillBusy = busy
        busyLock.unlock()
        if stillBusy {
            Markers.live.emitEvent("frame dropped")   // the one before is still being worked on
            return
        }
        let buffer = frame.image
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
        let K = frame.intrinsics
        let s = Float(1) / Float(factor)
        // The principal point at working resolution, where the pixels read lie (as the pass,
        // `TrackingLane.take`); before 4 Dec 2026 the tracker had cx * s (0.33 working pixels off
        // at 240 rows) and the odometry 0.08 off.
        let half = 0.5 * (1 - s) + GrayImage.sampleShift(factor: factor) * s
        let t = frame.timestamp
        // How long the camera exposed this picture: with the turn rate and the focal length it
        // gives the smear in pixels, the one number that joins light and motion. ARKit always
        // gives it; the camera alone may not know it for a picture (nil: an empty cell, never 0).
        let exposure = frame.exposureDuration
        busyLock.lock()
        busy = true
        busyLock.unlock()
        lastProcessed = t
        queue.async {
            let started = CACurrentMediaTime()
            let stats = Markers.interval("live tracker", in: Markers.live) {
                self.tracker.process(image: image, timestamp: t, fx: K.columns.0.x * s, fy: K.columns.1.y * s,
                                     cx: K.columns.2.x * s - half, cy: K.columns.2.y * s - half)
            }
            if let since = self.currentLive?.keptSince { self.monitor.forget(before: since) }
            let state = self.monitor.update(stats)
            let collected = self.monitor.collected
            let enough = self.monitor.config.enoughAfter
            let took = CACurrentMediaTime() - started
            // The odometry takes the same points. A block of `factor` pixels became one:
            // the centre of working pixel x is at (x + 0.5) * factor - 0.5 of the frame (less
            // half a pixel for an even factor, `sampleShift`), and the principal point moves alike.
            var shot: LiveMapSnapshot?
            if let live = self.currentLive {
                shot = Markers.interval("live odometry", in: Markers.live) {
                    live.addFrame(t: t, tracks: self.tracker.tracks, fx: K.columns.0.x * s, fy: K.columns.1.y * s,
                                  cx: K.columns.2.x * s - half, cy: K.columns.2.y * s - half, rows: image.height)
                }
            }
            // The tracked points of this frame for the camera picture, split into those with
            // a place in the map and the rest. Before the recording there is no map: all are
            // the rest.
            var seen: [CGPoint] = [], other: [CGPoint] = []
            var seenIDs: [Int] = [], otherIDs: [Int] = []
            let drawPoints = showsMapPoints
            if drawPoints {
                let tracks = self.tracker.tracks
                // In a dim picture only points seen to move with the scene (Peter Lehmann, 17 Dec 2026).
                let checks = stats.brightness < self.dimBelow ? self.tracker.trackChecks : nil
                let inMap = self.currentLive?.inMap(tracks.map { $0.id }) ?? [Bool](repeating: false, count: tracks.count)
                let w = CGFloat(image.width), h = CGFloat(image.height)
                var age: [Int: Int] = [:]
                for track in tracks { age[track.id] = (self.dotAge[track.id] ?? 0) + 1 }
                self.dotAge = age
                let least = dotsMinFrames
                for (i, track) in tracks.enumerated() {
                    if let checks = checks, checks[i] != true { continue }
                    if age[track.id, default: 0] < least { continue }
                    let place = CGPoint(x: (CGFloat(track.x) + 0.5) / w, y: (CGFloat(track.y) + 0.5) / h)
                    if inMap[i] { seen.append(place); seenIDs.append(track.id) } else { other.append(place); otherIDs.append(track.id) }
                }
            }
            let tookAll = CACurrentMediaTime() - started
            if let shot = shot { self.loggedShot = shot }
            self.write(stats, state, took, collected, tookAll - took, self.loggedShot, exposure, dots: (seen.count, other.count))
            self.busyLock.lock()
            self.busy = false
            self.busyLock.unlock()
            DispatchQueue.main.async {
                if let shot = shot { self.map.show(shot) }
                self.dotsBase = drawPoints ? (t, seen, other, seenIDs, otherIDs) : nil
                if drawPoints && dotsFollowGyro, let shown = self.lastShownFrame { self.moveDots(to: shown) } else { self.mapPoints.show(seen, tracked: other, placeIDs: seenIDs, trackedIDs: otherIDs) }
                self.slowFrames = took > self.slowLimit ? self.slowFrames + 1 : 0
                if self.slowFrames >= 30 && !self.tooSlow {
                    self.tooSlow = true
                    self.updateToggle()
                }
                let loss = self.noteLoss(shot, state)
                if self.enabled {
                    self.alert = self.tooSlow ? GuidanceState() : (loss ?? state)
                    // The reserve: what the odometry itself has to hold on to, the fewest
                    // points that fitted a position since the last look. Before there is a
                    // map, the tracker's count of points that could go into one.
                    if let shot = shot { self.lastShot = shot }
                    if let shot = self.lastShot, shot.hasMap, !self.tooSlow {
                        let least = shot.located ? shot.fittingLeast : 0
                        self.showMeter(least, least < 20 ? .error : least < 40 ? .warning : .ok, stats)
                    } else {
                        self.showMeter(self.tooSlow ? nil : stats.mappable, state.level, stats)
                    }
                    self.showProgress(self.tooSlow ? nil : collected, enough)
                }
                self.updateReady(shot)
                self.showMessage()
            }
        }
    }

    /// Notes when the map is lost and when a new one starts, and gives what to say about it
    /// for the next seconds (nil: nothing). `state` is what the monitor says of the same frame:
    /// its last warning names the cause.
    private func noteLoss(_ shot: LiveMapSnapshot?, _ state: GuidanceState) -> GuidanceState? {
        let now = CACurrentMediaTime()
        if state.level != .ok { lastCause = (state.code, now) }
        if let shot = shot {
            if wasLocated && !shot.located && shot.hasMap {
                if recording { losses += 1 }
                // Why, from the rules' last warning, and what to do; else what always helps.
                let cause = lastCause.flatMap { now - $0.at < 2 ? $0.code : nil } ?? ""
                lossText = "Map lost: " + (LiveGuidance.lostTexts.first { cause.contains($0.key) }?.text
                                          ?? "move sideways slowly to start a new one.")
                lossUntil = now + 3
            } else if shot.maps > mapsBefore && mapsBefore >= 1 && shot.located {
                lossText = "New map started."
                    + (recording && losses > 0 ? " Lost \(losses) time\(losses == 1 ? "" : "s") so far." : "")
                lossUntil = now + 2.5
            }
            wasLocated = shot.located
            mapsBefore = shot.maps
        }
        return now < lossUntil ? GuidanceState(level: wasLocated ? .warning : .error, code: "map_lost", message: lossText) : nil
    }

    private var lastShownFrame: CameraFrame?   // main thread only

    /// Draws the tracker's last dots where they are in `frame`: moved by the camera's rotation
    /// since their own frame. Main thread.
    private func moveDots(to frame: CameraFrame) {
        lastShownFrame = frame
        guard let base = dotsBase else { return }
        let dt = frame.timestamp - base.t
        guard dt > 0.001, dt < 0.3 else {   // the same frame, or too long ago to trust the gyro alone
            if abs(dt) <= 0.001 { mapPoints.show(base.seen, tracked: base.other, placeIDs: base.seenIDs, trackedIDs: base.otherIDs) }
            return
        }
        // The camera's turn from base.t to frame.timestamp, in its own axes (rate at each step's middle).
        dotGyroLock.lock()
        let samples = dotGyro
        dotGyroLock.unlock()
        guard samples.count >= 2, samples.first!.t <= base.t, samples.last!.t >= frame.timestamp - 0.02 else { return }
        var R = matrix_identity_double3x3
        let steps = 6
        var i = 0
        for k in 0..<steps {
            let mid = base.t + (Double(k) + 0.5) / Double(steps) * dt
            while i + 2 < samples.count && samples[i + 1].t <= mid { i += 1 }
            let a = samples[i], b = samples[i + 1]
            let u = b.t > a.t ? min(max((mid - a.t) / (b.t - a.t), 0), 1) : 0
            let w = a.w + u * (b.w - a.w)
            let th = w * (dt / Double(steps))
            let angle = simd_length(th)
            if angle > 1e-12 { R = R * simd_double3x3(simd_quatd(angle: angle, axis: th / angle)) }
        }
        let Rt = R.transpose   // a fixed point's ray turns against the camera
        let K = frame.intrinsics
        let fx = Double(K.columns.0.x), fy = Double(K.columns.1.y), cx = Double(K.columns.2.x), cy = Double(K.columns.2.y)
        let W = Double(CVPixelBufferGetWidth(frame.image)), H = Double(CVPixelBufferGetHeight(frame.image))
        func move(_ p: CGPoint) -> CGPoint {
            let ray = SIMD3<Double>((Double(p.x) * W - cx) / fx, (Double(p.y) * H - cy) / fy, 1)
            let q = Rt * ray
            guard q.z > 1e-6 else { return p }
            return CGPoint(x: (fx * q.x / q.z + cx) / W, y: (fy * q.y / q.z + cy) / H)
        }
        mapPoints.show(base.seen.map(move), tracked: base.other.map(move), placeIDs: base.seenIDs, trackedIDs: base.otherIDs)
    }

    private func showMeter(_ mappable: Int?, _ level: GuidanceLevel, _ stats: LiveTrackerStats) {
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


    /// Before a recording, hints on or off: says whether the recording can start.
    private func updateReady(_ shot: LiveMapSnapshot?) {
        guard !recording else { return }
        // Where the tracker cannot keep up nothing can be judged, and nothing is held back.
        // Otherwise only a new picture of the map says anything; the frames between two say nothing.
        if let shot = shot {
            if shot.hasMap && shot.located { readyFrames += 1; lostFrames = 0 } else { lostFrames += 1; readyFrames = 0 }
        } else if !tooSlow && status != nil {
            return   // nothing new to say, and what was said last still stands
        }
        let now = ready ? lostFrames < lostAfter : (tooSlow || readyFrames >= readyAfter)
        if now != ready {
            ready = now
            onReady?(now)
        }
        if tooSlow {
            setStatus(nil)
        } else if ready {
            setStatus(("Ready to record", .ok), for: 3)
        } else {
            setStatus(("Move sideways slowly to start the map.", .info))
        }
    }

    /// While recording, so that stopping too early is a choice made knowingly: until enough is
    /// in, how many more seconds of motion the scale needs; then once that it is there.
    private func showProgress(_ collected: Double?, _ enough: Double) {
        guard recording else { return }
        guard let collected = collected else {
            setStatus(nil)
            return
        }
        if collected >= enough {
            setStatus(("Scale ready", .ok), for: 3)
        } else {
            setStatus(("Keep moving: \(Int((enough - collected).rounded(.up))) s more for the scale", .info))
        }
    }

    /// Sets what the state is; `seconds`: shown that long, then nothing (until it changes).
    private func setStatus(_ new: (text: String, kind: BannerLabel.Kind)?, for seconds: CFTimeInterval? = nil) {
        if new?.text == status?.text { return }
        status = new
        statusSince = CACurrentMediaTime()
        statusForSeconds = seconds
    }

    /// The screen's one message, by priority: what went wrong now (a lost map, then the rules'
    /// error, then their warning: `alert`), else the state (ready to record, the scale: `status`).
    /// Wording: `rulesTexts`. Without hints nothing is shown (18 Dec 2026; until then the state
    /// before a recording was).
    private func showMessage() {
        var text: String?
        var kind = BannerLabel.Kind.info
        if enabled && !tooSlow && alert.level != .ok {
            text = alert.code == "map_lost" ? alert.message : (LiveGuidance.rulesTexts[alert.code] ?? alert.message)
            kind = alert.level == .error ? .error : .warning
        } else if let status = status,
                  enabled,
                  statusForSeconds.map({ CACurrentMediaTime() - statusSince < $0 }) ?? true {
            text = status.text
            kind = status.kind
        }
        guard let shown = text else {
            message.isHidden = true
            message.text = nil
            return
        }
        message.kind = kind
        if message.text != shown {
            message.text = shown
            if kind == .warning || kind == .error {
                UIAccessibility.post(notification: .announcement, argument: shown)
            }
        }
        message.isHidden = false
    }

    /// The messages of the rules (GuidanceMonitor's codes) in the screen's words: what is wrong,
    /// then what to do. One wording for each cause, also when the map is lost through it.
    static let rulesTexts: [String: String] = [
        "warn_turn": "Turning fast: turn more slowly.",
        "warn_plain": "Few details: keep objects or edges in view.",
        "warn_spot": "Only turning: move the phone sideways too.",
        "warn_dark": "Too dark: find more light.",
        "lost_turn": "Tracking lost: turned too fast. Move sideways slowly.",
        "lost_plain": "Tracking lost: few details. Aim at objects or edges.",
        "lost_spot": "Tracking lost: only turned. Move sideways slowly.",
        "lost_dark": "Tracking lost: too dark. Find more light.",
    ]
    /// Why the map was lost (a part of the rules' code) and what to do, after "Map lost: ".
    static let lostTexts: [(key: String, text: String)] = [
        ("turn", "turned too fast. Move sideways slowly."),
        ("dark", "too dark. Find more light."),
        ("plain", "few details. Aim at objects or edges."),
        ("spot", "only turned. Move sideways slowly."),
    ]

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

    /// Prepares the screen when it opens: the tracker and the odometry run from now on, so that
    /// the map and the scale are there when the recording starts, and what the map was built
    /// from goes into it (PrerollRecorder). The map is shown only with the recording, and then
    /// only the points seen during it (`LiveOdometry.snapshot`). Main thread.
    func startWarmup() {
        let new = makeLive()
        map.reset()
        map.isHidden = true
        ready = false
        readyFrames = 0
        lostFrames = 0
        wasLocated = false
        mapsBefore = 0
        lossUntil = 0
        alert = GuidanceState()
        setStatus(nil)
        lastShot = nil
        onReady?(false)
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
        let header = "timestamp, level, code, tracked, established, mappable, turn_rate, flow, brightness, seconds, orientation, collected_s, odometry_s, fitting, fitting_least, maps, exposure_s, dots_map, dots_other\n"
        FileManager.default.createFile(atPath: url.path, contents: Data(header.utf8), attributes: nil)
        logLock.lock()
        log = try? FileHandle(forWritingTo: url)
        log?.seekToEndOfFile()
        logLock.unlock()
        recording = true
        losses = 0
        setStatus(nil)   // "Ready to record" has done its part; the scale's progress follows if hints are on
        showMessage()
        // The odometry goes on from before the recording; the map is shown from now on, with
        // only the points the recording sees (its path starts here).
        let fresh = makeLive()
        map.reset()
        map.isHidden = false
        queue.async {
            self.monitor.reset()   // the seconds for the scale count from the recording's start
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
        dotsBase = nil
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
        alert = GuidanceState()
        setStatus(nil)
        showMessage()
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
                       _ odometry: Double, _ shot: LiveMapSnapshot?, _ exposure: Double?, dots: (map: Int, other: Int)) {
        holdLock.lock()
        let held = hold.rawValue
        holdLock.unlock()
        logLock.lock()
        defer { logLock.unlock() }
        guard let log = log else { return }
        let exposureCell = exposure.map { "\($0)" } ?? ""
        let line = "\(stats.timestamp), \(state.level.rawValue), \(state.code), \(stats.tracked), \(stats.established), \(stats.mappable), \(stats.turnRate), \(stats.flow), \(stats.brightness), \(took), \(held), \(collected), \(odometry), \(shot?.fitting ?? 0), \(shot?.fittingLeast ?? 0), \(shot?.maps ?? 0), \(exposureCell), \(dots.map), \(dots.other)\n"
        log.write(Data(line.utf8))
    }
}

/// Label with room around the text.
/// A message over the camera picture: the one look all of the screen's messages share.
final class BannerLabel: UILabel {
    enum Kind { case info, ok, warning, error }
    private let insets = UIEdgeInsets(top: 8, left: 14, bottom: 8, right: 14)

    var kind = Kind.info {
        didSet {
            switch kind {
            case .info: backgroundColor = UIColor.appGlass; textColor = TextTone.onDark.uiColor
            case .ok: backgroundColor = UIColor.systemGreen.withAlphaComponent(0.85); textColor = TextTone.onDark.uiColor
            case .warning: backgroundColor = .systemYellow; textColor = .black   // black reads on yellow
            case .error: backgroundColor = .systemRed; textColor = TextTone.onDark.uiColor
            }
        }
    }

    func setUp() {
        isHidden = true
        numberOfLines = 0
        textAlignment = .center
        font = TextStyle.message.uiFont
        layer.cornerRadius = 12
        layer.masksToBounds = true
        isAccessibilityElement = true
        kind = .info
    }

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
