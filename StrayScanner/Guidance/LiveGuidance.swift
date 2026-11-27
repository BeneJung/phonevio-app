//
//  LiveGuidance.swift
//  phone2vio live guidance
//
//  Connects the live tracker and the guidance rules to the recording screen: feeds them
//  camera frames and gyro samples, shows a banner (yellow for a warning, red for an error),
//  offers the on/off setting and writes what was shown into the recording.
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

final class LiveGuidance: NSObject {
    private let tracker = LiveTracker()
    private let monitor = GuidanceMonitor()
    private let queue = DispatchQueue(label: "guidanceQueue", qos: .userInitiated)
    private var busy = false               // main thread only
    private var lastProcessed: Double = 0  // main thread only
    private let banner = BannerLabel()
    // Always visible while hints are on: how much the odometry has to hold on to right now.
    // It lets the person see the reserve shrink before any message is due.
    private let meter = UIProgressView(progressViewStyle: .bar)
    private let meterFull: Float = 120  // mappable points shown as a full bar (twice the warning level)
    private let toggle = UIButton(type: .system)
    private let overlay = UIView()  // holds banner and meter; turned as a whole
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
        overlay.isUserInteractionEnabled = false
        view.addSubview(overlay)
        overlay.addSubview(banner)

        meter.translatesAutoresizingMaskIntoConstraints = false
        meter.trackTintColor = UIColor.black.withAlphaComponent(0.35)
        meter.isHidden = true
        meter.accessibilityLabel = "Tracking reserve"
        overlay.addSubview(meter)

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
            toggle.leadingAnchor.constraint(equalTo: anchor.leadingAnchor),
            toggle.bottomAnchor.constraint(equalTo: anchor.topAnchor, constant: -17),
        ])
        updateToggle()
    }

    /// Places banner and meter over `rect` (the visible camera picture, in the coordinates
    /// of the view given to `install`), with their top where the person sees the top.
    func layout(over rect: CGRect, orientation: HoldOrientation) {
        let turned = orientation != .portrait
        overlay.transform = .identity
        overlay.bounds = CGRect(x: 0, y: 0, width: turned ? rect.height : rect.width,
                                height: turned ? rect.width : rect.height)
        overlay.center = CGPoint(x: rect.midX, y: rect.midY)
        overlay.transform = CGAffineTransform(rotationAngle: orientation.angle)
        overlay.layoutIfNeeded()
    }

    /// Call for every accelerometer sample (in g, device axes), from any thread.
    func add(accelerometer data: CMAccelerometerData) {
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
            queue.async {
                self.tracker.reset()
                self.monitor.reset()
            }
        }
    }

    private func updateToggle() {
        toggle.setTitle(tooSlow ? "Hints n/a" : (enabled ? "Hints on" : "Hints off"), for: .normal)
        toggle.accessibilityLabel = enabled ? "Recording hints are on" : "Recording hints are off"
    }

    func add(gyro data: CMGyroData) {
        tracker.addGyro(timestamp: data.timestamp, x: data.rotationRate.x, y: data.rotationRate.y, z: data.rotationRate.z)
    }

    /// Call for every camera frame, on the main thread. Frames are skipped while the
    /// previous one is still being worked on, so the camera view never waits for this.
    func add(frame: ARFrame) {
        guard enabled, !busy, frame.timestamp - lastProcessed >= frameSpacing else { return }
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
        busy = true
        lastProcessed = t
        queue.async {
            let started = CACurrentMediaTime()
            let stats = self.tracker.process(image: image, timestamp: t, fx: K.columns.0.x * s, fy: K.columns.1.y * s,
                                             cx: K.columns.2.x * s, cy: K.columns.2.y * s)
            let state = self.monitor.update(stats)
            let took = CACurrentMediaTime() - started
            self.write(stats, state, took)
            DispatchQueue.main.async {
                self.busy = false
                self.slowFrames = took > self.slowLimit ? self.slowFrames + 1 : 0
                if self.slowFrames >= 30 && !self.tooSlow {
                    self.tooSlow = true
                    self.updateToggle()
                }
                if self.enabled {
                    self.show(self.tooSlow ? GuidanceState() : state)
                    self.showMeter(self.tooSlow ? nil : stats.mappable, state.level)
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

    // MARK: - Log in the recording

    /// Starts guidance.csv in the folder of a recording: one line per frame looked at, so
    /// the rules can be compared with what the offline odometry did on the same recording.
    func startLog(in directory: URL) {
        let url = directory.appendingPathComponent("guidance.csv")
        let header = "timestamp, level, code, tracked, established, mappable, turn_rate, flow, brightness, seconds, orientation\n"
        FileManager.default.createFile(atPath: url.path, contents: Data(header.utf8), attributes: nil)
        logLock.lock()
        log = try? FileHandle(forWritingTo: url)
        log?.seekToEndOfFile()
        logLock.unlock()
    }

    func stopLog() {
        logLock.lock()
        try? log?.close()
        log = nil
        logLock.unlock()
    }

    private func write(_ stats: LiveTrackerStats, _ state: GuidanceState, _ took: Double) {
        holdLock.lock()
        let held = hold.rawValue
        holdLock.unlock()
        logLock.lock()
        defer { logLock.unlock() }
        guard let log = log else { return }
        let line = "\(stats.timestamp), \(state.level.rawValue), \(state.code), \(stats.tracked), \(stats.established), \(stats.mappable), \(stats.turnRate), \(stats.flow), \(stats.brightness), \(took), \(held)\n"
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
