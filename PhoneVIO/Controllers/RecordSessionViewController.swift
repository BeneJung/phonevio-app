//
//  RecordSessionViewController.swift
//  Stray Scanner
//
//  Created by Kenneth Blomqvist on 11/28/20.
//  Copyright © 2020 Stray Robots. All rights reserved.
//

import Foundation
import UIKit
import SwiftUI
import Metal
import CoreData
import CoreMotion

/// Whether the depth of the LiDAR scanner is recorded on phones that have one. Off unless
/// switched on: neither odometry uses it, and a recording is the same on every iPhone.
let LidarDepthUserDefaultsKey: String = "RecordLidarDepth"
/// Depth as packed millimetres (depth/NNNNNN.d16z, DepthFile) instead of 16-bit PNG. Off unless
/// switched on: the values are the same, the files larger and quicker to write.
let CompressedDepthUserDefaultsKey: String = "RecordDepthCompressed"

class MetalView : UIView {
    override class var layerClass: AnyClass {
        get {
            return CAMetalLayer.self
        }
    }
    override var layer: CAMetalLayer {
        return super.layer as! CAMetalLayer
    }
}

class RecordSessionViewController : UIViewController, FrameSourceDelegate {
    private var unsupported: Bool = false
    private var hasDepth: Bool = false
    // Where the camera's frames come from (FrameSource.swift): ARKit, as always, or the camera
    // alone (5 Dec 2026), as chosen in the settings when the screen appears.
    private var source: FrameSource?
    private var failureShown = false
    private let motionManager = CMMotionManager()
    private var renderer: CameraRenderer?
    private var updateLabelTimer: Timer?
    private var startedRecording: Date?
    private var dataContext: NSManagedObjectContext!
    private var datasetEncoder: DatasetEncoder?
    private let imuOperationQueue = OperationQueue()
    private let guidance = LiveGuidance()
    // Camera and IMU from before the recording, for the pass over the finished recording:
    // the live odometry starts when this screen opens, and that pass must not have less.
    private let preroll = PrerollRecorder()
    // Computing during the recording (settings): our own method and ORB-SLAM3 following it, read
    // at the record button (DuringRecording.swift, `DuringRecordingTracker`; OrbSlamPass.swift,
    // `DuringRecordingOrbSlam`), and the camera's pictures for them.
    private var during: [DuringWork] = []
    private let cameraTap = CameraFrameTap()
    private var lastFrameTime: Double = 0   // time stamp of the last camera frame (main thread)
    private var hold: HoldOrientation = .portrait
    // The screen turns with the phone (4 Dec 2026; before, it stayed in portrait). A window
    // taller than wide has the controls below the picture, as laid out in the xib; a wider one
    // has them in a column beside it. Each arrangement is a set of constraints, switched by
    // the window's shape (not by orientation: on iPad and iPhone Duo the two differ).
    private var tallLayout: [NSLayoutConstraint] = []
    private var wideLayout: [NSLayoutConstraint] = []
    private var wide: Bool?
    private var stripSpacer: UIView?
    private let camera = CameraControl()
    private let viewButton = GlassToggleButton(type: .system)
    // "Back at the mark": the person starts on a marked spot and taps this each time they
    // stand on it again. Every tap is a moment at which the true position is known, the same
    // as at the start, without ARKit or anything else to compare with. Written to marks.csv.
    private let markButton = GlassButton(type: .system)
    private var marks: FileHandle?
    private var markCount = 0
    // The recording's page, put over this screen when a recording stops (Views/SessionDetail.swift).
    private var resultModel: ResultModel?
    private var resultPage: UIViewController?
    private var resultBackdrop: UIView?
    @IBOutlet private var rgbView: MetalView!
    @IBOutlet private var depthView: MetalView!
    @IBOutlet private var recordButton: RecordButton!
    @IBOutlet private var timeLabel: UILabel!
    /// The gear: the recording's settings on a sheet over the picture (in place of the fps button,
    /// 11 Dec 2026: every frame is recorded, at the camera's full rate).
    @IBOutlet weak var settingsButton: UIButton!
    var dismissFunction: Optional<() -> Void> = Optional.none
    /// Pushes the settings page over this one (NewSessionView); leaving this page pauses the camera.
    var openSettings: (() -> Void)?
    
    func setDismissFunction(_ fn: Optional<() -> Void>) {
        self.dismissFunction = fn
    }
    override func viewWillAppear(_ animated: Bool) {
        super.viewWillAppear(animated)
    }

    override func viewDidLoad() {
        guard let appDelegate = UIApplication.shared.delegate as? AppDelegate else { return }
        self.dataContext = appDelegate.persistentContainer.newBackgroundContext()
        self.renderer = CameraRenderer(rgbLayer: rgbView.layer, depthLayer: depthView.layer)

        depthView.addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(viewTapped)))
        rgbView.addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(viewTapped)))
        
        setViewProperties()
        takeOverLayout()

        recordButton.setCallback { (recording: Bool) in
            self.toggleRecording(recording)
        }
        settingsButton.useGlass(cornerRadius: 12)
        settingsButton.tintColor = .white
        settingsButton.setPreferredSymbolConfiguration(UIImage.SymbolConfiguration(pointSize: 18, weight: .medium), forImageIn: .normal)
        settingsButton.accessibilityLabel = "Recording settings"
        // As large as the two switches (GlassToggleButton's 50 x 40), not as high as the time.
        if let high = view.constraints.first(where: { $0.firstItem === settingsButton && $0.firstAttribute == .height }) {
            high.isActive = false
        }
        settingsButton.contentEdgeInsets = .zero
        NSLayoutConstraint.activate([settingsButton.widthAnchor.constraint(equalToConstant: 50),
                                     settingsButton.heightAnchor.constraint(equalToConstant: 40)])
        timeLabel.font = UIFont.monospacedDigitSystemFont(ofSize: 22, weight: .medium)
        
        imuOperationQueue.qualityOfService = .userInitiated
        // One sample at a time: accelerometer and gyro handlers share the IMU file and the
        // pairing of samples, which are not safe to use from two threads at once.
        imuOperationQueue.maxConcurrentOperationCount = 1
        guidance.install(in: self.view, above: settingsButton)
        // The button waits until the odometry has a map: the recording then has a path from its first frame.
        recordButton.ready = false
        guidance.onReady = { [weak self] ready in self?.recordButton.ready = ready }
        // The focus lock is in the settings, not here: on this screen it was switched off by
        // a stray tap, and the lens then moved through a whole recording unnoticed.
        installViewButton(above: guidance.settingButton)
        arrangeHintButtons()
        installMarkButton()
        // The time label hugs its text, so it can be turned in place.
        timeLabel.constraints.first { $0.firstAttribute == .width && $0.secondItem == nil }?.isActive = false
        guidance.onOrientation = { [weak self] orientation in
            self?.hold = orientation
            self?.applyHold(animated: true)
        }
    }

    /// Beside the record button, shown only while recording.
    private func installMarkButton() {
        markButton.translatesAutoresizingMaskIntoConstraints = false
        markButton.setImage(UIImage(systemName: "flag.fill"), for: .normal)
        markButton.tintColor = .white
        markButton.setTitleColor(.white, for: .normal)
        markButton.titleLabel?.font = UIFont.monospacedDigitSystemFont(ofSize: 15, weight: .medium)
        markButton.useGlass(cornerRadius: 12)
        markButton.contentEdgeInsets = UIEdgeInsets(top: 8, left: 12, bottom: 8, right: 12)
        markButton.accessibilityLabel = "Back at the mark"
        markButton.accessibilityHint = "Tap when you stand on the spot where the recording started"
        markButton.isHidden = true
        markButton.addTarget(self, action: #selector(markTapped), for: .touchUpInside)
        view.addSubview(markButton)
        let tall = [
            markButton.centerYAnchor.constraint(equalTo: recordButton.centerYAnchor),
            markButton.leadingAnchor.constraint(equalTo: recordButton.trailingAnchor, constant: 28),
        ]
        let wide = [
            markButton.centerYAnchor.constraint(equalTo: recordButton.centerYAnchor),
            markButton.trailingAnchor.constraint(equalTo: recordButton.leadingAnchor, constant: -16),
        ]
        tallLayout += tall
        wideLayout += wide
        if self.wide == true { NSLayoutConstraint.activate(wide) } else if self.wide == false { NSLayoutConstraint.activate(tall) }
    }

    /// The xib places the picture and the controls for a portrait screen. Kept for a tall
    /// window, except the picture, which is placed by hand (`placePicture`); a column beside
    /// the picture is added for a wide one. Call before anything else is constrained to the
    /// controls: the constraints are sorted by the views they hold.
    private func takeOverLayout() {
        let pictures: [UIView] = [depthView, rgbView]
        let strip: [UIView] = [settingsButton, timeLabel, recordButton]
        func holds(_ c: NSLayoutConstraint, _ views: [UIView]) -> Bool {
            views.contains { $0 === c.firstItem || $0 === c.secondItem }
        }
        // The spacer between picture and record button: the picture ended at its top.
        let spacer = view.constraints.first { $0.firstItem === recordButton && $0.firstAttribute == .top }?.secondItem as? UIView
        stripSpacer = spacer
        for picture in pictures {
            NSLayoutConstraint.deactivate(picture.constraints)   // the fixed 1440:1920 shape
            picture.translatesAutoresizingMaskIntoConstraints = true
        }
        var tall: [NSLayoutConstraint] = []
        for c in view.constraints {
            if holds(c, pictures) {
                c.isActive = false
                // The gear and time sat 5 below the picture, which ended at the spacer's top.
                if let item = c.firstItem as? UIView, strip.contains(item), c.firstAttribute == .top, let spacer = spacer {
                    tall.append(item.topAnchor.constraint(equalTo: spacer.topAnchor, constant: c.constant))
                }
            } else if holds(c, strip) && !(holds(c, [settingsButton]) && holds(c, [timeLabel])) {
                tall.append(c)   // where the strip lies (the gear's height follows the label's always)
            }
        }
        NSLayoutConstraint.deactivate(tall)
        let safe = view.safeAreaLayoutGuide
        var wide: [NSLayoutConstraint] = [
            recordButton.centerYAnchor.constraint(equalTo: safe.centerYAnchor),
            recordButton.trailingAnchor.constraint(equalTo: safe.trailingAnchor, constant: -24),
            timeLabel.topAnchor.constraint(equalTo: safe.topAnchor, constant: 16),
            timeLabel.centerXAnchor.constraint(equalTo: recordButton.centerXAnchor),
            settingsButton.topAnchor.constraint(equalTo: timeLabel.bottomAnchor, constant: 10),
            settingsButton.centerXAnchor.constraint(equalTo: recordButton.centerXAnchor),
        ]
        if let spacer = spacer {
            // Not used beside the picture; given a place so that nothing is left undecided.
            wide.append(spacer.topAnchor.constraint(equalTo: safe.topAnchor))
            wide.append(spacer.heightAnchor.constraint(equalToConstant: 40))
        }
        // The spacers are invisible; beside the picture they lie over it and must not take its taps.
        for case let item as UIView in view.constraints.flatMap({ [$0.firstItem, $0.secondItem] })
            where item.superview === view && !(item is UIControl) && !strip.contains(item) && !pictures.contains(item) && item.subviews.isEmpty {
            item.isUserInteractionEnabled = false
        }
        tallLayout = tall
        wideLayout = wide
    }

    /// The hints switch (placed above the gear by LiveGuidance) and the appearance button
    /// above it: so below the picture; beside it, side by side at the foot of the column.
    private func arrangeHintButtons() {
        let toggle = guidance.settingButton
        let placed = view.constraints.filter { c in
            (c.firstItem === toggle || c.firstItem === viewButton) && c.secondItem != nil && c.firstAttribute != .width && c.firstAttribute != .height
        }
        NSLayoutConstraint.deactivate(placed)
        let safe = view.safeAreaLayoutGuide
        let wide = [
            toggle.bottomAnchor.constraint(equalTo: safe.bottomAnchor, constant: -16),
            toggle.trailingAnchor.constraint(equalTo: recordButton.centerXAnchor, constant: -4),
            viewButton.centerYAnchor.constraint(equalTo: toggle.centerYAnchor),
            viewButton.leadingAnchor.constraint(equalTo: recordButton.centerXAnchor, constant: 4),
        ]
        tallLayout += placed
        wideLayout += wide
        if self.wide == true { NSLayoutConstraint.activate(wide) } else if self.wide == false { NSLayoutConstraint.activate(placed) }
    }

    /// Switches between the two arrangements when the window's shape changes.
    override func viewWillLayoutSubviews() {
        super.viewWillLayoutSubviews()
        let isWide = view.bounds.width > view.bounds.height
        if isWide == wide { return }
        wide = isWide
        NSLayoutConstraint.deactivate(isWide ? tallLayout : wideLayout)
        NSLayoutConstraint.activate(isWide ? wideLayout : tallLayout)
    }

    /// How the system has turned the screen. Needed to turn the camera picture (not for the
    /// layout, which follows the window's shape).
    private var screenOrientation: UIInterfaceOrientation {
        guard let scene = view.window?.windowScene else { return .portrait }
        if #available(iOS 26.0, *) {
            return scene.effectiveGeometry.interfaceOrientation
        }
        return scene.interfaceOrientation
    }

    /// What is left to turn for the texts to face the person. When the system has turned the
    /// screen, it knows how the phone is held, and nothing is left. Only a screen that stayed in
    /// portrait (rotation lock on, or a screen that does not turn) is turned by gravity, as the
    /// portrait-only screen was before 4 Dec 2026. (Comparing the two instead turned the texts
    /// sideways whenever gravity had not decided, e.g. lying flat, or in the simulator.)
    private var screenHold: HoldOrientation {
        switch screenOrientation {
            case .portrait, .unknown: return hold
            default: return .portrait
        }
    }

    /// Places the camera picture in the room the controls leave (`area`), in the picture's
    /// shape as the screen shows it, whole: as large as fits, centred, nothing cut off. (Until
    /// 10 Dec 2026 it filled the room and reached past the screen at two sides, up to a quarter
    /// of the picture, as the portrait screen always did: 12% of the width cut off on a 6.1-inch
    /// iPhone. The preview then showed less than was recorded and looked zoomed in.)
    private func placePicture() {
        let safe = view.bounds.inset(by: view.safeAreaInsets)
        let isWide = wide ?? false
        let area: CGRect
        if isWide {
            area = CGRect(x: safe.minX, y: safe.minY, width: max(recordButton.frame.minX - 24 - safe.minX, 0), height: safe.height)
        } else {
            let bottom = stripSpacer?.frame.minY ?? safe.maxY
            area = CGRect(x: safe.minX, y: safe.minY, width: safe.width, height: max(bottom - safe.minY, 0))
        }
        if area.width <= 0 || area.height <= 0 { return }
        let orientation = screenOrientation
        // Where ARKit does not run (the simulator), its video format is 0 x 0.
        var size = source?.format.size ?? .zero
        if !(size.width > 0 && size.height > 0) { size = CGSize(width: 1920, height: 1440) }
        let upright = orientation == .portrait || orientation == .portraitUpsideDown || orientation == .unknown
        let aspect = upright ? size.height / size.width : size.width / size.height   // width / height as shown
        // Aspect fit: across the room if the picture is wider than the room, else top to bottom.
        // In a tall window the picture sits at the top of its room (next to the strip below it).
        var frame: CGRect
        if area.width / area.height < aspect {
            let h = area.width / aspect
            frame = CGRect(x: area.minX, y: isWide ? area.midY - h / 2 : area.minY, width: area.width, height: h)
        } else {
            let w = area.height * aspect
            frame = CGRect(x: area.midX - w / 2, y: area.minY, width: w, height: area.height)
        }
        // A layer with a position that is not a number brings the app down (CALayerInvalidGeometry).
        guard frame.minX.isFinite, frame.minY.isFinite, frame.width.isFinite, frame.height.isFinite,
              frame.width > 0, frame.height > 0 else { return }
        let scale = traitCollection.displayScale
        for picture in [depthView!, rgbView!] where picture.frame != frame || picture.layer.contentsScale != scale {
            picture.frame = frame
            // The drawable has the screen's pixels (3 per point on an iPhone Pro), so the layer
            // must count them as such and scale its contents to its bounds. Left as they were
            // (contentsScale 1, and the xib's contentMode "top", i.e. contentsGravity .top: not
            // scaled, overflowing the bounds), the picture showed three times too large, from the
            // view's top edge down past the controls: "full screen and zoomed in" (fixed 10 Dec 2026).
            picture.contentMode = .scaleToFill
            picture.clipsToBounds = true
            picture.layer.contentsScale = scale
            picture.layer.drawableSize = CGSize(width: frame.width * scale, height: frame.height * scale)
        }
        renderer?.show(orientation: orientation, viewport: frame.size)
    }

    /// Half a turn leaves the window's size as it was, and no layout pass may follow.
    override func viewWillTransition(to size: CGSize, with coordinator: UIViewControllerTransitionCoordinator) {
        super.viewWillTransition(to: size, with: coordinator)
        coordinator.animate(alongsideTransition: nil) { [weak self] _ in self?.view.setNeedsLayout() }
    }

    @objc private func markTapped() {
        guard let marks = marks else { return }
        marks.write(Data("\(lastFrameTime)\n".utf8))
        markCount += 1
        markButton.setTitle(" \(markCount)", for: .normal)
        UIImpactFeedbackGenerator(style: .medium).impactOccurred()
        UIAccessibility.post(notification: .announcement, argument: "Mark \(markCount)")
    }

    /// Opens what can be changed about the look of this screen (the same controls as in the settings).
    private func installViewButton(above anchor: UIView) {
        viewButton.setUp()
        // A tap switches the map points in the picture on or off; held, the rest of the view's
        // settings (depth over the picture, ORB-SLAM3's viewer while it follows the recording).
        viewButton.addTarget(self, action: #selector(pointsButtonTapped), for: .touchUpInside)
        showPointsButton()
        view.addSubview(viewButton)
        NSLayoutConstraint.activate([
            viewButton.trailingAnchor.constraint(equalTo: anchor.trailingAnchor),
            viewButton.bottomAnchor.constraint(equalTo: anchor.topAnchor, constant: -8),
        ])
    }

    @objc private func pointsButtonTapped() {
        UserDefaults.standard.set(!showsMapPoints, forKey: MapPointsUserDefaultsKey)
        UISelectionFeedbackGenerator().selectionChanged()
        showPointsButton()
    }

    private func showPointsButton() {
        let on = showsMapPoints
        viewButton.show(on: on, symbol: "aqi.medium")
        viewButton.accessibilityLabel = on ? "Map points are shown" : "Map points are hidden"
        viewButton.accessibilityHint = "Tap to switch."
    }

    /// Before a recording: the settings page, pushed (the camera pauses while it is open and
    /// starts again with what was changed). While recording, leaving the page would end the
    /// recording: a sheet then shows what can be changed during it (the screen; ORB-SLAM3's
    /// viewer), from the same components.
    @IBAction func settingsButtonTapped() {
        if startedRecording == nil, let openSettings = openSettings {
            openSettings()
            return
        }
        var page: UIViewController?
        let recording = startedRecording != nil
        let setupBefore = RecordingSettingsSheet.setupSignature()
        let closed = { [weak self] in
            guard let self = self else { return }
            self.showPointsButton()
            if !recording && self.startedRecording == nil && RecordingSettingsSheet.setupSignature() != setupBefore {
                self.startSession()
            }
        }
        // While recording with ORB-SLAM3 following it: its viewer is offered there (E13b).
        #if STORE_BUILD
        let host = UIHostingController(rootView: RecordingSettingsSheet(recording: recording, held: hold,
                                                                       onDone: { page?.dismiss(animated: true) }, onClose: closed))
        #else
        let orb = recording ? during.lazy.compactMap { $0 as? DuringRecordingOrbSlam }.first : nil
        let host = UIHostingController(rootView: RecordingSettingsSheet(orbSlam: orb?.viewer, recording: recording, held: hold,
                                                                       onDone: { page?.dismiss(animated: true) }, onClose: closed))
        #endif
        page = host
        host.overrideUserInterfaceStyle = .dark   // dark as the camera page under it
        if let sheet = host.sheetPresentationController {
            sheet.detents = [.medium(), .large()]   // at half height the camera picture stays visible above it
            sheet.prefersGrabberVisible = true
        }
        present(host, animated: true)
    }

    override func viewDidLayoutSubviews() {
        super.viewDidLayoutSubviews()
        placePicture()
        applyHold(animated: false)
    }

    /// The screen turns with the phone, so texts and buttons normally face the person as they
    /// are. Where the screen did not turn (rotation lock), they are turned to face the person,
    /// and below the picture moved into the strip beside it, as the portrait-only screen did
    /// before 4 Dec 2026.
    private func applyHold(animated: Bool) {
        guard isViewLoaded else { return }
        let safe = view.bounds.inset(by: view.safeAreaInsets)
        // The part of the picture the person sees: within the safe area, not under the bars.
        let picture = depthView.frame.intersection(safe)
        if picture.isEmpty { return }
        let toggle = guidance.settingButton
        let controls: [UIView] = [settingsButton, timeLabel, toggle, viewButton]
        let hold = screenHold
        let beside = wide ?? false
        let stripMiddle = (picture.maxY + safe.maxY) / 2
        let change = {
            self.guidance.layout(over: picture, whole: self.depthView.frame, orientation: hold)
            self.layoutResult(in: safe, orientation: hold)
            self.markButton.transform = CGAffineTransform(rotationAngle: hold.angle)   // turned in place, beside the record button
            if hold == .portrait {
                controls.forEach { $0.transform = .identity }
                return
            }
            if beside {
                // In the column beside the picture: turned in place.
                controls.forEach { $0.transform = CGAffineTransform(rotationAngle: hold.angle) }
                return
            }
            // Turned first, then moved (the shift is in screen coordinates).
            func place(_ v: UIView, x: CGFloat) {
                v.transform = CGAffineTransform(translationX: x - v.center.x, y: stripMiddle - v.center.y)
                    .rotated(by: hold.angle)
            }
            place(self.settingsButton, x: self.settingsButton.center.x)
            place(self.timeLabel, x: self.timeLabel.center.x)
            place(toggle, x: self.settingsButton.center.x + self.settingsButton.bounds.height / 2 + 10 + toggle.bounds.height / 2)
            place(self.viewButton, x: self.timeLabel.center.x - self.timeLabel.bounds.height / 2 - 10 - self.viewButton.bounds.height / 2)
        }
        if animated {
            UIView.animate(withDuration: 0.25, animations: change)
        } else {
            change()
        }
    }

    override func viewDidDisappear(_ animated: Bool) {
        // Left while recording (the back button): the recording is closed and kept, what followed
        // it stops. Here and not when the screen begins to go: a swipe back can still be called off.
        finishLeftRecording()
        datasetEncoder = nil
        preroll.discard()
        source?.stop()
        stopRawIMU()
        guidance.stopLog()
        camera.recordingStopped()
        camera.removeExposureCap()
        resultModel?.cancel()
    }

    /// The screen was left while recording (the back button): the recording is closed as the
    /// stop closes it (rows, IMU, the video finished or its pieces joined) and put in the list,
    /// without its page and without computing; what followed it stops too, else it would wait for
    /// a stop for good (ORB-SLAM3 with its memory, and no other could start). Its faults are said
    /// over the list once the video is complete. Before 4 Dec 2026 (evening) the recording was
    /// dropped unfinished: its folder stayed with a video that could not be read (one file), out
    /// of the list, and from that afternoon on it came back at the next start as "Recording N
    /// (recovered)" with that video.
    private func finishLeftRecording() {
        guard let started = startedRecording, let encoder = datasetEncoder else { return }
        startedRecording = nil   // no frame goes to the encoder from here on (frameSource(_:didOutput:))
        try? marks?.close()
        marks = nil
        updateLabelTimer?.invalidate()
        updateLabelTimer = nil
        stopRawIMU()
        guidance.stopLog()
        camera.recordingStopped()
        cameraTap.tracker = nil
        #if !STORE_BUILD
        cameraTap.orbSlam = nil
        #endif
        for work in during { work.cancel() }
        DuringRecording.cancel(encoder.directory)
        during = []
        encoder.wrapUp { DispatchQueue.main.async { RecordSessionViewController.sayFaults(of: encoder, over: nil) } }
        saveRecording(started, encoder)
    }

    override func viewDidAppear(_ animated: Bool) {
        startSession()
    }

    /// Makes the source chosen in the settings (ARKit unless the camera alone was chosen) and
    /// starts it. Until 5 Dec 2026 this ran ARKit's configuration on the screen's one session.
    private func startSession() {
        source?.stop()
        source?.delegate = nil
        let source: FrameSource
        var settings: DirectCameraSettings?
        switch CaptureSourceKind.current {
        case .arkit:
            // Depth is optional: devices without LiDAR record RGB, odometry and IMU only.
            source = ArkitFrameSource(depth: UserDefaults.standard.bool(forKey: LidarDepthUserDefaultsKey))
        case .direct:
            let chosen = DirectCameraSettings.current()
            settings = chosen
            source = DirectFrameSource(settings: chosen)
        }
        self.source = source
        view.setNeedsLayout()   // the picture's shape may differ from the last source's
        if !source.isAvailable {
            print(source.kind == .arkit ? "AR is not supported." : "No camera for recording without ARKit.")
            unsupported = true
            recordButton.ready = true   // a tap then says why nothing can be recorded
        } else {
            hasDepth = source.format.depth
            if !hasDepth {
                renderer?.renderMode = RenderMode.rgb
                rgbView.isHidden = false
                depthView.isHidden = true
            }
            camera.device = source.captureDevice
            camera.direct = settings
            source.delegate = self
            source.start()
            camera.applyExposureCap()
            // The live guidance needs the gyro before the recording starts.
            startRawIMU()
            // The odometry starts now, so that the map is there when the recording starts.
            guidance.startWarmup()
            preroll.start(format: source.format, kind: source.kind, captureInfo: { [weak source] in source?.captureInfo() },
                          fpsDivider: 1)
        }
    }
    
    private func startRawIMU() {
        if self.motionManager.isAccelerometerAvailable {
            self.motionManager.accelerometerUpdateInterval = 1.0 / 1200.0 // Set update rate
            self.motionManager.startAccelerometerUpdates(to: imuOperationQueue) { (data, error) in
                guard let data = data else {
                    if let error = error {
                        print("Error retrieving accelerometer data: \(error.localizedDescription)")
                    }
                    return
                }
                self.guidance.add(accelerometer: data)
                self.preroll.add(accelerometer: data)
                self.datasetEncoder?.addRawAccelerometer(data: data)
            }
        } else {
            print("Accelerometer not available on this device.")
        }

        if self.motionManager.isGyroAvailable {
            self.motionManager.gyroUpdateInterval = 1.0 / 1200.0 // Set update rate
            self.motionManager.startGyroUpdates(to: imuOperationQueue) { (data, error) in
                guard let data = data else {
                    if let error = error {
                        print("Error retrieving gyroscope data: \(error.localizedDescription)")
                    }
                    return
                }
                self.guidance.add(gyro: data)
                self.preroll.add(gyro: data)
                self.datasetEncoder?.addRawGyroscope(data: data)
            }
        } else {
            print("Gyroscope not available on this device.")
        }
    }

    private func stopRawIMU() {
        if self.motionManager.isAccelerometerActive {
            self.motionManager.stopAccelerometerUpdates()
            print("Stopped accelerometer updates.")
        }
        if self.motionManager.isGyroActive {
            self.motionManager.stopGyroUpdates()
            print("Stopped gyroscope updates.")
        }
    }
    
    private func toggleRecording(_ recording: Bool) {
        // A source that failed while recording (the camera alone): the recording can still be stopped.
        if unsupported && startedRecording == nil {
            recordButton.showStopped()
            showUnsupportedAlert()
            return
        }
        if recording && self.startedRecording == nil {
            startRecording()
        } else if self.startedRecording != nil && !recording {
            stopRecording()
        } else {
            print("This should not happen. We are either not recording and want to stop, or we are recording and want to start.")
        }
    }

    private func startRecording() {
        self.startedRecording = Date()
        showRecordingFrame(true)
        updateTime()
        updateLabelTimer = Timer.scheduledTimer(withTimeInterval: 1, repeats: true) { _ in
            self.updateTime()
        }
        // The video in pieces (settings), only with room for 5 minutes of this video twice and a
        // reserve (VideoEncoder.roomForPieces; 1.08 GB at 1920 x 1440, 60 a second): pieces and
        // the joined video lie side by side for a moment at the stop. Before 4 Dec 2026 a fixed
        // 1 GB, which a long recording could outgrow; now the encoder also stops making pieces
        // when the disk runs short, and the join waits for room.
        // The free space is asked only with the switch on (asking can take a moment).
        let source = self.source!
        let format = source.format
        let documents = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
        let pieces = ResultSettings.videoPieces
            && VideoEncoder.roomForPieces(in: documents, width: CGFloat(format.width), height: CGFloat(format.height),
                                          fps: Double(format.framesPerSecond))
        // A method computing during the recording runs in the app: if it brings the app down, the
        // video must be readable all the same. In pieces it is up to the last piece closed (2 s);
        // in one file it gets fragments every 2 s (the pictures coded as without; checked on a Mac,
        // OWN_VIO.md). Without such a method, one file as always.
        let computing = ResultSettings.ownDuringRecording || (ResultSettings.orbSlam3DuringRecording && orbSlamAvailable)
        datasetEncoder = DatasetEncoder(format: format, kind: source.kind, captureInfo: { [weak source] in source?.captureInfo() },
                                        fpsDivider: 1,
                                        videoPieces: pieces ? DuringRecordingTracker.pieceSeconds : nil,
                                        videoFragments: computing && !pieces ? 2 : nil)
        if let encoder = datasetEncoder {
            // What is still needed from before goes into the recording's folder (preroll/).
            let keepSince = preroll.handOver(to: encoder.directory, neededSince: guidance.neededSince)
            startDuring(encoder, pieces: pieces, preroll: keepSince != nil)
            guidance.startLog(in: encoder.directory, recordingFrom: lastFrameTime, keepSince: keepSince)
            camera.droppedFrames = { [weak encoder] in encoder?.droppedFrames ?? 0 }
            camera.recordingStarted(in: encoder.directory)
            // The marks: the first line is the start itself, on the frames' clock.
            let url = encoder.directory.appendingPathComponent("marks.csv")
            FileManager.default.createFile(atPath: url.path, contents: Data("timestamp\n\(lastFrameTime)\n".utf8), attributes: nil)
            marks = try? FileHandle(forWritingTo: url)
            marks?.seekToEndOfFile()
            markCount = 0
            markButton.setTitle(nil, for: .normal)
            markButton.isHidden = false
        }
    }

    /// Our own method and ORB-SLAM3 follow the recording ("Compute during the recording", each
    /// in its group): our own method with the video in pieces and with the camera's pictures, as
    /// switched on, ORB-SLAM3 with the pieces if on, else with the camera's pictures. The settings
    /// are those of now, and the passes after the stop use the work only if they are still the same.
    private func startDuring(_ encoder: DatasetEncoder, pieces: Bool, preroll: Bool) {
        during = []
        ForegroundGate.watch()   // on the main thread, before the GPU may be used
        var inputs: [DuringInput] = []
        if pieces { inputs.append(.pieces) }
        if ResultSettings.duringCameraFrames { inputs.append(.cameraFrames) }
        // Read on the workers' threads: counts the main thread and the encoder's queue raise.
        let pressure = { [weak encoder] in
            RecorderPressure(dropped: encoder?.droppedFrames ?? 0, writerWaited: encoder?.writerWaited ?? 0)
        }
        var closedTo: [(VideoPiece) -> Void] = [], joinedTo: [(VideoJoin) -> Void] = []
        var ownWithPieces: DuringRecordingTracker?
        if ResultSettings.ownDuringRecording {
            let cfg = RecordingPassRunner.settingsConfig(RecordingPassRunner.ownVariants[0], first: true)
            for input in inputs {
                let tracker = DuringRecordingTracker(directory: encoder.directory, config: cfg, input: input,
                                                     cameraRows: encoder.videoRows, expectsPreroll: preroll,
                                                     halfRate: RecordingPassRunner.duringHalfRate)
                tracker.pressure = pressure
                if input == .pieces {
                    closedTo.append { [weak tracker] in tracker?.pieceClosed($0) }
                    joinedTo.append { [weak tracker] in tracker?.videoJoined($0) }
                    ownWithPieces = tracker
                } else {
                    cameraTap.tracker = tracker
                }
                during.append(tracker)
            }
        }
        #if !STORE_BUILD
        if ResultSettings.orbSlam3DuringRecording && orbSlamAvailable, let input = inputs.first,
           let vocabulary = Bundle.main.url(forResource: "ORBvoc", withExtension: "bin") {
            let orb = DuringRecordingOrbSlam(directory: encoder.directory, input: input, vocabulary: vocabulary,
                                             cameraSize: (encoder.videoColumns, encoder.videoRows), expectsPreroll: preroll,
                                             keptDelay: ResultSettings.cameraDelay, loopClosing: ResultSettings.loopClosing,
                                             earlyIntrinsics: ResultSettings.orbSlam3EarlyIntrinsics)
            orb.pressure = pressure
            orb.own = ownWithPieces
            if input == .pieces {
                closedTo.append { [weak orb] in orb?.pieceClosed($0) }
                joinedTo.append { [weak orb] in orb?.videoJoined($0) }
            } else {
                cameraTap.orbSlam = orb
            }
            during.append(orb)
        }
        #endif
        if !closedTo.isEmpty {
            encoder.keepsVideoPieces = true
            encoder.onPieceClosed = { piece in for to in closedTo { to(piece) } }
            // Readers that ended before the join (one that gave up early) leave the joined pieces to it.
            let directory = encoder.directory
            encoder.onVideoJoined = { joined in
                for to in joinedTo { to(joined) }
                if !DuringRecording.readsPieces(directory) { VideoEncoder.removeJoinedPieces(in: directory) }
            }
        }
        for work in during { DuringRecording.add(work) }
        for work in during { work.start() }
    }

    private func stopRecording() {
        guard let started = self.startedRecording else {
            print("Hasn't started recording. Something is wrong.")
            return
        }
        showRecordingFrame(false)
        startedRecording = nil
        try? marks?.close()
        marks = nil
        markButton.isHidden = true
        updateLabelTimer?.invalidate()
        updateLabelTimer = nil
        // Stop IMU updates
        stopRawIMU()
        // The live odometry's own map, before its log ends (its preview is shown on the page below).
        if let encoder = datasetEncoder {
            guidance.finishMap(in: encoder.directory) { [weak self] summary in
                if let summary = summary { self?.resultModel?.show(summary, engine: .own) }
            }
        }
        guidance.stopLog()
        camera.recordingStopped()
        cameraTap.tracker = nil
        #if !STORE_BUILD
        cameraTap.orbSlam = nil
        #endif
        // Its faults are said once the video is complete too (the last piece closed, the pieces
        // joined), over whatever is shown then; the page does not wait for it.
        if let encoder = datasetEncoder {
            encoder.wrapUp { [weak self] in DispatchQueue.main.async { RecordSessionViewController.sayFaults(of: encoder, over: self) } }
        }
        // The rows, the IMU and guidance.csv are complete now; the video is still being closed
        // (or its pieces joined). Before 4 Dec 2026 the page and its computations started before
        // this, and could read guidance.csv and odometry.csv without their last rows.
        // What the phone worked out itself is shown before the screen closes: the preview
        // from the recording at once, then whatever is set to start by itself (the full
        // result of our own odometry, ORB-SLAM3), one after the other.
        var showsResult = false
        if let encoder = datasetEncoder {
            showsResult = true
            // The page and the computations wait for the video.
            let model = ResultModel(directory: encoder.directory, afterRecording: true)
            resultModel = model
            showResultPage(model, id: encoder.id)
            source?.stop()
            for engine in ResultEngine.available where ResultSettings.startsByItself(engine) { model.compute(engine) }
            let pressure = RecorderPressure(dropped: encoder.droppedFrames, writerWaited: encoder.writerWaited,
                                            skippedDepth: encoder.skippedDepthFrames)
            for work in during { work.stop(pressure: pressure) }
        }
        during = []
        if let encoder = datasetEncoder {
            // Kept in the list whatever went wrong: the files are there (before 4 Dec 2026 a
            // failed video left the folder out of the list), and the fault is said (`sayFaults`).
            saveRecording(started, encoder)
        } else {
            print("No dataset encoder. Something is wrong.")
        }
        if !showsResult { self.dismissFunction?() }
    }

    /// Puts the recording's page over this screen: the same page the list opens, with a
    /// Done button that closes the recording screen.
    private func showResultPage(_ model: ResultModel, id: UUID) {
        let page = RecordingPage(model: model, title: "Recorded",
                                 rename: RecordingRename(current: { [weak self] in self?.nameOfRecording(id) ?? "" },
                                                         apply: { [weak self] in self?.renameRecording(id, to: $0) ?? "Recorded" }),
                                 onDelete: { [weak self] in self?.deleteRecording(id, in: model.directory) },
                                 onDone: { [weak self] in
                                     self?.resultModel?.cancel()
                                     self?.dismissFunction?()
                                 })
        let host = UIHostingController(rootView: page)
        // The page is laid out by hand inside the safe area and turned with the phone.
        host.safeAreaRegions = []
        let backdrop = UIView(frame: view.bounds)
        backdrop.backgroundColor = UIColor.appBackground
        backdrop.autoresizingMask = [.flexibleWidth, .flexibleHeight]
        view.addSubview(backdrop)
        addChild(host)
        view.addSubview(host.view)
        host.didMove(toParent: self)
        resultBackdrop = backdrop
        resultPage = host
        applyHold(animated: false)
    }

    /// Fills `rect` with the recording's page, its top where the person sees the top.
    private func layoutResult(in rect: CGRect, orientation: HoldOrientation) {
        guard let page = resultPage?.view else { return }
        let turned = orientation != .portrait
        page.transform = .identity
        page.bounds = CGRect(x: 0, y: 0, width: turned ? rect.height : rect.width, height: turned ? rect.width : rect.height)
        page.center = CGPoint(x: rect.midX, y: rect.midY)
        page.transform = CGAffineTransform(rotationAngle: orientation.angle)
        page.layoutIfNeeded()
    }

    /// The name given to the recording just made, on its page; empty if none.
    private func nameOfRecording(_ id: UUID) -> String {
        var name = ""
        dataContext.performAndWait {
            let request = Recording.fetchRequest()
            request.predicate = NSPredicate(format: "id == %@", id as CVarArg)
            name = (try? dataContext.fetch(request))?.first?.customName ?? ""
        }
        return name
    }

    /// Names the recording just made and returns what its page is headed then.
    private func renameRecording(_ id: UUID, to name: String) -> String {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        var title = "Recorded"
        dataContext.performAndWait {
            let request = Recording.fetchRequest()
            request.predicate = NSPredicate(format: "id == %@", id as CVarArg)
            guard let recording = (try? dataContext.fetch(request))?.first else { return }
            recording.name = trimmed.isEmpty ? nil : trimmed
            try? dataContext.save()
            title = recording.customName ?? "Recorded"
        }
        return title
    }

    /// Deletes the recording just made, from its page: the files, and its entry once saved.
    private func deleteRecording(_ id: UUID, in directory: URL) {
        resultModel?.cancel()
        UprightVideo.forget(directory)
        dataContext.performAndWait {
            let request = Recording.fetchRequest()
            request.predicate = NSPredicate(format: "id == %@", id as CVarArg)
            for recording in (try? dataContext.fetch(request)) ?? [] { dataContext.delete(recording) }
            try? dataContext.save()
        }
        try? FileManager.default.removeItem(at: directory)
        dismissFunction?()
    }

    private func saveRecording(_ started: Date, _ encoder: DatasetEncoder) {
        let sessionCount = countSessions()
        
        let duration = Date().timeIntervalSince(started)
        let entity = NSEntityDescription.entity(forEntityName: "Recording", in: self.dataContext)!
        let recording: Recording = Recording(entity: entity, insertInto: self.dataContext)
        recording.setValue(datasetEncoder!.id, forKey: "id")
        recording.setValue(duration, forKey: "duration")
        recording.setValue(started, forKey: "createdAt")
        recording.setValue("Recording \(sessionCount)", forKey: "name")
        recording.setValue(datasetEncoder!.rgbFilePath.relativeString, forKey: "rgbFilePath")
        recording.setValue(datasetEncoder!.depthFilePath.relativeString, forKey: "depthFilePath")
        do {
            try self.dataContext.save()
            DatasetEncoder.markSaved(encoder.directory)
        } catch let error as NSError {
            print("Could not save recording. \(error), \(error.userInfo)")
        }
    }

    /// What went wrong in a recording, once its video is complete (`DatasetEncoder.wrapUp`): over
    /// the recording's page (`screen`), which stays, or, if that is gone, over what the app shows
    /// then (the list). recorder.json says it as well.
    private static func sayFaults(of encoder: DatasetEncoder, over screen: UIViewController?) {
        let message: String
        switch encoder.status {
            case .allGood:
                return
            case .videoEncodingError, .directoryCreationError:
                message = "Something went wrong when encoding the video. The recording is kept with what was written; its video may not be readable."
            case .videoLeftInPieces:
                message = "The video's pieces could not be joined into one file (\(encoder.videoJoinFailure ?? "no reason given")). The recording keeps them as its video, which the app and the export read; they are joined when the recording is opened with room."
            case .depthEncodingError:
                message = "Some depth pictures could not be written. The recording is kept without them."
        }
        var over = screen?.viewIfLoaded?.window != nil ? screen : nil
        if over == nil {
            let scenes = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }
            over = scenes.first { $0.activationState == .foregroundActive }?.keyWindow?.rootViewController
                ?? scenes.first?.keyWindow?.rootViewController
        }
        while let shown = over?.presentedViewController, !shown.isBeingDismissed { over = shown }
        let controller = UIAlertController(title: "Error", message: message, preferredStyle: .alert)
        controller.addAction(UIAlertAction(title: NSLocalizedString("OK", comment: "Default Action"), style: .default, handler: nil))
        over?.present(controller, animated: true, completion: nil)
    }

    private func updateTime() {
        guard let started = self.startedRecording else { return }
        let seconds = Date().timeIntervalSince(started)
        let minutes: Int = Int(floor(seconds / 60).truncatingRemainder(dividingBy: 60))
        let hours: Int = Int(floor(seconds / 3600))
        let roundSeconds: Int = Int(floor(seconds.truncatingRemainder(dividingBy: 60)))
        self.timeLabel.text = String(format: "%02d:%02d:%02d", hours, minutes, roundSeconds)
    }

    @objc func viewTapped() {
        if !hasDepth { return }
        switch renderer!.renderMode {
            case .depth:
                renderer!.renderMode = RenderMode.rgb
                rgbView.isHidden = false
                depthView.isHidden = true
            case .rgb:
                renderer!.renderMode = RenderMode.depth
                depthView.isHidden = false
                rgbView.isHidden = true
        }
    }
    
    /// Every camera frame, on the main thread, in the order taken (FrameSource.swift).
    func frameSource(_ source: FrameSource, didOutput frame: CameraFrame) {
        guard source === self.source else { return }   // one stopped while its last frames were on the way
        self.renderer!.render(frame: frame, source: source)
        guidance.add(frame: frame)
        defer { lastFrameTime = frame.timestamp }
        if startedRecording == nil { preroll.add(frame: frame, neededSince: guidance.neededSince) }
        if startedRecording != nil {
            if let encoder = datasetEncoder {
                if encoder.add(frame: frame) { cameraTap.offer(frame) }
            } else {
                print("There is no video encoder. That can't be good.")
            }
        }
    }

    /// The source cannot deliver (the camera alone: no access, the session failed). Like a phone
    /// without support: OK closes the screen, and a recording under way is kept as when the screen
    /// is left (`finishLeftRecording`).
    func frameSource(_ source: FrameSource, didFail message: String) {
        guard source === self.source else { return }
        print("Camera failed: \(message)")
        unsupported = true
        recordButton.ready = true
        if failureShown { return }
        failureShown = true
        let alert = UIAlertController(title: "Camera", message: message, preferredStyle: .alert)
        alert.addAction(UIAlertAction(title: "OK", style: .default, handler: { _ in
            self.dismissFunction?()
        }))
        self.present(alert, animated: true)
    }

    private func setViewProperties() {
        // Dark in both appearances, as a camera is: the picture is the brightest thing on it.
        // On the view: SwiftUI hands its own appearance down to the controller.
        overrideUserInterfaceStyle = .dark
        view.overrideUserInterfaceStyle = .dark
        self.view.backgroundColor = UIColor.appBackground
        timeLabel.textColor = .white
        for picture in [depthView!, rgbView!] {
            picture.layer.borderColor = UIColor.appAccentFill.cgColor
        }
    }

    /// An amber edge round the picture while recording.
    private func showRecordingFrame(_ on: Bool) {
        for picture in [depthView!, rgbView!] {
            picture.layer.borderWidth = on ? 3 : 0
        }
    }
    
    private func showUnsupportedAlert() {
        let message = source?.kind == .direct
            ? "No rear camera could be set up for recording without ARKit."
            : "This device doesn't seem to have the required level of ARKit support."
        let alert = UIAlertController(title: "Unsupported device", message: message, preferredStyle: .alert)
        alert.addAction(UIAlertAction(title: "OK", style: .default, handler: { _ in
            self.dismissFunction?()
        }))
        self.present(alert, animated: true)
    }
    
    private func countSessions() -> Int {
        guard let appDelegate = UIApplication.shared.delegate as? AppDelegate else { return 0 }
        let request = NSFetchRequest<NSManagedObject>(entityName: "Recording")
        do {
            let fetched: [NSManagedObject] = try appDelegate.persistentContainer.viewContext.fetch(request)
            return fetched.count
        } catch let error {
            print("Could not fetch sessions for counting. \(error.localizedDescription)")
        }
        return 0
    }
}
