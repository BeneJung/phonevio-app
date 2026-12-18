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
import CoreData
import CoreMotion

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

class RecordSessionViewController : UIViewController {
    private let source = ArkitCamera()
    private let motionManager = CMMotionManager()
    private var renderer: CameraRenderer?
    private var updateLabelTimer: Timer?
    private var startedRecording: Date?
    private var dataContext: NSManagedObjectContext!
    private var datasetEncoder: DatasetEncoder?
    private let preroll = PrerollRecorder()
    // Our VIO following the recording being made (DuringRecording.swift).
    private var during: DuringRecordingTracker?   // what came before the record button, for the pass
    private let imuOperationQueue = OperationQueue()
    private let guidance = LiveGuidance()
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
    // Sideways the page has no title bar (NewSessionView), so the picture gets the whole height;
    // this button takes the bar's back button's place, in the upper left corner.
    private let backButton = GlassButton(type: .system)
    // The recording's page, put over this screen when a recording stops (Views/SessionDetail.swift).
    private var resultModel: ResultModel?
    private var resultPage: UIViewController?
    @IBOutlet private var rgbView: MetalView!
    @IBOutlet private var recordButton: RecordButton!
    @IBOutlet private var timeLabel: UILabel!
    /// The gear: pushes the settings page (in place of the fps button,
    /// 11 Dec 2026: every frame is recorded, at the camera's full rate).
    @IBOutlet weak var settingsButton: UIButton!
    var dismissFunction: Optional<() -> Void> = Optional.none
    /// Pushes the settings page over this one (NewSessionView); leaving this page pauses the camera.
    var openSettings: (() -> Void)?
    
    func setDismissFunction(_ fn: Optional<() -> Void>) {
        self.dismissFunction = fn
    }
    override func viewDidLoad() {
        guard let appDelegate = UIApplication.shared.delegate as? AppDelegate else { return }
        self.dataContext = appDelegate.persistentContainer.newBackgroundContext()
        self.renderer = CameraRenderer(layer: rgbView.layer)

        setViewProperties()
        takeOverLayout()

        recordButton.setCallback { (recording: Bool) in
            self.toggleRecording(recording)
        }
        settingsButton.useGlass(cornerRadius: 12)
        settingsButton.tintColor = TextTone.primary.uiColor
        settingsButton.setPreferredSymbolConfiguration(UIImage.SymbolConfiguration(pointSize: 18, weight: .medium), forImageIn: .normal)
        settingsButton.accessibilityLabel = "Recording settings"
        // As large as the two switches (GlassToggleButton's 50 x 40), not as high as the time.
        if let high = view.constraints.first(where: { $0.firstItem === settingsButton && $0.firstAttribute == .height }) {
            high.isActive = false
        }
        settingsButton.contentEdgeInsets = .zero
        NSLayoutConstraint.activate([settingsButton.widthAnchor.constraint(equalToConstant: 50),
                                     settingsButton.heightAnchor.constraint(equalToConstant: 40)])
        timeLabel.font = TextStyle.timer.uiFont
        
        imuOperationQueue.qualityOfService = .userInitiated
        // One sample at a time: accelerometer and gyro handlers share the IMU file and the
        // pairing of samples, which are not safe to use from two threads at once.
        imuOperationQueue.maxConcurrentOperationCount = 1
        guidance.install(in: self.view, above: settingsButton)
        // The button waits until the odometry has a map: the recording then has a path from its first frame.
        recordButton.ready = false
        guidance.onReady = { [weak self] ready in self?.recordButton.ready = ready }
        installViewButton()
        installBackButton()
        // The time label hugs its text, so it can be turned in place.
        timeLabel.constraints.first { $0.firstAttribute == .width && $0.secondItem == nil }?.isActive = false
        guidance.onOrientation = { [weak self] orientation in
            self?.hold = orientation
            self?.applyHold(animated: true)
        }
    }

    /// The xib places the picture and the controls for a portrait screen. Kept for a tall
    /// window, except the picture, which is placed by hand (`placePicture`); a column beside
    /// the picture is added for a wide one. Call before anything else is constrained to the
    /// controls: the constraints are sorted by the views they hold.
    private func takeOverLayout() {
        let pictures: [UIView] = [rgbView]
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

    /// Switches between the two arrangements when the window's shape changes.
    override func viewWillLayoutSubviews() {
        super.viewWillLayoutSubviews()
        let isWide = view.bounds.width > view.bounds.height
        if isWide == wide { return }
        wide = isWide
        backButton.isHidden = !isWide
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
            // Sideways the title bar is hidden: the picture takes the whole height, top to bottom
            // edge (18 Dec 2026), between the back button's column and the controls.
            let left = safe.minX + 74
            area = CGRect(x: left, y: view.bounds.minY, width: max(recordButton.frame.minX - 24 - left, 0), height: view.bounds.height)
        } else {
            let bottom = stripSpacer?.frame.minY ?? safe.maxY
            area = CGRect(x: safe.minX, y: safe.minY, width: safe.width, height: max(bottom - safe.minY, 0))
        }
        if area.width <= 0 || area.height <= 0 { return }
        let orientation = screenOrientation
        // Where ARKit does not run (the simulator), its video format is 0 x 0.
        var size = source.imageSize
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
        for picture in [rgbView!] where picture.frame != frame || picture.layer.contentsScale != scale {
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

    /// The back button of a sideways page (no title bar there): as large as the gear.
    private func installBackButton() {
        backButton.translatesAutoresizingMaskIntoConstraints = false
        backButton.setImage(UIImage(systemName: "chevron.left"), for: .normal)
        backButton.setPreferredSymbolConfiguration(UIImage.SymbolConfiguration(pointSize: 18, weight: .semibold), forImageIn: .normal)
        backButton.tintColor = TextTone.primary.uiColor
        backButton.useGlass(cornerRadius: 12)
        backButton.accessibilityLabel = "Back"
        backButton.isHidden = true
        backButton.addTarget(self, action: #selector(backTapped), for: .touchUpInside)
        view.addSubview(backButton)
        NSLayoutConstraint.activate([
            backButton.leadingAnchor.constraint(equalTo: view.safeAreaLayoutGuide.leadingAnchor, constant: 12),
            backButton.topAnchor.constraint(equalTo: view.safeAreaLayoutGuide.topAnchor, constant: 12),
            backButton.widthAnchor.constraint(equalToConstant: 50),
            backButton.heightAnchor.constraint(equalToConstant: 40),
        ])
    }

    @objc private func backTapped() { dismissFunction?() }

    /// The switch for the map points over the picture, beside the hints switch.
    private func installViewButton() {
        viewButton.setUp()
        // A tap switches the map points in the picture on or off.
        viewButton.addTarget(self, action: #selector(pointsButtonTapped), for: .touchUpInside)
        showPointsButton()
        guidance.addAboveToggle(viewButton)   // over the picture, turned with it
    }

    @objc private func pointsButtonTapped() {
        UserDefaults.standard.set(!showsMapPoints, forKey: MapPointsUserDefaultsKey)
        showPointsButton()
    }

    private func showPointsButton() {
        let on = showsMapPoints
        viewButton.show(on: on, symbol: "aqi.medium")
        viewButton.accessibilityLabel = on ? "Map points are shown" : "Map points are hidden"
        viewButton.accessibilityHint = "Tap to switch."
    }

    /// The settings page, pushed over this one: the camera pauses while it is open and starts
    /// again with what was changed. Not there while recording (leaving the page would end it).
    @IBAction func settingsButtonTapped() {
        guard startedRecording == nil else { return }
        openSettings?()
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
        let picture = rgbView.frame.intersection(safe)
        if picture.isEmpty { return }
        let controls: [UIView] = [settingsButton, timeLabel]
        let hold = screenHold
        let beside = wide ?? false
        let stripMiddle = (picture.maxY + safe.maxY) / 2
        let change = {
            self.guidance.layout(over: picture, whole: self.rgbView.frame, orientation: hold)
            self.layoutResult(in: safe, orientation: hold)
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
        source.stop()
        stopRawIMU()
        guidance.stopLog()
        camera.recordingStopped()
        resultModel?.cancel()
    }

    /// The screen was left while recording (the back button): the recording is closed as the
    /// stop closes it and put in the list, without its page and without computing.
    private func finishLeftRecording() {
        guard let started = startedRecording, let encoder = datasetEncoder else { return }
        startedRecording = nil   // no frame goes to the encoder from here on
        during?.stop()
        DuringRecording.cancel(encoder.directory)   // nothing is computed for a recording left this way
        during = nil
        updateLabelTimer?.invalidate()
        updateLabelTimer = nil
        stopRawIMU()
        guidance.stopLog()
        camera.recordingStopped()
        encoder.wrapUp { DispatchQueue.main.async { RecordSessionViewController.sayFaults(of: encoder, over: nil) } }
        saveRecording(started, encoder)
    }

    override func viewDidAppear(_ animated: Bool) {
        startSession()
    }

    private func startSession() {
        view.setNeedsLayout()
        guard source.isAvailable else {
            print("AR is not supported.")
            recordButton.ready = true   // a tap then says why nothing can be recorded
            return
        }
        camera.device = source.captureDevice
        source.onFrame = { [weak self] frame in self?.add(frame) }
        source.start()
        // The live guidance needs the gyro before the recording starts.
        startRawIMU()
        // The tracker and the odometry start now, so that the map is there when the recording starts.
        guidance.startWarmup()
        // What the camera and the IMU see before the record button is kept for the pass after
        // the recording (at most 30 frames a second, at a smaller size).
        preroll.start(imageSize: source.imageSize, fpsDivider: 1)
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
        if !source.isAvailable {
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
        // The video in pieces, if the disk has room for them twice (the join copies them): Our VIO
        // tracks the recording while it is made (DuringRecording.swift), so that the result after
        // the stop needs only what takes the whole recording.
        let size = source.imageSize
        let pieces = VideoEncoder.roomForPieces(in: FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0],
                                                width: size.width, height: size.height, fps: 60)
        let encoder = DatasetEncoder(imageSize: size, pieceSeconds: pieces ? DuringRecordingTracker.pieceSeconds : nil)
        datasetEncoder = encoder
        // What is still needed from before goes into the recording's folder (preroll/).
        let keepSince = preroll.handOver(to: encoder.directory, neededSince: guidance.neededSince)
        if pieces {
            let tracker = DuringRecordingTracker(directory: encoder.directory, config: RecordingPassRunner.config(for: encoder.directory),
                                                 cameraRows: Int(encoder.rgbEncoder.height), expectsPreroll: keepSince != nil)
            let video = encoder.rgbEncoder
            tracker.writerWaited = { [weak video] in video?.writerWaited ?? 0 }
            video.keepsPieces = true
            video.onPieceClosed = { [weak tracker] in tracker?.pieceClosed($0) }
            video.onJoined = { [weak tracker] in tracker?.videoJoined($0) }
            during = tracker
            DuringRecording.add(tracker)
            tracker.start()
        }
        guidance.startLog(in: encoder.directory, recordingFrom: lastFrameTime, keepSince: keepSince)
        camera.droppedFrames = { [weak encoder] in encoder?.droppedFrames ?? 0 }
        camera.recordingStarted(in: encoder.directory)
    }

    private func stopRecording() {
        guard let started = self.startedRecording else {
            print("Hasn't started recording. Something is wrong.")
            return
        }
        showRecordingFrame(false)
        startedRecording = nil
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
        source.stop()
        guard let encoder = datasetEncoder else { return }
        // The rows and the IMU are complete once the encoder's queue is through (`wrapUp` waits
        // for it): only then is the tracker told, so that it reads them as complete.
        let tracker = during
        during = nil
        // Its faults are said once the video is complete, over whatever is shown then.
        encoder.wrapUp { [weak self] in DispatchQueue.main.async { RecordSessionViewController.sayFaults(of: encoder, over: self) } }
        tracker?.stop()
        // The rows, the IMU and guidance.csv are complete now; the video is still being closed,
        // which the pass waits for. The preview from the recording is shown at once.
        let model = ResultModel(directory: encoder.directory, afterRecording: true)
        resultModel = model
        showResultPage(model, id: encoder.id)
        model.compute(.own)
        // Kept in the list whatever went wrong: the files are there, and the fault is said.
        saveRecording(started, encoder)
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
        view.addSubview(backdrop)   // hides the camera screen behind the page
        addChild(host)
        view.addSubview(host.view)
        host.didMove(toParent: self)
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
            case .videoEncodingError:
                message = "Something went wrong when encoding the video. The recording is kept with what was written; its video may not be readable."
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

    /// Every camera frame, on the main thread, in the order taken.
    private func add(_ frame: CameraFrame) {
        renderer?.render(frame: frame, camera: source)
        guidance.add(frame: frame)
        if startedRecording == nil { preroll.add(frame: frame, neededSince: guidance.neededSince) }
        if startedRecording != nil { datasetEncoder?.add(frame: frame) }
        lastFrameTime = frame.timestamp
    }

    private func setViewProperties() {
        // Light or dark as the system (11 Dec 2026; dark only before). Around the picture the
        // app's colours; on the picture white, which reads on any camera image.
        self.view.backgroundColor = UIColor.appBackground
        timeLabel.textColor = TextTone.primary.uiColor
        rgbView.layer.borderColor = UIColor.appAccentFill.cgColor
        rgbView.backgroundColor = .black   // the camera's place before its first picture, as in a camera
    }

    /// An amber edge round the picture while recording.
    private func showRecordingFrame(_ on: Bool) {
        rgbView.layer.borderWidth = on ? 3 : 0
        settingsButton.isHidden = on   // no settings while recording
    }
    
    private func showUnsupportedAlert() {
        let message = "This device doesn't seem to have the required level of ARKit support."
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
