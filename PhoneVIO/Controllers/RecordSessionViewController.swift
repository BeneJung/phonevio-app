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
    private var lastStepPicture: CFTimeInterval = 0   // when the last picture in step with its points was drawn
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
    // The screen turns with the phone as the system turns it, nothing is turned by hand (21 Dec
    // 2026; from 4 Dec texts were also turned after gravity with the rotation lock on). A window
    // taller than wide has the controls below the picture, as laid out in the xib; a wider one
    // has them in a column beside it. Each arrangement is a set of constraints, switched by
    // the window's shape (not by orientation: on iPad and iPhone Duo the two differ).
    private var tallLayout: [NSLayoutConstraint] = []
    private var wideLayout: [NSLayoutConstraint] = []
    private var wide: Bool?
    private var stripSpacer: UIView?
    private let camera = CameraControl()
    private let viewButton = GlassToggleButton(type: .system)
    /// Called when a recording stops: NewSessionView shows the recording's page in place of
    /// this screen (Views/SessionDetail.swift), as an ordinary page that the system turns.
    var onFinished: ((FinishedRecording) -> Void)?
    /// A recording began (true) or ended.
    var onRecording: ((Bool) -> Void)?
    private var swipesOff: [UIGestureRecognizer] = []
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
        settingsButton.isHidden = true   // no settings on this page (18 Dec 2026): loop closing is on the result's page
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
        // The button records at every tap (18 Dec 2026; until then it waited for the map, which
        // left the person guessing when it would). A recording started before the map has its
        // path from where the map begins.
        installViewButton()
        TutorialGuide.shared.onHoldStatus = { [weak self] in self?.guidance.holdStatus = $0 }
        guidance.holdStatus = TutorialGuide.shared.holdsStatus
        guidance.onMessageFrame = { TutorialGuide.shared.place(.status, at: $0) }
        guidance.onMapSize = { if $0 { TutorialGuide.shared.mapEnlarged() } }
        guidance.onTrackedFrame = { [weak self] frame in
            guard let self = self else { return }
            self.renderer?.render(frame: frame, camera: self.source)
            self.lastStepPicture = CACurrentMediaTime()
        }
        // The time label hugs its text.
        timeLabel.constraints.first { $0.firstAttribute == .width && $0.secondItem == nil }?.isActive = false
        // Every turn of the screen, also half a turn, which leaves the window's size as it was
        // (SceneDelegate): the picture and the points are turned again.
        NotificationCenter.default.addObserver(self, selector: #selector(screenTurned), name: .interfaceOrientationChanged, object: nil)
        NotificationCenter.default.addObserver(self, selector: #selector(wentToBackground), name: UIApplication.didEnterBackgroundNotification, object: nil)
    }

    @objc private func screenTurned() {
        view.setNeedsLayout()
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
        NSLayoutConstraint.deactivate(isWide ? tallLayout : wideLayout)
        NSLayoutConstraint.activate(isWide ? wideLayout : tallLayout)
    }

    /// How the system has turned the screen: the one source for turning the camera picture and
    /// the points drawn on it (the layout follows the window's shape instead).
    ///
    /// Only taken when it fits the window's shape (tall: portrait, wide: landscape). For a moment
    /// the system can report a turn the window has not made (yet, or at all); taken as it was,
    /// the picture and the points were drawn turned by 90 degrees and stretched for a frame
    /// (21 Dec 2026). Until shape and orientation agree again, the last one that fitted stays.
    private var screenOrientation: UIInterfaceOrientation {
        let reported = view.window?.windowScene?.currentInterfaceOrientation ?? .unknown
        let bounds = view.bounds.size
        if reported != .unknown && bounds.width > 0 && bounds.height > 0
            && reported.isLandscape == (bounds.width > bounds.height) {
            fittingOrientation = reported
        }
        return fittingOrientation
    }
    private var fittingOrientation: UIInterfaceOrientation = .portrait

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
            // Sideways the picture takes the whole height, top to bottom edge (18 Dec 2026): the
            // title bar shows only its back button there, in the column left of the picture.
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

    /// The new shape is laid out once the turn is done.
    override func viewWillTransition(to size: CGSize, with coordinator: UIViewControllerTransitionCoordinator) {
        super.viewWillTransition(to: size, with: coordinator)
        coordinator.animate(alongsideTransition: nil) { [weak self] _ in self?.view.setNeedsLayout() }
    }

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
        layoutOverlay()
    }

    /// Lays message, meter, map and switches over the part of the picture the person sees.
    private func layoutOverlay() {
        guard isViewLoaded else { return }
        let safe = view.bounds.inset(by: view.safeAreaInsets)
        // The part of the picture the person sees: within the safe area, not under the bars.
        // Sideways the bar has only its back button, left of the picture: the picture is seen
        // from the top edge, and the meter and message sit there (18 Dec 2026).
        let seen = (wide ?? false) ? CGRect(x: safe.minX, y: view.bounds.minY, width: safe.width, height: view.bounds.height) : safe
        let picture = rgbView.frame.intersection(seen)
        if picture.isEmpty { return }
        guidance.layout(over: picture, whole: rgbView.frame, screen: screenOrientation)
        // For the tutorial's arrows.
        TutorialGuide.shared.place(.picture, at: view.convert(picture, to: nil))
        TutorialGuide.shared.place(.time, at: timeLabel.convert(timeLabel.bounds, to: nil))
        TutorialGuide.shared.place(.dotsButton, at: viewButton.convert(viewButton.bounds, to: nil))
        TutorialGuide.shared.place(.hintsButton, at: guidance.hintsSwitchFrame)
        TutorialGuide.shared.place(.recordButton, at: recordButton.convert(recordButton.bounds, to: nil))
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
    }

    /// The screen was left while recording (the back button): the recording is closed as the
    /// stop closes it and put in the list, without its page and without computing.
    private func finishLeftRecording() {
        guard let started = startedRecording, let encoder = datasetEncoder else { return }
        startedRecording = nil   // no frame goes to the encoder from here on
        ScreenAwake.release()
        swipesBack(true)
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
        ScreenAwake.hold()   // the phone must not lock while recording, as in the Camera app
        TutorialGuide.shared.recordingStarted()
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

    /// The app went to the background (or the phone was locked) while recording: the recording
    /// stops as with the button, and its page is there on the return. In the background the camera
    /// stops and the system ends the video's writers: a recording that went on afterwards had a
    /// piece of its video that nothing can read, and so no rgb.mp4 (22 Dec 2026).
    @objc private func wentToBackground() {
        guard startedRecording != nil else { return }
        // Time to complete the video before the app is suspended.
        var task = UIBackgroundTaskIdentifier.invalid
        let end = {
            UIApplication.shared.endBackgroundTask(task)
            task = .invalid
        }
        task = UIApplication.shared.beginBackgroundTask(withName: "recording", expirationHandler: end)
        stopRecording(videoComplete: end)
    }

    /// `videoComplete`: called on the main thread once the video is closed.
    private func stopRecording(videoComplete: (() -> Void)? = nil) {
        guard let started = self.startedRecording else {
            print("Hasn't started recording. Something is wrong.")
            return
        }
        showRecordingFrame(false)
        startedRecording = nil
        ScreenAwake.release()
        TutorialGuide.shared.recordingStopped()
        updateLabelTimer?.invalidate()
        updateLabelTimer = nil
        // Stop IMU updates
        stopRawIMU()
        // The live odometry's own map, before its log ends (its preview is shown on the page below,
        // made further down: the answer comes later, on the main thread).
        var shownModel: ResultModel?
        if let encoder = datasetEncoder {
            guidance.finishMap(in: encoder.directory) { summary in
                if let summary = summary { shownModel?.show(summary, engine: .own) }
            }
        }
        guidance.stopLog()
        camera.recordingStopped()
        source.stop()
        guard let encoder = datasetEncoder else { videoComplete?(); return }
        // The rows and the IMU are complete once the encoder's queue is through (`wrapUp` waits
        // for it): only then is the tracker told, so that it reads them as complete.
        let tracker = during
        during = nil
        // Its faults are said once the video is complete, over whatever is shown then.
        encoder.wrapUp { [weak self] in
            DispatchQueue.main.async {
                RecordSessionViewController.sayFaults(of: encoder, over: self)
                videoComplete?()
            }
        }
        tracker?.stop()
        // The rows, the IMU and guidance.csv are complete now; the video is still being closed,
        // which the pass waits for. The preview from the recording is shown at once.
        let model = ResultModel(directory: encoder.directory, afterRecording: true)
        shownModel = model
        showResultPage(model, id: encoder.id)
        model.compute(.own)
        // Kept in the list whatever went wrong: the files are there, and the fault is said.
        saveRecording(started, encoder)
    }

    /// Hands the recording's page to NewSessionView, which shows it in place of this screen:
    /// the same page the list opens, with a Done button that closes it. The page keeps this
    /// controller (for renaming and deleting) as long as it is shown.
    private func showResultPage(_ model: ResultModel, id: UUID) {
        onFinished?(FinishedRecording(model: model,
                                      rename: RecordingRename(current: { self.nameOfRecording(id) },
                                                              apply: { self.renameRecording(id, to: $0) }),
                                      delete: { self.deleteRecording(id, in: model.directory) }))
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
        UprightVideo.forget(directory)
        dataContext.performAndWait {
            let request = Recording.fetchRequest()
            request.predicate = NSPredicate(format: "id == %@", id as CVarArg)
            for recording in (try? dataContext.fetch(request)) ?? [] { dataContext.delete(recording) }
            try? dataContext.save()
        }
        try? FileManager.default.removeItem(at: directory)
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
        // In step with the points the tracker's pictures are drawn (`onTrackedFrame`); this one
        // only if none came for a while (the tracker held up), so the preview never stands still.
        if CACurrentMediaTime() - lastStepPicture > 0.15 {
            renderer?.render(frame: frame, camera: source)
        }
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

    /// An amber edge round the picture while recording, and no way back: leaving the page would
    /// end the recording (the page hides its back button, `onRecording`).
    func showRecordingFrame(_ on: Bool) {
        rgbView.layer.borderWidth = on ? 3 : 0
        onRecording?(on)
        swipesBack(!on)
        settingsButton.isHidden = true   // no settings on this page (18 Dec 2026): loop closing is on the result's page
    }
    
    /// The swipes back, off while recording. They belong to the list's navigation as well, so
    /// those switched off are kept and switched on again also when this page is gone.
    private func swipesBack(_ on: Bool) {
        if on {
            swipesOff.forEach { $0.isEnabled = true }
            swipesOff = []
            return
        }
        var swipes = [navigationController?.interactivePopGestureRecognizer]
        if #available(iOS 26.0, *) { swipes.append(navigationController?.interactiveContentPopGestureRecognizer) }
        swipesOff = swipes.compactMap { $0 }.filter { $0.isEnabled }
        swipesOff.forEach { $0.isEnabled = false }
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
