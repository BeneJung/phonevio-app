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
import ARKit
import CoreData
import CoreMotion

let FpsDividers: [Int] = [1, 2, 4, 12, 60]
let AvailableFpsSettings: [Int] = FpsDividers.map { Int(60 / $0) }
let FpsUserDefaultsKey: String = "FPS"
/// Whether the depth of the LiDAR scanner is recorded on phones that have one. Off unless
/// switched on: neither odometry uses it, and a recording is the same on every iPhone.
let LidarDepthUserDefaultsKey: String = "RecordLidarDepth"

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

class RecordSessionViewController : UIViewController, ARSessionDelegate {
    private var unsupported: Bool = false
    private var hasDepth: Bool = false
    private var arConfiguration: ARWorldTrackingConfiguration?
    private let session = ARSession()
    private let motionManager = CMMotionManager()
    private var renderer: CameraRenderer?
    private var updateLabelTimer: Timer?
    private var startedRecording: Date?
    private var dataContext: NSManagedObjectContext!
    private var datasetEncoder: DatasetEncoder?
    private let imuOperationQueue = OperationQueue()
    private var chosenFpsSetting: Int = 0
    private let guidance = LiveGuidance()
    // Camera and IMU from before the recording, for the pass over the finished recording:
    // the live odometry starts when this screen opens, and that pass must not have less.
    private let preroll = PrerollRecorder()
    private var lastFrameTime: Double = 0   // time stamp of the last camera frame (main thread)
    private var hold: HoldOrientation = .portrait
    private let camera = CameraControl()
    private let viewButton = UIButton(type: .system)
    private var resultView: MapResultView?
    private var results: ResultCoordinator?
    @IBOutlet private var rgbView: MetalView!
    @IBOutlet private var depthView: MetalView!
    @IBOutlet private var recordButton: RecordButton!
    @IBOutlet private var timeLabel: UILabel!
    @IBOutlet weak var fpsButton: UIButton!
    var dismissFunction: Optional<() -> Void> = Optional.none
    
    func setDismissFunction(_ fn: Optional<() -> Void>) {
        self.dismissFunction = fn
    }
    override func viewWillAppear(_ animated: Bool) {
        self.chosenFpsSetting = UserDefaults.standard.integer(forKey: FpsUserDefaultsKey)
        updateFpsSetting()
    }

    override func viewDidLoad() {
        guard let appDelegate = UIApplication.shared.delegate as? AppDelegate else { return }
        self.dataContext = appDelegate.persistentContainer.newBackgroundContext()
        self.renderer = CameraRenderer(rgbLayer: rgbView.layer, depthLayer: depthView.layer)

        depthView.addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(viewTapped)))
        rgbView.addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(viewTapped)))
        
        setViewProperties()
        session.delegate = self

        recordButton.setCallback { (recording: Bool) in
            self.toggleRecording(recording)
        }
        fpsButton.layer.masksToBounds = true
        fpsButton.layer.cornerRadius = 12.0
        
        imuOperationQueue.qualityOfService = .userInitiated
        // One sample at a time: accelerometer and gyro handlers share the IMU file and the
        // pairing of samples, which are not safe to use from two threads at once.
        imuOperationQueue.maxConcurrentOperationCount = 1
        guidance.install(in: self.view, above: fpsButton)
        // The focus lock is in the settings, not here: on this screen it was switched off by
        // a stray tap, and the lens then moved through a whole recording unnoticed.
        installViewButton(above: guidance.settingButton)
        // The time label hugs its text, so it can be turned in place.
        timeLabel.constraints.first { $0.firstAttribute == .width && $0.secondItem == nil }?.isActive = false
        guidance.onOrientation = { [weak self] orientation in
            self?.hold = orientation
            self?.applyHold(animated: true)
        }
    }

    /// Opens what can be changed about the look of this screen (the same controls as in the settings).
    private func installViewButton(above anchor: UIView) {
        viewButton.translatesAutoresizingMaskIntoConstraints = false
        viewButton.titleLabel?.font = UIFont(name: "CourierNewPSMT", size: 15)
        viewButton.setTitle("View", for: .normal)
        viewButton.setTitleColor(.white, for: .normal)
        viewButton.backgroundColor = UIColor.black.withAlphaComponent(0.55)
        viewButton.layer.cornerRadius = 12
        viewButton.layer.masksToBounds = true
        viewButton.contentEdgeInsets = UIEdgeInsets(top: 5, left: 12, bottom: 5, right: 12)
        viewButton.accessibilityLabel = "Appearance of this screen"
        viewButton.addTarget(self, action: #selector(viewButtonTapped), for: .touchUpInside)
        view.addSubview(viewButton)
        NSLayoutConstraint.activate([
            viewButton.leadingAnchor.constraint(equalTo: anchor.leadingAnchor),
            viewButton.bottomAnchor.constraint(equalTo: anchor.topAnchor, constant: -8),
        ])
    }

    @objc private func viewButtonTapped() {
        var page: UIViewController?
        let host = UIHostingController(rootView: AppearanceSheet { page?.dismiss(animated: true) })
        page = host
        if let sheet = host.sheetPresentationController {
            sheet.detents = [.medium()]   // the camera picture stays visible above it
            sheet.prefersGrabberVisible = true
        }
        present(host, animated: true)
    }

    override func viewDidLayoutSubviews() {
        super.viewDidLayoutSubviews()
        applyHold(animated: false)
    }

    /// The screen stays in portrait and the camera picture with it. Texts and buttons are
    /// turned to face the person, and in landscape moved into the strip beside the picture.
    private func applyHold(animated: Bool) {
        guard isViewLoaded else { return }
        let picture = depthView.frame.intersection(view.bounds)
        if picture.isEmpty { return }
        let toggle = guidance.settingButton
        let controls: [UIView] = [fpsButton, timeLabel, toggle, viewButton]
        let hold = self.hold
        let stripMiddle = (picture.maxY + view.bounds.maxY - view.safeAreaInsets.bottom) / 2
        let safe = view.bounds.inset(by: view.safeAreaInsets)
        let change = {
            self.guidance.layout(over: picture, whole: self.depthView.frame, orientation: hold)
            self.resultView?.layout(in: safe, orientation: hold)
            if hold == .portrait {
                controls.forEach { $0.transform = .identity }
                return
            }
            // Turned first, then moved (the shift is in screen coordinates).
            func place(_ v: UIView, x: CGFloat) {
                v.transform = CGAffineTransform(translationX: x - v.center.x, y: stripMiddle - v.center.y)
                    .rotated(by: hold.angle)
            }
            place(self.fpsButton, x: self.fpsButton.center.x)
            place(self.timeLabel, x: self.timeLabel.center.x)
            place(toggle, x: self.fpsButton.center.x + self.fpsButton.bounds.height / 2 + 10 + toggle.bounds.height / 2)
            place(self.viewButton, x: self.timeLabel.center.x - self.timeLabel.bounds.height / 2 - 10 - self.viewButton.bounds.height / 2)
        }
        if animated {
            UIView.animate(withDuration: 0.25, animations: change)
        } else {
            change()
        }
    }

    override func viewDidDisappear(_ animated: Bool) {
        preroll.discard()
        session.pause();
        stopRawIMU()
        guidance.stopLog()
        camera.recordingStopped()
        results?.cancel()
    }

    override func viewWillDisappear(_ animated: Bool) {
        updateLabelTimer?.invalidate()
        datasetEncoder = nil
    }

    override func viewDidAppear(_ animated: Bool) {
        startSession()
    }

    private func startSession() {
        let config = ARWorldTrackingConfiguration()
        arConfiguration = config
        if !ARWorldTrackingConfiguration.isSupported {
            print("AR is not supported.")
            unsupported = true
        } else {
            // Depth is optional: devices without LiDAR record RGB, odometry and IMU only.
            hasDepth = ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
                && UserDefaults.standard.bool(forKey: LidarDepthUserDefaultsKey)
            if hasDepth {
                config.frameSemantics.insert(.sceneDepth)
            } else {
                renderer?.renderMode = RenderMode.rgb
                rgbView.isHidden = false
                depthView.isHidden = true
            }
            session.run(config)
            // The live guidance needs the gyro before the recording starts.
            startRawIMU()
            // The odometry starts now, so that the map is there when the recording starts.
            guidance.startWarmup()
            preroll.start(configuration: config, fpsDivider: FpsDividers[chosenFpsSetting])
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
        if unsupported {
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
        updateTime()
        updateLabelTimer = Timer.scheduledTimer(withTimeInterval: 1, repeats: true) { _ in
            self.updateTime()
        }
        datasetEncoder = DatasetEncoder(arConfiguration: arConfiguration!, fpsDivider: FpsDividers[chosenFpsSetting])
        if let encoder = datasetEncoder {
            // What is still needed from before goes into the recording's folder (preroll/).
            let keepSince = preroll.handOver(to: encoder.directory, neededSince: guidance.neededSince)
            guidance.startLog(in: encoder.directory, recordingFrom: lastFrameTime, keepSince: keepSince)
            camera.droppedFrames = { [weak encoder] in encoder?.droppedFrames ?? 0 }
            camera.recordingStarted(in: encoder.directory)
        }
    }

    private func stopRecording() {
        guard let started = self.startedRecording else {
            print("Hasn't started recording. Something is wrong.")
            return
        }
        startedRecording = nil
        updateLabelTimer?.invalidate()
        updateLabelTimer = nil
        // Stop IMU updates
        stopRawIMU()
        // What the phone worked out itself is shown before the screen closes: the preview
        // from the recording at once, then whatever is set to start by itself (the full
        // result of our own odometry, ORB-SLAM3), one after the other.
        var showsResult = false
        if let encoder = datasetEncoder, encoder.status == .allGood {
            showsResult = true
            let result = MapResultView()
            result.directory = encoder.directory
            // The video is still being closed at this point; the computations wait for it.
            let coordinator = ResultCoordinator(view: result, directory: encoder.directory, waitForVideo: 20)
            results = coordinator
            result.onDone = { [weak self] in
                self?.results?.cancel()
                self?.dismissFunction?()
            }
            view.addSubview(result)
            resultView = result
            applyHold(animated: false)
            guidance.finishMap(in: encoder.directory) { [weak result] summary in
                if let summary = summary { result?.show(summary, engine: .own) }
            }
            session.pause()
            for engine in ResultEngine.available where ResultSettings.startsByItself(engine) { coordinator.compute(engine) }
        }
        guidance.stopLog()
        camera.recordingStopped()
        datasetEncoder?.wrapUp()
        if let encoder = datasetEncoder {
            switch encoder.status {
                case .allGood:
                    saveRecording(started, encoder)
                case .videoEncodingError:
                    showError()
                case .directoryCreationError:
                    showError()
            }
        } else {
            print("No dataset encoder. Something is wrong.")
        }
        if !showsResult { self.dismissFunction?() }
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
        } catch let error as NSError {
            print("Could not save recording. \(error), \(error.userInfo)")
        }
    }

    private func showError() {
        let controller = UIAlertController(title: "Error",
            message: "Something went wrong when encoding video. This should not have happened. You might want to file a bug report.",
            preferredStyle: .alert)
        controller.addAction(UIAlertAction(title: NSLocalizedString("OK", comment: "Default Action"), style: .default, handler: { _ in
            self.dismiss(animated: true, completion: nil)
        }))
        self.present(controller, animated: true, completion: nil)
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
    
    @IBAction func fpsButtonTapped() {
        chosenFpsSetting = (chosenFpsSetting + 1) % AvailableFpsSettings.count
        updateFpsSetting()
        UserDefaults.standard.set(chosenFpsSetting, forKey: FpsUserDefaultsKey)
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        self.renderer!.render(frame: frame)
        guidance.add(frame: frame)
        defer { lastFrameTime = frame.timestamp }
        if startedRecording == nil { preroll.add(frame: frame, neededSince: guidance.neededSince) }
        if startedRecording != nil {
            if let encoder = datasetEncoder {
                encoder.add(frame: frame)
            } else {
                print("There is no video encoder. That can't be good.")
            }
        }
    }

    private func setViewProperties() {
        self.view.backgroundColor = UIColor(named: "BackgroundColor")
    }
    
    private func updateFpsSetting() {
        let fps = AvailableFpsSettings[chosenFpsSetting]
        let buttonLabel: String = "\(fps) fps"
        fpsButton.setTitle(buttonLabel, for: UIControl.State.normal)
    }
    
    private func showUnsupportedAlert() {
        let alert = UIAlertController(title: "Unsupported device", message: "This device doesn't seem to have the required level of ARKit support.", preferredStyle: .alert)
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
