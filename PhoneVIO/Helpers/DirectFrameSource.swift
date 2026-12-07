//
//  DirectFrameSource.swift
//  PhoneVIO
//
//  Recording with the camera alone (5 Dec 2026): an AVCaptureSession on the rear wide camera,
//  or on the LiDAR camera (the same wide camera together with the LiDAR's depth) when depth is
//  recorded. No ARKit, so no ARKit pose: `arkitPose` is always nil, and the recording says how
//  it was made (capture.json, from `captureInfo()`).
//
//  The pictures are delivered as ARKit delivers capturedImage: in the sensor's orientation
//  (neither turned nor mirrored), 8-bit YCbCr 4:2:0 bi-planar full range, without video
//  stabilisation, and with the time on the host clock.
//
//  Time stamps: a sample buffer's presentation time is on the capture session's
//  synchronizationClock. It is converted to the host time clock, the clock of Core Motion
//  (imu.csv) and of ARFrame.timestamp, so that the pictures and the IMU share one clock as in
//  ARKit mode.
//
//  LiDAR depth may come at a lower rate than the video; a frame without depth of its own has
//  none (nothing is carried over from an earlier frame). The pictures come from AVFoundation's
//  pool of buffers: a buffer kept too long makes AVFoundation drop the frames after it. Such
//  drops are counted (capture.json, "counts"), as are the frames left out here because the main
//  thread is behind.
//
//  The simulator has no camera: everything here is argued from Apple's documentation of
//  AVFoundation and could only be typechecked on the Mac.
//

import Foundation
import AVFoundation
import CoreMedia
import CoreVideo
import ImageIO
import simd

final class DirectFrameSource: NSObject, FrameSource, AVCaptureVideoDataOutputSampleBufferDelegate, AVCaptureDataOutputSynchronizerDelegate {
    let kind: CaptureSourceKind = .direct
    weak var delegate: FrameSourceDelegate?
    let isAvailable: Bool
    let format: FrameSourceFormat
    var captureDevice: AVCaptureDevice? { device }

    private let settings: DirectCameraSettings
    private let device: AVCaptureDevice?
    private let videoFormat: AVCaptureDevice.Format?
    private let frameRate: Int
    /// The depth format set on the device; nil when no depth is recorded.
    private let depthFormat: AVCaptureDevice.Format?

    // Made in init (plain objects; nothing runs until `start`). The session is configured and
    // started on `sessionQueue`; the frames arrive on `outputQueue`.
    private let session = AVCaptureSession()
    private let videoOutput = AVCaptureVideoDataOutput()
    private let depthOutput: AVCaptureDepthDataOutput?
    private let sessionQueue = DispatchQueue(label: "PhoneVIO.DirectFrameSource.session")
    private let outputQueue = DispatchQueue(label: "PhoneVIO.DirectFrameSource.output", qos: .userInitiated)

    // Session queue only.
    private var synchronizer: AVCaptureDataOutputSynchronizer?
    private var configured = false
    private var configurationFailed = false
    private var wantRunning = false
    private var restartedAfterError = false
    private var pressureObservation: NSKeyValueObservation?
    private var lastPressureLevel: AVCaptureDevice.SystemPressureState.Level = .nominal

    // Output queue only: the depth calibration's intrinsics, scaled to the picture, for frames
    // without depth of their own when the picture carries no intrinsics.
    private var lastDepthIntrinsics: simd_float3x3?

    /// Counted from the moment the camera started, for capture.json.
    private struct Counts {
        var framesDelivered = 0
        var framesDroppedByCamera = 0
        var framesDroppedMainBusy = 0
        var depthDropped = 0
        var interruptions = 0
        var intrinsicsFromAttachment = 0
        var intrinsicsFromDepthCalibration = 0
        var intrinsicsFromFieldOfView = 0
        var exposureFromExif = 0
        var exposureFromDevice = 0
    }

    // Under `lock`: read by `captureInfo()` from any thread.
    private let lock = NSLock()
    private var counts = Counts()
    private var applied: [String: Any] = [:]
    private var notes: [String] = []
    /// Frames handed to the main thread and not yet handled there.
    private var inFlight = 0
    /// At most this many frames wait for the main thread; a frame beyond is left out (counted),
    /// so that a busy main thread does not keep AVFoundation's buffers and make it drop frames.
    private static let maxInFlight = 2

    init(settings: DirectCameraSettings) {
        self.settings = settings
        // With depth the LiDAR camera; the wide camera without depth should the LiDAR camera have
        // no 420f format with depth (DirectCameraSettings.camera(for:)).
        let camera = DirectCameraSettings.camera(for: settings)
        let device = camera?.device
        self.device = device
        let chosen = camera?.chosen
        videoFormat = chosen?.format
        frameRate = chosen?.frameRate ?? 0
        var notes: [String] = []

        // Depth only from the LiDAR camera, in a format that has depth: 32-bit float if offered,
        // else 16-bit float (converted to 32-bit metres per frame), the largest.
        var depthFormat: AVCaptureDevice.Format?
        if settings.depth, let device = device, device.deviceType == .builtInLiDARDepthCamera, let format = chosen?.format {
            let depthFormats = format.supportedDepthDataFormats
            func largest(_ type: OSType) -> AVCaptureDevice.Format? {
                depthFormats
                    .filter { CMFormatDescriptionGetMediaSubType($0.formatDescription) == type }
                    .max { a, b in
                        let da = CMVideoFormatDescriptionGetDimensions(a.formatDescription)
                        let db = CMVideoFormatDescriptionGetDimensions(b.formatDescription)
                        return Int(da.width) * Int(da.height) < Int(db.width) * Int(db.height)
                    }
            }
            depthFormat = largest(kCVPixelFormatType_DepthFloat32) ?? largest(kCVPixelFormatType_DepthFloat16)
        }
        self.depthFormat = depthFormat
        if settings.depth && depthFormat == nil && device != nil {
            if camera?.lidarWithoutFormat == true {
                notes.append("LiDAR depth was switched on, but the LiDAR camera offers no 420f format with depth: recorded without depth, from the rear wide camera.")
            } else if device?.deviceType != .builtInLiDARDepthCamera {
                notes.append("LiDAR depth was switched on, but this phone has no rear LiDAR camera: recorded without depth.")
            } else {
                notes.append("LiDAR depth was switched on, but the chosen format has no depth format: recorded without depth.")
            }
        }
        depthOutput = depthFormat == nil ? nil : AVCaptureDepthDataOutput()

        if let format = chosen?.format {
            let dims = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
            self.format = FrameSourceFormat(width: Int(dims.width), height: Int(dims.height),
                                            framesPerSecond: chosen?.frameRate ?? 0, depth: depthFormat != nil)
            let wanted = settings.wantedSize
            if Int(dims.width) != wanted.width || Int(dims.height) != wanted.height {
                notes.append("\(wanted.width) x \(wanted.height) is not offered by this camera: \(dims.width) x \(dims.height) used.")
            }
            if let rate = chosen?.frameRate, rate != settings.wantedFrameRate {
                notes.append("\(settings.wantedFrameRate) frames per second are not offered in this format: \(rate) used.")
            }
        } else {
            self.format = .unknown
            notes.append(device == nil ? "No rear camera found." : "The rear camera offers no format to record from (420f).")
        }
        isAvailable = device != nil && chosen != nil
        self.notes = notes
        super.init()
    }

    deinit {
        // Not stopped by its owner: the session must not keep running without anyone to tell.
        let session = self.session
        sessionQueue.async { if session.isRunning { session.stopRunning() } }
    }

    // MARK: - Start and stop

    func start() {
        switch AVCaptureDevice.authorizationStatus(for: .video) {
        case .authorized:
            sessionQueue.async { [weak self] in
                self?.wantRunning = true
                self?.configureAndRun()
            }
        case .notDetermined:
            sessionQueue.async { [weak self] in self?.wantRunning = true }
            AVCaptureDevice.requestAccess(for: .video) { [weak self] granted in
                guard let self = self else { return }
                self.sessionQueue.async {
                    if granted {
                        // `stop` may have come while the question was on the screen.
                        if self.wantRunning { self.configureAndRun() }
                    } else {
                        self.fail(Self.accessMessage)
                    }
                }
            }
        default:
            fail(Self.accessMessage)
        }
    }

    func stop() {
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            self.wantRunning = false
            if self.session.isRunning { self.session.stopRunning() }
        }
    }

    private static let accessMessage = "Camera access is off for PhoneVIO (Settings > Privacy & Security > Camera)."

    /// Tells the delegate on the main thread.
    private func fail(_ message: String) {
        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            self.delegate?.frameSource(self, didFail: message)
        }
    }

    private func addNote(_ note: String) {
        lock.lock(); notes.append(note); lock.unlock()
    }

    /// Session queue. The first start sets the session and the camera up; later starts only run it.
    private func configureAndRun() {
        guard !configurationFailed else { return }
        if configured {
            if !session.isRunning { session.startRunning() }
            return
        }
        guard let device = device, let videoFormat = videoFormat else {
            configurationFailed = true
            fail("No rear camera could be set up for recording without ARKit.")
            return
        }
        configured = true

        session.beginConfiguration()
        if session.canSetSessionPreset(.inputPriority) {
            // The format is set on the device below, not by a preset.
            session.sessionPreset = .inputPriority
        }
        guard let input = try? AVCaptureDeviceInput(device: device), session.canAddInput(input) else {
            session.commitConfiguration()
            configurationFailed = true
            fail("The rear camera could not be opened for recording without ARKit.")
            return
        }
        session.addInput(input)

        videoOutput.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange]
        videoOutput.alwaysDiscardsLateVideoFrames = true
        guard session.canAddOutput(videoOutput) else {
            session.commitConfiguration()
            configurationFailed = true
            fail("The camera's pictures could not be set up for recording without ARKit.")
            return
        }
        session.addOutput(videoOutput)

        var depthOutputAdded = false
        if let depthOutput = depthOutput {
            // Raw values: no hole filling and no smoothing over time.
            depthOutput.isFilteringEnabled = false
            depthOutput.alwaysDiscardsLateDepthData = true
            if session.canAddOutput(depthOutput) {
                session.addOutput(depthOutput)
                depthOutputAdded = true
                // Picture and depth of the same moment come together; the depth comes at its own
                // (lower) rate, so many pictures have none.
                let synchronizer = AVCaptureDataOutputSynchronizer(dataOutputs: [videoOutput, depthOutput])
                synchronizer.setDelegate(self, queue: outputQueue)
                self.synchronizer = synchronizer
            } else {
                addNote("The depth output could not be added to the session: recorded without depth.")
            }
        }
        if !depthOutputAdded {
            videoOutput.setSampleBufferDelegate(self, queue: outputQueue)
        }

        // The device stays locked until the session runs, so that neither committing the
        // configuration nor starting the session puts back the format and frame rate set here.
        let locked = (try? device.lockForConfiguration()) != nil
        var settingsApplied: [String: Any] = [:]
        if locked {
            settingsApplied = configure(device: device, format: videoFormat, depth: depthOutputAdded)
        } else {
            addNote("The camera could not be locked for configuration: its own settings were used.")
        }

        // The video connection after the format: what it supports (intrinsics with each picture,
        // stabilisation) depends on the device's active format, so it is set up for the format
        // recorded with, not for the one the device had before.
        let connection = videoOutput.connection(with: .video)
        if let connection = connection {
            if connection.isVideoStabilizationSupported {
                // Stabilisation crops and moves the picture from frame to frame: the intrinsics
                // would no longer hold.
                connection.preferredVideoStabilizationMode = .off
            }
            if connection.isVideoRotationAngleSupported(0) {
                // The sensor's own orientation, like ARKit's capturedImage: no turn.
                connection.videoRotationAngle = 0
            }
            if connection.isVideoMirroringSupported {
                connection.automaticallyAdjustsVideoMirroring = false
                connection.isVideoMirrored = false
            }
            if connection.isCameraIntrinsicMatrixDeliverySupported {
                // Each sample buffer then carries the intrinsics of its own picture. Last, after
                // everything that changes the picture's geometry.
                connection.isCameraIntrinsicMatrixDeliveryEnabled = true
            }
        }
        session.commitConfiguration()

        // Should the connection say it supports intrinsics only once the configuration is
        // committed, they are switched on now (the device is still locked, so the format stays).
        if let connection = connection, !connection.isCameraIntrinsicMatrixDeliveryEnabled,
           connection.isCameraIntrinsicMatrixDeliverySupported {
            session.beginConfiguration()
            connection.isCameraIntrinsicMatrixDeliveryEnabled = true
            session.commitConfiguration()
        }
        // Read back only now, for the format and configuration recorded with.
        let intrinsicsDelivery = connection?.isCameraIntrinsicMatrixDeliveryEnabled ?? false
        let rotationAngle = connection.map { Double($0.videoRotationAngle) } ?? 0
        let mirrored = connection?.isVideoMirrored ?? false
        if !intrinsicsDelivery {
            addNote("The camera does not deliver intrinsics with each picture: they come from the depth calibration or the field of view.")
        }

        NotificationCenter.default.addObserver(self, selector: #selector(sessionRuntimeError(_:)),
                                               name: AVCaptureSession.runtimeErrorNotification, object: session)
        NotificationCenter.default.addObserver(self, selector: #selector(sessionWasInterrupted(_:)),
                                               name: AVCaptureSession.wasInterruptedNotification, object: session)
        NotificationCenter.default.addObserver(self, selector: #selector(sessionInterruptionEnded(_:)),
                                               name: AVCaptureSession.interruptionEndedNotification, object: session)
        // The camera's heat and power: ARKit handled them itself. The frame rate is kept as set
        // (lowering it would change the recording); each change of level is written into
        // capture.json, so that drops or a gap from heat can be told from others.
        pressureObservation = device.observe(\.systemPressureState, options: [.initial, .new]) { [weak self] device, _ in
            self?.systemPressureChanged(device.systemPressureState)
        }

        if wantRunning { session.startRunning() }
        if locked { device.unlockForConfiguration() }

        // What the camera is set to, read back from it.
        var applied = settingsApplied
        applied["focus_mode"] = Self.name(of: device.focusMode)
        applied["exposure_mode"] = Self.name(of: device.exposureMode)
        applied["white_balance_mode"] = Self.name(of: device.whiteBalanceMode)
        if let connection = videoOutput.connection(with: .video) {
            applied["video_stabilization"] = connection.isVideoStabilizationSupported
                ? Self.name(of: connection.activeVideoStabilizationMode) : "off"
        } else {
            applied["video_stabilization"] = NSNull()
        }
        applied["geometric_distortion_correction"] = device.isGeometricDistortionCorrectionSupported
            ? device.isGeometricDistortionCorrectionEnabled as Any : NSNull()
        applied["video_hdr"] = device.activeFormat.isVideoHDRSupported ? device.isVideoHDREnabled : false
        applied["low_light_boost"] = device.isLowLightBoostSupported ? device.automaticallyEnablesLowLightBoostWhenAvailable : false
        applied["intrinsics_delivery"] = intrinsicsDelivery
        applied["depth_filtering"] = depthOutputAdded ? (depthOutput?.isFilteringEnabled ?? false) as Any : NSNull()
        applied["color_space"] = Self.name(of: device.activeColorSpace)
        applied["rotation_angle"] = rotationAngle
        applied["mirrored"] = mirrored
        lock.lock()
        self.applied = applied
        lock.unlock()
    }

    /// Sets format, frame rate, focus, exposure and white balance as chosen; the device is locked.
    /// Returns the values set that cannot be read back exactly (the device moves the lens and
    /// changes the exposure later), for "applied".
    private func configure(device: AVCaptureDevice, format: AVCaptureDevice.Format, depth: Bool) -> [String: Any] {
        var applied: [String: Any] = [
            "lens_position": NSNull(), "max_exposure_s": NSNull(), "exposure_duration_s": NSNull(),
            "iso": NSNull(), "exposure_bias_ev": NSNull(),
        ]
        device.activeFormat = format
        if depth, let depthFormat = depthFormat {
            device.activeDepthDataFormat = depthFormat
        }

        // A fixed frame rate (the activeFormat just set resets it to the format's default). The
        // chosen rate lies in one of the format's ranges; should it not, the highest rate is kept.
        let rate = Double(frameRate)
        if frameRate > 0, format.videoSupportedFrameRateRanges.contains(where: { $0.minFrameRate <= rate && rate <= $0.maxFrameRate }) {
            let duration = CMTime(value: 1, timescale: CMTimeScale(frameRate))
            device.activeVideoMinFrameDuration = duration
            device.activeVideoMaxFrameDuration = duration
        } else if let fastest = format.videoSupportedFrameRateRanges.max(by: { $0.maxFrameRate < $1.maxFrameRate }) {
            device.activeVideoMinFrameDuration = fastest.minFrameDuration
            device.activeVideoMaxFrameDuration = fastest.minFrameDuration
            addNote("\(frameRate) frames per second could not be set: \(fastest.maxFrameRate) used.")
        }

        // Nothing that changes the picture from frame to frame behind the method's back.
        if format.isVideoHDRSupported {
            device.automaticallyAdjustsVideoHDREnabled = false
            device.isVideoHDREnabled = false
        }
        if device.isLowLightBoostSupported {
            device.automaticallyEnablesLowLightBoostWhenAvailable = false
        }
        if device.isGeometricDistortionCorrectionSupported {
            device.isGeometricDistortionCorrectionEnabled = false
        }

        // Focus. "Held at the record button" runs autofocus until then; CameraControl holds it.
        let continuousFocus = device.isFocusModeSupported(.continuousAutoFocus)
        switch settings.focus {
        case .manual:
            if device.isLockingFocusWithCustomLensPositionSupported {
                let lens = min(max(settings.lensPosition, 0), 1)
                device.setFocusModeLocked(lensPosition: Float(lens), completionHandler: nil)
                applied["lens_position"] = lens
            } else {
                if continuousFocus { device.focusMode = .continuousAutoFocus }
                addNote("Manual lens position not supported: continuous autofocus used.")
            }
        case .auto, .lockedAtRecordStart:
            if continuousFocus { device.focusMode = .continuousAutoFocus }
        }
        if device.isSmoothAutoFocusSupported {
            device.isSmoothAutoFocusEnabled = false
        }

        // Exposure.
        let shortest = format.minExposureDuration, longest = format.maxExposureDuration
        let continuousExposure = device.isExposureModeSupported(.continuousAutoExposure)
        var automatic = true
        switch settings.exposure {
        case .auto:
            if continuousExposure { device.exposureMode = .continuousAutoExposure }
            device.activeMaxExposureDuration = .invalid     // the camera's own longest exposure
        case .autoCapped:
            if continuousExposure { device.exposureMode = .continuousAutoExposure }
            if settings.maxExposureFraction > 0 {
                let wanted = CMTime(value: 1, timescale: CMTimeScale(settings.maxExposureFraction))
                let cap = CMTimeMaximum(shortest, CMTimeMinimum(wanted, longest))
                device.activeMaxExposureDuration = cap
                applied["max_exposure_s"] = Self.number(CMTimeGetSeconds(cap))
                if CMTimeCompare(cap, wanted) != 0 {
                    addNote("Longest exposure 1/\(settings.maxExposureFraction) s is outside the format's range: \(CMTimeGetSeconds(cap)) s used.")
                }
            } else {
                device.activeMaxExposureDuration = .invalid
                addNote("No longest exposure is set (Longest exposure: the camera decides): automatic exposure without a limit.")
            }
        case .manual:
            if device.isExposureModeSupported(.custom) {
                automatic = false
                // Within the format's range, and no longer than one frame.
                var longestHere = longest
                if frameRate > 0 {
                    longestHere = CMTimeMinimum(longestHere, CMTime(value: 1, timescale: CMTimeScale(frameRate)))
                }
                let wanted = CMTime(seconds: settings.exposureDuration, preferredTimescale: 1_000_000_000)
                let duration = CMTimeMaximum(shortest, CMTimeMinimum(wanted, longestHere))
                let iso = min(max(Float(settings.iso), format.minISO), format.maxISO)
                device.setExposureModeCustom(duration: duration, iso: iso, completionHandler: nil)
                applied["exposure_duration_s"] = Self.number(CMTimeGetSeconds(duration))
                applied["iso"] = Double(iso)
                if abs(CMTimeGetSeconds(duration) - settings.exposureDuration) > 1e-9 {
                    addNote("Exposure \(settings.exposureDuration) s is outside the format's range or longer than one frame: \(CMTimeGetSeconds(duration)) s used.")
                }
                // Against the range in Double: a value in range that Float cannot hold exactly is no note.
                if min(max(settings.iso, Double(format.minISO)), Double(format.maxISO)) != settings.iso {
                    addNote("ISO \(settings.iso) is outside the format's range: \(iso) used.")
                }
            } else {
                if continuousExposure { device.exposureMode = .continuousAutoExposure }
                addNote("Manual exposure not supported: continuous automatic exposure used.")
            }
        }
        if automatic {
            let bias = min(max(Float(settings.exposureBias), device.minExposureTargetBias), device.maxExposureTargetBias)
            device.setExposureTargetBias(bias, completionHandler: nil)
            applied["exposure_bias_ev"] = Double(bias)
            if min(max(settings.exposureBias, Double(device.minExposureTargetBias)), Double(device.maxExposureTargetBias)) != settings.exposureBias {
                addNote("Exposure compensation \(settings.exposureBias) EV is outside the camera's range: \(bias) EV used.")
            }
        }

        // White balance: automatic; "Held at the record button" is held by CameraControl.
        if device.isWhiteBalanceModeSupported(.continuousAutoWhiteBalance) {
            device.whiteBalanceMode = .continuousAutoWhiteBalance
        }
        return applied
    }

    // MARK: - Session events

    /// Restarts once; a second error ends the camera with its description. Posted on any thread.
    @objc private func sessionRuntimeError(_ notification: Notification) {
        let error = notification.userInfo?[AVCaptureSessionErrorKey] as? NSError
        let description = error?.localizedDescription ?? "unknown error"
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            if !self.restartedAfterError {
                self.restartedAfterError = true
                self.addNote("The capture session failed (\(description)) and was restarted.")
                if self.wantRunning { self.session.startRunning() }
            } else {
                self.addNote("The capture session failed again (\(description)).")
                self.fail("The camera stopped: \(description)")
            }
        }
    }

    /// Counted, and noted with its reason and host time: the session resumes by itself when the
    /// interruption ends.
    @objc private func sessionWasInterrupted(_ notification: Notification) {
        lock.lock(); counts.interruptions += 1; lock.unlock()
        var reason = "unknown"
        if let raw = notification.userInfo?[AVCaptureSessionInterruptionReasonKey] as? Int,
           let known = AVCaptureSession.InterruptionReason(rawValue: raw) {
            reason = Self.name(of: known)
        }
        addNote("The capture session was interrupted (\(reason)) at host time \(Self.hostNow()) s.")
    }

    @objc private func sessionInterruptionEnded(_ notification: Notification) {
        addNote("The capture session's interruption ended at host time \(Self.hostNow()) s.")
    }

    /// Any thread (KVO). Each change of level, with its factors and host time; nominal at the
    /// start is not noted.
    private func systemPressureChanged(_ state: AVCaptureDevice.SystemPressureState) {
        lock.lock()
        let changed = state.level != lastPressureLevel
        lastPressureLevel = state.level
        lock.unlock()
        guard changed else { return }
        addNote("System pressure \(state.level.rawValue) (\(Self.names(of: state.factors))) at host time \(Self.hostNow()) s; the frame rate was kept.")
    }

    /// Now on the host time clock, in s: the clock of the frames' timestamps.
    private static func hostNow() -> Double {
        CMTimeGetSeconds(CMClockGetTime(CMClockGetHostTimeClock()))
    }

    private static func names(of factors: AVCaptureDevice.SystemPressureState.Factors) -> String {
        var names: [String] = []
        if factors.contains(.systemTemperature) { names.append("system temperature") }
        if factors.contains(.peakPower) { names.append("peak power") }
        if factors.contains(.depthModuleTemperature) { names.append("depth module temperature") }
        if factors.contains(.cameraTemperature) { names.append("camera temperature") }
        return names.isEmpty ? "no factor given" : names.joined(separator: ", ")
    }

    private static func name(of reason: AVCaptureSession.InterruptionReason) -> String {
        switch reason {
        case .videoDeviceNotAvailableInBackground: return "app in the background"
        case .audioDeviceInUseByAnotherClient: return "audio in use by another app"
        case .videoDeviceInUseByAnotherClient: return "camera in use by another app"
        case .videoDeviceNotAvailableWithMultipleForegroundApps: return "several apps in the foreground"
        case .videoDeviceNotAvailableDueToSystemPressure: return "system pressure (heat)"
        default: return "reason \(reason.rawValue)"
        }
    }

    // MARK: - Frames (output queue)

    func captureOutput(_ output: AVCaptureOutput, didOutput sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        handle(sampleBuffer, depth: nil, depthTime: nil)
    }

    func captureOutput(_ output: AVCaptureOutput, didDrop sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        lock.lock(); counts.framesDroppedByCamera += 1; lock.unlock()
    }

    func dataOutputSynchronizer(_ synchronizer: AVCaptureDataOutputSynchronizer, didOutput collection: AVCaptureSynchronizedDataCollection) {
        var depth: AVDepthData?
        var depthTime: CMTime?
        if let depthOutput = depthOutput, let synced = collection.synchronizedData(for: depthOutput) as? AVCaptureSynchronizedDepthData {
            if synced.depthDataWasDropped {
                lock.lock(); counts.depthDropped += 1; lock.unlock()
            } else {
                depth = synced.depthData
                depthTime = synced.timestamp
            }
        }
        // No video in the collection: a depth picture alone, not a frame.
        guard let video = collection.synchronizedData(for: videoOutput) as? AVCaptureSynchronizedSampleBufferData else { return }
        if video.sampleBufferWasDropped {
            lock.lock(); counts.framesDroppedByCamera += 1; lock.unlock()
            return
        }
        handle(video.sampleBuffer, depth: depth, depthTime: depthTime)
    }

    private enum IntrinsicsSource { case attachment, depthCalibration, fieldOfView }

    /// Makes the CameraFrame and hands it to the main thread, unless two frames are waiting there.
    private func handle(_ sampleBuffer: CMSampleBuffer, depth: AVDepthData?, depthTime: CMTime?) {
        lock.lock()
        if inFlight >= Self.maxInFlight {
            counts.framesDroppedMainBusy += 1
            lock.unlock()
            return
        }
        inFlight += 1
        lock.unlock()

        guard let image = CMSampleBufferGetImageBuffer(sampleBuffer) else {
            lock.lock(); inFlight -= 1; counts.framesDroppedByCamera += 1; lock.unlock()
            return
        }
        let width = CVPixelBufferGetWidth(image), height = CVPixelBufferGetHeight(image)

        // The presentation time is on the session's synchronizationClock: to the host clock,
        // the clock of Core Motion and ARFrame.timestamp.
        let clock = session.synchronizationClock
        let timestamp = FrameDisplay.hostSeconds(CMSampleBufferGetPresentationTimeStamp(sampleBuffer), from: clock)

        // Depth of this moment, as 32-bit float metres.
        var frameDepth: FrameDepth?
        var calibration: AVCameraCalibrationData?
        if let depth = depth {
            let metres = depth.depthDataType == kCVPixelFormatType_DepthFloat32
                ? depth : depth.converting(toDepthDataType: kCVPixelFormatType_DepthFloat32)
            frameDepth = FrameDepth(
                depthMap: metres.depthDataMap,
                confidenceMap: nil,     // AVDepthData has no confidence per pixel; none is made up
                timestamp: depthTime.map { FrameDisplay.hostSeconds($0, from: clock) },
                accuracyAbsolute: depth.depthDataAccuracy == .absolute,
                qualityHigh: depth.depthDataQuality == .high,
                filtered: depth.isDepthDataFiltered)
            calibration = metres.cameraCalibrationData ?? depth.cameraCalibrationData
            if let calibration = calibration {
                lastDepthIntrinsics = Self.scaled(calibration.intrinsicMatrix, from: calibration.intrinsicMatrixReferenceDimensions,
                                                  toWidth: width, height: height)
            }
        }

        // Intrinsics: the picture's own (attachment), else the depth calibration's, else the field of view.
        let intrinsics: simd_float3x3
        let intrinsicsSource: IntrinsicsSource
        if let data = CMGetAttachment(sampleBuffer, key: kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix, attachmentModeOut: nil) as? Data,
           data.count >= MemoryLayout<matrix_float3x3>.size {
            // A matrix_float3x3, column-major like ARKit's camera.intrinsics, in pixels of this buffer.
            intrinsics = data.withUnsafeBytes { $0.loadUnaligned(as: matrix_float3x3.self) }
            intrinsicsSource = .attachment
        } else if let fromDepth = lastDepthIntrinsics {
            intrinsics = fromDepth
            intrinsicsSource = .depthCalibration
        } else {
            let fov = Double(videoFormat?.videoFieldOfView ?? 0) * .pi / 180
            let f = fov > 0 ? Float((Double(width) / 2) / tan(fov / 2)) : Float(width)
            intrinsics = simd_float3x3(columns: (SIMD3<Float>(f, 0, 0), SIMD3<Float>(0, f, 0),
                                                 SIMD3<Float>(Float(width) / 2, Float(height) / 2, 1)))
            intrinsicsSource = .fieldOfView
        }

        // Exposure and ISO of this picture (Exif attachment), else the device's at delivery.
        var exposure: TimeInterval?
        var iso: Float?
        var exposureFromExif = false
        if let exif = CMGetAttachment(sampleBuffer, key: kCGImagePropertyExifDictionary, attachmentModeOut: nil) as? [String: Any] {
            if let time = (exif[kCGImagePropertyExifExposureTime as String] as? NSNumber)?.doubleValue, time > 0 {
                exposure = time
                exposureFromExif = true
            }
            if let ratings = exif[kCGImagePropertyExifISOSpeedRatings as String] as? [NSNumber], let first = ratings.first {
                iso = first.floatValue
            }
        }
        if exposure == nil, let device = device {
            let seconds = CMTimeGetSeconds(device.exposureDuration)
            if seconds.isFinite && seconds > 0 { exposure = seconds }
        }
        if iso == nil, let device = device {
            iso = device.iso
        }

        let frame = CameraFrame(
            image: image,
            timestamp: timestamp,
            intrinsics: intrinsics,
            exposureDuration: exposure,
            iso: iso,
            lensPosition: device?.lensPosition,
            depth: frameDepth,
            arkitPose: nil,             // no ARKit, no pose: never anything in its place
            lensDistortionCenter: calibration?.lensDistortionCenter,
            lensDistortionLookupTable: calibration?.lensDistortionLookupTable)

        lock.lock()
        counts.framesDelivered += 1
        switch intrinsicsSource {
        case .attachment: counts.intrinsicsFromAttachment += 1
        case .depthCalibration: counts.intrinsicsFromDepthCalibration += 1
        case .fieldOfView: counts.intrinsicsFromFieldOfView += 1
        }
        if exposureFromExif { counts.exposureFromExif += 1 } else { counts.exposureFromDevice += 1 }
        lock.unlock()

        // In the order taken: the output queue is serial and the main queue keeps the order.
        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            self.delegate?.frameSource(self, didOutput: frame)
            self.lock.lock(); self.inFlight -= 1; self.lock.unlock()
        }
    }

    /// Intrinsics given for `reference` (the calibration's size, usually the whole 4:3 sensor) in
    /// pixels of a picture of width x height. A picture of another shape (16:9, say) is the
    /// sensor scaled and cropped about its centre, not stretched: one scale for both axes (the
    /// larger, so that the scaled sensor covers the picture), and the centre moved by half of
    /// what is cut off.
    private static func scaled(_ k: matrix_float3x3, from reference: CGSize, toWidth width: Int, height: Int) -> simd_float3x3 {
        guard reference.width > 0, reference.height > 0 else { return k }
        let w = Double(width), h = Double(height), rw = Double(reference.width), rh = Double(reference.height)
        let scale = max(w / rw, h / rh)
        let s = Float(scale)
        var m = k
        m.columns.0.x *= s
        m.columns.1.y *= s
        m.columns.2.x = m.columns.2.x * s - Float((rw * scale - w) / 2)
        m.columns.2.y = m.columns.2.y * s - Float((rh * scale - h) / 2)
        return m
    }

    // MARK: - Display and capture.json

    func displayTransform(for orientation: FrameDisplayOrientation, viewportSize: CGSize) -> CGAffineTransform {
        FrameDisplay.transform(imageSize: format.size, orientation: orientation, viewportSize: viewportSize)
    }

    /// capture.json without "recording" (DatasetEncoder adds it). Any thread, before and after start.
    func captureInfo() -> [String: Any]? {
        lock.lock()
        let counts = self.counts
        let applied = self.applied
        let notes = self.notes
        lock.unlock()

        var info: [String: Any] = [
            "format_version": FrameSourceFiles.captureFormatVersion,
            "source": CaptureSourceKind.direct.rawValue,
            "clock": "host",
            "timestamps": "presentation time of each sample buffer, converted from the capture session's synchronizationClock to the host time clock, in seconds: the clock of Core Motion (imu.csv)",
            "app": [
                "version": Bundle.main.infoDictionary?["CFBundleShortVersionString"] as? String ?? "",
                "build": Bundle.main.infoDictionary?["CFBundleVersion"] as? String ?? "",
            ],
            "phone": ["model": Self.model(), "system_version": Self.systemVersion()],
            "settings": settings.json(),
            "notes": notes,
        ]

        if let device = device {
            info["device"] = [
                "type": device.deviceType.rawValue,
                "position": "back",
                "name": device.localizedName,
                "unique_id": device.uniqueID,
                "lidar": device.deviceType == .builtInLiDARDepthCamera,
            ] as [String: Any]
        } else {
            info["device"] = NSNull()
        }

        if let format = videoFormat {
            let dims = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
            var depthInfo: Any = NSNull()
            if let depthFormat = depthFormat {
                let d = CMVideoFormatDescriptionGetDimensions(depthFormat.formatDescription)
                depthInfo = ["width": Int(d.width), "height": Int(d.height),
                             "pixel_format": Self.fourCC(CMFormatDescriptionGetMediaSubType(depthFormat.formatDescription))] as [String: Any]
            }
            info["format"] = [
                "width": Int(dims.width),
                "height": Int(dims.height),
                "pixel_format": Self.fourCC(CMFormatDescriptionGetMediaSubType(format.formatDescription)),
                "frame_rate": frameRate,
                "frame_rate_ranges": format.videoSupportedFrameRateRanges.map { [Self.number($0.minFrameRate), Self.number($0.maxFrameRate)] },
                "field_of_view_deg": Self.number(Double(format.videoFieldOfView)),
                "binned": format.isVideoBinned,
                "video_hdr_supported": format.isVideoHDRSupported,
                "exposure_range_s": [Self.number(CMTimeGetSeconds(format.minExposureDuration)), Self.number(CMTimeGetSeconds(format.maxExposureDuration))],
                "iso_range": [Self.number(Double(format.minISO)), Self.number(Double(format.maxISO))],
                "depth_format": depthInfo,
            ] as [String: Any]
        } else {
            info["format"] = NSNull()
        }

        // Before the camera is set up (or if it could not be), nothing has been applied yet.
        let appliedKeys = ["focus_mode", "lens_position", "exposure_mode", "max_exposure_s", "exposure_duration_s", "iso",
                           "exposure_bias_ev", "white_balance_mode", "video_stabilization", "geometric_distortion_correction",
                           "video_hdr", "low_light_boost", "intrinsics_delivery", "depth_filtering", "color_space",
                           "rotation_angle", "mirrored"]
        var appliedOut: [String: Any] = [:]
        for key in appliedKeys { appliedOut[key] = applied[key] ?? NSNull() }
        info["applied"] = appliedOut

        func perFrame(_ parts: [(String, Int)]) -> Any {
            let used = parts.filter { $0.1 > 0 }
            if used.isEmpty { return NSNull() }
            return used.count == 1 ? used[0].0 : "mixed"
        }
        info["per_frame"] = [
            "intrinsics": perFrame([("attachment", counts.intrinsicsFromAttachment),
                                    ("depth_calibration", counts.intrinsicsFromDepthCalibration),
                                    ("field_of_view", counts.intrinsicsFromFieldOfView)]),
            "exposure": perFrame([("exif", counts.exposureFromExif), ("device", counts.exposureFromDevice)]),
        ]
        info["counts"] = [
            "frames_delivered": counts.framesDelivered,
            "frames_dropped_by_camera": counts.framesDroppedByCamera,
            "frames_dropped_main_busy": counts.framesDroppedMainBusy,
            "depth_dropped": counts.depthDropped,
            "interruptions": counts.interruptions,
            "intrinsics_from_attachment": counts.intrinsicsFromAttachment,
            "intrinsics_from_depth_calibration": counts.intrinsicsFromDepthCalibration,
            "intrinsics_from_field_of_view": counts.intrinsicsFromFieldOfView,
            "exposure_from_exif": counts.exposureFromExif,
            "exposure_from_device": counts.exposureFromDevice,
        ]
        return info
    }

    // MARK: - Helpers

    /// JSON has no NaN or infinity (an invalid CMTime gives NaN): null instead.
    private static func number(_ x: Double) -> Any { x.isFinite ? x : NSNull() }

    private static func fourCC(_ code: FourCharCode) -> String {
        let bytes = [UInt8((code >> 24) & 0xff), UInt8((code >> 16) & 0xff), UInt8((code >> 8) & 0xff), UInt8(code & 0xff)]
        return String(decoding: bytes, as: UTF8.self)
    }

    /// The model's identifier, as "iPhone17,1".
    private static func model() -> String {
        var info = utsname()
        uname(&info)
        return withUnsafeBytes(of: &info.machine) { String(decoding: $0.prefix { $0 != 0 }, as: UTF8.self) }
    }

    /// As "26.1" (with the patch number when there is one).
    private static func systemVersion() -> String {
        let v = ProcessInfo.processInfo.operatingSystemVersion
        return v.patchVersion > 0 ? "\(v.majorVersion).\(v.minorVersion).\(v.patchVersion)" : "\(v.majorVersion).\(v.minorVersion)"
    }

    private static func name(of mode: AVCaptureDevice.FocusMode) -> String {
        switch mode {
        case .locked: return "locked"
        case .autoFocus: return "auto"
        case .continuousAutoFocus: return "continuous_auto"
        @unknown default: return "unknown"
        }
    }

    private static func name(of mode: AVCaptureDevice.ExposureMode) -> String {
        switch mode {
        case .locked: return "locked"
        case .autoExpose: return "auto"
        case .continuousAutoExposure: return "continuous_auto"
        case .custom: return "custom"
        @unknown default: return "unknown"
        }
    }

    private static func name(of mode: AVCaptureDevice.WhiteBalanceMode) -> String {
        switch mode {
        case .locked: return "locked"
        case .autoWhiteBalance: return "auto"
        case .continuousAutoWhiteBalance: return "continuous_auto"
        @unknown default: return "unknown"
        }
    }

    private static func name(of mode: AVCaptureVideoStabilizationMode) -> String {
        switch mode {
        case .off: return "off"
        case .standard: return "standard"
        case .cinematic: return "cinematic"
        case .cinematicExtended: return "cinematic_extended"
        case .auto: return "auto"
        default: return "other_\(mode.rawValue)"
        }
    }

    private static func name(of space: AVCaptureColorSpace) -> String {
        switch space {
        case .sRGB: return "sRGB"
        case .P3_D65: return "P3_D65"
        case .HLG_BT2020: return "HLG_BT2020"
        case .appleLog: return "AppleLog"
        default: return "other_\(space.rawValue)"
        }
    }
}
