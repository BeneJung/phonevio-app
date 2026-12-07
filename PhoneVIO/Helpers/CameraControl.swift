//
//  CameraControl.swift
//  PhoneVIO
//
//  Keeps the camera's focus (and, if chosen, exposure and white balance) fixed while
//  recording. With autofocus the lens moves during a recording and the camera's focal
//  length changes with it; a fixed lens gives one set of intrinsics per recording.
//
//  The lens is not put at a preset distance: autofocus runs as usual before the recording
//  and the lens is held where it is when the recording starts. So nothing has to be set
//  up, and close objects are sharp as well as rooms.
//
//  Also writes camera.csv into the recording, once per second: what the camera was set to,
//  how much memory the app uses and how many frames were left out, so all three can be
//  checked afterwards.
//
//  With the camera alone (5 Dec 2026; `direct` set) its own settings apply instead of CameraLock:
//  focus and white balance are each held at the record button if chosen so, exposure never (it is
//  set when the camera starts, the cap included, by DirectFrameSource). camera.csv is the same.
//

import AVFoundation

let CameraLockUserDefaultsKey: String = "CameraLock"
/// The longest time the camera may expose one picture, as 1 / this many seconds; 0: the
/// camera decides. In dim light the camera lengthens the exposure and every picture is
/// smeared by the hand's motion; a cap keeps the pictures sharp and makes them noisier
/// (the camera raises its gain instead).
let MaxExposureUserDefaultsKey: String = "MaxExposure"

enum CameraLock: Int {
    case focus = 0          // default
    case focusAndExposure
    case off

    var title: String {
        switch self {
        case .focus: return "Lock focus"
        case .focusAndExposure: return "Lock foc+exp"
        case .off: return "Lock off"
        }
    }

    var next: CameraLock { CameraLock(rawValue: rawValue + 1) ?? .focus }
}

final class CameraControl {
    private var recording = false
    private var settle: Timer?
    private var logTimer: Timer?
    private var log: FileHandle?
    private var focusHeld = false
    private var exposureHeld = false
    private var whiteBalanceHeld = false     // the camera alone only
    /// Frames the encoder has left out so far in this recording; asked once per second.
    var droppedFrames: (() -> Int)?

    /// The camera the frames come from (`FrameSource.captureDevice`), set by the recording screen
    /// when its source starts: ARKit's configurable primary camera, or the device of the camera
    /// alone. Nil where there is none (the simulator).
    var device: AVCaptureDevice?
    /// The settings of the camera alone; nil: ARKit (CameraLock and the exposure cap, as before).
    var direct: DirectCameraSettings?

    var available: Bool { device != nil }

    private var capped = false

    /// Applies the cap on the exposure time from the settings. Call when the camera starts:
    /// the pictures from before the recording are then taken the same way.
    func applyExposureCap() {
        if direct != nil { return }   // the camera alone applies its own when it starts
        let fraction = UserDefaults.standard.integer(forKey: MaxExposureUserDefaultsKey)
        guard fraction > 0, let device = device, (try? device.lockForConfiguration()) != nil else { return }
        defer { device.unlockForConfiguration() }
        let wanted = CMTime(value: 1, timescale: CMTimeScale(fraction))
        let shortest = device.activeFormat.minExposureDuration, longest = device.activeFormat.maxExposureDuration
        device.activeMaxExposureDuration = CMTimeMaximum(shortest, CMTimeMinimum(wanted, longest))
        capped = true
    }

    /// Back to the camera's own choice.
    func removeExposureCap() {
        if direct != nil { return }
        guard capped, let device = device, (try? device.lockForConfiguration()) != nil else { return }
        defer { device.unlockForConfiguration() }
        device.activeMaxExposureDuration = .invalid   // the format's default
        capped = false
    }

    var mode: CameraLock {
        get {
            // Once: back to the locked focus. Until 30 Nov 2026 the choice was a button on the
            // recording screen, where a stray tap could switch it off for good.
            let moved = "CameraLockMovedToSettings"
            if !UserDefaults.standard.bool(forKey: moved) {
                UserDefaults.standard.set(true, forKey: moved)
                UserDefaults.standard.set(CameraLock.focus.rawValue, forKey: CameraLockUserDefaultsKey)
            }
            return CameraLock(rawValue: UserDefaults.standard.integer(forKey: CameraLockUserDefaultsKey)) ?? .focus
        }
        set {
            UserDefaults.standard.set(newValue.rawValue, forKey: CameraLockUserDefaultsKey)
            if recording {
                release()
                holdWhenSettled()
            }
        }
    }

    func recordingStarted(in directory: URL) {
        recording = true
        holdWhenSettled()
        startLog(in: directory)
    }

    func recordingStopped() {
        guard recording else { return }
        recording = false
        release()
        logTimer?.invalidate()
        logTimer = nil
        writeLog()  // the final count
        try? log?.close()
        log = nil
    }

    /// Holds the settings once the camera has finished adjusting, or after 1.5 s at most.
    private func holdWhenSettled() {
        settle?.invalidate()
        if let direct = direct {
            holdDirectWhenSettled(direct)
            return
        }
        let mode = self.mode
        guard mode != .off, device != nil else { return }
        var tries = 0
        settle = Timer.scheduledTimer(withTimeInterval: 0.1, repeats: true) { [weak self] timer in
            guard let self = self, self.recording, let device = self.device else {
                timer.invalidate()
                return
            }
            tries += 1
            let adjusting = device.isAdjustingFocus || (mode == .focusAndExposure && device.isAdjustingExposure)
            if adjusting && tries < 15 { return }
            timer.invalidate()
            self.hold(device, mode)
        }
    }

    private func hold(_ device: AVCaptureDevice, _ mode: CameraLock) {
        do {
            try device.lockForConfiguration()
        } catch {
            print("Camera settings cannot be changed: \(error.localizedDescription)")
            return
        }
        defer { device.unlockForConfiguration() }
        if device.isFocusModeSupported(.locked) {
            device.focusMode = .locked
            focusHeld = true
        }
        if mode == .focusAndExposure {
            if device.isExposureModeSupported(.locked) {
                device.exposureMode = .locked
                exposureHeld = true
            }
            if device.isWhiteBalanceModeSupported(.locked) {
                device.whiteBalanceMode = .locked
            }
        }
    }

    /// The camera alone: focus and white balance each held if chosen so, never exposure; after
    /// the camera has settled on what is held, or after 1.5 s at most, as with ARKit.
    private func holdDirectWhenSettled(_ settings: DirectCameraSettings) {
        let focus = settings.focus == .lockedAtRecordStart
        let whiteBalance = settings.whiteBalance == .lockedAtRecordStart
        guard focus || whiteBalance, device != nil else { return }
        var tries = 0
        settle = Timer.scheduledTimer(withTimeInterval: 0.1, repeats: true) { [weak self] timer in
            guard let self = self, self.recording, let device = self.device else {
                timer.invalidate()
                return
            }
            tries += 1
            let adjusting = (focus && device.isAdjustingFocus) || (whiteBalance && device.isAdjustingWhiteBalance)
            if adjusting && tries < 15 { return }
            timer.invalidate()
            self.holdDirect(device, focus: focus, whiteBalance: whiteBalance)
        }
    }

    private func holdDirect(_ device: AVCaptureDevice, focus: Bool, whiteBalance: Bool) {
        do {
            try device.lockForConfiguration()
        } catch {
            print("Camera settings cannot be changed: \(error.localizedDescription)")
            return
        }
        defer { device.unlockForConfiguration() }
        if focus, device.isFocusModeSupported(.locked) {
            device.focusMode = .locked
            focusHeld = true
        }
        if whiteBalance, device.isWhiteBalanceModeSupported(.locked) {
            device.whiteBalanceMode = .locked
            whiteBalanceHeld = true
        }
    }

    /// Back to the automatic settings ARKit starts with. Only undoes what was held here.
    private func release() {
        settle?.invalidate()
        settle = nil
        guard focusHeld || exposureHeld || whiteBalanceHeld, let device = device else { return }
        do {
            try device.lockForConfiguration()
        } catch {
            return
        }
        defer { device.unlockForConfiguration() }
        if focusHeld, device.isFocusModeSupported(.continuousAutoFocus) {
            device.focusMode = .continuousAutoFocus
        }
        if exposureHeld {
            if device.isExposureModeSupported(.continuousAutoExposure) {
                device.exposureMode = .continuousAutoExposure
            }
            if device.isWhiteBalanceModeSupported(.continuousAutoWhiteBalance) {
                device.whiteBalanceMode = .continuousAutoWhiteBalance
            }
        }
        // The camera alone: the white balance it ran with before the record button.
        if whiteBalanceHeld, device.isWhiteBalanceModeSupported(.continuousAutoWhiteBalance) {
            device.whiteBalanceMode = .continuousAutoWhiteBalance
        }
        focusHeld = false
        exposureHeld = false
        whiteBalanceHeld = false
    }

    // MARK: - Log in the recording

    private func startLog(in directory: URL) {
        let url = directory.appendingPathComponent("camera.csv")
        let header = "timestamp, focus_locked, exposure_locked, lens_position, exposure_s, iso, memory_mb, dropped_frames\n"
        FileManager.default.createFile(atPath: url.path, contents: Data(header.utf8), attributes: nil)
        log = try? FileHandle(forWritingTo: url)
        log?.seekToEndOfFile()
        writeLog()
        logTimer = Timer.scheduledTimer(withTimeInterval: 1, repeats: true) { [weak self] _ in
            self?.writeLog()
        }
    }

    private func writeLog() {
        guard let log = log else { return }
        // Same clock as the frame and IMU timestamps.
        let t = ProcessInfo.processInfo.systemUptime
        var camera = ", , , , "
        if let d = device {
            let focus = d.focusMode == .locked ? 1 : 0
            let exposure = d.exposureMode == .locked ? 1 : 0
            camera = "\(focus), \(exposure), \(d.lensPosition), \(CMTimeGetSeconds(d.exposureDuration)), \(d.iso)"
        }
        log.write(Data("\(t), \(camera), \(CameraControl.memoryInMegabytes()), \(droppedFrames?() ?? 0)\n".utf8))
    }

    /// Memory the system counts against the app (what it is terminated for), in MB.
    static func memoryInMegabytes() -> Double {
        var info = task_vm_info_data_t()
        var count = mach_msg_type_number_t(MemoryLayout<task_vm_info_data_t>.size / MemoryLayout<integer_t>.size)
        let result = withUnsafeMutablePointer(to: &info) {
            $0.withMemoryRebound(to: integer_t.self, capacity: Int(count)) {
                task_info(mach_task_self_, task_flavor_t(TASK_VM_INFO), $0, &count)
            }
        }
        return result == KERN_SUCCESS ? Double(info.phys_footprint) / 1_048_576 : -1
    }
}
