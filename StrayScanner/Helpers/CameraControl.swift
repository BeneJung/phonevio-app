//
//  CameraControl.swift
//  phone2vio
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

import ARKit
import AVFoundation

let CameraLockUserDefaultsKey: String = "CameraLock"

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
    /// Frames the encoder has left out so far in this recording; asked once per second.
    var droppedFrames: (() -> Int)?

    /// The camera ARKit records from. Nil before iOS 16 and where ARKit does not offer it.
    private var device: AVCaptureDevice? {
        if #available(iOS 16.0, *) {
            return ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera
        }
        return nil
    }

    var available: Bool { device != nil }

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

    /// Back to the automatic settings ARKit starts with. Only undoes what was held here.
    private func release() {
        settle?.invalidate()
        settle = nil
        guard focusHeld || exposureHeld, let device = device else { return }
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
        focusHeld = false
        exposureHeld = false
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
