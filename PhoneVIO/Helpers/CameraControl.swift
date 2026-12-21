//
//  CameraControl.swift
//  PhoneVIO
//
//  Holds the camera's focus while recording. The focal length changes with the lens position
//  ("focus breathing"), so with autofocus K would drift during a recording; a held lens gives one
//  K per recording. Autofocus runs as usual before the recording and the lens is held where it
//  is once it has settled after the record button, so nothing has to be set up. Exposure stays
//  automatic: it changes no geometry, and ARKit needs it in changing light.
//
//  Also writes camera.csv into the recording, once per second: the camera's state, how much
//  memory the app uses and how many frames were left out, so all three can be checked afterwards.
//

import AVFoundation

final class CameraControl {
    /// The camera the frames come from; nil where there is none (the simulator).
    var device: AVCaptureDevice?
    /// Frames the encoder has left out so far in this recording; asked once per second.
    var droppedFrames: (() -> Int)?

    private var recording = false
    private var settle: Timer?
    private var logTimer: Timer?
    private var log: FileHandle?
    private var focusHeld = false

    func recordingStarted(in directory: URL) {
        recording = true
        holdFocusWhenSettled()
        startLog(in: directory)
    }

    func recordingStopped() {
        guard recording else { return }
        recording = false
        releaseFocus()
        logTimer?.invalidate()
        logTimer = nil
        writeLog()  // the final count
        try? log?.close()
        log = nil
    }

    /// Holds the focus once the camera has finished focusing, or after 1.5 s at most.
    private func holdFocusWhenSettled() {
        settle?.invalidate()
        var tries = 0
        settle = Timer.scheduledTimer(withTimeInterval: 0.1, repeats: true) { [weak self] timer in
            guard let self = self, self.recording, let device = self.device else {
                timer.invalidate()
                return
            }
            tries += 1
            if device.isAdjustingFocus && tries < 15 { return }
            timer.invalidate()
            self.configure(device) {
                guard $0.isFocusModeSupported(.locked) else { return }
                $0.focusMode = .locked
                self.focusHeld = true
            }
        }
    }

    /// Back to autofocus after the recording.
    private func releaseFocus() {
        settle?.invalidate()
        settle = nil
        guard focusHeld, let device = device else { return }
        configure(device) {
            if $0.isFocusModeSupported(.continuousAutoFocus) { $0.focusMode = .continuousAutoFocus }
        }
        focusHeld = false
    }

    private func configure(_ device: AVCaptureDevice, _ change: (AVCaptureDevice) -> Void) {
        do {
            try device.lockForConfiguration()
        } catch {
            print("Camera settings cannot be changed: \(error.localizedDescription)")
            return
        }
        change(device)
        device.unlockForConfiguration()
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
