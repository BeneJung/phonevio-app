// Stand-in for the app's ORB-SLAM3 pass, so that the Mac checks of our own method build
// without the ORB-SLAM3 port (Guidance/DuringRecording.swift names the type in DuringRecording).
import Foundation
final class DuringRecordingOrbSlam: DuringWork {
    let directory: URL
    let input: DuringInput
    init(directory: URL, input: DuringInput) { self.directory = directory; self.input = input }
    func start() {}
    func stop(pressure: RecorderPressure) {}
    func cancel() {}
}

// The app's settings (MapView.swift, UIKit) at their defaults, for Tuning.swift.
enum ResultSettings {
    static var joinRates: Bool { true }
    static var ownLoopClosing: Bool { false }
    static var ownScaledDecode: Bool { false }
    static var ownTrackerGPU: Bool { false }
    static var ownTrackerGPUCheckOnProcessor: Bool { false }
    static var ownTrackerVImage: Bool { false }
    static var ownMountingCalibration: Bool { false }
    static var cameraDelay: Double { 0 }   // nothing stored
}
