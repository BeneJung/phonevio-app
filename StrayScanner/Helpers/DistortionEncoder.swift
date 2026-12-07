//
//  DistortionEncoder.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 4/4/26.
//  Copyright © 2026 Stray Robots. All rights reserved.
//

import Foundation

class DistortionEncoder {
    private let distortionDirectory: URL
    private var isInitialized = false

    init(datasetDirectory: URL) {
        self.distortionDirectory = datasetDirectory.appendingPathComponent("distortion", isDirectory: true)
    }

    /// The calibration's lookup table comes with the frame (FrameSource.swift, 5 Dec 2026): from
    /// ARKit's capturedDepthData (none on the rear camera), or from the depth's calibration of the
    /// camera alone. A frame without one writes nothing, as before.
    func add(frame: CameraFrame, currentFrame: Int) {
        guard let lookupTable = frame.lensDistortionLookupTable else { return }

        if !isInitialized {
            isInitialized = true
            do {
                try FileManager.default.createDirectory(at: distortionDirectory, withIntermediateDirectories: true, attributes: nil)
            } catch {
                print("Could not create distortion directory: \(error)")
                return
            }
        }

        let frameNumber = String(format: "%06d", currentFrame)
        let filePath = distortionDirectory
            .appendingPathComponent(frameNumber)
            .appendingPathExtension("bin")
        do {
            try lookupTable.write(to: filePath)
        } catch {
            print("Could not write distortion lookup table for frame \(currentFrame): \(error)")
        }
    }

    func done() {}
}
