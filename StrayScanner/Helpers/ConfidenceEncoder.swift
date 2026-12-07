//
//  ConfidenceEncoder.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 3/13/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//

import Foundation
import CoreImage

class ConfidenceEncoder {
    enum Status {
        case allGood
        case encodingError
    }
    private let baseDirectory: URL
    private let ciContext: CIContext
    private var previousFrame: Int = -1
    public var status: Status = Status.allGood

    /// `create`: make the folder at once, as a recording made with ARKit always has it (empty
    /// without depth). False for the camera alone (5 Dec 2026), which has no confidence pictures:
    /// its recordings have no confidence folder.
    init(outDirectory: URL, create: Bool = true) {
        self.baseDirectory = outDirectory
        self.ciContext = CIContext()
        if !create { return }
        do {
            try FileManager.default.createDirectory(at: outDirectory.absoluteURL, withIntermediateDirectories: true, attributes: nil)
        } catch let error {
            print("Could not create confidence folder. \(error.localizedDescription)")
            status = Status.encodingError
        }
    }

    func encodeFrame(frame: CVPixelBuffer, frameNumber: Int) {
        if (previousFrame + 1) != frameNumber {
            print("warning: Confidence skipped a frame. \(previousFrame+1) != \(frameNumber)")
        }
        previousFrame = frameNumber
        let filename = String(format: "%06d", frameNumber)
        let image = CIImage(cvPixelBuffer: frame)
        assert(CVPixelBufferGetPixelFormatType(frame) == kCVPixelFormatType_OneComponent8)
        let framePath = self.baseDirectory.absoluteURL.appendingPathComponent(filename, isDirectory: false).appendingPathExtension("png")

        if let colorSpace = CGColorSpace(name: CGColorSpace.extendedGray) {
            do {
                try self.ciContext.writePNGRepresentation(of: image, to: framePath, format: CIFormat.L8, colorSpace: colorSpace)
            } catch let error {
                print("Could not save confidence value. \(error.localizedDescription)")
            }
        }
    }
}
