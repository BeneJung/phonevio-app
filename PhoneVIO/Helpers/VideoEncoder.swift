//
//  VideoEncoder.swift
//  PhoneVIO
//
//  Writes the camera's pictures into rgb.mp4 (HEVC). Picture n gets the time n/60 s, n being
//  the camera frame's number, so the video's times say which camera frames were left out.
//  Based on Stray Scanner's encoder by Kenneth Blomqvist (Stray Robots, 2020).
//

import Foundation
import AVFoundation

final class VideoEncoder {
    enum EncodingStatus {
        case allGood
        case error
    }

    let width: CGFloat
    let height: CGFloat
    private(set) var status = EncodingStatus.allGood
    private var writer: AVAssetWriter?
    private var input: AVAssetWriterInput?
    private var adapter: AVAssetWriterInputPixelBufferAdaptor?
    private let timeScale = CMTimeScale(60)

    init(file: URL, width: CGFloat, height: CGFloat) {
        self.width = width
        self.height = height
        do {
            let writer = try AVAssetWriter(outputURL: file, fileType: .mp4)
            let settings: [String: Any] = [
                AVVideoCodecKey: AVVideoCodecType.hevc,
                AVVideoWidthKey: width,
                AVVideoHeightKey: height,
                // A camera image larger than the video is scaled down to it.
                AVVideoScalingModeKey: AVVideoScalingModeResize,
            ]
            let input = AVAssetWriterInput(mediaType: .video, outputSettings: settings)
            input.expectsMediaDataInRealTime = true
            input.mediaTimeScale = timeScale
            input.performsMultiPassEncodingIfSupported = false
            // The adaptor must exist before the writer starts, or AVFoundation raises an exception.
            let adapter = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: input, sourcePixelBufferAttributes: nil)
            guard writer.canAdd(input) else { throw NSError(domain: "VideoEncoder", code: 1) }
            writer.add(input)
            // A writer that cannot start would never take a picture (see `add`).
            guard writer.startWriting() else { throw writer.error ?? NSError(domain: "VideoEncoder", code: 2) }
            writer.startSession(atSourceTime: .zero)
            self.writer = writer
            self.input = input
            self.adapter = adapter
        } catch {
            print("Could not create the video writer: \(error)")
            status = .error
        }
    }

    /// Whether the picture went into the video: the recorder writes its row only then, so that
    /// pictures and rows stay paired by their order (a writer that failed takes none).
    @discardableResult
    func add(image: CVPixelBuffer, frameNumber: Int) -> Bool {
        guard let writer = writer, let input = input, let adapter = adapter else { return false }
        while !input.isReadyForMoreMediaData {
            // A writer that failed (the disk full, say) never gets ready: the picture is left out
            // instead of the encoder's queue waiting for ever (and the stop with it).
            if writer.status == .failed { status = .error; return false }
            Thread.sleep(forTimeInterval: 0.01)
        }
        let taken = adapter.append(image, withPresentationTime: CMTime(value: Int64(frameNumber), timescale: timeScale))
        if !taken { print("Picture not taken by the video: \(String(describing: writer.error))") }
        return taken
    }

    /// `then`: called once the file is complete (or could not be completed), on any thread.
    func finish(then: @escaping () -> Void) {
        guard let writer = writer, writer.status != .failed else {
            if let error = writer?.error { print("The video could not be written: \(error)") }
            status = .error
            then()
            return
        }
        input?.markAsFinished()
        writer.finishWriting { [self] in
            if writer.status != .completed {
                print("The video could not be completed: \(String(describing: writer.error))")
                status = .error
            }
            self.writer = nil
            input = nil
            adapter = nil
            then()
        }
    }
}
