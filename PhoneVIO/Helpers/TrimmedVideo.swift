//
//  TrimmedVideo.swift
//  PhoneVIO
//
//  The video of a trimmed recording's stretch (Odometry/RecordingTrim.swift), made only for an
//  export and removed with it (16 Dec 2026). The pictures are decoded and encoded again: a cut
//  without that would start at the key picture before the stretch, and its first pictures would
//  then belong to no row. Picture k of the file written belongs to row k of the stretch's
//  odometry.csv, as in a recording (docs RECORDING_FORMAT.md, "Pairing rows and pictures"); the
//  pictures keep their presentation times, moved so that the first is at 0.
//

import Foundation
import AVFoundation

enum TrimmedVideo {
    enum Failure: LocalizedError {
        case unreadable(String)
        case unwritable(String)
        case nothingInStretch

        var errorDescription: String? {
            switch self {
            case .unreadable(let why): return "The video cannot be read (\(why))."
            case .unwritable(let why): return "The trimmed video cannot be written (\(why))."
            case .nothingInStretch: return "The trimmed stretch holds no picture of the video."
            }
        }
    }

    /// Writes the pictures of the rows of odometry.csv with times in `trim` into `target` (HEVC,
    /// MP4) and returns the times of the first and last row it wrote a picture for. `progress`
    /// gets the share done.
    static func write(directory: URL, trim: RecordingTrim, to target: URL, progress: ((Double) -> Void)? = nil) throws -> RecordingTrim {
        let rows = readNumberTable(directory.appendingPathComponent("odometry.csv"))["timestamp"] ?? []
        let asset = AVURLAsset(url: directory.appendingPathComponent("rgb.mp4"))
        guard let track = asset.tracks(withMediaType: .video).first else { throw Failure.unreadable("no video track") }
        // Picture k belongs to row k, or to row k + 1 if the video's first picture cannot be read.
        let shift = firstVideoFrameLost(track) ? 1 : 0
        let kept = rows.indices.filter { rows[$0].isFinite && trim.keeps(rows[$0]) && $0 >= shift }
        guard let firstRow = kept.first, let lastRow = kept.last else { throw Failure.nothingInStretch }

        let reader: AVAssetReader
        do { reader = try AVAssetReader(asset: asset) } catch { throw Failure.unreadable("\(error.localizedDescription)") }
        let output = AVAssetReaderTrackOutput(track: track, outputSettings: [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange])
        output.alwaysCopiesSampleData = false
        reader.add(output)

        try? FileManager.default.removeItem(at: target)
        let writer: AVAssetWriter
        do { writer = try AVAssetWriter(outputURL: target, fileType: .mp4) } catch { throw Failure.unwritable("\(error.localizedDescription)") }
        let size = track.naturalSize
        // About the recording's own bit rate, so that the stretch looks as the recording does.
        let rate = max(Double(track.estimatedDataRate), 4_000_000)
        let input = AVAssetWriterInput(mediaType: .video, outputSettings: [
            AVVideoCodecKey: AVVideoCodecType.hevc,
            AVVideoWidthKey: Int(abs(size.width)),
            AVVideoHeightKey: Int(abs(size.height)),
            AVVideoCompressionPropertiesKey: [AVVideoAverageBitRateKey: rate],
        ])
        input.expectsMediaDataInRealTime = false
        input.transform = track.preferredTransform
        let adaptor = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: input, sourcePixelBufferAttributes: nil)
        guard writer.canAdd(input) else { throw Failure.unwritable("no video input") }
        writer.add(input)

        guard reader.startReading() else { throw Failure.unreadable(String(describing: reader.error)) }
        guard writer.startWriting() else { throw Failure.unwritable(String(describing: writer.error)) }
        writer.startSession(atSourceTime: .zero)

        var picture = 0
        var firstTime: CMTime?
        var wrote: [Int] = []
        while let sample = output.copyNextSampleBuffer() {
            defer { picture += 1 }
            let row = picture + shift
            if row < firstRow { continue }
            if row > lastRow { break }
            guard trim.keeps(rows[row]), let buffer = CMSampleBufferGetImageBuffer(sample) else { continue }
            let time = CMSampleBufferGetPresentationTimeStamp(sample)
            if firstTime == nil { firstTime = time }
            while !input.isReadyForMoreMediaData { Thread.sleep(forTimeInterval: 0.005) }
            if !adaptor.append(buffer, withPresentationTime: CMTimeSubtract(time, firstTime!)) {
                reader.cancelReading()
                writer.cancelWriting()
                throw Failure.unwritable(String(describing: writer.error))
            }
            wrote.append(row)
            progress?(Double(row - firstRow + 1) / Double(max(lastRow - firstRow + 1, 1)))
        }
        reader.cancelReading()
        input.markAsFinished()
        let done = DispatchSemaphore(value: 0)
        writer.finishWriting { done.signal() }
        done.wait()
        guard writer.status == .completed else { throw Failure.unwritable(String(describing: writer.error)) }
        // A picture that could not be read leaves its row without one; the stretch's rows are those written.
        guard let a = wrote.first, let b = wrote.last, b > a else { throw Failure.nothingInStretch }
        if wrote.count != b - a + 1 {
            throw Failure.unreadable("\(b - a + 1 - wrote.count) pictures of the stretch could not be decoded")
        }
        return RecordingTrim(start: rows[a], end: rows[b])
    }
}
