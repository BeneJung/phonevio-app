//
//  VideoFrameClock.swift
//  PhoneVIO result page
//
//  The moment of the video frame on the screen, for what is drawn over it. The player's own clock,
//  read 10 times a second, lags the picture by up to 100 ms (median 33 to 50 ms on two recordings),
//  so points drawn from it shake against the video (Peter's and Bene's look at build 9, 21 Dec 2026).
//  Here, at every refresh of the display, the video output tells which frame the player shows for
//  that moment, and its presentation time is published once it changes: the drawing uses the pose
//  of exactly the frame that is shown, as the live view does by drawing with each frame.
//

import AVFoundation
import QuartzCore
import SwiftUI
import UIKit

final class VideoFrameClock: ObservableObject {
    /// The presentation time of the frame shown, s into the video; nil before the first one.
    @Published private(set) var shown: Double?
    private var output: AVPlayerItemVideoOutput?
    private var link: CADisplayLink?

    /// Follows the frames of `item`; any earlier item is let go.
    func attach(to item: AVPlayerItem?) {
        detach()
        guard let item = item else { return }
        // The native format of the decoder, so that nothing is converted for a frame only looked at.
        let output = AVPlayerItemVideoOutput(pixelBufferAttributes: [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange])
        item.add(output)
        self.output = output
        let link = CADisplayLink(target: Ticker(self), selector: #selector(Ticker.tick))
        link.add(to: .main, forMode: .common)
        self.link = link
    }

    func detach() {
        link?.invalidate()
        link = nil
        output = nil
        shown = nil
    }

    fileprivate func tick() {
        guard let output = output else { return }
        let now = output.itemTime(forHostTime: CACurrentMediaTime())
        guard output.hasNewPixelBuffer(forItemTime: now) else { return }
        var display = CMTime.invalid
        _ = output.copyPixelBuffer(forItemTime: now, itemTimeForDisplay: &display)
        let seconds = display.seconds
        if seconds.isFinite, seconds != shown { shown = seconds }
    }

    deinit { link?.invalidate() }

    /// Holds the clock weakly: a display link keeps its target.
    private final class Ticker: NSObject {
        weak var clock: VideoFrameClock?
        init(_ clock: VideoFrameClock) { self.clock = clock }
        @objc func tick() { clock?.tick() }
    }
}

/// Draws `content` for the frame shown: only this view follows the clock, the rest of the page is
/// not drawn again with every frame.
struct FrameClockReader<Content: View>: View {
    @ObservedObject var clock: VideoFrameClock
    @ViewBuilder let content: (Double?) -> Content

    var body: some View { content(clock.shown) }
}

/// When each picture of a recording's video is shown, s into it, in order: picture k belongs to
/// row k of odometry.csv (docs RECORDING_FORMAT.md, "Pairing rows and pictures"). The video's own
/// clock is not the recording's: its times are the camera's frame numbers / 60, and ARKit delivers
/// a little under 60 frames a second (59.96 on the recording of 21 Dec 2026, 18:50; 59.3 to 59.9 on
/// others), so a moment of the video, taken as time since the first row, was up to 20 ms late after
/// 50 s and 330 ms after 150 s, and the overlay drew the pose of a neighbouring picture. Reads only
/// the samples' timing, no picture is decoded.
enum VideoPictureTimes {
    static func read(_ url: URL) async -> [Double]? {
        let asset = AVURLAsset(url: url)
        guard let track = try? await asset.loadTracks(withMediaType: .video).first,
              let reader = try? AVAssetReader(asset: asset) else { return nil }
        let output = AVAssetReaderTrackOutput(track: track, outputSettings: nil)
        output.alwaysCopiesSampleData = false
        guard reader.canAdd(output) else { return nil }
        reader.add(output)
        guard reader.startReading() else { return nil }
        var times: [Double] = []
        while let sample = output.copyNextSampleBuffer() {
            let n = CMSampleBufferGetNumSamples(sample)
            guard n > 0 else { continue }
            var info = [CMSampleTimingInfo](repeating: CMSampleTimingInfo(), count: n)
            var got = 0
            guard CMSampleBufferGetOutputSampleTimingInfoArray(sample, entryCount: n, arrayToFill: &info, entriesNeededOut: &got) == noErr else { continue }
            for i in 0..<got where info[i].presentationTimeStamp.isNumeric { times.append(info[i].presentationTimeStamp.seconds) }
        }
        guard reader.status == .completed, !times.isEmpty else { return nil }
        return times.sorted()
    }
}
