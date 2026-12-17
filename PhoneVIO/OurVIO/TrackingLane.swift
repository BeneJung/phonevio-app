//
//  TrackingLane.swift
//  Our VIO
//
//  The tracking part of a pass over a recording (RecordingPass.swift): what the loop over its
//  pictures keeps for the rest of the pass. The pictures come from the app's reader
//  (Guidance/RecordingReader.swift: AVAssetReader on the stored video) as `TrackFrame`s.
//

import Foundation
import CoreVideo
import simd

/// A picture as `TrackingLane.take` reads it: the frame's size, its working image, and the
/// colour at a pixel of the frame (nil: no colour).
public struct TrackFrame {
    public var width: Int
    public var height: Int
    public var image: GrayImage
    public var colour: (_ x: Int, _ y: Int) -> SIMD3<UInt8>?

    public init(width: Int, height: Int, image: GrayImage, colour: @escaping (_ x: Int, _ y: Int) -> SIMD3<UInt8>?) {
        self.width = width; self.height = height; self.image = image; self.colour = colour
    }
}

extension TrackFrame {
    /// The colour of a pixel of a frame in its colour planes (full range, BT.709), as the pass
    /// has always read it. Valid while `buffer` is locked.
    public static func colourLookup(_ buffer: CVPixelBuffer, luma: UnsafePointer<UInt8>) -> (Int, Int) -> SIMD3<UInt8>? {
        guard CVPixelBufferGetPlaneCount(buffer) >= 2, let chromaBase = CVPixelBufferGetBaseAddressOfPlane(buffer, 1) else { return { _, _ in nil } }
        let lumaStride = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0)
        let chroma = chromaBase.assumingMemoryBound(to: UInt8.self)
        let chromaStride = CVPixelBufferGetBytesPerRowOfPlane(buffer, 1)
        let cw = CVPixelBufferGetWidthOfPlane(buffer, 1), ch = CVPixelBufferGetHeightOfPlane(buffer, 1)
        return { px, py in
            let y = Float(luma[py * lumaStride + px])
            let c = chroma + min(py / 2, ch - 1) * chromaStride + 2 * min(px / 2, cw - 1)
            let cb = Float(c[0]) - 128, cr = Float(c[1]) - 128
            func byte(_ v: Float) -> UInt8 { UInt8(max(0, min(255, v.rounded()))) }
            return SIMD3<UInt8>(byte(y + 1.5748 * cr), byte(y - 0.1873 * cb - 0.4681 * cr), byte(y + 1.8556 * cb))
        }
    }
}

/// The tracking of a recording: what the loop over its frames keeps, as the rest of the pass
/// (`finishRecordingPass`) reads it.
public final class TrackingLane {
    public let cfg: RecordingPassConfig
    public let kept: [(t: Double, a: V3, w: V3)]   // the IMU, device axes, Core Motion's units
    public let imuT: [Double]
    public let tracker: LiveTracker
    public let spacing: Double
    // The rows of odometry.csv, paired with the pictures (without the row of a first frame that
    // cannot be read), and the median K for frames without their own.
    public let frameT: [Double]
    public let frames: [String: [Double]]
    public let fx: Double, fy: Double, cx: Double, cy: Double
    public let firstFrameLost: Bool
    private var lastChosen = -Double.infinity
    private var nextGyro = 0
    private var lastPlace = -Double.infinity

    public var t: [Double] = [], ids: [[Int32]] = [], rays: [[SIMD3<Float>]] = []
    public var focal = 0.0, rows = 0
    public var colour: [Int: SIMD3<UInt8>] = [:]  // per track, from the frame it was first seen in
    public var places: [PlaceRecord] = []         // for loop closing
    public var dark = 0                           // frames too dark to see by
    public var trackSeconds = 0.0

    /// `frames`: odometry.csv; `firstFrameLost`: the video's first picture cannot be read (the
    /// reader's `firstVideoFrameLost`), so its row is left out and picture k is paired with row k.
    public init(config cfg: RecordingPassConfig, kept: [(t: Double, a: V3, w: V3)], frames table: [String: [Double]],
                firstFrameLost: Bool, fx: Double, fy: Double, cx: Double, cy: Double) {
        self.cfg = cfg
        self.kept = kept
        imuT = kept.map { $0.t }
        let times = table["timestamp"] ?? []
        if firstFrameLost && times.count > 1 {
            frameT = Array(times.dropFirst())
            frames = table.mapValues { $0.count == times.count ? Array($0.dropFirst()) : $0 }
        } else {
            frameT = times
            frames = table
        }
        self.firstFrameLost = firstFrameLost
        // Frames are chosen by their time, not by counting: a recording that lost frames has
        // some 17 ms and some 50 ms apart, and every second one is then no even 30 per second.
        // On a recording without losses this takes the same frames as every second one.
        spacing = 0.8 / cfg.frameRate
        tracker = LiveTracker(config: { var c = cfg.tracker; c.cameraDelay = cfg.assumedDelay; c.mounting = cfg.mounting; return c }())
        tracker.markers = Markers.pass
        self.fx = fx; self.fy = fy; self.cx = cx; self.cy = cy
    }

    /// Whether this lane takes picture `index` (by its time, and with IMU samples on both sides).
    public func chooses(_ index: Int) -> Bool {
        if index >= frameT.count || frameT[index] - lastChosen < spacing { return false }
        lastChosen = frameT[index]
        // Only frames with IMU samples on both sides (the recording's IMU starts a little
        // after its first frame).
        let onImuClock = frameT[index] + cfg.assumedDelay
        if onImuClock < imuT[0] + 0.005 + cfg.delaySearch || onImuClock > imuT[imuT.count - 1] - 0.005 - cfg.delaySearch { return false }
        return true
    }

    /// Tracks picture `index`. `picture` is nil if the frame's pixels cannot be read; its image
    /// is the working image (the frame averaged in blocks down to `cfg.tracker.workingHeight` rows).
    public func take(_ index: Int, picture: TrackFrame?) {
        // The gyro up to a little past the frame, as the tracker has it while recording.
        while nextGyro < imuT.count && imuT[nextGyro] <= frameT[index] + 0.2 {
            let w = kept[nextGyro].w
            tracker.addGyro(timestamp: imuT[nextGyro], x: w.x, y: w.y, z: w.z)
            nextGyro += 1
        }
        guard let picture = picture else { return }
        let image = picture.image
        let width = picture.width, height = picture.height
        let factor = max(1, height / cfg.tracker.workingHeight)
        // A block of `factor` pixels became one: the centre of working pixel x is at
        // (x + 0.5) * factor - 0.5 of the frame, and the principal point moves alike. The block's
        // average reads every second pixel from factor 4 on, which puts it half a pixel of the
        // frame before the block's centre for an even factor (`sampleShift`; 0.08 working pixels
        // at 240 of 1440 rows); the principal point and the colour's place follow the pixels read.
        let sampled = GrayImage.sampleShift(factor: factor), shift = sampled / Float(factor)
        let s = Float(1) / Float(factor)
        let half = 0.5 * (1 - s) + shift
        // K of this frame as ARKit reports it (it moves with the lens), else the recording's median.
        var kfx = fx, kfy = fy, kcx = cx, kcy = cy
        if let a = frames["fx"], let b = frames["fy"], let c = frames["cx"], let d = frames["cy"],
           index < a.count, index < b.count, index < c.count, index < d.count,
           a[index].isFinite, b[index].isFinite, c[index].isFinite, d[index].isFinite, a[index] > 0 {
            kfx = a[index]; kfy = b[index]; kcx = c[index]; kcy = d[index]
        }
        let wfx = Float(kfx) * s, wfy = Float(kfy) * s, wcx = Float(kcx) * s - half, wcy = Float(kcy) * s - half
        let seen = tracker.process(image: image, timestamp: frameT[index], fx: wfx, fy: wfy, cx: wcx, cy: wcy)
        if seen.brightness < cfg.darkBelow { dark += 1 }
        let tracks = tracker.tracks
        // A fisheye's points far from the axis are not handed to the odometry (`fisheyeMaxDeg`).
        var handed = [Bool](repeating: true, count: tracks.count)
        if cfg.fisheye.count == 4 {
            for (i, tr) in tracks.enumerated() where !cfg.usable((tr.x - wcx) / wfx, (tr.y - wcy) / wfy) { handed[i] = false }
        }
        // The colour of every new track, from the frame's colour planes (`TrackFrame.colourLookup`).
        for p in tracks where colour[p.id] == nil {
            let px = min(max(Int(((p.x + 0.5) * Float(factor) + sampled).rounded(.down)), 0), width - 1)
            let py = min(max(Int(((p.y + 0.5) * Float(factor) + sampled).rounded(.down)), 0), height - 1)
            guard let c = picture.colour(px, py) else { break }
            colour[p.id] = c
        }
        let frameRays = tracks.map { p in simd_normalize(cfg.undistorted((p.x - wcx) / wfx, (p.y - wcy) / wfy)) }
        if cfg.loopClosing && frameT[index] - lastPlace >= cfg.loop.every {
            lastPlace = frameT[index]
            let desc = Brief.describe(image, tracks.map { ($0.x, $0.y) })
            let has = desc.indices.filter { desc[$0] != nil }
            let corners = Brief.corners(image, count: cfg.loop.corners, minDistance: cfg.loop.cornerDistance)
            let cornerDesc = Brief.describe(image, corners)
            let hasCorner = cornerDesc.indices.filter { cornerDesc[$0] != nil }
            places.append(PlaceRecord(frame: t.count, ids: has.map { Int32(truncatingIfNeeded: tracks[$0].id) },
                                      rays: has.map { frameRays[$0] }, desc: has.map { desc[$0]! },
                                      cornerRays: hasCorner.map { simd_normalize(cfg.undistorted((corners[$0].x - wcx) / wfx, (corners[$0].y - wcy) / wfy)) },
                                      cornerDesc: hasCorner.map { cornerDesc[$0]! }))
        }
        t.append(frameT[index])
        ids.append(tracks.indices.filter { handed[$0] }.map { Int32(truncatingIfNeeded: tracks[$0].id) })
        rays.append(frameRays.indices.filter { handed[$0] }.map { frameRays[$0] })
        rows = image.height
        focal = Double((wfx * wfy).squareRoot()) * cfg.referenceRows / Double(max(rows, 1))
    }
}
