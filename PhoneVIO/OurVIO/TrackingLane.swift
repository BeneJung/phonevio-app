//
//  TrackingLane.swift
//  Our VIO
//
//  The tracking part of a pass over a recording (RecordingPass.swift): what the loop over its
//  pictures keeps for the rest of the pass. The pictures come from the app's reader
//  (Guidance/RecordingReader.swift: AVAssetReader on the stored video and on the pieces kept
//  from before the recording) as `TrackFrame`s.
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
    // The frame averaged in blocks of the given size, for the keyframe features (nil: not there).
    public var detail: ((_ factor: Int) -> GrayImage)?

    public init(width: Int, height: Int, image: GrayImage, colour: @escaping (_ x: Int, _ y: Int) -> SIMD3<UInt8>?,
                detail: ((_ factor: Int) -> GrayImage)? = nil) {
        self.width = width; self.height = height; self.image = image; self.colour = colour; self.detail = detail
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
/// (`finishRecordingPass`) reads it. While recording, a lane grows with the recording
/// (the app's DuringRecordingTracker): its IMU and rows come in as they are written.
public final class TrackingLane {
    public let cfg: RecordingPassConfig
    public private(set) var kept: [(t: Double, a: V3, w: V3)]   // the IMU, device axes, Core Motion's units
    public private(set) var imuT: [Double]
    public let tracker: LiveTracker
    public let spacing: Double
    // The median K of the recording, for frames without their own.
    public let fx: Double, fy: Double, cx: Double, cy: Double
    public var firstFrameLost = false
    // The part being read (a piece from before the recording, or the recording): its rows of
    // odometry.csv paired with its pictures (without the row of a first frame that cannot be
    // read), and the intrinsics of the camera image to the pixels of its video.
    public private(set) var frameT: [Double] = []
    public private(set) var frames: [String: [Double]] = [:]
    public private(set) var toVideo = 1.0
    public private(set) var partRecording = false
    public private(set) var firstRecorded = 0     // the recording's first frame among those used
    public private(set) var lastChosen = -Double.infinity
    public private(set) var medianFrames = 0      // frames that took the recording's median K (no own row)
    private var nextGyro = 0
    private var lastPlace = -Double.infinity

    public var t: [Double] = [], ids: [[Int32]] = [], rays: [[SIMD3<Float>]] = []
    public var focal = 0.0, rows = 0
    public var colour: [Int: SIMD3<UInt8>] = [:]  // per track, from the frame it was first seen in
    public var places: [PlaceRecord] = []         // for loop closing
    public let features: KeyframeDescriber?        // keyframe features (`RecordingPassConfig.features`)
    public var finePictures: [LocalMapPicture] = [] // per frame, with `RecordingPassConfig.localMap` on
    /// With `LocalMapConfig.reread` and a `pictureReader`: where each frame's picture is in the
    /// videos instead of the picture itself, so that the pass reads them again one at a time.
    public struct PictureRef { public let part: Int, index: Int, factor: Int, fx: Double, fy: Double, cx: Double, cy: Double }
    public var pictureRefs: [PictureRef] = []
    public private(set) var part = -1             // parts begun so far, less one
    public private(set) var partVideos: [URL?] = [] // their videos (nil: the recording's, begun growing)
    /// Set by the reader (before tracking, or before the pass for a lane made while recording):
    /// gives the pictures of `pictureRefs` again, in order.
    public var pictureReader: ((_ refs: [PictureRef], _ rows: Int) -> AnyIterator<LocalMapPicture?>)?
    public var rereads: Bool { cfg.localMap.reread }
    public var recorded = 0, dark = 0             // frames of the recording, and those too dark to see by
    public var trackSeconds = 0.0

    /// `kept`: the IMU of the pieces from before the recording and of the recording, in one
    /// sequence. The parts come in with `begin`, oldest first.
    public init(config cfg: RecordingPassConfig, kept: [(t: Double, a: V3, w: V3)],
                fx: Double, fy: Double, cx: Double, cy: Double) {
        self.cfg = cfg
        self.kept = kept
        imuT = kept.map { $0.t }
        // Frames are chosen by their time, not by counting: a recording that lost frames has
        // some 17 ms and some 50 ms apart, and every second one is then no even 30 per second.
        // On a recording without losses this takes the same frames as every second one. The
        // choice runs on across the pieces into the recording.
        spacing = 0.8 / cfg.frameRate
        tracker = LiveTracker(config: { var c = cfg.tracker; c.cameraDelay = cfg.assumedDelay; c.mounting = cfg.mounting; return c }())
        tracker.markers = Markers.pass
        features = cfg.features.on ? KeyframeDescriber(config: cfg.features) : nil
        self.fx = fx; self.fy = fy; self.cx = cx; self.cy = cy
    }

    /// A part begins: its rows paired with its pictures, and its size against the camera image.
    /// `videoRows`: the height of the part's video; `firstFrameLost`: its first picture cannot be
    /// read (the reader's `firstVideoFrameLost`).
    public func begin(_ part: RecordingPart, videoRows partRows: Double, firstFrameLost: Bool, cameraRows: Double) {
        self.part += 1; partVideos.append(part.video)
        if part.recording { firstRecorded = t.count; self.firstFrameLost = firstFrameLost }
        let paired = part.pairedWithPictures(firstFrameLost: firstFrameLost)
        frameT = paired.frameT; frames = paired.frames
        toVideo = part.recording || cameraRows <= 0 || partRows <= 0 ? 1.0 : partRows / cameraRows
        partRecording = part.recording
    }

    /// The recording begins while it is still being written (the app's DuringRecordingTracker),
    /// as `begin` begins it for a video whose first picture can be read; its rows grow with `grow`.
    public func beginGrowing(_ table: [String: [Double]]) {
        part += 1; partVideos.append(nil)
        firstRecorded = t.count
        firstFrameLost = false
        grow(table)
        toVideo = 1.0
        partRecording = true
    }
    public func grow(_ table: [String: [Double]]) {
        frameT = table["timestamp"] ?? []; frames = table
    }

    /// More IMU samples at the end (while recording), or all of them once the recording is complete.
    public func extendImu(_ more: ArraySlice<(t: Double, a: V3, w: V3)>) {
        kept += more
        imuT += more.map { $0.t }
    }
    public func replaceImu(_ all: [(t: Double, a: V3, w: V3)]) {
        kept = all
        imuT = all.map { $0.t }
    }

    /// Whether this lane takes picture `index` of the part (by its time, and with IMU samples on both sides).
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
        } else {
            medianFrames += 1
        }
        if toVideo != 1 {   // a piece from before the recording: its video is smaller than the camera image
            kfx *= toVideo; kfy *= toVideo
            kcx = (kcx + 0.5) * toVideo - 0.5; kcy = (kcy + 0.5) * toVideo - 0.5
        }
        let wfx = Float(kfx) * s, wfy = Float(kfy) * s, wcx = Float(kcx) * s - half, wcy = Float(kcy) * s - half
        var fine: FinePicture?   // coarse to fine (`LiveTrackerConfig.fineRows`)
        if cfg.tracker.fineRows > 0, let detail = picture.detail {
            let f = max(1, height / cfg.tracker.fineRows)
            if f < factor { fine = FinePicture(image: detail(f), working: factor, fine: f) }
        }
        let seen = tracker.process(image: image, timestamp: frameT[index], fx: wfx, fy: wfy, cx: wcx, cy: wcy, fine: fine)
        if partRecording { recorded += 1; if seen.brightness < cfg.darkBelow { dark += 1 } }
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
        features?.take(frame: t.count, height: height, working: image, factor: factor, image: picture.detail,
                       ids: tracks.map { Int32(truncatingIfNeeded: $0.id) }, points: tracks.map { ($0.x, $0.y) }, rays: frameRays,
                       ray: { x, y in simd_normalize(self.cfg.undistorted((x - wcx) / wfx, (y - wcy) / wfy)) })
        if cfg.localMap.on {
            if rereads {
                pictureRefs.append(PictureRef(part: part, index: index, factor: factor, fx: kfx, fy: kfy, cx: kcx, cy: kcy))
            } else {
                finePictures.append(LocalMapPicture(picture, factor: factor, rows: cfg.localMap.detailRows, fx: kfx, fy: kfy, cx: kcx, cy: kcy))
            }
        }
        t.append(frameT[index])
        ids.append(tracks.indices.filter { handed[$0] }.map { Int32(truncatingIfNeeded: tracks[$0].id) })
        rays.append(frameRays.indices.filter { handed[$0] }.map { frameRays[$0] })
        rows = image.height
        focal = Double((wfx * wfy).squareRoot()) * cfg.referenceRows / Double(max(rows, 1))
    }
}
