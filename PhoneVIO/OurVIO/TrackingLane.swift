//
//  TrackingLane.swift
//  Our VIO
//
//  The tracking part of a pass over a recording (RecordingPass.swift): what the loop over its
//  pictures keeps for the rest of the pass. The pictures come from the app's reader
//  (Guidance/RecordingReader.swift in the app: AVAssetReader on the stored video, or the camera's
//  own pictures while recording) as `TrackFrame`s.
//

import Foundation
import CoreVideo
import simd

/// A picture as `TrackingLane.take` reads it: the frame's size as it came, its working image,
/// how much smaller the decoder made it, and the colour at a pixel of the frame (nil: no colour).
public struct TrackFrame {
    public var width: Int
    public var height: Int
    public var image: GrayImage
    public var shrunk = 1
    public var colour: (_ x: Int, _ y: Int) -> SIMD3<UInt8>?

    public init(width: Int, height: Int, image: GrayImage, shrunk: Int = 1, colour: @escaping (_ x: Int, _ y: Int) -> SIMD3<UInt8>?) {
        self.width = width; self.height = height; self.image = image; self.shrunk = shrunk; self.colour = colour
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

    /// A camera picture (420f, full range) while recording ("Camera frames while recording"):
    /// the working image made exactly as the pass makes it of a decoded picture, and the colours
    /// kept at one pixel per block of `factor` (the buffer is given back at once).
    public init?(camera buffer: CVPixelBuffer, workingHeight: Int, linear: Bool) {
        CVPixelBufferLockBaseAddress(buffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) else { return nil }
        let luma = UnsafePointer(base.assumingMemoryBound(to: UInt8.self))
        let width = CVPixelBufferGetWidthOfPlane(buffer, 0), height = CVPixelBufferGetHeightOfPlane(buffer, 0)
        let factor = max(1, height / workingHeight)
        let image = GrayImage(luma: luma, width: width, height: height, bytesPerRow: CVPixelBufferGetBytesPerRowOfPlane(buffer, 0),
                              factor: factor, linear: linear)
        let lookup = TrackFrame.colourLookup(buffer, luma: luma)
        let cols = (width + factor - 1) / factor, rows = (height + factor - 1) / factor
        var kept = [SIMD3<UInt8>?](repeating: nil, count: cols * rows)
        for j in 0..<rows { for i in 0..<cols { kept[j * cols + i] = lookup(min(i * factor + factor / 2, width - 1), min(j * factor + factor / 2, height - 1)) } }
        self.init(width: width, height: height, image: image, shrunk: 1,
                  colour: { x, y in kept[min(y / factor, rows - 1) * cols + min(x / factor, cols - 1)] })
    }
}

/// The tracking of a recording with one config: what the loop over its frames keeps, as the
/// rest of the pass (`finishRecordingPass`) reads it. Several lanes are fed from one reading of
/// the video (`trackRecording`). While recording, one lane grows with the recording
/// (`DuringRecordingTracker`): its IMU and rows come in as they are written.
public final class TrackingLane {
    public let cfg: RecordingPassConfig
    public private(set) var kept: [(t: Double, a: V3, w: V3)]   // the IMU as this config reads it
    public private(set) var imuT: [Double]
    public let tracker: LiveTracker
    public let lidar: LidarDepth?
    public let spacing: Double
    public let fx: Double, fy: Double, cx: Double, cy: Double
    public var lastChosen = -Double.infinity
    public var dimMode = false, dimSince = -Double.infinity, dimSkip = false   // `dimBelow`
    public var dimSkipped = 0, dimSwitches = 0
    public var firstSeen: [Int: Double] = [:]                                 // `probation`
    public var probationCount = (dimFrames: 0, tracks: 0, withheld: 0)
    public var stuckCount = (frames: 0, stuck: 0, tracked: 0, gate: 0)   // `stuckCountOnly`
    public var lossAll = [Int](repeating: 0, count: 4), lossYoung = [Int](repeating: 0, count: 4), lossOld = [Int](repeating: 0, count: 4)
    public var newYoung = 0, newOld = 0, verifyRejected = 0

    public var nextGyro = 0
    public var t: [Double] = [], ids: [[Int32]] = [], rays: [[SIMD3<Float>]] = []
    public var ranges: [[Float]] = []             // per frame and track: the LiDAR's distance, 0 for none (`wholeFitDepth`)
    public var focal = 0.0, rows = 0
    public var colour: [Int: SIMD3<UInt8>] = [:]  // per track, from the frame it was first seen in
    public var places: [PlaceRecord] = []         // for loop closing
    public var perUnit: [SIMD2<Float>] = []       // per frame: focal length over image width and height (rolling shutter)
    public var brightness: [Float] = []           // per frame: mean image value (0-255)
    public var sharpness: [Float] = []            // per frame: mean absolute difference of neighbouring pixels (whole fit only)
    public var recorded = 0, dark = 0             // frames of the recording, and those too dark
    public var lastPlace = -Double.infinity
    public var dump = "frame,id,x,y\n"
    public var dumpFrames = "frame,timestamp,fx,fy,cx,cy\n"   // beside the tracks: <file>.frames
    public var firstRecorded = 0                  // the recording's first frame among those used
    public var trackSeconds = 0.0
    public var times = TrackingTimes()            // shared with the lanes read together
    public var trackerSeconds = 0.0               // in this lane's tracker
    public var firstFrameLost = false
    // The part being read: its rows (without that of a first frame that cannot be read) and
    // the intrinsics of the camera image to the pixels of its video.
    public var frameT: [Double] = []
    public var frames: [String: [Double]] = [:]
    public var toVideo = 1.0
    public var partRecording = false
    public var medianFrames = 0                   // frames that took the recording's median intrinsics (no own row)

    public init(config cfg: RecordingPassConfig, kept: [(t: Double, a: V3, w: V3)], context: PassContext, fx: Double, fy: Double, cx: Double, cy: Double) {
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
        // Without confidence pictures (a recording made with the camera alone) the LiDAR term has
        // nothing to give: the app gives no depth then, and the reason for the log (`finishRecordingPass`).
        lidar = cfg.wholeFit && cfg.wholeFitDepth ? context.depth : nil
        self.fx = fx; self.fy = fy; self.cx = cx; self.cy = cy
    }

    /// A part begins: its rows paired with its pictures, and its size against the camera image.
    /// `videoRows`: the height of the part's video; `firstFrameLost`: its first picture cannot be
    /// read (the reader's `firstVideoFrameLost`).
    public func begin(_ part: RecordingPart, videoRows partRows: Double, firstFrameLost: Bool, cameraRows: Double) {
        if part.recording { firstRecorded = t.count }
        let paired = cfg.dropRowOfLostFrame ? part.pairedWithPictures(firstFrameLost: firstFrameLost) : part
        frameT = paired.frameT; frames = paired.frames
        // Intrinsics of the camera image, to the pixels of this video.
        toVideo = part.recording || cameraRows <= 0 || partRows <= 0 ? 1.0 : partRows / cameraRows
        partRecording = part.recording
    }

    /// The recording begins while it is still being written (`DuringRecordingTracker`), as
    /// `begin` begins it for a video whose first picture can be read; its rows grow with `grow`.
    public func beginGrowing(_ table: [String: [Double]]) {
        firstRecorded = t.count
        grow(table)
        toVideo = 1.0
        partRecording = true
    }
    public func grow(_ table: [String: [Double]]) {
        frameT = table["timestamp"] ?? []; frames = table
    }

    /// More IMU samples at the end (`DuringRecordingTracker`), or all of them once the recording is complete.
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
        if cfg.everyNth > 0 {
            if index % cfg.everyNth != 0 { return false }   // for checks: as before 30 Nov 2026
        } else {
            if frameT[index] - lastChosen < spacing { return false }
            lastChosen = frameT[index]
        }
        // Only frames with IMU samples on both sides (the recording's IMU starts a little
        // after its first frame).
        let onImuClock = frameT[index] + cfg.assumedDelay
        if onImuClock < imuT[0] + 0.005 + cfg.delaySearch || onImuClock > imuT[imuT.count - 1] - 0.005 - cfg.delaySearch { return false }
        return true
    }

    /// The working image this lane makes of a frame: its factor and whether it is turned into light.
    public func imageKey(height: Int) -> String { "\(max(1, height / cfg.tracker.workingHeight)) \(cfg.linear)" }

    /// Tracks picture `index`. `picture` is nil if the frame's pixels cannot be read; its image
    /// is the working image (`imageKey`).
    public func take(_ index: Int, picture: TrackFrame?) {
        // The gyro up to a little past the frame, as the tracker has it while recording.
        while nextGyro < imuT.count && imuT[nextGyro] <= frameT[index] + 0.2 {
            let w = kept[nextGyro].w
            tracker.addGyro(timestamp: imuT[nextGyro], x: w.x, y: w.y, z: w.z)
            nextGyro += 1
        }
        guard let picture = picture else { return }
        let image = picture.image, shrunk = picture.shrunk
        let width = picture.width, height = picture.height
        let factor = max(1, height / cfg.tracker.workingHeight)
        if cfg.dimBelow > 0 {
            let brightNow = image.mean
            if dimMode {
                if brightNow > cfg.dimBelow * cfg.dimHysteresis && frameT[index] - dimSince >= cfg.dimDwell {
                    dimMode = false; dimSince = frameT[index]; dimSwitches += 1
                }
            } else if brightNow < cfg.dimBelow && frameT[index] - dimSince >= cfg.dimDwell {
                dimMode = true; dimSince = frameT[index]; dimSwitches += 1; dimSkip = false
            }
            if dimMode {
                dimSkip.toggle()
                if dimSkip { dimSkipped += 1; return }
            }
        }
        if let url = cfg.dumpTracks, t.count == 0 || t.count == 300 {
            var pgm = Data("P5 \(image.width) \(image.height) 255\n".utf8)
            pgm.append(contentsOf: image.data.map { UInt8(max(0, min(255, $0.rounded()))) })
            try? pgm.write(to: url.appendingPathExtension("frame\(t.count).pgm"))
        }
        // A block of `factor` pixels became one: the centre of working pixel x is at
        // (x + 0.5) * factor - 0.5 of the frame, and the principal point moves alike. A frame
        // the decoder made smaller (`scaledDecode`) counts as made smaller by its factor too, but
        // the decoder's pixel x sits at x * shrunk of the frame, not in the middle of its block
        // (measured on the Mac, 3 Dec 2026: 0.35 to 0.41 working pixels, as (shrunk - 1) / 2).
        // The block's average reads every second pixel from factor 4 on, which puts it half a
        // pixel of the frame before the block's centre for an even factor (`sampleShift`; 0.08
        // working pixels at 240 of 1440 rows); the principal point, the LiDAR's and the colour's
        // place follow the pixels read (before 4 Dec 2026 they assumed the centre).
        let sampled = GrayImage.sampleShift(factor: factor), shift = sampled / Float(factor)
        let s = Float(1) / Float(factor * shrunk)
        let half = (shrunk == 1 ? 0.5 * (1 - s) : 0.5 * (1 - Float(1) / Float(factor))) + shift
        let centre: Float = shrunk == 1 ? 0.5 + shift : half + 0.5 * s   // of a working pixel, as a share of the frame's
        var kfx = fx, kfy = fy, kcx = cx, kcy = cy
        if cfg.perFrameIntrinsics, let a = frames["fx"], let b = frames["fy"], let c = frames["cx"], let d = frames["cy"],
           index < a.count, index < b.count, index < c.count, index < d.count,
           a[index].isFinite, b[index].isFinite, c[index].isFinite, d[index].isFinite, a[index] > 0 {
            kfx = a[index]; kfy = b[index]; kcx = c[index]; kcy = d[index]
        } else {
            medianFrames += 1
        }
        if toVideo != 1 {
            kfx *= toVideo; kfy *= toVideo
            kcx = (kcx + 0.5) * toVideo - 0.5; kcy = (kcy + 0.5) * toVideo - 0.5
        }
        let wfx = Float(kfx) * s, wfy = Float(kfy) * s, wcx = Float(kcx) * s - half, wcy = Float(kcy) * s - half
        let seen = tracker.process(image: image, timestamp: frameT[index], fx: wfx, fy: wfy, cx: wcx, cy: wcy)
        if partRecording { recorded += 1; if seen.brightness < cfg.darkBelow { dark += 1 } }
        if cfg.tracker.stuckCountOnly && seen.brightness < cfg.tracker.stuckBelow && seen.brightness >= cfg.tracker.countAbove {   // for checks
            stuckCount.frames += 1; stuckCount.stuck += seen.stuck; stuckCount.tracked += seen.tracked
            stuckCount.gate += seen.gateRejected
            for i in 0..<4 { lossAll[i] += seen.lossAll[i]; lossYoung[i] += seen.lossStuckYoung[i]; lossOld[i] += seen.lossStuckOld[i] }
            newYoung += seen.stuckNewYoung; newOld += seen.stuckNewOld; verifyRejected += seen.verifyRejected
        }
        let tracks = tracker.tracks
        // Probation in the dark (`probation`): a track reaches the odometry only once it has been
        // followed for `probation` s, in frames darker than `probationBelow`; the tracker and
        // everything else see every track.
        for tr in tracks where firstSeen[tr.id] == nil { firstSeen[tr.id] = frameT[index] }
        var handed = [Bool](repeating: true, count: tracks.count)
        if cfg.fisheye.count == 4 {   // a fisheye's points far from the axis (`fisheyeMaxDeg`)
            for (i, tr) in tracks.enumerated() where !cfg.usable((tr.x - wcx) / wfx, (tr.y - wcy) / wfy) { handed[i] = false }
        }
        if cfg.probation > 0 && seen.brightness < cfg.probationBelow {
            for (i, tr) in tracks.enumerated() where frameT[index] - firstSeen[tr.id]! < cfg.probation - 1e-6 { handed[i] = false }
            probationCount.dimFrames += 1; probationCount.tracks += tracks.count
            probationCount.withheld += handed.filter { !$0 }.count
        }
        // The colour of every new track, from the frame's colour planes (`TrackFrame.colourLookup`).
        for p in tracks where colour[p.id] == nil {
            let px = min(max(Int(((p.x + 0.5) * Float(factor) + sampled).rounded(.down)), 0), width - 1)
            let py = min(max(Int(((p.y + 0.5) * Float(factor) + sampled).rounded(.down)), 0), height - 1)
            guard let c = picture.colour(px, py) else { break }
            colour[p.id] = c
        }
        if cfg.dumpTracks != nil {
            for p in tracks { dump += String(format: "%d,%d,%.3f,%.3f\n", t.count, p.id, p.x, p.y) }
            dumpFrames += String(format: "%d,%.6f,%.4f,%.4f,%.4f,%.4f\n", t.count, frameT[index], wfx, wfy, wcx, wcy)
        }
        let frameRays = tracks.map { p -> SIMD3<Float> in
            let ray = cfg.undistorted((p.x - wcx) / wfx, (p.y - wcy) / wfy)
            return simd_normalize(ray)
        }
        if (cfg.loopClosing || cfg.rejoin) && frameT[index] - lastPlace >= cfg.loop.every {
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
        perUnit.append(SIMD2<Float>(wfx / Float(image.width), wfy / Float(image.height)))
        brightness.append(seen.brightness)
        if cfg.wholeFit {
            var sum: Float = 0
            let w = image.width, h = image.height
            image.data.withUnsafeBufferPointer { d in
                for y in 0..<(h - 1) { for x in 0..<(w - 1) {
                    let v = d[y * w + x]
                    sum += abs(d[y * w + x + 1] - v) + abs(d[(y + 1) * w + x] - v)
                } }
            }
            sharpness.append(sum / Float(max((w - 1) * (h - 1), 1)))
        }
        t.append(frameT[index])
        ids.append(tracks.indices.filter { handed[$0] }.map { Int32(truncatingIfNeeded: tracks[$0].id) })
        rays.append(frameRays.indices.filter { handed[$0] }.map { frameRays[$0] })
        if let lidar = lidar {
            let kept = tracks.indices.filter { handed[$0] }
            if partRecording, let number = frames["frame"]?[index], number.isFinite {
                ranges.append(lidar.ranges(frame: Int(number),
                                           at: kept.map { SIMD2<Float>((tracks[$0].x + centre) / Float(image.width), (tracks[$0].y + centre) / Float(image.height)) },
                                           rays: kept.map { frameRays[$0] }))
            } else {
                ranges.append([Float](repeating: 0, count: kept.count))
            }
        }
        rows = image.height
        focal = Double((wfx * wfy).squareRoot()) * cfg.referenceRows / Double(max(rows, 1))
    }

    /// The camera delay from the first `frames` tracked frames (all if nil), as
    /// `finishRecordingPass` estimates it from all of them: for ORB-SLAM3 following the
    /// recording, which needs a delay before its first frame (`DuringRecordingOrbSlam`).
    public func delayEstimate(frames n: Int? = nil) -> CameraDelayEstimate? {
        let n = min(n ?? t.count, t.count)
        let toCamera = cfg.mounting.transpose
        return estimateCameraDelay(t: Array(t[..<n]), ids: Array(ids[..<n]), rays: Array(rays[..<n]), imuT: imuT,
                                   gyro: kept.map { toCamera * $0.w }, start: cfg.assumedDelay, search: cfg.delaySearch)
    }
}
