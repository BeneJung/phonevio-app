//
//  LiveTracker.swift
//  Our VIO
//
//  The point tracker, the same while recording (live guidance and preview) and in the pass
//  after a recording. It is the tracker of the offline pipeline (phonevio/vio/frontend.py) at
//  240 rows:
//
//  - the search for every point starts where the gyro says the point went, so only the few
//    pixels caused by translation are left for the image search (Lucas-Kanade, one level);
//  - every image is divided by its local mean, because Lucas-Kanade assumes that a point
//    keeps its brightness and exposure changes and lamp flicker break that;
//  - a point is kept only if it can be followed back to where it came from, and only if its
//    motion after the gyro's prediction is like that of the others (outlier gate);
//  - new corners (Shi-Tomasi) are taken where there is room, strongest first, and only if they
//    can be followed into the previous image and back.
//

import Foundation
import simd
import Accelerate
import os

public struct LiveTrackerConfig {
    public var workingHeight: Int = 240        // image rows the tracker works on
    public var maxPoints: Int = 300
    public var minDistance: Float = 7.5        // px between points
    public var window: Int = 15                // Lucas-Kanade window, odd
    public var iterations: Int = 10
    public var forwardBackward: Float = 0.5    // px
    public var border: Int = 4                 // px
    public var gainRadius: Int = 9             // px, half width of the local mean
    public var quality: Float = 0.01           // corner threshold relative to the strongest corner
    public var detectOver: Float = 2.0         // corners tried per free slot
    public var outlier: Float = 10.0           // px from the common motion not explained by the gyro
    // A jolt (a footstep) moves the picture some pixels otherwise than the gyro says, the other way in
    // the next frame, and on a repeating pattern (paving) the search then lands on the wrong stone.
    // Where fewer than this share of the points can be followed, they are followed again without
    // the common part of the last motion in the start. 0: off. On since 21 Dec 2026: live, over eight
    // phone recordings, 7.3 to 4.3 losses of the map per run (three seeds); 4a0bc0e51a 2 to none.
    public var recoverBelow: Float = 0.8
    public var establishedAfter: Double = 0.3  // s a point must have been tracked to count
    public var parallax: Double = 1.0          // deg between two rays of a point before it can be placed in 3D
    public var cameraDelay: Double = 0         // s, frame timestamp to gyro clock
    public var gyroBuffer: Int = 600           // samples kept
    public var minTexture: Float = 0.002       // smaller eigenvalue of the window gradients, per pixel
    // For drawing only (`LiveTracker.trackChecks`): once the gyro has moved the image by
    // `checkAfter` px (at 240 rows) since a point was last checked, the point counts as moving
    // with the scene if it moved at least `checkShare` of that. In a dark picture points sit on
    // the sensor's own pattern and stay put while the camera turns.
    public var checkAfter: Float = 2.0
    public var checkShare: Float = 0.25
    // How the camera sits in the device: its axes in the device's axes, as columns (`RecordingPassConfig.mounting`).
    // The gyro is turned into the camera's axes with it (`addGyro`); the iPhone's by default.
    public var mounting = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))

    // Options of the front end (21 Dec 2026), all off by default: off, the tracker is the one before
    // to the bit.
    //
    // Corner quota per tile: the picture is cut into `tileColumns` x `tileRows` tiles and each takes
    // at most its share of `maxPoints` (the points it already has counted); the threshold is relative
    // to the strongest free corner of the tile, but never below `tileFloor` of the picture's one.
    // New corners are taken in turn from the tiles, strongest of each first.
    public var tileColumns: Int = 0            // 0: no tiles
    public var tileRows: Int = 0
    public var tileFloor: Float = 0.1
    // Soft quota instead (`tileMinimum` > 0): no tile is capped; a tile with fewer than `tileMinimum`
    // points is topped up first, from its strongest free corners above `tileFloor` of the picture's
    // threshold, then corners come as without tiles. With `tileBelow` > 0 the top-up only runs while
    // fewer than `tileBelow` x `maxPoints` points are followed.
    public var tileMinimum: Int = 0
    public var tileBelow: Float = 0
    // Lucas-Kanade over `levels` pyramid levels (2 x 2 averages of the gain-normalised picture),
    // coarsest first, each from the gyro's prediction carried down; 1: one level, as before.
    public var levels: Int = 1
    // Settings that follow the picture: a larger Lucas-Kanade window (`wideWindow`) in a dark picture
    // (mean below `darkBelow`, 0-255) or when the points' motion after the gyro spread by more than
    // `wideAfter` px in the frame before; a gate for outliers that widens with that spread (3 robust
    // standard deviations, from `outlier` up to twice it); and a corner threshold that halves (down
    // to `qualityLeast`) while the picture holds fewer than half of `maxPoints`, and goes back
    // towards `quality` once it holds most of them.
    public var adaptiveWindow = false
    public var adaptiveGate = false
    public var adaptiveQuality = false
    public var wideWindow: Int = 21
    public var darkBelow: Float = 40
    public var wideAfter: Float = 2.0
    public var qualityLeast: Float = 0.001
    // Coarse to fine (22 Dec 2026, docs/COARSE_TO_FINE.md): the points are followed at `workingHeight` rows
    // as before; each is then placed more exactly by Lucas-Kanade on the frame at (at least) `fineRows`
    // rows, from where the working picture put it, over a window of the same part of the scene. A place
    // more than `fineLimit` working px from the working picture's motion is not taken. 0: off. Without
    // `fineFeed` the fine places only go out (`tracks`): the same points are followed as without. With
    // it the tracker goes on from them. Only where the caller hands `process` the finer picture.
    public var fineRows: Int = 0
    public var fineIterations: Int = 3
    public var fineLimit: Float = 1.0
    public var fineFeed = false

    public init() {}
}

public struct LiveTrackerStats {
    public var timestamp: Double = 0
    public var tracked: Int = 0          // points followed into this frame
    public var established: Int = 0      // of those, followed for at least `establishedAfter`
    public var mappable: Int = 0         // of those, seen from two places: usable by the odometry
    public var corners: Int = 0          // free corners the detector found in this frame (before the limit)
    public var added: Int = 0
    public var turnRate: Double = 0      // rad/s, mean since the previous frame
    public var flow: Float = 0           // median image motion, px at working resolution
    public var brightness: Float = 0     // mean, 0-255

    public init() {}
}

/// The frame at a finer size than the working picture (`LiveTrackerConfig.fineRows`): a place x of the
/// working picture is at x * scale + offset in it.
public struct FinePicture {
    public var image: GrayImage
    public var scale: Float
    public var offset: Float

    /// From a frame averaged in blocks: `working` the working picture's block, `fine` the finer one's.
    public init(image: GrayImage, working: Int, fine: Int) {
        self.image = image
        scale = Float(working) / Float(fine)
        let shift = (GrayImage.sampleShift(factor: working) - GrayImage.sampleShift(factor: fine)) / Float(fine)
        offset = 0.5 * scale - 0.5 + shift
    }

    func from(_ p: SIMD2<Float>) -> SIMD2<Float> { p * scale + offset }
}

/// Gray image as floats, row by row.
public struct GrayImage {
    public let width: Int
    public let height: Int
    public var data: [Float]

    public init(width: Int, height: Int) {
        self.width = width
        self.height = height
        self.data = [Float](repeating: 0, count: width * height)
    }

    /// Average over `factor` x `factor` blocks of an 8 bit image (the luma plane of a frame).
    /// With `linear`, the averages are turned from the camera's encoding (gamma 2.2) into
    /// values proportional to the light.
    public init(luma: UnsafePointer<UInt8>, width: Int, height: Int, bytesPerRow: Int, factor: Int, linear: Bool = false) {
        let w = width / factor, h = height / factor
        self.width = w
        self.height = h
        var out = [Float](repeating: 0, count: w * h)
        // Every second pixel of a block is enough for an average and halves the reads.
        let step = factor >= 4 ? 2 : 1
        var count = 0
        var i = 0
        while i < factor { count += 1; i += step }
        var norm = 1.0 / Float(count * count)
        // With vDSP (4 Dec 2026; before, a loop per pixel): the pixels read of a row as floats, the
        // rows of a block added, then the columns of a block. Every sum is a whole number below
        // 2^24, so exact in any order, and then times `norm` as before: the same pixels to the bit.
        // A row is read at every `pick`-th pixel (every second where the blocks allow it), `per` per block,
        // of which every `at`-th is summed.
        let pick = factor % step == 0 ? step : 1, per = factor / pick, at = step / pick
        let columns = w * per
        var line = [Float](repeating: 0, count: columns), sums = [Float](repeating: 0, count: columns)
        out.withUnsafeMutableBufferPointer { o in
            line.withUnsafeMutableBufferPointer { l in
                sums.withUnsafeMutableBufferPointer { s in
                    let n = vDSP_Length(columns), wn = vDSP_Length(w)
                    for y in 0..<h where w > 0 {
                        vDSP_vfltu8(luma + y * factor * bytesPerRow, pick, s.baseAddress!, 1, n)
                        var dy = step
                        while dy < factor {
                            vDSP_vfltu8(luma + (y * factor + dy) * bytesPerRow, pick, l.baseAddress!, 1, n)
                            vDSP_vadd(s.baseAddress!, 1, l.baseAddress!, 1, s.baseAddress!, 1, n)
                            dy += step
                        }
                        let row = o.baseAddress! + y * w
                        if count == 1 {
                            vDSP_vsmul(s.baseAddress!, per, &norm, row, 1, wn)
                            continue
                        }
                        vDSP_vadd(s.baseAddress!, per, s.baseAddress! + at, per, row, 1, wn)
                        for k in 2..<max(count, 2) { vDSP_vadd(row, 1, s.baseAddress! + k * at, per, row, 1, wn) }
                        vDSP_vsmul(row, 1, &norm, row, 1, wn)
                    }
                }
            }
            if linear {
                for i in 0..<(w * h) { o[i] = 255 * powf(o[i] / 255, 2.2) }
            }
        }
        self.data = out
    }

    /// Where the pixels `init(luma:)` reads of a block lie on average, against the block's
    /// centre, in pixels of the frame: every second pixel (factor 4 and up) starts at the block's
    /// first, so an even factor reads half a pixel before the centre (factor 6: 0, 2, 4 against
    /// 2.5); odd factors and every pixel read are centred (0).
    public static func sampleShift(factor: Int) -> Float {
        let step = factor >= 4 ? 2 : 1
        var count = 0, i = 0
        while i < factor { count += 1; i += step }
        return Float(step * (count - 1)) / 2 - Float(factor - 1) / 2
    }

    /// The image divided by its local mean (box of half width `radius`), scaled to mid gray.
    public func gainNormalised(radius: Int) -> GrayImage {
        let w = width, h = height
        // Summed area table with one row and column of zeros in front.
        var table = [Double](repeating: 0, count: (w + 1) * (h + 1))
        data.withUnsafeBufferPointer { s in
            table.withUnsafeMutableBufferPointer { t in
                for y in 0..<h {
                    var rowSum: Double = 0
                    for x in 0..<w {
                        rowSum += Double(s[y * w + x])
                        t[(y + 1) * (w + 1) + x + 1] = t[y * (w + 1) + x + 1] + rowSum
                    }
                }
            }
        }
        var out = GrayImage(width: w, height: h)
        data.withUnsafeBufferPointer { s in
            table.withUnsafeBufferPointer { t in
                out.data.withUnsafeMutableBufferPointer { o in
                    for y in 0..<h {
                        let y0 = max(0, y - radius), y1 = min(h, y + radius + 1)
                        for x in 0..<w {
                            let x0 = max(0, x - radius), x1 = min(w, x + radius + 1)
                            let sum = t[y1 * (w + 1) + x1] - t[y0 * (w + 1) + x1]
                                - t[y1 * (w + 1) + x0] + t[y0 * (w + 1) + x0]
                            let mean = Float(sum) / Float((y1 - y0) * (x1 - x0))
                            o[y * w + x] = min(255, 96 * (s[y * w + x] + 8) / (mean + 8))
                        }
                    }
                }
            }
        }
        return out
    }

    /// Half the size: the mean of every 2 x 2 block (a level of the pyramid, `levels`).
    public func halved() -> GrayImage {
        var out = GrayImage(width: width / 2, height: height / 2)
        for y in 0..<out.height {
            for x in 0..<out.width {
                let i = 2 * y * width + 2 * x
                out.data[y * out.width + x] = 0.25 * (data[i] + data[i + 1] + data[i + width] + data[i + width + 1])
            }
        }
        return out
    }

    public var mean: Float {
        var sum: Float = 0
        for v in data { sum += v }
        return sum / Float(max(data.count, 1))
    }
}

public final class LiveTracker {
    private struct Point {
        let id: Int                 // the same for as long as the point is followed
        var x: Float
        var y: Float
        var born: Double
        var residual: SIMD2<Float>  // image motion the gyro did not explain, px per second
        var firstRay: SIMD3<Float>  // direction at the first sighting, in the frame `attitude` refers to
        var mappable: Bool
        var checkedAt = SIMD2<Float>(0, 0)   // where the point was when it was last checked (`trackChecks`)
        var turned = SIMD2<Float>(0, 0)      // image motion by the gyro since then
        var checking = false
        var check: Bool?                     // last check: true moved with the scene, false stayed put, nil not yet
        var exact = SIMD2<Float>(0, 0)       // the place in the finer picture, in working px (`fineRows`)
    }

    /// One point's way there and back; nil where it was lost.
    private struct Followed {
        var forward: SIMD2<Float>?
        var back: SIMD2<Float>?
    }

    public private(set) var config: LiveTrackerConfig
    private var points: [Point] = []
    private var nextID = 0
    private var previous: [GrayImage]?   // the picture before, gain normalised, and its pyramid (`levels`)
    private var previousFine: FinePicture?   // the finer picture before, gain normalised (`fineRows`)
    private var previousTime: Double = 0
    // Camera orientation from the gyro alone, relative to the first frame. It drifts, but
    // only differences over the second or so a point lives are used.
    private var attitude = matrix_identity_float3x3

    // Gyro samples in the camera frame, oldest first. Filled from the motion queue.
    private var gyro: [(t: Double, w: SIMD3<Double>)] = []
    private let gyroLock = NSLock()

    /// Time markers of the steps (Instruments); none unless set.
    public var markers = OSSignposter.disabled
    // State of the options (`adaptive...`).
    private var spread: Float = 0                 // median distance of the motions after the gyro from their median, last frame
    private var quality: Float?                   // the corner threshold now (`adaptiveQuality`)

    /// The points followed several at a time on the cores, and the corner strengths found
    /// meanwhile (the pass after a recording). Each point is followed on its own, so the results
    /// are the same to the bit; off while recording, to leave the cores to the recording.
    public var parallel = false

    /// Frames in which the points were followed a second time (`LiveTrackerConfig.recoverBelow`).
    public private(set) var recovered = 0
    /// Points placed in the finer picture, those that kept the working picture's motion, and the
    /// sum of the distances between the two motions, working px (`LiveTrackerConfig.fineRows`).
    public private(set) var refined = 0, unrefined = 0, refinedBy = 0.0

    public init(config: LiveTrackerConfig = LiveTrackerConfig()) {
        self.config = config
    }

    /// The points of the last processed frame, at working resolution: what an odometry
    /// takes as input (the same point keeps its id from frame to frame).
    public var tracks: [(id: Int, x: Float, y: Float)] {
        config.fineRows > 0 && !config.fineFeed ? points.map { ($0.id, $0.exact.x, $0.exact.y) } : points.map { ($0.id, $0.x, $0.y) }
    }

    /// For each of `tracks`: whether the point was last seen to move with the scene as the
    /// camera turned (true), to stay put in the image (false), or not checked yet (nil).
    public var trackChecks: [Bool?] { points.map { $0.check } }

    public func reset() {
        points.removeAll()
        previous = nil
        previousFine = nil
        attitude = matrix_identity_float3x3
        spread = 0
        quality = nil
    }

    /// Gyro sample in the device frame of CoreMotion [rad/s]. The back camera image of an
    /// iPhone has x along -y of the device, y along -x and z along -z; the offline
    /// calibration finds this same mounting on every iPhone model tried. Another mounting
    /// (`LiveTrackerConfig.mounting`) turns the sample by its transpose; the iPhone's keeps the
    /// literal, so that its bits stay as they were.
    public func addGyro(timestamp: Double, x: Double, y: Double, z: Double) {
        let m = config.mounting
        let w = m == M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1)) ? SIMD3<Double>(-y, -x, -z) : m.transpose * V3(x, y, z)
        gyroLock.lock()
        gyro.append((timestamp, w))
        if gyro.count > config.gyroBuffer { gyro.removeFirst(gyro.count - config.gyroBuffer * 2 / 3) }
        gyroLock.unlock()
    }

    /// Rotation that takes a ray in the camera frame at t1 to the camera frame at t2, and
    /// the mean rotation speed in between. Identity if the gyro does not cover the interval.
    private func gyroRotation(from t1: Double, to t2: Double) -> (simd_double3x3, Double) {
        gyroLock.lock()
        let samples = gyro
        gyroLock.unlock()
        var R = matrix_identity_double3x3
        guard samples.count >= 2, t2 > t1, samples.first!.t <= t1 + 0.05, samples.last!.t >= t2 - 0.05 else {
            return (R, 0)
        }
        // Steps end at every gyro sample inside the interval; the rate of a step is the one
        // at its middle, linear between the two samples around it.
        var edges: [Double] = [t1]
        for s in samples where s.t > t1 && s.t < t2 { edges.append(s.t) }
        edges.append(t2)
        var angle = 0.0
        var i = 0
        for k in 0..<(edges.count - 1) {
            let mid = 0.5 * (edges[k] + edges[k + 1])
            while i + 2 < samples.count && samples[i + 1].t <= mid { i += 1 }
            let span = samples[i + 1].t - samples[i].t
            let a = span > 0 ? min(max((mid - samples[i].t) / span, 0), 1) : 0
            let w = samples[i].w + a * (samples[i + 1].w - samples[i].w)
            let step = w * (edges[k + 1] - edges[k])
            angle += simd_length(step)
            R = R * LiveTracker.exp(step)
        }
        // R takes camera(t2) coordinates to camera(t1); rays of fixed points go the other way.
        return (R.transpose, angle / (t2 - t1))
    }

    private static func exp(_ v: SIMD3<Double>) -> simd_double3x3 {
        let angle = simd_length(v)
        if angle < 1e-12 { return matrix_identity_double3x3 }
        let q = simd_quatd(angle: angle, axis: v / angle)
        return simd_double3x3(q)
    }

    /// One frame. `image` is at working resolution; fx, fy, cx, cy refer to it. `fine`: the same
    /// frame at more rows, for `LiveTrackerConfig.fineRows`.
    public func process(image: GrayImage, timestamp: Double, fx: Float, fy: Float, cx: Float, cy: Float,
                        fine: FinePicture? = nil) -> LiveTrackerStats {
        var cfg = config
        if cfg.adaptiveWindow && (image.mean < cfg.darkBelow || spread > cfg.wideAfter * Float(image.height) / 240) {
            cfg.window = cfg.wideWindow
        }
        if cfg.adaptiveQuality { cfg.quality = quality ?? cfg.quality }
        var stats = LiveTrackerStats()
        stats.timestamp = timestamp
        stats.brightness = image.mean
        let current = markers.withIntervalSignpost("tracker gain") { image.gainNormalised(radius: cfg.gainRadius) }
        var pyramid = [current]
        while pyramid.count < cfg.levels, pyramid.last!.width >= 2 * (cfg.window + 6), pyramid.last!.height >= 2 * (cfg.window + 6) {
            pyramid.append(pyramid.last!.halved())
        }
        var currentFine: FinePicture?
        if cfg.fineRows > 0, var f = fine {
            f.image = f.image.gainNormalised(radius: Int((Float(cfg.gainRadius) * f.scale).rounded()))
            currentFine = f
        }
        let w = Float(image.width), h = Float(image.height), b = Float(cfg.border)
        func inside(_ x: Float, _ y: Float) -> Bool { x >= b && x < w - b && y >= b && y < h - b }
        /// Where the gyro puts a point of the picture before (nil: behind the camera).
        func predicted(_ x: Float, _ y: Float, _ R: simd_float3x3) -> SIMD2<Float>? {
            let ray = R * SIMD3<Float>((x - cx) / fx, (y - cy) / fy, 1)
            guard ray.z > 1e-3 else { return nil }
            return SIMD2<Float>(fx * ray.x / ray.z + cx, fy * ray.y / ray.z + cy)
        }
        // The corner strengths of this picture, found while the points are followed (`parallel`).
        var scores: ([Float], Float)?

        var rotation = matrix_identity_double3x3
        let dt = timestamp - previousTime
        let before = dt > 0 && dt < 0.5 ? previous : nil
        if let before = before {
            let (R, rate) = gyroRotation(from: previousTime + cfg.cameraDelay, to: timestamp + cfg.cameraDelay)
            rotation = R
            stats.turnRate = rate
            let Rf = simd_float3x3(SIMD3<Float>(R.columns.0), SIMD3<Float>(R.columns.1), SIMD3<Float>(R.columns.2))
            attitude = attitude * Rf.transpose
            let cosParallax = Float(cos(cfg.parallax * .pi / 180))
            var results: [(Point, SIMD2<Float>, SIMD2<Float>)] = []
            let mark = markers.beginInterval("tracker follow", id: markers.makeSignpostID())
            /// Every point there and back, from the start given; the corner strengths of this
            /// picture meanwhile (`parallel`: on the cores, several points at a time).
            func follow(_ starts: [(point: Point, pred: SIMD2<Float>, start: SIMD2<Float>)]) -> [(Point, SIMD2<Float>, SIMD2<Float>)] {
                var followed: [Followed]?
                if parallel && points.count > 1 {
                    followed = LiveTracker.followBoth(starts.map { SIMD4<Float>($0.point.x, $0.point.y, $0.start.x, $0.start.y) },
                                                      from: before, to: pyramid, cfg: cfg, inside: inside,
                                                      alongside: scores == nil ? { scores = LiveTracker.cornerScores(of: image, cfg: cfg) } : nil)
                }
                var out: [(Point, SIMD2<Float>, SIMD2<Float>)] = []
                out.reserveCapacity(starts.count)
                for (k, s) in starts.enumerated() {
                    let from = SIMD2<Float>(s.point.x, s.point.y)
                    guard let q = followed != nil ? followed![k].forward
                                                  : LiveTracker.follow(before, pyramid, from, s.start, cfg),
                          inside(q.x, q.y),
                          let back = followed != nil ? followed![k].back
                                                     : LiveTracker.follow(pyramid, before, q, from, cfg),
                          simd_distance(back, from) < cfg.forwardBackward else { continue }
                    out.append((s.point, q, s.pred))
                }
                return out
            }
            var starts: [(point: Point, pred: SIMD2<Float>, start: SIMD2<Float>)] = []
            starts.reserveCapacity(points.count)
            for p in points {
                guard let pred = predicted(p.x, p.y, Rf), inside(pred.x, pred.y) else { continue }
                starts.append((p, pred, pred + p.residual * Float(dt)))
            }
            results = follow(starts)
            if starts.count >= 40, Float(results.count) < cfg.recoverBelow * Float(starts.count) {
                // Each point's own part of the last motion (its depth) stays; the common part was the jolt.
                let last = LiveTracker.median(points.map { $0.residual })
                for k in starts.indices { starts[k].start = starts[k].pred + (starts[k].point.residual - last) * Float(dt) }
                let again = follow(starts)
                if again.count > results.count { results = again; recovered += 1 }
            }
            let motion = results.map { $0.1 - $0.2 }   // less the gyro's prediction
            markers.endInterval("tracker follow", mark)
            // Points that move unlike all others after the gyro prediction are wrong matches
            // or moving objects.
            let common = LiveTracker.median(motion)
            var gate = cfg.outlier
            if cfg.adaptiveGate || cfg.adaptiveWindow {
                var d = motion.map { simd_distance($0, common) }
                d.sort()
                spread = d.isEmpty ? 0 : d[d.count / 2]
                if cfg.adaptiveGate { gate = min(max(cfg.outlier, 3 * 1.4826 * spread), 2 * cfg.outlier) }
            }
            if cfg.fineRows > 0 {
                results = results.filter { simd_distance($0.1 - $0.2, common) < gate }
                placeFinely(&results, to: currentFine, cfg: cfg, inside: inside)
            }
            var kept: [Point] = []
            var flows: [Float] = []
            for (p, q, pred) in results where cfg.fineRows > 0 || simd_distance(q - pred, common) < gate {
                var n = p
                flows.append(simd_distance(q, SIMD2<Float>(p.x, p.y)))
                n.x = q.x
                n.y = q.y
                n.residual = (q - pred) / Float(dt)
                if !n.checking { n.checking = true; n.checkedAt = SIMD2<Float>(p.x, p.y); n.turned = SIMD2<Float>(0, 0) }
                n.turned += pred - SIMD2<Float>(p.x, p.y)
                let should = simd_length(n.turned)
                if should >= cfg.checkAfter * Float(image.height) / 240 {
                    n.check = simd_distance(q, n.checkedAt) >= cfg.checkShare * should
                    n.checkedAt = q; n.turned = SIMD2<Float>(0, 0)
                }
                if !n.mappable {
                    // A point can be placed in 3D once it has been seen from two places:
                    // its direction, with the rotation taken out, must have changed.
                    let ray = attitude * simd_normalize(SIMD3<Float>((q.x - cx) / fx, (q.y - cy) / fy, 1))
                    n.mappable = simd_dot(ray, n.firstRay) < cosParallax
                }
                kept.append(n)
            }
            points = kept
            flows.sort()
            stats.flow = flows.isEmpty ? 0 : flows[flows.count / 2]
        } else {
            points.removeAll()
            attitude = matrix_identity_float3x3
        }
        stats.tracked = points.count
        stats.established = points.filter { timestamp - $0.born >= cfg.establishedAfter }.count
        stats.mappable = points.filter { $0.mappable }.count

        // New points where there is room.
        let want = cfg.maxPoints - points.count
        if want > 0 {
            let limit = Int((Float(want) * cfg.detectOver).rounded(.up))
            let existing = points.map { SIMD2<Float>($0.x, $0.y) }
            let (corners, found) = markers.withIntervalSignpost("tracker corners") {
                LiveTracker.corners(in: image, existing: existing, limit: limit, cfg: cfg, scores: scores)
            }
            stats.corners = found
            var base = SIMD2<Float>(0, 0)
            if !points.isEmpty { base = LiveTracker.median(points.map { $0.residual }) }
            let Rb = rotation.transpose
            let Rbf = simd_float3x3(SIMD3<Float>(Rb.columns.0), SIMD3<Float>(Rb.columns.1), SIMD3<Float>(Rb.columns.2))
            /// Where a corner of this picture should be in the one before: the gyro's rotation
            /// back and the common motion of the points.
            func back(_ c: SIMD2<Float>) -> SIMD2<Float>? { predicted(c.x, c.y, Rbf).map { $0 - base * Float(dt) } }
            let mark = markers.beginInterval("tracker check new", id: markers.makeSignpostID())
            // `parallel`: the corners checked several at a time, as many at once as are still wanted
            // (the loop stops when enough are in); the loop takes the results in order.
            var ahead: [Int: Followed] = [:], aheadUntil = 0
            for (k, c) in corners.enumerated() {
                if stats.added >= want { break }
                if let before = before {   // a new corner must be followable into the previous image
                    guard let start = back(c) else { continue }
                    if parallel && k >= aheadUntil {
                        var jobs: [SIMD4<Float>] = [], index: [Int] = []
                        var j = k
                        while j < corners.count && jobs.count < want - stats.added {
                            if let sj = back(corners[j]) {
                                jobs.append(SIMD4<Float>(corners[j].x, corners[j].y, sj.x, sj.y))
                                index.append(j)
                            }
                            j += 1
                        }
                        ahead = Dictionary(uniqueKeysWithValues: zip(index, LiveTracker.followBoth(jobs, from: pyramid, to: before, cfg: cfg, inside: inside)))
                        aheadUntil = j
                    }
                    let pre = parallel ? ahead[k] : nil
                    guard let q = pre != nil ? pre?.forward : LiveTracker.follow(pyramid, before, c, start, cfg),
                          inside(q.x, q.y),
                          let back = pre != nil ? pre?.back : LiveTracker.follow(before, pyramid, q, c, cfg),
                          simd_distance(back, c) < cfg.forwardBackward else { continue }
                }
                let ray = attitude * simd_normalize(SIMD3<Float>((c.x - cx) / fx, (c.y - cy) / fy, 1))
                nextID += 1
                points.append(Point(id: nextID, x: c.x, y: c.y, born: timestamp, residual: base, firstRay: ray, mappable: false, exact: c))
                stats.added += 1
            }
            markers.endInterval("tracker check new", mark)
        }
        if cfg.adaptiveQuality {
            let q = quality ?? config.quality
            if points.count < cfg.maxPoints / 2 { quality = max(q * 0.5, cfg.qualityLeast) }
            else if points.count >= cfg.maxPoints * 4 / 5 { quality = min(q * 1.5, config.quality) }
        }
        previous = pyramid
        previousFine = currentFine
        previousTime = timestamp
        return stats
    }

    /// The points followed into this frame, placed in the finer picture (`fineRows`): from where each
    /// was in the finer picture before, starting at the working picture's motion. Sets `exact`, and
    /// with `fineFeed` the place the tracker goes on from.
    private func placeFinely(_ results: inout [(Point, SIMD2<Float>, SIMD2<Float>)], to now: FinePicture?, cfg: LiveTrackerConfig,
                             inside: (Float, Float) -> Bool) {
        var found = [SIMD2<Float>?](repeating: nil, count: results.count)
        if let a = previousFine, let b = now, a.image.width == b.image.width, a.image.height == b.image.height, a.scale == b.scale {
            var c = cfg
            c.window = 2 * Int((Float(cfg.window / 2) * a.scale).rounded()) + 1
            c.iterations = cfg.fineIterations
            c.minTexture = cfg.minTexture / (a.scale * a.scale)   // the gradients are per pixel
            let jobs = results.map { (a.from($0.0.exact), $0.1 - SIMD2<Float>($0.0.x, $0.0.y)) }
            let chunks = parallel ? min(jobs.count, 2 * ProcessInfo.processInfo.activeProcessorCount) : min(jobs.count, 1)
            found.withUnsafeMutableBufferPointer { o in
                DispatchQueue.concurrentPerform(iterations: chunks) { k in
                    for i in Swift.stride(from: k, to: jobs.count, by: chunks) {
                        let (from, motion) = jobs[i]
                        guard let q = LiveTracker.lucasKanade(a.image, b.image, from, from + motion * a.scale, c) else { continue }
                        let fineMotion = (q - from) / a.scale
                        if simd_distance(fineMotion, motion) < cfg.fineLimit { o[i] = fineMotion }
                    }
                }
            }
        }
        for i in results.indices {
            let p = results[i].0, motion = results[i].1 - SIMD2<Float>(p.x, p.y)
            var place = p.exact + (found[i] ?? motion)
            if let f = found[i] { refined += 1; refinedBy += Double(simd_distance(f, motion)) } else { unrefined += 1 }
            if cfg.fineFeed {
                if !inside(place.x, place.y) { place = results[i].1 }
                results[i].1 = place
            }
            results[i].0.exact = place
        }
    }

    private static func median(_ v: [SIMD2<Float>]) -> SIMD2<Float> {
        if v.isEmpty { return SIMD2<Float>(0, 0) }
        let xs = v.map { $0.x }.sorted(), ys = v.map { $0.y }.sorted()
        return SIMD2<Float>(xs[xs.count / 2], ys[ys.count / 2])
    }

    // MARK: - Lucas-Kanade

    /// `lucasKanade` there and back for each job (point, start), as the loops of `process` do it one
    /// after another (`parallel`): several at a time on the cores, the results in order. `alongside`
    /// runs at the same time.
    private static func followBoth(_ jobs: [SIMD4<Float>], from a: [GrayImage], to b: [GrayImage], cfg: LiveTrackerConfig,
                                   inside: (Float, Float) -> Bool, alongside: (() -> Void)? = nil) -> [Followed] {
        var out = [Followed](repeating: Followed(forward: nil, back: nil), count: jobs.count)
        let chunks = min(jobs.count, 2 * ProcessInfo.processInfo.activeProcessorCount)
        out.withUnsafeMutableBufferPointer { o in
            DispatchQueue.concurrentPerform(iterations: chunks + (alongside == nil ? 0 : 1)) { c in
                if c == chunks { alongside?(); return }
                for k in Swift.stride(from: c, to: jobs.count, by: chunks) {
                    let point = SIMD2<Float>(jobs[k].x, jobs[k].y), start = SIMD2<Float>(jobs[k].z, jobs[k].w)
                    guard let q = follow(a, b, point, start, cfg) else { continue }
                    o[k].forward = q
                    if inside(q.x, q.y) { o[k].back = follow(b, a, q, point, cfg) }
                }
            }
        }
        return out
    }

    @inline(__always)
    private static func sample(_ p: UnsafeBufferPointer<Float>, _ width: Int, _ x: Float, _ y: Float) -> Float {
        let x0 = Int(x), y0 = Int(y)
        let ax = x - Float(x0), ay = y - Float(y0)
        let i = y0 * width + x0
        let top = p[i] + ax * (p[i + 1] - p[i])
        let bottom = p[i + width] + ax * (p[i + width + 1] - p[i + width])
        return top + ay * (bottom - top)
    }

    /// `lucasKanade` over the pyramids `a` and `b` (`levels`): from the coarsest level down, each
    /// level starting from the motion found on the one above (from `start` at the top); a level
    /// that finds nothing passes its start on. One level: `lucasKanade` itself.
    private static func follow(_ a: [GrayImage], _ b: [GrayImage], _ p: SIMD2<Float>, _ start: SIMD2<Float>,
                               _ cfg: LiveTrackerConfig) -> SIMD2<Float>? {
        let top = min(a.count, b.count) - 1
        if top <= 0 { return lucasKanade(a[0], b[0], p, start, cfg) }
        var motion = start - p
        for l in Swift.stride(from: top, to: 0, by: -1) {
            let s = Float(1 << l)
            let pl = (p + 0.5) / s - 0.5   // centre of the 2 x 2 averages
            if let q = lucasKanade(a[l], b[l], pl, pl + motion / s, cfg) { motion = (q - pl) * s }
        }
        return lucasKanade(a[0], b[0], p, p + motion, cfg)
    }

    /// The gradients are taken from the first image, so the 2x2 system is built once.
    private static func lucasKanade(_ a: GrayImage, _ b: GrayImage, _ p: SIMD2<Float>, _ start: SIMD2<Float>,
                                    _ cfg: LiveTrackerConfig) -> SIMD2<Float>? {
        let half = cfg.window / 2
        let n = cfg.window
        let margin = Float(half + 2)
        let wa = Float(a.width), ha = Float(a.height)
        guard p.x >= margin, p.y >= margin, p.x < wa - margin - 1, p.y < ha - margin - 1 else { return nil }
        // One scratch area on the stack for the patch, the template and the gradients (4 Dec 2026;
        // before, four arrays per call, read with checks at every index): the same numbers.
        return withUnsafeTemporaryAllocation(of: Float.self, capacity: (n + 2) * (n + 2) + 3 * n * n) { scratch -> SIMD2<Float>? in
        let patch = scratch.baseAddress!, tpl = patch + (n + 2) * (n + 2), gx = tpl + n * n, gy = gx + n * n
        a.data.withUnsafeBufferPointer { s in
            for j in 0..<(n + 2) {
                for i in 0..<(n + 2) {
                    patch[j * (n + 2) + i] = sample(s, a.width, p.x + Float(i - half - 1), p.y + Float(j - half - 1))
                }
            }
        }
        var gxx: Float = 0, gxy: Float = 0, gyy: Float = 0
        for j in 0..<n {
            for i in 0..<n {
                let c = (j + 1) * (n + 2) + i + 1
                let dx = 0.5 * (patch[c + 1] - patch[c - 1])
                let dy = 0.5 * (patch[c + n + 2] - patch[c - n - 2])
                tpl[j * n + i] = patch[c]
                gx[j * n + i] = dx
                gy[j * n + i] = dy
                gxx += dx * dx
                gxy += dx * dy
                gyy += dy * dy
            }
        }
        let det = gxx * gyy - gxy * gxy
        let trace = gxx + gyy
        // Smaller eigenvalue per pixel: no texture, nothing to hold on to.
        let minEig = 0.5 * (trace - (trace * trace - 4 * det).squareRoot()) / Float(n * n)
        guard minEig > cfg.minTexture, det > 1e-9 else { return nil }
        var q = start
        let wb = Float(b.width), hb = Float(b.height)
        var ok = true
        b.data.withUnsafeBufferPointer { s in
            for _ in 0..<cfg.iterations {
                guard q.x >= margin, q.y >= margin, q.x < wb - margin - 1, q.y < hb - margin - 1 else {
                    ok = false
                    return
                }
                var bx: Float = 0, by: Float = 0
                for j in 0..<n {
                    let y = q.y + Float(j - half)
                    for i in 0..<n {
                        let e = sample(s, b.width, q.x + Float(i - half), y) - tpl[j * n + i]
                        bx += e * gx[j * n + i]
                        by += e * gy[j * n + i]
                    }
                }
                let dx = -(gyy * bx - gxy * by) / det
                let dy = -(gxx * by - gxy * bx) / det
                q.x += dx
                q.y += dy
                if dx * dx + dy * dy < 0.0009 { break }
            }
        }
        return ok ? q : nil
        }
    }

    // MARK: - Corners

    /// Shi-Tomasi corners (smaller eigenvalue of the 3x3 structure tensor), strongest first,
    /// at least `minDistance` from each other and from the existing points.
    /// Returns the chosen corners and how many candidates passed the threshold.
    /// `scores`: `cornerScores(of:cfg:)` of the same picture, if already there.
    private static func corners(in image: GrayImage, existing: [SIMD2<Float>], limit: Int,
                        cfg: LiveTrackerConfig, scores: ([Float], Float)? = nil) -> ([SIMD2<Float>], Int) {
        let w = image.width, h = image.height
        let b = max(cfg.border, 2)
        let (score, best) = scores ?? cornerScores(of: image, cfg: cfg)
        var candidates: [(Float, Int)] = []
        score.withUnsafeBufferPointer { sb in
            let score = sb.baseAddress!   // read without a check at every index (4 Dec 2026)
            for y in b..<max(h - b, b) {
                for x in b..<max(w - b, b) {
                    let i = y * w + x
                    let v = score[i]
                    if v <= best * 1e-5 || v <= 0 { continue }
                    // local maximum
                    if v < score[i - 1] || v < score[i + 1] || v < score[i - w] || v < score[i + w]
                        || v < score[i - w - 1] || v < score[i - w + 1] || v < score[i + w - 1] || v < score[i + w + 1] {
                        continue
                    }
                    candidates.append((v, i))
                }
            }
        }
        candidates.sort { $0.0 > $1.0 }
        // Grid of cells of the minimum distance: a point only has to be compared with the
        // points in its own and the neighbouring cells.
        let cell = cfg.minDistance
        let gw = Int(Float(w) / cell) + 1, gh = Int(Float(h) / cell) + 1
        var grid = [[SIMD2<Float>]](repeating: [], count: gw * gh)
        func free(_ p: SIMD2<Float>) -> Bool {
            let gx = Int(p.x / cell), gy = Int(p.y / cell)
            for j in max(0, gy - 1)...min(gh - 1, gy + 1) {
                for i in max(0, gx - 1)...min(gw - 1, gx + 1) {
                    for o in grid[j * gw + i] where simd_distance(o, p) < cell { return false }
                }
            }
            return true
        }
        func put(_ p: SIMD2<Float>) {
            let gx = min(max(Int(p.x / cell), 0), gw - 1), gy = min(max(Int(p.y / cell), 0), gh - 1)
            grid[gy * gw + gx].append(p)
        }
        for p in existing { put(p) }
        if cfg.tileColumns > 0 && cfg.tileRows > 0 && cfg.tileMinimum > 0 {
            if cfg.tileBelow <= 0 || Float(existing.count) < cfg.tileBelow * Float(cfg.maxPoints) {
                return toppedUp(candidates, width: w, height: h, existing: existing, limit: limit, cfg: cfg,
                                free: free, put: put)
            }
        } else if cfg.tileColumns > 0 && cfg.tileRows > 0 {
            return tiled(candidates, width: w, height: h, existing: existing, limit: limit, cfg: cfg,
                         free: free, put: put)
        }
        // The threshold is relative to the strongest corner in the part of the image that is
        // still free. Relative to the whole image, one lamp in a dark room would rule out
        // every other corner.
        var out: [SIMD2<Float>] = []
        var threshold: Float = -1
        var passed = 0
        for (v, i) in candidates {
            let p = SIMD2<Float>(Float(i % w), Float(i / w))
            if !free(p) { continue }
            if threshold < 0 { threshold = v * cfg.quality }
            if v < threshold { break }
            passed += 1
            if out.count < limit {
                put(p)
                out.append(p)
            }
        }
        return (out, passed)
    }

    /// `corners` with a quota per tile (`tileColumns` x `tileRows`): each tile takes at most its share
    /// of `maxPoints` less the points it has; the threshold is relative to the tile's strongest free
    /// corner, at least `tileFloor` of the picture's. The corners come in turns over the tiles, the
    /// strongest of each tile first, so the first ones taken are spread over the picture.
    private static func tiled(_ candidates: [(Float, Int)], width w: Int, height h: Int, existing: [SIMD2<Float>],
                              limit: Int, cfg: LiveTrackerConfig, free: (SIMD2<Float>) -> Bool,
                              put: (SIMD2<Float>) -> Void) -> ([SIMD2<Float>], Int) {
        let tc = cfg.tileColumns, tr = cfg.tileRows
        func tile(_ p: SIMD2<Float>) -> Int {
            min(Int(p.x) * tc / w, tc - 1) + min(Int(p.y) * tr / h, tr - 1) * tc
        }
        let quota = (cfg.maxPoints + tc * tr - 1) / (tc * tr)
        var room = [Int](repeating: quota, count: tc * tr)
        for p in existing { room[tile(p)] -= 1 }
        var global: Float = -1
        var threshold = [Float](repeating: -1, count: tc * tr)
        var picked = [[SIMD2<Float>]](repeating: [], count: tc * tr)
        var passed = 0
        for (v, i) in candidates {
            let p = SIMD2<Float>(Float(i % w), Float(i / w))
            let k = tile(p)
            if room[k] <= 0 || !free(p) { continue }
            if global < 0 { global = v * cfg.quality }
            if threshold[k] < 0 { threshold[k] = max(v * cfg.quality, global * cfg.tileFloor) }
            if v < threshold[k] { room[k] = 0; continue }   // the tile's other candidates are weaker still
            passed += 1
            put(p)
            picked[k].append(p)
            room[k] -= 1
        }
        var out: [SIMD2<Float>] = []
        var rank = 0
        while out.count < limit {
            var any = false
            for k in 0..<(tc * tr) where rank < picked[k].count {
                any = true
                out.append(picked[k][rank])
                if out.count == limit { break }
            }
            if !any { break }
            rank += 1
        }
        return (out, passed)
    }

    /// `corners` with the soft quota (`tileMinimum`): first the tiles with fewer than `tileMinimum`
    /// points are topped up, strongest free corners first, down to `tileFloor` of the picture's
    /// threshold; then the other corners as without tiles (threshold relative to the strongest free).
    private static func toppedUp(_ candidates: [(Float, Int)], width w: Int, height h: Int, existing: [SIMD2<Float>],
                                 limit: Int, cfg: LiveTrackerConfig, free: (SIMD2<Float>) -> Bool,
                                 put: (SIMD2<Float>) -> Void) -> ([SIMD2<Float>], Int) {
        let tc = cfg.tileColumns, tr = cfg.tileRows
        func tile(_ p: SIMD2<Float>) -> Int {
            min(Int(p.x) * tc / w, tc - 1) + min(Int(p.y) * tr / h, tr - 1) * tc
        }
        var missing = [Int](repeating: cfg.tileMinimum, count: tc * tr)
        for p in existing { missing[tile(p)] -= 1 }
        var out: [SIMD2<Float>] = []
        var taken = Set<Int>()
        var passed = 0
        var global: Float = -1
        if missing.contains(where: { $0 > 0 }) {
            for (v, i) in candidates where out.count < limit {
                let p = SIMD2<Float>(Float(i % w), Float(i / w))
                if !free(p) { continue }
                if global < 0 { global = v * cfg.quality }
                if v < global * cfg.tileFloor { break }
                let k = tile(p)
                if missing[k] <= 0 { continue }
                put(p); out.append(p); taken.insert(i); missing[k] -= 1; passed += 1
            }
        }
        var threshold: Float = -1
        for (v, i) in candidates where !taken.contains(i) {
            let p = SIMD2<Float>(Float(i % w), Float(i / w))
            if !free(p) { continue }
            if threshold < 0 { threshold = v * cfg.quality }
            if v < threshold { break }
            passed += 1
            if out.count < limit { put(p); out.append(p) }
        }
        return (out, passed)
    }

    /// The corner strength of every pixel at least `border` (2 or more) from the edges, 0 nearer,
    /// and the largest.
    private static func cornerScores(of image: GrayImage, cfg: LiveTrackerConfig) -> ([Float], Float) {
        let b = max(cfg.border, 2)
        let w = image.width, h = image.height
        var ixx = [Float](repeating: 0, count: w * h)
        var ixy = [Float](repeating: 0, count: w * h)
        var iyy = [Float](repeating: 0, count: w * h)
        var score = [Float](repeating: 0, count: w * h)
        // Through pointers (4 Dec 2026; before, arrays checked at every index): the same sums in
        // the same order, so the same values; the largest is found in a pass of its own.
        image.data.withUnsafeBufferPointer { sb in
            ixx.withUnsafeMutableBufferPointer { xxb in ixy.withUnsafeMutableBufferPointer { xyb in iyy.withUnsafeMutableBufferPointer { yyb in
                let s = sb.baseAddress!, xx = xxb.baseAddress!, xy = xyb.baseAddress!, yy = yyb.baseAddress!
                for y in 1..<max(h - 1, 1) {
                    for x in 1..<max(w - 1, 1) {
                        let i = y * w + x
                        // Sobel
                        let dx = (s[i - w + 1] + 2 * s[i + 1] + s[i + w + 1]) - (s[i - w - 1] + 2 * s[i - 1] + s[i + w - 1])
                        let dy = (s[i + w - 1] + 2 * s[i + w] + s[i + w + 1]) - (s[i - w - 1] + 2 * s[i - w] + s[i - w + 1])
                        xx[i] = dx * dx
                        xy[i] = dx * dy
                        yy[i] = dy * dy
                    }
                }
                score.withUnsafeMutableBufferPointer { ob in
                    let o = ob.baseAddress!
                    for y in b..<max(h - b, b) {
                        for x in b..<max(w - b, b) {
                            var a: Float = 0, c: Float = 0, d: Float = 0
                            for j in -1...1 {
                                let r = (y + j) * w + x
                                a += xx[r - 1] + xx[r] + xx[r + 1]
                                c += xy[r - 1] + xy[r] + xy[r + 1]
                                d += yy[r - 1] + yy[r] + yy[r + 1]
                            }
                            o[y * w + x] = 0.5 * ((a + d) - ((a - d) * (a - d) + 4 * c * c).squareRoot())
                        }
                    }
                }
            } } }
        }
        var best: Float = 0
        for v in score where v > best { best = v }
        return (score, best)
    }

}
