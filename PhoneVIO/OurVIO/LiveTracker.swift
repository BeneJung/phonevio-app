//
//  LiveTracker.swift
//  Our VIO (live guidance)
//
//  Point tracker that runs while recording, so the app knows how well the odometry will
//  be able to follow the motion. It is the tracker of the offline pipeline
//  (phonevio/vio/frontend.py) at half the working resolution:
//
//  - the search for every point starts where the gyro says the point went, so only the few
//    pixels caused by translation are left for the image search (Lucas-Kanade);
//  - every image is divided by its local mean, because Lucas-Kanade assumes that a point
//    keeps its brightness and exposure changes and lamp flicker break that;
//  - a new corner is kept only if it can be followed into the previous image and back.
//
//  No dependencies besides Foundation and simd, so the same file is compiled into the
//  command line check in scripts/guidance_check and run on recorded data. Two faster ways of
//  the same work, each a switch of the own method (off: the processor, as measured until
//  4 Dec 2026): Accelerate (`vImage`) and the GPU (`metal`, kernels in the app's
//  Shaders/Shaders.metal, part "Point tracker on the GPU"); their frameworks come with the system on the phone
//  and the Mac.
//

import Foundation
import simd
import Accelerate
import Metal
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
    // Geometric gate (VIO survey, 4 Dec 2026; VINS, OpenVINS, Kimera, HybVIO): after the median
    // gate, a translation direction is drawn from two points with the gyro's rotation known
    // (2-point RANSAC) and a point whose ray misses the epipolar plane by more than this many px
    // at 240 rows is dropped. 0: off, as until 4 Dec 2026. Nothing is dropped if the best
    // direction explains fewer than half of the points.
    public var geometricGate: Float = 0
    public var geometricDraws: Int = 40
    // Points found again (survey candidate 11, 4 Dec 2026; OKVIS2 `matchToMap`): before new
    // corners are looked for, each hint in `LiveTracker.refindHints` (a lost point of the map and
    // where the map puts it now) is searched for within `refindRadius` px (at working
    // resolution) by normalised correlation with the patch kept from the point's last
    // sighting; the best place, if it correlates by at least `refindMinNCC` and stands out from
    // the second best by `refindMargin`, continues the point under its old id, so that the
    // odometry ties the frame to the point's old place. 0: off, as until 4 Dec 2026.
    public var refindRadius: Float = 0
    public var refindMinNCC: Float = 0.85
    public var refindMargin: Float = 0.05
    public var refindHalf: Int = 4             // patch half size (9 x 9)
    public var refindKeep: Int = 4000          // patches of lost points kept, the most recently seen
    // A lost point found where a young track (followed for less than this, s) now sits, within
    // 2 px: the young track is the same corner found anew, and takes the old id. 0: such a
    // point is not found again.
    public var refindRelabelAge: Double = 1.0
    public var establishedAfter: Double = 0.3  // s a point must have been tracked to count
    public var parallax: Double = 1.0          // deg between two rays of a point before it can be placed in 3D
    public var cameraDelay: Double = 0         // s, frame timestamp to gyro clock (15 ms until 2 Dec 2026: the recordings' lost first frame)
    public var gyroBuffer: Int = 600           // samples kept
    public var verify: Bool = true             // new corners must be followable into the previous image
    public var levels: Int = 1                 // image pyramid levels
    public var minTexture: Float = 0.002       // smaller eigenvalue of the window gradients, per pixel
    // Points stuck to the image. In a dark picture the sensor's own pattern is as strong as
    // the scene, and points are found on it: they stay where they are in the image while
    // the camera turns, and tell the odometry that it does not move (74f9907916, 36-48 s:
    // up to 65 % of the points, the path at 20-40 % of its length). A point is given up if
    // the gyro has moved the image by `stuckAfter` px (at 240 rows) since it was last
    // checked and the point has moved less than `stuckShare` of that. Only in pictures
    // darker than `stuckBelow` (mean, 0-255): in a bright one a point that stays in place
    // while the camera turns is one the camera circles, as in an object scan. 0: off.
    public var stuckBelow: Float = 0
    public var stuckAfter: Float = 2.0
    public var stuckShare: Float = 0.25
    public var stuckCountOnly = false          // for checks: count the stuck points, keep them
    public var countAbove: Float = 0           // for checks: the pass counts only frames at least this bright
    // The same steps done faster, each another result in the last digits (settings, own method;
    // off unless switched on). `vImage`: the picture divided by its local mean, the smaller
    // copies and the corner strengths with Accelerate (vImage, vDSP) on the processor; its box
    // sums are added in single precision, not double. `metal`: the pyramid and Lucas-Kanade on
    // the GPU (`TrackerGPU`), the corners stay on the processor; falls back to the processor if
    // there is no GPU or it fails (`LiveTracker.path` says so).
    public var vImage = false
    public var metal = false
    // `metal`: new corners checked on the processor in the GPU's pyramid, read back from it,
    // instead of a second trip to the GPU (another result in the last digits; off unless switched on).
    public var verifyOnProcessor = false
    public var checkGPU = false                // for checks: the processor follows the same points too (`LiveTracker.agreement`)
    // How the camera sits in the device: its axes in the device's axes, as columns (`RecordingPassConfig.mounting`).
    // The gyro is turned into the camera's axes with it (`addGyro`); the iPhone's by default.
    public var mounting = M3(V3(0, -1, 0), V3(-1, 0, 0), V3(0, 0, -1))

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
    public var stuck: Int = 0            // points given up in this frame because they stayed in place while the camera turned
    public var gateRejected: Int = 0     // points that moved unlike the others after the gyro prediction (outlier gate)
    public var geometricRejected: Int = 0 // points off the epipolar plane of the best translation (geometric gate)
    public var refound: Int = 0          // lost points found again from the map's hints (`refindRadius`)
    public var relabelled: Int = 0       // of those, young tracks on the same corner that took the old id
    // For checks: where points are lost, by stage (0 border, 1 KLT, 2 forward-backward, 3 outlier gate),
    // for all points and for points the stuck test has marked, younger and older than 0.5 s; points
    // newly marked stuck (young, old); new corners that failed the verification.
    public var lossAll = [Int](repeating: 0, count: 4)
    public var lossStuckYoung = [Int](repeating: 0, count: 4)
    public var lossStuckOld = [Int](repeating: 0, count: 4)
    public var stuckNewYoung = 0
    public var stuckNewOld = 0
    public var verifyRejected = 0

    public init() {}
}

/// Time spent in the tracker by step [s], summed over the frames, for the timing beside a result.
public struct LiveTrackerTimes {
    public var frames = 0
    public var pyramid = 0.0       // the picture divided by its local mean, and its smaller copies (on the GPU: in `follow`)
    public var follow = 0.0        // the points followed into the new picture and back
    public var corners = 0.0       // new corners found
    public var verify = 0.0        // new corners followed into the previous picture and back
    public var gpu = 0.0           // of `follow` and `verify`: the time the GPU itself worked
    public var gpuWaits = 0        // of `follow` and `verify`: times the GPU's work waited for the app to be in the foreground again
    public var gpuWaited = 0.0     // ... and the s it waited (`ForegroundGate`)

    public init() {}
}

/// For checks (`checkGPU`): the GPU against the processor on the same points and pictures.
public struct TrackerAgreement {
    public var distances: [Float] = []     // px between the two results of a point both found, way there
    public var backDistances: [Float] = [] // ... and way back
    public var both = 0, neither = 0       // points both kept (there, inside, back, near the start) or both lost
    public var onlyCPU = 0, onlyGPU = 0    // points only one of them kept
    public var pyramidMax: Float = 0       // largest difference between the two pyramids, level 0
    public var pyramidDiffering = 0        // pixels of level 0 that differ at all

    public init() {}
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

    public func halved() -> GrayImage {
        var out = GrayImage(width: width / 2, height: height / 2)
        data.withUnsafeBufferPointer { s in
            out.data.withUnsafeMutableBufferPointer { o in
                for y in 0..<out.height {
                    for x in 0..<out.width {
                        let a = (2 * y) * width + 2 * x
                        o[y * out.width + x] = 0.25 * (s[a] + s[a + 1] + s[a + width] + s[a + width + 1])
                    }
                }
            }
        }
        return out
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

    public var mean: Float {
        var sum: Float = 0
        for v in data { sum += v }
        return sum / Float(max(data.count, 1))
    }
}

// MARK: - With Accelerate (`vImage`)

extension GrayImage {
    /// `gainNormalised` with vImage and vDSP: the box sums by a separable convolution in single
    /// precision (on the processor they are exact), the rest the same operations in the same
    /// order. So the pixels differ in the last digits.
    public func gainNormalisedVImage(radius: Int) -> GrayImage {
        let w = width, h = height, k = 2 * radius + 1
        var sums = [Float](repeating: 0, count: w * h)
        let ones = [Float](repeating: 1, count: k)
        data.withUnsafeBufferPointer { s in
            sums.withUnsafeMutableBufferPointer { d in
                var src = vImage_Buffer(data: UnsafeMutableRawPointer(mutating: s.baseAddress!), height: vImagePixelCount(h),
                                        width: vImagePixelCount(w), rowBytes: w * MemoryLayout<Float>.stride)
                var dst = vImage_Buffer(data: d.baseAddress!, height: vImagePixelCount(h), width: vImagePixelCount(w),
                                        rowBytes: w * MemoryLayout<Float>.stride)
                // Zeros beyond the edges: the sums of the window cut at the edges.
                _ = vImageSepConvolve_PlanarF(&src, &dst, nil, 0, 0, ones, UInt32(k), ones, UInt32(k), 0, 0,
                                              vImage_Flags(kvImageBackgroundColorFill | kvImageDoNotTile))
            }
        }
        // Pixels in the window cut at the edges: columns times rows.
        let columns = (0..<w).map { Float(min(w, $0 + radius + 1) - max(0, $0 - radius)) }
        var out = GrayImage(width: w, height: h)
        var count = [Float](repeating: 0, count: w)
        var eight: Float = 8, scale: Float = 96, top: Float = 255, bottom = -Float.greatestFiniteMagnitude
        data.withUnsafeBufferPointer { s in
            sums.withUnsafeMutableBufferPointer { m in
                out.data.withUnsafeMutableBufferPointer { o in
                    for y in 0..<h {
                        var rows = Float(min(h, y + radius + 1) - max(0, y - radius))
                        let row = y * w, n = vDSP_Length(w)
                        vDSP_vsmul(columns, 1, &rows, &count, 1, n)
                        vDSP_vdiv(count, 1, m.baseAddress! + row, 1, m.baseAddress! + row, 1, n)      // mean
                        vDSP_vsadd(m.baseAddress! + row, 1, &eight, m.baseAddress! + row, 1, n)       // mean + 8
                        vDSP_vsadd(s.baseAddress! + row, 1, &eight, o.baseAddress! + row, 1, n)       // s + 8
                        vDSP_vsmul(o.baseAddress! + row, 1, &scale, o.baseAddress! + row, 1, n)       // 96 (s + 8)
                        vDSP_vdiv(m.baseAddress! + row, 1, o.baseAddress! + row, 1, o.baseAddress! + row, 1, n)
                        vDSP_vclip(o.baseAddress! + row, 1, &bottom, &top, o.baseAddress! + row, 1, n)
                    }
                }
            }
        }
        return out
    }

    /// `halved` with vDSP: the same sums in the same order, so the same pixels.
    public func halvedVImage() -> GrayImage {
        var out = GrayImage(width: width / 2, height: height / 2)
        var quarter: Float = 0.25
        let n = vDSP_Length(out.width)
        data.withUnsafeBufferPointer { s in
            out.data.withUnsafeMutableBufferPointer { o in
                for y in 0..<out.height {
                    let a = s.baseAddress! + (2 * y) * width, d = o.baseAddress! + y * out.width
                    vDSP_vadd(a, 2, a + 1, 2, d, 1, n)
                    vDSP_vadd(d, 1, a + width, 2, d, 1, n)
                    vDSP_vadd(d, 1, a + width + 1, 2, d, 1, n)
                    vDSP_vsmul(d, 1, &quarter, d, 1, n)
                }
            }
        }
        return out
    }
}

public final class LiveTracker {
    private struct Point {
        public let id: Int                 // the same for as long as the point is followed
        public var x: Float
        public var y: Float
        public var born: Double
        public var residual: SIMD2<Float>  // image motion the gyro did not explain, px per second
        public var firstRay: SIMD3<Float>  // direction at the first sighting, in the frame `attitude` refers to
        public var mappable: Bool
        public var checkedAt = SIMD2<Float>(0, 0)   // where the point was when it was last checked for being stuck
        public var turned = SIMD2<Float>(0, 0)      // image motion by the gyro since then
        public var checking = false
        public var stuckMarked = false              // for checks: the stuck test fired on it once
        // APP-SIDE CHANGE (17 Dec 2026), not in the method's own source: carry it over at the next
        // import_our_vio.sh, or this is lost. Result of the last stuck test: true moved with the
        // scene as the camera turned, false stayed put in the image, nil not tested yet. For drawing only.
        public var check: Bool? = nil
    }

    private struct Level {
        public let image: GrayImage  // gain normalised
        public let scale: Float      // working resolution / this level
    }

    public private(set) var config: LiveTrackerConfig
    private var points: [Point] = []
    private var nextID = 0
    /// Lost points of the map and where they should be now, in pixels at working resolution
    /// (`refindRadius`): set before `process`, used and emptied by it.
    public var refindHints: [(id: Int, x: Float, y: Float)] = []
    // The patch around each point at its last sighting (zero mean, unit norm), with its birth
    // and the time it was last seen (`refindRadius`).
    private var patches: [Int: (patch: [Float], born: Double, seen: Double)] = [:]
    private var previous: [Level] = []
    private var previousTime: Double = 0
    private var hasPrevious = false
    // Camera orientation from the gyro alone, relative to the first frame. It drifts, but
    // only differences over the second or so a point lives are used.
    private var attitude = matrix_identity_float3x3

    // Gyro samples in the camera frame, oldest first. Filled from the motion queue.
    private var gyro: [(t: Double, w: SIMD3<Double>)] = []
    private let gyroLock = NSLock()

    // `metal`: the GPU and its pyramids, nil on the processor (also after it fell back); the
    // picture before, for the processor's pyramid if it has to take over.
    private var gpu: TrackerGPU?
    private var previousImage: GrayImage?
    /// Which way the points were followed, in words, for the timing beside a result.
    public private(set) var path = "processor"
    public private(set) var times = LiveTrackerTimes()
    public private(set) var agreement = TrackerAgreement()   // for checks (`checkGPU`)
    /// Time markers of the steps (Instruments); none unless set.
    public var markers = OSSignposter.disabled
    /// On the processor, the points followed several at a time on the cores, and the corner strengths
    /// found meanwhile (the pass after a recording; 4 Dec 2026). Each point is followed on its own, so
    /// the results are the same to the bit; off while recording, to leave the cores to the recording.
    public var parallel = false

    public init(config: LiveTrackerConfig = LiveTrackerConfig()) {
        self.config = config
        if config.metal {
            var why = ""
            gpu = TrackerGPU(window: config.window, levels: config.levels, reason: &why)
            path = gpu != nil ? "GPU (Metal)" : "processor, the GPU was asked for: " + why
        }
        if config.vImage { path += gpu != nil ? ", corners with vImage" : ", with vImage" }
        if gpu != nil && config.verifyOnProcessor { path += ", new corners checked on the processor" }
    }

    private static var clock: Double { Double(DispatchTime.now().uptimeNanoseconds) * 1e-9 }
    public static var clockNow: Double { clock }

    /// Runs `body` as the step `name` and adds the time it took to `total`.
    private func step<T>(_ name: StaticString, _ total: inout Double, _ body: () -> T) -> T {
        let state = markers.beginInterval(name, id: markers.makeSignpostID())
        let started = LiveTracker.clock
        defer { total += LiveTracker.clock - started; markers.endInterval(name, state) }
        return body()
    }

    /// The picture divided by its local mean, and its smaller copies, on the processor.
    private func pyramid(_ image: GrayImage) -> [Level] {
        let cfg = config
        let norm = cfg.vImage ? image.gainNormalisedVImage(radius: cfg.gainRadius) : image.gainNormalised(radius: cfg.gainRadius)
        var levels = [Level(image: norm, scale: 1)]
        while levels.count < cfg.levels {
            let above = levels.last!.image
            levels.append(Level(image: cfg.vImage ? above.halvedVImage() : above.halved(), scale: levels.last!.scale * 2))
        }
        return levels
    }

    /// The GPU failed: the processor takes over from here, with the pyramids it would have had.
    private func fallBack(_ why: String, _ image: GrayImage, _ levels: inout [Level]) {
        gpu = nil
        path = "processor, the GPU failed (\(why)) at frame \(times.frames)" + (config.vImage ? ", with vImage" : "")
        if levels.isEmpty { levels = pyramid(image) }
        if previous.isEmpty, let before = previousImage { previous = pyramid(before) }
    }

    /// For checks: the GPU's way there and back against the processor's for the same points.
    private func compare(_ gpuFound: [TrackerGPU.Followed], _ jobs: [SIMD4<Float>], from a: [Level], to b: [Level],
                         inside: (Float, Float) -> Bool) {
        let cfg = config
        for (g, job) in zip(gpuFound, jobs) {
            let point = SIMD2<Float>(job.x, job.y), start = SIMD2<Float>(job.z, job.w)
            let q = LiveTracker.follow(from: a, to: b, point: point, start: start, cfg: cfg)
            var back: SIMD2<Float>?
            if let q = q, inside(q.x, q.y) { back = LiveTracker.follow(from: b, to: a, point: q, start: point, cfg: cfg) }
            if let x = q, let y = g.forward { agreement.distances.append(simd_distance(x, y)) }
            if let x = back, let y = g.back { agreement.backDistances.append(simd_distance(x, y)) }
            let cpuKept = back.map { simd_distance($0, point) < cfg.forwardBackward } ?? false
            let gpuKept = g.back.map { simd_distance($0, point) < cfg.forwardBackward } ?? false
            switch (cpuKept, gpuKept) {
            case (true, true): agreement.both += 1
            case (false, false): agreement.neither += 1
            case (true, false): agreement.onlyCPU += 1
            case (false, true): agreement.onlyGPU += 1
            }
        }
    }

    /// The points of the last processed frame, at working resolution: what an odometry
    /// takes as input (the same point keeps its id from frame to frame).
    public var tracks: [(id: Int, x: Float, y: Float)] { points.map { ($0.id, $0.x, $0.y) } }

    /// APP-SIDE CHANGE (17 Dec 2026, see `Point.check`): for each of `tracks`, whether the point
    /// was last seen to move with the scene as the camera turned (true), to stay put (false), or
    /// not tested yet (nil). Tested in every picture, also with `stuckBelow` off; for drawing only.
    public var trackChecks: [Bool?] { points.map { $0.check } }

    public func reset() {
        points.removeAll()
        patches.removeAll()
        refindHints.removeAll()
        previous.removeAll()
        hasPrevious = false
        attitude = matrix_identity_float3x3
        gpu?.forget()
        previousImage = nil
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

    /// One frame. `image` is at working resolution; fx, fy, cx, cy refer to it.
    public func process(image: GrayImage, timestamp: Double, fx: Float, fy: Float, cx: Float, cy: Float) -> LiveTrackerStats {
        let cfg = config
        var stats = LiveTrackerStats()
        stats.timestamp = timestamp
        stats.brightness = image.mean
        // On the GPU (`metal`) the pyramid is made there (`onGPU`); the processor makes its own
        // only for checks, or once the GPU has failed.
        var levels = gpu == nil || cfg.checkGPU ? step("tracker pyramid", &times.pyramid) { pyramid(image) } : []
        let w = Float(image.width), h = Float(image.height), b = Float(cfg.border)
        func inside(_ x: Float, _ y: Float) -> Bool { x >= b && x < w - b && y >= b && y < h - b }
        // `metal`: the GPU makes the pyramid of this picture and follows `jobs` (point, start) from
        // the picture before into this one and back (`back`: from this one into the one before
        // and back). nil without the GPU, or if it failed: the processor has taken over then.
        var built = false, gpuSeconds = 0.0, followSeconds = 0.0, verifySeconds = 0.0
        // While the GPU works, the processor finds the corner strengths of this picture, which do
        // not depend on where the points went (the same numbers as later, `corners`).
        var scores: ([Float], Float)?, scoreSeconds = 0.0
        func onGPU(_ jobs: [SIMD4<Float>], back: Bool = false) -> [TrackerGPU.Followed]? {
            guard let g = gpu else { return nil }
            let waitedBefore = g.waited
            defer {
                // Waiting for the foreground is not work of the step (`ForegroundGate`).
                if back { verifySeconds -= g.waited - waitedBefore } else { followSeconds -= g.waited - waitedBefore }
                times.gpuWaits = g.waits; times.gpuWaited = g.waited
            }
            let params = TrackerGPU.Params(window: Int32(cfg.window), iterations: Int32(cfg.iterations), levels: Int32(cfg.levels),
                                           minTexture: cfg.minTexture, insideWidth: w, insideHeight: h, border: b, count: Int32(jobs.count))
            let result = back ? step("tracker check new (GPU)", &verifySeconds) { g.verify(jobs, params) }
                              : step("tracker follow (GPU)", &followSeconds) {
                                  g.frame(image, radius: cfg.gainRadius, jobs: jobs, params) {
                                      scores = step("tracker corners", &scoreSeconds) { LiveTracker.cornerScores(of: image, cfg: cfg) }
                                  }
                              }
            // the corner strengths count as corners, not as waiting for the GPU
            followSeconds -= scoreSeconds
            times.corners += scoreSeconds
            scoreSeconds = 0
            switch result {
            case .success(let done):
                gpuSeconds += done.gpuSeconds
                if !back {
                    built = true
                    // `verifyOnProcessor`: the GPU's pyramid of this picture, for checking new corners here.
                    if cfg.verifyOnProcessor && levels.isEmpty, let read = g.pyramidLevels() {
                        levels = read.map { Level(image: $0.image, scale: $0.scale) }
                    }
                    if cfg.checkGPU, let level = g.level0(), level.count == levels.first?.image.data.count {
                        for (x, y) in zip(level, levels[0].image.data) where x != y {
                            agreement.pyramidDiffering += 1
                            agreement.pyramidMax = max(agreement.pyramidMax, abs(x - y))
                        }
                    }
                }
                return done.found
            case .failure(let why):
                fallBack(why.text, image, &levels)
                return nil
            }
        }

        var rotation = matrix_identity_double3x3
        let dt = timestamp - previousTime
        if hasPrevious && dt > 0 && dt < 0.5 {
            let (R, rate) = gyroRotation(from: previousTime + cfg.cameraDelay, to: timestamp + cfg.cameraDelay)
            rotation = R
            stats.turnRate = rate
            let Rf = simd_float3x3(SIMD3<Float>(R.columns.0), SIMD3<Float>(R.columns.1), SIMD3<Float>(R.columns.2))
            attitude = attitude * Rf.transpose
            let cosParallax = Float(cos(cfg.parallax * .pi / 180))
            var kept: [Point] = []
            var motion: [SIMD2<Float>] = []   // result minus gyro prediction
            var flows: [Float] = []
            var results: [(Point, SIMD2<Float>, SIMD2<Float>)] = []
            results.reserveCapacity(points.count)
            func lost(_ stage: Int, _ p: Point) {
                stats.lossAll[stage] += 1
                if p.stuckMarked {
                    if timestamp - p.born < 0.5 { stats.lossStuckYoung[stage] += 1 } else { stats.lossStuckOld[stage] += 1 }
                }
            }
            // `metal`: every point both ways on the GPU at once, with the same start as below; the
            // loop then takes the GPU's results instead of following each point itself.
            var followed: [Int: TrackerGPU.Followed]?
            if gpu != nil {
                var jobs: [SIMD4<Float>] = [], owners: [Int] = []
                for p in points {
                    let ray = Rf * SIMD3<Float>((p.x - cx) / fx, (p.y - cy) / fy, 1)
                    guard ray.z > 1e-3 else { continue }
                    let pred = SIMD2<Float>(fx * ray.x / ray.z + cx, fy * ray.y / ray.z + cy)
                    guard inside(pred.x, pred.y) else { continue }
                    let start = pred + p.residual * Float(dt)
                    jobs.append(SIMD4<Float>(p.x, p.y, start.x, start.y))
                    owners.append(p.id)
                }
                if let found = onGPU(jobs) {
                    followed = Dictionary(uniqueKeysWithValues: zip(owners, found))
                    if cfg.checkGPU { compare(found, jobs, from: previous, to: levels, inside: inside) }
                }
            }
            let cpuStarted = LiveTracker.clock
            let cpuMark = markers.beginInterval("tracker follow", id: markers.makeSignpostID())
            // `parallel`: every point both ways at once on the cores, with the same start as below, and
            // the corner strengths of this picture meanwhile; the loop takes the results as the GPU's.
            if parallel && gpu == nil && points.count > 1 {
                var jobs: [SIMD4<Float>] = [], owners: [Int] = []
                for p in points {
                    let ray = Rf * SIMD3<Float>((p.x - cx) / fx, (p.y - cy) / fy, 1)
                    guard ray.z > 1e-3 else { continue }
                    let pred = SIMD2<Float>(fx * ray.x / ray.z + cx, fy * ray.y / ray.z + cy)
                    guard inside(pred.x, pred.y) else { continue }
                    let start = pred + p.residual * Float(dt)
                    jobs.append(SIMD4<Float>(p.x, p.y, start.x, start.y))
                    owners.append(p.id)
                }
                var scoreSeconds = 0.0
                let found = LiveTracker.followBoth(jobs, from: previous, to: levels, cfg: cfg, inside: inside) {
                    let started = LiveTracker.clock
                    scores = LiveTracker.cornerScores(of: image, cfg: cfg)
                    scoreSeconds = LiveTracker.clock - started
                }
                times.corners += scoreSeconds
                followed = Dictionary(uniqueKeysWithValues: zip(owners, found))
            }
            for p in points {
                let ray = Rf * SIMD3<Float>((p.x - cx) / fx, (p.y - cy) / fy, 1)
                guard ray.z > 1e-3 else { lost(0, p); continue }
                let pred = SIMD2<Float>(fx * ray.x / ray.z + cx, fy * ray.y / ray.z + cy)
                guard inside(pred.x, pred.y) else { lost(0, p); continue }
                let start = pred + p.residual * Float(dt)
                let from = SIMD2<Float>(p.x, p.y)
                guard let q = followed != nil ? followed?[p.id]?.forward
                                              : LiveTracker.follow(from: previous, to: levels, point: from, start: start, cfg: cfg) else { lost(1, p); continue }
                guard inside(q.x, q.y) else { lost(0, p); continue }
                guard let back = followed != nil ? followed?[p.id]?.back
                                                 : LiveTracker.follow(from: levels, to: previous, point: q, start: from, cfg: cfg),
                      simd_distance(back, from) < cfg.forwardBackward else { lost(2, p); continue }
                results.append((p, q, pred))
                motion.append(q - pred)
            }
            markers.endInterval("tracker follow", cpuMark)
            times.follow += LiveTracker.clock - cpuStarted + followSeconds
            followSeconds = 0
            // Points that move unlike all others after the gyro prediction are wrong matches
            // or moving objects.
            let common = LiveTracker.median(motion)
            stats.gateRejected = results.filter { simd_distance($0.1 - $0.2, common) >= cfg.outlier }.count
            for (p, q, pred) in results where simd_distance(q - pred, common) >= cfg.outlier { lost(3, p) }
            var offPlane = Set<Int>()
            if cfg.geometricGate > 0 {
                offPlane = LiveTracker.geometricOutliers(results, common: common, outlier: cfg.outlier,
                                                         threshold: cfg.geometricGate * Float(image.height) / 240 / (fx * fy).squareRoot(),
                                                         draws: cfg.geometricDraws, seed: UInt64(bitPattern: Int64((timestamp * 1e6).rounded())),
                                                         fx: fx, fy: fy, cx: cx, cy: cy)
                stats.geometricRejected = offPlane.count
                for i in offPlane { lost(3, results[i].0) }
            }
            for (i, (p, q, pred)) in results.enumerated() where simd_distance(q - pred, common) < cfg.outlier && !offPlane.contains(i) {
                var n = p
                flows.append(simd_distance(q, SIMD2<Float>(p.x, p.y)))
                n.x = q.x
                n.y = q.y
                n.residual = (q - pred) / Float(dt)
                // APP-SIDE CHANGE (17 Dec 2026, see `Point.check`): the test runs always, for
                // `trackChecks`; points are given up only with `stuckBelow` on, as before. Its
                // state is read nowhere else, so the tracks are the same.
                if !n.checking { n.checking = true; n.checkedAt = SIMD2<Float>(p.x, p.y); n.turned = SIMD2<Float>(0, 0) }
                n.turned += pred - SIMD2<Float>(p.x, p.y)
                let should = simd_length(n.turned)
                if should >= cfg.stuckAfter * Float(image.height) / 240 {
                    let stayed = simd_distance(q, n.checkedAt) < cfg.stuckShare * should
                    if cfg.stuckBelow > 0 && stats.brightness < cfg.stuckBelow && stayed {
                        stats.stuck += 1
                        if !n.stuckMarked {
                            n.stuckMarked = true
                            if timestamp - n.born < 0.5 { stats.stuckNewYoung += 1 } else { stats.stuckNewOld += 1 }
                        }
                        if !cfg.stuckCountOnly { continue }
                    }
                    n.check = !stayed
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
        // Nothing followed: the GPU still needs this picture's pyramid, for the next one.
        if gpu != nil && !built {
            _ = onGPU([])
            times.pyramid += followSeconds
            followSeconds = 0
        }
        stats.tracked = points.count
        stats.established = points.filter { timestamp - $0.born >= cfg.establishedAfter }.count
        stats.mappable = points.filter { $0.mappable }.count

        // Lost points of the map, found again where the map puts them (`refindRadius`).
        if cfg.refindRadius > 0, !refindHints.isEmpty, let current = levels.first?.image {
            (stats.refound, stats.relabelled) = refind(in: current, timestamp: timestamp, fx: fx, fy: fy, cx: cx, cy: cy)
        }
        refindHints.removeAll()

        // New points where there is room.
        let want = cfg.maxPoints - points.count
        if want > 0 {
            let limit = Int((Float(want) * cfg.detectOver).rounded(.up))
            let existing = points.map { SIMD2<Float>($0.x, $0.y) }
            let (corners, found) = step("tracker corners", &times.corners) { LiveTracker.corners(in: image, existing: existing,
                                                                                                 limit: limit, cfg: cfg, scores: scores) }
            stats.corners = found
            var base = SIMD2<Float>(0, 0)
            if !points.isEmpty { base = LiveTracker.median(points.map { $0.residual }) }
            let Rb = rotation.transpose
            let Rbf = simd_float3x3(SIMD3<Float>(Rb.columns.0), SIMD3<Float>(Rb.columns.1), SIMD3<Float>(Rb.columns.2))
            // `metal`: every corner both ways on the GPU at once, with the same start as below;
            // the loop takes them in order as before.
            var checked: [Int: TrackerGPU.Followed]?
            if gpu != nil && cfg.verify && hasPrevious && dt > 0 && dt < 0.5 && !(cfg.verifyOnProcessor && !previous.isEmpty && !levels.isEmpty) {
                var jobs: [SIMD4<Float>] = [], index: [Int] = []
                for (k, c) in corners.enumerated() {
                    let ray = Rbf * SIMD3<Float>((c.x - cx) / fx, (c.y - cy) / fy, 1)
                    guard ray.z > 1e-3 else { continue }
                    let start = SIMD2<Float>(fx * ray.x / ray.z + cx, fy * ray.y / ray.z + cy) - base * Float(dt)
                    jobs.append(SIMD4<Float>(c.x, c.y, start.x, start.y))
                    index.append(k)
                }
                if let found = onGPU(jobs, back: true) {
                    checked = Dictionary(uniqueKeysWithValues: zip(index, found))
                    if cfg.checkGPU { compare(found, jobs, from: levels, to: previous, inside: inside) }
                }
            }
            let verifyStarted = LiveTracker.clock
            let verifyMark = markers.beginInterval("tracker check new", id: markers.makeSignpostID())
            // `parallel`: the corners checked several at a time, as many at once as are still wanted
            // (the loop stops when enough are in); the loop takes the results in order.
            var ahead: [Int: TrackerGPU.Followed] = [:], aheadUntil = 0
            for (k, c) in corners.enumerated() {
                if stats.added >= want { break }
                if cfg.verify && hasPrevious && dt > 0 && dt < 0.5 {
                    let ray = Rbf * SIMD3<Float>((c.x - cx) / fx, (c.y - cy) / fy, 1)
                    guard ray.z > 1e-3 else { continue }
                    let start = SIMD2<Float>(fx * ray.x / ray.z + cx, fy * ray.y / ray.z + cy) - base * Float(dt)
                    if parallel && checked == nil && k >= aheadUntil {
                        var jobs: [SIMD4<Float>] = [], index: [Int] = []
                        var j = k
                        while j < corners.count && jobs.count < want - stats.added {
                            let cj = corners[j]
                            let rj = Rbf * SIMD3<Float>((cj.x - cx) / fx, (cj.y - cy) / fy, 1)
                            if rj.z > 1e-3 {
                                let sj = SIMD2<Float>(fx * rj.x / rj.z + cx, fy * rj.y / rj.z + cy) - base * Float(dt)
                                jobs.append(SIMD4<Float>(cj.x, cj.y, sj.x, sj.y))
                                index.append(j)
                            }
                            j += 1
                        }
                        ahead = Dictionary(uniqueKeysWithValues: zip(index, LiveTracker.followBoth(jobs, from: levels, to: previous, cfg: cfg, inside: inside)))
                        aheadUntil = j
                    }
                    let pre = parallel && checked == nil ? ahead[k] : nil
                    guard let q = checked != nil ? checked?[k]?.forward
                                                 : pre != nil ? pre?.forward : LiveTracker.follow(from: levels, to: previous, point: c, start: start, cfg: cfg),
                          inside(q.x, q.y),
                          let back = checked != nil ? checked?[k]?.back
                                                    : pre != nil ? pre?.back : LiveTracker.follow(from: previous, to: levels, point: q, start: c, cfg: cfg),
                          simd_distance(back, c) < cfg.forwardBackward else { stats.verifyRejected += 1; continue }
                }
                let ray = attitude * simd_normalize(SIMD3<Float>((c.x - cx) / fx, (c.y - cy) / fy, 1))
                nextID += 1
                points.append(Point(id: nextID, x: c.x, y: c.y, born: timestamp, residual: base, firstRay: ray, mappable: false))
                stats.added += 1
            }
            markers.endInterval("tracker check new", verifyMark)
            times.verify += LiveTracker.clock - verifyStarted + verifySeconds
        }
        if cfg.refindRadius > 0, let current = levels.first?.image { keepPatches(current, timestamp) }
        previous = levels
        previousTime = timestamp
        hasPrevious = true
        if gpu != nil { previousImage = image }
        times.frames += 1
        times.gpu += gpuSeconds
        return stats
    }

    /// The patch of half size `h` around (x, y), sampled bilinearly, zero mean and unit norm;
    /// nil near the border or on a flat patch.
    private static func patch(_ img: GrayImage, _ x: Float, _ y: Float, _ h: Int) -> [Float]? {
        let x0 = Int(x.rounded(.down)), y0 = Int(y.rounded(.down))
        guard x0 - h >= 0, y0 - h >= 0, x0 + h + 1 < img.width, y0 + h + 1 < img.height else { return nil }
        let fx = x - Float(x0), fy = y - Float(y0), w = img.width
        var out = [Float](repeating: 0, count: (2 * h + 1) * (2 * h + 1))
        var k = 0, sum: Float = 0
        img.data.withUnsafeBufferPointer { d in
            for dy in -h...h {
                let r = (y0 + dy) * w
                for dx in -h...h {
                    let i = r + x0 + dx
                    let v = (1 - fy) * ((1 - fx) * d[i] + fx * d[i + 1]) + fy * ((1 - fx) * d[i + w] + fx * d[i + w + 1])
                    out[k] = v; sum += v; k += 1
                }
            }
        }
        let mean = sum / Float(out.count)
        var norm: Float = 0
        for i in out.indices { out[i] -= mean; norm += out[i] * out[i] }
        guard norm > 1e-6 else { return nil }
        let inv = 1 / norm.squareRoot()
        for i in out.indices { out[i] *= inv }
        return out
    }

    /// Normalised correlation of a kept patch with the image at the whole pixel (x, y).
    private static func ncc(_ kept: [Float], _ img: GrayImage, _ x: Int, _ y: Int, _ h: Int) -> Float {
        let w = img.width
        var sum: Float = 0, sq: Float = 0, dot: Float = 0
        var k = 0
        img.data.withUnsafeBufferPointer { d in
            for dy in -h...h {
                let r = (y + dy) * w + x
                for dx in -h...h { let v = d[r + dx]; sum += v; sq += v * v; dot += v * kept[k]; k += 1 }
            }
        }
        let n = Float(kept.count)
        let varSum = sq - sum * sum / n
        return varSum > 1e-6 ? dot / varSum.squareRoot() : -1   // the kept patch has zero mean
    }

    /// Searches the hints (`refindRadius`); returns how many points were found again, and how
    /// many of them by a young track taking the old id.
    private func refind(in img: GrayImage, timestamp: Double, fx: Float, fy: Float, cx: Float, cy: Float) -> (Int, Int) {
        let h = config.refindHalf, r = Int(config.refindRadius.rounded(.up)), r2 = r * r
        let edge = max(config.border, h + 1)
        var taken = Set(points.map { $0.id })
        let minD2 = 0.25 * config.minDistance * config.minDistance
        let side = 2 * r + 1
        var found = 0, relabelled = 0
        var foundIDs = Set<Int>()   // points found again in this frame: not taken over twice
        for hint in refindHints where !taken.contains(hint.id) && points.count < config.maxPoints {
            guard let kept = patches[hint.id], hint.x.isFinite, hint.y.isFinite,
                  hint.x > 0, hint.y > 0, hint.x < Float(img.width), hint.y < Float(img.height) else { continue }
            let x0 = Int(hint.x.rounded()), y0 = Int(hint.y.rounded())
            guard x0 - r >= edge, y0 - r >= edge, x0 + r < img.width - edge, y0 + r < img.height - edge else { continue }
            var score = [Float](repeating: -2, count: side * side)
            var best: Float = -2, bx = 0, by = 0
            for dy in -r...r { for dx in -r...r where dx * dx + dy * dy <= r2 {
                let v = LiveTracker.ncc(kept.patch, img, x0 + dx, y0 + dy, h)
                score[(dy + r) * side + dx + r] = v
                if v > best { best = v; bx = dx; by = dy }
            } }
            guard best >= config.refindMinNCC else { continue }
            var second: Float = -2
            for dy in -r...r { for dx in -r...r where abs(dx - bx) > 1 || abs(dy - by) > 1 {
                second = max(second, score[(dy + r) * side + dx + r])
            } }
            guard best - second >= config.refindMargin else { continue }
            // Below a pixel: a parabola through the best score and its neighbours on each axis.
            func offset(_ a: Float, _ b: Float, _ c: Float) -> Float {
                let d = a - 2 * b + c
                return d < -1e-6 ? min(max(0.5 * (a - c) / d, -0.5), 0.5) : 0
            }
            func at(_ dx: Int, _ dy: Int) -> Float {
                abs(dx) <= r && abs(dy) <= r && score[(dy + r) * side + dx + r] > -2 ? score[(dy + r) * side + dx + r] : best
            }
            let x = Float(x0 + bx) + offset(at(bx - 1, by), best, at(bx + 1, by))
            let y = Float(y0 + by) + offset(at(bx, by - 1), best, at(bx, by + 1))
            let ray = attitude * simd_normalize(SIMD3<Float>((x - cx) / fx, (y - cy) / fy, 1))
            var nearest = -1, nearestD2 = Float.infinity
            for (j, q) in points.enumerated() {
                let d2 = (q.x - x) * (q.x - x) + (q.y - y) * (q.y - y)
                if d2 < nearestD2 { nearestD2 = d2; nearest = j }
            }
            if nearestD2 < minD2 {
                // The same corner, found anew by the detector since the point was lost: it takes the old id.
                let q = points[nearest]
                guard nearestD2 <= 4, config.refindRelabelAge > 0, timestamp - q.born < config.refindRelabelAge,
                      !foundIDs.contains(q.id) else { continue }
                points[nearest] = Point(id: hint.id, x: q.x, y: q.y, born: kept.born, residual: q.residual, firstRay: ray, mappable: true)
                taken.remove(q.id)
                relabelled += 1
            } else {
                points.append(Point(id: hint.id, x: x, y: y, born: kept.born, residual: SIMD2<Float>(0, 0), firstRay: ray, mappable: true))
            }
            taken.insert(hint.id); foundIDs.insert(hint.id)
            found += 1
        }
        return (found, relabelled)
    }

    /// Keeps each point's patch from this frame; forgets the patches seen longest ago when
    /// more than `refindKeep` are kept.
    private func keepPatches(_ img: GrayImage, _ timestamp: Double) {
        for p in points {
            if let patch = LiveTracker.patch(img, p.x, p.y, config.refindHalf) { patches[p.id] = (patch, p.born, timestamp) }
        }
        if patches.count > config.refindKeep + config.refindKeep / 4 {
            let cut = patches.values.map { $0.seen }.sorted(by: >)[config.refindKeep - 1]
            patches = patches.filter { $0.value.seen >= cut }
        }
    }

    /// Indices into `results` (point, found, gyro prediction) of the points that the median gate
    /// kept but that miss the epipolar plane of the best translation direction by more than
    /// `threshold` (radians). The rotation is the gyro's, corrected by the common motion. Empty
    /// when fewer than 8 points or when the best direction explains fewer than half of them.
    private static func geometricOutliers(_ results: [(Point, SIMD2<Float>, SIMD2<Float>)], common: SIMD2<Float>,
                                  outlier: Float, threshold: Float, draws: Int, seed: UInt64,
                                  fx: Float, fy: Float, cx: Float, cy: Float) -> Set<Int> {
        var index: [Int] = [], normals: [SIMD3<Float>] = []
        for (i, (_, q, pred)) in results.enumerated() where simd_distance(q - pred, common) < outlier {
            let a = pred + common
            let r1 = simd_normalize(SIMD3<Float>((a.x - cx) / fx, (a.y - cy) / fy, 1))
            let r2 = simd_normalize(SIMD3<Float>((q.x - cx) / fx, (q.y - cy) / fy, 1))
            index.append(i)
            normals.append(simd_cross(r1, r2))   // r2 . (t x r1) = t . (r1 x r2)
        }
        let n = normals.count
        guard n >= 8, draws > 0 else { return [] }
        var state = seed &* 6364136223846793005 &+ 1442695040888963407
        func next(_ bound: Int) -> Int {
            state = state &* 6364136223846793005 &+ 1442695040888963407
            return Int((state >> 33) % UInt64(bound))
        }
        var bestCount = -1
        var bestT = SIMD3<Float>(0, 0, 0)
        for _ in 0..<draws {
            let j = next(n)
            var k = next(n - 1)
            if k >= j { k += 1 }
            var t = simd_cross(normals[j], normals[k])
            let len = simd_length(t)
            guard len > 1e-12 else { continue }
            t /= len
            let count = normals.reduce(0) { $0 + (abs(simd_dot(t, $1)) < threshold ? 1 : 0) }
            if count > bestCount { bestCount = count; bestT = t }
        }
        guard bestCount * 2 >= n else { return [] }
        var out = Set<Int>()
        for (m, nm) in normals.enumerated() where abs(simd_dot(bestT, nm)) >= threshold { out.insert(index[m]) }
        return out
    }

    private static func median(_ v: [SIMD2<Float>]) -> SIMD2<Float> {
        if v.isEmpty { return SIMD2<Float>(0, 0) }
        let xs = v.map { $0.x }.sorted(), ys = v.map { $0.y }.sorted()
        return SIMD2<Float>(xs[xs.count / 2], ys[ys.count / 2])
    }

    // MARK: - Lucas-Kanade

    /// Follow one point from image `a` to image `b`, coarse level first. nil if lost.
    private static func follow(from a: [Level], to b: [Level], point: SIMD2<Float>, start: SIMD2<Float>,
                               cfg: LiveTrackerConfig) -> SIMD2<Float>? {
        var q = start
        for level in stride(from: a.count - 1, through: 0, by: -1) {
            let s = a[level].scale
            guard let r = lucasKanade(a[level].image, b[level].image, point / s, q / s, cfg) else { return nil }
            q = r * s
        }
        return q
    }

    /// `follow` there and back for each job (point, start), as the loops of `process` do it one after
    /// another (`parallel`): several at a time on the cores, the results in order. `alongside` runs at
    /// the same time.
    private static func followBoth(_ jobs: [SIMD4<Float>], from a: [Level], to b: [Level], cfg: LiveTrackerConfig,
                                   inside: (Float, Float) -> Bool, alongside: (() -> Void)? = nil) -> [TrackerGPU.Followed] {
        var out = [TrackerGPU.Followed](repeating: TrackerGPU.Followed(forward: nil, back: nil), count: jobs.count)
        let chunks = min(jobs.count, 2 * ProcessInfo.processInfo.activeProcessorCount)
        out.withUnsafeMutableBufferPointer { o in
            DispatchQueue.concurrentPerform(iterations: chunks + (alongside == nil ? 0 : 1)) { c in
                if c == chunks { alongside?(); return }
                for k in Swift.stride(from: c, to: jobs.count, by: chunks) {
                    let point = SIMD2<Float>(jobs[k].x, jobs[k].y), start = SIMD2<Float>(jobs[k].z, jobs[k].w)
                    guard let q = follow(from: a, to: b, point: point, start: start, cfg: cfg) else { continue }
                    o[k].forward = q
                    if inside(q.x, q.y) { o[k].back = follow(from: b, to: a, point: q, start: point, cfg: cfg) }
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
    /// (Not private: the checks compare the two ways of computing it, `vImage`.)
    /// `scores`: `cornerScores(of:cfg:)` of the same picture, if already there.
    public static func corners(in image: GrayImage, existing: [SIMD2<Float>], limit: Int,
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

    /// The corner strength of every pixel at least `border` (2 or more) from the edges, 0 nearer,
    /// and the largest.
    public static func cornerScores(of image: GrayImage, cfg: LiveTrackerConfig) -> ([Float], Float) {
        let b = max(cfg.border, 2)
        return cfg.vImage ? cornerScoresVImage(in: image, border: b) : cornerScores(in: image, border: b)
    }

    private static func cornerScores(in image: GrayImage, border b: Int) -> ([Float], Float) {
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

    /// `cornerScores` with vImage and vDSP (`vImage`): Sobel and the 3x3 sums as convolutions,
    /// the smaller eigenvalue on whole rows. The sums in another order, so other values in the
    /// last digits.
    private static func cornerScoresVImage(in image: GrayImage, border b: Int) -> ([Float], Float) {
        let w = image.width, h = image.height, n = vDSP_Length(w * h)
        func zeros() -> [Float] { [Float](repeating: 0, count: w * h) }
        // Correlation with kernelX along a row and kernelY down a column (vImage does not mirror).
        func convolve(_ source: [Float], _ kernelX: [Float], _ kernelY: [Float]) -> [Float] {
            var out = zeros()
            source.withUnsafeBufferPointer { s in
                out.withUnsafeMutableBufferPointer { d in
                    var src = vImage_Buffer(data: UnsafeMutableRawPointer(mutating: s.baseAddress!), height: vImagePixelCount(h),
                                            width: vImagePixelCount(w), rowBytes: w * MemoryLayout<Float>.stride)
                    var dst = vImage_Buffer(data: d.baseAddress!, height: vImagePixelCount(h), width: vImagePixelCount(w),
                                            rowBytes: w * MemoryLayout<Float>.stride)
                    _ = vImageSepConvolve_PlanarF(&src, &dst, nil, 0, 0, kernelX, UInt32(kernelX.count), kernelY, UInt32(kernelY.count),
                                                  0, 0, vImage_Flags(kvImageEdgeExtend | kvImageDoNotTile))
                }
            }
            return out
        }
        // Only pixels at least `b` >= 2 from the edges are kept, and their sums reach no nearer
        // than 1 to the edge, where the gradients are those of the processor's loop.
        let dx = convolve(image.data, [-1, 0, 1], [1, 2, 1]), dy = convolve(image.data, [1, 2, 1], [-1, 0, 1])
        var ixx = zeros(), ixy = zeros(), iyy = zeros()
        vDSP_vsq(dx, 1, &ixx, 1, n)
        vDSP_vmul(dx, 1, dy, 1, &ixy, 1, n)
        vDSP_vsq(dy, 1, &iyy, 1, n)
        let a = convolve(ixx, [1, 1, 1], [1, 1, 1]), c = convolve(ixy, [1, 1, 1], [1, 1, 1]), d = convolve(iyy, [1, 1, 1], [1, 1, 1])
        // 0.5 ((a + d) - sqrt((a - d)^2 + 4 c^2))
        var sum = zeros(), root = zeros(), score = zeros()
        var four: Float = 4, half: Float = 0.5
        vDSP_vadd(a, 1, d, 1, &sum, 1, n)
        vDSP_vsub(d, 1, a, 1, &root, 1, n)          // a - d
        vDSP_vsq(root, 1, &root, 1, n)
        vDSP_vsq(c, 1, &score, 1, n)
        vDSP_vsma(score, 1, &four, root, 1, &root, 1, n)
        var count = Int32(w * h)
        vvsqrtf(&score, root, &count)
        vDSP_vsub(score, 1, sum, 1, &score, 1, n)   // sum - root
        vDSP_vsmul(score, 1, &half, &score, 1, n)
        // 0 nearer to the edges than `b`, as on the processor.
        score.withUnsafeMutableBufferPointer { s in
            for y in 0..<h {
                if y < b || y >= h - b {
                    vDSP_vclr(s.baseAddress! + y * w, 1, vDSP_Length(w))
                } else {
                    vDSP_vclr(s.baseAddress! + y * w, 1, vDSP_Length(b))
                    vDSP_vclr(s.baseAddress! + y * w + w - b, 1, vDSP_Length(b))
                }
            }
        }
        var best: Float = 0
        vDSP_maxv(score, 1, &best, n)
        return (score, max(best, 0))
    }
}

// MARK: - On the GPU (`metal`)

/// Whether the app is in the background, where iOS lets no app use the GPU (a command buffer then
/// fails). The GPU's work waits here until the app is in the foreground again (`TrackerGPU.run`).
/// The app tells it (`set(background:)`, from UIKit's notifications: `ForegroundGate.watch` in the
/// app's Guidance/OurVIOAdapter.swift); untold (the Mac checks) it never waits.
public final class ForegroundGate {
    public static let shared = ForegroundGate()
    private let condition = NSCondition()
    private var background = false
    private var count = 0                  // times the app went to the background

    private init() {}

    /// The app went to the background or came back. `counted`: false for the state found at
    /// the start, which is no change.
    public func set(background on: Bool, counted: Bool = true) {
        condition.lock()
        if on && !background && counted { count += 1 }
        background = on
        condition.broadcast()
        condition.unlock()
    }

    public var isBackground: Bool { condition.lock(); defer { condition.unlock() }; return background }
    /// Changes each time the app goes to the background.
    public var epoch: Int { condition.lock(); defer { condition.unlock() }; return count }

    /// Waits while the app is in the background; the s waited.
    public func waitForForeground() -> Double {
        condition.lock()
        defer { condition.unlock() }
        if !background { return 0 }
        let started = LiveTracker.clockNow
        while background { condition.wait() }
        return LiveTracker.clockNow - started
    }
}

/// The pyramid and Lucas-Kanade of `LiveTracker` on the GPU (Shaders/Shaders.metal, "Point
/// tracker on the GPU"). It keeps two pyramids, the last picture's and the one before; a
/// picture's pyramid is made and the points followed into it in one go, and the tracker
/// waits for the GPU (about the time of one picture's work, so nothing is gained by not waiting).
public final class TrackerGPU {
    /// One point's way there and back; nil where it was lost, as `LiveTracker.follow` gives it.
    public struct Followed {
        public var forward: SIMD2<Float>?
        public var back: SIMD2<Float>?

        public init(forward: SIMD2<Float>? = nil, back: SIMD2<Float>? = nil) { self.forward = forward; self.back = back }
    }
    public struct Done {
        public var found: [Followed]
        public var gpuSeconds: Double      // the time the GPU itself worked
    }
    public struct Failure: Error {
        public let text: String
    }
    /// As KltParams in Shaders.metal.
    public struct Params {
        public var window: Int32
        public var iterations: Int32
        public var levels: Int32
        public var minTexture: Float
        public var insideWidth: Float
        public var insideHeight: Float
        public var border: Float
        public var count: Int32
    }
    /// As KltLevel in Shaders.metal.
    private struct Level {
        public var offset: UInt32
        public var width: Int32
        public var height: Int32
        public var scale: Float
    }
    private final class Pyramid {
        public var raw: MTLBuffer?        // the picture as given
        public var rows: MTLBuffer?       // its sums along the rows, two floats each
        public var levels: MTLBuffer?     // the levels one after another
        public var shape: [Level] = []
        public var width = 0, height = 0
    }
    private struct Kernels {
        public let device: MTLDevice
        public let queue: MTLCommandQueue
        public let rows: MTLComputePipelineState
        public let gain: MTLComputePipelineState
        public let halve: MTLComputePipelineState
        public let follow: MTLComputePipelineState
    }

    /// For checks on the Mac, where there is no app bundle: Shaders.metal compiled, to load instead.
    public static var libraryURL: URL?

    /// The kernels from the module's own bundle when it is built with SWIFT_PACKAGE (a copy of the
    /// tracker's part of Shaders/Shaders.metal, kept equal by scripts/check_metal_copy.sh), else the
    /// default library: in the app the kernels compiled from Shaders/Shaders.metal.
    private static func defaultLibrary(_ device: MTLDevice) -> MTLLibrary? {
        #if SWIFT_PACKAGE
        if let library = try? device.makeDefaultLibrary(bundle: .module) { return library }
        #endif
        return device.makeDefaultLibrary()
    }

    /// Made once for the app; a failure says why, and the tracker stays on the processor.
    private static let kernels: Result<Kernels, Failure> = {
        guard let device = MTLCreateSystemDefaultDevice() else { return .failure(Failure(text: "no Metal device")) }
        let found = libraryURL.flatMap { try? device.makeLibrary(URL: $0) } ?? defaultLibrary(device)
        guard let library = found else { return .failure(Failure(text: "the kernels were not found")) }
        func make(_ name: String) -> MTLComputePipelineState? {
            library.makeFunction(name: name).flatMap { try? device.makeComputePipelineState(function: $0) }
        }
        guard let queue = device.makeCommandQueue(), let rows = make("klt_rows"), let gain = make("klt_gain"),
              let halve = make("klt_halve"), let follow = make("klt_follow") else {
            return .failure(Failure(text: "the kernels could not be made"))
        }
        return .success(Kernels(device: device, queue: queue, rows: rows, gain: gain, halve: halve, follow: follow))
    }()

    private let k: Kernels
    private let group: Int                  // threads per point: the window's pixels, up to a power of two
    private let pyramids = [Pyramid(), Pyramid()]
    private var current = 0                 // the last picture's pyramid
    private var kept = 0                    // pyramids that hold a picture (0 to 2)
    private var jobs: MTLBuffer?, found: MTLBuffer?, status: MTLBuffer?

    public init?(window: Int, levels: Int, reason: inout String) {
        switch TrackerGPU.kernels {
        case .failure(let failure):
            reason = failure.text
            return nil
        case .success(let kernels):
            k = kernels
        }
        var g = 1
        while g < window * window { g *= 2 }
        guard g <= min(k.follow.maxTotalThreadsPerThreadgroup, 1024), levels >= 1 else {
            reason = "a window of \(window) px is too large for this GPU"
            return nil
        }
        group = g
    }

    /// The tracker starts again: no picture before.
    public func forget() { kept = 0 }

    /// The levels of the last picture's pyramid, read back (`verifyOnProcessor`).
    public func pyramidLevels() -> [(image: GrayImage, scale: Float)]? {
        let p = pyramids[current]
        guard kept > 0, let levels = p.levels else { return nil }
        let all = levels.contents().assumingMemoryBound(to: Float.self)
        return p.shape.map { l in
            var image = GrayImage(width: Int(l.width), height: Int(l.height))
            image.data = Array(UnsafeBufferPointer(start: all + Int(l.offset), count: Int(l.width) * Int(l.height)))
            return (image, l.scale)
        }
    }

    /// Level 0 of the last picture's pyramid, for checks.
    public func level0() -> [Float]? {
        let p = pyramids[current]
        guard kept > 0, let levels = p.levels else { return nil }
        return Array(UnsafeBufferPointer(start: levels.contents().assumingMemoryBound(to: Float.self), count: p.width * p.height))
    }

    /// Makes the pyramid of `image` and follows `jobs` (point, start) from the last picture into
    /// it and back; then it is the last picture.
    /// `meanwhile` runs on the processor while the GPU works.
    public func frame(_ image: GrayImage, radius: Int, jobs: [SIMD4<Float>], _ params: Params, meanwhile: () -> Void = {}) -> Result<Done, Failure> {
        let next = 1 - current
        let target = pyramids[next]
        guard prepare(target, image, levels: Int(params.levels)) else { return .failure(Failure(text: "no memory for the pyramid")) }
        if !jobs.isEmpty && kept == 0 { return .failure(Failure(text: "no picture before on the GPU")) }
        let ran = run({ encoder in
            encodePyramid(encoder, target, radius: radius)
            return jobs.isEmpty || encodeFollow(encoder, from: pyramids[current], to: target, jobs, params)
        }, meanwhile: meanwhile)
        switch ran {
        case .failure(let failure):
            return .failure(failure)
        case .success(let seconds):
            current = next
            kept = min(kept + 1, 2)
            return .success(Done(found: read(jobs.count), gpuSeconds: seconds))
        }
    }

    /// Follows `jobs` from the last picture into the one before and back (new corners).
    public func verify(_ jobs: [SIMD4<Float>], _ params: Params) -> Result<Done, Failure> {
        if jobs.isEmpty { return .success(Done(found: [], gpuSeconds: 0)) }
        guard kept == 2 else { return .failure(Failure(text: "no picture before on the GPU")) }
        let ran = run({ encoder in encodeFollow(encoder, from: pyramids[current], to: pyramids[1 - current], jobs, params) })
        switch ran {
        case .failure(let failure): return .failure(failure)
        case .success(let seconds): return .success(Done(found: read(jobs.count), gpuSeconds: seconds))
        }
    }

    /// Times and s the GPU's work waited for the app to be in the foreground again.
    public private(set) var waits = 0, waited = 0.0

    /// One command buffer: encoded by `encode` (false: no memory), run, waited for; the s the GPU
    /// worked. `meanwhile` runs on the processor while the GPU works (once). iOS refuses the GPU
    /// to an app in the background: the work then waits for the foreground and is done again
    /// (what it reads is unchanged until it succeeds), so a result on the GPU does not depend on
    /// when the app was left (before 4 Dec 2026 the processor took over from that picture on).
    private func run(_ encode: (MTLComputeCommandEncoder) -> Bool, meanwhile: () -> Void = {}) -> Result<Double, Failure> {
        let gate = ForegroundGate.shared
        var meanwhileDone = false, refusedInForeground = 0
        while true {
            let before = gate.waitForForeground()
            if before > 0 { waits += 1; waited += before }
            let epoch = gate.epoch
            // Metal leaves its command buffers to the thread's autorelease pool, which the thread of a
            // pass empties only at its end: one pool per call, so they do not pile up.
            let (result, notPermitted) = autoreleasepool { () -> (Result<Double, Failure>, Bool) in
                guard let command = k.queue.makeCommandBuffer(), let encoder = command.makeComputeCommandEncoder() else {
                    return (.failure(Failure(text: "no command buffer")), false)
                }
                let ok = encode(encoder)
                encoder.endEncoding()
                guard ok else { return (.failure(Failure(text: "no memory for the points")), false) }
                command.commit()
                if !meanwhileDone { meanwhile(); meanwhileDone = true }
                command.waitUntilCompleted()
                if command.status == .completed { return (.success(command.gpuEndTime - command.gpuStartTime), false) }
                let refused = (command.error as? MTLCommandBufferError)?.code == .notPermitted
                return (.failure(Failure(text: command.error?.localizedDescription ?? "the GPU stopped")), refused)
            }
            if case .success = result { return result }
            // Failed in or around the background: once more after the foreground (the gate waits).
            if gate.isBackground || gate.epoch != epoch { continue }
            // Refused while the app counts as in the foreground (the news of the background may be
            // late): tried again for up to 5 s, then the processor takes over.
            if notPermitted && refusedInForeground < 50 {
                refusedInForeground += 1
                let started = LiveTracker.clockNow
                Thread.sleep(forTimeInterval: 0.1)
                waits += 1; waited += LiveTracker.clockNow - started
                continue
            }
            return result
        }
    }

    private func buffer(_ old: MTLBuffer?, _ bytes: Int) -> MTLBuffer? {
        if let b = old, b.length >= bytes { return b }
        return k.device.makeBuffer(length: max(bytes, 16), options: .storageModeShared)
    }

    /// The buffers of a pyramid for `image`, with the picture in them.
    private func prepare(_ p: Pyramid, _ image: GrayImage, levels: Int) -> Bool {
        let w = image.width, h = image.height
        // As LiveTracker's levels: each half the one before (rounded down), scale doubled.
        var shape: [Level] = []
        var offset = 0, lw = w, lh = h
        var scale: Float = 1
        for _ in 0..<levels {
            shape.append(Level(offset: UInt32(offset), width: Int32(lw), height: Int32(lh), scale: scale))
            offset += lw * lh
            lw /= 2; lh /= 2; scale *= 2
        }
        p.raw = buffer(p.raw, w * h * 4)
        p.rows = buffer(p.rows, w * h * 8)
        p.levels = buffer(p.levels, offset * 4)
        guard let raw = p.raw, p.rows != nil, p.levels != nil, w > 0, h > 0 else { return false }
        image.data.withUnsafeBytes { raw.contents().copyMemory(from: $0.baseAddress!, byteCount: $0.count) }
        p.shape = shape
        p.width = w
        p.height = h
        return true
    }

    private func dispatch(_ e: MTLComputeCommandEncoder, _ width: Int, _ height: Int) {
        e.dispatchThreadgroups(MTLSize(width: (width + 15) / 16, height: (height + 15) / 16, depth: 1),
                               threadsPerThreadgroup: MTLSize(width: 16, height: 16, depth: 1))
    }

    private func encodePyramid(_ e: MTLComputeCommandEncoder, _ p: Pyramid, radius: Int) {
        var size = SIMD3<Int32>(Int32(p.width), Int32(p.height), Int32(radius))
        e.setComputePipelineState(k.rows)
        e.setBuffer(p.raw, offset: 0, index: 0)
        e.setBuffer(p.rows, offset: 0, index: 1)
        e.setBytes(&size, length: MemoryLayout<SIMD3<Int32>>.stride, index: 2)
        dispatch(e, p.width, p.height)
        e.setComputePipelineState(k.gain)
        e.setBuffer(p.raw, offset: 0, index: 0)
        e.setBuffer(p.rows, offset: 0, index: 1)
        e.setBuffer(p.levels, offset: 0, index: 2)
        e.setBytes(&size, length: MemoryLayout<SIMD3<Int32>>.stride, index: 3)
        dispatch(e, p.width, p.height)
        for level in p.shape.indices.dropFirst() {
            let above = p.shape[level - 1], this = p.shape[level]
            var sizes = SIMD4<Int32>(Int32(above.offset), above.width, Int32(this.offset), this.width)
            var height = this.height
            e.setComputePipelineState(k.halve)
            e.setBuffer(p.levels, offset: 0, index: 0)
            e.setBytes(&sizes, length: MemoryLayout<SIMD4<Int32>>.stride, index: 1)
            e.setBytes(&height, length: MemoryLayout<Int32>.stride, index: 2)
            dispatch(e, Int(this.width), Int(this.height))
        }
    }

    private func encodeFollow(_ e: MTLComputeCommandEncoder, from a: Pyramid, to b: Pyramid, _ list: [SIMD4<Float>], _ params: Params) -> Bool {
        let n = list.count
        jobs = buffer(jobs, n * MemoryLayout<SIMD4<Float>>.stride)
        found = buffer(found, n * MemoryLayout<SIMD4<Float>>.stride)
        status = buffer(status, n * MemoryLayout<Int32>.stride)
        guard let jb = jobs, let fb = found, let sb = status,
              a.shape.count == Int(params.levels), b.shape.count == Int(params.levels) else { return false }
        list.withUnsafeBytes { jb.contents().copyMemory(from: $0.baseAddress!, byteCount: $0.count) }
        var p = params
        p.count = Int32(n)
        e.setComputePipelineState(k.follow)
        e.setBuffer(a.levels, offset: 0, index: 0)
        e.setBuffer(b.levels, offset: 0, index: 1)
        e.setBytes(a.shape, length: MemoryLayout<Level>.stride * a.shape.count, index: 2)
        e.setBytes(b.shape, length: MemoryLayout<Level>.stride * b.shape.count, index: 3)
        e.setBytes(&p, length: MemoryLayout<Params>.stride, index: 4)
        e.setBuffer(jb, offset: 0, index: 5)
        e.setBuffer(fb, offset: 0, index: 6)
        e.setBuffer(sb, offset: 0, index: 7)
        e.dispatchThreadgroups(MTLSize(width: n, height: 1, depth: 1), threadsPerThreadgroup: MTLSize(width: group, height: 1, depth: 1))
        return true
    }

    private func read(_ n: Int) -> [Followed] {
        guard n > 0, let fb = found, let sb = status else { return [] }
        let f = fb.contents().assumingMemoryBound(to: SIMD4<Float>.self), s = sb.contents().assumingMemoryBound(to: Int32.self)
        return (0..<n).map { i in
            let v = f[i]
            switch s[i] {
            case 0: return Followed(forward: SIMD2<Float>(v.x, v.y), back: SIMD2<Float>(v.z, v.w))
            case 1: return Followed(forward: nil, back: nil)
            default: return Followed(forward: SIMD2<Float>(v.x, v.y), back: nil)   // arrived outside, or lost on the way back
            }
        }
    }
}
