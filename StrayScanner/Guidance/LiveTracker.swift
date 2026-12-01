//
//  LiveTracker.swift
//  phone2vio live guidance
//
//  Point tracker that runs while recording, so the app knows how well the odometry will
//  be able to follow the motion. It is the tracker of the offline pipeline
//  (phone2vio/vio/frontend.py) at half the working resolution:
//
//  - the search for every point starts where the gyro says the point went, so only the few
//    pixels caused by translation are left for the image search (Lucas-Kanade);
//  - every image is divided by its local mean, because Lucas-Kanade assumes that a point
//    keeps its brightness and exposure changes and lamp flicker break that;
//  - a new corner is kept only if it can be followed into the previous image and back.
//
//  No dependencies besides Foundation and simd, so the same file is compiled into the
//  command line check in scripts/guidance_check and run on recorded data.
//

import Foundation
import simd

struct LiveTrackerConfig {
    var workingHeight: Int = 240        // image rows the tracker works on
    var maxPoints: Int = 300
    var minDistance: Float = 7.5        // px between points
    var window: Int = 15                // Lucas-Kanade window, odd
    var iterations: Int = 10
    var forwardBackward: Float = 0.5    // px
    var border: Int = 4                 // px
    var gainRadius: Int = 9             // px, half width of the local mean
    var quality: Float = 0.01           // corner threshold relative to the strongest corner
    var detectOver: Float = 2.0         // corners tried per free slot
    var outlier: Float = 10.0           // px from the common motion not explained by the gyro
    var establishedAfter: Double = 0.3  // s a point must have been tracked to count
    var parallax: Double = 1.0          // deg between two rays of a point before it can be placed in 3D
    var cameraDelay: Double = 0.015     // s, frame timestamp to gyro clock
    var gyroBuffer: Int = 600           // samples kept
    var verify: Bool = true             // new corners must be followable into the previous image
    var levels: Int = 1                 // image pyramid levels
    var minTexture: Float = 0.002       // smaller eigenvalue of the window gradients, per pixel
    // Points stuck to the image. In a dark picture the sensor's own pattern is as strong as
    // the scene, and points are found on it: they stay where they are in the image while
    // the camera turns, and tell the odometry that it does not move (74f9907916, 36-48 s:
    // up to 65 % of the points, the path at 20-40 % of its length). A point is given up if
    // the gyro has moved the image by `stuckAfter` px (at 240 rows) since it was last
    // checked and the point has moved less than `stuckShare` of that. Only in pictures
    // darker than `stuckBelow` (mean, 0-255): in a bright one a point that stays in place
    // while the camera turns is one the camera circles, as in an object scan. 0: off.
    var stuckBelow: Float = 0
    var stuckAfter: Float = 2.0
    var stuckShare: Float = 0.25
}

struct LiveTrackerStats {
    var timestamp: Double = 0
    var tracked: Int = 0          // points followed into this frame
    var established: Int = 0      // of those, followed for at least `establishedAfter`
    var mappable: Int = 0         // of those, seen from two places: usable by the odometry
    var corners: Int = 0          // free corners the detector found in this frame (before the limit)
    var added: Int = 0
    var turnRate: Double = 0      // rad/s, mean since the previous frame
    var flow: Float = 0           // median image motion, px at working resolution
    var brightness: Float = 0     // mean, 0-255
    var stuck: Int = 0            // points given up in this frame because they stayed in place while the camera turned
}

/// Gray image as floats, row by row.
struct GrayImage {
    let width: Int
    let height: Int
    var data: [Float]

    init(width: Int, height: Int) {
        self.width = width
        self.height = height
        self.data = [Float](repeating: 0, count: width * height)
    }

    /// Average over `factor` x `factor` blocks of an 8 bit image (the luma plane of a frame).
    /// With `linear`, the averages are turned from the camera's encoding (gamma 2.2) into
    /// values proportional to the light.
    init(luma: UnsafePointer<UInt8>, width: Int, height: Int, bytesPerRow: Int, factor: Int, linear: Bool = false) {
        let w = width / factor, h = height / factor
        self.width = w
        self.height = h
        var out = [Float](repeating: 0, count: w * h)
        // Every second pixel of a block is enough for an average and halves the reads.
        let step = factor >= 4 ? 2 : 1
        var count = 0
        var i = 0
        while i < factor { count += 1; i += step }
        let norm = 1.0 / Float(count * count)
        out.withUnsafeMutableBufferPointer { o in
            for y in 0..<h {
                for x in 0..<w {
                    var sum: Int = 0
                    var dy = 0
                    while dy < factor {
                        let row = luma + (y * factor + dy) * bytesPerRow + x * factor
                        var dx = 0
                        while dx < factor {
                            sum += Int(row[dx])
                            dx += step
                        }
                        dy += step
                    }
                    o[y * w + x] = Float(sum) * norm
                }
            }
            if linear {
                for i in 0..<(w * h) { o[i] = 255 * powf(o[i] / 255, 2.2) }
            }
        }
        self.data = out
    }

    func halved() -> GrayImage {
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
    func gainNormalised(radius: Int) -> GrayImage {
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

    var mean: Float {
        var sum: Float = 0
        for v in data { sum += v }
        return sum / Float(max(data.count, 1))
    }
}

final class LiveTracker {
    private struct Point {
        let id: Int                 // the same for as long as the point is followed
        var x: Float
        var y: Float
        var born: Double
        var residual: SIMD2<Float>  // image motion the gyro did not explain, px per second
        var firstRay: SIMD3<Float>  // direction at the first sighting, in the frame `attitude` refers to
        var mappable: Bool
        var checkedAt = SIMD2<Float>(0, 0)   // where the point was when it was last checked for being stuck
        var turned = SIMD2<Float>(0, 0)      // image motion by the gyro since then
        var checking = false
    }

    private struct Level {
        let image: GrayImage  // gain normalised
        let scale: Float      // working resolution / this level
    }

    private(set) var config: LiveTrackerConfig
    private var points: [Point] = []
    private var nextID = 0
    private var previous: [Level] = []
    private var previousTime: Double = 0
    private var hasPrevious = false
    // Camera orientation from the gyro alone, relative to the first frame. It drifts, but
    // only differences over the second or so a point lives are used.
    private var attitude = matrix_identity_float3x3

    // Gyro samples in the camera frame, oldest first. Filled from the motion queue.
    private var gyro: [(t: Double, w: SIMD3<Double>)] = []
    private let gyroLock = NSLock()

    init(config: LiveTrackerConfig = LiveTrackerConfig()) {
        self.config = config
    }

    /// The points of the last processed frame, at working resolution: what an odometry
    /// takes as input (the same point keeps its id from frame to frame).
    var tracks: [(id: Int, x: Float, y: Float)] { points.map { ($0.id, $0.x, $0.y) } }

    func reset() {
        points.removeAll()
        previous.removeAll()
        hasPrevious = false
        attitude = matrix_identity_float3x3
    }

    /// Gyro sample in the device frame of CoreMotion [rad/s]. The back camera image of an
    /// iPhone has x along -y of the device, y along -x and z along -z; the offline
    /// calibration finds this same mounting on every iPhone model tried.
    func addGyro(timestamp: Double, x: Double, y: Double, z: Double) {
        gyroLock.lock()
        gyro.append((timestamp, SIMD3<Double>(-y, -x, -z)))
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
    func process(image: GrayImage, timestamp: Double, fx: Float, fy: Float, cx: Float, cy: Float) -> LiveTrackerStats {
        let cfg = config
        var stats = LiveTrackerStats()
        stats.timestamp = timestamp
        stats.brightness = image.mean
        let norm = image.gainNormalised(radius: cfg.gainRadius)
        var levels = [Level(image: norm, scale: 1)]
        while levels.count < cfg.levels {
            levels.append(Level(image: levels.last!.image.halved(), scale: levels.last!.scale * 2))
        }
        let w = Float(image.width), h = Float(image.height), b = Float(cfg.border)
        func inside(_ x: Float, _ y: Float) -> Bool { x >= b && x < w - b && y >= b && y < h - b }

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
            for p in points {
                let ray = Rf * SIMD3<Float>((p.x - cx) / fx, (p.y - cy) / fy, 1)
                guard ray.z > 1e-3 else { continue }
                let pred = SIMD2<Float>(fx * ray.x / ray.z + cx, fy * ray.y / ray.z + cy)
                guard inside(pred.x, pred.y) else { continue }
                let start = pred + p.residual * Float(dt)
                let from = SIMD2<Float>(p.x, p.y)
                guard let q = LiveTracker.follow(from: previous, to: levels, point: from, start: start, cfg: cfg),
                      inside(q.x, q.y),
                      let back = LiveTracker.follow(from: levels, to: previous, point: q, start: from, cfg: cfg),
                      simd_distance(back, from) < cfg.forwardBackward else { continue }
                results.append((p, q, pred))
                motion.append(q - pred)
            }
            // Points that move unlike all others after the gyro prediction are wrong matches
            // or moving objects.
            let common = LiveTracker.median(motion)
            for (p, q, pred) in results where simd_distance(q - pred, common) < cfg.outlier {
                var n = p
                flows.append(simd_distance(q, SIMD2<Float>(p.x, p.y)))
                n.x = q.x
                n.y = q.y
                n.residual = (q - pred) / Float(dt)
                if cfg.stuckBelow > 0 {
                    if !n.checking { n.checking = true; n.checkedAt = SIMD2<Float>(p.x, p.y); n.turned = SIMD2<Float>(0, 0) }
                    n.turned += pred - SIMD2<Float>(p.x, p.y)
                    let should = simd_length(n.turned)
                    if should >= cfg.stuckAfter * Float(image.height) / 240 {
                        if stats.brightness < cfg.stuckBelow && simd_distance(q, n.checkedAt) < cfg.stuckShare * should {
                            stats.stuck += 1
                            continue
                        }
                        n.checkedAt = q; n.turned = SIMD2<Float>(0, 0)
                    }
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
            let (corners, found) = LiveTracker.corners(in: image, existing: points.map { SIMD2<Float>($0.x, $0.y) },
                                                       limit: limit, cfg: cfg)
            stats.corners = found
            var base = SIMD2<Float>(0, 0)
            if !points.isEmpty { base = LiveTracker.median(points.map { $0.residual }) }
            let Rb = rotation.transpose
            let Rbf = simd_float3x3(SIMD3<Float>(Rb.columns.0), SIMD3<Float>(Rb.columns.1), SIMD3<Float>(Rb.columns.2))
            for c in corners {
                if stats.added >= want { break }
                if cfg.verify && hasPrevious && dt > 0 && dt < 0.5 {
                    let ray = Rbf * SIMD3<Float>((c.x - cx) / fx, (c.y - cy) / fy, 1)
                    guard ray.z > 1e-3 else { continue }
                    let start = SIMD2<Float>(fx * ray.x / ray.z + cx, fy * ray.y / ray.z + cy) - base * Float(dt)
                    guard let q = LiveTracker.follow(from: levels, to: previous, point: c, start: start, cfg: cfg),
                          inside(q.x, q.y),
                          let back = LiveTracker.follow(from: previous, to: levels, point: q, start: c, cfg: cfg),
                          simd_distance(back, c) < cfg.forwardBackward else { continue }
                }
                let ray = attitude * simd_normalize(SIMD3<Float>((c.x - cx) / fx, (c.y - cy) / fy, 1))
                nextID += 1
                points.append(Point(id: nextID, x: c.x, y: c.y, born: timestamp, residual: base, firstRay: ray, mappable: false))
                stats.added += 1
            }
        }
        previous = levels
        previousTime = timestamp
        hasPrevious = true
        return stats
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
        var patch = [Float](repeating: 0, count: (n + 2) * (n + 2))
        a.data.withUnsafeBufferPointer { s in
            for j in 0..<(n + 2) {
                for i in 0..<(n + 2) {
                    patch[j * (n + 2) + i] = sample(s, a.width, p.x + Float(i - half - 1), p.y + Float(j - half - 1))
                }
            }
        }
        var tpl = [Float](repeating: 0, count: n * n)
        var gx = [Float](repeating: 0, count: n * n)
        var gy = [Float](repeating: 0, count: n * n)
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

    // MARK: - Corners

    /// Shi-Tomasi corners (smaller eigenvalue of the 3x3 structure tensor), strongest first,
    /// at least `minDistance` from each other and from the existing points.
    /// Returns the chosen corners and how many candidates passed the threshold.
    private static func corners(in image: GrayImage, existing: [SIMD2<Float>], limit: Int,
                                cfg: LiveTrackerConfig) -> ([SIMD2<Float>], Int) {
        let w = image.width, h = image.height
        var ixx = [Float](repeating: 0, count: w * h)
        var ixy = [Float](repeating: 0, count: w * h)
        var iyy = [Float](repeating: 0, count: w * h)
        image.data.withUnsafeBufferPointer { s in
            for y in 1..<(h - 1) {
                for x in 1..<(w - 1) {
                    let i = y * w + x
                    // Sobel
                    let dx = (s[i - w + 1] + 2 * s[i + 1] + s[i + w + 1]) - (s[i - w - 1] + 2 * s[i - 1] + s[i + w - 1])
                    let dy = (s[i + w - 1] + 2 * s[i + w] + s[i + w + 1]) - (s[i - w - 1] + 2 * s[i - w] + s[i - w + 1])
                    ixx[i] = dx * dx
                    ixy[i] = dx * dy
                    iyy[i] = dy * dy
                }
            }
        }
        var score = [Float](repeating: 0, count: w * h)
        var best: Float = 0
        let b = max(cfg.border, 2)
        for y in b..<(h - b) {
            for x in b..<(w - b) {
                var a: Float = 0, c: Float = 0, d: Float = 0
                for j in -1...1 {
                    let r = (y + j) * w + x
                    a += ixx[r - 1] + ixx[r] + ixx[r + 1]
                    c += ixy[r - 1] + ixy[r] + ixy[r + 1]
                    d += iyy[r - 1] + iyy[r] + iyy[r + 1]
                }
                let v = 0.5 * ((a + d) - ((a - d) * (a - d) + 4 * c * c).squareRoot())
                score[y * w + x] = v
                if v > best { best = v }
            }
        }
        var candidates: [(Float, Int)] = []
        for y in b..<(h - b) {
            for x in b..<(w - b) {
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
}
