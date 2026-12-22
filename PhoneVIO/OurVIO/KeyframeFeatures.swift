//
//  KeyframeFeatures.swift
//  Our VIO
//
//  Binary features at keyframes, for tracking against the local map and for recognising a
//  place again with our own vocabulary (docs/LOCAL_MAP.md, step P1). Off by default
//  (`KeyframeFeatureConfig.on`); nothing in the odometry reads them yet.
//
//  At every keyframe (a frame chosen while the video is read, see `KeyframeDescriber.due`):
//  1. the picture at a finer resolution than the tracker's (`detailRows`), and a pyramid of it
//     (`levels`, each `scaleFactor` smaller than the one before);
//  2. corners on every level by the segment test (FAST-9), kept where the 3 x 3 neighbourhood
//     has no stronger one, ordered by the Harris measure, at most one per grid cell, the number
//     per level in proportion to its area;
//  3. at those corners and at the tracker's points: the orientation by the intensity centroid
//     of a disc of radius 15, and 256 binary tests on the smoothed level, the test pattern
//     turned by that orientation (in steps of 12 deg).
//  After the odometry, every track with a place in the map gets one descriptor that stands for
//  all keyframes that saw it, the mean direction it was seen from, and the range of distances
//  at which it should be found again, which says the pyramid level to look on (`LandmarkFeature`).
//
//  Sources (written from the papers):
//  - E. Rosten, T. Drummond, "Machine learning for high-speed corner detection", ECCV 2006:
//    the segment test on a circle of 16 pixels, n = 9, and the score V for non-maximum suppression.
//  - M. Calonder, V. Lepetit, C. Strecha, P. Fua, "BRIEF: Binary Robust Independent Elementary
//    Features", ECCV 2010: binary intensity tests on a smoothed patch, the pairs drawn from an
//    isotropic Gaussian with sigma^2 = S^2 / 25 (their G II); Hamming distance.
//  - E. Rublee, V. Rabaud, K. Konolige, G. Bradski, "ORB: an efficient alternative to SIFT or
//    SURF", ICCV 2011: FAST on a scale pyramid ordered by the Harris measure, orientation by the
//    intensity centroid, the pattern steered by it in 2 pi / 30 steps. Their learned choice of
//    pairs (rBRIEF) is not done here: our pairs are drawn at random with our own seed.
//  - P. L. Rosin, "Measuring corner properties", CVIU 1999: the intensity centroid.
//  - R. Mur-Artal, J. M. M. Montiel, J. D. Tardós, "ORB-SLAM: a versatile and accurate monocular
//    SLAM system", IEEE T-RO 2015, Sec. III-C: per map point a representative descriptor (least
//    median distance to its other observations), the mean viewing direction and the distance
//    range from the scale invariance of the features.
//

import Foundation
import Accelerate
import simd

public typealias Descriptor256 = SIMD4<UInt64>

public struct KeyframeFeatureConfig {
    public var on = false
    // Rows of the picture the features are found in: the frame averaged in blocks down to at
    // least this many rows (1440 rows of a phone: 480; EuRoC: its own 480).
    public var detailRows = 480
    public var levels = 8
    public var scaleFactor: Float = 1.2
    public var corners = 500              // new corners per keyframe, all levels together
    public var cellPx = 24                // grid cell, pixels of each level: at most one corner per cell
    public var fastThreshold: Float = 20  // of 255
    public var harrisK: Float = 0.04
    // When a frame is a keyframe here: the first with `minTracks` tracks, then when `maxGap`
    // frames have passed, fewer than `minShared` of the last keyframe's tracks are still
    // followed, or the shared tracks' rays turned by more than `viewDeg` (median, camera frame).
    public var maxGap = 20
    public var minShared = 0.7
    public var viewDeg = 3.0
    public var minTracks = 20

    public init() {}
}

/// A corner found anew at a keyframe.
public struct KeyframeCorner {
    public var x: Float, y: Float     // pixels of level 0 of the described picture
    public var level: UInt8
    public var angle: Float           // rad, image axes (x right, y down)
    public var response: Float        // Harris measure on its level
    public var desc: Descriptor256
    public var ray: SIMD3<Float>      // unit, camera frame
}

/// What is kept of a keyframe: its tracks with a descriptor, and corners found anew.
public struct FeatureKeyframe {
    public var frame: Int             // the lane's frame number
    public var width: Int, rows: Int  // the described picture, level 0
    public var trackIDs: [Int32] = []
    public var trackRays: [SIMD3<Float>] = []
    public var trackDesc: [Descriptor256] = []
    public var trackAngle: [Float] = []
    public var corners: [KeyframeCorner] = []
    public var seconds = 0.0          // time it took
}

// MARK: - Steered BRIEF

public enum SteeredBrief {
    /// Radius of the disc the orientation is measured on, and the border a feature keeps.
    public static let patchRadius = 15
    public static let margin = 16
    /// Pattern points lie within this radius, so that turned and smoothed (box radius 2) they stay in the margin.
    public static let patternRadius = 13
    public static let angleBins = 30

    /// 256 pairs (x1, y1, x2, y2), drawn once with our own seed: each coordinate from a
    /// Gaussian with sigma = 31 / 5 (BRIEF's G II for a 31 x 31 patch), cut to `patternRadius`.
    public static let pattern: [SIMD4<Int8>] = {
        var rng = SeededGenerator(seed: 0x5EED_2026_1221)
        func uniform() -> Double { (Double(rng.next() >> 11) + 0.5) / 9007199254740992.0 }
        let sigma = 31.0 / 5.0, r2 = Double(patternRadius * patternRadius)
        func point() -> SIMD2<Int8> {
            while true {
                let a = (-2 * log(uniform())).squareRoot(), b = 2 * Double.pi * uniform()
                let x = (sigma * a * cos(b)).rounded(), y = (sigma * a * sin(b)).rounded()
                if x * x + y * y <= r2 { return SIMD2(Int8(x), Int8(y)) }
            }
        }
        var out: [SIMD4<Int8>] = []
        while out.count < 256 {
            let p = point(), q = point()
            if p == q { continue }
            out.append(SIMD4(p.x, p.y, q.x, q.y))
        }
        return out
    }()

    /// The pattern turned by bin * 12 deg, as offsets.
    static let turned: [[SIMD4<Int8>]] = (0..<angleBins).map { bin in
        let a = Double(bin) * 2 * .pi / Double(angleBins), c = cos(a), s = sin(a)
        func turn(_ x: Int8, _ y: Int8) -> (Int8, Int8) {
            (Int8((c * Double(x) - s * Double(y)).rounded()), Int8((s * Double(x) + c * Double(y)).rounded()))
        }
        return pattern.map { p in
            let (a1, b1) = turn(p[0], p[1]), (a2, b2) = turn(p[2], p[3])
            return SIMD4(a1, b1, a2, b2)
        }
    }

    /// Half the width of the disc of radius `patchRadius` in each row from -r to r.
    static let halfWidth: [Int] = (-patchRadius...patchRadius).map { v in
        Int((Double(patchRadius * patchRadius - v * v)).squareRoot().rounded(.down))
    }

    /// Orientation by the intensity centroid: atan2(m01, m10) over the disc around (x, y).
    @inline(__always)
    static func orientation(_ img: UnsafePointer<Float>, _ w: Int, _ x: Int, _ y: Int) -> Float {
        var m10: Float = 0, m01: Float = 0
        let r = patchRadius
        let half = halfWidth
        for v in -r...r {
            let row = img + (y + v) * w + x
            let u = half[v + r]
            var rowSum: Float = 0, moment: Float = 0
            for k in -u...u {
                let value = row[k]
                rowSum += value
                moment += Float(k) * value
            }
            m10 += moment
            m01 += Float(v) * rowSum
        }
        return atan2(m01, m10)
    }

    @inline(__always)
    static func bin(_ angle: Float) -> Int {
        let step = 2 * Float.pi / Float(angleBins)
        var b = Int((angle / step).rounded()) % angleBins
        if b < 0 { b += angleBins }
        return b
    }

    /// 256 tests on the smoothed level at (x, y), the pattern turned by `angle`.
    @inline(__always)
    static func describe(_ smooth: UnsafePointer<Float>, _ w: Int, _ x: Int, _ y: Int, _ angle: Float) -> Descriptor256 {
        let pairs = turned[bin(angle)]
        let c = smooth + y * w + x
        var d = Descriptor256(0, 0, 0, 0)
        pairs.withUnsafeBufferPointer { p in
            for word in 0..<4 {
                var bits: UInt64 = 0
                for b in 0..<64 {
                    let q = p[word * 64 + b]
                    let a = c[Int(q[1]) * w + Int(q[0])], e = c[Int(q[3]) * w + Int(q[2])]
                    if a < e { bits |= UInt64(1) << UInt64(b) }
                }
                d[word] = bits
            }
        }
        return d
    }

    /// 5 x 5 box sums (the comparisons do not need the mean). Rows are summed as one long
    /// vector, so the values within 2 of the border mix rows; features keep `margin` from it.
    static func smoothed(_ img: GrayImage) -> [Float] {
        let w = img.width, n = img.width * img.height
        var rows = [Float](repeating: 0, count: n), out = rows
        guard img.width > 4, img.height > 4 else { return out }
        img.data.withUnsafeBufferPointer { s in
            rows.withUnsafeMutableBufferPointer { r in
                let m = vDSP_Length(n - 4), src = s.baseAddress!, dst = r.baseAddress! + 2
                vDSP_vadd(src, 1, src + 1, 1, dst, 1, m)
                vDSP_vadd(dst, 1, src + 2, 1, dst, 1, m)
                vDSP_vadd(dst, 1, src + 3, 1, dst, 1, m)
                vDSP_vadd(dst, 1, src + 4, 1, dst, 1, m)
            }
        }
        rows.withUnsafeBufferPointer { r in
            out.withUnsafeMutableBufferPointer { o in
                let m = vDSP_Length(n - 4 * w), src = r.baseAddress!, dst = o.baseAddress! + 2 * w
                vDSP_vadd(src, 1, src + w, 1, dst, 1, m)
                vDSP_vadd(dst, 1, src + 2 * w, 1, dst, 1, m)
                vDSP_vadd(dst, 1, src + 3 * w, 1, dst, 1, m)
                vDSP_vadd(dst, 1, src + 4 * w, 1, dst, 1, m)
            }
        }
        return out
    }

    /// Orientation and descriptor of points of one image (pixels, rounded); nil within `margin` of the border.
    public static func describe(_ img: GrayImage, _ points: [(x: Float, y: Float)]) -> [(desc: Descriptor256, angle: Float)?] {
        let smooth = smoothed(img)
        return describe(img, smooth: smooth, points)
    }

    static func describe(_ img: GrayImage, smooth: [Float], _ points: [(x: Float, y: Float)]) -> [(desc: Descriptor256, angle: Float)?] {
        let w = img.width, h = img.height, m = margin
        return img.data.withUnsafeBufferPointer { s in
            smooth.withUnsafeBufferPointer { sm in
                points.map { p -> (desc: Descriptor256, angle: Float)? in
                    guard p.x.isFinite, p.y.isFinite else { return nil }
                    let x = Int(p.x.rounded()), y = Int(p.y.rounded())
                    guard x >= m, y >= m, x < w - m, y < h - m else { return nil }
                    let a = orientation(s.baseAddress!, w, x, y)
                    return (describe(sm.baseAddress!, w, x, y, a), a)
                }
            }
        }
    }
}

// MARK: - Corners on a pyramid

public enum FastCorners {
    /// The circle of 16 pixels at radius 3, clockwise from the top.
    static let circle: [(Int, Int)] = [(0, -3), (1, -3), (2, -2), (3, -1), (3, 0), (3, 1), (2, 2), (1, 3),
                                       (0, 3), (-1, 3), (-2, 2), (-3, 1), (-3, 0), (-3, -1), (-2, -2), (-1, -3)]

    /// Whether 9 neighbouring bits of a 16 bit ring are set.
    @inline(__always)
    static func nineInARow(_ m: UInt32) -> Bool {
        let r = m | (m << 16)
        var a = r
        for i in 1..<9 { a &= r >> UInt32(i) }
        return a & 0xFFFF != 0
    }

    /// For every 16 bit ring: whether it has 9 neighbouring bits set.
    static let arcs: [Bool] = (0..<65536).map { nineInARow(UInt32($0)) }

    /// Corners by the segment test (FAST-9) at least `margin` from the border, each with its
    /// score V (sum of the differences beyond the threshold over the arc's side), after 3 x 3
    /// non-maximum suppression.
    public static func detect(_ img: GrayImage, threshold t: Float, margin: Int) -> [(x: Int, y: Int, score: Float)] {
        let w = img.width, h = img.height
        guard w > 2 * margin, h > 2 * margin, margin >= 3 else { return [] }
        var score = [Float](repeating: 0, count: w * h)
        var found = [Int32](repeating: 0, count: w * h)   // corners before the suppression, in reading order
        var count = 0
        let off = circle.map { $0.1 * w + $0.0 }
        img.data.withUnsafeBufferPointer { sb in
            found.withUnsafeMutableBufferPointer { fb in
            score.withUnsafeMutableBufferPointer { scb in
                off.withUnsafeBufferPointer { ob in arcs.withUnsafeBufferPointer { arc in
                    let o = ob.baseAddress!, sc = scb.baseAddress!
                    let o0 = o[0], o4 = o[4], o8 = o[8], o12 = o[12]
                    let o1 = o[1], o2 = o[2], o3 = o[3], o5 = o[5], o6 = o[6], o7 = o[7]
                    let o9 = o[9], o10 = o[10], o11 = o[11], o13 = o[13], o14 = o[14], o15 = o[15]
                    // The full test at one pixel: its score, 0 if it is no corner.
                    @inline(__always) func test(_ p: UnsafePointer<Float>) -> Float {
                        let c = p[0], hi = c + t, lo = c - t
                        // An arc of 9 of the 16 holds one of pixels 0 and 8, and one of 4 and 12.
                        let a = p[o0], e = p[o8], b = p[o4], f = p[o12]
                        let bright = (a > hi || e > hi) && (b > hi || f > hi)
                        let dark = (a < lo || e < lo) && (b < lo || f < lo)
                        if !bright && !dark { return 0 }
                        // The ring's brighter and darker pixels as bits; the score only where the test holds.
                        var mb = 0, md = 0
                        if bright {
                            mb = (p[o0] > hi ? 1 : 0) | (p[o1] > hi ? 2 : 0) | (p[o2] > hi ? 4 : 0) | (p[o3] > hi ? 8 : 0)
                            mb |= (p[o4] > hi ? 16 : 0) | (p[o5] > hi ? 32 : 0) | (p[o6] > hi ? 64 : 0) | (p[o7] > hi ? 128 : 0)
                            mb |= (p[o8] > hi ? 256 : 0) | (p[o9] > hi ? 512 : 0) | (p[o10] > hi ? 1024 : 0) | (p[o11] > hi ? 2048 : 0)
                            mb |= (p[o12] > hi ? 4096 : 0) | (p[o13] > hi ? 8192 : 0) | (p[o14] > hi ? 16384 : 0) | (p[o15] > hi ? 32768 : 0)
                        }
                        if dark {
                            md = (p[o0] < lo ? 1 : 0) | (p[o1] < lo ? 2 : 0) | (p[o2] < lo ? 4 : 0) | (p[o3] < lo ? 8 : 0)
                            md |= (p[o4] < lo ? 16 : 0) | (p[o5] < lo ? 32 : 0) | (p[o6] < lo ? 64 : 0) | (p[o7] < lo ? 128 : 0)
                            md |= (p[o8] < lo ? 256 : 0) | (p[o9] < lo ? 512 : 0) | (p[o10] < lo ? 1024 : 0) | (p[o11] < lo ? 2048 : 0)
                            md |= (p[o12] < lo ? 4096 : 0) | (p[o13] < lo ? 8192 : 0) | (p[o14] < lo ? 16384 : 0) | (p[o15] < lo ? 32768 : 0)
                        }
                        let isB = arc[mb], isD = arc[md]
                        if !isB && !isD { return 0 }
                        var v: Float = 0
                        for k in 0..<16 {
                            let q = p[o[k]]
                            if isB && q > hi { v += q - hi }
                        }
                        if isD {
                            var vd: Float = 0
                            for k in 0..<16 { let q = p[o[k]]; if q < lo { vd += lo - q } }
                            v = max(v, vd)
                        }
                        return v
                    }
                    for y in margin..<(h - margin) {
                        let row = sb.baseAddress! + y * w
                        var x = margin
                        let end = w - margin
                        while x < end {
                            let n = min(8, end - x)
                            var lanes: UInt32 = 0xFF
                            if n == 8 {
                                // The first test on 8 pixels at once.
                                @inline(__always) func at(_ o: Int) -> SIMD8<Float> { UnsafeRawPointer(row + x + o).loadUnaligned(as: SIMD8<Float>.self) }
                                let c = at(0), hi = c + t, lo = c - t
                                let a = at(o0), e = at(o8), b = at(o4), f = at(o12)
                                let bright = (a .> hi .| e .> hi) .& (b .> hi .| f .> hi)
                                let dark = (a .< lo .| e .< lo) .& (b .< lo .| f .< lo)
                                var either = bright .| dark
                                if !any(either) { x += 8; continue }
                                // So does it hold one of 2 and 10, and one of 6 and 14.
                                let a2 = at(o2), e2 = at(o10), b2 = at(o6), f2 = at(o14)
                                let bright2 = bright .& (a2 .> hi .| e2 .> hi) .& (b2 .> hi .| f2 .> hi)
                                let dark2 = dark .& (a2 .< lo .| e2 .< lo) .& (b2 .< lo .| f2 .< lo)
                                either = bright2 .| dark2
                                if !any(either) { x += 8; continue }
                                lanes = 0
                                for j in 0..<8 where either[j] { lanes |= 1 << UInt32(j) }
                            }
                            for j in 0..<n where lanes & (1 << UInt32(j)) != 0 {
                                let v = test(row + x + j)
                                if v > 0 { let i = y * w + x + j; sc[i] = v; fb[count] = Int32(i); count += 1 }
                            }
                            x += n
                        }
                    }
                } }
            }
            }
        }
        var out: [(x: Int, y: Int, score: Float)] = []
        score.withUnsafeBufferPointer { sc in
            for i in found.prefix(count).map({ Int($0) }) {
                let v = sc[i]
                // Ties go to the first in reading order.
                if v < sc[i - w - 1] || v < sc[i - w] || v < sc[i - w + 1] || v < sc[i - 1]
                    || v <= sc[i + 1] || v <= sc[i + w - 1] || v <= sc[i + w] || v <= sc[i + w + 1] { continue }
                out.append((i % w, i / w, v))
            }
        }
        return out
    }

    /// Harris measure det - k trace^2 of the gradients in a 7 x 7 window.
    @inline(__always)
    static func harris(_ s: UnsafePointer<Float>, _ w: Int, _ x: Int, _ y: Int, _ k: Float) -> Float {
        var a: Float = 0, b: Float = 0, c: Float = 0
        for dy in -3...3 {
            let row = s + (y + dy) * w + x
            for dx in -3...3 {
                let gx = row[dx + 1] - row[dx - 1], gy = row[dx + w] - row[dx - w]
                a += gx * gx; b += gy * gy; c += gx * gy
            }
        }
        return (a * b - c * c) - k * (a + b) * (a + b)
    }
}

/// The picture and smaller copies of it, each `factor` smaller (centres of the pixels kept in place).
public struct FeaturePyramid {
    public var levels: [GrayImage]
    public var scale: [Float]          // pixels of level 0 per pixel of each level, nominal: factor^l

    public init(_ base: GrayImage, levels count: Int, factor: Float) {
        var levels = [base]
        var scale: [Float] = [1]
        for l in 1..<max(count, 1) {
            let s = powf(factor, Float(l))
            let w = Int((Float(base.width) / s).rounded()), h = Int((Float(base.height) / s).rounded())
            if w < 2 * SteeredBrief.margin + 2 || h < 2 * SteeredBrief.margin + 2 { break }
            levels.append(FeaturePyramid.resized(levels[l - 1], width: w, height: h))
            scale.append(s)
        }
        self.levels = levels
        self.scale = scale
    }

    /// Bilinear, pixel centres aligned: every output row from two input rows (vDSP).
    static func resized(_ src: GrayImage, width w: Int, height h: Int) -> GrayImage {
        var out = GrayImage(width: w, height: h)
        let sw = src.width, sh = src.height
        let sx = Float(sw) / Float(w), sy = Float(sh) / Float(h)
        let xs = (0..<w).map { min(max((Float($0) + 0.5) * sx - 0.5, 0), Float(sw - 1) - 1e-3) }
        var upper = [Float](repeating: 0, count: w), lower = upper
        src.data.withUnsafeBufferPointer { s in
            out.data.withUnsafeMutableBufferPointer { o in
                for y in 0..<h {
                    let fy = min(max((Float(y) + 0.5) * sy - 0.5, 0), Float(sh - 1) - 1e-3)
                    let y0 = Int(fy)
                    var ay = fy - Float(y0)
                    vDSP_vlint(s.baseAddress! + y0 * sw, xs, 1, &upper, 1, vDSP_Length(w), vDSP_Length(sw))
                    vDSP_vlint(s.baseAddress! + (y0 + 1) * sw, xs, 1, &lower, 1, vDSP_Length(w), vDSP_Length(sw))
                    vDSP_vintb(upper, 1, lower, 1, &ay, o.baseAddress! + y * w, 1, vDSP_Length(w))
                }
            }
        }
        return out
    }

    /// Pixel of level 0 of a pixel of level l.
    public func toBase(_ l: Int, _ x: Float, _ y: Float) -> (x: Float, y: Float) {
        let sx = Float(levels[0].width) / Float(levels[l].width), sy = Float(levels[0].height) / Float(levels[l].height)
        return ((x + 0.5) * sx - 0.5, (y + 0.5) * sy - 0.5)
    }
}

/// The features of one picture: descriptors at the given points (level 0) and new corners on all levels.
public func extractKeyframeFeatures(_ image: GrayImage, points: [(x: Float, y: Float)], config cfg: KeyframeFeatureConfig)
    -> (points: [(desc: Descriptor256, angle: Float)?], corners: [(x: Float, y: Float, level: Int, angle: Float, response: Float, desc: Descriptor256)]) {
    let pyramid = FeaturePyramid(image, levels: cfg.levels, factor: cfg.scaleFactor)
    let L = pyramid.levels.count
    // Corners per level in proportion to its area.
    var share = (0..<L).map { 1 / (pyramid.scale[$0] * pyramid.scale[$0]) }
    let total = share.reduce(0, +)
    share = share.map { $0 / total }
    var pointsOut: [(desc: Descriptor256, angle: Float)?] = []
    var corners: [(x: Float, y: Float, level: Int, angle: Float, response: Float, desc: Descriptor256)] = []
    let m = SteeredBrief.margin
    for l in 0..<L {
        let img = pyramid.levels[l]
        let w = img.width, h = img.height
        let smooth = SteeredBrief.smoothed(img)
        if l == 0 { pointsOut = SteeredBrief.describe(img, smooth: smooth, points) }
        let quota = Int((Float(cfg.corners) * share[l]).rounded())
        if quota == 0 { continue }
        let fast = FastCorners.detect(img, threshold: cfg.fastThreshold, margin: m)
        // The strongest by the segment score in every cell, then the best of those by Harris.
        let cw = (w + cfg.cellPx - 1) / cfg.cellPx, ch = (h + cfg.cellPx - 1) / cfg.cellPx
        var best = [Int](repeating: -1, count: cw * ch)
        for (j, c) in fast.enumerated() {
            let cell = (c.y / cfg.cellPx) * cw + c.x / cfg.cellPx
            if best[cell] < 0 || fast[best[cell]].score < c.score { best[cell] = j }
        }
        var ranked: [(response: Float, j: Int)] = []
        img.data.withUnsafeBufferPointer { s in
            for j in best where j >= 0 {
                ranked.append((FastCorners.harris(s.baseAddress!, w, fast[j].x, fast[j].y, cfg.harrisK), j))
            }
        }
        // Ties by position, so that the order never depends on anything else.
        ranked.sort { $0.response != $1.response ? $0.response > $1.response : $0.j < $1.j }
        img.data.withUnsafeBufferPointer { s in
            smooth.withUnsafeBufferPointer { sm in
                for (response, j) in ranked.prefix(quota) {
                    let c = fast[j]
                    let a = SteeredBrief.orientation(s.baseAddress!, w, c.x, c.y)
                    let d = SteeredBrief.describe(sm.baseAddress!, w, c.x, c.y, a)
                    let b = pyramid.toBase(l, Float(c.x), Float(c.y))
                    corners.append((b.x, b.y, l, a, response, d))
                }
            }
        }
        _ = h
    }
    return (pointsOut, corners)
}

// MARK: - Choosing and describing keyframes while the video is read

/// Chooses keyframes among the tracked frames and describes them (`KeyframeFeatureConfig`).
/// In the pass the odometry runs only after the whole video was read, so its own keyframes are
/// not known while the pictures are; this rule is of the same kind (gap, shared tracks, view).
public final class KeyframeDescriber {
    public let cfg: KeyframeFeatureConfig
    public private(set) var keyframes: [FeatureKeyframe] = []
    public private(set) var describeSeconds = 0.0   // describing, all keyframes
    public private(set) var ruleSeconds = 0.0       // choosing, all frames
    public private(set) var frames = 0
    private var lastFrame = -1
    private var lastRays: [Int32: SIMD3<Float>] = [:]

    public init(config: KeyframeFeatureConfig) { cfg = config }

    /// Whether frame `frame` with these tracks is a keyframe.
    public func due(frame: Int, ids: [Int32], rays: [SIMD3<Float>]) -> Bool {
        if ids.count < cfg.minTracks { return false }
        if lastFrame < 0 || frame - lastFrame >= cfg.maxGap { return true }
        var shared = 0
        var turned: [Float] = []
        turned.reserveCapacity(ids.count)
        for (i, id) in ids.enumerated() {
            guard let r = lastRays[id] else { continue }
            shared += 1
            turned.append(simd_length(simd_cross(r, rays[i])))
        }
        if Double(shared) < cfg.minShared * Double(lastRays.count) { return true }
        if turned.isEmpty { return true }
        turned.sort()
        return Double(asin(min(turned[turned.count / 2], 1))) * 180 / .pi > cfg.viewDeg
    }

    /// One tracked frame. `image(F)`: the frame averaged in blocks of F (nil: only the working
    /// image is there); `working`: the working image, made with `factor`; `sampled`: the reader's
    /// `sampleShift` for a factor; `points`: the tracks in working pixels; `ray`: unit camera ray
    /// of a working pixel. `height`: the frame's rows.
    public func take(frame: Int, height: Int, working: GrayImage, factor: Int, image: ((Int) -> GrayImage)?,
                     ids: [Int32], points: [(x: Float, y: Float)], rays: [SIMD3<Float>],
                     ray: (Float, Float) -> SIMD3<Float>) {
        frames += 1
        let tic = Date()
        let isKey = due(frame: frame, ids: ids, rays: rays)
        ruleSeconds += Date().timeIntervalSince(tic)
        guard isKey else { return }
        let start = Date()
        lastFrame = frame
        lastRays = Dictionary(zip(ids, rays), uniquingKeysWith: { a, _ in a })
        // The finer picture: blocks of F pixels of the frame.
        var F = max(1, height / max(cfg.detailRows, 1))
        var detail = working
        if F != factor, let made = image?(F) { detail = made } else { F = factor }
        let sw = GrayImage.sampleShift(factor: factor), sd = GrayImage.sampleShift(factor: F)
        // working pixel -> frame pixel -> detail pixel, and back.
        let toDetail = { (x: Float) -> Float in ((x + 0.5) * Float(factor) - 0.5 + sw + 0.5 - sd) / Float(F) - 0.5 }
        let toWorking = { (u: Float) -> Float in ((u + 0.5) * Float(F) - 0.5 + sd + 0.5 - sw) / Float(factor) - 0.5 }
        let found = extractKeyframeFeatures(detail, points: points.map { (toDetail($0.x), toDetail($0.y)) }, config: cfg)
        var kf = FeatureKeyframe(frame: frame, width: detail.width, rows: detail.height)
        for (i, d) in found.points.enumerated() {
            guard let d = d else { continue }
            kf.trackIDs.append(ids[i]); kf.trackRays.append(rays[i]); kf.trackDesc.append(d.desc); kf.trackAngle.append(d.angle)
        }
        kf.corners = found.corners.map { c in
            KeyframeCorner(x: c.x, y: c.y, level: UInt8(c.level), angle: c.angle, response: c.response, desc: c.desc,
                           ray: ray(toWorking(c.x), toWorking(c.y)))
        }
        kf.seconds = Date().timeIntervalSince(start)
        describeSeconds += kf.seconds
        keyframes.append(kf)
    }
}

// MARK: - Per map point

/// What a track with a place in the map carries for being found again (Mur-Artal et al. 2015, III-C).
public struct LandmarkFeature {
    public var id: Int
    public var descriptor: Descriptor256    // the observation with the least median distance to the others
    public var viewDirection: V3            // unit, world: mean of the directions from the cameras to the point
    public var minDistance: Double          // range of distances (odometry units) it should be found at
    public var maxDistance: Double
    public var keyframes: [Int]             // keyframes (lane frame numbers) that saw and described it
    public var level: Int                   // pyramid level of the representative observation

    /// Pyramid level to look for it on at distance `d`: the level at which its patch has the
    /// size it had when it was described.
    public func predictedLevel(distance d: Double, levels: Int, scaleFactor: Float) -> Int {
        guard d > 0 else { return 0 }
        let l = Int((log(maxDistance / d) / log(Double(scaleFactor))).rounded(.up))
        return min(max(l, 0), levels - 1)
    }
}

/// The keyframes' features and their map points, after the odometry.
public struct KeyframeFeatureMap {
    public var keyframes: [FeatureKeyframe]
    public var landmarks: [LandmarkFeature]
    public var log: [String]
}

/// Per map point (`points`: track id -> place) the summary over the keyframes that saw it and
/// were located (`posed`), with the cameras at `R`, `p` (world <- camera, same frame numbers).
public func summariseLandmarks(_ keyframes: [FeatureKeyframe], R: [Rot], p: [V3], posed: [Bool], points: [Int: V3],
                               config cfg: KeyframeFeatureConfig) -> [LandmarkFeature] {
    var seen: [Int: [(frame: Int, desc: Descriptor256, distance: Double, dir: V3)]] = [:]
    for kf in keyframes where kf.frame < p.count && posed[kf.frame] {
        let c = p[kf.frame]
        for (i, id32) in kf.trackIDs.enumerated() {
            let id = Int(id32)
            guard let X = points[id] else { continue }
            let v = X - c, d = simd_length(v)
            if d <= 0 { continue }
            seen[id, default: []].append((kf.frame, kf.trackDesc[i], d, v / d))
        }
    }
    let L = max(cfg.levels, 1)
    let span = pow(Double(cfg.scaleFactor), Double(L - 1))
    return seen.keys.sorted().map { id in
        let obs = seen[id]!
        // Representative: least median Hamming distance to the other observations (ties: the first).
        var bestIndex = 0, bestMedian = Int.max
        if obs.count > 2 {
            for i in obs.indices {
                var d = obs.indices.filter { $0 != i }.map { Brief.distance(obs[i].desc, obs[$0].desc) }
                d.sort()
                let m = d[(d.count - 1) / 2]
                if m < bestMedian { bestMedian = m; bestIndex = i }
            }
        }
        var mean = V3(0, 0, 0)
        for o in obs { mean += o.dir }
        let n = simd_length(mean)
        // Track descriptors are made on level 0: farthest at the representative's distance, and
        // found down to (1 / factor)^(levels - 1) of it on the coarser levels.
        let level = 0
        let dmax = obs[bestIndex].distance * pow(Double(cfg.scaleFactor), Double(level))
        return LandmarkFeature(id: id, descriptor: obs[bestIndex].desc, viewDirection: n > 0 ? mean / n : obs[0].dir,
                               minDistance: dmax / span, maxDistance: dmax, keyframes: obs.map { $0.frame }, level: level)
    }
}

/// The map of the keyframes after the odometry, with lines for the pass's log.
public func keyframeFeatureMap(_ describer: KeyframeDescriber, odometry res: OdometryResult) -> KeyframeFeatureMap {
    let points = Dictionary(zip(res.pointIDs, res.points), uniquingKeysWith: { a, _ in a })
    let landmarks = summariseLandmarks(describer.keyframes, R: res.R, p: res.p, posed: res.posed, points: points,
                                       config: describer.cfg)
    let kfs = describer.keyframes
    let times = kfs.map { $0.seconds * 1000 }.sorted()
    let corners = kfs.map { Double($0.corners.count) }, tracks = kfs.map { Double($0.trackIDs.count) }
    let described = Set(kfs.map { $0.frame })
    let nearOdometry = res.keyframes.filter { k in (-2...2).contains { described.contains(k + $0) } }.count
    var log: [String] = []
    log.append(String(format: "keyframe features: %d keyframes of %d frames (%dx%d), %.0f tracks and %.0f corners each (median); describing median %.2f ms, largest %.2f ms per keyframe, choosing %.3f ms per frame",
                      kfs.count, describer.frames, kfs.first?.width ?? 0, kfs.first?.rows ?? 0, median(tracks), median(corners),
                      times.isEmpty ? 0 : times[times.count / 2], times.last ?? 0,
                      1000 * describer.ruleSeconds / Double(max(describer.frames, 1))))
    log.append(String(format: "keyframe features: %.2f ms per tracked frame on average; %d of the odometry's %d keyframes within 2 frames of one; %d map points with a descriptor, seen in median %.0f keyframes",
                      1000 * (describer.describeSeconds + describer.ruleSeconds) / Double(max(describer.frames, 1)),
                      nearOdometry, res.keyframes.count, landmarks.count, median(landmarks.map { Double($0.keyframes.count) })))
    return KeyframeFeatureMap(keyframes: kfs, landmarks: landmarks, log: log)
}
