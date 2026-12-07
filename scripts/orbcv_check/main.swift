//
//  main.swift (orbcv_check)
//  phonevio: checks OrbSlamSwift/OrbCV.swift against OpenCV
//
//  Compares the Swift versions of the four OpenCV operations of the ORB extractor (orbcvSwift_*)
//  with their orbcv_* twins of the ORBSLAM3 C module (OpenCV 4.10), bit for bit: on every pyramid
//  level the ORB extractor builds from the given frames (scale 1.2, 8 levels), on random images of
//  odd sizes, FAST at thresholds 7 and 20, and fastAtan2 on a dense grid; then edge cases (other
//  pyramid scale factors, enlarging, width sweeps for the vector-loop tails, flat and 0 / 255 images,
//  FAST thresholds 0...255 and ties, fastAtan2 with zeros, denormals, inf and NaN, bit for bit).
//  Then times both versions.
//  Exit code 0 only if everything is identical.
//
//  build:  scripts/orbcv_check/build.sh [--sim] <output file>   (see there; --sim: iOS simulator)
//  usage:  orbcv_check <png> [<png> ...]      (or: orbcv_check --list <file with one png path per line>)
//
import Foundation
import ImageIO
import CoreGraphics
import ORBSLAM3

// MARK: helpers

func gray(_ url: URL) -> (data: [UInt8], width: Int, height: Int)? {
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpace(name: CGColorSpace.genericGrayGamma2_2)!, bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? (buf, w, h) : nil
}

struct SplitMix { var s: UInt64
    mutating func next() -> UInt64 { s &+= 0x9E3779B97F4A7C15; var z = s; z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9; z = (z ^ (z >> 27)) &* 0x94D049BB133111EB; return z ^ (z >> 31) }
    mutating func int(_ n: Int) -> Int { Int(next() % UInt64(n)) }
}

/// An 8-bit image with a row stride that may be larger than the width.
struct Img { var w, h, stride: Int; var data: [UInt8] }

/// Random test images: noise, smooth blobs (so that FAST finds corners with ties), or flat with spikes.
func randomImage(_ w: Int, _ h: Int, _ rng: inout SplitMix, extraStride: Int = 0) -> Img {
    let stride = w + extraStride
    var d = [UInt8](repeating: 0, count: max(stride * h, 1))
    let kind = rng.int(4)
    for y in 0..<h {
        for x in 0..<w {
            let v: Int
            switch kind {
            case 0: v = rng.int(256)
            case 1: v = (x * 37 + y * 11) % 256 < 128 ? 30 + rng.int(8) : 200 + rng.int(8)
            case 2: v = rng.int(20) == 0 ? 255 : (rng.int(20) == 0 ? 0 : 128)
            default: v = ((x / 3 + y / 3) % 2 == 0) ? 255 : 0
            }
            d[y * stride + x] = UInt8(v)
        }
    }
    // the padding of each row gets noise, which must not be read
    if extraStride > 0 { for y in 0..<h { for x in w..<stride { d[y * stride + x] = UInt8(rng.int(256)) } } }
    return Img(w: w, h: h, stride: stride, data: d)
}

func crop(_ i: Img, _ x0: Int, _ y0: Int, _ w: Int, _ h: Int) -> Img {
    var d = [UInt8](repeating: 0, count: w * h)
    for y in 0..<h { for x in 0..<w { d[y * w + x] = i.data[(y0 + y) * i.stride + x0 + x] } }
    return Img(w: w, h: h, stride: w, data: d)
}

var failures = 0
func fail(_ s: String) { failures += 1; if failures <= 40 { print("  FAIL: \(s)") } }

// MARK: the four comparisons; each returns true if identical

func cmpResize(_ s: Img, _ dw: Int, _ dh: Int, _ label: String) -> Bool {
    let dstride = dw + 3
    var a = [UInt8](repeating: 0xAB, count: dstride * dh), b = a
    s.data.withUnsafeBufferPointer { p in
        orbcv_resize_linear(p.baseAddress, Int32(s.w), Int32(s.h), Int32(s.stride), &a, Int32(dw), Int32(dh), Int32(dstride))
        orbcvSwift_resize_linear(p.baseAddress!, Int32(s.w), Int32(s.h), Int32(s.stride), &b, Int32(dw), Int32(dh), Int32(dstride))
    }
    if a != b {
        var n = 0, first = ""
        for y in 0..<dh { for x in 0..<dw where a[y * dstride + x] != b[y * dstride + x] {
            if n == 0 { first = "(\(x),\(y)) cv \(a[y * dstride + x]) swift \(b[y * dstride + x])" }; n += 1 } }
        fail("resize \(label) \(s.w)x\(s.h) -> \(dw)x\(dh): \(n) pixels differ, first \(first)")
        return false
    }
    return true
}

func cmpBlur(_ s: Img, _ label: String) -> Bool {
    let dstride = s.w + 5
    var a = [UInt8](repeating: 0xAB, count: dstride * s.h), b = a
    s.data.withUnsafeBufferPointer { p in
        orbcv_gaussian_blur7(p.baseAddress, &a, Int32(s.w), Int32(s.h), Int32(s.stride), Int32(dstride))
        orbcvSwift_gaussian_blur7(p.baseAddress!, &b, Int32(s.w), Int32(s.h), Int32(s.stride), Int32(dstride))
    }
    if a != b {
        var n = 0, first = ""
        for y in 0..<s.h { for x in 0..<s.w where a[y * dstride + x] != b[y * dstride + x] {
            if n == 0 { first = "(\(x),\(y)) cv \(a[y * dstride + x]) swift \(b[y * dstride + x])" }; n += 1 } }
        fail("blur \(label) \(s.w)x\(s.h) stride \(s.stride): \(n) pixels differ, first \(first)")
        return false
    }
    return true
}

func fastCv(_ p: UnsafePointer<UInt8>, _ w: Int, _ h: Int, _ st: Int, _ t: Int) -> [Float] {
    let n = Int(orbcv_fast(p, Int32(w), Int32(h), Int32(st), Int32(t), nil, 0))
    var buf = [Float](repeating: 0, count: max(3 * n, 3))
    _ = orbcv_fast(p, Int32(w), Int32(h), Int32(st), Int32(t), &buf, Int32(n))
    return Array(buf[0..<(3 * n)])
}
func fastSwift(_ p: UnsafePointer<UInt8>, _ w: Int, _ h: Int, _ st: Int, _ t: Int) -> [Float] {
    let n = Int(orbcvSwift_fast(p, Int32(w), Int32(h), Int32(st), Int32(t), nil, 0))
    var buf = [Float](repeating: 0, count: max(3 * n, 3))
    let n2 = Int(orbcvSwift_fast(p, Int32(w), Int32(h), Int32(st), Int32(t), &buf, Int32(n)))
    if n2 != n { fail("fast: count differs between the two calls") }
    return Array(buf[0..<(3 * n)])
}
var fastKeypoints = 0
func cmpFast(_ s: Img, _ t: Int, _ label: String) -> Bool {
    let (a, b) = s.data.withUnsafeBufferPointer { p in (fastCv(p.baseAddress!, s.w, s.h, s.stride, t), fastSwift(p.baseAddress!, s.w, s.h, s.stride, t)) }
    fastKeypoints += a.count / 3
    if a.count != b.count || zip(a, b).contains(where: { $0.bitPattern != $1.bitPattern }) {
        var first = ""
        for i in 0..<(min(a.count, b.count) / 3) where a[3 * i] != b[3 * i] || a[3 * i + 1] != b[3 * i + 1] || a[3 * i + 2] != b[3 * i + 2] {
            first = "[\(i)] cv (\(a[3 * i]), \(a[3 * i + 1]), \(a[3 * i + 2])) swift (\(b[3 * i]), \(b[3 * i + 1]), \(b[3 * i + 2]))"; break
        }
        fail("fast \(label) \(s.w)x\(s.h) stride \(s.stride) t \(t): cv \(a.count / 3) swift \(b.count / 3) keypoints \(first)")
        return false
    }
    return true
}

// MARK: arguments

var paths: [String] = []
do {
    var a = Array(CommandLine.arguments.dropFirst())
    while !a.isEmpty {
        let s = a.removeFirst()
        if s == "--list", !a.isEmpty {
            let list = try! String(contentsOfFile: a.removeFirst(), encoding: .utf8)
            paths += list.split(separator: "\n").map(String.init).filter { !$0.isEmpty }
        } else { paths.append(s) }
    }
}
guard !paths.isEmpty else { print("usage: orbcv_check <png> [<png> ...] | --list <file>"); exit(1) }

print("resize flavour: \(orbcvSwiftResizeFlavour) (OpenCV's own code on iOS, with the Carotene HAL on macOS)")
var counts: [String: (cases: Int, same: Int)] = [:]
func count(_ k: String, _ ok: Bool) { var c = counts[k, default: (0, 0)]; c.cases += 1; if ok { c.same += 1 }; counts[k] = c }

// MARK: 1. frames and their ORB pyramids

let nLevels = 8
let scaleFactor: Float = 1.2
var scales: [Float] = [1]
for l in 1..<nLevels { scales.append(scales[l - 1] * scaleFactor) }
var frames: [Img] = []
print("== frames: pyramid (8 levels, 1.2), blur and FAST (7, 20) on every level, FAST also on cells with stride")
for path in paths {
    guard let g = gray(URL(fileURLWithPath: path)) else { fail("cannot load \(path)"); continue }
    let f = Img(w: g.width, h: g.height, stride: g.width, data: g.data)
    frames.append(f)
    var level = f
    for l in 0..<nLevels {
        if l > 0 {
            let w = Int((Float(f.w) * (1 / scales[l])).rounded(.toNearestOrEven))
            let h = Int((Float(f.h) * (1 / scales[l])).rounded(.toNearestOrEven))
            count("resize (pyramid levels)", cmpResize(level, w, h, "level \(l)"))
            var next = [UInt8](repeating: 0, count: w * h)
            level.data.withUnsafeBufferPointer { p in
                orbcv_resize_linear(p.baseAddress, Int32(level.w), Int32(level.h), Int32(level.stride), &next, Int32(w), Int32(h), Int32(w))
            }
            level = Img(w: w, h: h, stride: w, data: next)
        }
        count("blur (pyramid levels)", cmpBlur(level, "level \(l)"))
        for t in [7, 20] { count("fast (pyramid levels)", cmpFast(level, t, "level \(l)")) }
        // cells as the extractor cuts them: windows of about 30 + 6 px, inside the level, row stride = level width
        var rng = SplitMix(s: UInt64(l * 1000 + frames.count))
        for _ in 0..<12 where level.w > 12 && level.h > 12 {
            let cw = 7 + rng.int(min(40, level.w - 7)), ch = 7 + rng.int(min(40, level.h - 7))
            let x0 = rng.int(level.w - cw + 1), y0 = rng.int(level.h - ch + 1)
            var sub = level
            sub.data = Array(level.data[(y0 * level.stride + x0)...])
            sub.w = cw; sub.h = ch
            for t in [7, 20] { count("fast (cells with stride)", cmpFast(sub, t, "cell")) }
        }
    }
}

// MARK: 2. random images of odd sizes

print("== random images, 1x1 .. 50x50 and larger")
do {
    var rng = SplitMix(s: 2026)
    var sizes: [(Int, Int)] = []
    for w in 1...50 { for h in 1...50 { sizes.append((w, h)) } }
    sizes += [(641, 479), (640, 480), (479, 641), (1, 480), (480, 1), (2, 300), (300, 2), (7, 7), (8, 8), (16, 16), (17, 9),
              (533, 400), (444, 333), (370, 278), (309, 231), (257, 193), (214, 161), (179, 134), (1000, 3), (3, 1000)]
    for (w, h) in sizes {
        let img = randomImage(w, h, &rng, extraStride: rng.int(3) == 0 ? rng.int(9) : 0)
        count("blur (random sizes)", cmpBlur(img, "random"))
        for t in [7, 20] { count("fast (random sizes)", cmpFast(img, t, "random")) }
        // resize: the ORB step (1/1.2), a random size, and halving
        var targets: [(Int, Int)] = [(Int((Float(w) / 1.2).rounded(.toNearestOrEven)), Int((Float(h) / 1.2).rounded(.toNearestOrEven)))]
        targets.append((1 + rng.int(max(w, 2) * 2), 1 + rng.int(max(h, 2) * 2)))
        if w % 2 == 0 && h % 2 == 0 { targets.append((w / 2, h / 2)) }
        for (dw, dh) in targets where dw > 0 && dh > 0 { count("resize (random sizes)", cmpResize(img, dw, dh, "random")) }
    }
}

// MARK: 2b. edge cases (paths the cases above may miss)

/// Test images with given content: 0 random, 1 all equal (value v), 2 one-pixel checkerboard 0 / 255,
/// 3 small noise around v (many FAST ties), 4 0 / 255 blocks of 2 to 5 px, 5 random 0 / 255.
func patternImage(_ w: Int, _ h: Int, _ kind: Int, _ v: Int, _ rng: inout SplitMix, extraStride: Int = 0) -> Img {
    let stride = w + extraStride
    var d = [UInt8](repeating: 0, count: max(stride * h, 1))
    let bs = 2 + rng.int(4)
    for y in 0..<h {
        for x in 0..<stride {
            let p: Int
            if x >= w { p = rng.int(256) } else {
                switch kind {
                case 0: p = rng.int(256)
                case 1: p = v
                case 2: p = (x + y) % 2 == 0 ? 0 : 255
                case 3: p = min(255, max(0, v - 1 + rng.int(3)))
                case 4: p = ((x / bs + y / bs) % 2 == 0) ? 255 : 0
                default: p = rng.int(2) == 0 ? 0 : 255
                }
            }
            d[y * stride + x] = UInt8(p)
        }
    }
    return Img(w: w, h: h, stride: stride, data: d)
}

print("== edge cases: other scale factors, upscaling, width sweeps, flat images, thresholds 0 / 255, mixed axes")
do {
    var rng = SplitMix(s: 7177)
    // resize: ORB pyramids with other scale factors, on the frames (each level from the one before)
    for sf: Float in [1.05, 1.1, 1.15, 1.25, 1.3, 1.5, 1.75, 2.0, 2.5, 3.0] {
        for f in frames {
            var level = f
            var s: Float = 1
            for _ in 1..<8 {
                s *= sf
                let w = Int((Float(f.w) * (1 / s)).rounded(.toNearestOrEven)), h = Int((Float(f.h) * (1 / s)).rounded(.toNearestOrEven))
                if w < 1 || h < 1 { break }
                count("edge: resize, pyramids with other scale factors", cmpResize(level, w, h, "scale \(sf)"))
                var next = [UInt8](repeating: 0, count: w * h)
                level.data.withUnsafeBufferPointer { p in
                    orbcv_resize_linear(p.baseAddress, Int32(level.w), Int32(level.h), Int32(level.stride), &next, Int32(w), Int32(h), Int32(w))
                }
                level = Img(w: w, h: h, stride: w, data: next)
                if f.w == frames[0].w && sf == 2.0 { count("edge: blur, levels of scale 2", cmpBlur(level, "scale 2")) }
            }
        }
    }
    // resize: enlarging the frames and small crops of them, exact halving and near-halving
    if let f = frames.first {
        for (dw, dh) in [(768, 576), (641, 481), (1280, 960), (700, 480), (640, 600), (1000, 1000), (320, 240), (321, 240),
                         (320, 241), (639, 479), (213, 160), (160, 120), (80, 60), (8, 8), (7, 480), (640, 7), (16, 2000)] {
            count("edge: resize, frame enlarged / halved / odd", cmpResize(f, dw, dh, "frame"))
        }
        for (cw, ch, dw, dh) in [(37, 29, 640, 480), (9, 9, 333, 257), (8, 8, 64, 64), (16, 12, 33, 25), (8, 1, 100, 9), (1, 8, 9, 100),
                                 (20, 15, 21, 16), (300, 200, 301, 199), (300, 200, 299, 201), (64, 48, 32, 30), (64, 48, 30, 24),
                                 (100, 50, 110, 30), (100, 30, 60, 50), (100, 30, 30, 50), (100, 50, 100, 30), (100, 50, 83, 50),
                                 (17, 40, 9, 20), (16, 40, 8, 20), (15, 40, 8, 20), (33, 40, 16, 39), (32, 40, 16, 39), (31, 40, 16, 39)] {
            let c = crop(f, rng.int(f.w - cw + 1), rng.int(f.h - ch + 1), cw, ch)
            count("edge: resize, crops enlarged / mixed axes", cmpResize(c, dw, dh, "crop"))
        }
    }
    // resize: target widths 1...160 against many source widths (vector loop tails, Carotene's 8 / 16 px limits)
    for dw in 1...160 {
        var sws = [Int((Float(dw) * 1.2).rounded(.toNearestOrEven)), 2 * dw, 2 * dw + 1, 2 * dw - 1, max(1, dw / 2), dw + 1, 3 * dw,
                   Int((Float(dw) * 1.9).rounded(.toNearestOrEven)), max(1, dw - 1)]
        sws = Array(Set(sws.filter { $0 >= 1 && $0 <= 500 }))
        for sw in sws.sorted() {
            let sh = 1 + rng.int(24), dh = 1 + rng.int(24)
            let kind = [0, 1, 2, 5][rng.int(4)]
            let img = patternImage(sw, sh, kind, 255, &rng, extraStride: rng.int(2) == 0 ? rng.int(17) : 0)
            count("edge: resize, width sweep", cmpResize(img, dw, dh, "sweep k\(kind)"))
            if sh % 2 == 0 && sw == 2 * dw { count("edge: resize, width sweep", cmpResize(img, dw, sh / 2, "sweep half k\(kind)")) }
        }
    }
    // resize: flat and extreme images (all 255: weights that add to 2049, saturation of the vector part)
    for (w, h) in [(9, 9), (17, 13), (31, 8), (100, 37), (640, 480), (641, 479)] {
        for kind in [1, 2, 4, 5] {
            for v in (kind == 1 ? [0, 1, 254, 255] : [0]) {
                let img = patternImage(w, h, kind, v, &rng)
                for (dw, dh) in [(w * 5 / 6, h * 5 / 6), (w * 2, h * 2), (w + 3, h - 1), (max(1, w / 3), max(1, h / 3)), (w / 2, h / 2), (w * 7 / 4, h * 3 / 4)]
                    where dw > 0 && dh > 0 {
                    count("edge: resize, flat / 0-255 images", cmpResize(img, dw, dh, "pattern \(kind) v \(v)"))
                }
            }
        }
    }
    // blur: widths 1...200 at small heights and heights 1...200 at small widths, flat and 0 / 255 content
    for n in 1...200 {
        for m in [1, 2, 3, 4, 7, 8, 9] {
            let kind = [0, 1, 2, 4, 5][rng.int(5)]
            let v = [0, 255, 128][rng.int(3)]
            count("edge: blur, width / height sweep", cmpBlur(patternImage(n, m, kind, v, &rng, extraStride: rng.int(3) == 0 ? rng.int(9) : 0), "sweep"))
            count("edge: blur, width / height sweep", cmpBlur(patternImage(m, n, kind, v, &rng), "sweep"))
        }
    }
    for (w, h) in [(640, 480), (641, 479), (2000, 9), (9, 2000)] {
        for kind in [1, 2, 4, 5] { count("edge: blur, large flat / 0-255", cmpBlur(patternImage(w, h, kind, 255, &rng), "large k\(kind)")) }
    }
    // FAST: flat images (no corners), ties (noise of +-1 at threshold 0 and 1), 0 / 255 blocks, thresholds 0...255
    let thresholds = [0, 1, 2, 7, 20, 50, 127, 128, 200, 254, 255]
    for w in 7...140 {
        let h = 7 + rng.int(10)
        for kind in 0...5 {
            let v = [0, 1, 128, 254, 255][rng.int(5)]
            let img = patternImage(w, h, kind, v, &rng, extraStride: rng.int(3) == 0 ? rng.int(9) : 0)
            for t in [thresholds[rng.int(thresholds.count)], 0, 255] { count("edge: fast, width sweep x content x threshold", cmpFast(img, t, "sweep k\(kind) v\(v)")) }
        }
    }
    for (w, h) in [(640, 480), (641, 479), (2000, 9), (9, 2000), (35, 35), (36, 36), (37, 37)] {
        for kind in 0...5 {
            for v in [0, 128, 255] where kind == 1 || kind == 3 || v == 0 {
                let img = patternImage(w, h, kind, v, &rng)
                for t in thresholds { count("edge: fast, large / flat / ties, all thresholds", cmpFast(img, t, "k\(kind) v\(v)")) }
            }
        }
    }
    for f in frames.prefix(4) {
        for t in thresholds { count("edge: fast, frames at all thresholds", cmpFast(f, t, "frame")) }
    }
}

// MARK: 3. fastAtan2

print("== fastAtan2: integer grid -1500..1500 squared, scaled grids, random floats, special values")
do {
    var bad = 0, n = 0
    func check(_ y: Float, _ x: Float) {
        n += 1
        let a = orbcv_fast_atan2(y, x), b = orbcvSwift_fast_atan2(y, x)
        if a.bitPattern != b.bitPattern {
            bad += 1
            if bad <= 5 { print("  atan2(\(y), \(x)): cv \(a) swift \(b)") }
        }
    }
    for yi in -1500...1500 { for xi in -1500...1500 { check(Float(yi), Float(xi)) } }
    for s: Float in [1e-6, 1e-3, 0.37, 1e3, 1e6, 1e20] { for yi in -100...100 { for xi in -100...100 { check(Float(yi) * s, Float(xi) * s) } } }
    var rng = SplitMix(s: 99)
    for _ in 0..<2_000_000 { check(Float(bitPattern: UInt32(truncatingIfNeeded: rng.next())), Float(bitPattern: UInt32(truncatingIfNeeded: rng.next()))) }
    for _ in 0..<2_000_000 { check(Float(Double(Int64(bitPattern: rng.next())) / 9.2e18 * 3000), Float(Double(Int64(bitPattern: rng.next())) / 9.2e18 * 3000)) }
    let special: [Float] = [0, -0.0, .infinity, -.infinity, .nan, .leastNonzeroMagnitude, -.leastNonzeroMagnitude, .greatestFiniteMagnitude,
                            -.greatestFiniteMagnitude, .leastNormalMagnitude, 1, -1]
    for y in special { for x in special { check(y, x) } }
    // edge cases: grids where DBL_EPSILON in the divisor matters, denormals, the diagonal, one coordinate 0,
    // ORB moment sizes (integers up to a few million)
    for s: Float in [1e-10, 1e-14, 2.2e-16, 1e-16, 1e-18, 1e-30, 1e-38, .leastNonzeroMagnitude * 7] { for yi in -60...60 { for xi in -60...60 { check(Float(yi) * s, Float(xi) * s) } } }
    for e in -149...127 {
        let m = Float(sign: .plus, exponent: e, significand: 1)
        for f: Float in [1, 1.5, 0.75] {
            for (a, b) in [(m * f, m * f), (m * f, -m * f), (-m * f, m * f), (-m * f, -m * f), (m * f, 0), (0, m * f), (-m * f, 0), (0, -m * f),
                           (m * f, -0.0), (-0.0, m * f), (m * f, 1), (1, m * f), (m * f, .infinity), (.infinity, m * f), (m * f, .nan), (.nan, m * f)] {
                check(a, b)
            }
        }
    }
    for _ in 0..<2_000_000 { check(Float(rng.int(8_000_001) - 4_000_000), Float(rng.int(8_000_001) - 4_000_000)) }
    counts["fastAtan2"] = (n, n - bad)
    if bad > 0 { fail("fastAtan2: \(bad) of \(n) differ") }
    // NaN inputs: the NaN that comes out must have the same bits (sign and payload); ORB-SLAM3 never passes NaN.
    var nanN = 0, nanBad = 0
    let nans: [Float] = [.nan, -.nan, Float(bitPattern: 0x7FC0_1234), Float(bitPattern: 0xFFC0_0001), .signalingNaN]
    let others: [Float] = [0, -0.0, 1, -1, 1e-30, -1e30, .infinity, -.infinity] + nans
    for a in nans { for b in others {
        for (y, x) in [(a, b), (b, a)] {
            nanN += 1
            let p = orbcv_fast_atan2(y, x), q = orbcvSwift_fast_atan2(y, x)
            if p.bitPattern != q.bitPattern {
                nanBad += 1
                if nanBad <= 5 { print(String(format: "  NaN bits: atan2(%08x, %08x): cv %08x swift %08x", y.bitPattern, x.bitPattern, p.bitPattern, q.bitPattern)) }
            }
        }
    } }
    counts["fastAtan2, NaN inputs (bit pattern of the NaN)"] = (nanN, nanN - nanBad)
    if nanBad > 0 { fail("fastAtan2: \(nanBad) of \(nanN) NaN results differ in their bits") }
}

// MARK: 4. timings on the frames (median of the per-frame medians)

func medianNs(_ reps: Int, _ f: () -> Void) -> Double {
    var t: [Double] = []
    for _ in 0..<reps {
        let s = DispatchTime.now().uptimeNanoseconds
        f()
        t.append(Double(DispatchTime.now().uptimeNanoseconds - s))
    }
    return t.sorted()[reps / 2]
}
func median(_ v: [Double]) -> Double { v.isEmpty ? 0 : v.sorted()[v.count / 2] }
print("== timings (ms, median over frames of the median of 9 runs; one 640x480 frame)")
do {
    var tr: [String: ([Double], [Double])] = [:]
    func add(_ k: String, _ a: Double, _ b: Double) { var e = tr[k, default: ([], [])]; e.0.append(a / 1e6); e.1.append(b / 1e6); tr[k] = e }
    for f in frames {
        let w2 = Int((Float(f.w) / 1.2).rounded(.toNearestOrEven)), h2 = Int((Float(f.h) / 1.2).rounded(.toNearestOrEven))
        var out = [UInt8](repeating: 0, count: f.w * f.h)
        var kp = [Float](repeating: 0, count: 3 * 20000)
        f.data.withUnsafeBufferPointer { p in
            let s = p.baseAddress!
            add("resize 640x480 -> 533x400", medianNs(9) { orbcv_resize_linear(s, Int32(f.w), Int32(f.h), Int32(f.w), &out, Int32(w2), Int32(h2), Int32(w2)) },
                medianNs(9) { orbcvSwift_resize_linear(s, Int32(f.w), Int32(f.h), Int32(f.w), &out, Int32(w2), Int32(h2), Int32(w2)) })
            add("blur 640x480", medianNs(9) { orbcv_gaussian_blur7(s, &out, Int32(f.w), Int32(f.h), Int32(f.w), Int32(f.w)) },
                medianNs(9) { orbcvSwift_gaussian_blur7(s, &out, Int32(f.w), Int32(f.h), Int32(f.w), Int32(f.w)) })
            for t in [7, 20] {
                add("fast 640x480 t \(t)", medianNs(9) { _ = orbcv_fast(s, Int32(f.w), Int32(f.h), Int32(f.w), Int32(t), &kp, 20000) },
                    medianNs(9) { _ = orbcvSwift_fast(s, Int32(f.w), Int32(f.h), Int32(f.w), Int32(t), &kp, 20000) })
            }
            // FAST as the extractor calls it: 30 px cells (+ 6 px border) over the whole frame, threshold 20
            let cells = { (fn: (UnsafePointer<UInt8>, Int32, Int32, Int32, Int32, UnsafeMutablePointer<Float>, Int32) -> Int32) in
                var y = 0
                while y + 36 <= f.h { var x = 0; while x + 36 <= f.w { _ = fn(s + y * f.w + x, 36, 36, Int32(f.w), 20, &kp, 20000); x += 30 }; y += 30 }
            }
            add("fast, 36x36 cells over the frame, t 20", medianNs(9) { cells { orbcv_fast($0, $1, $2, $3, $4, $5, $6) } },
                medianNs(9) { cells { orbcvSwift_fast($0, $1, $2, $3, $4, $5, $6) } })
        }
        var sink: Float = 0
        add("fastAtan2 x 10000", medianNs(9) { for i in 0..<10000 { sink += orbcv_fast_atan2(Float(i % 201 - 100), Float(i / 201 - 25)) } },
            medianNs(9) { for i in 0..<10000 { sink += orbcvSwift_fast_atan2(Float(i % 201 - 100), Float(i / 201 - 25)) } })
        if sink == 1 { print("") }
    }
    for (k, v) in tr.sorted(by: { $0.key < $1.key }) {
        print(String(format: "  %-40@ opencv %8.3f   swift %8.3f   (x%.2f)", k as NSString, median(v.0), median(v.1), median(v.1) / max(median(v.0), 1e-9)))
    }
}

// MARK: summary

print("== summary")
for (k, c) in counts.sorted(by: { $0.key < $1.key }) {
    print("  \(k): \(c.same) of \(c.cases) identical\(c.same == c.cases ? "" : "  <-- DIFFERENT")")
}
print("  FAST keypoints compared: \(fastKeypoints)")
print(failures == 0 ? "ALL IDENTICAL" : "\(failures) FAILURE(S)")
exit(failures == 0 ? 0 : 1)
