//
//  OrbCV.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The four OpenCV operations that ORB-SLAM3's ORB extractor uses, in Swift, bit for bit equal to
//  OpenCV 4.10 as built for the C++ ORB-SLAM3 on the Mac and iOS: cv::FAST (TYPE_9_16, non-maximum suppression),
//  cv::resize (INTER_LINEAR, 8-bit grey), cv::GaussianBlur (7 x 7, sigma 2, BORDER_REFLECT_101,
//  8-bit) and cv::fastAtan2. Drop-in replacements for orbcv_fast, orbcv_resize_linear,
//  orbcv_gaussian_blur7 and orbcv_fast_atan2, the C functions the port called until 4 Dec 2026: same arguments, names
//  orbcvSwift_*.
//  Translates: features2d/src/fast.cpp (FAST_t<16>, NEON branch) and fast_score.cpp (makeOffsets,
//  cornerScore<16>); imgproc/src/resize.cpp (hal::resize, resizeGeneric_ with HResizeLinear and
//  VResizeLinear<uchar>, resizeAreaFast_ for exact halving); imgproc/src/smooth.dispatch.cpp
//  (getGaussianKernelBitExact, getGaussianKernelFixedPoint_ED) and smooth.simd.hpp
//  (fixedSmoothInvoker, GaussianBlurFixedPoint); core/src/mathfuncs_core.simd.hpp (atan_f32);
//  3rdparty/carotene/src/resize.cpp (resizeLinearOpenCV, downsample_bilinear_8uc1,
//  resizeLinearOpenCVchan<1>, resize_bilinear_rows) and carotene/hal/tegra_hal.hpp (TEGRA_RESIZE).
//  Changes: (1) cv::resize: the macOS build of OpenCV has the Carotene HAL (libtegra_hal), which
//  takes over INTER_LINEAR for 8-bit images of at least 8 px and computes slightly different
//  pixels; the iOS build has no Carotene. Both are here; orbcvSwiftResizeFlavour picks one and
//  defaults to the platform's (Carotene on macOS, OpenCV's own code elsewhere). (2) The blur is
//  computed as one exact integer 2-D sum (vertical pass first); OpenCV's fixed-point passes have
//  no rounding in between, so the result is the same. The 7-tap kernel {18, 34, 48, 56, 48, 34,
//  18} / 256 is the value getGaussianKernelFixedPoint_ED gives for sigma 2. (3) FAST follows the NEON
//  branch of FAST_t (16 pixels at once: quick test on 4 compass points, run counters, score with
//  8-lane min / max); the scalar rest of a row tests 9 contiguous pixels with a bit mask instead of
//  a run counter, which finds the same corners. (4) Floating point is done as the clang -O3
//  arm64 build does it: fused multiply-add where it fuses (fastAtan2's polynomial, the source
//  positions in resize). (5) Only what ORB-SLAM3 uses: one channel, the one blur, FAST 9_16;
//  thresholds 0...255 (OpenCV's NEON code would use threshold & 255 outside that range).
//  Speed (one thread; Apple M2 Pro, a 640 x 480 frame, fastest of many calls): GaussianBlur 0.068 ms
//  (first version 0.216 ms; OpenCV 0.14 ms, but on several cores), resize to 533 x 400 0.070 ms on
//  either path (first version 0.21 ms; OpenCV with Carotene 0.063 ms on several cores). What made
//  the difference: (a) the blur in 16-bit lanes, 16 pixels per step: half kernel, mirrored taps
//  added first, the rounding folded into the stored vertical sums, so that the result is the upper
//  half of the 32-bit sum (details at the function); (b) Swift's SIMD16 integer conversions are not
//  inlined (a call per vector), so 16-lane values are widened as two SIMD8 halves; (c) resize: the
//  tables are built once per size and cached (ResizePlan); the horizontal pass works on 16 source
//  rows at a time through a transposed band, so that its gather becomes vector loads (Swift has no
//  table lookup, tbl); 8 x 8 -> 16 bit multiply-adds with the weights split into 16 * high + low.
//  The generated code was checked in the assembly (umull / umlal, uzp1 / uzp2, usra, uqshrn,
//  sqxtun). Threads: both functions may run on several threads at once. Their buffers are per call;
//  the resize table cache is behind a lock and a table never changes once in the cache (checked with
//  scripts/orbcv_check/thread_check.swift under the thread sanitizer).
//
//  OpenCV: Apache 2 licence, Copyright (C) 2000-2022 Intel Corporation, Willow Garage, Itseez,
//  OpenCV Foundation and contributors. Carotene: 3-clause BSD licence, Copyright (C) 2014-2015
//  NVIDIA Corporation.
//

import Foundation
import simd

// MARK: - helpers

@inline(__always) private func load16(_ p: UnsafePointer<UInt8>) -> SIMD16<UInt8> {
    UnsafeRawPointer(p).loadUnaligned(as: SIMD16<UInt8>.self)
}
@inline(__always) private func load8(_ p: UnsafePointer<UInt8>) -> SIMD8<UInt8> {
    UnsafeRawPointer(p).loadUnaligned(as: SIMD8<UInt8>.self)
}
@inline(__always) private func load8(_ p: UnsafePointer<UInt16>) -> SIMD8<UInt16> {
    UnsafeRawPointer(p).loadUnaligned(as: SIMD8<UInt16>.self)
}
@inline(__always) private func load8(_ p: UnsafePointer<Int32>) -> SIMD8<Int32> {
    UnsafeRawPointer(p).loadUnaligned(as: SIMD8<Int32>.self)
}
@inline(__always) private func load8(_ p: UnsafePointer<Int16>) -> SIMD8<Int16> {
    UnsafeRawPointer(p).loadUnaligned(as: SIMD8<Int16>.self)
}

/// cv::borderInterpolate for BORDER_REFLECT_101 (gfedcb|abcdefgh|gfedcba).
@inline(__always) private func reflect101(_ p0: Int, _ len: Int) -> Int {
    if len == 1 { return 0 }
    var p = p0
    while p < 0 || p >= len { p = p < 0 ? -p : 2 * len - 2 - p }
    return p
}

// MARK: - cv::fastAtan2

private let atanP1: Float = Float(0.9997878412794807) * Float(180.0 / Double.pi)
private let atanP3: Float = Float(-0.3258083974640975) * Float(180.0 / Double.pi)
private let atanP5: Float = Float(0.1555786518463281) * Float(180.0 / Double.pi)
private let atanP7: Float = Float(-0.04432655554792128) * Float(180.0 / Double.pi)
private let atanEps: Float = Float(Double.ulpOfOne)

/// cv::fastAtan2: angle of (x, y) in degrees, [0, 360). The polynomial with fused multiply-add,
/// and 90 - p * c fused, as in OpenCV's arm64 build. The test is !(ax >= ay) as in OpenCV, so that a
/// NaN input takes the 90 - p * c branch and gives the same NaN (negative sign) as OpenCV.
@inline(__always)
func orbcvSwift_fast_atan2(_ y: Float, _ x: Float) -> Float {
    let ax = abs(x), ay = abs(y)
    var a: Float
    if !(ax >= ay) {
        let c = ax / (ay + atanEps)
        let c2 = c * c
        let p = atanP1.addingProduct(atanP3.addingProduct(atanP5.addingProduct(c2, atanP7), c2), c2)
        a = Float(90).addingProduct(-p, c)
    } else {
        let c = ay / (ax + atanEps)
        let c2 = c * c
        let p = atanP1.addingProduct(atanP3.addingProduct(atanP5.addingProduct(c2, atanP7), c2), c2)
        a = p * c
    }
    if x < 0 { a = 180 - a }
    if y < 0 { a = 360 - a }
    return a
}

// MARK: - cv::GaussianBlur 7 x 7, sigma 2, BORDER_REFLECT_101, 8-bit

/// UInt8 -> UInt16 for 16 lanes, done as two halves: Swift's SIMD16 conversion is not inlined (a
/// call per vector), the SIMD8 one is (ushll / ushll2, usually folded into uaddl / umull).
@inline(__always) private func widen(_ a: SIMD16<UInt8>) -> SIMD16<UInt16> {
    SIMD16(lowHalf: SIMD8<UInt16>(truncatingIfNeeded: a.lowHalf), highHalf: SIMD8<UInt16>(truncatingIfNeeded: a.highHalf))
}
@inline(__always) private func widen(_ a: SIMD8<UInt16>) -> SIMD8<UInt32> { SIMD8<UInt32>(truncatingIfNeeded: a) }

/// cv::GaussianBlur(src, dst, Size(7, 7), 2, 2, BORDER_REFLECT_101) on a whole 8-bit image
/// (OpenCV's bit-exact fixed-point path). src and dst may not overlap.
/// result = (sum over the 7 x 7 window of kx * ky * pixel + 2^15) >> 16, kernel 18 34 48 56 48 34 18;
/// a side of 1 px gets the kernel {256} (OpenCV sets ksize to 1 there).
/// How it stays exact while working in 16-bit lanes:
/// - All weights are even, so the vertical pass uses the half kernel 9 17 24 28 24 17 9 (sum 128):
///   V = sum ky / 2 * pixel <= 255 * 128 = 32640 fits 15 bits. It stores U = V + 64 (<= 32704).
/// - The horizontal pass adds the mirrored taps first: U[x - k] + U[x + k] <= 65408 still fits UInt16
///   (with OpenCV's full kernel V would be up to 65280 and the pair would not). Then 4 widening
///   multiply-adds (UInt16 x constant -> UInt32: umull / umlal) with 36 68 96 112 (4 x the half
///   kernel kx') give
///       S = sum 4 kx' U = 4 sum kx' V + 4 * 128 * 64 = (OpenCV's 2-D sum) + 2^15,
///   so OpenCV's (sum + 2^15) >> 16 is just the upper 16 bits of S: the odd 16-bit halves (uzp2),
///   no add and no shift. S <= 16744448 < 2^32.
/// 16 pixels per step, about 3x faster than 8 pixels in 32-bit lanes.
func orbcvSwift_gaussian_blur7(_ src: UnsafePointer<UInt8>, _ dst: UnsafeMutablePointer<UInt8>, _ width: Int32, _ height: Int32,
                               _ srcStride: Int32, _ dstStride: Int32) {
    let w = Int(width), h = Int(height), ss = Int(srcStride), ds = Int(dstStride)
    if w <= 0 || h <= 0 { return }
    if w == 1 && h == 1 { dst[0] = src[0]; return }
    // One row of vertical sums, with 3 reflected entries on each side. Allocated per call (one
    // malloc of about 1.3 kB for 640 px), so concurrent calls share nothing.
    let vb = UnsafeMutablePointer<UInt16>.allocate(capacity: w + 6)
    defer { vb.deallocate() }
    let v = vb + 3
    for y in 0..<h {
        // vertical pass: U = sum ky / 2 * pixel + 64 (<= 32704)
        if h == 1 {
            var x = 0
            while x + 16 <= w {
                UnsafeMutableRawPointer(v + x).storeBytes(of: widen(load16(src + x)) &<< 7 &+ 64, as: SIMD16<UInt16>.self)
                x += 16
            }
            while x < w { v[x] = UInt16(src[x]) << 7 + 64; x += 1 }
        } else {
            // the 7 source rows; inside the image no reflection is needed
            let r0, r1, r2, r3, r4, r5, r6: UnsafePointer<UInt8>
            if y >= 3 && y + 3 < h {
                r0 = src + (y - 3) * ss; r1 = r0 + ss; r2 = r1 + ss; r3 = r2 + ss; r4 = r3 + ss; r5 = r4 + ss; r6 = r5 + ss
            } else {
                r0 = src + reflect101(y - 3, h) * ss; r1 = src + reflect101(y - 2, h) * ss; r2 = src + reflect101(y - 1, h) * ss
                r3 = src + y * ss
                r4 = src + reflect101(y + 1, h) * ss; r5 = src + reflect101(y + 2, h) * ss; r6 = src + reflect101(y + 3, h) * ss
            }
            @inline(__always) func vsum16(_ x: Int) -> SIMD16<UInt16> {
                let a0 = widen(load16(r0 + x)) &+ widen(load16(r6 + x))
                let a1 = widen(load16(r1 + x)) &+ widen(load16(r5 + x))
                let a2 = widen(load16(r2 + x)) &+ widen(load16(r4 + x))
                let a3 = widen(load16(r3 + x))
                return a0 &* 9 &+ a1 &* 17 &+ a2 &* 24 &+ a3 &* 28 &+ 64
            }
            if w >= 16 {
                // 16 columns per step; the last step is moved back to end at w (it recomputes a few
                // columns with the same result) so there is no scalar rest
                var x = 0
                while true {
                    if x > w - 16 { x = w - 16 }
                    UnsafeMutableRawPointer(v + x).storeBytes(of: vsum16(x), as: SIMD16<UInt16>.self)
                    x += 16
                    if x >= w { break }
                }
            } else {
                for x in 0..<w {
                    let s = 9 * (UInt16(r0[x]) + UInt16(r6[x])) + 17 * (UInt16(r1[x]) + UInt16(r5[x]))
                    v[x] = s + 24 * (UInt16(r2[x]) + UInt16(r4[x])) + 28 * UInt16(r3[x]) + 64
                }
            }
        }
        let out = dst + y * ds
        if w == 1 {
            out[0] = UInt8(v[0] >> 7)      // kernel {256}: (2 * 256 V + 2^15) >> 16 = (V + 64) >> 7 = U >> 7
            continue
        }
        for k in 1...3 { v[-k] = v[reflect101(-k, w)]; v[w - 1 + k] = v[reflect101(w - 1 + k, w)] }
        // horizontal pass: mirrored taps added in 16 bit (<= 65408), then 4 widening multiply-adds
        // into 32 bit; the result is the upper 16 bits (<= 255), narrowed to 8 bit
        if w >= 16 {
            var x = 0
            while true {
                if x > w - 16 { x = w - 16 }
                let p = UnsafePointer(v + x)
                @inline(__always) func half(_ p: UnsafePointer<UInt16>) -> SIMD8<UInt16> {
                    let e0 = load8(p - 3) &+ load8(p + 3)
                    let e1 = load8(p - 2) &+ load8(p + 2)
                    let e2 = load8(p - 1) &+ load8(p + 1)
                    let s = widen(e0) &* 36 &+ widen(e1) &* 68 &+ widen(e2) &* 96 &+ widen(load8(p)) &* 112
                    return unsafeBitCast(s, to: SIMD16<UInt16>.self).oddHalf
                }
                let r = SIMD16(lowHalf: half(p), highHalf: half(p + 8))
                UnsafeMutableRawPointer(out + x).storeBytes(of: SIMD16<UInt8>(lowHalf: SIMD8<UInt8>(truncatingIfNeeded: r.lowHalf),
                                                                              highHalf: SIMD8<UInt8>(truncatingIfNeeded: r.highHalf)),
                                                        as: SIMD16<UInt8>.self)
                x += 16
                if x >= w { break }
            }
        } else {
            for x in 0..<w {
                let s = 9 * (UInt32(v[x - 3]) + UInt32(v[x + 3])) + 17 * (UInt32(v[x - 2]) + UInt32(v[x + 2]))
                    + 24 * (UInt32(v[x - 1]) + UInt32(v[x + 1])) + 28 * UInt32(v[x])
                out[x] = UInt8(s >> 14)    // (4 sum kx' U) >> 16
            }
        }
    }
}

// MARK: - cv::resize INTER_LINEAR, 8-bit grey

/// Which implementation of cv::resize to reproduce.
enum OrbCVResizeFlavour {
    /// OpenCV's own code (resize.cpp), as in the iOS build of OpenCV.
    case opencv
    /// With the Carotene HAL in front, as in the macOS (arm64) build of OpenCV.
    case carotene
}
#if os(macOS)
nonisolated(unsafe) var orbcvSwiftResizeFlavour: OrbCVResizeFlavour = .carotene
#else
nonisolated(unsafe) var orbcvSwiftResizeFlavour: OrbCVResizeFlavour = .opencv
#endif

/// cv::resize(src, dst, Size(dstWidth, dstHeight), 0, 0, INTER_LINEAR) for 8-bit grey.
func orbcvSwift_resize_linear(_ src: UnsafePointer<UInt8>, _ srcWidth: Int32, _ srcHeight: Int32, _ srcStride: Int32,
                              _ dst: UnsafeMutablePointer<UInt8>, _ dstWidth: Int32, _ dstHeight: Int32, _ dstStride: Int32) {
    let sw = Int(srcWidth), sh = Int(srcHeight), ss = Int(srcStride)
    let dw = Int(dstWidth), dh = Int(dstHeight), ds = Int(dstStride)
    if sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 { return }
    // cv::resize: same size is a copy
    if sw == dw && sh == dh {
        for y in 0..<dh { (dst + y * ds).update(from: src + y * ss, count: dw) }
        return
    }
    let invX = Double(dw) / Double(sw), invY = Double(dh) / Double(sh)
    // hal::resize: CALL_HAL(resize) first; Carotene takes 8-bit INTER_LINEAR if src width >= 8, dst >= 8 x 8
    if orbcvSwiftResizeFlavour == .carotene && sw >= 8 && dw >= 8 && dh >= 8 {
        let wr = Float(1.0 / invX), hr = Float(1.0 / invY)
        if wr <= 1 && hr <= 1 {
            caroteneResizeLinearChan1(src, sw, sh, ss, dst, dw, dh, ds, wr, hr)
        } else if wr <= 2 && hr <= 2 && sw >= 16 {
            let plan = resizePlan(.caroteneDownsample, sw, sh, dw, dh) { caroteneDownsamplePlan(sw, sh, dw, dh, wr, hr) }
            withExtendedLifetime(plan) { caroteneDownsampleBilinear(plan, src, ss, dst, ds) }
        } else {
            caroteneResizeLinearChan1(src, sw, sh, ss, dst, dw, dh, ds, wr, hr)
        }
        return
    }
    let scaleX = 1.0 / invX, scaleY = 1.0 / invY
    let iscaleX = Int(scaleX.rounded(.toNearestOrEven)), iscaleY = Int(scaleY.rounded(.toNearestOrEven))
    let areaFast = abs(scaleX - Double(iscaleX)) < Double.ulpOfOne && abs(scaleY - Double(iscaleY)) < Double.ulpOfOne
    if areaFast && iscaleX == 2 && iscaleY == 2 {
        // INTER_LINEAR at exactly half size is INTER_AREA (resizeAreaFast_): mean of 2 x 2, rounded
        for y in 0..<dh {
            let r0 = src + 2 * y * ss, r1 = r0 + ss
            let o = dst + y * ds
            for x in 0..<dw {
                let s = Int(r0[2 * x]) + Int(r0[2 * x + 1]) + Int(r1[2 * x]) + Int(r1[2 * x + 1])
                o[x] = UInt8((s + 2) >> 2)
            }
        }
        return
    }
    let plan = resizePlan(.opencv, sw, sh, dw, dh) { opencvResizePlan(sw, sh, dw, dh, scaleX, scaleY) }
    withExtendedLifetime(plan) { opencvResizeLinear(plan, src, ss, dst, ds) }
}

// The two downscaling paths (OpenCV's resizeGeneric_ and Carotene's downsample_bilinear_8uc1) both
// interpolate each source row horizontally first, into a row of 16-bit values, and then blend two
// such rows. The tables that say which source pixels and weights go into each output pixel depend
// only on the sizes, so they are computed once per (path, source size, target size) and kept: a
// ResizePlan. In the horizontal pass every output pixel is written as
//     d[x] = Int16(truncatingIfNeeded: (wA[x] * S[off[x]] + wB[x] * S[off[x] + 1]) >> 4)
// that is, as two NEIGHBOURING source pixels, read together with one 16-bit load. Both paths read
// neighbours (sx and sx + 1) everywhere except at the image borders, where both taps hit the same
// pixel or a pixel that does not exist (Carotene's table lookup gives 0 there); such a column gets
// its whole weight on one pixel of the pair, or weight 0, which gives the same integer. A column
// that does not fit this form (none for the sizes ORB-SLAM3 uses) goes to the list `fix` and is
// computed afterwards with the plain formula. The pixel pairs have to be gathered: Swift cannot
// express NEON's table lookup (tbl), a dynamic swizzle v[indices] compiles to 16 single-lane moves
// through the stack. So the usual path (resizeRows) transposes 16 source rows at a time, which turns
// the gather into loads of whole vectors; the plain row by row path (hpass) gathers with scalar
// 16-bit loads. Plans are built outside the lock, published through it, and never changed after.

private enum ResizePath: Int { case opencv, caroteneDownsample }

/// The tables of one resize, immutable once built (shared between threads through the cache).
private final class ResizePlan: @unchecked Sendable {
    let sw: Int, sh: Int, dw: Int, dh: Int
    /// columns: d[x] = (wA * S[off[x]] + wB * S[off[x] + 1]) >> 4 with the weights split as
    /// wA = 16 * wAh[x] + wAl[x] (same for wB): wAh + wBh <= 128, wAl, wBl <= 15, all >= 0
    let off: UnsafeMutablePointer<Int32>
    let wAh: UnsafeMutablePointer<UInt8>, wBh: UnsafeMutablePointer<UInt8>
    let wAl: UnsafeMutablePointer<UInt8>, wBl: UnsafeMutablePointer<UInt8>
    /// false: no column uses off and the weights (source 1 px wide); all are in `fix`
    let pairs: Bool
    /// columns that are computed with the plain formula: two taps (source index, -1 for a pixel
    /// value of 0; weight), d[x] = Int16(truncatingIfNeeded: (w0 * S[i0] + w1 * S[i1]) >> 4)
    var fix: [(x: Int, i0: Int, w0: Int32, i1: Int, w1: Int32)] = []
    /// rows: output row y blends horizontally interpolated source rows rowA[y] and rowB[y]
    /// with the weights yA[y], yB[y]
    let rowA: UnsafeMutablePointer<Int>, rowB: UnsafeMutablePointer<Int>
    let yA: UnsafeMutablePointer<Int32>, yB: UnsafeMutablePointer<Int32>
    /// the same as 8 x 16 bit, loaded as vectors (a broadcast scalar makes the compiler widen and
    /// multiply in 32 bit; a loaded vector gives smull / umull)
    let yAv: UnsafeMutablePointer<SIMD8<Int16>>, yBv: UnsafeMutablePointer<SIMD8<Int16>>
    /// OpenCV: the vertical pass saturates to 8 bit for x < vecEnd and truncates after (its vector
    /// part covers [0, vecEnd))
    var vecEnd = 0
    /// resizeRows may take its fast path (see there); set by finish()
    private(set) var bands = false

    init(_ sw: Int, _ sh: Int, _ dw: Int, _ dh: Int) {
        self.sw = sw; self.sh = sh; self.dw = dw; self.dh = dh
        off = .allocate(capacity: dw)
        wAh = .allocate(capacity: 4 * dw); wBh = wAh + dw; wAl = wBh + dw; wBl = wAl + dw
        rowA = .allocate(capacity: dh); rowB = .allocate(capacity: dh)
        yA = .allocate(capacity: dh); yB = .allocate(capacity: dh)
        yAv = .allocate(capacity: dh); yBv = .allocate(capacity: dh)
        pairs = sw >= 2
    }
    /// After the tables are filled: the banded fast path of resizeRows needs pairs, a source at least
    /// 16 and a target at least 8 px wide, nearly every source row used (sh <= 2 dh + 2), and rows
    /// that go down one at a time (rowA <= rowB <= rowA + 1, rowB never decreasing).
    func finish() {
        for y in 0..<dh {
            yAv[y] = SIMD8(repeating: Int16(truncatingIfNeeded: yA[y])); yBv[y] = SIMD8(repeating: Int16(truncatingIfNeeded: yB[y]))
        }
        var ok = pairs && sw >= 16 && dw >= 8 && sh <= 2 * dh + 2
        for y in 0..<dh where ok {
            ok = rowA[y] >= 0 && rowA[y] <= rowB[y] && rowB[y] <= rowA[y] + 1 && rowB[y] < sh && (y == 0 || rowB[y] >= rowB[y - 1])
        }
        bands = ok
    }
    deinit {
        off.deallocate(); wAh.deallocate()
        rowA.deallocate(); rowB.deallocate(); yA.deallocate(); yB.deallocate(); yAv.deallocate(); yBv.deallocate()
    }

    /// Column x = w0 * S[i0] + w1 * S[i1] (index -1: pixel value 0). Writes it as a neighbouring pair
    /// if it can (indices with weight 0 do not matter), else adds it to `fix`.
    func setColumn(_ x: Int, _ i0: Int, _ w0: Int32, _ i1: Int, _ w1: Int32) {
        var a = (i: i0, w: i0 < 0 ? 0 : w0), b = (i: i1, w: i1 < 0 ? 0 : w1)
        if a.w == 0 { a = b; b = (-1, 0) }
        if b.w == 0 { b = (-1, 0) }
        if b.w != 0 && b.i == a.i { a.w += b.w; b = (-1, 0) }
        var o = 0, wa: Int32 = 0, wb: Int32 = 0, ok = pairs
        if a.w == 0 {
            // no pixel: weights 0 on the pair (0, 1)
        } else if b.w == 0 {
            o = min(a.i, sw - 2)
            if a.i == o { wa = a.w } else { wb = a.w }
        } else if b.i == a.i + 1 {
            o = a.i; wa = a.w; wb = b.w
        } else if a.i == b.i + 1 {
            o = b.i; wa = b.w; wb = a.w
        } else {
            ok = false
        }
        // the split weights need wa, wb >= 0; wa + wb <= 2056 keeps the sums of hpass in range
        // (X <= 128 * 255, Y <= 30 * 255, X + Y >> 4 <= 2056 * 255 / 16 < 32768, so no truncation)
        if ok && wa >= 0 && wb >= 0 && wa + wb <= 2056 {
            off[x] = Int32(o)
            wAh[x] = UInt8(wa >> 4); wAl[x] = UInt8(wa & 15); wBh[x] = UInt8(wb >> 4); wBl[x] = UInt8(wb & 15)
        } else {
            off[x] = 0; wAh[x] = 0; wAl[x] = 0; wBh[x] = 0; wBl[x] = 0
            fix.append((x, i0, w0, i1, w1))
        }
    }

    /// The horizontal pass of one source row S into d (dw values); pbuf: scratch for dw UInt16.
    /// Two loops, so that the compiler keeps them apart: the first gathers the pixel pairs
    /// S[off[x]], S[off[x] + 1] with scalar 16-bit loads into pbuf (8 per 16-byte store). The second
    /// takes 8 pairs at a time, splits them into the 8 left and 8 right pixels (uzp1 / uzp2) and
    /// computes (wA p0 + wB p1) >> 4 = X + (Y >> 4) with X = wAh p0 + wBh p1 and Y = wAl p0 + wBl p1:
    /// that holds exactly because 16 X is a multiple of 16, and X <= 32640, Y <= 7650 both fit
    /// 16 bit, so all of it is 8 x 8 -> 16 bit multiply-adds (umull / umlal) and one shift-add (usra).
    @inline(__always) func hpass(_ S: UnsafePointer<UInt8>, _ d: UnsafeMutablePointer<Int16>, _ pbuf: UnsafeMutablePointer<UInt16>) {
        if pairs && dw >= 8 {
            @inline(__always) func pair(_ o: Int32) -> UInt64 {
                UInt64(UnsafeRawPointer(S + Int(o)).loadUnaligned(as: UInt16.self))
            }
            var o = UnsafePointer(off), q = UnsafeMutableRawPointer(pbuf)
            let oEnd = o + (dw & ~7)
            while o < oEnd {
                let lo = pair(o[0]) | pair(o[1]) << 16 | pair(o[2]) << 32 | pair(o[3]) << 48
                let hi = pair(o[4]) | pair(o[5]) << 16 | pair(o[6]) << 32 | pair(o[7]) << 48
                q.storeBytes(of: SIMD2<UInt64>(lo, hi), as: SIMD2<UInt64>.self)
                o += 8; q += 16
            }
            var x = dw & ~7
            while x < dw { pbuf[x] = UInt16(truncatingIfNeeded: pair(off[x])); x &+= 1 }
            // 8 columns per step; the last step is moved back to end at dw (same values again)
            x = 0
            while true {
                if x > dw &- 8 { x = dw &- 8 }
                let pr = UnsafeRawPointer(pbuf + x).loadUnaligned(as: SIMD16<UInt8>.self)
                let p0 = SIMD8<UInt16>(truncatingIfNeeded: pr.evenHalf), p1 = SIMD8<UInt16>(truncatingIfNeeded: pr.oddHalf)
                @inline(__always) func w(_ p: UnsafeMutablePointer<UInt8>) -> SIMD8<UInt16> {
                    SIMD8<UInt16>(truncatingIfNeeded: UnsafeRawPointer(p + x).loadUnaligned(as: SIMD8<UInt8>.self))
                }
                let X = p0 &* w(wAh) &+ p1 &* w(wBh)
                let Y = p0 &* w(wAl) &+ p1 &* w(wBl)
                UnsafeMutableRawPointer(d + x).storeBytes(of: X &+ (Y &>> 4), as: SIMD8<UInt16>.self)
                x &+= 8
                if x >= dw { break }
            }
        } else if pairs {
            for x in 0..<dw {
                let o = Int(off[x])
                let s = Int32(S[o]) * (16 * Int32(wAh[x]) + Int32(wAl[x])) + Int32(S[o + 1]) * (16 * Int32(wBh[x]) + Int32(wBl[x]))
                d[x] = Int16(truncatingIfNeeded: s >> 4)
            }
        }
        for f in fix {
            let p0 = f.i0 >= 0 ? Int32(S[f.i0]) : 0, p1 = f.i1 >= 0 ? Int32(S[f.i1]) : 0
            d[f.x] = Int16(truncatingIfNeeded: (p0 &* f.w0 &+ p1 &* f.w1) >> 4)
        }
    }
}

private struct ResizePlanKey: Hashable { let path: ResizePath, sw: Int, sh: Int, dw: Int, dh: Int }
private let resizePlanLock = NSLock()
nonisolated(unsafe) private var resizePlanCache: [ResizePlanKey: ResizePlan] = [:]

/// The plan for these sizes from the cache, or built (outside the lock) and added. The cache holds
/// at most 32 plans (an ORB pyramid needs 7) and is emptied when full; a plan that a caller still
/// uses stays alive through the caller's reference.
private func resizePlan(_ path: ResizePath, _ sw: Int, _ sh: Int, _ dw: Int, _ dh: Int,
                        _ build: () -> ResizePlan) -> ResizePlan {
    let key = ResizePlanKey(path: path, sw: sw, sh: sh, dw: dw, dh: dh)
    resizePlanLock.lock()
    let cached = resizePlanCache[key]
    resizePlanLock.unlock()
    if let cached { return cached }
    let plan = build()
    resizePlanLock.lock()
    if resizePlanCache.count >= 32 { resizePlanCache.removeAll() }
    resizePlanCache[key] = plan
    resizePlanLock.unlock()
    return plan
}

/// Both lanes of a pair of vectors, unzipped: (even elements of a ++ b, odd elements of a ++ b)
/// (uzp1 / uzp2). Four rounds over 16 vectors of 16 bytes (three over 8 vectors of 8 x 16 bit)
/// transpose the block: each round rotates the bits of the element index by one.
@inline(__always) private func uzp(_ a: SIMD16<UInt8>, _ b: SIMD16<UInt8>) -> (SIMD16<UInt8>, SIMD16<UInt8>) {
    let c = SIMD32<UInt8>(lowHalf: a, highHalf: b)
    return (c.evenHalf, c.oddHalf)
}
@inline(__always) private func uzp(_ a: SIMD8<UInt16>, _ b: SIMD8<UInt16>) -> (SIMD8<UInt16>, SIMD8<UInt16>) {
    let c = SIMD16<UInt16>(lowHalf: a, highHalf: b)
    return (c.evenHalf, c.oddHalf)
}

/// Runs the horizontal pass over the source rows that the output rows need and calls
/// body(dy, h0, h1) for every output row dy in order, h0 and h1 being the horizontal passes of the
/// source rows rowA[dy] and rowB[dy] (dw values each; valid during the call only).
///
/// Fast path (every source row needed, source and target at least 16 and 8 px wide): 16 source rows
/// at a time. The band is transposed in blocks of 16 x 16 bytes, so that source column c becomes
/// the 16 bytes T[16 c ..< 16 c + 16]; the two pixels of every output column are then two whole
/// vectors (16 rows at once) instead of 16 scalar loads, and the arithmetic is that of hpass with the
/// weights broadcast. The 16-bit result (16 rows per output column) is transposed back in blocks of
/// 8 x 8 into a ring of two bands of rows. Same integers as hpass, so the same output.
/// Else (sources much taller than the target, narrow images): hpass row by row, each source row
/// once, the last two kept.
@inline(__always) private func resizeRows(_ plan: ResizePlan, _ src: UnsafePointer<UInt8>, _ ss: Int,
                                          _ body: (Int, UnsafePointer<Int16>, UnsafePointer<Int16>) -> Void) {
    let sw = plan.sw, sh = plan.sh, dw = plan.dw, dh = plan.dh
    if !plan.bands {
        let rowBuf = UnsafeMutablePointer<Int16>.allocate(capacity: 2 * dw)
        let pbuf = UnsafeMutablePointer<UInt16>.allocate(capacity: dw)
        defer { rowBuf.deallocate(); pbuf.deallocate() }
        var rows = (rowBuf, rowBuf + dw)
        var prev = (-1, -1)
        for dy in 0..<dh {
            let sA = plan.rowA[dy], sB = plan.rowB[dy]
            if prev.0 != sA {
                if prev.1 == sA { swap(&rows.0, &rows.1); prev = (prev.1, prev.0) } else { plan.hpass(src + sA * ss, rows.0, pbuf); prev.0 = sA }
            }
            if prev.1 != sB { plan.hpass(src + sB * ss, rows.1, pbuf); prev.1 = sB }
            body(dy, rows.0, rows.1)
        }
        return
    }
    // T: the band transposed (sw x 16 bytes), HT: its horizontal pass (dw x 16 values),
    // ring: rows of the band before and of this band (2 x 16 x dw values). About 60 kB for 640 px.
    let T = UnsafeMutableRawPointer.allocate(byteCount: 16 * sw, alignment: 16)
    let HT = UnsafeMutableRawPointer.allocate(byteCount: 32 * dw, alignment: 16)
    let ring = UnsafeMutablePointer<Int16>.allocate(capacity: 32 * dw)
    defer { T.deallocate(); HT.deallocate(); ring.deallocate() }
    @inline(__always) func hrow(_ r: Int) -> UnsafePointer<Int16> { UnsafePointer(ring + ((r >> 4) & 1) * 16 * dw + (r & 15) * dw) }
    var dy = 0
    var r0 = 0
    while r0 < sh && dy < dh {
        // 1. transpose the 16 source rows r0 ... r0 + 15 (rows past the image repeat the last one;
        //    their results are never used); the last block of columns is moved back to end at sw
        @inline(__always) func row(_ i: Int) -> UnsafePointer<UInt8> { src + min(r0 + i, sh - 1) * ss }
        let p0 = row(0), p1 = row(1), p2 = row(2), p3 = row(3), p4 = row(4), p5 = row(5), p6 = row(6), p7 = row(7)
        let p8 = row(8), p9 = row(9), p10 = row(10), p11 = row(11), p12 = row(12), p13 = row(13), p14 = row(14), p15 = row(15)
        var c0 = 0
        while true {
            if c0 > sw - 16 { c0 = sw - 16 }
            var a0 = load16(p0 + c0), a1 = load16(p1 + c0), a2 = load16(p2 + c0), a3 = load16(p3 + c0)
            var a4 = load16(p4 + c0), a5 = load16(p5 + c0), a6 = load16(p6 + c0), a7 = load16(p7 + c0)
            var a8 = load16(p8 + c0), a9 = load16(p9 + c0), a10 = load16(p10 + c0), a11 = load16(p11 + c0)
            var a12 = load16(p12 + c0), a13 = load16(p13 + c0), a14 = load16(p14 + c0), a15 = load16(p15 + c0)
            for _ in 0..<4 {
                let (b0, b8) = uzp(a0, a1), (b1, b9) = uzp(a2, a3), (b2, b10) = uzp(a4, a5), (b3, b11) = uzp(a6, a7)
                let (b4, b12) = uzp(a8, a9), (b5, b13) = uzp(a10, a11), (b6, b14) = uzp(a12, a13), (b7, b15) = uzp(a14, a15)
                a0 = b0; a1 = b1; a2 = b2; a3 = b3; a4 = b4; a5 = b5; a6 = b6; a7 = b7
                a8 = b8; a9 = b9; a10 = b10; a11 = b11; a12 = b12; a13 = b13; a14 = b14; a15 = b15
            }
            let t = T + 16 * c0
            t.storeBytes(of: a0, toByteOffset: 0, as: SIMD16<UInt8>.self); t.storeBytes(of: a1, toByteOffset: 16, as: SIMD16<UInt8>.self)
            t.storeBytes(of: a2, toByteOffset: 32, as: SIMD16<UInt8>.self); t.storeBytes(of: a3, toByteOffset: 48, as: SIMD16<UInt8>.self)
            t.storeBytes(of: a4, toByteOffset: 64, as: SIMD16<UInt8>.self); t.storeBytes(of: a5, toByteOffset: 80, as: SIMD16<UInt8>.self)
            t.storeBytes(of: a6, toByteOffset: 96, as: SIMD16<UInt8>.self); t.storeBytes(of: a7, toByteOffset: 112, as: SIMD16<UInt8>.self)
            t.storeBytes(of: a8, toByteOffset: 128, as: SIMD16<UInt8>.self); t.storeBytes(of: a9, toByteOffset: 144, as: SIMD16<UInt8>.self)
            t.storeBytes(of: a10, toByteOffset: 160, as: SIMD16<UInt8>.self); t.storeBytes(of: a11, toByteOffset: 176, as: SIMD16<UInt8>.self)
            t.storeBytes(of: a12, toByteOffset: 192, as: SIMD16<UInt8>.self); t.storeBytes(of: a13, toByteOffset: 208, as: SIMD16<UInt8>.self)
            t.storeBytes(of: a14, toByteOffset: 224, as: SIMD16<UInt8>.self); t.storeBytes(of: a15, toByteOffset: 240, as: SIMD16<UInt8>.self)
            c0 += 16
            if c0 >= sw { break }
        }
        // 2. horizontal pass, 16 rows per output column: X + (Y >> 4) as in hpass
        for x in 0..<dw {
            let t = UnsafeRawPointer(T + 16 * Int(plan.off[x]))
            let a = t.load(as: SIMD16<UInt8>.self), b = t.load(fromByteOffset: 16, as: SIMD16<UInt8>.self)
            let ah = SIMD8<UInt16>(repeating: UInt16(plan.wAh[x])), bh = SIMD8<UInt16>(repeating: UInt16(plan.wBh[x]))
            let al = SIMD8<UInt16>(repeating: UInt16(plan.wAl[x])), bl = SIMD8<UInt16>(repeating: UInt16(plan.wBl[x]))
            @inline(__always) func half(_ a: SIMD8<UInt8>, _ b: SIMD8<UInt8>) -> SIMD8<UInt16> {
                let a16 = SIMD8<UInt16>(truncatingIfNeeded: a), b16 = SIMD8<UInt16>(truncatingIfNeeded: b)
                return a16 &* ah &+ b16 &* bh &+ ((a16 &* al &+ b16 &* bl) &>> 4)
            }
            let h = HT + 32 * x
            h.storeBytes(of: half(a.lowHalf, b.lowHalf), as: SIMD8<UInt16>.self)
            h.storeBytes(of: half(a.highHalf, b.highHalf), toByteOffset: 16, as: SIMD8<UInt16>.self)
        }
        for f in plan.fix {
            for i in 0..<16 {
                let q0 = f.i0 >= 0 ? Int32(T.load(fromByteOffset: 16 * f.i0 + i, as: UInt8.self)) : 0
                let q1 = f.i1 >= 0 ? Int32(T.load(fromByteOffset: 16 * f.i1 + i, as: UInt8.self)) : 0
                HT.storeBytes(of: Int16(truncatingIfNeeded: (q0 &* f.w0 &+ q1 &* f.w1) >> 4), toByteOffset: 32 * f.x + 2 * i, as: Int16.self)
            }
        }
        // 3. transpose back, 8 x 8 values at a time, into the ring (the last block moved back to end at dw)
        let slot = ring + ((r0 >> 4) & 1) * 16 * dw
        for half in 0..<2 {
            var x0 = 0
            while true {
                if x0 > dw - 8 { x0 = dw - 8 }
                let h = UnsafeRawPointer(HT + 32 * x0 + 16 * half)
                var a0 = h.load(as: SIMD8<UInt16>.self), a1 = h.load(fromByteOffset: 32, as: SIMD8<UInt16>.self)
                var a2 = h.load(fromByteOffset: 64, as: SIMD8<UInt16>.self), a3 = h.load(fromByteOffset: 96, as: SIMD8<UInt16>.self)
                var a4 = h.load(fromByteOffset: 128, as: SIMD8<UInt16>.self), a5 = h.load(fromByteOffset: 160, as: SIMD8<UInt16>.self)
                var a6 = h.load(fromByteOffset: 192, as: SIMD8<UInt16>.self), a7 = h.load(fromByteOffset: 224, as: SIMD8<UInt16>.self)
                for _ in 0..<3 {
                    let (b0, b4) = uzp(a0, a1), (b1, b5) = uzp(a2, a3), (b2, b6) = uzp(a4, a5), (b3, b7) = uzp(a6, a7)
                    a0 = b0; a1 = b1; a2 = b2; a3 = b3; a4 = b4; a5 = b5; a6 = b6; a7 = b7
                }
                let d = UnsafeMutableRawPointer(slot + 8 * half * dw + x0)
                let rs = 2 * dw
                d.storeBytes(of: a0, as: SIMD8<UInt16>.self); d.storeBytes(of: a1, toByteOffset: rs, as: SIMD8<UInt16>.self)
                d.storeBytes(of: a2, toByteOffset: 2 * rs, as: SIMD8<UInt16>.self); d.storeBytes(of: a3, toByteOffset: 3 * rs, as: SIMD8<UInt16>.self)
                d.storeBytes(of: a4, toByteOffset: 4 * rs, as: SIMD8<UInt16>.self); d.storeBytes(of: a5, toByteOffset: 5 * rs, as: SIMD8<UInt16>.self)
                d.storeBytes(of: a6, toByteOffset: 6 * rs, as: SIMD8<UInt16>.self); d.storeBytes(of: a7, toByteOffset: 7 * rs, as: SIMD8<UInt16>.self)
                x0 += 8
                if x0 >= dw { break }
            }
        }
        // 4. every output row whose two source rows are done (rowB < r0 + 16; rowA >= rowB - 1 is
        //    then in this band or the last row of the one before)
        let rEnd = min(r0 + 16, sh)
        while dy < dh && plan.rowB[dy] < rEnd {
            body(dy, hrow(plan.rowA[dy]), hrow(plan.rowB[dy]))
            dy += 1
        }
        r0 += 16
    }
}

/// saturate_cast<short>(float): round to nearest even, clamp.
@inline(__always) private func satShort(_ f: Float) -> Int32 {
    let r = f.rounded(.toNearestOrEven)
    return r < -32768 ? -32768 : (r > 32767 ? 32767 : Int32(r))
}

/// The tables of hal::resize's generic INTER_LINEAR for 8-bit (resizeGeneric_): 11-bit fixed-point
/// weights; columns from x = xmax on take the last source pixel << 11.
private func opencvResizePlan(_ sw: Int, _ sh: Int, _ dw: Int, _ dh: Int, _ scaleX: Double, _ scaleY: Double) -> ResizePlan {
    let plan = ResizePlan(sw, sh, dw, dh)
    var xmax = dw
    for dx in 0..<dw {
        // fx = (float)((dx + 0.5) * scale_x - 0.5), fused in the arm64 build
        var fx = Float((-0.5).addingProduct(Double(dx) + 0.5, scaleX))
        var sx = Int(fx.rounded(.down))
        fx -= Float(sx)
        if sx < 0 { fx = 0; sx = 0 }
        if sx + 1 >= sw {
            xmax = min(xmax, dx)
            if sx >= sw - 1 { fx = 0; sx = sw - 1 }
        }
        // HResizeLinear: S[sx] * alpha0 + S[sx + 1] * alpha1 below xmax, S[sx] << 11 from there on
        if dx < xmax {
            plan.setColumn(dx, sx, satShort((1 - fx) * 2048), sx + 1, satShort(fx * 2048))
        } else {
            plan.setColumn(dx, sx, 2048, -1, 0)
        }
    }
    for dy in 0..<dh {
        var fy = Float((-0.5).addingProduct(Double(dy) + 0.5, scaleY))
        let sy0 = Int(fy.rounded(.down))
        fy -= Float(sy0)
        plan.yA[dy] = satShort((1 - fy) * 2048); plan.yB[dy] = satShort(fy * 2048)
        plan.rowA[dy] = min(max(sy0, 0), sh - 1); plan.rowB[dy] = min(max(sy0 + 1, 0), sh - 1)
    }
    // VResizeLinearVec_32s8u covers x < vecEnd and saturates; the scalar rest casts to uchar
    var vecEnd = 0
    while vecEnd <= dw - 16 { vecEnd += 16 }
    while vecEnd < dw - 8 { vecEnd += 8 }
    plan.vecEnd = vecEnd
    plan.finish()
    return plan
}

/// hal::resize's generic INTER_LINEAR for 8-bit (resizeGeneric_): horizontal pass to int, vertical
/// pass as VResizeLinearVec_32s8u / VResizeLinear<uchar>. The horizontal rows are kept as d >> 4 in
/// 16 bit: the vertical pass only ever uses d >> 4 (0...32655, as weights add up to at most 2049).
/// Vertical: ((b0 * (d0 >> 4)) >> 16 + (b1 * (d1 >> 4)) >> 16 + 2) >> 2; all terms are >= 0, so the
/// products are unsigned 16 x 16 -> 32 bit (umull), of which the high halves are taken.
private func opencvResizeLinear(_ plan: ResizePlan, _ src: UnsafePointer<UInt8>, _ ss: Int,
                                _ dst: UnsafeMutablePointer<UInt8>, _ ds: Int) {
    let dw = plan.dw, vecEnd = plan.vecEnd
    resizeRows(plan, src, ss) { dy, S0, S1 in
        let b0 = plan.yA[dy], b1 = plan.yB[dy]
        let o = dst + dy * ds
        var x = 0
        // the weights (0...2048) as zero-extended 16-bit values, so that the products are umull
        let vb0 = SIMD8<UInt32>(truncatingIfNeeded: SIMD8<UInt16>(truncatingIfNeeded: UnsafeRawPointer(plan.yAv + dy).loadUnaligned(as: SIMD8<Int16>.self)))
        let vb1 = SIMD8<UInt32>(truncatingIfNeeded: SIMD8<UInt16>(truncatingIfNeeded: UnsafeRawPointer(plan.yBv + dy).loadUnaligned(as: SIMD8<Int16>.self)))
        while x + 8 <= vecEnd {
            let h0 = UnsafeRawPointer(S0 + x).loadUnaligned(as: SIMD8<UInt16>.self)
            let h1 = UnsafeRawPointer(S1 + x).loadUnaligned(as: SIMD8<UInt16>.self)
            let t0 = SIMD8<UInt16>(truncatingIfNeeded: (SIMD8<UInt32>(truncatingIfNeeded: h0) &* vb0) &>> 16)
            let t1 = SIMD8<UInt16>(truncatingIfNeeded: (SIMD8<UInt32>(truncatingIfNeeded: h1) &* vb1) &>> 16)
            let r = ((t0 &+ t1 &+ 2) &>> 2).clamped(lowerBound: .zero, upperBound: SIMD8(repeating: 255))
            UnsafeMutableRawPointer(o + x).storeBytes(of: SIMD8<UInt8>(truncatingIfNeeded: r), as: SIMD8<UInt8>.self)
            x += 8
        }
        while x < dw {
            let r = (((b0 &* Int32(S0[x])) &>> 16) &+ ((b1 &* Int32(S1[x])) &>> 16) &+ 2) &>> 2
            o[x] = x < vecEnd ? UInt8(min(max(r, 0), 255)) : UInt8(truncatingIfNeeded: r)
            x += 1
        }
    }
}

/// The tables of Carotene's downsample_bilinear_8uc1 (scale factors in (1, 2], src width >= 16).
private func caroteneDownsamplePlan(_ sw: Int, _ sh: Int, _ dw: Int, _ dh: Int, _ wr: Float, _ hr: Float) -> ResizePlan {
    let plan = ResizePlan(sw, sh, dw, dh)
    let offX = Float(-0.5).addingProduct(0.5, wr), offY = Float(-0.5).addingProduct(0.5, hr)
    // per output column: the two source columns (-1: Carotene's table lookup gives 0) and the weight
    // cw of the left one; the horizontal value is (h << 11) + (l - h) * cw = l * cw + h * (2048 - cw)
    @inline(__always) func setColumns(_ col: Int, _ count: Int, _ base: Int) {
        // base: start of the 16 bytes loaded for this group of 8 (vtbl2: index >= 16 gives 0)
        for k in 0..<count {
            let c = offX.addingProduct(Float(col + k), wr)
            var c1 = Int(c)                        // (ptrdiff_t)c: toward zero
            var c2 = c1 + 1
            let cw = Int(Float(0.5).addingProduct(Float(c2) - c, 2048).rounded(.down))
            let cwt = Int32(Int16(truncatingIfNeeded: cw))
            if c1 < 0 { c1 = 0 }
            if c2 >= sw { c2 = sw - 1 }
            let li = UInt8(truncatingIfNeeded: c1 - base), hi = UInt8(truncatingIfNeeded: c2 - base)
            plan.setColumn(col + k, li < 16 ? base + Int(li) : -1, cwt, hi < 16 ? base + Int(hi) : -1, 2048 - cwt)
        }
    }
    @inline(__always) func colBase(_ col: Int) -> Int {
        let c = offX.addingProduct(Float(col), wr)
        return min(max(Int(c), 0), sw - 16)
    }
    var col = 0
    while col <= dw - 16 {
        setColumns(col, 8, colBase(col))
        setColumns(col + 8, 8, colBase(col + 8))
        col += 16
    }
    while col <= dw - 8 { setColumns(col, 8, colBase(col)); col += 8 }
    if col < dw { col = dw - 8; setColumns(col, 8, colBase(col)) }
    for row in 0..<dh {
        let r = offY.addingProduct(Float(row), hr)
        let srcRow = Int(r.rounded(.down))
        let rweight = Float(srcRow + 1) - r
        let bw = Int(Float(0.5).addingProduct(rweight, 2048).rounded(.down))
        plan.rowA[row] = max(0, srcRow); plan.rowB[row] = min(sh - 1, srcRow + 1)
        plan.yA[row] = Int32(Int16(truncatingIfNeeded: bw)); plan.yB[row] = Int32(Int16(truncatingIfNeeded: 2048 - bw))
    }
    plan.finish()
    return plan
}

/// Carotene's downsample_bilinear_8uc1 (scale factors in (1, 2], src width >= 16): 11-bit weights,
/// the "ugly version matching OpenCV's SSE" arithmetic (vshrn / vqdmulh / vqrshrun).
/// Vertical: vqdmulh(a, w) >> 1 = ((2 a w) >> 16) >> 1 = (a w) >> 16 (no saturation: |w| <= 2048),
/// the high half of a signed 16 x 16 -> 32 bit product (smull / smull2, shifted and narrowed); the
/// two halves are added in 16 bit, which wraps as Carotene's vaddq_s16 does; then (s + 2) >> 2,
/// saturated to 0...255 (sqxtun).
private func caroteneDownsampleBilinear(_ plan: ResizePlan, _ src: UnsafePointer<UInt8>, _ ss: Int,
                                        _ dst: UnsafeMutablePointer<UInt8>, _ ds: Int) {
    let dw = plan.dw
    resizeRows(plan, src, ss) { row, V1, V2 in
        let o = dst + row * ds
        let vw1 = SIMD8<Int32>(truncatingIfNeeded: UnsafeRawPointer(plan.yAv + row).loadUnaligned(as: SIMD8<Int16>.self))
        let vw2 = SIMD8<Int32>(truncatingIfNeeded: UnsafeRawPointer(plan.yBv + row).loadUnaligned(as: SIMD8<Int16>.self))
        // dw >= 8 here; the last step is moved back to end at dw
        var x = 0
        while true {
            if x > dw - 8 { x = dw - 8 }
            let a = UnsafeRawPointer(V1 + x).loadUnaligned(as: SIMD8<Int16>.self)
            let b = UnsafeRawPointer(V2 + x).loadUnaligned(as: SIMD8<Int16>.self)
            let pa = SIMD8<Int16>(truncatingIfNeeded: (SIMD8<Int32>(truncatingIfNeeded: a) &* vw1) &>> 16)
            let pb = SIMD8<Int16>(truncatingIfNeeded: (SIMD8<Int32>(truncatingIfNeeded: b) &* vw2) &>> 16)
            let s = pa &+ pb
            // (s + 2) >> 2 without leaving 16 bit: ((s >> 1) + 1) >> 1
            let c = (((s &>> 1) &+ 1) &>> 1).clamped(lowerBound: .zero, upperBound: SIMD8(repeating: 255))
            UnsafeMutableRawPointer(o + x).storeBytes(of: SIMD8<UInt8>(truncatingIfNeeded: c), as: SIMD8<UInt8>.self)
            x += 8
            if x >= dw { break }
        }
    }
}

/// Carotene's resizeLinearOpenCVchan<1> + resize_bilinear_rows (upscaling, scale factor > 2, or
/// src narrower than 16 px): 7-bit weights, vertical pass first, each pass rounded to 8 bit.
private func caroteneResizeLinearChan1(_ src: UnsafePointer<UInt8>, _ sw: Int, _ sh: Int, _ ss: Int,
                                       _ dst: UnsafeMutablePointer<UInt8>, _ dw: Int, _ dh: Int, _ ds: Int,
                                       _ wr: Float, _ hr: Float) {
    let offX = Float(-0.5).addingProduct(0.5, wr), offY = Float(-0.5).addingProduct(0.5, hr)
    let lcol = UnsafeMutablePointer<Int>.allocate(capacity: dw)
    let hcol = UnsafeMutablePointer<Int>.allocate(capacity: dw)
    let cwt = UnsafeMutablePointer<Int32>.allocate(capacity: dw)
    let vbuf = UnsafeMutablePointer<Int32>.allocate(capacity: sw)
    defer { lcol.deallocate(); hcol.deallocate(); cwt.deallocate(); vbuf.deallocate() }
    for dcol in 0..<dw {
        let vw = offX.addingProduct(Float(dcol), wr)
        let vwi = Int32(vw)                                   // vcvtq_s32_f32: toward zero
        let srch = vwi - (Float(vwi) < vw ? -1 : 0)
        let srcl = srch - 1
        let w2 = (Float(srch) - vw) * 128
        let cw = w2 > 0 ? UInt32(w2) : 0                      // vcvtq_u32_f32, then narrowed twice
        cwt[dcol] = Int32(cw & 0xFF)
        hcol[dcol] = Int(min(srch, Int32(sw - 1)))
        lcol[dcol] = Int(min(max(srcl, 0), Int32(sw - 1)))
    }
    for row in 0..<dh {
        let w = offY.addingProduct(Float(row), hr)
        let srcRow = Int(w.rounded(.down))
        let rw = Int32(Int((Float(srcRow + 1) - w) * 128) & 0xFF)   // (u8)(... * 128), toward zero
        let rw2 = (128 - rw) & 0xFF
        let S1 = src + max(srcRow, 0) * ss, S2 = src + min(srcRow + 1, sh - 1) * ss
        for x in 0..<sw { vbuf[x] = ((Int32(S1[x]) * rw + Int32(S2[x]) * rw2 + 64) >> 7) & 0xFF }
        let o = dst + row * ds
        for x in 0..<dw {
            let cw = cwt[x]
            o[x] = UInt8(truncatingIfNeeded: (vbuf[lcol[x]] * cw + vbuf[hcol[x]] * ((128 - cw) & 0xFF) + 64) >> 7)
        }
    }
}

// MARK: - cv::FAST 9_16 with non-maximum suppression

/// makeOffsets(pixel, step, 16): the Bresenham circle of radius 3, as (x, y).
private let fastCircle: [(Int, Int)] = [
    (0, 3), (1, 3), (2, 2), (3, 1), (3, 0), (3, -1), (2, -2), (1, -3),
    (0, -3), (-1, -3), (-2, -2), (-3, -1), (-3, 0), (-3, 1), (-2, 2), (-1, 3)]

/// 0xFF where a > b, else 0 (unsigned).
@inline(__always) private func gtMask(_ a: SIMD16<UInt8>, _ b: SIMD16<UInt8>) -> SIMD16<UInt8> {
    SIMD16<UInt8>(repeating: 0).replacing(with: 0xFF, where: a .> b)
}

/// Is there a run of 9 set bits in the 16-bit circular mask m?
@inline(__always) private func hasArc9(_ m: UInt32) -> Bool {
    let m2 = m | (m << 16)
    var r = m2 & (m2 >> 1)
    r &= r >> 2
    r &= r >> 4
    r &= m2 >> 8
    return r & 0xFFFF != 0
}

/// cv::FAST(img, keys, threshold, true) with TYPE_9_16 on a width x height image of row stride
/// `stride`. Writes up to `capacity` corners as x, y, response (row by row, x ascending, as
/// OpenCV); returns how many there are in all.
func orbcvSwift_fast(_ gray: UnsafePointer<UInt8>, _ width: Int32, _ height: Int32, _ stride: Int32, _ threshold: Int32,
                     _ xyr: UnsafeMutablePointer<Float>?, _ capacity: Int32) -> Int32 {
    let w = Int(width), h = Int(height)
    if w < 7 || h < 7 { return 0 }
    // scratch: 32 circle offsets (Int), 32 Int32 for the score, 3 rows of corner positions (Int32),
    // 3 rows of scores (bytes)
    let bytes = 8 * 32 + 4 * 32 + 4 * (3 * w) + 3 * w
    return withUnsafeTemporaryAllocation(byteCount: bytes, alignment: 16) { raw -> Int32 in
        let base = raw.baseAddress!
        let pix = base.bindMemory(to: Int.self, capacity: 32)
        let dd = (base + 256).bindMemory(to: Int32.self, capacity: 32)
        let cpos = (base + 384).bindMemory(to: Int32.self, capacity: 3 * w)
        let scores = (base + 384 + 12 * w).bindMemory(to: UInt8.self, capacity: 3 * w)
        scores.initialize(repeating: 0, count: 3 * w)
        let step = Int(stride)
        for k in 0..<16 { pix[k] = fastCircle[k].0 + fastCircle[k].1 * step }
        for k in 16..<32 { pix[k] = pix[k - 16] }
        return fastImpl(gray, w, h, step, min(max(Int(threshold), 0), 255), xyr, xyr == nil ? 0 : Int(capacity),
                        scores, cpos, dd, pix)
    }
}

@inline(__always)
private func fastImpl(_ gray: UnsafePointer<UInt8>, _ w: Int, _ h: Int, _ step: Int, _ thr: Int,
                      _ xyr: UnsafeMutablePointer<Float>?, _ cap: Int,
                      _ scores: UnsafeMutablePointer<UInt8>, _ cpos: UnsafeMutablePointer<Int32>,
                      _ dd: UnsafeMutablePointer<Int32>, _ pix: UnsafeMutablePointer<Int>) -> Int32 {
    // pix[k] = x + y * step on the circle, k = 0..<32 (repeated)
    @inline(__always) func off(_ k: Int) -> Int { pix[k] }
    /// cornerScore<16> as the NEON branch of FAST_t computes it: d = v - ring (25 entries, cyclic),
    /// max over the 16 arcs of 9 of max(min d, -max d), minus 1.
    let d16 = UnsafeMutableRawPointer(dd).bindMemory(to: Int16.self, capacity: 32)
    @inline(__always) func score(_ p: UnsafePointer<UInt8>) -> UInt8 {
        let v = Int16(p[0])
        for k in 0..<25 { d16[k] = v &- Int16(p[off(k)]) }
        let dp = UnsafePointer(d16)
        var a0 = load8(dp + 8), b0 = a0, a1 = a0, b1 = a0
        for s in 0..<8 {
            let x = load8(dp + s), y = load8(dp + 9 + s)
            a0 = simd_min(a0, x); b0 = simd_max(b0, x)
            a1 = simd_min(a1, y); b1 = simd_max(b1, y)
        }
        let q = simd_max(simd_max(a0, a1), SIMD8<Int16>(repeating: 0) &- simd_min(b0, b1))
        return UInt8(truncatingIfNeeded: simd_reduce_max(q) &- 1)
    }
    /// The segment test of one pixel (scalar part of FAST_t): any 9-arc contains point 0 or 8.
    @inline(__always) func isCorner(_ p: UnsafePointer<UInt8>) -> Bool {
        let v = Int(p[0])
        let lo = v - thr, hi = v + thr
        let x0 = Int(p[p0]), x8 = Int(p[p8])
        if x0 >= lo && x0 <= hi && x8 >= lo && x8 <= hi { return false }
        var dm: UInt32 = 0, bm: UInt32 = 0
        for k in 0..<16 {
            let x = Int(p[off(k)])
            dm |= (x < lo ? 1 : 0) << UInt32(k)
            bm |= (x > hi ? 1 : 0) << UInt32(k)
        }
        return hasArc9(dm) || hasArc9(bm)
    }
    let p0 = pix[0], p4 = pix[4], p8 = pix[8], p12 = pix[12]
    var ncorners = (0, 0, 0)
    var n = 0
    let t16 = SIMD16<UInt8>(repeating: UInt8(thr))
    let one = SIMD16<UInt8>(repeating: 1), zero = SIMD16<UInt8>(repeating: 0), eight = SIMD16<UInt8>(repeating: 8)
    for i in 3..<(h - 2) {
        let ci = (i - 3) % 3
        let curr = scores + ci * w
        curr.update(repeating: 0, count: w)
        let cp = cpos + ci * w
        var nc = 0
        if i < h - 3 {
            let row = gray + i * step
            var j = 3
            while j <= w - 19 {
                // the NEON branch of FAST_t: quick test on the 4 compass points, then all 16 lanes at once
                let p = row + j
                let v = load16(p)
                let hiS = simd_min(v, 255 &- t16) &+ t16             // saturating v + t
                let loS = simd_max(v, t16) &- t16                    // saturating v - t
                let a0 = load16(p + p0), a1 = load16(p + p4), a2 = load16(p + p8), a3 = load16(p + p12)
                let b0 = gtMask(a0, hiS), b1 = gtMask(a1, hiS), b2 = gtMask(a2, hiS), b3 = gtMask(a3, hiS)
                let e0 = gtMask(loS, a0), e1 = gtMask(loS, a1), e2 = gtMask(loS, a2), e3 = gtMask(loS, a3)
                let m = (b0 & b1) | (b1 & b2) | (b2 & b3) | (b3 & b0) | (e0 & e1) | (e1 & e2) | (e2 & e3) | (e3 & e0)
                if simd_reduce_max(m) == 0 { j += 16; continue }
                var c0 = zero, c1 = zero, mx = zero
                for k in 0..<25 {
                    let x = load16(p + off(k))
                    c0 = (c0 &+ one) & gtMask(x, hiS)
                    c1 = (c1 &+ one) & gtMask(loS, x)
                    mx = simd_max(mx, simd_max(c0, c1))
                }
                let cm = gtMask(mx, eight)
                if simd_reduce_max(cm) != 0 {
                    var bits = unsafeBitCast(cm, to: (UInt64, UInt64).self)
                    var base = 0
                    for _ in 0..<2 {
                        var b = bits.0
                        while b != 0 {
                            let k = base + b.trailingZeroBitCount >> 3
                            b &= ~(UInt64(0xFF) << UInt64((b.trailingZeroBitCount >> 3) << 3))
                            cp[nc] = Int32(j + k); nc += 1
                            curr[j + k] = score(p + k)
                        }
                        bits.0 = bits.1; base = 8
                    }
                }
                j += 16
            }
            while j < w - 3 {
                if isCorner(row + j) { cp[nc] = Int32(j); nc += 1; curr[j] = score(row + j) }
                j += 1
            }
        }
        switch ci { case 0: ncorners.0 = nc; case 1: ncorners.1 = nc; default: ncorners.2 = nc }
        if i == 3 { continue }
        let pi = (i - 4 + 3) % 3, ppi = (i - 5 + 3) % 3
        let prev = scores + pi * w, pprev = scores + ppi * w
        let pcp = cpos + pi * w
        let pn = pi == 0 ? ncorners.0 : (pi == 1 ? ncorners.1 : ncorners.2)
        for k in 0..<pn {
            let j = Int(pcp[k])
            let s = prev[j]
            if s > prev[j + 1] && s > prev[j - 1] &&
                s > pprev[j - 1] && s > pprev[j] && s > pprev[j + 1] &&
                s > curr[j - 1] && s > curr[j] && s > curr[j + 1] {
                if n < cap, let o = xyr {
                    o[3 * n] = Float(j); o[3 * n + 1] = Float(i - 1); o[3 * n + 2] = Float(s)
                }
                n += 1
            }
        }
    }
    return Int32(n)
}
