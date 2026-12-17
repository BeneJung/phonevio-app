//
//  DatasetReaders.swift (oss_run)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The dataset readers of ORB-SLAM3's Examples/ for the runner (OrbSlamSwift/README.md E12, PORTING.md X9),
//  translated from Monocular/mono_euroc.cc, mono_tum.cc, mono_kitti.cc, mono_tum_vi.cc,
//  Stereo/stereo_euroc.cc, stereo_kitti.cc, Stereo-Inertial/stereo_inertial_tum_vi.cc,
//  Monocular-Inertial/mono_inertial_euroc.cc, mono_inertial_tum_vi.cc and RGB-D/rgbd_tum.cc
//  (upstream 4452a3c):
//  - LoadImages (EuRoC: time file, line = file name, t / 1e9 (mono_euroc: t * 1e-9); TUM-VI: first item of each line,
//    '#' lines skipped; TUM RGB-D: association file or rgb.txt without its 3 header lines; KITTI:
//    times.txt, image_0 / image_1, %06d.png), LoadIMU (comma separated, '#' lines skipped, t / 1e9,
//    acc = columns 4-6, gyro = 1-3),
//  - cv::imread for PNG (IMREAD_UNCHANGED: 8-bit grey, 16-bit grey, colour as BGR; IMREAD_GRAYSCALE:
//    16-bit grey keeps the high byte as libpng's strip_16 does), through ImageIO's raw samples,
//  - cv::cvtColor RGB2GRAY / BGR2GRAY for 8-bit (fixed point 9798 / 19235 / 3735, shift 15 as OpenCV 4.10's RGB2Gray<uchar>, as
//    Tracking::GrabImage* does it with mbRGB),
//  - cv::createCLAHE(3.0, Size(8, 8))->apply for 8-bit (clahe.cpp of OpenCV 4.10, including the
//    FMA contraction of the interpolation as clang -O3 on arm64 builds it).
//  Changes: no real-time pacing; the IMU loop is bounded by the number of IMU samples (the C++
//  reads past the end of its vector); a line that stod / strtod cannot read gives 0 as strtod does.
//  Never in the app.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import ImageIO
import CoreGraphics

// MARK: - PNG as cv::imread gives it

/// What cv::imread(IMREAD_UNCHANGED) returns for the PNG kinds of the datasets.
enum CVImage {
    /// CV_8UC1
    case gray8(OrbGrayImage)
    /// CV_16UC1
    case gray16(width: Int, height: Int, pixels: [UInt16])
    /// CV_8UC3, channels B, G, R interleaved
    case bgr(width: Int, height: Int, pixels: [UInt8])

    var width: Int {
        switch self {
        case .gray8(let g): return g.width
        case .gray16(let w, _, _): return w
        case .bgr(let w, _, _): return w
        }
    }
    var height: Int {
        switch self {
        case .gray8(let g): return g.height
        case .gray16(_, let h, _): return h
        case .bgr(_, let h, _): return h
        }
    }
}

/// cv::imread(path, IMREAD_UNCHANGED) for PNG (nil: unreadable or a kind the datasets do not have).
func imreadUnchanged(_ path: String) -> CVImage? {
    guard let src = CGImageSourceCreateWithURL(URL(fileURLWithPath: path) as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil),
          let provider = img.dataProvider, let cfdata = provider.data, let base = CFDataGetBytePtr(cfdata) else { return nil }
    let w = img.width, h = img.height, bpr = img.bytesPerRow
    let little16 = (img.bitmapInfo.rawValue & CGBitmapInfo.byteOrderMask.rawValue) == CGBitmapInfo.byteOrder16Little.rawValue
    if CFDataGetLength(cfdata) < bpr * h { return nil }
    switch (img.bitsPerComponent, img.bitsPerPixel) {
    case (8, 8):
        var px = [UInt8](repeating: 0, count: w * h)
        for y in 0..<h { for x in 0..<w { px[y * w + x] = base[y * bpr + x] } }
        return .gray8(OrbGrayImage(width: w, height: h, pixels: px))
    case (16, 16):
        var px = [UInt16](repeating: 0, count: w * h)
        for y in 0..<h {
            for x in 0..<w {
                let b0 = UInt16(base[y * bpr + 2 * x]), b1 = UInt16(base[y * bpr + 2 * x + 1])
                px[y * w + x] = little16 ? (b0 | (b1 << 8)) : ((b0 << 8) | b1)
            }
        }
        return .gray16(width: w, height: h, pixels: px)
    case (8, 24), (8, 32):
        let alpha = img.alphaInfo
        // RGB[X] or RGB[A] (a real alpha channel is not in the datasets)
        guard alpha == .none || alpha == .noneSkipLast || alpha == .last || alpha == .premultipliedLast else { return nil }
        let step = img.bitsPerPixel / 8
        var px = [UInt8](repeating: 0, count: w * h * 3)
        for y in 0..<h {
            for x in 0..<w {
                let s = y * bpr + x * step
                let o = (y * w + x) * 3
                px[o] = base[s + 2]; px[o + 1] = base[s + 1]; px[o + 2] = base[s]
            }
        }
        return .bgr(width: w, height: h, pixels: px)
    default:
        return nil
    }
}

/// cv::imread(path, IMREAD_GRAYSCALE) for grey PNG: 16-bit samples keep their high byte (libpng strip_16).
func imreadGrayscale(_ path: String) -> OrbGrayImage? {
    switch imreadUnchanged(path) {
    case .gray8(let g)?: return g
    case .gray16(let w, let h, let px)?: return OrbGrayImage(width: w, height: h, pixels: px.map { UInt8($0 >> 8) })
    default: return nil
    }
}

/// cv::cvtColor(COLOR_RGB2GRAY or COLOR_BGR2GRAY) of an 8-bit 3-channel image, as the Track* functions do:
/// `rgb` is Camera.RGB; the data is BGR as cv::imread gives it, so RGB2GRAY weighs channel 0 as red.
func cvtColorToGray(_ w: Int, _ h: Int, _ bgr: [UInt8], rgb: Bool) -> OrbGrayImage {
    let R2Y = 9798, G2Y = 19235, B2Y = 3735   // RY15, GY15, BY15 of color.simd_helpers.hpp
    let c0 = rgb ? R2Y : B2Y, c2 = rgb ? B2Y : R2Y
    var out = [UInt8](repeating: 0, count: w * h)
    for i in 0..<(w * h) {
        let v = Int(bgr[3 * i]) * c0 + Int(bgr[3 * i + 1]) * G2Y + Int(bgr[3 * i + 2]) * c2 + (1 << 14)
        out[i] = UInt8(v >> 15)
    }
    return OrbGrayImage(width: w, height: h, pixels: out)
}

/// The picture a Track* call gets from a cv::imread(IMREAD_UNCHANGED) result (grey, or colour converted).
func trackingGray(_ img: CVImage, rgb: Bool) -> OrbGrayImage? {
    switch img {
    case .gray8(let g): return g
    case .bgr(let w, let h, let px): return cvtColorToGray(w, h, px, rgb: rgb)
    case .gray16: return nil
    }
}

// MARK: - cv::CLAHE

/// cv::createCLAHE(clipLimit, Size(tilesX, tilesY))->apply(src, dst) for CV_8UC1 (OpenCV 4.10 clahe.cpp,
/// CPU path; cv::saturate_cast<uchar>(float) is cvRound = round half to even, then clamped).
func claheApply(_ src: OrbGrayImage, clipLimit clipLimit_: Double = 3.0, tilesX: Int = 8, tilesY: Int = 8) -> OrbGrayImage {
    let histSize = 256
    let W = src.width, H = src.height
    var forLut = src.pixels
    var lutW = W, lutH = H
    var tileW: Int, tileH: Int
    if W % tilesX == 0 && H % tilesY == 0 {
        tileW = W / tilesX; tileH = H / tilesY
    } else {
        // copyMakeBorder(src, 0, tilesY - H % tilesY, 0, tilesX - W % tilesX, BORDER_REFLECT_101)
        lutW = W + tilesX - (W % tilesX); lutH = H + tilesY - (H % tilesY)
        func reflect101(_ p: Int, _ n: Int) -> Int {
            if n == 1 { return 0 }
            var q = p
            while q < 0 || q >= n { q = q < 0 ? -q : 2 * (n - 1) - q }
            return q
        }
        forLut = [UInt8](repeating: 0, count: lutW * lutH)
        for y in 0..<lutH { for x in 0..<lutW { forLut[y * lutW + x] = src.pixels[reflect101(y, H) * W + reflect101(x, W)] } }
        tileW = lutW / tilesX; tileH = lutH / tilesY
    }
    let tileSizeTotal = tileW * tileH
    let lutScale = Float(histSize - 1) / Float(tileSizeTotal)
    var clipLimit = 0
    if clipLimit_ > 0.0 {
        clipLimit = Int(clipLimit_ * Double(tileSizeTotal) / Double(histSize))
        clipLimit = max(clipLimit, 1)
    }

    // CLAHE_CalcLut_Body
    var lut = [UInt8](repeating: 0, count: tilesX * tilesY * histSize)
    var hist = [Int](repeating: 0, count: histSize)
    for k in 0..<(tilesX * tilesY) {
        let ty = k / tilesX, tx = k % tilesX
        for i in 0..<histSize { hist[i] = 0 }
        for y in 0..<tileH {
            let row = (ty * tileH + y) * lutW + tx * tileW
            for x in 0..<tileW { hist[Int(forLut[row + x])] += 1 }
        }
        if clipLimit > 0 {
            var clipped = 0
            for i in 0..<histSize where hist[i] > clipLimit {
                clipped += hist[i] - clipLimit
                hist[i] = clipLimit
            }
            let redistBatch = clipped / histSize
            var residual = clipped - redistBatch * histSize
            for i in 0..<histSize { hist[i] += redistBatch }
            if residual != 0 {
                let residualStep = max(histSize / residual, 1)
                var i = 0
                while i < histSize && residual > 0 { hist[i] += 1; i += residualStep; residual -= 1 }
            }
        }
        var sum = 0
        for i in 0..<histSize {
            sum += hist[i]
            let v = (Float(sum) * lutScale).rounded(.toNearestOrEven)
            lut[k * histSize + i] = v < 0 ? 0 : (v > 255 ? 255 : UInt8(v))
        }
    }

    // CLAHE_Interpolation_Body (the C++ is built with fused multiply-add: a*b + c becomes fma(a, b, c),
    // the left product being the fused one)
    var ind1 = [Int](repeating: 0, count: W), ind2 = [Int](repeating: 0, count: W)
    var xa = [Float](repeating: 0, count: W), xa1 = [Float](repeating: 0, count: W)
    let inv_tw = 1.0 / Float(tileW)
    for x in 0..<W {
        let txf = (-0.5 as Float).addingProduct(Float(x), inv_tw)   // x * inv_tw - 0.5f
        let f = Int(txf.rounded(.down))
        var tx1 = f, tx2 = f + 1
        xa[x] = txf - Float(f)
        xa1[x] = 1.0 - xa[x]
        tx1 = max(tx1, 0); tx2 = min(tx2, tilesX - 1)
        ind1[x] = tx1 * histSize; ind2[x] = tx2 * histSize
    }
    let inv_th = 1.0 / Float(tileH)
    var dst = [UInt8](repeating: 0, count: W * H)
    for y in 0..<H {
        let tyf = (-0.5 as Float).addingProduct(Float(y), inv_th)
        let f = Int(tyf.rounded(.down))
        var ty1 = f, ty2 = f + 1
        let ya = tyf - Float(f), ya1 = 1.0 - ya
        ty1 = max(ty1, 0); ty2 = min(ty2, tilesY - 1)
        let p1 = ty1 * tilesX * histSize, p2 = ty2 * tilesX * histSize
        for x in 0..<W {
            let s = Int(src.pixels[y * W + x])
            let a = Float(lut[p1 + ind1[x] + s]), b = Float(lut[p1 + ind2[x] + s])
            let c = Float(lut[p2 + ind1[x] + s]), d = Float(lut[p2 + ind2[x] + s])
            let u = (b * xa[x]).addingProduct(a, xa1[x])      // a*xa1 + b*xa
            let v = (d * xa[x]).addingProduct(c, xa1[x])
            let res = (v * ya).addingProduct(u, ya1)          // u*ya1 + v*ya
            let r = res.rounded(.toNearestOrEven)
            dst[y * W + x] = r < 0 ? 0 : (r > 255 ? 255 : UInt8(r))
        }
    }
    return OrbGrayImage(width: W, height: H, pixels: dst)
}

// MARK: - Text readers (std::getline, stod, operator>>)

/// std::getline loop: the lines of the file split at '\n' only (a '\r' stays in the line).
func cppLines(_ path: String) -> [String]? {
    guard let data = FileManager.default.contents(atPath: path) else { return nil }
    var lines: [String] = []
    for part in data.split(separator: 10, omittingEmptySubsequences: false) {
        lines.append(String(decoding: part, as: UTF8.self))
    }
    if let last = lines.last, last.isEmpty { lines.removeLast() }   // after the final '\n' eof is reached
    return lines
}

/// std::stod: strtod on the string (0 when nothing can be read).
func stod(_ s: String) -> Double { strtod(s, nil) }

/// `ss >> t` for a double: the first white-space delimited item, read with strtod.
func streamDouble(_ s: String) -> Double {
    let item = s.split(whereSeparator: { $0 == " " || $0 == "\t" || $0 == "\r" || $0 == "\n" }).first.map(String.init) ?? ""
    return stod(item)
}

/// One sequence as the examples load it.
struct DatasetSequence {
    var left: [String] = []
    var right: [String] = []
    var depth: [String] = []
    var times: [Double] = []
    var imuT: [Double] = []
    /// [x, y, z] of the accelerometer / gyroscope per sample
    var acc: [(Float, Float, Float)] = []
    var gyro: [(Float, Float, Float)] = []
}

/// mono_euroc.cc / stereo_euroc.cc LoadImages: every non-empty line is a file name; t = (double)line / 1e9,
/// except mono_euroc.cc (`monoEuRoC`), which writes t * 1e-9 (rounds differently for about 30% of the
/// EuRoC times; finish review, 5 Dec 2026). `pathRight` is empty for monocular.
func loadImagesEuRoC(_ pathLeft: String, _ pathRight: String, _ pathTimes: String, into seq: inout DatasetSequence,
                     monoEuRoC: Bool = false) -> Bool {
    guard let lines = cppLines(pathTimes) else { return false }
    for s in lines where !s.isEmpty {
        seq.left.append(pathLeft + "/" + s + ".png")
        if !pathRight.isEmpty { seq.right.append(pathRight + "/" + s + ".png") }
        seq.times.append(monoEuRoC ? streamDouble(s) * 1e-9 : streamDouble(s) / 1e9)
    }
    return true
}

/// mono_tum_vi.cc / stereo_inertial_tum_vi.cc LoadImagesTUMVI: the first item (up to the first space)
/// of every non-empty line that does not start with '#'; t = stod(item) / 1e9.
func loadImagesTUMVI(_ pathLeft: String, _ pathRight: String, _ pathTimes: String, into seq: inout DatasetSequence) -> Bool {
    guard let lines = cppLines(pathTimes) else { return false }
    for s in lines where !s.isEmpty {
        if s.first == "#" { continue }
        let item = s.split(separator: " ", maxSplits: 1, omittingEmptySubsequences: false).first.map(String.init) ?? s
        seq.left.append(pathLeft + "/" + item + ".png")
        if !pathRight.isEmpty { seq.right.append(pathRight + "/" + item + ".png") }
        seq.times.append(stod(item) / 1e9)
    }
    return true
}

/// The time file of a recording in the layout of mav0/cam0/data.csv ("#timestamp [ns],filename"): one
/// time per line (the first column), as the timestamp files of Examples/ hold them.
func timesFromCamCSV(_ path: String) -> [String]? {
    guard let lines = cppLines(path) else { return nil }
    var out: [String] = []
    for s in lines where !s.isEmpty {
        if s.first == "#" { continue }
        out.append(String(s.split(separator: ",", maxSplits: 1, omittingEmptySubsequences: false).first ?? ""))
    }
    return out
}

/// mono_inertial_euroc.cc / stereo_inertial_tum_vi.cc LoadIMU: comma separated t[ns], gx, gy, gz, ax, ay, az.
func loadIMU(_ path: String, into seq: inout DatasetSequence) -> Bool {
    guard let lines = cppLines(path) else { return false }
    for s in lines {
        if s.first == "#" || s.isEmpty { continue }
        let parts = s.split(separator: ",", omittingEmptySubsequences: false).map(String.init)
        if parts.count != 7 { continue }
        let d = parts.map(stod)
        seq.imuT.append(d[0] / 1e9)
        seq.acc.append((Float(d[4]), Float(d[5]), Float(d[6])))
        seq.gyro.append((Float(d[1]), Float(d[2]), Float(d[3])))
    }
    return true
}

/// rgbd_tum.cc LoadImages: "t rgb/<file> t depth/<file>" per line (no header, as the association files are).
func loadAssociations(_ path: String, into seq: inout DatasetSequence) -> Bool {
    guard let lines = cppLines(path) else { return false }
    for s in lines where !s.isEmpty {
        let items = s.split(whereSeparator: { $0 == " " || $0 == "\t" || $0 == "\r" }).map(String.init)
        seq.times.append(items.count > 0 ? stod(items[0]) : 0)
        seq.left.append(items.count > 1 ? items[1] : "")
        seq.depth.append(items.count > 3 ? items[3] : "")
    }
    return true
}

/// mono_tum.cc LoadImages: rgb.txt without its first three lines.
func loadImagesTUMMono(_ path: String, into seq: inout DatasetSequence) -> Bool {
    guard let lines = cppLines(path) else { return false }
    for s in lines.dropFirst(3) where !s.isEmpty {
        let items = s.split(whereSeparator: { $0 == " " || $0 == "\t" || $0 == "\r" }).map(String.init)
        seq.times.append(items.count > 0 ? stod(items[0]) : 0)
        seq.left.append(items.count > 1 ? items[1] : "")
    }
    return true
}

/// stereo_kitti.cc / mono_kitti.cc LoadImages: times.txt, image_0 (and image_1), 6-digit numbers.
func loadImagesKITTI(_ folder: String, stereo: Bool, into seq: inout DatasetSequence) -> Bool {
    guard let lines = cppLines(folder + "/times.txt") else { return false }
    for s in lines where !s.isEmpty { seq.times.append(streamDouble(s)) }
    for i in 0..<seq.times.count {
        let n = String(format: "%06d", i)
        seq.left.append(folder + "/image_0/" + n + ".png")
        if stereo { seq.right.append(folder + "/image_1/" + n + ".png") }
    }
    return true
}
