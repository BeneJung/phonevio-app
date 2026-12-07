//
//  CppSupport.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Small pieces of C++ / OpenCV behaviour that the translation of ORB-SLAM3 (commit 4452a3c) needs
//  in many files: the arm64 float-to-int conversions (C++ cast and cvRound), a reference to a bool
//  for the stop flags (bool* pbStopFlag), the grey image passed in place of cv::Mat, and
//  ORB-SLAM3's Verbose printing (System.h).
//  Changes: Swift's Int(x) traps on NaN and out-of-range values, where the C++ conversions do not:
//  cppInt / cvRoundToInt give the C++ results on arm64 (the (int) cast saturates, NaN -> 0; cvRound is
//  (int)lrint, which wraps outside the int range). bool* becomes the class BoolRef.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

// MARK: - Conversions as C++ does them on arm64

/// (int)x in C++ on arm64 (fcvtzs): truncation toward zero, NaN -> 0, saturated to the Int32 range.
@inline(__always) func cppInt(_ x: Float) -> Int {
    if x.isNaN { return 0 }
    if x >= 2147483647.0 { return Int(Int32.max) }
    if x <= -2147483648.0 { return Int(Int32.min) }
    return Int(x)
}
@inline(__always) func cppInt(_ x: Double) -> Int {
    if x.isNaN { return 0 }
    if x >= 2147483647.0 { return Int(Int32.max) }
    if x <= -2147483648.0 { return Int(Int32.min) }
    return Int(x)
}

/// OpenCV cvRound (core/fast_math.hpp) on arm64 is `(int)lrint(value)` (no inline assembly for
/// AArch64): lrint rounds half to even into 64 bits (fcvtns: NaN -> 0, saturated to the Int64 range),
/// and the cast to int keeps the low 32 bits. In range this is round half to even; outside the int range
/// the result wraps (cvRound(2147483648.0) == INT_MIN), exactly as the C++.
@inline(__always) func cvRoundToInt(_ x: Float) -> Int {
    if x.isNaN { return 0 }
    let r = x.rounded(.toNearestOrEven)
    let l: Int64 = r >= 0x1p63 ? Int64.max : (r < -0x1p63 ? Int64.min : Int64(r))
    return Int(Int32(truncatingIfNeeded: l))
}
@inline(__always) func cvRoundToInt(_ x: Double) -> Int {
    if x.isNaN { return 0 }
    let r = x.rounded(.toNearestOrEven)
    let l: Int64 = r >= 0x1p63 ? Int64.max : (r < -0x1p63 ? Int64.min : Int64(r))
    return Int(Int32(truncatingIfNeeded: l))
}

// MARK: - bool* stop flags

/// A bool that is passed by reference (ORB-SLAM3's bool* pbStopFlag, &mbAbortBA, &mbStopGBA).
/// In the sequential port nothing sets it while an optimisation runs (PORTING.md), but the C++
/// checks are kept.
final class BoolRef {
    var value: Bool
    init(_ value: Bool) { self.value = value }
}

// MARK: - Images

/// An 8-bit grey image (cv::Mat CV_8UC1 as ORB-SLAM3 receives it), rows packed: stride = width.
/// Named GrayImage until 5 Dec 2026; renamed when the port went into the app, which has a GrayImage of
/// its own (Guidance/LiveTracker.swift) in the same module.
struct OrbGrayImage {
    var width: Int
    var height: Int
    var pixels: [UInt8]

    init(width: Int, height: Int, pixels: [UInt8]) {
        precondition(pixels.count == width * height, "OrbGrayImage: wrong pixel count")
        self.width = width
        self.height = height
        self.pixels = pixels
    }
    /// cv::Mat() (empty).
    init() {
        width = 0
        height = 0
        pixels = []
    }
    var isEmpty: Bool { width == 0 || height == 0 }
}

/// A float image (cv::Mat CV_32FC1), rows packed: the depth map of an RGB-D frame after
/// Tracking::GrabImageRGBD's convertTo, and Settings' rectification maps' element type.
struct FloatImage {
    var width: Int
    var height: Int
    var pixels: [Float]

    init(width: Int, height: Int, pixels: [Float]) {
        precondition(pixels.count == width * height, "FloatImage: wrong pixel count")
        self.width = width
        self.height = height
        self.pixels = pixels
    }
    /// cv::Mat() (empty).
    init() {
        width = 0
        height = 0
        pixels = []
    }
    var isEmpty: Bool { width == 0 || height == 0 }
}

/// The depth image System::TrackRGBD receives (cv::Mat of type CV_16UC1, e.g. TUM RGB-D PNGs with
/// RGBD.DepthMapFactor 5000, or CV_32FC1, e.g. the phone's LiDAR depth in metres with factor 1).
/// Tracking::GrabImageRGBD converts it to FloatImage: `if((fabs(mDepthMapFactor-1.0f)>1e-5) ||
/// imDepth.type()!=CV_32F) imDepth.convertTo(imDepth,CV_32F,mDepthMapFactor)`.
enum DepthImage {
    case u16(width: Int, height: Int, pixels: [UInt16])
    case f32(FloatImage)

    var width: Int {
        switch self {
        case .u16(let w, _, _): return w
        case .f32(let f): return f.width
        }
    }
    var height: Int {
        switch self {
        case .u16(_, let h, _): return h
        case .f32(let f): return f.height
        }
    }
}

// MARK: - Verbose (System.h)

enum Verbose {
    enum eLevel: Int {
        case VERBOSITY_QUIET = 0, VERBOSITY_NORMAL = 1, VERBOSITY_VERBOSE = 2, VERBOSITY_VERY_VERBOSE = 3,
             VERBOSITY_DEBUG = 4
    }
    /// System's constructor sets VERBOSITY_QUIET.
    static var th: eLevel = .VERBOSITY_NORMAL

    static func PrintMess(_ str: String, _ lev: eLevel) {
        if lev.rawValue <= th.rawValue { print(str) }
    }
    static func SetTh(_ t: eLevel) { th = t }
}
