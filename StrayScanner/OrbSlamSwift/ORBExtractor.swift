//
//  ORBExtractor.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's ORBextractor (src/ORBextractor.cc and include/ORBextractor.h,
//  commit 4452a3c): the constructor, ComputePyramid, ComputeKeyPointsOctTree, DistributeOctTree
//  (with ExtractorNode::DivideNode and compareNodes), computeOrientation / IC_Angle,
//  computeDescriptors / computeOrbDescriptor and operator(). ComputeKeyPointsOld is unused in
//  ORB-SLAM3 and left out.
//  Changes: (1) the pyramid levels are tight width x height buffers, without the 19 px
//  EDGE_THRESHOLD padding of mvImagePyramid; nothing reads into the padding. (2) std::list with
//  stored iterators is emulated by a doubly linked list over arrays, so push_front / erase /
//  iteration order are exactly those of the C++. (3) The nodes keep indices into one key array
//  instead of copies of cv::KeyPoint. (4) std::sort is replaced by a port of libc++'s std::sort
//  (introsort with its heap sort fallback, as in the Xcode SDK's <__algorithm/sort.h>), because it
//  is not stable and ties (same size, same UL.x) are common: a stable sort changes the output of
//  most frames. The port is generic (libcxxSort) and is used by the
//  rest of OrbSlamSwift wherever the order of ties of a std::sort matters (PORTING.md). (5) cv::resize, FAST, GaussianBlur and fastAtan2 are
//  the Swift ports of OrbCV.swift (orbcvSwift_*, E19), bit for bit equal to OpenCV 4.10; until 4 Dec
//  2026 they were C functions calling OpenCV.
//  (6) Floating point is done as the clang -O3 build
//  of the C++ does it: fused multiply-add in the descriptor's sample positions and one
//  __sincosf_stret call for cos/sin of the angle (both read from its disassembly).
//  (7) Inputs on which the C++ crashes give no keypoints for the affected pyramid levels instead:
//  a level that rounds to 0 px (cv::resize throws), a level too small for one FAST cell, and a
//  level with width / height < 0.5 (DistributeOctTree indexes an empty vector or resizes a vector
//  to a negative size). (8) scaleFactor 1 makes the features per level 0/0 = NaN; it is turned
//  into 0 as the C++ cvRound does on arm64, instead of trapping.
//  The pyramid levels run one after another as in the C++, IC_Angle is the C++ loop, and resize and
//  blur are always OrbCV's.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  The pattern itself comes from OpenCV's ORB (BSD licence; Copyright (C) 2009, Willow Garage Inc.).
//

import Foundation

private let PATCH_SIZE = 31
private let HALF_PATCH_SIZE = 15
private let EDGE_THRESHOLD = 19

/// cv::KeyPoint, reduced to what ORB-SLAM3 uses.
struct ORBKeyPoint: Equatable {
    var x: Float
    var y: Float
    var angle: Float
    var octave: Int
    var response: Float
    var size: Float
}

@inline(__always) private func cvRound(_ v: Float) -> Int { Int(v.rounded(.toNearestOrEven)) }
@inline(__always) private func cvRound(_ v: Double) -> Int { Int(v.rounded(.toNearestOrEven)) }

// MARK: - ExtractorNode

private struct Point2i { var x: Int; var y: Int }

/// A key point while it is distributed (x, y relative to the region, response).
private struct RawKey { var x: Float; var y: Float; var response: Float }

/// ExtractorNode. vKeys holds indices into the key array being distributed.
private struct ExtractorNode {
    var vKeys: [Int32] = []
    var UL = Point2i(x: 0, y: 0), UR = Point2i(x: 0, y: 0)
    var BL = Point2i(x: 0, y: 0), BR = Point2i(x: 0, y: 0)
    var bNoMore = false

    /// ExtractorNode::DivideNode
    func DivideNode(_ keys: [RawKey]) -> (ExtractorNode, ExtractorNode, ExtractorNode, ExtractorNode) {
        var n1 = ExtractorNode(), n2 = ExtractorNode(), n3 = ExtractorNode(), n4 = ExtractorNode()
        let halfX = Int((Float(UR.x - UL.x) / 2).rounded(.up))
        let halfY = Int((Float(BR.y - UL.y) / 2).rounded(.up))

        // Define boundaries of childs
        n1.UL = UL
        n1.UR = Point2i(x: UL.x + halfX, y: UL.y)
        n1.BL = Point2i(x: UL.x, y: UL.y + halfY)
        n1.BR = Point2i(x: UL.x + halfX, y: UL.y + halfY)

        n2.UL = n1.UR
        n2.UR = UR
        n2.BL = n1.BR
        n2.BR = Point2i(x: UR.x, y: UL.y + halfY)

        n3.UL = n1.BL
        n3.UR = n1.BR
        n3.BL = BL
        n3.BR = Point2i(x: n1.BR.x, y: BL.y)

        n4.UL = n3.UR
        n4.UR = n2.BR
        n4.BL = n3.BR
        n4.BR = BR

        // Associate points to childs
        let n1URx = Float(n1.UR.x), n1BRy = Float(n1.BR.y)
        for idx in vKeys {
            let kp = keys[Int(idx)]
            if kp.x < n1URx {
                if kp.y < n1BRy { n1.vKeys.append(idx) } else { n3.vKeys.append(idx) }
            } else if kp.y < n1BRy {
                n2.vKeys.append(idx)
            } else {
                n4.vKeys.append(idx)
            }
        }

        if n1.vKeys.count == 1 { n1.bNoMore = true }
        if n2.vKeys.count == 1 { n2.bNoMore = true }
        if n3.vKeys.count == 1 { n3.bNoMore = true }
        if n4.vKeys.count == 1 { n4.bNoMore = true }
        return (n1, n2, n3, n4)
    }
}

/// std::list<ExtractorNode> as a doubly linked list over arrays. A node's index is its
/// iterator (ExtractorNode::lit); nodes are never moved, so indices stay valid.
private struct NodeList {
    var nodes: [ExtractorNode] = []
    var prev: [Int] = []
    var next: [Int] = []
    var head = -1
    var tail = -1
    var count = 0

    mutating func pushFront(_ n: ExtractorNode) -> Int {
        let i = nodes.count
        nodes.append(n); prev.append(-1); next.append(head)
        if head >= 0 { prev[head] = i } else { tail = i }
        head = i
        count += 1
        return i
    }

    mutating func pushBack(_ n: ExtractorNode) -> Int {
        let i = nodes.count
        nodes.append(n); prev.append(tail); next.append(-1)
        if tail >= 0 { next[tail] = i } else { head = i }
        tail = i
        count += 1
        return i
    }

    /// erase(it): returns the iterator of the following element.
    mutating func erase(_ i: Int) -> Int {
        let p = prev[i], n = next[i]
        if p >= 0 { next[p] = n } else { head = n }
        if n >= 0 { prev[n] = p } else { tail = p }
        nodes[i].vKeys = []
        count -= 1
        return n
    }
}

// MARK: - ORBExtractor

final class ORBExtractor {
    let nFeatures: Int
    let scaleFactor: Float
    let nLevels: Int
    let iniThFAST: Int
    let minThFAST: Int

    private(set) var scaleFactors: [Float] = []        // mvScaleFactor
    private(set) var invScaleFactors: [Float] = []     // mvInvScaleFactor
    private(set) var levelSigma2: [Float] = []         // mvLevelSigma2
    private(set) var invLevelSigma2: [Float] = []      // mvInvLevelSigma2
    private(set) var featuresPerLevel: [Int] = []      // mnFeaturesPerLevel
    /// The pyramid of the last image (each level width x height bytes, row stride = width).
    private(set) var pyramid: [(width: Int, height: Int, pixels: [UInt8])] = []

    private var umax: [Int] = []
    /// The 512 pattern points (x, y) as floats, for the descriptor.
    private let patternX: [Float]
    private let patternY: [Float]

    /// ORBextractor::ORBextractor
    init(nFeatures: Int, scaleFactor: Float, nLevels: Int, iniThFAST: Int, minThFAST: Int) {
        self.nFeatures = nFeatures
        self.scaleFactor = scaleFactor
        self.nLevels = nLevels
        self.iniThFAST = iniThFAST
        self.minThFAST = minThFAST

        // ORB-SLAM3's member scaleFactor is a double, so the products below are done in double.
        let scaleFactorD = Double(scaleFactor)

        scaleFactors = [Float](repeating: 0, count: nLevels)
        levelSigma2 = [Float](repeating: 0, count: nLevels)
        scaleFactors[0] = 1.0
        levelSigma2[0] = 1.0
        for i in 1..<max(nLevels, 1) {
            scaleFactors[i] = Float(Double(scaleFactors[i - 1]) * scaleFactorD)
            levelSigma2[i] = scaleFactors[i] * scaleFactors[i]
        }

        invScaleFactors = [Float](repeating: 0, count: nLevels)
        invLevelSigma2 = [Float](repeating: 0, count: nLevels)
        for i in 0..<nLevels {
            invScaleFactors[i] = 1.0 / scaleFactors[i]
            invLevelSigma2[i] = 1.0 / levelSigma2[i]
        }

        featuresPerLevel = [Int](repeating: 0, count: nLevels)

        let factor = Float(1.0 / scaleFactorD)
        var nDesiredFeaturesPerScale = Float(nFeatures) * (1 - factor)
            / (1 - Float(pow(Double(factor), Double(nLevels))))

        var sumFeatures = 0
        for level in 0..<(nLevels - 1) {
            // scaleFactor 1 gives 0/0 = NaN. The C++ cvRound (lrint, fcvtns on arm64) turns NaN into 0, so
            // the last level gets all features; Swift's Int(NaN) would trap.
            featuresPerLevel[level] = nDesiredFeaturesPerScale.isNaN ? 0 : cvRound(nDesiredFeaturesPerScale)
            sumFeatures += featuresPerLevel[level]
            nDesiredFeaturesPerScale *= factor
        }
        featuresPerLevel[nLevels - 1] = max(nFeatures - sumFeatures, 0)

        let npoints = 512
        var px = [Float](repeating: 0, count: npoints)
        var py = [Float](repeating: 0, count: npoints)
        for k in 0..<npoints {
            px[k] = Float(orbBitPattern31[2 * k])
            py[k] = Float(orbBitPattern31[2 * k + 1])
        }
        patternX = px
        patternY = py

        // This is for orientation: pre-compute the end of a row in a circular patch
        umax = [Int](repeating: 0, count: HALF_PATCH_SIZE + 1)
        let sqrt2: Float = Float(2).squareRoot()
        let vmax = Int((Float(HALF_PATCH_SIZE) * sqrt2 / 2 + 1).rounded(.down))
        let vmin = Int((Float(HALF_PATCH_SIZE) * sqrt2 / 2).rounded(.up))
        let hp2 = Double(HALF_PATCH_SIZE * HALF_PATCH_SIZE)
        for v in 0...vmax {
            umax[v] = cvRound((hp2 - Double(v * v)).squareRoot())
        }
        // Make sure we are symmetric
        var v0 = 0
        var v = HALF_PATCH_SIZE
        while v >= vmin {
            while umax[v0] == umax[v0 + 1] { v0 += 1 }
            umax[v] = v0
            v0 += 1
            v -= 1
        }
    }

    // MARK: operator()

    /// ORBextractor::operator()
    func extract(gray: UnsafePointer<UInt8>, width: Int, height: Int, stride: Int, lappingArea: (Int, Int))
        -> (keypoints: [ORBKeyPoint], descriptors: [UInt8], monoCount: Int) {
        if width <= 0 || height <= 0 { return ([], [], -1) }

        // Pre-compute the scale pyramid
        ComputePyramid(gray: gray, width: width, height: height, stride: stride)

        var allKeypoints = ComputeKeyPointsOctTree()

        var nkeypoints = 0
        for level in 0..<nLevels { nkeypoints += allKeypoints[level].count }
        if nkeypoints == 0 { return ([], [], 0) }

        var out = LappingSplit(nkeypoints: nkeypoints, lappingArea: lappingArea)

        for level in 0..<nLevels {
            let nkeypointsLevel = allKeypoints[level].count
            if nkeypointsLevel == 0 { continue }

            // preprocess the resized image
            let (w, h, src) = pyramid[level]
            var blurred = [UInt8](repeating: 0, count: w * h)
            src.withUnsafeBufferPointer { s in
                blurred.withUnsafeMutableBufferPointer { d in
                    orbcvSwift_gaussian_blur7(s.baseAddress!, d.baseAddress!, Int32(w), Int32(h), Int32(w), Int32(w))
                }
            }

            // Compute the descriptors
            let desc = computeDescriptors(image: blurred, step: w, keypoints: allKeypoints[level])

            out.add(level: level, scale: scaleFactors[level], keypoints: allKeypoints[level], descriptors: desc)
            allKeypoints[level] = []
        }
        return (out.keypoints, out.descriptors, out.monoIndex)
    }

    /// The end of operator(): scales the keypoints of each level to level 0 and puts those outside the
    /// lapping area first (monoIndex upwards) and those inside last (stereoIndex downwards).
    private struct LappingSplit {
        var keypoints: [ORBKeyPoint]
        var descriptors: [UInt8]
        var monoIndex = 0
        var stereoIndex: Int
        let lapX0: Float, lapX1: Float

        init(nkeypoints: Int, lappingArea: (Int, Int)) {
            keypoints = [ORBKeyPoint](repeating: ORBKeyPoint(x: 0, y: 0, angle: 0, octave: 0, response: 0, size: 0),
                                      count: nkeypoints)
            descriptors = [UInt8](repeating: 0, count: nkeypoints * 32)
            stereoIndex = nkeypoints - 1
            lapX0 = Float(lappingArea.0)
            lapX1 = Float(lappingArea.1)
        }

        /// The keypoints of one level (level coordinates) and their descriptors (32 bytes each), in order.
        mutating func add<K: RandomAccessCollection, D: RandomAccessCollection>(
            level: Int, scale: Float, keypoints levelKeypoints: K, descriptors desc: D)
            where K.Element == ORBKeyPoint, K.Index == Int, D.Element == UInt8, D.Index == Int {
            let k0 = levelKeypoints.startIndex, d0 = desc.startIndex
            for i in 0..<levelKeypoints.count {
                var kp = levelKeypoints[k0 + i]
                // Scale keypoint coordinates
                if level != 0 {
                    kp.x *= scale
                    kp.y *= scale
                }
                let dst: Int
                if kp.x >= lapX0 && kp.x <= lapX1 {
                    dst = stereoIndex
                    stereoIndex -= 1
                } else {
                    dst = monoIndex
                    monoIndex += 1
                }
                keypoints[dst] = kp
                for b in 0..<32 { descriptors[dst * 32 + b] = desc[d0 + i * 32 + b] }
            }
        }
    }

    // MARK: ComputePyramid

    /// ORBextractor::ComputePyramid (without the border padding)
    private func ComputePyramid(gray: UnsafePointer<UInt8>, width: Int, height: Int, stride: Int) {
        var levels: [(width: Int, height: Int, pixels: [UInt8])] = []
        levels.reserveCapacity(nLevels)
        for level in 0..<nLevels {
            let scale = invScaleFactors[level]
            let szW = cvRound(Float(width) * scale)
            let szH = cvRound(Float(height) * scale)
            var pixels = [UInt8](repeating: 0, count: max(szW, 0) * max(szH, 0))
            if level != 0 {
                // A level that rounds to 0 px stays empty (cv::resize would throw here, in the C++ too).
                let prev = levels[level - 1]
                if szW <= 0 || szH <= 0 || prev.width <= 0 || prev.height <= 0 {
                    levels.append((max(szW, 0), max(szH, 0), pixels))
                    continue
                }
                // Compute the resized image
                prev.pixels.withUnsafeBufferPointer { s in
                    pixels.withUnsafeMutableBufferPointer { d in
                        orbcvSwift_resize_linear(s.baseAddress!, Int32(prev.width), Int32(prev.height), Int32(prev.width),
                                                 d.baseAddress!, Int32(szW), Int32(szH), Int32(szW))
                    }
                }
            } else {
                pixels.withUnsafeMutableBufferPointer { d in
                    for y in 0..<szH {
                        (d.baseAddress! + y * szW).update(from: gray + y * stride, count: szW)
                    }
                }
            }
            levels.append((szW, szH, pixels))
        }
        pyramid = levels
    }

    // MARK: ComputeKeyPointsOctTree

    /// The cell grid of ComputeKeyPointsOctTree for one level; nil for a level too small for one cell.
    private struct CellGrid {
        let minBorderX: Int, minBorderY: Int, maxBorderX: Int, maxBorderY: Int
        let nCols: Int, nRows: Int, wCell: Int, hCell: Int

        init?(cols: Int, rows: Int) {
            let W: Float = 35
            minBorderX = EDGE_THRESHOLD - 3
            minBorderY = minBorderX
            maxBorderX = cols - EDGE_THRESHOLD + 3
            maxBorderY = rows - EDGE_THRESHOLD + 3

            let width = Float(maxBorderX - minBorderX)
            let height = Float(maxBorderY - minBorderY)

            // Levels too small for any cell give no keypoints. The C++ has no such check: it finds no keypoints
            // there either, or it crashes in DistributeOctTree (negative or zero nIni).
            if width <= 0 || height <= 0 { return nil }
            nCols = Int(width / W)
            nRows = Int(height / W)
            if nCols == 0 || nRows == 0 { return nil }
            wCell = Int((width / Float(nCols)).rounded(.up))
            hCell = Int((height / Float(nRows)).rounded(.up))
        }
    }

    /// ORBextractor::ComputeKeyPointsOctTree
    private func ComputeKeyPointsOctTree() -> [[ORBKeyPoint]] {
        var allKeypoints = [[ORBKeyPoint]](repeating: [], count: nLevels)

        for level in 0..<nLevels {
            guard let grid = CellGrid(cols: pyramid[level].width, rows: pyramid[level].height) else { continue }
            let vToDistributeKeys = detectFAST(level: pyramid[level], grid: grid)
            allKeypoints[level] = distributeLevel(level: level, grid: grid, keys: vToDistributeKeys)
        }

        // compute orientations
        for level in 0..<nLevels {
            let (w, _, pixels) = pyramid[level]
            pixels.withUnsafeBufferPointer { img in
                allKeypoints[level].withUnsafeMutableBufferPointer { kps in
                    if kps.isEmpty { return }
                    computeOrientation(image: img.baseAddress!, step: w, keypoints: kps.baseAddress!, count: kps.count)
                }
            }
        }
        return allKeypoints
    }

    /// The FAST part of ComputeKeyPointsOctTree's level body: the keys in the order the C++ appends them
    /// to vToDistributeKeys (x, y relative to minBorderX, minBorderY).
    private func detectFAST(level: (width: Int, height: Int, pixels: [UInt8]), grid: CellGrid) -> [RawKey] {
        let cols = level.width
        let minBorderX = grid.minBorderX, minBorderY = grid.minBorderY
        let maxBorderX = grid.maxBorderX, maxBorderY = grid.maxBorderY
        let wCell = grid.wCell, hCell = grid.hCell

        var vToDistributeKeys: [RawKey] = []
        vToDistributeKeys.reserveCapacity(nFeatures * 10)
        var fastBuf = [Float](repeating: 0, count: 3 * 512)

        level.pixels.withUnsafeBufferPointer { img in
            let base = img.baseAddress!
            for i in 0..<grid.nRows {
                let iniY = Float(minBorderY + i * hCell)
                var maxY = iniY + Float(hCell) + 6
                if iniY >= Float(maxBorderY - 3) { continue }
                if maxY > Float(maxBorderY) { maxY = Float(maxBorderY) }

                for j in 0..<grid.nCols {
                    let iniX = Float(minBorderX + j * wCell)
                    var maxX = iniX + Float(wCell) + 6
                    if iniX >= Float(maxBorderX - 6) { continue }
                    if maxX > Float(maxBorderX) { maxX = Float(maxBorderX) }

                    // The cell: rowRange(iniY, maxY).colRange(iniX, maxX), Range takes ints
                    let x0 = Int(iniX), y0 = Int(iniY)
                    let cellW = Int(maxX) - x0, cellH = Int(maxY) - y0
                    let cell = base + y0 * cols + x0

                    var n = runFAST(cell, cellW, cellH, cols, iniThFAST, &fastBuf)
                    if n == 0 {
                        n = runFAST(cell, cellW, cellH, cols, minThFAST, &fastBuf)
                    }
                    if n > 0 {
                        let dx = Float(j * wCell), dy = Float(i * hCell)
                        for k in 0..<n {
                            vToDistributeKeys.append(RawKey(x: fastBuf[3 * k] + dx,
                                                            y: fastBuf[3 * k + 1] + dy,
                                                            response: fastBuf[3 * k + 2]))
                        }
                    }
                }
            }
        }
        return vToDistributeKeys
    }

    /// The rest of ComputeKeyPointsOctTree's level body: DistributeOctTree, then the border added back and the
    /// octave and size set (angle still 0).
    private func distributeLevel(level: Int, grid: CellGrid, keys vToDistributeKeys: [RawKey]) -> [ORBKeyPoint] {
        let minBorderX = grid.minBorderX, minBorderY = grid.minBorderY
        let distributed = DistributeOctTree(vToDistributeKeys, minBorderX, grid.maxBorderX,
                                            minBorderY, grid.maxBorderY, featuresPerLevel[level], level)

        let scaledPatchSize = Int(Float(PATCH_SIZE) * scaleFactors[level])

        // Add border to coordinates and scale information
        var keypoints = [ORBKeyPoint]()
        keypoints.reserveCapacity(distributed.count)
        for k in distributed {
            keypoints.append(ORBKeyPoint(x: k.x + Float(minBorderX), y: k.y + Float(minBorderY), angle: 0,
                                         octave: level, response: k.response, size: Float(scaledPatchSize)))
        }
        return keypoints
    }

    /// cv::FAST(cell, keys, threshold, true): fills buf with x, y, response; returns the count.
    private func runFAST(_ cell: UnsafePointer<UInt8>, _ w: Int, _ h: Int, _ stride: Int, _ threshold: Int,
                         _ buf: inout [Float]) -> Int {
        var total = Int(orbcvSwift_fast(cell, Int32(w), Int32(h), Int32(stride), Int32(threshold),
                                   &buf, Int32(buf.count / 3)))
        if total * 3 > buf.count {
            buf = [Float](repeating: 0, count: total * 3)
            total = Int(orbcvSwift_fast(cell, Int32(w), Int32(h), Int32(stride), Int32(threshold),
                                   &buf, Int32(total)))
        }
        return total
    }

    // MARK: DistributeOctTree

    /// compareNodes: size first, then UL.x
    /// Arguments: (size, UL.x) of the two entries.
    private static func compareNodes(_ e1: (Int, Int), _ e2: (Int, Int)) -> Bool {
        if e1.0 < e2.0 { return true }
        else if e1.0 > e2.0 { return false }
        else { return e1.1 < e2.1 }
    }

    /// ORBextractor::DistributeOctTree
    private func DistributeOctTree(_ vToDistributeKeys: [RawKey], _ minX: Int, _ maxX: Int,
                                   _ minY: Int, _ maxY: Int, _ N: Int, _ level: Int) -> [RawKey] {
        // Compute how many initial nodes
        let nIni = Int((Float(maxX - minX) / Float(maxY - minY)).rounded(.toNearestOrAwayFromZero))
        // Width / height < 0.5 (e.g. a narrow portrait image): the C++ indexes an empty vector here and crashes.
        if nIni <= 0 { return [] }

        let hX = Float(maxX - minX) / Float(nIni)

        var lNodes = NodeList()
        var vpIniNodes = [Int](repeating: 0, count: nIni)

        for i in 0..<nIni {
            var ni = ExtractorNode()
            // cv::Point2i(float, int) truncates
            ni.UL = Point2i(x: Int(hX * Float(i)), y: 0)
            ni.UR = Point2i(x: Int(hX * Float(i + 1)), y: 0)
            ni.BL = Point2i(x: ni.UL.x, y: maxY - minY)
            ni.BR = Point2i(x: ni.UR.x, y: maxY - minY)
            vpIniNodes[i] = lNodes.pushBack(ni)
        }

        // Associate points to childs
        for i in 0..<vToDistributeKeys.count {
            let kp = vToDistributeKeys[i]
            lNodes.nodes[vpIniNodes[Int(kp.x / hX)]].vKeys.append(Int32(i))
        }

        var lit = lNodes.head
        while lit != -1 {
            let sz = lNodes.nodes[lit].vKeys.count
            if sz == 1 {
                lNodes.nodes[lit].bNoMore = true
                lit = lNodes.next[lit]
            } else if sz == 0 {
                lit = lNodes.erase(lit)
            } else {
                lit = lNodes.next[lit]
            }
        }

        var bFinish = false
        var vSizeAndPointerToNode: [(Int, Int)] = []   // (size, node index)
        vSizeAndPointerToNode.reserveCapacity(lNodes.count * 4)

        /// The "add childs if they contain points" blocks of the C++ (one per child).
        func addChilds(_ kids: (ExtractorNode, ExtractorNode, ExtractorNode, ExtractorNode),
                       countToExpand: Bool, _ nToExpand: inout Int) {
            for n in [kids.0, kids.1, kids.2, kids.3] where n.vKeys.count > 0 {
                let size = n.vKeys.count
                let idx = lNodes.pushFront(n)
                if size > 1 {
                    if countToExpand { nToExpand += 1 }
                    vSizeAndPointerToNode.append((size, idx))
                }
            }
        }

        while !bFinish {
            var prevSize = lNodes.count

            lit = lNodes.head

            var nToExpand = 0

            vSizeAndPointerToNode.removeAll(keepingCapacity: true)

            while lit != -1 {
                if lNodes.nodes[lit].bNoMore {
                    // If node only contains one point do not subdivide and continue
                    lit = lNodes.next[lit]
                    continue
                } else {
                    // If more than one point, subdivide
                    let kids = lNodes.nodes[lit].DivideNode(vToDistributeKeys)
                    // Add childs if they contain points
                    addChilds(kids, countToExpand: true, &nToExpand)
                    lit = lNodes.erase(lit)
                    continue
                }
            }

            // Finish if there are more nodes than required features
            // or all nodes contain just one point
            if lNodes.count >= N || lNodes.count == prevSize {
                bFinish = true
            } else if lNodes.count + nToExpand * 3 > N {
                while !bFinish {
                    prevSize = lNodes.count

                    var vPrevSizeAndPointerToNode = vSizeAndPointerToNode
                    vSizeAndPointerToNode.removeAll(keepingCapacity: true)

                    // sort(vPrev.begin(), vPrev.end(), compareNodes), with libc++'s algorithm
                    let nodesRef = lNodes.nodes
                    let ulx = { (e: (Int, Int)) in nodesRef[e.1].UL.x }
                    libcxxSort(&vPrevSizeAndPointerToNode) { e1, e2 in
                        ORBExtractor.compareNodes((e1.0, ulx(e1)), (e2.0, ulx(e2)))
                    }

                    var j = vPrevSizeAndPointerToNode.count - 1
                    while j >= 0 {
                        let nodeIdx = vPrevSizeAndPointerToNode[j].1
                        let kids = lNodes.nodes[nodeIdx].DivideNode(vToDistributeKeys)
                        var unused = 0
                        addChilds(kids, countToExpand: false, &unused)

                        _ = lNodes.erase(nodeIdx)

                        if lNodes.count >= N { break }
                        j -= 1
                    }

                    if lNodes.count >= N || lNodes.count == prevSize {
                        bFinish = true
                    }
                }
            }
        }

        // Retain the best point in each node
        var vResultKeys: [RawKey] = []
        vResultKeys.reserveCapacity(nFeatures)
        lit = lNodes.head
        while lit != -1 {
            let vNodeKeys = lNodes.nodes[lit].vKeys
            var best = vToDistributeKeys[Int(vNodeKeys[0])]
            var maxResponse = best.response
            for k in 1..<max(vNodeKeys.count, 1) {
                let cand = vToDistributeKeys[Int(vNodeKeys[k])]
                if cand.response > maxResponse {
                    best = cand
                    maxResponse = cand.response
                }
            }
            vResultKeys.append(best)
            lit = lNodes.next[lit]
        }
        return vResultKeys
    }

    // MARK: orientation

    /// IC_Angle (the C++ loop: the centre line, then for each v = 1...HALF_PATCH_SIZE the two lines +-v
    /// over u = -d...d).
    private func IC_Angle(_ image: UnsafePointer<UInt8>, step: Int, x: Float, y: Float) -> Float {
        var m_01 = 0, m_10 = 0

        let center = image + (cvRound(y) * step + cvRound(x))

        // Treat the center line differently, v=0
        for u in -HALF_PATCH_SIZE...HALF_PATCH_SIZE {
            m_10 += u * Int(center[u])
        }

        // Go line by line in the circuI853lar patch
        for v in 1...HALF_PATCH_SIZE {
            // Proceed over the two lines
            var v_sum = 0
            let d = umax[v]
            for u in -d...d {
                let val_plus = Int(center[u + v * step]), val_minus = Int(center[u - v * step])
                v_sum += (val_plus - val_minus)
                m_10 += u * (val_plus + val_minus)
            }
            m_01 += v * v_sum
        }

        return orbcvSwift_fast_atan2(Float(m_01), Float(m_10))
    }

    /// computeOrientation, for `count` keypoints of one level (image: the level, row stride step).
    private func computeOrientation(image: UnsafePointer<UInt8>, step: Int,
                                    keypoints: UnsafeMutablePointer<ORBKeyPoint>, count: Int) {
        for i in 0..<count {
            keypoints[i].angle = IC_Angle(image, step: step, x: keypoints[i].x, y: keypoints[i].y)
        }
    }

    // MARK: descriptors

    /// factorPI = (float)(CV_PI/180.f): the division is done in double
    private static let factorPI = Float(Double.pi / 180.0)

    /// computeDescriptors (with computeOrbDescriptor): 32 bytes per keypoint.
    private func computeDescriptors(image: [UInt8], step: Int, keypoints: [ORBKeyPoint]) -> [UInt8] {
        var descriptors = [UInt8](repeating: 0, count: keypoints.count * 32)
        if keypoints.isEmpty { return descriptors }
        image.withUnsafeBufferPointer { img in
            keypoints.withUnsafeBufferPointer { kps in
                descriptors.withUnsafeMutableBufferPointer { out in
                    computeDescriptors(image: img.baseAddress!, step: step, keypoints: kps.baseAddress!,
                                       count: kps.count, descriptors: out.baseAddress!)
                }
            }
        }
        return descriptors
    }

    /// computeDescriptors for `count` keypoints, written to descriptors (32 bytes each).
    private func computeDescriptors(image: UnsafePointer<UInt8>, step: Int, keypoints: UnsafePointer<ORBKeyPoint>,
                                    count: Int, descriptors: UnsafeMutablePointer<UInt8>) {
        patternX.withUnsafeBufferPointer { px in
            patternY.withUnsafeBufferPointer { py in
                for i in 0..<count {
                    computeOrbDescriptor(keypoints[i], image, step, px.baseAddress!, py.baseAddress!,
                                         descriptors + i * 32)
                }
            }
        }
    }

    /// computeOrbDescriptor
    @inline(__always)
    private func computeOrbDescriptor(_ kpt: ORBKeyPoint, _ img: UnsafePointer<UInt8>, _ step: Int,
                                      _ px: UnsafePointer<Float>, _ py: UnsafePointer<Float>,
                                      _ desc: UnsafeMutablePointer<UInt8>) {
        let angle = kpt.angle * ORBExtractor.factorPI
        // (float)cos(angle), (float)sin(angle): clang turns the pair into one __sincosf_stret call, whose
        // results differ from separate cosf / sinf in the last bit for about 0.14 % of all angles. Called
        // directly so the result does not depend on the Swift optimiser (a -Onone build calls cosf / sinf).
        let sc = __sincosf_stret(angle)
        let a = sc.__cosval, b = sc.__sinval

        let center = img + (cvRound(kpt.y) * step + cvRound(kpt.x))

        @inline(__always) func GET_VALUE(_ idx: Int) -> Int {
            let x = px[idx], y = py[idx]
            return Int(center[cvRound(ORBExtractor.mulAdd(x, b, y, a)) * step + cvRound(ORBExtractor.mulSub(x, a, y, b))])
        }

        for i in 0..<32 {
            let o = i * 16
            var val = 0
            for bit in 0..<8 {
                let t0 = GET_VALUE(o + 2 * bit), t1 = GET_VALUE(o + 2 * bit + 1)
                val |= (t0 < t1 ? 1 : 0) << bit
            }
            desc[i] = UInt8(val)
        }
    }

    // pattern.x*b + pattern.y*a and pattern.x*a - pattern.y*b: clang (arm64, -O3) fuses these into
    // one fused multiply-add each, fma(x, b, y*a) and fma(x, a, -(y*b)) (fmul + fmadd, fnmul + fmadd
    // in the disassembly). Rarely matters, but it can: at angle 2.3596497 the point (7, 12) gives
    // 6.5000005 fused and 6.5 plain, which cvRound makes 7 and 6.
    @inline(__always) private static func mulAdd(_ x: Float, _ b: Float, _ y: Float, _ a: Float) -> Float {
        (y * a).addingProduct(x, b)
    }
    @inline(__always) private static func mulSub(_ x: Float, _ a: Float, _ y: Float, _ b: Float) -> Float {
        (-(y * b)).addingProduct(x, a)
    }
}

// MARK: - libc++ std::sort

/// std::sort(first, last, comp) of libc++ (<__algorithm/sort.h>, introsort without the branchless /
/// bitset variants, which libc++ takes only for arithmetic element types with std::less/greater),
/// ported so that equal elements end up in the same order as in ORB-SLAM3 built with libc++.
/// Generic: used by the extractor for (size, node index) pairs and by the rest of the port wherever
/// the order of ties of a std::sort can matter (see PORTING.md). `less` is the C++ comparator.
func libcxxSort<T>(_ a: inout [T], _ less: (T, T) -> Bool) {
    libcxxSort(&a, 0, a.count, less)
}

/// std::sort(begin + first, begin + last, comp) of libc++: sorts the index range [first, last).
func libcxxSort<T>(_ a: inout [T], _ first: Int, _ last: Int, _ less: (T, T) -> Bool) {
    precondition(first >= 0 && first <= last && last <= a.count, "libcxxSort: bad range")
    if last - first <= 1 { return }
    // libc++: __depth_limit = 2 * __log2i(last - first)
    var n = last - first
    var log2 = 0
    while n > 1 { n >>= 1; log2 += 1 }
    libcxxIntrosort(&a, first, last, less, 2 * log2, true)
}

private func libcxxSort3<T>(_ a: inout [T], _ x: Int, _ y: Int, _ z: Int,
                         _ c: (T, T) -> Bool) {
    if !c(a[y], a[x]) {
        if !c(a[z], a[y]) { return }
        a.swapAt(y, z)
        if c(a[y], a[x]) { a.swapAt(x, y) }
        return
    }
    if c(a[z], a[y]) {
        a.swapAt(x, z)
        return
    }
    a.swapAt(x, y)
    if c(a[z], a[y]) { a.swapAt(y, z) }
}

private func libcxxSort4<T>(_ a: inout [T], _ x1: Int, _ x2: Int, _ x3: Int, _ x4: Int,
                         _ c: (T, T) -> Bool) {
    libcxxSort3(&a, x1, x2, x3, c)
    if c(a[x4], a[x3]) {
        a.swapAt(x3, x4)
        if c(a[x3], a[x2]) {
            a.swapAt(x2, x3)
            if c(a[x2], a[x1]) { a.swapAt(x1, x2) }
        }
    }
}

private func libcxxSort5<T>(_ a: inout [T], _ x1: Int, _ x2: Int, _ x3: Int, _ x4: Int, _ x5: Int,
                         _ c: (T, T) -> Bool) {
    libcxxSort4(&a, x1, x2, x3, x4, c)
    if c(a[x5], a[x4]) {
        a.swapAt(x4, x5)
        if c(a[x4], a[x3]) {
            a.swapAt(x3, x4)
            if c(a[x3], a[x2]) {
                a.swapAt(x2, x3)
                if c(a[x2], a[x1]) { a.swapAt(x1, x2) }
            }
        }
    }
}

private func libcxxInsertionSort<T>(_ a: inout [T], _ first: Int, _ last: Int,
                                 _ c: (T, T) -> Bool) {
    if first == last { return }
    var i = first + 1
    while i != last {
        var j = i - 1
        if c(a[i], a[j]) {
            let t = a[i]
            var k = j
            j = i
            repeat {
                a[j] = a[k]
                j = k
                if j == first { break }
                k -= 1
            } while c(t, a[k])
            a[j] = t
        }
        i += 1
    }
}

private func libcxxInsertionSortUnguarded<T>(_ a: inout [T], _ first: Int, _ last: Int,
                                          _ c: (T, T) -> Bool) {
    if first == last { return }
    var i = first + 1
    while i != last {
        var j = i - 1
        if c(a[i], a[j]) {
            let t = a[i]
            var k = j
            j = i
            repeat {
                a[j] = a[k]
                j = k
                k -= 1
            } while c(t, a[k])
            a[j] = t
        }
        i += 1
    }
}

private func libcxxInsertionSortIncomplete<T>(_ a: inout [T], _ first: Int, _ last: Int,
                                           _ c: (T, T) -> Bool) -> Bool {
    switch last - first {
    case 0, 1:
        return true
    case 2:
        if c(a[last - 1], a[first]) { a.swapAt(first, last - 1) }
        return true
    case 3:
        libcxxSort3(&a, first, first + 1, last - 1, c)
        return true
    case 4:
        libcxxSort4(&a, first, first + 1, first + 2, last - 1, c)
        return true
    case 5:
        libcxxSort5(&a, first, first + 1, first + 2, first + 3, last - 1, c)
        return true
    default:
        break
    }
    var j = first + 2
    libcxxSort3(&a, first, first + 1, j, c)
    let limit = 8
    var count = 0
    var i = j + 1
    while i != last {
        if c(a[i], a[j]) {
            let t = a[i]
            var k = j
            j = i
            repeat {
                a[j] = a[k]
                j = k
                if j == first { break }
                k -= 1
            } while c(t, a[k])
            a[j] = t
            count += 1
            if count == limit {
                i += 1
                return i == last
            }
        }
        j = i
        i += 1
    }
    return true
}

private func libcxxPartitionWithEqualsOnRight<T>(_ a: inout [T], _ firstIn: Int, _ lastIn: Int,
                                              _ c: (T, T) -> Bool) -> (Int, Bool) {
    var first = firstIn, last = lastIn
    let begin = first
    let pivot = a[first]
    repeat { first += 1 } while c(a[first], pivot)
    if begin == first - 1 {
        while first < last {
            last -= 1
            if c(a[last], pivot) { break }
        }
    } else {
        repeat { last -= 1 } while !c(a[last], pivot)
    }
    let alreadyPartitioned = first >= last
    while first < last {
        a.swapAt(first, last)
        repeat { first += 1 } while c(a[first], pivot)
        repeat { last -= 1 } while !c(a[last], pivot)
    }
    let pivotPos = first - 1
    if begin != pivotPos { a[begin] = a[pivotPos] }
    a[pivotPos] = pivot
    return (pivotPos, alreadyPartitioned)
}

private func libcxxPartitionWithEqualsOnLeft<T>(_ a: inout [T], _ firstIn: Int, _ lastIn: Int,
                                             _ c: (T, T) -> Bool) -> Int {
    var first = firstIn, last = lastIn
    let begin = first
    let pivot = a[first]
    if c(pivot, a[last - 1]) {
        repeat { first += 1 } while !c(pivot, a[first])
    } else {
        first += 1
        while first < last && !c(pivot, a[first]) { first += 1 }
    }
    if first < last {
        repeat { last -= 1 } while c(pivot, a[last])
    }
    while first < last {
        a.swapAt(first, last)
        repeat { first += 1 } while !c(pivot, a[first])
        repeat { last -= 1 } while c(pivot, a[last])
    }
    let pivotPos = first - 1
    if begin != pivotPos { a[begin] = a[pivotPos] }
    a[pivotPos] = pivot
    return first
}

private func libcxxIntrosort<T>(_ a: inout [T], _ firstIn: Int, _ lastIn: Int,
                             _ c: (T, T) -> Bool, _ depthIn: Int, _ leftmostIn: Bool) {
    var first = firstIn, last = lastIn, depth = depthIn, leftmost = leftmostIn
    let limit = 24
    let nintherThreshold = 128
    while true {
        let len = last - first
        switch len {
        case 0, 1:
            return
        case 2:
            if c(a[last - 1], a[first]) { a.swapAt(first, last - 1) }
            return
        case 3:
            libcxxSort3(&a, first, first + 1, last - 1, c)
            return
        case 4:
            libcxxSort4(&a, first, first + 1, first + 2, last - 1, c)
            return
        case 5:
            libcxxSort5(&a, first, first + 1, first + 2, first + 3, last - 1, c)
            return
        default:
            break
        }
        if len < limit {
            if leftmost {
                libcxxInsertionSort(&a, first, last, c)
            } else {
                libcxxInsertionSortUnguarded(&a, first, last, c)
            }
            return
        }
        if depth == 0 {
            // Fallback to heap sort as Introsort suggests (rarely reached, but ported exactly too).
            libcxxHeapSort(&a, first, last, c)
            return
        }
        depth -= 1
        let halfLen = len / 2
        if len > nintherThreshold {
            libcxxSort3(&a, first, first + halfLen, last - 1, c)
            libcxxSort3(&a, first + 1, first + (halfLen - 1), last - 2, c)
            libcxxSort3(&a, first + 2, first + (halfLen + 1), last - 3, c)
            libcxxSort3(&a, first + (halfLen - 1), first + halfLen, first + (halfLen + 1), c)
            a.swapAt(first, first + halfLen)
        } else {
            libcxxSort3(&a, first + halfLen, first, last - 1, c)
        }
        if !leftmost && !c(a[first - 1], a[first]) {
            first = libcxxPartitionWithEqualsOnLeft(&a, first, last, c)
            continue
        }
        let ret = libcxxPartitionWithEqualsOnRight(&a, first, last, c)
        var i = ret.0
        if ret.1 {
            let fs = libcxxInsertionSortIncomplete(&a, first, i, c)
            if libcxxInsertionSortIncomplete(&a, i + 1, last, c) {
                if fs { return }
                last = i
                continue
            } else {
                if fs {
                    i += 1
                    first = i
                    continue
                }
            }
        }
        libcxxIntrosort(&a, first, i, c, depth, leftmost)
        leftmost = false
        i += 1
        first = i
    }
}

/// libc++ __partial_sort(first, last, last): __make_heap, then __sort_heap. The elements are not
/// arithmetic, so libc++ takes the "check if the right child exists" variant of __sift_down.
private func libcxxHeapSort<T>(_ a: inout [T], _ first: Int, _ last: Int,
                            _ c: (T, T) -> Bool) {
    let n = last - first
    if n == 0 { return }
    // __make_heap
    if n > 1 {
        var start = (n - 2) / 2
        while start >= 0 {
            libcxxSiftDown(&a, first, c, n, start)
            start -= 1
        }
    }
    // __sort_heap
    var len = n
    while len > 1 {
        libcxxPopHeap(&a, first, first + len, c, len)
        len -= 1
    }
}

/// libc++ __sift_down (indices relative to first).
private func libcxxSiftDown<T>(_ a: inout [T], _ first: Int, _ c: (T, T) -> Bool,
                            _ len: Int, _ startIn: Int) {
    var start = startIn
    var child = start
    if len < 2 || (len - 2) / 2 < child { return }
    child = 2 * child + 1
    if child + 1 < len && c(a[first + child], a[first + child + 1]) { child += 1 }
    // check if we are in heap-order
    if c(a[first + child], a[first + start]) { return }
    let top = a[first + start]
    repeat {
        a[first + start] = a[first + child]
        start = child
        if (len - 2) / 2 < child { break }
        child = 2 * child + 1
        if child + 1 < len && c(a[first + child], a[first + child + 1]) { child += 1 }
    } while !c(a[first + child], top)
    a[first + start] = top
}

/// libc++ __floyd_sift_down: moves the hole at first down to a leaf; returns the hole's index.
private func libcxxFloydSiftDown<T>(_ a: inout [T], _ first: Int, _ c: (T, T) -> Bool,
                                 _ len: Int) -> Int {
    var hole = first
    var childI = first
    var child = 0
    while true {
        childI += child + 1
        child = 2 * child + 1
        if child + 1 < len && c(a[childI], a[childI + 1]) {
            childI += 1
            child += 1
        }
        a[hole] = a[childI]
        hole = childI
        if child > (len - 2) / 2 { return hole }
    }
}

/// libc++ __sift_up on [first, last) of length len.
private func libcxxSiftUp<T>(_ a: inout [T], _ first: Int, _ lastIn: Int, _ c: (T, T) -> Bool,
                          _ lenIn: Int) {
    var last = lastIn, len = lenIn
    if len > 1 {
        len = (len - 2) / 2
        var ptr = first + len
        last -= 1
        if c(a[ptr], a[last]) {
            let t = a[last]
            repeat {
                a[last] = a[ptr]
                last = ptr
                if len == 0 { break }
                len = (len - 1) / 2
                ptr = first + len
            } while c(a[ptr], t)
            a[last] = t
        }
    }
}

/// libc++ __pop_heap: moves the top to last - 1 and restores the heap on [first, last - 1).
private func libcxxPopHeap<T>(_ a: inout [T], _ first: Int, _ lastIn: Int, _ c: (T, T) -> Bool,
                           _ len: Int) {
    var last = lastIn
    if len > 1 {
        let top = a[first]
        var hole = libcxxFloydSiftDown(&a, first, c, len)
        last -= 1
        if hole == last {
            a[hole] = top
        } else {
            a[hole] = a[last]
            hole += 1
            a[last] = top
            libcxxSiftUp(&a, first, hole, c, hole - first)
        }
    }
}
