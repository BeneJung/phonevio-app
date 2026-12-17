//
//  main.swift  (scripts/stereo_check)
//  phonevio: check of OrbSlamSwift/FrameStereo.swift against the original ORB-SLAM3 C++.
//
//  Reads the case files the oracle (oracle.cpp) wrote: the images that the C++ Frame got (EuRoC
//  stereo pairs already rectified by the C++ Settings maps, TUM-VI pairs after CLAHE, TUM RGB-D grey
//  images after cvtColor and the raw 16-bit depth) and the C++ results. For each case it runs the
//  port's ORBExtractor on the same images (lapping area {0, 0} for stereo / RGB-D, the
//  KannalaBrandt8 lapping areas for fisheye) and the functions of FrameStereo.swift, writes the
//  same out.* sections and compares them byte for byte with the C++ ones:
//    keypoints, descriptors, pyramid hashes (input sanity), N / Nleft / Nright / monoLeft / monoRight,
//    mvuRight, mvDepth, mvLeftToRightMatch, mvRightToLeftMatch, mvStereo3Dpoints (matched ones),
//    the vconcat descriptors, mTlr / mTrl, the Frame statics and mb, mGrid / mGridRight,
//    GetFeaturesInArea (both cameras), UnprojectStereo / UnprojectStereoFishEye, isInFrustum on
//    map points under three poses (Frame.isInFrustum of the port for Nleft == -1,
//    frameIsInFrustumStereo for fisheye), the converted depth image (hash) and mDepthMapFactor.
//  Rectification (Settings::precomputeRectificationMaps + cv::remap), CLAHE and cvtColor are not
//  part of this block: the Swift side uses the C++-prepared images as input.
//
//  Targeted cases (modes 3-5: knnMatch, hand-made ComputeStereoMatches, grid) and coverage counters
//  are at the end of the file. A NaN against a NaN of the other sign counts as equal.
//
//  Usage: stereo_check <workdir>     exit 0 only if every section of every case is identical.
//
//  This program uses a translation of ORB-SLAM3 and is therefore under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

// MARK: - sections

struct Section { var kind: Int32; var data: [UInt8] }

func readSections(_ path: String) -> [String: Section] {
    guard let d = FileManager.default.contents(atPath: path) else { fatalError("cannot read \(path)") }
    let b = [UInt8](d)
    var off = 0
    func i32() -> Int32 {
        var v: Int32 = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: b[off..<(off + 4)]) }
        off += 4
        return v
    }
    var out: [String: Section] = [:]
    while off < b.count {
        let n = Int(i32())
        let name = String(decoding: b[off..<(off + n)], as: UTF8.self); off += n
        let kind = i32()
        let sz = Int(i32())
        out[name] = Section(kind: kind, data: Array(b[off..<(off + sz)])); off += sz
    }
    return out
}

struct Reader {
    let b: [UInt8]; var off = 0
    init(_ s: Section) { b = s.data }
    var atEnd: Bool { off >= b.count }
    mutating func i() -> Int {
        var v: Int32 = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: b[off..<(off + 4)]) }
        off += 4
        return Int(v)
    }
    mutating func f() -> Float {
        var v: Float = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: b[off..<(off + 4)]) }
        off += 4
        return v
    }
    mutating func bytes(_ n: Int) -> [UInt8] { let r = Array(b[off..<(off + n)]); off += n; return r }
    mutating func v3() -> Vector3f { let x = f(), y = f(), z = f(); return Vector3f(x, y, z) }
    mutating func m3() -> Matrix3f {
        var m = Matrix3f()
        for r in 0..<3 { for c in 0..<3 { m[r: r, c: c] = f() } }
        return m
    }
}

struct Writer {
    var b: [UInt8] = []
    mutating func i(_ v: Int) { var x = Int32(truncatingIfNeeded: v); withUnsafeBytes(of: &x) { b.append(contentsOf: $0) } }
    mutating func f(_ v: Float) { var x = v; withUnsafeBytes(of: &x) { b.append(contentsOf: $0) } }
    mutating func u64(_ v: UInt64) { var x = v; withUnsafeBytes(of: &x) { b.append(contentsOf: $0) } }
    mutating func raw(_ a: [UInt8]) { b.append(contentsOf: a) }
    mutating func v3(_ v: Vector3f) { f(v.x); f(v.y); f(v.z) }
    mutating func m3(_ m: Matrix3f) { for r in 0..<3 { for c in 0..<3 { f(m[r: r, c: c]) } } }
}

func fnv(_ h0: UInt64, _ p: UnsafeRawBufferPointer) -> UInt64 {
    var h = h0
    for c in p { h ^= UInt64(c); h = h &* 1099511628211 }
    return h
}

// MARK: - helpers

func writeKeys(_ k: [ORBKeyPoint]) -> [UInt8] {
    var w = Writer()
    for kp in k { w.f(kp.x); w.f(kp.y); w.f(kp.angle); w.f(kp.response); w.f(kp.size); w.i(kp.octave) }
    return w.b
}

func pyramidHash(_ e: ORBExtractor) -> [UInt8] {
    var w = Writer()
    for lev in e.pyramid {
        let h = lev.pixels.withUnsafeBytes { fnv(1469598103934665603, $0) }
        w.i(lev.width); w.i(lev.height); w.u64(h)
    }
    return w.b
}

func writeGrid(_ g: [[Int]]) -> [UInt8] {
    var w = Writer()
    for c in g { w.i(c.count); for v in c { w.i(v) } }
    return w.b
}

func readImage8(_ s: Section) -> (Int, Int, [UInt8]) {
    var r = Reader(s)
    let w = r.i(), h = r.i()
    return (w, h, r.bytes(w * h))
}

var extractorCache: [String: ORBExtractor] = [:]
func extractor(_ orb: [Float], _ which: String) -> ORBExtractor {
    let key = "\(orb) \(which)"
    if let e = extractorCache[key] { return e }
    let e = ORBExtractor(nFeatures: Int(orb[0]), scaleFactor: orb[4], nLevels: Int(orb[1]),
                         iniThFAST: Int(orb[2]), minThFAST: Int(orb[3]))
    extractorCache[key] = e
    return e
}

func extract(_ e: ORBExtractor, _ img: (Int, Int, [UInt8]), _ lap: (Int, Int)) -> (keys: [ORBKeyPoint], desc: [UInt8], mono: Int) {
    img.2.withUnsafeBufferPointer { p in
        let r = e.extract(gray: p.baseAddress!, width: img.0, height: img.1, stride: img.0, lappingArea: lap)
        return (r.keypoints, r.descriptors, r.monoCount)
    }
}

func floats(_ s: Section) -> [Float] {
    var r = Reader(s); var a: [Float] = []
    while !r.atEnd { a.append(r.f()) }
    return a
}

// MARK: - comparison

var nCasesFailed = 0
/// Coverage counters (what the compared values exercised).
var stat: [String: Int] = [:]
var nSectionsCompared = 0
var sectionStats: [String: Int] = [:]
var maxFloatDiff: [String: Float] = [:]

func compare(_ caseName: String, _ cpp: [String: Section], _ sw: [String: [UInt8]]) -> Bool {
    var ok = true
    for name in cpp.keys.sorted() where name.hasPrefix("out.") {
        let c = cpp[name]!
        guard let s = sw[name] else {
            print("  [\(caseName)] \(name): not computed by the Swift side"); ok = false; continue
        }
        nSectionsCompared += 1
        sectionStats[name, default: 0] += 1
        if c.data == s { continue }
        // A NaN against a NaN of other sign or payload counts as equal (seen only for map points at
        // infinity from +inf depth: the C++ gets -NaN where Eigen's contracted fmsub negates a NaN).
        if c.data.count == s.count && c.data.count % 4 == 0 {
            var onlyNaN = true, nNaN = 0
            for k in stride(from: 0, to: s.count, by: 4) where c.data[k..<(k + 4)] != s[k..<(k + 4)] {
                var a: UInt32 = 0, b: UInt32 = 0
                withUnsafeMutableBytes(of: &a) { $0.copyBytes(from: c.data[k..<(k + 4)]) }
                withUnsafeMutableBytes(of: &b) { $0.copyBytes(from: s[k..<(k + 4)]) }
                if Float(bitPattern: a).isNaN && Float(bitPattern: b).isNaN { nNaN += 1 } else { onlyNaN = false; break }
            }
            if onlyNaN { stat["NaN against NaN of another sign (treated as equal)", default: 0] += nNaN; continue }
        }
        ok = false
        if c.kind == 1 && c.data.count == s.count {
            var nd = 0; var md: Float = 0
            for k in stride(from: 0, to: s.count, by: 4) {
                if c.data[k..<(k + 4)] != s[k..<(k + 4)] {
                    nd += 1
                    var a: Float = 0, b: Float = 0
                    withUnsafeMutableBytes(of: &a) { $0.copyBytes(from: c.data[k..<(k + 4)]) }
                    withUnsafeMutableBytes(of: &b) { $0.copyBytes(from: s[k..<(k + 4)]) }
                    md = max(md, abs(a - b))
                }
            }
            maxFloatDiff[name] = max(maxFloatDiff[name] ?? 0, md)
            print("  [\(caseName)] \(name): \(nd) of \(s.count / 4) floats differ, max |diff| \(md)")
        } else {
            var first = -1
            for k in 0..<min(c.data.count, s.count) where c.data[k] != s[k] { first = k; break }
            var detail = ""
            if first >= 0 {
                let k = first & ~3
                var a: UInt32 = 0, b: UInt32 = 0
                withUnsafeMutableBytes(of: &a) { $0.copyBytes(from: c.data[k..<(k + 4)]) }
                withUnsafeMutableBytes(of: &b) { $0.copyBytes(from: s[k..<(k + 4)]) }
                detail = String(format: " (word C++ 0x%08x = %g, Swift 0x%08x = %g)", a, Float(bitPattern: a), b, Float(bitPattern: b))
            }
            print("  [\(caseName)] \(name): differs (C++ \(c.data.count) bytes, Swift \(s.count) bytes, first difference at byte \(first))\(detail)")
        }
    }
    for name in sw.keys.sorted() where cpp[name] == nil {
        print("  [\(caseName)] \(name): computed by Swift but absent in the C++ output"); ok = false
    }
    return ok
}

// MARK: - per case

func setStatics(_ fx: Float, _ fy: Float, _ cx: Float, _ cy: Float, _ width: Int, _ height: Int) {
    // Frame::ComputeImageBounds with zero distortion and the first-frame statics of the constructors.
    Frame.mnMinX = 0.0; Frame.mnMaxX = Float(width); Frame.mnMinY = 0.0; Frame.mnMaxY = Float(height)
    Frame.mfGridElementWidthInv = Float(FRAME_GRID_COLS) / (Frame.mnMaxX - Frame.mnMinX)
    Frame.mfGridElementHeightInv = Float(FRAME_GRID_ROWS) / (Frame.mnMaxY - Frame.mnMinY)
    Frame.fx = fx; Frame.fy = fy; Frame.cx = cx; Frame.cy = cy
    Frame.invfx = 1.0 / fx; Frame.invfy = 1.0 / fy
}

func staticsSection(_ mb: Float) -> [UInt8] {
    var w = Writer()
    for v in [Frame.fx, Frame.fy, Frame.cx, Frame.cy, Frame.invfx, Frame.invfy, Frame.mnMinX, Frame.mnMaxX,
              Frame.mnMinY, Frame.mnMaxY, Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv, mb] { w.f(v) }
    return w.b
}

func areaSection(_ cpp: [String: Section], _ N: Int, _ Nleft: Int, _ keys: [ORBKeyPoint], _ keysUn: [ORBKeyPoint],
                 _ keysR: [ORBKeyPoint], _ grid: [[Int]], _ gridR: [[Int]]) -> [UInt8] {
    var r = Reader(cpp["in.queries"]!)
    var w = Writer()
    while !r.atEnd {
        let x = r.f(), y = r.f(), rad = r.f(), mn = r.i(), mx = r.i(), br = r.i()
        let v = frameGetFeaturesInArea(x, y, rad, mn, mx, br != 0, N, Nleft, keys, keysUn, keysR, grid, gridR,
                                       Frame.mnMinX, Frame.mnMinY, Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv)
        areaReason(x, y, rad, mn, mx, br != 0, v.count)
        w.i(v.count); for i in v { w.i(i) }
        stat["GetFeaturesInArea queries", default: 0] += 1
        stat["GetFeaturesInArea indices returned", default: 0] += v.count
    }
    return w.b
}

/// isInFrustum on the oracle's map points under its three poses. fisheye: frameIsInFrustumStereo;
/// otherwise the port's Frame.isInFrustum (Nleft == -1 branch).
func frustumSection(_ cpp: [String: Section], _ fr: Frame, _ fisheye: Bool, _ cam2: GeometricCamera?,
                    _ Tlr: Sophus.SE3f, _ Trl: Sophus.SE3f) -> [UInt8] {
    let map = Map()
    var mps: [MapPoint] = []
    var rm = Reader(cpp["in.mps"]!)
    while !rm.atEnd {
        let pos = rm.v3(), nrm = rm.v3(), mx = rm.f(), mn = rm.f()
        let mp = MapPoint(pos, map, fr, 0)
        mp.mWorldPos = pos; mp.mNormalVector = nrm; mp.mfMaxDistance = mx; mp.mfMinDistance = mn
        mps.append(mp)
    }
    var rp = Reader(cpp["out.frustum"]!)
    var w = Writer()
    while !rp.atEnd {
        let Rcw = rp.m3(), tcw = rp.v3(), Rwc = rp.m3(), Ow = rp.v3()
        fr.mRcw = Rcw; fr.mtcw = tcw; fr.mRwc = Rwc; fr.mOw = Ow
        w.m3(Rcw); w.v3(tcw); w.m3(Rwc); w.v3(Ow)
        rp.off += mps.count * 52
        for mp in mps {
            mp.mTrackProjX = -777; mp.mTrackProjY = -777; mp.mTrackProjXR = -777; mp.mTrackProjYR = -777
            mp.mTrackDepth = -777; mp.mTrackDepthR = -777; mp.mTrackViewCos = -777; mp.mTrackViewCosR = -777
            mp.mnTrackScaleLevel = -777; mp.mnTrackScaleLevelR = -777
            mp.mbTrackInView = true; mp.mbTrackInViewR = true
            if fisheye {
                frustumReason(mp, fr, false, cam2!, Tlr, Trl)
                frustumReason(mp, fr, true, cam2!, Tlr, Trl)
            } else {
                frustumReasonPinhole(mp, fr)
            }
            let res = fisheye ? frameIsInFrustumStereo(mp, 0.5, fr, cam2!, Tlr, Trl) : fr.isInFrustum(mp, 0.5)
            let kind = fisheye ? "fisheye" : "pinhole"
            stat["isInFrustum \(kind) tests", default: 0] += 1
            if res { stat["isInFrustum \(kind) true", default: 0] += 1 }
            if fisheye && mp.mbTrackInViewR { stat["isInFrustum fisheye right camera true", default: 0] += 1 }
            w.i(res ? 1 : 0); w.i(mp.mbTrackInView ? 1 : 0); w.i(mp.mbTrackInViewR ? 1 : 0)
            w.i(mp.mnTrackScaleLevel); w.i(mp.mnTrackScaleLevelR)
            w.f(mp.mTrackProjX); w.f(mp.mTrackProjY); w.f(mp.mTrackProjXR); w.f(mp.mTrackProjYR)
            w.f(mp.mTrackViewCos); w.f(mp.mTrackViewCosR); w.f(mp.mTrackDepth); w.f(mp.mTrackDepthR)
        }
    }
    return w.b
}

/// A port Frame carrying what isInFrustum / PredictScale / MapPoint(Pos, Map, Frame, idx) read.
func makeFrame(_ cam: GeometricCamera, _ e: ORBExtractor, _ keys: [ORBKeyPoint], _ desc: [UInt8], _ mbf: Float) -> Frame {
    let fr = Frame()
    fr.mpCamera = cam
    fr.mbf = mbf
    fr.mnScaleLevels = e.nLevels
    fr.mfScaleFactor = e.scaleFactor
    fr.mfLogScaleFactor = log(e.scaleFactor)
    fr.mvScaleFactors = e.scaleFactors
    fr.mvInvScaleFactors = e.invScaleFactors
    fr.mvLevelSigma2 = e.levelSigma2
    fr.mvInvLevelSigma2 = e.invLevelSigma2
    fr.mvKeys = keys; fr.mvKeysUn = keys; fr.mDescriptors = desc; fr.N = keys.count
    return fr
}

func runCase(_ path: String) -> (String, Bool) {
    let cpp = readSections(path)
    var rmode = Reader(cpp["in.mode"]!); let mode = rmode.i()
    let name = String(decoding: cpp["in.name"]!.data, as: UTF8.self)
    if mode == 3 { return (name, knnCase(cpp, name)) }
    if mode == 4 { return (name, stereoUnitCase(cpp, name)) }
    if mode == 5 { return (name, gridUnitCase(cpp, name)) }
    let orb = floats(cpp["in.orb"]!)
    let K = floats(cpp["in.K"]!)
    let mbf = floats(cpp["in.bf"]!)[0]
    var sw: [String: [UInt8]] = [:]

    let cppThrew: String? = cpp["in.threw"].map { String(decoding: $0.data, as: UTF8.self) }
    let left = readImage8(cpp["in.left"]!)
    let eL = extractor(orb, "L")

    if mode == 0 || mode == 1 {
        let right = readImage8(cpp["in.right"]!)
        let eR = extractor(orb, "R")
        var lapL = (0, 0), lapR = (0, 0)
        var cam1: GeometricCamera, cam2: KannalaBrandt8? = nil
        let p1 = floats(cpp["in.cam1"]!)
        if mode == 1 {
            var rl = Reader(cpp["in.lap"]!)
            lapL = (rl.i(), rl.i()); lapR = (rl.i(), rl.i())
            let k1 = KannalaBrandt8(p1); k1.mvLappingArea = [lapL.0, lapL.1]
            let k2 = KannalaBrandt8(floats(cpp["in.cam2"]!)); k2.mvLappingArea = [lapR.0, lapR.1]
            cam1 = k1; cam2 = k2
        } else {
            cam1 = Pinhole(p1)
        }
        let (kL, dL, monoL) = extract(eL, left, lapL)
        let (kR, dR, monoR) = extract(eR, right, lapR)
        sw["out.keysL"] = writeKeys(kL); sw["out.keysR"] = writeKeys(kR)
        sw["out.descL"] = dL; sw["out.descR"] = dR
        sw["out.pyrL"] = pyramidHash(eL); sw["out.pyrR"] = pyramidHash(eR)
        if mode == 1, let threw = cppThrew {
            // Fisheye constructor: batchDistance asserts for a right image without keypoints (0 x 0
            // descriptors), vconcat for a left image without keypoints. The port gives no matches.
            let tm = floats(cpp["in.TlrMat"]!)
            var T = Matrix4f()
            for r in 0..<4 { for c in 0..<4 { T[r: r, c: c] = tm[r * 4 + c] } }
            let rel = frameStereoRelativePose(Converter.toSophus(T))
            let st = frameComputeStereoFishEyeMatches(kL, kR, dL, dR, monoL, monoR, eL.levelSigma2, cam1 as! KannalaBrandt8, cam2!,
                                                      rel.mRlr, rel.mtlr)
            let nm = st.mvLeftToRightMatch.filter { $0 >= 0 }.count
            // (an empty lapping area on the right gives a 0 x 0 rowRange, so it throws as well)
            let ok = (kR.isEmpty || kL.isEmpty || monoR == kR.count) && nm == 0
            print("  [\(name)] C++ threw (\(threw.prefix(90))); Nleft \(kL.count), Nright \(kR.count), port matches \(nm): \(ok ? "expected" : "UNEXPECTED")")
            stat["C++ exception, fisheye side without keypoints (port: no matches)", default: 0] += 1
            return (name, ok)
        }

        if mode == 0 {
            // Frame stereo constructor
            let N = kL.count
            var wN = Writer(); wN.i(N); sw["out.N"] = wN.b
            if N > 0 {
                let keysUn = kL  // UndistortKeyPoints with zero distortion (Settings: no undistortion for stereo)
                setStatics(K[0], K[1], K[2], K[3], left.0, left.1)
                let mb = mbf / Frame.fx
                let st = frameComputeStereoMatches(kL, dL, kR, dR, eL.pyramid, eR.pyramid, eL.scaleFactors, eL.invScaleFactors, mb, mbf)
                let outOfLevel = stereoBranchReplay(kL, dL, kR, dR, eL.pyramid, eR.pyramid, eL.scaleFactors, eL.invScaleFactors, mb, mbf, st.mvDepth)
                if let threw = cppThrew {
                    // The C++ throws (rowRange / colRange outside the level) exactly where the port skips a keypoint.
                    let ok = outOfLevel > 0
                    print("  [\(name)] C++ threw (\(threw.prefix(90))); port skipped \(outOfLevel) keypoint(s) whose patch leaves the level: \(ok ? "expected" : "UNEXPECTED")")
                    stat["C++ exception, stereo patch outside the level (port skips)", default: 0] += 1
                    return (name, ok)
                }
                if outOfLevel > 0 { print("  [\(name)] port skipped \(outOfLevel) keypoint(s) but the C++ did not throw"); return (name, false) }
                var wu = Writer(); st.mvuRight.forEach { wu.f($0) }; sw["out.uRight"] = wu.b
                var wd = Writer(); st.mvDepth.forEach { wd.f($0) }; sw["out.depth"] = wd.b
                stat["stereo keypoints left", default: 0] += N
                stat["stereo keypoints with depth", default: 0] += st.mvDepth.filter { $0 > 0 }.count
                stat["stereo disparity <= 0 branch (depth = bf / 0.01)", default: 0] += st.mvDepth.filter { $0 == mbf / Float(0.01) }.count
                sw["out.statics"] = staticsSection(mb)
                let g = frameAssignFeaturesToGrid(N, -1, kL, keysUn, [], Frame.mnMinX, Frame.mnMinY,
                                                  Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv)
                sw["out.grid"] = writeGrid(g.mGrid)
                sw["out.area"] = areaSection(cpp, N, -1, kL, keysUn, [], g.mGrid, g.mGridRight)
                commonPoseTests(cpp, &sw, cam1, eL, kL, dL, keysUn, st.mvDepth, mbf, mb)
            }
        } else {
            // Frame fisheye stereo constructor
            let Nleft = kL.count, Nright = kR.count, N = Nleft + Nright
            var wN = Writer(); wN.i(N); sw["out.N"] = wN.b
            if N > 0 {
                setStatics(K[0], K[1], K[2], K[3], left.0, left.1)
                let mb = mbf / Frame.fx
                let tm = floats(cpp["in.TlrMat"]!)
                var T = Matrix4f()
                for r in 0..<4 { for c in 0..<4 { T[r: r, c: c] = tm[r * 4 + c] } }
                let rel = frameStereoRelativePose(Converter.toSophus(T))
                var wt = Writer(); wt.m3(rel.mRlr); wt.v3(rel.mtlr); wt.m3(rel.mTrl.rotationMatrix()); wt.v3(rel.mTrl.translation())
                sw["out.Tlr"] = wt.b
                let st = frameComputeStereoFishEyeMatches(kL, kR, dL, dR, monoL, monoR, eL.levelSigma2,
                                                          cam1 as! KannalaBrandt8, cam2!, rel.mRlr, rel.mtlr)
                do {
                    let m = cvBFMatcherKnnMatchHamming(dL[(monoL * 32)...], dR[(monoR * 32)...], 2)
                    if dL.count / 32 > monoL && dR.count / 32 == monoR { stat["fisheye: right lapping area empty", default: 0] += 1 }
                    if dL.count / 32 == monoL { stat["fisheye: left lapping area empty (empty query)", default: 0] += 1 }
                    if monoL > 0 || monoR > 0 { stat["fisheye: frames with monoLeft or monoRight > 0", default: 0] += 1 }
                    let nm = st.mvLeftToRightMatch.filter { $0 >= 0 }.count
                    var ratioOK = 0
                    for q in m {
                        if q.count < 2 { stat["fisheye: knn list shorter than 2", default: 0] += 1; continue }
                        if Double(q[0].distance) < Double(q[1].distance) * 0.7 { ratioOK += 1 } else { stat["fisheye: ratio test failed", default: 0] += 1 }
                    }
                    stat["fisheye: ratio ok, triangulation rejected", default: 0] += ratioOK - nm
                }
                sw["out.descAll"] = dL + dR
                let keysUn = kL  // UndistortKeyPoints with zero distortion copies mvKeys (Nleft entries)
                var ws = Writer(); ws.i(Nleft); ws.i(Nright); ws.i(monoL); ws.i(monoR); ws.i(st.mnCloseMPs); ws.i(keysUn.count)
                sw["out.split"] = ws.b
                var wu = Writer(); st.mvuRight.forEach { wu.f($0) }; sw["out.uRight"] = wu.b
                var wd = Writer(); st.mvDepth.forEach { wd.f($0) }; sw["out.depth"] = wd.b
                var wl = Writer(); st.mvLeftToRightMatch.forEach { wl.i($0) }; sw["out.l2r"] = wl.b
                var wr = Writer(); st.mvRightToLeftMatch.forEach { wr.i($0) }; sw["out.r2l"] = wr.b
                stat["fisheye keypoints left + right", default: 0] += N
                stat["fisheye stereo matches", default: 0] += st.mvLeftToRightMatch.filter { $0 >= 0 }.count
                var w3 = Writer()
                for i in 0..<Nleft where st.mvLeftToRightMatch[i] >= 0 { w3.i(i); w3.v3(st.mvStereo3Dpoints[i]) }
                sw["out.st3d"] = w3.b
                sw["out.statics"] = staticsSection(mb)
                let g = frameAssignFeaturesToGrid(N, Nleft, kL, keysUn, kR, Frame.mnMinX, Frame.mnMinY,
                                                  Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv)
                sw["out.grid"] = writeGrid(g.mGrid); sw["out.gridR"] = writeGrid(g.mGridRight)
                sw["out.area"] = areaSection(cpp, N, Nleft, kL, keysUn, kR, g.mGrid, g.mGridRight)

                // UnprojectStereoFishEye at pose 0, then the frustum tests with both cameras
                var rp = Reader(cpp["in.pose0"]!)
                _ = rp.m3(); _ = rp.v3()
                let Rwc = rp.m3(), Ow = rp.v3()
                var wun = Writer()
                for i in 0..<Nleft where st.mvLeftToRightMatch[i] >= 0 {
                    wun.i(i); wun.v3(frameUnprojectStereoFishEye(i, st.mvStereo3Dpoints, Rwc, Ow))
                }
                sw["out.unproj"] = wun.b
                let fr = makeFrame(cam1, eL, kL, dL, mbf)
                fr.mb = mb
                sw["out.frustum"] = frustumSection(cpp, fr, true, cam2, rel.mTlr, rel.mTrl)
            }
        }
    } else {
        // Frame RGB-D constructor, with Tracking::GrabImageRGBD's depth conversion
        let cam1 = Pinhole(floats(cpp["in.cam1"]!))
        let depth: [Float], dw: Int
        if let d32 = cpp["in.depth32"] {
            // CV_32F depth passed as is (Tracking converts nothing for CV_32F with factor 1)
            var rd = Reader(d32)
            dw = rd.i(); let dh = rd.i()
            var a = [Float](repeating: 0, count: dw * dh)
            a.withUnsafeMutableBytes { $0.copyBytes(from: rd.b[rd.off..<(rd.off + dw * dh * 4)]) }
            depth = a
        } else {
            var rd = Reader(cpp["in.depth"]!)
            dw = rd.i(); let dh = rd.i()
            var raw = [UInt16](repeating: 0, count: dw * dh)
            raw.withUnsafeMutableBytes { $0.copyBytes(from: rd.b[rd.off..<(rd.off + dw * dh * 2)]) }
            let factor = trackingDepthMapFactor(floats(cpp["in.depthFactor"]!)[0])
            var wf = Writer(); wf.f(factor); sw["out.depthFactor"] = wf.b
            depth = trackingConvertDepth(raw, factor)
            var wh = Writer(); wh.u64(depth.withUnsafeBytes { fnv(1469598103934665603, $0) }); sw["out.depthHash"] = wh.b
        }

        let (kL, dL, _) = extract(eL, left, (0, 0))
        sw["out.keysL"] = writeKeys(kL); sw["out.descL"] = dL; sw["out.pyrL"] = pyramidHash(eL)
        let N = kL.count
        var wN = Writer(); wN.i(N); sw["out.N"] = wN.b
        if N > 0 {
            // UndistortKeyPoints: Settings gives zero distortion for RGB-D; the distorted targeted
            // cases pass the C++ mvKeysUn (UndistortKeyPoints is not part of this block).
            var keysUn = kL
            if let ku = cpp["in.keysUn"] {
                var r = Reader(ku); keysUn = []
                while !r.atEnd {
                    let x = r.f(), y = r.f(), a = r.f(), resp = r.f(), sz = r.f(), oc = r.i()
                    keysUn.append(ORBKeyPoint(x: x, y: y, angle: a, octave: oc, response: resp, size: sz))
                }
                if keysUn.count != N { print("  [\(name)] in.keysUn has \(keysUn.count) entries, N = \(N)"); return (name, false) }
                stat["rgbd distorted: keypoints moved by undistortion", default: 0] += zip(kL, keysUn).filter { $0.x != $1.x || $0.y != $1.y }.count
            } else {
                sw["out.keysUn"] = writeKeys(keysUn)
            }
            let st = frameComputeStereoFromRGBD(kL, keysUn, depth, dw, mbf)
            for (i, d) in st.mvDepth.enumerated() {
                let raw = depth[cppInt(kL[i].y) * dw + cppInt(kL[i].x)]
                if raw.isNaN { stat["rgbd depth NaN", default: 0] += 1 } else if raw.isInfinite { stat["rgbd depth +inf", default: 0] += 1 }
                else if raw <= 0 { stat["rgbd depth <= 0", default: 0] += 1 }
                _ = d
            }
            var wu = Writer(); st.mvuRight.forEach { wu.f($0) }; sw["out.uRight"] = wu.b
            var wd = Writer(); st.mvDepth.forEach { wd.f($0) }; sw["out.depth"] = wd.b
            stat["rgbd keypoints", default: 0] += N
            stat["rgbd keypoints with depth", default: 0] += st.mvDepth.filter { $0 > 0 }.count
            let mb: Float
            if let ins = cpp["in.statics"] {
                // ComputeImageBounds with distortion is not part of this block: the C++ statics are inputs
                let v = floats(ins)
                Frame.fx = v[0]; Frame.fy = v[1]; Frame.cx = v[2]; Frame.cy = v[3]; Frame.invfx = v[4]; Frame.invfy = v[5]
                Frame.mnMinX = v[6]; Frame.mnMaxX = v[7]; Frame.mnMinY = v[8]; Frame.mnMaxY = v[9]
                Frame.mfGridElementWidthInv = v[10]; Frame.mfGridElementHeightInv = v[11]
                mb = mbf / Frame.fx
            } else {
                setStatics(K[0], K[1], K[2], K[3], left.0, left.1)
                mb = mbf / Frame.fx
                sw["out.statics"] = staticsSection(mb)
            }
            let g = frameAssignFeaturesToGrid(N, -1, kL, keysUn, [], Frame.mnMinX, Frame.mnMinY,
                                              Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv)
            stat["grid: keypoints outside the grid (PosInGrid false)", default: 0] += N - g.mGrid.reduce(0) { $0 + $1.count }
            sw["out.grid"] = writeGrid(g.mGrid)
            sw["out.area"] = areaSection(cpp, N, -1, kL, keysUn, [], g.mGrid, g.mGridRight)
            commonPoseTests(cpp, &sw, cam1, eL, kL, dL, keysUn, st.mvDepth, mbf, mb)
        }
    }
    return (name, compare(name, cpp, sw))
}

/// UnprojectStereo (FrameStereo.swift and Frame.swift's method) and Frame.isInFrustum for Nleft == -1.
func commonPoseTests(_ cpp: [String: Section], _ sw: inout [String: [UInt8]], _ cam: GeometricCamera, _ e: ORBExtractor,
                     _ keys: [ORBKeyPoint], _ desc: [UInt8], _ keysUn: [ORBKeyPoint], _ mvDepth: [Float],
                     _ mbf: Float, _ mb: Float) {
    var rp = Reader(cpp["in.pose0"]!)
    let Rcw = rp.m3(), tcw = rp.v3(), Rwc = rp.m3(), Ow = rp.v3()
    let fr = makeFrame(cam, e, keys, desc, mbf)
    fr.mvKeysUn = keysUn
    fr.mb = mb
    fr.mvDepth = mvDepth
    fr.mRcw = Rcw; fr.mtcw = tcw; fr.mRwc = Rwc; fr.mOw = Ow
    var w = Writer()
    var methodMismatch = 0
    for i in 0..<keys.count {
        let p = frameUnprojectStereo(i, mvDepth, keysUn, Frame.cx, Frame.cy, Frame.invfx, Frame.invfy, Rwc, Ow)
        var q = Vector3f(repeating: 0)
        let okM = fr.UnprojectStereo(i, &q)
        // bitwise, so that equal NaNs count as equal
        let same = okM == (p != nil) && (p == nil || (0..<3).allSatisfy { p![$0].bitPattern == q[$0].bitPattern })
        if !same { methodMismatch += 1 }
        w.i(p != nil ? 1 : 0); w.v3(p ?? Vector3f(repeating: 0))
    }
    if methodMismatch > 0 { print("  Frame.UnprojectStereo (Frame.swift) differs from frameUnprojectStereo at \(methodMismatch) points") }
    sw["out.unproj"] = methodMismatch == 0 ? w.b : []
    sw["out.frustum"] = frustumSection(cpp, fr, false, nil, Sophus.SE3f(), Sophus.SE3f())
}


// MARK: - targeted cases and coverage (adversarial review)

/// cv::BFMatcher(NORM_HAMMING).knnMatch unit case: cvBFMatcherKnnMatchHamming against OpenCV.
func knnCase(_ cpp: [String: Section], _ name: String) -> Bool {
    let q = cpp["in.q"]!.data, t = cpp["in.t"]!.data
    var rk = Reader(cpp["in.k"]!); let k = rk.i()
    var rc = Reader(cpp["in.tcols"]!); let tcols = rc.i()
    let m = cvBFMatcherKnnMatchHamming(q[...], t[...], k)
    if let threw = cpp["in.threw"] {
        // OpenCV asserts in batchDistance for a 0 x 0 train set (cols 0 != 32) with a non-empty query.
        let ok = tcols == 0 && q.count > 0 && m.allSatisfy { $0.isEmpty }
        print("  [\(name)] OpenCV threw (\(String(decoding: threw.data, as: UTF8.self).prefix(70))); port: \(m.count) empty lists: \(ok ? "expected" : "UNEXPECTED")")
        stat["knnMatch: OpenCV exception (0 x 0 train)", default: 0] += 1
        return ok
    }
    var w = Writer()
    w.i(m.count)
    for v in m { w.i(v.count); for d in v { w.i(d.queryIdx); w.i(d.trainIdx); w.i(d.imgIdx); w.f(d.distance) } }
    stat["knnMatch unit cases", default: 0] += 1
    stat["knnMatch lists returned", default: 0] += m.count
    return compare(name, cpp, ["out.knn": w.b])
}

/// Replays the decisions of Frame::ComputeStereoMatches per left keypoint for the coverage counts
/// (the compared values come from FrameStereo.swift). Returns how many keypoints have a patch that
/// leaves the pyramid level (the C++ throws there, the port skips them).
func stereoBranchReplay(_ kL: [ORBKeyPoint], _ dL: [UInt8], _ kR: [ORBKeyPoint], _ dR: [UInt8],
                        _ pl: [FramePyramidLevel], _ pr: [FramePyramidLevel], _ sf: [Float], _ isf: [Float],
                        _ mb: Float, _ mbf: Float, _ finalDepth: [Float]) -> Int {
    func c(_ k: String) { stat["stereo branch: " + k, default: 0] += 1 }
    var rows = [[Int]](repeating: [], count: pl[0].height)
    for (iR, kp) in kR.enumerated() {
        let r: Float = 2.0 * sf[kp.octave]
        var yi = cppInt((kp.y - r).rounded(.down))
        while yi <= cppInt((kp.y + r).rounded(.up)) { rows[yi].append(iR); yi += 1 }
    }
    let maxD = mbf / mb
    var outOfLevel = 0, accepted = 0
    for (iL, kp) in kL.enumerated() {
        let cand = rows[cppInt(kp.y)]
        if cand.isEmpty { c("no right keypoint in the row band"); continue }
        if kp.x < 0 { c("maxU < 0"); continue }
        var best = ORBmatcher.TH_HIGH, bestR = 0, nInWindow = 0
        for iR in cand {
            let o = kR[iR].octave
            if o < kp.octave - 1 || o > kp.octave + 1 { continue }
            if kR[iR].x >= kp.x - maxD && kR[iR].x <= kp.x {
                nInWindow += 1
                let d = orbDescriptorDistance(dL[(iL * 32)..<(iL * 32 + 32)], dR[(iR * 32)..<(iR * 32 + 32)])
                if d < best { best = d; bestR = iR }
            }
        }
        if nInWindow == 0 { c("no candidate in octave / disparity window") ; continue }
        if best >= (ORBmatcher.TH_HIGH + ORBmatcher.TH_LOW) / 2 { c("best descriptor distance >= thOrbDist"); continue }
        let s = isf[kp.octave]
        let suL = (kp.x * s).rounded(.toNearestOrAwayFromZero), svL = (kp.y * s).rounded(.toNearestOrAwayFromZero)
        let suR = (kR[bestR].x * s).rounded(.toNearestOrAwayFromZero)
        let lev = pl[kp.octave], levR = pr[kp.octave]
        if cppInt(svL) - 5 < 0 || cppInt(svL) + 6 > lev.height || cppInt(suL) - 5 < 0 || cppInt(suL) + 6 > lev.width {
            c("left patch outside the level (C++ throws)"); outOfLevel += 1; continue
        }
        if suR < 0 || suR + 11 >= Float(levR.width) { c("right window beyond the level (iniu / endu)"); continue }
        if cppInt(suR) - 10 < 0 { c("right patch below column 0 (C++ throws)"); outOfLevel += 1; continue }
        var dists = [Float](repeating: 0, count: 11), bestD = Int(Int32.max), inc = 0
        for incR in -5...5 {
            var sum = 0
            for rr in (cppInt(svL) - 5)...(cppInt(svL) + 5) {
                for cc in 0..<11 {
                    let a = Int(lev.pixels[rr * lev.width + cppInt(suL) - 5 + cc])
                    let b = Int(levR.pixels[rr * levR.width + cppInt(suR) + incR - 5 + cc])
                    sum += abs(a - b)
                }
            }
            let d = Float(Double(sum))
            if d < Float(bestD) { bestD = cppInt(d); inc = incR }
            dists[5 + incR] = d
        }
        if inc == -5 || inc == 5 { c("SAD minimum at the window edge"); continue }
        let d1 = dists[4 + inc], d2 = dists[5 + inc], d3 = dists[6 + inc]
        let delta: Float = (d1 - d3) / (2.0 * (d1 + d3).addingProduct(-2.0, d2))
        if delta < -1 || delta > 1 { c("deltaR outside [-1, 1]"); continue }
        if bestD == 0 { c("SAD 0 (exact patch)") }
        let uR = sf[kp.octave] * ((suR + Float(inc)) + delta)
        let disp = kp.x - uR
        if disp < 0 { c("disparity < 0"); continue }
        if disp >= maxD { c("disparity >= maxD"); continue }
        if disp <= 0 { c("disparity == 0 (set to 0.01)") }
        c("accepted before the median filter"); accepted += 1
    }
    let kept = finalDepth.filter { $0 > 0 }.count
    stat["stereo branch: removed by the median filter", default: 0] += accepted - kept
    if accepted == 0 && !kL.isEmpty { c("no pair at all (empty vDistIdx)") }
    return outOfLevel
}

/// Which check of Frame::isInFrustumChecks ends the test (coverage only).
func frustumReason(_ mp: MapPoint, _ fr: Frame, _ bRight: Bool, _ cam2: GeometricCamera, _ Tlr: Sophus.SE3f, _ Trl: Sophus.SE3f) {
    let side = bRight ? "right" : "left"
    func c(_ k: String) { stat["isInFrustum fisheye \(side): " + k, default: 0] += 1 }
    let P = mp.GetWorldPos()
    let R: Matrix3f = bRight ? lieMatMul(Trl.rotationMatrix(), fr.mRcw) : fr.mRcw
    let t: Vector3f = bRight ? lieMatMul(Trl.rotationMatrix(), fr.mtcw) + Trl.translation() : fr.mtcw
    let twc: Vector3f = bRight ? lieMatMul(fr.mRwc, Tlr.translation()) + fr.mOw : fr.mOw
    let Pc = lieMatMul(R, P) + t
    if Pc.z < 0 { c("behind"); return }
    let uv = bRight ? cam2.project(Pc) : fr.mpCamera!.project(Pc)
    if uv.x < Frame.mnMinX || uv.x > Frame.mnMaxX || uv.y < Frame.mnMinY || uv.y > Frame.mnMaxY { c("outside the image"); return }
    let PO = P - twc, dist = eigenNorm(PO)
    if dist < mp.GetMinDistanceInvariance() || dist > mp.GetMaxDistanceInvariance() { c("distance"); return }
    if eigenDot(PO, mp.GetNormal()) / dist < 0.5 { c("viewing angle"); return }
    c("in view")
}

func frustumReasonPinhole(_ mp: MapPoint, _ fr: Frame) {
    func c(_ k: String) { stat["isInFrustum pinhole: " + k, default: 0] += 1 }
    let P = mp.GetWorldPos()
    let Pc = lieMatMul(fr.mRcw, P) + fr.mtcw
    if Pc.z < 0 { c("behind"); return }
    let uv = fr.mpCamera!.project(Pc)
    if uv.x < Frame.mnMinX || uv.x > Frame.mnMaxX || uv.y < Frame.mnMinY || uv.y > Frame.mnMaxY { c("outside the image"); return }
    let PO = P - fr.mOw, dist = eigenNorm(PO)
    if dist < mp.GetMinDistanceInvariance() || dist > mp.GetMaxDistanceInvariance() { c("distance"); return }
    if eigenDot(PO, mp.GetNormal()) / dist < 0.5 { c("viewing angle"); return }
    c("in view")
}

/// Which exit of Frame::GetFeaturesInArea a query takes (coverage only).
func areaReason(_ x: Float, _ y: Float, _ r: Float, _ mn: Int, _ mx: Int, _ bRight: Bool, _ n: Int) {
    func c(_ k: String) { stat["GetFeaturesInArea: " + k, default: 0] += 1 }
    if cppInt(((x - Frame.mnMinX - r) * Frame.mfGridElementWidthInv).rounded(.down)) >= FRAME_GRID_COLS { c("nMinCellX >= COLS"); return }
    if cppInt(((x - Frame.mnMinX + r) * Frame.mfGridElementWidthInv).rounded(.up)) < 0 { c("nMaxCellX < 0"); return }
    if cppInt(((y - Frame.mnMinY - r) * Frame.mfGridElementHeightInv).rounded(.down)) >= FRAME_GRID_ROWS { c("nMinCellY >= ROWS"); return }
    if cppInt(((y - Frame.mnMinY + r) * Frame.mfGridElementHeightInv).rounded(.up)) < 0 { c("nMaxCellY < 0"); return }
    if mn > 0 && mx >= 0 && mn > mx { c("minLevel > maxLevel") }
    if bRight { c("right camera") }
    c(n == 0 ? "searched, empty" : "searched, non-empty")
}


func readKeys(_ s: Section) -> [ORBKeyPoint] {
    var r = Reader(s); var k: [ORBKeyPoint] = []
    while !r.atEnd {
        let x = r.f(), y = r.f(), a = r.f(), resp = r.f(), sz = r.f(), oc = r.i()
        k.append(ORBKeyPoint(x: x, y: y, angle: a, octave: oc, response: resp, size: sz))
    }
    return k
}

/// Frame::ComputeStereoMatches on hand-made inputs (oracle runStereoUnit).
func stereoUnitCase(_ cpp: [String: Section], _ name: String) -> Bool {
    let sc = floats(cpp["in.scales"]!)
    let sf = stride(from: 0, to: sc.count, by: 2).map { sc[$0] }, isf = stride(from: 1, to: sc.count, by: 2).map { sc[$0] }
    let mbv = floats(cpp["in.mb"]!)
    let kL = readKeys(cpp["in.keysL"]!), kR = readKeys(cpp["in.keysR"]!)
    let dL = cpp["in.descL"]!.data, dR = cpp["in.descR"]!.data
    var rp = Reader(cpp["in.pyr"]!)
    var pl: [FramePyramidLevel] = [], pr: [FramePyramidLevel] = []
    for _ in 0..<sf.count {
        for side in 0..<2 {
            let w = rp.i(), h = rp.i()
            let lev: FramePyramidLevel = (w, h, rp.bytes(w * h))
            if side == 0 { pl.append(lev) } else { pr.append(lev) }
        }
    }
    let st = frameComputeStereoMatches(kL, dL, kR, dR, pl, pr, sf, isf, mbv[0], mbv[1])
    let skipped = stereoBranchReplay(kL, dL, kR, dR, pl, pr, sf, isf, mbv[0], mbv[1], st.mvDepth)
    stat["stereo unit cases", default: 0] += 1
    if cpp["in.threw"] != nil || skipped > 0 { print("  [\(name)] unexpected: C++ threw or the port skipped \(skipped) keypoint(s)"); return false }
    var wu = Writer(); st.mvuRight.forEach { wu.f($0) }
    var wd = Writer(); st.mvDepth.forEach { wd.f($0) }
    return compare(name, cpp, ["out.uRight": wu.b, "out.depth": wd.b])
}


/// Frame::AssignFeaturesToGrid and GetFeaturesInArea on hand-made keypoints (oracle runGridUnit).
func gridUnitCase(_ cpp: [String: Section], _ name: String) -> Bool {
    let v = floats(cpp["in.statics"]!)
    Frame.mnMinX = v[0]; Frame.mnMaxX = v[1]; Frame.mnMinY = v[2]; Frame.mnMaxY = v[3]
    Frame.mfGridElementWidthInv = v[4]; Frame.mfGridElementHeightInv = v[5]
    var rs = Reader(cpp["in.split"]!); let N = rs.i(), Nleft = rs.i()
    let kL = readKeys(cpp["in.keysL"]!), kR = readKeys(cpp["in.keysR"]!), kU = readKeys(cpp["in.keysUn"]!)
    let g = frameAssignFeaturesToGrid(N, Nleft, kL, kU, kR, Frame.mnMinX, Frame.mnMinY, Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv)
    var sw: [String: [UInt8]] = ["out.grid": writeGrid(g.mGrid)]
    if Nleft != -1 { sw["out.gridR"] = writeGrid(g.mGridRight) }
    stat["grid unit: keypoints outside the grid (PosInGrid false)", default: 0] += N - g.mGrid.reduce(0) { $0 + $1.count } - g.mGridRight.reduce(0) { $0 + $1.count }
    sw["out.area"] = areaSection(cpp, N, Nleft, kL, kU, kR, g.mGrid, g.mGridRight)
    return compare(name, cpp, sw)
}

// MARK: - main

let args = CommandLine.arguments
guard args.count >= 2 else { print("usage: stereo_check <workdir>"); exit(2) }
let work = args[1]
guard let ncs = try? String(contentsOfFile: work + "/cases.txt", encoding: .utf8), let nCases = Int(ncs.trimmingCharacters(in: .whitespacesAndNewlines)) else {
    print("no cases.txt in \(work)"); exit(2)
}
var perMode: [String: (Int, Int)] = [:]
for k in 0..<nCases {
    let path = String(format: "%@/case_%04d.bin", work, k)
    let (name, ok) = runCase(path)
    let mode = String(name.split(separator: " ").first ?? "?") + (name.contains("synthetic") ? " synthetic" : "")
    var pm = perMode[mode, default: (0, 0)]; pm.0 += 1; if !ok { pm.1 += 1 }; perMode[mode] = pm
    if !ok { nCasesFailed += 1; print("FAIL case \(k): \(name)") }
}
print("cases per kind (total / failed):")
for (m, v) in perMode.sorted(by: { $0.key < $1.key }) { print("  \(m): \(v.0) / \(v.1)") }
print("coverage:")
for (k, v) in stat.sorted(by: { $0.key < $1.key }) { print("  \(k): \(v)") }
print("sections compared: \(nSectionsCompared)")
for (s, n) in sectionStats.sorted(by: { $0.key < $1.key }) { print("  \(s): \(n)") }
if nCasesFailed == 0 {
    print("STEREO CHECK PASSED: \(nCases) cases, every section bit-identical")
    exit(0)
} else {
    print("STEREO CHECK FAILED: \(nCasesFailed) of \(nCases) cases differ")
    exit(1)
}
