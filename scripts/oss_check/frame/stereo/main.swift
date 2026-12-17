//
//  main.swift  (scripts/oss_check/frame/stereo; until 4 Dec 2026 scripts/oss_check/frame-stereo)
//  phonevio: check of OrbSlamSwift/Frame.swift's stereo, RGB-D and two-camera constructors (the wiring
//  of FrameStereo.swift, OrbSlamSwift/README.md E1-E5, E10, E13a) against the original ORB-SLAM3 C++ Frame.
//
//  Same case files as scripts/stereo_check (written by its oracle.cpp, which constructs the C++
//  Frame): this program builds the PORT'S Frame with its real constructors from the same images
//  (Frame(imL, imR, ...), Frame(imGray, imDepth, ...), Frame(imL, imR, ..., pCamera2, Tlr, ...)),
//  reads the results out of the Frame's members and compares byte for byte with the C++ ones: keypoints,
//  descriptors, N / Nleft / Nright / monoLeft / monoRight, mvuRight, mvDepth, matches, mvStereo3Dpoints,
//  mDescriptors (vconcat), mTlr / mTrl, the statics and mb, mGrid / mGridRight, Frame.GetFeaturesInArea,
//  Frame.UnprojectStereo / UnprojectStereoFishEye, Frame.isInFrustum (both branches). For the
//  distorted RGB-D cases (TUM1's k1..k3 as the old loader passes them) Frame.UndistortKeyPoints and
//  ComputeImageBounds are compared with the C++ results the oracle stored as inputs.
//  Rectification, CLAHE and cvtColor are not part of this block (the C++-prepared images are input).
//  The C++ cases that threw are skipped here (stereo_check covers them: the port skips a keypoint
//  where the C++ throws).
//
//  Second stage (verify phase, 4 Dec 2026): for every case with an ext_<k>.bin of ../stereo_oracle.cpp
//  the frame life is run with the port's Frame as the oracle runs it with the C++ one (runLife):
//  A (first frame, statics computed), every member dumped, ComputeBoW; SetPose / SetVelocity; the
//  statics perturbed; B with pPrevF = A (statics kept, velocity taken over), every member dumped,
//  random GetFeaturesInArea queries of both cameras, UnprojectStereo(FishEye) under a pose; B's BoW,
//  outliers and viewer entries, C = B.copy() dumped, BoW, queries; random map points
//  MapPoint(Pos, Map, C, idxF) (left and right keypoints) with reversed / random normals and shrunk
//  distances, isInFrustum under four poses with cos limits 0.5, -1, 0, 0.9. Those sections are
//  compared strictly byte for byte (no NaN tolerance). With OSS_OPTIONS the timing members must be
//  set exactly when registerTimes is on (and copied by copy()).
//  ORB_VOC=<ORBvoc.bin> overrides the app's vocabulary/ORBvoc.bin.
//
//  Usage: frame_stereo_check <workdir>     exit 0 only if every section of every case is identical
//         (built and run by ../build.sh <OrbSlamSwift folder> <outdir> stereo [framesPerSequence]).
//
//  This program uses a translation of ORB-SLAM3 and is therefore under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gomez Rodriguez, Jose M.M. Montiel and Juan D. Tardos, University of Zaragoza.
//  Copyright (C) 2014-2016 Raul Mur-Artal, Jose M.M. Montiel and Juan D. Tardos, University of Zaragoza.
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


// MARK: - frame based sections

func areaSection(_ cpp: [String: Section], _ fr: Frame) -> [UInt8] {
    var r = Reader(cpp["in.queries"]!)
    var w = Writer()
    while !r.atEnd {
        let x = r.f(), y = r.f(), rad = r.f(), mn = r.i(), mx = r.i(), br = r.i()
        let v = fr.GetFeaturesInArea(x, y, rad, mn, mx, br != 0)
        w.i(v.count); for i in v { w.i(i) }
        stat["GetFeaturesInArea queries", default: 0] += 1
        stat["GetFeaturesInArea indices returned", default: 0] += v.count
    }
    return w.b
}

func staticsSection(_ mb: Float) -> [UInt8] {
    var w = Writer()
    for v in [Frame.fx, Frame.fy, Frame.cx, Frame.cy, Frame.invfx, Frame.invfy, Frame.mnMinX, Frame.mnMaxX,
              Frame.mnMinY, Frame.mnMaxY, Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv, mb] { w.f(v) }
    return w.b
}

/// isInFrustum (the Frame's own method, whichever branch) on the oracle's map points under its poses.
func frustumSection(_ cpp: [String: Section], _ fr: Frame, _ fisheye: Bool) -> [UInt8] {
    let map = Map()
    let standIn = Frame()
    standIn.mpCamera = fr.mpCamera
    standIn.mbf = fr.mbf
    standIn.mnScaleLevels = fr.mnScaleLevels; standIn.mfScaleFactor = fr.mfScaleFactor
    standIn.mfLogScaleFactor = fr.mfLogScaleFactor; standIn.mvScaleFactors = fr.mvScaleFactors
    standIn.mvInvScaleFactors = fr.mvInvScaleFactors; standIn.mvLevelSigma2 = fr.mvLevelSigma2
    standIn.mvInvLevelSigma2 = fr.mvInvLevelSigma2
    standIn.mvKeys = Array(fr.mvKeys.prefix(1)); standIn.mvKeysUn = standIn.mvKeys
    standIn.mDescriptors = Array(fr.mDescriptors.prefix(32)); standIn.N = standIn.mvKeys.count
    var mps: [MapPoint] = []
    var rm = Reader(cpp["in.mps"]!)
    while !rm.atEnd {
        let pos = rm.v3(), nrm = rm.v3(), mx = rm.f(), mn = rm.f()
        // MapPoint(Pos, Map*, Frame*, idx) is built from a monocular stand-in of the frame (its
        // Nleft != -1 branch belongs to another unit); only the position etc. are used below.
        let mp = MapPoint(pos, map, standIn, 0)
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
            let res = fr.isInFrustum(mp, 0.5)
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

func grayImage(_ t: (Int, Int, [UInt8])) -> OrbGrayImage { OrbGrayImage(width: t.0, height: t.1, pixels: t.2) }

func kMatrix(_ K: [Float]) -> Matrix3f {
    var m = Matrix3f.identity
    m[r: 0, c: 0] = K[0]; m[r: 1, c: 1] = K[1]; m[r: 0, c: 2] = K[2]; m[r: 1, c: 2] = K[3]
    return m
}

/// TUM1.yaml's k1 k2 p1 p2 k3, as the oracle's distorted RGB-D cases pass them.
func tum1Distortion() -> [Float] {
    let path = (ProcessInfo.processInfo.environment["ORBSLAM3_UPSTREAM_WORK"] ?? NSHomeDirectory() + "/.orbslam3-upstream") + "/upstream/ORB_SLAM3/Examples/RGB-D/TUM1.yaml"
    let text = (try? String(contentsOfFile: path, encoding: .utf8)) ?? ""
    func val(_ key: String) -> Float {
        for line in text.split(separator: "\n") where line.hasPrefix(key + ":") {
            let v = line.dropFirst(key.count + 1).split(separator: "#")[0].trimmingCharacters(in: .whitespaces)
            return Float(Double(v) ?? 0)
        }
        fatalError("\(key) not in TUM1.yaml")
    }
    return [val("Camera1.k1"), val("Camera1.k2"), val("Camera1.p1"), val("Camera1.p2"), val("Camera1.k3")]
}

let voc = ORBVocabulary()
do {
    let vocPath = ProcessInfo.processInfo.environment["ORB_VOC"] ?? URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../../vocabulary/ORBvoc.bin").standardized.path
    if !voc.loadFromBinaryFile(vocPath) { print("cannot load \(vocPath)"); exit(2) }
}

func runCase(_ path: String) -> (String, Bool) {
    let cpp = readSections(path)
    var rmode = Reader(cpp["in.mode"]!); let mode = rmode.i()
    let name = String(decoding: cpp["in.name"]!.data, as: UTF8.self)
    if mode >= 3 { return (name, true) }   // targeted cases of stereo_check (free functions): not this check
    let orb = floats(cpp["in.orb"]!)
    let K = floats(cpp["in.K"]!)
    let mbf = floats(cpp["in.bf"]!)[0]
    let thDepth: Float = 35
    var sw: [String: [UInt8]] = [:]

    if let threw = cpp["in.threw"] {
        stat["skipped: C++ threw (stereo_check covers them)", default: 0] += 1
        _ = threw
        return (name, true)
    }
    Frame.mbInitialComputations = true
    let left = readImage8(cpp["in.left"]!)
    let eL = extractor(orb, "L")
    let calib = IMU.Calib()
    let fr: Frame
    var fisheye = false
    func pinhole() -> Pinhole { Pinhole(floats(cpp["in.cam1"]!)) }

    if mode == 0 || mode == 1 {
        let right = readImage8(cpp["in.right"]!)
        let eR = extractor(orb, "R")
        if mode == 1 {
            fisheye = true
            var rl = Reader(cpp["in.lap"]!)
            let lapL = (rl.i(), rl.i()), lapR = (rl.i(), rl.i())
            let k1 = KannalaBrandt8(floats(cpp["in.cam1"]!)); k1.mvLappingArea = [lapL.0, lapL.1]
            let k2 = KannalaBrandt8(floats(cpp["in.cam2"]!)); k2.mvLappingArea = [lapR.0, lapR.1]
            let tm = floats(cpp["in.TlrMat"]!)
            var T = Matrix4f()
            for r in 0..<4 { for c in 0..<4 { T[r: r, c: c] = tm[r * 4 + c] } }
            fr = Frame(grayImage(left), grayImage(right), 0.0, eL, eR, voc, kMatrix(K), [0, 0, 0, 0], mbf, thDepth,
                       k1, k2, Converter.toSophus(T), nil, calib)
        } else {
            // (5 Dec 2026) stereo_check's oracle builds this frame in storage whose mb already holds bf / fx, the
            // stale value of a previous frame; the port uses that value only when the frame is not the first of
            // the process (Frame.swift: 0 on the first, as the C++ reads in practice). So the frame is built
            // twice: the first build sets the statics (same calibration), the second one reads bf / fx.
            let id0 = Frame.nNextId
            _ = Frame(grayImage(left), grayImage(right), 0.0, eL, eR, voc, kMatrix(K), [0, 0, 0, 0], mbf, thDepth,
                      pinhole(), nil, calib)
            Frame.nNextId = id0
            fr = Frame(grayImage(left), grayImage(right), 0.0, eL, eR, voc, kMatrix(K), [0, 0, 0, 0], mbf, thDepth,
                       pinhole(), nil, calib)
        }
        let Nl = fisheye ? fr.Nleft : fr.N
        sw["out.keysL"] = writeKeys(fr.mvKeys); sw["out.keysR"] = writeKeys(fr.mvKeysRight)
        sw["out.descL"] = Array(fr.mDescriptors[0..<(Nl * 32)])
        sw["out.descR"] = fr.mDescriptorsRight
        sw["out.pyrL"] = pyramidHash(eL); sw["out.pyrR"] = pyramidHash(eR)
        var wN = Writer(); wN.i(fr.N); sw["out.N"] = wN.b
        if fr.N > 0 {
            if fisheye {
                sw["out.descAll"] = fr.mDescriptors
                var ws = Writer(); ws.i(fr.Nleft); ws.i(fr.Nright); ws.i(fr.monoLeft); ws.i(fr.monoRight); ws.i(fr.mnCloseMPs); ws.i(fr.mvKeysUn.count)
                sw["out.split"] = ws.b
                var wt = Writer(); wt.m3(fr.mRlr); wt.v3(fr.mtlr); wt.m3(fr.mTrl.rotationMatrix()); wt.v3(fr.mTrl.translation())
                sw["out.Tlr"] = wt.b
                var wl = Writer(); fr.mvLeftToRightMatch.forEach { wl.i($0) }; sw["out.l2r"] = wl.b
                var wr = Writer(); fr.mvRightToLeftMatch.forEach { wr.i($0) }; sw["out.r2l"] = wr.b
                var w3 = Writer()
                for i in 0..<fr.Nleft where fr.mvLeftToRightMatch[i] >= 0 { w3.i(i); w3.v3(fr.mvStereo3Dpoints[i]) }
                sw["out.st3d"] = w3.b
                sw["out.gridR"] = writeGrid(fr.mGridRight)
                stat["fisheye keypoints left + right", default: 0] += fr.N
                stat["fisheye stereo matches", default: 0] += fr.mvLeftToRightMatch.filter { $0 >= 0 }.count
                var rp = Reader(cpp["in.pose0"]!)
                _ = rp.m3(); _ = rp.v3()
                let Rwc = rp.m3(), Ow = rp.v3()
                fr.mRwc = Rwc; fr.mOw = Ow
                var wun = Writer()
                for i in 0..<fr.Nleft where fr.mvLeftToRightMatch[i] >= 0 { wun.i(i); wun.v3(fr.UnprojectStereoFishEye(i)) }
                sw["out.unproj"] = wun.b
            } else {
                stat["stereo keypoints left", default: 0] += fr.N
                stat["stereo keypoints with depth", default: 0] += fr.mvDepth.filter { $0 > 0 }.count
            }
            var wu = Writer(); fr.mvuRight.forEach { wu.f($0) }; sw["out.uRight"] = wu.b
            var wd = Writer(); fr.mvDepth.forEach { wd.f($0) }; sw["out.depth"] = wd.b
            sw["out.statics"] = staticsSection(fr.mb)
            sw["out.grid"] = writeGrid(fr.mGrid)
            sw["out.area"] = areaSection(cpp, fr)
            if !fisheye { pinholePoseTests(cpp, &sw, fr) }
            else { sw["out.frustum"] = frustumSection(cpp, fr, true) }
        }
    } else {
        // RGB-D, with Tracking::GrabImageRGBD's depth conversion
        let depth: [Float], dw: Int, dh: Int
        if let d32 = cpp["in.depth32"] {
            var rd = Reader(d32)
            dw = rd.i(); dh = rd.i()
            var a = [Float](repeating: 0, count: dw * dh)
            a.withUnsafeMutableBytes { $0.copyBytes(from: rd.b[rd.off..<(rd.off + dw * dh * 4)]) }
            depth = a
        } else {
            var rd = Reader(cpp["in.depth"]!)
            dw = rd.i(); dh = rd.i()
            var raw = [UInt16](repeating: 0, count: dw * dh)
            raw.withUnsafeMutableBytes { $0.copyBytes(from: rd.b[rd.off..<(rd.off + dw * dh * 2)]) }
            let factor = trackingDepthMapFactor(floats(cpp["in.depthFactor"]!)[0])
            depth = trackingConvertDepth(raw, factor)
        }
        let distorted = cpp["in.keysUn"] != nil
        let D: [Float] = distorted ? tum1Distortion() : [0, 0, 0, 0]
        fr = Frame(grayImage(left), FloatImage(width: dw, height: dh, pixels: depth), 0.0, eL, voc, kMatrix(K), D, mbf,
                   thDepth, pinhole(), nil, calib)
        sw["out.keysL"] = writeKeys(fr.mvKeys); sw["out.descL"] = fr.mDescriptors; sw["out.pyrL"] = pyramidHash(eL)
        var wN = Writer(); wN.i(fr.N); sw["out.N"] = wN.b
        if fr.N > 0 {
            if distorted {
                // UndistortKeyPoints / ComputeImageBounds: the C++ results are in.* sections
                var r = Reader(cpp["in.keysUn"]!); var keysUn: [ORBKeyPoint] = []
                while !r.atEnd {
                    let x = r.f(), y = r.f(), a = r.f(), resp = r.f(), sz = r.f(), oc = r.i()
                    keysUn.append(ORBKeyPoint(x: x, y: y, angle: a, octave: oc, response: resp, size: sz))
                }
                sw["out.keysUn"] = writeKeys(fr.mvKeysUn)
                var ws = Writer(); for v in [Frame.fx, Frame.fy, Frame.cx, Frame.cy, Frame.invfx, Frame.invfy, Frame.mnMinX,
                                             Frame.mnMaxX, Frame.mnMinY, Frame.mnMaxY, Frame.mfGridElementWidthInv,
                                             Frame.mfGridElementHeightInv, fr.mb] { ws.f(v) }
                sw["out.statics"] = ws.b
                stat["rgbd distorted: keypoints moved by undistortion", default: 0] += zip(fr.mvKeys, keysUn).filter { $0.x != $1.x || $0.y != $1.y }.count
            } else {
                sw["out.keysUn"] = writeKeys(fr.mvKeysUn)
                sw["out.statics"] = staticsSection(fr.mb)
            }
            var wu = Writer(); fr.mvuRight.forEach { wu.f($0) }; sw["out.uRight"] = wu.b
            var wd = Writer(); fr.mvDepth.forEach { wd.f($0) }; sw["out.depth"] = wd.b
            stat["rgbd keypoints", default: 0] += fr.N
            stat["rgbd keypoints with depth", default: 0] += fr.mvDepth.filter { $0 > 0 }.count
            sw["out.grid"] = writeGrid(fr.mGrid)
            sw["out.area"] = areaSection(cpp, fr)
            pinholePoseTests(cpp, &sw, fr)
        }
    }
    // sections the oracle writes that depend on the depth image (hash, factor) are compared by
    // stereo_check; drop them here
    var c2 = cpp
    for k in ["out.depthHash", "out.depthFactor"] { c2[k] = nil }
    if let ku = cpp["in.keysUn"], let st = cpp["in.statics"] { c2["out.keysUn"] = ku; c2["out.statics"] = st }
    return (name, compare(name, c2, sw))
}

/// UnprojectStereo and isInFrustum (Nleft == -1) of the port's Frame under the oracle's poses.
func pinholePoseTests(_ cpp: [String: Section], _ sw: inout [String: [UInt8]], _ fr: Frame) {
    var rp = Reader(cpp["in.pose0"]!)
    let Rcw = rp.m3(), tcw = rp.v3(), Rwc = rp.m3(), Ow = rp.v3()
    fr.mRcw = Rcw; fr.mtcw = tcw; fr.mRwc = Rwc; fr.mOw = Ow
    var w = Writer()
    for i in 0..<fr.N {
        var q = Vector3f(repeating: 0)
        let ok = fr.UnprojectStereo(i, &q)
        w.i(ok ? 1 : 0); w.v3(ok ? q : Vector3f(repeating: 0))
    }
    sw["out.unproj"] = w.b
    sw["out.frustum"] = frustumSection(cpp, fr, false)
}

// MARK: - frame life (second oracle stage, stereo_oracle.cpp of ../): A, B with pPrevF, copy C

/// Sections in the layout of stereo_oracle.cpp (name, kind 0, payload).
struct XOut {
    var s: [String: [UInt8]] = [:]
    var name = "", cur: [UInt8] = []
    mutating func begin(_ n: String) { name = n; cur = [] }
    mutating func raw<T>(_ v: T) { withUnsafeBytes(of: v) { cur.append(contentsOf: $0) } }
    mutating func i(_ v: Int) { raw(Int32(truncatingIfNeeded: v)) }
    mutating func u(_ v: UInt32) { raw(v) }
    mutating func f(_ v: Float) { raw(v) }
    mutating func d(_ v: Double) { raw(v) }
    mutating func b(_ v: Bool) { raw(UInt8(v ? 1 : 0)) }
    mutating func v3(_ v: Vector3f) { f(v.x); f(v.y); f(v.z) }
    mutating func m3(_ m: Matrix3f) { for r in 0..<3 { for c in 0..<3 { f(m[r: r, c: c]) } } }
    mutating func se3(_ T: Sophus.SE3f) {
        let q = T.unit_quaternion(); f(q.x); f(q.y); f(q.z); f(q.w); v3(T.translation())
    }
    mutating func kp(_ k: ORBKeyPoint) { f(k.x); f(k.y); f(k.size); f(k.angle); f(k.response); i(k.octave) }
    mutating func end() { s[name] = cur }
}

extension Reader {
    mutating func se3() -> Sophus.SE3f {
        let x = f(), y = f(), z = f(), w = f()
        return Sophus.SE3f(Quaternionf(w: w, x: x, y: y, z: z), v3())
    }
}

func xDumpGrid(_ o: inout XOut, _ name: String, _ g: [[Int]]) {
    o.begin(name)
    for i in 0..<FRAME_GRID_COLS {
        for j in 0..<FRAME_GRID_ROWS {
            // an empty array is the C++ fixed array of empty cells (frames without a second camera)
            let cell = g.isEmpty ? [] : g[i * FRAME_GRID_ROWS + j]
            o.i(cell.count); for v in cell { o.i(v) }
        }
    }
    o.end()
}

func xDumpPose(_ o: inout XOut, _ tag: String, _ F: Frame, _ fisheye: Bool, _ vwDefined: Bool) {
    o.begin(tag + ".pose")
    o.b(F.HasPose())
    if F.HasPose() {
        o.se3(F.GetPose())
        o.m3(F.GetRwc()); o.v3(F.GetOw()); o.v3(F.GetCameraCenter()); o.m3(F.GetRotationInverse())
        o.m3(F.mRcw); o.v3(F.mtcw)
        o.v3(F.GetImuPosition()); o.m3(F.GetImuRotation()); o.se3(F.GetImuPose())
    }
    if !fisheye || F.HasPose() { o.b(F.isSet()) }
    o.b(F.HasVelocity())
    if F.HasVelocity() || vwDefined { o.v3(F.mVw) }
    o.end()
}

/// Mirror of stereo_oracle.cpp dumpFrame. kind: 0 stereo, 1 fisheye, 2 RGB-D.
func xDumpFrame(_ o: inout XOut, _ tag: String, _ F: Frame, _ kind: Int, _ vwDefined: Bool, _ A: Frame?) {
    let fisheye = kind == 1
    o.begin(tag + ".scalars")
    o.i(F.N); o.i(F.mnId - 5000); o.i(F.mnScaleLevels); o.f(F.mfScaleFactor); o.f(F.mfLogScaleFactor)
    o.f(F.mbf); o.f(F.mThDepth); o.d(F.mTimeStamp); o.i(F.monoLeft)
    if F.N > 0 || kind != 2 { o.i(F.monoRight) }
    o.b(F.mbImuPreintegrated)
    o.i(F.mpPrevFrame == nil ? 0 : (F.mpPrevFrame === A ? 1 : 2))
    o.b(F.mpcpi == nil); o.b(F.mpImuPreintegrated == nil); o.b(F.mpImuPreintegratedFrame == nil)
    o.b(F.mpReferenceKF == nil); o.b(F.mpORBextractorRight == nil); o.b(F.mpCamera2 == nil)
    o.b(F.mpORBvocabulary != nil); o.i(F.mNameFile.utf8.count)
    o.m3(F.mK_)
    o.i(F.mDistCoef.count); for v in F.mDistCoef { o.f(v) }
    for v in [Frame.fx, Frame.fy, Frame.cx, Frame.cy, Frame.invfx, Frame.invfy, Frame.mnMinX, Frame.mnMaxX,
              Frame.mnMinY, Frame.mnMaxY, Frame.mfGridElementWidthInv, Frame.mfGridElementHeightInv] { o.f(v) }
    o.b(Frame.mbInitialComputations)
    if fisheye { o.i(F.Nleft); o.i(F.Nright) }
    if F.N > 0 {
        o.f(F.mb); o.i(F.Nleft); o.i(F.Nright)
        if fisheye { o.i(F.mnCloseMPs) }
    }
    o.f(F.mImuBias.bax); o.f(F.mImuBias.bay); o.f(F.mImuBias.baz)
    o.f(F.mImuBias.bwx); o.f(F.mImuBias.bwy); o.f(F.mImuBias.bwz)
    o.end()

    o.begin(tag + ".scales")
    o.i(F.mvScaleFactors.count)
    for v in F.mvScaleFactors { o.f(v) }
    for v in F.mvInvScaleFactors { o.f(v) }
    for v in F.mvLevelSigma2 { o.f(v) }
    for v in F.mvInvLevelSigma2 { o.f(v) }
    o.end()

    o.begin(tag + ".keys"); for k in F.mvKeys { o.kp(k) }; o.end()
    o.begin(tag + ".keysRight"); for k in F.mvKeysRight { o.kp(k) }; o.end()
    o.begin(tag + ".keysUn"); for k in F.mvKeysUn { o.kp(k) }; o.end()
    o.begin(tag + ".desc"); o.cur.append(contentsOf: F.mDescriptors); o.end()
    o.begin(tag + ".descRight"); o.cur.append(contentsOf: F.mDescriptorsRight); o.end()

    o.begin(tag + ".images")
    for m in [F.imgLeft, F.imgRight] { o.i(m.width); o.i(m.height); o.cur.append(contentsOf: m.pixels) }
    o.end()

    if F.N == 0 { xDumpPose(&o, tag, F, fisheye, false); return }

    o.begin(tag + ".stereo")
    o.i(F.mvuRight.count); for v in F.mvuRight { o.f(v) }
    o.i(F.mvDepth.count); for v in F.mvDepth { o.f(v) }
    o.i(F.mvpMapPoints.count); for p in F.mvpMapPoints { o.b(p == nil) }
    o.i(F.mvbOutlier.count); for v in F.mvbOutlier { o.b(v) }
    o.end()

    o.begin(tag + ".twoCameras")
    o.i(F.mvLeftToRightMatch.count); for v in F.mvLeftToRightMatch { o.i(v) }
    o.i(F.mvRightToLeftMatch.count); for v in F.mvRightToLeftMatch { o.i(v) }
    o.i(F.mvStereo3Dpoints.count)
    for i in 0..<F.mvLeftToRightMatch.count where F.mvLeftToRightMatch[i] >= 0 { o.i(i); o.v3(F.mvStereo3Dpoints[i]) }
    o.se3(F.GetRelativePoseTlr()); o.se3(F.GetRelativePoseTrl())
    o.m3(F.GetRelativePoseTlr_rotation()); o.v3(F.GetRelativePoseTlr_translation())
    if fisheye { o.m3(F.mRlr); o.v3(F.mtlr) }
    o.end()

    xDumpGrid(&o, tag + ".grid", F.mGrid)
    xDumpGrid(&o, tag + ".gridRight", F.mGridRight)

    o.begin(tag + ".viewer")
    o.i(F.mmProjectPoints.count)
    for e in 0..<F.mmProjectPoints.count { o.i(F.mmProjectPoints.keys[e]); o.f(F.mmProjectPoints.values[e].x); o.f(F.mmProjectPoints.values[e].y) }
    o.i(F.mmMatchedInImage.count)
    for e in 0..<F.mmMatchedInImage.count { o.i(F.mmMatchedInImage.keys[e]); o.f(F.mmMatchedInImage.values[e].x); o.f(F.mmMatchedInImage.values[e].y) }
    o.end()

    xDumpPose(&o, tag, F, fisheye, vwDefined)
}

func xDumpBow(_ o: inout XOut, _ tag: String, _ F: Frame) {
    o.begin(tag + ".bow")
    o.i(F.mBowVec.count)
    for e in 0..<F.mBowVec.count { o.u(UInt32(F.mBowVec.keys[e])); o.d(F.mBowVec.values[e]) }
    o.i(F.mFeatVec.count)
    for e in 0..<F.mFeatVec.count {
        o.u(UInt32(F.mFeatVec.keys[e])); o.i(F.mFeatVec.values[e].count)
        for x in F.mFeatVec.values[e] { o.u(UInt32(x)) }
    }
    o.end()
}

func xArea(_ o: inout XOut, _ tag: String, _ F: Frame, _ ext: [String: Section]) {
    var r = Reader(ext["in." + tag]!)
    o.begin(tag)
    while !r.atEnd {
        let x = r.f(), y = r.f(), rad = r.f(), mn = r.i(), mx = r.i(), br = r.i()
        let v = F.GetFeaturesInArea(x, y, rad, mn, mx, br != 0)
        o.i(v.count); for i in v { o.i(i) }
        stat["life: GetFeaturesInArea queries" + (br != 0 ? " (right camera)" : ""), default: 0] += 1
        stat["life: GetFeaturesInArea indices returned" + (br != 0 ? " (right camera)" : ""), default: 0] += v.count
    }
    o.end()
}

/// Options in force (OSS_OPTIONS): the timing members must be set exactly when registerTimes is on.
var timingViolations: [String] = []
func checkTimes(_ tag: String, _ F: Frame, _ kind: Int) {
    let on = OrbSlamOptions.current.registerTimes
    let extOK = on ? F.mTimeORB_Ext > 0 : F.mTimeORB_Ext == 0
    // the RGB-D constructor has no stereo-matching timer (as the C++)
    let stOK = (on && kind != 2) ? F.mTimeStereoMatch > 0 : F.mTimeStereoMatch == 0
    if !extOK || !stOK {
        timingViolations.append("\(tag): registerTimes \(on), mTimeORB_Ext \(F.mTimeORB_Ext), mTimeStereoMatch \(F.mTimeStereoMatch)")
    }
}

var nLifeCases = 0, nLifeSections = 0
/// Runs the frame life of stereo_oracle.cpp with the port's Frame on case k; compares with ext_<k>.bin.
func runLife(_ casePath: String, _ extPath: String) -> Bool {
    guard FileManager.default.fileExists(atPath: extPath) else { return true }
    let cpp = readSections(casePath)
    let ext = readSections(extPath)
    let name = String(decoding: cpp["in.name"]!.data, as: UTF8.self)
    if ext["in.threw"] != nil {
        print("  [\(name)] life: the C++ threw: \(String(decoding: ext["in.threw"]!.data, as: UTF8.self))")
        return false
    }
    var rmode = Reader(cpp["in.mode"]!); let kind = rmode.i()
    let fisheye = kind == 1
    let orb = floats(cpp["in.orb"]!)
    let Kf = floats(cpp["in.K"]!)
    let K = kMatrix(Kf)
    let bf = floats(cpp["in.bf"]!)[0]
    let thDepth: Float = 2.75
    let D: [Float] = cpp["in.keysUn"] != nil ? tum1Distortion() : [0, 0, 0, 0]
    let eL = extractor(orb, "L"), eR = extractor(orb, "R")
    let left = grayImage(readImage8(cpp["in.left"]!))
    let calib = IMU.Calib()
    var cam1: GeometricCamera, cam2: GeometricCamera? = nil
    var Tlr = Sophus.SE3f()
    if fisheye {
        var rl = Reader(cpp["in.lap"]!)
        let k1 = KannalaBrandt8(floats(cpp["in.cam1"]!)); k1.mvLappingArea = [rl.i(), rl.i()]
        let k2 = KannalaBrandt8(floats(cpp["in.cam2"]!)); k2.mvLappingArea = [rl.i(), rl.i()]
        cam1 = k1; cam2 = k2
        let tm = floats(cpp["in.TlrMat"]!)
        var T = Matrix4f()
        for r in 0..<4 { for c in 0..<4 { T[r: r, c: c] = tm[r * 4 + c] } }
        Tlr = Converter.toSophus(T)
    } else {
        cam1 = Pinhole(floats(cpp["in.cam1"]!))
    }
    let right = kind == 2 ? OrbGrayImage() : grayImage(readImage8(cpp["in.right"]!))
    var depth = FloatImage(width: 0, height: 0, pixels: [])
    if kind == 2 {
        if let d32 = cpp["in.depth32"] {
            var rd = Reader(d32)
            let dw = rd.i(), dh = rd.i()
            var a = [Float](repeating: 0, count: dw * dh)
            a.withUnsafeMutableBytes { $0.copyBytes(from: rd.b[rd.off..<(rd.off + dw * dh * 4)]) }
            depth = FloatImage(width: dw, height: dh, pixels: a)
        } else {
            var rd = Reader(cpp["in.depth"]!)
            let dw = rd.i(), dh = rd.i()
            var raw = [UInt16](repeating: 0, count: dw * dh)
            raw.withUnsafeMutableBytes { $0.copyBytes(from: rd.b[rd.off..<(rd.off + dw * dh * 2)]) }
            let factor = trackingDepthMapFactor(floats(cpp["in.depthFactor"]!)[0])
            depth = FloatImage(width: dw, height: dh, pixels: trackingConvertDepth(raw, factor))
        }
    }
    func build(_ ts: Double, _ prev: Frame?) -> Frame {
        switch kind {
        case 0: return Frame(left, right, ts, eL, eR, voc, K, D, bf, thDepth, cam1, prev, calib)
        case 1: return Frame(left, right, ts, eL, eR, voc, K, D, bf, thDepth, cam1, cam2!, Tlr, prev, calib)
        default: return Frame(left, depth, ts, eL, voc, K, D, bf, thDepth, cam1, prev, calib)
        }
    }

    var o = XOut()
    Frame.mbInitialComputations = true
    Frame.nNextId = 5000
    let A = build(1.25, nil)
    xDumpFrame(&o, "out.A", A, kind, !fisheye, A)
    if A.N > 0 {
        checkTimes("\(name) A", A, kind)
        A.ComputeBoW(); xDumpBow(&o, "out.A", A)
        var rp = Reader(ext["in.poseA"]!)
        let TA = rp.se3(), vA = rp.v3()
        A.SetPose(TA); A.SetVelocity(vA)
        Frame.mnMinX += 0.5; Frame.mnMinY -= 0.25; Frame.mfGridElementWidthInv *= 1.0625
        Frame.mfGridElementHeightInv *= 0.9375; Frame.cx += 0.75; Frame.cy -= 0.5; Frame.invfy *= 1.03125

        let B = build(1.5, A)
        checkTimes("\(name) B", B, kind)
        xDumpFrame(&o, "out.B", B, kind, false, A)
        xArea(&o, "out.areaB", B, ext)
        var rb = Reader(ext["in.poseB"]!)
        B.SetPose(rb.se3())
        o.begin("out.unprojB")
        if !fisheye {
            for i in 0..<B.N {
                var x = Vector3f(repeating: 0)
                let ok = B.UnprojectStereo(i, &x)
                o.b(ok); o.v3(ok ? x : Vector3f(repeating: 0))
            }
        } else {
            for i in 0..<B.Nleft where B.mvLeftToRightMatch[i] >= 0 { o.i(i); o.v3(B.UnprojectStereoFishEye(i)) }
        }
        o.end()
        B.ComputeBoW()
        for i in stride(from: 0, to: B.N, by: 7) { B.mvbOutlier[i] = true }
        B.mmProjectPoints[3] = Point2f(1.5, 2.5); B.mmProjectPoints[11] = Point2f(-4, 8)
        B.mmMatchedInImage[5] = Point2f(3, 4)

        let C = B.copy()
        if C.mTimeORB_Ext != B.mTimeORB_Ext || C.mTimeStereoMatch != B.mTimeStereoMatch {
            timingViolations.append("\(name): copy() does not copy the timing members")
        }
        xDumpFrame(&o, "out.C", C, kind, false, A)
        xDumpBow(&o, "out.C", C)
        xArea(&o, "out.areaC", C, ext)

        // map points made from C, then isInFrustum under four poses
        let map = Map()
        var mps: [MapPoint] = []
        var rm = Reader(ext["in.mps"]!)
        o.begin("out.mpsMade")
        while !rm.atEnd {
            let P = rm.v3(), idx = rm.i(), nmode = rm.i(), n = rm.v3(), maxS = rm.i(), minS = rm.i()
            let p = MapPoint(P, map, C, idx)
            o.v3(p.GetNormal()); o.f(p.GetMaxDistanceInvariance()); o.f(p.GetMinDistanceInvariance())
            if nmode == 1 { p.mNormalVector = -p.mNormalVector }
            if nmode == 2 { p.mNormalVector = n }
            if maxS != 0 { p.mfMaxDistance *= 0.5 }
            if minS != 0 { p.mfMinDistance *= 3.0 }
            if fisheye && idx >= C.Nleft { stat["life: map points from right keypoints", default: 0] += 1 }
            mps.append(p)
        }
        o.end()
        var rq = Reader(ext["in.posesC"]!)
        let cosLimits: [Float] = [0.5, -1, 0, 0.9]
        o.begin("out.frustumC")
        for pIdx in 0..<4 {
            C.SetPose(rq.se3())
            for mp in mps {
                mp.mTrackProjX = -777; mp.mTrackProjY = -777; mp.mTrackProjXR = -777; mp.mTrackProjYR = -777
                mp.mTrackDepth = -777; mp.mTrackDepthR = -777; mp.mTrackViewCos = -777; mp.mTrackViewCosR = -777
                mp.mnTrackScaleLevel = -777; mp.mnTrackScaleLevelR = -777
                mp.mbTrackInView = true; mp.mbTrackInViewR = true
                let res = C.isInFrustum(mp, cosLimits[pIdx])
                let kindName = fisheye ? "fisheye" : (kind == 0 ? "stereo" : "rgbd")
                stat["life: isInFrustum \(kindName) tests", default: 0] += 1
                if res { stat["life: isInFrustum \(kindName) true", default: 0] += 1 }
                if fisheye && mp.mbTrackInViewR { stat["life: isInFrustum fisheye right camera true", default: 0] += 1 }
                o.b(res); o.b(mp.mbTrackInView); o.b(mp.mbTrackInViewR); o.i(mp.mnTrackScaleLevel); o.i(mp.mnTrackScaleLevelR)
                o.f(mp.mTrackProjX); o.f(mp.mTrackProjY); o.f(mp.mTrackProjXR); o.f(mp.mTrackProjYR)
                o.f(mp.mTrackViewCos); o.f(mp.mTrackViewCosR); o.f(mp.mTrackDepth); o.f(mp.mTrackDepthR)
            }
        }
        o.end()
        stat["life: frames with keypoints (A, B, copy C each)", default: 0] += 1
    } else {
        stat["life: frames without keypoints (A only)", default: 0] += 1
    }
    nLifeCases += 1
    // strict: every out.* section byte for byte (no NaN tolerance)
    var ok = true
    for key in ext.keys.sorted() where key.hasPrefix("out.") {
        nLifeSections += 1
        guard let s = o.s[key] else { print("  [\(name)] \(key): not computed by the Swift side"); ok = false; continue }
        if ext[key]!.data == s { continue }
        ok = false
        let c = ext[key]!.data
        var first = -1
        for q in 0..<min(c.count, s.count) where c[q] != s[q] { first = q; break }
        print("  [\(name)] \(key): differs (C++ \(c.count) bytes, Swift \(s.count) bytes, first difference at byte \(first))")
        if key == "out.frustumC" && c.count == s.count {
            // records of 43 bytes: res, inView, inViewR (bytes), level, levelR (int32), 8 floats
            func rec(_ a: [UInt8], _ r: Int) -> String {
                let o = r * 43
                func f(_ k: Int) -> Float { var v: Float = 0; withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: a[(o + k)..<(o + k + 4)]) }; return v }
                func i(_ k: Int) -> Int32 { var v: Int32 = 0; withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: a[(o + k)..<(o + k + 4)]) }; return v }
                return "\(a[o]) \(a[o + 1]) \(a[o + 2]) lev \(i(3)) \(i(7)) proj \(f(11)) \(f(15)) \(f(19)) \(f(23)) cos \(f(27)) \(f(31)) depth \(f(35)) \(f(39))"
            }
            for r in 0..<(c.count / 43) where c[(r * 43)..<(r * 43 + 43)] != s[(r * 43)..<(r * 43 + 43)] {
                print("    pose \(r / (c.count / 172)) point \(r % (c.count / 172)): C++   \(rec(c, r))")
                print("    pose \(r / (c.count / 172)) point \(r % (c.count / 172)): Swift \(rec(s, r))")
            }
        }
    }
    for key in o.s.keys.sorted() where ext[key] == nil {
        print("  [\(name)] \(key): computed by Swift but absent in the C++ output"); ok = false
    }
    return ok
}

// MARK: - main

let args = CommandLine.arguments
guard args.count >= 2 else { print("usage: frame_stereo_check <workdir>"); exit(2) }
let work = args[1]
guard let ncs = try? String(contentsOfFile: work + "/cases.txt", encoding: .utf8), let nCases = Int(ncs.trimmingCharacters(in: .whitespacesAndNewlines)) else {
    print("no cases.txt in \(work)"); exit(2)
}
// OSS_OPTIONS="threads,registerTimes": run the constructors with those options (results must not change)
if let o = ProcessInfo.processInfo.environment["OSS_OPTIONS"] { print("unknown options: \(OrbSlamOptions.current.apply(o))") }
var perMode: [String: (Int, Int)] = [:]
for k in 0..<nCases {
    let path = String(format: "%@/case_%04d.bin", work, k)
    var (name, ok) = runCase(path)
    if !runLife(path, String(format: "%@/ext_%d.bin", work, k)) { ok = false; print("  (frame life of case \(k) differs)") }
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
print("frame life (stereo_oracle.cpp): \(nLifeCases) cases, \(nLifeSections) sections compared")
if !timingViolations.isEmpty {
    nCasesFailed += 1
    print("timing members (OrbSlamOptions.registerTimes \(OrbSlamOptions.current.registerTimes)): \(timingViolations.count) violations")
    for v in timingViolations.prefix(10) { print("  \(v)") }
} else {
    print("timing members: set exactly when registerTimes is on (registerTimes \(OrbSlamOptions.current.registerTimes), threads \(OrbSlamOptions.current.threads))")
}
if nCasesFailed == 0 {
    print("FRAME STEREO CHECK PASSED: \(nCases) cases, every section bit-identical")
    exit(0)
} else {
    print("FRAME STEREO CHECK FAILED: \(nCasesFailed) of \(nCases) cases differ")
    exit(1)
}
