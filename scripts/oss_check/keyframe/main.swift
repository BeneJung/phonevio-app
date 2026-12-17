//
//  main.swift  (scripts/oss_check/keyframe)
//  phonevio: Swift check for the verification of OrbSlamSwift unit "keyframe"
//  (KeyFrame.swift, KeyFrameDatabase.swift) against the ORIGINAL C++ (oracle.cpp in this folder).
//
//  What is compared (text dumps, floats as bit patterns, line by line):
//    - KeyFrame construction from real Frames (the 16 real test frames of frames.txt, ORB features,
//      BoW of ORBvoc.bin, a Pinhole camera with radial-tangential distortion, the IMU calibration of
//      iphone-lego1 with a translation added): features / BoW hashes, image bounds, grid, intrinsics,
//      SetPose (Tcw, Twc, camera centre, IMU position / rotation / pose), GetFeaturesInArea (keypoint
//      neighbourhoods and border / outside cases), IsInImage, UnprojectStereo, ProjectPointDistort,
//      ProjectPointUnDistort.
//    - The covisibility graph and spanning tree on a synthetic map: map points with synthetic
//      positions observed by the real keypoints (MapPoint::AddObservation + KeyFrame::AddMapPoint,
//      inserted incrementally keyframe by keyframe, each followed by UpdateConnections and
//      KeyFrameDatabase::add as in LocalMapping); then GetVectorCovisibleKeyFrames + GetWeight,
//      GetConnectedKeyFrames, GetBestCovisibilityKeyFrames(3/10), GetCovisiblesByWeight(0..1000),
//      parents / children, loop edges, GetNumberMPs, TrackedMapPoints(0/2/3), GetMapPoints,
//      ComputeSceneMedianDepth(1/2/4), map point observations and the Map counters, after: the build,
//      UpdateConnections of all, AddConnection, AddLoopEdge + SetBadFlag + SetErase, SetNotErase +
//      SetBadFlag + SetErase, a sequence of SetBadFlag (initial keyframes = no-op; spanning-tree repair),
//      UpdateConnections of the survivors.
//    - KeyFrameDatabase: DetectRelocalizationCandidates (16 real query frames, two maps) and
//      DetectNBestCandidates (every good keyframe, 3 candidates) with the per-keyframe query markers,
//      words and scores; then with a bad map, after clearMap, after erase, after clear.
//  Two scenarios: "distinct" (every covisibility weight in the graph is distinct: no ties, so the
//  C++ pointer order cannot matter) and "random" (map points seen by 2..5 keyframes: many ties).
//  The oracle runs each scenario in three allocation modes (see oracle.cpp): "ordered" (address order
//  = mnId order, the order the port uses) must be identical in both scenarios; "reversed" (address
//  order opposite) must be identical in "distinct", and its differences in "random" are the tie cases
//  (reported, expected: PORTING.md section 4); "heap" (malloc's address order) must be identical in
//  "distinct" and is informative in "random".
//
//  Build:  scripts/oss_check/keyframe/build.sh <OrbSlamSwift folder> <outdir>
//  Run:    <outdir>/keyframe_check <outdir>/keyframe_oracle <workdir> [frames.txt] [ORBvoc.bin]
//          (defaults: $FRAMES or ../reference/frames.txt, vocabulary/ORBvoc.bin of the app)
//  Exit 0 = every required comparison identical ("KEYFRAME CHECK PASSED").
//
//  This program uses a translation of ORB-SLAM3 and is therefore under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez.
//

import Foundation
import ImageIO
import CoreGraphics

// OSS_OPTIONS: OrbSlamOptions for the port by name (threads, registerTimes), comma-separated as in
// scripts/oss_run (default: every option off).
let ossEnvOptions: OrbSlamOptions = {
    var o = OrbSlamOptions()
    let unknown = o.apply(ProcessInfo.processInfo.environment["OSS_OPTIONS"] ?? "")
    if !unknown.isEmpty {
        FileHandle.standardError.write("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))\n".data(using: .utf8)!)
        exit(2)
    }
    return o
}()
OrbSlamOptions.current = ossEnvOptions

// MARK: arguments

let args = CommandLine.arguments
if args.count < 3 || args.contains("--help") {
    print("usage: keyframe_check <oracle> <workdir> [frames.txt] [ORBvoc.bin]")
    exit(1)
}
let oraclePath = args[1]
let workDir = args[2]
let framesFile = args.count > 3 ? args[3]
    : (ProcessInfo.processInfo.environment["FRAMES"] ?? URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../reference/frames.txt").standardized.path)
let vocPath = args.count > 4 ? args[4] : URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../vocabulary/ORBvoc.bin").standardized.path
try? FileManager.default.createDirectory(atPath: workDir, withIntermediateDirectories: true)

// MARK: images

func grayImage(_ url: URL) -> OrbGrayImage? {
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
    return ok ? OrbGrayImage(width: w, height: h, pixels: buf) : nil
}

struct Writer {
    var d = Data()
    mutating func i32(_ v: Int) { var x = Int32(v); withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    mutating func f32(_ v: Float) { var x = v; withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    mutating func f64(_ v: Double) { var x = v; withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    mutating func bytes(_ b: [UInt8]) { d.append(contentsOf: b) }
}

func writeRaw(_ g: OrbGrayImage, _ path: String) {
    var w = Writer(); w.i32(g.width); w.i32(g.height); w.bytes(g.pixels)
    try! w.d.write(to: URL(fileURLWithPath: path))
}

// frames.txt lines that are not absolute are relative to the folder that holds app/ and code/
func framePath(_ p: String) -> String { p.hasPrefix("/") ? p : URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../../..").standardized.path + "/" + p }
guard let framesText = try? String(contentsOfFile: framesFile, encoding: .utf8) else { print("cannot read \(framesFile)"); exit(2) }
let framePaths = framesText.split(separator: "\n").map { String($0).trimmingCharacters(in: .whitespaces) }.filter { !$0.isEmpty }.map(framePath)
// Query frames for relocalisation: the image three positions later in the same recording.
var queryPaths: [String] = []
for p in framePaths {
    let url = URL(fileURLWithPath: p)
    let dir = url.deletingLastPathComponent().path
    let names = ((try? FileManager.default.contentsOfDirectory(atPath: dir)) ?? []).filter { $0.hasSuffix(".png") }.sorted()
    let i = names.firstIndex(of: url.lastPathComponent) ?? 0
    queryPaths.append(dir + "/" + names[min(i + 3, names.count - 1)])
}
func timestamp(_ p: String) -> Double { (Double(URL(fileURLWithPath: p).deletingPathExtension().lastPathComponent) ?? 0) / 1e9 }

var kfImages: [OrbGrayImage] = []
var qImages: [OrbGrayImage] = []
for (i, p) in framePaths.enumerated() {
    guard let g = grayImage(URL(fileURLWithPath: p)) else { print("cannot read \(p)"); exit(3) }
    kfImages.append(g); writeRaw(g, workDir + "/img_\(i).raw")
}
for (i, p) in queryPaths.enumerated() {
    guard let g = grayImage(URL(fileURLWithPath: p)) else { print("cannot read \(p)"); exit(3) }
    qImages.append(g); writeRaw(g, workDir + "/q_\(i).raw")
}
let nKF = kfImages.count
print("frames: \(nKF) keyframe images, \(qImages.count) query images")

// MARK: scenario

struct SplitMix {
    var s: UInt64
    mutating func next() -> UInt64 { s &+= 0x9E3779B97F4A7C15; var z = s; z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9; z = (z ^ (z >> 27)) &* 0x94D049BB133111EB; return z ^ (z >> 31) }
    mutating func unit() -> Float { Float(next() >> 40) / Float(1 << 24) }
    mutating func range(_ a: Float, _ b: Float) -> Float { a + (b - a) * unit() }
    mutating func int(_ n: Int) -> Int { Int(next() % UInt64(n)) }
}

struct KFSpec { var map: Int; var ts: Double; var q: [Float]; var t: [Float]; var frameBow: Int }
struct MPSpec { var p: [Float]; var obs: [(Int, Int)] }
struct Scenario {
    var name: String
    var fx: Float = 447.0372, fy: Float = 447.0372, cx: Float = 318.4605, cy: Float = 242.7765
    var dist: [Float] = []
    // IMU.T_b_c1 of iphone-lego1 (rotation as a quaternion) with a translation added
    var bq: [Float] = [0, 0.70710677, -0.70710677, 0]
    var bt: [Float] = [0.012, -0.034, 0.0056]
    var ng: Float = 2.4e-3, na: Float = 1.6e-2, ngw: Float = 2e-5, naw: Float = 5.5e-5
    var nFeatures = 1500, scale: Float = 1.2, nLevels = 8, iniTh = 20, minTh = 7
    var kfs: [KFSpec] = []
    var qts: [Double] = []
    var mps: [MPSpec] = []
    var loopKF = 7, loopTarget = 2, notEraseKF = 10
    var badKFs = [0, 5, 3, 13, 12, 6, 9, 1]
    var addKF = 8, addTarget = 9, addW = 999
    var nBest = 3
    var nProj = 12

    func write(_ path: String) {
        var w = Writer()
        w.i32(0x4B46434B)
        w.f32(fx); w.f32(fy); w.f32(cx); w.f32(cy)
        w.i32(dist.count); dist.forEach { w.f32($0) }
        bq.forEach { w.f32($0) }; bt.forEach { w.f32($0) }
        w.f32(ng); w.f32(na); w.f32(ngw); w.f32(naw)
        w.i32(nFeatures); w.f32(scale); w.i32(nLevels); w.i32(iniTh); w.i32(minTh)
        w.i32(kfs.count)
        for k in kfs { w.i32(k.map); w.f64(k.ts); k.q.forEach { w.f32($0) }; k.t.forEach { w.f32($0) }; w.i32(k.frameBow) }
        w.i32(qts.count); qts.forEach { w.f64($0) }
        w.i32(mps.count)
        for m in mps { m.p.forEach { w.f32($0) }; w.i32(m.obs.count); for o in m.obs { w.i32(o.0); w.i32(o.1) } }
        w.i32(loopKF); w.i32(loopTarget); w.i32(notEraseKF)
        w.i32(badKFs.count); badKFs.forEach { w.i32($0) }
        w.i32(addKF); w.i32(addTarget); w.i32(addW)
        w.i32(nBest)
        w.i32(nProj)
        try! w.d.write(to: URL(fileURLWithPath: path))
    }
}

// Number of keypoints of each keyframe image (= Frame.N), without creating Frames (Frame ids must
// stay in step with the oracle).
let countExtractor = ORBExtractor(nFeatures: 1500, scaleFactor: 1.2, nLevels: 8, iniThFAST: 20, minThFAST: 7)
let kfN: [Int] = kfImages.map { g in
    g.pixels.withUnsafeBufferPointer { countExtractor.extract(gray: $0.baseAddress!, width: g.width, height: g.height, stride: g.width, lappingArea: (0, 1000)).keypoints.count }
}
print("keypoints per keyframe: \(kfN)")

func baseScenario(_ name: String, _ seed: UInt64, _ dist: [Float]) -> (Scenario, SplitMix) {
    var sc = Scenario(name: name)
    sc.dist = dist
    var rng = SplitMix(s: seed)
    for k in 0..<nKF {
        let q: [Float] = [1, rng.range(-0.1, 0.1), rng.range(-0.1, 0.1), rng.range(-0.1, 0.1)]
        let t: [Float] = [-0.2 * Float(k) + rng.range(-0.05, 0.05), rng.range(-0.1, 0.1), rng.range(-0.1, 0.1)]
        sc.kfs.append(KFSpec(map: k >= 12 ? 1 : 0, ts: timestamp(framePaths[k]), q: q, t: t, frameBow: k % 2 == 0 ? 1 : 0))
    }
    sc.qts = queryPaths.map { timestamp($0) }
    return (sc, rng)
}
func randomPos(_ rng: inout SplitMix) -> [Float] { [rng.range(-4, 4), rng.range(-3, 3), rng.range(-0.5, 9)] }

// "distinct": pairs (i, j), 1 <= j - i <= 5, each with its own number of shared map points (all
// weights distinct, some below the threshold 15; KF 1 only sees KF 0 with 7 < 15: the nmax branch).
func scenarioDistinct() -> Scenario {
    var (sc, rng) = baseScenario("distinct", 20261203, [0.08, -0.15, 0.0012, -0.0008, 0.05])
    var pairs: [(Int, Int)] = []
    for i in 0..<nKF { for j in (i + 1)..<min(i + 6, nKF + 0) where j < nKF { pairs.append((i, j)) } }
    var weights = Array(3..<(3 + pairs.count))
    for i in stride(from: weights.count - 1, to: 0, by: -1) { weights.swapAt(i, rng.int(i + 1)) }
    let i7 = weights.firstIndex(of: 7)!
    weights.swapAt(0, i7)                       // pairs[0] = (0, 1)
    var next = [Int](repeating: 0, count: nKF)
    for (pi, pr) in pairs.enumerated() {
        for _ in 0..<weights[pi] {
            let a = next[pr.0], b = next[pr.1]
            next[pr.0] += 1; next[pr.1] += 1
            sc.mps.append(MPSpec(p: randomPos(&rng), obs: [(pr.0, a), (pr.1, b)]))
        }
    }
    for k in 0..<nKF where next[k] > kfN[k] { print("scenario distinct: KF \(k) needs \(next[k]) keypoints, has \(kfN[k])"); exit(4) }
    // The map points must be created in the order of their first keyframe (as the oracle and the
    // replay below do: created when the first observing keyframe is inserted, in spec order).
    return sc
}

// "random": map points seen by 2..5 keyframes of a window of 6 (many equal weights).
func scenarioRandom() -> Scenario {
    var (sc, rng) = baseScenario("random", 77, [-0.05, 0.02, 0.0005, 0.0003])
    var next = [Int](repeating: 0, count: nKF)
    for _ in 0..<1400 {
        let s = rng.int(nKF - 1)
        let win = Array(s..<min(s + 6, nKF))
        let m = min(2 + rng.int(4), win.count)
        var pick = win
        for i in stride(from: pick.count - 1, to: 0, by: -1) { pick.swapAt(i, rng.int(i + 1)) }
        let chosen = Array(pick[0..<m]).sorted()
        if chosen.contains(where: { next[$0] >= kfN[$0] }) { continue }
        var obs: [(Int, Int)] = []
        for k in chosen { obs.append((k, next[k])); next[k] += 1 }
        sc.mps.append(MPSpec(p: randomPos(&rng), obs: obs))
    }
    return sc
}

// MARK: dump (the same format as oracle.cpp)

func hexf(_ v: Float) -> String { String(format: "%08x", v.bitPattern) }
func hexd(_ v: Double) -> String { String(format: "%016llx", v.bitPattern) }
struct FNV {
    var h: UInt64 = 1469598103934665603
    mutating func bytes<T>(_ v: T) { var x = v; withUnsafeBytes(of: &x) { for c in $0 { h ^= UInt64(c); h = h &* 1099511628211 } } }
    mutating func i(_ v: Int) { bytes(Int64(v)) }
    mutating func f(_ v: Float) { bytes(v) }
    mutating func d(_ v: Double) { bytes(v) }
    var hex: String { String(format: "%016llx", h) }
}
func ids(_ v: [KeyFrame]) -> String { "[" + v.map { String($0.mnId) }.joined(separator: ",") + "]" }
func sortedKF(_ s: RefSet<KeyFrame>) -> [KeyFrame] { s.array.sorted { $0.mnId < $1.mnId } }
func m3(_ R: Matrix3f) -> String { var s: [String] = []; for r in 0..<3 { for c in 0..<3 { s.append(hexf(R[r: r, c: c])) } }; return s.joined(separator: ",") }
func v3(_ v: Vector3f) -> String { hexf(v.x) + "," + hexf(v.y) + "," + hexf(v.z) }

final class Replay {
    var out: [String] = []
    var kfs: [KeyFrame] = []
    var mps: [MapPoint?] = []
    var maps: [Map] = []

    func dumpCovis(_ phase: String) {
        out.append("PHASE \(phase)")
        let wq = [0, 14, 15, 16, 30, 60, 1000]
        for kf in kfs {
            var s = "C \(kf.mnId) bad=\(kf.isBad() ? 1 : 0)"
            s += " parent=" + (kf.GetParent().map { String($0.mnId) } ?? "-1")
            s += " childs=" + ids(sortedKF(kf.GetChilds()))
            let ord = kf.GetVectorCovisibleKeyFrames()
            s += " ord=[" + ord.map { "\($0.mnId):\(kf.GetWeight($0))" }.joined(separator: ",") + "]"
            let conn = sortedKF(kf.GetConnectedKeyFrames())
            s += " set=[" + conn.map { "\($0.mnId):\(kf.GetWeight($0))" }.joined(separator: ",") + "]"
            s += " b3=" + ids(kf.GetBestCovisibilityKeyFrames(3)) + " b10=" + ids(kf.GetBestCovisibilityKeyFrames(10))
            for w in wq { s += " w\(w)=" + ids(kf.GetCovisiblesByWeight(w)) }
            s += " loop=" + ids(sortedKF(kf.GetLoopEdges()))
            let nmp = kf.GetNumberMPs()
            s += " nmp=\(nmp) tr0=\(kf.TrackedMapPoints(0)) tr2=\(kf.TrackedMapPoints(2)) tr3=\(kf.TrackedMapPoints(3))"
            let mpid = kf.GetMapPoints().array.map { $0.mnId }.sorted()
            var h = FNV(); for x in mpid { h.i(x) }
            s += " mps=\(mpid.count):\(h.hex)"
            if nmp > 0 { s += " med=" + hexf(kf.ComputeSceneMedianDepth(1)) + "," + hexf(kf.ComputeSceneMedianDepth(2)) + "," + hexf(kf.ComputeSceneMedianDepth(4)) }
            out.append(s)
        }
        for mpo in mps {
            guard let mp = mpo else { continue }
            var o: [(Int, Int)] = []
            for (k, v) in mp.GetObservations() { o.append((k.mnId, v.0)) }
            o.sort { $0.0 != $1.0 ? $0.0 < $1.0 : $0.1 < $1.1 }
            out.append("M \(mp.mnId) bad=\(mp.isBad() ? 1 : 0) nobs=\(mp.Observations()) obs=[" + o.map { "\($0.0):\($0.1)" }.joined(separator: ",") + "]")
        }
        for m in 0..<2 {
            out.append("MAP \(m) nkf=\(maps[m].KeyFramesInMap()) nmp=\(maps[m].MapPointsInMap()) lower=\(maps[m].GetLowerKFID()) max=\(maps[m].GetMaxKFid()) init=\(maps[m].GetInitKFid())")
        }
    }

    func dumpGeometry(_ projMPs: [[MapPoint]]) {
        out.append("PHASE geometry")
        for (k, kf) in kfs.enumerated() {
            var hk = FNV(), hu = FNV(), hd = FNV(), hb = FNV(), hf = FNV()
            for p in kf.mvKeys { hk.f(p.x); hk.f(p.y); hk.f(p.angle); hk.i(p.octave) }
            for p in kf.mvKeysUn { hu.f(p.x); hu.f(p.y); hu.i(p.octave) }
            for b in kf.mDescriptors { hd.bytes(b) }
            for i in 0..<kf.mBowVec.count { hb.i(kf.mBowVec.keys[i]); hb.d(kf.mBowVec.values[i]) }
            for i in 0..<kf.mFeatVec.count { hf.i(kf.mFeatVec.keys[i]); for x in kf.mFeatVec.values[i] { hf.i(x) } }
            out.append("F \(kf.mnId) frame=\(kf.mnFrameId) N=\(kf.N) keys=\(hk.hex) keysUn=\(hu.hex) desc=\(hd.hex) bow=\(kf.mBowVec.count):\(hb.hex) feat=\(kf.mFeatVec.count):\(hf.hex)")
            out.append("B \(kf.mnId) minX=\(kf.mnMinX) minY=\(kf.mnMinY) maxX=\(kf.mnMaxX) maxY=\(kf.mnMaxY) gw=\(hexf(kf.mfGridElementWidthInv)) gh=\(hexf(kf.mfGridElementHeightInv)) fx=\(hexf(kf.fx)) fy=\(hexf(kf.fy)) cx=\(hexf(kf.cx)) cy=\(hexf(kf.cy)) ifx=\(hexf(kf.invfx)) ify=\(hexf(kf.invfy)) ts=\(hexd(kf.mTimeStamp))")
            let Tcw = kf.GetPose(), Twc = kf.GetPoseInverse(), Twb = kf.GetImuPose()
            out.append("P \(kf.mnId) Rcw=\(m3(Tcw.rotationMatrix())) tcw=\(v3(Tcw.translation())) Rwc=\(m3(Twc.rotationMatrix())) twc=\(v3(Twc.translation())) O=\(v3(kf.GetCameraCenter())) Owb=\(v3(kf.GetImuPosition())) Rwb=\(m3(kf.GetImuRotation())) twb=\(v3(Twb.translation())) R=\(m3(kf.GetRotation())) t=\(v3(kf.GetTranslation()))")
            var q: [Float] = []
            let N = kf.N
            for j in [0, N / 3, (2 * N) / 3, N - 1] { for r: Float in [10.0, 31.5] { q.append(kf.mvKeysUn[j].x); q.append(kf.mvKeysUn[j].y); q.append(r) } }
            let fixedQ: [[Float]] = [[320, 240, 40], [0, 0, 15], [639.9, 479.9, 8], [-20, -20, 25], [700, 240, 30], [320, 240, 0.5],
                                     [100.25, 50.75, 100], [-200, 240, 30], [320, 900, 30], [320, -300, 30], [1000, 240, 400]]
            for f in fixedQ { q += f }
            for i in stride(from: 0, to: q.count, by: 3) {
                let v = kf.GetFeaturesInArea(q[i], q[i + 1], q[i + 2])
                out.append("A \(kf.mnId) \(i / 3) [" + v.map { String($0) }.joined(separator: ",") + "]")
            }
            let x0 = Float(kf.mnMinX), y0 = Float(kf.mnMinY), x1 = Float(kf.mnMaxX), y1 = Float(kf.mnMaxY)
            let pts: [(Float, Float)] = [(0, 0), (x0, y0), (x0 - 1e-3, y0), (x0, y0 - 1e-3), (x1 - 1e-3, y1 - 1e-3), (x1, 10), (10, y1),
                                         (319.5, 239.5), (-1000, 10), (10, 1e6), (x1 - 0.5, y0 + 0.25)]
            var s = "I \(kf.mnId)"
            for p in pts { s += kf.IsInImage(p.0, p.1) ? " 1" : " 0" }
            var x3D = Vector3f(7, 7, 7)
            let us = kf.UnprojectStereo(0, &x3D)
            out.append(s + " us=\(us ? 1 : 0) \(v3(x3D))")
            for mp in projMPs[k] {
                var kp = Point2f(-7, -7); var u: Float = -7, v: Float = -7
                let r1 = kf.ProjectPointDistort(mp, &kp, &u, &v)
                let s1 = "D \(kf.mnId) \(mp.mnId) \(r1 ? 1 : 0) \(hexf(u)),\(hexf(v)),\(hexf(kp.x)),\(hexf(kp.y))"
                kp = Point2f(-7, -7); u = -7; v = -7
                let r2 = kf.ProjectPointUnDistort(mp, &kp, &u, &v)
                out.append(s1 + " U \(r2 ? 1 : 0) \(hexf(u)),\(hexf(v)),\(hexf(kp.x)),\(hexf(kp.y))")
            }
        }
    }

    func run(_ sc: Scenario, _ voc: ORBVocabulary) {
        // Static state as in a fresh C++ process.
        Frame.nNextId = 0; Frame.mbInitialComputations = true
        KeyFrame.nNextId = 0; MapPoint.nNextId = 0; Map.nNextId = 0

        let extractor = ORBExtractor(nFeatures: sc.nFeatures, scaleFactor: sc.scale, nLevels: sc.nLevels, iniThFAST: sc.iniTh, minThFAST: sc.minTh)
        let cam = Pinhole([sc.fx, sc.fy, sc.cx, sc.cy])
        let Tbc = Sophus.SE3f(Quaternionf(w: sc.bq[0], x: sc.bq[1], y: sc.bq[2], z: sc.bq[3]), Vector3f(sc.bt[0], sc.bt[1], sc.bt[2]))
        let calib = IMU.Calib(Tbc, sc.ng, sc.na, sc.ngw, sc.naw)
        maps = [Map(), Map()]
        let db = KeyFrameDatabase(voc)
        mps = [MapPoint?](repeating: nil, count: sc.mps.count)
        // map points by keyframe (spec order), as the oracle's scan
        var byKF = [[(Int, Int)]](repeating: [], count: sc.kfs.count)
        for (m, spec) in sc.mps.enumerated() { for o in spec.obs { byKF[o.0].append((m, o.1)) } }

        for (k, ks) in sc.kfs.enumerated() {
            let F = Frame(kfImages[k], ks.ts, extractor, voc, cam, sc.dist, 0, 0, nil, calib)
            F.SetPose(Sophus.SE3f(Quaternionf(w: ks.q[0], x: ks.q[1], y: ks.q[2], z: ks.q[3]), Vector3f(ks.t[0], ks.t[1], ks.t[2])))
            if ks.frameBow != 0 { F.ComputeBoW() }
            let pMap = maps[ks.map]
            let kf = KeyFrame(F, pMap, db)
            kfs.append(kf)
            pMap.AddKeyFrame(kf)
            kf.ComputeBoW()
            for (m, idx) in byKF[k] {
                precondition(idx < kf.N, "keypoint index \(idx) >= N \(kf.N) of KF \(k)")
                if mps[m] == nil {
                    let p = sc.mps[m].p
                    mps[m] = MapPoint(Vector3f(p[0], p[1], p[2]), kf, pMap)
                    pMap.AddMapPoint(mps[m]!)
                }
                mps[m]!.AddObservation(kf, idx)
                kf.AddMapPoint(mps[m]!, idx)
            }
            kf.UpdateConnections()
            db.add(kf)
        }
        var projMPs = [[MapPoint]](repeating: [], count: sc.kfs.count)
        for k in 0..<sc.kfs.count {
            for p in kfs[k].GetMapPointMatches() { if let p = p, projMPs[k].count < sc.nProj { projMPs[k].append(p) } }
            for m in stride(from: k, to: sc.mps.count, by: 37) { if let p = mps[m] { projMPs[k].append(p) } }
        }
        dumpGeometry(projMPs)
        dumpCovis("built")

        for kf in kfs { kf.UpdateConnections() }
        dumpCovis("updated")

        kfs[sc.addKF].AddConnection(kfs[sc.addTarget], sc.addW)
        kfs[sc.addKF].AddConnection(kfs[sc.addTarget], sc.addW)
        dumpCovis("addconnection")
        kfs[sc.addKF].UpdateConnections()

        kfs[sc.loopKF].AddLoopEdge(kfs[sc.loopTarget])
        kfs[sc.loopKF].SetBadFlag()
        kfs[sc.loopKF].SetErase()
        kfs[sc.notEraseKF].SetNotErase()
        kfs[sc.notEraseKF].SetBadFlag()
        dumpCovis("noterase")
        kfs[sc.notEraseKF].SetErase()
        dumpCovis("seterase")
        for b in sc.badKFs {
            kfs[b].SetBadFlag()
            dumpCovis("bad\(b)")
        }
        for kf in kfs where !kf.isBad() { kf.UpdateConnections() }
        dumpCovis("reupdated")

        out.append("PHASE kfdb")
        var qf: [Frame] = []
        for (i, ts) in sc.qts.enumerated() {
            let F = Frame(qImages[i], ts, extractor, voc, cam, sc.dist, 0, 0, nil, calib)
            F.ComputeBoW()
            qf.append(F)
        }
        func relocMarks(_ tag: String) -> String {
            "RS " + tag + kfs.map { " \($0.mnId):\($0.mnRelocQuery):\($0.mnRelocWords):\(hexf($0.mRelocScore))" }.joined()
        }
        func prMarks(_ tag: String) -> String {
            "PS " + tag + kfs.map { " \($0.mnId):\($0.mnPlaceRecognitionQuery):\($0.mnPlaceRecognitionWords):\(hexf($0.mPlaceRecognitionScore))" }.joined()
        }
        func reloc(_ tag: String) {
            for i in 0..<qf.count {
                for m in 0..<2 {
                    let c = db.DetectRelocalizationCandidates(qf[i], maps[m])
                    out.append("R \(tag) q=\(i) frame=\(qf[i].mnId) map=\(m) \(ids(c))")
                    out.append(relocMarks("\(tag) q=\(i) map=\(m)"))
                }
            }
        }
        // keyframes of the query frames (map i % 2; not in a map's keyframe set, not in the database)
        var qkfs: [KeyFrame] = []
        for i in 0..<qf.count {
            qkfs.append(KeyFrame(qf[i], maps[i % 2], db))
            qkfs.last!.ComputeBoW()
        }
        // As LoopClosing::NewDetectCommonRegions: the query keyframe is not in the database during the
        // query (erase, query, add again), then the keyframes of the query frames (never added).
        func nbest(_ tag: String) {
            for kf in kfs where !kf.isBad() {
                var vl: [KeyFrame] = [], vm: [KeyFrame] = []
                db.erase(kf)
                db.DetectNBestCandidates(kf, &vl, &vm, sc.nBest)
                db.add(kf)
                out.append("N \(tag) \(kf.mnId) loop=\(ids(vl)) merge=\(ids(vm))")
                out.append(prMarks("\(tag) \(kf.mnId)"))
            }
            for kf in qkfs {
                var vl: [KeyFrame] = [], vm: [KeyFrame] = []
                db.DetectNBestCandidates(kf, &vl, &vm, sc.nBest)
                out.append("N \(tag) q\(kf.mnId) loop=\(ids(vl)) merge=\(ids(vm))")
                out.append(prMarks("\(tag) q\(kf.mnId)"))
            }
        }
        reloc("full")
        nbest("full")
        maps[1].SetBad()
        nbest("map1bad")
        db.clearMap(maps[1])
        reloc("clearmap1")
        nbest("clearmap1")
        db.erase(kfs[1])
        db.erase(kfs[2])
        reloc("erase12")
        db.clear()
        reloc("clear")
        nbest("clear")
        out.append("END")
        for kf in qkfs { kf.releaseReferences() }
    }

    func release() {
        for kf in kfs { kf.releaseReferences() }
        for mp in mps { mp?.releaseReferences() }
        for m in maps { m.releaseReferences() }
    }
}

// MARK: run and compare

func runOracle(_ scen: String, _ mode: String) -> [String]? {
    let outPath = workDir + "/cpp_\(scen)_\(mode).txt"
    let p = Process()
    p.executableURL = URL(fileURLWithPath: oraclePath)
    p.arguments = [vocPath, workDir, workDir + "/scenario_\(scen).bin", mode, outPath]
    p.standardOutput = FileHandle.nullDevice
    do { try p.run() } catch { print("cannot run oracle: \(error)"); return nil }
    p.waitUntilExit()
    if p.terminationStatus != 0 { print("oracle \(scen) \(mode) failed with status \(p.terminationStatus)"); return nil }
    guard let t = try? String(contentsOfFile: outPath, encoding: .utf8) else { return nil }
    return t.split(separator: "\n", omittingEmptySubsequences: false).map(String.init).filter { !$0.isEmpty }
}

/// Compares two dumps. Returns the number of differing lines and prints a summary.
func compare(_ sw: [String], _ cpp: [String], _ label: String, verbose: Bool) -> Int {
    var diff = 0
    var byKind: [String: Int] = [:]
    var shown = 0
    for i in 0..<max(sw.count, cpp.count) {
        let a = i < sw.count ? sw[i] : "<missing>"
        let b = i < cpp.count ? cpp[i] : "<missing>"
        if a != b {
            diff += 1
            let kind = String(a.split(separator: " ").first ?? "?")
            byKind[kind, default: 0] += 1
            if verbose && shown < 6 {
                shown += 1
                print("    line \(i + 1)\n      swift: \(a.prefix(400))\n      c++  : \(b.prefix(400))")
            }
        }
    }
    let kinds = byKind.keys.sorted().map { "\($0):\(byKind[$0]!)" }.joined(separator: " ")
    print("  \(label): \(sw.count) lines, \(diff) differ\(diff > 0 ? " (" + kinds + ")" : "")")
    return diff
}

/// Tie census of a dump: keyframes whose connection list holds equal weights (where the C++ order
/// depends on pointer addresses), per phase.
func tieCensus(_ lines: [String]) -> Int {
    var n = 0
    for l in lines where l.hasPrefix("C ") {
        guard let r = l.range(of: " ord=["), let e = l[r.upperBound...].firstIndex(of: "]") else { continue }
        let ws = l[r.upperBound..<e].split(separator: ",").compactMap { $0.split(separator: ":").last.flatMap { Int($0) } }
        if Set(ws).count != ws.count { n += 1 }
    }
    return n
}

let voc = ORBVocabulary()
guard voc.loadFromBinaryFile(vocPath) else { print("cannot load \(vocPath)"); exit(2) }

var failures = 0
for sc in [scenarioDistinct(), scenarioRandom()] {
    sc.write(workDir + "/scenario_\(sc.name).bin")
    let rp = Replay()
    rp.run(sc, voc)
    rp.release()
    let sw = rp.out
    try! (sw.joined(separator: "\n") + "\n").write(toFile: workDir + "/sw_\(sc.name).txt", atomically: true, encoding: .utf8)
    print("scenario \(sc.name): \(sc.mps.count) map points; keyframe lines with tied weights: \(tieCensus(sw))")
    for mode in ["ordered", "reversed", "heap"] {
        guard let cpp = runOracle(sc.name, mode) else { failures += 1; continue }
        let required = mode == "ordered" || (mode == "reversed" && sc.name == "distinct") || (mode == "heap" && sc.name == "distinct")
        let d = compare(sw, cpp, "\(sc.name) vs C++ \(mode)\(required ? " [required identical]" : " [tie cases, informative]")", verbose: required)
        if required && d > 0 { failures += 1 }
    }
}
if failures == 0 {
    print("KEYFRAME CHECK PASSED")
    exit(0)
} else {
    print("KEYFRAME CHECK FAILED (\(failures))")
    exit(1)
}
