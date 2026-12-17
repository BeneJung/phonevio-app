//
//  main.swift  (scripts/oss_check/orbmatcher)
//  phonevio: verification of OrbSlamSwift unit "orbmatcher" (ORBmatcher.swift) against the ORIGINAL C++
//  of the C++ ORB-SLAM3 build, through the oracle program oracle.cpp of this folder (which this
//  program runs once per scenario).
//
//  How: for every scenario this program decodes the PNGs (8-bit grey as stored) and writes them raw
//  into a work folder; the oracle plays the scenario with the original C++ classes and writes
//  cpp_log.txt (all matcher results and map states) and scene.txt (the yaml parameters and the values
//  produced by C++ code of OTHER units: TwoViewReconstruction poses and points, PoseOptimization poses
//  and outliers, triangulated points, isInFrustum track data). This program then replays the same
//  scenario with the Swift port (Frame, KeyFrame, MapPoint, Map, Pinhole, ORBExtractor, ORBVocabulary,
//  and ORBmatcher, the unit under test), taking the scene values as given, writes sw_log.txt in the
//  same format and compares the two logs line by line. Everything is compared exactly: counts, match
//  vectors (map point ids / keyframe ids / feature indices), the updated points of
//  SearchForInitialization (float bits), and after every Fuse the full map state (each keyframe's
//  match vector; each map point's bad flag, observation count, replacement, observations, descriptor,
//  normal, min/max distance and position as float bits).
//  The isInFrustum track data of the Swift Frame are compared with the C++ ones separately (frame unit)
//  and then overwritten with the C++ values, so that the local-map search tests the matcher alone.
//
//  What is compared (see oracle.cpp for the scenario):
//   - "init" scenarios: consecutive frame pairs of frames.txt from the same recording:
//     SearchForInitialization with (0.9, checkOri, window 100), (0.6, no checkOri, window 10, the updated
//     points of the first call), (0.9, checkOri, window 50, reversed frames): vnMatches12, count,
//     vbPrevMatched.
//   - "seq" scenarios: Tracking::MonocularInitialization on L consecutive frames of every recording:
//     the first frame stays, each following one is matched (window 100) against the points that the
//     previous call updated.
//   - "full" scenarios: four frames (s, s+g, s+2g, s+3g), K start points per recording, g the first gap
//     for which the C++ TwoViewReconstruction succeeds: the init calls, then every public ORBmatcher
//     function on a map built from the real frames (see oracle.cpp header).
//  Pass = every log line identical. Exit code 0 only then.
//
//  Build:  scripts/oss_check/orbmatcher/build.sh <OrbSlamSwift folder> <outdir> [run]
//  Run:    <outdir>/orbmatcher_check [--frames frames.txt] [--runs code/runs] [--per-rec K] [--gaps 1,2,..] [--seq L]
//            [--voc ORBvoc.bin] [--work dir] [--oracle path] [--only rec]
//
//  This program uses a translation of ORB-SLAM3 and is therefore under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of
//  Zaragoza. DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez.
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

setvbuf(stdout, nil, _IOLBF, 0)

// MARK: arguments

let home = FileManager.default.homeDirectoryForCurrentUser.path
let checkDir = URL(fileURLWithPath: #filePath).deletingLastPathComponent()
var oraclePath = URL(fileURLWithPath: CommandLine.arguments[0]).deletingLastPathComponent().appendingPathComponent("orbmatcher_oracle").path
var vocPath = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../vocabulary/ORBvoc.bin").standardized.path
var framesFile: String? = ProcessInfo.processInfo.environment["FRAMES"]
var runsDir = checkDir.appendingPathComponent("../../../../../code/runs").standardized.path
var perRec = 3
var gaps = [1, 2, 3, 4, 6, 8, 10, 12]
var seqLen = 12
var only: String? = nil
var workDir = NSTemporaryDirectory() + "orbmatcher_check_\(getpid())"
do {
    var a = Array(CommandLine.arguments.dropFirst())
    func next() -> String { if a.isEmpty { print("missing value"); exit(2) }; return a.removeFirst() }
    while !a.isEmpty {
        let o = a.removeFirst()
        switch o {
        case "--frames": framesFile = next()
        case "--runs": runsDir = next()
        case "--per-rec": perRec = Int(next())!
        case "--gaps": gaps = next().split(separator: ",").map { Int($0)! }
        case "--seq": seqLen = Int(next())!
        case "--voc": vocPath = next()
        case "--work": workDir = next()
        case "--oracle": oraclePath = next()
        case "--only": only = next()
        default:
            print("usage: orbmatcher_check [--frames f] [--runs dir] [--per-rec K] [--gaps 1,2,..] [--seq L] [--voc v] [--work dir] [--oracle p] [--only rec]")
            exit(o == "--help" ? 0 : 2)
        }
    }
}
if framesFile == nil {
    let def = ProcessInfo.processInfo.environment["FRAMES"] ?? URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../reference/frames.txt").standardized.path
    if FileManager.default.fileExists(atPath: def) { framesFile = def }
}
try? FileManager.default.createDirectory(atPath: workDir, withIntermediateDirectories: true)

var failures = 0
var crossUnit: [String] = []

// MARK: helpers

func runOracle(_ args: [String]) -> String {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: oraclePath)
    p.arguments = args
    let pipe = Pipe()
    p.standardOutput = pipe
    do { try p.run() } catch { print("cannot run oracle \(oraclePath): \(error)"); exit(3) }
    let out = pipe.fileHandleForReading.readDataToEndOfFile()
    p.waitUntilExit()
    if p.terminationStatus != 0 { print("oracle failed (\(p.terminationStatus)) for \(args)"); exit(3) }
    return String(decoding: out, as: UTF8.self)
}

func grayImage(_ path: String) -> OrbGrayImage {
    guard let src = CGImageSourceCreateWithURL(URL(fileURLWithPath: path) as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { print("cannot read \(path)"); exit(3) }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpace(name: CGColorSpace.genericGrayGamma2_2)!, bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    if !ok { print("cannot decode \(path)"); exit(3) }
    return OrbGrayImage(width: w, height: h, pixels: buf)
}
func writeRaw(_ g: OrbGrayImage, _ path: String) {
    var d = Data()
    for v in [Int32(g.width), Int32(g.height)] { var x = v.littleEndian; withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    d.append(contentsOf: g.pixels)
    try! d.write(to: URL(fileURLWithPath: path))
}

func hf(_ f: Float) -> String { String(format: "%08x", f.bitPattern) }
func fh(_ s: String) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }

/// scene.txt: tag -> lines (tokens after the tag), in file order.
struct Scene {
    var lines: [String: [[String]]] = [:]
    init(_ path: String) {
        guard let t = try? String(contentsOfFile: path, encoding: .utf8) else { print("missing \(path)"); exit(3) }
        for l in t.split(separator: "\n") {
            var tok = l.split(separator: " ").map(String.init)
            let tag = tok.removeFirst()
            lines[tag, default: []].append(tok)
        }
    }
    func one(_ tag: String) -> [String] {
        guard let l = lines[tag]?.first else { print("scene: missing \(tag)"); exit(3) }
        return l
    }
    func all(_ tag: String) -> [[String]] { lines[tag] ?? [] }
    func pose(_ tag: String) -> Sophus.SE3f {
        let v = one(tag).map(fh)
        return Sophus.SE3f(Quaternionf(w: v[3], x: v[0], y: v[1], z: v[2]), Vector3f(v[4], v[5], v[6]))
    }
    func sim3(_ tag: String) -> Sophus.Sim3f {
        let v = one(tag).map(fh)
        return Sophus.Sim3f(Quaternionf(w: v[3], x: v[0], y: v[1], z: v[2]), Vector3f(v[4], v[5], v[6]))
    }
}

/// The Swift log, in the oracle's format.
final class Log {
    var s = ""
    func line(_ l: String) { s += l; s += "\n" }
    func mps(_ tag: String, _ n: Int, _ v: [MapPoint?]) {
        var l = "\(tag) n=\(n)"
        for p in v { l += " \(p?.mnId ?? -1)" }
        line(l)
    }
    func kfs(_ tag: String, _ v: [KeyFrame?]) {
        var l = tag
        for p in v { l += " \(p?.mnId ?? -1)" }
        line(l)
    }
    func ints(_ tag: String, _ n: Int, _ v: [Int]) {
        var l = "\(tag) n=\(n)"
        for x in v { l += " \(x)" }
        line(l)
    }
    func pairs(_ tag: String, _ n: Int, _ v: [(Int, Int)]) {
        var l = "\(tag) n=\(n)"
        for p in v { l += " \(p.0):\(p.1)" }
        line(l)
    }
    func pts(_ tag: String, _ v: [Point2f]) {
        var l = tag
        for p in v { l += " \(hf(p.x)),\(hf(p.y))" }
        line(l)
    }
    func state(_ tag: String, _ kfs: [KeyFrame], _ mps: [MapPoint]) {
        for kf in kfs { self.mps("\(tag) KF\(kf.mnId)", 0, kf.GetMapPointMatches()) }
        for mp in mps {
            let obs = mp.GetObservations()
            var o: [(Int, Int)] = []
            for (k, v) in zip(obs.keys, obs.values) { o.append((k.mnId, v.0)) }
            o.sort { $0.0 != $1.0 ? $0.0 < $1.0 : $0.1 < $1.1 }
            var l = "\(tag) MP\(mp.mnId) bad=\(mp.isBad() ? 1 : 0) nobs=\(mp.Observations()) rep=\(mp.GetReplaced()?.mnId ?? -1) obs"
            for e in o { l += " \(e.0):\(e.1)" }
            let n = mp.GetNormal(), w = mp.GetWorldPos()
            l += " d=" + mp.GetDescriptor().map { String(format: "%02x", $0) }.joined()
            l += " n=\(hf(n.x)),\(hf(n.y)),\(hf(n.z)) min=\(hf(mp.GetMinDistanceInvariance())) max=\(hf(mp.GetMaxDistanceInvariance()))"
            l += " w=\(hf(w.x)),\(hf(w.y)),\(hf(w.z))"
            line(l)
        }
    }
}

/// The tag of a log line ("A1", "D3a KF2", "B MP17", ...): the first token, plus KF/MP for state lines.
func lineKey(_ l: Substring) -> String {
    let t = l.split(separator: " ", maxSplits: 2)
    if t.count >= 2 && (t[1].hasPrefix("KF") || t[1].hasPrefix("MP")) { return "\(t[0]) \(t[1])" }
    return String(t.first ?? "")
}

/// State lines of the map before a matcher call depend on other units (map, keyframe, frame); matcher
/// results are the tags listed here and the states after the Fuse calls.
func isPrerequisite(_ key: String) -> Bool {
    let tag = key.split(separator: " ").first.map(String.init) ?? key
    return ["FRAMES", "FRAME2", "FRAME3", "B", "D0", "D2", "E0"].contains(tag) && key != "E0"
}

func compareLogs(_ name: String, _ cppPath: String, _ sw: String) -> (matcherDiff: Int, prereqDiff: Int, lines: Int) {
    guard let cpp = try? String(contentsOfFile: cppPath, encoding: .utf8) else { print("missing \(cppPath)"); exit(3) }
    let a = cpp.split(separator: "\n", omittingEmptySubsequences: false)
    let b = sw.split(separator: "\n", omittingEmptySubsequences: false)
    var md = 0, pd = 0, shown = 0
    if a.count != b.count { print("  [\(name)] line count differs: C++ \(a.count), Swift \(b.count)"); md += 1 }
    for i in 0..<min(a.count, b.count) where a[i] != b[i] {
        let key = lineKey(a[i])
        if isPrerequisite(key) { pd += 1 } else { md += 1 }
        if shown < 6 {
            shown += 1
            print("  [\(name)] DIFF \(key)\(isPrerequisite(key) ? " (prerequisite: other unit)" : ""):")
            let ta = a[i].split(separator: " "), tb = b[i].split(separator: " ")
            var k = 0
            while k < min(ta.count, tb.count) && ta[k] == tb[k] { k += 1 }
            let ctx = { (t: [Substring]) -> String in t[max(0, k - 2)..<min(t.count, k + 4)].joined(separator: " ") }
            print("      token \(k): C++   ... \(ctx(ta))")
            print("      token \(k): Swift ... \(ctx(tb))")
        }
    }
    return (md, pd, a.count)
}

// MARK: vocabulary

print("== loading \(vocPath)")
let voc = ORBVocabulary()
let t0 = Date()
if !voc.loadFromBinaryFile(vocPath) { print("cannot load vocabulary"); exit(3) }
print(String(format: "   loaded in %.1f s", Date().timeIntervalSince(t0)))

// MARK: the Swift replay of the oracle's scenario

func resetStatics() {
    Frame.nNextId = 0
    Frame.mbInitialComputations = true
    KeyFrame.nNextId = 0
    MapPoint.nNextId = 0
    Map.nNextId = 0
}

/// Plays the scenario of oracle.cpp with the Swift port. Returns the log text.
func replay(_ dir: String, _ mode: String, _ images: [OrbGrayImage]) -> String {
    resetStatics()
    let L = Log()
    let scene = Scene(dir + "/scene.txt")
    let full = mode == "full"
    let P = scene.one("PARAMS")
    let fx = fh(P[0]), fy = fh(P[1]), cx = fh(P[2]), cy = fh(P[3])
    let nFeatures = Int(P[4])!, scaleFactor = fh(P[5]), nLevels = Int(P[6])!, iniTh = Int(P[7])!, minTh = Int(P[8])!
    let pCam = Pinhole([fx, fy, cx, cy])
    let dist: [Float] = [0, 0, 0, 0]
    let iniExt = ORBExtractor(nFeatures: 5 * nFeatures, scaleFactor: scaleFactor, nLevels: nLevels, iniThFAST: iniTh, minThFAST: minTh)
    let ext = ORBExtractor(nFeatures: nFeatures, scaleFactor: scaleFactor, nLevels: nLevels, iniThFAST: iniTh, minThFAST: minTh)
    let calib = IMU.Calib()

    if mode == "seq" {
        // Tracking::MonocularInitialization, as oracle.cpp
        let Fini = Frame(images[0], 0.0, iniExt, voc, pCam, dist, 0, 0, nil, calib)
        var prev = Fini.mvKeysUn.map { Point2f($0.x, $0.y) }
        let matcher = ORBmatcher(0.9, true)
        var Fprev = Fini
        for k in 1..<images.count {
            let Fk = Frame(images[k], 0.1 * Double(k), iniExt, voc, pCam, dist, 0, 0, Fprev, calib)
            var m: [Int] = []
            let n = matcher.SearchForInitialization(Fini, Fk, &prev, &m, 100)
            L.line("SEQ\(k) N=\(Fk.N)")
            L.ints("S\(k)", n, m); L.pts("S\(k)prev", prev)
            Fprev = Fk
        }
        return L.s
    }

    let F0 = Frame(images[0], 0.0, iniExt, voc, pCam, dist, 0, 0, nil, calib)
    let F1 = Frame(images[1], 0.1, iniExt, voc, pCam, dist, 0, 0, F0, calib)
    L.line("FRAMES N0=\(F0.N) N1=\(F1.N)")

    // ---- A ----
    var prev = F0.mvKeysUn.map { Point2f($0.x, $0.y) }
    var m12: [Int] = []
    let nA1: Int
    do {
        let matcher = ORBmatcher(0.9, true)
        nA1 = matcher.SearchForInitialization(F0, F1, &prev, &m12, 100)
        L.ints("A1", nA1, m12); L.pts("A1prev", prev)
    }
    do {
        var prev2 = prev
        var m: [Int] = []
        let matcher = ORBmatcher(0.6, false)
        let n = matcher.SearchForInitialization(F0, F1, &prev2, &m, 10)
        L.ints("A2", n, m); L.pts("A2prev", prev2)
    }
    do {
        var prev3 = F1.mvKeysUn.map { Point2f($0.x, $0.y) }
        var m: [Int] = []
        let matcher = ORBmatcher(0.9, true)
        let n = matcher.SearchForInitialization(F1, F0, &prev3, &m, 50)
        L.ints("A3", n, m); L.pts("A3prev", prev3)
    }
    if !full { return L.s }

    // ---- B ----
    if scene.one("B").first != "ok" { L.line("B fail"); return L.s }
    L.line("B ok")
    let Tc0w = scene.pose("POSE0"), Tc1w = scene.pose("POSE1")
    F0.SetPose(Tc0w); F1.SetPose(Tc1w)
    F0.ComputeBoW(); F1.ComputeBoW()
    let pMap = Map()
    let KF0 = KeyFrame(F0, pMap, nil)
    let KF1 = KeyFrame(F1, pMap, nil)
    KF0.ComputeBoW(); KF1.ComputeBoW()
    pMap.AddKeyFrame(KF0); pMap.AddKeyFrame(KF1)
    var allKFs: [KeyFrame] = [KF0, KF1]
    var allMPs: [MapPoint] = []
    for l in scene.all("MP0") {
        let i = Int(l[0])!, j = Int(l[1])!
        let w = Vector3f(fh(l[2]), fh(l[3]), fh(l[4]))
        let pMP = MapPoint(w, KF1, pMap)
        KF0.AddMapPoint(pMP, i); KF1.AddMapPoint(pMP, j)
        pMP.AddObservation(KF0, i); pMP.AddObservation(KF1, j)
        pMP.ComputeDistinctiveDescriptors(); pMP.UpdateNormalAndDepth()
        F1.mvpMapPoints[j] = pMP; F1.mvbOutlier[j] = false
        pMap.AddMapPoint(pMP)
        allMPs.append(pMP)
    }
    L.state("B", allKFs, allMPs)

    // ---- C ----
    let F2 = Frame(images[2], 0.2, ext, voc, pCam, dist, 0, 0, F1, calib)
    F2.ComputeBoW()
    L.line("FRAME2 N=\(F2.N)")
    F2.SetPose(scene.pose("POSE2P"))
    let empty2 = [MapPoint?](repeating: nil, count: F2.N)
    do {
        let matcher = ORBmatcher(0.9, true)
        F2.mvpMapPoints = empty2
        var n = matcher.SearchByProjection(F2, F1, 15, false)
        L.mps("C1b", n, F2.mvpMapPoints)
        F2.mvpMapPoints = empty2
        n = matcher.SearchByProjection(F2, F1, 30, true)
        L.mps("C1c", n, F2.mvpMapPoints)
        F2.mvpMapPoints = empty2
        n = matcher.SearchByProjection(F2, F1, 15, true)
        L.mps("C1", n, F2.mvpMapPoints)
    }
    F2.SetPose(scene.pose("POSE2"))
    for s in scene.one("OUT2") { F2.mvpMapPoints[Int(s)!] = nil }
    let F2base = F2.mvpMapPoints
    var vBoW: [MapPoint?] = []
    do {
        let matcher = ORBmatcher(0.7, true)
        var n = matcher.SearchByBoW(KF1, F2, &vBoW)
        L.mps("C2", n, vBoW)
        var v2: [MapPoint?] = []
        let m2 = ORBmatcher(0.75, false)
        n = m2.SearchByBoW(KF0, F2, &v2)
        L.mps("C2b", n, v2)
    }
    markLocal(F2, allMPs, scene.all("TRK2"), "TRK2")
    do {
        let farTh = fh(scene.one("FARTH")[0])
        let matcher = ORBmatcher(0.8, true)
        for th in [1, 3, 10] {
            F2.mvpMapPoints = F2base
            let n = matcher.SearchByProjection(F2, allMPs, Float(th), false, 50.0)
            L.mps("C3th\(th)", n, F2.mvpMapPoints)
        }
        F2.mvpMapPoints = F2base
        var n = matcher.SearchByProjection(F2, allMPs, 5.0, true, farTh)
        L.mps("C3far", n, F2.mvpMapPoints)
        F2.mvpMapPoints = F2base
        n = matcher.SearchByProjection(F2, allMPs, 1.0, false, 50.0)
        L.mps("C3", n, F2.mvpMapPoints)
    }
    let F2local = F2.mvpMapPoints
    do {
        F2.mvpMapPoints = vBoW
        var sFound = RefSet<MapPoint>()
        for p in vBoW { if let p = p { sFound.insert(p) } }
        let matcher = ORBmatcher(0.9, true)
        var n = matcher.SearchByProjection(F2, KF0, sFound, 10, 100)
        L.mps("C4a", n, F2.mvpMapPoints)
        sFound = RefSet<MapPoint>()
        for p in F2.mvpMapPoints { if let p = p { sFound.insert(p) } }
        n = matcher.SearchByProjection(F2, KF1, sFound, 3, 64)
        L.mps("C4b", n, F2.mvpMapPoints)
        let m2 = ORBmatcher(0.9, false)
        F2.mvpMapPoints = empty2
        sFound = RefSet<MapPoint>()
        n = m2.SearchByProjection(F2, KF1, sFound, 10, 50)
        L.mps("C4c", n, F2.mvpMapPoints)
    }
    F2.mvpMapPoints = F2local

    // ---- D ----
    let KF2 = KeyFrame(F2, pMap, nil)
    KF2.ComputeBoW()
    pMap.AddKeyFrame(KF2); allKFs.append(KF2)
    processNewKF(KF2)
    L.state("D0", allKFs, allMPs)
    var pA: [(Int, Int)] = [], pB: [(Int, Int)] = []
    do {
        let matcher = ORBmatcher(0.6, false)
        var n = matcher.SearchForTriangulation(KF2, KF1, &pA, false, false); L.pairs("D1a", n, pA)
        n = matcher.SearchForTriangulation(KF2, KF0, &pB, false, false); L.pairs("D1b", n, pB)
        var p: [(Int, Int)] = []
        n = matcher.SearchForTriangulation(KF2, KF1, &p, false, true); L.pairs("D1c", n, p)
        let m2 = ORBmatcher(0.9, true)
        n = m2.SearchForTriangulation(KF1, KF2, &p, false, false); L.pairs("D1d", n, p)
        n = m2.SearchForTriangulation(KF0, KF2, &p, true, false); L.pairs("D1e", n, p)
    }
    for l in scene.all("NMP") {
        let i2 = Int(l[0])!, kfo = Int(l[1])!, io = Int(l[2])!
        let w = Vector3f(fh(l[3]), fh(l[4]), fh(l[5]))
        let pKFo = allKFs.first { $0.mnId == kfo }!
        let pMP = MapPoint(w, KF2, pMap)
        pMP.AddObservation(KF2, i2); pMP.AddObservation(pKFo, io)
        KF2.AddMapPoint(pMP, i2); pKFo.AddMapPoint(pMP, io)
        pMP.ComputeDistinctiveDescriptors(); pMP.UpdateNormalAndDepth()
        pMap.AddMapPoint(pMP); allMPs.append(pMP)
    }
    L.state("D2", allKFs, allMPs)
    do {
        let matcher = ORBmatcher()
        var v2 = KF2.GetMapPointMatches()
        var n = matcher.Fuse(KF0, v2)
        L.line("D3a n=\(n)"); L.state("D3a", allKFs, allMPs)
        v2 = KF2.GetMapPointMatches()
        n = matcher.Fuse(KF1, v2, 3.0)
        L.line("D3b n=\(n)"); L.state("D3b", allKFs, allMPs)
        var cand: [MapPoint?] = []
        for pKFi in [KF0, KF1] {
            for pMP in pKFi.GetMapPointMatches() {
                guard let pMP = pMP, !pMP.isBad(), pMP.mnFuseCandidateForKF != KF2.mnId else { continue }
                pMP.mnFuseCandidateForKF = KF2.mnId
                cand.append(pMP)
            }
        }
        L.mps("D3cand", cand.count, cand)
        n = matcher.Fuse(KF2, cand)
        L.line("D3c n=\(n)"); L.state("D3c", allKFs, allMPs)
    }

    // ---- E ----
    let F3 = Frame(images[3], 0.3, ext, voc, pCam, dist, 0, 0, F2, calib)
    F3.ComputeBoW()
    L.line("FRAME3 N=\(F3.N)")
    F3.SetPose(scene.pose("POSE3P"))
    do {
        for i in 0..<F2.N {
            if let p = F2.mvpMapPoints[i], let r = p.GetReplaced() { F2.mvpMapPoints[i] = r }
        }
        let matcher = ORBmatcher(0.9, true)
        let n = matcher.SearchByProjection(F3, F2, 15, true)
        L.mps("E0", n, F3.mvpMapPoints)
    }
    F3.SetPose(scene.pose("POSE3"))
    for s in scene.one("OUT3") { F3.mvpMapPoints[Int(s)!] = nil }
    let KF3 = KeyFrame(F3, pMap, nil)
    KF3.ComputeBoW()
    pMap.AddKeyFrame(KF3); allKFs.append(KF3)
    processNewKF(KF3)
    L.state("E0", allKFs, allMPs)
    var vE1a: [MapPoint?] = []
    do {
        let matcher = ORBmatcher(0.75, true)
        var n = matcher.SearchByBoW(KF3, KF0, &vE1a); L.mps("E1a", n, vE1a)
        var v: [MapPoint?] = []
        n = matcher.SearchByBoW(KF3, KF1, &v); L.mps("E1b", n, v)
        let m2 = ORBmatcher(0.9, false)
        n = m2.SearchByBoW(KF0, KF3, &v); L.mps("E1c", n, v)
    }
    do {
        let S30 = scene.sim3("S30"), S30s = scene.sim3("S30s")
        let matcher = ORBmatcher(0.75, true)
        var v = vE1a
        var n = matcher.SearchBySim3(KF3, KF0, &v, S30, 7.5); L.mps("E2a", n, v)
        v = vE1a
        n = matcher.SearchBySim3(KF3, KF0, &v, S30s, 7.5); L.mps("E2b", n, v)
        v = [MapPoint?](repeating: nil, count: KF3.GetMapPointMatches().count)
        n = matcher.SearchBySim3(KF3, KF0, &v, S30, 15.0); L.mps("E2c", n, v)
    }
    let pts: [MapPoint?] = allMPs
    do {
        let Scw3 = scene.sim3("SCW3"), Scw3s = scene.sim3("SCW3s")
        let matcher = ORBmatcher(0.75, true)
        let N3 = KF3.GetMapPointMatches().count
        var v = vE1a
        var n = matcher.SearchByProjection(KF3, Scw3, pts, &v, 10, 0.5); L.mps("E3a", n, v)
        v = [MapPoint?](repeating: nil, count: N3)
        n = matcher.SearchByProjection(KF3, Scw3, pts, &v, 5, 1.0); L.mps("E3b", n, v)
        v = [MapPoint?](repeating: nil, count: N3)
        n = matcher.SearchByProjection(KF3, Scw3s, pts, &v, 10, 1.0); L.mps("E3c", n, v)
        let vKFs: [KeyFrame?] = allMPs.map { $0.GetReferenceKeyFrame() }
        v = vE1a
        var vK = [KeyFrame?](repeating: nil, count: N3)
        n = matcher.SearchByProjection(KF3, Scw3, pts, vKFs, &v, &vK, 8, 0.9)
        L.mps("E4", n, v); L.kfs("E4kf", vK)
    }
    do {
        let matcher = ORBmatcher(0.75, true)
        let Scw1 = scene.sim3("SCW1")
        var vRep = [MapPoint?](repeating: nil, count: allMPs.count)
        var n = matcher.Fuse(KF1, Scw1, pts, 4, &vRep)
        L.mps("E5a", n, vRep); L.state("E5a", allKFs, allMPs)
        let Scw3 = scene.sim3("SCW3f")
        vRep = [MapPoint?](repeating: nil, count: allMPs.count)
        n = matcher.Fuse(KF3, Scw3, pts, 4, &vRep)
        L.mps("E5b", n, vRep); L.state("E5b", allKFs, allMPs)
    }
    L.line("END")
    for kf in allKFs { kf.releaseReferences() }
    for mp in allMPs { mp.releaseReferences() }
    return L.s
}

/// LocalMapping::ProcessNewKeyFrame (map point part), as oracle.cpp.
func processNewKF(_ pKF: KeyFrame) {
    let v = pKF.GetMapPointMatches()
    for i in 0..<v.count {
        if let pMP = v[i], !pMP.isBad(), !pMP.IsInKeyFrame(pKF) {
            pMP.AddObservation(pKF, i)
            pMP.UpdateNormalAndDepth()
            pMP.ComputeDistinctiveDescriptors()
        }
    }
}

var trackDiffs = 0
/// Tracking::SearchLocalPoints (visibility part) with the Swift Frame.isInFrustum; the result is compared
/// with the C++ track data (frame unit) and then replaced by them, so that the matcher sees the same input.
func markLocal(_ F: Frame, _ allMPs: [MapPoint], _ trk: [[String]], _ tag: String) {
    for p in F.mvpMapPoints {
        if let p = p, !p.isBad() { p.mnLastFrameSeen = F.mnId; p.mbTrackInView = false; p.mbTrackInViewR = false }
    }
    for p in allMPs {
        if p.mnLastFrameSeen == F.mnId { continue }
        if p.isBad() { continue }
        _ = F.isInFrustum(p, 0.5)
    }
    precondition(trk.count == allMPs.count, "scene \(tag): wrong count")
    for (k, l) in trk.enumerated() {
        let p = allMPs[k]
        precondition(Int(l[0])! == p.mnId)
        let inView = l[1] == "1"
        var same = p.mbTrackInView == inView && p.mbTrackInViewR == (l[2] == "1")
        if inView && same {
            same = hf(p.mTrackProjX) == l[3] && hf(p.mTrackProjY) == l[4] && hf(p.mTrackProjXR) == l[5]
                && hf(p.mTrackDepth) == l[6] && p.mnTrackScaleLevel == Int(l[7])! && hf(p.mTrackViewCos) == l[8]
        }
        if !same {
            trackDiffs += 1
            if trackDiffs <= 5 { print("  isInFrustum (frame unit) differs for MP\(p.mnId): C++ \(l), Swift inView=\(p.mbTrackInView) \(hf(p.mTrackProjX)) \(hf(p.mTrackProjY)) \(hf(p.mTrackDepth)) \(p.mnTrackScaleLevel) \(hf(p.mTrackViewCos))") }
        }
        p.mbTrackInView = inView
        p.mbTrackInViewR = l[2] == "1"
        if inView {
            p.mTrackProjX = fh(l[3]); p.mTrackProjY = fh(l[4]); p.mTrackProjXR = fh(l[5])
            p.mTrackDepth = fh(l[6]); p.mnTrackScaleLevel = Int(l[7])!; p.mTrackViewCos = fh(l[8])
        }
    }
}

// MARK: scenarios

struct Scenario { let name: String; let yaml: String; let images: [String]; let mode: String }
var scenarios: [Scenario] = []

let recs: [String] = ["advio-15", "iphone-lego1", "iphone-lego2", "iphone-lego3", "iphone-pots1", "iphone-pots2", "9559250e9a", "76f5cdbb01"]
    .filter { only == nil || $0 == only }

// frames.txt lines that are not absolute are relative to the folder that holds app/ and code/
func framePath(_ p: String) -> String { p.hasPrefix("/") ? p : URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../../..").standardized.path + "/" + p }
// "init": consecutive frames of frames.txt from the same recording
if let f = framesFile, let text = try? String(contentsOfFile: f, encoding: .utf8) {
    let paths = text.split(separator: "\n").map { String($0).trimmingCharacters(in: .whitespaces) }.filter { !$0.isEmpty }.map(framePath)
    func recRoot(_ p: String) -> String? { p.range(of: "/euroc/").map { String(p[..<$0.lowerBound]) } }
    for i in 0..<(paths.count - 1) {
        guard let r0 = recRoot(paths[i]), r0 == recRoot(paths[i + 1]) else { continue }
        let rec = URL(fileURLWithPath: r0).lastPathComponent
        if only != nil && rec != only { continue }
        scenarios.append(Scenario(name: "init \(rec) #\(i)", yaml: r0 + "/orbslam3.yaml", images: [paths[i], paths[i + 1]], mode: "init"))
    }
}
// "full": four frames s, s+g, s+2g, s+3g of every recording
var pngLists: [String: [String]] = [:]
for rec in recs {
    let dir = runsDir + "/\(rec)/euroc/mav0/cam0/data"
    guard let names = try? FileManager.default.contentsOfDirectory(atPath: dir) else { print("  (no recording \(rec))"); continue }
    pngLists[rec] = names.filter { $0.hasSuffix(".png") }.sorted().map { dir + "/" + $0 }
}

var nScen = 0, nFullOK = 0, totalLines = 0
func runScenario(_ sc: Scenario) -> Bool {
    let dir = workDir + "/s\(nScen)"
    nScen += 1
    try? FileManager.default.createDirectory(atPath: dir, withIntermediateDirectories: true)
    let imgs = sc.images.map(grayImage)
    for (k, g) in imgs.enumerated() { writeRaw(g, dir + "/img_\(k).raw") }
    let out = runOracle([vocPath, sc.yaml, dir, sc.mode])
    let sw = replay(dir, sc.mode, imgs)
    try? sw.write(toFile: dir + "/sw_log.txt", atomically: true, encoding: .utf8)
    let r = compareLogs(sc.name, dir + "/cpp_log.txt", sw)
    totalLines += r.lines
    let bOK = sw.contains("\nB ok\n")
    let o = out.split(separator: "\n").filter { $0.contains("full done") }.map { String($0) }.joined()
    print("  \(sc.name): \(r.lines) lines, matcher diffs \(r.matcherDiff), prerequisite diffs \(r.prereqDiff)\(sc.mode == "full" ? (bOK ? " [map built]" : " [B failed]") : "") \(o)")
    if r.matcherDiff > 0 { failures += 1 }
    if r.prereqDiff > 0 { crossUnit.append("\(sc.name): \(r.prereqDiff) prerequisite lines differ") }
    return bOK
}

print("== init scenarios (frames.txt pairs): \(scenarios.count)")
for sc in scenarios { _ = runScenario(sc) }

print("== initialisation sequences (\(seqLen) frames, one per recording)")
for rec in recs {
    guard let pngs = pngLists[rec], pngs.count > 40 else { continue }
    let s = pngs.count / 5
    _ = runScenario(Scenario(name: "seq \(rec) s=\(s)", yaml: runsDir + "/\(rec)/orbslam3.yaml", images: Array(pngs[s..<(s + seqLen)]), mode: "seq"))
}

print("== full scenarios (\(perRec) per recording; gap g = the first of \(gaps) for which TwoViewReconstruction succeeds)")
for rec in recs {
    guard let pngs = pngLists[rec], pngs.count > 40 else { continue }
    let yaml = runsDir + "/\(rec)/orbslam3.yaml"
    for k in 0..<perRec {
        let s = (2 * k + 1) * pngs.count / (2 * perRec) - 10
        var built = false
        for g in gaps where !built {
            guard s >= 0, s + 3 * g < pngs.count else { continue }
            let sc = Scenario(name: "full \(rec) s=\(s) g=\(g)", yaml: yaml, images: [pngs[s], pngs[s + g], pngs[s + 2 * g], pngs[s + 3 * g]], mode: "full")
            built = runScenario(sc)
        }
        if built { nFullOK += 1 } else { print("  (no map for \(rec) s=\(s))") }
    }
}

print("== isInFrustum (frame unit, input of the local-map search) differences: \(trackDiffs)")
for c in crossUnit { print("   cross-unit: \(c)") }
print("== \(nScen) scenarios, \(nFullOK) full scenarios with a map, \(totalLines) log lines compared")
if failures == 0 && crossUnit.isEmpty && trackDiffs == 0 {
    print("ORBMATCHER CHECK: ALL IDENTICAL")
    exit(0)
}
print(failures == 0 ? "ORBMATCHER CHECK: matcher identical, but prerequisites differ (see above)" : "ORBMATCHER CHECK FAILED: \(failures) scenarios with matcher differences")
exit(1)
