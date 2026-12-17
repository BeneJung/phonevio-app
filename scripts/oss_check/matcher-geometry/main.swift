//
//  main.swift  (scripts/oss_check/matcher-geometry)
//  phonevio: verification of OrbSlamSwift unit "matcher-geometry" (ORBmatcher.swift, MLPnPsolver.swift,
//  Sim3Solver.swift) on the sensor modes of the extensions (OrbSlamSwift/README.md E1-E5: stereo pinhole,
//  RGB-D, two fisheye cameras) against the ORIGINAL C++ of the C++ ORB-SLAM3 build, through the
//  oracle program oracle.cpp of this folder (run once per scenario).
//
//  How: the oracle loads the dataset images, prepares them as the C++ System / Tracking does
//  (EuRoC: remap with Settings' rectification maps; TUM-VI: CLAHE; TUM RGB-D: grey conversion and the
//  depth convertTo), writes them raw, plays the scenario of oracle.cpp's header with the original
//  classes and writes cpp_log.txt (every result of the unit under test) and scene.txt (Settings values
//  and the results of C++ code of OTHER units: PoseOptimization poses and outliers, stereo / fisheye 3D
//  points, triangulated points, isInFrustum track data). This program replays the scenario with the
//  port's real objects (Frame stereo / RGB-D / two-camera constructors, KeyFrame, MapPoint, Map,
//  Pinhole, KannalaBrandt8, ORBExtractor, ORBVocabulary) and the unit under test, taking the scene
//  values as given, and compares its log with the C++ one line by line, exactly:
//   - ORBmatcher: counts and match vectors (map point ids, keyframe ids, index pairs) of
//     SearchByBoW (keyframe-frame with the left / right best of two cameras; keyframe-keyframe with the
//     right-index skips), SearchByProjection (last frame with bForward / bBackward and the right camera;
//     local map with the mvuRight test and the right camera; relocalisation; Sim3 with and without
//     keyframes), SearchForTriangulation (bOnlyStereo, bCoarse, the four left / right pairings of two
//     cameras), SearchBySim3, Fuse (with bRight) and Fuse(Sim3), and after every Fuse the full map state
//     (each keyframe's match vector; each map point's bad flag, observations with left and right index,
//     replacement, descriptor, normal, min / max distance, position as float bits);
//   - MLPnPsolver: construction (kept indices, bearing vectors as double bits, max errors), every
//     iterate(5) call until found / no more (flags, counts, inliers, Tout bits, iteration counters),
//     after DUtils::Random::SeedRand on both sides;
//   - Sim3Solver: construction (indices, image projections, max errors), every iterate call (flags,
//     inliers, returned and best transformation bits), the final R, t, s, and find().
//  Lines of map states built before a matcher call ("B", "D0", "D2", "E0") and the FRAME lines depend
//  on other units (frame, keyframe-mappoint, map); they are reported separately as prerequisites.
//  The isInFrustum track data of the Swift frame are compared with the C++ ones (frame unit) and then
//  overwritten with them, so that the local-map search tests the matcher alone.
//
//  Fuse with bRight: ORBmatcher.cc reads pKF->mvuRight[idx] with the right image's index, past the end
//  of the vector (Nleft entries) when idx >= Nleft. The oracle pins that read to -1 (no stereo
//  measurement) by extending the vector's storage; that is what ORBmatcher.swift implements. The log
//  line "OVERREAD" gives the number of right indices that can reach it. Likewise the relocalisation
//  SearchByProjection(F, pKF, ...) reads pKF->mvKeysUn[i].angle for right-image indices i >= NLeft; the
//  oracle places mvKeysRight behind mvKeysUn in the vector's storage, ORBmatcher.swift reads
//  mvKeysRight[i - NLeft] ("KEYSUN" line). Sim3Solver's uninitialised values (mBest* before the first
//  iteration, the bConverge iterate's bestSim3 when no iteration of the call improves) are logged "undef".
//  The random generator reseeds itself with 1 at its first draw; both programs draw once at their start.
//
//  Pass = every matcher line identical, no prerequisite difference, no isInFrustum difference.
//  Last line "MATCHER-GEOMETRY CHECK PASSED", exit code 0.
//
//  Build:  scripts/oss_check/matcher-geometry/build.sh <OrbSlamSwift folder> <outdir> [run [options]]
//  Run:    <outdir>/mg_check [--only stereo|rgbd|fisheye] [--voc ORBvoc.bin] [--work dir] [--oracle path] [--tumvi yaml]
//
//  This program uses a translation of ORB-SLAM3 and is therefore under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of
//  Zaragoza. DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez.
//
import Foundation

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
var oraclePath = URL(fileURLWithPath: CommandLine.arguments[0]).deletingLastPathComponent().appendingPathComponent("mg_oracle").path
var vocPath = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../vocabulary/ORBvoc.bin").standardized.path
var tumviYaml = checkDir.appendingPathComponent("../reference/settings/Stereo_TUM-VI.yaml").standardized.path
var only: String? = nil
var workDir = NSTemporaryDirectory() + "mg_check_\(getpid())"
var keepWork = false
do {
    var a = Array(CommandLine.arguments.dropFirst())
    func next() -> String { if a.isEmpty { print("missing value"); exit(2) }; return a.removeFirst() }
    while !a.isEmpty {
        let o = a.removeFirst()
        switch o {
        case "--only": only = next()
        case "--voc": vocPath = next()
        case "--work": workDir = next()
        case "--oracle": oraclePath = next()
        case "--tumvi": tumviYaml = next()
        case "--keep": keepWork = true
        default:
            print("usage: mg_check [--only stereo|rgbd|fisheye] [--voc v] [--work dir] [--oracle p] [--tumvi yaml] [--keep]")
            exit(o == "--help" ? 0 : 2)
        }
    }
}
try? FileManager.default.createDirectory(atPath: workDir, withIntermediateDirectories: true)

var failures = 0
var crossUnit: [String] = []

// MARK: helpers

func runOracle(_ args: [String]) -> (String, Int32) {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: oraclePath)
    p.arguments = args
    let pipe = Pipe()
    p.standardOutput = pipe
    p.standardError = FileHandle.nullDevice
    do { try p.run() } catch { print("cannot run oracle \(oraclePath): \(error)"); exit(3) }
    let out = pipe.fileHandleForReading.readDataToEndOfFile()
    p.waitUntilExit()
    return (String(decoding: out, as: UTF8.self), p.terminationStatus)
}

func readRaw(_ path: String) -> (Int, Int, Data) {
    guard let d = FileManager.default.contents(atPath: path) else { print("missing \(path)"); exit(3) }
    let w = Int(d.withUnsafeBytes { $0.load(fromByteOffset: 0, as: Int32.self) })
    let h = Int(d.withUnsafeBytes { $0.load(fromByteOffset: 4, as: Int32.self) })
    return (w, h, d.subdata(in: 8..<d.count))
}
func grayRaw(_ path: String) -> OrbGrayImage {
    let (w, h, d) = readRaw(path)
    return OrbGrayImage(width: w, height: h, pixels: [UInt8](d))
}
func floatRaw(_ path: String) -> FloatImage {
    let (w, h, d) = readRaw(path)
    var a = [Float](repeating: 0, count: w * h)
    a.withUnsafeMutableBytes { $0.copyBytes(from: d) }
    return FloatImage(width: w, height: h, pixels: a)
}

func hf(_ f: Float) -> String { String(format: "%08x", f.bitPattern) }
func hd(_ d: Double) -> String { String(format: "%016llx", d.bitPattern) }
func fh(_ s: String) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }
func m4hex(_ T: Matrix4f) -> String {
    var s: [String] = []
    for r in 0..<4 { for c in 0..<4 { s.append(hf(T[r: r, c: c])) } }
    return s.joined(separator: ",")
}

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
    let trace = ProcessInfo.processInfo.environment["MG_TRACE"] != nil   // debugging aid: tags on stderr
    func line(_ l: String) {
        s += l; s += "\n"
        if trace { FileHandle.standardError.write((String(l.prefix(40)) + "\n").data(using: .utf8)!) }
    }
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
    func pairs(_ tag: String, _ n: Int, _ v: [(Int, Int)]) {
        var l = "\(tag) n=\(n)"
        for p in v { l += " \(p.0):\(p.1)" }
        line(l)
    }
    func state(_ tag: String, _ kfs: [KeyFrame], _ mps: [MapPoint]) {
        for kf in kfs { self.mps("\(tag) KF\(kf.mnId)", 0, kf.GetMapPointMatches()) }
        for mp in mps {
            let obs = mp.GetObservations()
            var o: [(Int, Int, Int)] = []
            for (k, v) in zip(obs.keys, obs.values) { o.append((k.mnId, v.0, v.1)) }
            o.sort { ($0.0, $0.1, $0.2) < ($1.0, $1.1, $1.2) }
            var l = "\(tag) MP\(mp.mnId) bad=\(mp.isBad() ? 1 : 0) nobs=\(mp.Observations()) rep=\(mp.GetReplaced()?.mnId ?? -1) obs"
            for e in o { l += " \(e.0):\(e.1)/\(e.2)" }
            let n = mp.GetNormal(), w = mp.GetWorldPos()
            l += " d=" + mp.GetDescriptor().map { String(format: "%02x", $0) }.joined()
            l += " n=\(hf(n.x)),\(hf(n.y)),\(hf(n.z)) min=\(hf(mp.GetMinDistanceInvariance())) max=\(hf(mp.GetMaxDistanceInvariance()))"
            l += " w=\(hf(w.x)),\(hf(w.y)),\(hf(w.z))"
            line(l)
        }
    }
}

/// The tag of a log line ("C2", "D3a KF1", "B MP17", ...): the first token, plus KF/MP for state lines.
func lineKey(_ l: Substring) -> String {
    let t = l.split(separator: " ", maxSplits: 2)
    if t.count >= 2 && (t[1].hasPrefix("KF") || t[1].hasPrefix("MP")) { return "\(t[0]) \(t[1])" }
    return String(t.first ?? "")
}

/// Lines that depend on other units (frame construction, map points / keyframes built before a matcher call).
func isPrerequisite(_ key: String) -> Bool {
    let tag = key.split(separator: " ").first.map(String.init) ?? key
    if tag.hasPrefix("FRAME") { return true }
    return ["B", "D0", "D2"].contains(tag) || (tag == "E0" && key != "E0")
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
            print("  [\(name)] DIFF line \(i + 1) \(key)\(isPrerequisite(key) ? " (prerequisite: other unit)" : ""):")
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

// The generator seeds itself with 1 at its first draw (as glibc's rand()), which would undo a
// SeedRand before it; each oracle process draws once at its start, so this process does too.
_ = DUtils.Random.RandomInt(0, 1)
print("== loading \(vocPath)")
let voc = ORBVocabulary()
if !voc.loadFromBinaryFile(vocPath) { print("cannot load vocabulary"); exit(3) }

// MARK: the Swift replay of the oracle's scenario

func resetStatics() {
    Frame.nNextId = 0
    Frame.mbInitialComputations = true
    KeyFrame.nNextId = 0
    MapPoint.nNextId = 0
    Map.nNextId = 0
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

var trackDiffs = 0, trackLeft = 0, trackRight = 0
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
        let inL = l[1] == "1", inR = l[2] == "1"
        var same = p.mbTrackInView == inL && p.mbTrackInViewR == inR
        if inL && same {
            trackLeft += 1
            same = hf(p.mTrackProjX) == l[3] && hf(p.mTrackProjY) == l[4] && hf(p.mTrackDepth) == l[7]
                && p.mnTrackScaleLevel == Int(l[9])! && hf(p.mTrackViewCos) == l[11]
            if F.Nleft == -1 { same = same && hf(p.mTrackProjXR) == l[5] }
        }
        if inR && same {
            trackRight += 1
            same = hf(p.mTrackProjXR) == l[5] && hf(p.mTrackProjYR) == l[6] && hf(p.mTrackDepthR) == l[8]
                && p.mnTrackScaleLevelR == Int(l[10])! && hf(p.mTrackViewCosR) == l[12]
        }
        if !same {
            trackDiffs += 1
            if trackDiffs <= 5 { print("  isInFrustum (frame unit) differs for MP\(p.mnId): C++ \(l), Swift \(p.mbTrackInView) \(p.mbTrackInViewR) \(hf(p.mTrackProjX)) \(hf(p.mTrackProjY)) \(hf(p.mTrackProjXR)) \(hf(p.mTrackProjYR))") }
        }
        p.mbTrackInView = inL
        p.mbTrackInViewR = inR
        p.mTrackProjX = fh(l[3]); p.mTrackProjY = fh(l[4]); p.mTrackProjXR = fh(l[5]); p.mTrackProjYR = fh(l[6])
        p.mTrackDepth = fh(l[7]); p.mTrackDepthR = fh(l[8]); p.mnTrackScaleLevel = Int(l[9])!; p.mnTrackScaleLevelR = Int(l[10])!
        p.mTrackViewCos = fh(l[11]); p.mTrackViewCosR = fh(l[12])
    }
}

func runMLPnP(_ L: Log, _ tag: String, _ F: Frame, _ matches: [MapPoint?], _ seed: Int, _ prob: Double, _ minInl: Int,
              _ maxIts: Int, _ minSet: Int, _ eps: Float, _ th2: Float) {
    DUtils.Random.SeedRand(seed)
    let s = MLPnPsolver(F, matches)
    s.SetRansacParameters(prob, minInl, maxIts, minSet, eps, th2)
    if let dbgDir = mlpnpDebugDir {
        // step-by-step replay of iterate's loop body (debugging aid), as oracle.cpp
        DUtils.Random.SeedRand(seed)
        let d = MLPnPsolver(F, matches)
        d.SetRansacParameters(prob, minInl, maxIts, minSet, eps, th2)
        var out = ""
        for it in 0..<12 {
            var av = d.mvAllIndices
            var bv = [Vector3d](repeating: Vector3d(repeating: 0), count: d.mRansacMinSet)
            var p3 = bv
            var ind = [Int](repeating: 0, count: d.mRansacMinSet)
            out += "it\(it) sample"
            for i in 0..<d.mRansacMinSet {
                let randi = DUtils.Random.RandomInt(0, av.count - 1)
                let idx = av[randi]
                bv[i] = d.mvBearingVecs[idx]; p3[i] = d.mvP3Dw[idx]; ind[i] = i
                out += " \(idx)"
                av[randi] = av[av.count - 1]; av.removeLast()
            }
            for i in 0..<d.mRansacMinSet { out += " p=\(hd(p3[i].x)),\(hd(p3[i].y)),\(hd(p3[i].z))" }
            var result = Matrix34d()
            d.computePose(bv, p3, [Matrix3d](repeating: Matrix3d(), count: 1), ind, &result)
            for r in 0..<3 { for c in 0..<3 { d.mRi[r][c] = result[r: r, c: c] } }
            for r in 0..<3 { d.mti[r] = result[r: r, c: 3] }
            d.CheckInliers()
            out += " inl=\(d.mnInliersi) res"
            for r in 0..<3 { for c in 0..<4 { out += " \(hd(result[r: r, c: c]))" } }
            out += "\n"
        }
        try? out.write(toFile: dbgDir + "/dbg_\(tag)_sw.txt", atomically: true, encoding: .utf8)
        DUtils.Random.SeedRand(seed)
    }
    var l = "\(tag) ctor N=\(s.N) minInl=\(s.mRansacMinInliers) maxIts=\(s.mRansacMaxIts) eps=\(hf(s.mRansacEpsilon)) idx"
    for k in s.mvKeyPointIndices { l += " \(k)" }
    L.line(l)
    l = "\(tag) bv"
    for b in s.mvBearingVecs { l += " \(hd(b.x)),\(hd(b.y)),\(hd(b.z))" }
    L.line(l)
    l = "\(tag) maxErr"
    for e in s.mvMaxError { l += " \(hf(e))" }
    L.line(l)
    for call in 0..<200 {
        var bNoMore = false, vbInliers: [Bool] = [], nInliers = 0, Tout = Matrix4f.identity
        let r = s.iterate(5, &bNoMore, &vbInliers, &nInliers, &Tout)
        l = "\(tag) it\(call) r=\(r ? 1 : 0) nomore=\(bNoMore ? 1 : 0) n=\(nInliers) its=\(s.mnIterations) best=\(s.mnBestInliers) T=\(m4hex(Tout)) inl"
        for i in 0..<vbInliers.count where vbInliers[i] { l += " \(i)" }
        L.line(l)
        if r || bNoMore { break }
    }
}

func logSim3Ctor(_ L: Log, _ tag: String, _ s: Sim3Solver) {
    var l = "\(tag) ctor N=\(s.N) its=\(s.mRansacMaxIts)"
    for i in 0..<s.N {
        l += " \(s.mvnIndices1[i]):\(hf(s.mvP1im1[i].x)),\(hf(s.mvP1im1[i].y)):\(hf(s.mvP2im2[i].x)),\(hf(s.mvP2im2[i].y)):\(s.mvnMaxError1[i]):\(s.mvnMaxError2[i])"
    }
    L.line(l)
}
/// Values that are uninitialised in the C++ (see oracle.cpp, sim3T): logged as "undef".
func sim3T(_ s: Sim3Solver, _ T: Matrix4f, _ bConverge: Bool) -> String {
    if bConverge || s.N < s.mRansacMinInliers { return m4hex(T) }
    if s.mnIterations > 0 && m4hex(T) == m4hex(s.GetEstimatedTransformation()) { return "B" }
    return "undef"
}
func logSim3Final(_ L: Log, _ tag: String, _ s: Sim3Solver) {
    if s.mnIterations == 0 { L.line("\(tag) final undef"); return }
    let R = s.GetEstimatedRotation(), t = s.GetEstimatedTranslation()
    var r: [String] = []
    for i in 0..<3 { for j in 0..<3 { r.append(hf(R[r: i, c: j])) } }
    L.line("\(tag) final R=\(r.joined(separator: ",")) t=\(hf(t.x)),\(hf(t.y)),\(hf(t.z)) s=\(hf(s.GetEstimatedScale()))")
}
func runSim3(_ L: Log, _ tag: String, _ pKF1: KeyFrame, _ pKF2: KeyFrame, _ matches: [MapPoint?], _ bFixScale: Bool,
             _ vKFs: [KeyFrame?], _ seed: Int, _ minInliers: Int, _ nIt: Int) {
    DUtils.Random.SeedRand(seed)
    let s = Sim3Solver(pKF1, pKF2, matches, bFixScale, vKFs)
    s.SetRansacParameters(0.99, minInliers, 300)
    logSim3Ctor(L, tag, s)
    var bNoMore = false, bConverge = false
    var call = 0
    while call < 200 && !bConverge && !bNoMore {
        var vbInliers: [Bool] = [], nInliers = 0
        let T = s.iterate(nIt, &bNoMore, &vbInliers, &nInliers, &bConverge)
        var l = "\(tag) it\(call) nomore=\(bNoMore ? 1 : 0) conv=\(bConverge ? 1 : 0) n=\(nInliers) its=\(s.mnIterations) best=\(s.mnBestInliers) T=\(sim3T(s, T, bConverge)) B=\(s.mnIterations > 0 ? m4hex(s.GetEstimatedTransformation()) : "undef") inl"
        for i in 0..<vbInliers.count where vbInliers[i] { l += " \(i)" }
        L.line(l)
        call += 1
    }
    logSim3Final(L, tag, s)
}

var overReadTotal = 0
var keysUnTotal = 0
var mlpnpDebugDir: String? = nil
/// Plays the scenario of oracle.cpp with the Swift port. Returns the log text.
func replay(_ dir: String) -> String {
    resetStatics()
    let L = Log()
    let scene = Scene(dir + "/scene.txt")
    let P = scene.one("PARAMS")
    let kind = P[0]
    let nFeatures = Int(P[1])!, scaleFactor = fh(P[2]), nLevels = Int(P[3])!, iniTh = Int(P[4])!, minTh = Int(P[5])!
    let bf = fh(P[6]), thDepth = fh(P[7])
    let Kv = scene.one("K").map(fh)
    var K = Matrix3f.identity
    K[r: 0, c: 0] = Kv[0]; K[r: 1, c: 1] = Kv[1]; K[r: 0, c: 2] = Kv[2]; K[r: 1, c: 2] = Kv[3]
    let D = scene.one("DIST").map(fh)
    let two = kind == "fisheye"
    let cam1: GeometricCamera, cam2: GeometricCamera?
    var Tlr = Sophus.SE3f()
    if two {
        let lap = scene.one("LAP").map { Int($0)! }
        let k1 = KannalaBrandt8(scene.one("CAM1").map(fh)); k1.mvLappingArea = [lap[0], lap[1]]
        let k2 = KannalaBrandt8(scene.one("CAM2").map(fh)); k2.mvLappingArea = [lap[2], lap[3]]
        cam1 = k1; cam2 = k2
        Tlr = scene.pose("TLR")
    } else {
        cam1 = Pinhole(scene.one("CAM1").map(fh)); cam2 = nil
    }
    let eL = ORBExtractor(nFeatures: nFeatures, scaleFactor: scaleFactor, nLevels: nLevels, iniThFAST: iniTh, minThFAST: minTh)
    let eR = ORBExtractor(nFeatures: nFeatures, scaleFactor: scaleFactor, nLevels: nLevels, iniThFAST: iniTh, minThFAST: minTh)
    let calib = IMU.Calib()

    func makeFrame(_ k: Int, _ t: Double, _ prev: Frame?) -> Frame {
        let imL = grayRaw(dir + "/img_\(k)_L.raw")
        let F: Frame
        switch kind {
        case "stereo":
            F = Frame(imL, grayRaw(dir + "/img_\(k)_R.raw"), t, eL, eR, voc, K, D, bf, thDepth, cam1, prev, calib)
        case "fisheye":
            F = Frame(imL, grayRaw(dir + "/img_\(k)_R.raw"), t, eL, eR, voc, K, D, bf, thDepth, cam1, cam2!, Tlr, prev, calib)
        default:
            F = Frame(imL, floatRaw(dir + "/depth_\(k).raw"), t, eL, voc, K, D, bf, thDepth, cam1, prev, calib)
        }
        let nDepth = F.mvDepth.filter { $0 > 0 }.count
        let nStereo = F.mvLeftToRightMatch.filter { $0 >= 0 }.count
        L.line("FRAME\(k) N=\(F.N) Nleft=\(F.Nleft) Nright=\(F.Nright) depth=\(nDepth) stereo=\(nStereo) mb=\(hf(F.mb))")
        return F
    }
    func dropOutliers(_ F: Frame, _ tag: String) {
        for s in scene.one(tag) { F.mvpMapPoints[Int(s)!] = nil }
        for i in 0..<F.N { F.mvbOutlier[i] = false }
    }

    // ---- B ----
    let F0 = makeFrame(0, 0.0, nil)
    F0.ComputeBoW()
    let Tc0w = scene.pose("POSE0")
    F0.SetPose(Tc0w)
    let pMap = Map()
    let KF0 = KeyFrame(F0, pMap, nil)
    KF0.ComputeBoW()
    pMap.AddKeyFrame(KF0)
    var allKFs: [KeyFrame] = [KF0]
    var allMPs: [MapPoint] = []
    for l in scene.all("MP0") {
        let i = Int(l[0])!, r = Int(l[1])!
        let x3D = Vector3f(fh(l[2]), fh(l[3]), fh(l[4]))
        let pMP = MapPoint(x3D, KF0, pMap)
        pMP.AddObservation(KF0, i)
        if r >= 0 { pMP.AddObservation(KF0, r + F0.Nleft) }
        KF0.AddMapPoint(pMP, i)
        if r >= 0 { KF0.AddMapPoint(pMP, r + F0.Nleft) }
        pMP.ComputeDistinctiveDescriptors()
        pMP.UpdateNormalAndDepth()
        pMap.AddMapPoint(pMP)
        F0.mvpMapPoints[i] = pMP
        if r >= 0 { F0.mvpMapPoints[r + F0.Nleft] = pMP }
        allMPs.append(pMP)
    }
    L.state("B", allKFs, allMPs)

    // ---- C ----
    let F1 = makeFrame(1, 0.05, F0)
    F1.ComputeBoW()
    let empty1 = [MapPoint?](repeating: nil, count: F1.N)
    var vBoW: [MapPoint?] = []
    do {
        let matcher = ORBmatcher(0.7, true)
        var n = matcher.SearchByBoW(KF0, F1, &vBoW)
        L.mps("C2", n, vBoW)
        var v2: [MapPoint?] = []
        let m2 = ORBmatcher(0.75, false)
        n = m2.SearchByBoW(KF0, F1, &v2)
        L.mps("C2b", n, v2)
    }
    F1.mvpMapPoints = vBoW
    let Tc1w = scene.pose("POSE1")
    F1.SetPose(Tc1w)
    dropOutliers(F1, "OUT1")
    let F1bow = F1.mvpMapPoints
    do {
        let Tf = scene.pose("POSE1F"), Tb = scene.pose("POSE1B")
        let matcher = ORBmatcher(0.9, true)
        let m2 = ORBmatcher(0.9, false)
        let runs: [(String, Sophus.SE3f, Float, Bool, ORBmatcher)] = [
            ("C1id", Tc0w, 7, false, matcher), ("C1a", Tc1w, 7, false, matcher), ("C1b", Tc1w, 15, false, matcher),
            ("C1m", Tc1w, 15, true, matcher), ("C1f", Tf, 7, false, matcher), ("C1g", Tb, 7, false, matcher),
            ("C1n", Tc1w, 15, false, m2)]
        for r in runs {
            F1.SetPose(r.1)
            F1.mvpMapPoints = empty1
            let n = r.4.SearchByProjection(F1, F0, r.2, r.3)
            let twc = r.1.inverse().translation()
            let tlc = F0.GetPose() * twc
            L.line("\(r.0) fwd=\(tlc.z > F1.mb && !r.3 ? 1 : 0) bwd=\(-tlc.z > F1.mb && !r.3 ? 1 : 0)")
            L.mps(r.0, n, F1.mvpMapPoints)
        }
        F1.SetPose(Tc1w)
    }
    F1.mvpMapPoints = F1bow
    markLocal(F1, allMPs, scene.all("TRK1"), "TRK1")
    do {
        let farTh = fh(scene.one("FARTH")[0])
        let matcher = ORBmatcher(0.8, true)
        for th in [1, 3, 10] {
            F1.mvpMapPoints = F1bow
            let n = matcher.SearchByProjection(F1, allMPs, Float(th), false, 50.0)
            L.mps("C3th\(th)", n, F1.mvpMapPoints)
        }
        F1.mvpMapPoints = F1bow
        var n = matcher.SearchByProjection(F1, allMPs, 5.0, true, farTh)
        L.mps("C3far", n, F1.mvpMapPoints)
        let m6 = ORBmatcher(0.6, true)
        F1.mvpMapPoints = F1bow
        n = m6.SearchByProjection(F1, allMPs, 3.0, false, 50.0)
        L.mps("C3r6", n, F1.mvpMapPoints)
        F1.mvpMapPoints = F1bow
        n = matcher.SearchByProjection(F1, allMPs, 3.0, false, 50.0)
        L.mps("C3", n, F1.mvpMapPoints)
    }
    let F1local = F1.mvpMapPoints
    // right-image map point indices of KF0, whose mvKeysUn angle the C++ relocalisation search reads past the end
    let keysUnReads = KF0.NLeft == -1 ? 0 : KF0.GetMapPointMatches().enumerated().filter { $0.offset >= KF0.mvKeysUn.count && $0.element != nil }.count
    L.line("KEYSUN KF0=\(keysUnReads)")
    keysUnTotal += keysUnReads
    do {
        F1.mvpMapPoints = vBoW
        var sFound = RefSet<MapPoint>()
        for p in vBoW { if let p = p { sFound.insert(p) } }
        let matcher = ORBmatcher(0.9, true)
        var n = matcher.SearchByProjection(F1, KF0, sFound, 10, 100)
        L.mps("C4a", n, F1.mvpMapPoints)
        sFound = RefSet<MapPoint>()
        for p in F1.mvpMapPoints { if let p = p { sFound.insert(p) } }
        n = matcher.SearchByProjection(F1, KF0, sFound, 3, 64)
        L.mps("C4b", n, F1.mvpMapPoints)
        let m2 = ORBmatcher(0.9, false)
        F1.mvpMapPoints = empty1
        sFound = RefSet<MapPoint>()
        n = m2.SearchByProjection(F1, KF0, sFound, 10, 50)
        L.mps("C4c", n, F1.mvpMapPoints)
    }
    runMLPnP(L, "M1", F1, vBoW, 11, 0.9, 10, 300, 6, 0.5, 5.991)
    runMLPnP(L, "M2", F1, F1local, 12, 0.99, 10, 300, 6, 0.5, 5.991)
    runMLPnP(L, "M3", F1, F1local, 13, 0.9, 50, 300, 6, 0.5, 5.991)
    F1.mvpMapPoints = F1local

    // ---- D ----
    let KF1 = KeyFrame(F1, pMap, nil)
    KF1.ComputeBoW()
    pMap.AddKeyFrame(KF1); allKFs.append(KF1)
    processNewKF(KF1)
    L.state("D0", allKFs, allMPs)
    do {
        let matcher = ORBmatcher(0.6, false)
        var pA: [(Int, Int)] = []
        var n = matcher.SearchForTriangulation(KF1, KF0, &pA, false, false); L.pairs("D1a", n, pA)
        var p: [(Int, Int)] = []
        n = matcher.SearchForTriangulation(KF1, KF0, &p, true, false); L.pairs("D1b", n, p)
        n = matcher.SearchForTriangulation(KF1, KF0, &p, false, true); L.pairs("D1c", n, p)
        let m2 = ORBmatcher(0.9, true)
        n = m2.SearchForTriangulation(KF0, KF1, &p, false, false); L.pairs("D1d", n, p)
        n = m2.SearchForTriangulation(KF0, KF1, &p, true, true); L.pairs("D1e", n, p)
    }
    for l in scene.all("NMP") {
        let i1 = Int(l[0])!, kfo = Int(l[1])!, io = Int(l[2])!
        let w = Vector3f(fh(l[3]), fh(l[4]), fh(l[5]))
        let pKFo = allKFs.first { $0.mnId == kfo }!
        let pMP = MapPoint(w, KF1, pMap)
        pMP.AddObservation(KF1, i1); pMP.AddObservation(pKFo, io)
        KF1.AddMapPoint(pMP, i1); pKFo.AddMapPoint(pMP, io)
        pMP.ComputeDistinctiveDescriptors(); pMP.UpdateNormalAndDepth()
        pMap.AddMapPoint(pMP); allMPs.append(pMP)
    }
    L.state("D2", allKFs, allMPs)
    func overReads(_ k: KeyFrame) -> Int { k.NLeft == -1 ? 0 : max(0, k.NRight - k.mvuRight.count) }
    L.line("OVERREAD KF0=\(overReads(KF0)) KF1=\(overReads(KF1))")
    overReadTotal += overReads(KF0) + overReads(KF1)
    do {
        let matcher = ORBmatcher()
        let v1 = KF1.GetMapPointMatches()
        var n = matcher.Fuse(KF0, v1)
        L.line("D3a n=\(n)"); L.state("D3a", allKFs, allMPs)
        if two {
            n = matcher.Fuse(KF0, v1, 3, true)
            L.line("D3aR n=\(n)"); L.state("D3aR", allKFs, allMPs)
        }
        var cand: [MapPoint?] = []
        for pMP in KF0.GetMapPointMatches() {
            guard let pMP = pMP, !pMP.isBad(), pMP.mnFuseCandidateForKF != KF1.mnId else { continue }
            pMP.mnFuseCandidateForKF = KF1.mnId
            cand.append(pMP)
        }
        L.mps("D3cand", cand.count, cand)
        n = matcher.Fuse(KF1, cand, 5.0)
        L.line("D3b n=\(n)"); L.state("D3b", allKFs, allMPs)
        if two {
            n = matcher.Fuse(KF1, cand, 3, true)
            L.line("D3bR n=\(n)"); L.state("D3bR", allKFs, allMPs)
        }
    }

    // ---- E ----
    let F2 = makeFrame(2, 0.1, F1)
    F2.ComputeBoW()
    F2.SetPose(scene.pose("POSE2P"))
    do {
        for i in 0..<F1.N {
            if let p = F1.mvpMapPoints[i], let r = p.GetReplaced() { F1.mvpMapPoints[i] = r }
        }
        let matcher = ORBmatcher(0.9, true)
        let n = matcher.SearchByProjection(F2, F1, two ? 15 : 7, false)
        L.mps("E0", n, F2.mvpMapPoints)
    }
    F2.SetPose(scene.pose("POSE2"))
    dropOutliers(F2, "OUT2")
    let KF2 = KeyFrame(F2, pMap, nil)
    KF2.ComputeBoW()
    pMap.AddKeyFrame(KF2); allKFs.append(KF2)
    processNewKF(KF2)
    L.state("E0", allKFs, allMPs)
    var vE1a: [MapPoint?] = [], vE1b: [MapPoint?] = []
    do {
        let matcher = ORBmatcher(0.75, true)
        var n = matcher.SearchByBoW(KF2, KF0, &vE1a); L.mps("E1a", n, vE1a)
        n = matcher.SearchByBoW(KF2, KF1, &vE1b); L.mps("E1b", n, vE1b)
        var v: [MapPoint?] = []
        let m2 = ORBmatcher(0.9, false)
        n = m2.SearchByBoW(KF0, KF2, &v); L.mps("E1c", n, v)
    }
    do {
        let S20 = scene.sim3("S20"), S20s = scene.sim3("S20s")
        let matcher = ORBmatcher(0.75, true)
        var v = vE1a
        var n = matcher.SearchBySim3(KF2, KF0, &v, S20, 7.5); L.mps("E2a", n, v)
        v = vE1a
        n = matcher.SearchBySim3(KF2, KF0, &v, S20s, 7.5); L.mps("E2b", n, v)
        v = [MapPoint?](repeating: nil, count: KF2.GetMapPointMatches().count)
        n = matcher.SearchBySim3(KF2, KF0, &v, S20, 15.0); L.mps("E2c", n, v)
    }
    let pts: [MapPoint?] = allMPs
    do {
        let Scw2 = scene.sim3("SCW2"), Scw2s = scene.sim3("SCW2s")
        let matcher = ORBmatcher(0.75, true)
        let N2 = KF2.GetMapPointMatches().count
        var v = vE1a
        var n = matcher.SearchByProjection(KF2, Scw2, pts, &v, 10, 0.5); L.mps("E3a", n, v)
        v = [MapPoint?](repeating: nil, count: N2)
        n = matcher.SearchByProjection(KF2, Scw2, pts, &v, 5, 1.0); L.mps("E3b", n, v)
        v = [MapPoint?](repeating: nil, count: N2)
        n = matcher.SearchByProjection(KF2, Scw2s, pts, &v, 10, 1.0); L.mps("E3c", n, v)
        let vKFs: [KeyFrame?] = allMPs.map { $0.GetReferenceKeyFrame() }
        v = vE1a
        var vK = [KeyFrame?](repeating: nil, count: N2)
        n = matcher.SearchByProjection(KF2, Scw2, pts, vKFs, &v, &vK, 8, 0.9)
        L.mps("E4", n, v); L.kfs("E4kf", vK)
    }
    do {
        runSim3(L, "S1", KF2, KF0, vE1a, true, [], 21, 15, 20)
        runSim3(L, "S2", KF2, KF0, vE1a, false, [], 22, 15, 20)
        runSim3(L, "S3", KF2, KF1, vE1b, true, [], 23, 6, 5)
        runSim3(L, "S4", KF2, KF0, vE1a, false, [KeyFrame?](repeating: KF1, count: vE1a.count), 24, 10, 5)
        var vrev: [MapPoint?] = []
        let m3 = ORBmatcher(0.75, true)
        let n = m3.SearchByBoW(KF0, KF2, &vrev); L.mps("S5bow", n, vrev)
        DUtils.Random.SeedRand(25)
        let s5 = Sim3Solver(KF0, KF2, vrev, false)
        logSim3Ctor(L, "S5", s5)
        var vb: [Bool] = [], nInl = 0
        let T = s5.find(&vb, &nInl)
        var l = "S5 find n=\(nInl) its=\(s5.mnIterations) T=\(m4hex(T)) inl"
        for i in 0..<vb.count where vb[i] { l += " \(i)" }
        L.line(l)
        logSim3Final(L, "S5", s5)
    }
    do {
        let matcher = ORBmatcher(0.75, true)
        let Scw1 = scene.sim3("SCW1")
        var vRep = [MapPoint?](repeating: nil, count: allMPs.count)
        var n = matcher.Fuse(KF1, Scw1, pts, 4, &vRep)
        L.mps("E5a", n, vRep); L.state("E5a", allKFs, allMPs)
        let Scw2 = scene.sim3("SCW2f")
        vRep = [MapPoint?](repeating: nil, count: allMPs.count)
        n = matcher.Fuse(KF2, Scw2, pts, 4, &vRep)
        L.mps("E5b", n, vRep); L.state("E5b", allKFs, allMPs)
    }
    if two {
        L.line("OVERREAD KF2=\(overReads(KF2))")
        overReadTotal += overReads(KF2)
        let matcher = ORBmatcher()
        let v0 = KF0.GetMapPointMatches()
        var n = matcher.Fuse(KF2, v0, 3, true)
        L.line("E6R n=\(n)"); L.state("E6R", allKFs, allMPs)
        n = matcher.Fuse(KF2, v0, 3, false)
        L.line("E6 n=\(n)"); L.state("E6", allKFs, allMPs)
    }
    L.line("END")
    for kf in allKFs { kf.releaseReferences() }
    for mp in allMPs { mp.releaseReferences() }
    return L.s
}

// MARK: scenarios

struct Scenario { let kind: String; let seq: String; let i0: Int; let g: Int }
var scenarios: [Scenario] = []
// EuRoC (20 Hz), TUM-VI (20 Hz), TUM RGB-D (30 Hz): start points spread over each sequence, gaps of a
// few frames (small) to about a third of a second (large: the loop-closing functions see more motion).
for (seq, starts) in [("MH_01_easy", [200, 900, 1700, 2600]), ("V1_01_easy", [100, 700, 1400, 2300])] {
    for (k, s) in starts.enumerated() { scenarios.append(Scenario(kind: "stereo", seq: seq, i0: s, g: [2, 4, 6, 3][k])) }
}
for (k, s) in [150, 600, 1100, 1700, 2300].enumerated() {
    scenarios.append(Scenario(kind: "fisheye", seq: "dataset-room1_512_16", i0: s, g: [2, 4, 6, 3, 5][k]))
}
for (seq, starts) in [("rgbd_dataset_freiburg1_desk", [20, 150, 300, 450]), ("rgbd_dataset_freiburg3_long_office_household", [100, 900, 1800])] {
    for (k, s) in starts.enumerated() { scenarios.append(Scenario(kind: "rgbd", seq: seq, i0: s, g: [2, 4, 6, 3][k])) }
}
if let o = only { scenarios = scenarios.filter { $0.kind == o } }

var nScen = 0, totalLines = 0
var counts: [String: Int] = [:]
for sc in scenarios {
    let name = "\(sc.kind) \(sc.seq) i0=\(sc.i0) g=\(sc.g)"
    let dir = workDir + "/s\(nScen)"
    nScen += 1
    try? FileManager.default.createDirectory(atPath: dir, withIntermediateDirectories: true)
    let (out, st) = runOracle([vocPath, dir, sc.kind, sc.seq, String(sc.i0), String(sc.g), tumviYaml])
    if st != 0 { print("  \(name): oracle failed (\(st))"); failures += 1; continue }
    if ProcessInfo.processInfo.environment["MG_DEBUG_MLPNP"] != nil { mlpnpDebugDir = dir }
    let sw = replay(dir)
    try? sw.write(toFile: dir + "/sw_log.txt", atomically: true, encoding: .utf8)
    let r = compareLogs(name, dir + "/cpp_log.txt", sw)
    totalLines += r.lines
    // coverage: matches per family, from the C++ log
    if let cpp = try? String(contentsOfFile: dir + "/cpp_log.txt", encoding: .utf8) {
        for l in cpp.split(separator: "\n") {
            let t = l.split(separator: " ")
            guard t.count >= 2 else { continue }
            let tag = String(t[0])
            if t[1].hasPrefix("n="), !t[1].contains("KF"), let n = Int(t[1].dropFirst(2)) {
                let fam = String(tag.prefix(2))
                counts["\(sc.kind) \(fam) matches", default: 0] += n
            }
            if tag.hasPrefix("M") && t[1].hasPrefix("it") && l.contains(" r=1 ") { counts["\(sc.kind) MLPnP solved", default: 0] += 1 }
            if tag.hasPrefix("S") && t[1].hasPrefix("it") && l.contains(" conv=1 ") { counts["\(sc.kind) Sim3 converged", default: 0] += 1 }
            if tag.hasPrefix("C1") && t[1] == "fwd=1" { counts["\(sc.kind) last-frame bForward", default: 0] += 1 }
            if tag.hasPrefix("C1") && t.count > 2 && t[2] == "bwd=1" { counts["\(sc.kind) last-frame bBackward", default: 0] += 1 }
        }
    }
    print("  \(name): \(r.lines) lines, matcher diffs \(r.matcherDiff), prerequisite diffs \(r.prereqDiff)  \(out.trimmingCharacters(in: .whitespacesAndNewlines))")
    if r.matcherDiff > 0 { failures += 1 }
    if r.prereqDiff > 0 { crossUnit.append("\(name): \(r.prereqDiff) prerequisite lines differ") }
    if !keepWork { for f in ["img_0_L.raw", "img_0_R.raw", "img_1_L.raw", "img_1_R.raw", "img_2_L.raw", "img_2_R.raw", "depth_0.raw", "depth_1.raw", "depth_2.raw"] { try? FileManager.default.removeItem(atPath: dir + "/" + f) } }
}

print("== coverage (summed over the scenarios, from the C++ log):")
for k in counts.keys.sorted() { print("   \(k): \(counts[k]!)") }
print("== isInFrustum (frame unit, input of the local-map search): \(trackLeft) left / \(trackRight) right in view, \(trackDiffs) differences")
print("== Fuse(bRight) right indices >= Nleft (reads past mvuRight in the C++, pinned to -1): \(overReadTotal)")
print("== relocalisation search, right-image indices of the keyframe (C++ reads mvKeysUn past the end, pinned to mvKeysRight): \(keysUnTotal)")
for c in crossUnit { print("   cross-unit: \(c)") }
print("== \(nScen) scenarios, \(totalLines) log lines compared")
if failures == 0 && crossUnit.isEmpty && trackDiffs == 0 {
    print("MATCHER-GEOMETRY CHECK PASSED")
    exit(0)
}
print(failures == 0 ? "MATCHER-GEOMETRY CHECK: unit identical, but prerequisites differ (see above)" : "MATCHER-GEOMETRY CHECK FAILED: \(failures) scenarios with differences")
exit(1)
