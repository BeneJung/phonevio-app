//
//  main.swift  (scripts/oss_check/optimizer-graph: the "optimizer-graph" unit check of OrbSlamSwift)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), verification
//
//  Compares OrbSlamSwift's OptimizerGraph.swift (Optimizer.OptimizeEssentialGraph for the loop,
//  Optimizer.OptimizeEssentialGraph for the merge, Optimizer.OptimizeEssentialGraph4DoF) with the
//  ORIGINAL ORB-SLAM3 functions (Optimizer.cc of the C++ ORB-SLAM3 build in ~/.orbslam3-upstream, called by the
//  oracle oracle.cpp on real maps of real recordings; see its header for how the cases are made).
//
//  Dump and replay: for every case file <case>.in (complete input state, bit patterns) the check
//  rebuilds the keyframes, map points and the Map in Swift (KeyFrame from a Frame with the dumped N
//  and octaves, then pose, IMU calibration, parent / children / loop edges / prev / next, the
//  covisibility weights and the C++ ordered covisibility list; MapPoint with position, reference
//  keyframe, observations, normal, mfMin/MaxDistance, mnCorrectedByKF / Reference), calls the Swift
//  function and compares:
//   1. ORACLE  <case>.ptr == <case>.lib bit for bit: the oracle's copy of the C++ function
//      (oeg_copy.inc) is faithful to the library.
//   2. INPUT   the derived keyframe values (camera centre, IMU position) of the rebuilt keyframes
//      equal the C++ ones bit for bit.
//   3. GRAPH   after initializeOptimization: every vertex (id, fixed, _fix_scale, initial estimate),
//      the initial chi2 and every active edge (internal id, vertex ids, measurement, information) bit
//      for bit against the C++ copy iterating in mnId order (<case>.id.graph): same operation sequence.
//   4. OPT     the final chi2 and the estimates after optimize(20) against the C++ (<case>.id.est).
//      Before the layer-2 integration not bit-exact (dense / Accelerate LDLT instead of Eigen's
//      SimplicialLDLT, J^T Omega J without Eigen's fused multiply-adds), so each Levenberg step agreed
//      to rounding only, and the numeric Jacobians (delta 1e-9) of the Sim3 / 4DoF edges amplified
//      that; hence the tolerance below. Since the integration (LinearSolverEigen = SimplicialLDLT bit
//      for bit, binary edges assembled in Eigen's order) all 56 default cases are bit-identical. How much the problem itself amplifies rounding is measured on the C++: the same
//      copy run in pointer order and in four other orders (reverse mnId, three seeded shuffles; only
//      the summation order changes) lands this far from the mnId-order run (the "noise").
//      Criterion: estimates differ by at most max(1e-6, 10 x noise) (rotation absolute, translation /
//      scale relative), the final chi2 by at most max(1e-9, 10 x noise) relative to the chi2 decrease.
//   5. RESULT  keyframe poses (and mTcwBefMerge / mTwcBefMerge), map point positions, normals and
//      mfMin/MaxDistance against the mnId-order C++ (<case>.id): at most max(1e-6, 10 x noise) with the
//      noise of the four other-order runs; against the ORIGINAL library call (<case>.lib), whose
//      std::map / std::set iteration follows pointers: at most max(1e-4, 10 x noise). Left out of the
//      library comparison (and listed): the map points whose new reference keyframe after
//      MapPoint::EraseObservation (merge, bad reference keyframe) the library takes as
//      mObservations.begin() (smallest address) where the port takes the smallest mnId (<case>.refdiff;
//      a discrete order choice; those points are compared with the mnId-order C++ like all others).
//   6. INJECT  the same call with the C++ optimised estimates put into the Swift vertices at stage 1
//      (Optimizer.essentialGraphCheckHook): the chi2 at those estimates must equal the C++ final chi2
//      and the pose recovery and the map point correction must give <case>.id, all bit for bit.
//   7. HANG    merge cases: the points with a bad reference keyframe that the oracle left out (all of
//      them in "merge" / "mergesmall"; in "mergehang" those for which the C++ loop
//      `while(pRefKF->isBad()) EraseObservation(pRefKF)` never ends: the bad keyframe does not observe
//      the point, or the point turns bad and its new reference keyframe is bad too) are added; the
//      Swift call must return, the points not observed by their bad reference keyframe must keep their
//      positions, and every keyframe and every other point must equal the run without them. (The
//      points for which the C++ loop ends are passed in "mergehang" and compared like all others.)
//  Relative difference: |a - b| / max(|a|, |b|, scene scale) per vector (Euclidean; scene scale = the
//  median norm of the case's keyframe translations / map point positions / estimate translations),
//  quaternions, rotation matrices and normals absolute. The report gives counts of bit-identical values,
//  the largest differences, the noise next to them and the largest ratio of a Swift difference above
//  1e-6 to the noise.
//
//  Steps 3 GRAPH, 4 OPT and 6 INJECT would need a hook inside the optimizer (the g2o graph during the call),
//  which the port does not have; this check runs steps 1, 2, 5 and 7.
//
//  Build:  scripts/oss_check/optimizer-graph/build.sh <OrbSlamSwift folder> <outdir> [--run]
//  Run:    <outdir>/optimizer_graph_check <outdir>/cases   (cases written by the oracle; build.sh --run
//          does both). Pass: exit 0 and "OPTIMIZER-GRAPH CHECK PASSED".
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Sophus: MIT licence.
//

import Foundation
import simd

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

// MARK: - bit patterns

func hf(_ f: Float) -> String { String(format: "%08x", f.bitPattern) }
func hd(_ d: Double) -> String { String(format: "%016llx", d.bitPattern) }
func pf(_ s: Substring) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }
func pd(_ s: Substring) -> Double { Double(bitPattern: UInt64(s, radix: 16)!) }
func hq(_ q: Quaternionf) -> String { "\(hf(q.x)) \(hf(q.y)) \(hf(q.z)) \(hf(q.w))" }
func hv(_ v: Vector3f) -> String { "\(hf(v.x)) \(hf(v.y)) \(hf(v.z))" }
func hqd(_ q: Quaterniond) -> String { "\(hd(q.x)) \(hd(q.y)) \(hd(q.z)) \(hd(q.w))" }
func hvd(_ v: Vector3d) -> String { "\(hd(v.x)) \(hd(v.y)) \(hd(v.z))" }
func hm3(_ m: Matrix3d) -> String {
    var a: [String] = []
    for r in 0..<3 { for c in 0..<3 { a.append(hd(m[r: r, c: c])) } }
    return a.joined(separator: " ")
}
func hse3(_ T: Sophus.SE3f) -> String { "\(hq(T.unit_quaternion())) \(hv(T.translation()))" }
func hsim3(_ S: g2o.Sim3) -> String { "\(hqd(S.r)) \(hvd(S.t)) \(hd(S.s))" }

// MARK: - case input

struct KFIn {
    var id = 0, inMap = false, bad = false, bImu = false, mbf: Float = 0, imuSet = false
    var Tcw = Sophus.SE3f(), Tcb = Sophus.SE3f(), Tbc = Sophus.SE3f(), bef = Sophus.SE3f(), befInv = Sophus.SE3f()
    var parent = -1, prev = -1, next = -1, N = 0
    var derived = ""   // KFD: IMU position, camera centre
    var children: [Int] = [], loopEdges: [Int] = []
    var weights: [(Int, Int)] = [], ordered: [(Int, Int)] = []
    var octaves: [Int: Int] = [:]
}
struct MPIn {
    var id = 0, bad = false, pos = Vector3f(repeating: 0), ref = -1, corrBy = 0, corrRef = 0
    var normal = Vector3f(repeating: 0), minD: Float = 0, maxD: Float = 0
    var obs: [(Int, Int, Int)] = []
}
struct CaseIn {
    var kind = "", loopKF = -1, curKF = -1, fixScale = false
    var initKFid = 0, maxKFid = 0, imuInit = false
    var scales: [Float] = [], nLevels = 0
    var kfs: [KFIn] = [], mps: [MPIn] = []
    var corr: [(Int, g2o.Sim3)] = [], noncorr: [(Int, g2o.Sim3)] = []
    var lconn: [(Int, [Int])] = []
    var mergeV: [String: [Int]] = [:], mergeMP: [Int] = [], hang: [Int] = [], hangObservedIds: Set<Int> = []
    var order = "", hangObserved = 0
}

func se3(_ t: [Substring], _ i: Int) -> Sophus.SE3f {
    var so3 = Sophus.SO3f()
    so3.q = Quaternionf(w: pf(t[i + 3]), x: pf(t[i]), y: pf(t[i + 1]), z: pf(t[i + 2]))
    return Sophus.SE3f(so3, Vector3f(pf(t[i + 4]), pf(t[i + 5]), pf(t[i + 6])))
}
func sim3(_ t: [Substring], _ i: Int) -> g2o.Sim3 {
    g2o.Sim3(Quaterniond(w: pd(t[i + 3]), x: pd(t[i]), y: pd(t[i + 1]), z: pd(t[i + 2])),
             Vector3d(pd(t[i + 4]), pd(t[i + 5]), pd(t[i + 6])), pd(t[i + 7]))
}

func parseCase(_ path: String) -> CaseIn {
    var c = CaseIn()
    var kfIndex: [Int: Int] = [:]
    let text = try! String(contentsOfFile: path, encoding: .utf8)
    for line in text.split(separator: "\n") {
        let t = line.split(separator: " ")
        switch t[0] {
        case "CASE": c.kind = String(t[1]); c.loopKF = Int(t[2])!; c.curKF = Int(t[3])!; c.fixScale = t[4] == "1"
        case "MAP": c.initKFid = Int(t[1])!; c.maxKFid = Int(t[2])!; c.imuInit = t[3] == "1"
        case "SCALES": c.nLevels = Int(t[1])!; c.scales = t[2...].map { pf($0) }
        case "KF":
            var k = KFIn()
            k.id = Int(t[1])!; k.inMap = t[2] == "1"; k.bad = t[3] == "1"; k.bImu = t[4] == "1"; k.mbf = pf(t[5]); k.imuSet = t[6] == "1"
            k.Tcw = se3(t, 7); k.Tcb = se3(t, 14); k.Tbc = se3(t, 21)
            k.parent = Int(t[28])!; k.prev = Int(t[29])!; k.next = Int(t[30])!
            k.bef = se3(t, 31); k.befInv = se3(t, 38); k.N = Int(t[45])!
            kfIndex[k.id] = c.kfs.count
            c.kfs.append(k)
        case "KFD": c.kfs[kfIndex[Int(t[1])!]!].derived = t[2...].joined(separator: " ")
        case "KFC": c.kfs[kfIndex[Int(t[1])!]!].children = t[3...].map { Int($0)! }
        case "KFL": c.kfs[kfIndex[Int(t[1])!]!].loopEdges = t[3...].map { Int($0)! }
        case "KFW", "KFO":
            let n = Int(t[2])!
            var v: [(Int, Int)] = []
            for i in 0..<n { v.append((Int(t[3 + 2 * i])!, Int(t[4 + 2 * i])!)) }
            if t[0] == "KFW" { c.kfs[kfIndex[Int(t[1])!]!].weights = v } else { c.kfs[kfIndex[Int(t[1])!]!].ordered = v }
        case "MP":
            var p = MPIn()
            p.id = Int(t[1])!; p.bad = t[2] == "1"; p.pos = Vector3f(pf(t[3]), pf(t[4]), pf(t[5]))
            p.ref = Int(t[6])!; p.corrBy = Int(t[7])!; p.corrRef = Int(t[8])!
            p.normal = Vector3f(pf(t[9]), pf(t[10]), pf(t[11])); p.minD = pf(t[12]); p.maxD = pf(t[13])
            let n = Int(t[14])!
            for i in 0..<n {
                let kf = Int(t[15 + 4 * i])!, i0 = Int(t[16 + 4 * i])!, i1 = Int(t[17 + 4 * i])!, oct = Int(t[18 + 4 * i])!
                p.obs.append((kf, i0, i1))
                if i0 >= 0 { c.kfs[kfIndex[kf]!].octaves[i0] = oct }
            }
            let refOct0 = Int(t[15 + 4 * n])!
            if p.ref >= 0 && refOct0 >= 0 { c.kfs[kfIndex[p.ref]!].octaves[0] = refOct0 }
            c.mps.append(p)
        case "CORR": c.corr.append((Int(t[1])!, sim3(t, 2)))
        case "NONCORR": c.noncorr.append((Int(t[1])!, sim3(t, 2)))
        case "LCONN": c.lconn.append((Int(t[1])!, t[3...].map { Int($0)! }))
        case "MERGEV": c.mergeV[String(t[1])] = t[3...].map { Int($0)! }
        case "MERGEMP": c.mergeMP = t[2...].map { Int($0)! }
        case "MERGEHANG":
            let n = Int(t[1])!
            for i in 0..<n { c.hang.append(Int(t[2 + 2 * i])!); if t[3 + 2 * i] == "1" { c.hangObserved += 1; c.hangObservedIds.insert(Int(t[2 + 2 * i])!) } }
        case "ORDER": c.order = "\(t[1]) \(t[2])"
        case "VPKFS", "END": break
        default: fatalError("unknown line \(t[0]) in \(path)")
        }
    }
    return c
}

// MARK: - rebuilding the Swift objects

final class World {
    let map: Map
    var kfs: [Int: KeyFrame] = [:]
    var mps: [Int: MapPoint] = [:]
    var kfOrder: [Int] = []   // dump order (sorted by id)
    var mpOrder: [Int] = []
    init(_ c: CaseIn) {
        map = Map()
        map.mbImuInitialized = c.imuInit
        // ImuCamPose keeps the keyframe's camera (unused by the pose graph edges); any camera will do
        let camera = Pinhole([500, 500, 320, 240])
        for k in c.kfs {
            let F = Frame()
            F.N = k.N
            var keys = [ORBKeyPoint](repeating: ORBKeyPoint(x: 0, y: 0, angle: 0, octave: 0, response: 0, size: 0), count: k.N)
            for (i, o) in k.octaves { keys[i].octave = o }
            F.mvKeys = keys; F.mvKeysUn = keys
            F.mvuRight = [Float](repeating: -1, count: k.N); F.mvDepth = [Float](repeating: -1, count: k.N)
            F.mvpMapPoints = [MapPoint?](repeating: nil, count: k.N)
            F.mnScaleLevels = c.nLevels; F.mvScaleFactors = c.scales
            F.mbf = k.mbf
            F.mpCamera = camera
            let kf = KeyFrame(F, map, nil)
            kf.mnId = k.id
            kf.mImuCalib.mTcb = k.Tcb; kf.mImuCalib.mTbc = k.Tbc; kf.mImuCalib.mbIsSet = k.imuSet
            kf.SetPose(k.Tcw)
            kf.bImu = k.bImu; kf.mbBad = k.bad
            kf.mTcwBefMerge = k.bef; kf.mTwcBefMerge = k.befInv
            kfs[k.id] = kf
            kfOrder.append(k.id)
            if k.inMap { map.mspKeyFrames.insert(kf) }
        }
        for k in c.kfs {
            let kf = kfs[k.id]!
            kf.mpParent = k.parent >= 0 ? kfs[k.parent]! : nil
            kf.mPrevKF = k.prev >= 0 ? kfs[k.prev]! : nil
            kf.mNextKF = k.next >= 0 ? kfs[k.next]! : nil
            for i in k.children { kf.mspChildrens.insert(kfs[i]!) }
            for i in k.loopEdges { kf.mspLoopEdges.insert(kfs[i]!) }
            for (i, w) in k.weights { kf.mConnectedKeyFrameWeights[kfs[i]!] = w }
            kf.mvpOrderedConnectedKeyFrames = k.ordered.map { kfs[$0.0]! }
            kf.mvOrderedWeights = k.ordered.map { $0.1 }
        }
        map.mnInitKFid = c.initKFid
        map.mnMaxKFid = c.maxKFid
        for p in c.mps {
            let mp = MapPoint(p.pos, kfs[p.ref]!, map)
            mp.mnId = p.id
            mp.mbBad = p.bad
            for (k, i0, i1) in p.obs {
                mp.mObservations[kfs[k]!] = (i0, i1)
                mp.nObs += 1
                if i0 >= 0 { kfs[k]!.mvpMapPoints[i0] = mp }
            }
            mp.mNormalVector = p.normal; mp.mfMinDistance = p.minD; mp.mfMaxDistance = p.maxD
            mp.mnCorrectedByKF = p.corrBy; mp.mnCorrectedReference = p.corrRef
            mps[p.id] = mp
            mpOrder.append(p.id)
            map.mspMapPoints.insert(mp)
        }
    }
    /// The C++ KFD line (IMU position when the calibration is set, camera centre).
    func derived(_ id: Int, _ imuSet: Bool) -> (String, String) {
        let kf = kfs[id]!
        return (imuSet ? hv(kf.GetImuPosition()) : "-", hv(kf.GetCameraCenter()))
    }
    func result() -> [String] {
        var out: [String] = []
        for id in kfOrder.sorted() {
            let k = kfs[id]!
            out.append("K \(id) \(hse3(k.GetPose())) \(hse3(k.mTcwBefMerge)) \(hse3(k.mTwcBefMerge))")
        }
        for id in mpOrder.sorted() {
            let p = mps[id]!
            out.append("P \(id) \(p.isBad() ? 1 : 0) \(hv(p.GetWorldPos())) \(hv(p.GetNormal())) \(hf(p.mfMinDistance)) \(hf(p.mfMaxDistance))")
        }
        return out
    }
    func call(_ c: CaseIn, hangPoints: Bool = false) {
        if c.kind == "merge" {
            var fixed = c.mergeV["fixed"]!.map { kfs[$0]! }
            var fixedCorr = c.mergeV["fixedcorrected"]!.map { kfs[$0]! }
            var nonFixed = c.mergeV["nonfixed"]!.map { kfs[$0]! }
            var mpv = c.mergeMP.map { mps[$0]! }
            if hangPoints { mpv += c.hang.map { mps[$0]! } }
            Optimizer.OptimizeEssentialGraph(kfs[c.curKF]!, &fixed, &fixedCorr, &nonFixed, &mpv)
            return
        }
        var corr = LoopClosing.KeyFrameAndPose(), noncorr = LoopClosing.KeyFrameAndPose()
        for (id, s) in c.corr { corr[kfs[id]!] = s }
        for (id, s) in c.noncorr { noncorr[kfs[id]!] = s }
        var conn = RefMap<KeyFrame, RefSet<KeyFrame>>()
        for (id, v) in c.lconn { conn[kfs[id]!] = RefSet<KeyFrame>(v.map { kfs[$0]! }) }
        if c.kind == "loop" {
            Optimizer.OptimizeEssentialGraph(map, kfs[c.loopKF]!, kfs[c.curKF]!, noncorr, corr, conn, c.fixScale)
        } else {
            Optimizer.OptimizeEssentialGraph4DoF(map, kfs[c.loopKF]!, kfs[c.curKF]!, noncorr, corr, conn)
        }
    }
}

// MARK: - the graph in the oracle's format

func vertexState(_ v: g2o.Vertex) -> String {
    if let s = v as? g2o.VertexSim3Expmap {
        return "S \(s.fixed() ? 1 : 0) \(s._fix_scale ? 1 : 0) \(hsim3(s.estimate()))"
    }
    if let p = v as? VertexPose4DoF {
        let e = p.estimate()
        return "P \(p.fixed() ? 1 : 0) 0 \(hm3(e.Rcw[0])) \(hvd(e.tcw[0])) \(hm3(e.Rwb)) \(hvd(e.twb)) \(hm3(e.Rwb0)) \(hm3(e.DR)) \(e.its) " +
            "\(hm3(e.Rcb[0])) \(hvd(e.tcb[0])) \(hm3(e.Rbc[0])) \(hvd(e.tbc[0])) \(hd(e.bf))"
    }
    return "?"
}
func graphLines(_ o: g2o.SparseOptimizer) -> [String] {
    var out = ["COUNTS \(o.vertices().count) \(o.edges().count) \(o.activeVertices().count) \(o.activeEdges().count)"]
    for v in o.vertices() { out.append("V \(v.id()) \(vertexState(v))") }
    o.computeActiveErrors()
    out.append("CHI2 \(hd(o.activeChi2()))")
    for e in o.activeEdges() {
        var s = "E \(e._internalId) \(e.vertex(0).id()) \(e.vertex(1).id())"
        let info = e.information()
        if let es = e as? g2o.EdgeSim3 {
            s += " S \(hsim3(es.measurement()))"
            for r in 0..<7 { for cc in 0..<7 { s += " " + hd(info[r, cc]) } }
        } else if let e4 = e as? Edge4DoF {
            s += " P \(hm3(e4.dRij)) \(hvd(e4.dtij))"
            for r in 0..<6 { for cc in 0..<6 { s += " " + hd(info[r, cc]) } }
        } else { s += " ?" }
        out.append(s)
    }
    return out
}
func estLines(_ o: g2o.SparseOptimizer) -> [String] {
    o.computeActiveErrors()
    return ["CHI2 \(hd(o.activeChi2()))"] + o.vertices().map { "V \($0.id()) \(vertexState($0))" }
}
/// The final chi2 of an estimate dump (its first line).
func chi2Of(_ est: [String]) -> Double { pd(est[0].split(separator: " ")[1]) }

/// Puts the C++ estimate line into the Swift vertex (stage 1 injection).
func inject(_ o: g2o.SparseOptimizer, _ line: String) {
    let t = line.split(separator: " ")
    if t[0] == "CHI2" { return }
    let v = o.vertex(Int(t[1])!)!
    if t[2] == "S" {
        (v as! g2o.VertexSim3Expmap).setEstimate(sim3(t, 5))
    } else {
        let p = v as! VertexPose4DoF
        var e = p.estimate()
        func m3(_ i: Int) -> Matrix3d {
            var m = Matrix3d()
            for r in 0..<3 { for cc in 0..<3 { m[r: r, c: cc] = pd(t[i + 3 * r + cc]) } }
            return m
        }
        func v3(_ i: Int) -> Vector3d { Vector3d(pd(t[i]), pd(t[i + 1]), pd(t[i + 2])) }
        e.Rcw[0] = m3(5); e.tcw[0] = v3(14); e.Rwb = m3(17); e.twb = v3(26); e.Rwb0 = m3(29); e.DR = m3(38); e.its = Int(t[47])!
        p.setEstimate(e)
    }
}

// MARK: - numeric comparison

struct Stat {
    var n = 0, identical = 0, maxDiff = 0.0, worst = ""
    mutating func add(_ diff: Double, _ same: Bool, _ what: String) {
        n += 1
        if same { identical += 1 }
        if diff > maxDiff || diff.isNaN { maxDiff = diff.isNaN ? .infinity : diff; worst = what }
    }
    var text: String { "\(identical)/\(n) identical, max \(String(format: "%.3g", maxDiff))\(maxDiff > 0 ? " (\(worst))" : "")" }
}
/// |a - b| / max(|a|, |b|, floor): floor is the scene scale (median norm of the keyframe translations or
/// of the map point positions of the case), so that vectors near the origin do not inflate the ratio.
func vrel(_ a: [Double], _ b: [Double], _ floor: Double = 0) -> Double {
    var d = 0.0, na = 0.0, nb = 0.0
    for i in 0..<a.count { d += (a[i] - b[i]) * (a[i] - b[i]); na += a[i] * a[i]; nb += b[i] * b[i] }
    let m = max(na.squareRoot(), nb.squareRoot(), floor)
    return m == 0 ? 0 : d.squareRoot() / m
}
func median(_ v: [Double]) -> Double { v.isEmpty ? 0 : v.sorted()[v.count / 2] }
func vabs(_ a: [Double], _ b: [Double]) -> Double {
    var d = 0.0
    for i in 0..<a.count { d += (a[i] - b[i]) * (a[i] - b[i]) }
    return d.squareRoot()
}
func fl(_ t: [Substring], _ i: Int, _ n: Int) -> [Double] { (0..<n).map { Double(pf(t[i + $0])) } }
func dl(_ t: [Substring], _ i: Int, _ n: Int) -> [Double] { (0..<n).map { pd(t[i + $0]) } }

struct ResultStats {
    var q = Stat(), t = Stat(), bef = Stat(), pos = Stat(), normal = Stat(), dist = Stat()
    var maxRel: Double { max(q.maxDiff, t.maxDiff, bef.maxDiff, pos.maxDiff, normal.maxDiff, dist.maxDiff) }
    var cats: [Stat] { [q, t, bef, pos, normal, dist] }
    static let names = ["KF rotation", "KF translation", "before-merge poses", "MP position", "MP normal", "MP min/max distance"]
    var lines: [String] {
        ["      KF rotation (abs)    " + q.text, "      KF translation (rel) " + t.text, "      before-merge (rel)   " + bef.text,
         "      MP position (rel)    " + pos.text, "      MP normal (abs)      " + normal.text, "      MP min/max dist (rel)" + dist.text]
    }
}
/// Compares two result dumps (K / P lines, same order).
func compareResults(_ a: [String], _ b: [String]) -> ResultStats {
    precondition(a.count == b.count, "result line counts differ: \(a.count) vs \(b.count)")
    var s = ResultStats()
    var tn: [Double] = [], pn: [Double] = []
    for l in b {
        let t = l.split(separator: " ")
        if t[0] == "K" { tn.append(vrel(fl(t, 6, 3), [0, 0, 0])) } else { pn.append(vrel(fl(t, 3, 3), [0, 0, 0])) }
    }
    let tFloor = median(tn), pFloor = median(pn)
    for (la, lb) in zip(a, b) {
        let ta = la.split(separator: " "), tb = lb.split(separator: " ")
        precondition(ta[0] == tb[0] && ta[1] == tb[1], "result lines out of step: \(la.prefix(30)) / \(lb.prefix(30))")
        let what = "\(ta[0]) \(ta[1])"
        if ta[0] == "K" {
            s.q.add(vabs(fl(ta, 2, 4), fl(tb, 2, 4)), ta[2...5] == tb[2...5], what)
            s.t.add(vrel(fl(ta, 6, 3), fl(tb, 6, 3), tFloor), ta[6...8] == tb[6...8], what)
            s.bef.add(max(vabs(fl(ta, 9, 4), fl(tb, 9, 4)), vrel(fl(ta, 13, 3), fl(tb, 13, 3), tFloor), vabs(fl(ta, 16, 4), fl(tb, 16, 4)),
                          vrel(fl(ta, 20, 3), fl(tb, 20, 3), tFloor)), ta[9...22] == tb[9...22], what)
        } else {
            s.pos.add(ta[2] != tb[2] ? .infinity : vrel(fl(ta, 3, 3), fl(tb, 3, 3), pFloor), ta[2...5] == tb[2...5], what)
            s.normal.add(vabs(fl(ta, 6, 3), fl(tb, 6, 3)), ta[6...8] == tb[6...8], what)
            s.dist.add(max(vrel(fl(ta, 9, 1), fl(tb, 9, 1)), vrel(fl(ta, 10, 1), fl(tb, 10, 1))), ta[9...10] == tb[9...10], what)
        }
    }
    return s
}
/// Compares the estimates after optimize (V lines).
func compareEstimates(_ a: [String], _ b: [String]) -> (Stat, Stat) {
    precondition(a.count == b.count, "estimate line counts differ")
    let a = Array(a.dropFirst()), b = Array(b.dropFirst())   // CHI2 lines
    var rot = Stat(), tr = Stat()
    let floor = median(b.map { l -> Double in
        let t = l.split(separator: " ")
        return vrel(dl(t, t[2] == "S" ? 9 : 14, 3), [0, 0, 0])
    })
    for (la, lb) in zip(a, b) {
        let ta = la.split(separator: " "), tb = lb.split(separator: " ")
        precondition(ta[1] == tb[1] && ta[2] == tb[2])
        let what = "V \(ta[1])"
        if ta[2] == "S" {
            rot.add(vabs(dl(ta, 5, 4), dl(tb, 5, 4)), ta[5...8] == tb[5...8], what)
            tr.add(max(vrel(dl(ta, 9, 3), dl(tb, 9, 3), floor), vrel(dl(ta, 12, 1), dl(tb, 12, 1))), ta[9...12] == tb[9...12], what)
        } else {
            rot.add(vabs(dl(ta, 5, 9), dl(tb, 5, 9)), ta[5...13] == tb[5...13], what)
            tr.add(vrel(dl(ta, 14, 3), dl(tb, 14, 3), floor), ta[14...16] == tb[14...16], what)
        }
    }
    return (rot, tr)
}

/// Runs body with stdout sent to /dev/null (the merge prints "ERROR: MapPoint has a reference KF from
/// another map" for every point whose reference keyframe is fixed, as the C++ does).
func quietly(_ body: () -> Void) {
    fflush(stdout)
    let saved = dup(1)
    let null = open("/dev/null", O_WRONLY)
    dup2(null, 1)
    body()
    fflush(stdout)
    dup2(saved, 1)
    close(null); close(saved)
}

func readLines(_ path: String) -> [String] {
    (try! String(contentsOfFile: path, encoding: .utf8)).split(separator: "\n").map(String.init)
}

// MARK: - main

let args = CommandLine.arguments
guard args.count >= 2 else { print("usage: optimizer_graph_check <cases folder>"); exit(1) }
let dir = args[1]
let files = (try! FileManager.default.contentsOfDirectory(atPath: dir)).filter { $0.hasSuffix(".in") }.sorted()
if files.isEmpty { print("no cases in \(dir)"); exit(1) }

let tolId = 1e-6, tolLib = 1e-4, tolChi2 = 1e-9
/// A Swift difference may reach this multiple of the C++'s own order noise (see the header).
let noiseFactor = 10.0
var worstNoiseRatio = 0.0, illConditioned = 0
func fmt(_ v: Double) -> String { String(format: "%.3g", v) }
var failures: [String] = []
var totals = (cases: 0, graphLines: 0, refDiff: 0, kinds: [String: Int]())
var worstId = 0.0, worstLib = 0.0, worstOpt = 0.0

for f in files {
    let name = String(f.dropLast(3))
    let base = dir + "/" + name
    let c = parseCase(base + ".in")
    totals.cases += 1
    totals.kinds[c.kind, default: 0] += 1
    var caseFail: [String] = []
    print("CASE \(name): \(c.kind), \(c.kfs.count) keyframes, \(c.mps.count) map points, C++ order mask \(c.order)")

    // 1. the oracle's copy is the library
    let lib = readLines(base + ".lib"), ptr = readLines(base + ".ptr"), idRes = readLines(base + ".id")
    if lib != ptr { caseFail.append("ORACLE: copy (C++ order) != library") }

    // 2. rebuilt input
    do {
        let w = World(c)
        var bad = 0
        for k in c.kfs {
            let (imu, cc) = w.derived(k.id, k.imuSet)
            let t = k.derived.split(separator: " ")
            let cpp = (k.imuSet ? t[0...2].joined(separator: " ") : "-", t[3...5].joined(separator: " "))
            if imu != cpp.0 || cc != cpp.1 { bad += 1 }
        }
        if bad > 0 { caseFail.append("INPUT: \(bad) keyframes with other derived values") }
    }

    // 5. free run. (Steps 3 GRAPH and 4 OPT would read the g2o graph inside the call; the port has no hook for it.)
    // noise runs: the C++ in four other orders (oracle.cpp)
    let noiseRes = (2...5).map { readLines(base + ".noise\($0)") }
    // map points whose new reference keyframe the library chose by address (EraseObservation, merge)
    let refDiff = Set(readLines(base + ".refdiff").map { "P " + $0.split(separator: " ")[0] })
    let w1 = World(c)
    quietly { w1.call(c) }
    let freeRes = w1.result()

    let nStats = noiseRes.map { compareResults($0, idRes) }
    let sId = compareResults(freeRes, idRes)
    let keep = { (l: String) -> Bool in !refDiff.contains(l.split(separator: " ").prefix(2).joined(separator: " ")) }
    let sLib = compareResults(freeRes.filter(keep), lib.filter(keep))
    print("  RESULT vs C++ (mnId order)          [noise: largest C++ other-order vs mnId order]")
    for (i, l) in sId.lines.enumerated() { print(l + "  [\(fmt(nStats.map { $0.cats[i].maxDiff }.max()!))]") }
    print("  RESULT vs C++ library (pointer order)" + (refDiff.isEmpty ? "" :
        ", without the \(refDiff.count) points whose new reference keyframe the library chose by address"))
    sLib.lines.forEach { print($0) }
    totals.refDiff += refDiff.count
    for i in 0..<sId.cats.count {
        let nz = nStats.map { $0.cats[i].maxDiff }.max()!
        let lId = max(tolId, noiseFactor * nz), lLib = max(tolLib, noiseFactor * nz)
        if sId.cats[i].maxDiff > lId { caseFail.append("RESULT: \(ResultStats.names[i]) differs from the mnId-order C++ by \(sId.cats[i].maxDiff) > \(lId)") }
        if sLib.cats[i].maxDiff > lLib { caseFail.append("RESULT: \(ResultStats.names[i]) differs from the library by \(sLib.cats[i].maxDiff) > \(lLib)") }
        if sId.cats[i].maxDiff > tolId { worstNoiseRatio = max(worstNoiseRatio, nz > 0 ? sId.cats[i].maxDiff / nz : .infinity) }
    }
    worstId = max(worstId, sId.maxRel)
    worstLib = max(worstLib, sLib.maxRel)

    // 6. INJECT needs Optimizer.essentialGraphCheckHook too: not on the plain port (see step 5)

    // 7. merge with the points whose reference keyframe is bad
    if c.kind == "merge" && !c.hang.isEmpty {
        let w3 = World(c)
        quietly { w3.call(c, hangPoints: true) }
        let hangRes = w3.result()
        let hangSet = Set(c.hang)
        var other = 0, moved = 0
        for (la, lb) in zip(hangRes, freeRes) {
            let t = la.split(separator: " ")
            if t[0] == "P", let id = Int(t[1]), hangSet.contains(id) {
                // not observed by its bad reference keyframe: the C++ would never return; the port
                // must leave the point as it is. Observed: EraseObservation gives a new reference
                // (no C++ result: the C++ does not return for those in "mergehang", and "merge" /
                // "mergesmall" leave them out).
                let p = c.mps.first { $0.id == id }!
                if !c.hangObservedIds.contains(id) && w3.mps[id]!.GetWorldPos() != p.pos { moved += 1 }
            } else if la != lb { other += 1 }
        }
        print("  HANG   \(c.hang.count) points with a bad reference keyframe (\(c.hangObserved) observed by it): returned, \(moved) moved, \(other) other lines changed")
        if moved > 0 || other > 0 { caseFail.append("HANG: \(moved) points moved, \(other) other lines changed") }
    }

    if caseFail.isEmpty { print("  ok") } else { for m in caseFail { print("  FAIL " + m) }; failures += caseFail.map { "\(name): \($0)" } }
}

let kinds = totals.kinds.sorted { $0.key < $1.key }.map { "\($0.value) \($0.key)" }.joined(separator: ", ")
print("\n\(totals.cases) cases (\(kinds)); map points with an address-chosen reference keyframe in the library (left out of the library comparison, compared with the mnId-order C++) \(totals.refDiff)")
print("largest differences: results vs mnId-order C++ \(fmt(worstId)) (tolerance \(tolId)), vs library \(fmt(worstLib)) (tolerance \(tolLib))")
print("largest Swift difference / C++ order noise where above \(tolId): \(fmt(worstNoiseRatio)) (limit \(noiseFactor))")
if failures.isEmpty {
    print("OPTIMIZER-GRAPH CHECK PASSED")
    exit(0)
} else {
    print("OPTIMIZER-GRAPH CHECK FAILED: \(failures.count) failures")
    for m in failures { print("  " + m) }
    exit(1)
}
