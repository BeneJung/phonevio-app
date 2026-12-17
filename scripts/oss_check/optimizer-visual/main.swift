//
//  main.swift  (scripts/oss_check/optimizer-visual)  -> ov_check
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "optimizer-visual":
//  Optimizer.swift (GlobalBundleAdjustemnt / BundleAdjustment, PoseOptimization, LocalBundleAdjustment of
//  the local mapper, LocalBundleAdjustment of the merge (vpAdjustKF / vpFixedKF), OptimizeSim3).
//
//  Input: the work folder of the C++ oracle (oracle.cpp, ov_oracle), which ran the ORIGINAL ORB-SLAM3
//  System (MONOCULAR) on a real recording and wrote
//    map.bin      the real map (with the bad keyframes / map points that its observations and matches
//                 still reference, flagged, as the threaded C++ leaves them): keyframes (raw pose, undistorted keypoints, uRight, map point matches,
//                 ordered covisibles), map points (position, normal, min/max distance, reference KF,
//                 observations), camera, scale pyramid, origin / init KF
//    cases.bin    the test cases (see oracle.cpp)
//    res_<k>.bin  the C++ result of case k: scalar results and the state of every keyframe and map point
//                 after the call (each case ran on a private fork of the C++ map)
//  For every case this program rebuilds the map from map.bin with the Swift classes (same ids, raw poses,
//  observations, covisibility order), runs the same Optimizer function of the port and compares:
//
//    PoseOptimization  inlier count and every mvbOutlier flag identical; pose relative difference
//                      <= 1e-6 (the dense 6x6 problem is expected bit-identical: the edges are added in
//                      the same order and LinearSolverDense is Eigen's LDLT ported bit for bit)
//    OptimizeSim3      nIn and vpMatches1 identical; S12 (q, t, s) relative difference <= 1e-6
//                      (dense 7x7, BlockSolverX + LinearSolverDense: expected bit-identical)
//    LocalBundleAdjustment (both), GlobalBundleAdjustemnt
//                      graph sizes (num_fixedKF, num_OptKF, num_edges, msOptKFs, msFixedKFs, map change
//                      index increment) identical; keyframe poses, mTcwGBA, map point positions,
//                      mPosGBA: relative difference <= 1e-4 (norm of the difference / norm of the
//                      value; quaternions: absolute); the observations (map point <-> keyframe links,
//                      i.e. the outlier erasure) identical for more than 99 % of all observations, and
//                      the keyframes' map point matches likewise. The sparse BAs use LinearSolverEigen,
//                      which the port solves with a dense or Accelerate LDLT instead of Eigen's
//                      SimplicialLDLT with AMD ordering (PORTING.md section 5): equal to rounding, so a
//                      tolerance. Normals and min/max distances (UpdateNormalAndDepth) are reported.
//
//  Usage:  ov_check <work folder> [-v] [-only pose|lba|gba|merge|sim3] [-dist]
//          (build and run: build.sh <OrbSlamSwift> <out> run [<recording> [<nframes>]])
//          -v lists every case, -dist prints the map points whose min/max distance differs.
//  Pass: "OPTIMIZER-VISUAL CHECK PASSED", exit 0. Every case is listed with its maximum differences.
//
//  This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
//  GNU General Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Sophus: MIT licence.
//

import Foundation
import simd

// MARK: - Binary reader

final class BinReader {
    let data: [UInt8]
    var o = 0
    init?(_ path: String) {
        guard let d = FileManager.default.contents(atPath: path) else { return nil }
        data = [UInt8](d)
    }
    func i() -> Int {
        var v: Int32 = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: data[o..<o + 4]) }
        o += 4
        return Int(v)
    }
    func f() -> Float {
        var v: Float = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: data[o..<o + 4]) }
        o += 4
        return v
    }
    func d() -> Double {
        var v: Double = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: data[o..<o + 8]) }
        o += 8
        return v
    }
    func magic(_ s: String) -> Bool {
        let m = String(decoding: data[o..<o + 8], as: UTF8.self)
        o += 8
        return m == s
    }
    var atEnd: Bool { o >= data.count }
}

func fail(_ s: String) -> Never {
    print("ERROR: \(s)")
    exit(2)
}

/// 7 floats: quaternion x y z w, translation x y z (raw Sophus storage).
struct PoseF: Equatable {
    var v: [Float]
    static func read(_ r: BinReader) -> PoseF { PoseF(v: (0..<7).map { _ in r.f() }) }
    init(v: [Float]) { self.v = v }
    init(_ T: Sophus.SE3f) {
        let q = T.unit_quaternion(), t = T.translation()
        v = [q.x, q.y, q.z, q.w, t.x, t.y, t.z]
    }
    /// Raw construction (no re-normalisation of the quaternion), as the C++ object stores it.
    var se3: Sophus.SE3f {
        var so3 = Sophus.SO3f()
        so3.q = Quaternionf(w: v[3], x: v[0], y: v[1], z: v[2])
        return Sophus.SE3f(so3, Vector3f(v[4], v[5], v[6]))
    }
}

// MARK: - map.bin

struct KFDump {
    var id = 0, frameId = 0
    var bad = false, inMap = true
    var pose = PoseF(v: [])
    var N = 0
    var keys: [ORBKeyPoint] = []
    var uRight: [Float] = []
    var matches: [Int] = []
    var cov: [(Int, Int)] = []
}

struct MPDump {
    var id = 0
    var bad = false, inMap = true
    var pos = Vector3f(repeating: 0), normal = Vector3f(repeating: 0)
    var minD: Float = 0, maxD: Float = 0
    var refKF = -1, firstKF = -1
    var obs: [(Int, Int, Int)] = []
}

struct MapDump {
    var cam: [Float] = []
    var nLevels = 0
    var scaleFactor: Float = 0, logScaleFactor: Float = 0
    var scaleFactors: [Float] = [], levelSigma2: [Float] = [], invLevelSigma2: [Float] = []
    var initKFid = 0, originKFid = 0, inertial = false
    var nextKFid = 0, nextMPid = 0
    var kfs: [KFDump] = []
    var mps: [MPDump] = []
    var kfAddrOrder = false, mpAddrOrder = false, obsAddrOrder = false
}

func readMap(_ path: String) -> MapDump {
    guard let r = BinReader(path), r.magic("OSVMAP02") else { fail("cannot read \(path)") }
    var m = MapDump()
    let nc = r.i()
    m.cam = (0..<nc).map { _ in r.f() }
    m.nLevels = r.i(); m.scaleFactor = r.f(); m.logScaleFactor = r.f()
    m.scaleFactors = (0..<m.nLevels).map { _ in r.f() }
    m.levelSigma2 = (0..<m.nLevels).map { _ in r.f() }
    m.invLevelSigma2 = (0..<m.nLevels).map { _ in r.f() }
    m.initKFid = r.i(); m.originKFid = r.i(); m.inertial = r.i() != 0
    m.nextKFid = r.i(); m.nextMPid = r.i()
    let nkf = r.i()
    for _ in 0..<nkf {
        var k = KFDump()
        k.id = r.i(); k.frameId = r.i(); k.bad = r.i() != 0; k.inMap = r.i() != 0; k.pose = PoseF.read(r)
        k.N = r.i()
        for _ in 0..<k.N {
            let x = r.f(), y = r.f(), oct = r.i(), ur = r.f()
            k.keys.append(ORBKeyPoint(x: x, y: y, angle: -1, octave: oct, response: 0, size: 0))
            k.uRight.append(ur)
        }
        k.matches = (0..<k.N).map { _ in r.i() }
        let nc = r.i()
        for _ in 0..<nc { let a = r.i(); let w = r.i(); k.cov.append((a, w)) }
        m.kfs.append(k)
    }
    let nmp = r.i()
    for _ in 0..<nmp {
        var p = MPDump()
        p.id = r.i(); p.bad = r.i() != 0; p.inMap = r.i() != 0
        p.pos = Vector3f(r.f(), r.f(), r.f())
        p.normal = Vector3f(r.f(), r.f(), r.f())
        p.minD = r.f(); p.maxD = r.f()
        p.refKF = r.i(); p.firstKF = r.i()
        let no = r.i()
        for _ in 0..<no { let a = r.i(); let b = r.i(); let c = r.i(); p.obs.append((a, b, c)) }
        m.mps.append(p)
    }
    m.kfAddrOrder = r.i() != 0; m.mpAddrOrder = r.i() != 0; m.obsAddrOrder = r.i() != 0
    return m
}

// MARK: - cases.bin

enum CaseType: Int { case pose = 1, lba = 2, gba = 3, merge = 4, sim3 = 5 }

struct NewMPSpec { var pos: Vector3f; var refKF: Int; var obsKF: Int; var obsIdx: Int }

struct TestCase {
    var type: CaseType = .pose
    var kf = -1
    var pose = PoseF(v: [])
    var mpIds: [Int] = []
    var stop = false, inertial = false
    var nIter = 0, nLoopKF = 0, robust = true
    var adj: [Int] = [], fix: [Int] = []
    var kf2 = -1
    var q = Quaterniond(), t = Vector3d(repeating: 0), s: Double = 1
    var th2: Float = 0
    var fixScale = false, allPoints = false
    var matches: [(Int, Int)] = []
    var news: [NewMPSpec] = []
    var knownQ = Quaterniond(), knownT = Vector3d(repeating: 0), knownS: Double = 1
}

func readCases(_ path: String) -> [TestCase] {
    guard let r = BinReader(path), r.magic("OSVCAS03") else { fail("cannot read \(path)") }
    let n = r.i()
    var cs: [TestCase] = []
    for _ in 0..<n {
        var c = TestCase()
        guard let t = CaseType(rawValue: r.i()) else { fail("bad case type") }
        c.type = t
        switch t {
        case .pose:
            c.kf = r.i(); c.pose = PoseF.read(r)
            let m = r.i(); c.mpIds = (0..<m).map { _ in r.i() }
        case .lba:
            c.kf = r.i(); c.stop = r.i() != 0; c.inertial = r.i() != 0
        case .gba:
            c.nIter = r.i(); c.nLoopKF = r.i(); c.robust = r.i() != 0; c.stop = r.i() != 0
        case .merge:
            c.kf = r.i()
            let na = r.i(); c.adj = (0..<na).map { _ in r.i() }
            let nf = r.i(); c.fix = (0..<nf).map { _ in r.i() }
            c.stop = r.i() != 0
        case .sim3:
            c.kf = r.i(); c.kf2 = r.i()
            let qx = r.d(), qy = r.d(), qz = r.d(), qw = r.d()
            c.q = Quaterniond(w: qw, x: qx, y: qy, z: qz)
            c.t = Vector3d(r.d(), r.d(), r.d()); c.s = r.d()
            c.th2 = r.f(); c.fixScale = r.i() != 0; c.allPoints = r.i() != 0
            let nm = r.i()
            for _ in 0..<nm { let a = r.i(); let b = r.i(); c.matches.append((a, b)) }
            let nn = r.i()
            for _ in 0..<nn {
                let p = Vector3f(r.f(), r.f(), r.f())
                c.news.append(NewMPSpec(pos: p, refKF: r.i(), obsKF: r.i(), obsIdx: r.i()))
            }
            let kx = r.d(), ky = r.d(), kz = r.d(), kw = r.d()
            c.knownQ = Quaterniond(w: kw, x: kx, y: ky, z: kz)
            c.knownT = Vector3d(r.d(), r.d(), r.d()); c.knownS = r.d()
        }
        cs.append(c)
    }
    return cs
}

// MARK: - Results

struct KFState { var id = 0; var pose = PoseF(v: []); var gba = PoseF(v: []); var baGlobal = 0; var matches: [Int] = [] }
struct MPState {
    var id = 0; var bad = false
    var pos = Vector3f(repeating: 0), normal = Vector3f(repeating: 0)
    var minD: Float = 0, maxD: Float = 0
    var posGBA = Vector3f(repeating: 0); var baGlobal = 0
    var obs: [Int] = []   // kfId * 2^20 + idx0 (sorted), idx1 is always -1 (monocular)
}
struct CaseResult {
    var ints: [Int] = []
    var dbls: [Double] = []
    var kfs: [KFState] = []
    var mps: [MPState] = []
    // extra
    var framePose = PoseF(v: [])
    var outliers: [Int] = []
    var optKFs: [Int] = [], fixedKFs: [Int] = []
    var sim3Matches: [Int] = []
}

func obsCode(_ kf: Int, _ i0: Int, _ i1: Int) -> Int { (kf << 21) | ((i0 + 1) << 1) | (i1 == -1 ? 0 : 1) }

func readResult(_ path: String, _ type: CaseType) -> CaseResult {
    guard let r = BinReader(path), r.magic("OSVRES01") else { fail("cannot read \(path)") }
    var res = CaseResult()
    _ = r.i(); _ = r.i()
    let ni = r.i(); res.ints = (0..<ni).map { _ in r.i() }
    let nd = r.i(); res.dbls = (0..<nd).map { _ in r.d() }
    let nkf = r.i()
    for _ in 0..<nkf {
        var k = KFState()
        k.id = r.i(); k.pose = PoseF.read(r); k.gba = PoseF.read(r); k.baGlobal = r.i()
        let n = r.i(); k.matches = (0..<n).map { _ in r.i() }
        res.kfs.append(k)
    }
    let nmp = r.i()
    for _ in 0..<nmp {
        var p = MPState()
        p.id = r.i(); p.bad = r.i() != 0
        p.pos = Vector3f(r.f(), r.f(), r.f()); p.normal = Vector3f(r.f(), r.f(), r.f())
        p.minD = r.f(); p.maxD = r.f()
        p.posGBA = Vector3f(r.f(), r.f(), r.f()); p.baGlobal = r.i()
        let no = r.i()
        for _ in 0..<no { let a = r.i(); let b = r.i(); let c = r.i(); p.obs.append(obsCode(a, b, c)) }
        p.obs.sort()
        res.mps.append(p)
    }
    switch type {
    case .pose:
        res.framePose = PoseF.read(r)
        let n = r.i(); res.outliers = (0..<n).map { _ in r.i() }
    case .lba:
        let a = r.i(); res.optKFs = (0..<a).map { _ in r.i() }
        let b = r.i(); res.fixedKFs = (0..<b).map { _ in r.i() }
    case .sim3:
        let n = r.i(); res.sim3Matches = (0..<n).map { _ in r.i() }
    default: break
    }
    return res
}

// MARK: - The Swift map

final class World {
    let map: Map
    var kfs: [KeyFrame] = []
    var mps: [MapPoint] = []
    var kfById: [Int: KeyFrame] = [:]
    var mpById: [Int: MapPoint] = [:]
    init(map: Map) { self.map = map }
}

func makeFrame(_ d: MapDump, _ k: KFDump, _ cam: GeometricCamera) -> Frame {
    let F = Frame()
    F.mnId = k.frameId
    F.N = k.N
    F.mvKeys = k.keys
    F.mvKeysUn = k.keys
    F.mvuRight = k.uRight
    F.mvDepth = [Float](repeating: -1, count: k.N)
    F.mvpMapPoints = [MapPoint?](repeating: nil, count: k.N)
    F.mvbOutlier = [Bool](repeating: false, count: k.N)
    F.mnScaleLevels = d.nLevels
    F.mfScaleFactor = d.scaleFactor
    F.mfLogScaleFactor = d.logScaleFactor
    F.mvScaleFactors = d.scaleFactors
    F.mvInvScaleFactors = d.scaleFactors.map { 1 / $0 }
    F.mvLevelSigma2 = d.levelSigma2
    F.mvInvLevelSigma2 = d.invLevelSigma2
    F.mpCamera = cam
    F.Nleft = -1
    return F
}

func buildWorld(_ d: MapDump) -> World {
    let map = Map()
    if d.inertial { map.SetInertialSensor() }
    let w = World(map: map)
    let cam = Pinhole(d.cam)
    for k in d.kfs {
        let F = makeFrame(d, k, cam)
        F.SetPose(k.pose.se3)
        KeyFrame.nNextId = k.id
        let kf = KeyFrame(F, map, nil)
        kf.SetPose(k.pose.se3)
        precondition(kf.mnId == k.id)
        if k.inMap { map.AddKeyFrame(kf) }
        kf.mbBad = k.bad
        w.kfs.append(kf)
        w.kfById[k.id] = kf
    }
    map.mnInitKFid = d.initKFid
    map.mpKFinitial = w.kfById[d.originKFid]
    for p in d.mps {
        MapPoint.nNextId = p.id
        let mp = MapPoint(p.pos, w.kfById[p.refKF] ?? w.kfs[0], map)
        precondition(mp.mnId == p.id)
        if p.refKF < 0 { mp.mpRefKF = nil }
        mp.mnFirstKFid = p.firstKF
        mp.mNormalVector = p.normal
        mp.mfMinDistance = p.minD
        mp.mfMaxDistance = p.maxD
        for (kfid, i0, i1) in p.obs {
            precondition(i1 == -1)
            mp.AddObservation(w.kfById[kfid]!, i0)
        }
        if p.inMap { map.AddMapPoint(mp) }
        mp.mbBad = p.bad
        w.mps.append(mp)
        w.mpById[p.id] = mp
    }
    for (j, k) in d.kfs.enumerated() {
        let kf = w.kfs[j]
        for i in 0..<k.N where k.matches[i] >= 0 {
            kf.AddMapPoint(w.mpById[k.matches[i]]!, i)
        }
        kf.mvpOrderedConnectedKeyFrames = k.cov.map { w.kfById[$0.0]! }
        kf.mvOrderedWeights = k.cov.map { $0.1 }
        for (c, wt) in k.cov { kf.mConnectedKeyFrameWeights[w.kfById[c]!] = wt }
    }
    MapPoint.nNextId = d.nextMPid
    KeyFrame.nNextId = d.nextKFid
    return w
}

func stateOf(_ w: World) -> ([KFState], [MPState]) {
    var ks: [KFState] = []
    for kf in w.kfs {
        var s = KFState()
        s.id = kf.mnId; s.pose = PoseF(kf.GetPose()); s.gba = PoseF(kf.mTcwGBA); s.baGlobal = kf.mnBAGlobalForKF
        s.matches = kf.GetMapPointMatches().map { $0?.mnId ?? -1 }
        ks.append(s)
    }
    var ps: [MPState] = []
    for mp in w.mps {
        var s = MPState()
        s.id = mp.mnId; s.bad = mp.isBad()
        s.pos = mp.GetWorldPos(); s.normal = mp.GetNormal(); s.minD = mp.mfMinDistance; s.maxD = mp.mfMaxDistance
        s.baGlobal = mp.mnBAGlobalForKF
        s.posGBA = s.baGlobal != 0 ? mp.mPosGBA : Vector3f(repeating: 0)
        s.obs = mp.GetObservations().map { obsCode($0.key.mnId, $0.value.0, $0.value.1) }.sorted()
        ps.append(s)
    }
    return (ks, ps)
}

func runSwift(_ d: MapDump, _ c: TestCase) -> CaseResult {
    let w = buildWorld(d)
    var res = CaseResult()
    switch c.type {
    case .pose:
        let k = d.kfs.first { $0.id == c.kf }!
        let F = makeFrame(d, k, w.kfById[c.kf]!.mpCamera!)
        for i in 0..<F.N where c.mpIds[i] >= 0 { F.mvpMapPoints[i] = w.mpById[c.mpIds[i]]! }
        F.SetPose(c.pose.se3)
        let nIn = Optimizer.PoseOptimization(F)
        res.ints = [nIn]
        res.framePose = PoseF(F.GetPose())
        res.outliers = F.mvbOutlier.map { $0 ? 1 : 0 }
    case .lba:
        if c.inertial { w.map.SetInertialSensor() }
        let changeBefore = w.map.GetMapChangeIndex()
        var nf = -7, no = -7, nm = -7, ne = -7
        Optimizer.LocalBundleAdjustment(w.kfById[c.kf]!, c.stop ? BoolRef(true) : nil, w.map, &nf, &no, &nm, &ne)
        res.ints = [nf, no, ne, w.map.GetMapChangeIndex() - changeBefore]
        res.optKFs = Array(w.map.msOptKFs)
        res.fixedKFs = Array(w.map.msFixedKFs)
    case .gba:
        Optimizer.GlobalBundleAdjustemnt(w.map, c.nIter, c.stop ? BoolRef(true) : nil, c.nLoopKF, c.robust)
    case .merge:
        Optimizer.LocalBundleAdjustment(w.kfById[c.kf]!, c.adj.map { w.kfById[$0]! }, c.fix.map { w.kfById[$0]! }, BoolRef(c.stop))
    case .sim3:
        let kf1 = w.kfById[c.kf]!, kf2 = w.kfById[c.kf2]!
        var news: [MapPoint] = []
        for n in c.news {
            let mp = MapPoint(n.pos, w.kfById[n.refKF]!, w.map)
            if n.obsKF >= 0 { mp.AddObservation(w.kfById[n.obsKF]!, n.obsIdx) }
            news.append(mp)
        }
        var vpMatches1: [MapPoint?] = c.matches.map { m in
            switch m.0 {
            case 1: return w.mpById[m.1]!
            case 2: return news[m.1]
            default: return nil
            }
        }
        var S12 = g2o.Sim3(c.q, c.t, c.s)
        var H = MatrixXd(7, 7)
        let nIn = Optimizer.OptimizeSim3(kf1, kf2, &vpMatches1, &S12, c.th2, c.fixScale, &H, c.allPoints)
        res.ints = [nIn]
        let q = S12.rotation(), t = S12.translation()
        res.dbls = [q.x, q.y, q.z, q.w, t.x, t.y, t.z, S12.scale()]
        res.sim3Matches = vpMatches1.enumerated().map { (i, p) -> Int in
            guard let p = p else { return -1 }
            return c.matches[i].0 == 2 ? 1_000_000 + c.matches[i].1 : p.mnId
        }
    }
    (res.kfs, res.mps) = stateOf(w)
    return res
}

// MARK: - Comparison

func bitsEqual(_ a: Float, _ b: Float) -> Bool { a.bitPattern == b.bitPattern || (a.isNaN && b.isNaN) }

/// Relative difference of two 3-vectors: |a - b| / max(|b|, 1e-12).
func relDiff3(_ a: Vector3f, _ b: Vector3f) -> Double {
    let da = Vector3d(a), db = Vector3d(b)
    let n = simd_length(db)
    return simd_length(da - db) / max(n, 1e-12)
}

/// Pose difference: max(|q_a - q_b| (absolute, unit quaternions; sign-invariant), |t_a - t_b| / max(|t_b|, 1)).
/// The translation is relative to max(|t|, 1): the monocular map has median depth 1, a camera
/// centre near the origin would otherwise blow up the relative value.
func poseDiff(_ a: PoseF, _ b: PoseF) -> Double {
    let qa = Vector4d(Double(a.v[0]), Double(a.v[1]), Double(a.v[2]), Double(a.v[3]))
    let qb = Vector4d(Double(b.v[0]), Double(b.v[1]), Double(b.v[2]), Double(b.v[3]))
    let dq = min(simd_length(qa - qb), simd_length(qa + qb))
    let ta = Vector3d(Double(a.v[4]), Double(a.v[5]), Double(a.v[6]))
    let tb = Vector3d(Double(b.v[4]), Double(b.v[5]), Double(b.v[6]))
    let dt = simd_length(ta - tb) / max(simd_length(tb), 1)
    return max(dq, dt)
}

func poseBits(_ a: PoseF, _ b: PoseF) -> Bool { zip(a.v, b.v).allSatisfy { bitsEqual($0, $1) } }

struct Stats {
    var movedPose = 0.0, movedPoint = 0.0   // C++ result vs the input map: shows that the call changed something
    var bitIdenticalValues = 0, values = 0
    var maxPose = 0.0, maxPoint = 0.0, maxNormal = 0.0, maxDist = 0.0
    /// normal / min-max distance differences of the map points whose C++ observation map iterates in id
    /// order (address order == id order): UpdateNormalAndDepth sums the normals and EraseObservation picks
    /// the new reference keyframe in that order, so only these are comparable bit for bit (PORTING.md 4)
    var maxNormalOrdered = 0.0, maxDistOrdered = 0.0, nOrdered = 0
    var obsTotal = 0, obsDiff = 0
    var matchTotal = 0, matchDiff = 0
    var hardErrors: [String] = []
}

func compare(_ c: TestCase, _ cpp: CaseResult, _ sw: CaseResult, _ d: MapDump) -> Stats {
    var s = Stats()
    if cpp.kfs.count == d.kfs.count && cpp.mps.count == d.mps.count {
        for (a, b) in zip(cpp.kfs, d.kfs) {
            s.movedPose = max(s.movedPose, poseDiff(a.pose, b.pose))
            if a.baGlobal != 0 { s.movedPose = max(s.movedPose, poseDiff(a.gba, b.pose)) }
        }
        for (a, b) in zip(cpp.mps, d.mps) {
            s.movedPoint = max(s.movedPoint, relDiff3(a.pos, b.pos))
            if a.baGlobal != 0 { s.movedPoint = max(s.movedPoint, relDiff3(a.posGBA, b.pos)) }
        }
    }
    if c.type == .pose, let k = d.kfs.first(where: { $0.id == c.kf }) { s.movedPose = poseDiff(cpp.framePose, c.pose); _ = k }
    if c.type == .sim3, cpp.dbls.count == 8 {
        s.movedPose = abs(cpp.dbls[7] - c.s) + simd_length(Vector3d(cpp.dbls[4], cpp.dbls[5], cpp.dbls[6]) - c.t)
    }
    if cpp.ints != sw.ints { s.hardErrors.append("scalar results C++ \(cpp.ints) Swift \(sw.ints)") }
    if cpp.kfs.count != sw.kfs.count || cpp.mps.count != sw.mps.count { s.hardErrors.append("state sizes differ"); return s }
    for (a, b) in zip(sw.kfs, cpp.kfs) {
        if a.id != b.id { s.hardErrors.append("keyframe order"); return s }
        s.values += 7; s.bitIdenticalValues += zip(a.pose.v, b.pose.v).filter { bitsEqual($0, $1) }.count
        s.maxPose = max(s.maxPose, poseDiff(a.pose, b.pose))
        if a.baGlobal != b.baGlobal { s.hardErrors.append("KF \(a.id) mnBAGlobalForKF \(a.baGlobal) vs \(b.baGlobal)") }
        if b.baGlobal != 0 {
            s.values += 7; s.bitIdenticalValues += zip(a.gba.v, b.gba.v).filter { bitsEqual($0, $1) }.count
            s.maxPose = max(s.maxPose, poseDiff(a.gba, b.gba))
        }
        s.matchTotal += b.matches.filter { $0 >= 0 }.count
        s.matchDiff += zip(a.matches, b.matches).filter { $0 != $1 }.count
    }
    for (a, b) in zip(sw.mps, cpp.mps) {
        if a.id != b.id { s.hardErrors.append("map point order"); return s }
        if a.bad != b.bad { s.hardErrors.append("MP \(a.id) bad flag") }
        s.values += 3
        s.bitIdenticalValues += (0..<3).filter { bitsEqual(a.pos[$0], b.pos[$0]) }.count
        s.maxPoint = max(s.maxPoint, relDiff3(a.pos, b.pos))
        s.maxNormal = max(s.maxNormal, relDiff3(a.normal, b.normal))
        let dd = max(abs(Double(a.maxD) - Double(b.maxD)) / max(Double(abs(b.maxD)), 1e-12),
                     abs(Double(a.minD) - Double(b.minD)) / max(Double(abs(b.minD)), 1e-12))
        if dd > 1e-6 && debugDist {
            print("    MP \(a.id): maxD Swift \(a.maxD) C++ \(b.maxD); obs Swift \(a.obs.map { $0 >> 21 }) C++ \(b.obs.map { $0 >> 21 }); input ref KF \(d.mps.first { $0.id == a.id }!.refKF) obs \(d.mps.first { $0.id == a.id }!.obs.map { $0.0 })")
        }
        s.maxDist = max(s.maxDist, dd)
        if obsIdOrdered.contains(a.id) {
            s.nOrdered += 1
            s.maxNormalOrdered = max(s.maxNormalOrdered, relDiff3(a.normal, b.normal))
            s.maxDistOrdered = max(s.maxDistOrdered, dd)
        }
        if a.baGlobal != b.baGlobal { s.hardErrors.append("MP \(a.id) mnBAGlobalForKF") }
        if b.baGlobal != 0 {
            s.values += 3
            s.bitIdenticalValues += (0..<3).filter { bitsEqual(a.posGBA[$0], b.posGBA[$0]) }.count
            s.maxPoint = max(s.maxPoint, relDiff3(a.posGBA, b.posGBA))
        }
        s.obsTotal += b.obs.count
        let sa = Set(a.obs), sb = Set(b.obs)
        s.obsDiff += sa.symmetricDifference(sb).count
    }
    switch c.type {
    case .pose:
        s.values += 7; s.bitIdenticalValues += zip(sw.framePose.v, cpp.framePose.v).filter { bitsEqual($0, $1) }.count
        s.maxPose = max(s.maxPose, poseDiff(sw.framePose, cpp.framePose))
        let nd = zip(sw.outliers, cpp.outliers).filter { $0 != $1 }.count
        if nd != 0 || sw.outliers.count != cpp.outliers.count { s.hardErrors.append("\(nd) mvbOutlier flags differ") }
    case .lba:
        if sw.optKFs != cpp.optKFs || sw.fixedKFs != cpp.fixedKFs { s.hardErrors.append("msOptKFs / msFixedKFs differ") }
    case .sim3:
        if sw.sim3Matches != cpp.sim3Matches {
            let nd = zip(sw.sim3Matches, cpp.sim3Matches).filter { $0 != $1 }.count
            s.hardErrors.append("\(nd) vpMatches1 entries differ")
        }
        if sw.dbls.count == 8 && cpp.dbls.count == 8 {
            for i in 0..<8 {
                s.values += 1
                if sw.dbls[i].bitPattern == cpp.dbls[i].bitPattern { s.bitIdenticalValues += 1 }
            }
            let qa = Vector4d(sw.dbls[0], sw.dbls[1], sw.dbls[2], sw.dbls[3]), qb = Vector4d(cpp.dbls[0], cpp.dbls[1], cpp.dbls[2], cpp.dbls[3])
            let ta = Vector3d(sw.dbls[4], sw.dbls[5], sw.dbls[6]), tb = Vector3d(cpp.dbls[4], cpp.dbls[5], cpp.dbls[6])
            let d = max(simd_length(qa - qb), simd_length(ta - tb) / max(simd_length(tb), 1), abs(sw.dbls[7] - cpp.dbls[7]) / abs(cpp.dbls[7]))
            s.maxPose = max(s.maxPose, d)
        } else if sw.dbls.count != cpp.dbls.count {
            s.hardErrors.append("S12 missing")
        }
    default: break
    }
    return s
}

// MARK: - Main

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

let args = CommandLine.arguments
guard args.count >= 2 else { print("usage: ov_check <work folder>"); exit(2) }
let work = args[1]
let verbose = args.contains("-v")
let debugDist = args.contains("-dist")
/// -only <pose|lba|gba|merge|sim3>: run only the cases of that kind
let onlyType: CaseType? = args.firstIndex(of: "-only").flatMap { i in
    i + 1 < args.count ? ["pose": CaseType.pose, "lba": .lba, "gba": .gba, "merge": .merge, "sim3": .sim3][args[i + 1]] : nil
}
let dump = readMap(work + "/map.bin")
let cases = readCases(work + "/cases.bin")
/// map points whose C++ observations iterate in id order
let obsIdOrdered: Set<Int> = Set(dump.mps.filter { p in zip(p.obs, p.obs.dropFirst()).allSatisfy { $0.0 < $1.0 } }.map { $0.id })
print("ov_check: map with \(dump.kfs.count) keyframes, \(dump.mps.count) map points, \(cases.count) cases")
print("ov_check: C++ address order == id order: keyframes \(dump.kfAddrOrder), map points \(dump.mpAddrOrder), observations \(dump.obsAddrOrder) (\(obsIdOrdered.count) of \(dump.mps.count) map points iterate their observations in id order)")

struct Summary {
    var n = 0, pass = 0, bitIdenticalCases = 0
    var maxPose = 0.0, maxPoint = 0.0, maxNormal = 0.0, maxDist = 0.0, maxNormalOrdered = 0.0, maxDistOrdered = 0.0
    var obsTotal = 0, obsDiff = 0
}
var summaries: [CaseType: Summary] = [:]
var allPass = true

for (k, c) in cases.enumerated() {
    if let t = onlyType, t != c.type { continue }
    let cpp = readResult(work + "/res_\(k).bin", c.type)
    let sw = runSwift(dump, c)
    let s = compare(c, cpp, sw, dump)
    let tolValue: Double
    var ok = s.hardErrors.isEmpty
    switch c.type {
    case .pose, .sim3:
        tolValue = 1e-6
        if s.obsDiff != 0 || s.matchDiff != 0 { ok = false }
        if s.maxPose > tolValue || s.maxPoint > tolValue { ok = false }
    case .lba, .gba, .merge:
        tolValue = 1e-4
        if s.maxPose > tolValue || s.maxPoint > tolValue { ok = false }
        if s.obsTotal > 0 && Double(s.obsDiff) > 0.01 * Double(s.obsTotal) { ok = false }
        if s.matchTotal > 0 && Double(s.matchDiff) > 0.01 * Double(s.matchTotal) { ok = false }
    }
    if s.maxNormalOrdered > tolValue || s.maxDistOrdered > tolValue { ok = false }
    let bitAll = s.bitIdenticalValues == s.values && s.obsDiff == 0 && s.matchDiff == 0 && s.hardErrors.isEmpty
    var sum = summaries[c.type] ?? Summary()
    sum.n += 1; if ok { sum.pass += 1 }; if bitAll { sum.bitIdenticalCases += 1 }
    sum.maxPose = max(sum.maxPose, s.maxPose); sum.maxPoint = max(sum.maxPoint, s.maxPoint); sum.maxNormal = max(sum.maxNormal, s.maxNormal)
    sum.maxDist = max(sum.maxDist, s.maxDist); sum.maxNormalOrdered = max(sum.maxNormalOrdered, s.maxNormalOrdered)
    sum.maxDistOrdered = max(sum.maxDistOrdered, s.maxDistOrdered)
    sum.obsTotal += s.obsTotal; sum.obsDiff += s.obsDiff
    summaries[c.type] = sum
    if !ok { allPass = false }
    if verbose || !ok || !bitAll {
        var desc = "\(c.type)"
        switch c.type {
        case .pose: desc += " kf \(c.kf)"
        case .lba: desc += " kf \(c.kf)\(c.stop ? " stop" : "")\(c.inertial ? " inertial map" : "")"
        case .gba: desc += " it \(c.nIter) loopKF \(c.nLoopKF) robust \(c.robust)\(c.stop ? " stop" : "")"
        case .merge: desc += " main \(c.kf) adj \(c.adj) fix \(c.fix)\(c.stop ? " stop" : "")"
        case .sim3: desc += " kf \(c.kf)-\(c.kf2) s \(c.knownS) fixScale \(c.fixScale) allPoints \(c.allPoints)"
        }
        print(String(format: "case %3d %@: %@ ints C++ %@ Swift %@; C++ moved pose %.3g point %.3g; bit-identical %d/%d; max diff pose %.3g point %.3g normal %.3g (id-ordered obs %.3g) dist %.3g (%.3g); obs diff %d/%d; matches diff %d/%d",
                     k, ok ? "ok  " : "FAIL", desc, "\(cpp.ints)", "\(sw.ints)", s.movedPose, s.movedPoint, s.bitIdenticalValues, s.values, s.maxPose, s.maxPoint,
                     s.maxNormal, s.maxNormalOrdered, s.maxDist, s.maxDistOrdered, s.obsDiff, s.obsTotal, s.matchDiff, s.matchTotal))
        for e in s.hardErrors { print("    \(e)") }
        if c.type == .sim3 {
            print(String(format: "    S12 scale C++ %.17g Swift %.17g (known %.17g)", cpp.dbls.count == 8 ? cpp.dbls[7] : .nan,
                         sw.dbls.count == 8 ? sw.dbls[7] : .nan, c.knownS))
        }
    }
}

print("")
for t in [CaseType.pose, .sim3, .lba, .merge, .gba] {
    guard let s = summaries[t] else { continue }
    print(String(format: "%-6@ cases %3d pass %3d bit-identical %3d; max diff pose %.3g, point %.3g; normal %.3g, min/max dist %.3g "
                 + "(map points with id-ordered C++ observations: %.3g, %.3g); observations differing %d of %d",
                 "\(t)", s.n, s.pass, s.bitIdenticalCases, s.maxPose, s.maxPoint, s.maxNormal, s.maxDist, s.maxNormalOrdered,
                 s.maxDistOrdered, s.obsDiff, s.obsTotal))
}
if allPass {
    print("OPTIMIZER-VISUAL CHECK PASSED")
    exit(0)
} else {
    print("OPTIMIZER-VISUAL CHECK FAILED")
    exit(1)
}
