//
//  main.swift (scripts/oss_check/optimizer-inertial)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "optimizer-inertial"
//  (OptimizerInertial.swift).
//
//  The Swift side of a dump-and-replay check against the ORIGINAL ORB-SLAM3 C++ (oracle.cpp). For each
//  test listed in <data>/tests.txt the oracle wrote <name>.in (the complete input of one Optimizer call,
//  taken from a live IMU_MONOCULAR run of the C++ on a real recording) and <name>.out (the complete state
//  after the C++ call and its returned values). This program
//    1. rebuilds Map, KeyFrames (poses as Sophus stores them, velocities, biases, IMU calibration,
//       preintegrations with all fields and measurement lists, keypoints, map point matches), MapPoints
//       (positions, observations, reference keyframe, track depth) and Frames (incl. the previous frame's
//       ConstraintPoseImu) with OrbSlamSwift from <name>.in,
//    2. reads the rebuilt state back and requires it to be bit-identical to <name>.in (so the replay
//       starts from exactly the C++ input),
//    3. makes the same call with OptimizerInertial.swift and compares the whole state with <name>.out.
//  Then it replays Optimizer::Marginalize on the oracle's seeded matrices (<data>/marg.bin).
//
//  What is compared and how exactly:
//    * structure, exactly: which observations LocalInertialBA / MergeInertialBA erase (observations of
//      every map point, its nObs, bad flags, reference keyframe, keyframe map point matches), the
//      mnBALocalForKF / mnBAFixedForKF / mnBAGlobalForKF marks, the corrPoses keys of MergeInertialBA, the
//      returned inlier count and every mvbOutlier flag of PoseInertialOptimization*;
//    * values, as the largest relative difference per vector, max_i |a_i - b_i| / max(max_i |b_i|, 1e-12),
//      over every keyframe / map point / frame, together with the share of bit-identical values:
//        - PoseInertialOptimizationLastKeyFrame / LastFrame: pose (quaternion, translation), velocity,
//          biases, ConstraintPoseImu Rwb, twb, vwb, bg, ba: 1e-6; ConstraintPoseImu H: 1e-6 (relative to
//          the largest |H_ij|);
//        - InertialOptimization: Rwg and scale 1e-6; bg, ba, keyframe velocities and biases 1e-4;
//        - LocalInertialBA, FullInertialBA, MergeInertialBA: keyframe poses, velocities, biases, the GBA
//          copies, map point positions (and their GBA copies), preintegration state: 1e-4; map point
//          normals and distances (UpdateNormalAndDepth of the new positions): 1e-4.
//      Why not bit-exact there: since the layer-2 integration the port's LinearSolverEigen is Eigen's
//      SimplicialLDLT bit for bit, and unary / binary edges are assembled in Eigen's order, but the
//      multi edges (EdgeInertial / EdgeInertialGS / EdgePriorPoseImu, dynamic-size Jacobians), the
//      products of the Schur complement and the EdgeInertial information (LAPACK 9x9 inverse) are
//      not (PORTING.md §3, §5); the 100-iteration FullInertialBA of the IMU initialisation amplifies
//      that rounding to about 1e-4 (fiba_viba1_a of iphone-lego1: 1.16e-4 before the integration,
//      1.25e-4 after, on the same dumps). The pose optimisations use
//      LinearSolverDense (the port's LDLT is Eigen's, bit for bit), but ConstraintPoseImu's
//      SelfAdjointEigenSolver<Matrix15d> is LAPACK dsyevd in the port (g2o-types unit), so H agrees to
//      rounding; everything else there is expected bit-identical and the share is printed.
//    * Marginalize: bit-identical required (Eigen's JacobiSVD<MatrixXd> is ported, the products follow
//      Eigen's GEMM).
//  The keyframe / map point iteration order of the C++ (pointer order) is made equal to the port's mnId
//  order by the oracle's allocator (see oracle.cpp and <data>/order.txt).
//
//  The rebuilt input includes the keyframes and map points outside the map that it still refers to
//  (culled keyframes in observations, erased map points in keyframes' mvpMapPoints), as the C++
//  optimisers read them. Per test it also prints what the C++ call changed (so a call that changes
//  nothing is visible) and, for FullInertialBA, how far the C++ result moves when one input value is
//  changed by one float ulp (<name>.sens). Diagnostics that never change the verdict:
//  OSS_SENSITIVITY=1 reruns every FullInertialBA / LocalInertialBA test on a fresh copy of its input
//  and prints the Swift-vs-Swift difference (expected bit-identical: the port is deterministic).
//
//  Build and run: build.sh <OrbSlamSwift folder> <outdir> run
//  (or check_swift <data folder> [test names]).
//  Pass: "OPTIMIZER-INERTIAL CHECK PASSED", exit 0.
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

// MARK: - reading

let MAGIC = 0x314e4f4956494f4f
let MARK_MAP = 1001, MARK_KF = 1002, MARK_MP = 1003, MARK_FR = 1004, MARK_PI = 1005, MARK_END = 1999

final class Reader {
    let data: [UInt8]
    var pos = 0
    let path: String
    init(_ path: String) {
        self.path = path
        guard let d = FileManager.default.contents(atPath: path) else { fatalError("cannot read \(path)") }
        data = [UInt8](d)
    }
    func i() -> Int {
        var v: Int64 = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: data[pos..<(pos + 8)]) }
        pos += 8
        return Int(v)
    }
    func s() -> Float {
        var v: Float = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: data[pos..<(pos + 4)]) }
        pos += 4
        return v
    }
    func d() -> Double {
        var v: Double = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: data[pos..<(pos + 8)]) }
        pos += 8
        return v
    }
    func str() -> String {
        let n = i()
        let s = String(decoding: data[pos..<(pos + n)], as: UTF8.self)
        pos += n
        return s
    }
    func fs(_ n: Int) -> [Float] { (0..<n).map { _ in s() } }
    func ds(_ n: Int) -> [Double] { (0..<n).map { _ in d() } }
    func expect(_ m: Int) { let v = i(); if v != m { fatalError("\(path): marker \(m) expected, \(v) found at \(pos - 8)") } }
}

// MARK: - plain states (the same on both sides)

struct PIState {
    var dT: Float = 0
    var C: [Float] = [], Info: [Float] = [], Nga: [Float] = [], NgaWalk: [Float] = []
    var b: [Float] = []
    var dR: [Float] = [], dV: [Float] = [], dP: [Float] = []
    var J: [[Float]] = []      // JRg, JVg, JVa, JPg, JPa
    var avgA: [Float] = [], avgW: [Float] = []
    var bu: [Float] = [], db: [Float] = []
    var meas: [[Float]] = []   // a, w, t
}

struct CamState { var id = -1; var type = 0; var params: [Float] = [] }
struct CalibState { var Tcb: [Float] = []; var Tbc: [Float] = []; var Cov: [Float] = []; var CovWalk: [Float] = []; var isSet = 0 }
struct Scales { var n = 0; var sf: Float = 0; var lsf: Float = 0; var f: [Float] = []; var s2: [Float] = []; var is2: [Float] = [] }

struct KFState {
    var id = 0, frameId = 0
    var ts: Double = 0
    var bImu = 0, bad = 0, hasVel = 0
    var pose: [Float] = [], vel: [Float] = [], bias: [Float] = []
    var calib = CalibState()
    var prev = -1, next = -1
    var pi: PIState?
    var baLocal = 0, baFixed = 0, baGlobal = 0
    var poseGBA: [Float] = [], velGBA: [Float] = [], biasGBA: [Float] = []
    var cam = CamState()
    var mbf: Float = 0, thDepth: Float = 0
    var N = 0
    var kx: [Float] = [], ky: [Float] = [], koct: [Int] = [], kur: [Float] = [], kmp: [Int] = []
    var scales = Scales()
    var inMap = 0
}

struct MPState {
    var id = 0, bad = 0
    var pos: [Float] = []
    var trackDepth: Float = 0
    var refKF = -1, nObs = 0
    var obs: [[Int]] = []
    var baLocal = 0, baGlobal = 0
    var posGBA: [Float] = [], normal: [Float] = []
    var minD: Float = 0, maxD: Float = 0
    var firstKF = 0
}

struct MapState {
    var id = 0, maxKFid = 0, initKFid = 0, imuInit = 0, ba1 = 0, ba2 = 0
    var kfs: [KFState] = []
    var mps: [MPState] = []
    var extraKFs: [KFState] = []   // keyframes outside the map that it refers to (culled ones)
    var extraMPs: [MPState] = []   // map points outside the map that its keyframes still list
}

struct CPIState { var Rwb: [Double] = [], twb: [Double] = [], vwb: [Double] = [], bg: [Double] = [], ba: [Double] = [], H: [Double] = [] }

struct FrameState {
    var id = 0
    var ts: Double = 0
    var pose: [Float] = [], hasPose = 0, vel: [Float] = [], hasVel = 0, bias: [Float] = []
    var calib = CalibState()
    var cam = CamState()
    var mbf: Float = 0
    var N = 0
    var kx: [Float] = [], ky: [Float] = [], koct: [Int] = [], kur: [Float] = [], kmp: [Int] = [], outl: [Int] = []
    var scales = Scales()
    var pi: PIState?, piFrame: PIState?
    var cpi: CPIState?
    var lastKF = -1
    var extra: [MPState] = []
}

struct TestFile {
    var test = ""
    var params: [Double] = []
    var map = MapState()
    var frames: [FrameState] = []
    var corr: [(Int, [Double])] = []
}

func readPI(_ r: Reader) -> PIState? {
    r.expect(MARK_PI)
    if r.i() == 0 { return nil }
    var p = PIState()
    p.dT = r.s(); p.C = r.fs(225); p.Info = r.fs(225); p.Nga = r.fs(6); p.NgaWalk = r.fs(6); p.b = r.fs(6)
    p.dR = r.fs(9); p.dV = r.fs(3); p.dP = r.fs(3)
    p.J = (0..<5).map { _ in r.fs(9) }
    p.avgA = r.fs(3); p.avgW = r.fs(3); p.bu = r.fs(6); p.db = r.fs(6)
    let n = r.i()
    p.meas = (0..<n).map { _ in r.fs(7) }
    return p
}
func readCam(_ r: Reader) -> CamState {
    var c = CamState()
    c.id = r.i()
    if c.id == -1 { return c }
    c.type = r.i()
    c.params = r.fs(r.i())
    return c
}
func readCalib(_ r: Reader) -> CalibState {
    CalibState(Tcb: r.fs(7), Tbc: r.fs(7), Cov: r.fs(6), CovWalk: r.fs(6), isSet: r.i())
}
func readScales(_ r: Reader) -> Scales {
    var s = Scales()
    s.n = r.i(); s.sf = r.s(); s.lsf = r.s()
    for _ in 0..<s.n { s.f.append(r.s()); s.s2.append(r.s()); s.is2.append(r.s()) }
    return s
}
func readKF(_ r: Reader) -> KFState {
    r.expect(MARK_KF)
    var k = KFState()
    k.id = r.i(); k.frameId = r.i(); k.ts = r.d()
    k.bImu = r.i(); k.bad = r.i(); k.hasVel = r.i()
    k.pose = r.fs(7); k.vel = r.fs(3); k.bias = r.fs(6); k.calib = readCalib(r)
    k.prev = r.i(); k.next = r.i()
    k.pi = readPI(r)
    k.baLocal = r.i(); k.baFixed = r.i(); k.baGlobal = r.i()
    k.poseGBA = r.fs(7); k.velGBA = r.fs(3); k.biasGBA = r.fs(6)
    k.cam = readCam(r); k.mbf = r.s(); k.thDepth = r.s()
    k.N = r.i()
    for _ in 0..<k.N { k.kx.append(r.s()); k.ky.append(r.s()); k.koct.append(r.i()); k.kur.append(r.s()); k.kmp.append(r.i()) }
    k.scales = readScales(r)
    k.inMap = r.i()
    return k
}
func readMP(_ r: Reader) -> MPState {
    r.expect(MARK_MP)
    var m = MPState()
    m.id = r.i(); m.bad = r.i(); m.pos = r.fs(3); m.trackDepth = r.s(); m.refKF = r.i(); m.nObs = r.i()
    let n = r.i()
    m.obs = (0..<n).map { _ in [r.i(), r.i(), r.i()] }
    m.baLocal = r.i(); m.baGlobal = r.i(); m.posGBA = r.fs(3); m.normal = r.fs(3); m.minD = r.s(); m.maxD = r.s()
    m.firstKF = r.i()
    return m
}
func readMap(_ r: Reader) -> MapState {
    r.expect(MARK_MAP)
    var m = MapState()
    m.id = r.i(); m.maxKFid = r.i(); m.initKFid = r.i(); m.imuInit = r.i(); m.ba1 = r.i(); m.ba2 = r.i()
    m.kfs = (0..<r.i()).map { _ in readKF(r) }
    m.mps = (0..<r.i()).map { _ in readMP(r) }
    m.extraKFs = (0..<r.i()).map { _ in readKF(r) }
    m.extraMPs = (0..<r.i()).map { _ in readMP(r) }
    return m
}
func readCPI(_ r: Reader) -> CPIState? {
    if r.i() == 0 { return nil }
    return CPIState(Rwb: r.ds(9), twb: r.ds(3), vwb: r.ds(3), bg: r.ds(3), ba: r.ds(3), H: r.ds(225))
}
func readFrame(_ r: Reader) -> FrameState {
    r.expect(MARK_FR)
    var f = FrameState()
    f.id = r.i(); f.ts = r.d()
    f.pose = r.fs(7); f.hasPose = r.i(); f.vel = r.fs(3); f.hasVel = r.i()
    f.bias = r.fs(6); f.calib = readCalib(r); f.cam = readCam(r); f.mbf = r.s()
    f.N = r.i()
    for _ in 0..<f.N {
        f.kx.append(r.s()); f.ky.append(r.s()); f.koct.append(r.i()); f.kur.append(r.s()); f.kmp.append(r.i()); f.outl.append(r.i())
    }
    f.scales = readScales(r)
    f.pi = readPI(r); f.piFrame = readPI(r)
    f.cpi = readCPI(r)
    f.lastKF = r.i()
    f.extra = (0..<r.i()).map { _ in readMP(r) }
    return f
}
func readTest(_ path: String) -> TestFile {
    let r = Reader(path)
    r.expect(MAGIC)
    var t = TestFile()
    t.test = r.str()
    t.params = r.ds(r.i())
    t.map = readMap(r)
    t.frames = (0..<r.i()).map { _ in readFrame(r) }
    let next = r.i()
    if next != MARK_END {
        // MergeInertialBA's corrPoses
        for _ in 0..<next { t.corr.append((r.i(), r.ds(8))) }
        r.expect(MARK_END)
    }
    if r.pos != r.data.count { fatalError("\(path): \(r.data.count - r.pos) bytes left") }
    return t
}

// MARK: - building OrbSlamSwift objects

func se3f(_ v: [Float]) -> Sophus.SE3f {
    var T = Sophus.SE3f()
    T.so3_.q = Quaternionf(w: v[3], x: v[0], y: v[1], z: v[2])
    T.t = Vector3f(v[4], v[5], v[6])
    return T
}
func flat(_ T: Sophus.SE3f) -> [Float] { [T.so3_.q.x, T.so3_.q.y, T.so3_.q.z, T.so3_.q.w, T.t.x, T.t.y, T.t.z] }
func v3(_ v: [Float]) -> Vector3f { Vector3f(v[0], v[1], v[2]) }
func flat(_ v: Vector3f) -> [Float] { [v.x, v.y, v.z] }
func flat(_ v: Vector3d) -> [Double] { [v.x, v.y, v.z] }
func m3f(_ v: [Float]) -> Matrix3f {
    var m = Matrix3f()
    for c in 0..<3 { for r in 0..<3 { m[r: r, c: c] = v[c * 3 + r] } }
    return m
}
func flat(_ m: Matrix3f) -> [Float] { var o: [Float] = []; for c in 0..<3 { for r in 0..<3 { o.append(m[r: r, c: c]) } }; return o }
func m3d(_ v: [Double]) -> Matrix3d {
    var m = Matrix3d()
    for c in 0..<3 { for r in 0..<3 { m[r: r, c: c] = v[c * 3 + r] } }
    return m
}
func flat(_ m: Matrix3d) -> [Double] { var o: [Double] = []; for c in 0..<3 { for r in 0..<3 { o.append(m[r: r, c: c]) } }; return o }
func bias(_ v: [Float]) -> IMU.Bias { IMU.Bias(v[0], v[1], v[2], v[3], v[4], v[5]) }
func flat(_ b: IMU.Bias) -> [Float] { [b.bax, b.bay, b.baz, b.bwx, b.bwy, b.bwz] }
func calib(_ c: CalibState) -> IMU.Calib {
    var k = IMU.Calib()
    k.mTcb = se3f(c.Tcb); k.mTbc = se3f(c.Tbc); k.Cov = c.Cov; k.CovWalk = c.CovWalk; k.mbIsSet = c.isSet != 0
    return k
}
func calibState(_ c: IMU.Calib) -> CalibState {
    CalibState(Tcb: flat(c.mTcb), Tbc: flat(c.mTbc), Cov: c.Cov, CovWalk: c.CovWalk, isSet: c.mbIsSet ? 1 : 0)
}
func preint(_ p: PIState) -> IMU.Preintegrated {
    let o = IMU.Preintegrated()
    o.dT = p.dT
    o.C.data = p.C; o.Info.data = p.Info; o.Nga = p.Nga; o.NgaWalk = p.NgaWalk
    o.b = bias(p.b)
    o.dR = m3f(p.dR); o.dV = v3(p.dV); o.dP = v3(p.dP)
    o.JRg = m3f(p.J[0]); o.JVg = m3f(p.J[1]); o.JVa = m3f(p.J[2]); o.JPg = m3f(p.J[3]); o.JPa = m3f(p.J[4])
    o.avgA = v3(p.avgA); o.avgW = v3(p.avgW)
    o.bu = bias(p.bu); o.db = p.db
    o.mvMeasurements = p.meas.map { IMU.Integrable(a: Vector3f($0[0], $0[1], $0[2]), w: Vector3f($0[3], $0[4], $0[5]), t: $0[6]) }
    return o
}
func piState(_ o: IMU.Preintegrated?) -> PIState? {
    guard let o = o else { return nil }
    var p = PIState()
    p.dT = o.dT; p.C = o.C.data; p.Info = o.Info.data; p.Nga = o.Nga; p.NgaWalk = o.NgaWalk; p.b = flat(o.b)
    p.dR = flat(o.dR); p.dV = flat(o.dV); p.dP = flat(o.dP)
    p.J = [flat(o.JRg), flat(o.JVg), flat(o.JVa), flat(o.JPg), flat(o.JPa)]
    p.avgA = flat(o.avgA); p.avgW = flat(o.avgW); p.bu = flat(o.bu); p.db = o.db
    p.meas = o.mvMeasurements.map { [$0.a.x, $0.a.y, $0.a.z, $0.w.x, $0.w.y, $0.w.z, $0.t] }
    return p
}
func camState(_ c: GeometricCamera?) -> CamState {
    guard let c = c else { return CamState() }
    return CamState(id: c.mnId, type: 0, params: c.mvParameters)
}

final class World {
    var map = Map()
    var kf: [Int: KeyFrame] = [:]
    var mp: [Int: MapPoint] = [:]
    var cams: [Int: GeometricCamera] = [:]
    var frames: [Frame] = []
    var missing = 0

    func camera(_ c: CamState) -> GeometricCamera? {
        if c.id == -1 { return nil }
        if let k = cams[c.id] { return k }
        precondition(c.type == 0, "only Pinhole")
        let p = Pinhole(c.params)
        p.mnId = c.id
        cams[c.id] = p
        return p
    }
    func makeMP(_ s: MPState) -> MapPoint {
        let anyKF = kf[s.refKF] ?? kf.values.first!
        let p = MapPoint(v3(s.pos), anyKF, map)
        p.mnId = s.id; p.mbBad = s.bad != 0
        p.mWorldPos = v3(s.pos); p.mTrackDepth = s.trackDepth
        p.mpRefKF = s.refKF >= 0 ? kf[s.refKF] : nil
        p.nObs = s.nObs
        p.mnBALocalForKF = s.baLocal; p.mnBAGlobalForKF = s.baGlobal; p.mPosGBA = v3(s.posGBA)
        p.mNormalVector = v3(s.normal); p.mfMinDistance = s.minD; p.mfMaxDistance = s.maxD; p.mnFirstKFid = s.firstKF
        return p
    }
    func linkMP(_ p: MapPoint, _ s: MPState) {
        for o in s.obs {
            guard let k = kf[o[0]] else { missing += 1; continue }
            p.mObservations[k] = (o[1], o[2])
        }
    }

    init(_ t: TestFile) {
        let ms = t.map
        map.mnId = ms.id
        map.mnMaxKFid = ms.maxKFid; map.mnInitKFid = ms.initKFid
        map.mbImuInitialized = ms.imuInit != 0; map.mbIMU_BA1 = ms.ba1 != 0; map.mbIMU_BA2 = ms.ba2 != 0
        if let c0 = ms.kfs.first?.cam, c0.id != -1 {
            Frame.fx = c0.params[0]; Frame.fy = c0.params[1]; Frame.cx = c0.params[2]; Frame.cy = c0.params[3]
            Frame.invfx = 1 / Frame.fx; Frame.invfy = 1 / Frame.fy
        }
        // keyframes (those of the map, then the ones outside it that the map refers to)
        let inMapIds = Set(ms.kfs.map { $0.id })
        for s in ms.kfs + ms.extraKFs {
            let F = Frame()
            F.mnId = s.frameId; F.mTimeStamp = s.ts
            F.N = s.N
            let kps = (0..<s.N).map { ORBKeyPoint(x: s.kx[$0], y: s.ky[$0], angle: 0, octave: s.koct[$0], response: 0, size: 0) }
            F.mvKeys = kps; F.mvKeysUn = kps
            F.mvuRight = s.kur; F.mvDepth = [Float](repeating: -1, count: s.N)
            F.mvpMapPoints = [MapPoint?](repeating: nil, count: s.N)
            F.mvbOutlier = [Bool](repeating: false, count: s.N)
            F.mnScaleLevels = s.scales.n; F.mfScaleFactor = s.scales.sf; F.mfLogScaleFactor = s.scales.lsf
            F.mvScaleFactors = s.scales.f; F.mvLevelSigma2 = s.scales.s2; F.mvInvLevelSigma2 = s.scales.is2
            F.mvInvScaleFactors = s.scales.f.map { 1 / $0 }
            F.mpCamera = camera(s.cam)
            F.mbf = s.mbf; F.mThDepth = s.thDepth
            F.mImuCalib = calib(s.calib)
            F.mImuBias = bias(s.bias)
            F.SetPose(se3f(s.pose))
            KeyFrame.nNextId = s.id
            let k = KeyFrame(F, map, nil)
            k.mnId = s.id
            k.bImu = s.bImu != 0; k.mbBad = s.bad != 0
            k.mVw = v3(s.vel); k.mbHasVelocity = s.hasVel != 0
            k.mImuBias = bias(s.bias)
            k.mpImuPreintegrated = s.pi.map(preint)
            k.mnBALocalForKF = s.baLocal; k.mnBAFixedForKF = s.baFixed; k.mnBAGlobalForKF = s.baGlobal
            k.mTcwGBA = se3f(s.poseGBA); k.mVwbGBA = v3(s.velGBA); k.mBiasGBA = bias(s.biasGBA)
            k.mpMap = s.inMap != 0 ? map : nil
            kf[s.id] = k
            if inMapIds.contains(s.id) { _ = map.mspKeyFrames.insert(k) }
        }
        if let first = ms.kfs.first { map.mpKFinitial = kf[first.id]; map.mpKFlowerID = kf[first.id] }
        for s in ms.kfs + ms.extraKFs {
            let k = kf[s.id]!
            k.mPrevKF = s.prev >= 0 ? kf[s.prev] : nil
            k.mNextKF = s.next >= 0 ? kf[s.next] : nil
            if inMapIds.contains(s.id) && ((s.prev >= 0 && k.mPrevKF == nil) || (s.next >= 0 && k.mNextKF == nil)) { missing += 1 }
        }
        // map points
        for s in ms.mps {
            let p = makeMP(s)
            mp[s.id] = p
            _ = map.mspMapPoints.insert(p)
        }
        for s in ms.extraMPs where mp[s.id] == nil { mp[s.id] = makeMP(s) }
        for f in t.frames { for s in f.extra where mp[s.id] == nil { mp[s.id] = makeMP(s) } }
        for s in ms.mps + ms.extraMPs { linkMP(mp[s.id]!, s) }
        for f in t.frames { for s in f.extra { linkMP(mp[s.id]!, s) } }
        for s in ms.kfs + ms.extraKFs {
            let k = kf[s.id]!
            let counts = inMapIds.contains(s.id)
            k.mvpMapPoints = s.kmp.map { id -> MapPoint? in
                if id < 0 { return nil }
                if let p = mp[id] { return p }
                // a culled keyframe may still list map points that are gone; they are not read
                if counts { self.missing += 1 }
                return nil
            }
        }
        // frames: frames[0] is the frame optimised, frames[1] its previous frame
        for s in t.frames {
            let F = Frame()
            F.mnId = s.id; F.mTimeStamp = s.ts
            F.N = s.N
            let kps = (0..<s.N).map { ORBKeyPoint(x: s.kx[$0], y: s.ky[$0], angle: 0, octave: s.koct[$0], response: 0, size: 0) }
            F.mvKeys = kps; F.mvKeysUn = kps
            F.mvuRight = s.kur; F.mvDepth = [Float](repeating: -1, count: s.N)
            F.mvpMapPoints = s.kmp.map { id -> MapPoint? in
                if id < 0 { return nil }
                if let p = mp[id] { return p }
                self.missing += 1
                return nil
            }
            F.mvbOutlier = s.outl.map { $0 != 0 }
            F.mnScaleLevels = s.scales.n; F.mfScaleFactor = s.scales.sf; F.mfLogScaleFactor = s.scales.lsf
            F.mvScaleFactors = s.scales.f; F.mvLevelSigma2 = s.scales.s2; F.mvInvLevelSigma2 = s.scales.is2
            F.mpCamera = camera(s.cam); F.mbf = s.mbf
            F.mImuCalib = calib(s.calib)
            F.mImuBias = bias(s.bias)
            if s.hasPose != 0 { F.SetPose(se3f(s.pose)) } else { F.mTcw = se3f(s.pose) }
            F.mVw = v3(s.vel); F.mbHasVelocity = s.hasVel != 0
            F.mpImuPreintegrated = s.pi.map(preint)
            F.mpImuPreintegratedFrame = s.piFrame.map(preint)
            if let c = s.cpi {
                var H = MatrixXd(15, 15); H.data = c.H
                let cpi = ConstraintPoseImu(m3d(c.Rwb), Vector3d(c.twb[0], c.twb[1], c.twb[2]), Vector3d(c.vwb[0], c.vwb[1], c.vwb[2]),
                                            Vector3d(c.bg[0], c.bg[1], c.bg[2]), Vector3d(c.ba[0], c.ba[1], c.ba[2]), H)
                cpi.H = H  // the dumped H is already the eigenvalue-clamped one
                F.mpcpi = cpi
            }
            F.mpLastKeyFrame = s.lastKF >= 0 ? kf[s.lastKF] : nil
            if s.lastKF >= 0 && F.mpLastKeyFrame == nil { missing += 1 }
            frames.append(F)
        }
        if frames.count >= 2 { frames[0].mpPrevFrame = frames[1] }
    }

    // The state as the oracle writes it, read from the OrbSlamSwift objects.
    func mapState() -> MapState {
        var m = MapState()
        let allKFs = map.GetAllKeyFrames()
        var extra = RefSet<KeyFrame>()
        func add(_ k: KeyFrame?) { if let k = k, !map.mspKeyFrames.contains(k) { _ = extra.insert(k) } }
        for k in allKFs { add(k.mPrevKF); add(k.mNextKF) }
        for p in map.GetAllMapPoints() { add(p.mpRefKF); for o in p.mObservations { add(o.key) } }
        m.id = map.mnId; m.maxKFid = map.GetMaxKFid(); m.initKFid = map.GetInitKFid()
        m.imuInit = map.isImuInitialized() ? 1 : 0; m.ba1 = map.mbIMU_BA1 ? 1 : 0; m.ba2 = map.mbIMU_BA2 ? 1 : 0
        for (n, k) in (allKFs + extra.array).enumerated() {
            var s = KFState()
            s.id = k.mnId; s.frameId = k.mnFrameId; s.ts = k.mTimeStamp
            s.bImu = k.bImu ? 1 : 0; s.bad = k.mbBad ? 1 : 0; s.hasVel = k.mbHasVelocity ? 1 : 0
            s.pose = flat(k.mTcw); s.vel = flat(k.mVw); s.bias = flat(k.mImuBias); s.calib = calibState(k.mImuCalib)
            s.prev = k.mPrevKF?.mnId ?? -1; s.next = k.mNextKF?.mnId ?? -1
            s.pi = piState(k.mpImuPreintegrated)
            s.baLocal = k.mnBALocalForKF; s.baFixed = k.mnBAFixedForKF; s.baGlobal = k.mnBAGlobalForKF
            s.poseGBA = flat(k.mTcwGBA); s.velGBA = flat(k.mVwbGBA); s.biasGBA = flat(k.mBiasGBA)
            s.cam = camState(k.mpCamera); s.mbf = k.mbf; s.thDepth = k.mThDepth
            s.N = k.N
            for i in 0..<k.N {
                s.kx.append(k.mvKeysUn[i].x); s.ky.append(k.mvKeysUn[i].y); s.koct.append(k.mvKeysUn[i].octave)
                s.kur.append(k.mvuRight[i]); s.kmp.append(k.mvpMapPoints[i]?.mnId ?? -1)
            }
            s.scales = Scales(n: k.mnScaleLevels, sf: k.mfScaleFactor, lsf: k.mfLogScaleFactor, f: k.mvScaleFactors,
                              s2: k.mvLevelSigma2, is2: k.mvInvLevelSigma2)
            s.inMap = k.mpMap === map ? 1 : 0
            if n < allKFs.count { m.kfs.append(s) } else { m.extraKFs.append(s) }
        }
        for p in map.GetAllMapPoints() { m.mps.append(mpState(p)) }
        var extraMP = RefSet<MapPoint>()
        for k in allKFs { for p in k.mvpMapPoints { if let p = p, !map.mspMapPoints.contains(p) { _ = extraMP.insert(p) } } }
        for p in extraMP.array { m.extraMPs.append(mpState(p)) }
        return m
    }
    func mpState(_ p: MapPoint) -> MPState {
        var s = MPState()
        s.id = p.mnId; s.bad = p.mbBad ? 1 : 0; s.pos = flat(p.mWorldPos); s.trackDepth = p.mTrackDepth
        s.refKF = p.mpRefKF?.mnId ?? -1; s.nObs = p.nObs
        for o in p.mObservations { s.obs.append([o.key.mnId, o.value.0, o.value.1]) }
        s.baLocal = p.mnBALocalForKF; s.baGlobal = p.mnBAGlobalForKF; s.posGBA = flat(p.mPosGBA)
        s.normal = flat(p.mNormalVector); s.minD = p.mfMinDistance; s.maxD = p.mfMaxDistance; s.firstKF = p.mnFirstKFid
        return s
    }
    func frameState(_ F: Frame) -> FrameState {
        var s = FrameState()
        s.id = F.mnId; s.ts = F.mTimeStamp
        s.pose = flat(F.mTcw); s.hasPose = F.mbHasPose ? 1 : 0; s.vel = flat(F.mVw); s.hasVel = F.mbHasVelocity ? 1 : 0
        s.bias = flat(F.mImuBias); s.calib = calibState(F.mImuCalib); s.cam = camState(F.mpCamera); s.mbf = F.mbf
        s.N = F.N
        for i in 0..<F.N {
            s.kx.append(F.mvKeysUn[i].x); s.ky.append(F.mvKeysUn[i].y); s.koct.append(F.mvKeysUn[i].octave)
            s.kur.append(F.mvuRight[i]); s.kmp.append(F.mvpMapPoints[i]?.mnId ?? -1); s.outl.append(F.mvbOutlier[i] ? 1 : 0)
        }
        s.scales = Scales(n: F.mnScaleLevels, sf: F.mfScaleFactor, lsf: F.mfLogScaleFactor, f: F.mvScaleFactors,
                          s2: F.mvLevelSigma2, is2: F.mvInvLevelSigma2)
        s.pi = piState(F.mpImuPreintegrated); s.piFrame = piState(F.mpImuPreintegratedFrame)
        if let c = F.mpcpi {
            s.cpi = CPIState(Rwb: flat(c.Rwb), twb: flat(c.twb), vwb: flat(c.vwb), bg: flat(c.bg), ba: flat(c.ba), H: c.H.data)
        }
        s.lastKF = F.mpLastKeyFrame?.mnId ?? -1
        return s
    }
}

// MARK: - comparison

final class Cmp {
    struct Cat { var n = 0; var identical = 0; var maxRel = 0.0; var worst = ""; var tol = 0.0; var exact = false; var mismatches = 0 }
    var cats: [String: Cat] = [:]
    var order: [String] = []
    var notes: [String] = []

    private func cat(_ name: String, _ tol: Double, _ exact: Bool) -> Cat {
        if let c = cats[name] { return c }
        order.append(name)
        return Cat(n: 0, identical: 0, maxRel: 0, worst: "", tol: tol, exact: exact, mismatches: 0)
    }
    func ints(_ name: String, _ a: [Int], _ b: [Int], _ where_: String) {
        var c = cat(name, 0, true)
        c.n += 1
        if a == b { c.identical += 1 } else {
            c.mismatches += 1
            if c.worst.isEmpty { c.worst = "\(where_): swift \(a.prefix(12)) c++ \(b.prefix(12))" }
        }
        cats[name] = c
    }
    func vals<T: BinaryFloatingPoint>(_ name: String, _ a: [T], _ b: [T], _ tol: Double, _ where_: String) {
        var c = cat(name, tol, false)
        c.n += 1
        if a.count != b.count {
            c.mismatches += 1; c.worst = "\(where_): size \(a.count) vs \(b.count)"; cats[name] = c; return
        }
        var same = true
        var dmax = 0.0, bmax = 0.0
        for i in 0..<a.count {
            let x = Double(a[i]), y = Double(b[i])
            if !(x.bitPattern == y.bitPattern || (x.isNaN && y.isNaN)) { same = false }
            if x.isNaN != y.isNaN { dmax = .infinity }
            else if !x.isNaN { dmax = max(dmax, abs(x - y)) }
            if !y.isNaN { bmax = max(bmax, abs(y)) }
        }
        if same { c.identical += 1 }
        let rel = same ? 0 : dmax / max(bmax, 1e-12)
        if rel > c.maxRel || (rel.isNaN && !c.maxRel.isNaN) { c.maxRel = rel; c.worst = where_ }
        cats[name] = c
    }
    var passed: Bool {
        for n in order {
            let c = cats[n]!
            if c.exact { if c.mismatches > 0 { return false } }
            else if c.mismatches > 0 || !(c.maxRel <= c.tol) { return false }
        }
        return true
    }
    func report(_ indent: String) {
        for n in order {
            let c = cats[n]!
            if c.exact {
                print("\(indent)\(n.padding(toLength: 28, withPad: " ", startingAt: 0)) \(c.identical)/\(c.n) identical\(c.mismatches > 0 ? "  MISMATCH \(c.worst)" : "")")
            } else {
                let ok = c.mismatches == 0 && c.maxRel <= c.tol
                print("\(indent)\(n.padding(toLength: 28, withPad: " ", startingAt: 0)) \(c.identical)/\(c.n) bit-identical, max rel \(String(format: "%.2e", c.maxRel)) (tol \(String(format: "%.0e", c.tol)))\(ok ? "" : "  FAIL at \(c.worst)")")
            }
        }
        for n in notes { print("\(indent)note: \(n)") }
    }
}

/// Compares two map states (by id). tol: values; structure always exact. For the input self-check
/// every tolerance is 0.
func compareMaps(_ cmp: Cmp, _ a: MapState, _ b: MapState, _ tol: Double, _ prefix: String) {
    cmp.ints(prefix + "map header", [a.id, a.maxKFid, a.initKFid, a.imuInit, a.ba1, a.ba2], [b.id, b.maxKFid, b.initKFid, b.imuInit, b.ba1, b.ba2], "map")
    cmp.ints(prefix + "KF ids", a.kfs.map { $0.id }, b.kfs.map { $0.id }, "keyframes in the map")
    cmp.ints(prefix + "MP ids", a.mps.map { $0.id }, b.mps.map { $0.id }, "map points in the map")
    cmp.ints(prefix + "KF ids outside the map", a.extraKFs.map { $0.id }, b.extraKFs.map { $0.id }, "keyframes outside the map")
    let bk = Dictionary(uniqueKeysWithValues: (b.kfs + b.extraKFs).map { ($0.id, $0) })
    let aExtra = Set(a.extraKFs.map { $0.id })
    for x in a.kfs + a.extraKFs {
        guard let y = bk[x.id] else { continue }
        let w = "KF \(x.id)"
        cmp.ints(prefix + "KF flags/links/marks", [x.frameId, x.bImu, x.bad, x.hasVel, x.prev, x.next, x.baLocal, x.baFixed, x.baGlobal, x.inMap, x.N],
                 [y.frameId, y.bImu, y.bad, y.hasVel, y.prev, y.next, y.baLocal, y.baFixed, y.baGlobal, y.inMap, y.N], w)
        // (a culled keyframe may list map points that are gone: not rebuilt, not read)
        if !aExtra.contains(x.id) { cmp.ints(prefix + "KF map point matches", x.kmp, y.kmp, w) }
        cmp.vals(prefix + "KF pose q", Array(x.pose[0..<4]), Array(y.pose[0..<4]), tol, w)
        cmp.vals(prefix + "KF pose t", Array(x.pose[4..<7]), Array(y.pose[4..<7]), tol, w)
        cmp.vals(prefix + "KF velocity", x.vel, y.vel, tol, w)
        cmp.vals(prefix + "KF bias", x.bias, y.bias, tol, w)
        cmp.vals(prefix + "KF GBA pose", x.poseGBA, y.poseGBA, tol, w)
        cmp.vals(prefix + "KF GBA velocity", x.velGBA, y.velGBA, tol, w)
        cmp.vals(prefix + "KF GBA bias", x.biasGBA, y.biasGBA, tol, w)
        cmp.vals(prefix + "KF fixed data", [Float(x.ts)] + x.calib.Tcb + x.calib.Tbc + x.calib.Cov + x.calib.CovWalk + x.kx + x.ky + x.kur
                 + x.scales.f + x.scales.s2 + x.scales.is2 + x.cam.params + [x.mbf, x.thDepth],
                 [Float(y.ts)] + y.calib.Tcb + y.calib.Tbc + y.calib.Cov + y.calib.CovWalk + y.kx + y.ky + y.kur
                 + y.scales.f + y.scales.s2 + y.scales.is2 + y.cam.params + [y.mbf, y.thDepth], 0, w)
        cmp.ints(prefix + "KF fixed ints", x.koct + [x.calib.isSet, x.cam.id, x.scales.n], y.koct + [y.calib.isSet, y.cam.id, y.scales.n], w)
        comparePI(cmp, x.pi, y.pi, tol, prefix + "KF preint", w)
    }
    cmp.ints(prefix + "MP ids outside the map", a.extraMPs.map { $0.id }, b.extraMPs.map { $0.id }, "map points outside the map")
    let bm = Dictionary(uniqueKeysWithValues: (b.mps + b.extraMPs).map { ($0.id, $0) })
    for x in a.mps + a.extraMPs {
        guard let y = bm[x.id] else { continue }
        let w = "MP \(x.id)"
        cmp.ints(prefix + "MP flags/obs/ref", [x.bad, x.refKF, x.nObs, x.baLocal, x.baGlobal, x.firstKF] + x.obs.flatMap { $0 },
                 [y.bad, y.refKF, y.nObs, y.baLocal, y.baGlobal, y.firstKF] + y.obs.flatMap { $0 }, w)
        cmp.vals(prefix + "MP position", x.pos, y.pos, tol, w)
        cmp.vals(prefix + "MP GBA position", x.posGBA, y.posGBA, tol, w)
        cmp.vals(prefix + "MP normal/dist", x.normal + [x.minD, x.maxD], y.normal + [y.minD, y.maxD], tol, w)
        cmp.vals(prefix + "MP track depth", [x.trackDepth], [y.trackDepth], 0, w)
    }
}

func comparePI(_ cmp: Cmp, _ a: PIState?, _ b: PIState?, _ tol: Double, _ name: String, _ w: String) {
    cmp.ints(name + " present", [a == nil ? 0 : 1], [b == nil ? 0 : 1], w)
    guard let x = a, let y = b else { return }
    cmp.vals(name + " deltas/J", [x.dT] + x.dR + x.dV + x.dP + x.J.flatMap { $0 } + x.avgA + x.avgW + x.b,
             [y.dT] + y.dR + y.dV + y.dP + y.J.flatMap { $0 } + y.avgA + y.avgW + y.b, tol, w)
    cmp.vals(name + " C/Info", x.C + x.Info, y.C + y.Info, tol, w)
    cmp.vals(name + " bu/db", x.bu + x.db, y.bu + y.db, tol, w)
    cmp.vals(name + " fixed", x.Nga + x.NgaWalk + x.meas.flatMap { $0 }, y.Nga + y.NgaWalk + y.meas.flatMap { $0 }, 0, w)
}

func compareFrames(_ cmp: Cmp, _ a: FrameState, _ b: FrameState, _ tol: Double, _ tolH: Double, _ prefix: String) {
    let w = "frame \(a.id)"
    cmp.ints(prefix + "frame flags", [a.id, a.hasPose, a.hasVel, a.N, a.lastKF, a.cpi == nil ? 0 : 1],
             [b.id, b.hasPose, b.hasVel, b.N, b.lastKF, b.cpi == nil ? 0 : 1], w)
    cmp.ints(prefix + "frame mvbOutlier", a.outl, b.outl, w)
    cmp.ints(prefix + "frame map points", a.kmp, b.kmp, w)
    cmp.vals(prefix + "frame pose q", Array(a.pose[0..<4]), Array(b.pose[0..<4]), tol, w)
    cmp.vals(prefix + "frame pose t", Array(a.pose[4..<7]), Array(b.pose[4..<7]), tol, w)
    cmp.vals(prefix + "frame velocity", a.vel, b.vel, tol, w)
    cmp.vals(prefix + "frame bias", a.bias, b.bias, tol, w)
    comparePI(cmp, a.pi, b.pi, 0, prefix + "frame preint", w)
    comparePI(cmp, a.piFrame, b.piFrame, 0, prefix + "frame preint (frame)", w)
    if let x = a.cpi, let y = b.cpi {
        cmp.vals(prefix + "cpi Rwb/twb/vwb/bg/ba", x.Rwb + x.twb + x.vwb + x.bg + x.ba, y.Rwb + y.twb + y.vwb + y.bg + y.ba, tol, w)
        cmp.vals(prefix + "cpi H", x.H, y.H, tolH, w)
    }
}

// MARK: - the tests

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

func v3d(_ p: [Double], _ i: Int) -> Vector3d { Vector3d(p[i], p[i + 1], p[i + 2]) }

/// Runs one test; returns pass.
func runTest(_ dir: String, _ name: String) -> Bool {
    let tin = readTest(dir + "/" + name + ".in")
    let tout = readTest(dir + "/" + name + ".out")
    let world = World(tin)
    // 1. the rebuilt input must be the C++ input, bit for bit
    let selfCmp = Cmp()
    compareMaps(selfCmp, world.mapState(), tin.map, 0, "")
    for (i, f) in world.frames.enumerated() { compareFrames(selfCmp, world.frameState(f), tin.frames[i], 0, 0, "") }
    if world.missing > 0 || !selfCmp.passed {
        print("\(name): the input could not be rebuilt exactly (missing references \(world.missing))")
        selfCmp.report("    ")
        return false
    }
    // 2. the call
    let p = tin.params
    let cmp = Cmp()
    let map = world.map
    var tolKF = 1e-4
    switch tin.test {
    case "io_init":
        var Rwg = m3d(Array(p[0..<9]))
        var scale = p[9]
        var bg = v3d(p, 10), ba = v3d(p, 13)
        var cov = MatrixXd(0, 0)
        Optimizer.InertialOptimization(map, &Rwg, &scale, &bg, &ba, p[16] != 0, &cov, p[17] != 0, p[18] != 0, Float(p[19]), Float(p[20]))
        let o = tout.params
        cmp.vals("Rwg", flat(Rwg), Array(o[0..<9]), 1e-6, "Rwg")
        cmp.vals("scale", [scale], [o[9]], 1e-6, "scale")
        cmp.vals("bg", flat(bg), Array(o[10..<13]), 1e-4, "bg")
        cmp.vals("ba", flat(ba), Array(o[13..<16]), 1e-4, "ba")
    case "fiba", "liba":
        callBA(world, tin)
    case "io_bgba":
        var bg = Vector3d(repeating: 0), ba = Vector3d(repeating: 0)
        Optimizer.InertialOptimization(map, &bg, &ba, Float(p[0]), Float(p[1]))
        let o = tout.params
        cmp.vals("bg", flat(bg), Array(o[0..<3]), 1e-4, "bg")
        cmp.vals("ba", flat(ba), Array(o[3..<6]), 1e-4, "ba")
    case "io_scale":
        var Rwg = m3d(Array(p[0..<9]))
        var scale = p[9]
        Optimizer.InertialOptimization(map, &Rwg, &scale)
        let o = tout.params
        cmp.vals("Rwg", flat(Rwg), Array(o[0..<9]), 1e-6, "Rwg")
        cmp.vals("scale", [scale], [o[9]], 1e-6, "scale")
    case "miba":
        var corr = LoopClosing.KeyFrameAndPose()
        Optimizer.MergeInertialBA(world.kf[Int(p[0])]!, world.kf[Int(p[1])]!, nil, map, &corr)
        cmp.ints("corrPoses keys", corr.keys.map { $0.mnId }, tout.corr.map { $0.0 }, "corrPoses")
        if corr.count == tout.corr.count {
            for (i, e) in corr.enumerated() {
                let S = e.value
                cmp.vals("corrPoses Sim3", [S.r.x, S.r.y, S.r.z, S.r.w, S.t.x, S.t.y, S.t.z, S.s], tout.corr[i].1, 1e-4, "KF \(e.key.mnId)")
            }
        }
    case "pio":
        tolKF = 1e-6
        let F = world.frames[0]
        let r = p[0] != 0 ? Optimizer.PoseInertialOptimizationLastFrame(F, p[1] != 0)
                          : Optimizer.PoseInertialOptimizationLastKeyFrame(F, p[1] != 0)
        cmp.ints("inliers", [r], [Int(tout.params[0])], "return value")
        compareFrames(cmp, world.frameState(F), tout.frames[0], 1e-6, 1e-6, "")
        compareFrames(cmp, world.frameState(world.frames[1]), tout.frames[1], 0, 0, "prev ")
    default:
        fatalError("unknown test \(tin.test)")
    }
    // 3. the whole map afterwards
    compareMaps(cmp, world.mapState(), tout.map, tolKF, "")
    let ok = cmp.passed
    print("\(name) [\(tin.test), \(tin.map.kfs.count) KFs, \(tin.map.mps.count) MPs]: \(ok ? "ok" : "FAIL")")
    // what the C++ call changed (so a test that changes nothing is visible)
    let chg = Cmp()
    compareMaps(chg, tin.map, tout.map, .infinity, "")
    for (i, f) in tin.frames.enumerated() where i < tout.frames.count { compareFrames(chg, f, tout.frames[i], .infinity, .infinity, "") }
    var changed: [String] = []
    for n in chg.order {
        let c = chg.cats[n]!
        if c.n - c.identical > 0 { changed.append("\(n) \(c.n - c.identical)/\(c.n)") }
    }
    print("    changed by the C++ call: " + (changed.isEmpty ? "nothing" : changed.joined(separator: ", ")))
    cmp.report("    ")
    if FileManager.default.fileExists(atPath: dir + "/" + name + ".sens") {
        // Diagnostic (does not change the verdict): the C++ after moving one input value by one float ulp
        // (oracle.cpp sensChild) against the C++ result. A problem that moves this much under a 1-ulp
        // input change cannot be reproduced closer than that by any solver that is not bit-identical.
        let sens = readTest(dir + "/" + name + ".sens")
        let c3 = Cmp()
        compareMaps(c3, sens.map, tout.map, .infinity, "")
        print("    -- C++ with a 1-ulp change of one input value vs C++ (not part of the verdict):")
        let keep = Set(["KF pose q", "KF pose t", "KF velocity", "KF GBA pose", "KF GBA velocity", "KF GBA bias", "MP position", "MP GBA position"])
        c3.order = c3.order.filter { keep.contains($0) }
        c3.report("       ")
    }
    if sensitivity && (tin.test == "fiba" || tin.test == "liba") {
        // Diagnostic (OSS_SENSITIVITY=1, does not change the verdict): the same call once more on a
        // fresh copy of the input, against the result above. LinearSolverEigen is a port of Eigen's
        // SimplicialLDLT (single-threaded, no Accelerate), so the two must be bit-identical.
        let w2 = World(tin)
        callBA(w2, tin)
        let c2 = Cmp()
        compareMaps(c2, w2.mapState(), world.mapState(), .infinity, "")
        print("    -- reproducibility: Swift run twice (not part of the verdict; expected bit-identical):")
        c2.report("       ")
    }
    return ok
}

let sensitivity = ProcessInfo.processInfo.environment["OSS_SENSITIVITY"] == "1"

/// FullInertialBA / LocalInertialBA with the test's parameters.
func callBA(_ world: World, _ tin: TestFile) {
    let p = tin.params
    if tin.test == "fiba" {
        Optimizer.FullInertialBA(world.map, Int(p[0]), p[1] != 0, Int(p[2]), nil, p[3] != 0, Float(p[4]), Float(p[5]))
    } else {
        var a = 0, b = 0, c = 0, d = 0
        Optimizer.LocalInertialBA(world.kf[Int(p[0])]!, nil, world.map, &a, &b, &c, &d, p[1] != 0, p[2] != 0)
    }
}

func runMarg(_ dir: String) -> Bool {
    let path = dir + "/marg.bin"
    guard FileManager.default.fileExists(atPath: path) else { print("marg: no marg.bin"); return false }
    let r = Reader(path)
    r.expect(MAGIC)
    let n = r.i()
    let cmp = Cmp()
    for k in 0..<n {
        let sz = r.i(), start = r.i(), end = r.i()
        var H = MatrixXd(sz, sz); H.data = r.ds(sz * sz)
        let R = r.ds(sz * sz)
        let S = Optimizer.Marginalize(H, start, end)
        cmp.vals("Marginalize \(sz)x\(sz) (\(start),\(end))", S.data, R, 0, "case \(k)")
    }
    r.expect(MARK_END)
    let ok = cmp.passed
    print("marg [\(n) matrices]: \(ok ? "ok" : "FAIL")")
    cmp.report("    ")
    return ok
}

// MARK: - main

let args = CommandLine.arguments
guard args.count >= 2 else { print("usage: check_swift <data folder> [test name ...]"); exit(2) }
let dir = args[1]
var names: [String]
if args.count > 2 { names = Array(args[2...]) } else {
    let list = (try? String(contentsOfFile: dir + "/tests.txt", encoding: .utf8)) ?? ""
    names = list.split(separator: "\n").map(String.init).filter { !$0.isEmpty }
}
if let order = try? String(contentsOfFile: dir + "/order.txt", encoding: .utf8) { print("C++ address order (oracle):\n" + order) }
var failed: [String] = []
for n in names where n != "marg" { if !runTest(dir, n) { failed.append(n) } }
if args.count <= 2 || names.contains("marg") { if !runMarg(dir) { failed.append("marg") } }
print("")
print("\(names.count - failed.count + (args.count <= 2 ? 1 : 0)) passed, \(failed.count) failed\(failed.isEmpty ? "" : ": " + failed.joined(separator: ", "))")
if failed.isEmpty {
    print("OPTIMIZER-INERTIAL CHECK PASSED")
    exit(0)
}
print("OPTIMIZER-INERTIAL CHECK FAILED")
exit(1)
