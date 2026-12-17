//
//  main.swift (scripts/oss_check/optimizer)  -> opt_check
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "optimizer" of the second
//  workflow: the stereo, RGB-D and two-camera branches of Optimizer.swift and OptimizerInertial.swift.
//
//  The Swift side of a dump-and-replay check against the ORIGINAL ORB-SLAM3 C++ (oracle.cpp). For each test
//  listed in <data>/tests.txt the oracle wrote <name>.in (the complete input of one Optimizer call, taken from
//  a live STEREO / IMU_STEREO / RGBD run of the C++ on EuRoC, TUM-VI or TUM RGB-D) and <name>.out (the complete
//  state after the C++ call and its returned values). This program
//    1. rebuilds Map, KeyFrames (raw poses, velocities, biases, IMU calibration, preintegrations, keypoints of
//       both cameras, uRight, depth, mbf, cameras incl. the second KannalaBrandt8 one, Tlr / Trl, map point
//       matches, covisibility), MapPoints (positions, observations with left and right index, reference
//       keyframe) and Frames with OrbSlamSwift from <name>.in, every object the map reaches (also bad ones);
//    2. reads the rebuilt state back and requires it to be bit-identical to <name>.in;
//    3. makes the same call with the port and compares the whole state with <name>.out.
//
//  What is compared: everything in the dump. Structure exactly (returned counts, inlier counts, every
//  mvbOutlier flag, which observations are erased, bad flags, map point matches, BA marks, msOptKFs /
//  msFixedKFs, the map change index, vpMatches1 of OptimizeSim3, the corrPoses keys of MergeInertialBA).
//  Values (keyframe poses, velocities, biases, GBA copies, preintegrations, map point positions, GBA
//  positions, normals, distances, frame poses, ConstraintPoseImu, S12, the Sim3 Hessian, Rwg, scale, bg, ba)
//  with the tolerance of the test kind, as the largest relative difference per vector
//  max_i |a_i - b_i| / max(max_i |b_i|, 1e-12), and the share of bit-identical vectors is printed:
//    0 (bit-identical) for every test kind. The C++ calls are deterministic (single-threaded g2o, no OpenMP) and
//    every operation of the port can be Eigen's: with the Schur complement products of g2o's BlockSolver::solve in
//    Eigen's evaluation order (measured by probe_schur.cpp next to this file; G2oOptimizer.swift of 4 Dec 2026 still
//    sums them left to right without FMA, a cross-unit issue of this workflow) all tests of all five modes came
//    out bit-identical on 4 Dec 2026, FullInertialBA included. With the port's current Schur products the double
//    results differ in the last bits; most tests still round to the same floats, a few (ill-conditioned map
//    points of merge / GBA tests, FullInertialBA) do not and fail here.
//    OSS_TOL=1 restores the earlier tolerance of FullInertialBA (fiba_*) and the InertialOptimization made in the
//    same child (io_init / io_viba*): max(1e-10, 10 x the C++'s own 1-ulp sensitivity of that very call
//    (<name>.sens: the same call after moving one input float by one ulp)); diagnostic only.
//  The C++ address order is the port's mnId order (oracle allocator, order.txt); tests whose map is not in
//  id order are reported.
//  Undefined behaviour of the C++ on two-camera (TUM-VI) maps, where the port has a documented deviation:
//    merge LocalBundleAdjustment, observation by the right camera only: the oracle pins the C++'s read of
//      mvpMapPoints[(size_t)-1] to NULL, so the C++ skips it as the port does (oracle.cpp pinLeadingNullMapPoints);
//    MergeInertialBA, the same observation: the oracle erases those observations before the input dump
//      (dropRightOnlyObservations), so neither side meets one;
//    OptimizeSim3 with a match at a right-camera index of KF1: the oracle makes none; here a port-only property
//      check per sim3 test of a two-camera map injects one and requires exactly the result without it (the port
//      leaves such a match out) and no trap.
//
//  Usage: [OSS_LOCKS=1] [OSS_OPTIONS=<options>] [OSS_LIST=1] [OSS_TOL=1] opt_check <data folder> [-v] [test name ...]
//         (build and run: build.sh, see there; OSS_LIST=1 prints every differing value vector)
//  Pass: "OPTIMIZER CHECK PASSED", exit 0.
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public License,
//  version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez
//  Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

// MARK: - reading

let MAGIC = 0x32534f5450494f4f
let MARK_MAP = 2001, MARK_KF = 2002, MARK_MP = 2003, MARK_FR = 2004, MARK_PI = 2005, MARK_END = 2999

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
    func fv() -> [Float] { fs(i()) }
    func expect(_ m: Int) { let v = i(); if v != m { fatalError("\(path): marker \(m) expected, \(v) found at \(pos - 8)") } }
}

// MARK: - plain states (the same on both sides)

struct PIState {
    var alias = 0          // id of the object (first appearance in the dump): shared objects have the same id
    var dT: Float = 0
    var C: [Float] = [], Info: [Float] = [], Nga: [Float] = [], NgaWalk: [Float] = []
    var b: [Float] = []
    var dR: [Float] = [], dV: [Float] = [], dP: [Float] = []
    var J: [[Float]] = []      // JRg, JVg, JVa, JPg, JPa
    var avgA: [Float] = [], avgW: [Float] = []
    var bu: [Float] = [], db: [Float] = []
    var meas: [[Float]] = []   // a, w, t
}
struct CamState { var id = -1; var type = 0; var params: [Float] = []; var precision: Float = 0 }
struct CalibState { var Tcb: [Float] = []; var Tbc: [Float] = []; var Cov: [Float] = []; var CovWalk: [Float] = []; var isSet = 0 }
struct Scales { var n = 0; var sf: Float = 0; var lsf: Float = 0; var f: [Float] = []; var s2: [Float] = []; var is2: [Float] = [] }
/// keypoints: x, y, angle, size, response per point (floats) and the octaves
struct KPs { var f: [Float] = []; var oct: [Int] = []; var count: Int { oct.count } }

struct KFState {
    var id = 0, frameId = 0
    var ts: Double = 0
    var bImu = 0, bad = 0, hasVel = 0
    var pose: [Float] = [], vel: [Float] = [], bias: [Float] = []
    var calib = CalibState()
    var prev = -1, next = -1
    var pi: PIState?
    var baLocal = 0, baFixed = 0, baGlobal = 0, baMerge = 0
    var poseGBA: [Float] = [], velGBA: [Float] = [], biasGBA: [Float] = []
    var cam = CamState(), cam2 = CamState()
    var consts: [Float] = []   // mbf, mb, mThDepth, fx, fy, cx, cy, invfx, invfy
    var N = 0, NLeft = 0, NRight = 0
    var keys = KPs(), keysUn = KPs(), keysRight = KPs()
    var uRight: [Float] = [], depth: [Float] = []
    var Tlr: [Float] = [], Trl: [Float] = []
    var kmp: [Int] = []
    var cov: [Int] = []        // ordered covisibles: id, weight, id, weight ...
    var conn: [Int] = []       // connected weights sorted by id: id, weight ...
    var scales = Scales()
    var inSet = 0, inMap = 0
}

struct MPState {
    var id = 0, bad = 0
    var pos: [Float] = []
    var trackDepth: Float = 0
    var refKF = -1, nObs = 0
    var obs: [[Int]] = []
    var baLocal = 0, baGlobal = 0, baMerge = 0
    var posGBA: [Float] = [], normal: [Float] = []
    var minD: Float = 0, maxD: Float = 0
    var firstKF = 0
    var inSet = 0, inMap = 0
}

struct MapState {
    var statics: [Float] = []
    var id = 0, maxKFid = 0, initKFid = 0, imuInit = 0, ba1 = 0, ba2 = 0, inertial = 0
    var kfInitial = -1, kfLower = -1
    var origins: [Int] = []
    var change = 0
    var optKFs: [Int] = [], fixedKFs: [Int] = []
    var kfs: [KFState] = []
    var mps: [MPState] = []
}

struct CPIState { var Rwb: [Double] = [], twb: [Double] = [], vwb: [Double] = [], bg: [Double] = [], ba: [Double] = [], H: [Double] = [] }

struct FrameState {
    var id = 0
    var ts: Double = 0
    var pose: [Float] = [], hasPose = 0, vel: [Float] = [], hasVel = 0, bias: [Float] = []
    var calib = CalibState()
    var cam = CamState(), cam2 = CamState()
    var consts: [Float] = []   // mbf, mb, mThDepth
    var N = 0, Nleft = 0, Nright = 0
    var keys = KPs(), keysUn = KPs(), keysRight = KPs()
    var uRight: [Float] = [], depth: [Float] = []
    var kmp: [Int] = [], outl: [Int] = []
    var Tlr: [Float] = [], Trl: [Float] = []
    var scales = Scales()
    var pi: PIState?, piFrame: PIState?
    var cpi: CPIState?
    var lastKF = -1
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
    p.alias = r.i()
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
    c.precision = r.s()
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
func readKPs(_ r: Reader) -> KPs {
    var k = KPs()
    let n = r.i()
    for _ in 0..<n { k.f.append(contentsOf: r.fs(5)); k.oct.append(r.i()) }
    return k
}
func readKF(_ r: Reader) -> KFState {
    r.expect(MARK_KF)
    var k = KFState()
    k.id = r.i(); k.frameId = r.i(); k.ts = r.d()
    k.bImu = r.i(); k.bad = r.i(); k.hasVel = r.i()
    k.pose = r.fs(7); k.vel = r.fs(3); k.bias = r.fs(6); k.calib = readCalib(r)
    k.prev = r.i(); k.next = r.i()
    k.pi = readPI(r)
    k.baLocal = r.i(); k.baFixed = r.i(); k.baGlobal = r.i(); k.baMerge = r.i()
    k.poseGBA = r.fs(7); k.velGBA = r.fs(3); k.biasGBA = r.fs(6)
    k.cam = readCam(r); k.cam2 = readCam(r)
    k.consts = r.fs(9)
    k.N = r.i(); k.NLeft = r.i(); k.NRight = r.i()
    k.keys = readKPs(r); k.keysUn = readKPs(r); k.keysRight = readKPs(r)
    k.uRight = r.fv(); k.depth = r.fv()
    k.Tlr = r.fs(7); k.Trl = r.fs(7)
    k.kmp = (0..<r.i()).map { _ in r.i() }
    k.cov = (0..<(2 * r.i())).map { _ in r.i() }
    k.conn = (0..<(2 * r.i())).map { _ in r.i() }
    k.scales = readScales(r)
    k.inSet = r.i(); k.inMap = r.i()
    return k
}
func readMP(_ r: Reader) -> MPState {
    r.expect(MARK_MP)
    var m = MPState()
    m.id = r.i(); m.bad = r.i(); m.pos = r.fs(3); m.trackDepth = r.s(); m.refKF = r.i(); m.nObs = r.i()
    let n = r.i()
    m.obs = (0..<n).map { _ in [r.i(), r.i(), r.i()] }
    m.baLocal = r.i(); m.baGlobal = r.i(); m.baMerge = r.i(); m.posGBA = r.fs(3); m.normal = r.fs(3); m.minD = r.s(); m.maxD = r.s()
    m.firstKF = r.i()
    m.inSet = r.i(); m.inMap = r.i()
    return m
}
func readMap(_ r: Reader) -> MapState {
    r.expect(MARK_MAP)
    var m = MapState()
    m.statics = r.fs(6)
    m.id = r.i(); m.maxKFid = r.i(); m.initKFid = r.i(); m.imuInit = r.i(); m.ba1 = r.i(); m.ba2 = r.i(); m.inertial = r.i()
    m.kfInitial = r.i(); m.kfLower = r.i()
    m.origins = (0..<r.i()).map { _ in r.i() }
    m.change = r.i()
    m.optKFs = (0..<r.i()).map { _ in r.i() }
    m.fixedKFs = (0..<r.i()).map { _ in r.i() }
    m.kfs = (0..<r.i()).map { _ in readKF(r) }
    m.mps = (0..<r.i()).map { _ in readMP(r) }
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
    f.bias = r.fs(6); f.calib = readCalib(r); f.cam = readCam(r); f.cam2 = readCam(r)
    f.consts = r.fs(3)
    f.N = r.i(); f.Nleft = r.i(); f.Nright = r.i()
    f.keys = readKPs(r); f.keysUn = readKPs(r); f.keysRight = readKPs(r)
    f.uRight = r.fv(); f.depth = r.fv()
    f.kmp = (0..<r.i()).map { _ in r.i() }
    f.outl = (0..<r.i()).map { _ in r.i() }
    f.Tlr = r.fs(7); f.Trl = r.fs(7)
    f.scales = readScales(r)
    f.pi = readPI(r); f.piFrame = readPI(r)
    f.cpi = readCPI(r)
    f.lastKF = r.i()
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
    for _ in 0..<next { t.corr.append((r.i(), r.ds(8))) }
    r.expect(MARK_END)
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
func piState(_ o: IMU.Preintegrated?, _ ids: inout [ObjectIdentifier: Int]) -> PIState? {
    guard let o = o else { return nil }
    var p = PIState()
    let oid = ObjectIdentifier(o)
    if let a = ids[oid] { p.alias = a } else { p.alias = ids.count; ids[oid] = p.alias }
    p.dT = o.dT; p.C = o.C.data; p.Info = o.Info.data; p.Nga = o.Nga; p.NgaWalk = o.NgaWalk; p.b = flat(o.b)
    p.dR = flat(o.dR); p.dV = flat(o.dV); p.dP = flat(o.dP)
    p.J = [flat(o.JRg), flat(o.JVg), flat(o.JVa), flat(o.JPg), flat(o.JPa)]
    p.avgA = flat(o.avgA); p.avgW = flat(o.avgW); p.bu = flat(o.bu); p.db = o.db
    p.meas = o.mvMeasurements.map { [$0.a.x, $0.a.y, $0.a.z, $0.w.x, $0.w.y, $0.w.z, $0.t] }
    return p
}
func camState(_ c: GeometricCamera?) -> CamState {
    guard let c = c else { return CamState() }
    if let kb = c as? KannalaBrandt8 { return CamState(id: c.mnId, type: 1, params: c.mvParameters, precision: kb.GetPrecision()) }
    return CamState(id: c.mnId, type: 0, params: c.mvParameters, precision: 0)
}
func kps(_ k: KPs) -> [ORBKeyPoint] {
    (0..<k.count).map { i in
        ORBKeyPoint(x: k.f[5 * i], y: k.f[5 * i + 1], angle: k.f[5 * i + 2], octave: k.oct[i], response: k.f[5 * i + 4], size: k.f[5 * i + 3])
    }
}
func kpState(_ v: [ORBKeyPoint]) -> KPs {
    var k = KPs()
    for p in v { k.f.append(contentsOf: [p.x, p.y, p.angle, p.size, p.response]); k.oct.append(p.octave) }
    return k
}

final class World {
    var map = Map()
    let otherMap = Map()
    var kf: [Int: KeyFrame] = [:]
    var mp: [Int: MapPoint] = [:]
    var kfOrder: [KeyFrame] = []
    var mpOrder: [MapPoint] = []
    var cams: [Int: GeometricCamera] = [:]
    var frames: [Frame] = []
    var missing = 0
    var piById: [Int: IMU.Preintegrated] = [:]
    /// ids of the preintegration objects while a state is read (mapState resets it, frameState continues it)
    var piIds: [ObjectIdentifier: Int] = [:]
    func sharedPreint(_ s: PIState?) -> IMU.Preintegrated? {
        guard let s = s else { return nil }
        if let o = piById[s.alias] { return o }
        let o = preint(s)
        piById[s.alias] = o
        return o
    }

    func camera(_ c: CamState) -> GeometricCamera? {
        if c.id == -1 { return nil }
        if let k = cams[c.id] { return k }
        let cam: GeometricCamera = c.type == 1 ? KannalaBrandt8(c.params, c.precision) : Pinhole(c.params)
        cam.mnId = c.id
        cams[c.id] = cam
        return cam
    }
    func setScales(_ F: Frame, _ s: Scales) {
        F.mnScaleLevels = s.n; F.mfScaleFactor = s.sf; F.mfLogScaleFactor = s.lsf
        F.mvScaleFactors = s.f; F.mvLevelSigma2 = s.s2; F.mvInvLevelSigma2 = s.is2
        F.mvInvScaleFactors = s.f.map { 1 / $0 }
    }
    func link(_ id: Int) -> MapPoint? {
        if id < 0 { return nil }
        if let p = mp[id] { return p }
        missing += 1
        return nil
    }
    func linkKF(_ id: Int) -> KeyFrame? {
        if id < 0 { return nil }
        if let k = kf[id] { return k }
        missing += 1
        return nil
    }

    init(_ t: TestFile) {
        let ms = t.map
        Frame.fx = ms.statics[0]; Frame.fy = ms.statics[1]; Frame.cx = ms.statics[2]; Frame.cy = ms.statics[3]
        Frame.invfx = ms.statics[4]; Frame.invfy = ms.statics[5]
        map.mnId = ms.id
        map.mnMaxKFid = ms.maxKFid; map.mnInitKFid = ms.initKFid
        map.mbImuInitialized = ms.imuInit != 0; map.mbIMU_BA1 = ms.ba1 != 0; map.mbIMU_BA2 = ms.ba2 != 0
        map.mbIsInertial = ms.inertial != 0
        map.mnMapChange = ms.change
        for v in ms.optKFs { _ = map.msOptKFs.insert(v) }
        for v in ms.fixedKFs { _ = map.msFixedKFs.insert(v) }
        otherMap.mnId = ms.id + 1000
        // keyframes, in mnId order
        for s in ms.kfs {
            let F = Frame()
            F.mnId = s.frameId; F.mTimeStamp = s.ts
            F.N = s.N; F.Nleft = s.NLeft; F.Nright = s.NRight
            F.mvKeys = kps(s.keys); F.mvKeysUn = kps(s.keysUn); F.mvKeysRight = kps(s.keysRight)
            F.mvuRight = s.uRight; F.mvDepth = s.depth
            F.mvpMapPoints = [MapPoint?](repeating: nil, count: s.kmp.count)
            F.mvbOutlier = [Bool](repeating: false, count: s.kmp.count)
            setScales(F, s.scales)
            F.mpCamera = camera(s.cam); F.mpCamera2 = camera(s.cam2)
            F.mbf = s.consts[0]; F.mb = s.consts[1]; F.mThDepth = s.consts[2]
            F.mTlr = se3f(s.Tlr); F.mTrl = se3f(s.Trl)
            if s.NLeft != -1 { F.mGridRight = [[Int]](repeating: [], count: FRAME_GRID_COLS * FRAME_GRID_ROWS) }
            F.mImuCalib = calib(s.calib)
            F.mImuBias = bias(s.bias)
            F.SetPose(se3f(s.pose))
            KeyFrame.nNextId = s.id
            let k = KeyFrame(F, map, nil)
            k.mnId = s.id
            k.bImu = s.bImu != 0; k.mbBad = s.bad != 0
            k.mVw = v3(s.vel); k.mbHasVelocity = s.hasVel != 0
            k.mImuBias = bias(s.bias)
            k.mpImuPreintegrated = sharedPreint(s.pi)
            k.mnBALocalForKF = s.baLocal; k.mnBAFixedForKF = s.baFixed; k.mnBAGlobalForKF = s.baGlobal; k.mnBALocalForMerge = s.baMerge
            k.mTcwGBA = se3f(s.poseGBA); k.mVwbGBA = v3(s.velGBA); k.mBiasGBA = bias(s.biasGBA)
            k.mpMap = s.inMap != 0 ? map : otherMap
            kf[s.id] = k
            kfOrder.append(k)
            if s.inSet != 0 { _ = map.mspKeyFrames.insert(k) }
        }
        map.mpKFinitial = ms.kfInitial >= 0 ? linkKF(ms.kfInitial) : nil
        map.mpKFlowerID = ms.kfLower >= 0 ? linkKF(ms.kfLower) : nil
        map.mvpKeyFrameOrigins = ms.origins.compactMap { linkKF($0) }
        // map points
        for s in ms.mps {
            let p = MapPoint(restoringId: s.id)
            p.mbBad = s.bad != 0
            p.mWorldPos = v3(s.pos); p.mTrackDepth = s.trackDepth
            p.nObs = s.nObs
            p.mnBALocalForKF = s.baLocal; p.mnBAGlobalForKF = s.baGlobal; p.mnBALocalForMerge = s.baMerge; p.mPosGBA = v3(s.posGBA)
            p.mNormalVector = v3(s.normal); p.mfMinDistance = s.minD; p.mfMaxDistance = s.maxD; p.mnFirstKFid = s.firstKF
            p.mpMap = s.inMap != 0 ? map : otherMap
            mp[s.id] = p
            mpOrder.append(p)
            if s.inSet != 0 { _ = map.mspMapPoints.insert(p) }
        }
        for s in ms.mps {
            let p = mp[s.id]!
            p.mpRefKF = linkKF(s.refKF)
            for o in s.obs { if let k = linkKF(o[0]) { p.mObservations[k] = (o[1], o[2]) } }
        }
        for s in ms.kfs {
            let k = kf[s.id]!
            k.mPrevKF = linkKF(s.prev)
            k.mNextKF = linkKF(s.next)
            k.mvpMapPoints = s.kmp.map { link($0) }
            var ordered: [KeyFrame] = [], weights: [Int] = []
            for j in stride(from: 0, to: s.cov.count, by: 2) { if let c = linkKF(s.cov[j]) { ordered.append(c); weights.append(s.cov[j + 1]) } }
            k.mvpOrderedConnectedKeyFrames = ordered
            k.mvOrderedWeights = weights
            for j in stride(from: 0, to: s.conn.count, by: 2) { if let c = linkKF(s.conn[j]) { k.mConnectedKeyFrameWeights[c] = s.conn[j + 1] } }
        }
        // frames: frames[0] is the frame optimised, frames[1] its previous frame
        for s in t.frames {
            let F = Frame()
            F.mnId = s.id; F.mTimeStamp = s.ts
            F.N = s.N; F.Nleft = s.Nleft; F.Nright = s.Nright
            F.mvKeys = kps(s.keys); F.mvKeysUn = kps(s.keysUn); F.mvKeysRight = kps(s.keysRight)
            F.mvuRight = s.uRight; F.mvDepth = s.depth
            F.mvpMapPoints = s.kmp.map { link($0) }
            F.mvbOutlier = s.outl.map { $0 != 0 }
            setScales(F, s.scales)
            F.mpCamera = camera(s.cam); F.mpCamera2 = camera(s.cam2)
            F.mbf = s.consts[0]; F.mb = s.consts[1]; F.mThDepth = s.consts[2]
            F.mTlr = se3f(s.Tlr); F.mTrl = se3f(s.Trl)
            if s.Nleft != -1 { F.mGridRight = [[Int]](repeating: [], count: FRAME_GRID_COLS * FRAME_GRID_ROWS) }
            F.mImuCalib = calib(s.calib)
            F.mImuBias = bias(s.bias)
            if s.hasPose != 0 { F.SetPose(se3f(s.pose)) } else { F.mTcw = se3f(s.pose) }
            F.mVw = v3(s.vel); F.mbHasVelocity = s.hasVel != 0
            F.mpImuPreintegrated = sharedPreint(s.pi)
            F.mpImuPreintegratedFrame = sharedPreint(s.piFrame)
            if let c = s.cpi {
                var H = MatrixXd(15, 15); H.data = c.H
                let cpi = ConstraintPoseImu(m3d(c.Rwb), Vector3d(c.twb[0], c.twb[1], c.twb[2]), Vector3d(c.vwb[0], c.vwb[1], c.vwb[2]),
                                            Vector3d(c.bg[0], c.bg[1], c.bg[2]), Vector3d(c.ba[0], c.ba[1], c.ba[2]), H)
                cpi.H = H  // the dumped H is already the eigenvalue-clamped one
                F.mpcpi = cpi
            }
            F.mpLastKeyFrame = linkKF(s.lastKF)
            frames.append(F)
        }
        if frames.count >= 2 { frames[0].mpPrevFrame = frames[1] }
    }

    // The state as the oracle writes it: the closure of the map (and the frames' points), as oracle.cpp computes it.
    func mapState() -> MapState {
        var m = MapState()
        piIds = [:]
        m.statics = [Frame.fx, Frame.fy, Frame.cx, Frame.cy, Frame.invfx, Frame.invfy]
        m.id = map.mnId; m.maxKFid = map.mnMaxKFid; m.initKFid = map.mnInitKFid
        m.imuInit = map.mbImuInitialized ? 1 : 0; m.ba1 = map.mbIMU_BA1 ? 1 : 0; m.ba2 = map.mbIMU_BA2 ? 1 : 0
        m.inertial = map.mbIsInertial ? 1 : 0
        m.kfInitial = map.mpKFinitial?.mnId ?? -1; m.kfLower = map.mpKFlowerID?.mnId ?? -1
        m.origins = map.mvpKeyFrameOrigins.map { $0.mnId }
        m.change = map.mnMapChange
        m.optKFs = Array(map.msOptKFs); m.fixedKFs = Array(map.msFixedKFs)
        // closure
        var kfs = RefSet<KeyFrame>(), mps = RefSet<MapPoint>()
        var qk: [KeyFrame] = [], qm: [MapPoint] = []
        func addK(_ k: KeyFrame?) { if let k = k, kfs.insert(k) { qk.append(k) } }
        func addM(_ p: MapPoint?) { if let p = p, mps.insert(p) { qm.append(p) } }
        for k in map.mspKeyFrames { addK(k) }
        for p in map.mspMapPoints { addM(p) }
        for F in frames { for p in F.mvpMapPoints { addM(p) }; addK(F.mpLastKeyFrame); addK(F.mpReferenceKF) }
        while !qk.isEmpty || !qm.isEmpty {
            if let k = qk.popLast() {
                for p in k.mvpMapPoints { addM(p) }
                for o in k.mvpOrderedConnectedKeyFrames { addK(o) }
                for w in k.mConnectedKeyFrameWeights { addK(w.key) }
                addK(k.mPrevKF); addK(k.mNextKF)
            } else if let p = qm.popLast() {
                for o in p.mObservations { addK(o.key) }
                addK(p.mpRefKF)
            }
        }
        for k in kfs.array.sorted(by: { $0.mnId < $1.mnId }) { m.kfs.append(kfState(k)) }
        for p in mps.array.sorted(by: { $0.mnId < $1.mnId }) { m.mps.append(mpState(p)) }
        return m
    }
    func kfState(_ k: KeyFrame) -> KFState {
        var s = KFState()
        s.id = k.mnId; s.frameId = k.mnFrameId; s.ts = k.mTimeStamp
        s.bImu = k.bImu ? 1 : 0; s.bad = k.mbBad ? 1 : 0; s.hasVel = k.mbHasVelocity ? 1 : 0
        s.pose = flat(k.mTcw); s.vel = flat(k.mVw); s.bias = flat(k.mImuBias); s.calib = calibState(k.mImuCalib)
        s.prev = k.mPrevKF?.mnId ?? -1; s.next = k.mNextKF?.mnId ?? -1
        s.pi = piState(k.mpImuPreintegrated, &piIds)
        s.baLocal = k.mnBALocalForKF; s.baFixed = k.mnBAFixedForKF; s.baGlobal = k.mnBAGlobalForKF; s.baMerge = k.mnBALocalForMerge
        s.poseGBA = flat(k.mTcwGBA); s.velGBA = flat(k.mVwbGBA); s.biasGBA = flat(k.mBiasGBA)
        s.cam = camState(k.mpCamera); s.cam2 = camState(k.mpCamera2)
        s.consts = [k.mbf, k.mb, k.mThDepth, k.fx, k.fy, k.cx, k.cy, k.invfx, k.invfy]
        s.N = k.N; s.NLeft = k.NLeft; s.NRight = k.NRight
        s.keys = kpState(k.mvKeys); s.keysUn = kpState(k.mvKeysUn); s.keysRight = kpState(k.mvKeysRight)
        s.uRight = k.mvuRight; s.depth = k.mvDepth
        s.Tlr = flat(k.mTlr); s.Trl = flat(k.mTrl)
        s.kmp = k.mvpMapPoints.map { $0?.mnId ?? -1 }
        for (j, c) in k.mvpOrderedConnectedKeyFrames.enumerated() { s.cov.append(c.mnId); s.cov.append(k.mvOrderedWeights[j]) }
        for w in k.mConnectedKeyFrameWeights.sorted(by: { $0.key.mnId < $1.key.mnId }) { s.conn.append(w.key.mnId); s.conn.append(w.value) }
        s.scales = Scales(n: k.mnScaleLevels, sf: k.mfScaleFactor, lsf: k.mfLogScaleFactor, f: k.mvScaleFactors,
                          s2: k.mvLevelSigma2, is2: k.mvInvLevelSigma2)
        s.inSet = map.mspKeyFrames.contains(k) ? 1 : 0
        s.inMap = k.mpMap === map ? 1 : 0
        return s
    }
    func mpState(_ p: MapPoint) -> MPState {
        var s = MPState()
        s.id = p.mnId; s.bad = p.mbBad ? 1 : 0; s.pos = flat(p.mWorldPos); s.trackDepth = p.mTrackDepth
        s.refKF = p.mpRefKF?.mnId ?? -1; s.nObs = p.nObs
        for o in p.mObservations { s.obs.append([o.key.mnId, o.value.0, o.value.1]) }
        s.baLocal = p.mnBALocalForKF; s.baGlobal = p.mnBAGlobalForKF; s.baMerge = p.mnBALocalForMerge; s.posGBA = flat(p.mPosGBA)
        s.normal = flat(p.mNormalVector); s.minD = p.mfMinDistance; s.maxD = p.mfMaxDistance; s.firstKF = p.mnFirstKFid
        s.inSet = map.mspMapPoints.contains(p) ? 1 : 0
        s.inMap = p.mpMap === map ? 1 : 0
        return s
    }
    func frameState(_ F: Frame) -> FrameState {
        var s = FrameState()
        s.id = F.mnId; s.ts = F.mTimeStamp
        s.pose = flat(F.mTcw); s.hasPose = F.mbHasPose ? 1 : 0; s.vel = flat(F.mVw); s.hasVel = F.mbHasVelocity ? 1 : 0
        s.bias = flat(F.mImuBias); s.calib = calibState(F.mImuCalib); s.cam = camState(F.mpCamera); s.cam2 = camState(F.mpCamera2)
        s.consts = [F.mbf, F.mb, F.mThDepth]
        s.N = F.N; s.Nleft = F.Nleft; s.Nright = F.Nright
        s.keys = kpState(F.mvKeys); s.keysUn = kpState(F.mvKeysUn); s.keysRight = kpState(F.mvKeysRight)
        s.uRight = F.mvuRight; s.depth = F.mvDepth
        s.kmp = F.mvpMapPoints.map { $0?.mnId ?? -1 }
        s.outl = F.mvbOutlier.map { $0 ? 1 : 0 }
        s.Tlr = flat(F.mTlr); s.Trl = flat(F.mTrl)
        s.scales = Scales(n: F.mnScaleLevels, sf: F.mfScaleFactor, lsf: F.mfLogScaleFactor, f: F.mvScaleFactors,
                          s2: F.mvLevelSigma2, is2: F.mvInvLevelSigma2)
        s.pi = piState(F.mpImuPreintegrated, &piIds); s.piFrame = piState(F.mpImuPreintegratedFrame, &piIds)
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
            if c.worst.isEmpty {
                let k = (0..<min(a.count, b.count)).first { a[$0] != b[$0] } ?? min(a.count, b.count)
                c.worst = "\(where_): sizes \(a.count) / \(b.count), first difference at \(k): swift \(Array(a[min(k, a.count)..<min(k + 8, a.count)])) c++ \(Array(b[min(k, b.count)..<min(k + 8, b.count)]))"
            }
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
            if x.isNaN != y.isNaN { dmax = .infinity } else if !x.isNaN { dmax = max(dmax, abs(x - y)) }
            if !y.isNaN { bmax = max(bmax, abs(y)) }
        }
        if same { c.identical += 1 } else if listDiffs { print("      [diff] \(name) \(where_): swift \(a.map { Double($0) }) c++ \(b.map { Double($0) })") }
        let rel = same ? 0 : (dmax == 0 ? 1e-300 : dmax / max(bmax, 1e-12))   // +0 / -0 counts as a difference
        if rel > c.maxRel || (rel.isNaN && !c.maxRel.isNaN) { c.maxRel = rel; c.worst = where_ }
        cats[name] = c
    }
    var passed: Bool {
        for n in order {
            let c = cats[n]!
            if c.exact { if c.mismatches > 0 { return false } } else if c.mismatches > 0 || !(c.maxRel <= c.tol) { return false }
        }
        return true
    }
    var allIdentical: Bool { order.allSatisfy { cats[$0]!.identical == cats[$0]!.n } }
    func report(_ indent: String, onlyDiffering: Bool = false) {
        for n in order {
            let c = cats[n]!
            if onlyDiffering && c.identical == c.n { continue }
            if c.exact {
                print("\(indent)\(n.padding(toLength: 30, withPad: " ", startingAt: 0)) \(c.identical)/\(c.n) identical\(c.mismatches > 0 ? "  MISMATCH \(c.worst)" : "")")
            } else {
                let ok = c.mismatches == 0 && c.maxRel <= c.tol
                print("\(indent)\(n.padding(toLength: 30, withPad: " ", startingAt: 0)) \(c.identical)/\(c.n) bit-identical, max rel \(String(format: "%.2e", c.maxRel)) (tol \(String(format: "%.0e", c.tol)))\(ok ? "" : "  FAIL at \(c.worst)")\(c.identical != c.n && ok ? "  (worst \(c.worst))" : "")")
            }
        }
    }
}

func kpVals(_ k: KPs) -> [Float] { k.f }

/// Compares two map states (by id). tol: values; structure always exact. For the input self-check every
/// tolerance is 0.
func compareMaps(_ cmp: Cmp, _ a: MapState, _ b: MapState, _ tol: Double, _ prefix: String) {
    cmp.vals(prefix + "Frame statics", a.statics, b.statics, 0, "Frame::fx ...")
    cmp.ints(prefix + "map header", [a.id, a.maxKFid, a.initKFid, a.imuInit, a.ba1, a.ba2, a.inertial, a.kfInitial, a.kfLower, a.change] + a.origins,
             [b.id, b.maxKFid, b.initKFid, b.imuInit, b.ba1, b.ba2, b.inertial, b.kfInitial, b.kfLower, b.change] + b.origins, "map")
    cmp.ints(prefix + "msOptKFs / msFixedKFs", a.optKFs + [-1] + a.fixedKFs, b.optKFs + [-1] + b.fixedKFs, "map")
    cmp.ints(prefix + "KF ids", a.kfs.map { $0.id }, b.kfs.map { $0.id }, "keyframes reached")
    cmp.ints(prefix + "MP ids", a.mps.map { $0.id }, b.mps.map { $0.id }, "map points reached")
    let bk = Dictionary(uniqueKeysWithValues: b.kfs.map { ($0.id, $0) })
    for x in a.kfs {
        guard let y = bk[x.id] else { continue }
        let w = "KF \(x.id)"
        cmp.ints(prefix + "KF flags/links/marks", [x.frameId, x.bImu, x.bad, x.hasVel, x.prev, x.next, x.baLocal, x.baFixed, x.baGlobal, x.baMerge,
                                                   x.inSet, x.inMap, x.N, x.NLeft, x.NRight],
                 [y.frameId, y.bImu, y.bad, y.hasVel, y.prev, y.next, y.baLocal, y.baFixed, y.baGlobal, y.baMerge, y.inSet, y.inMap, y.N, y.NLeft, y.NRight], w)
        cmp.ints(prefix + "KF map point matches", x.kmp, y.kmp, w)
        cmp.ints(prefix + "KF covisibility", x.cov + [-1] + x.conn, y.cov + [-1] + y.conn, w)
        cmp.vals(prefix + "KF pose q", Array(x.pose[0..<4]), Array(y.pose[0..<4]), tol, w)
        cmp.vals(prefix + "KF pose t", Array(x.pose[4..<7]), Array(y.pose[4..<7]), tol, w)
        cmp.vals(prefix + "KF velocity", x.vel, y.vel, tol, w)
        cmp.vals(prefix + "KF bias", x.bias, y.bias, tol, w)
        cmp.vals(prefix + "KF GBA pose", x.poseGBA, y.poseGBA, tol, w)
        cmp.vals(prefix + "KF GBA velocity", x.velGBA, y.velGBA, tol, w)
        cmp.vals(prefix + "KF GBA bias", x.biasGBA, y.biasGBA, tol, w)
        cmp.vals(prefix + "KF fixed data", [Float(x.ts)] + x.calib.Tcb + x.calib.Tbc + x.calib.Cov + x.calib.CovWalk + kpVals(x.keys) + kpVals(x.keysUn)
                 + kpVals(x.keysRight) + x.uRight + x.depth + x.Tlr + x.Trl + x.scales.f + x.scales.s2 + x.scales.is2 + x.cam.params + [x.cam.precision]
                 + x.cam2.params + [x.cam2.precision] + x.consts,
                 [Float(y.ts)] + y.calib.Tcb + y.calib.Tbc + y.calib.Cov + y.calib.CovWalk + kpVals(y.keys) + kpVals(y.keysUn)
                 + kpVals(y.keysRight) + y.uRight + y.depth + y.Tlr + y.Trl + y.scales.f + y.scales.s2 + y.scales.is2 + y.cam.params + [y.cam.precision]
                 + y.cam2.params + [y.cam2.precision] + y.consts, 0, w)
        cmp.ints(prefix + "KF fixed ints", x.keys.oct + x.keysUn.oct + x.keysRight.oct + [x.uRight.count, x.depth.count, x.calib.isSet, x.cam.id, x.cam.type,
                                                                                         x.cam2.id, x.cam2.type, x.scales.n],
                 y.keys.oct + y.keysUn.oct + y.keysRight.oct + [y.uRight.count, y.depth.count, y.calib.isSet, y.cam.id, y.cam.type, y.cam2.id, y.cam2.type,
                                                                y.scales.n], w)
        comparePI(cmp, x.pi, y.pi, tol, prefix + "KF preint", w)
    }
    let bm = Dictionary(uniqueKeysWithValues: b.mps.map { ($0.id, $0) })
    for x in a.mps {
        guard let y = bm[x.id] else { continue }
        let w = "MP \(x.id)"
        cmp.ints(prefix + "MP flags/obs/ref", [x.bad, x.refKF, x.nObs, x.baLocal, x.baGlobal, x.baMerge, x.firstKF, x.inSet, x.inMap] + x.obs.flatMap { $0 },
                 [y.bad, y.refKF, y.nObs, y.baLocal, y.baGlobal, y.baMerge, y.firstKF, y.inSet, y.inMap] + y.obs.flatMap { $0 }, w)
        cmp.vals(prefix + "MP position", x.pos, y.pos, tol, w)
        cmp.vals(prefix + "MP GBA position", x.posGBA, y.posGBA, tol, w)
        cmp.vals(prefix + "MP normal/dist", x.normal + [x.minD, x.maxD], y.normal + [y.minD, y.maxD], tol, w)
        cmp.vals(prefix + "MP track depth", [x.trackDepth], [y.trackDepth], 0, w)
    }
}

func comparePI(_ cmp: Cmp, _ a: PIState?, _ b: PIState?, _ tol: Double, _ name: String, _ w: String) {
    cmp.ints(name + " present/shared", [a == nil ? -1 : a!.alias], [b == nil ? -1 : b!.alias], w)
    guard let x = a, let y = b else { return }
    cmp.vals(name + " deltas/J", [x.dT] + x.dR + x.dV + x.dP + x.J.flatMap { $0 } + x.avgA + x.avgW + x.b,
             [y.dT] + y.dR + y.dV + y.dP + y.J.flatMap { $0 } + y.avgA + y.avgW + y.b, tol, w)
    cmp.vals(name + " C/Info", x.C + x.Info, y.C + y.Info, tol, w)
    cmp.vals(name + " bu/db", x.bu + x.db, y.bu + y.db, tol, w)
    cmp.vals(name + " fixed", x.Nga + x.NgaWalk + x.meas.flatMap { $0 }, y.Nga + y.NgaWalk + y.meas.flatMap { $0 }, 0, w)
}

func compareFrames(_ cmp: Cmp, _ a: FrameState, _ b: FrameState, _ tol: Double, _ prefix: String) {
    let w = "frame \(a.id)"
    cmp.ints(prefix + "frame flags", [a.id, a.hasPose, a.hasVel, a.N, a.Nleft, a.Nright, a.lastKF, a.cpi == nil ? 0 : 1],
             [b.id, b.hasPose, b.hasVel, b.N, b.Nleft, b.Nright, b.lastKF, b.cpi == nil ? 0 : 1], w)
    cmp.ints(prefix + "frame mvbOutlier", a.outl, b.outl, w)
    cmp.ints(prefix + "frame map points", a.kmp, b.kmp, w)
    cmp.vals(prefix + "frame pose q", Array(a.pose[0..<4]), Array(b.pose[0..<4]), tol, w)
    cmp.vals(prefix + "frame pose t", Array(a.pose[4..<7]), Array(b.pose[4..<7]), tol, w)
    cmp.vals(prefix + "frame velocity", a.vel, b.vel, tol, w)
    cmp.vals(prefix + "frame bias", a.bias, b.bias, tol, w)
    cmp.vals(prefix + "frame fixed data", [Float(a.ts)] + a.calib.Tcb + a.calib.Tbc + a.calib.Cov + a.calib.CovWalk + kpVals(a.keys) + kpVals(a.keysUn)
             + kpVals(a.keysRight) + a.uRight + a.depth + a.Tlr + a.Trl + a.scales.f + a.scales.s2 + a.scales.is2 + a.cam.params + a.cam2.params + a.consts,
             [Float(b.ts)] + b.calib.Tcb + b.calib.Tbc + b.calib.Cov + b.calib.CovWalk + kpVals(b.keys) + kpVals(b.keysUn)
             + kpVals(b.keysRight) + b.uRight + b.depth + b.Tlr + b.Trl + b.scales.f + b.scales.s2 + b.scales.is2 + b.cam.params + b.cam2.params + b.consts, 0, w)
    cmp.ints(prefix + "frame fixed ints", a.keys.oct + a.keysUn.oct + a.keysRight.oct + [a.uRight.count, a.depth.count, a.cam.id, a.cam2.id],
             b.keys.oct + b.keysUn.oct + b.keysRight.oct + [b.uRight.count, b.depth.count, b.cam.id, b.cam2.id], w)
    comparePI(cmp, a.pi, b.pi, tol, prefix + "frame preint", w)
    comparePI(cmp, a.piFrame, b.piFrame, tol, prefix + "frame preint (frame)", w)
    if let x = a.cpi, let y = b.cpi {
        cmp.vals(prefix + "cpi Rwb/twb/vwb/bg/ba", x.Rwb + x.twb + x.vwb + x.bg + x.ba, y.Rwb + y.twb + y.vwb + y.bg + y.ba, tol, w)
        cmp.vals(prefix + "cpi H", x.H, y.H, tol, w)
    }
}

// MARK: - the tests

func v3d(_ p: [Double], _ i: Int) -> Vector3d { Vector3d(p[i], p[i + 1], p[i + 2]) }

/// OSS_LIST=1: print every differing value vector (diagnostic)
let listDiffs = ProcessInfo.processInfo.environment["OSS_LIST"] == "1"
/// OSS_TOL=1: the sensitivity tolerance for fiba / io_init / io_viba (diagnostic, see the header); default bit-exact
let strict = ProcessInfo.processInfo.environment["OSS_TOL"] != "1"

/// The C++'s own 1-ulp sensitivity of a test (largest relative change of keyframe poses / velocities / map
/// points between <name>.out and <name>.sens), or nil.
func sensitivityOf(_ dir: String, _ name: String, _ tout: TestFile) -> Double? {
    let path = dir + "/" + name + ".sens"
    guard FileManager.default.fileExists(atPath: path) else { return nil }
    let sens = readTest(path)
    let c3 = Cmp()
    compareMaps(c3, sens.map, tout.map, .infinity, "")
    var m = 0.0
    for n in ["KF pose q", "KF pose t", "KF velocity", "KF bias", "KF GBA pose", "KF GBA velocity", "KF GBA bias", "MP position", "MP GBA position"] {
        if let c = c3.cats[n] { m = max(m, c.maxRel) }
    }
    return m
}

struct Totals { var tests = 0; var bitIdentical = 0; var failed: [String] = []; var byKind: [String: (Int, Int, Int)] = [:] }
var totals = Totals()

/// Runs one test; returns pass.
func runTest(_ dir: String, _ name: String) -> Bool {
    let tin = readTest(dir + "/" + name + ".in")
    let tout = readTest(dir + "/" + name + ".out")
    let world = World(tin)
    // 1. the rebuilt input must be the C++ input, bit for bit
    let selfCmp = Cmp()
    compareMaps(selfCmp, world.mapState(), tin.map, 0, "")   // (mapState before frameState: preintegration ids)
    for (i, f) in world.frames.enumerated() { compareFrames(selfCmp, world.frameState(f), tin.frames[i], 0, "") }
    if world.missing > 0 || !selfCmp.allIdentical {
        print("\(name): the input could not be rebuilt exactly (missing references \(world.missing))")
        selfCmp.report("    ", onlyDiffering: true)
        return false
    }
    // tolerance: 0; with OSS_TOL=1 the sensitivity tolerance for FullInertialBA (and the InertialOptimization made
    // in the same child before it)
    var tol = 0.0
    var tolNote = ""
    if !strict && (tin.test == "fiba" || name.hasPrefix("io_init") || name.hasPrefix("io_viba")) {
        let fibaName = name.hasPrefix("io_init") ? name.replacingOccurrences(of: "io_init", with: "fiba_init")
            : name.hasPrefix("io_viba") ? name.replacingOccurrences(of: "io_viba", with: "fiba_viba") : name
        let s = FileManager.default.fileExists(atPath: dir + "/" + fibaName + ".out") ? sensitivityOf(dir, fibaName, readTest(dir + "/" + fibaName + ".out")) : nil
        tol = max(1e-10, 10 * (s ?? 0))
        tolNote = String(format: " (tolerance %.1e = max(1e-10, 10 x C++ 1-ulp sensitivity %.1e))", tol, s ?? 0)
    }
    // 2. the call
    let p = tin.params
    let cmp = Cmp()
    let map = world.map
    var extraFrames = true
    switch tin.test {
    case "pose":
        let r = Optimizer.PoseOptimization(world.frames[0])
        cmp.ints("returned inliers", [r], [Int(tout.params[0])], "return value")
    case "lba":
        var nf = -7, no = -7, nm = -7, ne = -7
        Optimizer.LocalBundleAdjustment(world.kf[Int(p[0])]!, p[1] != 0 ? BoolRef(true) : nil, map, &nf, &no, &nm, &ne)
        cmp.ints("returned num_fixedKF/OptKF/MPs/edges", [nf, no, nm, ne], tout.params.map { Int($0) }, "return values")
    case "gba":
        Optimizer.GlobalBundleAdjustemnt(map, Int(p[0]), nil, Int(p[1]), p[2] != 0)
    case "merge":
        let nAdj = Int(p[2])
        let adj = (0..<nAdj).map { world.kf[Int(p[3 + $0])]! }
        let nFix = Int(p[3 + nAdj])
        let fix = (0..<nFix).map { world.kf[Int(p[4 + nAdj + $0])]! }
        Optimizer.LocalBundleAdjustment(world.kf[Int(p[0])]!, adj, fix, BoolRef(p[1] != 0))
    case "sim3":
        let kf1 = world.kf[Int(p[0])]!, kf2 = world.kf[Int(p[1])]!
        var S12 = g2o.Sim3(Quaterniond(w: p[5], x: p[2], y: p[3], z: p[4]), Vector3d(p[6], p[7], p[8]), p[9])
        let n = Int(p[13])
        var matches: [MapPoint?] = (0..<n).map { i in Int(p[14 + i]) < 0 ? nil : world.mp[Int(p[14 + i])]! }
        var H = MatrixXd(7, 7)
        for r in 0..<7 { for c in 0..<7 { H[r, c] = 42.0 } }
        let nIn = Optimizer.OptimizeSim3(kf1, kf2, &matches, &S12, Float(p[10]), p[11] != 0, &H, p[12] != 0)
        let o = tout.params
        cmp.ints("returned inliers", [nIn], [Int(o[0])], "return value")
        let q = S12.rotation(), t = S12.translation()
        cmp.vals("S12", [q.x, q.y, q.z, q.w, t.x, t.y, t.z, S12.scale()], Array(o[1..<9]), tol, "S12")
        cmp.ints("vpMatches1", matches.map { $0?.mnId ?? -1 }, (0..<Int(o[9])).map { Int(o[10 + $0]) }, "vpMatches1")
        let hOff = 10 + Int(o[9])
        var hs: [Double] = []
        for c in 0..<7 { for r in 0..<7 { hs.append(H[r, c]) } }
        cmp.vals("mAcumHessian", hs, Array(o[hOff..<(hOff + 49)]), tol, "H")
        // Two-camera KF1: the port's documented deviation for a match at a right-camera index (i >= NLeft; the C++
        // reads mvKeysUn[i] past its end, so the oracle generates none). Swift-only property check on a fresh copy
        // of the same input: inject such a match (KF1's own right-camera map point there, preferably one KF2 sees
        // with its left camera, so the call reaches the guard); the call must not trap and must give exactly the
        // result of the call above (the left-out match only adds two fixed vertices without edges), with the
        // injected match kept.
        if kf1.NLeft != -1 {
            let w2 = World(tin)
            let k1 = w2.kf[Int(p[0])]!, k2 = w2.kf[Int(p[1])]!
            var m2: [MapPoint?] = (0..<n).map { i in Int(p[14 + i]) < 0 ? nil : w2.mp[Int(p[14 + i])]! }
            let mps1 = k1.GetMapPointMatches()
            var inj = -1
            for i in k1.NLeft..<min(n, mps1.count) where m2[i] == nil {
                guard let q = mps1[i], !q.isBad() else { continue }
                if inj < 0 { inj = i }
                if q.GetIndexInKeyFrame(k2).0 >= 0 { inj = i; break }
            }
            if inj >= 0 {
                m2[inj] = mps1[inj]
                var S2 = g2o.Sim3(Quaterniond(w: p[5], x: p[2], y: p[3], z: p[4]), Vector3d(p[6], p[7], p[8]), p[9])
                var H2 = MatrixXd(7, 7)
                for r in 0..<7 { for c in 0..<7 { H2[r, c] = 42.0 } }
                let nIn2 = Optimizer.OptimizeSim3(k1, k2, &m2, &S2, Float(p[10]), p[11] != 0, &H2, p[12] != 0)
                let q2 = S2.rotation(), t2 = S2.translation()
                var h2: [Double] = []
                for c in 0..<7 { for r in 0..<7 { h2.append(H2[r, c]) } }
                var exp = matches.map { $0?.mnId ?? -1 }
                exp[inj] = mps1[inj]!.mnId
                cmp.ints("right-camera match (port only)", [nIn2] + m2.map { $0?.mnId ?? -1 }, [nIn] + exp, "match \(inj) injected")
                cmp.vals("right-camera match S12/H (port only)", [q2.x, q2.y, q2.z, q2.w, t2.x, t2.y, t2.z, S2.scale()] + h2,
                         [q.x, q.y, q.z, q.w, t.x, t.y, t.z, S12.scale()] + hs, 0, "match \(inj) injected")
            }
        }
    case "io_init":
        var Rwg = m3d(Array(p[0..<9]))
        var scale = p[9]
        var bg = v3d(p, 10), ba = v3d(p, 13)
        var cov = MatrixXd(0, 0)
        Optimizer.InertialOptimization(map, &Rwg, &scale, &bg, &ba, p[16] != 0, &cov, p[17] != 0, p[18] != 0, Float(p[19]), Float(p[20]))
        let o = tout.params
        cmp.vals("Rwg", flat(Rwg), Array(o[0..<9]), tol, "Rwg")
        cmp.vals("scale", [scale], [o[9]], tol, "scale")
        cmp.vals("bg/ba", flat(bg) + flat(ba), Array(o[10..<16]), tol, "bg, ba")
    case "fiba":
        Optimizer.FullInertialBA(world.map, Int(p[0]), p[1] != 0, Int(p[2]), nil, p[3] != 0, Float(p[4]), Float(p[5]))
    case "liba":
        var a = -7, b = -7, c = -7, d = -7
        Optimizer.LocalInertialBA(world.kf[Int(p[0])]!, nil, world.map, &a, &b, &c, &d, p[1] != 0, p[2] != 0)
        cmp.ints("returned num_fixedKF/OptKF/MPs/edges", [a, b, c, d], tout.params.map { Int($0) }, "return values")
    case "io_bgba":
        var bg = Vector3d(repeating: 0), ba = Vector3d(repeating: 0)
        Optimizer.InertialOptimization(map, &bg, &ba, Float(p[0]), Float(p[1]))
        cmp.vals("bg/ba", flat(bg) + flat(ba), Array(tout.params[0..<6]), tol, "bg, ba")
    case "io_scale":
        var Rwg = m3d(Array(p[0..<9]))
        var scale = p[9]
        Optimizer.InertialOptimization(map, &Rwg, &scale)
        cmp.vals("Rwg", flat(Rwg), Array(tout.params[0..<9]), tol, "Rwg")
        cmp.vals("scale", [scale], [tout.params[9]], tol, "scale")
    case "miba":
        var corr = LoopClosing.KeyFrameAndPose()
        Optimizer.MergeInertialBA(world.kf[Int(p[0])]!, world.kf[Int(p[1])]!, nil, map, &corr)
        cmp.ints("corrPoses keys", corr.keys.map { $0.mnId }, tout.corr.map { $0.0 }, "corrPoses")
        if corr.count == tout.corr.count {
            for (i, e) in corr.enumerated() {
                let S = e.value
                cmp.vals("corrPoses Sim3", [S.r.x, S.r.y, S.r.z, S.r.w, S.t.x, S.t.y, S.t.z, S.s], tout.corr[i].1, tol, "KF \(e.key.mnId)")
            }
        }
    case "pio":
        let F = world.frames[0]
        let r = p[0] != 0 ? Optimizer.PoseInertialOptimizationLastFrame(F, p[1] != 0)
                          : Optimizer.PoseInertialOptimizationLastKeyFrame(F, p[1] != 0)
        cmp.ints("returned inliers", [r], [Int(tout.params[0])], "return value")
    default:
        fatalError("unknown test \(tin.test)")
    }
    // 3. the whole map and the frames afterwards (mapState before frameState: preintegration ids)
    compareMaps(cmp, world.mapState(), tout.map, tol, "")
    if extraFrames {
        for (i, f) in world.frames.enumerated() where i < tout.frames.count { compareFrames(cmp, world.frameState(f), tout.frames[i], tol, i == 0 ? "" : "prev ") }
        extraFrames = false
    }
    let ok = cmp.passed
    let bit = cmp.allIdentical
    totals.tests += 1
    if bit { totals.bitIdentical += 1 }
    if !ok { totals.failed.append(name) }
    var k = totals.byKind[tin.test] ?? (0, 0, 0)
    k.0 += 1; if bit { k.1 += 1 }; if ok { k.2 += 1 }
    totals.byKind[tin.test] = k
    let nKF = tin.map.kfs.count, nMP = tin.map.mps.count
    let stereoInfo: String = {
        let kfs = tin.map.kfs
        let two = kfs.filter { $0.NLeft != -1 }.count
        let st = kfs.reduce(0) { $0 + $1.uRight.filter { $0 >= 0 }.count }
        let rightObs = tin.map.mps.reduce(0) { $0 + $1.obs.filter { $0[2] != -1 }.count }
        return "\(two) two-camera KFs, \(st) keypoints with uRight, \(rightObs) right-camera observations"
    }()
    print("\(name) [\(tin.test), \(nKF) KFs, \(nMP) MPs; \(stereoInfo)]: \(ok ? (bit ? "ok, bit-identical" : "ok") : "FAIL")\(tolNote)")
    // what the C++ call changed (so a test that changes nothing is visible)
    let chg = Cmp()
    compareMaps(chg, tin.map, tout.map, .infinity, "")
    for (i, f) in tin.frames.enumerated() where i < tout.frames.count { compareFrames(chg, f, tout.frames[i], .infinity, "") }
    var changed: [String] = []
    for n in chg.order {
        let c = chg.cats[n]!
        if c.n - c.identical > 0 { changed.append("\(n) \(c.n - c.identical)/\(c.n)") }
    }
    print("    changed by the C++ call: " + (changed.isEmpty ? "nothing" : changed.joined(separator: ", ")))
    if verbose || !bit { cmp.report("    ", onlyDiffering: !verbose) }
    return ok
}

// MARK: - main

let args = CommandLine.arguments
guard args.count >= 2 else { print("usage: opt_check <data folder> [test name ...]"); exit(2) }
// OSS_LOCKS=1: the CppMutex locks are real (cppThreadsActive, as in the threads mode of the app): every
// unique_lock the port writes where the C++ has one (Optimizer.swift / OptimizerInertial.swift: PoseOptimization,
// both LocalBundleAdjustment, LocalInertialBA, MergeInertialBA, PoseInertialOptimizationLastKeyFrame / LastFrame)
// then takes its pthread mutex; a lock taken twice on one thread (not recursive) hangs, which the watchdog reports
// (no progress for 600 s). The results must be the same as without locks.
// OSS_OPTIONS=<list>: OrbSlamOptions for the port side (OrbSlamOptions.apply), e.g. threads; every test must
// still be bit-identical to the C++ with it on.
if let list = ProcessInfo.processInfo.environment["OSS_OPTIONS"], !list.isEmpty {
    let unknown = OrbSlamOptions.current.apply(list)
    if !unknown.isEmpty { print("unknown OSS_OPTIONS: \(unknown)"); exit(2) }
    print("OSS_OPTIONS=\(list)")
}
let lockMode = ProcessInfo.processInfo.environment["OSS_LOCKS"] == "1"
if lockMode {
    cppThreadsActive = true
    print("OSS_LOCKS=1: CppMutex locks active")
}
nonisolated(unsafe) var watchdogStamp = Date()
nonisolated(unsafe) var watchdogTest = ""
let watchdog = Thread {
    while true {
        Thread.sleep(forTimeInterval: 5)
        if Date().timeIntervalSince(watchdogStamp) > 600 {
            print("WATCHDOG: no progress for 600 s in \(watchdogTest) (a lock taken twice?)")
            print("OPTIMIZER CHECK FAILED")
            exit(3)
        }
    }
}
watchdog.start()
let verbose = args.contains("-v")
let dir = args[1]
var names: [String] = Array(args.dropFirst(2)).filter { $0 != "-v" }
if names.isEmpty {
    let list = (try? String(contentsOfFile: dir + "/tests.txt", encoding: .utf8)) ?? ""
    names = list.split(separator: "\n").map(String.init).filter { !$0.isEmpty }
}
if let order = try? String(contentsOfFile: dir + "/order.txt", encoding: .utf8) { print("C++ address order (oracle):\n" + order) }
for n in names {
    watchdogTest = n; watchdogStamp = Date()
    _ = runTest(dir, n)
}
print("")
for (k, v) in totals.byKind.sorted(by: { $0.key < $1.key }) { print("  \(k.padding(toLength: 9, withPad: " ", startingAt: 0)) \(v.0) tests, \(v.1) bit-identical, \(v.2) pass") }
print("\(totals.tests) tests: \(totals.tests - totals.failed.count) passed (\(totals.bitIdentical) bit-identical), \(totals.failed.count) failed\(totals.failed.isEmpty ? "" : ": " + totals.failed.joined(separator: ", "))")
if totals.failed.isEmpty && totals.tests == names.count {
    print("OPTIMIZER CHECK PASSED")
    exit(0)
}
print("OPTIMIZER CHECK FAILED")
exit(1)
