//
//  main.swift  (scripts/oss_check/loop-closing)  -> lc_check
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "loop-closing"
//  (LoopClosing.swift: Run, NewDetectCommonRegions, DetectAndReffineSim3FromLastKF,
//  DetectCommonRegionsFromBoW, DetectCommonRegionsFromLastKF, FindMatchesByProjection, SearchAndFuse,
//  CorrectLoop, MergeLocal, RunGlobalBundleAdjustment).
//
//  Input: the work folder of the C++ oracle (oracle.cpp, lc_oracle), which ran the ORIGINAL ORB-SLAM3
//  on a real recording and wrote
//    dump.bin     the whole atlas after the run (maps, keyframes with keypoints, descriptors, BoW / feature
//                 vectors, grid, covisibility, spanning tree, loop / merge edges, IMU data; map points with
//                 descriptors and observations; the KeyFrameDatabase's inverted file; the static Frame
//                 calibration and the camera)
//    cases.bin    the test cases: the loop closer's initial state and a list of steps
//                 (InsertKeyFrame + Run(), MergeLocal(), CorrectLoop())
//    res_<k>.bin  the ORIGINAL loop closer's state after every step of case k and the complete atlas
//                 afterwards (each case ran in a fork() of the oracle, i.e. on a private copy)
//  For every case this program rebuilds the atlas from dump.bin with the OrbSlamSwift classes (same ids,
//  raw poses, the C++ container orders; Tracking and LocalMapping come from an OrbSlamSwift System made
//  with the same settings file and vocabulary), runs the same steps on LoopClosing.swift and compares:
//
//    after every step, the loop closer's state: mbLoopDetected / mbMergeDetected, the coincidence and
//      not-found counters, last current / matched keyframes, mvpLoopMPs / mvpLoopMatchedMPs /
//      mvpMergeMPs / mvpMergeMatchedMPs / mvpLoopMapPoints / mvpCurrentConnectedKFs (ids, in order),
//      mnNumCorrection, mbRunningGBA ..., and the Sim3s mg2oLoopSlw / Scw, mg2oMergeSlw / Smw / Scw,
//      mSold_new;
//    at the end, the whole atlas: maps (ids, flags, keyframe / map point sets, origins, current map,
//      bad maps), every keyframe (bad / not-erase flags, map, map point matches, covisibility map and
//      ordered list with weights, parent, children, loop and merge edges, pose, mTcwGBA, mTcwBefGBA,
//      mTcwMerge, mTcwBefMerge, velocity, place recognition markers), every map point (bad, map,
//      replaced-by, reference keyframe, observations, descriptor, nObs, mnVisible / mnFound, position,
//      normal, min / max distance, mPosGBA, mPosMerge, correction markers), the KeyFrameDatabase's
//      inverted file (every word list in order).
//
//  Pass criteria. Everything discrete (ids, flags, counters, sets and orders, observations, descriptors,
//  the inverted file) must be IDENTICAL. Floating-point values are compared bit for bit; the check
//  prints, per quantity, how many are bit-identical and the largest relative difference
//  (|a - b| / |b| over the vector) and the first record that differs. Cases without a global or welding
//  BA must be bit-identical (place recognition, Sim3Solver RANSAC with the same seeded DUtils generator,
//  OptimizeSim3, fusion, pose / point correction, essential graph: same operations in the same order;
//  the oracle allocates in id order so the C++ sets iterate as the port's RefSets). A case in which a
//  global BA (CorrectLoop) or the welding BA / essential graph of MergeLocal ran may differ by rounding
//  (relative difference <= 1e-4 for every float) as PORTING.md section 5 allows for the sparse BA,
//  while every discrete value stays identical. (Measured on advio-15, iphone-pots1/2, 76f5cdbb01, mono and
//  IMU-mono: every case, the GBA and merge ones included, was bit-identical.)
//  The cases come from the oracle; with its "nolc" mode the case "seqall" replays the whole keyframe queue
//  of the real run, so the recording's own loops and merges ("*Loop detected" / "*Merge detected") are
//  detected, at the same keyframe, and corrected in the replay.
//
//  Extensions (second workflow, 4 Dec 2026), each compared the same way:
//    - fn.bin: Sim3Solver (fixed / free scale: iterations, convergence, inliers, R, t, scale) and
//      Optimizer.OptimizeSim3 (fixed / free scale: inlier count, Sim3, matches, 7x7 Hessian) on keyframe pairs
//      of the dump, each with the same seeded DUtils generator: bit-exact required ("FN: ... PASS");
//    - E10: seqall again with registerTimes: the same comparison, and every statistics vector filled where
//      the C++ REGISTER_TIMES blocks push (counts from what the replay did) ("+registerTimes");
//    - E9: every faithful case again in threads mode ("+threads"): cppThreadsActive (every CppMutex locks),
//      LocalMapping.RunThread on a CppThread (its stop / release handshakes with the loop closer and the
//      GBA are real), the global BA on LoopClosing.mpThreadGBA, joined after the step as the oracle joins the
//      C++ GBA thread: the same comparison against the C++, one GBA thread per CorrectLoop (maps without IMU
//      initialisation), the mapper thread finishes;
//    - E8: the split runs (a second session after System::ChangeDataset) merge two sessions' maps in
//      seqall; seqall_loaded does it after Atlas.PreSave + Atlas.PostLoad in place (MapSerialization.swift),
//      as the oracle does with the C++ functions. Both sides first erase the observations by keyframes that
//      are bad or not in the point's map ("pre-clean"): the C++ MapPoint::PreSave erases from mObservations
//      while it iterates it and Map::PreSave's loop over mspMapPoints can erase the point it stands on
//      (undefined behaviour, SIGSEGV on room1-split); the port iterates copies, so after the pre-clean both do
//      the same, and the case compares PostLoad and the replay. LC_NOPRECLEAN=1 skips it (oracle);
//    - *_gbarun: CorrectLoop / MergeLocal with a GBA marked as running (abort branch, MergeLocal's relaunch);
//    - C++ 1-ulp sensitivity: every direct CorrectLoop / MergeLocal case has an "_ulp1" twin in the oracle (its
//      Sim3 input moved by one ulp in t.x). A case in which a global / welding BA ran, every discrete value is
//      identical and the floats differ by more than 1e-4 passes if every quantity (kf.Tcw, mp.pos, ...) that
//      differs by more than 1e-4 differs by at most 10 times what the C++'s own result of that quantity moves
//      under the 1-ulp change (the optimizer-inertial rule of PORTING.md for ill-conditioned BAs); its line
//      says so, and the last lines count such cases.
//  Usage:  lc_check <ORBvoc.bin> <settings.yaml> <work folder> [-v] [-case <k>] [-times] [-nothreads]
//          (-times: the registerTimes replay for every faithful case; -nothreads: the threads replay for seqall
//          only; build and run: build.sh <OrbSlamSwift> <out> --run [specs])
//  Pass: "LOOP-CLOSING CHECK PASSED", exit 0.
//
//  This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
//  GNU General Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  DBoW2: BSD licence, Copyright (C) 2012 Dorian Galvez-Lopez, University of Zaragoza.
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

// MARK: - Reader

final class Reader {
    let data: [UInt8]
    var o = 0
    init?(_ path: String) {
        guard let d = FileManager.default.contents(atPath: path) else { return nil }
        data = [UInt8](d)
    }
    func i() -> Int {
        var v: Int64 = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: data[o..<o + 8]) }
        o += 8
        return Int(v)
    }
    func s() -> Float {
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
    func fs(_ n: Int) -> [Float] { (0..<n).map { _ in s() } }
    func ds(_ n: Int) -> [Double] { (0..<n).map { _ in d() } }
    func bytes(_ n: Int) -> [UInt8] { let b = Array(data[o..<o + n]); o += n; return b }
    func ids() -> [Int] { let n = i(); return (0..<n).map { _ in i() } }
    func tag(_ t: String) {
        let m = String(decoding: data[o..<o + 8], as: UTF8.self)
        o += 8
        if m != t { fail("expected \(t), found \(m) at offset \(o - 8)") }
    }
}

func fail(_ s: String) -> Never {
    print("ERROR: \(s)")
    exit(2)
}

// MARK: - dump.bin

struct PIDump {
    var dT: Float = 0
    var C: [Float] = [], Info: [Float] = [], Nga: [Float] = [], NgaWalk: [Float] = [], b: [Float] = []
    var dR: [Float] = [], dV: [Float] = [], dP: [Float] = []
    var J: [[Float]] = []
    var avgA: [Float] = [], avgW: [Float] = [], bu: [Float] = [], db: [Float] = []
    var meas: [[Float]] = []
}
struct CalibDump { var Tcb: [Float] = [], Tbc: [Float] = [], Cov: [Float] = [], CovWalk: [Float] = [], isSet = 0 }

struct MapDef {
    var rank = 0, id = 0, initKFid = 0, maxKFid = 0
    var imuInit = 0, inertial = 0, ba1 = 0, ba2 = 0, bad = 0, inUse = 0, bigChange = 0, mapChange = 0, mapChangeNotified = 0, fail = 0
    var kfInitial = -1, kfLower = -1, firstRegion = -1
    var origins: [Int] = [], kfs: [Int] = [], mps: [Int] = [], refMPs: [Int] = []
}
struct AtlasDef { var current = -1, lastInitKFid = 0; var maps: [Int] = [], bad: [Int] = []; var defs: [MapDef] = [] }

struct KFDump {
    var id = 0, frameId = 0
    var ts: Double = 0
    var bImu = 0, bad = 0, notErase = 0, toBeErased = 0, firstConn = 0, mapRank = -1, originMapId = 0
    var pose: [Float] = [], tcp: [Float] = [], vel: [Float] = []
    var hasVel = 0
    var bias: [Float] = []
    var calib = CalibDump()
    var prev = -1, next = -1
    var pi: PIDump?
    var mbf: Float = 0, mb: Float = 0, thDepth: Float = 0
    var dist: [Float] = []
    var N = 0
    var keys: [ORBKeyPoint] = [], keysUn: [ORBKeyPoint] = []
    var uRight: [Float] = [], depth: [Float] = []
    var matches: [Int] = []
    var desc: [UInt8] = []
    var bow: [(Int, Double)] = []
    var feat: [(Int, [Int])] = []
    var grid: [[[Int]]] = []
    var conn: [(Int, Int)] = []
    var ordered: [(Int, Int)] = []
    var parent = -1
    var children: [Int] = [], loops: [Int] = [], merges: [Int] = []
}

struct MPDump {
    var id = 0, firstKF = 0, firstFrame = 0, nObs = 0, bad = 0, mapRank = -1, originMapId = 0
    var pos: [Float] = [], normal: [Float] = []
    var minD: Float = 0, maxD: Float = 0
    var desc: [UInt8] = []
    var ref = -1, replaced = -1, visible = 0, found = 0, trackScaleLevel = 0
    var obs: [(Int, Int, Int)] = []
}

struct Dump {
    var sensor = 0
    var statics: [Float] = []
    var gridCols = 0, gridRows = 0
    var nextKF = 0, nextMP = 0, nextMap = 0
    var camType = 0               // 0 Pinhole, 1 KannalaBrandt8
    var cam: [Float] = []
    var camPrecision: Float = 0
    var nLevels = 0
    var sf: Float = 0, lsf: Float = 0
    var f: [Float] = [], s2: [Float] = [], is2: [Float] = []
    var K: [Float] = []
    var fixScale = 0, lastKF = -1
    var atlas = AtlasDef()
    var kfs: [KFDump] = []
    var mps: [MPDump] = []
    var kfdbSize = 0
    var kfdb: [(Int, [Int])] = []
    var orderOK = 0
}

func readPI(_ r: Reader) -> PIDump? {
    if r.i() == 0 { return nil }
    var p = PIDump()
    p.dT = r.s(); p.C = r.fs(225); p.Info = r.fs(225); p.Nga = r.fs(6); p.NgaWalk = r.fs(6); p.b = r.fs(6)
    p.dR = r.fs(9); p.dV = r.fs(3); p.dP = r.fs(3)
    p.J = (0..<5).map { _ in r.fs(9) }
    p.avgA = r.fs(3); p.avgW = r.fs(3); p.bu = r.fs(6); p.db = r.fs(6)
    let n = r.i()
    p.meas = (0..<n).map { _ in r.fs(7) }
    return p
}
func readCalib(_ r: Reader) -> CalibDump {
    CalibDump(Tcb: r.fs(7), Tbc: r.fs(7), Cov: r.fs(6), CovWalk: r.fs(6), isSet: r.i())
}
func readMapDef(_ r: Reader) -> MapDef {
    r.tag("MAPDEF__")
    var m = MapDef()
    m.rank = r.i(); m.id = r.i(); m.initKFid = r.i(); m.maxKFid = r.i()
    m.imuInit = r.i(); m.inertial = r.i(); m.ba1 = r.i(); m.ba2 = r.i(); m.bad = r.i()
    m.inUse = r.i(); m.bigChange = r.i(); m.mapChange = r.i(); m.mapChangeNotified = r.i(); m.fail = r.i()
    m.kfInitial = r.i(); m.kfLower = r.i(); m.firstRegion = r.i()
    m.origins = r.ids(); m.kfs = r.ids(); m.mps = r.ids(); m.refMPs = r.ids()
    return m
}
func readAtlas(_ r: Reader, _ nMaps: Int) -> AtlasDef {
    r.tag("ATLAS___")
    var a = AtlasDef()
    a.current = r.i(); a.lastInitKFid = r.i()
    a.maps = r.ids(); a.bad = r.ids()
    a.defs = (0..<nMaps).map { _ in readMapDef(r) }
    return a
}
func readKP(_ r: Reader) -> ORBKeyPoint {
    let x = r.s(), y = r.s(), angle = r.s(), oct = r.i(), resp = r.s(), size = r.s()
    return ORBKeyPoint(x: x, y: y, angle: angle, octave: oct, response: resp, size: size)
}
func readKF(_ r: Reader) -> KFDump {
    r.tag("KEYFRAME")
    var k = KFDump()
    k.id = r.i(); k.frameId = r.i(); k.ts = r.d()
    k.bImu = r.i(); k.bad = r.i(); k.notErase = r.i(); k.toBeErased = r.i(); k.firstConn = r.i(); k.mapRank = r.i(); k.originMapId = r.i()
    k.pose = r.fs(7); k.tcp = r.fs(7); k.vel = r.fs(3); k.hasVel = r.i(); k.bias = r.fs(6); k.calib = readCalib(r)
    k.prev = r.i(); k.next = r.i()
    k.pi = readPI(r)
    k.mbf = r.s(); k.mb = r.s(); k.thDepth = r.s()
    k.dist = r.fs(r.i())
    k.N = r.i()
    for _ in 0..<k.N {
        k.keys.append(readKP(r)); k.keysUn.append(readKP(r))
        k.uRight.append(r.s()); k.depth.append(r.s())
        k.matches.append(r.i())
    }
    k.desc = r.bytes(32 * k.N)
    let nb = r.i()
    for _ in 0..<nb { let w = r.i(); let v = r.d(); k.bow.append((w, v)) }
    let nf = r.i()
    for _ in 0..<nf { let w = r.i(); k.feat.append((w, r.ids())) }
    let nc = r.i()
    for _ in 0..<nc {
        let nr = r.i()
        var col: [[Int]] = []
        for _ in 0..<nr { col.append(r.ids()) }
        k.grid.append(col)
    }
    let ncn = r.i()
    for _ in 0..<ncn { let a = r.i(); let w = r.i(); k.conn.append((a, w)) }
    let no = r.i()
    for _ in 0..<no { let a = r.i(); let w = r.i(); k.ordered.append((a, w)) }
    k.parent = r.i(); k.children = r.ids(); k.loops = r.ids(); k.merges = r.ids()
    return k
}
func readMP(_ r: Reader) -> MPDump {
    r.tag("MAPPOINT")
    var p = MPDump()
    p.id = r.i(); p.firstKF = r.i(); p.firstFrame = r.i(); p.nObs = r.i(); p.bad = r.i(); p.mapRank = r.i(); p.originMapId = r.i()
    p.pos = r.fs(3); p.normal = r.fs(3); p.minD = r.s(); p.maxD = r.s()
    p.desc = r.bytes(32)
    p.ref = r.i(); p.replaced = r.i(); p.visible = r.i(); p.found = r.i(); p.trackScaleLevel = r.i()
    let n = r.i()
    for _ in 0..<n { let a = r.i(); let b = r.i(); let c = r.i(); p.obs.append((a, b, c)) }
    return p
}
func readDump(_ path: String) -> Dump {
    guard let r = Reader(path) else { fail("cannot read \(path)") }
    r.tag("OLCDMP02")
    var d = Dump()
    d.sensor = r.i()
    d.statics = r.fs(12)
    d.gridCols = r.i(); d.gridRows = r.i()
    d.nextKF = r.i(); d.nextMP = r.i(); d.nextMap = r.i()
    d.camType = r.i()
    d.cam = r.fs(r.i())
    if d.camType == 1 { d.camPrecision = r.s() }
    d.nLevels = r.i(); d.sf = r.s(); d.lsf = r.s()
    for _ in 0..<d.nLevels { d.f.append(r.s()); d.s2.append(r.s()); d.is2.append(r.s()) }
    d.K = r.fs(9)
    d.fixScale = r.i(); d.lastKF = r.i()
    let nMaps = r.i()
    d.atlas = readAtlas(r, nMaps)
    let nk = r.i()
    d.kfs = (0..<nk).map { _ in readKF(r) }
    let nm = r.i()
    d.mps = (0..<nm).map { _ in readMP(r) }
    r.tag("KFDB____")
    d.kfdbSize = r.i()
    let nw = r.i()
    for _ in 0..<nw { let w = r.i(); d.kfdb.append((w, r.ids())) }
    d.orderOK = r.i()
    r.tag("END_DUMP")
    return d
}

// MARK: - cases.bin

struct Sim3D { var v: [Double] }   // q x y z w, t x y z, s
func readSim3(_ r: Reader) -> Sim3D { Sim3D(v: r.ds(8)) }
func toG2o(_ s: Sim3D) -> g2o.Sim3 {
    g2o.Sim3(Quaterniond(w: s.v[3], x: s.v[0], y: s.v[1], z: s.v[2]), Vector3d(s.v[4], s.v[5], s.v[6]), s.v[7])
}
func flat(_ S: g2o.Sim3) -> [Double] {
    let q = S.rotation(), t = S.translation()
    return [q.x, q.y, q.z, q.w, t.x, t.y, t.z, S.scale()]
}

struct TestCase {
    var name = ""
    var seed = 0
    var opts = 0      // oracle bits: 4 seqall_loaded, 8 *_gbarun
    var eraseFromDB: [Int] = [], notErase: [Int] = []
    var loopCoinc = 0, loopNotFound = 0, loopLastCur = -1, loopMatched = -1
    var loopSlw = Sim3D(v: []), loopScw = Sim3D(v: [])
    var loopMPs: [Int] = [], loopMatchedMPs: [Int] = [], loopMapPoints: [Int] = []
    var mergeMatched = -1
    var mergeScw = Sim3D(v: [])
    var currentKF = -1
    var steps: [(Int, Int)] = []
}
let OP_RUN = 1, OP_MERGELOCAL = 2, OP_CORRECTLOOP = 3

func readCases(_ path: String) -> [TestCase] {
    guard let r = Reader(path) else { fail("cannot read \(path)") }
    r.tag("OLCCAS02")
    let n = r.i()
    var cs: [TestCase] = []
    for _ in 0..<n {
        var c = TestCase()
        c.name = String(decoding: r.bytes(r.i()), as: UTF8.self)
        c.seed = r.i(); c.opts = r.i()
        c.eraseFromDB = r.ids(); c.notErase = r.ids()
        c.loopCoinc = r.i(); c.loopNotFound = r.i(); c.loopLastCur = r.i(); c.loopMatched = r.i()
        c.loopSlw = readSim3(r); c.loopScw = readSim3(r)
        c.loopMPs = r.ids(); c.loopMatchedMPs = r.ids(); c.loopMapPoints = r.ids()
        c.mergeMatched = r.i(); c.mergeScw = readSim3(r); c.currentKF = r.i()
        let ns = r.i()
        for _ in 0..<ns { let a = r.i(); let b = r.i(); c.steps.append((a, b)) }
        cs.append(c)
    }
    return cs
}

// MARK: - records (the same field sequence from the C++ result and from the Swift objects)

enum Val {
    case i(Int)
    case ids([Int])
    case fv([Float])
    case dv([Double])
    case bytes([UInt8])
}
struct Field { let name: String; let val: Val }
typealias Rec = [Field]

// The loop closer's state, in the order of writeLCState (oracle.cpp).
func readLCState(_ r: Reader) -> Rec {
    r.tag("LCSTATE_")
    var f: Rec = []
    func I(_ n: String) { f.append(Field(name: n, val: .i(r.i()))) }
    func L(_ n: String) { f.append(Field(name: n, val: .ids(r.ids()))) }
    func S(_ n: String) { f.append(Field(name: n, val: .dv(r.ds(8)))) }
    I("mbLoopDetected"); I("mnLoopNumCoincidences"); I("mnLoopNumNotFound"); I("mpLoopLastCurrentKF"); I("mpLoopMatchedKF")
    S("mg2oLoopSlw"); S("mg2oLoopScw"); L("mvpLoopMPs"); L("mvpLoopMatchedMPs")
    I("mbMergeDetected"); I("mnMergeNumCoincidences"); I("mnMergeNumNotFound"); I("mpMergeLastCurrentKF"); I("mpMergeMatchedKF")
    S("mg2oMergeSlw"); S("mg2oMergeSmw"); S("mg2oMergeScw"); S("mSold_new")
    L("mvpMergeMPs"); L("mvpMergeMatchedMPs"); L("mvpMergeConnectedKFs")
    I("mpCurrentKF"); I("mpLastCurrentKF"); L("mvpLoopMapPoints"); L("mvpCurrentConnectedKFs")
    I("mnNumCorrection"); I("mnCorrectionGBA"); I("mbRunningGBA"); I("mbFinishedGBA"); I("mLastLoopKFid"); I("queue")
    I("mpLastMap"); I("mnFullBAIdx"); I("mbStopGBA")
    return f
}

func idOf(_ k: KeyFrame?) -> Int { k?.mnId ?? -1 }
func idOf(_ p: MapPoint?) -> Int { p?.mnId ?? -1 }

func lcState(_ lc: LoopClosing, _ w: SwiftWorld) -> Rec {
    var f: Rec = []
    func I(_ n: String, _ v: Int) { f.append(Field(name: n, val: .i(v))) }
    func B(_ n: String, _ v: Bool) { f.append(Field(name: n, val: .i(v ? 1 : 0))) }
    func L(_ n: String, _ v: [Int]) { f.append(Field(name: n, val: .ids(v))) }
    func S(_ n: String, _ v: g2o.Sim3) { f.append(Field(name: n, val: .dv(flat(v)))) }
    B("mbLoopDetected", lc.mbLoopDetected); I("mnLoopNumCoincidences", lc.mnLoopNumCoincidences)
    I("mnLoopNumNotFound", lc.mnLoopNumNotFound); I("mpLoopLastCurrentKF", idOf(lc.mpLoopLastCurrentKF))
    I("mpLoopMatchedKF", idOf(lc.mpLoopMatchedKF))
    S("mg2oLoopSlw", lc.mg2oLoopSlw); S("mg2oLoopScw", lc.mg2oLoopScw)
    L("mvpLoopMPs", lc.mvpLoopMPs.map { idOf($0) }); L("mvpLoopMatchedMPs", lc.mvpLoopMatchedMPs.map { idOf($0) })
    B("mbMergeDetected", lc.mbMergeDetected); I("mnMergeNumCoincidences", lc.mnMergeNumCoincidences)
    I("mnMergeNumNotFound", lc.mnMergeNumNotFound); I("mpMergeLastCurrentKF", idOf(lc.mpMergeLastCurrentKF))
    I("mpMergeMatchedKF", idOf(lc.mpMergeMatchedKF))
    S("mg2oMergeSlw", lc.mg2oMergeSlw); S("mg2oMergeSmw", lc.mg2oMergeSmw); S("mg2oMergeScw", lc.mg2oMergeScw)
    S("mSold_new", lc.mSold_new)
    L("mvpMergeMPs", lc.mvpMergeMPs.map { idOf($0) }); L("mvpMergeMatchedMPs", lc.mvpMergeMatchedMPs.map { idOf($0) })
    L("mvpMergeConnectedKFs", lc.mvpMergeConnectedKFs.map { $0.mnId })
    I("mpCurrentKF", idOf(lc.mpCurrentKF)); I("mpLastCurrentKF", idOf(lc.mpLastCurrentKF))
    L("mvpLoopMapPoints", lc.mvpLoopMapPoints.map { idOf($0) }); L("mvpCurrentConnectedKFs", lc.mvpCurrentConnectedKFs.map { $0.mnId })
    I("mnNumCorrection", lc.mnNumCorrection); I("mnCorrectionGBA", lc.mnCorrectionGBA)
    B("mbRunningGBA", lc.mbRunningGBA); B("mbFinishedGBA", lc.mbFinishedGBA); I("mLastLoopKFid", lc.mLastLoopKFid)
    I("queue", lc.mlpLoopKeyFrameQueue.count)
    I("mpLastMap", lc.mpLastMap.map { w.rankOf($0) } ?? -1)
    B("mnFullBAIdx", lc.mnFullBAIdx); B("mbStopGBA", lc.mbStopGBA.value)
    return f
}

// The atlas, in the order of writeWorld (oracle.cpp): one record for the atlas, one per keyframe,
// one per map point, one for the inverted file.
func readMapDefRec(_ r: Reader) -> Rec {
    let m = readMapDef(r)
    return mapDefRec(m)
}
func mapDefRec(_ m: MapDef) -> Rec {
    let p = "map\(m.rank)."
    var f: Rec = []
    for (n, v) in [("rank", m.rank), ("mnId", m.id), ("mnInitKFid", m.initKFid), ("mnMaxKFid", m.maxKFid), ("imuInit", m.imuInit),
                   ("inertial", m.inertial), ("BA1", m.ba1), ("BA2", m.ba2), ("bad", m.bad), ("inUse", m.inUse),
                   ("bigChange", m.bigChange), ("mapChange", m.mapChange), ("mapChangeNotified", m.mapChangeNotified), ("fail", m.fail),
                   ("kfInitial", m.kfInitial), ("kfLowerID", m.kfLower), ("firstRegion", m.firstRegion)] {
        f.append(Field(name: p + n, val: .i(v)))
    }
    f.append(Field(name: p + "origins", val: .ids(m.origins)))
    f.append(Field(name: p + "keyframes", val: .ids(m.kfs)))
    f.append(Field(name: p + "mappoints", val: .ids(m.mps)))
    f.append(Field(name: p + "refMPs", val: .ids(m.refMPs)))
    return f
}
func atlasRec(_ a: AtlasDef) -> Rec {
    var f: Rec = [Field(name: "atlas.current", val: .i(a.current)), Field(name: "atlas.lastInitKFid", val: .i(a.lastInitKFid)),
                  Field(name: "atlas.maps", val: .ids(a.maps)), Field(name: "atlas.badMaps", val: .ids(a.bad))]
    for m in a.defs { f += mapDefRec(m) }
    return f
}

struct World {
    var atlas: Rec = []
    var kfs: [Rec] = []
    var mps: [Rec] = []
    var kfdb: Rec = []
}

func readKFState(_ r: Reader) -> Rec {
    var f: Rec = []
    let id = r.i()
    let p = "kf\(id)."
    func I(_ n: String) { f.append(Field(name: p + n, val: .i(r.i()))) }
    func F(_ n: String, _ k: Int) { f.append(Field(name: p + n, val: .fv(r.fs(k)))) }
    func L(_ n: String) { f.append(Field(name: p + n, val: .ids(r.ids()))) }
    I("bad"); I("notErase"); I("toBeErased"); I("firstConnection"); I("map"); I("bImu")
    F("Tcw", 7); F("Tcp", 7); F("Vw", 3); I("hasVelocity"); F("bias", 6)
    F("TcwGBA", 7); F("TcwBefGBA", 7); I("mnBAGlobalForKF"); F("VwbGBA", 3); F("BiasGBA", 6)
    F("TcwMerge", 7); F("TcwBefMerge", 7); F("TwcBefMerge", 7); F("VwbMerge", 3)
    I("mnMergeCorrectedForKF"); F("mfScale", 1); I("mnBALocalForMerge"); I("mnBALocalForKF"); I("mnBAFixedForKF")
    I("mnPlaceRecognitionQuery"); I("mnPlaceRecognitionWords"); F("mPlaceRecognitionScore", 1); I("mbCurrentPlaceRecognition")
    let n = r.i()
    f.append(Field(name: p + "mvpMapPoints", val: .ids((0..<n).map { _ in r.i() })))
    var conn: [Int] = []
    for _ in 0..<r.i() { conn.append(r.i()); conn.append(r.i()) }
    f.append(Field(name: p + "connections", val: .ids(conn)))
    var ord: [Int] = []
    for _ in 0..<r.i() { ord.append(r.i()); ord.append(r.i()) }
    f.append(Field(name: p + "orderedConnections", val: .ids(ord)))
    I("parent"); L("children"); L("loopEdges"); L("mergeEdges")
    return f
}

func readMPState(_ r: Reader) -> Rec {
    var f: Rec = []
    let id = r.i()
    let p = "mp\(id)."
    func I(_ n: String) { f.append(Field(name: p + n, val: .i(r.i()))) }
    func F(_ n: String, _ k: Int) { f.append(Field(name: p + n, val: .fv(r.fs(k)))) }
    I("bad"); I("map"); I("nObs"); I("mnVisible"); I("mnFound")
    F("pos", 3); F("normal", 3); F("minDistance", 1); F("maxDistance", 1)
    f.append(Field(name: p + "descriptor", val: .bytes(r.bytes(32))))
    I("refKF"); I("replaced")
    F("PosGBA", 3); I("mnBAGlobalForKF"); I("mnCorrectedByKF"); I("mnCorrectedReference")
    F("PosMerge", 3); F("NormalVectorMerge", 3); I("mnBALocalForMerge")
    var obs: [Int] = []
    for _ in 0..<r.i() { obs.append(r.i()); obs.append(r.i()); obs.append(r.i()) }
    f.append(Field(name: p + "observations", val: .ids(obs)))
    return f
}

func readKFDBRec(_ r: Reader) -> Rec {
    r.tag("KFDBSTAT")
    let nw = r.i()
    var f: Rec = []
    for _ in 0..<nw { let w = r.i(); f.append(Field(name: "kfdb.word\(w)", val: .ids(r.ids()))) }
    return f
}

struct CaseResult { var steps: [Rec] = []; var world = World(); var orderOK = 0 }

func readResult(_ path: String, _ nMaps: Int) -> CaseResult {
    guard let r = Reader(path) else { fail("cannot read \(path)") }
    r.tag("OLCRES01")
    var res = CaseResult()
    let ns = r.i()
    for _ in 0..<ns { res.steps.append(readLCState(r)) }
    res.world.atlas = atlasRec(readAtlas(r, nMaps))
    r.tag("KFSTATE_")
    let nk = r.i()
    res.world.kfs = (0..<nk).map { _ in readKFState(r) }
    r.tag("MPSTATE_")
    let nm = r.i()
    res.world.mps = (0..<nm).map { _ in readMPState(r) }
    res.world.kfdb = readKFDBRec(r)
    res.orderOK = r.i()
    r.tag("END_RES_")
    return res
}

// MARK: - the Swift atlas

func se3f(_ v: [Float]) -> Sophus.SE3f {
    var T = Sophus.SE3f()
    T.so3_.q = Quaternionf(w: v[3], x: v[0], y: v[1], z: v[2])
    T.t = Vector3f(v[4], v[5], v[6])
    return T
}
func flat(_ T: Sophus.SE3f) -> [Float] { [T.so3_.q.x, T.so3_.q.y, T.so3_.q.z, T.so3_.q.w, T.t.x, T.t.y, T.t.z] }
func v3(_ v: [Float]) -> Vector3f { Vector3f(v[0], v[1], v[2]) }
func flat(_ v: Vector3f) -> [Float] { [v.x, v.y, v.z] }
func m3f(_ v: [Float]) -> Matrix3f {
    var m = Matrix3f()
    for c in 0..<3 { for r in 0..<3 { m[r: r, c: c] = v[c * 3 + r] } }
    return m
}
func bias(_ v: [Float]) -> IMU.Bias { IMU.Bias(v[0], v[1], v[2], v[3], v[4], v[5]) }
func flat(_ b: IMU.Bias) -> [Float] { [b.bax, b.bay, b.baz, b.bwx, b.bwy, b.bwz] }
func calib(_ c: CalibDump) -> IMU.Calib {
    var k = IMU.Calib()
    k.mTcb = se3f(c.Tcb); k.mTbc = se3f(c.Tbc); k.Cov = c.Cov; k.CovWalk = c.CovWalk; k.mbIsSet = c.isSet != 0
    return k
}
func preint(_ p: PIDump) -> IMU.Preintegrated {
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

final class SwiftWorld {
    var maps: [Map] = []                  // by rank
    var kfById: [Int: KeyFrame] = [:]
    var mpById: [Int: MapPoint] = [:]
    var kfIds: [Int] = []
    var mpIds: [Int] = []
    var atlas: Atlas!
    var kfdb: KeyFrameDatabase!
    func rankOf(_ m: Map) -> Int { m.mnCreationId }
}

func buildWorld(_ d: Dump, _ voc: ORBVocabulary) -> SwiftWorld {
    let w = SwiftWorld()
    Frame.fx = d.statics[0]; Frame.fy = d.statics[1]; Frame.cx = d.statics[2]; Frame.cy = d.statics[3]
    Frame.invfx = d.statics[4]; Frame.invfy = d.statics[5]
    Frame.mfGridElementWidthInv = d.statics[6]; Frame.mfGridElementHeightInv = d.statics[7]
    Frame.mnMinX = d.statics[8]; Frame.mnMinY = d.statics[9]; Frame.mnMaxX = d.statics[10]; Frame.mnMaxY = d.statics[11]
    Frame.mbInitialComputations = false
    precondition(d.gridCols == FRAME_GRID_COLS && d.gridRows == FRAME_GRID_ROWS)

    let atlas = Atlas(0)
    let kfdb = KeyFrameDatabase(voc)
    w.atlas = atlas; w.kfdb = kfdb
    atlas.mpKeyFrameDB = kfdb
    atlas.mpORBVocabulary = voc
    // maps, in creation (rank) order
    for m in d.atlas.defs {
        let map = Map()
        map.mnId = m.id
        map.mnCreationId = m.rank
        map.mnInitKFid = m.initKFid; map.mnMaxKFid = m.maxKFid
        map.mbImuInitialized = m.imuInit != 0; map.mbIsInertial = m.inertial != 0
        map.mbIMU_BA1 = m.ba1 != 0; map.mbIMU_BA2 = m.ba2 != 0; map.mbBad = m.bad != 0
        map.mIsInUse = m.inUse != 0; map.mnBigChangeIdx = m.bigChange; map.mnMapChange = m.mapChange
        map.mnMapChangeNotified = m.mapChangeNotified; map.mbFail = m.fail != 0
        w.maps.append(map)
    }
    let cam: GeometricCamera = d.camType == 0 ? Pinhole(d.cam) : KannalaBrandt8(d.cam, d.camPrecision)
    let dummyMap = Map()
    var K = Matrix3f()
    for r in 0..<3 { for c in 0..<3 { K[r: r, c: c] = d.K[r * 3 + c] } }
    // keyframes
    for k in d.kfs {
        let F = Frame()
        F.mnId = k.frameId; F.mTimeStamp = k.ts
        F.mbf = k.mbf; F.mb = k.mb; F.mThDepth = k.thDepth
        F.N = k.N; F.mvKeys = k.keys; F.mvKeysUn = k.keysUn; F.mvuRight = k.uRight; F.mvDepth = k.depth
        F.mDescriptors = k.desc
        var bow = DBoW2.BowVector()
        for (wd, v) in k.bow { bow.addWeight(wd, v) }
        F.mBowVec = bow
        var fv = DBoW2.FeatureVector()
        for (nd, l) in k.feat { for x in l { fv.addFeature(nd, x) } }
        F.mFeatVec = fv
        F.mnScaleLevels = d.nLevels; F.mfScaleFactor = d.sf; F.mfLogScaleFactor = d.lsf
        F.mvScaleFactors = d.f; F.mvInvScaleFactors = d.f.map { 1 / $0 }
        F.mvLevelSigma2 = d.s2; F.mvInvLevelSigma2 = d.is2
        F.mK_ = K
        F.mImuCalib = calib(k.calib)
        F.mpImuPreintegrated = k.pi.map { preint($0) }
        F.mvpMapPoints = [MapPoint?](repeating: nil, count: k.N)
        F.mpORBvocabulary = voc
        F.mDistCoef = k.dist
        F.mpCamera = cam
        F.Nleft = -1
        var grid = [[Int]](repeating: [], count: FRAME_GRID_COLS * FRAME_GRID_ROWS)
        for i in 0..<k.grid.count { for j in 0..<k.grid[i].count { grid[i * FRAME_GRID_ROWS + j] = k.grid[i][j] } }
        F.mGrid = grid
        F.mImuBias = bias(k.bias)
        F.SetPose(se3f(k.pose))
        KeyFrame.nNextId = k.id
        let map = k.mapRank >= 0 ? w.maps[k.mapRank] : dummyMap
        let kf = KeyFrame(F, map, kfdb)
        precondition(kf.mnId == k.id)
        if k.mapRank < 0 { kf.mpMap = nil }
        kf.bImu = k.bImu != 0
        kf.mnOriginMapId = k.originMapId
        kf.SetPose(se3f(k.pose))
        kf.mTcp = se3f(k.tcp)
        kf.mVw = v3(k.vel); kf.mbHasVelocity = k.hasVel != 0
        kf.mImuBias = bias(k.bias)
        kf.mbBad = k.bad != 0; kf.mbNotErase = k.notErase != 0; kf.mbToBeErased = k.toBeErased != 0
        kf.mbFirstConnection = k.firstConn != 0
        w.kfById[k.id] = kf
        w.kfIds.append(k.id)
    }
    // map points
    for p in d.mps {
        MapPoint.nNextId = p.id
        let map = p.mapRank >= 0 ? w.maps[p.mapRank] : dummyMap
        let mp = MapPoint(v3(p.pos), w.kfById[p.ref] ?? w.kfById[d.kfs[0].id]!, map)
        precondition(mp.mnId == p.id)
        if p.mapRank < 0 { mp.mpMap = nil }
        mp.mpRefKF = p.ref >= 0 ? w.kfById[p.ref]! : nil
        mp.mnFirstKFid = p.firstKF; mp.mnFirstFrame = p.firstFrame; mp.nObs = p.nObs
        mp.mbBad = p.bad != 0; mp.mnOriginMapId = p.originMapId
        mp.mNormalVector = v3(p.normal); mp.mfMinDistance = p.minD; mp.mfMaxDistance = p.maxD
        mp.mDescriptor = p.desc
        mp.mnVisible = p.visible; mp.mnFound = p.found; mp.mnTrackScaleLevel = p.trackScaleLevel
        for (kid, a, b) in p.obs { mp.mObservations[w.kfById[kid]!] = (a, b) }
        w.mpById[p.id] = mp
        w.mpIds.append(p.id)
    }
    for p in d.mps where p.replaced >= 0 { w.mpById[p.id]!.mpReplaced = w.mpById[p.replaced]! }
    // keyframe links
    for k in d.kfs {
        let kf = w.kfById[k.id]!
        for i in 0..<k.N where k.matches[i] >= 0 { kf.mvpMapPoints[i] = w.mpById[k.matches[i]]! }
        for (c, wt) in k.conn { kf.mConnectedKeyFrameWeights[w.kfById[c]!] = wt }
        kf.mvpOrderedConnectedKeyFrames = k.ordered.map { w.kfById[$0.0]! }
        kf.mvOrderedWeights = k.ordered.map { $0.1 }
        kf.mpParent = k.parent >= 0 ? w.kfById[k.parent]! : nil
        for c in k.children { kf.mspChildrens.insert(w.kfById[c]!) }
        for c in k.loops { kf.mspLoopEdges.insert(w.kfById[c]!) }
        for c in k.merges { kf.mspMergeEdges.insert(w.kfById[c]!) }
        kf.mPrevKF = k.prev >= 0 ? w.kfById[k.prev]! : nil
        kf.mNextKF = k.next >= 0 ? w.kfById[k.next]! : nil
    }
    // map contents
    for m in d.atlas.defs {
        let map = w.maps[m.rank]
        for id in m.kfs { map.mspKeyFrames.insert(w.kfById[id]!) }
        for id in m.mps { map.mspMapPoints.insert(w.mpById[id]!) }
        map.mvpKeyFrameOrigins = m.origins.map { w.kfById[$0]! }
        map.mpKFinitial = m.kfInitial >= 0 ? w.kfById[m.kfInitial]! : nil
        map.mpKFlowerID = m.kfLower >= 0 ? w.kfById[m.kfLower]! : nil
        map.mpFirstRegionKF = m.firstRegion >= 0 ? w.kfById[m.firstRegion]! : nil
        map.mvpReferenceMapPoints = m.refMPs.map { $0 >= 0 ? w.mpById[$0]! : nil }
    }
    atlas.mspMaps = RefSet<Map>()
    for r in d.atlas.maps { atlas.mspMaps.insert(w.maps[r]) }
    atlas.mspBadMaps = RefSet<Map>()
    for r in d.atlas.bad { atlas.mspBadMaps.insert(w.maps[r]) }
    atlas.mpCurrentMap = d.atlas.current >= 0 ? w.maps[d.atlas.current] : nil
    atlas.mnLastInitKFidMap = d.atlas.lastInitKFid
    // inverted file
    for (wd, l) in d.kfdb { kfdb.mvInvertedFile[wd] = l.map { w.kfById[$0]! } }
    KeyFrame.nNextId = d.nextKF
    MapPoint.nNextId = d.nextMP
    Map.nNextId = d.nextMap
    return w
}

func worldOf(_ w: SwiftWorld) -> World {
    var out = World()
    var a = AtlasDef()
    a.current = w.atlas.mpCurrentMap.map { w.rankOf($0) } ?? -1
    a.lastInitKFid = w.atlas.mnLastInitKFidMap
    a.maps = w.atlas.mspMaps.array.map { w.rankOf($0) }
    a.bad = w.atlas.mspBadMaps.array.map { w.rankOf($0) }
    for (r, map) in w.maps.enumerated() {
        var m = MapDef()
        m.rank = r; m.id = map.mnId; m.initKFid = map.mnInitKFid; m.maxKFid = map.mnMaxKFid
        m.imuInit = map.mbImuInitialized ? 1 : 0; m.inertial = map.mbIsInertial ? 1 : 0
        m.ba1 = map.mbIMU_BA1 ? 1 : 0; m.ba2 = map.mbIMU_BA2 ? 1 : 0; m.bad = map.mbBad ? 1 : 0
        m.inUse = map.mIsInUse ? 1 : 0; m.bigChange = map.mnBigChangeIdx; m.mapChange = map.mnMapChange
        m.mapChangeNotified = map.mnMapChangeNotified; m.fail = map.mbFail ? 1 : 0
        m.kfInitial = idOf(map.mpKFinitial); m.kfLower = idOf(map.mpKFlowerID); m.firstRegion = idOf(map.mpFirstRegionKF)
        m.origins = map.mvpKeyFrameOrigins.map { $0.mnId }
        m.kfs = map.mspKeyFrames.array.map { $0.mnId }
        m.mps = map.mspMapPoints.array.map { $0.mnId }
        m.refMPs = map.mvpReferenceMapPoints.map { idOf($0) }
        a.defs.append(m)
    }
    out.atlas = atlasRec(a)
    for id in w.kfIds {
        let k = w.kfById[id]!
        let p = "kf\(id)."
        var f: Rec = []
        func I(_ n: String, _ v: Int) { f.append(Field(name: p + n, val: .i(v))) }
        func B(_ n: String, _ v: Bool) { f.append(Field(name: p + n, val: .i(v ? 1 : 0))) }
        func F(_ n: String, _ v: [Float]) { f.append(Field(name: p + n, val: .fv(v))) }
        func L(_ n: String, _ v: [Int]) { f.append(Field(name: p + n, val: .ids(v))) }
        B("bad", k.mbBad); B("notErase", k.mbNotErase); B("toBeErased", k.mbToBeErased); B("firstConnection", k.mbFirstConnection)
        I("map", k.mpMap.map { w.rankOf($0) } ?? -1); B("bImu", k.bImu)
        F("Tcw", flat(k.GetPose())); F("Tcp", flat(k.mTcp)); F("Vw", flat(k.mVw)); B("hasVelocity", k.mbHasVelocity); F("bias", flat(k.mImuBias))
        F("TcwGBA", flat(k.mTcwGBA)); F("TcwBefGBA", flat(k.mTcwBefGBA)); I("mnBAGlobalForKF", k.mnBAGlobalForKF)
        F("VwbGBA", flat(k.mVwbGBA)); F("BiasGBA", flat(k.mBiasGBA))
        F("TcwMerge", flat(k.mTcwMerge)); F("TcwBefMerge", flat(k.mTcwBefMerge)); F("TwcBefMerge", flat(k.mTwcBefMerge))
        F("VwbMerge", flat(k.mVwbMerge))
        I("mnMergeCorrectedForKF", k.mnMergeCorrectedForKF); F("mfScale", [k.mfScale]); I("mnBALocalForMerge", k.mnBALocalForMerge)
        I("mnBALocalForKF", k.mnBALocalForKF); I("mnBAFixedForKF", k.mnBAFixedForKF)
        I("mnPlaceRecognitionQuery", k.mnPlaceRecognitionQuery); I("mnPlaceRecognitionWords", k.mnPlaceRecognitionWords)
        F("mPlaceRecognitionScore", [k.mPlaceRecognitionScore]); B("mbCurrentPlaceRecognition", k.mbCurrentPlaceRecognition)
        L("mvpMapPoints", k.mvpMapPoints.map { idOf($0) })
        var conn: [Int] = []
        for i in 0..<k.mConnectedKeyFrameWeights.count {
            let e = k.mConnectedKeyFrameWeights.element(at: i)
            conn.append(e.key.mnId); conn.append(e.value)
        }
        L("connections", conn)
        var ord: [Int] = []
        for j in 0..<k.mvpOrderedConnectedKeyFrames.count { ord.append(k.mvpOrderedConnectedKeyFrames[j].mnId); ord.append(k.mvOrderedWeights[j]) }
        L("orderedConnections", ord)
        I("parent", idOf(k.mpParent)); L("children", k.mspChildrens.array.map { $0.mnId })
        L("loopEdges", k.mspLoopEdges.array.map { $0.mnId }); L("mergeEdges", k.mspMergeEdges.array.map { $0.mnId })
        out.kfs.append(f)
    }
    for id in w.mpIds {
        let m = w.mpById[id]!
        let p = "mp\(id)."
        var f: Rec = []
        func I(_ n: String, _ v: Int) { f.append(Field(name: p + n, val: .i(v))) }
        func B(_ n: String, _ v: Bool) { f.append(Field(name: p + n, val: .i(v ? 1 : 0))) }
        func F(_ n: String, _ v: [Float]) { f.append(Field(name: p + n, val: .fv(v))) }
        B("bad", m.mbBad); I("map", m.mpMap.map { w.rankOf($0) } ?? -1); I("nObs", m.nObs); I("mnVisible", m.mnVisible); I("mnFound", m.mnFound)
        F("pos", flat(m.mWorldPos)); F("normal", flat(m.mNormalVector)); F("minDistance", [m.mfMinDistance]); F("maxDistance", [m.mfMaxDistance])
        f.append(Field(name: p + "descriptor", val: .bytes(m.mDescriptor)))
        I("refKF", idOf(m.mpRefKF)); I("replaced", idOf(m.mpReplaced))
        F("PosGBA", flat(m.mPosGBA)); I("mnBAGlobalForKF", m.mnBAGlobalForKF); I("mnCorrectedByKF", m.mnCorrectedByKF)
        I("mnCorrectedReference", m.mnCorrectedReference)
        F("PosMerge", flat(m.mPosMerge)); F("NormalVectorMerge", flat(m.mNormalVectorMerge)); I("mnBALocalForMerge", m.mnBALocalForMerge)
        var obs: [Int] = []
        for i in 0..<m.mObservations.count {
            let e = m.mObservations.element(at: i)
            obs.append(e.key.mnId); obs.append(e.value.0); obs.append(e.value.1)
        }
        f.append(Field(name: p + "observations", val: .ids(obs)))
        out.mps.append(f)
    }
    for (wd, l) in w.kfdb.mvInvertedFile.enumerated() where !l.isEmpty {
        out.kfdb.append(Field(name: "kfdb.word\(wd)", val: .ids(l.map { $0.mnId })))
    }
    return out
}

// MARK: - comparison

struct Stat { var n = 0, same = 0; var maxRel = 0.0; var worst = "" }

final class Cmp {
    var discreteDiffs: [String] = []
    var nDiscrete = 0
    var stats: [String: Stat] = [:]
    var order: [String] = []
    var firstFloatDiff = ""      // the first record (in comparison order) with a float that is not bit-identical
    var firstDiscreteDiff = ""
    var ctx = ""
    func key(_ name: String) -> String {
        // "kf12.Tcw" -> "kf.Tcw"; "mp7.pos" -> "mp.pos"; "map0.x" -> "map.x"
        guard let dot = name.firstIndex(of: ".") else { return name }
        let head = name[..<dot].prefix { $0.isLetter }
        return String(head) + String(name[dot...])
    }
    func float(_ name: String, _ a: [Double], _ b: [Double], _ bitSame: Bool) {
        let k = key(name)
        if stats[k] == nil { stats[k] = Stat(); order.append(k) }
        stats[k]!.n += 1
        if bitSame { stats[k]!.same += 1; return }
        if firstFloatDiff.isEmpty { firstFloatDiff = "\(ctx): \(name) Swift \(a) C++ \(b)" }
        var dn = 0.0, bn = 0.0
        for j in 0..<a.count { dn += (a[j] - b[j]) * (a[j] - b[j]); bn += b[j] * b[j] }
        var rel = bn > 0 ? (dn / bn).squareRoot() : dn.squareRoot()
        if rel.isNaN { rel = .infinity }
        if rel > stats[k]!.maxRel { stats[k]!.maxRel = rel; stats[k]!.worst = name }
    }
    func compare(_ sw: Rec, _ cpp: Rec, _ ctx: String) {
        self.ctx = ctx
        let nd = discreteDiffs.count
        defer { if firstDiscreteDiff.isEmpty && discreteDiffs.count > nd { firstDiscreteDiff = ctx } }
        if sw.count != cpp.count {
            discreteDiffs.append("\(ctx): \(sw.count) fields in Swift, \(cpp.count) in C++")
        }
        for j in 0..<min(sw.count, cpp.count) {
            let a = sw[j], b = cpp[j]
            if a.name != b.name { discreteDiffs.append("\(ctx): field \(a.name) vs \(b.name)"); return }
            switch (a.val, b.val) {
            case let (.i(x), .i(y)):
                nDiscrete += 1
                if x != y { discreteDiffs.append("\(a.name): Swift \(x), C++ \(y)") }
            case let (.ids(x), .ids(y)):
                nDiscrete += 1
                if x != y {
                    var at = 0
                    while at < min(x.count, y.count) && x[at] == y[at] { at += 1 }
                    discreteDiffs.append("\(a.name): Swift \(x.count) entries, C++ \(y.count); first difference at \(at): Swift \(at < x.count ? String(x[at]) : "-") C++ \(at < y.count ? String(y[at]) : "-")")
                }
            case let (.bytes(x), .bytes(y)):
                nDiscrete += 1
                if x != y { discreteDiffs.append("\(a.name): bytes differ") }
            case let (.fv(x), .fv(y)):
                let same = x.count == y.count && zip(x, y).allSatisfy { $0.bitPattern == $1.bitPattern || ($0.isNaN && $1.isNaN) }
                if x.count != y.count { discreteDiffs.append("\(a.name): length"); continue }
                float(a.name, x.map { Double($0) }, y.map { Double($0) }, same)
            case let (.dv(x), .dv(y)):
                let same = x.count == y.count && zip(x, y).allSatisfy { $0.bitPattern == $1.bitPattern || ($0.isNaN && $1.isNaN) }
                if x.count != y.count { discreteDiffs.append("\(a.name): length"); continue }
                float(a.name, x, y, same)
            default:
                discreteDiffs.append("\(a.name): kinds differ")
            }
        }
    }
    var allFloatsSame: Bool { stats.values.allSatisfy { $0.same == $0.n } }
    var maxRel: Double { stats.values.map { $0.maxRel }.max() ?? 0 }
}

// MARK: - main

setvbuf(stdout, nil, _IOLBF, 0)
var args = Array(CommandLine.arguments.dropFirst())
var verbose = false
var onlyCase = -1
if let i = args.firstIndex(of: "-v") { verbose = true; args.remove(at: i) }
var timesAll = false   // -times: the registerTimes replay for every faithful case (default: seqall only)
if let i = args.firstIndex(of: "-times") { timesAll = true; args.remove(at: i) }
var threadsAll = true   // the threads-mode replay (E9) for every faithful case; -nothreads: seqall only
if let i = args.firstIndex(of: "-nothreads") { threadsAll = false; args.remove(at: i) }
if let i = args.firstIndex(of: "-case") { onlyCase = Int(args[i + 1])!; args.removeSubrange(i...(i + 1)) }
guard args.count >= 3 else { print("usage: lc_check <ORBvoc.bin> <settings.yaml> <work folder> [-v] [-case <k>] [-times] [-nothreads]"); exit(2) }
let vocPath = args[0], yamlPath = args[1], wd = args[2]

let dump = readDump(wd + "/dump.bin")
let cases = readCases(wd + "/cases.bin")
guard let sensor = System.eSensor(rawValue: dump.sensor) else { fail("unknown sensor \(dump.sensor)") }
print("lc_check: dump with \(dump.atlas.defs.count) maps, \(dump.kfs.count) keyframes, \(dump.mps.count) map points; sensor \(sensor); "
      + "C++ address order == id order: \(dump.orderOK != 0 ? "yes" : "no"); \(cases.count) cases")
guard let sys = System(vocPath, yamlPath, sensor) else { fail("System could not be created") }
Verbose.SetTh(.VERBOSITY_NORMAL)
let voc = sys.mpVocabulary!
// The oracle draws once after tracking (whatever the sensor), so its generator's first-use flag is set and
// SeedRand(seed) takes effect in every case; draw once here for the same state (DUtilsRandom.swift: the
// first next() of a process reseeds with 1, as linux_rand.h does).
_ = DUtils.Random.next()
if dump.kfdbSize != voc.size() { fail("vocabulary size \(voc.size()) != \(dump.kfdbSize)") }

var allPass = true
let isImuSensor = sensor == .IMU_MONOCULAR || sensor == .IMU_STEREO || sensor == .IMU_RGBD

/// What one replay of a case gives.
struct Replay {
    var pass = false
    var line = ""
    var details: [String] = []
    var detections: [String] = []
    var runSteps = 0, correctLoops = 0, loopsByRun = 0, mergesByRun = 0, mergeLocals = 0
    var gbaThreads = 0, mapperFinished = false, gbaRunningAtEnd = false   // threads replay (E9)
    var baRanFloatOnly = false   // a BA ran, discrete values identical, floats beyond 1e-4
    var maxRel = 0.0
    var stats: [String: Stat] = [:], statOrder: [String] = []   // per quantity, Swift vs C++
    var lc: LoopClosing?
}

/// Replays case c on a freshly built Swift atlas and compares with the C++ result.
func replay(_ c: TestCase, _ res: CaseResult, threads: Bool = false) -> Replay {
    var R = Replay()
    let w = buildWorld(dump, voc)
    let lc = LoopClosing(w.atlas, w.kfdb, voc, dump.fixScale != 0, true)
    R.lc = lc
    lc.SetTracker(sys.mpTracker!)
    lc.SetLocalMapper(sys.mpLocalMapper!)
    sys.mpTracker!.mpLastKeyFrame = dump.lastKF >= 0 ? w.kfById[dump.lastKF] : nil
    DUtils.Random.SeedRand(c.seed)
    if c.opts & 4 != 0 {
        // seqall_loaded (E8): Atlas.PreSave + Atlas.PostLoad in place, as the oracle does (MapSerialization.swift).
        // The keyframes' camera must be one of the atlas' cameras (PostLoad finds it by id), as Tracking's
        // AddCamera makes it in a run.
        _ = w.atlas.AddCamera(w.kfById[w.kfIds[0]]!.mpCamera!)
        for m in w.maps where m.mnId != m.mnCreationId { fail("\(c.name): map id \(m.mnId) != creation rank \(m.mnCreationId)") }
        // The oracle's pre-clean (oracle.cpp runCase): the observations PreSave would erase are erased first, in
        // the same order (maps by id, their map points and observations by id, copies iterated).
        var nErased = 0
        for pM in w.atlas.mspMaps.array.sorted(by: { $0.GetId() < $1.GetId() }) {
            if pM.IsBad() || pM.GetAllKeyFrames().count == 0 { continue }
            for pMP in pM.mspMapPoints.array {
                if pMP.isBad() { continue }
                for (pKF, _) in pMP.GetObservations() {
                    if pKF.GetMap() !== pM || pKF.isBad() || !pM.mspKeyFrames.contains(pKF) { pMP.EraseObservation(pKF); nErased += 1 }
                }
            }
        }
        R.details.append("pre-clean: \(nErased) observations erased before PreSave")
        w.atlas.PreSave()
        w.atlas.PostLoad()
    }
    for id in c.eraseFromDB { w.kfdb.erase(w.kfById[id]!) }
    for id in c.notErase { w.kfById[id]!.SetNotErase() }
    lc.mnLoopNumCoincidences = c.loopCoinc; lc.mnLoopNumNotFound = c.loopNotFound
    lc.mpLoopLastCurrentKF = c.loopLastCur >= 0 ? w.kfById[c.loopLastCur] : nil
    lc.mpLoopMatchedKF = c.loopMatched >= 0 ? w.kfById[c.loopMatched] : nil
    lc.mg2oLoopSlw = toG2o(c.loopSlw); lc.mg2oLoopScw = toG2o(c.loopScw)
    lc.mvpLoopMPs = c.loopMPs.map { $0 >= 0 ? w.mpById[$0] : nil }
    lc.mvpLoopMatchedMPs = c.loopMatchedMPs.map { $0 >= 0 ? w.mpById[$0] : nil }
    lc.mvpLoopMapPoints = c.loopMapPoints.map { $0 >= 0 ? w.mpById[$0] : nil }
    lc.mpMergeMatchedKF = c.mergeMatched >= 0 ? w.kfById[c.mergeMatched] : nil
    lc.mg2oMergeScw = toG2o(c.mergeScw)
    lc.mpCurrentKF = c.currentKF >= 0 ? w.kfById[c.currentKF] : nil
    if c.opts & 8 != 0 { lc.mbRunningGBA = true; lc.mbFinishedGBA = false }   // *_gbarun (oracle.cpp makeCases)

    let cmp = Cmp()
    var gbaRan = false, weldingRan = false
    // E9 (threads): every CppMutex locks, LocalMapping runs its C++ thread loop (RunThread, idle: the dumped
    // mapper queue is empty) on a CppThread, so the loop closer's RequestStop / isStopped / Release handshakes
    // and the GBA's wait really go through the mapper thread; CorrectLoop / MergeLocal start the global BA on
    // mpThreadGBA, which is joined after the step, as the oracle joins the C++ GBA thread.
    let mapper = sys.mpLocalMapper!
    var mapperThread: CppThread? = nil
    var lastGBAThread: CppThread? = nil
    if threads {
        mapper.mbStopped = false; mapper.mbStopRequested = false; mapper.mbNotStop = false
        mapper.mbFinishRequested = false
        cppThreadsActive = true
        mapper.mbFinished = false   // set by RunThread too; here before any step can call Release
        mapperThread = CppThread(name: "lc_check.LocalMapping") { mapper.RunThread() }
    }
    for (si, s) in c.steps.enumerated() {
        let kf = w.kfById[s.1]!
        let corrBefore = lc.mnNumCorrection
        let mapsBefore = w.atlas.mspMaps.count
        switch s.0 {
        case OP_RUN: lc.InsertKeyFrame(kf); lc.Run(); R.runSteps += 1
        case OP_MERGELOCAL: lc.MergeLocal(); weldingRan = true; R.mergeLocals += 1
        case OP_CORRECTLOOP: lc.CorrectLoop(); R.correctLoops += 1
        default: fail("unknown step")
        }
        // (mpThreadGBA keeps pointing to the last GBA thread, as in the C++: count each thread once)
        if threads, let t = lc.mpThreadGBA, t !== lastGBAThread { t.join(); R.gbaThreads += 1; lastGBAThread = t }
        if lc.mnNumCorrection != corrBefore {
            R.detections.append("loop at KF \(kf.mnId) (matched \(idOf(lc.mpLoopMatchedKF)))")
            R.loopsByRun += 1; R.correctLoops += 1
        }
        if s.0 == OP_RUN && w.atlas.mspMaps.count != mapsBefore {
            R.detections.append("merge at KF \(kf.mnId) (maps \(mapsBefore) -> \(w.atlas.mspMaps.count))"); weldingRan = true
            R.mergesByRun += 1
            if !isImuSensor { R.mergeLocals += 1 }
        }
        // CorrectLoop (called directly or by Run after a detection) ends with a global BA in these maps
        if s.0 == OP_CORRECTLOOP || lc.mnNumCorrection != corrBefore { gbaRan = true }
        cmp.compare(lcState(lc, w), res.steps[si], "\(c.name) step \(si) (KF \(kf.mnId))")
    }
    if threads {
        mapper.RequestFinish()
        mapperThread!.join()
        R.mapperFinished = mapper.isFinished()
        R.gbaRunningAtEnd = lc.isRunningGBA()
        cppThreadsActive = false
        mapper.mbFinishRequested = false; mapper.mbFinished = true
        mapper.mbStopped = false; mapper.mbStopRequested = false
    }
    let sw = worldOf(w)
    cmp.compare(sw.atlas, res.world.atlas, "\(c.name) atlas")
    if sw.kfs.count != res.world.kfs.count || sw.mps.count != res.world.mps.count { fail("\(c.name): object counts differ") }
    for j in 0..<sw.kfs.count { cmp.compare(sw.kfs[j], res.world.kfs[j], "\(c.name) keyframe") }
    for j in 0..<sw.mps.count { cmp.compare(sw.mps[j], res.world.mps[j], "\(c.name) map point") }
    cmp.compare(sw.kfdb, res.world.kfdb, "\(c.name) inverted file")

    // After a global / welding BA the floats may agree to rounding only (header); everything else is bit-exact.
    let baRan = weldingRan || gbaRan
    let tol = baRan ? 1e-4 : 0.0
    let floatOK = baRan ? cmp.maxRel <= tol : cmp.allFloatsSame
    R.pass = cmp.discreteDiffs.isEmpty && floatOK && res.orderOK != 0
    R.maxRel = cmp.maxRel
    R.stats = cmp.stats; R.statOrder = cmp.order
    R.baRanFloatOnly = baRan && !floatOK && cmp.discreteDiffs.isEmpty && res.orderOK != 0
    R.line = "\(c.steps.count) steps\(R.detections.isEmpty ? "" : "; " + R.detections.joined(separator: ", ")); "
          + "\(cmp.nDiscrete) discrete values, \(cmp.discreteDiffs.count) differ; floats \(cmp.allFloatsSame ? "all bit-identical" : String(format: "max rel diff %.3g", cmp.maxRel))"
          + (baRan ? " (BA ran: tolerance 1e-4)" : " (no BA: bit-exact required)")
    if !cmp.firstDiscreteDiff.isEmpty { R.details.append("first discrete difference in: \(cmp.firstDiscreteDiff)") }
    if !cmp.firstFloatDiff.isEmpty { R.details.append("first float difference: \(cmp.firstFloatDiff)") }
    for d in cmp.discreteDiffs.prefix(verbose ? 200 : 12) { R.details.append("DIFF \(d)") }
    if cmp.discreteDiffs.count > (verbose ? 200 : 12) { R.details.append("... \(cmp.discreteDiffs.count) differences") }
    if verbose || !cmp.allFloatsSame {
        for k in cmp.order {
            let s = cmp.stats[k]!
            if verbose || s.same != s.n {
                R.details.append(String(format: "%-28@ %7d values, %7d bit-identical, max rel diff %.3g  %@", k as NSString, s.n, s.same, s.maxRel, s.worst as NSString))
            }
        }
    }
    if res.orderOK == 0 { R.details.append("the C++ containers did not iterate in id order (arena): not comparable") }
    return R
}

/// E10: the REGISTER_TIMES statistics of a replay with OrbSlamOptions.registerTimes: one entry where the C++
/// pushes one (LoopClosing.cc), so the counts follow from what the replay did.
func timesCheck(_ R: Replay) -> [String] {
    guard let lc = R.lc else { return ["no loop closer"] }
    var bad: [String] = []
    func eq(_ name: String, _ a: Int, _ b: Int) { if a != b { bad.append("\(name) \(a), expected \(b)") } }
    eq("vdPRTotal_ms.count", lc.vdPRTotal_ms.count, R.runSteps)
    if lc.vdEstSim3_ms.count > lc.vdPRTotal_ms.count { bad.append("vdEstSim3_ms.count > vdPRTotal_ms.count") }
    if lc.vdDataQuery_ms.count > lc.vdEstSim3_ms.count { bad.append("vdDataQuery_ms.count > vdEstSim3_ms.count") }
    eq("nLoop", lc.nLoop, R.loopsByRun); eq("vdLoopTotal_ms.count", lc.vdLoopTotal_ms.count, R.loopsByRun)
    eq("vdLoopFusion_ms.count", lc.vdLoopFusion_ms.count, R.correctLoops); eq("vdLoopOptEss_ms.count", lc.vdLoopOptEss_ms.count, R.correctLoops)
    eq("nMerges", lc.nMerges, R.mergesByRun); eq("vdMergeTotal_ms.count", lc.vdMergeTotal_ms.count, R.mergesByRun)
    for (n, v) in [("vdMergeMaps_ms", lc.vdMergeMaps_ms.count), ("vdWeldingBA_ms", lc.vdWeldingBA_ms.count),
                   ("vdMergeOptEss_ms", lc.vdMergeOptEss_ms.count), ("vnMergeKFs", lc.vnMergeKFs.count), ("vnMergeMPs", lc.vnMergeMPs.count)] {
        eq(n + ".count", v, R.mergeLocals)
    }
    eq("vdGBA_ms.count", lc.vdGBA_ms.count, lc.nFGBA_exec); eq("vnGBAKFs.count", lc.vnGBAKFs.count, lc.nFGBA_exec)
    eq("vnGBAMPs.count", lc.vnGBAMPs.count, lc.nFGBA_exec); eq("nFGBA_abort", lc.nFGBA_abort, 0)
    eq("vdUpdateMap_ms.count", lc.vdUpdateMap_ms.count, lc.vdFGBATotal_ms.count)
    if lc.vdFGBATotal_ms.count > lc.nFGBA_exec { bad.append("vdFGBATotal_ms.count > nFGBA_exec") }
    // the global BA runs after every CorrectLoop of a map without IMU initialisation (sequential: never stopped)
    if !isImuSensor { eq("nFGBA_exec", lc.nFGBA_exec, R.correctLoops); eq("vdFGBATotal_ms.count", lc.vdFGBATotal_ms.count, R.correctLoops) }
    let all = lc.vdPRTotal_ms + lc.vdEstSim3_ms + lc.vdDataQuery_ms + lc.vdLoopTotal_ms + lc.vdLoopFusion_ms + lc.vdLoopOptEss_ms
        + lc.vdMergeTotal_ms + lc.vdMergeMaps_ms + lc.vdWeldingBA_ms + lc.vdMergeOptEss_ms + lc.vdGBA_ms + lc.vdUpdateMap_ms + lc.vdFGBATotal_ms
    if !all.allSatisfy({ $0.isFinite && $0 >= 0 }) { bad.append("a time is negative or not finite") }
    return bad
}

// MARK: - per-function tests (fn.bin, see oracle.cpp writeFnTests)

/// Sim3Solver and OptimizeSim3 on keyframe pairs of the dumped atlas, fixed and free scale: bit-exact.
func runFnTests(_ path: String) -> Bool {
    guard let r = Reader(path) else { print("FN: no fn.bin (oracle older than the per-function tests)"); return true }
    r.tag("OLCFN001")
    let w = buildWorld(dump, voc)
    let np = r.i()
    var nSolv = 0, nOpt = 0, bad = 0, conv = 0, optPos = 0, traceShown = 0, badSolv = 0, notIterated = 0
    func m3(_ v: [Float]) -> [Float] { v }
    for pi in 0..<np {
        r.tag("FNPAIR__")
        let X = w.kfById[r.i()]!, Y = w.kfById[r.i()]!
        let m: [MapPoint?] = r.ids().map { $0 >= 0 ? w.mpById[$0] : nil }
        for _ in 0..<2 {
            // trace of single hypotheses (oracle: SIM3TRAC)
            r.tag("SIM3TRAC")
            var trC: [[Float]] = [], trI: [[Int]] = []
            for _ in 0..<6 { trI.append([r.i(), r.i()]); trC.append(r.fs(9 + 3 + 1 + 16 + 16)) }
            r.tag("SIM3SOLV")
            let fix = r.i(), itC = r.i(), convC = r.i(), noMoreC = r.i(), inlC = r.i()
            do {
                DUtils.Random.SeedRand(1000 + pi)
                let s2 = Sim3Solver(X, Y, m, fix != 0, [KeyFrame?](repeating: Y, count: m.count))
                s2.SetRansacParameters(0.99, 20, 300)
                for h in 0..<6 {
                    var nm = false, cv = false, vi: [Bool] = [], ni = 0
                    _ = s2.iterate(1, &nm, &vi, &ni, &cv)
                    var v: [Float] = []
                    for c in 0..<3 { for rr in 0..<3 { v.append(s2.mR12i[r: rr, c: c]) } }
                    v += [s2.mt12i.x, s2.mt12i.y, s2.mt12i.z, s2.ms12i]
                    for c in 0..<4 { for rr in 0..<4 { v.append(s2.mT12i[r: rr, c: c]) } }
                    for c in 0..<4 { for rr in 0..<4 { v.append(s2.mT21i[r: rr, c: c]) } }
                    let same = [s2.mnIterations, s2.mnInliersi] == trI[h] && zip(v, trC[h]).allSatisfy { $0.bitPattern == $1.bitPattern }
                    if !same && s2.mnIterations > 0 && traceShown < 6 {
                        traceShown += 1
                        print("FN TRACE X \(X.mnId) Y \(Y.mnId) fix \(fix) hypothesis \(h): it/inliers Swift \([s2.mnIterations, s2.mnInliersi]) C++ \(trI[h])")
                        let names = ["R"] + Array(repeating: "", count: 8) + ["t", "", "", "s"] + ["T12"] + Array(repeating: "", count: 15) + ["T21"] + Array(repeating: "", count: 15)
                        var cur = ""
                        for (k, (a, b)) in zip(v, trC[h]).enumerated() {
                            if !names[k].isEmpty { cur = names[k] }
                            if a.bitPattern != b.bitPattern { print("      \(cur)[\(k)] Swift \(a) C++ \(b)") }
                        }
                    }
                }
            }
            let inlvC = r.ids()
            let TC = r.fs(16), RC = r.fs(9), tC = r.fs(3), sC = r.s()
            DUtils.Random.SeedRand(1000 + pi)
            let vKF = [KeyFrame?](repeating: Y, count: m.count)
            let solver = Sim3Solver(X, Y, m, fix != 0, vKF)
            solver.SetRansacParameters(0.99, 20, 300)
            var bNoMore = false, bConverge = false, vb: [Bool] = [], nIn = 0, it = 0
            var T = Matrix4f.identity
            while !bConverge && !bNoMore { T = solver.iterate(20, &bNoMore, &vb, &nIn, &bConverge); it += 1 }
            var TS: [Float] = []
            for c in 0..<4 { for rr in 0..<4 { TS.append(T[r: rr, c: c]) } }
            let R = solver.GetEstimatedRotation()
            var RS: [Float] = []
            for c in 0..<3 { for rr in 0..<3 { RS.append(R[r: rr, c: c]) } }
            let t = solver.GetEstimatedTranslation()
            // When N < mRansacMinInliers iterate() returns before any hypothesis (mnIterations stays 0) and
            // the C++ mBestRotation / mBestTranslation / mBestScale are never written (uninitialised members,
            // stack leftovers); the estimates are then compared only for "neither solver iterated"
            // (C++: the trace's first iterate(1) left mnIterations at 0).
            let iterated = solver.mnIterations > 0
            if !iterated { notIterated += 1 }
            let same = it == itC && (bConverge ? 1 : 0) == convC && (bNoMore ? 1 : 0) == noMoreC && nIn == inlC
                && vb.map { $0 ? 1 : 0 } == inlvC && (trI[0][0] > 0) == iterated
                && (!iterated || zip(TS, TC).allSatisfy { $0.bitPattern == $1.bitPattern } && zip(RS, RC).allSatisfy { $0.bitPattern == $1.bitPattern }
                && [t.x, t.y, t.z].elementsEqual(tC, by: { $0.bitPattern == $1.bitPattern }) && solver.GetEstimatedScale().bitPattern == sC.bitPattern)
            nSolv += 1
            if bConverge { conv += 1 }
            if !same {
                bad += 1; badSolv += 1
                if bad <= 10 {
                    print("FN DIFF Sim3Solver X \(X.mnId) Y \(Y.mnId) fix \(fix): iterations \(it)/\(itC) converge \(bConverge)/\(convC) inliers \(nIn)/\(inlC) scale \(solver.GetEstimatedScale())/\(sC) t \([t.x, t.y, t.z])/\(tC)")
                    print("    R Swift \(RS)\n    R C++   \(RC)\n    inlier flags same \(vb.map { $0 ? 1 : 0 } == inlvC), mnIterations \(solver.mnIterations), N \(solver.N)")
                }
            }
        }
        for _ in 0..<4 {
            r.tag("OPTSIM3_")
            let fix = r.i(), all = r.i()
            var S = toG2o(readSim3(r))
            let nC = r.i(); let SC = readSim3(r).v
            let mmC = r.ids(); let HC = r.ds(49)
            var mm = m
            var H = MatrixXd(7, 7)
            let n = Optimizer.OptimizeSim3(X, Y, &mm, &S, 10, fix != 0, &H, all != 0)
            var HS: [Double] = []
            for c in 0..<7 { for rr in 0..<7 { HS.append(H[rr, c]) } }
            let same = n == nC && zip(flat(S), SC).allSatisfy { $0.bitPattern == $1.bitPattern } && mm.map { idOf($0) } == mmC
                && zip(HS, HC).allSatisfy { $0.bitPattern == $1.bitPattern }
            nOpt += 1
            if n > 0 { optPos += 1 }
            if !same {
                bad += 1
                if bad <= 10 {
                    print("FN DIFF OptimizeSim3 X \(X.mnId) Y \(Y.mnId) fix \(fix) all \(all): n \(n)/\(nC) S \(flat(S))/\(SC) matches same \(mm.map { idOf($0) } == mmC) H same \(zip(HS, HC).allSatisfy { $0.bitPattern == $1.bitPattern })")
                }
            }
        }
    }
    r.tag("END_FN__")
    print("FN: \(np) keyframe pairs; Sim3Solver \(nSolv) runs (\(conv) converged), OptimizeSim3 \(nOpt) runs (\(optPos) with matches); "
          + "\(notIterated) Sim3Solver runs below mRansacMinInliers (no hypothesis); differ: Sim3Solver \(badSolv), OptimizeSim3 \(bad - badSolv); "
          + "\(bad) differ -> \(bad == 0 ? "PASS (bit-exact)" : "FAIL")")
    return bad == 0
}
if onlyCase < 0 && !runFnTests(wd + "/fn.bin") { allPass = false }

/// The C++'s own 1-ulp sensitivity of case k: the largest relative float difference between its result and the
/// result of its "_ulp1" twin (oracle.cpp makeCases), over every keyframe and map point; nil without a twin.
/// Per quantity (kf.Tcw, mp.pos, ...): the C++'s largest relative change under the twin's 1-ulp input change.
func cppSensitivity(_ k: Int) -> [String: Double]? {
    guard let t = cases.firstIndex(where: { $0.name == cases[k].name + "_ulp1" }) else { return nil }
    let a = readResult(wd + "/res_\(k).bin", dump.atlas.defs.count)
    let b = readResult(wd + "/res_\(t).bin", dump.atlas.defs.count)
    let d = Cmp()
    for j in 0..<min(a.world.kfs.count, b.world.kfs.count) { d.compare(b.world.kfs[j], a.world.kfs[j], "kf") }
    for j in 0..<min(a.world.mps.count, b.world.mps.count) { d.compare(b.world.mps[j], a.world.mps[j], "mp") }
    return d.stats.mapValues { $0.maxRel }
}
/// The sensitivity rule: every quantity that differs from the C++ by more than 1e-4 differs by at most 10 times
/// the C++'s own 1-ulp change of that quantity. Returns (ok, explanation).
func sensJudge(_ R: Replay, _ sens: [String: Double]) -> (Bool, String) {
    var ok = true
    var parts: [String] = []
    for k in R.statOrder {
        let m = R.stats[k]!.maxRel
        if m <= 1e-4 { continue }
        let sv = sens[k] ?? 0
        let good = m <= 10 * sv
        if !good { ok = false }
        parts.append("\(k) C++/Swift \(String(format: "%.3g", m)) vs C++ 1-ulp \(String(format: "%.3g", sv))\(good ? "" : " (too large)")")
    }
    let top = sens.sorted { $0.value > $1.value }.prefix(3).map { "\($0.key) \(String(format: "%.3g", $0.value))" }
    return (ok, parts.joined(separator: "; ") + "; largest C++ 1-ulp changes: " + top.joined(separator: ", "))
}
var nJudgedBySens = 0
var cppSeqall: CaseResult? = nil
var cppSeqallDetections = ""
for (ci, c) in cases.enumerated() {
    if onlyCase >= 0 && ci != onlyCase { continue }
    let res = readResult(wd + "/res_\(ci).bin", dump.atlas.defs.count)
    OrbSlamOptions.current = ossEnvOptions
    var R = replay(c, res)
    // A BA case above 1e-4 (discrete values identical) is judged by the C++'s own 1-ulp sensitivity, as the
    // optimizer-inertial check does (PORTING.md): pass if the difference is at most 10 times what the C++ itself
    // moves when its Sim3 input moves by one ulp. Every other case keeps the header's criterion.
    var verdict = R.pass ? "PASS" : "FAIL"
    if !R.pass && R.baRanFloatOnly, let sens = cppSensitivity(ci) {
        let (ok, why) = sensJudge(R, sens)
        print("    C++ 1-ulp sensitivity (vs the _ulp1 twin), per quantity above 1e-4: " + why)
        if ok { R.pass = true; verdict = "PASS (within 10 x the C++ 1-ulp sensitivity)"; nJudgedBySens += 1 }
    } else if !R.pass && R.baRanFloatOnly {
        print("    no _ulp1 twin for this case: judged by 1e-4 only")
    }
    if c.name.hasSuffix("_ulp1"), let k = cases.firstIndex(where: { $0.name + "_ulp1" == c.name }), let sens = cppSensitivity(k) {
        let top = sens.sorted { $0.value > $1.value }.prefix(4).map { "\($0.key) \(String(format: "%.3g", $0.value))" }
        print("    (C++ sensitivity twin of case \(k): the C++ result moves under this 1-ulp input change by max rel " + top.joined(separator: ", ") + ")")
    }
    if !R.pass { allPass = false }
    print("CASE \(ci) \(c.name): " + R.line + " -> \(verdict)")
    for d in R.details { print("    " + d) }
    if c.name == "seqall" { cppSeqall = res; cppSeqallDetections = R.detections.joined(separator: ", ") }
    // E10: the faithful replay again with registerTimes: same result, statistics filled where the C++ fills them
    if c.opts == 0 && (c.name == "seqall" || timesAll) {
        var ot = ossEnvOptions; ot.registerTimes = true
        OrbSlamOptions.current = ot
        let T = replay(c, res)
        let bad = timesCheck(T)
        let ok = T.pass && bad.isEmpty
        if !ok { allPass = false }
        let lc = T.lc!
        print("CASE \(ci) \(c.name) +registerTimes: " + (T.pass ? "same comparison PASS" : "comparison FAIL")
              + "; statistics: PR \(lc.vdPRTotal_ms.count), EstSim3 \(lc.vdEstSim3_ms.count), query \(lc.vdDataQuery_ms.count), loops \(lc.nLoop) "
              + "(fusion \(lc.vdLoopFusion_ms.count), ess \(lc.vdLoopOptEss_ms.count)), merges \(lc.nMerges) (welding \(lc.vdWeldingBA_ms.count)), "
              + "GBA \(lc.nFGBA_exec) (complete \(lc.vdFGBATotal_ms.count), aborted \(lc.nFGBA_abort)) -> \(ok ? "PASS" : "FAIL")")
        for b in bad { print("    TIMES \(b)") }
        if !T.pass { for d in T.details { print("    " + d) } }
    }
    // E9: the faithful replay again in threads mode (real locks, mapper thread, GBA thread): same result
    if c.name == "seqall" || threadsAll {
        OrbSlamOptions.current = OrbSlamOptions()
        let T = replay(c, res, threads: true)
        var bad: [String] = []
        if !T.mapperFinished { bad.append("mapper thread did not finish") }
        if T.gbaRunningAtEnd { bad.append("isRunningGBA() true after the GBA thread was joined") }
        // the GBA after CorrectLoop runs on its thread for maps without IMU initialisation (CorrectLoop's condition);
        // MergeLocal relaunches one only if it stopped a running GBA (bRelaunchBA: the *_gbarun cases)
        let expectGBA = T.correctLoops + (c.opts & 8 != 0 ? T.mergeLocals : 0)
        if !isImuSensor && T.gbaThreads != expectGBA {
            bad.append("\(T.gbaThreads) GBA threads for \(T.correctLoops) CorrectLoop + \(c.opts & 8 != 0 ? T.mergeLocals : 0) relaunching MergeLocal")
        }
        // same verdict rule as the sequential replay (the 1-ulp sensitivity rule included)
        var tPass = T.pass
        if !tPass && T.baRanFloatOnly, let sens = cppSensitivity(ci), sensJudge(T, sens).0 { tPass = true }
        let ok = tPass && bad.isEmpty
        if !ok { allPass = false }
        print("CASE \(ci) \(c.name) +threads: " + (tPass ? "same comparison PASS" : "comparison FAIL")
              + "; GBA threads \(T.gbaThreads), CorrectLoop \(T.correctLoops), MergeLocal \(T.mergeLocals), mapper thread finished \(T.mapperFinished)"
              + " -> \(ok ? "PASS" : "FAIL")")
        for b in bad { print("    THREADS \(b)") }
        if !tPass { for d in T.details { print("    " + d) } }
    }
    OrbSlamOptions.current = OrbSlamOptions()
}
if nJudgedBySens > 0 { print("\(nJudgedBySens) case(s) passed by the C++ 1-ulp sensitivity rule (see their lines)") }
print(allPass ? "LOOP-CLOSING CHECK PASSED" : "LOOP-CLOSING CHECK FAILED")
exit(allPass ? 0 : 1)
