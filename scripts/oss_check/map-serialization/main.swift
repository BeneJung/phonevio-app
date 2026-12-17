//
//  main.swift  (scripts/oss_check/map-serialization: the "map-serialization" unit check of OrbSlamSwift)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), verification
//
//  Checks MapSerialization.swift (Atlas / Map / KeyFrame / MapPoint PreSave and PostLoad, OrbSlamSwift/README.md
//  E6 / E8) and the parts of Map.swift / Atlas.swift they use, against the ORIGINAL ORB-SLAM3 classes
//  (Atlas.cc, Map.cc, KeyFrame.cc, MapPoint.cc of the C++ ORB-SLAM3 build in ~/.orbslam3-upstream, through the C++
//  oracle oracle.cpp), bit for bit. Two parts:
//
//  1. In-memory oracle (--oracle). A script (spec.txt, deterministic, seeded) builds the same synthetic
//     atlas on both sides from real data, in the same order:
//       map 0: 20 keyframes from EuRoC MH_01 cam0 images (real ORB features, real BoW from ORBvoc.bin),
//         IMU preintegration from the real imu0 samples between the frames (keyframe 0 has none, as the
//         first keyframe of a map; some with SetNewBias), biases, velocities, a pinhole camera stored
//         in the atlas and one that is not (backup camera id -1), ~360 map points observed by 2..7
//         keyframes, UpdateConnections of every keyframe (covisibility + spanning tree), mPrevKF /
//         mNextKF chain, loop edges, an origin keyframe, SetNotErase, IMU flags, then KeyFrame::SetBadFlag
//         of a keyframe (its neighbours keep it as mNextKF / mPrevKF), MapPoint SetBadFlag and Replace;
//       map 1: 12 keyframes from TUM-VI room1 (KannalaBrandt8): 10 from cam0 alone and 2 two-camera
//         keyframes (cam0 + cam1, fisheye stereo constructor, observations of right keypoints: tuples
//         (-1, r) and (l, r)); one of them uses a right camera that the atlas does not store; map points
//         of map 0 observed by keyframes of map 1 (erased by Map::PreSave), a map point whose reference
//         keyframe is in map 0, connections / parent (ChangeParent) / prev across the maps (cut by
//         PreSave), merge edges across and inside the map;
//       map 2: created before the last two keyframes of map 1, then ChangeMap(map 1): map 1 grows past
//         mnLastInitKFidMap (Atlas::PreSave moves it); map 2 stays empty (PreSave sets it bad, but it
//         stays in mvpBackupMaps, and its mbBad is not stored).
//     Then: DUMP PRE (state), Atlas::PreSave, DUMP BAK (every mBackup* member of the saved objects),
//     EMULOAD (what a Boost load leaves, see oracle.cpp), DUMP EMU, Atlas::PostLoad, DUMP POST (the
//     restored references as ids, derived state: Twc / Rcw / Rwc / Ow, mTrl, the right pose, covisibility
//     order, mpImuPreintegrated == &mBackupImuPreintegrated), the rebuilt keyframe database (inverted file
//     per word), then a second PreSave / EMULOAD / PostLoad of the loaded atlas (BAK2, POST2).
//     Both dumps must be identical line by line; floats as bit patterns. The oracle builds keyframes and
//     map points in one buffer each so that the C++ address order equals the id order of the port
//     ("ADDRESS ORDER == ID ORDER: yes").
//
//  2. Swift round trip on a real run (--real): runs the port (System, mono-inertial or mono) on a
//     recording in EuRoC layout, then on its atlas: dump D1 after Atlas::PreSave, EMULOAD, PostLoad, dump
//     D2. D1 is written as what the atlas file can hold: a reference to an object that PreSave does not
//     save (other map, bad, not in the map's sets) is written as -1, an origin keyframe that is not saved
//     is left out (the port skips it, see MapSerialization.swift). D2 must equal D1 except for the fields
//     the C++ also does not restore: ATLAS cur (no current map after a load), MAP inuse / bad (not
//     stored), KF pre (a keyframe without preintegration gets the default-constructed backup object),
//     KF preIsBackup (mpImuPreintegrated points at the keyframe's backup copy, same values), KF ordered
//     / nweights (UpdateBestCovisibles orders every connection, UpdateConnections only those with weight
//     >= 15: the order before must be a prefix of the one after, which must be the sorted connections),
//     KF Trl (mTlr.inverse() of a one-camera keyframe is (-0, -0, -0, 1): equal as numbers, not as
//     bits; the oracle part shows the C++ gives the same bits). Each allowed difference is counted.
//     The rebuilt keyframe database must hold the same keyframes per word as the run's database, except
//     keyframe 0, which LoopClosing::InsertKeyFrame never queues (so the run's database never holds it)
//     and Map::PostLoad adds, in the C++ as here. OSS_OPTIONS=<options> runs the System with those
//     OrbSlamOptions (e.g. "threads": the Map / Atlas locks under real concurrency).
//
//  Build:  scripts/oss_check/map-serialization/build.sh <OrbSlamSwift folder> <outdir> [run]
//  Run:    <outdir>/mapser_check --oracle <outdir>/mapser_oracle --work <dir>
//          <outdir>/mapser_check --real <euroc folder> <settings.yaml> [--mono] [--frames n]
//  Pass:   exit 0; "MAP-SERIALIZATION ORACLE CHECK PASSED: all <n> lines identical" and
//          "MAP-SERIALIZATION ROUND TRIP PASSED".
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import ImageIO
import CoreGraphics
import simd

// MARK: - arguments

var msOracle = ""
var msWork = ""
var msSeed: UInt64 = 20261204
var msReal: (root: String, yaml: String)? = nil
var msRealMono = false
var msRealFrames = Int.max
let home = NSHomeDirectory()
var msVoc = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../vocabulary/ORBvoc.bin").standardized.path
var msEuroc = (ProcessInfo.processInfo.environment["ORBSLAM3_UPSTREAM_WORK"] ?? home + "/.orbslam3-upstream") + "/datasets/euroc/MH_01_easy"
var msTumvi = (ProcessInfo.processInfo.environment["ORBSLAM3_UPSTREAM_WORK"] ?? home + "/.orbslam3-upstream") + "/datasets/tum-vi/dataset-room1_512_16"
var msEurocYaml = (ProcessInfo.processInfo.environment["ORBSLAM3_UPSTREAM_WORK"] ?? home + "/.orbslam3-upstream") + "/upstream/ORB_SLAM3/Examples/Monocular-Inertial/EuRoC.yaml"
var msTumviYaml = ""
do {
    var a = Array(CommandLine.arguments.dropFirst())
    func usage() -> Never {
        print("""
        usage: mapser_check [--oracle <mapser_oracle> --work <dir>] [--real <euroc folder> <settings.yaml> [--mono] [--frames n]]
                            [--voc <ORBvoc.bin>] [--euroc <MH_01 folder>] [--tumvi <room1 folder>] [--euroc-yaml f] [--tumvi-yaml f] [--seed n]
        """)
        exit(1)
    }
    while !a.isEmpty {
        let k = a.removeFirst()
        func val() -> String { if a.isEmpty { usage() }; return a.removeFirst() }
        switch k {
        case "--oracle": msOracle = val()
        case "--work": msWork = val()
        case "--seed": msSeed = UInt64(val())!
        case "--voc": msVoc = val()
        case "--euroc": msEuroc = val()
        case "--tumvi": msTumvi = val()
        case "--euroc-yaml": msEurocYaml = val()
        case "--tumvi-yaml": msTumviYaml = val()
        case "--real": let r = val(); msReal = (r, val())
        case "--mono": msRealMono = true
        case "--frames": msRealFrames = Int(val())!
        default: usage()
        }
    }
    if (msOracle.isEmpty || msWork.isEmpty) && msReal == nil { usage() }
}

func msFail(_ s: String) -> Never { print(s); exit(2) }

// MARK: - helpers

func msGray(_ path: String) -> (data: [UInt8], width: Int, height: Int)? {
    let url = URL(fileURLWithPath: path)
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue)
        else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? (buf, w, h) : nil
}

/// "key: value" of an OpenCV YAML settings file (first occurrence, comment stripped).
func msYaml(_ text: String, _ key: String) -> String? {
    for line in text.split(separator: "\n") {
        let l = line.trimmingCharacters(in: .whitespaces)
        if l.hasPrefix(key + ":") {
            var v = String(l.dropFirst(key.count + 1)).trimmingCharacters(in: .whitespaces)
            if let hash = v.firstIndex(of: "#") { v = String(v[..<hash]).trimmingCharacters(in: .whitespaces) }
            return v
        }
    }
    return nil
}
/// The data: [...] of an !!opencv-matrix entry.
func msYamlMatrix(_ text: String, _ key: String) -> [Float]? {
    guard let r = text.range(of: key + ":") else { return nil }
    let rest = text[r.upperBound...]
    guard let d = rest.range(of: "data:"), let o = rest[d.upperBound...].firstIndex(of: "["),
          let c = rest[o...].firstIndex(of: "]") else { return nil }
    return rest[rest.index(after: o)..<c].split(whereSeparator: { $0 == "," || $0.isWhitespace }).compactMap { Float($0) }
}

struct MSRng {
    var s: UInt64
    mutating func next() -> UInt64 {
        s = s &+ 0x9E37_79B9_7F4A_7C15
        var z = s
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }
    mutating func u() -> Float { Float(next() >> 40) / Float(1 << 24) }
    mutating func range(_ a: Float, _ b: Float) -> Float { a + (b - a) * u() }
    mutating func int(_ n: Int) -> Int { Int(next() % UInt64(n)) }
    mutating func chance(_ p: Float) -> Bool { u() < p }
}

func msH(_ f: Float) -> String { String(format: "%08x", f.bitPattern) }
func msHD(_ d: Double) -> String { String(format: "%016llx", d.bitPattern) }
func msF(_ f: Float) -> String { String(format: "f%08x", f.bitPattern) }
func msPF(_ s: Substring) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }
func msPD(_ s: Substring) -> Double { Double(bitPattern: UInt64(s, radix: 16)!) }
func msPI(_ s: Substring) -> Int { Int(s)! }
func msHex(_ h: UInt64) -> String { String(format: "%016llx", h) }
func msFnv(_ h: inout UInt64, _ f: Float) {
    let u = f.bitPattern
    for i in 0..<4 { h ^= UInt64((u >> (8 * UInt32(i))) & 0xff); h = h &* 1099511628211 }
}

/// Rotation matrix (row-major 3x3) to a quaternion (w, x, y, z) through simd (input of the spec only).
func msQuat(_ m: [Float]) -> [Float] {
    let R = simd_float3x3(rows: [SIMD3(m[0], m[1], m[2]), SIMD3(m[4], m[5], m[6]), SIMD3(m[8], m[9], m[10])])
    let q = simd_quatf(R)
    return [q.real, q.imag.x, q.imag.y, q.imag.z]
}

// MARK: - dumps (shared by the oracle comparison and the round trip)

func msSE3(_ T: Sophus.SE3f) -> String {
    let q = T.unit_quaternion(), t = T.translation()
    return [q.x, q.y, q.z, q.w, t.x, t.y, t.z].map(msF).joined(separator: ",")
}
func msV3(_ v: Vector3f) -> String { "\(msF(v.x)),\(msF(v.y)),\(msF(v.z))" }
func msM3(_ m: Matrix3f) -> String {
    var s: [String] = []
    for r in 0..<3 { for c in 0..<3 { s.append(msF(m[r: r, c: c])) } }
    return s.joined(separator: ",")
}
func msBias(_ b: IMU.Bias) -> String { [b.bax, b.bay, b.baz, b.bwx, b.bwy, b.bwz].map(msF).joined(separator: ",") }

func msPre(_ p: IMU.Preintegrated) -> String {
    var hc: UInt64 = 1469598103934665603, hi = hc, hj = hc, hm = hc
    for r in 0..<15 { for c in 0..<15 { msFnv(&hc, p.C[r, c]); msFnv(&hi, p.Info[r, c]) } }
    for J in [p.JRg, p.JVg, p.JVa, p.JPg, p.JPa] { for r in 0..<3 { for c in 0..<3 { msFnv(&hj, J[r: r, c: c]) } } }
    for m in p.mvMeasurements {
        for i in 0..<3 { msFnv(&hm, m.a[i]) }
        for i in 0..<3 { msFnv(&hm, m.w[i]) }
        msFnv(&hm, m.t)
    }
    var s = "dT=\(msF(p.dT)) C=\(msHex(hc)) Info=\(msHex(hi)) Nga=\(p.Nga.map(msF).joined(separator: ","))"
    s += " NgaW=\(p.NgaWalk.map(msF).joined(separator: ",")) b=\(msBias(p.b)) dR=\(msM3(p.dR)) dV=\(msV3(p.dV))"
    s += " dP=\(msV3(p.dP)) J=\(msHex(hj)) avgA=\(msV3(p.avgA)) avgW=\(msV3(p.avgW)) bu=\(msBias(p.bu))"
    s += " db=\(p.db.map(msF).joined(separator: ",")) meas=\(p.mvMeasurements.count):\(msHex(hm))"
    return s
}

/// What the dump writes for a reference. `restrict`: the round trip's view (only saved objects).
final class MSDumper {
    var cams: [GeometricCamera] = []
    var kfdb1: KeyFrameDatabase? = nil
    var kfdb2: KeyFrameDatabase? = nil
    var voc: ORBVocabulary? = nil
    var kfHadPre: [ObjectIdentifier: Int] = [:]
    /// round-trip view: saved keyframes / map points per map (nil: write every reference)
    var savedKF: [ObjectIdentifier: ObjectIdentifier]? = nil   // KF -> its saved map
    var savedMP: [ObjectIdentifier: ObjectIdentifier]? = nil
    var out: [String] = []
    /// list separator: " " as the oracle writes; "," in the round trip (one field per list)
    var sp: String { savedKF == nil ? " " : "," }

    /// round trip: references to objects that PreSave does not save (written as -1 or left out)
    var cut = 0

    func kid(_ k: KeyFrame?, in map: Map? = nil) -> String {
        guard let k = k else { return "-1" }
        if let s = savedKF, let m = map {
            guard let sm = s[ObjectIdentifier(k)], sm == ObjectIdentifier(m) else { cut += 1; return "-1" }
        }
        return String(k.mnId)
    }
    func mid(_ p: MapPoint?, in map: Map? = nil) -> String {
        guard let p = p else { return "-1" }
        if let s = savedMP, let m = map {
            guard let sm = s[ObjectIdentifier(p)], sm == ObjectIdentifier(m) else { cut += 1; return "-1" }
        }
        return String(p.mnId)
    }
    func inView(_ k: KeyFrame, _ map: Map?) -> Bool {
        guard let s = savedKF, let m = map else { return true }
        if s[ObjectIdentifier(k)] == ObjectIdentifier(m) { return true }
        cut += 1
        return false
    }
    func mapid(_ m: Map?) -> String { m.map { String($0.GetId()) } ?? "-1" }
    func camid(_ c: GeometricCamera?) -> String {
        guard let c = c else { return "-1" }
        if cams.isEmpty || cams.contains(where: { $0 === c }) { return String(c.GetId()) }
        return "?"
    }

    func atlas(_ tag: String, _ a: Atlas) {
        var s = "\(tag) ATLAS maps=["
        let vm = a.mspMaps.array.sorted { $0.GetId() < $1.GetId() }
        s += vm.map { "\($0.GetId()):\($0.IsBad() ? 1 : 0):\($0.IsInUse() ? 1 : 0)" }.joined(separator: sp)
        if savedKF == nil { s += "] backup=[" + a.mvpBackupMaps.map { mapid($0) }.joined(separator: sp) }
        s += "] bad=\(a.mspBadMaps.count) lastinit=\(a.mnLastInitKFidMap) cur=\(mapid(a.mpCurrentMap)) cams=["
        s += a.mvpCameras.map { camid($0) }.joined(separator: sp)
        // (the round trip leaves out mvpBackupMaps and GetAtlasKeyframes: PostLoad empties mvpBackupMaps)
        if savedKF == nil { s += "] atlaskfs=[" + a.GetAtlasKeyframes().map { "\($0.key):\(kid($0.value))" }.joined(separator: sp) }
        s += "]"
        out.append(s)
    }

    func map(_ tag: String, _ mi: Int, _ m: Map, _ backups: Bool) {
        var s = "\(tag) MAP \(mi) id=\(m.mnId) bad=\(m.mbBad ? 1 : 0) inuse=\(m.mIsInUse ? 1 : 0)"
        s += " init=\(m.mnInitKFid) max=\(m.mnMaxKFid) big=\(m.mnBigChangeIdx)"
        s += " imu=\(m.mbImuInitialized ? 1 : 0)\(m.mbIsInertial ? 1 : 0)\(m.mbIMU_BA1 ? 1 : 0)\(m.mbIMU_BA2 ? 1 : 0)"
        s += " kfinit=\(kid(m.mpKFinitial, in: m)) kflow=\(kid(m.mpKFlowerID, in: m)) kfs=["
        s += m.mspKeyFrames.array.filter { inView($0, m) }.map { kid($0) }.joined(separator: sp)
        s += "] mps=["
        s += m.mspMapPoints.array.filter { savedMP == nil || savedMP![ObjectIdentifier($0)] == ObjectIdentifier(m) }
            .map { mid($0) }.joined(separator: sp)
        s += "] origins=["
        s += m.mvpKeyFrameOrigins.filter { inView($0, m) }.map { kid($0) }.joined(separator: sp)
        s += "]"
        if backups {
            s += " | bkfs=[" + m.mvpBackupKeyFrames.map { kid($0) }.joined(separator: sp)
            s += "] bmps=[" + m.mvpBackupMapPoints.map { mid($0) }.joined(separator: sp)
            s += "] borigins=[" + m.mvBackupKeyFrameOriginsId.map { String($0) }.joined(separator: sp)
            s += "] binit=\(m.mnBackupKFinitialID) blow=\(m.mnBackupKFlowerID)"
        }
        out.append(s)
    }

    func kf(_ tag: String, _ k: Int, _ kf: KeyFrame, _ backups: Bool) {
        let vm: Map? = savedKF == nil ? nil : kf.mpMap
        var s = "\(tag) KF \(k) id=\(kf.mnId) bad=\(kf.mbBad ? 1 : 0)\(kf.mbNotErase ? 1 : 0)\(kf.mbToBeErased ? 1 : 0)"
        s += " map=\(mapid(kf.mpMap)) first=\(kf.mbFirstConnection ? 1 : 0) origin=\(kf.mnOriginMapId)"
        s += " N=\(kf.N) NLR=\(kf.NLeft),\(kf.NRight) bImu=\(kf.bImu ? 1 : 0)"
        s += " Tcw=\(msSE3(kf.mTcw)) Twc=\(msSE3(kf.mTwc)) Rcw=\(msM3(kf.mRcw)) Rwc=\(msM3(kf.mRwc))"
        s += " Ow=\(msV3(kf.GetCameraCenter())) Tlr=\(msSE3(kf.mTlr)) Trl=\(msSE3(kf.mTrl))"
        if kf.mpCamera2 != nil { s += " right=\(msSE3(kf.GetRightPose())) rightC=\(msV3(kf.GetRightCameraCenter()))" }
        s += " vel=\(msV3(kf.mVw)) hasvel=\(kf.mbHasVelocity ? 1 : 0) Owb=\(msV3(kf.mOwb)) bias=\(msBias(kf.mImuBias))"
        s += " cam=\(camid(kf.mpCamera)) cam2=\(camid(kf.mpCamera2))"
        s += " prev=\(kid(kf.mPrevKF, in: vm)) next=\(kid(kf.mNextKF, in: vm)) parent=\(kid(kf.mpParent, in: vm)) children=["
        s += kf.mspChildrens.array.filter { inView($0, vm) }.map { kid($0) }.joined(separator: sp)
        s += "] loops=[" + kf.mspLoopEdges.array.filter { inView($0, vm) }.map { kid($0) }.joined(separator: sp)
        s += "] merges=[" + kf.mspMergeEdges.array.filter { inView($0, vm) }.map { kid($0) }.joined(separator: sp)
        s += "] conn=[" + kf.mConnectedKeyFrameWeights.filter { inView($0.key, vm) }.map { "\(kid($0.key)):\($0.value)" }.joined(separator: sp)
        s += "] ordered=["
        var ord: [String] = []
        var nw = 0
        for (i, o) in kf.mvpOrderedConnectedKeyFrames.enumerated() where inView(o, vm) {
            ord.append("\(kid(o)):\(i < kf.mvOrderedWeights.count ? String(kf.mvOrderedWeights[i]) : "x")")
            nw += 1
        }
        if savedKF == nil { nw = kf.mvOrderedWeights.count }
        s += ord.joined(separator: sp) + "] nweights=\(nw) mps=\(kf.mvpMapPoints.count)["
        var parts: [String] = []
        for (i, p) in kf.mvpMapPoints.enumerated() {
            guard let p = p else { continue }
            let v = mid(p, in: vm)
            if v == "-1" { continue }
            parts.append("\(i):\(v)")
        }
        s += parts.joined(separator: sp) + "] pre="
        let had = kfHadPre[ObjectIdentifier(kf)]
        if let p = kf.mpImuPreintegrated {
            s += had == 0 ? "default" : "{\(msPre(p))}"
        } else {
            s += "none"
        }
        let isBackup = kf.mpImuPreintegrated != nil && kf.mpImuPreintegrated === kf.mBackupImuPreintegrated
        s += " preIsBackup=\(isBackup ? 1 : 0)"
        if savedKF == nil {
            let db = kf.mpKeyFrameDB
            s += " db=\(db == nil ? "-1" : db === kfdb1 ? "1" : db === kfdb2 ? "2" : "?")"
            s += " voc=\(kf.mpORBvocabulary == nil ? "-1" : kf.mpORBvocabulary === voc ? "1" : "?")"
        }
        if backups {
            var bm: [String] = []
            for (i, v) in kf.mvBackupMapPointsId.enumerated() where v != -1 { bm.append("\(i):\(v)") }
            s += " | bmps=\(kf.mvBackupMapPointsId.count)[" + bm.joined(separator: sp)
            s += "] bconn=[" + kf.mBackupConnectedKeyFrameIdWeights.map { "\($0.key):\($0.value)" }.joined(separator: sp)
            s += "] bparent=\(kf.mBackupParentId) bchildren=[" + kf.mvBackupChildrensId.map { String($0) }.joined(separator: sp)
            s += "] bloops=[" + kf.mvBackupLoopEdgesId.map { String($0) }.joined(separator: sp)
            s += "] bmerges=[" + kf.mvBackupMergeEdgesId.map { String($0) }.joined(separator: sp)
            s += "] bcam=\(kf.mnBackupIdCamera) bcam2=\(kf.mnBackupIdCamera2) bprev=\(kf.mBackupPrevKFId) bnext=\(kf.mBackupNextKFId) bpre="
            if had == 1, let b = kf.mBackupImuPreintegrated { s += "{\(msPre(b))}" } else { s += "-" }
        }
        out.append(s)
    }

    func mp(_ tag: String, _ m: Int, _ p: MapPoint, _ backups: Bool) {
        let vm: Map? = savedMP == nil ? nil : p.mpMap
        var s = "\(tag) MP \(m) id=\(p.mnId) bad=\(p.mbBad ? 1 : 0) map=\(mapid(p.mpMap)) nobs=\(p.nObs)"
        s += " ref=\(kid(p.mpRefKF, in: vm)) repl=\(mid(p.mpReplaced, in: vm)) firstKF=\(p.mnFirstKFid)"
        s += " pos=\(msV3(p.mWorldPos)) normal=\(msV3(p.mNormalVector)) dist=\(msF(p.mfMinDistance)),\(msF(p.mfMaxDistance))"
        s += " desc=\(p.mDescriptor.isEmpty ? "none" : p.mDescriptor.map { String(format: "%02x", $0) }.joined())"
        s += " obs=[" + p.mObservations.filter { inView($0.key, vm) }.map { "\(kid($0.key)):\($0.value.0):\($0.value.1)" }.joined(separator: sp) + "]"
        if backups {
            s += " | bobs1=[" + p.mBackupObservationsId1.map { "\($0.key):\($0.value)" }.joined(separator: sp)
            s += "] bobs2=[" + p.mBackupObservationsId2.map { "\($0.key):\($0.value)" }.joined(separator: sp)
            s += "] bref=\(p.mBackupRefKFId) brepl=\(p.mBackupReplacedId)"
        }
        out.append(s)
    }

    func kfdb(_ tag: String, _ db: KeyFrameDatabase) {
        var words = 0, entries = 0
        for (w, l) in db.mvInvertedFile.enumerated() where !l.isEmpty {
            words += 1
            entries += l.count
            out.append("\(tag) KFDB w\(w) [" + l.map { kid($0) }.joined(separator: " ") + "]")
        }
        out.append("\(tag) KFDB words=\(words) entries=\(entries) size=\(db.mvInvertedFile.count)")
    }
}

/// EMULOAD: what a Boost load leaves (see oracle.cpp): every member that serialize() does not store is
/// reset to the default constructor's value; mpCamera / mpCamera2 are left (PostLoad assigns them).
func msEmulateLoad(_ atlas: Atlas, _ voc: ORBVocabulary) -> KeyFrameDatabase {
    let saved = atlas.mvpBackupMaps
    atlas.mspMaps.removeAll()
    atlas.mspBadMaps.removeAll()
    atlas.mpCurrentMap = nil
    for m in saved {
        m.mspKeyFrames.removeAll()
        m.mspMapPoints.removeAll()
        m.mvpKeyFrameOrigins.removeAll()
        m.mvpReferenceMapPoints.removeAll()
        m.msOptKFs = SortedSet<Int>()
        m.msFixedKFs = SortedSet<Int>()
        m.mpKFinitial = nil
        m.mpKFlowerID = nil
        m.mpFirstRegionKF = nil
        m.mnMapChange = 0
        m.mnMapChangeNotified = 0
        m.mIsInUse = false
        m.mHasTumbnail = false
        m.mbBad = false
        m.mbFail = false
        for kf in m.mvpBackupKeyFrames {
            kf.mvpMapPoints.removeAll()
            kf.mConnectedKeyFrameWeights.removeAll()
            kf.mvpOrderedConnectedKeyFrames.removeAll()
            kf.mvOrderedWeights.removeAll()
            kf.mpParent = nil
            kf.mspChildrens.removeAll()
            kf.mspLoopEdges.removeAll()
            kf.mspMergeEdges.removeAll()
            kf.mPrevKF = nil
            kf.mNextKF = nil
            kf.mpImuPreintegrated = nil
            kf.mpMap = nil
            kf.mpKeyFrameDB = nil
            kf.mpORBvocabulary = nil
            kf.mvpLoopCandKFs.removeAll()
            kf.mvpMergeCandKFs.removeAll()
            kf.mTwc = Sophus.SE3f()
            kf.mRcw = Matrix3f.identity
            kf.mRwc = Matrix3f.identity
            kf.mTrl = Sophus.SE3f()
        }
        for p in m.mvpBackupMapPoints {
            p.mObservations.removeAll()
            p.mpRefKF = nil
            p.mpReplaced = nil
            p.mpMap = nil
            p.mnVisible = 1
            p.mnFound = 1
        }
    }
    let db = KeyFrameDatabase(voc)
    atlas.SetKeyFrameDababase(db)
    atlas.SetORBVocabulary(voc)
    return db
}

var msExit: Int32 = 0

// MARK: - 1. in-memory oracle

func msOracleCheck() {
    try? FileManager.default.createDirectory(atPath: msWork, withIntermediateDirectories: true)
    var rng = MSRng(s: msSeed)
    var spec: [String] = []
    func emit(_ s: String) { spec.append(s) }
    var nImg = 0
    func writeImage(_ path: String) -> Int {
        guard let g = msGray(path) else { msFail("cannot read \(path)") }
        var d = Data()
        var w32 = Int32(g.width), h32 = Int32(g.height)
        withUnsafeBytes(of: &w32) { d.append(contentsOf: $0) }
        withUnsafeBytes(of: &h32) { d.append(contentsOf: $0) }
        d.append(contentsOf: g.data)
        try! d.write(to: URL(fileURLWithPath: msWork + "/img_\(nImg).raw"))
        nImg += 1
        return nImg - 1
    }
    func randomPose(_ maxAngle: Float, _ maxT: Float) -> String {
        var ax = SIMD3<Float>(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1))
        let l = (ax.x * ax.x + ax.y * ax.y + ax.z * ax.z).squareRoot()
        ax = l > 1e-3 ? ax / l : SIMD3<Float>(0, 0, 1)
        let a = rng.range(0, maxAngle)
        let w = cos(a / 2), s = sin(a / 2)
        let t = SIMD3<Float>(rng.range(-maxT, maxT), rng.range(-maxT, maxT), rng.range(-maxT, maxT))
        return [w, ax.x * s, ax.y * s, ax.z * s, t.x, t.y, t.z].map(msH).joined(separator: " ")
    }
    func r6(_ s: Float) -> String { (0..<6).map { _ in msH(rng.range(-s, s)) }.joined(separator: " ") }

    // inputs
    guard let ey = try? String(contentsOfFile: msEurocYaml, encoding: .utf8) else { msFail("cannot read \(msEurocYaml)") }
    // the TUM-VI stereo settings of the C++ reference runs (scripts/oss_check/reference/settings, upstream's
    // file with the Camera1/2.overlapping* keys of the v1.0 reader); build.sh passes it
    if msTumviYaml.isEmpty { msFail("--tumvi-yaml <Stereo_TUM-VI.yaml> is needed") }
    guard let ty = try? String(contentsOfFile: msTumviYaml, encoding: .utf8) else { msFail("cannot read \(msTumviYaml)") }
    func yf(_ t: String, _ k: String) -> Float { guard let v = msYaml(t, k), let f = Float(v) else { msFail("no \(k)") }; return f }
    let eurocImgs = (try? FileManager.default.contentsOfDirectory(atPath: msEuroc + "/mav0/cam0/data"))?.filter { $0.hasSuffix(".png") }.sorted() ?? []
    let tumImgs = (try? FileManager.default.contentsOfDirectory(atPath: msTumvi + "/mav0/cam0/data"))?.filter { $0.hasSuffix(".png") }.sorted() ?? []
    if eurocImgs.count < 400 || tumImgs.count < 400 { msFail("EuRoC / TUM-VI images missing (\(msEuroc), \(msTumvi))") }
    var imu: [(t: Double, w: [Float], a: [Float])] = []
    if let txt = try? String(contentsOfFile: msEuroc + "/mav0/imu0/data.csv", encoding: .utf8) {
        for line in txt.split(whereSeparator: { $0.isNewline }) where line.first != "#" {
            let v = line.split(separator: ",").compactMap { Double($0.trimmingCharacters(in: .whitespaces)) }
            if v.count >= 7 { imu.append((v[0] * 1e-9, [Float(v[1]), Float(v[2]), Float(v[3])], [Float(v[4]), Float(v[5]), Float(v[6])])) }
        }
    }
    if imu.isEmpty { msFail("no EuRoC imu0") }

    emit("VOC \(msVoc)")
    // cameras: 0 EuRoC pinhole (stored in the atlas), 1 a pinhole the atlas does not store,
    // 2 / 3 TUM-VI KB8 cam0 / cam1 (stored), 4 a KB8 right camera the atlas does not store
    let efx = yf(ey, "Camera1.fx"), efy = yf(ey, "Camera1.fy"), ecx = yf(ey, "Camera1.cx"), ecy = yf(ey, "Camera1.cy")
    let edist = ["Camera1.k1", "Camera1.k2", "Camera1.p1", "Camera1.p2"].map { msH(yf(ey, $0)) }.joined(separator: " ")
    emit("CAMP \([efx, efy, ecx, ecy].map(msH).joined(separator: " "))")
    emit("CAMP \([efx * 1.01, efy * 1.01, ecx, ecy].map(msH).joined(separator: " "))")
    func kb(_ c: String) -> String {
        ["fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"].map { msH(yf(ty, "\(c).\($0)")) }.joined(separator: " ")
    }
    let lap1 = "\(Int(yf(ty, "Camera1.overlappingBegin"))) \(Int(yf(ty, "Camera1.overlappingEnd")))"
    let lap2 = "\(Int(yf(ty, "Camera2.overlappingBegin"))) \(Int(yf(ty, "Camera2.overlappingEnd")))"
    emit("CAMKB \(kb("Camera1")) \(lap1)")
    emit("CAMKB \(kb("Camera2")) \(lap2)")
    do {
        var p = ["fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"].map { yf(ty, "Camera2.\($0)") }
        p[0] *= 1.02; p[1] *= 1.02
        emit("CAMKB \(p.map(msH).joined(separator: " ")) \(lap2)")
    }
    emit("ADDCAM 0"); emit("ADDCAM 2"); emit("ADDCAM 3")
    let nf = Int(yf(ey, "ORBextractor.nFeatures")), sf = yf(ey, "ORBextractor.scaleFactor")
    let nl = Int(yf(ey, "ORBextractor.nLevels")), ini = Int(yf(ey, "ORBextractor.iniThFAST")), mn = Int(yf(ey, "ORBextractor.minThFAST"))
    emit("EXT \(nf) \(msH(sf)) \(nl) \(ini) \(mn)")
    emit("EXT \(Int(yf(ty, "ORBextractor.nFeatures"))) \(msH(yf(ty, "ORBextractor.scaleFactor"))) \(Int(yf(ty, "ORBextractor.nLevels"))) \(Int(yf(ty, "ORBextractor.iniThFAST"))) \(Int(yf(ty, "ORBextractor.minThFAST")))")
    emit("EXT \(Int(yf(ty, "ORBextractor.nFeatures"))) \(msH(yf(ty, "ORBextractor.scaleFactor"))) \(Int(yf(ty, "ORBextractor.nLevels"))) \(Int(yf(ty, "ORBextractor.iniThFAST"))) \(Int(yf(ty, "ORBextractor.minThFAST")))")
    guard let tbc = msYamlMatrix(ey, "IMU.T_b_c1"), tbc.count == 16 else { msFail("no IMU.T_b_c1") }
    let tbcQ = msQuat(tbc)
    let tbcS = (tbcQ + [tbc[3], tbc[7], tbc[11]]).map(msH).joined(separator: " ")
    let noise = ["IMU.NoiseGyro", "IMU.NoiseAcc", "IMU.GyroWalk", "IMU.AccWalk"].map { msH(yf(ey, $0)) }.joined(separator: " ")
    guard let tlr = msYamlMatrix(ty, "Stereo.T_c1_c2"), tlr.count == 16 else { msFail("no Stereo.T_c1_c2") }
    let tlrS = (msQuat(tlr) + [tlr[3], tlr[7], tlr[11]]).map(msH).joined(separator: " ")

    // ---- map 0: EuRoC MH_01, 20 keyframes ----
    var kfFrameN: [Int] = []      // N of each KF (generator only)
    var kfNLeft: [Int] = []
    var nKF = 0, nMP = 0, nFrame = 0
    var frameN: [Int] = []
    // the frames' N are known only after extraction: the generator asks Swift for them (same extractor)
    let vocG = ORBVocabulary()
    _ = vocG
    func frameNs(_ path: String, _ cam: GeometricCamera, _ ext: ORBExtractor) -> Int {
        guard let g = msGray(path) else { msFail("cannot read \(path)") }
        Frame.mbInitialComputations = true
        let f = Frame(OrbGrayImage(width: g.width, height: g.height, pixels: g.data), 0, ext, ORBVocabulary(), cam, [0, 0, 0, 0], 0, 0, nil, IMU.Calib())
        return f.N
    }
    let genExt = ORBExtractor(nFeatures: nf, scaleFactor: sf, nLevels: nl, iniThFAST: ini, minThFAST: mn)
    let genCam = Pinhole([efx, efy, ecx, ecy])
    let start0 = 100, step0 = 12
    var prevT: Double? = nil
    var imuNext = 0
    for i in 0..<20 {
        let name = eurocImgs[start0 + i * step0]
        let path = msEuroc + "/mav0/cam0/data/" + name
        let ts = Double(name.dropLast(4))! * 1e-9
        let img = writeImage(path)
        let cam = i == 19 ? 1 : 0
        emit("FRAME \(img) \(msHD(ts)) \(cam) 0 \(edist) \(msH(0)) \(msH(0))")
        frameN.append(frameNs(path, genCam, genExt))
        emit("FPOSE \(nFrame) \(randomPose(0.5, 1.0))")
        emit("FBIAS \(nFrame) \(r6(0.05))")
        if let pt = prevT {
            emit("PREINT \(nFrame) \(r6(0.02)) \(tbcS) \(noise)")
            while imuNext < imu.count && imu[imuNext].t <= pt { imuNext += 1 }
            var last = pt
            while imuNext < imu.count && imu[imuNext].t <= ts {
                let s = imu[imuNext]
                let dt = Float(s.t - last)
                emit("IMU \(nFrame) \((s.a + s.w).map(msH).joined(separator: " ")) \(msH(dt))")
                last = s.t
                imuNext += 1
            }
            if rng.chance(0.4) { emit("PRESETBIAS \(nFrame) \(r6(0.03))") }
        }
        prevT = ts
        emit("KF \(nFrame)")
        if rng.chance(0.6) { emit("KFVEL \(nKF) \(msH(rng.range(-2, 2))) \(msH(rng.range(-2, 2))) \(msH(rng.range(-2, 2)))") }
        emit("KFBOW \(nKF)")
        kfFrameN.append(frameN[nFrame]); kfNLeft.append(-1)
        nFrame += 1; nKF += 1
    }
    let map0KFs = Array(0..<20)
    var used = [Set<Int>](repeating: [], count: 32)
    var mpObs: [[Int]] = []
    func freeIdx(_ k: Int, _ lo: Int = 0, _ hi: Int? = nil) -> Int? {
        let h = hi ?? kfFrameN[k]
        if h - lo <= 0 { return nil }
        for _ in 0..<1000 {
            let i = lo + rng.int(h - lo)
            if !used[k].contains(i) { used[k].insert(i); return i }
        }
        return nil
    }
    func makeMP(_ observers: [Int], ref: Int? = nil, right: [Int: Bool] = [:]) {
        let pos = [rng.range(-3, 3), rng.range(-3, 3), rng.range(1, 8)].map(msH).joined(separator: " ")
        var lines: [String] = []
        var obs: [Int] = []
        for k in observers {
            var idx: Int?
            if right[k] == true { idx = freeIdx(k, kfNLeft[k]) } else { idx = freeIdx(k, 0, kfNLeft[k] >= 0 ? kfNLeft[k] : nil) }
            guard let i = idx else { continue }
            lines.append("OBS \(nMP) \(k) \(i)")
            obs.append(k)
            if right[k] == nil && kfNLeft[k] >= 0 && rng.chance(0.5), let r = freeIdx(k, kfNLeft[k]) {
                lines.append("OBS \(nMP) \(k) \(r)")   // the same point in the right image: tuple (l, r)
            }
        }
        emit("MP \(ref ?? obs.first ?? observers[0]) \(pos)")
        lines.forEach(emit)
        emit("CDD \(nMP)"); emit("UND \(nMP)")
        mpObs.append(obs)
        nMP += 1
    }
    for _ in 0..<360 {
        let k = 2 + rng.int(6)
        var order = map0KFs
        for i in stride(from: order.count - 1, to: 0, by: -1) { order.swapAt(i, rng.int(i + 1)) }
        // mostly neighbours: a window of 6 keyframes around a centre
        let c = rng.int(20)
        let near = map0KFs.filter { abs($0 - c) <= 4 }.shuffledDet(&rng)
        let obs = rng.chance(0.8) ? Array(near.prefix(k)) : Array(order.prefix(k))
        makeMP(obs)
    }
    for k in map0KFs { emit("UPDCONN \(k)") }
    for k in 0..<19 { emit("PREVNEXT \(k) \(k + 1)") }
    emit("LOOPEDGE 16 3"); emit("LOOPEDGE 3 16"); emit("LOOPEDGE 18 5"); emit("LOOPEDGE 5 18")
    emit("MERGEEDGE 12 2"); emit("MERGEEDGE 2 12")
    emit("ORIGIN 0 0")
    emit("NOTERASE 4")
    emit("MAPFLAGS 0")
    // KeyFrame::SetBadFlag of keyframe 7 (6 / 8 keep it as mNextKF / mPrevKF), map point SetBadFlag / Replace
    emit("KFBAD 7")
    let mp0Count = nMP
    for _ in 0..<6 { emit("MPBAD \(rng.int(mp0Count))") }
    for _ in 0..<4 { let a = rng.int(mp0Count); let b = rng.int(mp0Count); if a != b { emit("REPL \(a) \(b)") } }

    // ---- map 1: TUM-VI room1, 8 keyframes of cam0 + 2 two-camera keyframes ----
    emit("NEWMAP")
    let genKB1 = KannalaBrandt8(["fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"].map { yf(ty, "Camera1.\($0)") }, 1e-6)
    let genExtT = ORBExtractor(nFeatures: Int(yf(ty, "ORBextractor.nFeatures")), scaleFactor: yf(ty, "ORBextractor.scaleFactor"),
                               nLevels: Int(yf(ty, "ORBextractor.nLevels")), iniThFAST: Int(yf(ty, "ORBextractor.iniThFAST")),
                               minThFAST: Int(yf(ty, "ORBextractor.minThFAST")))
    let start1 = 300, step1 = 15
    var map1KFs: [Int] = []
    for i in 0..<12 {
        if i == 10 {
            // map 2 (empty) is created, then the atlas changes back to map 1, which grows past
            // mnLastInitKFidMap: Atlas::PreSave moves it (max KF id + 1), and the empty map that is not
            // the current one is set bad
            emit("NEWMAP")
            emit("CHANGEMAP 1")
        }
        let name = tumImgs[start1 + i * step1]
        let ts = Double(name.dropLast(4))! * 1e-9
        let pathL = msTumvi + "/mav0/cam0/data/" + name
        let imgL = writeImage(pathL)
        if i == 4 || i == 8 {
            let pathR = msTumvi + "/mav0/cam1/data/" + name
            let imgR = writeImage(pathR)
            let cam2 = i == 4 ? 3 : 4
            emit("FRAME2 \(imgL) \(imgR) \(msHD(ts)) 2 \(cam2) 1 2 \(tlrS) \(msH(0)) \(msH(40))")
            // N / Nleft of the two-camera frame: built with the port's constructor (verified bit-exact
            // by oss_check/frame-stereo)
            guard let gL = msGray(pathL), let gR = msGray(pathR) else { msFail("cannot read \(pathR)") }
            Frame.mbInitialComputations = true
            let k2 = KannalaBrandt8(["fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"].map { yf(ty, "Camera2.\($0)") }, 1e-6)
            genKB1.mvLappingArea = [Int(yf(ty, "Camera1.overlappingBegin")), Int(yf(ty, "Camera1.overlappingEnd"))]
            k2.mvLappingArea = [Int(yf(ty, "Camera2.overlappingBegin")), Int(yf(ty, "Camera2.overlappingEnd"))]
            var K = Matrix3f.identity
            K[r: 0, c: 0] = genKB1.getParameter(0); K[r: 1, c: 1] = genKB1.getParameter(1)
            K[r: 0, c: 2] = genKB1.getParameter(2); K[r: 1, c: 2] = genKB1.getParameter(3)
            let eR = ORBExtractor(nFeatures: Int(yf(ty, "ORBextractor.nFeatures")), scaleFactor: yf(ty, "ORBextractor.scaleFactor"),
                                  nLevels: Int(yf(ty, "ORBextractor.nLevels")), iniThFAST: Int(yf(ty, "ORBextractor.iniThFAST")),
                                  minThFAST: Int(yf(ty, "ORBextractor.minThFAST")))
            let T = Sophus.SE3f(Quaternionf(w: msQuat(tlr)[0], x: msQuat(tlr)[1], y: msQuat(tlr)[2], z: msQuat(tlr)[3]),
                                Vector3f(tlr[3], tlr[7], tlr[11]))
            let f = Frame(OrbGrayImage(width: gL.width, height: gL.height, pixels: gL.data),
                          OrbGrayImage(width: gR.width, height: gR.height, pixels: gR.data), ts, genExtT, eR, ORBVocabulary(), K,
                          [0, 0, 0, 0], 0, 40, genKB1, k2, T, nil, IMU.Calib())
            frameN.append(f.N); kfFrameN.append(f.N); kfNLeft.append(f.Nleft)
        } else {
            emit("FRAME \(imgL) \(msHD(ts)) 2 1 \(msH(0)) \(msH(0)) \(msH(0)) \(msH(0)) \(msH(0)) \(msH(0))")
            let n = frameNs(pathL, genKB1, genExtT)
            frameN.append(n); kfFrameN.append(n); kfNLeft.append(-1)
        }
        emit("FPOSE \(nFrame) \(randomPose(0.5, 1.0))")
        emit("KF \(nFrame)")
        emit("KFBOW \(nKF)")
        map1KFs.append(nKF)
        nFrame += 1; nKF += 1
    }
    let mp1Start = nMP
    for _ in 0..<170 {
        let k = 2 + rng.int(5)
        let c = rng.int(map1KFs.count)
        let near = map1KFs.filter { abs($0 - map1KFs[c]) <= 3 }.shuffledDet(&rng)
        var right: [Int: Bool] = [:]
        for kk in near where kfNLeft[kk] >= 0 && rng.chance(0.3) { right[kk] = true }   // right keypoint only: (-1, r)
        makeMP(Array(near.prefix(k)), right: right)
    }
    // map points of map 1 whose reference keyframe is in map 0 (and does not observe them)
    for _ in 0..<3 { makeMP(Array(map1KFs.shuffledDet(&rng).prefix(3)), ref: 1 + rng.int(5)) }
    // map points of map 0 observed by keyframes of map 1 (>= 4 map-0 observers, so they stay good when
    // Map::PreSave erases the foreign observation)
    var crossed = 0
    for m in 0..<mp0Count where crossed < 12 && mpObs[m].count >= 4 && !mpObs[m].contains(7) {
        let k = map1KFs[rng.int(map1KFs.count)]
        if let i = freeIdx(k, 0, kfNLeft[k] >= 0 ? kfNLeft[k] : nil) {
            emit("OBS \(m) \(k) \(i)")
            crossed += 1
        }
    }
    for k in map1KFs { emit("UPDCONN \(k)") }
    // a spanning-tree parent in the other map (ChangeParent keeps the old parent's child entry, as the C++)
    emit("CHANGEPARENT 21 3")
    emit("PREVNEXT 19 20")
    for i in 0..<(map1KFs.count - 1) { emit("PREVNEXT \(map1KFs[i]) \(map1KFs[i + 1])") }
    emit("MERGEEDGE 22 9"); emit("MERGEEDGE 9 22"); emit("MERGEEDGE 25 28"); emit("MERGEEDGE 28 25")
    emit("LOOPEDGE 27 21"); emit("LOOPEDGE 21 27")
    emit("ORIGIN 1 20")
    _ = mp1Start

    emit("SENTINEL 777777")
    emit("CHECKORDER")
    // the generator built frames and cameras of its own (to know N / Nleft): the counters start again
    // as in the fresh oracle process
    Frame.nNextId = 0
    GeometricCamera.nNextId = 0
    emit("DUMP PRE 0")
    emit("PRESAVE")
    emit("DUMP BAK 1")
    emit("EMULOAD")
    emit("DUMP EMU 1")
    emit("POSTLOAD")
    emit("DUMP POST 1")
    emit("DUMPKFDB POST 2")
    // a second save of the loaded atlas, and its load
    emit("PRESAVE")
    emit("DUMP BAK2 1")
    emit("EMULOAD")
    emit("POSTLOAD")
    emit("DUMP POST2 1")
    emit("DUMPKFDB POST2 2")

    let specPath = msWork + "/spec.txt"
    try! (spec.joined(separator: "\n") + "\n").write(toFile: specPath, atomically: true, encoding: .utf8)
    print("map-serialization check: script \(specPath): \(spec.count) operations, \(nKF) keyframes, \(nMP) map points, \(nImg) images")

    // ---- C++ oracle ----
    let cppOut = msWork + "/out_cpp.txt"
    do {
        let p = Process()
        p.executableURL = URL(fileURLWithPath: msOracle)
        p.arguments = [specPath, cppOut]
        let errPipe = Pipe()
        p.standardError = errPipe
        p.standardOutput = errPipe
        try p.run()
        let errData = errPipe.fileHandleForReading.readDataToEndOfFile()
        p.waitUntilExit()
        let errText = String(decoding: errData, as: UTF8.self)
        try? errText.write(toFile: msWork + "/oracle_stderr.txt", atomically: true, encoding: .utf8)
        for l in errText.split(separator: "\n") where l.hasPrefix("ADDRESS ORDER") { print("oracle: \(l)") }
        if p.terminationStatus != 0 { msFail("oracle failed with status \(p.terminationStatus); see \(msWork)/oracle_stderr.txt") }
    } catch {
        msFail("cannot run oracle \(msOracle): \(error)")
    }

    // ---- the same script on OrbSlamSwift ----
    fflush(stdout)
    let savedStdout = dup(1)
    let logFd = open(msWork + "/swift_stdout.txt", O_WRONLY | O_CREAT | O_TRUNC, 0o644)
    dup2(logFd, 1)

    var imgs: [Int: (Int, Int, [UInt8])] = [:]
    func image(_ i: Int) -> OrbGrayImage {
        if imgs[i] == nil {
            let d = [UInt8](try! Data(contentsOf: URL(fileURLWithPath: msWork + "/img_\(i).raw")))
            let w = d.withUnsafeBytes { Int($0.loadUnaligned(fromByteOffset: 0, as: Int32.self)) }
            let h = d.withUnsafeBytes { Int($0.loadUnaligned(fromByteOffset: 4, as: Int32.self)) }
            imgs[i] = (w, h, Array(d[8...]))
        }
        let v = imgs[i]!
        return OrbGrayImage(width: v.0, height: v.1, pixels: v.2)
    }
    func se3(_ t: [Substring], _ i: Int) -> Sophus.SE3f {
        Sophus.SE3f(Quaternionf(w: msPF(t[i]), x: msPF(t[i + 1]), y: msPF(t[i + 2]), z: msPF(t[i + 3])),
                    Vector3f(msPF(t[i + 4]), msPF(t[i + 5]), msPF(t[i + 6])))
    }
    func bias(_ t: [Substring], _ i: Int) -> IMU.Bias {
        IMU.Bias(msPF(t[i]), msPF(t[i + 1]), msPF(t[i + 2]), msPF(t[i + 3]), msPF(t[i + 4]), msPF(t[i + 5]))
    }
    let D = MSDumper()
    var voc: ORBVocabulary! = nil
    var atlas: Atlas! = nil
    var kfdb: KeyFrameDatabase! = nil
    var cams: [GeometricCamera] = []
    var exts: [ORBExtractor] = []
    var frames: [Frame] = []
    var kfs: [KeyFrame] = []
    var mps: [MapPoint] = []
    var maps: [Map] = []
    var kfSaved: [Bool] = [], mpSaved: [Bool] = []
    func registerCurrent() {
        if let m = atlas.mpCurrentMap, !maps.contains(where: { $0 === m }) { maps.append(m) }
    }
    func dumpAll(_ tag: String, _ backups: Bool) {
        D.atlas(tag, atlas)
        for (i, m) in maps.enumerated() { D.map(tag, i, m, backups) }
        for (k, kf) in kfs.enumerated() where !backups || kfSaved[k] { D.kf(tag, k, kf, backups) }
        for (m, p) in mps.enumerated() where !backups || mpSaved[m] { D.mp(tag, m, p, backups) }
    }
    for line in spec {
        let t = line.split(separator: " ")
        if t.isEmpty || t[0].hasPrefix("#") { continue }
        switch t[0] {
        case "VOC":
            voc = ORBVocabulary()
            if !voc.loadFromBinaryFile(String(t[1])) { msFail("cannot load vocabulary \(t[1])") }
            kfdb = KeyFrameDatabase(voc)
            atlas = Atlas(0)
            atlas.SetKeyFrameDababase(kfdb)
            atlas.SetORBVocabulary(voc)
            D.voc = voc; D.kfdb1 = kfdb
            registerCurrent()
            D.out.append("VOC words=\(voc.size())")
        case "CAMP":
            cams.append(Pinhole([msPF(t[1]), msPF(t[2]), msPF(t[3]), msPF(t[4])]))
            D.cams = cams
            D.out.append("CAM \(cams.count - 1) id=\(cams.last!.GetId()) type=\(cams.last!.GetType())")
        case "CAMKB":
            let c = KannalaBrandt8((1...8).map { msPF(t[$0]) }, 1e-6)
            c.mvLappingArea = [msPI(t[9]), msPI(t[10])]
            cams.append(c)
            D.cams = cams
            D.out.append("CAM \(cams.count - 1) id=\(c.GetId()) type=\(c.GetType())")
        case "ADDCAM":
            let r = atlas.AddCamera(cams[msPI(t[1])])
            D.out.append("ADDCAM \(t[1]) -> \(r.GetId())")
        case "EXT":
            exts.append(ORBExtractor(nFeatures: msPI(t[1]), scaleFactor: msPF(t[2]), nLevels: msPI(t[3]),
                                     iniThFAST: msPI(t[4]), minThFAST: msPI(t[5])))
        case "FRAME":
            Frame.mbInitialComputations = true
            let f = Frame(image(msPI(t[1])), msPD(t[2]), exts[msPI(t[4])], voc, cams[msPI(t[3])],
                          (5...8).map { msPF(t[$0]) }, msPF(t[9]), msPF(t[10]), nil, IMU.Calib())
            frames.append(f)
            D.out.append("FRAME \(frames.count - 1) id=\(f.mnId) N=\(f.N)")
        case "FRAME2":
            let c1 = cams[msPI(t[4])]
            var K = Matrix3f.identity
            K[r: 0, c: 0] = c1.getParameter(0); K[r: 1, c: 1] = c1.getParameter(1)
            K[r: 0, c: 2] = c1.getParameter(2); K[r: 1, c: 2] = c1.getParameter(3)
            Frame.mbInitialComputations = true
            let f = Frame(image(msPI(t[1])), image(msPI(t[2])), msPD(t[3]), exts[msPI(t[6])], exts[msPI(t[7])], voc, K,
                          [0, 0, 0, 0], msPF(t[15]), msPF(t[16]), c1, cams[msPI(t[5])], se3(t, 8), nil, IMU.Calib())
            frames.append(f)
            D.out.append("FRAME \(frames.count - 1) id=\(f.mnId) N=\(f.N) Nleft=\(f.Nleft) Nright=\(f.Nright)")
        case "PREINT":
            let c = IMU.Calib(se3(t, 8), msPF(t[15]), msPF(t[16]), msPF(t[17]), msPF(t[18]))
            frames[msPI(t[1])].mpImuPreintegrated = IMU.Preintegrated(bias(t, 2), c)
        case "IMU":
            frames[msPI(t[1])].mpImuPreintegrated!.IntegrateNewMeasurement(
                Vector3f(msPF(t[2]), msPF(t[3]), msPF(t[4])), Vector3f(msPF(t[5]), msPF(t[6]), msPF(t[7])), msPF(t[8]))
        case "PRESETBIAS":
            frames[msPI(t[1])].mpImuPreintegrated!.SetNewBias(bias(t, 2))
        case "FPOSE": frames[msPI(t[1])].SetPose(se3(t, 2))
        case "FBIAS": frames[msPI(t[1])].mImuBias = bias(t, 2)
        case "KF":
            let kf = KeyFrame(frames[msPI(t[1])], atlas.GetCurrentMap(), kfdb)
            kfs.append(kf)
            atlas.AddKeyFrame(kf)
        case "KFPOSE": kfs[msPI(t[1])].SetPose(se3(t, 2))
        case "KFVEL": kfs[msPI(t[1])].SetVelocity(Vector3f(msPF(t[2]), msPF(t[3]), msPF(t[4])))
        case "KFBOW": kfs[msPI(t[1])].ComputeBoW()
        case "MP":
            let p = MapPoint(Vector3f(msPF(t[2]), msPF(t[3]), msPF(t[4])), kfs[msPI(t[1])], atlas.GetCurrentMap())
            mps.append(p)
            atlas.AddMapPoint(p)
        case "OBS":
            let p = mps[msPI(t[1])], kf = kfs[msPI(t[2])], idx = msPI(t[3])
            p.AddObservation(kf, idx)
            kf.AddMapPoint(p, idx)
        case "CDD": mps[msPI(t[1])].ComputeDistinctiveDescriptors()
        case "UND": mps[msPI(t[1])].UpdateNormalAndDepth()
        case "REPL": mps[msPI(t[1])].Replace(mps[msPI(t[2])])
        case "MPBAD": mps[msPI(t[1])].SetBadFlag()
        case "KFBAD": kfs[msPI(t[1])].SetBadFlag()
        case "UPDCONN": kfs[msPI(t[1])].UpdateConnections()
        case "CHANGEPARENT": kfs[msPI(t[1])].ChangeParent(kfs[msPI(t[2])])
        case "LOOPEDGE": kfs[msPI(t[1])].AddLoopEdge(kfs[msPI(t[2])])
        case "MERGEEDGE": kfs[msPI(t[1])].AddMergeEdge(kfs[msPI(t[2])])
        case "PREVNEXT":
            kfs[msPI(t[1])].mNextKF = kfs[msPI(t[2])]
            kfs[msPI(t[2])].mPrevKF = kfs[msPI(t[1])]
        case "NOTERASE": kfs[msPI(t[1])].SetNotErase()
        case "ORIGIN": maps[msPI(t[1])].mvpKeyFrameOrigins.append(kfs[msPI(t[2])])
        case "MAPFLAGS":
            let m = maps[msPI(t[1])]
            m.SetInertialSensor(); m.SetImuInitialized(); m.SetIniertialBA1(); m.SetIniertialBA2(); m.InformNewBigChange()
        case "NEWMAP":
            atlas.CreateNewMap()
            registerCurrent()
        case "CHANGEMAP": atlas.ChangeMap(maps[msPI(t[1])])
        case "SENTINEL":
            for p in mps { p.mBackupRefKFId = msPI(t[1]) }
        case "PRESAVE":
            for kf in kfs where D.kfHadPre[ObjectIdentifier(kf)] == nil {
                D.kfHadPre[ObjectIdentifier(kf)] = kf.mpImuPreintegrated != nil ? 1 : 0
            }
            atlas.PreSave()
            kfSaved = [Bool](repeating: false, count: kfs.count)
            mpSaved = [Bool](repeating: false, count: mps.count)
            for m in atlas.mvpBackupMaps {
                for k in m.mvpBackupKeyFrames { kfSaved[kfs.firstIndex { $0 === k }!] = true }
                for p in m.mvpBackupMapPoints { mpSaved[mps.firstIndex { $0 === p }!] = true }
            }
            D.out.append("PRESAVE saved keyframes=\(kfSaved.filter { $0 }.count) mappoints=\(mpSaved.filter { $0 }.count) maps=\(atlas.mvpBackupMaps.count)")
        case "EMULOAD":
            D.kfdb2 = msEmulateLoad(atlas, voc)
        case "POSTLOAD": atlas.PostLoad()
        case "DUMP": dumpAll(String(t[1]), msPI(t[2]) != 0)
        case "DUMPKFDB": D.kfdb(String(t[1]), t[2] == "2" ? D.kfdb2! : kfdb)
        case "CHECKORDER": break
        default: msFail("unknown op \(t[0])")
        }
    }
    // the C++ oracle's PRESAVE keeps the first value of kfHadPre too (oracle.cpp)
    fflush(stdout)
    dup2(savedStdout, 1)
    close(logFd)
    let swiftOut = msWork + "/out_swift.txt"
    try! (D.out.joined(separator: "\n") + "\n").write(toFile: swiftOut, atomically: true, encoding: .utf8)

    // ---- compare ----
    let cpp = (try! String(contentsOfFile: cppOut, encoding: .utf8)).split(separator: "\n").map(String.init)
    let sw = D.out
    var diffs = 0
    var shown = 0
    var perTag: [String: Int] = [:]
    for i in 0..<max(cpp.count, sw.count) {
        let a = i < cpp.count ? cpp[i] : "<missing>", b = i < sw.count ? sw[i] : "<missing>"
        let tag = String(a.split(separator: " ").prefix(2).joined(separator: " "))
        perTag[tag, default: 0] += 1
        if a == b { continue }
        diffs += 1
        if shown < 12 {
            shown += 1
            let fa = a.split(separator: " "), fb = b.split(separator: " ")
            var parts: [String] = []
            for j in 0..<max(fa.count, fb.count) {
                let x = j < fa.count ? String(fa[j]) : "<none>", y = j < fb.count ? String(fb[j]) : "<none>"
                if x != y { parts.append("C++ \(x.prefix(300))  Swift \(y.prefix(300))") }
            }
            print("DIFF line \(i + 1): \(fa.prefix(3).joined(separator: " "))\n   " + parts.joined(separator: "\n   "))
        }
    }
    let counts = perTag.filter { $0.key.contains(" ") }.sorted { $0.key < $1.key }.map { "\($0.key) \($0.value)" }.joined(separator: ", ")
    print("compared \(cpp.count) C++ lines with \(sw.count) Swift lines (\(counts))")
    if diffs == 0 && cpp.count == sw.count {
        print("MAP-SERIALIZATION ORACLE CHECK PASSED: all \(cpp.count) lines identical")
    } else {
        print("MAP-SERIALIZATION ORACLE CHECK FAILED: \(diffs) lines differ")
        msExit = 1
    }
}

extension Array {
    func shuffledDet(_ rng: inout MSRng) -> [Element] {
        var a = self
        for i in stride(from: a.count - 1, to: 0, by: -1) { a.swapAt(i, rng.int(i + 1)) }
        return a
    }
}

// MARK: - 2. round trip on a real run of the port

func msRoundTrip(_ root: String, _ yaml: String) {
    guard let stampText = try? String(contentsOfFile: root + "/timestamps.txt", encoding: .utf8) else { msFail("no timestamps.txt in \(root)") }
    let stamps: [Int64] = stampText.split(whereSeparator: { $0.isNewline || $0 == " " || $0 == "\t" }).compactMap { Int64($0) }
    var imu: [[Double]] = []
    if let imuText = try? String(contentsOfFile: root + "/mav0/imu0/data.csv", encoding: .utf8) {
        for line in imuText.split(whereSeparator: { $0.isNewline }) where line.first != "#" {
            let v = line.split(whereSeparator: { $0 == "," || $0 == " " || $0 == "\t" || $0 == "\r" }).compactMap { Double($0) }
            if v.count >= 7 { imu.append([v[0] * 1e-9, v[4], v[5], v[6], v[1], v[2], v[3]]) }
        }
    }
    fflush(stdout)
    let savedStdout = dup(1)
    dup2(2, 1)
    var options: OrbSlamOptions? = nil
    if let list = ProcessInfo.processInfo.environment["OSS_OPTIONS"] {
        var o = OrbSlamOptions()
        let unknown = o.apply(list)
        if !unknown.isEmpty { msFail("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))") }
        options = o
    }
    guard let slam = System(msVoc, yaml, msRealMono ? .MONOCULAR : .IMU_MONOCULAR, false, options: options) else { msFail("System not created") }
    // the frame loop of scripts/oss_run (IMU grouping, holding back frames with < 2 samples)
    var next = 0
    while next < imu.count && imu[next][0] <= Double(stamps[0]) * 1e-9 { next += 1 }
    if next > 0 { next -= 1 }
    var held: [IMU.Point] = []
    var started = false
    for k in 0..<min(stamps.count, msRealFrames) {
        guard let g = msGray(root + "/mav0/cam0/data/\(stamps[k]).png") else { msFail("cannot read image \(stamps[k])") }
        let t = Double(stamps[k]) * 1e-9
        var samples: [IMU.Point] = []
        if k > 0 {
            while next < imu.count && imu[next][0] <= t {
                let s = imu[next]
                samples.append(IMU.Point(Float(s[1]), Float(s[2]), Float(s[3]), Float(s[4]), Float(s[5]), Float(s[6]), s[0]))
                next += 1
            }
        }
        if !msRealMono {
            held.append(contentsOf: samples)
            if started && held.count < 2 { continue }
            samples = held
            held.removeAll()
            started = true
        } else {
            samples = []
        }
        _ = slam.TrackMonocular(OrbGrayImage(width: g.width, height: g.height, pixels: g.data), t, samples)
    }
    slam.Shutdown()
    fflush(stdout)
    dup2(savedStdout, 1)
    let atlas = slam.GetAtlas()!
    // System's database and vocabulary (the C++ System gives them to the atlas only when it loads one)
    guard let runDB = slam.mpKeyFrameDatabase, let voc = slam.mpVocabulary else { msFail("System has no keyframe database") }
    let allMaps = atlas.GetAllMaps()
    let rec = ((root as NSString).deletingLastPathComponent as NSString).lastPathComponent
    let opt = ProcessInfo.processInfo.environment["OSS_OPTIONS"].map { ", OSS_OPTIONS=\($0)" } ?? ""
    print("round trip: \(rec) \(msRealMono ? "mono" : "mono-inertial")\(opt), \(min(stamps.count, msRealFrames)) frames, \(allMaps.count) maps, " +
          allMaps.map { "\($0.GetId()):\($0.KeyFramesInMap())kf/\($0.MapPointsInMap())mp" }.joined(separator: " "))

    // the run's keyframe database, per word as sets of keyframe ids
    var runWords: [Int: Set<Int>] = [:]
    for (w, l) in runDB.mvInvertedFile.enumerated() where !l.isEmpty { runWords[w] = Set(l.map { $0.mnId }) }

    fflush(stdout)
    dup2(2, 1)
    let D = MSDumper()
    for kf in allMaps.flatMap({ $0.GetAllKeyFrames() }) { D.kfHadPre[ObjectIdentifier(kf)] = kf.mpImuPreintegrated != nil ? 1 : 0 }
    atlas.PreSave()
    var savedKF: [ObjectIdentifier: ObjectIdentifier] = [:], savedMP: [ObjectIdentifier: ObjectIdentifier] = [:]
    var order: [KeyFrame] = [], orderMP: [MapPoint] = []
    for m in atlas.mvpBackupMaps {
        for k in m.mvpBackupKeyFrames { savedKF[ObjectIdentifier(k)] = ObjectIdentifier(m); order.append(k) }
        for p in m.mvpBackupMapPoints { savedMP[ObjectIdentifier(p)] = ObjectIdentifier(m); orderMP.append(p) }
    }
    D.savedKF = savedKF; D.savedMP = savedMP
    let maps = atlas.mvpBackupMaps
    func dump(_ tag: String) {
        D.atlas(tag, atlas)
        for (i, m) in maps.enumerated() { D.map(tag, i, m, false) }
        for (k, kf) in order.enumerated() { D.kf(tag, k, kf, false) }
        for (i, p) in orderMP.enumerated() { D.mp(tag, i, p, false) }
    }
    dump("D")
    let d1 = D.out
    let cut1 = D.cut
    D.out = []
    D.cut = 0
    let newDB = msEmulateLoad(atlas, voc)
    atlas.PostLoad()
    dump("D")
    let d2 = D.out
    fflush(stdout)
    dup2(savedStdout, 1)
    // MS_DUMP_DIR=<dir>: write the two dumps (for a closer look at a difference)
    if let dir = ProcessInfo.processInfo.environment["MS_DUMP_DIR"] {
        try? (d1.joined(separator: "\n") + "\n").write(toFile: dir + "/roundtrip_before.txt", atomically: true, encoding: .utf8)
        try? (d2.joined(separator: "\n") + "\n").write(toFile: dir + "/roundtrip_after.txt", atomically: true, encoding: .utf8)
    }

    // compare field by field; the allowed differences are the members the C++ does not restore either
    var bad = 0
    var allowed: [String: Int] = [:]
    var fieldDiffs: [String: Int] = [:]
    if d1.count != d2.count { print("ROUND TRIP: \(d1.count) lines before, \(d2.count) after"); bad += 1 }
    for (a, b) in zip(d1, d2) where a != b {
        let fa = a.split(separator: " "), fb = b.split(separator: " ")
        let kind = String(fa[1])
        if fa.count != fb.count { bad += 1; print("ROUND TRIP DIFF (fields): \(a.prefix(200))\n   \(b.prefix(200))"); continue }
        for (x, y) in zip(fa, fb) where x != y {
            let name = String(x.split(separator: "=").first ?? "")
            let key = "\(kind) \(name)"
            let ok: Bool
            switch key {
            case "ATLAS cur": ok = y == "cur=-1"
            // the maps' id:bad:inuse: only inuse may change, to 0 (see MAP inuse)
            case "ATLAS maps":
                func strip(_ f: Substring, _ zero: Bool) -> [String] {
                    f.dropFirst(6).dropLast().split(separator: ",").map { e -> String in
                        let p = e.split(separator: ":")
                        return zero ? "\(p[0]):\(p[1]):0" : String(e)
                    }
                }
                ok = strip(x, true) == strip(y, false)
            case "MAP inuse": ok = y == "inuse=0"
            case "MAP bad": ok = y == "bad=0" && a.contains("kfs=[]")
            case "KF pre": ok = x == "pre=none" && y == "pre=default"
            // PostLoad points mpImuPreintegrated at the keyframe's own backup copy (same values, see "pre")
            case "KF preIsBackup": ok = x == "preIsBackup=0" && y == "preIsBackup=1"
            // PostLoad sets mTrl = mTlr.inverse(): for a one-camera keyframe the conjugate of the identity
            // quaternion, (-0, -0, -0, 1); before, mTrl was the frame's (+0). Equal as numbers.
            // KeyFrame::UpdateConnections stores every covisible keyframe in mConnectedKeyFrameWeights but
            // orders only those with weight >= 15 (or the best one); PostLoad's UpdateBestCovisibles orders
            // all of them. The order before must be a prefix of the one after, and the one after must be
            // mConnectedKeyFrameWeights sorted as UpdateBestCovisibles sorts (weight, then id, descending).
            case "KF ordered", "KF nweights":
                func list(_ tokens: [Substring], _ name: String) -> [(Int, Int)] {
                    guard let t = tokens.first(where: { $0.hasPrefix(name + "=[") }) else { return [] }
                    return t.dropFirst(name.count + 2).dropLast().split(separator: ",").map {
                        let p = $0.split(separator: ":"); return (Int(p[0])!, Int(p[1])!)
                    }
                }
                let before = list(fa, "ordered"), after = list(fb, "ordered"), conn = list(fb, "conn")
                let sorted = conn.sorted { $0.1 != $1.1 ? $0.1 > $1.1 : $0.0 > $1.0 }
                let prefix = before.count <= after.count && zip(before, after).allSatisfy { $0 == $1 }
                ok = prefix && after.count == sorted.count && zip(after, sorted).allSatisfy { $0 == $1 }
                    && fb.contains("nweights=\(after.count)")
            case "KF Trl":
                func vals(_ f: Substring) -> [Float] {
                    f.dropFirst(4).split(separator: ",").map { Float(bitPattern: UInt32($0.dropFirst(), radix: 16)!) }
                }
                ok = vals(x) == vals(y)
            default: ok = false
            }
            if ok { allowed[key, default: 0] += 1 } else {
                fieldDiffs[key, default: 0] += 1
                if fieldDiffs[key]! <= 3 { print("ROUND TRIP DIFF \(fa.prefix(3).joined(separator: " ")): before \(x.prefix(240))  after \(y.prefix(240))") }
                bad += 1
            }
        }
    }
    // the rebuilt keyframe database against the run's
    var dbDiff = 0
    var newWords: [Int: Set<Int>] = [:]
    for (w, l) in newDB.mvInvertedFile.enumerated() where !l.isEmpty { newWords[w] = Set(l.map { $0.mnId }) }
    let savedIds = Set(order.map { $0.mnId })
    // LoopClosing::InsertKeyFrame never queues the keyframe with mnId 0, so the run's database never
    // holds it (LoopClosing adds the keyframes it processes); Map::PostLoad adds every keyframe, as in
    // the C++. The comparison leaves keyframe 0 out and counts the words it adds.
    // Threads mode (finish step, 5 Dec 2026): Shutdown ends LoopClosing::Run after its current pass, so the newest
    // keyframes still in its queue never reach the run's database (the C++ does the same); they are left out as
    // keyframe 0 is (only those newer than every keyframe the run's database holds).
    let inRun = Set(runWords.values.flatMap { $0 })
    let notInRun = savedIds.subtracting(inRun).sorted()
    let maxInRun = inRun.max() ?? -1
    let queuedAtShutdown = (options?.threads ?? false) ? Set(notInRun.filter { $0 > maxInRun }) : []
    var kf0Words = 0, queuedWords = 0
    for w in Set(runWords.keys).union(newWords.keys) {
        let r = (runWords[w] ?? []).intersection(savedIds)
        var n = newWords[w] ?? []
        if n.remove(0) != nil { kf0Words += 1 }
        if !n.isDisjoint(with: queuedAtShutdown) { queuedWords += 1; n.subtract(queuedAtShutdown) }
        if r != n { dbDiff += 1 }
    }
    let runOnly = Set(runWords.values.flatMap { $0 }).subtracting(savedIds).count
    if !notInRun.isEmpty { print("round trip: saved keyframes that the run's database does not hold: \(notInRun) (keyframe 0: in \(kf0Words) words after the load, as in the C++)") }
    if !queuedAtShutdown.isEmpty { print("round trip: threads: keyframes still queued in the loop closer at Shutdown, left out: \(queuedAtShutdown.sorted()) (in \(queuedWords) words after the load)") }
    print("round trip: \(d1.count) dump lines (\(order.count) keyframes, \(orderMP.count) map points, \(maps.count) maps), " +
          "keyframe database: \(newWords.count) words rebuilt, \(dbDiff) differ from the run's (keyframes of the run's database not saved: \(runOnly))")
    // after the load no reference can point outside the saved objects
    print("round trip: references to objects PreSave does not save: \(cut1) before (written as -1 / left out), \(D.cut) after")
    if D.cut != 0 { bad += 1 }
    print("round trip: differences the C++ has too: " + (allowed.isEmpty ? "none" : allowed.sorted { $0.key < $1.key }.map { "\($0.key) \($0.value)" }.joined(separator: ", ")))
    if !fieldDiffs.isEmpty { print("round trip: other differences: " + fieldDiffs.sorted { $0.key < $1.key }.map { "\($0.key) \($0.value)" }.joined(separator: ", ")) }
    if bad == 0 && dbDiff == 0 {
        print("MAP-SERIALIZATION ROUND TRIP PASSED")
    } else {
        print("MAP-SERIALIZATION ROUND TRIP FAILED: \(bad) field differences, \(dbDiff) keyframe database words")
        msExit = 1
    }
}

if !msOracle.isEmpty && !msWork.isEmpty { msOracleCheck() }
if let r = msReal { msRoundTrip(r.root, r.yaml) }
exit(msExit)
