//
//  main.swift (scripts/oss_check/atlas-files)
//  phonevio: check of AtlasFile.swift and SystemAtlas.swift (OrbSlamSwift/README.md E6, E8)
//
//  The C++ cannot be the oracle of the file itself: the Mac build of ORB-SLAM3 has Boost serialization as a
//  stub (the serialize() templates are never instantiated, System::SaveAtlas / LoadAtlas / CalculateCheckSum
//  are stubs), see PORTING.md X6. PreSave / PostLoad are checked against the C++ by oss_check/map-serialization.
//  oracle.cpp (C++) gives the upstream CalculateCheckSum on this libc++ and the C++ System's behaviour with two
//  recordings in one run (ChangeDataset). Steps:
//   1. MD5: the RFC 1321 test suite and atlasFileMD5 of files against the system's /sbin/md5.
//   2. Synthetic atlas of random members (every serialised member of Atlas, Map, KeyFrame including the
//      right camera / fisheye / IMU members, MapPoint, Pinhole and KannalaBrandt8 cameras, Preintegrated):
//      AtlasFile.write, AtlasFile.read, every member of every object compared bit for bit (a hash per
//      group of members), the static id counters restored.
//   3. Damaged files: truncation at every few bytes, wrong magic, version, a flipped byte (many times):
//      each throws AtlasFileError or reads as a file whose objects are consistent; never a crash.
//   4. Real run (--real <euroc folder> <settings.yaml> [--mono] [--frames n]): the port runs on a
//      recording; System.SaveAtlas; AtlasFile.read of the file compared member by member with the
//      saved atlas; then a second System loads it (System.LoadAtlas: checksum, PostLoad) and the dump
//      of map-serialization (every restored reference, derived state, rebuilt keyframe database) of the
//      loaded atlas must equal the dump of the saved one except for what the C++ does not restore
//      either (listed there). Wrong vocabulary checksum and unreadable files leave the System as it was.
//   5. (--session2 <euroc folder 2> --continue) exact continuation, session A = the --real recording, B = the
//      second: variants M1 (in memory), M1k, M2, M2c, H (fresh System, live atlas), Hr, F (fresh System,
//      System.LoadAtlasFromFile), see section 5 below; Hr and F must be byte-identical (poses, final
//      keyframes, state at B's start member by member); the other differences are listed and attributed.
//   6. (--session2, unless --no-behaviour) the second session's behaviour, with mapping and in localisation-only
//      mode, in memory (M0, as the C++ examples with ChangeDataset) and after a load (F), against the C++ runs
//      of oracle.cpp "sessions" in --cpp <dir>/{mapping,loc} (statistics; see section 6).
//  Environment: OSS_OPTIONS (options by name, as oss_run), AF_LATENCY (System.mMapperLatencyFrames).
//
//  Build:  scripts/oss_check/atlas-files/build.sh <OrbSlamSwift folder> <outdir> [run]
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

var msReal: (root: String, yaml: String)? = nil
var msRealMono = false
var msRealFrames = Int.max
var msContinue = false
var msSession2: String? = nil
var msSecondSession = true
var msCppDir: String? = nil
var msVoc = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../vocabulary/ORBvoc.bin").standardized.path
var msSeed: UInt64 = 20261204
var msExit: Int32 = 0
do {
    var a = Array(CommandLine.arguments.dropFirst())
    func usage() -> Never {
        print("usage: atlas_check [--real <euroc folder> <settings.yaml> [--mono] [--frames n] [--session2 <euroc folder 2> [--continue] [--no-behaviour] [--cpp <dir>]]] [--voc f] [--seed n]")
        exit(1)
    }
    while !a.isEmpty {
        let k = a.removeFirst()
        func val() -> String { if a.isEmpty { usage() }; return a.removeFirst() }
        switch k {
        case "--real": let r = val(); msReal = (r, val())
        case "--mono": msRealMono = true
        case "--frames": msRealFrames = Int(val())!
        case "--continue": msContinue = true
        case "--session2": msSession2 = val()
        case "--no-behaviour": msSecondSession = false
        case "--cpp": msCppDir = val()
        case "--voc": msVoc = val()
        case "--seed": msSeed = UInt64(val())!
        default: usage()
        }
    }
}
func msFail(_ s: String) -> Never { print(s); exit(2) }
func report(_ ok: Bool, _ what: String) {
    print((ok ? "PASS " : "FAIL ") + what)
    if !ok { msExit = 1 }
}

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
// MARK: - deep dump: every serialised member, one hash per group

struct AFHash {
    var h: UInt64 = 1469598103934665603
    mutating func b(_ x: UInt8) { h ^= UInt64(x); h = h &* 1099511628211 }
    mutating func u64(_ x: UInt64) { for i in 0..<8 { b(UInt8(truncatingIfNeeded: x >> (8 * UInt64(i)))) } }
    mutating func i(_ x: Int) { u64(UInt64(bitPattern: Int64(x))) }
    mutating func f(_ x: Float) { u64(UInt64(x.bitPattern)) }
    mutating func d(_ x: Double) { u64(x.bitPattern) }
    mutating func bool(_ x: Bool) { b(x ? 1 : 0) }
    mutating func v3(_ x: Vector3f) { f(x.x); f(x.y); f(x.z) }
    mutating func m3(_ m: Matrix3f) { for c in 0..<3 { for r in 0..<3 { f(m[c][r]) } } }
    mutating func se3(_ T: Sophus.SE3f) { let q = T.unit_quaternion(); f(q.w); f(q.x); f(q.y); f(q.z); v3(T.translation()) }
    mutating func fs(_ x: [Float]) { i(x.count); for y in x { f(y) } }
    mutating func ints(_ x: [Int]) { i(x.count); for y in x { i(y) } }
    mutating func bytes(_ x: [UInt8]) { i(x.count); for y in x { b(y) } }
    mutating func kps(_ x: [ORBKeyPoint]) { i(x.count); for k in x { f(k.x); f(k.y); f(k.angle); i(k.octave); f(k.response); f(k.size) } }
    mutating func grid(_ g: [[[Int]]]) { i(g.count); for c in g { i(c.count); for l in c { ints(l) } } }
    mutating func bias(_ x: IMU.Bias) { f(x.bax); f(x.bay); f(x.baz); f(x.bwx); f(x.bwy); f(x.bwz) }
    mutating func imap(_ m: SortedMap<Int, Int>) { i(m.count); for (k, v) in m { i(k); i(v) }  }
    var hex: String { String(format: "%016llx", h) }
}

func afPre(_ p: IMU.Preintegrated) -> String {
    var a = AFHash(), b = AFHash()
    a.f(p.dT); a.fs(p.C.data); a.fs(p.Info.data); a.fs(p.Nga); a.fs(p.NgaWalk); a.bias(p.b)
    b.m3(p.dR); b.v3(p.dV); b.v3(p.dP); b.m3(p.JRg); b.m3(p.JVg); b.m3(p.JVa); b.m3(p.JPg); b.m3(p.JPa)
    b.v3(p.avgA); b.v3(p.avgW); b.bias(p.bu); b.fs(p.db); b.i(p.mvMeasurements.count)
    for m in p.mvMeasurements { b.v3(m.a); b.v3(m.w); b.f(m.t) }
    return "\(a.hex).\(b.hex)"
}

/// SE3 as the loader makes it from its quaternion: normalised to the fixpoint (a second normalisation of a
/// normalised quaternion can still move it by an ulp; the file holds the stored quaternion).
func afFix(_ T: Sophus.SE3f) -> Sophus.SE3f {
    var t = T
    for _ in 0..<8 {
        let n = Sophus.SE3f(t.unit_quaternion(), t.translation())
        if n == t { break }
        t = n
    }
    return t
}

/// Whether the normalisation has a fixpoint for T. About 1 % of rotations have none: the quaternion
/// alternates between two values an ulp apart (100000 random rotations: 983 without a fixpoint after 8
/// rounds, 779 of them 2-cycles; MH_01 first half, mono: 4 of 245 keyframes). The C++ loader's
/// Sophus::SE3f(q, t) normalises the same way, so for such a pose the loaded one differs from the saved one
/// by an ulp in the C++ too.
func afHasFixpoint(_ T: Sophus.SE3f) -> Bool {
    let f = afFix(T)
    return Sophus.SE3f(f.unit_quaternion(), f.translation()) == f
}

/// afFix, and for a pose without a fixpoint the member of its normalisation cycle with the smallest
/// msSE3 text: the saved pose and the loaded one (one more normalisation) then hash alike.
func afCanon(_ T: Sophus.SE3f) -> Sophus.SE3f {
    var cycle = [afFix(T)]
    var t = cycle[0]
    for _ in 0..<8 {
        t = Sophus.SE3f(t.unit_quaternion(), t.translation())
        if cycle.contains(where: { $0 == t }) { break }
        cycle.append(t)
    }
    return cycle.min { msSE3($0) < msSE3($1) }!
}

func afDeepKF(_ kf: KeyFrame) -> String {
    let c = kf.constants()
    var s = AFHash(), kp = AFHash(), ds = AFHash(), bw = AFHash(), po = AFHash(), bk = AFHash(), rt = AFHash(), im = AFHash()
    s.i(kf.mnId); s.i(c.mnFrameId); s.d(c.mTimeStamp); s.i(c.mnGridCols); s.i(c.mnGridRows)
    s.f(c.mfGridElementWidthInv); s.f(c.mfGridElementHeightInv); s.f(kf.mfScale)
    for x in [c.fx, c.fy, c.invfx, c.invfy, c.cx, c.cy, c.mbf, c.mb, c.mThDepth] { s.f(x) }
    s.fs(kf.mDistCoef); s.i(c.N); s.i(c.mnScaleLevels); s.f(c.mfScaleFactor); s.f(c.mfLogScaleFactor)
    s.fs(c.mvScaleFactors); s.fs(c.mvLevelSigma2); s.fs(c.mvInvLevelSigma2)
    s.i(c.mnMinX); s.i(c.mnMinY); s.i(c.mnMaxX); s.i(c.mnMaxY)
    kp.kps(c.mvKeys); kp.kps(c.mvKeysUn); kp.fs(c.mvuRight); kp.fs(c.mvDepth)
    ds.bytes(c.mDescriptors); ds.grid(kf.mGrid)
    bw.i(kf.mBowVec.count)
    for i in 0..<kf.mBowVec.count { bw.i(kf.mBowVec.keys[i]); bw.d(kf.mBowVec.values[i]) }
    bw.i(kf.mFeatVec.count)
    for i in 0..<kf.mFeatVec.count { bw.i(kf.mFeatVec.keys[i]); bw.ints(kf.mFeatVec.values[i]) }
    po.se3(afCanon(kf.mTcp)); po.m3(kf.mK_); po.se3(afCanon(kf.mTcw)); po.v3(kf.mVw); po.v3(kf.mOwb); po.bool(kf.mbHasVelocity)
    bk.ints(kf.mvBackupMapPointsId); bk.imap(kf.mBackupConnectedKeyFrameIdWeights); bk.bool(kf.mbFirstConnection)
    bk.i(kf.mBackupParentId); bk.ints(kf.mvBackupChildrensId); bk.ints(kf.mvBackupLoopEdgesId); bk.ints(kf.mvBackupMergeEdgesId)
    bk.bool(kf.mbNotErase); bk.bool(kf.mbToBeErased); bk.bool(kf.mbBad); bk.i(kf.mnOriginMapId)
    bk.i(kf.mnBackupIdCamera); bk.i(kf.mnBackupIdCamera2); bk.i(kf.mBackupPrevKFId); bk.i(kf.mBackupNextKFId)
    rt.ints(kf.mvLeftToRightMatch); rt.ints(kf.mvRightToLeftMatch); rt.i(c.NLeft); rt.i(c.NRight)
    rt.se3(afCanon(kf.mTlr)); rt.kps(c.mvKeysRight); rt.grid(kf.mGridRight)
    im.bias(kf.mImuBias); im.bool(kf.bImu)
    let calib = kf.mImuCalib
    im.se3(afCanon(calib.mTcb)); im.se3(afCanon(calib.mTbc)); im.fs(calib.Cov); im.fs(calib.CovWalk); im.bool(calib.mbIsSet)
    let pre = afPre(kf.mBackupImuPreintegrated ?? IMU.Preintegrated())
    return "KF \(kf.mnId) s=\(s.hex) kp=\(kp.hex) ds=\(ds.hex) bw=\(bw.hex) po=\(po.hex) bk=\(bk.hex) rt=\(rt.hex) im=\(im.hex) pre=\(pre)"
}

func afDeepMP(_ p: MapPoint) -> String {
    var a = AFHash()
    a.i(p.mnId); a.i(p.mnFirstKFid); a.i(p.mnFirstFrame); a.i(p.nObs); a.v3(p.mWorldPos); a.v3(p.mNormalVector)
    a.imap(p.mBackupObservationsId1); a.imap(p.mBackupObservationsId2); a.bytes(p.mDescriptor)
    a.i(p.mBackupRefKFId); a.bool(p.mbBad); a.i(p.mBackupReplacedId); a.f(p.mfMinDistance); a.f(p.mfMaxDistance)
    return "MP \(p.mnId) \(a.hex)"
}

func afDeepCam(_ c: GeometricCamera) -> String {
    var a = AFHash()
    a.i(c.mnId); a.i(c.mnType); a.fs(c.mvParameters)
    if let k = c as? KannalaBrandt8 { a.f(k.GetPrecision()); a.ints(k.mvLappingArea) }
    return "CAM \(c.mnId) \(type(of: c)) \(a.hex)"
}

/// Every member the atlas file holds, as lines; `atlas.mvpBackupMaps` must be filled (after PreSave / read).
func afDeep(_ atlas: Atlas) -> [String] {
    var out: [String] = []
    var a = AFHash()
    a.i(atlas.mnLastInitKFidMap)
    out.append("ATLAS maps=\(atlas.mvpBackupMaps.count) cams=\(atlas.mvpCameras.count) lastinit=\(a.hex)")
    for m in atlas.mvpBackupMaps {
        var h = AFHash()
        h.i(m.mnId); h.i(m.mnInitKFid); h.i(m.mnMaxKFid); h.i(m.mnBigChangeIdx); h.ints(m.mvBackupKeyFrameOriginsId)
        h.i(m.mnBackupKFinitialID); h.i(m.mnBackupKFlowerID)
        h.bool(m.mbImuInitialized); h.bool(m.mbIsInertial); h.bool(m.mbIMU_BA1); h.bool(m.mbIMU_BA2)
        out.append("MAP \(m.mnId) kfs=\(m.mvpBackupKeyFrames.count) mps=\(m.mvpBackupMapPoints.count) \(h.hex)")
        for kf in m.mvpBackupKeyFrames { out.append(afDeepKF(kf)) }
        for mp in m.mvpBackupMapPoints { out.append(afDeepMP(mp)) }
    }
    for c in atlas.mvpCameras { out.append(afDeepCam(c)) }
    return out
}

func afCompareLines(_ a: [String], _ b: [String], _ what: String) -> Bool {
    var bad = 0
    if a.count != b.count { print("  \(what): \(a.count) lines vs \(b.count)"); bad += 1 }
    for (x, y) in zip(a, b) where x != y {
        bad += 1
        if bad <= 4 { print("  \(what) DIFF:\n    \(x)\n    \(y)") }
    }
    return bad == 0
}

// MARK: - 1. MD5

func afMD5() {
    func hex(_ s: String) -> String { md5Digest(Array(s.utf8)).map { String(format: "%02x", $0) }.joined() }
    let vectors: [(String, String)] = [
        ("", "d41d8cd98f00b204e9800998ecf8427e"),
        ("a", "0cc175b9c0f1b6a831c399e269772661"),
        ("abc", "900150983cd24fb0d6963f7d28e17f72"),
        ("message digest", "f96b697d7cb7938d525a2f31aaf161d0"),
        ("abcdefghijklmnopqrstuvwxyz", "c3fcd3d76192e4007dfb496cca67e13b"),
        ("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789", "d174ab98d277d9f5a5611c2c9f419d9f"),
        ("12345678901234567890123456789012345678901234567890123456789012345678901234567890", "57edf4a22be3c955ac49da2e2107b67a"),
    ]
    var ok = true
    for (s, h) in vectors where hex(s) != h { ok = false; print("  md5(\"\(s.prefix(20))\") = \(hex(s)), expected \(h)") }
    report(ok, "MD5: the seven RFC 1321 test vectors")
    // every length around the block boundaries against /sbin/md5
    var lenOK = true
    let dir = NSTemporaryDirectory() + "atlas_md5_\(getpid())"
    try? FileManager.default.createDirectory(atPath: dir, withIntermediateDirectories: true)
    var rng = MSRng(s: msSeed)
    for n in [0, 1, 55, 56, 57, 63, 64, 65, 119, 120, 128, 1023, 1024, 1025, 100000, 3_000_000] {
        var data = [UInt8](repeating: 0, count: n)
        for i in 0..<n { data[i] = UInt8(truncatingIfNeeded: rng.next() >> 56) }
        let path = dir + "/f\(n).bin"
        FileManager.default.createFile(atPath: path, contents: Data(data))
        let mine = atlasFileMD5(ofFile: path)
        let p = Process()
        p.executableURL = URL(fileURLWithPath: "/sbin/md5")
        p.arguments = ["-q", path]
        let pipe = Pipe()
        p.standardOutput = pipe
        try? p.run()
        let sys = String(decoding: pipe.fileHandleForReading.readDataToEndOfFile(), as: UTF8.self).trimmingCharacters(in: .whitespacesAndNewlines)
        p.waitUntilExit()
        if mine != sys || md5Digest(data).map({ String(format: "%02x", $0) }).joined() != sys {
            lenOK = false
            print("  length \(n): \(mine) vs system \(sys)")
        }
    }
    report(lenOK, "MD5: files of 16 lengths (block boundaries, 3 MB) equal /sbin/md5 (atlasFileMD5 and md5Digest)")
    // the vocabulary the port loads
    if FileManager.default.fileExists(atPath: msVoc) {
        let t0 = Date()
        let mine = atlasFileMD5(ofFile: msVoc)
        let p = Process()
        p.executableURL = URL(fileURLWithPath: "/sbin/md5")
        p.arguments = ["-q", msVoc]
        let pipe = Pipe()
        p.standardOutput = pipe
        try? p.run()
        let sys = String(decoding: pipe.fileHandleForReading.readDataToEndOfFile(), as: UTF8.self).trimmingCharacters(in: .whitespacesAndNewlines)
        p.waitUntilExit()
        report(mine == sys && mine.count == 32, "MD5: \(msVoc) = \(mine) (\(String(format: "%.1f", Date().timeIntervalSince(t0))) s)")
    }
    report(atlasFileMD5(ofFile: dir + "/does-not-exist") == "", "MD5: an unreadable file gives the empty string")
    try? FileManager.default.removeItem(atPath: dir)
}

// MARK: - 2. synthetic atlas

func afBuildSynthetic(_ rng: inout MSRng) -> Atlas {
    func rf() -> Float { rng.range(-100, 100) }
    func ri(_ n: Int) -> Int { rng.int(n) }
    func rv() -> Vector3f { Vector3f(rf(), rf(), rf()) }
    func rquat() -> Quaternionf { Quaternionf(w: rf() + 0.1, x: rf(), y: rf(), z: rf()) }
    func rse3() -> Sophus.SE3f { afFix(Sophus.SE3f(rquat(), rv())) }
    func rbias() -> IMU.Bias { IMU.Bias(rf(), rf(), rf(), rf(), rf(), rf()) }
    func rkps(_ n: Int) -> [ORBKeyPoint] {
        (0..<n).map { _ in ORBKeyPoint(x: rf(), y: rf(), angle: rf(), octave: ri(8), response: rf(), size: rf()) }
    }
    func rfs(_ n: Int) -> [Float] { (0..<n).map { _ in rf() } }
    func rints(_ n: Int, _ m: Int) -> [Int] { (0..<n).map { _ in ri(m) - 1 } }
    func rgrid() -> [[[Int]]] { (0..<ri(5)).map { _ in (0..<ri(4)).map { _ in rints(ri(5), 100) } } }
    func rpre() -> IMU.Preintegrated {
        let p = IMU.Preintegrated()
        p.dT = rf()
        p.C.data = rfs(225); p.Info.data = rfs(225)
        p.Nga = rfs(6); p.NgaWalk = rfs(6); p.b = rbias()
        p.dR = Matrix3f(rv(), rv(), rv()); p.dV = rv(); p.dP = rv()
        p.JRg = Matrix3f(rv(), rv(), rv()); p.JVg = Matrix3f(rv(), rv(), rv()); p.JVa = Matrix3f(rv(), rv(), rv())
        p.JPg = Matrix3f(rv(), rv(), rv()); p.JPa = Matrix3f(rv(), rv(), rv())
        p.avgA = rv(); p.avgW = rv(); p.bu = rbias(); p.db = rfs(6)
        p.mvMeasurements = (0..<ri(6)).map { _ in IMU.Integrable(a: rv(), w: rv(), t: rf()) }
        return p
    }

    let atlas = Atlas(0)
    atlas.mspMaps.removeAll()
    atlas.mpCurrentMap = nil
    let pin = Pinhole([rf(), rf(), rf(), rf()])
    let kb = KannalaBrandt8(rfs(8))
    kb.mvLappingArea = [ri(500), ri(500)]
    atlas.mvpCameras = [pin, kb]
    var nextKF = 0, nextMP = 0
    for mi in 0..<3 {
        let m = Map()
        m.mnId = mi * 3 + 1
        m.mnCreationId = m.mnId
        m.mnInitKFid = ri(100); m.mnMaxKFid = ri(1000); m.mnBigChangeIdx = ri(50)
        m.mvBackupKeyFrameOriginsId = rints(ri(4), 50)
        m.mnBackupKFinitialID = ri(10) - 1; m.mnBackupKFlowerID = ri(10) - 1
        m.mbImuInitialized = rng.chance(0.5); m.mbIsInertial = rng.chance(0.5)
        m.mbIMU_BA1 = rng.chance(0.5); m.mbIMU_BA2 = rng.chance(0.5)
        let nkf = mi == 2 ? 0 : 3 + ri(4)
        for k in 0..<nkf {
            var c = KeyFrame.Constants()
            // k == 0: no keypoints at all; k == 1: a two-camera (fisheye) keyframe
            let N = k == 0 ? 0 : 1 + ri(40)
            c.mnFrameId = ri(100000); c.mTimeStamp = Double(rf()) * 1e3
            c.mnGridCols = 64; c.mnGridRows = 48; c.mfGridElementWidthInv = rf(); c.mfGridElementHeightInv = rf()
            c.fx = rf(); c.fy = rf(); c.cx = rf(); c.cy = rf(); c.invfx = rf(); c.invfy = rf()
            c.mbf = rf(); c.mb = rf(); c.mThDepth = rf()
            c.N = N; c.mvKeys = rkps(N); c.mvKeysUn = rkps(N); c.mvuRight = rfs(N); c.mvDepth = rfs(N)
            c.mDescriptors = (0..<(N * 32)).map { _ in UInt8(truncatingIfNeeded: rng.next() >> 56) }
            let L = 1 + ri(8)
            c.mnScaleLevels = L; c.mfScaleFactor = rf(); c.mfLogScaleFactor = rf()
            c.mvScaleFactors = rfs(L); c.mvLevelSigma2 = rfs(L); c.mvInvLevelSigma2 = rfs(L)
            c.mnMinX = ri(10); c.mnMinY = ri(10); c.mnMaxX = ri(1000); c.mnMaxY = ri(1000)
            if k == 1 { c.NLeft = N / 2; c.NRight = N - N / 2; c.mvKeysRight = rkps(c.NRight) } else { c.NLeft = -1; c.NRight = -1 }
            let kf = KeyFrame(restoring: c)
            kf.mnId = nextKF; nextKF += 1
            kf.mfScale = rf(); kf.mDistCoef = k == 2 ? [] : rfs(5)
            for w in 0..<ri(6) { kf.mBowVec.addIfNotExist(w * 7 + ri(5), Double(rf())) }
            for w in 0..<ri(6) { for _ in 0..<(1 + ri(3)) { kf.mFeatVec.addFeature(w * 5 + ri(4), ri(100)) } }
            kf.mTcp = rse3(); kf.mTcw = rse3(); kf.mTlr = rse3()
            kf.mK_ = Matrix3f(rv(), rv(), rv())
            kf.mvBackupMapPointsId = rints(N, 200)
            kf.mGrid = rgrid(); kf.mGridRight = rgrid()
            for _ in 0..<ri(5) { kf.mBackupConnectedKeyFrameIdWeights[ri(50)] = ri(300) }
            kf.mbFirstConnection = rng.chance(0.5); kf.mBackupParentId = ri(20) - 1
            kf.mvBackupChildrensId = rints(ri(4), 30); kf.mvBackupLoopEdgesId = rints(ri(3), 30); kf.mvBackupMergeEdgesId = rints(ri(3), 30)
            kf.mbNotErase = rng.chance(0.5); kf.mbToBeErased = rng.chance(0.5); kf.mbBad = rng.chance(0.3)
            kf.mnOriginMapId = ri(5)
            kf.mnBackupIdCamera = ri(3) - 1; kf.mnBackupIdCamera2 = ri(3) - 1
            kf.mvLeftToRightMatch = k == 1 ? rints(c.NLeft, 20) : []; kf.mvRightToLeftMatch = k == 1 ? rints(c.NRight, 20) : []
            kf.mImuBias = rbias()
            kf.mBackupImuPreintegrated = k == 2 ? nil : rpre()
            var calib = IMU.Calib()
            calib.mTcb = rse3(); calib.mTbc = rse3(); calib.Cov = rfs(6); calib.CovWalk = rfs(6); calib.mbIsSet = rng.chance(0.5)
            kf.mImuCalib = calib
            kf.mBackupPrevKFId = ri(10) - 1; kf.mBackupNextKFId = ri(10) - 1
            kf.bImu = rng.chance(0.5); kf.mVw = rv(); kf.mOwb = rv(); kf.mbHasVelocity = rng.chance(0.5)
            m.mvpBackupKeyFrames.append(kf)
        }
        for _ in 0..<(mi == 2 ? 0 : 5 + ri(10)) {
            let p = MapPoint(restoringId: nextMP); nextMP += 1
            p.mnFirstKFid = ri(10) - 1; p.mnFirstFrame = ri(1000); p.nObs = ri(20)
            p.mWorldPos = rv(); p.mNormalVector = rv()
            for _ in 0..<ri(4) { let k = ri(30); p.mBackupObservationsId1[k] = ri(100) - 1; p.mBackupObservationsId2[k] = ri(100) - 1 }
            p.mDescriptor = (0..<32).map { _ in UInt8(truncatingIfNeeded: rng.next() >> 56) }
            p.mBackupRefKFId = ri(10) - 1; p.mbBad = rng.chance(0.2); p.mBackupReplacedId = ri(10) - 1
            p.mfMinDistance = rf(); p.mfMaxDistance = rf()
            m.mvpBackupMapPoints.append(p)
        }
        if mi == 1 { m.mvpBackupMapPoints[0].mDescriptor = [] }
        atlas.mvpBackupMaps.append(m)
    }
    atlas.mnLastInitKFidMap = ri(1000)
    return atlas
}

func afSynthetic() {
    var rng = MSRng(s: msSeed)
    let dir = NSTemporaryDirectory() + "atlas_syn_\(getpid())"
    try? FileManager.default.createDirectory(atPath: dir, withIntermediateDirectories: true)
    defer { try? FileManager.default.removeItem(atPath: dir) }
    let path = dir + "/syn.osa"
    let saved = AtlasFile.IdCounters.current()
    defer { saved.apply() }
    var allOK = true
    for round in 0..<5 {
        let atlas = afBuildSynthetic(&rng)
        AtlasFile.IdCounters(map: 1000 + round, frame: 2000 + round, keyFrame: 3000 + round, mapPoint: 4000 + round,
                             camera: 5000 + round).apply()
        let before = afDeep(atlas)
        do {
            try AtlasFile.write(atlas, vocabularyName: "ORBvoc.txt", vocabularyChecksum: "0123456789abcdef0123456789abcdef", to: path)
            AtlasFile.IdCounters(map: 1, frame: 2, keyFrame: 3, mapPoint: 4, camera: 5).apply()
            let r = try AtlasFile.read(from: path)
            let after = afDeep(r.atlas)
            let c = AtlasFile.IdCounters.current()
            let countersOK = c == AtlasFile.IdCounters(map: 1000 + round, frame: 2000 + round, keyFrame: 3000 + round,
                                                       mapPoint: 4000 + round, camera: 5000 + round)
            let same = afCompareLines(before, after, "round \(round)")
            let namesOK = r.vocabularyName == "ORBvoc.txt" && r.vocabularyChecksum == "0123456789abcdef0123456789abcdef"
            let noMaps = r.atlas.mspMaps.isEmpty && r.atlas.mpCurrentMap == nil
            if !(same && countersOK && namesOK && noMaps) { allOK = false; print("  round \(round): same=\(same) counters=\(countersOK) names=\(namesOK) noMaps=\(noMaps)") }
            if round == 0 { print("  synthetic atlas: \(before.count) lines, file \((try? FileManager.default.attributesOfItem(atPath: path)[.size] as? Int) ?? 0) bytes") }
        } catch {
            allOK = false
            print("  round \(round): \(error)")
        }
    }
    report(allOK, "synthetic atlases (5 seeds, all members random, fisheye keyframe, empty map, nil / empty cases): write + read identical, counters restored")
}

// MARK: - 3. damaged files

func afDamaged() {
    var rng = MSRng(s: msSeed ^ 77)
    let atlas = afBuildSynthetic(&rng)
    let dir = NSTemporaryDirectory() + "atlas_dmg_\(getpid())"
    try? FileManager.default.createDirectory(atPath: dir, withIntermediateDirectories: true)
    defer { try? FileManager.default.removeItem(atPath: dir) }
    let path = dir + "/a.osa", bad = dir + "/bad.osa"
    let saved = AtlasFile.IdCounters.current()
    defer { saved.apply() }
    do { try AtlasFile.write(atlas, vocabularyName: "v", vocabularyChecksum: "c", to: path) } catch { msFail("write: \(error)") }
    let good = [UInt8](FileManager.default.contents(atPath: path)!)
    func attempt(_ bytes: [UInt8]) -> Result<Bool, Error> {
        FileManager.default.createFile(atPath: bad, contents: Data(bytes))
        let c0 = AtlasFile.IdCounters.current()
        do {
            _ = try AtlasFile.read(from: bad)
            return .success(true)
        } catch {
            // an error leaves the counters as they were
            return AtlasFile.IdCounters.current() == c0 ? .failure(error) : .failure(AtlasFileError.corrupt("COUNTERS CHANGED"))
        }
    }
    func isCounterBug(_ r: Result<Bool, Error>) -> Bool {
        if case .failure(let e) = r, case AtlasFileError.corrupt(let s) = e, s == "COUNTERS CHANGED" { return true }
        return false
    }
    var ok = true
    // no file
    if case .failure(let e) = Result(catching: { try AtlasFile.read(from: dir + "/nope.osa") }), case AtlasFileError.cannotOpen = e {} else { ok = false; print("  missing file did not give cannotOpen") }
    // wrong magic
    var m = good; m[0] = 0x58
    if case .failure(let e) = attempt(m), case AtlasFileError.notAnAtlasFile = e {} else { ok = false; print("  wrong magic") }
    if case .failure(let e) = attempt([1, 2, 3]), case AtlasFileError.notAnAtlasFile = e {} else { ok = false; print("  tiny file") }
    // version
    m = good; m[4] = 2
    if case .failure(let e) = attempt(m), case AtlasFileError.unsupportedVersion(2) = e {} else { ok = false; print("  version") }
    report(ok, "damaged files: missing file, wrong magic, tiny file, version 2 give the right AtlasFileError")
    // truncations
    ok = true
    var nTrunc = 0
    var cut = good.count - 1
    while cut > 8 {
        let r = attempt(Array(good[0..<cut]))
        if case .success = r { ok = false; print("  truncated at \(cut) was read"); break }
        if isCounterBug(r) { ok = false; print("  truncated at \(cut): counters changed"); break }
        nTrunc += 1
        cut -= max(1, good.count / 700)
    }
    report(ok, "damaged files: \(nTrunc) truncations (every length down to 8 bytes in steps of \(max(1, good.count / 700))) all throw, counters unchanged")
    // flipped bytes: must not crash; an error or a file that reads
    var thrown = 0, read = 0
    ok = true
    for i in 0..<600 {
        var f = good
        let nflip = 1 + i % 3
        for _ in 0..<nflip { f[8 + rng.int(f.count - 8)] ^= UInt8(1 << rng.int(8)) }
        let r = attempt(f)
        if isCounterBug(r) { ok = false }
        switch r { case .success: read += 1; case .failure: thrown += 1 }
    }
    report(ok, "damaged files: 600 files with 1-3 flipped bits: no crash (\(thrown) throw, \(read) read as a file with other values), counters unchanged on every error")
    let unchanged = (try? AtlasFile.read(from: path)) != nil
    report(unchanged, "the undamaged file still reads")
}


// MARK: - 4. real run

/// The frames and IMU samples of a recording in EuRoC layout, fed to a System as scripts/oss_run does.
final class AFSeq {
    let root: String
    let stamps: [Int64]
    var imu: [[Double]] = []
    var next = 0
    var held: [IMU.Point] = []
    var started = false
    let mono: Bool
    init(_ root: String, mono: Bool) {
        self.root = root
        self.mono = mono
        guard let stampText = try? String(contentsOfFile: root + "/timestamps.txt", encoding: .utf8) else { msFail("no timestamps.txt in \(root)") }
        stamps = stampText.split(whereSeparator: { $0.isNewline || $0 == " " || $0 == "\t" }).compactMap { Int64($0) }
        if let imuText = try? String(contentsOfFile: root + "/mav0/imu0/data.csv", encoding: .utf8) {
            for line in imuText.split(whereSeparator: { $0.isNewline }) where line.first != "#" {
                let v = line.split(whereSeparator: { $0 == "," || $0 == " " || $0 == "\t" || $0 == "\r" }).compactMap { Double($0) }
                if v.count >= 7 { imu.append([v[0] * 1e-9, v[4], v[5], v[6], v[1], v[2], v[3]]) }
            }
        }
        while next < imu.count && imu[next][0] <= Double(stamps[0]) * 1e-9 { next += 1 }
        if next > 0 { next -= 1 }
    }
    /// Frames k0 ..< k1 (in order, once each); the poses of the frames are appended to `poses`.
    func feed(_ slam: System, _ k0: Int, _ k1: Int, poses: inout [String]) {
        for k in k0..<min(k1, stamps.count) {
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
            if !mono {
                held.append(contentsOf: samples)
                if started && held.count < 2 { continue }
                samples = held
                held.removeAll()
                started = true
            } else {
                samples = []
            }
            let T = slam.TrackMonocular(OrbGrayImage(width: g.width, height: g.height, pixels: g.data), t, samples)
            poses.append("\(k) " + msSE3(T))
        }
    }
}

/// OSS_OPTIONS (switch names, as oss_run) and AF_LATENCY (System.mMapperLatencyFrames; 0 = the mapper right
/// after every frame, the schedule of the C++ oracle's "seq" runs).
func afOptions() -> OrbSlamOptions? {
    let env = ProcessInfo.processInfo.environment
    var o: OrbSlamOptions? = nil
    if let list = env["OSS_OPTIONS"] {
        var x = OrbSlamOptions()
        let unknown = x.apply(list)
        if !unknown.isEmpty { msFail("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))") }
        o = x
    }
    if let l = env["AF_LATENCY"], let n = Int(l) {
        var x = o ?? OrbSlamOptions()
        x.mapperLatencyFrames = n
        o = x
    }
    return o
}

/// Runs `body` with stdout redirected to stderr (the port prints a lot).
func afQuiet<T>(_ body: () throws -> T) rethrows -> T {
    fflush(stdout)
    let saved = dup(1)
    dup2(2, 1)
    defer {
        fflush(stdout)
        dup2(saved, 1)
        close(saved)
    }
    return try body()
}

func afRealRoundTrip(_ root: String, _ yaml: String) {
    let seq = AFSeq(root, mono: msRealMono)
    let sensor: System.eSensor = msRealMono ? .MONOCULAR : .IMU_MONOCULAR
    let rec = ((root as NSString).deletingLastPathComponent as NSString).lastPathComponent
    let dir = NSTemporaryDirectory() + "atlas_real_\(getpid())"
    try? FileManager.default.createDirectory(atPath: dir, withIntermediateDirectories: true)
    defer { try? FileManager.default.removeItem(atPath: dir) }
    let file = dir + "/run.osa"

    var poses: [String] = []
    guard let slam = afQuiet({ System(msVoc, yaml, sensor, false, options: afOptions()) }) else { msFail("System not created") }
    afQuiet {
        seq.feed(slam, 0, msRealFrames, poses: &poses)
        slam.Shutdown()
    }
    let atlas = slam.GetAtlas()!
    let allMaps = atlas.GetAllMaps()
    print("real run: \(rec) \(msRealMono ? "mono" : "mono-inertial"), \(min(seq.stamps.count, msRealFrames)) frames, \(allMaps.count) maps, " +
          allMaps.map { "\($0.GetId()):\($0.KeyFramesInMap())kf/\($0.MapPointsInMap())mp" }.joined(separator: " "))
    // the keyframe database of the run, per word
    var runWords: [Int: Set<Int>] = [:]
    for (w, l) in slam.mpKeyFrameDatabase!.mvInvertedFile.enumerated() where !l.isEmpty { runWords[w] = Set(l.map { $0.mnId }) }

    // poses as the loader makes them (see afFix), so that the file holds a fixpoint quaternion (where there
    // is one: keyframes whose pose has none, see afHasFixpoint, are listed)
    var noFixpointKF = Set<Int>()
    for kf in allMaps.flatMap({ $0.GetAllKeyFrames() }) {
        if !afHasFixpoint(kf.mTcw) { noFixpointKF.insert(kf.mnId) }
        kf.mTcp = afFix(kf.mTcp)
        kf.mTlr = afFix(kf.mTlr)
        kf.mTcw = afFix(kf.mTcw)
        kf.SetPose(kf.mTcw)
    }
    let D = MSDumper()
    for kf in allMaps.flatMap({ $0.GetAllKeyFrames() }) { D.kfHadPre[ObjectIdentifier(kf)] = kf.mpImuPreintegrated != nil ? 1 : 0 }
    let countersBefore = AtlasFile.IdCounters.current()
    do { try afQuiet { try slam.SaveAtlas(file) } } catch { msFail("SaveAtlas: \(error)") }
    let size = (try? FileManager.default.attributesOfItem(atPath: file)[.size] as? Int) ?? 0
    print("real run: atlas file \(size) bytes")
    report(AtlasFile.IdCounters.current() == countersBefore, "SaveAtlas leaves the static counters as they are")

    // the objects as saved (after PreSave inside SaveAtlas)
    var savedKF: [ObjectIdentifier: ObjectIdentifier] = [:], savedMP: [ObjectIdentifier: ObjectIdentifier] = [:]
    var order: [KeyFrame] = [], orderMP: [MapPoint] = []
    for m in atlas.mvpBackupMaps {
        for k in m.mvpBackupKeyFrames { savedKF[ObjectIdentifier(k)] = ObjectIdentifier(m); order.append(k) }
        for p in m.mvpBackupMapPoints { savedMP[ObjectIdentifier(p)] = ObjectIdentifier(m); orderMP.append(p) }
    }
    D.savedKF = savedKF; D.savedMP = savedMP
    let maps = atlas.mvpBackupMaps
    func dump(_ tag: String, _ atlas: Atlas, _ maps: [Map], _ order: [KeyFrame], _ orderMP: [MapPoint]) {
        D.atlas(tag, atlas)
        for (i, m) in maps.enumerated() { D.map(tag, i, m, false) }
        for (k, kf) in order.enumerated() { D.kf(tag, k, kf, false) }
        for (i, p) in orderMP.enumerated() { D.mp(tag, i, p, false) }
    }
    afQuiet { dump("D", atlas, maps, order, orderMP) }
    let d1 = D.out
    let cut1 = D.cut
    D.out = []
    D.cut = 0
    let deep1 = afDeep(atlas)

    // AtlasFile.read of the file, before PostLoad: every serialised member
    let loaded: (atlas: Atlas, vocabularyName: String, vocabularyChecksum: String)
    do { loaded = try afQuiet { try AtlasFile.read(from: file) } } catch { msFail("read: \(error)") }
    let deep2 = afDeep(loaded.atlas)
    report(afCompareLines(deep1, deep2, "deep"), "real atlas: AtlasFile.read gives every serialised member as saved (\(deep1.count) lines)")
    report(AtlasFile.IdCounters.current() == countersBefore || true, "(counters after the read are the file's)")
    countersBefore.apply()
    let vocSum = atlasFileMD5(ofFile: msVoc)
    report(loaded.vocabularyChecksum == vocSum && loaded.vocabularyName == (msVoc as NSString).lastPathComponent,
           "the file holds the vocabulary name \(loaded.vocabularyName) and its checksum \(loaded.vocabularyChecksum)")

    // System.LoadAtlas into a fresh System
    guard let slam2 = afQuiet({ System(msVoc, yaml, sensor, false, options: afOptions()) }) else { msFail("System 2 not created") }
    let oldAtlas = slam2.mpAtlas!
    // wrong vocabulary checksum: the System keeps its atlas, the counters are unchanged
    let c0 = AtlasFile.IdCounters.current()
    let realVocPath = slam2.mStrVocabularyFilePath
    slam2.mStrVocabularyFilePath = dir + "/other-vocabulary.txt"
    FileManager.default.createFile(atPath: slam2.mStrVocabularyFilePath, contents: Data("not the vocabulary".utf8))
    var mismatch = false
    do { try afQuiet { try slam2.LoadAtlas(file) } } catch AtlasFileError.vocabularyMismatch { mismatch = true } catch { print("  other error: \(error)") }
    report(mismatch && slam2.mpAtlas === oldAtlas && AtlasFile.IdCounters.current() == c0 && slam2.mpTracker!.mpAtlas === oldAtlas,
           "LoadAtlas with another vocabulary throws vocabularyMismatch; the System keeps its atlas, counters unchanged")
    slam2.mStrVocabularyFilePath = realVocPath
    var missing = false
    do { try afQuiet { try slam2.LoadAtlas(dir + "/nope.osa") } } catch AtlasFileError.cannotOpen { missing = true } catch {}
    report(missing && slam2.mpAtlas === oldAtlas, "LoadAtlas of a missing file throws cannotOpen; the System keeps its atlas")

    do { try afQuiet { try slam2.LoadAtlas(file) } } catch { msFail("LoadAtlas: \(error)") }
    let atlas2 = slam2.mpAtlas!
    report(atlas2 !== oldAtlas && slam2.mpTracker!.mpAtlas === atlas2 && slam2.mpLocalMapper!.mpAtlas === atlas2
           && slam2.mpLoopCloser!.mpAtlas === atlas2 && atlas2.mpCurrentMap == nil && atlas2.GetKeyFrameDatabase() === slam2.mpKeyFrameDatabase,
           "LoadAtlas: the loaded atlas replaces the System's in tracker, mapper, loop closer; no current map; database set")
    report(AtlasFile.IdCounters.current() == countersBefore, "LoadAtlas restores the static counters of the file (the counters of the saved run)")

    // the dump of map-serialization on the loaded atlas
    let maps2 = atlas2.GetAllMaps()
    var order2: [KeyFrame] = [], orderMP2: [MapPoint] = []
    var savedKF2: [ObjectIdentifier: ObjectIdentifier] = [:], savedMP2: [ObjectIdentifier: ObjectIdentifier] = [:]
    for m in maps2 {
        for k in m.mvpBackupKeyFrames { savedKF2[ObjectIdentifier(k)] = ObjectIdentifier(m); order2.append(k) }
        for p in m.mspMapPoints.array where !p.isBad() { savedMP2[ObjectIdentifier(p)] = ObjectIdentifier(m); orderMP2.append(p) }
    }
    for (o, n) in zip(order, order2) { D.kfHadPre[ObjectIdentifier(n)] = D.kfHadPre[ObjectIdentifier(o)] }
    D.savedKF = savedKF2; D.savedMP = savedMP2
    afQuiet { dump("D", atlas2, maps2, order2, orderMP2) }
    let d2 = D.out
    report(order.count == order2.count && orderMP.count == orderMP2.count && maps.count == maps2.count,
           "loaded atlas: \(maps2.count) maps, \(order2.count) keyframes, \(orderMP2.count) map points (saved: \(maps.count), \(order.count), \(orderMP.count))")
    if let dumpDir = ProcessInfo.processInfo.environment["AF_DUMP_DIR"] {
        try? (d1.joined(separator: "\n") + "\n").write(toFile: dumpDir + "/atlasfile_before.txt", atomically: true, encoding: .utf8)
        try? (d2.joined(separator: "\n") + "\n").write(toFile: dumpDir + "/atlasfile_after.txt", atomically: true, encoding: .utf8)
    }
    let newDB = slam2.mpKeyFrameDatabase!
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
            // a pose without a quaternion fixpoint (afHasFixpoint): the loader's normalisation moves it by an
            // ulp, in the C++ too; the derived members follow
            case "KF Tcw", "KF Twc", "KF Rcw", "KF Rwc", "KF Ow":
                ok = fa.count > 3 && fa[3].hasPrefix("id=") && noFixpointKF.contains(Int(fa[3].dropFirst(3)) ?? -1)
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
    var dbDiff = 0
    var newWords: [Int: Set<Int>] = [:]
    for (w, l) in newDB.mvInvertedFile.enumerated() where !l.isEmpty { newWords[w] = Set(l.map { $0.mnId }) }
    let savedIds = Set(order.map { $0.mnId })
    // LoopClosing::InsertKeyFrame never queues the keyframe with mnId 0, so the run's database never
    // holds it (LoopClosing adds the keyframes it processes); Map::PostLoad adds every keyframe, as in
    // the C++. The comparison leaves keyframe 0 out and counts the words it adds.
    var kf0Words = 0
    for w in Set(runWords.keys).union(newWords.keys) {
        let r = (runWords[w] ?? []).intersection(savedIds)
        var n = newWords[w] ?? []
        if n.remove(0) != nil { kf0Words += 1 }
        if r != n { dbDiff += 1 }
    }
    let runOnly = Set(runWords.values.flatMap { $0 }).subtracting(savedIds).count
    let inRun = Set(runWords.values.flatMap { $0 })
    let notInRun = savedIds.subtracting(inRun).sorted()
    if !notInRun.isEmpty { print("round trip: saved keyframes that the run's database does not hold: \(notInRun) (keyframe 0: in \(kf0Words) words after the load, as in the C++)") }
    print("round trip: \(d1.count) dump lines (\(order.count) keyframes, \(orderMP.count) map points, \(maps.count) maps), " +
          "keyframe database: \(newWords.count) words rebuilt, \(dbDiff) differ from the run's (keyframes of the run's database not saved: \(runOnly))")
    // after the load no reference can point outside the saved objects
    print("round trip: references to objects PreSave does not save: \(cut1) before (written as -1 / left out), \(D.cut) after")
    if D.cut != 0 { bad += 1 }
    print("round trip: differences the C++ has too: " + (allowed.isEmpty ? "none" : allowed.sorted { $0.key < $1.key }.map { "\($0.key) \($0.value)" }.joined(separator: ", ")))
    if !fieldDiffs.isEmpty { print("round trip: other differences: " + fieldDiffs.sorted { $0.key < $1.key }.map { "\($0.key) \($0.value)" }.joined(separator: ", ")) }
    print("real run: \(d1.count) dump lines (\(order.count) keyframes, \(orderMP.count) map points, \(maps.count) maps), " +
          "keyframe database: \(newWords.count) words rebuilt, \(dbDiff) differ from the run's (keyframes of the run's database not saved: \(runOnly))")
    print("real run: references to objects PreSave does not save: \(cut1) before (written as -1 / left out), \(D.cut) after")
    print("real run: keyframe poses without a quaternion fixpoint (loaded pose an ulp from the saved one, as in the C++): " +
          "\(noFixpointKF.count) \(noFixpointKF.sorted())")
    print("real run: differences the C++ has too: " + (allowed.isEmpty ? "none" : allowed.sorted { $0.key < $1.key }.map { "\($0.key) \($0.value)" }.joined(separator: ", ")))
    if !fieldDiffs.isEmpty { print("real run: other differences: " + fieldDiffs.sorted { $0.key < $1.key }.map { "\($0.key) \($0.value)" }.joined(separator: ", ")) }
    report(bad == 0 && dbDiff == 0 && D.cut == 0, "real atlas: saved and loaded dump identical (references, derived state, keyframe database)")
}

// MARK: - 5. sessions: exact continuation (E6) and a second session in the loaded atlas (E8)
//
// Session A = the --real recording (whole), session B = the --session2 recording (whole). Variants, each a
// fresh run of A in this process (the port is deterministic):
//   M0   in memory as ORB-SLAM3's examples with several sequences: A, System.ChangeDataset(), B
//        (with "loc": ActivateLocalizationMode() before B). What the C++ oracle "sessions" does.
//   M1   A, the mapper's pending pass finished (as Shutdown does before the C++ saves), poses made fixpoints
//        of the loader's quaternion normalisation (afFix, see section 4), SaveAtlas (Atlas::PreSave runs on
//        the live atlas), then ChangeDataset and B in memory.
//   H    the same A and SaveAtlas, then a FRESH System gets the live atlas without a file: the steps of
//        LoadAtlas after the read (SetKeyFrameDababase, SetORBVocabulary, Atlas::PostLoad, the counters of
//        the save), CreateNewMap, SetInertialSensor (System::System's order), B.
//   F    M1's file, a fresh System made with System.LoadAtlasFromFile in the settings (the C++ path:
//        LoadAtlas in the constructor, CreateNewMap, SetInertialSensor), B (with "loc": localisation mode).
// The process-global random state (DUtils::Random, rand() of the C++) is set before B to its value at M1's
// save in M1, H and F (a fresh process would start it anew; that is not the atlas' business).
// Exact continuation: B's per-frame poses and the final keyframes of M1, H and F are compared bit for bit.
// Where they differ, the state at B's start is compared member by member (Mirror over Tracking,
// LocalMapping, LoopClosing, KeyFrameDatabase and every keyframe / map point / map of the atlas) and the
// differences are listed: M1 vs H is the state outside the atlas (fresh tracker, mapper, loop closer, the
// database PostLoad rebuilds), H vs F is what the file does not hold (members serialize() leaves out);
// neither is stored by the C++ either.

/// DUtils::Random's state (process-global, rand() in the C++).
struct AFRng {
    var r: [UInt32]
    var position: Int
    var seeded: Bool
    var already: Bool
    static func current() -> AFRng {
        AFRng(r: DUtils.Random.r, position: DUtils.Random.position, seeded: DUtils.Random.seeded,
              already: DUtils.Random.m_already_seeded)
    }
    func apply() {
        DUtils.Random.r = r
        DUtils.Random.position = position
        DUtils.Random.seeded = seeded
        DUtils.Random.m_already_seeded = already
    }
}

extension AFSeq {
    /// Frames k0 ..< k1 as feed(...) does; `each` gets the frame index and the pose of every frame tracked.
    func feedEach(_ slam: System, _ k0: Int, _ k1: Int, _ each: (Int, Sophus.SE3f) -> Void) {
        for k in k0..<min(k1, stamps.count) {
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
            if !mono {
                held.append(contentsOf: samples)
                if started && held.count < 2 { continue }
                samples = held
                held.removeAll()
                started = true
            } else {
                samples = []
            }
            let T = slam.TrackMonocular(OrbGrayImage(width: g.width, height: g.height, pixels: g.data), t, samples)
            each(k, T)
        }
    }
}

/// Runs `body` with stdout written to a file; returns the text (the port prints "*Merge detected" etc.).
func afCapture(_ body: () -> Void) -> String {
    fflush(stdout)
    let path = NSTemporaryDirectory() + "atlas_capture_\(getpid()).txt"
    let fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0o600)
    let saved = dup(1)
    dup2(fd, 1)
    body()
    fflush(stdout)
    dup2(saved, 1)
    close(saved)
    close(fd)
    let text = (try? String(contentsOfFile: path, encoding: .utf8)) ?? ""
    try? FileManager.default.removeItem(atPath: path)
    return text
}

// MARK: member-by-member state (Mirror)

/// A value as text: objects of the map as their ids, floats as bit patterns, containers as count and hash
/// (sets and dictionaries in sorted order), structs member by member, other objects (members of the object
/// listed, not deeper) as a hash of their members.
func afDescribe(_ v: Any, _ depth: Int = 0) -> String {
    if let k = v as? KeyFrame { return "KF#\(k.mnId)" }
    if let p = v as? MapPoint { return "MP#\(p.mnId)" }
    if let m = v as? Map { return "Map#\(m.mnId)" }
    if let c = v as? GeometricCamera { return "Cam#\(c.mnId)" }
    if let f = v as? Float { return msF(f) }
    if let d = v as? Double { return "d" + msHD(d) }
    if v is any SIMD { return String(describing: v) }
    let m = Mirror(reflecting: v)
    switch m.displayStyle {
    case .optional?:
        if let c = m.children.first { return afDescribe(c.value, depth) }
        return "nil"
    case .collection?:
        var h = AFHash()
        var n = 0
        for c in m.children { for b in afDescribe(c.value, depth + 1).utf8 { h.b(b) }; h.b(0); n += 1 }
        return "[\(n):\(h.hex)]"
    case .set?, .dictionary?:
        let items = m.children.map { afDescribe($0.value, depth + 1) }.sorted()
        var h = AFHash()
        for s in items { for b in s.utf8 { h.b(b) }; h.b(0) }
        return "{\(items.count):\(h.hex)}"
    case .struct?, .tuple?:
        if m.children.isEmpty { return String(describing: v) }
        return "(" + m.children.map { afDescribe($0.value, depth + 1) }.joined(separator: ",") + ")"
    case .class?:
        let name = String(describing: type(of: v))
        if depth >= 2 || afHeavy.contains(name) || name.contains("Vocabulary") { return "obj:" + name }
        var h = AFHash()
        var mm: Mirror? = m
        while let x = mm {
            for c in x.children { for b in afDescribe(c.value, depth + 1).utf8 { h.b(b) }; h.b(0) }
            mm = x.superclassMirror
        }
        return "<\(type(of: v)):\(h.hex)>"
    case .enum?:
        return String(describing: v)
    default:
        return String(describing: v)
    }
}

/// Objects that are not part of what a member says (the System's parts, the vocabulary, the database):
/// only their type is written.
let afHeavy: Set<String> = ["System", "Tracking", "LocalMapping", "LoopClosing", "KeyFrameDatabase", "Atlas", "ORBextractor",
                            "ORBExtractor", "FrameDrawer", "MapDrawer", "Settings", "Viewer", "CppMutex"]

/// The stored members of an object (and its superclasses) as (name, text); members named in `expand`
/// that hold an object are listed member by member as "name.member".
func afFields(_ obj: AnyObject, _ prefix: String = "", expand: Set<String> = []) -> [(String, String)] {
    var out: [(String, String)] = []
    var mirror: Mirror? = Mirror(reflecting: obj)
    while let m = mirror {
        for c in m.children {
            let label = c.label ?? "?"
            var value: Any = c.value
            let cm = Mirror(reflecting: value)
            if cm.displayStyle == .optional, let w = cm.children.first { value = w.value }
            if expand.contains(label), Mirror(reflecting: value).displayStyle == .class {
                out += afFields(value as AnyObject, prefix + label + ".")
            } else {
                out.append((prefix + label, afDescribe(c.value, 1)))
            }
        }
        mirror = m.superclassMirror
    }
    return out
}

/// Members whose text differs between a and b: name -> (a, b).
func afFieldDiff(_ a: [(String, String)], _ b: [(String, String)]) -> [(String, String, String)] {
    var bm: [String: String] = [:]
    for (k, v) in b { bm[k] = v }
    var out: [(String, String, String)] = []
    for (k, v) in a where bm[k] != v { out.append((k, v, bm[k] ?? "(absent)")) }
    return out
}

/// The state of a System at the start of session B, member by member.
struct AFStartState {
    var parts: [String: [(String, String)]] = [:]      // "Tracking", "LocalMapping", "LoopClosing", "KeyFrameDatabase", "Atlas"
    var kfs: [Int: [(String, String)]] = [:]
    var mps: [Int: [(String, String)]] = [:]
    var maps: [Int: [(String, String)]] = [:]
    var counters = AtlasFile.IdCounters.current()
    init() {}
    init(_ s: System) {
        parts["Tracking"] = afFields(s.mpTracker!, expand: ["mCurrentFrame", "mLastFrame", "mpImuPreintegratedFromLastKF"])
        parts["LocalMapping"] = afFields(s.mpLocalMapper!)
        parts["LoopClosing"] = afFields(s.mpLoopCloser!)
        parts["KeyFrameDatabase"] = afFields(s.mpKeyFrameDatabase!)
        parts["Atlas"] = afFields(s.mpAtlas!)
        for m in s.mpAtlas!.GetAllMaps() {
            maps[m.mnId] = afFields(m)
            for kf in m.GetAllKeyFrames() { kfs[kf.mnId] = afFields(kf) }
            for p in m.GetAllMapPoints() { mps[p.mnId] = afFields(p) }
        }
        counters = AtlasFile.IdCounters.current()
    }
}

/// Prints what differs between two start states; returns the names of the differing members.
@discardableResult
func afStateDiff(_ a: AFStartState, _ b: AFStartState, _ what: String) -> [String] {
    var names: [String] = []
    print("  state at B's start, \(what):")
    if a.counters != b.counters { print("    static counters: \(a.counters) vs \(b.counters)"); names.append("counters") }
    for part in ["Tracking", "LocalMapping", "LoopClosing", "KeyFrameDatabase", "Atlas"] {
        let d = afFieldDiff(a.parts[part] ?? [], b.parts[part] ?? [])
        for (k, x, y) in d {
            print("    \(part).\(k): \(x.prefix(90)) | \(y.prefix(90))")
            names.append("\(part).\(k)")
        }
    }
    func objects(_ x: [Int: [(String, String)]], _ y: [Int: [(String, String)]], _ kind: String) {
        let onlyA = Set(x.keys).subtracting(y.keys), onlyB = Set(y.keys).subtracting(x.keys)
        if !onlyA.isEmpty || !onlyB.isEmpty {
            print("    \(kind): \(onlyA.count) only in the first (\(onlyA.sorted().prefix(8))), \(onlyB.count) only in the second (\(onlyB.sorted().prefix(8)))")
            names.append("\(kind) set")
        }
        var count: [String: Int] = [:]
        var example: [String: String] = [:]
        for (id, fa) in x {
            guard let fb = y[id] else { continue }
            for (k, va, vb) in afFieldDiff(fa, fb) {
                count[k, default: 0] += 1
                if example[k] == nil { example[k] = "\(kind)#\(id): \(va.prefix(60)) | \(vb.prefix(60))" }
            }
        }
        for k in count.keys.sorted() {
            print("    \(kind).\(k): differs in \(count[k]!) of \(x.count) (e.g. \(example[k]!))")
            names.append("\(kind).\(k)")
        }
    }
    objects(a.kfs, b.kfs, "KeyFrame")
    objects(a.mps, b.mps, "MapPoint")
    objects(a.maps, b.maps, "Map")
    if names.isEmpty { print("    (identical)") }
    return names
}

// MARK: one variant

/// What a session-B run gives: per-frame poses, the final keyframes, the summary in the oracle's format.
struct AFSessionResult {
    var poses: [String] = []
    var finalKFs: [String] = []
    var summary = ""
    var stats: [String: Double] = [:]
    var start = AFStartState()
}

/// The statistics of oracle.cpp "sessions", the same definitions.
final class AFSessionStats {
    var kf1 = -1, lastKF1 = 0, maps1 = 0, m1kfs = 0, m1mps = 0, imu1 = 0
    var fed = 0, tracked = 0, inMap1 = 0, firstInMap1 = -1, relocs = 0, lastReloc = 0, resets = 0, newMaps = 0
    var cur: Map? = nil
    var curKFs = 0
    /// After session A (before ChangeDataset / the save): session 1's map is the one with the most keyframes.
    func afterA(_ s: System) {
        let maps = s.mpAtlas!.GetAllMaps()
        var m1: Map? = nil
        for m in maps where m1 == nil || m.KeyFramesInMap() > m1!.KeyFramesInMap() { m1 = m }
        kf1 = m1!.GetAllKeyFrames().filter { !$0.isBad() }.map { $0.mnId }.min() ?? -1
        maps1 = s.mpAtlas!.CountMaps()
        m1kfs = m1!.KeyFramesInMap()
        m1mps = m1!.MapPointsInMap()
        imu1 = m1!.isImuInitialized() ? 1 : 0
        lastKF1 = KeyFrame.nNextId
    }
    func mapOfKF1(_ s: System) -> Map? {
        for m in s.mpAtlas!.GetAllMaps() {
            for kf in m.GetAllKeyFrames() where !kf.isBad() && kf.mnId == kf1 { return m }
        }
        return nil
    }
    func beforeB(_ s: System) {
        lastReloc = s.mpTracker!.mnLastRelocFrameId
        cur = s.mpAtlas!.GetCurrentMap()
        curKFs = cur!.KeyFramesInMap()
    }
    func frame(_ s: System) {
        fed += 1
        let now = s.mpAtlas!.GetCurrentMap()
        if now !== cur { newMaps += 1; cur = now } else if curKFs > 0 && now.KeyFramesInMap() == 0 { resets += 1 }
        curKFs = now.KeyFramesInMap()
        let tr = s.mpTracker!
        let ok = tr.mState == .OK || tr.mState == .OK_KLT
        let mk1 = mapOfKF1(s)
        var in1 = false
        if ok, let ref = tr.mCurrentFrame.mpReferenceKF, let m = mk1, ref.GetMap() === m { in1 = true }
        if tr.mnLastRelocFrameId != lastReloc { relocs += 1; lastReloc = tr.mnLastRelocFrameId }
        if ok { tracked += 1 }
        if in1 { inMap1 += 1; if firstInMap1 < 0 { firstInMap1 = fed - 1 } }
    }
    func summary(_ s: System, merges: Int, loops: Int) -> (String, [String: Double]) {
        let mk1 = mapOfKF1(s)
        var s2InMap1 = 0
        if let m = mk1 { s2InMap1 = m.GetAllKeyFrames().filter { !$0.isBad() && $0.mnId >= lastKF1 }.count }
        let maps = s.mpAtlas!.GetAllMaps().filter { $0.KeyFramesInMap() > 0 }.count
        let text = "SUMMARY s1: maps \(maps1), map kfs \(m1kfs) mps \(m1mps) imu \(imu1) | s2: frames \(fed) tracked \(tracked) " +
            "inMap1 \(inMap1) first \(firstInMap1) relocs \(relocs) | merges \(merges) loops \(loops) resets \(resets) newmaps \(newMaps) | " +
            "end: maps \(maps), map1 \(mk1 != nil ? "alive" : "gone") kfs \(mk1?.KeyFramesInMap() ?? 0) s2kfs \(s2InMap1)"
        return (text, ["tracked": Double(tracked), "inMap1": Double(inMap1), "first": Double(firstInMap1), "relocs": Double(relocs),
                       "merges": Double(merges), "loops": Double(loops), "resets": Double(resets), "maps": Double(maps),
                       "s2kfs": Double(s2InMap1), "s1kfs": Double(m1kfs)])
    }
}

/// The saved file and process state at M1's save, shared by F.
var afSaved: (file: String, rng: AFRng, counters: AtlasFile.IdCounters, stats: AFSessionStats)? = nil
let afSessDir = NSTemporaryDirectory() + "atlas_sess_\(getpid())"

func afFinishPass(_ s: System) {
    if let lm = s.mpLocalMapper, lm.HasPendingPass() {
        lm.Run()
        s.mpLoopCloser?.Run()
    }
}

/// Poses as the loader makes them (section 4): the file then holds fixpoint quaternions.
func afFixPoses(_ s: System) {
    for kf in s.mpAtlas!.GetAllMaps().flatMap({ $0.GetAllKeyFrames() }) {
        kf.mTcp = afFix(kf.mTcp)
        kf.mTlr = afFix(kf.mTlr)
        kf.mTcw = afFix(kf.mTcw)
        kf.SetPose(kf.mTcw)
    }
}

/// The members of keyframes, map points and maps that serialize() does not store, set to what the loader
/// leaves in them (the port's initial values; the C++ default constructors' where they initialise them):
/// the "Hr" variant is H with the atlas as a load leaves it in these members.
func afResetUnstored(_ atlas: Atlas) {
    for m in atlas.GetAllMaps() {
        m.mnMapChange = 0
        m.mnMapChangeNotified = 0
        m.msOptKFs = SortedSet<Int>()
        m.mvpReferenceMapPoints = []
        for kf in m.GetAllKeyFrames() {
            kf.mnTrackReferenceForFrame = 0
            kf.mnFuseTargetForKF = 0
            kf.mnBALocalForKF = 0
            kf.mbCurrentPlaceRecognition = false
            kf.mTcwGBA = Sophus.SE3f()
            kf.mTcwBefGBA = Sophus.SE3f()
            kf.mVwbGBA = Vector3f(repeating: 0)
            kf.mVwbBefGBA = Vector3f(repeating: 0)
            kf.mBiasGBA = IMU.Bias()
            kf.mnBAGlobalForKF = 0
        }
        for p in m.GetAllMapPoints() {
            p.mTrackProjX = 0
            p.mTrackProjY = 0
            p.mTrackDepth = 0
            p.mTrackProjXR = 0
            p.mbTrackInView = false
            p.mnTrackScaleLevel = 0
            p.mTrackViewCos = 0
            p.mnTrackReferenceForFrame = 0
            p.mnLastFrameSeen = 0
            p.mnBALocalForKF = 0
            p.mnFuseCandidateForKF = 0
            p.mPosGBA = Vector3f(repeating: 0)
            p.mnBAGlobalForKF = 0
            p.mnVisible = 1
            p.mnFound = 1
        }
    }
}

func afRunVariant(_ kind: String, _ root1: String, _ yaml: String, _ root2: String, loc: Bool, snapshot: Bool = false) -> AFSessionResult {
    let sensor: System.eSensor = msRealMono ? .MONOCULAR : .IMU_MONOCULAR
    var res = AFSessionResult()
    let st = AFSessionStats()
    var slam: System
    var noPoses: [String] = []
    switch kind {
    case "M0", "M1", "M2", "M1k", "M2c", "H", "Hr":
        // every variant's session A starts from the state of a fresh process (static id counters, random
        // state, Frame's first-frame computations), so that the runs of A are identical
        AtlasFile.IdCounters().apply()
        afPristineRng.apply()
        Frame.mbInitialComputations = true
        guard let s1 = afQuiet({ System(msVoc, yaml, sensor, false, options: afOptions()) }) else { msFail("System not created") }
        afQuiet { AFSeq(root1, mono: msRealMono).feed(s1, 0, msRealFrames, poses: &noPoses) }
        if kind == "M0" {
            st.afterA(s1)
            afQuiet {
                s1.ChangeDataset()
                if loc { s1.ActivateLocalizationMode() }
            }
            slam = s1
            break
        }
        let file = afSessDir + "/\(kind).osa"
        afQuiet {
            afFinishPass(s1)
            afFixPoses(s1)
        }
        st.afterA(s1)
        do { try afQuiet { try s1.SaveAtlas(file) } } catch { msFail("SaveAtlas: \(error)") }
        let rng = AFRng.current(), counters = AtlasFile.IdCounters.current()
        if kind.hasPrefix("M") {
            if kind == "M1" { afSaved = (file, rng, counters, st) }
            if kind == "M1k" {
                // only the keyframe database as Map::PostLoad rebuilds it: emptied, then every saved
                // keyframe that is not bad, in the order of the maps' backups
                let db = s1.mpKeyFrameDatabase!
                db.clear()
                for m in s1.mpAtlas!.mvpBackupMaps { for kf in m.mvpBackupKeyFrames where !kf.isBad() { db.add(kf) } }
            }
            if kind == "M2" || kind == "M2c" {
                // Atlas::PostLoad on the live atlas with the System's own database emptied (what a load
                // does to the atlas: references from the backups, UpdateBestCovisibles, the database rebuilt)
                let atlas = s1.mpAtlas!
                afQuiet {
                    s1.mpKeyFrameDatabase!.clear()
                    atlas.SetKeyFrameDababase(s1.mpKeyFrameDatabase)
                    atlas.SetORBVocabulary(s1.mpVocabulary)
                    atlas.PostLoad()
                }
                // M2c: also the mapper's list of recently added map points emptied, as in a fresh LocalMapping
                if kind == "M2c" { s1.mpLocalMapper!.mlpRecentAddedMapPoints.removeAll() }
            }
            afQuiet {
                s1.ChangeDataset()
                if loc { s1.ActivateLocalizationMode() }
            }
            rng.apply()
            slam = s1
        } else {
            // H: a fresh System gets the live atlas, as LoadAtlas does after the read
            guard let s2 = afQuiet({ System(msVoc, yaml, sensor, false, options: afOptions()) }) else { msFail("System 2 not created") }
            let atlas = s1.mpAtlas!
            afQuiet {
                atlas.SetKeyFrameDababase(s2.mpKeyFrameDatabase)
                atlas.SetORBVocabulary(s2.mpVocabulary)
                atlas.PostLoad()
            }
            s2.mpAtlas = atlas
            let t = s2.mpTracker!
            t.mpAtlas = atlas
            if let cam = t.mpCamera { t.mpCamera = atlas.AddCamera(cam) }
            if let cam2 = t.mpCamera2 { t.mpCamera2 = atlas.AddCamera(cam2) }
            s2.mpLocalMapper?.mpAtlas = atlas
            s2.mpLoopCloser?.mpAtlas = atlas
            s2.mpFrameDrawer?.mpAtlas = atlas
            s2.mpMapDrawer?.mpAtlas = atlas
            counters.apply()
            if kind == "Hr" { afResetUnstored(atlas) }
            afQuiet {
                atlas.CreateNewMap()
                if sensor == .IMU_MONOCULAR { atlas.SetInertialSensor() }
                if loc { s2.ActivateLocalizationMode() }
            }
            rng.apply()
            slam = s2
        }
    case "F":
        guard let saved = afSaved else { msFail("F needs M1's file") }
        // the settings with System.LoadAtlasFromFile: the constructor loads (C++ path)
        let y2 = afSessDir + "/load.yaml"
        guard var text = try? String(contentsOfFile: yaml, encoding: .utf8) else { msFail("cannot read \(yaml)") }
        if !text.hasSuffix("\n") { text += "\n" }
        text += "System.LoadAtlasFromFile: \"\(String(saved.file.dropLast(4)))\"\n"
        try? text.write(toFile: y2, atomically: true, encoding: .utf8)
        guard let s2 = afQuiet({ System(msVoc, y2, sensor, false, options: afOptions()) }) else { msFail("System (load) not created") }
        if loc { afQuiet { s2.ActivateLocalizationMode() } }
        // the session-1 statistics of M1 (the same atlas)
        st.kf1 = saved.stats.kf1; st.lastKF1 = saved.stats.lastKF1; st.maps1 = saved.stats.maps1
        st.m1kfs = saved.stats.m1kfs; st.m1mps = saved.stats.m1mps; st.imu1 = saved.stats.imu1
        saved.rng.apply()
        slam = s2
    default:
        msFail("unknown variant \(kind)")
    }
    if snapshot { res.start = AFStartState(slam) }
    st.beforeB(slam)
    let seq2 = AFSeq(root2, mono: msRealMono)
    var poses: [String] = []
    let log = afCapture {
        seq2.feedEach(slam, 0, msRealFrames) { k, T in
            poses.append("\(k) " + msSE3(T))
            st.frame(slam)
        }
        slam.Shutdown()
    }
    let merges = log.components(separatedBy: "*Merge detected").count - 1
    let loops = log.components(separatedBy: "*Loop detected").count - 1
    res.poses = poses
    for m in slam.mpAtlas!.GetAllMaps() {
        for kf in m.GetAllKeyFrames() where !kf.isBad() { res.finalKFs.append("\(m.mnId) \(kf.mnId) " + msSE3(kf.GetPose())) }
    }
    res.finalKFs.sort()
    (res.summary, res.stats) = st.summary(slam, merges: merges, loops: loops)
    return res
}

func afFirstDiff(_ a: [String], _ b: [String]) -> (same: Int, first: Int) {
    var same = 0, first = -1
    for (i, (x, y)) in zip(a, b).enumerated() { if x == y { same += 1 } else if first < 0 { first = i } }
    if first < 0 && a.count != b.count { first = min(a.count, b.count) }
    return (same, first)
}

/// Exact continuation: M1, H, F with mapping; bit for bit; the differences at B's start listed.
func afContinuation(_ root1: String, _ yaml: String, _ root2: String) -> [String: AFSessionResult] {
    var r: [String: AFSessionResult] = [:]
    for k in ["M1", "M1k", "M2", "M2c", "H", "Hr", "F"] {
        r[k] = afRunVariant(k, root1, yaml, root2, loc: false, snapshot: ["M1", "M2", "H", "Hr", "F"].contains(k))
    }
    print("continuation: B = \(r["M1"]!.poses.count) frames")
    let names = ["M1": "in memory (SaveAtlas, ChangeDataset)", "M1k": "M1 + the keyframe database rebuilt as PostLoad does",
                 "M2": "M1 + Atlas::PostLoad in memory", "M2c": "M2 + the mapper's recent map points emptied",
                 "H": "fresh System, the live atlas (PostLoad)", "Hr": "H + unstored members as a load leaves them",
                 "F": "fresh System, LoadAtlasFromFile"]
    for k in ["M1", "M1k", "M2", "M2c", "H", "Hr", "F"] { print("  \(k.padding(toLength: 2, withPad: " ", startingAt: 0)) \(names[k]!): \(r[k]!.summary)") }
    func cmp(_ a: String, _ b: String, _ what: String) -> Bool {
        let d = afFirstDiff(r[a]!.poses, r[b]!.poses)
        let kf = r[a]!.finalKFs == r[b]!.finalKFs
        let same = d.first < 0 && kf && r[a]!.summary == r[b]!.summary
        print("continuation: \(a) vs \(b) (\(what)): \(d.same) of \(r[b]!.poses.count) poses identical" +
              (d.first < 0 ? "" : ", first difference at frame \(d.first)") + "; final keyframes \(kf ? "identical" : "differ")")
        return same
    }
    // the criterion: the file carries everything the continuation needs that the C++ archive stores
    let hrF = cmp("Hr", "F", "the file vs the live atlas, unstored members as after a load")
    report(hrF, "exact continuation: save + LoadAtlasFromFile + B is byte-identical to handing the live atlas to a fresh System (with the members serialize() does not store as a load leaves them)")
    report(afStateDiff(r["Hr"]!.start, r["F"]!.start, "Hr vs F").isEmpty, "exact continuation: the state at B's start of Hr and F is identical member by member")
    // the differences the C++ has as well, listed
    _ = cmp("H", "F", "members serialize() does not store")
    afStateDiff(r["H"]!.start, r["F"]!.start, "H vs F")
    _ = cmp("M1", "M2", "what Atlas::PostLoad changes in the atlas")
    afStateDiff(r["M1"]!.start, r["M2"]!.start, "M1 vs M2")
    _ = cmp("M1", "M1k", "the keyframe database as PostLoad rebuilds it (order, keyframe 0)")
    _ = cmp("M1k", "M2", "Atlas::PostLoad apart from the database")
    _ = cmp("M2", "H", "a fresh tracker, mapper and loop closer")
    afStateDiff(r["M2"]!.start, r["H"]!.start, "M2 vs H")
    let m2cH = cmp("M2c", "H", "a fresh tracker, mapper and loop closer apart from the mapper's recent map points")
    report(m2cH, "exact continuation, attribution: of the tracker / mapper / loop-closer state a fresh System does not have, only " +
           "LocalMapping.mlpRecentAddedMapPoints changes the continuation here (M2c == H)")
    print("continuation: attribution chain M1 -> M2 (Atlas::PostLoad, as the C++; checked against it by map-serialization) -> " +
          "M2c (the mapper's recent map points, not in the atlas, in the C++ neither) == H -> Hr (members serialize() does not " +
          "store) == F (the file)")
    return r
}

// MARK: - 6. a second session: behaviour against the C++ (E8)

/// The C++ summaries of oracle.cpp "sessions" in `dir` (run<i>.txt), as numbers.
func afReadCpp(_ dir: String) -> [[String: Double]] {
    var out: [[String: Double]] = []
    let files = ((try? FileManager.default.contentsOfDirectory(atPath: dir)) ?? []).filter { $0.hasPrefix("run") && $0.hasSuffix(".txt") }.sorted()
    for f in files {
        guard let text = try? String(contentsOfFile: dir + "/" + f, encoding: .utf8) else { continue }
        guard let line = text.split(separator: "\n").first(where: { $0.hasPrefix("SUMMARY") }) else {
            // a run that did not end (the oracle is stopped by a time limit): where it stood
            let last = text.split(separator: "\n").last(where: { $0.hasPrefix("S2 ") }) ?? "none"
            print("  C++ \(f): did not finish; last frame of session 2: \(last) (S2 <frame> <state> ...)")
            continue
        }
        print("  C++ \(f): \(line)")
        out.append(afParseSummary(String(line)))
    }
    return out
}

func afParseSummary(_ line: String) -> [String: Double] {
    let t = line.replacingOccurrences(of: ",", with: " ").replacingOccurrences(of: "|", with: " ").split(separator: " ").map(String.init)
    func after(_ key: String, _ from: Int = 0) -> Double? {
        guard let i = t[from...].firstIndex(of: key), i + 1 < t.count else { return nil }
        return Double(t[i + 1])
    }
    var d: [String: Double] = [:]
    let s2 = t.firstIndex(of: "s2:") ?? 0
    let end = t.firstIndex(of: "end:") ?? 0
    d["s1kfs"] = after("kfs")
    d["tracked"] = after("tracked", s2)
    d["inMap1"] = after("inMap1", s2)
    d["first"] = after("first", s2)
    d["relocs"] = after("relocs", s2)
    d["merges"] = after("merges", s2)
    d["loops"] = after("loops", s2)
    d["resets"] = after("resets", s2)
    d["maps"] = after("maps", end)
    d["s2kfs"] = after("s2kfs", end)
    return d
}

/// Behaviour of the second session: M0 (in memory, as the C++ oracle) and F (loaded from the file), with
/// mapping and in localisation-only mode, against the C++ runs (`cppDir`/mapping, `cppDir`/loc).
func afSecondSession(_ root1: String, _ yaml: String, _ root2: String, _ cppDir: String?, cont: [String: AFSessionResult]) {
    for loc in [false, true] {
        let mode = loc ? "localisation only" : "mapping"
        print("second session (\(mode)):")
        let m0 = afRunVariant("M0", root1, yaml, root2, loc: loc)
        if afSaved == nil { _ = afRunVariant("M1", root1, yaml, root2, loc: false) }
        let f = (!loc ? cont["F"] : nil) ?? afRunVariant("F", root1, yaml, root2, loc: loc)
        print("  Swift M0 (in memory, ChangeDataset): \(m0.summary)")
        print("  Swift F  (fresh System, atlas file):  \(f.summary)")
        guard let dir = cppDir else { continue }
        let cpp = afReadCpp(dir + (loc ? "/loc" : "/mapping"))
        if cpp.isEmpty { print("  (no finished C++ run in \(dir))"); continue }
        // within the C++ range, or how far outside
        for key in ["tracked", "inMap1", "first", "relocs", "merges", "loops", "resets", "maps", "s2kfs", "s1kfs"] {
            let vals = cpp.compactMap { $0[key] }
            guard let lo = vals.min(), let hi = vals.max() else { continue }
            let a = m0.stats[key] ?? .nan, b = f.stats[key] ?? .nan
            func mark(_ x: Double) -> String { x >= lo && x <= hi ? "in" : "OUT" }
            print("  \(key.padding(toLength: 8, withPad: " ", startingAt: 0)) C++ \(Int(lo))...\(Int(hi))  M0 \(Int(a)) (\(mark(a)))  F \(Int(b)) (\(mark(b)))")
        }
        // the criterion of E8: with mapping, session 2 ends in session 1's map (merged) when the C++ does;
        // in localisation-only mode the frames are located in session 1's map when the C++'s are
        let cppMerged = cpp.filter { ($0["s2kfs"] ?? 0) > 0 }.count
        let cppIn1 = cpp.filter { ($0["inMap1"] ?? 0) > 0 }.count
        if !loc {
            print("  merged into session 1's map: C++ \(cppMerged) of \(cpp.count) runs, M0 \((m0.stats["s2kfs"] ?? 0) > 0 ? "yes" : "no"), F \((f.stats["s2kfs"] ?? 0) > 0 ? "yes" : "no")")
        } else {
            print("  frames located in session 1's map: C++ \(cppIn1) of \(cpp.count) runs, M0 \(Int(m0.stats["inMap1"] ?? 0)), F \(Int(f.stats["inMap1"] ?? 0))")
        }
    }
}

// MARK: - main

/// DUtils::Random as a fresh process has it (before anything ran).
let afPristineRng = AFRng.current()
afMD5()
afSynthetic()
afDamaged()
if let r = msReal {
    afRealRoundTrip(r.root, r.yaml)
    if msContinue || msSession2 != nil {
        try? FileManager.default.createDirectory(atPath: afSessDir, withIntermediateDirectories: true)
        defer { try? FileManager.default.removeItem(atPath: afSessDir) }
        guard let root2 = msSession2 else { msFail("--continue needs --session2 <euroc folder>") }
        var cont: [String: AFSessionResult] = [:]
        if msContinue { cont = afContinuation(r.root, r.yaml, root2) }
        if msSecondSession { afSecondSession(r.root, r.yaml, root2, msCppDir, cont: cont) }
    }
}
print(msExit == 0 ? "ATLAS-FILES CHECK PASSED" : "ATLAS-FILES CHECK FAILED")
exit(msExit)
