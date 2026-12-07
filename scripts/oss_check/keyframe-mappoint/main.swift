//
//  main.swift  (scripts/oss_check/keyframe-mappoint)
//  phonevio: check of the extension parts of OrbSlamSwift's KeyFrame.swift, MapPoint.swift and
//  KeyFrameDatabase.swift against the original ORB-SLAM3 C++ (unit "keyframe-mappoint", OrbSlamSwift/README.md
//  E1-E5 right camera, E9 locks).
//
//  The oracle (oracle.cpp) builds real stereo (EuRoC MH_01, rectified), fisheye stereo (TUM-VI room1,
//  KannalaBrandt8 with lapping areas) and RGB-D (TUM fr1_desk) frames with the C++ Frame constructors,
//  and writes a script of operations (script.txt) which it executes on the C++ KeyFrame / MapPoint /
//  KeyFrameDatabase while writing it, dumping the results (cpp.txt). This program executes the same
//  script on the port (the port's Frame constructors on the same prepared images) and writes the same
//  dump; the dumps must be identical line by line (floats as bit patterns). Compared:
//    KeyFrame: every member copied from the frame (N, NLeft, NRight, keys, keysUn, mvKeysRight, mvuRight,
//      mvDepth, descriptors, mGrid, mGridRight, left-right matches, mTlr / mTrl, calibration, bounds,
//      BoW), GetPose / GetPoseInverse / GetCameraCenter / GetRotation / GetTranslation, GetRightPose /
//      GetRightPoseInverse / GetRightCameraCenter / GetRightRotation / GetRightTranslation,
//      GetRelativePoseTrl / Tlr; GetFeaturesInArea with bRight false / true (at keypoints, random,
//      borders, r = 0); UnprojectStereo for every keypoint.
//    MapPoint: the frame constructor (left part; right part where the C++ index is in range), the
//      keyframe constructor; AddObservation with left, right and
//      both indices (nObs += 2 / += 1), ComputeDistinctiveDescriptors and UpdateNormalAndDepth with
//      right observations (GetRightCameraCenter, octave of the right keypoint, a reference keyframe
//      that only sees the point in the right image or not at all), EraseObservation (also of the
//      reference keyframe), KeyFrame::EraseMapPointMatch(MapPoint*), Replace, KeyFrame::SetBadFlag,
//      PredictScale, the distance invariances; the covisibility graph built from right observations.
//    KeyFrameDatabase: DetectNBestCandidates (the C++ function); query markers and scores after every
//      query; a bad map (merge candidates).
//  Three runs of the script: sequential (CppMutex does nothing), CppMutex locking (cppThreadsActive, as
//  in threads mode, E9), and the error-checking build (build.sh: a CppMutex that traps when a thread
//  locks a mutex it holds, i.e. a unique_lock taken twice) in threads mode. All three must equal the C++.
//
//  Usage: keyframe_mappoint_check <workdir> <ORBvoc.bin> [<errcheck binary>]
//         keyframe_mappoint_check --replay <workdir> <ORBvoc.bin> <out.txt> threads   (used for the errcheck run)
//  Exit 0 and "KEYFRAME-MAPPOINT CHECK PASSED" only if every dump is identical.
//
//  This program uses a translation of ORB-SLAM3 and is therefore under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gomez Rodriguez, Jose M.M. Montiel and Juan D. Tardos, University of Zaragoza.
//  Copyright (C) 2014-2016 Raul Mur-Artal, Jose M.M. Montiel and Juan D. Tardos, University of Zaragoza.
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

// MARK: - frame files

struct Section { var kind: Int32; var data: [UInt8] }

func readSections(_ path: String) -> [String: Section] {
    guard let d = FileManager.default.contents(atPath: path) else { fatalError("cannot read \(path)") }
    let b = [UInt8](d)
    var off = 0
    func i32() -> Int32 {
        var v: Int32 = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: b[off..<(off + 4)]) }
        off += 4
        return v
    }
    var out: [String: Section] = [:]
    while off < b.count {
        let n = Int(i32())
        let name = String(decoding: b[off..<(off + n)], as: UTF8.self); off += n
        let kind = i32()
        let sz = Int(i32())
        out[name] = Section(kind: kind, data: Array(b[off..<(off + sz)])); off += sz
    }
    return out
}

struct Reader {
    let b: [UInt8]; var off = 0
    init(_ s: Section) { b = s.data }
    var atEnd: Bool { off >= b.count }
    mutating func i() -> Int {
        var v: Int32 = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: b[off..<(off + 4)]) }
        off += 4
        return Int(v)
    }
    mutating func f() -> Float {
        var v: Float = 0
        withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: b[off..<(off + 4)]) }
        off += 4
        return v
    }
    mutating func bytes(_ n: Int) -> [UInt8] { let r = Array(b[off..<(off + n)]); off += n; return r }
}

func floats(_ s: Section) -> [Float] { var r = Reader(s); var a: [Float] = []; while !r.atEnd { a.append(r.f()) }; return a }
func ints(_ s: Section) -> [Int] { var r = Reader(s); var a: [Int] = []; while !r.atEnd { a.append(r.i()) }; return a }
func image8(_ s: Section) -> OrbGrayImage { var r = Reader(s); let w = r.i(), h = r.i(); return OrbGrayImage(width: w, height: h, pixels: r.bytes(w * h)) }

// MARK: - text helpers (same format as oracle.cpp)

func hexf(_ v: Float) -> String { String(format: "%08x", v.bitPattern) }
func hexd(_ v: Double) -> String { String(format: "%016llx", v.bitPattern) }
func fromHex(_ s: Substring) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }
func fromHexD(_ s: Substring) -> Double { Double(bitPattern: UInt64(s, radix: 16)!) }
struct H64 {
    var h: UInt64 = 1469598103934665603
    mutating func bytes<T>(_ v: T) { var x = v; withUnsafeBytes(of: &x) { for c in $0 { h ^= UInt64(c); h = h &* 1099511628211 } } }
    mutating func i(_ v: Int) { bytes(Int64(v)) }
    mutating func f(_ v: Float) { bytes(v) }
    mutating func d(_ v: Double) { bytes(v) }
    var s: String { String(format: "%016llx", h) }
}
func m3(_ R: Matrix3f) -> String { var s: [String] = []; for r in 0..<3 { for c in 0..<3 { s.append(hexf(R[r: r, c: c])) } }; return s.joined(separator: ",") }
func v3(_ v: Vector3f) -> String { hexf(v.x) + "," + hexf(v.y) + "," + hexf(v.z) }
func se3(_ T: Sophus.SE3f) -> String { m3(T.rotationMatrix()) + ";" + v3(T.translation()) }
func hashKeys(_ k: [ORBKeyPoint]) -> String {
    var h = H64(); for p in k { h.f(p.x); h.f(p.y); h.f(p.angle); h.f(p.response); h.f(p.size); h.i(p.octave) }
    return "\(k.count):\(h.s)"
}
func hashFloats(_ v: [Float]) -> String { var h = H64(); for x in v { h.f(x) }; return "\(v.count):\(h.s)" }
func hashInts(_ v: [Int]) -> String { var h = H64(); for x in v { h.i(x) }; return "\(v.count):\(h.s)" }
func hexDesc(_ d: [UInt8]) -> String { d.isEmpty ? "-" : d.map { String(format: "%02x", $0) }.joined() }
func ids(_ v: [KeyFrame]) -> String { "[" + v.map { String($0.mnId) }.joined(separator: ",") + "]" }

// MARK: - replay

final class Replay {
    let work: String
    let voc: ORBVocabulary
    var out: [String] = []
    var maps: [Map] = []
    var db: KeyFrameDatabase!
    var kfs: [KeyFrame] = []
    var mps: [MapPoint] = []
    var allMPs: [MapPoint] = []       // every point created (frame ones too), released at the end
    var allMaps: [Map] = []
    var curF: Frame?
    var extractors: [String: ORBExtractor] = [:]
    let SENTINEL = 1000000

    init(work: String, voc: ORBVocabulary) { self.work = work; self.voc = voc }

    func emit(_ s: String) { out.append(s) }

    func extractorFor(_ orb: [Float], _ which: String) -> ORBExtractor {
        let key = orb.map { String($0.bitPattern) }.joined(separator: " ") + " " + which
        if let e = extractors[key] { return e }
        let e = ORBExtractor(nFeatures: Int(orb[0]), scaleFactor: orb[4], nLevels: Int(orb[1]), iniThFAST: Int(orb[2]), minThFAST: Int(orb[3]))
        extractors[key] = e
        return e
    }

    func buildFrame(_ s: Substring, _ k: Substring, _ ts: Double) -> Frame {
        let sec = readSections("\(work)/frame_\(s)_\(k).bin")
        let mode = ints(sec["in.mode"]!)[0]
        let orb = floats(sec["in.orb"]!)
        let Kv = floats(sec["in.K"]!)
        var K = Matrix3f.identity
        K[r: 0, c: 0] = Kv[0]; K[r: 1, c: 1] = Kv[1]; K[r: 0, c: 2] = Kv[2]; K[r: 1, c: 2] = Kv[3]
        let bf = floats(sec["in.bf"]!)[0], th = floats(sec["in.th"]!)[0]
        let eL = extractorFor(orb, "L")
        let calib = IMU.Calib()
        let left = image8(sec["in.left"]!)
        switch mode {
        case 0:
            let eR = extractorFor(orb, "R")
            return Frame(left, image8(sec["in.right"]!), ts, eL, eR, voc, K, [0, 0, 0, 0], bf, th, Pinhole(floats(sec["in.cam1"]!)), nil, calib)
        case 1:
            let eR = extractorFor(orb, "R")
            let lap = ints(sec["in.lap"]!)
            let c1 = KannalaBrandt8(floats(sec["in.cam1"]!)); c1.mvLappingArea = [lap[0], lap[1]]
            let c2 = KannalaBrandt8(floats(sec["in.cam2"]!)); c2.mvLappingArea = [lap[2], lap[3]]
            let tm = floats(sec["in.TlrMat"]!)
            var T = Matrix4f()
            for r in 0..<4 { for c in 0..<4 { T[r: r, c: c] = tm[r * 4 + c] } }
            return Frame(left, image8(sec["in.right"]!), ts, eL, eR, voc, K, [0, 0, 0, 0], bf, th, c1, c2, Converter.toSophus(T), nil, calib)
        default:
            var rd = Reader(sec["in.depth"]!)
            let dw = rd.i(), dh = rd.i()
            var raw = [UInt16](repeating: 0, count: dw * dh)
            raw.withUnsafeMutableBytes { $0.copyBytes(from: rd.b[rd.off..<(rd.off + dw * dh * 2)]) }
            let factor = trackingDepthMapFactor(floats(sec["in.depthFactor"]!)[0])
            let depth = trackingConvertDepth(raw, factor)
            return Frame(left, FloatImage(width: dw, height: dh, pixels: depth), ts, eL, voc, K, [0, 0, 0, 0], bf, th,
                         Pinhole(floats(sec["in.cam1"]!)), nil, calib)
        }
    }

    func dumpKF(_ kf: KeyFrame) {
        emit("K \(kf.mnId) frame=\(kf.mnFrameId) map=\(kf.mnOriginMapId) N=\(kf.N) NL=\(kf.NLeft) NR=\(kf.NRight) imu=\(kf.bImu ? 1 : 0) fx=\(hexf(kf.fx)) fy=\(hexf(kf.fy)) cx=\(hexf(kf.cx)) cy=\(hexf(kf.cy)) ifx=\(hexf(kf.invfx)) ify=\(hexf(kf.invfy)) bf=\(hexf(kf.mbf)) b=\(hexf(kf.mb)) th=\(hexf(kf.mThDepth)) minX=\(kf.mnMinX) minY=\(kf.mnMinY) maxX=\(kf.mnMaxX) maxY=\(kf.mnMaxY) gw=\(hexf(kf.mfGridElementWidthInv)) gh=\(hexf(kf.mfGridElementHeightInv)) gc=\(kf.mnGridCols) gr=\(kf.mnGridRows) ts=\(hexd(kf.mTimeStamp))")
        var hd = H64(); for b in kf.mDescriptors { hd.bytes(b) }
        var hg = H64(); for col in kf.mGrid { hg.i(col.count); for cell in col { hg.i(cell.count); for v in cell { hg.i(v) } } }
        var hgr = H64(); for col in kf.mGridRight { hgr.i(col.count); for cell in col { hgr.i(cell.count); for v in cell { hgr.i(v) } } }
        var hb = H64(); for i in 0..<kf.mBowVec.count { hb.i(kf.mBowVec.keys[i]); hb.d(kf.mBowVec.values[i]) }
        var hf = H64(); for i in 0..<kf.mFeatVec.count { hf.i(kf.mFeatVec.keys[i]); hf.i(kf.mFeatVec.values[i].count); for x in kf.mFeatVec.values[i] { hf.i(x) } }
        let nmp = kf.mvpMapPoints.filter { $0 != nil }.count
        emit("KH \(kf.mnId) keys=\(hashKeys(kf.mvKeys)) keysUn=\(hashKeys(kf.mvKeysUn)) keysR=\(hashKeys(kf.mvKeysRight)) uR=\(hashFloats(kf.mvuRight)) depth=\(hashFloats(kf.mvDepth)) desc=\(kf.mDescriptors.count / 32):\(hd.s) grid=\(kf.mGrid.count):\(hg.s) gridR=\(kf.mGridRight.count):\(hgr.s) l2r=\(hashInts(kf.mvLeftToRightMatch)) r2l=\(hashInts(kf.mvRightToLeftMatch)) dist=\(hashFloats(kf.mDistCoef)) K=\(m3(kf.mK_)) bow=\(kf.mBowVec.count):\(hb.s) feat=\(kf.mFeatVec.count):\(hf.s) mps=\(kf.mvpMapPoints.count):\(nmp) cam2=\(kf.mpCamera2 != nil ? 1 : 0)")
        emit("KP \(kf.mnId) Tcw=\(se3(kf.GetPose())) Twc=\(se3(kf.GetPoseInverse())) O=\(v3(kf.GetCameraCenter())) R=\(m3(kf.GetRotation())) t=\(v3(kf.GetTranslation()))")
        emit("KR \(kf.mnId) RTcw=\(se3(kf.GetRightPose())) RTwc=\(se3(kf.GetRightPoseInverse())) RO=\(v3(kf.GetRightCameraCenter())) RR=\(m3(kf.GetRightRotation())) Rt=\(v3(kf.GetRightTranslation())) Trl=\(se3(kf.GetRelativePoseTrl())) Tlr=\(se3(kf.GetRelativePoseTlr()))")
    }

    func dumpMPs(_ tag: Substring) {
        emit("PHASE mp \(tag)")
        let dists: [Float] = [0.05, 0.5, 1, 2.5, 5, 12, 40]
        for mp in mps {
            let obs = mp.GetObservations()
            let so = "[" + obs.map { "\($0.key.mnId):\($0.value.0):\($0.value.1)" }.joined(separator: ",") + "]"
            let ref = mp.GetReferenceKeyFrame()
            let rep = mp.GetReplaced()
            let pk = ref ?? kfs[0]
            var ps = ""
            for d in dists { ps += " \(mp.PredictScale(d, pk))" }
            ps += " |"
            for d in dists { ps += " \(mp.PredictScale(d, curF!))" }
            emit("M \(mp.mnId) bad=\(mp.isBad() ? 1 : 0) nobs=\(mp.Observations()) ref=\(ref.map { $0.mnId } ?? -1) obs=\(so) desc=\(hexDesc(mp.GetDescriptor())) nrm=\(v3(mp.GetNormal())) min=\(hexf(mp.mfMinDistance)) max=\(hexf(mp.mfMaxDistance)) inv=\(hexf(mp.GetMinDistanceInvariance())),\(hexf(mp.GetMaxDistanceInvariance())) vis=\(mp.mnVisible) found=\(mp.mnFound) rep=\(rep.map { $0.mnId } ?? -1) first=\(mp.mnFirstKFid),\(mp.mnFirstFrame) origin=\(mp.mnOriginMapId) pos=\(v3(mp.GetWorldPos())) ps=\(ps)")
        }
    }

    func dumpKFG(_ tag: Substring) {
        emit("PHASE kfg \(tag)")
        for kf in kfs {
            let par = kf.GetParent()
            let ch = kf.GetChilds().array
            let ord = kf.GetVectorCovisibleKeyFrames()
            let so = "[" + ord.map { "\($0.mnId):\(kf.GetWeight($0))" }.joined(separator: ",") + "]"
            let smp = kf.GetMapPoints()
            var h = H64(); for p in smp { h.i(p.mnId) }
            var h2 = H64(); for p in kf.GetMapPointMatches() { h2.i(p?.mnId ?? -1) }
            emit("G \(kf.mnId) bad=\(kf.isBad() ? 1 : 0) parent=\(par.map { $0.mnId } ?? -1) childs=\(ids(ch)) ord=\(so) nmp=\(kf.GetNumberMPs()) tr0=\(kf.TrackedMapPoints(0)) tr2=\(kf.TrackedMapPoints(2)) tr3=\(kf.TrackedMapPoints(3)) mps=\(smp.count):\(h.s) matches=\(h2.s)")
        }
        for m in 0..<2 {
            emit("MAP \(m) nkf=\(maps[m].KeyFramesInMap()) nmp=\(maps[m].MapPointsInMap()) init=\(maps[m].GetInitKFid())")
        }
    }

    func prMarks(_ tag: String) -> String {
        "NS " + tag + kfs.map { " \($0.mnId):\($0.mnPlaceRecognitionQuery):\($0.mnPlaceRecognitionWords):\(hexf($0.mPlaceRecognitionScore))" }.joined()
    }

    func exec(_ line: String) {
        let t = line.split(separator: " ")
        let op = t[0]
        switch op {
        case "SEQ":
            Frame.mbInitialComputations = true
            maps = [Map(), Map()]
            allMaps += maps
            db = KeyFrameDatabase(voc)
            kfs = []; mps = []; curF = nil
            emit("SEQ \(t[1]) maps=\(maps[0].GetId()),\(maps[1].GetId())")
        case "FRAME":
            let F = buildFrame(t[1], t[2], fromHexD(t[3]))
            F.SetPose(Sophus.SE3f(Quaternionf(w: fromHex(t[4]), x: fromHex(t[5]), y: fromHex(t[6]), z: fromHex(t[7])),
                                  Vector3f(fromHex(t[8]), fromHex(t[9]), fromHex(t[10]))))
            curF = F
            emit("F \(F.mnId) N=\(F.N) Nl=\(F.Nleft) Nr=\(F.Nright)")
        case "FMP":
            let idx = Int(t[1])!
            let mp = MapPoint(Vector3f(fromHex(t[2]), fromHex(t[3]), fromHex(t[4])), maps[0], curF!, idx)
            allMPs.append(mp)
            emit("FM \(mp.mnId) idx=\(idx) first=\(mp.mnFirstKFid),\(mp.mnFirstFrame) ref=\(mp.mpRefKF != nil ? 1 : 0) origin=\(mp.mnOriginMapId) nrm=\(v3(mp.mNormalVector)) min=\(hexf(mp.mfMinDistance)) max=\(hexf(mp.mfMaxDistance)) desc=\(hexDesc(mp.mDescriptor)) pos=\(v3(mp.GetWorldPos()))")
        case "KF":
            let pMap = maps[Int(t[1])!]
            let kf = KeyFrame(curF!, pMap, db)
            kfs.append(kf)
            pMap.AddKeyFrame(kf)
            kf.ComputeBoW()
            dumpKF(kf)
        case "AREA":
            let kf = kfs[Int(t[1])!]
            let v = kf.GetFeaturesInArea(fromHex(t[2]), fromHex(t[3]), fromHex(t[4]), t[5] == "1")
            emit("A \(kf.mnId) \(t[2]) \(t[3]) \(t[4]) \(t[5]) [" + v.map(String.init).joined(separator: ",") + "]")
        case "UNPROJ":
            let kf = kfs[Int(t[1])!]
            var h = H64(); var nTrue = 0
            for i in 0..<kf.mvDepth.count {
                var x3D = Vector3f(7, 7, 7)
                let ok = kf.UnprojectStereo(i, &x3D)
                if ok { nTrue += 1 }
                h.i(ok ? 1 : 0); h.f(x3D.x); h.f(x3D.y); h.f(x3D.z)
            }
            emit("U \(kf.mnId) n=\(kf.mvDepth.count) true=\(nTrue) h=\(h.s)")
        case "MPK":
            let kf = kfs[Int(t[1])!]
            let mp = MapPoint(Vector3f(fromHex(t[2]), fromHex(t[3]), fromHex(t[4])), kf, kf.GetMap())
            mps.append(mp); allMPs.append(mp)
            kf.GetMap()!.AddMapPoint(mp)
        case "OBS":
            let mp = mps[Int(t[1])!], kf = kfs[Int(t[2])!], idx = Int(t[3])!
            mp.AddObservation(kf, idx)
            kf.AddMapPoint(mp, idx)
        case "UPD":
            let mp = mps[Int(t[1])!]
            mp.ComputeDistinctiveDescriptors()
            mp.UpdateNormalAndDepth()
        case "UC": kfs[Int(t[1])!].UpdateConnections()
        case "DBADD": db.add(kfs[Int(t[1])!])
        case "DBERASE": db.erase(kfs[Int(t[1])!])
        case "KFBAD": kfs[Int(t[1])!].SetBadFlag()
        case "MAPBAD": maps[Int(t[1])!].SetBad()
        case "ERASEOBS": mps[Int(t[1])!].EraseObservation(kfs[Int(t[2])!])
        case "ERASEMATCH": kfs[Int(t[1])!].EraseMapPointMatch(mps[Int(t[2])!])
        case "REPLACE": mps[Int(t[1])!].Replace(mps[Int(t[2])!])
        case "DUMPMP": dumpMPs(t[1])
        case "DUMPKFG": dumpKFG(t[1])
        case "RESET":
            for kf in kfs {
                kf.mnLoopQuery = SENTINEL; kf.mnLoopWords = 0; kf.mLoopScore = 0
                kf.mnPlaceRecognitionQuery = SENTINEL; kf.mnPlaceRecognitionWords = 0; kf.mPlaceRecognitionScore = 0
            }
        case "NBEST":
            let kf = kfs[Int(t[1])!], n = Int(t[2])!
            var vl: [KeyFrame] = [], vm: [KeyFrame] = []
            db.DetectNBestCandidates(kf, &vl, &vm, n)
            emit("N \(kf.mnId) \(n) \(t[3]) loop=\(ids(vl)) merge=\(ids(vm))")
            emit(prMarks(String(kf.mnId)))
        case "END":
            break
        default:
            fatalError("unknown op \(op)")
        }
    }

    func run() {
        Frame.nNextId = 0; Frame.mbInitialComputations = true
        KeyFrame.nNextId = 0; MapPoint.nNextId = 0; Map.nNextId = 0
        guard let text = try? String(contentsOfFile: work + "/script.txt", encoding: .utf8) else { fatalError("no script.txt in \(work)") }
        for line in text.split(separator: "\n") where !line.isEmpty { exec(String(line)) }
        emit("END")
    }

    func release() {
        for kf in kfs { kf.releaseReferences() }
        for mp in allMPs { mp.releaseReferences() }
        for m in allMaps { m.releaseReferences() }
    }
}

// MARK: - compare

func compare(_ sw: [String], _ cpp: [String], _ label: String) -> Int {
    var diff = 0
    var byKind: [String: Int] = [:]
    var shown = 0
    for i in 0..<max(sw.count, cpp.count) {
        let a = i < sw.count ? sw[i] : "<missing>"
        let b = i < cpp.count ? cpp[i] : "<missing>"
        if a != b {
            diff += 1
            byKind[String(a.split(separator: " ").first ?? "?"), default: 0] += 1
            if shown < 6 {
                shown += 1
                print("    line \(i + 1)\n      swift: \(a.prefix(500))\n      c++  : \(b.prefix(500))")
            }
        }
    }
    let kinds = byKind.keys.sorted().map { "\($0):\(byKind[$0]!)" }.joined(separator: " ")
    print("  \(label): \(sw.count) lines, \(diff) differ\(diff > 0 ? " (" + kinds + ")" : "")")
    return diff
}

func readLines(_ path: String) -> [String] {
    guard let t = try? String(contentsOfFile: path, encoding: .utf8) else { return [] }
    return t.split(separator: "\n").map(String.init)
}

func replay(_ work: String, _ voc: ORBVocabulary, threads: Bool) -> Replay {
    cppThreadsActive = threads
    OrbSlamOptions.current = ossEnvOptions
    OrbSlamOptions.current.threads = threads
    let r = Replay(work: work, voc: voc)
    // the port's own console messages (Map::AddKeyFrame's "First KF: ...") are silenced during the replay
    fflush(stdout)
    let saved = dup(1), devnull = open("/dev/null", O_WRONLY)
    dup2(devnull, 1); close(devnull)
    r.run()
    r.release()
    fflush(stdout)
    dup2(saved, 1); close(saved)
    cppThreadsActive = false
    OrbSlamOptions.current = ossEnvOptions
    return r
}

let args = CommandLine.arguments
if args.count >= 5 && args[1] == "--replay" {
    let voc = ORBVocabulary()
    guard voc.loadFromBinaryFile(args[3]) else { print("cannot load \(args[3])"); exit(2) }
    let r = replay(args[2], voc, threads: args.count > 5 && args[5] == "threads")
    try! (r.out.joined(separator: "\n") + "\n").write(toFile: args[4], atomically: true, encoding: .utf8)
    exit(0)
}
guard args.count >= 3 else { print("usage: keyframe_mappoint_check <workdir> <ORBvoc.bin> [<errcheck binary>]"); exit(2) }
let work = args[1]
let voc = ORBVocabulary()
guard voc.loadFromBinaryFile(args[2]) else { print("cannot load \(args[2])"); exit(2) }
let cpp = readLines(work + "/cpp.txt")
guard !cpp.isEmpty else { print("no cpp.txt in \(work)"); exit(2) }

var failures = 0
let seq = replay(work, voc, threads: false)
try! (seq.out.joined(separator: "\n") + "\n").write(toFile: work + "/sw.txt", atomically: true, encoding: .utf8)
if compare(seq.out, cpp, "sequential (CppMutex no-op) vs C++") > 0 { failures += 1 }
let thr = replay(work, voc, threads: true)
if compare(thr.out, cpp, "CppMutex locking (threads mode) vs C++") > 0 { failures += 1 }
if args.count >= 4 {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: args[3])
    p.arguments = ["--replay", work, args[2], work + "/sw_errcheck.txt", "threads"]
    do { try p.run() } catch { print("cannot run \(args[3]): \(error)"); exit(2) }
    p.waitUntilExit()
    if p.terminationStatus != 0 {
        print("  error-checking CppMutex build: stopped with status \(p.terminationStatus) (a mutex locked twice?)"); failures += 1
    } else if compare(readLines(work + "/sw_errcheck.txt"), cpp, "error-checking CppMutex build (threads mode) vs C++") > 0 { failures += 1 }
} else {
    print("  error-checking build not given: lock test skipped")
}

// coverage
var cov: [String: Int] = [:]
var frameNl = -1
for l in cpp {
    if l.hasPrefix("F "), let r = l.range(of: " Nl=") { frameNl = Int(l[r.upperBound...].split(separator: " ")[0])! }
    if l.hasPrefix("FM "), let r = l.range(of: " idx=") {
        let idx = Int(l[r.upperBound...].split(separator: " ")[0])!
        cov[frameNl != -1 && idx >= frameNl ? "FM right part (Nleft != -1, idxF >= Nleft)" : "FM left part", default: 0] += 1
    }
    if l.hasPrefix("M "), let r = l.range(of: " ref="), let o = l.range(of: " obs=[") {
        let ref = String(l[r.upperBound...].split(separator: " ")[0])
        let obs = l[o.upperBound...].prefix { $0 != "]" }.split(separator: ",").map { $0.split(separator: ":").map(String.init) }
        if !obs.isEmpty && ref != "-1" {
            if let e = obs.first(where: { $0[0] == ref }) {
                cov[e[1] == "-1" ? "UpdateNormalAndDepth: reference keyframe sees it only in the right image" : "UpdateNormalAndDepth: reference keyframe sees it in the left image", default: 0] += 1
            } else { cov["UpdateNormalAndDepth: reference keyframe not an observer", default: 0] += 1 }
        }
    }
    let k = String(l.split(separator: " ").first ?? "")
    cov[k, default: 0] += 1
    if l.hasPrefix("M ") {
        if l.contains(":-1,") || l.contains(":-1]") { cov["M with a left-only observation"] = (cov["M with a left-only observation"] ?? 0) + 1 }
        if l.range(of: ":-1:[0-9]+", options: .regularExpression) != nil { cov["M with a right-only observation"] = (cov["M with a right-only observation"] ?? 0) + 1 }
        if l.range(of: ":[0-9]+:[0-9]+[,\\]]", options: .regularExpression) != nil { cov["M with a left + right observation"] = (cov["M with a left + right observation"] ?? 0) + 1 }
        if l.contains(" bad=1 ") { cov["M bad"] = (cov["M bad"] ?? 0) + 1 }
        if !l.contains(" rep=-1 ") { cov["M replaced"] = (cov["M replaced"] ?? 0) + 1 }
    }
    if l.hasPrefix("A ") && l.split(separator: " ")[5] == "1" { cov["A with bRight"] = (cov["A with bRight"] ?? 0) + 1 }
    if l.hasPrefix("N ") && !l.contains("loop=[]") { cov["N non-empty loop list"] = (cov["N non-empty loop list"] ?? 0) + 1 }
    if l.hasPrefix("N ") && !l.contains("merge=[]") { cov["N non-empty merge list"] = (cov["N non-empty merge list"] ?? 0) + 1 }
    if l.hasPrefix("G ") && l.contains(" bad=1 ") { cov["G bad keyframe"] = (cov["G bad keyframe"] ?? 0) + 1 }
}
print("dump lines per kind and coverage (C++ dump):")
for (k, v) in cov.sorted(by: { $0.key < $1.key }) { print("  \(k): \(v)") }
if failures == 0 {
    print("KEYFRAME-MAPPOINT CHECK PASSED: \(cpp.count) lines identical in all three runs")
    exit(0)
} else {
    print("KEYFRAME-MAPPOINT CHECK FAILED (\(failures))")
    exit(1)
}
