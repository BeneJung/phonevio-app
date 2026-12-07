//
//  main.swift  (scripts/oss_check/map: the "map" unit check of OrbSlamSwift)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), verification
//
//  Compares OrbSlamSwift's MapPoint.swift, Map.swift and Atlas.swift with the ORIGINAL ORB-SLAM3
//  classes (MapPoint.cc, Map.cc, Atlas.cc of the C++ ORB-SLAM3 build in ~/.orbslam3-upstream, through the C++
//  oracle oracle.cpp), bit for bit.
//
//  What it does:
//   1. reads the real test frames (frames.txt: 16 grey PNGs of 4 recordings) and each recording's
//      orbslam3.yaml (Camera1.fx/fy/cx/cy, ORBextractor.*), writes the images raw into <work>;
//   2. generates an operation script <work>/spec.txt (deterministic, seeded): per recording a new
//      Atlas map, 4 real Frames (ORB extraction), 12 KeyFrames (3 per Frame, random poses and
//      velocities), ~260 MapPoints observed by 0..12 KeyFrames at real keypoints (real descriptors;
//      some with the same keypoint in several KeyFrames of one Frame, i.e. identical descriptors
//      and distance ties), MapPoints from a Frame, reference KeyFrames that do not observe the
//      point; then ComputeDistinctiveDescriptors, UpdateNormalAndDepth, PredictScale (KeyFrame and
//      Frame overloads, incl. 0 / tiny / huge distances), IncreaseVisible / IncreaseFound,
//      GetIndexInKeyFrame / IsInKeyFrame, random Replace / EraseObservation / SetBadFlag of map
//      points, KeyFrame::SetBadFlag (which erases observations and may set points bad),
//      Map::ApplyScaledRotation with a random SE3 and scale (with and without scaled velocity);
//      finally an Atlas sequence: AddCamera, InformNewBigChange, IncreaseChangeIndex,
//      SetImuInitialized, ChangeMap, ChangeId (reorders GetAllMaps), SetMapBad, CreateNewMap from a
//      stored map (mnLastInitKFidMap), RemoveBadMaps, SetInitKFid + KeyFrame::SetBadFlag of the
//      lowest keyframe (EraseKeyFrame's mpKFlowerID), clearMap, clearAtlas + GetCurrentMap.
//   3. runs the C++ oracle on the script (<oracle> spec.txt out_cpp.txt);
//   4. runs the same script on OrbSlamSwift (out_swift.txt);
//   5. compares the two dumps line by line. Every dump line holds the full state of an object:
//      MapPoint (id, bad, nObs, reference KF, replaced, found / ratio, position, normal, min / max
//      distance invariance, descriptor bytes, map, observations in iteration order), KeyFrame
//      (pose quaternion / translation / centre / rotation, velocity, map point matches), Map
//      (counters, ids, init / max / lower KF, GetAllKeyFrames / GetAllMapPoints in order), Atlas
//      (maps in GetAllMaps order, current map, counts, cameras), Frame N and a hash of each
//      KeyFrame's keypoints and descriptors (input check). Floats are compared as bit patterns.
//  The oracle builds KeyFrames and MapPoints in one contiguous buffer each (placement new), so the
//  C++ address order equals the id order that OrbSlamSwift's RefMap / RefSet use; it checks that
//  and prints "ADDRESS ORDER == ID ORDER: yes" (PORTING.md section 4).
//
//  Build:  scripts/oss_check/map/build.sh <OrbSlamSwift folder> <outdir>
//  Run:    <outdir>/map_check --oracle <outdir>/map_oracle --work <dir> [--frames <frames.txt>]
//                             [--seed <n>] [--mps <n per recording>]
//          (or build.sh ... --run). Exit code 0 and "MAP CHECK PASSED: all <n> lines identical".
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

// MARK: - arguments

var mcOracle = ""
var mcWork = ""
var mcFramesFile = ProcessInfo.processInfo.environment["FRAMES"] ?? URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../reference/frames.txt").standardized.path
var mcSeed: UInt64 = 20261203
var mcMPsPerRec = 250
do {
    var a = Array(CommandLine.arguments.dropFirst())
    while !a.isEmpty {
        let k = a.removeFirst()
        func val() -> String { if a.isEmpty { print("missing value for \(k)"); exit(1) }; return a.removeFirst() }
        switch k {
        case "--oracle": mcOracle = val()
        case "--work": mcWork = val()
        case "--frames": mcFramesFile = val()
        case "--seed": mcSeed = UInt64(val())!
        case "--mps": mcMPsPerRec = Int(val())!
        default:
            print("usage: map_check --oracle <map_oracle> --work <dir> [--frames <frames.txt>] [--seed n] [--mps n]")
            exit(1)
        }
    }
    if mcOracle.isEmpty || mcWork.isEmpty {
        print("usage: map_check --oracle <map_oracle> --work <dir> [--frames <frames.txt>] [--seed n] [--mps n]")
        exit(1)
    }
}
try? FileManager.default.createDirectory(atPath: mcWork, withIntermediateDirectories: true)

// MARK: - inputs

/// The image as stored, 8-bit grey (no colour conversion); as scripts/orb_check and dbow2.
func mcGrayImage(_ url: URL) -> (data: [UInt8], width: Int, height: Int)? {
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpace(name: CGColorSpace.genericGrayGamma2_2)!,
                                  bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? (buf, w, h) : nil
}

/// Reads "key: value" from an ORB-SLAM3 settings file (first occurrence).
func mcYamlValue(_ text: String, _ key: String) -> String? {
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

struct MCRecording {
    var name: String
    var images: [String] = []   // raw image files in <work>
    var fx: Float = 0, fy: Float = 0, cx: Float = 0, cy: Float = 0
    var nFeatures = 1000, nLevels = 8, iniTh = 20, minTh = 7
    var scaleFactor: Float = 1.2
}

// frames.txt lines that are not absolute are relative to the folder that holds app/ and code/
func framePath(_ p: String) -> String { p.hasPrefix("/") ? p : URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../../..").standardized.path + "/" + p }
guard let framesText = try? String(contentsOfFile: mcFramesFile, encoding: .utf8) else {
    print("cannot read frames list \(mcFramesFile)"); exit(1)
}
var mcRecs: [MCRecording] = []
var mcImageCount = 0
for raw in framesText.split(separator: "\n") {
    let p0 = String(raw).trimmingCharacters(in: .whitespaces)
    if p0.isEmpty { continue }
    let p = framePath(p0)
    guard let r = p.range(of: "/euroc/") else { print("frame not in a EuRoC folder: \(p)"); exit(1) }
    let recDir = String(p[..<r.lowerBound])
    let recName = (recDir as NSString).lastPathComponent
    if mcRecs.last?.name != recName {
        var rec = MCRecording(name: recName)
        guard let y = try? String(contentsOfFile: recDir + "/orbslam3.yaml", encoding: .utf8) else {
            print("cannot read \(recDir)/orbslam3.yaml"); exit(1)
        }
        func f(_ k: String) -> Float { Float(mcYamlValue(y, k)!)! }
        func i(_ k: String) -> Int { Int(mcYamlValue(y, k)!)! }
        rec.fx = f("Camera1.fx"); rec.fy = f("Camera1.fy"); rec.cx = f("Camera1.cx"); rec.cy = f("Camera1.cy")
        for k in ["Camera1.k1", "Camera1.k2", "Camera1.p1", "Camera1.p2"] {
            if let v = mcYamlValue(y, k), Float(v)! != 0 { print("\(recName): non-zero distortion \(k), not supported by this check"); exit(1) }
        }
        rec.nFeatures = i("ORBextractor.nFeatures"); rec.scaleFactor = f("ORBextractor.scaleFactor")
        rec.nLevels = i("ORBextractor.nLevels"); rec.iniTh = i("ORBextractor.iniThFAST"); rec.minTh = i("ORBextractor.minThFAST")
        mcRecs.append(rec)
    }
    guard let g = mcGrayImage(URL(fileURLWithPath: p)) else { print("cannot read \(p)"); exit(1) }
    var d = Data()
    var w32 = Int32(g.width), h32 = Int32(g.height)
    withUnsafeBytes(of: &w32) { d.append(contentsOf: $0) }
    withUnsafeBytes(of: &h32) { d.append(contentsOf: $0) }
    d.append(contentsOf: g.data)
    let out = mcWork + "/img_\(mcImageCount).raw"
    try! d.write(to: URL(fileURLWithPath: out))
    mcRecs[mcRecs.count - 1].images.append(out)
    mcImageCount += 1
}
print("map check: \(mcImageCount) frames of \(mcRecs.count) recordings (\(mcRecs.map { $0.name }.joined(separator: ", ")))")

// MARK: - script generator

struct MCRng {
    var s: UInt64
    mutating func next() -> UInt64 {
        s = s &+ 0x9E37_79B9_7F4A_7C15
        var z = s
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }
    /// [0, 1)
    mutating func u() -> Float { Float(next() >> 40) / Float(1 << 24) }
    mutating func range(_ a: Float, _ b: Float) -> Float { a + (b - a) * u() }
    mutating func int(_ n: Int) -> Int { Int(next() % UInt64(n)) }
    mutating func chance(_ p: Float) -> Bool { u() < p }
}

func mcH(_ f: Float) -> String { String(format: "%08x", f.bitPattern) }
func mcHD(_ d: Double) -> String { String(format: "%016llx", d.bitPattern) }

var rng = MCRng(s: mcSeed)
var spec: [String] = []
func emit(_ s: String) { spec.append(s) }

/// Random rotation (not exactly unit: both sides normalise in Sophus::SE3f(q, t)) and translation.
func randomPose(_ maxAngle: Float, _ maxT: Float) -> String {
    var ax = SIMD3<Float>(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1))
    let l = (ax.x * ax.x + ax.y * ax.y + ax.z * ax.z).squareRoot()
    ax = l > 1e-3 ? ax / l : SIMD3<Float>(0, 0, 1)
    let a = rng.range(0, maxAngle)
    let w = cos(a / 2), s = sin(a / 2)
    let t = SIMD3<Float>(rng.range(-maxT, maxT), rng.range(-maxT, maxT), rng.range(-maxT, maxT))
    return [w, ax.x * s, ax.y * s, ax.z * s, t.x, t.y, t.z].map(mcH).joined(separator: " ")
}

let kIdxMax = 300   // keypoint indices are drawn from [0, 300); every frame has more (checked by both)
var nKF = 0, nMP = 0, nFrame = 0, nMapsCreated = 1
var firstKFOfScenario: [Int] = []
var kfFrame: [Int] = []           // source frame per KF
var mpObsModel: [[Int]] = []      // generator's guess of the observers (KF indices) of each MP
var mpIsFromFrame: [Bool] = []
var mpScenario: [Int] = []

for (s, rec) in mcRecs.enumerated() {
    emit("# scenario \(s): \(rec.name)")
    emit("CAM \(mcH(rec.fx)) \(mcH(rec.fy)) \(mcH(rec.cx)) \(mcH(rec.cy))")
    emit("EXT \(rec.nFeatures) \(mcH(rec.scaleFactor)) \(rec.nLevels) \(rec.iniTh) \(rec.minTh)")
    if s > 0 { emit("NEWMAP"); nMapsCreated += 1 }
    let mapIdx = nMapsCreated - 1
    var frameIdx: [Int] = []
    for imgPath in rec.images {
        let img = Int(((imgPath as NSString).lastPathComponent.dropFirst(4)).dropLast(4))!
        emit("FRAME \(img) \(mcHD(Double(nFrame) * 0.05 + 1000.0)) \(mcH(40.0)) \(mcH(35.0))")
        emit("FPOSE \(nFrame) \(randomPose(0.6, 1.0))")
        frameIdx.append(nFrame)
        nFrame += 1
    }
    // 3 KeyFrames per frame
    let kf0 = nKF
    firstKFOfScenario.append(kf0)
    for f in frameIdx {
        for _ in 0..<3 {
            emit("KF \(f)")
            emit("KFPOSE \(nKF) \(randomPose(0.8, 1.5))")
            if rng.chance(0.6) {
                emit("KFVEL \(nKF) \(mcH(rng.range(-2, 2))) \(mcH(rng.range(-2, 2))) \(mcH(rng.range(-2, 2)))")
            }
            emit("DKFFEAT \(nKF)")
            kfFrame.append(f)
            nKF += 1
        }
    }
    let kfs = Array(kf0..<nKF)
    var used = [Set<Int>](repeating: [], count: kfs.count)   // used keypoint indices per KF (generator only)
    let mp0 = nMP
    let nPoints = mcMPsPerRec + 10
    for j in 0..<nPoints {
        let pos = SIMD3<Float>(rng.range(-3, 3), rng.range(-3, 3), rng.range(1, 8))
        let posS = [pos.x, pos.y, pos.z].map(mcH).joined(separator: " ")
        if j >= mcMPsPerRec {
            // MapPoint(Pos, pMap, pFrame, idxF): no observations (the C++ has no reference KF)
            emit("MPF \(frameIdx[rng.int(frameIdx.count)]) \(rng.int(kIdxMax)) \(posS)")
            mpObsModel.append([]); mpIsFromFrame.append(true); mpScenario.append(s)
            nMP += 1
            continue
        }
        // number of observers: mostly 2..5, some 0, 1 and up to all 12
        let r = rng.u()
        let k: Int = r < 0.03 ? 0 : r < 0.12 ? 1 : r < 0.75 ? 2 + rng.int(4) : 6 + rng.int(kfs.count - 5)
        var order = Array(0..<kfs.count)
        for i in stride(from: order.count - 1, to: 0, by: -1) { order.swapAt(i, rng.int(i + 1)) }
        let observers = Array(order.prefix(k))
        let sameKeypoint = rng.chance(0.3)   // same keypoint index in the KFs of one frame: equal descriptors
        let baseIdx = rng.int(kIdxMax)
        var obsLines: [String] = []
        var obsKFs: [Int] = []
        for o in observers {
            var idx = sameKeypoint ? baseIdx : rng.int(kIdxMax)
            var tries = 0
            while used[o].contains(idx) && tries < 1000 { idx = rng.int(kIdxMax); tries += 1 }
            if used[o].contains(idx) { continue }
            used[o].insert(idx)
            obsLines.append("OBS \(nMP) \(kfs[o]) \(idx)")
            obsKFs.append(kfs[o])
        }
        // reference KF: usually the first observer, sometimes another observer or a non-observer
        let rr = rng.u()
        let ref: Int
        if obsKFs.isEmpty || rr < 0.06 {
            ref = kfs[rng.int(kfs.count)]
        } else if rr < 0.2 {
            ref = obsKFs[rng.int(obsKFs.count)]
        } else {
            ref = obsKFs[0]
        }
        emit("MP \(ref) \(posS)")
        obsLines.forEach(emit)
        emit("CDD \(nMP)")
        emit("UND \(nMP)")
        mpObsModel.append(obsKFs); mpIsFromFrame.append(false); mpScenario.append(s)
        nMP += 1
    }
    let mps = Array(mp0..<nMP)
    let special: [Float] = [0, 1e-30, 1e30, -1, Float.infinity]
    for m in mps {
        if rng.chance(0.3) { emit("VIS \(m) \(1 + rng.int(20))") }
        if rng.chance(0.3) { emit("FOUND \(m) \(1 + rng.int(10))") }
        for _ in 0..<3 {
            let d = rng.chance(0.05) ? special[rng.int(special.count)] : rng.range(0.05, 20)
            emit("PS \(m) \(kfs[rng.int(kfs.count)]) \(mcH(d))")
        }
        let d = rng.chance(0.05) ? special[rng.int(special.count)] : rng.range(0.05, 20)
        emit("PSF \(m) \(frameIdx[rng.int(frameIdx.count)]) \(mcH(d))")
        let kq = (!mpObsModel[m].isEmpty && rng.chance(0.7)) ? mpObsModel[m][rng.int(mpObsModel[m].count)] : kfs[rng.int(kfs.count)]
        emit("IDX \(m) \(kq)")
        emit("DMP \(m)")
    }
    for k in kfs { emit("DKF \(k)") }
    emit("DMAP \(mapIdx)")

    // random mutations
    let visual = mps.filter { !mpIsFromFrame[$0] }
    for _ in 0..<60 {
        let r = rng.u()
        if r < 0.35 {
            let a = visual[rng.int(visual.count)]
            var b = visual[rng.int(visual.count)]
            if rng.chance(0.6), let kf = mpObsModel[a].first {
                // prefer a target that shares a keyframe with a (the "already in keyframe" branch)
                let sharing = visual.filter { $0 != a && mpObsModel[$0].contains(kf) }
                if !sharing.isEmpty { b = sharing[rng.int(sharing.count)] }
            }
            emit("REPL \(a) \(b)")
            emit("DMP \(a)"); emit("DMP \(b)")
            emit("UND \(b)"); emit("DMP \(b)")
            if a != b {
                for kf in mpObsModel[a] where !mpObsModel[b].contains(kf) { mpObsModel[b].append(kf) }
                mpObsModel[a] = []
            }
        } else if r < 0.7 {
            let m = visual[rng.int(visual.count)]
            let kf = (!mpObsModel[m].isEmpty && rng.chance(0.85)) ? mpObsModel[m][rng.int(mpObsModel[m].count)] : kfs[rng.int(kfs.count)]
            emit("ERASEOBS \(m) \(kf)")
            emit("DMP \(m)"); emit("DKF \(kf)")
            mpObsModel[m].removeAll { $0 == kf }
            if rng.chance(0.5) { emit("CDD \(m)"); emit("UND \(m)"); emit("DMP \(m)") }
        } else if r < 0.8 {
            let m = visual[rng.int(visual.count)]
            emit("MPBAD \(m)")
            emit("DMP \(m)")
            for kf in mpObsModel[m] { emit("DKF \(kf)") }
            mpObsModel[m] = []
        } else if r < 0.88 {
            let k = kfs[1 + rng.int(kfs.count - 1)]   // the map's first KF (init KF) refuses SetBadFlag; tried separately
            emit("KFBAD \(k)")
            emit("DKF \(k)"); emit("DMAP \(mapIdx)")
            for m in visual where mpObsModel[m].contains(k) {
                emit("DMP \(m)")
                mpObsModel[m].removeAll { $0 == k }
            }
        } else {
            let m = visual[rng.int(visual.count)]
            emit("CDD \(m)"); emit("UND \(m)"); emit("DMP \(m)")
        }
    }
    emit("KFBAD \(kfs[0])")   // init KF of the map: SetBadFlag returns at once
    emit("DKF \(kfs[0])")
    for m in mps { emit("CDD \(m)"); emit("UND \(m)"); emit("DMP \(m)") }
    for k in kfs { emit("DKF \(k)") }
    emit("DMAP \(mapIdx)")
    // Map::ApplyScaledRotation
    let scale = s == 2 ? Float(1) : rng.range(0.1, 10)
    emit("APPLY \(mapIdx) \(randomPose(3.0, 5.0)) \(mcH(scale)) \(s % 2)")
    for k in kfs { emit("DKF \(k)") }
    for m in mps { emit("DMP \(m)") }
    emit("DMAP \(mapIdx)")
    emit("DATLAS")
}

// Atlas sequence (maps 0..3 exist, current = 3)
let r0 = mcRecs[0]
emit("# atlas")
emit("DATLAS")
emit("ADDCAM \(mcH(r0.fx)) \(mcH(r0.fy)) \(mcH(r0.cx)) \(mcH(r0.cy))")
emit("ADDCAM \(mcH(r0.fx)) \(mcH(r0.fy)) \(mcH(r0.cx)) \(mcH(r0.cy))")
let r1 = mcRecs[min(1, mcRecs.count - 1)]
emit("ADDCAM \(mcH(r1.fx)) \(mcH(r1.fy)) \(mcH(r1.cx)) \(mcH(r1.cy))")
emit("ADDCAM \(mcH(r0.fx)) \(mcH(r0.fy)) \(mcH(r0.cx)) \(mcH(r0.cy))")
emit("INFORMBIG"); emit("INFORMBIG"); emit("INCCHANGE 1"); emit("SETIMU")
emit("DATLAS")
for m in 0..<nMapsCreated { emit("DMAP \(m)") }
let last = nMapsCreated - 1
if nMapsCreated >= 4 {
    emit("CHANGEMAP 1"); emit("DATLAS")
    emit("CHANGEID 0 9"); emit("DATLAS")              // GetAllMaps sorts by id: map 0 moves to the end
    emit("SETMAPBAD 2"); emit("DATLAS"); emit("DMAP 2")
    emit("NEWMAP"); emit("DATLAS")                    // from stored map 1: mnLastInitKFidMap = max KF id + 1 or kept
    emit("CHANGEMAP 3"); emit("SETMAPBAD 4"); emit("DATLAS")
    emit("REMOVEBAD"); emit("DATLAS")
    emit("NEWMAP"); emit("DATLAS")                    // from map 3
    emit("CHANGEMAP 3"); emit("DATLAS")
}
// SetInitKFid away from the first KF of the last map, then erase that KF: Map::EraseKeyFrame
// must move mpKFlowerID to the next lowest keyframe
let fk = firstKFOfScenario[mcRecs.count - 1]
emit("SETINIT \(last) \(fk + 5)")
emit("KFBAD \(fk)")
emit("DKF \(fk)"); emit("DMAP \(last)")
for m in 0..<nMP where mpScenario[m] == mcRecs.count - 1 { emit("DMP \(m)") }
emit("KFBAD \(fk + 1)")
emit("DMAP \(last)")
emit("APPLY \(last) \(randomPose(1.0, 2.0)) \(mcH(rng.range(0.5, 2))) 1")
for k in fk..<nKF { emit("DKF \(k)") }
for m in 0..<nMP where mpScenario[m] == mcRecs.count - 1 { emit("DMP \(m)") }
emit("DATLAS")
emit("CLEARMAP")
emit("DMAP \(last)"); emit("DATLAS")
for k in fk..<min(fk + 3, nKF) { emit("DKF \(k)") }
// Tracking::Reset: clearAtlas, then CreateNewMap. (GetCurrentMap with no current map would deadlock
// in the C++: it holds mMutexAtlas and calls CreateNewMap, which locks it again; never reached.)
emit("CLEARATLAS")
emit("NEWMAP")
emit("GETCUR")
emit("DATLAS")
emit("NEWMAP")
emit("DATLAS")
for m in 0..<nMapsCreated { emit("DMAP \(m)") }
emit("CHECKORDER")

let specPath = mcWork + "/spec.txt"
try! (spec.joined(separator: "\n") + "\n").write(toFile: specPath, atomically: true, encoding: .utf8)
print("map check: script \(specPath): \(spec.count) operations, \(nKF) KeyFrames, \(nMP) MapPoints")

// MARK: - C++ oracle

let cppOut = mcWork + "/out_cpp.txt"
do {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: mcOracle)
    p.arguments = [specPath, cppOut]
    let errPipe = Pipe()
    p.standardError = errPipe
    try p.run()
    let errData = errPipe.fileHandleForReading.readDataToEndOfFile()
    p.waitUntilExit()
    let errText = String(decoding: errData, as: UTF8.self)
    try? errText.write(toFile: mcWork + "/oracle_stderr.txt", atomically: true, encoding: .utf8)
    for l in errText.split(separator: "\n") where l.hasPrefix("ADDRESS ORDER") { print("oracle: \(l)") }
    if p.terminationStatus != 0 {
        print("oracle failed with status \(p.terminationStatus); see \(mcWork)/oracle_stderr.txt")
        exit(2)
    }
} catch {
    print("cannot run oracle \(mcOracle): \(error)"); exit(2)
}

// MARK: - Swift run of the same script

func mcF(_ f: Float) -> String { String(format: "f%08x", f.bitPattern) }
func mcPF(_ s: Substring) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }
func mcPD(_ s: Substring) -> Double { Double(bitPattern: UInt64(s, radix: 16)!) }
func mcPI(_ s: Substring) -> Int { Int(s)! }

struct MCImg { var w: Int; var h: Int; var px: [UInt8] }

var out: [String] = []
var imgs: [MCImg] = []
var frames: [Frame] = []
var kfsW: [KeyFrame] = []
var mpsW: [MapPoint] = []
var mapsW: [Map] = []
let vocW = ORBVocabulary()
let kfdbW = KeyFrameDatabase(vocW)
var camW: GeometricCamera? = nil
var extractorW: ORBExtractor? = nil
let distCoefW: [Float] = [0, 0, 0, 0]

// ORB-SLAM3's console messages (Atlas / Map print) go to stderr, as in the oracle.
fflush(stdout)
let savedStdout = dup(1)
dup2(2, 1)

let atlasW = Atlas(0)
func mcMapIndex(_ m: Map?) -> Int {
    guard let m = m else { return -1 }
    return mapsW.firstIndex { $0 === m } ?? -2
}
func mcMapId(_ m: Map?) -> Int { m.map { $0.GetId() } ?? -1 }
func mcRegisterCurrent() {
    let m = atlasW.GetCurrentMap()
    if mcMapIndex(m) == -2 { mapsW.append(m) }
}
mcRegisterCurrent()

func mcSE3(_ t: [Substring], _ i: Int) -> Sophus.SE3f {
    let q = Quaternionf(w: mcPF(t[i]), x: mcPF(t[i + 1]), y: mcPF(t[i + 2]), z: mcPF(t[i + 3]))
    return Sophus.SE3f(q, Vector3f(mcPF(t[i + 4]), mcPF(t[i + 5]), mcPF(t[i + 6])))
}

func mcDumpMP(_ m: Int) {
    let p = mpsW[m]
    let pos = p.GetWorldPos(), nrm = p.GetNormal()
    let desc = p.GetDescriptor()
    var s = "MP \(m) id=\(p.mnId) bad=\(p.isBad() ? 1 : 0) nobs=\(p.Observations())"
    s += " ref=\(p.GetReferenceKeyFrame().map { $0.mnId } ?? -1) firstKF=\(p.mnFirstKFid) firstFrame=\(p.mnFirstFrame)"
    s += " origin=\(p.mnOriginMapId) repl=\(p.GetReplaced().map { $0.mnId } ?? -1) found=\(p.GetFound())"
    s += " ratio=\(mcF(p.GetFoundRatio()))"
    s += " pos=\(mcF(pos.x)),\(mcF(pos.y)),\(mcF(pos.z))"
    s += " normal=\(mcF(nrm.x)),\(mcF(nrm.y)),\(mcF(nrm.z))"
    s += " inv=\(mcF(p.GetMinDistanceInvariance())),\(mcF(p.GetMaxDistanceInvariance()))"
    s += " desc=\(desc.isEmpty ? "none" : desc.map { String(format: "%02x", $0) }.joined())"
    s += " map=\(mcMapId(p.GetMap())) obs=["
    s += p.GetObservations().map { "\($0.key.mnId):\($0.value.0):\($0.value.1)" }.joined(separator: " ")
    s += "]"
    out.append(s)
}

func mcDumpKF(_ k: Int) {
    let kf = kfsW[k]
    let T = kf.GetPose()
    let q = T.unit_quaternion()
    let t = T.translation(), c = kf.GetCameraCenter(), v = kf.GetVelocity()
    let R = kf.GetRotation()
    var s = "KF \(k) id=\(kf.mnId) bad=\(kf.isBad() ? 1 : 0) frame=\(kf.mnFrameId)"
    s += " q=\(mcF(q.x)),\(mcF(q.y)),\(mcF(q.z)),\(mcF(q.w))"
    s += " t=\(mcF(t.x)),\(mcF(t.y)),\(mcF(t.z))"
    s += " Ow=\(mcF(c.x)),\(mcF(c.y)),\(mcF(c.z)) R="
    var rs: [String] = []
    for r in 0..<3 { for cc in 0..<3 { rs.append(mcF(R[r: r, c: cc])) } }
    s += rs.joined(separator: ",")
    s += " vel=\(mcF(v.x)),\(mcF(v.y)),\(mcF(v.z)) hasvel=\(kf.isVelocitySet() ? 1 : 0)"
    s += " map=\(mcMapId(kf.GetMap())) mps=["
    var parts: [String] = []
    for (i, e) in kf.GetMapPointMatches().enumerated() { if let e = e { parts.append("\(i):\(e.mnId)") } }
    s += parts.joined(separator: " ") + "]"
    out.append(s)
}

func mcFNV(_ h: inout UInt64, _ bytes: [UInt8]) {
    for b in bytes { h ^= UInt64(b); h = h &* 1099511628211 }
}

func mcDumpKFFeat(_ k: Int) {
    let kf = kfsW[k]
    var h: UInt64 = 1469598103934665603
    for i in 0..<kf.N {
        let kp = kf.mvKeysUn[i]
        var a: [UInt32] = [kp.x.bitPattern, kp.y.bitPattern, kp.angle.bitPattern, UInt32(truncatingIfNeeded: kp.octave)]
        let bytes = a.withUnsafeMutableBytes { Array($0) }
        mcFNV(&h, bytes)
        mcFNV(&h, Array(kf.descriptor(i)))
    }
    out.append("KFFEAT \(k) id=\(kf.mnId) N=\(kf.N) levels=\(kf.mnScaleLevels) logsf=\(mcF(kf.mfLogScaleFactor)) hash=\(String(h, radix: 16))")
}

func mcDumpMap(_ mi: Int) {
    let m = mapsW[mi]
    var s = "MAP \(mi) id=\(m.GetId()) kfs=\(m.KeyFramesInMap()) mps=\(m.MapPointsInMap())"
    s += " init=\(m.GetInitKFid()) max=\(m.GetMaxKFid()) lower=\(m.GetLowerKFID())"
    s += " origin=\(m.GetOriginKF().map { $0.mnId } ?? -1) change=\(m.GetMapChangeIndex())"
    s += " big=\(m.GetLastBigChangeIdx()) inuse=\(m.IsInUse() ? 1 : 0) bad=\(m.IsBad() ? 1 : 0)"
    s += " imu=\(m.isImuInitialized() ? 1 : 0) allkf=["
    s += m.GetAllKeyFrames().map { String($0.mnId) }.joined(separator: " ")
    s += "] allmp=["
    s += m.GetAllMapPoints().map { String($0.mnId) }.joined(separator: " ")
    s += "]"
    out.append(s)
}

func mcDumpAtlas() {
    let cur = atlasW.GetCurrentMap()
    if mcMapIndex(cur) == -2 { mapsW.append(cur) }
    var s = "ATLAS count=\(atlasW.CountMaps()) cur=\(mcMapIndex(cur)):\(cur.GetId())"
    s += " lastinit=\(atlasW.GetLastInitKFid()) livedkf=\(atlasW.GetNumLivedKF())"
    s += " livedmp=\(atlasW.GetNumLivedMP()) curkfs=\(atlasW.KeyFramesInMap())"
    s += " curmps=\(atlasW.MapPointsInMap()) maps=["
    s += atlasW.GetAllMaps().map {
        "\(mcMapIndex($0)):\($0.GetId()):\($0.KeyFramesInMap()):\($0.MapPointsInMap()):\($0.IsInUse() ? 1 : 0):\($0.IsBad() ? 1 : 0)"
    }.joined(separator: " ")
    s += "] cams=["
    s += atlasW.GetAllCameras().map { String($0.GetId()) }.joined(separator: " ")
    s += "] curkflist=["
    s += atlasW.GetAllKeyFrames().map { String($0.mnId) }.joined(separator: " ")
    s += "] curmplist=["
    s += atlasW.GetAllMapPoints().map { String($0.mnId) }.joined(separator: " ")
    s += "]"
    out.append(s)
}

for line in spec {
    let t = line.split(separator: " ")
    if t.isEmpty || t[0].hasPrefix("#") { continue }
    switch t[0] {
    case "CAM":
        camW = Pinhole([mcPF(t[1]), mcPF(t[2]), mcPF(t[3]), mcPF(t[4])])
        Frame.mbInitialComputations = true
        out.append("CAM id=\(camW!.GetId())")
    case "EXT":
        extractorW = ORBExtractor(nFeatures: mcPI(t[1]), scaleFactor: mcPF(t[2]), nLevels: mcPI(t[3]),
                                  iniThFAST: mcPI(t[4]), minThFAST: mcPI(t[5]))
    case "FRAME":
        let idx = mcPI(t[1])
        while imgs.count <= idx {
            let path = mcWork + "/img_\(imgs.count).raw"
            let d = [UInt8](try! Data(contentsOf: URL(fileURLWithPath: path)))
            let w = d.withUnsafeBytes { Int($0.loadUnaligned(fromByteOffset: 0, as: Int32.self)) }
            let h = d.withUnsafeBytes { Int($0.loadUnaligned(fromByteOffset: 4, as: Int32.self)) }
            imgs.append(MCImg(w: w, h: h, px: Array(d[8...])))
        }
        let im = imgs[idx]
        let f = Frame(OrbGrayImage(width: im.w, height: im.h, pixels: im.px), mcPD(t[2]), extractorW!, vocW, camW!,
                      distCoefW, mcPF(t[3]), mcPF(t[4]), nil, IMU.Calib())
        frames.append(f)
        out.append("FRAME \(frames.count - 1) id=\(f.mnId) N=\(f.N)")
    case "FPOSE":
        frames[mcPI(t[1])].SetPose(mcSE3(t, 2))
    case "KF":
        let kf = KeyFrame(frames[mcPI(t[1])], atlasW.GetCurrentMap(), kfdbW)
        kfsW.append(kf)
        atlasW.AddKeyFrame(kf)
    case "KFPOSE":
        kfsW[mcPI(t[1])].SetPose(mcSE3(t, 2))
    case "KFVEL":
        kfsW[mcPI(t[1])].SetVelocity(Vector3f(mcPF(t[2]), mcPF(t[3]), mcPF(t[4])))
    case "MP":
        let p = MapPoint(Vector3f(mcPF(t[2]), mcPF(t[3]), mcPF(t[4])), kfsW[mcPI(t[1])], atlasW.GetCurrentMap())
        mpsW.append(p)
        atlasW.AddMapPoint(p)
    case "MPF":
        let p = MapPoint(Vector3f(mcPF(t[3]), mcPF(t[4]), mcPF(t[5])), atlasW.GetCurrentMap(), frames[mcPI(t[1])], mcPI(t[2]))
        mpsW.append(p)
        atlasW.AddMapPoint(p)
    case "OBS":
        let p = mpsW[mcPI(t[1])], kf = kfsW[mcPI(t[2])], idx = mcPI(t[3])
        p.AddObservation(kf, idx)
        kf.AddMapPoint(p, idx)
    case "CDD": mpsW[mcPI(t[1])].ComputeDistinctiveDescriptors()
    case "UND": mpsW[mcPI(t[1])].UpdateNormalAndDepth()
    case "VIS": mpsW[mcPI(t[1])].IncreaseVisible(mcPI(t[2]))
    case "FOUND": mpsW[mcPI(t[1])].IncreaseFound(mcPI(t[2]))
    case "REPL": mpsW[mcPI(t[1])].Replace(mpsW[mcPI(t[2])])
    case "ERASEOBS":
        let p = mpsW[mcPI(t[1])], kf = kfsW[mcPI(t[2])]
        kf.EraseMapPointMatch(p)
        p.EraseObservation(kf)
    case "MPBAD": mpsW[mcPI(t[1])].SetBadFlag()
    case "KFBAD": kfsW[mcPI(t[1])].SetBadFlag()
    case "PS":
        let d = mcPF(t[3])
        out.append("PS \(t[1]) \(t[2]) \(mcF(d)) -> \(mpsW[mcPI(t[1])].PredictScale(d, kfsW[mcPI(t[2])]))")
    case "PSF":
        let d = mcPF(t[3])
        out.append("PSF \(t[1]) \(t[2]) \(mcF(d)) -> \(mpsW[mcPI(t[1])].PredictScale(d, frames[mcPI(t[2])]))")
    case "IDX":
        let p = mpsW[mcPI(t[1])], kf = kfsW[mcPI(t[2])]
        let ix = p.GetIndexInKeyFrame(kf)
        out.append("IDX \(t[1]) \(t[2]) -> \(ix.0) \(ix.1) in=\(p.IsInKeyFrame(kf) ? 1 : 0)")
    case "DMP": mcDumpMP(mcPI(t[1]))
    case "DKF": mcDumpKF(mcPI(t[1]))
    case "DKFFEAT": mcDumpKFFeat(mcPI(t[1]))
    case "DMAP": mcDumpMap(mcPI(t[1]))
    case "DATLAS": mcDumpAtlas()
    case "APPLY":
        mapsW[mcPI(t[1])].ApplyScaledRotation(mcSE3(t, 2), mcPF(t[9]), mcPI(t[10]) != 0)
    case "NEWMAP":
        atlasW.CreateNewMap()
        mcRegisterCurrent()
    case "CHANGEMAP": atlasW.ChangeMap(mapsW[mcPI(t[1])])
    case "SETMAPBAD": atlasW.SetMapBad(mapsW[mcPI(t[1])])
    case "REMOVEBAD": atlasW.RemoveBadMaps()
    case "CHANGEID": mapsW[mcPI(t[1])].ChangeId(mcPI(t[2]))
    case "SETINIT": mapsW[mcPI(t[1])].SetInitKFid(mcPI(t[2]))
    case "INFORMBIG": atlasW.InformNewBigChange()
    case "INCCHANGE": mapsW[mcPI(t[1])].IncreaseChangeIndex()
    case "SETIMU": atlasW.SetImuInitialized()
    case "CLEARMAP": atlasW.clearMap()
    case "CLEARATLAS": atlasW.clearAtlas()
    case "GETCUR":
        mcRegisterCurrent()
        out.append("GETCUR \(mcMapIndex(atlasW.GetCurrentMap())) id=\(atlasW.GetCurrentMap().GetId())")
    case "ADDCAM":
        let c = Pinhole([mcPF(t[1]), mcPF(t[2]), mcPF(t[3]), mcPF(t[4])])
        let r = atlasW.AddCamera(c)
        out.append("ADDCAM new=\(c.GetId()) -> \(r.GetId())")
    case "CHECKORDER": break
    default:
        fputs("unknown op \(t[0])\n", stderr); exit(1)
    }
}

fflush(stdout)
dup2(savedStdout, 1)

let swiftOut = mcWork + "/out_swift.txt"
try! (out.joined(separator: "\n") + "\n").write(toFile: swiftOut, atomically: true, encoding: .utf8)

// MARK: - compare

let cppLines = (try! String(contentsOfFile: cppOut, encoding: .utf8)).split(separator: "\n", omittingEmptySubsequences: false).map(String.init)
let swLines = (try! String(contentsOfFile: swiftOut, encoding: .utf8)).split(separator: "\n", omittingEmptySubsequences: false).map(String.init)

/// Shows the differing fields of two dump lines, with the floats decoded.
func mcExplain(_ a: String, _ b: String) -> String {
    let fa = a.split(separator: " "), fb = b.split(separator: " ")
    var parts: [String] = []
    for i in 0..<max(fa.count, fb.count) {
        let x = i < fa.count ? String(fa[i]) : "<none>", y = i < fb.count ? String(fb[i]) : "<none>"
        if x == y { continue }
        func dec(_ s: String) -> String {
            // every f%08x float token decoded as "f<hex>=<value>"
            var r = ""
            var rest = Substring(s)
            while let m = rest.range(of: #"f[0-9a-f]{8}"#, options: .regularExpression) {
                r += rest[..<m.lowerBound]
                let tok = rest[m]
                r += "\(tok)=\(Float(bitPattern: UInt32(tok.dropFirst(), radix: 16)!))"
                rest = rest[m.upperBound...]
            }
            return r + rest
        }
        parts.append("    C++:   \(dec(x))\n    Swift: \(dec(y))")
        if parts.count >= 4 { break }
    }
    return parts.joined(separator: "\n")
}

var nDiff = 0
var kinds: [String: Int] = [:]
for i in 0..<max(cppLines.count, swLines.count) {
    let a = i < cppLines.count ? cppLines[i] : "<missing>"
    let b = i < swLines.count ? swLines[i] : "<missing>"
    if a == b { continue }
    nDiff += 1
    let kind = String(a.split(separator: " ").first ?? "?")
    kinds[kind, default: 0] += 1
    if nDiff <= 12 {
        print("DIFF line \(i + 1) (\(a.split(separator: " ").prefix(3).joined(separator: " "))):")
        print(mcExplain(a, b))
    }
}
let nLines = max(cppLines.count, swLines.count)
let counts = Dictionary(grouping: cppLines, by: { String($0.split(separator: " ").first ?? "") }).mapValues { $0.count }
print("map check: compared \(nLines) dump lines: " + counts.keys.sorted().filter { !$0.isEmpty }.map { "\($0) \(counts[$0]!)" }.joined(separator: ", "))
if nDiff == 0 {
    print("MAP CHECK PASSED: all \(nLines) lines identical")
    exit(0)
} else {
    print("MAP CHECK FAILED: \(nDiff) of \(nLines) lines differ (" + kinds.keys.sorted().map { "\($0) \(kinds[$0]!)" }.joined(separator: ", ") + ")")
    exit(1)
}
