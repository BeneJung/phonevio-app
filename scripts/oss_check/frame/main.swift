//
//  main.swift  (scripts/oss_check/frame)
//  phonevio: verification of OrbSlamSwift unit "frame" (Frame.swift) against the ORIGINAL C++
//  ORB_SLAM3::Frame of the C++ ORB-SLAM3 build, through the oracle program oracle.cpp of this
//  folder (which this program runs).
//
//  Cases: every frame of --frames (the 16 test frames) and --per-rec frames of every recording in
//  --runs, each with the intrinsics and ORB settings of its recording's orbslam3.yaml, twice: with
//  zero distortion (4 zeros, as Tracking passes it) and with one synthetic distortion (cycling:
//  k1 k2 p1 p2 k3; k1 k2 p1 p2; k1 = 0 with k2 p1 p2 nonzero, where the C++ skips the
//  undistortion but ProjectPointDistort distorts). A few cases use other ORB settings, and one is
//  a featureless image (N = 0). Both sides decode nothing themselves: this program decodes the PNG
//  (8-bit grey as stored) and writes the bytes and all synthetic inputs (deterministic splitmix64)
//  to <work>/case_<k>.bin; the oracle and dumpCase below run the same steps:
//   1. Frame::mbInitialComputations = true; Frame(im, ts, extractor, voc, Pinhole, distCoef, bf,
//      thDepth, NULL, Calib): N, mnId, scale members, mK_, mDistCoef, mb, mbf, the statics (fx ...
//      invfy, image bounds, grid factors), Nleft / monoLeft ..., Calib, bias, mvKeys and mvKeysUn
//      (every float bit), descriptors, mvuRight / mvDepth / mvpMapPoints / mvbOutlier, the 64 x 48
//      grid cells in order;
//   2. ComputeBoW (twice): mBowVec (word ids, weight bits), mFeatVec (node ids, index lists);
//   3. GetFeaturesInArea for a grid of query points around and beyond the image and at keypoint
//      positions, radii 0 ... 150, level ranges (-1,-1) (0,-1) (1,3) (2,-1) (-1,2) (0,0) (5,7) (3,1);
//   4. a second frame with pPrevF = the first one (which has a velocity) and the statics kept;
//   5. SetPose, SetNewBias: mRwc, mOw, mRcw, mtcw (through the getters), GetImuPosition,
//      GetImuRotation, GetImuPose; inRefCoordinates; UnprojectStereo;
//   6. the copy constructor (everything again, incl. BoW and pose);
//   7. SetImuPoseVelocity on a copy;
//   8. isInFrustum and ProjectPointDistort for map points made by MapPoint(Pos, Map*, Frame*,
//      idxF) from a copy with another pose: points seen by keypoints at random depths, moved along
//      the viewing ray afterwards (SetWorldPos; distance test), behind the camera, with overridden normals, with z = 0 / -0 / tiny under the
//      identity pose, and viewing-cosine limits -1 ... 0.999. Every tracking field is compared
//      (the fields are preset to sentinels on both sides).
//  Every section is compared byte for byte; exit code 0 and "FRAME CHECK PASSED" only if all are
//  identical.
//
//  Build:  scripts/oss_check/frame/build.sh <OrbSlamSwift folder> <outdir>
//  Run:    <outdir>/frame_check [--frames frames.txt] [--per-rec K] [--runs code/runs]
//            [--voc ORBvoc.bin] [--work dir] [--oracle path]
//
//  This program uses a translation of ORB-SLAM3 and is therefore under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of
//  Zaragoza. DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez.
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

setvbuf(stdout, nil, _IOLBF, 0)

// MARK: arguments

let home = FileManager.default.homeDirectoryForCurrentUser.path
let checkDir = URL(fileURLWithPath: #filePath).deletingLastPathComponent()
var oraclePath = URL(fileURLWithPath: CommandLine.arguments[0]).deletingLastPathComponent().appendingPathComponent("frame_oracle").path
var vocPath = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../vocabulary/ORBvoc.bin").standardized.path
var framesFile: String? = nil
var runsDir = checkDir.appendingPathComponent("../../../../../code/runs").standardized.path
var perRec = 2
var workDir = NSTemporaryDirectory() + "frame_check_\(getpid())"
do {
    var a = Array(CommandLine.arguments.dropFirst())
    func next() -> String { if a.isEmpty { print("missing value"); exit(2) }; return a.removeFirst() }
    while !a.isEmpty {
        switch a.removeFirst() {
        case "--oracle": oraclePath = next()
        case "--voc": vocPath = next()
        case "--frames": framesFile = next()
        case "--runs": runsDir = next()
        case "--per-rec": perRec = Int(next())!
        case "--work": workDir = next()
        default:
            print("usage: frame_check [--frames frames.txt] [--per-rec K] [--runs dir] [--voc ORBvoc.bin] [--work dir] [--oracle path]")
            exit(1)
        }
    }
}
try? FileManager.default.createDirectory(atPath: workDir, withIntermediateDirectories: true)

var failures = 0
func fail(_ msg: String) { failures += 1; print("  FAIL: \(msg)") }
/// Problems found while stdout is muted (dumpCase); reported after it.
var deferredFailures: [String] = []

/// Runs body with stdout sent to /dev/null: ProjectPointDistort prints "Negative depth" as the C++
/// does (the oracle's copy of those lines is counted, not shown).
func muted<T>(_ body: () -> T) -> T {
    fflush(stdout)
    let saved = dup(1), devnull = open("/dev/null", O_WRONLY)
    dup2(devnull, 1)
    let r = body()
    fflush(stdout)
    dup2(saved, 1); close(saved); close(devnull)
    return r
}

// MARK: binary IO

struct Writer {
    var d = Data()
    mutating func i32(_ v: Int) { var x = Int32(truncatingIfNeeded: v).littleEndian; withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    mutating func f32(_ v: Float) { var x = v.bitPattern.littleEndian; withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    mutating func f64(_ v: Double) { var x = v.bitPattern.littleEndian; withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    mutating func bytes<C: Collection>(_ b: C) where C.Element == UInt8 { d.append(contentsOf: b) }
}

/// The section writer, mirror of oracle.cpp `Out`.
struct Out {
    var sections: [(name: String, rec: Int, data: [UInt8])] = []
    var name = "", rec = 0, cur: [UInt8] = []
    mutating func begin(_ n: String, _ recordSize: Int) { name = n; rec = recordSize; cur = [] }
    mutating func raw<T>(_ v: T) { withUnsafeBytes(of: v) { cur.append(contentsOf: $0) } }
    mutating func i(_ v: Int) { raw(Int32(truncatingIfNeeded: v)) }
    mutating func u(_ v: UInt32) { raw(v) }
    mutating func f(_ v: Float) { raw(v) }
    mutating func d(_ v: Double) { raw(v) }
    mutating func b(_ v: Bool) { cur.append(v ? 1 : 0) }
    mutating func v3(_ v: Vector3f) { f(v.x); f(v.y); f(v.z) }
    mutating func m3(_ m: Matrix3f) { for r in 0..<3 { for c in 0..<3 { f(m[r: r, c: c]) } } }
    mutating func se3(_ T: Sophus.SE3f) {
        let q = T.unit_quaternion()
        f(q.x); f(q.y); f(q.z); f(q.w); v3(T.translation())
    }
    mutating func kp(_ k: ORBKeyPoint) { f(k.x); f(k.y); f(k.size); f(k.angle); f(k.response); i(k.octave) }
    mutating func end() { sections.append((name, rec, cur)) }
}

func readSections(_ path: String) -> [(name: String, rec: Int, data: [UInt8])]? {
    guard let data = FileManager.default.contents(atPath: path) else { return nil }
    let b = [UInt8](data)
    var off = 0
    func i32() -> Int { defer { off += 4 }; return Int(Int32(bitPattern: UInt32(b[off]) | UInt32(b[off + 1]) << 8 | UInt32(b[off + 2]) << 16 | UInt32(b[off + 3]) << 24)) }
    var out: [(String, Int, [UInt8])] = []
    while off < b.count {
        let l = i32()
        let name = String(decoding: b[off..<(off + l)], as: UTF8.self); off += l
        let rec = i32()
        let n = i32()
        out.append((name, rec, Array(b[off..<(off + n)]))); off += n
    }
    return out
}

/// The fields of one record of the sections with fixed records, for the report.
func describe(_ section: String, _ a: ArraySlice<UInt8>) -> String {
    let b = Array(a)
    func f(_ o: Int) -> String {
        let u = UInt32(b[o]) | UInt32(b[o + 1]) << 8 | UInt32(b[o + 2]) << 16 | UInt32(b[o + 3]) << 24
        return String(format: "%.9g", Float(bitPattern: u))
    }
    func i(_ o: Int) -> Int { Int(Int32(bitPattern: UInt32(b[o]) | UInt32(b[o + 1]) << 8 | UInt32(b[o + 2]) << 16 | UInt32(b[o + 3]) << 24)) }
    if section.hasSuffix(".keys") || section.hasSuffix(".keysun") {
        return "x \(f(0)) y \(f(4)) size \(f(8)) angle \(f(12)) response \(f(16)) octave \(i(20))"
    }
    if section.hasSuffix(".frustum") {
        return "isInFrustum \(b[0]) inView \(b[1]) projX \(f(2)) projY \(f(6)) projXR \(f(10)) depth \(f(14)) level \(i(18)) viewCos \(f(22)) maxD \(f(26)) minD \(f(30)) normal \(f(34)) \(f(38)) \(f(42)) | ProjectPointDistort \(b[46]) kp \(f(47)) \(f(51)) u \(f(55)) v \(f(59))"
    }
    return hex(a)
}

func hex(_ a: ArraySlice<UInt8>) -> String { a.map { String(format: "%02x", $0) }.joined() }
/// Reads a record as float bits (4-byte words) for the report.
func floats(_ a: ArraySlice<UInt8>) -> String {
    var s: [String] = []
    var i = a.startIndex
    while i + 4 <= a.endIndex {
        let u = UInt32(a[i]) | UInt32(a[i + 1]) << 8 | UInt32(a[i + 2]) << 16 | UInt32(a[i + 3]) << 24
        s.append(String(format: "%.9g", Float(bitPattern: u)))
        i += 4
    }
    return s.joined(separator: " ")
}

// MARK: inputs

func grayImage(_ url: URL) -> (data: [UInt8], width: Int, height: Int)? {
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpace(name: CGColorSpace.genericGrayGamma2_2)!, bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? (buf, w, h) : nil
}

/// The values a case needs from orbslam3.yaml (plain "key: value" lines).
func readYaml(_ path: String) -> [String: String] {
    var m: [String: String] = [:]
    guard let t = try? String(contentsOfFile: path, encoding: .utf8) else { return m }
    for l in t.split(separator: "\n") {
        let parts = l.split(separator: ":", maxSplits: 1)
        if parts.count == 2 { m[String(parts[0]).trimmingCharacters(in: .whitespaces)] = String(parts[1]).trimmingCharacters(in: .whitespaces) }
    }
    return m
}

struct SplitMix {
    var s: UInt64
    mutating func next() -> UInt64 { s &+= 0x9E3779B97F4A7C15; var z = s; z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9; z = (z ^ (z >> 27)) &* 0x94D049BB133111EB; return z ^ (z >> 31) }
    /// Uniform Float in [a, b).
    mutating func uf(_ a: Float, _ b: Float) -> Float { a + (b - a) * Float(Double(next() >> 11) / Double(1 << 53)) }
    mutating func ui(_ n: Int) -> Int { Int(next() % UInt64(n)) }
}

struct Query { var x: Float, y: Float, r: Float, minL: Int, maxL: Int }
struct MPSpec { var p: Vector3f; var idxF: Int; var hasNormal: Bool; var n: Vector3f; var cosLimit: Float; var poseSel: Int; var hasMove = false; var q = Vector3f(repeating: 0) }

struct Case {
    var label = ""
    var img: [UInt8] = [], w = 0, h = 0
    var nFeatures = 1500, scaleFactor: Float = 1.2, nLevels = 8, iniTh = 20, minTh = 7
    var fx: Float = 0, fy: Float = 0, cx: Float = 0, cy: Float = 0
    var dist: [Float] = []
    var bf: Float = 0, thDepth: Float = 0
    var ts: Double = 0
    var TA = Sophus.SE3f(), TB = Sophus.SE3f(), Tbc = Sophus.SE3f()
    var TAq: [Float] = [], TBq: [Float] = [], Tbcq: [Float] = []
    var ng: Float = 0, na: Float = 0, ngw: Float = 0, naw: Float = 0
    var Rwb = Matrix3f.identity, twb = Vector3f(repeating: 0), Vwb = Vector3f(repeating: 0), vel = Vector3f(repeating: 0)
    var bias: [Float] = []
    var queries: [Query] = []
    var mps: [MPSpec] = []
    var refs: [Vector3f] = []
}

/// Random rotation of angle < maxAngle as normalised quaternion floats (x, y, z, w).
func randomQuat(_ rng: inout SplitMix, _ maxAngle: Float) -> [Float] {
    var ax = Vector3f(rng.uf(-1, 1), rng.uf(-1, 1), rng.uf(-1, 1))
    let l = (ax.x * ax.x + ax.y * ax.y + ax.z * ax.z).squareRoot()
    ax = Vector3f(ax.x / l, ax.y / l, ax.z / l)
    let ang = rng.uf(0, maxAngle)
    let s = sin(ang / 2)
    return [ax.x * s, ax.y * s, ax.z * s, cos(ang / 2)]
}
func se3(_ q: [Float]) -> Sophus.SE3f {
    Sophus.SE3f(Quaternionf(w: q[3], x: q[0], y: q[1], z: q[2]), Vector3f(q[4], q[5], q[6]))
}

// MARK: case list

// frames.txt lines that are not absolute are relative to the folder that holds app/ and code/
func framePath(_ p: String) -> String { p.hasPrefix("/") ? p : URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../../..").standardized.path + "/" + p }
var framePaths: [String] = []
if let f = framesFile {
    guard let text = try? String(contentsOfFile: f, encoding: .utf8) else { print("cannot read \(f)"); exit(2) }
    framePaths += text.split(separator: "\n").map { String($0).trimmingCharacters(in: .whitespaces) }.filter { !$0.isEmpty }.map(framePath)
}
let recs = ["advio-15", "iphone-lego1", "iphone-lego2", "iphone-lego3", "iphone-pots1", "iphone-pots2", "9559250e9a", "76f5cdbb01"]
if perRec > 0 {
    for rec in recs {
        let dir = runsDir + "/\(rec)/euroc/mav0/cam0/data"
        guard let names = try? FileManager.default.contentsOfDirectory(atPath: dir) else { print("  (no recording \(rec))"); continue }
        let pngs = names.filter { $0.hasSuffix(".png") }.sorted()
        if pngs.isEmpty { continue }
        for k in 0..<perRec { framePaths.append(dir + "/" + pngs[(2 * k + 1) * pngs.count / (2 * perRec) + 3]) }
    }
}
if framePaths.isEmpty { print("no frames (use --frames / --runs)"); exit(2) }

var rng = SplitMix(s: 20261203)
var cases: [Case] = []
let distVariants: [(String, [Float])] = [
    ("k5", [-0.28, 0.072, 0.0008, -0.0012, 0.011]),
    ("k4", [0.12, -0.25, -0.0005, 0.0009]),
    ("k1=0", [0.0, 0.05, 0.0004, -0.0007]),
]

func makeCase(_ label: String, _ img: [UInt8], _ w: Int, _ h: Int, _ y: [String: String], _ dist: [Float], altORB: Bool) -> Case {
    var c = Case()
    c.label = label
    c.img = img; c.w = w; c.h = h
    func fl(_ k: String, _ d: Float) -> Float { Float(y[k] ?? "") ?? d }
    func it(_ k: String, _ d: Int) -> Int { Int(y[k] ?? "") ?? d }
    c.fx = fl("Camera1.fx", 450); c.fy = fl("Camera1.fy", 450); c.cx = fl("Camera1.cx", Float(w) / 2); c.cy = fl("Camera1.cy", Float(h) / 2)
    c.nFeatures = it("ORBextractor.nFeatures", 1500); c.scaleFactor = fl("ORBextractor.scaleFactor", 1.2)
    c.nLevels = it("ORBextractor.nLevels", 8); c.iniTh = it("ORBextractor.iniThFAST", 20); c.minTh = it("ORBextractor.minThFAST", 7)
    if altORB { c.nFeatures = 1000; c.scaleFactor = 1.25; c.nLevels = 6; c.iniTh = 25; c.minTh = 9 }
    c.dist = dist
    c.bf = rng.ui(2) == 0 ? 0 : rng.uf(10, 60)
    c.thDepth = rng.uf(0, 40)
    c.ts = Double(rng.next() % 100_000_000) / 1000.0
    c.TAq = randomQuat(&rng, 0.6) + [rng.uf(-1, 1), rng.uf(-1, 1), rng.uf(-1, 1)]
    // TB = small motion away from TA
    let dq = randomQuat(&rng, 0.15)
    c.TA = se3(c.TAq)
    let TBtmp = Sophus.SE3f(Quaternionf(w: dq[3], x: dq[0], y: dq[1], z: dq[2]), Vector3f(rng.uf(-0.3, 0.3), rng.uf(-0.3, 0.3), rng.uf(-0.3, 0.3))) * c.TA
    let qb = TBtmp.unit_quaternion(), tb = TBtmp.translation()
    c.TBq = [qb.x, qb.y, qb.z, qb.w, tb.x, tb.y, tb.z]
    c.TB = se3(c.TBq)
    c.Tbcq = randomQuat(&rng, 3.1) + [rng.uf(-0.1, 0.1), rng.uf(-0.1, 0.1), rng.uf(-0.1, 0.1)]
    c.Tbc = se3(c.Tbcq)
    c.ng = rng.uf(1e-4, 1e-2); c.na = rng.uf(1e-3, 1e-1); c.ngw = rng.uf(1e-6, 1e-4); c.naw = rng.uf(1e-5, 1e-3)
    c.Rwb = Sophus.SO3f(Quaternionf(w: 0, x: 0, y: 0, z: 1)).matrix()
    let rq = randomQuat(&rng, 3.1)
    c.Rwb = Sophus.SO3f(Quaternionf(w: rq[3], x: rq[0], y: rq[1], z: rq[2])).matrix()
    c.twb = Vector3f(rng.uf(-3, 3), rng.uf(-3, 3), rng.uf(-3, 3))
    c.Vwb = Vector3f(rng.uf(-1, 1), rng.uf(-1, 1), rng.uf(-1, 1))
    c.vel = Vector3f(rng.uf(-1, 1), rng.uf(-1, 1), rng.uf(-1, 1))
    c.bias = (0..<6).map { _ in rng.uf(-0.05, 0.05) }
    // queries: a grid around and beyond the image
    let levels: [(Int, Int)] = [(-1, -1), (0, -1), (1, 3), (2, -1), (-1, 2), (0, 0), (5, 7), (3, 1)]
    let radii: [Float] = [0, 2.5, 10, 33.3, 150]
    for gx in 0..<9 {
        for gy in 0..<7 {
            let x = -40 + Float(gx) * (Float(w) + 80) / 8 + rng.uf(-3, 3)
            let yq = -40 + Float(gy) * (Float(h) + 80) / 6 + rng.uf(-3, 3)
            for r in radii {
                let lv = levels[rng.ui(levels.count)]
                c.queries.append(Query(x: x, y: yq, r: r, minL: lv.0, maxL: lv.1))
            }
        }
    }
    c.refs = (0..<10).map { _ in Vector3f(rng.uf(-5, 5), rng.uf(-5, 5), rng.uf(-5, 5)) }
    return c
}

/// Queries at keypoint positions and map point specs need N and the keypoints (from the Swift
/// frame, identical to the C++ ones if the earlier sections pass; the oracle reads them from the file).
func addKeypointInputs(_ c: inout Case, _ F: Frame) {
    let N = F.N
    if N == 0 { return }
    let levels: [(Int, Int)] = [(-1, -1), (0, -1), (1, 3), (2, -1), (-1, 2), (0, 0)]
    var i = 0
    while i < N {
        let k = F.mvKeysUn[i]
        for r: Float in [0, 1, 4.7] {
            let lv = levels[rng.ui(levels.count)]
            c.queries.append(Query(x: k.x, y: k.y, r: r, minL: lv.0, maxL: lv.1))
        }
        c.queries.append(Query(x: k.x + 3, y: k.y, r: 3, minL: -1, maxL: -1))
        c.queries.append(Query(x: k.x, y: k.y - 2, r: 2, minL: -1, maxL: -1))
        i += 11
    }
    // map points
    let TBinv = c.TB.inverse(), TAinv = c.TA.inverse()
    let step = max(1, N / 90)
    var j = 0
    var idx = 0
    while idx < N {
        let k = F.mvKeysUn[idx]
        let d = rng.uf(0.3, 12)
        let kind = j % 7
        let Pc = Vector3f((k.x - c.cx) / c.fx * d, (k.y - c.cy) / c.fy * d, d)
        var s = MPSpec(p: TBinv * Pc, idxF: idx, hasNormal: false, n: Vector3f(repeating: 0), cosLimit: 0.5, poseSel: 0)
        switch kind {
        case 2:  // moved along the ray of camera A after creation (SetWorldPos): distance test
            let OwA = TAinv.translation()
            let f: Float = [0.05, 0.5, 0.75, 1.3, 2, 8][rng.ui(6)]
            s.hasMove = true
            s.q = OwA + (s.p - OwA) * f
        case 1:
            s.hasNormal = true
            s.n = Vector3f(rng.uf(-1, 1), rng.uf(-1, 1), rng.uf(-1, 1))
        case 3:
            s.p = TAinv * Vector3f(rng.uf(-2, 2), rng.uf(-2, 2), -rng.uf(0, 5))
        case 4:
            let zs: [Float] = [0, -0.0, 1e-30, 1e-3, d, -1e-20]
            s.poseSel = 1
            s.p = Vector3f(rng.uf(-1, 1), rng.uf(-1, 1), zs[rng.ui(zs.count)])
        case 5:
            s.cosLimit = [-1, 0.5, 0.9, 0.999, 0.8][rng.ui(5)]
        case 6:
            s.p = TBinv * Vector3f(rng.uf(-30, 30), rng.uf(-30, 30), rng.uf(0.5, 30))
        default: break
        }
        c.mps.append(s)
        j += 1
        idx += step
    }
}

func writeCase(_ c: Case, _ k: Int) {
    var w = Writer()
    w.i32(c.w); w.i32(c.h); w.bytes(c.img)
    w.i32(c.nFeatures); w.f32(c.scaleFactor); w.i32(c.nLevels); w.i32(c.iniTh); w.i32(c.minTh)
    w.f32(c.fx); w.f32(c.fy); w.f32(c.cx); w.f32(c.cy)
    w.i32(c.dist.count); for v in c.dist { w.f32(v) }
    w.f32(c.bf); w.f32(c.thDepth); w.f64(c.ts)
    for v in c.TAq { w.f32(v) }
    for v in c.TBq { w.f32(v) }
    for v in c.Tbcq { w.f32(v) }
    w.f32(c.ng); w.f32(c.na); w.f32(c.ngw); w.f32(c.naw)
    for r in 0..<3 { for cc in 0..<3 { w.f32(c.Rwb[r: r, c: cc]) } }
    for v in [c.twb, c.Vwb, c.vel] { w.f32(v.x); w.f32(v.y); w.f32(v.z) }
    for v in c.bias { w.f32(v) }
    w.i32(c.queries.count)
    for q in c.queries { w.f32(q.x); w.f32(q.y); w.f32(q.r); w.i32(q.minL); w.i32(q.maxL) }
    w.i32(c.mps.count)
    for m in c.mps {
        w.f32(m.p.x); w.f32(m.p.y); w.f32(m.p.z); w.i32(m.idxF); w.i32(m.hasNormal ? 1 : 0)
        w.f32(m.n.x); w.f32(m.n.y); w.f32(m.n.z); w.f32(m.cosLimit); w.i32(m.poseSel)
        w.i32(m.hasMove ? 1 : 0); w.f32(m.q.x); w.f32(m.q.y); w.f32(m.q.z)
    }
    w.i32(c.refs.count)
    for p in c.refs { w.f32(p.x); w.f32(p.y); w.f32(p.z) }
    try! w.d.write(to: URL(fileURLWithPath: workDir + "/case_\(k).bin"))
}

// MARK: the Swift side (mirror of oracle.cpp runCase)

func dumpCalib(_ o: inout Out, _ c: IMU.Calib) {
    o.se3(c.mTcb); o.se3(c.mTbc)
    for k in 0..<6 { o.f(c.Cov[k]) }
    for k in 0..<6 { o.f(c.CovWalk[k]) }
    o.b(c.mbIsSet)
}

func dumpPose(_ o: inout Out, _ tag: String, _ F: Frame) {
    o.begin(tag + ".pose", 0)
    o.b(F.HasPose())
    if F.HasPose() {
        o.se3(F.GetPose())
        o.m3(F.GetRwc()); o.v3(F.GetOw()); o.v3(F.GetCameraCenter()); o.m3(F.GetRotationInverse())
        o.v3(F.GetImuPosition()); o.m3(F.GetImuRotation()); o.se3(F.GetImuPose())
    }
    o.b(F.isSet())
    o.b(F.HasVelocity())
    if F.HasVelocity() { o.v3(F.GetVelocity()) }
    o.end()
}

func dumpFrame(_ o: inout Out, _ tag: String, _ F: Frame) {
    o.begin(tag + ".scalars", 0)
    o.i(F.N); o.i(F.mnId); o.i(F.mnScaleLevels); o.f(F.mfScaleFactor); o.f(F.mfLogScaleFactor)
    o.f(F.mbf); o.f(F.mThDepth); o.d(F.mTimeStamp); o.i(F.monoLeft)
    o.b(F.imuIsPreintegrated())
    o.b(F.mpPrevFrame != nil); o.b(F.mpcpi == nil); o.b(F.mpImuPreintegrated == nil)
    o.b(F.mpImuPreintegratedFrame == nil); o.b(F.mpReferenceKF == nil)
    o.m3(F.mK_)
    o.i(F.mDistCoef.count)
    for v in F.mDistCoef { o.f(v) }
    o.f(Frame.fx); o.f(Frame.fy); o.f(Frame.cx); o.f(Frame.cy); o.f(Frame.invfx); o.f(Frame.invfy)
    o.f(Frame.mnMinX); o.f(Frame.mnMaxX); o.f(Frame.mnMinY); o.f(Frame.mnMaxY)
    o.f(Frame.mfGridElementWidthInv); o.f(Frame.mfGridElementHeightInv); o.b(Frame.mbInitialComputations)
    if F.N > 0 { o.f(F.mb); o.i(F.mnCloseMPs); o.i(F.Nleft); o.i(F.Nright); o.i(F.monoRight) }
    dumpCalib(&o, F.mImuCalib)
    o.f(F.mImuBias.bax); o.f(F.mImuBias.bay); o.f(F.mImuBias.baz)
    o.f(F.mImuBias.bwx); o.f(F.mImuBias.bwy); o.f(F.mImuBias.bwz)
    o.end()

    o.begin(tag + ".scales", 0)
    o.i(F.mvScaleFactors.count)
    for v in F.mvScaleFactors { o.f(v) }
    for v in F.mvInvScaleFactors { o.f(v) }
    for v in F.mvLevelSigma2 { o.f(v) }
    for v in F.mvInvLevelSigma2 { o.f(v) }
    o.end()

    o.begin(tag + ".keys", 24)
    for k in F.mvKeys { o.kp(k) }
    o.end()
    o.begin(tag + ".keysun", 24)
    for k in F.mvKeysUn { o.kp(k) }
    o.end()
    o.begin(tag + ".desc", 32)
    if F.N > 0 { o.cur.append(contentsOf: F.mDescriptors) }
    o.end()

    o.begin(tag + ".stereo", 0)
    o.i(F.mvuRight.count); for v in F.mvuRight { o.f(v) }
    o.i(F.mvDepth.count); for v in F.mvDepth { o.f(v) }
    o.i(F.mvpMapPoints.count); for p in F.mvpMapPoints { o.b(p == nil) }
    o.i(F.mvbOutlier.count); for v in F.mvbOutlier { o.b(v) }
    o.end()

    o.begin(tag + ".grid", 0)
    if F.mGrid.count != FRAME_GRID_COLS * FRAME_GRID_ROWS {
        deferredFailures.append("\(tag).mGrid has \(F.mGrid.count) cells, not \(FRAME_GRID_COLS * FRAME_GRID_ROWS) (the C++ grid is a fixed array)")
    }
    for i in 0..<FRAME_GRID_COLS {
        for j in 0..<FRAME_GRID_ROWS {
            let cell = F.mGrid.count == FRAME_GRID_COLS * FRAME_GRID_ROWS ? F.mGrid[i * FRAME_GRID_ROWS + j] : []
            o.i(cell.count)
            for idx in cell { o.i(idx) }
        }
    }
    o.end()
}

func dumpBow(_ o: inout Out, _ tag: String, _ F: Frame) {
    o.begin(tag + ".bow", 0)
    o.i(F.mBowVec.count)
    for e in 0..<F.mBowVec.count { o.u(UInt32(F.mBowVec.keys[e])); o.d(F.mBowVec.values[e]) }
    o.i(F.mFeatVec.count)
    for e in 0..<F.mFeatVec.count {
        o.u(UInt32(F.mFeatVec.keys[e])); o.i(F.mFeatVec.values[e].count)
        for x in F.mFeatVec.values[e] { o.u(UInt32(x)) }
    }
    o.end()
}

/// Coverage statistics of the frustum test (printed sorted).
var frustumOutcomes: [String: Int] = [:]
/// ProjectPointDistort results with a nonzero k1 / zero k1 (statistics).
var distortCounts = (withK1: 0, withoutK1: 0)

/// runCase of oracle.cpp, on the Swift port. F1 is built by the caller (it fixes the inputs).
func dumpCase(_ c: Case, _ F1: Frame, _ extractor: ORBExtractor, _ voc: ORBVocabulary, _ cam: Pinhole, _ calib: IMU.Calib) -> Out {
    var o = Out()
    let im = OrbGrayImage(width: c.w, height: c.h, pixels: c.img)
    dumpFrame(&o, "F1", F1)
    F1.ComputeBoW()
    F1.ComputeBoW()
    dumpBow(&o, "F1", F1)
    o.begin("F1.area", 0)
    let gridOK = F1.mGrid.count == FRAME_GRID_COLS * FRAME_GRID_ROWS
    for q in c.queries {
        let v = gridOK ? F1.GetFeaturesInArea(q.x, q.y, q.r, q.minL, q.maxL) : []
        o.i(v.count)
        for x in v { o.i(x) }
    }
    o.end()
    F1.SetVelocity(c.vel)
    let F2 = Frame(im, c.ts + 0.0333, extractor, voc, cam, c.dist, c.bf, c.thDepth, F1, calib)
    dumpFrame(&o, "F2", F2)
    dumpPose(&o, "F2", F2)
    F1.SetPose(c.TA)
    let b = IMU.Bias(c.bias[0], c.bias[1], c.bias[2], c.bias[3], c.bias[4], c.bias[5])
    F1.SetNewBias(b)
    dumpPose(&o, "F1", F1)
    o.begin("F1.ref", 0)
    for p in c.refs { o.v3(F1.inRefCoordinates(p)) }
    if F1.N > 0 {
        var x3D = Vector3f(-5, -6, -7)
        o.b(F1.UnprojectStereo(0, &x3D)); o.v3(x3D)
    }
    o.end()
    let Fc = F1.copy()
    dumpFrame(&o, "Fc", Fc)
    dumpBow(&o, "Fc", Fc)
    dumpPose(&o, "Fc", Fc)
    let Fi = F1.copy()
    Fi.SetImuPoseVelocity(c.Rwb, c.twb, c.Vwb)
    dumpPose(&o, "Fi", Fi)
    if F1.N > 0 {
        let FB = F1.copy(); FB.SetPose(c.TB)
        let FI = F1.copy(); FI.SetPose(Sophus.SE3f())
        let pMap = Map()
        o.begin("F1.frustum", 63)
        for m in c.mps {
            let pMP = MapPoint(m.p, pMap, FB, m.idxF)
            if m.hasNormal { pMP.SetNormalVector(m.n) }
            if m.hasMove { pMP.SetWorldPos(m.q) }
            pMP.mbTrackInView = true; pMP.mTrackProjX = -7; pMP.mTrackProjY = -7; pMP.mTrackProjXR = -7
            pMP.mTrackDepth = -7; pMP.mnTrackScaleLevel = -7; pMP.mTrackViewCos = -7
            let T = m.poseSel == 0 ? F1 : FI
            let r = T.isInFrustum(pMP, m.cosLimit)
            // coverage statistics only (which test of isInFrustum decided)
            if r { frustumOutcomes["in frustum, level \(pMP.mnTrackScaleLevel)", default: 0] += 1 }
            else if pMP.mTrackProjX == -1 && pMP.mTrackProjY == -1 { frustumOutcomes["out: depth < 0 or outside the image", default: 0] += 1 }
            else {
                let dist = eigenNorm(pMP.GetWorldPos() - T.GetOw())
                let reason = dist < pMP.GetMinDistanceInvariance() || dist > pMP.GetMaxDistanceInvariance() ? "distance" : "viewing angle"
                frustumOutcomes["out: \(reason)", default: 0] += 1
            }
            o.b(r); o.b(pMP.mbTrackInView); o.f(pMP.mTrackProjX); o.f(pMP.mTrackProjY); o.f(pMP.mTrackProjXR)
            o.f(pMP.mTrackDepth); o.i(pMP.mnTrackScaleLevel); o.f(pMP.mTrackViewCos)
            o.f(pMP.GetMaxDistanceInvariance()); o.f(pMP.GetMinDistanceInvariance()); o.v3(pMP.GetNormal())
            var kp = Point2f(-9, -9); var u: Float = -9, v: Float = -9
            let r2 = T.ProjectPointDistort(pMP, &kp, &u, &v)
            if r2 { if c.dist[0] != 0 { distortCounts.withK1 += 1 } else if c.dist.contains(where: { $0 != 0 }) { distortCounts.withoutK1 += 1 } }
            o.b(r2); o.f(kp.x); o.f(kp.y); o.f(u); o.f(v)
        }
        o.end()
    }
    return o
}

// MARK: run

print("== frame check: \(framePaths.count) frames, vocabulary \(vocPath)")
let voc = ORBVocabulary()
if !voc.loadFromBinaryFile(vocPath) { print("cannot load \(vocPath)"); exit(2) }

var built: [(Case, Frame, ORBExtractor, Pinhole, IMU.Calib)] = []
func buildF1(_ c: Case) -> (Frame, ORBExtractor, Pinhole, IMU.Calib) {
    let extractor = ORBExtractor(nFeatures: c.nFeatures, scaleFactor: c.scaleFactor, nLevels: c.nLevels, iniThFAST: c.iniTh, minThFAST: c.minTh)
    let cam = Pinhole([c.fx, c.fy, c.cx, c.cy])
    let calib = IMU.Calib(c.Tbc, c.ng, c.na, c.ngw, c.naw)
    Frame.mbInitialComputations = true
    let F1 = Frame(OrbGrayImage(width: c.w, height: c.h, pixels: c.img), c.ts, extractor, voc, cam, c.dist, c.bf, c.thDepth, nil, calib)
    return (F1, extractor, cam, calib)
}

// Build all cases first (the inputs that depend on the keypoints need the Swift F1), write them,
// run the oracle once, then rebuild every case in the same order as the oracle (the static
// members and Frame::nNextId evolve identically) and compare.
var allCases: [Case] = []
for (fi, p) in framePaths.enumerated() {
    guard let g = grayImage(URL(fileURLWithPath: p)) else { print("cannot read \(p)"); exit(2) }
    let comps = p.split(separator: "/").map(String.init)
    let rec = comps.firstIndex(of: "euroc").map { comps[$0 - 1] } ?? "?"
    let yamlPath = runsDir + "/\(rec)/orbslam3.yaml"
    let y = readYaml(yamlPath)
    if y.isEmpty { print("  (no settings \(yamlPath); defaults used)") }
    let name = "\(rec)/\(comps.last ?? p)"
    let v = distVariants[fi % distVariants.count]
    allCases.append(makeCase(name + " dist=0", g.data, g.width, g.height, y, [0, 0, 0, 0], altORB: false))
    allCases.append(makeCase(name + " dist=" + v.0, g.data, g.width, g.height, y, v.1, altORB: fi % 9 == 4))
}
do {  // a featureless image: N = 0
    let w = 640, h = 480
    var img = [UInt8](repeating: 0, count: w * h)
    for yy in 0..<h { for xx in 0..<w { img[yy * w + xx] = UInt8(xx * 255 / (w - 1)) } }
    allCases.append(makeCase("featureless gradient dist=k5", img, w, h, [:], distVariants[0].1, altORB: false))
    allCases.append(makeCase("featureless gradient dist=0", img, w, h, [:], [0, 0, 0, 0], altORB: false))
}

// Keypoint-dependent inputs from a first Swift pass (separate process state does not matter here:
// only the keypoint coordinates are used, and they do not depend on the statics).
for k in 0..<allCases.count {
    let (F1, _, _, _) = buildF1(allCases[k])
    addKeypointInputs(&allCases[k], F1)
    writeCase(allCases[k], k)
}
// Fresh counters for the compared pass, as in the oracle process.
Frame.nNextId = 0
MapPoint.nNextId = 0

print("  running the oracle on \(allCases.count) cases ...")
do {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: oraclePath)
    p.arguments = [vocPath, workDir, String(allCases.count)]
    let pipe = Pipe()
    p.standardOutput = pipe
    do { try p.run() } catch { print("cannot run oracle \(oraclePath): \(error)"); exit(3) }
    let out = pipe.fileHandleForReading.readDataToEndOfFile()
    p.waitUntilExit()
    if p.terminationStatus != 0 { print("oracle failed (\(p.terminationStatus))"); exit(3) }
    let s = String(decoding: out, as: UTF8.self)
    let neg = s.components(separatedBy: "Negative depth").count - 1
    print("  oracle: \(s.split(separator: "\n").last ?? "") (\(neg) 'Negative depth' lines)")
}

var nSections = 0, nSame = 0
var stats = (keys: 0, inFrustum: 0, frustumTests: 0, area: 0, areaHits: 0, cases: 0)
for (k, c) in allCases.enumerated() {
    let (F1, extractor, cam, calib) = buildF1(c)
    let o = muted { dumpCase(c, F1, extractor, voc, cam, calib) }
    for m in deferredFailures { fail("case \(k) \(c.label): \(m)") }
    deferredFailures = []
    guard let cpp = readSections(workDir + "/cpp_\(k).bin") else { fail("no oracle output for case \(k)"); continue }
    var caseOK = true
    if cpp.count != o.sections.count || zip(cpp, o.sections).contains(where: { $0.0.name != $0.1.name }) {
        fail("case \(k) \(c.label): section lists differ: cpp \(cpp.map { $0.name }) swift \(o.sections.map { $0.name })")
        continue
    }
    for (a, b) in zip(cpp, o.sections) {
        nSections += 1
        if a.data == b.data { nSame += 1; continue }
        caseOK = false
        var i = 0
        while i < min(a.data.count, b.data.count) && a.data[i] == b.data[i] { i += 1 }
        var msg = "case \(k) \(c.label): \(a.name) differs (cpp \(a.data.count) bytes, swift \(b.data.count)), first at byte \(i)"
        if a.rec > 0 {
            let r = i / a.rec
            var nd = 0
            for rr in 0..<(min(a.data.count, b.data.count) / a.rec) where a.data[(rr * a.rec)..<((rr + 1) * a.rec)] != b.data[(rr * a.rec)..<((rr + 1) * a.rec)] { nd += 1 }
            msg += ", record \(r), \(nd) records differ"
            if (r + 1) * a.rec <= a.data.count && (r + 1) * b.rec <= b.data.count {
                msg += "\n      cpp   \(describe(a.name, a.data[(r * a.rec)..<((r + 1) * a.rec)]))\n      swift \(describe(b.name, b.data[(r * b.rec)..<((r + 1) * b.rec)]))"
            }
        } else {
            let lo = max(0, i - 8) & ~3
            msg += "\n      cpp   \(hex(a.data[lo..<min(a.data.count, lo + 40)]))\n      swift \(hex(b.data[lo..<min(b.data.count, lo + 40)]))"
            msg += "\n      cpp   \(floats(a.data[lo..<min(a.data.count, lo + 40)]))\n      swift \(floats(b.data[lo..<min(b.data.count, lo + 40)]))"
        }
        fail(msg)
    }
    stats.cases += 1
    stats.keys += F1.N
    stats.area += c.queries.count
    if let s = o.sections.first(where: { $0.name == "F1.area" }) { stats.areaHits += (s.data.count - 4 * c.queries.count) / 4 }
    if let s = o.sections.first(where: { $0.name == "F1.frustum" }) {
        let rec = 2 + 4 * 4 + 4 + 4 + 4 * 2 + 12 + 1 + 16  // 63 bytes per map point
        stats.frustumTests += s.data.count / rec
        for r in 0..<(s.data.count / rec) where s.data[r * rec] == 1 { stats.inFrustum += 1 }
    }
    print("  case \(k) \(c.label): N \(F1.N), \(c.queries.count) area queries, \(c.mps.count) map points: \(caseOK ? "identical" : "DIFFERENT")")
}

print("== summary: \(stats.cases) cases, \(stats.keys) keypoints, \(stats.area) area queries (\(stats.areaHits) indices), \(stats.frustumTests) frustum tests (\(stats.inFrustum) in frustum); sections identical \(nSame)/\(nSections)")
for k in frustumOutcomes.keys.sorted() { print("  isInFrustum \(k): \(frustumOutcomes[k]!)") }
print("  ProjectPointDistort true with distortion: k1 != 0 \(distortCounts.withK1), k1 == 0 and k2/p1/p2 != 0 \(distortCounts.withoutK1)")
if failures == 0 && nSame == nSections {
    print("FRAME CHECK PASSED (everything bit-identical)")
    exit(0)
} else {
    print("FRAME CHECK FAILED (\(failures) failures)")
    exit(1)
}
