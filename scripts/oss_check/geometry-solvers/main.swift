//
//  main.swift  (scripts/oss_check/geometry-solvers)
//  phonevio: Swift check of OrbSlamSwift unit "geometry-solvers" (TwoViewReconstruction.swift,
//  MLPnPsolver.swift, Sim3Solver.swift) against the ORIGINAL ORB-SLAM3 C++ (oracle.cpp).
//
//  gs_check <outdir>  reads <outdir>/twoview.bin, mlpnp.bin, sim3.bin (written by gs_oracle from real
//  frames, real keypoints and SearchForInitialization matches, and synthetic map points), rebuilds the
//  same Frames / KeyFrames / MapPoints in Swift, runs the Swift classes with the same DUtils::Random
//  seeds and compares. Build and run with build.sh / run.sh in this folder.
//
//  What is compared and how (every line of the report names its class):
//   EXACT (bit for bit, any difference fails) - everything that is defined in the C++:
//     TwoViewReconstruction: Reconstruct (success flag, T21, vbTriangulated, vP3D), the RANSAC sets,
//     FindHomography / FindFundamental (score, H / F, inliers), the H-vs-F choice, Normalize, every
//     RANSAC iteration (ComputeH21 / ComputeF21 hypotheses, CheckHomography / CheckFundamental scores and
//     inlier counts), CheckHomography / CheckFundamental / H.inverse() / E = K^T F K / DecomposeE /
//     CheckRT / ReconstructF / ReconstructH given the C++ hypotheses;
//     MLPnPsolver: parameters, bearing vectors, every iterate call (flags, counts, inliers, Tout),
//     computePose on all / inlier / random 6-point sets, rot2rodrigues, rodrigues2rot;
//     Sim3Solver: constructor data, every iterate call (flags, counts, inliers, T12, estimates), find(),
//     ComputeCentroid, ComputeSim3 (R12, s12, t12, T12, T21; also s12 / t12 / T12 / T21 given the C++
//     R12), CheckInliers given the C++ T12 / T21.
//   Not compared: FindHomography's H21 when the C++ score stays 0 (no hypothesis beats 0, so the C++
//     never assigns its uninitialised Eigen::Matrix3f; the Swift port leaves zeros) - counted in an
//     INFO line. The H-vs-F choice and everything downstream are still compared.
//   INFO lines only print counts.
//  Exit status 0 only if every EXACT comparison passes ("GEOMETRY-SOLVERS CHECK PASSED").
//
//  This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
//  GNU General Public License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos,
//  Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of
//  Zaragoza. Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University
//  of Zaragoza. MLPnP: Copyright (C) 2016 Steffen Urban, BSD licence.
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

// MARK: - reading the oracle's files

final class Bin {
    let d: [UInt8]
    var p = 0
    init(_ path: String) {
        guard let data = FileManager.default.contents(atPath: path) else { fatalError("cannot read \(path)") }
        d = [UInt8](data)
    }
    func raw<T>(_: T.Type) -> T {
        let n = MemoryLayout<T>.size
        precondition(p + n <= d.count, "read past the end")
        let v = d.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: p, as: T.self) }
        p += n
        return v
    }
    func i() -> Int { Int(raw(Int32.self)) }
    func f() -> Float { raw(Float.self) }
    func dbl() -> Double { raw(Double.self) }
    func b() -> Bool { raw(UInt8.self) != 0 }
    func str() -> String {
        let n = i(); let s = String(decoding: d[p..<(p + n)], as: UTF8.self); p += n; return s
    }
    func tag(_ t: String) { let s = str(); precondition(s == t, "expected tag \(t), got \(s)") }
    func m3f() -> Matrix3f { var M = Matrix3f(); for r in 0..<3 { for c in 0..<3 { M[r: r, c: c] = f() } }; return M }
    func m4f() -> Matrix4f { var M = Matrix4f(); for r in 0..<4 { for c in 0..<4 { M[r: r, c: c] = f() } }; return M }
    func v3f() -> Vector3f { Vector3f(f(), f(), f()) }
    func bools() -> [Bool] { (0..<i()).map { _ in b() } }
    func floats() -> [Float] { (0..<i()).map { _ in f() } }
    func keys() -> [ORBKeyPoint] {
        (0..<i()).map { _ in
            let x = f(), y = f(), angle = f(), octave = i(), response = f(), size = f()
            return ORBKeyPoint(x: x, y: y, angle: angle, octave: octave, response: response, size: size)
        }
    }
    /// Sophus::SE3f with the C++ quaternion bits (no renormalisation)
    func se3() -> Sophus.SE3f {
        let x = f(), y = f(), z = f(), w = f()
        var so3 = Sophus.SO3f()
        so3.q = Quaternionf(w: w, x: x, y: y, z: z)
        return Sophus.SE3f(so3, v3f())
    }
}

// MARK: - comparison bookkeeping

enum Kind { case exact, tolerance(Double), info }

final class Stat {
    let name: String
    let kind: Kind
    var n = 0, identical = 0, failed = 0
    var maxRel = 0.0
    var firstFailure: String?
    init(_ name: String, _ kind: Kind) { self.name = name; self.kind = kind }
}

var stats: [Stat] = []
var statIndex: [String: Int] = [:]
var currentCase = ""

func stat(_ name: String, _ kind: Kind) -> Stat {
    if let k = statIndex[name] { return stats[k] }
    stats.append(Stat(name, kind)); statIndex[name] = stats.count - 1
    return stats[stats.count - 1]
}

func sameBits(_ a: Float, _ b: Float) -> Bool { a.bitPattern == b.bitPattern || (a.isNaN && b.isNaN) }
func sameBits(_ a: Double, _ b: Double) -> Bool { a.bitPattern == b.bitPattern || (a.isNaN && b.isNaN) }

/// One comparison of value lists. exact: bit identity; tolerance(t): max |a - b| <= t * max(max |a|, floor).
func cmp(_ name: String, _ kind: Kind, _ a: [Double], _ b: [Double], isFloat: Bool, floor: Double = 1e-30, what: String = "") {
    let s = stat(name, kind)
    s.n += 1
    precondition(a.count == b.count || true)
    var bitsSame = a.count == b.count
    if bitsSame {
        for k in 0..<a.count {
            let same = isFloat ? sameBits(Float(a[k]), Float(b[k])) : sameBits(a[k], b[k])
            if !same { bitsSame = false; break }
        }
    }
    if bitsSame { s.identical += 1; return }
    var rel = Double.infinity
    if a.count == b.count {
        var md = 0.0, mx = floor
        for k in 0..<a.count {
            if a[k].isNaN != b[k].isNaN { md = .infinity }
            else if !a[k].isNaN { md = max(md, abs(a[k] - b[k])) }
            if a[k].isFinite { mx = max(mx, abs(a[k])) }
            if b[k].isFinite { mx = max(mx, abs(b[k])) }
        }
        rel = md / mx
    }
    s.maxRel = max(s.maxRel, rel)
    var bad = false
    switch kind {
    case .exact: bad = true
    case .tolerance(let t): bad = !(rel <= t)
    case .info: bad = false
    }
    if bad {
        s.failed += 1
        if s.firstFailure == nil {
            let fmt = { (v: [Double]) in v.prefix(16).map { String(format: "%.9g", $0) }.joined(separator: " ") }
            s.firstFailure = "\(currentCase) \(what) rel \(String(format: "%.3g", rel))\n      swift: \(fmt(a))\n      c++:   \(fmt(b))"
        }
    }
}
func cmpF(_ name: String, _ kind: Kind, _ a: [Float], _ b: [Float], floor: Double = 1e-30, what: String = "") {
    cmp(name, kind, a.map { Double($0) }, b.map { Double($0) }, isFloat: true, floor: floor, what: what)
}
func cmpD(_ name: String, _ kind: Kind, _ a: [Double], _ b: [Double], floor: Double = 1e-30, what: String = "") {
    cmp(name, kind, a, b, isFloat: false, floor: floor, what: what)
}
func cmpI(_ name: String, _ a: [Int], _ b: [Int], what: String = "") {
    cmp(name, .exact, a.map { Double($0) }, b.map { Double($0) }, isFloat: false, what: what)
}
func cmpB(_ name: String, _ a: [Bool], _ b: [Bool], what: String = "") {
    let s = stat(name, .exact)
    s.n += 1
    if a == b { s.identical += 1; return }
    s.failed += 1
    var nd = 0
    if a.count == b.count { for k in 0..<a.count where a[k] != b[k] { nd += 1 } }
    if s.firstFailure == nil {
        s.firstFailure = "\(currentCase) \(what) sizes \(a.count)/\(b.count), \(nd) entries differ"
    }
}
func info(_ name: String, _ v: Double) {
    let s = stat(name, .info); s.n += 1; s.maxRel = max(s.maxRel, v)
}

func flat(_ M: Matrix3f) -> [Float] { var v: [Float] = []; for r in 0..<3 { for c in 0..<3 { v.append(M[r: r, c: c]) } }; return v }
func flat(_ M: Matrix4f) -> [Float] { var v: [Float] = []; for r in 0..<4 { for c in 0..<4 { v.append(M[r: r, c: c]) } }; return v }
func flat(_ v: Vector3f) -> [Float] { [v.x, v.y, v.z] }
func flatSE3(_ T: Sophus.SE3f) -> [Float] { flat(T.rotationMatrix()) + flat(T.translation()) }
func points(_ P: [Point3f]) -> [Float] { P.flatMap { [$0.x, $0.y, $0.z] } }

// MARK: - rebuilding the C++ objects

struct FrameData {
    var keys: [ORBKeyPoint]
    var sigma2: [Float]
    var scaleFactors: [Float]
    var nLevels: Int
}
func readFrame(_ r: Bin) -> FrameData {
    let keys = r.keys(), s2 = r.floats(), sf = r.floats(), nl = r.i()
    return FrameData(keys: keys, sigma2: s2, scaleFactors: sf, nLevels: nl)
}
/// A monocular Frame with the C++ keypoints, without image (descriptors zero; only what the solvers,
/// MapPoint and KeyFrame read is filled).
func makeFrame(_ fd: FrameData, _ cam: Pinhole, _ Tcw: Sophus.SE3f?) -> Frame {
    let F = Frame()
    F.N = fd.keys.count
    F.mvKeys = fd.keys
    F.mvKeysUn = fd.keys
    F.mvLevelSigma2 = fd.sigma2
    F.mvInvLevelSigma2 = fd.sigma2.map { 1.0 / $0 }
    F.mvScaleFactors = fd.scaleFactors
    F.mvInvScaleFactors = fd.scaleFactors.map { 1.0 / $0 }
    F.mnScaleLevels = fd.nLevels
    F.mvpMapPoints = [MapPoint?](repeating: nil, count: F.N)
    F.mvuRight = [Float](repeating: -1, count: F.N)
    F.mvDepth = [Float](repeating: -1, count: F.N)
    F.mvbOutlier = [Bool](repeating: false, count: F.N)
    F.mDescriptors = [UInt8](repeating: 0, count: F.N * 32)
    F.mGrid = [[Int]](repeating: [], count: FRAME_GRID_COLS * FRAME_GRID_ROWS)
    F.mpCamera = cam
    F.mK_ = cam.toK_()
    if let T = Tcw { F.SetPose(T) }
    return F
}

// MARK: - TwoViewReconstruction

func checkTwoView(_ path: String) {
    let r = Bin(path)
    let nCases = r.i()
    var nRun = 0, nOK = 0, nH = 0
    for _ in 0..<nCases {
        r.tag("case")
        currentCase = r.str()
        let K = r.m3f()
        let keys1 = r.keys(), keys2 = r.keys()
        let vMatches12 = (0..<r.i()).map { _ in r.i() }
        _ = r.i()   // nmatches
        if !r.b() { continue }
        nRun += 1

        // --- Reconstruct (Pinhole::ReconstructWithTwoViews)
        DUtils.Random.SeedRand(0)
        let tvr = TwoViewReconstruction(K)
        var T21 = Sophus.SE3f()
        var vP3D: [Point3f] = []
        var vbTriangulated: [Bool] = []
        let ok = tvr.Reconstruct(keys1, keys2, vMatches12, &T21, &vP3D, &vbTriangulated)

        r.tag("result")
        let okC = r.b(), T21C = r.se3()
        let P3DC = (0..<r.i()).map { _ in Point3f(r.f(), r.f(), r.f()) }
        let triC = r.bools()
        cmpB("TwoView Reconstruct success flag", [ok], [okC])
        if ok && okC {
            nOK += 1
            cmpF("TwoView Reconstruct T21 (R, t)", .exact, flatSE3(T21), flatSE3(T21C), floor: 1, what: "T21")
            cmpB("TwoView Reconstruct vbTriangulated", vbTriangulated, triC)
            cmpI("TwoView Reconstruct vP3D size", [vP3D.count], [P3DC.count])
            cmpF("TwoView Reconstruct vP3D", .exact, points(vP3D), points(P3DC))
        }

        // --- internals: RANSAC sets
        r.tag("sets")
        let nSets = r.i()
        var setsC: [Int] = []
        for _ in 0..<nSets { for _ in 0..<8 { setsC.append(r.i()) } }
        cmpI("TwoView RANSAC sets (mvSets)", tvr.mvSets.flatMap { $0 }, setsC)

        // FindHomography / FindFundamental
        var vbH: [Bool] = [], vbF: [Bool] = []
        var SH: Float = 0, SF: Float = 0
        var H = Matrix3f(), F = Matrix3f()
        tvr.FindHomography(&vbH, &SH, &H)
        tvr.FindFundamental(&vbF, &SF, &F)
        r.tag("findHF")
        let SHC = r.f(), HC = r.m3f(), vbHC = r.bools()
        let SFC = r.f(), FC = r.m3f(), vbFC = r.bools()
        cmpF("TwoView FindHomography score", .exact, [SH], [SHC])
        cmpF("TwoView FindFundamental score", .exact, [SF], [SFC])
        // H21 / F21 are assigned only when an iteration scores above 0; otherwise the C++ matrix is
        // uninitialised memory
        if SHC > 0 {
            cmpF("TwoView FindHomography H21", .exact, flat(H), flat(HC))
        } else {
            info("TwoView FindHomography H21 not assigned in the C++ (score 0)", 0)
        }
        if SFC > 0 {
            cmpF("TwoView FindFundamental F21", .exact, flat(F), flat(FC))
        } else {
            info("TwoView FindFundamental F21 not assigned in the C++ (score 0)", 0)
        }
        cmpB("TwoView FindHomography inliers", vbH, vbHC)
        cmpB("TwoView FindFundamental inliers", vbF, vbFC)
        let RH = SH / (SH + SF), RHC = SHC / (SHC + SFC)
        cmpB("TwoView H-vs-F choice (RH > 0.5)", [Double(RH) > 0.5], [Double(RHC) > 0.5])
        if Double(RHC) > 0.5 && okC { nH += 1 }

        // Normalize
        r.tag("normalize")
        var vPn1: [Point2f] = [], vPn2: [Point2f] = []
        var T1 = Matrix3f(), T2 = Matrix3f()
        tvr.Normalize(tvr.mvKeys1, &vPn1, &T1)
        tvr.Normalize(tvr.mvKeys2, &vPn2, &T2)
        let pn1C = (0..<r.i()).map { _ in Point2f(r.f(), r.f()) }; let T1C = r.m3f()
        let pn2C = (0..<r.i()).map { _ in Point2f(r.f(), r.f()) }; let T2C = r.m3f()
        cmpF("TwoView Normalize", .exact, vPn1.flatMap { [$0.x, $0.y] } + vPn2.flatMap { [$0.x, $0.y] } + flat(T1) + flat(T2),
             pn1C.flatMap { [$0.x, $0.y] } + pn2C.flatMap { [$0.x, $0.y] } + flat(T1C) + flat(T2C))

        // every RANSAC iteration
        r.tag("iterations")
        let T2inv = eigenInverse(T2)
        let T2t = T2.transpose
        var vPn1i = [Point2f](repeating: Point2f(0, 0), count: 8)
        var vPn2i = [Point2f](repeating: Point2f(0, 0), count: 8)
        var vbCur: [Bool] = []
        for it in 0..<tvr.mMaxIterations {
            for j in 0..<8 {
                let idx = tvr.mvSets[it][j]
                vPn1i[j] = vPn1[tvr.mvMatches12[idx].0]
                vPn2i[j] = vPn2[tvr.mvMatches12[idx].1]
            }
            let Hn = tvr.ComputeH21(vPn1i, vPn2i)
            let H21i = lieMatMul(lieMatMul(T2inv, Hn), T1)
            let H12i = eigenInverse(H21i)
            let sh = tvr.CheckHomography(H21i, H12i, &vbCur, tvr.mSigma)
            let nh = vbCur.filter { $0 }.count
            let Fn = tvr.ComputeF21(vPn1i, vPn2i)
            let F21i = lieMatMul(lieMatMul(T2t, Fn), T1)
            let sf = tvr.CheckFundamental(F21i, &vbCur, tvr.mSigma)
            let nf = vbCur.filter { $0 }.count
            let HnC = r.m3f(), shC = r.f(), nhC = r.i(), FnC = r.m3f(), sfC = r.f(), nfC = r.i()
            cmpF("TwoView per-iteration Hn (ComputeH21)", .exact, flat(Hn), flat(HnC), what: "iteration \(it)")
            cmpF("TwoView per-iteration Fn (ComputeF21)", .exact, flat(Fn), flat(FnC), what: "iteration \(it)")
            cmpF("TwoView per-iteration CheckHomography score", .exact, [sh], [shC], what: "iteration \(it)")
            cmpF("TwoView per-iteration CheckFundamental score", .exact, [sf], [sfC], what: "iteration \(it)")
            cmpI("TwoView per-iteration inlier counts (H, F)", [nh, nf], [nhC, nfC], what: "iteration \(it)")
        }

        // CheckHomography / CheckFundamental of the C++ hypotheses
        r.tag("check")
        let HinvC = r.m3f()
        var vbc: [Bool] = []
        let sch = tvr.CheckHomography(HC, HinvC, &vbc, tvr.mSigma)
        let schC = r.f(), vbchC = r.bools()
        cmpF("TwoView CheckHomography (C++ H)", .exact, [sch], [schC]); cmpB("TwoView CheckHomography inliers (C++ H)", vbc, vbchC)
        let scf = tvr.CheckFundamental(FC, &vbc, tvr.mSigma)
        let scfC = r.f(), vbcfC = r.bools()
        cmpF("TwoView CheckFundamental (C++ F)", .exact, [scf], [scfC]); cmpB("TwoView CheckFundamental inliers (C++ F)", vbc, vbcfC)
        cmpF("TwoView H.inverse() (eigenInverse of the C++ H)", .exact, flat(eigenInverse(HC)), flat(HinvC))

        // DecomposeE and CheckRT
        r.tag("decompose")
        let EC = r.m3f(), R1C = r.m3f(), R2C = r.m3f(), tC = r.v3f()
        let E = lieMatMul(twvMul3TNCheck(K, FC), K)
        cmpF("TwoView E21 = K^T F K", .exact, flat(E), flat(EC))
        var R1 = Matrix3f(), R2 = Matrix3f(), t = Vector3f(repeating: 0)
        tvr.DecomposeE(EC, &R1, &R2, &t)
        cmpF("TwoView DecomposeE (R1, R2, t)", .exact, flat(R1) + flat(R2) + flat(t), flat(R1C) + flat(R2C) + flat(tC))
        for k in 0..<4 {
            let R = k % 2 == 0 ? R1C : R2C
            let tt = k < 2 ? tC : -tC
            var P: [Point3f] = [], good: [Bool] = [], parallax: Float = -1
            let n = tvr.CheckRT(R, tt, tvr.mvKeys1, tvr.mvKeys2, tvr.mvMatches12, vbFC, K, &P, Float(4.0 * Double(tvr.mSigma2)), &good, &parallax)
            let nC = r.i(), parC = r.f()
            let PC = (0..<r.i()).map { _ in Point3f(r.f(), r.f(), r.f()) }
            let goodC = r.bools()
            cmpI("TwoView CheckRT nGood (C++ R, t)", [n], [nC])
            cmpF("TwoView CheckRT parallax (C++ R, t)", .exact, [parallax], [parC])
            // vP3D: the C++ leaves the entries of rejected points as they were (zero from resize)
            cmpF("TwoView CheckRT vP3D (C++ R, t)", .exact, points(P), points(PC))
            cmpB("TwoView CheckRT vbGood (C++ R, t)", good, goodC)
        }

        // ReconstructF / ReconstructH of the C++ hypotheses
        r.tag("reconstructFH")
        do {
            var T = Sophus.SE3f(); var P: [Point3f] = []; var tri: [Bool] = []; var vb = vbFC
            let ok = tvr.ReconstructF(&vb, FC, K, &T, &P, &tri, 1.0, 50)
            let okC = r.b(), TC = r.se3()
            let PC = (0..<r.i()).map { _ in Point3f(r.f(), r.f(), r.f()) }
            let triC = r.bools()
            cmpB("TwoView ReconstructF flag (C++ F)", [ok], [okC])
            if ok && okC {
                cmpF("TwoView ReconstructF T21 (C++ F)", .exact, flatSE3(T), flatSE3(TC), floor: 1)
                cmpB("TwoView ReconstructF vbTriangulated (C++ F)", tri, triC)
                cmpF("TwoView ReconstructF vP3D (C++ F)", .exact, points(P), points(PC))
            }
        }
        do {
            var T = Sophus.SE3f(); var P: [Point3f] = []; var tri: [Bool] = []; var vb = vbHC
            let ok = tvr.ReconstructH(&vb, HC, K, &T, &P, &tri, 1.0, 50)
            let okC = r.b(), TC = r.se3(), triC = r.bools()
            cmpB("TwoView ReconstructH flag (C++ H)", [ok], [okC])
            if ok && okC {
                cmpF("TwoView ReconstructH T21 (C++ H)", .exact, flatSE3(T), flatSE3(TC), floor: 1)
                cmpB("TwoView ReconstructH vbTriangulated (C++ H)", tri, triC)
            }
            cmpI("TwoView ReconstructH leaves vP3D unassigned", [P.count], [0])
        }
    }
    print("TwoViewReconstruction: \(nCases) frame pairs, \(nRun) reconstructed (>= 8 matches), \(nOK) successful in the C++ (\(nH) of them from H)")
}

/// Eigen's A^T * B for 3x3 float (row-major transposed left operand: (p0 + p1) + p2), as
/// TwoViewReconstruction.swift's private twvMul3TN.
func twvMul3TNCheck(_ A: Matrix3f, _ B: Matrix3f) -> Matrix3f {
    var C = Matrix3f()
    for c in 0..<3 { for r in 0..<3 {
        let p0 = A[r: 0, c: r] * B[r: 0, c: c], p1 = A[r: 1, c: r] * B[r: 1, c: c], p2 = A[r: 2, c: r] * B[r: 2, c: c]
        C[r: r, c: c] = (p0 + p1) + p2
    } }
    return C
}

// MARK: - MLPnPsolver

func checkMLPnP(_ path: String) {
    let r = Bin(path)
    let nCases = r.i()
    var nSolved = 0
    for caseNo in 0..<nCases {
        r.tag("case")
        currentCase = r.str()
        let cam = Pinhole([r.f(), r.f(), r.f(), r.f()])
        let fd = readFrame(r)
        let Tcw = r.se3()
        let F = makeFrame(fd, cam, Tcw)
        let pMap = Map()
        var vpMatches = [MapPoint?](repeating: nil, count: F.N)
        let nMP = r.i()
        for _ in 0..<nMP {
            let i = r.i(); let pos = r.v3f(); let bad = r.b()
            let pMP = MapPoint(pos, pMap, F, i)
            if bad { pMP.SetBadFlag() }
            vpMatches[i] = pMP
        }

        DUtils.Random.SeedRand(1000 + caseNo)
        let solver = MLPnPsolver(F, vpMatches)
        solver.SetRansacParameters(0.99, 10, 300, 6, 0.5, 5.991)
        r.tag("params")
        cmpI("MLPnP SetRansacParameters (N, minInliers, maxIts)", [solver.N, solver.mRansacMinInliers, solver.mRansacMaxIts], [r.i(), r.i(), r.i()])
        cmpF("MLPnP SetRansacParameters (epsilon, mvMaxError)", .exact, [solver.mRansacEpsilon] + solver.mvMaxError, [r.f()] + r.floats())
        let nb = r.i()
        var bvC: [Double] = []
        for _ in 0..<nb { bvC += [r.dbl(), r.dbl(), r.dbl()] }
        cmpD("MLPnP bearing vectors", .exact, solver.mvBearingVecs.flatMap { [$0.x, $0.y, $0.z] }, bvC)

        r.tag("iterate")
        var calls = 0, callsC = 0
        var done = false
        while r.i() == 1 {
            callsC += 1
            let rC = r.b(), noMoreC = r.b(), nInlC = r.i(), vbC = r.bools(), ToutC = r.m4f(), itC = r.i(), bestC = r.i()
            if done { continue }
            var bNoMore = false; var vbInliers: [Bool] = []; var nInliers = 0; var Tout = Matrix4f.identity
            let ret = solver.iterate(5, &bNoMore, &vbInliers, &nInliers, &Tout)
            calls += 1
            cmpB("MLPnP iterate flags (return, bNoMore)", [ret, bNoMore], [rC, noMoreC], what: "call \(calls)")
            cmpI("MLPnP iterate counts (nInliers, mnIterations, mnBestInliers)", [nInliers, solver.mnIterations, solver.mnBestInliers], [nInlC, itC, bestC], what: "call \(calls)")
            cmpB("MLPnP iterate vbInliers", vbInliers, vbC, what: "call \(calls)")
            cmpF("MLPnP iterate Tout", .exact, flat(Tout), flat(ToutC), floor: 1, what: "call \(calls)")
            if rC { nSolved += 1 }
            if ret || bNoMore { done = true }
        }
        cmpI("MLPnP number of iterate calls", [calls], [callsC])

        r.tag("computePose")
        let nSets = r.i()
        for _ in 0..<nSets {
            let st = (0..<r.i()).map { _ in r.i() }
            var resC: [Double] = []
            for _ in 0..<12 { resC.append(r.dbl()) }
            let wC = [r.dbl(), r.dbl(), r.dbl()]
            var R2C: [Double] = []
            for _ in 0..<9 { R2C.append(r.dbl()) }
            var bv: [Vector3d] = [], pts: [Vector3d] = [], ind: [Int] = []
            for k in 0..<st.count { bv.append(solver.mvBearingVecs[st[k]]); pts.append(solver.mvP3Dw[st[k]]); ind.append(k) }
            var result = Matrix34d()
            solver.computePose(bv, pts, [Matrix3d](repeating: Matrix3d(), count: 1), ind, &result)
            var res: [Double] = []
            for rr in 0..<3 { for c in 0..<4 { res.append(result[r: rr, c: c]) } }
            cmpD("MLPnP computePose [R|t]", .exact, res, resC, floor: 1, what: "\(st.count) correspondences")
            // rot2rodrigues / rodrigues2rot on the C++ rotation
            var RC = Matrix3d()
            for rr in 0..<3 { for c in 0..<3 { RC[r: rr, c: c] = resC[rr * 4 + c] } }
            let w = solver.rot2rodrigues(RC)
            cmpD("MLPnP rot2rodrigues (C++ R)", .exact, [w.x, w.y, w.z], wC)
            let R2 = solver.rodrigues2rot(Vector3d(wC[0], wC[1], wC[2]))
            var r2: [Double] = []
            for rr in 0..<3 { for c in 0..<3 { r2.append(R2[r: rr, c: c]) } }
            cmpD("MLPnP rodrigues2rot (C++ omega)", .exact, r2, R2C)
        }
    }
    print("MLPnPsolver: \(nCases) scenes, \(nSolved) solved by the C++ RANSAC")
}

// MARK: - Sim3Solver

func checkSim3(_ path: String) {
    let r = Bin(path)
    let nCases = r.i()
    var nConv = 0
    for caseNo in 0..<nCases {
        r.tag("case")
        currentCase = r.str()
        let cam = Pinhole([r.f(), r.f(), r.f(), r.f()])
        let fd1 = readFrame(r); let T1w = r.se3()
        let fd2 = readFrame(r); let T2w = r.se3()
        let bFixScale = r.b()
        let pMap = Map()
        let F1 = makeFrame(fd1, cam, T1w), F2 = makeFrame(fd2, cam, T2w)
        let pKF1 = KeyFrame(F1, pMap, nil)
        let pKF2 = KeyFrame(F2, pMap, nil)
        var vpMatched12 = [MapPoint?](repeating: nil, count: pKF1.N)
        let nEntries = r.i()
        for _ in 0..<nEntries {
            let i1 = r.i()
            if r.b() {
                let pMP1 = MapPoint(r.v3f(), pKF1, pMap)
                pMP1.AddObservation(pKF1, i1); pKF1.AddMapPoint(pMP1, i1)
            }
            if r.b() {
                let pos = r.v3f(); let i2 = r.i(); let bad = r.b(); let idxC = r.i()
                let pMP2 = MapPoint(pos, pKF2, pMap)
                if i2 >= 0 { pMP2.AddObservation(pKF2, i2); pKF2.AddMapPoint(pMP2, i2) }
                if bad { pMP2.SetBadFlag() }
                cmpI("Sim3 test setup (GetIndexInKeyFrame)", [pMP2.GetIndexInKeyFrame(pKF2).0], [idxC])
                vpMatched12[i1] = pMP2
            }
        }

        DUtils.Random.SeedRand(2000 + caseNo)
        let solver = Sim3Solver(pKF1, pKF2, vpMatched12, bFixScale)
        solver.SetRansacParameters(0.99, 15, 300)
        r.tag("ctor")
        let NC = r.i(), maxItsC = r.i()
        cmpI("Sim3 constructor N, mRansacMaxIts", [solver.N, solver.mRansacMaxIts], [NC, maxItsC])
        var idxC: [Int] = [], fC: [Float] = [], errC: [Int] = []
        for _ in 0..<NC {
            idxC.append(r.i())
            fC += flat(r.v3f()) + flat(r.v3f()) + [r.f(), r.f(), r.f(), r.f()]
            errC += [r.i(), r.i()]
        }
        if solver.N == NC {
            var fS: [Float] = [], errS: [Int] = []
            for i in 0..<solver.N {
                fS += flat(solver.mvX3Dc1[i]) + flat(solver.mvX3Dc2[i]) + [solver.mvP1im1[i].x, solver.mvP1im1[i].y, solver.mvP2im2[i].x, solver.mvP2im2[i].y]
                errS += [solver.mvnMaxError1[i], solver.mvnMaxError2[i]]
            }
            cmpI("Sim3 constructor mvnIndices1", solver.mvnIndices1, idxC)
            cmpF("Sim3 constructor mvX3Dc1/2, mvP1im1, mvP2im2", .exact, fS, fC)
            cmpI("Sim3 constructor mvnMaxError1/2", errS, errC)
        }

        r.tag("iterate")
        var calls = 0, callsC = 0
        var done = false
        while r.i() == 1 {
            callsC += 1
            let noMoreC = r.b(), convC = r.b(), nInlC = r.i(), vbC = r.bools(), TcmC = r.m4f(), itC = r.i(), bestC = r.i(), estC = r.m4f()
            if done { continue }
            var bNoMore = false, bConverge = false; var vbInliers: [Bool] = []; var nInliers = 0
            let Tcm = solver.iterate(20, &bNoMore, &vbInliers, &nInliers, &bConverge)
            calls += 1
            cmpB("Sim3 iterate flags (bNoMore, bConverge)", [bNoMore, bConverge], [noMoreC, convC], what: "call \(calls)")
            cmpI("Sim3 iterate counts (nInliers, mnIterations, mnBestInliers)", [nInliers, solver.mnIterations, solver.mnBestInliers], [nInlC, itC, bestC], what: "call \(calls)")
            cmpB("Sim3 iterate vbInliers", vbInliers, vbC, what: "call \(calls)")
            // the C++ returns an uninitialised bestSim3 when a call improves nothing: compare the
            // returned matrix only when the solver converged, and the best estimate after every call
            if bConverge && convC {
                cmpF("Sim3 iterate returned T12 (converged)", .exact, flat(Tcm), flat(TcmC), floor: 1, what: "call \(calls)")
                nConv += 1
            }
            cmpF("Sim3 GetEstimatedTransformation after each call", .exact, flat(solver.GetEstimatedTransformation()), flat(estC), floor: 1, what: "call \(calls)")
            if bNoMore || bConverge { done = true }
        }
        cmpI("Sim3 number of iterate calls", [calls], [callsC])
        let RC = r.m3f(), tC = r.v3f(), sC = r.f()
        cmpF("Sim3 GetEstimatedRotation / Translation / Scale", .exact,
             flat(solver.GetEstimatedRotation()) + flat(solver.GetEstimatedTranslation()) + [solver.GetEstimatedScale()],
             flat(RC) + flat(tC) + [sC], floor: 1)

        // find() on a second solver
        r.tag("find")
        DUtils.Random.SeedRand(3000 + caseNo)
        let solver2 = Sim3Solver(pKF1, pKF2, vpMatched12, bFixScale)
        do {
            var vb: [Bool] = []; var n = 0
            let T = solver2.find(&vb, &n)
            let TC = r.m4f(), nC = r.i(), vbC = r.bools(), itC = r.i()
            let R2C = r.m3f(), t2C = r.v3f(), s2C = r.f()
            cmpI("Sim3 find nInliers, mnIterations", [n, solver2.mnIterations], [nC, itC])
            cmpB("Sim3 find vbInliers12", vb, vbC)
            cmpF("Sim3 find T12", .exact, flat(T), flat(TC), floor: 1)
            cmpF("Sim3 find estimated R / t / s", .exact,
                 flat(solver2.GetEstimatedRotation()) + flat(solver2.GetEstimatedTranslation()) + [solver2.GetEstimatedScale()],
                 flat(R2C) + flat(t2C) + [s2C], floor: 1)
        }

        // ComputeCentroid / ComputeSim3 / CheckInliers on fixed samples
        r.tag("samples")
        let nSamples = r.i()
        for _ in 0..<nSamples {
            let P1 = r.m3f(), P2 = r.m3f()
            let Pr1C = r.m3f(), O1C = r.v3f(), Pr2C = r.m3f(), O2C = r.v3f()
            var Pr1 = Matrix3f(), Pr2 = Matrix3f(), O1 = Vector3f(repeating: 0), O2 = Vector3f(repeating: 0)
            solver.ComputeCentroid(P1, &Pr1, &O1)
            solver.ComputeCentroid(P2, &Pr2, &O2)
            cmpF("Sim3 ComputeCentroid", .exact, flat(Pr1) + flat(O1) + flat(Pr2) + flat(O2), flat(Pr1C) + flat(O1C) + flat(Pr2C) + flat(O2C))
            let RC = r.m3f(), sC = r.f(), tC = r.v3f(), T12C = r.m4f(), T21C = r.m4f()
            solver.ComputeSim3(P1, P2)
            cmpF("Sim3 ComputeSim3 R12 (eigenvector of N)", .exact, flat(solver.mR12i), flat(RC), floor: 1)
            cmpF("Sim3 ComputeSim3 whole (R12, s12, t12)", .exact, flat(solver.mR12i) + [solver.ms12i] + flat(solver.mt12i),
                 flat(RC) + [sC] + flat(tC), floor: 1)
            // steps 5 to 8 with the C++ rotation
            let fin = sim3FinishCore(Pr1C, Pr2C, O1C, O2C, RC, bFixScale)
            cmpF("Sim3 ComputeSim3 s12 given the C++ R12", .exact, [fin.s12], [sC])
            cmpF("Sim3 ComputeSim3 t12, T12, T21 given the C++ R12", .exact, flat(fin.t12) + flat(fin.T12) + flat(fin.T21), flat(tC) + flat(T12C) + flat(T21C))
            // CheckInliers with the C++ T12 / T21
            solver.mT12i = T12C; solver.mT21i = T21C
            solver.CheckInliers()
            let nInC = r.i(), vbC = r.bools()
            cmpI("Sim3 CheckInliers count (C++ T12, T21)", [solver.mnInliersi], [nInC])
            cmpB("Sim3 CheckInliers mvbInliersi (C++ T12, T21)", solver.mvbInliersi, vbC)
        }
    }
    print("Sim3Solver: \(nCases) scenes, \(nConv) converged in both")
}

// MARK: - main

let args = CommandLine.arguments
if args.count < 2 { print("usage: gs_check <outdir>"); exit(2) }
let dir = args[1]
DUtils.Random.SeedRandOnce(0)
checkTwoView(dir + "/twoview.bin")
checkMLPnP(dir + "/mlpnp.bin")
checkSim3(dir + "/sim3.bin")

var failedAny = false
print("")
for s in stats {
    let kind: String
    switch s.kind {
    case .exact: kind = "EXACT"
    case .tolerance(let t): kind = "TOL \(String(format: "%.0e", t))"
    case .info: kind = "INFO"
    }
    var line = "\(kind.padding(toLength: 9, withPad: " ", startingAt: 0)) \(s.name): \(s.n) compared, \(s.identical) bit-identical"
    if case .info = s.kind { line = "INFO      \(s.name): \(s.n)" }
    else if s.identical < s.n { line += ", max rel diff \(String(format: "%.3g", s.maxRel))" }
    if s.failed > 0 { line += ", \(s.failed) FAILED"; failedAny = true }
    print(line)
    if let f = s.firstFailure { print("    first failure: \(f)") }
}
print(failedAny ? "\nGEOMETRY-SOLVERS CHECK FAILED" : "\nGEOMETRY-SOLVERS CHECK PASSED")
exit(failedAny ? 1 : 0)
