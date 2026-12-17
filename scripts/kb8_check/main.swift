//
//  main.swift (scripts/kb8_check)
//  phonevio: verification of the Swift port of ORB-SLAM3's fisheye camera (KannalaBrandt8.swift).
//
//  The Swift side of the check: reads the file oracle.cpp wrote (inputs and the C++ results as bit
//  patterns), recomputes every result with the port (KannalaBrandt8, cvFisheyeUndistortPoints,
//  TwoViewReconstruction of OrbSlamSwift) and compares bit for bit (two NaNs count as equal).
//  Prints one line per record type and "KB8 CHECK: ALL IDENTICAL" (exit 0) or the first mismatches
//  (exit 1). See oracle.cpp for the record formats.
//
//    check_swift <kb8.txt>
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

struct Rec {
    let t: [Substring]
    var i = 1
    init(_ line: Substring) { t = line.split(separator: " ") }
    var tag: Substring { t[0] }
    mutating func raw() -> Substring { defer { i += 1 }; return t[i] }
    mutating func int() -> Int { Int(raw())! }
    mutating func f() -> Float { Float(bitPattern: UInt32(raw(), radix: 16)!) }
    mutating func d() -> Double { Double(bitPattern: UInt64(raw(), radix: 16)!) }
}

final class Stats {
    var n = 0, values = 0, bad = 0
    var maxRel = 0.0
    var shown = 0
}
var stats: [String: Stats] = [:]
var order: [String] = []
func st(_ k: String) -> Stats {
    if let s = stats[k] { return s }
    let s = Stats(); stats[k] = s; order.append(k); return s
}
func rel(_ a: Double, _ b: Double) -> Double {
    if a.isNaN || b.isNaN || a.isInfinite || b.isInfinite { return .infinity }
    return abs(a - b) / max(abs(b), 1e-30)
}
func cmpF(_ k: String, _ what: String, _ got: Float, _ exp: Float, _ ctx: @autoclosure () -> String) {
    let s = st(k); s.values += 1
    if got.bitPattern == exp.bitPattern || (got.isNaN && exp.isNaN) { return }
    s.bad += 1; s.maxRel = max(s.maxRel, rel(Double(got), Double(exp)))
    if s.shown < 8 { s.shown += 1; print("MISMATCH \(k) \(what): swift \(got) c++ \(exp)  [\(ctx())]") }
}
func cmpD(_ k: String, _ what: String, _ got: Double, _ exp: Double, _ ctx: @autoclosure () -> String) {
    let s = st(k); s.values += 1
    if got.bitPattern == exp.bitPattern || (got.isNaN && exp.isNaN) { return }
    s.bad += 1; s.maxRel = max(s.maxRel, rel(got, exp))
    if s.shown < 8 { s.shown += 1; print("MISMATCH \(k) \(what): swift \(got) c++ \(exp)  [\(ctx())]") }
}
func cmpI(_ k: String, _ what: String, _ got: Int, _ exp: Int, _ ctx: @autoclosure () -> String) {
    let s = st(k); s.values += 1
    if got == exp { return }
    s.bad += 1; s.maxRel = .infinity
    if s.shown < 8 { s.shown += 1; print("MISMATCH \(k) \(what): swift \(got) c++ \(exp)  [\(ctx())]") }
}
/// The smallest positive float x (as bits) with pass(x) true (bisection over the bit patterns, as
/// flipBits in oracle.cpp); 0xffffffff if pass(1e30) is false.
func flipBits(_ pass: (Float) -> Bool) -> UInt32 {
    var lo: UInt32 = 0, hi: UInt32 = 0x7149f2ca  // 1e30f
    if !pass(Float(bitPattern: hi)) { return 0xffffffff }
    while lo < hi {
        let mid = lo + (hi - lo) / 2
        if pass(Float(bitPattern: mid)) { hi = mid } else { lo = mid + 1 }
    }
    return lo
}
let kBig: Float = 1e30
let kNA: UInt32 = 0xfffffffe
func kp(_ x: Float, _ y: Float) -> ORBKeyPoint { ORBKeyPoint(x: x, y: y, angle: -1, octave: 0, response: 0, size: 1) }

guard CommandLine.arguments.count >= 2, let text = try? String(contentsOfFile: CommandLine.arguments[1], encoding: .utf8) else {
    print("usage: check_swift <kb8.txt>"); exit(2)
}

var cams: [Int: KannalaBrandt8] = [:]
var trimCodes: [Int: Int] = [:]
var ecTrue = 0, matOk = 0, fundFail = 0, twovOk = 0, twovN = 0
var nearThreshold = 0
/// The cosine of the ray parallax as TriangulateMatches computes it (for the coverage count only).
func cosParallaxApprox(_ c1: KannalaBrandt8, _ c2: KannalaBrandt8, _ k1: ORBKeyPoint, _ k2: ORBKeyPoint, _ R12: Matrix3f) -> Float {
    let r1 = c1.unprojectEig(Point2f(k1.x, k1.y)), r2 = c2.unprojectEig(Point2f(k2.x, k2.y))
    let r21 = lieMatMul(R12, r2)
    return eigenDot(r1, r21) / (eigenNorm(r1) * eigenNorm(r21))
}
var twovRotErr: [Double] = [], twovDirErr: [Double] = []
var nfTrimC: [String: Int] = [:], nfMat: [String: Int] = [:]

for line in text.split(separator: "\n") {
    var r = Rec(line)
    switch r.tag {
    case "CAM":
        let id = r.int(), kind = r.int(), src = r.int()
        let p = (0..<8).map { _ in r.f() }
        let prec = r.f()
        let cam: KannalaBrandt8
        switch kind {
        case 0: cam = KannalaBrandt8(p)
        case 1: cam = KannalaBrandt8(p, prec)
        case 3: cam = KannalaBrandt8()
        default: cam = KannalaBrandt8(cams[src]!)
        }
        cmpF("CAM", "precision", cam.GetPrecision(), prec, "cam \(id)")
        for i in 0..<8 { cmpF("CAM", "param", cam.getParameter(i), p[i], "cam \(id)") }
        cmpI("CAM", "lapping", cam.mvLappingArea.count, kind == 3 ? 0 : 2, "cam \(id)")
        cams[id] = cam
        st("CAM").n += 1
    case "TOK":
        let cam = cams[r.int()]!
        let K = cam.toK_()
        for rr in 0..<3 { for c in 0..<3 { cmpF("TOK", "K", K[r: rr, c: c], r.f(), "") } }
        cmpF("TOK", "uncertainty2", cam.uncertainty2(Vector2d(1, 2)), r.f(), "")
        st("TOK").n += 1
    case "ISEQ":
        let a = cams[r.int()]!, b = cams[r.int()]!
        cmpI("ISEQ", "IsEqual", a.IsEqual(b) ? 1 : 0, r.int(), "")
        st("ISEQ").n += 1
    case "ISEQP":
        let a = cams[r.int()]!
        let pin = Pinhole([a.getParameter(0), a.getParameter(1), a.getParameter(2), a.getParameter(3)])
        cmpI("ISEQ", "IsEqual(Pinhole)", a.IsEqual(pin) ? 1 : 0, r.int(), "")
        st("ISEQ").n += 1
    case "PROJ":
        let cam = cams[r.int()]!
        let p = Point3f(r.f(), r.f(), r.f())
        let a = cam.projectPoint(p), b = cam.project(Vector3f(p.x, p.y, p.z)), c = cam.projectMat(p)
        let ctx = "\(p)"
        cmpF("PROJ", "project(Point3f).x", a.x, r.f(), ctx); cmpF("PROJ", "project(Point3f).y", a.y, r.f(), ctx)
        cmpF("PROJ", "project(Vector3f).x", b.x, r.f(), ctx); cmpF("PROJ", "project(Vector3f).y", b.y, r.f(), ctx)
        cmpF("PROJ", "projectMat.x", c.x, r.f(), ctx); cmpF("PROJ", "projectMat.y", c.y, r.f(), ctx)
        st("PROJ").n += 1
    case "PROJD":
        let cam = cams[r.int()]!
        let p = Vector3d(r.d(), r.d(), r.d())
        let e = cam.project(p), J = cam.projectJac(p)
        let ctx = "\(p)"
        cmpD("PROJD", "project(Vector3d).x", e.x, r.d(), ctx); cmpD("PROJD", "project(Vector3d).y", e.y, r.d(), ctx)
        for rr in 0..<2 { for c in 0..<3 { cmpD("PROJJAC", "projectJac(\(rr),\(c))", J[r: rr, c: c], r.d(), ctx) } }
        st("PROJD").n += 1; st("PROJJAC").n += 1
    case "UNPROJ":
        let cam = cams[r.int()]!
        let p = Point2f(r.f(), r.f())
        let a = cam.unproject(p), b = cam.unprojectEig(p)
        let ctx = "\(p)"
        for i in 0..<3 { cmpF("UNPROJ", "unproject[\(i)]", a[i], r.f(), ctx) }
        for i in 0..<3 { cmpF("UNPROJ", "unprojectEig[\(i)]", b[i], r.f(), ctx) }
        st("UNPROJ").n += 1
    case "FUND":
        let cam = cams[r.int()]!
        let p = Point2f(r.f(), r.f())
        let D = (4..<8).map { cam.getParameter($0) }
        let uf = cvFisheyeUndistortPoints([p], cam.toK_(), D)[0]
        let ctx = "\(p)"
        cmpF("FUND", "float.x", uf.x, r.f(), ctx); cmpF("FUND", "float.y", uf.y, r.f(), ctx)
        if uf.x == -1000000.0 { fundFail += 1 }
        st("FUND").n += 1
    case "TRIM":
        let c1 = cams[r.int()]!, c2 = cams[r.int()]!
        let k1 = kp(r.f(), r.f()), k2 = kp(r.f(), r.f())
        var R12 = Matrix3f()
        for rr in 0..<3 { for c in 0..<3 { R12[r: rr, c: c] = r.f() } }
        let t12 = Vector3f(r.f(), r.f(), r.f())
        let sigmaLevel = r.f(), unc = r.f()
        var p3D = Vector3f(-7777, -7777, -7777)
        let ret = c1.TriangulateMatches(c2, k1, k2, R12, t12, sigmaLevel, unc, &p3D)
        let ec = c1.epipolarConstrain(c2, k1, k2, R12, t12, sigmaLevel, unc)
        let ctx = "kp1 \(k1.x),\(k1.y) kp2 \(k2.x),\(k2.y)"
        let retExp = r.f()
        cmpF("TRIM", "TriangulateMatches", ret, retExp, ctx)
        for i in 0..<3 { cmpF("TRIM", "p3D[\(i)]", p3D[i], r.f(), ctx) }
        let ecExp = r.int()
        cmpI("EPI", "epipolarConstrain", ec ? 1 : 0, ecExp, ctx)
        var tmp = Vector3f(repeating: 0)
        let rb = c1.TriangulateMatches(c2, k1, k2, R12, t12, kBig, kBig, &tmp)
        var fs = kNA, fu = kNA
        if rb != -1 && rb != -2 && rb != -3 {
            fs = flipBits { s in var t = Vector3f(repeating: 0); return c1.TriangulateMatches(c2, k1, k2, R12, t12, s, kBig, &t) != -4 }
        }
        if rb > 0 {
            fu = flipBits { u in var t = Vector3f(repeating: 0); return c1.TriangulateMatches(c2, k1, k2, R12, t12, kBig, u, &t) != -5 }
        }
        let fsExp = UInt32(r.raw(), radix: 16)!, fuExp = UInt32(r.raw(), radix: 16)!
        cmpI("TRIMERR", "error 1 probe (sigmaLevel flip)", Int(fs), Int(fsExp), ctx)
        cmpI("TRIMERR", "error 2 probe (unc flip)", Int(fu), Int(fuExp), ctx)
        if fsExp != kNA { st("TRIMERR").n += 1 }
        if abs(Double(cosParallaxApprox(c1, c2, k1, k2, R12)) - 0.9998) < 2e-7 { nearThreshold += 1 }
        trimCodes[retExp > 0 ? 0 : Int(retExp), default: 0] += 1
        if ecExp == 1 { ecTrue += 1 }
        st("TRIM").n += 1; st("EPI").n += 1
    case "ROWDOT":
        var M = Matrix3f()
        for rr in 0..<3 { for c in 0..<3 { M[r: rr, c: c] = r.f() } }
        let v = Vector3f(r.f(), r.f(), r.f())
        cmpF("ROWDOT", "row(2).dot", kb8RowDot(M, 2, v), r.f(), "\(v)")
        st("ROWDOT").n += 1
    case "MAT":
        let c1 = cams[r.int()]!, c2 = cams[r.int()]!
        let k1 = kp(r.f(), r.f()), k2 = kp(r.f(), r.f())
        let q1x = r.f(), q1y = r.f(), q1z = r.f(), q1w = r.f()
        let t1 = Vector3f(r.f(), r.f(), r.f())
        let q2x = r.f(), q2y = r.f(), q2z = r.f(), q2w = r.f()
        let t2 = Vector3f(r.f(), r.f(), r.f())
        let s1 = r.f(), s2 = r.f()
        let Tcw1 = Sophus.SE3f(Quaternionf(w: q1w, x: q1x, y: q1y, z: q1z), t1)
        let Tcw2 = Sophus.SE3f(Quaternionf(w: q2w, x: q2x, y: q2y, z: q2z), t2)
        var x3D = Vector3f(-7777, -7777, -7777)
        let ok = c1.matchAndtriangulate(k1, k2, c2, Tcw1, Tcw2, s1, s2, &x3D)
        let ctx = "kp1 \(k1.x),\(k1.y) kp2 \(k2.x),\(k2.y)"
        let okExp = r.int()
        cmpI("MAT", "matchAndtriangulate", ok ? 1 : 0, okExp, ctx)
        for i in 0..<3 { cmpF("MAT", "x3D[\(i)]", x3D[i], r.f(), ctx) }
        var f1 = kNA, f2 = kNA
        var tmp = Vector3f(repeating: 0)
        if c1.matchAndtriangulate(k1, k2, c2, Tcw1, Tcw2, kBig, kBig, &tmp) {
            f1 = flipBits { s in var t = Vector3f(repeating: 0); return c1.matchAndtriangulate(k1, k2, c2, Tcw1, Tcw2, s, kBig, &t) }
            f2 = flipBits { s in var t = Vector3f(repeating: 0); return c1.matchAndtriangulate(k1, k2, c2, Tcw1, Tcw2, kBig, s, &t) }
        }
        let f1Exp = UInt32(r.raw(), radix: 16)!, f2Exp = UInt32(r.raw(), radix: 16)!
        cmpI("MATERR", "error 1 probe (sigmaLevel1 flip)", Int(f1), Int(f1Exp), ctx)
        cmpI("MATERR", "error 2 probe (sigmaLevel2 flip)", Int(f2), Int(f2Exp), ctx)
        if f1Exp != kNA { st("MATERR").n += 1 }
        if okExp == 1 { matOk += 1 }
        st("MAT").n += 1
    case "TWOV":
        let ci = r.int()
        let cam = cams[ci]!
        let n1 = r.int(), n2 = r.int()
        let k1 = (0..<n1).map { _ in kp(r.f(), r.f()) }
        let k2 = (0..<n2).map { _ in kp(r.f(), r.f()) }
        let matches = (0..<n1).map { _ in r.int() }
        var T21 = Sophus.SE3f()
        var vP3D: [Point3f] = []
        var vbTri: [Bool] = []
        let ok = cam.ReconstructWithTwoViews(k1, k2, matches, &T21, &vP3D, &vbTri)
        let scene = "scene \(twovN) cam \(ci)"
        let okExp = r.int()
        cmpI("TWOV", "ok", ok ? 1 : 0, okExp, scene)
        let M = T21.matrix3x4()
        var Mexp = [Float]()
        for rr in 0..<3 { for c in 0..<4 { let v = r.f(); Mexp.append(v); cmpF("TWOV", "T21(\(rr),\(c))", M[r: rr, c: c], v, scene) } }
        let nP = r.int()
        cmpI("TWOV", "vP3D.count", vP3D.count, nP, scene)
        for i in 0..<nP {
            for j in 0..<3 {
                let v = r.f()
                if i < vP3D.count { cmpF("TWOV", "vP3D", vP3D[i][j], v, scene + " point \(i)") }
            }
        }
        let triExp = r.raw()
        let tri = vbTri.isEmpty ? "-" : String(vbTri.map { $0 ? "1" : "0" })
        let s = st("TWOV"); s.values += 1
        if tri != String(triExp) { s.bad += 1; print("MISMATCH TWOV vbTriangulated [\(scene)]") }
        if okExp == 1 {
            twovOk += 1
            // against the ground truth (rotation angle, direction of the translation)
            var G = [Float]()
            for _ in 0..<12 { G.append(r.f()) }
            var tr = 0.0
            for i in 0..<3 { for j in 0..<3 { tr += Double(Mexp[i * 4 + j]) * Double(G[i * 4 + j]) } }
            twovRotErr.append(acos(max(-1, min(1, (tr - 1) / 2))) * 180 / .pi)
            let te = Vector3d(Double(Mexp[3]), Double(Mexp[7]), Double(Mexp[11]))
            let tg = Vector3d(Double(G[3]), Double(G[7]), Double(G[11]))
            twovDirErr.append(acos(max(-1, min(1, simd_dot(simd_normalize(te), simd_normalize(tg))))) * 180 / .pi)
        }
        twovN += 1
        s.n += 1
    case "TRIMNF":
        // The C++ reads Eigen's uninitialised V here; only the port is checked: NaN, rejected by
        // epipolarConstrain and by the callers' depth > 0.0001 test.
        let c1 = cams[r.int()]!, c2 = cams[r.int()]!
        let k1 = kp(r.f(), r.f()), k2 = kp(r.f(), r.f())
        var R12 = Matrix3f()
        for rr in 0..<3 { for c in 0..<3 { R12[r: rr, c: c] = r.f() } }
        let t12 = Vector3f(r.f(), r.f(), r.f())
        let sigmaLevel = r.f(), unc = r.f()
        var p3D = Vector3f(-7777, -7777, -7777)
        let ret = c1.TriangulateMatches(c2, k1, k2, R12, t12, sigmaLevel, unc, &p3D)
        let ec = c1.epipolarConstrain(c2, k1, k2, R12, t12, sigmaLevel, unc)
        let retC = r.f()
        let s = st("TRIMNF"); s.n += 1; s.values += 1
        if !(ret.isNaN && !ec && !(ret > 0.0001)) {
            s.bad += 1; print("MISMATCH TRIMNF: port \(ret) ec \(ec) (C++ \(retC))")
        }
        nfTrimC[retC.isNaN ? "nan" : retC > 0 ? "accepted" : "code \(Int(retC))", default: 0] += 1
    case "MATNF":
        let c1 = cams[r.int()]!, c2 = cams[r.int()]!
        let k1 = kp(r.f(), r.f()), k2 = kp(r.f(), r.f())
        let q1x = r.f(), q1y = r.f(), q1z = r.f(), q1w = r.f()
        let t1 = Vector3f(r.f(), r.f(), r.f())
        let q2x = r.f(), q2y = r.f(), q2z = r.f(), q2w = r.f()
        let t2 = Vector3f(r.f(), r.f(), r.f())
        let s1 = r.f(), s2 = r.f()
        let Tcw1 = Sophus.SE3f(Quaternionf(w: q1w, x: q1x, y: q1y, z: q1z), t1)
        let Tcw2 = Sophus.SE3f(Quaternionf(w: q2w, x: q2x, y: q2y, z: q2z), t2)
        var x3D = Vector3f(-7777, -7777, -7777)
        let ok = c1.matchAndtriangulate(k1, k2, c2, Tcw1, Tcw2, s1, s2, &x3D)
        let okC = r.int()
        let s = st("MATNF"); s.n += 1; s.values += 1
        nfMat["port \(ok ? "true" : "false") x3D \(x3D.x.isNaN ? "NaN" : "finite"), C++ \(okC == 1 ? "true" : "false")", default: 0] += 1
    default:
        print("unknown record \(r.tag)"); exit(2)
    }
}

var allOK = true
for k in order {
    let s = stats[k]!
    if s.bad != 0 { allOK = false }
    let name = k.padding(toLength: 8, withPad: " ", startingAt: 0)
    let extra = s.bad != 0 ? String(format: "  (max rel %.3g)", s.maxRel) : ""
    print(name + String(format: " records %6d  values %8d  mismatches %d", s.n, s.values, s.bad) + extra)
}
let codes = trimCodes.keys.sorted(by: >).map { "\($0 == 0 ? "ok" : String($0)): \(trimCodes[$0]!)" }.joined(separator: ", ")
print("TriangulateMatches results: \(codes); epipolarConstrain true: \(ecTrue); parallax cosine within 2e-7 of 0.9998: \(nearThreshold)")
print("matchAndtriangulate true: \(matOk) of \(st("MAT").n); fisheye::undistortPoints -1e6 (not converged / flipped): \(fundFail)")
if !twovRotErr.isEmpty {
    print(String(format: "ReconstructWithTwoViews: %d of %d scenes initialised; vs ground truth: rotation max %.3f deg, translation direction max %.3f deg",
                 twovOk, twovN, twovRotErr.max()!, twovDirErr.max()!))
} else {
    print("ReconstructWithTwoViews: \(twovOk) of \(twovN) scenes initialised")
}
if !nfTrimC.isEmpty || !nfMat.isEmpty {
    print("non-finite triangulation system, C++ TriangulateMatches (uninitialised V): \(nfTrimC.sorted { $0.key < $1.key })")
    print("non-finite triangulation system, matchAndtriangulate: \(nfMat.sorted { $0.key < $1.key })")
}
print(allOK ? "KB8 CHECK: ALL IDENTICAL" : "KB8 CHECK: MISMATCHES")
exit(allOK ? 0 : 1)
