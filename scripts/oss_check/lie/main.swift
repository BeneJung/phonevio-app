//
//  main.swift  (scripts/oss_check/lie, the "lie_check" program)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "lie".
//
//  Reads the records that oracle.cpp (the ORIGINAL C++ of the C++ ORB-SLAM3 build) wrote, recomputes
//  every output with OrbSlamSwift (Sophus.swift, G2oSE3QuatSim3.swift, Converter.swift,
//  GeometricTools.swift) from the same input bits, and compares:
//    - bit for bit (Float / Double bit patterns, a signed zero counts as a difference; two NaNs count
//      as equal whatever their sign / payload, because that depends on the operand order the compiler
//      picks for commutative instructions; they are counted and reported): every Sophus
//      SO3 / SE3 / RxSO3 / Sim3f operation (float and double), g2o SE3Quat / Sim3, the Converter
//      functions, GeometricTools::ComputeF12 and GeometricTools::Triangulate (the latter through the
//      port of Eigen's JacobiSVD<Matrix4f> in GeometricTools.swift; same true/false result required).
//  Per operation it prints the number of compared values, the number that differ and the largest
//  difference in ulp, and the first differing records in full. Exit code 0 only if nothing differs.
//
//  build / run:  scripts/oss_check/lie/build.sh <OrbSlamSwift folder> <out dir> run
//                (or: lie_oracle <code/runs> cases.bin [seed] [n]; lie_check cases.bin)
//
//  This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
//  GNU General Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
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

// MARK: - reading the oracle's file

guard CommandLine.arguments.count >= 2, let fileData = FileManager.default.contents(atPath: CommandLine.arguments[1]) else {
    print("usage: lie_check <cases.bin>  (written by lie_oracle)")
    exit(2)
}
let bytes = [UInt8](fileData)
var pos = 0
func rd32() -> UInt32 {
    var v: UInt32 = 0
    for k in 0..<4 { v |= UInt32(bytes[pos + k]) << (8 * UInt32(k)) }
    pos += 4
    return v
}
func rd64() -> UInt64 {
    var v: UInt64 = 0
    for k in 0..<8 { v |= UInt64(bytes[pos + k]) << (8 * UInt64(k)) }
    pos += 8
    return v
}
func ri() -> Int32 { Int32(bitPattern: rd32()) }
func rf() -> Float { Float(bitPattern: rd32()) }
func rd() -> Double { Double(bitPattern: rd64()) }
func rq() -> Quaternionf { let x = rf(), y = rf(), z = rf(), w = rf(); return Quaternionf(w: w, x: x, y: y, z: z) }
func rqd() -> Quaterniond { let x = rd(), y = rd(), z = rd(), w = rd(); return Quaterniond(w: w, x: x, y: y, z: z) }
func rv() -> Vector3f { let x = rf(), y = rf(), z = rf(); return Vector3f(x, y, z) }
func rvd() -> Vector3d { let x = rd(), y = rd(), z = rd(); return Vector3d(x, y, z) }
func rm3() -> Matrix3f { var m = Matrix3f(); for r in 0..<3 { for c in 0..<3 { m[r: r, c: c] = rf() } }; return m }
func rm3d() -> Matrix3d { var m = Matrix3d(); for r in 0..<3 { for c in 0..<3 { m[r: r, c: c] = rd() } }; return m }
func rm34() -> Matrix34f { var m = Matrix34f(); for r in 0..<3 { for c in 0..<4 { m[r: r, c: c] = rf() } }; return m }

// MARK: - comparison

/// Distance in ulp between two floats of the same sign class (ordered integer mapping).
func ulpF(_ a: Float, _ b: Float) -> UInt64 {
    func key(_ x: Float) -> Int64 { let i = Int64(Int32(bitPattern: x.bitPattern)); return i < 0 ? Int64(Int32.min) - i : i }
    if a.isNaN || b.isNaN { return (a.isNaN && b.isNaN) ? 0 : UInt64.max }
    return UInt64(abs(key(a) - key(b)))
}
func ulpD(_ a: Double, _ b: Double) -> UInt64 {
    func key(_ x: Double) -> Int64 { let i = Int64(bitPattern: x.bitPattern); return i < 0 ? Int64.min - i : i }
    if a.isNaN || b.isNaN { return (a.isNaN && b.isNaN) ? 0 : UInt64.max }
    let d = key(a).subtractingReportingOverflow(key(b))
    return d.overflow ? UInt64.max : d.partialValue.magnitude
}

final class Stat {
    var records = 0, values = 0, diffs = 0, maxUlp: UInt64 = 0, shown = 0, nanPairs = 0
    var badRecords = 0
}
var stats: [String: Stat] = [:]
var statOrder: [String] = []
var cur: Stat = Stat()
var curName = ""
var curBad = false
var curLines: [String] = []
func begin(_ name: String) {
    if stats[name] == nil { stats[name] = Stat(); statOrder.append(name) }
    cur = stats[name]!
    curName = name
    cur.records += 1
    curBad = false
    curLines = []
}
func end() {
    if curBad {
        cur.badRecords += 1
        if cur.shown < 3 {
            cur.shown += 1
            print("DIFF \(curName) record \(cur.records):")
            for l in curLines { print("   " + l) }
        }
    }
}
func note(_ label: String, _ s: String) { curLines.append(label + ": " + s) }
func cf(_ label: String, _ got: Float, _ exp: Float) {
    cur.values += 1
    if got.isNaN && exp.isNaN { cur.nanPairs += 1; return }
    if got.bitPattern != exp.bitPattern {
        cur.diffs += 1
        let u = ulpF(got, exp)
        cur.maxUlp = max(cur.maxUlp, u)
        curBad = true
        curLines.append("\(label): swift \(got) c++ \(exp) (\(u) ulp)")
    }
}
func cd(_ label: String, _ got: Double, _ exp: Double) {
    cur.values += 1
    if got.isNaN && exp.isNaN { cur.nanPairs += 1; return }
    if got.bitPattern != exp.bitPattern {
        cur.diffs += 1
        let u = ulpD(got, exp)
        cur.maxUlp = max(cur.maxUlp, u)
        curBad = true
        curLines.append("\(label): swift \(got) c++ \(exp) (\(u) ulp)")
    }
}
func ci(_ label: String, _ got: Int32, _ exp: Int32) {
    cur.values += 1
    if got != exp {
        cur.diffs += 1
        cur.maxUlp = UInt64.max
        curBad = true
        curLines.append("\(label): swift \(got) c++ \(exp)")
    }
}
func cq(_ l: String, _ q: Quaternionf) { cf(l + ".x", q.x, rf()); cf(l + ".y", q.y, rf()); cf(l + ".z", q.z, rf()); cf(l + ".w", q.w, rf()) }
func cq(_ l: String, _ q: Quaterniond) { cd(l + ".x", q.x, rd()); cd(l + ".y", q.y, rd()); cd(l + ".z", q.z, rd()); cd(l + ".w", q.w, rd()) }
func cv(_ l: String, _ v: Vector3f) { for i in 0..<3 { cf("\(l)[\(i)]", v[i], rf()) } }
func cv(_ l: String, _ v: Vector3d) { for i in 0..<3 { cd("\(l)[\(i)]", v[i], rd()) } }
func cm(_ l: String, _ m: Matrix3f) { for r in 0..<3 { for c in 0..<3 { cf("\(l)(\(r),\(c))", m[r: r, c: c], rf()) } } }
func cm(_ l: String, _ m: Matrix3d) { for r in 0..<3 { for c in 0..<3 { cd("\(l)(\(r),\(c))", m[r: r, c: c], rd()) } } }
func cm(_ l: String, _ m: Matrix4f) { for r in 0..<4 { for c in 0..<4 { cf("\(l)(\(r),\(c))", m[r: r, c: c], rf()) } } }
func cm(_ l: String, _ m: Matrix4d) { for r in 0..<4 { for c in 0..<4 { cd("\(l)(\(r),\(c))", m[r: r, c: c], rd()) } } }
func cm(_ l: String, _ m: Matrix34f) { for r in 0..<3 { for c in 0..<4 { cf("\(l)(\(r),\(c))", m[r: r, c: c], rf()) } } }
func cm(_ l: String, _ m: Matrix34d) { for r in 0..<3 { for c in 0..<4 { cd("\(l)(\(r),\(c))", m[r: r, c: c], rd()) } } }
func ca(_ l: String, _ a: [Float]) { for i in 0..<a.count { cf("\(l)[\(i)]", a[i], rf()) } }
func ca(_ l: String, _ a: [Double]) { for i in 0..<a.count { cd("\(l)[\(i)]", a[i], rd()) } }


// MARK: - Sophus, Scalar = Float

func so3Exp_f() {
    begin("Sophus SO3f::expAndTheta")
    let w = rv()
    note("omega", "\(w)")
    var theta: Float = 0
    let R = Sophus.SO3f.expAndTheta(w, &theta)
    cq("q", R.q); cf("theta", theta, rf())
    end()
}
func so3Log_f() {
    begin("Sophus SO3f(q) + logAndTheta")
    let q = rq()
    note("q in", "\(q)")
    let R = Sophus.SO3f(q)
    let lt = R.logAndTheta()
    cq("normalised q", R.q); cv("tangent", lt.tangent); cf("theta", lt.theta, rf())
    end()
}
func so3Mat_f() {
    begin("Sophus SO3f(Matrix3) + matrix()")
    let M = rm3()
    let R = Sophus.SO3f(M)
    cq("q", R.q); cm("matrix", R.matrix())
    end()
}
func so3Ops_f() {
    begin("Sophus SO3f product/inverse/point/matrix/cast/hat")
    let qa = rq(), qb = rq(), p = rv()
    note("qa", "\(qa)"); note("qb", "\(qb)"); note("p", "\(p)")
    let a = Sophus.SO3f(qa), b = Sophus.SO3f(qb)
    cq("a*b", (a * b).q)
    cq("a.inverse", a.inverse().q)
    cv("a*p", a * p)
    cm("a.matrix", a.matrix())
    cq("a.cast", a.toDouble().q)
    cm("hat(p)", Sophus.SO3f.hat(p))
    cm("(a*b).matrix", (a * b).matrix())
    cq("a.inverse*b", (a.inverse() * b).q)
    end()
}
func se3Ops_f() {
    begin("Sophus SE3f product/inverse/point/matrix/log/cast")
    let qa = rq(), ta = rv(), qb = rq(), tb = rv(), p = rv()
    note("qa", "\(qa)"); note("ta", "\(ta)"); note("qb", "\(qb)"); note("tb", "\(tb)")
    let a = Sophus.SE3f(qa, ta), b = Sophus.SE3f(qb, tb)
    let ab = a * b
    cq("(a*b).q", ab.unit_quaternion()); cv("(a*b).t", ab.translation())
    let ai = a.inverse()
    cq("a.inverse.q", ai.unit_quaternion()); cv("a.inverse.t", ai.translation())
    cv("a*p", a * p)
    cm("a.matrix", a.matrix())
    cm("a.matrix3x4", a.matrix3x4())
    ca("a.log", a.log())
    let ac = a.toDouble()
    cq("a.cast.q", ac.unit_quaternion()); cv("a.cast.t", ac.translation())
    let aib = a * b.inverse()
    cq("(a*b.inverse).q", aib.unit_quaternion()); cv("(a*b.inverse).t", aib.translation())
    cm("a.rotationMatrix", a.rotationMatrix())
    end()
}
func se3Rt_f() {
    begin("Sophus SE3f(R,t) / SE3f(Matrix4)")
    let R = rm3(), t = rv()
    let a = Sophus.SE3f(R, t)
    cq("SE3(R,t).q", a.unit_quaternion()); cv("SE3(R,t).t", a.translation())
    let b = Sophus.SE3f(Matrix4f(R: R, t: t))
    cq("SE3(T).q", b.unit_quaternion()); cv("SE3(T).t", b.translation())
    end()
}
func rxso3Ops_f() {
    begin("Sophus RxSO3f product/inverse/point/scale/rotationMatrix/so3/cast")
    let qa = rq(), qb = rq(), p = rv()
    note("qa", "\(qa)"); note("qb", "\(qb)")
    let a = Sophus.RxSO3f(qa), b = Sophus.RxSO3f(qb)
    cq("a*b", (a * b).quaternion)
    cq("a.inverse", a.inverse().quaternion)
    cv("a*p", a * p)
    cf("a.scale", a.scale(), rf())
    cm("a.rotationMatrix", a.rotationMatrix())
    cq("a.so3", a.so3().q)
    let castOk = ri()
    if castOk != 0 { cq("a.cast", a.toDouble().quaternion) }
    end()
}
func rxso3Sr_f() {
    begin("Sophus RxSO3f(scale, R)")
    let s = rf(), R = rm3()
    cq("q", Sophus.RxSO3f(s, R).quaternion)
    end()
}

// MARK: - Sophus, Scalar = Double

func so3Exp_d() {
    begin("Sophus SO3d::expAndTheta")
    let w = rvd()
    note("omega", "\(w)")
    var theta: Double = 0
    let R = Sophus.SO3d.expAndTheta(w, &theta)
    cq("q", R.q); cd("theta", theta, rd())
    end()
}
func so3Log_d() {
    begin("Sophus SO3d(q) + logAndTheta")
    let q = rqd()
    note("q in", "\(q)")
    let R = Sophus.SO3d(q)
    let lt = R.logAndTheta()
    cq("normalised q", R.q); cv("tangent", lt.tangent); cd("theta", lt.theta, rd())
    end()
}
func so3Mat_d() {
    begin("Sophus SO3d(Matrix3) + matrix()")
    let M = rm3d()
    let R = Sophus.SO3d(M)
    cq("q", R.q); cm("matrix", R.matrix())
    end()
}
func so3Ops_d() {
    begin("Sophus SO3d product/inverse/point/matrix/cast/hat")
    let qa = rqd(), qb = rqd(), p = rvd()
    note("qa", "\(qa)"); note("qb", "\(qb)"); note("p", "\(p)")
    let a = Sophus.SO3d(qa), b = Sophus.SO3d(qb)
    cq("a*b", (a * b).q)
    cq("a.inverse", a.inverse().q)
    cv("a*p", a * p)
    cm("a.matrix", a.matrix())
    cq("a.cast", a.toFloat().q)
    cm("hat(p)", Sophus.SO3d.hat(p))
    cm("(a*b).matrix", (a * b).matrix())
    cq("a.inverse*b", (a.inverse() * b).q)
    end()
}
func se3Ops_d() {
    begin("Sophus SE3d product/inverse/point/matrix/log/cast")
    let qa = rqd(), ta = rvd(), qb = rqd(), tb = rvd(), p = rvd()
    note("qa", "\(qa)"); note("ta", "\(ta)"); note("qb", "\(qb)"); note("tb", "\(tb)")
    let a = Sophus.SE3d(qa, ta), b = Sophus.SE3d(qb, tb)
    let ab = a * b
    cq("(a*b).q", ab.unit_quaternion()); cv("(a*b).t", ab.translation())
    let ai = a.inverse()
    cq("a.inverse.q", ai.unit_quaternion()); cv("a.inverse.t", ai.translation())
    cv("a*p", a * p)
    cm("a.matrix", a.matrix())
    cm("a.matrix3x4", a.matrix3x4())
    ca("a.log", a.log())
    let ac = a.toFloat()
    cq("a.cast.q", ac.unit_quaternion()); cv("a.cast.t", ac.translation())
    let aib = a * b.inverse()
    cq("(a*b.inverse).q", aib.unit_quaternion()); cv("(a*b.inverse).t", aib.translation())
    cm("a.rotationMatrix", a.rotationMatrix())
    end()
}
func se3Rt_d() {
    begin("Sophus SE3d(R,t) / SE3d(Matrix4)")
    let R = rm3d(), t = rvd()
    let a = Sophus.SE3d(R, t)
    cq("SE3(R,t).q", a.unit_quaternion()); cv("SE3(R,t).t", a.translation())
    let b = Sophus.SE3d(Matrix4d(R: R, t: t))
    cq("SE3(T).q", b.unit_quaternion()); cv("SE3(T).t", b.translation())
    end()
}
func rxso3Ops_d() {
    begin("Sophus RxSO3d product/inverse/point/scale/rotationMatrix/so3/cast")
    let qa = rqd(), qb = rqd(), p = rvd()
    note("qa", "\(qa)"); note("qb", "\(qb)")
    let a = Sophus.RxSO3d(qa), b = Sophus.RxSO3d(qb)
    cq("a*b", (a * b).quaternion)
    cq("a.inverse", a.inverse().quaternion)
    cv("a*p", a * p)
    cd("a.scale", a.scale(), rd())
    cm("a.rotationMatrix", a.rotationMatrix())
    cq("a.so3", a.so3().q)
    let castOk = ri()
    if castOk != 0 { cq("a.cast", a.toFloat().quaternion) }
    end()
}
func rxso3Sr_d() {
    begin("Sophus RxSO3d(scale, R)")
    let s = rd(), R = rm3d()
    cq("q", Sophus.RxSO3d(s, R).quaternion)
    end()
}

func sim3fOps() {
    begin("Sophus Sim3f product/inverse/point/scale/rotationMatrix + ORBmatcher SE3f(R, t/s)")
    let qa = rq(), ta = rv(), qb = rq(), tb = rv(), p = rv()
    note("qa", "\(qa)"); note("qb", "\(qb)")
    let a = Sophus.Sim3f(qa, ta), b = Sophus.Sim3f(qb, tb)
    let ab = a * b
    cq("(a*b).q", ab.rxso3_.quaternion); cv("(a*b).t", ab.translation())
    let ai = a.inverse()
    cq("a.inverse.q", ai.rxso3_.quaternion); cv("a.inverse.t", ai.translation())
    cv("a*p", a * p)
    cf("a.scale", a.scale(), rf())
    cm("a.rotationMatrix", a.rotationMatrix())
    let Tcw = Sophus.SE3f(a.rotationMatrix(), a.translation() / a.scale())
    cq("Tcw.q", Tcw.unit_quaternion()); cv("Tcw.t", Tcw.translation())
    end()
}

// MARK: - g2o

func cSE3Q(_ l: String, _ a: g2o.SE3Quat) { cq(l + ".r", a.rotation()); cv(l + ".t", a.translation()) }
func cSim3(_ l: String, _ a: g2o.Sim3) { cq(l + ".r", a.rotation()); cv(l + ".t", a.translation()); cd(l + ".s", a.scale(), rd()) }

func gSe3qOps() {
    begin("g2o SE3Quat ctor/product/inverse/map/log/to_homogeneous_matrix")
    let qa = rqd(), ta = rvd(), qb = rqd(), tb = rvd(), v = rvd()
    note("qa", "\(qa)"); note("ta", "\(ta)")
    let a = g2o.SE3Quat(qa, ta), b = g2o.SE3Quat(qb, tb)
    cSE3Q("a", a)
    cSE3Q("a*b", a * b)
    cSE3Q("a.inverse", a.inverse())
    cv("a.map", a.map(v))
    cv("a*v", a * v)
    ca("a.log", a.log())
    cm("a.to_homogeneous_matrix", a.to_homogeneous_matrix())
    end()
}
func gSe3qR() {
    begin("g2o SE3Quat(R,t)")
    let R = rm3d(), t = rvd()
    cSE3Q("SE3Quat(R,t)", g2o.SE3Quat(R, t))
    end()
}
func gSe3qExp() {
    begin("g2o SE3Quat::exp")
    var u = [Double](repeating: 0, count: 6)
    for i in 0..<6 { u[i] = rd() }
    note("update", "\(u)")
    cSE3Q("exp", g2o.SE3Quat.exp(u))
    end()
}
func gSim3Upd() {
    begin("g2o Sim3(Vector7d update)")
    var u = [Double](repeating: 0, count: 7)
    for i in 0..<7 { u[i] = rd() }
    note("update", "\(u)")
    cSim3("Sim3(update)", g2o.Sim3(u))
    end()
}
func gSim3Ops() {
    begin("g2o Sim3 product/inverse/map/log")
    let qa = rqd(), ta = rvd(), sa = rd(), qb = rqd(), tb = rvd(), sb = rd(), v = rvd()
    note("a", "\(qa) \(ta) \(sa)")
    let a = g2o.Sim3(qa, ta, sa), b = g2o.Sim3(qb, tb, sb)
    cSim3("a*b", a * b)
    cSim3("a.inverse", a.inverse())
    cv("a.map", a.map(v))
    ca("a.log", a.log())
    end()
}
func gSim3R() {
    begin("g2o Sim3(R,t,s)")
    let R = rm3d(), t = rvd(), s = rd()
    cSim3("Sim3(R,t,s)", g2o.Sim3(R, t, s))
    end()
}

// MARK: - Converter

func cToSE3Quat() {
    begin("Converter::toSE3Quat(SE3f)")
    let q = rq(), t = rv()
    cSE3Q("toSE3Quat", Converter.toSE3Quat(Sophus.SE3f(q, t)))
    end()
}
func cToSophusMat() {
    begin("Converter::toSophus(cv::Mat 4x4)")
    var T = Matrix4f()
    for r in 0..<4 { for c in 0..<4 { T[r: r, c: c] = rf() } }
    let s = Converter.toSophus(T)
    cq("q", s.unit_quaternion()); cv("t", s.translation())
    end()
}
func cToSophusSim3() {
    begin("Converter::toSophus(g2o::Sim3)")
    let r = rqd(), t = rvd(), sc = rd()
    let s = Converter.toSophus(g2o.Sim3(r, t, sc))
    cq("q", s.rxso3_.quaternion); cv("t", s.translation())
    end()
}
func cToMat3f() {
    begin("Converter::toMatrix3f / toVector3f (MLPnP)")
    var R = [[Double]](repeating: [0, 0, 0], count: 3)
    for i in 0..<9 { R[i / 3][i % 3] = rd() }
    let t = [rd(), rd(), rd()]
    cm("toMatrix3f", Converter.toMatrix3f(R))
    cv("toVector3f", Converter.toVector3f(t))
    end()
}

// MARK: - GeometricTools

func gtF12() {
    begin("GeometricTools::ComputeF12")
    let q1 = rq(), t1 = rv(), K1 = [rf(), rf(), rf(), rf()], q2 = rq(), t2 = rv(), K2 = [rf(), rf(), rf(), rf()]
    let F = GeometricTools.ComputeF12(Sophus.SE3f(q1, t1), Pinhole(K1).toK_(), Sophus.SE3f(q2, t2), Pinhole(K2).toK_())
    cm("F12", F)
    end()
}
var triCount = 0
func gtTri() {
    begin("GeometricTools::Triangulate")
    let x1 = rv(), x2 = rv(), T1 = rm34(), T2 = rm34()
    note("x1", "\(x1)"); note("x2", "\(x2)")
    var x3D = Vector3f(0, 0, 0)
    let ok = GeometricTools.Triangulate(x1, x2, T1, T2, &x3D)
    ci("ok", ok ? 1 : 0, ri())
    cv("x3D", x3D)
    end()
}

// MARK: - main loop

let t0 = Date()
loop: while pos < bytes.count {
    let op = ri()
    switch op {
    case -1: break loop
    case 10: so3Exp_f()
    case 11: so3Exp_d()
    case 12: so3Log_f()
    case 13: so3Log_d()
    case 14: so3Mat_f()
    case 15: so3Mat_d()
    case 16: so3Ops_f()
    case 17: so3Ops_d()
    case 18: se3Ops_f()
    case 19: se3Ops_d()
    case 20: se3Rt_f()
    case 21: se3Rt_d()
    case 22: rxso3Ops_f()
    case 23: rxso3Ops_d()
    case 24: rxso3Sr_f()
    case 25: rxso3Sr_d()
    case 26: sim3fOps()
    case 40: gSe3qOps()
    case 41: gSe3qR()
    case 42: gSe3qExp()
    case 43: gSim3Upd()
    case 44: gSim3Ops()
    case 45: gSim3R()
    case 60: cToSE3Quat()
    case 61: cToSophusMat()
    case 62: cToSophusSim3()
    case 63: cToMat3f()
    case 80: gtF12()
    case 81: gtTri()
    default:
        print("unknown op \(op) at byte \(pos - 4)")
        exit(2)
    }
}
if pos != bytes.count { print("trailing bytes: read \(pos) of \(bytes.count)"); exit(2) }

print("")
func pad(_ s: String, _ n: Int, left: Bool = false) -> String {
    if s.count >= n { return s }
    let f = String(repeating: " ", count: n - s.count)
    return left ? f + s : s + f
}
print(pad("operation", 78) + pad("records", 9, left: true) + pad("values", 10, left: true) + pad("diff", 8, left: true)
      + pad("badrec", 8, left: true) + pad("max ulp", 12, left: true))
var totalValues = 0, totalDiffs = 0, totalRecords = 0, totalNaN = 0
for name in statOrder {
    let s = stats[name]!
    totalValues += s.values; totalDiffs += s.diffs; totalRecords += s.records; totalNaN += s.nanPairs
    let mu = s.maxUlp == UInt64.max ? "inf" : String(s.maxUlp)
    print(pad(name, 78) + pad(String(s.records), 9, left: true) + pad(String(s.values), 10, left: true)
          + pad(String(s.diffs), 8, left: true) + pad(String(s.badRecords), 8, left: true) + pad(mu, 12, left: true))
}
print("")
print("records \(totalRecords), values \(totalValues), differing values \(totalDiffs) (\(String(format: "%.2f", Date().timeIntervalSince(t0))) s)")
if totalNaN > 0 {
    // Both sides NaN: the sign / payload of a NaN depends on which operand the compiler puts first in a
    // commutative instruction (fadd / fmul), which neither source fixes, so it is not compared.
    print("NaN on both sides (sign and payload not compared): \(totalNaN) values")
}
if totalDiffs == 0 {
    print("ALL IDENTICAL")
    exit(0)
}
print("DIFFERENCES FOUND")
exit(1)
