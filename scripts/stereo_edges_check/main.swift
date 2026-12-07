//
//  main.swift (scripts/stereo_edges_check)
//  phonevio: verification of the stereo / two-camera optimiser error terms of the Swift port of
//  ORB-SLAM3 (OrbSlamSwift/G2oTypes.swift etc.).
//
//  The Swift side of the check. It reads the two files the C++ oracle (oracle.cpp: the ORIGINAL
//  ORB-SLAM3 and g2o classes of the C++ ORB-SLAM3 library) wrote, rebuilds every vertex, edge and problem
//  with OrbSlamSwift from the same bit patterns and compares.
//
//    check_swift <edges.txt> <ba.txt>
//
//  edges.txt (see oracle.cpp for the record layout):
//    CAM2   imuCamPoseAddCamera2 (the num_cams > 1 block of ImuCamPose(Frame*)) and VertexPose oplus
//           with two cameras;
//    VST / VSTP / VMO / VMOP   EdgeStereo, EdgeStereoOnlyPose (+ GetHessian), EdgeMono(cam_idx),
//           EdgeMonoOnlyPose(cam_idx) (+ GetHessian) on two-camera poses;
//    TB / TBP   EdgeSE3ProjectXYZToBody, EdgeSE3ProjectXYZOnlyPoseToBody (Pinhole and KannalaBrandt8);
//    SS / SSP   g2o.EdgeStereoSE3ProjectXYZ, g2o.EdgeStereoSE3ProjectXYZOnlyPose:
//    error, chi2, Huber rho of chi2 (robustify), isDepthPositive, every Jacobian: BIT FOR BIT
//    (two NaNs count as equal).
//  ba.txt: the four synthetic problems (BA6, PO, BAI, POI; Levenberg or Gauss-Newton, 10
//  iterations) through the port's solver against g2o. Bit for bit: the robust chi2 before the run
//  and the number of iterations. The final robust chi2, every edge's chi2 and every estimate are
//  compared as |Swift - C++| / max(1, |C++|). The solver is not bit-exact in the Schur complement
//  products (PORTING.md section 5), and over 10 Levenberg steps a bundle adjustment amplifies
//  last-bit differences: each problem is therefore also run twice with one input changed by 1 ulp,
//  and per class of values the largest difference to the C++ must stay below
//  max(BA_TOL, 10 x the largest change those 1-ulp input changes cause). The pose-only problems
//  (no Schur complement) come out bit-identical.
//
//  Prints one line per compared quantity, "RESULT: ALL PASSED" or "RESULT: <n> FAILURES" and
//  "STEREO EDGES CHECK PASSED" / "FAILED";
//  the exit status is 0 only if everything passes. Build and run with build.sh (same folder).
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard.
//

import Foundation
import simd

/// Floor of the bound on |Swift - C++| / max(1, |C++|) of the optimisation results.
let BA_TOL = 1e-10

// MARK: - bookkeeping (arrays only: deterministic order)

final class Stats {
    var names: [String] = []
    var checked: [Int] = []
    var bad: [Int] = []
    var maxUlp: [UInt64] = []
    var maxRel: [Double] = []
    var tol: [Double] = []
    var shown: [Int] = []
    var totalBad = 0

    func idx(_ name: String) -> Int {
        if let i = names.firstIndex(of: name) { return i }
        names.append(name); checked.append(0); bad.append(0); maxUlp.append(0); maxRel.append(0); tol.append(-1); shown.append(0)
        return names.count - 1
    }
    func record(_ name: String, _ ok: Bool, _ ulp: UInt64, _ detail: @autoclosure () -> String) {
        let i = idx(name)
        checked[i] += 1
        if !ok {
            bad[i] += 1
            totalBad += 1
            maxUlp[i] = max(maxUlp[i], ulp)
            if shown[i] < 5 { shown[i] += 1; print("  MISMATCH \(name): \(detail())") }
        }
    }
    func recordRel(_ name: String, _ rel: Double, _ tolerance: Double, _ detail: @autoclosure () -> String) {
        let i = idx(name)
        checked[i] += 1
        tol[i] = tolerance
        if rel > maxRel[i] || rel.isNaN { maxRel[i] = rel }
        if !(rel <= tolerance) {
            bad[i] += 1
            totalBad += 1
            if shown[i] < 5 { shown[i] += 1; print("  OUT OF TOLERANCE \(name): rel \(rel) \(detail())") }
        }
    }
    func report() -> Int32 {
        for i in 0..<names.count {
            let s: String
            if tol[i] >= 0 {
                s = (bad[i] == 0 ? "within \(tol[i])" : "\(bad[i]) beyond \(tol[i])") + " (max rel \(String(format: "%.3g", maxRel[i])))"
            } else {
                s = bad[i] == 0 ? "identical" : "\(bad[i]) differ (max \(maxUlp[i]) ulp)"
            }
            let name = names[i].padding(toLength: max(34, names[i].count), withPad: " ", startingAt: 0)
            let count = String(repeating: " ", count: max(0, 9 - "\(checked[i])".count)) + "\(checked[i])"
            print("  \(name) \(count) compared, \(s)")
        }
        if totalBad == 0 { print("RESULT: ALL PASSED"); return 0 }
        print("RESULT: \(totalBad) FAILURES")
        return 1
    }
}
let stats = Stats()

/// Branch counters (added by the adversarial check): which regimes the edge records reached, per
/// record tag. checkEdges fails if a regime listed in requiredBranches was never reached.
final class Branches {
    var names: [String] = [], counts: [Int] = []
    func hit(_ n: String) {
        if let i = names.firstIndex(of: n) { counts[i] += 1 } else { names.append(n); counts.append(1) }
    }
    func count(_ n: String) -> Int { names.firstIndex(of: n).map { counts[$0] } ?? 0 }
}
let branches = Branches()

func ulpD(_ a: Double, _ b: Double) -> UInt64 {
    func key(_ x: Double) -> Int64 { let u = Int64(bitPattern: x.bitPattern); return u < 0 ? -(u & 0x7fff_ffff_ffff_ffff) : u }
    let d = key(a).subtractingReportingOverflow(key(b))
    return d.overflow ? UInt64.max : UInt64(d.partialValue.magnitude)
}
func same(_ a: Double, _ b: Double) -> Bool { a.bitPattern == b.bitPattern || (a.isNaN && b.isNaN) }

// MARK: - reading

func hexF(_ s: Substring) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }
func hexD(_ s: Substring) -> Double { Double(bitPattern: UInt64(s, radix: 16)!) }

struct Rec {
    let t: [Substring]
    var i = 1
    let line: Int
    init(_ s: Substring, _ line: Int) { t = s.split(separator: " "); self.line = line }
    var tag: Substring { t[0] }
    mutating func f() -> Float { defer { i += 1 }; return hexF(t[i]) }
    mutating func d() -> Double { defer { i += 1 }; return hexD(t[i]) }
    mutating func n() -> Int { defer { i += 1 }; return Int(t[i])! }
    mutating func v3() -> Vector3d { let a = d(), b = d(), c = d(); return Vector3d(a, b, c) }
    mutating func v3f() -> Vector3f { let a = f(), b = f(), c = f(); return Vector3f(a, b, c) }
    /// 3x3, row by row
    mutating func m3() -> Matrix3d {
        var M = Matrix3d()
        for r in 0..<3 { for c in 0..<3 { M[c][r] = d() } }
        return M
    }
    /// rows cols, then row by row
    mutating func mx() -> MatrixXd {
        let rows = n(), cols = n()
        var v: [Double] = []
        for _ in 0..<(rows * cols) { v.append(d()) }
        return MatrixXd(rows: rows, cols: cols, rowMajor: v)
    }
    mutating func cam() -> GeometricCamera {
        let type = n(), np = n()
        var p: [Float] = []
        for _ in 0..<np { p.append(f()) }
        return type == 0 ? Pinhole(p) : KannalaBrandt8(p)
    }
    /// raw quaternion (w, x, y, z) as floats and a float translation: Sophus::SE3f(Quaternionf(w,x,y,z), t)
    mutating func se3f() -> Sophus.SE3f {
        let w = f(), x = f(), y = f(), z = f()
        let t = v3f()
        return Sophus.SE3f(Quaternionf(w: w, x: x, y: y, z: z), t)
    }
    /// raw quaternion (w, x, y, z) and translation, doubles: g2o::SE3Quat(Quaterniond(w,x,y,z), t)
    mutating func se3quat() -> g2o.SE3Quat {
        let w = d(), x = d(), y = d(), z = d()
        let t = v3()
        return g2o.SE3Quat(Quaterniond(w: w, x: x, y: y, z: z), t)
    }

    // comparisons against the next values of the record
    mutating func cmp(_ name: String, _ s: Double) {
        let c = d()
        if !s.isFinite { branches.hit("\(tag) non-finite value") }
        stats.record(name, same(s, c), ulpD(s, c), "line \(line): swift \(s) c++ \(c)")
    }
    mutating func cmp(_ name: String, _ s: Vector3d) { for k in 0..<3 { cmp(name, s[k]) } }
    mutating func cmp(_ name: String, _ s: Matrix3d) { for r in 0..<3 { for c in 0..<3 { cmp(name, s[c][r]) } } }
    mutating func cmpInt(_ name: String, _ s: Int) {
        let c = n()
        if name.contains("isDepth") { branches.hit("\(tag) isDepthPositive \(s)") }
        stats.record(name, s == c, 0, "line \(line): swift \(s) c++ \(c)")
    }
    mutating func cmp(_ name: String, _ s: MatrixXd) {
        let rows = n(), cols = n()
        if rows != s.rows || cols != s.cols {
            stats.record(name + " (size)", false, 0, "line \(line): swift \(s.rows)x\(s.cols) c++ \(rows)x\(cols)")
            i += rows * cols
            return
        }
        for r in 0..<rows { for c in 0..<cols { cmp(name, s[r, c]) } }
    }
    mutating func cmpErr(_ name: String, _ e: g2o.Edge) { for k in 0..<e.dimension() { cmp(name + " error", e._error[k]) } }
    /// chi2, then delta and the Huber rho of chi2
    mutating func cmpChi2Rho(_ name: String, _ e: g2o.Edge) {
        let chi2 = e.chi2()
        cmp(name + " chi2", chi2)
        let delta = d()
        let dsqr = delta * delta
        branches.hit("\(tag) Huber " + (chi2 < dsqr ? "chi2 < delta^2" : chi2 == dsqr ? "chi2 == delta^2" : chi2 > dsqr ? "chi2 > delta^2" : "chi2 NaN"))
        let rk = g2o.RobustKernelHuber()
        rk.setDelta(delta)
        cmp(name + " rho", rk.robustify(chi2))
    }
}

func readLines(_ path: String) -> [Substring] {
    guard let data = FileManager.default.contents(atPath: path), let s = String(data: data, encoding: .utf8) else {
        print("cannot read \(path)"); exit(2)
    }
    return s.split(separator: "\n")
}

// MARK: - two-camera pose (CAM2)

/// The ImuCamPose of the oracle's record, camera 0 as written; returns the fields of camera 1 too.
func readPose(_ r: inout Rec, _ cams: [GeometricCamera]) -> (ImuCamPose, Int) {
    var p = ImuCamPose()
    p.Rwb = r.m3(); p.twb = r.v3()
    let nc = r.n()
    for _ in 0..<nc {
        p.Rcw.append(r.m3()); p.tcw.append(r.v3()); p.Rcb.append(r.m3()); p.tcb.append(r.v3())
        p.Rbc.append(r.m3()); p.tbc.append(r.v3())
    }
    p.bf = r.d()
    p.pCamera = Array(cams.prefix(nc))
    p.Rwb0 = p.Rwb
    p.DR = Matrix3d.identity
    return (p, nc)
}

func cmpPose(_ r: inout Rec, _ name: String, _ p: ImuCamPose) {
    r.cmp(name + " Rwb", p.Rwb); r.cmp(name + " twb", p.twb)
    r.cmpInt(name + " num_cams", p.Rcw.count)
    for i in 0..<p.Rcw.count {
        r.cmp(name + " Rcw[\(i)]", p.Rcw[i]); r.cmp(name + " tcw[\(i)]", p.tcw[i])
        r.cmp(name + " Rcb[\(i)]", p.Rcb[i]); r.cmp(name + " tcb[\(i)]", p.tcb[i])
        r.cmp(name + " Rbc[\(i)]", p.Rbc[i]); r.cmp(name + " tbc[\(i)]", p.tbc[i])
    }
    r.cmp(name + " bf", p.bf)
}

func checkCam2(_ r: inout Rec) -> VertexPose {
    let c0 = r.cam(), c1 = r.cam()
    let Trl = r.se3f()
    // the C++ ImuCamPose(Frame*): camera 0 taken as written, camera 1 rebuilt by the Swift block
    let save = r.i
    var (p, nc) = readPose(&r, [c0, c1])
    precondition(nc == 2)
    var p0 = p
    p0.Rcw = [p.Rcw[0]]; p0.tcw = [p.tcw[0]]; p0.Rcb = [p.Rcb[0]]; p0.tcb = [p.tcb[0]]
    p0.Rbc = [p.Rbc[0]]; p0.tbc = [p.tbc[0]]; p0.pCamera = [c0]
    imuCamPoseAddCamera2(&p0, Trl, c1)
    r.i = save
    cmpPose(&r, "ImuCamPose(Frame*) 2 cams", p0)
    p = p0
    let VP = VertexPose()
    VP.setEstimate(p)
    let nUpd = r.n()
    for _ in 0..<nUpd {
        var u = [Double](repeating: 0, count: 6)
        for j in 0..<6 { u[j] = r.d() }
        u.withUnsafeMutableBufferPointer { VP.oplus($0.baseAddress!) }
    }
    cmpPose(&r, "VertexPose oplus 2 cams", VP._estimate)
    return VP
}

// MARK: - edge records

func checkEdges(_ path: String) {
    var VP: VertexPose? = nil
    var counts = [Int](repeating: 0, count: 9)
    let tags = ["CAM2", "VST", "VSTP", "VMO", "VMOP", "TB", "TBP", "SS", "SSP"]
    for (ln, line) in readLines(path).enumerated() {
        var r = Rec(line, ln + 1)
        if let k = tags.firstIndex(of: String(r.tag)) { counts[k] += 1 }
        switch r.tag {
        case "CAM2":
            VP = checkCam2(&r)
        case "VST":
            let cam_idx = r.n()
            let VPt = g2o.VertexSBAPointXYZ(); VPt.setEstimate(r.v3())
            let e = EdgeStereo(cam_idx)
            e.setVertex(0, VPt); e.setVertex(1, VP!); e.setMeasurement(r.v3()); e.setInformation(r.mx())
            e.computeError()
            r.cmpErr("EdgeStereo", e); r.cmpChi2Rho("EdgeStereo", e)
            e.linearizeOplus()
            r.cmp("EdgeStereo J point", e._jacobianOplusXi); r.cmp("EdgeStereo J pose", e._jacobianOplusXj)
        case "VSTP":
            let cam_idx = r.n()
            let e = EdgeStereoOnlyPose(r.v3f(), cam_idx)
            e.setVertex(0, VP!); e.setMeasurement(r.v3()); e.setInformation(r.mx())
            e.computeError()
            r.cmpErr("EdgeStereoOnlyPose", e); r.cmpChi2Rho("EdgeStereoOnlyPose", e)
            e.linearizeOplus()
            r.cmp("EdgeStereoOnlyPose J", e._jacobianOplusXi)
            r.cmp("EdgeStereoOnlyPose GetHessian", e.GetHessian())
        case "VMO":
            let cam_idx = r.n()
            let VPt = g2o.VertexSBAPointXYZ(); VPt.setEstimate(r.v3())
            let e = EdgeMono(cam_idx)
            let o0 = r.d(), o1 = r.d()
            e.setVertex(0, VPt); e.setVertex(1, VP!); e.setMeasurement(Vector2d(o0, o1)); e.setInformation(r.mx())
            e.computeError()
            r.cmpErr("EdgeMono 2 cams", e); r.cmpChi2Rho("EdgeMono 2 cams", e)
            r.cmpInt("EdgeMono 2 cams isDepthPositive", e.isDepthPositive() ? 1 : 0)
            e.linearizeOplus()
            r.cmp("EdgeMono 2 cams J point", e._jacobianOplusXi); r.cmp("EdgeMono 2 cams J pose", e._jacobianOplusXj)
        case "VMOP":
            let cam_idx = r.n()
            let e = EdgeMonoOnlyPose(r.v3f(), cam_idx)
            let o0 = r.d(), o1 = r.d()
            e.setVertex(0, VP!); e.setMeasurement(Vector2d(o0, o1)); e.setInformation(r.mx())
            e.computeError()
            r.cmpErr("EdgeMonoOnlyPose 2 cams", e); r.cmpChi2Rho("EdgeMonoOnlyPose 2 cams", e)
            r.cmpInt("EdgeMonoOnlyPose 2 cams isDepthPos.", e.isDepthPositive() ? 1 : 0)
            e.linearizeOplus()
            r.cmp("EdgeMonoOnlyPose 2 cams J", e._jacobianOplusXi)
            r.cmp("EdgeMonoOnlyPose 2 cams GetHessian", e.GetHessian())
        case "TB", "TBP":
            let cam = r.cam()
            let VS = g2o.VertexSE3Expmap(); VS.setEstimate(r.se3quat())
            let mTrl = Converter.toSE3Quat(r.se3f())
            let Xw = r.v3()
            let o0 = r.d(), o1 = r.d()
            let info = r.mx()
            if r.tag == "TB" {
                let VPt = g2o.VertexSBAPointXYZ(); VPt.setEstimate(Xw)
                let e = EdgeSE3ProjectXYZToBody()
                e.setVertex(0, VPt); e.setVertex(1, VS); e.setMeasurement(Vector2d(o0, o1)); e.setInformation(info)
                e.mTrl = mTrl; e.pCamera = cam
                e.computeError()
                let nm = "EdgeSE3ProjectXYZToBody" + (cam is KannalaBrandt8 ? " KB8" : "")
                r.cmpErr(nm, e); r.cmpChi2Rho(nm, e)
                r.cmpInt(nm + " isDepthPositive", e.isDepthPositive() ? 1 : 0)
                e.linearizeOplus()
                r.cmp(nm + " J point", e._jacobianOplusXi); r.cmp(nm + " J pose", e._jacobianOplusXj)
            } else {
                let e = EdgeSE3ProjectXYZOnlyPoseToBody()
                e.setVertex(0, VS); e.setMeasurement(Vector2d(o0, o1)); e.setInformation(info)
                e.mTrl = mTrl; e.pCamera = cam; e.Xw = Xw
                e.computeError()
                let nm = "EdgeSE3ProjectXYZOnlyPoseToBody" + (cam is KannalaBrandt8 ? " KB8" : "")
                r.cmpErr(nm, e); r.cmpChi2Rho(nm, e)
                r.cmpInt(nm + " isDepthPositive", e.isDepthPositive() ? 1 : 0)
                e.linearizeOplus()
                r.cmp(nm + " J", e._jacobianOplusXi)
            }
        case "SS", "SSP":
            let fx = Double(r.f()), fy = Double(r.f()), cx = Double(r.f()), cy = Double(r.f()), bf = Double(r.f())
            let VS = g2o.VertexSE3Expmap(); VS.setEstimate(r.se3quat())
            let Xw = r.v3(), obs = r.v3(), info = r.mx()
            if r.tag == "SS" {
                let VPt = g2o.VertexSBAPointXYZ(); VPt.setEstimate(Xw)
                let e = g2o.EdgeStereoSE3ProjectXYZ()
                e.setVertex(0, VPt); e.setVertex(1, VS); e.setMeasurement(obs); e.setInformation(info)
                e.fx = fx; e.fy = fy; e.cx = cx; e.cy = cy; e.bf = bf
                e.computeError()
                r.cmpErr("g2o.EdgeStereoSE3ProjectXYZ", e); r.cmpChi2Rho("g2o.EdgeStereoSE3ProjectXYZ", e)
                r.cmpInt("g2o.EdgeStereoSE3ProjectXYZ isDepthPos.", e.isDepthPositive() ? 1 : 0)
                e.linearizeOplus()
                r.cmp("g2o.EdgeStereoSE3ProjectXYZ J point", e._jacobianOplusXi)
                r.cmp("g2o.EdgeStereoSE3ProjectXYZ J pose", e._jacobianOplusXj)
            } else {
                let e = g2o.EdgeStereoSE3ProjectXYZOnlyPose()
                e.setVertex(0, VS); e.setMeasurement(obs); e.setInformation(info)
                e.fx = fx; e.fy = fy; e.cx = cx; e.cy = cy; e.bf = bf; e.Xw = Xw
                e.computeError()
                r.cmpErr("g2o.EdgeStereoSE3ProjectXYZOnlyPose", e); r.cmpChi2Rho("g2o.EdgeStereoSE3ProjectXYZOnlyPose", e)
                r.cmpInt("g2o.EdgeStereoSE3PXYZOnlyPose isDepthPos.", e.isDepthPositive() ? 1 : 0)
                e.linearizeOplus()
                r.cmp("g2o.EdgeStereoSE3ProjectXYZOnlyPose J", e._jacobianOplusXi)
            }
        default:
            print("unknown record \(r.tag) on line \(ln + 1)"); exit(2)
        }
        if r.i != r.t.count { print("record \(r.tag) line \(ln + 1): \(r.t.count - r.i) values left over"); exit(2) }
    }
    print("edge records: " + zip(tags, counts).map { "\($0.0) \($0.1)" }.joined(separator: ", "))
    // regimes every edge type must reach (the border cases at the end of edges.txt reach the rare ones)
    print("branches reached:")
    for i in 0..<branches.names.count { print("  \(branches.names[i]): \(branches.counts[i])") }
    var required: [String] = []
    for t in ["VST", "VSTP", "VMO", "VMOP", "TB", "TBP", "SS", "SSP"] {
        required += ["\(t) Huber chi2 < delta^2", "\(t) Huber chi2 == delta^2", "\(t) Huber chi2 > delta^2",
                     "\(t) Huber chi2 NaN", "\(t) non-finite value"]
        if t != "VST" && t != "VSTP" { required += ["\(t) isDepthPositive 0", "\(t) isDepthPositive 1"] }
    }
    for n in required where branches.count(n) == 0 {
        print("  BRANCH NEVER REACHED: \(n)")
        stats.totalBad += 1
    }
}

// MARK: - optimisation problems

/// One run of a problem: the values compared bit for bit and those compared with a tolerance,
/// each with the C++ value of the record.
struct RunResult {
    var exactNames: [String] = [], exactSwift: [Double] = [], exactCpp: [Double] = []
    var relNames: [String] = [], relSwift: [Double] = [], relCpp: [Double] = []
}
extension Rec {
    mutating func exact(_ res: inout RunResult, _ name: String, _ s: Double) {
        res.exactNames.append(name); res.exactSwift.append(s); res.exactCpp.append(d())
    }
    mutating func exactInt(_ res: inout RunResult, _ name: String, _ s: Int) {
        res.exactNames.append(name); res.exactSwift.append(Double(s)); res.exactCpp.append(Double(n()))
    }
    mutating func relv(_ res: inout RunResult, _ name: String, _ s: Double) {
        res.relNames.append(name); res.relSwift.append(s); res.relCpp.append(d())
    }
}

/// One input of a problem changed by 1 ulp: the translation x (variant 1) or y (variant 2) of pose 0.
func perturbed(_ t: Vector3d, _ variant: Int) -> Vector3d {
    var u = t
    if variant == 1 { u.x = u.x.nextUp } else { u.y = u.y.nextDown }
    return u
}

func runProblem(_ r: inout Rec, _ res: inout RunResult, _ kind: String, _ opt: g2o.SparseOptimizer, _ edges: [g2o.Edge]) {
    _ = opt.initializeOptimization()
    opt.computeActiveErrors()
    r.exact(&res, "\(kind) robust chi2 before", opt.activeRobustChi2())
    let its = opt.optimize(10)
    r.exactInt(&res, "\(kind) iterations", its)
    opt.computeActiveErrors()
    r.relv(&res, "\(kind) robust chi2 after", opt.activeRobustChi2())
    let ne = r.n()
    precondition(ne == edges.count)
    for e in edges { r.relv(&res, "\(kind) edge chi2 after", e.chi2()) }
}

func solveSE3Problem(_ r: inout Rec, _ perturb: Int) -> RunResult {
    var res = RunResult()
    let kind = String(r.tag)
    let onlyPose = kind == "PO"
    let cl = r.cam(), cr = r.cam()
    let mbf = r.f()
    let mTrl = Converter.toSE3Quat(r.se3f())
    let fx = Double(cl.getParameter(0)), fy = Double(cl.getParameter(1)), cx = Double(cl.getParameter(2)), cy = Double(cl.getParameter(3))

    let opt = g2o.SparseOptimizer()
    let solver = g2o.OptimizationAlgorithmLevenberg(g2o.BlockSolver_6_3(onlyPose ? g2o.LinearSolverDense() : g2o.LinearSolverEigen()))
    opt.setAlgorithm(solver)
    let nP = r.n()
    for _ in 0..<nP {
        let id = r.n(), fixed = r.n() == 1
        var T = r.se3quat()
        if perturb > 0 && id == 0 { T.setTranslation(perturbed(T.translation(), perturb)) }   // 1 ulp
        let v = g2o.VertexSE3Expmap(); v.setEstimate(T); v.setId(id); v.setFixed(fixed)
        _ = opt.addVertex(v)
    }
    var nX = 0
    if !onlyPose {
        nX = r.n()
        for j in 0..<nX {
            let v = g2o.VertexSBAPointXYZ(); v.setEstimate(r.v3()); v.setId(nP + j); v.setMarginalized(true)
            _ = opt.addVertex(v)
        }
    }
    let ne = r.n()
    var edges: [g2o.Edge] = []
    for _ in 0..<ne {
        let type = r.n(), v0 = r.n(), v1 = r.n()
        let obs = r.v3(), inf = r.d(), delta = r.d()
        var e: g2o.Edge
        if !onlyPose {
            if type == 0 {
                let s = g2o.EdgeStereoSE3ProjectXYZ()
                s.setVertex(0, opt.vertex(v0)!); s.setVertex(1, opt.vertex(v1)!); s.setMeasurement(obs)
                s.setInformation(Matrix3d(diagonal: Vector3d(inf, inf, inf)))
                s.fx = fx; s.fy = fy; s.cx = cx; s.cy = cy; s.bf = Double(mbf); e = s
            } else if type == 1 {
                let s = EdgeSE3ProjectXYZ()
                s.setVertex(0, opt.vertex(v0)!); s.setVertex(1, opt.vertex(v1)!); s.setMeasurement(Vector2d(obs.x, obs.y))
                s.setInformation(Matrix2d(diagonal: Vector2d(inf, inf))); s.pCamera = cl; e = s
            } else {
                let s = EdgeSE3ProjectXYZToBody()
                s.setVertex(0, opt.vertex(v0)!); s.setVertex(1, opt.vertex(v1)!); s.setMeasurement(Vector2d(obs.x, obs.y))
                s.setInformation(Matrix2d(diagonal: Vector2d(inf, inf))); s.mTrl = mTrl; s.pCamera = cr; e = s
            }
        } else {
            let Xw = r.v3()
            if type == 0 {
                let s = g2o.EdgeStereoSE3ProjectXYZOnlyPose()
                s.setVertex(0, opt.vertex(0)!); s.setMeasurement(obs)
                s.setInformation(Matrix3d(diagonal: Vector3d(inf, inf, inf)))
                s.fx = fx; s.fy = fy; s.cx = cx; s.cy = cy; s.bf = Double(mbf); s.Xw = Xw; e = s
            } else if type == 1 {
                let s = EdgeSE3ProjectXYZOnlyPose()
                s.setVertex(0, opt.vertex(0)!); s.setMeasurement(Vector2d(obs.x, obs.y))
                s.setInformation(Matrix2d(diagonal: Vector2d(inf, inf))); s.pCamera = cl; s.Xw = Xw; e = s
            } else {
                let s = EdgeSE3ProjectXYZOnlyPoseToBody()
                s.setVertex(0, opt.vertex(0)!); s.setMeasurement(Vector2d(obs.x, obs.y))
                s.setInformation(Matrix2d(diagonal: Vector2d(inf, inf))); s.mTrl = mTrl; s.pCamera = cr; s.Xw = Xw; e = s
            }
        }
        if delta > 0 { let rk = g2o.RobustKernelHuber(); e.setRobustKernel(rk); rk.setDelta(delta) }
        _ = opt.addEdge(e)
        edges.append(e)
    }
    runProblem(&r, &res, kind, opt, edges)
    for i in 0..<nP {
        let T = (opt.vertex(i) as! g2o.VertexSE3Expmap).estimate()
        let q = T.rotation()
        r.relv(&res, "\(kind) pose", q.w); r.relv(&res, "\(kind) pose", q.x); r.relv(&res, "\(kind) pose", q.y); r.relv(&res, "\(kind) pose", q.z)
        let t = T.translation()
        for k in 0..<3 { r.relv(&res, "\(kind) pose", t[k]) }
    }
    for j in 0..<nX {
        let X = (opt.vertex(nP + j) as! g2o.VertexSBAPointXYZ).estimate()
        for k in 0..<3 { r.relv(&res, "\(kind) point", X[k]) }
    }
    return res
}

func solvePoseProblem(_ r: inout Rec, _ perturb: Int) -> RunResult {
    var res = RunResult()
    let kind = String(r.tag)
    let onlyPose = kind == "POI"
    let c0 = r.cam(), c1 = r.cam()
    let Rbc0 = r.m3(), tbc0 = r.v3(), Rbc1 = r.m3(), tbc1 = r.v3(), bf = r.d()

    let opt = g2o.SparseOptimizer()
    if onlyPose {
        opt.setAlgorithm(g2o.OptimizationAlgorithmGaussNewton(g2o.BlockSolverX(g2o.LinearSolverDense())))
    } else {
        opt.setAlgorithm(g2o.OptimizationAlgorithmLevenberg(g2o.BlockSolverX(g2o.LinearSolverEigen())))
    }
    let nP = r.n()
    for _ in 0..<nP {
        let id = r.n(), fixed = r.n() == 1
        let Rcw0 = r.m3(); var tcw0 = r.v3(); let Rcw1 = r.m3(), tcw1 = r.v3()
        if perturb > 0 && id == 0 { tcw0 = perturbed(tcw0, perturb) }   // 1 ulp
        var p = ImuCamPose()
        p.SetParam([Rcw0, Rcw1], [tcw0, tcw1], [Rbc0, Rbc1], [tbc0, tbc1], bf)
        p.pCamera = [c0, c1]
        let v = VertexPose(); v.setEstimate(p); v.setId(id); v.setFixed(fixed)
        _ = opt.addVertex(v)
    }
    var nX = 0
    if !onlyPose {
        nX = r.n()
        for j in 0..<nX {
            let v = g2o.VertexSBAPointXYZ(); v.setEstimate(r.v3()); v.setId(nP + j); v.setMarginalized(true)
            _ = opt.addVertex(v)
        }
    }
    let ne = r.n()
    var edges: [g2o.Edge] = []
    for _ in 0..<ne {
        let type = r.n(), v0 = r.n(), v1 = r.n()
        let obs = r.v3(), inf = r.d(), delta = r.d()
        var e: g2o.Edge
        if !onlyPose {
            if type == 0 {
                let s = EdgeStereo(0)
                s.setVertex(0, opt.vertex(v0)!); s.setVertex(1, opt.vertex(v1)!); s.setMeasurement(obs)
                s.setInformation(Matrix3d(diagonal: Vector3d(inf, inf, inf))); e = s
            } else {
                let s = EdgeMono(type - 1)
                s.setVertex(0, opt.vertex(v0)!); s.setVertex(1, opt.vertex(v1)!); s.setMeasurement(Vector2d(obs.x, obs.y))
                s.setInformation(Matrix2d(diagonal: Vector2d(inf, inf))); e = s
            }
        } else {
            let Xw = r.v3f()
            if type == 0 {
                let s = EdgeStereoOnlyPose(Xw)
                s.setVertex(0, opt.vertex(0)!); s.setMeasurement(obs)
                s.setInformation(Matrix3d(diagonal: Vector3d(inf, inf, inf))); e = s
            } else {
                let s = EdgeMonoOnlyPose(Xw, type - 1)
                s.setVertex(0, opt.vertex(0)!); s.setMeasurement(Vector2d(obs.x, obs.y))
                s.setInformation(Matrix2d(diagonal: Vector2d(inf, inf))); e = s
            }
        }
        if delta > 0 { let rk = g2o.RobustKernelHuber(); e.setRobustKernel(rk); rk.setDelta(delta) }
        _ = opt.addEdge(e)
        edges.append(e)
    }
    runProblem(&r, &res, kind, opt, edges)
    for i in 0..<nP {
        let p = (opt.vertex(i) as! VertexPose).estimate()
        for rr in 0..<3 { for c in 0..<3 { r.relv(&res, "\(kind) pose", p.Rwb[c][rr]) } }
        for k in 0..<3 { r.relv(&res, "\(kind) pose", p.twb[k]) }
        for rr in 0..<3 { for c in 0..<3 { r.relv(&res, "\(kind) pose cam 1", p.Rcw[1][c][rr]) } }
        for k in 0..<3 { r.relv(&res, "\(kind) pose cam 1", p.tcw[1][k]) }
    }
    for j in 0..<nX {
        let X = (opt.vertex(nP + j) as! g2o.VertexSBAPointXYZ).estimate()
        for k in 0..<3 { r.relv(&res, "\(kind) point", X[k]) }
    }
    return res
}

/// Per class of compared value (e.g. "BA6 point"): count, largest relative difference Swift vs C++,
/// largest change a 1-ulp change of one input causes in the Swift run itself, failures.
final class BAStats {
    var names: [String] = [], count: [Int] = [], maxDiff: [Double] = [], maxSens: [Double] = [], fails: [Int] = []
    func idx(_ n: String) -> Int {
        if let i = names.firstIndex(of: n) { return i }
        names.append(n); count.append(0); maxDiff.append(0); maxSens.append(0); fails.append(0)
        return names.count - 1
    }
    func report() {
        for i in 0..<names.count {
            let name = names[i].padding(toLength: max(34, names[i].count), withPad: " ", startingAt: 0)
            let c = String(repeating: " ", count: max(0, 9 - "\(count[i])".count)) + "\(count[i])"
            print("  \(name) \(c) compared, max rel diff \(String(format: "%.2e", maxDiff[i]))"
                  + " (1-ulp input change: \(String(format: "%.2e", maxSens[i])))"
                  + (fails[i] == 0 ? ", within bound" : ", BEYOND BOUND max(\(BA_TOL), 10 x 1-ulp change)"))
        }
    }
}
let baStats = BAStats()

/// |a - b| / max(1, |b|); 0 for identical bit patterns (also two NaNs).
func relDiff(_ a: Double, _ b: Double) -> Double { same(a, b) ? 0 : abs(a - b) / max(1.0, abs(b)) }

/// Each problem runs three times in Swift: as written, and twice with one input changed by 1 ulp
/// (pose 0's translation x up, or y down). Bit for bit: the robust chi2 before the run and the
/// number of iterations. With a bound: per class of values (e.g. "BA6 point"), the largest relative
/// difference Swift vs C++ over all problems must be <= max(BA_TOL, 10 x the largest change the
/// 1-ulp input changes cause in the Swift runs): the port agrees with g2o to within the problems'
/// own rounding sensitivity.
func checkBA(_ path: String) {
    var counts = [0, 0, 0, 0]
    let tags = ["BA6", "PO", "BAI", "POI"]
    for (ln, line) in readLines(path).enumerated() {
        let r = Rec(line, ln + 1)
        guard let k = tags.firstIndex(of: String(r.tag)) else { print("unknown record \(r.tag) on line \(ln + 1)"); exit(2) }
        counts[k] += 1
        var runs: [RunResult] = []
        for variant in 0..<3 {
            var rv = r
            runs.append(k < 2 ? solveSE3Problem(&rv, variant) : solvePoseProblem(&rv, variant))
            if rv.i != rv.t.count { print("record \(r.tag) line \(ln + 1): \(rv.t.count - rv.i) values left over"); exit(2) }
        }
        let a = runs[0]
        for i in 0..<a.exactNames.count {
            let s = a.exactSwift[i], c = a.exactCpp[i]
            stats.record(a.exactNames[i], same(s, c), ulpD(s, c), "line \(ln + 1): swift \(s) c++ \(c)")
        }
        for i in 0..<a.relNames.count {
            let g = baStats.idx(a.relNames[i])
            baStats.count[g] += 1
            let d = relDiff(a.relSwift[i], a.relCpp[i])
            if !(d <= baStats.maxDiff[g]) { baStats.maxDiff[g] = d }
            for v in 1..<3 { baStats.maxSens[g] = max(baStats.maxSens[g], relDiff(runs[v].relSwift[i], a.relSwift[i])) }
        }
    }
    for g in 0..<baStats.names.count {
        let bound = max(BA_TOL, 10 * baStats.maxSens[g])
        if !(baStats.maxDiff[g] <= bound) { baStats.fails[g] = 1; stats.totalBad += 1 }
    }
    print("problems: " + zip(tags, counts).map { "\($0.0) \($0.1)" }.joined(separator: ", "))
}

// MARK: - main

let args = CommandLine.arguments
if args.count != 3 { print("usage: check_swift <edges.txt> <ba.txt>"); exit(2) }
checkEdges(args[1])
checkBA(args[2])
let status = stats.report()
print("optimisation problems (Swift vs g2o, relative to max(1, |C++|)):")
baStats.report()
print(status == 0 ? "STEREO EDGES CHECK PASSED" : "STEREO EDGES CHECK FAILED")
exit(status)
