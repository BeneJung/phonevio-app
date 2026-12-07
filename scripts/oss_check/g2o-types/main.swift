//
//  main.swift (scripts/oss_check/g2o-types)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "g2o-types"
//  (G2oTypes.swift, OptimizableTypes.swift, G2oStandardTypes.swift; the other steps of the unit's
//  check are listed in run.sh).
//
//  The Swift side of the check. It reads the file the C++ oracle (oracle.cpp, the ORIGINAL ORB-SLAM3
//  and g2o classes of the C++ ORB-SLAM3 library) wrote, rebuilds every vertex and edge with OrbSlamSwift
//  from the same inputs and compares the results.
//
//    check_swift free <oracle free.txt>
//        ExpSO3 (both overloads), LogSO3, RightJacobianSO3 / InverseRightJacobianSO3 (both
//        overloads), Skew, NormalizeRotation<double> on seeded inputs around the branch points; the
//        oplus of every vertex type (VertexSE3Expmap, VertexSBAPointXYZ, g2o.VertexSim3Expmap and
//        VertexSim3Expmap with and without _fix_scale and the update[6] they write back,
//        VertexVelocity, VertexGyroBias, VertexAccBias, VertexGDir, VertexScale) over update chains.
//    check_swift rec <recording dir> <oracle rec.txt>
//        With the recording's real camera and IMU calibration (Swift Settings of its orbslam3.yaml)
//        and its real IMU measurements as the C++ formed them (IMU.Preintegrated rebuilt from them and
//        checked bit for bit): ImuCamPose from Frame / KeyFrame / (Rwc, twc, KeyFrame), SetParam,
//        Project, isDepthPositive; VertexPose and VertexPose4DoF over update chains; EdgeInertial,
//        EdgeInertialGS, EdgeGyroRW, EdgeAccRW, EdgeMonoOnlyPose, ConstraintPoseImu, EdgePriorPoseImu,
//        EdgePriorAcc, EdgePriorGyro, EdgeMono, EdgeSE3ProjectXYZ(OnlyPose), EdgeSim3ProjectXYZ,
//        EdgeInverseSim3ProjectXYZ, g2o.EdgeSim3, Edge4DoF: computeError, chi2, isDepthPositive,
//        linearizeOplus (analytic, or g2o's numeric one with fixed vertices), the GetHessian* products.
//    check_swift camf <oracle_ext real_camf.txt>
//        (added 4 Dec 2026, extensions E1, E2, E5) Real stereo frames of EuRoC MH_01 / V1_01 (one
//        camera as ORB-SLAM3 runs them, and with the rectified right camera as camera 1) and TUM-VI
//        room1 (two KannalaBrandt8 cameras): a Swift Frame with the frame's stored pose, IMU
//        calibration, cameras, Trl and mbf; ImuCamPose(Frame) and ImuCamPose(KeyFrame) (KeyFrame(F,
//        Map, nil), so GetRelativePoseTrl and the num_cams > 1 block run through the real classes),
//        Project / ProjectStereo / isDepthPositive for camera 0 and 1 on real points, VertexPose oplus
//        with both cameras over three updates: every field bit for bit.
//
//  Exactness. Everything is compared BIT FOR BIT (two NaNs count as equal), except two quantities
//  that the port computes with LAPACK instead of Eigen's decompositions (PORTING.md §3):
//    - the information matrix of EdgeInertial / EdgeInertialGS (the inverse of the 9x9
//      preintegration covariance, PartialPivLU in Eigen, getrf/getri here, then
//      SelfAdjointEigenSolver vs dsyevd): max |Swift - C++| / max |C++| <= 1e-12 (measured on the
//      8 recordings: <= 5.6e-15);
//    - the H of ConstraintPoseImu (SelfAdjointEigenSolver<15x15> vs dsyevd):
//      max |Swift - C++| / max |C++| <= 1e-10, the design's bound (measured: <= 1e-16).
//  After comparing them, the check gives the Swift edges the C++ matrices, so every value that is
//  computed from them (chi2, GetHessian*, the prior edge) is compared bit for bit again.
//
//  Prints one summary line per compared quantity and "RESULT: ALL IDENTICAL" (plus the tolerance
//  lines) or "RESULT: <n> DIFFERENCES"; the exit status is 0 only if nothing differs.
//  Build with build.sh, run everything with run.sh (same folder).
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

// MARK: - comparison bookkeeping (ordered: arrays, no dictionary iteration)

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
            if shown[i] < 6 {
                shown[i] += 1
                print("  MISMATCH \(name): \(detail())")
            }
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
            if shown[i] < 6 { shown[i] += 1; print("  OUT OF TOLERANCE \(name): rel \(rel) \(detail())") }
        }
    }
    func report() -> Int32 {
        for i in 0..<names.count {
            var s: String
            if tol[i] >= 0 {
                s = bad[i] == 0 ? "within \(tol[i]) (max rel \(String(format: "%.3g", maxRel[i])))"
                                : "\(bad[i]) beyond \(tol[i]) (max rel \(String(format: "%.3g", maxRel[i])))"
            } else {
                s = bad[i] == 0 ? "identical" : "\(bad[i]) differ (max \(maxUlp[i]) ulp)"
            }
            let name = names[i].padding(toLength: max(36, names[i].count), withPad: " ", startingAt: 0)
            let count = String(repeating: " ", count: max(0, 9 - "\(checked[i])".count)) + "\(checked[i])"
            print("  \(name) \(count) compared, \(s)")
        }
        if totalBad == 0 {
            print("RESULT: ALL IDENTICAL (tolerance only where stated)")
            return 0
        }
        print("RESULT: \(totalBad) DIFFERENCES")
        return 1
    }
}
let stats = Stats()

func ulpF(_ a: Float, _ b: Float) -> UInt64 {
    func key(_ x: Float) -> Int64 { let u = Int64(x.bitPattern); return u & 0x8000_0000 != 0 ? -(u & 0x7fff_ffff) : u }
    return UInt64(abs(key(a) - key(b)))
}
func ulpD(_ a: Double, _ b: Double) -> UInt64 {
    func key(_ x: Double) -> Int64 { let u = Int64(bitPattern: x.bitPattern); return u < 0 ? -(u & 0x7fff_ffff_ffff_ffff) : u }
    let d = key(a).subtractingReportingOverflow(key(b))
    return d.overflow ? UInt64.max : UInt64(d.partialValue.magnitude)
}

// MARK: - reading the oracle file

func hexF(_ s: Substring) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }
func hexD(_ s: Substring) -> Double { Double(bitPattern: UInt64(s, radix: 16)!) }

/// Sequential reader over the tokens of one record; also the comparisons against the next values.
struct Rec {
    let t: [Substring]
    var i = 1
    let line: Int
    init(_ s: Substring, _ line: Int) { t = s.split(separator: " "); self.line = line }
    var tag: Substring { t[0] }
    mutating func f() -> Float { defer { i += 1 }; return hexF(t[i]) }
    mutating func d() -> Double { defer { i += 1 }; return hexD(t[i]) }
    mutating func n() -> Int { defer { i += 1 }; return Int(t[i])! }
    mutating func b() -> Bool { n() != 0 }
    /// 9 doubles row by row.
    mutating func m3() -> Matrix3d {
        var M = Matrix3d()
        for r in 0..<3 { for c in 0..<3 { M[c][r] = d() } }
        return M
    }
    mutating func v3() -> Vector3d { let a = d(), b = d(), c = d(); return Vector3d(a, b, c) }
    mutating func v3f() -> Vector3f { let a = f(), b = f(), c = f(); return Vector3f(a, b, c) }
    mutating func bias() -> IMU.Bias {
        let ax = f(), ay = f(), az = f(), wx = f(), wy = f(), wz = f()
        return IMU.Bias(ax, ay, az, wx, wy, wz)
    }
    /// "rows cols" and the values row by row.
    mutating func mx() -> MatrixXd {
        let r = n(), c = n()
        var vals = [Double](); vals.reserveCapacity(r * c)
        for _ in 0..<(r * c) { vals.append(d()) }
        return MatrixXd(rows: r, cols: c, rowMajor: vals)
    }
    mutating func ensureEnd() {
        if i != t.count { print("  RECORD LAYOUT: line \(line) \(tag): read \(i) of \(t.count) tokens"); stats.record("record layout", false, 0, "") }
    }

    // comparisons with the next value(s) of the record
    mutating func cD(_ name: String, _ got: Double) {
        let exp = d()
        let ok = got.bitPattern == exp.bitPattern || (got.isNaN && exp.isNaN)
        stats.record(name, ok, ok ? 0 : ulpD(got, exp), "swift \(got) c++ \(exp) (\(ulpD(got, exp)) ulp) line \(line)")
    }
    mutating func cF(_ name: String, _ got: Float) {
        let exp = f()
        let ok = got.bitPattern == exp.bitPattern || (got.isNaN && exp.isNaN)
        stats.record(name, ok, ok ? 0 : ulpF(got, exp), "swift \(got) c++ \(exp) (\(ulpF(got, exp)) ulp) line \(line)")
    }
    mutating func cI(_ name: String, _ got: Int) {
        let exp = n()
        stats.record(name, got == exp, 0, "swift \(got) c++ \(exp) line \(line)")
    }
    mutating func cB(_ name: String, _ got: Bool) { cI(name, got ? 1 : 0) }
    mutating func cM3(_ name: String, _ got: Matrix3d) { for r in 0..<3 { for c in 0..<3 { cD(name, got[c][r]) } } }
    mutating func cV3(_ name: String, _ got: Vector3d) { for k in 0..<3 { cD(name, got[k]) } }
    mutating func cQ(_ name: String, _ q: Quaterniond) { cD(name, q.x); cD(name, q.y); cD(name, q.z); cD(name, q.w) }
    mutating func cErr(_ name: String, _ e: [Double]) { for v in e { cD(name, v) } }
    mutating func cMX(_ name: String, _ got: MatrixXd) {
        let r = n(), c = n()
        if r != got.rows || c != got.cols {
            stats.record(name + " (size)", false, 0, "swift \(got.rows)x\(got.cols) c++ \(r)x\(c) line \(line)")
            i += r * c
            return
        }
        for rr in 0..<r { for cc in 0..<c { cD(name, got[rr, cc]) } }
    }
    /// Relative comparison (max |got - exp| / max |exp|) of a matrix; returns the C++ matrix.
    mutating func relMX(_ name: String, _ got: MatrixXd, _ tolerance: Double) -> MatrixXd {
        let exp = mx()
        if exp.rows != got.rows || exp.cols != got.cols {
            stats.record(name + " (size)", false, 0, "line \(line)")
            return exp
        }
        var dmax = 0.0, emax = 0.0
        for k in 0..<exp.data.count {
            dmax = max(dmax, abs(got.data[k] - exp.data[k]))
            emax = max(emax, abs(exp.data[k]))
        }
        let rel = emax > 0 ? dmax / emax : dmax
        stats.recordRel(name, rel, tolerance, "max |diff| \(dmax), max |c++| \(emax), line \(line)")
        return exp
    }
}

func readLines(_ path: String) -> [Substring] {
    guard let s = try? String(contentsOfFile: path, encoding: .utf8) else { print("cannot read \(path)"); exit(2) }
    return s.split(separator: "\n")
}

func m3(_ M: Matrix3d) -> MatrixXd { MatrixXd(M) }
func withUpdate(_ u: inout [Double], _ body: (UnsafeMutablePointer<Double>) -> Void) {
    u.withUnsafeMutableBufferPointer { body($0.baseAddress!) }
}
func readUpdate(_ r: inout Rec, _ n: Int) -> [Double] { (0..<n).map { _ in r.d() } }
func checkAddBlock(_ H: inout MatrixXd, _ r0: Int, _ c0: Int, _ B: MatrixXd) {
    for c in 0..<B.cols { for r in 0..<B.rows { H[r0 + r, c0 + c] = H[r0 + r, c0 + c] + B[r, c] } }
}
func diagX(_ v: [Double]) -> MatrixXd {
    var M = MatrixXd(v.count, v.count)
    for k in 0..<v.count { M[k, k] = v[k] }
    return M
}
func sim3Est(_ s: g2o.Sim3) -> (Quaterniond, Vector3d, Double) { (s.rotation(), s.translation(), s.scale()) }

// MARK: - free mode

func checkFree(_ path: String) {
    var ln = 0
    for line in readLines(path) {
        ln += 1
        var r = Rec(line, ln)
        switch r.tag {
        case "FREE":
            let w = r.v3(); let R = r.m3()
            r.cM3("ExpSO3(x,y,z)", ExpSO3(w.x, w.y, w.z))
            r.cM3("ExpSO3(v)", ExpSO3(w))
            r.cV3("LogSO3(R)", LogSO3(R))
            r.cV3("LogSO3(ExpSO3(v))", LogSO3(ExpSO3(w)))
            r.cM3("RightJacobianSO3(x,y,z)", RightJacobianSO3(w.x, w.y, w.z))
            r.cM3("RightJacobianSO3(v)", RightJacobianSO3(w))
            r.cM3("InverseRightJacobianSO3(x,y,z)", InverseRightJacobianSO3(w.x, w.y, w.z))
            r.cM3("InverseRightJacobianSO3(v)", InverseRightJacobianSO3(w))
            r.cM3("Skew", Skew(w))
            r.cM3("NormalizeRotation<double>", NormalizeRotation(R))
        case "VSE3":
            let R = r.m3(), t = r.v3()
            let v = g2o.VertexSE3Expmap(); v.setEstimate(g2o.SE3Quat(R, t))
            r.cQ("VertexSE3Expmap estimate", v.estimate().rotation()); r.cV3("VertexSE3Expmap estimate", v.estimate().translation())
            for _ in 0..<6 {
                var u = readUpdate(&r, 6)
                withUpdate(&u) { v.oplus($0) }
                r.cQ("VertexSE3Expmap oplus", v.estimate().rotation()); r.cV3("VertexSE3Expmap oplus", v.estimate().translation())
            }
        case "VXYZ":
            let v = g2o.VertexSBAPointXYZ(); v.setEstimate(r.v3())
            for _ in 0..<6 {
                var u = readUpdate(&r, 3)
                withUpdate(&u) { v.oplus($0) }
                r.cV3("VertexSBAPointXYZ oplus", v.estimate())
            }
        case "VSIM3G", "VSIM3O":
            let R = r.m3(), t = r.v3(), s = r.d(), fix = r.b()
            let name = r.tag == "VSIM3G" ? "g2o.VertexSim3Expmap" : "VertexSim3Expmap"
            let vg = g2o.VertexSim3Expmap(), vo = VertexSim3Expmap()
            vg._fix_scale = fix; vo._fix_scale = fix
            let v: g2o.BaseVertex<g2o.Sim3> = r.tag == "VSIM3G" ? vg : vo
            v.setEstimate(g2o.Sim3(R, t, s))
            var e = sim3Est(v.estimate())
            r.cQ(name + " estimate", e.0); r.cV3(name + " estimate", e.1); r.cD(name + " estimate", e.2)
            for _ in 0..<6 {
                var u = readUpdate(&r, 7)
                withUpdate(&u) { v.oplus($0) }
                r.cD(name + " update[6] after oplus", u[6])
                e = sim3Est(v.estimate())
                r.cQ(name + " oplus", e.0); r.cV3(name + " oplus", e.1); r.cD(name + " oplus", e.2)
            }
        case "VVEL", "VBG", "VBA":
            let p = r.v3()
            let name = r.tag == "VVEL" ? "VertexVelocity" : (r.tag == "VBG" ? "VertexGyroBias" : "VertexAccBias")
            let v: g2o.BaseVertex<Vector3d> = r.tag == "VVEL" ? VertexVelocity() : (r.tag == "VBG" ? VertexGyroBias() : VertexAccBias())
            v.setEstimate(p)
            for _ in 0..<6 {
                var u = readUpdate(&r, 3)
                withUpdate(&u) { v.oplus($0) }
                r.cV3(name + " oplus", v.estimate())
            }
        case "VGDIR":
            let v = VertexGDir(r.m3())
            for _ in 0..<6 {
                var u = readUpdate(&r, 2)
                withUpdate(&u) { v.oplus($0) }
                r.cM3("VertexGDir oplus", v.estimate().Rwg)
            }
        case "VSCALE":
            let v = VertexScale(r.d())
            for _ in 0..<6 {
                var u = readUpdate(&r, 1)
                withUpdate(&u) { v.oplus($0) }
                r.cD("VertexScale oplus", v.estimate())
            }
        default:
            print("unknown record \(r.tag)"); stats.record("record tags", false, 0, "")
            continue
        }
        r.ensureEnd()
    }
}

// MARK: - recording mode

var gCam: GeometricCamera!
var gCalib = IMU.Calib()

/// ImuCamPose with the fields the oracle wrote (Rwb, twb, Rcw, tcw, Rcb, Rbc, tcb, tbc), one camera.
func readPose(_ r: inout Rec) -> ImuCamPose {
    var p = ImuCamPose()
    p.Rwb = r.m3(); p.twb = r.v3()
    p.Rcw = [r.m3()]; p.tcw = [r.v3()]
    p.Rcb = [r.m3()]; p.Rbc = [r.m3()]
    p.tcb = [r.v3()]; p.tbc = [r.v3()]
    p.pCamera = [gCam]
    p.bf = 0
    p.Rwb0 = p.Rwb; p.DR = Matrix3d.identity; p.its = 0
    return p
}
/// putPoseAll of the oracle.
func cmpPoseAll(_ r: inout Rec, _ name: String, _ p: ImuCamPose) {
    r.cM3(name + " Rwb", p.Rwb); r.cV3(name + " twb", p.twb); r.cM3(name + " Rcw", p.Rcw[0]); r.cV3(name + " tcw", p.tcw[0])
    r.cM3(name + " Rcb", p.Rcb[0]); r.cM3(name + " Rbc", p.Rbc[0]); r.cV3(name + " tcb", p.tcb[0]); r.cV3(name + " tbc", p.tbc[0])
    r.cD(name + " bf", p.bf); r.cM3(name + " Rwb0", p.Rwb0); r.cM3(name + " DR", p.DR); r.cI(name + " its", p.its)
}
func readTcw(_ r: inout Rec) -> Sophus.SE3f {
    let x = r.f(), y = r.f(), z = r.f(), w = r.f()
    var so = Sophus.SO3f()
    so.q = Quaternionf(w: w, x: x, y: y, z: z)   // the C++ unit quaternion as it is stored
    return Sophus.SE3f(so, r.v3f())
}

/// The vertices and edges of one inertial case (the records EINERT ... EPRIORB share them).
final class InertialCase {
    var pInt: IMU.Preintegrated
    var VP1 = VertexPose(), VP2 = VertexPose()
    var VV1 = VertexVelocity(), VV2 = VertexVelocity()
    var VG = VertexGyroBias(), VA = VertexAccBias()
    var ei: EdgeInertial
    var egr = EdgeGyroRW(), ear = EdgeAccRW()
    var H = MatrixXd(15, 15)
    init(_ p: IMU.Preintegrated) { pInt = p; ei = EdgeInertial(p) }
}

func checkRec(_ recDir: String, _ path: String) {
    let settings = ORB_SLAM3.Settings(recDir + "/orbslam3.yaml", 3)
    gCam = settings.camera1()!
    let Ng = settings.noiseGyro(), Na = settings.noiseAcc(), Ngw = settings.gyroWalk(), Naw = settings.accWalk()
    let sf = settings.imuFrequency().squareRoot()
    gCalib = IMU.Calib(settings.Tbc(), Ng * sf, Na * sf, Ngw / sf, Naw / sf)

    // KeyFrame as the oracle's KeyFrame(): calibration, camera, mbf = 0 (built from an empty Frame)
    func makeKF(_ Tcw: Sophus.SE3f) -> KeyFrame {
        let F = Frame()
        F.mImuCalib = gCalib; F.mpCamera = gCam; F.mbf = 0
        F.mGrid = [[Int]](repeating: [], count: FRAME_GRID_COLS * FRAME_GRID_ROWS)
        F.SetPose(Tcw)
        return KeyFrame(F, Map(), nil)
    }
    let kfBase = makeKF(Sophus.SE3f())

    var pres: [IMU.Preintegrated] = []
    var ic: InertialCase? = nil
    var ln = 0
    for line in readLines(path) {
        ln += 1
        var r = Rec(line, ln)
        switch r.tag {
        case "CAM":
            r.cI("camera size", gCam.size())
            for k in 0..<gCam.size() { r.cF("camera parameters", gCam.getParameter(k)) }
            let m = gCalib.mTcb.matrix()
            for rr in 0..<4 { for cc in 0..<4 { r.cF("calib Tcb", m[cc][rr]) } }

        case "PREINT":
            let id = r.n(), b0 = r.bias(), n = r.n()
            precondition(id == pres.count)
            let p = IMU.Preintegrated(b0, gCalib)
            for _ in 0..<n {
                let a = r.v3f(), w = r.v3f(), dt = r.f()
                p.IntegrateNewMeasurement(a, w, dt)
            }
            pres.append(p)
            r.cF("Preintegrated dT (rebuild)", p.dT)
            for rr in 0..<15 { for cc in 0..<15 { r.cF("Preintegrated C (rebuild)", p.C[rr, cc]) } }
            for J in [p.JRg, p.JVg, p.JVa, p.JPg, p.JPa] { for rr in 0..<3 { for cc in 0..<3 { r.cF("Preintegrated J (rebuild)", J[cc][rr]) } } }

        case "EINERT":
            let c = InertialCase(pres[r.n()])
            ic = c
            c.VP1.setEstimate(readPose(&r)); c.VV1.setEstimate(r.v3()); c.VG.setEstimate(r.v3()); c.VA.setEstimate(r.v3())
            c.VP2.setEstimate(readPose(&r)); c.VV2.setEstimate(r.v3())
            let ei = c.ei
            ei.setVertex(0, c.VP1); ei.setVertex(1, c.VV1); ei.setVertex(2, c.VG); ei.setVertex(3, c.VA)
            ei.setVertex(4, c.VP2); ei.setVertex(5, c.VV2)
            let info = r.relMX("EdgeInertial information (LAPACK)", ei.information(), 1e-12)
            ei.setInformation(info)
            ei.computeError(); r.cErr("EdgeInertial error", ei._error); r.cD("EdgeInertial chi2", ei.chi2())
            ei.linearizeOplus()
            for k in 0..<6 { r.cMX("EdgeInertial J\(k)", ei._jacobianOplus[k]) }
            r.cMX("EdgeInertial GetHessian", ei.GetHessian())
            r.cMX("EdgeInertial GetHessian2", ei.GetHessian2())

        case "EINERTGS":
            let pInt = pres[r.n()]
            let VP1 = VertexPose(), VP2 = VertexPose(), VV1 = VertexVelocity(), VV2 = VertexVelocity()
            let VG = VertexGyroBias(), VA = VertexAccBias()
            VP1.setEstimate(readPose(&r)); VV1.setEstimate(r.v3()); VG.setEstimate(r.v3()); VA.setEstimate(r.v3())
            VP2.setEstimate(readPose(&r)); VV2.setEstimate(r.v3())
            let VGDir = VertexGDir(r.m3()), VS = VertexScale(r.d())
            let eg = EdgeInertialGS(pInt)
            eg.setVertex(0, VP1); eg.setVertex(1, VV1); eg.setVertex(2, VG); eg.setVertex(3, VA)
            eg.setVertex(4, VP2); eg.setVertex(5, VV2); eg.setVertex(6, VGDir); eg.setVertex(7, VS)
            let info = r.relMX("EdgeInertialGS information (LAPACK)", eg.information(), 1e-12)
            eg.setInformation(info)
            eg.computeError(); r.cErr("EdgeInertialGS error", eg._error); r.cD("EdgeInertialGS chi2", eg.chi2())
            r.cV3("EdgeInertialGS g", eg.g)
            eg.linearizeOplus()
            for k in 0..<8 { r.cMX("EdgeInertialGS J\(k)", eg._jacobianOplus[k]) }

        case "ERW":
            let c = ic!
            let VG2 = VertexGyroBias(), VA2 = VertexAccBias()
            VG2.setEstimate(r.v3()); VA2.setEstimate(r.v3())
            let InfoG = r.m3(), InfoA = r.m3()
            // the C++ information is Matrix3d::inverse() of the float covariance block (math unit)
            let InfoGs = eigenInverse(c.pInt.C.block(9, 9, 3, 3).toDouble().toMatrix3d())
            let InfoAs = eigenInverse(c.pInt.C.block(12, 12, 3, 3).toDouble().toMatrix3d())
            for rr in 0..<3 { for cc in 0..<3 {
                stats.record("RW information C.inverse() (math)", InfoGs[cc][rr].bitPattern == InfoG[cc][rr].bitPattern
                             && InfoAs[cc][rr].bitPattern == InfoA[cc][rr].bitPattern, 1, "line \(ln)")
            } }
            let egr = c.egr, ear = c.ear
            egr.setVertex(0, c.VG); egr.setVertex(1, VG2); egr.setInformation(InfoG)
            ear.setVertex(0, c.VA); ear.setVertex(1, VA2); ear.setInformation(InfoA)
            egr.computeError(); r.cErr("EdgeGyroRW error", egr._error); r.cD("EdgeGyroRW chi2", egr.chi2())
            egr.linearizeOplus(); r.cMX("EdgeGyroRW J0", egr._jacobianOplusXi); r.cMX("EdgeGyroRW J1", egr._jacobianOplusXj)
            r.cMX("EdgeGyroRW GetHessian", egr.GetHessian()); r.cMX("EdgeGyroRW GetHessian2", m3(egr.GetHessian2()))
            ear.computeError(); r.cErr("EdgeAccRW error", ear._error); r.cD("EdgeAccRW chi2", ear.chi2())
            ear.linearizeOplus(); r.cMX("EdgeAccRW J0", ear._jacobianOplusXi); r.cMX("EdgeAccRW J1", ear._jacobianOplusXj)
            r.cMX("EdgeAccRW GetHessian", ear.GetHessian()); r.cMX("EdgeAccRW GetHessian2", m3(ear.GetHessian2()))

        case "EMONOOP":
            let c = ic!
            // H as PoseInertialOptimizationLastFrame assembles it for ConstraintPoseImu
            var H = MatrixXd(15, 15)
            checkAddBlock(&H, 0, 0, c.ei.GetHessian2())
            checkAddBlock(&H, 9, 9, m3(c.egr.GetHessian2()))
            checkAddBlock(&H, 12, 12, m3(c.ear.GetHessian2()))
            let nMono = r.n()
            for _ in 0..<nMono {
                let Xw = r.v3f(), o0 = r.d(), o1 = r.d(), invSigma2 = r.d()
                let e = EdgeMonoOnlyPose(Xw)
                e.setVertex(0, c.VP2); e.setMeasurement(Vector2d(o0, o1))
                e.setInformation(Matrix2d(diagonal: Vector2d(invSigma2, invSigma2)))
                e.computeError(); r.cErr("EdgeMonoOnlyPose error", e._error); r.cD("EdgeMonoOnlyPose chi2", e.chi2())
                r.cB("EdgeMonoOnlyPose isDepthPositive", e.isDepthPositive())
                e.linearizeOplus(); r.cMX("EdgeMonoOnlyPose J", e._jacobianOplusXi)
                let He = e.GetHessian()
                r.cMX("EdgeMonoOnlyPose GetHessian", He)
                checkAddBlock(&H, 0, 0, He)
            }
            c.H = H

        case "EPRIOR":
            let c = ic!
            let variant = r.n()
            let Hin = r.mx()
            if variant == 0 {
                for k in 0..<225 {
                    stats.record("ConstraintPoseImu H input (assembled)", Hin.data[k].bitPattern == c.H.data[k].bitPattern,
                                 ulpD(Hin.data[k], c.H.data[k]), "swift \(c.H.data[k]) c++ \(Hin.data[k]) line \(ln)")
                }
            }
            let VP2e = c.VP2.estimate()
            let cp = ConstraintPoseImu(VP2e.Rwb, VP2e.twb, c.VV2.estimate(), c.VG.estimate(), c.VA.estimate(), Hin)
            r.cM3("ConstraintPoseImu Rwb", cp.Rwb); r.cV3("ConstraintPoseImu twb", cp.twb); r.cV3("ConstraintPoseImu vwb", cp.vwb)
            r.cV3("ConstraintPoseImu bg", cp.bg); r.cV3("ConstraintPoseImu ba", cp.ba)
            cp.H = r.relMX("ConstraintPoseImu H (LAPACK)", cp.H, 1e-10)
            let VP = VertexPose(); VP.setEstimate(readPose(&r))
            let VV = VertexVelocity(); VV.setEstimate(r.v3())
            let VGp = VertexGyroBias(); VGp.setEstimate(r.v3())
            let VAp = VertexAccBias(); VAp.setEstimate(r.v3())
            let ep = EdgePriorPoseImu(cp)
            ep.setVertex(0, VP); ep.setVertex(1, VV); ep.setVertex(2, VGp); ep.setVertex(3, VAp)
            ep.computeError(); r.cErr("EdgePriorPoseImu error", ep._error); r.cD("EdgePriorPoseImu chi2", ep.chi2())
            ep.linearizeOplus()
            for k in 0..<4 { r.cMX("EdgePriorPoseImu J\(k)", ep._jacobianOplus[k]) }
            r.cMX("EdgePriorPoseImu GetHessian", ep.GetHessian())

        case "EPRIORB":
            let c = ic!
            let bpa = r.v3f(), bpg = r.v3f(), Ia = r.m3(), Ig = r.m3()
            let epa = EdgePriorAcc(bpa); epa.setVertex(0, c.VA); epa.setInformation(Ia)
            let epg = EdgePriorGyro(bpg); epg.setVertex(0, c.VG); epg.setInformation(Ig)
            epa.computeError(); r.cErr("EdgePriorAcc error", epa._error); r.cD("EdgePriorAcc chi2", epa.chi2())
            epa.linearizeOplus(); r.cMX("EdgePriorAcc J", epa._jacobianOplusXi)
            epg.computeError(); r.cErr("EdgePriorGyro error", epg._error); r.cD("EdgePriorGyro chi2", epg.chi2())
            epg.linearizeOplus(); r.cMX("EdgePriorGyro J", epg._jacobianOplusXi)

        case "POSEF":
            let Tcw = readTcw(&r), v = r.v3f(), b = r.bias(), bf = r.f()
            let F = Frame()
            F.mImuCalib = gCalib; F.mpCamera = gCam; F.mbf = bf
            F.SetPose(Tcw); F.SetVelocity(v); F.mImuBias = b
            let VP = VertexPose(F)
            cmpPoseAll(&r, "ImuCamPose(Frame)", VP.estimate())
            r.cV3("VertexVelocity(Frame)", VertexVelocity(F).estimate())
            r.cV3("VertexGyroBias(Frame)", VertexGyroBias(F).estimate())
            r.cV3("VertexAccBias(Frame)", VertexAccBias(F).estimate())
            for _ in 0..<4 {
                let Xw = r.v3()
                let pr = VP.estimate().Project(Xw)
                r.cD("ImuCamPose Project", pr.x); r.cD("ImuCamPose Project", pr.y)
                r.cB("ImuCamPose isDepthPositive", VP.estimate().isDepthPositive(Xw))
            }
            for _ in 0..<8 {
                var u = readUpdate(&r, 6)
                withUpdate(&u) { VP.oplus($0) }
                let p = VP.estimate()
                r.cM3("VertexPose oplus Rwb", p.Rwb); r.cV3("VertexPose oplus twb", p.twb)
                r.cM3("VertexPose oplus Rcw", p.Rcw[0]); r.cV3("VertexPose oplus tcw", p.tcw[0]); r.cI("VertexPose oplus its", p.its)
            }

        case "POSEKF":
            let Tcw = readTcw(&r), v = r.v3f(), b = r.bias()
            let KF = makeKF(Tcw)
            KF.SetVelocity(v); KF.SetNewBias(b)
            cmpPoseAll(&r, "ImuCamPose(KeyFrame)", VertexPose(KF).estimate())
            r.cV3("VertexVelocity(KeyFrame)", VertexVelocity(KF).estimate())
            r.cV3("VertexGyroBias(KeyFrame)", VertexGyroBias(KF).estimate())
            r.cV3("VertexAccBias(KeyFrame)", VertexAccBias(KF).estimate())
            let Rwc = r.m3(), twc = r.v3()
            let V4 = VertexPose4DoF(Rwc, twc, KF)
            cmpPoseAll(&r, "ImuCamPose(Rwc,twc,KeyFrame)", V4.estimate())
            for _ in 0..<12 {
                var u = readUpdate(&r, 4)
                withUpdate(&u) { V4.oplus($0) }
                let p = V4.estimate()
                r.cM3("VertexPose4DoF oplus Rwb", p.Rwb); r.cV3("VertexPose4DoF oplus twb", p.twb)
                r.cM3("VertexPose4DoF oplus Rcw", p.Rcw[0]); r.cV3("VertexPose4DoF oplus tcw", p.tcw[0])
                r.cM3("VertexPose4DoF oplus DR", p.DR); r.cI("VertexPose4DoF oplus its", p.its)
            }

        case "SETPARAM":
            let Rcw = r.m3(), tcw = r.v3(), Rbc = r.m3(), tbc = r.v3(), bf = r.d()
            var p = ImuCamPose()
            p.SetParam([Rcw], [tcw], [Rbc], [tbc], bf)
            r.cM3("ImuCamPose SetParam Rcb", p.Rcb[0]); r.cV3("ImuCamPose SetParam tcb", p.tcb[0])
            r.cM3("ImuCamPose SetParam Rwb", p.Rwb); r.cV3("ImuCamPose SetParam twb", p.twb); r.cD("ImuCamPose SetParam bf", p.bf)

        case "EMONO":
            let pose = readPose(&r)
            let Xw = r.v3(), o0 = r.d(), o1 = r.d(), invSigma2 = r.d()
            let VP = VertexPose(); VP.setEstimate(pose)
            let VPt = g2o.VertexSBAPointXYZ(); VPt.setEstimate(Xw)
            let e = EdgeMono(0)
            e.setVertex(0, VPt); e.setVertex(1, VP); e.setMeasurement(Vector2d(o0, o1))
            e.setInformation(Matrix2d(diagonal: Vector2d(invSigma2, invSigma2)))
            e.computeError(); r.cErr("EdgeMono error", e._error); r.cD("EdgeMono chi2", e.chi2())
            r.cB("EdgeMono isDepthPositive", e.isDepthPositive())
            e.linearizeOplus(); r.cMX("EdgeMono J0", e._jacobianOplusXi); r.cMX("EdgeMono J1", e._jacobianOplusXj)

        case "ESE3P":
            let R = r.m3(), t = r.v3(), Xw = r.v3(), o0 = r.d(), o1 = r.d(), invSigma2 = r.d()
            let info = Matrix2d(diagonal: Vector2d(invSigma2, invSigma2))
            let VS = g2o.VertexSE3Expmap(); VS.setEstimate(g2o.SE3Quat(R, t))
            let VPt = g2o.VertexSBAPointXYZ(); VPt.setEstimate(Xw)
            let e = EdgeSE3ProjectXYZ()
            e.setVertex(0, VPt); e.setVertex(1, VS); e.setMeasurement(Vector2d(o0, o1)); e.setInformation(info); e.pCamera = gCam
            e.computeError(); r.cErr("EdgeSE3ProjectXYZ error", e._error); r.cD("EdgeSE3ProjectXYZ chi2", e.chi2())
            r.cB("EdgeSE3ProjectXYZ isDepthPositive", e.isDepthPositive())
            e.linearizeOplus(); r.cMX("EdgeSE3ProjectXYZ J0", e._jacobianOplusXi); r.cMX("EdgeSE3ProjectXYZ J1", e._jacobianOplusXj)
            let e2 = EdgeSE3ProjectXYZOnlyPose()
            e2.setVertex(0, VS); e2.setMeasurement(Vector2d(o0, o1)); e2.setInformation(info); e2.pCamera = gCam; e2.Xw = Xw
            e2.computeError(); r.cErr("EdgeSE3ProjectXYZOnlyPose error", e2._error); r.cD("EdgeSE3ProjectXYZOnlyPose chi2", e2.chi2())
            r.cB("EdgeSE3ProjectXYZOnlyPose isDepthPositive", e2.isDepthPositive())
            e2.linearizeOplus(); r.cMX("EdgeSE3ProjectXYZOnlyPose J", e2._jacobianOplusXi)

        case "ESIM3P":
            let R = r.m3(), t = r.v3(), s = r.d(), fix = r.b(), ptFixed = r.b()
            let X2 = r.v3(), X1b = r.v3(), a0 = r.d(), a1 = r.d(), b0 = r.d(), b1 = r.d(), invSigma2 = r.d()
            let info = Matrix2d(diagonal: Vector2d(invSigma2, invSigma2))
            let VS = VertexSim3Expmap(); VS.setEstimate(g2o.Sim3(R, t, s)); VS._fix_scale = fix
            VS.pCamera1 = gCam; VS.pCamera2 = gCam
            let VP2 = g2o.VertexSBAPointXYZ(); VP2.setEstimate(X2); VP2.setFixed(ptFixed)
            let VP1 = g2o.VertexSBAPointXYZ(); VP1.setEstimate(X1b); VP1.setFixed(ptFixed)
            let e12 = EdgeSim3ProjectXYZ()
            e12.setVertex(0, VP2); e12.setVertex(1, VS); e12.setMeasurement(Vector2d(a0, a1)); e12.setInformation(info)
            let e21 = EdgeInverseSim3ProjectXYZ()
            e21.setVertex(0, VP1); e21.setVertex(1, VS); e21.setMeasurement(Vector2d(b0, b1)); e21.setInformation(info)
            e12.computeError(); r.cErr("EdgeSim3ProjectXYZ error", e12._error); r.cD("EdgeSim3ProjectXYZ chi2", e12.chi2())
            e12.linearizeOplus()
            if !ptFixed { r.cMX("EdgeSim3ProjectXYZ J0 (numeric)", e12._jacobianOplusXi) }
            r.cMX("EdgeSim3ProjectXYZ J1 (numeric)", e12._jacobianOplusXj)
            e21.computeError(); r.cErr("EdgeInverseSim3ProjectXYZ error", e21._error); r.cD("EdgeInverseSim3ProjectXYZ chi2", e21.chi2())
            e21.linearizeOplus()
            if !ptFixed { r.cMX("EdgeInverseSim3ProjectXYZ J0 (numeric)", e21._jacobianOplusXi) }
            r.cMX("EdgeInverseSim3ProjectXYZ J1 (numeric)", e21._jacobianOplusXj)

        case "ESIM3":
            let R1 = r.m3(), t1 = r.v3(), s1 = r.d(), fix1 = r.b(), fixed1 = r.b()
            let R2 = r.m3(), t2 = r.v3(), s2 = r.d(), fix2 = r.b()
            let Rm = r.m3(), tm = r.v3(), sm = r.d()
            let I7 = diagX((0..<7).map { _ in r.d() })
            let V1 = g2o.VertexSim3Expmap(), V2 = g2o.VertexSim3Expmap()
            V1.setEstimate(g2o.Sim3(R1, t1, s1)); V1._fix_scale = fix1; V1.setFixed(fixed1)
            V2.setEstimate(g2o.Sim3(R2, t2, s2)); V2._fix_scale = fix2
            let e = g2o.EdgeSim3()
            e.setVertex(0, V1); e.setVertex(1, V2); e.setMeasurement(g2o.Sim3(Rm, tm, sm)); e.setInformation(I7)
            e.computeError(); r.cErr("g2o.EdgeSim3 error", e._error); r.cD("g2o.EdgeSim3 chi2", e.chi2())
            e.linearizeOplus()
            if !fixed1 { r.cMX("g2o.EdgeSim3 J0 (numeric)", e._jacobianOplusXi) }
            r.cMX("g2o.EdgeSim3 J1 (numeric)", e._jacobianOplusXj)

        case "E4DOF":
            let Rwc1 = r.m3(), twc1 = r.v3(), fixed1 = r.b(), Rwc2 = r.m3(), twc2 = r.v3()
            var dT = Matrix4d()
            for rr in 0..<4 { for cc in 0..<4 { dT[cc][rr] = r.d() } }
            let I6 = diagX((0..<6).map { _ in r.d() })
            let V1 = VertexPose4DoF(Rwc1, twc1, kfBase), V2 = VertexPose4DoF(Rwc2, twc2, kfBase)
            V1.setFixed(fixed1)
            let e = Edge4DoF(dT)
            e.setVertex(0, V1); e.setVertex(1, V2); e.setInformation(I6)
            e.computeError(); r.cErr("Edge4DoF error", e._error); r.cD("Edge4DoF chi2", e.chi2())
            e.linearizeOplus()
            if !fixed1 { r.cMX("Edge4DoF J0 (numeric)", e._jacobianOplusXi) }
            r.cMX("Edge4DoF J1 (numeric)", e._jacobianOplusXj)

        default:
            print("unknown record \(r.tag)"); stats.record("record tags", false, 0, "")
            continue
        }
        r.ensureEnd()
    }
}

// MARK: - real stereo frames (mode camf, records of oracle_ext.cpp)

/// "type np params..." as oracle_ext writes a camera (0 Pinhole, 1 KannalaBrandt8).
func readCam(_ r: inout Rec) -> GeometricCamera {
    let type = r.n(), np = r.n()
    var p: [Float] = []
    for _ in 0..<np { p.append(r.f()) }
    return type == 0 ? Pinhole(p) : KannalaBrandt8(p)
}
/// putPoseFull of oracle_ext: every field of an ImuCamPose, all cameras.
func cmpPoseFull(_ r: inout Rec, _ name: String, _ p: ImuCamPose) {
    r.cM3(name + " Rwb", p.Rwb); r.cV3(name + " twb", p.twb)
    let nc = r.n()
    stats.record(name + " num_cams", nc == p.Rcw.count, 0, "swift \(p.Rcw.count) c++ \(nc) line \(r.line)")
    for i in 0..<min(nc, p.Rcw.count) {
        r.cM3(name + " Rcw[\(i)]", p.Rcw[i]); r.cV3(name + " tcw[\(i)]", p.tcw[i])
        r.cM3(name + " Rcb[\(i)]", p.Rcb[i]); r.cV3(name + " tcb[\(i)]", p.tcb[i])
        r.cM3(name + " Rbc[\(i)]", p.Rbc[i]); r.cV3(name + " tbc[\(i)]", p.tbc[i])
    }
    r.cD(name + " bf", p.bf); r.cM3(name + " Rwb0", p.Rwb0); r.cM3(name + " DR", p.DR); r.cI(name + " its", p.its)
}

/// CAMF: a real frame of EuRoC (one camera as ORB-SLAM3 runs it, or with the rectified right camera)
/// or TUM-VI (two KannalaBrandt8 cameras). The Swift Frame gets the frame's stored pose, IMU
/// calibration, cameras, Trl and mbf; ImuCamPose(Frame), ImuCamPose(KeyFrame) of KeyFrame(F, Map,
/// nil), Project / ProjectStereo / isDepthPositive for every camera on real points and VertexPose
/// oplus over three updates (both cameras updated) are compared bit for bit with the C++.
func checkCamf(_ path: String) {
    var ln = 0
    var counts = [0, 0]
    for line in readLines(path) {
        ln += 1
        var r = Rec(line, ln)
        guard r.tag == "CAMF" else { print("unknown record \(r.tag)"); stats.record("record tags", false, 0, ""); continue }
        let nc = r.n()
        counts[nc - 1] += 1
        let c0 = readCam(&r)
        let c1: GeometricCamera? = nc == 2 ? readCam(&r) : nil
        let Tcw = readTcw(&r), Tbc = readTcw(&r)
        let ng = r.f(), na = r.f(), ngw = r.f(), naw = r.f()
        let Trl = nc == 2 ? readTcw(&r) : Sophus.SE3f()
        let mbf = r.f()
        let F = Frame()
        F.mImuCalib = IMU.Calib(Tbc, ng, na, ngw, naw)
        F.mpCamera = c0; F.mpCamera2 = c1; F.mTrl = Trl; F.mbf = mbf
        F.SetPose(Tcw)
        let tagc = "\(nc) cam" + (nc == 2 ? "s" : "")
        cmpPoseFull(&r, "ImuCamPose(Frame) " + tagc, ImuCamPose(F))
        let KF = KeyFrame(F, Map(), nil)
        let VP = VertexPose(KF)
        cmpPoseFull(&r, "ImuCamPose(KeyFrame) " + tagc, VP.estimate())
        let np = r.n()
        for _ in 0..<np {
            let Xw = r.v3()
            for c in 0..<nc {
                let pr = VP.estimate().Project(Xw, c)
                r.cD("ImuCamPose Project cam \(c)", pr.x); r.cD("ImuCamPose Project cam \(c)", pr.y)
                r.cV3("ImuCamPose ProjectStereo cam \(c)", VP.estimate().ProjectStereo(Xw, c))
                r.cB("ImuCamPose isDepthPositive cam \(c)", VP.estimate().isDepthPositive(Xw, c))
            }
        }
        for _ in 0..<3 {
            var u = readUpdate(&r, 6)
            withUpdate(&u) { VP.oplus($0) }
            cmpPoseFull(&r, "VertexPose oplus " + tagc, VP.estimate())
        }
        r.ensureEnd()
    }
    print("CAMF records: \(counts[0]) with one camera, \(counts[1]) with two")
    if counts[0] == 0 || counts[1] == 0 { print("  CAMF: a camera count was never reached"); stats.record("CAMF coverage", false, 0, "") }
}

// MARK: - main

let args = CommandLine.arguments
switch args.count >= 2 ? args[1] : "" {
case "free" where args.count == 3: checkFree(args[2])
case "rec" where args.count == 4: checkRec(args[2], args[3])
case "camf" where args.count == 3: checkCamf(args[2])
default:
    print("usage: check_swift free <oracle free.txt> | rec <recording dir> <oracle rec.txt> | camf <oracle_ext real_camf.txt>")
    exit(2)
}
exit(stats.report())
