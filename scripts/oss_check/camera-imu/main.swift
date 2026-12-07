//
//  main.swift (scripts/oss_check/camera-imu)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "camera-imu".
//
//  The Swift side of the check. It reads the file the C++ oracle (oracle.cpp, the ORIGINAL
//  ORB-SLAM3 classes) wrote, recomputes every result with OrbSlamSwift (GeometricCamera.swift,
//  ImuTypes.swift, Settings.swift) from the same inputs and compares BIT FOR BIT (every float and
//  double is compared as its bit pattern; a mismatch is reported with both values and the distance
//  in ulp). Nothing is compared with a tolerance.
//
//    check_swift camera   <oracle camera.txt>
//        Pinhole project (3 overloads), projectMat, unprojectEig, unproject, projectJac, toK_,
//        uncertainty2, IsEqual, epipolarConstrain (the bool and the smallest float `unc` that makes
//        it true, which pins its internal dsqr down to the last bit) and cvUndistortPoints (as
//        Frame::UndistortKeyPoints calls cv::undistortPoints, float points) on real ORB keypoints
//        and seeded points. (The double-point overload and its records are gone with the plain port.)
//    check_swift imu      <recording dir> <oracle imu.txt>
//        IMU::Calib from the recording's orbslam3.yaml (Swift Settings), then for every frame interval
//        of the recording the C++-formed IMU measurements: Preintegrated + IntegrateNewMeasurement,
//        copy(), SetNewBias, GetDelta*/GetUpdated*/GetOriginal*, GetDeltaBias, Reintegrate,
//        MergePrevious, CopyFrom, a 10-interval keyframe preintegration; every member (dT, C, Info,
//        Nga, NgaWalk, b, bu, db, dR, dV, dP, JRg, JVg, JVa, JPg, JPa, avgA, avgW, measurements).
//        Plus IntegratedRotation, RightJacobianSO3, InverseRightJacobianSO3, NormalizeRotation.
//    check_swift settings <settings.yaml> <sensor 0|3> <oracle settings.txt>
//        ORB_SLAM3.Settings: every getter the port keeps, line by line against the C++.
//    check_swift filestorage <oracle filestorage.txt>
//        FileStorage / FileNode (the port of OpenCV's YAML reader) on every document of
//        settings/filestorage_cases.txt (the oracle wrote them to files): accepted or rejected
//        (cv::Exception) as by OpenCV, and every node to depth 3 with its type, size and int /
//        float / double / string values, and node.mat() as Converter::toSophus reads it.
//
//  Prints one summary line per compared quantity and "RESULT: ALL IDENTICAL" or
//  "RESULT: <n> DIFFERENCES"; the exit status is 0 only if all are identical.
//  Build with build.sh, run everything with run.sh (same folder).
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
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
    var shown: [Int] = []
    var totalBad = 0

    func idx(_ name: String) -> Int {
        if let i = names.firstIndex(of: name) { return i }
        names.append(name); checked.append(0); bad.append(0); maxUlp.append(0); shown.append(0)
        return names.count - 1
    }
    func record(_ name: String, _ ok: Bool, _ ulp: UInt64, _ detail: @autoclosure () -> String) {
        let i = idx(name)
        checked[i] += 1
        if !ok {
            bad[i] += 1
            totalBad += 1
            maxUlp[i] = max(maxUlp[i], ulp)
            if shown[i] < 8 {
                shown[i] += 1
                print("  MISMATCH \(name): \(detail())")
            }
        }
    }
    func report() -> Int32 {
        for i in 0..<names.count {
            let s = bad[i] == 0 ? "identical" : "\(bad[i]) differ (max \(maxUlp[i]) ulp)"
            let name = names[i].padding(toLength: max(44, names[i].count), withPad: " ", startingAt: 0)
            let count = String(repeating: " ", count: max(0, 9 - "\(checked[i])".count)) + "\(checked[i])"
            print("  \(name) \(count) compared, \(s)")
        }
        if totalBad == 0 {
            print("RESULT: ALL IDENTICAL")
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
func cmpF(_ name: String, _ got: Float, _ exp: Float, _ ctx: @autoclosure () -> String = "") {
    let ok = got.bitPattern == exp.bitPattern || (got.isNaN && exp.isNaN)
    stats.record(name, ok, ok ? 0 : ulpF(got, exp), "swift \(got) c++ \(exp) (\(ulpF(got, exp)) ulp) \(ctx())")
}
func cmpD(_ name: String, _ got: Double, _ exp: Double, _ ctx: @autoclosure () -> String = "") {
    let ok = got.bitPattern == exp.bitPattern || (got.isNaN && exp.isNaN)
    stats.record(name, ok, ok ? 0 : ulpD(got, exp), "swift \(got) c++ \(exp) (\(ulpD(got, exp)) ulp) \(ctx())")
}
func cmpI(_ name: String, _ got: Int, _ exp: Int, _ ctx: @autoclosure () -> String = "") {
    stats.record(name, got == exp, 0, "swift \(got) c++ \(exp) \(ctx())")
}

// MARK: - reading the oracle file

func hexF(_ s: Substring) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }
func hexD(_ s: Substring) -> Double { Double(bitPattern: UInt64(s, radix: 16)!) }
func fmtF(_ v: Float) -> String { String(format: "%08x", v.bitPattern) }
func fmtD(_ v: Double) -> String { String(format: "%016llx", v.bitPattern) }

/// Sequential reader over the tokens of one record.
struct Rec {
    let t: [Substring]
    var i = 1
    init(_ line: Substring) { t = line.split(separator: " ") }
    var tag: Substring { t[0] }
    mutating func f() -> Float { defer { i += 1 }; return hexF(t[i]) }
    mutating func d() -> Double { defer { i += 1 }; return hexD(t[i]) }
    mutating func n() -> Int { defer { i += 1 }; return Int(t[i])! }
    mutating func raw() -> Substring { defer { i += 1 }; return t[i] }
    mutating func m3f() -> Matrix3f {
        var M = Matrix3f()
        for r in 0..<3 { for c in 0..<3 { M[r: r, c: c] = f() } }
        return M
    }
    mutating func v3f() -> Vector3f { let a = f(), b = f(), c = f(); return Vector3f(a, b, c) }
    mutating func bias() -> IMU.Bias {
        let ax = f(), ay = f(), az = f(), wx = f(), wy = f(), wz = f()
        return IMU.Bias(ax, ay, az, wx, wy, wz)
    }
}

func readRecords(_ path: String) -> [Rec] {
    guard let data = FileManager.default.contents(atPath: path), let text = String(data: data, encoding: .utf8) else {
        print("cannot read \(path)"); exit(2)
    }
    return text.split(separator: "\n").map { Rec($0) }
}

func cmpM3f(_ name: String, _ got: Matrix3f, _ r: inout Rec, _ ctx: String = "") {
    for i in 0..<3 { for j in 0..<3 { cmpF(name, got[r: i, c: j], r.f(), "(\(i),\(j)) \(ctx)") } }
}
func cmpV3f(_ name: String, _ got: Vector3f, _ r: inout Rec, _ ctx: String = "") {
    for i in 0..<3 { cmpF(name, got[i], r.f(), "[\(i)] \(ctx)") }
}
func cmpBias(_ name: String, _ b: IMU.Bias, _ r: inout Rec, _ ctx: String = "") {
    for (k, v) in [b.bax, b.bay, b.baz, b.bwx, b.bwy, b.bwz].enumerated() { cmpF(name, v, r.f(), "[\(k)] \(ctx)") }
}

// MARK: - camera

/// The smallest positive float unc (by bit pattern) for which epipolarConstrain is true, as the oracle.
func epiFlipUnc(_ c1: Pinhole, _ c2: GeometricCamera, _ k1: ORBKeyPoint, _ k2: ORBKeyPoint, _ R12: Matrix3f,
                _ t12: Vector3f, _ sigma: Float) -> (kind: Int, flip: UInt32) {
    func test(_ bits: UInt32) -> Bool { c1.epipolarConstrain(c2, k1, k2, R12, t12, sigma, Float(bitPattern: bits)) }
    var lo: UInt32 = 0, hi: UInt32 = 0x7f80_0000
    if !test(hi) { return (0, 0) }
    if test(lo) { return (1, 0) }
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2
        if test(mid) { hi = mid } else { lo = mid }
    }
    return (2, hi)
}

func kp(_ x: Float, _ y: Float) -> ORBKeyPoint { ORBKeyPoint(x: x, y: y, angle: -1, octave: 0, response: 0, size: 31) }

func checkCamera(_ path: String) {
    let recs = readRecords(path)
    var cams: [Pinhole] = []
    var params: [[Float]] = []
    var k = 0
    while k < recs.count {
        var r = recs[k]
        k += 1
        switch r.tag {
        case "CAM":
            let ci = r.n()
            precondition(ci == cams.count)
            let p = [r.f(), r.f(), r.f(), r.f()]
            params.append(p)
            cams.append(Pinhole(p))
        case "TOK":
            let cam = cams[r.n()]
            cmpM3f("Pinhole.toK_", cam.toK_(), &r)
        case "UNC2":
            let cam = cams[r.n()]
            cmpF("Pinhole.uncertainty2", cam.uncertainty2(Vector2d(1, 2)), r.f())
        case "PROJF":
            let cam = cams[r.n()]
            let v = r.v3f()
            let a = cam.project(v)
            cmpF("Pinhole.project(Vector3f)", a[0], r.f(), "\(v)"); cmpF("Pinhole.project(Vector3f)", a[1], r.f(), "\(v)")
            let b = cam.projectPoint(v)
            cmpF("Pinhole.project(Point3f)", b.x, r.f(), "\(v)"); cmpF("Pinhole.project(Point3f)", b.y, r.f(), "\(v)")
            let c = cam.projectMat(v)
            cmpF("Pinhole.projectMat", c[0], r.f(), "\(v)"); cmpF("Pinhole.projectMat", c[1], r.f(), "\(v)")
        case "PROJD":
            let cam = cams[r.n()]
            let v = Vector3d(r.d(), r.d(), r.d())
            let p = cam.project(v)
            cmpD("Pinhole.project(Vector3d)", p[0], r.d(), "\(v)"); cmpD("Pinhole.project(Vector3d)", p[1], r.d(), "\(v)")
            let J = cam.projectJac(v)
            for i in 0..<2 { for j in 0..<3 { cmpD("Pinhole.projectJac", J[r: i, c: j], r.d(), "(\(i),\(j)) \(v)") } }
        case "UNPROJ":
            let cam = cams[r.n()]
            let uv = Point2f(r.f(), r.f())
            cmpV3f("Pinhole.unprojectEig", cam.unprojectEig(uv), &r, "\(uv)")
            cmpV3f("Pinhole.unproject", cam.unproject(uv), &r, "\(uv)")
        case "ISEQ":
            let cam = cams[r.n()]
            let q = [r.f(), r.f(), r.f(), r.f()]
            let other = Pinhole(q)
            cmpI("Pinhole.IsEqual", cam.IsEqual(other) ? 1 : 0, r.n(), "\(q)")
        case "EPI":
            let c1 = cams[r.n()], c2 = cams[r.n()]
            let k1 = kp(r.f(), r.f()), k2 = kp(r.f(), r.f())
            let R12 = r.m3f()
            let t12 = r.v3f()
            let sigma = r.f(), unc = r.f()
            let res = c1.epipolarConstrain(c2, k1, k2, R12, t12, sigma, unc)
            cmpI("Pinhole.epipolarConstrain", res ? 1 : 0, r.n(), "kp1 \(k1.x),\(k1.y) kp2 \(k2.x),\(k2.y)")
            let (kind, flip) = epiFlipUnc(c1, c2, k1, k2, R12, t12, sigma)
            cmpI("epipolarConstrain dsqr (unc)", kind, r.n(), "kind")
            let flipExp = UInt32(r.raw(), radix: 16)!
            cmpF("epipolarConstrain dsqr (unc)", Float(bitPattern: flip), Float(bitPattern: flipExp),
                 "kp1 \(k1.x),\(k1.y) kp2 \(k2.x),\(k2.y)")
        case "UND":
            let cam = cams[r.n()]
            let nd = r.n()
            var D: [Float] = []
            for _ in 0..<nd { D.append(r.f()) }
            let N = r.n()
            var pts: [Point2f] = []
            var exp: [Point2f] = []
            for _ in 0..<N {
                var p = recs[k]
                k += 1
                precondition(p.tag == "UP")
                pts.append(Point2f(p.f(), p.f()))
                exp.append(Point2f(p.f(), p.f()))
            }
            let got = cvUndistortPoints(pts, cam.toK_(), D)
            let name = D.allSatisfy({ $0 == 0 }) ? "undistortPoints (zero dist)" : "undistortPoints"
            for i in 0..<N {
                cmpF(name, got[i].x, exp[i].x, "pt \(pts[i]) D \(D)")
                cmpF(name, got[i].y, exp[i].y, "pt \(pts[i]) D \(D)")
            }
        default:
            print("unknown record \(r.tag)"); exit(2)
        }
    }
}

// MARK: - IMU

/// The oracle's dumpPre, field by field.
func cmpPre(_ what: String, _ p: IMU.Preintegrated, _ r: inout Rec) {
    let id = r.n()
    let ctx = "\(what) #\(id)"
    cmpF("\(what) dT", p.dT, r.f(), ctx)
    for i in 0..<15 { for j in 0..<15 { cmpF("\(what) C", p.C[i, j], r.f(), "(\(i),\(j)) \(ctx)") } }
    for i in 0..<15 { for j in 0..<15 { cmpF("\(what) Info", p.Info[i, j], r.f(), "(\(i),\(j)) \(ctx)") } }
    for i in 0..<6 { cmpF("\(what) Nga", p.Nga[i], r.f(), ctx) }
    for i in 0..<6 { cmpF("\(what) NgaWalk", p.NgaWalk[i], r.f(), ctx) }
    cmpBias("\(what) b", p.b, &r, ctx)
    cmpBias("\(what) bu", p.bu, &r, ctx)
    for i in 0..<6 { cmpF("\(what) db", p.db[i], r.f(), ctx) }
    cmpM3f("\(what) dR", p.dR, &r, ctx)
    cmpV3f("\(what) dV", p.dV, &r, ctx)
    cmpV3f("\(what) dP", p.dP, &r, ctx)
    cmpM3f("\(what) JRg", p.JRg, &r, ctx)
    cmpM3f("\(what) JVg", p.JVg, &r, ctx)
    cmpM3f("\(what) JVa", p.JVa, &r, ctx)
    cmpM3f("\(what) JPg", p.JPg, &r, ctx)
    cmpM3f("\(what) JPa", p.JPa, &r, ctx)
    cmpV3f("\(what) avgA", p.avgA, &r, ctx)
    cmpV3f("\(what) avgW", p.avgW, &r, ctx)
    let n = r.n()
    cmpI("\(what) #measurements", p.mvMeasurements.count, n, ctx)
    for i in 0..<n {
        let m = i < p.mvMeasurements.count ? p.mvMeasurements[i] : IMU.Integrable(a: .zero, w: .zero, t: 0)
        cmpV3f("\(what) measurements", m.a, &r, ctx); cmpV3f("\(what) measurements", m.w, &r, ctx)
        cmpF("\(what) measurements", m.t, r.f(), ctx)
    }
    cmpM3f("\(what) GetUpdatedDeltaRotation", p.GetUpdatedDeltaRotation(), &r, ctx)
    cmpV3f("\(what) GetUpdatedDeltaVelocity", p.GetUpdatedDeltaVelocity(), &r, ctx)
    cmpV3f("\(what) GetUpdatedDeltaPosition", p.GetUpdatedDeltaPosition(), &r, ctx)
    cmpM3f("\(what) GetOriginalDeltaRotation", p.GetOriginalDeltaRotation(), &r, ctx)
    cmpV3f("\(what) GetOriginalDeltaVelocity", p.GetOriginalDeltaVelocity(), &r, ctx)
    cmpV3f("\(what) GetOriginalDeltaPosition", p.GetOriginalDeltaPosition(), &r, ctx)
    cmpBias("\(what) GetOriginalBias", p.GetOriginalBias(), &r, ctx)
    cmpBias("\(what) GetUpdatedBias", p.GetUpdatedBias(), &r, ctx)
    let db = p.GetDeltaBias()
    for i in 0..<6 { cmpF("\(what) GetDeltaBias()", db[i], r.f(), ctx) }
}

/// The measurements stored in a PRE record (the C++ PreintegrateIMU output for one frame interval).
func measurementsOfPre(_ rec: Rec) -> [IMU.Integrable] {
    var r = rec
    _ = r.n()                         // id
    r.i += 1 + 225 + 225 + 6 + 6 + 6 + 6 + 6 + 9 + 3 + 3 + 45 + 3 + 3
    let n = r.n()
    var out: [IMU.Integrable] = []
    for _ in 0..<n {
        let a = r.v3f(), w = r.v3f(), t = r.f()
        out.append(IMU.Integrable(a: a, w: w, t: t))
    }
    return out
}

func checkImu(_ recDir: String, _ path: String) {
    let recs = readRecords(path)
    let settings = ORB_SLAM3.Settings(recDir + "/orbslam3.yaml", 3)
    let Ng = settings.noiseGyro(), Na = settings.noiseAcc(), Ngw = settings.gyroWalk(), Naw = settings.accWalk()
    let mImuFreq = settings.imuFrequency()
    let sf = sqrt(mImuFreq)
    let Tbc = settings.Tbc()
    let calib = IMU.Calib(Tbc, Ng * sf, Na * sf, Ngw / sf, Naw / sf)

    let b0 = IMU.Bias(0.05, -0.03, 0.08, 0.002, -0.004, 0.003)
    let b1 = IMU.Bias(0.051, -0.0315, 0.0792, 0.0021, -0.00395, 0.00312)
    let bq = IMU.Bias(0.049, -0.0302, 0.0811, 0.00197, -0.00404, 0.00298)

    var pF: IMU.Preintegrated? = nil
    var pCopy: IMU.Preintegrated? = nil
    var prev: IMU.Preintegrated? = nil
    var pKF = IMU.Preintegrated(b0, calib)
    var queryCount = 0

    for var r in recs {
        switch r.tag {
        case "CALIB":
            cmpF("Calib inputs", Ng, r.f()); cmpF("Calib inputs", Na, r.f()); cmpF("Calib inputs", Ngw, r.f())
            cmpF("Calib inputs", Naw, r.f()); cmpF("Calib inputs", mImuFreq, r.f()); cmpF("Calib inputs", sf, r.f())
            for (name, M) in [("Calib Tbc input", Tbc.matrix()), ("Calib.mTcb", calib.mTcb.matrix()), ("Calib.mTbc", calib.mTbc.matrix())] {
                for i in 0..<4 { for j in 0..<4 { cmpF(name, M[r: i, c: j], r.f(), "(\(i),\(j))") } }
            }
            for i in 0..<6 { cmpF("Calib.Cov", calib.Cov[i], r.f()) }
            for i in 0..<6 { cmpF("Calib.CovWalk", calib.CovWalk[i], r.f()) }
            cmpI("Calib.mbIsSet", calib.mbIsSet ? 1 : 0, r.n())
        case "PRE":
            // new interval: integrate the C++ measurements into a fresh Preintegrated
            let meas = measurementsOfPre(r)
            let p = IMU.Preintegrated(b0, calib)
            for m in meas {
                p.IntegrateNewMeasurement(m.a, m.w, m.t)
                pKF.IntegrateNewMeasurement(m.a, m.w, m.t)
            }
            pF = p
            cmpPre("Integrate", p, &r)
            pCopy = p.copy()
            queryCount = 0
        case "QUERY":
            let p = pF!
            _ = r.n()
            let b = r.bias()
            precondition(b == bq)
            let what = queryCount == 0 ? "query" : "query after SetNewBias"
            queryCount += 1
            cmpM3f("\(what) GetDeltaRotation", p.GetDeltaRotation(bq), &r)
            cmpV3f("\(what) GetDeltaVelocity", p.GetDeltaVelocity(bq), &r)
            cmpV3f("\(what) GetDeltaPosition", p.GetDeltaPosition(bq), &r)
            cmpBias("\(what) GetDeltaBias(b)", p.GetDeltaBias(bq), &r)
        case "NEWBIAS":
            pF!.SetNewBias(b1)
            cmpPre("SetNewBias", pF!, &r)
        case "REINT":
            pF!.Reintegrate()
            cmpPre("Reintegrate", pF!, &r)
        case "MERGE":
            let pM = pCopy!.copy()
            pM.SetNewBias(b1)
            pM.MergePrevious(prev!)
            cmpPre("MergePrevious", pM, &r)
        case "COPYFROM":
            let pCF = IMU.Preintegrated(b1, calib)
            pCF.CopyFrom(pCopy!)
            cmpPre("CopyFrom", pCF, &r)
            prev = pCopy
        case "KF":
            cmpPre("KF (10 intervals)", pKF, &r)
            pKF = IMU.Preintegrated(b0, calib)
        case "FUNC":
            let v = r.v3f()
            cmpM3f("RightJacobianSO3(x,y,z)", IMU.RightJacobianSO3(v.x, v.y, v.z), &r, "\(v)")
            cmpM3f("RightJacobianSO3(v)", IMU.RightJacobianSO3(v), &r, "\(v)")
            cmpM3f("InverseRightJacobianSO3(x,y,z)", IMU.InverseRightJacobianSO3(v.x, v.y, v.z), &r, "\(v)")
            cmpM3f("InverseRightJacobianSO3(v)", IMU.InverseRightJacobianSO3(v), &r, "\(v)")
            let w = r.v3f()
            let bb = r.bias()
            let dt = r.f()
            let ir = IMU.IntegratedRotation(w, bb, dt)
            cmpM3f("IntegratedRotation.deltaR", ir.deltaR, &r, "\(w) dt \(dt)")
            cmpM3f("IntegratedRotation.rightJ", ir.rightJ, &r, "\(w) dt \(dt)")
            // deltaT is not compared: the C++ constructor never assigns it (uninitialised memory).
        case "NORM":
            let R = r.m3f()
            cmpM3f("NormalizeRotation", IMU.NormalizeRotation(R), &r, "\(R)")
        default:
            print("unknown record \(r.tag)"); exit(2)
        }
    }
}

// MARK: - Settings

func hexString(_ s: String) -> String {
    if s.isEmpty { return "-" }
    return s.utf8.map { String(format: "%02x", $0) }.joined()
}

func checkSettings(_ yaml: String, _ sensor: Int, _ path: String) {
    let s = ORB_SLAM3.Settings(yaml, sensor)
    var lines: [String] = []
    func line(_ parts: [String]) { lines.append(parts.joined(separator: " ")) }
    line(["SENSOR", "\(s.sensor_)"])
    line(["CAMTYPE", "\(s.cameraType().rawValue)"])
    let c1 = s.camera1()!
    line(["CAM1", "\(c1.GetType())", "\(c1.size())"] + (0..<c1.size()).map { fmtF(c1.getParameter($0)) })
    let o1 = s.originalCalib1_!
    line(["ORIGCAM1", "\(o1.size())"] + (0..<o1.size()).map { fmtF(o1.getParameter($0)) })
    let K = c1.toK_()
    line(["CAM1K"] + (0..<9).map { fmtF(K[r: $0 / 3, c: $0 % 3]) })
    let D = s.camera1DistortionCoef()
    line(["DIST", "\(D.count)"] + D.map(fmtF))
    line(["UNDIST", s.needToUndistort() ? "1" : "0"])
    line(["ORIGSIZE", "\(s.originalImSize_.width)", "\(s.originalImSize_.height)"])
    line(["NEWSIZE", "\(s.newImSize().width)", "\(s.newImSize().height)"])
    line(["FPS", fmtF(s.fps())])
    line(["RGB", s.rgb() ? "1" : "0"])
    line(["RESIZE", s.needToResize() ? "1" : "0"])
    line(["RECTIFY", s.needToRectify() ? "1" : "0"])
    if sensor == 3 {
        line(["IMUNOISE", fmtF(s.noiseGyro()), fmtF(s.noiseAcc()), fmtF(s.gyroWalk()), fmtF(s.accWalk()), fmtF(s.imuFrequency())])
        let T = s.Tbc()
        let M = T.matrix()
        let q = T.unit_quaternion()
        line(["TBC"] + (0..<16).map { fmtF(M[r: $0 / 4, c: $0 % 4]) } + [fmtF(q.x), fmtF(q.y), fmtF(q.z), fmtF(q.w)])
        line(["INSERTKF", s.insertKFsWhenLost() ? "1" : "0"])
    }
    line(["ORB", "\(s.nFeatures())", fmtF(s.scaleFactor()), "\(s.nLevels())", fmtF(s.initThFAST()), fmtF(s.minThFAST())])
    line(["ATLAS", hexString(s.atlasLoadFile()), hexString(s.atlasSaveFile())])
    line(["THFAR", fmtF(s.thFarPoints())])

    guard let data = FileManager.default.contents(atPath: path), let text = String(data: data, encoding: .utf8) else {
        print("cannot read \(path)"); exit(2)
    }
    let exp = text.split(separator: "\n").map(String.init)
    cmpI("Settings #getter lines", lines.count, exp.count)
    for i in 0..<min(lines.count, exp.count) {
        let name = "Settings " + (exp[i].split(separator: " ").first.map(String.init) ?? "?")
        stats.record(name, lines[i] == exp[i], 0, "\n    swift: \(lines[i])\n    c++:   \(exp[i])")
    }
}

// MARK: - FileStorage

func dumpNode(_ n: FileNode, _ path: String, _ depth: Int, _ out: inout [String]) {
    var parts = ["FSNODE", hexString(path), "\(n.empty() ? -1 : n.type())", "\(n.size())",
                 n.isInt() ? "1" : "0", n.isReal() ? "1" : "0", n.isString() ? "1" : "0",
                 fmtD(n.real()), "\(n.toInt())", fmtF(n.toFloat()), hexString(n.string())]
    out.append(parts.joined(separator: " "))
    if n.isMap() {
        parts = ["FSMAT"]
        if let m = try? n.mat().toSophusView() {
            parts.append("1")
            for r in 0..<3 { for c in 0..<4 { parts.append(fmtF(m[r: r, c: c])) } }
        } else {
            parts.append("0")
        }
        out.append(parts.joined(separator: " "))
    }
    if depth >= 3 { return }
    switch n.kind {
    case .map(let entries):
        for (k, v) in entries { dumpNode(v, path + "/" + k, depth + 1, &out) }
    case .seq(let elems):
        for (i, v) in elems.enumerated() { dumpNode(v, path + "/\(i)", depth + 1, &out) }
    default:
        break
    }
}

func hexToString(_ h: Substring) -> String {
    if h == "-" { return "" }
    var bytes: [UInt8] = []
    var i = h.startIndex
    while i < h.endIndex {
        let j = h.index(i, offsetBy: 2)
        bytes.append(UInt8(h[i..<j], radix: 16)!)
        i = j
    }
    return String(decoding: bytes, as: UTF8.self)
}

func checkFileStorage(_ path: String) {
    guard let data = FileManager.default.contents(atPath: path), let text = String(data: data, encoding: .utf8) else {
        print("cannot read \(path)"); exit(2)
    }
    let lines = text.split(separator: "\n", omittingEmptySubsequences: false).map(String.init).filter { !$0.isEmpty }
    var k = 0
    var docs = 0
    while k < lines.count {
        let head = lines[k].split(separator: " ")
        precondition(head[0] == "FSDOC")
        k += 1
        docs += 1
        let name = hexToString(head[1])
        let docPath = hexToString(head[2])
        let cppParsed = head[3] == "1"
        var exp: [String] = []
        while k < lines.count && !lines[k].hasPrefix("FSDOC") { exp.append(lines[k]); k += 1 }
        let fs = FileStorage(docPath)
        cmpI("FileStorage accepts/rejects", fs.parseError == nil ? 1 : 0, cppParsed ? 1 : 0,
             "doc '\(name)' (swift: \(fs.parseError ?? "parsed"))")
        if !cppParsed || fs.parseError != nil { continue }
        cmpI("FileStorage isOpened", fs.isOpened() ? 1 : 0, Int(head[4])!, "doc '\(name)'")
        var got: [String] = []
        if fs.isOpened() { dumpNode(fs.root, "", 0, &got) }
        cmpI("FileStorage #nodes", got.count, exp.count, "doc '\(name)'")
        for i in 0..<min(got.count, exp.count) {
            let what = got[i].hasPrefix("FSMAT") ? "FileNode mat (toSophus view)" : "FileNode type/values"
            stats.record(what, got[i] == exp[i], 0, "doc '\(name)'\n    swift: \(got[i])\n    c++:   \(exp[i])")
        }
    }
    cmpI("FileStorage #documents (> 0)", docs > 0 ? 1 : 0, 1)
}

// MARK: - main

let args = CommandLine.arguments
if args.count < 3 {
    print("usage: check_swift camera <oracle.txt> | imu <recording dir> <oracle.txt> | settings <yaml> <sensor> <oracle.txt>"
          + " | filestorage <oracle.txt>")
    exit(2)
}
switch args[1] {
case "camera": checkCamera(args[2])
case "imu" where args.count == 4: checkImu(args[2], args[3])
case "settings" where args.count == 5: checkSettings(args[2], Int(args[3])!, args[4])
case "filestorage": checkFileStorage(args[2])
default: print("bad arguments"); exit(2)
}
exit(stats.report())
