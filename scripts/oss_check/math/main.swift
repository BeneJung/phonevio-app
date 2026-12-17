//
//  main.swift (scripts/oss_check/math)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), verification of the unit "math"
//
//  Replays the records written by oracle.cpp (same folder) through EigenTypes.swift, DenseMatrix.swift,
//  OrderedContainers.swift and CppSupport.swift and compares with the original C++ results
//  (Eigen 3.4.0, OpenCV cvRound, std::set / std::map, ORB-SLAM3's IMU::Preintegrated for the real inputs).
//
//  What is compared, and how:
//   bit-exact (every bit, NaN = NaN):
//     Quaternionf/d(Matrix3) incl. 180-degree and trace-0 cases; q*q, q*v, toRotationMatrix, normalized,
//     inverse, squaredNorm, norm, conjugate; eigenInverse 3x3 / 4x4 (float, double); eigenCross, eigenDot,
//     eigenNorm, eigenSquaredNorm; DMatrix * (dynamic shapes 1..45, float and double); DMatrix squaredNorm /
//     norm; LDLT factors, transpositions, isPositive, info and solve(vector) (as g2o's LinearSolverDense);
//     JacobiSVD<MatrixXd, HouseholderQRPreconditioner> V of a 1x3 row (MLPnP's bearing-vector nullspaces,
//     real cameras); cppInt / cvRoundToInt; SortedSet / SortedMap / RefSet / RefMap against
//     std::set / std::map (operation results and iteration order).
//   tolerance (LAPACK replaces Eigen's own algorithm, so only rounding agrees):
//     singular values and eigenvalues: |d| <= tol * max|value| (tol 1e-12 double, 1e-6 float); for the float
//     JacobiSVD / EigenSolver<Matrix4f> the Swift values must be within 1e-6 of the exact values (computed in
//     double from the same input), and |Swift - Eigen| - |Eigen - exact| <= 1e-6: Eigen's float Jacobi /
//     Hessenberg-QR rounds up to 2.2e-6 * max|value| itself, LAPACK at most 8.4e-7 (measured, info rows);
//     singular / eigen vectors up to sign, gap-aware: min(|a-b|, |a+b|) * gap / max|value| <= tol, and the
//     signs of u_i and v_i must flip together; columns that are not unique (gap 0, or more than one extra
//     column of a full U / V) are checked for orthonormality only;
//     dynamic inverse / determinant (LAPACK getrf+getri vs PartialPivLU): |d| / (|inv| * cond * eps) <= 10,
//     |d det| / |det| / (cond * n * eps) <= 10;
//     LDLT solve with a matrix right-hand side (Eigen's blocked triangular_solve_matrix): relative 1e-12
//     times the condition number (reported).
//   info rows ("info: ..."): simd built-ins against Eigen (not used by the port where Eigen's result
//     matters; shown so that other units can see which simd functions are exact).
//
//  Run:  scripts/oss_check/math/build.sh <OrbSlamSwift folder> <out folder> --run
//        or <out>/math_check <out>/math_oracle.bin   (MATH_CHECK_VERBOSE=1 lists the differing cases)
//
//  This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the GNU
//  General Public License, version 3 or later.
//

import Foundation
import simd
import Accelerate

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

// MARK: - record reader

let args = CommandLine.arguments
guard args.count >= 2, let blob = FileManager.default.contents(atPath: args[1]) else {
    print("usage: math_check <math_oracle.bin>"); exit(2)
}
var off = 0
func readI32() -> Int {
    let v = blob.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: off, as: Int32.self) }
    off += 4
    return Int(v)
}
func readD(_ n: Int) -> [Double] {
    var r = [Double](repeating: 0, count: n)
    blob.withUnsafeBytes { p in
        for i in 0..<n { r[i] = p.loadUnaligned(fromByteOffset: off + 8 * i, as: Double.self) }
    }
    off += 8 * n
    return r
}

// MARK: - statistics

struct Stat {
    var cases = 0          // compared records
    var values = 0         // compared numbers
    var identical = 0      // bit-identical numbers
    var maxErr = 0.0       // largest error measure (meaning depends on the row)
    var failures = 0
    var exact = true       // row is required to be bit-exact
    var info = false       // informational row (never fails)
    var tol = 0.0
    var firstFail = ""
}
let verbose = ProcessInfo.processInfo.environment["MATH_CHECK_VERBOSE"] != nil
var order: [String] = []
var stats: [String: Stat] = [:]   // looked up by name only; printed in `order`
func stat(_ name: String, exact: Bool = true, tol: Double = 0, info: Bool = false) -> String {
    if stats[name] == nil {
        order.append(name)
        var s = Stat(); s.exact = exact; s.tol = tol; s.info = info
        stats[name] = s
    }
    return name
}
func same(_ a: Double, _ b: Double) -> Bool { a.bitPattern == b.bitPattern || (a.isNaN && b.isNaN) }
func ulps(_ a: Double, _ b: Double) -> Double {
    if same(a, b) { return 0 }
    if a.isNaN || b.isNaN || a.isInfinite || b.isInfinite { return .infinity }
    return abs(a - b) / max(abs(a).ulp, abs(b).ulp)
}
/// Bit-exact comparison of a list of numbers; maxErr in ulps of the larger value.
func cmpExact(_ name: String, _ got: [Double], _ ref: [Double], _ ctx: @autoclosure () -> String = "") {
    let k = stat(name)
    var s = stats[k]!
    s.cases += 1
    var bad = false
    precondition(got.count == ref.count, "\(name): count \(got.count) vs \(ref.count)")
    for i in 0..<ref.count {
        s.values += 1
        if same(got[i], ref[i]) { s.identical += 1 } else {
            bad = true
            s.maxErr = max(s.maxErr, ulps(got[i], ref[i]))
            if s.firstFail.isEmpty { s.firstFail = "\(ctx()) [\(i)] swift \(got[i]) c++ \(ref[i])" }
        }
    }
    if bad {
        s.failures += 1
        if verbose && s.failures <= 40 { print("  differ: \(name) \(ctx())") }
    }
    stats[k] = s
}
/// Tolerance comparison with a precomputed error measure.
func cmpTol(_ name: String, tol: Double, err: Double, identical: Int, values: Int, _ ctx: @autoclosure () -> String = "") {
    let k = stat(name, exact: false, tol: tol)
    var s = stats[k]!
    s.cases += 1
    s.values += values
    s.identical += identical
    if err.isNaN || err > s.maxErr { s.maxErr = err.isNaN ? .nan : max(s.maxErr, err) }
    if !(err <= tol) {
        s.failures += 1
        if s.firstFail.isEmpty { s.firstFail = "\(ctx()) err \(err)" }
    }
    stats[k] = s
}
func countSame(_ a: [Double], _ b: [Double]) -> Int { zip(a, b).filter { same($0.0, $0.1) }.count }

// MARK: - helpers

func m3f(_ v: ArraySlice<Double>) -> Matrix3f {   // row-major 9 values
    let a = Array(v)
    var m = Matrix3f()
    for r in 0..<3 { for c in 0..<3 { m[r: r, c: c] = Float(a[r * 3 + c]) } }
    return m
}
func m3d(_ v: ArraySlice<Double>) -> Matrix3d {
    let a = Array(v)
    var m = Matrix3d()
    for r in 0..<3 { for c in 0..<3 { m[r: r, c: c] = a[r * 3 + c] } }
    return m
}
func m4f(_ v: ArraySlice<Double>) -> Matrix4f {
    let a = Array(v)
    var m = Matrix4f()
    for r in 0..<4 { for c in 0..<4 { m[r: r, c: c] = Float(a[r * 4 + c]) } }
    return m
}
func m4d(_ v: ArraySlice<Double>) -> Matrix4d {
    let a = Array(v)
    var m = Matrix4d()
    for r in 0..<4 { for c in 0..<4 { m[r: r, c: c] = a[r * 4 + c] } }
    return m
}
func rm(_ m: Matrix3f) -> [Double] { var o: [Double] = []; for r in 0..<3 { for c in 0..<3 { o.append(Double(m[r: r, c: c])) } }; return o }
func rm(_ m: Matrix3d) -> [Double] { var o: [Double] = []; for r in 0..<3 { for c in 0..<3 { o.append(m[r: r, c: c]) } }; return o }
func rm(_ m: Matrix4f) -> [Double] { var o: [Double] = []; for r in 0..<4 { for c in 0..<4 { o.append(Double(m[r: r, c: c])) } }; return o }
func rm(_ m: Matrix4d) -> [Double] { var o: [Double] = []; for r in 0..<4 { for c in 0..<4 { o.append(m[r: r, c: c]) } }; return o }
func dm<T: BinaryFloatingPoint>(_ rows: Int, _ cols: Int, _ v: ArraySlice<Double>) -> DMatrix<T> {
    var m = DMatrix<T>(rows, cols)
    var i = 0
    for x in v { m.data[i] = T(x); i += 1 }
    return m
}
func dv<T: BinaryFloatingPoint>(_ m: DMatrix<T>) -> [Double] { m.data.map { Double($0) } }
func qf(_ v: [Double], _ o: Int) -> Quaternionf { Quaternionf(w: Float(v[o + 3]), x: Float(v[o]), y: Float(v[o + 1]), z: Float(v[o + 2])) }
func qd(_ v: [Double], _ o: Int) -> Quaterniond { Quaterniond(w: v[o + 3], x: v[o], y: v[o + 1], z: v[o + 2]) }
func q4(_ q: Quaternionf) -> [Double] { [Double(q.x), Double(q.y), Double(q.z), Double(q.w)] }
func q4(_ q: Quaterniond) -> [Double] { [q.x, q.y, q.z, q.w] }
func v3(_ v: Vector3f) -> [Double] { [Double(v.x), Double(v.y), Double(v.z)] }
func v3(_ v: Vector3d) -> [Double] { [v.x, v.y, v.z] }

/// Column j of a column-major rows x cols array.
func column(_ a: [Double], _ rows: Int, _ j: Int) -> [Double] { Array(a[(j * rows)..<(j * rows + rows)]) }
func dist(_ a: [Double], _ b: [Double], _ sign: Double) -> Double {
    var s = 0.0
    for i in 0..<a.count { let d = a[i] - sign * b[i]; s += d * d }
    return s.squareRoot()
}
func dot(_ a: [Double], _ b: [Double]) -> Double { var s = 0.0; for i in 0..<a.count { s += a[i] * b[i] }; return s }
/// max |Q^T Q - I| of the columns of a column-major rows x cols array.
func orthoErr(_ a: [Double], _ rows: Int, _ cols: Int) -> Double {
    var e = 0.0
    for i in 0..<cols { for j in 0...i {
        let d = dot(column(a, rows, i), column(a, rows, j)) - (i == j ? 1 : 0)
        e = max(e, abs(d))
    } }
    return e
}

/// Compares singular / eigen vectors up to sign: columns 0..<k of a (swift) and b (c++) with values `vals`
/// (gap-aware). Returns (max normalised error, signs). Columns k..<cols (non-unique completion) are
/// compared only when exactly one exists (unique up to sign); otherwise checked for orthonormality.
func cmpVectors(_ got: [Double], _ ref: [Double], rows: Int, cols: Int, vals: [Double], extraValue: Double?) -> (Double, [Double]) {
    let vmax = max(vals.map { abs($0) }.max() ?? 0, Double.leastNormalMagnitude)
    var allVals = vals
    if cols > vals.count, let e = extraValue { allVals += [Double](repeating: e, count: cols - vals.count) }
    var err = 0.0
    var signs: [Double] = []
    for j in 0..<cols {
        if j >= vals.count && cols - vals.count > 1 { signs.append(0); continue }
        var gap = Double.infinity
        for i in 0..<allVals.count where i != j { gap = min(gap, abs(allVals[i] - allVals[j])) }
        if gap.isInfinite { gap = vmax }
        let a = column(got, rows, j), b = column(ref, rows, j)
        let s: Double = dot(a, b) >= 0 ? 1 : -1
        signs.append(s)
        let e = dist(a, b, s) * min(gap, vmax) / vmax
        err = max(err, e)
    }
    err = max(err, orthoErr(got, rows, cols) * 1e-3)   // orthonormality error, scaled to the same order
    return (err, signs)
}

// MARK: - checks per record type

let epsD = Double.ulpOfOne, epsF = Double(Float.ulpOfOne)

func checkQuatFromMat(_ tag: Int, _ inp: [Double], _ out: [Double]) {
    if tag == 1 { cmpExact("Quaternionf(Matrix3f)", q4(Quaternionf(m3f(inp[0..<9]))), out, "\(inp)") }
    else { cmpExact("Quaterniond(Matrix3d)", q4(Quaterniond(m3d(inp[0..<9]))), out, "\(inp)") }
}
func checkQuatOps(_ tag: Int, _ inp: [Double], _ out: [Double]) {
    if tag == 3 {
        let a = qf(inp, 0), b = qf(inp, 4)
        let v = Vector3f(Float(inp[8]), Float(inp[9]), Float(inp[10]))
        cmpExact("Quaternionf q*q", q4(a * b), Array(out[0..<4]))
        cmpExact("Quaternionf q*v", v3(a * v), Array(out[4..<7]))
        cmpExact("Quaternionf toRotationMatrix", rm(a.toRotationMatrix()), Array(out[7..<16]))
        cmpExact("Quaternionf normalized", q4(a.normalized()), Array(out[16..<20]))
        cmpExact("Quaternionf inverse", q4(a.inverse()), Array(out[20..<24]))
        cmpExact("Quaternionf squaredNorm, norm", [Double(a.squaredNorm()), Double(a.norm())], Array(out[24..<26]))
        cmpExact("Quaternionf conjugate", q4(a.conjugate()), Array(out[26..<30]))
        // info: simd's quaternion against Eigen
        let sq = simd_quatf(ix: a.x, iy: a.y, iz: a.z, r: a.w) * simd_quatf(ix: b.x, iy: b.y, iz: b.z, r: b.w)
        cmpExact(stat("info: simd_quatf product vs Eigen", info: true), [Double(sq.imag.x), Double(sq.imag.y), Double(sq.imag.z), Double(sq.real)], Array(out[0..<4]))
    } else {
        let a = qd(inp, 0), b = qd(inp, 4)
        let v = Vector3d(inp[8], inp[9], inp[10])
        cmpExact("Quaterniond q*q", q4(a * b), Array(out[0..<4]))
        cmpExact("Quaterniond q*v", v3(a * v), Array(out[4..<7]))
        cmpExact("Quaterniond toRotationMatrix", rm(a.toRotationMatrix()), Array(out[7..<16]))
        cmpExact("Quaterniond normalized", q4(a.normalized()), Array(out[16..<20]))
        cmpExact("Quaterniond inverse", q4(a.inverse()), Array(out[20..<24]))
        cmpExact("Quaterniond squaredNorm, norm", [a.squaredNorm(), a.norm()], Array(out[24..<26]))
        cmpExact("Quaterniond conjugate", q4(a.conjugate()), Array(out[26..<30]))
        let sv = simd_quatd(ix: a.x, iy: a.y, iz: a.z, r: a.w).act(v)
        cmpExact(stat("info: simd_quatd.act vs Eigen q*v", info: true), v3(sv), Array(out[4..<7]))
    }
}
func checkInverse(_ tag: Int, _ inp: [Double], _ out: [Double]) {
    switch tag {
    case 5:
        let m = m3f(inp[0..<9])
        cmpExact("eigenInverse(Matrix3f)", rm(eigenInverse(m)), out)
        cmpExact(stat("info: simd Matrix3f.inverse vs Eigen", info: true), rm(m.inverse), out)
    case 6:
        let m = m3d(inp[0..<9])
        cmpExact("eigenInverse(Matrix3d)", rm(eigenInverse(m)), out)
        cmpExact(stat("info: simd Matrix3d.inverse vs Eigen", info: true), rm(m.inverse), out)
    case 7: cmpExact("eigenInverse(Matrix4f)", rm(eigenInverse(m4f(inp[0..<16]))), out)
    default: cmpExact("eigenInverse(Matrix4d)", rm(eigenInverse(m4d(inp[0..<16]))), out)
    }
}
func checkVec3(_ tag: Int, _ inp: [Double], _ out: [Double]) {
    if tag == 9 {
        let a = Vector3f(Float(inp[0]), Float(inp[1]), Float(inp[2])), b = Vector3f(Float(inp[3]), Float(inp[4]), Float(inp[5]))
        cmpExact("eigenCross(Vector3f)", v3(eigenCross(a, b)), Array(out[0..<3]))
        cmpExact("eigenDot(Vector3f)", [Double(eigenDot(a, b))], [out[3]])
        cmpExact("eigenNorm(Vector3f)", [Double(eigenNorm(a))], [out[4]])
        cmpExact("eigenSquaredNorm(Vector3f)", [Double(eigenSquaredNorm(a))], [out[5]])
        cmpExact(stat("info: simd cross(Vector3f) vs Eigen", info: true), v3(simd_cross(a, b)), Array(out[0..<3]))
        cmpExact(stat("info: simd dot(Vector3f) vs Eigen", info: true), [Double(simd_dot(a, b))], [out[3]])
        cmpExact(stat("info: simd length(Vector3f) vs Eigen norm", info: true), [Double(simd_length(a))], [out[4]])
    } else {
        let a = Vector3d(inp[0], inp[1], inp[2]), b = Vector3d(inp[3], inp[4], inp[5])
        cmpExact("eigenCross(Vector3d)", v3(eigenCross(a, b)), Array(out[0..<3]))
        cmpExact("eigenDot(Vector3d)", [eigenDot(a, b)], [out[3]])
        cmpExact("eigenNorm(Vector3d)", [eigenNorm(a)], [out[4]])
        cmpExact("eigenSquaredNorm(Vector3d)", [eigenSquaredNorm(a)], [out[5]])
        cmpExact(stat("info: simd cross(Vector3d) vs Eigen", info: true), v3(simd_cross(a, b)), Array(out[0..<3]))
        cmpExact(stat("info: simd dot(Vector3d) vs Eigen", info: true), [simd_dot(a, b)], [out[3]])
        cmpExact(stat("info: simd length(Vector3d) vs Eigen norm", info: true), [simd_length(a)], [out[4]])
    }
}
func checkProd(_ tag: Int, _ inp: [Double], _ out: [Double]) {
    let r = Int(inp[0]), d = Int(inp[1]), c = Int(inp[2])
    let A = 3, B = 3 + r * d
    let ctx = "\(r)x\(d) * \(d)x\(c)"
    if tag == 11 || tag == 13 {
        let a: MatrixXd = dm(r, d, inp[A..<B]), b: MatrixXd = dm(d, c, inp[B..<(B + d * c)])
        let name = tag == 11 ? "DMatrix<Double> * (MatrixXd)" : stat("info: DMatrix<Double> * vs fixed-size Eigen products", info: true)
        cmpExact(name, dv(a * b), out, ctx)
    } else {
        let a: MatrixXf = dm(r, d, inp[A..<B]), b: MatrixXf = dm(d, c, inp[B..<(B + d * c)])
        let name = tag == 12 ? "DMatrix<Float> * (MatrixXf)" : stat("info: DMatrix<Float> * vs fixed-size Eigen products", info: true)
        cmpExact(name, dv(a * b), out, ctx)
    }
}
func checkSqNorm(_ tag: Int, _ inp: [Double], _ out: [Double]) {
    if tag == 15 {
        let v: VectorXd = dm(inp.count, 1, inp[0...])
        cmpExact("DMatrix<Double> squaredNorm, norm", [v.squaredNorm(), v.norm()], out, "n=\(inp.count)")
    } else {
        let v: VectorXf = dm(inp.count, 1, inp[0...])
        cmpExact("DMatrix<Float> squaredNorm, norm", [Double(v.squaredNorm()), Double(v.norm())], out, "n=\(inp.count)")
    }
}
/// 1-norm condition estimate from the oracle's matrix and Swift's inverse (only to scale tolerances).
func cond1(_ a: MatrixXd, _ inv: MatrixXd) -> Double {
    func n1(_ m: MatrixXd) -> Double {
        var best = 0.0
        for c in 0..<m.cols { var s = 0.0; for r in 0..<m.rows { s += abs(m[r, c]) }; best = max(best, s) }
        return best
    }
    return n1(a) * n1(inv)
}
func checkLDLT(_ inp: [Double], _ out: [Double]) {
    let n = Int(inp[0])
    var o = 1
    let h: MatrixXd = dm(n, n, inp[o..<(o + n * n)]); o += n * n
    let b: MatrixXd = dm(n, 1, inp[o..<(o + n)]); o += n
    let b2: MatrixXd = dm(n, 2, inp[o..<(o + 2 * n)])
    let l = h.ldlt()
    var p = 0
    let ctx = "n=\(n)"
    cmpExact("LDLT isPositive, info", [l.isPositive() ? 1 : 0, l.succeeded() ? 1 : 0], Array(out[0..<2]), ctx); p = 2
    cmpExact("LDLT matrixLDLT", dv(l.matrix), Array(out[p..<(p + n * n)]), ctx); p += n * n
    cmpExact("LDLT transpositions", l.transpositions.map { Double($0) }, Array(out[p..<(p + n)]), ctx); p += n
    let x = l.solve(b)
    cmpExact("LDLT solve (vector, as g2o LinearSolverDense)", dv(x), Array(out[p..<(p + n)]), ctx); p += n
    // matrix right-hand side: Eigen's blocked triangular_solve_matrix (not ported); relative to cond
    let x2 = l.solve(b2)
    let ref2 = Array(out[p..<(p + 2 * n)])
    let got2 = dv(x2)
    let scale = max(ref2.map { abs($0) }.max() ?? 0, 1e-300)
    var e = 0.0
    for i in 0..<ref2.count where !(same(got2[i], ref2[i])) { e = max(e, abs(got2[i] - ref2[i]) / scale) }
    if l.isPositive() && l.succeeded() {
        // only meaningful for factorisations g2o would use; error relative to cond * eps
        var hinv = MatrixXd(n, n)
        for c in 0..<n { var ec = MatrixXd(n, 1); ec[c, 0] = 1; let col = l.solve(ec); for r in 0..<n { hinv[r, c] = col[r, 0] } }
        let k = max(1, cond1(h, hinv))
        cmpTol("LDLT solve (2 columns), error / (cond * eps)", tol: 100, err: e.isNaN ? .nan : e / (k * epsD),
               identical: countSame(got2, ref2), values: ref2.count, ctx)
    }
}
func checkSVD(_ tag: Int, _ inp: [Double], _ out: [Double]) {
    let m = Int(inp[0]), n = Int(inp[1]), mode = Int(inp[2])
    let k = min(m, n)
    let isD = tag == 19
    let tol = isD ? 1e-12 : 1e-6
    let wantU = mode != 2, thin = mode == 1
    let ucols = thin ? k : m, vcols = thin ? k : n
    var sv: [Double], U: [Double] = [], Vv: [Double]
    if isD {
        let a: MatrixXd = dm(m, n, inp[3...])
        let r = a.jacobiSVD(computeU: wantU, computeV: true, thin: thin)
        sv = r.singularValues; if wantU { U = r.U.data }; Vv = r.V.data
    } else {
        let a: MatrixXf = dm(m, n, inp[3...])
        let r = a.jacobiSVD(computeU: wantU, computeV: true, thin: thin)
        sv = r.singularValues.map { Double($0) }; if wantU { U = r.U.data.map { Double($0) } }; Vv = r.V.data.map { Double($0) }
    }
    let prec = isD ? "double" : "float"
    let kind = "\(m)x\(n) mode \(mode)"
    let rsv = Array(out[0..<k])
    var p = k
    let smax = max(rsv.max() ?? 0, 1e-300)
    var e = 0.0
    for i in 0..<k { e = max(e, abs(sv[i] - rsv[i]) / smax) }
    if isD {
        cmpTol("JacobiSVD double: singular values", tol: tol, err: e, identical: countSame(sv, rsv), values: k, kind)
    } else {
        // Both float results against the singular values of the same (exact) input computed in double:
        // Swift (LAPACK sgesvd) must be within 1e-6 * sigma_max of them; the difference to Eigen may in
        // addition contain Eigen's own float error (its one-sided Jacobi sweeps round more than LAPACK).
        let ad: MatrixXd = dm(m, n, inp[3...])
        let truth = ad.jacobiSVD(computeU: false, computeV: false).singularValues
        var es = 0.0, ee = 0.0
        for i in 0..<k { es = max(es, abs(sv[i] - truth[i]) / smax); ee = max(ee, abs(rsv[i] - truth[i]) / smax) }
        cmpTol("JacobiSVD float: singular values vs exact (double) ones", tol: tol, err: es, identical: 0, values: k, kind)
        cmpTol(stat("info: JacobiSVD float: Eigen's own error vs exact (double) ones", exact: false, tol: 1, info: true), tol: 1, err: ee, identical: 0, values: k, kind)
        cmpTol("JacobiSVD float: singular values vs Eigen, error - Eigen's own error", tol: tol, err: e - ee,
               identical: countSame(sv, rsv), values: k, kind)
    }
    var signsU: [Double] = []
    if wantU {
        let rU = Array(out[p..<(p + m * ucols)]); p += m * ucols
        let (eu, su) = cmpVectors(U, rU, rows: m, cols: ucols, vals: rsv, extraValue: 0)
        signsU = su
        cmpTol("JacobiSVD \(prec): U up to sign (gap-aware)", tol: tol, err: eu, identical: countSame(U, rU), values: rU.count, kind)
    }
    let rV = Array(out[p..<(p + n * vcols)])
    let (ev, sV) = cmpVectors(Vv, rV, rows: n, cols: vcols, vals: rsv, extraValue: 0)
    cmpTol("JacobiSVD \(prec): V up to sign (gap-aware)", tol: tol, err: ev, identical: countSame(Vv, rV), values: rV.count, kind)
    if wantU {
        // u_i and v_i must flip together (for unique, non-zero singular values)
        var bad = 0.0
        for i in 0..<k where rsv[i] > smax * 1e-5 && signsU[i] != 0 && sV[i] != 0 {
            var gap = Double.infinity
            for j in 0..<k where j != i { gap = min(gap, abs(rsv[j] - rsv[i])) }
            if gap > smax * 1e-5 && signsU[i] != sV[i] { bad = 1 }
        }
        cmpTol("JacobiSVD \(prec): consistent signs of u_i, v_i", tol: 0, err: bad, identical: 0, values: 0, kind)
    }
}
func checkHQR(_ inp: [Double], _ out: [Double]) {
    let V = MatrixXd.jacobiSVDHouseholderQRFullV(row: inp)
    cmpExact("JacobiSVD<MatrixXd, HouseholderQR>(1x3, FullV).matrixV() (MLPnP nullspace)", dv(V), out, "\(inp)")
    // what LAPACK would give: the same null space, another basis (shown for the MLPnP port)
    let a: MatrixXd = dm(1, 3, inp[0...])
    let L = a.jacobiSVD(computeU: false, computeV: true).V
    cmpExact(stat("info: dgesvd V vs Eigen's HouseholderQR V for 1x3", info: true), dv(L), out)
}
func checkSAE(_ inp: [Double], _ out: [Double]) {
    let n = Int(inp[0])
    let a: MatrixXd = dm(n, n, inp[1...])
    let r = a.selfAdjointEigen()
    let rv = Array(out[0..<n]), rV = Array(out[n..<(n + n * n)])
    let vmax = max(rv.map { abs($0) }.max() ?? 0, 1e-300)
    var e = 0.0
    for i in 0..<n { e = max(e, abs(r.eigenvalues[i] - rv[i]) / vmax) }
    cmpTol("SelfAdjointEigenSolver: eigenvalues", tol: 1e-12, err: e, identical: countSame(r.eigenvalues, rv), values: n, "n=\(n)")
    let (ev, _) = cmpVectors(r.eigenvectors.data, rV, rows: n, cols: n, vals: rv, extraValue: nil)
    cmpTol("SelfAdjointEigenSolver: eigenvectors up to sign (gap-aware)", tol: 1e-12, err: ev, identical: countSame(r.eigenvectors.data, rV), values: n * n, "n=\(n)")
}
func checkEig4(_ inp: [Double], _ out: [Double]) {
    let a: MatrixXf = dm(4, 4, inp[0...])
    let r = a.eigenSolver()
    let er = Array(out[0..<4]), ei = Array(out[4..<8]), ev = Array(out[8..<24])
    // eigenvalues as sorted sets (LAPACK and Eigen order them differently)
    let gs = r.eigenvaluesReal.map { Double($0) }.sorted(), rs = er.sorted()
    let vmax = max(rs.map { abs($0) }.max() ?? 0, 1e-30)
    var e = 0.0
    for i in 0..<4 { e = max(e, abs(gs[i] - rs[i]) / vmax) }
    if ei.allSatisfy({ $0 == 0 }) {
        // as for the float SVD: against the exact eigenvalues (double), and against Eigen minus Eigen's own error
        let ad: MatrixXd = dm(4, 4, inp[0...])
        let truth = ad.selfAdjointEigen().eigenvalues
        var es = 0.0, ee = 0.0
        for i in 0..<4 { es = max(es, abs(gs[i] - truth[i]) / vmax); ee = max(ee, abs(rs[i] - truth[i]) / vmax) }
        cmpTol("EigenSolver<Matrix4f>: eigenvalues vs exact (double) ones", tol: 1e-6, err: es, identical: 0, values: 4)
        cmpTol(stat("info: EigenSolver<Matrix4f>: Eigen's own error vs exact (double) ones", exact: false, tol: 1, info: true), tol: 1, err: ee, identical: 0, values: 4)
        cmpTol("EigenSolver<Matrix4f>: eigenvalues (as a set) vs Eigen, error - Eigen's own error", tol: 1e-6, err: e - ee, identical: 0, values: 4)
        // the eigenvector of the largest eigenvalue (Sim3Solver's choice), up to sign, gap-aware
        let gi = (0..<4).max { r.eigenvaluesReal[$0] < r.eigenvaluesReal[$1] }!
        let ri = (0..<4).max { er[$0] < er[$1] }!
        let g = (0..<4).map { Double(r.eigenvectorsReal[$0, gi]) }, rf = column(ev, 4, ri)
        var gap = Double.infinity
        for j in 0..<4 where j != ri { gap = min(gap, abs(er[j] - er[ri])) }
        let s: Double = dot(g, rf) >= 0 ? 1 : -1
        cmpTol("EigenSolver<Matrix4f>: eigenvector of the max eigenvalue up to sign (gap-aware)", tol: 1e-6,
               err: dist(g, rf, s) * min(gap, vmax) / vmax, identical: 0, values: 4)
    } else {
        cmpTol("EigenSolver<Matrix4f>: complex cases (unexpected for symmetric N)", tol: 0, err: 1, identical: 0, values: 0)
    }
}
func checkInvX(_ tag: Int, _ inp: [Double], _ out: [Double]) {
    let n = Int(inp[0])
    if tag == 23 {
        let a: MatrixXd = dm(n, n, inp[1...])
        let inv = a.inverse()
        let ref = Array(out[0..<(n * n)])
        let rinv: MatrixXd = dm(n, n, ref[0...])
        let k = cond1(a, rinv)
        let scale = ref.map { abs($0) }.max()!
        var e = 0.0
        for i in 0..<ref.count { e = max(e, abs(inv.data[i] - ref[i])) }
        cmpTol("MatrixXd inverse: error / (max|inv| * cond * eps)", tol: 10, err: e / (scale * k * epsD), identical: countSame(inv.data, ref), values: ref.count, "n=\(n) cond=\(k)")
        // det(A + E) with |E| ~ n eps |A|: relative error up to about cond * n * eps
        let det = a.determinant()
        cmpTol("MatrixXd determinant: relative error / (cond * n * eps)", tol: 10, err: abs(det - out[n * n]) / abs(out[n * n]) / (k * Double(n) * epsD), identical: same(det, out[n * n]) ? 1 : 0, values: 1, "n=\(n)")
    } else {
        let a: MatrixXf = dm(n, n, inp[1...])
        let inv = a.inverse()
        let ref = Array(out[0..<(n * n)])
        let rinv: MatrixXd = dm(n, n, ref[0...])
        let k = cond1(dm(n, n, inp[1...]), rinv)
        let scale = ref.map { abs($0) }.max()!
        var e = 0.0
        for i in 0..<ref.count { e = max(e, abs(Double(inv.data[i]) - ref[i])) }
        cmpTol("MatrixXf inverse: error / (max|inv| * cond * eps)", tol: 10, err: e / (scale * k * epsF), identical: countSame(dv(inv), ref), values: ref.count, "n=\(n) cond=\(k)")
    }
}
func checkConv(_ tag: Int, _ inp: [Double], _ out: [Double]) {
    switch tag {
    case 25: cmpExact("cppInt(Float) vs (int)", [Double(cppInt(Float(inp[0])))], out, "\(inp[0])")
    case 26: cmpExact("cppInt(Double) vs (int)", [Double(cppInt(inp[0]))], out, "\(inp[0])")
    case 27: cmpExact("cvRoundToInt(Float) vs cvRound", [Double(cvRoundToInt(Float(inp[0])))], out, "\(inp[0])")
    default: cmpExact("cvRoundToInt(Double) vs cvRound", [Double(cvRoundToInt(inp[0]))], out, "\(inp[0])")
    }
}

// Objects for RefSet / RefMap
final class Obj: IdKeyed {
    let refKey: Int
    init(_ k: Int) { refKey = k }
}
var objs: [Int: Obj] = [:]   // lookup only, never iterated
func obj(_ k: Int) -> Obj { if let o = objs[k] { return o }; let o = Obj(k); objs[k] = o; return o }

func checkSet(_ inp: [Double], _ out: [Double]) {
    var s = SortedSet<Int>()
    var rs = RefSet<Obj>()
    var got: [Double] = [], gotR: [Double] = []
    let nops = inp.count / 2
    for i in 0..<nops {
        let op = Int(inp[2 * i]), k = Int(inp[2 * i + 1])
        var r = 0.0, rr = 0.0
        switch op {
        case 0: r = s.insert(k) ? 1 : 0; rr = rs.insert(obj(k)) ? 1 : 0
        case 1: r = s.remove(k) ? 1 : 0; rr = rs.remove(obj(k)) ? 1 : 0
        case 2: r = s.contains(k) ? 1 : 0; rr = rs.contains(obj(k)) ? 1 : 0
        case 3:
            r = Double(s.elements.firstIndex { $0 >= k } ?? s.count)
            rr = Double(rs.array.firstIndex { $0.refKey >= k } ?? rs.count)
        default: s.removeAll(); rs.removeAll()
        }
        got.append(r); gotR.append(rr)
        if i % 500 == 499 || i == nops - 1 {
            got.append(Double(s.count)); got += s.map { Double($0) }
            gotR.append(Double(rs.count)); gotR += rs.map { Double($0.refKey) }
            if s.first != s.elements.first || s.last != s.elements.last { got.append(.nan) }
        }
    }
    cmpExact("SortedSet<Int> vs std::set<int>", got, out)
    cmpExact("RefSet<T> vs std::set<T*> (ordered by id)", gotR, out)
}
func checkMap(_ inp: [Double], _ out: [Double]) {
    var m = SortedMap<Int, Double>()
    var rm = RefMap<Obj, Double>()
    var got: [Double] = [], gotR: [Double] = []
    let nops = inp.count / 3
    for i in 0..<nops {
        let op = Int(inp[3 * i]), k = Int(inp[3 * i + 1]), v = inp[3 * i + 2]
        var r = 0.0, rr = 0.0
        let o = obj(k)
        switch op {
        case 5: m[k] = v; rm[o] = v
        case 6: m[k, default: 0] += v; rm[o, default: 0] += v
        case 1: r = m.removeValue(forKey: k) != nil ? 1 : 0; rr = rm.removeValue(forKey: o) != nil ? 1 : 0
        case 7: r = m[k] ?? .nan; rr = rm[o] ?? .nan
        case 2: r = m.contains(k) ? 1 : 0; rr = rm.contains(o) ? 1 : 0
        case 3: r = Double(m.lowerBoundIndex(k)); rr = Double(rm.keys.firstIndex { $0.refKey >= k } ?? rm.count)
        default: m.removeAll(); rm.removeAll()
        }
        got.append(r); gotR.append(rr)
        if i % 500 == 499 || i == nops - 1 {
            got.append(Double(m.count)); for (kk, vv) in m { got.append(Double(kk)); got.append(vv) }
            gotR.append(Double(rm.count)); for (kk, vv) in rm { gotR.append(Double(kk.refKey)); gotR.append(vv) }
            for j in 0..<m.count where m.element(at: j).key != m.keys[j] { got.append(.nan) }
        }
    }
    cmpExact("SortedMap<Int,V> vs std::map<int,V>", got, out)
    cmpExact("RefMap<T,V> vs std::map<T*,V> (ordered by id)", gotR, out)
}

// MARK: - main loop

var nrec = 0
while off < blob.count {
    let tag = readI32(), nIn = readI32(), nOut = readI32()
    let inp = readD(nIn), out = readD(nOut)
    nrec += 1
    switch tag {
    case 1, 2: checkQuatFromMat(tag, inp, out)
    case 3, 4: checkQuatOps(tag, inp, out)
    case 5, 6, 7, 8: checkInverse(tag, inp, out)
    case 9, 10: checkVec3(tag, inp, out)
    case 11, 12, 13, 14: checkProd(tag, inp, out)
    case 15, 16: checkSqNorm(tag, inp, out)
    case 17: checkLDLT(inp, out)
    case 19, 20: checkSVD(tag, inp, out)
    case 21: checkSAE(inp, out)
    case 31: checkHQR(inp, out)
    case 22: checkEig4(inp, out)
    case 23, 24: checkInvX(tag, inp, out)
    case 25, 26, 27, 28: checkConv(tag, inp, out)
    case 29: checkSet(inp, out)
    case 30: checkMap(inp, out)
    default: print("unknown tag \(tag)"); exit(2)
    }
}

// MARK: - report

print("math check: \(nrec) records from \(args[1])")
var failed = false
for name in order {
    let s = stats[name]!
    let cls = s.info ? "info " : (s.exact ? "exact" : "tol  ")
    let status = s.info ? "" : (s.failures == 0 ? "OK  " : "FAIL")
    var line = "\(status.padding(toLength: 4, withPad: " ", startingAt: 0)) [\(cls)] \(name): \(s.cases) cases, \(s.identical)/\(s.values) identical"
    if s.exact { line += s.failures == 0 ? "" : ", \(s.failures) differ, max \(s.maxErr) ulp" }
    else { line += String(format: ", max err %.3g (tol %.3g)", s.maxErr, s.tol) + (s.failures > 0 ? ", \(s.failures) over" : "") }
    print(line)
    if s.failures > 0 && !s.firstFail.isEmpty { print("       first: \(s.firstFail.prefix(300))") }
    if !s.info && s.failures > 0 { failed = true }
}
print(failed ? "MATH CHECK FAILED" : "MATH CHECK PASSED")
exit(failed ? 1 : 0)
