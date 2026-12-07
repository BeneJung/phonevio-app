//
//  main.swift (scripts/oss_check/solver/ldlt)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "solver": the port's
//  g2o.LinearSolverEigen / g2o.EigenSimplicialLDLT (G2oOptimizer.swift) against g2o's LinearSolverEigen
//  (Eigen 3.4 SimplicialLDLT with AMD ordering) on the random systems of oracle.cpp. For every case and
//  both solves (first: pattern + analyzePattern, second: values only) the AMD permutation, D and the
//  solution x must be bit-identical, and the success flag equal.
//    ldlt_check <dir with cases.bin>        Pass: "LDLT CHECK PASSED", exit 0.
//
//  This file is part of the verification of a translation of ORB-SLAM3 (GPLv3 or later).
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle et al. Eigen: MPL2.
//

import Foundation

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

let dir = CommandLine.arguments.count > 1 ? CommandLine.arguments[1] : "."
guard let data = FileManager.default.contents(atPath: dir + "/cases.bin") else { print("cannot read \(dir)/cases.bin"); exit(2) }
var pos = 0
func i32() -> Int { let v = data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: pos, as: Int32.self) }; pos += 4; return Int(v) }
func f64() -> Double { let v = data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: pos, as: Double.self) }; pos += 8; return v }

let T = i32()
var total = 0, badX = 0, badPerm = 0, badD = 0, badOk = 0, maxRel = 0.0, maxN = 0
for t in 0..<T {
    let nb = i32()
    var dims = [Int](); for _ in 0..<nb { dims.append(i32()) }
    let nblk = i32()
    let A = g2o.BlockCCS()
    var ls = g2o.LinearSolverEigen()
    for rep in 0..<2 {
        var blocks: [(Int, Int, [Double])] = []
        for _ in 0..<nblk {
            let r = i32(), c = i32()
            var v = [Double](); for _ in 0..<(dims[r] * dims[c]) { v.append(f64()) }
            blocks.append((r, c, v))
        }
        if rep == 0 {
            var colPtr = [Int](repeating: 0, count: nb + 1)
            var rowIdx: [Int] = []
            for c in 0..<nb {
                rowIdx += blocks.filter { $0.1 == c }.map { $0.0 }.sorted()
                colPtr[c + 1] = rowIdx.count
            }
            A.setPattern(rowDim: dims, colDim: dims, colPtr: colPtr, rowIdx: rowIdx)
            ls = g2o.LinearSolverEigen()
            ls.initialize()
        }
        A.clear()
        for (r, c, v) in blocks {
            let k = A.find(r, c)
            for q in 0..<v.count { A.values.ptr[A.valOff[k] + q] = v[q] }
        }
        let n = A.cols
        maxN = max(maxN, n)
        var b = [Double](); for _ in 0..<n { b.append(f64()) }
        let okC = i32() != 0
        var xC = [Double](); for _ in 0..<n { xC.append(f64()) }
        var pinvC = [Int](); for _ in 0..<n { pinvC.append(i32()) }
        var dC = [Double](); for _ in 0..<n { dC.append(f64()) }
        var x = [Double](repeating: 0, count: n)
        let ok = b.withUnsafeBufferPointer { bp in x.withUnsafeMutableBufferPointer { xp in ls.solve(A, xp.baseAddress!, bp.baseAddress!) } }
        total += 1
        if ok != okC { badOk += 1 }
        if ls._cholesky.permPinv != pinvC { badPerm += 1 }
        if ok && okC {
            var dx = false, dd = false, mr = 0.0, mx = 0.0
            for i in 0..<n {
                if x[i].bitPattern != xC[i].bitPattern { dx = true }
                if ls._cholesky.diag[i].bitPattern != dC[i].bitPattern { dd = true }
                mr = max(mr, abs(x[i] - xC[i])); mx = max(mx, abs(xC[i]))
            }
            if dx { badX += 1; maxRel = max(maxRel, mr / max(mx, 1e-300)) }
            if dd { badD += 1 }
        }
    }
}
print("LDLT: \(total) solves (\(T) systems, up to \(maxN) rows): success flag differs \(badOk), permutation differs \(badPerm), D differs \(badD), x differs \(badX) (max rel \(maxRel))")
let passed = badOk == 0 && badPerm == 0 && badD == 0 && badX == 0
print(passed ? "LDLT CHECK PASSED" : "LDLT CHECK FAILED")
exit(passed ? 0 : 1)
