//
//  main.swift (system_check)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), verification of the unit "system"
//  (System.swift, scripts/oss_run/main.swift, scripts/oss_run/build.sh).
//
//  Reads what scripts/oss_check/system/run.sh produced in <outdir> and gives the verdict:
//
//  1. Runner input path, bit-exact: for every recording and sensor, the dump of what each
//     System::TrackMonocular call receives (frame time, image size, FNV-1a hash of the pixels,
//     IMU samples as float / double bits, held-back frames) from the Swift runner
//     (OSS_RUN_DUMP_INPUTS) and from the C++ runner's own code (oracle.cpp) must be identical.
//  2. Determinism: every Swift run of a recording gives byte-identical f_ / kf_ files, the same
//     counts (frames, located, maps, keyframes, map points) and the same log apart from the timing
//     line.
//  3. File format: every line of the Swift f_ / kf_ files has the C++ layout: 8 columns separated by
//     one space, the time with 6 decimals (setprecision(6) fixed of 1e9*t) and 7 pose values with 9
//     decimals (setprecision(9) fixed), "\n" endings; the C++ files are checked against the same
//     pattern, and the decimals of each column are compared with the C++ files.
//  4. Statistics, against the spread of the threaded C++ runs (it is not deterministic, PORTING.md
//     section 2, so the comparison is statistical):
//     - located fraction within 5 percentage points of the C++ median;
//     - maps and keyframes within [0.9 * C++ min, 1.1 * C++ max];
//     - ATE (RMSE of positions after Umeyama alignment: Sim(3) mono, SE(3) inertial) of the Swift f_
//       against each C++ f_, on the frames both saved (exact timestamp match): the median over the
//       C++ runs must be at most 2 x the C++ run-to-run spread (median of the pairwise ATEs of the
//       C++ runs), with a floor of 1 mm for the spread; likewise each kf_ against the other runs' f_
//       (the runs choose different keyframes; every keyframe time is a frame time of f_);
//     - where code/runs/<rec>/euroc/reference_tum.txt exists (ground truth / ARKit, matched to the
//       nearest pose within 10 ms): Swift ATE at most 2 x the median C++ ATE (floor 1 cm);
//     - map points, saved poses (coverage) and time are reported, not judged.
//     An ATE with fewer than 10 common poses is "n/a" and not judged (reported).
//
//  Results of 3 Dec 2026 (5 C++ runs, 2 Swift runs, System.mMapperLatencyFrames = 2): parts 1-3 pass
//  on all 16 recording/sensor pairs; part 4 fails on 5 of 16 (7 criteria), all where the C++ runs
//  themselves scatter through different reset / new-map sequences early in the recording (advio-15,
//  iphone-pots2 inertial, 76f5cdbb01 mono), the lego1 inertial ATE (8.4 mm vs 2 x 4.2 mm) and the
//  pots1 mono keyframes (34 vs 22..27). With the mapper run right after every frame (latency 0) the
//  keyframe counts were 1.3-2.1 x the C++ ones in mono.
//
//  usage:  system_check <outdir> <code/runs folder>     (env RECS, MODES as run.sh)
//  exit 0 and "SYSTEM CHECK PASSED" when every check passes.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import Accelerate

// MARK: - input

struct Summary { var frames = 0, located = 0, maps = 0, keyframes = 0, points = 0; var load = 0.0, median = 0.0, longest = 0.0 }

/// The summary line both runners print last.
func readSummary(_ log: String) -> Summary? {
    guard let text = try? String(contentsOfFile: log, encoding: .utf8) else { return nil }
    guard let line = text.split(separator: "\n").last(where: { $0.hasPrefix("frames ") }) else { return nil }
    let nums = line.split(whereSeparator: { !("0123456789.".contains($0)) }).compactMap { Double($0) }
    guard nums.count >= 8 else { return nil }
    return Summary(frames: Int(nums[0]), located: Int(nums[1]), maps: Int(nums[2]), keyframes: Int(nums[3]),
                   points: Int(nums[4]), load: nums[5], median: nums[6], longest: nums[7])
}

struct Pose { var key: String; var t: Double; var p: SIMD3<Double> }

func readTrajectory(_ path: String) -> [Pose]? {
    guard let text = try? String(contentsOfFile: path, encoding: .utf8) else { return nil }
    var out: [Pose] = []
    for line in text.split(separator: "\n") {
        let v = line.split(separator: " ")
        guard v.count >= 4, let t = Double(v[0]), let x = Double(v[1]), let y = Double(v[2]), let z = Double(v[3]) else { continue }
        out.append(Pose(key: String(v[0]), t: t, p: SIMD3(x, y, z)))
    }
    return out
}

/// TUM ground truth: t[s] x y z qx qy qz qw
func readTUM(_ path: String) -> [Pose]? {
    guard let text = try? String(contentsOfFile: path, encoding: .utf8) else { return nil }
    var out: [Pose] = []
    for line in text.split(separator: "\n") where !line.hasPrefix("#") {
        let v = line.split(whereSeparator: { $0 == " " || $0 == "\t" || $0 == "," })
        guard v.count >= 4, let t = Double(v[0]), let x = Double(v[1]), let y = Double(v[2]), let z = Double(v[3]) else { continue }
        out.append(Pose(key: String(v[0]), t: t, p: SIMD3(x, y, z)))
    }
    return out.sorted { $0.t < $1.t }
}

// MARK: - alignment

/// Umeyama: s, R, t minimising |y - (s R x + t)|^2; ATE = RMSE of the aligned positions.
func ate(_ x: [SIMD3<Double>], _ y: [SIMD3<Double>], sim3: Bool) -> Double {
    let n = Double(x.count)
    let mx = x.reduce(SIMD3<Double>(), +) / n, my = y.reduce(SIMD3<Double>(), +) / n
    var sigma = [Double](repeating: 0, count: 9)   // column-major 3x3: sum (y-my)(x-mx)^T / n
    var varx = 0.0
    for i in 0..<x.count {
        let a = y[i] - my, b = x[i] - mx
        for r in 0..<3 { for c in 0..<3 { sigma[c * 3 + r] += a[r] * b[c] / n } }
        varx += (b * b).sum() / n
    }
    var jobu = Int8(UInt8(ascii: "A")), jobvt = Int8(UInt8(ascii: "A"))
    var m: __CLPK_integer = 3, nn: __CLPK_integer = 3, lda: __CLPK_integer = 3, ldu: __CLPK_integer = 3, ldvt: __CLPK_integer = 3
    var s = [Double](repeating: 0, count: 3), u = [Double](repeating: 0, count: 9), vt = [Double](repeating: 0, count: 9)
    var work = [Double](repeating: 0, count: 64); var lwork: __CLPK_integer = 64; var info: __CLPK_integer = 0
    dgesvd_(&jobu, &jobvt, &m, &nn, &sigma, &lda, &s, &u, &ldu, &vt, &ldvt, &work, &lwork, &info)
    func U(_ r: Int, _ c: Int) -> Double { u[c * 3 + r] }
    func VT(_ r: Int, _ c: Int) -> Double { vt[c * 3 + r] }
    func det(_ f: (Int, Int) -> Double) -> Double {
        f(0, 0) * (f(1, 1) * f(2, 2) - f(1, 2) * f(2, 1)) - f(0, 1) * (f(1, 0) * f(2, 2) - f(1, 2) * f(2, 0))
            + f(0, 2) * (f(1, 0) * f(2, 1) - f(1, 1) * f(2, 0))
    }
    let d: [Double] = [1, 1, det(U) * det(VT) < 0 ? -1 : 1]
    var R = [[Double]](repeating: [0, 0, 0], count: 3)
    for r in 0..<3 { for c in 0..<3 { for k in 0..<3 { R[r][c] += U(r, k) * d[k] * VT(k, c) } } }
    let scale = sim3 && varx > 0 ? (s[0] * d[0] + s[1] * d[1] + s[2] * d[2]) / varx : 1
    func rot(_ v: SIMD3<Double>) -> SIMD3<Double> {
        SIMD3(R[0][0] * v.x + R[0][1] * v.y + R[0][2] * v.z, R[1][0] * v.x + R[1][1] * v.y + R[1][2] * v.z,
              R[2][0] * v.x + R[2][1] * v.y + R[2][2] * v.z)
    }
    let t = my - scale * rot(mx)
    var sum = 0.0
    for i in 0..<x.count { let e = y[i] - (scale * rot(x[i]) + t); sum += (e * e).sum() }
    return (sum / n).squareRoot()
}

/// ATE of trajectory a aligned onto b, on the poses with the same timestamp; nil below 10 common poses.
func ateRuns(_ a: [Pose], _ b: [Pose], sim3: Bool) -> (Double, Int)? {
    var bi: [String: SIMD3<Double>] = [:]
    for p in b { bi[p.key] = p.p }
    var x: [SIMD3<Double>] = [], y: [SIMD3<Double>] = []
    for p in a { if let q = bi[p.key] { x.append(p.p); y.append(q) } }   // a in file order: deterministic
    if x.count < 10 { return nil }
    return (ate(x, y, sim3: sim3), x.count)
}

/// ATE against ground truth (seconds), nearest reference pose within 10 ms.
func ateGT(_ a: [Pose], _ gt: [Pose], sim3: Bool) -> (Double, Int)? {
    var x: [SIMD3<Double>] = [], y: [SIMD3<Double>] = []
    for p in a {
        let t = p.t * 1e-9
        var lo = 0, hi = gt.count
        while lo < hi { let mid = (lo + hi) / 2; if gt[mid].t < t { lo = mid + 1 } else { hi = mid } }
        var best: Pose? = nil
        for j in [lo - 1, lo] where j >= 0 && j < gt.count {
            if abs(gt[j].t - t) <= 0.01 && (best == nil || abs(gt[j].t - t) < abs(best!.t - t)) { best = gt[j] }
        }
        if let g = best { x.append(p.p); y.append(g.p) }
    }
    if x.count < 10 { return nil }
    return (ate(x, y, sim3: sim3), x.count)
}

func median(_ v: [Double]) -> Double {
    if v.isEmpty { return .nan }
    let s = v.sorted()
    return s.count % 2 == 1 ? s[s.count / 2] : 0.5 * (s[s.count / 2 - 1] + s[s.count / 2])
}

// MARK: - format

/// The decimals of each column, or nil if a line does not have the EuRoC saver layout.
func formatSignature(_ path: String) -> (ok: Bool, decimals: [Int], lines: Int, problem: String) {
    guard let data = FileManager.default.contents(atPath: path), let text = String(data: data, encoding: .utf8) else {
        return (false, [], 0, "unreadable")
    }
    if text.contains("\r") { return (false, [], 0, "CR line endings") }
    if !text.isEmpty && !text.hasSuffix("\n") { return (false, [], 0, "no final newline") }
    var sig: [Int]? = nil
    var n = 0
    for line in text.split(separator: "\n", omittingEmptySubsequences: false).dropLast() {
        n += 1
        let cols = line.split(separator: " ", omittingEmptySubsequences: false)
        if cols.count != 8 { return (false, [], n, "line \(n): \(cols.count) columns") }
        var d: [Int] = []
        for (i, c) in cols.enumerated() {
            var s = Substring(c)
            if i > 0 && s.hasPrefix("-") { s = s.dropFirst() }
            let parts = s.split(separator: ".", omittingEmptySubsequences: false)
            if parts.count != 2 || parts[0].isEmpty || !parts[0].allSatisfy({ $0.isASCII && $0.isNumber })
                || !parts[1].allSatisfy({ $0.isASCII && $0.isNumber }) {
                return (false, [], n, "line \(n): column \(i + 1) '\(c)' is not fixed-point")
            }
            d.append(parts[1].count)
        }
        if sig == nil { sig = d } else if sig! != d { return (false, [], n, "line \(n): decimals \(d) differ from \(sig!)") }
    }
    let expect = [6, 9, 9, 9, 9, 9, 9, 9]
    if let s = sig, s != expect { return (false, s, n, "decimals \(s), expected \(expect)") }
    return (true, sig ?? expect, n, "")
}

// MARK: - main

let args = CommandLine.arguments
if args.count < 3 { print("usage: system_check <outdir> <code/runs folder>"); exit(2) }
let out = args[1], runsDir = args[2]
let env = ProcessInfo.processInfo.environment
let recs = (env["RECS"] ?? "advio-15 iphone-lego1 iphone-lego2 iphone-lego3 iphone-pots1 iphone-pots2 9559250e9a 76f5cdbb01")
    .split(separator: " ").map(String.init)
let modes = (env["MODES"] ?? "inertial mono").split(separator: " ").map(String.init)
let fm = FileManager.default

var failures: [String] = []
var notes: [String] = []
func check(_ ok: Bool, _ what: String) -> String {
    if !ok { failures.append(what) }
    return ok ? "ok" : "FAIL"
}
func f3(_ x: Double) -> String { x.isNaN ? "n/a" : String(format: "%.4f", x) }

print("SYSTEM CHECK: \(out)\n")
var table: [String] = []
for rec in recs {
    for mode in modes {
        let tag = "\(rec) \(mode)"
        let dir = "\(out)/runs/\(rec)/\(mode)"
        let sim3 = mode == "mono"
        print("== \(tag)")

        // 1. input path
        let ci = "\(out)/inputs/\(rec)_\(mode).cpp.bin", si = "\(out)/inputs/\(rec)_\(mode).swift.bin"
        if let a = fm.contents(atPath: ci), let b = fm.contents(atPath: si) {
            var msg = "identical (\(a.count) bytes)"
            if a != b {
                var i = 0
                while i < min(a.count, b.count) && a[i] == b[i] { i += 1 }
                msg = "differ at byte \(i) of \(a.count) / \(b.count)"
            }
            print("  inputs (TrackMonocular arguments, C++ runner code vs oss_run): \(msg) \(check(a == b, "\(tag): runner inputs \(msg)"))")
        } else {
            print("  inputs: missing dump \(check(false, "\(tag): input dumps missing"))")
        }

        // runs
        let names = ((try? fm.contentsOfDirectory(atPath: dir)) ?? []).sorted()
        func runs(_ kind: String) -> [(name: String, sum: Summary, f: [Pose], kf: [Pose])] {
            var r: [(String, Summary, [Pose], [Pose])] = []
            for n in names where n.hasPrefix(kind) {
                guard let s = readSummary("\(dir)/\(n)/log.txt") else {
                    print("  \(n): no summary line (crashed?)")
                    if kind == "swift" { _ = check(false, "\(tag): \(n) has no summary line") }
                    else { notes.append("\(tag): C++ \(n) has no summary line (excluded)") }
                    continue
                }
                r.append((n, s, readTrajectory("\(dir)/\(n)/f_run.txt") ?? [], readTrajectory("\(dir)/\(n)/kf_run.txt") ?? []))
            }
            return r
        }
        let cpp = runs("cpp"), sw = runs("swift")
        if cpp.isEmpty || sw.isEmpty {
            print("  runs missing (C++ \(cpp.count), Swift \(sw.count)) \(check(false, "\(tag): runs missing"))")
            continue
        }

        // 2. determinism
        let s0 = sw[0]
        for r in sw.dropFirst() {
            var same = true
            var why: [String] = []
            for file in ["f_run.txt", "kf_run.txt"] {
                let a = fm.contents(atPath: "\(dir)/\(s0.name)/\(file)"), b = fm.contents(atPath: "\(dir)/\(r.name)/\(file)")
                if a != b { same = false; why.append(file) }
            }
            let c0 = s0.sum, c1 = r.sum
            if (c0.frames, c0.located, c0.maps, c0.keyframes, c0.points) != (c1.frames, c1.located, c1.maps, c1.keyframes, c1.points) {
                same = false; why.append("counts")
            }
            func logBody(_ n: String) -> [Substring] {
                ((try? String(contentsOfFile: "\(dir)/\(n)/log.txt", encoding: .utf8)) ?? "").split(separator: "\n")
                    .filter { !$0.hasPrefix("frames ") }
            }
            if logBody(s0.name) != logBody(r.name) { same = false; why.append("log") }
            print("  determinism \(s0.name) vs \(r.name): \(same ? "bit-identical" : "differ in " + why.joined(separator: ", ")) \(check(same, "\(tag): Swift runs differ (\(why.joined(separator: ", ")))"))")
        }
        // Swift stats json = summary line
        if let data = fm.contents(atPath: "\(dir)/\(s0.name)/run_stats.json"),
           let j = try? JSONSerialization.jsonObject(with: data) as? [String: Any] {
            let ok = (j["frames"] as? Int) == s0.sum.frames && (j["located"] as? Int) == s0.sum.located
                && (j["maps"] as? Int) == s0.sum.maps && (j["keyframes"] as? Int) == s0.sum.keyframes
                && (j["map_points"] as? Int) == s0.sum.points
                && (j["sensor"] as? String) == (mode == "mono" ? "mono" : "mono_inertial")
            print("  run_stats.json agrees with the summary line: \(check(ok, "\(tag): stats json differs from summary"))")
        } else {
            print("  run_stats.json missing \(check(false, "\(tag): stats json missing"))")
        }

        // 3. format
        for file in ["f_run.txt", "kf_run.txt"] {
            // No file at all: the runners write none without a keyframe (orbslam3_save_trajectory).
            let cppMissing = cpp.filter { !fm.fileExists(atPath: "\(dir)/\($0.name)/\(file)") }.count
            if !fm.fileExists(atPath: "\(dir)/\(s0.name)/\(file)") {
                print("  format \(file): not written (C++: \(cppMissing) of \(cpp.count) runs wrote none either) \(check(cppMissing > 0, "\(tag): \(file) missing"))")
                continue
            }
            let fs = formatSignature("\(dir)/\(s0.name)/\(file)")
            var cppSig: [Int]? = nil
            var cppProblem = ""
            for c in cpp where fm.fileExists(atPath: "\(dir)/\(c.name)/\(file)") {
                let g = formatSignature("\(dir)/\(c.name)/\(file)")
                if g.ok && g.lines > 0 { cppSig = g.decimals } else if !g.ok { cppProblem = "\(c.name): \(g.problem)" }
            }
            if !cppProblem.isEmpty { notes.append("\(tag): C++ \(file) \(cppProblem)") }
            let ok = fs.ok && (cppSig == nil || cppSig! == fs.decimals)
            print("  format \(file): \(fs.lines) lines, decimals \(fs.decimals) (C++ \(cppSig.map { "\($0)" } ?? "none")) \(fs.problem) \(check(ok, "\(tag): \(file) format \(fs.problem)"))")
        }

        // 4. statistics
        let frames = Double(s0.sum.frames)
        let cLoc = cpp.map { Double($0.sum.located) / Double($0.sum.frames) }
        let sLoc = Double(s0.sum.located) / frames
        let locOK = abs(sLoc - median(cLoc)) <= 0.05
        print(String(format: "  located: Swift %.1f %%, C++ median %.1f %% (%.1f .. %.1f) ", 100 * sLoc, 100 * median(cLoc),
                     100 * (cLoc.min() ?? 0), 100 * (cLoc.max() ?? 0)) + check(locOK, "\(tag): located fraction"))
        for (label, get) in [("maps", { (s: Summary) in s.maps }), ("keyframes", { (s: Summary) in s.keyframes })] {
            let c = cpp.map { Double(get($0.sum)) }
            let v = Double(get(s0.sum))
            let ok = v >= 0.9 * c.min()! - 1e-9 && v <= 1.1 * c.max()! + 1e-9
            print("  \(label): Swift \(Int(v)), C++ \(c.map { Int($0) }) \(check(ok, "\(tag): \(label)"))")
        }
        print("  map points: Swift \(s0.sum.points), C++ \(cpp.map { $0.sum.points }) (reported)")
        print("  saved poses f_: Swift \(s0.f.count), C++ \(cpp.map { $0.f.count }); kf_: Swift \(s0.kf.count), C++ \(cpp.map { $0.kf.count }) (reported)")
        print(String(format: "  time: Swift tracking median %.1f ms, longest %.1f ms; C++ median %.1f ms (reported)",
                     s0.sum.median, s0.sum.longest, median(cpp.map { $0.sum.median })))

        // f_: frame trajectories against each other. kf_: the runs choose different keyframes, so a
        // kf_ file is compared with the other run's f_ (every keyframe is a tracked frame there).
        for file in ["f_", "kf_"] {
            func traj(_ r: (name: String, sum: Summary, f: [Pose], kf: [Pose])) -> [Pose] { file == "f_" ? r.f : r.kf }
            var pair: [Double] = []
            for i in 0..<cpp.count { for j in 0..<cpp.count where file == "f_" ? j > i : j != i {
                if let a = ateRuns(traj(cpp[j]), cpp[i].f, sim3: sim3) { pair.append(a.0) }
            } }
            var vs: [Double] = []
            var common: [Int] = []
            for c in cpp { if let a = ateRuns(traj(s0), c.f, sim3: sim3) { vs.append(a.0); common.append(a.1) } }
            let spread = median(pair)
            var line = "  ATE \(file) Swift vs C++: median \(f3(median(vs))) m over \(vs.count) runs (common poses \(common)); C++ pairwise median \(f3(spread)) m (\(pair.count) pairs, max \(f3(pair.max() ?? .nan)))"
            if vs.isEmpty || pair.isEmpty {
                line += " n/a"
                notes.append("\(tag): ATE \(file) not judged (Swift-C++ \(vs.count), C++ pairs \(pair.count))")
            } else {
                line += " " + check(median(vs) <= 2 * max(spread, 0.001), "\(tag): ATE \(file) vs C++ \(f3(median(vs))) > 2 x spread \(f3(spread))")
            }
            print(line)
        }
        let gtPath = "\(runsDir)/\(rec)/euroc/reference_tum.txt"
        if let gt = readTUM(gtPath) {
            let sg = ateGT(s0.f, gt, sim3: sim3)
            let cg = cpp.compactMap { ateGT($0.f, gt, sim3: sim3)?.0 }
            var line = "  ATE f_ vs reference_tum: Swift \(f3(sg?.0 ?? .nan)) m (\(sg?.1 ?? 0) poses), C++ \(cg.map(f3)) median \(f3(median(cg)))"
            if let s = sg, !cg.isEmpty {
                line += " " + check(s.0 <= 2 * max(median(cg), 0.01), "\(tag): ATE vs reference")
            } else {
                line += " n/a"
                notes.append("\(tag): reference ATE not judged")
            }
            print(line)
        }
        table.append(String(format: "%-14@ %-8@ located %5.1f%% (C++ %5.1f%%)  maps %d (C++ %@)  KFs %3d (C++ %@)",
                            rec as NSString, mode as NSString, 100 * sLoc, 100 * median(cLoc), s0.sum.maps,
                            cpp.map { "\($0.sum.maps)" }.joined(separator: ",") as NSString, s0.sum.keyframes,
                            cpp.map { "\($0.sum.keyframes)" }.joined(separator: ",") as NSString))
        print("")
    }
}

print("Summary:")
for t in table { print("  " + t) }
if !notes.isEmpty { print("\nNotes:"); for n in notes { print("  " + n) } }
if failures.isEmpty {
    print("\nSYSTEM CHECK PASSED")
    exit(0)
} else {
    print("\nFailures (\(failures.count)):")
    for f in failures { print("  " + f) }
    print("\nSYSTEM CHECK FAILED")
    exit(1)
}
