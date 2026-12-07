//
//  main.swift (scripts/oss_check/savers-runner/saver_check)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift) verification of unit "savers-runner"
//
//  Two checks of SystemSavers.swift, compiled with the port's folder:
//    saver_check fmt <outdir>
//        writes fmt_bits.txt (numbers as bit patterns) and fmt_swift.txt (the lines the savers' formatting
//        functions make of them); fmt_oracle (C++, the ostream code of System.cc) must print the same
//        lines from fmt_bits.txt. Covers +-0, tiny, huge, random values of every magnitude.
//    saver_check debug <vocabulary> <settings.yaml> <outdir>
//        sets the LocalMapping members that SaveDebugData writes (6 calls: empty and filled mcovInertial,
//        specials +-0, -5e-7, inf, nan, 1e300) and calls SaveDebugData in <outdir>/swift; writes the values
//        as bit patterns to <outdir>/debug_cases.txt, from which debug_oracle (C++, steps 1-6 of
//        System::SaveDebugData verbatim) must write the same init_* files (cmp, file by file).
//    saver_check run <vocabulary> <settings.yaml> <euroc folder> <outdir> <frames>
//        tracks the first <frames> frames of a recording with the IMU_MONOCULAR sensor (the savers
//        for non-monocular sensors work with it), then calls every saver and checks
//          - SaveTrajectoryEuRoC(file, biggest map) / SaveKeyFrameTrajectoryEuRoC(file, biggest map) are
//            byte-identical to System.swift's versions without the map argument,
//          - SaveTrajectoryTUM: one line per tracked frame (not lost), each line has 8 fields, the
//            quaternion is a unit quaternion, times increase,
//          - SaveKeyFrameTrajectoryTUM: one line per good keyframe, pose to 7 digits,
//          - SaveTrajectoryKITTI: 12 numbers per line; where TUM has a frame, KITTI's R and t equal
//            the TUM pose (R from the quaternion) to 1e-5,
//          - SaveDebugData: its files exist after one call and a second call appends,
//          - the savers refuse (MONOCULAR): checked on a second System with the monocular sensor, no file.
//        Prints "SAVERS CHECK PASSED" or the failures.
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

func fail(_ s: String) -> Never { FileHandle.standardError.write((s + "\n").data(using: .utf8)!); exit(1) }

struct Rng {
    var s: UInt64 = 0x9E3779B97F4A7C15
    mutating func next() -> UInt64 { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s }
    mutating func unit() -> Double { Double(next() >> 11) / Double(1 << 53) }
}

let args = CommandLine.arguments
if args.count < 3 { fail("usage: saver_check fmt <outdir> | debug <voc> <yaml> <outdir> | run <voc> <yaml> <euroc folder> <outdir> <frames>") }

if args[1] == "fmt" {
    let out = args[2]
    var rng = Rng()
    var bits = "", lines = ""
    func hex32(_ f: Float) -> String { String(f.bitPattern, radix: 16) }
    func randFloat() -> Float {
        let e = Int(rng.next() % 40) - 20   // 1e-20 .. 1e19
        let m = Float(rng.unit() * 2 - 1)
        return m * Float(pow(10.0, Double(e) * ((rng.next() & 3 == 0) ? 1 : 0.15)))
    }
    for i in 0..<4000 {
        var comps: [Float] = (0..<7).map { _ in randFloat() }
        if i % 7 == 0 { comps = (0..<7).map { _ in Float(rng.unit() * 4 - 2) } }
        if i == 0 { comps = [0, -0.0, 1e-12, -1e-12, 5e-10, 1, -1] }
        if i == 1 { comps = [1e10, -1e10, 123456.789, 0.0000005, 0.0000015, 0.5, 0.25] }
        let t: Double = (i % 3 == 0) ? 1403636579763555584 * (1 + 1e-9 * rng.unit()) : rng.unit() * 1e4
        // the savers format Twc.translation() and Twc.unit_quaternion(); here the fields are formatted as given
        // through SE3f (translation as given; the quaternion is stored as given by SO3f(Quaternionf) only if
        // unit, so unit quaternions are made first and read back through the same accessors).
        var q = Quaternionf(w: comps[6], x: comps[3], y: comps[4], z: comps[5])
        let n = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).squareRoot()
        if n == 0 || !n.isFinite { q = Quaternionf(w: 1, x: 0, y: 0, z: 0) } else { q = Quaternionf(w: q.w / n, x: q.x / n, y: q.y / n, z: q.z / n) }
        let T = Sophus.SE3f(Sophus.SO3f(q), Vector3f(comps[0], comps[1], comps[2]))
        let qq = T.unit_quaternion(), tt = T.translation()
        let fields = [tt.x, tt.y, tt.z, qq.x, qq.y, qq.z, qq.w].map(hex32).joined(separator: " ")
        for kind in ["tum", "euroc", "kf"] {
            bits += "\(kind) \(String(t.bitPattern, radix: 16)) \(fields)\n"
            if kind == "kf" { lines += System.tumLine(t, 6, T, 7) } else { lines += System.tumLine(t, 6, T, 9) }
        }
        let R = Matrix3f(Vector3f(randFloat(), randFloat(), randFloat()), Vector3f(randFloat(), randFloat(), randFloat()), Vector3f(randFloat(), randFloat(), randFloat()))
        let tv = Vector3f(randFloat(), randFloat(), randFloat())
        var kb = "kitti"
        for r in 0..<3 { for c in 0..<3 { kb += " " + hex32(R[r: r, c: c]) } }
        kb += " " + hex32(tv.x) + " " + hex32(tv.y) + " " + hex32(tv.z)
        bits += kb + "\n"
        lines += System.kittiLine(R, tv)
    }
    try! bits.write(toFile: out + "/fmt_bits.txt", atomically: true, encoding: .utf8)
    try! lines.write(toFile: out + "/fmt_swift.txt", atomically: true, encoding: .utf8)
    print("wrote \(lines.split(separator: "\n").count) lines")
    exit(0)
}

if args[1] == "debug" {
    // SaveDebugData's files for set values of the LocalMapping members; debug_oracle (steps 1-6 of the C++,
    // verbatim) must write the same files from debug_cases.txt.
    if args.count < 5 { fail("usage: saver_check debug <voc> <yaml> <outdir>") }
    let out = args[4]
    guard let slam = System(args[2], args[3], .IMU_MONOCULAR, false) else { fail("cannot create System") }
    let lm = slam.mpLocalMapper!
    var rng = Rng(s: 0x2545F4914F6CDD1D)
    func hex64(_ d: Double) -> String { String(d.bitPattern, radix: 16) }
    func value(_ k: Int) -> Double {
        let special: [Double] = [0, -0.0, -1e-7, 4e-7, 5e-7, -5e-7, 0.0000015, 1e300, -1e-300, .infinity, -.infinity, .nan, 1403636579763555584]
        if k % 5 == 0 { return special[Int(rng.next() % UInt64(special.count))] }
        let e = Double(Int(rng.next() % 30) - 15)
        return (rng.unit() * 2 - 1) * pow(10, e)
    }
    // (sect, idx, cov rows, cols): ORB-SLAM3 never fills mcovInertial (0 x 0); a filled one shows the
    // precision that the C++'s one ofstream keeps from step 5 to step 6.
    let cases: [(Int, Int, Int, Int)] = [(0, 0, 0, 0), (0, 1, 0, 0), (3, 0, 9, 9), (3, 1, 0, 0), (3, 2, 2, 3), (4, 0, 1, 0)]
    var text = ""
    let cwd = FileManager.default.currentDirectoryPath
    try? FileManager.default.createDirectory(atPath: out + "/swift", withIntermediateDirectories: true)
    FileManager.default.changeCurrentDirectoryPath(out + "/swift")
    var k = 0
    for (sect, idx, rows, cols) in cases {
        func v() -> Double { k += 1; return value(k) }
        lm.mInitSect = sect
        lm.mScale = v()
        var R = Matrix3d.identity
        for r in 0..<3 { for c in 0..<3 { R[r: r, c: c] = v() } }
        lm.mRwg = R
        lm.mCostTime = v()
        lm.mbg = Vector3d(v(), v(), v())
        lm.mba = Vector3d(v(), v(), v())
        var cov = MatrixXd(rows, cols)
        for r in 0..<rows { for c in 0..<cols { cov[r, c] = v() } }
        lm.mcovInertial = cov
        lm.mInitTime = v()
        var line = "\(sect) \(idx) \(hex64(lm.mScale))"
        for r in 0..<3 { for c in 0..<3 { line += " " + hex64(R[r: r, c: c]) } }
        line += " " + hex64(lm.mCostTime)
        for x in [lm.mbg.x, lm.mbg.y, lm.mbg.z, lm.mba.x, lm.mba.y, lm.mba.z] { line += " " + hex64(x) }
        line += " \(rows) \(cols)"
        for r in 0..<rows { for c in 0..<cols { line += " " + hex64(cov[r, c]) } }
        line += " " + hex64(lm.mInitTime) + "\n"
        text += line
        slam.SaveDebugData(idx)   // step 0 finds no map: no init_FrameTrajectoy file (the C++ would crash)
    }
    FileManager.default.changeCurrentDirectoryPath(cwd)
    try! text.write(toFile: out + "/debug_cases.txt", atomically: true, encoding: .utf8)
    slam.Shutdown()
    print("wrote \(cases.count) SaveDebugData calls into \(out)/swift")
    exit(0)
}

// ---- run
if args[1] != "run" || args.count < 7 { fail("usage: saver_check run <voc> <yaml> <euroc folder> <outdir> <frames>") }
let voc = args[2], yaml = args[3], root = args[4], outdir = args[5]
let nFrames = Int(args[6]) ?? 300
var failures: [String] = []
func check(_ ok: Bool, _ what: String) { if !ok { failures.append(what); print("FAIL: \(what)") } else { print("ok:   \(what)") } }

// frames and IMU as the runner reads them (positional mode, t * 1e-9)
let stampText = try! String(contentsOfFile: root + "/timestamps.txt", encoding: .utf8)
let stamps: [Int64] = stampText.split(whereSeparator: { $0.isNewline || $0 == " " }).compactMap { Int64($0) }
var imu: [[Double]] = []
for line in try! String(contentsOfFile: root + "/mav0/imu0/data.csv", encoding: .utf8).split(whereSeparator: { $0.isNewline }) {
    if line.first == "#" { continue }
    let v = line.split(whereSeparator: { $0 == "," || $0 == " " }).compactMap { Double($0) }
    if v.count >= 7 { imu.append([v[0] * 1e-9, v[4], v[5], v[6], v[1], v[2], v[3]]) }
}
func readGray(_ path: String) -> OrbGrayImage {
    // as oss_run's readGray: ImageIO, 8-bit DeviceGray, interpolation none
    guard let src = CGImageSourceCreateWithURL(URL(fileURLWithPath: path) as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { fail("cannot read \(path)") }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    buf.withUnsafeMutableBytes { p in
        let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                            space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue)!
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
    }
    return OrbGrayImage(width: w, height: h, pixels: buf)
}
guard let slam = System(voc, yaml, .IMU_MONOCULAR, false) else { fail("cannot create System") }
var next = 0
while next < imu.count && imu[next][0] <= Double(stamps[0]) * 1e-9 { next += 1 }
if next > 0 { next -= 1 }
for k in 0..<min(nFrames, stamps.count) {
    let t = Double(stamps[k]) * 1e-9
    var samples: [IMU.Point] = []
    if k > 0 {
        while next < imu.count && imu[next][0] <= t {
            let s = imu[next]
            samples.append(IMU.Point(Float(s[1]), Float(s[2]), Float(s[3]), Float(s[4]), Float(s[5]), Float(s[6]), s[0]))
            next += 1
        }
    }
    if k > 0 && samples.count < 2 { continue }
    _ = slam.TrackMonocular(readGray(root + "/mav0/cam0/data/\(stamps[k]).png"), t, samples)
}
slam.Shutdown()
_ = slam.WaitForThreads(5)
let atlas = slam.GetAtlas()!
var biggest: Map? = nil
var most = 0
for m in atlas.GetAllMaps() { let n = m.GetAllKeyFrames().count; if n > most { most = n; biggest = m } }
guard let big = biggest else { fail("no map after \(nFrames) frames") }
print("map with \(most) keyframes; tracked frames \(slam.mpTracker!.mlRelativeFramePoses.count)")
let o = outdir + "/"
slam.SaveTrajectoryEuRoC(o + "a_f.txt")
slam.SaveKeyFrameTrajectoryEuRoC(o + "a_kf.txt")
slam.SaveTrajectoryEuRoC(o + "b_f.txt", big)
slam.SaveKeyFrameTrajectoryEuRoC(o + "b_kf.txt", big)
check(FileManager.default.contents(atPath: o + "a_f.txt") == FileManager.default.contents(atPath: o + "b_f.txt")
      && (FileManager.default.contents(atPath: o + "b_f.txt")?.count ?? 0) > 0, "SaveTrajectoryEuRoC(file, map) == SaveTrajectoryEuRoC(file)")
check(FileManager.default.contents(atPath: o + "a_kf.txt") == FileManager.default.contents(atPath: o + "b_kf.txt")
      && (FileManager.default.contents(atPath: o + "b_kf.txt")?.count ?? 0) > 0, "SaveKeyFrameTrajectoryEuRoC(file, map) == SaveKeyFrameTrajectoryEuRoC(file)")

slam.SaveTrajectoryTUM(o + "tum_f.txt")
slam.SaveKeyFrameTrajectoryTUM(o + "tum_kf.txt")
slam.SaveTrajectoryKITTI(o + "kitti_f.txt")
func rows(_ p: String) -> [[String]] {
    (try? String(contentsOfFile: p, encoding: .utf8))?.split(separator: "\n").map { $0.split(separator: " ").map(String.init) } ?? []
}
let tum = rows(o + "tum_f.txt"), kf = rows(o + "tum_kf.txt"), kitti = rows(o + "kitti_f.txt")
let tr = slam.mpTracker!
let notLost = tr.mlbLost.filter { !$0 }.count
check(tum.count == notLost, "SaveTrajectoryTUM: one line per tracked frame (\(tum.count) of \(tr.mlbLost.count), lost \(tr.mlbLost.count - notLost))")
check(kitti.count == tr.mlRelativeFramePoses.count, "SaveTrajectoryKITTI: one line per frame (\(kitti.count))")
check(tum.allSatisfy { $0.count == 8 && $0[0].split(separator: ".").last?.count == 6 && $0[1].split(separator: ".").last?.count == 9 }, "TUM lines: 8 fields, time 6 and pose 9 digits")
check(tum.allSatisfy { r in let q = r[4...7].map { Double($0)! }; return abs(q.reduce(0) { $0 + $1 * $1 } - 1) < 1e-6 }, "TUM quaternions are unit")
check(zip(tum.dropFirst(), tum).allSatisfy { Double($0[0])! >= Double($1[0])! }, "TUM times do not decrease")
var goodKF = 0
for k in big.GetAllKeyFrames() where !k.isBad() { goodKF += 1 }
check(kf.count == atlas.GetAllKeyFrames().filter { !$0.isBad() }.count, "SaveKeyFrameTrajectoryTUM: one line per good keyframe (\(kf.count); biggest map \(goodKF))")
check(kf.allSatisfy { $0.count == 8 && $0[1].split(separator: ".").last?.count == 7 }, "KF TUM lines: pose with 7 digits")
check(kitti.allSatisfy { $0.count == 12 && $0.allSatisfy { $0.split(separator: ".").last?.count == 9 } }, "KITTI lines: 12 numbers with 9 digits")
// KITTI vs TUM at the not lost frames
var maxDiff = 0.0
var ti = 0
for (i, lost) in tr.mlbLost.enumerated() where !lost {
    let q = tum[ti][4...7].map { Double($0)! }, t = tum[ti][1...3].map { Double($0)! }
    let (x, y, z, w) = (q[0], q[1], q[2], q[3])
    let R = [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]
    let kr = kitti[i].map { Double($0)! }
    let kk = [kr[0], kr[1], kr[2], kr[4], kr[5], kr[6], kr[8], kr[9], kr[10]], kt = [kr[3], kr[7], kr[11]]
    for j in 0..<9 { maxDiff = max(maxDiff, abs(R[j] - kk[j])) }
    for j in 0..<3 { maxDiff = max(maxDiff, abs(t[j] - kt[j])) }
    ti += 1
}
check(maxDiff < 1e-5, "KITTI and TUM give the same poses (max difference \(maxDiff))")
// SaveDebugData
let cwd = FileManager.default.currentDirectoryPath
FileManager.default.changeCurrentDirectoryPath(outdir)
let sect = slam.mpLocalMapper!.mInitSect
slam.SaveDebugData(7)
slam.SaveDebugData(8)
for n in ["init_Scale_\(sect).txt", "init_GDir_\(sect).txt", "init_CompCost_\(sect).txt", "init_Biases_\(sect).txt", "init_Time_\(sect).txt", "init_FrameTrajectoy_\(sect)_7.txt", "init_CovMatrix_\(sect)_7.txt"] {
    check(FileManager.default.fileExists(atPath: n), "SaveDebugData wrote \(n)")
}
check(rows("init_Scale_\(sect).txt").count == 2 && rows("init_GDir_\(sect).txt").count == 6 && rows("init_Biases_\(sect).txt").count == 4, "SaveDebugData appends (2 calls: 2 scales, 6 GDir rows, 4 bias rows)")
FileManager.default.changeCurrentDirectoryPath(cwd)
slam.Release()

// monocular sensor refuses
do {
    guard let mono = System(voc, yaml, .MONOCULAR, false) else { fail("cannot create mono System") }
    mono.SaveTrajectoryTUM(o + "mono_tum.txt")
    mono.SaveTrajectoryKITTI(o + "mono_kitti.txt")
    check(!FileManager.default.fileExists(atPath: o + "mono_tum.txt") && !FileManager.default.fileExists(atPath: o + "mono_kitti.txt"), "MONOCULAR: SaveTrajectoryTUM / KITTI refuse and write nothing")
    mono.Shutdown()
}
if failures.isEmpty { print("SAVERS CHECK PASSED") } else { print("SAVERS CHECK FAILED: \(failures.count)"); exit(1) }
