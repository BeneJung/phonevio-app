//
//  main.swift (scripts/oss_check/local-mapping, lm_check)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Check of the unit "local-mapping" (LocalMapping.swift) against the original ORB-SLAM3 C++.
//  Built with the OrbSlamSwift folder by build.sh (see README.md, build.sh and e2e.sh for how to run).
//  Four subcommands:
//
//  lm_check replay <voc> <settings.yaml> <data folder> <trajectory> <mode> <cpp.txt> <swift.txt> [full pass]
//    (mode as oracle.cpp: inertial | mono | inertial-init | stereo | stereo-inertial | stereo-inertial-init | rgbd)
//    The deterministic replay of oracle.cpp, with the Swift port: the same keyframes (real frames,
//    poses from the trajectory, the same fixed local search, real IMU preintegration), the same
//    LocalMapping passes (ProcessNewKeyFrame, MapPointCulling, CreateNewMapPoints, SearchInNeighbors,
//    KeyFrameCulling, in Run's order and with Run's queue checks), the same canonical state text
//    (floats as bit patterns). Compares the digest of every pass and the final state with the C++
//    output <cpp.txt>, line by line: bit-exact is required (the replay has no optimisation, and the
//    oracle's bump allocator makes the C++ container order equal to the port's mnId order).
//    Prints "[replay] ... IDENTICAL" and exits 0, or "[replay] first differing pass <p>" and exits 1.
//    Mode inertial-init also calls InitializeIMU(1e2, 1e10, true) after every pass until the map is
//    IMU-initialised and compares its result (scale, Rwg, biases, keyframe poses / velocities / biases,
//    map points) with tolerances (compareInit): FullInertialBA (g2o vs the port's solver) is not
//    bit-exact, everything before it is (the passes up to the init are compared bit for bit). Also
//    with the FullInertialBA's unobserved gauge (yaw, translation) removed (gaugeRemovedDiffs); LM_SENS
//    (colon-separated C++ outputs of oracle LM_PERTURB runs) widens the FullInertialBA tolerances to
//    twice what one-ulp changes do to the C++ itself.
//
//  lm_check stop <voc> <settings.yaml> <image.png> <cpp.txt> <swift.txt> [threads]
//    The stop / release / finish handshakes step by step (oracle.cpp stopMain), on the sequential
//    port (Run() as the mapper's turn) or in threads mode (RunThread on a CppThread); every line must
//    equal the threaded C++'s.
//
//  lm_check run <voc> <settings.yaml> <euroc folder> <name> [mono] [seq]
//    ("seq": System.mMapperLatencyFrames = 0, the mapper runs right after every frame; default: the
//    System's mapper latency model)
//    The end-to-end runner of scripts/oss_run/main.swift (same frames, IMU, hold-back of frames with
//    fewer than two IMU samples, same outputs f_<name>.txt / kf_<name>.txt), plus a log of the
//    LocalMapping state as Tracking sees it after each frame, in the format of "oracle run":
//    "[lm] <event> <t>" with t the frame time since the first frame, for MAPINIT (a map got its first
//    keyframes), IMUINIT (Map::isImuInitialized became true), VIBA1 / VIBA2 (Map::GetIniertialBA1/2
//    became true) and RESET (the current map changed); and per frame
//    "F <t> <AcceptKeyFrames> <KeyframesInQueue> <KFs in map> <imuInit> <BA1> <BA2> <mTinit> <curr KF time>
//    <Tracking::mnMatchesInliers> <map points in map>".
//
//  lm_check compare <code/runs folder> <e2e folder> <recordings...>
//    Compares the runs that e2e.sh made (<e2e>/<rec>/<inertial|mono>/{cppseq,cpp,cppi,swiftseq,swift}<i>)
//    in two pairings, each with all the criteria below:
//      sequential: swiftseq (mapper latency 0) against cppseq (the C++ threads, the tracking waiting for
//                  an idle mapper after every frame): the same execution model on both sides;
//      default:    swift (the System's default mapper latency) against the paced C++ (cpp: mono_inertial,
//                  cppi: oracle run; the IMU times from cppi, which has the per-frame log).
//    - keyframes (lines of kf_, i.e. the biggest map): Swift within [0.85 min, 1.15 max] of the reference runs;
//    - maps: Swift within [min, max] of the reference runs;
//    - IMU initialisation (inertial): recording time of IMUINIT / VIBA1 / VIBA2 in the final map (from
//      the "F" lines: the frame after which the tracking thread sees the flag; cleared by a map reset).
//      Pass: within [min - 0.2 s, max + 0.2 s] of the reference (0.2 s = 6 frames); a Swift run without
//      the event passes only if a reference run is also without it;
//    - ATE of kf_: the keyframe positions of one run against the frame positions (f_) of another run
//      at the same timestamps, after Umeyama alignment (Sim(3) for mono, SE(3) for IMU-mono). C++
//      spread = median over all ordered pairs of C++ runs (all three kinds); Swift = median over the
//      C++ runs. Pass:
//      Swift <= 2 x C++ spread;
//    - determinism: the two Swift runs (1 and 2) give byte-identical f_ and kf_ files.
//    Prints a table and "LOCAL-MAPPING E2E CHECK PASSED" (exit 0) or "... FAILED" (exit 1).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import ImageIO
import CoreGraphics
import Accelerate

func fail(_ message: String) -> Never {
    FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
    exit(1)
}

/// The PNG as 8-bit DeviceGray (mono_inertial.cpp readGray, as oss_run).
func readGray(_ path: String) -> OrbGrayImage? {
    let url = URL(fileURLWithPath: path)
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue)
        else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? OrbGrayImage(width: w, height: h, pixels: buf) : nil
}

/// A 16-bit grey PNG (TUM RGB-D depth) as decoded by ImageIO, without colour conversion (as oracle.cpp
/// readDepth16): width, height, samples.
func readDepth16(_ path: String) -> (Int, Int, [UInt16])? {
    let url = URL(fileURLWithPath: path)
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil),
          img.bitsPerComponent == 16, img.bitsPerPixel == 16,
          let data = img.dataProvider?.data, let b = CFDataGetBytePtr(data) else { return nil }
    let little = (img.bitmapInfo.rawValue & CGBitmapInfo.byteOrderMask.rawValue) == CGBitmapInfo.byteOrder16Little.rawValue
    let w = img.width, h = img.height, bpr = img.bytesPerRow
    var out = [UInt16](repeating: 0, count: w * h)
    for r in 0..<h {
        for c in 0..<w {
            let p = b + r * bpr + 2 * c
            out[r * w + c] = little ? UInt16(p[0]) | (UInt16(p[1]) << 8) : (UInt16(p[0]) << 8) | UInt16(p[1])
        }
    }
    return (w, h, out)
}

// (lines are split with isNewline: EuRoC's and TUM-VI's csv files end lines with "\r\n", one Character in Swift)
func readText(_ path: String) -> String {
    guard let s = try? String(contentsOfFile: path, encoding: .utf8) else { fail("cannot read \(path)") }
    return s
}

func numbers(_ line: Substring) -> [Double] {
    line.replacingOccurrences(of: ",", with: " ").split(separator: " ")
        .compactMap { Double($0.trimmingCharacters(in: .whitespacesAndNewlines)) }
}

func hf(_ f: Float) -> String { String(format: "%08x", f.bitPattern) }

// MARK: - replay

func stateLines(_ atlas: Atlas, _ lm: LocalMapping) -> [String] {
    var out: [String] = []
    let map = atlas.GetCurrentMap()
    let kfs = map.GetAllKeyFrames().sorted { $0.mnId < $1.mnId }
    func kfid(_ k: KeyFrame?) -> Int { k?.mnId ?? -1 }
    for k in kfs {
        var s = "K \(k.mnId) bad \(k.isBad() ? 1 : 0) prev \(kfid(k.mPrevKF)) next \(kfid(k.mNextKF)) parent \(kfid(k.GetParent())) conn"
        for i in 0..<k.mvpOrderedConnectedKeyFrames.count {
            s += " \(k.mvpOrderedConnectedKeyFrames[i].mnId):\(k.mvOrderedWeights[i])"
        }
        s += " ch"
        for c in k.GetChilds() { s += " \(c.mnId)" }
        s += " mp"
        let mps = k.GetMapPointMatches()
        for i in 0..<mps.count { if let p = mps[i] { s += " \(i):\(p.mnId)" } }
        if let p = k.mpImuPreintegrated {
            s += " imu \(hf(p.dT)) \(p.mvMeasurements.count)"
            for r in 0..<3 { s += " \(hf(p.dP[r])) \(hf(p.dV[r]))" }
            for r in 0..<3 { for c in 0..<3 { s += " \(hf(p.dR[r: r, c: c]))" } }
        }
        out.append(s)
    }
    let mps = map.GetAllMapPoints().sorted { $0.mnId < $1.mnId }
    for p in mps {
        let X = p.GetWorldPos(), n = p.GetNormal()
        var s = "M \(p.mnId) bad \(p.isBad() ? 1 : 0) first \(p.mnFirstKFid) ref \(kfid(p.GetReferenceKeyFrame()))"
        s += " pos \(hf(X.x)) \(hf(X.y)) \(hf(X.z)) nrm \(hf(n.x)) \(hf(n.y)) \(hf(n.z))"
        s += " d \(hf(p.mfMinDistance)) \(hf(p.mfMaxDistance)) vis \(p.mnVisible) found \(p.mnFound) desc "
        for b in p.GetDescriptor() { s += String(format: "%02x", b) }
        s += " obs"
        for o in p.GetObservations() { s += " \(o.key.mnId):\(o.value.0)" + (o.value.1 != -1 ? "/\(o.value.1)" : "") }
        out.append(s)
    }
    var s = "L queue \(lm.mlNewKeyFrames.count) recent"
    for p in lm.mlpRecentAddedMapPoints { s += " \(p.mnId)" }
    out.append(s)
    return out
}

func fnv(_ h0: UInt64, _ s: String) -> UInt64 {
    var h = h0
    for c in s.utf8 { h ^= UInt64(c); h = h &* 1099511628211 }
    h ^= 10; h = h &* 1099511628211
    return h
}

/// *-init modes: the passes before InitializeIMU bit for bit (digests), then the InitializeIMU result
/// with a tolerance: InertialOptimization (double) and the FullInertialBA inside it are not bit-exact
/// in the port (g2o's BlockSolver products and the 9x9 covariance inverse, PORTING.md sections 3 and
/// 5): InertialOptimization agrees to ~1e-14 relative (as in the optimizer-inertial check), and the
/// float keyframe / map point values to a few float ulps after the 100 LM iterations (measured on the
/// five iphone recordings and advio-15: up to 4.8e-7 for poses / velocities, 1.7e-6 m for map points
/// a few metres away). Tolerances (max abs): scale relative 1e-12, Rwg and the InertialOptimization
/// biases 1e-12, keyframe positions, rotations, velocities and map points 1e-5, keyframe biases 1e-6.
/// Flags (bad, bImu) and the set of keyframes / map points must be equal.
/// With LM_SENS (C++ outputs of the same replay with one-ulp changes before InitializeIMU, oracle
/// LM_PERTURB=1: the first map point, every<k>: every k-th map point): the FullInertialBA values
/// (keyframes, map points) may differ by up to twice the largest change those one-ulp changes make to
/// the C++ itself, where this is more than the fixed tolerance. Stereo-inertial EuRoC MH_01 needs it: its FullInertialBA has an unobserved gauge (global
/// translation and yaw) and far points (10-30 m at a 0.11 m baseline), and one ulp moves the C++
/// result by 1.6e-4 m (a common shift of all keyframes and points plus depth along far rays). The
/// InertialOptimization values (scale, Rwg, biases) keep 1e-12.
func initDiffs(_ cs: [String], _ ms: [String]) -> (ok: Bool, worst: [String: Double], order: [String]) {
    var ok = !cs.isEmpty && cs.count == ms.count && cs.first == ms.first
    var worst: [String: Double] = [:]
    var order: [String] = []
    func note(_ k: String, _ v: Double) { if worst[k] == nil { order.append(k) }; worst[k] = max(worst[k] ?? 0, v) }
    if cs.count > 1 && ms.count > 1 {
        for i in 1..<min(cs.count, ms.count) {
            let c = cs[i].split(separator: " "), m = ms[i].split(separator: " ")
            if c.count != m.count || c[0] != m[0] || (c[0] != "S" && (c[1] != m[1] || c[2] != m[2] || (c[0] == "IK" && c[3] != m[3]))) {
                ok = false; print("[replay]   differ: \(cs[i].prefix(120)) | \(ms[i].prefix(120))"); continue
            }
            let cv = c.compactMap { Double($0) }, mv = m.compactMap { Double($0) }
            func d(_ j: Int) -> Double { abs(cv[j] - mv[j]) }
            switch c[0] {
            case "S":
                note("scale (relative)", d(0) / abs(cv[0]))
                for j in 1...9 { note("Rwg", d(j)) }
                for j in 10...15 { note("bias g/a (InertialOptimization)", d(j)) }
            case "IK":
                for j in 3...5 { note("KF position", d(j)) }
                for j in 6...14 { note("KF rotation", d(j)) }
                for j in 15...17 { note("KF velocity", d(j)) }
                for j in 18...23 { note("KF bias", d(j)) }
            default:
                for j in 2...4 { note("map point", d(j)) }
            }
        }
    }
    return (ok, worst, order)
}

/// The FullInertialBA of InitializeIMU fixes no keyframe (bFixLocal false): after the gravity
/// alignment, global translation and yaw about the vertical are unobserved, and the result moves along
/// them with the smallest numerical difference. Stereo-inertial EuRoC V1_01 has its keyframes 70 m from
/// the origin (the trajectory's world frame), so a yaw of 1.7e-4 rad moves them by 0.9 m: the C++
/// itself moves by 1.9 m when one map point moves by one float ulp (LM_SENS). This removes that gauge:
/// the yaw about z and the translation that best map `other`'s keyframe positions onto `cs`'s (least
/// squares, closed form), applied to `other`'s keyframes (positions, rotations) and map points; returns
/// the worst remaining differences, keys "KF position", "KF rotation", "map point" with the suffix
/// " (gauge removed)".
func gaugeRemovedDiffs(_ cs: [String], _ other: [String]) -> [String: Double] {
    func parse(_ l: [String]) -> (k: [String: [Double]], m: [String: [Double]]) {
        var k: [String: [Double]] = [:], m: [String: [Double]] = [:]
        for line in l {
            let f = line.split(separator: " ")
            if f.first == "IK" { k[String(f[1])] = f.compactMap { Double($0) } }
            if f.first == "IM" { m[String(f[1])] = f.compactMap { Double($0) } }
        }
        return (k, m)
    }
    let a = parse(cs), b = parse(other)
    let ids = a.k.keys.filter { b.k[$0] != nil }.sorted()
    if ids.isEmpty { return [:] }
    var ca = [0.0, 0.0, 0.0], cb = [0.0, 0.0, 0.0]
    for id in ids { for j in 0..<3 { ca[j] += a.k[id]![3 + j]; cb[j] += b.k[id]![3 + j] } }
    for j in 0..<3 { ca[j] /= Double(ids.count); cb[j] /= Double(ids.count) }
    var num = 0.0, den = 0.0
    for id in ids {
        let pa = a.k[id]!, pb = b.k[id]!
        let ax = pa[3] - ca[0], ay = pa[4] - ca[1], bx = pb[3] - cb[0], by = pb[4] - cb[1]
        num += bx * ay - by * ax
        den += bx * ax + by * ay
    }
    let th = atan2(num, den), c = cos(th), sn = sin(th)
    // x_a = Rz(th) (x_b - cb) + ca
    func map(_ x: Double, _ y: Double, _ z: Double) -> [Double] {
        let dx = x - cb[0], dy = y - cb[1]
        return [c * dx - sn * dy + ca[0], sn * dx + c * dy + ca[1], z - cb[2] + ca[2]]
    }
    var w: [String: Double] = [:]
    func note(_ key: String, _ v: Double) { w[key + " (gauge removed)"] = max(w[key + " (gauge removed)"] ?? 0, v) }
    for id in ids {
        let pa = a.k[id]!, pb = b.k[id]!
        let q = map(pb[3], pb[4], pb[5])
        for j in 0..<3 { note("KF position", abs(pa[3 + j] - q[j])) }
        // rotation matrix (row-major, values 6...14): Rz(th) * R_b
        for col in 0..<3 {
            let r0 = pb[6 + col], r1 = pb[9 + col], r2 = pb[12 + col]
            let rot = [c * r0 - sn * r1, sn * r0 + c * r1, r2]
            for row in 0..<3 { note("KF rotation", abs(pa[6 + 3 * row + col] - rot[row])) }
        }
    }
    for (id, pa) in a.m {
        guard let pb = b.m[id] else { continue }
        let q = map(pb[2], pb[3], pb[4])
        for j in 0..<3 { note("map point", abs(pa[2 + j] - q[j])) }
    }
    return w
}

func compareInit(_ cpp: [String], _ mine: [String], _ cppP: [String], _ myP: [String], _ firstBad: Int, _ sensRuns: [[String]]) -> Never {
    func section(_ l: [String]) -> [String] {
        guard let i = l.firstIndex(where: { $0.hasPrefix("INIT ") }) else { return [] }
        return Array(l[i...]).filter { !$0.isEmpty }
    }
    let cs = section(cpp), ms = section(mine)
    if firstBad >= 0 { print("[replay] inertial-init: first differing pass \(firstBad) (before InitializeIMU)") }
    if cs.isEmpty || ms.isEmpty { print("[replay] inertial-init: InitializeIMU did not succeed (C++ \(!cs.isEmpty), Swift \(!ms.isEmpty))") }
    var (ok, worst, order) = initDiffs(cs, ms)
    ok = ok && firstBad < 0
    var tol: [String: Double] = ["scale (relative)": 1e-12, "Rwg": 1e-12, "bias g/a (InertialOptimization)": 1e-12,
                                 "KF position": 1e-5, "KF rotation": 1e-5, "KF velocity": 1e-5, "KF bias": 1e-6, "map point": 1e-5]
    var sensWorst: [String: Double] = [:]
    // The same values with the unobserved gauge (yaw, translation) removed (gaugeRemovedDiffs), with
    // the fixed tolerances unless the C++ one-ulp run moves more than that even without the gauge.
    let gauge = gaugeRemovedDiffs(cs, ms)
    for k in ["KF position", "KF rotation", "map point"].map({ $0 + " (gauge removed)" }) {
        if let v = gauge[k] { worst[k] = v; order.append(k) }
    }
    for k in ["KF position", "KF rotation", "map point"] { tol[k + " (gauge removed)"] = tol[k]! }
    // The C++ runs with one-ulp perturbations (LM_SENS, several): the largest change per value.
    for (i, sens) in sensRuns.enumerated() {
        let ss = section(sens)
        let r = initDiffs(cs, ss)
        if ss.isEmpty || !r.ok {
            print("[replay] inertial-init: one-ulp C++ run \(i + 1) \(ss.isEmpty ? "has no result (crashed or no init)" : "has other keyframes / map points"): not used")
            continue
        }
        for (k, v) in r.worst { sensWorst[k] = max(sensWorst[k] ?? 0, v) }
        for (k, v) in gaugeRemovedDiffs(cs, ss) { sensWorst[k] = max(sensWorst[k] ?? 0, v) }
    }
    for k in ["KF position", "KF rotation", "KF velocity", "KF bias", "map point",
              "KF position (gauge removed)", "KF rotation (gauge removed)", "map point (gauge removed)"] {
        if let v = sensWorst[k] { tol[k] = max(tol[k]!, 2 * v) }
    }
    for k in order {
        let pass = worst[k]! <= tol[k]!
        ok = ok && pass
        let sv = sensWorst[k].map { String(format: ", C++ one-ulp sensitivity %.3g", $0) } ?? ""
        print(String(format: "[replay]   inertial-init %@: max diff %.3g (tolerance %.2g%@) %@", k, worst[k]!, tol[k]!, sv, pass ? "ok" : "FAIL"))
    }
    let nk = ms.filter { $0.hasPrefix("IK ") }.count, nm = ms.filter { $0.hasPrefix("IM ") }.count
    if ok {
        print("[replay] inertial-init: \(myP.count) passes bit-identical, then InitializeIMU (\(cs.first ?? "")): \(nk) keyframes / \(nm) map points WITHIN TOLERANCE")
        exit(0)
    }
    print("[replay] inertial-init: FAILED")
    exit(1)
}

func replay(_ a: [String]) {
    if a.count < 7 { fail("usage: lm_check replay <voc> <settings.yaml> <data folder> <trajectory> <mode> <cpp.txt> <swift.txt> [full pass]") }
    let voc = a[0], yaml = a[1], root = a[2], traj = a[3], cppPath = a[5], outPath = a[6]
    let modeArg = a[4]
    // Kinds as in oracle.cpp: monocular recordings, stereo (pinhole rectified or two fisheye cameras),
    // RGB-D; "-inertial" adds the IMU, "-init" InitializeIMU.
    enum Kind { case mono, stereo, rgbd }
    var kind = Kind.mono
    if modeArg.hasPrefix("stereo") { kind = .stereo }
    else if modeArg == "rgbd" { kind = .rgbd }
    else if !["inertial", "mono", "inertial-init"].contains(modeArg) { fail("unknown mode \(modeArg)") }
    let initMode = modeArg.hasSuffix("-init"), inertial = modeArg.contains("inertial")
    let fullPass = a.count > 7 ? Int(a[7]) ?? -1 : -1
    let maxKFs = Int(ProcessInfo.processInfo.environment["LM_MAX_KFS"] ?? "") ?? 150

    var stamps: [Int64] = []
    var rgbFiles: [String] = [], depthFiles: [String] = [], rgbTimes: [Double] = []
    switch kind {
    case .mono:
        stamps = readText(root + "/timestamps.txt").split(whereSeparator: { $0 == "\n" || $0 == " " || $0 == "\r" || $0 == "\t" })
            .compactMap { Int64($0) }
    case .stereo:
        for line in readText(root + "/mav0/cam0/data.csv").split(whereSeparator: \.isNewline) {
            if line.first == "#" { continue }
            // atoll: the leading digits
            if let v = Int64(line.prefix(while: { $0.isNumber })) { stamps.append(v) }
        }
    case .rgbd:
        guard let assoc = ProcessInfo.processInfo.environment["LM_ASSOC"] else { fail("rgbd: set LM_ASSOC to the association file") }
        for line in readText(assoc).split(whereSeparator: \.isNewline) {
            if line.first == "#" { continue }
            let f = line.split(whereSeparator: { $0 == " " || $0 == "\t" || $0 == "\r" })
            if f.count < 4 { continue }
            rgbTimes.append(Double(f[0])!); rgbFiles.append(String(f[1])); depthFiles.append(String(f[3]))
        }
    }
    var imu: [IMU.Point] = []
    if kind != .rgbd {
        for line in readText(root + "/mav0/imu0/data.csv").split(whereSeparator: \.isNewline) {
            if line.first == "#" { continue }
            let v = numbers(line)
            if v.count < 7 { continue }
            imu.append(IMU.Point(Float(v[4]), Float(v[5]), Float(v[6]), Float(v[1]), Float(v[2]), Float(v[3]), v[0] * 1e-9))
        }
    }
    // Trajectory (see oracle.cpp): every 4th line a keyframe.
    struct Pose { var ns: Int64; var idx: Int; var t: Double; var v: [Double] }
    var poses: [Pose] = []
    var k = 0
    let tol: Int64 = kind == .stereo ? 1000 : 2
    for line in readText(traj).split(whereSeparator: \.isNewline) {
        if line.first == "#" { continue }
        let v = numbers(line)
        if v.count < 8 { continue }
        defer { k += 1 }
        if k % 4 != 0 { continue }
        if poses.count >= maxKFs { break }
        if kind == .rgbd {
            guard let best = rgbTimes.firstIndex(where: { abs($0 - v[0]) <= 5e-5 }) else { continue }
            poses.append(Pose(ns: 0, idx: best, t: rgbTimes[best], v: Array(v[1...7])))
        } else {
            let ns = Int64(v[0].rounded())   // llround
            guard let best = stamps.first(where: { abs($0 - ns) <= tol }) else { continue }
            poses.append(Pose(ns: best, idx: -1, t: Double(best) * 1e-9, v: Array(v[1...7])))
        }
    }

    let sensor: System.eSensor = kind == .mono ? (inertial ? .IMU_MONOCULAR : .MONOCULAR)
        : kind == .stereo ? (inertial ? .IMU_STEREO : .STEREO) : (inertial ? .IMU_RGBD : .RGBD)
    guard let sys = System(voc, yaml, sensor, false) else { fail("System failed") }
    let lm = sys.mpLocalMapper!, lc = sys.mpLoopCloser!
    lm.RequestFinish()
    lc.RequestFinish()
    let tr = sys.mpTracker!, atlas = sys.mpAtlas!
    var Tbc = Sophus.SE3f()
    if kind == .mono { Tbc = ORB_SLAM3.Settings(yaml, System.eSensor.IMU_MONOCULAR.rawValue).Tbc() }
    else if kind == .stereo { Tbc = ORB_SLAM3.Settings(yaml, System.eSensor.IMU_STEREO.rawValue).Tbc() }
    let twoCams = tr.mpCamera2 != nil
    let rectify = kind == .stereo && (sys.settings_?.needToRectify() ?? false)

    var out = "# replay \(modeArg) keyframes \(poses.count)\n"
    var prevF: Frame? = nil
    var frames: [Frame] = []   // the C++ keeps every Frame alive (mpPrevFrame is weak here)
    var lastKF: KeyFrame? = nil
    var lastT = 0.0
    var pass = 0
    var nStereoMPs = 0
    let search = ORBmatcher(0.8, true)
    let noCalib = IMU.Calib()

    func makeKF(_ p: Pose) -> KeyFrame {
        let t = p.t
        let F: Frame
        switch kind {
        case .mono:
            guard let im = readGray(root + "/mav0/cam0/data/\(p.ns).png") else { fail("cannot read image \(p.ns)") }
            F = inertial
                ? Frame(im, t, tr.mpORBextractorLeft!, sys.mpVocabulary!, tr.mpCamera!, tr.mDistCoef, tr.mbf, tr.mThDepth, prevF, tr.mpImuCalib!)
                : Frame(im, t, tr.mpORBextractorLeft!, sys.mpVocabulary!, tr.mpCamera!, tr.mDistCoef, tr.mbf, tr.mThDepth, nil, IMU.Calib())
        case .stereo:
            guard var imL = readGray(root + "/mav0/cam0/data/\(p.ns).png"),
                  var imR = readGray(root + "/mav0/cam1/data/\(p.ns).png") else { fail("cannot read images \(p.ns)") }
            if rectify { (imL, imR) = settingsRectifyStereo(imL, imR, sys.settings_!.rectification_!) }   // System::TrackStereo
            // Tracking::GrabImageStereo
            if !twoCams {
                F = Frame(imL, imR, t, tr.mpORBextractorLeft!, tr.mpORBextractorRight!, sys.mpVocabulary!, tr.mK_, tr.mDistCoef,
                          tr.mbf, tr.mThDepth, tr.mpCamera!, inertial ? prevF : nil, inertial ? tr.mpImuCalib! : noCalib)
            } else {
                F = Frame(imL, imR, t, tr.mpORBextractorLeft!, tr.mpORBextractorRight!, sys.mpVocabulary!, tr.mK_, tr.mDistCoef,
                          tr.mbf, tr.mThDepth, tr.mpCamera!, tr.mpCamera2!, tr.mTlr, inertial ? prevF : nil,
                          inertial ? tr.mpImuCalib! : noCalib)
                // (no padding of mvuRight / mvDepth / mvKeysRight here: the port reads -1 / 0 / the keypoint
                // i - NLeft past their ends, which the oracle's padding makes the C++ do; see oracle.cpp)
            }
        case .rgbd:
            guard let im = readGray(root + "/" + rgbFiles[p.idx]),
                  let (w, h, raw) = readDepth16(root + "/" + depthFiles[p.idx]) else { fail("cannot read \(rgbFiles[p.idx])") }
            // Tracking::GrabImageRGBD (a 16-bit image is always converted)
            let depth = FloatImage(width: w, height: h, pixels: trackingConvertDepth(raw, tr.mDepthMapFactor))
            F = Frame(im, depth, t, tr.mpORBextractorLeft!, sys.mpVocabulary!, tr.mK_, tr.mDistCoef, tr.mbf, tr.mThDepth,
                      tr.mpCamera!, nil, noCalib)
        }
        if let dump = ProcessInfo.processInfo.environment["LM_DUMP_FRAMES"] {
            // debugging aid (oracle.cpp writes the same)
            var d = String(format: "F %.9f N %d Nleft %d\n", t, F.N, F.Nleft)
            for i in 0..<F.N {
                let kp = (F.Nleft == -1 || i < F.Nleft) ? F.mvKeys[i] : F.mvKeysRight[i - F.Nleft]
                let ku = F.Nleft == -1 ? F.mvKeysUn[i] : kp
                d += "\(i) \(hf(kp.x)) \(hf(kp.y)) \(hf(ku.x)) \(hf(ku.y)) \(kp.octave) "
                d += (i < F.mvuRight.count ? hf(F.mvuRight[i]) : "00000000") + " " + (i < F.mvDepth.count ? hf(F.mvDepth[i]) : "00000000") + "\n"
            }
            if let h = FileHandle(forWritingAtPath: dump) { h.seekToEndOfFile(); h.write(d.data(using: .utf8)!); h.closeFile() }
            else { FileManager.default.createFile(atPath: dump, contents: d.data(using: .utf8)) }
        }
        let q = Quaternionf(w: Float(p.v[6]), x: Float(p.v[3]), y: Float(p.v[4]), z: Float(p.v[5]))
        let Tx = Sophus.SE3f(q, Vector3f(Float(p.v[0]), Float(p.v[1]), Float(p.v[2])))
        let Tcw = kind == .rgbd ? Tx.inverse() : (Tx * Tbc).inverse()
        F.SetPose(Tcw)
        let all = atlas.GetCurrentMap().GetAllMapPoints().sorted { $0.mnId < $1.mnId }
        var cand: [MapPoint?] = []
        for m in all {
            if m.isBad() { continue }
            if F.isInFrustum(m, 0.5) { m.IncreaseVisible(); cand.append(m) }
        }
        _ = search.SearchByProjection(F, cand, 3)
        for m in F.mvpMapPoints { if let m = m { m.IncreaseFound() } }
        if inertial, lastKF != nil {
            let pre = IMU.Preintegrated(IMU.Bias(), tr.mpImuCalib!)
            let win = imu.filter { $0.t > lastT && $0.t <= t }
            if win.count >= 2 {
                for i in 0..<(win.count - 1) {
                    pre.IntegrateNewMeasurement(win[i].a, win[i].w, Float(win[i + 1].t - win[i].t))
                }
            }
            F.mpImuPreintegrated = pre
        }
        let kf = KeyFrame(F, atlas.GetCurrentMap(), sys.mpKeyFrameDatabase)
        if let l = lastKF { kf.mPrevKF = l; l.mNextKF = kf }
        if kind != .mono {
            let map = atlas.GetCurrentMap()
            if lastKF == nil {
                // Tracking::StereoInitialization (see oracle.cpp)
                atlas.AddKeyFrame(kf)
                if !twoCams {
                    for i in 0..<F.N {
                        let z = F.mvDepth[i]
                        if z > 0 {
                            var x3D = Vector3f(repeating: 0)
                            _ = F.UnprojectStereo(i, &x3D)
                            let pNewMP = MapPoint(x3D, kf, map)
                            pNewMP.AddObservation(kf, i)
                            kf.AddMapPoint(pNewMP, i)
                            pNewMP.ComputeDistinctiveDescriptors()
                            pNewMP.UpdateNormalAndDepth()
                            atlas.AddMapPoint(pNewMP)
                            F.mvpMapPoints[i] = pNewMP
                            nStereoMPs += 1
                        }
                    }
                } else {
                    for i in 0..<F.Nleft {
                        let rightIndex = F.mvLeftToRightMatch[i]
                        if rightIndex != -1 {
                            let x3D = F.mvStereo3Dpoints[i]
                            let pNewMP = MapPoint(x3D, kf, map)
                            pNewMP.AddObservation(kf, i)
                            pNewMP.AddObservation(kf, rightIndex + F.Nleft)
                            kf.AddMapPoint(pNewMP, i)
                            kf.AddMapPoint(pNewMP, rightIndex + F.Nleft)
                            pNewMP.ComputeDistinctiveDescriptors()
                            pNewMP.UpdateNormalAndDepth()
                            atlas.AddMapPoint(pNewMP)
                            F.mvpMapPoints[i] = pNewMP
                            F.mvpMapPoints[rightIndex + F.Nleft] = pNewMP
                            nStereoMPs += 1
                        }
                    }
                }
            } else {
                // Tracking::CreateNewKeyFrame, stereo / RGB-D part (see oracle.cpp)
                F.UpdatePoseMatrices()
                let maxPoint = 100
                var vDepthIdx: [(Float, Int)] = []
                let N = (F.Nleft != -1) ? F.Nleft : F.N
                for i in 0..<N {
                    let z = F.mvDepth[i]
                    if z > 0 { vDepthIdx.append((z, i)) }
                }
                if !vDepthIdx.isEmpty {
                    vDepthIdx.sort { $0.0 != $1.0 ? $0.0 < $1.0 : $0.1 < $1.1 }   // std::sort of pair<float,int>
                    var nPoints = 0
                    for j in 0..<vDepthIdx.count {
                        let i = vDepthIdx[j].1
                        var bCreateNew = false
                        if let pMP = F.mvpMapPoints[i] {
                            if pMP.Observations() < 1 { bCreateNew = true; F.mvpMapPoints[i] = nil }
                        } else {
                            bCreateNew = true
                        }
                        if bCreateNew {
                            var x3D = Vector3f(repeating: 0)
                            if F.Nleft == -1 { _ = F.UnprojectStereo(i, &x3D) } else { x3D = F.UnprojectStereoFishEye(i) }
                            let pNewMP = MapPoint(x3D, kf, map)
                            pNewMP.AddObservation(kf, i)
                            if F.Nleft != -1 && F.mvLeftToRightMatch[i] >= 0 {
                                F.mvpMapPoints[F.Nleft + F.mvLeftToRightMatch[i]] = pNewMP
                                pNewMP.AddObservation(kf, F.Nleft + F.mvLeftToRightMatch[i])
                                kf.AddMapPoint(pNewMP, F.Nleft + F.mvLeftToRightMatch[i])
                            }
                            kf.AddMapPoint(pNewMP, i)
                            pNewMP.ComputeDistinctiveDescriptors()
                            pNewMP.UpdateNormalAndDepth()
                            atlas.AddMapPoint(pNewMP)
                            F.mvpMapPoints[i] = pNewMP
                            nPoints += 1
                            nStereoMPs += 1
                        } else {
                            nPoints += 1
                        }
                        if vDepthIdx[j].0 > tr.mThDepth && nPoints > maxPoint { break }
                    }
                }
            }
        }
        if lastKF == nil { atlas.GetCurrentMap().mvpKeyFrameOrigins.append(kf) }   // as CreateInitialMapMonocular / StereoInitialization
        lastKF = kf; lastT = t; prevF = F; frames.append(F)
        return kf
    }
    func runPass() {
        let savedInertial = lm.mbInertial, savedMonocular = lm.mbMonocular
        if kind == .mono && (pass < 2 || atlas.GetCurrentMap().MapPointsInMap() == 0) { lm.mbInertial = true; lm.mbMonocular = false }   // bootstrap, see oracle.cpp
        lm.ProcessNewKeyFrame()
        lm.MapPointCulling()
        lm.CreateNewMapPoints()
        lm.mbAbortBA.value = false
        if !lm.CheckNewKeyFrames() { lm.SearchInNeighbors() }
        if !lm.CheckNewKeyFrames() && !lm.stopRequested() { lm.KeyFrameCulling() }
        lm.mbInertial = savedInertial; lm.mbMonocular = savedMonocular
        let lines = stateLines(atlas, lm)
        var h: UInt64 = 1469598103934665603
        for l in lines { h = fnv(h, l) }
        out += "P \(pass) kf \(lm.mpCurrentKeyFrame!.mnId) lines \(lines.count) digest \(String(format: "%016llx", h))\n"
        if pass == fullPass { for l in lines { out += l + "\n" } }
        pass += 1
    }

    // inertial-init: InitializeIMU(1e2, 1e10, true) after every pass until the map is IMU-initialised
    // (see oracle.cpp); then the state with decimal numbers, and the replay ends.
    var initDone = false
    func g(_ x: Double) -> String { String(format: "%.17g", x) }
    func f9(_ x: Float) -> String { String(format: "%.9g", Double(x)) }
    func tryInit() {
        if !initMode || initDone || atlas.isImuInitialized() { return }
        for f in [tr.mCurrentFrame, tr.mLastFrame] { f.mpLastKeyFrame = nil; f.mpImuPreintegrated = nil }   // see oracle.cpp
        tr.mCurrentFrame.setIntegrated()
        if lm.mbMonocular { lm.InitializeIMU(1e2, 1e10, true) } else { lm.InitializeIMU(1e2, 1e5, true) }   // as Run
        if !atlas.isImuInitialized() { return }
        initDone = true
        out += "INIT pass \(pass - 1) kf \(lm.mpCurrentKeyFrame!.mnId)\n"
        var s = "S \(g(lm.mScale))"
        for r in 0..<3 { for c in 0..<3 { s += " " + g(lm.mRwg[r: r, c: c]) } }
        for r in 0..<3 { s += " " + g(lm.mbg[r]) }
        for r in 0..<3 { s += " " + g(lm.mba[r]) }
        out += s + "\n"
        for k in atlas.GetCurrentMap().GetAllKeyFrames().sorted(by: { $0.mnId < $1.mnId }) {
            let T = k.GetPoseInverse()
            let t = T.translation(), v = k.GetVelocity(), R = T.rotationMatrix(), b = k.GetImuBias()
            var l = "IK \(k.mnId) \(k.isBad() ? 1 : 0) \(k.bImu ? 1 : 0)"
            for r in 0..<3 { l += " " + f9(t[r]) }
            for r in 0..<3 { for c in 0..<3 { l += " " + f9(R[r: r, c: c]) } }
            for r in 0..<3 { l += " " + f9(v[r]) }
            for x in [b.bax, b.bay, b.baz, b.bwx, b.bwy, b.bwz] { l += " " + f9(x) }
            out += l + "\n"
        }
        for m in atlas.GetCurrentMap().GetAllMapPoints().sorted(by: { $0.mnId < $1.mnId }) {
            let X = m.GetWorldPos()
            out += "IM \(m.mnId) \(m.isBad() ? 1 : 0) \(f9(X.x)) \(f9(X.y)) \(f9(X.z))\n"
        }
    }

    var j = 0
    while j < poses.count && !initDone {
        let two = (j == 0) || (j % 10 == 5)
        if two && j + 1 < poses.count {
            let a = makeKF(poses[j])
            let b = makeKF(poses[j + 1])
            lm.InsertKeyFrame(a); lm.InsertKeyFrame(b)
            runPass(); tryInit(); if !initDone { runPass(); tryInit() }
            j += 2
        } else {
            lm.InsertKeyFrame(makeKF(poses[j]))
            runPass(); tryInit()
            j += 1
        }
    }
    let lines = stateLines(atlas, lm)
    if !initMode {
        out += "FINAL \(lines.count)\n"
        for l in lines { out += l + "\n" }
    }
    FileManager.default.createFile(atPath: outPath, contents: out.data(using: .utf8))

    // Compare with the C++.
    let mode = a[4]
    print("[replay] \(mode): \(nStereoMPs) stereo / depth map points made by the replay\(twoCams ? " (two cameras)" : "")")
    let cpp = readText(cppPath).split(separator: "\n", omittingEmptySubsequences: false).map(String.init)
    let mine = out.split(separator: "\n", omittingEmptySubsequences: false).map(String.init)
    let cppP = cpp.filter { $0.hasPrefix("P ") }, myP = mine.filter { $0.hasPrefix("P ") }
    var firstBad = -1
    for i in 0..<min(cppP.count, myP.count) where cppP[i] != myP[i] { firstBad = i; break }
    if firstBad < 0 && cppP.count != myP.count { firstBad = min(cppP.count, myP.count) }
    func finalPart(_ l: [String]) -> [String] {
        guard let i = l.firstIndex(where: { $0.hasPrefix("FINAL ") }) else { return [] }
        return Array(l[i...]).filter { !$0.isEmpty }
    }
    if initMode {
        // LM_SENS: the C++ outputs of the same replay with one-ulp perturbations before InitializeIMU
        // (oracle LM_PERTURB=1 / every<k>), colon-separated
        let sens = (ProcessInfo.processInfo.environment["LM_SENS"] ?? "").split(separator: ":").map {
            readText(String($0)).split(separator: "\n", omittingEmptySubsequences: false).map(String.init) }
        compareInit(cpp, mine, cppP, myP, firstBad, sens)
    }
    let cf = finalPart(cpp), mf = finalPart(mine)
    var finalDiff = abs(cf.count - mf.count)
    for i in 0..<min(cf.count, mf.count) where cf[i] != mf[i] { finalDiff += 1 }
    let nK = mf.filter { $0.hasPrefix("K ") }.count, nM = mf.filter { $0.hasPrefix("M ") }.count
    if firstBad < 0 && finalDiff == 0 && !cppP.isEmpty {
        print("[replay] \(mode): \(myP.count) passes, final state \(nK) keyframes / \(nM) map points: IDENTICAL (all digests and \(cf.count) final lines)")
        exit(0)
    }
    print("[replay] \(mode): passes \(myP.count) (C++ \(cppP.count)), \(finalDiff) of \(cf.count) final lines differ")
    if firstBad >= 0 {
        print("[replay] first differing pass \(firstBad)")
        print("[replay]   C++  : \(firstBad < cppP.count ? cppP[firstBad] : "-")")
        print("[replay]   Swift: \(firstBad < myP.count ? myP[firstBad] : "-")")
    }
    exit(1)
}

// MARK: - run (oss_run + LocalMapping log)

func run(_ a: [String]) {
    if a.count < 4 { fail("usage: lm_check run <voc> <settings.yaml> <euroc folder> <name> [mono] [seq]") }
    let vocPath = a[0], settingsPath = a[1], root = a[2], name = a[3]
    let mono = a.dropFirst(4).contains("mono")
    let seq = a.dropFirst(4).contains("seq")
    let stamps: [Int64] = readText(root + "/timestamps.txt").split(whereSeparator: { $0 == "\n" || $0 == " " || $0 == "\r" || $0 == "\t" })
        .compactMap { Int64($0) }
    var imu: [[Double]] = []
    for line in readText(root + "/mav0/imu0/data.csv").split(separator: "\n", omittingEmptySubsequences: true) {
        if line.first == "#" { continue }
        let v = numbers(line)
        if v.count < 7 { continue }
        imu.append([v[0] * 1e-9, v[4], v[5], v[6], v[1], v[2], v[3]])
    }
    if stamps.isEmpty || imu.isEmpty { fail("no frames or no IMU in \(root)") }
    // OSS_OPTIONS: options of OrbSlamOptions, as scripts/oss_run (e.g. registerTimes).
    var options = OrbSlamOptions()
    if let list = ProcessInfo.processInfo.environment["OSS_OPTIONS"] {
        let unknown = options.apply(list)
        if !unknown.isEmpty { fail("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))") }
    }
    guard let slam = System(vocPath, settingsPath, mono ? .MONOCULAR : .IMU_MONOCULAR, false, options: options) else {
        fail("vocabulary or settings not readable")
    }
    if slam.GetImageScale() != 1 { fail("image resizing is not supported by the port") }
    // "seq": the mapper runs right after every frame (System.mMapperLatencyFrames = 0), the model of
    // "oracle run ... seq"; default: the System's own mapper latency (compared with the paced C++).
    if seq { slam.mMapperLatencyFrames = 0 }

    var next = 0
    while next < imu.count && imu[next][0] <= Double(stamps[0]) * 1e-9 { next += 1 }
    if next > 0 { next -= 1 }
    var located = 0
    var held: [IMU.Point] = []
    var started = false
    var state = -1
    let t0 = Double(stamps[0]) * 1e-9
    var lastMap: Map? = nil
    var seen = (kf: false, imu: false, ba1: false, ba2: false)
    for k in 0..<stamps.count {
        guard let im = readGray(root + "/mav0/cam0/data/\(stamps[k]).png") else { fail("cannot read image \(stamps[k])") }
        let t = Double(stamps[k]) * 1e-9
        var samples: [IMU.Point] = []
        if k > 0 {
            while next < imu.count && imu[next][0] <= t {
                let s = imu[next]
                samples.append(IMU.Point(Float(s[1]), Float(s[2]), Float(s[3]), Float(s[4]), Float(s[5]), Float(s[6]), s[0]))
                next += 1
            }
        }
        var skip = false
        if !mono {
            held.append(contentsOf: samples)
            if started && held.count < 2 {
                skip = true
            } else {
                samples = held
                held.removeAll()
                started = true
            }
        } else {
            samples = []
        }
        if !skip {
            _ = slam.TrackMonocular(im, t, samples)
            state = slam.GetTrackingState()
        }
        if state == Tracking.eTrackingState.OK.rawValue { located += 1 }
        // LocalMapping state after this frame's sequential mapping pass.
        let map = slam.GetAtlas()!.GetCurrentMap()
        let rel = String(format: "%.4f", t - t0)
        if lastMap !== map {
            if lastMap != nil { print("[lm] RESET \(rel)") }
            lastMap = map
            seen = (false, false, false, false)
        }
        if !seen.kf && map.KeyFramesInMap() > 0 { seen.kf = true; print("[lm] MAPINIT \(rel)") }
        if !seen.imu && map.isImuInitialized() { seen.imu = true; print("[lm] IMUINIT \(rel)") }
        if !seen.ba1 && map.GetIniertialBA1() { seen.ba1 = true; print("[lm] VIBA1 \(rel)") }
        if !seen.ba2 && map.GetIniertialBA2() { seen.ba2 = true; print("[lm] VIBA2 \(rel)") }
        let lm = slam.mpLocalMapper!
        print("F \(rel) \(lm.AcceptKeyFrames() ? 1 : 0) \(lm.KeyframesInQueue()) \(map.KeyFramesInMap()) \(map.isImuInitialized() ? 1 : 0) \(map.GetIniertialBA1() ? 1 : 0) \(map.GetIniertialBA2() ? 1 : 0) \(String(format: "%.4f %.4f", lm.mTinit, lm.GetCurrKFTime() - t0)) \(slam.mpTracker!.mnMatchesInliers) \(map.MapPointsInMap())")
    }
    let atlas = slam.GetAtlas()!
    let maps = atlas.CountMaps()
    let keyframes = atlas.KeyFramesInMap()
    slam.Shutdown()
    _ = slam.WaitForThreads(5)
    var most = 0
    for map in atlas.GetAllMaps() { most = max(most, map.GetAllKeyFrames().count) }
    if most > 0 {
        slam.SaveTrajectoryEuRoC("f_\(name).txt")
        slam.SaveKeyFrameTrajectoryEuRoC("kf_\(name).txt")
    }
    print("\nframes \(stamps.count), located \(located), maps \(maps), keyframes \(keyframes)")
    if options.registerTimes {
        // E10: LocalMapping's REGISTER_TIMES vectors (see the README, part "timing")
        let lm = slam.mpLocalMapper!
        func st(_ v: [Double]) -> String { String(format: "%d (sum %.1f ms, min %.3f)", v.count, v.reduce(0, +), v.min() ?? 0) }
        print("[timing] KFInsert \(st(lm.vdKFInsert_ms)) MPCulling \(st(lm.vdMPCulling_ms)) MPCreation \(st(lm.vdMPCreation_ms))")
        print("[timing] LBA \(st(lm.vdLBA_ms)) exec \(lm.nLBA_exec) abort \(lm.nLBA_abort) edges \(lm.vnLBA_edges.count) KFopt \(lm.vnLBA_KFopt.count) KFfixed \(lm.vnLBA_KFfixed.count) MPs \(lm.vnLBA_MPs.count)")
        print("[timing] KFCulling \(st(lm.vdKFCulling_ms)) LMTotal \(st(lm.vdLMTotal_ms)) LBASync \(lm.vdLBASync_ms.count) KFCullingSync \(lm.vdKFCullingSync_ms.count)")
        let parts = lm.vdKFInsert_ms.reduce(0, +) + lm.vdMPCulling_ms.reduce(0, +) + lm.vdMPCreation_ms.reduce(0, +) + lm.vdLBA_ms.reduce(0, +) + lm.vdKFCulling_ms.reduce(0, +)
        print(String(format: "[timing] sum of the parts %.1f ms, sum of LMTotal %.1f ms", parts, lm.vdLMTotal_ms.reduce(0, +)))
    }
    slam.Release()
}

// MARK: - compare

/// t[ns] -> position, from an EuRoC trajectory file (f_ / kf_).
func readTrajectory(_ path: String) -> [(Int64, SIMD3<Double>)] {
    guard let s = try? String(contentsOfFile: path, encoding: .utf8) else { return [] }
    var out: [(Int64, SIMD3<Double>)] = []
    for line in s.split(separator: "\n") {
        let v = numbers(line)
        if v.count < 8 { continue }
        out.append((Int64(v[0].rounded()), SIMD3(v[1], v[2], v[3])))
    }
    return out
}

/// Umeyama alignment of B onto A (Sim(3) if withScale, else SE(3)), RMSE of the residuals.
func alignedRMSE(_ A: [SIMD3<Double>], _ B: [SIMD3<Double>], _ withScale: Bool) -> Double {
    let n = Double(A.count)
    if A.count < 3 { return .nan }
    let ma = A.reduce(SIMD3<Double>(repeating: 0), +) / n, mb = B.reduce(SIMD3<Double>(repeating: 0), +) / n
    var S = [Double](repeating: 0, count: 9)   // row-major cov = 1/n sum (a - ma)(b - mb)^T
    var varB = 0.0
    for i in 0..<A.count {
        let a = A[i] - ma, b = B[i] - mb
        for r in 0..<3 { for c in 0..<3 { S[r * 3 + c] += a[r] * b[c] / n } }
        varB += (b * b).sum() / n
    }
    // SVD of the 3x3 covariance (LAPACK dgesvd, column-major input).
    var m = [S[0], S[3], S[6], S[1], S[4], S[7], S[2], S[5], S[8]]
    var sv = [Double](repeating: 0, count: 3), U = [Double](repeating: 0, count: 9), VT = [Double](repeating: 0, count: 9)
    var jobu: Int8 = 65, jobvt: Int8 = 65   // "A"
    var n3: __CLPK_integer = 3, n3b: __CLPK_integer = 3, lda: __CLPK_integer = 3, ldu: __CLPK_integer = 3, ldvt: __CLPK_integer = 3, info: __CLPK_integer = 0
    var lwork: __CLPK_integer = 64
    var work = [Double](repeating: 0, count: 64)
    dgesvd_(&jobu, &jobvt, &n3, &n3b, &m, &lda, &sv, &U, &ldu, &VT, &ldvt, &work, &lwork, &info)
    func u(_ r: Int, _ c: Int) -> Double { U[c * 3 + r] }
    func vt(_ r: Int, _ c: Int) -> Double { VT[c * 3 + r] }
    // det(U V^T) sign
    var R = [Double](repeating: 0, count: 9)
    var det = 0.0
    do {
        var M = [Double](repeating: 0, count: 9)
        for r in 0..<3 { for c in 0..<3 { var s = 0.0; for k in 0..<3 { s += u(r, k) * vt(k, c) }; M[r * 3 + c] = s } }
        det = M[0] * (M[4] * M[8] - M[5] * M[7]) - M[1] * (M[3] * M[8] - M[5] * M[6]) + M[2] * (M[3] * M[7] - M[4] * M[6])
    }
    let d: [Double] = [1, 1, det < 0 ? -1 : 1]
    for r in 0..<3 { for c in 0..<3 { var s = 0.0; for k in 0..<3 { s += u(r, k) * d[k] * vt(k, c) }; R[r * 3 + c] = s } }
    let scale = withScale ? (sv[0] * d[0] + sv[1] * d[1] + sv[2] * d[2]) / varB : 1.0
    var sum = 0.0
    for i in 0..<A.count {
        let b = B[i] - mb
        let rb = SIMD3(R[0] * b.x + R[1] * b.y + R[2] * b.z, R[3] * b.x + R[4] * b.y + R[5] * b.z, R[6] * b.x + R[7] * b.y + R[8] * b.z)
        let e = (A[i] - ma) - scale * rb
        sum += (e * e).sum()
    }
    return (sum / n).squareRoot()
}

/// ATE of the keyframes of run B against the frames of run A (same timestamps).
func ate(_ dirA: String, _ dirB: String, _ withScale: Bool) -> (Double, Int) {
    let fa = readTrajectory(dirA + "/f_run.txt"), kb = readTrajectory(dirB + "/kf_run.txt")
    var byT: [Int64: SIMD3<Double>] = [:]
    for (t, p) in fa { byT[t] = p }
    var A: [SIMD3<Double>] = [], B: [SIMD3<Double>] = []
    for (t, p) in kb {   // the kf_ file order (time order): no hashed-container iteration
        if let q = byT[t] ?? byT[t - 1] ?? byT[t + 1] { A.append(q); B.append(p) }
    }
    return (alignedRMSE(A, B, withScale), A.count)
}

struct RunInfo {
    var kfs = 0; var maps = -1; var dir = ""
    /// recording time of IMUINIT / VIBA1 / VIBA2 in the final map (after the last RESET); nil if never
    var imuInit: Double? = nil; var viba1: Double? = nil; var viba2: Double? = nil
    var timed = false   // the log has the per-frame "F" lines (cppi, cppseq, swift)
}

/// The kf_ file and the log of a run: mono_inertial (cpp<i>: every line prefixed by its wall-clock time,
/// see e2e.sh), "oracle run" (cppi<i>, cppseq<i>) or "lm_check run" (swift<i>). The last three have the
/// per-frame "F" lines; the IMU initialisation times are taken from them: the frame after which
/// Map::isImuInitialized / GetIniertialBA1 / GetIniertialBA2 of the current map became true, cleared
/// again when the map is reset (its keyframe count drops to 0 or the flags go back to false), so they
/// belong to the final map.
func runInfo(_ dir: String) -> RunInfo {
    var r = RunInfo(); r.dir = dir
    r.kfs = readTrajectory(dir + "/kf_run.txt").count
    let log = (try? String(contentsOfFile: dir + "/log.txt", encoding: .utf8)) ?? ""
    var prev = [0, 0, 0]
    for raw in log.split(separator: "\n") {
        var line = raw
        // a time-stamped mono_inertial line: drop the stamp
        if line.first?.isNumber ?? false, let sp = line.firstIndex(of: " "), Double(line[..<sp]) != nil {
            line = line[line.index(after: sp)...]
        }
        let p = line.split(separator: " ")
        if p.count >= 10 && p[0] == "F", let t = Double(p[1]), let kfs = Int(p[4]) {
            r.timed = true
            let flags = [Int(p[5]) ?? 0, Int(p[6]) ?? 0, Int(p[7]) ?? 0]
            if kfs == 0 || flags[0] < prev[0] { r.imuInit = nil; r.viba1 = nil; r.viba2 = nil }
            if flags[0] == 1 && prev[0] == 0 { r.imuInit = t }
            if flags[1] == 1 && prev[1] == 0 { r.viba1 = t }
            if flags[2] == 1 && prev[2] == 0 { r.viba2 = t }
            prev = kfs == 0 ? [0, 0, 0] : flags
        }
        if line.hasPrefix("frames "), let m = line.range(of: "maps ") {
            r.maps = Int(line[m.upperBound...].prefix { $0.isNumber }) ?? -1
        }
    }
    return r
}

func median(_ v: [Double]) -> Double {
    let s = v.filter { !$0.isNaN }.sorted()
    if s.isEmpty { return .nan }
    return s.count % 2 == 1 ? s[s.count / 2] : 0.5 * (s[s.count / 2 - 1] + s[s.count / 2])
}

func compare(_ a: [String]) {
    if a.count < 3 { fail("usage: lm_check compare <code/runs> <e2e folder> <recordings...>") }
    let e2e = a[1]
    var allOK = true
    func fmt(_ x: Double?) -> String { x.map { String(format: "%.2f", $0) } ?? "-" }
    func list(_ R: [RunInfo], _ f: (RunInfo) -> String) -> String { R.isEmpty ? "-" : R.map(f).joined(separator: " ") }
    let fm = FileManager.default
    func kind(_ r: RunInfo) -> String { String((r.dir as NSString).lastPathComponent.prefix { !$0.isNumber }) }
    for rec in a[2...] {
        for mode in ["inertial", "mono"] {
            let base = "\(e2e)/\(rec)/\(mode)"
            guard let names = try? fm.contentsOfDirectory(atPath: base) else { print("\(rec) \(mode): no runs"); allOK = false; continue }
            // only finished runs: C++ ones have e2e.sh's "done" file, Swift ones their "frames" line
            let runs = names.sorted().map { "\(base)/\($0)" }.filter {
                let n = ($0 as NSString).lastPathComponent
                if n.hasPrefix("cpp") { return fm.fileExists(atPath: $0 + "/done") }
                if n.hasPrefix("swift") { return ((try? String(contentsOfFile: $0 + "/log.txt", encoding: .utf8)) ?? "").contains("\nframes ") }
                return false
            }.map(runInfo)
            let C = runs.filter { kind($0).hasPrefix("cpp") }
            let sim3 = mode == "mono"
            // C++ run-to-run ATE over all C++ runs (all kinds)
            var cc: [Double] = []
            for i in 0..<C.count { for j in 0..<C.count where i != j { cc.append(ate(C[i].dir, C[j].dir, sim3).0) } }
            let spread = median(cc)
            // the two pairings: the port's sequential schedule (latency 0) against the C++ with the
            // tracking waiting for an idle mapper, and the port's default schedule against the paced C++
            let pairings: [(String, [RunInfo], [RunInfo], String)] = [
                ("sequential", runs.filter { kind($0) == "swiftseq" }, runs.filter { kind($0) == "cppseq" }, "C++ seq"),
                ("default", runs.filter { kind($0) == "swift" }, runs.filter { kind($0) == "cpp" || kind($0) == "cppi" }, "C++ paced"),
            ]
            for (label, S, Ref, refName) in pairings {
                let T = Ref.filter { $0.timed }
                if Ref.count < 2 || S.isEmpty || (mode == "inertial" && T.count < 2) {
                    print("\(rec) \(mode) [\(label)]: too few runs (swift \(S.count), \(refName) \(Ref.count), with F lines \(T.count))")
                    allOK = false; continue
                }
                var ok = true
                var notes: [String] = []
                // keyframes
                let kmin = Ref.map { $0.kfs }.min()!, kmax = Ref.map { $0.kfs }.max()!
                let kfOK = Double(S[0].kfs) >= 0.85 * Double(kmin) && Double(S[0].kfs) <= 1.15 * Double(kmax)
                if !kfOK { ok = false; notes.append("keyframes") }
                // maps
                let mmin = Ref.map { $0.maps }.min()!, mmax = Ref.map { $0.maps }.max()!
                let mapOK = S[0].maps >= mmin && S[0].maps <= mmax
                if !mapOK { ok = false; notes.append("maps") }
                // IMU initialisation times (final map)
                func timeOK(_ sw: Double?, _ cpp: [Double?]) -> Bool {
                    let have = cpp.compactMap { $0 }
                    guard let s = sw else { return have.count < cpp.count }   // a C++ run without it
                    if have.isEmpty { return false }
                    return s >= have.min()! - 0.2 && s <= have.max()! + 0.2
                }
                var tOK = [true, true, true]
                let names3 = ["IMUINIT", "VIBA1", "VIBA2"]
                if mode == "inertial" {
                    tOK[0] = timeOK(S[0].imuInit, T.map { $0.imuInit })
                    tOK[1] = timeOK(S[0].viba1, T.map { $0.viba1 })
                    tOK[2] = timeOK(S[0].viba2, T.map { $0.viba2 })
                    for i in 0..<3 where !tOK[i] { ok = false; notes.append(names3[i]) }
                }
                // ATE against every C++ run
                var sc: [Double] = []
                var nAssoc = 0
                for i in 0..<C.count { let r = ate(C[i].dir, S[0].dir, sim3); sc.append(r.0); nAssoc = max(nAssoc, r.1) }
                let mine = median(sc)
                let ateOK = !mine.isNaN && mine <= 2 * spread
                if !ateOK { ok = false; notes.append("ATE") }
                // determinism
                var det = "-"
                if S.count >= 2 {
                    let same = ["f_run.txt", "kf_run.txt"].allSatisfy {
                        (try? Data(contentsOf: URL(fileURLWithPath: "\(S[0].dir)/\($0)"))) == (try? Data(contentsOf: URL(fileURLWithPath: "\(S[1].dir)/\($0)")))
                    }
                    det = same ? "identical" : "DIFFERENT"
                    if !same { ok = false; notes.append("determinism") }
                }
                print("\(rec) \(mode) [\(label)]: KFs swift \(S[0].kfs), \(refName) \(list(Ref) { String($0.kfs) }) \(kfOK ? "ok" : "FAIL")"
                      + " | maps swift \(S[0].maps), \(refName) \(mmin)..\(mmax) \(mapOK ? "ok" : "FAIL")")
                if mode == "inertial" {
                    print("    IMUINIT swift \(fmt(S[0].imuInit)), \(refName) \(list(T) { fmt($0.imuInit) }) \(tOK[0] ? "ok" : "FAIL")"
                          + " | VIBA1 swift \(fmt(S[0].viba1)), \(refName) \(list(T) { fmt($0.viba1) }) \(tOK[1] ? "ok" : "FAIL")"
                          + " | VIBA2 swift \(fmt(S[0].viba2)), \(refName) \(list(T) { fmt($0.viba2) }) \(tOK[2] ? "ok" : "FAIL")")
                }
                print(String(format: "    ATE kf_ (%@, %d keyframes): swift-vs-C++ median %.4f over %d C++ runs, C++-vs-C++ median %.4f (max %.4f) %@ | Swift runs %@",
                             sim3 ? "Sim3" : "SE3", nAssoc, mine, sc.count, spread, cc.max() ?? .nan, ateOK ? "ok" : "FAIL", det)
                      + (ok ? "" : "   -> FAILED: " + notes.joined(separator: ", ")))
                allOK = allOK && ok
            }
        }
    }
    print(allOK ? "LOCAL-MAPPING E2E CHECK PASSED" : "LOCAL-MAPPING E2E CHECK FAILED")
    exit(allOK ? 0 : 1)
}

// MARK: - stop (stop / release / finish handshakes, see oracle.cpp stopMain)

func stopTest(_ a: [String]) {
    if a.count < 5 { fail("usage: lm_check stop <voc> <settings.yaml> <image.png> <cpp.txt> <swift.txt> [threads]") }
    let threads = a.count > 5 && a[5] == "threads"
    var opts = OrbSlamOptions()
    opts.threads = threads
    guard let sys = System(a[0], a[1], .MONOCULAR, false, options: opts) else { fail("System failed") }
    let lm = sys.mpLocalMapper!, tr = sys.mpTracker!, atlas = sys.mpAtlas!
    guard let im = readGray(a[2]) else { fail("cannot read \(a[2])") }
    var keep: [Frame] = []
    func makeKF(_ t: Double) -> KeyFrame {
        let F = Frame(im, t, tr.mpORBextractorLeft!, sys.mpVocabulary!, tr.mpCamera!, tr.mDistCoef, tr.mbf, tr.mThDepth, nil, IMU.Calib())
        F.SetPose(Sophus.SE3f())
        keep.append(F)
        return KeyFrame(F, atlas.GetCurrentMap(), sys.mpKeyFrameDatabase)
    }
    // threads: LocalMapping::Run on its own thread (RunThread), as the C++ System starts it.
    var thread: CppThread? = nil
    if threads { thread = CppThread(name: "LocalMapping") { lm.RunThread() } }
    // The mapper has its turn: threads mode polls as oracle.cpp; sequentially Run() is the turn the
    // System gives the mapper after a frame.
    func settle(_ done: () -> Bool) {
        if threads {
            let start = Date()
            while !done() && Date().timeIntervalSince(start) < 2.0 { usleep(1000) }
            usleep(30000)
        } else {
            lm.Run()
        }
    }
    var out = ""
    func obs(_ step: String, _ ret: Int) {
        out += "\(step) stopped \(lm.isStopped() ? 1 : 0) req \(lm.stopRequested() ? 1 : 0) fin \(lm.isFinished() ? 1 : 0) queue \(lm.KeyframesInQueue()) kfs \(atlas.KeyFramesInMap())"
        if ret >= 0 { out += " ret \(ret)" }
        out += "\n"
    }
    settle { !lm.isFinished() }
    obs("S0 start", -1)
    lm.RequestStop()
    settle { lm.isStopped() }
    obs("S1 RequestStop", -1)
    var r = lm.SetNotStop(true)
    obs("S2 SetNotStop(true) while stopped", r ? 1 : 0)
    lm.InsertKeyFrame(makeKF(1.0))
    settle { false }
    obs("S3 InsertKeyFrame while stopped", -1)
    lm.Release()
    settle { !lm.isStopped() }
    obs("S4 Release", -1)
    r = lm.SetNotStop(true)
    obs("S5 SetNotStop(true)", r ? 1 : 0)
    lm.RequestStop()
    settle { false }
    obs("S6 RequestStop with NotStop", -1)
    lm.InsertKeyFrame(makeKF(2.0))
    r = lm.SetNotStop(false)
    settle { lm.isStopped() }
    obs("S7 InsertKeyFrame, SetNotStop(false)", r ? 1 : 0)
    lm.Release()
    settle { !lm.isStopped() }
    obs("S8 Release", -1)
    // Keyframes queued when the stop is requested (oracle.cpp). Sequential: the first one is taken by
    // RunHead(2) (System's mapper latency model: the pass started, the mapper busy), the second waits
    // in the queue; RequestStop must finish both before the mapper stops.
    lm.InsertKeyFrame(makeKF(3.0))
    if !threads { lm.RunHead(2) }
    lm.InsertKeyFrame(makeKF(4.0))
    lm.RequestStop()
    settle { lm.isStopped() }
    obs("S8a InsertKeyFrame x2, RequestStop", -1)
    lm.Release()
    settle { !lm.isStopped() }
    obs("S8b Release", -1)
    lm.RequestStop()
    settle { lm.isStopped() }
    obs("S9 RequestStop", -1)
    lm.RequestFinish()
    settle { lm.isFinished() }
    obs("S10 RequestFinish while stopped", -1)
    lm.Release()
    settle { false }
    obs("S11 Release after finish", -1)
    thread?.join()
    FileManager.default.createFile(atPath: a[4], contents: out.data(using: .utf8))
    let cpp = readText(a[3]).split(separator: "\n").map(String.init)
    let mine = out.split(separator: "\n").map(String.init)
    var bad = cpp.count != mine.count
    for i in 0..<min(cpp.count, mine.count) where cpp[i] != mine[i] {
        bad = true
        print("[stop]   C++  : \(cpp[i])\n[stop]   Swift: \(mine[i])")
    }
    let name = threads ? "threads (RunThread)" : "sequential"
    if bad { print("[stop] \(name): FAILED"); exit(1) }
    print("[stop] \(name): \(mine.count) steps IDENTICAL to the threaded C++")
    exit(0)
}

let args = CommandLine.arguments
if args.count < 2 { fail("usage: lm_check replay|run|compare ...") }
switch args[1] {
case "replay": replay(Array(args.dropFirst(2)))
case "stop": stopTest(Array(args.dropFirst(2)))
case "run": run(Array(args.dropFirst(2)))
case "compare": compare(Array(args.dropFirst(2)))
default: fail("unknown subcommand \(args[1])")
}
