//
//  main.swift (scripts/settings_stereo_check)
//  phonevio: verification of SettingsStereo.swift and CVStereoRectify.swift (OrbSlamSwift)
//  against the original ORB-SLAM3 Settings and OpenCV 4.10 (the C++ side is oracle.cpp).
//
//  check_swift <oracle> <workdir> <ORB_SLAM3 Examples dir> <EuRoC dir> [frames [random]]
//    Runs the oracle for every case, writes the same records from the Swift port and compares
//    them bit for bit:
//    1. (none here: the class ORB_SLAM3.Settings is checked by scripts/oss_check/cameras-settings.)
//    2. Random cv::Rodrigues, cv::undistortPoints (R, P), cv::stereoRectify + initUndistortRectifyMap
//       and cv::remap cases (count: random, default 200 each).
//    2b. Targeted edge cases (oracle edge) for branches the random cases miss.
//    3. EuRoC MH_01_easy and V1_01_easy: the first <frames> (default 100) stereo pairs remapped with
//       the maps of Examples/Stereo/EuRoC.yaml (read by ORB_SLAM3.Settings), every pixel.
//    Exit 0 only if everything is identical. The case files in <workdir> are deleted at the end.
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import CoreGraphics
import ImageIO

// MARK: - small tools

func fail(_ message: String) -> Never {
    FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
    exit(2)
}

/// Runs a program; returns its exit status (a signal counts as 128 + signal).
@discardableResult
func run(_ exe: String, _ args: [String], quiet: Bool = true) -> Int32 {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: exe)
    p.arguments = args
    if quiet {
        p.standardOutput = FileHandle.nullDevice
        p.standardError = FileHandle.nullDevice
    }
    do { try p.run() } catch { fail("cannot run \(exe): \(error)") }
    p.waitUntilExit()
    return p.terminationReason == .uncaughtSignal ? 128 + p.terminationStatus : p.terminationStatus
}

/// Runs body with stdout and stderr sent to /dev/null (the C++ and the port print while loading).
func silenced<T>(_ body: () -> T) -> T {
    fflush(stdout); fflush(stderr)
    let o = dup(1), e = dup(2)
    let null = open("/dev/null", O_WRONLY)
    dup2(null, 1); dup2(null, 2)
    let r = body()
    fflush(stdout); fflush(stderr)
    dup2(o, 1); dup2(e, 2)
    close(null); close(o); close(e)
    return r
}

func hexF(_ v: Float) -> String { String(format: "%08x", v.bitPattern) }
func hexD(_ v: Double) -> String { String(format: "%016llx", v.bitPattern) }

/// Writes records in oracle.cpp's format.
final class Writer {
    var lines: [String] = []
    var cur = ""
    var bin = Data()
    func tag(_ t: String) { cur = t }
    func f(_ v: Float) { cur += " " + hexF(v) }
    func d(_ v: Double) { cur += " " + hexD(v) }
    func i(_ v: Int) { cur += " \(v)" }
    func s(_ v: String) {
        if v.isEmpty { cur += " -"; return }
        cur += " " + v.utf8.map { String(format: "%02x", $0) }.joined()
    }
    func end() { lines.append(cur); cur = "" }
    func blob(_ data: Data) { i(bin.count); i(data.count); bin.append(data) }
    func matD(_ rows: Int, _ cols: Int, _ v: [Double]) { i(rows); i(cols); for x in v { d(x) } }
    func mapF(_ m: CVFloatMap) {
        i(m.height); i(m.width); i(5)
        blob(m.data.withUnsafeBufferPointer { Data(buffer: $0) })
    }
    func cam(_ t: String, _ c: GeometricCamera?) {
        tag(t)
        guard let c = c else { i(-1); end(); return }
        i(c.GetType()); i(c.size())
        for k in 0..<c.size() { f(c.getParameter(k)) }
        end()
    }
    func se3(_ T: Sophus.SE3f) {
        let m = T.matrix()
        for r in 0..<4 { for c in 0..<4 { f(m[r: r, c: c]) } }
        let q = T.unit_quaternion()
        f(q.x); f(q.y); f(q.z); f(q.w)
    }
}

/// Reads the oracle's records.
struct Record {
    var tag: String
    var tok: [Substring]
    var p = 0
    init(_ line: Substring) {
        let parts = line.split(separator: " ")
        tag = String(parts[0]); tok = Array(parts.dropFirst())
    }
    mutating func i() -> Int { defer { p += 1 }; return Int(tok[p])! }
    mutating func f() -> Float { defer { p += 1 }; return Float(bitPattern: UInt32(tok[p], radix: 16)!) }
    mutating func d() -> Double { defer { p += 1 }; return Double(bitPattern: UInt64(tok[p], radix: 16)!) }
    mutating func matD() -> (rows: Int, cols: Int, v: [Double]) {
        let r = i(), c = i()
        return (r, c, (0..<(r * c)).map { _ in d() })
    }
    /// rows, cols, type, offset, length
    mutating func mat() -> (rows: Int, cols: Int, type: Int, off: Int, len: Int) {
        return (i(), i(), i(), i(), i())
    }
}

func readRecords(_ path: String) -> [Record] {
    guard let text = try? String(contentsOfFile: path, encoding: .utf8) else { fail("cannot read \(path)") }
    return text.split(separator: "\n").map { Record($0) }
}

func mapData(_ path: String) -> Data {
    guard let d = try? Data(contentsOf: URL(fileURLWithPath: path), options: .alwaysMapped) else { fail("cannot read \(path)") }
    return d
}

func floats(_ bin: Data, _ m: (rows: Int, cols: Int, type: Int, off: Int, len: Int)) -> CVFloatMap {
    precondition(m.type == 5 && m.len == m.rows * m.cols * 4)
    var a = [Float](repeating: 0, count: m.rows * m.cols)
    a.withUnsafeMutableBytes { dst in _ = bin.copyBytes(to: dst, from: m.off..<(m.off + m.len)) }
    return CVFloatMap(width: m.cols, height: m.rows, data: a)
}

func bytes(_ bin: Data, _ m: (rows: Int, cols: Int, type: Int, off: Int, len: Int)) -> OrbGrayImage {
    precondition(m.type == 0 && m.len == m.rows * m.cols)
    return OrbGrayImage(width: m.cols, height: m.rows, pixels: [UInt8](bin[m.off..<(m.off + m.len)]))
}

/// Number of differing floats (by bit pattern) and the largest absolute difference.
func mapDiff(_ a: CVFloatMap, _ b: CVFloatMap) -> (count: Int, maxAbs: Double) {
    if a.width != b.width || a.height != b.height { return (Int.max, .infinity) }
    var n = 0, mx = 0.0
    for k in 0..<a.data.count where a.data[k].bitPattern != b.data[k].bitPattern {
        n += 1
        let dlt = abs(Double(a.data[k]) - Double(b.data[k]))
        mx = max(mx, dlt.isNaN ? .infinity : dlt)
    }
    return (n, mx)
}

func imageDiff(_ a: OrbGrayImage, _ b: OrbGrayImage) -> (count: Int, maxAbs: Int) {
    if a.width != b.width || a.height != b.height { return (Int.max, 255) }
    var n = 0, mx = 0
    for k in 0..<a.pixels.count where a.pixels[k] != b.pixels[k] {
        n += 1; mx = max(mx, abs(Int(a.pixels[k]) - Int(b.pixels[k])))
    }
    return (n, mx)
}

func loadPNG(_ path: String) -> OrbGrayImage? {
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

func fnv1a(_ p: [UInt8]) -> UInt64 {
    var h: UInt64 = 1469598103934665603
    for b in p { h ^= UInt64(b); h = h &* 1099511628211 }
    return h
}

// MARK: - main

let args = CommandLine.arguments
let selfPath = URL(fileURLWithPath: args[0]).standardizedFileURL.path

if args.count < 5 { fail("usage: check_swift <oracle> <workdir> <ORB_SLAM3 Examples dir> <EuRoC dir> [frames [random]]") }
let oracle = args[1], work = args[2], examples = args[3], euroc = args[4]
let nFrames = args.count > 5 ? Int(args[5])! : 100
let nRandom = args.count > 6 ? Int(args[6])! : 200
try? FileManager.default.createDirectory(atPath: work, withIntermediateDirectories: true)
var created: [String] = []
func tmp(_ name: String) -> String { let p = work + "/" + name; created.append(p); return p }

var failures = 0
func report(_ ok: Bool, _ what: String) {
    if !ok { failures += 1; print("FAIL  " + what) }
}

// MARK: 1. Settings: compared with the C++ (with the same yaml variants) by scripts/oss_check/cameras-settings.

// MARK: 2. OpenCV cases: random (oracle rectify / remap) and targeted (oracle edge)

/// Checks every RODR, UNDP, RECT, MAPX and REMAP record of an oracle output; returns the summary line.
func checkOpenCVRecords(_ txt: String, _ binPath: String, _ label: String) -> String {
    let bin = mapData(binPath)
    var nRod = 0, nRodOK = 0, nUnd = 0, nUndOK = 0, nRect = 0, nRectOK = 0, nMapOK = 0, nMapx = 0, nMapxOK = 0
    var nRemap = 0, nRemapOK = 0, nPix = 0
    var worstMap = 0.0
    func same(_ a: [Double], _ b: [Double]) -> Bool { a.map { $0.bitPattern } == b.map { $0.bitPattern } }
    for var r in readRecords(txt) {
        switch r.tag {
        case "RODR":
            let rv = r.matD().v, R = r.matD().v, Rp = r.matD().v, rv2 = r.matD().v
            let myR = cvRodriguesVecToMat(rv), myrv = cvRodriguesMatToVec(Rp)
            let ok = same(myR, R) && same(myrv, rv2)
            nRod += 1; if ok { nRodOK += 1 } else if nRod - nRodOK <= 5 {
                print("  \(label) Rodrigues \(nRod): input \(Rp)\n    C++   \(R) \(rv2)\n    Swift \(myR) \(myrv)")
            }
        case "UNDP":
            let K = r.matD().v
            let nd = r.i(); let D = (0..<nd).map { _ in r.f() }
            let R = r.matD().v, P = r.matD().v
            let np = r.i()
            var pts: [(Double, Double)] = [], expect: [(Double, Double)] = []
            for _ in 0..<np { pts.append((r.d(), r.d())); expect.append((r.d(), r.d())) }
            let got = cvUndistortPointsRP(pts, K, nd == 0 ? nil : D, R, P, 4)
            let ok = zip(got, expect).allSatisfy { $0.0.bitPattern == $1.0.bitPattern && $0.1.bitPattern == $1.1.bitPattern }
            nUnd += 1; if ok { nUndOK += 1 } else if nUnd - nUndOK <= 5 {
                let md = zip(got, expect).map { max(abs($0.0 - $1.0), abs($0.1 - $1.1)) }.max()!
                print("  \(label) undistortPoints \(nUnd) (\(nd) coefficients): largest difference \(md)")
            }
        case "RECT":
            let w = r.i(), h = r.i()
            let K1 = r.matD().v, K2 = r.matD().v
            let n1 = r.i(); let D1 = (0..<n1).map { _ in r.f() }
            let n2 = r.i(); let D2 = (0..<n2).map { _ in r.f() }
            let R = r.matD().v, T = r.matD().v
            let flags = r.i(); let alpha = r.d(); let nw = r.i(), nh = r.i()
            let eR1 = r.matD().v, eR2 = r.matD().v, eP1 = r.matD().v, eP2 = r.matD().v, eQ = r.matD().v
            let m1l = r.mat(), m2l = r.mat(), m1r = r.mat(), m2r = r.mat()
            let res = cvStereoRectify(K1, n1 == 0 ? nil : D1, K2, n2 == 0 ? nil : D2, w, h, R, T, flags, alpha, nw, nh)
            let okR = same(res.R1, eR1) && same(res.R2, eR2) && same(res.P1, eP1) && same(res.P2, eP2) && same(res.Q, eQ)
            nRect += 1
            if okR { nRectOK += 1 } else if nRect - nRectOK <= 5 {
                print("  \(label) stereoRectify \(nRect) (\(w)x\(h), T \(T), flags \(flags), alpha \(alpha)):")
                for (nm, a, b) in [("R1", res.R1, eR1), ("R2", res.R2, eR2), ("P1", res.P1, eP1), ("P2", res.P2, eP2), ("Q", res.Q, eQ)]
                where !same(a, b) {
                    print("    \(nm) C++ \(b)\n       Swift \(a)")
                }
            }
            // the maps from the C++ R1 R2 P1 P2, so that a stereoRectify difference does not hide map results
            let ms = (nw * nh != 0) ? (nw, nh) : (w, h)
            let (a1, a2) = cvInitUndistortRectifyMap(K1, n1 == 0 ? nil : D1, eR1, eP1, 4, ms.0, ms.1)
            let (b1, b2) = cvInitUndistortRectifyMap(K2, n2 == 0 ? nil : D2, eR2, eP2, 4, ms.0, ms.1)
            let diffs = [mapDiff(a1, floats(bin, m1l)), mapDiff(a2, floats(bin, m2l)),
                         mapDiff(b1, floats(bin, m1r)), mapDiff(b2, floats(bin, m2r))]
            if diffs.allSatisfy({ $0.count == 0 }) { nMapOK += 1 } else {
                let md = diffs.map { $0.maxAbs }.max()!
                worstMap = max(worstMap, md)
                if nRect - nMapOK <= 5 {
                    print("  \(label) initUndistortRectifyMap \(nRect) (\(ms.0)x\(ms.1), D \(n1)/\(n2)): " +
                          diffs.map { "\($0.count)" }.joined(separator: "/") + " floats differ, largest \(md)")
                }
            }
        case "MAPX":
            let K = r.matD().v
            let nd = r.i(); let D = (0..<nd).map { _ in r.f() }
            let hasR = r.i() != 0; let R = r.matD().v
            let hasP = r.i() != 0; let P = r.matD().v
            let w = r.i(), h = r.i()
            let e1 = r.mat(), e2 = r.mat()
            let (a1, a2) = cvInitUndistortRectifyMap(K, nd == 0 ? nil : D, hasR ? R : nil, hasP ? P : nil, 3, w, h)
            let d1 = mapDiff(a1, floats(bin, e1)), d2 = mapDiff(a2, floats(bin, e2))
            nMapx += 1
            if d1.count == 0 && d2.count == 0 { nMapxOK += 1 } else {
                worstMap = max(worstMap, max(d1.maxAbs, d2.maxAbs))
                if nMapx - nMapxOK <= 5 {
                    print("  \(label) initUndistortRectifyMap direct \(nMapx) (\(w)x\(h), \(nd) coefficients, R \(hasR), P \(hasP)): " +
                          "\(d1.count)/\(d2.count) floats differ, largest \(max(d1.maxAbs, d2.maxAbs))")
                }
            }
        case "REMAP":
            let src = bytes(bin, r.mat()), mx = floats(bin, r.mat()), my = floats(bin, r.mat()), dst = bytes(bin, r.mat())
            let mine = cvRemapLinear8u(src, mx, my)
            let dd = imageDiff(mine, dst)
            nRemap += 1; nPix += dst.pixels.count
            if dd.count == 0 { nRemapOK += 1 } else if nRemap - nRemapOK <= 5 {
                print("  \(label) remap \(nRemap) (\(src.width)x\(src.height) -> \(dst.width)x\(dst.height)): \(dd.count) pixels differ, largest \(dd.maxAbs)")
            }
        default: break
        }
    }
    report(nRodOK == nRod, "\(label) Rodrigues: \(nRod - nRodOK) of \(nRod) differ")
    report(nUndOK == nUnd, "\(label) undistortPoints: \(nUnd - nUndOK) of \(nUnd) differ")
    report(nRectOK == nRect, "\(label) stereoRectify: \(nRect - nRectOK) of \(nRect) differ")
    report(nMapOK == nRect, "\(label) initUndistortRectifyMap after stereoRectify: \(nRect - nMapOK) of \(nRect) differ (largest \(worstMap))")
    report(nMapxOK == nMapx, "\(label) initUndistortRectifyMap direct: \(nMapx - nMapxOK) of \(nMapx) differ (largest \(worstMap))")
    report(nRemapOK == nRemap, "\(label) remap: \(nRemap - nRemapOK) of \(nRemap) differ")
    var parts: [String] = []
    if nRod > 0 { parts.append("Rodrigues \(nRodOK)/\(nRod)") }
    if nUnd > 0 { parts.append("undistortPoints \(nUndOK)/\(nUnd)") }
    if nRect > 0 { parts.append("stereoRectify \(nRectOK)/\(nRect)"); parts.append("initUndistortRectifyMap \(nMapOK)/\(nRect)") }
    if nMapx > 0 { parts.append("initUndistortRectifyMap direct \(nMapxOK)/\(nMapx)") }
    if nRemap > 0 { parts.append("remap \(nRemapOK)/\(nRemap) (\(nPix) pixels)") }
    return "\(label): " + parts.joined(separator: ", ") + " identical"
}

do {
    let rt = tmp("rect.txt"), rb = tmp("rect.bin")
    if run(oracle, ["rectify", String(nRandom), "7", rt, rb]) != 0 { fail("oracle rectify failed") }
    print(checkOpenCVRecords(rt, rb, "Random"))
    let mt = tmp("remap.txt"), mb = tmp("remap.bin")
    if run(oracle, ["remap", String(nRandom), "11", mt, mb]) != 0 { fail("oracle remap failed") }
    print(checkOpenCVRecords(mt, mb, "Random"))
    let et = tmp("edge.txt"), eb = tmp("edge.bin")
    if run(oracle, ["edge", et, eb]) != 0 { fail("oracle edge failed") }
    print(checkOpenCVRecords(et, eb, "Edge"))
}


// MARK: 3. EuRoC frames

for seq in ["MH_01_easy", "V1_01_easy"] {
    let mav0 = euroc + "/" + seq + "/mav0"
    let yaml = examples + "/Stereo/EuRoC.yaml"
    let et = tmp("euroc.txt"), eb = tmp("euroc.bin")
    if run(oracle, ["euroc", mav0, yaml, "1", String(nFrames), et, eb]) != 0 { fail("oracle euroc \(seq) failed") }
    let bin = mapData(eb)
    let s = silenced { ORB_SLAM3.Settings(yaml, 1) }   // the class (the plain port has no settingsStereoLoad)
    guard let rect = s.rectification() else { fail("EuRoC.yaml: no rectification in the port") }
    var nFr = 0, nFrOK = 0, nDiffPix = 0, maxPix = 0
    for var r in readRecords(et) {
        if r.tag == "MAPS" {
            let d = [mapDiff(rect.M1l, floats(bin, r.mat())), mapDiff(rect.M2l, floats(bin, r.mat())),
                     mapDiff(rect.M1r, floats(bin, r.mat())), mapDiff(rect.M2r, floats(bin, r.mat()))]
            report(d.allSatisfy { $0.count == 0 }, "\(seq): maps differ " + d.map { "\($0.count) (\($0.maxAbs))" }.joined(separator: " "))
            continue
        }
        guard r.tag == "FRAME" else { continue }
        let nameHex = String(r.tok[0]); r.p = 1
        var name = ""
        var k = nameHex.startIndex
        while k < nameHex.endIndex {
            let n = nameHex.index(k, offsetBy: 2)
            name.append(Character(UnicodeScalar(UInt8(nameHex[k..<n], radix: 16)!)))
            k = n
        }
        let hL = UInt64(r.tok[1], radix: 16)!, hR = UInt64(r.tok[2], radix: 16)!; r.p = 3
        let eL = bytes(bin, r.mat()), eR = bytes(bin, r.mat())
        guard let imL = loadPNG(mav0 + "/cam0/data/" + name), let imR = loadPNG(mav0 + "/cam1/data/" + name) else {
            fail("cannot read \(name)")
        }
        report(fnv1a(imL.pixels) == hL && fnv1a(imR.pixels) == hR, "\(seq) \(name): ImageIO and cv::imread read different pixels")
        let (oL, oR) = settingsRectifyStereo(imL, imR, rect)
        let dL = imageDiff(oL, eL), dR = imageDiff(oR, eR)
        nFr += 1
        if dL.count == 0 && dR.count == 0 { nFrOK += 1 } else {
            nDiffPix += dL.count + dR.count; maxPix = max(maxPix, max(dL.maxAbs, dR.maxAbs))
        }
    }
    report(nFr == nFrames && nFrOK == nFr, "\(seq): \(nFr - nFrOK) of \(nFr) frames differ (\(nDiffPix) pixels, largest \(maxPix))")
    print("EuRoC \(seq): \(nFrOK)/\(nFr) stereo pairs identical (\(nFr * 2 * 752 * 480) pixels)")
}

for p in Set(created) { try? FileManager.default.removeItem(atPath: p) }
print(failures == 0 ? "ALL IDENTICAL" : "\(failures) FAILURES")
exit(failures == 0 ? 0 : 1)
