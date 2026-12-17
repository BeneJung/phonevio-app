//
//  main.swift (scripts/oss_check/cameras-settings)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "cameras-settings"
//  (GeometricCamera.swift, KannalaBrandt8.swift, Settings.swift, SettingsStereo.swift,
//  CVStereoRectify.swift), against the original C++ (oracle.cpp, the C++ side).
//
//  check_swift <oracle> <workdir> <Examples dir> <EuRoC dir> <runs dir> <extra yaml dir>... [-- frames mixed]
//    1. Settings THROUGH THE CLASS: for every case the oracle writes every member of the C++
//       ORB_SLAM3::Settings(yaml, sensor) (cameras with the resize and the KB8 lapping areas, the
//       distortion, Tlr, b, bf, thDepth, depth map factor, sizes and flags, IMU and Tbc, ORB, viewer,
//       atlas and other parameters, the camera ids it hands out, and with rectification R1 R2 P1 P2
//       Q and the four maps M1l M2l M1r M2r). The port's ORB_SLAM3.Settings(yaml, sensor) (Settings.init,
//       read through its getters where the C++ has one) must give the same records, bit for bit. If
//       the C++ stops (exit(-1), an uncaught cv::Exception), the class must stop too (child process:
//       check_swift classload).
//       Cases: every upstream example yaml with its own sensor; variants (resize, k3, no / one-sided
//       distortion, vertical and negative baselines, KB8 resize and truncated lapping areas, RGB-D,
//       Rectified, edge cases that stop); some files run as another sensor; every recording's
//       orbslam3.yaml (code/runs) as MONOCULAR and IMU_MONOCULAR; the yaml files of the extra
//       directories (scripts/oss_check/camera-imu/settings, the reference Stereo_TUM-VI.yaml) as all
//       sensors that apply.
//    2. EuRoC MH_01_easy (STEREO) and V1_01_easy (IMU_STEREO): the first <frames> stereo pairs
//       remapped with the maps of the CLASS (Settings.rectification()), every pixel, against
//       cv::remap with the C++ Settings' maps.
//    3. Cameras across models (oracle mixed): Pinhole.epipolarConstrain with a KannalaBrandt8 second
//       camera, KannalaBrandt8.epipolarConstrain / TriangulateMatches with a Pinhole second camera,
//       IsEqual across models, the ids of every camera constructor.
//    Exit 0 only if everything is identical. Case files in <workdir> are deleted at the end.
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import CoreGraphics
import ImageIO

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

// MARK: - small tools

func fail(_ message: String) -> Never {
    FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
    exit(2)
}

/// Runs a program; returns its exit status (a signal counts as 128 + signal).
@discardableResult
func run(_ exe: String, _ args: [String]) -> Int32 {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: exe)
    p.arguments = args
    p.standardOutput = FileHandle.nullDevice
    p.standardError = FileHandle.nullDevice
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
    func b(_ v: Bool) { i(v ? 1 : 0) }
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
    mutating func mat() -> (rows: Int, cols: Int, type: Int, off: Int, len: Int) { (i(), i(), i(), i(), i()) }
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

// MARK: - the records of ORB_SLAM3.Settings (the class), as oracle.cpp's modeSettings writes them

/// Reads the class through its getters wherever ORB-SLAM3's Settings.h has one (camera1(),
/// camera2(), Tlr(), bf(), ...); the members without a getter in the C++ (sensor_, originalCalib*_,
/// originalImSize_, bNeedToResize2_, b_ has one, ...) are read directly.
func dumpClass(_ s: ORB_SLAM3.Settings, _ id0: Int, _ id1: Int) -> Writer {
    let w = Writer()
    let sensor = s.sensor_
    w.tag("SENSOR"); w.i(sensor); w.end()
    w.tag("CAMTYPE"); w.i(s.cameraType().rawValue); w.end()
    w.cam("CAM1", s.camera1())
    w.cam("ORIGCAM1", s.originalCalib1_)
    if s.cameraType() == .KannalaBrandt {
        let v = (s.camera1() as! KannalaBrandt8).mvLappingArea
        let o = (s.originalCalib1_ as! KannalaBrandt8).mvLappingArea
        w.tag("LAP1"); w.i(v.count); v.forEach { w.i($0) }; w.i(o.count); o.forEach { w.i($0) }; w.end()
    }
    let d1 = s.camera1DistortionCoef()
    w.tag("DIST1"); w.i(d1.count); d1.forEach { w.f($0) }; w.end()
    w.tag("UNDIST"); w.b(s.needToUndistort()); w.end()
    let stereo = sensor == 1 || sensor == 4, rgbd = sensor == 2 || sensor == 5
    let inertial = sensor == 3 || sensor == 4 || sensor == 5
    if stereo {
        if s.cameraType() != .Rectified {
            w.cam("CAM2", s.camera2())
            w.cam("ORIGCAM2", s.originalCalib2_)
        }
        if s.cameraType() == .KannalaBrandt {
            let v = (s.camera2() as! KannalaBrandt8).mvLappingArea
            let o = (s.originalCalib2_ as! KannalaBrandt8).mvLappingArea
            w.tag("LAP2"); w.i(v.count); v.forEach { w.i($0) }; w.i(o.count); o.forEach { w.i($0) }; w.end()
        }
        w.tag("DIST2"); w.i(s.vPinHoleDistorsion2_.count); s.vPinHoleDistorsion2_.forEach { w.f($0) }; w.end()
        w.tag("TLR"); w.se3(s.Tlr()); w.end()
    }
    if stereo || rgbd { w.tag("BASE"); w.f(s.b()); w.f(s.bf()); w.f(s.thDepth()); w.end() }
    if rgbd { w.tag("DEPTHFACTOR"); w.f(s.depthMapFactor()); w.end() }
    w.tag("ORIGSIZE"); w.i(s.originalImSize_.width); w.i(s.originalImSize_.height); w.end()
    w.tag("NEWSIZE"); w.i(s.newImSize().width); w.i(s.newImSize().height); w.end()
    w.tag("FPS"); w.f(s.fps()); w.end()
    w.tag("RGB"); w.b(s.rgb()); w.end()
    w.tag("FLAGS"); w.b(s.needToResize()); w.b(s.bNeedToResize2_); w.b(s.needToRectify()); w.end()
    if inertial {
        w.tag("IMU"); w.f(s.noiseGyro()); w.f(s.noiseAcc()); w.f(s.gyroWalk()); w.f(s.accWalk()); w.f(s.imuFrequency())
        w.b(s.insertKFsWhenLost()); w.end()
        w.tag("TBC"); w.se3(s.Tbc()); w.end()
    }
    // initThFAST() / minThFAST() return float in the C++ too; the records hold the int members
    w.tag("ORB"); w.i(s.nFeatures()); w.f(s.scaleFactor()); w.i(s.nLevels()); w.i(s.initThFAST_); w.i(s.minThFAST_); w.end()
    precondition(s.initThFAST() == Float(s.initThFAST_) && s.minThFAST() == Float(s.minThFAST_))
    w.tag("VIEWER")
    for x in [s.keyFrameSize(), s.keyFrameLineWidth(), s.graphLineWidth(), s.pointSize(), s.cameraSize(),
              s.cameraLineWidth(), s.viewPointX(), s.viewPointY(), s.viewPointZ(), s.viewPointF(), s.imageViewerScale()] {
        w.f(x)
    }
    w.end()
    w.tag("ATLAS"); w.s(s.atlasLoadFile()); w.s(s.atlasSaveFile()); w.end()
    w.tag("THFAR"); w.f(s.thFarPoints()); w.end()
    func rel(_ c: GeometricCamera?) -> Int { c.map { $0.GetId() - id0 } ?? -1 }
    w.tag("IDS"); w.i(rel(s.calibration1_)); w.i(rel(s.originalCalib1_)); w.i(rel(s.calibration2_))
    w.i(rel(s.originalCalib2_)); w.i(id1 - id0); w.end()
    if let r = s.rectification() {
        w.tag("RECOMPUTED"); w.i(1); w.end()
        let d2 = s.camera2DistortionCoef()
        w.tag("D1D2"); w.i(d1.count); d1.forEach { w.f($0) }; w.i(d2.count); d2.forEach { w.f($0) }; w.end()
        w.tag("R1"); w.matD(3, 3, r.R_r1_u1); w.end()
        w.tag("R2"); w.matD(3, 3, r.R_r2_u2); w.end()
        w.tag("P1"); w.matD(3, 4, r.P1); w.end()
        w.tag("P2"); w.matD(3, 4, r.P2); w.end()
        w.tag("Q"); w.matD(4, 4, r.Q); w.end()
        w.tag("M1L"); w.mapF(s.M1l()); w.end()
        w.tag("M2L"); w.mapF(s.M2l()); w.end()
        w.tag("M1R"); w.mapF(s.M1r()); w.end()
        w.tag("M2R"); w.mapF(s.M2r()); w.end()
    } else {
        // the C++ getters return an empty cv::Mat
        precondition([s.M1l(), s.M2l(), s.M1r(), s.M2r()].allSatisfy { $0.width == 0 && $0.height == 0 && $0.data.isEmpty })
    }
    return w
}

func loadClass(_ yaml: String, _ sensor: Int) -> (ORB_SLAM3.Settings, Int, Int) {
    let id0 = GeometricCamera.nNextId
    let s = ORB_SLAM3.Settings(yaml, sensor)
    return (s, id0, GeometricCamera.nNextId)
}

// MARK: - main

let args = CommandLine.arguments
let selfPath = URL(fileURLWithPath: args[0]).standardizedFileURL.path

if args.count == 4 && args[1] == "classload" {
    // child mode: load and exit 0, or stop with fatalError where the C++ stops
    let (s, a, b) = loadClass(args[2], Int(args[3])!); _ = dumpClass(s, a, b)
    exit(0)
}

var positional: [String] = []
var tail: [String] = []
do {
    var inTail = false
    for a in args.dropFirst() { if a == "--" { inTail = true } else if inTail { tail.append(a) } else { positional.append(a) } }
}
if positional.count < 5 {
    fail("usage: check_swift <oracle> <workdir> <Examples dir> <EuRoC dir> <runs dir> [extra yaml dirs...] [-- frames mixed]")
}
let oracle = positional[0], work = positional[1], examples = positional[2], euroc = positional[3], runsDir = positional[4]
let extraDirs = Array(positional.dropFirst(5))
let nFrames = tail.count > 0 ? Int(tail[0])! : 50
let nMixed = tail.count > 1 ? Int(tail[1])! : 20000
try? FileManager.default.createDirectory(atPath: work, withIntermediateDirectories: true)
var created: [String] = []
func tmp(_ name: String) -> String { let p = work + "/" + name; created.append(p); return p }

var failures = 0
func report(_ ok: Bool, _ what: String) {
    if !ok { failures += 1; print("FAIL  " + what) }
}

// MARK: 1. Settings

var settingsCases: [(String, Int, String)] = []   // yaml, sensor, label
let exampleDirs: [(String, Int)] = [("Monocular", 0), ("Stereo", 1), ("RGB-D", 2), ("Monocular-Inertial", 3),
                                    ("Stereo-Inertial", 4), ("RGB-D-Inertial", 5)]
for (dir, sensor) in exampleDirs {
    let names = ((try? FileManager.default.contentsOfDirectory(atPath: examples + "/" + dir)) ?? [])
        .filter { $0.hasSuffix(".yaml") }.sorted()
    for n in names { settingsCases.append((examples + "/" + dir + "/" + n, sensor, dir + "/" + n)) }
}

/// A variant of an example yaml: lines removed by prefix, text replaced, lines appended.
func variant(_ base: String, _ name: String, remove: [String] = [], replace: [(String, String)] = [],
             append: [String] = []) -> String {
    guard var text = try? String(contentsOfFile: examples + "/" + base, encoding: .utf8) else { fail("no \(base)") }
    text = text.split(separator: "\n", omittingEmptySubsequences: false)
        .filter { l in !remove.contains { l.hasPrefix($0) } }.joined(separator: "\n")
    for (a, b) in replace {
        precondition(text.contains(a), "variant \(name): \(a) not found")
        text = text.replacingOccurrences(of: a, with: b)
    }
    if !append.isEmpty { text += "\n" + append.joined(separator: "\n") + "\n" }
    let p = tmp(name + ".yaml")
    try! text.write(toFile: p, atomically: true, encoding: .utf8)
    return p
}

// The variants of scripts/settings_stereo_check (same names), then new ones for the class.
let resize = ["Camera.newWidth: 600", "Camera.newHeight: 350"]
let tBlock = """
  data: [0.999997256477797,-0.002317135723275,-0.000343393120620,0.110074137800478,
         0.002312067192432,0.999898048507103,-0.014090668452683,-0.000156612054392,
         0.000376008102320,0.014089835846691,0.999900662638081,0.000889382785432,
         0,0,0,1.000000000000000]
"""
func tData(_ r: String) -> String { "  data: [" + r + "]\n" }
let rgbdKeys = ["RGBD.DepthMapFactor: 5000.0", "Stereo.ThDepth: 40.0", "Stereo.b: 0.07732"]
settingsCases += [
    (variant("Stereo/EuRoC.yaml", "v_euroc_resize", append: resize), 1, "EuRoC stereo, resize 600x350"),
    (variant("Stereo-Inertial/EuRoC.yaml", "v_euroc_si_resize", append: resize), 4, "EuRoC stereo-inertial, resize"),
    (variant("Stereo/EuRoC.yaml", "v_euroc_h", append: ["Camera.newHeight: 400"]), 1, "EuRoC stereo, newHeight only"),
    (variant("Stereo/EuRoC.yaml", "v_euroc_k3", append: ["Camera1.k3: 0.0123"]), 1, "EuRoC, camera 1 with k3"),
    (variant("Stereo/EuRoC.yaml", "v_euroc_k3both", append: ["Camera1.k3: 0.0123", "Camera2.k3: -0.004"]), 1,
     "EuRoC, both with k3"),
    (variant("Stereo/EuRoC.yaml", "v_euroc_nodist", remove: ["Camera1.k", "Camera1.p", "Camera2.k", "Camera2.p"]), 1,
     "EuRoC, no distortion"),
    (variant("Stereo/EuRoC.yaml", "v_euroc_cam1dist", remove: ["Camera2.k", "Camera2.p"]), 1,
     "EuRoC, distortion on camera 1 only"),
    (variant("Stereo/EuRoC.yaml", "v_euroc_vertical",
             replace: [("0.110074137800478", "TMPX"), ("-0.000156612054392", "0.110074137800478"),
                       ("TMPX", "-0.000156612054392")]), 1, "EuRoC, vertical baseline"),
    (variant("Stereo/EuRoC.yaml", "v_euroc_negx", replace: [("0.110074137800478", "-0.110074137800478")]), 1,
     "EuRoC, negative x baseline"),
    (variant("Stereo-Inertial/EuRoC.yaml", "v_euroc_si_vertical",
             replace: [("0.110074137800478", "TMPX"), ("-0.000156612054392", "-0.110074137800478"),
                       ("TMPX", "-0.000156612054392")]), 4, "EuRoC stereo-inertial, negative vertical baseline"),
    (variant("Stereo/EuRoC.yaml", "v_badtype", replace: [("\"PinHole\"", "\"Fisheye\"")]), 1, "bad camera type (stops)"),
    (variant("Stereo/EuRoC.yaml", "v_nobase", remove: ["Stereo.ThDepth"]), 1, "missing Stereo.ThDepth (stops)"),
    (variant("Stereo-Inertial/TUM-VI.yaml", "v_tumvi_resize", append: ["Camera.newWidth: 400", "Camera.newHeight: 300"]),
     1, "TUM-VI KB8 stereo, resize 400x300"),
    (variant("Stereo-Inertial/TUM-VI.yaml", "v_tumvi_si_resize", append: ["Camera.newWidth: 384"]), 4,
     "TUM-VI KB8 stereo-inertial, newWidth 384"),
    (variant("Stereo-Inertial/TUM-VI.yaml", "v_tumvi_w333", append: ["Camera.newWidth: 333"]), 1,
     "TUM-VI KB8 stereo, newWidth 333 (lapping area truncated)"),
    (variant("Monocular/TUM-VI.yaml", "v_tumvi_mono_resize", append: ["Camera.newWidth: 300", "Camera.newHeight: 256"]),
     0, "TUM-VI KB8 mono, resize"),
    (variant("RGB-D/TUM1.yaml", "v_tum1_resize", append: ["Camera.newWidth: 320", "Camera.newHeight: 240"]), 2,
     "TUM1 RGB-D, resize 320x240"),
    (variant("RGB-D-Inertial/RealSense_D435i.yaml", "v_d435i_resize", append: ["Camera.newWidth: 424"]), 5,
     "D435i RGB-D-inertial, newWidth 424"),
    (variant("Stereo/KITTI00-02.yaml", "v_kitti", replace: [("Viewer.ViewpointY: -100\n", "Viewer.ViewpointY: -100.0\n")]), 1,
     "KITTI Rectified stereo, real ViewpointY"),
    (variant("Stereo/KITTI00-02.yaml", "v_kitti_resize2", replace: [("Viewer.ViewpointY: -100\n", "Viewer.ViewpointY: -100.0\n")],
             append: ["Camera.newWidth: 620", "Camera.newHeight: 188"]), 1, "KITTI Rectified stereo, real ViewpointY, resize"),
    (variant("Monocular/TUM1.yaml", "v_tum1_mono_resize", append: ["Camera.newWidth: 500"]), 0, "TUM1 mono, newWidth 500"),
    (variant("Stereo/EuRoC.yaml", "e_cam2dist_only", remove: ["Camera1.k", "Camera1.p"]), 1,
     "EuRoC, distortion on camera 2 only (stops: cv::Mat over nullptr)"),
    (variant("Stereo/EuRoC.yaml", "e_dt_d", replace: [("  dt: f\n", "  dt: d\n")]), 1, "EuRoC, T_c1_c2 with dt: d"),
    (variant("Stereo/EuRoC.yaml", "e_identity_x", replace: [(tBlock, tData("1,0,0,0.11, 0,1,0,0, 0,0,1,0, 0,0,0,1"))]), 1,
     "EuRoC, identity rotation, pure x baseline"),
    (variant("Stereo-Inertial/EuRoC.yaml", "e_identity_y", replace: [(tBlock, tData("1,0,0,0, 0,1,0,-0.11, 0,0,1,0, 0,0,0,1"))]), 4,
     "EuRoC stereo-inertial, identity rotation, pure -y baseline"),
    (variant("Stereo/EuRoC.yaml", "e_zero_t", replace: [(tBlock, tData("1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1"))]), 1,
     "EuRoC, zero baseline (stops)"),
    (variant("Stereo-Inertial/EuRoC.yaml", "e_insertkf0", remove: ["IMU.InsertKFsWhenLost"], append: ["IMU.InsertKFsWhenLost: 0"]), 4,
     "EuRoC stereo-inertial, InsertKFsWhenLost 0"),
    (variant("Stereo-Inertial/TUM-VI.yaml", "e_tumvi_h", append: ["Camera.newHeight: 400"]), 4,
     "TUM-VI KB8 stereo-inertial, newHeight only"),
    (variant("Stereo-Inertial/TUM-VI.yaml", "e_tumvi_up", append: ["Camera.newWidth: 777", "Camera.newHeight: 700"]), 1,
     "TUM-VI KB8 stereo, upscale 777x700"),
    (variant("Monocular/EuRoC.yaml", "e_mono_k3", append: ["Camera1.k3: 0.0123"]), 0, "EuRoC mono, k3"),
    (variant("Stereo/EuRoC.yaml", "e_new_odd", append: ["Camera.newWidth: 377", "Camera.newHeight: 241"]), 1,
     "EuRoC stereo, resize 377x241"),
    (work + "/does_not_exist.yaml", 1, "missing file (stops)"),
    (variant("Stereo/EuRoC.yaml", "e_fy0", replace: [("Camera1.fy: 457.296", "Camera1.fy: 0.0"),
                                                     ("Camera2.fy: 456.134", "Camera2.fy: 0.0")]), 1,
     "EuRoC, fy = 0 on both cameras (NaN maps)"),
    // new for the class (cameras-settings)
    (variant("Monocular/TUM-VI.yaml", "c_tumvi_rgbd", append: rgbdKeys), 2, "TUM-VI KB8 as RGB-D (bf from the KB8 fx)"),
    (variant("Monocular/TUM-VI.yaml", "c_tumvi_rgbd_resize", append: rgbdKeys + ["Camera.newWidth: 400"]), 2,
     "TUM-VI KB8 as RGB-D, newWidth 400 (bf after the resize)"),
    (variant("Monocular-Inertial/TUM-VI.yaml", "c_tumvi_rgbdi", append: rgbdKeys), 5, "TUM-VI KB8 as RGB-D-inertial"),
    (variant("Stereo/EuRoC.yaml", "c_atlas", append: ["System.LoadAtlasFromFile: \"Session_A\"",
                                                      "System.SaveAtlasToFile: \"Session_B\"", "System.thFarPoints: 20.0"]),
     1, "EuRoC stereo, atlas file names and thFarPoints"),
    (variant("Stereo/EuRoC.yaml", "c_viewscale", remove: ["Viewer.imageViewScale"], append: ["Viewer.imageViewScale: 0.5"]), 1,
     "EuRoC stereo, imageViewScale 0.5"),
    (variant("Stereo/EuRoC.yaml", "c_noviewer", remove: ["Viewer.CameraSize"]), 1,
     "EuRoC stereo, no Viewer.CameraSize (stops: readViewer requires it)"),
    (variant("Monocular/EuRoC.yaml", "c_mono_noviewer", remove: ["Viewer.ViewpointF"]), 0,
     "EuRoC mono, no Viewer.ViewpointF (stops)"),
    (variant("Stereo/EuRoC.yaml", "c_rgbd_from_stereo", append: ["RGBD.DepthMapFactor: 1.0", "Stereo.b: 0.11"]), 2,
     "EuRoC stereo file as RGB-D (pinhole, distortion kept, no undistort flag)"),
    (variant("Stereo-Inertial/TUM-VI.yaml", "c_tumvi_noover2", remove: ["Camera2.overlappingEnd"]), 4,
     "TUM-VI KB8 stereo-inertial, no Camera2.overlappingEnd (stops)"),
    (variant("Stereo-Inertial/TUM-VI.yaml", "c_tumvi_overlap_mono", remove: ["Camera1.overlapping", "Camera2.overlapping"]), 3,
     "TUM-VI stereo-inertial file as IMU_MONOCULAR without overlap keys (not read)"),
]
// sensors other than the natural one
settingsCases.append((examples + "/Stereo-Inertial/TUM-VI.yaml", 1, "Stereo-Inertial/TUM-VI.yaml as STEREO"))
settingsCases.append((examples + "/Stereo-Inertial/TUM-VI.yaml", 0, "Stereo-Inertial/TUM-VI.yaml as MONOCULAR"))
settingsCases.append((examples + "/Stereo-Inertial/EuRoC.yaml", 0, "Stereo-Inertial/EuRoC.yaml as MONOCULAR"))
settingsCases.append((examples + "/Stereo-Inertial/EuRoC.yaml", 3, "Stereo-Inertial/EuRoC.yaml as IMU_MONOCULAR"))
settingsCases.append((examples + "/RGB-D-Inertial/RealSense_D435i.yaml", 2, "RGB-D-Inertial/RealSense_D435i.yaml as RGBD"))
settingsCases.append((examples + "/RGB-D/TUM1.yaml", 3, "RGB-D/TUM1.yaml as IMU_MONOCULAR (stops: no IMU keys)"))
// our recordings (code/runs): the files of the 16 regression runs
let recs = ((try? FileManager.default.contentsOfDirectory(atPath: runsDir)) ?? []).sorted()
for r in recs where FileManager.default.fileExists(atPath: runsDir + "/" + r + "/orbslam3.yaml") {
    for sensor in [0, 3, 1] {
        settingsCases.append((runsDir + "/" + r + "/orbslam3.yaml", sensor,
                              "runs/\(r)/orbslam3.yaml" + (sensor == 1 ? " (stops: no Camera2)" : "")))
    }
}
// extra directories: every yaml as MONOCULAR, STEREO and IMU_MONOCULAR, IMU_STEREO (stops where the C++ stops)
for d in extraDirs {
    let names = ((try? FileManager.default.contentsOfDirectory(atPath: d)) ?? []).filter { $0.hasSuffix(".yaml") }.sorted()
    for n in names {
        for sensor in [0, 1, 3, 4] {
            settingsCases.append((d + "/" + n, sensor, URL(fileURLWithPath: d).lastPathComponent + "/" + n))
        }
    }
}

var nSettingsOK = 0, nAbortOK = 0, nMaps = 0
for (yaml, sensor, label) in settingsCases {
    let ot = tmp("set_o.txt"), ob = tmp("set_o.bin")
    let rc = run(oracle, ["settings", yaml, String(sensor), ot, ob])
    // the cases say what they test: "(stops" in the label = the C++ must stop; a recording's file as
    // MONOCULAR / IMU_MONOCULAR and the variants without it must load (so a variant cannot silently
    // test nothing)
    let mustStop = label.contains("(stops")
    let mustLoad = !mustStop && (label.hasPrefix("runs/") || label.contains(", ") || label.contains(" as "))
    report(!(mustStop && rc == 0), "\(label) (sensor \(sensor)): expected the C++ to stop, it loads")
    report(!(mustLoad && rc != 0), "\(label) (sensor \(sensor)): expected the C++ to load, it stops (status \(rc))")
    if rc != 0 {
        print("  stops in the C++ (status \(rc)): \(label) (sensor \(sensor))")
        let a = run(selfPath, ["classload", yaml, String(sensor)])
        report(a != 0, "\(label) (sensor \(sensor)): the C++ stops (status \(rc)) but ORB_SLAM3.Settings does not")
        if a != 0 { nAbortOK += 1 }
        continue
    }
    let (s, i0, i1) = silenced { loadClass(yaml, sensor) }
    let w = dumpClass(s, i0, i1)
    let orec = (try? String(contentsOfFile: ot, encoding: .utf8))!.split(separator: "\n").map(String.init)
    var ok = orec.count == w.lines.count
    if ok {
        for (a, b) in zip(orec, w.lines) where a != b {
            ok = false
            print("  \(label) (\(sensor)): C++   \(a.prefix(240))\n  \(label) (\(sensor)): class \(b.prefix(240))")
        }
    } else {
        print("  \(label) (\(sensor)): \(orec.count) records in C++, \(w.lines.count) from the class")
    }
    let obin = mapData(ob)
    if obin != w.bin {
        ok = false
        var recsO = readRecords(ot)
        for k in recsO.indices where recsO[k].tag.hasPrefix("M") && recsO[k].tag.count == 3 {
            let m = recsO[k].mat()
            let r = s.rectification()!
            let mine = ["M1L": r.M1l, "M2L": r.M2l, "M1R": r.M1r][recsO[k].tag] ?? r.M2r
            let dd = mapDiff(floats(obin, m), mine)
            print("  \(label): \(recsO[k].tag) \(dd.count) floats differ, largest difference \(dd.maxAbs)")
        }
    }
    if s.rectification() != nil { nMaps += 1 }
    report(ok, "\(label) (sensor \(sensor))")
    if ok { nSettingsOK += 1 }
}
print("Settings (class): \(settingsCases.count) cases, \(nSettingsOK) identical to the C++ (\(nMaps) with rectification maps), " +
      "\(nAbortOK) stop in the C++ and the class")

// MARK: 2. EuRoC frames rectified with the class's maps

for (seq, yamlRel, sensor) in [("MH_01_easy", "Stereo/EuRoC.yaml", 1), ("V1_01_easy", "Stereo-Inertial/EuRoC.yaml", 4)] {
    let mav0 = euroc + "/" + seq + "/mav0"
    let yaml = examples + "/" + yamlRel
    let et = tmp("euroc.txt"), eb = tmp("euroc.bin")
    if run(oracle, ["euroc", mav0, yaml, String(sensor), String(nFrames), et, eb]) != 0 { fail("oracle euroc \(seq) failed") }
    let bin = mapData(eb)
    let (s, _, _) = silenced { loadClass(yaml, sensor) }
    guard s.needToRectify(), let rect = s.rectification() else { fail("\(yamlRel): no rectification in ORB_SLAM3.Settings") }
    var nFr = 0, nFrOK = 0, nDiffPix = 0, maxPix = 0
    for var r in readRecords(et) where r.tag == "FRAME" {
        let nameHex = String(r.tok[0])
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
    print("EuRoC \(seq) (sensor \(sensor), maps of ORB_SLAM3.Settings): \(nFrOK)/\(nFr) stereo pairs identical")
}

// MARK: 3. cameras across models

do {
    let mt = tmp("mixed.txt")
    let id0 = GeometricCamera.nNextId
    let pin = Pinhole([458.654, 457.296, 367.215, 248.375])
    let pinCopy = Pinhole(pin)
    let kb = KannalaBrandt8([190.97847715128717, 190.9733070521226, 254.93170605935475, 256.8974428996504,
                             0.0034823894022493434, 0.0007150348452162257, -0.0020532361418706202,
                             0.00020293673591811182])
    let kbDefault = KannalaBrandt8()
    let kbPrec = KannalaBrandt8(kb.mvParameters, 1e-4)
    let kbCopy = KannalaBrandt8(kb)
    if run(oracle, ["mixed", String(nMixed), mt]) != 0 { fail("oracle mixed failed") }
    var n = 0, nOK = 0, nTrue = 0, nTri = 0
    for line in (try? String(contentsOfFile: mt, encoding: .utf8))!.split(separator: "\n") {
        var r = Record(line)
        if r.tag == "IDS" {
            let w = Writer(); w.tag("IDS")
            for c in [pin, pinCopy, kb, kbDefault, kbPrec, kbCopy] as [GeometricCamera] { w.i(c.GetId() - id0) }
            w.i(GeometricCamera.nNextId - id0)
            w.i(kbDefault.size()); w.i(kbDefault.mvLappingArea.count); w.i(kbCopy.mvLappingArea.count)
            w.i(kbCopy.mvLappingArea[0]); w.i(kbCopy.mvLappingArea[1]); w.f(kbCopy.GetPrecision())
            w.b(pin.IsEqual(kb)); w.b(kb.IsEqual(pin)); w.b(pin.IsEqual(pinCopy)); w.b(kb.IsEqual(kbCopy)); w.b(kb.IsEqual(kbPrec))
            w.end()
            report(w.lines[0] == String(line), "camera ids / IsEqual across models:\n    C++   \(line)\n    Swift \(w.lines[0])")
            continue
        }
        guard r.tag == "MIX" else { continue }
        let kind = r.i()
        let c1: GeometricCamera = kind == 0 ? pin : kb
        let c2: GeometricCamera = kind == 0 ? kb : pin
        let k1 = ORBKeyPoint(x: r.f(), y: r.f(), angle: -1, octave: 0, response: 0, size: 1)
        let k2 = ORBKeyPoint(x: r.f(), y: r.f(), angle: -1, octave: 0, response: 0, size: 1)
        var R12 = Matrix3f()
        for rr in 0..<3 { for cc in 0..<3 { R12[r: rr, c: cc] = r.f() } }
        let t12 = Vector3f(r.f(), r.f(), r.f())
        let sl = r.f(), un = r.f()
        let w = Writer(); w.tag("")
        let ec = c1.epipolarConstrain(c2, k1, k2, R12, t12, sl, un)
        w.b(ec)
        if ec { nTrue += 1 }
        if kind == 1 {
            var p3D = Vector3f(repeating: -7777)
            let z = kb.TriangulateMatches(c2, k1, k2, R12, t12, sl, un, &p3D)
            w.f(z); w.f(p3D.x); w.f(p3D.y); w.f(p3D.z)
            if z > 0 { nTri += 1 }
        }
        let expect = r.tok[r.p...].joined(separator: " ")
        let mine = String(w.cur.dropFirst())
        n += 1
        if expect == mine { nOK += 1 } else if n - nOK <= 8 {
            print("  mixed case \(n) (kind \(kind)): C++ \(expect)  Swift \(mine)")
        }
    }
    report(nOK == n && n == nMixed, "cameras across models: \(n - nOK) of \(n) differ")
    print("Cameras across models: \(nOK)/\(n) identical (epipolarConstrain true \(nTrue), KB8-Pinhole triangulated \(nTri))")
}

for p in Set(created) { try? FileManager.default.removeItem(atPath: p) }
print(failures == 0 ? "ALL IDENTICAL" : "\(failures) FAILURES")
exit(failures == 0 ? 0 : 1)
