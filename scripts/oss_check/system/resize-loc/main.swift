//
//  main.swift (scripts/oss_check/system/resize-loc)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), two parts of System.TrackMonocular
//  added at the gate of layer 2 (4 Dec 2026): the image resize of Settings (Camera.newWidth / newHeight) and
//  the localisation-mode block (E7). See README.md.
//
//  resize <voc> <yaml> <cam0/data> <timestamps> <n> <out>
//      System.TrackMonocular on the first n frames (MONOCULAR), one line per frame as oracle.cpp:
//      <k> <N> <fnv> of GetTrackedKeyPointsUn().
//  loc <voc> <yaml> <cam0/data> <timestamps> <n> <on> <off> system|manual <out>
//      MONOCULAR, localisation-only mode from frame <on> to frame <off>:
//      system: System.ActivateLocalizationMode() before frame <on>, DeactivateLocalizationMode() before <off>
//              (the System block does the switch inside TrackMonocular);
//      manual: the steps System::Track* does, by hand before TrackMonocular (as scripts/oss_check/tracking
//              ext/main.swift runFull did before System had them): RequestStop, InformOnlyTracking(true);
//              InformOnlyTracking(false), Release.
//      One line per frame: state, keyframes / map points of the current map, KeyFrame.nNextId, mapper
//      stopped, mbOnlyTracking, the pose bits. The system variant also checks the behaviour and prints
//      "LOC BEHAVIOUR OK" or the violations.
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

func fail(_ message: String) -> Never {
    FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
    exit(1)
}

/// The PNG as 8-bit DeviceGray (scripts/oss_run/main.swift readGray).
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

func fnv(_ h0: UInt64, _ bits: UInt32) -> UInt64 {
    var h = h0
    for i in 0..<4 { h ^= UInt64((bits >> (8 * UInt32(i))) & 0xff); h = h &* 1099511628211 }
    return h
}

func frames(_ dir: String, _ tsFile: String, _ n: Int) -> [(String, Double)] {
    guard let text = try? String(contentsOfFile: tsFile, encoding: .utf8) else { fail("cannot read \(tsFile)") }
    var out: [(String, Double)] = []
    for line in text.split(whereSeparator: { $0.isNewline }) where !line.isEmpty {
        out.append((dir + "/" + line + ".png", Double(String(line))! / 1e9))
        if out.count == n { break }
    }
    return out
}

let a = CommandLine.arguments
if a.count < 2 { fail("usage: resize_loc_check resize|loc ...") }
var out = ""
switch a[1] {
case "resize":
    if a.count < 8 { fail("usage: resize_loc_check resize <voc> <yaml> <cam0/data> <timestamps> <n> <out>") }
    guard let slam = System(a[2], a[3], .MONOCULAR, false, options: ossEnvOptions) else { fail("System failed") }
    if !slam.settings_!.needToResize() { fail("the settings do not ask for a resize") }
    for (k, f) in frames(a[4], a[5], Int(a[6])!).enumerated() {
        guard let im = readGray(f.0) else { fail("cannot read \(f.0)") }
        _ = slam.TrackMonocular(im, f.1)
        let kps = slam.GetTrackedKeyPointsUn()
        var h: UInt64 = 1469598103934665603
        for kp in kps {
            h = fnv(h, kp.x.bitPattern); h = fnv(h, kp.y.bitPattern); h = fnv(h, kp.size.bitPattern)
            h = fnv(h, kp.angle.bitPattern); h = fnv(h, kp.response.bitPattern)
            h = fnv(h, UInt32(truncatingIfNeeded: Int32(kp.octave)))
        }
        out += "\(k) \(kps.count) \(String(format: "%016llx", h))\n"
    }
    slam.Shutdown()
    try? out.write(toFile: a[7], atomically: true, encoding: .utf8)
case "loc":
    if a.count < 11 { fail("usage: resize_loc_check loc <voc> <yaml> <cam0/data> <timestamps> <n> <on> <off> system|manual <out>") }
    let on = Int(a[7])!, off = Int(a[8])!, manual = a[9] == "manual"
    guard let slam = System(a[2], a[3], .MONOCULAR, false, options: ossEnvOptions) else { fail("System failed") }
    let tr = slam.mpTracker!, lm = slam.mpLocalMapper!, atlas = slam.mpAtlas!
    var violations: [String] = []
    var refKFs = -1, refMPs = -1, refNext = -1, refMap = -1
    var tracked = 0, locFrames = 0, keyframesAfterOff = 0
    for (k, f) in frames(a[4], a[5], Int(a[6])!).enumerated() {
        guard let im = readGray(f.0) else { fail("cannot read \(f.0)") }
        if k == on {
            if manual { lm.RequestStop(); tr.InformOnlyTracking(true) } else { slam.ActivateLocalizationMode() }
        }
        if k == off {
            if manual { tr.InformOnlyTracking(false); lm.Release() } else { slam.DeactivateLocalizationMode() }
        }
        let Tcw = slam.TrackMonocular(im, f.1)
        let pMap = atlas.GetCurrentMap()
        let t = Tcw.translation(), q = Tcw.unit_quaternion()
        out += "\(k) \(tr.mState.rawValue) \(pMap.KeyFramesInMap()) \(pMap.MapPointsInMap()) \(KeyFrame.nNextId) "
            + "\(lm.isStopped() ? 1 : 0) \(tr.mbOnlyTracking ? 1 : 0) "
            + [t.x, t.y, t.z, q.x, q.y, q.z, q.w].map { String(format: "%08x", $0.bitPattern) }.joined(separator: ",") + "\n"
        if k >= on && k < off {
            locFrames += 1
            if !tr.mbOnlyTracking { violations.append("k=\(k): mbOnlyTracking false") }
            if !lm.isStopped() { violations.append("k=\(k): mapper not stopped") }
            if pMap.GetId() != refMap || pMap.KeyFramesInMap() < refKFs || pMap.MapPointsInMap() < refMPs {
                // first frame, or a reset / new map (Track's LOST handling runs in this mode too, as in the C++)
                refMap = pMap.GetId(); refKFs = pMap.KeyFramesInMap(); refMPs = pMap.MapPointsInMap(); refNext = KeyFrame.nNextId
            } else {
                if pMap.KeyFramesInMap() > refKFs || KeyFrame.nNextId != refNext || lm.KeyframesInQueue() > 0 {
                    violations.append("k=\(k): keyframe created")
                    refKFs = pMap.KeyFramesInMap(); refNext = KeyFrame.nNextId
                }
                if pMap.MapPointsInMap() > refMPs {
                    violations.append("k=\(k): map points added"); refMPs = pMap.MapPointsInMap()
                }
            }
            if tr.mState == .OK { tracked += 1 }
        }
        if k >= off {
            if tr.mbOnlyTracking { violations.append("k=\(k): mbOnlyTracking still true") }
            if lm.isStopped() { violations.append("k=\(k): mapper still stopped") }
            if k == off { refNext = KeyFrame.nNextId } else if KeyFrame.nNextId > refNext { keyframesAfterOff = KeyFrame.nNextId - refNext }
        }
    }
    slam.Shutdown()
    try? out.write(toFile: a[10], atomically: true, encoding: .utf8)
    if !manual {
        print("loc frames \(locFrames), tracked OK \(tracked), keyframes created after the switch back: \(keyframesAfterOff)")
        for v in violations.prefix(10) { print("LOCVIOLATION " + v) }
        if keyframesAfterOff == 0 { violations.append("no keyframe after DeactivateLocalizationMode") }
        print(violations.isEmpty ? "LOC BEHAVIOUR OK" : "LOC BEHAVIOUR FAILED (\(violations.count))")
    }
default:
    fail("unknown mode \(a[1])")
}
