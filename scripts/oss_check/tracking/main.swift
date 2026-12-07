//
//  main.swift (oss_check/tracking)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), verification of the unit "tracking"
//
//  What is compared. OrbSlamSwift's Tracking (Tracking.swift) against the ORIGINAL C++
//  ORB_SLAM3::Tracking (src/Tracking.cc of the C++ ORB-SLAM3 build, ~/.orbslam3-upstream/src/ORB_SLAM3), both
//  driven through System::TrackMonocular on real recordings (code/runs/<rec>/euroc with their
//  orbslam3.yaml and the binary vocabulary), with the frames and IMU samples fed exactly as the
//  C++ runner mono_inertial.cpp + orbslam3_track feed them (oss_run does the same). Both sides
//  run with an INERT MAPPER: LocalMapping / LoopClosing exist and are wired as in System, but
//  their Run passes never happen (C++: the System's threads are finished and fresh, thread-less
//  objects replace them; only their ResetIfRequested runs, because Tracking's reset waits for it;
//  Swift: System.TrackMonocular without the LocalMapping.Run / LoopClosing.Run calls, the
//  reset runs inside the request as in the port). Keyframes are therefore queued but never
//  processed: no new map points, no IMU initialisation, no loop closing, and both runs are
//  deterministic. That exercises over a whole recording: the monocular initialisation
//  (MonocularInitialization, ReconstructWithTwoViews, CreateInitialMapMonocular with its global
//  BA and scaling), TrackReferenceKeyFrame, TrackWithMotionModel, TrackLocalMap (UpdateLocalMap,
//  UpdateLocalKeyFrames / Points, SearchLocalPoints, PoseOptimization), NeedNewKeyFrame,
//  CreateNewKeyFrame, Relocalization attempts, PreintegrateIMU / the IMU bookkeeping of the
//  inertial sensor, and the lost -> ResetActiveMap -> re-initialisation cycle.
//
//  After every processed frame both write the same text dump: state, frame pose, velocity model,
//  map / queue sizes, local keyframes, a hash of the local map points, every keypoint -> map point
//  match with its outlier flag, and (IMU) bias, velocity, both preintegrations and the IMU queue;
//  on each successful initialisation the whole initial map (keyframe poses, map point positions,
//  normals, distance bounds, observations). Floats and doubles are written as bit patterns, so the
//  dumps must be IDENTICAL. The oracle allocates keyframes and map points in creation order (see
//  oracle.cpp), so its pointer-ordered containers iterate in the id order the port uses; it prints
//  "ADDRORDER ok" after every frame when that holds (the Swift side prints ok by construction).
//  The initialisation summary (frame id, keyframes, map points, T21 = pose of the second
//  keyframe) of both is printed for every map that was initialised.
//
//  Modes "mono+" / "imu+" add emulated mapper / loop-closer effects, done identically on both
//  sides, to open the paths an inert mapper never reaches: after each initialisation the map's
//  keyframes go into the KeyFrameDatabase (Relocalization then finds candidates: SearchByBoW,
//  MLPnPsolver, the PoseOptimization / SearchByProjection rounds); with the IMU the keyframes get
//  a zero velocity, the map is marked IMU-initialised and changed, and UpdateFrameIMU(1, Bias(),
//  last KF) is called, as InitializeIMU does (so PredictStateIMU, TrackWithMotionModel's IMU
//  branch, PoseInertialOptimizationLastFrame, the IMU branches of UpdateLocalKeyFrames / NeedNewKeyFrame / CreateNewKeyFrame /
//  SearchLocalPoints and the IMU loss handling run), and every 7th frame of an IMU-initialised
//  map is a map change (IncreaseChangeIndex: PredictStateIMU's last-keyframe branch,
//  PoseInertialOptimizationLastKeyFrame). The emulated state is not physical; only equality counts.
//
//  Modes "mono-seq" / "imu-seq" (--mode seq; informational, not part of the pass criterion) run
//  the FULL pipeline on both sides in the port's sequential order: Swift System.TrackMonocular
//  with its LocalMapping.Run / LoopClosing.Run passes; C++ the System's own mapper and loop-closer
//  threads, waited for after every frame until both are idle, with the port's mbBadImu latch
//  (oracle.cpp). They are not expected to be bit-identical (PORTING.md section 8: the local BA's
//  Schur products and LAPACK in the inertial edges are not bit-exact), so the tool prints the
//  tracking statistics of both and the first frame whose state, pose bits or match list differ.
//  This separates differences caused by the sequential design (the threaded C++ runner's mapper
//  is busy part of the time) from differences in the translation.
//
//  Long frames. ORB-SLAM3's MLPnPsolver::iterate loops `while(mnIterations<mRansacMaxIts ||
//  nCurrentIterations<nIterations)`: past mRansacMaxIts every call runs 5 more rounds and returns
//  true (a refined pose) without bNoMore whenever a round finds a model, so Relocalization's
//  `while(nCandidates>0 && !bMatch)` retries a candidate whose pose never reaches 50 inliers until 5
//  rounds in a row find none (advio-15 mono+ frame 1159: 219,134 calls, 88 s C++; frame 1164 and
//  9559250e9a frame 383: not finished in 30 min). The port stops at mRansacMaxIts where upstream can loop without
//  end (hang guard, OrbSlamSwift/README.md "Guards"), so build.sh links every oracle with a copy of MLPnPsolver.cpp
//  carrying the same one-line change (relocfix/); tracking_oracle_upstream is the unmodified library.
//  Time limits: a program whose dump does not grow for --stall seconds (default 600), or that runs
//  longer than --timeout seconds (default 3600), is stopped. The dumps are then compared over the
//  frames both programs completed (a stopped program's last frame counts as incomplete). If only
//  the C++ was stopped and those frames are identical, the case passes "up to the C++ stop" (e.g.
//  the upstream oracle in a relocalisation that does not end); if the Swift side was stopped, the
//  case FAILS (inconclusive).
//
//  Drawer hooks (E13a): the dump line DRW is the pose Tracking last handed to the map drawer
//  (MapDrawer::SetCurrentCameraPose of Track and CreateInitialMapMonocular). The C++ System always creates a
//  MapDrawer; the Swift side creates one here as System::System does (the port's System does not yet).
//
//  Options: the Swift side reads OrbSlamOptions from the environment variable OSS_OPTIONS (comma-separated
//  names, as oss_run). With every option off (the default) it is the port compared with the
//  original C++.
//
//  Usage (build with build.sh):
//    tracking_check --oracle <tracking_oracle> --work <dir> [--runs <code/runs>] [--voc <ORBvoc.bin>]
//                   [--rec <name|folder>]... [--mode mono|imu|mono+|imu+|both|all] [--frames <n|0=all>]
//                   [--stall <seconds without dump progress, default 600>] [--timeout <seconds per program, default 3600>]
//  Default: the 8 recordings, all four modes (both = mono, imu), all frames. Pass: exit 0, "TRACKING CHECK PASSED".
//  (Internal: tracking_check --single <voc> <yaml> <euroc> <mode> <nframes> <dump> runs the
//  Swift side of one case in a fresh process, as the port's static ids and random state are
//  process-wide.)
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

// MARK: - helpers

func fail(_ message: String) -> Never {
    FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
    exit(2)
}

/// The PNG as 8-bit DeviceGray (as oss_run and mono_inertial.cpp readGray).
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

func F(_ f: Float) -> String { String(format: "%08x", f.bitPattern) }
func D(_ d: Double) -> String { String(format: "%016llx", d.bitPattern) }
func V3(_ v: Vector3f) -> String { F(v.x) + "," + F(v.y) + "," + F(v.z) }
func M3(_ m: Matrix3f) -> String {
    var parts: [String] = []
    for r in 0..<3 { for c in 0..<3 { parts.append(F(m[r: r, c: c])) } }
    return parts.joined(separator: ",")
}
func SE3(_ T: Sophus.SE3f) -> String {
    let q = T.unit_quaternion()
    return F(q.x) + "," + F(q.y) + "," + F(q.z) + "," + F(q.w) + "|" + V3(T.translation())
}
func fnv(_ h: UInt64, _ bytes: UnsafeRawBufferPointer) -> UInt64 {
    var h = h
    for c in bytes { h ^= UInt64(c); h = h &* 1099511628211 }
    return h
}
func bias(_ b: IMU.Bias) -> String {
    F(b.bax) + "," + F(b.bay) + "," + F(b.baz) + "," + F(b.bwx) + "," + F(b.bwy) + "," + F(b.bwz)
}
func preint(_ p: IMU.Preintegrated?) -> String {
    guard let p = p else { return "none" }
    // over the gap since a reset: undefined in the C++ (see oracle.cpp preint())
    if p.dT > 1e6 { return F(p.dT) + ";from-reset" }
    return F(p.dT) + ";" + M3(p.dR) + ";" + V3(p.dV) + ";" + V3(p.dP) + ";" + bias(p.b)
}

// MARK: - the Swift side of one case

func runSingle(_ voc: String, _ yaml: String, _ root: String, _ mode: String, _ nframes: Int, _ dumpPath: String) {
    let mono = mode == "mono" || mode == "mono+" || mode == "mono-seq"
    let seq = mode == "mono-seq" || mode == "imu-seq"
    let plus = mode == "mono+" || mode == "imu+"
    guard let stampText = try? String(contentsOfFile: root + "/timestamps.txt", encoding: .utf8) else {
        fail("no frames in \(root)")
    }
    let stamps: [Int64] = stampText.split(whereSeparator: { $0 == "\n" || $0 == " " || $0 == "\r" || $0 == "\t" })
        .compactMap { Int64($0) }
    var imu: [[Double]] = []
    if let imuText = try? String(contentsOfFile: root + "/mav0/imu0/data.csv", encoding: .utf8) {
        for line in imuText.split(separator: "\n", omittingEmptySubsequences: true) {
            if line.first == "#" { continue }
            let v = line.replacingOccurrences(of: ",", with: " ").split(separator: " ")
                .compactMap { Double($0.trimmingCharacters(in: .whitespacesAndNewlines)) }
            if v.count < 7 { continue }
            imu.append([v[0] * 1e-9, v[4], v[5], v[6], v[1], v[2], v[3]])
        }
    }
    if stamps.isEmpty || imu.isEmpty { fail("no frames or no IMU in \(root)") }

    // OrbSlamOptions from OSS_OPTIONS (as the runner oss_run). Default: every option off.
    var options = OrbSlamOptions()
    let unknownOptions = options.apply(ProcessInfo.processInfo.environment["OSS_OPTIONS"] ?? "")
    if !unknownOptions.isEmpty { fail("unknown OSS_OPTIONS \(unknownOptions)") }
    guard let slam = System(voc, yaml, mono ? .MONOCULAR : .IMU_MONOCULAR, false, options: options) else { fail("System failed") }
    let tr = slam.mpTracker!
    let atlas = slam.mpAtlas!
    let lm = slam.mpLocalMapper!
    // E13a: a map drawer as System::System creates one (the port's System does not create the drawers yet), so
    // that the MapDrawer::SetCurrentCameraPose hooks of Tracking are compared (DRW line). The frame drawer is not
    // set: FrameDrawer.Update is not translated yet (unit "system" / viewer).
    let drawer = MapDrawer(atlas, nil)
    tr.mpMapDrawer = drawer
    // MapDrawer::SetCurrentCameraPose stores Tcw.inverse() (upstream MapDrawer.cc). If the port's MapDrawer stores
    // Tcw itself (found 4 Dec 2026, a defect of MapDrawer.swift, not of Tracking), DRW prints the inverse of what it
    // holds (Sophus inverse, the same float operations as the C++), so that DRW still compares the poses Tracking
    // hands over; the probe below finds out which and says so.
    let probeTcw = Sophus.SE3f(Sophus.SO3f.exp(Vector3f(0.1, -0.2, 0.3)), Vector3f(1, 2, 3))
    drawer.SetCurrentCameraPose(probeTcw)
    let drawerStoresTcw = drawer.mCameraPose.translation() == probeTcw.translation()
    if drawerStoresTcw {
        FileHandle.standardError.write("NOTE: MapDrawer.SetCurrentCameraPose stores Tcw, the C++ stores Tcw.inverse() (MapDrawer.swift); DRW compares the inverse of what it holds\n".data(using: .utf8)!)
    }
    // Until Tracking calls SetCurrentCameraPose the drawer holds a sentinel (NaN translation, never a pose), printed
    // as the C++'s default-constructed mCameraPose (identity).
    let sentinelBits: UInt32 = 0x7fc0_1234
    drawer.mCameraPose = Sophus.SE3f(Sophus.SO3f(), Vector3f(Float(bitPattern: sentinelBits), 0, 0))
    func drawerTwc() -> Sophus.SE3f {
        let p = drawer.mCameraPose
        if p.translation().x.bitPattern == sentinelBits { return Sophus.SE3f() }
        return drawerStoresTcw ? p.inverse() : p
    }

    var out = ""
    out.reserveCapacity(1 << 20)
    let fh: FileHandle
    FileManager.default.createFile(atPath: dumpPath, contents: nil)
    guard let h = FileHandle(forWritingAtPath: dumpPath) else { fail("cannot write \(dumpPath)") }
    fh = h
    func flush() { fh.write(out.data(using: .utf8)!); out.removeAll(keepingCapacity: true) }

    /// System.TrackMonocular without the LocalMapping.Run / LoopClosing.Run passes (inert mapper).
    func trackInert(_ im: OrbGrayImage, _ t: Double, _ samples: [IMU.Point]) {
        if slam.mbReset {
            tr.Reset()
            slam.mbReset = false
            slam.mbResetActiveMap = false
        } else if slam.mbResetActiveMap {
            print("SYSTEM-> Reseting active map in monocular case")
            tr.ResetActiveMap()
            slam.mbResetActiveMap = false
        }
        if slam.mSensor == .IMU_MONOCULAR {
            for s in samples { tr.GrabImuData(s) }
        }
        _ = tr.GrabImageMonocular(im, t, "")
        slam.mTrackingState = tr.mState.rawValue
        slam.mTrackedMapPoints = tr.mCurrentFrame.mvpMapPoints
        slam.mTrackedKeyPointsUn = tr.mCurrentFrame.mvKeysUn
    }

    func dumpInit() {
        let pMap = atlas.GetCurrentMap()
        let kfs = pMap.GetAllKeyFrames().sorted { $0.mnId < $1.mnId }
        let mps = pMap.GetAllMapPoints().sorted { $0.mnId < $1.mnId }
        out += "INIT frame=\(tr.mCurrentFrame.mnId) kfs=\(kfs.count) mps=\(mps.count)\n"
        for k in kfs { out += " KF \(k.mnId) frame=\(k.mnFrameId) pose=\(SE3(k.GetPose()))\n" }
        for p in mps {
            out += " PT \(p.mnId) x=\(V3(p.GetWorldPos())) n=\(V3(p.GetNormal())) d=\(F(p.GetMinDistanceInvariance())),\(F(p.GetMaxDistanceInvariance())) obs=\(p.Observations())\n"
        }
    }

    func dumpFrame(_ k: Int, _ imgHash: UInt64) {
        let f = tr.mCurrentFrame
        let pMap = atlas.GetCurrentMap()
        out += "FRAME k=\(k) id=\(f.mnId) t=\(D(f.mTimeStamp)) img=\(String(format: "%016llx", imgHash))\n"
        out += " S st=\(tr.mState.rawValue) lps=\(tr.mLastProcessedState.rawValue) ready=\(tr.mbReadyToInitializate ? 1 : 0) inl=\(tr.mnMatchesInliers) vel=\(tr.mbVelocity ? 1 : 0) V=\(SE3(tr.mVelocity))\n"
        out += " P set=\(f.isSet() ? 1 : 0) pose=\(SE3(f.GetPose())) N=\(f.N)\n"
        out += " DRW \(SE3(drawerTwc()))\n"
        out += " MAP maps=\(atlas.GetAllMaps().count) kfs=\(pMap.KeyFramesInMap()) mps=\(pMap.MapPointsInMap()) q=\(lm.KeyframesInQueue()) ref=\(tr.mpReferenceKF?.mnId ?? -1) last=\(tr.mpLastKeyFrame?.mnId ?? -1) lastKFid=\(tr.mnLastKeyFrameId) nrel=\(tr.mlRelativeFramePoses.count) nlost=\(tr.mlbLost.count) first=\(tr.mnFirstFrameId) init=\(tr.mnInitialFrameId) reloc=\(tr.mnLastRelocFrameId)\n"
        out += " LKF" + tr.mvpLocalKeyFrames.map { " \($0.mnId)" }.joined() + "\n"
        var h: UInt64 = 1469598103934665603
        for p in tr.mvpLocalMapPoints {
            var id = UInt64(p.mnId)
            h = withUnsafeBytes(of: &id) { fnv(h, $0) }
        }
        out += " LMP n=\(tr.mvpLocalMapPoints.count) h=\(String(format: "%016llx", h))\n"
        var s = " MP"
        var n = 0
        for i in 0..<min(f.N, f.mvpMapPoints.count) {
            guard let p = f.mvpMapPoints[i] else { continue }
            n += 1
            s += " \(i):\(p.mnId)" + (f.mvbOutlier[i] ? "o" : "")
        }
        out += " MPN \(n)\n" + s + "\n"
        if !mono {
            // v only with a velocity (the C++ leaves mVw uninitialised otherwise, see oracle.cpp).
            out += " IMU b=\(bias(f.mImuBias)) pb=\(bias(f.mPredBias)) hv=\(f.HasVelocity() ? 1 : 0) v=\(f.HasVelocity() ? V3(f.GetVelocity()) : "-")\n"
            out += " PF \(preint(f.mpImuPreintegratedFrame))\n"
            out += " PK \(preint(tr.mpImuPreintegratedFromLastKF))\n"
            out += " QI \(tr.mlQueueImuData.count)\n"
        }
        out += " ADDRORDER ok\n"
    }

    var next = 0
    while next < imu.count && imu[next][0] <= Double(stamps[0]) * 1e-9 { next += 1 }
    if next > 0 { next -= 1 }
    var held: [IMU.Point] = []
    var started = false
    let total = (nframes > 0 && nframes < stamps.count) ? nframes : stamps.count
    for k in 0..<total {
        guard let im = readGray(root + "/mav0/cam0/data/\(stamps[k]).png") else { fail("cannot read image \(stamps[k])") }
        let imgHash = im.pixels.withUnsafeBytes { fnv(1469598103934665603, $0) }
        let t = Double(stamps[k]) * 1e-9
        var samples: [IMU.Point] = []
        if k > 0 {
            while next < imu.count && imu[next][0] <= t {
                let s = imu[next]
                if !mono { samples.append(IMU.Point(Float(s[1]), Float(s[2]), Float(s[3]), Float(s[4]), Float(s[5]), Float(s[6]), s[0])) }
                next += 1
            }
        }
        if !mono {
            held.append(contentsOf: samples)
            if started && held.count < 2 { out += "SKIP k=\(k)\n"; continue }
            samples = held
            held.removeAll()
            started = true
        }
        if seq {
            _ = slam.TrackMonocular(im, t, samples)  // with the LocalMapping / LoopClosing passes
        } else {
            trackInert(im, t, samples)
        }
        let initNow = tr.mLastProcessedState == .NOT_INITIALIZED && tr.mState == .OK
        if initNow { dumpInit() }
        dumpFrame(k, imgHash)
        if plus {
            // Emulated mapper / loop-closer effects (identical in oracle.cpp), see the header.
            let pMap = atlas.GetCurrentMap()
            if initNow {
                let kfs = pMap.GetAllKeyFrames().sorted { $0.mnId < $1.mnId }
                for pKF in kfs { slam.mpKeyFrameDatabase!.add(pKF) }
                if !mono {
                    for pKF in kfs { pKF.SetVelocity(Vector3f(repeating: 0)) }
                    pMap.SetImuInitialized()
                    pMap.IncreaseChangeIndex()
                    tr.UpdateFrameIMU(1.0, IMU.Bias(), tr.mpLastKeyFrame!)
                    out += "EMU imu-initialised\n"
                }
            }
            if !mono && pMap.isImuInitialized() && k % 7 == 0 {
                pMap.IncreaseChangeIndex()
                out += "EMU map-changed\n"
            }
        }
        flush()  // per frame: the check judges a stalled run by its last complete frame
    }
    out += "END addr_violations=0\n"
    flush()
    fh.closeFile()
}

// MARK: - comparison

struct InitSummary { var frame = ""; var kfs = 0; var mps = 0; var T21: [Float] = [] }

func initSummaries(_ lines: [Substring]) -> [InitSummary] {
    var res: [InitSummary] = []
    var i = 0
    while i < lines.count {
        if lines[i].hasPrefix("INIT ") {
            var s = InitSummary()
            for tok in lines[i].split(separator: " ") {
                if tok.hasPrefix("frame=") { s.frame = String(tok.dropFirst(6)) }
                if tok.hasPrefix("kfs=") { s.kfs = Int(tok.dropFirst(4)) ?? 0 }
                if tok.hasPrefix("mps=") { s.mps = Int(tok.dropFirst(4)) ?? 0 }
            }
            // T21: the pose of the second keyframe (the last KF line of the block).
            var j = i + 1
            while j < lines.count && lines[j].hasPrefix(" KF ") {
                if let r = lines[j].range(of: "pose=") {
                    let vals = lines[j][r.upperBound...].replacingOccurrences(of: "|", with: ",").split(separator: ",")
                    s.T21 = vals.compactMap { UInt32($0, radix: 16).map { Float(bitPattern: $0) } }
                }
                j += 1
            }
            res.append(s)
            i = j
        } else {
            i += 1
        }
    }
    return res
}

/// The first `frames` frame blocks of a dump (the lines before its (frames+1)-th FRAME line).
func firstFrames(_ l: [Substring], _ frames: Int) -> [Substring] {
    var n = 0
    for (i, x) in l.enumerated() where x.hasPrefix("FRAME ") {
        if n == frames { return Array(l[..<i]) }
        n += 1
    }
    return l
}

/// Compares two dumps; with `upToFrames` only their first upToFrames frame blocks (a stopped run).
func compare(_ cppPath: String, _ swiftPath: String, _ label: String, upToFrames: Int? = nil) -> Bool {
    guard let a = try? String(contentsOfFile: cppPath, encoding: .utf8),
          let b = try? String(contentsOfFile: swiftPath, encoding: .utf8) else {
        print("[\(label)] FAIL: missing dump"); return false
    }
    var la = a.split(separator: "\n", omittingEmptySubsequences: false)
    var lb = b.split(separator: "\n", omittingEmptySubsequences: false)
    if let k = upToFrames { la = firstFrames(la, k); lb = firstFrames(lb, k) }
    let ia = initSummaries(la), ib = initSummaries(lb)
    // One line per initialisation for the first three, then a summary of all of them.
    var sameInits = 0
    var maxRel: Float = 0
    for (n, s) in ia.enumerated() {
        var line = "[\(label)] init \(n + 1): C++ frame \(s.frame), \(s.kfs) KFs, \(s.mps) MPs"
        if n < ib.count {
            let t = ib[n]
            var rel: Float = 0
            if s.T21.count == 7 && t.T21.count == 7 {
                var num: Float = 0, den: Float = 0
                for q in 0..<7 { num = max(num, abs(s.T21[q] - t.T21[q])); den = max(den, abs(s.T21[q])) }
                rel = den > 0 ? num / den : num
            } else if s.T21.count != t.T21.count {
                rel = .infinity
            }
            maxRel = max(maxRel, rel)
            if s.frame == t.frame && s.kfs == t.kfs && s.mps == t.mps && rel == 0 { sameInits += 1 }
            line += " | Swift frame \(t.frame), \(t.kfs) KFs, \(t.mps) MPs | T21 max rel diff \(rel)"
        } else {
            line += " | Swift: no such initialisation"
        }
        if n < 3 || !(n < ib.count && line.contains("frame \(s.frame), \(s.kfs) KFs, \(s.mps) MPs | Swift frame \(s.frame), \(s.kfs) KFs, \(s.mps) MPs")) { print(line) }
    }
    print("[\(label)] initialisations: C++ \(ia.count), Swift \(ib.count), identical (frame, KFs, MPs, T21 bits) \(sameInits), max T21 rel diff \(maxRel)")
    if ib.count > ia.count { print("[\(label)] Swift has \(ib.count - ia.count) more initialisations than C++") }
    let addr = la.filter { $0.hasPrefix(" ADDRORDER ") && $0 != " ADDRORDER ok" }.count
    if addr > 0 { print("[\(label)] C++ address order != id order on \(addr) frames (oracle allocation problem)") }
    var diffs = 0
    var first = -1
    for i in 0..<max(la.count, lb.count) {
        let x = i < la.count ? la[i] : "<eof>"
        let y = i < lb.count ? lb[i] : "<eof>"
        if x != y { diffs += 1; if first < 0 { first = i } }
    }
    let frames = la.filter { $0.hasPrefix("FRAME ") }.count
    if diffs == 0 && addr == 0 {
        print("[\(label)] IDENTICAL: \(la.count) lines, \(frames) frames\(upToFrames == nil ? "" : " (the frames both programs completed)")")
        return true
    }
    print("[\(label)] DIFFERENT: \(diffs) of \(max(la.count, lb.count)) lines differ, first at line \(first + 1)")
    if first >= 0 {
        var fr = first
        while fr > 0 && !la[fr].hasPrefix("FRAME") && !la[fr].hasPrefix("INIT") { fr -= 1 }
        print("   at \(la[fr].prefix(60))")
        let x = first < la.count ? la[first] : "<eof>"
        let y = first < lb.count ? lb[first] : "<eof>"
        print("   C++  : \(x.prefix(400))")
        print("   Swift: \(y.prefix(400))")
    }
    return false
}

/// Seq modes: tracking state statistics of both runs and the first frame whose state, pose or
/// match list differs.
func seqSummary(_ cppPath: String, _ swiftPath: String, _ label: String) {
    func frames(_ path: String) -> [(k: String, st: String, pose: String, mps: String, map: String)] {
        guard let t = try? String(contentsOfFile: path, encoding: .utf8) else { return [] }
        var res: [(String, String, String, String, String)] = []
        var cur: (String, String, String, String, String)? = nil
        for l in t.split(separator: "\n") {
            if l.hasPrefix("FRAME ") {
                if let c = cur { res.append(c) }
                cur = (String(l.split(separator: " ")[1]), "", "", "", "")
            } else if l.hasPrefix(" S ") { cur?.1 = String(l.split(separator: " ")[1]) }
            else if l.hasPrefix(" P ") { cur?.2 = String(l) }
            else if l.hasPrefix(" MP") && !l.hasPrefix(" MPN") { cur?.3 = String(l) }
            else if l.hasPrefix(" MAP ") { cur?.4 = String(l) }
        }
        if let c = cur { res.append(c) }
        return res
    }
    let a = frames(cppPath), b = frames(swiftPath)
    func stats(_ f: [(k: String, st: String, pose: String, mps: String, map: String)], _ path: String) -> String {
        let ok = f.filter { $0.st == "st=2" }.count
        let inits = ((try? String(contentsOfFile: path, encoding: .utf8)) ?? "").components(separatedBy: "\nINIT ").count - 1
        return "OK \(ok)/\(f.count), initialisations \(inits), last \(f.last?.map.split(separator: " ").prefix(4).joined(separator: " ") ?? "-")"
    }
    print("[\(label)] C++ seq:   \(stats(a, cppPath))")
    print("[\(label)] Swift seq: \(stats(b, swiftPath))")
    var firstState = -1, firstPose = -1, firstMatch = -1
    for i in 0..<min(a.count, b.count) {
        if firstState < 0 && a[i].st != b[i].st { firstState = i }
        if firstPose < 0 && a[i].pose != b[i].pose { firstPose = i }
        if firstMatch < 0 && a[i].mps != b[i].mps { firstMatch = i }
    }
    func k(_ i: Int) -> String { i < 0 ? "none" : a[i].k }
    print("[\(label)] first frame with a different state: \(k(firstState)), pose bits: \(k(firstPose)), match list: \(k(firstMatch))")
}

// MARK: - main

let args = CommandLine.arguments
if args.count >= 8 && args[1] == "--single" {
    runSingle(args[2], args[3], args[4], args[5], Int(args[6]) ?? 0, args[7])
    exit(0)
}

var oracle = "", work = "", voc = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../vocabulary/ORBvoc.bin").standardized.path
var runs = ""
var recs: [String] = []
var modes = ["mono", "imu", "mono+", "imu+"]
var nframes = 0
var stallSeconds: Double = 600
var timeoutSeconds: Double = 3600
var i = 1
while i < args.count {
    let a = args[i]
    func val() -> String { i += 1; if i >= args.count { fail("missing value for \(a)") }; return args[i] }
    switch a {
    case "--oracle": oracle = val()
    case "--work": work = val()
    case "--voc": voc = val()
    case "--runs": runs = val()
    case "--rec": recs.append(val())
    case "--mode":
        let m = val()
        modes = m == "all" ? ["mono", "imu", "mono+", "imu+"] : m == "both" ? ["mono", "imu"] : m == "seq" ? ["mono-seq", "imu-seq"] : [m]
    case "--frames": nframes = Int(val()) ?? 0
    case "--stall": stallSeconds = Double(val()) ?? 600
    case "--timeout": timeoutSeconds = Double(val()) ?? 3600
    default: fail("unknown option \(a)")
    }
    i += 1
}
if oracle.isEmpty || work.isEmpty { fail("usage: tracking_check --oracle <tracking_oracle> --work <dir> [--runs <code/runs>] [--voc <ORBvoc.bin>] [--rec <name>]... [--mode mono|imu|mono+|imu+|mono-seq|imu-seq|both|all|seq] [--frames <n>] [--stall <s>] [--timeout <s>]") }
if recs.isEmpty { recs = ["advio-15", "iphone-lego1", "iphone-lego2", "iphone-lego3", "iphone-pots1", "iphone-pots2", "9559250e9a", "76f5cdbb01"] }
try? FileManager.default.createDirectory(atPath: work, withIntermediateDirectories: true)
let me = URL(fileURLWithPath: args[0]).path

/// Runs exe; returns its exit status, or -1 if it was stopped (dump stalled for stallSeconds, or it ran
/// longer than timeoutSeconds).
func run(_ exe: String, _ arguments: [String], _ log: String, _ dump: String) -> Int32 {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: exe)
    p.arguments = arguments
    FileManager.default.createFile(atPath: log, contents: nil)
    let fh = FileHandle(forWritingAtPath: log)
    p.standardOutput = fh
    p.standardError = fh
    do { try p.run() } catch { fail("cannot run \(exe): \(error)") }
    // Stall watch and time limit (see the header, "Long frames"): a run whose dump has not grown for
    // `stallSeconds`, or that has run for `timeoutSeconds`, is stopped (SIGTERM, then SIGKILL).
    var lastSize: UInt64 = 0
    let start = Date()
    var lastChange = start
    var stalled = false
    while p.isRunning {
        usleep(500_000)
        let size = ((try? FileManager.default.attributesOfItem(atPath: dump))?[.size] as? NSNumber)?.uint64Value ?? 0
        if size != lastSize { lastSize = size; lastChange = Date() }
        if Date().timeIntervalSince(lastChange) > stallSeconds || Date().timeIntervalSince(start) > timeoutSeconds {
            stalled = true
            p.terminate()
            for _ in 0..<20 where p.isRunning { usleep(250_000) }
            if p.isRunning { kill(p.processIdentifier, SIGKILL) }
            break
        }
    }
    p.waitUntilExit()
    fh?.closeFile()
    return stalled ? -1 : p.terminationStatus
}

var allOK = true
var partial: [String] = []
for rec in recs {
    let folder = rec.contains("/") ? rec : runs + "/" + rec
    let name = URL(fileURLWithPath: folder).lastPathComponent
    let yaml = folder + "/orbslam3.yaml", root = folder + "/euroc"
    for mode in modes {
        let label = "\(name) \(mode)"
        let cpp = "\(work)/\(name)_\(mode)_cpp.txt", sw = "\(work)/\(name)_\(mode)_swift.txt"
        let t0 = Date()
        let rc = run(oracle, [voc, yaml, root, mode, String(nframes), cpp], "\(work)/\(name)_\(mode)_cpp.log", cpp)
        let t1 = Date()
        let rs = run(me, ["--single", voc, yaml, root, mode, String(nframes), sw], "\(work)/\(name)_\(mode)_swift.log", sw)
        let t2 = Date()
        print(String(format: "[%@] C++ %.1f s (exit %d), Swift %.1f s (exit %d)", label, t1.timeIntervalSince(t0), rc,
                     t2.timeIntervalSince(t1), rs))
        if rc == -1 || rs == -1 {
            // Compare the frames both completed; a stopped program's last frame block may be incomplete.
            func frameCount(_ path: String) -> Int {
                ((try? String(contentsOfFile: path, encoding: .utf8)) ?? "").split(separator: "\n").filter { $0.hasPrefix("FRAME ") }.count
            }
            let fc = frameCount(cpp) - (rc == -1 ? 1 : 0), fs = frameCount(sw) - (rs == -1 ? 1 : 0)
            let k = max(0, min(fc, fs))
            print("[\(label)] STOPPED: C++ \(rc == -1 ? "yes" : "no"), Swift \(rs == -1 ? "yes" : "no") (no dump progress for \(Int(stallSeconds)) s or longer than \(Int(timeoutSeconds)) s); comparing the first \(k) frames")
            let same = compare(cpp, sw, label, upToFrames: k)
            if rs == -1 || rc != -1 || !same || k == 0 {
                print("[\(label)] " + (!same ? "FAIL: the dumps differ before the stop"
                                         : "INCONCLUSIVE: rerun with a larger --stall / --timeout"))
                allOK = false
            } else {
                print("[\(label)] PASSED UP TO THE C++ STOP: identical over the \(k) frames the C++ completed; the Swift side finished")
                partial.append(label)
            }
            continue
        }
        if rc != 0 || rs != 0 { print("[\(label)] FAIL: a program crashed (see the logs in \(work))"); allOK = false; continue }
        if mode.hasSuffix("-seq") {
            // Informational: the full pipeline is not expected to be bit-identical.
            _ = compare(cpp, sw, label)
            seqSummary(cpp, sw, label)
        } else if !compare(cpp, sw, label) { allOK = false }
    }
}
print(allOK ? "TRACKING CHECK PASSED" + (partial.isEmpty ? "" : " (compared up to the C++ stop: \(partial.joined(separator: ", ")))")
     : "TRACKING CHECK FAILED")
exit(allOK ? 0 : 1)
