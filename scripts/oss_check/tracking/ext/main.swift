//
//  main.swift (oss_check/tracking/ext)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), verification of the unit "tracking", extensions
//
//  What is compared. OrbSlamSwift's Tracking (Tracking.swift, TrackingStereo.swift) for the sensors
//  STEREO, IMU_STEREO (pinhole rectified: EuRoC; two KannalaBrandt8 cameras: TUM-VI), RGBD and IMU_RGBD
//  (TUM RGB-D) against the ORIGINAL C++ ORB_SLAM3::Tracking driven through the original
//  System::TrackStereo / TrackRGBD (ext/oracle.cpp), on the first frames (default 300) of the datasets in
//  ~/.orbslam3-upstream/datasets, with the frames and IMU samples the reference example programs hand over
//  (the oracle writes them into a plan file that both sides read). The Swift side does what
//  System::TrackStereo / TrackRGBD do before GrabImageStereo / GrabImageRGBD (System.TrackStereo /
//  TrackRGBD of the port belong to the unit "system"): rectification with Settings' maps
//  (cvRemapLinear8u), the reset checks, GrabImuData. Mapper and loop closer are inert on both sides
//  (see oracle.cpp: "inert", "plus" with ProcessNewKeyFrame + KeyFrameDatabase + IMU emulation, "loc" =
//  plus with localisation-only mode from a given frame). After every frame both write the same dump
//  (state, pose, stereo / depth arrays as hashes of their bits, map and queue sizes, the next keyframe /
//  map point ids, local keyframes, local map points, every keypoint -> map point match with outlier flag
//  and the positions of the matched points, IMU bias / velocity / preintegrations, a hash of the whole
//  current map: every keyframe pose and every map point position, normal, distance bounds, observations);
//  floats as bit patterns: the dumps must be IDENTICAL. The rectified images are hashed on both sides
//  (rect=), so a difference there points at the rectification, not at Tracking.
//
//  The dump line DRW is the map drawer's pose (MapDrawer::SetCurrentCameraPose of Track and
//  StereoInitialization, E13a); the Swift side creates the MapDrawer as System::System does.
//
//  In "loc" mode the Swift side also checks the behaviour of localisation-only mode: after the switch no
//  keyframe and no map point is added to the map (counts and next ids unchanged, except the temporary
//  visual-odometry points of UpdateLastFrame, which take map point ids and are deleted), and every
//  frame tracked OK has a pose.
//
//  Options (OrbSlamOptions) can be given to the Swift side with --options (e.g. registerTimes: the dumps
//  must stay identical; the check then also verifies that the timing vectors were filled).
//
//  Usage (build with ../build.sh):
//    tracking_ext_check --oracle <tracking_ext_oracle> --work <dir> [--case <name>]... [--mode inert|plus|loc|loc30|all]
//                       [--frames <n>] [--loc <frame>] [--options <list>] [--keep] [--timeout <s>]
//  --timeout: wall-clock limit per program run (default 3600 s); a program that runs longer is stopped and
//  the case FAILS (a C++ Relocalization could run without end before the relocfix, see ../main.swift).
//  Default: the 9 cases (stereo-mh01, stereo-v101, stereoimu-mh01, stereoimu-v101, stereo-room1,
//  stereoimu-room1, rgbd-fr1, rgbd-fr3, rgbdimu-fr1), modes inert, plus, loc (switch at frame 150 or
//  --loc), loc30 (switch at frame 30: the camera leaves the small map, mbVO / visual odometry /
//  Relocalization run), 300 frames. Pass: exit 0, "TRACKING EXT CHECK PASSED".
//  (Internal: tracking_ext_check --single <voc> <yaml> <sensor> <plan> <mode> <locFrame> <dump> [<options>]
//  runs the Swift side of one case in a fresh process: the port's static ids are process-wide.)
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

/// The PNG as 8-bit DeviceGray (as oracle.cpp readGray).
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

/// A 16-bit grey PNG as its raw samples (as oracle.cpp readDepth16).
func readDepth16(_ path: String) -> (Int, Int, [UInt16])? {
    let url = URL(fileURLWithPath: path)
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil),
          img.bitsPerComponent == 16, img.bitsPerPixel == 16,
          let data = img.dataProvider?.data as Data? else { return nil }
    let w = img.width, h = img.height, bpr = img.bytesPerRow
    let little = (img.bitmapInfo.rawValue & CGBitmapInfo.byteOrderMask.rawValue) == CGBitmapInfo.byteOrder16Little.rawValue
    var out = [UInt16](repeating: 0, count: w * h)
    data.withUnsafeBytes { (p: UnsafeRawBufferPointer) in
        for r in 0..<h {
            for c in 0..<w {
                let q0 = UInt16(p[r * bpr + 2 * c]), q1 = UInt16(p[r * bpr + 2 * c + 1])
                out[r * w + c] = little ? (q0 | (q1 << 8)) : ((q0 << 8) | q1)
            }
        }
    }
    return (w, h, out)
}

func F(_ f: Float) -> String { String(format: "%08x", f.bitPattern) }
func D(_ d: Double) -> String { String(format: "%016llx", d.bitPattern) }
func H(_ h: UInt64) -> String { String(format: "%016llx", h) }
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
let kFnv0: UInt64 = 1469598103934665603
func fnv(_ h: UInt64, _ bytes: UnsafeRawBufferPointer) -> UInt64 {
    var h = h
    for c in bytes { h ^= UInt64(c); h = h &* 1099511628211 }
    return h
}
func fnvU(_ h: UInt64, _ v: UInt64) -> UInt64 { var x = v; return withUnsafeBytes(of: &x) { fnv(h, $0) } }
func fnvF(_ h: UInt64, _ f: Float) -> UInt64 { var x = f; return withUnsafeBytes(of: &x) { fnv(h, $0) } }
func fnvV3(_ h: UInt64, _ v: Vector3f) -> UInt64 { fnvF(fnvF(fnvF(h, v.x), v.y), v.z) }
func imgHash(_ im: OrbGrayImage) -> UInt64 { im.pixels.withUnsafeBytes { fnv(kFnv0, $0) } }
func bias(_ b: IMU.Bias) -> String {
    F(b.bax) + "," + F(b.bay) + "," + F(b.baz) + "," + F(b.bwx) + "," + F(b.bwy) + "," + F(b.bwz)
}
func preint(_ p: IMU.Preintegrated?) -> String {
    guard let p = p else { return "none" }
    // over the gap since a reset: undefined in the C++ (see oracle.cpp preint())
    if p.dT > 1e6 { return F(p.dT) + ";from-reset" }
    return F(p.dT) + ";" + M3(p.dR) + ";" + V3(p.dV) + ";" + V3(p.dP) + ";" + bias(p.b)
}
func hexF(_ s: Substring) -> Float { Float(bitPattern: UInt32(s, radix: 16)!) }
func hexD(_ s: Substring) -> Double { Double(bitPattern: UInt64(s, radix: 16)!) }

struct PlanFrame { var t: Double; var a: String; var b: String; var imu: [IMU.Point] }

func readPlan(_ path: String) -> [PlanFrame] {
    guard let text = try? String(contentsOfFile: path, encoding: .utf8) else { fail("cannot read plan \(path)") }
    var frames: [PlanFrame] = []
    for line in text.split(separator: "\n") {
        let tok = line.split(separator: "\t", omittingEmptySubsequences: false)
        if tok.first == "F" {
            frames.append(PlanFrame(t: hexD(tok[1]), a: String(tok[2]), b: String(tok[3]), imu: []))
        } else if tok.first == "I" {
            frames[frames.count - 1].imu.append(IMU.Point(hexF(tok[1]), hexF(tok[2]), hexF(tok[3]), hexF(tok[4]),
                                                          hexF(tok[5]), hexF(tok[6]), hexD(tok[7])))
        }
    }
    return frames
}

// MARK: - the Swift side of one case

func runSingle(_ voc: String, _ yaml: String, _ sensorName: String, _ planPath: String, _ mode: String,
               _ locArg: Int, _ dumpPath: String, _ optionList: String) {
    let sensor: System.eSensor
    switch sensorName {
    case "stereo": sensor = .STEREO
    case "imu_stereo": sensor = .IMU_STEREO
    case "rgbd": sensor = .RGBD
    case "imu_rgbd": sensor = .IMU_RGBD
    default: fail("unknown sensor \(sensorName)")
    }
    let stereo = sensor == .STEREO || sensor == .IMU_STEREO
    let imu = sensor == .IMU_STEREO || sensor == .IMU_RGBD
    let plus = mode == "plus" || mode == "loc"
    let locFrame = mode == "loc" ? locArg : -1
    let frames = readPlan(planPath)
    if frames.isEmpty { fail("empty plan") }

    var options = OrbSlamOptions()
    let unknown = options.apply(optionList)
    if !unknown.isEmpty { fail("unknown options \(unknown)") }

    guard let slam = System(voc, yaml, sensor, false, options: options) else { fail("System failed") }
    let tr = slam.mpTracker!
    let atlas = slam.mpAtlas!
    let lm = slam.mpLocalMapper!
    // E13a: a map drawer as System::System creates one (not yet created by the port's System), so that the
    // SetCurrentCameraPose hooks are compared (DRW line); no frame drawer (FrameDrawer.Update not translated yet).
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
    let settings = slam.settings_!

    var out = ""
    out.reserveCapacity(1 << 20)
    FileManager.default.createFile(atPath: dumpPath, contents: nil)
    guard let fh = FileHandle(forWritingAtPath: dumpPath) else { fail("cannot write \(dumpPath)") }
    func flush() { fh.write(out.data(using: .utf8)!); out.removeAll(keepingCapacity: true) }
    FileHandle.standardError.write("swift: sensor \(sensorName), \(frames.count) frames, mode \(mode), rectify \(settings.needToRectify() ? 1 : 0), mbf \(F(tr.mbf)), thDepth \(F(tr.mThDepth)), depthMapFactor \(F(tr.mDepthMapFactor))\n".data(using: .utf8)!)

    /// System::TrackStereo / TrackRGBD up to GrabImageStereo / GrabImageRGBD, with the inert mapper.
    func checkReset() {
        if slam.mbReset {
            tr.Reset()
            slam.mbReset = false
            slam.mbResetActiveMap = false
        } else if slam.mbResetActiveMap {
            tr.ResetActiveMap()
            slam.mbResetActiveMap = false
        }
    }
    func finish() {
        slam.mTrackingState = tr.mState.rawValue
        slam.mTrackedMapPoints = tr.mCurrentFrame.mvpMapPoints
        slam.mTrackedKeyPointsUn = tr.mCurrentFrame.mvKeysUn
    }

    func sortedKFs(_ m: Map) -> [KeyFrame] { m.GetAllKeyFrames().sorted { $0.mnId < $1.mnId } }
    func sortedMPs(_ m: Map) -> [MapPoint] { m.GetAllMapPoints().sorted { $0.mnId < $1.mnId } }

    func dumpInit() {
        let pMap = atlas.GetCurrentMap()
        let kfs = sortedKFs(pMap), mps = sortedMPs(pMap)
        out += "INIT frame=\(tr.mCurrentFrame.mnId) kfs=\(kfs.count) mps=\(mps.count)\n"
        for k in kfs { out += " KF \(k.mnId) frame=\(k.mnFrameId) pose=\(SE3(k.GetPose()))\n" }
        for p in mps {
            out += " PT \(p.mnId) x=\(V3(p.GetWorldPos())) n=\(V3(p.GetNormal())) d=\(F(p.GetMinDistanceInvariance())),\(F(p.GetMaxDistanceInvariance())) obs=\(p.Observations())\n"
        }
    }

    func dumpFrame(_ k: Int, _ imgs: String) {
        let f = tr.mCurrentFrame
        let pMap = atlas.GetCurrentMap()
        if tr.mState == .NO_IMAGES_YET {
            // mCurrentFrame = Frame() after CreateMapInAtlas / a reset: uninitialised fields in the C++
            out += "FRAME k=\(k) default-frame img=\(imgs)\n S st=\(tr.mState.rawValue) lps=\(tr.mLastProcessedState.rawValue)\n"
            out += " MAP maps=\(atlas.GetAllMaps().count) kfs=\(pMap.KeyFramesInMap()) mps=\(pMap.MapPointsInMap()) q=\(lm.KeyframesInQueue()) lastKFid=\(tr.mnLastKeyFrameId) nrel=\(tr.mlRelativeFramePoses.count) nkf=\(KeyFrame.nNextId) nmp=\(MapPoint.nNextId)\n"
            return
        }
        out += "FRAME k=\(k) id=\(f.mnId) t=\(D(f.mTimeStamp)) img=\(imgs)\n"
        out += " S st=\(tr.mState.rawValue) lps=\(tr.mLastProcessedState.rawValue) ready=\(tr.mbReadyToInitializate ? 1 : 0) inl=\(tr.mnMatchesInliers) vel=\(tr.mbVelocity ? 1 : 0) V=\(SE3(tr.mVelocity)) vo=\(tr.mbVO ? 1 : 0) only=\(tr.mbOnlyTracking ? 1 : 0)\n"
        out += " P set=\(f.isSet() ? 1 : 0) pose=\(SE3(f.GetPose())) N=\(f.N) Nleft=\(f.Nleft)\n"
        out += " DRW \(SE3(drawerTwc()))\n"
        var hd = kFnv0, hu = kFnv0, hl = kFnv0, nd = 0
        for z in f.mvDepth { hd = fnvF(hd, z); if z > 0 { nd += 1 } }
        for u in f.mvuRight { hu = fnvF(hu, u) }
        for v in f.mvLeftToRightMatch { hl = fnvU(hl, UInt64(bitPattern: Int64(v))) }
        out += " ST sd=\(f.mvDepth.count) su=\(f.mvuRight.count) nd=\(nd) hd=\(H(hd)) hu=\(H(hu)) l2r=\(f.mvLeftToRightMatch.count) hl=\(H(hl))\n"
        out += " MAP maps=\(atlas.GetAllMaps().count) kfs=\(pMap.KeyFramesInMap()) mps=\(pMap.MapPointsInMap()) q=\(lm.KeyframesInQueue()) ref=\(tr.mpReferenceKF?.mnId ?? -1) last=\(tr.mpLastKeyFrame?.mnId ?? -1) lastKFid=\(tr.mnLastKeyFrameId) nrel=\(tr.mlRelativeFramePoses.count) nlost=\(tr.mlbLost.count) first=\(tr.mnFirstFrameId) init=\(tr.mnInitialFrameId) reloc=\(tr.mnLastRelocFrameId) nkf=\(KeyFrame.nNextId) nmp=\(MapPoint.nNextId)\n"
        out += " LKF" + tr.mvpLocalKeyFrames.map { " \($0.mnId)" }.joined() + "\n"
        var h = kFnv0
        for p in tr.mvpLocalMapPoints { h = fnvU(h, UInt64(p.mnId)) }
        out += " LMP n=\(tr.mvpLocalMapPoints.count) h=\(H(h))\n"
        var s = " MP"
        var n = 0
        var hx = kFnv0
        for i in 0..<min(f.N, f.mvpMapPoints.count) {
            guard let p = f.mvpMapPoints[i] else { continue }
            n += 1
            s += " \(i):\(p.mnId)" + (f.mvbOutlier[i] ? "o" : "")
            hx = fnvU(hx, UInt64(i)); hx = fnvU(hx, UInt64(p.mnId)); hx = fnvV3(hx, p.GetWorldPos())
        }
        out += " MPN \(n)\n" + s + "\n MPX \(H(hx))\n"
        if imu {
            out += " IMU b=\(bias(f.mImuBias)) pb=\(bias(f.mPredBias)) hv=\(f.HasVelocity() ? 1 : 0) v=\(f.HasVelocity() ? V3(f.GetVelocity()) : "-")\n"
            out += " PF \(preint(f.mpImuPreintegratedFrame))\n"
            out += " PK \(preint(tr.mpImuPreintegratedFromLastKF))\n"
            out += " QI \(tr.mlQueueImuData.count)\n"
        }
        let kfs = sortedKFs(pMap)
        var hk = kFnv0
        for p in kfs {
            hk = fnvU(hk, UInt64(p.mnId))
            let T = p.GetPose()
            hk = fnvV3(hk, T.translation())
            let q = T.unit_quaternion()
            hk = fnvF(hk, q.x); hk = fnvF(hk, q.y); hk = fnvF(hk, q.z); hk = fnvF(hk, q.w)
            hk = fnvU(hk, UInt64(p.GetMapPoints().count))
        }
        let mps = sortedMPs(pMap)
        var hm = kFnv0
        for p in mps {
            hm = fnvU(hm, UInt64(p.mnId))
            hm = fnvV3(hm, p.GetWorldPos())
            hm = fnvV3(hm, p.GetNormal())
            hm = fnvF(hm, p.GetMinDistanceInvariance())
            hm = fnvF(hm, p.GetMaxDistanceInvariance())
            hm = fnvU(hm, UInt64(p.Observations()))
            hm = fnvU(hm, p.isBad() ? 1 : 0)
        }
        out += " ALL kfs=\(kfs.count) hk=\(H(hk)) mps=\(mps.count) hm=\(H(hm))\n"
        out += " ADDRORDER ok\n"
    }

    // localisation-only behaviour (loc mode)
    var locKFs = -1, locMPs = -1, locNextKF = -1, locMapId = -1
    var locViolations: [String] = [], locNotes: [String] = []
    var locTracked = 0, locFrames = 0, vdCount = 0

    var imuInitPending = false
    for k in 0..<frames.count {
        let pf = frames[k]
        guard let a = readGray(pf.a) else { fail("cannot read image \(pf.a)") }
        var imgs: String
        var depth: DepthImage? = nil
        var b: OrbGrayImage? = nil
        if stereo {
            guard let bb = readGray(pf.b) else { fail("cannot read image \(pf.b)") }
            b = bb
            imgs = H(imgHash(a)) + "," + H(imgHash(bb))
        } else {
            guard let (w, h, raw) = readDepth16(pf.b) else { fail("cannot read depth \(pf.b)") }
            depth = .u16(width: w, height: h, pixels: raw)
            imgs = H(imgHash(a)) + "," + H(raw.withUnsafeBytes { fnv(kFnv0, $0) })
        }
        var left = a, right = b
        if stereo && settings.needToRectify() {
            left = cvRemapLinear8u(a, settings.M1l(), settings.M2l())
            right = cvRemapLinear8u(b!, settings.M1r(), settings.M2r())
            imgs += " rect=" + H(imgHash(left)) + "," + H(imgHash(right!))
        } else if settings.needToResize() {
            fail("resize: not used by these datasets")
        }
        if k == locFrame {
            // System::TrackStereo / TrackRGBD, mbActivateLocalizationMode
            lm.RequestStop()
            _ = lm.Stop()
            tr.InformOnlyTracking(true)
            out += "LOC on k=\(k) stopped=\(lm.isStopped() ? 1 : 0)\n"
            let pMap = atlas.GetCurrentMap()
            locKFs = pMap.KeyFramesInMap(); locMPs = pMap.MapPointsInMap(); locNextKF = KeyFrame.nNextId
            locMapId = pMap.GetId()
        }
        checkReset()
        if imu { for s in pf.imu { tr.GrabImuData(s) } }
        if stereo {
            _ = tr.GrabImageStereo(left, right!, pf.t, "")
        } else {
            _ = tr.GrabImageRGBD(left, depth!, pf.t, "")
        }
        finish()
        let initNow = tr.mLastProcessedState == .NOT_INITIALIZED && tr.mState == .OK
        if initNow { dumpInit() }
        dumpFrame(k, imgs)
        if locFrame >= 0 && k >= locFrame {
            let pMap = atlas.GetCurrentMap()
            locFrames += 1
            if pMap.GetId() != locMapId {
                // Track's LOST handling (a reset / CreateMapInAtlas) runs in localisation-only mode too, as in the
                // C++; the new map is the reference from here on (not a violation).
                locNotes.append("k=\(k): the current map changed (\(locMapId) -> \(pMap.GetId())), as the C++ does when lost")
                locMapId = pMap.GetId(); locKFs = pMap.KeyFramesInMap(); locMPs = pMap.MapPointsInMap(); locNextKF = KeyFrame.nNextId
            }
            // A reset of the active map (lost with fewer than 10 keyframes) empties it; the next frame's
            // initialisation creates the initial keyframe and its map points: Track calls the
            // initialisation whatever mbOnlyTracking says (the C++ too; its localisation branch is marked
            // "not available in inertial mode"). Both are the new reference, not violations.
            if pMap.KeyFramesInMap() < locKFs || pMap.MapPointsInMap() < locMPs {
                locKFs = pMap.KeyFramesInMap(); locMPs = pMap.MapPointsInMap()
            }
            if initNow {
                locNotes.append("k=\(k): map initialised in localisation-only mode after a reset (\(pMap.KeyFramesInMap()) keyframe, \(pMap.MapPointsInMap()) map points), as the C++ does")
                locKFs = pMap.KeyFramesInMap(); locMPs = pMap.MapPointsInMap(); locNextKF = KeyFrame.nNextId
            } else if pMap.KeyFramesInMap() > locKFs || KeyFrame.nNextId != locNextKF || lm.KeyframesInQueue() > 0 {
                locViolations.append("k=\(k): keyframe created (map \(pMap.KeyFramesInMap()), next id \(KeyFrame.nNextId), queue \(lm.KeyframesInQueue()))")
                locKFs = pMap.KeyFramesInMap(); locNextKF = KeyFrame.nNextId
            }
            if pMap.MapPointsInMap() > locMPs {
                locViolations.append("k=\(k): map points added (\(locMPs) -> \(pMap.MapPointsInMap()))")
                locMPs = pMap.MapPointsInMap()
            }
            if tr.mState == .OK {
                locTracked += 1
                if !tr.mCurrentFrame.isSet() { locViolations.append("k=\(k): tracked OK without a pose") }
            }
        }
        if plus {
            var ids = ""
            while lm.KeyframesInQueue() > 0 {
                lm.ProcessNewKeyFrame()
                slam.mpKeyFrameDatabase!.add(lm.mpCurrentKeyFrame!)
                ids += " \(lm.mpCurrentKeyFrame!.mnId)"
            }
            if !ids.isEmpty { out += "EMU proc\(ids)\n" }
            let pMap = atlas.GetCurrentMap()
            // IMU initialisation emulated on the first frame tracked OK after the initialisation (oracle.cpp)
            if imu && initNow {
                imuInitPending = true
            } else if imu && imuInitPending && tr.mState == .OK && tr.mpLastKeyFrame != nil {
                imuInitPending = false
                for pKF in sortedKFs(pMap) { pKF.SetVelocity(Vector3f(repeating: 0)) }
                pMap.SetImuInitialized()
                pMap.IncreaseChangeIndex()
                tr.UpdateFrameIMU(1.0, IMU.Bias(), tr.mpLastKeyFrame!)
                out += "EMU imu-initialised\n"
            }
            if imu && pMap.isImuInitialized() && k % 7 == 0 {
                pMap.IncreaseChangeIndex()
                out += "EMU map-changed\n"
            }
        }
        flush()
    }
    out += "END addr_violations=0\n"
    flush()
    fh.closeFile()
    vdCount = tr.vdORBExtract_ms.count
    var report = "SWIFTINFO vdORBExtract=\(vdCount) vdStereoMatch=\(tr.vdStereoMatch_ms.count) vdPosePred=\(tr.vdPosePred_ms.count) vdLMTrack=\(tr.vdLMTrack_ms.count) vdNewKF=\(tr.vdNewKF_ms.count) vdIMUInteg=\(tr.vdIMUInteg_ms.count) positive=\(tr.vdORBExtract_ms.filter { $0 > 0 }.count)"
    if locFrame >= 0 {
        report += " loc_frames=\(locFrames) loc_tracked=\(locTracked) loc_violations=\(locViolations.count)"
        for v in locViolations.prefix(10) { report += "\nLOCVIOLATION " + v }
        for v in locNotes.prefix(5) { report += "\nLOCNOTE " + v }
    }
    print(report)
}

// MARK: - full pipeline with localisation-only mode (statistical comparison, see oracle.cpp runFull)

/// The port's full pipeline in its sequential schedule: System.TrackMonocular for the monocular sensors;
/// for stereo / RGB-D (System.TrackStereo / TrackRGBD are the unit "system"'s, not translated yet) what
/// System::TrackStereo / TrackRGBD do before the grab (rectification, reset check, IMU), the grab, and then
/// the mapper / loop-closer schedule of System.TrackMonocular copied (mapper latency model, PORTING.md
/// section 2). Localisation-only mode from <locFrame> on, as System::Track* switch it (RequestStop, wait
/// for isStopped, InformOnlyTracking(true)). Output as oracle.cpp runFull.
func runFull(_ voc: String, _ yaml: String, _ sensorName: String, _ planPath: String, _ locFrame: Int, _ outPath: String) {
    let sensor: System.eSensor
    switch sensorName {
    case "mono": sensor = .MONOCULAR
    case "imu_mono": sensor = .IMU_MONOCULAR
    case "stereo": sensor = .STEREO
    case "imu_stereo": sensor = .IMU_STEREO
    case "rgbd": sensor = .RGBD
    default: sensor = .IMU_RGBD
    }
    let frames = readPlan(planPath)
    // Options from OSS_OPTIONS (default: all off); OSS_MAPPER_LATENCY="<frames>,<immediate steps>" changes the
    // sequential mapper latency model (only to measure how much the result depends on the schedule).
    var options = OrbSlamOptions()
    let unknownOptions = options.apply(ProcessInfo.processInfo.environment["OSS_OPTIONS"] ?? "")
    if !unknownOptions.isEmpty { fail("unknown OSS_OPTIONS \(unknownOptions)") }
    if let lat = ProcessInfo.processInfo.environment["OSS_MAPPER_LATENCY"] {
        let v = lat.split(separator: ",").compactMap { Int($0) }
        if v.count != 2 { fail("OSS_MAPPER_LATENCY must be <frames>,<steps>") }
        options.mapperLatencyFrames = v[0]; options.mapperImmediateSteps = v[1]
    }
    guard let slam = System(voc, yaml, sensor, false, options: options) else { fail("System failed") }
    let tr = slam.mpTracker!, lm = slam.mpLocalMapper!, lc = slam.mpLoopCloser!, atlas = slam.mpAtlas!
    let settings = slam.settings_!
    // System::TrackMonocular / TrackStereo / TrackRGBD resize the image when the settings ask for it
    // (Camera.newWidth / newHeight, which also scales the calibration); the port's System does not (unit "system"),
    // so such settings would feed the port full-size images with the scaled calibration. build.sh passes
    // Examples/Monocular/EuRoC.yaml without those two keys (to both sides).
    if settings.needToResize() { fail("settings with Camera.newWidth / newHeight: the port's System does not resize") }
    let latency = OrbSlamOptions.current.mapperLatencyFrames, immediate = OrbSlamOptions.current.mapperImmediateSteps
    var busy = 0, tookQueue = false
    var out = ""
    for k in 0..<frames.count {
        let pf = frames[k]
        guard let a = readGray(pf.a) else { fail("cannot read \(pf.a)") }
        if k == locFrame {
            lm.RequestStop()
            while !lm.isStopped() { usleep(1000) }
            tr.InformOnlyTracking(true)
        }
        var Tcw: Sophus.SE3f
        if sensor == .MONOCULAR || sensor == .IMU_MONOCULAR {
            Tcw = slam.TrackMonocular(a, pf.t, pf.imu)
        } else {
            if slam.mbReset {
                tr.Reset(); slam.mbReset = false; slam.mbResetActiveMap = false
            } else if slam.mbResetActiveMap {
                tr.ResetActiveMap(); slam.mbResetActiveMap = false
            }
            if sensor == .IMU_STEREO || sensor == .IMU_RGBD { for s in pf.imu { tr.GrabImuData(s) } }
            if sensor == .STEREO || sensor == .IMU_STEREO {
                guard let b = readGray(pf.b) else { fail("cannot read \(pf.b)") }
                var l = a, r = b
                if settings.needToRectify() {
                    l = cvRemapLinear8u(a, settings.M1l(), settings.M2l()); r = cvRemapLinear8u(b, settings.M1r(), settings.M2r())
                }
                Tcw = tr.GrabImageStereo(l, r, pf.t, "")
            } else {
                guard let (w, h, raw) = readDepth16(pf.b) else { fail("cannot read \(pf.b)") }
                Tcw = tr.GrabImageRGBD(a, .u16(width: w, height: h, pixels: raw), pf.t, "")
            }
            // System.TrackMonocular's sequential schedule
            if busy > 0 && lm.HasPendingPass() { busy -= 1 } else { busy = 0 }
            if busy == 0 && latency > 0 && lm.KeyframesInQueue() > 0 && !tookQueue {
                busy = latency; tookQueue = true; lm.RunHead(immediate)
            }
            if busy > 0 { lm.SetAcceptKeyFrames(false) } else { lm.Run(); tookQueue = false }
            lc.Run()
            slam.mTrackingState = tr.mState.rawValue
        }
        let pMap = atlas.GetCurrentMap()
        out += "\(k) \(tr.mState.rawValue) \(pMap.KeyFramesInMap()) \(pMap.MapPointsInMap()) \(atlas.GetAllMaps().count)"
        if tr.mState == .OK {
            let Twc = Tcw.inverse()
            let q = Twc.unit_quaternion(), t = Twc.translation()
            out += String(format: " %.0f %.9f %.9f %.9f %.9f %.9f %.9f %.9f", pf.t * 1e9, t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        }
        out += "\n"
    }
    try? out.write(toFile: outPath, atomically: true, encoding: .utf8)
}

// MARK: - comparison

/// The dumps line by line; prints the first differences with their frame. True if identical.
func compare(_ cppPath: String, _ swiftPath: String, _ label: String) -> Bool {
    guard let a = try? String(contentsOfFile: cppPath, encoding: .utf8),
          let b = try? String(contentsOfFile: swiftPath, encoding: .utf8) else {
        print("[\(label)] FAIL: missing dump"); return false
    }
    let la = a.split(separator: "\n", omittingEmptySubsequences: false)
    let lb = b.split(separator: "\n", omittingEmptySubsequences: false)
    var frame = "(before the first frame)"
    var diffs = 0
    for i in 0..<max(la.count, lb.count) {
        let x = i < la.count ? la[i] : "<missing>"
        let y = i < lb.count ? lb[i] : "<missing>"
        if x.hasPrefix("FRAME ") { frame = String(x.prefix(40)) }
        if x != y {
            diffs += 1
            if diffs <= 3 {
                print("[\(label)] DIFF line \(i + 1) at \(frame)")
                print("   C++  : \(x.prefix(400))")
                print("   Swift: \(y.prefix(400))")
            }
        }
    }
    let frames = la.filter { $0.hasPrefix("FRAME ") }.count
    let ended = la.last(where: { !$0.isEmpty })?.hasPrefix("END ") == true && lb.last(where: { !$0.isEmpty })?.hasPrefix("END ") == true
    if diffs == 0 && ended && la.contains(where: { $0 == "END addr_violations=0" }) {
        print("[\(label)] IDENTICAL: \(la.count) lines, \(frames) frames")
        return true
    }
    if diffs == 0 && !ended { print("[\(label)] FAIL: a dump is incomplete") }
    else if diffs == 0 { print("[\(label)] FAIL: C++ address order differs from id order (ADDRORDER)") }
    else { print("[\(label)] FAIL: \(diffs) lines differ of \(la.count)") }
    return false
}

/// Statistics of a dump: states, keyframes made, initialisations, resets / maps, relocalisations.
func stats(_ path: String) -> String {
    guard let a = try? String(contentsOfFile: path, encoding: .utf8) else { return "-" }
    var states: [String: Int] = [:]
    var inits = 0, procs = 0, maxMaps = 0, vo = 0, only = 0
    var relocs = Set<String>()
    for l in a.split(separator: "\n") {
        if l.hasPrefix(" S st=") {
            states[String(l.dropFirst(6).prefix(1)), default: 0] += 1
            if l.hasSuffix(" vo=1 only=1") { vo += 1 }
            if l.hasSuffix(" only=1") { only += 1 }
        }
        if l.hasPrefix("INIT ") { inits += 1 }
        if l.hasPrefix("EMU proc") { procs += l.split(separator: " ").count - 2 }
        if l.hasPrefix(" MAP maps=") {
            for t in l.split(separator: " ") {
                if t.hasPrefix("maps="), let v = Int(t.dropFirst(5)) { maxMaps = max(maxMaps, v) }
                if t.hasPrefix("reloc="), t != "reloc=0" { relocs.insert(String(t)) }
            }
        }
    }
    let st = states.keys.sorted().map { "st\($0):\(states[$0]!)" }.joined(separator: " ")
    return "\(st) inits=\(inits) kfs-processed=\(procs) maps=\(maxMaps) relocs=\(relocs.count) loc-frames=\(only) vo-frames=\(vo)"
}

struct Case { var name: String; var kind: String; var dataset: String; var times: String; var imu: String; var sensor: String; var yaml: String }

/// Wall-clock limit per program run (--timeout); runProcess returns -1 for a stopped program.
var timeoutSeconds: Double = 3600

func runProcess(_ exe: String, _ args: [String], _ logPath: String, stdoutTo: String? = nil) -> Int32 {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: exe)
    p.arguments = args
    FileManager.default.createFile(atPath: logPath, contents: nil)
    let log = FileHandle(forWritingAtPath: logPath)!
    p.standardError = log
    p.standardOutput = log
    do { try p.run() } catch { fail("cannot run \(exe): \(error)") }
    let start = Date()
    var stopped = false
    while p.isRunning {
        usleep(200_000)
        if Date().timeIntervalSince(start) > timeoutSeconds {
            stopped = true
            p.terminate()
            for _ in 0..<20 where p.isRunning { usleep(250_000) }
            if p.isRunning { kill(p.processIdentifier, SIGKILL) }
            break
        }
    }
    p.waitUntilExit()
    log.closeFile()
    if stopped { print("STOPPED after \(Int(timeoutSeconds)) s: \(URL(fileURLWithPath: exe).lastPathComponent) (log \(logPath))") }
    return stopped ? -1 : p.terminationStatus
}

func main() {
    let args = CommandLine.arguments
    if args.count >= 8 && args[1] == "--full" {
        runFull(args[2], args[3], args[4], args[5], Int(args[6]) ?? -1, args[7])
        return
    }
    if args.count >= 9 && args[1] == "--single" {
        runSingle(args[2], args[3], args[4], args[5], args[6], Int(args[7]) ?? -1, args[8], args.count > 9 ? args[9] : "")
        return
    }
    let home = FileManager.default.homeDirectoryForCurrentUser.path
    let W = ProcessInfo.processInfo.environment["ORBSLAM3_UPSTREAM_WORK"] ?? home + "/.orbslam3-upstream"
    var oracle = "", work = "", voc = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../../vocabulary/ORBvoc.bin").standardized.path, ex = W + "/upstream/ORB_SLAM3/Examples"
    var ds = W + "/datasets", settingsDir = "", tumviStereoYaml = ""
    var caseNames: [String] = [], modes: [String] = ["inert", "plus", "loc", "loc30"], frames = 300, locFrame = 150
    var optionList = "", keep = false
    var i = 1
    func val() -> String { i += 1; guard i < args.count else { fail("missing value for \(args[i - 1])") }; return args[i] }
    while i < args.count {
        switch args[i] {
        case "--oracle": oracle = val()
        case "--work": work = val()
        case "--voc": voc = val()
        case "--examples": ex = val()
        case "--datasets": ds = val()
        case "--settings": settingsDir = val()
        case "--tumvi-stereo-yaml": tumviStereoYaml = val()
        case "--case": caseNames.append(val())
        case "--mode":
            let m = val()
            modes = m == "all" ? ["inert", "plus", "loc", "loc30"] : [m]
        case "--frames": frames = Int(val()) ?? 300
        case "--loc": locFrame = Int(val()) ?? 150
        case "--options": optionList = val()
        case "--keep": keep = true
        case "--timeout": timeoutSeconds = Double(val()) ?? 3600
        default: fail("unknown argument \(args[i])")
        }
        i += 1
    }
    if oracle.isEmpty || work.isEmpty || settingsDir.isEmpty || tumviStereoYaml.isEmpty {
        fail("usage: tracking_ext_check --oracle <tracking_ext_oracle> --work <dir> --settings <ext/settings> --tumvi-stereo-yaml <Stereo_TUM-VI.yaml> [--case <name>]... [--mode inert|plus|loc|loc30|all] [--frames <n>] [--loc <frame>] [--options <list>] [--keep] [--timeout <s>]")
    }
    try? FileManager.default.createDirectory(atPath: work, withIntermediateDirectories: true)
    let euroc = ds + "/euroc", tumvi = ds + "/tum-vi/dataset-room1_512_16", rgbd = ds + "/tum-rgbd"
    let fr1 = rgbd + "/rgbd_dataset_freiburg1_desk", fr3 = rgbd + "/rgbd_dataset_freiburg3_long_office_household"
    let all: [Case] = [
        Case(name: "stereo-mh01", kind: "euroc", dataset: euroc + "/MH_01_easy", times: ex + "/Stereo/EuRoC_TimeStamps/MH01.txt", imu: "-", sensor: "stereo", yaml: ex + "/Stereo/EuRoC.yaml"),
        Case(name: "stereo-v101", kind: "euroc", dataset: euroc + "/V1_01_easy", times: ex + "/Stereo/EuRoC_TimeStamps/V101.txt", imu: "-", sensor: "stereo", yaml: ex + "/Stereo/EuRoC.yaml"),
        Case(name: "stereoimu-mh01", kind: "euroc", dataset: euroc + "/MH_01_easy", times: ex + "/Stereo-Inertial/EuRoC_TimeStamps/MH01.txt", imu: "euroc", sensor: "imu_stereo", yaml: ex + "/Stereo-Inertial/EuRoC.yaml"),
        Case(name: "stereoimu-v101", kind: "euroc", dataset: euroc + "/V1_01_easy", times: ex + "/Stereo-Inertial/EuRoC_TimeStamps/V101.txt", imu: "euroc", sensor: "imu_stereo", yaml: ex + "/Stereo-Inertial/EuRoC.yaml"),
        Case(name: "stereo-room1", kind: "tumvi", dataset: tumvi, times: ex + "/Stereo/TUM_TimeStamps/dataset-room1_512.txt", imu: "-", sensor: "stereo", yaml: tumviStereoYaml),
        Case(name: "stereoimu-room1", kind: "tumvi", dataset: tumvi, times: ex + "/Stereo-Inertial/TUM_TimeStamps/dataset-room1_512.txt", imu: ex + "/Stereo-Inertial/TUM_IMU/dataset-room1_512.txt", sensor: "imu_stereo", yaml: ex + "/Stereo-Inertial/TUM-VI.yaml"),
        Case(name: "rgbd-fr1", kind: "tumrgbd", dataset: fr1, times: ex + "/RGB-D/associations/fr1_desk.txt", imu: "-", sensor: "rgbd", yaml: ex + "/RGB-D/TUM1.yaml"),
        Case(name: "rgbd-fr3", kind: "tumrgbd", dataset: fr3, times: ex + "/RGB-D/associations/fr3_office.txt", imu: "-", sensor: "rgbd", yaml: ex + "/RGB-D/TUM3.yaml"),
        Case(name: "rgbdimu-fr1", kind: "tumrgbd", dataset: fr1, times: ex + "/RGB-D/associations/fr1_desk.txt", imu: fr1 + "/accelerometer.txt", sensor: "imu_rgbd", yaml: settingsDir + "/TUM1_imu.yaml"),
    ]
    let cases = caseNames.isEmpty ? all : caseNames.map { n in all.first { $0.name == n } ?? { fail("unknown case \(n)") }() }
    let me = URL(fileURLWithPath: CommandLine.arguments[0]).standardizedFileURL.path

    var failed: [String] = []
    for c in cases {
        let plan = work + "/plan_\(c.name).txt"
        if runProcess(oracle, ["plan", c.kind, c.dataset, c.times, c.imu, String(frames), plan], work + "/plan_\(c.name).log") != 0 {
            print("[\(c.name)] FAIL: plan"); failed.append(c.name); continue
        }
        for m in modes {
            let label = "\(c.name) \(m)"
            let cpp = work + "/c_\(c.name)_\(m).txt", sw = work + "/s_\(c.name)_\(m).txt"
            let t0 = Date()
            // loc30: localisation-only mode from frame 30 on (a small map: the camera leaves it, mbVO and the
            // visual-odometry branch with Relocalization run)
            let pm = m.hasPrefix("loc") ? "loc" : m
            let lf = m == "loc30" ? 30 : locFrame
            let rc = runProcess(oracle, ["run", voc, c.yaml, c.sensor, plan, pm, String(lf), cpp], work + "/c_\(c.name)_\(m).log")
            let t1 = Date()
            let rs = runProcess(me, ["--single", voc, c.yaml, c.sensor, plan, pm, String(lf), sw, optionList], work + "/s_\(c.name)_\(m).log")
            let t2 = Date()
            if rc != 0 || rs != 0 { print("[\(label)] FAIL: exit C++ \(rc), Swift \(rs)"); failed.append(label); continue }
            let ok = compare(cpp, sw, label)
            let info = (try? String(contentsOfFile: work + "/s_\(c.name)_\(m).log", encoding: .utf8))?
                .split(separator: "\n").filter { $0.hasPrefix("SWIFTINFO") || $0.hasPrefix("LOCVIOLATION") || $0.hasPrefix("LOCNOTE") } ?? []
            print("   \(stats(cpp))  (C++ \(String(format: "%.0f", t1.timeIntervalSince(t0))) s, Swift \(String(format: "%.0f", t2.timeIntervalSince(t1))) s)")
            for l in info { print("   \(l)") }
            var extra = true
            if optionList.contains("registerTimes") {
                // E10: the timing vectors are filled exactly when the option is on (one entry per frame for the
                // extraction; stereo: also stereo matching)
                let line = info.first { $0.hasPrefix("SWIFTINFO") } ?? ""
                let expect = "vdORBExtract=\(frames)"
                if !line.contains(expect) || (c.sensor.contains("stereo") && !line.contains("vdStereoMatch=\(frames)")) {
                    print("   FAIL: registerTimes on, timing vectors not filled per frame"); extra = false
                }
            } else if let line = info.first(where: { $0.hasPrefix("SWIFTINFO") }), !line.contains("vdORBExtract=0 vdStereoMatch=0 vdPosePred=0 vdLMTrack=0 vdNewKF=0 vdIMUInteg=0") {
                print("   FAIL: registerTimes off, timing vectors filled"); extra = false
            }
            if m.hasPrefix("loc"), let line = info.first(where: { $0.hasPrefix("SWIFTINFO") }), !line.contains("loc_violations=0") {
                print("   FAIL: localisation-only mode created keyframes or map points"); extra = false
            }
            if !(ok && extra) { failed.append(label) }
            if ok && extra && !keep { try? FileManager.default.removeItem(atPath: cpp); try? FileManager.default.removeItem(atPath: sw) }
        }
    }
    if failed.isEmpty {
        print("TRACKING EXT CHECK PASSED (\(cases.count) cases x \(modes.count) modes, \(frames) frames)")
        exit(0)
    }
    print("TRACKING EXT CHECK FAILED: \(failed.joined(separator: ", "))")
    exit(1)
}

main()
