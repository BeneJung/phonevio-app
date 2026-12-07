//
//  main.swift (scripts/oss_check/system/e2e, "sysrun")
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "system" (layer-3 verify, 4 Dec 2026).
//
//  The system-level driver of the check: the dataset loops of scripts/oss_run (the same readers,
//  DatasetReaders.swift, which the savers-runner unit checked byte for byte against the examples' input code) with
//  what oss_run does not do: real-time pacing for the threads mode, the localisation-only switches, drawer readers,
//  the timing statistics and one line per frame for the line-by-line comparison with the C++ oracle (oracle.cpp of
//  this folder writes the same lines). With none of the SYS_* variables set it calls the port exactly as oss_run's
//  dataset mode does (Track*, GetTrackingState, Shutdown, WaitForThreads, the savers), and its f_ / kf_ files are
//  byte-identical with oss_run's (checked by run.sh).
//
//  usage: sysrun <voc> <settings.yaml> <root> <outdir> --sensor <s> [--dataset euroc|tumvi|tumrgbd] [--times f]
//                [--imu f] [--assoc f] [--max-frames n]          (arguments as oss_run's dataset mode)
//  environment:
//    OSS_OPTIONS=<names>       OrbSlamOptions by name (threads, registerTimes, ...), as oss_run
//    OSS_MAPPER_LATENCY=<n>    System.mMapperLatencyFrames (0: the schedule of oracle.cpp --sync)
//    SYS_PACE=1                wait after each frame until the next frame's time, as the examples do
//                              (usleep((T - ttrack) * 1e6), T = t[k+1] - t[k], the last frame t[k] - t[k-1])
//    SYS_LOCALIZE_AT=<k>, SYS_MAPPING_AT=<m>   ActivateLocalizationMode before frame k, Deactivate... before m
//    SYS_DRAWERS=1             read FrameDrawer.Snapshot() and MapDrawer.Snapshot() as a viewer would: on a reader
//                              thread every 20 ms with the threads option, else after every 5th frame on the caller's
//                              thread (the sequential port has no locks, so no other thread may read it there)
//                              (with registerTimes it also copies System.GetTimingStats() each time)
//    SYS_DRAWERS=frame         the same with FrameDrawer.Snapshot() only (until the layer-4 integration MapDrawer.Snapshot()
//                              was not thread safe in threads mode: it copied Map.msOptKFs / msFixedKFs while the mapper's
//                              local BA changed them in place, a copy-on-write race that crashed a threads run; since then
//                              they are assigned / read under Map.mMutexMap and SYS_DRAWERS=1 is safe, MapDrawer.swift)
//  writes into outdir: frames.txt (k state nKF nMP drawerState N nMap nVO, then Tcw's 3x4 matrix as 12 hex
//  float bits; nKF / nMP of the current map; N, nMap, nVO = FrameDrawer's N and its true mvbMap / mvbVO flags), f_x.txt / kf_x.txt (EuRoC savers for euroc / tumvi, TUM savers for
//  tumrgbd, as oss_run), stats.json, and prints REFSTATS (as oracle.cpp), the timing-statistics counts with
//  registerTimes ("TIMES <vector> <count> ...") and the drawer summary ("DRAWERS snapshots n ...").
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//
import Foundation

func fail(_ message: String) -> Never {
    FileHandle.standardError.write((message + "\n").data(using: .utf8)!)
    exit(1)
}

private func hexf(_ v: Float) -> String {
    let s = String(v.bitPattern, radix: 16)
    return String(repeating: "0", count: 8 - s.count) + s
}

let args = CommandLine.arguments
if args.count < 5 { fail("usage: sysrun <voc> <settings.yaml> <root> <outdir> --sensor <s> [options]") }
let env = ProcessInfo.processInfo.environment
var sensorName: String? = nil, datasetName: String? = nil
var timesFile: String? = nil, imuFile: String? = nil, assocFile: String? = nil, depthFolder: String? = nil
var maxFrames = Int.max
do {
    var i = 5
    while i < args.count {
        let a = args[i]
        func value() -> String { if i + 1 >= args.count { fail("\(a) needs a value") }; i += 1; return args[i] }
        switch a {
        case "--sensor": sensorName = value()
        case "--dataset": datasetName = value()
        case "--times": timesFile = value()
        case "--imu": imuFile = value()
        case "--assoc": assocFile = value()
        case "--depth": depthFolder = value()
        case "--max-frames": guard let n = Int(value()) else { fail("--max-frames needs a number") }; maxFrames = n
        default: fail("unknown argument \(a)")
        }
        i += 1
    }
}
let vocPath = args[1], settingsPath = args[2], root = args[3], outDir = args[4]
let sensors: [String: System.eSensor] = [
    "mono": .MONOCULAR, "mono_inertial": .IMU_MONOCULAR, "stereo": .STEREO, "stereo_inertial": .IMU_STEREO,
    "rgbd": .RGBD, "rgbd_inertial": .IMU_RGBD,
]
guard let sensorKey = sensorName, let sensor = sensors[sensorKey] else { fail("--sensor missing or unknown") }
let dataset = datasetName ?? (sensor == .RGBD ? "tumrgbd" : "euroc")
let isStereo = sensor == .STEREO || sensor == .IMU_STEREO
let isRGBD = sensor == .RGBD || sensor == .IMU_RGBD
let isInertial = sensor == .IMU_MONOCULAR || sensor == .IMU_STEREO || sensor == .IMU_RGBD

// Load the sequence as oss_run's dataset mode does (DatasetRun.swift)
var seq = DatasetSequence()
switch dataset {
case "euroc", "tumvi":
    let cam0 = root + "/mav0/cam0/data", cam1 = root + "/mav0/cam1/data"
    let tmp = NSTemporaryDirectory() + "/sysrun_times_\(getpid()).txt"
    let timeNames = timesFile.flatMap(cppLines) ?? cppLines(root + "/timestamps.txt") ?? timesFromCamCSV(root + "/mav0/cam0/data.csv")
    guard let tn = timeNames else { fail("no time file") }
    try? (tn.joined(separator: "\n") + "\n").write(toFile: tmp, atomically: true, encoding: .utf8)
    let ok = dataset == "euroc" ? loadImagesEuRoC(cam0, isStereo ? cam1 : "", tmp, into: &seq)
                                : loadImagesTUMVI(cam0, isStereo ? cam1 : "", tmp, into: &seq)
    try? FileManager.default.removeItem(atPath: tmp)
    if !ok { fail("cannot read the time file") }
    if isInertial {
        let p = imuFile ?? (root + "/mav0/imu0/data.csv")
        if !loadIMU(p, into: &seq) || seq.imuT.isEmpty { fail("cannot read \(p)") }
    }
    if sensor == .IMU_RGBD {
        let d = depthFolder ?? (root + "/mav0/depth0/data")
        seq.depth = seq.left.map { d + "/" + (($0 as NSString).lastPathComponent) }
    }
case "tumrgbd":
    if !loadAssociations(assocFile ?? (root + "/associations.txt"), into: &seq) { fail("cannot read the associations") }
default: fail("unknown dataset \(dataset)")
}
let nImages = min(seq.left.count, maxFrames)
var firstImu = 0
if isInertial {
    while firstImu < seq.imuT.count && seq.imuT[firstImu] <= seq.times[0] { firstImu += 1 }
    firstImu = max(firstImu - 1, 0)
}

var runOptions: OrbSlamOptions? = nil
if let list = env["OSS_OPTIONS"] {
    var o = OrbSlamOptions()
    let unknown = o.apply(list)
    if !unknown.isEmpty { fail("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))") }
    runOptions = o
}
let pace = env["SYS_PACE"] == "1"
let locAt = Int(env["SYS_LOCALIZE_AT"] ?? "") ?? -1
let mapAt = Int(env["SYS_MAPPING_AT"] ?? "") ?? -1
let drawers = env["SYS_DRAWERS"] == "1" || env["SYS_DRAWERS"] == "frame"
let mapDrawerToo = env["SYS_DRAWERS"] == "1"

guard let slam = System(vocPath, settingsPath, sensor, false, options: runOptions) else { fail("System init failed") }
if let v = env["OSS_MAPPER_LATENCY"], let n = Int(v) { slam.mMapperLatencyFrames = n }
if slam.GetImageScale() != 1 { fail("image resizing is not supported by this driver") }
let rgbFlag = slam.settings_?.rgb() ?? false
let threadsOn = OrbSlamOptions.current.threads

func loadGray(_ path: String) -> OrbGrayImage {
    if dataset == "tumvi" {
        guard let g = imreadGrayscale(path) else { fail("Failed to load image at: \(path)") }
        return claheApply(g)
    }
    guard let raw = imreadUnchanged(path), let g = trackingGray(raw, rgb: rgbFlag) else { fail("Failed to load image at: \(path)") }
    return g
}

// Drawer readers (E13a): what a viewer reads, checked for consistency with the frame / map it shows.
final class DrawerStats: @unchecked Sendable {
    let lock = NSLock()
    var snapshots = 0, maxPoints = 0, maxKFs = 0, inconsistent = 0
    var stop = false
}
let drawerStats = DrawerStats()
func readDrawers() {
    let f = slam.mpFrameDrawer!.Snapshot()
    let m = mapDrawerToo ? slam.mpMapDrawer!.Snapshot(true, true, isInertial, true) : MapDrawerSnapshot()
    // as an app screen would: the timing statistics while the threads run (finish review 5 Dec 2026: the appends
    // and GetTimingStats' copy take timingStatsMutex; TSan shows whether that holds)
    if OrbSlamOptions.current.registerTimes { _ = slam.GetTimingStats() }
    var bad = 0
    // FrameDrawer::Update copies one frame: the per-keypoint vectors have one entry per key
    let nKeys = f.currentKeys.count + (f.both ? f.currentKeysRight.count : 0)
    if f.state == Tracking.eTrackingState.OK.rawValue {
        if f.isMap.count != nKeys || f.isVO.count != nKeys { bad += 1 }
        let nl = f.currentKeys.count   // DrawFrame counts the left keys
        if f.nTracked != f.isMap[0..<nl].filter({ $0 }).count || f.nTrackedVO != f.isVO[0..<nl].filter({ $0 }).count { bad += 1 }
        if zip(f.isMap, f.isVO).contains(where: { $0 && $1 }) { bad += 1 }
    }
    if isRGBD && !f.currentDepth.isEmpty && f.currentDepth.count != f.currentKeys.count { bad += 1 }
    drawerStats.lock.lock()
    drawerStats.snapshots += 1
    drawerStats.maxPoints = max(drawerStats.maxPoints, m.mapPoints.count + m.referencePoints.count)
    drawerStats.maxKFs = max(drawerStats.maxKFs, m.keyFrames.count)
    drawerStats.inconsistent += bad
    drawerStats.lock.unlock()
}
var drawerThread: Thread? = nil
if drawers && threadsOn {
    let t = Thread {
        while true {
            drawerStats.lock.lock(); let s = drawerStats.stop; drawerStats.lock.unlock()
            if s { break }
            readDrawers()
            usleep(20000)
        }
    }
    t.start()
    drawerThread = t
}

var frames = ""
var located = 0
var times: [Double] = []
var kfAtLoc = -1, locKfAdded = 0
for ni in 0..<nImages {
    if ni == locAt { slam.ActivateLocalizationMode() }
    if ni == mapAt { slam.DeactivateLocalizationMode() }
    let tframe = seq.times[ni]
    var imuMeas: [IMU.Point] = []
    if isInertial && ni > 0 {
        while firstImu < seq.imuT.count && seq.imuT[firstImu] <= tframe {
            let a = seq.acc[firstImu], g = seq.gyro[firstImu]
            imuMeas.append(IMU.Point(a.0, a.1, a.2, g.0, g.1, g.2, seq.imuT[firstImu]))
            firstImu += 1
        }
    }
    let path0 = dataset == "tumrgbd" ? root + "/" + seq.left[ni] : seq.left[ni]
    let imLeft = loadGray(path0)
    var Tcw: Sophus.SE3f
    let a = Date()
    switch sensor {
    case .MONOCULAR, .IMU_MONOCULAR:
        Tcw = slam.TrackMonocular(imLeft, tframe, imuMeas)
    case .STEREO, .IMU_STEREO:
        Tcw = slam.TrackStereo(imLeft, loadGray(seq.right[ni]), tframe, imuMeas)
    case .RGBD, .IMU_RGBD:
        let dpath = dataset == "tumrgbd" ? root + "/" + seq.depth[ni] : seq.depth[ni]
        guard case .gray16(let w, let h, let px)? = imreadUnchanged(dpath) else { fail("Failed to load depth image at: \(dpath)") }
        Tcw = slam.TrackRGBD(imLeft, .u16(width: w, height: h, pixels: px), tframe, imuMeas)
    }
    let ttrack = Date().timeIntervalSince(a)
    times.append(ttrack)
    let state = slam.GetTrackingState()
    if state == Tracking.eTrackingState.OK.rawValue { located += 1 }
    let cm = slam.GetAtlas()!.GetCurrentMap()
    let nKF = cm.KeyFramesInMap(), nMP = cm.MapPointsInMap()
    if locAt >= 0 && ni == locAt { kfAtLoc = KeyFrame.nNextId }
    if locAt >= 0 && ni >= locAt && (mapAt < 0 || ni < mapAt) { locKfAdded = KeyFrame.nNextId - kfAtLoc }
    // FrameDrawer::Update's result, read under its mutex as oracle.cpp reads the C++ one (not through Snapshot(),
    // which a viewer thread may be calling; mnTracked / mnTrackedVO are DrawFrame's, so the flags are counted here)
    let fdr = slam.mpFrameDrawer!
    fdr.mMutex.lock()
    let fdState = fdr.mState, fdN = fdr.N, fdMap = fdr.mvbMap.filter { $0 }.count, fdVO = fdr.mvbVO.filter { $0 }.count
    fdr.mMutex.unlock()
    // the tracker's state after the mapper's turn (the C++ oracle reads it after --sync); with threads GetTrackingState
    let trkState = threadsOn ? state : slam.mpTracker!.mState.rawValue
    let M = Tcw.matrix3x4()
    var line = "\(ni) \(trkState) \(nKF) \(nMP) \(fdState) \(fdN) \(fdMap) \(fdVO)"
    for r in 0..<3 { for c in 0..<4 { line += " " + hexf(M[c][r]) } }
    frames += line + "\n"
    if drawers && !threadsOn && ni % 5 == 0 { readDrawers() }
    if pace {
        var T = 0.0
        if ni < nImages - 1 { T = seq.times[ni + 1] - tframe } else if ni > 0 { T = tframe - seq.times[ni - 1] }
        if ttrack < T { usleep(UInt32((T - ttrack) * 1e6)) }
    }
}
if let t = drawerThread {
    drawerStats.lock.lock(); drawerStats.stop = true; drawerStats.lock.unlock()
    while !t.isFinished { usleep(1000) }
}
try? frames.write(toFile: outDir + "/frames.txt", atomically: true, encoding: .utf8)

let atlas = slam.GetAtlas()!
slam.Shutdown()
_ = slam.WaitForThreads(5)
var most = 0
for map in atlas.GetAllMaps() { most = max(most, map.GetAllKeyFrames().count) }
if most > 0 {
    if dataset == "tumrgbd" {
        slam.SaveTrajectoryTUM(outDir + "/f_x.txt")
        slam.SaveKeyFrameTrajectoryTUM(outDir + "/kf_x.txt")
    } else {
        slam.SaveTrajectoryEuRoC(outDir + "/f_x.txt")
        slam.SaveKeyFrameTrajectoryEuRoC(outDir + "/kf_x.txt")
    }
}
var kpm: [String] = []
for m in atlas.GetAllMaps() where m.KeyFramesInMap() > 0 { kpm.append(String(m.KeyFramesInMap())) }
print("REFSTATS maps=\(kpm.count) kf_per_map=\(kpm.joined(separator: ",")) loc_kf_added=\(locKfAdded)")
if OrbSlamOptions.current.registerTimes {
    let t = slam.GetTimingStats()
    print("TIMES vdORBExtract_ms \(t.vdORBExtract_ms.count) vdStereoMatch_ms \(t.vdStereoMatch_ms.count) vdIMUInteg_ms \(t.vdIMUInteg_ms.count) vdPosePred_ms \(t.vdPosePred_ms.count) vdLMTrack_ms \(t.vdLMTrack_ms.count) vdNewKF_ms \(t.vdNewKF_ms.count) vdTrackTotal_ms \(t.vdTrackTotal_ms.count) vdKFInsert_ms \(t.vdKFInsert_ms.count) vdLMTotal_ms \(t.vdLMTotal_ms.count) vdLBA_ms \(t.vdLBA_ms.count) nLBA_exec \(t.nLBA_exec) vdPRTotal_ms \(t.vdPRTotal_ms.count) nLoop \(t.nLoop)")
}
if drawers {
    drawerStats.lock.lock()
    print("DRAWERS snapshots \(drawerStats.snapshots) inconsistent \(drawerStats.inconsistent) max_points \(drawerStats.maxPoints) max_keyframes \(drawerStats.maxKFs)")
    drawerStats.lock.unlock()
}
times.sort()
let median = times.isEmpty ? 0 : times[times.count / 2]
print(String(format: "frames %d, located %d, tracking median %.1f ms, longest %.1f ms", nImages, located, 1000 * median, 1000 * (times.last ?? 0)))
let stats: [String: Any] = ["frames": nImages, "located": located, "maps": kpm.count, "kf_per_map": kpm.joined(separator: ","),
                            "loc_kf_added": locKfAdded, "tracking_median_ms": 1000 * median]
if let data = try? JSONSerialization.data(withJSONObject: stats, options: [.sortedKeys]) {
    try? data.write(to: URL(fileURLWithPath: outDir + "/stats.json"))
}
slam.Release()
exit(0)
