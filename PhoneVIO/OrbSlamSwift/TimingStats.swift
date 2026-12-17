//
//  TimingStats.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The timing statistics ORB-SLAM3 collects when it is built with REGISTER_TIMES (README.md
//  E10): the vectors of Tracking (vdRectStereo_ms ... vdTrackTotal_ms), LocalMapping (vdKFInsert_ms
//  ... nLBA_abort), LoopClosing (vdDataQuery_ms ... nFGBA_abort) and Frame (mTimeORB_Ext,
//  mTimeStereoMatch, which Tracking pushes into vdORBExtract_ms / vdStereoMatch_ms), collected into one
//  value the app can read (System.GetTimingStats), and the statistics of Tracking.cc (calcAverage,
//  calcDeviation, PrintTimeStats, TrackStats2File, LocalMapStats2File).
//  Changes: REGISTER_TIMES is a compile-time macro in the C++; here it is OrbSlamOptions.registerTimes
//  (off by default; it does not change any result). The vectors stay members of the classes that own
//  them in the C++, under the C++ names; TimingStats is a copy of all of them. std::chrono::steady_clock
//  is cppSteadyNow(): libc++ reads CLOCK_MONOTONIC_RAW on Apple platforms (mach continuous time in ns,
//  which keeps counting while the device sleeps), and so does the port (checked against the C++ clock
//  while the port was written; that check is not among scripts/oss_check). Reading the clock is the only use of time in the port; it never
//  feeds back into a result. calcDeviation's pow(x, 2) is written x * x: that is what the C++ computes
//  as it is built (-O3: clang folds pow(x, 2.0) into a multiplication); libm's pow differs from it in
//  the last bit for some inputs (1 of 1500 values in the check), so the product keeps the port equal to
//  the built C++ at any Swift optimisation level.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

/// std::chrono::steady_clock::now(), in nanoseconds (libc++ on Apple platforms: CLOCK_MONOTONIC_RAW).
@inline(__always) func cppSteadyNow() -> UInt64 {
    clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW)
}

/// std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(t1 - t0).count()
@inline(__always) func cppDurationMs(_ t0: UInt64, _ t1: UInt64) -> Double {
    Double(Int64(bitPattern: t1 &- t0)) / 1e6
}

/// phonevio, no C++ counterpart (threads mode, PORTING.md X5; finish review 5 Dec 2026): every append to
/// a REGISTER_TIMES vector and System.GetTimingStats' copy take this lock (a leaf lock; a no-op in the
/// sequential mode), so the app may read the statistics while the threads run.
let timingStatsMutex = CppMutex()

/// vector.push_back(v) of a REGISTER_TIMES vector: `cppTimingAppend(v) { vdX_ms.append($0) }`. The value is
/// computed before the lock (it may take other locks); the append, including Swift's access to the stored
/// array, runs under timingStatsMutex (an `inout` argument would start that access before the lock).
@inline(__always) func cppTimingAppend<T>(_ v: T, _ append: (T) -> Void) {
    timingStatsMutex.lock(); defer { timingStatsMutex.unlock() }
    append(v)
}

/// Every REGISTER_TIMES vector of ORB-SLAM3, as the app reads them (System.GetTimingStats()).
struct TimingStats {
    // Tracking (Tracking.h)
    var vdRectStereo_ms: [Double] = []
    var vdResizeImage_ms: [Double] = []
    var vdORBExtract_ms: [Double] = []
    var vdStereoMatch_ms: [Double] = []
    var vdIMUInteg_ms: [Double] = []
    var vdPosePred_ms: [Double] = []
    var vdLMTrack_ms: [Double] = []
    var vdNewKF_ms: [Double] = []
    var vdTrackTotal_ms: [Double] = []

    // LocalMapping (LocalMapping.h)
    var vdKFInsert_ms: [Double] = []
    var vdMPCulling_ms: [Double] = []
    var vdMPCreation_ms: [Double] = []
    var vdLBA_ms: [Double] = []
    var vdKFCulling_ms: [Double] = []
    var vdLMTotal_ms: [Double] = []
    var vdLBASync_ms: [Double] = []
    var vdKFCullingSync_ms: [Double] = []
    var vnLBA_edges: [Int] = []
    var vnLBA_KFopt: [Int] = []
    var vnLBA_KFfixed: [Int] = []
    var vnLBA_MPs: [Int] = []
    var nLBA_exec: Int = 0
    var nLBA_abort: Int = 0

    // LoopClosing (LoopClosing.h)
    var vdDataQuery_ms: [Double] = []
    var vdEstSim3_ms: [Double] = []
    var vdPRTotal_ms: [Double] = []
    var vdMergeMaps_ms: [Double] = []
    var vdWeldingBA_ms: [Double] = []
    var vdMergeOptEss_ms: [Double] = []
    var vdMergeTotal_ms: [Double] = []
    var vnMergeKFs: [Int] = []
    var vnMergeMPs: [Int] = []
    var nMerges: Int = 0
    var vdLoopFusion_ms: [Double] = []
    var vdLoopOptEss_ms: [Double] = []
    var vdLoopTotal_ms: [Double] = []
    var vnLoopKFs: [Int] = []
    var nLoop: Int = 0
    var vdGBA_ms: [Double] = []
    var vdUpdateMap_ms: [Double] = []
    var vdFGBATotal_ms: [Double] = []
    var vnGBAKFs: [Int] = []
    var vnGBAMPs: [Int] = []
    var nFGBA_exec: Int = 0
    var nFGBA_abort: Int = 0

    init() {}
}

// MARK: - Tracking.cc helpers

/// Swift trap fix (T: G1-2, G1-3): v[i] as TrackStats2File / LocalMapStats2File read it, 0 past the end
/// (the C++ reads past the end of the shorter vectors there: undefined behaviour; equal wherever it is defined).
fileprivate func statAt(_ v: [Double], _ i: Int) -> Double { i < v.count ? v[i] : 0 }
fileprivate func statAt(_ v: [Int], _ i: Int) -> Int { i < v.count ? v[i] : 0 }

/// calcAverage(vector<double>) of Tracking.cc
func calcAverage(_ v_times: [Double]) -> Double {
    var accum = 0.0
    for value in v_times { accum += value }
    return accum / Double(v_times.count)
}

/// calcDeviation(vector<double>, average) of Tracking.cc (pow(x, 2) as the -O3 build computes it: x * x)
func calcDeviation(_ v_times: [Double], _ average: Double) -> Double {
    var accum = 0.0
    for value in v_times { let d = value - average; accum += d * d }
    return (accum / Double(v_times.count)).squareRoot()
}

/// calcAverage(vector<int>) of Tracking.cc
func calcAverage(_ v_values: [Int]) -> Double {
    var accum = 0.0
    var total = 0
    for value in v_values {
        if value == 0 { continue }
        accum += Double(value)
        total += 1
    }
    return accum / Double(total)
}

/// calcDeviation(vector<int>, average) of Tracking.cc (pow(x, 2) as the -O3 build computes it: x * x)
func calcDeviation(_ v_values: [Int], _ average: Double) -> Double {
    var accum = 0.0
    var total = 0
    for value in v_values {
        if value == 0 { continue }
        let d = Double(value) - average
        accum += d * d
        total += 1
    }
    return (accum / Double(total)).squareRoot()
}

extension TimingStats {
    /// CV_VERSION of the OpenCV the C++ reference is built with (SessionInfo.txt, ExecMean.txt).
    static let cvVersion = "4.10.0"

    /// Tracking::PrintTimeStats: the mean and standard deviation of every vector. Writes ExecMean.txt
    /// (with TrackStats2File and LocalMapStats2File) into `folder` if given, as the C++ writes them
    /// into the working directory, and returns the text the C++ prints to cout (cout is not in
    /// std::fixed: precision 5 means %.5g there; the file is fixed with 5 decimals).
    /// `atlas` gives the "KFs in map" / "MPs in map" lines (the C++ reads mpAtlas); without it they
    /// are left out.
    @discardableResult
    func PrintTimeStats(_ folder: String? = nil, atlas: Atlas? = nil) -> String {
        if let folder = folder {
            TrackStats2File(folder, atlas: atlas)
            LocalMapStats2File(folder)
        }
        var out = ""   // cout
        var f = ""     // ExecMean.txt
        func g(_ x: Double) -> String { String(format: "%.5g", x) }
        func fx(_ x: Double) -> String { String(format: "%.5f", x) }
        // both streams, with the value formatted per stream
        func both(_ s: String) { out += s; f += s }
        func stat(_ label: String, _ v: [Double], tail: String = "\n") {
            let a = calcAverage(v), d = calcDeviation(v, a)
            out += "\(label): \(g(a))$\\pm$\(g(d))\(tail)"
            f += "\(label): \(fx(a))$\\pm$\(fx(d))\(tail)"
        }
        func stat(_ label: String, _ v: [Int], tail: String = "\n") {
            let a = calcAverage(v), d = calcDeviation(v, a)
            out += "\(label): \(g(a))$\\pm$\(g(d))\(tail)"
            f += "\(label): \(fx(a))$\\pm$\(fx(d))\(tail)"
        }

        out += "\n TIME STATS in ms (mean$\\pm$std)\n"
        f += " TIME STATS in ms (mean$\\pm$std)\n"
        both("OpenCV version: \(TimingStats.cvVersion)\n")
        both("---------------------------\n")
        both("Tracking\n\n")
        if !vdRectStereo_ms.isEmpty { stat("Stereo Rectification", vdRectStereo_ms) }
        if !vdResizeImage_ms.isEmpty { stat("Image Resize", vdResizeImage_ms) }
        stat("ORB Extraction", vdORBExtract_ms)
        if !vdStereoMatch_ms.isEmpty { stat("Stereo Matching", vdStereoMatch_ms) }
        if !vdIMUInteg_ms.isEmpty { stat("IMU Preintegration", vdIMUInteg_ms) }
        stat("Pose Prediction", vdPosePred_ms)
        stat("LM Track", vdLMTrack_ms)
        stat("New KF decision", vdNewKF_ms)
        stat("Total Tracking", vdTrackTotal_ms)

        // Local Mapping time stats
        out += "\n\n\n"
        out += "Local Mapping\n\n"
        f += "\nLocal Mapping\n\n"
        stat("KF Insertion", vdKFInsert_ms)
        stat("MP Culling", vdMPCulling_ms)
        stat("MP Creation", vdMPCreation_ms)
        stat("LBA", vdLBA_ms)
        stat("KF Culling", vdKFCulling_ms)
        stat("Total Local Mapping", vdLMTotal_ms)

        // Local Mapping LBA complexity
        out += "---------------------------\n"
        out += "\nLBA complexity (mean$\\pm$std)\n"
        f += "---------------------------\n"
        f += "\nLBA complexity (mean$\\pm$std)\n"
        stat("LBA Edges", vnLBA_edges)
        stat("LBA KF optimized", vnLBA_KFopt)
        stat("LBA KF fixed", vnLBA_KFfixed)
        stat("LBA MP", vnLBA_MPs, tail: "\n\n")
        both("LBA executions: \(nLBA_exec)\n")
        both("LBA aborts: \(nLBA_abort)\n")

        // Map complexity
        out += "---------------------------\n"
        out += "\nMap complexity\n"
        f += "---------------------------\n"
        f += "\nMap complexity\n"
        if let atlas = atlas {
            out += "KFs in map: \(atlas.GetAllKeyFrames().count)\n"
            out += "MPs in map: \(atlas.GetAllMapPoints().count)\n"
            let vpMaps = atlas.GetAllMaps()
            if !vpMaps.isEmpty {
                var pBestMap = vpMaps[0]
                for i in stride(from: 1, to: vpMaps.count, by: 1) {
                    if pBestMap.GetAllKeyFrames().count < vpMaps[i].GetAllKeyFrames().count {
                        pBestMap = vpMaps[i]
                    }
                }
                f += "KFs in map: \(pBestMap.GetAllKeyFrames().count)\n"
                f += "MPs in map: \(pBestMap.GetAllMapPoints().count)\n"
            }
        }

        f += "---------------------------\n"
        f += "\nPlace Recognition (mean$\\pm$std)\n"
        out += "---------------------------\n"
        out += "\nPlace Recognition (mean$\\pm$std)\n"
        stat("Database Query", vdDataQuery_ms)
        stat("SE3 estimation", vdEstSim3_ms)
        stat("Total Place Recognition", vdPRTotal_ms, tail: "\n\n")

        both("\nLoop Closing (mean$\\pm$std)\n")
        stat("Loop Fusion", vdLoopFusion_ms)
        stat("Essential Graph", vdLoopOptEss_ms)
        stat("Total Loop Closing", vdLoopTotal_ms, tail: "\n\n")
        f += "Numb exec: \(nLoop)\n"
        out += "Num exec: \(nLoop)\n"
        stat("Number of KFs", vnLoopKFs)

        both("\nMap Merging (mean$\\pm$std)\n")
        stat("Merge Maps", vdMergeMaps_ms)
        stat("Welding BA", vdWeldingBA_ms)
        stat("Optimization Ess.", vdMergeOptEss_ms)
        stat("Total Map Merging", vdMergeTotal_ms, tail: "\n\n")
        f += "Numb exec: \(nMerges)\n"
        out += "Num exec: \(nMerges)\n"
        stat("Number of KFs", vnMergeKFs)
        stat("Number of MPs", vnMergeMPs)

        both("\nFull GBA (mean$\\pm$std)\n")
        stat("GBA", vdGBA_ms)
        stat("Map Update", vdUpdateMap_ms)
        stat("Total Full GBA", vdFGBATotal_ms, tail: "\n\n")
        f += "Numb exec: \(nFGBA_exec)\n"
        out += "Num exec: \(nFGBA_exec)\n"
        f += "Numb abort: \(nFGBA_abort)\n"
        out += "Num abort: \(nFGBA_abort)\n"
        stat("Number of KFs", vnGBAKFs)
        stat("Number of MPs", vnGBAMPs)

        if let folder = folder {
            try? f.write(toFile: (folder as NSString).appendingPathComponent("ExecMean.txt"),
                         atomically: false, encoding: .utf8)
        }
        print(out, terminator: "")
        return out
    }

    /// Tracking::TrackStats2File: SessionInfo.txt and TrackingTimeStats.txt in `folder`. SessionInfo
    /// needs the atlas for its two counts (0 without it).
    func TrackStats2File(_ folder: String, atlas: Atlas? = nil) {
        func fx(_ x: Double) -> String { String(format: "%.6f", x) }
        var s = ""
        s += "Number of KFs: \(atlas?.GetAllKeyFrames().count ?? 0)\n"
        s += "Number of MPs: \(atlas?.GetAllMapPoints().count ?? 0)\n"
        s += "OpenCV version: \(TimingStats.cvVersion)\n"
        try? s.write(toFile: (folder as NSString).appendingPathComponent("SessionInfo.txt"),
                     atomically: false, encoding: .utf8)

        var t = "#Image Rect[ms], Image Resize[ms], ORB ext[ms], Stereo match[ms], IMU preint[ms], Pose pred[ms], LM track[ms], KF dec[ms], Total[ms]\n"
        for i in 0..<vdTrackTotal_ms.count {
            // Swift trap fix (T: G1-2): the C++ reads these vectors at i < vdTrackTotal_ms.size() although
            // several are shorter (vdPosePred_ms / vdLMTrack_ms / vdNewKF_ms miss the initialisation frames,
            // vdIMUInteg_ms the frames after a new map): undefined there; statAt gives 0 past the end.
            let stereo_rect = vdRectStereo_ms.isEmpty ? 0.0 : statAt(vdRectStereo_ms, i)
            let resize_image = vdResizeImage_ms.isEmpty ? 0.0 : statAt(vdResizeImage_ms, i)
            let stereo_match = vdStereoMatch_ms.isEmpty ? 0.0 : statAt(vdStereoMatch_ms, i)
            let imu_preint = vdIMUInteg_ms.isEmpty ? 0.0 : statAt(vdIMUInteg_ms, i)
            t += "\(fx(stereo_rect)),\(fx(resize_image)),\(fx(statAt(vdORBExtract_ms, i))),\(fx(stereo_match)),\(fx(imu_preint)),"
            t += "\(fx(statAt(vdPosePred_ms, i))),\(fx(statAt(vdLMTrack_ms, i))),\(fx(statAt(vdNewKF_ms, i))),\(fx(vdTrackTotal_ms[i]))\n"
        }
        try? t.write(toFile: (folder as NSString).appendingPathComponent("TrackingTimeStats.txt"),
                     atomically: false, encoding: .utf8)
    }

    /// Tracking::LocalMapStats2File: LocalMapTimeStats.txt and LBA_Stats.txt in `folder`.
    func LocalMapStats2File(_ folder: String) {
        func fx(_ x: Double) -> String { String(format: "%.6f", x) }
        var s = "#Stereo rect[ms], MP culling[ms], MP creation[ms], LBA[ms], KF culling[ms], Total[ms]\n"
        // Swift trap fix (T: G1-3): the C++ reads the other vectors at i < size() of the loop's vector
        // (past the end where they are shorter: undefined there); statAt gives 0 past the end.
        for i in 0..<vdLMTotal_ms.count {
            s += "\(fx(statAt(vdKFInsert_ms, i))),\(fx(statAt(vdMPCulling_ms, i))),\(fx(statAt(vdMPCreation_ms, i))),\(fx(statAt(vdLBASync_ms, i))),"
            s += "\(fx(statAt(vdKFCullingSync_ms, i))),\(fx(vdLMTotal_ms[i]))\n"
        }
        try? s.write(toFile: (folder as NSString).appendingPathComponent("LocalMapTimeStats.txt"),
                     atomically: false, encoding: .utf8)

        var t = "#LBA time[ms], KF opt[#], KF fixed[#], MP[#], Edges[#]\n"
        for i in 0..<vdLBASync_ms.count {
            // (vnLBA_* are pushed only for passes that ran a local BA, vdLBASync_ms for every pass)
            t += "\(fx(vdLBASync_ms[i])),\(statAt(vnLBA_KFopt, i)),\(statAt(vnLBA_KFfixed, i)),\(statAt(vnLBA_MPs, i)),\(statAt(vnLBA_edges, i))\n"
        }
        try? t.write(toFile: (folder as NSString).appendingPathComponent("LBA_Stats.txt"),
                     atomically: false, encoding: .utf8)
    }
}
