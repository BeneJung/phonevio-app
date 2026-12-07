//
//  OrbSlamOptions.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The run options of the port (PORTING.md, part "Extensions", section X4): the threads mode (E9),
//  the diagnostics that do not change results (E10, REGISTER_TIMES), and the parameters of the
//  sequential schedule (PORTING.md section 2), which are part of the reference. Both Boolean
//  options are off by default; with them off the port is the faithful translation of ORB-SLAM3
//  (ORB-SLAM3 commit 4452a3c, README.md "Reference"). The app passes
//  OrbSlamOptions() (all off).
//  How it is read: System.init stores the options it is given in OrbSlamOptions.current before it
//  creates anything, and nothing changes them while the System lives. Code anywhere in the port
//  reads OrbSlamOptions.current (process-wide, like ORB-SLAM3's static members Frame::fx and
//  friends): one System per process at a time.
//  Changes: none; this file is new (phonevio).
//  The Mac tools in scripts/ that read options by name (OSS_OPTIONS) compile with the check-only
//  extension scripts/plainport_shims/OrbSlamOptionsApply.swift.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

/// The run options of OrbSlamSwift. Defaults: ORB-SLAM3 as it is.
struct OrbSlamOptions: Equatable {

    // MARK: Threads (E9)

    /// Run local mapping, loop closing and the global bundle adjustment on their own threads, as
    /// ORB-SLAM3 does (real time on the phone). Results then depend on timing and differ from run
    /// to run. Off: the deterministic sequential schedule (PORTING.md section 2), the reference.
    var threads = false

    // MARK: Diagnostics (no effect on results)

    /// E10: record the time of each module as ORB-SLAM3 does when built with REGISTER_TIMES
    /// (System.GetTimingStats). Does not change results; costs a clock read per step.
    var registerTimes = false

    // MARK: Sequential schedule (PORTING.md section 2; part of the reference)

    /// Sequential mode only: frames the local mapper stays busy after it takes a keyframe
    /// (System.mMapperLatencyFrames). 2 models the threaded C++ on the Mac; 0 runs the mapper right
    /// after each frame.
    var mapperLatencyFrames = 2

    /// Sequential mode only: how much of the mapper's pass runs at once when it takes a keyframe
    /// (System.mMapperImmediateSteps): 0 nothing, 1 ProcessNewKeyFrame, 2 also MapPointCulling and
    /// CreateNewMapPoints.
    var mapperImmediateSteps = 2

    init() {}

    /// The options of the running System (set by System.init; read everywhere).
    nonisolated(unsafe) static var current = OrbSlamOptions()
}
