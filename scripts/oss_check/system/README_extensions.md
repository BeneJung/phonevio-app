# system: extensions (second workflow, 4 Dec 2026)

System.swift: TrackStereo / TrackRGBD, localisation-only mode, threads, atlas load / save, drawers, timing.
The mono / mono-inertial end-to-end check of the first workflow is `build.sh` / `run.sh` in this folder (README in
their headers). New here:

## depth_resize: System.resizeLinear(DepthImage, size) against cv::resize

    bash scripts/oss_check/system/depth_resize/build.sh <OrbSlamSwift folder> <outdir>

Builds oracle.cpp (links only the Mac OpenCV), writes cases.bin once (26 cases: 13 size pairs x CV_16U / CV_32F,
random data; 7.7 M pixels), compiles the folder with main.swift and compares bit for bit.
Pass: last line `DEPTH RESIZE CHECK PASSED`, exit 0. About 20 s (the C++ output is cached in <outdir>/cases.bin).

## modes: one driver for the sensor modes, localisation, threads, drawers, timing

    bash scripts/oss_check/system/modes/build.sh <OrbSlamSwift folder> <out file>
    <out> stereo|stereo_inertial|rgbd|mono <voc> <yaml> <dataset> <list> <prefix> [frames]
    python3 scripts/oss_check/system/modes/compare.py <reference mode> <seq> <prefix> [frames]

Environment: OSS_OPTIONS (threads, registerTimes ...), LOCALIZE_AT / MAPPING_AT (frame numbers),
DRAWERS=1 (reads the drawers' snapshots every 10th frame), MAPPER_LATENCY. compare.py scores the Swift run and the
five C++ reference runs (~/.orbslam3-upstream/reference) on the same time span (ATE after alignment, coverage, keyframes).
The driver is a check tool, not the runner; the dataset runner modes are scripts/oss_run (savers-runner unit).

## e2e: the six sensor modes end to end, threads, TSan, localisation (layer-3 verify, 4 Dec 2026)

    bash scripts/oss_check/system/e2e/build.sh <OrbSlamSwift folder> <bin dir> tsan
    JOBS=4 bash scripts/oss_check/system/e2e/run.sh <bin dir> <out dir> seq|lat0|threads|tsan|cpp|loc [case regex]
    python3 scripts/oss_check/system/e2e/compare.py <out dir> [phases]

- `main.swift` (sysrun): the System API driver with the dataset loops of scripts/oss_run (DatasetReaders.swift):
  OSS_OPTIONS, OSS_MAPPER_LATENCY, SYS_PACE=1 (sleeps T - t_track, as the C++ examples), SYS_LOCALIZE_AT /
  SYS_MAPPING_AT (ActivateLocalizationMode / DeactivateLocalizationMode at a frame), SYS_DRAWERS=1|frame (a viewer
  thread reading FrameDrawer and MapDrawer snapshots every 20 ms; sequentially every 5th frame on the caller), writes
  frames.txt (frame, state, keyframes, map points, FrameDrawer state / N / map / VO counts, Tcw as hex floats),
  f_x.txt / kf_x.txt (savers), REFSTATS, TIMES (registerTimes counts), DRAWERS.
- `oracle.cpp`: the ORIGINAL ORB_SLAM3::System (liborbslam3.a) with the same arguments and the same frames.txt;
  `--sync` waits after every frame until the LocalMapping queue is empty and the mapper accepts keyframes and the
  LoopClosing queue is empty (= sysrun with OSS_MAPPER_LATENCY=0). `--localize-at / --mapping-at` as above.
- `run.sh` phases: seq (oss_run vs sysrun with drawers and registerTimes: must be byte-identical), lat0, threads
  (5 paced runs per case, SYS_DRAWERS=frame), tsan (12 short excerpts, -sanitize=thread, unpaced, SYS_DRAWERS=1, half
  of them with a localisation interval), cpp (oracle --sync; cached in ${OSS_CACHE:-~/.cache/oss_check}/system-e2e; CPP_CASES /
  CPP_RUNS for other cases), loc (fr1_desk 250:400, synthetic RGB-D-inertial 1200:1600 and 600:800).
- `compare.py`: score.py (scripts/oss_check/reference) for every run; judging rule (never loosened): ATE of frames
  and keyframes within [min - w, max + w] of the five C++ reference runs (~/.orbslam3-upstream/reference, threaded, paced)
  with w = max(max - min, 10 % of the median), coverage >= C++ min - 0.02, maps <= C++ max, loops within C++ min..max.
  For RGB-D-inertial (no reference) the five oracle --sync runs are the range. lat0: identical prefix of frames.txt
  with each C++ --sync run (and C++ run 1 against the others). tsan: reports grouped by the first two named functions
  of both stacks. loc: keyframes and states while localising, keyframes after.
- `../rgbdi/`: the synthetic RGB-D-inertial sequence (no public dataset has RGB-D + IMU in the C++ example format):
  `render_depth.py <EuRoC V1_01_easy> <out>` renders cam0 depth (16-bit PNG, factor 5000) from the Leica scan
  (pointcloud0) at the ground-truth poses (T_CORR from align_icp.py: 1.7 deg / 5.8 cm), z-buffer at half resolution
  with 2x2 splats, 3x3 hole fill; cam0 / imu0 / ground truth are symlinked. Deterministic, ~8 min for 2912 frames.
  `EuRoC_RGBD_inertial.yaml`: EuRoC cam0 + IMU, Stereo.b 0.11, ThDepth 60, DepthMapFactor 5000.

Results (4 Dec 2026, machine shared with another workflow, load 20..1000):
- seq: all 15 cases byte-identical between oss_run and sysrun (+ drawers + registerTimes); drawer snapshots never
  inconsistent. Within the C++ ranges except: mono MH_01 0.0282 (below), mono-inertial MH_01 0.1285 (C++ 0.069..0.096,
  chaotic: C++ coverage 0.72..0.99, resets 2..75), mono-inertial TUM-VI 0.0183 better than C++ 0.033..0.041 (identical
  after 10 s; only the first 5 s before the IMU initialisation differ: schedule), RGB-D fr1_desk coverage 0.85
  (RECENTLY_LOST frames 158..251 with mapper latency 2; latency 1 and 0: coverage 1.0, ATE 0.0169 / 0.0175).
- mono MH_01 (seq 0.0282, threads 0.018..0.039 vs C++ 0.0146..0.0199): schedule, not logic. With the --sync schedule
  (lat0, 1699 s) the Swift run gives ATE 0.0149, 543 keyframes, against C++ --sync 0.0173 / 0.0362 / 0.0659 with
  531..538 keyframes (3 runs, cached); online-pose ATE (online_ate.py, all 3682 frames) Swift lat0 0.0232, C++ --sync
  0.0195 / 0.0254 / 0.0259, Swift seq 0.0291, threads 0.024..0.035. The first difference is at frame 2 (third keyframe,
  640 vs 642 map points), where the C++ --sync runs differ among themselves too (642 / 644): the C++ keyframes'
  addresses are not in mnId order (one run: KF0 0x..64000 > KF1 0x..45400 > KF2 0x..d1400), so its pointer-ordered
  containers iterate differently from run to run (known deviation 3, the port orders by mnId).
  `online_ate.py <mode.seq> <times file> <n> <frames.txt>...`: ATE of the tracker's online poses over the first n frames.
- lat0 vs oracle --sync: RGB-D-inertial bit-identical for 109 frames (initialisation, first keyframes), then container
  order (port orders by mnId, known deviation 3) and the bad-IMU latch (known deviation 2); C++ --sync runs differ
  among themselves from frame 109 / 117 / 149. fr1_desk: C++ --sync runs differ among themselves from frame 5; the
  Swift run equals C++ run 4 for 19 frames. Tolerance = the C++ run-to-run spread.
- threads: 75 paced runs, no crash, no hang (with SYS_DRAWERS=frame); 66 of 75 within the rule. The 9 others:
  mono MH_01 2/5, mono-inertial MH_01 1/5 (better than C++), mono-inertial TUM-VI 2/5 (lost once before the IMU
  initialisation, then the C++ reset path), fr1_desk 2/5 coverage 0.85, stereo-inertial MH_01 1/5 coverage 0.964,
  RGB-D-inertial 1/5 loops 16 (C++ 0..8). The Swift tracking is 1.7..3x slower than the C++ (median 17..52 ms vs
  10..20 ms) under the shared load, so the threaded mapper accepts fewer keyframes (e.g. fr1_desk 73..108 vs 145..162);
  the losses occur in the runs with the fewest keyframes.
- tsan: every report is one of (a) MapDrawer.Snapshot against the mapper / tracker (cross-unit, see below), (b) the
  unsynchronised scalar accesses that the C++ has as well (Tracking::mState: LocalMapping.cc 1422 / System.cc 389,
  GetMatchesInliers, mbAbortBA via RequestStop / InterruptBA, MapPoint tracking fields of isInFrustum), (c) the
  driver's own statistics (fixed). stereo V1_01: no report.
- loc: fr1_desk C++ / Swift lat0 / Swift threads: no keyframe while localising (loc_kf_added=0), mapping resumes after.
  RGB-D-inertial: the C++ DEADLOCKS in both intervals (frame 1301 and 606): tracking lost in localisation mode before
  the inertial BA2 -> Tracking calls LocalMapping::RequestResetActiveMap, which waits for a mapper that is stopped.
  The Swift threads mode has the same wait (faithful); the sequential mode runs the reset inline and goes on.
- Known: MapDrawer.Snapshot reads Map.msOptKFs / msFixedKFs without the map mutex while the local BAs mutate them,
  plus COW buffers of the map containers: SIGSEGV after 64 s in a threads run with SYS_DRAWERS=1.
- regression.sh on the verified folder: REGRESSION: IDENTICAL (16 runs). System.swift needed no change.
