# oss_check/system/exact

Whole-sequence, line-by-line comparison of the Swift port with the ORIGINAL C++ ORB-SLAM3 on one schedule
(end-to-end stage of the extensions workflow, round 2, 5 Dec 2026).

The C++ is run through `ORB_SLAM3::System` with its own threads, but with `--sync` (after each frame the caller
waits until the mapper is idle and the loop closer's queue is empty), which is the port's `OSS_MAPPER_LATENCY=0`
schedule. Until now such runs differed among themselves after a few frames (fr1_desk from frame 5), because the
C++'s `std::set` / `std::map` of `KeyFrame*` / `MapPoint*` iterate by address. `oracle.cpp` adds the bump allocator
of `../../local-mapping/oracle.cpp` (`OSS_BUMP=1`): KeyFrame, MapPoint and Map objects get addresses that grow
with creation, so address order = mnId order, the port's order (known deviation 3). Then the C++ run is
repeatable and the port can be compared with it frame by frame over whole sequences.

## How to run

    scripts/oss_check/system/exact/run.sh <OrbSlamSwift folder> <outdir> <case> <maxframes> [dumpframes]

`<case>`: stereo_euroc.MH_01_easy / V1_01_easy, stereo_inertial_euroc.*, stereo_tum_vi.room1_512,
stereo_inertial_tum_vi.room1_512, rgbd_tum.fr1_desk, rgbd_tum.fr3_long_office_household. `dumpframes`: a comma
list of frames after which both sides write `dump_<k>.txt` (keyframes with pose bits and matches, KeyFrameCulling's
statistic, map points with position bits, the current frame's matches; the C++ side also the values its
past-the-end reads of two-camera keyframes return, `UB` lines). The last line is `IDENTICAL` or `DIFFERENT`
after the first differing frame. The C++ side is reused when its `key.txt` matches.

## Results (5 Dec 2026)

| case, frames | live port | live port + `optimizer/schur_eigen_order.patch` |
|---|---|---|
| rgbd_tum.fr1_desk, all 573 | frame lines identical to frame 168; the map dumps from frame 165: one map point 1 ulp apart after a local BA | **identical, all 573 frames** (194 keyframes) |
| stereo_euroc.MH_01_easy, all 3682 | identical to frame 1995 (ATE 0.04951) | **identical, all 3682 frames**, f_ / kf_ files byte-identical (ATE 0.04959 both) |
| stereo_euroc.V1_01_easy, 1000 | identical (300 frames checked with this tool) | **identical, 1000 frames** |
| stereo_inertial_euroc.V1_01_easy, 1000 | - | **identical, 1000 frames** |
| stereo_tum_vi.room1_512, 1500 | identical to frame 624; then KeyFrameCulling's past-the-end reads (C++ undefined behaviour, below) | same (frame 624) |

So on the --sync schedule the C++ itself gives ATE 0.0496 on stereo MH_01, above the paced C++ reference
(0.0342-0.0458); the port's 0.0478 with mapper latency 2 is a schedule effect, not a translation error.

What this found in the port (fixed 5 Dec 2026):
- **First stereo frame, `mb`** (Frame.swift): the C++ constructor reads `mb` before it assigns it. Tracking's
  temporary Frame holds the previous frame's `mbf / fx` there, but on the very first frame the C++ behaves as
  `mb = 0` (maxD infinite): 544 stereo points on V1_01 frame 0 in every C++ run, the port had 545. The port now
  passes 0 on the first frame of the process; with it stereo EuRoC is identical from frame 0.
- **KeyFrameCulling on two-camera keyframes** (LocalMapping.swift): `mvDepth` has NLeft entries but the C++
  reads `mvDepth[i]` for right-camera indices too. Measured with the `UB` lines (60 keyframes of room1): the
  garbage is NaN, 0 or within [0, mThDepth] for 80-99 % of these points, i.e. they are counted; the port skipped
  all of them (-1). It now reads 0 (zero-filled memory, known deviation 4). The same loop reads
  `mvKeysRight[i]` (not `i - NLeft`): the port reads that element while `i < NRight` (defined) and `i - NLeft`
  past the end. What the C++ reads past the end (octaves of unrelated keypoints) cannot be reproduced; that is
  where stereo TUM-VI still parts from the C++ (frame 625; 533 when the port read `i - NLeft` also below NRight). For comparison: reading octave 0 past the end
  (zero-filled) gives 85 keyframes at frame 1500 against 64 for the C++ and 52 with `i - NLeft`; the port keeps
  `i - NLeft`, the keypoint the index names (as ORBmatcher's relocalisation search).

Remaining cause of differences on the pinhole / RGB-D / stereo-inertial paths: only the Schur-complement
summation order of `G2oOptimizer.swift` (`../../optimizer/README.md`). Its patch (`schur_eigen_order.patch` there) is
not applied: it changes 8 of the 16 mono regression runs, which must stay byte-identical.
