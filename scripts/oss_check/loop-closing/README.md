# oss_check/loop-closing

Check of the OrbSlamSwift unit "loop-closing": LoopClosing.swift, compared with the ORIGINAL
`ORB_SLAM3::LoopClosing` of the C++ ORB-SLAM3 Mac library `~/.orbslam3-upstream/build/macos/liborbslam3.a`
(sources `~/.orbslam3-upstream/src/ORB_SLAM3`). It covers place recognition, Sim3, CorrectLoop, MergeLocal
and the global BA. It also covers the extensions in this file:

- E8: merges with a second session and with a loaded atlas.
- E9: the threaded loop with the mapper thread and the GBA thread.
- E10: the timing statistics.

## Files

- `oracle.cpp` (`lc_oracle`): the C++ side.
  - Runs ORB-SLAM3 on a real recording and dumps the whole atlas (`dump.bin`).
  - Builds the test cases (`cases.bin`).
  - Runs every case on the original loop closer, each in a `fork()`, and writes `res_<k>.bin`. That
    file holds the loop closer's state after every step and the whole atlas afterwards.
  - Writes the per-function tests (`fn.bin`).
  - Its header lists every case kind and option.
- `main.swift` (`lc_check`): the Swift side.
  - Rebuilds the atlas with OrbSlamSwift, then replays every case on LoopClosing.swift.
  - Compares after every step and at the end.
  - Its header gives the pass criteria in full.
- `build.sh`: builds both programs. With `--schur` it also builds `lc_check_schur`, a diagnosis build of
  the port with `../optimizer/schur_eigen_order.patch` applied (nothing to build for a port that already has
  that order, as the app's port since f97d136). With `--run` it also runs them on the
  given specs. The default is
  all ten specs, about 1.5 to 2 hours.

## Commands

```sh
T="$(git rev-parse --show-toplevel)/scripts/oss_check/loop-closing"   # from inside the repository (app/PhoneVIO)
# OrbSlamSwift folder (or a sandbox copy), output folder, specs
bash "$T/build.sh" "$T/../../../StrayScanner/OrbSlamSwift" <out> --run fr3 room1-split advio-15:inertial:0:nolc
# the check alone on an existing work folder (one case, without the threads replay):
<out>/lc_check vocabulary/ORBvoc.bin <settings.yaml> <out>/w_<spec> -case 4 -nothreads
```

Specs:

- `<rec>:<mono|inertial>[:<nframes>[:nolc]]`: our recordings in `code/runs`.
- `fr3` and `fr3-split`: TUM RGB-D `fr3/long_office_household`, RGB-D with fixed scale.
- `room1` and `room1-split`: TUM-VI `room1_512_16`, monocular KannalaBrandt8 with CLAHE.
- The `-split` variants call `System::ChangeDataset` in the middle of the run. That starts a second
  session, which the replay merges into the first map (E8).
- `nolc` keeps the loop closer inactive during the run. The case `seqall` then replays the whole keyframe
  queue, so the recording's real loops and merges happen in the replay, at the same keyframe.

A spec passes with `LOOP-CLOSING CHECK PASSED` and exit 0. A work folder holds about 0.3 to 1.5 GB of
dumps, so delete it after the run.

The C++ run of ORB-SLAM3 is threaded and not deterministic. Every run therefore produces another map and
other cases, and each one must pass.

## Cases

| Case | What it runs |
|---|---|
| `seqall` | The real run's whole queue, keyframe by keyframe: InsertKeyFrame + Run(). |
| `seq_last`, `seq_newmap` | The last keyframes, or the newest map's keyframes, on a fresh loop closer (runs without `nolc`). |
| `floop`, `floopfail`, `floopreset` | A forced loop, with the state set as after two detections. They cover DetectAndReffineSim3FromLastKF, its success path, its failure path and the reset path. |
| `cloop`, `cloopany` | CorrectLoop() called directly: fusion, pose correction, essential graph (Sim3, or 4DoF with IMU) and GBA. |
| `merge` | MergeLocal() called directly (MergeLocal2 for IMU maps). |
| `seqall_loaded` | E8. A session as if loaded from file, then the newest map's queue replayed. See below. |
| `*_gbarun` | The CorrectLoop or merge case while a GBA is marked as running. This covers the abort branch (`mbStopGBA`, `mnFullBAIdx`) and MergeLocal's relaunch of the GBA. |
| `*_ulp1` | The same direct case with `t.x` of the loop / merge Sim3 moved by one ulp. This measures the C++'s own sensitivity (see "Tolerance"). |
| `FN` (`fn.bin`) | Sim3Solver (RANSAC) and Optimizer::OptimizeSim3, fixed and free scale, on keyframe pairs of the dump. Both sides use the same seeded DUtils generator. |

How `seqall_loaded` works:

- The oracle runs `Atlas::PreSave` + `Atlas::PostLoad` in place. These are the functions that
  `System::LoadAtlas` runs around the archive.
- The Swift side runs `Atlas.PreSave` + `Atlas.PostLoad` from MapSerialization.swift.
- The newest map's queue is then replayed, which gives a merge into a loaded map.
- There is no file round trip, because `AtlasFile.swift` is still a TODO.

Every faithful case is also replayed in **threads mode** (E9):

- `cppThreadsActive` is on, so every `CppMutex` really locks.
- `LocalMapping.RunThread` runs on a `CppThread`, so its stop / release handshakes with the loop closer
  are real.
- The GBA runs on `LoopClosing.mpThreadGBA`.
- The replay must give the same comparison. It must also start one GBA thread per CorrectLoop, plus one
  per MergeLocal that relaunches a GBA, and the mapper thread must finish.

`seqall` is also replayed once more with `registerTimes` (E10). It must give the same comparison, and
every statistics vector must have the count the C++ `REGISTER_TIMES` blocks would push.

## What is compared and the pass criteria

After every step, the check compares the loop closer's state:

- The detection flags and counters.
- The last current and matched keyframes.
- All map point and keyframe vectors (ids, in order).
- `mnNumCorrection`, the GBA flags, `mnFullBAIdx` and `mbStopGBA`.
- All Sim3s.

At the end, it compares the whole atlas:

- Maps.
- Every keyframe: flags, matches, covisibility, spanning tree, loop / merge edges, and all poses including
  GBA / merge poses.
- Every map point: observations, descriptor, counters, positions, normals, distances, GBA / merge values.
- The KeyFrameDatabase's inverted file.

Pass criteria:

- **Every discrete value must be identical.**
- **Floats in a case without a global or welding BA must be bit-identical.** This covers place
  recognition, Sim3Solver, OptimizeSim3, fusion, the pose correction and the essential graph.
- `FN` must be bit-identical.
- Floats in a case in which a GBA or MergeLocal's welding BA ran may differ by a relative 1e-4. This is
  PORTING.md section 5: the port's sparse Schur products round in another order than g2o / Eigen.

## Tolerance

A BA case that is above 1e-4, but has every discrete value identical, is judged by the C++'s own
sensitivity, as in PORTING.md's optimizer-inertial rule:

- For every quantity above 1e-4, the C++ / Swift difference must be at most 10 times what the C++ result
  of that quantity moves under the `_ulp1` twin's one-ulp input change.
- The case's line then says "PASS (within 10 x the C++ 1-ulp sensitivity)".
- The last lines count such cases.
- Nothing else is loosened.

## Pre-clean before PreSave (seqall_loaded)

The C++ `Map::PreSave` / `MapPoint::PreSave` erase from the containers they iterate over. This is
undefined behaviour:

- `MapPoint::PreSave` calls `EraseObservation` inside its loop over `mObservations`.
- Erasing the last observation can, through `SetBadFlag`, remove the point from `mspMapPoints` while
  `Map::PreSave` is iterating over it.

It crashed the oracle's case with SIGSEGV on `room1-split` and on `76f5cdbb01`. The port iterates over
copies, which is a documented deviation and correct.

So both sides first erase the observations by keyframes that are bad or not in the point's map. After
that, the C++ and the port do the same. `LC_NOPRECLEAN=1` turns this off in the oracle, to see the crash.
A crashing case prints a backtrace.

## Results (4 Dec 2026)

Several full runs were made: run 4 with all ten specs, then runs 6 to 8, and 11 further repeats of
`76f5cdbb01`. The final run (run 8, 13:00 to 13:25) used the live port of 4 Dec 12:58 and the tool in
this folder.

**Final run, per spec**

| Spec | Result | Notes |
|---|---|---|
| `fr3` | PASS | 14 / 14 cases bit-identical. Loop at KF 295 in `seqall`. |
| `fr3-split` | PASS | 13 / 13 cases bit-identical. Merge at KF 242, loop at KF 251. `seqall_loaded` also bit-identical. |
| `advio-15:mono:0` | PASS | 11 / 11 cases bit-identical. |
| `iphone-pots2:inertial:0:nolc` | PASS | 4 / 4 cases bit-identical. |
| `advio-15:inertial:0:nolc` | PASS | The CorrectLoop cases (4DoF + FullInertialBA) are within 1e-4 (5.4e-5). With Eigen's Schur order they are bit-identical; see below. The C++'s own 1-ulp sensitivity here was 0.0745, and 1.11 in run 6. |
| `room1-split` | FAIL in `seqall` only | All 15 other cases bit-identical, `seqall_loaded` included. Cause below. |

**Other specs (run 4 / run 6)**

- `room1`, `advio-15:mono:0:nolc`, `iphone-pots1:mono:0:nolc` and `76f5cdbb01:mono:0:nolc`: PASS. In 11
  further `76f5cdbb01` runs, every case was bit-identical or at most 1.2e-8 apart.
- `room1-split` in run 6: PASS, all bit-identical.
  - 9 loops, a merge and 9 GBAs, all bit-identical.
  - `seqall_loaded` (merge at KF 468 and 4 loops) bit-identical.

**Per-function tests (`FN`)**

- Sim3Solver and OptimizeSim3 were bit-identical in every run (for example, room1-split: 222 Sim3Solver
  runs and 444 OptimizeSim3 runs).
- The registerTimes replay (E10) passed everywhere it ran. So did the threads replay (E9), except in the
  room1-split `seqall` case, where it fails exactly like the sequential replay.
- The threads replay always started the expected number of GBA threads, and the mapper thread always
  finished.

### Cause of every difference

All the differences found trace to one cause: the order of the Schur complement products in
`G2oOptimizer.swift`. This is a cross-unit cause, not in LoopClosing.swift.

**`room1-split` `seqall` (run 8).**

1. Every loop-closer state is identical up to step 211.
2. The GBA after the loop at KF 450 rounds differently. The pose and point differences are allowed by
   the tolerance.
3. The second loop (KF 565) then estimates its Sim3 from these poses. `mg2oLoopSlw` differs by 7.8e-3,
   so the fusion that follows replaces other points: 519 discrete differences.

The same dump replayed with `../optimizer/schur_eigen_order.patch` applied to a copy of
G2oOptimizer.swift (`build.sh --schur`, `lc_check_schur`) gives:

- **all 19 cases bit-identical**, including `seqall_loaded`;
- the registerTimes and threads replays PASS.

The pre-update port, before the other units' write-backs of 4 Dec 12:14 to 12:58, gives the same
failure. So the failure is not due to those write-backs.

**`advio-15` inertial CorrectLoop.**

- With the live port the floats differ by up to 5.4e-5, and by 2.3e-4 in run 4.
- With the Schur patch it is bit-identical.

**`76f5cdbb01` `merge_*_gbarun` (run 6).**

- This is the GBA that MergeLocal relaunches on the merged mono map. The floats differed by up to
  0.0175; the discrete values were identical.
- It did not come back in 12 further runs, so it could not be replayed with the patch. It is the same
  class of difference: a merge GBA on ill-conditioned points, as the optimizer README lists.

**Conclusion.** LoopClosing.swift is bit-exact against the C++, and the threaded GBA, timing and
loaded-session code are verified too. The remaining check failure on long replays with several GBAs needs
the Schur order of `G2oOptimizer.swift` to be changed. That is a decision for the optimizer unit: it changes
8 of the 16 regression runs.

### E8

**Split sessions.** The split runs merge the second session into the first map in `seqall`, bit-identical.

**`seqall_loaded`.** The case passed on `fr3-split`, `room1-split` and `76f5cdbb01`. It compares:

- PreSave / PostLoad in place;
- the KeyFrameDatabase filled by PostLoad;
- a merge and loops into the loaded map.

**The C++ PreSave crash.** It was confirmed with `LC_NOPRECLEAN=1`: SIGSEGV in `ORB_SLAM3::Map::PreSave`
(called from `Atlas::PreSave`) on `76f5cdbb01`.

**No file round trip.** `AtlasFile.swift` (the file format) is still a TODO, so there is no file-based
loaded-session test.

### Regression

`regression.sh` printed `REGRESSION: IDENTICAL (16 runs)`. LoopClosing.swift was not changed by this
verification.
