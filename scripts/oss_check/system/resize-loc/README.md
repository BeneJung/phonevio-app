# oss_check/system/resize-loc

Check of two parts of `System.TrackMonocular` (StrayScanner/OrbSlamSwift/System.swift) added at the gate of
layer 2 (4 Dec 2026). The rest of the unit "system" is checked by `scripts/oss_check/system`.

    scripts/oss_check/system/resize-loc/build.sh <OrbSlamSwift folder> <outdir> run [<n> [<loc frames> <on> <off>]]

Pass: `RESIZE-LOC CHECK PASSED` (about 1.5 min; the C++ output is cached in ${OSS_CACHE:-~/.cache/oss_check}/system-resize-loc,
keyed by the shasum of oracle.cpp and the command line).

1. **Image resize** (Settings' `Camera.newWidth` / `newHeight`; `cv::resize` INTER_LINEAR through OrbCV.swift).
   `oracle.cpp` runs the ORIGINAL `ORB_SLAM3::System` (liborbslam3.a, MONOCULAR, threaded, unpaced) on the first
   n (200) frames of EuRoC MH_01 with the unmodified `Examples/Monocular/EuRoC.yaml` (752 x 480 resized to
   600 x 350), fed as mono_euroc.cc does; the port runs `System.TrackMonocular` the same way. After every frame
   both write the count and an FNV-1a hash of every keypoint of `GetTrackedKeyPointsUn()` (pt, size, angle,
   response as float bits, octave). The keypoints depend only on the resized image and on which extractor the
   tracking thread chooses, so the threads do not matter. Must be identical (`RESIZE IDENTICAL`).
2. **Localisation-only mode** (E7, the mode-change block of System::Track*). The port alone, 900 frames, the mode
   on from frame 600 to 800: `system` calls `ActivateLocalizationMode` / `DeactivateLocalizationMode`, `manual`
   does the C++ block's steps by hand before TrackMonocular (RequestStop, InformOnlyTracking(true);
   InformOnlyTracking(false), Release), as scripts/oss_check/tracking ext/main.swift `--full` did. The per-frame
   dumps (state, keyframes / map points, KeyFrame.nNextId, mapper stopped, mbOnlyTracking, pose bits) must be
   identical (`LOC IDENTICAL`), and `system` checks the behaviour (`LOC BEHAVIOUR OK`): while on, mbOnlyTracking,
   the mapper stopped, no keyframe and no map point added (a reset / new map is the new reference, as in the C++);
   after the switch back, mapping resumes (at least one keyframe). How localisation-only tracking compares with
   the threaded C++ statistically is scripts/oss_check/tracking `--run-loc`.

## Result (4 Dec 2026, live folder after the gate of layer 2)

    RESIZE IDENTICAL (200 frames, frame 0: 4900 keypoints; the map initialised in both with 202 points)
    LOC IDENTICAL (900 frames)
    loc frames 200, tracked OK 200, keyframes created after the switch back: 4
    RESIZE-LOC CHECK PASSED

Before the fix the port tracked the full-size image with the scaled calibration (frame 0: 5003 keypoints).
