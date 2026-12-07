# keyframe-mappoint

Checks the extension parts of `StrayScanner/OrbSlamSwift/KeyFrame.swift`, `MapPoint.swift` and
`KeyFrameDatabase.swift` against the original ORB-SLAM3 C++ (OrbSlamSwift/README.md E1-E5 right camera, E9
locks). The monocular paths of the same files
are checked by `scripts/oss_check/keyframe` and `scripts/oss_check/map`.

    scripts/oss_check/keyframe-mappoint/build.sh <OrbSlamSwift folder or snapshot> <outdir> run [framesPerSequence]

Default 16 frames per sequence: about 1.5 min (builds included), 40 MB of frame files in
`<outdir>/work`, deleted at the end. Exit code 0 and `KEYFRAME-MAPPOINT CHECK PASSED` only if every dump
line is identical in all three runs. Needs `~/.orbslam3-upstream/build/macos/liborbslam3.a`
and its OpenCV (only linked), `vocabulary/ORBvoc.bin`, the datasets in `~/.orbslam3-upstream/datasets`
(EuRoC MH_01_easy, TUM-VI dataset-room1_512_16, TUM RGB-D fr1_desk), upstream's settings and timestamp /
association files, `scripts/oss_check/reference/settings/Stereo_TUM-VI.yaml`.

## How

`oracle.cpp` builds real frames with the C++ constructors: EuRoC MH_01 stereo (rectified with
Settings' maps as System::TrackStereo), TUM-VI room1 fisheye stereo (KannalaBrandt8 with lapping areas,
CLAHE as stereo_tum_vi.cc), TUM fr1_desk RGB-D (cvtColor, raw 16-bit depth). It draws a scenario and
writes it as a script (`work/script.txt`, one operation per line, positions and poses as float bit
patterns), executing every line on the C++ objects as it writes it, and dumps the results
(`work/cpp.txt`). `main.swift` executes the same script on the port (the port's Frame constructors on the
same prepared images) and dumps in the same format; the dumps are compared line by line. KeyFrames and
MapPoints are placement-new'ed into zero-filled arenas in creation order, so the C++ containers ordered by
address follow mnId as the port's (PORTING.md section 4) and the members the C++ constructors leave
uninitialised read 0 as in the port. The stereo Frame is built in storage whose `mb` holds bf / fx (the C++
reads mb before it sets it; see scripts/stereo_check/README.md).

The script runs three times on the port: sequential (CppMutex does nothing), with CppMutex locking as in
threads mode, and in a second binary whose CppMutex is an error-checking pthread mutex that stops on a
mutex locked twice by one thread (build.sh patches a copy of CppThreads.swift). All three must equal the C++.

## What is compared

| Part | Operations |
|---|---|
| KeyFrame(Frame, Map, KFDB) | N, NLeft, NRight, mvKeys, mvKeysUn, mvKeysRight, mvuRight, mvDepth, descriptors, mGrid, mGridRight, mvLeftToRightMatch / mvRightToLeftMatch, mTlr / mTrl, calibration, mbf / mb / mThDepth, bounds, grid factors, mDistCoef, mK_, BoW after ComputeBoW |
| Poses | GetPose / GetPoseInverse / GetCameraCenter / GetRotation / GetTranslation, GetRightPose / GetRightPoseInverse / GetRightCameraCenter / GetRightRotation / GetRightTranslation, GetRelativePoseTrl / Tlr |
| GetFeaturesInArea | bRight false / true: at left and right keypoints, random points, borders and outside, r = 0 |
| UnprojectStereo | every i < mvDepth.size() (hash per keyframe) |
| MapPoint(Pos, Map, Frame, idx) | left part, right part (Nleft != -1, idx >= Nleft) where the C++ index is in range (idx < Nright) |
| MapPoint(Pos, KF, Map) + AddObservation | left, right, both indices (stereo match), right only; nObs += 2 / += 1 |
| ComputeDistinctiveDescriptors, UpdateNormalAndDepth | with right observations; reference keyframe that sees the point in the left image, only in the right image, or not at all |
| Mutations | EraseObservation (also of the reference keyframe), KeyFrame::EraseMapPointMatch(MapPoint*), Replace, KeyFrame::SetBadFlag; UpdateConnections before and after |
| DetectNBestCandidates | the C++ function; query markers and scores after every query; with and without stale markers; a bad map |

Not compared (undefined in the C++): MapPoint(Pos, Map, Frame, idx) for a right index idx >= Nright (the
C++ reads mvKeysRight[idx] out of range; the port reads mvKeysRight[idx - Nleft]); a right-camera
GetFeaturesInArea on a keyframe with NLeft == -1 (the C++ indexes an empty mGridRight; the port traps; no
caller does it).

## Results

4 Dec 2026 (the port then still had the loop-query extension, so these figures include its lines): 16 frames per sequence, 48 keyframes, 2531 map
points, 9646 dump lines identical in all three runs; 30 frames per sequence: 90 keyframes, 4739 map
points, 18766 lines identical. Coverage at 30: 72 right-part frame constructors, 2019 map points with a
left + right observation, 1274 with a right-only one, 549 UpdateNormalAndDepth with a reference keyframe
that sees the point only in the right image, 295 with a reference keyframe that does not observe it, 870
right-camera area queries, 716 non-empty NBest loop lists.

Mutations of the port that the check catches (each fails the check): GetRightCameraCenter as
Tlr * Twc, GetRightRotation in the other order, GetFeaturesInArea reading mvKeys for bRight, the octave of a
right-only reference observation from mvKeys, nObs += 1 for a stereo observation, the frame constructor's
right-camera centre replaced by the left one, the `mnLoopWords > minCommonWords` condition dropped in the
accumulation (needs the stale-marker pass), UnprojectStereo's y as (v - cy) * (z * invfy), right
descriptor before left in ComputeDistinctiveDescriptors, the right observation not counted down in
EraseObservation, mGridRight copied from the left grid, left camera centres for right observations in
UpdateNormalAndDepth.

Fix from this check: MapPoint.GetFound took mMutexFeatures; the C++ GetFound is inline in MapPoint.h
without a lock (no caller in either; results unchanged).
