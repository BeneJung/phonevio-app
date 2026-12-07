# map-serialization

Checks `StrayScanner/OrbSlamSwift/MapSerialization.swift` (PreSave / PostLoad of Atlas, Map, KeyFrame,
MapPoint; OrbSlamSwift/README.md E6 / E8) and the Map.swift / Atlas.swift parts it uses against the original
ORB-SLAM3 C++ (C++ ORB-SLAM3 build in `~/.orbslam3-upstream`, `liborbslam3.a`, never rebuilt).

    scripts/oss_check/map-serialization/build.sh <OrbSlamSwift folder> <outdir> run

Expected (exit 0):

    oracle: ADDRESS ORDER == ID ORDER: yes (32 KeyFrames, 533 MapPoints)
    MAP-SERIALIZATION ORACLE CHECK PASSED: all 58596 lines identical
    MAP-SERIALIZATION ROUND TRIP PASSED        (three times)

## What is compared

1. In-memory oracle, bit for bit. `main.swift` writes a seeded script; `oracle.cpp` runs it on the C++
   classes, `main.swift` on the port. The script builds an atlas of real data: map 0 with 20 EuRoC
   MH_01 keyframes (real ORB features and BoW, IMU preintegration from imu0, a camera the atlas does not
   store), map 1 with 12 TUM-VI room1 keyframes (KannalaBrandt8; two two-camera keyframes with right
   observations, one with an unstored right camera), cross-map observations / connections / parent /
   prev / merge edges, a bad keyframe and bad / replaced map points, an empty map. Then Atlas::PreSave,
   every mBackup* member dumped, a Boost load emulated (EMULOAD: every member that serialize() does not
   store is set to the default constructor's value; see oracle.cpp), Atlas::PostLoad, every restored
   reference (as ids), the derived state (Twc, Rcw, Rwc, Ow, mTrl, right pose, covisibility order,
   mpImuPreintegrated == &mBackupImuPreintegrated) and the rebuilt keyframe database dumped; then a
   second save and load of the loaded atlas. Floats as bit patterns. KeyFrames and MapPoints sit in one
   buffer each in the oracle, so the C++ address order equals the port's id order.
2. Round trip on real runs of the port (`--real`): PreSave, EMULOAD, PostLoad on the atlas of a full run;
   the dump after the load must equal the dump before it, written as what the atlas file can hold
   (references to unsaved objects as -1). Allowed, and counted, are only the differences the C++ has
   as well (listed in main.swift's header: no current map, inuse / bad not stored, default
   preintegration, mpImuPreintegrated = the backup copy, the full covisibility order, mTrl's -0). The
   rebuilt keyframe database must equal the run's (keyframe 0 aside, which LoopClosing never adds).
   `OSS_OPTIONS=threads` runs the System in threads mode (Map / Atlas locks under concurrency).

## Result (4 Dec 2026)

- Oracle: first run 6 lines differed, all the same cause: the C++ tests the `unsigned int`
  mnBackupIdCamera(2) with `>= 0` (always true), so a backup id -1 gives mpCamera(2) = NULL; the port
  kept the old camera. Fixed in MapSerialization.swift; then all 58,596 lines identical.
- Mutations of MapSerialization.swift, each caught: no UpdateBestCovisibles in KeyFrame::PostLoad (93
  lines), mBackupRefKFId reset in MapPoint::PreSave (15), no KeyFrameDatabase::add in Map::PostLoad
  (56,353), children not filtered by the saved set (2), mvBackupMergeEdgesId cleared in PostLoad (8),
  the camera fix reverted (6).
- Round trips passed: iphone-lego1 mono-inertial (33 keyframes), the same in threads mode,
  76f5cdbb01 mono (4 maps, 97 keyframes, 122 references cut by PreSave), 9559250e9a mono (2 maps),
  advio-15 mono-inertial (140 keyframes).

## The C++ PreSave on real atlases (noted at the gate of layer 2, 4 Dec 2026)

The original `Map::PreSave` / `MapPoint::PreSave` erase from the containers they iterate over
(`MapPoint::PreSave` calls `EraseObservation` inside its loop over `mObservations`; erasing the last
observation can, through `SetBadFlag`, remove the point from `mspMapPoints` while `Map::PreSave` iterates
over it). This is undefined behaviour: run in place on real atlases the C++ crashed with SIGSEGV in
`Map::PreSave` (room1-split, 76f5cdbb01; scripts/oss_check/loop-closing, `LC_NOPRECLEAN=1`). This check's
synthetic atlas does not reach it. The port iterates over copies (a documented deviation, MapSerialization.swift
header, PORTING.md X6). A C++ oracle that runs PreSave on real data needs a pre-clean first: erase every
observation by a bad keyframe or a keyframe of another map, as scripts/oss_check/loop-closing does; after that
the C++ and the port do the same.

## Finish step (5 Dec 2026)

The threads round trip (OSS_OPTIONS=threads) failed once with 1452 differing database words: keyframe 66 was saved
but not in the run's KeyFrameDatabase. Shutdown ends LoopClosing::Run after its current pass, so the newest
keyframes still in its queue never reach the database (the C++ does the same). The comparison now leaves out, in
threads mode only, the saved keyframes the run's database does not hold that are newer than every keyframe it holds
(printed as "keyframes still queued in the loop closer at Shutdown"). Re-run: all round trips PASSED (left out: [69]).
