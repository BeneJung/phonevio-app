# oss_check/frame

Checks `StrayScanner/OrbSlamSwift/Frame.swift` (and the free functions it calls in
`FrameStereo.swift`) bit for bit against the ORIGINAL `ORB_SLAM3::Frame` of the C++ ORB-SLAM3 build
`~/.orbslam3-upstream/src/ORB_SLAM3`, linked from `~/.orbslam3-upstream/build/macos/liborbslam3.a` (never
rebuilt). One build script, two parts:

    build.sh <OrbSlamSwift folder or snapshot> <outdir> run                  # monocular
    build.sh <OrbSlamSwift folder or snapshot> <outdir> stereo [framesPerSequence]   # E1-E5
    build.sh <OrbSlamSwift folder or snapshot> <outdir> all [framesPerSequence]

Exit code 0 only if everything compared is identical. The port is pure Swift; the xcframework is
linked only for an old snapshot that still imports the C module ORBSLAM3.

## Monocular (first workflow): `run`

`FRAMES=<frames.txt> build.sh <folder> <out> run` (frames.txt: the 16 test frames, one PNG path per
line; default `../reference/frames.txt`). `main.swift` writes the cases (frames of every recording in `code/runs`, zero and synthetic
distortion, a featureless image), `oracle.cpp` runs the C++ Frame: monocular constructor, copy,
ComputeBoW, grid, GetFeaturesInArea, poses and IMU pose, isInFrustum, ProjectPointDistort.
Last line `FRAME CHECK PASSED`. Details in the header of main.swift.

## Stereo, RGB-D and two cameras (E1-E5): `stereo`

Three programs, about 1.5 minutes in all at 100 frames per sequence (plus about 3 minutes to build);
1.1 GB of case files in `<outdir>/work`, deleted at the end.

1. `stereo_case_oracle` = `scripts/stereo_check/oracle.cpp`: images as the C++ System prepares them
   (EuRoC MH_01 / V1_01 rectified with Settings' maps, TUM-VI room1 512 with CLAHE, TUM RGB-D
   fr1_desk / fr3_long_office_household grey + 16-bit depth), plus stereo_check's synthetic and
   targeted cases; builds the C++ Frames and writes their results (`case_<k>.bin`).
2. `frame_stereo_oracle` = `stereo_oracle.cpp`: on the same cases (not stereo_check's unit
   cases of modes >= 3, not the 11 cases where the C++ throws) the frame life as Tracking has it:
   - A = first frame (statics computed), every member written (N, Nleft, Nright, monoLeft /
     monoRight, keys of both cameras, mvKeysUn, both descriptor blocks, mvuRight, mvDepth,
     mvpMapPoints / mvbOutlier, the match vectors, matched mvStereo3Dpoints, GetRelativePose*,
     mRlr / mtlr, mGrid, mGridRight, the viewer maps, imgLeft / imgRight, mK_, mDistCoef, mb, mbf,
     mThDepth, scale vectors, pointers set or NULL, the statics, pose and velocity), ComputeBoW;
   - SetPose / SetVelocity on A, then the static calibration members perturbed (not fx);
   - B with pPrevF = A (statics kept, velocity taken over, mpPrevFrame), every member; 80 random
     GetFeaturesInArea queries of both cameras (also at keypoints); UnprojectStereo /
     UnprojectStereoFishEye under a random pose;
   - B's BoW, some outliers and viewer entries, C = Frame(B) (copy constructor; mGridRight only
     if Nleft > 0, no images): every member, BoW, 80 queries;
   - 80 random map points MapPoint(Pos, Map*, &C, idxF), for fisheye also from right keypoints
     (where the C++ index is in range), some with reversed / random normals and shrunk
     distances; C.isInFrustum under four poses (cos limits 0.5, -1, 0, 0.9), every tracking field.
   Random inputs are written as `in.*` sections of `ext_<k>.bin`. Poses travel as quaternion +
   translation and both sides rebuild them with SE3f(q, t) (renormalising a quaternion is not
   idempotent in float: using the pose itself on the C++ side gave 1-ulp differences in 12 cases).
3. `frame_stereo_check` = `stereo/main.swift` + the folder: builds the port's real Frames with
   the three constructors from the same images (`Frame(imL, imR, ...)`, `Frame(imGray, imDepth, ...)`,
   `Frame(imL, imR, ..., pCamera2, Tlr, ...)`) and compares
   - with case_<k>.bin (stage 1, the former `oss_check/frame-stereo`): keypoints, descriptors and
     pyramid hashes, N / Nleft / Nright / monoLeft / monoRight, mvuRight, mvDepth, matches,
     mvStereo3Dpoints, vconcat descriptors, mTlr / mTrl, statics and mb, both grids, 53
     GetFeaturesInArea queries per frame, Unproject*, isInFrustum on the oracle's map points under
     six poses, UndistortKeyPoints / ComputeImageBounds for the distorted RGB-D cases;
   - with ext_<k>.bin (stage 2): every section above, strictly byte for byte.

Values the C++ leaves uninitialised are not compared (stereo_oracle.cpp header lists them). The
one tolerance, in stage 1 only: a NaN against a NaN of the other sign counts as equal (6 values,
map points at infinity from +inf depth, where Eigen's contracted fmsub negates a NaN; see
`scripts/stereo_check/README.md`). Stage 2 has no tolerance.

Options: `OSS_OPTIONS=threads,registerTimes <out>/frame_stereo_check <out>/work` runs the port's
constructors with the right image extracted on its own thread and the REGISTER_TIMES blocks on.
Results must stay identical, and the check requires mTimeORB_Ext > 0 and (stereo, fisheye)
mTimeStereoMatch > 0 exactly when registerTimes is on (0 when off; RGB-D has no stereo timer, as
in the C++), and copy() to copy them.

## Results

4 Dec 2026, verify phase of unit "frame" (snapshot of OrbSlamSwift with Frame.swift /
FrameStereo.swift as wired in layer 1), `stereo 100`:
`FRAME STEREO CHECK PASSED: 827 cases, every section bit-identical`; stage 1: 9233 sections; stage 2
(frame life): 632 cases, 30848 sections. Coverage: 441535 stereo keypoints (191030 with depth),
238624 fisheye keypoints (18832 stereo matches), 228092 RGB-D keypoints (200539 with depth);
100640 GetFeaturesInArea queries in stage 2 (51424 of the right camera); 201280 isInFrustum tests
in stage 2 (15535 in view of the right fisheye camera), 1289 map points made from right keypoints.
The same with `OSS_OPTIONS=threads,registerTimes` and `OSS_OPTIONS=registerTimes`.
Monocular part, same snapshot, `run` with the 16 test frames: `FRAME CHECK PASSED`, 1978/1978
sections in 66 cases.
Mutations of the port that stage 2 catches and stage 1 cannot: copy() without mGridRight
(22 cases), the stereo constructor without the velocity of pPrevF (104), copy() without
mmMatchedInImage (144); also mnTrackScaleLevelR not reset in the two-camera isInFrustum (22).

Layer-1 gate, 4 Dec 2026: the Swift programs are now built with `-O -wmo` (the app's and oss_run's
build mode; before, `-O` only). `all 100` on the live folder: `FRAME CHECK PASSED` (1978/1978
sections, 66 cases) and `FRAME STEREO CHECK PASSED: 827 cases, every section bit-identical` (9233
sections; frame life 632 cases / 30848 sections).

Re-run 5 Dec 2026: the port's stereo constructor passes mb = 0 on the first frame of the process (the C++ reads an
uninitialised mb there, which behaves as 0; OrbSlamSwift/README.md, "Deviations"). stereo_oracle.cpp pins mb = 0
while `Frame::mbInitialComputations` is true (frame A), bf / fx otherwise; stage 1 compares with stereo_check's dumps,
whose storage holds bf / fx even for a first frame, so stereo/main.swift builds those pinhole frames twice (the first
build sets the statics, the second reads bf / fx). `FRAME STEREO CHECK PASSED: 827 cases, every section bit-identical`.
