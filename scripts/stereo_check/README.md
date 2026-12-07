# stereo_check

Moved 4 Dec 2026: the checked file(s) now live in `StrayScanner/OrbSlamSwift` (wired in by the
extensions' design, PORTING.md part "Extensions"). build.sh adds a file only if the OrbSlamSwift
folder given does not have it already, so the commands below work with the app's folder or a
snapshot; the staging / file argument is kept for older snapshots and is otherwise ignored.

Checks `StrayScanner/OrbSlamSwift/FrameStereo.swift` (per-frame stereo and depth
association of ORB-SLAM3's Frame, OrbSlamSwift/README.md E1-E5) bit for bit against the original C++.

## Command

    scripts/stereo_check/build.sh <OrbSlamSwift folder or snapshot> <outdir> run [framesPerSequence]

Example (the app's port, 100 frames per sequence, about 1.5 min, 0.4 GB of case files in
`<outdir>/work`, deleted at the end):

    scripts/stereo_check/build.sh StrayScanner/OrbSlamSwift <outdir> run 100

Exit code 0 and `STEREO CHECK PASSED` only if every compared section of every case is
bit-identical. Without `run` it only builds `<outdir>/stereo_oracle` and `<outdir>/stereo_check`;
then `stereo_oracle <work> <n> <Stereo_TUM-VI.yaml>` writes the cases and `stereo_check <work>`
compares them.

Needs: `~/.orbslam3-upstream/build/macos/liborbslam3.a` and its OpenCV (only linked, never rebuilt),
the datasets in `~/.orbslam3-upstream/datasets` (EuRoC MH_01_easy, V1_01_easy; TUM-VI
dataset-room1_512_16; TUM RGB-D fr1_desk, fr3_long_office_household), upstream's settings and
timestamp / association files in `~/.orbslam3-upstream/upstream/ORB_SLAM3/Examples`, and
`scripts/oss_check/reference/settings/Stereo_TUM-VI.yaml` (upstream's TUM-VI.yaml with the
overlapping keys renamed so that v1.0 loads it).

## What is compared

The oracle (`oracle.cpp`) builds `ORB_SLAM3::Settings` and runs the three Frame constructors as
Tracking does (K, distortion, bf, thDepth from Settings, as `Tracking::newParameterLoader`):

| mode | data | images as the C++ gets them |
|---|---|---|
| stereo pinhole | EuRoC MH_01 and V1_01, `Examples/Stereo/EuRoC.yaml`, 100 frames each spread over the sequence | `imread(UNCHANGED)`, `cv::remap` with Settings' rectification maps (System::TrackStereo) |
| fisheye stereo | TUM-VI room1 512, KannalaBrandt8 from Stereo_TUM-VI.yaml, 100 frames | `imread(GRAYSCALE)` + CLAHE(3, 8x8) (stereo_tum_vi.cc) |
| RGB-D | TUM fr1_desk (TUM1.yaml) and fr3_long_office_household (TUM3.yaml), 100 frames each | `imread(UNCHANGED)`, cvtColor as Tracking::GrabImageRGBD; the raw 16-bit depth |

plus synthetic cases: stereo left = right, swapped, right shifted by 3 px, black, two
mirror-symmetric patterns (they reach the `disparity <= 0` branch); fisheye left = right,
swapped, black; RGB-D zero depth, constant depth, black image.

The Swift side takes those images (**rectification, CLAHE and the colour conversion are not part
of this block: the C++-prepared images are the input**), runs the port's ORBExtractor and
FrameStereo.swift, and compares byte for byte: keypoints, descriptors and pyramid hashes (input
sanity); N, Nleft, Nright, monoLeft, monoRight, mnCloseMPs, size of mvKeysUn; mvuRight, mvDepth;
mvLeftToRightMatch, mvRightToLeftMatch, mvStereo3Dpoints (matched entries; the others are
uninitialised in the C++); the vconcat descriptors; mRlr, mtlr and mTrl from
`Converter.toSophus(Stereo.T_c1_c2)`; the Frame statics and mb; mGrid and mGridRight;
GetFeaturesInArea (40 queries per frame, both cameras); UnprojectStereo (all keypoints; Frame.swift's
method is checked against the free function too) and UnprojectStereoFishEye; isInFrustum on up to
60 map points `MapPoint(Pos, Map*, Frame*, idx)` under three poses (the port's Frame.isInFrustum for
pinhole / RGB-D, `frameIsInFrustumStereo` for fisheye); the converted depth image (hash) and
mDepthMapFactor.

Last result (3 Dec 2026, after the adversarial review, snapshot layer4, `run 100`, 2.6 min):
827 cases, 9866 sections, all bit-identical (11 C++ exceptions where the port's documented
handling was confirmed instead, 6 NaN-sign differences counted as equal).

### Targeted cases (adversarial review, 3 Dec 2026)

Added after the first version, for branches and borders the real sequences do not reach (the
oracle adds them after the sequences; `cases per kind` lists them under "synthetic", knn, unit, grid):

- **mb.** The stereo constructor calls ComputeStereoMatches *before* `mb = mbf / fx`, so the C++
  reads an uninitialised `mb` (maxD = mbf / mb). The oracle builds the Frame in storage where mb
  already holds bf / fx (what a reused stack slot holds in Tracking); with garbage there, the C++
  results change from frame to frame. The port takes mb = mbf / fx as an argument.
- **Stereo, real images.** Extractor variants (Settings', 4000 weak corners, scale 1.5, 2.0, 2.5):
  right image black (empty vDistIdx), right = left shifted by 150 / 430-438 px (the minU window and
  `disparity >= maxD`), sub-pixel warps (negative disparity, `disparity <= 0`), vertical warps (row
  band edge). With scale 2.5 the C++ throws (colRange below 0) where the port skips the keypoint:
  the check accepts that only when the port's replay finds such a keypoint.
- **Stereo, hand-made inputs** (`stereo unit`, 48 cases): Frame::ComputeStereoMatches called directly on
  made-up keypoints, descriptors (distances 74 / 75 / 76 / 99 / 100, duplicates), pyramids (flat ones
  for equal SAD), maxD 80 / 200 px, keypoints at the right border of the level (`endu >= cols`).
- **Fisheye.** Partial lapping areas (monoLeft, monoRight > 0: the real TUM-VI lapping area is the whole
  image, so the index offsets were not tested before), right lapping area with 0 / 1 / 2 keypoints
  (knn lists shorter than 2), empty left lapping area, one image black. Where the C++ throws (right
  lapping area empty: rowRange gives a 0 x 0 Mat and batchDistance asserts; left image without
  keypoints: vconcat asserts), the port must give no matches.
- **RGB-D.** TUM1's distortion passed to the constructor (as the old parameter loader would), so
  mvKeysUn differs from mvKeys and the bounds do not start at 0 (the C++ mvKeysUn and statics are
  inputs: UndistortKeyPoints and ComputeImageBounds are not this block); a CV_32F depth with NaN,
  -1, -0, +inf, a denormal, 1e30.
- **knnMatch unit** (120 cases): cv::BFMatcher(NORM_HAMMING).knnMatch against cvBFMatcherKnnMatchHamming,
  nq 0 / 1 / 7 / 60, nt 0 (0 x 32 and 0 x 0) / 1 / 2 / 3 / 60, k 1 / 2 / 3, random and tie-heavy descriptors.
- **Grid unit** (16 cases): AssignFeaturesToGrid / GetFeaturesInArea on keypoints outside the bounds and
  on half-cell boundaries, bounds not at 0, one and two cameras.
- **Everywhere:** 13 fixed GetFeaturesInArea queries per frame (|dx| = r, r = 0, the four early returns,
  minLevel > maxLevel, ...), three more isInFrustum poses (turned around, turned 0.9 rad, mixed) and
  map points with reversed normals / shrunk max / grown min distance, so that every rejection is hit.

The check prints coverage counters (`stereo branch: ...`, `isInFrustum ...: behind / outside the image
/ distance / viewing angle / in view`, `GetFeaturesInArea: ...`, `fisheye: ...`). Unreachable by
construction: `deltaR` outside [-1, 1] (|deltaR| <= 1/2 because the SAD minimum is the first one),
`maxU < 0`, the left patch outside its level. A NaN against a NaN of the other sign is counted as
equal (only map points at infinity from +inf depth: Eigen's contracted fmsub gives -NaN).

Mutations of FrameStereo.swift that the targeted cases catch and the real sequences cannot (the
data never exercises them): dropping `+ monoLeft`, depth looked up at mvKeysUn, accepting NaN depth,
`>` instead of `>=` for endu, no lists for an empty train set. Also caught: `>=` instead of `>` in
the knn insertion (tie order), banker's rounding in PosInGrid. Not caught: `<=` instead of `<` for
`disparity < maxD` (needs a disparity exactly equal to maxD).

First version (3 Dec 2026): 512 cases, 7860 sections, all bit-identical, against snapshots layer3
and layer4 of the port. Counted in that run: 245563 stereo keypoints (126823 with depth, 11 through
the `disparity <= 0` branch), 204424 fisheye keypoints (18425 stereo matches), 203026 RGB-D
keypoints (179343 with depth), 98181 isInFrustum tests, 20360 GetFeaturesInArea queries.
Mutations of FrameStereo.swift (rounding of scaleduR0 and of PosInGrid, simd instead of Eigen-order
product in isInFrustumChecks) make it fail.
