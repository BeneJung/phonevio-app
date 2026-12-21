# The local map for Our VIO

The plan has steps P1 to P5. This file holds the specification, the decisions and the
measurements for each step, newest at the end. The code is in `PhoneVIO/OurVIO/KeyframeFeatures.swift`.

| Step | What | State |
|---|---|---|
| P1 | Binary features at keyframes, and a summary for each map point | built 21 Dec 2026, off by default |
| P2 | Tracking against the local map with these descriptors | not started |
| P3 | Keyframes linked by the map points they share | not started (the data is there: `LandmarkFeature.keyframes`) |
| P5 | Recognising a place with our own vocabulary | not started |

## Decision D1: how a frame finds the local-map points to search for (21 Dec 2026)

Chosen by the team: **a visibility test over all kept map points.** For each frame, every kept
map point is projected with the predicted pose. A point is kept for the search if

- it falls inside the image,
- the angle between the current viewing ray and the point's `viewDirection` is under a limit, and
- its distance lies within `[minDistance, maxDistance]`. That range also gives the pyramid level
  to search on (`predictedLevel`).

There is no voxel map and no explicit covisibility graph. Every map point keeps the list of
keyframes that saw it (`LandmarkFeature.keyframes`). From that list, a covisibility set (the
keyframes sharing points with a given one) can be derived later for map maintenance (P3) and
relocalisation (P5).

The reasons:

- The test needs exactly the per-point data P1 already stores.
- One pass over the kept points is cheap at our map sizes (a few thousand points; several
  multiply-adds each).
- It finds points that a covisibility neighbourhood would miss, such as a place seen again after
  a long gap.
- A graph or a voxel grid would be more state to keep consistent while the odometry drops and
  restarts maps.

P1's per-point data is laid out for this test: representative descriptor, mean viewing
direction, distance range, and the keyframes that saw the point.

## P1: features at keyframes (21 Dec 2026)

### What is computed

A keyframe gets a picture that is finer than the tracker's. The tracker works on 240 rows. The
keyframe picture is the frame averaged in blocks of `F = max(1, H / detailRows)` pixels, with
`detailRows = 480`. A phone frame of 1920 x 1440 gives F = 3 and 640 x 480. EuRoC's 752 x 480
gives F = 1, its own pixels. The reader (`Guidance/RecordingReader.swift`) hands this picture to
the lane as a closure on the locked buffer (`TrackFrame.detail`), and the lane only calls it at a
keyframe.

1. **Pyramid.** There are L = 8 levels. Level l is the picture scaled by `s^-l`, with s = 1.2.
   Each level is made from the one before by bilinear interpolation, with the pixel centres
   aligned. At 640 x 480 the levels go down to 179 x 134.
2. **Corners: the segment test, FAST-9 (Rosten & Drummond 2006).** A pixel p of intensity I_p
   is a corner if 9 neighbouring pixels on the circle of 16 at radius 3 are all brighter than
   I_p + t, or all darker than I_p - t. The threshold is t = 20 of 255. Any arc of 9 contains one
   of the pixels 0 and 8, one of 4 and 12, one of 2 and 10, and one of 6 and 14. That is the
   first test, run on 8 pixels at once; the full test runs only where it passes. The score is
   V = sum over the arc's side of (|I_x - I_p| - t). A corner is kept only if no pixel in its
   3 x 3 neighbourhood has a larger score.
3. **Order and spread (Rublee et al. 2011).** Each level gets corners in proportion to its area,
   `n_l = N s^-2l / sum_k s^-2k` with N = 500. Each level is cut into cells of 24 x 24 of its own
   pixels. A cell keeps only its strongest corner by V. These cell winners are then ranked by
   the Harris measure `det(M) - 0.04 tr(M)^2`, where M is the gradient matrix over 7 x 7, and the
   first n_l are kept. Ties are broken by position, so the result never depends on anything else.
4. **Orientation: the intensity centroid (Rosin 1999; Rublee et al. 2011).** Over a disc of
   radius 15, `m_pq = sum x^p y^q I(x, y)` and `theta = atan2(m01, m10)`, in image axes.
5. **Descriptor: steered BRIEF (Calonder et al. 2010; Rublee et al. 2011).** The level is
   smoothed by a 5 x 5 box. 256 tests `tau(a, b) = [I_s(a) < I_s(b)]` are made, with the pairs
   (a, b) turned by theta. theta is rounded to the nearest of 30 steps of 12 deg, and each step's
   turned pattern is computed once. The pairs are drawn once from an isotropic Gaussian with
   sigma = 31/5, which is BRIEF's G II for a 31 x 31 patch. Points are cut to radius 13 (turned and
   smoothed, they stay within the border of 16), and a pair is never one point twice. The seed is
   our own (`SteeredBrief.pattern`). Rublee's *learned* selection of pairs (rBRIEF: high variance,
   low correlation, chosen over a training set) is **not** done. The descriptor is
   `SIMD4<UInt64>`, and the distance is the Hamming distance (`Brief.distance`, the loop
   closing's).
6. **The tracker's points.** Every track gets orientation and descriptor on level 0 of the finer
   picture, at its position mapped from working pixels to the finer picture's pixels. The map
   goes frame pixel `X = (x + 0.5) f - 0.5 + shift(f)`, both ways, with the block averages' read
   shift (`GrayImage.sampleShift`). A track within 16 px of the border gets none.

### Which frames are keyframes

In the pass after a recording, the odometry runs only after the whole video has been read
(`finishRecordingPass`: the camera delay is estimated from all tracks first). So the odometry's
own keyframes are not known while the pictures are there. The lane picks its keyframes with a
rule of the same kind (`KeyframeDescriber.due`): the first frame with 20 tracks, then a new
keyframe when

- 20 frames have passed (the odometry's `kfMaxGap`), or
- fewer than 70 % of the last keyframe's tracks are still followed, or
- the median angle between the shared tracks' rays, in the camera frame, exceeds 3 deg. This
  angle includes rotation, so turning on the spot also makes keyframes. That is wanted for P5.

On c4f26ee668 this picked 15 keyframes in 139 frames. The odometry picked 7, and 4 of those are
within 2 frames of one of ours. P2 must take this into account (see below).

### Per map point (Mur-Artal et al. 2015, Sec. III-C)

After the odometry, every track with a place X in the map that was seen by located keyframes gets
a `LandmarkFeature`. Distances are in odometry units; only their ratios are used.

- `keyframes`: the keyframes that saw and described it.
- `descriptor`: the observation whose median Hamming distance to the others is smallest. With
  one or two observations, the first.
- `viewDirection`: the normalised mean of the unit vectors from the cameras to X.
- `maxDistance = d_ref s^l_ref` and `minDistance = maxDistance / s^(L-1)`. Here d_ref is the
  representative observation's distance and l_ref its level; for tracks l_ref = 0.
  `predictedLevel(d) = clamp(ceil(log(maxDistance / d) / log s), 0, L - 1)`.

The result goes into `RecordingPassResult.features` (`KeyframeFeatureMap`: keyframes with their
tracks and corners, and the landmarks), with lane frame numbers. Two lines go into the pass's log.

### Switch and hooks

`RecordingPassConfig.features.on` is false by default; in `final_check` it is `features=1`. Hooks
in existing files:

- `TrackingLane.swift`: `TrackFrame.detail` (optional, default nil), the property `features`, and
  one call in `take`;
- `RecordingReader.swift`: it passes `detail`;
- `RecordingPass.swift`: the config field, the result field, one call after the odometry, and the
  log lines;
- `scripts/final_check/main.swift`: `features=1`.

The live path (`LiveGuidance.swift` → `LiveTracker` → `LiveOdometry`) is not hooked yet.
`KeyframeDescriber.take` needs only the working image, a closure for the finer picture, the
tracks and a ray function, so the live path can call it the same way.

### Tests

`PhoneVIOTests/KeyframeFeaturesTests.swift`. On the Mac, the same tests run as
`scripts/feature_check` (with a small stand-in for XCTest):

- Hamming distance (0, 256, single bits, symmetric);
- the pattern: 256 pairs, inside radius 13, no pair of one point twice, every turned version
  within the border;
- the same result twice on the same picture (corners, levels, angles, descriptors);
- turning: a textured picture turned by 15, 45, ..., 345 deg. The orientation follows the turn
  to within 0.15 rad. The steered descriptor differs by 16 to 40 bits of 256; without steering, by
  44 to 162. Different places differ by more than 70;
- FAST on a bright square: the four corners, nothing along the edges, nothing on a flat picture;
- the map point summary: the representative is not the odd one out, a keyframe that was not
  located is left out, the distance range is s^7, and the predicted levels are right;
- the keyframe rule: first frame, nothing new, new tracks, turned view, gap.

### Measurements

All on the Mac (Apple silicon), 21 Dec 2026, while 4 to 8 other heavy jobs ran on the machine.
CPU times are from the thread's own clock; the pass's log has wall times.

**Gate (seed 0): byte-identical.** The off and on runs leave the trajectories (`.txt`), the
`.seg` files and live_check's `.txt` and `.live` identical to origin/main (d38601a).

| Recording | Check | origin/main | switch off | switch on |
|---|---|---|---|---|
| EuRoC MH_01 (k1, k2 given) | final_check | 01ca8e3a7c53 | same | same |
| EuRoC MH_01 | live_check | 84c221a7813e | same | (no switch live) |
| phone c4f26ee668 | final_check | 48af1bd6198e | same | same |
| phone c4f26ee668 | live_check | 0d6e5b9c1f85 | same | (no switch live) |

(The first 12 hex digits of each file's SHA-1.)

**Per keyframe, CPU time of the extraction, one frame at 480 rows, the defaults (Mac):**

| Frame | FAST corners on level 0 | Kept | Pyramid | Smoothing | FAST | Whole |
|---|---|---|---|---|---|---|
| phone 74f9907916 (dim) | 23 | 45 | 0.48 | 0.48 | 0.51 | 1.70 ms |
| phone 76f5cdbb01 | 21 | 95 | 0.51 | 0.54 | 0.66 | 1.98 ms |
| phone 77140aa721 | 795 | 456 | 0.51 | 0.45 | 1.66 | 3.46 ms |
| phone 9559250e9a | 469 | 491 | 0.49 | 0.47 | 1.95 | 3.63 ms |
| phone ae44866562 | 1292 | 501 | 0.50 | 0.46 | 3.42 | 5.40 ms |
| EuRoC MH_01 (752 x 480) | 2537 | 501 | 0.58 | 0.51 | 5.42 | 7.34 ms |

FAST's full test where the first test passes is most of the cost on textured frames. The first
version took 50 ms on EuRoC. Making the first test work on 8 pixels at once, moving the box sums
and the pyramid to vDSP, using a lookup table for the arc, and raising the threshold from 15 to
20 brought it to 7.3 ms.

**In the pass (wall time, under load):**

| Recording | Keyframes / frames | Tracks, corners per keyframe | Per keyframe, median (largest) | Per tracked frame | Rule per frame |
|---|---|---|---|---|---|
| c4f26ee668 (640 x 480) | 15 / 139 | 202, 317 | 4.77 (8.49) ms | 0.60 ms | 0.018 ms |
| MH_01 (752 x 480) | 530 / 3679 | 295, 501 | 8.11 (17.5) ms | 1.19 ms | 0.020 ms |

On MH_01 the tracking went from 4.2 to 4.3 ms per frame (the finer picture is made only at
keyframes). 5901 map points got a descriptor, seen in a median of 6 keyframes. Memory: about
55 kB per keyframe (500 corners at about 80 bytes and 300 tracks at about 56 bytes), so about
30 MB on MH_01's 530 keyframes. The
peak resident size was within the run-to-run spread.

**Estimate for the phone.** A recent iPhone core is about as fast as a Mac core for this scalar
and vDSP code. So a keyframe would take 1.7 to 5.5 ms on phone frames, and about 0.3 to 0.6 ms
per tracked frame on average. The target of well under 3 ms per keyframe is **met only on
frames with few corners** (dim or plain). On textured frames it is not met. If needed, the
options are:

1. describe on a queue of its own (live; in the pass it is off the frame path anyway);
2. use a threshold of 25 to 30 on textured frames, which halves FAST's full tests;
3. scan only the cells that still have quota left.

None of these is done yet.

**Unit tests:** 7 of 7 pass, on the Mac (`scripts/feature_check`) and in the iOS simulator
(`xcodebuild test -only-testing:PhoneVIOTests/KeyframeFeaturesTests`, iPhone 17e). Both give
the same numbers: the same descriptors on both.

## What P2 needs from P1

- **Keyframes.** P1's keyframes are the lane's, not the odometry's: on MH_01, 313 of the
  odometry's 404 keyframes are within 2 frames of one of ours. P2 needs one of these:
  (a) look up the nearest described frame for each odometry keyframe;
  (b) describe the odometry's keyframes themselves. In the pass, (b) needs the odometry to run
  while the video is read, or a short buffer of finer pictures. Live, the frames reach the
  odometry a few frames late (they wait for the IMU), so (b) also needs a buffer there.
- **The current frame.** The local-map search (D1) projects points into the *current* frame, so
  P2 needs descriptors there too. There are two options. One is corners and descriptors near
  each projection on the predicted level (`predictedLevel`); that is cheaper than a whole
  keyframe, since only the windows around the projections are scanned. The other is the
  describing of a whole frame, at 2 to 8 ms (see the timings), which is too slow for every
  frame.
- **Units.** `minDistance` and `maxDistance` are in odometry units. With a lost and restarted
  map (a new segment), distances from different segments do not compare. P2 must keep a point's
  range to its own segment, or recompute it after the scale is known.
- **Tracks.** Tracks are described on level 0 only. A track's scale is not known, so its
  `maxDistance` is the distance at which it was described. A coarser level for points seen
  from farther away than that is not used, because the level is clamped at 0.
- **Live.** `KeyframeDescriber` is not yet called from `LiveGuidance.swift`; `RecordingReader`
  already passes the finer picture for the pass.
- **Corners.** The new corners (500 per keyframe) have rays but no place in the map. For P2,
  they are what the current frame's map points are matched against. For P5, they are the
  words of the vocabulary.
