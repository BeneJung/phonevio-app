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

## P2: tracking against the local map (21 Dec 2026)

Code: `PhoneVIO/OurVIO/LocalMapSearch.swift` (new), small hooks in `Odometry.swift`,
`LiveOdometry.swift`, `TrackingLane.swift`, `RecordingPass.swift`, and the checks. Switch
`LocalMapConfig.on` (pass: `RecordingPassConfig.localMap`, live: `LiveOdometryConfig.localMap`),
off by default. With it off, `final_check` and `live_check` give byte-identical trajectories
to origin/main (MH_01 and c4f26ee668, seed 0: pass 01ca8e3a7c53 / 48af1bd6198e, live
84c221a7813e / 0d6e5b9c1f85).

### What it does

The search sits in the odometry, so the pass and the live chain both use it.

1. **Keyframes.** At each of the odometry's own keyframes (`Odometry.onKeyframe`), the frame's
   tracks are described: steered BRIEF on level 0 of the finer picture (P1), plus a 9 x 9
   patch of pixels. Each map point keeps its sightings: descriptor, camera centre, map segment
   and patch. The finer pictures come from a ring of 16 frames (live: the frames reach the
   odometry a few frames late, after the IMU). In the pass, the lane keeps every frame's
   finer picture as bytes, and the odometry hands them over as it goes. That solves P1's
   keyframe mismatch: what is described is the odometry's keyframe itself.
2. **Every frame, after the KLT pose** (`Odometry.search`), the visibility test of D1 runs over
   all kept points of the current map segment that the frame's tracks do not already have:
   - in the image and in front;
   - seen at under 60 deg from the point's mean viewing direction;
   - at a distance within [dmin / 1.25, dmax * 1.25].
   The predicted level is ceil(log(dmax / d) / log 1.2). FAST-9 corners are found in a window
   of +-8 px on that level (+-20 px where the tracks alone failed). The match is the nearest
   by Hamming distance, at most 50 and under 0.8 of the second nearest. Each corner keeps only
   its nearest point.
3. **Sub-pixel place.** A descriptor's corner is a pixel or more off from where the tracker
   would have followed the point. On MH_01 the median was 4.1 px off, only 22 % within 2 px.
   So the patch from the last keyframe is aligned on the full picture (Lucas & Kanade 1981:
   translation, with gain and offset free). Matches under NCC 0.8, or shifted more than 3 px,
   are dropped. That gives a median of 2.1 px (48 % < 2 px, 76 % < 4 px).
4. **Back into the pose.** The points found are added to the frame's sightings under their old
   ids, and the frame is located again from where it started. If that fails, they are taken
   out again. A frame whose tracks alone fail is located from them where possible: that is
   the **KLT-loss fallback**. The pass also hands them to the whole fit as sightings
   (`withFound`).
5. **After a map loss** (`recover`, own switch): for `recoverSeconds` (1 s) the lost map is
   looked for in a wider window (`recoverWindowPx`), from the gyro's rotation and the last
   position, before a new map starts. `recoverMinInliers` 8 lowers the inliers needed for that.
6. **Variant `adopt`:** a young KLT track within 2 px of a point found takes the point's id
   (an alias). Tried live only, no gain, so it stays off.

Map points live as long as their segment, longer than `keepSeconds`: X persists in the odometry.
The store is cleared when a new segment begins.

### Measurements, pass after the recording (final_check, 5 seeds, medians)

`off` = main. `refind` = `localMap=1` (re-finding plus the fallback in frames whose tracks
fail). `both` = also `recover=1 recoverMinInliers=8 recoverWindowPx=60`. SE3 ATE and drift in
cm, maps = map segments per run (min-max over the seeds), rescued = frames located only with
the points found.

| sequence | variant | SE3 | drift10 | drift30 | maps | rescued | found/frame | s/run |
|---|---|---|---|---|---|---|---|---|
| Hilti UZH tracking area 2 | off | 164.7 | 11.0 | 52.9 | 19 (18-22) | — | — | 11.7 |
| | refind | **98.0** | 10.3 | 34.3 | **8 (7-8)** | 68 | 24.7 | 21.3 |
| | both | 103.2 | 10.6 | 36.2 | 7 (6-9) | 74 | 24.5 | 21.8 |
| Hilti exp14 basement 2 | off | 4.5 | 1.7 | 2.9 | 6 (5-7) | — | — | 19.6 |
| | refind | 4.3 | 1.6 | 2.8 | 5 (4-7) | 2 | 2.1 | 28.5 |
| | both | 4.2 | 1.6 | 2.8 | 5 (3-7) | 3 | 2.0 | 28.2 |
| TUM-VI room1 | off | 1.6 | 1.3 | 1.3 | 22 (21-23) | — | — | 122 |
| | refind | 1.4 | 1.3 | 1.3 | 19 (17-20) | 17 | 6.4 | 156 |
| | both | 1.7 | 1.4 | 1.4 | 17 (15-20) | 26 | 6.1 | 154 |

Phone recordings (no ground truth; map segments, off / refind / both):
5027634d8d 13 / 13 / 13, 74f9907916 6 / 6 / 7, 76f5cdbb01 1 / 1 / 1, 77140aa721 5 / 4 / 4,
9559250e9a 4 / 4 / 4, 1b44435d50 1 / 1 / 1. On phone video only 2-4 points are found per
frame (2.5 % of those looked for, against 13 % on Hilti), and none in the frames where the
tracks fail. That is still being looked into.

The 210 losses / 117 cm on Hilti UZH came from the bench's earlier run. Today's main gives
19 maps and 165 cm with the same lens file.

Live (live_check, EuRoC, 5 seeds) the effect was small and mixed (see the table in the
conversation log of 21 Dec): MH_01 SE3 290 -> 312 cm, V1_01 256 -> 241 cm (refine and adopt:
183 cm). Live drift10 is what the earlier "37.4 cm" was: MH_01 38.7 -> 40.3.

## P5, first step: relocalisation into the lost map (21 Dec 2026)

Code: `PhoneVIO/OurVIO/PlaceVocabulary.swift` (new), `LocalMapSearch.relocalise`, hooks
`Odometry.relocate`/`relocSeconds`/`relocHoldSeconds`. Switch `LocalMapConfig.relocate` (needs
`on` and a vocabulary), off by default. Trainer: `scripts/vocab_train`. Papers: Nistér &
Stewénius CVPR 2006; Gálvez-López & Tardós T-RO 2012. No ORB-SLAM3 or DBoW2 files are used.

- **Vocabulary.** Own tree: k-medians on Hamming distance (k-means++ seeds, centre = bitwise
  majority), k = 10, 5 levels, idf weights; own file format (`PVOC`). Trained on TUM-VI
  corridor1 and corridor4 (every 8th picture, up to 1000 corners each: 990 pictures, 283k
  descriptors, 60k words, 10 s). Neither is measured with it. All phone recordings are in the
  test set, so none could be used for training.
- **Database.** Each of the odometry's keyframes gets an entry with its words (from its own
  corners, as a frame being relocalised has them), its map points with descriptors, its
  orientation and segment. The inverted index finds the keyframes that share words. The
  candidates are scored (L1) and grouped by shared map points.
- **Relocalisation.** After a map loss, for `relocSeconds` (5 s), the frame's corners give
  its words. The candidates are the 3 best keyframes of the lost map whose orientation is
  within 60 deg of the gyro's, plus the last 2 keyframes. For each candidate, the local-map
  search (P2) runs as seen from that keyframe's place, with the gyro's rotation and the wide
  window. The best candidate's matches (at least 10) locate the frame, and the lost map
  continues. `relocHoldSeconds` keeps a new map from starting meanwhile.
- **First numbers (seed 0).** Hilti UZH: 27 frames tried, 9 with enough matches, 1
  relocalised (4 with `relocHold=0.5`). With `recoverMinInliers=8`, maps 8 -> 6 and SE3 98 ->
  94 cm, within the seed noise. Phone 5027634d8d: candidates are found, but in none of the lost
  frames enough matches. There the map is lost because its points no longer fit, not for a
  lack of points: even searched from the right keyframes, nothing in the frame matches. So
  relocalisation into the lost map cannot help there. Depth for new points from the mesh
  (combo branch) is aimed at exactly that.
- **Joining a new map to the one before it** (`LocalMapConfig.join`, own switch, off). From
  the new map's 2nd keyframe on, for up to 20 keyframes, the database gives the old map's
  keyframes that share the keyframe's words. Candidates are filtered by the database *before*
  the share-of-words cut; otherwise the new map's own keyframes always win.
  - Matching: the keyframe's map points against the candidate's, by descriptor (both were
    described at tracked points).
  - Pose: the gyro gives both maps the same orientation, so only a scale and a shift are
    left, X_old = s X_new + t. That is RANSAC over pairs, then least squares on the inliers
    (Horn 1987 without the rotation; Elvira et al. IROS 2019 for the merge).
  - Acceptance: at least 10 agreeing pairs, within 15 % of the points' distance, half of the
    matches, and a scale change under 2x.
  - Effect: the odometry moves the new map's positions and points into the old map's frame,
    and the two go on as one segment (`Odometry.joinRequest`, applied at the next frame). The
    old map's points become searchable again. The pairs become one track in the whole fit
    (`sameAs`).
  - First numbers (seed 0, with re-finding), maps before -> after: 74f9907916 7 -> 5,
    77140aa721 4 -> 3, 9559250e9a 4 -> 3, Hilti UZH 8 -> 8. A looser setting (8 pairs, 20 %)
    made a wrong join on Hilti UZH (SE3 99 -> 161 cm). That is why the defaults are strict.
- **Join and accuracy (pass, ground truth).** Joining lowers the map count but costs ATE
  where the IMU already gives each map its size well. Seed 0, with re-finding:
  - TUM-VI room1: 1.41 cm without join, 4.6 with, 3.6 with scale changes capped at 1.3,
    1.56 with 15 pairs within 5 %.
  - Hilti exp14: 4.08 -> 5.44 cm from a single join.
  - 3 seeds, room1 P2 + join: 3.6 cm, 16 maps.
  The cost comes from joining in the odometry: the joined maps then share one scale in the
  alignment to the accelerometer, which per map is the more exact one. With `joinApply=0`
  (the maps stay apart, only the pairs go into the whole fit as one track) it is neutral:
  room1 1.46, exp14 4.08 cm. Only on Hilti UZH (10 Hz) does it help: everything + join is
  84 cm with 2 maps, against 87 cm.
- **Why phone frames match few points.** The descriptor of a tracked point at two keyframes
  differs by a median of 41 bits on 5027634d8d and 33 on 74f9907916 (57 % / 67 % within 50),
  against 18-22 bits (86-90 %) on 1b44435d50, 9559250e9a, Hilti UZH and TUM-VI room1. Those
  two are the dark recordings (ISO 5000-8600): noise makes BRIEF unstable. On the bright
  phones the descriptors are as stable as elsewhere. There, few points are looked for (68 per
  frame on 9559250e9a, 185 on Hilti) and 6.5 % are found: walking forward at 30-60 fps, KLT
  already follows nearly all map points in view, and few come back. Neither the picture's
  scale (240/480/720 rows), a looser Hamming threshold (70, ratio 0.9), dropping the patch
  check, nor a wider window changed the found share by more than 2 points.
- **Still missing for full P5:** joining to maps older than the one before; the vocabulary
  file in the app bundle; the live hook.

## 22 Dec, night: phones above 3 maps, memory, map maintenance (P3)

All with everything + join, pass after the recording, 3 seeds, medians.

- **Why the phone maps break.** A new log line at each loss gives the tracks left, how many of
  them are on map points, and the turn rate. On 5027634d8d, 74f9907916 and ae44866562 most
  breaks have 100-300 tracks but only 0-14 on map points, while turning at 12-50 deg/s: the
  map starves because new tracks get no 3D point in time. Only a few breaks lose the tracks
  themselves (20-55 tracks; once at 104 deg/s). Mesh depth needs three triangulated points
  in view, so it cannot help just when they run out.
- **Fixes tried, kept off.** Mesh points as corners of the mesh (`meshChain`) and a smaller
  triangulation angle while the map runs empty (`lowAngleDeg` 0.5): 5027634d8d stays at
  5-7 maps, ae44866562 at 4-6, 74f9907916 at 3-5.
- **Time and memory (Mac, ae44866562, 4454 frames, the longest phone recording).** Live with
  local map, mesh depth and the front end: 3.5 -> 7.3 ms per frame (median), 8.5 -> 12.2 ms
  (p95), peak 115 -> 427 MB. Relocalisation and joining have no live hook yet. The pass peaks
  at 2.17 GB with everything on, against 390 MB off: every frame's picture at 480 rows is
  kept until the odometry runs. The vocabulary file is 2.6 MB.
- **Pictures at 240 rows** (`mapRows=240`, a quarter of the memory): phones 22 -> 19 maps in
  all (5027634d8d 6 -> 5, 77140aa721 2 -> 1, 9559250e9a 3 -> 2), but Hilti exp14 4.5 -> 5.5 cm
  and Hilti UZH 37.1 -> 38.7 cm. room1 1.5 cm / 2 maps, V1_01 unchanged.
- **Reading the video a second time** (`LocalMapConfig.reread`, on by default with the local
  map): the lane keeps only where each frame's picture is (part, index, K); the pass decodes
  the video again in the odometry loop and makes each picture as tracking made it
  (`PictureRereader`, Guidance/RecordingReader.swift). Older pictures of the search's ring
  give up their pyramids and smoothed levels, which are made again the same if a map started
  a few frames back needs them (`releaseOlder`, also on). A smaller ring is not the same: a
  map started from an earlier frame describes older pictures. Lanes made while recording
  keep their pictures as before.
  Everything + join, seed 0, trajectories byte-identical to keeping the pictures:

  | | kept | read again | everything off |
  |---|---|---|---|
  | ae44866562 (4454 frames) | 2189 MB | 559 MB | 390 MB |
  | Hilti exp14 | 988 MB | 282 MB | |
  | TUM-VI room1 | 1234 MB | 406 MB | |
  | 5027634d8d | 627 MB | 211 MB | |

  About 1 s more per pass. Live (`releaseOlder` only), ae44866562: peak 427 -> 234 MB,
  identical trajectory.
- **Fusing duplicate points** (`fuse`; Mur-Artal et al. 2015): a point first described in a
  keyframe that lies within 3 px and 20 % depth of an older point of the same map, with a
  descriptor within 50 bits, becomes one track with it in the whole fit. 55-303 points fused
  per run. Hilti UZH 37.1 -> 36.2 cm; exp14, room1 and the phones unchanged. Kept off.
- **Culling points** (`cullBelow`; Mur-Artal et al. 2015): a point fitting the located
  position in under 25 % of its first 5+ tracked frames is dropped (600-1500 per run).
  exp14 4.5 -> 5.1 cm, the others unchanged. Kept off.
- **Not built:** culling redundant keyframes (only the search's database would shrink) and
  local bundle adjustment in the odometry. An adjustment step there was measured worse before
  (`OdometryConfig.window`: 4.8 cm with the check only, 6.0-6.4 cm with Levenberg-Marquardt),
  and the pass refines all of it in the whole fit afterwards.

## 22 Dec: everything + join is the pass's default

Chosen by the team on 22 Dec. `RecordingPassConfig` now has, for the pass after the recording
(and the tracking done for it while recording): re-finding against the local map,
relocalisation, joining maps in the odometry, recovery with 8 inliers, mesh depth for new
points in every frame (`meshSeed` 1), the adaptive threshold and the soft tile quota (4 x 3,
at least 5 per tile), the second read of the video and the release of older pyramids. The live
chain keeps its own defaults (all of these off). Fusion, culling, `meshChain` and the
smoothing passes stay off.

- The place vocabulary is in the app bundle (`PhoneVIO/places.pvoc`, 2.6 MB, added with
  `scripts/project/add_places_file.py`), loaded as `PlaceVocabulary.bundled`. The Mac checks
  load it from the repository; `PHONEVIO_PLACES` names another file.
- Lanes made while recording keep, like the pass's own, only where each picture is; the pass
  reads them from the finished video (`attachPictureReader`). during_check: SAME on
  c4f26ee668 and 9559250e9a.
- Checks: with no options, final_check gives byte-identical trajectories to last night's
  everything + join runs (seed 0) on all 13 sequences checked. With all these options off
  (`localMap=0 reloc=0 join=0 meshSeed=0 adaptiveQuality=0 tiles=0x0 tileMinimum=0
  recoverMinInliers=0`) it gives the base again (c4f26ee668 48af1bd6198e, 5027634d8d
  d873d29a1dfe; live c4f26ee668 1ef57750201a). Mac unit checks 12/12, XCTest 27/27 on the
  simulator, simulator build succeeded.
- **Test only: the default plus a 3-level KLT pyramid** (`levels=3`, from the front-end work;
  the default's tile quota is already the soft one). 3 seeds, median SE3 cm / maps, default
  -> with 3 levels: Hilti UZH 37.1 / 1 -> 37.5 / 1; exp14 4.5 / 1 -> **3.7** / 1; room1
  1.4 / 3 -> 1.3 / 2; V1_01 4.0 / 2 -> 4.0 / 1; MH_01 6.3 / 1 -> **5.8** / 1. Phones, maps:
  5027634d8d 6 -> **9**, 74f9907916 4 -> 5, ae44866562 4 -> 5, the other five unchanged;
  22 -> 27 over the eight. Better on the datasets, worse on the phones; the default stays.

