# Coarse to fine: placing the tracked points in a finer picture (22 Dec 2026)

The tracker follows its points on the frame averaged down to 240 rows. That is robust (the
Lucas-Kanade window covers much of the scene, the averaging takes out noise), but it leaves
detail unused: phone video has 1440 rows. Tracking at 480 rows outright was measured before and
is worse (`code/docs/OWN_VIO.md`). So the points are still followed at 240 rows, and each is then
placed again in the frame at 480 rows (`LiveTracker.placeFinely`):

- it starts where the 240-row picture put the point, with at most 3 Lucas-Kanade steps;
- the window covers the same part of the scene (15 px at 240 rows, 29 px at 480);
- from the point's fine place in the frame before to this one, so the fine places follow each other;
- a motion more than 1 working px from the 240-row one is not taken; the point then keeps the
  240-row motion (about 0.2 % of the places).

Only the output changes: the same points are followed as without it.

Settings: `LiveTrackerConfig.fineRows` (0: off, the live chain's default; 480 in
`RecordingPassConfig`), `fineIterations`, `fineLimit`, `fineFeed` (the tracker goes on from the fine
places; off). In `final_check`: `fineRows=0`.

## Measured

`final_check`, SE3 ATE in cm, median, number of seeds in brackets. Datasets against ground truth
(their videos have 480 to 540 rows, so their full size is used). Phones against ARKit, which is a
comparison and not ground truth.

| recording | without | with |
|---|---|---|
| Hilti UZH | 36.4 (2) | 30.5 (2) |
| Hilti Exp14 | 5.3 (1) | 5.1 (1) |
| TUM-VI room1 | 1.43 (1) | 1.29 (1) |
| EuRoC MH_01 | 6.3 (3) | 6.2 (1) |
| EuRoC V1_01 | 4.00 (1) | 4.05 (1) |
| phone c4f26ee668 | 0.17 (1) | 0.17 (1) |
| phone 1b44435d50 | 0.59 (1) | 0.64 (1) |
| phone 76f5cdbb01 | 4.2 (1) | 4.3 (1) |
| phone 9559250e9a | 8.2 (1) | 7.5 (1) |
| phone 77140aa721 | 7.0 (1) | 6.6 (1) |
| phone ae44866562 | 8.3 (1) | 8.9 (1) |
| phone 5027634d8d (dark), 30 pictures a second | 62.5 (3) | 63.3 (3) |
| phone 5027634d8d, 15 a second, as the app runs it | 20.6 (3) | 20.3 (3) |
| phone 74f9907916 (dim), 30 a second | 17.9 (3) | 19.9 (3) |
| phone 74f9907916, 15 a second, as the app runs it | 18.2 (3) | 18.8 (3) |

With seed 0 alone the two dark recordings looked much worse with it at 30 pictures a second (42 to
63 and 9.5 to 20.0 cm). The other two seeds without it give 62.5 and 62.6, and 17.9 and 18.4 cm:
seed 0 was a lucky draw. The app runs both at 15 a second.

The whole fit's misfit falls (sigma 0.52 to 0.47 px on Hilti UZH, 0.94 to 0.79 on Exp14). On a
made-up frame moved by a known amount the median error falls from 0.015 to 0.006 working px
(`testFinePlacesAreNearerAndFollowTheSamePoints`).

Cost: 24 against 21 s on Hilti UZH and 35 against 28 s on Exp14, on a busy Mac. Not timed on a phone.
The tracking done while recording for the pass does this too.

Placing every point back into the tracker (`fineFeed`): 34.4 cm on Hilti UZH and 4.75 on Exp14 (seed 0),
against 28.6 and 5.10 without: no clear winner, off. 720 rows: runs, not measured.

Off (`fineRows=0`), `final_check`'s trajectories are byte-identical to main's code on 10 recordings
(the 8 phones, room1, V1_01; seed 0). MH_01 was not finished. Tests: 30 of 30 on the simulator.
