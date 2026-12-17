# oss_check/orbcv-extractor

Check of the unit orbcv-extractor of OrbSlamSwift: `ORBExtractor.swift` and `OrbCV.swift`
(OrbSlamSwift/README.md E19: OpenCV's FAST, resize, GaussianBlur and fastAtan2 in Swift, so that the port
needs no C++).

build.sh runs steps 1-3.

## Run

```
scripts/oss_check/orbcv-extractor/build.sh <OrbSlamSwift folder> <output folder> run
```

(from anywhere; paths with spaces must be quoted). Without `run` it only builds. Takes about
10 minutes (4 builds of which 2 compile the whole port, then the checks). Expected last line:

```
ORBCV-EXTRACTOR CHECK PASSED
```

Needs `dist/ORBSLAM3.xcframework` of the C++ build folder (scripts/oss_check/PORTLIB.md; the oracle: the original C++ ORBextractor and the
`orbcv_*` functions, OpenCV 4.10), the datasets in `~/.orbslam3-upstream/datasets` (EuRoC MH_01 /
V1_01, TUM-VI room1, TUM RGB-D fr1_desk / fr3_long_office_household), the recordings in
`code/runs/`, and `vocabulary/ORBvoc.bin`. A booted iOS simulator for the iOS flavour
of OpenCV (else that part is reported as SKIPPED).

## What is compared

| # | Check | Against | Must be |
|---|---|---|---|
| 1 | grep of the port | - | 0 files with `import ORBSLAM3`, 0 calls of `orbcv_*` or `orbslam3_*` (comments may name them) |
| 2 | `scripts/orb_check` on 16 recording frames (2 per recording; 1500 and 7500 = 5 x 1500 features, the initial extractor), 8 EuRoC frames (1200 and 5000), 6 TUM-VI frames (1000, lapping area 0-511 and 100-400), 6 TUM RGB-D frames (1000) | the C++ ORBextractor (`orbslam3_extract_orb`) | ALL IDENTICAL: Float bit patterns of every keypoint, descriptor bytes, monoCount; plus the crash inputs and ORBMapPoint self-tests of orb_check |
| 3 | `scripts/orbcv_check` on the Mac, all 36 frames | `orbcv_*` (OpenCV with the Carotene HAL) | ALL IDENTICAL, every function |
| 3 | `scripts/orbcv_check` in the iOS simulator (`xcrun simctl spawn`) | `orbcv_*` of the iOS build (OpenCV without Carotene, as on the phone) | ALL IDENTICAL |
| 3 | `scripts/orbcv_check/thread_check.swift`, thread sanitizer | one-thread result | ALL IDENTICAL, no TSan report |

Everything here is bit-exact: the C++ extractor and OpenCV's four functions are deterministic and
the operations are the same.

Not in this tool (run separately): the 16 mono / mono-inertial end-to-end runs,
`scripts/oss_check/regression/regression.sh "<OrbSlamSwift folder>" <outdir>` →
`REGRESSION: IDENTICAL (16 runs)`.

## Results (4 Dec 2026, OrbSlamSwift with E19 wired in)

`ORBCV-EXTRACTOR CHECK PASSED`.

- orb_check: 16 recording frames 22,702 keypoints (1500) and 58,269 (7500); EuRoC 9,647 (1200) and
  38,312 (5000); TUM-VI 5,697 (lapping 0-511 and 100-400); TUM RGB-D 6,000. All bit-identical.
- orbcv_check: Mac and iOS simulator ALL IDENTICAL on 36 frames (1.34 M FAST keypoints, 15.4 M
  fastAtan2 inputs, every pyramid level's resize and blur); thread_check under TSan: no report.
- regression.sh: `REGRESSION: IDENTICAL (16 runs)`.

Note on the frame order: the first recording frame must not be an advio (853 x 480) frame.
orb_check also runs the C++ on its first image transposed, and the original C++ crashes on that
(SIGSEGV in DistributeOctTree, `vpIniNodes[kp.pt.x/hX]` on an empty vector: level 7 is 134 x 238,
FAST area 102 / 206 = 0.495 rounds to nIni = 0). The port returns no keypoints for such a level
(ORBExtractor.swift change 7). build.sh puts a 640 x 480 recording first.
