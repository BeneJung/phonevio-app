# kb8_check

Checks the fisheye camera of the Swift port, `StrayScanner/OrbSlamSwift/KannalaBrandt8.swift`
(OrbSlamSwift/README.md E5), bit for bit against the original C++ `ORB_SLAM3::KannalaBrandt8` of the C++ ORB-SLAM3 build
`~/.orbslam3-upstream/build/macos/liborbslam3.a` and its OpenCV 4.10 (Mac, arm64).

`KannalaBrandt8.swift` lives in `StrayScanner/OrbSlamSwift`. build.sh adds the file only if the OrbSlamSwift folder given does not have
it already, so the tool runs against the app's folder or a snapshot of it; the file argument is kept
for older snapshots and is otherwise ignored.

## Files

- `oracle.cpp`: the C++ side. It calls the original KannalaBrandt8 (and Pinhole, OpenCV's
  `fisheye::undistortPoints`, TwoViewReconstruction) and writes inputs and results as hex bit
  patterns. The record types (CAM, TOK, ISEQ, PROJ, PROJD, UNPROJ, FUND, TRIM, ROWDOT, MAT, TWOV,
  TRIMNF, MATNF and the edge section) are described in its header.
- `main.swift`: the Swift side (`check_swift`). It reads the file, recomputes every result with the
  port and compares bit for bit (two NaNs count as equal).
- `build.sh`: builds both programs and, with `run`, runs the check.

## Command

```sh
S="$(git rev-parse --show-toplevel)"   # the repository root (app/PhoneVIO); run inside the repository
"$S/scripts/kb8_check/build.sh" "$S/StrayScanner/OrbSlamSwift" "$S/StrayScanner/OrbSlamSwift/KannalaBrandt8.swift" <outdir> run [scale]
```

`scale` multiplies the number of random cases (default 1). The run exits with 0 only if every
record is identical; its last line is `KB8 CHECK: ALL IDENTICAL`.

Cameras: 0 and 1 are the TUM-VI room 512 px stereo pair, 2-5 random parameters, 6 camera 0 with
precision 1e-4, 7 a copy of camera 0, 8-14 the default constructor and special inputs. Random inputs
come from a fixed-seed xorshift64*, so the run is reproducible.

## Result

4 Dec 2026, against `StrayScanner/OrbSlamSwift` after the move (cameras-settings unit of the
extensions workflow, and again at the gate after layer 0), scale 1:

```
TRIM     records  81000  values   324000  mismatches 0
MAT      records  66000  values   264000  mismatches 0
TWOV     records     49  values    34074  mismatches 0
(... every record type: mismatches 0)
KB8 CHECK: ALL IDENTICAL
```

The cameras-settings unit's own tool, `scripts/oss_check/cameras-settings`, lists this tool with its
companions (settings_stereo_check, oss_check/camera-imu).
