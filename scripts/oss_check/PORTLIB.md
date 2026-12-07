# portlib: OrbSlamSwift oracle checks link a cached port library

The checks in this folder compare the Swift port (`StrayScanner/OrbSlamSwift`) with the C++
ORB-SLAM3 build, unit by unit (see `StrayScanner/OrbSlamSwift/README.md`, "How the port is
checked"). Instead of compiling the whole port inside every check build, the port is compiled once
per port version (source fingerprint) into a cached library; every check compiles only its own
files and links it.

O = scripts/oss_check

## Design

- `O/portlib.sh <OrbSlamSwift folder> [codegen flags]` builds/caches the library, prints its folder
  `${OSS_PORTLIB_CACHE:-~/.cache/oss_portlib}/<key>` (libOrbSlamSwift.a, OrbSlamSwift.swiftmodule, key.txt, build.log).
  Library = `xcrun --sdk macosx swiftc <flags> -module-name OrbSlamSwift -enable-testing -parse-as-library -emit-library
  -static -emit-module <port files in glob order>`.
  Key = sha256(format version, flags, swiftc --version, toolchain + SDK path/version, name + sha256 of each *.swift
  sorted). Lock folder `<key>.lock` (pid + start time, stale lock taken over), build in `.tmp.<key>.<pid>`, then `mv`.
  Entries unused for 14 days are pruned after a new build.
- `O/portswiftc.sh <port folder> <compiler command> <old swiftc args without "$SWIFTDIR"/*.swift>`: drop-in wrapper.
  Picks the codegen flags out of the args (-O/-Onone/-Osize, -wmo, -g, -swift-version, -sanitize=, -target, -sdk, -D)
  -> library variant; then runs the same compiler command with the same args in the same order (check files
  unchanged) + `-I <lib> -Xfrontend -testable-import-module -Xfrontend OrbSlamSwift -Xlinker -force_load -Xlinker
  <lib>/libOrbSlamSwift.a`. `OSS_PORTLIB=0` = the old command exactly (port files inserted before the first .swift
  arg). `OSS_PORTLIB_TIMELOG=<file>` appends library/compile seconds per call.

### Choices, and why

1. **No edits of main.swift / check files.** Instead of adding `@testable import OrbSlamSwift` to every check file,
   portswiftc.sh passes `-Xfrontend -testable-import-module -Xfrontend OrbSlamSwift` (the implicit form of
   `@testable import`). Several builds compile files outside oss_check (oss_run/DatasetReaders.swift,
   DatasetRun.swift, oss_run/main.swift, scripts/orb_check/main.swift, scripts/stereo_edges_check/main.swift).
   With the flag, all files compile unchanged with their own paths and line numbers (#filePath in
   orbmatcher/dbow2/frame/matcher-geometry main.swift stays right).
2. **Library variant per flag set, not one -wmo library.** 15 checks build with `-O` (no -wmo) (orbmatcher, math,
   lie, solver, solver/ldlt, camera-imu, dbow2, keyframe, map, geometry-solvers, optimizer-graph, optimizer-inertial,
   optimizer-visual, cameras-settings, orbcv-extractor). -O vs -O -wmo can change float results (FNMADD selection
   after inlining; see the stereoProjJac note in G2oTypes.swift). To keep each check's own flags, the library
   variant is chosen by them: `-O -wmo -swift-version 5` and `-O -swift-version 5` (plus `-sanitize=thread`
   variants for the TSan builds). So a port version costs at most 2 library builds for the normal checks (+1 per
   TSan variant, +1 for each patched copy: keyframe-mappoint errcheck_src).
3. `-force_load` of the static library: a static archive member that nothing references by symbol would otherwise
   be dropped (e.g. a protocol conformance in an extension file), changing dynamic casts / printing. -force_load
   links every object as a one-module build does.
4. Library compile order = the glob order of `"$PORT"/*.swift`; the key uses the names sorted bytewise.
5. Script location: the wrapper is found as `${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}`, so a build.sh copied
   to another folder can still find it.
6. Port folders that still `import ORBSLAM3` (old snapshots): portlib.sh exits 3 and portswiftc.sh falls back to the
   one-module compile.

Not through portlib (full compiles): oss_run/build.sh (used by system, savers-runner, system/e2e) and
orbcv_check/build.sh (orbcv-extractor).

## Inputs in this repository (`reference/`)

- `reference/frames.txt`: the 16 test frames (4 each of 9559250e9a, 76f5cdbb01, iphone-lego1, advio-15),
  one PNG per line, relative to the folder that holds `app/` and `code/` (the recordings are in
  `code/runs`, not in git). The checks that read it (camera-imu, dbow2, frame, geometry-solvers,
  keyframe, map, orbmatcher) take a line that is not absolute as relative to that folder; `FRAMES=` or
  `--frames` selects another list.
- `reference/settings/Stereo_TUM-VI.yaml`: upstream's `Examples/Stereo/TUM-VI.yaml` with the camera
  keys of the v1.0 settings reader (header of the file).
- `reference/score.py`: the scoring of trajectories against ground truth as ORB-SLAM3's
  `evaluation/evaluate_ate_scale.py` does it (used by system/e2e, system/modes, tracking ext).
- `regression/`: the 16-run regression of the port and its baseline (README there).

## The C++ build folder (`ORBSLAM3_UPSTREAM_WORK`)

The C++ side of the checks (oracles, reference runs) comes from a Mac build of plain upstream ORB-SLAM3
4452a3c with only the build changes a headless Mac build needs (no guards, no fixes). Its folder is
`$ORBSLAM3_UPSTREAM_WORK`, default `~/.orbslam3-upstream` (outside the repository: OpenCV's build fails in a
path with spaces). It is built by `scripts/orbslam3_upstream/build_all.sh` (README.md there lists every build
change). The checks read (never write or rebuild):

| Path in the folder | What |
|---|---|
| `src/ORB_SLAM3` | the C++ sources the library was built from (headers for the oracles; `tracking` recompiles `src/MLPnPsolver.cpp`) |
| `src/shims`, `src/api` | the include shims of the Mac build (Boost, Pangolin, OpenCV parts that are not built) and its C interface |
| `build/macos/liborbslam3.a`, `build/macos/opencv`, `build/macos/obj` | the static library, OpenCV 4.10 (arm64, Carotene, no IPP), the library's objects |
| `build/macos/mono_inertial` | the C++ runner for a recording in EuRoC layout (system, tracking e2e, local-mapping e2e) |
| `dist/ORBSLAM3.xcframework` | the library with its C interface as the C module ORBSLAM3: needed by orb_check, orbcv_check and orbcv-extractor (their C++ side), and by older port snapshots that import ORBSLAM3 |
| `upstream/ORB_SLAM3`, `upstream/eigen-3.4.0` | an unchanged checkout of 4452a3c (Examples: settings, time stamps, associations; Vocabulary/ORBvoc.txt) and Eigen 3.4.0 |
| `datasets/` | EuRoC MH_01_easy / V1_01_easy, TUM-VI room1_512_16, TUM RGB-D fr1_desk / fr3_long_office_household |
| `reference/` | the C++ reference runs (`<mode>/<seq>/run1..5`, `summary.json` of score.py) |

The vocabulary is the app's `vocabulary/ORBvoc.bin` (scripts/make_vocabulary; byte-identical to the
`ORBvoc.bin` the C++ build writes from upstream's ORBvoc.txt).

Every check was run once against this plain upstream build on 7 Dec 2026:
`RESULTS_UPSTREAM_2026-12-07.md` in this folder (what passed, what differs and why). Results recorded before
that date were made against an older C++ build that also carried guards at the places where the port has its
guards.

## Options by name (OSS_OPTIONS)

The runner and several checks read `OrbSlamOptions` by name from `OSS_OPTIONS` (`threads`, `registerTimes`).
Only the port reads it; the C++ oracles have no such setting.
`portswiftc.sh` and `oss_run/build.sh` add the check-only extension
`scripts/plainport_shims/OrbSlamOptionsApply.swift` (`OrbSlamOptions.apply`) when the port folder has none; it is
not part of the app.

## What builds against the port (6 Dec 2026)

Every script that compiles the port, Swift side and C++ oracle, built against it on 6 Dec 2026 (built, not run:
the last results and the open ones are in StrayScanner/OrbSlamSwift/README.md, "How the port is checked").
loop-closing, keyframe-mappoint, tracking and orbcv-extractor were changed on 7 Dec 2026 (parts for code
that is not in the port removed); they and the other checks were built and run against the plain
upstream build on 7 Dec 2026, except those listed under "Not run" in `RESULTS_UPSTREAM_2026-12-07.md`:

| Check | Built |
|---|---|
| atlas-files, camera-imu, cameras-settings, dbow2, frame, frame-stereo, g2o-types, geometry-solvers | yes |
| keyframe, keyframe-mappoint, lie, local-mapping, loop-closing, map, map-serialization, matcher-geometry, math | yes |
| optimizer, optimizer-graph, optimizer-inertial, optimizer-visual, orbcv-extractor, orbmatcher, savers-runner, solver, solver/ldlt | yes |
| system, system/depth_resize, system/e2e (with TSan), system/exact, system/modes, system/resize-loc, tracking | yes |
| oss_run, orb_check, orbcv_check (Mac and iOS simulator), kb8_check, settings_stereo_check, semilive_check, stereo_check, stereo_edges_check | yes |
| orbslam_check | no: broken since 4 Dec 2026 (its build.sh says "Not built since 4 Dec 2026"; ResultSettings lives in MapView.swift) |

Some checks had parts for code that is not in the port (double-point undistortion, the inverse-depth types,
ORB-SLAM2's loop rules, verification hooks); those parts are gone, and older logs of camera-imu no longer compare
line by line (its oracle's random sequence changed).
