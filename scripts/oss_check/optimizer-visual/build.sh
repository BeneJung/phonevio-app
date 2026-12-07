#!/bin/bash
# scripts/oss_check/optimizer-visual/build.sh
# phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "optimizer-visual"
# (Optimizer.swift: GlobalBundleAdjustemnt / BundleAdjustment, PoseOptimization, LocalBundleAdjustment
# (local mapping and merge), OptimizeSim3).
#
# Builds
#   <out>/ov_oracle  C++ oracle (oracle.cpp): runs the ORIGINAL ORB_SLAM3::System (MONOCULAR) on a real
#                    recording, dumps the map and the test cases, and runs every case with the original
#                    Optimizer functions in a fork of the process (linked against the C++ ORB-SLAM3
#                    ~/.orbslam3-upstream/build/macos/liborbslam3.a, same flags as the library)
#   <out>/ov_check   Swift check (main.swift + every .swift file of the given OrbSlamSwift folder): rebuilds
#                    the map, runs the same cases on the port, compares (see the header of main.swift)
#
#   build.sh <OrbSlamSwift folder> <out dir> [run [<recording> [<nframes>]]]
#     run: runs the oracle on code/runs/<recording> (default iphone-lego1, all frames, real-time pacing)
#          into <out dir>/work, then ov_check on it. Pass: "OPTIMIZER-VISUAL CHECK PASSED", exit 0.
#   example (from the repository root, app/PhoneVIO):
#     scripts/oss_check/optimizer-visual/build.sh StrayScanner/OrbSlamSwift /tmp/ov run iphone-lego1
#
# Other recordings: build.sh <folder> <out> run iphone-pots1   (or advio-15: 1552 frames, 217 keyframes,
# about 900 cases; the Swift side then takes ~10 min). SKIP_ORACLE=1 build.sh ... rebuilds only ov_check.
# ov_check <work> -only sim3 runs one kind of case; -v lists every case.
#
# What is compared and the tolerances: see the header of main.swift. Measured (2026-12, sandbox):
# LocalBundleAdjustment (both) and GlobalBundleAdjustemnt float-identical in every case on iphone-lego1,
# iphone-pots1, advio-15; PoseOptimization within 3e-8 (bit-identical in ~97 %); OptimizeSim3 within
# 1e-9 on iphone-lego1 but up to 6e-5 on ill-conditioned pairs of iphone-pots1 / advio-15 (FAIL at the
# 1e-6 tolerance). Both come from G2oOptimizer.swift summing J^T Omega J without Eigen's fused
# multiply-adds; probe_assembly.cpp in this folder measures Eigen's rule, and with it applied every case
# is bit-identical.
# After the layer-2 integration (Eigen's order for every unary / binary block, measured by
# probe_offdiag.cpp; LinearSolverEigen = Eigen's SimplicialLDLT): every pose, sim3, lba and gba case
# bit-identical on iphone-lego1, iphone-pots1 and advio-15; merge cases pass, 2 of 8 on advio-15 within
# 2e-9 (map points whose C++ observations are in address order, PORTING.md section 4).
#
# The folder argument lets the same script check a sandbox copy or the real StrayScanner/OrbSlamSwift
# folder. Paths may contain spaces. Never rebuilds the ORB-SLAM3 libraries.
#
# This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
# GNU General Public License, version 3 or later (ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos,
# Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza).
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <out dir> [run [<recording> [<nframes>]]]"; exit 2; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
PROJ="$(cd "$HERE/../../../../.." && pwd)"   # Mini-Project 2026 - Smartphone VIO

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
if [ "${SKIP_ORACLE:-0}" != "1" ]; then
echo "building ov_oracle (C++)"
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 \
  -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz \
  -o "$OUT/ov_oracle"
fi

echo "building ov_check (Swift)"
# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/ov_check"

if [ "${3:-}" = "run" ]; then
  REC="${4:-iphone-lego1}"
  RUNS="$PROJ/code/runs/$REC"
  mkdir -p "$OUT/work"
  rm -f "$OUT/work"/res_*.bin
  "$OUT/ov_oracle" "$HERE/../../../vocabulary/ORBvoc.bin" "$RUNS/orbslam3.yaml" "$RUNS/euroc" "${5:-0}" "$OUT/work" > "$OUT/work/oracle.log" 2>&1 \
    || { tail -20 "$OUT/work/oracle.log"; exit 1; }
  grep "^oracle:" "$OUT/work/oracle.log"
  "$OUT/ov_check" "$OUT/work"
fi
