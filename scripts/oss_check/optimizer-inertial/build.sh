#!/bin/bash
# scripts/oss_check/optimizer-inertial/build.sh
# phonevio: check of the OrbSlamSwift unit "optimizer-inertial" (OptimizerInertial.swift) against the
# original ORB-SLAM3 C++ (dump and replay on a real IMU_MONOCULAR run, see oracle.cpp and main.swift).
#
# Builds both sides of the check:
#   <outdir>/oracle       C++ (oracle.cpp) against the C++ ORB-SLAM3 library
#                         ~/.orbslam3-upstream/build/macos/liborbslam3.a, its g2o, Eigen 3.4.0, Sophus and
#                         OpenCV 4.10 (Mac, arm64; clang -O3, the flags of the library build)
#   <outdir>/check_swift  the given OrbSlamSwift folder + main.swift (swiftc -O, Swift 5 mode)
#
#   build.sh <OrbSlamSwift folder> <outdir> [run [<recording>]]
#
# With "run" it also makes the data and compares (the C++ run takes about the recording's length,
# ~15 s for iphone-lego1, plus the forked tests):
#   <outdir>/oracle run vocabulary/ORBvoc.bin <rec>/orbslam3.yaml <rec>/euroc <outdir>/data
#   <outdir>/oracle marg <outdir>/data
#   <outdir>/check_swift <outdir>/data [test names]
# <recording> defaults to code/runs/iphone-lego1. Pass: "OPTIMIZER-INERTIAL CHECK PASSED", exit 0.
# The folder argument lets the same check run on a sandbox copy or on the app's real folder
# (StrayScanner/OrbSlamSwift). The C++ run is threaded, so every run makes other dumps; the replay
# compares whatever the dumps hold.
set -euo pipefail
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
  "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics \
  -framework ImageIO -lz -o "$OUT/oracle"

# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/check_swift" 2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
echo "built $OUT/oracle and $OUT/check_swift"

if [ "${3:-}" = "run" ]; then
  REC="${4:-$HERE/../../../../../code/runs/iphone-lego1}"
  rm -rf "$OUT/data"; mkdir -p "$OUT/data"
  if ! "$OUT/oracle" run "$HERE/../../../vocabulary/ORBvoc.bin" "$REC/orbslam3.yaml" "$REC/euroc" "$OUT/data" > "$OUT/oracle_run.log" 2>&1; then
    tail -5 "$OUT/oracle_run.log"; echo "the C++ run failed (log: $OUT/oracle_run.log)"; exit 1
  fi
  grep "^\[oracle\]" "$OUT/oracle_run.log" || true
  "$OUT/oracle" marg "$OUT/data"
  # The port's LinearSolverEigen is a single-threaded port of Eigen's SimplicialLDLT (the former
  # Accelerate sparse LDLT was multithreaded and not reproducible). OSS_SENSITIVITY=1 reruns every BA
  # test and prints the Swift-vs-Swift difference (expected bit-identical).
  "$OUT/check_swift" "$OUT/data"
fi
