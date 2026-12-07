#!/bin/bash
# scripts/oss_check/g2o-types/build.sh
# phonevio: check of the OrbSlamSwift unit "g2o-types" (G2oTypes.swift, OptimizableTypes.swift,
# G2oStandardTypes.swift; the stereo types of the former G2oStereoTypes.swift are
# merged into the first three) against the original ORB-SLAM3 C++.
#
#   build.sh <OrbSlamSwift folder> <outdir> [run [n_edges [n_ba]]]
#
# Builds (C++: clang -O3 with the flags of the library build, against the C++ ORB-SLAM3 static library
# ~/.orbslam3-upstream/build/macos/liborbslam3.a, its g2o, Eigen 3.4.0, Sophus and OpenCV 4.10; Swift:
# swiftc -O -wmo -swift-version 5, the build mode of the app and of oss_run, the given folder + one
# main.swift; the port is pure Swift, the xcframework is linked only for folders that still import it):
#   <outdir>/oracle       oracle.cpp: monocular / inertial types on the 8 recordings of code/runs
#   <outdir>/check_swift  main.swift (modes free, rec, and camf for oracle_ext's CAMF records)
#   <outdir>/oracle_ext   oracle_ext.cpp: stereo / two-camera types on REAL data (EuRoC MH_01, V1_01,
#                         TUM-VI room1; see its header)
#   <outdir>/oracle_se    ../../stereo_edges_check/oracle.cpp (random + border cases, small BAs)
#   <outdir>/check_se     ../../stereo_edges_check/main.swift, built -wmo (that tool's own build.sh
#                         builds without -wmo; the -wmo build found the stereoProjJac FNMADD sign of
#                         zero)
# With "run" it then runs run.sh <outdir> [n_edges [n_ba]] (what is compared: run.sh).
# The folder argument lets the same check run on a sandbox copy or on the app's real folder
# (StrayScanner/OrbSlamSwift).
set -euo pipefail
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
SE="$HERE/../../stereo_edges_check"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
cxx() {  # cxx <source> <output>
  xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
    -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
    -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
    "$1" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
    $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_imgcodecs.a \
    $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation \
    -framework CoreGraphics -framework ImageIO -lz -o "$2"
}

LINK=()
if grep -q "^import ORBSLAM3" "$SWIFTDIR"/*.swift; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"
  LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
swiftbuild() {  # swiftbuild <main.swift> <output>
  bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" xcrun --sdk macosx swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
    "$1" -o "$2" 2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
}

pids=()
cxx "$HERE/oracle.cpp" "$OUT/oracle" & pids+=($!)
cxx "$HERE/oracle_ext.cpp" "$OUT/oracle_ext" & pids+=($!)
cxx "$SE/oracle.cpp" "$OUT/oracle_se" & pids+=($!)
for p in "${pids[@]}"; do wait "$p" || { echo "build.sh: an oracle failed to build"; exit 1; }; done
swiftbuild "$HERE/main.swift" "$OUT/check_swift"
swiftbuild "$SE/main.swift" "$OUT/check_se"
echo "built oracle, oracle_ext, oracle_se, check_swift, check_se in $OUT"

if [ "${3:-}" = "run" ]; then
  exec bash "$HERE/run.sh" "$OUT" "${4:-3000}" "${5:-50}"
fi
