#!/bin/bash
# scripts/oss_check/map-serialization/build.sh  (phonevio, OrbSlamSwift verification, unit "map-serialization")
#
# Builds the two programs of the map-serialization check (MapSerialization.swift, Map.swift, Atlas.swift:
# PreSave / PostLoad of Atlas, Map, KeyFrame, MapPoint against the original ORB-SLAM3 C++):
#   <outdir>/mapser_oracle  C++ oracle (oracle.cpp) against the C++ ORB-SLAM3 Mac library
#   <outdir>/mapser_check   Swift check (main.swift + every .swift file of the given OrbSlamSwift folder)
#
#   build.sh <OrbSlamSwift folder> <outdir> [run]
#
# With "run": (1) the in-memory oracle comparison on EuRoC MH_01 + TUM-VI room1 (work files in
# <outdir>/work; the raw images are deleted at the end), (2) the Swift round trip on real runs of the
# port: code/runs/iphone-lego1 mono-inertial, the same with OSS_OPTIONS=threads, and
# code/runs/76f5cdbb01 mono (4 maps). About 2 minutes after the build.
# Pass: exit 0, "MAP-SERIALIZATION ORACLE CHECK PASSED: all <n> lines identical",
# "ADDRESS ORDER == ID ORDER: yes" and "MAP-SERIALIZATION ROUND TRIP PASSED" (three times).
# Never rebuilds the ORB-SLAM3 libraries; only reads them. The port is pure Swift; a folder that still
# imports ORBSLAM3 (an older snapshot) is linked against the xcframework.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [run]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../../../../.." && pwd)"     # Mini-Project folder (app/, code/)

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 \
  -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz \
  -o "$OUT/mapser_oracle"

LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"
  LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" xcrun --sdk macosx swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/mapser_check" \
  2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
echo "built $OUT/mapser_oracle and $OUT/mapser_check"

if [ "${3:-}" = "run" ]; then
  RUNS="$PROJ/code/runs"
  rc=0
  "$OUT/mapser_check" --oracle "$OUT/mapser_oracle" --work "$OUT/work" \
    --tumvi-yaml "$HERE/../reference/settings/Stereo_TUM-VI.yaml" || rc=1
  "$OUT/mapser_check" --real "$RUNS/iphone-lego1/euroc" "$RUNS/iphone-lego1/orbslam3.yaml" 2>/dev/null || rc=1
  OSS_OPTIONS=threads "$OUT/mapser_check" --real "$RUNS/iphone-lego1/euroc" "$RUNS/iphone-lego1/orbslam3.yaml" 2>/dev/null || rc=1
  "$OUT/mapser_check" --real "$RUNS/76f5cdbb01/euroc" "$RUNS/76f5cdbb01/orbslam3.yaml" --mono 2>/dev/null || rc=1
  rm -f "$OUT/work"/img_*.raw
  exit $rc
fi
