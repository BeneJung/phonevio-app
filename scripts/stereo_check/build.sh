#!/bin/bash
# scripts/stereo_check/build.sh
# phonevio: check of OrbSlamSwift/FrameStereo.swift (per-frame stereo and depth association,
# OrbSlamSwift/README.md E1-E5) against the original ORB-SLAM3 C++.
#
#   build.sh <OrbSlamSwift folder or snapshot> <outdir> [run [framesPerSequence]]
#
# Builds
#   <outdir>/stereo_oracle  C++ (oracle.cpp) against ~/.orbslam3-upstream/build/macos/liborbslam3.a and its
#                           OpenCV 4.10 (Mac, arm64); never rebuilds the libraries
#   <outdir>/stereo_check   the OrbSlamSwift folder (with KannalaBrandt8.swift and FrameStereo.swift)
#                           + main.swift
# With "run": the oracle writes the cases to <outdir>/work (framesPerSequence frames of each of the
# five sequences, default 100, plus synthetic cases; about 0.4 GB at 100), stereo_check compares,
# and the case files are deleted again. Exit code 0 only if every case is bit-identical.
# The file(s) live in StrayScanner/OrbSlamSwift: a file the OrbSlamSwift folder already has is not added
# a second time, so the tool runs against the app's folder (or a snapshot of it) as it is, and still
# against older snapshots that lacked them.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [run [framesPerSequence]]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
STAGING="$HERE/../../StrayScanner/OrbSlamSwift"   # fallback for snapshots without the files
TUMVI_YAML="$HERE/../oss_check/reference/settings/Stereo_TUM-VI.yaml"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
  "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_imgcodecs.a \
  $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation \
  -framework CoreGraphics -framework ImageIO -lz -o "$OUT/stereo_oracle"

EXTRA=()
for f in KannalaBrandt8.swift FrameStereo.swift; do [ -f "$SWIFTDIR/$f" ] || EXTRA+=("$STAGING/$f"); done
# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
xcrun --sdk macosx swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$SWIFTDIR"/*.swift ${EXTRA[@]+"${EXTRA[@]}"} "$HERE/main.swift" \
  -o "$OUT/stereo_check" 2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
echo "built $OUT/stereo_oracle and $OUT/stereo_check"

if [ "${3:-}" = "run" ]; then
  rm -rf "$OUT/work"; mkdir -p "$OUT/work"
  "$OUT/stereo_oracle" "$OUT/work" "${4:-100}" "$TUMVI_YAML" > "$OUT/work/oracle_log.txt" 2>&1; tail -1 "$OUT/work/oracle_log.txt"
  set +e
  "$OUT/stereo_check" "$OUT/work"
  rc=$?
  set -e
  rm -f "$OUT/work"/case_*.bin
  exit $rc
fi
