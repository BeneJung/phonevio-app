#!/bin/bash
# scripts/oss_check/system/depth_resize/build.sh <OrbSlamSwift folder> <outdir>
# Builds oracle.cpp (cv::resize, links the Mac OpenCV only), runs it once (cases.bin is kept in <outdir> and
# reused), builds the check against the folder's System.swift and runs it. Pass: "DEPTH RESIZE CHECK PASSED".
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
SWIFTDIR="$(cd "$1" && pwd)"; mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; CV=$W/build/macos/opencv
if [ ! -f "$OUT/cases.bin" ]; then
  xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -w -I$CV/include/opencv4 "$HERE/oracle.cpp" \
    $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -lz -o "$OUT/oracle"
  "$OUT/oracle" "$OUT/cases.bin"
fi
# the port from its cached library (portswiftc.sh); OSS_PORTLIB=0: port + main.swift in one module, as before (the
# copies of both in $OUT/src that the old build compiled are not needed)
bash "${OSS_PORTSWIFTC:-$HERE/../../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate "$HERE/main.swift" \
  -o "$OUT/depth_resize_check" 2>&1 | grep -E "error" || true
"$OUT/depth_resize_check" "$OUT/cases.bin"
