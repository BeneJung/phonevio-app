#!/bin/bash
# Builds the C++ runner for recordings in EuRoC layout: <work>/build/macos/mono_inertial
# (tools/mono_inertial.cpp through the C interface; used by oss_check system, tracking e2e and
# local-mapping e2e).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
WORK=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}
B=$WORK/build/macos
CV=$B/opencv
# PNG files are read with OpenCV's imgcodecs when it was built; without it (NO_IMGCODECS) Core
# Graphics reads them.
CODECS="$CV/lib/libopencv_imgcodecs.a"; DEFS=""
[ -f "$CODECS" ] || { CODECS=""; DEFS="-DNO_IMGCODECS"; }
THIRD=$(ls "$CV"/lib/opencv4/3rdparty/*.a 2>/dev/null || true)
cp "$HERE/tools/mono_inertial.cpp" "$WORK/src/mono_inertial.cpp"
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O2 -w $DEFS \
  -I"$WORK/src/api" -I"$CV/include/opencv4" "$WORK/src/mono_inertial.cpp" "$B/liborbslam3.a" \
  "$CV"/lib/libopencv_calib3d.a "$CV"/lib/libopencv_features2d.a "$CV"/lib/libopencv_flann.a \
  $CODECS "$CV"/lib/libopencv_imgproc.a "$CV"/lib/libopencv_core.a \
  $THIRD -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz -o "$B/mono_inertial"
echo "$B/mono_inertial"
