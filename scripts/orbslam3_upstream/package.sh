#!/bin/bash
# Packs the Mac library with the OpenCV parts it uses and the C header into
# <work>/dist/ORBSLAM3.xcframework (one macos-arm64 slice, the C module ORBSLAM3). Needed by
# scripts/orb_check, scripts/orbcv_check and oss_check/orbcv-extractor, whose Swift side calls the
# C interface.
#   scripts/orbslam3_upstream/package.sh   (after build_orbslam3.sh)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
WORK=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}
B=$WORK/build/macos
HEADERS=$WORK/build/headers
rm -rf "$HEADERS" && mkdir -p "$HEADERS"
cp "$HERE/api/orbslam3_c.h" "$HEADERS/"
cat > "$HEADERS/module.modulemap" <<MAP
module ORBSLAM3 {
    header "orbslam3_c.h"
    link "c++"
    link framework "Accelerate"
    export *
}
MAP
LIBS=("$B/liborbslam3.a" "$B"/opencv/lib/libopencv_calib3d.a "$B"/opencv/lib/libopencv_features2d.a
      "$B"/opencv/lib/libopencv_flann.a "$B"/opencv/lib/libopencv_imgproc.a "$B"/opencv/lib/libopencv_core.a)
for extra in "$B"/opencv/lib/opencv4/3rdparty/*.a; do [ -f "$extra" ] && [[ "$extra" != *png* ]] && LIBS+=("$extra"); done
mkdir -p "$B/package"
xcrun --sdk macosx libtool -static -o "$B/package/libORBSLAM3.a" "${LIBS[@]}" 2>/dev/null
rm -rf "$WORK/dist/ORBSLAM3.xcframework" && mkdir -p "$WORK/dist"
xcodebuild -create-xcframework -library "$B/package/libORBSLAM3.a" -headers "$HEADERS" \
  -output "$WORK/dist/ORBSLAM3.xcframework" > /dev/null
echo "$WORK/dist/ORBSLAM3.xcframework"
