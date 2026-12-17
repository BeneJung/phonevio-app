#!/bin/bash
# scripts/oss_check/system/e2e/build.sh <OrbSlamSwift folder> <outdir> [tsan]
# phonevio (OrbSlamSwift check, unit "system", layer-3 verify): builds into <outdir>
#   oss_run      the end-to-end runner from the folder (scripts/oss_run/build.sh)
#   sysrun       this folder's driver (main.swift + scripts/oss_run/DatasetReaders.swift + the folder), -O -wmo
#   sysrun_tsan  the same with -sanitize=thread (only with the third argument "tsan"; -O, not -wmo-sensitive)
#   oracle       oracle.cpp against the ORIGINAL C++ (liborbslam3.a, Mac OpenCV with imgcodecs); built once, it does
#                not depend on the folder (kept if present)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
SWIFTDIR="$(cd "$1" && pwd)"; mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
RUN="$HERE/../../../oss_run"
bash "$RUN/build.sh" "$OUT/oss_run" "$SWIFTDIR" 2>&1 | grep -E "error|built" || true
bash "${OSS_PORTSWIFTC:-$HERE/../../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate "$RUN/DatasetReaders.swift" "$HERE/main.swift" \
  -o "$OUT/sysrun" 2>&1 | grep -E "error" || true
[ -x "$OUT/sysrun" ] && echo "built $OUT/sysrun"
if [ "${3:-}" = tsan ]; then
  bash "${OSS_PORTSWIFTC:-$HERE/../../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -sanitize=thread -framework Accelerate "$RUN/DatasetReaders.swift" \
    "$HERE/main.swift" -o "$OUT/sysrun_tsan" 2>&1 | grep -E "error" || true
  [ -x "$OUT/sysrun_tsan" ] && echo "built $OUT/sysrun_tsan"
fi
if [ ! -x "$OUT/oracle" ] || [ "$HERE/oracle.cpp" -nt "$OUT/oracle" ]; then
  W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
  xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
    -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
    -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a \
    $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_calib3d.a $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a \
    $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) \
    -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz -o "$OUT/oracle"
  echo "built $OUT/oracle"
fi
