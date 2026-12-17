#!/bin/bash
# Check of the OrbSlamSwift unit "math" (EigenTypes.swift, DenseMatrix.swift, OrderedContainers.swift,
# CppSupport.swift) against the original C++ (Eigen 3.4.0 / OpenCV / ORB-SLAM3 as the app's ORB-SLAM3 build
# compiles them). Builds the C++ oracle (oracle.cpp) and the Swift check (main.swift + all of OrbSlamSwift),
# and with --run also runs them.
#
#   build.sh <OrbSlamSwift folder> <output folder> [--run]
#
# Then: <out>/math_oracle <out>/math_oracle.bin "<project>/code/runs"
#       <out>/math_check <out>/math_oracle.bin
# math_check prints one line per comparison class and ends with "MATH CHECK PASSED" or "MATH CHECK FAILED".
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
OSS="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
RUNS="$(cd "$HERE/../../../../.." && pwd)/code/runs"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
# Same flags as the C++ ORB-SLAM3 build of the Mac library (-O3, C++14, arm64).
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a \
  $CV/lib/libopencv_calib3d.a $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a \
  $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation \
  -framework CoreGraphics -framework ImageIO -lz -o "$OUT/math_oracle"

# The C module ORBSLAM3 (xcframework of the C++ build): only for an older port folder that still imports it.
LINK=()
if grep -lq "^import ORBSLAM3" "$OSS"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"; LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$OSS" swiftc -O -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/math_check"

if [ "${3:-}" = "--run" ]; then
  "$OUT/math_oracle" "$OUT/math_oracle.bin" "$RUNS"
  "$OUT/math_check" "$OUT/math_oracle.bin"
fi
