#!/bin/bash
# scripts/oss_check/matcher-geometry/build.sh  (phonevio, OrbSlamSwift verification, unit "matcher-geometry")
#
# Builds the two programs of the matcher-geometry check (ORBmatcher.swift, MLPnPsolver.swift,
# Sim3Solver.swift on stereo / RGB-D / two-camera fisheye data, OrbSlamSwift/README.md E1-E5):
#   <outdir>/mg_oracle  C++ oracle (oracle.cpp) against the C++ ORB-SLAM3 Mac library and its OpenCV
#   <outdir>/mg_check   Swift check (main.swift + every .swift file of the given OrbSlamSwift folder)
#
#   build.sh <OrbSlamSwift folder> <outdir> [run [check options]]
#
# With "run" it runs <outdir>/mg_check (options: --only stereo|rgbd|fisheye, --keep, see main.swift).
# Expected last line: MATCHER-GEOMETRY CHECK PASSED (exit code 0). Never rebuilds the ORB-SLAM3 libraries.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [run [check options]]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
  "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_imgcodecs.a \
  $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation \
  -framework CoreGraphics -framework ImageIO -lz -o "$OUT/mg_oracle"

# The port is pure Swift since 4 Dec 2026; an older snapshot that still imports the C module ORBSLAM3
# is linked against the xcframework slice.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"
  LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
# -O -wmo: the build mode of the app and of oss_run (some float contractions differ without -wmo,
# see the stereoProjJac note in G2oTypes.swift; -wmo since 4 Dec 2026)
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" xcrun --sdk macosx swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/mg_check" \
  2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^[[:space:]]*$\|DeprecatedDeclaration" >&2)
echo "built $OUT/mg_oracle and $OUT/mg_check"
if [ "${3:-}" = "run" ]; then shift 3; exec "$OUT/mg_check" --oracle "$OUT/mg_oracle" "$@"; fi
