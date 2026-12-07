#!/bin/bash
# Plain upstream ORB-SLAM3 (4452a3c) for the Mac, from nothing: sources, OpenCV, the library, the
# xcframework, the runner, the example programs and the vocabulary in binary form. Needs Xcode and
# CMake (brew install cmake). See README.md in this folder.
#   scripts/orbslam3_upstream/build_all.sh
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
WORK=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}
"$HERE/fetch.sh"
python3 "$HERE/prepare_sources.py"
[ -f "$WORK/build/macos/opencv/lib/libopencv_core.a" ] || "$HERE/build_opencv.sh"
"$HERE/build_orbslam3.sh"
"$HERE/package.sh"
"$HERE/build_tools.sh"
"$HERE/tools/reference/build.sh"
[ -f "$WORK/dist/ORBvoc.bin" ] || "$WORK/build/macos/mono_inertial" --convert \
  "$WORK/upstream/ORB_SLAM3/Vocabulary/ORBvoc.txt" "$WORK/dist/ORBvoc.bin"
echo "done: $WORK"
