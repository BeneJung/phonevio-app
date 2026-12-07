#!/bin/bash
# scripts/oss_check/keyframe-mappoint/build.sh  (phonevio, OrbSlamSwift verification, unit "keyframe-mappoint")
#
# Check of the extension parts of KeyFrame.swift, MapPoint.swift and KeyFrameDatabase.swift (right camera
# E1-E5, E9 locks) against the original C++.
#
#   build.sh <OrbSlamSwift folder or snapshot> <outdir> [run [framesPerSequence]]
#
# Builds
#   <outdir>/keyframe_mappoint_oracle         C++ (oracle.cpp) against ~/.orbslam3-upstream/build/macos/liborbslam3.a
#                                             and its OpenCV (only linked, never rebuilt)
#   <outdir>/keyframe_mappoint_check          the OrbSlamSwift folder + main.swift (pure Swift, -O, -wmo)
#   <outdir>/keyframe_mappoint_check_errcheck the same with a copy of CppThreads.swift whose CppMutex is an
#                                             error-checking pthread mutex that traps on a second lock by
#                                             the same thread or a foreign unlock (lock test, E9)
# With "run": the oracle writes the frames, the script and its dump to <outdir>/work (default 16 frames per
# sequence), then the check runs the script three times on the port (sequential; CppMutex locking as in
# threads mode; the error-checking build in threads mode) and compares each dump line by line with the
# C++ one. Exit code 0 and "KEYFRAME-MAPPOINT CHECK PASSED" only if all three are identical. The frame files (about 40 MB at 16) are deleted at the end.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [run [framesPerSequence]]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
TUMVI_YAML="$HERE/../reference/settings/Stereo_TUM-VI.yaml"
VOC="$HERE/../../../vocabulary/ORBvoc.bin"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
  "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_imgcodecs.a \
  $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation \
  -framework CoreGraphics -framework ImageIO -lz -o "$OUT/keyframe_mappoint_oracle"

# An older snapshot that still imports the C module ORBSLAM3 is linked against the xcframework slice.
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"
  LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
FILTER='warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration'
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" xcrun --sdk macosx swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/keyframe_mappoint_check" 2> >(grep -v "$FILTER" >&2)

# lock test build: the folder with an error-checking CppMutex
rm -rf "$OUT/errcheck_src"; mkdir -p "$OUT/errcheck_src"
cp "$SWIFTDIR"/*.swift "$OUT/errcheck_src/"
python3 - "$OUT/errcheck_src/CppThreads.swift" <<'EOF'
import sys
p = sys.argv[1]; s = open(p).read()
old_init = "pthread_mutex_init(m, nil)"
new_init = ("var attr = pthread_mutexattr_t(); pthread_mutexattr_init(&attr); "
            "pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_ERRORCHECK); pthread_mutex_init(m, &attr); "
            "pthread_mutexattr_destroy(&attr)")
old_lock = "if cppThreadsActive { pthread_mutex_lock(m) }"
new_lock = "if cppThreadsActive { let r = pthread_mutex_lock(m); if r != 0 { fatalError(\"CppMutex: lock error \\(r) (locked twice by one thread)\") } }"
old_unlock = "if cppThreadsActive { pthread_mutex_unlock(m) }"
new_unlock = "if cppThreadsActive { let r = pthread_mutex_unlock(m); if r != 0 { fatalError(\"CppMutex: unlock error \\(r)\") } }"
for a, b in ((old_init, new_init), (old_lock, new_lock), (old_unlock, new_unlock)):
    if s.count(a) != 1: sys.exit("errcheck patch: pattern not found once: " + a)
    s = s.replace(a, b)
open(p, "w").write(s)
EOF
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$OUT/errcheck_src" xcrun --sdk macosx swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/keyframe_mappoint_check_errcheck" 2> >(grep -v "$FILTER" >&2)
rm -rf "$OUT/errcheck_src"
echo "built $OUT/keyframe_mappoint_oracle, keyframe_mappoint_check, keyframe_mappoint_check_errcheck"

if [ "${3:-}" = "run" ]; then
  rm -rf "$OUT/work"; mkdir -p "$OUT/work"
  "$OUT/keyframe_mappoint_oracle" "$OUT/work" "${4:-16}" "$TUMVI_YAML" "$VOC" > "$OUT/work/oracle_log.txt" 2>&1 || { cat "$OUT/work/oracle_log.txt"; exit 1; }
  tail -1 "$OUT/work/oracle_log.txt"
  set +e
  "$OUT/keyframe_mappoint_check" "$OUT/work" "$VOC" "$OUT/keyframe_mappoint_check_errcheck"
  rc=$?
  set -e
  rm -f "$OUT/work"/frame_*.bin
  exit $rc
fi
