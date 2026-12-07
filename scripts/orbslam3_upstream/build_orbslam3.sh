#!/bin/bash
# Compiles ORB-SLAM3 with DBoW2, g2o and the C interface (api/) into one static library for the
# Mac (arm64), with the compiler of Xcode directly (no CMake).
#   scripts/orbslam3_upstream/build_orbslam3.sh
# Needs: prepare_sources.py and build_opencv.sh run before.
# Result: <work>/build/macos/liborbslam3.a (objects in <work>/build/macos/obj)
# Env: ORBSLAM3_UPSTREAM_WORK (work folder), ORBSLAM3_JOBS (compilers at once, default 4).
set -euo pipefail
WORK=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}
SRC=$WORK/src/ORB_SLAM3
OBJ=$WORK/build/macos/obj
LIB=$WORK/build/macos/liborbslam3.a
mkdir -p "$OBJ"
CXX="$(xcrun --sdk macosx --find clang++)"
FLAGS="-isysroot $(xcrun --sdk macosx --show-sdk-path) -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w -fvisibility-inlines-hidden"
INC="-I$WORK/src/shims -I$WORK/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$WORK/upstream/eigen-3.4.0 -I$WORK/upstream -I$WORK/build/macos/opencv/include/opencv4"
export CXX FLAGS INC OBJ WORK
compile() {
  f="$1"
  o="$OBJ/$(echo "${f#$WORK/src/}" | tr '/' '_').o"
  d="${o%.o}.d"
  # Only what changed is compiled again: the source, or a header it includes (the compiler lists
  # them in the .d file; an object without one, or with a listed header gone, is compiled again).
  if [ ! -f "$o" ] || [ ! -f "$d" ] || [ "$f" -nt "$o" ] \
     || ! newer=$(find $(sed -e 's/^[^:]*://' -e 's/\\$//' "$d") -newer "$o" -print -quit 2>/dev/null) \
     || [ -n "$newer" ]; then
    "$CXX" $FLAGS $INC -MMD -MF "$d" -c "$f" -o "$o" || { echo "FAILED $f"; exit 255; }
  fi
}
export -f compile
{
  ls "$SRC"/src/*.cc "$SRC"/src/*.cpp "$SRC"/src/CameraModels/*.cpp
  ls "$SRC"/Thirdparty/DBoW2/DBoW2/*.cpp "$SRC"/Thirdparty/DBoW2/DUtils/*.cpp
  ls "$SRC"/Thirdparty/g2o/g2o/core/*.cpp "$SRC"/Thirdparty/g2o/g2o/stuff/*.cpp "$SRC"/Thirdparty/g2o/g2o/types/*.cpp
  ls "$WORK"/src/api/*.cpp
} | xargs -P "${ORBSLAM3_JOBS:-4}" -I{} bash -c 'compile "{}"'
rm -f "$LIB"
xcrun --sdk macosx libtool -static -o "$LIB" "$OBJ"/*.o 2>/dev/null
echo "$LIB: $(du -h "$LIB" | cut -f1)"
