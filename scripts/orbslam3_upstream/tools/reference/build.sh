#!/bin/bash
# build.sh
# Builds ORB-SLAM3's own example programs (the copies in this folder) for the Mac, headless,
# against the plain upstream Mac library in the work folder (default ~/.orbslam3-upstream, env
# ORBSLAM3_UPSTREAM_WORK; built by ../../build_all.sh, which this script does not rebuild).
# Programs go to <work>/reference/bin/.
#
#   scripts/orbslam3_upstream/tools/reference/build.sh [program ...]     default: all nine
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
W="${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}"
SRC=$W/src/ORB_SLAM3
CV=$W/build/macos/opencv
OUT=$W/reference/bin
mkdir -p "$OUT"

PROGRAMS=("$@")
[ ${#PROGRAMS[@]} -eq 0 ] && PROGRAMS=(mono_euroc mono_inertial_euroc stereo_euroc stereo_inertial_euroc
    mono_tum_vi mono_inertial_tum_vi stereo_tum_vi stereo_inertial_tum_vi rgbd_tum)

build() {
    xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
        -I"$HERE" -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
        -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
        "$HERE/$1.cc" $W/build/macos/liborbslam3.a \
        $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_calib3d.a $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a \
        $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) \
        -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz \
        -o "$OUT/$1" && echo "built $OUT/$1"
}

# ORBSLAM3_JOBS: programs compiled at once (default 2).
JOBS=${ORBSLAM3_JOBS:-2}
export HERE W SRC CV OUT
export -f build
printf '%s\n' "${PROGRAMS[@]}" | xargs -P "$JOBS" -I{} bash -c 'build "{}"'
