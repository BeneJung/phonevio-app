#!/bin/bash
# scripts/oss_check/frame/build.sh  (phonevio, OrbSlamSwift verification, unit "frame")
#
#   build.sh <OrbSlamSwift folder> <outdir> [run | stereo [framesPerSequence] | all [framesPerSequence]]
#
# Monocular part (first workflow) -- always built:
#   <outdir>/frame_oracle  C++ oracle (oracle.cpp) against the C++ ORB-SLAM3 Mac library
#   <outdir>/frame_check   Swift check (main.swift + every .swift file of the given OrbSlamSwift folder)
#   "run": <outdir>/frame_check --frames ${FRAMES:-../reference/frames.txt} --work <outdir>/work
#   It compares ORB_SLAM3::Frame (monocular constructor, copy, ComputeBoW, grid, GetFeaturesInArea,
#   poses, IMU pose, isInFrustum, ProjectPointDistort) with Frame.swift bit for bit, on the 16 test
#   frames plus frames of every recording, with zero, 5-coefficient, 4-coefficient and k1 = 0
#   distortion, and a featureless image. Exit code 0 = everything identical ("FRAME CHECK PASSED").
#
# Stereo / RGB-D / two-camera part (second workflow, E1-E5; README.md) -- built with "stereo" / "all":
#   <outdir>/stereo_case_oracle   scripts/stereo_check/oracle.cpp: writes the case files (images as
#                                 the C++ System prepares them) and the C++ Frame results
#   <outdir>/frame_stereo_oracle  stereo_oracle.cpp: the frame life A, B(pPrevF = A), copy C, BoW,
#                                 random GetFeaturesInArea / map points / isInFrustum on those cases
#   <outdir>/frame_stereo_check   stereo/main.swift + the folder: the port's real Frame constructors
#   Runs both oracles on framesPerSequence frames of each sequence (default 100; about 1.1 GB of case
#   files in <outdir>/work, deleted at the end), then the check; exit 0 and "FRAME STEREO CHECK
#   PASSED" only if every compared section is bit-identical. OSS_OPTIONS=threads,registerTimes runs
#   the port's constructors with those options (results must stay identical, timing members set).
#
# Never rebuilds the ORB-SLAM3 libraries; only reads them. The port is pure Swift since 4 Dec 2026;
# the xcframework is linked only for an older snapshot that still imports the C module ORBSLAM3.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [run | stereo [n] | all [n]]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
MODE="${3:-}"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
cxx() {  # cxx <source> <output>
  xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
    -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
    -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 "$1" $W/build/macos/liborbslam3.a \
    $CV/lib/libopencv_calib3d.a $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a \
    $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate \
    -framework Foundation -framework CoreGraphics -framework ImageIO -lz -o "$2"
}
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"
  LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
# -O -wmo: the build mode of the app and of oss_run (some float contractions differ without -wmo,
# see the stereoProjJac note in G2oTypes.swift; -wmo since 4 Dec 2026)
swiftbuild() {  # swiftbuild <main.swift> <output>
  bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" xcrun --sdk macosx swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
    "$1" -o "$2" 2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
}

cxx "$HERE/oracle.cpp" "$OUT/frame_oracle"
swiftbuild "$HERE/main.swift" "$OUT/frame_check"
echo "built $OUT/frame_oracle and $OUT/frame_check"

if [ "$MODE" = "run" ] || [ "$MODE" = "all" ]; then
  "$OUT/frame_check" --frames "${FRAMES:-$HERE/../reference/frames.txt}" --work "$OUT/work_mono"
fi

if [ "$MODE" = "stereo" ] || [ "$MODE" = "all" ]; then
  cxx "$HERE/../../stereo_check/oracle.cpp" "$OUT/stereo_case_oracle"
  cxx "$HERE/stereo_oracle.cpp" "$OUT/frame_stereo_oracle"
  swiftbuild "$HERE/stereo/main.swift" "$OUT/frame_stereo_check"
  echo "built $OUT/stereo_case_oracle, $OUT/frame_stereo_oracle and $OUT/frame_stereo_check"
  TUMVI_YAML="$HERE/../reference/settings/Stereo_TUM-VI.yaml"
  rm -rf "$OUT/work"; mkdir -p "$OUT/work"
  "$OUT/stereo_case_oracle" "$OUT/work" "${4:-100}" "$TUMVI_YAML" > "$OUT/work/oracle_log.txt" 2>&1
  tail -1 "$OUT/work/oracle_log.txt"
  "$OUT/frame_stereo_oracle" "$HERE/../../../vocabulary/ORBvoc.bin" "$OUT/work" "$W/upstream/ORB_SLAM3/Examples/RGB-D/TUM1.yaml"
  set +e
  "$OUT/frame_stereo_check" "$OUT/work"
  rc=$?
  set -e
  rm -f "$OUT/work"/case_*.bin "$OUT/work"/ext_*.bin
  exit $rc
fi
