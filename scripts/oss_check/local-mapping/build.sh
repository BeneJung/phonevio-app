#!/bin/bash
# scripts/oss_check/local-mapping/build.sh
# phonevio: check of the OrbSlamSwift unit "local-mapping" (LocalMapping.swift) against the original
# ORB-SLAM3 C++. See README.md for what is compared and the results.
#
# Builds both sides:
#   <outdir>/oracle    C++ (oracle.cpp) against the C++ ORB-SLAM3 library
#                      ~/.orbslam3-upstream/build/macos/liborbslam3.a, Eigen 3.4.0, Sophus, OpenCV 4.10
#                      (Mac, arm64; clang -O3, the flags of the library build)
#   <outdir>/lm_check  the given OrbSlamSwift folder + main.swift (swiftc -O -wmo, Swift 5 mode;
#                      pure Swift, no ORBSLAM3 xcframework since E19)
#
#   build.sh <OrbSlamSwift folder> <outdir> [run [<case>...]]
#
# With "run" it also runs the checks of each case and compares (README.md):
#   <recording> (code/runs/<rec>, e.g. iphone-lego1, advio-15): replay modes inertial, mono, inertial-init
#   euroc-mh01, euroc-v101 (EuRoC, pinhole stereo, rectified): stereo, stereo-inertial, stereo-inertial-init
#   tumvi-room1 (TUM-VI room1 512, two fisheye cameras): stereo, stereo-inertial, stereo-inertial-init
#   tum-fr1desk, tum-fr3office (TUM RGB-D): rgbd
#   stop: the stop / release / finish handshakes, sequential and threads mode (RunThread), against the
#         threaded C++
# Default: the five iphone-* recordings, all dataset cases and stop. The replays are bit for bit; the
# *-init modes compare InitializeIMU's result with tolerances (main.swift compareInit); for the EuRoC
# stereo-inertial-init cases the oracle first runs three one-ulp perturbed C++ replays (LM_PERTURB=1,
# every10, every3) whose spread sets the FullInertialBA tolerances (LM_SENS).
#   <outdir>/oracle replay <voc> <settings.yaml> <data folder> <trajectory> <mode> <cpp.txt> [full pass]
#   <outdir>/lm_check replay <voc> <settings.yaml> <data folder> <trajectory> <mode> <cpp.txt> <swift.txt> [full pass]
#   <outdir>/oracle stop <voc> <settings.yaml> <image.png> <cpp.txt>
#   <outdir>/lm_check stop <voc> <settings.yaml> <image.png> <cpp.txt> <swift.txt> [threads]
# On a replay difference both sides are rerun with the full state of the first differing pass and the
# first differing lines are printed. Pass: "LOCAL-MAPPING REPLAY CHECK PASSED", exit 0.
# oracle also has "run" (the threaded C++ System with a per-frame log, used by e2e.sh).
# The end-to-end part (C++ mono_inertial / oracle run vs the port, statistical) is e2e.sh.
# The folder argument lets the same check run on a sandbox copy or on the app's real folder.
set -euo pipefail
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
RUNS="$HERE/../../../../../code/runs"

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
if [ ! -x "$OUT/oracle" ] || [ "$HERE/oracle.cpp" -nt "$OUT/oracle" ]; then
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
  -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
  "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics \
  -framework ImageIO -lz -o "$OUT/oracle"
fi

# The port is pure Swift since 4 Dec 2026 (OrbCV.swift, OrbSlamSwift/README.md E19). Only a folder that still
# imports ORBSLAM3 (an older snapshot) is linked against the ORBSLAM3 xcframework (macOS slice, dist/ of
# the C++ build folder $W), as scripts/oss_run/build.sh does.
LINK=()
if grep -q "^import ORBSLAM3" "$SWIFTDIR"/*.swift; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"
  LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/lm_check" 2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration" >&2)
echo "built $OUT/oracle and $OUT/lm_check"

if [ "${3:-}" = "run" ]; then
  shift 3
  CASES=("$@")
  [ ${#CASES[@]} -eq 0 ] && CASES=(iphone-lego1 iphone-lego2 iphone-lego3 iphone-pots1 iphone-pots2 \
    euroc-mh01 euroc-v101 tumvi-room1 tum-fr1desk tum-fr3office stop)
  VOC=$HERE/../../../vocabulary/ORBvoc.bin
  DS=$W/datasets; REF=$W/reference; EX=$W/upstream/ORB_SLAM3/Examples
  fail=0
  # one <name> <mode> <yaml> <data folder> <trajectory>   (env LM_ASSOC / LM_SENS passed through)
  one() {
    local D="$OUT/replay/$1-$2"; mkdir -p "$D"
    local A=("$VOC" "$3" "$4" "$5" "$2")
    # The C++ InitializeIMU (FullInertialBA) now and then crashes on the same input (TUM-VI
    # stereo-inertial-init: 1 of 6 runs; the C++ reference runs of TUM-VI stereo crash too): retried.
    local try
    for try in 1 2 3; do
      if "$OUT/oracle" replay "${A[@]}" "$D/cpp.txt" > "$D/oracle.log" 2>&1; then break; fi
      [ $try = 3 ] && { tail -3 "$D/oracle.log"; echo "oracle failed"; exit 1; }
      echo "$1 $2: the C++ oracle crashed (try $try), rerun"
    done
    echo "$1 $2: $(grep "^\[oracle\]" "$D/oracle.log")"
    set +e
    "$OUT/lm_check" replay "${A[@]}" "$D/cpp.txt" "$D/swift.txt" > "$D/swift.log" 2>&1
    local rc=$?
    set -e
    grep "^\[replay\]" "$D/swift.log" | head -20
    if [ $rc -ne 0 ]; then
      fail=1
      local p=$(grep "^\[replay\] first differing pass" "$D/swift.log" | awk '{print $5}')
      if [ -n "$p" ]; then
        "$OUT/oracle" replay "${A[@]}" "$D/cpp_full.txt" "$p" > /dev/null 2>&1
        "$OUT/lm_check" replay "${A[@]}" "$D/cpp_full.txt" "$D/swift_full.txt" "$p" > /dev/null 2>&1 || true
        echo "  first differing lines of pass $p (< C++, > Swift):"
        diff <(grep -v "^P \|^#" "$D/cpp_full.txt" | head -100000) <(grep -v "^P \|^#" "$D/swift_full.txt" | head -100000) | head -12 | cut -c1-400
      fi
    fi
  }
  # stereo <name> <yaml> <data folder> <trajectory> [sens]: the three stereo modes; with sens the
  # one-ulp perturbed C++ runs for the init mode first
  stereo() {
    one "$1" stereo "$2" "$3" "$4"
    one "$1" stereo-inertial "$2" "$3" "$4"
    if [ "${5:-}" = sens ]; then
      local D="$OUT/replay/$1-stereo-inertial-init"; mkdir -p "$D"; local S=()
      for pm in 1 every10 every3; do
        LM_PERTURB=$pm "$OUT/oracle" replay "$VOC" "$2" "$3" "$4" stereo-inertial-init "$D/sens_$pm.txt" > "$D/sens_$pm.log" 2>&1 || true
        S+=("$D/sens_$pm.txt")
      done
      LM_SENS="$(IFS=:; echo "${S[*]}")" one "$1" stereo-inertial-init "$2" "$3" "$4"
    else
      one "$1" stereo-inertial-init "$2" "$3" "$4"
    fi
  }
  for c in "${CASES[@]}"; do
    case "$c" in
      euroc-mh01) stereo "$c" "$EX/Stereo-Inertial/EuRoC.yaml" "$DS/euroc/MH_01_easy" \
                    "$REF/stereo_inertial_euroc/MH_01_easy/run1/f_stereo_inertial_euroc_MH_01_easy.txt" sens ;;
      euroc-v101) stereo "$c" "$EX/Stereo-Inertial/EuRoC.yaml" "$DS/euroc/V1_01_easy" \
                    "$REF/stereo_inertial_euroc/V1_01_easy/run1/f_stereo_inertial_euroc_V1_01_easy.txt" sens ;;
      tumvi-room1) stereo "$c" "$EX/Stereo-Inertial/TUM-VI.yaml" "$DS/tum-vi/dataset-room1_512_16" \
                    "$REF/stereo_inertial_tum_vi/room1_512/run1/f_stereo_inertial_tum_vi_room1_512.txt" ;;
      tum-fr1desk) LM_ASSOC="$EX/RGB-D/associations/fr1_desk.txt" one "$c" rgbd "$EX/RGB-D/TUM1.yaml" \
                    "$DS/tum-rgbd/rgbd_dataset_freiburg1_desk" "$REF/rgbd_tum/fr1_desk/run1/CameraTrajectory.txt" ;;
      tum-fr3office) LM_ASSOC="$EX/RGB-D/associations/fr3_office.txt" one "$c" rgbd "$EX/RGB-D/TUM3.yaml" \
                    "$DS/tum-rgbd/rgbd_dataset_freiburg3_long_office_household" \
                    "$REF/rgbd_tum/fr3_long_office_household/run1/CameraTrajectory.txt" ;;
      stop)
        D="$OUT/stop"; mkdir -p "$D"
        R="$RUNS/iphone-lego1"; IMG="$R/euroc/mav0/cam0/data/$(ls "$R/euroc/mav0/cam0/data" | sed -n 100p)"
        "$OUT/oracle" stop "$VOC" "$R/orbslam3.yaml" "$IMG" "$D/cpp.txt" > "$D/oracle.log" 2>&1 || { tail -3 "$D/oracle.log"; echo "oracle failed"; exit 1; }
        for m in sequential threads; do
          set +e
          "$OUT/lm_check" stop "$VOC" "$R/orbslam3.yaml" "$IMG" "$D/cpp.txt" "$D/swift_$m.txt" $([ $m = threads ] && echo threads) > "$D/swift_$m.log" 2>&1
          rc=$?
          set -e
          grep "^\[stop\]" "$D/swift_$m.log"
          [ $rc -ne 0 ] && fail=1
        done ;;
      *)
        R="$RUNS/$c"
        for mode in inertial mono inertial-init; do
          one "$c" $mode "$R/orbslam3.yaml" "$R/euroc" "$R/f_inertial.txt"
        done ;;
    esac
  done
  if [ $fail -eq 0 ]; then echo "LOCAL-MAPPING REPLAY CHECK PASSED"; else echo "LOCAL-MAPPING REPLAY CHECK FAILED"; exit 1; fi
fi
