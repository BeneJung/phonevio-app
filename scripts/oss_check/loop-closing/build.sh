#!/bin/bash
# scripts/oss_check/loop-closing/build.sh  (phonevio, OrbSlamSwift verification, unit "loop-closing")
#
# Builds the two programs of the loop-closing check (LoopClosing.swift against the ORIGINAL
# LoopClosing of the C++ ORB-SLAM3 Mac library ~/.orbslam3-upstream/build/macos/liborbslam3.a):
#   <outdir>/lc_oracle  C++ oracle (oracle.cpp): runs ORB-SLAM3 on a recording, dumps the atlas, makes the
#                       test cases and runs each on the ORIGINAL loop closer (see its header)
#   <outdir>/lc_check   Swift check (main.swift + every .swift file of the given OrbSlamSwift folder):
#                       rebuilds the atlas with OrbSlamSwift, replays every case, compares (see its header)
#
#   build.sh <OrbSlamSwift folder> <outdir> [--schur] [--run [spec...]]
#
# --schur (diagnosis): also builds <outdir>/lc_check_schur from a copy of the port whose G2oOptimizer.swift
#   has ../optimizer/schur_eigen_order.patch applied (the Schur complement products in Eigen's order, the one
#   known cause of BA rounding differences, see the optimizer README). With --run, a spec whose check fails is
#   checked again with it and its verdict printed. Diagnosis only: the spec's status stays failed.
#   A port that already has the Schur products in Eigen's order (schurCoeff in G2oOptimizer.swift, the app's
#   port since f97d136) needs no diagnosis build: --schur then says so and builds nothing more.
#
# --run: runs the oracle and the check on real data. spec is one of
#   <rec>:<mono|inertial>[:<nframes>[:nolc]]   our recordings, code/runs/<rec>/euroc with code/runs/<rec>/orbslam3.yaml
#                                              (nframes 0 = all frames)
#   fr3 | fr3-split                            TUM RGB-D fr3/long_office_household, RGB-D, nolc (the recording's
#                                              loop is detected in the replay: fixed-scale Sim3Solver / OptimizeSim3 /
#                                              essential graph); -split: System::ChangeDataset between frames 1000
#                                              and 1300 (second session, E8), its merge with the first map is replayed
#   room1 | room1-split                        TUM-VI room1_512_16, monocular (KannalaBrandt8, CLAHE), nolc;
#                                              -split as above between frames 1200 and 1500
#   (datasets under ~/.orbslam3-upstream/datasets, settings / associations / timestamps from the ORB-SLAM3 Examples)
# nolc = the run keeps the loop closer inactive and the case "seqall" replays the whole keyframe queue, so the
# real loops / merges are detected and corrected in the replay; without nolc the loop closer is active during
# the run and the cases are seq / floop / cloop / merge, see oracle.cpp.
# Every oracle run also writes fn.bin (per-function tests of Sim3Solver and Optimizer::OptimizeSim3, fixed and
# free scale, on keyframe pairs of the dump). Further cases (see the oracle header): seqall_loaded (atlas with
# more than one map: the session emulated as loaded, Atlas PreSave + PostLoad in place, then the newest map's
# queue replayed; E8), *_gbarun (a global BA marked as running when the loop / merge comes: the abort and
# relaunch branches), *_ulp1 (the loop / merge Sim3 moved by one ulp: the C++'s own sensitivity, used for a BA
# case beyond 1e-4, PORTING.md optimizer-inertial rule). lc_check replays every case once more with the
# threads on (E9: mapper thread, GBA threads), and seqall once more with registerTimes (E10).
# Default: fr3 fr3-split room1 room1-split advio-15:mono:0:nolc advio-15:inertial:0:nolc
# iphone-pots1:mono:0:nolc iphone-pots2:inertial:0:nolc 76f5cdbb01:mono:0:nolc advio-15:mono:0.
# The oracle runs in "fast" mode for our recordings (not paced) and paced for the public data; the tracking
# is threaded and not deterministic, so every run makes another map and other cases; each must pass. Work
# folders: <outdir>/w_<spec with : replaced by _>. Pass: exit 0 and "LOOP-CLOSING CHECK PASSED" for every
# spec. A full default run takes about 1.5 hours.
# Afterwards the check alone:  <outdir>/lc_check <ORBvoc.bin> <settings.yaml> <work folder> [-v] [-case <k>]
#   [-times] [-nothreads]          (README.md: what is compared, pass criteria, results)
# Never rebuilds the ORB-SLAM3 libraries; only reads them. Pure Swift: the port is compiled from source
# (swiftc -O -wmo, Swift 5 mode), no ORB-SLAM3 library is linked into lc_check.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [--schur] [--run [spec...]]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
shift 2
HERE="$(cd "$(dirname "$0")" && pwd)"
SCHUR=0
if [ "${1:-}" = "--schur" ]; then SCHUR=1; shift; fi
if [ $SCHUR = 1 ] && grep -q "func schurCoeff" "$SWIFTDIR/G2oOptimizer.swift"; then
  echo "--schur: the port already computes the Schur products in Eigen's order (schurCoeff); no lc_check_schur"; SCHUR=0
fi

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -isysroot "$(xcrun --sdk macosx --show-sdk-path)" -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 \
  -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w -fvisibility-inlines-hidden \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 \
  -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz \
  -o "$OUT/lc_oracle"

bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/lc_check" 2>&1 | grep -v "warning:" | grep -E "error" -A3 || true
[ -x "$OUT/lc_check" ] || { echo "Swift build failed"; exit 1; }
echo "built $OUT/lc_oracle and $OUT/lc_check"
if [ $SCHUR = 1 ]; then
  rm -rf "$OUT/schur_src"; mkdir -p "$OUT/schur_src"; cp "$SWIFTDIR"/*.swift "$OUT/schur_src/"
  patch -s "$OUT/schur_src/G2oOptimizer.swift" < "$HERE/../optimizer/schur_eigen_order.patch"
  bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$OUT/schur_src" swiftc -O -wmo -swift-version 5 -framework Accelerate \
    "$HERE/main.swift" -o "$OUT/lc_check_schur" 2>&1 | grep -v "warning:" | grep -E "error" -A3 || true
  rm -rf "$OUT/schur_src"
  [ -x "$OUT/lc_check_schur" ] || { echo "Swift build (Schur patch) failed"; exit 1; }
  echo "built $OUT/lc_check_schur (diagnosis: G2oOptimizer.swift with Eigen's Schur order)"
fi

if [ "${1:-}" = "--run" ]; then
  shift
  RUNS="$HERE/../../../../../code/runs"
  VOC=$HERE/../../../vocabulary/ORBvoc.bin
  EX=$W/upstream/ORB_SLAM3/Examples
  FR3=$W/datasets/tum-rgbd/rgbd_dataset_freiburg3_long_office_household
  R1=$W/datasets/tum-vi/dataset-room1_512_16
  if [ $# -gt 0 ]; then SPECS=("$@"); else
    SPECS=(fr3 fr3-split room1 room1-split advio-15:mono:0:nolc advio-15:inertial:0:nolc iphone-pots1:mono:0:nolc
           iphone-pots2:inertial:0:nolc 76f5cdbb01:mono:0:nolc advio-15:mono:0)
  fi
  status=0
  for spec in "${SPECS[@]}"; do
    WD="$OUT/w_${spec//:/_}"
    rm -rf "$WD"; mkdir -p "$WD"
    case "$spec" in
      fr3|fr3-split)
        YAML=$EX/RGB-D/TUM3.yaml; DATA=$FR3
        ARGS=(rgbd nolc "assoc=$EX/RGB-D/associations/fr3_office.txt")
        [ "$spec" = fr3-split ] && ARGS+=(split=1000:1300) ;;
      room1|room1-split)
        YAML=$EX/Monocular/TUM-VI.yaml; DATA=$R1
        ARGS=(mono nolc clahe "ts=$EX/Monocular/TUM_TimeStamps/dataset-room1_512.txt")
        [ "$spec" = room1-split ] && ARGS+=(split=1200:1500) ;;
      *)
        IFS=: read -r rec mode nf flag <<< "$spec"; nf=${nf:-0}
        YAML=$RUNS/$rec/orbslam3.yaml; DATA=$RUNS/$rec/euroc
        ARGS=(fast); [ "$mode" = mono ] && ARGS+=(mono); [ -n "${flag:-}" ] && ARGS+=("$flag") ;;
    esac
    NF=0; case "$spec" in fr3*|room1*) ;; *) NF=$nf ;; esac
    echo "=== $spec"
    if ! "$OUT/lc_oracle" "$VOC" "$YAML" "$DATA" "$NF" "$WD" "${ARGS[@]}" > "$WD/oracle.log" 2>&1; then
      echo "oracle failed, see $WD/oracle.log"; status=1; continue
    fi
    grep "^oracle:\|^---- case\|Loop detected\|Merge detected" "$WD/oracle.log" || true
    failed=0
    if ! "$OUT/lc_check" "$VOC" "$YAML" "$WD" > "$WD/check.log" 2>&1; then status=1; failed=1; fi
    grep -v "^\s*$" "$WD/check.log" | grep "^CASE\|^ \|^FN\|^LOOP-CLOSING\|^ERROR\|^FAIL" || true
    if [ $failed = 1 ] && [ $SCHUR = 1 ]; then
      "$OUT/lc_check_schur" "$VOC" "$YAML" "$WD" -nothreads > "$WD/check_schur.log" 2>&1 || true
      echo "  diagnosis, the same check with G2oOptimizer.swift in Eigen's Schur order (lc_check_schur, $WD/check_schur.log):"
      grep "^CASE [0-9]* [a-z_0-9]*:\|^LOOP-CLOSING" "$WD/check_schur.log" | sed 's/^/    /' || true
    fi
  done
  exit $status
fi
