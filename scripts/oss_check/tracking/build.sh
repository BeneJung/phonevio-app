#!/bin/bash
# scripts/oss_check/tracking/build.sh  (phonevio, OrbSlamSwift verification, unit "tracking")
#
# Builds the programs of the tracking check (Tracking.swift, TrackingStereo.swift, TwoViewReconstruction.swift
# against the original ORB-SLAM3 src/Tracking.cc / TwoViewReconstruction.cc; see README.md):
#   <outdir>/tracking_oracle          C++ oracle, monocular / mono-inertial (oracle.cpp), inert mapper
#   <outdir>/tracking_oracle_upstream the same with the unmodified library (no relocfix, see below)
#   <outdir>/tracking_check           Swift check of the same (main.swift + every .swift file of the folder)
#   <outdir>/tracking_ext_oracle      C++ oracle of the extensions (ext/oracle.cpp): stereo, stereo-inertial,
#                                     two fisheye cameras, RGB-D, RGB-D-inertial, localisation only, full pipeline
#   <outdir>/tracking_ext_check       its Swift check (ext/main.swift + the folder)
#
#   build.sh <OrbSlamSwift folder> <outdir> [--run [tracking_check options] | --run-ext [tracking_ext_check options]
#                                            | --run-euroc | --run-loc]
#
#   --run       the monocular check (as before): see main.swift
#   --run-ext   the extension check, default all 9 cases x 4 modes, 300 frames: "TRACKING EXT CHECK PASSED"
#   --run-euroc the --run check on EuRoC MH_01 (mono, mono+, imu, imu+, 1500 frames; settings without the image
#               resize, see README.md): "EUROC CHECK PASSED"
#   --run-loc   localisation-only mode on the full pipeline: 5 runs of the threaded C++ System and the port's
#               sequential schedule, EuRoC MH_01 mono and stereo and TUM fr3_office RGB-D (1500 frames, localisation
#               mode from frame 750), compared by ext/locstats.py: "LOCSTATS PASSED" per case
# The swift side is built -O -wmo (the app's mode). Never rebuilds the ORB-SLAM3 libraries; only reads them.
# relocfix: every oracle except tracking_oracle_upstream is linked with a copy of src/MLPnPsolver.cpp that carries
# the port's hang guard (OrbSlamSwift/README.md, "Guards"): MLPnPsolver::iterate loops `while(mnIterations<
# mRansacMaxIts || nCurrentIterations<nIterations)`, which past mRansacMaxIts keeps returning refined poses, so
# Relocalization can retry one candidate without end; the copy loops `while(mnIterations<mRansacMaxIts)`. The
# unmodified copy must compile to the library's own object (checked), and the edit is exactly that one line.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [--run ...|--run-ext ...|--run-euroc|--run-loc]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
shift 2
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="${OSS_REPO:-$(cd "$HERE/../../../../.." && pwd)}"   # the Mini-Project folder (app/, code/)

W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
CXX="$(xcrun --sdk macosx --find clang++)"
LIBFLAGS="-isysroot $(xcrun --sdk macosx --show-sdk-path) -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w -fvisibility-inlines-hidden"
INC="-I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4"
LIBS="$W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz"
oracle() { # <source> <output> [extra objects]
  local s="$1" o="$2"; shift 2
  "$CXX" -isysroot "$(xcrun --sdk macosx --show-sdk-path)" -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG \
    -DCOMPILEDWITHC11 -DUNIX -w $INC "$s" "$@" $LIBS -o "$o"
}

RF="$OUT/relocfix"; mkdir -p "$RF"
# A C++ build whose MLPnPsolver.cpp already stops at mRansacMaxIts: then the copy is the source unchanged, and every
# oracle, including tracking_oracle_upstream, runs that loop. Otherwise (upstream) the copy gets the edit.
if grep -q 'while(mnIterations<mRansacMaxIts || nCurrentIterations<nIterations)' "$SRC/src/MLPnPsolver.cpp"; then
sed 's/while(mnIterations<mRansacMaxIts || nCurrentIterations<nIterations)/while(mnIterations<mRansacMaxIts) \/\/ stop at mRansacMaxIts (port guard)/' \
  "$SRC/src/MLPnPsolver.cpp" > "$RF/MLPnPsolver_relocfix.cpp"
[ "$(diff "$SRC/src/MLPnPsolver.cpp" "$RF/MLPnPsolver_relocfix.cpp" | grep -c '^>')" = 1 ] || { echo "relocfix: MLPnPsolver.cpp edit failed"; exit 1; }
elif grep -q 'while(mnIterations<mRansacMaxIts)' "$SRC/src/MLPnPsolver.cpp"; then
  echo "relocfix: the library already stops at mRansacMaxIts; the copy is the source unchanged"
  cp "$SRC/src/MLPnPsolver.cpp" "$RF/MLPnPsolver_relocfix.cpp"
else echo "relocfix: MLPnPsolver.cpp has neither the upstream loop nor the stopped one"; exit 1; fi
# Background jobs: each pid is waited for separately so that a failed compile stops the script.
waitall() { local p; for p in "$@"; do wait "$p" || { echo "build.sh: a compile failed"; exit 1; }; done; }
( "$CXX" $LIBFLAGS $INC -c "$RF/MLPnPsolver_relocfix.cpp" -o "$RF/MLPnPsolver_relocfix.o" & p7=$!
  "$CXX" $LIBFLAGS $INC -c "$SRC/src/MLPnPsolver.cpp" -o "$RF/MLPnPsolver_default.o" & p8=$!
  waitall $p7 $p8 )
if cmp -s "$RF/MLPnPsolver_default.o" "$W/build/macos/obj/ORB_SLAM3_src_MLPnPsolver.cpp.o"; then echo "relocfix: unmodified MLPnPsolver.cpp = the library's object"
else echo "relocfix: MLPnPsolver.cpp does not compile to the library's object (flags changed?)"; exit 1; fi
FIX="$RF/MLPnPsolver_relocfix.o"

oracle "$HERE/oracle.cpp" "$OUT/tracking_oracle" "$FIX" & q1=$!
oracle "$HERE/ext/oracle.cpp" "$OUT/tracking_ext_oracle" "$FIX" & q6=$!
oracle "$HERE/oracle.cpp" "$OUT/tracking_oracle_upstream" & q7=$!
# The port is pure Swift (no ORBSLAM3 xcframework any more).
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate "$HERE/main.swift" -o "$OUT/tracking_check" 2>&1 | grep -v "warning:\|^ *[0-9]* |\|^ *|\|DeprecatedDeclaration\|^$" || true
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate "$HERE/ext/main.swift" -o "$OUT/tracking_ext_check" 2>&1 | grep -v "warning:\|^ *[0-9]* |\|^ *|\|DeprecatedDeclaration\|^$" || true
[ -x "$OUT/tracking_check" ] && [ -x "$OUT/tracking_ext_check" ] || { echo "build.sh: the Swift build failed"; exit 1; }
waitall $q1 $q6 $q7
echo "built $OUT/tracking_oracle, tracking_oracle_upstream, tracking_check, tracking_ext_oracle, tracking_ext_check"

RUNS="$REPO/code/runs"
TUMVI_STEREO_YAML="$HERE/../reference/settings/Stereo_TUM-VI.yaml"
case "${1:-}" in
  --run)
    shift
    exec "$OUT/tracking_check" --oracle "$OUT/tracking_oracle" --work "$OUT/work" --runs "$RUNS" "$@" ;;
  --run-ext)
    shift
    exec "$OUT/tracking_ext_check" --oracle "$OUT/tracking_ext_oracle" --work "$OUT/work_ext" --settings "$HERE/ext/settings" \
         --tumvi-stereo-yaml "$TUMVI_STEREO_YAML" "$@" ;;
  --run-euroc)
    # The check of --run on EuRoC MH_01 (1500 frames): mono / mono+ with Examples/Monocular/EuRoC.yaml, imu / imu+
    # with Examples/Monocular-Inertial/EuRoC.yaml, both without Camera.newWidth / newHeight (System::TrackMonocular
    # would resize the images; the port's System does not, and Tracking gets the image from System). The folders
    # are laid out as code/runs/<rec> (orbslam3.yaml, euroc/timestamps.txt, euroc/mav0); the IMU file gets LF
    # line ends (the EuRoC file has CRLF, which main.swift's reader does not split).
    EX=$W/upstream/ORB_SLAM3/Examples; M=$W/datasets/euroc/MH_01_easy/mav0; E="$OUT/euroc_runs"
    for r in mh01 mh01imu; do
      mkdir -p "$E/$r/euroc/mav0/imu0"
      ln -sfn "$M/cam0" "$E/$r/euroc/mav0/cam0"
      tr -d '\r' < "$M/imu0/data.csv" > "$E/$r/euroc/mav0/imu0/data.csv"
      cp "$EX/Monocular/EuRoC_TimeStamps/MH01.txt" "$E/$r/euroc/timestamps.txt"
    done
    grep -v "^Camera.newWidth\|^Camera.newHeight" "$EX/Monocular/EuRoC.yaml" > "$E/mh01/orbslam3.yaml"
    grep -v "^Camera.newWidth\|^Camera.newHeight" "$EX/Monocular-Inertial/EuRoC.yaml" > "$E/mh01imu/orbslam3.yaml"
    ok=1
    for rm in "mh01 mono" "mh01 mono+" "mh01imu imu" "mh01imu imu+"; do
      set -- $rm
      "$OUT/tracking_check" --oracle "$OUT/tracking_oracle" --work "$OUT/work_euroc" --runs "$E" --rec "$1" --mode "$2" --frames 1500 \
        | grep -v "^\[.*\] init [0-9]" || ok=0
    done
    [ $ok = 1 ] && echo "EUROC CHECK PASSED" || { echo "EUROC CHECK FAILED"; exit 1; } ;;
  --run-loc)
    EX=$W/upstream/ORB_SLAM3/Examples; DS=$W/datasets; F="$OUT/full"; mkdir -p "$F"
    SCORE="$HERE/../reference/score.py"
    "$OUT/tracking_ext_oracle" plan euroc "$DS/euroc/MH_01_easy" "$EX/Monocular/EuRoC_TimeStamps/MH01.txt" - 1500 "$F/plan_mono.txt"
    "$OUT/tracking_ext_oracle" plan euroc "$DS/euroc/MH_01_easy" "$EX/Stereo/EuRoC_TimeStamps/MH01.txt" - 1500 "$F/plan_stereo.txt"
    "$OUT/tracking_ext_oracle" plan tumrgbd "$DS/tum-rgbd/rgbd_dataset_freiburg3_long_office_household" "$EX/RGB-D/associations/fr3_office.txt" - 1500 "$F/plan_rgbd.txt"
    ok=1
    # Examples/Monocular/EuRoC.yaml without Camera.newWidth / newHeight: System::TrackMonocular would resize the
    # images to 600 x 350, the port's System does not resize (unit "system"); both sides get this copy
    grep -v "^Camera.newWidth\|^Camera.newHeight" "$EX/Monocular/EuRoC.yaml" > "$F/EuRoC_mono_noresize.yaml"
    for c in "mono MH_01_easy noresize" "stereo MH_01_easy $EX/Stereo/EuRoC.yaml" "rgbd fr3_long_office_household $EX/RGB-D/TUM3.yaml"; do
      set -- $c
      [ "$3" = noresize ] && set -- "$1" "$2" "$F/EuRoC_mono_noresize.yaml"
      "$OUT/tracking_ext_check" --full "$HERE/../../../vocabulary/ORBvoc.bin" "$3" "$1" "$F/plan_$1.txt" 750 "$F/swift_$1.txt" > "$F/swift_$1.log" 2>&1
      for i in 1 2 3 4 5; do   # one at a time: the C++ is paced in real time, its mapper thread needs the CPU
        "$OUT/tracking_ext_oracle" full "$HERE/../../../vocabulary/ORBvoc.bin" "$3" "$1" "$F/plan_$1.txt" 750 "$F/cpp_$1_$i.txt" > "$F/cpp_$1_$i.log" 2>&1
      done
      echo "== $1 $2"
      python3 "$HERE/ext/locstats.py" "$SCORE" "$2" "$1" 750 "$F/swift_$1.txt" "$F"/cpp_"$1"_?.txt || ok=0
    done
    [ $ok = 1 ] && echo "LOC CHECK PASSED" || { echo "LOC CHECK FAILED"; exit 1; } ;;
  "") ;;
  *) echo "unknown option $1"; exit 1 ;;
esac
