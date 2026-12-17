#!/bin/bash
# scripts/oss_check/system/exact/run.sh <OrbSlamSwift folder> <outdir> <case> <maxframes> [dumpframes]
# phonevio (OrbSlamSwift check, end-to-end stage of the extensions workflow, 5 Dec 2026): builds oracle.cpp (the
# ORIGINAL C++, once) and main.swift + the port, runs both on the first <maxframes> frames of <case> (a case name of
# scripts/oss_check/system/e2e/run.sh, e.g. stereo_euroc.V1_01_easy, rgbd_tum.fr1_desk, stereo_tum_vi.room1_512) on the
# --sync schedule (C++: --sync with OSS_BUMP=1; port: OSS_MAPPER_LATENCY=0), with map dumps after the frames in
# <dumpframes> (comma list, default none), and compares frames.txt line by line (compare.py).
# Outputs: <outdir>/<case>_<maxframes>/{cpp,swift}/. The C++ side is skipped when its key.txt matches (oracle shasum,
# case, maxframes, dumpframes): the C++ never changes.
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; SWIFTDIR="$(cd "$1" && pwd)"; mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
c=$3; mf=$4; df=${5:--1}
W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; V=$HERE/../../../../vocabulary/ORBvoc.bin; U=$W/upstream/ORB_SLAM3/Examples; D=$W/datasets
REFSET="$HERE/../../reference/settings"
if [ ! -x "$OUT/oracle" ] || [ "$HERE/oracle.cpp" -nt "$OUT/oracle" ]; then
  SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
  xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
    -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
    -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a \
    $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_calib3d.a $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a \
    $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) \
    -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz -o "$OUT/oracle" || exit 1
fi
bash "${OSS_PORTSWIFTC:-$HERE/../../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate "$HERE/../../../oss_run/DatasetReaders.swift" \
  "$HERE/main.swift" -o "$OUT/sysrun_exact" 2>&1 | grep -E "error" ; [ -x "$OUT/sysrun_exact" ] || exit 1
MH=$D/euroc/MH_01_easy; V1=$D/euroc/V1_01_easy; R1=$D/tum-vi/dataset-room1_512_16; RS=dataset-room1_512.txt
F1=$D/tum-rgbd/rgbd_dataset_freiburg1_desk; F3=$D/tum-rgbd/rgbd_dataset_freiburg3_long_office_household
case $c in   # settings root sensor dataset extra-args
  stereo_euroc.MH_01_easy) a=("$U/Stereo/EuRoC.yaml" $MH stereo euroc --times $U/Stereo/EuRoC_TimeStamps/MH01.txt) ;;
  stereo_euroc.V1_01_easy) a=("$U/Stereo/EuRoC.yaml" $V1 stereo euroc --times $U/Stereo/EuRoC_TimeStamps/V101.txt) ;;
  stereo_inertial_euroc.MH_01_easy) a=("$U/Stereo-Inertial/EuRoC.yaml" $MH stereo_inertial euroc --times $U/Stereo-Inertial/EuRoC_TimeStamps/MH01.txt) ;;
  stereo_inertial_euroc.V1_01_easy) a=("$U/Stereo-Inertial/EuRoC.yaml" $V1 stereo_inertial euroc --times $U/Stereo-Inertial/EuRoC_TimeStamps/V101.txt) ;;
  stereo_tum_vi.room1_512) a=("$REFSET/Stereo_TUM-VI.yaml" $R1 stereo tumvi --times $U/Stereo/TUM_TimeStamps/$RS) ;;
  stereo_inertial_tum_vi.room1_512) a=("$U/Stereo-Inertial/TUM-VI.yaml" $R1 stereo_inertial tumvi --times $U/Stereo-Inertial/TUM_TimeStamps/$RS --imu $U/Stereo-Inertial/TUM_IMU/$RS) ;;
  rgbd_tum.fr1_desk) a=("$U/RGB-D/TUM1.yaml" $F1 rgbd tumrgbd --assoc $U/RGB-D/associations/fr1_desk.txt) ;;
  rgbd_tum.fr3_long_office_household) a=("$U/RGB-D/TUM3.yaml" $F3 rgbd tumrgbd --assoc $U/RGB-D/associations/fr3_office.txt) ;;
  *) echo "unknown case $c"; exit 2 ;;
esac
O="$OUT/${c}_$mf"; mkdir -p "$O/cpp" "$O/swift"
key="oracle $(shasum "$HERE/oracle.cpp" | cut -c1-12) $c $mf $df"
if [ -f "$O/cpp/key.txt" ] && [ "$(head -1 "$O/cpp/key.txt")" = "$key" ]; then echo "C++ cached"; else
  ( cd "$O/cpp"; OSS_BUMP=1 OSS_DUMP_AT=$df timeout 1800 "$OUT/oracle" "$V" "${a[0]}" ${a[2]} ${a[3]} "${a[1]}" . "${a[@]:4}" --sync --max-frames $mf > log.txt 2>&1; echo "exit $?" > done.txt; printf '%s\n%s\n' "$key" "$(date)" > key.txt ) &
fi
( cd "$O/swift"; OSS_DUMP_AT=$df OSS_MAPPER_LATENCY=0 timeout 1800 "$OUT/sysrun_exact" "$V" "${a[0]}" "${a[1]}" . --sensor ${a[2]} --dataset ${a[3]} "${a[@]:4}" --max-frames $mf > log.txt 2>&1; echo "exit $?" > done.txt ) &
wait
echo "C++ $(cat "$O/cpp/done.txt"), Swift $(cat "$O/swift/done.txt")"
/opt/homebrew/bin/python3 "$HERE/compare.py" "$O/cpp/frames.txt" "$O/swift/frames.txt"
