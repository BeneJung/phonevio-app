#!/bin/bash
# scripts/oss_check/system/resize-loc/build.sh  (phonevio, OrbSlamSwift verification, gate of layer 2, 4 Dec 2026)
#
# System.TrackMonocular's image resize (Settings' Camera.newWidth / newHeight) against the ORIGINAL C++ System, and
# its localisation-mode block (E7). See README.md.
#
#   build.sh <OrbSlamSwift folder> <outdir> [run [<n> [<loc frames> <on> <off>]]]
#
# Builds <outdir>/oracle (oracle.cpp, liborbslam3.a) and <outdir>/resize_loc_check (the folder + main.swift, -O -wmo).
# With "run": EuRoC MH_01 with Examples/Monocular/EuRoC.yaml (752 x 480 resized to 600 x 350):
#   1. resize: the first n frames (default 200), keypoints per frame of the C++ (cached in
#      ${OSS_CACHE:-~/.cache/oss_check}/system-resize-loc/MH_01_mono_resize_<n>/) and of the port: "RESIZE IDENTICAL"
#   2. loc: 900 frames, localisation-only from frame 600 to 800, System.Activate/DeactivateLocalizationMode against
#      the same steps by hand: "LOC IDENTICAL" and "LOC BEHAVIOUR OK"
# Pass: "RESIZE-LOC CHECK PASSED". Never rebuilds the ORB-SLAM3 libraries.
set -euo pipefail
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
  -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 \
  -I$W/upstream -I$CV/include/opencv4 "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
  $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_imgproc.a \
  $CV/lib/libopencv_core.a $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation \
  -framework CoreGraphics -framework ImageIO -lz -o "$OUT/oracle" &
OPID=$!
bash "${OSS_PORTSWIFTC:-$HERE/../../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate "$HERE/main.swift" -o "$OUT/resize_loc_check" \
  2>&1 | grep -v "warning:\|^ *[0-9]* |\|^ *|\|DeprecatedDeclaration\|^$" || true
wait $OPID
[ -x "$OUT/resize_loc_check" ] || { echo "the Swift build failed"; exit 1; }
echo "built $OUT/oracle and $OUT/resize_loc_check"
[ "${3:-}" = run ] || exit 0

N="${4:-200}"; LN="${5:-900}"; ON="${6:-600}"; OFF="${7:-800}"
VOC=$HERE/../../../../vocabulary/ORBvoc.bin; EX=$W/upstream/ORB_SLAM3/Examples/Monocular
YAML=$EX/EuRoC.yaml; DATA=$W/datasets/euroc/MH_01_easy/mav0/cam0/data; TS=$EX/EuRoC_TimeStamps/MH01.txt
CACHE=${OSS_CACHE:-$HOME/.cache/oss_check}/system-resize-loc/MH_01_mono_resize_$N
KEY="$(shasum "$HERE/oracle.cpp" | cut -d' ' -f1) oracle $VOC $YAML $DATA $TS $N"
if [ -f "$CACHE/key.txt" ] && [ "$(head -1 "$CACHE/key.txt")" = "$KEY" ]; then
  cp "$CACHE/cpp.txt" "$OUT/cpp.txt"; echo "C++ keypoints from the cache $CACHE"
else
  timeout 600 "$OUT/oracle" "$VOC" "$YAML" "$DATA" "$TS" "$N" "$OUT/cpp.txt" > "$OUT/oracle.log" 2>&1
  if [ -d "$(dirname "$(dirname "$CACHE")")" ]; then
    mkdir -p "$CACHE"; cp "$OUT/cpp.txt" "$CACHE/cpp.txt"; { echo "$KEY"; date; } > "$CACHE/key.txt"
  fi
fi
timeout 600 "$OUT/resize_loc_check" resize "$VOC" "$YAML" "$DATA" "$TS" "$N" "$OUT/swift_resize.txt" > "$OUT/swift_resize.log" 2>&1 &
P1=$!
timeout 900 "$OUT/resize_loc_check" loc "$VOC" "$YAML" "$DATA" "$TS" "$LN" "$ON" "$OFF" system "$OUT/loc_system.txt" > "$OUT/loc_system.log" 2>&1 &
P2=$!
timeout 900 "$OUT/resize_loc_check" loc "$VOC" "$YAML" "$DATA" "$TS" "$LN" "$ON" "$OFF" manual "$OUT/loc_manual.txt" > "$OUT/loc_manual.log" 2>&1 &
P3=$!
wait $P1 $P2 $P3 || { echo "a Swift run failed (logs in $OUT)"; exit 1; }
ok=1
if cmp -s "$OUT/cpp.txt" "$OUT/swift_resize.txt"; then echo "RESIZE IDENTICAL ($N frames, $(head -1 "$OUT/cpp.txt"))"
else echo "RESIZE DIFFERENT:"; diff "$OUT/cpp.txt" "$OUT/swift_resize.txt" | head -6; ok=0; fi
if cmp -s "$OUT/loc_system.txt" "$OUT/loc_manual.txt"; then echo "LOC IDENTICAL ($LN frames, System block = the steps by hand)"
else echo "LOC DIFFERENT:"; diff "$OUT/loc_system.txt" "$OUT/loc_manual.txt" | head -6; ok=0; fi
grep "^loc frames\|^LOC" "$OUT/loc_system.log"
grep -q "LOC BEHAVIOUR OK" "$OUT/loc_system.log" || ok=0
[ $ok = 1 ] && echo "RESIZE-LOC CHECK PASSED" || { echo "RESIZE-LOC CHECK FAILED"; exit 1; }
