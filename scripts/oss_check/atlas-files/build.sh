#!/bin/bash
# scripts/oss_check/atlas-files/build.sh  (phonevio, OrbSlamSwift verification, unit "atlas-files")
#
# Builds the check of AtlasFile.swift / SystemAtlas.swift (E6, E8) and its C++ side (README.md):
#   <outdir>/atlas_check  the given OrbSlamSwift folder + main.swift (swiftc -O -wmo, Swift 5, pure Swift)
#   <outdir>/oracle       oracle.cpp against the C++ ORB-SLAM3 build (~/.orbslam3-upstream/build/macos/liborbslam3.a;
#                         never rebuilt): "checksum" (upstream CalculateCheckSum on this libc++) and "sessions"
#                         (two recordings in one threaded C++ run with ChangeDataset, the seq schedule)
#
#   build.sh <OrbSlamSwift folder> <outdir> [run]
#
# With "run" (about 25 minutes; C++ runs come from the cache when present):
#   1. atlas_check without a recording (MD5, synthetic atlases, damaged files) and the C++ checksum probe;
#   2. the real round trip on code/runs/76f5cdbb01 (mono, several maps);
#   3. iphone-lego1 (session A, mono-inertial) and iphone-lego2 (session B): the round trip, the exact
#      continuation (variants M1, M1k, M2, M2c, H, Hr, F) and the second session's behaviour against the C++;
#   4. the same two recordings monocular (behaviour against the C++), mapper latency 0 (the C++ "seq" schedule).
# C++ runs (3 per mode) are kept in $ORACLE_CACHE/atlas-files/lego1-lego2_<imu|mono>_<mapping|loc>/ (ORACLE_CACHE
# defaults to <outdir>/oracle_cache; key.txt holds the oracle's shasum; rerun only when oracle.cpp changed). The mono-inertial localisation
# runs of the C++ deadlock (README.md); they are stopped after 300 s.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [run]"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../../../../.." && pwd)"     # Mini-Project folder (app/, code/)
W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; SRC=$W/src/ORB_SLAM3; CV=$W/build/macos/opencv
LINK=()
if grep -lq "^import ORBSLAM3" "$SWIFTDIR"/*.swift 2>/dev/null; then
  SLICE="$W/dist/ORBSLAM3.xcframework/macos-arm64"
  LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" xcrun --sdk macosx swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$HERE/main.swift" -o "$OUT/atlas_check" \
  2> >(grep -v "warning:\|^ *[0-9]* |\|^ *|\|^\s*$\|DeprecatedDeclaration\|VariableNeverMutated\|docs.swift.org" >&2)
echo "built $OUT/atlas_check"
if [ ! -x "$OUT/oracle" ] || [ "$HERE/oracle.cpp" -nt "$OUT/oracle" ]; then
  xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -DCOMPILEDWITHC11 -DUNIX -w \
    -I$W/src/shims -I$W/src/api -I$SRC -I$SRC/include -I$SRC/include/CameraModels -I$SRC/Thirdparty/Sophus \
    -I$W/upstream/eigen-3.4.0 -I$W/upstream -I$CV/include/opencv4 \
    "$HERE/oracle.cpp" $W/build/macos/liborbslam3.a $CV/lib/libopencv_calib3d.a \
    $CV/lib/libopencv_features2d.a $CV/lib/libopencv_flann.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
    $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics \
    -framework ImageIO -lz -o "$OUT/oracle"
  echo "built $OUT/oracle"
fi

if [ "${3:-}" = "run" ]; then
  RUNS="$PROJ/code/runs"
  VOC=$HERE/../../../vocabulary/ORBvoc.bin
  CACHE="${ORACLE_CACHE:-$OUT/oracle_cache}/atlas-files"
  SHA=$(shasum "$HERE/oracle.cpp" | cut -d' ' -f1)
  A="$RUNS/iphone-lego1/euroc"; Y="$RUNS/iphone-lego1/orbslam3.yaml"; B="$RUNS/iphone-lego2/euroc"
  rc=0
  echo "== C++ checksum probe (upstream CalculateCheckSum on libc++)"
  "$OUT/oracle" checksum "$VOC"; echo "   /sbin/md5: $(md5 -q "$VOC")"
  # the C++ sessions, 3 runs per mode, cached
  cpp() {   # cpp <sensor imu|mono> <mapping|loc>
    local d="$CACHE/lego1-lego2_$1_$2"
    if [ -f "$d/key.txt" ] && grep -q "$SHA" "$d/key.txt"; then return; fi
    mkdir -p "$d"; rm -f "$d"/run*.txt "$d"/log*.txt
    local args=(); [ "$1" = mono ] && args+=(mono); [ "$2" = loc ] && args+=(loc)
    local t=1800; [ "$1-$2" = imu-loc ] && t=300
    for i in 1 2 3; do
      ( cd "$d" && timeout $t "$OUT/oracle" sessions "$VOC" "$Y" "$A" "$B" ${args[@]+"${args[@]}"} > log$i.txt 2>&1
        grep -a "^SUMMARY" log$i.txt > run$i.txt; grep -a "^S2 " log$i.txt >> run$i.txt ) &
    done
    wait
    printf "oracle.cpp shasum %s\ncommand: oracle sessions ORBvoc.bin iphone-lego1/orbslam3.yaml iphone-lego1/euroc iphone-lego2/euroc %s\ndate: %s\n" \
      "$SHA" "${args[*]:-}" "$(date)" > "$d/key.txt"
  }
  for s in imu mono; do for m in mapping loc; do cpp $s $m; done; done
  mkdir -p "$OUT/cpp_imu" "$OUT/cpp_mono"
  for s in imu mono; do for m in mapping loc; do ln -sfn "$CACHE/lego1-lego2_${s}_$m" "$OUT/cpp_$s/$m"; done; done
  echo "== no recording; 76f5cdbb01 mono round trip"
  "$OUT/atlas_check" --real "$RUNS/76f5cdbb01/euroc" "$RUNS/76f5cdbb01/orbslam3.yaml" --mono 2>/dev/null | grep -v "^Creation of new map" || rc=1
  echo "== iphone-lego1 + iphone-lego2 mono-inertial: round trip, exact continuation, second session"
  "$OUT/atlas_check" --real "$A" "$Y" --session2 "$B" --continue --cpp "$OUT/cpp_imu" 2>/dev/null | grep -v "^Creation of new map" || rc=1
  echo "== iphone-lego1 + iphone-lego2 mono-inertial, mapper latency 0 (the C++ seq schedule): second session"
  AF_LATENCY=0 "$OUT/atlas_check" --real "$A" "$Y" --session2 "$B" --cpp "$OUT/cpp_imu" 2>/dev/null | grep -v "^Creation of new map" | sed -n '/^second session/,$p' || rc=1
  echo "== iphone-lego1 + iphone-lego2 monocular, mapper latency 2 and 0: second session"
  "$OUT/atlas_check" --real "$A" "$Y" --mono --session2 "$B" --cpp "$OUT/cpp_mono" 2>/dev/null | grep -v "^Creation of new map" | sed -n '/^second session/,$p' || rc=1
  AF_LATENCY=0 "$OUT/atlas_check" --real "$A" "$Y" --mono --session2 "$B" --cpp "$OUT/cpp_mono" 2>/dev/null | grep -v "^Creation of new map" | sed -n '/^second session/,$p' || rc=1
  exit $rc
fi
