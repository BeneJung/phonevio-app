#!/bin/bash
# Check of the unit orbcv-extractor (ORBExtractor.swift, OrbCV.swift; OrbSlamSwift/README.md E19). See README.md.
#   build.sh <OrbSlamSwift folder> <output folder> [run]
# Builds into <output folder>:
#   orb_check                   scripts/orb_check/main.swift + the port (C++ ORBextractor against ORBExtractor.swift)
#   orbcv_check, orbcv_check_sim  scripts/orbcv_check (OrbCV.swift against orbcv_*; Mac = Carotene, simulator = iOS OpenCV)
#   thread_check                scripts/orbcv_check/thread_check.swift + OrbCV.swift, thread sanitizer
# With "run" it then runs every check and ends with "ORBCV-EXTRACTOR CHECK PASSED" (exit 0) or the failures.
# The orbcv_check_sim part needs a booted iOS simulator (else it is reported as SKIPPED). The 16-run
# end-to-end regression is separate (../regression/regression.sh, see README.md).
set -uo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <output folder> [run]"; exit 2; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
APP="$(cd "$HERE/../../.." && pwd)"                  # app/PhoneVIO
PORT="$(cd "$1" && pwd)"
mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
RUN="${3:-}"
SLICE="${ORBSLAM3_UPSTREAM_WORK:-${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}}/dist/ORBSLAM3.xcframework/macos-arm64"
SIMSLICE="$(dirname "$SLICE")/ios-arm64-simulator"
LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++ -framework Accelerate)
DS="${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/datasets"
RECS="$APP/../../code/runs"

build() {  # name, command...
  local name=$1; shift
  if "$@" > "$OUT/build_$name.log" 2>&1; then echo "built $name"; else echo "BUILD FAILED: $name (see $OUT/build_$name.log)"; exit 1; fi
}
build orb_check bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$PORT" swiftc -O -swift-version 5 "${LINK[@]}" "$APP/scripts/orb_check/main.swift" -o "$OUT/orb_check"
build orbcv_check bash "$APP/scripts/orbcv_check/build.sh" "$OUT/orbcv_check" "$PORT"
build orbcv_check_sim swiftc -O -swift-version 5 -target arm64-apple-ios17.0-simulator -sdk "$(xcrun --sdk iphonesimulator --show-sdk-path)" \
  -I "$SIMSLICE/Headers" -L "$SIMSLICE" -lORBSLAM3 -lc++ -framework Accelerate \
  "$PORT/OrbCV.swift" "$APP/scripts/orbcv_check/main.swift" -o "$OUT/orbcv_check_sim"
build thread_check swiftc -O -swift-version 5 -sanitize=thread "$PORT/OrbCV.swift" "$APP/scripts/orbcv_check/thread_check.swift" \
  -o "$OUT/thread_check"
[ "$RUN" = run ] || exit 0

# ---- frame lists (deterministic): 2 frames of each recording (at 1/3 and 2/3), and frames of the datasets.
# A 640 x 480 recording comes first: orb_check also runs the C++ on its first image transposed, and the
# C++ crashes on a transposed 853 x 480 (advio) frame (level 7 is 134 x 238: width / height of the FAST
# area 102 / 206 rounds to nIni = 0 and DistributeOctTree indexes the empty vpIniNodes; the port gives
# no keypoints there, ORBExtractor.swift change 7).
L="$OUT/lists"; rm -rf "$L"; mkdir -p "$L"
pick() {  # folder, count: <count> files evenly spread over the sorted folder
  ls "$1" | grep '\.png$' | sort | awk -v n="$2" -v d="$1" '{a[NR]=$0} END {for (i = 1; i <= n; i++) print d "/" a[int(NR * i / (n + 1))]}'
}
for rec in 9559250e9a 76f5cdbb01 iphone-lego1 iphone-lego2 iphone-lego3 iphone-pots1 iphone-pots2 advio-15; do
  pick "$RECS/$rec/euroc/mav0/cam0/data" 2 >> "$L/recordings.txt"
done
{ pick "$DS/euroc/MH_01_easy/mav0/cam0/data" 3; pick "$DS/euroc/MH_01_easy/mav0/cam1/data" 2
  pick "$DS/euroc/V1_01_easy/mav0/cam0/data" 2; pick "$DS/euroc/V1_01_easy/mav0/cam1/data" 1; } > "$L/euroc.txt"
{ pick "$DS/tum-vi/dataset-room1_512_16/mav0/cam0/data" 3; pick "$DS/tum-vi/dataset-room1_512_16/mav0/cam1/data" 3; } > "$L/tumvi.txt"
{ pick "$DS/tum-rgbd/rgbd_dataset_freiburg1_desk/rgb" 3; pick "$DS/tum-rgbd/rgbd_dataset_freiburg3_long_office_household/rgb" 3; } > "$L/rgbd.txt"
# the simulator may not open files in ~/Documents (privacy prompt): copies of the recordings' frames
mkdir -p "$L/rec_copies"; i=0
while IFS= read -r f; do i=$((i+1)); cp "$f" "$L/rec_copies/$i.png"; echo "$L/rec_copies/$i.png"; done < "$L/recordings.txt" > "$L/recordings_copies.txt"
cat "$L/recordings.txt" "$L/euroc.txt" "$L/tumvi.txt" "$L/rgbd.txt" > "$L/all.txt"
cat "$L/recordings_copies.txt" "$L/euroc.txt" "$L/tumvi.txt" "$L/rgbd.txt" > "$L/all_sim.txt"

FAILED=0; SKIPPED=""
check() {  # name, expected last line, command...
  local name=$1 marker=$2; shift 2
  local log="$OUT/run_$name.log"
  "$@" > "$log" 2>&1; local code=$?
  if [ $code = 0 ] && tail -1 "$log" | grep -q "$marker"; then echo "ok    $name: $(tail -1 "$log")"
  else echo "FAIL  $name (exit $code, see $log): $(tail -1 "$log")"; FAILED=$((FAILED+1)); fi
}
orb() { tr '\n' '\0' < "$1" | (shift; xargs -0 "$OUT/orb_check" "$@"); }

# 1. the port is pure Swift (E19): no ORBSLAM3 module, no orbcv_* call (comments may name them)
n_imp=$(grep -l '^[[:space:]]*import ORBSLAM3' "$PORT"/*.swift | wc -l | tr -d ' ')
n_cv=$(grep -h 'orbcv_' "$PORT"/*.swift | grep -v '^[[:space:]]*//' | sed 's|//.*||' | grep -c 'orbcv_' | tr -d ' ')
n_c=$(grep -h 'orbslam3_[a-z_]*(' "$PORT"/*.swift | grep -v '^[[:space:]]*//' | sed 's|//.*||' | grep -c 'orbslam3_[a-z_]*(' | tr -d ' ')
if [ "$n_imp" = 0 ] && [ "$n_cv" = 0 ] && [ "$n_c" = 0 ]; then echo "ok    pure Swift: 0 'import ORBSLAM3', 0 orbcv_* calls, 0 orbslam3_* calls"
else echo "FAIL  pure Swift: $n_imp files import ORBSLAM3, $n_cv orbcv_* calls, $n_c orbslam3_* calls"; FAILED=$((FAILED+1)); fi
# 2. the C++ ORBextractor against ORBExtractor.swift, with the settings of each sensor mode's example yaml
check orb_rec1500 "ALL IDENTICAL" orb "$L/recordings.txt" --features 1500
check orb_rec7500 "ALL IDENTICAL" orb "$L/recordings.txt" --features 7500
check orb_euroc1200 "ALL IDENTICAL" orb "$L/euroc.txt" --features 1200
check orb_euroc5000 "ALL IDENTICAL" orb "$L/euroc.txt" --features 5000
check orb_tumvi_lap "ALL IDENTICAL" orb "$L/tumvi.txt" --features 1000 --lap 0 511
check orb_tumvi_lap100 "ALL IDENTICAL" orb "$L/tumvi.txt" --features 1000 --lap 100 400
check orb_rgbd1000 "ALL IDENTICAL" orb "$L/rgbd.txt" --features 1000
# 3. OrbCV.swift against orbcv_* (Mac: Carotene resize; simulator: the iOS OpenCV)
check orbcv_mac "ALL IDENTICAL" "$OUT/orbcv_check" --list "$L/all.txt"
SIM=$(xcrun simctl list devices booted 2>/dev/null | grep -o '([0-9A-F-]\{36\}) (Booted)' | head -1 | cut -c2-37)
if [ -n "$SIM" ]; then check orbcv_sim "ALL IDENTICAL" xcrun simctl spawn "$SIM" "$OUT/orbcv_check_sim" --list "$L/all_sim.txt"
else SKIPPED="$SKIPPED orbcv_sim(no booted simulator)"; echo "SKIP  orbcv_sim: no booted iOS simulator"; fi
check thread_check_tsan "ALL IDENTICAL" "$OUT/thread_check"
rm -rf "$L/rec_copies"
[ -n "$SKIPPED" ] && echo "skipped:$SKIPPED"
if [ $FAILED = 0 ]; then echo "ORBCV-EXTRACTOR CHECK PASSED"; exit 0; else echo "ORBCV-EXTRACTOR CHECK: $FAILED FAILED"; exit 1; fi
