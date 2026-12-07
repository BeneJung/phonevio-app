#!/bin/bash
# scripts/oss_check/camera-imu/run.sh
# phonevio: check of the OrbSlamSwift unit "camera-imu" against the original ORB-SLAM3 C++.
#
#   build.sh <OrbSlamSwift folder> <outdir>     (once, builds oracle and check_swift)
#   run.sh <outdir> [frames.txt]
#
# Runs every comparison; each one is bit for bit (see main.swift / oracle.cpp):
#   camera    Pinhole (all functions) and cv::undistortPoints on real ORB keypoints of the first frames
#             of frames.txt (default: ../reference/frames.txt, 16 frames of code/runs) and seeded points;
#   imu       IMU preintegration with the real IMU of every recording in code/runs (iphone-lego1/2/3,
#             iphone-pots1/2, advio-15, 9559250e9a, 76f5cdbb01), the free IMU functions;
#   filestorage  the port of OpenCV's YAML reader on the documents of settings/filestorage_cases.txt
#             (number forms, strings, comments, tags, collections, matrices, and documents OpenCV rejects);
#   settings  ORB_SLAM3::Settings of every recording's orbslam3.yaml (sensor 0 and 3) and of the
#             synthetic files in settings/ (distortion with k3, resize, Rectified, optional entries).
# Ends with "ALL CHECKS IDENTICAL" (exit 0) or the list of failing checks (exit 1).
set -uo pipefail
OUT="$(cd "$1" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../../../../.." && pwd)"   # the folder that holds app/ and code/
FRAMES="${2:-$HERE/../reference/frames.txt}"
RUNS="$PROJ/code/runs"
RECS="iphone-lego1 iphone-lego2 iphone-lego3 iphone-pots1 iphone-pots2 advio-15 9559250e9a 76f5cdbb01"
LOG="$OUT/logs"; mkdir -p "$LOG"
failed=""

check() {  # check <name> <oracle args...> -- <swift args...>
  local name="$1"; shift
  local oargs=() sargs=()
  while [ "$1" != "--" ]; do oargs+=("$1"); shift; done; shift
  sargs=("$@")
  if ! "$OUT/oracle" "${oargs[@]}" > "$LOG/$name.oracle.log" 2>&1; then
    echo "$name: ORACLE FAILED (see $LOG/$name.oracle.log)"; failed="$failed $name"; return
  fi
  if "$OUT/check_swift" "${sargs[@]}" > "$LOG/$name.swift.log" 2>&1; then
    echo "$name: $(grep '^RESULT' "$LOG/$name.swift.log")"
  else
    echo "$name: FAILED"; grep -v "^Loading\|^	-\|^---\|optional parameter" "$LOG/$name.swift.log" | head -40
    failed="$failed $name"
  fi
}

# absolute paths for the oracle (lines that are not absolute are relative to $PROJ)
while IFS= read -r line || [ -n "$line" ]; do
  [ -z "$line" ] && continue
  case "$line" in /*) echo "$line" ;; *) echo "$PROJ/$line" ;; esac
done < "$FRAMES" > "$OUT/frames.abs.txt"
check camera camera "$OUT/frames.abs.txt" "$OUT/camera.txt" -- camera "$OUT/camera.txt"
mkdir -p "$OUT/fsdocs"
check filestorage filestorage "$HERE/settings/filestorage_cases.txt" "$OUT/fsdocs" "$OUT/filestorage.txt" -- \
  filestorage "$OUT/filestorage.txt"
for r in $RECS; do
  check "imu_$r" imu "$RUNS/$r" "$OUT/imu_$r.txt" -- imu "$RUNS/$r" "$OUT/imu_$r.txt"
  for s in 0 3; do
    check "settings_${r}_$s" settings "$RUNS/$r/orbslam3.yaml" $s "$OUT/settings_${r}_$s.txt" -- \
      settings "$RUNS/$r/orbslam3.yaml" $s "$OUT/settings_${r}_$s.txt"
  done
done
for y in "$HERE"/settings/*.yaml; do
  b=$(basename "$y" .yaml)
  for s in 0 3; do
    check "settings_${b}_$s" settings "$y" $s "$OUT/settings_${b}_$s.txt" -- settings "$y" $s "$OUT/settings_${b}_$s.txt"
  done
done

if [ -z "$failed" ]; then echo "ALL CHECKS IDENTICAL"; exit 0; fi
echo "FAILED:$failed"; exit 1
