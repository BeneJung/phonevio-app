#!/bin/bash
# scripts/oss_check/regression/regression.sh  (phonevio, OrbSlamSwift verification)
#
#   regression.sh <OrbSlamSwift folder> <out folder> [quick]
#
# Builds the runner scripts/oss_run from the given port folder, runs the 16 cases of our 8 recordings
# (code/runs: advio-15, iphone-lego1..3, iphone-pots1..2, 9559250e9a, 76f5cdbb01; mono-inertial "mi" and
# mono), two at a time, and compares f_x.txt and kf_x.txt byte for byte with baseline/<recording>_<mode>.
# A file that exists on one side only counts as a difference (9559250e9a mi writes no f_x / kf_x: its last
# map is empty when the trajectory is saved).
# Prints "REGRESSION: IDENTICAL (16 runs)" or the differing files and "REGRESSION: <n> FILES DIFFER" (exit 1).
# quick: only the 4 short cases (76f5cdbb01 and iphone-pots1, both modes), about 1 minute.
# The full run takes about 15 minutes (advio-15 mono alone about 10).
#
# VOC=<ORBvoc.bin> overrides the app's vocabulary/ORBvoc.bin (scripts/make_vocabulary).
# BASELINE=<folder> compares with another baseline of the same layout.
# The port is deterministic (README.md "How it runs"), so any difference is a change of results.
set -uo pipefail
if [ $# -lt 2 ]; then echo "usage: regression.sh <OrbSlamSwift folder> <out folder> [quick]"; exit 2; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
PORT="$(cd "$1" && pwd)"
mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
RUNS="$(cd "$HERE/../../../../.." && pwd)/code/runs"
VOC="${VOC:-$HERE/../../../vocabulary/ORBvoc.bin}"
BASE="${BASELINE:-$HERE/baseline}"
[ -f "$VOC" ] || { echo "no vocabulary at $VOC (run scripts/make_vocabulary/build.sh)"; exit 2; }
[ -d "$RUNS" ] || { echo "no recordings at $RUNS"; exit 2; }

bash "$HERE/../../oss_run/build.sh" "$OUT/oss_run" "$PORT" || { echo "REGRESSION: BUILD FAILED"; exit 1; }

RECS="advio-15 iphone-lego1 iphone-lego2 iphone-lego3 iphone-pots1 iphone-pots2 9559250e9a 76f5cdbb01"
[ "${3:-}" = quick ] && RECS="76f5cdbb01 iphone-pots1"
one() {  # one <recording> <mi|mono>
  local w="$OUT/runs/$1_$2"; rm -rf "$w"; mkdir -p "$w"
  ( cd "$w" && "$OUT/oss_run" "$VOC" "$RUNS/$1/orbslam3.yaml" "$RUNS/$1/euroc" x $([ "$2" = mono ] && echo mono) > log.txt 2>&1
    echo "$1 $2 exit $?" > done.txt )
}
export -f one; export OUT RUNS VOC
for r in $RECS; do for m in mi mono; do echo "$r $m"; done; done | xargs -P 2 -n 2 bash -c 'one "$0" "$1"'

d=0; n=0
for r in $RECS; do for m in mi mono; do
  n=$((n+1)); c="${r}_$m"
  grep -q "exit 0" "$OUT/runs/$c/done.txt" 2>/dev/null || { echo "FAILED RUN $c (see $OUT/runs/$c/log.txt)"; d=$((d+1)); }
  for f in f_x.txt kf_x.txt; do
    if [ -f "$BASE/$c/$f" ] || [ -f "$OUT/runs/$c/$f" ]; then
      cmp -s "$BASE/$c/$f" "$OUT/runs/$c/$f" || { echo "DIFF $c $f"; d=$((d+1)); }
    fi
  done
done; done
if [ $d = 0 ]; then echo "REGRESSION: IDENTICAL ($n runs)"; else echo "REGRESSION: $d FILES DIFFER"; exit 1; fi
