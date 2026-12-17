#!/bin/bash
# scripts/oss_check/system/run.sh  (phonevio, OrbSlamSwift verification, unit "system")
#
# Runs the end-to-end comparison of the Swift port (oss_run) with the ORIGINAL C++ ORB-SLAM3 runner
# (~/.orbslam3-upstream/build/macos/mono_inertial) on the recordings in code/runs, after build.sh built
# <outdir>/oss_run, <outdir>/system_oracle and <outdir>/system_check.
#
#   run.sh <outdir> [phase ...]
#     phases: inputs  runner input path: system_oracle (the C++ runner's own input code) and
#                     oss_run with OSS_RUN_DUMP_INPUTS write what each TrackMonocular call gets
#             cpp     the C++ runner, CPP_RUNS times per recording and sensor (real-time pacing,
#                     its default mode: PORTING.md section 2), CPP_JOBS at a time
#             swift   oss_run, SWIFT_RUNS times per recording and sensor (determinism), SWIFT_JOBS at a time
#             compare system_check <outdir>  (the verdict; exit code 0 = SYSTEM CHECK PASSED)
#     default: all four in this order.
#   environment: RECS (default: the eight recordings below), MODES (default "inertial mono"),
#                CPP_RUNS (5), SWIFT_RUNS (2), CPP_JOBS (3), SWIFT_JOBS (4),
#                CPP_BIN (default ~/.orbslam3-upstream/build/macos/mono_inertial), VOC (vocabulary/ORBvoc.bin of the app)
#
# Layout: <outdir>/runs/<rec>/<mode>/{cpp1..N,swift1..M}/ with log.txt, f_<name>.txt,
# kf_<name>.txt (and <name>_stats.json for Swift), <outdir>/inputs/<rec>_<mode>.{cpp,swift}.bin.
# A finished run (log.txt ends with the summary line) is not repeated; delete its folder to redo it.
# The C++ runs are timed in real time, so run nothing heavy next to them (the swift phase comes after):
# their mapper latency, and so their keyframe counts, depend on the machine load (on 3 Dec 2026 the runs
# made at load ~20 had 10-25 % more keyframes in mono than those made at load ~300).
# OSS_MAPPER_LATENCY=<n> is passed to oss_run (System.mMapperLatencyFrames, default 2).
# Takes about 10 min (cpp, 5 runs) + 15 min (swift, 2 runs) for all recordings.
set -uo pipefail
if [ $# -lt 1 ]; then echo "usage: run.sh <outdir> [inputs] [cpp] [swift] [compare]"; exit 1; fi
mkdir -p "$1"
OUT="$(cd "$1" && pwd)"
shift
PHASES="${*:-inputs cpp swift compare}"
HERE="$(cd "$(dirname "$0")" && pwd)"
RUNS_DIR="$(cd "$HERE/../../../../../code/runs" && pwd)"
RECS="${RECS:-advio-15 iphone-lego1 iphone-lego2 iphone-lego3 iphone-pots1 iphone-pots2 9559250e9a 76f5cdbb01}"
MODES="${MODES:-inertial mono}"
CPP_RUNS="${CPP_RUNS:-5}"; SWIFT_RUNS="${SWIFT_RUNS:-2}"
CPP_JOBS="${CPP_JOBS:-3}"; SWIFT_JOBS="${SWIFT_JOBS:-4}"
CPP_BIN="${CPP_BIN:-$HOME/.orbslam3-upstream/build/macos/mono_inertial}"
VOC="${VOC:-$HERE/../../../vocabulary/ORBvoc.bin}"
export OUT RUNS_DIR CPP_BIN VOC

# one_run <kind> <rec> <mode> <i>: one runner call in its own folder
one_run() {
  local kind=$1 rec=$2 mode=$3 i=$4
  local dir="$OUT/runs/$rec/$mode/$kind$i"
  if [ -f "$dir/log.txt" ] && grep -q "^frames .* map points" "$dir/log.txt"; then return 0; fi
  rm -rf "$dir"; mkdir -p "$dir"; cd "$dir" || return 1
  local extra=""; [ "$mode" = mono ] && extra=mono
  local bin="$CPP_BIN"; [ "$kind" = swift ] && bin="$OUT/oss_run"
  local t0=$(date +%s)
  "$bin" "$VOC" "$RUNS_DIR/$rec/orbslam3.yaml" "$RUNS_DIR/$rec/euroc" run $extra > log.txt 2>&1
  local rc=$?
  echo "$kind $rec $mode #$i: exit $rc, $(( $(date +%s) - t0 )) s: $(grep '^frames ' log.txt | tail -1)"
}
export -f one_run

for phase in $PHASES; do
  case $phase in
  inputs)
    mkdir -p "$OUT/inputs"
    for rec in $RECS; do for mode in $MODES; do
      extra=""; [ "$mode" = mono ] && extra=mono
      "$OUT/system_oracle" "$RUNS_DIR/$rec/euroc" "$OUT/inputs/${rec}_$mode.cpp.bin" $extra || echo "oracle failed: $rec $mode"
      echo "inputs $rec $mode (C++) written"
    done; done
    ;;
  cpp|swift)
    n=$CPP_RUNS; j=$CPP_JOBS; [ $phase = swift ] && { n=$SWIFT_RUNS; j=$SWIFT_JOBS; }
    for i in $(seq 1 $n); do for rec in $RECS; do for mode in $MODES; do echo "$phase $rec $mode $i"; done; done; done |
      xargs -P "$j" -L 1 bash -c 'one_run "$0" "$1" "$2" "$3"'
    if [ $phase = swift ]; then
      # the runner's input path, from the Swift runner itself (OSS_RUN_DUMP_INPUTS stops before tracking)
      mkdir -p "$OUT/inputs"
      for rec in $RECS; do for mode in $MODES; do
        extra=""; [ "$mode" = mono ] && extra=mono
        (cd "$OUT/inputs" && OSS_RUN_DUMP_INPUTS="$OUT/inputs/${rec}_$mode.swift.bin" \
          "$OUT/oss_run" "$VOC" "$RUNS_DIR/$rec/orbslam3.yaml" "$RUNS_DIR/$rec/euroc" dump $extra > /dev/null 2>&1)
        echo "inputs $rec $mode (Swift) written"
      done; done
    fi
    ;;
  compare)
    RECS="$RECS" MODES="$MODES" "$OUT/system_check" "$OUT" "$RUNS_DIR"
    exit $?
    ;;
  *) echo "unknown phase $phase"; exit 1 ;;
  esac
done
