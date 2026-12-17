#!/bin/bash
# scripts/oss_check/local-mapping/e2e.sh
# phonevio: end-to-end part of the check of the OrbSlamSwift unit "local-mapping" (LocalMapping.swift).
#
# Runs the ORIGINAL C++ (the C++ ORB-SLAM3 build of ~/.orbslam3-upstream) on the same recordings,
# IMU-monocular and monocular:
#   cppseq<i> "oracle run ... seq" (oracle.cpp): the threaded C++ System, but after every frame the
#             runner waits until LocalMapping (and LoopClosing) are idle, i.e. the C++ in the port's
#             sequential execution model (PORTING.md section 2; with its mbBadImu choice, see oracle.cpp
#             BadImuWatch), with a per-frame log of what the
#             tracking thread sees of LocalMapping (IMU initialisation, VIBA 1 / 2, AcceptKeyFrames,
#             queue, mTinit) in recording time; NSEQ runs, default 5. The reference for the port with
#             mapper latency 0.
#   cpp<i>    its runner build/macos/mono_inertial with real-time pacing as in ORB-SLAM3's examples
#             (NCPP runs, default 5), and
#   cppi<i>   "oracle run" paced (the same log; NCPPI runs, default 5): for the ATE spread and for
#             information (the paced mapper is busy on 40-55 % of the frames, so Tracking inserts fewer
#             keyframes than in the sequential model);
# and the Swift port (lm_check run = the oss_run runner with the same per-frame log), NSWIFT times each:
#   swiftseq<i> with System.mMapperLatencyFrames = 0 (mapper right after every frame), and
#   swift<i>    with the System's default mapper latency;
# then compares with "lm_check compare" (see main.swift), swiftseq against cppseq and swift against the
# paced C++ (cpp, cppi):
#   - keyframes (biggest map, as saved) and maps;
#   - IMU initialisation: recording time of IMUINIT / VIBA1 / VIBA2 of the final map;
#   - ATE of kf_ against every C++ run (Sim(3) alignment for mono, SE(3) for IMU-mono), versus the
#     C++ run-to-run ATE;
#   - determinism: two Swift runs must give identical f_ / kf_ files.
#
#   e2e.sh <OrbSlamSwift folder> <outdir> [cpp|cppi|cppseq|swift|compare|all] [recordings...]
#     cpp      only the mono_inertial runs (NCPP per recording and mode; ~recording length each)
#     cppi     only the paced instrumented C++ runs (NCPPI per recording and mode; builds the oracle if needed)
#     cppseq   only the sequential C++ runs (NSEQ per recording and mode, the two modes in parallel)
#     swift    build lm_check from the folder (build.sh) and do the Swift runs (NSWIFT, default 2, of
#              each kind per recording and mode)
#     compare  only the comparison of what is in <outdir>/e2e
#     all      (default) all of them (C++ runs already done, i.e. with a "done" file, are kept)
#   recordings default to: iphone-lego1 iphone-lego2 iphone-lego3 iphone-pots1 iphone-pots2
# Pass: "LOCAL-MAPPING E2E CHECK PASSED", exit 0.
set -uo pipefail
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"
OUT="$(cd "$2" && pwd)"
WHAT="${3:-all}"
shift 3 2>/dev/null || shift $#
HERE="$(cd "$(dirname "$0")" && pwd)"
RUNS="$HERE/../../../../../code/runs"
RECS=("$@")
[ ${#RECS[@]} -eq 0 ] && RECS=(iphone-lego1 iphone-lego2 iphone-lego3 iphone-pots1 iphone-pots2)
W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}
VOC=$HERE/../../../vocabulary/ORBvoc.bin
CPP=$W/build/macos/mono_inertial
NCPP=${NCPP:-5}
NCPPI=${NCPPI:-5}
NSEQ=${NSEQ:-5}
NSWIFT=${NSWIFT:-2}

# Prefixes every line with the wall-clock time in seconds (ORB-SLAM3 ends its lines with endl, which
# flushes, so the time is when the line was written).
stamp() { perl -MTime::HiRes=time -ne 'BEGIN{$|=1} printf "%.4f %s", time, $_'; }

if [ "$WHAT" = cpp ] || [ "$WHAT" = all ]; then
  for rec in "${RECS[@]}"; do
    for mode in inertial mono; do
      for i in $(seq 1 "$NCPP"); do
        d="$OUT/e2e/$rec/$mode/cpp$i"
        if [ -s "$d/done" ]; then continue; fi
        rm -rf "$d"; mkdir -p "$d"
        args=("$VOC" "$RUNS/$rec/orbslam3.yaml" "$RUNS/$rec/euroc" run)
        [ "$mode" = mono ] && args+=(mono)
        ( cd "$d" && perl -MTime::HiRes=time -e 'printf "%.4f START\n", time' > log.txt && \
          "$CPP" "${args[@]}" 2>&1 | stamp >> log.txt )
        echo ok > "$d/done"
        echo "cpp $rec $mode $i: $(grep -a 'frames ' "$d/log.txt" | tail -1 | cut -d' ' -f2-)"
      done
    done
  done
fi

if [ "$WHAT" = cppi ] || [ "$WHAT" = all ]; then
  [ -x "$OUT/oracle" ] || "$HERE/build.sh" "$SWIFTDIR" "$OUT" || exit 1
  for rec in "${RECS[@]}"; do
    for mode in inertial mono; do
      for i in $(seq 1 "$NCPPI"); do
        d="$OUT/e2e/$rec/$mode/cppi$i"
        if [ -s "$d/done" ]; then continue; fi
        rm -rf "$d"; mkdir -p "$d"
        args=(run "$VOC" "$RUNS/$rec/orbslam3.yaml" "$RUNS/$rec/euroc" run)
        [ "$mode" = mono ] && args+=(mono)
        ( cd "$d" && "$OUT/oracle" "${args[@]}" > log.txt 2>&1 )
        echo ok > "$d/done"
        echo "cppi $rec $mode $i: $(grep -a '^frames ' "$d/log.txt" | tail -1) $(grep -a '^\[lm\] \(IMUINIT\|VIBA\)' "$d/log.txt" | tr '\n' ' ')"
      done
    done
  done
fi

if [ "$WHAT" = cppseq ] || [ "$WHAT" = all ]; then
  [ -x "$OUT/oracle" ] || "$HERE/build.sh" "$SWIFTDIR" "$OUT" || exit 1
  for rec in "${RECS[@]}"; do
    for mode in inertial mono; do
      for i in $(seq 1 "$NSEQ"); do
        d="$OUT/e2e/$rec/$mode/cppseq$i"
        if [ -s "$d/done" ]; then continue; fi
        rm -rf "$d"; mkdir -p "$d"
        args=(run "$VOC" "$RUNS/$rec/orbslam3.yaml" "$RUNS/$rec/euroc" run seq)
        [ "$mode" = mono ] && args+=(mono)
        ( cd "$d" && "$OUT/oracle" "${args[@]}" > log.txt 2>&1 )
        echo ok > "$d/done"
        echo "cppseq $rec $mode $i: $(grep -a '^frames ' "$d/log.txt" | tail -1) $(grep -a '^\[lm\] \(IMUINIT\|VIBA\)' "$d/log.txt" | tr '\n' ' ')"
      done &
    done
    wait
  done
fi

if [ "$WHAT" = swift ] || [ "$WHAT" = all ]; then
  "$HERE/build.sh" "$SWIFTDIR" "$OUT" || exit 1
  for rec in "${RECS[@]}"; do
    for mode in inertial mono; do
      for kind in swiftseq swift; do
        for i in $(seq 1 "$NSWIFT"); do
          d="$OUT/e2e/$rec/$mode/$kind$i"
          rm -rf "$d"; mkdir -p "$d"
          args=(run "$VOC" "$RUNS/$rec/orbslam3.yaml" "$RUNS/$rec/euroc" run)
          [ "$mode" = mono ] && args+=(mono)
          [ "$kind" = swiftseq ] && args+=(seq)
          ( cd "$d" && "$OUT/lm_check" "${args[@]}" > log.txt 2>&1 )
          echo "$kind $rec $mode $i: $(grep -a '^frames ' "$d/log.txt" | tail -1)"
        done
      done &
    done
    wait
  done
fi

if [ "$WHAT" = compare ] || [ "$WHAT" = all ]; then
  [ -x "$OUT/lm_check" ] || "$HERE/build.sh" "$SWIFTDIR" "$OUT" || exit 1
  "$OUT/lm_check" compare "$RUNS" "$OUT/e2e" "${RECS[@]}"
fi
