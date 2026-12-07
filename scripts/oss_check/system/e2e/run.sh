#!/bin/bash
# scripts/oss_check/system/e2e/run.sh <bin dir> <outdir> <phase> [case filter regex]
# phonevio (OrbSlamSwift check, unit "system", layer-3 verify, 4 Dec 2026): the end-to-end runs of the six sensor
# modes. <bin dir> from build.sh (oss_run, sysrun, sysrun_tsan, oracle). Phases (each run writes <outdir>/<phase>/<case>/<run>/):
#   seq      sequential (the default port, all options off): run "a" = oss_run, run "b" = sysrun with SYS_DRAWERS=1
#            and OSS_OPTIONS=registerTimes; a and b must be byte-identical (determinism over two processes, the driver
#            equals the runner, the drawer readers and the timing statistics change nothing).    15 cases, 30 runs
#   lat0     sysrun with OSS_MAPPER_LATENCY=0 (the schedule of oracle.cpp --sync), for the line-by-line comparison
#   threads  sysrun with OSS_OPTIONS=threads, SYS_PACE=1 (real time, as the examples and the C++ reference runs),
#            SYS_DRAWERS=1 (a viewer thread reading FrameDrawer and MapDrawer every 20 ms; THREADS_DRAWERS=frame reads
#            FrameDrawer only, the default before the layer-4 integration fixed MapDrawer.Snapshot's races, see
#            main.swift), 5 runs per case                                                        15 cases, 75 runs
#   tsan     sysrun_tsan with OSS_OPTIONS=threads, unpaced, SYS_DRAWERS=1, two short excerpts per mode, one of them
#            with a localisation-only interval (SYS_LOCALIZE_AT / SYS_MAPPING_AT)                 12 runs
#   cpp      the C++ oracle --sync, 5 runs, for the case without reference runs (RGB-D-inertial) and for RGB-D fr1_desk
#            (line-by-line comparison with the lat0 run); CPP_CASES (regex) / CPP_RUNS ("1 2 3") choose other cases,
#            e.g. CPP_CASES=mono_euroc.MH_01 for the schedule-matched comparison of a lat0 run; results are cached
#            in ${OSS_CACHE:-~/.cache/oss_check}/system-e2e/<case>/run<i> (key.txt) and copied from there when present
#   loc      localisation-only mode, C++ oracle (--sync) and sysrun (OSS_MAPPER_LATENCY=0) on RGB-D fr1_desk and the
#            synthetic RGB-D-inertial V1_01: no keyframe while localising, mapping resumes after
#   locreset threads mode, unpaced, mono-inertial MH_01 (700 frames), localisation only from frame 100 to 600: with
#            OSS_OPTIONS=threads it must hang (the upstream deadlock of RequestResetActiveMap while the mapper is
#            stopped; 400 s timeout, exit 124)                                                     1 run
# Jobs run JOBS (default 4) at a time with a timeout (600 s excerpts, 1800 s whole sequences, 3600 s TSan).
# The synthetic RGB-D-inertial sequence must exist: rgbdi/render_depth.py <V1_01> <SYNTH> (SYNTH below).
set -u
BIN="$(cd "$1" && pwd)"; mkdir -p "$2"; OUT="$(cd "$2" && pwd)"; PHASE="$3"; FILTER="${4:-.}"
HERE="$(cd "$(dirname "$0")" && pwd)"
JOBS=${JOBS:-4}
U=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/upstream/ORB_SLAM3/Examples; D=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/datasets; V=$HERE/../../../../vocabulary/ORBvoc.bin
T="$HERE/../../reference"
SYNTH=${SYNTH:-${OSS_CACHE:-$HOME/.cache/oss_check}/v101_rgbdi}
CACHE=${CACHE:-${OSS_CACHE:-$HOME/.cache/oss_check}/system-e2e}
MH=$D/euroc/MH_01_easy; V1=$D/euroc/V1_01_easy; R1=$D/tum-vi/dataset-room1_512_16
F1=$D/tum-rgbd/rgbd_dataset_freiburg1_desk; F3=$D/tum-rgbd/rgbd_dataset_freiburg3_long_office_household
RS=dataset-room1_512.txt
# settings files under paths with spaces are copied to <outdir> (the case arguments are split at spaces)
cp "$T/settings/Stereo_TUM-VI.yaml" "$OUT/Stereo_TUM-VI.yaml"; cp "$HERE/../rgbdi/EuRoC_RGBD_inertial.yaml" "$OUT/EuRoC_RGBD_inertial.yaml"

# case <name> <args after the vocabulary: settings root --sensor ... >
case_args() {
  case $1 in
  mono_euroc.MH_01_easy) echo "$U/Monocular/EuRoC.yaml $MH --sensor mono --dataset euroc --times $U/Monocular/EuRoC_TimeStamps/MH01.txt" ;;
  mono_euroc.V1_01_easy) echo "$U/Monocular/EuRoC.yaml $V1 --sensor mono --dataset euroc --times $U/Monocular/EuRoC_TimeStamps/V101.txt" ;;
  mono_inertial_euroc.MH_01_easy) echo "$U/Monocular-Inertial/EuRoC.yaml $MH --sensor mono_inertial --dataset euroc --times $U/Monocular-Inertial/EuRoC_TimeStamps/MH01.txt" ;;
  mono_inertial_euroc.V1_01_easy) echo "$U/Monocular-Inertial/EuRoC.yaml $V1 --sensor mono_inertial --dataset euroc --times $U/Monocular-Inertial/EuRoC_TimeStamps/V101.txt" ;;
  stereo_euroc.MH_01_easy) echo "$U/Stereo/EuRoC.yaml $MH --sensor stereo --dataset euroc --times $U/Stereo/EuRoC_TimeStamps/MH01.txt" ;;
  stereo_euroc.V1_01_easy) echo "$U/Stereo/EuRoC.yaml $V1 --sensor stereo --dataset euroc --times $U/Stereo/EuRoC_TimeStamps/V101.txt" ;;
  stereo_inertial_euroc.MH_01_easy) echo "$U/Stereo-Inertial/EuRoC.yaml $MH --sensor stereo_inertial --dataset euroc --times $U/Stereo-Inertial/EuRoC_TimeStamps/MH01.txt" ;;
  stereo_inertial_euroc.V1_01_easy) echo "$U/Stereo-Inertial/EuRoC.yaml $V1 --sensor stereo_inertial --dataset euroc --times $U/Stereo-Inertial/EuRoC_TimeStamps/V101.txt" ;;
  mono_tum_vi.room1_512) echo "$U/Monocular/TUM-VI.yaml $R1 --sensor mono --dataset tumvi --times $U/Monocular/TUM_TimeStamps/$RS" ;;
  mono_inertial_tum_vi.room1_512) echo "$U/Monocular-Inertial/TUM-VI.yaml $R1 --sensor mono_inertial --dataset tumvi --times $U/Monocular-Inertial/TUM_TimeStamps/$RS --imu $U/Monocular-Inertial/TUM_IMU/$RS" ;;
  stereo_tum_vi.room1_512) echo "$OUT/Stereo_TUM-VI.yaml $R1 --sensor stereo --dataset tumvi --times $U/Stereo/TUM_TimeStamps/$RS" ;;
  stereo_inertial_tum_vi.room1_512) echo "$U/Stereo-Inertial/TUM-VI.yaml $R1 --sensor stereo_inertial --dataset tumvi --times $U/Stereo-Inertial/TUM_TimeStamps/$RS --imu $U/Stereo-Inertial/TUM_IMU/$RS" ;;
  rgbd_tum.fr1_desk) echo "$U/RGB-D/TUM1.yaml $F1 --sensor rgbd --dataset tumrgbd --assoc $U/RGB-D/associations/fr1_desk.txt" ;;
  rgbd_tum.fr3_long_office_household) echo "$U/RGB-D/TUM3.yaml $F3 --sensor rgbd --dataset tumrgbd --assoc $U/RGB-D/associations/fr3_office.txt" ;;
  rgbd_inertial_euroc.V1_01_synth) echo "$OUT/EuRoC_RGBD_inertial.yaml $SYNTH --sensor rgbd_inertial --dataset euroc --times $U/Stereo-Inertial/EuRoC_TimeStamps/V101.txt" ;;
  esac
}
ALL="mono_euroc.MH_01_easy mono_euroc.V1_01_easy mono_inertial_euroc.MH_01_easy mono_inertial_euroc.V1_01_easy
stereo_euroc.MH_01_easy stereo_euroc.V1_01_easy stereo_inertial_euroc.MH_01_easy stereo_inertial_euroc.V1_01_easy
mono_tum_vi.room1_512 mono_inertial_tum_vi.room1_512 stereo_tum_vi.room1_512 stereo_inertial_tum_vi.room1_512
rgbd_tum.fr1_desk rgbd_tum.fr3_long_office_household rgbd_inertial_euroc.V1_01_synth"
CASES=$(for c in $ALL; do echo $c; done | grep -E "$FILTER")

# job <dir> <timeout> <env assignments...> -- <command...>: runs in <dir>, log.txt, exit code and seconds in done.txt
job() {
  local dir=$1 to=$2; shift 2
  local envs=(); while [ "$1" != "--" ]; do envs+=("$1"); shift; done; shift
  mkdir -p "$dir"
  ( cd "$dir" && s=$(date +%s) && env ${envs[@]+"${envs[@]}"} timeout $to "$@" > log.txt 2>&1; e=$?
    echo "exit $e seconds $(( $(date +%s) - s ))" > done.txt; echo "$dir exit $e $(( $(date +%s) - s )) s" )
}
export -f job
LIST="$OUT/$PHASE.jobs"; : > "$LIST"
add() { printf '%q ' "$@" >> "$LIST"; echo >> "$LIST"; }

case $PHASE in
seq)
  for c in $CASES; do
    a=($(case_args $c))
    add job "$OUT/seq/$c/a" 1800 -- "$BIN/oss_run" "$V" "${a[0]}" "${a[1]}" x "${a[@]:2}"
    add job "$OUT/seq/$c/b" 1800 SYS_DRAWERS=1 OSS_OPTIONS=registerTimes -- "$BIN/sysrun" "$V" "${a[0]}" "${a[1]}" . "${a[@]:2}"
  done ;;
lat0)
  for c in $CASES; do
    a=($(case_args $c))
    add job "$OUT/lat0/$c/a" 1800 OSS_MAPPER_LATENCY=0 -- "$BIN/sysrun" "$V" "${a[0]}" "${a[1]}" . "${a[@]:2}"
  done ;;
threads)
  for i in 1 2 3 4 5; do for c in $CASES; do
    a=($(case_args $c))
    add job "$OUT/threads/$c/run$i" 1800 OSS_OPTIONS=threads SYS_PACE=1 SYS_DRAWERS=${THREADS_DRAWERS:-1} -- "$BIN/sysrun" "$V" "${a[0]}" "${a[1]}" . "${a[@]:2}"
  done; done ;;
tsan)
  # two short excerpts per mode (frames), the second sequence / excerpt of a mode with a localisation-only interval
  while read c n loc; do
    echo "$c" | grep -qE "$FILTER" || continue
    a=($(case_args $c))
    e=(OSS_OPTIONS=threads SYS_DRAWERS=1 TSAN_OPTIONS=halt_on_error=0:history_size=4)
    [ "$loc" != - ] && e+=(SYS_LOCALIZE_AT=${loc%:*} SYS_MAPPING_AT=${loc#*:})
    add job "$OUT/tsan/$c.$n" 3600 "${e[@]}" -- "$BIN/sysrun_tsan" "$V" "${a[0]}" "${a[1]}" . "${a[@]:2}" --max-frames $n
  done <<EOF
mono_euroc.MH_01_easy 500 -
mono_tum_vi.room1_512 500 300:420
mono_inertial_euroc.V1_01_easy 700 -
mono_inertial_tum_vi.room1_512 500 350:450
stereo_euroc.V1_01_easy 400 -
stereo_tum_vi.room1_512 400 250:330
stereo_inertial_euroc.MH_01_easy 700 -
stereo_inertial_tum_vi.room1_512 500 350:450
rgbd_tum.fr1_desk 300 -
rgbd_tum.fr3_long_office_household 400 250:330
rgbd_inertial_euroc.V1_01_synth 500 -
rgbd_inertial_euroc.V1_01_synth 700 450:550
EOF
  ;;
cpp)
  for c in $(echo "$CASES" | grep -E "${CPP_CASES:-rgbd_inertial|rgbd_tum.fr1_desk}"); do
    a=($(case_args $c))
    for i in ${CPP_RUNS:-1 2 3 4 5}; do
      key="oracle $(shasum "$HERE/oracle.cpp" | cut -c1-12) --sync $c"
      [ $c = rgbd_inertial_euroc.V1_01_synth ] && key="$key (depth: $(ls "$SYNTH/mav0/depth0/data" | wc -l | tr -d ' ') files, render_depth.py $(shasum "$HERE/../rgbdi/render_depth.py" | cut -c1-12))"
      if [ -f "$CACHE/$c/run$i/key.txt" ] && [ "$(head -1 "$CACHE/$c/run$i/key.txt")" = "$key" ]; then
        mkdir -p "$OUT/cpp/$c/run$i"; cp "$CACHE/$c/run$i/"* "$OUT/cpp/$c/run$i/"; echo "cached $c run$i"; continue
      fi
      sensor=${a[3]}
      add bash -c "mkdir -p '$OUT/cpp/$c/run$i' && job '$OUT/cpp/$c/run$i' 1800 -- '$BIN/oracle' '$V' '${a[0]}' $sensor ${a[5]} '${a[1]}' . ${a[*]:6} --sync && mkdir -p '$CACHE/$c/run$i' && cp '$OUT/cpp/$c/run$i/'{frames.txt,f_x.txt,kf_x.txt,log.txt,done.txt} '$CACHE/$c/run$i/' && printf '%s\n%s\n' '$key' \"\$(date)\" > '$CACHE/$c/run$i/key.txt'"
    done
  done ;;
loc)
  while read c loc; do
    echo "$c@$loc" | grep -qE "$FILTER" || continue
    a=($(case_args $c)); sensor=${a[3]}
    L="$OUT/loc/$c@$loc"
    add job "$L/swift" 1800 OSS_MAPPER_LATENCY=0 SYS_LOCALIZE_AT=${loc%:*} SYS_MAPPING_AT=${loc#*:} -- "$BIN/sysrun" "$V" "${a[0]}" "${a[1]}" . "${a[@]:2}"
    add job "$L/swift_threads" 1800 OSS_OPTIONS=threads SYS_PACE=1 SYS_LOCALIZE_AT=${loc%:*} SYS_MAPPING_AT=${loc#*:} -- "$BIN/sysrun" "$V" "${a[0]}" "${a[1]}" . "${a[@]:2}"
    add job "$L/cpp" 1800 -- "$BIN/oracle" "$V" "${a[0]}" $sensor ${a[5]} "${a[1]}" . "${a[@]:6}" --sync --localize-at ${loc%:*} --mapping-at ${loc#*:}
  done <<EOF
rgbd_tum.fr1_desk 250:400
rgbd_inertial_euroc.V1_01_synth 1200:1600
rgbd_inertial_euroc.V1_01_synth 600:800
EOF
  ;;
locreset)
  a=($(case_args mono_inertial_euroc.MH_01_easy))
  add job "$OUT/locreset/off" 400 OSS_OPTIONS=threads SYS_LOCALIZE_AT=100 SYS_MAPPING_AT=600 -- "$BIN/sysrun" "$V" "${a[0]}" "${a[1]}" . "${a[@]:2}" --max-frames 700
  ;;
*) echo "unknown phase $PHASE"; exit 1 ;;
esac
echo "$(wc -l < "$LIST") jobs, $JOBS at a time"
tr '\n' '\0' < "$LIST" | xargs -0 -n1 -P "$JOBS" bash -c 'eval "$0"'
