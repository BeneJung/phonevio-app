#!/bin/bash
# dataset_modes.sh <oss_run binary> <outdir> [frames | full]
# phonevio: end-to-end use of the runner's dataset modes (scripts/oss_run, E12) on the public datasets, with
# the Swift port's TrackStereo / TrackRGBD (integration of layer 3, 4 Dec 2026). Runs 4 cases at a time
# (timeout 600 s each for excerpts, 1800 s for whole sequences) and scores each against the 5 C++ reference
# runs on the same time span (scripts/oss_check/system/modes/compare.py; scripts/oss_check/reference/score.py).
#   excerpt (default 600 frames): stereo EuRoC V1_01, stereo TUM-VI room1 (two fisheye cameras), stereo-inertial
#     TUM-VI room1, RGB-D TUM fr3_long_office_household.
#   full: stereo TUM-VI, stereo-inertial TUM-VI, stereo-inertial EuRoC V1_01 (compare with summary.json).
# Keyframe counts of an excerpt are not comparable: the C++ keyframe files are written after the whole run,
# whose later KeyFrameCulling removed many of the early keyframes (whole sequences agree).
set -u
B="$1"; O="$2"; N="${3:-600}"; mkdir -p "$O"
HERE="$(cd "$(dirname "$0")" && pwd)"
CMP="$HERE/../system/modes/compare.py"
T="$HERE/../reference"
U=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/upstream/ORB_SLAM3/Examples; D=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/datasets; V=$HERE/../../../vocabulary/ORBvoc.bin
if [ "$N" = full ]; then LIM=(); TO=1800; else LIM=(--max-frames "$N"); TO=600; fi
one() { n=$1; shift; mkdir -p "$O/$n"; ( cd "$O/$n" && s=$(date +%s) && timeout $TO "$B" "$V" "$@" ${LIM[@]+"${LIM[@]}"} > log.txt 2>&1; echo "$n exit $? $(( $(date +%s) - s )) s" >> "$O/runs.txt" ); }
rm -f "$O/runs.txt"
CASES=()
if [ "$N" != full ]; then
  one stereo_euroc_V1_01_easy $U/Stereo/EuRoC.yaml $D/euroc/V1_01_easy x --sensor stereo --dataset euroc --times $U/Stereo/EuRoC_TimeStamps/V101.txt &
  one rgbd_tum_fr3_long_office_household $U/RGB-D/TUM3.yaml $D/tum-rgbd/rgbd_dataset_freiburg3_long_office_household x --sensor rgbd --dataset tumrgbd --assoc $U/RGB-D/associations/fr3_office.txt &
  CASES+=("stereo_euroc_V1_01_easy stereo_euroc V1_01_easy" "rgbd_tum_fr3_long_office_household rgbd_tum fr3_long_office_household")
else
  one stereo_inertial_euroc_V1_01_easy $U/Stereo-Inertial/EuRoC.yaml $D/euroc/V1_01_easy x --sensor stereo_inertial --dataset euroc --times $U/Stereo-Inertial/EuRoC_TimeStamps/V101.txt &
  CASES+=("stereo_inertial_euroc_V1_01_easy stereo_inertial_euroc V1_01_easy")
fi
one stereo_tum_vi_room1_512 "$T/settings/Stereo_TUM-VI.yaml" $D/tum-vi/dataset-room1_512_16 x --sensor stereo --dataset tumvi --times $U/Stereo/TUM_TimeStamps/dataset-room1_512.txt &
one stereo_inertial_tum_vi_room1_512 $U/Stereo-Inertial/TUM-VI.yaml $D/tum-vi/dataset-room1_512_16 x --sensor stereo_inertial --dataset tumvi --times $U/Stereo-Inertial/TUM_TimeStamps/dataset-room1_512.txt --imu $U/Stereo-Inertial/TUM_IMU/dataset-room1_512.txt &
CASES+=("stereo_tum_vi_room1_512 stereo_tum_vi room1_512" "stereo_inertial_tum_vi_room1_512 stereo_inertial_tum_vi room1_512")
wait
cat "$O/runs.txt"
for c in "${CASES[@]}"; do
  set -- $c
  ln -sf f_x.txt "$O/$1/p_f.txt"; ln -sf kf_x.txt "$O/$1/p_kf.txt"
  echo "== $1: $(grep '^frames' "$O/$1/log.txt")"
  if [ "$N" = full ]; then python3 "$CMP" $2 $3 "$O/$1/p"; else python3 "$CMP" $2 $3 "$O/$1/p" "$N"; fi
done
