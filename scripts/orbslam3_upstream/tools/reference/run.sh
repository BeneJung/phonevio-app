#!/bin/bash
# run.sh
# One run of an ORB-SLAM3 example program (built by build.sh) on one dataset sequence, with
# upstream's settings and timestamp files, in its own folder
# <work>/reference/<mode>/<seq>/run<i>/ (trajectory files, log.txt, time.txt); work folder
# default ~/.orbslam3-upstream (env ORBSLAM3_UPSTREAM_WORK). Datasets: <work>/datasets/.
#
#   tools/reference/run.sh <mode> <seq> <i>
#   mode: mono_euroc mono_inertial_euroc stereo_euroc stereo_inertial_euroc
#         mono_tum_vi mono_inertial_tum_vi stereo_tum_vi stereo_inertial_tum_vi rgbd_tum
#   seq:  MH_01_easy V1_01_easy (EuRoC), room1_512 (TUM-VI),
#         fr1_desk fr3_long_office_household (TUM RGB-D)
#   REF_TIMEOUT=<s>: stop the program after that many seconds (exit 124 in time.txt; upstream can stall in
#   relocalisation, MLPnPsolver::iterate)
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
# upstream's Stereo/TUM-VI.yaml with the camera keys the v1.0 settings reader needs (header there)
TUMVI_STEREO_YAML="$HERE/../../../oss_check/reference/settings/Stereo_TUM-VI.yaml"
MODE=$1; SEQ=$2; I=$3
W="${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}"
BIN=$W/reference/bin
VOC=$W/dist/ORBvoc.bin
EX=$W/upstream/ORB_SLAM3/Examples
DS=$W/datasets
DIR=$W/reference/$MODE/$SEQ/run$I
mkdir -p "$DIR"; cd "$DIR"; rm -f f_* kf_* CameraTrajectory.txt KeyFrameTrajectory.txt log.txt time.txt

case $SEQ in
    MH_01_easy) TS=MH01; D=$DS/euroc/MH_01_easy ;;
    V1_01_easy) TS=V101; D=$DS/euroc/V1_01_easy ;;
    room1_512)  TS=dataset-room1_512; D=$DS/tum-vi/dataset-room1_512_16 ;;
    fr1_desk)   ASSOC=fr1_desk; YAML=TUM1; D=$DS/tum-rgbd/rgbd_dataset_freiburg1_desk ;;
    fr3_long_office_household) ASSOC=fr3_office; YAML=TUM3; D=$DS/tum-rgbd/rgbd_dataset_freiburg3_long_office_household ;;
    *) echo "unknown sequence $SEQ"; exit 1 ;;
esac
NAME=${MODE}_${SEQ}

case $MODE in
    mono_euroc)            CMD=("$BIN/$MODE" "$VOC" "$EX/Monocular/EuRoC.yaml" "$D" "$EX/Monocular/EuRoC_TimeStamps/$TS.txt" "$NAME") ;;
    mono_inertial_euroc)   CMD=("$BIN/$MODE" "$VOC" "$EX/Monocular-Inertial/EuRoC.yaml" "$D" "$EX/Monocular-Inertial/EuRoC_TimeStamps/$TS.txt" "$NAME") ;;
    stereo_euroc)          CMD=("$BIN/$MODE" "$VOC" "$EX/Stereo/EuRoC.yaml" "$D" "$EX/Stereo/EuRoC_TimeStamps/$TS.txt" "$NAME") ;;
    stereo_inertial_euroc) CMD=("$BIN/$MODE" "$VOC" "$EX/Stereo-Inertial/EuRoC.yaml" "$D" "$EX/Stereo-Inertial/EuRoC_TimeStamps/$TS.txt" "$NAME") ;;
    mono_tum_vi)           CMD=("$BIN/$MODE" "$VOC" "$EX/Monocular/TUM-VI.yaml" "$D/mav0/cam0/data" "$EX/Monocular/TUM_TimeStamps/$TS.txt" "$NAME") ;;
    mono_inertial_tum_vi)  CMD=("$BIN/$MODE" "$VOC" "$EX/Monocular-Inertial/TUM-VI.yaml" "$D/mav0/cam0/data" "$EX/Monocular-Inertial/TUM_TimeStamps/$TS.txt" "$EX/Monocular-Inertial/TUM_IMU/$TS.txt" "$NAME") ;;
    stereo_tum_vi)         CMD=("$BIN/$MODE" "$VOC" "$TUMVI_STEREO_YAML" "$D/mav0/cam0/data" "$D/mav0/cam1/data" "$EX/Stereo/TUM_TimeStamps/$TS.txt" "$NAME") ;;
    stereo_inertial_tum_vi) CMD=("$BIN/$MODE" "$VOC" "$EX/Stereo-Inertial/TUM-VI.yaml" "$D/mav0/cam0/data" "$D/mav0/cam1/data" "$EX/Stereo-Inertial/TUM_TimeStamps/$TS.txt" "$EX/Stereo-Inertial/TUM_IMU/$TS.txt" "$NAME") ;;
    rgbd_tum)              CMD=("$BIN/$MODE" "$VOC" "$EX/RGB-D/$YAML.yaml" "$D" "$EX/RGB-D/associations/$ASSOC.txt") ;;
    *) echo "unknown mode $MODE"; exit 1 ;;
esac

printf "%q " "${CMD[@]}" > command.txt  # quoted: paths may hold spaces
START=$(python3 -c 'import time; print(time.time())')
set +e
${REF_TIMEOUT:+timeout $REF_TIMEOUT} "${CMD[@]}" > log.txt 2>&1
STATUS=$?
set -e
END=$(python3 -c 'import time; print(time.time())')
python3 -c "print('exit=%d wall_s=%.1f' % ($STATUS, $END - $START))" > time.txt
cat time.txt
