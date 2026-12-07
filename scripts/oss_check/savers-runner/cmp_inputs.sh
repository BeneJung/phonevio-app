#!/bin/bash
# cmp_inputs.sh <outdir of build.sh>  (phonevio, OrbSlamSwift verification, unit "savers-runner")
# The inputs of every dataset mode of scripts/oss_run: oss_run (OSS_RUN_DUMP_INPUTS: what each Track* call would
# receive, no tracking) against inputs_oracle (C++: the examples' reader code, cv::imread, cv::createCLAHE,
# cv::cvtColor), compared with cmp, every frame. Public datasets in ~/.orbslam3-upstream/datasets, plus three
# folders made here (nothing of them is on disk):
#   <outdir>/kitti   KITTI layout: image_0 / image_1 = the first 3 frames of EuRoC MH_01 cam0 / cam1, times.txt
#                    in KITTI's own format (0.000000e+00 1.036400e-01 2.072800e-01, the first times of sequence 00)
#   <outdir>/rgbdi   rgbd_inertial in the runner's EuRoC layout (E4; no example in ORB-SLAM3 reads such a folder,
#                    the oracle follows the runner's convention: depth0/data/<same name>): the first 12 colour and
#                    depth pictures of TUM fr1_desk renamed to their times in ns, a synthetic 200 Hz IMU file
#   <outdir>/TUM1_bgr.yaml  Monocular/TUM1.yaml with Camera.RGB: 0 (every upstream file has 1: the BGR2GRAY
#                    branch of Tracking::GrabImage* is otherwise never run)
# C++ outputs: <outdir>/<case>.cpp.txt is reused when present; with OSS_ORACLE_CACHE=<folder> they are also taken
# from / put into that folder (the oracle never changes: keyed by inputs_oracle.cpp's shasum in <folder>/key.txt).
O=${1:?usage: cmp_inputs.sh <outdir of build.sh>}; O="$(cd "$O" && pwd)"
EX=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/upstream/ORB_SLAM3/Examples; DS=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/datasets
HERE="$(cd "$(dirname "$0")" && pwd)"
CACHE=${OSS_ORACLE_CACHE:-}
if [ -n "$CACHE" ]; then
  mkdir -p "$CACHE"
  SHA=$(shasum "$HERE/inputs_oracle.cpp" | cut -d' ' -f1)
  if ! grep -q "$SHA" "$CACHE/key.txt" 2>/dev/null; then echo "cache $CACHE: other inputs_oracle.cpp, not used"; CACHE=""; fi
fi

# ---- synthetic folders
if [ ! -f "$O/kitti/times.txt" ]; then
  mkdir -p "$O/kitti/image_0" "$O/kitti/image_1"
  i=0
  for n in $(grep -v '^#' $DS/euroc/MH_01_easy/mav0/cam0/data.csv | head -3 | cut -d, -f1); do
    f=$(printf "%06d" $i); cp $DS/euroc/MH_01_easy/mav0/cam0/data/$n.png "$O/kitti/image_0/$f.png"; cp $DS/euroc/MH_01_easy/mav0/cam1/data/$n.png "$O/kitti/image_1/$f.png"; i=$((i+1))
  done
  printf "0.000000e+00\n1.036400e-01\n2.072800e-01\n" > "$O/kitti/times.txt"
fi
if [ ! -f "$O/rgbdi/timestamps.txt" ]; then
  R=$DS/tum-rgbd/rgbd_dataset_freiburg1_desk; mkdir -p "$O/rgbdi/mav0/cam0/data" "$O/rgbdi/mav0/depth0/data" "$O/rgbdi/mav0/imu0"
  head -12 $EX/RGB-D/associations/fr1_desk.txt | while read t a td d; do
    ns=$(echo "$t" | tr -d .)000; cp "$R/$a" "$O/rgbdi/mav0/cam0/data/$ns.png"; cp "$R/$d" "$O/rgbdi/mav0/depth0/data/$ns.png"; echo $ns
  done > "$O/rgbdi/timestamps.txt"
  t0=$(head -1 "$O/rgbdi/timestamps.txt"); t1=$(tail -1 "$O/rgbdi/timestamps.txt")
  # times in integer ns without floating point (19 digits do not fit a double): seconds and nanoseconds apart
  awk -v t0=$t0 -v t1=$t1 'BEGIN { print "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]";
    S = substr(t0, 1, 10) + 0; N = substr(t0, 11) + 0; end = (substr(t1, 1, 10) - S) * 1000000000 + substr(t1, 11) + 20000000;
    for (k = 0; -23000000 + 5000000 * k <= end; k++) { off = N - 23000000 + 5000000 * k + (k % 7) * 131; s = S;
      while (off < 0) { off += 1000000000; s-- } while (off >= 1000000000) { off -= 1000000000; s++ }
      x = k * 0.37;
      printf "%d%09d,%.18g,%.17g,%.9f,%.16f,%.12g,%.15f\n", s, off, sin(x) * 0.1, cos(x) * 0.05, -0.013 * k, 9.81 + sin(x), -0.4 + 1e-3 * k, cos(3 * x) - 2.4 }}' \
    > "$O/rgbdi/mav0/imu0/data.csv"
fi
sed 's/^Camera.RGB: 1/Camera.RGB: 0/' $EX/Monocular/TUM1.yaml > "$O/TUM1_bgr.yaml"

fail=0
run() { # name sensor dataset folder settings times imu assoc max [depth]
  local n=$1 sensor=$2 ds=$3 folder=$4 set=$5 times=$6 imu=$7 assoc=$8 max=$9 depth=${10:-}
  local targs=(); [ "$times" != "-" ] && targs+=(--times "$times"); [ "$imu" != "-" ] && targs+=(--imu "$imu"); [ "$assoc" != "-" ] && targs+=(--assoc "$assoc")
  [ -n "$depth" ] && targs+=(--depth "$depth")
  OSS_RUN_DUMP_INPUTS=$O/$n.swift.txt timeout 600 $O/oss_run x "$set" "$folder" $n --sensor $sensor --dataset $ds --max-frames $max "${targs[@]}" > /dev/null || { echo "$n: swift failed"; fail=1; return; }
  [ ! -s $O/$n.cpp.txt ] && [ -n "$CACHE" ] && [ -s "$CACHE/$n.cpp.txt" ] && cp "$CACHE/$n.cpp.txt" $O/$n.cpp.txt
  if [ ! -s $O/$n.cpp.txt ]; then
    timeout 600 $O/inputs_oracle $sensor $ds "$folder" "$set" "$times" "$imu" "$assoc" $max $depth > $O/$n.cpp.txt || { echo "$n: oracle failed"; rm -f $O/$n.cpp.txt; fail=1; return; }
    [ -n "$CACHE" ] && cp $O/$n.cpp.txt "$CACHE/$n.cpp.txt"
  fi
  if cmp -s $O/$n.swift.txt $O/$n.cpp.txt; then echo "$n: IDENTICAL ($(wc -l < $O/$n.cpp.txt | tr -d ' ') frames)"; else echo "$n: DIFFERENT"; diff $O/$n.swift.txt $O/$n.cpp.txt | head -4; fail=1; fi
}
run euroc_stereo_inertial stereo_inertial euroc $DS/euroc/MH_01_easy $EX/Stereo-Inertial/EuRoC.yaml $EX/Stereo-Inertial/EuRoC_TimeStamps/MH01.txt $DS/euroc/MH_01_easy/mav0/imu0/data.csv - 3000
run euroc_mono mono euroc $DS/euroc/V1_01_easy $EX/Monocular/EuRoC.yaml $EX/Monocular/EuRoC_TimeStamps/V101.txt - - 3000
run tumvi_stereo_inertial stereo_inertial tumvi $DS/tum-vi/dataset-room1_512_16 $EX/Stereo-Inertial/TUM-VI.yaml $EX/Stereo-Inertial/TUM_TimeStamps/dataset-room1_512.txt $EX/Stereo-Inertial/TUM_IMU/dataset-room1_512.txt - 3000
run tumvi_mono mono tumvi $DS/tum-vi/dataset-room1_512_16 $EX/Monocular/TUM-VI.yaml $EX/Monocular/TUM_TimeStamps/dataset-room1_512.txt - - 300
run tumrgbd_rgbd rgbd tumrgbd $DS/tum-rgbd/rgbd_dataset_freiburg1_desk $EX/RGB-D/TUM1.yaml - - $EX/RGB-D/associations/fr1_desk.txt 3000
run tumrgbd_rgbd3 rgbd tumrgbd $DS/tum-rgbd/rgbd_dataset_freiburg3_long_office_household $EX/RGB-D/TUM3.yaml - - $EX/RGB-D/associations/fr3_office.txt 700
run tumrgbd_mono mono tumrgbd $DS/tum-rgbd/rgbd_dataset_freiburg1_desk $EX/Monocular/TUM1.yaml - - - 3000
run tumrgbd_mono_bgr mono tumrgbd $DS/tum-rgbd/rgbd_dataset_freiburg1_desk "$O/TUM1_bgr.yaml" - - - 100
run kitti_sci_stereo stereo kitti $O/kitti $EX/Stereo/KITTI00-02.yaml - - - 100
run kitti_sci_mono mono kitti $O/kitti $EX/Monocular/KITTI00-02.yaml - - - 100
run rgbdi_euroc rgbd_inertial euroc $O/rgbdi $EX/RGB-D/TUM1.yaml $O/rgbdi/timestamps.txt $O/rgbdi/mav0/imu0/data.csv - 100 $O/rgbdi/mav0/depth0/data
exit $fail
