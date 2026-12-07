#!/bin/bash
# scripts/oss_check/g2o-types/run.sh
# phonevio: check of the OrbSlamSwift unit "g2o-types" (G2oTypes.swift, OptimizableTypes.swift,
# G2oStandardTypes.swift) against the original ORB-SLAM3 C++.
#
#   build.sh <OrbSlamSwift folder> <outdir>     (once, builds the oracles and the Swift checks)
#   run.sh <outdir> [n_edges [n_ba]]
#
# Runs every comparison (what is compared: the headers of main.swift / oracle.cpp / oracle_ext.cpp
# here and of scripts/stereo_edges_check):
#   free        the double SO3 helpers of G2oTypes.cc and the oplus of every vertex type;
#   rec_<r>     per recording of code/runs (iphone-lego1/2/3, iphone-pots1/2, advio-15, 9559250e9a,
#               76f5cdbb01): its real camera, IMU calibration and IMU measurements; ImuCamPose and
#               VertexPose / VertexPose4DoF, the inertial, prior, visual, Sim3 and 4DoF edges (error,
#               chi2, Jacobians, GetHessian*), ConstraintPoseImu. Bit for bit.
#   stereo_random   stereo_edges_check's cases (n_edges random cases per stereo / two-camera edge type,
#               default 3000, + its border cases; n_ba small problems per kind, default 50), with the
#               Swift side built -wmo: every edge value bit for bit; PO / POI bit for bit after 10
#               iterations; BA6 / BAI within max(1e-10, 10 x the 1-ulp input sensitivity) (the port's
#               Schur complement products are not bit-exact, PORTING.md section 5).
#   stereo_real     the same record types on REAL data (oracle_ext: EuRoC MH_01 / V1_01 rectified
#               Pinhole, TUM-VI room1 two KannalaBrandt8 cameras; real keypoints, octaves, right
#               coordinates, stereo points, Tbc, Trl, bf; poses of the C++ reference runs), the
#               border cases of stereo_edges_check prepended (its branch counters require them), and
#               BA6 / PO / BAI / POI built from the real windows. Same exactness as stereo_random.
#   camf_real   ImuCamPose(Frame) / ImuCamPose(KeyFrame) with one and two cameras built by the Swift
#               Frame / KeyFrame from the real frames' values, Project / ProjectStereo /
#               isDepthPositive for camera 0 and 1, VertexPose oplus with two cameras: bit for bit.
# Ends with "G2O-TYPES CHECK PASSED" (exit 0) or the list of failing checks (exit 1). The case files
# (about 80 MB with the defaults) are deleted after each step.
set -uo pipefail
OUT="$(cd "$1" && pwd)"
NE="${2:-3000}"; NB="${3:-50}"
HERE="$(cd "$(dirname "$0")" && pwd)"
RUNS="$HERE/../../../../../code/runs"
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
    grep "within" "$LOG/$name.swift.log" | sed 's/^/    /'
  else
    echo "$name: FAILED"; grep -v "^Loading\|^	-\|^---\|optional parameter\|identical$" "$LOG/$name.swift.log" | head -40
    failed="$failed $name"
  fi
}
# step <name> <pass line> <command...>: runs the command into $LOG/<name>.log; passes on exit 0 and the line
step() {
  local name="$1" pass="$2"; shift 2
  if "$@" > "$LOG/$name.log" 2>&1 && grep -q "^$pass" "$LOG/$name.log"; then
    echo "$name: $pass"
  else
    echo "$name: FAILED (see $LOG/$name.log)"
    grep "MISMATCH\|OUT OF TOLERANCE\|BEYOND\|NEVER REACHED\|FAIL\|differ" "$LOG/$name.log" | head -20
    failed="$failed $name"
  fi
}

check free free "$OUT/free.txt" -- free "$OUT/free.txt"
for r in $RECS; do
  check "rec_$r" rec "$RUNS/$r" "$OUT/rec_$r.txt" -- rec "$RUNS/$r" "$OUT/rec_$r.txt"
done
rm -f "$OUT"/free.txt "$OUT"/rec_*.txt

# stereo / two-camera types, random and border cases (scripts/stereo_edges_check), Swift built -wmo
if "$OUT/oracle_se" edges "$OUT/se_edges.txt" "$NE" > "$LOG/se_oracle.log" 2>&1 && "$OUT/oracle_se" ba "$OUT/se_ba.txt" "$NB" >> "$LOG/se_oracle.log" 2>&1; then
  step stereo_random "STEREO EDGES CHECK PASSED" "$OUT/check_se" "$OUT/se_edges.txt" "$OUT/se_ba.txt"
  grep "edge records:\|problems:\|BA6 \|BAI " "$LOG/stereo_random.log" | grep -v "identical$" | sed 's/^/    /'
else
  echo "stereo_random: ORACLE FAILED (see $LOG/se_oracle.log)"; failed="$failed stereo_random"
fi
rm -f "$OUT/se_edges.txt" "$OUT/se_ba.txt"

# the same on real data (oracle_ext), with stereo_edges_check's border cases in front
if (cd "$OUT" && "$OUT/oracle_ext" "$OUT" > "$LOG/ext_oracle.log" 2>&1) && "$OUT/oracle_se" edges "$OUT/se_border.txt" 0 >> "$LOG/ext_oracle.log" 2>&1; then
  grep "windows" "$LOG/ext_oracle.log" | sed 's/^/    /'
  cat "$OUT/se_border.txt" "$OUT/real_edges.txt" > "$OUT/real_edges_all.txt"
  echo "    real edge records: $(wc -l < "$OUT/real_edges.txt" | tr -d ' ') (+ $(wc -l < "$OUT/se_border.txt" | tr -d ' ') border records)"
  step stereo_real "STEREO EDGES CHECK PASSED" "$OUT/check_se" "$OUT/real_edges_all.txt" "$OUT/real_ba.txt"
  grep "edge records:\|problems:\|BA6 \|BAI " "$LOG/stereo_real.log" | grep -v "identical$" | sed 's/^/    /'
  step camf_real "RESULT: ALL IDENTICAL" "$OUT/check_swift" camf "$OUT/real_camf.txt"
  grep "CAMF records" "$LOG/camf_real.log" | sed 's/^/    /'
else
  echo "stereo_real: ORACLE FAILED (see $LOG/ext_oracle.log)"; failed="$failed stereo_real camf_real"
fi
rm -f "$OUT"/real_edges.txt "$OUT"/real_edges_all.txt "$OUT"/se_border.txt "$OUT"/real_ba.txt "$OUT"/real_camf.txt

if [ -z "$failed" ]; then echo "G2O-TYPES CHECK PASSED"; exit 0; fi
echo "FAILED:$failed"; exit 1
