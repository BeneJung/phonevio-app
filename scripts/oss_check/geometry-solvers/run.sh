#!/bin/bash
# scripts/oss_check/geometry-solvers/run.sh
# phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "geometry-solvers"
# (TwoViewReconstruction.swift, MLPnPsolver.swift, Sim3Solver.swift).
#
#   run.sh <out dir> [frames.txt]
#
# Runs the two programs that build.sh put into <out dir>:
#   gs_oracle <frames.txt> <out dir>   the ORIGINAL ORB-SLAM3 C++ (TwoViewReconstruction, MLPnPsolver,
#                                      Sim3Solver of liborbslam3.a) on real frames: ORB keypoints and
#                                      SearchForInitialization matches of frame pairs, synthetic map
#                                      points projected onto real keypoints; writes twoview.bin,
#                                      mlpnp.bin, sim3.bin
#   gs_check <out dir>                 the Swift port on the same inputs with the same DUtils::Random
#                                      seeds; compares bit for bit (see main.swift), exit 0 only if
#                                      every comparison passes
# frames.txt lists EuRoC-layout camera images (<run>/euroc/mav0/cam0/data/<t>.png, with
# <run>/orbslam3.yaml), one per line; relative lines are taken relative to the project folder
# "Mini-Project 2026 - Smartphone VIO". Default: ../reference/frames.txt (16 frames of 4
# recordings under code/runs). Paths may contain spaces.
#
# This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the
# GNU General Public License, version 3 or later (ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos,
# Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza).
set -euo pipefail
if [ $# -lt 1 ]; then echo "usage: run.sh <out dir> [frames.txt]"; exit 2; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../../../../.." && pwd)"   # Mini-Project 2026 - Smartphone VIO
OUT="$(cd "$1" && pwd)"
FRAMES="${2:-$HERE/../reference/frames.txt}"
[ -f "$FRAMES" ] || { echo "frames list not found: $FRAMES"; exit 2; }
# absolute paths for the oracle
while IFS= read -r line || [ -n "$line" ]; do
  [ -z "$line" ] && continue
  case "$line" in /*) echo "$line" ;; *) echo "$PROJ/$line" ;; esac
done < "$FRAMES" > "$OUT/frames.abs.txt"
echo "running gs_oracle on $FRAMES"
"$OUT/gs_oracle" "$OUT/frames.abs.txt" "$OUT"
echo "running gs_check"
"$OUT/gs_check" "$OUT"
