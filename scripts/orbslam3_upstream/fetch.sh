#!/bin/bash
# Downloads what the build needs into the work folder (default ~/.orbslam3-upstream, a path
# without spaces): ORB-SLAM3 at the pinned commit, Eigen 3.4.0 and the OpenCV 4.10.0 sources.
#   scripts/orbslam3_upstream/fetch.sh
# Env: ORBSLAM3_UPSTREAM_WORK (work folder). An existing <work>/upstream (also a symlink to an
# unchanged checkout elsewhere) is used as it is; nothing in it is written.
set -euo pipefail
WORK=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}
mkdir -p "$WORK/upstream" && cd "$WORK/upstream"
# Upstream master, unchanged since 2022 (v1.0 plus later commits).
COMMIT=4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4
[ -d ORB_SLAM3 ] || { git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git && (cd ORB_SLAM3 && git checkout -q $COMMIT); }
HEAD=$(cd ORB_SLAM3 && git rev-parse HEAD)
[ "$HEAD" = "$COMMIT" ] || { echo "ORB_SLAM3 is at $HEAD, not $COMMIT"; exit 1; }
[ -z "$(cd ORB_SLAM3 && GIT_OPTIONAL_LOCKS=0 git status --porcelain --untracked-files=no)" ] || { echo "ORB_SLAM3 checkout has local changes"; exit 1; }
[ -d eigen-3.4.0 ] || curl -sL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz | tar xz
[ -e eigen3 ] || ln -s eigen-3.4.0 eigen3   # g2o includes <eigen3/Eigen/...>
[ -d opencv-4.10.0 ] || [ -f "$WORK/build/macos/opencv/lib/libopencv_core.a" ] \
  || curl -sL https://github.com/opencv/opencv/archive/refs/tags/4.10.0.tar.gz | tar xz
[ -f ORB_SLAM3/Vocabulary/ORBvoc.txt ] || (cd ORB_SLAM3/Vocabulary && tar -xf ORBvoc.txt.tar.gz)
echo "sources in $WORK/upstream (ORB_SLAM3 at $COMMIT, unchanged)"
