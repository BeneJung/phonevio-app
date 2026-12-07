#!/bin/bash
# Builds a C++ oracle program against the C++ ORB-SLAM3 static library (Mac, arm64).
#   build_oracle.sh <source.cpp> <output>
set -euo pipefail
W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; S=$W/src; L=$W/build/macos/opencv/lib
INC="-I$S/shims -I$S/api -I$S/ORB_SLAM3 -I$S/ORB_SLAM3/include -I$S/ORB_SLAM3/include/CameraModels -I$S/ORB_SLAM3/Thirdparty/Sophus -I$W/upstream/eigen-3.4.0 -I$W/build/macos/opencv/include/opencv4"
clang++ -std=c++14 -O2 -DNDEBUG -DCOMPILEDWITHC11 -w $INC "$1" $W/build/macos/liborbslam3.a \
  $L/libopencv_calib3d.a $L/libopencv_features2d.a $L/libopencv_flann.a $L/libopencv_imgproc.a $L/libopencv_core.a \
  $L/opencv4/3rdparty/*.a -lz -framework Accelerate -o "$2"
