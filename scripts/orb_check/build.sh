#!/bin/bash
# Builds orb_check for the Mac. Its C++ side is the ORBextractor of the C++ ORB-SLAM3 build, through the
# C module ORBSLAM3 (dist/ORBSLAM3.xcframework of the C++ build folder; scripts/oss_check/PORTLIB.md).
#   scripts/orb_check/build.sh <output file>
set -euo pipefail
cd "$(dirname "$0")/../.."
SLICE="${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/dist/ORBSLAM3.xcframework/macos-arm64"
swiftc -O -I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++ -framework Accelerate \
  StrayScanner/OrbSlamSwift/*.swift scripts/orb_check/main.swift -o "$1"
chmod +x "$1"
