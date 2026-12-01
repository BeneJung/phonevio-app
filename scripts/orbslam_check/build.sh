#!/bin/bash
# Builds orbslam_check for the Mac. Needs ../../../../orbslam3-ios built (scripts/build_all.sh there).
#   scripts/orbslam_check/build.sh <output file>
set -euo pipefail
cd "$(dirname "$0")/../.."
SLICE="$HOME/.orbslam3-ios/dist/ORBSLAM3.xcframework/macos-arm64"
swiftc -O -I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++ -framework Accelerate \
  StrayScanner/Guidance/LiveTracker.swift StrayScanner/Guidance/RecordingPass.swift StrayScanner/Guidance/OrbSlamPass.swift \
  StrayScanner/Odometry/*.swift scripts/orbslam_check/main.swift -o "$1"
