#!/bin/bash
# Builds orbcv_check: StrayScanner/OrbSlamSwift/OrbCV.swift against the orbcv_* functions of the
# ORBSLAM3 C module (OpenCV 4.10): dist/ORBSLAM3.xcframework of the C++ build folder
# (scripts/oss_check/PORTLIB.md).
#   scripts/orbcv_check/build.sh <output file> [<folder with the OrbSlamSwift sources>]
#       for the Mac, compiled together with the port (default StrayScanner/OrbSlamSwift; any stable
#       copy of it will do) so that name clashes show up. OpenCV there has the Carotene HAL.
#   scripts/orbcv_check/build.sh --sim <output file>
#       for the iOS simulator, whose OpenCV is built like the phone's (no Carotene); run it with
#       xcrun simctl spawn booted <output file> --list <file with png paths>
# The check of concurrent calls (thread_check.swift, thread sanitizer, no OpenCV) is built by hand;
# see the header of that file.
# The file(s) live in StrayScanner/OrbSlamSwift: a file the OrbSlamSwift folder already has is not added
# a second time, so the tool runs against the app's folder (or a snapshot of it) as it is, and still
# against older snapshots that lacked them.
set -euo pipefail
SIM=0
if [ "${1:-}" = "--sim" ]; then SIM=1; shift; fi
OUT="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"
cd "$(dirname "$0")/../.."
XCF="${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/dist/ORBSLAM3.xcframework"
if [ $SIM = 1 ]; then
  SLICE="$XCF/ios-arm64-simulator"
  swiftc -O -target arm64-apple-ios17.0-simulator -sdk "$(xcrun --sdk iphonesimulator --show-sdk-path)" \
    -I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++ -framework Accelerate \
    StrayScanner/OrbSlamSwift/OrbCV.swift scripts/orbcv_check/main.swift -o "$OUT"
else
  PORT="${2:-StrayScanner/OrbSlamSwift}"
  SLICE="$XCF/macos-arm64"
  EXTRA=()
  [ -f "$PORT/OrbCV.swift" ] || EXTRA+=(StrayScanner/OrbSlamSwift/OrbCV.swift)
  swiftc -O -I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++ -framework Accelerate \
    "$PORT"/*.swift ${EXTRA[@]+"${EXTRA[@]}"} scripts/orbcv_check/main.swift -o "$OUT"
fi
chmod +x "$OUT"
