#!/bin/bash
# Builds oss_run, the end-to-end runner of the Swift port of ORB-SLAM3 (OrbSlamSwift), for the Mac.
# The port is pure Swift since 4 Dec 2026 (OrbCV.swift, OrbSlamSwift/README.md E19). Only a folder that still
# imports ORBSLAM3 (an older snapshot, which calls the orbcv_* C functions) is linked against the
# ORBSLAM3 xcframework of the C++ build (dist/ of its work folder, PORTLIB.md).
#   scripts/oss_run/build.sh <output file> [<OrbSlamSwift folder>]
# Without the second argument the app's own StrayScanner/OrbSlamSwift is compiled; with it, any
# copy of the folder (a sandbox) is.
set -euo pipefail
if [ $# -lt 1 ]; then echo "usage: build.sh <output file> [<OrbSlamSwift folder>]"; exit 1; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
SWIFTDIR="$(cd "${2:-$HERE/../../StrayScanner/OrbSlamSwift}" && pwd)"
mkdir -p "$(dirname "$1")"
OUT="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"
LINK=()
if grep -q "^import ORBSLAM3" "$SWIFTDIR"/*.swift; then
  SLICE="${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}/dist/ORBSLAM3.xcframework/macos-arm64"
  LINK=(-I "$SLICE/Headers" -L "$SLICE" -lORBSLAM3 -lc++)
fi
# the app's port has no OrbSlamOptions.apply(_:): add the check-only shim
SHIM=()
grep -q "func apply(_" "$SWIFTDIR/OrbSlamOptions.swift" 2>/dev/null || SHIM=("$HERE/../plainport_shims/OrbSlamOptionsApply.swift")
swiftc -O -wmo -swift-version 5 ${LINK[@]+"${LINK[@]}"} -framework Accelerate \
  "$SWIFTDIR"/*.swift "$HERE/main.swift" "$HERE/DatasetReaders.swift" "$HERE/DatasetRun.swift" ${SHIM[@]+"${SHIM[@]}"} -o "$OUT"
chmod +x "$OUT"
echo "built $OUT from $SWIFTDIR"
