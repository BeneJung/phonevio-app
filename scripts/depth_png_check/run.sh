#!/bin/bash
# Checks the ImageIO encoder in Helpers/DepthEncoder.swift against the old encoder (CCode/PngEncoder.mm +
# lodepng.cpp): same depth maps through both, every file decoded by ImageIO, PIL and OpenCV.
#   scripts/depth_png_check/run.sh <work folder> [python with numpy, pillow, opencv] [depth folder ...]
# The work folder gets the binaries, the test files and report.json; it should be outside the repo.
# Depth folders (depth/000000.png ... of recordings) add real frames.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
APP="$HERE/../.."
WORK="$1"; PY="${2:-python3}"; shift; [ $# -gt 0 ] && shift
mkdir -p "$WORK"
CC="$APP/StrayScanner/CCode"
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++17 -fobjc-arc -Os -w \
  -I "$CC" "$CC/lodepng.cpp" "$CC/PngEncoder.mm" "$HERE/lodepng_harness.mm" \
  -framework Foundation -o "$WORK/lodepng_harness"
xcrun --sdk macosx swiftc -O "$APP/StrayScanner/Helpers/DepthEncoder.swift" "$HERE/main.swift" \
  -o "$WORK/depth_png_swift"
"$WORK/depth_png_swift" pixelbuffer
"$PY" "$HERE/check.py" "$WORK" "$@"
