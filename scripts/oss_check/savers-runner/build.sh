#!/bin/bash
# scripts/oss_check/savers-runner/build.sh  (phonevio, OrbSlamSwift verification, unit "savers-runner":
# SystemSavers.swift, scripts/oss_run dataset modes: DatasetReaders.swift, DatasetRun.swift, main.swift)
#   build.sh <OrbSlamSwift folder> <outdir>
# builds in <outdir>:
#   inputs_oracle   C++ (inputs_oracle.cpp): what each Track* call receives in the examples of ORB-SLAM3
#   oss_run         the Swift runner (scripts/oss_run/build.sh), dataset modes included
#   fmt_oracle      C++ ostream formatting of the savers (fmt_oracle.cpp)
#   debug_oracle    C++ System::SaveDebugData steps 1-6 verbatim (debug_oracle.cpp)
#   saver_check     Swift check of the savers (main.swift)
# Never rebuilds the ORB-SLAM3 libraries; only reads them. README.md says how to run the checks.
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir>"; exit 1; fi
SWIFTDIR="$(cd "$1" && pwd)"
mkdir -p "$2"; OUT="$(cd "$2" && pwd)"
HERE="$(cd "$(dirname "$0")" && pwd)"
W=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}; CV=$W/build/macos/opencv
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -DNDEBUG -w \
  -I$CV/include/opencv4 "$HERE/inputs_oracle.cpp" $CV/lib/libopencv_imgcodecs.a $CV/lib/libopencv_imgproc.a $CV/lib/libopencv_core.a \
  $(ls $CV/lib/opencv4/3rdparty/*.a) -framework Accelerate -framework Foundation -framework CoreGraphics -framework ImageIO -lz -o "$OUT/inputs_oracle"
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -w "$HERE/fmt_oracle.cpp" -o "$OUT/fmt_oracle"
xcrun --sdk macosx clang++ -arch arm64 -mmacosx-version-min=12.0 -std=c++14 -O3 -w -I$W/upstream/eigen-3.4.0 "$HERE/debug_oracle.cpp" -o "$OUT/debug_oracle"
"$HERE/../../oss_run/build.sh" "$OUT/oss_run" "$SWIFTDIR"
bash "${OSS_PORTSWIFTC:-$HERE/../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate "$HERE/main.swift" -o "$OUT/saver_check" 2>&1 | grep -E "error" || true
echo "built in $OUT"
