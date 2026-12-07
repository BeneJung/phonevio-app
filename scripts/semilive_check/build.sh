#!/bin/bash
# build.sh <app sources (StrayScanner/StrayScanner)> <main.swift> <out> [<OrbSlamSwift module folder>]: the app's own
# files for the computations (MapView, the readers of a recording, OrbSlamPass, VideoEncoder) with stubs, for Mac
# Catalyst, as scripts/profiling and the earlier checks build them. Our VIO: its sources in StrayScanner/OurVIO,
# compiled in as in the app.
# ORB-SLAM3: its Swift port (StrayScanner/OrbSlamSwift), compiled in as in the app since 5 Dec 2026 (until then the
# C++ framework's Mac slice, retag_ar.py; and with a fourth argument the port as a module, port_engine.swift), and
# the vocabulary linked beside <out> (where a Mac binary's Bundle.main finds it). A fourth argument is ignored.
set -euo pipefail
S="$1"; H="$(cd "$(dirname "$0")" && pwd)"
SDK=$(xcrun --sdk macosx --show-sdk-path)
TARGET=(-target arm64-apple-ios17.0-macabi -sdk "$SDK" -Fsystem "$SDK/System/iOSSupport/System/Library/Frameworks"
        -I "$SDK/System/iOSSupport/usr/lib/swift" -L "$SDK/System/iOSSupport/usr/lib/swift")
EXTRA=()
[ -f "$S/Helpers/VideoEncoder.swift" ] && grep -q joinPieces "$S/Helpers/VideoEncoder.swift" && EXTRA+=("$S/Helpers/VideoEncoder.swift")
OUTDIR="$(cd "$(dirname "$3")" && pwd)"
ln -sf "$(cd "$H/../.." && pwd)/vocabulary/ORBvoc.bin" "$OUTDIR/ORBvoc.bin"
xcrun swiftc -O "${TARGET[@]}" -framework Accelerate -wmo \
  "$S"/OurVIO/*.swift "$S"/OrbSlamSwift/*.swift "$S/Guidance/MapView.swift" "$S/Guidance/Tuning.swift" "$S/Guidance/DuringRecording.swift" \
  "$S/Guidance/RecordingReader.swift" "$S/Guidance/OurVIOAdapter.swift" "$S/Guidance/OrbSlamPass.swift" "$S"/Odometry/*.swift \
  "$S/Views/Components.swift" "$S/Helpers/FrameSource.swift" "${EXTRA[@]}" "$H/stubs.swift" "$2" -o "$3"
