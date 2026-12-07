#!/bin/bash
# our_vio_build.sh <out binary> [--alone] <files ...>: builds a Mac check of Our VIO as the app compiles it, one module of
#   1. Our VIO's sources (StrayScanner/OurVIO/*.swift, copied in by import_our_vio.sh),
#   2. the app's readers of a recording and what they need (Guidance/RecordingReader.swift, DuringRecording.swift,
#      Tuning.swift, Helpers/VideoEncoder.swift, FrameSource.swift, Odometry/*.swift) and CheckStubs.swift;
#      --alone: without them,
#   3. the files given (main.swift and what else the check needs).
# -O, as the checks were always built. Called by scripts/<check>/build.sh.
set -euo pipefail
H="$(cd "$(dirname "$0")" && pwd)"
APP="$(cd "$H/../StrayScanner" && pwd)"
OUT="$1"; shift
mkdir -p "$(dirname "$OUT")"
READERS=("$APP/Guidance/RecordingReader.swift" "$APP/Guidance/DuringRecording.swift" "$APP/Guidance/Tuning.swift"
         "$APP/Helpers/VideoEncoder.swift" "$APP/Helpers/FrameSource.swift" "$APP"/Odometry/*.swift "$H/CheckStubs.swift")
if [ "${1:-}" = --alone ]; then shift; READERS=(); fi
xcrun swiftc -O "$APP"/OurVIO/*.swift ${READERS[@]+"${READERS[@]}"} "$@" -o "$OUT"
