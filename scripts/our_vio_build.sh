#!/bin/bash
# our_vio_build.sh <out binary> <files ...>: builds a Mac check of Our VIO as the app compiles it, one module of
#   1. Our VIO's sources (PhoneVIO/OurVIO/*.swift),
#   2. the app's reader of a recording (Guidance/RecordingReader.swift, with its trim: Odometry/RecordingTrim.swift, and
#      Helpers/VideoEncoder.swift for a video in pieces),
#   3. the files given (main.swift and what else the check needs).
# -O, as the app's release build. Called by scripts/<check>/build.sh.
set -euo pipefail
H="$(cd "$(dirname "$0")" && pwd)"
APP="$(cd "$H/../PhoneVIO" && pwd)"
OUT="$1"; shift
mkdir -p "$(dirname "$OUT")"
xcrun swiftc -O "$APP"/OurVIO/*.swift "$APP/Guidance/RecordingReader.swift" "$APP/Odometry/RecordingTrim.swift" "$APP/Helpers/VideoEncoder.swift" "$@" -o "$OUT"
