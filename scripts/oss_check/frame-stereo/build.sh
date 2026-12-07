#!/bin/bash
# scripts/oss_check/frame-stereo/build.sh
# Moved 4 Dec 2026 (verify phase of unit "frame"): the check of Frame.swift's stereo, RGB-D and
# two-camera constructors lives in scripts/oss_check/frame (stereo/main.swift, stereo_oracle.cpp,
# README.md). This wrapper keeps the old command working:
#   build.sh <OrbSlamSwift folder> <outdir> [run [framesPerSequence]]
#   = scripts/oss_check/frame/build.sh <OrbSlamSwift folder> <outdir> stereo [framesPerSequence]
# (without "run" it builds and runs as well).
set -euo pipefail
if [ $# -lt 2 ]; then echo "usage: build.sh <OrbSlamSwift folder> <outdir> [run [framesPerSequence]]"; exit 1; fi
HERE="$(cd "$(dirname "$0")" && pwd)"
exec bash "$HERE/../frame/build.sh" "$1" "$2" stereo "${4:-100}"
