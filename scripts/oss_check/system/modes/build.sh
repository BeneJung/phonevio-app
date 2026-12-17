#!/bin/bash
# scripts/oss_check/system/modes/build.sh <OrbSlamSwift folder> <out file>: builds the modes driver (main.swift) with the port.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
SWIFTDIR="$(cd "$1" && pwd)"; mkdir -p "$(dirname "$2")"
bash "${OSS_PORTSWIFTC:-$HERE/../../portswiftc.sh}" "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate "$HERE/main.swift" -o "$2" 2>&1 | grep -E "error" || true
echo "built $2"
