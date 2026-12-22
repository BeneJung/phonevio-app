#!/bin/bash
# build.sh <out binary>: dense_check with the result page's mesh and dense cloud (Guidance/VideoMesh.swift, DenseCloud.swift).
set -euo pipefail
H="$(cd "$(dirname "$0")" && pwd)"
APP="$(cd "$H/../../PhoneVIO" && pwd)"
bash "$H/../our_vio_build.sh" "${1:-$H/dense_check}" "$H/main.swift" "$APP/Guidance/VideoMesh.swift" "$APP/Guidance/DenseCloud.swift"
