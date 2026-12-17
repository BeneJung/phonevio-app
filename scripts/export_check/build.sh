#!/bin/bash
# build.sh <out binary>: export_check with Our VIO's sources (PhoneVIO/OurVIO) and the app's export (../our_vio_build.sh).
set -euo pipefail
H="$(cd "$(dirname "$0")" && pwd)"
bash "$H/../our_vio_build.sh" "${1:-$H/export_check}" "$H/../../PhoneVIO/Odometry/ResultExport.swift" "$H/../../PhoneVIO/Odometry/RecordingTrim.swift" "$H/main.swift"
