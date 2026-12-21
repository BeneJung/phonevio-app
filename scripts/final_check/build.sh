#!/bin/bash
# build.sh <out binary>: final_check with Our VIO's sources (PhoneVIO/OurVIO) and the app's readers (../our_vio_build.sh).
set -euo pipefail
H="$(cd "$(dirname "$0")" && pwd)"
bash "$H/../our_vio_build.sh" "${1:-$H/final_check}" "$H/main.swift" "$H/../tracker_options.swift"
