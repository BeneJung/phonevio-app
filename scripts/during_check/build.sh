#!/bin/bash
# build.sh [<out binary>]: during_check with Our VIO's sources, the app's readers and video writer
# (../our_vio_build.sh) and the app's tracker during the recording (Guidance/DuringRecording.swift).
set -euo pipefail
H="$(cd "$(dirname "$0")" && pwd)"
bash "$H/../our_vio_build.sh" "${1:-$H/during_check}" "$H/../../PhoneVIO/Guidance/DuringRecording.swift" "$H/main.swift"
