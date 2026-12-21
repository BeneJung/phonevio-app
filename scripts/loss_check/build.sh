#!/bin/bash
# build.sh <out binary>: loss_check with Our VIO's sources (PhoneVIO/OurVIO) and the app's readers (../our_vio_build.sh).
set -euo pipefail
H="$(cd "$(dirname "$0")" && pwd)"
bash "$H/../our_vio_build.sh" "${1:-$H/loss_check}" "$H/main.swift"
