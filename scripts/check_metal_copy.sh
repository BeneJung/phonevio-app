#!/bin/bash
# check_metal_copy.sh <Tracker.metal>: the point tracker's kernels (TrackerGPU in StrayScanner/OurVIO/LiveTracker.swift)
# are compiled by the app from its Shaders/Shaders.metal, with the renderer's shaders, into the default library; the
# method's own source keeps them in Resources/Tracker.metal (called by import_our_vio.sh). Compares the two from the
# line "// MARK: - Point tracker on the GPU" to the end; prints SAME, or the difference and exits 1.
set -euo pipefail
if [ $# -lt 1 ]; then echo "usage: check_metal_copy.sh <Tracker.metal of the method's source>"; exit 2; fi
H="$(cd "$(dirname "$0")" && pwd)"
APP="$H/../StrayScanner/Shaders/Shaders.metal"
SRC="$1"
part() { sed -n '/^\/\/ MARK: - Point tracker on the GPU/,$p' "$1"; }
if diff <(part "$APP") <(part "$SRC"); then echo "Metal kernels SAME ($(part "$APP" | grep -c '^kernel void klt_') kernels)"; else echo "Metal kernels DIFFERENT"; exit 1; fi
