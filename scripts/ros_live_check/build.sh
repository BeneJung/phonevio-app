#!/bin/bash
# Builds ros_live_replay (replays a recording through the live ROS 2 bridge) for the Mac.
# Needs only the system SDK.
#   scripts/ros_live_check/build.sh <output file>
set -euo pipefail
cd "$(dirname "$0")/../.."
swiftc -O -swift-version 5 StrayScanner/ROSBridge/*.swift scripts/ros_live_check/main.swift scripts/ros_live_check/selftest.swift -o "$1"
chmod +x "$1"
