#!/bin/bash
# Builds ros_export (recording -> ROS 2 bag in MCAP) for the Mac. Needs only the system SDK.
#   scripts/ros_export/build.sh <output file>
set -euo pipefail
cd "$(dirname "$0")/../.."
swiftc -O -swift-version 5 StrayScanner/ROSBridge/*.swift scripts/ros_export/main.swift -o "$1"
chmod +x "$1"
