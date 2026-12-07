#!/bin/bash
# Builds orbslam_check for the Mac. ORB-SLAM3 is its Swift port (StrayScanner/OrbSlamSwift), compiled in as in the
# app since 5 Dec 2026 (until then a C++ build of ORB-SLAM3 as a framework). A macOS build takes the picture
# pyramid of OpenCV's Mac build (OrbCV.swift), as scripts/oss_run; the phone takes OpenCV's own. Our VIO (the
# recording's readers and the camera delay need it) is compiled in from StrayScanner/OurVIO (../our_vio_build.sh).
#   scripts/orbslam_check/build.sh <output file>
set -euo pipefail
cd "$(dirname "$0")/../.."
# Not built since 4 Dec 2026: OrbSlamPass.swift and Tuning.swift read ResultSettings, which
# lives in MapView.swift (UIKit); CheckStubs.swift's stand-in cannot be used beside the real DuringRecordingOrbSlam.
bash scripts/our_vio_build.sh "$1" --alone -wmo -framework Accelerate \
  StrayScanner/OrbSlamSwift/*.swift StrayScanner/Guidance/OrbSlamPass.swift StrayScanner/Guidance/RecordingReader.swift \
  StrayScanner/Guidance/DuringRecording.swift StrayScanner/Guidance/Tuning.swift StrayScanner/Helpers/VideoEncoder.swift \
  StrayScanner/Helpers/FrameSource.swift StrayScanner/Odometry/*.swift scripts/orbslam_check/main.swift
