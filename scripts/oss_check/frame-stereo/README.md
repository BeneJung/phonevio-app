# frame-stereo (moved)

Moved on 4 Dec 2026 to `scripts/oss_check/frame` (see its README.md, part "Stereo, RGB-D and two
cameras"). The program (`stereo/main.swift` there) does everything this folder's main.swift did
and also checks the whole frame life against a second C++ oracle (`stereo_oracle.cpp`).
`build.sh` here is a wrapper: `build.sh <OrbSlamSwift folder> <outdir> run [n]` runs
`scripts/oss_check/frame/build.sh <OrbSlamSwift folder> <outdir> stereo [n]`.
