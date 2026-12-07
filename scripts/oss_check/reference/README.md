# Inputs shared by the checks

| File | What | Used by |
|---|---|---|
| `frames.txt` | the 16 test frames: 4 PNGs each of 9559250e9a, 76f5cdbb01, iphone-lego1 and advio-15, relative to the folder that holds `app/` and `code/` (the recordings live in `code/runs`, not in git) | camera-imu, dbow2 and frame (`--frames`), geometry-solvers, keyframe, map, orbmatcher |
| `settings/Stereo_TUM-VI.yaml` | upstream's `Examples/Stereo/TUM-VI.yaml` (4452a3c) with the camera keys the v1.0 settings reader needs (header of the file); values unchanged | cameras-settings, frame stereo, keyframe-mappoint, map-serialization, matcher-geometry, optimizer, savers-runner, system/e2e, system/exact, tracking, stereo_check |
| `score.py` | scores a trajectory against ground truth as ORB-SLAM3's `evaluation/evaluate_ate_scale.py` does (20 ms association, Horn alignment; Sim3 for monocular, SE3 otherwise) and summarises the C++ reference runs of the C++ build folder | system/e2e, system/modes, tracking (ext) |

See `../PORTLIB.md` for the C++ build folder the checks need besides these files.
