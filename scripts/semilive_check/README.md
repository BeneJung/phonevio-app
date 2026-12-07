# semilive_check

Checks "Compute during the recording" (PhoneVIO and ORB-SLAM3) on a Mac, with the app's own
Swift files (Guidance/DuringRecording.swift, Guidance/OrbSlamPass.swift, Guidance/MapView.swift,
Helpers/VideoEncoder.swift and what they use), compiled for Mac Catalyst. Nothing of it goes into
the app.

## Build

```
./build.sh ../../StrayScanner main.swift <out binary> [<Swift port module folder>]
```

ORB-SLAM3 is its Swift port (StrayScanner/OrbSlamSwift), compiled into the binary with the app's
files as in the app since 5 Dec 2026 (whole module); ORBvoc.bin is linked beside the binary.
`ORB_RESIZE=carotene` takes the picture pyramid of OpenCV's Mac build, as scripts/oss_run does
(the Mac Catalyst build otherwise takes the iPhone's), to compare with that runner.
Until 5 Dec 2026 it was the macOS slice of the C++ ORB-SLAM3 framework (ORBSLAM3.xcframework), its objects
retagged for Mac Catalyst (`retag_ar.py`), and with a fourth argument the port as a module
(`port_engine.swift`, now OrbSlamPass.swift's `OrbSlamPort`; `orbengine=port` is still accepted).

## Modes

```
semilive_check pass <recording> [settings]
semilive_check replay <recording> <new folder> [pace=1] [pieces=2] [own=0|1] [camera=0|1] [stop=s]
                      [load=n] [keep=1] [nodrop=1] [delaystop=s] [frag=s] [crash=s] [orbfromdisk=1]
                      [leave=s [unfinished=1]] [failjoin=1] [settings]
semilive_check pixels <joined rgb.mp4> <rgb.parts folder>
semilive_check samestart <replayed folder>
semilive_check orbpass <replayed folder> [orbpace=x]
semilive_check delayprefix <recording>
```

`orb=1` (replay): the app's DuringRecordingOrbSlam follows too (the pieces if `pieces` > 0, else
the camera frames), with the camera delay from own=1's tracker on the pieces; at the stop
ORB-SLAM3's pass runs after our own, as the page runs them. `samestart=1`: afterwards ORB-SLAM3
once more after the recording, started exactly as it started while recording
(phone_vio/orbslam3_samestart_trajectory.txt). `samestart` alone does that in a fresh process
(the Swift port seeds its random numbers once per process and counts its ids on from the run
before). `orbpass`: ORB-SLAM3's pass alone in a fresh process, its frames handed no faster than
`orbpace` times the recording's speed (0: as fast as it goes). `delayprefix`: the camera delay
from the first 10, 12, ... s against the whole.

`replay` records a stored recording again, at the camera's pace (`pace=1`; 0 as fast as it
goes): a stand-in for the recorder writes odometry.csv and imu.csv line by line as the phone
does, and the video through the app's VideoEncoder (in pieces of `pieces` s, 0 one file),
leaving a frame out when the encoder is behind, as the phone does (`nodrop=1`: waits instead).
A preroll is moved in after 1 s. With `own=1` the app's DuringRecordingTracker follows the
recording (pieces; `camera=1` the decoded pictures as camera frames). At the stop the app's
pass runs as the page starts it (into phone_vio_during), then the pass after the recording,
as without the switch (into phone_vio). `stop`: the recording ends after s seconds. `load`:
threads kept busy meanwhile. `keep`: the pieces stay. `delaystop`: the camera delay kept on
the phone changes at the stop, so the work from the recording must not be used.

`pixels`: every picture of the joined video against the pieces', all planes, at full size,
480 and 240 rows.

## Scripts

| script | what |
|---|---|
| `run_one.sh <bin> <rec> <work> <label> [options]` | one replay; phone_vio_during against phone_vio file by file (`compare.py`), the `during_recording` block of timing.json in one line; keeps results/<label>, deletes the replay |
| `matrix.sh <bin> <recs folder> <work> <tag> [options]` | `run_one.sh` on the eight recordings |
| `join_proof.sh <bin> <rec> <work> <code/src>` | the joined video against its pieces (pictures, ffmpeg frame hashes), the Python importer on it, and against one file (size, distance to ARKit) |
| `run_orb.sh <bin> <rec> <work> <label> [options]` | one replay with `orb=1`; one line: used or why not, what ORB-SLAM3 started with, backlog at the stop, times from the stop, distance to ARKit during and after; with `samestart=1` whether the path equals that of the start after the recording |
| `compare.py <a> <b>` | result folders byte by byte, timing lines left out |
| `paths.py <trajectory a> <trajectory b>` | how far two paths are apart after a fit (cm) |

Results of 4 Dec 2026: code/docs/OWN_VIO.md.

`frag=s`: the one file in movie fragments of s seconds; `crash=s`: SIGKILL after s seconds of
video (nothing is closed, as when the app is brought down); `orbfromdisk=1`: ORB-SLAM3's work
from the recording is taken from phone_vio/orbslam3_during_recording.json, as after the app
ended (its round trip is checked bit for bit). `ORB_SETTINGS="old=>new;..."` (environment):
lines of ORB-SLAM3's settings replaced, for sensitivity checks.

`leave=s` (replay): the recording screen is left after s seconds of video, as
RecordSessionViewController.finishLeftRecording does it: what follows the recording is cancelled, the
files are closed and the video finished (or its pieces joined), no pass runs; then the pictures of
rgb.mp4 are counted against the rows. `leave=s unfinished=1`: as before 4 Dec 2026 (evening), the
video is never finished and the process ends (`ffprobe` the file afterwards). `failjoin=1`: no room
for the join at the stop (injected through `VideoEncoder.freeSpace`). Every replay prints "video at
the end:" the encoder's status and the join's failure once the video is complete (what
DatasetEncoder.wrapUp turns into the recording's status), and before it what was known when
`finishEncoding` returned (what wrapUp read until then). Replays run at the same time need binaries of
different names: the settings and the camera delay are kept in the binary's UserDefaults domain.

`GPU_LIB=<shaders.metallib>` (environment): the Metal kernels for "Points followed on the GPU"
(udb.OwnTrackerGPU=1), compiled from StrayScanner/Shaders/Shaders.metal with the app's flags
(`xcrun -sdk macosx metal -fmetal-math-mode=fast -fmetal-math-fp32-functions=fast`, then
`metallib`); without it the tracker asked for the GPU falls back to the processor and says so.
