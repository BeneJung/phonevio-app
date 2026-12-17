# profiling

How long the app's work takes on a phone, and where the time goes.

## What the app writes by itself

After each computation on the phone, beside the result in the recording's `phone_vio/` folder:

| file | from |
|---|---|
| `timing.json` | PhoneVIO (standard settings) |
| `variant_timing.json` | PhoneVIO with the Experiments values |
| `orbslam3_timing.json` | ORB-SLAM3 |
| `runs/<id>/timing.json` | a kept Experiments run |

Each holds `total_s`, the stages (`name`, `seconds`, and `frames` where a time per frame makes
sense), the frames in the result, the runs computed (PhoneVIO may compute up to three
candidates and keep one), the thermal state at the start and the end (`nominal`, `fair`,
`serious`, `critical`), low power mode, the device model (e.g. `iPhone15,2`), the system and the
number of cores. The recording's page shows the same as one line per stage under "Camera and
computation". The export (Share, "Results") carries these files along.

Stages of PhoneVIO: reading the video (the decoder), working images (the frame made
small on the processor), tracking (the points followed, summed over the candidates that track
differently; of that: the pyramid, following the points, new corners, checking new points, and
with the GPU the time the GPU itself worked), reading and tracking on the clock, odometry and
what follows (of that: measuring the readout time, the whole fit, loop closing), writing the
result. The key `tracker` says where the points were followed: `processor`, `processor, with
vImage`, `GPU (Metal)` (with `, corners with vImage` if both switches are on), or `processor`
with the reason if the GPU was asked for and not available or failed (it then falls back). Stages are timed on the
clock of the thread that does them; candidates computed at the same time make the sum of the
stages larger than the total.

With "Compute during the recording" on (PhoneVIO), `timing.json` has a block
`during_recording` (absent when it is off): the input (`pieces` or `camera frames`), whether the
work from the recording was used (else `not_used_because`), the frames and pieces done before
the stop, `backlog_at_stop` (frames, pieces, seconds of video left), `stop_to_backlog_done_s`,
`stop_to_result_s`, the recorder's frames left out and its writer's waits (`writer_waited_s`),
camera gaps, pauses (count, seconds, reasons), the thermal state at the start, the highest and at
the stop, low power mode, the lowest free memory, the live preview's frames per second, and for
the pieces the join (`s`, `bytes`, `checked`, `kept_pieces`). `timing_table.py` prints it as one
line under the file's row. Signposts (category `live`): piece closed, join, during: piece, during:
ORB-SLAM3 piece, paused.

With ORB-SLAM3's "Compute during the recording" on, `orbslam3_timing.json` has the same block, and
in it what ORB-SLAM3 started with: `started_at_s` (seconds of recording when it started, also
`intrinsics_from_s`), `delay_used_s` and `delay_from` (PhoneVIO's estimate from the first
seconds, or the value kept on the phone), `delay_final_s` (from PhoneVIO's pass), `start` and
`start_of_whole` (intrinsics, spacings and delay it started with, and those of the whole
recording), `redone` (computed again after the stop), `stop_to_end_done_s` (its threads stopped
and the map saved). `timing_table.py` prints these on a second line.

Stages of ORB-SLAM3: loading the vocabulary, reading the video, working images, ORB-SLAM3 per
frame, ORB-SLAM3 finishing (shutdown, map saved), writing the result.

## Table of many files (Mac)

```
scripts/profiling/timing_table.py <folder or files> ...            # one row per file
scripts/profiling/timing_table.py --stages <folder or files> ...   # with the stages, ms per frame
```

Plain Python 3. Folders are searched for `*timing.json`, so an exported folder or a folder of
many recordings works as it is.

## Instruments (Xcode, phone on the cable)

The app marks its work with signposts, subsystem `io.github.benejung.phonevio` (until 4 Dec 2026 `io.github.benejung.phonevio`):

| category | intervals | events |
|---|---|---|
| `pass` (after a recording) | own pass (4 Dec 2026, for a few hours, "PhoneVIO pass"), video decode, working image, tracker frame (inside it: tracker pyramid, tracker follow, tracker follow (GPU), tracker corners, tracker check new, tracker check new (GPU)), readout candidate, odometry, whole fit, loop closing, write; ORB-SLAM3 pass, ORB-SLAM3 frame, ORB-SLAM3 shutdown, export | |
| `live` (while recording) | live tracker, live odometry | frame dropped (the tracker was still on the frame before), depth frame written (with ms) |

1. Xcode, Product > Profile (Release build), template "Time Profiler"; add the instrument
   "os_signpost" (or "Points of Interest") and filter it on the subsystem above.
2. Record a recording, or open a recording's page and compute again, while Instruments runs.
3. The signpost track shows each interval; select one to see the call tree for just that span.
   "Summary: Intervals" gives count, total and mean per name.

For energy and heat: the template "Power Profiler" (iOS 17 and later) or, on the phone,
Settings > Developer > Logging > Energy, then Instruments, File > Import Logged Data. The thermal
state in `timing.json` says whether the phone slowed down during a computation (anything above
`nominal` means the times are not comparable with a cool phone).

## What to note with a measurement

Phone model, system version, battery level and whether it was charging, low power mode, the
thermal state at the start and the end, and the app's settings (the page's settings section
lists the switches that were on). Repeat a measurement after the phone has cooled; the first
computation after a recording often runs on a warm phone.
