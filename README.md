# PhoneVIO, the iPhone app

Record a walk with an iPhone and see where you walked. The app computes the camera's path and a map
of the scene on the phone, with our own visual-inertial odometry (`PhoneVIO/OurVIO`): live
while recording, and at full quality afterwards. No computer, no calibration, no LiDAR, no account.

VAMR mini-project 2026, University of Zurich: Benedikt Jung, Benjamin Ohlert, Oscar Thullner,
Peter Lehmann.

**To try it, follow [the demo](https://github.com/BeneJung/phonevio#the-demo-about-5-minutes)** in the
project's main repository. In short:

1. Install [PhoneVIO from the App Store](https://apps.apple.com/app/phonevio/id6845967204) (iOS 18.6
   or later), version 1.1.0. If the App Store still offers 1.0.1, build the app as below.
2. Tap **New recording**, move the phone sideways until it says **Ready to record**, and record a
   loop that ends where it began.
3. Keep the app open for 1 to 3 minutes until the full result is there. **Start to end** is how far
   the path ends from its start.

## Build

You need a Mac with Xcode 27 (built with 27.2 and 27.3), its Metal Toolchain (Xcode > Settings >
Components, about 850 MB), an Apple ID and an iPhone on iOS 18.6 or later. `main` holds version 1.1.0
(build 17): the method of the report, unchanged since build 16.

```bash
git clone https://github.com/BeneJung/phonevio-app.git PhoneVIO && cd PhoneVIO
open PhoneVIO.xcodeproj        # target PhoneVIO > Signing: your team, your own bundle identifier; Run
```

Step by step, with the settings on the phone:
[Build the app yourself](https://github.com/BeneJung/phonevio#build-the-app-yourself). The app is pure
Swift, without CocoaPods or C++. Once signing is set, `scripts/install_on_iphone.sh` builds and
installs from the command line.

## What is where

- `PhoneVIO/OurVIO`: our own odometry. The tracker, the odometry, scale and gravity from the accelerometer,
  the local map, loop closing and the fit of the whole recording; no UIKit.
- `PhoneVIO/Guidance`: hints while recording, the map view, the pass over a stored recording, the
  verdict.
- `PhoneVIO/Odometry`: reading a recording for the odometry, and the export.
- `PhoneVIO/Views`, `PhoneVIO/Controllers`, `PhoneVIO/Helpers`: the screens and the recorder.
- `scripts/`: command-line checks that compile the same Swift files on a Mac (`final_check`,
  `live_check`, `export_check` and others). `final_check` computes the app's result from an exported
  recording.
- `docs/`: the [recording's format](docs/format.md), [getting recordings off the phone](docs/export.md),
  and the log of the [local map](docs/LOCAL_MAP.md).

The laptop tools and the benchmark that read the recordings are in
[phonevio](https://github.com/BeneJung/phonevio).

## Where the code comes from

The app started from [Stray Scanner](https://github.com/StrayRobots/scanner) by Stray Robots. From it
come the recording screen's controller and layout, the drawing of the camera picture, and the writers
that store a recording (video, IMU, camera poses and intrinsics), changed and extended here.

## Licence

Copyright (C) 2026 Benedikt Jung, Benjamin Ohlert, Oscar Thullner, Peter Lehmann.

This project is licensed under the GNU General Public License v3.0, see [LICENSE](LICENSE).

Parts of the recording code come from [Stray Scanner](https://github.com/StrayRobots/scanner)
(Copyright 2023 Stray Robots, Inc.) and remain under the MIT licence, see
[third_party/stray-scanner/LICENSE](third_party/stray-scanner/LICENSE).
