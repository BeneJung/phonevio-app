# PhoneVIO (built on Stray Scanner)

PhoneVIO is the iPhone app of the VAMR mini-project "Zero-friction VIO/SLAM from any
smartphone" (Vision Algorithms for Mobile Robotics, University of Zurich). It started as a fork
of [Stray Scanner](https://github.com/StrayRobots/scanner) by Stray Robots, whose recording
code it still uses (until 4 Dec 2026 it was called "phonevio").

It records video, camera intrinsics and motion sensor data on any iPhone with ARKit and
computes the camera's path and a map of the scene on the phone with **Our VIO**, our own
visual-inertial odometry (`PhoneVIO/OurVIO`): live while recording, and at full quality over
the stored video afterwards. ARKit's path is stored beside it as the reference.

Recordings, results and the export formats are read by the Python tools of
[phonevio](https://github.com/BeneJung/phonevio) (section "The app: everything on the phone").

## Build

```bash
git clone https://github.com/BeneJung/phonevio-ios.git PhoneVIO && cd PhoneVIO
open PhoneVIO.xcodeproj        # scheme PhoneVIO; choose your team and bundle identifier, then Run
```

Or from the command line, on an iPhone connected to the Mac:

```bash
scripts/install_on_iphone.sh                      # full app, with ORB-SLAM3
scripts/install_on_iphone_without_orbslam3.sh     # as in the App Store, without ORB-SLAM3
```

The app is pure Swift (no CocoaPods, no C++).

## What this fork adds

- `PhoneVIO/OurVIO`: Our VIO, the live tracker, the odometry, the scale and gravity from the
  accelerometer, loop closing and the fit of the whole recording; no UIKit.
- `PhoneVIO/Guidance`: hints while recording, the map view, the pass over a stored recording,
  the result page.
- `PhoneVIO/Odometry`: the recording's files for the odometry, the export
  (`PhoneVIO/Views/ExportView.swift`).
- `scripts/`: command line checks that compile the same Swift files on the Mac (`final_check`,
  `live_check`, `export_check`).

## Licence

The app as a whole is distributed under the GPLv3 (see its About page). The code that comes from
Stray Scanner keeps its MIT licence (LICENSE.md).

The text below is upstream's.

# Stray Scanner App

The goal of this app, is to allow easy access to raw RGB-D video datasets recorded using LiDAR enabled iOS devices. The app can be downloaded for free [on the iOS App Store](https://apps.apple.com/us/app/stray-scanner/id1557051662).

<img src="images/screenshot.jpg" style="width: 250px" alt="Stray Scanner RGB-D scanning view">

## Usage

Documentation can be found under the [docs](docs/) directory. The document [docs/format.md](docs/format.md) describes the data format and conventions used in the app.

## Related projects

- [StrayVisualizer](https://github.com/kekeblom/StrayVisualizer): a project to visualize the raw data collected by the app
- [MATLAB Scripts](https://github.com/PyojinKim/PhoneVIOVisualizer): a set of tools to work with the data format in Matlab
- [Autolabel](https://github.com/ethz-asl/autolabel): an interactive volumetric labeling tool

## Contributing

Contributions are welcome. To contribute, simply open a pull request.

Some ideas for improvements include:
- Better scan viewer
- Better ways to organize scans, e.g. through tags
- Recording other modalities, such as audio, Wifi or GPS
- Direct upload to cloud services or S3

