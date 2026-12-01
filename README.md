
# phone2vio app (built on Stray Scanner)

This fork records on any iPhone, with or without LiDAR, and computes the camera's path and
a map on the phone: our own visual-inertial odometry while recording and afterwards, and
ORB-SLAM3 afterwards. How to build, install and use it is in the README of
[phone2vio](https://github.com/BeneJung/phone2vio), section "The app: everything on the
phone". In short:

```bash
mkdir phone2vio-app && cd phone2vio-app
git clone https://github.com/BeneJung/orbslam3-ios.git orbslam3-ios
git clone https://github.com/BeneJung/phone2vio-ios.git app/scanner
orbslam3-ios/scripts/build_all.sh
open app/scanner/StrayScanner.xcworkspace   # choose your team and bundle identifier, then Run
```

Added in this fork: `StrayScanner/Guidance` (live tracker, hints, map view, the passes over
a stored recording), `StrayScanner/Odometry` (the odometry, Foundation and simd only),
`StrayScanner/Views/ExportView.swift`, and `scripts/` (command line checks that compile the
same Swift files on the Mac). ORB-SLAM3 is linked from the separate repository
`orbslam3-ios` and is under the GPLv3; everything else stays under the MIT licence of
Stray Scanner.

The text below is upstream's.

# Stray Scanner App

The goal of this app, is to allow easy access to raw RGB-D video datasets recorded using LiDAR enabled iOS devices. The app can be downloaded for free [on the iOS App Store](https://apps.apple.com/us/app/stray-scanner/id1557051662).

<img src="images/screenshot.jpg" style="width: 250px" alt="Stray Scanner RGB-D scanning view">

## Usage

Documentation can be found under the [docs](docs/) directory. The document [docs/format.md](docs/format.md) describes the data format and conventions used in the app.

## Related projects

- [StrayVisualizer](https://github.com/kekeblom/StrayVisualizer): a project to visualize the raw data collected by the app
- [MATLAB Scripts](https://github.com/PyojinKim/StrayScannerVisualizer): a set of tools to work with the data format in Matlab
- [Autolabel](https://github.com/ethz-asl/autolabel): an interactive volumetric labeling tool

## Contributing

Contributions are welcome. To contribute, simply open a pull request.

Some ideas for improvements include:
- Better scan viewer
- Better ways to organize scans, e.g. through tags
- Recording other modalities, such as audio, Wifi or GPS
- Direct upload to cloud services or S3

