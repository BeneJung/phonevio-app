# PhoneVIO – notes for Claude Code

PhoneVIO is the iPhone app of the VAMR mini-project (see README.md). It records on any iPhone with
ARKit and computes the camera's path with our own visual-inertial odometry (shown as **PhoneVIO**, as in the report;
`OurVIO` in the code), live while
recording and once more over the stored video afterwards. ARKit's own path is stored beside it as
the reference. The Python side is the phonevio repository.

## Build

```bash
xcodebuild -project PhoneVIO.xcodeproj -scheme PhoneVIO \
  -destination 'generic/platform=iOS Simulator' CODE_SIGNING_ALLOWED=NO build
```

Pure Swift: no CocoaPods, no C++ in the app. Put DerivedData and other build output outside the
repository (`-derivedDataPath <folder elsewhere>`). Paths in this project contain spaces: quote them.
Sources in `PhoneVIO/`, tests in `PhoneVIOTests/`; targets `PhoneVIO`, `PhoneVIO debug`,
`PhoneVIOTests`.

## Rules for the code

- **`PhoneVIO/OurVIO` is the source of Our VIO** (since 17 Dec 2026; before, it was a copy made by
  a script). It has no UIKit, so the Mac checks compile it as it is. A new or removed file must
  also be added to or removed from the Xcode project.
- **Checks.** `scripts/` holds command-line checks that compile the app's Swift files on the Mac:
  `final_check` (the pass over a stored recording, as after recording), `live_check` (the live
  tracker and odometry on a EuRoC export), `export_check` (the export page). A change that should
  not change results must leave `final_check`'s trajectories byte-identical (same seed).
- **Project file and stored data.** Edit `project.pbxproj` with a script, keep a backup copy, and
  prove it with a simulator build. Keep the Core Data model name `Stray_Scanner` (and so the store
  file): the users' recordings live there. Stray Scanner stays credited in About and README.

## Git

- `origin` is BeneJung/phonevio-app. `upstream` is StrayRobots/scanner (the original Stray Scanner):
  never push there.
