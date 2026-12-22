# App Store build

> Since the lean app (17–18 Dec 2026) ORB-SLAM3 is no longer part of the app at all; what follows
> describes the full app (tag `full-1.0.1-b5`). The Store configuration now differs only in its
> bundle identifier.

The authors of ORB-SLAM3 did not agree to its use in the App Store. So the build that goes to the
App Store leaves out ORB-SLAM3 (our plain 1:1 Swift port) and its vocabulary, while every other
build keeps it.

## How it works

- The project has a third build configuration, **Store** (a copy of Release). In the target
  `PhoneVIO` it sets `SWIFT_ACTIVE_COMPILATION_CONDITIONS = STORE_BUILD` and
  `EXCLUDED_SOURCE_FILE_NAMES = */OrbSlamSwift/* OrbSlamPass.swift ORBvoc.bin`.
- The shared scheme `PhoneVIO` uses **Store for Archive** only. Run, Test, Profile and Analyze
  use Debug and Release as before, with ORB-SLAM3 in.
- The code that calls ORB-SLAM3 from outside the port sits in `#if !STORE_BUILD` blocks
  (the viewer in MapView.swift, the pass, the tracker during recording, the settings and buttons).
  In the Store build `orbSlamAvailable` is `false`, so ORB-SLAM3 is never offered or started.
- The source stays in the repository unchanged.

## Building it

```bash
# Store build for a check in the simulator (no signing)
xcodebuild -project PhoneVIO.xcodeproj -scheme PhoneVIO -configuration Store \
  -destination 'generic/platform=iOS Simulator' -derivedDataPath <folder elsewhere> CODE_SIGNING_ALLOWED=NO build
```

For the store: Xcode, Product > Archive (uses Store), then Distribute App > App Store Connect.
Check that the archive holds no `ORBvoc.bin`.

With every TestFlight upload, raise version and build number on `main` too, so each build can be
matched to its code.

A new file that calls into the port from outside `OrbSlamSwift/` needs a `#if !STORE_BUILD` too;
the Store build above fails if one is missing.

- In the Store configuration the bundle identifier is `benejung.phonevio` (the store app); Debug and
  Release keep `io.github.benejung.phonevio`, so both apps can be on one phone.
