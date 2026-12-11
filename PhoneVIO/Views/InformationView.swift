//
//  InformationView.swift
//  PhoneVIO
//
//  Created by Kenneth Blomqvist on 2/28/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//

import SwiftUI
import ARKit

/// What can be changed about the look of the recording screen. One component, shown in
/// the settings and on the recording screen's sheet (its gear), so the two can
/// never differ. Changes take effect at once.
struct AppearanceSettings: View {
    @AppStorage(MapPointsUserDefaultsKey) private var mapPoints = true
    @AppStorage(LidarDepthUserDefaultsKey) private var lidarDepth = false
    @AppStorage(DepthOverlayUserDefaultsKey) private var overlay = 0.45
    @AppStorage(CaptureSourceUserDefaultsKey) private var captureSource = CaptureSourceKind.arkit.rawValue

    /// Whether depth can come with the frames of the source chosen: ARKit's scene depth, or
    /// the LiDAR camera when recording with the camera only (since 5 Dec 2026).
    private var depthPossible: Bool {
        (CaptureSourceKind(rawValue: captureSource) ?? .arkit) == .arkit
            ? ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
            : DirectCameraSettings.lidarAvailable
    }

    var body: some View {
        Toggle("Map points in the camera picture", isOn: $mapPoints)
        if lidarDepth && depthPossible {
            VStack(alignment: .leading, spacing: 4) {
                Text(String(format: "Depth over the camera picture: %.0f %%", 100 * overlay))
                HStack {
                    Image(systemName: "camera")
                    Slider(value: $overlay, in: 0...1, step: 0.05)
                    Image(systemName: "square.3.layers.3d")
                }
            }
        }
    }

    static let footer = "The points the camera follows are drawn into the picture: white at first, green once they have a place in the map. The depth slider is there when LiDAR depth is recorded."
}

/// The recording's settings on a sheet over the camera picture (the gear on the recording
/// screen, 11 Dec 2026): the same components as in the app's settings, so the two never differ.
/// What sets up the camera or the recording is fixed while recording.
struct RecordingSettingsSheet: View {
    /// ORB-SLAM3 following the recording ("Compute during the recording"), to watch through its viewer (E13b);
    /// nil when it does not run, and the row is then not offered.
    #if !STORE_BUILD
    var orbSlam: OrbSlamLiveTap? = nil
    #endif
    var recording = false
    var held: HoldOrientation = .portrait
    let onDone: () -> Void
    /// Called when the sheet is gone, however it was closed.
    var onClose: () -> Void = {}
    @State private var watching = false
    @State private var about: SettingAbout?

    /// What the camera is set up with when the recording screen opens: changed, it is set up again.
    static func setupSignature() -> String {
        let d = UserDefaults.standard
        let ints = [CaptureSourceUserDefaultsKey, DirectFormatWidthUserDefaultsKey, DirectFormatHeightUserDefaultsKey,
                    DirectFrameRateUserDefaultsKey].map { "\(d.object(forKey: $0) ?? "")" }
        return (ints + ["\(d.bool(forKey: LidarDepthUserDefaultsKey))"]).joined(separator: " ")
    }

    var body: some View {
        NavigationStack {
            Form {
                #if !STORE_BUILD
                if orbSlam != nil {
                    Section(footer: Text("Its own viewer: the picture with its points and the map it builds, a little behind the recording. Only looks; changes no result.")) {
                        Button("Watch \(MethodNames.orbSlam) follow the recording") { watching = true }
                    }
                }
                #endif
                RecordingSettingsSections(recording: recording, withMethods: true) { about = $0 }
            }
            .scrollContentBackground(.hidden)
            .background(Color.appBackground.ignoresSafeArea())
            .tint(Color.appAccentFill)
            .fullScreenCover(isPresented: $watching) {
                #if !STORE_BUILD
                if let tap = orbSlam {
                    OrbSlamViewerPage(model: OrbSlamViewerModel(live: tap, held: held), onDone: { watching = false })
                }
                #endif
            }
            .settingAboutSheet($about)
            .navigationTitle("Recording")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done", action: onDone) } }
        }
        .onDisappear(perform: onClose)
    }
}

/// The settings of a recording, as sections of a Form: where the pictures come from, the camera,
/// the screen and what is computed during it. One component for the app's settings and the
/// recording screen's sheet. `recording`: what is fixed for a recording under way is shown, not
/// changed. `withMethods`: the methods' own "Compute during the recording" switches too (in the
/// app's settings they sit in each method's group).
struct RecordingSettingsSections: View {
    var recording = false
    var withMethods = false
    let showAbout: (SettingAbout) -> Void
    @AppStorage(LidarDepthUserDefaultsKey) private var lidarDepth = false
    @AppStorage(CameraLockUserDefaultsKey) private var cameraLock = 0
    @AppStorage(MaxExposureUserDefaultsKey) private var maxExposure = 0
    @AppStorage(CompressedDepthUserDefaultsKey) private var compressedDepth = false
    @AppStorage(ResultSettings.videoPiecesKey) private var videoPieces = false
    @AppStorage(ResultSettings.duringCameraFramesKey) private var cameraFrames = false
    @AppStorage(ResultSettings.ownDuringRecordingKey) private var ownDuringRecording = false
    @AppStorage(ResultSettings.orbSlam3DuringRecordingKey) private var orbDuringRecording = false
    @AppStorage(CaptureSourceUserDefaultsKey) private var captureSource = CaptureSourceKind.arkit.rawValue

    /// The source chosen; ARKit unless the camera only was chosen (as CaptureSourceKind.current).
    private var source: CaptureSourceKind { CaptureSourceKind(rawValue: captureSource) ?? .arkit }

    var body: some View {
        // Where the pictures come from (5 Dec 2026): ARKit, as every recording until then, or
        // the camera alone. Read when the recording screen opens.
        Section(header: Text("Camera"),
                footer: Text(recording ? "Fixed while recording: the camera and what is recorded can be changed before the next recording."
                             : "With ARKit, recording works as before, with ARKit's path to compare with. \"\(CaptureSourceKind.direct.title)\" records the camera without ARKit, so the recording has no ARKit path and nothing ARKit-assisted applies to it. The camera settings are written into the recording (capture.json).")) {
            Picker("Recorded with", selection: Binding(get: { source }, set: { captureSource = $0.rawValue })) {
                ForEach(CaptureSourceKind.allCases, id: \.self) { kind in
                    Text(kind.title).tag(kind)
                }
            }
        }
        .disabled(recording)
        // What is recorded
        Group {
            if source == .direct {
                DirectCameraRows(showAbout: showAbout)
            } else {
                Section(header: Text("Recording: camera"),
                        footer: Text("Locked keeps the lens where autofocus left it at the start, so the camera's geometry stays the same. A limit on the exposure keeps pictures sharp in dim light and makes them noisier.")) {
                    Picker("Focus while recording", selection: $cameraLock) {
                        Text("Locked").tag(CameraLock.focus.rawValue)
                        Text("Locked, exposure too").tag(CameraLock.focusAndExposure.rawValue)
                        Text("Automatic").tag(CameraLock.off.rawValue)
                    }
                    Picker("Longest exposure", selection: $maxExposure) {
                        Text("Automatic").tag(0)
                        Text("1/60 s").tag(60)
                        Text("1/120 s").tag(120)
                        Text("1/250 s").tag(250)
                    }
                    if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
                        Toggle("Record LiDAR depth", isOn: $lidarDepth)
                        if lidarDepth {
                            SettingToggle(about: SettingTexts.compressedDepth, isOn: $compressedDepth, indented: true, showAbout: showAbout)
                        }
                    }
                }
            }
        }
        .disabled(recording)
        Section(header: Text("Recording: screen"), footer: Text(AppearanceSettings.footer)) {
            AppearanceSettings()
        }
        // The inputs of the methods that compute while recording (each method has its own switch).
        Section(header: Text("Recording: computing during it"),
                footer: Text("What a method switched to \"Compute during the recording\" reads while recording. Without either, it computes after the recording.")) {
            if withMethods {
                // Named by method here: in the app's settings each sits in its method's group.
                SettingToggle(about: SettingTexts.ownDuringRecording.named("\(MethodNames.own) during it"),
                              isOn: $ownDuringRecording, showAbout: showAbout)
                if orbSlamAvailable {
                    SettingToggle(about: SettingTexts.orbDuringRecording.named("\(MethodNames.orbSlam) during it"),
                                  isOn: $orbDuringRecording, showAbout: showAbout)
                }
            }
            SettingToggle(about: SettingTexts.videoPieces, isOn: $videoPieces, showAbout: showAbout)
            SettingToggle(about: SettingTexts.cameraFrames, isOn: $cameraFrames, showAbout: showAbout)
        }
        .disabled(recording)
    }
}

extension View {
    /// The full text behind a setting's "i", on a sheet of its own.
    func settingAboutSheet(_ about: Binding<SettingAbout?>) -> some View {
        sheet(item: about) { item in
            NavigationStack {
                ScrollView {
                    Text(item.note).fixedSize(horizontal: false, vertical: true)
                        .frame(maxWidth: .infinity, alignment: .leading).padding(16)
                }
                .navigationTitle(item.title)
                .navigationBarTitleDisplayMode(.inline)
                .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { about.wrappedValue = nil } } }
            }
            .presentationDetents([.medium, .large])
        }
    }
}

/// A switch of the settings: its name, one line on what it does, and the full text (what it
/// does, why it might help, what was measured) behind its "i".
struct SettingAbout: Identifiable {
    let title: String
    let summary: String
    let note: String
    var id: String { note }        // the titles repeat between the two groups

    /// The same switch under another name.
    func named(_ title: String) -> SettingAbout { SettingAbout(title: title, summary: summary, note: note) }
}

/// One switch on one line, with its line of text and its "i".
private struct SettingToggle: View {
    let about: SettingAbout
    @Binding var isOn: Bool
    var indented = false
    let showAbout: (SettingAbout) -> Void

    var body: some View {
        VStack(alignment: .leading, spacing: 3) {
            Toggle(about.title, isOn: $isOn)
            HStack(alignment: .firstTextBaseline, spacing: 6) {
                Text(about.summary).font(.footnote).foregroundStyle(.secondary)
                    .frame(maxWidth: .infinity, alignment: .leading)
                Button { showAbout(about) } label: { Image(systemName: "info.circle") }
                    .buttonStyle(.borderless)
                    .accessibilityLabel("About \(about.title)")
            }
        }
        .padding(.leading, indented ? 14 : 0)
    }
}

/// The camera settings of a recording made with the camera only (DirectCameraSettings.swift), in
/// place of "Recording: camera" when that source is chosen (5 Dec 2026). Every value is written into
/// the recording's capture.json, beside what the camera was actually set to. The limits (shutter
/// times, ISO, exposure compensation, a fixed lens position) are those of the camera and format
/// chosen; without a camera (the simulator) only the rows that need none are shown.
private struct DirectCameraRows: View {
    let showAbout: (SettingAbout) -> Void
    @AppStorage(DirectFocusModeUserDefaultsKey) private var focus = DirectFocusMode.lockedAtRecordStart.rawValue
    @AppStorage(DirectLensPositionUserDefaultsKey) private var lensPosition = DirectCameraSettings.defaultLensPosition
    @AppStorage(DirectExposureModeUserDefaultsKey) private var exposure = DirectExposureMode.auto.rawValue
    @AppStorage(DirectExposureDurationUserDefaultsKey) private var exposureDuration = DirectCameraSettings.defaultExposureDuration
    @AppStorage(DirectISOUserDefaultsKey) private var iso = DirectCameraSettings.defaultISO
    @AppStorage(DirectExposureBiasUserDefaultsKey) private var bias = 0.0
    @AppStorage(DirectWhiteBalanceModeUserDefaultsKey) private var whiteBalance = DirectWhiteBalanceMode.auto.rawValue
    @AppStorage(DirectFormatWidthUserDefaultsKey) private var width = 0
    @AppStorage(DirectFormatHeightUserDefaultsKey) private var height = 0
    @AppStorage(DirectFrameRateUserDefaultsKey) private var frameRate = 0
    @AppStorage(MaxExposureUserDefaultsKey) private var maxExposure = 0
    @AppStorage(LidarDepthUserDefaultsKey) private var lidarDepth = false
    @AppStorage(CompressedDepthUserDefaultsKey) private var compressedDepth = false
    // Asked of AVFoundation off the main thread when the page opens and when depth or the format
    // changes, not at every redraw.
    @State private var formats: [DirectFormatChoice] = []
    @State private var limits: DirectCameraLimits?
    @State private var lidarAvailable = false
    @State private var looked = false

    /// The shutter times offered for manual exposure, as 1/x s.
    private static let shutterFractions = [30, 60, 120, 250, 500, 1000, 2000]

    var body: some View {
        Section(header: Text("Recording: camera"),
                footer: Text("Every value here is written into the recording (capture.json), beside what the camera was actually set to; a value the camera cannot take is brought into its range, and capture.json says so. \"Held at the record button\": automatic until the record button, then held for the recording. A limit on the exposure keeps pictures sharp in dim light and makes them noisier. With LiDAR depth the LiDAR camera records, and its formats are listed.")) {
            if looked && limits == nil {
                Text("No rear camera found (the simulator has none).").foregroundStyle(.secondary)
            }
            Picker("Format", selection: formatSelection) {
                Text("Standard (closest to \(DirectCameraSettings.defaultWidth) x \(DirectCameraSettings.defaultHeight))").tag("standard")
                ForEach(formats) { format in
                    Text(format.title).tag(format.id)
                }
                if !(width == 0 && height == 0) && !formats.contains(where: { $0.width == width && $0.height == height }) {
                    Text("\(width) x \(height) (not offered: the closest is used)").tag("\(width)x\(height)")
                }
            }
            let rates = chosenFormat?.frameRates ?? []
            Picker("Frame rate", selection: $frameRate) {
                Text("Standard (\(DirectCameraSettings.defaultFrameRate))").tag(0)
                ForEach(rates, id: \.self) { rate in
                    Text("\(rate) a second").tag(rate)
                }
                if frameRate != 0 && !rates.contains(frameRate) {
                    Text("\(frameRate) a second (not offered: a lower one is used)").tag(frameRate)
                }
            }
            Picker("Focus", selection: $focus) {
                ForEach(DirectFocusMode.allCases) { mode in
                    Text(mode.title).tag(mode.rawValue)
                }
            }
            if focus == DirectFocusMode.manual.rawValue, let limits = limits {
                VStack(alignment: .leading, spacing: 4) {
                    Text(String(format: "Lens position: %.2f", lensPosition))
                    Slider(value: $lensPosition, in: 0...1, step: 0.01)
                        .disabled(!limits.customLensPosition)
                    Text(limits.customLensPosition ? "0 is the nearest the lens can focus, 1 the farthest."
                                                   : "This camera cannot hold a chosen lens position: it focuses by itself.")
                        .font(.footnote).foregroundStyle(.secondary)
                }
                .padding(.leading, 14)
            }
            Picker("Exposure", selection: $exposure) {
                ForEach(DirectExposureMode.allCases) { mode in
                    Text(mode.title).tag(mode.rawValue)
                }
            }
            if exposure == DirectExposureMode.autoCapped.rawValue {
                // The same choice and key as with ARKit ("Recording: camera").
                Picker("Longest exposure", selection: $maxExposure) {
                    Text("Automatic").tag(0)
                    Text("1/60 s").tag(60)
                    Text("1/120 s").tag(120)
                    Text("1/250 s").tag(250)
                }
                .padding(.leading, 14)
            }
            if let limits = limits {
                if exposure == DirectExposureMode.manual.rawValue {
                    manualExposure(limits)
                } else {
                    compensation(limits)
                }
            }
            Picker("White balance", selection: $whiteBalance) {
                ForEach(DirectWhiteBalanceMode.allCases) { mode in
                    Text(mode.title).tag(mode.rawValue)
                }
            }
            if lidarAvailable {
                Toggle("Record LiDAR depth", isOn: $lidarDepth)
                if lidarDepth {
                    SettingToggle(about: SettingTexts.compressedDepth, isOn: $compressedDepth, indented: true, showAbout: showAbout)
                }
            }
        }
        // The frame rate too: it takes part in choosing the format whose limits are shown.
        .task(id: "\(lidarDepth) \(width) \(height) \(frameRate)") {
            let depth = lidarDepth, w = width, h = height
            let found = await Task.detached(priority: .userInitiated) {
                (DirectCameraSettings.lidarAvailable,
                 DirectCameraSettings.availableFormats(depth: depth),
                 DirectCameraSettings.limits(depth: depth, width: w, height: h))
            }.value
            lidarAvailable = found.0
            formats = found.1
            limits = found.2
            looked = true
        }
    }

    /// The format list's choice: "standard" (0 x 0) or the id of a format; writes width and height.
    private var formatSelection: Binding<String> {
        Binding(get: { width == 0 && height == 0 ? "standard" : "\(width)x\(height)" },
                set: { id in
                    if id == "standard" {
                        width = 0
                        height = 0
                    } else if let format = formats.first(where: { $0.id == id }) {
                        width = format.width
                        height = format.height
                    }
                })
    }

    /// The format the recording will take, for the frame rates it offers: the size chosen (1920 x
    /// 1440 for the standard) if offered, else the nearest of the same shape, else the nearest in
    /// pixels. DirectCameraSettings.chooseFormat decides when recording; this only lists the rates.
    private var chosenFormat: DirectFormatChoice? {
        let standard = width == 0 && height == 0
        let w = standard ? DirectCameraSettings.defaultWidth : width
        let h = standard ? DirectCameraSettings.defaultHeight : height
        if let exact = formats.first(where: { $0.width == w && $0.height == h }) { return exact }
        let sameShape = formats.filter { $0.width * h == $0.height * w }
        let pool = sameShape.isEmpty ? formats : sameShape
        return pool.min { abs($0.width * $0.height - w * h) < abs($1.width * $1.height - w * h) }
    }

    /// Shutter time and ISO, for manual exposure. Only shutter times the format allows and that fit
    /// into one frame (at the rate the format really records at) are offered; the ISO slider spans
    /// the format's range.
    @ViewBuilder
    private func manualExposure(_ limits: DirectCameraLimits) -> some View {
        let rate = limits.frameRate
        let fractions = DirectCameraRows.shutterFractions.filter {
            limits.exposureRange.contains(1.0 / Double($0)) && $0 >= rate
        }
        let chosen = exposureDuration > 0 ? Int((1 / exposureDuration).rounded()) : 0
        Picker("Shutter time", selection: Binding(get: { chosen }, set: { exposureDuration = 1.0 / Double($0) })) {
            ForEach(fractions, id: \.self) { fraction in
                Text("1/\(fraction) s").tag(fraction)
            }
            if !fractions.contains(chosen) {
                Text(chosen > 0 ? "1/\(chosen) s (not possible here: brought into range)" : "not set").tag(chosen)
            }
        }
        .padding(.leading, 14)
        if limits.isoRange.upperBound > limits.isoRange.lowerBound {
            VStack(alignment: .leading, spacing: 4) {
                Text(String(format: "ISO %.0f (this format: %.0f to %.0f)", iso, limits.isoRange.lowerBound, limits.isoRange.upperBound))
                Slider(value: $iso, in: limits.isoRange, step: 1)
            }
            .padding(.leading, 14)
        }
    }

    /// Exposure compensation for the automatic modes, in steps of 1/3 EV over the camera's range.
    @ViewBuilder
    private func compensation(_ limits: DirectCameraLimits) -> some View {
        let low = (limits.biasRange.lowerBound * 3).rounded(.up)
        let high = (limits.biasRange.upperBound * 3).rounded(.down)
        if high > low {
            VStack(alignment: .leading, spacing: 4) {
                Text(String(format: "Exposure compensation: %+.2f EV", bias))
                // In thirds, so that the steps are exact thirds and 0 is exactly 0.
                Slider(value: Binding(get: { (bias * 3).rounded() }, set: { bias = $0 / 3 }), in: low...high, step: 1)
            }
            .padding(.leading, 14)
        }
    }
}

/// The texts of the switches of the two methods and of recording depth.
enum SettingTexts {
    static let autoOwn = SettingAbout(title: "Compute after a recording", summary: "Starts by itself when a recording stops.",
        note: "On: the full result of \(MethodNames.own) is computed from the stored video as soon as a recording stops. Off: it is started from the recording's page. It never changes a result, only when it is computed.")
    static let joinRates = SettingAbout(title: "Two rates joined by the light", summary: "Dim stretches from a second run at half the rate; twice the time.",
        note: "The recording is computed twice, with every picture and with every second one, and the dim stretches (brightness under 30 for 4 s or more) are taken from the second. If more than a fifth of the recording is dim, every second picture is used throughout. Changes results. Measured: nearer to ARKit on the two recordings with a short dark stretch (25.3 against 29.5 cm, 10.5 against 11.4 cm); two recordings are not proof. Experiments start from this setting.")
    static let ownLoopClosing = SettingAbout(title: "Loop closing", summary: "A place seen again, at least 15 s apart, pulls the path together.",
        note: "After the path is computed, a place the camera comes back to is recognised and the drift between the two visits is spread over the path in between. Changes results. On by default: on EuRoC against real ground truth (5 runs each) the path with loop closing and the whole fit is 8.5 cm off on MH_01 and 3.9 cm on V1_01, against 26.6 and 17.0 cm without them (ORB-SLAM3: 7.1 and 3.5 cm). Against ARKit it neither helped nor hurt. Switch it off to judge plain odometry by the distance between start and end, as the course measures it. Experiments start from this setting.")
    static let measureReadout = SettingAbout(title: "Measure the readout time", summary: "How long this phone's camera takes to read a picture; slow.",
        note: "The camera reads a picture row by row. The odometry is run once per candidate readout time (fifteen runs) and the one with the most fitting points is kept for this phone. Rough, and several times the computing time. The better measurement is the whole fit's own, under Experiments.")
    static let correctReadout = SettingAbout(title: "Correct for it", summary: "Rays turned to one instant per picture with the value kept.",
        note: "With a readout time kept for this phone, every ray of a picture is turned by what the gyro measured over its row's time, so that all refer to one instant. Changes results. On the phones measured the readout takes 2 to 3 ms, too short to change a result that can be told from the spread between runs; leave it off unless the phone is turned fast.")
    static let ownScaledDecode = SettingAbout(title: "Small pictures from the decoder", summary: "The decoder makes the picture small, not the processor.",
        note: "The video decoder hands over each picture already at 240 rows, the size points are followed in, instead of the full picture (1440 rows) made smaller on the processor by averaging blocks of 6 x 6 pixels. Less work for the processor; the decoder smooths differently, so the pixels and the result change. Off: as everything was measured until 3 Dec 2026. Measured on a Mac only (3 Dec 2026, 8 recordings, ARKit as reference): 0.2 ms less per frame on the processor, 1 to 7 % less time in all; distance to ARKit (measured again on 4 Dec 2026 after the principal point fix) better on 4 recordings (0.54 to 0.38 m, 0.195 to 0.156 m, 0.067 to 0.061 m, 0.373 to 0.370 m), worse on 4 (0.048 to 0.060 m, 0.082 to 0.099 m, 0.0046 to 0.0060 m, 0.0026 to 0.0033 m). Not measured on a phone, where the processor's share may be larger. Experiments start from this setting.")
    static let ownTrackerVImage = SettingAbout(title: "Tracker with vImage", summary: "The tracker's picture work with Apple's Accelerate.",
        note: "The picture divided by its local brightness, its smaller copies and the strength of every corner are computed with Apple's Accelerate (vImage, vDSP) instead of plain loops; the points are followed as before. The same steps, but its sums come out in another order (single instead of double precision for the local brightness), so a third of the pixels differ in the last digits (at most 0.0001 of 255) and the result changes a little. Off: as everything was measured until 4 Dec 2026. Measured on a Mac only (4 Dec 2026, standard settings): the tracker 16 to 19 % faster (3 recordings: 3.4 to 3.9 ms per picture down to 2.7 to 3.3; corners 1.4 to 0.9 ms, local brightness 0.25 to 0.13 ms), the whole computation 11 to 13 % (2 recordings); the same corners in 99 % of the pictures (8 recordings). Distance to ARKit (8 recordings, measured again on 4 Dec 2026 after the principal point fix) nearer on 5 (6.7 to 6.4 cm, 5.1 to 5.0, 54.2 to 46.6, 32.4 to 25.4, 25.4 to 14.8), farther on 1 (8.2 to 8.9 cm), the same on 2: tiny changes grow through the odometry, so read this as chance, not as better. Not measured on a phone. Experiments start from this setting.")
    static let ownTrackerGPU = SettingAbout(title: "Points followed on the GPU", summary: "Pyramid and point search on the GPU, all points at once.",
        note: "The picture's pyramid and the search for every point, into the next picture and back (Lucas-Kanade), run on the GPU, all points at once; corners are found on the processor meanwhile. The same steps; only the sums over a patch are added in another order, so a point can land a hundred-thousandth of a pixel elsewhere and the result changes a little. Without a GPU, or if it fails, it falls back to the processor by itself; the timing says which ran. Off: as everything was measured until 4 Dec 2026. Measured on a Mac's GPU only, not a phone's (4 Dec 2026, standard settings): the tracker 35 to 40 % faster (3 recordings: 3.4 to 3.9 ms per picture down to 2.2 to 2.3), the whole computation 23 to 27 % (2 recordings); checking new corners takes longer (0.5 against 0.2 to 0.3 ms: a second trip to the GPU per picture). Against the processor on the same points and pictures (8 recordings, 3.4 million points followed): the pyramid identical, 97.8 % of the positions identical and the others a median 0.000008 pixels apart; 126 of 3.7 million decisions to keep or drop a point differ. Distance to ARKit (measured again on 4 Dec 2026 after the principal point fix) nearer on 3 recordings (5.1 to 5.0 cm, 32.4 to 30.9, 25.4 to 17.3), farther on 3 (6.7 to 7.1 cm, 8.2 to 8.9, 54.20 to 54.27), the same on 2: read as chance, since tiny changes grow through the odometry. Experiments start from this setting.")
    static let ownTrackerGPUCheckOnProcessor = SettingAbout(title: "New corners checked on the processor", summary: "With the GPU: new corners checked here, in the GPU's pyramid.",
        note: "Only with \"Points followed on the GPU\". A new corner is kept only if it can be followed into the picture before and back. On: that check runs on the processor, in the GPU's own pyramid read back from it (the same pixels as the processor's), several corners at a time after a recording, instead of a second trip to the GPU per picture. The same steps; the processor adds the sums over a patch in another order than the GPU, so now and then a corner is kept or dropped otherwise and the result changes a little. Off: as everything was measured until 4 Dec 2026. Measured on a Mac only (4 Dec 2026, 8 recordings, standard settings with \"Two rates joined by the light\"): checking new corners 0.11 to 0.41 ms per picture instead of 0.45 to 0.74, reading the pyramid back 0.03 to 0.17 ms more, the tracker 7 to 14 % faster, the whole computation 2 to 8 %. The result the same to the bit on the 4 shortest recordings; distance to ARKit 22.4 instead of 30.9 cm, 10.2 instead of 8.9, 30.2 instead of 17.3, 54.3 as before on the others: tiny changes grow through the odometry, so read this as chance. Not measured on a phone, nor while recording. Experiments start from this setting.")
    static let ownMountingCalibration = SettingAbout(title: "Camera turn from the recording", summary: "How the camera sits in the phone, found from the recording.",
        note: "\(MethodNames.own) is told how the camera is turned against the motion sensor. Off: from the known build of the iPhone, as always. On: found from the recording, as the camera delay and the offset of the motion sensor are (the gyro's turn over half a second against the turn the pictures show over the same half second; one more run of the odometry, about a second), and used only when trusted: at least 30 s of motion, turns about two axes, both halves of the recording within 1 degree, little left over. A hand-held phone mostly turns about one axis, and then it is not trusted and nothing changes; the estimate and why are in the log and summary.json either way. Measured (5 Dec 2026): on EuRoC, whose true mounting is known, 0.26 and 0.42 degrees off; a mounting turned by 3 degrees on purpose found to 0.13 degrees, and one turned by 90 degrees found; six iPhone recordings 0.6 to 3.8 degrees from the iPhone's, none trusted. Changes results only where trusted. Experiments start from this setting.")
    static let ownArkitReference = SettingAbout(title: "ARKit as reference", summary: "Up to three runs; the one nearest to ARKit is kept and sized to it.",
        note: "ARKit's path is always shown beside \(MethodNames.own)'s and measured against; this switch goes further. On: \(MethodNames.own) is computed up to three times (as standard, with every second picture, with a second draw), the run nearest to ARKit's path is kept and its size is set to ARKit's. More computing time; the result is marked ARKit-assisted and is no longer \(MethodNames.own)'s alone. Changes results, and is no measurement of the method: the run is chosen by the same ARKit it is then compared with. Numbers for the report come from runs with it off. Experiments always run once, without it. It needs a recording made with ARKit: a recording made with the camera only has no ARKit path and is computed once, as with the switch off.")
    static let ownDuringRecording = SettingAbout(title: "Compute during the recording", summary: "Points followed while recording; after the stop only the rest.",
        note: "On: while recording, \(MethodNames.own) follows the points in what is already recorded, a little behind and at low priority, so that the recording never waits for it (it pauses when the recorder leaves out a frame or the phone is hot). After the stop only what is left and the steps that need the whole recording remain: the camera delay, the odometry, the fit to the accelerometer, choosing a run by ARKit. Needs an input under \"Recording: computing during it\". With the video in pieces the result is the same, to the bit, as computed after the recording (checked on a Mac on 8 recordings, and with a stop in the middle of a piece, a busy processor, frames left out and a setting changed during the recording). With the camera's frames it is not: their pictures are those before the video compresses them (measured on a Mac on 5 recordings: the distance to ARKit 0.27 instead of 0.44 cm, 0.59 instead of 0.58, 7.8 instead of 6.9, 4.9 instead of 4.6, 8.2 instead of 9.5 cm; the paths 0.04 to 4.8 cm apart). With the video in pieces the run at every second picture follows the recording too: from the start with ARKit as reference, and with \"Two rates joined by the light\" once the recording turns dim (it then reads the recording from its start again until it has caught up); with the camera's frames it is computed after the stop. Measured on a Mac at the camera's pace (4 Dec 2026, 8 recordings, pieces): from the stop to the result 0.3 to 4.7 s instead of 0.4 to 19.9 s after the recording (2.5 min: 4.7 instead of 19.9 s; 2 min: 3.3 instead of 15.3 s; 46 s: 2.5 instead of 6.4 s; the dim 55 s one 1.7 instead of 4.8 s, but 7.6 s on a busy processor, when the run at every second picture had not caught up by the stop). Not measured on a phone. Off: everything after the recording, as until 4 Dec 2026.")
    static let autoOrbSlam3 = SettingAbout(title: "Run after a recording", summary: "Starts by itself after \(MethodNames.own) is through.",
        note: "On: ORB-SLAM3 is run on the stored video after a recording, once \(MethodNames.own) is through (two at once would only slow each other down). Off: it is started from the recording's page. It never changes a result.")
    static let orbDuringRecording = SettingAbout(title: "Compute during the recording", summary: "ORB-SLAM3 follows the recording; after the stop it finishes.",
        note: "On: while recording, ORB-SLAM3 follows what is already recorded, a little behind and at low priority, so that the recording never waits for it (it pauses when the recorder leaves out a frame or the phone is hot). After the stop only the rest of the video and ORB-SLAM3's end remain. It reads the video pieces if \"Video in pieces\" is on, else the camera's frames; with neither, it computes after the recording. It has to start before the recording is complete, so it starts with the camera delay and the camera's focal length known by then: with the pieces and \(MethodNames.own) computing during the recording too, \(MethodNames.own)'s delay from the first 14 to 16 s; else the delay kept on the phone (after 20 s with the pieces, at once with the camera's frames). Its result is used only if that delay is within 2 ms of the one \(MethodNames.own) finds for the whole recording and no setting changed; otherwise ORB-SLAM3 is computed after the recording as without this switch. Changes results. Given the same start, ORB-SLAM3 is handed exactly what it is handed after the recording (checked on a Mac on 8 recordings, every call compared, also with a busy processor and frames left out; the Swift port, started the same way, gives the same path to the bit (checked on 2 recordings, also with \"Intrinsics from the first seconds\")). But the start differs a little unless that switch is on (measured: delay 0.2 to 1.9 ms off, focal length up to 0.7 % off with the pieces, up to 1.4 % with the camera's frames), so the result differs too. Measured on a Mac at the camera's pace, with the pieces (Swift port, one run each, 5 Dec 2026): from the stop to ORB-SLAM3's result 3.9 s instead of 7.5 s (22 s recording) and 60 s instead of 74 s (2 min, mostly \(MethodNames.own)'s pass, which comes first); on a 55 s recording ORB-SLAM3 built no map either way. With the C++ (4 Dec 2026) and a busy processor it fell up to 50 s of video behind and was no faster. Not measured on a phone. If ORB-SLAM3 crashes while recording (the C++ did once in 33 runs after the recording on a Mac), the app ends with it; the recording is put into the list the next time the list is shown, as \"Recording N (recovered)\", with its video readable up to the last piece closed or, in one file, up to its last fragment of 2 s (checked on a Mac, the app killed 10 s into a recording: 474 of 593 pictures readable in one file, 475 to 476 in pieces; \(MethodNames.own) computes from them). With \"Run after a recording\" off, the result waits on disk until ORB-SLAM3 is started from the recording's page, also if the app ends meanwhile. Off: ORB-SLAM3 after the recording, as until 4 Dec 2026.")
    static let orbLoopClosing = SettingAbout(title: "Loop closing", summary: "ORB-SLAM3 corrects the path when it recognises a place.",
        note: "ORB-SLAM3's own loop closing and map merging. Off: plain odometry, so that the distance between the start and the end of a loop shows the drift. Changes results. The recording's page shows the other setting's start-to-end distance from the computation before, side by side.")
    static let orbEarlyIntrinsics = SettingAbout(title: "Intrinsics from the first seconds", summary: "After the recording too, started from its first 10 s, as while recording.",
        note: "ORB-SLAM3 is started with the camera's focal length and centre, and the frame and IMU spacing, as the middle of their values. While recording only the first seconds are there; after it, all are. On: both take the first 10 s (the work during the recording waits for them), so that with \"Compute during the recording\" and the video in pieces both give the same result to the bit, with the same camera delay. Needs the pieces while recording. Changes results a little. Off: the whole recording after it, as until 5 Dec 2026.")
    static let orbMountingCalibration = SettingAbout(title: "Camera turn from the recording", summary: "ORB-SLAM3 gets how the camera sits in the phone as found from the recording.",
        note: "ORB-SLAM3 is told how the camera is turned against the motion sensor. Off: from the known build of the iPhone, as always. On: as \(MethodNames.own) finds it from the recording (the gyro's turn over half a second against the turn the pictures show), if \(MethodNames.own) found it for this recording already (its setting \"Camera turn from the recording\", or under Experiments \"How the camera sits in the phone\"), else found now, which costs one more pass of following the points (a few seconds to a minute). It is given to ORB-SLAM3 only when trusted: at least 30 s of motion, turns about two axes, both halves of the recording within 1 degree. A hand-held phone mostly turns about one axis, and then it is not trusted and ORB-SLAM3 runs with the iPhone's as before; the estimate and why are in orbslam3_summary.json either way. A result computed while recording started with the iPhone's and is not used when the turn found differs. Measured (5 Dec 2026, \(MethodNames.own)): on EuRoC, whose true mounting is known, 0.26 and 0.42 degrees off; six iPhone recordings 0.6 to 3.8 degrees from the iPhone's, none trusted. Changes results only where trusted.")
    static let videoPieces = SettingAbout(title: "Video in pieces", summary: "The video written in pieces of 2 s, joined at the stop.",
        note: "Each piece can be read as soon as it is closed, so that a method computing during the recording follows it with the very pictures it reads afterwards. At the stop the pieces are joined into one rgb.mp4 without coding them again, and the join is checked sample by sample before the pieces are deleted (checked on a Mac on 8 recordings: every picture the same as in the pieces, also for ffmpeg, OpenCV and the Python importer); the app, its export and the Python importer see a recording as before. If the app ends after the stop but before the join, it is done when the recording is opened next. Only with room for 5 minutes of the video twice and 300 MB more at the record button (1.08 GB at 1920 x 1440 and 60 a second, from 1.17 to 1.26 MB a second measured on 8 recordings; else one file, as before). If the disk runs short while recording, the rest goes into one last piece; at the stop the join needs the pieces' size free once more and 300 MB, else the pieces stay as the video (the app, its export and the Python importer read them) until the recording is opened again with room. Each piece starts with a full picture, so the video differs from one written in one piece and results change a little (measured on a Mac on 8 recordings: the file 2 to 4 % larger; the distance to ARKit within what two encodings of one recording differ by, which is wider with pieces, e.g. 4.4 to 6.2 cm against 4.6 cm in one file). Not measured on a phone, where decoding pieces shares the video engine with the recording's encoder.")
    static let cameraFrames = SettingAbout(title: "Camera frames while recording", summary: "The methods take the camera's pictures, not the stored video.",
        note: "No pieces and no waiting for them: the pictures a method will take are made into its working image as they come from the camera, one at a time at low priority. They are the camera's own, before the video compresses them, so the result differs from computing after the recording (measured on a Mac, where the stand-in for the camera is the stored video itself, on 5 recordings: the distance to ARKit 0.27 instead of 0.44 cm, 0.59 instead of 0.58, 7.8 instead of 6.9, 4.9 instead of 4.6, 8.2 instead of 9.5 cm; 0.5 to 9 % more points followed per picture). A picture is left out when the work is behind; with more than 5 % of them left out, the result is computed after the recording as without this switch. With \"Video in pieces\" on too, the pieces give the result and the camera's frames are computed beside it (camera_frames_summary.json), to compare the two on one recording.")
    static let compressedDepth = SettingAbout(title: "Depth as compressed numbers", summary: "Millimetres packed with LZ4 instead of a PNG picture.",
        note: "Each LiDAR depth picture is stored as its 16-bit millimetres, packed with LZ4 after taking each value's difference to its left neighbour (file depth/000000.d16z), instead of as a 16-bit PNG. The millimetres are the same, checked on 1150 real depth pictures and on made-up values; only the file and the time to write it differ. Measured on a Mac (3 Dec 2026, 256 x 192 pictures): 0.3 ms to write instead of 2.2 ms, 40 kB instead of 28 kB per picture. Not measured on a phone yet. The app, its export and the Python importer read both.")
}

/// The settings as a sheet of their own, from the gear on the start page.
struct SettingsView: View {
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            SettingsPage()
                .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } } }
        }
    }
}

/// The settings page: from the start page's gear (SettingsView) and, pushed, from the
/// recording page's gear (its back button returns to the camera). What is recorded, then
/// one group per method (each with its own switches, so that each can be compared by itself),
/// the recording's page, and the values to experiment with.
struct SettingsPage: View {
    @AppStorage(ResultSettings.autoOwnKey) private var autoOwn = true
    @AppStorage(ResultSettings.autoOrbSlam3Key) private var autoOrbSlam3 = true
    @AppStorage(ResultSettings.loopClosingKey) private var loopClosing = true
    @AppStorage(ResultSettings.ownLoopClosingKey) private var ownLoopClosing = true
    @AppStorage(ResultSettings.joinRatesKey) private var joinRates = true
    @AppStorage(ResultSettings.measureReadoutKey) private var measureReadout = false
    @AppStorage(ResultSettings.correctReadoutKey) private var correctReadout = false
    @AppStorage(ResultSettings.orbSlam3EarlyIntrinsicsKey) private var orbEarlyIntrinsics = false
    @AppStorage(ResultSettings.orbSlam3MountingCalibrationKey) private var orbMountingCalibration = false
    @AppStorage(ResultSettings.ownMountingCalibrationKey) private var ownMountingCalibration = false
    @AppStorage(ResultSettings.arkitReferenceKey) private var arkitReference = false
    @AppStorage(PageSettings.comparePathsKey) private var comparePaths = true
    @AppStorage(PageSettings.videoFollowsKey) private var videoFollows = true
    @AppStorage(PageSettings.pointsOnVideoKey) private var pointsOnVideo = true
    @AppStorage(ResultSettings.ownScaledDecodeKey) private var ownScaledDecode = false
    @AppStorage(ResultSettings.ownTrackerVImageKey) private var ownTrackerVImage = false
    @AppStorage(ResultSettings.ownTrackerGPUKey) private var ownTrackerGPU = false
    @AppStorage(ResultSettings.ownTrackerGPUCheckOnProcessorKey) private var ownTrackerGPUCheckOnProcessor = false
    @AppStorage(ResultSettings.ownDuringRecordingKey) private var ownDuringRecording = false
    @AppStorage(ResultSettings.orbSlam3DuringRecordingKey) private var orbDuringRecording = false
    @State private var about: SettingAbout?

    var body: some View {
        Form {
                RecordingSettingsSections { about = $0 }
                // What is computed from it: one group per method, each with its own switches.
                // A switch that changes results is off unless measured to help, so that its
                // effect can be seen; the "i" says what was measured.
                Section(header: Text(ResultSettings.ownTitle),
                        footer: Text("The rolling shutter: " + (ResultSettings.readout.map { String(format: "kept for this phone %.1f ms.", 1000 * $0) } ?? "nothing measured on this phone yet."))) {
                    SettingToggle(about: SettingTexts.autoOwn, isOn: $autoOwn) { about = $0 }
                    SettingToggle(about: SettingTexts.ownDuringRecording, isOn: $ownDuringRecording) { about = $0 }
                    SettingToggle(about: SettingTexts.joinRates, isOn: $joinRates) { about = $0 }
                    SettingToggle(about: SettingTexts.ownLoopClosing, isOn: $ownLoopClosing) { about = $0 }
                    SettingToggle(about: SettingTexts.ownScaledDecode, isOn: $ownScaledDecode) { about = $0 }
                    SettingToggle(about: SettingTexts.ownTrackerVImage, isOn: $ownTrackerVImage) { about = $0 }
                    SettingToggle(about: SettingTexts.ownTrackerGPU, isOn: $ownTrackerGPU) { about = $0 }
                    SettingToggle(about: SettingTexts.ownTrackerGPUCheckOnProcessor, isOn: $ownTrackerGPUCheckOnProcessor) { about = $0 }
                    SettingToggle(about: SettingTexts.ownMountingCalibration, isOn: $ownMountingCalibration) { about = $0 }
                    SettingToggle(about: SettingTexts.ownArkitReference, isOn: $arkitReference) { about = $0 }
                    SettingToggle(about: SettingTexts.measureReadout, isOn: $measureReadout) { about = $0 }
                    SettingToggle(about: SettingTexts.correctReadout, isOn: $correctReadout) { about = $0 }
                }
                if orbSlamAvailable {
                    // ORB-SLAM3 is our plain 1:1 Swift port (OrbSlamSwift/, README.md there): no C++ is
                    // left in the app, and the port runs as ORB-SLAM3 is, with no options of its own.
                    Section(header: Text(ResultSettings.orbSlam3Title),
                            footer: Text("ORB-SLAM3 as it is (commit 4452a3c), translated to Swift. It runs ORB-SLAM3's threads one after another in a fixed order, so it gives the same result every time, and it adds guards where the C++ would crash, hang or read undefined memory. Its few other differences from the C++ are listed in the port's README (OrbSlamSwift/README.md).")) {
                        SettingToggle(about: SettingTexts.autoOrbSlam3, isOn: $autoOrbSlam3) { about = $0 }
                        SettingToggle(about: SettingTexts.orbDuringRecording, isOn: $orbDuringRecording) { about = $0 }
                        SettingToggle(about: SettingTexts.orbEarlyIntrinsics, isOn: $orbEarlyIntrinsics) { about = $0 }
                        SettingToggle(about: SettingTexts.orbLoopClosing, isOn: $loopClosing) { about = $0 }
                        SettingToggle(about: SettingTexts.orbMountingCalibration, isOn: $orbMountingCalibration) { about = $0 }
                    }
                }
                Section(header: Text("Results: a recording's page"),
                        footer: Text("The other engines' paths in the map, a mark on the path for the moment the video shows, and the map's points drawn on the video.")) {
                    Toggle("Other paths in the map", isOn: $comparePaths)
                    Toggle("Video follows the path", isOn: $videoFollows)
                    Toggle("Map points on the video", isOn: $pointsOnVideo)
                }
                // What can be tried
                Section(header: Text("Experiments"),
                        footer: Text("The values inside \(MethodNames.own). They never change the standard result. To run one, open a recording and tap \"Try other settings\": the run is computed with what is changed here and shown beside the others. \"Cameras of this phone\" lists every camera, its formats and what ARKit offers, to share as JSON; it records nothing.")) {
                    NavigationLink {
                        AdvancedSettingsView()
                    } label: {
                        HStack {
                            Text("Values of the pipeline")
                            Spacer()
                            let n = Tuning.changed.count
                            Text(n == 0 ? "standard" : "\(n) changed").foregroundStyle(.secondary)
                        }
                    }
                    NavigationLink("Cameras of this phone") {
                        CameraProbeView()
                    }
                }
                Section {
                    NavigationLink("About & Licenses") {
                        InformationView(inSheet: false)
                    }
                }
            }
            .scrollContentBackground(.hidden)
            .background(Color.appBackground.ignoresSafeArea())
            .tint(Color.appAccentFill)
            .navigationTitle("Settings")
            .navigationBarTitleDisplayMode(.inline)
            .settingAboutSheet($about)
    }
}

/// The values of our own odometry that can be tried out (Guidance/Tuning.swift). What is
/// changed is listed first; a set of values can be chosen to start from; the values follow
/// by stage of the pipeline, each on one line, with what was measured behind its "i".
/// `hasDepth` and `hasArkit` say what the recording it was opened for can do (nil: not known).
struct AdvancedSettingsView: View {
    var onDone: (() -> Void)?
    var hasDepth: Bool?
    var hasArkit: Bool?
    @State private var resets = 0
    @State private var tick = 0            // counted up with every change, so that the list looks again
    @State private var search = ""
    // In the simulator a group can be opened from outside, to look at it (P2V_PREVIEW_VALUES=<group>).
    @State private var open: Set<String> = Set([ProcessInfo.processInfo.environment["P2V_PREVIEW_VALUES"]].compactMap { $0 })
    @State private var about: TuningItem?
    @State private var replaced: String?

    /// In the simulator: only the group opened from outside, so that it fits a screenshot.
    private static let previewOneGroup = ProcessInfo.processInfo.environment["P2V_PREVIEW_VALUES"] != nil

    private func possible(_ preset: Tuning.Preset) -> Bool {
        !(preset.needsDepth && hasDepth == false) && !(preset.needsArkit && hasArkit == false)
    }

    var body: some View {
        let changed = Tuning.changed
        let active = Tuning.activePreset
        let wanted = search.trimmingCharacters(in: .whitespaces).lowercased()
        return Form {
            Section(header: Text(changed.isEmpty ? "Changed" : "Changed (\(changed.count))"),
                    footer: Text(replaced ?? (changed.isEmpty ? "Everything is at the standard. Change a value below or start from a set."
                                                               : "The next run on a recording's Experiments page is computed with these."))) {
                ForEach(changed) { item in
                    HStack {
                        VStack(alignment: .leading, spacing: 1) {
                            Text(item.title)
                            Text("standard: " + item.text(Tuning.standard(item))).font(.footnote).foregroundStyle(.secondary)
                        }
                        Spacer()
                        Text(item.text(Tuning.value(item))).monospacedDigit().fontWeight(.semibold)
                        Button {
                            Tuning.reset(item)
                            replaced = nil
                            resets += 1
                        } label: { Image(systemName: "arrow.uturn.backward.circle") }
                            .buttonStyle(.borderless)
                            .accessibilityLabel("Back to the standard: \(item.title)")
                    }
                }
                if !changed.isEmpty {
                    Button("Back to the standard values", role: .destructive) {
                        Tuning.reset()
                        replaced = nil
                        resets += 1
                    }
                }
            }
            Section(footer: Text(active?.note ?? "A set of values to begin with. It replaces what is changed now.")) {
                Menu {
                    ForEach(Tuning.presets, id: \.name) { preset in
                        Button {
                            let before = Tuning.changed.count
                            Tuning.use(preset)
                            replaced = before > 0 ? "\"\(preset.name)\" replaced the \(before) value\(before == 1 ? "" : "s") changed before." : nil
                            resets += 1
                        } label: {
                            if active?.name == preset.name { Label(preset.name, systemImage: "checkmark") }
                            else if !possible(preset) {
                                // As on the Experiments page: what is missing is ARKit's recording when it is not one.
                                Text(preset.name + (!preset.needsDepth ? " (needs a recording made with ARKit)"
                                                    : hasArkit == false ? " (needs LiDAR depth recorded with ARKit)" : " (needs LiDAR depth)"))
                            }
                            else { Text(preset.name) }
                        }
                        .disabled(!possible(preset))
                    }
                } label: {
                    HStack {
                        Text("Start from").foregroundStyle(Color.primary)
                        Spacer()
                        Text(active?.name ?? (changed.isEmpty ? "Standard" : "Own choice")).foregroundStyle(.secondary)
                        Image(systemName: "chevron.up.chevron.down").font(.footnote).foregroundStyle(.secondary)
                    }
                }
            }
            if wanted.isEmpty {
                ForEach(Tuning.groups.filter { open.isEmpty || !AdvancedSettingsView.previewOneGroup || open.contains($0) }, id: \.self) { group in
                    let items = Tuning.items.filter { $0.group == group }
                    let count = items.filter { item in changed.contains { $0.id == item.id } }.count
                    Section {
                        DisclosureGroup(isExpanded: Binding(get: { open.contains(group) },
                                                            set: { if $0 { open.insert(group) } else { open.remove(group) } })) {
                            ForEach(items) { item in
                                TuningRow(item: item, tick: tick, changedNow: { tick += 1; replaced = nil }, showAbout: { about = item })
                            }
                        } label: {
                            HStack {
                                Text(group).font(.headline)
                                Spacer()
                                Text(count > 0 ? "\(count) changed" : "\(items.count) values")
                                    .font(.subheadline).foregroundStyle(count > 0 ? Color.accentColor : Color.secondary)
                            }
                        }
                    }
                }
            } else {
                let found = Tuning.items.filter { $0.title.lowercased().contains(wanted) || $0.summary.lowercased().contains(wanted) }
                Section(header: Text(found.isEmpty ? "Nothing found" : "Found")) {
                    ForEach(found) { item in
                        TuningRow(item: item, tick: tick, changedNow: { tick += 1; replaced = nil }, showAbout: { about = item })
                    }
                }
            }
            Section(footer: Text("The word beside a value says what the measurements found; the \"i\" opens them. A note in orange says where the value set now is known to make things worse. That is allowed: seeing it happen is the point.")) {
                EmptyView()
            }
        }
        .id(resets)
        .searchable(text: $search, placement: .navigationBarDrawer(displayMode: .automatic), prompt: "Find a value")
        .navigationTitle("Values of the pipeline")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar {
            if let onDone = onDone { ToolbarItem(placement: .confirmationAction) { Button("Done", action: onDone) } }
        }
        .sheet(item: $about) { item in
            NavigationStack { TuningDetail(item: item, onDone: { about = nil }) }
                .presentationDetents([.medium, .large])
        }
    }
}

/// One value on one line: its name and control, a line on what it does, what was found.
private struct TuningRow: View {
    let item: TuningItem
    let tick: Int
    let changedNow: () -> Void
    let showAbout: () -> Void
    @AppStorage private var value: Double

    init(item: TuningItem, tick: Int, changedNow: @escaping () -> Void, showAbout: @escaping () -> Void) {
        self.item = item
        self.tick = tick
        self.changedNow = changedNow
        self.showAbout = showAbout
        _value = AppStorage(wrappedValue: Tuning.standard(item), item.key)
    }

    var body: some View {
        let standard = Tuning.isStandard(item, value)
        let active = Tuning.isActive(item)
        return VStack(alignment: .leading, spacing: 4) {
            Group {
                switch item.kind {
                case .toggle:
                    Toggle(isOn: Binding(get: { value > 0 }, set: { value = $0 ? 1 : 0; changedNow() })) { title(standard) }
                case .number(let range, let step, _):
                    Stepper(value: Binding(get: { value },
                                           set: { value = (min(max(($0 / step).rounded() * step, range.lowerBound), range.upperBound) * 1e6).rounded() / 1e6; changedNow() }),
                            in: range, step: step) {
                        HStack {
                            title(standard)
                            Spacer()
                            Text(item.text(value)).monospacedDigit().foregroundStyle(standard ? .secondary : .primary)
                                .fontWeight(standard ? .regular : .semibold)
                        }
                    }
                }
            }
            .disabled(!active)
            HStack(alignment: .firstTextBaseline, spacing: 6) {
                Text(active ? item.summary : (Tuning.needsText(item) ?? "") + " " + item.summary)
                    .font(.footnote).foregroundStyle(.secondary)
                    .frame(maxWidth: .infinity, alignment: .leading)
                FindingBadge(finding: item.finding)
                Button(action: showAbout) { Image(systemName: "info.circle") }
                    .buttonStyle(.borderless)
                    .accessibilityLabel("About \(item.title)")
            }
            if active, let warning = item.warn(value) { WarningLabel(warning) }
        }
        .padding(.vertical, 2)
        .padding(.leading, item.needs == nil ? 0 : 14)
    }

    /// The name, with a dot where the value is not the standard.
    private func title(_ standard: Bool) -> some View {
        HStack(spacing: 6) {
            if !standard { Circle().fill(Color.accentColor).frame(width: 7, height: 7).accessibilityLabel("changed") }
            Text(item.title)
        }
    }
}

/// Everything about one value: what it does, what was measured, what it needs.
private struct TuningDetail: View {
    let item: TuningItem
    let onDone: () -> Void

    var body: some View {
        let value = Tuning.value(item)
        return ScrollView {
            VStack(alignment: .leading, spacing: 14) {
                KeyValueCard(rows: [DetailRow(label: "Set now", value: item.text(value)),
                                    DetailRow(label: "Standard", value: item.text(Tuning.standard(item))),
                                    DetailRow(label: "Stage", value: item.group)])
                Text(item.note).fixedSize(horizontal: false, vertical: true)
                VStack(alignment: .leading, spacing: 6) {
                    FindingBadge(finding: item.finding)
                    Text(item.finding.words).font(.subheadline).foregroundStyle(.secondary).fixedSize(horizontal: false, vertical: true)
                }
                if let warning = item.warn(value) { WarningLabel(warning) }
                if let id = item.needs, let parent = Tuning.item(id) {
                    Label("Does nothing unless \"\(parent.title)\" is \(parent.id == "distortionK1" ? "set" : "on").", systemImage: "link")
                        .font(.footnote).foregroundStyle(.secondary)
                }
                if ["loopClosing", "joinRates", "scaledDecode", "trackerVImage", "trackerGPU", "trackerGPUCheckOnProcessor", "assumedDelay"].contains(item.id) {
                    Label(item.id == "assumedDelay" ? "Its standard is the delay kept for this phone from the last result."
                                                    : "Its standard follows the switch of the same name in the settings.",
                          systemImage: "gearshape")
                        .font(.footnote).foregroundStyle(.secondary)
                }
            }
            .frame(maxWidth: .infinity, alignment: .leading)
            .padding(16)
        }
        .navigationTitle(item.title)
        .navigationBarTitleDisplayMode(.inline)
        .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done", action: onDone) } }
    }
}

/// What the app is, how recordings leave the phone, and the licences (the "i" on the start page).
struct InformationView: View {
    @Environment(\.dismiss) private var dismiss
    /// The name the phone shows for the app, also in the Files app.
    private let appName = Bundle.main.object(forInfoDictionaryKey: "CFBundleDisplayName") as? String ?? "this app"

    /// Shown in its own sheet with a Done button; false where it is pushed (Settings > About & Licenses).
    var inSheet = true

    var body: some View {
        if inSheet {
            NavigationStack {
                content.toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } } }
            }
        } else {
            content
        }
    }

    private var content: some View {
            ScrollView {
                VStack(alignment: .leading, spacing: 10) {
                    #if STORE_BUILD
                    Text("""
This app records video, camera intrinsics and motion sensor data on any iPhone, and computes the camera's path and a map of the scene on the phone: while recording, and at full quality afterwards. It does so with its own method, Our VIO (visual-inertial odometry aided by the phone's rotation, no LiDAR and no calibration needed). On iPhones with a LiDAR scanner it can also record depth.
""")
                    #else
                    Text("""
This app records video, camera intrinsics and motion sensor data on any iPhone, and computes the camera's path and a map of the scene on the phone: while recording, and at full quality afterwards. It does so with its own method, Our VIO (visual-inertial odometry aided by the phone's rotation, no LiDAR and no calibration needed), and with ORB-SLAM3 to compare. On iPhones with a LiDAR scanner it can also record depth.
""")
                    #endif
                    heading("Getting recordings off the phone")
                    Text("""
1. Export: open a recording and tap the export button at the top. Choose what to include and the format, then send it by AirDrop or mail, or save it to Files.

2. Files app: Browse > On My iPhone > \(appName). Each recording is one folder.

3. By cable: on a Mac, Finder > your iPhone > Files > \(appName). On Windows, the Apple Devices app.
""")
                    #if !STORE_BUILD
                    heading("Licence and source code")
                    Text("""
This app is free software under the GNU General Public License, version 3 (GPLv3): you may run, study, share and change it under the terms of that licence. It comes without any warranty. Its source code is published at the first link below.

It includes ORB-SLAM3 (GPLv3), which includes DBoW2 and g2o (BSD licences).
""")
                    link("Source code of this app", "https://github.com/BeneJung/phonevio-ios")
                    link("The GPLv3", "https://www.gnu.org/licenses/gpl-3.0.html")
                    link("ORB-SLAM3", "https://github.com/UZ-SLAMLab/ORB_SLAM3")
                    #endif
                    heading("Stray Scanner")
                    Text(InformationView.strayParts)
                    link("Stray Scanner", "https://github.com/StrayRobots/scanner")
                    heading("Disclaimer")
                    Text("This application is provided as is.\nIn no event shall the authors or copyright holders be liable for any claim, damages or other liability arising from using, or in connection with using the software.")
                }
                .frame(maxWidth: .infinity, alignment: .leading)
                .padding(16)
            }
            .background(Color.appBackground.ignoresSafeArea())
            .navigationTitle("About & Licenses")
            .navigationBarTitleDisplayMode(.inline)
    }

    /// What still comes from Stray Scanner, and its MIT notice, which must travel with it. Shorten
    /// the list as parts are replaced; when none is left, the section goes.
    static let strayParts = """
These parts of the app come from Stray Scanner by Stray Robots, changed and extended for this app: the recording screen's controller and layout, the drawing of the camera picture (renderer and Metal shaders), and the writers that store a recording (video, depth, confidence, motion sensors, camera poses and intrinsics). Everything else, including the look of the app, the list of recordings and the record button, is our own. Stray Scanner's licence:

Copyright 2023 Stray Robots, Inc.

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
"""

    private func heading(_ text: String) -> some View {
        Text(text)
            .font(.title3)
            .fontWeight(.bold)
            .padding(.top, 14)
    }

    @ViewBuilder
    private func link(_ text: String, _ destination: String) -> some View {
        if let url = URL(string: destination) {
            Link(text, destination: url).padding(.vertical, 4)
        }
    }
}

struct InformationView_Previews: PreviewProvider {
    static var previews: some View {
        InformationView()
    }
}
