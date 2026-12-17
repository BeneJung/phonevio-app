//
//  InformationView.swift
//  PhoneVIO
//
//  The settings (the gear on the start page) and what the app is (the "i").
//  Based on Stray Scanner's page by Kenneth Blomqvist (Stray Robots, 2021).
//

import SwiftUI

/// The two settings: whether the tracked points are drawn on the camera picture, and loop
/// closing. Everything else is fixed at what measured best (focus held while recording, every
/// picture, ...; docs/OWN_VIO.md).
struct SettingsView: View {
    @Environment(\.dismiss) private var dismiss
    @AppStorage(MapPointsUserDefaultsKey) private var mapPoints = true
    @AppStorage(ResultSettings.ownLoopClosingKey) private var loopClosing = true

    var body: some View {
        NavigationStack {
            Form {
                Section(footer: Text("White dots: points being followed. Green: points in the map (move sideways to add them).")) {
                    Toggle("Show tracked points", isOn: $mapPoints)
                }
                Section(footer: Text("On: when the camera comes back to a place, the path is corrected. Off: plain odometry, so the gap between the start and the end of a loop shows the drift.")) {
                    Toggle("Loop closing", isOn: $loopClosing)
                }
            }
            .navigationTitle("Settings")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } } }
        }
    }
}

/// What the app is, how recordings leave the phone, and the licences.
struct InformationView: View {
    @Environment(\.dismiss) private var dismiss
    /// The name the phone shows for the app, also in the Files app.
    private let appName = Bundle.main.object(forInfoDictionaryKey: "CFBundleDisplayName") as? String ?? "this app"

    var body: some View {
        NavigationStack {
            ScrollView {
                VStack(alignment: .leading, spacing: 10) {
                    Text("""
This app records video, camera intrinsics and motion sensor data on any iPhone and computes the camera's path and a map of the scene on the phone, with its own method, Our VIO (visual-inertial odometry aided by the phone's rotation; no calibration needed). ARKit's own path is recorded beside it to compare with.

It is a fork of Stray Scanner, made for the mini-project "Zero-friction VIO/SLAM from any smartphone" (Vision Algorithms for Mobile Robotics, University of Zurich).
""")
                    heading("Getting recordings off the phone")
                    Text("""
1. Export: open a recording and tap the export button at the top, then send it by AirDrop or mail, or save it to Files.

2. Files app: Browse > On My iPhone > \(appName). Each recording is one folder.

3. By cable: on a Mac, Finder > your iPhone > Files > \(appName). On Windows, the Apple Devices app.
""")
                    heading("Licence and source code")
                    Text("""
This app is free software under the GNU General Public License, version 3 (GPLv3): you may run, study, share and change it under the terms of that licence. It comes without any warranty. It builds on Stray Scanner by Stray Robots (MIT licence).
""")
                    link("Source code of this app", "https://github.com/BeneJung/phonevio-ios")
                    link("The GPLv3", "https://www.gnu.org/licenses/gpl-3.0.html")
                    link("Stray Scanner", "https://github.com/StrayRobots/scanner")
                    heading("Disclaimer")
                    Text("This application is provided as is.\nIn no event shall the authors or copyright holders be liable for any claim, damages or other liability arising from using, or in connection with using the software.")
                }
                .frame(maxWidth: .infinity, alignment: .leading)
                .padding(16)
            }
            .background(Color("BackgroundColor").ignoresSafeArea())
            .navigationTitle("About")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } } }
        }
    }

    private func heading(_ text: String) -> some View {
        Text(text).font(.title3).fontWeight(.bold).padding(.top, 14)
    }

    @ViewBuilder
    private func link(_ text: String, _ destination: String) -> some View {
        if let url = URL(string: destination) {
            Link(text, destination: url).padding(.vertical, 4)
        }
    }
}
