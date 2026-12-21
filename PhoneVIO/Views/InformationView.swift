//
//  InformationView.swift
//  PhoneVIO
//
//  The settings (the gear on the start page and on the recording page) and About & Licenses.
//

import SwiftUI

/// The one setting: loop closing. (Whether the tracked points are drawn is the switch over the
/// camera picture on the recording page.) Everything else is fixed at what measured best (focus held while recording, every
/// picture, ...; docs/OWN_VIO.md). Pushed from the start page.
struct SettingsPage: View {
    @AppStorage(ResultSettings.ownLoopClosingKey) private var loopClosing = true

    @AppStorage(DotFadeInUserDefaultsKey) private var fadeIn = false
    @AppStorage(DotGyroUserDefaultsKey) private var followGyro = true
    @AppStorage(DotMinFramesUserDefaultsKey) private var minFrames = 3

    var body: some View {
        Form {
            Section(header: Text("Tracked points")) {
                Toggle("Fade in new points", isOn: $fadeIn)
                Toggle("Move points with the gyro", isOn: $followGyro)
                Stepper("Show after \(minFrames) frame\(minFrames == 1 ? "" : "s")", value: $minFrames, in: 1...15)
            }
            Section(header: Text(MethodNames.own),
                    footer: Text("On: when the camera comes back to a place, the path is corrected. Off: plain odometry, so the gap between the start and the end of a loop shows the drift.")) {
                Toggle("Loop closing", isOn: $loopClosing)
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
    }
}

/// What the app is, how recordings leave the phone, and the licences.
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
                    Text("""
This app records video, camera intrinsics and motion sensor data on any iPhone, and computes the camera's path and a map of the scene on the phone: while recording, and at full quality afterwards. It does so with its own method, Our VIO (visual-inertial odometry aided by the phone's rotation, no LiDAR and no calibration needed).
""")
                    heading("Getting recordings off the phone")
                    Text("""
1. Export: open a recording and tap the export button at the top. Choose what to include and the format, then send it by AirDrop or mail, or save it to Files.

2. Files app: Browse > On My iPhone > \(appName). Each recording is one folder.

3. By cable: on a Mac, Finder > your iPhone > Files > \(appName). On Windows, the Apple Devices app.
""")
                    heading("Licence and source code")
                    Text("""
This app is free software under the GNU General Public License, version 3 (GPLv3): you may run, study, share and change it under the terms of that licence. It comes without any warranty.
""")
                    link("Source code of this app", "https://github.com/BeneJung/phonevio-ios")
                    link("The GPLv3", "https://www.gnu.org/licenses/gpl-3.0.html")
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
These parts of the app come from Stray Scanner by Stray Robots, changed and extended for this app: the recording screen's controller and layout, the drawing of the camera picture (renderer and Metal shaders), and the writers that store a recording (video, motion sensors, camera poses and intrinsics). Stray Scanner's licence:

Copyright 2023 Stray Robots, Inc.

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
"""

    private func heading(_ text: String) -> some View {
        Text(text)
            .textFont(.symbol)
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
