//
//  InformationView.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 2/28/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//

import SwiftUI
import ARKit

/// What can be changed about the look of the recording screen. One component, shown in
/// the settings and on the recording screen itself (its "View" button), so the two can
/// never differ. Changes take effect at once.
struct AppearanceSettings: View {
    @AppStorage(MapPointsUserDefaultsKey) private var mapPoints = true
    @AppStorage(LidarDepthUserDefaultsKey) private var lidarDepth = false
    @AppStorage(DepthOverlayUserDefaultsKey) private var overlay = 0.45

    var body: some View {
        Toggle("Map points in the camera picture", isOn: $mapPoints)
        if lidarDepth && ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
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

    static let footer = "Map points: the points the camera follows are drawn where they are in the picture, also before recording: small and white at first, green once they have a place in the map. Moving the phone sideways gives them one. The depth slider is there when LiDAR depth is recorded: from the camera picture alone to the depth alone."
}

/// The same controls as a page of their own, for the recording screen.
struct AppearanceSheet: View {
    let onDone: () -> Void

    var body: some View {
        NavigationView {
            Form {
                Section(footer: Text(AppearanceSettings.footer)) { AppearanceSettings() }
            }
            .navigationBarTitle("View", displayMode: .inline)
            .navigationBarItems(trailing: Button("Done", action: onDone))
        }
        .navigationViewStyle(StackNavigationViewStyle())
    }
}

/// The settings, on a page of their own (the gear on the start page).
struct SettingsView: View {
    @Environment(\.presentationMode) private var presentationMode
    @AppStorage(ResultSettings.autoOwnKey) private var autoOwn = true
    @AppStorage(ResultSettings.autoOrbSlam3Key) private var autoOrbSlam3 = true
    @AppStorage(ResultSettings.loopClosingKey) private var loopClosing = true
    @AppStorage(ResultSettings.ownLoopClosingKey) private var ownLoopClosing = false
    @AppStorage(ResultSettings.keepYoungMapsKey) private var keepYoungMaps = true
    @AppStorage(ResultSettings.arkitReferenceKey) private var arkitReference = false
    @AppStorage(LidarDepthUserDefaultsKey) private var lidarDepth = false
    @AppStorage(CameraLockUserDefaultsKey) private var cameraLock = 0

    var body: some View {
        NavigationView {
            Form {
                Section(header: Text("Camera"),
                        footer: Text("Locked: the lens stays where autofocus left it when the recording starts, so the camera's geometry does not change on the way. Leave it locked unless you move between very near and far scenes. Automatic: the lens keeps refocusing, which makes the path less exact.")) {
                    Picker("Focus while recording", selection: $cameraLock) {
                        Text("Locked").tag(CameraLock.focus.rawValue)
                        Text("Locked, exposure too").tag(CameraLock.focusAndExposure.rawValue)
                        Text("Automatic").tag(CameraLock.off.rawValue)
                    }
                }
                if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
                    Section(header: Text("While recording"),
                            footer: Text("Off: video, camera intrinsics and motion sensors only, as on an iPhone without LiDAR. On: depth and confidence images are stored as well, and the screen shows the depth as colour over the camera picture. Path and map on this phone never use the depth.")) {
                        Toggle("Record LiDAR depth", isOn: $lidarDepth)
                    }
                }
                Section(header: Text("Recording screen"), footer: Text(AppearanceSettings.footer)) {
                    AppearanceSettings()
                }
                Section(header: Text("After a recording"),
                        footer: Text("On: starts by itself when a recording stops. Off: started with a button on the result page. Both can also be run later from a recording's page.")) {
                    Toggle("Compute the full result", isOn: $autoOwn)
                    if orbSlamAvailable {
                        Toggle("Run ORB-SLAM3", isOn: $autoOrbSlam3)
                    }
                }
                Section(header: Text("Our own odometry"),
                        footer: Text("On: after the recording, places the camera came back to are looked for, and the drift between the two visits is spread over the path in between. It needs the same view of a place twice, at least 15 seconds apart, and finds few so far. Off: plain odometry.")) {
                    Toggle("Loop closing", isOn: $ownLoopClosing)
                }
                if orbSlamAvailable {
                    Section(header: Text("ORB-SLAM3"),
                            footer: Text("On: when the camera comes back to a place it has seen, the path is corrected. Off: plain odometry; after a walk back to the start, the distance between start and end shows the drift.")) {
                        Toggle("Loop closing", isOn: $loopClosing)
                    }
                    Section(footer: Text("On: ORB-SLAM3 keeps a map it has just started when it loses the picture for a moment or the phone is held still, so it has a path for most of a recording. Off: as ORB-SLAM3 is published; it then starts over each time and often has a path only for the last part. With it on, a result can be wrong in size; the result page says so when the path jumps.")) {
                        Toggle("Keep a map once started", isOn: $keepYoungMaps)
                    }
                }
                Section(header: Text("ARKit as reference"),
                        footer: Text("ARKit is Apple's own odometry. It runs while recording, and its path is always shown on a page of its own beside our results. Off: our own odometry and ORB-SLAM3 work without it, and the result page only says how far each is from ARKit's path. On: each is computed several times, the run nearest to ARKit's path is kept and its size is set to ARKit's. That takes about three times as long, and the result is marked ARKit-assisted: it is no longer the engine's own.")) {
                    Toggle("Use ARKit as reference", isOn: $arkitReference)
                }
            }
            .navigationBarTitle("Settings", displayMode: .inline)
            .navigationBarItems(trailing: Button("Done") { presentationMode.wrappedValue.dismiss() })
        }
        .navigationViewStyle(StackNavigationViewStyle())
    }
}

struct InformationView: View {
    let paddingLeftRight: CGFloat = 15
    let paddingTextTop: CGFloat = 10
    var body: some View {
        ZStack {
            Color("BackgroundColor").ignoresSafeArea()
            ScrollView {
            VStack(alignment: .leading) {
                Text("About This App").font(.title)
                    .fontWeight(.bold)
                Group {
                bodyText("""
This app records video, camera intrinsics and motion sensor data on any iPhone, and computes the camera's path and a map of the scene on the phone: while recording, and at full quality afterwards. On iPhones with a LiDAR scanner it can also record depth.

It is a fork of Stray Scanner, made for the mini-project "Zero-friction VIO/SLAM from any smartphone" (Vision Algorithms for Mobile Robotics, University of Zurich).
""")

                heading("Transfering Datasets To Your Desktop Computer")
                
                bodyText("""
The recorded datasets can be exported in several ways:

1. Share directly from the app: Tap "Export" inside any recording, choose what to export and in which format, and send it via AirDrop, email, or save it to Files.

2. Connect your device with the lightning cable:
   • On Mac, access files through Finder sidebar > your device > "Files" tab > Stray Scanner
   • On Windows, access files through iTunes
   • Drag folders to your desired location (one folder per dataset)

3. Use the Files app: Browse > On My iPhone > Stray Scanner, then export to another app or iCloud drive.
""")
}
                Group {
                heading("Licence and Source Code")
                bodyText("""
This app is free software under the GNU General Public License, version 3 (GPLv3): you may run, study, share and change it under the terms of that licence. It comes without any warranty. Its source code is published at the first link below.

It builds on Stray Scanner by Stray Robots (MIT licence) and on ORB-SLAM3 (GPLv3), which includes DBoW2 and g2o (BSD licences).
""")
                link(text: "Source code of this app", destination: "https://github.com/BeneJung/phone2vio-ios")
                link(text: "The GPLv3", destination: "https://www.gnu.org/licenses/gpl-3.0.html")
                link(text: "Stray Scanner", destination: "https://github.com/StrayRobots/scanner")
                link(text: "ORB-SLAM3", destination: "https://github.com/UZ-SLAMLab/ORB_SLAM3")

                }
                Group {
                heading("Disclaimer")
                bodyText("This application is provided as is.\nIn no event shall the authors or copyright holders be liable for any claim, damages or other liability arising from using, or in connection with using the software.")
                Spacer()
                }
            }.padding(.all, paddingLeftRight)
            }
            .frame(minWidth: 0, maxWidth: .infinity, maxHeight: .infinity, alignment: .topLeading)
        
        }
    }
    
    private func heading(_ text: String) -> some View {
        Text(text)
            .font(.title3)
            .fontWeight(.bold)
            .padding(.top, 20)
    }
    
    private func bodyText(_ text: String) -> some View {
        Text(text)
            .font(.body)
            .multilineTextAlignment(.leading)
            .lineSpacing(1.25)
            .padding(.top, paddingTextTop)
    }
    
    private func link(text: String, destination: String) -> some View {
        Text(text)
            .font(.body)
            .foregroundColor(Color.blue)
            .padding(.top, paddingTextTop)
            .onTapGesture {
                let url = URL.init(string: destination)
                guard let destinationUrl = url else { return }
                UIApplication.shared.open(destinationUrl)
            }
    }
}

struct InformationView_Previews: PreviewProvider {
    static var previews: some View {
        InformationView()
    }
}
