//
//  NewSession.swift
//  PhoneVIO
//
//  The camera page, opened from the list by "New recording". The page itself is a UIKit
//  controller (RecordSessionViewController); it closes itself once a recording is saved.
//

import SwiftUI

/// The camera page's controller in SwiftUI.
struct RecordingCamera: UIViewControllerRepresentable {
    @Environment(\.dismiss) private var dismiss
    /// The gear, before a recording: the settings page is pushed over the camera.
    var openSettings: () -> Void = {}

    func makeUIViewController(context: Context) -> RecordSessionViewController {
        let controller = RecordSessionViewController(nibName: "RecordSessionView", bundle: nil)
        controller.openSettings = openSettings
        controller.setDismissFunction { [weak controller] in
            dismiss()
            controller?.setDismissFunction(nil)
        }
        return controller
    }

    func updateUIViewController(_ controller: RecordSessionViewController, context: Context) {}
}

struct NewSessionView: View {
    @State private var showingSettings = false

    var body: some View {
        // Dark in both appearances, as a camera is (see RecordSessionViewController.setViewProperties).
        // The settings page pushed over it pauses the camera (the page disappears) and starts
        // it again with what was changed when the back button returns to it.
        RecordingCamera(openSettings: { showingSettings = true })
            .ignoresSafeArea()
            .environment(\.colorScheme, .dark)
            .navigationTitle("Recording")
            .navigationBarTitleDisplayMode(.inline)
            .toolbarBackground(Color.appNavy, for: .navigationBar)
            .toolbarBackground(.visible, for: .navigationBar)
            .toolbarColorScheme(.dark, for: .navigationBar)
            .navigationDestination(isPresented: $showingSettings) { SettingsPage() }
    }
}

#Preview {
    NavigationStack { NewSessionView() }
}
