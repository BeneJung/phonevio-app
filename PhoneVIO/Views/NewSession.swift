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
    // Sideways (iPhone: compact height) the title bar keeps only its back button, over no
    // background: the camera picture gets the whole height (RecordSessionViewController).
    @Environment(\.verticalSizeClass) private var verticalSize

    var body: some View {
        // The settings page pushed over it pauses the camera (the page disappears) and starts
        // it again with what was changed when the back button returns to it.
        RecordingCamera(openSettings: { showingSettings = true })
            .ignoresSafeArea()
            .navigationTitle(verticalSize == .compact ? "" : "Recording")
            .navigationBarTitleDisplayMode(.inline)
            .toolbarBackground(verticalSize == .compact ? .hidden : .automatic, for: .navigationBar)
            .navigationDestination(isPresented: $showingSettings) { SettingsPage() }
    }
}

#Preview {
    NavigationStack { NewSessionView() }
}
