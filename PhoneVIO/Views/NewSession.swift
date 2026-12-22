//
//  NewSession.swift
//  PhoneVIO
//
//  The camera page, opened from the list by "New recording". The camera itself is a UIKit
//  controller (RecordSessionViewController). When a recording stops, the recording's page
//  takes the camera's place here, an ordinary SwiftUI page that the system turns with the
//  phone like every other (21 Dec 2026; until then it was put into the camera's controller and
//  turned by hand, and did not turn when the phone was turned on it).
//

import SwiftUI

/// A recording just made, handed from the camera to its page.
struct FinishedRecording {
    let model: ResultModel
    let rename: RecordingRename
    /// Removes the recording's files and its entry in the list.
    let delete: () -> Void
}

/// The camera page's controller in SwiftUI.
struct RecordingCamera: UIViewControllerRepresentable {
    @Environment(\.dismiss) private var dismiss
    /// The gear, before a recording: the settings page is pushed over the camera.
    var openSettings: () -> Void = {}
    /// A recording stopped: its page is shown in place of the camera.
    var onFinished: (FinishedRecording) -> Void = { _ in }
    /// A recording began (true) or ended.
    var onRecording: (Bool) -> Void = { _ in }

    func makeUIViewController(context: Context) -> RecordSessionViewController {
        let controller = RecordSessionViewController(nibName: "RecordSessionView", bundle: nil)
        controller.openSettings = openSettings
        controller.onFinished = onFinished
        controller.onRecording = onRecording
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
    @State private var finished: FinishedRecording?
    @State private var recording = false
    @Environment(\.dismiss) private var dismiss
    // Sideways (iPhone: compact height) the title bar keeps only its back button, over no
    // background: the camera picture gets the whole height (RecordSessionViewController).
    @Environment(\.verticalSizeClass) private var verticalSize

    var body: some View {
        page
            // The tutorial's callouts, on the camera page and on the recording's (TutorialView.swift).
            .overlay { TutorialOverlay() }
            .onAppear { TutorialGuide.shared.cameraOpened() }
            .onDisappear { TutorialGuide.shared.cameraClosed() }
    }

    @ViewBuilder
    private var page: some View {
        if let finished = finished {
            RecordingPage(model: finished.model, title: "Recorded", rename: finished.rename,
                          onDelete: {
                              finished.delete()
                              dismiss()
                          },
                          onDone: {
                              finished.model.cancel()
                              dismiss()
                          })
        } else {
            // The settings page pushed over it pauses the camera (the page disappears) and starts
            // it again with what was changed when the back button returns to it.
            RecordingCamera(openSettings: { showingSettings = true }, onFinished: { finished = $0 },
                            onRecording: { recording = $0 })
                .ignoresSafeArea()
                .navigationTitle(verticalSize == .compact ? "" : "Recording")
                .navigationBarTitleDisplayMode(.inline)
                // Leaving would end a recording: only the stop button does while one runs. The
                // camera's controller switches off the swipes back.
                .navigationBarBackButtonHidden(recording)
                .toolbarBackground(verticalSize == .compact ? .hidden : .automatic, for: .navigationBar)
                .navigationDestination(isPresented: $showingSettings) { SettingsPage() }
        }
    }
}

#Preview {
    NavigationStack { NewSessionView() }
}
