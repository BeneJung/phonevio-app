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

    func makeUIViewController(context: Context) -> RecordSessionViewController {
        let controller = RecordSessionViewController(nibName: "RecordSessionView", bundle: nil)
        controller.setDismissFunction { [weak controller] in
            dismiss()
            controller?.setDismissFunction(nil)
        }
        return controller
    }

    func updateUIViewController(_ controller: RecordSessionViewController, context: Context) {}
}

struct NewSessionView: View {
    var body: some View {
        // The settings are on the list's page.
        RecordingCamera()
            .ignoresSafeArea()
            .navigationTitle("Recording")
            .navigationBarTitleDisplayMode(.inline)
    }
}

#Preview {
    NavigationStack { NewSessionView() }
}
