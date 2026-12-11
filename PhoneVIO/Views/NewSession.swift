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
        // Dark in both appearances, as a camera is (see RecordSessionViewController.setViewProperties).
        RecordingCamera()
            .ignoresSafeArea()
            .environment(\.colorScheme, .dark)
            .navigationTitle("Recording")
            .navigationBarTitleDisplayMode(.inline)
            .toolbarBackground(Color.appNavy, for: .navigationBar)
            .toolbarBackground(.visible, for: .navigationBar)
            .toolbarColorScheme(.dark, for: .navigationBar)
    }
}

#Preview {
    NavigationStack { NewSessionView() }
}
