//  What MapView.swift needs from the rest of the app.
import UIKit
import SwiftUI

enum HoldOrientation: String {
    case portrait, landscape, landscapeFlipped
    var angle: CGFloat { self == .portrait ? 0 : (self == .landscape ? .pi / 2 : -.pi / 2) }
}

struct ExportView: View {
    let directory: URL
    let onClose: () -> Void
    var body: some View { Text("") }
}
