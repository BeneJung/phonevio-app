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
func clockTime(_ seconds: Double) -> String { String(format: "%.0f", seconds) }
