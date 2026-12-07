//
//  SessionRow.swift
//  PhoneVIO
//
//  One recording in the list: a picture from its video, its name or when it was made, and
//  how long it is.
//

import SwiftUI

extension Recording {
    private static let titleFormat: DateFormatter = {
        let format = DateFormatter()
        format.dateStyle = .medium
        format.timeStyle = .short
        return format
    }()

    /// When it was recorded.
    var dateTitle: String {
        createdAt.map { Recording.titleFormat.string(from: $0) } ?? "Recording"
    }

    /// The name the person gave it, if any. Every recording is stored as "Recording 7" by
    /// its number; that is not a name anyone chose, and the date says more.
    var customName: String? {
        guard let name = name?.trimmingCharacters(in: .whitespacesAndNewlines), !name.isEmpty,
              name.range(of: #"^Recording \d+$"#, options: .regularExpression) == nil else { return nil }
        return name
    }

    /// What the list and its own page call it: its name, or when it was recorded.
    var title: String { customName ?? dateTitle }
}

struct SessionRow: View {
    @ObservedObject var session: Recording
    @State private var picture: UIImage?

    var body: some View {
        let directory = session.directoryPath()
        HStack(spacing: 12) {
            ZStack {
                Color.primary.opacity(0.08)
                if let picture = picture {
                    Image(uiImage: picture).resizable().scaledToFill()
                } else {
                    Image(systemName: "video").foregroundStyle(.secondary)
                }
            }
            .frame(width: 56, height: 56)
            .clipShape(RoundedRectangle(cornerRadius: 8))
            .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: 4) {
                Text(session.title)
                Text((session.customName == nil ? "" : session.dateTitle + " · ") + clockTime(session.duration))
                    .monospacedDigit()
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
            Spacer(minLength: 0)
        }
        .task(id: directory) {
            if let directory = directory { picture = await UprightVideo.thumbnail(of: directory) }
        }
    }
}
