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

/// A recording's path seen from above, scaled into a unit square, for the list: the two axes it
/// spreads furthest along. Nil while Our VIO has not run on it.
struct PathSketch {
    let points: [CGPoint]

    init?(directory: URL) {
        // A trimmed recording whose stretch is not computed yet shows the path of the whole recording.
        guard let track = PathTrack(directory: directory, engine: .own)
                ?? PathTrack(trajectory: directory.appendingPathComponent("phone_vio").appendingPathComponent("trajectory.txt")) else { return nil }
        let p = track.p
        let lo = p.dropFirst().reduce(p[0]) { pointwiseMin($0, $1) }
        let hi = p.dropFirst().reduce(p[0]) { pointwiseMax($0, $1) }
        let range = hi - lo
        // The two widest axes; the third is mostly height.
        let axes = [0, 1, 2].sorted { range[$0] > range[$1] }.prefix(2).sorted()
        let a = axes[0], b = axes[1]
        let size = max(range[a], range[b], 1e-6)
        let step = max(1, p.count / 200)
        points = stride(from: 0, to: p.count, by: step).map { i in
            CGPoint(x: 0.5 + (p[i][a] - (lo[a] + hi[a]) / 2) / size,
                    y: 0.5 - (p[i][b] - (lo[b] + hi[b]) / 2) / size)
        }
    }
}

/// The sketch drawn: the path in amber, its start as a ring.
struct PathSketchView: View {
    let sketch: PathSketch

    var body: some View {
        GeometryReader { geometry in
            let inset: CGFloat = 9
            let side = min(geometry.size.width, geometry.size.height) - 2 * inset
            let place = { (point: CGPoint) in CGPoint(x: inset + point.x * side, y: inset + point.y * side) }
            ZStack {
                Path { path in
                    guard let first = sketch.points.first else { return }
                    path.move(to: place(first))
                    for point in sketch.points.dropFirst() { path.addLine(to: place(point)) }
                }
                .stroke(Color.appAccentFill, style: StrokeStyle(lineWidth: 2.5, lineCap: .round, lineJoin: .round))
                if let first = sketch.points.first {
                    Circle().stroke(Color.appText, lineWidth: 2).frame(width: 7, height: 7).position(place(first))
                }
            }
        }
    }
}

struct SessionRow: View {
    @ObservedObject var session: Recording
    /// Counted up by the list when it changed a trim, and when it comes back from a recording's
    /// page: the row then looks at the trim and the path again.
    var refresh = 0
    @State private var picture: UIImage?
    @State private var sketch: PathSketch?
    @State private var looked = false
    @State private var trimmed = false

    var body: some View {
        let directory = session.directoryPath()
        HStack(spacing: 12) {
            ZStack {
                Color.appBackground
                if let sketch = sketch {
                    PathSketchView(sketch: sketch)
                } else if let picture = picture {
                    Image(uiImage: picture).resizable().scaledToFill()
                } else {
                    Image(systemName: "video").textTone(.secondary)
                }
            }
            .frame(width: 58, height: 58)
            .clipShape(RoundedRectangle(cornerRadius: 10))
            .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: 4) {
                Text(session.title)
                    .textFont(.bodyStrong)
                    .textTone(.primary)
                    .lineLimit(1)
                HStack(spacing: 8) {
                    Text((session.customName == nil ? "" : session.dateTitle + " · ") + clockTime(session.duration))
                        .monospacedDigit()
                        .textFont(.caption)
                        .textTone(.secondary)
                        .lineLimit(1)
                    if trimmed {
                        Text("Trimmed")
                            .textFont(.badge)
                            .padding(.horizontal, 7).padding(.vertical, 2)
                            .textTone(.secondary)
                            .background(Color.appSecondaryText.opacity(0.18), in: Capsule())
                    }
                    if looked && sketch == nil {
                        Text("not run yet")
                            .textFont(.badge)
                            .padding(.horizontal, 7).padding(.vertical, 2)
                            .textTone(.accent)
                            .background(Color.appAccentFill.opacity(0.18), in: Capsule())
                    }
                }
            }
            Spacer(minLength: 0)
        }
        .padding(.vertical, 4)
        .task(id: "\(directory?.path ?? "")-\(refresh)") {
            guard let directory = directory else { return }
            trimmed = RecordingTrim.of(directory) != nil
            sketch = await Task.detached(priority: .utility) { PathSketch(directory: directory) }.value
            looked = true
            if sketch == nil { picture = await UprightVideo.thumbnail(of: directory) }
        }
    }
}
