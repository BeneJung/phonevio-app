//
//  TrimEditor.swift
//  PhoneVIO
//
//  Cutting a recording to one stretch (16 Dec 2026): two handles on its time line, the path of
//  the whole recording seen from above with the stretch kept drawn over it as the handles move,
//  and the video's picture at the handle being moved. Saving stores two times (trim.json,
//  Odometry/RecordingTrim.swift); nothing of the recording is copied or removed, and "Original"
//  brings the whole recording back. The recording's page then computes the stretch's result.
//

import SwiftUI
import AVFoundation

/// The path of the whole recording from above, in a unit square, with each point's time.
private struct TrimPath {
    var points: [CGPoint] = []
    var t: [Double] = []
    var source = ""

    /// The path of our own method, else ORB-SLAM3's, else ARKit's: of the whole recording, as first computed.
    init?(directory: URL) {
        let folder = directory.appendingPathComponent("phone_vio")
        var track: PathTrack?
        for (engine, name) in [(ResultEngine.own, MethodNames.own), (.orbSlam3, MethodNames.orbSlam)] {
            if let found = PathTrack(trajectory: folder.appendingPathComponent(engine.prefix + "trajectory.txt")) {
                track = found; source = name; break
            }
        }
        if track == nil, let arkit = readArkitPath(directory, whole: true) {
            track = PathTrack(arkit: arkit)
            source = "ARKit"
        }
        guard let track = track, track.p.count >= 2 else { return nil }
        let p = track.p
        let lo = p.dropFirst().reduce(p[0]) { pointwiseMin($0, $1) }
        let hi = p.dropFirst().reduce(p[0]) { pointwiseMax($0, $1) }
        let range = hi - lo
        let axes = [0, 1, 2].sorted { range[$0] > range[$1] }.prefix(2).sorted()
        let a = axes[0], b = axes[1]
        let size = max(range[a], range[b], 1e-6)
        let step = max(1, p.count / 1500)
        for i in stride(from: 0, to: p.count, by: step) {
            points.append(CGPoint(x: 0.5 + (p[i][a] - (lo[a] + hi[a]) / 2) / size,
                                  y: 0.5 - (p[i][b] - (lo[b] + hi[b]) / 2) / size))
            t.append(track.t[i])
        }
    }
}

extension PathTrack {
    /// ARKit's path as a track.
    init(arkit: ArkitPath) {
        t = arkit.t; p = arkit.p; q = arkit.q
    }
}

/// The path drawn: the whole recording faint, the stretch kept in the method's colour, a ring
/// at its start and a dot at its end.
private struct TrimPathView: View {
    let path: TrimPath
    let start: Double
    let end: Double

    var body: some View {
        GeometryReader { geometry in
            let inset: CGFloat = 16
            let side = min(geometry.size.width, geometry.size.height) - 2 * inset
            let dx = (geometry.size.width - side) / 2, dy = (geometry.size.height - side) / 2
            let place = { (point: CGPoint) in CGPoint(x: dx + point.x * side, y: dy + point.y * side) }
            let kept = path.t.indices.filter { path.t[$0] >= start && path.t[$0] <= end }
            ZStack {
                Path { line in
                    guard let first = path.points.first else { return }
                    line.move(to: place(first))
                    for point in path.points.dropFirst() { line.addLine(to: place(point)) }
                }
                .stroke(Color.white.opacity(0.25), style: StrokeStyle(lineWidth: 2, lineCap: .round, lineJoin: .round))
                Path { line in
                    guard let first = kept.first else { return }
                    line.move(to: place(path.points[first]))
                    for i in kept.dropFirst() { line.addLine(to: place(path.points[i])) }
                }
                .stroke(Color(ResultEngine.own.colour), style: StrokeStyle(lineWidth: 3, lineCap: .round, lineJoin: .round))
                if let first = kept.first, let last = kept.last {
                    Circle().stroke(Color.white, lineWidth: 2).frame(width: 10, height: 10).position(place(path.points[first]))
                    Circle().fill(Color.green).frame(width: 9, height: 9).position(place(path.points[last]))
                }
            }
        }
    }
}

/// Two handles on a time line.
private struct RangeBar: View {
    let length: Double
    @Binding var start: Double
    @Binding var end: Double
    let shortest: Double
    /// Which handle is held (true: the start), nil when none.
    @Binding var holding: Bool?

    var body: some View {
        GeometryReader { geometry in
            let width = geometry.size.width - 28
            let x = { (t: Double) in 14 + CGFloat(t / max(length, 1e-6)) * width }
            ZStack(alignment: .leading) {
                Capsule().fill(Color.appSecondaryText.opacity(0.25)).frame(height: 6).padding(.horizontal, 14)
                Rectangle().fill(Color.appAccentFill)
                    .frame(width: max(0, x(end) - x(start)), height: 6)
                    .offset(x: x(start))
                handle(at: x(start), isStart: true, width: width)
                handle(at: x(end), isStart: false, width: width)
            }
            .frame(maxHeight: .infinity)
        }
        .frame(height: 44)
    }

    private func handle(at position: CGFloat, isStart: Bool, width: CGFloat) -> some View {
        RoundedRectangle(cornerRadius: 4)
            .fill(Color.appAccentFill)
            .frame(width: 14, height: 34)
            .overlay(RoundedRectangle(cornerRadius: 2).fill(Color.appOnAccent).frame(width: 2, height: 14))
            .position(x: position, y: 22)
            .gesture(DragGesture(minimumDistance: 0).onChanged { drag in
                holding = isStart
                let t = Double((drag.location.x - 14) / max(width, 1)) * length
                if isStart { start = min(max(0, t), end - shortest) } else { end = max(min(length, t), start + shortest) }
            }.onEnded { _ in holding = nil })
            .accessibilityElement()
            .accessibilityLabel(isStart ? "Start of the stretch" : "End of the stretch")
            .accessibilityValue(clockTime(isStart ? start : end))
            .accessibilityAdjustableAction { direction in
                let step = direction == .increment ? 1.0 : -1.0
                if isStart { start = min(max(0, start + step), end - shortest) } else { end = max(min(length, end + step), start + shortest) }
            }
    }
}

struct TrimEditor: View {
    @ObservedObject var model: ResultModel
    let onDone: () -> Void

    @State private var frameT: [Double] = []
    @State private var path: TrimPath?
    @State private var looked = false
    // Seconds from the first frame.
    @State private var start = 0.0
    @State private var end = 0.0
    @State private var holding: Bool?
    @State private var picture: UIImage?
    @State private var generator: AVAssetImageGenerator?
    @State private var failure: String?

    private var first: Double { frameT.first ?? 0 }
    private var length: Double { (frameT.last ?? 0) - first }
    private var shortest: Double { min(RecordingTrim.shortest, length) }

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 14) {
                ZStack {
                    Color.black
                    if let path = path {
                        TrimPathView(path: path, start: first + start, end: first + end)
                    } else if looked {
                        VStack(spacing: 6) {
                            Image(systemName: "point.topleft.down.curvedto.point.bottomright.up").textFont(.hero)
                            Text("No path computed yet: trim by the video.")
                        }
                        .textTone(.onDarkSecondary)
                    } else {
                        ProgressView().tint(.white)
                    }
                    if let picture = picture {
                        VStack {
                            HStack {
                                Spacer()
                                Image(uiImage: picture).resizable().scaledToFit()
                                    .frame(maxWidth: 130, maxHeight: 130)
                                    .clipShape(RoundedRectangle(cornerRadius: 8))
                                    .overlay(RoundedRectangle(cornerRadius: 8).stroke(Color.white.opacity(0.6), lineWidth: 1))
                                    .accessibilityLabel("The video at the handle")
                            }
                            Spacer()
                        }
                        .padding(10)
                    }
                }
                .frame(height: 320)
                .clipShape(RoundedRectangle(cornerRadius: 14))

                if length > 0 {
                    RangeBar(length: length, start: $start, end: $end, shortest: shortest, holding: $holding)
                    HStack {
                        VStack(alignment: .leading, spacing: 2) {
                            Text("Start").textStyle(.caption, .secondary)
                            Text(clockTime(start)).monospacedDigit().textFont(.labelStrong)
                        }
                        Spacer()
                        VStack(spacing: 2) {
                            Text("Kept").textStyle(.caption, .secondary)
                            Text(clockTime(end - start) + " of " + clockTime(length)).monospacedDigit().textFont(.labelStrong)
                        }
                        Spacer()
                        VStack(alignment: .trailing, spacing: 2) {
                            Text("End").textStyle(.caption, .secondary)
                            Text(clockTime(end)).monospacedDigit().textFont(.labelStrong)
                        }
                    }
                }
                Text(explanation).textStyle(.detail, .secondary).fixedSize(horizontal: false, vertical: true)
                if model.trim != nil {
                    Button(role: .destructive) { save(nil) } label: {
                        Label("Back to the original", systemImage: "arrow.uturn.backward").frame(maxWidth: .infinity)
                    }
                    .buttonStyle(.bordered)
                }
            }
            .padding(16)
        }
        .background(Color.appBackground.ignoresSafeArea())
        .navigationTitle("Trim recording")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar {
            ToolbarItem(placement: .cancellationAction) { Button("Cancel", action: onDone) }
            ToolbarItem(placement: .confirmationAction) {
                Button("Save") { save(RecordingTrim(start: first + start, end: first + end)) }
                    .fontWeight(.semibold)
                    .disabled(length <= 0)
            }
        }
        .task { await prepare() }
        .onChange(of: start) { _, value in if holding == true { show(value) } }
        .onChange(of: end) { _, value in if holding == false { show(value) } }
        .alert("Could not save the trim", isPresented: Binding(get: { failure != nil }, set: { if !$0 { failure = nil } })) {
            Button("OK", role: .cancel) {}
        } message: { Text(failure ?? "") }
    }

    private var explanation: String {
        let source = path.map { "The path is \($0.source)'s of the whole recording. " } ?? ""
        return source + "Drag the handles to keep one stretch. The cut snaps to the video's frames. "
            + "The original recording and its result stay on the phone: nothing is deleted, and you can go back to it at any time. "
            + "After saving, the stretch is computed again from its own start."
    }

    private func prepare() async {
        let directory = model.directory
        let (times, found) = await Task.detached(priority: .userInitiated) {
            (readNumberTable(directory.appendingPathComponent("odometry.csv"))["timestamp"]?.filter { $0.isFinite } ?? [],
             TrimPath(directory: directory))
        }.value
        frameT = times
        path = found
        looked = true
        if let trim = model.trim, let t0 = times.first {
            start = max(0, trim.start - t0); end = min(length, trim.end - t0)
        } else {
            start = 0; end = length
        }
        if let video = await UprightVideo.asset(of: directory) {
            let made = AVAssetImageGenerator(asset: video.asset)
            made.appliesPreferredTrackTransform = true
            made.maximumSize = CGSize(width: 260, height: 260)
            made.requestedTimeToleranceBefore = CMTime(value: 1, timescale: 20)
            made.requestedTimeToleranceAfter = CMTime(value: 1, timescale: 20)
            generator = made
        }
    }

    /// The video's picture at `seconds` from the first frame.
    private func show(_ seconds: Double) {
        guard let generator = generator, let at = model.videoTime(recording: first + seconds) else { return }
        generator.cancelAllCGImageGeneration()
        generator.generateCGImageAsynchronously(for: CMTime(seconds: max(0, at), preferredTimescale: 600)) { image, _, _ in
            guard let image = image else { return }
            DispatchQueue.main.async { picture = UIImage(cgImage: image) }
        }
    }

    private func save(_ wanted: RecordingTrim?) {
        var trim: RecordingTrim?
        if let wanted = wanted {
            trim = RecordingTrim.snapped(start: wanted.start, end: wanted.end, to: frameT)
            // A cut that keeps every frame is no cut.
            if let t = trim, t.keepsAll(of: frameT) { trim = nil }
        }
        do {
            try model.setTrim(trim)
            onDone()
        } catch {
            failure = error.localizedDescription
        }
    }
}
