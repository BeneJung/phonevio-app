//
//  TutorialView.swift
//  PhoneVIO
//
//  The tutorial: a welcome page, then a tour of the pages. It explains the things on a page, one
//  at a time: an arrow points at the thing, and a few words beside the arrow say what it is.
//  Started when the app is first opened (SessionList), and again from Settings > Show tutorial.
//

import SwiftUI

/// Whether the tutorial has been offered: set when its welcome page is closed the first time.
let TutorialSeenUserDefaultsKey: String = "TutorialSeen"

/// Where the tour stands. One for the app, on the main thread: the camera page (UIKit) tells
/// it when a recording starts and stops and where its controls are; the SwiftUI pages show
/// its words.
final class TutorialGuide: ObservableObject {
    static let shared = TutorialGuide()

    enum Stage: Int {
        case off
        case welcome         // the welcome page, over the Recordings page
        case newRecording    // the Recordings page: New recording, Inside Our VIO
        // The camera page, before recording: its things, one after the other.
        case bar
        case status
        case dots
        case hints
        case record          // waits for the recording to start
        // Recording.
        case map
        case recording       // nothing more to say until the stop
        // The recording's page.
        case resultMap
        case export
        case done            // waits for Done
        // Back on the Recordings page.
        case settings        // where the tutorial is found again

        var onCamera: Bool { rawValue >= Stage.bar.rawValue && rawValue <= Stage.recording.rawValue }
        var onResult: Bool { self == .resultMap || self == .export || self == .done }
        var holdsStatus: Bool { rawValue >= Stage.bar.rawValue && rawValue <= Stage.record.rawValue }
    }

    /// The things on the camera page that the tour points at.
    enum Target { case picture, recordButton, time, dotsButton, hintsButton, status, resultMap, exportButton, doneButton, settingsButton }

    @Published private(set) var stage: Stage {
        didSet { if oldValue.holdsStatus != stage.holdsStatus { onHoldStatus?(stage.holdsStatus) } }
    }
    /// Called when the tour begins or ends explaining the camera page before a recording: the
    /// page keeps its status message up meanwhile, so that the tour's arrow points at something.
    var onHoldStatus: ((Bool) -> Void)?
    var holdsStatus: Bool { stage.holdsStatus }
    /// Where the camera page's things are, in the window's coordinates.
    @Published private(set) var targets: [Target: CGRect] = [:]

    private init() {
        stage = UserDefaults.standard.bool(forKey: TutorialSeenUserDefaultsKey) ? .off : .welcome
        #if targetEnvironment(simulator)
        // For a look at one stage of the tour (as SceneDelegate's P2V_PREVIEW_...):
        // P2V_PREVIEW_TUTORIAL=<the stage's number>: 2 the Recordings page, 3 to 8 the camera page,
        // 10 to 12 a recording's page, 13 the Recordings page at the end.
        if let number = ProcessInfo.processInfo.environment["P2V_PREVIEW_TUTORIAL"].flatMap({ Int($0) }),
           let wanted = Stage(rawValue: number) {
            stage = wanted
        }
        #endif
    }

    /// From the settings: the whole tutorial again.
    func restart() { stage = .welcome }

    /// The welcome page was closed: with the tour, or without.
    func closeWelcome(tour: Bool) {
        UserDefaults.standard.set(true, forKey: TutorialSeenUserDefaultsKey)
        stage = tour ? .newRecording : .off
    }

    func end() { stage = .off }

    /// The button of a callout: on to the next thing.
    func next() {
        switch stage {
        case .bar: stage = .status
        case .status: stage = .dots
        case .dots: stage = .hints
        case .hints: stage = .record
        case .map: stage = .recording
        case .resultMap: stage = .export
        case .export: stage = .done
        case .settings: stage = .off
        default: break
        }
    }

    /// The camera page was opened from the Recordings page.
    func cameraOpened() {
        if stage == .newRecording { stage = .bar }
    }

    /// The camera page, or the page of the recording made on it, was left.
    func cameraClosed() {
        targets = [:]
        if stage.onCamera { stage = .newRecording } else if stage.onResult { stage = .settings }
    }

    func recordingStarted() {
        if stage.onCamera && stage.rawValue <= Stage.record.rawValue { stage = .map }
    }

    /// The live map was enlarged: its callout said how, and would lie on it.
    func mapEnlarged() {
        if stage == .map { stage = .recording }
    }

    func recordingStopped() {
        if stage.onCamera { stage = .resultMap }
    }

    /// The camera page was laid out: where its things are. nil: the thing is not shown.
    func place(_ target: Target, at rect: CGRect?) {
        guard stage != .off, targets[target] != rect else { return }
        DispatchQueue.main.async { self.targets[target] = rect }
    }
}

/// What the tour says of one thing on a page: its name in bold, then a few words. A name shown
/// in the app (a button, a page, a message) is set in italics: *Done*.
private struct TutorialCallout {
    let step: Int
    let text: String
    /// How wide its bubble is: as wide as its words need for the lines meant.
    var width: CGFloat = 236
    /// The button that leads on; nil where the app itself leads on, with `waiting` said instead.
    var button: String? = "Next"
    var waiting: String? = nil

    static let count = 9

    static func of(_ stage: TutorialGuide.Stage) -> TutorialCallout? {
        switch stage {
        case .bar: return TutorialCallout(step: 1, text: "**Tracking bar:** Indicates the tracking quality.")
        case .status: return TutorialCallout(step: 2, text: "**Status:** Says when the app is *Ready to record*, and what to do if tracking gets weak.", width: 300)
        case .dots: return TutorialCallout(step: 3, text: "**Dots:** Shows or hides the points the app tracks in the picture.")
        case .hints: return TutorialCallout(step: 4, text: "**Hints:** Turns the app's tracking hints and the bar on or off.")
        case .record: return TutorialCallout(step: 5, text: "**Record:** Tap to start, tap again to stop.", width: 258, button: nil, waiting: "Tap it to go on")
        case .map: return TutorialCallout(step: 6, text: "**Map:** Your path, drawn while you record. Tap it to enlarge it.", button: "OK")
        case .resultMap: return TutorialCallout(step: 7, text: "**Result:** The path and the map of your recording, with the video and the details below.")
        case .export: return TutorialCallout(step: 8, text: "**Export:** Sends the collected dataset via AirDrop, Mail, or Files.")
        case .done: return TutorialCallout(step: 9, text: "**Done:** Returns to the *Recordings* page.", width: 222, button: nil, waiting: "Tap it to go on")
        default: return nil
        }
    }
}

/// The tutorial's own look, so that its cards are not taken for the app's hints: an amber
/// frame and an amber head line that says "Tutorial".
private struct TutorialFrame<Content: View>: View {
    /// How dense its ground is: over the camera picture it lets the picture through.
    var ground: Double = 0.94
    @ViewBuilder var content: Content

    var body: some View {
        content
            .background(Color.appNavy.opacity(ground), in: RoundedRectangle(cornerRadius: 16))
            .overlay(RoundedRectangle(cornerRadius: 16).stroke(Color.appAccentFill, lineWidth: 1.5))
            .shadow(color: .black.opacity(ground > 0.9 ? 0.35 : 0), radius: 12, y: 4)
    }
}

private struct TutorialBadge: View {
    var body: some View {
        HStack(spacing: 5) {
            Image(systemName: "graduationcap.fill").accessibilityHidden(true)
            Text("TUTORIAL").kerning(0.8)
        }
        .font(.caption2.weight(.bold))
        .foregroundStyle(Color.appAccentFill)
    }
}

private struct TutorialEndButton: View {
    var body: some View {
        Button { withAnimation { TutorialGuide.shared.end() } } label: {
            Image(systemName: "xmark")
                .textStyle(.captionStrong, .onDarkSecondary)
                .padding(6)
                .contentShape(Rectangle())
        }
        .accessibilityLabel("End tutorial")
    }
}

/// An amber arrow that moves the way it points.
private struct TutorialArrow: View {
    enum Way { case left, down }
    let way: Way
    var size: CGFloat = 26
    @State private var moved = false

    var body: some View {
        Image(systemName: way == .left ? "arrow.left" : "arrow.down")
            .font(.system(size: size, weight: .heavy))
            .foregroundStyle(Color.appAccentFill)
            .shadow(color: .black.opacity(0.5), radius: 3)
            .offset(x: way == .left ? (moved ? -4 : 2) : 0, y: way == .down ? (moved ? 5 : -3) : 0)
            .onAppear {
                withAnimation(.easeInOut(duration: 0.6).repeatForever(autoreverses: true)) { moved = true }
            }
            .accessibilityHidden(true)
    }
}

/// The arrow of a callout, moving a little towards what it points at. With `bend` it curves:
/// it leaves towards `bend` and arrives from there.
private struct TutorialPointerView: View {
    let from: CGPoint, to: CGPoint
    var bend: CGPoint? = nil
    @State private var moved = false

    var body: some View {
        let before = bend ?? from
        let length = max(hypot(to.x - before.x, to.y - before.y), 1)
        let step = CGSize(width: (to.x - before.x) / length * 4, height: (to.y - before.y) / length * 4)
        TutorialPointer(from: from, to: to, bend: bend)
            .stroke(Color.appAccentFill, style: StrokeStyle(lineWidth: 3, lineCap: .round, lineJoin: .round))
            .shadow(color: .black.opacity(0.5), radius: 2)
            .offset(moved ? step : CGSize(width: -step.width / 2, height: -step.height / 2))
            .onAppear {
                withAnimation(.easeInOut(duration: 0.6).repeatForever(autoreverses: true)) { moved = true }
            }
            .allowsHitTesting(false)
            .accessibilityHidden(true)
    }
}

/// An amber arrow from one point to another, its head at the second: straight, or curved by `bend`.
private struct TutorialPointer: Shape {
    let from: CGPoint, to: CGPoint
    var bend: CGPoint? = nil

    func path(in rect: CGRect) -> Path {
        var path = Path()
        path.move(to: from)
        if let bend = bend { path.addQuadCurve(to: to, control: bend) } else { path.addLine(to: to) }
        let before = bend ?? from
        let angle = atan2(to.y - before.y, to.x - before.x), head: CGFloat = 9
        for side in [-1.0, 1.0] {
            path.move(to: to)
            path.addLine(to: CGPoint(x: to.x - head * cos(angle + side * 0.55), y: to.y - head * sin(angle + side * 0.55)))
        }
        return path
    }
}

/// The few words of a callout, in the tutorial's frame: the text, and under it the tutorial's
/// mark, how far the tour is, the way on and the way out.
private struct TutorialBubble: View {
    let callout: TutorialCallout
    /// Over the camera picture it lets the picture through; over a page's words it does not.
    var ground = 0.6
    @State private var pulse = false

    var body: some View {
        TutorialFrame(ground: ground) {
            VStack(alignment: .leading, spacing: 4) {
                Text(LocalizedStringKey(callout.text))
                    .font(.footnote)
                    .foregroundStyle(.white)
                    .fixedSize(horizontal: false, vertical: true)
                HStack(spacing: 6) {
                    Image(systemName: "graduationcap.fill").accessibilityHidden(true)
                    Text("\(callout.step)/\(TutorialCallout.count)")
                        .accessibilityLabel("Tutorial, step \(callout.step) of \(TutorialCallout.count)")
                    if let waiting = callout.waiting { Text("· " + waiting) }
                    Spacer(minLength: 4)
                    if let button = callout.button {
                        Button { withAnimation { TutorialGuide.shared.next() } } label: {
                            Text(button)
                                .font(.caption.weight(.bold))
                                .foregroundStyle(Color.appOnAccent)
                                .padding(.horizontal, 14)
                                .padding(.vertical, 4)
                                .background(Color.appAccentFill, in: Capsule())
                        }
                        // It beats: this is the way on.
                        .scaleEffect(pulse ? 1.12 : 1)
                        .onAppear {
                            withAnimation(.easeInOut(duration: 0.7).repeatForever(autoreverses: true)) { pulse = true }
                        }
                    }
                    TutorialEndButton()
                }
                .font(.caption2.weight(.bold))
                .foregroundStyle(Color.appAccentFill)
            }
            .padding(.leading, 12)
            .padding(.trailing, 6)
            .padding(.top, 9)
            .padding(.bottom, 3)
        }
        .frame(width: callout.width)
    }
}

extension View {
    /// Tells the tutorial where this thing is on the screen, for its arrow.
    func tutorialTarget(_ target: TutorialGuide.Target) -> some View {
        background(GeometryReader { geo in
            let frame = geo.frame(in: .global)
            Color.clear
                .onAppear { TutorialGuide.shared.place(target, at: frame) }
                .onChange(of: frame) { _, now in TutorialGuide.shared.place(target, at: now) }
        })
    }
}

/// The tour on a page: one callout at a time, a small bubble with an arrow at the thing it
/// explains. Laid over the camera page, the page of the recording made, and the Recordings
/// page. Only the bubble takes touches: the page under it stays in use.
struct TutorialOverlay: View {
    @ObservedObject private var guide = TutorialGuide.shared

    /// Where a callout's bubble lies, seen from the thing it points at.
    private enum Side { case below, above, left }
    private static let gap: CGFloat = 5

    var body: some View {
        if let callout = TutorialCallout.of(guide.stage) {
            GeometryReader { geo in
                let origin = geo.frame(in: .global).origin
                let picture = local(.picture, origin) ?? CGRect(origin: .zero, size: geo.size)
                Group {
                    switch guide.stage {
                    case .bar:
                        bar(callout, picture: picture, status: local(.status, origin))
                    case .status:
                        // The message as it is shown now; where it would be (in the middle, under the
                        // bar: LiveGuidance.install) while there is none.
                        point(callout, at: local(.status, origin) ?? CGRect(x: picture.midX - 16, y: picture.minY + 18, width: 32, height: 34),
                              side: .below, in: geo.size)
                    case .dots:
                        if let button = local(.dotsButton, origin) { point(callout, at: button, side: .left, in: geo.size, within: picture) }
                    case .hints:
                        if let button = local(.hintsButton, origin) { point(callout, at: button, side: .left, in: geo.size, within: picture) }
                    case .record:
                        if let button = local(.recordButton, origin) {
                            if geo.size.width > geo.size.height {
                                // Sideways, the button is in a column on the right: the bubble beside it.
                                point(callout, at: button, side: .left, in: geo.size, within: picture)
                            } else {
                                // The bubble in the picture, at its lower edge and left of the switches;
                                // the arrow from there down to the button.
                                point(callout, at: button, side: .above, in: geo.size, edge: picture.maxY - 6,
                                      keepClearOf: local(.hintsButton, origin))
                            }
                        }
                    case .map:
                        // The small map: 150 points, in the lower left corner of the picture (LiveGuidance.placeMap).
                        point(callout, at: CGRect(x: picture.minX + 10, y: picture.maxY - 160, width: 150, height: 150),
                              side: .above, in: geo.size)
                    case .resultMap:
                        // No arrow: it is of the whole page. Across the top of the map's window.
                        if let map = local(.resultMap, origin) {
                            let top = map.minY + 6, room = max(geo.size.height - top, 0)
                            TutorialBubble(callout: wide(callout, max(map.width - 12, 120)))
                                .frame(height: room, alignment: .top)
                                .position(x: map.midX, y: top + room / 2)
                        }
                    case .export, .done:
                        if let target = local(guide.stage == .export ? .exportButton : .doneButton, origin) {
                            point(callout, at: target, side: target.midY < geo.size.height / 2 ? .below : .above, in: geo.size, ground: 0.94)
                        }
                    default:
                        EmptyView()
                    }
                }
                .id(guide.stage)
                .transition(.opacity)
            }
        }
    }

    private func wide(_ callout: TutorialCallout, _ width: CGFloat) -> TutorialCallout {
        var callout = callout
        callout.width = width
        return callout
    }

    private func local(_ target: TutorialGuide.Target, _ origin: CGPoint) -> CGRect? {
        guide.targets[target]?.offsetBy(dx: -origin.x, dy: -origin.y)
    }

    /// The bar's callout: the bubble in the middle, under the status message; its arrow curves
    /// from its left side round the message up to the bar (6 points, along the top of the picture).
    @ViewBuilder
    private func bar(_ callout: TutorialCallout, picture: CGRect, status: CGRect?) -> some View {
        let top = max(picture.minY + 64, (status?.maxY ?? 0) + 10)
        // The arrow goes up at the picture's left edge, beside the status message (16 points from the edge at its widest).
        let left = picture.midX - callout.width / 2, x = picture.minX + 9
        TutorialPointerView(from: CGPoint(x: left - 4, y: top + 26), to: CGPoint(x: x, y: picture.minY + 6 + TutorialOverlay.gap),
                            bend: CGPoint(x: x, y: top + 26))
        TutorialBubble(callout: callout)
            .frame(height: max(picture.maxY - top, 0), alignment: .top)
            .position(x: picture.midX, y: top + max(picture.maxY - top, 0) / 2)
    }

    /// The bubble on `side` of `target`, and an arrow from it to the target.
    /// `edge`: where the bubble's side towards the target lies, if not a short arrow away from it.
    /// `keepClearOf`: something beside the arrow that the bubble should not lie on.
    /// `within`: the bubble beside its target stays inside this (the camera picture).
    @ViewBuilder
    private func point(_ callout: TutorialCallout, at target: CGRect, side: Side, in size: CGSize, edge: CGFloat? = nil,
                       keepClearOf other: CGRect? = nil, within: CGRect? = nil, ground: Double = 0.6) -> some View {
        let gap = TutorialOverlay.gap, length: CGFloat = 24, half = callout.width / 2
        let bubble = TutorialBubble(callout: callout, ground: ground)
        switch side {
        case .below, .above:
            // The bubble's middle: under or over the target, as far as the page's edges (and `other`) allow.
            let most = (other.map { $0.midX > target.midX ? $0.minX - 8 : size.width } ?? size.width) - 10 - half
            let middle = max(min(target.midX, most), 10 + half)
            if side == .below {
                let tip = target.maxY + gap, edge = edge ?? tip + length
                TutorialPointerView(from: CGPoint(x: target.midX, y: edge), to: CGPoint(x: target.midX, y: tip))
                bubble
                    .frame(height: max(size.height - edge, 0), alignment: .top)
                    .position(x: middle, y: edge + max(size.height - edge, 0) / 2)
            } else {
                let tip = target.minY - gap, edge = edge ?? tip - length
                TutorialPointerView(from: CGPoint(x: target.midX, y: edge), to: CGPoint(x: target.midX, y: tip))
                bubble
                    .frame(height: max(edge, 0), alignment: .bottom)
                    .position(x: middle, y: max(edge, 0) / 2)
            }
        case .left:
            let tip = target.minX - gap, edge = tip - length
            // Its lower edge a little under the target, but not past `within`.
            let foot = min(target.maxY + 14, (within?.maxY ?? size.height) - 6)
            TutorialPointerView(from: CGPoint(x: edge, y: target.midY), to: CGPoint(x: tip, y: target.midY))
            bubble
                .frame(width: max(edge, callout.width), height: max(foot, 0), alignment: .bottomTrailing)
                .position(x: max(edge, callout.width) / 2, y: max(foot, 0) / 2)
        }
    }
}

/// The tour's pointer on the Recordings page, over the New recording button.
struct TutorialNewRecordingHint: View {
    @ObservedObject private var guide = TutorialGuide.shared

    var body: some View {
        if guide.stage == .newRecording {
            VStack(spacing: 4) {
                TutorialFrame {
                    HStack(spacing: 10) {
                        VStack(alignment: .leading, spacing: 3) {
                            TutorialBadge()
                            Text("Tap *New recording* to start.").textStyle(.labelStrong, .onDark)
                        }
                        TutorialEndButton()
                    }
                    .padding(.leading, 14)
                    .padding(.trailing, 8)
                    .padding(.vertical, 10)
                }
                TutorialArrow(way: .down)
            }
        }
    }
}

/// The tour's last word, on the Recordings page over the New recording button: where to find it again.
struct TutorialAgainHint: View {
    @ObservedObject private var guide = TutorialGuide.shared

    var body: some View {
        if guide.stage == .settings {
            TutorialFrame {
                HStack(spacing: 10) {
                    VStack(alignment: .leading, spacing: 3) {
                        TutorialBadge()
                        Text("Show tutorial again: \(Image(systemName: "gearshape")) *Settings*").textStyle(.labelStrong, .onDark)
                    }
                    Button { withAnimation { TutorialGuide.shared.end() } } label: {
                        Text("Finish")
                            .font(.caption.weight(.bold))
                            .foregroundStyle(Color.appOnAccent)
                            .padding(.horizontal, 14)
                            .padding(.vertical, 5)
                            .background(Color.appAccentFill, in: Capsule())
                    }
                }
                .padding(.horizontal, 14)
                .padding(.vertical, 10)
            }
        }
    }
}

/// The welcome page: what the app does, and the way into the tour.
struct TutorialWelcome: View {
    /// `tour`: go on with the tour through a first recording.
    var onClose: (_ tour: Bool) -> Void

    private let points: [(symbol: String, text: String)] = [
        ("video", "Each recording stores the video, IMU data and camera intrinsics."),
        ("iphone", "Our own VIO computes the path on-device: live while recording, at full quality afterwards."),
        ("arrow.left.arrow.right", "ARKit's own path is stored beside it for comparison."),
    ]

    var body: some View {
        VStack(spacing: 0) {
            ScrollView {
                VStack(spacing: 18) {
                    Image(systemName: "point.topleft.down.curvedto.point.bottomright.up")
                        .font(.system(size: 56, weight: .regular))
                        .foregroundStyle(Color.appAccentFill)
                        .frame(height: 84)
                        .accessibilityHidden(true)
                    Text("Welcome to PhoneVIO")
                        .textStyle(.pageTitle)
                        .multilineTextAlignment(.center)
                    Text("Record a video while you walk, and the app computes the path of the camera and a map of the scene.")
                        .textStyle(.body, .secondary)
                        .multilineTextAlignment(.center)
                    VStack(alignment: .leading, spacing: 14) {
                        ForEach(Array(points.enumerated()), id: \.offset) { _, point in
                            HStack(alignment: .firstTextBaseline, spacing: 12) {
                                Image(systemName: point.symbol)
                                    .textStyle(.label, .accent)
                                    .frame(width: 26)
                                    .accessibilityHidden(true)
                                Text(point.text)
                                    .textStyle(.label)
                                    .fixedSize(horizontal: false, vertical: true)
                            }
                        }
                    }
                    .frame(maxWidth: .infinity, alignment: .leading)
                    .card(padding: 16)
                    Text("The tutorial takes you through a first recording, step by step.")
                        .textStyle(.detail, .secondary)
                        .multilineTextAlignment(.center)
                }
                .frame(maxWidth: 520)
                .padding(.horizontal, 24)
                .padding(.top, 40)
                .frame(maxWidth: .infinity)
            }
            .scrollBounceBehavior(.basedOnSize)

            Button { onClose(true) } label: {
                Text("Start the tutorial")
                    .textFont(.title)
                    .textTone(.onAccent)
                    .frame(maxWidth: 420)
                    .padding(.vertical, 14)
                    .background(Color.appAccentFill, in: Capsule())
            }
            .padding(.horizontal, 24)
            Button("Skip") { onClose(false) }
                .textFont(.label)
                .padding(.top, 12)
                .padding(.bottom, 16)
        }
        .background(Color.appBackground.ignoresSafeArea())
        .tint(Color.appAccent)
    }
}

#Preview {
    TutorialWelcome(onClose: { _ in })
}
