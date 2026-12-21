//
//  StoryPage.swift
//  PhoneVIO
//
//  "How Our VIO works": a film of about 100 seconds in nine chapters that follows one made-up
//  walk through a room from the raw pictures to the finished path in metres, in the order the
//  pass after a recording runs (`finishRecordingPass`). A dark stage shows, a card under it
//  names: chapter, sentence, the numbers (read from the method's settings) and a rail to play,
//  pause, scrub and step. Pushed from Settings and from a recording's result page.
//
//  For looking at it in the simulator: P2V_STORY_TIME=<s> opens it at that film time, paused
//  (SceneDelegate.swift).
//

import SwiftUI
import UIKit

/// The made-up walk, built once per launch on a background task.
@MainActor
final class StoryWorldStore: ObservableObject {
    static let shared = StoryWorldStore()
    @Published private(set) var world: StoryWorld?
    private var building = false

    func build() {
        guard world == nil, !building else { return }
        building = true
        Task.detached(priority: .userInitiated) {
            let w = StoryWorld()
            await MainActor.run { StoryWorldStore.shared.world = w }
        }
    }
}

struct StoryPage: View {
    @StateObject private var clock = StoryClock()
    @ObservedObject private var store = StoryWorldStore.shared
    @AppStorage(ResultSettings.ownLoopClosingKey) private var loopClosing = true
    @Environment(\.accessibilityReduceMotion) private var reduceMotion
    @Environment(\.horizontalSizeClass) private var horizontalSize
    @Environment(\.verticalSizeClass) private var verticalSize
    @State private var offset = StoryViewOffset.none
    @State private var dragStart: StoryViewOffset?
    @State private var resetFrom: (offset: StoryViewOffset, date: Date)?
    @State private var showingDetails = false
    @State private var scrubbing: Bool?          // while scrubbing: whether it played before
    @State private var opened = false
    @ScaledMetric(relativeTo: .caption) private var chipRow: CGFloat = 26

    /// P2V_STORY_TIME: opened at this film time, paused (simulator previews and screenshots).
    private static let previewTime: Double? = ProcessInfo.processInfo.environment["P2V_STORY_TIME"].flatMap(Double.init)

    private var chapters: [StoryChapter] {
        let w = store.world
        return StoryScript.chapters(pathLength: w?.pathLength, points: w?.placedCount, loopClosingOn: loopClosing)
    }

    /// Two columns where the window is wide (the rule of `RecordingPage.twoColumns`).
    private var twoColumns: Bool { verticalSize == .compact || horizontalSize == .regular }

    var body: some View {
        let chapter = chapters[clock.chapterIndex]
        Group {
            if twoColumns {
                GeometryReader { g in
                    HStack(spacing: 0) {
                        stage(chapter).frame(width: g.size.width * 0.6)
                        ScrollView { card(chapter).padding(.vertical, 12) }
                            .frame(width: g.size.width * 0.4)
                    }
                }
            } else {
                VStack(spacing: 0) {
                    stage(chapter)
                    card(chapter).padding(.vertical, 12)
                }
            }
        }
        .background(Color.appBackground.ignoresSafeArea())
        .navigationTitle("How \(OurVIOName.own) works")
        .navigationBarTitleDisplayMode(.inline)
        .sheet(isPresented: $showingDetails) { StoryDetails(chapter: chapter) }
        .onAppear(perform: appear)
        .onDisappear { clock.pause() }
        .onChange(of: store.world != nil) { _, ready in if ready { startIfDue() } }
    }

    // MARK: The stage

    private var animating: Bool {
        clock.isPlaying || (clock.atEnd && clock.endedAt != nil && !reduceMotion) || resetFrom != nil || dragStart != nil
    }

    @ViewBuilder private func stage(_ chapter: StoryChapter) -> some View {
        let world = store.world
        TimelineView(.animation(minimumInterval: nil, paused: !animating)) { timeline in
            let date = timeline.date
            let t = clock.time(at: date)
            let view = viewOffset(at: date)
            let spin = reduceMotion ? 0 : clock.overrun(at: date)
            Canvas { context, size in
                var c = context
                drawStory(&c, size: size, time: t, world: world, view: view, spin: spin)
            }
        }
        .id(reduceMotion ? clock.chapterIndex : 0)
        .transition(.opacity)
        .animation(reduceMotion ? .easeInOut(duration: 0.3) : nil, value: clock.chapterIndex)
        .contentShape(Rectangle())
        .onTapGesture(count: 2) { backToFilmCamera() }
        .onTapGesture { clock.toggle() }
        .gesture(turnGesture, including: StoryStage.turnable(clock.chapterIndex) ? .all : .subviews)
        .accessibilityElement()
        .accessibilityLabel("\(chapter.title). \(chapter.sentence)")
        .accessibilityHint(clock.isPlaying ? "Double-tap to pause" : "Double-tap to play")
        .accessibilityAddTraits(.startsMediaSession)
        .accessibilityAction { clock.toggle() }
    }

    private var turnGesture: some Gesture {
        SimultaneousGesture(
            DragGesture(minimumDistance: 8)
                .onChanged { v in
                    let base = dragStart ?? offset
                    if dragStart == nil { dragStart = offset }
                    offset.turn = base.turn - Double(v.translation.width) * 0.35
                    offset.tilt = max(-80, min(80, base.tilt + Double(v.translation.height) * 0.25))
                }
                .onEnded { _ in dragStart = nil },
            MagnifyGesture()
                .onChanged { v in
                    let base = dragStart ?? offset
                    if dragStart == nil { dragStart = offset }
                    offset.zoom = max(0.6, min(2, base.zoom * Double(v.magnification)))
                }
                .onEnded { _ in dragStart = nil })
    }

    /// The finger's offset, easing back to none in 0.4 s after a double tap.
    private func viewOffset(at date: Date) -> StoryViewOffset {
        guard let r = resetFrom else { return offset }
        let s = StoryDraw.ease(date.timeIntervalSince(r.date) / 0.4)
        return StoryViewOffset(turn: r.offset.turn * (1 - s), tilt: r.offset.tilt * (1 - s), zoom: r.offset.zoom + (1 - r.offset.zoom) * s)
    }

    private func backToFilmCamera() {
        guard offset != .none else { return }
        resetFrom = (offset, Date())
        offset = .none
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.45) { resetFrom = nil }
    }

    // MARK: The card

    @ViewBuilder private func card(_ chapter: StoryChapter) -> some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack(alignment: .firstTextBaseline) {
                Text("\(chapter.id + 1) of \(StoryScript.timing.count)").textStyle(.captionStrong, .onDarkSecondary)
                Spacer()
                Button { showingDetails = true } label: {
                    Image(systemName: "info.circle").font(.body.weight(.semibold)).foregroundStyle(Color.white.opacity(0.9))
                        .frame(minWidth: 36, minHeight: 30)
                }
                .accessibilityLabel("Details of this chapter")
            }
            Text(chapter.title).textStyle(.title, .onDark).lineLimit(1).minimumScaleFactor(0.75)
            Text(chapter.sentence).textStyle(.label, .onDark).lineLimit(3, reservesSpace: true)
                .fixedSize(horizontal: false, vertical: true)
            StoryChips(chips: chapter.chips)
                .frame(height: 2 * chipRow + 6, alignment: .topLeading)
            Text(chapter.extra ?? " ").textStyle(.caption, .warning).opacity(chapter.extra == nil ? 0 : 1)
            transport
        }
        .padding(16)
        .background(RoundedRectangle(cornerRadius: 24, style: .continuous).fill(Color(uiColor: .appGlass)))
        .padding(.horizontal, 12)
        .contentShape(Rectangle())
        .gesture(DragGesture(minimumDistance: 30).onEnded { v in
            guard abs(v.translation.width) > abs(v.translation.height), abs(v.translation.width) > 40 else { return }
            step(v.translation.width < 0 ? 1 : -1)
        })
    }

    private var transport: some View {
        HStack(spacing: 12) {
            Button { playButton() } label: {
                Image(systemName: clock.isPlaying ? "pause.fill" : clock.atEnd ? "arrow.counterclockwise" : "play.fill")
                    .font(.title3.weight(.semibold)).foregroundStyle(Color.appOnAccent)
                    .frame(width: 44, height: 44)
                    .background(Circle().fill(Color.appAccentFill))
            }
            .accessibilityLabel(clock.isPlaying ? "Pause" : clock.atEnd ? "Replay" : "Play")
            rail
        }
        .padding(.top, 2)
    }

    private var rail: some View {
        let timing = StoryScript.timing
        let length = StoryScript.length
        return GeometryReader { g in
            let w = g.size.width
            let gap: CGFloat = 3
            let usable = w - gap * CGFloat(timing.count - 1)
            let xs: [CGFloat] = timing.indices.map { i in
                usable * CGFloat(timing[i].start / length) + gap * CGFloat(i)
            }
            let ws: [CGFloat] = timing.map { usable * CGFloat($0.duration / length) }
            let recordingEnd = xs[1] + ws[1]
            VStack(alignment: .leading, spacing: 5) {
                // Two captions over their chapters: "while recording" may run past its short span to the right,
                // "after Stop" ends at the rail's end; a thin line under each marks its span.
                ZStack(alignment: .topLeading) {
                    Text("while recording").textStyle(.tiny, .onDarkSecondary).lineLimit(1).fixedSize()
                    Text("after Stop").textStyle(.tiny, .onDarkSecondary).lineLimit(1)
                        .frame(width: w - recordingEnd - gap, alignment: .trailing)
                        .offset(x: recordingEnd + gap)
                    Rectangle().fill(Color.white.opacity(0.3)).frame(width: recordingEnd, height: 1).offset(y: 15)
                    Rectangle().fill(Color.white.opacity(0.3)).frame(width: w - recordingEnd - gap, height: 1).offset(x: recordingEnd + gap, y: 15)
                }
                .frame(height: 16, alignment: .topLeading)
                TimelineView(.animation(minimumInterval: 1.0 / 30, paused: !clock.isPlaying)) { tl in
                    let t = clock.time(at: tl.date)
                    ZStack(alignment: .leading) {
                        ForEach(timing.indices, id: \.self) { i in
                            let share = min(1, max(0, (t - timing[i].start) / timing[i].duration))
                            ZStack(alignment: .leading) {
                                Capsule().fill(Color.white.opacity(0.18))
                                Capsule().fill(Color.appAccentFill).frame(width: ws[i] * CGFloat(share))
                            }
                            .frame(width: ws[i], height: i == clock.chapterIndex ? 7 : 5)
                            .offset(x: xs[i])
                        }
                    }
                    .frame(height: 10)
                }
            }
            .contentShape(Rectangle())
            .gesture(DragGesture(minimumDistance: 0)
                .onChanged { v in
                    if scrubbing == nil { scrubbing = clock.isPlaying; clock.pause() }
                    if abs(v.translation.width) > 4 { clock.seek(to: Double(v.location.x / w) * length) }
                }
                .onEnded { v in
                    if abs(v.translation.width) <= 4 {
                        // A tap: that chapter's start.
                        let i = xs.lastIndex { $0 <= v.location.x } ?? 0
                        clock.seek(to: timing[i].start + (reduceMotion ? chapters[i].still : 0))
                    }
                    if scrubbing == true { clock.play() }
                    scrubbing = nil
                })
        }
        .frame(height: 34)
        .accessibilityElement()
        .accessibilityLabel("Chapter")
        .accessibilityValue("\(clock.chapterIndex + 1) of \(timing.count), \(chapters[clock.chapterIndex].title)")
        .accessibilityAdjustableAction { direction in
            switch direction {
            case .increment: step(1)
            case .decrement: step(-1)
            @unknown default: break
            }
        }
    }

    // MARK: Playing

    private func appear() {
        StoryWorldStore.shared.build()
        clock.onChapterBoundary = { _ in UIImpactFeedbackGenerator(style: .soft).impactOccurred(intensity: 0.6) }
        if let t = StoryPage.previewTime {
            clock.seek(to: t)
            opened = true
            return
        }
        if reduceMotion {
            clock.seek(to: chapters[0].still)
            opened = true
            return
        }
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.4) {
            opened = true
            startIfDue()
        }
    }

    /// Plays from the start once the page has been open 0.4 s and the walk is built.
    private func startIfDue() {
        guard opened, store.world != nil, !reduceMotion, StoryPage.previewTime == nil, !clock.isPlaying, clock.time(at: Date()) == 0 else { return }
        clock.play()
    }

    private func playButton() {
        if reduceMotion && !clock.isPlaying && clock.atEnd { clock.seek(to: chapters[0].still); return }
        clock.toggle()
    }

    private func step(_ delta: Int) {
        if reduceMotion {
            let i = max(0, min(chapters.count - 1, clock.chapterIndex + delta))
            clock.pause()
            clock.seek(to: chapters[i].start + chapters[i].still)
        } else {
            clock.step(by: delta)
        }
    }
}

/// The chips of a chapter, in rows.
struct StoryChips: View {
    let chips: [String]

    var body: some View {
        StoryFlow(spacing: 6) {
            ForEach(chips, id: \.self) { chip in
                Text(chip).textStyle(.captionStrong, .onDark).lineLimit(1)
                    .padding(.horizontal, 10).padding(.vertical, 5)
                    .background(Capsule().fill(Color.white.opacity(0.13)))
            }
        }
        .accessibilityElement(children: .combine)
    }
}

/// Rows of views, wrapping where the width ends.
struct StoryFlow: Layout {
    var spacing: CGFloat

    func sizeThatFits(proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) -> CGSize {
        let width = proposal.width ?? .infinity
        var x: CGFloat = 0, y: CGFloat = 0, row: CGFloat = 0, widest: CGFloat = 0
        for v in subviews {
            let s = v.sizeThatFits(.unspecified)
            if x > 0 && x + s.width > width { y += row + spacing; x = 0; row = 0 }
            x += s.width + spacing
            row = max(row, s.height)
            widest = max(widest, x)
        }
        return CGSize(width: min(width, widest), height: y + row)
    }

    func placeSubviews(in bounds: CGRect, proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) {
        var x = bounds.minX, y = bounds.minY, row: CGFloat = 0
        for v in subviews {
            let s = v.sizeThatFits(.unspecified)
            if x > bounds.minX && x + s.width > bounds.maxX { y += row + spacing; x = bounds.minX; row = 0 }
            v.place(at: CGPoint(x: x, y: y), proposal: ProposedViewSize(s))
            x += s.width + spacing
            row = max(row, s.height)
        }
    }
}

/// The details of a chapter: a paragraph, its settings with their values, and the source.
struct StoryDetails: View {
    let chapter: StoryChapter
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    Text(chapter.details).textStyle(.body)
                }
                Section("Settings") {
                    ForEach(chapter.settings.indices, id: \.self) { i in
                        LabeledContent {
                            Text(chapter.settings[i].value).textStyle(.label, .secondary).multilineTextAlignment(.trailing)
                        } label: {
                            Text(chapter.settings[i].name).textStyle(.label)
                        }
                    }
                }
                Section {
                    LabeledContent("In the code") { Text(chapter.source).textStyle(.code, .secondary).multilineTextAlignment(.trailing) }
                } footer: {
                    Text("The values are read from \(OurVIOName.own)'s settings as this app runs them. The film shows a made-up walk; drift is drawn larger than life.")
                }
            }
            .scrollContentBackground(.hidden)
            .background(Color.appBackground.ignoresSafeArea())
            .navigationTitle(chapter.title)
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } } }
        }
        .presentationDetents([.medium, .large])
    }
}
