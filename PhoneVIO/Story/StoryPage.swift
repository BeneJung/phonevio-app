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
    @Environment(\.colorScheme) private var colorScheme
    @State private var offset = StoryViewOffset.none
    @State private var dragStart: StoryViewOffset?
    @State private var resetFrom: (offset: StoryViewOffset, date: Date)?
    @State private var showingDetails = false
    @State private var resumeAfterDetails = false   // the film was playing when the details opened
    @State private var scrubbing: Bool?          // while scrubbing: whether it played before
    @State private var opened = false
    /// The card's words (all chapters' tallest), and the transport, as laid out: the stage gives up
    /// height for them, down to `stageMin` of the page, before the words scroll.
    @State private var wordsHeight: CGFloat = 220
    @State private var transportHeight: CGFloat = 70
    /// The reader's text size against the default, for the words drawn on the stage (StoryPen clamps it).
    @ScaledMetric(relativeTo: .body) private var textUnit: CGFloat = 1
    private static let stageMin: CGFloat = 0.38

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
        GeometryReader { g in
            if twoColumns {
                // With large text the card's column widens a little, so fewer of its words scroll.
                let cardShare: CGFloat = textUnit > 1.2 ? 0.48 : 0.4
                HStack(spacing: 0) {
                    framed(stage(chapter)).padding(.vertical, colorScheme == .dark ? 0 : 12)
                        .frame(width: g.size.width * (1 - cardShare))
                    card(chapter, wordsRoom: g.size.height - 24 - 32 - 8 - transportHeight)
                        .padding(.vertical, 12)
                        .frame(width: g.size.width * cardShare)
                }
            } else {
                // Card chrome: outer padding 2 x 12, inner 2 x 16, the gap above the transport.
                let chrome = 24 + 32 + 8 + transportHeight
                let room = g.size.height * (1 - StoryPage.stageMin) - chrome
                VStack(spacing: 0) {
                    framed(stage(chapter))
                    card(chapter, wordsRoom: room).padding(.vertical, 12)
                }
            }
        }
        .dynamicTypeSize(...DynamicTypeSize.accessibility2)
        .background(Color.appBackground.ignoresSafeArea())
        .navigationTitle("How \(OurVIOName.own) works")
        .navigationBarTitleDisplayMode(.inline)
        .sheet(isPresented: $showingDetails) { StoryDetails(chapter: chapter) }
        // The film waits while the details are read, and goes on when they close if it was playing.
        .onChange(of: showingDetails) { _, showing in
            if showing {
                resumeAfterDetails = clock.isPlaying
                clock.pause()
            } else if resumeAfterDetails {
                resumeAfterDetails = false
                clock.play()
            }
        }
        .onAppear(perform: appear)
        .onDisappear { clock.pause() }
        .onChange(of: store.world != nil) { _, ready in if ready { startIfDue() } }
    }

    // MARK: The stage

    private var animating: Bool {
        clock.isPlaying || (clock.atEnd && clock.endedAt != nil && !reduceMotion) || resetFrom != nil || dragStart != nil
    }

    /// In light mode the dark stage is a picture set into the page, with the card's corners and
    /// margins; in dark mode it runs into the page, which has its colour.
    @ViewBuilder private func framed(_ stage: some View) -> some View {
        if colorScheme == .dark {
            stage
        } else {
            stage.clipShape(RoundedRectangle(cornerRadius: 24, style: .continuous)).padding(.horizontal, 12)
        }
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
                drawStory(&c, size: size, time: t, world: world, view: view, spin: spin, textScale: textUnit)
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

    /// The card: the chapter's words (scrolling only when they need more than `wordsRoom`), then
    /// the transport, always in view.
    @ViewBuilder private func card(_ chapter: StoryChapter, wordsRoom: CGFloat) -> some View {
        VStack(alignment: .leading, spacing: 8) {
            ScrollView {
                // Every chapter's words laid out unseen, so the card keeps the height of the
                // tallest and nothing jumps from chapter to chapter.
                ZStack(alignment: .topLeading) {
                    ForEach(chapters) { c in words(c).hidden().accessibilityHidden(true) }
                    words(chapter)
                }
                .frame(maxWidth: .infinity, alignment: .leading)
                .onGeometryChange(for: CGFloat.self) { $0.size.height } action: { wordsHeight = $0 }
            }
            .scrollBounceBehavior(.basedOnSize)
            .scrollIndicators(wordsHeight > wordsRoom ? .visible : .hidden)
            .scrollIndicatorsFlash(trigger: clock.chapterIndex)
            .frame(height: max(60, min(wordsHeight, wordsRoom)))
            transport
                .onGeometryChange(for: CGFloat.self) { $0.size.height } action: { transportHeight = $0 }
        }
        .padding(16)
        .background(cardSurface)
        .padding(.horizontal, 12)
        .contentShape(Rectangle())
        .gesture(DragGesture(minimumDistance: 30).onEnded { v in
            guard abs(v.translation.width) > abs(v.translation.height), abs(v.translation.width) > 40 else { return }
            step(v.translation.width < 0 ? 1 : -1)
        })
    }

    /// The app's surface, as its lists and sheets have it (white in light mode, the lighter navy
    /// in dark), with a hairline edge.
    private var cardSurface: some View {
        let shape = RoundedRectangle(cornerRadius: 24, style: .continuous)
        return shape.fill(Color.appSurface)
            .overlay(shape.strokeBorder(Color.appText.opacity(colorScheme == .dark ? 0.12 : 0.07), lineWidth: 0.75))
    }

    /// Counter, title, sentence, chips and the note: all wrap, none is cut.
    private func words(_ chapter: StoryChapter) -> some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack(alignment: .firstTextBaseline) {
                Text("\(chapter.id + 1) of \(StoryScript.timing.count)").textStyle(.captionStrong, .secondary)
                    .lineLimit(1).minimumScaleFactor(0.7)
                Spacer()
                Button { showingDetails = true } label: {
                    Image(systemName: "info.circle").font(.body.weight(.semibold)).foregroundStyle(Color.appAccent)
                        .frame(minWidth: 36, minHeight: 30)
                }
                .accessibilityLabel("Details of this chapter")
            }
            Text(chapter.title).textStyle(.title, .primary).fixedSize(horizontal: false, vertical: true)
            Text(chapter.sentence).textStyle(.label, .primary).fixedSize(horizontal: false, vertical: true)
            StoryChips(chips: chapter.chips)
            if let extra = chapter.extra {
                Text(extra).textStyle(.caption, .warning).fixedSize(horizontal: false, vertical: true)
            }
        }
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
        // Where chapters 1 and 2 (while recording) end, as a share of the rail.
        let recordingShare = (timing[1].start + timing[1].duration) / length
        return VStack(alignment: .leading, spacing: 4) {
            // Two captions, the second at the rail's end; shorter words, then smaller, where they do not fit.
            ViewThatFits(in: .horizontal) {
                captions("while recording", "after Stop")
                captions("recording", "after Stop")
                captions("recording", "after Stop").minimumScaleFactor(0.6)
            }
            GeometryReader { g in
                let w = g.size.width
                let gap: CGFloat = 3
                let usable = w - gap * CGFloat(timing.count - 1)
                let xs: [CGFloat] = timing.indices.map { i in usable * CGFloat(timing[i].start / length) + gap * CGFloat(i) }
                let ws: [CGFloat] = timing.map { usable * CGFloat($0.duration / length) }
                let recordingEnd = usable * CGFloat(recordingShare) + gap
                ZStack(alignment: .topLeading) {
                    // A thin line over each span.
                    Rectangle().fill(Color.appText.opacity(0.25)).frame(width: recordingEnd - gap, height: 1)
                    Rectangle().fill(Color.appText.opacity(0.25)).frame(width: w - recordingEnd, height: 1).offset(x: recordingEnd)
                    TimelineView(.animation(minimumInterval: 1.0 / 30, paused: !clock.isPlaying)) { tl in
                        let t = clock.time(at: tl.date)
                        ZStack(alignment: .leading) {
                            ForEach(timing.indices, id: \.self) { i in
                                let share = min(1, max(0, (t - timing[i].start) / timing[i].duration))
                                ZStack(alignment: .leading) {
                                    Capsule().fill(Color.appText.opacity(0.14))
                                    Capsule().fill(Color.appAccentFill).frame(width: ws[i] * CGFloat(share))
                                }
                                .frame(width: ws[i], height: i == clock.chapterIndex ? 7 : 5)
                                .offset(x: xs[i])
                            }
                        }
                        .frame(height: 10)
                    }
                    .offset(y: 6)
                }
                .frame(width: w, height: 24, alignment: .topLeading)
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
            .frame(height: 24)
        }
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

    private func captions(_ a: String, _ b: String) -> some View {
        HStack(spacing: 8) {
            Text(a).lineLimit(1)
            Spacer(minLength: 8)
            Text(b).lineLimit(1)
        }
        .textStyle(.tiny, .secondary)
        .dynamicTypeSize(...DynamicTypeSize.xxxLarge)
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
                Text(chip).textStyle(.captionStrong, .primary).fixedSize(horizontal: false, vertical: true)
                    .padding(.horizontal, 10).padding(.vertical, 5)
                    .background(Capsule().fill(Color.appBackground))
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
            let s = fitted(v, width)
            if x > 0 && x + s.width > width { y += row + spacing; x = 0; row = 0 }
            x += s.width + spacing
            row = max(row, s.height)
            widest = max(widest, x)
        }
        return CGSize(width: min(width, widest), height: y + row)
    }

    /// A view's size on one line, or wrapped to the row's width where one line is wider.
    private func fitted(_ v: LayoutSubview, _ width: CGFloat) -> CGSize {
        let s = v.sizeThatFits(.unspecified)
        guard width.isFinite, s.width > width else { return s }
        return v.sizeThatFits(ProposedViewSize(width: width, height: nil))
    }

    func placeSubviews(in bounds: CGRect, proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) {
        var x = bounds.minX, y = bounds.minY, row: CGFloat = 0
        for v in subviews {
            let s = fitted(v, bounds.width)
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
    @ScaledMetric(relativeTo: .body) private var mathSize: CGFloat = 17

    var body: some View {
        NavigationStack {
            Form {
                // The rows' own colour: the system's changes between the half and the full sheet.
                Group {
                    Section {
                        // Formulas in the words are set as formulas; one on its own gets its own centred line.
                        VStack(alignment: .leading, spacing: 12) {
                            let paragraphs = chapter.details.components(separatedBy: "\n\n")
                            ForEach(paragraphs.indices, id: \.self) { i in
                                if StoryMath.isDisplay(paragraphs[i]) {
                                    Text(StoryMath.attributed(paragraphs[i], size: 1.12 * mathSize)).textStyle(.body)
                                        .frame(maxWidth: .infinity, alignment: .center)
                                } else {
                                    Text(StoryMath.attributed(paragraphs[i], size: mathSize)).textStyle(.body)
                                }
                            }
                        }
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
                .listRowBackground(Color.appSurface)
            }
            .scrollContentBackground(.hidden)
            .background(Color.appBackground.ignoresSafeArea())
            .navigationTitle(chapter.title)
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    // The bar's button keeps a size that fits the bar; the words above follow the reader's size.
                    Button("Done") { dismiss() }.dynamicTypeSize(...DynamicTypeSize.xxxLarge)
                }
            }
        }
        .dynamicTypeSize(...DynamicTypeSize.accessibility2)
        .presentationDetents([.medium, .large])
    }
}
