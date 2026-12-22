//
//  StoryClock.swift
//  PhoneVIO
//
//  The one clock of "Inside Our VIO": everything on the stage is a function of the film
//  time it gives. It publishes only whether it plays and the step (with its chapter), so the
//  card redraws on a step change and not on every frame; the stage reads `time(at:)` in its
//  TimelineView.
//

import Foundation
import Combine

final class StoryClock: ObservableObject {
    @Published private(set) var isPlaying = false
    @Published private(set) var stepIndex = 0
    @Published private(set) var chapterIndex = 0
    /// Called when playing crosses into a new chapter (the haptic tick).
    var onChapterBoundary: ((Int) -> Void)?

    let length: Double
    private let boundaries: [Double]
    private var anchorDate = Date()
    private var anchorTime = 0.0
    /// When the film reached its end while playing (the result keeps turning after it).
    private(set) var endedAt: Date?
    private var boundaryTimer: Timer?

    init(length: Double = StoryScript.length, boundaries: [Double] = StoryScript.stepStarts) {
        self.length = length
        self.boundaries = boundaries
    }

    deinit { boundaryTimer?.invalidate() }

    /// Film time at `date`, clamped to 0...length.
    func time(at date: Date) -> Double {
        guard isPlaying else { return anchorTime }
        return min(length, max(0, anchorTime + date.timeIntervalSince(anchorDate)))
    }

    /// Seconds the film has stood at its end (for the result's slow turn), 0 before that.
    func overrun(at date: Date) -> Double {
        guard let e = endedAt, anchorTime >= length else { return 0 }
        return max(0, date.timeIntervalSince(e))
    }

    var atEnd: Bool { anchorTime >= length && !isPlaying }

    func play(at date: Date = Date()) {
        guard !isPlaying else { return }
        if anchorTime >= length { anchorTime = 0; endedAt = nil; updateChapter() }
        anchorDate = date
        isPlaying = true
        schedule()
    }

    func pause(at date: Date = Date()) {
        guard isPlaying else { return }
        anchorTime = time(at: date)
        isPlaying = false
        boundaryTimer?.invalidate()
        updateChapter()
    }

    func toggle() { isPlaying ? pause() : play() }

    func seek(to t: Double, at date: Date = Date()) {
        anchorTime = min(length, max(0, t))
        anchorDate = date
        if anchorTime < length { endedAt = nil } else if endedAt == nil { endedAt = date }
        updateChapter()
        if isPlaying { schedule() }
    }

    /// To the start of the step `by` steps on (or back); back from more than 1 s into a step goes to its start first.
    /// `still`: to the step's still instead of its start (Reduce Motion).
    func step(by delta: Int, still: Bool = false, at date: Date = Date()) {
        let now = time(at: date)
        let s = StoryScript.step(at: now)
        // On the last step there is no next one: stay, instead of jumping back to this step's start.
        if delta > 0 && s == boundaries.count - 1 { return }
        var target = s + delta
        if delta < 0 && !still && now - boundaries[s] > 1.0 { target = s + delta + 1 }
        target = max(0, min(boundaries.count - 1, target))
        seek(to: boundaries[target] + (still ? StoryScript.stepTiming[target].still : 0), at: date)
    }

    /// To a chapter's first step (its still with `still`).
    func seek(chapter c: Int, still: Bool = false, at date: Date = Date()) {
        let first = StoryScript.chapterSpan(c).first
        seek(to: boundaries[first] + (still ? StoryScript.stepTiming[first].still : 0), at: date)
    }

    private func updateChapter() {
        let s = StoryScript.step(at: anchorTime)
        if s != stepIndex { stepIndex = s }
        let c = StoryScript.stepTiming[s].c
        if c != chapterIndex { chapterIndex = c }
    }

    /// A timer for the next step boundary or the end, so the card changes without a per-frame publish.
    private func schedule() {
        boundaryTimer?.invalidate()
        guard isPlaying else { return }
        let now = time(at: Date())
        let next = boundaries.first { $0 > now + 1e-6 } ?? length
        let wait = max(0.001, next - now)
        let timer = Timer(timeInterval: wait, repeats: false) { [weak self] _ in self?.boundaryReached() }
        RunLoop.main.add(timer, forMode: .common)
        boundaryTimer = timer
    }

    private func boundaryReached() {
        let date = Date()
        let now = time(at: date)
        if now >= length - 1e-3 {
            anchorTime = length
            isPlaying = false
            endedAt = date
            updateChapter()
            return
        }
        let before = chapterIndex
        anchorTime = now
        anchorDate = date
        updateChapter()
        if chapterIndex != before { onChapterBoundary?(chapterIndex) }
        schedule()
    }
}
