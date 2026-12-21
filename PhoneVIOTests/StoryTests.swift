//
//  StoryTests.swift
//  PhoneVIOTests
//
//  Checks of the page "Inside Our VIO" (PhoneVIO/Story): the made-up world is the same on
//  every run and keeps the method's rules, the script is whole and follows the settings, the
//  clock behaves, and the stage is a pure function of time.
//

import XCTest
import SwiftUI
import simd
@testable import PhoneVIO

final class StoryTests: XCTestCase {
    static let world = StoryWorld()

    func testWorldFigures() {
        let w = StoryTests.world
        let counts = w.trackIDs.dropFirst().map(\.count).sorted()
        print(String(format: "story world: k0 %d (%.2f s), baseline %.3f m, keyframes %d, tracked min %d median %d, points with a place %d of %d, loop pairs %d (first %d-%d), path %.2f m",
                     w.k0, w.time[w.k0], w.baseline, w.keyframes.count, counts.first!, counts[counts.count / 2], w.placedCount,
                     w.points.count, w.loopPairs.count, w.loopPairs.first?.a ?? -1, w.loopPairs.first?.b ?? -1, w.pathLength))
        let furniture = (0..<w.points.count).filter { w.surface[$0] == .table || w.surface[$0] == .chairs }
        let placed = furniture.filter { w.born[$0] >= 0 && w.rejected[$0] < 0 }
        print(String(format: "story furniture: %d points, %d followed, %d with a place (table %d, chairs %d)",
                     furniture.count, furniture.filter { w.firstSeen[$0] >= 0 }.count, placed.count,
                     placed.filter { w.surface[$0] == .table }.count, placed.filter { w.surface[$0] == .chairs }.count))
        XCTAssertGreaterThanOrEqual(placed.count, 400, "enough of the table and chairs in the map to read")
        XCTAssertLessThan(w.time[w.k0], 1.0, "the map starts within the first second")
        XCTAssertGreaterThanOrEqual(counts.first!, 150, "at least 150 tracked points in every picture after the first")
        XCTAssertGreaterThanOrEqual(w.loopPairs.count, 6)
    }

    func testWorldIsDeterministic() {
        let a = StoryTests.world, b = StoryWorld()
        XCTAssertEqual(a.points, b.points)
        XCTAssertEqual(a.trackIDs, b.trackIDs)
        XCTAssertEqual(a.k0, b.k0)
        XCTAssertEqual(a.keyframes, b.keyframes)
        XCTAssertEqual(a.loopPairs.map(\.a), b.loopPairs.map(\.a))
        XCTAssertEqual(a.loopPairs.map(\.b), b.loopPairs.map(\.b))
        XCTAssertEqual(a.born, b.born)
    }

    func testWorldKeepsTheRules() {
        let w = StoryTests.world
        let tracker = LiveTrackerConfig(), od = RecordingPassConfig().odometry, loop = LoopConfig()
        for k in 0..<w.count {
            XCTAssertLessThanOrEqual(w.trackIDs[k].count, tracker.maxPoints)
            // A point added in this picture is at least `minDistance` from every other (true places).
            let uv = w.trackIDs[k].map { StoryWorld.project(w.points[Int($0)], p: w.position[k], R: w.rotation[k]).0 }
            for (i, since) in w.trackSince[k].enumerated() where Int(since) == k {
                for j in uv.indices where j != i {
                    XCTAssertGreaterThanOrEqual(simd_length(uv[i] - uv[j]), Double(tracker.minDistance) - 1e-9, "picture \(k)")
                }
            }
        }
        for id in 0..<w.points.count where w.born[id] >= 0 {
            let b = w.born[id]
            guard let i = w.trackIndex(id, in: b) else { XCTFail("born but not tracked"); continue }
            let s = Int(w.trackSince[b][i])
            let X = w.points[id]
            XCTAssertGreaterThanOrEqual(StoryWorld.angle(X - w.position[s], X - w.position[b]), od.triParallaxDeg - 1e-9)
            XCTAssertGreaterThanOrEqual(b, w.k0)
        }
        for p in w.loopPairs { XCTAssertGreaterThanOrEqual(w.time[p.b] - w.time[p.a], loop.minGap - 1e-9) }
    }

    func testScriptIsWhole() {
        let chapters = StoryScript.chapters()
        XCTAssertEqual(chapters.count, 9)
        var sum = 0.0
        for c in chapters {
            XCTAssertEqual(c.start, sum, accuracy: 1e-9, "chapters follow each other")
            sum += c.duration
            XCTAssertGreaterThanOrEqual(c.still, 0)
            XCTAssertLessThan(c.still, c.duration)
            XCTAssertFalse(c.title.isEmpty)
        }
        XCTAssertEqual(sum, StoryScript.length, accuracy: 1e-9)

        let steps = StoryScript.steps(baseline: 0.13, pathLength: 11.3, points: 1184, delay: 0.004)
        XCTAssertEqual(steps.count, StoryScript.stepTiming.count)
        XCTAssertGreaterThanOrEqual(steps.count, 30)
        var t = 0.0
        for (i, s) in steps.enumerated() {
            XCTAssertEqual(s.id, i)
            XCTAssertEqual(s.start, t, accuracy: 1e-9, "steps follow each other")
            t += s.duration
            XCTAssertGreaterThanOrEqual(s.duration, 4.5, "\(s.title)")
            XCTAssertLessThanOrEqual(s.duration, 8, "\(s.title)")
            XCTAssertGreaterThan(s.still, 0.5, "\(s.title)")
            XCTAssertLessThan(s.still, s.duration, "\(s.title)")
            XCTAssertFalse(s.title.isEmpty)
            // Each step's words stand alone: at most two sentences, about 200 characters.
            let plain = s.plain
            XCTAssertLessThanOrEqual(plain.count, 200, "\(s.title): \(plain)")
            XCTAssertLessThanOrEqual(StoryPage.sentences(s.text).count, 2)
            XCTAssertFalse(plain.contains("{") || plain.contains("**") || plain.contains("[g:"), "\(s.title): markup left in \(plain)")
            XCTAssertEqual(s.text.filter { $0 == "$" }.count % 2, 0, "\(s.title): formula closed")
            // At most two coloured terms and two figures.
            XCTAssertLessThanOrEqual(s.text.components(separatedBy: "[").count - 1, 2, "\(s.title)")
            XCTAssertLessThanOrEqual(s.text.filter { $0 == "{" }.count - (s.text.contains("_{") ? s.text.components(separatedBy: "_{").count - 1 : 0), 2,
                                     "\(s.title)")
        }
        XCTAssertEqual(t, StoryScript.length, accuracy: 1e-9)
        // Within a chapter the steps play its beats without a gap; together they play all of them.
        for c in 0..<StoryScript.beats.count {
            let own = StoryScript.stepTiming.filter { $0.c == c }
            XCTAssertFalse(own.isEmpty)
            XCTAssertEqual(own.first!.from, 0, accuracy: 1e-9)
            XCTAssertEqual(own.last!.to, StoryScript.beats[c].duration, accuracy: 1e-9, "chapter \(c + 1)")
            for (a, b) in zip(own, own.dropFirst()) { XCTAssertEqual(a.to, b.from, accuracy: 1e-9, "chapter \(c + 1)") }
            for s in own { XCTAssertLessThanOrEqual(s.from, s.to) }
        }
        print("story steps: \(steps.count), \(storyNumber(StoryScript.length)) s")
        for s in steps {
            print(String(format: "story step %d.%d %@ (%.0f s): %@", s.chapter + 1, s.number, s.title, s.duration, s.plain))
        }
    }

    func testWordsFollowTheCode() {
        var pass = RecordingPassConfig()
        XCTAssertTrue(StoryScript.steps(pass: pass)[4].plain.contains("Up to \(LiveTrackerConfig().maxPoints) points"))
        pass.tracker.maxPoints = 123
        pass.odometry.minPoseInliers = 17
        pass.loop.corners = 432
        pass.wholeFitConfig.rounds = 5
        let changed = StoryScript.steps(pass: pass)
        func step(_ title: String) -> String { changed.first { $0.title == title }!.plain }
        XCTAssertTrue(step("Spread over the picture").contains("Up to 123 points"))
        XCTAssertTrue(step("Where is the camera?").contains("at least 17 points"))
        XCTAssertTrue(step("Describing a picture").contains("432 corners"))
        XCTAssertTrue(step("Everything at once").contains("5 rounds"))
        XCTAssertTrue(step("Sensors, step by step").contains("first trusted 10 times less, then 3 times, then fully"))
        XCTAssertNil(changed.first { $0.chapter == 6 }!.note)
        pass.loopClosing = false
        let off = StoryScript.steps(pass: pass).filter { $0.chapter == 6 }
        XCTAssertEqual(off.filter { $0.note == "Off in Settings right now" }.count, off.count - 1)
    }

    func testMarkup() {
        let s = "The [g:gyroscope] says {15 px}, a **corner**: $t_{imu} = !d$."
        XCTAssertEqual(StoryWords.plain(s), "The gyroscope says 15 px, a corner: timu = d.")
        XCTAssertEqual(String(StoryWords.attributed(s, size: 17).characters).replacingOccurrences(of: "\u{00A0}", with: " "), "The gyroscope says 15 px, a corner: timu = d.")
        XCTAssertEqual(StoryPage.sentences("One {0.5 s}. Two $a.b$."), ["One {0.5 s}.", "Two $a.b$."])
    }

    func testClock() {
        let clock = StoryClock()
        let d0 = Date(timeIntervalSinceReferenceDate: 1000)
        XCTAssertEqual(clock.time(at: d0), 0)
        clock.play(at: d0)
        XCTAssertEqual(clock.time(at: d0.addingTimeInterval(5)), 5, accuracy: 1e-9)
        clock.pause(at: d0.addingTimeInterval(5))
        XCTAssertFalse(clock.isPlaying)
        XCTAssertEqual(clock.time(at: d0.addingTimeInterval(50)), 5, accuracy: 1e-9)
        let starts = StoryScript.stepStarts
        clock.seek(to: starts[13] + 0.5, at: d0)
        XCTAssertEqual(clock.stepIndex, 13)
        XCTAssertEqual(clock.chapterIndex, StoryScript.stepTiming[13].c)
        clock.seek(to: 5000, at: d0)
        XCTAssertEqual(clock.time(at: d0), clock.length)
        clock.seek(to: -3, at: d0)
        XCTAssertEqual(clock.time(at: d0), 0)
        clock.seek(to: clock.length - 2, at: d0)
        clock.play(at: d0)
        XCTAssertEqual(clock.time(at: d0.addingTimeInterval(10)), clock.length, "clamped at the end")
        clock.pause()
        clock.seek(to: starts[5] + 2, at: d0)
        clock.step(by: 1, at: d0)
        XCTAssertEqual(clock.time(at: d0), starts[6])
        clock.seek(to: starts[5] + 2, at: d0)
        clock.step(by: -1, at: d0)
        XCTAssertEqual(clock.time(at: d0), starts[5], "back from inside a step: its start")
        clock.step(by: -1, at: d0)
        XCTAssertEqual(clock.time(at: d0), starts[4])
        clock.step(by: 1, still: true, at: d0)
        XCTAssertEqual(clock.time(at: d0), starts[5] + StoryScript.stepTiming[5].still, accuracy: 1e-9)
        // On the last step "next" stays where the film is, also at its end.
        clock.seek(to: starts[starts.count - 1] + 3, at: d0)
        clock.step(by: 1, at: d0)
        XCTAssertEqual(clock.time(at: d0), starts[starts.count - 1] + 3)
        clock.step(by: 1, still: true, at: d0)
        XCTAssertEqual(clock.time(at: d0), starts[starts.count - 1] + 3)
        clock.seek(to: clock.length, at: d0)
        clock.step(by: 1, at: d0)
        XCTAssertEqual(clock.time(at: d0), clock.length)
        clock.seek(chapter: 3, at: d0)
        XCTAssertEqual(clock.time(at: d0), StoryScript.chapterSpan(3).start)
        XCTAssertEqual(clock.chapterIndex, 3)
        for (i, s) in starts.enumerated() {
            XCTAssertEqual(StoryScript.step(at: s), i)
            XCTAssertEqual(StoryScript.step(at: s + StoryScript.stepTiming[i].duration - 1e-6), i)
            // The beat time runs on without a jump at every step boundary.
            if i > 0 {
                XCTAssertEqual(StoryScript.place(at: s - 1e-9).beat, StoryScript.place(at: s).beat, accuracy: 1e-6, "step \(i)")
            }
        }
        XCTAssertEqual(StoryScript.step(at: -1), 0)
        XCTAssertEqual(StoryScript.chapter(at: 10_000), 8)
        for (i, b) in StoryScript.beats.enumerated() {
            XCTAssertEqual(StoryScript.beatChapter(at: b.start), i)
            XCTAssertEqual(StoryScript.beatChapter(at: b.start + b.duration - 1e-6), i)
        }
    }

    /// What a stage frame costs at each chapter's still, on this machine (the simulator, not a phone):
    /// the drawing commands alone, and the whole picture at the phone's scale.
    @MainActor
    func testFrameCost() throws {
        let w = StoryTests.world
        var lines: [String] = []
        for s in StoryScript.steps() {
            let t = s.start + s.still
            var recorded: [Double] = []
            let view = Canvas { context, size in
                var g = context
                let s = Date()
                drawStory(&g, size: size, time: t, world: w, view: .none)
                recorded.append(Date().timeIntervalSince(s))
            }
            .frame(width: 390, height: 430)
            func once() -> Double {
                let r = ImageRenderer(content: view)
                r.scale = 3
                let s = Date()
                _ = r.cgImage
                return Date().timeIntervalSince(s)
            }
            _ = once()
            let wholes = (0..<5).map { _ in once() }.sorted()
            let whole = wholes[2]
            let drawing = recorded.dropFirst().sorted()
            let median = drawing.isEmpty ? 0 : drawing[drawing.count / 2]
            lines.append(String(format: "%d.%d: drawing %.1f ms, whole %.1f ms", s.chapter + 1, s.number, 1000 * median, 1000 * whole))
        }
        for l in lines { print("story frame cost " + l) }
    }

    @MainActor
    func testDrawingIsAFunctionOfTime() throws {
        let w = StoryTests.world
        func render(_ t: Double) -> Data? {
            let view = Canvas { context, size in
                var c = context
                drawStory(&c, size: size, time: t, world: w, view: .none)
            }
            .frame(width: 390, height: 430)
            let r = ImageRenderer(content: view)
            r.scale = 1
            return r.uiImage?.pngData()
        }
        for s in StoryScript.steps() {
            let t = s.start + s.still
            let a = try XCTUnwrap(render(t)), b = try XCTUnwrap(render(t))
            XCTAssertEqual(a, b, "step \(s.chapter + 1).\(s.number) at \(t) s")
        }
    }
}
