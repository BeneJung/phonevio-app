//
//  StoryTests.swift
//  PhoneVIOTests
//
//  Checks of the page "How Our VIO works" (PhoneVIO/Story): the made-up world is the same on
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
        var start = -1.0, sum = 0.0
        for c in chapters {
            XCTAssertGreaterThan(c.start, start)
            XCTAssertEqual(c.start, sum, accuracy: 1e-9)
            start = c.start
            sum += c.duration
            XCTAssertGreaterThanOrEqual(c.still, 0)
            XCTAssertLessThan(c.still, c.duration)
            XCTAssertLessThanOrEqual(c.chips.count, 4)
            XCTAssertFalse(c.title.isEmpty)
        }
        XCTAssertEqual(sum, StoryScript.length, accuracy: 1e-9)
        XCTAssertEqual(StoryScript.length, 102, accuracy: 1e-9)
    }

    func testChipsFollowTheCode() {
        var pass = RecordingPassConfig()
        XCTAssertTrue(StoryScript.chapters(pass: pass)[1].chips.contains("up to \(LiveTrackerConfig().maxPoints) points"))
        pass.tracker.maxPoints = 123
        pass.odometry.minPoseInliers = 17
        pass.loop.corners = 432
        pass.wholeFitConfig.rounds = 5
        let changed = StoryScript.chapters(pass: pass)
        XCTAssertTrue(changed[1].chips.contains("up to 123 points"))
        XCTAssertTrue(changed[3].chips.contains("17 points must agree"))
        XCTAssertTrue(changed[6].chips.contains("432 corners"))
        XCTAssertTrue(changed[5].chips.contains("5 rounds"))
        XCTAssertTrue(changed[5].chips.contains("sensors 10, 3, 1, 1, 1 × looser"))
        pass.loopClosing = false
        XCTAssertEqual(StoryScript.chapters(pass: pass)[6].extra, "Off in Settings right now")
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
        clock.seek(to: 40, at: d0)
        XCTAssertEqual(clock.time(at: d0), 40)
        XCTAssertEqual(clock.chapterIndex, 3)
        clock.seek(to: 500, at: d0)
        XCTAssertEqual(clock.time(at: d0), clock.length)
        clock.seek(to: -3, at: d0)
        XCTAssertEqual(clock.time(at: d0), 0)
        clock.seek(to: 100, at: d0)
        clock.play(at: d0)
        XCTAssertEqual(clock.time(at: d0.addingTimeInterval(10)), clock.length, "clamped at the end")
        clock.pause()
        clock.seek(to: 30, at: d0)
        clock.step(by: 1, at: d0)
        XCTAssertEqual(clock.time(at: d0), 32)
        clock.step(by: -1, at: d0)
        XCTAssertEqual(clock.time(at: d0), 22)
        for (i, c) in StoryScript.timing.enumerated() {
            XCTAssertEqual(StoryScript.chapter(at: c.start), i)
            XCTAssertEqual(StoryScript.chapter(at: c.start + c.duration - 1e-6), i)
        }
        XCTAssertEqual(StoryScript.chapter(at: -1), 0)
        XCTAssertEqual(StoryScript.chapter(at: 1000), 8)
    }

    /// What a stage frame costs at each chapter's still, on this machine (the simulator, not a phone):
    /// the drawing commands alone, and the whole picture at the phone's scale.
    @MainActor
    func testFrameCost() throws {
        let w = StoryTests.world
        var lines: [String] = []
        for c in StoryScript.chapters() {
            let t = c.start + c.still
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
            lines.append(String(format: "%d: drawing %.1f ms, whole %.1f ms", c.id + 1, 1000 * median, 1000 * whole))
        }
        print("story frame cost: " + lines.joined(separator: "; "))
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
        for c in StoryScript.chapters() {
            let t = c.start + c.still
            let a = try XCTUnwrap(render(t)), b = try XCTUnwrap(render(t))
            XCTAssertEqual(a, b, "chapter \(c.id + 1) at \(t) s")
        }
    }
}
