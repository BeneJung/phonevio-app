//
//  PhoneVIOTests.swift
//  PhoneVIOTests
//
//  Small checks of the app's own code that need no recording: made-up pictures, tracks and motion.
//  How well the algorithm does is measured on recordings by the Mac tools in scripts/
//  (final_check, live_check, loss_check).
//

import XCTest
import SwiftUI
import simd
@testable import PhoneVIO

class PhoneVIOTests: XCTestCase {

    /// While a recording runs the camera page has no back button and no swipe back (leaving would
    /// end the recording); before it and after it both are there.
    @MainActor
    func testNoWayBackWhileRecording() throws {
        let scene = try XCTUnwrap(UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first)
        let window = UIWindow(windowScene: scene)
        window.rootViewController = UIHostingController(rootView: NavigationStack(path: .constant([1])) {
            Text("Recordings").navigationDestination(for: Int.self) { _ in NewSessionView() }
        })
        window.makeKeyAndVisible()
        defer { window.isHidden = true }
        func wait() { RunLoop.main.run(until: Date().addingTimeInterval(1)) }
        func find<T: UIViewController>(_ type: T.Type, in top: UIViewController?) -> T? {
            guard let top = top else { return nil }
            if let found = top as? T { return found }
            for child in top.children { if let found = find(type, in: child) { return found } }
            return nil
        }
        wait()
        let camera = try XCTUnwrap(find(RecordSessionViewController.self, in: window.rootViewController))
        let navigation = try XCTUnwrap(camera.navigationController)
        var swipes = [try XCTUnwrap(navigation.interactivePopGestureRecognizer)]
        if #available(iOS 26.0, *) { swipes.append(try XCTUnwrap(navigation.interactiveContentPopGestureRecognizer)) }
        func check(back: Bool, _ when: String) {
            wait()
            XCTAssertEqual(navigation.topViewController?.navigationItem.hidesBackButton, !back, when)
            for swipe in swipes { XCTAssertEqual(swipe.isEnabled, back, when) }
        }
        check(back: true, "before")
        camera.showRecordingFrame(true)
        check(back: false, "recording")
        camera.showRecordingFrame(false)
        check(back: true, "after")
    }

    /// The similarity that lays our path on ARKit's (Horn / Umeyama) finds a known one again.
    func testFitSimilarityRecoversKnownTransform() throws {
        let rotation = simd_quatd(angle: 0.7, axis: simd_normalize(V3(1, 2, 3)))
        let scale = 2.5, shift = V3(0.3, -1.2, 4.0)
        let src = (0..<20).map { i -> V3 in
            let a = Double(i)
            return V3(sin(a), cos(1.3 * a), 0.1 * a)
        }
        let dst = src.map { scale * rotation.act($0) + shift }
        let fit = try XCTUnwrap(fitSimilarity(src, to: dst, withScale: true))
        XCTAssertEqual(fit.scale, scale, accuracy: 1e-9)
        for (s, d) in zip(src, dst) {
            XCTAssertLessThan(simd_length(fit.apply(s) - d), 1e-9)
        }
    }

    /// The stored trajectory (time in ns, quaternion x y z w) comes out in TUM as seconds with
    /// the same numbers, and in EuRoC with w first.
    /// The RPG toolbox's scores against ARKit (21 Dec 2026), as `phonevio bench` computes them:
    /// the 4-DoF alignment frees only the turn about gravity, and the relative error does not
    /// depend on the frame but sees a wrong size.
    func testArkitComparisonGivesRpgScores() throws {
        var ref = ArkitPath()
        for k in 0..<600 {   // 20 s at 30 Hz, ARKit's world with y up, camera turning as it walks
            let t = Double(k) / 30
            ref.t.append(t)
            ref.p.append(V3(1.5 * cos(0.4 * t), 0.2 * sin(0.3 * t), 1.0 * sin(0.6 * t)))
            ref.q.append(simd_quatd(angle: 0.3 * t, axis: V3(0, 1, 0)) * simd_quatd(angle: 0.2 * sin(t), axis: V3(1, 0, 0)))
        }
        // ours: z up, turned about gravity and moved; the same motion
        let toOurs = simd_quatd(angle: 0.8, axis: V3(0, 0, 1)) * simd_quatd(from: V3(0, 1, 0), to: V3(0, 0, 1))
        let p = ref.p.map { toOurs.act($0) + V3(2, -1, 0.5) }
        let R = ref.q.map { toOurs * $0 }
        let ns = ref.t.map { $0 * 1e9 }
        let c = try XCTUnwrap(compareToArkit(ns: ns, p: p, R: R, up: V3(0, 0, 1), reference: ref))
        XCTAssertEqual(try XCTUnwrap(c.rmse4), 0, accuracy: 1e-9)
        XCTAssertEqual(try XCTUnwrap(c.relative), 0, accuracy: 1e-9)
        // tilted by 4 degrees: SE3 hides it, the 4-DoF ATE does not
        let tilt = simd_quatd(angle: 4 * .pi / 180, axis: V3(1, 0, 0))
        let tilted = try XCTUnwrap(compareToArkit(ns: ns, p: p.map { tilt.act($0) }, R: R.map { tilt * $0 }, up: V3(0, 0, 1), reference: ref))
        XCTAssertLessThan(tilted.rmse, 1e-6)
        XCTAssertGreaterThan(try XCTUnwrap(tilted.rmse4), 0.01)
        XCTAssertEqual(try XCTUnwrap(tilted.relative), 0, accuracy: 1e-9)
        // 3 % too large: some relative error, none without orientations or up
        let larger = try XCTUnwrap(compareToArkit(ns: ns, p: p.map { 1.03 * $0 }, R: R, up: V3(0, 0, 1), reference: ref))
        XCTAssertGreaterThan(try XCTUnwrap(larger.relative), 0.5)
        let plain = try XCTUnwrap(compareToArkit(ns: ns, p: p, reference: ref))
        XCTAssertNil(plain.rmse4)
        XCTAssertNil(plain.relative)
        XCTAssertEqual(relativeErrorLengths(29.95), [2, 5, 8, 11, 14])
        XCTAssertEqual(relativeErrorLengths(6.3), [0.6, 1.2, 1.8, 2.5, 3.1])
    }

    func testStoredTrajectoryToTumAndEuroc() throws {
        let url = FileManager.default.temporaryDirectory.appendingPathComponent("trajectory_test.txt")
        try "1500000000 1 2 3 0 0 0.6 0.8\n".write(to: url, atomically: true, encoding: .utf8)
        defer { try? FileManager.default.removeItem(at: url) }
        let poses = readStoredTrajectory(url)
        XCTAssertEqual(poses.count, 1)
        XCTAssertEqual(tumText(poses), "1.500000000 1.0000000 2.0000000 3.0000000 0.0000000 0.0000000 0.6000000 0.8000000\n")
        let euroc = eurocText(poses).split(separator: "\n")
        XCTAssertEqual(euroc.count, 2)   // header and one pose
        let row = euroc[1].split(separator: ",").map { Double($0)! }
        XCTAssertEqual(row[0], 1_500_000_000)
        XCTAssertEqual(Array(row[4...]), [0.8, 0, 0, 0.6])
    }

    /// Turning on the spot, the map's points leave the picture and none can be placed. The
    /// position is held and the map kept (`OdometryConfig.holdDeg`); without that the map is lost.
    func testPositionIsHeldWhileTurningOnTheSpot() {
        var rng = SeededGenerator(seed: 1)
        let world = (0..<4000).map { _ in randomDirection(&rng) * (3 + 3 * uniform(&rng)) }
        func run(holdDeg: Double) -> Odometry {
            var config = OdometryConfig()
            config.holdDeg = holdDeg
            let odometry = Odometry(config: config, focal: 250)
            let turnRate = Double.pi / 4   // rad/s, from 4 s on
            for i in 0..<820 { odometry.addGyro(t: 0.01 * Double(i), rate: V3(0, i >= 400 ? turnRate : 0, 0)) }
            for k in 0..<240 {             // 4 s sideways, then 4 s turning: half a turn
                let t = Double(k) / 30
                let place = V3(0.3 * min(t, 4), 0, 0), R = Rot(angle: turnRate * max(t - 4, 0), axis: V3(0, 1, 0))
                let seen = inView(world, from: place, R)
                odometry.add(t: t, ids: seen.map { $0.id }, rays: seen.map { $0.ray })
            }
            return odometry
        }
        let held = run(holdDeg: OdometryConfig().holdDeg)
        XCTAssertGreaterThan(held.heldFrames, 30)
        XCTAssertFalse(held.log.contains { $0.contains("map lost") })
        let step = simd_length(held.p[119] - held.p[60]) / (0.3 * 59 / 30)   // odometry units per metre
        XCTAssertLessThan(simd_length(held.p[239] - held.p[125]) / step, 0.03, "m, while it only turned")
        XCTAssertTrue(run(holdDeg: 0).log.contains { $0.contains("map lost") })
    }

    /// A jolt moves the picture one way and back in the next frame, so a search that starts where
    /// the last motion led looks on the wrong side. The points are followed again without it
    /// (`LiveTrackerConfig.recoverBelow`).
    func testPointsAreFoundAgainAfterAJolt() {
        var rng = SeededGenerator(seed: 2)
        let blobs = (0..<1500).map { _ in (x: 480 * uniform(&rng) - 80, y: 400 * uniform(&rng) - 80, light: uniform(&rng) > 0.5 ? 70.0 : -70.0) }
        func picture(shift: Double) -> GrayImage {
            var image = GrayImage(width: 320, height: 240)
            for i in image.data.indices { image.data[i] = 128 }
            for blob in blobs {
                let x0 = blob.x + shift, y0 = blob.y
                for y in max(Int(y0) - 6, 0)..<max(min(Int(y0) + 7, 240), max(Int(y0) - 6, 0)) {
                    for x in max(Int(x0) - 6, 0)..<max(min(Int(x0) + 7, 320), max(Int(x0) - 6, 0)) {
                        let d2 = pow(Double(x) - x0, 2) + pow(Double(y) - y0, 2)
                        image.data[y * 320 + x] += Float(blob.light * exp(-d2 / 6))
                    }
                }
            }
            return image
        }
        func run(recoverBelow: Float) -> (tracked: Int, recovered: Int) {
            var config = LiveTrackerConfig()
            config.recoverBelow = recoverBelow
            let tracker = LiveTracker(config: config)
            var last = LiveTrackerStats()
            for (k, shift) in [0, 0, 5, 0].enumerated() {
                last = tracker.process(image: picture(shift: Double(shift)), timestamp: Double(k) / 30, fx: 250, fy: 250, cx: 160, cy: 120)
            }
            return (last.tracked, tracker.recovered)
        }
        let with = run(recoverBelow: LiveTrackerConfig().recoverBelow), without = run(recoverBelow: 0)
        XCTAssertEqual(with.recovered, 1)
        XCTAssertEqual(without.recovered, 0)
        XCTAssertGreaterThan(with.tracked, without.tracked + 50)
    }

    /// A place seen again corrects the position and the heading of the second visit in the whole fit.
    func testPlaceSeenAgainCorrectsPositionAndHeading() throws {
        var rng = SeededGenerator(seed: 3)
        let world = (0..<700).map { _ in randomDirection(&rng) * (3 + 3 * uniform(&rng)) }
        let n = 600, w = 2 * Double.pi / 20     // 20 s at 30 pictures a second, once around a circle
        func place(_ t: Double) -> V3 { V3(sin(w * t), 0.2 * sin(2 * w * t), 1 - cos(w * t)) }
        func turned(_ t: Double) -> Rot { Rot(angle: w * t, axis: V3(0, 1, 0)) }
        let up = V3(0, -1, 0)                   // the picture's y axis points down
        var imuT: [Double] = [], gyro: [V3] = [], accel: [V3] = []
        for i in 0...2010 {
            let t = 0.01 * Double(i)
            let a = V3(-w * w * sin(w * t), -0.8 * w * w * sin(2 * w * t), w * w * cos(w * t))
            imuT.append(t)
            gyro.append(V3(0, w, 0) + 0.02 * randomDirection(&rng))
            accel.append(turned(t).inverse.act(a + 9.81 * up) + 0.2 * randomDirection(&rng))
        }
        // The tracks of the second visit (from 15 s on) are new ones; the path has drifted by then.
        let t = (0..<n).map { Double($0) / 30 }
        var ids: [[Int32]] = [], rays: [[SIMD3<Float>]] = []
        for k in 0..<n {
            let seen = inView(world, from: place(t[k]), turned(t[k]))
            ids.append(seen.map { Int32(k < 450 ? $0.id : $0.id + world.count) })
            rays.append(seen.map { SIMD3<Float>(simd_normalize($0.ray + 0.01 * randomDirection(&rng))) })
        }
        func drifted(_ k: Int) -> (p: V3, R: Rot) {
            let share = t[k] / 20
            return (place(t[k]) + share * V3(0.3, 0, 0.2), Rot(angle: 0.05 * share, axis: V3(0, 1, 0)) * turned(t[k]))
        }
        let path = (0..<n).map(drifted)
        let all = [Bool](repeating: true, count: n)
        let odometry = OdometryResult(t: t, R: path.map { $0.R }, p: path.map { $0.p }, posed: all, segment: [Int](repeating: 0, count: n),
                                      keyframes: [], pointIDs: [], points: [], log: [])
        let start = VioResult(t: t, p: path.map { $0.p }, R: path.map { $0.R }, valid: all, fromVision: all, metresFrom: "alignment",
                              odometry: odometry, up: up, scale: [Double](repeating: 1, count: n))
        let a = 0, b = 597
        let onB = Set(inView(world, from: place(t[b]), turned(t[b])).map { $0.id })
        let again = inView(world, from: place(t[a]), turned(t[a])).filter { onB.contains($0.id) }
        XCTAssertGreaterThan(again.count, 15)
        let loop = LoopClosure(a: a, b: b, matches: again.count, inliers: again.count, drift: V3(0, 0, 0), turnDeg: 0,
                               seen: again.map { (Int32($0.id), turned(t[b]).inverse.act(world[$0.id] - place(t[b]))) })
        func error(_ loops: [LoopClosure]) throws -> (metres: Double, degrees: Double) {   // of B as seen from A
            var whole = start
            _ = try XCTUnwrap(refineWithWholeFit(&whole, ids: ids, rays: rays, focal: 250, imuT: imuT, gyro: gyro, accel: accel, loops: loops))
            let p = whole.R[a].inverse.act(whole.p[b] - whole.p[a]), R = whole.R[a].inverse * whole.R[b]
            let trueP = turned(t[a]).inverse.act(place(t[b]) - place(t[a])), trueR = turned(t[a]).inverse * turned(t[b])
            return (simd_length(p - trueP), 2 * asin(min(simd_length((trueR.inverse * R).imag), 1)) * 180 / .pi)
        }
        let without = try error([]), with = try error([loop])
        XCTAssertLessThan(with.metres, 0.5 * without.metres)
        XCTAssertLessThan(with.degrees, 0.6 * without.degrees)
    }

    /// The dim share goes by time: a dim picture stands for twice as long, as there are half as many a second.
    func testDimShareGoesByTime() throws {
        var time: [Double] = [0], light: [Double] = []
        for _ in 0..<300 { light.append(100); time.append(time[time.count - 1] + 1.0 / 60) }   // 5 s bright
        for _ in 0..<150 { light.append(20); time.append(time[time.count - 1] + 1.0 / 30) }    // 5 s dim
        light.append(20)
        XCTAssertEqual(try XCTUnwrap(RateJoin.dimShare(["timestamp": time, "brightness": light])), 0.5, accuracy: 0.01)
    }

    // MARK: - Made-up points

    private func uniform(_ rng: inout SeededGenerator) -> Double { Double(rng.next() >> 11) / 9_007_199_254_740_992 }

    private func randomDirection(_ rng: inout SeededGenerator) -> V3 {
        while true {
            let v = V3(uniform(&rng), uniform(&rng), uniform(&rng)) * 2 - V3(1, 1, 1)
            if simd_length(v) > 0.1 && simd_length(v) < 1 { return simd_normalize(v) }
        }
    }

    /// The points a phone at `place` sees, as unit rays in the camera's axes (z forward).
    private func inView(_ points: [V3], from place: V3, _ R: Rot) -> [(id: Int, ray: V3)] {
        points.enumerated().compactMap { id, X in
            let c = R.inverse.act(X - place)
            return c.z > 0.3 && abs(c.x) < 0.64 * c.z && abs(c.y) < 0.48 * c.z ? (id, simd_normalize(c)) : nil
        }
    }
}
