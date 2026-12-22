//
//  KeyframeFeaturesTests.swift
//  PhoneVIOTests
//
//  Checks of the keyframe features (PhoneVIO/OurVIO/KeyframeFeatures.swift): Hamming distances,
//  the same result on every run, the descriptor turning with the picture, corners where a
//  picture has them, and the summary per map point. On the Mac: scripts/feature_check.
//
//  Sources of the method: Rosten & Drummond ECCV 2006 (FAST), Calonder et al. ECCV 2010
//  (BRIEF), Rublee et al. ICCV 2011 (orientation, steering), Mur-Artal et al. T-RO 2015 (map points).
//

import XCTest
import simd
@testable import PhoneVIO

final class KeyframeFeaturesTests: XCTestCase {

    /// A textured picture: seeded noise smoothed twice by a 5 x 5 box, contrast stretched to 0-255.
    static func texture(width w: Int, height h: Int, seed: UInt64) -> GrayImage {
        var rng = SeededGenerator(seed: seed)
        var img = GrayImage(width: w, height: h)
        for i in 0..<(w * h) { img.data[i] = Float(rng.next() % 256) }
        for _ in 0..<2 {
            let s = SteeredBrief.smoothed(img)
            for i in 0..<(w * h) { img.data[i] = s[i] / 25 }
        }
        let inner = (0..<(w * h)).filter { let x = $0 % w, y = $0 / w; return x >= 4 && y >= 4 && x < w - 4 && y < h - 4 }
        let lo = inner.map { img.data[$0] }.min()!, hi = inner.map { img.data[$0] }.max()!
        for i in 0..<(w * h) { img.data[i] = min(max((img.data[i] - lo) / (hi - lo) * 255, 0), 255) }
        return img
    }

    /// The picture turned by `angle` (rad, image axes) about (cx, cy), bilinear.
    static func turned(_ src: GrayImage, by angle: Float, about cx: Float, _ cy: Float) -> GrayImage {
        var out = GrayImage(width: src.width, height: src.height)
        let c = cos(angle), s = sin(angle)
        for y in 0..<src.height {
            for x in 0..<src.width {
                let dx = Float(x) - cx, dy = Float(y) - cy
                let sx = c * dx + s * dy + cx, sy = -s * dx + c * dy + cy   // inverse turn
                let x0 = Int(sx.rounded(.down)), y0 = Int(sy.rounded(.down))
                guard x0 >= 0, y0 >= 0, x0 + 1 < src.width, y0 + 1 < src.height else { continue }
                let ax = sx - Float(x0), ay = sy - Float(y0)
                let i = y0 * src.width + x0
                let top = src.data[i] + ax * (src.data[i + 1] - src.data[i])
                let bottom = src.data[i + src.width] + ax * (src.data[i + src.width + 1] - src.data[i + src.width])
                out.data[y * src.width + x] = top + ay * (bottom - top)
            }
        }
        return out
    }

    func testHammingDistance() {
        let a = Descriptor256(0, 0, 0, 0), ones = Descriptor256(~0, ~0, ~0, ~0)
        XCTAssertEqual(Brief.distance(a, a), 0)
        XCTAssertEqual(Brief.distance(a, ones), 256)
        XCTAssertEqual(Brief.distance(Descriptor256(0b1011, 0, 1 << 63, 0), a), 4)
        XCTAssertEqual(Brief.distance(Descriptor256(5, 6, 7, 8), Descriptor256(8, 7, 6, 5)), Brief.distance(Descriptor256(8, 7, 6, 5), Descriptor256(5, 6, 7, 8)))
    }

    func testPatternIsFixedAndInside() {
        let p = SteeredBrief.pattern
        XCTAssertEqual(p.count, 256)
        let r2 = SteeredBrief.patternRadius * SteeredBrief.patternRadius
        for q in p {
            XCTAssertLessThanOrEqual(Int(q[0]) * Int(q[0]) + Int(q[1]) * Int(q[1]), r2)
            XCTAssertLessThanOrEqual(Int(q[2]) * Int(q[2]) + Int(q[3]) * Int(q[3]), r2)
            XCTAssertFalse(q[0] == q[2] && q[1] == q[3])
        }
        // Every turned pattern stays within the margin once smoothed (box radius 2).
        for bin in SteeredBrief.turned {
            for q in bin { for k in 0..<4 { XCTAssertLessThanOrEqual(abs(Int(q[k])) + 2, SteeredBrief.margin) } }
        }
    }

    func testSameResultOnEveryRun() {
        let img = KeyframeFeaturesTests.texture(width: 320, height: 240, seed: 7)
        var cfg = KeyframeFeatureConfig()
        cfg.corners = 300
        let pts: [(x: Float, y: Float)] = [(100, 100), (160.4, 120.6), (3, 3)]
        let a = extractKeyframeFeatures(img, points: pts, config: cfg), b = extractKeyframeFeatures(img, points: pts, config: cfg)
        XCTAssertEqual(a.corners.count, b.corners.count)
        XCTAssertGreaterThan(a.corners.count, 100)
        for (u, v) in zip(a.corners, b.corners) {
            XCTAssertEqual(u.desc, v.desc); XCTAssertEqual(u.x, v.x); XCTAssertEqual(u.level, v.level); XCTAssertEqual(u.angle, v.angle)
        }
        XCTAssertNil(a.points[2], "too near the border")
        XCTAssertEqual(a.points[0]!.desc, b.points[0]!.desc)
        // Corners on several levels, spread: no two of one level within a grid cell.
        XCTAssertGreaterThanOrEqual(Set(a.corners.map { $0.level }).count, 4)
    }

    func testDescriptorTurnsWithThePicture() {
        let n = 161, c = Float(n / 2)
        let img = KeyframeFeaturesTests.texture(width: n, height: n, seed: 3)
        let base = SteeredBrief.describe(img, [(c, c)])[0]!
        var steered: [Int] = [], plain: [Int] = []
        for deg in stride(from: 15, through: 345, by: 30) {
            let a = Float(deg) * .pi / 180
            let rot = KeyframeFeaturesTests.turned(img, by: a, about: c, c)
            let d = SteeredBrief.describe(rot, [(c, c)])[0]!
            var diff = d.angle - base.angle - a
            while diff > .pi { diff -= 2 * .pi }
            while diff < -.pi { diff += 2 * .pi }
            XCTAssertLessThan(abs(diff), 0.15, "orientation follows the turn (\(deg) deg)")
            steered.append(Brief.distance(base.desc, d.desc))
            // The same pattern not turned (bin of the first angle on both): what plain BRIEF would give.
            let smooth = SteeredBrief.smoothed(rot)
            let unsteered = smooth.withUnsafeBufferPointer { SteeredBrief.describe($0.baseAddress!, n, Int(c), Int(c), base.angle) }
            plain.append(Brief.distance(base.desc, unsteered))
        }
        print("steered BRIEF under turns: Hamming \(steered) ; not steered \(plain)")
        XCTAssertLessThanOrEqual(steered.max()!, 50, "of 256")
        XCTAssertGreaterThan(plain.sorted()[plain.count / 2], 80, "without steering the tests no longer agree")
        // Points of different places differ by about half the bits.
        let other = SteeredBrief.describe(img, [(40, 40), (120, 40), (40, 120)]).map { $0!.desc }
        for o in other { XCTAssertGreaterThan(Brief.distance(base.desc, o), 70) }
    }

    func testCornersOfASquare() {
        var img = GrayImage(width: 120, height: 120)
        for y in 40..<80 { for x in 40..<80 { img.data[y * 120 + x] = 200 } }
        let found = FastCorners.detect(img, threshold: 20, margin: 16)
        for (x, y) in [(40, 40), (79, 40), (40, 79), (79, 79)] {
            XCTAssertTrue(found.contains { abs($0.x - x) <= 2 && abs($0.y - y) <= 2 }, "corner at \(x), \(y)")
        }
        XCTAssertTrue(found.allSatisfy { c in [(40, 40), (79, 40), (40, 79), (79, 79)].contains { abs(c.x - $0.0) <= 3 && abs(c.y - $0.1) <= 3 } },
                      "no corners along the edges")
        XCTAssertTrue(FastCorners.detect(GrayImage(width: 64, height: 64), threshold: 10, margin: 16).isEmpty)
    }

    func testLandmarkSummary() {
        let d0 = Descriptor256(0, 0, 0, 0), d1 = Descriptor256(1, 0, 0, 0), dFar = Descriptor256(~0, ~0, 0, 0)
        func kf(_ frame: Int, _ desc: Descriptor256) -> FeatureKeyframe {
            var k = FeatureKeyframe(frame: frame, width: 640, rows: 480)
            k.trackIDs = [7]; k.trackRays = [SIMD3<Float>(0, 0, 1)]; k.trackDesc = [desc]; k.trackAngle = [0]
            return k
        }
        let X = V3(0, 0, 4)
        let p = [V3(0, 0, 0), V3(1, 0, 0), V3(-1, 0, 0), V3(0, 0, 2)]
        let R = [Rot](repeating: identityRotation, count: 4)
        var cfg = KeyframeFeatureConfig()
        cfg.levels = 8; cfg.scaleFactor = 1.2
        let lm = summariseLandmarks([kf(0, d1), kf(1, dFar), kf(2, d0), kf(3, d0)], R: R, p: p, posed: [true, true, true, false],
                                    points: [7: X], config: cfg)
        XCTAssertEqual(lm.count, 1)
        let m = lm[0]
        XCTAssertEqual(m.keyframes, [0, 1, 2], "the keyframe that was not located is left out")
        XCTAssertTrue(m.descriptor == d0 || m.descriptor == d1, "not the odd one out")
        XCTAssertEqual(m.viewDirection.z, 1, accuracy: 0.05)
        XCTAssertEqual(m.maxDistance / m.minDistance, pow(Double(cfg.scaleFactor), 7), accuracy: 1e-9)
        XCTAssertEqual(m.predictedLevel(distance: m.maxDistance * 2, levels: 8, scaleFactor: 1.2), 0)
        XCTAssertEqual(m.predictedLevel(distance: m.maxDistance / 1.2, levels: 8, scaleFactor: 1.2), 1)
        XCTAssertEqual(m.predictedLevel(distance: m.minDistance / 10, levels: 8, scaleFactor: 1.2), 7)
    }

    func testKeyframeRule() {
        var cfg = KeyframeFeatureConfig()
        cfg.minTracks = 3; cfg.maxGap = 10; cfg.minShared = 0.5; cfg.viewDeg = 3
        let k = KeyframeDescriber(config: cfg)
        let ids: [Int32] = [1, 2, 3, 4]
        let rays = [SIMD3<Float>](repeating: SIMD3<Float>(0, 0, 1), count: 4)
        let img = GrayImage(width: 80, height: 60)
        func take(_ f: Int, _ i: [Int32], _ r: [SIMD3<Float>]) {
            k.take(frame: f, height: 60, working: img, factor: 1, image: nil, ids: i, points: i.map { _ in (40, 30) }, rays: r,
                   ray: { _, _ in SIMD3<Float>(0, 0, 1) })
        }
        take(0, ids, rays)
        XCTAssertEqual(k.keyframes.map { $0.frame }, [0])
        take(1, ids, rays)
        XCTAssertEqual(k.keyframes.count, 1, "nothing changed")
        take(2, [1, 9, 10, 11], rays)
        XCTAssertEqual(k.keyframes.map { $0.frame }, [0, 2], "most tracks are new")
        let turned = [SIMD3<Float>](repeating: simd_normalize(SIMD3<Float>(0.1, 0, 1)), count: 4)
        take(3, [1, 9, 10, 11], turned)
        XCTAssertEqual(k.keyframes.map { $0.frame }, [0, 2, 3], "the view turned by 5.7 deg")
        take(13, [1, 9, 10, 11], turned)
        XCTAssertEqual(k.keyframes.map { $0.frame }, [0, 2, 3, 13], "the gap")
    }
}
