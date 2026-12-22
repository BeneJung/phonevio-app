//
//  LocalMapSearchTests.swift
//  PhoneVIOTests
//
//  Checks of tracking against the local map (PhoneVIO/OurVIO/LocalMapSearch.swift): the
//  corners in a search window are those of the whole picture there, a patch is placed back
//  where it was cut out to well under a pixel (also with other gain and offset), the lens
//  functions invert each other, the place vocabulary (words, scores, its file, the database),
//  and everything off by default.
//
//  Sources of the method: Rosten & Drummond ECCV 2006 (FAST), Lucas & Kanade IJCAI 1981
//  (patch alignment), Mur-Artal et al. T-RO 2015 (search of the local map), Nistér &
//  Stewénius CVPR 2006 and Gálvez-López & Tardós T-RO 2012 (vocabulary, database).
//

import XCTest
import Foundation
import simd
@testable import PhoneVIO

final class LocalMapSearchTests: XCTestCase {

    func testWindowCornersAreThePicturesCorners() {
        let img = KeyframeFeaturesTests.texture(width: 160, height: 120, seed: 7)
        let all = FastCorners.window(img, x: 80, y: 60, radius: 200, threshold: 10, margin: 16)
        XCTAssertGreaterThan(all.count, 10)
        let part = FastCorners.window(img, x: 80, y: 60, radius: 20, threshold: 10, margin: 16)
        let inner = Set(all.filter { abs($0.x - 80) <= 19 && abs($0.y - 60) <= 19 }.map { $0.y * 1000 + $0.x })
        let got = Set(part.filter { abs($0.x - 80) <= 19 && abs($0.y - 60) <= 19 }.map { $0.y * 1000 + $0.x })
        XCTAssertEqual(inner, got)   // inside the window's border, the suppression sees the same neighbours
    }

    func testPatchAlignedBack() {
        let img = KeyframeFeaturesTests.texture(width: 120, height: 120, seed: 3)
        let (x, y): (Float, Float) = (60.3, 58.7)
        var other = img
        for i in 0..<other.data.count { other.data[i] = 0.7 * img.data[i] + 20 }   // gain and offset
        let patch = LocalMapSearch.sample(img, x, y, 4)
        guard let a = LocalMapSearch.align(other, patch, 4, x + 1.6, y - 1.2) else { return XCTFail("no fit") }
        XCTAssertEqual(a.x, x, accuracy: 0.1)
        XCTAssertEqual(a.y, y, accuracy: 0.1)
        XCTAssertGreaterThan(a.ncc, 0.99)
    }

    func testFisheyeLensInverts() {
        var cfg = RecordingPassConfig()
        cfg.fisheye = [-0.04, -0.004, 0.003, -0.001]
        guard let lens = cfg.lens else { return XCTFail("no lens") }
        for r in [SIMD3<Float>(0.1, -0.2, 1), SIMD3<Float>(-0.6, 0.4, 1), SIMD3<Float>(0.9, 0.2, 1)] {
            let (u, v) = lens.distort(r)
            let back = simd_normalize(lens.undistort(u, v))
            XCTAssertEqual(simd_dot(back, simd_normalize(r)), 1, accuracy: 1e-5)
        }
        XCTAssertNil(RecordingPassConfig().lens)   // a plain pinhole
    }

    func testVocabularyWordsScoresAndFile() {
        var rng = SeededGenerator(seed: 9)
        func random() -> Descriptor256 { Descriptor256(rng.next(), rng.next(), rng.next(), rng.next()) }
        let pictures = (0..<20).map { _ in (0..<60).map { _ in random() } }
        let v = PlaceVocabulary.train(pictures, k: 4, depth: 3)
        XCTAssertGreaterThan(v.wordCount, 10)
        let a = v.vector(pictures[0]), b = v.vector(pictures[1])
        XCTAssertEqual(PlaceVocabulary.score(a, a), 1, accuracy: 1e-4)
        XCTAssertLessThan(PlaceVocabulary.score(a, b), 0.5)
        let url = FileManager.default.temporaryDirectory.appendingPathComponent("test.pvoc")
        try? v.save(to: url)
        guard let back = try? PlaceVocabulary.load(from: url) else { return XCTFail("not read back") }
        for d in pictures[3] { XCTAssertEqual(back.word(d), v.word(d)) }
        let db = PlaceDatabase(vocabulary: v)
        for (i, p) in pictures.enumerated() {
            db.add(PlaceDatabase.Entry(frame: i, segment: 0, vector: v.vector(p), ids: [i], desc: [], R: simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)))
        }
        let found = db.query(v.vector(Array(pictures[7].prefix(40))), count: 1) { _ in true }
        XCTAssertEqual(found.first?.entry, 7)
    }

    /// Off for the live chain; on for the pass after the recording (everything + join, 22 Dec 2026).
    func testDefaults() {
        XCTAssertFalse(LocalMapConfig().on)
        XCTAssertFalse(LocalMapConfig().recover)
        XCTAssertFalse(LocalMapConfig().relocate)
        XCTAssertFalse(LocalMapConfig().join)
        let pass = RecordingPassConfig()
        XCTAssertTrue(pass.localMap.on && pass.localMap.relocate && pass.localMap.join && pass.localMap.reread)
        XCTAssertFalse(pass.localMap.fuse)
        XCTAssertEqual(pass.odometry.meshSeed, 1)
        XCTAssertEqual(pass.odometry.cullBelow, 0)
        XCTAssertTrue(pass.tracker.adaptiveQuality)
        XCTAssertEqual(pass.tracker.tileColumns, 4)
    }
}
