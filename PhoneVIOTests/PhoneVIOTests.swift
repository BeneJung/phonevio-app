//
//  PhoneVIOTests.swift
//  PhoneVIOTests
//
//  Small checks of the app's own code that need no recording. The algorithm itself is checked
//  on recordings by the Mac tools in scripts/ (final_check, live_check).
//

import XCTest
import simd
@testable import PhoneVIO

class PhoneVIOTests: XCTestCase {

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
}
