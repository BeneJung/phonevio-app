//
//  feature_check: runs the tests of the keyframe features (PhoneVIOTests/KeyframeFeaturesTests.swift)
//  and of the local map search (PhoneVIOTests/LocalMapSearchTests.swift)
//  on the Mac, then times the extraction on a textured picture of 640 x 480.
//
//  build:  ./build.sh [<out binary>]
//  usage:  feature_check
//
import Foundation

let t = KeyframeFeaturesTests()
var tests: [(String, () -> Void)] = [
    ("Hamming distance", t.testHammingDistance), ("pattern", t.testPatternIsFixedAndInside),
    ("same result", t.testSameResultOnEveryRun), ("turns with the picture", t.testDescriptorTurnsWithThePicture),
    ("corners of a square", t.testCornersOfASquare), ("landmark summary", t.testLandmarkSummary),
    ("keyframe rule", t.testKeyframeRule),
]
let m = LocalMapSearchTests()
tests += [
    ("window corners", m.testWindowCornersAreThePicturesCorners), ("patch aligned back", m.testPatchAlignedBack),
    ("fisheye lens inverts", m.testFisheyeLensInverts), ("vocabulary", m.testVocabularyWordsScoresAndFile), ("defaults", m.testDefaults),
    ("coarse to fine", m.testFinePlacesAreNearerAndFollowTheSamePoints),
]
for (name, test) in tests {
    let before = failures
    test()
    print(failures == before ? "ok      \(name)" : "FAILED  \(name)")
}

// Timing: 640 x 480, 200 tracker points, the default settings.
let img = KeyframeFeaturesTests.texture(width: 640, height: 480, seed: 11)
var rng = SeededGenerator(seed: 5)
let pts = (0..<200).map { _ in (x: Float(rng.below(600) + 20), y: Float(rng.below(440) + 20)) }
let cfg = KeyframeFeatureConfig()
var times: [Double] = []
var count = 0
for _ in 0..<30 {
    let tic = Date()
    let r = extractKeyframeFeatures(img, points: pts, config: cfg)
    times.append(Date().timeIntervalSince(tic) * 1000)
    count = r.corners.count
}
times.sort()
print(String(format: "timing 640x480, 200 points, %d corners: median %.2f ms, fastest %.2f ms", count, times[times.count / 2], times[0]))
print(failures == 0 ? "all passed" : "\(failures) checks failed")
exit(failures == 0 ? 0 : 1)
