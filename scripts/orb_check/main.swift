//
//  Compares the Swift port of ORB-SLAM3's ORB extractor (OrbSlamSwift/ORBExtractor.swift) with the
//  original C++ ORBextractor, image by image, and self-tests the pure functions of ORBMapPoint.swift.
//  Everything has to be identical (exact Float bit patterns, descriptor bytes); exit code 0 only then.
//
//  build:  see scripts/orb_check/build.sh
//  usage:  orb_check [--features N] [--scale F] [--levels L] [--ini T] [--min T] [--lap X0 X1] <png> [<png> ...]
//  defaults: 1500 features, 1.2, 8 levels, ini 20, min 7, lapping 0 1000 (the app's settings, monocular frame)
//
import Foundation
import simd
import ImageIO
import CoreGraphics
import ORBSLAM3

/// The image as stored, 8-bit grey (no colour conversion).
func gray(_ url: URL) -> (data: [UInt8], width: Int, height: Int)? {
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpace(name: CGColorSpace.genericGrayGamma2_2)!, bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? (buf, w, h) : nil
}

// MARK: arguments

var nFeatures = 1500, nLevels = 8, iniFAST = 20, minFAST = 7
var scaleFactor: Float = 1.2
var lapX0 = 0, lapX1 = 1000
var paths: [String] = []
do {
    var a = Array(CommandLine.arguments.dropFirst())
    func next() -> String { if a.isEmpty { print("missing value"); exit(2) }; return a.removeFirst() }
    while !a.isEmpty {
        let s = a.removeFirst()
        switch s {
        case "--features": nFeatures = Int(next())!
        case "--scale": scaleFactor = Float(next())!
        case "--levels": nLevels = Int(next())!
        case "--ini": iniFAST = Int(next())!
        case "--min": minFAST = Int(next())!
        case "--lap": lapX0 = Int(next())!; lapX1 = Int(next())!
        default: paths.append(s)
        }
    }
}
guard !paths.isEmpty else {
    print("usage: orb_check [--features N] [--scale F] [--levels L] [--ini T] [--min T] [--lap X0 X1] <png> [<png> ...]")
    exit(1)
}

var failures = 0
func fail(_ msg: String) { failures += 1; print("  FAIL: \(msg)") }

// MARK: original and port

struct Kp { var x, y, angle: Float; var octave: Float; var response, size: Float }

/// Extractor settings, as passed to both the C++ and the Swift extractor.
struct Settings { var nFeatures: Int; var scaleFactor: Float; var nLevels: Int; var iniFAST: Int; var minFAST: Int }
let settings = Settings(nFeatures: nFeatures, scaleFactor: scaleFactor, nLevels: nLevels, iniFAST: iniFAST, minFAST: minFAST)
func makeExtractor(_ s: Settings) -> ORBExtractor {
    ORBExtractor(nFeatures: s.nFeatures, scaleFactor: s.scaleFactor, nLevels: s.nLevels, iniThFAST: s.iniFAST, minThFAST: s.minFAST)
}

func runCpp(_ g: [UInt8], _ w: Int, _ h: Int, _ s: Settings) -> (kps: [Kp], desc: [UInt8]) {
    g.withUnsafeBufferPointer { p in
        let n = Int(orbslam3_extract_orb(p.baseAddress, Int32(w), Int32(h), Int32(w), Int32(s.nFeatures), s.scaleFactor, Int32(s.nLevels),
                                         Int32(s.iniFAST), Int32(s.minFAST), Int32(lapX0), Int32(lapX1), nil, nil, 0))
        var k = [Float](repeating: 0, count: max(n, 1) * 6)
        var d = [UInt8](repeating: 0, count: max(n, 1) * 32)
        _ = orbslam3_extract_orb(p.baseAddress, Int32(w), Int32(h), Int32(w), Int32(s.nFeatures), s.scaleFactor, Int32(s.nLevels),
                                 Int32(s.iniFAST), Int32(s.minFAST), Int32(lapX0), Int32(lapX1), &k, &d, Int32(n))
        let kps = (0..<n).map { Kp(x: k[$0 * 6], y: k[$0 * 6 + 1], angle: k[$0 * 6 + 2], octave: k[$0 * 6 + 3], response: k[$0 * 6 + 4], size: k[$0 * 6 + 5]) }
        return (kps, Array(d[0..<(n * 32)]))
    }
}

let extractor = makeExtractor(settings)

func runSwift(_ g: [UInt8], _ w: Int, _ h: Int, _ ex: ORBExtractor) -> (keypoints: [ORBKeyPoint], descriptors: [UInt8], monoCount: Int) {
    g.withUnsafeBufferPointer { ex.extract(gray: $0.baseAddress!, width: w, height: h, stride: w, lappingArea: (lapX0, lapX1)) }
}

func medianMs(_ f: () -> Void) -> Double {
    var t: [Double] = []
    for _ in 0..<5 {
        let s = DispatchTime.now().uptimeNanoseconds
        f()
        t.append(Double(DispatchTime.now().uptimeNanoseconds - s) / 1e6)
    }
    return t.sorted()[2]
}

// MARK: image comparison

var firstDescriptors: [UInt8] = []
var totalFrames = 0, totalKeypoints = 0
var timesCpp: [Double] = [], timesSwift: [Double] = []

/// Compares one image, C++ against Swift. Returns the number of C++ keypoints.
@discardableResult
func compare(_ data: [UInt8], _ width: Int, _ height: Int, _ s: Settings, _ ex: ORBExtractor, timing: Bool) -> Int {
    let cpp = runCpp(data, width, height, s)
    let sw = runSwift(data, width, height, ex)
    if firstDescriptors.isEmpty { firstDescriptors = cpp.desc }
    let nC = cpp.kps.count, nS = sw.keypoints.count
    var diffs: [String] = []
    func note(_ s: String) { if diffs.count < 5 { diffs.append(s) } }
    var sameKp = 0, sameDesc = 0
    for i in 0..<min(nC, nS) {
        let c = cpp.kps[i], s = sw.keypoints[i]
        var ok = true
        func chk(_ name: String, _ a: Float, _ b: Float) {
            if a.bitPattern != b.bitPattern { ok = false; note("[\(i)] \(name): cpp \(a) swift \(b)") }
        }
        chk("x", c.x, s.x); chk("y", c.y, s.y); chk("angle", c.angle, s.angle)
        if Int(c.octave) != s.octave { ok = false; note("[\(i)] octave: cpp \(Int(c.octave)) swift \(s.octave)") }
        chk("response", c.response, s.response); chk("size", c.size, s.size)
        if ok { sameKp += 1 }
        if sw.descriptors.count >= (i + 1) * 32 && cpp.desc[(i * 32)..<(i * 32 + 32)] == sw.descriptors[(i * 32)..<(i * 32 + 32)] { sameDesc += 1 }
        else if sw.descriptors.count >= (i + 1) * 32 {
            let x = zip(cpp.desc[(i * 32)..<(i * 32 + 32)], sw.descriptors[(i * 32)..<(i * 32 + 32)]).map { $0 ^ $1 }.reduce(0) { $0 + $1.nonzeroBitCount }
            note("[\(i)] descriptor: \(x) differing bits")
        }
    }
    if sw.descriptors.count != nS * 32 { fail("swift descriptor bytes \(sw.descriptors.count) != 32 * \(nS)") }
    print("  n_cpp \(nC)  n_swift \(nS)  identical keypoints \(sameKp)  identical descriptors \(sameDesc)")
    if nC != nS { note("count: cpp \(nC) swift \(nS)") }
    if !diffs.isEmpty { print("  first differences:"); diffs.forEach { print("    \($0)") } }
    // Same set in a different order? Match by (x, y, octave).
    if sameKp != nC || nC != nS {
        var keys: [String: Int] = [:]
        for k in cpp.kps { keys["\(k.x.bitPattern),\(k.y.bitPattern),\(Int(k.octave))", default: 0] += 1 }
        for k in sw.keypoints { keys["\(k.x.bitPattern),\(k.y.bitPattern),\(k.octave)", default: 0] -= 1 }
        let same = keys.values.allSatisfy { $0 == 0 }
        print("  same set of keypoints (x, y, octave) in a different order: \(same ? "yes" : "no")")
    }
    // monoCount: ORB-SLAM3 returns monoIndex, the number of keypoints OUTSIDE the lapping area [x0, x1]; it puts
    // those first and the others last (in reverse). The C function returns only the total, so the expected value
    // is counted from the C++ keypoints, and their order must agree with it.
    let outside = { (x: Float) in !(x >= Float(lapX0) && x <= Float(lapX1)) }
    let expectedMono = cpp.kps.filter { outside($0.x) }.count
    let cppOrderOk = cpp.kps.indices.allSatisfy { outside(cpp.kps[$0].x) == ($0 < expectedMono) }
    if !cppOrderOk { fail("C++ keypoints are not ordered outside / inside the lapping area") }
    print("  monoCount swift \(sw.monoCount), expected \(expectedMono) (keypoints outside x in [\(lapX0), \(lapX1)])")
    if sameKp != nC || nC != nS || sameDesc != nC { fail("keypoints or descriptors differ") }
    if sw.monoCount != expectedMono { fail("monoCount \(sw.monoCount) != expected \(expectedMono)") }
    if timing {
        let tc = medianMs { _ = runCpp(data, width, height, s) }
        let ts = medianMs { _ = runSwift(data, width, height, ex) }
        print(String(format: "  time (median of 5): cpp %.2f ms, swift %.2f ms", tc, ts))
        timesCpp.append(tc); timesSwift.append(ts)
    }
    return nC
}

var firstImage: (data: [UInt8], width: Int, height: Int)?
for path in paths {
    print("== \(path)")
    guard let img = gray(URL(fileURLWithPath: path)) else { fail("cannot load image"); continue }
    if firstImage == nil { firstImage = img }
    let r = compare(img.data, img.width, img.height, settings, extractor, timing: true)
    totalFrames += 1; totalKeypoints += r
}

func median(_ v: [Double]) -> Double { v.isEmpty ? 0 : v.sorted()[v.count / 2] }
print("== summary: \(totalFrames) frames, \(totalKeypoints) C++ keypoints compared; "
      + String(format: "median time per frame cpp %.2f ms, swift %.2f ms", median(timesCpp), median(timesSwift)))

// MARK: variants of the first image, still against the C++

if let img = firstImage {
    // Portrait (transposed), a small crop, and scaleFactor 1 (features per level 0/0 = NaN in the C++).
    var tr = [UInt8](repeating: 0, count: img.data.count)
    for y in 0..<img.height { for x in 0..<img.width { tr[x * img.height + y] = img.data[y * img.width + x] } }
    let cw = min(300, img.width), ch = min(200, img.height)
    var crop = [UInt8](repeating: 0, count: cw * ch)
    for y in 0..<ch { for x in 0..<cw { crop[y * cw + x] = img.data[y * img.width + x] } }
    var scale1 = settings; scale1.scaleFactor = 1.0
    let variants: [(String, [UInt8], Int, Int, Settings)] = [
        ("transposed \(img.height)x\(img.width)", tr, img.height, img.width, settings),
        ("crop \(cw)x\(ch)", crop, cw, ch, settings),
        ("scaleFactor 1.0", img.data, img.width, img.height, scale1),
    ]
    for (label, data, w, h, s) in variants {
        print("== variant of the first image: \(label)")
        compare(data, w, h, s, makeExtractor(s), timing: false)
    }
}

// MARK: inputs on which the C++ crashes (Swift only: must not crash, the bad levels give no keypoints)

print("== Swift only, inputs on which the C++ crashes")
do {
    // (width, height, levels); pixels from the first image's top-left corner, or noise. The C++ fails with cv::Exception in
    // resize (0 px level), std::length_error or a segfault in DistributeOctTree.
    var rng = SplitMix(s: 7)
    let cases: [(Int, Int, Int)] = [(1, 1, 8), (1, 480, 8), (3, 3, 20), (640, 480, 40), (64, 48, 8), (300, 40, 8),
                                    (143, 255, 8), (640, 480, 16)]
    for (w, h, l) in cases {
        var data: [UInt8]
        if let img = firstImage, w <= img.width, h <= img.height {
            data = [UInt8](repeating: 0, count: w * h)
            for y in 0..<h { for x in 0..<w { data[y * w + x] = img.data[y * img.width + x] } }
        } else {
            data = (0..<(w * h)).map { _ in UInt8(truncatingIfNeeded: rng.next()) }
        }
        var s = settings; s.nLevels = l
        let r = runSwift(data, w, h, makeExtractor(s))
        let octOk = r.keypoints.allSatisfy { $0.octave >= 0 && $0.octave < l }
        print("  \(w)x\(h), \(l) levels: \(r.keypoints.count) keypoints")
        if !octOk || r.descriptors.count != 32 * r.keypoints.count { fail("\(w)x\(h) \(l) levels: bad result") }
    }
}

// MARK: self-tests of ORBMapPoint.swift

print("== self-tests ORBMapPoint")

struct SplitMix { var s: UInt64
    mutating func next() -> UInt64 { s &+= 0x9E3779B97F4A7C15; var z = s; z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9; z = (z ^ (z >> 27)) &* 0x94D049BB133111EB; return z ^ (z >> 31) }
}
func popcountDistance(_ a: ArraySlice<UInt8>, _ b: ArraySlice<UInt8>) -> Int {
    zip(a, b).reduce(0) { $0 + ($1.0 ^ $1.1).nonzeroBitCount }
}

// DescriptorDistance against a plain popcount, 10000 random pairs
do {
    var rng = SplitMix(s: 12345)
    var bad = 0
    for _ in 0..<10000 {
        let a = (0..<32).map { _ in UInt8(truncatingIfNeeded: rng.next()) }
        let b = (0..<32).map { _ in UInt8(truncatingIfNeeded: rng.next()) }
        let ref = popcountDistance(a[...], b[...])
        let d1 = a.withUnsafeBufferPointer { pa in b.withUnsafeBufferPointer { pb in orbDescriptorDistance(pa.baseAddress!, pb.baseAddress!) } }
        let d2 = orbDescriptorDistance(a[...], b[...])
        if d1 != ref || d2 != ref { bad += 1 }
    }
    print("  descriptor distance, 10000 random pairs: \(bad) wrong")
    if bad != 0 { fail("orbDescriptorDistance") }
}

// Distinctive descriptor against the direct version of MapPoint::ComputeDistinctiveDescriptors
func referenceDistinctive(_ d: [ArraySlice<UInt8>]) -> Int? {
    let n = d.count
    if n == 0 { return nil }
    var best = Int.max, bestIdx = 0
    for i in 0..<n {
        var row = (0..<n).map { popcountDistance(d[i], d[$0]) }   // includes the 0 for itself, as ORB-SLAM3's matrix does
        row.sort()
        let median = row[Int(0.5 * Double(n - 1))]
        if median < best { best = median; bestIdx = i }
    }
    return bestIdx
}
do {
    let total = firstDescriptors.count / 32
    var bad = 0, cases = 0
    if orbDistinctiveDescriptorIndex([]) != nil { bad += 1 }
    var start = 0
    for size in 2...10 {
        for rep in 0..<20 {
            let off = (start + rep * 37) % max(total - size, 1)
            if total < size { continue }
            let group = (0..<size).map { firstDescriptors[((off + $0) * 32)..<((off + $0) * 32 + 32)] }
            cases += 1
            if orbDistinctiveDescriptorIndex(group) != referenceDistinctive(group) { bad += 1 }
        }
        start += 101
    }
    // all descriptors identical: first one must win
    let same = Array(repeating: firstDescriptors.prefix(32), count: 4)
    if !firstDescriptors.isEmpty { cases += 1; if orbDistinctiveDescriptorIndex(same) != 0 { bad += 1 } }
    print("  distinctive descriptor, \(cases) groups of 1..10: \(bad) wrong")
    if bad != 0 || cases == 0 { fail("orbDistinctiveDescriptorIndex") }
}

// predictScale and normal/depth on hand-made cases (scale factors 1, 2, 4, 8)
func near(_ a: Float, _ b: Float) -> Bool { abs(a - b) < 1e-5 * max(1, abs(b)) }
func nearV(_ a: SIMD3<Float>, _ b: SIMD3<Float>) -> Bool { near(a.x, b.x) && near(a.y, b.y) && near(a.z, b.z) }
let sf: [Float] = [1, 2, 4, 8]
do {
    let failuresBefore = failures
    // A: point (0,0,10), one observer at the origin which is also the reference, octave 0.
    //    normal = (0,0,10)/10 = (0,0,1); max = 10 * 1 = 10; min = 10 / 8 = 1.25.
    let a = orbNormalAndDepth(position: [0, 0, 10], observerCenters: [[0, 0, 0]], referenceCenter: [0, 0, 0], referenceOctave: 0, scaleFactors: sf)!
    if !(nearV(a.normal, [0, 0, 1]) && near(a.maxDistance, 10) && near(a.minDistance, 1.25)) { fail("normal/depth case A: \(a)") }
    // invariance: min * 0.8 = 1.0, max * 1.2 = 12
    if !(near(a.minDistanceInvariance, 1.0) && near(a.maxDistanceInvariance, 12)) { fail("invariance case A") }
    // B: same, octave 2: max = 10 * 4 = 40; min = 40 / 8 = 5.
    let b = orbNormalAndDepth(position: [0, 0, 10], observerCenters: [[0, 0, 0]], referenceCenter: [0, 0, 0], referenceOctave: 2, scaleFactors: sf)!
    if !(nearV(b.normal, [0, 0, 1]) && near(b.maxDistance, 40) && near(b.minDistance, 5)) { fail("normal/depth case B: \(b)") }
    // C: observers (0,0,0) and (10,0,10); directions (0,0,1) and (-1,0,0); mean = (-0.5,0,0.5) (not normalised);
    //    reference (0,0,0), octave 1: max = 10 * 2 = 20; min = 20 / 8 = 2.5.
    let c = orbNormalAndDepth(position: [0, 0, 10], observerCenters: [[0, 0, 0], [10, 0, 10]], referenceCenter: [0, 0, 0], referenceOctave: 1, scaleFactors: sf)!
    if !(nearV(c.normal, [-0.5, 0, 0.5]) && near(c.maxDistance, 20) && near(c.minDistance, 2.5)) { fail("normal/depth case C: \(c)") }
    // D: reference centre (0,3,4) is 5 + ... distance |(0,0,10)-(0,3,4)| = sqrt(9+36) = 6.708204; octave 3: max = 6.708204 * 8
    let d = orbNormalAndDepth(position: [0, 0, 10], observerCenters: [[0, 3, 4]], referenceCenter: [0, 3, 4], referenceOctave: 3, scaleFactors: sf)!
    if !(nearV(d.normal, [0, -3, 6] / Float(45).squareRoot()) && near(d.maxDistance, 6.708204 * 8) && near(d.minDistance, 6.708204)) { fail("normal/depth case D: \(d)") }

    // E: no observers: the C++ returns early and keeps the old values, Swift returns nil.
    if orbNormalAndDepth(position: [0, 0, 10], observerCenters: [], referenceCenter: [0, 0, 0], referenceOctave: 0, scaleFactors: sf) != nil {
        fail("normal/depth case E: no observers must give nil")
    }

    // predictScale with max distance 10 (case A), log(2), 4 levels: nScale = ceil(log(10 / dist) / log 2), clamped to 0...3
    let ls = Float(log(2.0))
    let cases: [(Float, Int)] = [
        (10, 0),    // ratio 1, log 0 -> 0
        (4, 2),     // ratio 2.5, log2 = 1.32 -> 2
        (3, 2),     // ratio 3.33, log2 = 1.74 -> 2
        (1.2, 4 - 1), // ratio 8.33, log2 = 3.06 -> 4 -> clamped to 3
        (1, 3),     // ratio 10, log2 = 3.32 -> 4 -> clamped to 3
        (100, 0),   // ratio 0.1, log2 = -3.3 -> ceil -3 -> clamped to 0
        (6, 1),     // ratio 1.67, log2 = 0.74 -> 1
    ]
    for (dist, expect) in cases {
        let got = a.predictScale(currentDistance: dist, logScaleFactor: ls, nLevels: 4)
        if got != expect { fail("predictScale(\(dist)) = \(got), expected \(expect)") }
    }
    print("  normal/depth and predictScale hand cases: \(failures == failuresBefore ? "ok" : "see FAIL lines")")
}

print(failures == 0 ? "ALL IDENTICAL" : "\(failures) FAILURE(S)")
exit(failures == 0 ? 0 : 1)
