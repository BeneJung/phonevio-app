//
//  Trains the place vocabulary of Our VIO (OurVIO/PlaceVocabulary.swift) on the pictures of
//  EuRoC-layout exports (mav0/cam0/data/*.png): every `every`-th picture, averaged in blocks
//  down to about 480 rows, gives up to 1000 corners with steered BRIEF descriptors
//  (OurVIO/KeyframeFeatures.swift). Train only on sequences that are not measured with it.
//
//  build:  ./build.sh [<out binary>]
//  usage:  vocab_train <out.pvoc> <export folder> [<export folder> ...] [every=10 k=10 depth=5]
//
import Foundation
import ImageIO
import CoreGraphics

var folders: [String] = [], every = 10, k = 10, depth = 5
let args = CommandLine.arguments
guard args.count >= 3 else { print("usage: vocab_train <out.pvoc> <export folder> ... [every=10 k=10 depth=5]"); exit(1) }
for a in args.dropFirst(2) {
    let kv = a.split(separator: "=")
    if kv.count == 2, let v = Int(kv[1]) {
        switch kv[0] { case "every": every = v; case "k": k = v; case "depth": depth = v; default: print("unknown \(a)"); exit(1) }
    } else { folders.append(a) }
}

func gray(_ url: URL) -> GrayImage? {
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil), let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var bytes = [UInt8](repeating: 0, count: w * h)
    guard let ctx = CGContext(data: &bytes, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                              space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return nil }
    ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
    let F = max(1, h / 480), W = w / F, H = h / F
    var out = GrayImage(width: W, height: H)
    for y in 0..<H { for x in 0..<W {
        var s = 0
        for dy in 0..<F { for dx in 0..<F { s += Int(bytes[(y * F + dy) * w + x * F + dx]) } }
        out.data[y * W + x] = Float(s) / Float(F * F)
    } }
    return out
}

var fc = KeyframeFeatureConfig()
fc.corners = 1000
var pictures: [[Descriptor256]] = []
for f in folders {
    let dir = URL(fileURLWithPath: f).appendingPathComponent("mav0/cam0/data")
    let files = (try? FileManager.default.contentsOfDirectory(atPath: dir.path))?.filter { $0.hasSuffix(".png") }.sorted() ?? []
    var n = 0
    for (i, name) in files.enumerated() where i % every == 0 {
        guard let g = gray(dir.appendingPathComponent(name)) else { continue }
        pictures.append(extractKeyframeFeatures(g, points: [], config: fc).corners.map { $0.desc })
        n += 1
    }
    print("\(f): \(n) pictures")
}
let total = pictures.reduce(0) { $0 + $1.count }
print("training on \(pictures.count) pictures, \(total) descriptors, k \(k), depth \(depth)")
let tic = Date()
let v = PlaceVocabulary.train(pictures, k: k, depth: depth)
print(String(format: "%d words, %.1f s", v.wordCount, Date().timeIntervalSince(tic)))
try! v.save(to: URL(fileURLWithPath: args[1]))
