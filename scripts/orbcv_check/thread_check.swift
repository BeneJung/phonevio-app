//
//  thread_check.swift (orbcv_check)
//  phonevio: checks that OrbSlamSwift/OrbCV.swift may be called from several threads at once
//
//  Two extractors can run at once (stereo: left and right image, threads mode), so
//  orbcvSwift_resize_linear (which keeps a cache of resize tables) and orbcvSwift_gaussian_blur7 may
//  be called from several threads at once. This computes blur and resize of many images (ORB pyramid sizes and odd sizes, more sizes
//  than the table cache holds, so that it is emptied while other threads use it) on one thread, then
//  again with DispatchQueue.concurrentPerform, and compares bit for bit. Built with the thread
//  sanitizer, so that a data race shows up even when the results happen to agree. Needs no OpenCV.
//  Exit code 0 only if everything is identical (and TSan found nothing; it aborts otherwise).
//
//  build:  swiftc -O -sanitize=thread StrayScanner/OrbSlamSwift/OrbCV.swift \
//              scripts/orbcv_check/thread_check.swift -o <output file>        (from the app folder)
//  usage:  <output file>
//
import Foundation

struct Rng { var s: UInt64
    mutating func next() -> UInt64 { s &+= 0x9E3779B97F4A7C15; var z = s; z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9; z = (z ^ (z >> 27)) &* 0x94D049BB133111EB; return z ^ (z >> 31) }
    mutating func int(_ n: Int) -> Int { Int(next() % UInt64(n)) }
}

/// One job: a source image and the target size of its resize.
struct Job { let w: Int, h: Int, stride: Int, data: [UInt8], dw: Int, dh: Int }

/// Blur and resize of one job, as one byte array.
func run(_ j: Job) -> [UInt8] {
    var blur = [UInt8](repeating: 0, count: j.w * j.h)
    var res = [UInt8](repeating: 0, count: j.dw * j.dh)
    j.data.withUnsafeBufferPointer { p in
        orbcvSwift_gaussian_blur7(p.baseAddress!, &blur, Int32(j.w), Int32(j.h), Int32(j.stride), Int32(j.w))
        orbcvSwift_resize_linear(p.baseAddress!, Int32(j.w), Int32(j.h), Int32(j.stride), &res, Int32(j.dw), Int32(j.dh), Int32(j.dw))
    }
    return blur + res
}

@main
enum ThreadCheck {
    static func main() {
        var rng = Rng(s: 4242)
        var jobs: [Job] = []
        // the ORB pyramid of a 640 x 480 frame (scale 1.2), each level resized from the one before
        var sizes: [(Int, Int)] = [(640, 480)]
        for l in 1..<8 {
            let s = Float(pow(1.2, Double(l)))
            sizes.append((Int((640 / s).rounded(.toNearestOrEven)), Int((480 / s).rounded(.toNearestOrEven))))
        }
        for i in 0..<(sizes.count - 1) { sizes.append(sizes[i]) }
        // odd sizes: many different ones, so that the resize table cache (32 entries) overflows
        for _ in 0..<60 { sizes.append((8 + rng.int(300), 8 + rng.int(200))) }
        for (k, (w, h)) in sizes.enumerated() {
            let stride = w + rng.int(9)
            var d = [UInt8](repeating: 0, count: stride * h)
            for i in 0..<d.count { d[i] = UInt8(truncatingIfNeeded: (i % stride) * 7 + (i / stride) * 13 + rng.int(40)) }
            let (dw, dh): (Int, Int)
            if k + 1 < 8 { (dw, dh) = sizes[k + 1] } else if k < 8 { (dw, dh) = (w / 2, h / 2) } else {
                switch rng.int(3) {
                case 0: (dw, dh) = (Int((Float(w) / 1.2).rounded()), Int((Float(h) / 1.2).rounded()))
                case 1: (dw, dh) = (max(8, w * 2 / 3), max(8, h * 3 / 5))
                default: (dw, dh) = (w + 1 + rng.int(40), h + 1 + rng.int(40))
                }
            }
            jobs.append(Job(w: w, h: h, stride: stride, data: d, dw: dw, dh: dh))
        }

        var failures = 0
        for flavour in [OrbCVResizeFlavour.opencv, .carotene] {
            orbcvSwiftResizeFlavour = flavour
            let reference = jobs.map(run)
            // every job several times, in a shuffled order, on all cores
            var order: [Int] = []
            for _ in 0..<6 { order += Array(0..<jobs.count) }
            for i in stride(from: order.count - 1, to: 0, by: -1) { order.swapAt(i, rng.int(i + 1)) }
            let results = UnsafeMutablePointer<[UInt8]>.allocate(capacity: order.count)
            results.initialize(repeating: [], count: order.count)
            DispatchQueue.concurrentPerform(iterations: order.count) { i in results[i] = run(jobs[order[i]]) }
            var bad = 0
            for i in 0..<order.count where results[i] != reference[order[i]] { bad += 1 }
            results.deinitialize(count: order.count); results.deallocate()
            print("\(flavour): \(order.count) concurrent blur + resize calls on \(jobs.count) images, \(bad) differ from the single-threaded result")
            failures += bad
        }
        print(failures == 0 ? "ALL IDENTICAL" : "\(failures) FAILURE(S)")
        exit(failures == 0 ? 0 : 1)
    }
}
