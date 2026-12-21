//
//  LoopClosing.swift
//  Our VIO
//
//  Loop closing for our own odometry, after the recording (docs/OWN_VIO.md, "Four
//  improvements", 1 Dec 2026). The odometry follows points from picture to picture and
//  knows nothing of a place it has been to before, so its error only grows. Here:
//
//  1. While the video is tracked, every half second a frame is described: its tracked
//     points, and several hundred corners found in it anew, each with a description of its
//     surroundings (256 brightness comparisons, BRIEF) that can be compared between
//     pictures taken minutes apart.
//  2. When the path is done, every such frame B is compared with earlier ones A that the
//     path says were taken nearby and looking the same way. A's tracked points that have a
//     place in the map are looked for among B's corners, each only near where the path
//     says it should appear in B. (Comparing the tracked points of both frames found too
//     few: the tracker follows other corners on the second visit.) If enough are found,
//     B's position is worked out from those points alone: where B is as seen from the map
//     of A's time.
//  3. The difference to where the odometry put B is the drift between the two visits. It
//     is spread over the path in between, in proportion to the distance walked (and more
//     where the accelerometer alone carried the position), by least squares.
//
//  That is what happens without the whole fit, and it corrects positions only. With the whole
//  fit (WholeFit.swift) step 3 is not used: the points that fitted go into a second fit as
//  seen once more, in B, which corrects position and orientation. The heading does drift:
//  against motion capture by a median of 1 deg and up to 4 between two visits (TUM-VI room2-6).
//

import Foundation
import simd

public struct LoopConfig {
    public var every = 0.5            // s between two frames that are described
    public var minGap = 15.0          // s between two visits
    public var radius = 1.0           // m between the two positions by the odometry ...
    public var radiusPerMetre = 0.05  // ... plus this per metre of path in between (the drift to expect)
    public var maxAngleDeg = 40.0     // between the two viewing directions
    public var candidates = 3         // earlier frames tried per frame
    public var maxHamming = 60        // of 256 comparisons
    public var corners = 500          // corners described per frame
    public var cornerDistance = 4     // px between them
    // How far from where the path expects it a point is looked for. TUM-VI room2-6, 3 seeds: 2.10 cm
    // at 10, 1.97 at 14; 12 to 20 much the same, 5 far worse (2.65). No difference on the phone recordings.
    public var windowDeg = 14.0
    public var ratio = 0.8            // best against second best
    public var minMatches = 20
    public var minInliers = 15
    public var minShare = 0.5         // of the matches
    public var looseDeg = 2.0         // first search, with the odometry's orientation
    public var tightPx = 6.0          // after the orientation was refined, at the odometry's reference rows (3 px where the corners are found)
    public var maxTurnDeg = 5.0       // orientation drift a loop may show
    public var stepRelSigma = 0.02    // drift of the odometry per metre of path
    public var stepFloor = 0.002      // m
    public var carriedSigma = 0.1     // m/s where the position was not from the map
    public var loopSigma = 0.02       // m

    public init() {}
}

/// One described frame: its tracks that have a description, and corners found anew.
public struct PlaceRecord {
    public var frame: Int
    public var ids: [Int32]
    public var rays: [SIMD3<Float>]   // unit, camera frame
    public var desc: [SIMD4<UInt64>]
    public var cornerRays: [SIMD3<Float>] = []
    public var cornerDesc: [SIMD4<UInt64>] = []
}

public struct LoopClosure {
    public var a: Int, b: Int         // frames
    public var matches: Int, inliers: Int
    public var drift: V3              // B as seen from A's map, less B by the odometry
    public var turnDeg: Double
    public var seen: [(id: Int32, place: V3)] = []   // A's points that fitted: track, and where B sees it (m, B's camera axes)
}

public enum Brief {
    public static let radius = 12
    /// 256 pairs of offsets, the same on every run.
    public static let pairs: [(Int, Int, Int, Int)] = {
        var rng = SeededGenerator(seed: 20261201)
        func offset() -> Int {  // sum of two draws: more pairs near the centre
            let a = Int(rng.next() % 13), b = Int(rng.next() % 13)
            return a + b - 12
        }
        return (0..<256).map { _ in (offset(), offset(), offset(), offset()) }
    }()

    /// Descriptions of the points (working pixels) in an image; nil near the border.
    public static func describe(_ image: GrayImage, _ points: [(x: Float, y: Float)]) -> [SIMD4<UInt64>?] {
        let w = image.width, h = image.height
        // 5 x 5 mean, so that a comparison is between small areas and not single pixels.
        var rowSum = [Float](repeating: 0, count: w * h), smooth = [Float](repeating: 0, count: w * h)
        image.data.withUnsafeBufferPointer { src in
            for y in 0..<h {
                for x in 2..<(w - 2) {
                    let i = y * w + x
                    rowSum[i] = src[i - 2] + src[i - 1] + src[i] + src[i + 1] + src[i + 2]
                }
            }
        }
        for y in 2..<(h - 2) {
            for x in 2..<(w - 2) {
                let i = y * w + x
                smooth[i] = rowSum[i - 2 * w] + rowSum[i - w] + rowSum[i] + rowSum[i + w] + rowSum[i + 2 * w]
            }
        }
        let margin = radius + 3
        return points.map { p in
            let x = Int(p.x.rounded()), y = Int(p.y.rounded())
            guard x >= margin, y >= margin, x < w - margin, y < h - margin else { return nil }
            var d = SIMD4<UInt64>(0, 0, 0, 0)
            let c = y * w + x
            for (k, q) in pairs.enumerated() where smooth[c + q.1 * w + q.0] < smooth[c + q.3 * w + q.2] {
                d[k >> 6] |= UInt64(1) << UInt64(k & 63)
            }
            return d
        }
    }

    /// The strongest corners of an image (smaller eigenvalue of the gradients in a 5 x 5
    /// window), at least `minDistance` px apart and clear of the border.
    public static func corners(_ image: GrayImage, count: Int, minDistance: Int) -> [(x: Float, y: Float)] {
        let w = image.width, h = image.height
        var xx = [Float](repeating: 0, count: w * h), yy = xx, xy = xx
        image.data.withUnsafeBufferPointer { src in
            for y in 1..<(h - 1) {
                for x in 1..<(w - 1) {
                    let i = y * w + x
                    let gx = 0.5 * (src[i + 1] - src[i - 1]), gy = 0.5 * (src[i + w] - src[i - w])
                    xx[i] = gx * gx; yy[i] = gy * gy; xy[i] = gx * gy
                }
            }
        }
        func box(_ a: [Float]) -> [Float] {
            var r = [Float](repeating: 0, count: w * h), o = r
            for y in 0..<h { for x in 2..<(w - 2) { let i = y * w + x; r[i] = a[i - 2] + a[i - 1] + a[i] + a[i + 1] + a[i + 2] } }
            for y in 2..<(h - 2) { for x in 2..<(w - 2) { let i = y * w + x; o[i] = r[i - 2 * w] + r[i - w] + r[i] + r[i + w] + r[i + 2 * w] } }
            return o
        }
        let sxx = box(xx), syy = box(yy), sxy = box(xy)
        let margin = radius + 3
        var found: [(Float, Int)] = []
        var response = [Float](repeating: 0, count: w * h)
        for y in margin..<(h - margin) {
            for x in margin..<(w - margin) {
                let i = y * w + x
                let half = 0.5 * (sxx[i] + syy[i]), d = 0.5 * (sxx[i] - syy[i])
                response[i] = half - (d * d + sxy[i] * sxy[i]).squareRoot()
            }
        }
        for y in margin..<(h - margin) {
            for x in margin..<(w - margin) {
                let i = y * w + x, v = response[i]
                if v > 1, v >= response[i - 1], v > response[i + 1], v >= response[i - w], v > response[i + w] { found.append((v, i)) }
            }
        }
        found.sort { $0.0 > $1.0 }
        var taken = [Bool](repeating: false, count: w * h)
        var out: [(x: Float, y: Float)] = []
        for (_, i) in found {
            if taken[i] { continue }
            let x = i % w, y = i / w
            out.append((Float(x), Float(y)))
            if out.count == count { break }
            for dy in -minDistance...minDistance {
                for dx in -minDistance...minDistance {
                    let xn = x + dx, yn = y + dy
                    if xn >= 0, yn >= 0, xn < w, yn < h { taken[yn * w + xn] = true }
                }
            }
        }
        return out
    }

    public static func distance(_ a: SIMD4<UInt64>, _ b: SIMD4<UInt64>) -> Int {
        let x = a ^ b
        return x[0].nonzeroBitCount + x[1].nonzeroBitCount + x[2].nonzeroBitCount + x[3].nonzeroBitCount
    }
}

/// Finds places seen twice and spreads the drift between the visits over the path.
/// `point`: the place of a track in the odometry's own map, `odometry` its path there and
/// `scale` the metres per unit at each frame; a point is put in metres from the frame A it
/// is used with (its place relative to A, at A's scale), so that a size that changed
/// between the point's first sighting and A does not move it. Returns the shift of
/// every frame (add it to `p`, and to a map point the shift of the frame it was placed
/// at); empty if no place was recognised.
public func closeLoops(records: [PlaceRecord], t: [Double], R: [Rot], p: [V3], valid: [Bool], fromVision: [Bool],
                point: [Int: V3], odometry: [V3], scale: [Double], focal: Double, config cfg: LoopConfig = LoopConfig(),
                seed: UInt64 = 0) -> (shift: [V3], loops: [LoopClosure], log: [String]) {
    let N = t.count
    let recs = records.filter { $0.frame < N && valid[$0.frame] && fromVision[$0.frame] }.sorted { $0.frame < $1.frame }
    if recs.count < 3 { return ([], [], ["loop closing: \(recs.count) described frames, too few"]) }
    var length = [Double](repeating: 0, count: N)      // path up to each frame
    var carried = [Double](repeating: 0, count: N)     // time not located by the map up to each frame
    for k in 1..<N {
        let step = valid[k] && valid[k - 1] ? simd_length(p[k] - p[k - 1]) : 0
        length[k] = length[k - 1] + step
        carried[k] = carried[k - 1] + (fromVision[k] && fromVision[k - 1] ? 0 : t[k] - t[k - 1])
    }
    var rng = SeededGenerator(seed: seed &+ 77)
    let loose = cfg.looseDeg * .pi / 180, tight = cfg.tightPx / focal
    let axis = recs.map { R[$0.frame].act(V3(0, 0, 1)) }
    var loops: [LoopClosure] = []
    var log: [String] = []
    /// A map point in metres, as seen from frame f.
    func place(_ f: Int, _ id: Int) -> V3 { p[f] + scale[f] * (point[id]! - odometry[f]) }
    var tried = 0
    var fewPoints = 0, fewMatches = 0, fewInliers = 0, turned = 0, far = 0
    var matchCounts: [Double] = [], inlierCounts: [Double] = []

    for (j, b) in recs.enumerated() {
        var near: [(Double, Int)] = []
        for i in 0..<j {
            let a = recs[i]
            if t[b.frame] - t[a.frame] < cfg.minGap { break }
            let d = simd_length(p[b.frame] - p[a.frame])
            if d > cfg.radius + cfg.radiusPerMetre * (length[b.frame] - length[a.frame]) { continue }
            if simd_dot(axis[i], axis[j]) < cos(cfg.maxAngleDeg * .pi / 180) { continue }
            near.append((d, i))
        }
        if near.isEmpty { continue }
        near.sort { $0.0 < $1.0 }
        // Not three neighbours in a row: candidates at least 2 s apart.
        var chosen: [Int] = []
        for (_, i) in near where chosen.allSatisfy({ abs(t[recs[$0].frame] - t[recs[i].frame]) > 2 }) {
            chosen.append(i)
            if chosen.count == cfg.candidates { break }
        }
        var best: LoopClosure?
        for i in chosen {
            let a = recs[i]
            tried += 1
            // A's tracks that have a place in the map.
            let ia = a.ids.indices.filter { point[Int(a.ids[$0])] != nil }
            if ia.count < cfg.minMatches { fewPoints += 1; continue }
            // Every such point is looked for among B's corners near where the path expects it.
            var pairs: [(Int, Int)] = []
            let Rinv = R[b.frame].inverse
            let window = cos(cfg.windowDeg * .pi / 180)
            var bestForB = [Int: (Int, Int)]()   // corner of B -> (distance, index in A)
            for q in ia {
                let expected = simd_normalize(Rinv.act(place(a.frame, Int(a.ids[q])) - p[b.frame]))
                if expected.z <= 0 { continue }
                let e = SIMD3<Float>(Float(expected.x), Float(expected.y), Float(expected.z))
                var d1 = Int.max, d2 = Int.max, arg = -1
                for (m, ray) in b.cornerRays.enumerated() where simd_dot(ray, e) > Float(window) {
                    let d = Brief.distance(a.desc[q], b.cornerDesc[m])
                    if d < d1 { d2 = d1; d1 = d; arg = m } else if d < d2 { d2 = d }
                }
                if arg >= 0, d1 <= cfg.maxHamming, d2 == Int.max || Double(d1) < cfg.ratio * Double(d2) {
                    if let old = bestForB[arg], old.0 <= d1 {} else { bestForB[arg] = (d1, q) }
                }
            }
            for (m, v) in bestForB.sorted(by: { $0.key < $1.key }) { pairs.append((v.1, m)) }
            matchCounts.append(Double(pairs.count))
            if pairs.count < cfg.minMatches { fewMatches += 1; continue }
            let X = pairs.map { place(a.frame, Int(a.ids[$0.0])) }
            let rays = pairs.map { V3(b.cornerRays[$0.1]) }
            // Position with the odometry's orientation and a wide limit, then orientation and
            // position together, then the narrow limit.
            var Rb = R[b.frame]
            let d0 = rays.map { Rb.act($0) }
            let (p0, in0) = locate(d0, X, threshold: loose, rng: &rng, iterations: 300, start: p[b.frame])
            guard var pb = p0 else { fewInliers += 1; continue }
            var sel = in0.indices.filter { in0[$0] }
            inlierCounts.append(Double(sel.count))
            if sel.count < cfg.minInliers { fewInliers += 1; continue }
            var turn = V3(0, 0, 0)
            for round in 0..<3 {
                let (w, pr) = refinePose(rays: sel.map { rays[$0] }, X: sel.map { X[$0] }, R0: Rb, p0: pb,
                                         sigmaRot: 0.05, sigmaRay: 1.0 / focal)
                Rb = simd_normalize(Rb * rotation(w)); pb = pr
                turn = rotationVector(R[b.frame].inverse * Rb)
                let limit = round == 0 ? 3 * tight : tight
                sel = rays.indices.filter { angle(Rb.act(rays[$0]), X[$0] - pb) < limit }
                if sel.count < cfg.minInliers { break }
            }
            let turnDeg = simd_length(turn) * 180 / .pi
            if sel.count < cfg.minInliers || Double(sel.count) < cfg.minShare * Double(pairs.count) { fewInliers += 1; continue }
            if turnDeg > cfg.maxTurnDeg { turned += 1; continue }
            // The drift it shows must be one the odometry can have made on the way.
            let drift = pb - p[b.frame]
            if simd_length(drift) > cfg.radius + cfg.radiusPerMetre * (length[b.frame] - length[a.frame]) { far += 1; continue }
            if best == nil || sel.count > best!.inliers {
                best = LoopClosure(a: a.frame, b: b.frame, matches: pairs.count, inliers: sel.count, drift: drift, turnDeg: turnDeg,
                                   seen: sel.map { (a.ids[pairs[$0].0], simd_length(X[$0] - pb) * rays[$0]) })
            }
        }
        if let l = best {
            loops.append(l)
            log.append(String(format: "loop %.2f s -> %.2f s: %d of %d matches fit; B from A by the odometry %.3f m, by the points %.3f m; drift %.3f m, turn %.2f deg",
                              t[l.a], t[l.b], l.inliers, l.matches, simd_length(p[l.b] - p[l.a]), simd_length(p[l.b] + l.drift - p[l.a]),
                              simd_length(l.drift), l.turnDeg))
        }
    }
    log.append("loop closing: \(recs.count) described frames, \(tried) pairs compared, \(loops.count) places recognised"
               + " (too few points with a place \(fewPoints), too few matches \(fewMatches), too few fitting \(fewInliers),"
               + " orientation off \(turned), too far \(far); matches per pair median \(median(matchCounts)) largest \(matchCounts.max() ?? 0),"
               + " fitting at first median \(median(inlierCounts)))")
    if loops.isEmpty { return ([], [], log) }

    // Shift c of every described frame: neighbours alike within what the odometry drifts on
    // the way between them, c(B) - c(A) = drift for every loop, the first one zero.
    let n = recs.count
    let node = Dictionary(uniqueKeysWithValues: recs.enumerated().map { ($1.frame, $0) })
    var H = [Double](repeating: 0, count: n * n)
    var rhs = [[Double]](repeating: [Double](repeating: 0, count: n), count: 3)
    func tie(_ i: Int, _ j: Int, _ value: V3, _ sigma: Double) {
        let w = 1 / (sigma * sigma)
        H[i * n + i] += w; H[j * n + j] += w; H[i * n + j] -= w; H[j * n + i] -= w
        for d in 0..<3 { rhs[d][j] += w * value[d]; rhs[d][i] -= w * value[d] }
    }
    H[0] += 1e8
    for i in 0..<(n - 1) {
        let fa = recs[i].frame, fb = recs[i + 1].frame
        tie(i, i + 1, V3(0, 0, 0), cfg.stepFloor + cfg.stepRelSigma * (length[fb] - length[fa]) + cfg.carriedSigma * (carried[fb] - carried[fa]))
    }
    for l in loops { tie(node[l.a]!, node[l.b]!, l.drift, cfg.loopSigma) }
    var c = [V3](repeating: V3(0, 0, 0), count: n)
    for d in 0..<3 {
        guard let x = choleskySolve(H, rhs[d]) else { return ([], [], log + ["loop closing: the correction could not be solved"]) }
        for i in 0..<n { c[i][d] = x[i] }
    }
    // Every frame: between the two described frames around it, by time.
    var shift = [V3](repeating: V3(0, 0, 0), count: N)
    var i = 0
    for k in 0..<N {
        while i + 1 < n && recs[i + 1].frame <= k { i += 1 }
        if k <= recs[0].frame { shift[k] = c[0] }
        else if i + 1 >= n { shift[k] = c[n - 1] }
        else {
            let ta = t[recs[i].frame], tb = t[recs[i + 1].frame]
            let al = min(max((t[k] - ta) / max(tb - ta, 1e-9), 0), 1)
            shift[k] = c[i] * (1 - al) + c[i + 1] * al
        }
    }
    let drifts = loops.map { simd_length($0.drift) }
    let left = loops.map { simd_length(shift[$0.b] - shift[$0.a] - $0.drift) }
    log.append(String(format: "loop closing: drift between visits median %.3f m, largest %.3f m; left after the correction median %.3f m, largest %.3f m; orientation off by median %.2f deg; shift at the end %.3f m",
                      median(drifts), drifts.max()!, median(left), left.max()!, median(loops.map { $0.turnDeg }), simd_length(shift[N - 1])))
    return (shift, loops, log)
}
