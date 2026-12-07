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
//  Only positions are corrected. The orientation comes from the gyro, corrected by the
//  pictures, and its drift between two visits was under a degree where it was measured.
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
    public var windowDeg = 10.0       // how far from where the path expects it a point is looked for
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
                best = LoopClosure(a: a.frame, b: b.frame, matches: pairs.count, inliers: sel.count, drift: drift, turnDeg: turnDeg)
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

// MARK: - Rejoining the map from before a loss

/// After a loss the odometry starts a new map whose size it can only guess (from the speed
/// before the loss), and the accelerometer has to tie the two. ORB-SLAM's relocalisation does
/// it by the pictures instead, and so does this, after the odometry and before the fit to the
/// accelerometer (docs/OWN_VIO.md, "Three ideas from the literature", 3): frames B of the first
/// seconds of the new map are located against the points of frames A from the last seconds
/// of the old map, as loop closing locates a frame against an earlier one. The orientation is
/// shared (the gyro carries it across the loss), so two or more B located in the old map give
/// the new map's size and shift relative to the old one; the new map is then put into the old
/// one's frame and becomes part of it. Maps are taken in order, so a chain of losses joins up.
public struct RejoinConfig {
    public var before = 3.0        // s of the old map before the loss whose described frames are A
    public var after = 4.0         // s of the new map after its start whose described frames are B
    public var windowDeg = 20.0    // how far from where the old map expects it a point is looked for (the phone mostly turned on the spot)
    public var minLocated = 2      // B frames located in the old map
    public var minSpread = 0.05    // spread of the located B positions, over their median distance to the points, with 3 or more
    public var minSpreadTwo = 0.15 // the same with only 2: their misfit says nothing about the size along the line between them
    public var keepMaps = false    // put the new map in the old one's frame but leave it a map of its own in the fit (for checks)
    public var maxRatio = 3.0      // the new map's size against the old one's, within 1/maxRatio ... maxRatio
    public var maxMisfit = 0.25    // how far the B positions are from one size and shift, over their spread

    public init() {}
}

public func rejoinMaps(_ res: OdometryResult, born: [Int: Int], records: [PlaceRecord], focal: Double,
                loop: LoopConfig = LoopConfig(), config cfg: RejoinConfig = RejoinConfig(),
                seed: UInt64 = 0) -> (result: OdometryResult, joined: Int, log: [String]) {
    var out = res
    let N = res.t.count
    var point = Dictionary(uniqueKeysWithValues: zip(res.pointIDs, res.points))
    var log: [String] = []
    var rng = SeededGenerator(seed: seed &+ 91)
    let loose = loop.looseDeg * .pi / 180, tight = loop.tightPx / focal
    let window = Float(cos(cfg.windowDeg * .pi / 180))
    let S = (res.segment.max() ?? -1) + 1
    var joined = 0
    if S < 2 { return (out, 0, ["rejoin: one map, nothing to join"]) }
    let recs = records.filter { $0.frame < N }.sorted { $0.frame < $1.frame }

    for s in 1..<S {
        guard let first = (0..<N).first(where: { out.segment[$0] == s && out.posed[$0] }) else { continue }
        guard let e = (0..<first).last(where: { out.posed[$0] && out.segment[$0] >= 0 && out.segment[$0] != s }) else { continue }
        let old = out.segment[e]
        // A: described frames of the old map shortly before the loss; B: of the new map after its start.
        let As = recs.filter { out.segment[$0.frame] == old && out.posed[$0.frame] && $0.frame <= e && res.t[e] - res.t[$0.frame] <= cfg.before }
        let Bs = recs.filter { out.segment[$0.frame] == s && out.posed[$0.frame] && res.t[$0.frame] - res.t[first] <= cfg.after }
        if As.isEmpty || Bs.isEmpty {
            log.append(String(format: "rejoin map %d at %.2f s: %d described frames before, %d after; not tried", s, res.t[first], As.count, Bs.count))
            continue
        }
        // Points of the old map: placed in it, at or before its last located frame.
        func oldPoint(_ id: Int) -> V3? {
            guard let x = point[id], let b = born[id], b <= e, b >= 0, b < N, out.segment[b] == old else { return nil }
            return x
        }
        var located: [(b: Int, pOld: V3, inliers: Int, depth: Double)] = []
        var fewPoints = 0, fewMatches = 0, fewInliers = 0, misfits = 0
        var oldPerA: [Int] = [], matchesPerPair: [Int] = [], inView: [Int] = []
        for bRec in Bs {
            var best: (pOld: V3, inliers: Int, depth: Double)?
            for aRec in As {
                let ia = aRec.ids.indices.filter { oldPoint(Int(aRec.ids[$0])) != nil }
                oldPerA.append(ia.count)
                if ia.count < loop.minMatches { fewPoints += 1; continue }
                let Rinv = out.R[bRec.frame].inverse
                var bestForB = [Int: (Int, Int)]()
                var seen = 0
                for q in ia {
                    let X = oldPoint(Int(aRec.ids[q]))!
                    let expected = simd_normalize(Rinv.act(X - out.p[e]))   // as if B were where the old map ended
                    if expected.z <= 0 { continue }
                    if abs(expected.x / expected.z) < 0.7 && abs(expected.y / expected.z) < 0.55 { seen += 1 }   // inside a 4:3 picture
                    let ex = SIMD3<Float>(Float(expected.x), Float(expected.y), Float(expected.z))
                    var d1 = Int.max, d2 = Int.max, arg = -1
                    for (m, ray) in bRec.cornerRays.enumerated() where simd_dot(ray, ex) > window {
                        let d = Brief.distance(aRec.desc[q], bRec.cornerDesc[m])
                        if d < d1 { d2 = d1; d1 = d; arg = m } else if d < d2 { d2 = d }
                    }
                    if arg >= 0, d1 <= loop.maxHamming, d2 == Int.max || Double(d1) < loop.ratio * Double(d2) {
                        if let prev = bestForB[arg], prev.0 <= d1 {} else { bestForB[arg] = (d1, q) }
                    }
                }
                inView.append(seen)
                let pairs = bestForB.sorted { $0.key < $1.key }.map { ($0.value.1, $0.key) }
                matchesPerPair.append(pairs.count)
                if pairs.count < loop.minMatches { fewMatches += 1; continue }
                let X = pairs.map { oldPoint(Int(aRec.ids[$0.0]))! }
                let rays = pairs.map { V3(bRec.cornerRays[$0.1]) }
                var Rb = out.R[bRec.frame]
                let (p0, in0) = locate(rays.map { Rb.act($0) }, X, threshold: loose, rng: &rng, iterations: 300, start: out.p[e])
                guard var pb = p0 else { fewInliers += 1; continue }
                var sel = in0.indices.filter { in0[$0] }
                if sel.count < loop.minInliers { fewInliers += 1; continue }
                for round in 0..<3 {
                    let (w, pr) = refinePose(rays: sel.map { rays[$0] }, X: sel.map { X[$0] }, R0: Rb, p0: pb,
                                             sigmaRot: 0.05, sigmaRay: 1.0 / focal)
                    Rb = simd_normalize(Rb * rotation(w)); pb = pr
                    let limit = round == 0 ? 3 * tight : tight
                    sel = rays.indices.filter { angle(Rb.act(rays[$0]), X[$0] - pb) < limit }
                    if sel.count < loop.minInliers { break }
                }
                let turnDeg = simd_length(rotationVector(out.R[bRec.frame].inverse * Rb)) * 180 / .pi
                if sel.count < loop.minInliers || Double(sel.count) < loop.minShare * Double(pairs.count) || turnDeg > loop.maxTurnDeg { misfits += 1; continue }
                let depth = median(sel.map { simd_length(X[$0] - pb) })
                if best == nil || sel.count > best!.inliers { best = (pb, sel.count, depth) }
            }
            if let b = best { located.append((bRec.frame, b.pOld, b.inliers, b.depth)) }
        }
        let head = String(format: "rejoin map %d at %.2f s (old map %d ends %.2f s, loss %.2f s): %d of %d frames located in the old map (pairs: old points per A median %.0f, too few %d; of them in B's picture median %.0f; matches median %.0f, too few %d; too few fitting %d; misfit or turned %d)",
                          s, res.t[first], old, res.t[e], res.t[first] - res.t[e], located.count, Bs.count,
                          median(oldPerA.map(Double.init)), fewPoints, median(inView.map(Double.init)), median(matchesPerPair.map(Double.init)), fewMatches, fewInliers, misfits)
        if located.count < cfg.minLocated { log.append(head); continue }
        // Size r and shift o with p_old = r p_new + o (the orientation is shared).
        let pn = located.map { out.p[$0.b] }, po = located.map { $0.pOld }
        let mn = pn.reduce(V3(0, 0, 0), +) / Double(pn.count), mo = po.reduce(V3(0, 0, 0), +) / Double(po.count)
        var num = 0.0, den = 0.0
        for (a, b) in zip(pn, po) { num += simd_dot(a - mn, b - mo); den += simd_length_squared(a - mn) }
        let spread = (po.map { simd_length_squared($0 - mo) }.reduce(0, +) / Double(po.count)).squareRoot()
        let depth = median(located.map { $0.depth })
        guard den > 0, spread >= (located.count >= 3 ? cfg.minSpread : cfg.minSpreadTwo) * depth else {
            log.append(head + String(format: "; they lie too close together for a size (%.3f of the distance to the points)", spread / max(depth, 1e-9)))
            continue
        }
        let r = num / den, o = mo - r * mn
        let misfit = (zip(pn, po).map { simd_length_squared(r * $0 + o - $1) }.reduce(0, +) / Double(pn.count)).squareRoot()
        guard r > 1 / cfg.maxRatio, r < cfg.maxRatio, misfit <= cfg.maxMisfit * spread else {
            log.append(head + String(format: "; size %.3f, misfit %.2f of the spread: not joined", r, misfit / spread))
            continue
        }
        // The new map into the old one's frame, as part of it.
        var moved = 0
        for k in 0..<N where out.segment[k] == s { out.p[k] = r * out.p[k] + o; if !cfg.keepMaps { out.segment[k] = old } }
        for (id, x) in point {
            if let b = born[id], b >= 0, b < N, res.segment[b] == s { point[id] = r * x + o; moved += 1 }
        }
        joined += 1
        log.append(head + String(format: "; joined (%d located): size %.3f of the guessed one, shift %.3f, misfit %.2f of the spread, %d points moved", located.count, r, simd_length(o), misfit / spread, moved))
    }
    // Maps numbered 0, 1, ... again, in order.
    var number: [Int: Int] = [:]
    for k in 0..<N where out.segment[k] >= 0 {
        if number[out.segment[k]] == nil { number[out.segment[k]] = number.count }
        out.segment[k] = number[out.segment[k]]!
    }
    out.points = res.pointIDs.map { point[$0]! }
    log.append("rejoin: \(joined) of \(S - 1) losses joined")
    return (out, joined, log)
}
