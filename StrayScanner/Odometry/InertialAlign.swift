//
//  InertialAlign.swift
//  phone2vio odometry on the phone
//
//  Metric scale, gravity and gap bridging for the visual odometry, from the accelerometer:
//  the port of phone2vio/vio/inertial.py.
//
//  The accelerometer measures specific force f in the phone frame; with the orientation R
//  the acceleration in the world frame is p'' = R (f - b) + g (b: bias, g: gravity).
//  Integrate twice: W(t) = double integral of R f, B(t) = double integral of R. Then
//      q(t) = s p_vo(t) - W(t) + B(t) b - 1/2 g t^2
//  is a straight line in t inside one map segment (s: metres per odometry unit), so its
//  second difference over three frames is zero: linear in s, g and b, without velocities.
//  Scale and gravity are piecewise linear in time, because the odometry drifts in both.
//  Where the odometry had no map, the position is carried by the same equation.
//

import Foundation
import simd

struct InertialAlignConfig {
    var spans: [Double] = [0.5, 1.0]   // s, half-width of the three-frame stencils
    var scaleNode = 3.0                // s between two scale values within a segment
    var scaleStepSigma = InertialAlignConfig.checkScaleStepSigma   // allowed relative change between two scale values
    static var checkScaleStepSigma = 0.15
    var gravityNode = 4.0              // s between two gravity values
    var gravityStepSigma = 1.0         // m/s^2 between two gravity values
    var biasSigma = 0.15               // m/s^2, prior on the accelerometer bias
    var velocitySpan = 0.4             // s, for the velocity at a segment end
    var stencilSigma = 0.01            // m
    var velocitySigma = 0.03           // m/s, plus gapAccelSigma times the gap length
    var gapAccelSigma = 0.15           // m/s^2
    // Allowed relative change of the scale from the end of one map segment to the start of
    // the next (0: none, each segment on its own). The odometry starts a new map at the speed
    // the old one ended with, so their scales start alike; a segment too short for
    // equations of its own then keeps its neighbour's scale instead of an arbitrary one.
    var segmentStepSigma = InertialAlignConfig.checkSegmentStepSigma
    static var checkSegmentStepSigma = 0.15   // the default; the check tools change it
    // Which side of a stencil equation carries the error: each is divided by the scale to
    // this power. 0: scale times the path's second difference against the accelerometer;
    // noise in the path then pulls the scale towards zero. 1: the path's second difference
    // against the accelerometer over the scale; noise in the accelerometer side pulls the
    // scale up. 0.5: both sides alike; the scale is then the ratio of the two sides' sizes.
    var pathSide = InertialAlignConfig.checkPathSide
    static var checkPathSide = 0.0
    // The same power added where the pictures gave little: a frame whose position rests on
    // `weakBelow` points or fewer gets all of `pathSideWeak` on top, one with `strongAbove`
    // or more none. There the path is the noisier side, and the first form of the equation
    // gives a path that is too small (docs/OWN_VIO.md, "The size where vision is weak").
    var pathSideWeak = InertialAlignConfig.checkPathSideWeak
    static var checkPathSideWeak = 0.0
    var weakBelow = InertialAlignConfig.checkWeakBelow
    static var checkWeakBelow = 30.0
    var strongAbove = InertialAlignConfig.checkStrongAbove
    static var checkStrongAbove = 90.0
}

struct InertialAlignment {
    var p: [V3]            // metric positions, odometry world frame
    var source: [Int]      // 0 none, 1 vision, 2 accelerometer only
    var scale: [Double]    // metres per odometry unit at each frame (nan outside segments)
    var gravity: [V3]      // per frame, |g| = 9.81
    var gravityFreeNorm: Double
    var accelBias: V3
    var stencils: [Int]    // per segment
    var log: [String]
}

/// Piecewise linear function of time on several disjoint intervals (one per group).
private struct Nodes {
    var t: [[Double]] = []
    var off: [Int] = [0]
    var n: Int { off[off.count - 1] }

    init(_ spans: [(Double, Double)], spacing: Double) {
        for (a, b) in spans {
            let m = max(1, Int(((b - a) / spacing).rounded(.up))) + 1
            let end = max(b, a + 1e-6)
            t.append((0..<m).map { a + (end - a) * Double($0) / Double(m - 1) })
            off.append(off[off.count - 1] + m)
        }
    }

    /// The two values around tq and their weights.
    func weights(_ group: Int, _ tq: Double) -> (i0: Int, i1: Int, w0: Double, w1: Double) {
        let tn = t[group]
        var j = 0
        while j + 1 < tn.count && tn[j + 1] <= tq { j += 1 }
        j = min(max(j, 0), tn.count - 2)
        let al = min(max((tq - tn[j]) / (tn[j + 1] - tn[j]), 0), 1)
        return (off[group] + j, off[group] + j + 1, 1 - al, al)
    }

    /// Pairs of neighbouring values within a group.
    var steps: [(Int, Int)] {
        var out: [(Int, Int)] = []
        for g in 0..<t.count { for j in 0..<(t[g].count - 1) { out.append((off[g] + j, off[g] + j + 1)) } }
        return out
    }
}

/// Index ranges [a, b) where mask is true.
private func runs(_ mask: [Bool]) -> [(Int, Int)] {
    var out: [(Int, Int)] = []
    var start = -1
    for i in 0...mask.count {
        let on = i < mask.count && mask[i]
        if on && start < 0 { start = i }
        if !on && start >= 0 { out.append((start, i)); start = -1 }
    }
    return out
}

func inertialAlign(t: [Double], R: [Rot], p: [V3], posed: [Bool], segment: [Int],
                   imuT: [Double], gyro gyroRate: [V3], accel: [V3], fitting: [Int] = [],
                   config cfg: InertialAlignConfig = InertialAlignConfig()) -> InertialAlignment? {
    let G = 9.81
    let N = t.count
    let S = (segment.max() ?? -1) + 1
    if S <= 0 || N < 3 { return nil }
    var notes: [String] = []

    // World-frame integrals of the accelerometer along the odometry's orientation.
    let gyro = GyroRotation(t: imuT, rate: gyroRate)
    var keep: [Int] = []
    for i in 0..<imuT.count where keep.isEmpty || imuT[i] > imuT[keep[keep.count - 1]] { keep.append(i) }
    let it = gyro.t
    var a = [V3](), Rm = [M3]()
    a.reserveCapacity(it.count); Rm.reserveCapacity(it.count)
    let gyroAtFrames = t.map { gyro.at($0) }
    var k = 1
    for (m, ti) in it.enumerated() {
        // Orientation at each IMU sample: the nearest frame's, turned on by the gyro.
        while k < N - 1 && t[k] < ti { k += 1 }
        let kk = abs(t[k - 1] - ti) < abs(t[k] - ti) ? k - 1 : k
        let Rs = R[kk] * (gyroAtFrames[kk].inverse * gyro.R[m])
        a.append(Rs.act(accel[keep[m]]))
        Rm.append(M3(Rs))
    }
    let V = integral(a, it), VB = integral(Rm, it)
    let W = integral(V, it), B = integral(VB, it)
    let Vt = t.map { interpolate($0, it, V, mixV) }, Wt = t.map { interpolate($0, it, W, mixV) }
    let VBt = t.map { interpolate($0, it, VB, mixM) }, Bt = t.map { interpolate($0, it, B, mixM) }

    var dts: [Double] = []
    for i in 1..<N { dts.append(t[i] - t[i - 1]) }
    let fps = 1.0 / median(dts)
    var allRuns: [(Int, Int, Int)] = []
    var segSpan: [(Double, Double)] = []
    for s in 0..<S {
        let mask = (0..<N).map { posed[$0] && segment[$0] == s }
        for (ra, rb) in runs(mask) { allRuns.append((ra, rb, s)) }
        guard let f = mask.firstIndex(of: true), let l = mask.lastIndex(of: true) else { return nil }
        segSpan.append((t[f], t[l]))
    }
    allRuns.sort { $0.0 != $1.0 ? $0.0 < $1.0 : $0.1 < $1.1 }
    let sc = Nodes(segSpan, spacing: cfg.scaleNode)
    let gr = Nodes([(t[0], t[N - 1])], spacing: cfg.gravityNode)
    let ns = sc.n, ng = 3 * gr.n
    let ncol = ns + ng + 3

    // Equations: each is a 3-vector, sum(c * s[idx] * vec) + sum(c * g[idx]) + B b = y.
    var A: [Double] = [], y: [Double] = []
    var rowScale: [(i0: Int, i1: Int, w0: Double, w1: Double, seg: Int, power: Double)?] = []   // per equation: the scale it is divided by, and to which power
    var pendingScale: (i0: Int, i1: Int, w0: Double, w1: Double, seg: Int, power: Double)? = nil
    /// The power for a stencil around frame i (see `pathSide`, `pathSideWeak`).
    func power(_ i: Int) -> Double {
        var out = cfg.pathSide
        if cfg.pathSideWeak > 0, fitting.count == N {
            // The weakest of the frames around, over the span of the longest stencil.
            let half = max(1, Int(((cfg.spans.max() ?? 1) * fps).rounded()))
            var least = Int.max
            for j in max(0, i - half)...min(N - 1, i + half) where posed[j] { least = min(least, fitting[j]) }
            let q = min(max((Double(least) - cfg.weakBelow) / max(cfg.strongAbove - cfg.weakBelow, 1), 0), 1)
            out += cfg.pathSideWeak * (1 - q)
        }
        return out
    }
    func add(_ scaleTerms: [(Int, Double, V3)], _ gravityTerms: [(Int, Double)], _ Bterm: M3, _ rhs: V3, _ weight: Double) {
        var rows = [Double](repeating: 0, count: 3 * ncol)
        for (idx, c, vec) in scaleTerms { for r in 0..<3 { rows[r * ncol + idx] += c * vec[r] } }
        for (idx, c) in gravityTerms { for r in 0..<3 { rows[r * ncol + ns + 3 * idx + r] += c } }
        for r in 0..<3 { for c in 0..<3 { rows[r * ncol + ns + ng + c] = Bterm[c, r] } }
        A.append(contentsOf: rows.map { $0 * weight })
        for r in 0..<3 { y.append(rhs[r] * weight) }
        rowScale.append(pendingScale)
        pendingScale = nil
    }
    /// factor * s(mid time) * (p_j - p_i) as terms on the two scale values.
    func scaleTerms(_ seg: Int, _ i: Int, _ j: Int, _ factor: Double) -> [(Int, Double, V3)] {
        let w = sc.weights(seg, 0.5 * (t[i] + t[j]))
        let step = p[j] - p[i]
        return [(w.i0, factor * w.w0, step), (w.i1, factor * w.w1, step)]
    }
    func gravityTerms(_ tq: Double, _ factor: Double) -> [(Int, Double)] {
        let w = gr.weights(0, tq)
        return [(w.i0, factor * w.w0), (w.i1, factor * w.w1)]
    }

    // Stencils: the second difference of q is zero.
    var count = [Int](repeating: 0, count: S)
    var nStencils = 0
    let wSt = 1.0 / cfg.stencilSigma
    for s in 0..<S {
        let mask = (0..<N).map { posed[$0] && segment[$0] == s }
        for (ra, rb) in runs(mask) {
            for span in cfg.spans {
                let n = max(2, Int((span * fps).rounded()))
                let step = max(1, n / 3)
                var i1 = ra + n
                while i1 < rb - n {
                    let i0 = i1 - n, i2 = i1 + n
                    let ta = t[i1] - t[i0], tb = t[i2] - t[i1]
                    let tm = 0.5 * (ta + tb)
                    let wa = tm / ta, wb = tm / tb
                    let pw = power(i1)
                    if pw > 0 { let w = sc.weights(s, t[i1]); pendingScale = (w.i0, w.i1, w.w0, w.w1, s, pw) }
                    add(scaleTerms(s, i1, i2, wb) + scaleTerms(s, i0, i1, -wa),
                        gravityTerms(t[i1], -0.5 * (tb * tb * wb + ta * ta * wa)),
                        (Bt[i2] - Bt[i1]) * wb - (Bt[i1] - Bt[i0]) * wa,
                        (Wt[i2] - Wt[i1]) * wb - (Wt[i1] - Wt[i0]) * wa, wSt)
                    count[s] += 1
                    nStencils += 1
                    i1 += step
                }
            }
        }
    }
    // Gaps: velocity at the start of a segment = velocity at the end of the one before,
    // carried across by the accelerometer.
    let nv = max(3, Int((cfg.velocitySpan * fps).rounded()))
    var seen = Set<Int>()
    var prev: (Int, Int, Int)? = nil
    for (ra, rb, s) in allRuns {
        if !seen.contains(s), let (pa, pb, ps) = prev {
            let e = pb - 1
            let i = max(pa, e - nv), j = min(rb - 1, ra + nv)
            if e - i >= 2 && j - ra >= 2 {
                let te = t[e] - t[i], ta = t[j] - t[ra], dg = t[ra] - t[e]
                let dWa = Wt[j] - Wt[ra] - Vt[ra] * ta
                let dBa = Bt[j] - Bt[ra] - VBt[ra] * ta
                let dWe = Wt[e] - Wt[i] - Vt[i] * te
                let dBe = Bt[e] - Bt[i] - VBt[i] * te
                let tg = 0.5 * (t[e] + t[ra])
                add(scaleTerms(s, ra, j, 1 / ta) + scaleTerms(ps, i, e, -1 / te),
                    gravityTerms(tg, -0.5 * ta + 0.5 * te - te - dg),
                    dBa * (1 / ta) - dBe * (1 / te) + (VBt[e] - VBt[i]) + (VBt[ra] - VBt[e]),
                    dWa / ta - dWe / te + (Vt[e] - Vt[i]) + (Vt[ra] - Vt[e]),
                    1.0 / (cfg.velocitySigma + cfg.gapAccelSigma * dg))
            }
        }
        seen.insert(s)
        prev = (ra, rb, s)
    }
    if nStencils < 20 { return nil }  // too few located frames in a row
    let m = y.count

    // 1. Start: constant scale per segment, one gravity vector, no bias (linear).
    let n0 = S + 3
    var H = [Double](repeating: 0, count: n0 * n0), rhs = [Double](repeating: 0, count: n0)
    var row0 = [Double](repeating: 0, count: n0)
    for r in 0..<m {
        for c in 0..<n0 { row0[c] = 0 }
        for s in 0..<S { for c in sc.off[s]..<sc.off[s + 1] { row0[s] += A[r * ncol + c] } }
        for node in 0..<gr.n { for d in 0..<3 { row0[S + d] += A[r * ncol + ns + 3 * node + d] } }
        for i in 0..<n0 where row0[i] != 0 {
            rhs[i] += row0[i] * y[r]
            for j in 0..<n0 { H[i * n0 + j] += row0[i] * row0[j] }
        }
    }
    var trace = 0.0
    for i in 0..<n0 { trace += H[i * n0 + i] }
    for i in 0..<n0 { H[i * n0 + i] += 1e-12 * trace }
    guard let x0 = choleskySolve(H, rhs) else { return nil }
    let gFree = V3(x0[S], x0[S + 1], x0[S + 2])
    let positive = x0[0..<S].filter { $0 > 0 }
    if positive.isEmpty { return nil }  // the accelerometer does not fix the scale
    let fill = median(Array(positive))
    var s0 = (0..<S).map { x0[$0] > 0 ? x0[$0] : fill }
    if cfg.segmentStepSigma > 0 {
        // A segment without equations of its own starts from the one before.
        for s in 0..<S where count[s] == 0 { s0[s] = s > 0 ? s0[s - 1] : fill }
    }

    // 2. Scale and gravity piecewise linear, |g| = 9.81, bias under a prior, robust.
    let sSteps = sc.steps, gSteps = gr.steps
    func unpack(_ x: [Double]) -> [Double] {
        var out = x
        for i in 0..<ns { out[i] = exp(x[i]) }
        for node in 0..<gr.n {
            let v = V3(x[ns + 3 * node], x[ns + 3 * node + 1], x[ns + 3 * node + 2])
            let u = v / simd_length(v) * G
            out[ns + 3 * node] = u.x; out[ns + 3 * node + 1] = u.y; out[ns + 3 * node + 2] = u.z
        }
        return out
    }
    func residuals(_ x: [Double]) -> [Double] {
        let u = unpack(x)
        var out = [Double](repeating: 0, count: m)
        A.withUnsafeBufferPointer { ap in
            for r in 0..<m {
                var sum = -y[r]
                let row = ap.baseAddress! + r * ncol
                for c in 0..<ncol { sum += row[c] * u[c] }
                if let q = rowScale[r / 3] { sum *= pow(s0[q.seg] / (u[q.i0] * q.w0 + u[q.i1] * q.w1), q.power) }
                out[r] = sum
            }
        }
        for d in 0..<3 { out.append(x[ns + ng + d] / cfg.biasSigma) }
        for (i, j) in sSteps { out.append((x[j] - x[i]) / cfg.scaleStepSigma) }
        if cfg.segmentStepSigma > 0 {
            for s in 1..<max(1, S) { out.append((x[sc.off[s]] - x[sc.off[s] - 1]) / cfg.segmentStepSigma) }
        }
        for (i, j) in gSteps { for d in 0..<3 { out.append((x[ns + 3 * j + d] - x[ns + 3 * i + d]) / cfg.gravityStepSigma) } }
        return out
    }
    var start = [Double](repeating: 0, count: ncol)
    for s in 0..<S { for c in sc.off[s]..<sc.off[s + 1] { start[c] = Foundation.log(s0[s]) } }
    for node in 0..<gr.n { start[ns + 3 * node] = gFree.x; start[ns + 3 * node + 1] = gFree.y; start[ns + 3 * node + 2] = gFree.z }
    let sol = unpack(leastSquares(start, huber: 2.0, maxIterations: 200, residuals))
    let sNodes = Array(sol[0..<ns])
    let gNodes = (0..<gr.n).map { V3(sol[ns + 3 * $0], sol[ns + 3 * $0 + 1], sol[ns + 3 * $0 + 2]) }
    let ba = V3(sol[ns + ng], sol[ns + ng + 1], sol[ns + ng + 2])
    let gT = t.map { tq -> V3 in
        let w = gr.weights(0, tq)
        return gNodes[w.i0] * w.w0 + gNodes[w.i1] * w.w1
    }
    func scaleAt(_ seg: Int, _ tq: Double) -> Double {
        let w = sc.weights(seg, tq)
        return sNodes[w.i0] * w.w0 + sNodes[w.i1] * w.w1
    }
    let scale = (0..<N).map { segment[$0] >= 0 ? scaleAt(segment[$0], t[$0]) : Double.nan }

    // 3. Metric trajectory: odometry steps times the local scale; gaps by the accelerometer.
    var pm = [V3](repeating: V3(0, 0, 0), count: N)
    var source = [Int](repeating: 0, count: N)
    /// Position change from frame e to k for start velocity ve, and velocity at k.
    func carried(_ e: Int, _ k: Int, _ ve: V3) -> (dp: V3, v: V3) {
        let dt = t[k] - t[e]
        let g = gT[e]
        let dV = Vt[k] - Vt[e] - (VBt[k] - VBt[e]) * ba + g * dt
        let dP = (Wt[k] - Wt[e] - Vt[e] * dt) - (Bt[k] - Bt[e] - VBt[e] * dt) * ba + 0.5 * g * (dt * dt)
        return (ve * dt + dP, ve + dV)
    }
    /// Velocity at frame i, given that the phone moved by `step` from frame i to j.
    func velocityAtStart(_ i: Int, _ j: Int, _ step: V3) -> V3 {
        (step - carried(i, j, V3(0, 0, 0)).dp) / (t[j] - t[i])
    }
    /// Positions of frames a..<b relative to frame a.
    func metricSteps(_ a: Int, _ b: Int) -> [V3] {
        var out = [V3(0, 0, 0)]
        for i in a..<(b - 1) {
            let sm = scaleAt(segment[a], 0.5 * (t[i] + t[i + 1]))
            out.append(out[out.count - 1] + sm * (p[i + 1] - p[i]))
        }
        return out
    }
    var prevEnd: Int? = nil
    seen = []
    for (ra, rb, s) in allRuns {
        let rel = metricSteps(ra, rb)
        var origin = V3(0, 0, 0)
        if let e = prevEnd {
            if seen.contains(s) {  // same map after a few frames that could not be located
                origin = pm[e] + scale[e] * (p[ra] - p[e])
                for k in (e + 1)..<max(e + 1, ra) { pm[k] = pm[e]; source[k] = 2 }
            } else {
                let i = e - nv
                var ve = V3(0, 0, 0)
                if i >= 0 && (i...e).allSatisfy({ source[$0] == 1 }) {
                    ve = carried(i, e, velocityAtStart(i, e, pm[e] - pm[i])).v
                }
                let dt = t[ra] - t[e]
                let vPred = carried(e, ra, ve).v
                var c = V3(0, 0, 0)  // constant acceleration error over the gap
                var note = ""
                let j = min(rb - 1, ra + nv)
                if j - ra >= 2 {
                    let va = velocityAtStart(ra, j, rel[j - ra])
                    c = (vPred - va) / dt
                    note = String(format: ", end velocity off by %.2f m/s (taken out)", simd_length(vPred - va))
                }
                for k in (e + 1)...ra {
                    let tk = t[k] - t[e]
                    pm[k] = pm[e] + carried(e, k, ve).dp - 0.5 * c * (tk * tk)
                    source[k] = 2
                }
                origin = pm[ra]
                notes.append(String(format: "gap %.2f-%.2f s (%.2f s) bridged by the accelerometer: moved %.3f m%@",
                                  t[e], t[ra], dt, simd_length(pm[ra] - pm[e]), note))
            }
        }
        for k in ra..<rb { pm[k] = origin + rel[k - ra]; source[k] = 1 }
        prevEnd = rb - 1
        seen.insert(s)
    }
    for k in 1..<N where source[k] == 0 && source[k - 1] != 0 {  // frames after the last located one
        pm[k] = pm[k - 1]; source[k] = 2
    }
    return InertialAlignment(p: pm, source: source, scale: scale, gravity: gT, gravityFreeNorm: simd_length(gFree),
                             accelBias: ba, stencils: count, log: notes)
}
