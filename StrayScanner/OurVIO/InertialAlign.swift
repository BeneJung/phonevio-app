//
//  InertialAlign.swift
//  Our VIO
//
//  Metric scale, gravity and gap bridging for the visual odometry, from the accelerometer:
//  the port of phonevio/vio/inertial.py.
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

/// The alignment's settings. They travel in the odometry's settings (`OdometryConfig.align`, also
/// `RecordingPassConfig.align` and `LiveOdometryConfig.align`), which the check tools change
/// (scripts/final_check, live_check); until 5 Dec 2026 they were statics `InertialAlignConfig.check...`.
public struct InertialAlignConfig {
    public var spans: [Double] = [0.5, 1.0]   // s, half-width of the three-frame stencils
    // A shorter stencil (VIO survey, 4 Dec 2026; Campos et al. ICRA 2020): with half-width
    // `shortSpan` s a map of 2 x shortSpan s gets equations of its own (with 0.5 s it needs 1 s).
    // 0: none, as until 4 Dec 2026.
    public var shortSpan = 0.0
    // Each stencil weighted by what it can be trusted to, instead of `stencilSigma` for all:
    // sigma^2 = visualSigma^2 + accelNoise^2 * 2/3 * T^3 (the second difference of the twice
    // integrated white noise of the accelerometer over half-width T). 0: `stencilSigma` for
    // every stencil, as until 4 Dec 2026.
    public var stencilVisualSigma = 0.0
    public var stencilAccelNoise = 0.016      // m/s^2/sqrt(Hz), the phone value of phonevio's calib.py
    public var scaleNode = 3.0                // s between two scale values within a segment
    public var scaleStepSigma = 0.15          // allowed relative change between two scale values
    public var gravityNode = 4.0              // s between two gravity values
    public var gravityStepSigma = 1.0         // m/s^2 between two gravity values
    public var biasSigma = 0.15               // m/s^2, prior on the accelerometer bias
    public var velocitySpan = 0.4             // s, for the velocity at a segment end
    public var stencilSigma = 0.01            // m
    public var velocitySigma = 0.03           // m/s, plus gapAccelSigma times the gap length
    public var gapAccelSigma = 0.15           // m/s^2
    // Allowed relative change of the scale from the end of one map segment to the start of
    // the next (0: none, each segment on its own). The odometry starts a new map at the speed
    // the old one ended with, so their scales start alike; a segment too short for
    // equations of its own then keeps its neighbour's scale instead of an arbitrary one.
    public var segmentStepSigma = 0.15        // the default; the check tools change it
    // Which side of a stencil equation carries the error: each is divided by the scale to
    // this power. 0: scale times the path's second difference against the accelerometer;
    // noise in the path then pulls the scale towards zero. 1: the path's second difference
    // against the accelerometer over the scale; noise in the accelerometer side pulls the
    // scale up. 0.5: both sides alike; the scale is then the ratio of the two sides' sizes.
    public var pathSide = 0.0
    // The same power added where the pictures gave little: a frame whose position rests on
    // `weakBelow` points or fewer gets all of `pathSideWeak` on top, one with `strongAbove`
    // or more none. There the path is the noisier side, and the first form of the equation
    // gives a path that is too small. Off: the number of fitting points does not tell dark
    // from bright (docs/OWN_VIO.md, "Fixing the three", "The size in the dark: the cause").
    public var pathSideWeak = 0.0
    public var weakBelow = 30.0
    public var strongAbove = 90.0
    // Moments the phone is held still: the velocity is zero there (pedestrian navigation's
    // zero-velocity update). Still: over `stillWindow` s the turn rate stays under `stillGyro`
    // and the accelerometer's spread under `stillAccel`. Hand-held this is only nearly still
    // (ARKit: 0.4 to 4 cm/s in the frames found), hence a soft condition of `zeroVelocity` m/s.
    // A still frame, at most every `stillEvery` s, gives an equation on the scale of the located
    // stretch it lies in or next to (up to `stillReach` s away), and a gap between two maps in
    // which the phone was still is bridged by holding the position there instead of carrying it
    // by the accelerometer. 0: off (docs/OWN_VIO.md, "Three ideas from the literature", 2:
    // no gap in five recordings held a still moment, so it changes nothing there).
    public var zeroVelocity = 0.0
    public var stillGyro = 0.1        // rad/s
    public var stillAccel = 0.1       // m/s^2, root mean square about the window's mean
    public var stillWindow = 0.4      // s
    public var stillEvery = 0.2       // s
    public var stillReach = 2.0       // s
    // Lever arm (VIO survey, 4 Dec 2026; OpenVINS, Yang et al. 2022): the accelerometer sits r
    // away from the camera centre (r in the frame the accelerometer is given in), so it moves
    // by R(t) r more than the camera; on ADVIO's iPhone 6s 7.6 cm. On: r is three more unknowns
    // of the alignment, under a prior of `leverArmSigma` m about zero, and positions carried by
    // the accelerometer through a gap are turned back to the camera. Off: r = 0, as until 4 Dec 2026.
    public var leverArm = false
    public var leverArmSigma = 0.1    // m

    public init() {}
}

/// Frames at which the phone is held still (see `InertialAlignConfig.zeroVelocity`).
public func stillFrames(t: [Double], imuT: [Double], gyro: [V3], accel: [V3], config cfg: InertialAlignConfig) -> [Bool] {
    let half = 0.5 * cfg.stillWindow
    var lo = 0, hi = 0
    return t.map { tk -> Bool in
        while lo < imuT.count && imuT[lo] < tk - half { lo += 1 }
        while hi < imuT.count && imuT[hi] <= tk + half { hi += 1 }
        if hi - lo < 5 || tk - half < (imuT.first ?? .infinity) || tk + half > (imuT.last ?? -.infinity) { return false }
        var mean = V3(0, 0, 0)
        for i in lo..<hi {
            if simd_length(gyro[i]) >= cfg.stillGyro { return false }
            mean += accel[i]
        }
        mean /= Double(hi - lo)
        var spread = 0.0
        for i in lo..<hi { spread += simd_length_squared(accel[i] - mean) }
        return (spread / Double(hi - lo)).squareRoot() < cfg.stillAccel
    }
}

public struct InertialAlignment {
    public var p: [V3]            // metric positions, odometry world frame
    public var source: [Int]      // 0 none, 1 vision, 2 accelerometer only
    public var scale: [Double]    // metres per odometry unit at each frame (nan outside segments)
    public var gravity: [V3]      // per frame, |g| = 9.81
    public var gravityFreeNorm: Double
    public var accelBias: V3
    public var leverArm = V3(0, 0, 0)   // m, accelerometer from the camera centre (zero unless `leverArm`)
    public var stencils: [Int]    // per segment
    public var log: [String]
    // How sure the motion makes the scale of each segment: the standard deviation of the
    // first, linear fit's constant scale, relative to its value (nan where it cannot be told).
    // Reported only; nothing above depends on it.
    public var scaleSigma: [Double] = []
}

/// Piecewise linear function of time on several disjoint intervals (one per group).
private struct Nodes {
    public var t: [[Double]] = []
    public var off: [Int] = [0]
    public var n: Int { off[off.count - 1] }

    public init(_ spans: [(Double, Double)], spacing: Double) {
        for (a, b) in spans {
            let m = max(1, Int(((b - a) / spacing).rounded(.up))) + 1
            let end = max(b, a + 1e-6)
            t.append((0..<m).map { a + (end - a) * Double($0) / Double(m - 1) })
            off.append(off[off.count - 1] + m)
        }
    }

    /// The two values around tq and their weights.
    public func weights(_ group: Int, _ tq: Double) -> (i0: Int, i1: Int, w0: Double, w1: Double) {
        let tn = t[group]
        var j = 0
        while j + 1 < tn.count && tn[j + 1] <= tq { j += 1 }
        j = min(max(j, 0), tn.count - 2)
        let al = min(max((tq - tn[j]) / (tn[j + 1] - tn[j]), 0), 1)
        return (off[group] + j, off[group] + j + 1, 1 - al, al)
    }

    /// Pairs of neighbouring values within a group.
    public var steps: [(Int, Int)] {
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

public func inertialAlign(t: [Double], R: [Rot], p: [V3], posed: [Bool], segment: [Int],
                   imuT: [Double], gyro gyroRate: [V3], accel: [V3], fitting: [Int] = [],
                   tieLog: [Double] = [], tieSigma: [Double] = [],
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
    let zv = cfg.zeroVelocity > 0
    let still = zv ? stillFrames(t: t, imuT: imuT, gyro: gyroRate, accel: accel, config: cfg) : [Bool](repeating: false, count: N)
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
    let lever = cfg.leverArm
    let nl = ns + ng + 3                     // first column of the lever arm, if on
    let ncol = ns + ng + 3 + (lever ? 3 : 0)
    let Rf = lever ? R.map { M3($0) } : []   // orientation per frame, for R(t) r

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
    func add(_ scaleTerms: [(Int, Double, V3)], _ gravityTerms: [(Int, Double)], _ Bterm: M3, _ rhs: V3, _ weight: Double,
             lever Lterm: M3? = nil) {
        var rows = [Double](repeating: 0, count: 3 * ncol)
        for (idx, c, vec) in scaleTerms { for r in 0..<3 { rows[r * ncol + idx] += c * vec[r] } }
        for (idx, c) in gravityTerms { for r in 0..<3 { rows[r * ncol + ns + 3 * idx + r] += c } }
        for r in 0..<3 { for c in 0..<3 { rows[r * ncol + ns + ng + c] = Bterm[c, r] } }
        if lever, let L = Lterm { for r in 0..<3 { for c in 0..<3 { rows[r * ncol + nl + c] = L[c, r] } } }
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
    let spans = cfg.shortSpan > 0 ? [cfg.shortSpan] + cfg.spans : cfg.spans
    for s in 0..<S {
        let mask = (0..<N).map { posed[$0] && segment[$0] == s }
        for (ra, rb) in runs(mask) {
            for span in spans {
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
                        (Wt[i2] - Wt[i1]) * wb - (Wt[i1] - Wt[i0]) * wa,
                        cfg.stencilVisualSigma > 0
                            ? 1 / (cfg.stencilVisualSigma * cfg.stencilVisualSigma
                                   + cfg.stencilAccelNoise * cfg.stencilAccelNoise * 2 / 3 * tm * tm * tm).squareRoot()
                            : wSt,
                        lever: lever ? (Rf[i2] - Rf[i1]) * wb - (Rf[i1] - Rf[i0]) * wa : nil)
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
                    1.0 / (cfg.velocitySigma + cfg.gapAccelSigma * dg),
                    lever: lever ? (Rf[j] - Rf[ra]) * (1 / ta) - (Rf[e] - Rf[i]) * (1 / te) : nil)
            }
        }
        seen.insert(s)
        prev = (ra, rb, s)
    }
    // Still moments: the velocity at a still frame k, worked out from a located stretch [i, j]
    // of one map (in it, or next to it), is zero:
    //   s (p_j - p_i) / dt + g (t_k - (t_i + t_j) / 2) + ((B_j - B_i) / dt - VB_k) b = (W_j - W_i) / dt - V_k
    if zv {
        var lastUsed = -Double.infinity
        var used = 0, inGaps = 0
        for k in 0..<N where still[k] && t[k] - lastUsed >= cfg.stillEvery {
            var stretches: [(i: Int, j: Int, s: Int, away: Double)] = []
            if let run = allRuns.first(where: { $0.0 <= k && k < $0.1 }) {
                let i = max(run.0, k - nv / 2), j = min(run.1 - 1, k + nv / 2)
                if j - i >= 2 { stretches.append((i, j, run.2, 0)) }
            } else {
                if let run = allRuns.last(where: { $0.1 - 1 < k }), t[k] - t[run.1 - 1] <= cfg.stillReach {
                    let j = run.1 - 1, i = max(run.0, j - nv)
                    if j - i >= 2 { stretches.append((i, j, run.2, t[k] - t[j])) }
                }
                if let run = allRuns.first(where: { $0.0 > k }), t[run.0] - t[k] <= cfg.stillReach {
                    let i = run.0, j = min(run.1 - 1, i + nv)
                    if j - i >= 2 { stretches.append((i, j, run.2, t[i] - t[k])) }
                }
                if !stretches.isEmpty { inGaps += 1 }
            }
            for st in stretches {
                let dt = t[st.j] - t[st.i]
                add(scaleTerms(st.s, st.i, st.j, 1 / dt),
                    gravityTerms(t[k], t[k] - 0.5 * (t[st.i] + t[st.j])),
                    (Bt[st.j] - Bt[st.i]) * (1 / dt) - VBt[k],
                    (Wt[st.j] - Wt[st.i]) * (1 / dt) - Vt[k],
                    1.0 / (cfg.zeroVelocity + cfg.gapAccelSigma * st.away),
                    lever: lever ? (Rf[st.j] - Rf[st.i]) * (1 / dt) : nil)
            }
            if !stretches.isEmpty { used += 1; lastUsed = t[k] }
        }
        notes.append(String(format: "still: %d of %d frames, %d zero-velocity conditions (%d outside a map)",
                            still.filter { $0 }.count, N, used, inGaps))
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
    // The scale's uncertainty from the same linear fit (survey candidate 6, 4 Dec 2026): the
    // diagonal of H^-1 times the misfit per row. Little motion leaves H nearly flat along the
    // scale, and its inverse large (Cerezo, Lee & Civera 2025, by singular values).
    var scaleSigma = [Double](repeating: .nan, count: S)
    do {
        var rss = 0.0
        for r in 0..<m {
            for c in 0..<n0 { row0[c] = 0 }
            for s in 0..<S { for c in sc.off[s]..<sc.off[s + 1] { row0[s] += A[r * ncol + c] } }
            for node in 0..<gr.n { for d in 0..<3 { row0[S + d] += A[r * ncol + ns + 3 * node + d] } }
            var e = -y[r]
            for c in 0..<n0 { e += row0[c] * x0[c] }
            rss += e * e
        }
        let perRow = m > n0 ? rss / Double(m - n0) : Double.nan
        for s in 0..<S where x0[s] > 0 {
            var unit = [Double](repeating: 0, count: n0)
            unit[s] = 1
            if let col = choleskySolve(H, unit), col[s] > 0 { scaleSigma[s] = (col[s] * perRow).squareRoot() / x0[s] }
        }
    }
    let gFree = V3(x0[S], x0[S + 1], x0[S + 2])
    let positive = x0[0..<S].filter { $0 > 0 }
    if positive.isEmpty { return nil }  // the accelerometer does not fix the scale
    let fill = median(Array(positive))
    var s0 = (0..<S).map { x0[$0] > 0 ? x0[$0] : fill }
    if cfg.segmentStepSigma > 0 {
        // A segment without equations of its own starts from the one before.
        for s in 0..<S where count[s] == 0 { s0[s] = s > 0 ? s0[s - 1] : fill }
    }
    // Known ties (step 4d): the first located frame of each segment may carry its log-scale
    // against the segment before.
    var knownTie = [(Double, Double)?](repeating: nil, count: S)
    if tieSigma.count == N && tieLog.count == N {
        for s in 1..<max(1, S) {
            if let f = (0..<N).first(where: { posed[$0] && segment[$0] == s }), tieSigma[f] > 0 {
                knownTie[s] = (tieLog[f], tieSigma[f])
                s0[s] = s0[s - 1] * exp(tieLog[f])
            }
        }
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
        if lever { for d in 0..<3 { out.append(x[nl + d] / cfg.leverArmSigma) } }
        for (i, j) in sSteps { out.append((x[j] - x[i]) / cfg.scaleStepSigma) }
        for s in 1..<max(1, S) {
            if let tie = knownTie[s] {
                out.append((x[sc.off[s]] - x[sc.off[s] - 1] - tie.0) / tie.1)
            } else if cfg.segmentStepSigma > 0 {
                out.append((x[sc.off[s]] - x[sc.off[s] - 1]) / cfg.segmentStepSigma)
            }
        }
        for (i, j) in gSteps { for d in 0..<3 { out.append((x[ns + 3 * j + d] - x[ns + 3 * i + d]) / cfg.gravityStepSigma) } }
        return out
    }
    var start = [Double](repeating: 0, count: ncol)
    for s in 0..<S { for c in sc.off[s]..<sc.off[s + 1] { start[c] = Foundation.log(s0[s]) } }
    for node in 0..<gr.n { start[ns + 3 * node] = gFree.x; start[ns + 3 * node + 1] = gFree.y; start[ns + 3 * node + 2] = gFree.z }
    let solX = leastSquares(start, huber: 2.0, maxIterations: 200, residuals)
    let sol = unpack(solX)
    // How well the path explains the accelerometer: the stencil equations come first, 3 rows each,
    // weighted by 1 / stencilSigma; a judge that needs no ARKit.
    let fitRows = residuals(solX)
    let nStencilRows = min(3 * nStencils, fitRows.count)
    if nStencilRows > 0 {
        let rms = (fitRows[0..<nStencilRows].map { $0 * $0 }.reduce(0, +) / Double(nStencilRows)).squareRoot() * cfg.stencilSigma
        notes.append(String(format: "fit residual %.4f m per stencil (%d stencils)", rms, nStencils))
    }
    let sNodes = Array(sol[0..<ns])
    let gNodes = (0..<gr.n).map { V3(sol[ns + 3 * $0], sol[ns + 3 * $0 + 1], sol[ns + 3 * $0 + 2]) }
    let ba = V3(sol[ns + ng], sol[ns + ng + 1], sol[ns + ng + 2])
    let rl = lever ? V3(sol[nl], sol[nl + 1], sol[nl + 2]) : V3(0, 0, 0)
    if lever { notes.append(String(format: "lever arm %.3f %.3f %.3f m (%.1f cm)", rl.x, rl.y, rl.z, 100 * simd_length(rl))) }
    /// Where the accelerometer is relative to the camera at frame k (zero when off).
    func lev(_ k: Int) -> V3 { Rf[k] * rl }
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
        let moved = lever ? step + lev(j) - lev(i) : step   // the accelerometer's step
        return (moved - carried(i, j, V3(0, 0, 0)).dp) / (t[j] - t[i])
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
                let va: V3? = j - ra >= 2 ? velocityAtStart(ra, j, rel[j - ra]) : nil
                // Contiguous stretches in which the phone was still, inside the gap.
                let stillRuns = zv ? runs(((e + 1)..<ra).map { still[$0] }).map { ($0.0 + e + 1, $0.1 + e) } : []
                if !stillRuns.isEmpty {
                    // In pieces: carried to rest at the start of each still stretch, held through
                    // it, carried on from rest; the last piece ends at the next map with its
                    // velocity there, if known. Each moving piece has its own constant
                    // acceleration error, so that it ends at the velocity it must have.
                    var from = e, v0 = ve, held = 0.0
                    func move(to end: Int, endVelocity: V3?) {
                        let dtP = t[end] - t[from]
                        var cP = V3(0, 0, 0)
                        if let ve = endVelocity, dtP > 0 { cP = (carried(from, end, v0).v - ve) / dtP }
                        if end > from {
                            for k in (from + 1)...end {
                                let tk = t[k] - t[from]
                                pm[k] = pm[from] + carried(from, k, v0).dp - 0.5 * cP * (tk * tk)
                                if lever { pm[k] -= lev(k) - lev(from) }
                                source[k] = 2
                            }
                        }
                    }
                    for (a, b) in stillRuns {   // frames a...b are still
                        move(to: a, endVelocity: V3(0, 0, 0))
                        for k in a...b { pm[k] = pm[a]; source[k] = 2 }
                        held += t[b] - t[a]
                        from = b; v0 = V3(0, 0, 0)
                    }
                    move(to: ra, endVelocity: va)
                    note = String(format: ", held still for %.2f s of it in %d stretches", held, stillRuns.count)
                } else {
                    if let va = va {
                        c = (vPred - va) / dt
                        note = String(format: ", end velocity off by %.2f m/s (taken out)", simd_length(vPred - va))
                    }
                    for k in (e + 1)...ra {
                        let tk = t[k] - t[e]
                        pm[k] = pm[e] + carried(e, k, ve).dp - 0.5 * c * (tk * tk)
                        if lever { pm[k] -= lev(k) - lev(e) }
                        source[k] = 2
                    }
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
                             accelBias: ba, leverArm: rl, stencils: count, log: notes, scaleSigma: scaleSigma)
}
