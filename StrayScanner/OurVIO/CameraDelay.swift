//
//  CameraDelay.swift
//  Our VIO
//
//  How far the timestamps of the frames are behind the IMU clock, from the recording
//  itself: the port of the time offset in phonevio/selfcalib/gyro_visual.py.
//
//  Between two frames about 66 ms apart the image moves mostly because the camera turned.
//  The turn that explains the tracked points best gives the camera's rotation rate; the
//  gyro measures the same rate on its own clock. The delay is the shift that makes the two
//  agree. How the camera sits in the phone is known, so the three components are compared
//  directly, with a constant difference (the gyro bias) taken out.
//
//  Convention: t_imu = t_frame + delay.
//

import Foundation
import simd

public struct CameraDelayEstimate {
    public var delay: Double          // s
    public var halves: (Double, Double) // the same from the first and the second half of the pairs
    public var correlation: Double    // of the two rotation speeds at the delay found
    public var residual: Double       // rad/s, what is left between the two rates
    public var pairs: Int
    /// Good enough to replace the assumed value: the two rates agree, and both halves of
    /// the recording give the same delay.
    public var trusted: Bool { pairs >= 100 && correlation >= 0.6 && abs(halves.0 - halves.1) <= 0.004 }
}

/// The turn (rotation vector in the camera frame) that takes the rays `a` of fixed points
/// to their rays `b` a moment later: b = a - w x a for a small turn w. Points that do not
/// follow count less (Huber), so moving objects and the shift from the camera's own
/// translation do not carry the result.
public func turnBetween(_ a: [V3], _ b: [V3]) -> V3? {
    let n = a.count
    if n < 12 { return nil }
    var w = V3(0, 0, 0)
    var weight = [Double](repeating: 1, count: n)
    for _ in 0..<4 {
        // Residual r_i = b_i - a_i + w x a_i, linear in w: r_i = d_i - [a_i]x w.
        var H = M3(0), g = V3(0, 0, 0)
        for i in 0..<n {
            let A = skew(a[i])
            let d = b[i] - a[i]
            H += weight[i] * (A.transpose * A)
            g += weight[i] * (A.transpose * d)
        }
        if abs(H.determinant) < 1e-12 { return nil }
        w = H.inverse * g
        let r = (0..<n).map { simd_length(b[$0] - a[$0] + simd_cross(w, a[$0])) }
        let limit = 2 * 1.4826 * median(r) + 1e-9
        for i in 0..<n { weight[i] = r[i] <= limit ? 1 : limit / r[i] }
    }
    return w
}

/// `t`: frame times; `ids`, `rays`: the tracks of each frame as unit rays in the camera
/// frame; `imuT`, `gyro`: rotation rate in the camera frame. Searches +-`search` around `start`.
public func estimateCameraDelay(t: [Double], ids: [[Int32]], rays: [[SIMD3<Float>]], imuT: [Double], gyro: [V3],
                         start: Double = 0, search: Double = 0.06, pairSpan: Double = 0.066) -> CameraDelayEstimate? {
    let n = t.count
    guard n >= 10, imuT.count >= 10 else { return nil }
    var dts: [Double] = []
    for k in 1..<n { dts.append(t[k] - t[k - 1]) }
    let stride = max(1, Int((pairSpan / median(dts)).rounded()))
    // The camera's rotation rate over each pair of frames.
    var ta: [Double] = [], tb: [Double] = [], wc: [V3] = []
    var k = 0
    while k + stride < n {
        let j = k + stride
        defer { k += stride }
        if t[j] - t[k] > 3 * pairSpan { continue }
        var at: [Int32: Int] = [:]
        for (i, id) in ids[k].enumerated() { at[id] = i }
        var a: [V3] = [], b: [V3] = []
        for (i, id) in ids[j].enumerated() {
            if let m = at[id] { a.append(V3(rays[k][m])); b.append(V3(rays[j][i])) }
        }
        guard let w = turnBetween(a, b) else { continue }
        ta.append(t[k]); tb.append(t[j]); wc.append(w / (t[j] - t[k]))
    }
    let P = wc.count
    if P < 30 { return nil }
    // The gyro's turn up to any time, so its mean rate over a pair is two lookups.
    var gt: [Double] = [], G: [V3] = []
    var before = V3(0, 0, 0)
    for i in 0..<imuT.count where gt.isEmpty || imuT[i] > gt[gt.count - 1] {
        if let last = gt.last {
            G.append(G[G.count - 1] + 0.5 * (gyro[i] + before) * (imuT[i] - last))
        } else {
            G.append(V3(0, 0, 0))
        }
        gt.append(imuT[i])
        before = gyro[i]
    }
    func meanRate(_ a: Double, _ b: Double) -> V3 {
        (interpolate(b, gt, G, mixV) - interpolate(a, gt, G, mixV)) / (b - a)
    }

    func fit(_ sel: [Int]) -> (delay: Double, correlation: Double, residual: Double) {
        var weight = [Double](repeating: 1, count: sel.count)
        /// Weighted squared difference of the two rates at shift x, bias taken out.
        func cost(_ x: Double) -> (Double, [V3]) {
            let wg = sel.map { meanRate(ta[$0] + x, tb[$0] + x) }
            var bias = V3(0, 0, 0), sum = 0.0
            for (i, p) in sel.enumerated() { bias += weight[i] * (wg[i] - wc[p]); sum += weight[i] }
            bias /= max(sum, 1e-12)
            var c = 0.0
            var res: [V3] = []
            for (i, p) in sel.enumerated() {
                let r = wg[i] - wc[p] - bias
                res.append(r)
                c += weight[i] * simd_length_squared(r)
            }
            return (c, res)
        }
        // Coarse: every 2 ms. Fine: golden section around the best.
        var best = start, bestCost = Double.infinity
        var x = start - search
        while x <= start + search + 1e-9 {
            let c = cost(x).0
            if c < bestCost { bestCost = c; best = x }
            x += 0.002
        }
        for _ in 0..<3 {
            var lo = best - 0.004, hi = best + 0.004
            let phi = (5.0.squareRoot() - 1) / 2
            var c1 = hi - phi * (hi - lo), c2 = lo + phi * (hi - lo)
            var f1 = cost(c1).0, f2 = cost(c2).0
            while hi - lo > 1e-5 {
                if f1 < f2 { hi = c2; c2 = c1; f2 = f1; c1 = hi - phi * (hi - lo); f1 = cost(c1).0 }
                else { lo = c1; c1 = c2; f1 = f2; c2 = lo + phi * (hi - lo); f2 = cost(c2).0 }
            }
            best = 0.5 * (lo + hi)
            let res = cost(best).1.map { simd_length($0) }
            let limit = 2 * 1.4826 * median(res) + 1e-9
            for i in 0..<sel.count { weight[i] = res[i] <= limit ? 1 : limit / res[i] }
        }
        let (c, _) = cost(best)
        let mc = sel.map { simd_length(wc[$0]) }, mg = sel.map { simd_length(meanRate(ta[$0] + best, tb[$0] + best)) }
        let ac = mc.reduce(0, +) / Double(mc.count), ag = mg.reduce(0, +) / Double(mg.count)
        var num = 0.0, dc = 0.0, dg = 0.0
        for i in 0..<mc.count { num += (mc[i] - ac) * (mg[i] - ag); dc += (mc[i] - ac) * (mc[i] - ac); dg += (mg[i] - ag) * (mg[i] - ag) }
        return (best, num / ((dc * dg).squareRoot() + 1e-12), (c / max(weight.reduce(0, +), 1e-12)).squareRoot())
    }
    let all = fit(Array(0..<P))
    let first = fit(Array(0..<(P / 2))), second = fit(Array((P / 2)..<P))
    return CameraDelayEstimate(delay: all.delay, halves: (first.delay, second.delay), correlation: all.correlation,
                               residual: all.residual, pairs: P)
}
