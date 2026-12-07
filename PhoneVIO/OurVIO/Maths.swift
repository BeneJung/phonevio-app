//
//  Maths.swift
//  Our VIO
//
//  The numerical tools the odometry needs, written out so that the same files compile into
//  the app and into the command line check on the Mac (scripts/vio_check) with nothing but
//  Foundation and simd: rotations, a 3x3 eigen-decomposition, a Cholesky solver, a small
//  Levenberg-Marquardt for least squares, interpolation and a seeded random generator.
//

import Foundation
import simd

public typealias V3 = SIMD3<Double>
public typealias M3 = simd_double3x3
public typealias Rot = simd_quatd  // world <- camera unless said otherwise

public let identityRotation = simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)

/// Rotation by the angle |w| about w (the exponential map).
public func rotation(_ w: V3) -> Rot {
    let angle = simd_length(w)
    if angle < 1e-12 { return simd_normalize(simd_quatd(ix: 0.5 * w.x, iy: 0.5 * w.y, iz: 0.5 * w.z, r: 1)) }
    return simd_quatd(angle: angle, axis: w / angle)
}

/// The rotation vector of q, with an angle of at most pi.
public func rotationVector(_ q: Rot) -> V3 {
    var v = q.imag, r = q.real
    if r < 0 { v = -v; r = -r }
    let s = simd_length(v)
    if s < 1e-12 { return 2 * v }
    return v / s * (2 * atan2(s, r))
}

public func skew(_ v: V3) -> M3 {
    M3(rows: [V3(0, -v.z, v.y), V3(v.z, 0, -v.x), V3(-v.y, v.x, 0)])
}

public func outer(_ a: V3, _ b: V3) -> M3 {
    M3(columns: (a * b.x, a * b.y, a * b.z))
}

/// I - d d^T for a unit vector d: what is left of a vector across the ray d.
public func across(_ d: V3) -> M3 { matrix_identity_double3x3 - outer(d, d) }

/// Angle between the unit vector d and v [rad].
public func angle(_ d: V3, _ v: V3) -> Double {
    let vn = v / max(simd_length(v), 1e-12)
    return simd_length(simd_cross(d, vn)) + (simd_dot(d, vn) < 0 ? Double.pi : 0)
}

/// Eigenvalues (ascending) and eigenvectors (columns) of a symmetric 3x3 matrix (Jacobi).
/// The two matrices lie row by row in one scratch area on the stack, a[r][c] at r * 3 + c (4 Dec
/// 2026; before, arrays of arrays, copied and checked at every write: a third of the odometry's
/// time): the same steps in the same order, so the same numbers.
public func symmetricEigen(_ m: M3) -> (values: V3, vectors: M3) {
    withUnsafeTemporaryAllocation(of: Double.self, capacity: 18) { scratch -> (values: V3, vectors: M3) in
    let a = scratch.baseAddress!, v = a + 9
    for r in 0..<3 { for c in 0..<3 { a[r * 3 + c] = m[c, r]; v[r * 3 + c] = r == c ? 1 : 0 } }
    for _ in 0..<50 {
        let off = abs(a[1]) + abs(a[2]) + abs(a[5])
        if off < 1e-300 { break }
        for pair in 0..<3 {
            let p = pair < 2 ? 0 : 1, q = pair == 0 ? 1 : 2
            if !(abs(a[p * 3 + q]) > 1e-300) { continue }
            let theta = (a[q * 3 + q] - a[p * 3 + p]) / (2 * a[p * 3 + q])
            let t = (theta >= 0 ? 1.0 : -1.0) / (abs(theta) + (theta * theta + 1).squareRoot())
            let c = 1 / (t * t + 1).squareRoot(), s = t * c
            for k in 0..<3 {
                let akp = a[k * 3 + p], akq = a[k * 3 + q]
                a[k * 3 + p] = c * akp - s * akq
                a[k * 3 + q] = s * akp + c * akq
            }
            for k in 0..<3 {
                let apk = a[p * 3 + k], aqk = a[q * 3 + k]
                a[p * 3 + k] = c * apk - s * aqk
                a[q * 3 + k] = s * apk + c * aqk
            }
            for k in 0..<3 {
                let vkp = v[k * 3 + p], vkq = v[k * 3 + q]
                v[k * 3 + p] = c * vkp - s * vkq
                v[k * 3 + q] = s * vkp + c * vkq
            }
        }
    }
    let order = [0, 1, 2].sorted { a[$0 * 4] < a[$1 * 4] }
    let cols = order.map { j in V3(v[j], v[3 + j], v[6 + j]) }
    return (V3(a[order[0] * 4], a[order[1] * 4], a[order[2] * 4]), M3(columns: (cols[0], cols[1], cols[2])))
    }
}

/// Largest over smallest eigenvalue of a symmetric positive semi-definite matrix.
public func condition(_ m: M3) -> Double {
    let e = symmetricEigen(m).values
    return e.x <= 0 ? Double.infinity : e.z / e.x
}

/// Solves A x = b for a symmetric positive definite A (n x n, row major) by Cholesky.
/// Returns nil if A is not positive definite.
public func choleskySolve(_ A: [Double], _ b: [Double]) -> [Double]? {
    let n = b.count
    var L = A
    var ok = true
    L.withUnsafeMutableBufferPointer { l in
        for j in 0..<n {
            var d = l[j * n + j]
            for k in 0..<j { d -= l[j * n + k] * l[j * n + k] }
            if !(d > 0) { ok = false; return }
            let dj = d.squareRoot()
            l[j * n + j] = dj
            for i in (j + 1)..<max(j + 1, n) {
                var s = l[i * n + j]
                for k in 0..<j { s -= l[i * n + k] * l[j * n + k] }
                l[i * n + j] = s / dj
            }
        }
    }
    if !ok { return nil }
    var x = b
    for i in 0..<n {
        var s = x[i]
        for k in 0..<i { s -= L[i * n + k] * x[k] }
        x[i] = s / L[i * n + i]
    }
    for i in stride(from: n - 1, through: 0, by: -1) {
        var s = x[i]
        for k in (i + 1)..<max(i + 1, n) { s -= L[k * n + i] * x[k] }
        x[i] = s / L[i * n + i]
    }
    return x
}

/// Inverse of a symmetric positive definite matrix (n x n, row major), or nil.
public func choleskyInverse(_ A: [Double], _ n: Int) -> [Double]? {
    var out = [Double](repeating: 0, count: n * n)
    for j in 0..<n {
        var e = [Double](repeating: 0, count: n)
        e[j] = 1
        guard let col = choleskySolve(A, e) else { return nil }
        for i in 0..<n { out[i * n + j] = col[i] }
    }
    return out
}

/// Minimises the sum of squares of f(x), started at x0 (Levenberg-Marquardt, the Jacobian
/// from finite differences). With `huber` given, residuals beyond it count linearly instead
/// of squared, so that single wrong measurements do not pull the result.
public func leastSquares(_ x0: [Double], huber: Double? = nil, maxIterations: Int = 50, tolerance: Double = 1e-8,
                  _ f: ([Double]) -> [Double]) -> [Double] {
    let n = x0.count
    var x = x0
    var r = f(x)
    let m = r.count
    func cost(_ r: [Double]) -> Double {
        var c = 0.0
        if let d = huber {
            for v in r { let a = abs(v); c += a <= d ? a * a : 2 * d * a - d * d }
        } else {
            for v in r { c += v * v }
        }
        return c
    }
    var c = cost(r)
    var lambda = 1e-3
    var J = [Double](repeating: 0, count: m * n)
    var evaluations = 1
    while evaluations < maxIterations {
        for j in 0..<n {
            let h = 1e-7 * max(1, abs(x[j]))
            var xp = x
            xp[j] += h
            let rp = f(xp)
            for i in 0..<m { J[i * n + j] = (rp[i] - r[i]) / h }
        }
        var H = [Double](repeating: 0, count: n * n)
        var g = [Double](repeating: 0, count: n)
        J.withUnsafeBufferPointer { jp in
            for i in 0..<m {
                var w = 1.0
                if let d = huber, abs(r[i]) > d { w = d / abs(r[i]) }
                let row = jp.baseAddress! + i * n
                for a in 0..<n {
                    let wa = w * row[a]
                    if wa == 0 { continue }
                    g[a] += wa * r[i]
                    for b in a..<n { H[a * n + b] += wa * row[b] }
                }
            }
        }
        for a in 0..<n { for b in 0..<a { H[a * n + b] = H[b * n + a] } }
        var improved = false
        var tries = 0
        while tries < 8 && evaluations < maxIterations {
            tries += 1
            var Hd = H
            for a in 0..<n { Hd[a * n + a] += lambda * max(H[a * n + a], 1e-12) + 1e-15 }
            guard let step = choleskySolve(Hd, g.map { -$0 }) else { lambda *= 10; continue }
            var xn = x
            for a in 0..<n { xn[a] += step[a] }
            let rn = f(xn)
            evaluations += 1
            let cn = cost(rn)
            if cn.isFinite && cn < c {
                let small = (c - cn) <= tolerance * c
                    || zip(step, x).allSatisfy { abs($0) <= tolerance * (abs($1) + tolerance) }
                x = xn; r = rn; c = cn
                lambda = max(lambda / 3, 1e-9)
                improved = true
                if small { return x }
                break
            }
            lambda *= 4
        }
        if !improved { break }
    }
    return x
}

/// Value at tq of the piecewise linear function through (t, v), held constant outside.
public func interpolate<T>(_ tq: Double, _ t: [Double], _ v: [T], _ mix: (T, T, Double) -> T) -> T {
    if tq <= t[0] { return v[0] }
    if tq >= t[t.count - 1] { return v[v.count - 1] }
    var lo = 0, hi = t.count - 1
    while hi - lo > 1 {
        let mid = (lo + hi) / 2
        if t[mid] <= tq { lo = mid } else { hi = mid }
    }
    let span = t[hi] - t[lo]
    return mix(v[lo], v[hi], span > 0 ? (tq - t[lo]) / span : 0)
}

public func mixV(_ a: V3, _ b: V3, _ s: Double) -> V3 { a + (b - a) * s }
public func mixM(_ a: M3, _ b: M3, _ s: Double) -> M3 { a + (b - a) * s }

/// Running integral of v over t (trapezoids), starting at zero.
public func integral(_ v: [V3], _ t: [Double]) -> [V3] {
    var out = [V3](repeating: V3(0, 0, 0), count: v.count)
    for i in 1..<max(1, v.count) { out[i] = out[i - 1] + (v[i] + v[i - 1]) * (0.5 * (t[i] - t[i - 1])) }
    return out
}

public func integral(_ v: [M3], _ t: [Double]) -> [M3] {
    var out = [M3](repeating: M3(0), count: v.count)
    for i in 1..<max(1, v.count) { out[i] = out[i - 1] + (v[i] + v[i - 1]) * (0.5 * (t[i] - t[i - 1])) }
    return out
}

public func median(_ v: [Double]) -> Double {
    if v.isEmpty { return .nan }
    let s = v.sorted()
    return s.count % 2 == 1 ? s[s.count / 2] : 0.5 * (s[s.count / 2 - 1] + s[s.count / 2])
}

/// Random numbers that are the same on every run for the same seed (SplitMix64).
public struct SeededGenerator {
    private var state: UInt64
    public init(seed: UInt64) { state = seed &+ 0x9E3779B97F4A7C15 }
    public mutating func next() -> UInt64 {
        state &+= 0x9E3779B97F4A7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9
        z = (z ^ (z >> 27)) &* 0x94D049BB133111EB
        return z ^ (z >> 31)
    }
    /// A whole number in 0..<n.
    public mutating func below(_ n: Int) -> Int { Int(next() % UInt64(n)) }
    /// Two different whole numbers in 0..<n (n at least 2).
    public mutating func pair(_ n: Int) -> (Int, Int) {
        let a = below(n)
        var b = below(n - 1)
        if b >= a { b += 1 }
        return (a, b)
    }
}

/// Camera orientation from the integrated gyro. `at(t)` maps coordinates in the camera
/// frame at time t to the camera frame at the first sample; only differences between two
/// times mean something, because the gyro drifts.
public struct GyroRotation {
    public private(set) var t: [Double]
    public private(set) var rate: [V3]
    public private(set) var R: [Rot]

    public init(t: [Double], rate: [V3]) {
        var tt: [Double] = [], gg: [V3] = []
        for i in 0..<t.count where i == 0 || t[i] > tt[tt.count - 1] { tt.append(t[i]); gg.append(rate[i]) }
        var acc: [Rot] = tt.isEmpty ? [] : [identityRotation]
        for i in 1..<max(1, tt.count) {
            acc.append(simd_normalize(acc[i - 1] * rotation(0.5 * (gg[i] + gg[i - 1]) * (tt[i] - tt[i - 1]))))
        }
        self.t = tt; self.rate = gg; self.R = acc
    }

    /// One more sample; ignored unless later than the last one.
    public mutating func append(t tn: Double, rate w: V3) {
        if let last = t.last {
            if tn <= last { return }
            R.append(simd_normalize(R[R.count - 1] * rotation(0.5 * (w + rate[rate.count - 1]) * (tn - last))))
        } else {
            R.append(identityRotation)
        }
        t.append(tn); rate.append(w)
    }

    /// Samples before `tq` are given up, all but the last one before it: `at` stays the same
    /// from `tq` on (the orientations are not renumbered).
    public mutating func drop(before tq: Double) {
        var m = 0
        while m + 1 < t.count && t[m + 1] <= tq { m += 1 }
        if m == 0 { return }
        t.removeFirst(m); rate.removeFirst(m); R.removeFirst(m)
    }

    public func at(_ tq: Double) -> Rot {
        if t.count < 2 { return identityRotation }
        // The sample at or before tq, kept inside the data.
        var lo = 0, hi = t.count - 1
        while hi - lo > 1 {
            let mid = (lo + hi) / 2
            if t[mid] <= tq { lo = mid } else { hi = mid }
        }
        let i = min(max(lo, 0), t.count - 2)
        let h = tq - t[i], span = t[i + 1] - t[i]
        // Mean rate over [t_i, t_i + h] with the rate linear between samples.
        let mean = rate[i] + 0.5 * (rate[i + 1] - rate[i]) * min(max(h / span, 0), 1)
        return R[i] * rotation(mean * h)
    }
}
