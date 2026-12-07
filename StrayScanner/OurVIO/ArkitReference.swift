//
//  ArkitReference.swift
//  Our VIO
//
//  ARKit's own path of a recording, and how far a path of ours is from it.
//
//  The app records with an ARKit session, so every recording carries the pose ARKit worked
//  out for each frame (odometry.csv). Our own odometry and ORB-SLAM3 never read it. Here it
//  is used for two things: to show it as a result beside ours, and, only if the person asks
//  for it in the settings, to choose between several runs of an engine and to correct the
//  size of the chosen one. A result that ARKit had a hand in is marked as such wherever it
//  is shown or stored: it is no longer the engine's own.
//
//  Since 5 Dec 2026 a recording can also be made with the camera alone: it has no ARKit path,
//  and nothing here may stand in for one. The app reads the path (Odometry/ArkitFiles.swift in
//  the app: `RecordingCapture` tells the two kinds of recording apart, `readArkitPath` gives nil
//  for one without ARKit) and hands it over as an `ArkitPath`.
//
//  Foundation and simd only.
//

import Foundation
import simd

/// ARKit's path of a recording: the camera per frame, times on the camera clock [s].
public struct ArkitPath {
    public var t: [Double] = []
    public var p: [V3] = []
    public var q: [simd_quatd] = []   // world <- camera, camera looking along +z with y down (as odometry.csv stores it)

    public init() {}

    /// Metres along the path.
    public var length: Double {
        var sum = 0.0
        for k in stride(from: 1, to: p.count, by: 1) { sum += simd_length(p[k] - p[k - 1]) }
        return sum
    }

    /// Highest speed over half a second [m/s]: ARKit moves its path at once when it
    /// recognises a place or loses the picture, and such a jump shows here.
    public var fastest: Double { fastestSpeed(t: t, p: p) }
}

/// The highest speed over half a second of a path [m/s] (0 for one too short to say).
public func fastestSpeed(t: [Double], p: [V3]) -> Double {
    var fastest = 0.0
    var a = 0
    for b in 0..<min(t.count, p.count) {
        while a < b && t[b] - t[a] > 0.5 { a += 1 }
        let span = t[b] - t[max(a - 1, 0)]
        if a > 0 && span >= 0.4 && span <= 1.0 { fastest = max(fastest, simd_length(p[b] - p[a - 1]) / span) }
    }
    return fastest
}

/// A change of size, a turn and a shift: x -> scale * rotation(x) + translation.
public struct Similarity {
    public var scale = 1.0
    public var rotation = simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)
    public var translation = V3(0, 0, 0)

    public func apply(_ x: V3) -> V3 { scale * rotation.act(x) + translation }

    public init(scale: Double = 1.0, rotation: simd_quatd = simd_quatd(ix: 0, iy: 0, iz: 0, r: 1), translation: V3 = V3(0, 0, 0)) {
        self.scale = scale; self.rotation = rotation; self.translation = translation
    }
}

/// Eigenvalues and eigenvectors (columns of `vectors`, row-major n x n) of a symmetric
/// matrix given row-major, by Jacobi rotations.
private func jacobiEigen(_ m: [Double], _ n: Int) -> (values: [Double], vectors: [Double]) {
    var a = m
    var v = [Double](repeating: 0, count: n * n)
    for i in 0..<n { v[i * n + i] = 1 }
    for _ in 0..<60 {
        var off = 0.0
        for i in 0..<n { for j in (i + 1)..<n { off += a[i * n + j] * a[i * n + j] } }
        if off < 1e-30 { break }
        for p in 0..<(n - 1) {
            for q in (p + 1)..<n {
                let apq = a[p * n + q]
                if abs(apq) < 1e-300 { continue }
                let theta = (a[q * n + q] - a[p * n + p]) / (2 * apq)
                let t = (theta >= 0 ? 1.0 : -1.0) / (abs(theta) + (theta * theta + 1).squareRoot())
                let c = 1 / (t * t + 1).squareRoot(), s = t * c
                for k in 0..<n {
                    let akp = a[k * n + p], akq = a[k * n + q]
                    a[k * n + p] = c * akp - s * akq
                    a[k * n + q] = s * akp + c * akq
                }
                for k in 0..<n {
                    let apk = a[p * n + k], aqk = a[q * n + k]
                    a[p * n + k] = c * apk - s * aqk
                    a[q * n + k] = s * apk + c * aqk
                }
                for k in 0..<n {
                    let vkp = v[k * n + p], vkq = v[k * n + q]
                    v[k * n + p] = c * vkp - s * vkq
                    v[k * n + q] = s * vkp + c * vkq
                }
            }
        }
    }
    return ((0..<n).map { a[$0 * n + $0] }, v)
}

/// The similarity that lays `src` on `dst` with the least squared distance (Horn 1987, by
/// the quaternion; size as Umeyama 1991). Without `withScale` the size stays as it is.
public func fitSimilarity(_ src: [V3], to dst: [V3], withScale: Bool) -> Similarity? {
    let n = min(src.count, dst.count)
    guard n >= 3 else { return nil }
    var cs = V3(0, 0, 0), cd = V3(0, 0, 0)
    for k in 0..<n { cs += src[k]; cd += dst[k] }
    cs /= Double(n); cd /= Double(n)
    var m = M3(0)   // sum of a b^T, a from src and b from dst
    var spread = 0.0
    for k in 0..<n {
        let a = src[k] - cs, b = dst[k] - cd
        m += M3(columns: (a * b.x, a * b.y, a * b.z))
        spread += simd_length_squared(a)
    }
    guard spread > 1e-12 else { return nil }
    let sxx = m[0][0], sxy = m[1][0], sxz = m[2][0]
    let syx = m[0][1], syy = m[1][1], syz = m[2][1]
    let szx = m[0][2], szy = m[1][2], szz = m[2][2]
    let N: [Double] = [
        sxx + syy + szz, syz - szy, szx - sxz, sxy - syx,
        syz - szy, sxx - syy - szz, sxy + syx, szx + sxz,
        szx - sxz, sxy + syx, -sxx + syy - szz, syz + szy,
        sxy - syx, szx + sxz, syz + szy, -sxx - syy + szz,
    ]
    let e = jacobiEigen(N, 4)
    guard let best = e.values.indices.max(by: { e.values[$0] < e.values[$1] }) else { return nil }
    let q = simd_normalize(simd_quatd(ix: e.vectors[4 + best], iy: e.vectors[8 + best], iz: e.vectors[12 + best], r: e.vectors[best]))
    var s = 1.0
    if withScale {
        var along = 0.0
        for k in 0..<n { along += simd_dot(dst[k] - cd, q.act(src[k] - cs)) }
        s = along / spread
        guard s.isFinite, s > 0 else { return nil }
    }
    return Similarity(scale: s, rotation: q, translation: cd - s * q.act(cs))
}

/// How far a path is from ARKit's.
public struct ArkitComparison {
    public var pairs = 0
    public var rmse = 0.0          // m: root mean square distance after laying the path on ARKit's, size untouched
    public var scale = 1.0         // the factor that brings the path to ARKit's size
    public var rmseScaled = 0.0    // m: the same after that factor too
    public var covered = 0.0       // share of ARKit's time span the path has poses for
    public var fit = Similarity()  // lays the path on ARKit's, size included

    public init(pairs: Int = 0, rmse: Double = 0.0, scale: Double = 1.0, rmseScaled: Double = 0.0, covered: Double = 0.0, fit: Similarity = Similarity()) {
        self.pairs = pairs; self.rmse = rmse; self.scale = scale; self.rmseScaled = rmseScaled; self.covered = covered; self.fit = fit
    }
}

/// Compares a path (times on the IMU clock in ns) with ARKit's at the same moments. Nil if
/// the two share too little, or if ARKit's path hardly moves (then there is no size to compare).
///
/// ARKit's pose in the row of a frame is the pose at that row's timestamp, and the rows'
/// timestamps are on the IMU clock to a few milliseconds (ARKit's turn between rows against
/// the gyroscope: -0.3 to +5.5 ms on six recordings). So a time on the IMU clock is looked up
/// in ARKit's rows as it is. (Until 2 Dec 2026 this read "16 ms after the picture": that was
/// the video's lost first frame, docs/OWN_VIO.md, "Every picture one frame late".)
public func compareToArkit(ns: [Double], p: [V3], reference: ArkitPath) -> ArkitComparison? {
    let rt = reference.t
    guard rt.count >= 10, ns.count == p.count else { return nil }
    var ours: [V3] = [], theirs: [V3] = []
    var j = 0
    var first = Double.infinity, last = -Double.infinity
    for k in 0..<ns.count {
        let t = ns[k] * 1e-9
        if t < rt[0] || t > rt[rt.count - 1] { continue }
        while j + 2 < rt.count && rt[j + 1] <= t { j += 1 }
        let gap = rt[j + 1] - rt[j]
        if gap <= 0 || gap > 0.2 { continue }
        let s = min(max((t - rt[j]) / gap, 0), 1)
        ours.append(p[k]); theirs.append(reference.p[j] + (reference.p[j + 1] - reference.p[j]) * s)
        first = min(first, t); last = max(last, t)
    }
    guard ours.count >= 20 else { return nil }
    guard let rigid = fitSimilarity(ours, to: theirs, withScale: false),
          let scaled = fitSimilarity(ours, to: theirs, withScale: true) else { return nil }
    var centre = V3(0, 0, 0)
    for x in theirs { centre += x }
    centre /= Double(theirs.count)
    var extent = 0.0, a = 0.0, b = 0.0
    for k in 0..<ours.count {
        extent += simd_length_squared(theirs[k] - centre)
        a += simd_length_squared(rigid.apply(ours[k]) - theirs[k])
        b += simd_length_squared(scaled.apply(ours[k]) - theirs[k])
    }
    let count = Double(ours.count)
    guard (extent / count).squareRoot() > 0.05 else { return nil }
    return ArkitComparison(pairs: ours.count, rmse: (a / count).squareRoot(), scale: scaled.scale,
                           rmseScaled: (b / count).squareRoot(),
                           covered: min(1, max(0, (last - first) / max(rt[rt.count - 1] - rt[0], 1e-9))), fit: scaled)
}

/// What decides between several runs when ARKit is the reference, smaller is better [m]:
/// the distance from ARKit once the size is corrected, and one metre for a path that
/// covers nothing of the recording (so a run with 5 % of the path at 4 cm does not beat
/// one with 76 % at 5 cm).
public func arkitScore(_ c: ArkitComparison) -> Double { c.rmseScaled + (1 - c.covered) }

/// Which of several runs of one recording is kept when ARKit is the reference (their comparisons
/// in the order run, the standard first): the smallest `arkitScore`, the earlier on a tie. A run
/// without a comparison is never kept, and if the first has none, the first stands.
public func arkitKeptRun(_ comparisons: [ArkitComparison?]) -> Int {
    var kept = 0
    for k in comparisons.indices {
        if let a = comparisons[k], let b = comparisons[kept], arkitScore(a) < arkitScore(b) { kept = k }
    }
    return kept
}

/// What ARKit did to a result, if the person asked for it (settings, "Use ARKit as reference").
public struct ArkitAssist {
    public struct Candidate {
        public var name: String
        public var comparison: ArkitComparison?   // nil: the run gave no path that could be compared

        public init(name: String, comparison: ArkitComparison?) { self.name = name; self.comparison = comparison }
    }
    public var candidates: [Candidate] = []   // every run made, in order
    public var kept = 0                       // which of them the result is
    public var scaleApplied: Double?          // the size factor the result was multiplied with, if it was
    public var rmseAfter: Double?             // m from ARKit, as the result now stands

    public var json: [String: Any] {
        var out: [String: Any] = ["kept": candidates.indices.contains(kept) ? candidates[kept].name : "", "runs": candidates.count]
        out["candidates"] = candidates.map { c -> [String: Any] in
            var d: [String: Any] = ["name": c.name]
            if let x = c.comparison { d.merge(x.json) { a, _ in a } }
            return d
        }
        if let s = scaleApplied { out["scale_applied"] = s }
        if let r = rmseAfter { out["rmse_after_m"] = r }
        return out
    }

    public init() {}
}

extension ArkitComparison {
    public var json: [String: Any] {
        ["rmse_m": rmse, "scale": scale, "rmse_scaled_m": rmseScaled, "covered": covered, "pairs": pairs]
    }

    public init?(json: [String: Any]?) {
        func number(_ key: String) -> Double? { (json?[key] as? NSNumber)?.doubleValue }
        guard let rmse = number("rmse_m"), let scale = number("scale"), let scaled = number("rmse_scaled_m") else { return nil }
        self.init(pairs: Int(number("pairs") ?? 0), rmse: rmse, scale: scale, rmseScaled: scaled, covered: number("covered") ?? 1,
                  fit: Similarity())
    }
}

/// The size factor from a comparison, if it is one to apply: a path already in metres is
/// corrected only within a factor of 2 (beyond that the run is wrong, not just its size:
/// the runs of ORB-SLAM3 that ran off on the motion sensors come out at 0.02 to 0.04);
/// one without a scale takes whatever ARKit says.
public func scaleToApply(_ c: ArkitComparison, metric: Bool) -> Double? {
    guard c.scale.isFinite, c.scale > 0 else { return nil }
    if metric && (c.scale < 0.5 || c.scale > 2) { return nil }
    return c.scale
}

/// The size from ARKit applied to a path (`valid`: the frames with a position) and its map's
/// points, about the path's first valid position, so that the result keeps its own frame; with
/// the factor. nil if `scaleToApply` gives none or no position is valid.
public func arkitScaled(p: [V3], valid: [Bool], points: [V3], comparison c: ArkitComparison,
                        metric: Bool) -> (p: [V3], points: [V3], factor: Double)? {
    guard let factor = scaleToApply(c, metric: metric), let origin = p.indices.first(where: { valid[$0] }).map({ p[$0] }) else { return nil }
    return (p.map { origin + factor * ($0 - origin) }, points.map { origin + factor * ($0 - origin) }, factor)
}
