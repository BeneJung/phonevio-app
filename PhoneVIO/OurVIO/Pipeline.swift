//
//  Pipeline.swift
//  Our VIO
//
//  From tracks and IMU to a trajectory in metres: the port of phonevio/vio/pipeline.py.
//  Metres come from the accelerometer inside the bundle adjustment or, whenever the
//  odometry never switched to metres, from fitting scale and gravity to the finished
//  trajectory.
//

import Foundation
import simd

public struct VioResult {
    public var t: [Double]
    public var p: [V3]            // metres
    public var R: [Rot]           // world <- camera
    public var valid: [Bool]      // frames with a position
    public var fromVision: [Bool] // located against the map (not carried by the IMU)
    public var metresFrom: String // "bundle adjustment", "alignment" or "none"
    public var odometry: OdometryResult
    public var up: V3?            // unit vector against gravity
    public var scale: [Double] = []  // metres per odometry unit at each frame (alignment only)
    public var leverArm = V3(0, 0, 0) // m, accelerometer from the camera centre as the alignment estimated it (zero unless asked for)
}

/// The accelerometer's specific force moved to the camera centre (5 Dec 2026, docs/OWN_VIO.md,
/// "The lever arm"): the accelerometer sits `leverArm` from the camera centre (m, in the axes the
/// samples are given in), so f_cam = f - alpha x r - w x (w x r), with the turn rate w and its
/// rate of change alpha from the gyro by central differences, smoothed over 5 samples. The same
/// as `make_recording.py --imu-at-camera` (there with r from the camera to the IMU, the other sign).
public func accelMovedToCamera(imuT: [Double], gyro: [V3], accel: [V3], leverArm r: V3) -> [V3] {
    let n = min(imuT.count, gyro.count, accel.count)
    if n < 3 || simd_length(r) == 0 { return accel }
    var alpha = [V3](repeating: V3(0, 0, 0), count: n)
    for i in 0..<n {
        let a = max(i - 1, 0), b = min(i + 1, n - 1)
        let dt = imuT[b] - imuT[a]
        if dt > 0 { alpha[i] = (gyro[b] - gyro[a]) / dt }
    }
    var out = accel
    for i in 0..<n {
        var smooth = V3(0, 0, 0)
        var count = 0.0
        for j in max(i - 2, 0)...min(i + 2, n - 1) { smooth += alpha[j]; count += 1 }
        smooth /= count
        let w = gyro[i]
        out[i] = accel[i] - simd_cross(smooth, r) - simd_cross(w, simd_cross(w, r))
    }
    return out
}

/// The alignment on the frames a..<b only. Map segments without a located frame in that
/// range are left out; the result refers to the frames of the range.
public func inertialAlign(frames a: Int, _ b: Int, t: [Double], R: [Rot], p: [V3], posed: [Bool], segment: [Int],
                   imuT: [Double], gyro: [V3], accel: [V3], fitting: [Int] = [],
                   tieLog: [Double] = [], tieSigma: [Double] = [],
                   config: InertialAlignConfig = InertialAlignConfig()) -> InertialAlignment? {
    if b - a < 3 { return nil }
    var number: [Int: Int] = [:]
    for k in a..<b where posed[k] && segment[k] >= 0 && number[segment[k]] == nil { number[segment[k]] = number.count }
    let seg = (a..<b).map { number[segment[$0]] ?? -1 }
    let pos = (a..<b).map { posed[$0] && seg[$0 - a] >= 0 }
    // The IMU samples around the range.
    func firstIndex(after tq: Double) -> Int {
        var lo = 0, hi = imuT.count
        while lo < hi { let mid = (lo + hi) / 2; if imuT[mid] <= tq { lo = mid + 1 } else { hi = mid } }
        return lo
    }
    let i0 = max(0, firstIndex(after: t[a] - 0.5) - 1), i1 = min(imuT.count, firstIndex(after: t[b - 1] + 0.5) + 1)
    if i1 - i0 < 3 { return nil }
    return inertialAlign(t: Array(t[a..<b]), R: Array(R[a..<b]), p: Array(p[a..<b]), posed: pos, segment: seg,
                         imuT: Array(imuT[i0..<i1]), gyro: Array(gyro[i0..<i1]), accel: Array(accel[i0..<i1]),
                         fitting: fitting.count == t.count ? Array(fitting[a..<b]) : [],
                         tieLog: tieLog.count == t.count ? Array(tieLog[a..<b]) : [],
                         tieSigma: tieSigma.count == t.count ? Array(tieSigma[a..<b]) : [], config: config)
}

/// The alignment for a recording of any length. The fit takes time and memory that grow
/// faster than the recording, so a long one is fitted in pieces of about `core` seconds,
/// each together with `margin` seconds on either side, and the pieces are joined by their
/// steps from frame to frame. A recording up to core + 2 margin is fitted in one piece.
public func inertialAlignPieces(t: [Double], R: [Rot], p: [V3], posed: [Bool], segment: [Int],
                         imuT: [Double], gyro: [V3], accel: [V3], fitting: [Int] = [], core: Double = 60, margin: Double = 15,
                         tieLog: [Double] = [], tieSigma: [Double] = [],
                         config: InertialAlignConfig = InertialAlignConfig()) -> InertialAlignment? {
    let N = t.count
    if N < 3 { return nil }
    let T = t[N - 1] - t[0]
    if T <= core + 2 * margin {
        return inertialAlign(t: t, R: R, p: p, posed: posed, segment: segment, imuT: imuT, gyro: gyro, accel: accel, fitting: fitting,
                             tieLog: tieLog, tieSigma: tieSigma, config: config)
    }
    let pieces = Int((T / core).rounded(.up))
    let length = T / Double(pieces)
    func index(_ tq: Double) -> Int {  // first frame at or after tq
        var lo = 0, hi = N
        while lo < hi { let mid = (lo + hi) / 2; if t[mid] < tq { lo = mid + 1 } else { hi = mid } }
        return lo
    }
    var fits: [(c0: Int, c1: Int, a: Int, fit: InertialAlignment?)] = []
    for c in 0..<pieces {
        let c0 = c == 0 ? 0 : index(t[0] + Double(c) * length)
        let c1 = c == pieces - 1 ? N : index(t[0] + Double(c + 1) * length)
        if c1 <= c0 { continue }
        let a = index(t[c0] - margin), b = min(N, index(t[c1 - 1] + margin) + 1)
        fits.append((c0, c1, a, inertialAlign(frames: a, b, t: t, R: R, p: p, posed: posed, segment: segment,
                                             imuT: imuT, gyro: gyro, accel: accel, fitting: fitting,
                                             tieLog: tieLog, tieSigma: tieSigma, config: config)))
    }
    let good = fits.indices.filter { fits[$0].fit != nil }
    if good.isEmpty { return nil }
    var out = InertialAlignment(p: [V3](repeating: V3(0, 0, 0), count: N), source: [Int](repeating: 0, count: N),
                                scale: [Double](repeating: .nan, count: N), gravity: [V3](repeating: V3(0, 0, 0), count: N),
                                gravityFreeNorm: 0, accelBias: V3(0, 0, 0), stencils: [], log: [])
    if config.leverArm {   // one lever arm for the whole recording: the median of the pieces', per axis
        let arms = good.map { fits[$0].fit!.leverArm }
        out.leverArm = V3(median(arms.map { $0.x }), median(arms.map { $0.y }), median(arms.map { $0.z }))
    }
    for (i, piece) in fits.enumerated() {
        if let fit = piece.fit {
            for k in piece.c0..<piece.c1 {
                let j = k - piece.a
                out.p[k] = k == 0 ? V3(0, 0, 0) : out.p[k - 1] + (j > 0 ? fit.p[j] - fit.p[j - 1] : V3(0, 0, 0))
                out.source[k] = fit.source[j]; out.scale[k] = fit.scale[j]; out.gravity[k] = fit.gravity[j]
            }
            out.gravityFreeNorm += fit.gravityFreeNorm / Double(good.count)
            out.accelBias = fit.accelBias
            out.log += fit.log
        } else {
            // No fit for this piece: the scale and gravity of the nearest piece that has one.
            let near = good.min { abs($0 - i) < abs($1 - i) }!
            let other = fits[near].fit!
            let s = median(other.scale.filter { !$0.isNaN })
            let g = near < i ? other.gravity[other.gravity.count - 1] : other.gravity[0]
            for k in piece.c0..<piece.c1 {
                out.p[k] = k == 0 ? V3(0, 0, 0) : out.p[k - 1] + s * (p[k] - p[k - 1])
                out.source[k] = posed[k] ? 1 : 2; out.scale[k] = s; out.gravity[k] = g
            }
            out.log.append(String(format: "%.0f-%.0f s: no fit of its own, scale of the neighbouring piece", t[piece.c0], t[piece.c1 - 1]))
        }
    }
    return out
}

/// The odometry's result in metres.
public func metres(_ res: OdometryResult, inertial: Bool, imuT: [Double], gyro: [V3], accel: [V3]?,
            core: Double = 60, margin: Double = 15, align: InertialAlignConfig = InertialAlignConfig()) -> VioResult {
    let n = res.t.count
    if inertial, res.metricFrom >= 0, let g = res.gravity {
        return VioResult(t: res.t, p: res.p, R: res.R, valid: [Bool](repeating: true, count: n), fromVision: res.posed,
                         metresFrom: "bundle adjustment", odometry: res, up: -g / simd_length(g))
    }
    if let accel = accel,
       let ir = inertialAlignPieces(t: res.t, R: res.R, p: res.p, posed: res.posed, segment: res.segment,
                                    imuT: imuT, gyro: gyro, accel: accel, fitting: res.fitting, core: core, margin: margin,
                                    tieLog: res.tieLog, tieSigma: res.tieSigma, config: align) {
        let g = ir.gravity[n - 1]
        var logged = res
        logged.log += ir.log   // what the fit says: gaps bridged, still moments
        return VioResult(t: res.t, p: ir.p, R: res.R, valid: ir.source.map { $0 > 0 }, fromVision: ir.source.map { $0 == 1 },
                         metresFrom: "alignment", odometry: logged, up: -g / simd_length(g), scale: ir.scale,
                         leverArm: ir.leverArm)
    }
    return VioResult(t: res.t, p: res.p, R: res.R, valid: res.posed, fromVision: res.posed, metresFrom: "none",
                     odometry: res, up: nil)
}

public func runVio(_ input: OdometryInput, config: OdometryConfig = OdometryConfig(),
            core: Double = 60, margin: Double = 15, progress: ((Int, Int) -> Bool)? = nil) -> VioResult {
    let odometry = Odometry(input, config: config)
    odometry.progress = progress
    return metres(odometry.run(), inertial: config.inertial, imuT: input.imuT, gyro: input.gyro, accel: input.accel,
                  core: core, margin: margin, align: config.align)
}

// MARK: - Part of a result

extension OdometryResult {
    /// Frames a..<end only, numbered from 0. Map segments are numbered from the first one
    /// in the part; the map points stay as they are.
    public func frames(from a: Int) -> OdometryResult {
        let a = max(0, min(a, t.count))
        // Also with all frames kept: segments may not start at 0 when the odometry gave up
        // frames at the front (Odometry.dropFrames).
        if a == 0 && (segment.first { $0 >= 0 } ?? 0) == 0 { return self }
        var out = self
        out.t = Array(t[a...]); out.R = Array(R[a...]); out.p = Array(p[a...]); out.posed = Array(posed[a...])
        let first = segment[a...].filter { $0 >= 0 }.min() ?? 0
        out.segment = segment[a...].map { $0 >= 0 ? $0 - first : -1 }
        out.keyframes = keyframes.filter { $0 >= a }.map { $0 - a }
        if fitting.count == t.count { out.fitting = Array(fitting[a...]) }
        out.metricFrom = metricFrom < 0 ? -1 : max(metricFrom - a, 0)
        return out
    }
}

extension VioResult {
    /// Frames a..<end only, numbered from 0.
    public func frames(from a: Int) -> VioResult {
        let a = max(0, min(a, t.count))
        if a == 0 && (odometry.segment.first { $0 >= 0 } ?? 0) == 0 { return self }
        var out = self
        out.t = Array(t[a...]); out.p = Array(p[a...]); out.R = Array(R[a...])
        out.valid = Array(valid[a...]); out.fromVision = Array(fromVision[a...])
        if scale.count == t.count { out.scale = Array(scale[a...]) }
        out.odometry = odometry.frames(from: a)
        return out
    }
}

/// Metres along the valid part of a path.
public func pathLength(_ res: VioResult) -> Double {
    var length = 0.0
    for k in stride(from: 1, to: res.t.count, by: 1) where res.valid[k] && res.valid[k - 1] {
        length += simd_length(res.p[k] - res.p[k - 1])
    }
    return length
}

/// Scale to use at every frame where the alignment gave none: the nearest earlier one,
/// before the first the first one, and `fallback` if there is none at all.
public func filledScale(_ scale: [Double], count n: Int, fallback: Double) -> [Double] {
    var out = [Double](repeating: .nan, count: n)
    var last = Double.nan
    for k in 0..<n {
        if k < scale.count, scale[k].isFinite, scale[k] > 0 { last = scale[k] }
        out[k] = last
    }
    var next = fallback
    for k in stride(from: n - 1, through: 0, by: -1) {
        if out[k].isNaN { out[k] = next } else { next = out[k] }
    }
    return out
}

/// Map points in the frame of a metric trajectory `pm`: a point keeps its place relative
/// to the frame at which it was put into the map, at that frame's scale.
public func metricPoints(_ map: [(X: V3, born: Int)], odometry p: [V3], metric pm: [V3], scale: [Double]) -> [V3] {
    map.map { pm[$0.born] + scale[$0.born] * ($0.X - p[$0.born]) }
}

// MARK: - Files

/// time [ns] x y z qx qy qz qw per frame with a position: what the offline tools read.
public func trajectoryText(_ res: VioResult, clockOffset: Double = 0) -> String {
    var out = ""
    for k in 0..<res.t.count where res.valid[k] {
        let q = res.R[k].vector
        out += String(format: "%.0f %.7f %.7f %.7f %.7f %.7f %.7f %.7f\n", ((res.t[k] + clockOffset) * 1e9).rounded(),
                      res.p[k].x, res.p[k].y, res.p[k].z, q.x, q.y, q.z, q.w)
    }
    return out
}

/// A point cloud file (PLY, text). With `colors` (one per point, red green blue) the points are coloured.
public func plyText(_ points: [V3], colors: [SIMD3<UInt8>] = []) -> String {
    let coloured = colors.count == points.count && !points.isEmpty
    var out = "ply\nformat ascii 1.0\nelement vertex \(points.count)\nproperty float x\nproperty float y\nproperty float z\n"
    if coloured { out += "property uchar red\nproperty uchar green\nproperty uchar blue\n" }
    out += "end_header\n"
    for (i, x) in points.enumerated() {
        out += String(format: "%.4f %.4f %.4f", x.x, x.y, x.z)
        if coloured { out += " \(colors[i].x) \(colors[i].y) \(colors[i].z)" }
        out += "\n"
    }
    return out
}
