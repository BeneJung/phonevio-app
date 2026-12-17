//
//  Odometry.swift
//  Our VIO
//
//  Monocular visual-inertial odometry that takes the rotation from the gyro: the port of
//  phonevio/vio/vo.py (see there and docs/OWN_VIO.md for the reasoning and measurements).
//
//  With the rotation known, what is left is linear: a point X seen from position p along
//  the world direction d satisfies d x (X - p) = 0. So the translation direction between
//  two views needs 2 points, a camera position needs 2 mapped points, and a point is
//  triangulated by one 3x3 solve. The steps: initialise a map from two views, locate each
//  frame against the map, add points as soon as their rays open an angle, refine a window
//  of keyframes by bundle adjustment. Once the accelerometer has given a first scale and
//  gravity (InertialAlign.swift), the map is put in metres and the accelerometer becomes
//  part of the bundle adjustment.
//

import Foundation
import simd

public struct OdometryConfig {
    public var initParallaxDeg = 1.5      // median rotation-compensated parallax to initialise
    public var initMinTracks = 40
    // Per point, before it is triangulated. 1 deg until 1 Dec 2026; with 2 the live chain on
    // the eight recordings goes from 5.8 to 4.5 cm (advio-15 14.2 to 10.3, 9559250e9a 12.7 to
    // 7.9), and the pass over the seven phone recordings is better or equal on each
    // (docs/OWN_VIO.md, "A few settings to choose from" and "Four improvements").
    public var triParallaxDeg = 2.0
    public var reprojPx = 2.0
    public var minPoseInliers = 12
    public var kfParallaxDeg = 2.0
    public var kfMinShared = 0.6          // share of the last keyframe's tracks still visible
    public var kfMaxGap = 20              // frames
    public var window = 8                 // keyframes per bundle adjustment
    public var rotSigmaRad = 0.002        // gyro prior between keyframes: fixed part
    public var rotSigmaRate = 0.002       // ... plus this per second
    public var ransacIterations = 40
    public var bundleAdjust = true
    // Cost evaluations per bundle adjustment. 1: no step is taken, and the bundle adjustment
    // only removes points that no longer fit the keyframes of the window. That is the
    // default because it is what measured best (five seeds, eight recordings, tracks of the
    // Python front end, metres from the alignment afterwards): 4.8 cm, against 6.0 cm with
    // one step, 6.4 cm when run to convergence and 5.3 cm without any bundle adjustment.
    // The Python odometry is at 4.7 cm, and its bundle adjustment turned out to act the
    // same way: its optimiser stops at its cap of 12 evaluations with the cost unchanged in
    // most windows. See docs/OWN_VIO.md, "The odometry on the phone".
    public var baEvaluations = 1
    public var anchors = 0                // keyframes before the window that hold its points in place
    public var biasSigma = 0.01           // rad/s, gyro bias left in the data
    public var biasGain = 0.02            // share of one frame's correction that enters the estimate
    // Accelerometer inside the bundle adjustment. Off: it needs a bundle adjustment that
    // takes steps (baEvaluations of 5 or more), and measured 5.6 cm that way against 4.8 cm
    // with the alignment afterwards.
    public var inertial = false
    public var metricMinSeconds = 12.0    // located time before the first switch to metres
    public var accelSigma = 0.03          // m/s^2
    public var velPriorSigma = 0.03       // m/s, on the oldest keyframe of the window
    public var accelBiasStepSigma = 0.003 // m/s^2 between two bundle adjustments
    public var accelBiasSigma = 0.1       // m/s^2
    public var gravityStepSigma = 0.02    // m/s^2
    // What was seen in a frame is given up this long after it: a recording of ten minutes
    // would otherwise hold some hundred megabytes of it. Points not placed in 3D by then
    // start again from the current frame.
    public var keepSeconds = 30.0
    public var seed: UInt64 = 0
    public var trace = false              // for checks: one log line per located frame
    // Points counted per part of the image when a position is chosen (see `locate`); 0: all.
    // 2 per part of 0.2 focal lengths since 1 Dec 2026: on a wall with a regular grid of dots the
    // points of one region drifted together and outvoted the rest (advio-15 at every second
    // frame: 33.5 cm, with this 9.9; at all frames 4.5 to 4.3 cm on the eight recordings).
    // With 3 the eight are at 4.2 cm, but one seed in five still failed on that wall.
    public var perCell = 2
    public var cellSize = 0.2             // of the focal length
    // Handover across a loss (docs/OWN_VIO.md, "Across a loss"): tracks that already had a place in
    // the map before the loss and are placed again by the new map are the same points seen by
    // both; their two places give the new map's size and shift against the old one. With
    // `handover` the new map is put into the old one's frame; with `handoverSameMap` as well it
    // goes on as the same map, so the fit to the accelerometer sees no break. Taken only from
    // `handoverMinPoints` shared points, with a misfit under `handoverMisfit` of their depth.
    public var handover = false
    public var handoverSameMap = true
    public var handoverMinPoints = 6
    public var handoverMisfit = 0.1         // of the points' depth: how far a shared point may be from the fit
    public var handoverMinShare = 0.7       // of the shared points within that
    public var handoverMaxTurnDeg = 2.0     // between the two sets of points; more means one of the maps is wrong
    public var handoverFittedOnly = true    // only points that fitted the last located frame before the loss
    // Triangulation angle while the map runs empty: in a frame with fewer than `lowAngleBelow`
    // points fitting its position, new points are placed from `lowAngleDeg` instead of
    // `triParallaxDeg` (docs/OWN_VIO.md, stage 3d: "not tried"). 0: off.
    // On since 17 Dec 2026 at 40: fast turns empty the map before new points reach 2 deg. Three
    // seeds, eight phone recordings and TUM-VI room2-6 (fisheye lens): maps per run 4.3 to 3
    // (loop 615923db4d), 2 to 1 (87a8d65a1a), 7.7 to 3.7 (room6), 39 to 35 (room5); errors within
    // the seeds' spread everywhere (rooms against ground truth 2.4/2.6/2.9/4.4/1.8 cm, now
    // 2.4/2.4/3.0/4.4/1.9).
    public var lowAngleBelow = 40
    public var lowAngleDeg = 1.0
    // A new point is accepted by its depth uncertainty instead of the angle `triParallaxDeg`
    // (VIO survey, 4 Dec 2026; OKVIS2's updateLandmarks): with the rays' directions known to
    // this many px (at the focal length of `input.focal`), three standard deviations of its
    // position along the worst direction must stay under 85 % of its nearest depth. With two
    // rays that is about an angle of 3 sigma / 0.85; it differs from the angle rule where a
    // third ray or unequal depths change the uncertainty. 0: off (the angle), as until 4 Dec 2026.
    public var triUncertaintyPx = 0.0
    // Turning on the spot (after Pirchheim et al. 2013, "Handling pure camera rotation in
    // keyframe-based SLAM"): when a frame cannot be located but the tracks it shares with the
    // last located frame have moved by less than `rotationOnlyDeg` (median, the gyro's rotation
    // taken out), the phone only turned. The position is then held and the map kept, for at
    // most `rotationOnlyLongest` s; if the map's points fit again, it goes on as the same map.
    // 0: off (a loss is declared at once, as before).
    public var rotationOnlyLongest = 0.0
    public var rotationOnlyDeg = 0.5
    public var rotationOnlyMinTracks = 20
    public var rotationOnlyDimBelow: Float = 28   // mean image value under which a frame is not taken as turning (the hints' "too dark")
    // The fit to the accelerometer (InertialAlign.swift), wherever this odometry's result is put
    // in metres: while it runs (`inertial`), live, and after a pass.
    public var align = InertialAlignConfig()

    public init() {}
}

/// What the odometry works on: tracks as unit rays per frame, and the IMU in the camera frame.
public struct OdometryInput {
    public var t: [Double] = []          // frame times [s]
    public var ids: [[Int]] = []         // per frame: the tracks seen
    public var rays: [[V3]] = []         // per frame: their unit rays in the camera frame
    public var imuT: [Double] = []       // [s], same clock as t
    public var gyro: [V3] = []           // rad/s
    public var accel: [V3]? = nil        // specific force, m/s^2
    public var focal: Double = 500       // px, turns angles into pixels for thresholds

    public init() {}
}

public struct OdometryResult {
    public var t: [Double]
    public var R: [Rot]                  // world <- camera
    public var p: [V3]
    public var posed: [Bool]             // position estimated from the map
    public var segment: [Int]            // map segment of each frame (-1 before the first map)
    public var keyframes: [Int]
    public var pointIDs: [Int]
    public var points: [V3]
    public var metricFrom: Int           // frame at which the accelerometer was switched on (-1: never)
    public var gravity: V3?
    public var accelBias: V3?
    public var log: [String]
    public var fitting: [Int] = []       // points that fitted the position of each frame
    // For checks (step 4d of "Settings that follow the conditions"): at the first frame of a map
    // segment, the known log of its scale against the segment before, and that value's sigma
    // (0: none, the fit's usual loose tie applies).
    public var tieLog: [Double] = []
    public var tieSigma: [Double] = []
}

// MARK: - Geometry with known rotation

/// Direction of p2 - p1 from world directions of the same points. Each point gives
/// t . (d1 x d2) = 0; two points fix the direction (2-point RANSAC).
public func translationDirection(_ d1: [V3], _ d2: [V3], threshold thr: Double, rng: inout SeededGenerator,
                          iterations: Int = 60) -> (t: V3?, inliers: [Bool]) {
    let count = d1.count
    let n = (0..<count).map { simd_cross(d1[$0], d2[$0]) }
    let nn = n.map { simd_length($0) }
    let moving = (0..<count).filter { nn[$0] > 0.3 * thr }
    var best = [Bool](repeating: false, count: count), bestCount = 0
    var bestT: V3? = nil
    if moving.count < 8 { return (nil, best) }
    func errors(_ t: V3) -> [Bool] {
        (0..<count).map { i in
            let plane = simd_cross(t, d1[i])
            let pn = simd_length(plane)
            return pn > 1e-6 && abs(simd_dot(plane, d2[i])) / max(pn, 1e-9) < thr
        }
    }
    for _ in 0..<iterations {
        let (a, b) = rng.pair(moving.count)
        var t = simd_cross(n[moving[a]], n[moving[b]])
        let tn = simd_length(t)
        if tn < 1e-12 { continue }
        t /= tn
        let ok = errors(t)
        let c = ok.filter { $0 }.count
        if c > bestCount { bestT = t; best = ok; bestCount = c }
    }
    if bestT == nil || bestCount < 8 { return (nil, best) }
    // Least squares on the inliers: t is orthogonal to all normals.
    var M = M3(0)
    for i in 0..<count where best[i] {
        let v = n[i] / nn[i] * min(nn[i] / thr, 3.0)
        M += outer(v, v)
    }
    let t = symmetricEigen(M).vectors.columns.0
    // Sign: the depths in l1 d1 - l2 d2 = t must be positive.
    var pos = 0, sign = 1.0
    for s in [1.0, -1.0] {
        var c = 0
        for i in 0..<count where best[i] {
            // Least squares for (l1, l2) in [d1, -d2] l = s t.
            let a = d1[i], b = -d2[i], y = s * t
            let aa = simd_dot(a, a), ab = simd_dot(a, b), bb = simd_dot(b, b)
            let det = aa * bb - ab * ab
            if abs(det) < 1e-15 { continue }
            let ay = simd_dot(a, y), by = simd_dot(b, y)
            if (bb * ay - ab * by) / det > 0 && (aa * by - ab * ay) / det > 0 { c += 1 }
        }
        if c > pos { pos = c; sign = s }
    }
    if pos == 0 { return (nil, best) }
    return (sign * t, best)
}

/// Point closest to the rays p_k + l d_k, and its depth along each ray.
/// Smallest eigenvalue of a symmetric 3x3 matrix (closed form, trigonometric).
public func smallestEigenvalue(_ A: M3) -> Double {
    let a = A.columns
    let p1 = a.1.x * a.1.x + a.2.x * a.2.x + a.2.y * a.2.y
    let q = (a.0.x + a.1.y + a.2.z) / 3
    if p1 < 1e-30 { return min(a.0.x, a.1.y, a.2.z) }
    let p2 = (a.0.x - q) * (a.0.x - q) + (a.1.y - q) * (a.1.y - q) + (a.2.z - q) * (a.2.z - q) + 2 * p1
    let p = (p2 / 6).squareRoot()
    let B = (A - M3(diagonal: V3(q, q, q))) * (1 / p)
    let r = max(-1, min(1, B.determinant / 2))
    let phi = acos(r) / 3
    return q + 2 * p * cos(phi + 2 * Double.pi / 3)
}

public func triangulate(_ d: [V3], _ p: [V3]) -> (X: V3, depths: [Double])? {
    var A = M3(0), b = V3(0, 0, 0)
    for k in 0..<d.count {
        let P = across(d[k])
        A += P
        b += P * p[k]
    }
    if abs(A.determinant) < 1e-18 { return nil }
    let X = A.inverse * b
    return (X, (0..<d.count).map { simd_dot(X - p[$0], d[$0]) })
}

/// Camera position from world directions d to known points X: (I - d d^T)(X - p) = 0 is
/// linear in p. 2-point RANSAC, then least squares weighted by 1/depth^2.
///
/// With `cells` (one number per point: the part of the image it is in) and `perCell` > 0, a
/// position is judged by the points that fit it with at most `perCell` counted per part of
/// the image: many points in one region (a regular pattern on a wall, whose points can slip
/// together) then do not outvote fewer points spread over the whole picture.
public func locate(_ d: [V3], _ X: [V3], threshold thr: Double, rng: inout SeededGenerator, iterations: Int,
            start p0: V3, cells: [Int] = [], perCell: Int = 0) -> (p: V3?, inliers: [Bool]) {
    let n = d.count
    let P = d.map { across($0) }
    let PX = (0..<n).map { P[$0] * X[$0] }
    func inliers(_ p: V3) -> [Bool] { (0..<n).map { angle(d[$0], X[$0] - p) < thr } }
    let spread = perCell > 0 && cells.count == n
    let cellCount = spread ? (cells.max() ?? 0) + 1 : 0
    func score(_ ok: [Bool]) -> Int {
        if !spread { return ok.filter { $0 }.count }
        var per = [Int](repeating: 0, count: cellCount)
        for i in 0..<n where ok[i] { per[cells[i]] += 1 }
        return per.reduce(0) { $0 + min($1, perCell) }
    }
    var best = inliers(p0)
    var bestCount = score(best)
    for _ in 0..<iterations {
        let (a, b) = rng.pair(n)
        let A = P[a] + P[b]
        if pairTooFlat(d[a], d[b], A) { continue }
        let ok = inliers(A.inverse * (PX[a] + PX[b]))
        let c = score(ok)
        if c > bestCount { best = ok; bestCount = c }
    }
    if bestCount < 2 { return (nil, best) }
    var p = p0
    for _ in 0..<4 {
        var A = M3(0), b = V3(0, 0, 0)
        for i in 0..<n where best[i] {
            let depth = max(simd_dot(X[i] - p, d[i]), 1e-3)
            let w = 1 / (depth * depth)
            A += P[i] * w
            b += PX[i] * w
        }
        if condition(A) > 1e8 { return (nil, best) }
        p = A.inverse * b
        best = inliers(p)
        if best.filter({ $0 }).count < 2 { return (nil, best) }
    }
    return (p, best)
}

/// `condition(A) > 1e6` for A = P_a + P_b = 2I - da da^T - db db^T of two rays, decided without the
/// Jacobi sweeps where the answer is clear (4 Dec 2026; they were 40 % of the odometry's time). A's
/// eigenvalues are 2 and 2 - m, m = ((na + nb) +- sqrt((na - nb)^2 + 4 c^2)) / 2 (na = |da|^2, nb, c = da.db):
/// the largest 2, the smallest 2 - m+. Away from the limit (smallest 2e-6) by a factor 2 both ways this
/// decides as the sweeps do, whose error is some 1e-15; nearer, the sweeps decide: always the same answer.
public func pairTooFlat(_ da: V3, _ db: V3, _ A: M3) -> Bool {
    let na = simd_dot(da, da), nb = simd_dot(db, db), c = simd_dot(da, db)
    let smallest = 2 - ((na + nb) + ((na - nb) * (na - nb) + 4 * c * c).squareRoot()) / 2
    if smallest > 4e-6 { return false }
    if smallest < 1e-6 { return true }
    return condition(A) > 1e6
}

/// Orientation and position of one frame from mapped points, started at (R0, p0), with a
/// prior that keeps the orientation near R0 (the gyro prediction). Returns (w, p) with
/// R = R0 exp(w).
public func refinePose(rays: [V3], X: [V3], R0: Rot, p0: V3, sigmaRot: Double, sigmaRay: Double) -> (w: V3, p: V3) {
    let n = rays.count
    let x = leastSquares([0, 0, 0, p0.x, p0.y, p0.z], huber: 1.5, maxIterations: 15) { x in
        let R = R0 * rotation(V3(x[0], x[1], x[2]))
        let p = V3(x[3], x[4], x[5])
        var out = [Double](repeating: 0, count: 3 * n + 3)
        for i in 0..<n {
            let u = simd_normalize(X[i] - p)
            let c = simd_cross(R.act(rays[i]), u) / sigmaRay
            out[3 * i] = c.x; out[3 * i + 1] = c.y; out[3 * i + 2] = c.z
        }
        out[3 * n] = x[0] / sigmaRot; out[3 * n + 1] = x[1] / sigmaRot; out[3 * n + 2] = x[2] / sigmaRot
        return out
    }
    return (V3(x[0], x[1], x[2]), V3(x[3], x[4], x[5]))
}

/// Orientation of the second view and translation direction from epipolar geometry,
/// started at the gyro orientation R2 and the 2-point direction t. Returns (w, unit t).
public func refineTwoView(d1: [V3], rays2: [V3], R2: Rot, t: V3, sigmaRot: Double, sigmaRay: Double) -> (w: V3, t: V3) {
    var a = simd_cross(t, abs(t.x) < 0.9 ? V3(1, 0, 0) : V3(0, 1, 0))
    a = simd_normalize(a)
    let b = simd_cross(t, a)
    func direction(_ x: [Double]) -> V3 { simd_normalize(t + x[3] * a + x[4] * b) }
    let n = d1.count
    let x = leastSquares([0, 0, 0, 0, 0], huber: 1.5, maxIterations: 15) { x in
        let dir = direction(x)
        let R = R2 * rotation(V3(x[0], x[1], x[2]))
        var out = [Double](repeating: 0, count: n + 3)
        for i in 0..<n {
            var normal = simd_cross(dir, d1[i])
            normal /= max(simd_length(normal), 1e-9)
            out[i] = simd_dot(normal, R.act(rays2[i])) / sigmaRay
        }
        out[n] = x[0] / sigmaRot; out[n + 1] = x[1] / sigmaRot; out[n + 2] = x[2] / sigmaRot
        return out
    }
    return (V3(x[0], x[1], x[2]), direction(x))
}

// MARK: - The odometry

public final class Odometry {
    public private(set) var input: OdometryInput
    public let cfg: OdometryConfig
    public var n: Int { input.t.count }
    private var rng: SeededGenerator
    private var index: [[Int: Int]]   // per frame: track id -> position in ids/rays
    private var gyro: GyroRotation
    private var Rg: [Rot]             // gyro orientation at every frame
    private let hasAccel: Bool
    // Accelerometer integrals in the gyro's own frame, sampled at the frame times.
    private var iV: [V3] = [], iW: [V3] = [], iVB: [M3] = [], iWB: [M3] = []
    private var RgM: [M3] = []

    public private(set) var R: [Rot] = []
    public private(set) var p: [V3] = []
    public private(set) var v: [V3] = []
    public private(set) var posed: [Bool] = []
    public private(set) var segment: [Int] = []
    public private(set) var fitting: [Int] = []   // points that fitted the position of each frame (0 where none was found)
    private var X: [Int: V3] = [:]
    private var born: [Int: Int] = [:]  // frame at which a point was placed in 3D
    public private(set) var kfs: [Int] = []
    private var first: [Int: Int] = [:]
    private var bias = V3(0, 0, 0)    // gyro bias still left in the data, camera frame [rad/s]
    private var metric = false
    private var metricFrom = -1
    private var g = V3(0, 0, 0), ba = V3(0, 0, 0)
    private var velUnsureUntil = -1
    public private(set) var log: [String] = []
    // State of the main loop.
    private var lastTry = 0
    private var located = 0.0   // time with a position from the map, all segments together
    private var seg = -1
    private var anchor = 0      // frame a new map would start from
    private var mapStart = 0    // frame the current map was started from
    private var mapped = false
    private var speed = 0.0
    private var released = 0    // frames before this one have given up what was seen in them
    private var lastHandover = false   // the map just started was put into the frame of the one before
    /// Per frame: too dim to take a frame that cannot be located as turning on the spot (set by the pass).
    public var dim: [Bool] = []
    /// Per frame: how much noisier its rays are than a well-lit frame's (1: as usual; set by the
    /// pass from the brightness if asked for). A noisier frame turns the gyro's orientation less.
    public var rayNoise: [Double] = []
    public private(set) var lowAngleFrames = 0   // frames in which points were placed from `lowAngleDeg`
    private var lastFitted = Set<Int>()   // points that fitted the newest located frame
    /// Called after every frame with (frames done, frames in all); return false to stop.
    public var progress: ((Int, Int) -> Bool)?

    public init(_ input: OdometryInput, config: OdometryConfig = OdometryConfig()) {
        self.input = input
        self.cfg = config
        rng = SeededGenerator(seed: config.seed)
        index = input.ids.map { ids in Dictionary(uniqueKeysWithValues: ids.enumerated().map { ($1, $0) }) }
        let gy = GyroRotation(t: input.imuT, rate: input.gyro)
        gyro = gy
        Rg = input.t.map { gy.at($0) }
        // The accelerometer enters through the bundle adjustment; without one it is used
        // afterwards only (alignment).
        hasAccel = input.accel != nil && config.inertial && config.bundleAdjust
        if hasAccel, let accel = input.accel {
            // The same samples the gyro integration kept (strictly increasing times).
            var keep: [Int] = []
            for i in 0..<input.imuT.count where keep.isEmpty || input.imuT[i] > input.imuT[keep[keep.count - 1]] { keep.append(i) }
            let a = keep.enumerated().map { gy.R[$0.offset].act(accel[$0.element]) }
            let V = integral(a, gy.t), W = integral(integral(a, gy.t), gy.t)
            let Rm = gy.R.map { M3($0) }
            let VB = integral(Rm, gy.t), WB = integral(integral(Rm, gy.t), gy.t)
            iV = input.t.map { interpolate($0, gy.t, V, mixV) }
            iW = input.t.map { interpolate($0, gy.t, W, mixV) }
            iVB = input.t.map { interpolate($0, gy.t, VB, mixM) }
            iWB = input.t.map { interpolate($0, gy.t, WB, mixM) }
            RgM = Rg.map { M3($0) }
        }
    }

    /// For frames that arrive one at a time (`addGyro`, then `add`). The accelerometer is
    /// not part of this: metres come from the alignment (LiveOdometry.swift).
    public init(config: OdometryConfig = OdometryConfig(), focal: Double) {
        input = OdometryInput()
        input.focal = focal
        cfg = config
        rng = SeededGenerator(seed: config.seed)
        index = []
        gyro = GyroRotation(t: [], rate: [])
        Rg = []
        hasAccel = false
    }

    /// Gyro sample in the camera frame. Samples must reach past a frame's time before the
    /// frame is added.
    public func addGyro(t: Double, rate: V3) { gyro.append(t: t, rate: rate) }

    /// One more frame: the tracks seen in it as unit rays in the camera frame. Returns its number.
    @discardableResult
    public func add(t: Double, ids: [Int], rays: [V3]) -> Int {
        let k = n
        input.t.append(t); input.ids.append(ids); input.rays.append(rays)
        index.append(Dictionary(uniqueKeysWithValues: ids.enumerated().map { ($1, $0) }))
        Rg.append(gyro.at(t))
        R.append(k > 0 ? R[k - 1] : identityRotation)
        p.append(k > 0 ? p[k - 1] : V3(0, 0, 0))
        v.append(V3(0, 0, 0))
        posed.append(false)
        segment.append(-1)
        if k > 0 {
            step(k)
            release(k)
        }
        return k
    }

    public var isMapped: Bool { mapped }
    /// The oldest frame the odometry still builds on: the one the current map was started
    /// from, or without a map the oldest one a new map could still start from. A pass that
    /// starts there reaches the same state; what came before is not needed.
    public var neededFrom: Int { mapped ? mapStart : anchor }
    public var locatedSeconds: Double { located }
    /// The map as it is now: every point with the frame at which it was placed.
    public var map: [(X: V3, born: Int)] { X.map { ($0.value, born[$0.key] ?? 0) } }
    /// The same in the order of the tracks' ids, with the ids.
    public var mapIDs: [Int] { X.keys.sorted() }
    /// Whether the track with this id has a place in the map.
    public func hasPoint(_ id: Int) -> Bool { X[id] != nil }
    public func mapPoints(_ ids: [Int]) -> [(X: V3, born: Int)] { ids.map { (X[$0]!, born[$0] ?? 0) } }

    /// The points of the current map not in `following`, as seen at time `t` (normalised
    /// image coordinates, x/z and y/z in the camera): from the newest located pose turned by
    /// the gyro to `t` (bias taken out), the position held. Only points seen within
    /// `maxTurnDeg` of the direction from which they were placed and at a distance within a
    /// factor 2 of it (OKVIS2's gate in `matchToMap`), nearest first. For finding lost points
    /// again (survey candidate 11, 4 Dec 2026). Needs gyro samples up to `t`.
    public func lostPointsSeen(at t: Double, following: Set<Int>, maxTurnDeg: Double = 35, limit: Int = 300) -> [(id: Int, x: Double, y: Double)] {
        guard mapped, let k = posed.lastIndex(of: true), k < segment.count, segment[k] == seg,
              let tLast = gyro.t.last, tLast >= t, t >= input.t[k] else { return [] }
        let Rt = simd_normalize(R[k] * (Rg[k].inverse * gyro.at(t) * rotation(-bias * (t - input.t[k]))))
        let toCamera = Rt.inverse, cosTurn = cos(maxTurnDeg * .pi / 180)
        var out: [(id: Int, x: Double, y: Double, depth: Double)] = []
        for (id, Xw) in X where !following.contains(id) {
            guard let b = born[id], b >= 0, b < segment.count, segment[b] == seg else { continue }
            let d = toCamera.act(Xw - p[k])
            // In front, and within about 63 deg of the axis (|x/z|, |y/z| < 2).
            guard d.z > 1e-6, abs(d.x) < 2 * d.z, abs(d.y) < 2 * d.z else { continue }
            let now = Xw - p[k], then = Xw - p[b]
            let ln = simd_length(now), lt = simd_length(then)
            guard lt > 0, ln > 0.5 * lt, ln < 2 * lt, simd_dot(now, then) >= cosTurn * ln * lt else { continue }
            out.append((id, d.x / d.z, d.y / d.z, d.z))
        }
        out.sort { $0.depth < $1.depth }
        return out.prefix(limit).map { ($0.id, $0.x, $0.y) }
    }

    /// Frames given up at the front so far (`dropFrames`).
    public private(set) var dropped = 0

    /// Gives up the first `m` frames, with the points placed in them, so that frame m
    /// becomes frame 0: for an odometry that runs for a long time before what it gives is
    /// kept (the warm-up before a recording). Only frames before `neededFrom`, and only
    /// for frames that came in one at a time without the accelerometer.
    public func dropFrames(_ m: Int) {
        guard m > 0, m <= neededFrom, m < n - 1, !hasAccel else { return }
        input.t.removeFirst(m); input.ids.removeFirst(m); input.rays.removeFirst(m)
        index.removeFirst(m); Rg.removeFirst(m)
        R.removeFirst(m); p.removeFirst(m); v.removeFirst(m)
        posed.removeFirst(m); segment.removeFirst(m)
        fitting.removeFirst(min(m, fitting.count))
        // The points of the current map were placed from its first frame on, which is kept;
        // older ones belong to maps that were lost.
        X = X.filter { (born[$0.key] ?? 0) >= m }
        born = born.filter { $0.value >= m }.mapValues { $0 - m }
        kfs = kfs.filter { $0 >= m }.map { $0 - m }
        first = first.filter { $0.value >= m }.mapValues { $0 - m }
        if metricFrom >= 0 { metricFrom = max(metricFrom - m, 0) }
        velUnsureUntil = max(velUnsureUntil - m, -1)
        lastTry = max(lastTry - m, 0)
        anchor -= m
        mapStart = max(mapStart - m, 0)
        released = max(released - m, 0)
        gyro.drop(before: input.t[0])
        dropped += m
    }

    /// What was seen in frames older than `keepSeconds` is given up.
    private func release(_ k: Int) {
        let limit = input.t[k] - cfg.keepSeconds
        let before = released
        while released < k - 1 && input.t[released] < limit {
            input.ids[released] = []; input.rays[released] = []; index[released] = [:]
            released += 1
        }
        if released / 256 != before / 256 { first = first.filter { $0.value >= released } }
    }

    // MARK: helpers

    private func dirs(_ k: Int, _ ids: [Int]) -> [V3] {
        ids.map { R[k].act(input.rays[k][index[k][$0]!]) }
    }

    private func dir(_ k: Int, _ id: Int) -> V3 { R[k].act(input.rays[k][index[k][id]!]) }

    /// Tracks seen in both frames, in ascending order of their id.
    private func common(_ a: Int, _ b: Int) -> [Int] {
        input.ids[a].filter { index[b][$0] != nil }.sorted()
    }

    /// Accelerometer between frames i and j, in the camera frame of i: time, position and
    /// velocity change (alpha, beta) and how the bias enters them (A, B):
    ///     p_j = p_i + v_i dt + g dt^2 / 2 + R_i (alpha - A b)
    ///     v_j = v_i + g dt + R_i (beta - B b)
    private func pre(_ i: Int, _ j: Int) -> (dt: Double, alpha: V3, beta: V3, A: M3, B: M3) {
        let dt = input.t[j] - input.t[i]
        let Ri = RgM[i].transpose
        return (dt, Ri * (iW[j] - iW[i] - iV[i] * dt), Ri * (iV[j] - iV[i]),
                Ri * (iWB[j] - iWB[i] - iVB[i] * dt), Ri * (iVB[j] - iVB[i]))
    }

    /// Position and velocity of frame j predicted from frame i by the accelerometer.
    private func carry(_ i: Int, _ j: Int) -> (p: V3, v: V3) {
        let q = pre(i, j)
        return (p[i] + v[i] * q.dt + 0.5 * g * (q.dt * q.dt) + R[i].act(q.alpha - q.A * ba),
                v[i] + g * q.dt + R[i].act(q.beta - q.B * ba))
    }

    /// Rotation from frame a to b measured by the gyro, less the estimated bias.
    private func gyroRelative(_ a: Int, _ b: Int) -> Rot {
        let dt = input.t[b] - input.t[a]
        return Rg[a].inverse * Rg[b] * rotation(-bias * dt)
    }

    private func propagate(_ a: Int, _ b: Int) { R[b] = simd_normalize(R[a] * gyroRelative(a, b)) }

    // MARK: main loop

    public func run() -> OdometryResult {
        let n = self.n
        R = [Rot](repeating: identityRotation, count: n)
        p = [V3](repeating: V3(0, 0, 0), count: n)
        v = p
        posed = [Bool](repeating: false, count: n)
        segment = [Int](repeating: -1, count: n)
        for k in 1..<max(1, n) {
            if let report = progress, !report(k, n) { break }
            R[k] = R[k - 1]
            step(k)
            release(k)
        }
        return result()
    }

    /// The trajectory and map so far.
    public func result() -> OdometryResult {
        // Points in the order of their ids, so that the output does not depend on the
        // order of a dictionary.
        let ids = X.keys.sorted()
        return OdometryResult(t: input.t, R: R, p: p, posed: posed, segment: segment, keyframes: kfs, pointIDs: ids,
                              points: ids.map { X[$0]! }, metricFrom: metricFrom, gravity: metric ? g : nil,
                              accelBias: metric ? ba : nil, log: log,
                              fitting: (0..<input.t.count).map { $0 < fitting.count ? fitting[$0] : 0 })
    }

    /// Frame k, with all frames before it done.
    private func step(_ k: Int) {
        let thr = cfg.reprojPx / input.focal
        let t = input.t
        if mapped {
            propagate(k - 1, k)
            if localise(k, thr) {
                posed[k] = true; segment[k] = seg
                located += t[k] - t[k - 1]
                grow(k, thr)
                if isKeyframe(k) { addKeyframe(k) }
                if hasAccel && !metric && k - lastTry >= 30 && located >= cfg.metricMinSeconds {
                    lastTry = k
                    _ = goMetric(k)
                }
                return
            }
            // Turning on the spot: hold the position and keep the map (`rotationOnlyLongest`).
            if cfg.rotationOnlyLongest > 0 {
                var last = k - 1
                while last >= 0 && !posed[last] { last -= 1 }
                let dimNow = k < dim.count && dim[k]
                if !dimNow && last >= 0 && t[k] - t[last] <= cfg.rotationOnlyLongest {
                    let shared = common(last, k)
                    if shared.count >= cfg.rotationOnlyMinTracks {
                        let moved = shared.map { angle(dir(last, $0), dir(k, $0)) * 180 / .pi }
                        if median(moved) < cfg.rotationOnlyDeg {
                            p[k] = p[last]
                            if metric { v[k] = V3(0, 0, 0) }
                            if last == k - 1 {
                                log.append(String(format: "frame %d (%.2f s): not located, turning on the spot (%.2f deg moved): map kept",
                                                  k, t[k], median(moved)))
                            }
                            return
                        }
                    }
                }
            }
            // Lost the map: keep the orientation from the gyro; the position is held,
            // or carried by the accelerometer from the last keyframe once in metres.
            p[k] = p[k - 1]
            if metric { (p[k], v[k]) = carry(kfs[kfs.count - 1], k) }
            let recent = (max(0, k - 30)..<k).filter { posed[$0] }
            if recent.count >= 2 {
                let dt = t[recent[recent.count - 1]] - t[recent[0]]
                var path = 0.0
                for i in 1..<recent.count { path += simd_length(p[recent[i]] - p[recent[i - 1]]) }
                if dt > 0 { speed = path / dt }
            }
            log.append(String(format: "frame %d (%.2f s): map lost, coasting", k, t[k]))
            mapped = false; anchor = k
            return
        }
        propagate(k - 1, k)
        p[k] = p[k - 1]
        if metric { (p[k], v[k]) = carry(kfs[kfs.count - 1], k) }
        // The anchor must still share enough tracks with the current frame.
        while anchor < k - 1 && common(anchor, k).count < cfg.initMinTracks { anchor += 1 }
        var base = seg < 0 ? 1.0 : max(speed * (t[k] - t[anchor]), 1e-3)
        if metric { base = max(simd_length(p[k] - p[anchor]), 1e-3) }  // the accelerometer knows how far
        if let count = initialise(anchor, k, thr, base) {
            if metric { velUnsureUntil = k }
            if !(lastHandover && cfg.handoverSameMap) { seg += 1 }
            mapped = true
            mapStart = anchor
            located += t[k] - t[anchor]
            for j in anchor...k { segment[j] = seg }
            log.append(String(format: lastHandover && cfg.handoverSameMap
                              ? "frame %d (%.2f s): map segment %d continued from frame %d with %d points (handed over)"
                              : "frame %d (%.2f s): map segment %d started from frame %d with %d points",
                              k, t[k], seg, anchor, count))
        }
    }

    /// Starts a map from frames a and b. Returns the number of points, or nil.
    private func initialise(_ a: Int, _ b: Int, _ thr: Double, _ baseline: Double) -> Int? {
        let ids = common(a, b)
        if ids.count < cfg.initMinTracks { return nil }
        let d1 = dirs(a, ids)
        var d2 = dirs(b, ids)
        let par = (0..<ids.count).map { asin(min(simd_length(simd_cross(d1[$0], d2[$0])), 1)) * 180 / .pi }
        if median(par) < cfg.initParallaxDeg { return nil }
        var (tOpt, inl) = translationDirection(d1, d2, threshold: thr, rng: &rng)
        guard var t = tOpt, Double(inl.filter({ $0 }).count) >= Double(cfg.initMinTracks) * 0.6 else { return nil }
        // Orientation of b corrected by vision, with the gyro as the start.
        let dt = input.t[b] - input.t[a]
        let sel = (0..<ids.count).filter { inl[$0] }
        let (w, t2) = refineTwoView(d1: sel.map { d1[$0] }, rays2: sel.map { input.rays[b][index[b][ids[$0]]!] },
                                    R2: R[b], t: t, sigmaRot: cfg.biasSigma * dt + 1e-4, sigmaRay: 1.0 / input.focal)
        let Rnew = simd_normalize(R[b] * rotation(w))
        let d2new = ids.map { Rnew.act(input.rays[b][index[b][$0]!]) }
        let ok = (0..<ids.count).map { i -> Bool in
            let plane = simd_cross(t2, d1[i])
            return abs(simd_dot(plane, d2new[i])) / max(simd_length(plane), 1e-9) < thr
        }
        if ok.filter({ $0 }).count >= inl.filter({ $0 }).count {
            R[b] = Rnew; d2 = d2new; t = t2; inl = ok
            bias -= 0.5 * w / dt
            log.append(String(format: "frame %d: orientation corrected by %.2f deg over %.2f s", b,
                              simd_length(w) * 180 / .pi, dt))
        }
        var pa = p[a], pb = pa + baseline * t
        var new: [Int: V3] = [:]
        for i in 0..<ids.count where inl[i] {
            guard let tri = triangulate([d1[i], d2[i]], [pa, pb]), tri.depths.min()! > 0 else { continue }
            if max(angle(d1[i], tri.X - pa), angle(d2[i], tri.X - pb)) < thr { new[ids[i]] = tri.X }
        }
        if Double(new.count) < Double(cfg.initMinTracks) * 0.5 { return nil }
        lastHandover = false
        if seg >= 0 {
            // Points of the map before the loss that the new map has placed again, and (by default)
            // that fitted the last located frame: the others are biased towards wrong places,
            // since the map was lost because too few points fitted.
            let placedBefore = new.keys.filter { id in
                guard X[id] != nil, let bo = born[id], bo >= 0, bo < a, bo < segment.count, segment[bo] == seg else { return false }
                return true
            }
            let shared = placedBefore.filter { !cfg.handoverFittedOnly || lastFitted.contains($0) }.sorted()
            var note = String(format: "frame %d: %d of %d new points were placed in the map before, %d of them fitted its last located frame",
                              b, placedBefore.count, new.count, placedBefore.filter { lastFitted.contains($0) }.count)
            if shared.count >= max(cfg.handoverMinPoints, 3) {
                let xo = shared.map { X[$0]! }, xn = shared.map { new[$0]! }
                if let sim = fitSimilarity(xn, to: xo, withScale: true) {
                    let turnDeg = 2 * acos(min(abs(sim.rotation.real), 1)) * 180 / .pi
                    let paOld = sim.apply(pa)
                    let depth = median(xo.map { simd_length($0 - paOld) })
                    let good = (0..<shared.count).filter { simd_length(sim.apply(xn[$0]) - xo[$0]) <= cfg.handoverMisfit * depth }
                    let share = Double(good.count) / Double(shared.count)
                    let r = sim.scale
                    note += String(format: "; size %.3f of the guessed one, turned %.2f deg, %d of %d within %.0f %% of their depth",
                                   r, turnDeg, good.count, shared.count, 100 * cfg.handoverMisfit)
                    if cfg.handover, r > 1.0 / 3, r < 3, turnDeg < cfg.handoverMaxTurnDeg,
                       good.count >= cfg.handoverMinPoints, share >= cfg.handoverMinShare {
                        // Size and shift only: the orientations are the gyro's and shared by both maps.
                        var o = V3(0, 0, 0)
                        for i in good { o += xo[i] - r * xn[i] }
                        o /= Double(good.count)
                        for (i, x) in new { new[i] = r * x + o }
                        pa = r * pa + o; pb = r * pb + o
                        p[a] = pa
                        lastHandover = true
                        note += "; handed over"
                    }
                }
            }
            log.append(note)
        }
        for (i, x) in new { X[i] = x; born[i] = b }
        p[b] = pb
        posed[a] = true; posed[b] = true
        if kfs.isEmpty || kfs[kfs.count - 1] != a { kfs.append(a) }
        kfs.append(b)
        // Frames in between: locate against the new points, and map further tracks from them.
        first = [:]
        for i in input.ids[a] { first[i] = a }
        for j in (a + 1)..<max(a + 1, b) {
            propagate(j - 1, j)
            posed[j] = localise(j, thr)
            if posed[j] { grow(j, thr) } else { p[j] = p[j - 1] }
        }
        grow(b, thr)
        return new.count
    }

    private func localise(_ k: Int, _ thr: Double) -> Bool {
        let ids = input.ids[k].filter { X[$0] != nil }
        if ids.count < cfg.minPoseInliers { return false }
        let d = dirs(k, ids)
        let Xs = ids.map { X[$0]! }
        var cells: [Int] = []
        if cfg.perCell > 0 {
            cells = ids.map { id -> Int in
                let r = input.rays[k][index[k][id]!]
                let cx = min(max(Int((r.x / r.z / cfg.cellSize).rounded(.down)) + 16, 0), 31)
                let cy = min(max(Int((r.y / r.z / cfg.cellSize).rounded(.down)) + 16, 0), 31)
                return cy * 32 + cx
            }
        }
        let (pOpt, inl) = locate(d, Xs, threshold: thr, rng: &rng, iterations: cfg.ransacIterations, start: p[k - 1],
                                 cells: cells, perCell: cfg.perCell)
        if cfg.trace {
            func since(_ s: Double) -> Int {
                var j = k
                while j > 0 && input.t[k] - input.t[j] < s { j -= 1 }
                return input.ids[k].filter { index[j][$0] != nil }.count
            }
            log.append(String(format: "  trace %d %.2f s: tracks %d, seen 0.5 s ago %d, 1 s ago %d, with a point %d, fitting %d, keyframe %d back",
                              k, input.t[k], input.ids[k].count, since(0.5), since(1.0), ids.count, inl.filter({ $0 }).count,
                              k - (kfs.last ?? k)))
        }
        if cfg.trace, let pt = pOpt, inl.filter({ $0 }).count * 10 < ids.count * 7 {
            // Where in the image the points that do not fit are, by how much they miss, and how old their place is.
            var line = String(format: "  misfit %d %.2f s:", k, input.t[k])
            for (name, want) in [("fit", true), ("miss", false)] {
                let sel = (0..<ids.count).filter { inl[$0] == want }
                let xs = sel.map { input.rays[k][index[k][ids[$0]]!] }.map { $0.x / $0.z }
                let ys = sel.map { input.rays[k][index[k][ids[$0]]!] }.map { $0.y / $0.z }
                let err = sel.map { angle(d[$0], Xs[$0] - pt) * input.focal }
                let age = sel.map { Double(k - (born[ids[$0]] ?? k)) }
                let depth = sel.map { simd_length(Xs[$0] - pt) }
                // How the points moved in the image over the last two steps, in world directions (rotation taken out).
                var bend: [Double] = [], bx: [Double] = [], by: [Double] = [], stepNow: [Double] = [], stepBefore: [Double] = []
                if k >= 2 {
                    for m in sel {
                        guard let i1 = index[k - 1][ids[m]], let i2 = index[k - 2][ids[m]] else { continue }
                        let r0 = d[m], r1 = R[k - 1].act(input.rays[k - 1][i1]), r2 = R[k - 2].act(input.rays[k - 2][i2])
                        let acc = R[k].inverse.act(r0 - 2 * r1 + r2) * input.focal
                        bend.append(simd_length(acc)); bx.append(acc.x); by.append(acc.y)
                        stepNow.append(simd_length(r0 - r1) * input.focal); stepBefore.append(simd_length(r1 - r2) * input.focal)
                    }
                }
                line += String(format: " [step now %.1f px, before %.1f px, change of step %.1f px (x %.1f, y %.1f), %d tracks]", median(stepNow), median(stepBefore),
                               median(bend), median(bx), median(by), bend.count)
                line += String(format: " %@ %d: x %.2f (%.2f to %.2f), y %.2f, error %.1f px, placed %.0f frames ago, distance %.2f;", name, sel.count,
                               median(xs), xs.min() ?? 0, xs.max() ?? 0, median(ys), median(err), median(age), median(depth))
            }
            log.append(line)
            // Every point: fits or not, where it is now and where it was one and two frames ago (x/z, y/z).
            var dump = "  points \(k):"
            for m in 0..<ids.count {
                let r0 = input.rays[k][index[k][ids[m]]!]
                var text = String(format: " %d,%.4f,%.4f", inl[m] ? 1 : 0, r0.x / r0.z, r0.y / r0.z)
                for back in 1...2 where k >= back {
                    if let i = index[k - back][ids[m]] {
                        let r = (R[k].inverse * R[k - back]).act(input.rays[k - back][i])
                        text += String(format: ",%.4f,%.4f", r.x / r.z, r.y / r.z)
                    }
                }
                dump += text
            }
            log.append(dump)
        }
        guard var pk = pOpt, inl.filter({ $0 }).count >= cfg.minPoseInliers else { return false }
        while fitting.count <= k { fitting.append(0) }
        fitting[k] = inl.filter({ $0 }).count
        lastFitted = Set((0..<ids.count).filter { inl[$0] }.map { ids[$0] })
        let dt = max(input.t[k] - input.t[k - 1], 1e-3)
        let sel = (0..<ids.count).filter { inl[$0] }
        let (w, pr) = refinePose(rays: sel.map { input.rays[k][index[k][ids[$0]]!] }, X: sel.map { Xs[$0] }, R0: R[k],
                                 p0: pk, sigmaRot: cfg.biasSigma * dt + 1e-4,
                                 sigmaRay: (k < rayNoise.count ? rayNoise[k] : 1.0) / input.focal)
        pk = pr
        R[k] = simd_normalize(R[k] * rotation(w))
        bias -= cfg.biasGain * w / dt
        p[k] = pk
        return true
    }

    private func isKeyframe(_ k: Int) -> Bool {
        let last = kfs[kfs.count - 1]
        if k - last >= cfg.kfMaxGap { return true }
        let ids = common(last, k).filter { X[$0] != nil }
        let mappedInLast = input.ids[last].filter { X[$0] != nil }.count
        if Double(ids.count) < cfg.kfMinShared * Double(max(1, mappedInLast)) { return true }
        let par = ids.map { i -> Double in
            let x = X[i]!
            return angle(simd_normalize(x - p[last]), x - p[k]) * 180 / .pi
        }
        return median(par) > cfg.kfParallaxDeg
    }

    /// Triangulate tracks that have no 3D point yet, at every located frame: a track is
    /// mapped as soon as its ray from an earlier located frame and its ray from this frame
    /// open a large enough angle. The earlier frame is the most recent one with enough
    /// angle (a keyframe since the first sighting, or the first sighting).
    private func grow(_ k: Int, _ thr: Double) {
        let ids = input.ids[k].filter { X[$0] == nil }
        let old = ids.filter { first[$0] != nil }
        for i in ids where first[i] == nil { first[i] = k }
        if old.isEmpty { return }
        let recent = kfs.suffix(cfg.window).filter { posed[$0] && $0 < k }.reversed()
        let toDeg = 180 / Double.pi
        // Near the edge of losing the map, points are placed from a smaller angle (`lowAngleBelow`).
        let fitNow = k < fitting.count ? fitting[k] : 0
        let minAngle = cfg.lowAngleBelow > 0 && fitNow < cfg.lowAngleBelow ? min(cfg.lowAngleDeg, cfg.triParallaxDeg) : cfg.triParallaxDeg
        if minAngle < cfg.triParallaxDeg { lowAngleFrames += 1 }
        for i in old {
            let f = first[i]!
            // The first sighting may have been given up since (see `release`).
            guard index[f][i] != nil else { first[i] = k; continue }
            let dk = dir(k, i)
            // With the uncertainty rule only a coarse angle filters here (cost); the rule follows.
            let gate = cfg.triUncertaintyPx > 0 ? min(0.25 * minAngle, 0.5) : minAngle
            if simd_length(simd_cross(dir(f, i), dk)) * toDeg < gate { continue }
            for j in recent.filter({ $0 > f && index[$0][i] != nil }) + [f] {
                let dj = dir(j, i)
                if simd_length(simd_cross(dj, dk)) * toDeg < gate { continue }
                var frames = [j], d = [dj]
                let m = (j + k) / 2  // a third ray in between, if the track was seen there
                if j < m && m < k && posed[m] && index[m][i] != nil {
                    frames.append(m)
                    d.append(dir(m, i))
                }
                frames.append(k)
                d.append(dk)
                let pk = frames.map { p[$0] }
                guard let tri = triangulate(d, pk), tri.depths.min()! > 0 else { continue }
                if cfg.triUncertaintyPx > 0 && !certain(d, depths: tri.depths) { continue }
                if (0..<d.count).map({ angle(d[$0], tri.X - pk[$0]) }).max()! < thr {
                    X[i] = tri.X
                    born[i] = k
                    break
                }
            }
        }
    }

    /// Whether a point seen along `d` at `depths` is placed well enough (`triUncertaintyPx`):
    /// H = sum (I - d d^T) / (depth^2 sigma^2) is the information on its position; the worst
    /// direction's standard deviation is 1 / sqrt(smallest eigenvalue of H).
    private func certain(_ d: [V3], depths: [Double]) -> Bool {
        let sigma = cfg.triUncertaintyPx / input.focal
        var H = M3(0)
        for (dk, z) in zip(d, depths) { H += across(dk) * (1 / (z * z * sigma * sigma)) }
        let lambda = smallestEigenvalue(H)
        guard lambda > 0 else { return false }
        return 3 / lambda.squareRoot() < 0.85 * depths.min()!
    }

    private func addKeyframe(_ k: Int) {
        if metric { v[k] = carry(kfs[kfs.count - 1], k).v }
        kfs.append(k)
        if cfg.bundleAdjust && kfs.count >= 3 {
            let older = kfs.dropLast(min(cfg.window, kfs.count)).suffix(cfg.anchors).filter { posed[$0] }
            bundleAdjust(Array(kfs.suffix(cfg.window)), anchors: Array(older))
        }
    }

    /// Put the map in metres: scale, gravity and accelerometer bias from the frames so far
    /// (inertial alignment), velocities from the scaled positions.
    private func goMetric(_ k: Int) -> Bool {
        guard let accel = input.accel,
              let ir = inertialAlign(t: Array(input.t[0...k]), R: Array(R[0...k]), p: Array(p[0...k]),
                                     posed: Array(posed[0...k]), segment: Array(segment[0...k]),
                                     imuT: input.imuT, gyro: input.gyro, accel: accel, config: cfg.align) else { return false }
        let seg = segment[k]
        let t = input.t
        let recent = (0...k).filter { posed[$0] && segment[$0] == seg && t[$0] > t[k] - 1.0 }
        let s = median(recent.map { ir.scale[$0] }.filter { !$0.isNaN })
        guard s.isFinite, s > 0, ir.stencils[seg] >= 40, ir.gravityFreeNorm > 9.3, ir.gravityFreeNorm < 10.3 else {
            return false
        }
        // Frames of the bundle adjustment window keep their shape (one scale); older frames
        // take the aligned trajectory, joined at the oldest keyframe of the window.
        let j0 = kfs.suffix(cfg.window).first!
        let old0 = p[j0], new0 = ir.p[j0]
        for j in j0..<n { p[j] = new0 + s * (p[j] - old0) }
        for j in 0..<j0 { p[j] = ir.p[j] }
        for (i, x) in X { X[i] = new0 + s * (x - old0) }
        g = ir.gravity[k]
        let lim = cfg.accelBiasSigma
        ba = simd_clamp(ir.accelBias, V3(-lim, -lim, -lim), V3(lim, lim, lim))
        for j in 0...k {
            let a = max(0, j - 3), b = min(k, j + 3)
            v[j] = (p[b] - p[a]) / max(t[b] - t[a], 1e-3)
        }
        metric = true; metricFrom = k
        log.append(String(format: "frame %d (%.2f s): accelerometer switched on, %.4f m per unit, accelerometer bias %.2f %.2f %.2f",
                          k, t[k], s, ba.x, ba.y, ba.z))
        return true
    }

    // MARK: bundle adjustment

    private struct Window {
        public var p: [V3]
        public var R: [Rot]
        public var X: [V3]
        public var v: [V3]
        public var ba: V3
        public var g: V3   // raw; its direction times 9.81 is gravity
    }

    /// Refine the keyframes in the window and the points they see.
    ///
    /// Vision only: positions and orientations; the two oldest keyframes stay fixed (they
    /// set position and scale) and the gyro constrains the relative orientation of
    /// consecutive keyframes. In metres: only the oldest keyframe stays fixed, every
    /// keyframe has a velocity, and the accelerometer predicts position and velocity of
    /// each keyframe from the one before; gravity and accelerometer bias are estimated
    /// along. Solved by Levenberg-Marquardt with the points eliminated first (each point
    /// only meets the keyframes that see it), which leaves a system of under 100 unknowns.
    private func bundleAdjust(_ kf: [Int], anchors: [Int] = []) {
        let inertial = metric
        let nfix = inertial ? 1 : 2
        let nk = kf.count, nf = nk - nfix
        if nf <= 0 { return }
        // Observations of points seen from at least two keyframes of the window.
        var seen: [Int: Int] = [:]
        for j in kf { for i in input.ids[j] where X[i] != nil { seen[i, default: 0] += 1 } }
        let pid = seen.filter { $0.value >= 2 }.keys.sorted()
        if pid.count < 10 { return }
        let col = Dictionary(uniqueKeysWithValues: pid.enumerated().map { ($1, $0) })
        var oa: [Int] = [], oc: [Int] = [], uv: [SIMD2<Double>] = []
        for (a, j) in kf.enumerated() {
            for (r, i) in input.ids[j].enumerated() {
                guard let c = col[i] else { continue }
                let ray = input.rays[j][r]
                oa.append(a); oc.append(c); uv.append(SIMD2(ray.x / ray.z, ray.y / ray.z))
            }
        }
        // Keyframes that have left the window still see some of its points. Their poses
        // stay as they are; their observations keep those points, and with them the scale
        // of the map, from drifting with every new window.
        for (b, j) in anchors.enumerated() {
            for (r, i) in input.ids[j].enumerated() {
                guard let c = col[i] else { continue }
                let ray = input.rays[j][r]
                oa.append(nk + b); oc.append(c); uv.append(SIMD2(ray.x / ray.z, ray.y / ray.z))
            }
        }
        let nobs = oa.count, npts = pid.count
        var byPoint = [[Int]](repeating: [], count: npts)
        for o in 0..<nobs { byPoint[oc[o]].append(o) }
        let f = input.focal
        let t = input.t
        let relGyro = (0..<(nk - 1)).map { gyroRelative(kf[$0], kf[$0 + 1]) }
        let dts = (0..<(nk - 1)).map { t[kf[$0 + 1]] - t[kf[$0]] }
        let sig = dts.map { cfg.rotSigmaRad + cfg.rotSigmaRate * $0 }
        let pres = inertial ? (0..<(nk - 1)).map { pre(kf[$0], kf[$0 + 1]) } : []
        let v0 = kf.map { v[$0] }, ba0 = ba, g0 = g
        let sigP = dts.map { 0.5 * cfg.accelSigma * $0 * $0 + 1e-3 }
        let sigV = dts.map { cfg.accelSigma * $0 + 5e-3 }
        // After a stretch without a map the carried velocity is only a guess.
        let velSigma = kf[0] <= velUnsureUntil ? 0.5 : cfg.velPriorSigma
        let nc = 6 * nf + (inertial ? 3 * nk + 6 : 0)
        func pcol(_ a: Int) -> Int { 3 * (a - nfix) }
        func rcol(_ a: Int) -> Int { 3 * nf + 3 * (a - nfix) }
        let vcol = 6 * nf, bcol = 6 * nf + 3 * nk, gcol = 6 * nf + 3 * nk + 3

        func gravity(_ w: Window) -> V3 { w.g / simd_length(w.g) * 9.81 }

        /// The window after a step dc on the keyframe unknowns and dX on the points.
        func moved(_ w: Window, _ dc: [Double], _ dX: [V3]?) -> Window {
            var o = w
            for a in nfix..<nk {
                let pc = pcol(a), rc = rcol(a)
                o.p[a] += V3(dc[pc], dc[pc + 1], dc[pc + 2])
                o.R[a] = simd_normalize(o.R[a] * rotation(V3(dc[rc], dc[rc + 1], dc[rc + 2])))
            }
            if inertial {
                for a in 0..<nk { o.v[a] += V3(dc[vcol + 3 * a], dc[vcol + 3 * a + 1], dc[vcol + 3 * a + 2]) }
                o.ba += V3(dc[bcol], dc[bcol + 1], dc[bcol + 2])
                o.g += V3(dc[gcol], dc[gcol + 1], dc[gcol + 2])
            }
            if let dX = dX { for c in 0..<npts { o.X[c] += dX[c] } }
            return o
        }

        /// The residuals that do not involve points: gyro between keyframes, accelerometer
        /// between keyframes, and the priors.
        func keyframeResiduals(_ w: Window) -> [Double] {
            var out: [Double] = []
            out.reserveCapacity(3 * (nk - 1) + (inertial ? 6 * (nk - 1) + 12 : 0))
            func add(_ x: V3) { out.append(x.x); out.append(x.y); out.append(x.z) }
            for a in 0..<(nk - 1) {
                add(rotationVector(relGyro[a].inverse * (w.R[a].inverse * w.R[a + 1])) / sig[a])
            }
            if inertial {
                let gr = gravity(w)
                for a in 0..<(nk - 1) {
                    let q = pres[a]
                    let rp = w.p[a + 1] - w.p[a] - w.v[a] * q.dt - 0.5 * gr * (q.dt * q.dt) - w.R[a].act(q.alpha - q.A * w.ba)
                    let rv = w.v[a + 1] - w.v[a] - gr * q.dt - w.R[a].act(q.beta - q.B * w.ba)
                    add(rp / sigP[a]); add(rv / sigV[a])
                }
                add((w.v[0] - v0[0]) / velSigma)
                add((w.ba - ba0) / cfg.accelBiasStepSigma)
                add(w.ba / cfg.accelBiasSigma)
                add((w.g - g0) / cfg.gravityStepSigma)
            }
            return out
        }

        /// Image residual of one observation [px] and the point in the camera frame.
        func project(_ w: Window, _ o: Int) -> (r: SIMD2<Double>, pc: V3) {
            let a = oa[o]
            let pc = w.R[a].inverse.act(w.X[oc[o]] - w.p[a])
            if pc.z <= 0 { return (SIMD2(50, 50), pc) }
            let z = max(pc.z, 1e-6)
            return ((SIMD2(pc.x / z, pc.y / z) - uv[o]) * f, pc)
        }

        // Residuals beyond one pixel count linearly (Huber), on the image residuals only:
        // an accelerometer term must never be set aside as an outlier.
        func cost(_ w: Window) -> Double {
            var c = 0.0
            for o in 0..<nobs {
                let r = project(w, o).r
                for e in [abs(r.x), abs(r.y)] { c += e <= 1 ? e * e : 2 * e - 1 }
            }
            for e in keyframeResiduals(w) { c += e * e }
            return c
        }

        var w = Window(p: (kf + anchors).map { p[$0] }, R: (kf + anchors).map { R[$0] }, X: pid.map { X[$0]! }, v: v0, ba: ba0, g: g0)
        var current = cost(w)
        var lambda = 1e-3
        var evaluations = 1
        let maxEvaluations = cfg.baEvaluations
        while evaluations < maxEvaluations {
            // Normal equations. Keyframe part: Hcc, bc. Per point: Hpp, bp. Per observation:
            // the 6x3 block that couples its keyframe (position, orientation) to its point.
            var Hcc = [Double](repeating: 0, count: nc * nc)
            var bc = [Double](repeating: 0, count: nc)
            var Hpp = [M3](repeating: M3(0), count: npts)
            var bp = [V3](repeating: V3(0, 0, 0), count: npts)
            var Wcp = [[V3]](repeating: [], count: nobs)  // 6 rows of 3
            for o in 0..<nobs {
                let a = oa[o], c = oc[o]
                let (r, pc) = project(w, o)
                if pc.z <= 0 { continue }  // constant residual: no direction to improve it
                let z = max(pc.z, 1e-6)
                let Rt = M3(w.R[a].inverse)
                let ju = [V3(f / z, 0, -f * pc.x / (z * z)), V3(0, f / z, -f * pc.y / (z * z))]
                var rows = [V3](repeating: V3(0, 0, 0), count: 6)
                for e in 0..<2 {
                    let res = r[e]
                    let wt = abs(res) <= 1 ? 1.0 : 1.0 / abs(res)
                    let jx = Rt.transpose * ju[e]          // d residual / d point
                    Hpp[c] += outer(jx, jx) * wt
                    bp[c] += jx * (wt * res)
                    if a >= nfix && a < nk {
                        let jp = -jx                        // d / d position
                        let jr = simd_cross(ju[e], pc)      // d / d orientation (R <- R exp(w))
                        let jc = [jp.x, jp.y, jp.z, jr.x, jr.y, jr.z]
                        let cols = [pcol(a), pcol(a) + 1, pcol(a) + 2, rcol(a), rcol(a) + 1, rcol(a) + 2]
                        for i in 0..<6 {
                            bc[cols[i]] += wt * jc[i] * res
                            rows[i] += jx * (wt * jc[i])
                            for j in 0..<6 { Hcc[cols[i] * nc + cols[j]] += wt * jc[i] * jc[j] }
                        }
                    }
                }
                if a >= nfix && a < nk { Wcp[o] = rows }
            }
            let r0 = keyframeResiduals(w)
            let mk = r0.count
            var Jk = [Double](repeating: 0, count: mk * nc)
            let h = 1e-6
            for j in 0..<nc {
                var dc = [Double](repeating: 0, count: nc)
                dc[j] = h
                let rj = keyframeResiduals(moved(w, dc, nil))
                for i in 0..<mk { Jk[i * nc + j] = (rj[i] - r0[i]) / h }
            }
            Jk.withUnsafeBufferPointer { jp in
                for i in 0..<mk {
                    let row = jp.baseAddress! + i * nc
                    for a in 0..<nc where row[a] != 0 {
                        bc[a] += row[a] * r0[i]
                        for b in 0..<nc { Hcc[a * nc + b] += row[a] * row[b] }
                    }
                }
            }
            var accepted = false
            var tries = 0
            while tries < 6 && evaluations < maxEvaluations {
                tries += 1
                // Eliminate the points (Schur complement), solve for the keyframes, then
                // for each point given the keyframes.
                var S = Hcc
                var rhs = bc.map { -$0 }
                for a in 0..<nc { S[a * nc + a] += lambda * max(Hcc[a * nc + a], 1e-9) }
                var inv = [M3](repeating: M3(0), count: npts)
                for c in 0..<npts {
                    var H = Hpp[c]
                    for d in 0..<3 { H[d, d] += lambda * max(H[d, d], 1e-9) + 1e-12 }
                    inv[c] = H.inverse
                    let obs = byPoint[c].filter { !Wcp[$0].isEmpty }
                    for o1 in obs {
                        let a1 = oa[o1]
                        let c1 = [pcol(a1), pcol(a1) + 1, pcol(a1) + 2, rcol(a1), rcol(a1) + 1, rcol(a1) + 2]
                        let WI = Wcp[o1].map { inv[c].transpose * $0 }   // rows of W Hpp^-1
                        for i in 0..<6 { rhs[c1[i]] += simd_dot(WI[i], bp[c]) }
                        for o2 in obs {
                            let a2 = oa[o2]
                            let c2 = [pcol(a2), pcol(a2) + 1, pcol(a2) + 2, rcol(a2), rcol(a2) + 1, rcol(a2) + 2]
                            for i in 0..<6 { for j in 0..<6 { S[c1[i] * nc + c2[j]] -= simd_dot(WI[i], Wcp[o2][j]) } }
                        }
                    }
                }
                guard let dc = choleskySolve(S, rhs) else { lambda *= 10; continue }
                var dX = [V3](repeating: V3(0, 0, 0), count: npts)
                for c in 0..<npts {
                    var y = -bp[c]
                    for o in byPoint[c] where !Wcp[o].isEmpty {
                        let a = oa[o]
                        let cols = [pcol(a), pcol(a) + 1, pcol(a) + 2, rcol(a), rcol(a) + 1, rcol(a) + 2]
                        for i in 0..<6 { y -= Wcp[o][i] * dc[cols[i]] }
                    }
                    dX[c] = inv[c] * y
                }
                let trial = moved(w, dc, dX)
                let ct = cost(trial)
                evaluations += 1
                if ct.isFinite && ct < current {
                    let small = current - ct <= 1e-8 * current
                    w = trial; current = ct
                    lambda = max(lambda / 3, 1e-9)
                    accepted = true
                    if small { evaluations = maxEvaluations }
                    break
                }
                lambda *= 4
            }
            if !accepted { break }
        }
        let last = kf[nk - 1]
        for a in nfix..<nk { p[kf[a]] = w.p[a]; R[kf[a]] = w.R[a] }
        if inertial {
            for a in 0..<nk { v[kf[a]] = w.v[a] }
            ba = w.ba
            g = gravity(w)
        }
        // Points: keep those that still project well and lie in front.
        var bad = [Bool](repeating: false, count: npts)
        for o in 0..<nobs {
            let pc = w.R[oa[o]].inverse.act(w.X[oc[o]] - w.p[oa[o]])
            let z = max(pc.z, 1e-6)
            let err = simd_length(SIMD2(pc.x / z, pc.y / z) - uv[o]) * f
            if err > 2 * cfg.reprojPx || pc.z <= 0 { bad[oc[o]] = true }
        }
        for (c, i) in pid.enumerated() {
            if bad[c] { X[i] = nil } else { X[i] = w.X[c] }
        }
        // Later frames take their orientation from the corrected last keyframe.
        for j in (last + 1)..<max(last + 1, n) { propagate(j - 1, j) }
    }
}
