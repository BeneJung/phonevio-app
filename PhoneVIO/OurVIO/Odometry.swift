//
//  Odometry.swift
//  Our VIO
//
//  Monocular odometry that takes the rotation from the gyro: the port of
//  phonevio/vio/vo.py (see there and docs/OWN_VIO.md for the reasoning and measurements).
//
//  With the rotation known, what is left is linear: a point X seen from position p along
//  the world direction d satisfies d x (X - p) = 0. So the translation direction between
//  two views needs 2 points, a camera position needs 2 mapped points, and a point is
//  triangulated by one 3x3 solve. The steps: initialise a map from two views, locate each
//  frame against the map (correcting the gyro's orientation a little, which also tracks the
//  gyro's bias), add points as soon as their rays open an angle, and drop points that no
//  longer fit the keyframes of the window. The result is up to scale; metres and gravity come
//  from the accelerometer afterwards (InertialAlign.swift, WholeFit.swift).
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
    // Keyframes whose points are checked when a keyframe is added: a point seen by two of them
    // that misses one by more than 2 `reprojPx` is dropped. A bundle adjustment that moves the
    // keyframes measured worse (five seeds, eight recordings, metres from the alignment
    // afterwards: 4.8 cm with this check only, 6.0 cm with one Levenberg-Marquardt step, 6.4 cm
    // run to convergence, 5.3 cm with no check at all; docs/OWN_VIO.md, "The odometry on the
    // phone"). The Python odometry's bundle adjustment turned out to act the same way.
    public var window = 8
    public var ransacIterations = 40
    public var biasSigma = 0.01           // rad/s, gyro bias left in the data
    public var biasGain = 0.02            // share of one frame's correction that enters the estimate
    // What was seen in a frame is given up this long after it: a recording of ten minutes
    // would otherwise hold some hundred megabytes of it. Points not placed in 3D by then
    // start again from the current frame.
    public var keepSeconds = 30.0
    public var seed: UInt64 = 0
    // Points counted per part of the image when a position is chosen (see `locate`); 0: all.
    // 2 per part of 0.2 focal lengths since 1 Dec 2026: on a wall with a regular grid of dots the
    // points of one region drifted together and outvoted the rest (advio-15 at every second
    // frame: 33.5 cm, with this 9.9; at all frames 4.5 to 4.3 cm on the eight recordings).
    // With 3 the eight are at 4.2 cm, but one seed in five still failed on that wall.
    public var perCell = 2
    public var cellSize = 0.2             // of the focal length
    // Triangulation angle while the map runs empty: in a frame with fewer than `lowAngleBelow`
    // points fitting its position, new points are placed from `lowAngleDeg` instead of
    // `triParallaxDeg`. 0: off.
    // 40 since 21 Dec 2026, measured together with `LiveTrackerConfig.recoverBelow` (three seeds):
    // live, over eight phone recordings, 4.3 to 2.0 losses of the map per run. After the pass, both
    // against neither: 7.3 to 2.3 breaks per run on the phone recordings; against ground truth see
    // `holdDeg`. Against ARKit 74f9907916 had gone from 11.9 to 19.1 cm (one seed, 17 Dec 2026);
    // not measured again. `minPoseInliers` 8 on top: none fewer on the phone; left at 12.
    public var lowAngleBelow = 40
    public var lowAngleDeg = 1.0
    // Turning on the spot: the map's points leave the picture and no new ones can be placed, but
    // the pictures still say that the phone does not move. Where a frame cannot be located and the
    // tracks shared with the last located one moved by less than this (median, the gyro's rotation
    // taken out), the position is held and the map kept. 0: off. The value is `initParallaxDeg`:
    // from there on a new map can be started. On since 21 Dec 2026, three seeds: on 360535cea7 (fast
    // turns within 25 cm) 16 s without a map to none, and the path after the pass 65 to 2 cm from
    // ARKit. Against ground truth, with the two settings above and without all three: TUM-VI
    // room2-6 2.64 to 2.54 cm, five EuRoC flights 5.23 to 5.06 cm. Not measured in dim light,
    // where an earlier version of this had cost accuracy (docs/OWN_VIO.md).
    public var holdDeg = 1.5
    public var holdMinTracks = 20
    // Depth for new points from the mesh between the mapped points (MeshDepth.swift): in a located
    // frame, a track without a point gets a provisional one where its ray meets the triangle of
    // mapped points it falls in. `grow` still triangulates it and replaces the guess once its rays
    // open `triParallaxDeg`; `prune` checks it as any other point. 0: off, 1: on.
    // `meshSeedBelow` > 0: only in frames with fewer fitting points than that. `meshLocate` 1:
    // provisional points count in `locate` as any other; 0: left out until confirmed.
    public var meshSeed = 0
    public var meshSeedBelow = 0
    public var meshLocate = 1
    // Tuned for accuracy over coverage on the held-out test of the eight phone recordings (hide 15 %
    // of the mapped points seen in a frame, fill their depth from the mesh of the rest; 21 Dec
    // 2026): median 3.1 %, 90th percentile 10.4 %, 72 % of them in a kept triangle, against 3.3,
    // 11.1 and 75 % with the result page's 0.3 / 1.6 / 8.
    public var meshKnobs = MeshKnobs(longestEdge: 0.4, depthJump: 1.4, narrowestDeg: 4)
    // At each keyframe, a mapped point seen there whose depth misses the plane of its neighbours in
    // the mesh (MeshDepth.rings) by more than this share is dropped, as `prune` drops a point that
    // misses a keyframe. 0: off.
    public var meshPrune = 0.0
    // Culling points (Mur-Artal et al. 2015, VI-B): a point that fits the located position in
    // under `cullBelow` of the frames it is tracked in, once tracked in `cullAfter` of them, is
    // dropped. 0: off.
    public var cullBelow = 0.0
    public var cullAfter = 5
    public var meshChain = 0              // 1: points placed from the mesh may carry the mesh too (when few are triangulated)
    // The fit to the accelerometer (InertialAlign.swift), wherever this odometry's result is put
    // in metres: live, and after a pass.
    public var align = InertialAlignConfig()

    public init() {}
}

/// What the odometry has been given so far: tracks as unit rays per frame.
public struct OdometryInput {
    public var t: [Double] = []          // frame times [s]
    public var ids: [[Int]] = []         // per frame: the tracks seen
    public var rays: [[V3]] = []         // per frame: their unit rays in the camera frame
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
    public var log: [String]
    public var fitting: [Int] = []       // points that fitted the position of each frame
    public var held: [HeldPair] = []     // where the position was held (`OdometryConfig.holdDeg`)
}

/// Two frames between which the phone hardly moved: by about `reach` at most (odometry units),
/// the parallax between them times the distance of the map's points.
public struct HeldPair {
    public var a: Int, b: Int
    public var reach: Double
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
    private var index: [[Int: Int]] = []   // per frame: track id -> position in ids/rays
    private var gyro = GyroRotation(t: [], rate: [])
    private var Rg: [Rot] = []             // gyro orientation at every frame

    public private(set) var R: [Rot] = []
    public private(set) var p: [V3] = []
    public private(set) var posed: [Bool] = []
    public private(set) var segment: [Int] = []
    public private(set) var fitting: [Int] = []   // points that fitted the position of each frame (0 where none was found)
    private var X: [Int: V3] = [:]
    private var born: [Int: Int] = [:]  // frame at which a point was placed in 3D
    public private(set) var kfs: [Int] = []
    private var first: [Int: Int] = [:]
    private var bias = V3(0, 0, 0)    // gyro bias still left in the data, camera frame [rad/s]
    public private(set) var log: [String] = []
    // State of the main loop.
    private var located = 0.0   // time with a position from the map, all segments together
    private var seg = -1
    private var anchor = 0      // frame a new map would start from
    private var mapStart = 0    // frame the current map was started from
    private var mapped = false
    private var speed = 0.0
    private var holdFrom: Int?  // frame the tracks are compared with while the position is held
    private var holdDepth = 0.0 // distance of the map's points when it began
    private var held: [HeldPair] = []
    public private(set) var heldFrames = 0
    private var released = 0    // frames before this one have given up what was seen in them
    public private(set) var lowAngleFrames = 0   // frames in which points were placed from `lowAngleDeg`
    /// Tracking against the local map (LocalMapSearch.swift; nil: off): after a frame was
    /// located from its tracks, or failed to be, more sightings of map points in it, which
    /// then go into its position. `onKeyframe`: a frame became a keyframe.
    public var search: ((_ k: Int, _ located: Bool) -> (ids: [Int], rays: [V3]))?
    public var onKeyframe: ((_ k: Int) -> Void)?
    /// After a loss of the map, `search` is tried for this long (s) to find the lost map again
    /// before a new one is started (`isRecovering` while it runs). 0: off.
    public var recoverSeconds = 0.0
    public private(set) var isRecovering = false
    public private(set) var recovered = 0
    public var recoverMinInliers = 0            // while recovering, fewer inliers will do (0: `minPoseInliers`)
    /// Relocalisation (PlaceVocabulary.swift, LocalMapSearch.relocate): after a loss of the map,
    /// for `relocSeconds`, the frame is matched against the lost map's keyframes found by their
    /// words, and located from those matches. `relocHoldSeconds`: no new map is started for this
    /// long after a loss, while relocalisation is tried. nil / 0: off.
    public var relocate: ((_ k: Int) -> (ids: [Int], rays: [V3]))?
    public var relocSeconds = 0.0, relocHoldSeconds = 0.0
    public private(set) var relocTried = 0, relocated = 0
    public private(set) var recoverTried = 0    // frames in which the lost map was looked for
    public private(set) var rescued = 0         // frames located only with the points `search` found
    private var lostAt = -Double.infinity
    // Points placed from the mesh and not yet triangulated (`meshSeed`), and counts of them.
    private var provisional = Set<Int>()
    private var cullCount: [Int: (tracked: Int, fitting: Int)] = [:]
    public private(set) var culled = 0
    public private(set) var meshSeeded = 0, meshConfirmed = 0, meshDropped = 0, meshPruned = 0
    private var extent = (lo: SIMD2<Double>(repeating: .infinity), hi: SIMD2<Double>(repeating: -.infinity))
    /// Joining the current map to the one before it (LocalMapSearch, `join`): the new map's
    /// points and positions taken into the old map's frame, X_old = scale * X_new + shift (the
    /// gyro gives both maps the same orientation), and the two go on as one. Set by the search
    /// at a keyframe, applied at the start of the next frame.
    public var joinRequest: (segment: Int, scale: Double, shift: V3)?
    public private(set) var joined = 0
    private var segmentStarts: [Int] = []

    /// Frames arrive one at a time (`addGyro`, then `add`).
    public init(config: OdometryConfig = OdometryConfig(), focal: Double) {
        input = OdometryInput()
        input.focal = focal
        cfg = config
        rng = SeededGenerator(seed: config.seed)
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
    public var map: [(X: V3, born: Int)] { X.filter { !provisional.contains($0.key) }.map { ($0.value, born[$0.key] ?? 0) } }
    /// The same in the order of the tracks' ids, with the ids.
    public var mapIDs: [Int] { X.keys.filter { !provisional.contains($0) }.sorted() }
    /// Whether the track with this id has a place in the map.
    public func hasPoint(_ id: Int) -> Bool { X[id] != nil && !provisional.contains(id) }
    public func mapPoints(_ ids: [Int]) -> [(X: V3, born: Int)] { ids.map { (X[$0]!, born[$0] ?? 0) } }

    /// Frames given up at the front so far (`dropFrames`).
    public private(set) var dropped = 0

    /// Gives up the first `m` frames, with the points placed in them, so that frame m
    /// becomes frame 0: for an odometry that runs for a long time before what it gives is
    /// kept (the warm-up before a recording). Only frames before `neededFrom`.
    public func dropFrames(_ m: Int) {
        guard m > 0, m <= neededFrom, m < n - 1 else { return }
        input.t.removeFirst(m); input.ids.removeFirst(m); input.rays.removeFirst(m)
        index.removeFirst(m); Rg.removeFirst(m)
        R.removeFirst(m); p.removeFirst(m)
        posed.removeFirst(m); segment.removeFirst(m)
        fitting.removeFirst(min(m, fitting.count))
        // The points of the current map were placed from its first frame on, which is kept;
        // older ones belong to maps that were lost.
        X = X.filter { (born[$0.key] ?? 0) >= m }
        provisional = provisional.filter { X[$0] != nil }
        born = born.filter { $0.value >= m }.mapValues { $0 - m }
        kfs = kfs.filter { $0 >= m }.map { $0 - m }
        first = first.filter { $0.value >= m }.mapValues { $0 - m }
        anchor -= m
        holdFrom = holdFrom.map { max($0 - m, 0) }
        held = held.filter { $0.a >= m }.map { HeldPair(a: $0.a - m, b: $0.b - m, reach: $0.reach) }
        mapStart = max(mapStart - m, 0)
        segmentStarts = segmentStarts.map { max($0 - m, 0) }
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

    /// Rotation from frame a to b measured by the gyro, less the estimated bias.
    private func gyroRelative(_ a: Int, _ b: Int) -> Rot {
        let dt = input.t[b] - input.t[a]
        return Rg[a].inverse * Rg[b] * rotation(-bias * dt)
    }

    private func propagate(_ a: Int, _ b: Int) { R[b] = simd_normalize(R[a] * gyroRelative(a, b)) }

    // MARK: main loop

    /// The trajectory and map so far.
    public func result() -> OdometryResult {
        // Points in the order of their ids, so that the output does not depend on the
        // order of a dictionary.
        let ids = X.keys.filter { !provisional.contains($0) }.sorted()
        return OdometryResult(t: input.t, R: R, p: p, posed: posed, segment: segment, keyframes: kfs, pointIDs: ids,
                              points: ids.map { X[$0]! }, log: log,
                              fitting: (0..<input.t.count).map { $0 < fitting.count ? fitting[$0] : 0 }, held: held)
    }

    /// Frame k, with all frames before it done.
    private func step(_ k: Int) {
        let thr = cfg.reprojPx / input.focal
        let t = input.t
        if let j = joinRequest {
            joinRequest = nil
            if mapped && j.segment == seg && seg >= 1 && seg - 1 < segmentStarts.count { joinPrevious(scale: j.scale, shift: j.shift) }
        }
        propagate(k - 1, k)
        if mapped {
            let found = search != nil ? localiseWithSearch(k, thr) : localise(k, thr)
            if found {
                holdFrom = nil
                posed[k] = true; segment[k] = seg
                located += t[k] - t[k - 1]
                grow(k, thr)
                if cfg.meshSeed > 0 { seedFromMesh(k) }
                if isKeyframe(k) { addKeyframe(k) }
                return
            }
            // No position from the map: keep the orientation from the gyro, hold the position, and
            // remember the speed so far to guess the size of the next map.
            p[k] = p[k - 1]
            if holdFrom == nil {
                let recent = (max(0, k - 30)..<k).filter { posed[$0] }
                if recent.count >= 2 {
                    let dt = t[recent[recent.count - 1]] - t[recent[0]]
                    var path = 0.0
                    for i in 1..<recent.count { path += simd_length(p[recent[i]] - p[recent[i - 1]]) }
                    if dt > 0 { speed = path / dt }
                }
            }
            if cfg.holdDeg > 0, hold(k) {
                posed[k] = true; segment[k] = seg
                return
            }
            log.append(String(format: "frame %d (%.2f s): map lost, coasting", k, t[k]))
            do {   // why: tracks left, of them on map points, the frame before, and the turn rate
                let onMap = input.ids[k].filter { X[$0] != nil }.count
                let before = input.ids[k - 1].filter { X[$0] != nil }.count
                let g = gyroRelative(k - 1, k), dt = max(t[k] - t[k - 1], 1e-6)
                let deg = 2 * acos(min(1, abs(Double(g.real)))) * 180 / .pi / dt
                log.append(String(format: "loss at frame %d: %d tracks, %d on map points (%d the frame before), turning %.0f deg/s",
                                  k, input.ids[k].count, onMap, before, deg))
            }
            mapped = false; anchor = holdFrom ?? k   // the parallax since then already counts for the next map
            lostAt = t[k]
            holdFrom = nil
            return
        }
        p[k] = p[k - 1]
        // The lost map found again in this frame by its points' descriptors (LocalMapSearch.swift).
        if recoverSeconds > 0, search != nil, seg >= 0, t[k] - lostAt <= recoverSeconds {
            mapped = true; isRecovering = true; recoverTried += 1
            let found = localiseWithSearch(k, thr)
            isRecovering = false
            if found {
                posed[k] = true; segment[k] = seg
                recovered += 1
                log.append(String(format: "frame %d (%.2f s): map segment %d found again after %.2f s", k, t[k], seg, t[k] - lostAt))
                lostAt = -Double.infinity
                grow(k, thr)
                if isKeyframe(k) { addKeyframe(k) }
                return
            }
            mapped = false
            p[k] = p[k - 1]
        }
        // The lost map found again by the keyframes that look alike (PlaceVocabulary.swift).
        if let relocate = relocate, seg >= 0, t[k] - lostAt <= relocSeconds {
            relocTried += 1
            mapped = true; isRecovering = true
            let hits = relocate(k)
            let before = input.ids[k].count
            for (id, ray) in zip(hits.ids, hits.rays) where index[k][id] == nil {
                index[k][id] = input.ids[k].count
                input.ids[k].append(id); input.rays[k].append(ray)
            }
            let found = input.ids[k].count > before && (search != nil ? localiseWithSearch(k, thr) : localise(k, thr))
            isRecovering = false
            if relocTried <= 40 && !hits.ids.isEmpty {
                log.append(String(format: "frame %d: relocalisation with %d matches, %d sightings with a point in all, %@", k, hits.ids.count,
                                  input.ids[k].filter { X[$0] != nil }.count, found ? "located" : "not located"))
            }
            if found {
                posed[k] = true; segment[k] = seg
                relocated += 1
                log.append(String(format: "frame %d (%.2f s): map segment %d relocalised after %.2f s", k, t[k], seg, t[k] - lostAt))
                lostAt = -Double.infinity
                grow(k, thr)
                if isKeyframe(k) { addKeyframe(k) }
                return
            }
            for id in input.ids[k][before...] { index[k][id] = nil }
            input.ids[k].removeLast(input.ids[k].count - before); input.rays[k].removeLast(input.rays[k].count - before)
            mapped = false
            p[k] = p[k - 1]
        }
        if relocHoldSeconds > 0, seg >= 0, t[k] - lostAt < relocHoldSeconds { return }
        // The anchor must still share enough tracks with the current frame.
        while anchor < k - 1 && common(anchor, k).count < cfg.initMinTracks { anchor += 1 }
        let base = seg < 0 ? 1.0 : max(speed * (t[k] - t[anchor]), 1e-3)
        if let count = initialise(anchor, k, thr, base) {
            seg += 1
            mapped = true
            mapStart = anchor
            while segmentStarts.count <= seg { segmentStarts.append(anchor) }
            located += t[k] - t[anchor]
            for j in anchor...k { segment[j] = seg }
            log.append(String(format: "frame %d (%.2f s): map segment %d started from frame %d with %d points",
                              k, t[k], seg, anchor, count))
        }
    }

    /// Whether the pictures say that the phone has not moved since the last located frame, or since
    /// a later one where too few tracks reach back to it (`OdometryConfig.holdDeg`).
    private func hold(_ k: Int) -> Bool {
        if holdFrom == nil {
            holdFrom = k - 1
            holdDepth = median(input.ids[k - 1].compactMap { X[$0].map { simd_length($0 - p[k - 1]) } })
        }
        if common(holdFrom!, k).count < cfg.holdMinTracks { holdFrom = k - 1 }
        let a = holdFrom!, ids = common(a, k)
        guard ids.count >= cfg.holdMinTracks else { return false }
        let moved = median(zip(dirs(a, ids), dirs(k, ids)).map { asin(min(simd_length(simd_cross($0, $1)), 1)) })
        guard moved * 180 / .pi < cfg.holdDeg else { return false }
        held.append(HeldPair(a: a, b: k, reach: moved * holdDepth))
        heldFrames += 1
        return true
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
        let pa = p[a], pb = pa + baseline * t
        var new: [Int: V3] = [:]
        for i in 0..<ids.count where inl[i] {
            guard let tri = triangulate([d1[i], d2[i]], [pa, pb]), tri.depths.min()! > 0 else { continue }
            if max(angle(d1[i], tri.X - pa), angle(d2[i], tri.X - pb)) < thr { new[ids[i]] = tri.X }
        }
        if Double(new.count) < Double(cfg.initMinTracks) * 0.5 { return nil }
        for (i, x) in new { X[i] = x; born[i] = b }
        p[b] = pb
        posed[a] = true; posed[b] = true
        if kfs.isEmpty || kfs[kfs.count - 1] != a { kfs.append(a); onKeyframe?(a) }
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
        onKeyframe?(b)
        return new.count
    }

    /// A point in 3D, of any map still kept, or nil.
    public func anyPoint(_ id: Int) -> V3? { X[id] }

    private func joinPrevious(scale s: Double, shift t: V3) {
        let from = mapStart
        for j in from..<n { p[j] = s * p[j] + t; if segment[j] == seg { segment[j] = seg - 1 } }
        for (id, x) in X where (born[id] ?? 0) >= from { X[id] = s * x + t }
        speed *= s; holdDepth *= s
        log.append(String(format: "frame %d (%.2f s): map segment %d joined to segment %d (scale %.3f)", n - 1, input.t[n - 1], seg, seg - 1, s))
        seg -= 1
        mapStart = segmentStarts[seg]
        segmentStarts.removeLast(segmentStarts.count - seg - 1)
        joined += 1
    }

    /// A point of the current map (placed since the map began), or nil.
    public func currentPoint(_ id: Int) -> V3? {
        guard mapped, let x = X[id], (born[id] ?? 0) >= mapStart else { return nil }
        return x
    }
    public var currentSegment: Int { seg }

    /// `localise` with the sightings `search` finds: the frame is located again from where
    /// it started, with them added (they are taken out again if that fails).
    private func localiseWithSearch(_ k: Int, _ thr: Double) -> Bool {
        let R0 = R[k], p0 = p[k], bias0 = bias, fit0 = k < fitting.count ? fitting[k] : 0
        let first = localise(k, thr)
        guard let found = search?(k, first), !found.ids.isEmpty else { return first }
        let R1 = R[k], p1 = p[k], bias1 = bias, fit1 = k < fitting.count ? fitting[k] : 0
        let before = input.ids[k].count
        for (id, ray) in zip(found.ids, found.rays) where index[k][id] == nil {
            index[k][id] = input.ids[k].count
            input.ids[k].append(id); input.rays[k].append(ray)
        }
        R[k] = R0; p[k] = p0; bias = bias0
        if k < fitting.count { fitting[k] = fit0 }
        if localise(k, thr) { if !first { rescued += 1 }; return true }
        for id in input.ids[k][before...] { index[k][id] = nil }
        input.ids[k].removeLast(input.ids[k].count - before); input.rays[k].removeLast(input.rays[k].count - before)
        R[k] = R1; p[k] = p1; bias = bias1
        if k < fitting.count { fitting[k] = fit1 }
        return first
    }

    private func localise(_ k: Int, _ thr: Double) -> Bool {
        let ids = input.ids[k].filter { X[$0] != nil && (cfg.meshLocate > 0 || !provisional.contains($0)) }
        let least = isRecovering && recoverMinInliers > 0 ? recoverMinInliers : cfg.minPoseInliers
        if ids.count < least { return false }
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
        guard var pk = pOpt, inl.filter({ $0 }).count >= least else { return false }
        while fitting.count <= k { fitting.append(0) }
        fitting[k] = inl.filter({ $0 }).count
        let dt = max(input.t[k] - input.t[k - 1], 1e-3)
        let sel = (0..<ids.count).filter { inl[$0] }
        let (w, pr) = refinePose(rays: sel.map { input.rays[k][index[k][ids[$0]]!] }, X: sel.map { Xs[$0] }, R0: R[k],
                                 p0: pk, sigmaRot: cfg.biasSigma * dt + 1e-4, sigmaRay: 1.0 / input.focal)
        pk = pr
        R[k] = simd_normalize(R[k] * rotation(w))
        bias -= cfg.biasGain * w / dt
        p[k] = pk
        if cfg.cullBelow > 0 {
            for (j, i) in ids.enumerated() {
                var c = cullCount[i] ?? (0, 0)
                c.tracked += 1; if inl[j] { c.fitting += 1 }
                if c.tracked >= cfg.cullAfter && Double(c.fitting) < cfg.cullBelow * Double(c.tracked) {
                    X[i] = nil; provisional.remove(i); cullCount[i] = nil; culled += 1
                } else { cullCount[i] = c }
            }
        }
        return true
    }

    private func isKeyframe(_ k: Int) -> Bool {
        let last = kfs[kfs.count - 1]
        if k - last >= cfg.kfMaxGap { return true }
        let ids = common(last, k).filter { X[$0] != nil && !provisional.contains($0) }
        let mappedInLast = input.ids[last].filter { X[$0] != nil && !provisional.contains($0) }.count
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
        let ids = input.ids[k].filter { X[$0] == nil || provisional.contains($0) }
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
            if simd_length(simd_cross(dir(f, i), dk)) * toDeg < minAngle { continue }
            for j in recent.filter({ $0 > f && index[$0][i] != nil }) + [f] {
                let dj = dir(j, i)
                if simd_length(simd_cross(dj, dk)) * toDeg < minAngle { continue }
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
                if (0..<d.count).map({ angle(d[$0], tri.X - pk[$0]) }).max()! < thr {
                    X[i] = tri.X
                    born[i] = k
                    if provisional.remove(i) != nil { meshConfirmed += 1 }
                    break
                }
            }
        }
    }

    private func addKeyframe(_ k: Int) {
        kfs.append(k)
        onKeyframe?(k)
        if kfs.count >= 3 { prune(Array(kfs.suffix(cfg.window))) }
        if cfg.meshPrune > 0 { pruneByMesh(k) }
    }

    /// Drops the points seen in keyframe k that lie far off the surface of their neighbours
    /// (`meshPrune`).
    private func pruneByMesh(_ k: Int) {
        guard extentSide(k) > 0 else { return }
        let back = R[k].inverse
        var at: [SIMD2<Double>] = [], cam: [V3] = [], who: [Int] = []
        for (j, i) in input.ids[k].enumerated() {
            guard let x = X[i], !provisional.contains(i) else { continue }
            let r = input.rays[k][j], c = back.act(x - p[k])
            guard r.z > 0, c.z > 1e-9 else { continue }
            at.append(SIMD2(r.x / r.z, r.y / r.z)); cam.append(c); who.append(i)
        }
        for (m, ring) in MeshDepth.rings(at, camera: cam, side: extentSide(k), knobs: cfg.meshKnobs).enumerated() {
            guard let r = ring, abs(r.predicted - cam[m].z) / cam[m].z > cfg.meshPrune else { continue }
            X[who[m]] = nil
            meshPruned += 1
        }
    }

    /// The picture's shorter side in focal lengths, from the spread of the rays seen so far (frame k included).
    private func extentSide(_ k: Int) -> Double {
        for r in input.rays[k] where r.z > 0 {
            let q = SIMD2(r.x / r.z, r.y / r.z)
            extent.lo = simd_min(extent.lo, q); extent.hi = simd_max(extent.hi, q)
        }
        return min(extent.hi.x - extent.lo.x, extent.hi.y - extent.lo.y)
    }

    /// Drops the points seen by at least two keyframes of the window `kf` that miss one of
    /// them by more than 2 `reprojPx` or lie behind it (see `OdometryConfig.window`). Nothing
    /// else moves. Only once ten or more such points are seen.
    private func prune(_ kf: [Int]) {
        var seen: [Int: Int] = [:]
        for j in kf { for i in input.ids[j] where X[i] != nil { seen[i, default: 0] += 1 } }
        let checked = seen.filter { $0.value >= 2 }
        if checked.count < 10 { return }
        var bad = Set<Int>()
        for j in kf {
            let toCamera = R[j].inverse
            for (r, i) in input.ids[j].enumerated() where checked[i] != nil {
                let ray = input.rays[j][r]
                let pc = toCamera.act(X[i]! - p[j])
                let z = max(pc.z, 1e-6)
                let err = simd_length(SIMD2(pc.x / z, pc.y / z) - SIMD2(ray.x / ray.z, ray.y / ray.z)) * input.focal
                if err > 2 * cfg.reprojPx || pc.z <= 0 { bad.insert(i) }
            }
        }
        for i in bad {
            X[i] = nil
            if provisional.remove(i) != nil { meshDropped += 1 }
        }
    }

    /// Provisional points from the mesh between the mapped points seen in frame k (`meshSeed`):
    /// a track seen here without a point gets one where its ray meets the plane of the kept
    /// triangle it falls in (MeshDepth.swift). The picture's shorter side, which the longest
    /// edge is measured against, is taken from the spread of the rays seen so far.
    private func seedFromMesh(_ k: Int) {
        let rays = input.rays[k]
        for r in rays where r.z > 0 {
            let q = SIMD2(r.x / r.z, r.y / r.z)
            extent.lo = simd_min(extent.lo, q); extent.hi = simd_max(extent.hi, q)
        }
        if cfg.meshSeedBelow > 0 && (k < fitting.count ? fitting[k] : 0) >= cfg.meshSeedBelow { return }
        let side = min(extent.hi.x - extent.lo.x, extent.hi.y - extent.lo.y)
        guard side > 0 else { return }
        let back = R[k].inverse
        var at: [SIMD2<Double>] = [], corner: [V3] = [], depth: [Double] = []
        var targets: [Int] = []
        for (j, i) in input.ids[k].enumerated() {
            let r = rays[j]
            guard r.z > 0 else { continue }
            if let x = X[i] {
                if provisional.contains(i) && cfg.meshChain == 0 { continue }
                let c = back.act(x - p[k])
                guard c.z > 1e-9 else { continue }
                at.append(SIMD2(r.x / r.z, r.y / r.z)); corner.append(x); depth.append(c.z)
            } else {
                targets.append(j)
            }
        }
        guard at.count >= 3, !targets.isEmpty else { return }
        let facets = MeshDepth.facets(at, depths: depth, side: side, knobs: cfg.meshKnobs)
        guard !facets.isEmpty else { return }
        for j in targets {
            let r = rays[j]
            let q = SIMD2(r.x / r.z, r.y / r.z)
            guard let f = facets.first(where: { MeshDepth.barycentric(q, at[$0.0], at[$0.1], at[$0.2]) != nil }),
                  let x = MeshDepth.cut(origin: p[k], direction: R[k].act(r), corner[f.0], corner[f.1], corner[f.2]) else { continue }
            let i = input.ids[k][j]
            X[i] = x
            born[i] = k
            provisional.insert(i)
            meshSeeded += 1
        }
    }
}
