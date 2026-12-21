//
//  StoryWorld.swift
//  PhoneVIO
//
//  The made-up room and walk of the page "How Our VIO works" (StoryPage.swift), computed once.
//  Nothing here draws. The room's points, the walk, the motion sensors, and what the rules of
//  Our VIO make of them: which points the tracker follows in each picture
//  (`LiveTrackerConfig`), when the map starts, when a point gets its place and which pictures
//  are keyframes (`OdometryConfig`), which places are seen twice (`LoopConfig`). The rules are
//  re-stated here in a few lines each, on the true positions, with the same settings the
//  method reads; the method itself (OurVIO/) is not run.
//
//  Axes: x to the right, y up, z towards the viewer. Camera axes as in the app: x right, y down,
//  z forward. Everything in Double, with `SeededGenerator(seed: 7)`: the same on every phone.
//

import Foundation
import simd

/// Which version of the path (and of the map, which moves with it) is drawn.
enum StoryPathVersion {
    case truth          // the true walk: ARKit's reference in the last chapter
    case odometry       // chapter 4, without a size (drawn at 0.6 of the true size)
    case metres         // chapter 5, after the fit to the accelerometer
    case fitted         // chapter 6, after the fit over everything
    case closed         // chapters 7 to 9, after loop closing

    /// The share of the designed drift D left in this version.
    var drift: Double {
        switch self {
        case .truth: return 0
        case .odometry, .metres: return 1
        case .fitted: return 0.35
        case .closed: return 0.04
        }
    }
}

struct StoryWorld {
    // The walk.
    static let duration = 24.0              // s
    static let lap = 20.0                   // s for one lap
    static let sensorRate = 200.0           // samples per second, for the curves
    static let gravity = SIMD3<Double>(0, -9.81, 0)
    // The camera: the tracker's 240 rows, 4:3.
    static let width = 320.0, height = 240.0, focal = 240.0
    // The room.
    static let centre = SIMD3<Double>(0, 1.45, 0)
    static let lookAt = SIMD3<Double>(0, 1.1, 0)
    static let roomMin = SIMD3<Double>(-3, 0, -2), roomMax = SIMD3<Double>(3, 2.6, 2)
    /// The camera delay of the made-up walk (t_imu = t_frame + delay), and its gyro's bias: part of
    /// the made-up walk, typed. (`estimateCameraDelay` run on this walk reads about 17 ms less: the
    /// walk's bob, in step with its nod, looks like turning to it. The film shows the designed value.)
    static let delay = 0.004
    static let gyroBias = SIMD3<Double>(0.045, -0.03, 0.02)
    /// The three tracks that slip in chapter 2, and the picture at which they are dropped.
    static let slipFrom = 150, slipDrop = 158
    static let slipPixels = 14.0
    /// Drift of chapter 4's map scale (drawn at this share of the true size).
    static let unitScale = 0.6

    enum Surface: Int, CaseIterable { case north, south, east, west, floor, boxes }
    /// Points per surface: walls by their area, then the floor and the boxes (the plan had
    /// 900, with 560 on the walls and 100 on the floor; with those, a picture looking along the room
    /// kept only 99 tracks, fewer than the 150 the film wants; 1 500 now).
    static let counts: [Surface: Int] = [.north: 340, .south: 340, .east: 210, .west: 210, .floor: 160, .boxes: 240]
    /// One colour per surface (the map's colours in the last chapter), 0...1.
    static let surfaceColours: [Surface: SIMD3<Double>] = [
        .north: rgb(0xE8C9A0), .south: rgb(0xA9C4E8), .east: rgb(0xB8E0C2), .west: rgb(0xE3B5C8),
        .floor: rgb(0x9AA3B5), .boxes: rgb(0xF2D16B),
    ]
    /// The boxes: centre (the floor is at y = 0, so each is twice its centre's height tall) and width.
    static let boxes: [(centre: SIMD3<Double>, size: Double)] = [
        (SIMD3(-0.5, 0.4, -0.3), 0.8), (SIMD3(0.6, 0.3, 0.4), 0.6), (SIMD3(0.0, 0.55, 0.9), 0.5),
    ]

    static func rgb(_ hex: Int) -> SIMD3<Double> {
        SIMD3(Double((hex >> 16) & 255), Double((hex >> 8) & 255), Double(hex & 255)) / 255
    }

    // MARK: What it exposes

    let points: [SIMD3<Double>]
    let normals: [SIMD3<Double>]
    let colours: [SIMD3<Double>]
    let surface: [Surface]
    let count: Int                          // pictures
    let time: [Double]
    let position: [SIMD3<Double>]           // true camera centre per picture
    let rotation: [simd_double3x3]          // world <- camera per picture
    let trackIDs: [[Int32]]                 // the points followed into each picture
    let trackPixels: [[SIMD2<Double>]]      // where they are drawn (the slipping ones drift off)
    let trackSince: [[Int32]]               // the picture each of those tracks started in
    let sensorTime: [Double]
    let gyro: [SIMD3<Double>]               // true turn rate, camera axes, rad/s
    let accel: [SIMD3<Double>]              // specific force, camera axes, m/s^2
    let gyroMeasured: [SIMD3<Double>]       // as the gyro stamps it: delayed by `delay`, with its bias
    let firstSeen: [Int]                    // per point: the picture it was first followed in, -1 never
    let born: [Int]                         // per point: the picture it got its place in, -1 never
    let rejected: [Int]                     // per point: the keyframe picture it was dropped at (chapter 4's beat), -1 never
    let k0: Int
    let baseline: Double                    // m from picture 0 to k0: one unit of the odometry
    let keyframes: [Int]
    let drift: [SIMD3<Double>]
    let loopPairs: [(a: Int, b: Int)]
    let described: [Int]                    // pictures described for loop closing
    let pathLength: Double                  // of the true walk, m
    let slipping: [Int32]
    /// Per picture: index of each point in that picture's tracks, -1 if not followed.
    private let slot: [[Int16]]

    // MARK: The walk, as functions of time

    static func cameraCentre(_ t: Double) -> SIMD3<Double> {
        let a = 2 * Double.pi * t / lap
        return SIMD3(1.7 * cos(a), 1.45 + 0.025 * sin(2 * .pi * 1.8 * t), 1.0 * sin(a))
    }

    /// World <- camera; camera x right, y down, z forward.
    static func cameraRotation(_ t: Double) -> simd_double3x3 {
        let p = cameraCentre(t)
        let f0 = simd_normalize(lookAt - p)
        var yaw = atan2(f0.x, -f0.z)                // about the world's up, 0 looking along -z
        var pitch = asin(max(-1, min(1, f0.y)))
        yaw += 4 * .pi / 180 * sin(2 * .pi * 0.9 * t)
        pitch += 2 * .pi / 180 * sin(2 * .pi * 1.8 * t + 1)
        let f = SIMD3(sin(yaw) * cos(pitch), sin(pitch), -cos(yaw) * cos(pitch))
        let r = simd_normalize(simd_cross(f, SIMD3(0, 1, 0)))
        let d = simd_cross(f, r)
        return simd_double3x3(columns: (r, d, f))
    }

    /// Where the camera at (p, R) sees X, in pixels, and its depth.
    static func project(_ X: SIMD3<Double>, p: SIMD3<Double>, R: simd_double3x3) -> (SIMD2<Double>, Double) {
        let c = R.transpose * (X - p)
        return (SIMD2(width / 2 + focal * c.x / c.z, height / 2 + focal * c.y / c.z), c.z)
    }

    static func angle(_ a: SIMD3<Double>, _ b: SIMD3<Double>) -> Double {
        acos(max(-1, min(1, simd_dot(simd_normalize(a), simd_normalize(b))))) * 180 / .pi
    }

    // MARK: Built once

    init(tracker: LiveTrackerConfig = LiveTrackerConfig(), odometry: OdometryConfig = RecordingPassConfig().odometry,
         loop: LoopConfig = LoopConfig(), frameRate: Double = RecordingPassConfig().frameRate) {
        var rng = SeededGenerator(seed: 7)
        func uniform() -> Double { Double(rng.next() >> 11) / Double(1 << 53) }
        func between(_ a: Double, _ b: Double) -> Double { a + (b - a) * uniform() }

        // The room's points.
        var P: [SIMD3<Double>] = [], Nn: [SIMD3<Double>] = [], S: [Surface] = []
        let lo = StoryWorld.roomMin, hi = StoryWorld.roomMax
        func add(_ x: SIMD3<Double>, _ n: SIMD3<Double>, _ s: Surface) { P.append(x); Nn.append(n); S.append(s) }
        for _ in 0..<StoryWorld.counts[.north]! { add(SIMD3(between(lo.x, hi.x), between(0.05, hi.y), lo.z), SIMD3(0, 0, 1), .north) }
        for _ in 0..<StoryWorld.counts[.south]! { add(SIMD3(between(lo.x, hi.x), between(0.05, hi.y), hi.z), SIMD3(0, 0, -1), .south) }
        for _ in 0..<StoryWorld.counts[.east]! { add(SIMD3(hi.x, between(0.05, hi.y), between(lo.z, hi.z)), SIMD3(-1, 0, 0), .east) }
        for _ in 0..<StoryWorld.counts[.west]! { add(SIMD3(lo.x, between(0.05, hi.y), between(lo.z, hi.z)), SIMD3(1, 0, 0), .west) }
        for _ in 0..<StoryWorld.counts[.floor]! { add(SIMD3(between(lo.x, hi.x), 0, between(lo.z, hi.z)), SIMD3(0, 1, 0), .floor) }
        // The boxes: points on the four sides and the top, by area.
        var faces: [(origin: SIMD3<Double>, u: SIMD3<Double>, v: SIMD3<Double>, n: SIMD3<Double>, area: Double)] = []
        for box in StoryWorld.boxes {
            let h = 2 * box.centre.y, s = box.size, c = box.centre
            let x0 = c.x - s / 2, z0 = c.z - s / 2
            faces.append((SIMD3(x0, 0, z0 + s), SIMD3(s, 0, 0), SIMD3(0, h, 0), SIMD3(0, 0, 1), s * h))
            faces.append((SIMD3(x0, 0, z0), SIMD3(s, 0, 0), SIMD3(0, h, 0), SIMD3(0, 0, -1), s * h))
            faces.append((SIMD3(x0 + s, 0, z0), SIMD3(0, 0, s), SIMD3(0, h, 0), SIMD3(1, 0, 0), s * h))
            faces.append((SIMD3(x0, 0, z0), SIMD3(0, 0, s), SIMD3(0, h, 0), SIMD3(-1, 0, 0), s * h))
            faces.append((SIMD3(x0, h, z0), SIMD3(s, 0, 0), SIMD3(0, 0, s), SIMD3(0, 1, 0), s * s))
        }
        let totalArea = faces.map(\.area).reduce(0, +)
        for _ in 0..<StoryWorld.counts[.boxes]! {
            var pick = uniform() * totalArea
            var face = faces[faces.count - 1]
            for f in faces { if pick < f.area { face = f; break }; pick -= f.area }
            add(face.origin + uniform() * face.u + uniform() * face.v, face.n, .boxes)
        }
        points = P; normals = Nn; surface = S
        colours = S.map { StoryWorld.surfaceColours[$0]! }
        let M = P.count
        // A fixed order that stands for corner strength.
        var order = Array(0..<M)
        for i in stride(from: M - 1, to: 0, by: -1) { order.swapAt(i, Int(rng.next() % UInt64(i + 1))) }

        // The walk.
        let N = Int((StoryWorld.duration * frameRate).rounded())
        count = N
        let tm = (0..<N).map { Double($0) / frameRate }
        let pos = tm.map(StoryWorld.cameraCentre)
        let rot = tm.map(StoryWorld.cameraRotation)
        time = tm; position = pos; rotation = rot
        var length = 0.0
        for k in 1..<N { length += simd_length(pos[k] - pos[k - 1]) }
        pathLength = length

        // Motion sensors at 200 per second.
        let h = 1 / StoryWorld.sensorRate
        let nS = Int(StoryWorld.duration * StoryWorld.sensorRate)
        var sT: [Double] = [], g: [SIMD3<Double>] = [], a: [SIMD3<Double>] = [], gm: [SIMD3<Double>] = []
        func rate(_ t: Double) -> SIMD3<Double> {
            // Central differences of the orientation: R(t-h)^T R(t+h) = exp([w] 2h).
            let dR = StoryWorld.cameraRotation(t - h).transpose * StoryWorld.cameraRotation(t + h)
            let w = SIMD3(dR[1][2] - dR[2][1], dR[2][0] - dR[0][2], dR[0][1] - dR[1][0]) / 2
            return w / (2 * h)
        }
        for i in 0..<nS {
            let t = Double(i) * h
            sT.append(t)
            g.append(rate(t))
            let pdd = (StoryWorld.cameraCentre(t + h) - 2 * StoryWorld.cameraCentre(t) + StoryWorld.cameraCentre(t - h)) / (h * h)
            a.append(StoryWorld.cameraRotation(t).transpose * (pdd - StoryWorld.gravity))
            gm.append(rate(t - StoryWorld.delay) + StoryWorld.gyroBias)
        }
        sensorTime = sT; gyro = g; accel = a; gyroMeasured = gm

        // The tracker's rules, picture by picture.
        let border = Double(tracker.border), minDistance = Double(tracker.minDistance)
        let W = StoryWorld.width, H = StoryWorld.height
        var tracked: [Int] = [], since: [Int: Int] = [:]
        var first = [Int](repeating: -1, count: M)
        var barred = Set<Int>()
        var ids: [[Int32]] = [], pixels: [[SIMD2<Double>]] = [], starts: [[Int32]] = [], slots: [[Int16]] = []
        var slip: [Int] = []
        let cell = minDistance
        let gw = Int(W / cell) + 1, gh = Int(H / cell) + 1
        for k in 0..<N {
            let p = pos[k], R = rot[k]
            var px = [SIMD2<Double>](repeating: SIMD2(-1, -1), count: M)
            var visible = [Bool](repeating: false, count: M)
            for i in 0..<M {
                let (uv, z) = StoryWorld.project(P[i], p: p, R: R)
                guard z > 0.1 else { continue }
                guard uv.x >= border, uv.x <= W - 1 - border, uv.y >= border, uv.y <= H - 1 - border else { continue }
                let toCamera = simd_normalize(p - P[i])
                guard simd_dot(Nn[i], toCamera) > 0.1 else { continue }
                visible[i] = true
                px[i] = uv
            }
            if k == StoryWorld.slipFrom {
                // Three tracks near the middle of the picture that stay in view until the drop.
                let candidates = tracked.filter { i in
                    (StoryWorld.slipFrom...StoryWorld.slipDrop).allSatisfy { j in
                        let (uv, z) = StoryWorld.project(P[i], p: pos[j], R: rot[j])
                        return z > 0.1 && uv.x > 40 && uv.x < W - 40 && uv.y > 40 && uv.y < H - 40
                    }
                }.sorted { simd_length(px[$0] - SIMD2(W / 2, H / 2)) < simd_length(px[$1] - SIMD2(W / 2, H / 2)) }
                // Spread: the nearest to the middle, then the nearest that are far from the ones taken.
                for c in candidates where slip.count < 3 {
                    if slip.allSatisfy({ simd_length(px[$0] - px[c]) > 50 }) { slip.append(c) }
                }
            }
            var kept = tracked.filter { visible[$0] }
            if k == StoryWorld.slipDrop {
                kept.removeAll { slip.contains($0) }
                barred.formUnion(slip)
            }
            if kept.count < tracker.maxPoints {
                var grid = [[Int]](repeating: [], count: gw * gh)
                func cellOf(_ uv: SIMD2<Double>) -> (Int, Int) { (min(gw - 1, max(0, Int(uv.x / cell))), min(gh - 1, max(0, Int(uv.y / cell)))) }
                for i in kept { let (cx, cy) = cellOf(px[i]); grid[cy * gw + cx].append(i) }
                let keptSet = Set(kept)
                for i in order where kept.count < tracker.maxPoints {
                    guard visible[i], !keptSet.contains(i), !barred.contains(i) else { continue }
                    let (cx, cy) = cellOf(px[i])
                    var free = true
                    search: for yy in max(0, cy - 1)...min(gh - 1, cy + 1) {
                        for xx in max(0, cx - 1)...min(gw - 1, cx + 1) {
                            for j in grid[yy * gw + xx] where simd_length(px[j] - px[i]) < minDistance { free = false; break search }
                        }
                    }
                    guard free else { continue }
                    kept.append(i)
                    grid[cy * gw + cx].append(i)
                    since[i] = k
                    if first[i] < 0 { first[i] = k }
                }
            }
            tracked = kept
            var slotK = [Int16](repeating: -1, count: M)
            var idK: [Int32] = [], pxK: [SIMD2<Double>] = [], stK: [Int32] = []
            for (n, i) in tracked.enumerated() {
                slotK[i] = Int16(n)
                idK.append(Int32(i))
                var uv = px[i]
                if slip.contains(i), k >= StoryWorld.slipFrom {
                    let s = Double(k - StoryWorld.slipFrom) / Double(StoryWorld.slipDrop - StoryWorld.slipFrom)
                    let dir = simd_normalize(SIMD2<Double>(cos(Double(i)), sin(Double(i))))
                    uv += StoryWorld.slipPixels * pow(s, 1.5) * dir
                }
                pxK.append(uv)
                stK.append(Int32(since[i] ?? k))
            }
            ids.append(idK); pixels.append(pxK); starts.append(stK); slots.append(slotK)
        }
        trackIDs = ids; trackPixels = pixels; trackSince = starts; slot = slots
        firstSeen = first
        slipping = slip.map { Int32($0) }

        // The odometry's rules on the true positions. Start of the map: picture 0 and k share
        // `initMinTracks` tracks whose two world directions open `initParallaxDeg` in the median.
        var start = N - 1
        for k in 1..<N {
            var angles: [Double] = []
            for (n, id) in ids[k].enumerated() where starts[k][n] == 0 {
                let X = P[Int(id)]
                angles.append(StoryWorld.angle(X - pos[0], X - pos[k]))
            }
            if angles.count >= odometry.initMinTracks && median(angles) >= odometry.initParallaxDeg { start = k; break }
        }
        k0 = start
        baseline = simd_length(pos[start] - pos[0])

        // A point's place: the first picture at or after k0 whose direction to it opens
        // `triParallaxDeg` from the direction at the start of its track.
        var bornAt = [Int](repeating: -1, count: M)
        var rejectedAt = [Int](repeating: -1, count: M)
        var kfs = [0, start]
        var lastKF = start
        func placedTracks(_ k: Int) -> [(id: Int, since: Int)] {
            ids[k].enumerated().compactMap { n, id in
                let i = Int(id)
                return bornAt[i] >= 0 && bornAt[i] <= k && rejectedAt[i] < 0 ? (i, Int(starts[k][n])) : nil
            }
        }
        for k in start..<N {
            for (n, id) in ids[k].enumerated() {
                let i = Int(id)
                guard bornAt[i] < 0 else { continue }
                let s = Int(starts[k][n])
                let X = P[i]
                if StoryWorld.angle(X - pos[s], X - pos[k]) >= odometry.triParallaxDeg { bornAt[i] = k }
            }
            guard k > lastKF else { continue }
            // Keyframes: `kfMaxGap` pictures, or fewer than `kfMinShared` of the last keyframe's
            // placed points still followed, or those open more than `kfParallaxDeg`.
            let before = placedTracks(lastKF)
            var shared = 0
            var angles: [Double] = []
            for (i, s) in before where slots[k][i] >= 0 && Int(starts[k][Int(slots[k][i])]) == s {
                shared += 1
                angles.append(StoryWorld.angle(P[i] - pos[lastKF], P[i] - pos[k]))
            }
            let share = before.isEmpty ? 0 : Double(shared) / Double(before.count)
            if k - lastKF >= odometry.kfMaxGap || share < odometry.kfMinShared || (!angles.isEmpty && median(angles) > odometry.kfParallaxDeg) {
                kfs.append(k)
                lastKF = k
                // Chapter 4's beat: at each keyframe one point that misses the last keyframes is dropped.
                // Here: the point of this picture that was placed last (the youngest, least sure).
                let placedNow = placedTracks(k).map(\.id).filter { !slip.contains($0) }
                if let worst = placedNow.max(by: { (bornAt[$0], $0) < (bornAt[$1], $1) }), kfs.count <= 12 {
                    rejectedAt[worst] = k
                }
            }
        }
        born = bornAt
        rejected = rejectedAt
        keyframes = kfs

        // Designed drift, larger than life.
        let hdir = simd_normalize(SIMD3<Double>(0.93, 0, 0.37))
        let D = (0..<N).map { k -> SIMD3<Double> in
            let s = Double(k) / Double(N - 1)
            return 0.06 * s * s * (pos[k] - StoryWorld.centre) + 0.35 * pow(s, 1.5) * hdir
        }
        drift = D

        // Places seen twice, on the fitted path F.
        let F = (0..<N).map { pos[$0] + StoryPathVersion.fitted.drift * D[$0] }
        var walked = [0.0]
        for k in 1..<N { walked.append(walked[k - 1] + simd_length(F[k] - F[k - 1])) }
        let every = max(1, Int((loop.every * frameRate).rounded()))
        let desc = Array(stride(from: 0, to: N, by: every))
        described = desc
        var pairs: [(a: Int, b: Int)] = []
        for b in desc {
            var best: Int? = nil, bestDistance = Double.infinity
            for a in desc where tm[b] - tm[a] >= loop.minGap {
                let d = simd_length(F[b] - F[a])
                let limit = loop.radius + loop.radiusPerMetre * (walked[b] - walked[a])
                let turn = StoryWorld.angle(rot[a].columns.2, rot[b].columns.2)
                if d <= limit && turn <= loop.maxAngleDeg && d < bestDistance { best = a; bestDistance = d }
            }
            if let a = best { pairs.append((a, b)) }
        }
        loopPairs = pairs
    }

    // MARK: Helpers

    /// Index of point `id` among picture k's tracks, or nil.
    func trackIndex(_ id: Int, in k: Int) -> Int? {
        let s = slot[k][id]
        return s >= 0 ? Int(s) : nil
    }

    func pixel(of id: Int, in k: Int) -> SIMD2<Double>? {
        trackIndex(id, in: k).map { trackPixels[k][$0] }
    }

    /// The camera centre of picture k in a version of the path.
    func pathPoint(_ k: Int, _ version: StoryPathVersion) -> SIMD3<Double> {
        position[k] + version.drift * drift[k]
    }

    /// The camera centre with any share w of the drift (between two versions).
    func pathPoint(_ k: Int, drift w: Double) -> SIMD3<Double> { position[k] + w * drift[k] }

    func path(_ version: StoryPathVersion) -> [SIMD3<Double>] { (0..<count).map { pathPoint($0, version) } }

    /// A map point moves with the picture it was born in (`metricPoints`): X + w D(born).
    func mapPoint(_ id: Int, _ version: StoryPathVersion) -> SIMD3<Double> { mapPoint(id, drift: version.drift) }

    func mapPoint(_ id: Int, drift w: Double) -> SIMD3<Double> {
        let b = born[id]
        return points[id] + (b >= 0 ? w * drift[b] : .zero)
    }

    /// Chapter 4's odometry path in its own units: (P + D - P(0)) / b.
    func odometryUnits(_ k: Int) -> SIMD3<Double> { (position[k] + drift[k] - position[0]) / baseline }

    /// Whether point `id` has its place (and is still in the map) at picture k.
    func isPlaced(_ id: Int, at k: Int) -> Bool {
        let b = born[id]
        return b >= 0 && b <= k && (rejected[id] < 0 || rejected[id] > k)
    }

    /// Number of points with a place at the end.
    var placedCount: Int { (0..<points.count).filter { born[$0] >= 0 && rejected[$0] < 0 }.count }

    /// The sensor sample nearest to time t.
    func sensorIndex(_ t: Double) -> Int { max(0, min(sensorTime.count - 1, Int((t * StoryWorld.sensorRate).rounded()))) }

    /// Where the gyro alone puts point `id` of picture k in picture k + 1: the turn between the
    /// two pictures applied to the point's ray.
    func gyroPrediction(_ id: Int, from k: Int) -> SIMD2<Double>? {
        guard k + 1 < count, let uv = pixel(of: id, in: k) else { return nil }
        let ray = SIMD3((uv.x - StoryWorld.width / 2) / StoryWorld.focal, (uv.y - StoryWorld.height / 2) / StoryWorld.focal, 1)
        let turned = rotation[k + 1].transpose * rotation[k] * ray
        return SIMD2(StoryWorld.width / 2 + StoryWorld.focal * turned.x / turned.z,
                     StoryWorld.height / 2 + StoryWorld.focal * turned.y / turned.z)
    }

    /// Picture k's centre and forward direction (for the frusta).
    func forward(_ k: Int) -> SIMD3<Double> { rotation[k].columns.2 }
}
