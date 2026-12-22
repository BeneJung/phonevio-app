//
//  LocalMapSearch.swift
//  Our VIO
//
//  Tracking against the local map (docs/LOCAL_MAP.md, step P2; decision D1). Off by default
//  (`LocalMapConfig.on`).
//
//  The tracker follows a point only while it stays in view. When it is lost, its place stays in
//  the map, but the odometry no longer sees it, even when the camera looks at it again a moment
//  later. Here every frame looks for such points:
//  1. At each of the odometry's keyframes, its tracks are described (steered BRIEF on the finer
//     picture, KeyframeFeatures.swift), together with the camera centre the keyframe saw them from.
//  2. After a frame was located from its tracks, every point of the current map with a
//     description that is not among the frame's tracks is projected into it. It is kept if it
//     falls inside the picture, is seen within `maxViewDeg` of the mean direction it was seen
//     from, and lies within its range of distances. That range also gives the pyramid level
//     to look on.
//  3. Around each projection, FAST corners on that level are described. The nearest one by
//     Hamming distance is taken if it is close enough and clearly nearer than the second nearest.
//  4. The points found go into the frame as more sightings under their own ids, and the frame
//     is located again (Odometry.search). With `adopt`, a young track sitting on a point found
//     takes the point's id from the next frame on, so that the tracker follows it again.
//
//  Sources: Rosten & Drummond ECCV 2006 (FAST); Calonder et al. ECCV 2010 (BRIEF); Rublee et
//  al. ICCV 2011 (orientation, steering, pyramid); Mur-Artal et al. T-RO 2015, Sec. III-C and
//  V-D (map point summary; the visibility test: projection, viewing angle, distance range,
//  predicted scale, search in a window, ratio test).
//

import Foundation
import simd

public struct LocalMapConfig {
    public var on = false
    public var ringFrames = 16           // pictures kept: a frame reaches the odometry a few frames late
    public var detailRows = 480          // rows of the picture searched in (blocks of the frame)
    public var reread = true             // the pass reads the video again for the pictures instead of keeping them
    public var releaseOlder = true       // pictures but the last two give up their pyramids (made again if needed)
    public var levels = 8
    public var scaleFactor: Float = 1.2
    public var windowPx = 8              // half width of the search window, pixels of its level
    public var lostWindowPx = 20         // the same where the frame could not be located from its tracks
    public var fastThreshold: Float = 10
    public var maxHamming = 50           // of 256
    public var ratio: Float = 0.8        // nearest against second nearest
    public var maxViewDeg = 60.0
    public var rangeSlack = 1.25         // the distance range widened by this on both ends
    public var adopt = false             // a young track on a point found takes its id
    public var adoptPx: Float = 2.0      // pixels of the searched picture
    public var adoptAge = 10             // frames since the track began
    public var minFound = 1              // fewer: the frame is not located again
    // Re-finding points in frames located from their tracks; and, on its own switch, finding a
    // lost map again (`Odometry.recoverSeconds`) within `recoverSeconds` of the loss, searching
    // `recoverWindowPx` around where the gyro and the last position put each point.
    public var refind = true
    public var recover = false
    public var recoverSeconds = 1.0
    public var recoverWindowPx = 40
    public var recoverMinInliers = 0     // 0: as many as any frame needs (`OdometryConfig.minPoseInliers`)
    // A point matched by its descriptor is placed by aligning the last keyframe's pixels around it
    // (translation, gain and offset free) on the full picture: the corner a descriptor picks is
    // a pixel or more away from where the tracker had followed the point.
    public var refine = true
    public var patchRadius = 4
    public var minNCC: Float = 0.8
    public var maxShiftPx: Float = 3     // from the corner matched
    // Relocalisation (PlaceVocabulary.swift), own switch, needs `vocabulary`: after a loss, for
    // `relocSeconds`, the frame's corners are matched against the map points of the lost map's
    // keyframes that share its words (`relocCandidates` of them, orientation within
    // `relocMaxTurnDeg` of the gyro's), and the frame located from the best one's
    // (`relocMinMatches` at least). `relocHoldSeconds`: no new map for this long meanwhile.
    public var relocate = false
    // Joining a new map to the one before it (own switch, needs `vocabulary`): at the new map's
    // keyframes from the `joinAfter`-th on, for `joinTries` keyframes, the old map's keyframes
    // that share its words are matched by the descriptors of their map points; a scale and
    // shift (the gyro gives both the same orientation) from `joinMinInliers` agreeing pairs or
    // more, within `joinTolerance` of the points' distance, takes the new map into the old one.
    public var join = false
    public var fuse = false              // duplicate points made one (Mur-Artal et al. 2015)
    public var fuseRadiusPx: Float = 3
    public var fuseDepthShare = 0.2
    public var joinAfter = 2
    public var joinTries = 20
    public var joinMinInliers = 10
    public var joinTolerance = 0.15
    public var joinApply = true          // off: the maps stay apart in the odometry; only the pairs go to the whole fit
    public var joinSameTracks = true     // the pairs found become one track in the pass's whole fit
    public var joinMaxScale = 2.0        // a new map is started at the old one's size, so a join with a larger change is refused
    public var vocabulary: PlaceVocabulary?
    public var relocSeconds = 5.0
    public var relocHoldSeconds = 0.0
    public var relocCandidates = 3
    public var relocMinMatches = 10
    public var relocMaxTurnDeg = 60.0
    public var relocCorners = 1000
    public var relocKeyframeCorners = true // a keyframe's words from its own corners
    public var relocRecent = 2           // the lost map's last keyframes are always candidates too
    public var relocMatchCorners = false // the frame's corners matched to the keyframes' points, instead of the guided search

    public init() {}
}

/// Finds points of the current map in a frame by their descriptors (see the file's header).
public final class LocalMapSearch {
    public let cfg: LocalMapConfig

    /// A frame's picture: the frame in blocks, with the intrinsics of those pixels.
    final class Picture {
        let t: Double
        let image: GrayImage
        let fx: Float, fy: Float, cx: Float, cy: Float
        private(set) var pyramid: FeaturePyramid?
        private var smooth: [Int: [Float]] = [:]
        let lens: Lens?
        init(t: Double, image: GrayImage, fx: Float, fy: Float, cx: Float, cy: Float, lens: Lens?) {
            self.t = t; self.image = image; self.fx = fx; self.fy = fy; self.cx = cx; self.cy = cy; self.lens = lens
        }
        /// The pixel a camera ray is seen at (nil: behind the camera).
        func pixel(_ r: V3) -> (x: Float, y: Float)? {
            guard r.z > 1e-9 else { return nil }
            var x = Float(r.x / r.z), y = Float(r.y / r.z)
            if let l = lens { (x, y) = l.distort(SIMD3<Float>(Float(r.x), Float(r.y), Float(r.z))) }
            return (fx * x + cx, fy * y + cy)
        }
        /// The unit camera ray of a pixel.
        func ray(_ u: Float, _ v: Float) -> V3 {
            let x = (u - cx) / fx, y = (v - cy) / fy
            if let l = lens { return simd_normalize(V3(l.undistort(x, y))) }
            return simd_normalize(V3(Double(x), Double(y), 1))
        }
        private let cache = NSLock()
        func levels(_ count: Int, _ factor: Float) -> FeaturePyramid {
            cache.lock(); defer { cache.unlock() }
            if let p = pyramid { return p }
            let p = FeaturePyramid(image, levels: count, factor: factor)
            pyramid = p
            return p
        }
        /// Gives up the pyramid and the smoothed levels (made again, the same, if asked for).
        func release() {
            cache.lock(); defer { cache.unlock() }
            pyramid = nil; smooth = [:]
        }
        func smoothed(_ l: Int, _ p: FeaturePyramid) -> [Float] {
            cache.lock(); defer { cache.unlock() }
            if let s = smooth[l] { return s }
            let s = SteeredBrief.smoothed(p.levels[l])
            smooth[l] = s
            return s
        }
    }

    /// What is known of a point for finding it: its descriptors and where they were seen from.
    struct Seen {
        var desc: [Descriptor256] = []
        var centre: [V3] = []
        var segment: [Int] = []
        var patch: [[Float]] = []        // the keyframe's pixels around it (`patchRadius`), for placing it
        // Summary over the sightings of the current segment (`summarise`), nil: to be made.
        var summary: (desc: Descriptor256, view: V3, dmin: Double, dmax: Double, count: Int)?
    }

    private var ring: [Picture] = []
    private var seen: [Int: Seen] = [:]
    private var segment = -1
    private weak var odometry: Odometry?
    private var alias: [Int: Int] = [:]      // track id -> map point id it took (`adopt`)
    private var firstFrame: [Int: Int] = [:] // track id -> frame count when it began
    private var frames = 0
    /// The camera time of the frame the odometry works on (LiveOdometry sets it before each frame).
    public var frameTime = 0.0
    /// How a keyframe is described: at once by default; the app may pass a queue of its own.
    public var runDescribe: (@escaping () -> Void) -> Void = { $0() }
    private let lock = NSLock()
    public private(set) var places: PlaceDatabase?
    private var previousSeen: [Int: Seen] = [:]   // the map before the current one (`join`)
    private var joinKeyframes = 0
    public private(set) var joinTried = 0, joinAccepted = 0
    private var joinStats = [0, 0, 0, 0, 0, 0]
    private var fused = 0   // candidates, keyframes with points, candidates with points, most matches, with enough, most inliers
    /// Pairs of map points found to be the same (new id -> old id), for the pass's whole fit.
    public private(set) var sameAs: [Int: Int] = [:]
    public var joinSameTracks: Bool { cfg.joinSameTracks }
    private var searchCentre: V3?            // relocalisation: look from a candidate keyframe's place
    public private(set) var relocQueries = 0, relocWithCandidates = 0, relocMatched = 0
    public private(set) var relocSecondsUsed: [Double] = []

    // Figures.
    public private(set) var searched = 0, candidates = 0, found = 0, keyframes = 0, adopted = 0, rescued = 0
    public private(set) var recoverWanted = 0, recoverFound = 0
    public private(set) var repeatDistance: [Int] = []   // a tracked point's descriptor at two keyframes
    public private(set) var searchSeconds: [Double] = []
    public private(set) var describeSeconds: [Double] = []
    public private(set) var foundPerFrame: [Int] = []
    public private(set) var refused = 0      // matched by descriptor, but the pixels did not align
    private var lastHits: (k: Int, ids: [Int], rays: [V3], levels: [Int], f: Float)?
    public private(set) var hitErrors: [(px: Float, level: Int)] = []
    public private(set) var lostFrames: [(frame: Int, mappedTracks: Int, wanted: Int, found: Int)] = []   // frames not located from their tracks

    /// The points found in each frame (by its time), for the pass's whole fit (`keepHits`).
    public var keepHits = false
    public private(set) var hitsByFrame: [Double: (ids: [Int], rays: [V3])] = [:]

    /// A lens other than a plain pinhole: from a ray to where it is seen (focal lengths), and back.
    public struct Lens {
        public var distort: (SIMD3<Float>) -> (Float, Float)
        public var undistort: (Float, Float) -> SIMD3<Float>
        public init(distort: @escaping (SIMD3<Float>) -> (Float, Float), undistort: @escaping (Float, Float) -> SIMD3<Float>) {
            self.distort = distort; self.undistort = undistort
        }
    }

    public init(config: LocalMapConfig) { cfg = config }

    /// Hooks into the odometry (LiveOdometry calls it once the odometry is made).
    public func attach(_ odo: Odometry) {
        odometry = odo
        odo.search = { [unowned self] k, located in self.search(k, located) }
        odo.onKeyframe = { [unowned self] k in self.keyframe(k) }
        odo.recoverSeconds = cfg.recover ? cfg.recoverSeconds : 0
        odo.recoverMinInliers = cfg.recoverMinInliers
        if (cfg.relocate || cfg.join), let v = cfg.vocabulary { places = PlaceDatabase(vocabulary: v) }
        if cfg.relocate, cfg.vocabulary != nil {
            odo.relocate = { [unowned self] k in self.relocalise(k) }
            odo.relocSeconds = cfg.relocSeconds
            odo.relocHoldSeconds = cfg.relocHoldSeconds
        }
    }

    /// The picture of a frame (camera time `t`): its luma averaged in blocks down to about
    /// `detailRows` rows, and the intrinsics of those pixels.
    public func addPicture(t: Double, image: GrayImage, fx: Float, fy: Float, cx: Float, cy: Float, lens: Lens? = nil) {
        ring.append(Picture(t: t, image: image, fx: fx, fy: fy, cx: cx, cy: cy, lens: lens))
        if ring.count > cfg.ringFrames { ring.removeFirst(ring.count - cfg.ringFrames) }
        if cfg.releaseOlder { for p in ring.dropLast(2) { p.release() } }
    }

    /// The tracks with the ids they took (`adopt`). Call with every frame's tracks, in order.
    public func renamed(_ tracks: [(id: Int, x: Float, y: Float)]) -> [(id: Int, x: Float, y: Float)] {
        frames += 1
        for t in tracks where firstFrame[t.id] == nil { firstFrame[t.id] = frames }
        if alias.isEmpty { return tracks }
        return tracks.map { (alias[$0.id] ?? $0.id, $0.x, $0.y) }
    }

    private func picture(at t: Double) -> Picture? {
        var best: Picture?, gap = 0.005
        for p in ring where abs(p.t - t) < gap { best = p; gap = abs(p.t - t) }
        return best
    }

    /// The camera time of odometry frame k, from the frame being worked on.
    private func cameraTime(_ odo: Odometry, _ k: Int) -> Double {
        frameTime + (odo.input.t[k] - odo.input.t[odo.n - 1])
    }

    // MARK: keyframes

    private func keyframe(_ k: Int) {
        guard let odo = odometry, let pic = picture(at: cameraTime(odo, k)) else { return }
        // A keyframe of a map being started belongs to the segment about to begin.
        let seg = odo.isMapped ? odo.currentSegment : odo.currentSegment + 1
        let ids = odo.input.ids[k], rays = odo.input.rays[k], centre = odo.p[k], orientation = odo.R[k]
        keyframes += 1
        runDescribe { [weak self] in
            guard let self = self else { return }
            let tic = Date()
            let points = rays.map { r -> (x: Float, y: Float) in pic.pixel(r) ?? (-1, -1) }
            let p = pic.levels(self.cfg.levels, self.cfg.scaleFactor)
            let described = SteeredBrief.describe(pic.image, smooth: pic.smoothed(0, p), points)
            self.lock.lock()
            if seg != self.segment {
                if seg == self.segment + 1 { self.previousSeen = self.seen } else { self.previousSeen = [:] }
                self.seen = [:]; self.segment = seg; self.joinKeyframes = 0
            }
            for (i, d) in described.enumerated() {
                guard let d = d else { continue }
                var s = self.seen[ids[i]] ?? Seen()
                if let last = s.desc.last { self.repeatDistance.append(Brief.distance(last, d.desc)) }
                s.desc.append(d.desc); s.centre.append(centre); s.segment.append(seg)
                s.patch.append(LocalMapSearch.sample(pic.image, points[i].x, points[i].y, self.cfg.patchRadius))
                s.summary = nil
                self.seen[ids[i]] = s
            }
            if self.cfg.fuse { self.fuse(odo, ids: ids, points: points, described: described.map { $0?.desc }, pic: pic, centre: centre, orientation: orientation) }
            if let db = self.places {
                let kept = described.enumerated().compactMap { i, d in d.map { (ids[i], $0.desc) } }
                // The words: of the keyframe's own corners (as a frame being relocalised has
                // them), or of its tracks (`relocKeyframeCorners` off).
                var words = kept.map { $0.1 }
                if self.cfg.relocKeyframeCorners {
                    var fc = KeyframeFeatureConfig()
                    fc.levels = self.cfg.levels; fc.scaleFactor = self.cfg.scaleFactor; fc.corners = self.cfg.relocCorners
                    words = extractKeyframeFeatures(pic.image, points: [], config: fc).corners.map { $0.desc }
                }
                db.add(PlaceDatabase.Entry(frame: k, segment: seg, vector: db.vocabulary.vector(words),
                                           ids: kept.map { $0.0 }, desc: kept.map { $0.1 }, R: orientation))
            }
            self.lock.unlock()
            if self.cfg.join, let db = self.places, let v = db.entries.last?.vector, seg >= 1, odo.isMapped, seg == odo.currentSegment {
                self.joinKeyframes += 1
                if self.joinKeyframes >= self.cfg.joinAfter && self.joinKeyframes < self.cfg.joinAfter + self.cfg.joinTries {
                    self.tryJoin(odo, seg: seg, frame: k, vector: v, ids: ids, described: described.map { $0?.desc }, orientation: orientation)
                }
            }
            self.describeSeconds.append(Date().timeIntervalSince(tic))
        }
    }

    /// Fusing duplicate points (`fuse`; Mur-Artal et al. 2015, III-E "Local mapping"): a point
    /// first described in this keyframe that lies where an older point of the same map is
    /// seen from here (within `fuseRadiusPx`, both points within `fuseDepthShare` of each other's
    /// distance) and has nearly the same descriptor (`maxHamming`) is the same point, started
    /// again by a new track. The pair becomes one track in the pass's whole fit (`sameAs`).
    /// Called with the lock held.
    private func fuse(_ odo: Odometry, ids: [Int], points: [(x: Float, y: Float)], described: [Descriptor256?], pic: Picture, centre: V3, orientation: Rot) {
        let here = Set(ids)
        let cell = max(cfg.fuseRadiusPx, 1)
        var grid: [SIMD2<Int32>: [Int]] = [:]          // new points of this keyframe by pixel cell
        for (i, id) in ids.enumerated() {
            guard described[i] != nil, points[i].x >= 0, let s = seen[id], s.desc.count == 1,
                  sameAs[id] == nil, odo.currentPoint(id) != nil else { continue }
            grid[SIMD2(Int32(points[i].x / cell), Int32(points[i].y / cell)), default: []].append(i)
        }
        if grid.isEmpty { return }
        let back = orientation.inverse
        var taken = Set<Int>()
        for (o, var s) in seen where !here.contains(o) && s.desc.count >= 1 {
            guard let X = odo.currentPoint(o) else { continue }
            let c = back.act(X - centre)
            guard c.z > 1e-6, let px = pic.pixel(c) else { continue }
            let g = SIMD2(Int32(px.x / cell), Int32(px.y / cell))
            let desc = summarise(&s, X).desc
            seen[o] = s
            var best = -1, bestD = cfg.maxHamming + 1
            for dy in -1...1 { for dx in -1...1 {
                for i in grid[g &+ SIMD2(Int32(dx), Int32(dy))] ?? [] where !taken.contains(i) {
                    let ex = points[i].x - px.x, ey = points[i].y - px.y
                    guard ex * ex + ey * ey <= cfg.fuseRadiusPx * cfg.fuseRadiusPx, let Xn = odo.currentPoint(ids[i]) else { continue }
                    let dn = simd_length(Xn - centre), dold = simd_length(X - centre)
                    guard abs(dn - dold) <= cfg.fuseDepthShare * dold else { continue }
                    let d = Brief.distance(desc, described[i]!)
                    if d < bestD { bestD = d; best = i }
                }
            } }
            if best >= 0 { taken.insert(best); sameAs[ids[best]] = o; fused += 1 }
        }
    }

    /// The summary of a point at `X` over its sightings (Mur-Artal et al. 2015, III-C): the
    /// descriptor with the least median distance to the others, the mean viewing direction,
    /// and the range of distances (level 0 at the representative's distance).
    private func summarise(_ s: inout Seen, _ X: V3) -> (desc: Descriptor256, view: V3, dmin: Double, dmax: Double, count: Int) {
        if let m = s.summary { return m }
        let n = s.desc.count
        var best = 0, bestMedian = Int.max
        if n > 2 {
            for i in 0..<n {
                var d: [Int] = []
                for j in 0..<n where j != i { d.append(Brief.distance(s.desc[i], s.desc[j])) }
                d.sort()
                if d[(d.count - 1) / 2] < bestMedian { bestMedian = d[(d.count - 1) / 2]; best = i }
            }
        }
        var mean = V3(0, 0, 0)
        for c in s.centre { mean += simd_normalize(X - c) }
        let dmax = simd_length(X - s.centre[best])
        let span = pow(Double(cfg.scaleFactor), Double(cfg.levels - 1))
        let m = (s.desc[best], simd_normalize(mean), dmax / span, dmax, n)
        s.summary = m
        return m
    }

    // MARK: search

    private func search(_ k: Int, _ located: Bool) -> (ids: [Int], rays: [V3]) {
        guard let odo = odometry else { return ([], []) }
        // How far the last frame's points found lie from where its final position puts them (px).
        if let last = lastHits, last.k < odo.n, odo.posed.count > last.k {
            let Ri = odo.R[last.k].inverse
            for (id, ray, lvl) in zip(zip(last.ids, last.rays), last.levels).map({ ($0.0, $0.1, $1) }) {
                guard let X = odo.currentPoint(id) else { continue }
                let pc = simd_normalize(Ri.act(X - odo.p[last.k]))
                hitErrors.append((Float(acos(min(simd_dot(pc, ray), 1))) * last.f, lvl))
            }
            lastHits = nil
        }
        let tic = Date()
        defer { searchSeconds.append(Date().timeIntervalSince(tic)) }
        if located && !cfg.refind { return ([], []) }
        guard let pic = picture(at: frameTime) else { foundPerFrame.append(0); return ([], []) }
        let Rinv = odo.R[k].inverse, c = searchCentre ?? odo.p[k]
        let inFrame = Set(odo.input.ids[k])
        if !located { lostFrames.append((k, inFrame.filter { odo.currentPoint($0) != nil }.count, 0, 0)) }
        let w = Float(pic.image.width), h = Float(pic.image.height)
        let margin = Float(SteeredBrief.margin + 2)
        let cosView = cos(cfg.maxViewDeg * .pi / 180)
        let logScale = log(Double(cfg.scaleFactor))
        // Points to look for, with the level and where on it.
        var wanted: [(id: Int, level: Int, u: Float, v: Float, desc: Descriptor256, patch: [Float])] = []
        lock.lock()
        if odo.currentSegment == segment {
            for id in seen.keys.sorted() where !inFrame.contains(id) {
                guard let X = odo.currentPoint(id) else { continue }
                let pc = Rinv.act(X - c)
                if pc.z <= 0 { continue }
                guard let (u, v) = pic.pixel(pc) else { continue }
                if u < margin || v < margin || u >= w - margin || v >= h - margin { continue }
                var s = seen[id]!
                let m = summarise(&s, X)
                seen[id] = s
                let d = simd_length(X - c)
                if d < m.dmin / cfg.rangeSlack || d > m.dmax * cfg.rangeSlack { continue }
                if simd_dot((X - c) / d, m.view) < cosView { continue }
                let level = min(max(Int((log(m.dmax / d) / logScale).rounded(.up)), 0), cfg.levels - 1)
                wanted.append((id, level, u, v, m.desc, s.patch[s.patch.count - 1]))
            }
        }
        lock.unlock()
        searched += 1
        candidates += wanted.count
        if !located { lostFrames[lostFrames.count - 1].wanted = wanted.count }
        if odo.isRecovering { recoverWanted += wanted.count }
        if wanted.isEmpty { foundPerFrame.append(0); return ([], []) }
        let pyr = pic.levels(cfg.levels, cfg.scaleFactor)
        let radius = odo.isRecovering ? cfg.recoverWindowPx : located ? cfg.windowPx : cfg.lostWindowPx
        // Every corner keeps only the point nearest to it.
        var taken: [Int: (dist: Int, point: Int, x: Float, y: Float, level: Int)] = [:]
        for q in wanted {
            let l = min(q.level, pyr.levels.count - 1)
            let img = pyr.levels[l]
            let sx = Float(img.width) / w, sy = Float(img.height) / h
            let x = Int(((q.u + 0.5) * sx - 0.5).rounded()), y = Int(((q.v + 0.5) * sy - 0.5).rounded())
            let corners = FastCorners.window(img, x: x, y: y, radius: radius, threshold: cfg.fastThreshold, margin: SteeredBrief.margin)
            if corners.isEmpty { continue }
            let smooth = pic.smoothed(l, pyr)
            var d1 = Int.max, d2 = Int.max, arg = -1
            img.data.withUnsafeBufferPointer { s in
                smooth.withUnsafeBufferPointer { sm in
                    for (j, cr) in corners.enumerated() {
                        let a = SteeredBrief.orientation(s.baseAddress!, img.width, cr.x, cr.y)
                        let d = Brief.distance(q.desc, SteeredBrief.describe(sm.baseAddress!, img.width, cr.x, cr.y, a))
                        if d < d1 { d2 = d1; d1 = d; arg = j } else if d < d2 { d2 = d }
                    }
                }
            }
            guard arg >= 0, d1 <= cfg.maxHamming, d2 == Int.max || Float(d1) < cfg.ratio * Float(d2) else { continue }
            let key = l << 40 | corners[arg].y << 20 | corners[arg].x
            if let old = taken[key], old.dist <= d1 { continue }
            var b = pyr.toBase(l, Float(corners[arg].x), Float(corners[arg].y))
            if cfg.refine {
                guard let r = LocalMapSearch.align(pic.image, q.patch, cfg.patchRadius, b.x, b.y), r.ncc >= cfg.minNCC,
                      (r.x - b.x) * (r.x - b.x) + (r.y - b.y) * (r.y - b.y) <= cfg.maxShiftPx * cfg.maxShiftPx else { refused += 1; continue }
                b = (r.x, r.y)
            }
            taken[key] = (d1, q.id, b.x, b.y, l)
        }
        let hits = taken.values.sorted { $0.point < $1.point }
        if !located { lostFrames[lostFrames.count - 1].found = hits.count }
        foundPerFrame.append(hits.count)
        if hits.count < cfg.minFound { return ([], []) }
        found += hits.count
        if !located { rescued += 1 }
        if odo.isRecovering { recoverFound += hits.count }
        if cfg.adopt { adopt(hits.map { ($0.dist, $0.point, $0.x, $0.y) }, odo, k, pic) }
        let rays = hits.map { pic.ray($0.x, $0.y) }
        if keepHits { hitsByFrame[frameTime] = (hits.map { $0.point }, rays) }
        lastHits = (k, hits.map { $0.point }, rays, hits.map { $0.level }, pic.fy)
        return (hits.map { $0.point }, rays)
    }

    /// A young track without a place in the map that sits on a point found takes its id.
    private func adopt(_ hits: [(dist: Int, point: Int, x: Float, y: Float)], _ odo: Odometry, _ k: Int, _ pic: Picture) {
        let ids = odo.input.ids[k], rays = odo.input.rays[k]
        for h in hits {
            var best = -1, bestGap = cfg.adoptPx * cfg.adoptPx
            for (i, id) in ids.enumerated() where !odo.hasPoint(id) && alias[id] == nil {
                guard let f = firstFrame[id], frames - f <= cfg.adoptAge else { continue }
                guard let (u, v) = pic.pixel(rays[i]) else { continue }
                let g = (u - h.x) * (u - h.x) + (v - h.y) * (v - h.y)
                if g < bestGap { bestGap = g; best = i }
            }
            if best >= 0 { alias[ids[best]] = h.point; adopted += 1 }
        }
    }

    /// The picture's values on a square of half width r around (x, y), bilinear (0 outside).
    static func sample(_ img: GrayImage, _ x: Float, _ y: Float, _ r: Int) -> [Float] {
        var out: [Float] = []
        out.reserveCapacity((2 * r + 1) * (2 * r + 1))
        for dy in -r...r { for dx in -r...r { out.append(at(img, x + Float(dx), y + Float(dy))) } }
        return out
    }

    @inline(__always)
    static func at(_ img: GrayImage, _ x: Float, _ y: Float) -> Float {
        let w = img.width, h = img.height
        let xf = min(max(x, 0), Float(w - 1) - 1e-3), yf = min(max(y, 0), Float(h - 1) - 1e-3)
        let x0 = Int(xf), y0 = Int(yf), ax = xf - Float(x0), ay = yf - Float(y0)
        let i = y0 * w + x0
        let top = img.data[i] + ax * (img.data[i + 1] - img.data[i])
        let bottom = img.data[i + w] + ax * (img.data[i + w + 1] - img.data[i + w])
        return top + ay * (bottom - top)
    }

    /// Where `patch` (half width r) fits the picture best near (x, y): Gauss-Newton on the
    /// translation, with the patch's gain and offset matched to the picture's in each step
    /// (Lucas & Kanade 1981). Returns the place and the normalised cross-correlation there.
    static func align(_ img: GrayImage, _ patch: [Float], _ r: Int, _ x0: Float, _ y0: Float) -> (x: Float, y: Float, ncc: Float)? {
        let n = Float(patch.count)
        let pm = patch.reduce(0, +) / n
        let pc = patch.map { $0 - pm }
        let pn = pc.reduce(0) { $0 + $1 * $1 }.squareRoot()
        guard pn > 1e-3 else { return nil }
        var x = x0, y = y0
        var ncc: Float = -1
        for _ in 0..<8 {
            let cur = sample(img, x, y, r)
            let cm = cur.reduce(0, +) / n
            let cc = cur.map { $0 - cm }
            let cn = cc.reduce(0) { $0 + $1 * $1 }.squareRoot()
            guard cn > 1e-3 else { return nil }
            var dot: Float = 0
            for i in 0..<patch.count { dot += cc[i] * pc[i] }
            ncc = dot / (cn * pn)
            let gain = cn / pn
            var a: Float = 0, b: Float = 0, c: Float = 0, ex: Float = 0, ey: Float = 0
            var i = 0
            for dy in -r...r {
                for dx in -r...r {
                    let gx = 0.5 * (at(img, x + Float(dx) + 1, y + Float(dy)) - at(img, x + Float(dx) - 1, y + Float(dy)))
                    let gy = 0.5 * (at(img, x + Float(dx), y + Float(dy) + 1) - at(img, x + Float(dx), y + Float(dy) - 1))
                    let e = cc[i] - gain * pc[i]
                    a += gx * gx; b += gx * gy; c += gy * gy; ex += gx * e; ey += gy * e
                    i += 1
                }
            }
            let det = a * c - b * b
            guard det > 1e-6 else { return nil }
            let ux = -(c * ex - b * ey) / det, uy = -(a * ey - b * ex) / det
            x += max(min(ux, 2), -2); y += max(min(uy, 2), -2)
            if ux * ux + uy * uy < 0.01 * 0.01 { break }
        }
        let cur = sample(img, x, y, r)
        let cm = cur.reduce(0, +) / n
        let cc = cur.map { $0 - cm }
        let cn = cc.reduce(0) { $0 + $1 * $1 }.squareRoot()
        guard cn > 1e-3 else { return nil }
        var dot: Float = 0
        for i in 0..<patch.count { dot += cc[i] * pc[i] }
        ncc = dot / (cn * pn)
        return (x, y, ncc)
    }

    // MARK: joining maps

    /// The current map's keyframe against the map before it (Elvira et al. IROS 2019: place
    /// recognition, then a similarity; here with the rotation known from the gyro, so a scale and
    /// a shift, Horn JOSA 1987 without the rotation).
    private func tryJoin(_ odo: Odometry, seg: Int, frame: Int, vector: [Int: Float], ids: [Int], described: [Descriptor256?], orientation: Rot) {
        guard let db = places else { return }
        joinTried += 1
        let cosTurn = cos(cfg.relocMaxTurnDeg * .pi / 180)
        let candidates = db.query(vector, count: cfg.relocCandidates) { e in
            guard e.segment == seg - 1 else { return false }
            let c = abs(simd_dot(e.R.vector, orientation.vector))
            return 2 * c * c - 1 >= cosTurn
        }
        var mine: [(id: Int, d: Descriptor256, X: V3)] = []
        for (i, d) in described.enumerated() {
            guard let d = d, let X = odo.currentPoint(ids[i]) else { continue }
            mine.append((ids[i], d, X))
        }
        joinStats[0] += candidates.count
        if mine.count < cfg.joinMinInliers { return }
        joinStats[1] += 1
        var best: (s: Double, t: V3, pairs: [(Int, Int)])?
        var rng = SeededGenerator(seed: UInt64(frame) &* 0x9E37_79B9 &+ 17)
        for c in candidates {
            let e = db.entries[c.entry]
            var old: [(id: Int, d: Descriptor256, X: V3)] = []
            for (j, id) in e.ids.enumerated() { if let X = odo.anyPoint(id) { old.append((id, e.desc[j], X)) } }
            if old.count < cfg.joinMinInliers { continue }
            joinStats[2] += 1
            // Descriptor matches, nearest under the ratio, each old point once.
            var pairs: [(new: Int, old: Int, dist: Int)] = []
            for (i, m) in mine.enumerated() {
                var d1 = Int.max, d2 = Int.max, arg = -1
                for (j, o) in old.enumerated() {
                    let h = Brief.distance(m.d, o.d)
                    if h < d1 { d2 = d1; d1 = h; arg = j } else if h < d2 { d2 = h }
                }
                guard arg >= 0, d1 <= cfg.maxHamming, d2 == Int.max || Float(d1) < cfg.ratio * Float(d2) else { continue }
                pairs.append((i, arg, d1))
            }
            var used: [Int: Int] = [:]
            for (k, pr) in pairs.enumerated() { if let o = used[pr.old], pairs[o].dist <= pr.dist { continue }; used[pr.old] = k }
            let kept = used.values.sorted().map { pairs[$0] }
            joinStats[3] = max(joinStats[3], kept.count)
            if kept.count < cfg.joinMinInliers { continue }
            joinStats[4] += 1
            let A = kept.map { mine[$0.new].X }, B = kept.map { old[$0.old].X }
            let centre = odo.p[e.frame]
            let depth = B.map { simd_length($0 - centre) }.sorted()[B.count / 2]
            let tol = cfg.joinTolerance * depth
            func inliers(_ s: Double, _ t: V3) -> [Int] { (0..<A.count).filter { simd_length(s * A[$0] + t - B[$0]) < tol } }
            var bestHere: [Int] = []
            for _ in 0..<200 {
                let (a, b) = rng.pair(A.count)
                let da = simd_length(A[a] - A[b])
                if da < 1e-9 { continue }
                let s = simd_length(B[a] - B[b]) / da
                if !(s > 0.05 && s < 20) { continue }
                let t = B[a] - s * A[a]
                let inl = inliers(s, t)
                if inl.count > bestHere.count { bestHere = inl }
            }
            joinStats[5] = max(joinStats[5], bestHere.count)
            if bestHere.count < cfg.joinMinInliers || 2 * bestHere.count < kept.count { continue }
            // Least squares on the inliers, then the inliers once more.
            func fit(_ inl: [Int]) -> (Double, V3) {
                let ca = inl.reduce(V3(0, 0, 0)) { $0 + A[$1] } / Double(inl.count)
                let cb = inl.reduce(V3(0, 0, 0)) { $0 + B[$1] } / Double(inl.count)
                var num = 0.0, den = 0.0
                for i in inl { num += simd_dot(A[i] - ca, B[i] - cb); den += simd_length_squared(A[i] - ca) }
                let s = den > 0 ? num / den : 1
                return (s, cb - s * ca)
            }
            var (s, t) = fit(bestHere)
            let again = inliers(s, t)
            if again.count >= cfg.joinMinInliers { (s, t) = fit(again); bestHere = again }
            if max(s, 1 / s) > cfg.joinMaxScale { continue }
            if best == nil || bestHere.count > best!.pairs.count {
                best = (s, t, bestHere.map { (mine[kept[$0].new].id, old[kept[$0].old].id) })
            }
        }
        guard let b = best else { return }
        joinAccepted += 1
        for (n, o) in b.pairs { sameAs[n] = o }
        if !cfg.joinApply { joinKeyframes = cfg.joinAfter + cfg.joinTries; return }
        odo.joinRequest = (seg, b.s, b.t)
        // The old map's points become searchable again, beside the new ones.
        lock.lock()
        for (id, s) in previousSeen where seen[id] == nil { seen[id] = s }
        segment = seg - 1
        joinKeyframes = cfg.joinAfter + cfg.joinTries
        lock.unlock()
    }

    // MARK: relocalisation

    /// Matches of the frame's corners to map points of the lost map's keyframes that look like
    /// it (Gálvez-López & Tardós 2012): the ids and the rays of the best candidate's matches.
    private func relocalise(_ k: Int) -> (ids: [Int], rays: [V3]) {
        guard let odo = odometry, let db = places, let pic = picture(at: frameTime) else { return ([], []) }
        let tic = Date()
        defer { relocSecondsUsed.append(Date().timeIntervalSince(tic)) }
        relocQueries += 1
        var fc = KeyframeFeatureConfig()
        fc.levels = cfg.levels; fc.scaleFactor = cfg.scaleFactor; fc.corners = cfg.relocCorners
        let corners = extractKeyframeFeatures(pic.image, points: [], config: fc).corners
        if corners.isEmpty { return ([], []) }
        let vector = db.vocabulary.vector(corners.map { $0.desc })
        let Rk = odo.R[k], seg = odo.currentSegment, cosTurn = cos(cfg.relocMaxTurnDeg * .pi / 180)
        lock.lock()
        let candidates = db.query(vector, count: cfg.relocCandidates) { e in
            guard e.segment == seg else { return false }
            // The angle between two orientations: cos(angle / 2) = |q1 . q2|.
            let c = abs(simd_dot(e.R.vector, Rk.vector))
            return 2 * c * c - 1 >= cosTurn
        }
        lock.unlock()
        var best: (ids: [Int], rays: [V3]) = ([], [])
        var chosen = candidates.map { $0.entry }
        for e in db.entries.indices.reversed().prefix(cfg.relocRecent) where db.entries[e].segment == seg && !chosen.contains(e) { chosen.append(e) }
        if !chosen.isEmpty { relocWithCandidates += 1 }
        // Each candidate: the map searched as seen from where that keyframe was, with the gyro's
        // rotation, in the wide window (`recoverWindowPx`; the odometry is recovering).
        var places = chosen.map { odo.p[db.entries[$0].frame] }
        if cfg.relocMatchCorners { places = [] }
        for c in places {
            searchCentre = c
            let h = search(k, false)
            searchCentre = nil
            if h.ids.count >= cfg.relocMinMatches && h.ids.count > best.ids.count { best = h }
        }
        if cfg.relocMatchCorners {
            lock.lock()
            for c in candidates {
                let e = db.entries[c.entry]
                var hit: [Int: (dist: Int, corner: Int)] = [:]
                for (i, cn) in corners.enumerated() {
                    var d1 = Int.max, d2 = Int.max, arg = -1
                    for (j, d) in e.desc.enumerated() {
                        let h = Brief.distance(cn.desc, d)
                        if h < d1 { d2 = d1; d1 = h; arg = j } else if h < d2 { d2 = h }
                    }
                    guard arg >= 0, d1 <= cfg.maxHamming, d2 == Int.max || Float(d1) < cfg.ratio * Float(d2) else { continue }
                    let id = e.ids[arg]
                    guard odo.currentPoint(id) != nil else { continue }
                    if let o = hit[id], o.dist <= d1 { continue }
                    hit[id] = (d1, i)
                }
                if hit.count >= cfg.relocMinMatches && hit.count > best.ids.count {
                    let ids = hit.keys.sorted()
                    best = (ids, ids.map { pic.ray(corners[hit[$0]!.corner].x, corners[hit[$0]!.corner].y) })
                }
            }
            lock.unlock()
        }
        if !best.ids.isEmpty { relocMatched += 1 }
        return best
    }

    /// Lines for the log.
    public func summary() -> [String] {
        let s = searchSeconds.map { $0 * 1000 }.sorted(), d = describeSeconds.map { $0 * 1000 }.sorted()
        func q(_ a: [Double], _ f: Double) -> Double { a.isEmpty ? 0 : a[min(Int(f * Double(a.count)), a.count - 1)] }
        let withHits = foundPerFrame.filter { $0 > 0 }.count
        let errs = hitErrors.map { $0.0 }.sorted()
        let rep = repeatDistance.sorted()
        return [String(format: "local map: %d frames searched, %.1f points looked for and %.2f found per frame (%.1f %% of those looked for), in %d frames at least one; %d frames failed by their tracks had some; %d tracks took a point's id; %d matches refused by their pixels",
                       searched, Double(candidates) / Double(max(searched, 1)), Double(found) / Double(max(foundPerFrame.count, 1)),
                       100 * Double(found) / Double(max(candidates, 1)), withHits, rescued, adopted, refused),
                String(format: "local map: search median %.2f ms, p95 %.2f ms per frame; %d keyframes described, median %.2f ms",
                       q(s, 0.5), q(s, 0.95), keyframes, q(d, 0.5)),
                String(format: "local map: a tracked point's descriptor at two keyframes differs by %d bits (median), %d (p90), %.0f %% within 50",
                       rep.isEmpty ? 0 : rep[rep.count / 2], rep.isEmpty ? 0 : rep[rep.count * 9 / 10],
                       rep.isEmpty ? 0 : 100 * Double(rep.filter { $0 <= 50 }.count) / Double(rep.count)),
                String(format: "local map: points found sit %.2f px (median), %.2f px (p90) from where the located frame puts them",
                       errs.isEmpty ? 0 : errs[errs.count / 2], errs.isEmpty ? 0 : errs[errs.count * 9 / 10]),
                String(format: "local map: %d frames located only with the points found; the lost map looked for in %d frames (%d points looked for, %d found), found again %d times",
                       odometry?.rescued ?? 0, odometry?.recoverTried ?? 0, recoverWanted, recoverFound, odometry?.recovered ?? 0)]
            + (!cfg.fuse ? [] : ["fusing points: \(fused) new points found to be older ones"])
            + (!cfg.join ? [] : [String(format: "joining maps: tried at %d keyframes, %d joins found, %d applied, %d points found twice; candidates %d, keyframes with points %d, candidates with points %d, most matches %d, with enough %d, most agreeing %d",
                                         joinTried, joinAccepted, odometry?.joined ?? 0, sameAs.count,
                                         joinStats[0], joinStats[1], joinStats[2], joinStats[3], joinStats[4], joinStats[5])])
            + (!cfg.relocate || places == nil ? [] : [String(format: "relocalisation: %d keyframes in the database, %d frames tried, %d with candidates, %d with enough matches, %d relocalised; median %.1f ms",
                                            places!.entries.count, relocQueries, relocWithCandidates, relocMatched, odometry?.relocated ?? 0,
                                            relocSecondsUsed.isEmpty ? 0 : relocSecondsUsed.sorted()[relocSecondsUsed.count / 2] * 1000)])
    }
}

extension FastCorners {
    /// Corners by the segment test (FAST-9) in the square of half width `radius` around (x, y),
    /// at least `margin` from the border, after 3 x 3 non-maximum suppression within it.
    static func window(_ img: GrayImage, x cx: Int, y cy: Int, radius r: Int, threshold t: Float, margin: Int) -> [(x: Int, y: Int, score: Float)] {
        let w = img.width, h = img.height
        let x0 = max(cx - r, margin), x1 = min(cx + r, w - margin - 1)
        let y0 = max(cy - r, margin), y1 = min(cy + r, h - margin - 1)
        if x0 > x1 || y0 > y1 { return [] }
        let ww = x1 - x0 + 3, hh = y1 - y0 + 3
        var score = [Float](repeating: 0, count: ww * hh)
        let off = circle.map { $0.1 * w + $0.0 }
        let arc = arcs
        img.data.withUnsafeBufferPointer { s in
            for y in y0...y1 {
                for x in x0...x1 {
                    let p = s.baseAddress! + y * w + x
                    let c = p[0], hi = c + t, lo = c - t
                    var mb = 0, md = 0
                    var sb: Float = 0, sd: Float = 0
                    for k in 0..<16 {
                        let v = p[off[k]]
                        if v > hi { mb |= 1 << k; sb += v - hi } else if v < lo { md |= 1 << k; sd += lo - v }
                    }
                    var v: Float = 0
                    if arc[mb] { v = sb }
                    if arc[md] { v = max(v, sd) }
                    score[(y - y0 + 1) * ww + (x - x0 + 1)] = v
                }
            }
        }
        var out: [(x: Int, y: Int, score: Float)] = []
        for y in 1..<(hh - 1) {
            for x in 1..<(ww - 1) {
                let i = y * ww + x, v = score[i]
                if v <= 0 { continue }
                if v < score[i - ww - 1] || v < score[i - ww] || v < score[i - ww + 1] || v < score[i - 1]
                    || v <= score[i + 1] || v <= score[i + ww - 1] || v <= score[i + ww] || v <= score[i + ww + 1] { continue }
                out.append((x - 1 + x0, y - 1 + y0, v))
            }
        }
        return out
    }
}

// MARK: - In the pass after a recording

/// A frame's finer picture as the pass keeps it until its odometry runs: bytes, with the
/// intrinsics of its pixels (the frame averaged in blocks of F; `TrackingLane.take`).
public struct LocalMapPicture {
    public let width: Int, height: Int
    public let bytes: [UInt8]
    public let fx: Float, fy: Float, cx: Float, cy: Float

    /// `factor`: the working image's blocks; `fx`...: the frame's intrinsics in its own pixels.
    public init(_ picture: TrackFrame, factor: Int, rows: Int, fx: Double, fy: Double, cx: Double, cy: Double) {
        var F = max(1, picture.height / max(rows, 1))
        var image = picture.image
        if F != factor, let made = picture.detail?(F) { image = made } else { F = factor }
        let s = GrayImage.sampleShift(factor: F)
        width = image.width; height = image.height
        bytes = image.data.map { UInt8(max(0, min(255, $0.rounded()))) }
        // Frame pixel X = (u + 0.5) F - 0.5 + s, so in these pixels f / F and (c + 0.5 - s) / F - 0.5.
        self.fx = Float(fx) / Float(F); self.fy = Float(fy) / Float(F)
        self.cx = (Float(cx) + 0.5 - s) / Float(F) - 0.5; self.cy = (Float(cy) + 0.5 - s) / Float(F) - 0.5
    }

    func hand(to search: LocalMapSearch, at t: Double, lens: LocalMapSearch.Lens?) {
        var image = GrayImage(width: width, height: height)
        for i in 0..<bytes.count { image.data[i] = Float(bytes[i]) }
        search.frameTime = t
        search.addPicture(t: t, image: image, fx: fx, fy: fy, cx: cx, cy: cy, lens: lens)
    }
}

/// The tracks of each frame with the points found again in it added (`LocalMapSearch.keepHits`).
func withFound(_ ids: [[Int32]], _ rays: [[SIMD3<Float>]], _ t: [Double], _ search: LocalMapSearch, _ odo: Odometry) -> ([[Int32]], [[SIMD3<Float>]]) {
    var i = ids, r = rays
    for k in 0..<t.count {
        guard let h = search.hitsByFrame[t[k]], k < odo.input.ids.count else { continue }
        let have = Set(i[k]), kept = Set(odo.input.ids[k])   // those the odometry kept
        for (id, ray) in zip(h.ids, h.rays) where kept.contains(id) && !have.contains(Int32(truncatingIfNeeded: id)) {
            i[k].append(Int32(truncatingIfNeeded: id)); r[k].append(SIMD3<Float>(ray))
        }
    }
    // Points of two maps found to be the same (`join`) become one track: the new id takes the
    // old one where the old one is not seen in the same frame.
    if !search.sameAs.isEmpty && search.joinSameTracks {
        let same = Dictionary(uniqueKeysWithValues: search.sameAs.map { (Int32(truncatingIfNeeded: $0.key), Int32(truncatingIfNeeded: $0.value)) })
        for k in 0..<i.count {
            let have = Set(i[k])
            for j in 0..<i[k].count { if let o = same[i[k][j]], !have.contains(o) { i[k][j] = o } }
        }
    }
    return (i, r)
}

extension RecordingPassConfig {
    /// The lens as LocalMapSearch needs it (nil: a plain pinhole).
    public var lens: LocalMapSearch.Lens? {
        if fisheye.count == 4 {
            let k = fisheye
            return LocalMapSearch.Lens(distort: { r in
                let rr = (r.x * r.x + r.y * r.y).squareRoot()
                if rr < 1e-9 { return (0, 0) }
                let th = atan2(rr, r.z), t2 = th * th
                let rd = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))
                return (r.x / rr * rd, r.y / rr * rd)
            }, undistort: { x, y in self.undistorted(x, y) })
        }
        if distortionK1 == 0 && distortionK2 == 0 { return nil }
        let k1 = distortionK1, k2 = distortionK2
        return LocalMapSearch.Lens(distort: { r in
            let x = r.x / r.z, y = r.y / r.z, r2 = x * x + y * y
            let f = 1 + r2 * (k1 + r2 * k2)
            return (x * f, y * f)
        }, undistort: { x, y in self.undistorted(x, y) })
    }
}
