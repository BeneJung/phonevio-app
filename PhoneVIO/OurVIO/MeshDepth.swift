//
//  MeshDepth.swift
//  Our VIO
//
//  A first guess of depth for a track that has no point in the map yet, from the mapped points
//  around it in the picture: the mapped points seen in a frame are joined by a Delaunay
//  triangulation in the picture (as the result page's mesh, Guidance/VideoMesh.swift, here
//  without UIKit or CoreGraphics so that the Mac checks compile it), triangles that are most
//  likely not one surface are left out (very long edges, a large jump in depth between their
//  corners, a very narrow shape), and the track's ray is cut with the plane of the three 3D
//  points of the triangle it falls in. Exact for a flat patch; as in the facets of Delaune et
//  al., "Range-Visual-Inertial Odometry", RA-L 2021, and FLaME (Greene and Roy, ICCV 2017).
//
//  Used by the odometry only with `OdometryConfig.meshSeed` on (off by default).
//

import Foundation
import simd

/// The three filters of a mesh between the map's points.
public struct MeshKnobs {
    /// Longest edge kept, as a share of the picture's shorter side.
    public var longestEdge = 0.3
    /// Largest ratio of the farthest to the nearest corner's depth kept.
    public var depthJump = 1.6
    /// Smallest angle of a triangle kept, in degrees.
    public var narrowestDeg = 8.0

    public init(longestEdge: Double = 0.3, depthJump: Double = 1.6, narrowestDeg: Double = 8.0) {
        self.longestEdge = longestEdge; self.depthJump = depthJump; self.narrowestDeg = narrowestDeg
    }
}

public enum MeshDepth {
    /// What decides whether a triangle is kept: its longest edge (units of the points), the sine
    /// of its smallest angle, and the ratio of its farthest to its nearest corner's depth.
    public struct Shape {
        public var longest: Double
        public var sinNarrowest: Double
        public var depthRatio: Double

        public func kept(_ k: MeshKnobs, side: Double) -> Bool {
            longest > 0 && longest <= k.longestEdge * side && sinNarrowest >= sin(k.narrowestDeg * .pi / 180)
                && depthRatio <= k.depthJump
        }
    }

    public static func shape(_ p: SIMD2<Double>, _ q: SIMD2<Double>, _ r: SIMD2<Double>,
                             depths d: (Double, Double, Double)) -> Shape {
        let ab = simd_length(p - q), bc = simd_length(q - r), ca = simd_length(r - p)
        let longest = max(ab, bc, ca)
        // The smallest angle lies opposite the shortest edge: sin = 2 · area / (the two others).
        let area = abs((q.x - p.x) * (r.y - p.y) - (r.x - p.x) * (q.y - p.y)) / 2
        let shortest = min(ab, bc, ca)
        let others = shortest > 0 ? (ab * bc * ca) / shortest : 0
        let near = min(d.0, d.1, d.2), far = max(d.0, d.1, d.2)
        return Shape(longest: longest, sinNarrowest: others > 0 ? 2 * area / others : 0,
                     depthRatio: near > 0 ? far / near : .infinity)
    }

    /// Weights of a, b and c for p if p lies in the triangle (edges included), else nil.
    public static func barycentric(_ p: SIMD2<Double>, _ a: SIMD2<Double>, _ b: SIMD2<Double>, _ c: SIMD2<Double>) -> V3? {
        let d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y)
        guard abs(d) > 1e-18 else { return nil }
        let wa = ((b.y - c.y) * (p.x - c.x) + (c.x - b.x) * (p.y - c.y)) / d
        let wb = ((c.y - a.y) * (p.x - c.x) + (a.x - c.x) * (p.y - c.y)) / d
        let wc = 1 - wa - wb
        guard wa >= 0, wb >= 0, wc >= 0 else { return nil }
        return V3(wa, wb, wc)
    }

    /// Where the ray from `origin` along `direction` meets the plane through a, b and c, if in
    /// front of the origin and the ray is not nearly parallel to the plane.
    public static func cut(origin o: V3, direction d: V3, _ a: V3, _ b: V3, _ c: V3) -> V3? {
        let n = simd_cross(b - a, c - a)
        let nn = simd_length(n)
        guard nn > 1e-18 else { return nil }
        let den = simd_dot(n, d) / nn / max(simd_length(d), 1e-18)
        guard abs(den) > 0.05 else { return nil }   // within 3 deg of the plane
        let s = simd_dot(n, a - o) / simd_dot(n, d)
        return s > 0 ? o + s * d : nil
    }

    /// The Delaunay triangulation of `points` (Bowyer and Watson), each triangle as three indices;
    /// as VideoMesh.triangulate, in doubles.
    public static func triangulate(_ points: [SIMD2<Double>]) -> [(Int, Int, Int)] {
        let n = points.count
        guard n >= 3 else { return [] }
        var lo = SIMD2<Double>(repeating: .infinity), hi = SIMD2<Double>(repeating: -.infinity)
        for p in points { lo = simd_min(lo, p); hi = simd_max(hi, p) }
        let span = max(hi.x - lo.x, hi.y - lo.y, 1e-6)
        let mid = (lo + hi) / 2
        // A triangle around everything, its corners numbered n, n + 1, n + 2.
        var all = points
        all.append(SIMD2(mid.x - 20 * span, mid.y - span))
        all.append(SIMD2(mid.x, mid.y + 20 * span))
        all.append(SIMD2(mid.x + 20 * span, mid.y - span))

        struct Triangle { var a: Int, b: Int, c: Int; var centre: SIMD2<Double>; var r2: Double }
        func make(_ a: Int, _ b: Int, _ c: Int) -> Triangle {
            let p = all[a], q = all[b], r = all[c]
            let d = 2 * (p.x * (q.y - r.y) + q.x * (r.y - p.y) + r.x * (p.y - q.y))
            if abs(d) < 1e-18 { return Triangle(a: a, b: b, c: c, centre: p, r2: .infinity) }
            let p2 = simd_length_squared(p), q2 = simd_length_squared(q), r2 = simd_length_squared(r)
            let centre = SIMD2(p2 * (q.y - r.y) + q2 * (r.y - p.y) + r2 * (p.y - q.y),
                               p2 * (r.x - q.x) + q2 * (p.x - r.x) + r2 * (q.x - p.x)) / d
            return Triangle(a: a, b: b, c: c, centre: centre, r2: simd_length_squared(p - centre))
        }

        var triangles = [make(n, n + 1, n + 2)]
        for i in 0..<n {
            let p = all[i]
            var edges: [(Int, Int)] = []
            var kept: [Triangle] = []
            kept.reserveCapacity(triangles.count + 2)
            for t in triangles {
                if simd_length_squared(p - t.centre) < t.r2 {
                    edges.append((t.a, t.b)); edges.append((t.b, t.c)); edges.append((t.c, t.a))
                } else {
                    kept.append(t)
                }
            }
            // The edges of the hole are those that only one of the removed triangles has.
            for (k, e) in edges.enumerated() {
                var shared = false
                for (m, f) in edges.enumerated() where m != k && ((e.0 == f.1 && e.1 == f.0) || (e.0 == f.0 && e.1 == f.1)) {
                    shared = true; break
                }
                if !shared { kept.append(make(e.0, e.1, i)) }
            }
            triangles = kept
        }
        return triangles.compactMap { t in t.a < n && t.b < n && t.c < n ? (t.a, t.b, t.c) : nil }
    }

    /// A point's neighbours in the mesh, each point left out of its own: the plane fitted to the
    /// 3D points of its neighbours (`normal` . x = `offset`, in the frame of the points given),
    /// the depth that plane gives along the point's ray, and how far the neighbours lie off it
    /// (rms, as a share of their mean depth).
    public struct Ring {
        public var normal: V3
        public var offset: Double
        public var predicted: Double
        public var flat: Double
        public var count: Int
    }

    /// For each of `points` (in the picture, x / z and y / z of `camera`, the 3D points in the
    /// camera's frame): its ring of Delaunay neighbours, or nil where it lies on the mesh's edge,
    /// has fewer than 4 neighbours, or its neighbours fail the filters (an edge from the point
    /// longer than `knobs.longestEdge` · `side`, or their depths more than `knobs.depthJump` apart).
    /// The point's own depth takes no part in the filters, so a point far off its surface is still
    /// judged.
    public static func rings(_ points: [SIMD2<Double>], camera: [V3], side: Double, knobs: MeshKnobs) -> [Ring?] {
        let n = points.count
        guard n >= 5, camera.count == n else { return [Ring?](repeating: nil, count: n) }
        var neighbours = [Set<Int>](repeating: [], count: n)
        for t in triangulate(points) {
            neighbours[t.0].insert(t.1); neighbours[t.0].insert(t.2)
            neighbours[t.1].insert(t.0); neighbours[t.1].insert(t.2)
            neighbours[t.2].insert(t.0); neighbours[t.2].insert(t.1)
        }
        let longest = knobs.longestEdge * side
        return (0..<n).map { i -> Ring? in
            let nb = Array(neighbours[i])
            guard nb.count >= 4 else { return nil }
            // Inside the mesh: no gap of half a turn or more between neighbours around the point.
            let angles = nb.map { j -> Double in let d = points[j] - points[i]; return atan2(d.y, d.x) }.sorted()
            var gap = angles[0] + 2 * .pi - angles[angles.count - 1]
            for k in 1..<angles.count { gap = max(gap, angles[k] - angles[k - 1]) }
            guard gap < .pi else { return nil }
            guard nb.allSatisfy({ simd_length(points[$0] - points[i]) <= longest }) else { return nil }
            let z = nb.map { camera[$0].z }
            guard let near = z.min(), let far = z.max(), near > 0, far / near <= knobs.depthJump else { return nil }
            var c = V3(0, 0, 0)
            for j in nb { c += camera[j] }
            c /= Double(nb.count)
            var C = M3(0)
            for j in nb { let d = camera[j] - c; C += M3(columns: (d * d.x, d * d.y, d * d.z)) }
            let normal = symmetricEigen(C).vectors.columns.0
            let offset = simd_dot(normal, c)
            let ray = V3(points[i].x, points[i].y, 1)
            let den = simd_dot(normal, ray)
            guard abs(den) > 0.05 * simd_length(ray) else { return nil }
            let predicted = offset / den
            guard predicted > 0 else { return nil }
            var sq = 0.0
            for j in nb { let e = simd_dot(normal, camera[j]) - offset; sq += e * e }
            let mean = z.reduce(0, +) / Double(z.count)
            return Ring(normal: normal, offset: offset, predicted: predicted, flat: (sq / Double(nb.count)).squareRoot() / mean,
                        count: nb.count)
        }
    }

    /// The kept triangles between `points` (in the picture) whose depths along the camera's axis
    /// are `depths`, in a picture whose shorter side is `side` (units of the points).
    public static func facets(_ points: [SIMD2<Double>], depths: [Double], side: Double, knobs: MeshKnobs) -> [(Int, Int, Int)] {
        guard points.count >= 3, points.count == depths.count else { return [] }
        return triangulate(points).filter { t in
            shape(points[t.0], points[t.1], points[t.2], depths: (depths[t.0], depths[t.1], depths[t.2])).kept(knobs, side: side)
        }
    }
}
