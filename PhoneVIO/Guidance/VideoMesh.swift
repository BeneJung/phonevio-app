//
//  VideoMesh.swift
//  PhoneVIO result page
//
//  A surface between the map's points where the video shows them: the points as seen in the
//  picture are joined by a Delaunay triangulation (of all ways to join them into triangles, the
//  one whose smallest angle is largest), as in the facets of Delaune et al., "Range-Visual-Inertial
//  Odometry", RA-L 2021, and Teixeira and Chli, "Real-time mesh-based scene estimation for aerial
//  inspection", IROS 2016. Triangles that are most likely not one surface are left out: very long
//  edges, a large jump in depth between their corners, or a very narrow shape.
//
//  Used by the result page's dense points (DenseCloud.swift); not drawn on the video in this
//  version. Only for display: nothing of the estimate is read back from it.
//

import CoreGraphics

enum VideoMesh {
    /// One triangle of the mesh: its corners (indices into the points given) and its mean depth.
    struct Facet {
        var a: Int, b: Int, c: Int
        var depth: Double
    }

    /// Longest edge kept, as a share of the picture's shorter side.
    static let longestEdge: CGFloat = 0.3
    /// Largest ratio of the farthest to the nearest corner's depth kept.
    static let depthJump = 1.6
    /// Smallest angle of a triangle kept, in degrees.
    static let narrowest: CGFloat = 8

    /// The triangles kept between `points` (places in the picture, any unit) whose depths along the
    /// camera's axis are `depths`, in a picture `size` large.
    static func facets(_ points: [CGPoint], depths: [Double], size: CGSize) -> [Facet] {
        guard points.count >= 3, points.count == depths.count else { return [] }
        let longest = longestEdge * min(size.width, size.height)
        let sinNarrowest = sin(narrowest * .pi / 180)
        var out: [Facet] = []
        for t in triangulate(points) {
            let p = points[t.0], q = points[t.1], r = points[t.2]
            let ab = distance(p, q), bc = distance(q, r), ca = distance(r, p)
            let edge = max(ab, bc, ca)
            if edge > longest || edge <= 0 { continue }
            // The smallest angle lies opposite the shortest edge: sin = 2 · area / (the two others).
            let area = abs((q.x - p.x) * (r.y - p.y) - (r.x - p.x) * (q.y - p.y)) / 2
            let shortest = min(ab, bc, ca)
            let others = (ab * bc * ca) / shortest
            if 2 * area / others < sinNarrowest { continue }
            let d = [depths[t.0], depths[t.1], depths[t.2]]
            guard let near = d.min(), let far = d.max(), near > 0, far / near <= depthJump else { continue }
            out.append(Facet(a: t.0, b: t.1, c: t.2, depth: (d[0] + d[1] + d[2]) / 3))
        }
        return out
    }

    /// The Delaunay triangulation of `points` (Bowyer and Watson): each triangle as three indices.
    /// Some hundred points take well under a millisecond.
    static func triangulate(_ points: [CGPoint]) -> [(Int, Int, Int)] {
        let n = points.count
        guard n >= 3 else { return [] }
        var minX = CGFloat.infinity, minY = CGFloat.infinity, maxX = -CGFloat.infinity, maxY = -CGFloat.infinity
        for p in points { minX = min(minX, p.x); minY = min(minY, p.y); maxX = max(maxX, p.x); maxY = max(maxY, p.y) }
        let span = max(maxX - minX, maxY - minY, 1e-6)
        let mid = CGPoint(x: (minX + maxX) / 2, y: (minY + maxY) / 2)
        // A triangle around everything, its corners numbered n, n + 1, n + 2.
        var all = points
        all.append(CGPoint(x: mid.x - 20 * span, y: mid.y - span))
        all.append(CGPoint(x: mid.x, y: mid.y + 20 * span))
        all.append(CGPoint(x: mid.x + 20 * span, y: mid.y - span))

        struct Triangle { var a: Int, b: Int, c: Int; var centre: CGPoint; var r2: CGFloat }
        func make(_ a: Int, _ b: Int, _ c: Int) -> Triangle {
            let p = all[a], q = all[b], r = all[c]
            let d = 2 * (p.x * (q.y - r.y) + q.x * (r.y - p.y) + r.x * (p.y - q.y))
            if abs(d) < 1e-12 { return Triangle(a: a, b: b, c: c, centre: p, r2: .infinity) }
            let p2 = p.x * p.x + p.y * p.y, q2 = q.x * q.x + q.y * q.y, r2 = r.x * r.x + r.y * r.y
            let centre = CGPoint(x: (p2 * (q.y - r.y) + q2 * (r.y - p.y) + r2 * (p.y - q.y)) / d,
                                 y: (p2 * (r.x - q.x) + q2 * (p.x - r.x) + r2 * (q.x - p.x)) / d)
            let dx = p.x - centre.x, dy = p.y - centre.y
            return Triangle(a: a, b: b, c: c, centre: centre, r2: dx * dx + dy * dy)
        }

        var triangles = [make(n, n + 1, n + 2)]
        for i in 0..<n {
            let p = all[i]
            var edges: [(Int, Int)] = []
            var kept: [Triangle] = []
            kept.reserveCapacity(triangles.count + 2)
            for t in triangles {
                let dx = p.x - t.centre.x, dy = p.y - t.centre.y
                if dx * dx + dy * dy < t.r2 {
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

    private static func distance(_ p: CGPoint, _ q: CGPoint) -> CGFloat {
        let dx = p.x - q.x, dy = p.y - q.y
        return (dx * dx + dy * dy).squareRoot()
    }
}
