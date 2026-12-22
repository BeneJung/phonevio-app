//
//  DenseCloud.swift
//  PhoneVIO result page
//
//  A denser map for display, filled in from the mesh between the map's points (VideoMesh.swift),
//  camera only, in the spirit of FLaME (Greene and Roy, "FLaME: Fast Lightweight Mesh Estimation
//  using Variational Smoothing on Delaunay Graphs", ICCV 2017), without its smoothing: at moments
//  spread over the recording the map's points are put into the picture, joined into triangles
//  there, and each triangle that is kept is filled with points on a small grid, their place and
//  colour blended from its three corners. That is exact for a flat patch; a bumpy surface comes
//  out as flat facets. All points, filled and measured, are then merged on a grid of cells
//  (2 cm on a metric map), so moments that see the same place do not pile points up.
//
//  Nothing is measured anew: the filled points only show the surface the mesh assumes. How far
//  off that surface is can be told by points kept out: a tenth of the points seen at a moment is
//  left out of its mesh, and the depth the mesh gives where each of them lies is compared with
//  its own (`Result.heldOutError`).
//
//  Only for display and map_dense.ply: nothing of the estimate is read back from it.
//

import CoreGraphics
import simd

enum DenseCloud {
    struct Result {
        var points: [SIMD3<Float>] = []
        var colors: [SIMD3<UInt8>] = []     // one per point, or none if the map had no colours
        var measured = 0                    // points of the map that went in
        var moments = 0                     // moments whose mesh was filled
        var cell = 0.0                      // side of the merging grid, in the map's units
        /// Median of |depth the mesh gives − own depth| / own depth over the points kept out, nil if too few.
        var heldOutError: Double?
        var heldOut = 0
        var seconds = 0.0
    }

    /// A camera at one moment: world <- camera, and its intrinsics in pixels of the stored video.
    struct View {
        var p: V3
        var q: simd_quatd
        var fx: Double, fy: Double, cx: Double, cy: Double
    }

    /// Points of the map used for one moment's mesh at most (as many as the video card's mesh).
    static let perMoment = 600
    /// Moments filled at most, spread evenly over the recording.
    static let maxMoments = 40
    /// Grid steps along a triangle's longest edge at most.
    static let maxSteps = 12
    /// Points given at most; past it every so many cells is left out, evenly over the map.
    static let maxPoints = 200_000

    /// The denser cloud from the map's `points` (and their `colors`, if one each) seen by `views`.
    /// `metric`: the map is in metres, so the grid's cells are 2 cm; otherwise a hundredth of the
    /// median depth seen.
    static func build(points: [SIMD3<Float>], colors: [SIMD3<UInt8>], views all: [View], metric: Bool) -> Result {
        let start = CFAbsoluteTimeGetCurrent()
        var out = Result()
        guard points.count >= 3, !all.isEmpty else { return out }
        let coloured = colors.count == points.count
        let world = points.map { V3($0) }
        let colour = coloured ? colors.map { SIMD3<Double>(Double($0.x), Double($0.y), Double($0.z)) } : []
        let views = stride(from: 0, to: all.count, by: max(1, all.count / maxMoments)).map { all[$0] }
        let stride0 = max(1, world.count / 8000)

        // The grid's cells: on a metric map 2 cm, else a hundredth of the depth first seen.
        var grid = Grid(cell: metric ? 0.02 : 0)
        for (i, p) in world.enumerated() where grid.cell > 0 { grid.add(p, coloured ? colour[i] : nil) }
        var errors: [Double] = []
        var depthsSeen: [Double] = []
        for view in views where view.fx > 0 && view.fy > 0 && view.cx > 0 && view.cy > 0 {
            // The picture is about twice the principal point large.
            let size = CGSize(width: 2 * view.cx, height: 2 * view.cy)
            let back = view.q.inverse
            var visible: [(index: Int, at: CGPoint, depth: Double)] = []
            var i = 0
            while i < world.count {
                let c = back.act(world[i] - view.p)
                if c.z > 0.05 {
                    let u = view.fx * c.x / c.z + view.cx, v = view.fy * c.y / c.z + view.cy
                    if u >= 0, u <= Double(size.width), v >= 0, v <= Double(size.height) {
                        visible.append((i, CGPoint(x: u, y: v), c.z))
                    }
                }
                i += stride0
            }
            guard visible.count >= 10 else { continue }
            // Spread over all that is seen, not the first ones of the map.
            if visible.count > perMoment {
                visible = (0..<perMoment).map { visible[$0 * visible.count / perMoment] }
            }
            let seen = visible.map(\.index), at = visible.map(\.at), depth = visible.map(\.depth)
            out.moments += 1
            depthsSeen.append(depth.sorted()[depth.count / 2])
            if grid.cell == 0 {
                grid.cell = max(depthsSeen[0] / 100, 1e-6)
                for (i, p) in world.enumerated() { grid.add(p, coloured ? colour[i] : nil) }
            }

            // How far off the mesh is: a tenth of the points kept out of a second mesh.
            let kept = seen.indices.filter { $0 % 10 != 0 }
            let facetsOut = VideoMesh.facets(kept.map { at[$0] }, depths: kept.map { depth[$0] }, size: size)
            if !facetsOut.isEmpty {
                for h in seen.indices where h % 10 == 0 {
                    for f in facetsOut {
                        let a = kept[f.a], b = kept[f.b], c = kept[f.c]
                        guard let w = barycentric(at[h], at[a], at[b], at[c]) else { continue }
                        // Depth is not linear in the picture; its inverse is, on a flat patch.
                        let inverse = w.x / depth[a] + w.y / depth[b] + w.z / depth[c]
                        if inverse > 0 { errors.append(abs(1 / inverse - depth[h]) / depth[h]) }
                        break
                    }
                }
            }

            // The fill, from the mesh of all points seen.
            for f in VideoMesh.facets(at, depths: depth, size: size) {
                let a = seen[f.a], b = seen[f.b], c = seen[f.c]
                let pa = world[a], pb = world[b], pc = world[c]
                let longest = max(simd_length(pb - pa), simd_length(pc - pb), simd_length(pa - pc))
                let n = min(maxSteps, max(1, Int((longest / grid.cell).rounded(.up))))
                filledTriangle(steps: n) { wa, wb, wc in
                    grid.add(wa * pa + wb * pb + wc * pc, coloured ? wa * colour[a] + wb * colour[b] + wc * colour[c] : nil)
                }
            }
        }

        var merged = grid.means(coloured: coloured)
        if merged.points.count > maxPoints {
            let n = merged.points.count
            let keep = (0..<maxPoints).map { $0 * n / maxPoints }
            merged.points = keep.map { merged.points[$0] }
            if coloured { merged.colors = keep.map { merged.colors[$0] } }
        }
        out.points = merged.points
        out.colors = merged.colors
        out.measured = world.count
        out.cell = grid.cell
        out.heldOut = errors.count
        if errors.count >= 20 { out.heldOutError = errors.sorted()[errors.count / 2] }
        out.seconds = CFAbsoluteTimeGetCurrent() - start
        return out
    }

    /// Calls `add` with the weights of the corners at the points of a grid of `steps` inside a
    /// triangle, the corners themselves left out (they are measured points).
    private static func filledTriangle(steps n: Int, add: (Double, Double, Double) -> Void) {
        guard n >= 2 else { return }
        for i in 0...n {
            for j in 0...(n - i) {
                let k = n - i - j
                if i == n || j == n || k == n { continue }
                add(Double(i) / Double(n), Double(j) / Double(n), Double(k) / Double(n))
            }
        }
    }

    /// Weights of a, b and c for p if p lies in the triangle, else nil.
    private static func barycentric(_ p: CGPoint, _ a: CGPoint, _ b: CGPoint, _ c: CGPoint) -> SIMD3<Double>? {
        let d = Double((b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y))
        guard abs(d) > 1e-12 else { return nil }
        let wa = Double((b.y - c.y) * (p.x - c.x) + (c.x - b.x) * (p.y - c.y)) / d
        let wb = Double((c.y - a.y) * (p.x - c.x) + (a.x - c.x) * (p.y - c.y)) / d
        let wc = 1 - wa - wb
        guard wa >= 0, wb >= 0, wc >= 0 else { return nil }
        return SIMD3(wa, wb, wc)
    }

    /// Points summed per cell of a grid `cell` large: their mean place and colour.
    private struct Grid {
        struct Sum { var p = V3(0, 0, 0); var c = SIMD3<Double>(0, 0, 0); var n = 0.0 }
        var cell: Double
        var cells: [Int: Sum] = [:]

        mutating func add(_ p: V3, _ c: SIMD3<Double>?) {
            // The cell's three numbers in one, 21 bits each (a million cells along each axis).
            func bits(_ x: Double) -> Int { (Int(clamping: Int64((x / cell).rounded(.down))) & 0x1F_FFFF) }
            let key = bits(p.x) | bits(p.y) << 21 | bits(p.z) << 42
            var s = cells[key] ?? Sum()
            s.p += p
            s.n += 1
            if let c = c { s.c += c }
            cells[key] = s
        }

        func means(coloured: Bool) -> (points: [SIMD3<Float>], colors: [SIMD3<UInt8>]) {
            var outP: [SIMD3<Float>] = [], outC: [SIMD3<UInt8>] = []
            outP.reserveCapacity(cells.count)
            for s in cells.values {
                outP.append(SIMD3<Float>(s.p / s.n))
                if coloured {
                    let c = (s.c / s.n).rounded(.toNearestOrAwayFromZero)
                    outC.append(SIMD3<UInt8>(UInt8(clamping: Int(c.x)), UInt8(clamping: Int(c.y)), UInt8(clamping: Int(c.z))))
                }
            }
            return (outP, outC)
        }
    }
}
