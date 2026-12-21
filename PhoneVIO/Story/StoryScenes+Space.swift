//
//  StoryScenes+Space.swift
//  PhoneVIO
//
//  The 3D view: the room and the walking phone (chapter 1), the path without a scale (4),
//  metres and gravity (5), the fit over everything (6), the place seen twice (7) and the
//  result (9). The map and the path are drawn in one version or between two: `scale` is the
//  size they are drawn at about the room's centre (0.6 before the accelerometer gives metres),
//  `drift` the share of the designed drift left in them (1, then 0.35 after the fit, 0.04
//  after loop closing).
//

import SwiftUI
import simd

extension StoryStage {
    /// What of the map and the path is there, and how it is drawn.
    struct SpaceState {
        var picture: Double = 0        // the newest picture of the path (fractional)
        var scale: Double = 1
        var drift: Double = 1
        var round = -1                 // the fit's round being shown, -1 none
    }

    static func odometryPlace(_ X: SIMD3<Double>, scale: Double) -> SIMD3<Double> {
        StoryWorld.centre + scale * (X - StoryWorld.centre)
    }

    // MARK: Chapter 4's pictures

    /// Chapter 4's newest picture at `tau`: 0 to k0 while turning on the spot, k0 still, slow to
    /// k0 + 45, fast to the end.
    static func odometryPicture(_ tau: Double, _ w: StoryWorld) -> Double {
        let k0 = Double(w.k0), last = Double(w.count - 1)
        if tau < 3 { return k0 * tau / 3 }
        if tau < 6 { return k0 }
        if tau < 10 { return k0 + 45 * (tau - 6) / 4 }
        if tau < 14.5 { return k0 + 45 + (last - k0 - 45) * (tau - 10) / 4.5 }
        return last
    }

    /// The chapter time at which chapter 4 reaches picture k (inverse of `odometryPicture`).
    static func odometryTime(_ k: Int, _ w: StoryWorld) -> Double {
        let k0 = Double(w.k0), last = Double(w.count - 1), x = Double(k)
        if x <= k0 { return 3 * x / max(k0, 1) }
        if x <= k0 + 45 { return 6 + 4 * (x - k0) / 45 }
        return 10 + 4.5 * (x - k0 - 45) / (last - k0 - 45)
    }

    /// Progress of a fit shown in rounds: each round's start springs the share on to its target.
    static func rounds(_ tau: Double, starts: [Double], targets: [Double]) -> (share: Double, round: Int) {
        var share = 0.0, round = -1
        for (i, s) in starts.enumerated() where tau >= s {
            let before = i == 0 ? 0 : targets[i - 1]
            share = before + (targets[i] - before) * StoryDraw.spring(tau - s, w: 6)
            round = i
        }
        return (share, round)
    }

    static func spaceState(_ f: StoryFrame) -> SpaceState {
        let w = f.world, last = Double(w.count - 1)
        var s = SpaceState(picture: last, scale: 1, drift: StoryPathVersion.closed.drift)
        switch f.c {
        case 3:
            s.picture = odometryPicture(f.tau, w); s.scale = StoryWorld.unitScale; s.drift = 1
        case 4:
            s.scale = StoryWorld.unitScale + (1 - StoryWorld.unitScale) * StoryDraw.spring(f.tau - 5, w: 6); s.drift = 1
        case 5:
            let r = rounds(f.tau, starts: [2, 4, 6, 8], targets: [0.55, 0.85, 0.96, 1.0])
            s.drift = 1 - r.share * (1 - StoryPathVersion.fitted.drift); s.round = r.round
        case 6:
            let r = rounds(f.tau, starts: [7, 8.75], targets: [0.6, 1.0])
            s.drift = StoryPathVersion.fitted.drift + r.share * (StoryPathVersion.closed.drift - StoryPathVersion.fitted.drift)
            s.round = r.round
        default: break
        }
        return s
    }

    /// Where picture k's camera is drawn: before the map starts the odometry holds the first position.
    static func cameraPlace(_ k: Int, _ w: StoryWorld, _ s: SpaceState) -> SIMD3<Double> {
        let j = k < w.k0 ? 0 : k
        return odometryPlace(w.pathPoint(j, drift: s.drift), scale: s.scale)
    }

    static func pointPlace(_ id: Int, _ w: StoryWorld, _ s: SpaceState) -> SIMD3<Double> {
        odometryPlace(w.mapPoint(id, drift: s.drift), scale: s.scale)
    }

    // MARK: The 3D view

    static func drawSpace(_ pen: StoryPen, _ f: StoryFrame) {
        let w = f.world, pr = f.projector
        if f.c <= 2 {
            room(pen, pr, opacity: f.c == 0 ? StoryDraw.clamp(f.tau) : 1, points: w, pointOpacity: 0.25)
            walkingPhone(pen, f)
            return
        }
        room(pen, pr, opacity: 0.55, points: nil, gridOpacity: 0.05)
        let s = spaceState(f)
        if f.c == 4 { metreGrid(pen, pr, opacity: StoryDraw.clamp((f.tau - 5.4) / 1.2)) }
        if f.c >= 5 { metreGrid(pen, pr, opacity: f.c == 8 ? 1 : 0.8) }
        mapPoints(pen, f, s)
        path(pen, f, s)
        switch f.c {
        case 3: odometryBeats(pen, f, s)
        case 4: metresBeats(pen, f, s)
        case 5: fitBeats(pen, f, s)
        case 6: loopBeats(pen, f, s)
        case 8: resultBeats(pen, f, s)
        default: break
        }
    }

    // MARK: Chapter 1

    static func walkingPhone(_ pen: StoryPen, _ f: StoryFrame) {
        guard f.c == 0 else {
            if f.c == 1 { phone(pen, f, picture: 90, opacity: 1) }
            return
        }
        let o = StoryDraw.clamp((f.tau - 1) / 0.4)
        let k = walkPicture(f.tau)
        let w = f.world
        // The trail of the walk so far, faint.
        let trail = (0...Int(k)).compactMap { f.projector.point(w.position[$0]) }
        pen.polyline(trail, StoryColour.ink, width: 1, opacity: 0.25 * o, dash: [2, 3])
        phone(pen, f, picture: k, opacity: o)
    }

    /// A phone: a frustum with a rounded body behind it, at picture k (fractional).
    static func phone(_ pen: StoryPen, _ f: StoryFrame, picture k: Double, opacity o: Double) {
        let w = f.world
        let i = min(w.count - 1, Int(k)), j = min(w.count - 1, i + 1), u = k - Double(i)
        let p = w.position[i] + (w.position[j] - w.position[i]) * u
        let R = u < 0.5 ? w.rotation[i] : w.rotation[j]
        let pr = f.projector
        let body = [(-1.0, -0.55), (1.0, -0.55), (1.0, 0.55), (-1.0, 0.55)].compactMap { (x, y) in pr.point(p + R * SIMD3(0.09 * x, 0.09 * y, -0.01)) }
        if body.count == 4 {
            var b = Path()
            b.addLines(body); b.closeSubpath()
            pen.ctx.fill(b, with: .color(StoryColour.ink.opacity(0.85 * o)))
        }
        pen.frustum(p, R, size: 0.45, projector: pr, colour: StoryColour.ink, opacity: 0.9 * o)
    }

    // MARK: Map and path

    static func mapPoints(_ pen: StoryPen, _ f: StoryFrame, _ s: SpaceState) {
        let w = f.world, pr = f.projector
        let k = Int(s.picture)
        // Chapter 9: a wave from the start of the walk gives every point its colour.
        let wave = f.c == 8 ? StoryDraw.clamp(f.tau / 2) * Double(w.count + 60) : -1
        var rank = 0
        for id in 0..<w.points.count {
            let b = w.born[id]
            guard b >= 0, b <= k else { continue }
            let r = w.rejected[id]
            var colour = StoryColour.ink
            var opacity = 0.8
            var radius = 1.5
            if f.c == 3 {
                // Entrances: at the picture the point was born in; the first map's points staggered.
                var appear = odometryTime(b, w)
                if b == w.k0 { appear = 4.6 + min(1.3, 0.01 * Double(rank)); rank += 1 }
                if f.tau < appear { continue }
                let e = StoryDraw.entrance(f.tau - appear)
                opacity *= e.opacity; radius *= e.scale
                if r >= 0 {
                    let gone = odometryTime(r, w)
                    if f.tau >= gone {
                        let x = (f.tau - gone) / 0.6
                        if x >= 1 { continue }
                        colour = StoryColour.danger; radius = 2.6 * (1 - 0.6 * x); opacity = 1 - x
                    }
                }
            } else if r >= 0 {
                continue
            }
            if wave >= 0 {
                let c = StoryDraw.clamp((wave - Double(b)) / 40)
                if c > 0 {
                    let sc = w.colours[id] * c + SIMD3(0.957, 0.945, 0.918) * (1 - c)
                    colour = StoryColour.colour(sc)
                    opacity = 0.8 + 0.15 * c
                }
            }
            guard let (p, d) = pr.project(pointPlace(id, w, s)) else { continue }
            // Near points a little smaller in the last chapter, so edges stay lines and not blobs.
            let size = f.c == 8 ? max(0.7, min(1.2, 6 / d)) : max(0.7, min(1.4, 8 / d))
            pen.dot(p, radius: radius * size, colour, opacity: opacity)
        }
    }

    /// Our VIO's path up to the newest picture, in the result map's colour.
    static func path(_ pen: StoryPen, _ f: StoryFrame, _ s: SpaceState) {
        let w = f.world, pr = f.projector
        let k = Int(s.picture)
        guard k >= w.k0 else { return }
        var pts: [CGPoint] = []
        pts.reserveCapacity(k + 1)
        for j in w.k0...k { if let p = pr.point(cameraPlace(j, w, s)) { pts.append(p) } }
        let thick = f.c == 8 ? 2 + 1.5 * StoryDraw.ease(f.tau / 2) : 2
        pen.polyline(pts, StoryColour.own, width: thick, opacity: 0.95)
    }

    // MARK: Chapter 4: a path without a scale

    /// The two points whose triangles show the first step: placed with the first map, far apart in direction.
    static func stepPoints(_ w: StoryWorld) -> (Int, Int)? {
        let shared = w.trackIDs[w.k0].map(Int.init).filter { w.born[$0] == w.k0 && w.firstSeen[$0] == 0 }
        guard shared.count >= 2 else { return nil }
        let p = w.position[0]
        var best = (shared[0], shared[1]), bestAngle = -1.0
        for a in shared.prefix(60) {
            for b in shared.prefix(60) where a < b {
                let x = StoryWorld.angle(w.points[a] - p, w.points[b] - p)
                if x > bestAngle && x < 30 { bestAngle = x; best = (a, b) }
            }
        }
        return best
    }

    static func odometryBeats(_ pen: StoryPen, _ f: StoryFrame, _ s: SpaceState) {
        let w = f.world, pr = f.projector, tau = f.tau
        let od = RecordingPassConfig().odometry
        let k = Int(s.picture)
        let p0 = cameraPlace(0, w, s), p1 = cameraPlace(w.k0, w, s)
        // Keyframes, small and solid; the last `window` brighter.
        let kfs = w.keyframes.filter { $0 >= w.k0 && $0 <= k }
        for (i, kf) in kfs.enumerated() {
            let recent = i >= kfs.count - od.window
            pen.frustum(cameraPlace(kf, w, s), w.rotation[kf], size: tau < 6 ? 0.03 : 0.1, projector: pr, colour: StoryColour.ink,
                        opacity: recent ? 0.7 : 0.1, filled: recent, width: 0.7)
        }
        // The current camera.
        let pk = cameraPlace(k, w, s)
        pen.frustum(pk, w.rotation[k], size: tau < 6 ? 0.04 : 0.2, projector: pr, colour: StoryColour.ink, opacity: 1, width: 1.3)

        // 0 to 3 s: turning on the spot, as the gyro says; twelve rays; the parallax gauge.
        let fan = StoryDraw.envelope(tau, 0.3, 3.4)
        if fan > 0, let c = pr.point(p0) {
            let ids = w.trackIDs[k].enumerated().filter { w.trackSince[k][$0.offset] == 0 }.map { Int($0.element) }
            for (n, id) in ids.enumerated() where n % max(1, ids.count / 12) == 0 && n / max(1, ids.count / 12) < 12 {
                let X = odometryPlace(w.points[id], scale: s.scale)
                if let q = pr.point(p0 + 0.55 * (X - p0)) { pen.line(c, q, StoryColour.ink, width: 0.9, opacity: 0.6 * fan) }
            }
            pen.tag("turning: from the gyro", at: CGPoint(x: c.x, y: c.y + 26), anchor: .top, size: 11, opacity: fan, edge: StoryColour.gyro,
                    within: f.bounds)
        }
        let gauge = StoryDraw.envelope(tau, 0.3, 4.2)
        if gauge > 0 {
            var angles: [Double] = []
            for (n, id) in w.trackIDs[k].enumerated() where w.trackSince[k][n] == 0 {
                let X = w.points[Int(id)]
                angles.append(StoryWorld.angle(X - w.position[0], X - w.position[k]))
            }
            let m = angles.isEmpty ? 0 : median(angles)
            pen.gauge(centre: CGPoint(x: 52, y: 60), radius: 28, value: m / od.initParallaxDeg,
                      label: String(format: "%.1f° of %@°", m, storyNumber(od.initParallaxDeg)), colour: StoryColour.ink, opacity: gauge)
        }
        // 3 to 6 s: the first step from two thin triangles; the second camera; the first map.
        let tri = StoryDraw.envelope(tau, 3, 6.6)
        if tri > 0, let (a, b) = stepPoints(w), let c0 = pr.point(p0), let c1 = pr.point(p1) {
            for id in [a, b] {
                let X = odometryPlace(w.points[id], scale: s.scale)
                guard let x = pr.point(p0 + 0.6 * (X - p0)), let y = pr.point(p1 + 0.6 * (X - p1)) else { continue }
                var t = Path()
                t.move(to: c0); t.addLine(to: x); t.addLine(to: y); t.addLine(to: c1); t.closeSubpath()
                pen.ctx.fill(t, with: .color(StoryColour.ink.opacity(0.12 * tri)))
                pen.line(c0, x, StoryColour.ink, width: 1.2, opacity: 0.9 * tri)
                pen.line(c1, y, StoryColour.ink, width: 1.2, opacity: 0.9 * tri * StoryDraw.clamp((tau - 3.6) / 0.3))
            }
            // The two planes meet along the step.
            let dir = p1 - p0
            if let e = pr.point(p1 + 0.9 * dir) {
                pen.arrow(c0, e, StoryColour.gyro, width: 2, opacity: tri * StoryDraw.clamp((tau - 3.4) / 0.4), head: 8)
            }
            let second = StoryDraw.clamp((tau - 3.9) / 0.3)
            pen.frustum(p1, w.rotation[w.k0], size: 0.04, projector: pr, colour: StoryColour.ink, opacity: second, width: 1.3)
            pen.tag("first step = 1 unit", at: CGPoint(x: (c0.x + c1.x) / 2, y: max(c0.y, c1.y) + 22), anchor: .top, size: 11,
                    opacity: tri * StoryDraw.clamp((tau - 4.1) / 0.3), within: f.bounds)
        }
        let cross = StoryDraw.envelope(tau, 4.5, 6.4)
        if cross > 0, let c0 = pr.point(p0), let c1 = pr.point(p1) {
            var rays = Path()
            for id in w.trackIDs[w.k0].map(Int.init) where w.born[id] == w.k0 && w.firstSeen[id] == 0 {
                guard let x = pr.point(odometryPlace(w.points[id], scale: s.scale)) else { continue }
                rays.move(to: c0); rays.addLine(to: x); rays.move(to: c1); rays.addLine(to: x)
            }
            pen.ctx.stroke(rays, with: .color(StoryColour.ink.opacity(0.07 * cross)), lineWidth: 0.6)
            pen.tag("$!d × (!X − !p) = !0$", at: CGPoint(x: f.size.width / 2, y: 18), anchor: .top, size: 13, opacity: cross)
        }
        // The ruler on the first step.
        let ruler = StoryDraw.envelope(tau, 6.4, 16.0, fade: 0.4)
        if ruler > 0, let c0 = pr.point(p0), let c1 = pr.point(p1) {
            pen.line(c0, c1, StoryColour.ink, width: 2.5, opacity: ruler)
            let unknown = StoryDraw.clamp((tau - 14.5) / 0.4)
            pen.tag(unknown > 0.5 ? "1 unit = ? m" : "1 unit", at: CGPoint(x: (c0.x + c1.x) / 2, y: (c0.y + c1.y) / 2 - 10), anchor: .bottom,
                    size: 11, opacity: ruler, within: f.bounds)
        }
        // 6 to 10 s: each picture pinned by two map points; how many agree; the points per cell; the gyro's bias.
        let slow = StoryDraw.envelope(tau, 6, 10.2)
        if slow > 0, let c = pr.point(pk) {
            let placed = w.trackIDs[k].map(Int.init).filter { w.isPlaced($0, at: k) }
            if placed.count >= 2 {
                let a = placed[(k * 7) % placed.count], b = placed[(k * 13 + placed.count / 2) % placed.count]
                for id in [a, b] {
                    if let x = pr.point(pointPlace(id, w, s)) { pen.glow(x, radius: 2.4, StoryColour.ink); pen.line(c, x, StoryColour.ink, width: 1.4, opacity: slow) }
                }
            }
            pen.tag("\(placed.count) points agree", at: CGPoint(x: c.x, y: c.y + 24), anchor: .top, size: 11, opacity: slow, within: f.bounds)
        }
        let bias = StoryDraw.envelope(tau, 6, 14.5)
        if bias > 0 {
            var v = 0.5
            for j in 0..<max(0, k - w.k0) { v += 0.05 * (StoryDraw.hash(j, 5) - 0.5) - 0.02 * (v - 0.55) }
            pen.gauge(centre: CGPoint(x: 52, y: 60), radius: 28, value: v, label: "gyro bias", colour: StoryColour.gyro, opacity: bias)
        }
        // 14.5 to 16: the end does not meet the start.
        let gap = StoryDraw.clamp((tau - 14.5) / 0.3) * StoryDraw.clamp((16 - tau) / 0.4)
        if gap > 0, let e = pr.point(cameraPlace(w.count - 1, w, s)), let b = pr.point(cameraPlace(w.loopPairs.first?.a ?? 0, w, s)) {
            let pulse = 0.55 + 0.45 * sin(2 * .pi * (tau - 14.5) * 1.5)
            pen.line(e, b, StoryColour.danger, width: 2, opacity: gap * pulse, dash: [4, 3])
            pen.glow(e, radius: 3, StoryColour.danger, opacity: gap * pulse)
        }
    }

    /// Chapter 4's picture inset: the points of the newest picture, those with a place brighter;
    /// from 8 to 9.5 s the cells, with at most `perCell` counted in each.
    static func insetPicture(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect) {
        let w = f.world, s = spaceState(f)
        let k = Int(s.picture)
        let od = RecordingPassConfig().odometry
        let cells = StoryDraw.envelope(f.tau, 8, 9.6)
        let cell = od.cellSize * StoryWorld.focal
        var counted: [Int: Int] = [:]
        for (i, id) in w.trackIDs[k].enumerated() {
            let uv = w.trackPixels[k][i]
            let placed = w.isPlaced(Int(id), at: k)
            var o = placed ? 0.95 : 0.35
            var r = placed ? 1.6 : 1.1
            if cells > 0 && placed {
                let key = Int(uv.x / cell) * 100 + Int(uv.y / cell)
                let n = counted[key, default: 0]
                counted[key] = n + 1
                if n < od.perCell { r = 2.2 } else { o = 0.35 + 0.6 * (1 - cells) }
            }
            pen.dot(f.px(uv, rect), radius: r, StoryColour.ink, opacity: o)
        }
        if cells > 0 {
            var g = Path()
            var x = 0.0
            while x <= StoryWorld.width { let a = f.px(SIMD2(x, 0), rect), b = f.px(SIMD2(x, StoryWorld.height), rect); g.move(to: a); g.addLine(to: b); x += cell }
            var y = 0.0
            while y <= StoryWorld.height { let a = f.px(SIMD2(0, y), rect), b = f.px(SIMD2(StoryWorld.width, y), rect); g.move(to: a); g.addLine(to: b); y += cell }
            pen.ctx.stroke(g, with: .color(StoryColour.gyro.opacity(0.5 * cells)), lineWidth: 0.6)
        }
    }

    static func insetOverlay(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect) {
        let od = RecordingPassConfig().odometry
        let cells = StoryDraw.envelope(f.tau, 8, 9.6)
        pen.tag("at most \(od.perCell) counted per cell", at: CGPoint(x: rect.midX, y: rect.maxY + 6), anchor: .top, size: 10,
                opacity: cells, edge: StoryColour.gyro, within: f.bounds)
        pen.text("picture \(Int(spaceState(f).picture))", at: CGPoint(x: rect.minX + 6, y: rect.minY + 5), anchor: .topLeading, size: 9,
                 weight: .semibold, opacity: 0.6)
    }

    // MARK: Chapter 5: metres and gravity

    static func metresBeats(_ pen: StoryPen, _ f: StoryFrame, _ s: SpaceState) {
        let w = f.world, pr = f.projector, tau = f.tau
        let align = RecordingPassConfig().align
        let last = w.count - 1
        let pk = cameraPlace(last, w, s)
        pen.frustum(pk, w.rotation[last], size: 0.22, projector: pr, colour: StoryColour.ink, opacity: 1, width: 1.3)
        // Stencils of three pictures sweeping along the path; the path's bend (white) and the accelerometer's (mint).
        let stencil = StoryDraw.envelope(tau, 0.2, 5.2)
        if stencil > 0 {
            let spans = align.spans
            let span = tau < 1.25 || spans.count < 2 ? spans[0] : spans[1]
            let h = Int((span * 30).rounded())
            let gain = 4.0
            let dial = StoryDraw.ease((tau - 2.5) / 2.3)
            let drawnScale = StoryWorld.unitScale + (1 - StoryWorld.unitScale) * dial
            for j in 0..<3 {
                let centre = h + Int(Double(j) * 200 + tau * 70) % (w.count - 2 * h - 1)
                let a = centre - h, b = centre + h
                let pa = cameraPlace(a, w, s), pc = cameraPlace(centre, w, s), pb = cameraPlace(b, w, s)
                for q in [pa, pc, pb] { if let x = pr.point(q) { pen.glow(x, radius: 2.6, StoryColour.ink, opacity: stencil) } }
                if let x = pr.point(pa), let y = pr.point(pb), let z = pr.point(pc) {
                    pen.polyline([x, z, y], StoryColour.ink, width: 1, opacity: 0.5 * stencil)
                }
                // The bend in the odometry's units, drawn at the scale the dial reached; the accelerometer's in metres.
                let bend = (w.pathPoint(a, drift: 1) + w.pathPoint(b, drift: 1) - 2 * w.pathPoint(centre, drift: 1))
                let felt = w.position[a] + w.position[b] - 2 * w.position[centre]
                if let x = pr.point(pc), let y = pr.point(pc + gain * drawnScale * bend) {
                    pen.arrow(x, y, StoryColour.ink, width: 2, opacity: stencil, head: 6)
                }
                let mint = StoryDraw.clamp((tau - 2.5) / 0.4) * stencil
                if mint > 0, let x = pr.point(pc + SIMD3(0, 0.05, 0)), let y = pr.point(pc + SIMD3(0, 0.05, 0) + gain * felt) {
                    pen.arrow(x, y, StoryColour.accel, width: 2, opacity: mint, head: 6)
                }
            }
            let g = StoryDraw.envelope(tau, 2.5, 5.4)
            if g > 0 {
                pen.gauge(centre: CGPoint(x: 46, y: 88), radius: 26, value: dial, label: "scale", colour: StoryColour.accel, opacity: g)
            }
            pen.tag("stencils of three pictures, \(storyNumber(span)) s apart", at: CGPoint(x: f.size.width / 2, y: 18), anchor: .top, size: 11,
                    opacity: StoryDraw.envelope(tau, 0.2, 2.5))
            pen.tag("white: the path's bend · mint: what the accelerometer felt", at: CGPoint(x: f.size.width / 2, y: 18), anchor: .top,
                    size: 11, opacity: StoryDraw.envelope(tau, 2.6, 5.1), edge: StoryColour.accel)
        }
        // 5 to 7.5 s: to its true size; the ruler; gravity.
        let ruler = StoryDraw.envelope(tau, 5.3, 9.9)
        if ruler > 0, let c0 = pr.point(cameraPlace(0, w, s)), let c1 = pr.point(cameraPlace(w.k0, w, s)) {
            pen.line(c0, c1, StoryColour.ink, width: 2.5, opacity: ruler)
            pen.tag(String(format: "1 unit = %.2f m", w.baseline), at: CGPoint(x: (c0.x + c1.x) / 2, y: (c0.y + c1.y) / 2 - 10), anchor: .bottom,
                    size: 11, opacity: ruler, edge: StoryColour.accel, within: f.bounds)
        }
        let grav = StoryDraw.envelope(tau, 5.6, 9.9)
        if grav > 0, let c = pr.point(pk) {
            let settle = StoryDraw.spring(tau - 6.0, w: 6)
            let tilt = (1 - settle) * 0.6
            let down = SIMD3(sin(tilt), -cos(tilt), 0)
            if let e = pr.point(pk + 0.8 * down) {
                pen.arrow(c, e, StoryColour.accel, width: 2.6, opacity: grav, head: 9)
                pen.tag("gravity", at: CGPoint(x: e.x + 8, y: e.y), anchor: .leading, size: 11, opacity: grav, edge: StoryColour.accel, within: f.bounds)
            }
        }
        // 10 to 12 s: the lever arm, in a close-up of the phone.
        let lever = StoryDraw.envelope(tau, 10, 11.95, fade: 0.3)
        if lever > 0 { leverArm(pen, f, opacity: lever) }
    }

    /// A close-up: lens and accelerometer a few centimetres apart; as the phone turns, the
    /// accelerometer swings on an arc the lens does not make.
    static func leverArm(_ pen: StoryPen, _ f: StoryFrame, opacity: Double) {
        let side = min(f.size.width, f.size.height) * 0.62
        let rect = CGRect(x: (f.size.width - side) / 2, y: (f.size.height - side) * 0.32, width: side, height: side * 0.78)
        var p = pen
        p.ctx.opacity = opacity
        p.panel(rect, opacity: 1)
        let lens = CGPoint(x: rect.midX - side * 0.12, y: rect.midY - side * 0.04)
        let angle = 0.45 * sin(2 * .pi * (f.tau - 10) / 1.6)
        let arm = side * 0.26
        // The arc of the accelerometer.
        var arc = Path()
        arc.addArc(center: lens, radius: arm, startAngle: .radians(-0.45 + 0.35), endAngle: .radians(0.45 + 0.35), clockwise: false)
        p.ctx.stroke(arc, with: .color(StoryColour.accel.opacity(0.5)), style: StrokeStyle(lineWidth: 1.2, dash: [3, 3]))
        var phone = Path(roundedRect: CGRect(x: -side * 0.2, y: -side * 0.14, width: side * 0.62, height: side * 0.32), cornerRadius: 14)
        phone = phone.applying(CGAffineTransform(rotationAngle: angle).concatenating(CGAffineTransform(translationX: lens.x, y: lens.y)))
        p.ctx.stroke(phone, with: .color(StoryColour.ink.opacity(0.8)), lineWidth: 1.4)
        let a = angle + 0.35
        let acc = CGPoint(x: lens.x + arm * cos(a), y: lens.y + arm * sin(a))
        p.ring(lens, radius: 7, StoryColour.ink, width: 2)
        p.dot(lens, radius: 2.5, StoryColour.ink)
        p.ctx.fill(Path(CGRect(x: acc.x - 5, y: acc.y - 5, width: 10, height: 10)), with: .color(StoryColour.accel))
        p.line(lens, acc, StoryColour.ink, width: 1, opacity: 0.6, dash: [2, 2])
        p.text("lens", at: CGPoint(x: lens.x, y: lens.y - 14), anchor: .bottom, size: 10, weight: .semibold)
        p.text("accelerometer", at: CGPoint(x: acc.x, y: acc.y + 10), anchor: .top, size: 10, weight: .semibold, colour: StoryColour.accel)
        p.tag("lever arm: estimated, used up to \(storyNumber(100 * RecordingPassConfig().leverArmLimit)) cm",
              at: CGPoint(x: rect.midX, y: rect.maxY - 10), anchor: .bottom, size: 11, edge: StoryColour.accel)
    }

    /// Chapter 5's curve panel: the accelerometer with the stencils' places; then scale and gravity over time.
    static func metresCurves(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect) {
        let w = f.world, tau = f.tau
        let align = RecordingPassConfig().align
        let inner = rect.insetBy(dx: 10, dy: 10)
        let first = 1 - StoryDraw.ease((tau - 7.3) / 0.5)
        if first > 0 {
            var p = pen
            p.ctx.opacity = first
            let plot = CGRect(x: inner.minX, y: inner.minY + 14, width: inner.width, height: inner.height - 16)
            for axis in 0..<3 {
                let v = stride(from: 0, to: w.accel.count, by: 6).map { w.accel[$0][axis] }
                p.curve(v, in: plot, lo: -13, hi: 5, colour: StoryColour.accel, width: 1.1, opacity: [1.0, 0.7, 0.45][axis])
            }
            p.text("accelerometer, the whole walk", at: CGPoint(x: inner.minX, y: inner.minY), anchor: .topLeading, size: 10, weight: .semibold,
                   colour: StoryColour.accel)
        }
        let second = StoryDraw.ease((tau - 7.3) / 0.5)
        if second > 0 {
            var p = pen
            p.ctx.opacity = second
            let top = CGRect(x: inner.minX, y: inner.minY + 14, width: inner.width, height: inner.height * 0.45)
            let T = StoryWorld.duration
            let share = StoryDraw.clamp((tau - 7.5) / 1.5)
            // Scale per picture: what the made-up drift's slow change of size asks for.
            let n = 120
            let values = (0..<n).map { i -> Double in
                let s = Double(i) / Double(n - 1)
                return 1 / (1 + 0.06 * s * s)
            }
            p.curve(values, in: top, lo: 0.92, hi: 1.02, colour: StoryColour.accel, width: 1.6, upTo: share)
            var node = 0.0
            while node <= T + 1e-9 {
                let s = node / T
                guard s <= share + 1e-9 else { break }
                let y = top.maxY - top.height * (1 / (1 + 0.06 * s * s) - 0.92) / 0.10
                p.glow(CGPoint(x: top.minX + top.width * s, y: y), radius: 3, StoryColour.accel)
                node += align.scaleNode
            }
            p.text("scale, a value every \(storyNumber(align.scaleNode)) s", at: CGPoint(x: inner.minX, y: inner.minY), anchor: .topLeading,
                   size: 10, weight: .semibold, colour: StoryColour.accel)
            let gy = top.maxY + 12
            p.text("gravity, every \(storyNumber(align.gravityNode)) s", at: CGPoint(x: inner.minX, y: gy), anchor: .topLeading, size: 10,
                   weight: .semibold, colour: StoryColour.accel)
            var g = 0.0
            var i = 0
            while g <= T + 1e-9 {
                let s = g / T
                guard s <= share + 1e-9 else { break }
                let x = top.minX + top.width * s
                let lean = 0.12 * sin(Double(i) * 1.7)
                let a = CGPoint(x: x, y: gy + 18), b = CGPoint(x: x + 14 * sin(lean), y: gy + 18 + 14 * cos(lean))
                p.arrow(a, b, StoryColour.accel, width: 1.5, head: 4)
                g += align.gravityNode; i += 1
            }
            p.tag("both may change slowly: the odometry drifts", at: CGPoint(x: inner.maxX, y: inner.maxY), anchor: .bottomTrailing, size: 10,
                  opacity: StoryDraw.clamp((tau - 8.5) / 0.4))
        }
    }

    // MARK: Chapter 6: one fit over everything

    static func fitBeats(_ pen: StoryPen, _ f: StoryFrame, _ s: SpaceState) {
        let w = f.world, pr = f.projector, tau = f.tau
        let pass = RecordingPassConfig()
        let wf = pass.wholeFitConfig
        let every = pass.wholeFitEvery
        let o = StoryDraw.envelope(tau, 0, 12.0, fade: 0.6)
        let nodes = Array(stride(from: w.k0, to: w.count, by: every))
        let round = s.round
        // How loose the motion sensors are in this round (10, 3, 1, 1 times), drawn as sag.
        let loosen = round < 0 ? (wf.loosen.first ?? 1) : (round < wf.loosen.count ? wf.loosen[round] : 1)
        let sag = 0.012 * loosen
        let places = nodes.map { cameraPlace($0, w, s) }
        var links = Path()
        for i in 1..<places.count {
            let a = places[i - 1], b = places[i]
            guard let x = pr.point(a), let y = pr.point(b), let m = pr.point(0.5 * (a + b) - SIMD3(0, sag, 0)) else { continue }
            links.move(to: x)
            links.addQuadCurve(to: y, control: CGPoint(x: 2 * m.x - 0.5 * (x.x + y.x), y: 2 * m.y - 0.5 * (x.y + y.y)))
        }
        pen.ctx.stroke(links, with: .color(StoryColour.accel.opacity(0.75 * o)), lineWidth: 1.3)
        for q in places { if let x = pr.point(q) { pen.dot(x, radius: 1.1, StoryColour.ink, opacity: 0.7 * o) } }
        // Thin lines from pictures to their points, 150 at a time, chosen again each round; red misfits shrinking.
        let misfit = [1.0, 0.55, 0.25, 0.1, 0.0]
        let residual = round < 0 ? 1.0 : misfit[min(misfit.count - 1, round + 1)] + (misfit[min(misfit.count - 1, round)] - misfit[min(misfit.count - 1, round + 1)]) * (1 - StoryDraw.spring(tau - (2 + 2 * Double(round)), w: 4))
        let lines = StoryDraw.envelope(tau, 0.3, 11.6)
        for i in 0..<150 {
            let stays = StoryDraw.hash(i, 77) < 0.8
            let r = stays ? 0 : max(0, round)
            let node = nodes[Int(StoryDraw.hash(i, 11 + 31 * r) * Double(nodes.count))]
            let ids = w.trackIDs[node]
            guard !ids.isEmpty else { continue }
            let id = Int(ids[Int(StoryDraw.hash(i, 13 + 31 * r) * Double(ids.count))])
            guard w.isPlaced(id, at: w.count - 1) else { continue }
            // A swap at a round's start: the new line grows in.
            let since = round < 0 || stays ? 1 : tau - (2 + 2 * Double(round))
            let e = StoryDraw.clamp(since / 0.3)
            guard let a = pr.point(cameraPlace(node, w, s)), let b = pr.point(pointPlace(id, w, s)) else { continue }
            pen.line(a, b, StoryColour.ink, width: 0.45, opacity: 0.16 * lines * e)
            let dx = b.x - a.x, dy = b.y - a.y, l = max(1, (dx * dx + dy * dy).squareRoot())
            let tick = 10 * residual * (0.4 + StoryDraw.hash(i, 3))
            if tick > 0.5 {
                pen.line(b, CGPoint(x: b.x - dy / l * tick, y: b.y + dx / l * tick), StoryColour.danger, width: 1.4, opacity: 0.85 * lines * e)
            }
        }
        // The bias dials.
        let dials = StoryDraw.envelope(tau, 0.3, 11.8)
        let share = round < 0 ? 0 : (1 - s.drift) / (1 - StoryPathVersion.fitted.drift)
        pen.gauge(centre: CGPoint(x: f.size.width - 110, y: 50), radius: 22, value: 0.3 + 0.35 * share, label: "gyro bias", colour: StoryColour.gyro, opacity: dials)
        pen.gauge(centre: CGPoint(x: f.size.width - 44, y: 50), radius: 22, value: 0.7 - 0.3 * share, label: "accel. bias", colour: StoryColour.accel, opacity: dials)
        if round >= 0 {
            pen.tag("fitting the whole recording, round \(round + 1) of \(wf.rounds)", at: CGPoint(x: f.size.width / 2, y: f.size.height - 14),
                    anchor: .bottom, size: 12, opacity: StoryDraw.envelope(tau, 2, 10.4))
        }
        let m = StoryDraw.envelope(tau, 3, 9.2)
        let side = min(110, f.size.width * 0.27)
        if m > 0 { matrix(pen, CGRect(x: 18, y: 18, width: side, height: side),
                          sweep: round < 0 ? -1 : (tau - 2 - 2 * Double(round)) / 2, opacity: m, banded: 1, tag: true) }
    }

    /// The fit's matrix: 40 by 40 cells, a band of varying width with a border for the biases.
    /// `banded` 0: the full square, grey; 1: only the band and the border. `sweep` 0...1 down the diagonal.
    static func matrix(_ pen: StoryPen, _ rect: CGRect, sweep: Double, opacity: Double, banded: Double, tag: Bool) {
        var p = pen
        p.ctx.opacity = opacity
        // With its tag, one panel holds both, so nothing of the map runs through the words.
        let words = "\(StoryTyped.unknownsPerPicture) unknowns per picture, \(StoryTyped.unknownsBias) for the biases"
        let panelRect: CGRect
        if tag {
            let resolved = p.ctx.resolve(Text(words).font(.system(size: 10 * p.textScale, weight: .semibold)))
            let th = resolved.measure(in: CGSize(width: rect.width + 12 - 22, height: 400)).height + 7
            panelRect = CGRect(x: rect.minX - 8, y: rect.minY - 8, width: rect.width + 16, height: rect.height + 22 + th)
        } else {
            panelRect = rect.insetBy(dx: -6, dy: -6)
        }
        p.panel(panelRect, opacity: 1, radius: 8)
        let n = 40, border = 3
        let c = rect.width / Double(n)
        let row = sweep < 0 ? -10 : Int(StoryDraw.clamp(sweep) * Double(n))
        func width(_ i: Int) -> Int { 1 + Int(StoryDraw.hash(i / 3, 9) * 4) }
        for i in 0..<n {
            for j in 0..<n {
                let inBand = abs(i - j) <= width(min(i, j)) || i >= n - border || j >= n - border
                let r = CGRect(x: rect.minX + Double(j) * c, y: rect.minY + Double(i) * c, width: c - 0.6, height: c - 0.6)
                if inBand {
                    let near = abs(i - row) <= 1 && j <= i + width(i) ? 1.0 : 0.0
                    let colour = near > 0 ? StoryColour.ink : (i >= n - border || j >= n - border ? StoryColour.gyro : StoryColour.accel)
                    p.ctx.fill(Path(r), with: .color(colour.opacity((0.35 + 0.55 * near) * (0.4 + 0.6 * banded) + 0.1)))
                } else {
                    p.ctx.fill(Path(r), with: .color(Color.white.opacity(0.12 * (1 - banded))))
                }
            }
        }
        if tag {
            p.tag(words, at: CGPoint(x: rect.midX, y: rect.maxY + 8), anchor: .top, size: 10, within: panelRect.insetBy(dx: -2, dy: -2))
        }
    }

    // MARK: Chapter 7: seen this place before

    static func loopBeats(_ pen: StoryPen, _ f: StoryFrame, _ s: SpaceState) {
        let w = f.world, pr = f.projector, tau = f.tau
        let lp = RecordingPassConfig().loop
        guard let pair = w.loopPairs.first else { return }
        // 0 to 2 s: the camera replays the walk from 16 s, leaving an icon at every described picture.
        let startReplay = 480
        let replay = tau < 2 ? Double(startReplay) + Double(w.count - 1 - startReplay) * StoryDraw.ease(tau / 2) : Double(w.count - 1)
        for d in w.described where Double(d) <= replay {
            guard let x = pr.point(cameraPlace(d, w, s)) else { continue }
            let fresh: (opacity: Double, scale: Double) = d >= startReplay ? StoryDraw.entrance(tau - 2 * Double(d - startReplay) / Double(w.count - 1 - startReplay)) : (1, 1)
            let side = 5 * fresh.scale
            pen.ctx.stroke(Path(CGRect(x: x.x - side / 2, y: x.y - side / 2, width: side, height: side)),
                           with: .color(StoryColour.ink.opacity(0.7 * fresh.opacity)), lineWidth: 0.9)
        }
        let kr = Int(replay)
        if tau < 2.4 {
            pen.frustum(cameraPlace(kr, w, s), w.rotation[kr], size: 0.24, projector: pr, colour: StoryColour.ink,
                        opacity: 1 - StoryDraw.clamp((tau - 2) / 0.4), width: 1.3)
        }
        pen.tag("a picture described every \(storyNumber(lp.every)) s", at: CGPoint(x: f.size.width / 2, y: f.size.height - 14), anchor: .bottom,
                size: 11, opacity: StoryDraw.envelope(tau, 0.2, 2.2))
        // 2 to 5 s: the first pair lights up.
        let lit = StoryDraw.envelope(tau, 2, 7.4)
        let pa = cameraPlace(pair.a, w, s), pb = cameraPlace(pair.b, w, s)
        if lit > 0 {
            pen.frustum(pa, w.rotation[pair.a], size: 0.26, projector: pr, colour: StoryColour.tie, opacity: lit, width: 1.6)
            pen.frustum(pb, w.rotation[pair.b], size: 0.26, projector: pr, colour: StoryColour.tie, opacity: lit, width: 1.6)
            if let x = pr.point(pa), let y = pr.point(pb) { pen.line(x, y, StoryColour.tie, width: 1, opacity: 0.6 * lit, dash: [3, 3]) }
        }
        let panels = StoryDraw.envelope(tau, 2, 5.2)
        if panels > 0 { loopPictures(pen, f, pair, opacity: panels) }
        // 5 to 7 s: where the camera really was on the second visit, from the first visit's points alone.
        let ghost = StoryDraw.envelope(tau, 5, 7.3)
        let ghostPlace = odometryPlace(w.position[pair.b] + s.drift * w.drift[pair.a], scale: s.scale)
        if ghost > 0 {
            pen.frustum(ghostPlace, w.rotation[pair.b], size: 0.26, projector: pr, colour: StoryColour.tie, opacity: 0.7 * ghost, width: 1)
            if let x = pr.point(pb), let y = pr.point(ghostPlace) {
                pen.arrow(x, y, StoryColour.tie, width: 2, opacity: ghost, head: 7)
                let cm = 100 * simd_length(StoryPathVersion.fitted.drift * (w.drift[pair.b] - w.drift[pair.a]))
                pen.tag(String(format: "drift between the visits: %.0f cm", cm), at: CGPoint(x: y.x, y: y.y - 26), anchor: .bottom, size: 11,
                        opacity: ghost, edge: StoryColour.tie, within: f.bounds)
            }
        }
        // 7 to 10.5 s: ties on all pairs pull; the second, short fit.
        let ties = StoryDraw.envelope(tau, 6.8, 10.8)
        if ties > 0 {
            for p in w.loopPairs {
                if let x = pr.point(cameraPlace(p.a, w, s)), let y = pr.point(cameraPlace(p.b, w, s)) {
                    pen.line(x, y, StoryColour.tie, width: 1.6, opacity: ties)
                    pen.dot(x, radius: 2, StoryColour.tie, opacity: ties); pen.dot(y, radius: 2, StoryColour.tie, opacity: ties)
                }
            }
            if s.round >= 0 {
                pen.tag("fitting again with the places seen twice, round \(s.round + 1) of \(StoryTyped.secondFitRounds)",
                        at: CGPoint(x: f.size.width / 2, y: f.size.height - 14), anchor: .bottom, size: 12, opacity: ties)
            }
        }
        // 10.5 to 12 s: one pulse of light along the path.
        if tau > 10.5 {
            let x = StoryDraw.clamp((tau - 10.5) / 1.4)
            let k = w.k0 + Int(x * Double(w.count - 1 - w.k0))
            let o = 1 - StoryDraw.clamp((tau - 11.7) / 0.3)
            for back in stride(from: 0, to: 40, by: 4) where k - back >= w.k0 {
                if let p = pr.point(cameraPlace(k - back, w, s)) { pen.glow(p, radius: 3.2 * (1 - Double(back) / 45), StoryColour.ink, opacity: o * (1 - Double(back) / 40)) }
            }
            pen.tag("loop closed", at: CGPoint(x: f.size.width / 2, y: f.size.height - 14), anchor: .bottom, size: 12,
                    opacity: StoryDraw.envelope(tau, 10.6, 12.0), edge: StoryColour.tie)
        }
    }

    /// The two pictures of the first pair, side by side: the earlier one's points with a place,
    /// looked for among the later one's corners near where the path expects them.
    static func loopPictures(_ pen: StoryPen, _ f: StoryFrame, _ pair: (a: Int, b: Int), opacity: Double) {
        let w = f.world, tau = f.tau
        let lp = RecordingPassConfig().loop
        var p = pen
        p.ctx.opacity = opacity
        let gap = 10.0
        let half = (f.size.width - 2 * 12 - gap) / 2
        let h = min(half * 0.75, f.size.height * 0.3)
        let wdt = h * 4 / 3
        let left = CGRect(x: f.size.width / 2 - gap / 2 - wdt, y: 12, width: wdt, height: h)
        let right = CGRect(x: f.size.width / 2 + gap / 2, y: 12, width: wdt, height: h)
        p.panel(left, opacity: 1, radius: 10); p.panel(right, opacity: 1, radius: 10)
        p.ctx.stroke(Path(roundedRect: left, cornerRadius: 10), with: .color(StoryColour.tie.opacity(0.8)), lineWidth: 1.2)
        p.ctx.stroke(Path(roundedRect: right, cornerRadius: 10), with: .color(StoryColour.tie.opacity(0.8)), lineWidth: 1.2)
        p.text(String(format: "%.1f s", w.time[pair.a]), at: CGPoint(x: left.minX + 6, y: left.minY + 4), anchor: .topLeading, size: 9, weight: .bold, colour: StoryColour.tie)
        p.text(String(format: "%.1f s", w.time[pair.b]), at: CGPoint(x: right.minX + 6, y: right.minY + 4), anchor: .topLeading, size: 9, weight: .bold, colour: StoryColour.tie)
        // The later picture's corners: what it sees, and more, up to `corners`.
        let pb = w.position[pair.b], Rb = w.rotation[pair.b]
        var corners = 0
        for (i, X) in w.points.enumerated() where corners < lp.corners {
            let (uv, z) = StoryWorld.project(X, p: pb, R: Rb)
            guard z > 0.1, uv.x > 2, uv.x < StoryWorld.width - 2, uv.y > 2, uv.y < StoryWorld.height - 2, simd_dot(w.normals[i], pb - X) > 0 else { continue }
            p.dot(f.px(uv, right), radius: 0.8, StoryColour.ink, opacity: 0.35)
            corners += 1
        }
        var j = 0
        while corners < lp.corners {
            let uv = SIMD2(StoryDraw.hash(j, 41) * StoryWorld.width, StoryDraw.hash(j, 43) * StoryWorld.height)
            p.dot(f.px(uv, right), radius: 0.8, StoryColour.ink, opacity: 0.25)
            corners += 1; j += 1
        }
        p.text("\(lp.corners) corners", at: CGPoint(x: right.maxX - 6, y: right.minY + 4), anchor: .topTrailing, size: 9, weight: .semibold, opacity: 0.7)
        // The earlier picture's points with a place, looked for where the path (fitted, drifted) expects them in the later.
        let fb = w.pathPoint(pair.b, .fitted)
        var found: [(CGPoint, CGPoint)] = []
        for (i, id) in w.trackIDs[pair.a].enumerated() where w.isPlaced(Int(id), at: w.count - 1) {
            let pa = f.px(w.trackPixels[pair.a][i], left)
            p.dot(pa, radius: 1.5, StoryColour.ink, opacity: 0.9)
            let X = w.points[Int(id)]
            let (uv, z) = StoryWorld.project(X, p: pb, R: Rb)
            guard z > 0.1, uv.x > 2, uv.x < StoryWorld.width - 2, uv.y > 2, uv.y < StoryWorld.height - 2, simd_dot(w.normals[Int(id)], pb - X) > 0 else { continue }
            let (expected, _) = StoryWorld.project(w.mapPoint(Int(id), .fitted), p: fb, R: Rb)
            found.append((pa, f.px(uv, right)))
            if found.count <= 14 {
                p.ring(f.px(expected, right), radius: 6, StoryColour.tie, width: 0.8, opacity: 0.8 * StoryDraw.clamp((tau - 2.3) / 0.4))
            }
        }
        let shown = Int(Double(found.count) * StoryDraw.clamp((tau - 2.6) / 1.6))
        // Every match marked in the later picture; a line across for every fifth, so the two can be read.
        for (n, (a, b)) in found.prefix(shown).enumerated() {
            if n % 5 == 0 { p.line(a, b, StoryColour.tie, width: 0.6, opacity: 0.35) }
            p.dot(b, radius: 1.6, StoryColour.tie)
        }
        p.tag("\(shown) matches (\(lp.minMatches) needed)", at: CGPoint(x: f.size.width / 2, y: left.maxY + 8), anchor: .top, size: 11,
              opacity: StoryDraw.clamp((tau - 2.6) / 0.3), edge: StoryColour.tie)
        // For one point: its description in each picture, the differing bits marked.
        let bits = Brief.pairs.count
        let strip = StoryDraw.clamp((tau - 3.4) / 0.4)
        if strip > 0 {
            let rows = 4, cols = bits / rows
            let cw = min(4.0, (2 * wdt + gap) / Double(cols))
            let x0 = f.size.width / 2 - cw * Double(cols) / 2
            let y0 = left.maxY + 36
            p.panel(CGRect(x: x0 - 8, y: y0 - 8, width: cw * Double(cols) + 16, height: Double(2 * rows + 1) * (cw + 0.5) + 44), opacity: 1, radius: 8)
            var differ = 0
            for b in 0..<bits {
                let one = StoryDraw.hash(b, 61) < 0.5
                let flip = StoryDraw.hash(b, 67) < 0.11
                if flip { differ += 1 }
                for (k, value) in [one, flip ? !one : one].enumerated() {
                    let r = CGRect(x: x0 + Double(b % cols) * cw, y: y0 + Double(k * (rows + 1) + b / cols) * (cw + 0.5), width: cw - 0.6, height: cw - 0.6)
                    p.ctx.fill(Path(r), with: .color((flip ? StoryColour.tie : StoryColour.ink).opacity(strip * (value ? 0.9 : 0.18))))
                }
            }
            p.paragraph("\(bits) comparisons around one point in each picture: \(differ) differ (at most \(lp.maxHamming))",
                        in: CGRect(x: x0, y: y0 + Double(2 * rows + 1) * (cw + 0.5) + 2, width: cw * Double(cols), height: 30), size: 10, opacity: strip)
        }
    }

    // MARK: Chapter 9: the result

    static func resultBeats(_ pen: StoryPen, _ f: StoryFrame, _ s: SpaceState) {
        let w = f.world, pr = f.projector, tau = f.tau
        // ARKit's reference path beside it.
        let ref = StoryDraw.clamp((tau - 2) / 1.2)
        if ref > 0 {
            let pts = (0..<w.count).compactMap { pr.point(w.position[$0]) }
            pen.polyline(pts, StoryColour.reference, width: 1.6, opacity: 0.85 * ref)
            let ts = pen.textScale
            let legend = CGPoint(x: 18, y: 10 + 10 * ts)
            var p = pen
            p.ctx.opacity = ref
            // On a panel, so the paths passing under it do not run through the words.
            p.panel(CGRect(x: 8, y: 6, width: 24 + 118 * ts + 14, height: 8 + 18 + 18 * ts + 6), opacity: 0.8, radius: 10)
            p.line(legend, CGPoint(x: legend.x + 18, y: legend.y), StoryColour.own, width: 3)
            p.text(OurVIOName.own, at: CGPoint(x: legend.x + 24, y: legend.y), anchor: .leading, size: 12, weight: .semibold)
            p.line(CGPoint(x: legend.x, y: legend.y + 18 * ts), CGPoint(x: legend.x + 18, y: legend.y + 18 * ts), StoryColour.reference, width: 2)
            p.text("ARKit (reference)", at: CGPoint(x: legend.x + 24, y: legend.y + 18 * ts), anchor: .leading, size: 12, weight: .semibold)
        }
        // The figures count up.
        let count = StoryDraw.clamp((tau - 3.5) / 2)  // done by the still at 6 s, so the figures match the chips
        if count > 0 {
            let e = StoryDraw.ease(count)
            let length = String(format: "%.1f m", w.pathLength * e)
            let points = "\(Int((Double(w.placedCount) * e).rounded())) points"
            let ts = pen.textScale
            pen.panel(CGRect(x: f.size.width - 8 - 112 * ts, y: 6, width: 112 * ts, height: 12 + 46 * ts), opacity: 0.8 * StoryDraw.clamp(count * 4), radius: 10)
            pen.text(length, at: CGPoint(x: f.size.width - 18, y: 12), anchor: .topTrailing, size: 22, weight: .bold, colour: StoryColour.own)
            pen.text(points, at: CGPoint(x: f.size.width - 18, y: 14 + 29 * ts), anchor: .topTrailing, size: 14, weight: .semibold)
        }
        let start = cameraPlace(w.k0, w, s)
        if let x = pr.point(start) {
            pen.glow(x, radius: 3.5, StoryColour.own, opacity: StoryDraw.clamp(tau / 1))
        }
    }
}
