//
//  StoryScenes.swift
//  PhoneVIO
//
//  The stage of "How Our VIO works": everything drawn is a pure function of the film time, so
//  scrubbing back shows exactly what playing forward showed. Three areas share the stage: the
//  3D view (filling it), the picture panel (the camera's 4:3 picture, drawn as its points) and
//  the curve panel (sensor curves). This file holds the frame, the layout and the 3D room; the
//  chapters' own layers are in StoryScenes+Pictures.swift (chapters 1 to 3),
//  StoryScenes+Space.swift (4 to 7 and 9) and StoryScenes+Speed.swift (8).
//

import SwiftUI
import simd

/// Where the picture panel and the curve panel are, and how much of each (and of the 3D view) shows.
struct StoryLayout {
    var picture: CGRect
    var pictureOpacity: Double
    var curve: CGRect
    var curveOpacity: Double
    var space: Double

    static func mix(_ a: StoryLayout, _ b: StoryLayout, _ s: Double) -> StoryLayout {
        StoryLayout(picture: StoryDraw.mix(a.picture, b.picture, s), pictureOpacity: StoryDraw.mix(a.pictureOpacity, b.pictureOpacity, s),
                    curve: StoryDraw.mix(a.curve, b.curve, s), curveOpacity: StoryDraw.mix(a.curveOpacity, b.curveOpacity, s),
                    space: StoryDraw.mix(a.space, b.space, s))
    }
}

/// One frame of the stage.
struct StoryFrame {
    let t: Double            // film time
    let c: Int               // chapter, 0 ..< 9
    let tau: Double          // s into the chapter
    let size: CGSize
    let world: StoryWorld
    let projector: StoryProjector
    let layout: StoryLayout
    let spin: Double         // s the film has stood at its end

    var bounds: CGRect { CGRect(origin: .zero, size: size) }

    /// Picture pixel (320 by 240) to a point of the panel `rect`.
    func px(_ uv: SIMD2<Double>, _ rect: CGRect) -> CGPoint {
        CGPoint(x: rect.minX + uv.x / StoryWorld.width * rect.width, y: rect.minY + uv.y / StoryWorld.height * rect.height)
    }
}

/// Draws the stage at film time `time`. `world` nil: the empty room while the walk is being built.
func drawStory(_ context: inout GraphicsContext, size: CGSize, time: Double, world: StoryWorld?, view: StoryViewOffset,
               spin: Double = 0) {
    let pen = StoryPen(context)
    // The stage: navy to a deeper navy, the same in light and dark mode.
    context.fill(Path(CGRect(origin: .zero, size: size)),
                 with: .linearGradient(Gradient(colors: [StoryColour.top, StoryColour.bottom]), startPoint: .zero,
                                       endPoint: CGPoint(x: 0, y: size.height)))
    let t = StoryDraw.clamp(time, 0, StoryScript.timing.last!.start + StoryScript.timing.last!.duration)
    let c = StoryScript.chapter(at: t)
    let tau = t - StoryScript.timing[c].start
    var camera = StoryCamera.film(t + (c == 8 ? spin : 0), world: world)
    if StoryStage.turnable(c) { camera = camera.adding(view) }
    let projector = camera.projector(in: size)
    guard let world = world else {
        StoryStage.room(pen, projector, opacity: StoryDraw.clamp(t), points: nil)
        return
    }
    let frame = StoryFrame(t: t, c: c, tau: tau, size: size, world: world, projector: projector,
                           layout: StoryStage.layout(c, tau, size), spin: spin)
    StoryStage.draw(pen, frame)
}

enum StoryStage {
    /// Chapters whose 3D view a finger may turn (4 to 7 and 9).
    static func turnable(_ c: Int) -> Bool { [3, 4, 5, 6, 8].contains(c) }

    static func draw(_ pen: StoryPen, _ f: StoryFrame) {
        let space = f.layout.space
        if space > 0.003 {
            var p = pen
            p.ctx.opacity = space
            drawSpace(p, f)
        }
        drawPictures(pen, f)
        if f.c == 7 { drawSpeed(pen, f) }
    }

    // MARK: Layout

    static func unit(_ x: Double, _ y: Double, _ w: Double, _ h: Double, _ s: CGSize) -> CGRect {
        CGRect(x: x * s.width, y: y * s.height, width: w * s.width, height: h * s.height)
    }

    /// The largest 4:3 rectangle in `r`, placed by `align` (0: left/top, 0.5: middle, 1: right/bottom).
    static func fit43(_ r: CGRect, alignX: Double = 0.5, alignY: Double = 0.5) -> CGRect {
        let w = min(r.width, r.height * 4 / 3), h = w * 3 / 4
        return CGRect(x: r.minX + (r.width - w) * alignX, y: r.minY + (r.height - h) * alignY, width: w, height: h)
    }

    /// The layout of chapter c at `tau`, without the blend into the next chapter.
    static func key(_ c: Int, _ tau: Double, _ s: CGSize) -> StoryLayout {
        let small = fit43(unit(0.56, 0.03, 0.41, 0.27, s), alignX: 1, alignY: 0)
        let bottom = unit(0.03, 0.73, 0.94, 0.24, s)
        switch c {
        case 0:
            return StoryLayout(picture: small, pictureOpacity: StoryDraw.clamp((tau - 2.5) / 0.4),
                               curve: bottom, curveOpacity: StoryDraw.clamp((tau - 3.5) / 0.4), space: 1)
        case 1:
            return StoryLayout(picture: fit43(unit(0.03, 0.05, 0.94, 0.78, s)), pictureOpacity: 1,
                               curve: bottom, curveOpacity: 0, space: 1 - StoryDraw.ease(tau / 0.8))
        case 2:
            return StoryLayout(picture: fit43(unit(0.03, 0.03, 0.94, 0.45, s)), pictureOpacity: 1,
                               curve: unit(0.03, 0.51, 0.94, 0.46, s), curveOpacity: StoryDraw.clamp(tau / 0.4), space: 0)
        case 3:
            return StoryLayout(picture: fit43(unit(0.62, 0.03, 0.35, 0.24, s), alignX: 1, alignY: 0),
                               pictureOpacity: StoryDraw.clamp((tau - 0.3) / 0.6) * (1 - StoryDraw.ease((tau - 10) / 1)),
                               curve: unit(0.03, 0.51, 0.94, 0.46, s), curveOpacity: 0, space: 1)
        case 4:
            return StoryLayout(picture: fit43(unit(0.62, 0.03, 0.35, 0.24, s), alignX: 1, alignY: 0), pictureOpacity: 0,
                               curve: unit(0.03, 0.70, 0.94, 0.27, s), curveOpacity: StoryDraw.envelope(tau, 0, 10.2, fade: 0.5), space: 1)
        case 7:
            return StoryLayout(picture: .zero, pictureOpacity: 0, curve: unit(0.03, 0.70, 0.94, 0.27, s), curveOpacity: 0,
                               space: 1 - 0.85 * StoryDraw.ease(tau / 0.6))
        default:
            return StoryLayout(picture: fit43(unit(0.62, 0.03, 0.35, 0.24, s), alignX: 1, alignY: 0), pictureOpacity: 0,
                               curve: unit(0.03, 0.70, 0.94, 0.27, s), curveOpacity: 0, space: 1)
        }
    }

    /// With the last part of a chapter blending into the next (2 s from chapter 2 into 3, where the picture shrinks).
    static func layout(_ c: Int, _ tau: Double, _ s: CGSize) -> StoryLayout {
        let own = key(c, tau, s)
        guard c + 1 < StoryScript.timing.count else { return own }
        let d = StoryScript.timing[c].duration
        let blend = c == 1 ? 2.0 : 0.6
        guard tau > d - blend else { return own }
        var next = key(c + 1, 0, s)
        if c == 7 { next.space = 1 }
        return StoryLayout.mix(own, next, StoryDraw.ease((tau - (d - blend)) / blend))
    }

    // MARK: The room

    /// The room's outline and floor grid, and its points (true places) at `points` opacity.
    static func room(_ pen: StoryPen, _ pr: StoryProjector, opacity: Double, points: StoryWorld?, pointOpacity: Double = 0.25,
                     grid: Double = 0.5, gridOpacity: Double = 0.07) {
        guard opacity > 0.003 else { return }
        let lo = StoryWorld.roomMin, hi = StoryWorld.roomMax
        // Floor grid.
        var g = Path()
        var x = lo.x
        while x <= hi.x + 1e-9 {
            if let a = pr.point(SIMD3(x, 0, lo.z)), let b = pr.point(SIMD3(x, 0, hi.z)) { g.move(to: a); g.addLine(to: b) }
            x += grid
        }
        var z = lo.z
        while z <= hi.z + 1e-9 {
            if let a = pr.point(SIMD3(lo.x, 0, z)), let b = pr.point(SIMD3(hi.x, 0, z)) { g.move(to: a); g.addLine(to: b) }
            z += grid
        }
        pen.ctx.stroke(g, with: .color(Color.white.opacity(gridOpacity * opacity)), lineWidth: 0.6)
        // Outline: floor, top and the four corners.
        let corners = [SIMD3(lo.x, 0, lo.z), SIMD3(hi.x, 0, lo.z), SIMD3(hi.x, 0, hi.z), SIMD3(lo.x, 0, hi.z)]
        var o = Path()
        for (i, c) in corners.enumerated() {
            let n = corners[(i + 1) % 4]
            for y in [0.0, hi.y] {
                if let a = pr.point(c.with(y: y)), let b = pr.point(n.with(y: y)) { o.move(to: a); o.addLine(to: b) }
            }
            if let a = pr.point(c), let b = pr.point(c.with(y: hi.y)) { o.move(to: a); o.addLine(to: b) }
        }
        pen.ctx.stroke(o, with: .color(Color.white.opacity(0.16 * opacity)), lineWidth: 0.8)
        // The boxes' outlines, fainter.
        var bx = Path()
        for box in StoryWorld.boxes {
            let s = box.size / 2, h = 2 * box.centre.y, c = box.centre
            let base = [SIMD3(c.x - s, 0, c.z - s), SIMD3(c.x + s, 0, c.z - s), SIMD3(c.x + s, 0, c.z + s), SIMD3(c.x - s, 0, c.z + s)]
            for (i, q) in base.enumerated() {
                let n = base[(i + 1) % 4]
                for y in [0.0, h] {
                    if let a = pr.point(q.with(y: y)), let b = pr.point(n.with(y: y)) { bx.move(to: a); bx.addLine(to: b) }
                }
                if let a = pr.point(q), let b = pr.point(q.with(y: h)) { bx.move(to: a); bx.addLine(to: b) }
            }
        }
        pen.ctx.stroke(bx, with: .color(Color.white.opacity(0.10 * opacity)), lineWidth: 0.7)
        if let w = points, pointOpacity > 0.003 {
            for X in w.points {
                guard let (p, d) = pr.project(X) else { continue }
                pen.dot(p, radius: max(0.6, min(1.6, 9 / d)), StoryColour.ink, opacity: pointOpacity * opacity)
            }
        }
    }

    /// The metre grid of chapter 5 on: 1 m squares with a label.
    static func metreGrid(_ pen: StoryPen, _ pr: StoryProjector, opacity: Double) {
        guard opacity > 0.003 else { return }
        var g = Path()
        for x in -3...3 {
            if let a = pr.point(SIMD3(Double(x), 0, -2)), let b = pr.point(SIMD3(Double(x), 0, 2)) { g.move(to: a); g.addLine(to: b) }
        }
        for z in -2...2 {
            if let a = pr.point(SIMD3(-3, 0, Double(z))), let b = pr.point(SIMD3(3, 0, Double(z))) { g.move(to: a); g.addLine(to: b) }
        }
        pen.ctx.stroke(g, with: .color(Color.white.opacity(0.2 * opacity)), lineWidth: 0.8)
        if let a = pr.point(SIMD3(2, 0, 2)), let b = pr.point(SIMD3(3, 0, 2)) {
            pen.line(a, b, StoryColour.ink, width: 2, opacity: 0.8 * opacity)
            pen.text("1 m", at: CGPoint(x: (a.x + b.x) / 2, y: max(a.y, b.y) + 4), anchor: .top, size: 11, weight: .semibold, opacity: 0.85 * opacity)
        }
    }
}
