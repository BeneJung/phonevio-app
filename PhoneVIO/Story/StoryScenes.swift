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
    let t: Double            // beat time (StoryScript.beats)
    let c: Int               // chapter, 0 ..< 9
    let tau: Double          // s into the chapter
    let size: CGSize
    let world: StoryWorld
    let projector: StoryProjector
    let layout: StoryLayout
    let spin: Double         // s the film has stood at its end
    let step: Int            // the film's step (StoryScript.stepTiming)
    let local: Double        // s into the step

    /// Share of the step played, 0 ... 1.
    var progress: Double { local / StoryScript.stepTiming[step].duration }
    /// The step's number within its chapter, from 0.
    var stepInChapter: Int { step - StoryScript.chapterSpan(c).first }

    var bounds: CGRect { CGRect(origin: .zero, size: size) }

    /// Picture pixel (320 by 240) to a point of the panel `rect`.
    func px(_ uv: SIMD2<Double>, _ rect: CGRect) -> CGPoint {
        CGPoint(x: rect.minX + uv.x / StoryWorld.width * rect.width, y: rect.minY + uv.y / StoryWorld.height * rect.height)
    }
}

/// Draws the stage at film time `time`. `world` nil: the empty room while the walk is being built.
func drawStory(_ context: inout GraphicsContext, size: CGSize, time: Double, world: StoryWorld?, view: StoryViewOffset,
               spin: Double = 0, textScale: Double = 1) {
    let pen = StoryPen(context, textScale: textScale)
    // The stage: navy to a deeper navy, the same in light and dark mode.
    context.fill(Path(CGRect(origin: .zero, size: size)),
                 with: .linearGradient(Gradient(colors: [StoryColour.top, StoryColour.bottom]), startPoint: .zero,
                                       endPoint: CGPoint(x: 0, y: size.height)))
    // Film time to its step and to the beat time the chapters' animations are drawn at.
    let film = StoryDraw.clamp(time, 0, StoryScript.length)
    let place = StoryScript.place(at: film)
    let t = place.beat
    let c = StoryScript.beatChapter(at: t)
    let tau = t - StoryScript.beats[c].start
    var camera = StoryCamera.film(t + (c == 8 ? spin : 0), world: world)
    if StoryStage.turnable(c) { camera = camera.adding(view) }
    let projector = camera.projector(in: size)
    guard let world = world else {
        StoryStage.room(pen, projector, opacity: StoryDraw.clamp(t), points: nil)
        return
    }
    let frame = StoryFrame(t: t, c: c, tau: tau, size: size, world: world, projector: projector,
                           layout: StoryStage.layout(c, tau, size), spin: spin, step: place.step, local: place.local)
    StoryStage.draw(pen, frame)
    StoryStage.drawStepDetails(pen, frame)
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

    /// With the last part of a chapter blending into the next (1 s from chapter 2 into 3, where the picture shrinks).
    static func layout(_ c: Int, _ tau: Double, _ s: CGSize) -> StoryLayout {
        let own = key(c, tau, s)
        guard c + 1 < StoryScript.beats.count else { return own }
        let d = StoryScript.beats[c].duration
        let blend = c == 1 ? 1.0 : 0.6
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
        // The furniture's outlines, fainter.
        var bx = Path()
        for block in StoryWorld.furniture {
            for e in block.edges {
                if let a = pr.point(e.a), let b = pr.point(e.b) { bx.move(to: a); bx.addLine(to: b) }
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
    static func metreGrid(_ pen: StoryPen, _ pr: StoryProjector, opacity: Double, stage: CGSize) {
        guard opacity > 0.003 else { return }
        var g = Path()
        for x in -3...3 {
            if let a = pr.point(SIMD3(Double(x), 0, -2)), let b = pr.point(SIMD3(Double(x), 0, 2)) { g.move(to: a); g.addLine(to: b) }
        }
        for z in -2...2 {
            if let a = pr.point(SIMD3(-3, 0, Double(z))), let b = pr.point(SIMD3(3, 0, Double(z))) { g.move(to: a); g.addLine(to: b) }
        }
        pen.ctx.stroke(g, with: .color(Color.white.opacity(0.2 * opacity)), lineWidth: 0.8)
        // The ruler: a 1 m piece of the grid's edge that is wholly in view, the one highest on the
        // stage (clear of the curve panel along the bottom), its label above it.
        let room = CGRect(origin: .zero, size: stage).insetBy(dx: 24, dy: 24)
        var best: (CGPoint, CGPoint)? = nil
        for z in [-2.0, 2.0] {
            for x in -3...2 {
                guard let a = pr.point(SIMD3(Double(x), 0, z)), let b = pr.point(SIMD3(Double(x + 1), 0, z)),
                      room.contains(a), room.contains(b), max(a.y, b.y) < stage.height * 0.62 else { continue }
                if best == nil || min(a.y, b.y) < min(best!.0.y, best!.1.y) { best = (a, b) }
            }
        }
        if let (a, b) = best {
            pen.line(a, b, StoryColour.ink, width: 2, opacity: 0.8 * opacity)
            pen.tag("1 m", at: CGPoint(x: (a.x + b.x) / 2, y: min(a.y, b.y) - 4), anchor: .bottom, size: 11, opacity: 0.85 * opacity)
        }
    }
}

// MARK: The steps' own details
//
// Drawn over a chapter's animation, as a function of the step's own time (`f.local`): close-ups
// for what the chapter's picture shows too small. Each fades in and out with its step.

extension StoryStage {
    static func drawStepDetails(_ pen: StoryPen, _ f: StoryFrame) {
        let d = StoryScript.stepTiming[f.step].duration
        let o = StoryDraw.clamp(f.local / 0.4) * StoryDraw.clamp((d - f.local) / 0.3 + (f.step + 1 < StoryScript.stepTiming.count ? 0 : 1))
        guard o > 0.003 else { return }
        var p = pen
        p.ctx.opacity = o
        switch (f.c, f.stepInChapter) {
        case (1, 1): cornerPatches(p, f)
        case (1, 3), (1, 4), (1, 5): zoomOnePoint(p, f)
        case (3, 8): sameScale(p, f)
        case (4, 1):
            p.tag("$s !b = !a − !g$", at: CGPoint(x: f.size.width / 2, y: 50 * p.textScale), anchor: .top, size: 14, within: f.bounds)
        case (5, 0): compared(p, f)
        case (5, 3): robustWeight(p, f)
        case (6, 0): describe(p, f)
        case (5, 4):
            // The fit's matrix, large: the band swept down its diagonal.
            let side = min(f.size.width - 60, f.size.height * 0.62)
            matrix(p, CGRect(x: (f.size.width - side) / 2, y: 26, width: side, height: side),
                   sweep: (f.local - 0.6) / 3.6, opacity: 1, banded: 1, tag: true)
        default: break
        }
    }

    /// A close-up panel along the lower part of the stage (or of `within`).
    static func lowerInset(_ f: StoryFrame, share: Double = 0.36, within r: CGRect? = nil, bottomRoom: Double = 12) -> CGRect {
        let box = r ?? f.bounds
        let h = max(120, box.height * share)
        return CGRect(x: box.minX + 12, y: box.maxY - bottomRoom - h, width: box.width - 24, height: h)
    }

    // MARK: 2.2 Corners

    /// Three patches of a picture, drawn large: flat, an edge, a corner. A small window circles in
    /// each; the bar under it shows how much what it sees changes.
    static func cornerPatches(_ pen: StoryPen, _ f: StoryFrame) {
        let rect = lowerInset(f, share: 0.66, within: f.layout.picture.width > 10 ? f.layout.picture : nil, bottomRoom: 8)
        pen.panel(rect, opacity: 1)
        let kinds: [(String, String, (Double, Double) -> Double)] = [
            ("flat", "no change", { _, _ in 0.55 }),
            ("edge", "changes one way", { x, _ in x < 0 ? 0.18 : 0.85 }),
            ("corner", "changes every way", { x, y in x < 0 && y < 0 ? 0.18 : 0.85 }),
        ]
        let gap = 10.0
        let labelH = 38 * pen.textScale
        let side = min((rect.width - 4 * gap) / 3, rect.height - labelH - 22)
        let total = 3 * side + 2 * gap
        let angle = 2 * Double.pi * f.local / 2.2
        let shift = SIMD2(cos(angle), sin(angle)) * 0.55
        for (i, kind) in kinds.enumerated() {
            let r = CGRect(x: rect.midX - total / 2 + Double(i) * (side + gap), y: rect.minY + 10, width: side, height: side)
            // 8 by 8 cells over -2 ... 2 (the corner at the centre).
            let n = 8, cell = side / Double(n)
            for a in 0..<n {
                for b in 0..<n {
                    let x = -2 + 4 * (Double(a) + 0.5) / Double(n), y = -2 + 4 * (Double(b) + 0.5) / Double(n)
                    let v = kind.2(x, y)
                    pen.ctx.fill(Path(CGRect(x: r.minX + Double(a) * cell, y: r.minY + Double(b) * cell, width: cell + 0.5, height: cell + 0.5)),
                                 with: .color(Color(white: v)))
                }
            }
            // The window, circling about the centre; how much it changes against its place at the centre.
            var change = 0.0
            for a in -2...2 { for b in -2...2 {
                let x = Double(a) * 0.25, y = Double(b) * 0.25
                change += abs(kind.2(x + shift.x, y + shift.y) - kind.2(x, y))
            } }
            change /= 25 * 0.67 * 0.5
            let win = side * 0.25
            let c = CGPoint(x: r.midX + shift.x / 4 * side, y: r.midY + shift.y / 4 * side)
            pen.ctx.stroke(Path(CGRect(x: c.x - win, y: c.y - win, width: 2 * win, height: 2 * win)), with: .color(StoryColour.gyro), lineWidth: 2)
            let bar = CGRect(x: r.minX, y: r.maxY + 6, width: side, height: 5)
            pen.ctx.fill(Path(roundedRect: bar, cornerRadius: 2.5), with: .color(Color.white.opacity(0.12)))
            pen.ctx.fill(Path(roundedRect: CGRect(x: bar.minX, y: bar.minY, width: bar.width * min(1, change), height: 5), cornerRadius: 2.5),
                         with: .color(i == 2 ? StoryColour.accel : StoryColour.gyro))
            pen.paragraph(kind.0, in: CGRect(x: r.minX - 4, y: bar.maxY + 3, width: side + 8, height: labelH * 0.5), size: 12, weight: .bold,
                          colour: i == 2 ? StoryColour.accel : StoryColour.ink, alignment: .center)
            pen.paragraph(kind.1, in: CGRect(x: r.minX - 4, y: bar.maxY + 3 + labelH * 0.5, width: side + 8, height: labelH * 0.5), size: 10,
                          weight: .medium, opacity: 0.8, alignment: .center)
        }
    }

    // MARK: 4.9 No scale yet

    /// A camera, a box 1 m tall 2 m away and one 2 m tall 4 m away: the same rays touch both,
    /// so both give the same picture.
    static func sameScale(_ pen: StoryPen, _ f: StoryFrame) {
        let rect = lowerInset(f, share: 0.42)
        pen.panel(rect, opacity: 1)
        let labelTop = rect.minY + 8 + 16 * pen.textScale
        let bottomRoom = 30 * pen.textScale
        let mid = (labelTop + rect.maxY - bottomRoom) / 2
        let cam = CGPoint(x: rect.minX + 24, y: mid)
        // The far box: as tall as the room allows; the near one half as tall at half the distance.
        let big = min(rect.maxY - bottomRoom - labelTop - 8, (rect.maxX - 16 - cam.x) * 0.36)
        let small = big / 2
        let farFront = rect.maxX - 16 - big - cam.x      // distance to the far box's front face
        let nearFront = farFront / 2
        let grow = StoryDraw.ease((f.local - 1.2) / 1.0)
        let near = CGRect(x: cam.x + nearFront, y: mid - small / 2, width: small, height: small)
        let far = CGRect(x: cam.x + farFront, y: mid - big / 2, width: big, height: big)
        pen.ctx.fill(Path(roundedRect: near, cornerRadius: 3), with: .color(Color(red: 0xF1 / 255, green: 0xD3 / 255, blue: 0xA0 / 255).opacity(0.85)))
        pen.ctx.fill(Path(roundedRect: far, cornerRadius: 5),
                     with: .color(Color(red: 0xC9 / 255, green: 0x80 / 255, blue: 0x68 / 255).opacity(0.85 * grow)))
        // The two rays over the top and the bottom edge of both fronts.
        for edge in [near.minY, near.maxY] {
            let slope = (edge - cam.y) / nearFront
            pen.line(cam, CGPoint(x: far.minX, y: cam.y + slope * farFront), StoryColour.ink, width: 1, opacity: 0.6)
        }
        pen.ctx.fill(Path(roundedRect: CGRect(x: cam.x - 10, y: cam.y - 6, width: 12, height: 12), cornerRadius: 3), with: .color(StoryColour.ink))
        pen.text("1 m tall, 2 m away", at: CGPoint(x: near.midX, y: rect.minY + 8), anchor: .top, size: 10, weight: .semibold, within: farFront * 0.9)
        pen.text("2 m tall, 4 m away", at: CGPoint(x: far.midX, y: rect.minY + 8), anchor: .top, size: 10, weight: .semibold,
                 opacity: grow, within: big + 10)
        pen.tag("the same picture", at: CGPoint(x: rect.midX, y: rect.maxY - 6), anchor: .bottom, size: 11,
                opacity: StoryDraw.clamp((f.local - 2.4) / 0.4), edge: StoryColour.danger, within: rect)
    }

    // MARK: 2.4 to 2.6, one point close up

    /// One of the six points of the slow beat, about 26 picture pixels around it, large: where the
    /// gyro puts it, the window sliding the rest, and the way back.
    static func zoomOnePoint(_ pen: StoryPen, _ f: StoryFrame) {
        let w = f.world, tau = f.tau
        guard tau >= 4.5, tau < 9.5 else { return }
        let pic = f.layout.picture
        // Top right, over most of the picture's height (its tags stay free at the top left and the bottom).
        let side = min(pic.width * 0.52, pic.height * 0.8)
        let rect = CGRect(x: pic.maxX - side - 8, y: pic.minY + 8, width: side, height: side)
        let kf = (tau - 4.5) / (5.0 / 6.0)
        let a = min(5, Int(kf)), u = kf - Double(a)
        let k0 = 90 + a
        guard let id = sixHighlighted(w, 90).sorted().first, let from = w.pixel(of: Int(id), in: k0),
              let ghost = w.gyroPrediction(Int(id), from: k0) else { return }
        let to = w.pixel(of: Int(id), in: k0 + 1) ?? ghost
        let gyroShare = StoryDraw.ease(u / 0.35), windowShare = StoryDraw.ease((u - 0.35) / 0.40)
        let span = 17.0      // the 15 px window just fits
        let centre = (from + to) / 2
        let zoom = side / span
        func at(_ q: SIMD2<Double>) -> CGPoint {
            CGPoint(x: rect.midX + (q.x - centre.x) * zoom, y: rect.midY + (q.y - centre.y) * zoom)
        }
        // Opaque, so the points behind do not show through.
        pen.ctx.fill(Path(roundedRect: rect, cornerRadius: 12), with: .color(StoryColour.panel))
        pen.panel(rect, opacity: 1)
        var p = pen
        p.ctx.clip(to: Path(roundedRect: rect, cornerRadius: 12))
        // The picture's pixels, as a faint grid.
        var grid = Path()
        var x = (centre.x - span / 2).rounded(.down)
        while x <= centre.x + span / 2 { let q = at(SIMD2(x, centre.y)); grid.move(to: CGPoint(x: q.x, y: rect.minY)); grid.addLine(to: CGPoint(x: q.x, y: rect.maxY)); x += 1 }
        var y = (centre.y - span / 2).rounded(.down)
        while y <= centre.y + span / 2 { let q = at(SIMD2(centre.x, y)); grid.move(to: CGPoint(x: rect.minX, y: q.y)); grid.addLine(to: CGPoint(x: rect.maxX, y: q.y)); y += 1 }
        p.ctx.stroke(grid, with: .color(Color.white.opacity(0.07)), lineWidth: 0.5)
        let g = from + (ghost - from) * gyroShare
        let pos = g + (to - g) * windowShare
        p.dot(at(from), radius: 4, StoryColour.ink, opacity: 0.35)
        p.arrow(at(from), at(g), StoryColour.gyro, width: 2, head: 7)
        p.ring(at(ghost), radius: 7, StoryColour.gyro, width: 1.4, opacity: StoryDraw.clamp(u / 0.1))
        // The window: 15 px, its small steps from the gyro's guess to the match.
        let half = Double(LiveTrackerConfig().window) / 2 * zoom
        let wo = StoryDraw.envelope(u, 0.33, 0.8, fade: 0.05)
        if wo > 0 {
            let c = at(pos)
            p.ctx.stroke(Path(CGRect(x: c.x - half, y: c.y - half, width: 2 * half, height: 2 * half)), with: .color(StoryColour.ink.opacity(0.9 * wo)), lineWidth: 1.4)
            let steps = Int(windowShare * 4)
            for s in 0...steps {
                let q = ghost + (to - ghost) * (1 - pow(0.45, Double(s)))
                p.dot(at(q), radius: 2, StoryColour.ink, opacity: 0.6 * wo)
            }
        }
        p.glow(at(pos), radius: 4.5, StoryColour.ink)
        // There and back: a dashed way back to the old picture, and the 0.5 px circle it must land in.
        let back = StoryDraw.clamp((u - 0.75) / 0.2)
        if back > 0 {
            let tol = Double(LiveTrackerConfig().forwardBackward) * zoom
            p.ring(at(from), radius: tol, StoryColour.accel, width: 1.6)
            var arc = Path()
            let p0 = at(to), p1 = at(from)
            arc.move(to: p0)
            arc.addQuadCurve(to: p1, control: CGPoint(x: (p0.x + p1.x) / 2 + (p1.y - p0.y) * 0.5, y: (p0.y + p1.y) / 2 - (p1.x - p0.x) * 0.5))
            p.ctx.stroke(arc.trimmedPath(from: 0, to: back), with: .color(StoryColour.accel.opacity(0.9)),
                         style: StrokeStyle(lineWidth: 1.4, lineCap: .round, dash: [3, 3]))
        }
        let label: String = u < 0.35 ? "the gyro's guess" : u < 0.75 ? "window \(LiveTrackerConfig().window) px, small steps"
            : "back: within \(storyNumber(Double(LiveTrackerConfig().forwardBackward))) px"
        pen.tag(label, at: CGPoint(x: rect.midX, y: rect.maxY - 6), anchor: .bottom, size: 10.5,
                edge: u < 0.35 ? StoryColour.gyro : u < 0.75 ? StoryColour.ink : StoryColour.accel, within: rect)
        pen.text("×\(Int((zoom * StoryWorld.width / pic.width).rounded())) zoom", at: CGPoint(x: rect.minX + 8, y: rect.minY + 6), anchor: .topLeading, size: 9.5,
                 weight: .semibold, opacity: 0.6)
    }

    // MARK: 6.1 What is compared

    /// A close-up of one picture: where a point was seen, where the current guess puts it, the gap.
    static func compared(_ pen: StoryPen, _ f: StoryFrame) {
        let full = lowerInset(f, share: 0.36, bottomRoom: 44)
        let rect = CGRect(x: full.minX, y: full.minY, width: min(full.width, full.height * 1.9), height: full.height)
        pen.panel(rect, opacity: 1)
        let seen = CGPoint(x: rect.minX + rect.width * 0.36, y: rect.midY + 4)
        let wobble = 0.15 * sin(2 * .pi * f.local / 1.8)
        let guess = CGPoint(x: seen.x + rect.width * (0.3 + wobble * 0.3), y: seen.y - rect.height * (0.18 + wobble * 0.2))
        pen.glow(seen, radius: 4, StoryColour.ink)
        pen.ring(guess, radius: 7, StoryColour.gyro, width: 1.6)
        pen.dot(guess, radius: 2, StoryColour.gyro)
        pen.line(seen, guess, StoryColour.danger, width: 2)
        pen.text("seen", at: CGPoint(x: seen.x, y: seen.y + 10), anchor: .top, size: 10.5, weight: .semibold)
        pen.text("should appear", at: CGPoint(x: guess.x, y: guess.y - 11), anchor: .bottom, size: 10.5, weight: .semibold, colour: StoryColour.gyro)
        pen.tag("$!e = !u − π(!X)$", at: CGPoint(x: rect.maxX - 10, y: rect.maxY - 8), anchor: .bottomTrailing, size: 12,
                edge: StoryColour.danger, within: rect)
    }

    // MARK: 6.4 Bad matches

    /// How much a misfit counts: fully up to `huber` sigmas, then less (`sqrt(huber / e)`, WholeFit.swift).
    static func robustWeight(_ pen: StoryPen, _ f: StoryFrame) {
        let wf = RecordingPassConfig().wholeFitConfig
        let full = lowerInset(f, share: 0.36, bottomRoom: 44)
        let rect = CGRect(x: full.maxX - min(full.width, full.height * 1.9), y: full.minY, width: min(full.width, full.height * 1.9), height: full.height)
        pen.panel(rect, opacity: 1)
        let plot = CGRect(x: rect.minX + 34, y: rect.minY + 24 * pen.textScale, width: rect.width - 50, height: rect.height - 50 * pen.textScale)
        let top = 6.0
        func y(_ wt: Double) -> Double { plot.maxY - plot.height * wt }
        func x(_ e: Double) -> Double { plot.minX + plot.width * e / top }
        pen.line(CGPoint(x: plot.minX, y: plot.maxY), CGPoint(x: plot.maxX, y: plot.maxY), Color.white, width: 0.8, opacity: 0.4)
        pen.line(CGPoint(x: plot.minX, y: plot.minY), CGPoint(x: plot.minX, y: plot.maxY), Color.white, width: 0.8, opacity: 0.4)
        let pts = (0...60).map { i -> CGPoint in
            let e = top * Double(i) / 60
            return CGPoint(x: x(e), y: y(e <= wf.huber ? 1 : (wf.huber / e).squareRoot()))
        }
        pen.polyline(pts, StoryColour.ink, width: 2)
        pen.line(CGPoint(x: x(wf.huber), y: plot.minY), CGPoint(x: x(wf.huber), y: plot.maxY), StoryColour.danger, width: 1, opacity: 0.8, dash: [3, 3])
        // A misfit sliding out along the curve.
        let e = top * (0.15 + 0.8 * StoryDraw.ease((f.local - 0.6) / 3.2))
        let wt = e <= wf.huber ? 1 : (wf.huber / e).squareRoot()
        pen.glow(CGPoint(x: x(e), y: y(wt)), radius: 4, e > wf.huber ? StoryColour.danger : StoryColour.ink)
        pen.text("counts", at: CGPoint(x: plot.minX - 4, y: rect.minY + 6), anchor: .topLeading, size: 10, weight: .semibold, opacity: 0.8)
        pen.text("misfit, in expected errors", at: CGPoint(x: plot.maxX, y: plot.maxY + 4), anchor: .topTrailing, size: 10, weight: .semibold, opacity: 0.8)
        pen.text(storyNumber(wf.huber), at: CGPoint(x: x(wf.huber), y: plot.maxY + 4), anchor: .top, size: 10, weight: .bold, colour: StoryColour.danger)
    }

    // MARK: 7.1 Describing a picture

    /// The bits of one corner's description: brightness comparisons of pixel pairs around it.
    static func cornerBits(_ seed: Int) -> [Bool] {
        (0..<32).map { i in StoryDraw.hash(i, 41 + seed) < 0.5 }
    }

    static func describe(_ pen: StoryPen, _ f: StoryFrame) {
        let rect = lowerInset(f, share: 0.36, bottomRoom: 44)
        pen.panel(rect, opacity: 1)
        let side = rect.height - 20
        let patch = CGRect(x: rect.minX + 10, y: rect.minY + 10, width: side, height: side)
        let n = 9, cell = side / Double(n)
        func v(_ a: Int, _ b: Int) -> Double {
            let x = Double(a) - 4, y = Double(b) - 4
            return 0.25 + 0.6 * StoryDraw.clamp(0.5 + 0.18 * (x + 0.6 * y) + 0.2 * (StoryDraw.hash(a * 9 + b, 5) - 0.5))
        }
        for a in 0..<n { for b in 0..<n {
            pen.ctx.fill(Path(CGRect(x: patch.minX + Double(a) * cell, y: patch.minY + Double(b) * cell, width: cell + 0.5, height: cell + 0.5)),
                         with: .color(Color(white: v(a, b))))
        } }
        let bits = cornerBits(0)
        let shown = min(32, Int(f.local / 0.12))
        // The newest comparison as a line between its two pixels.
        if shown > 0 {
            let i = shown - 1
            let a1 = Int(StoryDraw.hash(i, 11) * 9), b1 = Int(StoryDraw.hash(i, 12) * 9)
            let a2 = Int(StoryDraw.hash(i, 13) * 9), b2 = Int(StoryDraw.hash(i, 14) * 9)
            let p1 = CGPoint(x: patch.minX + (Double(a1) + 0.5) * cell, y: patch.minY + (Double(b1) + 0.5) * cell)
            let p2 = CGPoint(x: patch.minX + (Double(a2) + 0.5) * cell, y: patch.minY + (Double(b2) + 0.5) * cell)
            pen.line(p1, p2, StoryColour.tie, width: 2)
            pen.dot(p1, radius: 3, StoryColour.tie); pen.dot(p2, radius: 3, StoryColour.tie)
        }
        let x0 = patch.maxX + 14, w = rect.maxX - 10 - x0
        pen.paragraph("brighter or darker? one bit per pair", in: CGRect(x: x0, y: rect.minY + 8, width: w, height: 30), size: 11, opacity: 0.85)
        bitRow(pen, bits, shown: shown, in: CGRect(x: x0, y: rect.midY + 2, width: w, height: 16), differ: [])
        pen.text("\(Int(Double(Brief.pairs.count) * Double(shown) / 32)) of \(Brief.pairs.count) bits", at: CGPoint(x: x0, y: rect.midY + 24),
                 anchor: .topLeading, size: 10.5, weight: .semibold, colour: StoryColour.tie)
    }

    static func bitRow(_ pen: StoryPen, _ bits: [Bool], shown: Int, in r: CGRect, differ: Set<Int>) {
        let bw = r.width / Double(bits.count)
        for (i, b) in bits.enumerated() where i < shown {
            let cellRect = CGRect(x: r.minX + Double(i) * bw + 0.5, y: r.minY, width: max(1, bw - 1), height: r.height)
            let colour: Color = differ.contains(i) ? StoryColour.danger : (b ? StoryColour.ink : Color.white.opacity(0.18))
            pen.ctx.fill(Path(roundedRect: cellRect, cornerRadius: 1.5), with: .color(colour))
        }
    }
}
