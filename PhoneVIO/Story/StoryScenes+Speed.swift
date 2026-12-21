//
//  StoryScenes+Speed.swift
//  PhoneVIO
//
//  Chapter 8, fast enough for a phone: four tiles, one playing at a time. The figures in the
//  tags were measured (StoryTyped, with their source in code/docs/OWN_VIO.md).
//

import SwiftUI
import simd

extension StoryStage {
    static func drawSpeed(_ pen: StoryPen, _ f: StoryFrame) {
        let tau = f.tau
        let appear = StoryDraw.envelope(tau, 0, 10.0, fade: 0.4)
        guard appear > 0 else { return }
        let m = 12.0, gap = 10.0
        let wide = f.size.width > f.size.height * 1.1
        let tw = (f.size.width - 2 * m - gap) / 2
        let th = (f.size.height - 2 * m - gap) / 2
        let titles = ["Tracking while you record", "Every core follows points", "A check without iterations", "Only the band of the matrix"]
        for i in 0..<4 {
            let r = CGRect(x: m + Double(i % 2) * (tw + gap), y: m + Double(i / 2) * (th + gap), width: tw, height: th)
            let start = 2.5 * Double(i)
            let active = StoryDraw.envelope(tau, start, start + 2.5, fade: 0.25)
            var p = pen
            p.ctx.opacity = appear * (0.35 + 0.65 * active)
            p.panel(r, opacity: 1)
            if active > 0.5 {
                p.ctx.stroke(Path(roundedRect: r, cornerRadius: 12), with: .color(Color.appAccentFill.opacity(0.7 * (active - 0.5) * 2)), lineWidth: 1.4)
            }
            p.text(titles[i], at: CGPoint(x: r.minX + 10, y: r.minY + 9), anchor: .topLeading, size: wide ? 12 : 11, weight: .bold)
            let local = StoryDraw.clamp((tau - start) / 2.5)
            let inner = CGRect(x: r.minX + 10, y: r.minY + 30, width: r.width - 20, height: r.height - 40)
            var clipped = p
            clipped.ctx.clip(to: Path(roundedRect: r, cornerRadius: 12))
            switch i {
            case 0: tileDuring(clipped, inner, local, done: tau >= start + 2.5)
            case 1: tileCores(clipped, f, inner, local, done: tau >= start + 2.5)
            case 2: tileCheck(clipped, inner, local, tau: tau - start)
            default:
                matrix(clipped, CGRect(x: inner.midX - min(inner.width, inner.height - 34) / 2, y: inner.minY,
                                       width: min(inner.width, inner.height - 34), height: min(inner.width, inner.height - 34)),
                       sweep: tau >= start + 0.8 ? (tau - start - 0.8) / 1.6 : -1, opacity: 1, banded: StoryDraw.ease((tau - start - 0.2) / 0.6), tag: false)
                tagIn(clipped, "points eliminated first; nothing outside the band is ever stored", inner, local)
            }
        }
    }

    static func tagIn(_ pen: StoryPen, _ s: String, _ r: CGRect, _ local: Double) {
        pen.paragraph(s, in: CGRect(x: r.minX, y: r.maxY - 28, width: r.width, height: 30), size: 10,
                      opacity: 0.4 + 0.6 * StoryDraw.clamp((local - 0.3) / 0.2))
    }

    /// Recording, and tracking that follows it in pieces of 2 s, one piece behind; the same work after the stop as a ghost.
    static func tileDuring(_ pen: StoryPen, _ r: CGRect, _ local: Double, done: Bool) {
        let piece = DuringRecordingTracker.pieceSeconds
        let total = 12.0            // s of a made-up recording on the bar
        let recorded = total * StoryDraw.clamp(local / 0.75)
        let barH = 8.0
        let y0 = r.minY + 6
        let full = r.width
        // The light above: dim in one stretch, where a second lane at every second picture starts.
        let light = CGRect(x: r.minX, y: y0, width: full * recorded / total, height: 3)
        pen.ctx.fill(Path(light), with: .color(Color.appAccentFill.opacity(0.5)))
        let dimFrom = 6.0, dimTo = 9.0
        if recorded > dimFrom {
            let d = CGRect(x: r.minX + full * dimFrom / total, y: y0, width: full * (min(recorded, dimTo) - dimFrom) / total, height: 3)
            pen.ctx.fill(Path(d), with: .color(Color.white.opacity(0.15)))
            pen.ctx.fill(Path(d), with: .color(StoryColour.panel))
            pen.ctx.stroke(Path(d), with: .color(Color.white.opacity(0.3)), lineWidth: 0.5)
        }
        pen.text("light", at: CGPoint(x: r.minX, y: y0 + 5), anchor: .topLeading, size: 8, opacity: 0.6)
        let recY = y0 + 18
        pen.ctx.fill(Path(roundedRect: CGRect(x: r.minX, y: recY, width: full * recorded / total, height: barH), cornerRadius: 3),
                     with: .color(StoryColour.ink.opacity(0.85)))
        if !done || local < 1 { pen.dot(CGPoint(x: r.minX + full * recorded / total + 6, y: recY + barH / 2), radius: 3.5, .red) }
        pen.text("recording", at: CGPoint(x: r.minX, y: recY + barH + 2), anchor: .topLeading, size: 9, opacity: 0.7)
        // Tracking: whole pieces, one behind, then the rest after the stop.
        let trY = recY + barH + 16
        let stopped = local >= 0.75
        let tracked = stopped ? total * min(1, 0.85 + 0.15 * StoryDraw.clamp((local - 0.75) / 0.12)) : max(0, (floor(recorded / piece) - 1) * piece)
        var x = 0.0
        while x < tracked - 1e-9 {
            let wdt = min(piece, tracked - x)
            pen.ctx.fill(Path(roundedRect: CGRect(x: r.minX + full * x / total, y: trY, width: full * wdt / total - 1.5, height: barH), cornerRadius: 2),
                         with: .color(StoryColour.accel.opacity(0.85)))
            x += piece
        }
        // The second lane over the dim stretch, thinner.
        if tracked > dimFrom {
            let d = CGRect(x: r.minX + full * dimFrom / total, y: trY + barH + 2, width: full * (min(tracked, dimTo) - dimFrom) / total, height: 3)
            pen.ctx.fill(Path(d), with: .color(StoryColour.accel.opacity(0.6)))
        }
        pen.text("tracking, pieces of \(storyNumber(piece)) s", at: CGPoint(x: r.minX, y: trY + barH + 7), anchor: .topLeading, size: 9, opacity: 0.7)
        // After the stop: the same work started then, as a ghost.
        let ghostY = trY + barH + 24
        if stopped {
            let g = StoryDraw.clamp((local - 0.75) / 0.25)
            pen.ctx.fill(Path(roundedRect: CGRect(x: r.minX + full * 0.0, y: ghostY, width: full * g, height: barH), cornerRadius: 2),
                         with: .color(Color.white.opacity(0.18)))
            pen.text("the same, started after the stop", at: CGPoint(x: r.minX, y: ghostY + barH + 2), anchor: .topLeading, size: 9, opacity: 0.5)
        }
        tagIn(pen, "\(storyNumber(StoryTyped.resultAfterStop)) s instead of \(storyNumber(StoryTyped.resultAfterStopBefore)) s after the stop (longest test recording)",
              r, local)
    }

    /// The picture's points in groups by colour, one per core, all stepping at once; a ghost steps group after group.
    static func tileCores(_ pen: StoryPen, _ f: StoryFrame, _ r: CGRect, _ local: Double, done: Bool) {
        let w = f.world
        let cores = 6
        let colours: [Color] = [StoryColour.ink, StoryColour.gyro, StoryColour.accel, StoryColour.tie, Color.appAccentFill, StoryColour.reference]
        let side = min((r.width - 8) / 2, (r.height - 18) * 4 / 3)
        let a = CGRect(x: r.minX, y: r.minY, width: side, height: side * 0.75)
        let b = CGRect(x: r.maxX - side, y: r.minY, width: side, height: side * 0.75)
        let k = 300
        // First 0.5 s of the tile (0.2 of it): blocks of pixels collapse into one, the working picture.
        let collapse = StoryDraw.clamp(local / 0.2)
        for (rect, label) in [(a, "all cores"), (b, "one after another")] {
            pen.panel(rect, opacity: 1, radius: 6)
            if collapse < 1 {
                mosaic(pen, f, rect, picture: k, columns: collapse < 0.5 ? 32 : 16, opacity: 0.5 * (1 - collapse))
            }
            pen.text(label, at: CGPoint(x: rect.midX, y: rect.maxY + 3), anchor: .top, size: 9, opacity: 0.7)
        }
        let steps = max(0, (local - 0.2) / 0.8)    // pictures stepped in the rest of the tile
        let stepAll = Int(steps * 4)
        let ghostGroup = Int(steps * 4 * Double(cores)) % cores
        let ghostStep = Int(steps * 4 * Double(cores)) / cores
        for (i, id) in w.trackIDs[k].enumerated() {
            let g = i % cores
            let pA = w.pixel(of: Int(id), in: k + stepAll) ?? w.trackPixels[k][i]
            pen.dot(f.px(pA, a), radius: 1.3, colours[g], opacity: 0.9)
            let gs = ghostStep + (g < ghostGroup ? 1 : 0)
            let pB = w.pixel(of: Int(id), in: k + gs) ?? w.trackPixels[k][i]
            pen.dot(f.px(pB, b), radius: 1.3, colours[g], opacity: 0.55)
        }
        tagIn(pen, "about \(storyNumber(StoryTyped.trackerMilliseconds)) ms per picture", r, local)
    }

    /// Two nearly parallel rays: too flat to fix a position? An iterative answer spins on the left; one line of arithmetic on the right.
    static func tileCheck(_ pen: StoryPen, _ r: CGRect, _ local: Double, tau: Double) {
        let cam = CGPoint(x: r.minX + 14, y: r.midY + 4)
        let x1 = CGPoint(x: r.midX + 10, y: r.minY + 14), x2 = CGPoint(x: r.midX + 22, y: r.minY + 24)
        pen.line(cam, x1, StoryColour.ink, width: 1, opacity: 0.8)
        pen.line(cam, x2, StoryColour.ink, width: 1, opacity: 0.8)
        pen.glow(x1, radius: 2.2, StoryColour.ink); pen.glow(x2, radius: 2.2, StoryColour.ink)
        pen.dot(cam, radius: 2.5, StoryColour.ink)
        pen.text("too flat?", at: CGPoint(x: r.midX + 34, y: r.minY + 18), anchor: .leading, size: 10, weight: .semibold, opacity: 0.8)
        // Left: a loop spinning; right: one line lit at once.
        let spinC = CGPoint(x: r.minX + r.width * 0.18, y: r.maxY - 62)
        var arc = Path()
        let a0 = 2 * Double.pi * tau * 1.3
        arc.addArc(center: spinC, radius: 10, startAngle: .radians(a0), endAngle: .radians(a0 + 4.4), clockwise: false)
        pen.ctx.stroke(arc, with: .color(StoryColour.gyro.opacity(0.9)), style: StrokeStyle(lineWidth: 2, lineCap: .round))
        pen.text("Jacobi sweeps", at: CGPoint(x: spinC.x, y: spinC.y + 14), anchor: .top, size: 9, opacity: 0.7)
        let lit = StoryDraw.clamp((local - 0.25) / 0.1)
        // `pairTooFlat`, Odometry.swift: the smallest eigenvalue of 2I - a a^T - b b^T from |a|^2, |b|^2 and a.b.
        pen.paragraph("2 − m₊ from\n|a|², |b|², a·b", in: CGRect(x: r.minX + r.width * 0.38, y: spinC.y - 14, width: r.width * 0.62, height: 30),
                      size: 10, colour: StoryColour.accel, opacity: 0.35 + 0.65 * lit)
        pen.text("one line, same answer", at: CGPoint(x: r.minX + r.width * 0.69, y: spinC.y + 16), anchor: .top, size: 9, opacity: 0.7 * lit)
        tagIn(pen, "\(StoryTyped.flatCheckBefore) to \(StoryTyped.flatCheckAfter), the same answer in \(StoryTyped.flatCheckPairs) pairs", r, local)
    }
}
