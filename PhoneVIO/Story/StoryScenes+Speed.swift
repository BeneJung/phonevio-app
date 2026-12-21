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
        let titles = ["Tracking while you record", "Every core follows points", "A check without iterations", "Only the band of the matrix"]
        // The playing tile grows: its column and its row take `big` of the grid, eased in and out.
        let big = 0.64
        let act = (0..<4).map { i -> Double in
            let start = 2.5 * Double(i)
            return StoryDraw.ease(StoryDraw.envelope(tau, start - 0.2, start + 2.6, fade: 0.45))
        }
        let left = 0.5 + (big - 0.5) * (act[0] + act[2] - act[1] - act[3])
        let top = 0.5 + (big - 0.5) * (act[0] + act[1] - act[2] - act[3])
        let gw = f.size.width - 2 * m - gap, gh = f.size.height - 2 * m - gap
        let cw = [gw * left, gw * (1 - left)], ch = [gh * top, gh * (1 - top)]
        // Each tile is drawn at the playing size and scaled into its cell, so the small ones are
        // the same picture, smaller (and its text never runs out of the tile).
        // Never smaller than about 220 x 240 points (more with larger text): on a small stage the
        // playing tile, too, is drawn at that size and scaled down, so its layout always holds.
        let design = CGSize(width: max(gw * big, 220 * pen.textScale), height: max(gh * big, 240 * pen.textScale))
        for i in 0..<4 {
            let col = i % 2, row = i / 2
            let cell = CGRect(x: m + (col == 0 ? 0 : cw[0] + gap), y: m + (row == 0 ? 0 : ch[0] + gap), width: cw[col], height: ch[row])
            let start = 2.5 * Double(i)
            let active = StoryDraw.envelope(tau, start, start + 2.5, fade: 0.25)
            var p = pen
            p.ctx.opacity = appear * (0.4 + 0.6 * act[i])
            p.panel(cell, opacity: 1)
            if active > 0.5 {
                p.ctx.stroke(Path(roundedRect: cell, cornerRadius: 12), with: .color(Color.appAccentFill.opacity(0.7 * (active - 0.5) * 2)), lineWidth: 1.4)
            }
            p.ctx.clip(to: Path(roundedRect: cell, cornerRadius: 12))
            let k = min(cell.width / design.width, cell.height / design.height)
            p.ctx.translateBy(x: cell.minX, y: cell.minY)
            p.ctx.scaleBy(x: k, y: k)
            let r = CGRect(x: 0, y: 0, width: cell.width / k, height: cell.height / k)
            p.paragraph(titles[i], in: CGRect(x: 12, y: 8, width: r.width - 24, height: 22), size: 14, weight: .bold)
            let local = StoryDraw.clamp((tau - start) / 2.5)
            let inner = CGRect(x: 12, y: 36, width: r.width - 24, height: r.height - 46)
            switch i {
            case 0: tileDuring(p, inner, local, done: tau >= start + 2.5)
            case 1: tileCores(p, f, inner, local, done: tau >= start + 2.5)
            case 2: tileCheck(p, inner, local, tau: tau - start)
            default:
                let side = min(inner.width, inner.height - 40)
                matrix(p, CGRect(x: inner.midX - side / 2, y: inner.minY, width: side, height: side),
                       sweep: tau >= start + 0.8 ? (tau - start - 0.8) / 1.6 : -1, opacity: 1, banded: StoryDraw.ease((tau - start - 0.2) / 0.6), tag: false)
                tagIn(p, "points eliminated first; nothing outside the band is ever stored", inner, local)
            }
        }
    }

    static func tagIn(_ pen: StoryPen, _ s: String, _ r: CGRect, _ local: Double) {
        pen.paragraph(s, in: CGRect(x: r.minX, y: r.maxY - 34, width: r.width, height: 34), size: 11.5,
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
        pen.text("light", at: CGPoint(x: r.minX, y: y0 + 5), anchor: .topLeading, size: 10, opacity: 0.6, within: r.width)
        let recY = y0 + 22
        pen.ctx.fill(Path(roundedRect: CGRect(x: r.minX, y: recY, width: full * recorded / total, height: barH), cornerRadius: 3),
                     with: .color(StoryColour.ink.opacity(0.85)))
        if !done || local < 1 { pen.dot(CGPoint(x: r.minX + full * recorded / total + 6, y: recY + barH / 2), radius: 3.5, .red) }
        pen.text("recording", at: CGPoint(x: r.minX, y: recY + barH + 2), anchor: .topLeading, size: 10.5, opacity: 0.7, within: r.width)
        // Tracking: whole pieces, one behind, then the rest after the stop.
        let trY = recY + barH + 20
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
        pen.text("tracking, pieces of \(storyNumber(piece)) s", at: CGPoint(x: r.minX, y: trY + barH + 7), anchor: .topLeading, size: 10.5, opacity: 0.7, within: r.width)
        // After the stop: the same work started then, as a ghost.
        let ghostY = trY + barH + 28
        if stopped {
            let g = StoryDraw.clamp((local - 0.75) / 0.25)
            pen.ctx.fill(Path(roundedRect: CGRect(x: r.minX + full * 0.0, y: ghostY, width: full * g, height: barH), cornerRadius: 2),
                         with: .color(Color.white.opacity(0.18)))
            pen.text("the same, started after the stop", at: CGPoint(x: r.minX, y: ghostY + barH + 2), anchor: .topLeading, size: 10.5, opacity: 0.5, within: r.width)
        }
        tagIn(pen, "\(storyNumber(StoryTyped.resultAfterStop)) s instead of \(storyNumber(StoryTyped.resultAfterStopBefore)) s after the stop (longest test recording)",
              r, local)
    }

    /// The picture's points in groups by colour, one per core, all stepping at once; a ghost steps group after group.
    static func tileCores(_ pen: StoryPen, _ f: StoryFrame, _ r: CGRect, _ local: Double, done: Bool) {
        let w = f.world
        let cores = 6
        let colours: [Color] = [StoryColour.ink, StoryColour.gyro, StoryColour.accel, StoryColour.tie, Color.appAccentFill, StoryColour.reference]
        let side = min((r.width - 8) / 2, (r.height - 60) * 4 / 3)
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
            pen.text(label, at: CGPoint(x: rect.midX, y: rect.maxY + 3), anchor: .top, size: 10.5, opacity: 0.7, within: rect.width)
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

    /// Two nearly parallel rays: too flat to fix a position? Two columns below: an iterative answer
    /// spinning on the left, one line of arithmetic on the right.
    static func tileCheck(_ pen: StoryPen, _ r: CGRect, _ local: Double, tau: Double) {
        let raysBottom = r.minY + 0.34 * r.height
        let cam = CGPoint(x: r.minX + 14, y: raysBottom)
        let x1 = CGPoint(x: r.minX + 0.55 * r.width, y: r.minY + 8), x2 = CGPoint(x: r.minX + 0.62 * r.width, y: r.minY + 20)
        pen.line(cam, x1, StoryColour.ink, width: 1, opacity: 0.8)
        pen.line(cam, x2, StoryColour.ink, width: 1, opacity: 0.8)
        pen.glow(x1, radius: 2.2, StoryColour.ink); pen.glow(x2, radius: 2.2, StoryColour.ink)
        pen.dot(cam, radius: 2.5, StoryColour.ink)
        pen.paragraph("too flat?", in: CGRect(x: x2.x + 10, y: r.minY + 4, width: r.maxX - x2.x - 10, height: 26), size: 12, opacity: 0.85)
        // The two columns, with a thin line between.
        let y0 = raysBottom + 14
        let colH = r.maxY - 40 - y0
        let lw = 0.42 * r.width, rx = r.minX + 0.5 * r.width, rw = 0.5 * r.width
        pen.line(CGPoint(x: r.minX + 0.46 * r.width, y: y0), CGPoint(x: r.minX + 0.46 * r.width, y: y0 + colH), Color.white, width: 0.6, opacity: 0.18)
        let spinC = CGPoint(x: r.minX + lw / 2, y: y0 + 14)
        var arc = Path()
        let a0 = 2 * Double.pi * tau * 1.3
        arc.addArc(center: spinC, radius: 11, startAngle: .radians(a0), endAngle: .radians(a0 + 4.4), clockwise: false)
        pen.ctx.stroke(arc, with: .color(StoryColour.gyro.opacity(0.9)), style: StrokeStyle(lineWidth: 2, lineCap: .round))
        pen.paragraph("Jacobi sweeps, round after round", in: CGRect(x: r.minX, y: y0 + 30, width: lw, height: max(16, colH - 30)), size: 10.5,
                      opacity: 0.75, alignment: .center)
        let lit = StoryDraw.clamp((local - 0.25) / 0.1)
        // `pairTooFlat`, Odometry.swift: the smallest eigenvalue of 2I - a a^T - b b^T from |a|^2, |b|^2 and a.b.
        pen.paragraph("$2 − m_+$ from\n$|!a|^2, |!b|^2, !a·!b$", in: CGRect(x: rx, y: y0, width: rw, height: 32),
                      size: 11.5, colour: StoryColour.accel, opacity: 0.35 + 0.65 * lit, alignment: .center)
        pen.paragraph("one line, same answer", in: CGRect(x: rx, y: y0 + 34, width: rw, height: max(16, colH - 34)), size: 10.5,
                      opacity: 0.75 * lit, alignment: .center)
        tagIn(pen, "\(StoryTyped.flatCheckBefore) to \(StoryTyped.flatCheckAfter), the same answer in \(StoryTyped.flatCheckPairs) pairs", r, local)
    }
}
