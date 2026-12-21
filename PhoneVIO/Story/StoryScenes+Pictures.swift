//
//  StoryScenes+Pictures.swift
//  PhoneVIO
//
//  The picture panel and the curve panel: chapters 1 to 3 (what the phone records, following
//  points, one clock), and the picture inset of chapter 4.
//

import SwiftUI
import simd

extension StoryStage {
    // MARK: Which picture, when

    /// Chapter 1: the walk at 0.43 of real speed, pictures 0 to 90 from 1 s to 8 s.
    static func walkPicture(_ tau: Double) -> Double { StoryDraw.clamp((tau - 1) * 30 * 0.43, 0, 90) }

    /// Chapter 2's picture: still at 90, slow from 90 to 96, then faster to the slipping points
    /// (150), slow while they turn red and go (to 168), and on to 231.
    static func followPicture(_ tau: Double) -> Double {
        if tau < 4.5 { return 90 }
        if tau < 9.5 { return 90 + (tau - 4.5) / (5.0 / 6.0) }
        if tau < 11 { return 96 + (tau - 9.5) * 36 }
        if tau < 12.5 { return 150 + (tau - 11) * 12 }
        return min(231, 168 + (tau - 12.5) * 42)
    }

    /// Chapter 3's pictures: the arrows between picture 231 and the one 66 ms later.
    static let clockPicture = 231

    // MARK: Panels

    static func drawPictures(_ pen: StoryPen, _ f: StoryFrame) {
        let L = f.layout
        if L.pictureOpacity > 0.003 && L.picture.width > 10 {
            var p = pen
            p.ctx.opacity = L.pictureOpacity
            p.panel(L.picture, opacity: 1)
            var clipped = p
            clipped.ctx.clip(to: Path(roundedRect: L.picture, cornerRadius: 12))
            switch f.c {
            case 0: recordsPicture(clipped, f, L.picture)
            case 1: followingPicture(clipped, f, L.picture)
            case 2: clockArrows(clipped, f, L.picture)
            default: insetPicture(clipped, f, L.picture)
            }
            if f.c == 0 { filmStrip(p, f, under: L.picture) }
            if f.c == 1 { followingOverlay(p, f, L.picture) }
            if f.c == 3 { insetOverlay(p, f, L.picture) }
        }
        if L.curveOpacity > 0.003 && L.curve.width > 10 {
            var p = pen
            p.ctx.opacity = L.curveOpacity
            p.panel(L.curve, opacity: 1)
            switch f.c {
            case 0: sensorCurves(p, f, L.curve)
            case 2: clockCurves(p, f, L.curve)
            case 4: metresCurves(p, f, L.curve)
            default: break
            }
        }
    }

    // MARK: The made-up picture

    /// Brightness of what the camera at (p, R) sees through pixel (u, v): the room's surfaces,
    /// each with a soft texture, by casting the ray.
    static func shade(_ p: SIMD3<Double>, _ R: simd_double3x3, _ u: Double, _ v: Double) -> Double {
        let d = R * SIMD3((u - StoryWorld.width / 2) / StoryWorld.focal, (v - StoryWorld.height / 2) / StoryWorld.focal, 1)
        var best = Double.infinity, value = 0.3
        func consider(_ s: Double, _ base: Double, _ a: Double, _ b: Double) {
            guard s > 0.01, s < best else { return }
            best = s
            let tex = 0.5 + 0.25 * sin(7.3 * a + 2.1 * sin(3.1 * b)) + 0.25 * sin(5.7 * b + 1.7 * sin(2.3 * a))
            value = base * (0.72 + 0.28 * tex)
        }
        let lo = StoryWorld.roomMin, hi = StoryWorld.roomMax
        if d.z < 0 { let s = (lo.z - p.z) / d.z; let q = p + s * d; consider(s, 0.62, q.x, q.y) }
        if d.z > 0 { let s = (hi.z - p.z) / d.z; let q = p + s * d; consider(s, 0.50, q.x, q.y) }
        if d.x > 0 { let s = (hi.x - p.x) / d.x; let q = p + s * d; consider(s, 0.56, q.z, q.y) }
        if d.x < 0 { let s = (lo.x - p.x) / d.x; let q = p + s * d; consider(s, 0.46, q.z, q.y) }
        if d.y < 0 { let s = (0 - p.y) / d.y; let q = p + s * d; consider(s, 0.34, 1.6 * q.x, 1.6 * q.z) }
        if d.y > 0 { let s = (hi.y - p.y) / d.y; let q = p + s * d; consider(s, 0.80, 0.4 * q.x, 0.4 * q.z) }
        for block in StoryWorld.furniture {
            if let t = block.hit(p, d), t < best {
                let q = p + t * d
                best = t
                let wood = block.part == .table ? 0.74 : 0.9
                value = wood * (0.82 + 0.18 * sin(23 * (q.x + 0.4 * q.z)))
            }
        }
        return value
    }

    /// The made-up picture as blocks: `columns` across (32 at the tracker's 240 rows: 10 pixels a block).
    static func mosaic(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect, picture k: Int, columns: Int, opacity: Double,
                       light: Double = 0, flatten: Double = 0) {
        guard opacity > 0.003 else { return }
        let rows = columns * 3 / 4
        let p = f.world.position[k], R = f.world.rotation[k]
        var bytes = [UInt8](repeating: 0, count: columns * rows)
        for j in 0..<rows {
            for i in 0..<columns {
                let u = (Double(i) + 0.5) / Double(columns) * StoryWorld.width, v = (Double(j) + 0.5) / Double(rows) * StoryWorld.height
                var b = shade(p, R, u, v)
                // A band of light (a lamp's flicker, a change of exposure), divided out by the local mean.
                if light > 0 {
                    let x = Double(i) / Double(columns)
                    let band = exp(-pow((x - light) / 0.18, 2))
                    b *= 1 + (1 - flatten) * 0.9 * band
                }
                bytes[j * columns + i] = UInt8(255 * min(1, b) * 0.55)
            }
        }
        // One small grey image, drawn smoothed at the full 32 blocks across (no seams between
        // blocks), and as sharp blocks when fewer (chapter 8's picture collapsing into blocks).
        guard let provider = CGDataProvider(data: Data(bytes) as CFData),
              let image = CGImage(width: columns, height: rows, bitsPerComponent: 8, bitsPerPixel: 8, bytesPerRow: columns,
                                  space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGBitmapInfo(rawValue: 0),
                                  provider: provider, decode: nil, shouldInterpolate: true, intent: .defaultIntent) else { return }
        var c = pen.ctx
        c.opacity *= opacity
        c.clip(to: Path(rect))
        c.draw(Image(decorative: image, scale: 1).interpolation(columns >= 32 ? .medium : .none), in: rect)
    }

    // MARK: Chapter 1

    static func recordsPicture(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect) {
        let k = Int(walkPicture(f.tau).rounded())
        mosaic(pen, f, rect, picture: k, columns: 32, opacity: 0.55)
        let w = f.world
        let p = w.position[k], R = w.rotation[k]
        for (i, X) in w.points.enumerated() {
            let (uv, z) = StoryWorld.project(X, p: p, R: R)
            guard z > 0.1, uv.x >= 0, uv.x <= StoryWorld.width, uv.y >= 0, uv.y <= StoryWorld.height,
                  simd_dot(w.normals[i], p - X) > 0 else { continue }
            pen.dot(f.px(uv, rect), radius: max(0.6, min(1.6, 3 / z)), StoryColour.ink, opacity: 0.55)
        }
    }

    /// One small frame per picture, newest on the right, under the picture panel.
    static func filmStrip(_ pen: StoryPen, _ f: StoryFrame, under rect: CGRect) {
        let k = walkPicture(f.tau)
        let fw = 9.0, fh = 7.0, gap = 2.0
        let y = rect.maxY + 6
        let fit = Int(rect.width / (fw + gap))
        let n = Int(k) + 1
        for i in 0..<min(n, fit) {
            let index = n - 1 - i
            let x = rect.maxX - Double(i + 1) * (fw + gap) + gap
            let fresh = StoryDraw.clamp(k - Double(index) + 0.5)
            pen.ctx.fill(Path(roundedRect: CGRect(x: x, y: y, width: fw, height: fh), cornerRadius: 1.5),
                         with: .color(StoryColour.ink.opacity((index == n - 1 ? 0.85 : 0.35) * fresh)))
        }
        pen.text("\(n) pictures", at: CGPoint(x: rect.minX, y: y + fh + 4), anchor: .topLeading, size: 10, weight: .semibold, opacity: 0.7)
    }

    /// Chapter 1: gyroscope and accelerometer, 2 s wide, in step with the walk; the record mark.
    static func sensorCurves(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect) {
        let w = f.world
        let now = walkPicture(f.tau) / 30
        let inner = rect.insetBy(dx: 10, dy: 8)
        let barH = 22.0
        let top = CGRect(x: inner.minX, y: inner.minY + barH + 4, width: inner.width, height: (inner.height - barH - 8) / 2)
        let low = CGRect(x: inner.minX, y: top.maxY + 4, width: inner.width, height: top.height)
        let span = 2.0, step = 4
        let i1 = w.sensorIndex(now), i0 = max(0, i1 - Int(span * StoryWorld.sensorRate))
        // Window placed so the newest sample is at the right end once 2 s have passed.
        func series(_ a: [SIMD3<Double>], _ axis: Int) -> [Double] {
            stride(from: i0, through: i1, by: step).map { a[$0][axis] }
        }
        let share = Double(i1 - i0) / (span * StoryWorld.sensorRate)
        let g = CGRect(x: top.minX, y: top.minY, width: top.width * max(0.02, share), height: top.height)
        let a = CGRect(x: low.minX, y: low.minY, width: low.width * max(0.02, share), height: low.height)
        for axis in 0..<3 {
            let o = [1.0, 0.7, 0.45][axis]
            pen.curve(series(w.gyro, axis), in: g, lo: -0.9, hi: 0.9, colour: StoryColour.gyro, width: 1.3, opacity: o)
            pen.curve(series(w.accel, axis), in: a, lo: -13, hi: 5, colour: StoryColour.accel, width: 1.3, opacity: o)
        }
        pen.tag("gyroscope", at: CGPoint(x: top.maxX, y: top.minY), anchor: .topTrailing, size: 10, colour: StoryColour.gyro)
        pen.tag("accelerometer", at: CGPoint(x: low.maxX, y: low.minY), anchor: .topTrailing, size: 10, colour: StoryColour.accel)
        // From 5 s: the time bar with the Record mark; before it, the map and the scale already start.
        let o = StoryDraw.clamp((f.tau - 5) / 0.4)
        if o > 0 {
            let bar = CGRect(x: inner.minX, y: inner.minY, width: inner.width, height: 4)
            let total = 90.0 / 30, mark = 1.6
            let filled = bar.width * min(1, now / total)
            let markX = bar.minX + bar.width * mark / total
            var q = pen
            q.ctx.opacity = o
            q.ctx.fill(Path(roundedRect: bar, cornerRadius: 2), with: .color(Color.white.opacity(0.12)))
            q.ctx.fill(Path(roundedRect: CGRect(x: bar.minX, y: bar.minY, width: min(filled, markX - bar.minX), height: 4), cornerRadius: 2),
                       with: .color(Color.appAccentFill.opacity(0.7)))
            if filled > markX - bar.minX {
                q.ctx.fill(Path(CGRect(x: markX, y: bar.minY, width: filled - (markX - bar.minX), height: 4)), with: .color(StoryColour.ink.opacity(0.7)))
            }
            q.dot(CGPoint(x: markX, y: bar.midY), radius: 4, .red)
            q.text("Record", at: CGPoint(x: markX + 7, y: bar.maxY + 3), anchor: .topLeading, size: 10, weight: .bold)
            q.tag("map and scale already start here", at: CGPoint(x: bar.minX, y: bar.minY - 6), anchor: .bottomLeading, size: 10,
                  edge: Color.appAccentFill, within: f.bounds)
        }
    }

    // MARK: Chapter 2

    /// The points of picture k (fractional: between two pictures the dots move), with what to highlight.
    static func followingPicture(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect) {
        let w = f.world, tau = f.tau
        let k = followPicture(tau)
        let ki = min(w.count - 1, Int(k))
        // 0 to 2 s: picture 90 as blocks; from full size to 240 rows, then the band of light, flattened.
        let still = StoryDraw.envelope(tau, -1, 2.6, fade: 0.6)
        if still > 0.003 {
            let fine = 1 - StoryDraw.ease(tau / 0.6)
            mosaic(pen, f, rect, picture: 90, columns: 32, opacity: 0.9 * still * (1 - fine * 0.999),
                   light: StoryDraw.clamp((tau - 0.6) / 1.0) * 1.4 - 0.2, flatten: StoryDraw.ease((tau - 1.2) / 0.6))
            if fine > 0.003 { mosaic(pen, f, rect, picture: 90, columns: 64, opacity: 0.9 * fine) }
        }
        mosaic(pen, f, rect, picture: ki, columns: 32, opacity: 0.22 * (1 - still))
        let ids = w.trackIDs[ki]
        // 2 to 4.5: corners pop in, strongest first, each with its ring of `minDistance`.
        if tau < 4.5 {
            let n = ids.count
            for (i, _) in ids.enumerated() {
                let appear = 2 + 2.2 * Double(i) / Double(max(1, n))
                guard tau >= appear else { continue }
                let e = StoryDraw.entrance(tau - appear)
                let p = f.px(w.trackPixels[ki][i], rect)
                pen.glow(p, radius: 1.8 * e.scale, StoryColour.ink, opacity: e.opacity, halo: 2.6)
                let ring = StoryDraw.envelope(tau, appear, appear + 0.15, fade: 0.05)
                if ring > 0 {
                    let r = Double(LiveTrackerConfig().minDistance) / StoryWorld.width * rect.width
                    pen.ring(p, radius: r, StoryColour.ink, width: 0.8, opacity: 0.6 * ring)
                }
            }
            return
        }
        // 4.5 to 9.5: slow, pictures 90 to 96; the gyro's ghost, the window, there and back.
        if tau < 9.5 {
            let kf = (tau - 4.5) / (5.0 / 6.0)
            let a = min(5, Int(kf)), u = kf - Double(a)
            let k0 = 90 + a, k1 = k0 + 1
            let gyroShare = StoryDraw.ease(u / 0.35), windowShare = StoryDraw.ease((u - 0.35) / 0.40)
            let highlighted = sixHighlighted(w, k0)
            for (i, id) in w.trackIDs[k0].enumerated() {
                let from = w.trackPixels[k0][i]
                guard let ghost = w.gyroPrediction(Int(id), from: k0) else { continue }
                let to = w.pixel(of: Int(id), in: k1) ?? ghost
                let g = from + (ghost - from) * gyroShare
                let pos = g + (to - g) * windowShare
                let ghostOpacity = StoryDraw.clamp(u / 0.1) * (1 - 0.5 * windowShare)
                pen.line(f.px(from, rect), f.px(from + (ghost - from) * gyroShare, rect), StoryColour.gyro, width: 1, opacity: 0.8 * ghostOpacity)
                pen.ring(f.px(ghost, rect), radius: 3, StoryColour.gyro, width: 1.2, opacity: ghostOpacity)
                pen.glow(f.px(pos, rect), radius: highlighted.contains(id) ? 2.4 : 1.6, StoryColour.ink, opacity: 1, halo: 2.4)
                if highlighted.contains(id) {
                    let half = Double(LiveTrackerConfig().window) / 2 / StoryWorld.width * rect.width
                    let wo = StoryDraw.envelope(u, 0.33, 0.78, fade: 0.05)
                    let box = f.px(g + (to - g) * windowShare, rect)
                    pen.ctx.stroke(Path(CGRect(x: box.x - half, y: box.y - half, width: 2 * half, height: 2 * half)),
                                   with: .color(StoryColour.ink.opacity(0.9 * wo)), lineWidth: 1)
                    // There and back: an arc from the new place to the old and back, with a tick.
                    let back = StoryDraw.clamp((u - 0.75) / 0.2)
                    if back > 0 {
                        let p0 = f.px(from, rect), p1 = f.px(to, rect)
                        var arc = Path()
                        let mid = CGPoint(x: (p0.x + p1.x) / 2 - (p1.y - p0.y) * 0.6 - 6, y: (p0.y + p1.y) / 2 + (p1.x - p0.x) * 0.6 - 6)
                        arc.move(to: p1); arc.addQuadCurve(to: p0, control: mid)
                        pen.ctx.stroke(arc.trimmedPath(from: 0, to: back), with: .color(StoryColour.ink.opacity(0.75)),
                                       style: StrokeStyle(lineWidth: 1, lineCap: .round, dash: [2, 2]))
                        if back >= 1 { pen.text("✓", at: CGPoint(x: p1.x + 8, y: p1.y - 8), size: 11, weight: .bold, colour: StoryColour.accel) }
                    }
                }
            }
            return
        }
        // 9.5 to 14: real speed with tails of 6 pictures; the three slipping points turn red and go.
        for (i, id) in ids.enumerated() {
            let p = f.px(w.trackPixels[ki][i], rect)
            var tail: [CGPoint] = [p]
            for back in 1...6 where ki - back >= 0 {
                guard let j = w.trackIndex(Int(id), in: ki - back), w.trackSince[ki - back][j] == w.trackSince[ki][i] else { break }
                tail.append(f.px(w.trackPixels[ki - back][j], rect))
            }
            let slipping = w.slipping.contains(id)
            let colour = slipping && ki >= StoryWorld.slipFrom + 3 ? StoryColour.danger : StoryColour.ink
            pen.polyline(tail, colour, width: 1, opacity: 0.45)
            let since = Double(ki - Int(w.trackSince[ki][i])) / 30
            let e = StoryDraw.entrance(ki > 96 && Int(w.trackSince[ki][i]) > 96 ? since : 1)
            pen.glow(p, radius: (slipping ? 2.6 : 1.7) * e.scale, colour, opacity: e.opacity, halo: 2.4)
            // Marked: the slipping points while red, and the new ones after the drop for a while.
            if slipping && ki >= StoryWorld.slipFrom + 3 { pen.ring(p, radius: 8, StoryColour.danger, width: 1.4) }
            let born = Int(w.trackSince[ki][i])
            if born > StoryWorld.slipDrop && ki - born < 24 {
                pen.ring(p, radius: 6, StoryColour.accel, width: 1.2, opacity: 1 - Double(ki - born) / 24)
            }
        }
        // The dropped ones shrink away over the next pictures.
        if ki >= StoryWorld.slipDrop && ki < StoryWorld.slipDrop + 8 {
            let s = 1 - Double(ki - StoryWorld.slipDrop) / 8
            for id in w.slipping {
                if let p = w.pixel(of: Int(id), in: StoryWorld.slipDrop - 1) {
                    pen.dot(f.px(p, rect), radius: 2.6 * s, StoryColour.danger, opacity: s)
                }
            }
        }
    }

    /// Six points spread over picture k for the slow beat.
    static func sixHighlighted(_ w: StoryWorld, _ k: Int) -> Set<Int32> {
        let anchors: [SIMD2<Double>] = [SIMD2(70, 70), SIMD2(160, 60), SIMD2(250, 75), SIMD2(80, 170), SIMD2(165, 175), SIMD2(250, 165)]
        var out = Set<Int32>()
        // Chosen at picture 90 and kept through the beat, as long as they are followed.
        let base = 90
        for a in anchors {
            var best: Int32? = nil, d = Double.infinity
            for (i, id) in w.trackIDs[base].enumerated() where w.pixel(of: Int(id), in: base + 6) != nil {
                let e = simd_length(w.trackPixels[base][i] - a)
                if e < d && !out.contains(id) { d = e; best = id }
            }
            if let b = best { out.insert(b) }
        }
        _ = k
        return out
    }

    /// Chapter 2's tags and counters over the picture.
    static func followingOverlay(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect) {
        let w = f.world, tau = f.tau
        let cfg = LiveTrackerConfig()
        pen.tag("\(cfg.workingHeight) rows", at: CGPoint(x: rect.minX + 10, y: rect.minY + 10), anchor: .topLeading, size: 11,
                opacity: StoryDraw.envelope(tau, 0.3, 2.2))
        let count = StoryDraw.envelope(tau, 2, 4.6)
        if count > 0 {
            let n = w.trackIDs[90].count
            let shown = min(n, Int(Double(n) * StoryDraw.clamp((tau - 2) / 2.2)))
            pen.tag("\(shown) of \(cfg.maxPoints) points", at: CGPoint(x: rect.maxX - 10, y: rect.minY + 10), anchor: .topTrailing,
                    size: 11, opacity: count)
        }
        let slow = StoryDraw.envelope(tau, 4.6, 9.5)
        if slow > 0 {
            let kf = (tau - 4.5) / (5.0 / 6.0)
            let k0 = 90 + min(5, max(0, Int(kf)))
            var gyroShift: [Double] = [], rest: [Double] = []
            for (i, id) in w.trackIDs[k0].enumerated() {
                guard let ghost = w.gyroPrediction(Int(id), from: k0), let to = w.pixel(of: Int(id), in: k0 + 1) else { continue }
                gyroShift.append(simd_length(ghost - w.trackPixels[k0][i]))
                rest.append(simd_length(to - ghost))
            }
            let text = String(format: "gyro %.1f px · left for the window %.1f px", median(gyroShift), median(rest))
            pen.tag(text, at: CGPoint(x: rect.midX, y: rect.maxY - 10), anchor: .bottom, size: 11, opacity: slow, edge: StoryColour.gyro)
            pen.tag("picture \(k0) → \(k0 + 1)", at: CGPoint(x: rect.minX + 10, y: rect.minY + 10), anchor: .topLeading, size: 11, opacity: slow)
        }
        let fast = StoryDraw.envelope(tau, 9.6, 14.0)
        if fast > 0 {
            let k = Int(followPicture(tau))
            pen.tag("\(w.trackIDs[min(w.count - 1, k)].count) points · picture \(k)", at: CGPoint(x: rect.minX + 10, y: rect.minY + 10),
                    anchor: .topLeading, size: 11, opacity: fast)
            let gate = StoryDraw.envelope(tau, 11, 12.5)
            if gate > 0 {
                pen.tag("more than \(storyNumber(Double(cfg.outlier))) px from the common motion: dropped",
                        at: CGPoint(x: rect.midX, y: rect.maxY - 10), anchor: .bottom, size: 11, colour: StoryColour.ink,
                        opacity: gate, edge: StoryColour.danger)
            }
        }
    }

    // MARK: Chapter 3

    static func clockArrows(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect) {
        let w = f.world
        let k = clockPicture
        let span = max(1, Int((StoryTyped.pairSpan * RecordingPassConfig().frameRate).rounded()))
        mosaic(pen, f, rect, picture: k, columns: 32, opacity: 0.2)
        let grow = StoryDraw.ease(f.tau / 1.2)
        for (i, id) in w.trackIDs[k].enumerated() {
            let a = w.trackPixels[k][i]
            let pa = f.px(a, rect)
            pen.dot(pa, radius: 1.4, StoryColour.ink, opacity: 0.8)
            guard let b = w.pixel(of: Int(id), in: k + span), i % 3 == 0 else { continue }
            let pb = f.px(a + 3 * (b - a) * grow, rect)
            pen.arrow(pa, pb, StoryColour.ink, width: 1, opacity: 0.7, head: 4)
        }
        pen.tag("\(storyNumber(1000 * StoryTyped.pairSpan)) ms apart · arrows 3× longer",
                at: CGPoint(x: rect.minX + 8, y: rect.minY + 8), anchor: .topLeading, size: 10, opacity: StoryDraw.envelope(f.tau, 0.2, 10.5),
                within: rect)
    }

    /// The turn rate at walk time t (true), by the sensor samples.
    static func rate(_ w: StoryWorld, _ t: Double) -> SIMD3<Double> {
        let x = t * StoryWorld.sensorRate
        let i = max(0, min(w.gyro.count - 2, Int(x.rounded(.down))))
        let s = StoryDraw.clamp(x - Double(i))
        return w.gyro[i] + (w.gyro[i + 1] - w.gyro[i]) * s
    }

    /// The gyro shift the curve shows at chapter 3's `tau`: from the true delay, swept through the
    /// search, then settled on the best; and the share of the bias still shown.
    static func clockShift(_ tau: Double) -> (shift: Double, bias: Double, sweep: Double) {
        let search = RecordingPassConfig().delaySearch
        let d = StoryWorld.delay
        if tau < 4 { return (0, 1, -1) }
        if tau < 6.4 {
            // Steps through the bracket, 2 ms at a time as the code's coarse search does.
            let s = StoryDraw.clamp((tau - 4) / 2.4)
            let x = -search + 2 * search * s
            let stepped = (x / 0.002).rounded() * 0.002
            return (stepped, 1, s)
        }
        let settle = StoryDraw.spring(tau - 6.4)
        let bias = 1 - StoryDraw.spring(tau - 7.0)
        return (search + (d - search) * settle, bias, 1)
    }

    static func clockCurves(_ pen: StoryPen, _ f: StoryFrame, _ rect: CGRect) {
        let w = f.world, tau = f.tau
        let inner = rect.insetBy(dx: 10, dy: 10)
        let costH = 0.26 * inner.height
        let plot = CGRect(x: inner.minX, y: inner.minY + 14, width: inner.width, height: inner.height - costH - 22)
        let cost = CGRect(x: inner.minX + inner.width * 0.25, y: plot.maxY + 8, width: inner.width * 0.5, height: costH - 6)
        let span = 8.0, n = 320
        let times = (0..<n).map { span * Double($0) / Double(n - 1) }
        let white = times.map { rate(w, $0) }
        // The largest component bold.
        var energy = SIMD3<Double>(0, 0, 0)
        for v in white { energy += v * v }
        let main = energy.x > energy.y ? (energy.x > energy.z ? 0 : 2) : (energy.y > energy.z ? 1 : 2)
        let lo = -0.9, hi = 0.9
        let whiteShare = StoryDraw.clamp(tau / 2)
        for axis in 0..<3 {
            pen.curve(white.map { $0[axis] }, in: plot, lo: lo, hi: hi, colour: StoryColour.ink,
                      width: axis == main ? 2 : 1, opacity: axis == main ? 0.95 : 0.4, upTo: whiteShare)
        }
        pen.text("from the pictures", at: CGPoint(x: plot.minX, y: inner.minY), anchor: .topLeading, size: 10, weight: .semibold,
                 opacity: StoryDraw.clamp(tau / 0.5))
        // The gyro, shifted by its delay (drawn 10 times larger) and with its bias.
        let cyan = StoryDraw.clamp((tau - 2) / 2)
        if cyan > 0 {
            let (s, biasShare, sweep) = clockShift(tau)
            let magnify = 10.0
            let shift = magnify * (StoryWorld.delay - s)
            let values = times.map { rate(w, $0 - shift) + biasShare * StoryWorld.gyroBias }
            for axis in 0..<3 {
                pen.curve(values.map { $0[axis] }, in: plot, lo: lo, hi: hi, colour: StoryColour.gyro,
                          width: axis == main ? 2 : 1, opacity: (axis == main ? 0.95 : 0.4) * cyan, upTo: cyan)
            }
            for axis in 0..<3 where axis == main {
                pen.curve(white.map { $0[axis] }, in: plot, lo: lo, hi: hi, colour: StoryColour.ink, width: 0.9, opacity: 0.9, upTo: whiteShare)
            }
            pen.text("gyroscope", at: CGPoint(x: plot.minX + 110, y: inner.minY), anchor: .topLeading, size: 10, weight: .semibold,
                     colour: StoryColour.gyro, opacity: cyan)
            pen.tag("shift drawn 10 times larger", at: CGPoint(x: plot.maxX, y: inner.minY - 4), anchor: .topTrailing, size: 10,
                    opacity: StoryDraw.envelope(tau, 2.4, 7.4) * cyan, edge: StoryColour.gyro)
            // The search bracket and the cost of each shift.
            let search = RecordingPassConfig().delaySearch
            let b = StoryDraw.envelope(tau, 4, 7.6)
            if b > 0 {
                let mid = plot.minX + plot.width * 0.5
                let half = plot.width * magnify * search / span
                pen.line(CGPoint(x: mid - half, y: plot.maxY - 4), CGPoint(x: mid + half, y: plot.maxY - 4), StoryColour.gyro, width: 1.4, opacity: b)
                for x in [mid - half, mid + half] {
                    pen.line(CGPoint(x: x, y: plot.maxY - 10), CGPoint(x: x, y: plot.maxY + 2), StoryColour.gyro, width: 1.4, opacity: b)
                }
                pen.text("±\(storyNumber(1000 * search)) ms", at: CGPoint(x: mid, y: plot.maxY - 8), anchor: .bottom, size: 10,
                         weight: .semibold, colour: StoryColour.gyro, opacity: b)
            }
            let c = StoryDraw.envelope(tau, 4, 10.5)
            if c > 0 {
                // Cost: squared difference of the two rates at each shift, the constant bias taken out.
                let xs = stride(from: -search, through: search + 1e-9, by: 0.002).map { $0 }
                let costs = xs.map { x -> Double in
                    var mean = SIMD3<Double>(0, 0, 0)
                    var diffs: [SIMD3<Double>] = []
                    for t in stride(from: 0.2, to: span, by: 0.05) {
                        let dv = rate(w, t - (StoryWorld.delay - x)) - rate(w, t)
                        diffs.append(dv); mean += dv
                    }
                    mean /= Double(diffs.count)
                    return diffs.map { simd_length_squared($0 - mean) }.reduce(0, +)
                }
                let top = costs.max() ?? 1
                let shown = sweep < 0 ? 0 : sweep
                var q = pen
                q.ctx.opacity = c
                q.curve(costs.map { $0 / top }, in: cost, lo: -0.05, hi: 1.05, colour: StoryColour.gyro, width: 1.4, upTo: shown)
                q.line(CGPoint(x: cost.minX, y: cost.maxY), CGPoint(x: cost.maxX, y: cost.maxY), Color.white, width: 0.6, opacity: 0.3)
                q.text("cost of each shift", at: CGPoint(x: cost.minX - 6, y: cost.midY), anchor: .trailing, size: 10, weight: .semibold, opacity: 0.7)
                if shown >= 1, let best = costs.indices.min(by: { costs[$0] < costs[$1] }) {
                    let x = cost.minX + cost.width * Double(best) / Double(costs.count - 1)
                    let y = cost.maxY - cost.height * (costs[best] / top + 0.05) / 1.1
                    q.glow(CGPoint(x: x, y: y), radius: 3, StoryColour.gyro)
                }
            }
            let readout = StoryDraw.envelope(tau, 7.5, 11)
            if readout > 0 {
                pen.tag("delay $d$ = \(storyNumber(1000 * StoryWorld.delay)) ms", at: CGPoint(x: plot.minX + 4, y: plot.minY + 6), anchor: .topLeading,
                        size: 13, opacity: readout, edge: StoryColour.gyro)
                pen.tag("$t_{imu} = t_{frame} + d$", at: CGPoint(x: plot.maxX - 4, y: plot.minY + 6), anchor: .topTrailing, size: 12, opacity: readout)
            }
            let biasTag = StoryDraw.envelope(tau, 6.9, 7.9)
            if biasTag > 0 {
                pen.tag("constant gap: the gyro's bias, taken out", at: CGPoint(x: plot.midX, y: plot.minY + 6), anchor: .top, size: 11,
                        opacity: biasTag, edge: StoryColour.gyro)
            }
        }
        pen.text("0 s", at: CGPoint(x: plot.minX, y: plot.maxY + 2), anchor: .topLeading, size: 9, opacity: 0.5)
        pen.text("\(Int(span)) s", at: CGPoint(x: plot.maxX, y: plot.maxY + 2), anchor: .topTrailing, size: 9, opacity: 0.5)
    }
}
