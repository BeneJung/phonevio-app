//
//  StoryDraw.swift
//  PhoneVIO
//
//  Drawing helpers of "How Our VIO works": the stage's colours, easing and springs, an
//  element's opacity over time, and dots, lines, frusta, arrows, plots and tags on a
//  GraphicsContext. Glow comes from pre-made round images, never from a live blur.
//

import SwiftUI
import UIKit
import simd

enum StoryColour {
    static let ink = Color(red: 0xF4 / 255, green: 0xF1 / 255, blue: 0xEA / 255)          // points, rays
    static let gyro = Color(red: 0x5A / 255, green: 0xC8 / 255, blue: 0xFA / 255)
    static let accel = Color(red: 0x63 / 255, green: 0xE6 / 255, blue: 0xBE / 255)
    static let tie = Color(red: 0xFF / 255, green: 0x6B / 255, blue: 0xD6 / 255)
    static let danger = Color.appDanger
    /// The result map's colours for the two paths (`ResultEngine.colour`, SessionDetail.swift).
    static let own = Color(uiColor: ResultEngine.own.colour)
    static let reference = Color(uiColor: ResultEngine.arkit.colour)
    static let top = Color.appNavy
    static let bottom = Color(red: 0x07 / 255, green: 0x14 / 255, blue: 0x2B / 255)
    static let panel = Color(red: 0x04 / 255, green: 0x0C / 255, blue: 0x1C / 255)
    static func guide(_ a: Double) -> Color { Color.white.opacity(a) }

    static func colour(_ c: SIMD3<Double>) -> Color { Color(red: c.x, green: c.y, blue: c.z) }
}

enum StoryDraw {
    // MARK: Time

    static func clamp(_ x: Double, _ a: Double = 0, _ b: Double = 1) -> Double { min(b, max(a, x)) }

    /// Cubic ease in and out on 0...1.
    static func ease(_ x: Double) -> Double {
        let u = clamp(x)
        return u < 0.5 ? 4 * u * u * u : 1 - pow(-2 * u + 2, 3) / 2
    }

    /// A critically damped spring after `t` seconds: 1 - (1 + w t) e^(-w t), w = 12 per second.
    static func spring(_ t: Double, w: Double = 12) -> Double {
        guard t > 0 else { return 0 }
        return 1 - (1 + w * t) * exp(-w * t)
    }

    /// Opacity of an element shown from `start` to `end` (s), fading in and out over `fade`.
    static func envelope(_ t: Double, _ start: Double, _ end: Double, fade: Double = 0.35) -> Double {
        clamp((t - start) / fade) * clamp((end - t) / fade)
    }

    /// An entrance `since` seconds ago: opacity, and size from 60 % to 100 %, in 0.25 s.
    static func entrance(_ since: Double) -> (opacity: Double, scale: Double) {
        let s = ease(since / 0.25)
        return (s, 0.6 + 0.4 * s)
    }

    static func mix(_ a: Double, _ b: Double, _ s: Double) -> Double { a + (b - a) * s }
    static func mix(_ a: CGPoint, _ b: CGPoint, _ s: Double) -> CGPoint {
        CGPoint(x: a.x + (b.x - a.x) * s, y: a.y + (b.y - a.y) * s)
    }
    static func mix(_ a: CGRect, _ b: CGRect, _ s: Double) -> CGRect {
        CGRect(x: mix(a.minX, b.minX, s), y: mix(a.minY, b.minY, s), width: mix(a.width, b.width, s), height: mix(a.height, b.height, s))
    }

    /// A small hash in 0..<1, the same on every run.
    static func hash(_ i: Int, _ j: Int = 0) -> Double {
        var z = UInt64(bitPattern: Int64(i &* 73856093 ^ j &* 19349663)) &+ 0x9E3779B97F4A7C15
        z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9
        z = (z ^ (z >> 27)) &* 0x94D049BB133111EB
        z ^= z >> 31
        return Double(z >> 11) / Double(1 << 53)
    }

    // MARK: Glow

    /// A soft round halo, white, made once.
    static let halo: UIImage = {
        let side: CGFloat = 48
        let format = UIGraphicsImageRendererFormat()
        format.scale = 2
        return UIGraphicsImageRenderer(size: CGSize(width: side, height: side), format: format).image { ctx in
            let colours = [UIColor.white.withAlphaComponent(0.55).cgColor, UIColor.white.withAlphaComponent(0.12).cgColor,
                           UIColor.white.withAlphaComponent(0).cgColor] as CFArray
            let gradient = CGGradient(colorsSpace: CGColorSpaceCreateDeviceRGB(), colors: colours, locations: [0, 0.4, 1])!
            let c = CGPoint(x: side / 2, y: side / 2)
            ctx.cgContext.drawRadialGradient(gradient, startCenter: c, startRadius: 0, endCenter: c, endRadius: side / 2, options: [])
        }
    }()
}

/// Drawing on a GraphicsContext, the stage's pieces.
struct StoryPen {
    var ctx: GraphicsContext
    let halo: GraphicsContext.ResolvedImage
    /// The reader's text size, followed moderately: 0.9 to 1.3 of the sizes written here.
    var textScale: Double

    init(_ ctx: GraphicsContext, textScale: Double = 1) {
        self.ctx = ctx
        self.textScale = StoryDraw.clamp(textScale, 0.9, 1.3)
        halo = ctx.resolve(Image(uiImage: StoryDraw.halo))
    }

    func dot(_ p: CGPoint, radius r: Double, _ colour: Color, opacity: Double = 1) {
        guard opacity > 0.003 else { return }
        ctx.fill(Path(ellipseIn: CGRect(x: p.x - r, y: p.y - r, width: 2 * r, height: 2 * r)), with: .color(colour.opacity(opacity)))
    }

    /// A dot with its halo; the halo takes the dot's colour through a colour-multiply layer only where asked (white otherwise).
    func glow(_ p: CGPoint, radius r: Double, _ colour: Color, opacity: Double = 1, halo h: Double = 3.2) {
        guard opacity > 0.003 else { return }
        var c = ctx
        c.opacity *= opacity * 0.9
        let s = r * h
        c.draw(halo, in: CGRect(x: p.x - s, y: p.y - s, width: 2 * s, height: 2 * s))
        dot(p, radius: r, colour, opacity: opacity)
    }

    func ring(_ p: CGPoint, radius r: Double, _ colour: Color, width: Double = 1, opacity: Double = 1) {
        guard opacity > 0.003 else { return }
        ctx.stroke(Path(ellipseIn: CGRect(x: p.x - r, y: p.y - r, width: 2 * r, height: 2 * r)), with: .color(colour.opacity(opacity)), lineWidth: width)
    }

    func line(_ a: CGPoint, _ b: CGPoint, _ colour: Color, width: Double = 1, opacity: Double = 1, dash: [CGFloat] = []) {
        guard opacity > 0.003 else { return }
        var p = Path()
        p.move(to: a); p.addLine(to: b)
        ctx.stroke(p, with: .color(colour.opacity(opacity)), style: StrokeStyle(lineWidth: width, lineCap: .round, dash: dash))
    }

    func polyline(_ pts: [CGPoint], _ colour: Color, width: Double = 1.5, opacity: Double = 1, dash: [CGFloat] = []) {
        guard opacity > 0.003, pts.count > 1 else { return }
        var p = Path()
        p.addLines(pts)
        ctx.stroke(p, with: .color(colour.opacity(opacity)), style: StrokeStyle(lineWidth: width, lineCap: .round, lineJoin: .round, dash: dash))
    }

    func arrow(_ a: CGPoint, _ b: CGPoint, _ colour: Color, width: Double = 1.6, opacity: Double = 1, head: Double = 7) {
        guard opacity > 0.003 else { return }
        let dx = b.x - a.x, dy = b.y - a.y
        let l = max(1e-6, (dx * dx + dy * dy).squareRoot())
        let ux = dx / l, uy = dy / l
        let h = min(head, 0.6 * l)
        var p = Path()
        p.move(to: a); p.addLine(to: b)
        p.move(to: CGPoint(x: b.x - h * ux + 0.5 * h * uy, y: b.y - h * uy - 0.5 * h * ux))
        p.addLine(to: b)
        p.addLine(to: CGPoint(x: b.x - h * ux - 0.5 * h * uy, y: b.y - h * uy + 0.5 * h * ux))
        ctx.stroke(p, with: .color(colour.opacity(opacity)), style: StrokeStyle(lineWidth: width, lineCap: .round, lineJoin: .round))
    }

    func text(_ s: String, at p: CGPoint, anchor: UnitPoint = .center, size: CGFloat = 12, weight: Font.Weight = .medium,
              colour: Color = StoryColour.ink, opacity: Double = 1, monospaced: Bool = false) {
        guard opacity > 0.003 else { return }
        var c = ctx
        c.opacity *= opacity
        let z = size * textScale
        let font: Font = monospaced ? .system(size: z, weight: weight, design: .monospaced) : .system(size: z, weight: weight)
        c.draw(Text(s).font(font).foregroundColor(colour), at: p, anchor: anchor)
    }

    /// Text that must stay within `width`: shrunk (to 0.6 of its size at most) until one line fits.
    func text(_ s: String, at p: CGPoint, anchor: UnitPoint = .center, size: CGFloat = 12, weight: Font.Weight = .medium,
              colour: Color = StoryColour.ink, opacity: Double = 1, within width: Double) {
        guard opacity > 0.003 else { return }
        var c = ctx
        c.opacity *= opacity
        var z = size * textScale
        var r = c.resolve(StoryMath.text(s, size: z).font(.system(size: z, weight: weight)).foregroundColor(colour))
        let natural = r.measure(in: CGSize(width: 10_000, height: 1000)).width
        if natural > width {
            z = max(0.6 * z, z * width / natural)
            r = c.resolve(StoryMath.text(s, size: z).font(.system(size: z, weight: weight)).foregroundColor(colour))
        }
        c.draw(r, at: p, anchor: anchor)
    }

    /// Text wrapped in `rect` (centred vertically); made smaller until it fits the rect, so it never runs out of it.
    func paragraph(_ s: String, in rect: CGRect, size: CGFloat = 10, weight: Font.Weight = .semibold, colour: Color = StoryColour.ink,
                   opacity: Double = 1, alignment: TextAlignment = .leading) {
        guard opacity > 0.003 else { return }
        var c = ctx
        c.opacity *= opacity
        var z = size * textScale
        var r = c.resolve(StoryMath.text(s, size: z).font(.system(size: z, weight: weight)).foregroundColor(colour))
        for _ in 0..<8 {
            let m = r.measure(in: CGSize(width: rect.width, height: 10_000))
            if m.height <= rect.height + 0.5 && m.width <= rect.width + 0.5 { break }
            z *= 0.9
            r = c.resolve(StoryMath.text(s, size: z).font(.system(size: z, weight: weight)).foregroundColor(colour))
        }
        let m = r.measure(in: CGSize(width: rect.width, height: 10_000))
        let x = alignment == .leading ? rect.minX : alignment == .trailing ? rect.maxX - m.width : rect.midX - m.width / 2
        c.draw(r, in: CGRect(x: x, y: rect.minY + max(0, (rect.height - m.height) / 2), width: m.width + 2, height: min(m.height, rect.height) + 1))
    }

    /// A tag: text on a small dark pill, so it reads over anything.
    @discardableResult
    func tag(_ s: String, at p: CGPoint, anchor: UnitPoint = .center, size: CGFloat = 12, colour: Color = StoryColour.ink,
             opacity: Double = 1, edge: Color? = nil, within bounds: CGRect? = nil) -> CGRect {
        guard opacity > 0.003 else { return .zero }
        var c = ctx
        c.opacity *= opacity
        // Wrapped to the bounds' width (less its margins) where it would not fit on one line.
        let room = (bounds?.width ?? 10_000) - 8 - 14
        let resolved = c.resolve(StoryMath.text(s, size: size * textScale).font(.system(size: size * textScale, weight: .semibold)).foregroundColor(colour))
        let m = resolved.measure(in: CGSize(width: room, height: 1000))
        let w = m.width + 14, h = m.height + 7
        var rect = CGRect(x: p.x - anchor.x * w, y: p.y - anchor.y * h, width: w, height: h)
        if let b = bounds {
            rect.origin.x = min(max(rect.minX, b.minX + 4), b.maxX - 4 - w)
            rect.origin.y = min(max(rect.minY, b.minY + 4), b.maxY - 4 - h)
        }
        let pill = Path(roundedRect: rect, cornerRadius: min(h / 2, 11))
        c.fill(pill, with: .color(StoryColour.panel.opacity(0.93)))
        c.stroke(pill, with: .color((edge ?? Color.white).opacity(edge == nil ? 0.14 : 0.7)), lineWidth: 1)
        c.draw(resolved, in: rect.insetBy(dx: 6, dy: 3))
        return rect
    }

    /// A camera as a small pyramid: centre p, turned by R (camera x right, y down, z forward).
    func frustum(_ p: SIMD3<Double>, _ R: simd_double3x3, size s: Double, projector: StoryProjector, colour: Color,
                 opacity: Double = 1, filled: Bool = false, width: Double = 1.2) {
        guard opacity > 0.003, let c = projector.point(p) else { return }
        let corners = [(-1.0, -0.75), (1.0, -0.75), (1.0, 0.75), (-1.0, 0.75)].compactMap { (x, y) -> CGPoint? in
            projector.point(p + s * (R * SIMD3(0.5 * x, 0.5 * y, 0.9)))
        }
        guard corners.count == 4 else { return }
        var face = Path()
        face.addLines(corners); face.closeSubpath()
        if filled { ctx.fill(face, with: .color(colour.opacity(opacity * 0.35))) }
        var edges = Path()
        for q in corners { edges.move(to: c); edges.addLine(to: q) }
        edges.addPath(face)
        ctx.stroke(edges, with: .color(colour.opacity(opacity)), style: StrokeStyle(lineWidth: width, lineJoin: .round))
        // The top edge marked, so the picture's up can be read.
        if let up = projector.point(p + s * (R * SIMD3(0, -0.62, 0.9))) {
            dot(up, radius: 1.6, colour, opacity: opacity)
        }
    }

    /// A panel: a dark rounded rectangle with a thin edge.
    func panel(_ rect: CGRect, opacity: Double, radius: CGFloat = 12) {
        guard opacity > 0.003 else { return }
        let p = Path(roundedRect: rect, cornerRadius: radius)
        ctx.fill(p, with: .color(StoryColour.panel.opacity(0.88 * opacity)))
        ctx.stroke(p, with: .color(Color.white.opacity(0.16 * opacity)), lineWidth: 1)
    }

    /// A curve of `values` over `rect`, from `lo` to `hi` (values beyond are clipped by the rect).
    func curve(_ values: [Double], in rect: CGRect, lo: Double, hi: Double, colour: Color, width: Double = 1.4, opacity: Double = 1,
               upTo share: Double = 1) {
        guard values.count > 1, opacity > 0.003 else { return }
        let n = max(2, Int(Double(values.count) * StoryDraw.clamp(share)))
        var pts: [CGPoint] = []
        pts.reserveCapacity(n)
        for i in 0..<n {
            let x = rect.minX + rect.width * Double(i) / Double(values.count - 1)
            let y = rect.maxY - rect.height * (values[i] - lo) / (hi - lo)
            pts.append(CGPoint(x: x, y: min(rect.maxY, max(rect.minY, y))))
        }
        polyline(pts, colour, width: width, opacity: opacity)
    }

    /// A round gauge with a needle, value 0...1 over the lower half-turn.
    func gauge(centre: CGPoint, radius r: Double, value: Double, label: String, colour: Color, opacity: Double) {
        guard opacity > 0.003 else { return }
        var arc = Path()
        arc.addArc(center: centre, radius: r, startAngle: .degrees(180), endAngle: .degrees(360), clockwise: false)
        ctx.stroke(arc, with: .color(Color.white.opacity(0.2 * opacity)), style: StrokeStyle(lineWidth: 3, lineCap: .round))
        var fill = Path()
        let v = StoryDraw.clamp(value)
        fill.addArc(center: centre, radius: r, startAngle: .degrees(180), endAngle: .degrees(180 + 180 * v), clockwise: false)
        ctx.stroke(fill, with: .color(colour.opacity(opacity)), style: StrokeStyle(lineWidth: 3, lineCap: .round))
        let a = Double.pi * (1 + v)
        line(centre, CGPoint(x: centre.x + 0.8 * r * cos(a), y: centre.y + 0.8 * r * sin(a)), colour, width: 1.5, opacity: opacity)
        dot(centre, radius: 2, colour, opacity: opacity)
        text(label, at: CGPoint(x: centre.x, y: centre.y + 10), anchor: .top, size: 10, weight: .semibold, opacity: 0.85 * opacity,
             within: 2 * r + 30)
    }
}

/// Formulas set as formulas. In a string, the part between two `$` is maths: letters are italic,
/// `!x` is a bold upright vector or matrix, `^2` and `_+` (or `^{..}`, `_{..}`) are raised and lowered,
/// the rest (digits, signs) is upright; all of it in the serif face. Text outside `$` is left as it is.
enum StoryMath {
    static func text(_ s: String, size: CGFloat) -> Text {
        s.contains("$") ? Text(attributed(s, size: size)) : Text(s)
    }

    /// A paragraph that is one formula on its own (shown centred on its own line).
    static func isDisplay(_ s: String) -> Bool {
        s.hasPrefix("$") && s.hasSuffix("$") && s.filter { $0 == "$" }.count == 2
    }

    static func attributed(_ s: String, size: CGFloat) -> AttributedString {
        var out = AttributedString()
        for (i, part) in s.split(separator: "$", omittingEmptySubsequences: false).enumerated() {
            out += i % 2 == 0 ? AttributedString(String(part)) : maths(String(part), size: size)
        }
        return out
    }

    static func maths(_ m: String, size: CGFloat) -> AttributedString {
        var out = AttributedString()
        func add(_ ch: Character, bold: Bool, level: Int, upright: Bool = false) {
            var a = AttributedString(String(ch))
            let z = level == 0 ? size : 0.7 * size
            var font = Font.system(size: z, weight: bold ? .bold : .regular, design: .serif)
            if ch.isLetter && !bold && !upright { font = font.italic() }
            a.font = font
            if level != 0 { a.baselineOffset = level > 0 ? 0.36 * size : -0.16 * size }
            out += a
        }
        let chars = Array(m)
        var i = 0
        var bold = false
        while i < chars.count {
            let ch = chars[i]
            if ch == "!" { bold = true; i += 1; continue }
            if (ch == "^" || ch == "_"), i + 1 < chars.count {
                let level = ch == "^" ? 1 : -1
                i += 1
                if chars[i] == "{" {
                    i += 1
                    // A word as an index (t_{frame}) is a name, not a product of letters: upright.
                    let word = (chars[i...].firstIndex(of: "}") ?? chars.count) - i > 1
                    while i < chars.count, chars[i] != "}" { add(chars[i], bold: false, level: level, upright: word); i += 1 }
                    i += 1
                } else {
                    add(chars[i], bold: false, level: level); i += 1
                }
                continue
            }
            add(ch, bold: bold, level: 0)
            bold = false
            i += 1
        }
        return out
    }
}

/// The card's words: plain sentences with a little markup, set so the eye finds what matters.
///
/// - `**term**`: a term, semibold;
/// - `{figure}`: a number with its unit, semibold, tabular digits, in the accent colour;
/// - `[g:…]`, `[a:…]`, `[p:…]`, `[r:…]`: words in the picture's colour for the gyroscope, the
///   accelerometer, the path and what is dropped (a darker form on the white card in light mode);
/// - `$…$`: a formula (StoryMath).
///
/// VoiceOver reads the sentence as written, without the marks.
enum StoryWords {
    enum Tone: Character { case gyro = "g", accel = "a", path = "p", reject = "r" }

    static func colour(_ tone: Tone) -> Color {
        switch tone {
        case .gyro: return adaptive(light: UIColor(red: 0x00 / 255, green: 0x6C / 255, blue: 0xA6 / 255, alpha: 1), dark: UIColor(StoryColour.gyro))
        case .accel: return adaptive(light: UIColor(red: 0x00 / 255, green: 0x7D / 255, blue: 0x5A / 255, alpha: 1), dark: UIColor(StoryColour.accel))
        case .path: return adaptive(light: UIColor(red: 0xB4 / 255, green: 0x55 / 255, blue: 0x00 / 255, alpha: 1), dark: UIColor.systemOrange)
        case .reject: return Color.appDanger
        }
    }

    private static func adaptive(light: UIColor, dark: UIColor) -> Color {
        Color(uiColor: UIColor { $0.userInterfaceStyle == .dark ? dark : light })
    }

    /// The sentence without its marks; a formula's marks (`!`, `^`, `_`, braces) taken out too.
    static func plain(_ s: String) -> String {
        var out = ""
        var inMaths = false
        var chars = Array(s)[...]
        while let ch = chars.first {
            chars = chars.dropFirst()
            if ch == "$" { inMaths.toggle(); continue }
            if inMaths {
                if "!^_{}".contains(ch) { continue }
                out.append(ch); continue
            }
            if ch == "*" && chars.first == "*" { chars = chars.dropFirst(); continue }
            if ch == "{" || ch == "}" || ch == "]" { continue }
            if ch == "[", chars.count >= 2, Tone(rawValue: chars.first!) != nil, chars.dropFirst().first == ":" {
                chars = chars.dropFirst(2); continue
            }
            out.append(ch)
        }
        return out
    }

    /// The sentence set for the card, at `size` points (the body size, for the formulas).
    static func attributed(_ s: String, size: CGFloat) -> AttributedString {
        var out = AttributedString()
        var bold = false, figure = false
        var tone: Tone? = nil
        var run = ""
        func flush() {
            guard !run.isEmpty else { return }
            // A figure stays on one line with its unit.
            var a = AttributedString(figure ? run.replacingOccurrences(of: " ", with: "\u{00A0}") : run)
            if figure {
                a.font = Font.body.weight(.semibold).monospacedDigit()
                a.foregroundColor = tone.map(colour) ?? Color.appAccent
            } else {
                if bold || tone != nil { a.font = Font.body.weight(.semibold) }
                if let t = tone { a.foregroundColor = colour(t) }
            }
            out += a
            run = ""
        }
        var chars = Array(s)[...]
        while let ch = chars.first {
            chars = chars.dropFirst()
            switch ch {
            case "$":
                flush()
                let end = chars.firstIndex(of: "$") ?? chars.endIndex
                // A formula is not broken across lines: its spaces do not break.
                out += StoryMath.maths(String(chars[chars.startIndex..<end]).replacingOccurrences(of: " ", with: "\u{00A0}"), size: size)
                chars = end < chars.endIndex ? chars[(end + 1)...] : chars[end...]
            case "*" where chars.first == "*":
                chars = chars.dropFirst(); flush(); bold.toggle()
            case "{": flush(); figure = true
            case "}": flush(); figure = false
            case "[" where chars.count >= 2 && Tone(rawValue: chars.first!) != nil && chars.dropFirst().first == ":":
                flush(); tone = Tone(rawValue: chars.first!); chars = chars.dropFirst(2)
            case "]" where tone != nil: flush(); tone = nil
            default: run.append(ch)
            }
        }
        flush()
        return out
    }
}
