//
//  MapView.swift
//  PhoneVIO live map
//
//  Draws what the odometry on the phone has so far: the path of the camera and the points
//  of its map, seen from a camera that can be turned with one finger and zoomed with two.
//  Gravity points down in the picture. A double tap returns to the starting view.
//
//  Drawn with Core Graphics a few times a second: some thousand small squares and one line
//  cost less than a millisecond of the main thread's time.
//

import UIKit
import SwiftUI
import simd
import os

final class MapView: UIView, UIGestureRecognizerDelegate {
    /// Called on a single tap. Set, a tap answers at once: the double tap that resets the view is
    /// switched off, since it would hold every single tap back until it is sure no second follows.
    var onTap: (() -> Void)? { didSet { arrangeTaps() } }
    private let doubleTap = UITapGestureRecognizer()
    private var singleTap: UITapGestureRecognizer?
    /// Larger text and marks for the full size view.
    var large = false { didSet { setNeedsDisplay() } }
    /// The colour of the path shown. On a recording's page each engine has its own.
    var pathColour = UIColor.systemOrange { didSet { setNeedsDisplay() } }
    /// What the colours mean, along the bottom where there is room (the live map; Peter Lehmann, 17 Dec 2026).
    var showsLegend = false { didSet { setNeedsDisplay() } }
    /// Other paths in the same world, drawn thinner under the one shown (other engines' results).
    var others: [(path: [SIMD3<Float>], colour: UIColor)] = [] { didSet { setNeedsDisplay() } }
    /// A place on the path that is marked: where the camera was at the moment the video shows.
    /// Drawn on layers of its own over the map, so that following the video frame by frame does
    /// not draw the map's points again.
    var marker: SIMD3<Float>? { didSet { if marker != oldValue { updateMarker() } } }
    /// The camera's viewing direction at the marker: drawn as a frustum there, else as a dot.
    var markerForward: SIMD3<Float>? { didSet { if markerForward != oldValue { updateMarker() } } }
    private let markerFill = CAShapeLayer(), markerLines = CAShapeLayer(), markerTop = CAShapeLayer()
    /// The camera's viewing direction at the start of the path, for its frustum there (a result's
    /// first pose). Live, the direction of the first picture of the map with a path is taken.
    var startForward: SIMD3<Float>? { didSet { setNeedsDisplay() } }
    private var liveStart: SIMD3<Float>?
    /// Places a tap can choose from; `onPick` is called with the index of the one nearest to a tap.
    var pickable: [SIMD3<Float>] = []
    var onPick: ((Int) -> Void)?
    /// The line of path length and points in the corner. Off on a recording's page, which has them as tiles.
    var showsCaption = true { didSet { setNeedsDisplay() } }

    private var shot: LiveMapSnapshot?
    private var yaw: Float = 0.5
    private var pitch: Float = 0.6
    private var zoom: Float = 1
    /// How far the view is moved by two fingers: in the map's units along the screen's right and down,
    /// so that zooming keeps what is under the fingers in place.
    private var shift = SIMD2<Float>(0, 0)
    private var reference: SIMD3<Float>?   // a horizontal direction that stays, so the view does not turn with the camera
    private var centre = SIMD3<Float>(0, 0, 0)
    private var radius: Float = 1
    private var hasExtent = false
    /// Points drawn at most instead of the view's own number (the result page's map filled in from the mesh).
    var pointLimit: Int? { didSet { setNeedsDisplay() } }
    private var maxDrawn: Int { pointLimit ?? (large ? 3000 : 600) }   // the small map has 150 points of side: more cannot be told apart (fewer since 17 Dec 2026: less drawing on the main thread)

    override init(frame: CGRect) {
        super.init(frame: frame)
        isOpaque = false
        backgroundColor = .clear
        contentMode = .redraw
        layer.cornerRadius = 12
        layer.masksToBounds = true
        isAccessibilityElement = true
        accessibilityLabel = "Map of the recording so far"
        // One finger turns the view, two move it; two also pinch, at the same time.
        let turn = UIPanGestureRecognizer(target: self, action: #selector(panned))
        turn.maximumNumberOfTouches = 1
        addGestureRecognizer(turn)
        let move = UIPanGestureRecognizer(target: self, action: #selector(moved))
        move.minimumNumberOfTouches = 2
        move.delegate = self
        addGestureRecognizer(move)
        let pinch = UIPinchGestureRecognizer(target: self, action: #selector(pinched))
        pinch.delegate = self
        addGestureRecognizer(pinch)
        for l in [markerFill, markerLines, markerTop] {
            l.lineJoin = .round
            l.fillColor = nil
            l.strokeColor = UIColor.systemYellow.cgColor
            layer.addSublayer(l)
        }
        markerFill.strokeColor = nil
        doubleTap.addTarget(self, action: #selector(doubleTapped))
        doubleTap.numberOfTapsRequired = 2
        arrangeTaps()
    }

    /// With `onTap`: one tap, answered at once. Without: one tap (to pick) and two (to reset).
    private func arrangeTaps() {
        if let old = singleTap { removeGestureRecognizer(old) }
        removeGestureRecognizer(doubleTap)
        let single = UITapGestureRecognizer(target: self, action: #selector(tapped))
        if onTap == nil {
            addGestureRecognizer(doubleTap)
            single.require(toFail: doubleTap)
        }
        addGestureRecognizer(single)
        singleTap = single
    }

    required init?(coder: NSCoder) { fatalError("not used") }

    func gestureRecognizer(_ g: UIGestureRecognizer, shouldRecognizeSimultaneouslyWith other: UIGestureRecognizer) -> Bool {
        (g is UIPinchGestureRecognizer && other is UIPanGestureRecognizer) || (g is UIPanGestureRecognizer && other is UIPinchGestureRecognizer)
    }

    /// Back to the standard view: not turned, not zoomed, not moved, the map in the middle.
    func resetView() {
        doubleTapped()
    }

    func reset() {
        shot = nil
        liveStart = nil
        reference = nil
        hasExtent = false
        yaw = 0.5; pitch = 0.6; zoom = 1; shift = .zero
        setNeedsDisplay()
    }

    func show(_ new: LiveMapSnapshot) {
        if new.path.isEmpty { liveStart = nil } else if liveStart == nil { liveStart = new.forward }
        shot = new
        updateExtent(new)
        accessibilityValue = new.metric ? String(format: "%.1f metres, %d points", new.pathLength, new.points.count)
                                        : "\(new.points.count) points, no scale yet"
        // Drawn at most every 0.5 s (small) or 0.25 s (large), 17 Dec 2026: the drawing runs on
        // the main thread, which also shows the camera picture and moves the tracked dots, and
        // the dots jumped while recording, when this map is shown. The newest snapshot is drawn.
        let now = CACurrentMediaTime(), gap = large ? 0.25 : 0.5
        if now - lastDrawn >= gap {
            lastDrawn = now
            setNeedsDisplay()
        } else if !drawPending {
            drawPending = true
            DispatchQueue.main.asyncAfter(deadline: .now() + gap - (now - lastDrawn)) { [weak self] in
                guard let self = self else { return }
                self.drawPending = false
                self.lastDrawn = CACurrentMediaTime()
                self.setNeedsDisplay()
            }
        }
    }
    private var lastDrawn: CFTimeInterval = 0
    private var drawPending = false

    @objc private func panned(_ g: UIPanGestureRecognizer) {
        let d = g.translation(in: self)
        g.setTranslation(.zero, in: self)
        yaw -= Float(d.x) * 0.012
        pitch = min(max(pitch + Float(d.y) * 0.012, 0.08), 1.5)
        setNeedsDisplay()
    }

    @objc private func moved(_ g: UIPanGestureRecognizer) {
        guard let k = projection()?.k, k > 0 else { return }
        let d = g.translation(in: self)
        g.setTranslation(.zero, in: self)
        shift += SIMD2<Float>(Float(d.x), Float(d.y)) / k
        setNeedsDisplay()
    }

    @objc private func pinched(_ g: UIPinchGestureRecognizer) {
        let before = projection()?.k ?? 0
        zoom = min(max(zoom * Float(g.scale), 0.3), 40)
        g.scale = 1
        // What is between the fingers stays there.
        if before > 0, let after = projection()?.k, after > 0, g.numberOfTouches >= 2 {
            let at = g.location(in: self)
            let from = SIMD2<Float>(Float(at.x - bounds.width / 2), Float(at.y - bounds.height / 2))
            shift += from / after - from / before
        }
        setNeedsDisplay()
    }

    @objc private func doubleTapped() {
        yaw = 0.5; pitch = 0.6; zoom = 1; shift = .zero
        setNeedsDisplay()
    }

    @objc private func tapped(_ tap: UITapGestureRecognizer) {
        if let onPick = onPick, !pickable.isEmpty, let view = projection() {
            let at = tap.location(in: self)
            var best = -1
            var least = CGFloat(40 * 40)   // a tap further than 40 points from the path chooses nothing
            for (index, place) in pickable.enumerated() {
                let c = view.place(place)
                let d = (c.x - at.x) * (c.x - at.x) + (c.y - at.y) * (c.y - at.y)
                if d < least { least = d; best = index }
            }
            if best >= 0 { onPick(best); return }
        }
        onTap?()
    }

    /// The view: gravity down, turned by `yaw` around the vertical and tilted by `pitch`.
    /// Gives the place of a point in the picture and the scale in points per unit.
    private func projection() -> (place: (SIMD3<Float>) -> CGPoint, k: Float)? {
        guard let s = shot, hasExtent, s.maps > 0 else { return nil }
        let up = simd_normalize(s.up)
        var ref = reference ?? SIMD3<Float>(0, 0, 1)
        ref -= simd_dot(ref, up) * up
        if simd_length(ref) < 0.1 {
            ref = abs(up.x) < 0.9 ? SIMD3<Float>(1, 0, 0) : SIMD3<Float>(0, 0, 1)
            ref -= simd_dot(ref, up) * up
        }
        let e1 = simd_normalize(ref), e2 = simd_cross(up, e1)
        let eye = cos(pitch) * (-cos(yaw) * e1 + sin(yaw) * e2) + sin(pitch) * up
        let into = -eye
        let right = simd_normalize(simd_cross(into, up))
        let above = simd_cross(right, into)
        let w = Float(bounds.width), h = Float(bounds.height)
        let k = min(w, h) / (2.3 * radius) * zoom
        let centre = self.centre, shift = self.shift
        return ({ q in
            let d = q - centre
            return CGPoint(x: CGFloat(w / 2 + k * (simd_dot(d, right) + shift.x)), y: CGFloat(h / 2 + k * (shift.y - simd_dot(d, above))))
        }, k)
    }

    /// A camera as a frustum on the screen: its tip and the four corners of its image plane, the
    /// top edge last two (the pyramid SLAM viewers draw, as ORB-SLAM3's DrawCurrentCamera: image
    /// plane w x 0.75 w at 0.6 w ahead). Only the viewing direction and gravity are known, not the
    /// roll: the image plane is level.
    private func frustumOnScreen(at position: SIMD3<Float>, looking forward: SIMD3<Float>, shot s: LiveMapSnapshot,
                                 view: (place: (SIMD3<Float>) -> CGPoint, k: Float)) -> (CGPoint, [CGPoint]) {
        let ahead = simd_normalize(forward)
        var side = simd_cross(ahead, simd_normalize(s.up))
        if simd_length(side) < 1e-3 { side = abs(ahead.x) < 0.9 ? SIMD3<Float>(1, 0, 0) : SIMD3<Float>(0, 1, 0) }
        side = simd_normalize(side)
        let lift = simd_cross(side, ahead)
        // A size in the room, so that it zooms with the map: 20 cm wide once there is a scale,
        // else a share of the map's extent; kept between 10 and 24 points on the screen
        // (36 on the large map), so that it neither vanishes nor covers the map.
        let world = s.metric ? Float(0.2) : 0.08 * radius
        let onScreen = min(max(world * view.k, 10), large ? 36 : 24)
        let halfW = onScreen / view.k / 2, halfH = 0.75 * halfW
        let depth = 0.6 * 2 * halfW
        let signs: [(Float, Float)] = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
        return (view.place(position), signs.map { view.place(position + depth * ahead + $0.0 * halfW * side + $0.1 * halfH * lift) })
    }

    /// The marker's layers: a yellow frustum where the camera was at the video's frame, or a dot
    /// without its direction. Only these layers change when the video moves on.
    private func updateMarker() {
        CATransaction.begin()
        CATransaction.setDisableActions(true)
        defer { CATransaction.commit() }
        guard let marker = marker, let s = shot, let view = projection() else {
            for l in [markerFill, markerLines, markerTop] { l.path = nil }
            return
        }
        if let forward = markerForward {
            let (apex, corners) = frustumOnScreen(at: marker, looking: forward, shot: s, view: view)
            let plane = CGMutablePath()
            plane.addLines(between: corners)
            plane.closeSubpath()
            markerFill.path = plane
            markerFill.fillColor = UIColor.systemYellow.withAlphaComponent(0.25).cgColor
            let lines = CGMutablePath()
            lines.addPath(plane)
            for c in corners { lines.move(to: apex); lines.addLine(to: c) }
            markerLines.path = lines
            markerLines.lineWidth = large ? 2 : 1.5
            markerLines.strokeColor = UIColor.systemYellow.cgColor
            let top = CGMutablePath()
            top.addLines(between: [corners[2], corners[3]])
            markerTop.path = top
            markerTop.lineWidth = large ? 3.5 : 2.5
        } else {
            let c = view.place(marker)
            let dot = CGPath(ellipseIn: CGRect(x: c.x - 6, y: c.y - 6, width: 12, height: 12), transform: nil)
            markerFill.path = dot
            markerFill.fillColor = UIColor.systemYellow.cgColor
            markerLines.path = dot
            markerLines.lineWidth = 1.5
            markerLines.strokeColor = UIColor.black.cgColor
            markerTop.path = nil
        }
    }

    /// Middle and size of what is shown: medians, so that a few far points do not shrink
    /// everything else. Followed smoothly; taken over at once when the scale changes.
    private func updateExtent(_ s: LiveMapSnapshot) {
        var sample = s.path
        let every = max(1, s.points.count / 600)
        var i = 0
        while i < s.points.count { sample.append(s.points[i]); i += every }
        guard sample.count >= 2 else { return }
        func middle(_ v: [Float]) -> Float { let o = v.sorted(); return o[o.count / 2] }
        let c = SIMD3<Float>(middle(sample.map { $0.x }), middle(sample.map { $0.y }), middle(sample.map { $0.z }))
        let far = sample.map { simd_distance($0, c) }.sorted()
        let r = max(far[min(far.count - 1, far.count * 9 / 10)], 1e-4)
        if !hasExtent || r > 1.5 * radius || r < radius / 1.5 {
            centre = c; radius = r
        } else {
            centre += 0.3 * (c - centre)
            radius += 0.3 * (r - radius)
        }
        hasExtent = true
        if reference == nil && s.hasMap { reference = s.forward }
    }

    override func draw(_ rect: CGRect) {
        // Where the camera was at the video's frame: on its own layers, over what is drawn here.
        updateMarker()
        guard let ctx = UIGraphicsGetCurrentContext() else { return }
        let lost = shot.map { $0.maps > 0 && !$0.located } ?? false
        ctx.setFillColor(UIColor.black.withAlphaComponent(0.62).cgColor)
        ctx.fill(bounds)
        let small = (large ? TextStyle.mapLabelLarge : TextStyle.mapLabel).uiFont
        func write(_ text: String, at point: CGPoint, color: UIColor = TextTone.onDark.uiColor, fromRight: Bool = false) {
            let attributes: [NSAttributedString.Key: Any] = [.font: small, .foregroundColor: color]
            let size = (text as NSString).size(withAttributes: attributes)
            (text as NSString).draw(at: CGPoint(x: fromRight ? point.x - size.width : point.x, y: point.y), withAttributes: attributes)
        }
        guard let s = shot, hasExtent, s.maps > 0 else {
            write("No map yet", at: CGPoint(x: 8, y: 6))   // what to do is said at the top of the picture
            return
        }
        guard let view = projection() else { return }
        let place = view.place, k = view.k
        let w = Float(bounds.width)

        // Points.
        let dot: CGFloat = large ? 2 : 1.5
        let every = max(1, s.points.count / maxDrawn)
        var i = 0
        if s.colors.count == s.points.count {
            // Each point in its own colour, a little larger so the colour can be seen.
            let side = dot + 1
            while i < s.points.count {
                let c = place(s.points[i]), rgb = s.colors[i]
                ctx.setFillColor(red: CGFloat(rgb.x) / 255, green: CGFloat(rgb.y) / 255, blue: CGFloat(rgb.z) / 255, alpha: 1)
                ctx.fill(CGRect(x: c.x - side / 2, y: c.y - side / 2, width: side, height: side))
                i += every
            }
        } else {
            let squares = CGMutablePath()
            while i < s.points.count {
                let c = place(s.points[i])
                squares.addRect(CGRect(x: c.x - dot / 2, y: c.y - dot / 2, width: dot, height: dot))
                i += every
            }
            ctx.addPath(squares)
            ctx.setFillColor(UIColor.white.withAlphaComponent(0.8).cgColor)
            ctx.fillPath()
        }

        // The other paths, under the one shown.
        for other in others where other.path.count >= 2 {
            ctx.setStrokeColor(other.colour.cgColor)
            ctx.setLineWidth(1.5)
            ctx.setLineJoin(.round)
            ctx.move(to: place(other.path[0]))
            for q in other.path.dropFirst() { ctx.addLine(to: place(q)) }
            ctx.strokePath()
        }
        // A camera as a frustum (the pyramid SLAM viewers draw, as ORB-SLAM3's DrawCurrentCamera:
        // image plane w x 0.75 w at 0.6 w ahead). Only the viewing direction and gravity are known,
        // not the roll: the image plane is drawn level. Its top edge is thicker.
        func frustum(at position: SIMD3<Float>, looking forward: SIMD3<Float>, colour: UIColor, fill: Bool) {
            let (apex, corners) = frustumOnScreen(at: position, looking: forward, shot: s, view: view)
            ctx.setLineJoin(.round)
            if fill {
                ctx.setFillColor(colour.withAlphaComponent(0.25).cgColor)
                ctx.addLines(between: corners)
                ctx.closePath()
                ctx.fillPath()
            }
            ctx.setStrokeColor(colour.cgColor)
            ctx.setLineWidth(large ? 2 : 1.5)
            ctx.addLines(between: corners)
            ctx.closePath()
            for c in corners { ctx.move(to: apex); ctx.addLine(to: c) }
            ctx.strokePath()
            ctx.setLineWidth(large ? 3.5 : 2.5)
            ctx.addLines(between: [corners[2], corners[3]])
            ctx.strokePath()
        }

        // Path.
        if s.path.count >= 2 {
            ctx.setStrokeColor(pathColour.cgColor)
            ctx.setLineWidth(large ? 2.5 : 2)
            ctx.setLineJoin(.round)
            ctx.move(to: place(s.path[0]))
            for q in s.path.dropFirst() { ctx.addLine(to: place(q)) }
            ctx.strokePath()
            if let first = startForward ?? liveStart {
                frustum(at: s.path[0], looking: first, colour: .white, fill: false)
            } else {
                let start = place(s.path[0])
                ctx.setStrokeColor(UIColor.white.cgColor)
                ctx.setLineWidth(1.5)
                ctx.strokeEllipse(in: CGRect(x: start.x - 4, y: start.y - 4, width: 8, height: 8))
            }
        }
        // The camera now as a frustum, green (red while lost); the start as one in white.
        frustum(at: s.position, looking: s.forward, colour: lost ? .systemRed : .systemGreen, fill: true)


        // Texts.
        if lost {
            write("Tracking lost · restarting", at: CGPoint(x: 8, y: 6), color: .systemRed)
        } else if !showsCaption {
            // said beside the map
        } else if s.metric {
            write(s.points.isEmpty ? String(format: "%.1f m", s.pathLength)
                                   : String(format: "%.1f m  ·  %d points", s.pathLength, s.points.count), at: CGPoint(x: 8, y: 6))
        } else {
            write("\(s.points.count) points  ·  no scale yet", at: CGPoint(x: 8, y: 6))
        }
        if s.metric {
            // A bar of a round length, about a quarter of the width.
            let target = Double(w) / 4 / Double(k)
            let power = pow(10, floor(log10(target)))
            let length = [5.0, 2.0, 1.0].map { $0 * power }.first { $0 <= target } ?? power
            let px = CGFloat(length * Double(k))
            let y = bounds.height - 10, x1 = bounds.width - 10
            ctx.setStrokeColor(UIColor.white.cgColor)
            ctx.setLineWidth(2)
            ctx.move(to: CGPoint(x: x1 - px, y: y))
            ctx.addLine(to: CGPoint(x: x1, y: y))
            ctx.strokePath()
            let label = length >= 1 ? String(format: "%g m", length) : String(format: "%g cm", length * 100)
            write(label, at: CGPoint(x: x1, y: y - small.lineHeight - 3), fromRight: true)
        }
        // What the colours mean, where there is room for it.
        if showsLegend && bounds.width >= 250 {
            // Short, each word in the colour of what it names (21 Dec 2026; the sentence before
            // ran under the switches): the path as a line, the camera at the start and the camera
            // now with the icons of the results page's legend (22 Dec 2026).
            var x: CGFloat = 8
            let y = bounds.height - small.lineHeight - 6, middle = y + small.lineHeight / 2
            func name(_ word: String, _ colour: UIColor) {
                write(word, at: CGPoint(x: x, y: y), color: colour)
                x += (word as NSString).size(withAttributes: [.font: small]).width + 10
            }
            func camera(_ colour: UIColor, filled: Bool) {
                let box = CGRect(x: x, y: middle - 6.5, width: 17, height: 13)
                if filled {
                    ctx.setFillColor(colour.withAlphaComponent(0.3).cgColor)
                    ctx.addPath(FrustumIcon(plane: true).path(in: box).cgPath)
                    ctx.fillPath()
                }
                ctx.setStrokeColor(colour.cgColor)
                ctx.setLineWidth(1.2)
                ctx.setLineJoin(.round)
                ctx.addPath(FrustumIcon().path(in: box).cgPath)
                ctx.strokePath()
                x += box.width + 4
            }
            ctx.setFillColor(pathColour.cgColor)
            ctx.addPath(UIBezierPath(roundedRect: CGRect(x: x, y: middle - 1.5, width: 14, height: 3), cornerRadius: 1.5).cgPath)
            ctx.fillPath()
            x += 14 + 4
            name("path", pathColour)
            camera(.white, filled: false)
            name("start", .white)
            let now: UIColor = lost ? .systemRed : .systemGreen   // as the camera on the map
            camera(now, filled: true)
            name("current pose", now)
        }
        if lost {
            ctx.setStrokeColor(UIColor.systemRed.cgColor)
            ctx.setLineWidth(4)
            ctx.stroke(bounds)
        }
    }
}
