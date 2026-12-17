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

final class MapView: UIView {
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
    var marker: SIMD3<Float>? { didSet { setNeedsDisplay() } }
    /// Places a tap can choose from; `onPick` is called with the index of the one nearest to a tap.
    var pickable: [SIMD3<Float>] = []
    var onPick: ((Int) -> Void)?
    /// The line of path length and points in the corner. Off on a recording's page, which has them as tiles.
    var showsCaption = true { didSet { setNeedsDisplay() } }

    private var shot: LiveMapSnapshot?
    private var yaw: Float = 0.5
    private var pitch: Float = 0.6
    private var zoom: Float = 1
    private var reference: SIMD3<Float>?   // a horizontal direction that stays, so the view does not turn with the camera
    private var centre = SIMD3<Float>(0, 0, 0)
    private var radius: Float = 1
    private var hasExtent = false
    private var maxDrawn: Int { large ? 6000 : 1500 }   // the small map has 150 points of side: more cannot be told apart

    override init(frame: CGRect) {
        super.init(frame: frame)
        isOpaque = false
        backgroundColor = .clear
        contentMode = .redraw
        layer.cornerRadius = 12
        layer.masksToBounds = true
        isAccessibilityElement = true
        accessibilityLabel = "Map of the recording so far"
        addGestureRecognizer(UIPanGestureRecognizer(target: self, action: #selector(panned)))
        addGestureRecognizer(UIPinchGestureRecognizer(target: self, action: #selector(pinched)))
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

    /// Back to the standard view: not turned, not zoomed.
    func resetView() {
        doubleTapped()
    }

    func reset() {
        shot = nil
        reference = nil
        hasExtent = false
        yaw = 0.5; pitch = 0.6; zoom = 1
        setNeedsDisplay()
    }

    func show(_ new: LiveMapSnapshot) {
        shot = new
        updateExtent(new)
        accessibilityValue = new.metric ? String(format: "%.1f metres, %d points", new.pathLength, new.points.count)
                                        : "\(new.points.count) points, no scale yet"
        setNeedsDisplay()
    }

    @objc private func panned(_ g: UIPanGestureRecognizer) {
        let d = g.translation(in: self)
        g.setTranslation(.zero, in: self)
        yaw -= Float(d.x) * 0.012
        pitch = min(max(pitch + Float(d.y) * 0.012, 0.08), 1.5)
        setNeedsDisplay()
    }

    @objc private func pinched(_ g: UIPinchGestureRecognizer) {
        zoom = min(max(zoom * Float(g.scale), 0.3), 12)
        g.scale = 1
        setNeedsDisplay()
    }

    @objc private func doubleTapped() {
        yaw = 0.5; pitch = 0.6; zoom = 1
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
        let centre = self.centre
        return ({ q in
            let d = q - centre
            return CGPoint(x: CGFloat(w / 2 + k * simd_dot(d, right)), y: CGFloat(h / 2 - k * simd_dot(d, above)))
        }, k)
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
        // Path.
        if s.path.count >= 2 {
            ctx.setStrokeColor(pathColour.cgColor)
            ctx.setLineWidth(large ? 2.5 : 2)
            ctx.setLineJoin(.round)
            ctx.move(to: place(s.path[0]))
            for q in s.path.dropFirst() { ctx.addLine(to: place(q)) }
            ctx.strokePath()
            let start = place(s.path[0])
            ctx.setStrokeColor(UIColor.white.cgColor)
            ctx.setLineWidth(1.5)
            ctx.strokeEllipse(in: CGRect(x: start.x - 4, y: start.y - 4, width: 8, height: 8))
        }
        // The camera now, with the direction it looks in.
        let here = place(s.position)
        let ahead = place(s.position + 0.35 * radius / zoom * simd_normalize(s.forward))
        let mark = lost ? UIColor.systemRed : UIColor.systemGreen
        ctx.setStrokeColor(mark.cgColor)
        ctx.setLineWidth(2)
        ctx.move(to: here)
        ctx.addLine(to: ahead)
        ctx.strokePath()
        ctx.setFillColor(mark.cgColor)
        ctx.fillEllipse(in: CGRect(x: here.x - 5, y: here.y - 5, width: 10, height: 10))

        // Where the camera was at the moment the video shows.
        if let marker = marker {
            let c = place(marker)
            ctx.setFillColor(UIColor.systemYellow.cgColor)
            ctx.fillEllipse(in: CGRect(x: c.x - 6, y: c.y - 6, width: 12, height: 12))
            ctx.setStrokeColor(UIColor.black.cgColor)
            ctx.setLineWidth(1.5)
            ctx.strokeEllipse(in: CGRect(x: c.x - 6, y: c.y - 6, width: 12, height: 12))
        }

        // Texts.
        if lost {
            write("Map lost: slower, a new one starts", at: CGPoint(x: 8, y: 6), color: .systemRed)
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
        if showsLegend && bounds.width >= 250 {
            let legend = s.colors.count == s.points.count && !s.points.isEmpty
                ? "Points: camera colour · orange: path · green: phone"
                : "Points: white (no colour yet) · orange: path · green: phone"
            write(legend, at: CGPoint(x: 8, y: bounds.height - small.lineHeight - 6), color: UIColor(white: 0.85, alpha: 1))
        }
        if lost {
            ctx.setStrokeColor(UIColor.systemRed.cgColor)
            ctx.setLineWidth(4)
            ctx.stroke(bounds)
        }
    }
}

/// What the phone worked out from one recording, in words.
struct MapSummary {
    var shot: LiveMapSnapshot
    var duration = 0.0
    var pathLength = 0.0
    var points = 0
    var byVision = 0.0     // share of the frames located against the map
    var maps = 0
    var metric = false
    var saved = false
    var preview = true          // from the tracker that ran while recording
    var delay: Double?          // s between camera and IMU clock, if measured from the recording
    var seconds = 0.0           // time the computation took
    var engine: String?         // set if not our own odometry
    var framesGiven = 0
    var delayAssumed = 0.015    // s, used where the delay could not be measured
    var loopClosing: Bool?      // whether loop closing was on for this result
    var loops: Int?             // our own odometry: places recognised
    // The distance between start and end of the same recording with the other setting of loop
    // closing: for our own odometry from the same run, for ORB-SLAM3 from an earlier one.
    var otherEnd: (closed: Bool, gap: Double)?
    var dark = 0.0              // our own odometry: share of the frames too dark to see by
    var readoutMeasured: Double?   // s, rolling shutter: the readout time measured from this recording
    var readoutTrusted = false     // ... and whether the measurement found a clear value
    var readoutUsed = 0.0          // s, the readout time the result was corrected with (0: not corrected)
    var fitReadout: Double?        // s, and k1: found by the whole fit as two of its unknowns (a setting of the variant)
    var fitK1: Double?
    var stored = false          // read from the recording's folder, not computed just now
    var coverage = 1.0          // share of the frames given that the path has a pose for
    var fastest: Double?        // m/s, highest speed over half a second of the path (ORB-SLAM3 and ARKit)
    var reference = false       // ARKit's own path as recorded, not a result of ours
    var arkit: ArkitComparison? // how far the engine's own path is from ARKit's (before ARKit changed anything)
    var assist: ArkitAssist?    // set if ARKit chose between runs or corrected the size
    var arkitUnfit = false      // ARKit was asked for as the reference, but its own path jumps
    var arkitImpossible = false // ARKit was asked for as the reference, but the recording was made without ARKit (5 Dec 2026)
    var rates: String?          // two rates joined by the light: what was done, in words
    var tuned: [String] = []    // a variant: the values changed from the standard, in words (Tuning.swift)
    var tuning: [String: Double] = [:]   // ... and by their names in the code
    var breaks: [Double] = []   // s, our own odometry: how long each break between two maps was, where the log says
    var timing: PassTiming?     // how long each stage took, and the phone's state (timing.json)
    var scaledDecode = false    // the decoder gave the pictures at the working size (our own method's setting)
    var trackerPath: String?    // our own method: where the points were followed, if not the standard way (vImage, GPU)

    /// 2 m within half a second: more than walking and a swung arm together can do. A path
    /// with that in it has jumped. (Limit set on 80 runs over 7 recordings: every run more
    /// than 10 m off shows it, no run under 20 cm does but one; a path that is 50 cm off
    /// because its scale is wrong does not show it, and nothing here detects that.)
    static let implausibleSpeed = 4.0

    /// Metres between the first and the last position.
    var startToEnd: Double? {
        guard metric, let first = shot.path.first, shot.path.count >= 2 else { return nil }
        return Double(simd_distance(first, shot.position))
    }

    /// One group of facts about a result, as the recording's page shows it under "Details".
    struct Section: Identifiable {
        let title: String
        var rows: [DetailRow]
        var id: String { title }
    }

    private func size(_ scale: Double) -> String {
        abs(scale - 1) < 0.005 ? "the same size" : String(format: "%.0f %% %@", 100 * abs(scale - 1), scale > 1 ? "larger" : "smaller")
    }

    /// Everything known about the result, in four groups: the path, the camera and the
    /// computation, how it stands against ARKit, and the settings it was computed with.
    var sections: [Section] {
        var path: [DetailRow] = [], camera: [DetailRow] = [], against: [DetailRow] = [], settings: [DetailRow] = []
        let who = reference ? "ARKit, while recording" : engine ?? (preview ? "\(MethodNames.own), while recording (preview)" : MethodNames.own)
        path.append(DetailRow(label: "Computed by", value: who, note: reference ? "Apple's own odometry. Not our work: it is here to compare with." : nil))
        if metric {
            path.append(DetailRow(label: "Path", value: String(format: "%.2f m in %.0f s", pathLength, duration)))
            if let gap = startToEnd, pathLength > 0 {
                let closed = loopClosing ?? false
                let note = reference ? "ARKit moves its path when it recognises a place."
                    : coverage < 0.9 ? String(format: "The path covers only %.0f %% of the recording, so this says nothing about drift.", 100 * coverage)
                    : closed && loops == 0 ? "Loop closing was on, but no place was recognised: this is the drift."
                    : closed ? "Loop closing was on: a loop that was recognised is already corrected."
                             : "After a walk back to the start, this is the drift."
                path.append(DetailRow(label: "Start to end", value: String(format: "%.2f m (%.1f %% of the path)", gap, 100 * gap / pathLength), note: note))
                if let other = otherEnd, coverage >= 0.9, !reference {
                    path.append(DetailRow(label: other.closed ? "With loop closing" : "Without loop closing",
                                          value: String(format: "%.2f m (%.1f %%)", other.gap, 100 * other.gap / pathLength),
                                          note: engine != nil ? "From an earlier computation." : "From the same computation."))
                }
            }
        } else {
            path.append(DetailRow(label: "Path", value: String(format: "%.0f s, without a scale", duration),
                                  note: "The motion was too short or too even for the accelerometer to fix the size. Nothing here is in metres."))
        }
        if reference {
            path.append(DetailRow(label: "Map points", value: "none", note: "ARKit gives no map points to the app."))
        } else {
            path.append(DetailRow(label: "Map points", value: points.formatted()))
            if byVision >= 0 {
                path.append(DetailRow(label: "Located by the pictures", value: String(format: "%.0f %% of the pictures", 100 * byVision),
                                      note: engine != nil ? String(format: "Of %d pictures given; the path covers %.0f s.", framesGiven, duration) : nil))
            }
            if engine == nil && !preview {
                let lost = max(maps - 1, 0)
                path.append(DetailRow(label: "Map lost", value: lost == 0 ? "never" : lost == 1 ? "once" : "\(lost) times",
                                      note: lost > 0 ? "A new map starts each time; the motion sensors carry the path across." : nil))
            }
            if let loops = loops { path.append(DetailRow(label: "Places seen again", value: "\(loops)")) }
        }

        if engine == nil && !preview && !reference {
            if let delay = delay {
                camera.append(DetailRow(label: "Camera delay", value: String(format: "%.0f ms", 1000 * delay),
                                        note: "How far the pictures are behind the motion sensors, measured from this recording."))
            } else {
                camera.append(DetailRow(label: "Camera delay", value: String(format: "%.0f ms, assumed", 1000 * delayAssumed),
                                        note: "Not measurable from this recording."))
            }
            if let measured = readoutMeasured {
                camera.append(readoutTrusted
                    ? DetailRow(label: "Readout time, by counting points", value: String(format: "%.1f ms", 1000 * abs(measured)),
                                note: "How long the sensor takes to read a picture" + (measured < 0 ? ", from the bottom row up" : "") + ". Rough: good to several ms.")
                    : DetailRow(label: "Readout time, by counting points", value: "not clear",
                                note: "Too dark, too short or too little motion."))
            }
            if readoutUsed != 0 { camera.append(DetailRow(label: "Corrected for a readout time of", value: String(format: "%.1f ms", 1000 * readoutUsed))) }
            if let r = fitReadout, let k = fitK1 {
                camera.append(DetailRow(label: "Readout time, from the whole fit", value: String(format: "%.1f ms", 1000 * r)))
                camera.append(DetailRow(label: "Lens distortion, from the whole fit", value: String(format: "%.3f", k),
                                        note: "First radial term; 0.01 moves a point near the edge by about a quarter of a pixel. Both were used for this result."))
            }
            if let rates = rates { camera.append(DetailRow(label: "Pictures used", note: rates.prefix(1).uppercased() + rates.dropFirst() + ".")) }
        }
        if seconds > 0 && !reference { camera.append(DetailRow(label: "Computed in", value: String(format: "%.0f s", seconds))) }
        if let timing = timing, !reference {
            for (name, value) in timing.lines { camera.append(DetailRow(label: name, value: value)) }
        }

        if let assist = assist {
            against.append(DetailRow(label: "ARKit-assisted", value: "yes",
                                     note: assist.candidates.count > 1
                                        ? "Of \(assist.candidates.count) runs the one nearest to ARKit's path was kept"
                                          + (assist.candidates.indices.contains(assist.kept) ? " (\(assist.candidates[assist.kept].name))." : ".")
                                        : nil))
            if let scale = assist.scaleApplied { against.append(DetailRow(label: "Size set to ARKit's", value: size(scale))) }
            if let before = arkit { against.append(DetailRow(label: "From ARKit's path, by itself", value: String(format: "%.0f cm", 100 * before.rmse))) }
            if let after = assist.rmseAfter { against.append(DetailRow(label: "From ARKit's path, now", value: String(format: "%.0f cm", 100 * after))) }
        } else if let c = arkit {
            against.append(DetailRow(label: "From ARKit's path", value: String(format: "%.0f cm", 100 * c.rmse),
                                     note: "On average, once one path is turned and moved onto the other; sizes left as they are. ARKit is not the truth."))
            against.append(DetailRow(label: "ARKit's path is", value: size(c.scale)))
        }
        if arkitUnfit { against.append(DetailRow(label: "ARKit as reference", value: "not used", note: "ARKit's own path jumps in this recording.")) }

        if let closing = loopClosing, !reference { settings.append(DetailRow(label: "Loop closing", value: closing ? "on" : "off")) }
        if scaledDecode { settings.append(DetailRow(label: "Small pictures from the decoder", value: "on")) }
        if let way = trackerPath { settings.append(DetailRow(label: "Tracker ran on", value: way)) }
        if !tuned.isEmpty { settings.append(DetailRow(label: "Changed from the standard", note: tuned.joined(separator: ", ") + ".")) }
        // Under the settings, not "Against ARKit": a recording without ARKit has nothing to show there.
        if arkitImpossible {
            settings.append(DetailRow(label: "ARKit as reference", value: "not possible", note: "Recorded without ARKit: there is no ARKit path to choose by."))
        }
        if saved && !reference { settings.append(DetailRow(label: "Saved", value: "with the recording", note: "In its folder phone_vio; the export button sends it.")) }

        return [Section(title: "Path", rows: path), Section(title: "Camera and computation", rows: camera),
                Section(title: "Against ARKit", rows: against), Section(title: "Settings used", rows: settings)].filter { !$0.rows.isEmpty }
    }
}

/// What the recording itself was like, whatever is computed from it: read from the logs the
/// app writes while recording (guidance.csv, camera.csv) and the frame table (odometry.csv).
struct RecordingQuality {
    var darkShare: Double?      // share of the frames looked at that were too dark
    var focalChange: Double?    // (largest - smallest) / median focal length over the recording
    var focusLocked: Bool?      // the lens was held for most of the recording
    var framesLost = 0          // left out by the encoder
    var gaps = 0                // times a frame came more than 2.5 frame intervals after the one before

    init(directory: URL) {
        let hints = readNumberTable(directory.appendingPathComponent("guidance.csv"))
        if let brightness = hints["brightness"]?.filter({ $0.isFinite && $0 > 0 }), brightness.count >= 10 {
            let limit = Double(GuidanceConfig().darkBelow)
            darkShare = Double(brightness.filter { $0 < limit }.count) / Double(brightness.count)
        }
        let frames = readNumberTable(directory.appendingPathComponent("odometry.csv"))
        if let fx = frames["fx"]?.filter({ $0.isFinite && $0 > 0 }), fx.count >= 10, let low = fx.min(), let high = fx.max() {
            focalChange = (high - low) / median(fx)
        }
        if let t = frames["timestamp"], t.count >= 10 {
            var steps: [Double] = []
            for k in 1..<t.count { steps.append(t[k] - t[k - 1]) }
            let usual = median(steps)
            gaps = steps.filter { $0 > 2.5 * usual }.count
        }
        let camera = readNumberTable(directory.appendingPathComponent("camera.csv"))
        if let locked = camera["focus_locked"]?.filter({ $0.isFinite }), locked.count >= 3 {
            focusLocked = locked.reduce(0, +) / Double(locked.count) > 0.5
        }
        if let lost = camera["dropped_frames"]?.filter({ $0.isFinite }).last { framesLost = Int(lost) }
    }
}

/// A result in plain words: a verdict, and under it what speaks against the result, each
/// with what to do about it next time. Limits are set from the phone's recordings of
/// 30 Nov 2026 (docs/OWN_VIO.md).
struct Verdict {
    enum Grade: Int { case good = 0, fair, poor }
    var grade = Grade.good
    var reasons: [String] = []
    private var weights: [Grade] = []   // per reason, how much it speaks against the result

    /// The reason that weighs most, and the others in their order.
    var first: String? {
        guard let worst = weights.map({ $0.rawValue }).max(), let index = weights.firstIndex(where: { $0.rawValue == worst }) else { return reasons.first }
        return reasons.indices.contains(index) ? reasons[index] : reasons.first
    }
    var others: [String] { first.map { main in reasons.filter { $0 != main } } ?? [] }

    init(_ s: MapSummary, _ q: RecordingQuality?) {
        func note(_ g: Grade, _ text: String) {
            if g.rawValue > grade.rawValue { grade = g }
            reasons.append(text)
            weights.append(g)
        }
        if s.reference {
            reference = true
            reasons.append("Apple's own odometry, here to compare with. Not our work.")
            weights.append(.good)
            if let fastest = s.fastest, fastest > MapSummary.implausibleSpeed {
                note(.poor, String(format: "ARKit's path jumps (%.0f m/s at one place). Do not take it as the truth for this recording.", fastest))
            }
            if let dark = q?.darkShare, dark >= 0.2 {
                note(.fair, String(format: "Too dark for %.0f %% of the recording: ARKit is less exact there too.", 100 * dark))
            }
            return
        }
        if !s.metric {
            note(.poor, "No scale: sizes here are unknown. Move sideways more at the start, not only turning.")
        }
        // Darkness, once: from the recording's own log, and from what the pass saw of it.
        let logged = q?.darkShare ?? 0, seen = s.engine == nil ? s.dark : 0
        if logged >= 0.03 || seen >= 0.05 {
            let share = max(logged, seen)
            note(logged >= 0.2 || seen >= 0.3 ? .poor : .fair,
                 String(format: "Too dark for %.0f %% of the recording: the path is unreliable there and may come out too short. Record with more light.", 100 * share))
        }
        let losses = max(s.maps - 1, 0)
        if s.engine == nil && losses > 0 {
            let perMinute = Double(losses) / max(s.duration / 60, 0.5)
            // In the dark the losses have that cause, and it is named above.
            let dark = (q?.darkShare ?? 0) >= 0.2
            // Said as what it is: mostly breaks of a few tenths of a second (median 0.27 s over
            // 55 of them), which the motion sensors carry the path across.
            var how = ""
            if !s.breaks.isEmpty {
                let longest = s.breaks.max() ?? 0
                how = String(format: " (typically %.1f s", median(s.breaks)) + (longest > 2 ? String(format: ", the longest %.1f s)", longest) : ")")
            }
            note(perMinute > 3 ? .poor : .fair,
                 "The map was lost \(losses == 1 ? "once" : "\(losses) times")\(how); the motion sensors carry the path across, less exactly."
                 + (dark ? "" : " Move and turn more slowly."))
        }
        if let fastest = s.fastest, fastest > MapSummary.implausibleSpeed {
            note(.poor, String(format: "The path jumps (%.0f m/s at one place): ORB-SLAM3 lost the picture there. Do not trust this result.", fastest))
        }
        if s.engine != nil && s.coverage < 0.9 {
            note(s.coverage < 0.5 ? .poor : .fair,
                 String(format: "A path for only %.0f %% of the recording. ORB-SLAM3 needs slow sideways motion at the start.", 100 * s.coverage))
        }
        if s.engine == nil && s.byVision >= 0 && s.byVision < 0.9 {
            note(s.byVision < 0.7 ? .poor : .fair,
                 String(format: "The camera was located in only %.0f %% of the pictures.", 100 * s.byVision))
        }
        if let change = q?.focalChange, change >= 0.005, !(q?.focusLocked ?? false) {
            note(.fair, String(format: "The lens refocused while recording (by %.1f %%). Lock the focus in the settings.", 100 * change))
        }
        if let q = q, q.framesLost > 0 || q.gaps > 20 {
            note(.fair, q.framesLost > 0 ? "\(q.framesLost) pictures were lost while recording: the phone was too busy."
                                         : "\(q.gaps) times a picture came late: the phone was busy.")
        }
        if s.duration < 10 {
            note(.fair, String(format: "Only %.0f s long: the scale needs about 12 s of motion.", s.duration))
        }
        // Only where the person made ARKit the reference does it speak against a result.
        if let assist = s.assist, let after = assist.rmseAfter {
            let fair = max(0.25, 0.03 * s.pathLength), poor = max(0.75, 0.10 * s.pathLength)
            if after > fair {
                note(after > poor ? .poor : .fair,
                     String(format: "Even the run nearest to ARKit's path is %.0f cm from it on average.", 100 * after))
            }
            if assist.scaleApplied == nil, let c = s.arkit, s.metric, scaleToApply(c, metric: true) == nil {
                note(.poor, String(format: "Its size is %.1f times off against ARKit's: this run went wrong, and was left as it is.",
                                   c.scale > 1 ? c.scale : 1 / c.scale))
            }
        }
    }

    private(set) var reference = false

    var title: String {
        if reference { return grade == .good ? "ARKit's path" : "ARKit's path, with weak spots" }
        switch grade {
        case .good: return "Good result"
        case .fair: return "Usable, with weak spots"
        case .poor: return "Not reliable"
        }
    }

    var colour: UIColor {
        if reference && grade == .good { return .secondaryLabel }
        switch grade {
        case .good: return .systemGreen
        case .fair: return .systemOrange
        case .poor: return .systemRed
        }
    }
}

/// Which computation a result comes from. Its shown name: `MethodNames` (Odometry/ResultExport.swift).
enum ResultEngine: Int, CaseIterable {
    case own = 0        // our own odometry: preview while recording, full pass on the stored video
    case orbSlam3 = 1   // ORB-SLAM3 on the stored video
    case arkit = 2      // ARKit's own path, as recorded: nothing to compute, and not our work
    case variant = 3    // our own odometry with the values changed under Settings > Advanced (Tuning.swift)

    var title: String {
        switch self {
        case .own: return MethodNames.own
        case .orbSlam3: return MethodNames.orbSlam
        case .arkit: return "ARKit"
        case .variant: return "Experiment"
        }
    }
    /// What its files in phone_vio start with.
    var prefix: String {
        switch self {
        case .own, .arkit: return ""
        case .orbSlam3: return "orbslam3_"
        case .variant: return "variant_"
        }
    }
    /// Those this build of the app can run.
    static var available: [ResultEngine] { orbSlamAvailable ? [.own, .orbSlam3, .arkit] : [.own, .arkit] }
    /// Those for one recording: without ARKit unless the recording has ARKit's path (a
    /// recording made with the camera alone has none, `RecordingCapture`; 5 Dec 2026).
    static func available(for directory: URL) -> [ResultEngine] {
        RecordingCapture(directory: directory).hasArkitPath ? available : available.filter { $0 != .arkit }
    }
}

/// Whether the computations start by themselves after a recording (settings on the
/// information page). Off: they start from a button on the result view.
enum ResultSettings {
    /// The headings of the two groups of settings, one per method (`MethodNames`).
    static let ownTitle = MethodNames.own
    static let orbSlam3Title = MethodNames.orbSlam

    static let autoOwnKey = "AutoFullPass"
    static let autoOrbSlam3Key = "AutoOrbSlam3"
    private static let registered: Void = UserDefaults.standard.register(defaults: [autoOwnKey: true, autoOrbSlam3Key: true])

    static func startsByItself(_ engine: ResultEngine) -> Bool {
        _ = registered
        if engine == .arkit { return true }   // only read from the recording
        if engine == .variant { return false }   // an experiment, asked for on the recording's page
        return UserDefaults.standard.bool(forKey: engine == .own ? autoOwnKey : autoOrbSlam3Key)
    }

    /// ARKit's path as the reference (off by default): our own method is run several times, the
    /// run nearest to ARKit's path is kept and its size set to ARKit's. Such a result is
    /// marked ARKit-assisted wherever it is shown or stored; it is not the method's own.
    /// This key, shared until 4 Dec 2026, is our own method's only: ORB-SLAM3 (the plain port) has
    /// no such option since 5 Dec 2026, so it runs once and its result is its own; ARKit's path is
    /// only compared with.
    static let arkitReferenceKey = "ArkitReference"
    static var arkitReference: Bool { UserDefaults.standard.bool(forKey: arkitReferenceKey) }

    /// Loop closing for our own odometry (OurVIO/LoopClosing.swift). Off unless switched on:
    /// measured against ARKit it neither helped nor hurt, and plain odometry is what the
    /// distance between start and end is meant to judge.
    /// Two rates joined by the light (Tuning.join): on unless switched off.
    static let joinRatesKey = "OwnJoinRates"
    static var joinRates: Bool { UserDefaults.standard.object(forKey: joinRatesKey) == nil || UserDefaults.standard.bool(forKey: joinRatesKey) }
    static let ownLoopClosingKey = "OwnLoopClosing"
    // On when nothing is stored (user, 4 Dec: the default is the best setting measured; EuRoC with ground truth).
    static var ownLoopClosing: Bool {
        UserDefaults.standard.object(forKey: ownLoopClosingKey) == nil ? true : UserDefaults.standard.bool(forKey: ownLoopClosingKey)
    }
    /// ORB-SLAM3 corrects the path when it recognises a place (on by default). Off: plain
    /// odometry, so that the distance between the start and the end of a loop shows the drift.
    /// ORB-SLAM3's own setting (loopClosing in its settings file).
    static let loopClosingKey = "OrbSlam3LoopClosing"
    static var loopClosing: Bool {
        UserDefaults.standard.object(forKey: loopClosingKey) == nil ? true : UserDefaults.standard.bool(forKey: loopClosingKey)
    }

    /// The decoder gives the pictures at the size the method works at (the output size of
    /// AVAssetReader: 240 rows for our own tracker, 480 for ORB-SLAM3) instead of full size
    /// made smaller on the processor. Off unless switched on: other pixels, so other results.
    /// Where Experiments starts from (Tuning). Our own method's only: ORB-SLAM3 (the plain port)
    /// takes its pictures made smaller on the processor, as its input has always been prepared.
    static let ownScaledDecodeKey = "OwnScaledDecode"
    static var ownScaledDecode: Bool { false }   // not in the settings since 17 Dec 2026: always off, also where it was switched on before (still under Experiments)
    /// ORB-SLAM3 started with the intrinsics, frame and IMU spacing of the recording's first
    /// `OrbSlamStart.earlySeconds` s also after the recording, as computed while recording from the
    /// pieces: the two results are then the same to the bit (with the same camera delay). Off: from
    /// the whole recording after it, from what is there at the start while recording. New 5 Dec 2026.
    /// An input setting, not a change to ORB-SLAM3.
    static let orbSlam3EarlyIntrinsicsKey = "OrbSlam3EarlyIntrinsics"
    static var orbSlam3EarlyIntrinsics: Bool { false }   // not in the settings since 17 Dec 2026: always off, also where it was switched on before
    /// ORB-SLAM3 given the camera-IMU rotation found from the recording (Our VIO's
    /// MountingCalibration.swift) instead of the iPhone's, when the estimate is trusted
    /// (OrbSlamPass.swift, `orbSlamMounting`). Off unless switched on (5 Dec 2026).
    static let orbSlam3MountingCalibrationKey = "OrbSlam3MountingCalibration"
    static var orbSlam3MountingCalibration: Bool { UserDefaults.standard.bool(forKey: orbSlam3MountingCalibrationKey) }
    /// The same for our own method: its pass finds the camera-IMU rotation from the recording and
    /// uses it where trusted (`RecordingPassConfig.mountingCalibration` = .apply, MountingCalibration.swift),
    /// else keeps the iPhone's. Off unless switched on (5 Dec 2026). Experiments start from it
    /// ("How the camera sits in the phone", which also offers "measure (log only)").
    static let ownMountingCalibrationKey = "OwnMountingCalibration"
    static var ownMountingCalibration: Bool { UserDefaults.standard.bool(forKey: ownMountingCalibrationKey) }

    /// Our own tracker's work done faster (LiveTracker.swift, `vImage` and `metal`): with Accelerate
    /// on the processor, or on the GPU. The same steps with sums in another order, so results
    /// differ in the last digits and, through them, a little more; off unless switched on, and
    /// where Experiments starts from (Tuning). ORB-SLAM3's own faster ways come with its Swift port.
    static let ownTrackerVImageKey = "OwnTrackerVImage"
    static var ownTrackerVImage: Bool { false }   // not in the settings since 17 Dec 2026: always off, also where it was switched on before (still under Experiments)
    static let ownTrackerGPUKey = "OwnTrackerGPU"
    static var ownTrackerGPU: Bool { false }   // not in the settings since 17 Dec 2026: always off, also where it was switched on before (still under Experiments)
    /// With the GPU: new corners checked on the processor in the GPU's pyramid, not by a second
    /// trip to the GPU (`verifyOnProcessor`); off unless switched on (4 Dec 2026).
    static let ownTrackerGPUCheckOnProcessorKey = "OwnTrackerGPUCheckOnProcessor"
    static var ownTrackerGPUCheckOnProcessor: Bool { false }   // not in the settings since 17 Dec 2026: always off, also where it was switched on before (still under Experiments)

    /// Computing while recording (DuringRecording.swift, `DuringRecordingTracker`): our own method
    /// follows the recording as it is written, at low priority, and after the stop only what is
    /// left and what needs the whole recording remain. Off unless switched on. It needs one of
    /// the two inputs below; with the video in pieces the result is the same, to the bit, as
    /// computed after the recording, with the camera's frames it is not.
    static let ownDuringRecordingKey = "OwnDuringRecording"
    static var ownDuringRecording: Bool { UserDefaults.standard.bool(forKey: ownDuringRecordingKey) }
    /// The inputs of the methods that compute while recording, each off unless switched on: the
    /// video written in pieces (VideoEncoder.swift), joined into rgb.mp4 at the stop, and the
    /// camera's own frames. With both on, the pieces give the result and the camera frames are
    /// computed beside it (camera_frames_* in phone_vio), to compare the two on one recording.
    static let videoPiecesKey = "RecordVideoPieces"
    static var videoPieces: Bool { UserDefaults.standard.bool(forKey: videoPiecesKey) }
    static let duringCameraFramesKey = "DuringRecordingCameraFrames"
    static var duringCameraFrames: Bool { UserDefaults.standard.bool(forKey: duringCameraFramesKey) }
    /// ORB-SLAM3 computed while recording (OrbSlamPass.swift, `DuringRecordingOrbSlam`), from the
    /// same inputs (the pieces if on, else the camera frames). Off unless switched on: it starts
    /// before the recording is complete, with the camera delay and the intrinsics known by then.
    static let orbSlam3DuringRecordingKey = "OrbSlam3DuringRecording"
    static var orbSlam3DuringRecording: Bool { UserDefaults.standard.bool(forKey: orbSlam3DuringRecordingKey) }

    /// The camera delay last measured on this phone from a recording [s]. It belongs to the
    /// phone, so the next recording starts from it; 0 until one was measured.
    /// Rolling shutter (OurVIO/RollingShutter.swift). Measure: the next computation finds the
    /// sensor's readout time from the recording and it is kept for this phone. Correct: the
    /// rays are turned to one instant per frame with the value kept. Both off unless switched
    /// on: on the phones measured the readout takes 2 to 3 ms, too short to change a result.
    static let measureReadoutKey = "RollingShutterMeasure"
    static let correctReadoutKey = "RollingShutterCorrect"
    static let readoutKey = "RollingShutterReadoutSeconds"
    static var measureReadout: Bool { UserDefaults.standard.bool(forKey: measureReadoutKey) }
    static var correctReadout: Bool { UserDefaults.standard.bool(forKey: correctReadoutKey) }
    /// The readout time kept for this phone, nil if it was never measured.
    static var readout: Double? {
        UserDefaults.standard.object(forKey: readoutKey) == nil ? nil : UserDefaults.standard.double(forKey: readoutKey)
    }
    static func remember(readout: Double) {
        if abs(readout) < 0.05 { UserDefaults.standard.set(readout, forKey: readoutKey) }
    }
    // A new key since 2 Dec 2026: what was stored under "CameraDelaySeconds" contained the
    // video's lost first frame (16.7 ms) and must not reach the live tracker, whose pictures
    // come straight from the camera. The delay itself is a few milliseconds either way.
    static let cameraDelayKey = "CameraDelaySeconds2"
    static var cameraDelay: Double {
        guard UserDefaults.standard.object(forKey: cameraDelayKey) != nil else { return 0 }
        let stored = UserDefaults.standard.double(forKey: cameraDelayKey)
        return abs(stored) < 0.03 ? stored : 0
    }
    static func remember(cameraDelay: Double) {
        if abs(cameraDelay) < 0.03 { UserDefaults.standard.set(cameraDelay, forKey: cameraDelayKey) }
    }
}

/// How long each break between two maps was [s], from the lines the fit to the accelerometer
/// writes into the log ("gap 12.30-12.57 s (0.27 s) bridged by the accelerometer: ...").
func breakLengths(_ log: [String]) -> [Double] {
    log.compactMap { line -> Double? in
        guard line.hasPrefix("gap "), line.contains("bridged"), let open = line.firstIndex(of: "("),
              let close = line[open...].range(of: " s)") else { return nil }
        return Double(line[line.index(after: open)..<close.lowerBound])
    }
}

/// A result stored in a recording's folder (phone_vio) as the result page shows it, or nil
/// if that engine has not run on the recording.
func storedSummary(_ directory: URL, engine: ResultEngine, prefix other: String? = nil) -> MapSummary? {
    if engine == .arkit { return arkitSummary(directory) }
    let folder = resultsFolder(directory)   // the stretch's result while the recording is trimmed
    let prefix = other ?? engine.prefix
    let poses = readStoredTrajectory(folder.appendingPathComponent(prefix + "trajectory.txt"))
    guard poses.count >= 2, let first = poses.first, let last = poses.last else { return nil }
    var info: [String: Any] = [:]
    if let data = try? Data(contentsOf: folder.appendingPathComponent(prefix + "summary.json")),
       let read = try? JSONSerialization.jsonObject(with: data) as? [String: Any] { info = read }
    func number(_ key: String) -> Double? { (info[key] as? NSNumber)?.doubleValue }
    let map = readStoredMap(folder.appendingPathComponent(prefix + "map.ply"))
    var shot = LiveMapSnapshot()
    shot.time = (last.ns - first.ns) * 1e-9
    shot.frames = Int(number("frames") ?? Double(poses.count))
    shot.points = map.map { SIMD3<Float>($0.x) }
    let colours = map.compactMap { $0.rgb }
    shot.colors = colours.count == map.count ? colours : []
    let every = max(1, poses.count / 3000)
    shot.path = stride(from: 0, to: poses.count, by: every).map { SIMD3<Float>(poses[$0].p) }
    shot.position = SIMD3<Float>(last.p)
    shot.forward = SIMD3<Float>(simd_normalize(last.q).act(V3(0, 0, 1)))
    if let up = info["up"] as? [NSNumber], up.count == 3 { shot.up = SIMD3<Float>(up[0].floatValue, up[1].floatValue, up[2].floatValue) }
    shot.located = true; shot.hasMap = true
    shot.metric = engine == .orbSlam3 || (info["metres_from"] as? String ?? "alignment") != "none"
    var length = 0.0
    for k in 1..<poses.count { length += simd_length(poses[k].p - poses[k - 1].p) }
    shot.pathLength = number("path_m") ?? length
    shot.maps = Int(number("maps") ?? 1)
    var s = MapSummary(shot: shot)
    s.duration = number("duration_s") ?? shot.time
    s.pathLength = shot.pathLength
    s.points = map.count
    s.maps = shot.maps
    s.metric = shot.metric
    s.preview = false
    s.seconds = number("total_s") ?? 0
    s.saved = true
    s.stored = true
    if engine == .orbSlam3 {
        s.engine = MethodNames.orbSlamShown(info)
        s.framesGiven = shot.frames
        s.byVision = number("located").map { $0 / max(Double(shot.frames), 1) } ?? -1
        s.maps = 1
        s.loopClosing = (info["loop_closing"] as? NSNumber)?.boolValue ?? true
        if let gap = number("start_to_end_other_m"), let closed = (info["other_loop_closing"] as? NSNumber)?.boolValue { s.otherEnd = (closed, gap) }
        if let poses = number("poses") { s.coverage = poses / max(Double(shot.frames), 1) }
        s.fastest = number("fastest_m_s")
    } else {
        s.byVision = number("located_share") ?? -1
        s.loopClosing = (info["loop_closing"] as? NSNumber)?.boolValue ?? false
        s.loops = s.loopClosing == true ? number("loops").map { Int($0) } : nil
        if let gap = number("start_to_end_plain_m") { s.otherEnd = (false, gap) }
        s.dark = number("dark_share") ?? 0
        s.readoutMeasured = number("readout_measured_s")
        s.readoutTrusted = (info["readout_trusted"] as? NSNumber)?.boolValue ?? false
        s.readoutUsed = number("readout_used_s") ?? 0
        s.fitReadout = number("fit_readout_s"); s.fitK1 = number("fit_k1")
        let trusted = ((info["camera_delay_estimate"] as? [String: Any])?["trusted"] as? NSNumber)?.boolValue ?? false
        s.delay = trusted ? number("camera_delay_used_s") : nil
        s.delayAssumed = number("camera_delay_used_s") ?? 0.015
    }
    // Against ARKit: as stored with the result, or worked out now for a result from before that.
    s.arkit = ArkitComparison(json: info["arkit"] as? [String: Any])
    if let stored = info["arkit_assisted"] as? [String: Any] {
        var assist = ArkitAssist()
        let kept = stored["kept"] as? String ?? ""
        for c in stored["candidates"] as? [[String: Any]] ?? [] {
            let name = c["name"] as? String ?? ""
            if name == kept { assist.kept = assist.candidates.count }
            assist.candidates.append(.init(name: name, comparison: ArkitComparison(json: c)))
        }
        assist.scaleApplied = (stored["scale_applied"] as? NSNumber)?.doubleValue
        assist.rmseAfter = (stored["rmse_after_m"] as? NSNumber)?.doubleValue
        s.assist = assist
        if assist.scaleApplied != nil { s.metric = true; s.shot.metric = true }
    } else if s.arkit == nil, let reference = readArkitPath(directory) {
        s.arkit = compareToArkit(ns: poses.map { $0.ns }, p: poses.map { $0.p }, reference: reference)
    }
    s.arkitUnfit = (info["arkit_unfit"] as? NSNumber)?.boolValue ?? false
    // Our own method's result of a recording without ARKit, while ARKit is set as its reference
    // (ORB-SLAM3 has no such setting since 5 Dec 2026).
    if other == nil, engine == .own, ResultSettings.arkitReference {
        s.arkitImpossible = !RecordingCapture(directory: directory).hasArkitPath
    }
    s.breaks = breakLengths(info["log"] as? [String] ?? [])
    s.tuned = info["settings_changed"] as? [String] ?? []
    s.rates = info["rates"] as? String
    s.tuning = (info["settings"] as? [String: NSNumber])?.mapValues { $0.doubleValue } ?? [:]
    s.timing = PassTiming(contentsOf: folder.appendingPathComponent(prefix + "timing.json"))
    s.scaledDecode = (info["scaled_decode"] as? NSNumber)?.boolValue ?? false
    s.trackerPath = info["tracker"] as? String
    return s
}

/// The preview kept from the recording screen (live_*), for a recording whose full result
/// was never computed: better than an empty page.
func storedPreview(_ directory: URL) -> MapSummary? {
    guard var s = storedSummary(directory, engine: .own, prefix: "live_") else { return nil }
    s.preview = true
    s.delay = nil
    s.seconds = 0
    return s
}

/// ARKit's own path of a recording as a result page, or nil if the recording has none.
func arkitSummary(_ directory: URL) -> MapSummary? {
    guard let path = readArkitPath(directory), let first = path.t.first, let last = path.t.last,
          let position = path.p.last, let q = path.q.last else { return nil }
    var shot = LiveMapSnapshot()
    shot.time = last - first
    shot.frames = path.t.count
    let every = max(1, path.p.count / 3000)
    shot.path = stride(from: 0, to: path.p.count, by: every).map { SIMD3<Float>(path.p[$0]) }
    shot.position = SIMD3<Float>(position)
    shot.forward = SIMD3<Float>(q.act(V3(0, 0, 1)))
    shot.up = SIMD3<Float>(0, 1, 0)   // ARKit's world has y against gravity
    shot.located = true; shot.hasMap = true; shot.metric = true
    shot.pathLength = path.length
    shot.maps = 1
    var s = MapSummary(shot: shot)
    s.duration = shot.time
    s.pathLength = shot.pathLength
    s.maps = 1
    s.metric = true
    s.preview = false
    s.engine = "ARKit"
    s.reference = true
    s.stored = true
    s.byVision = -1
    s.fastest = path.fastest
    return s
}

/// What shows the results of one recording: a result, the progress of a computation, a
/// failure, or that an engine waits for the one before it. The recording's page
/// (Views/SessionDetail.swift) is the one place that does.
protocol ResultDisplay: AnyObject {
    /// Called when the person asks for an engine's result to be computed.
    var onCompute: ((ResultEngine) -> Void)? { get set }
    /// A result of an engine: a preview or the full one.
    func show(_ summary: MapSummary, engine: ResultEngine)
    /// An engine is computing: share done, 0 to 1.
    func show(progress: Double, engine: ResultEngine)
    /// A line on the long step an engine is in (the whole fit's rounds); nil when it is over.
    func show(stage: String?, engine: ResultEngine)
    func show(failure: String, engine: ResultEngine)
    /// An engine's computation is asked for and waits for the one before it.
    func showWaiting(_ engine: ResultEngine)
}

/// Runs the computations for one recording's page, one after the other: both are heavy, and two
/// at once would only slow each other down.
final class ResultCoordinator {
    private weak var view: ResultDisplay?
    private let directory: URL
    private let waitForVideo: Double
    private var waiting: [ResultEngine] = []
    private var current: (engine: ResultEngine, runner: RecordingPassRunner)?
    private var cancelled = false
    /// The engines this recording can have (`ResultEngine.available(for:)`): without ARKit for
    /// one made with the camera alone.
    private let engines: [ResultEngine]

    /// `waitForVideo`: seconds to wait for a video that is still being closed (right after a recording).
    init(view: ResultDisplay, directory: URL, waitForVideo: Double) {
        self.view = view
        self.directory = directory
        self.waitForVideo = waitForVideo
        engines = ResultEngine.available(for: directory)
        view.onCompute = { [weak self] engine in self?.compute(engine) }
    }

    /// Asks for an engine's result; it starts as soon as nothing else runs. ARKit's path of a
    /// recording made without ARKit is not asked for: nothing happens, and nothing failed (the
    /// recording screen asks for every engine of `ResultEngine.available`).
    func compute(_ engine: ResultEngine) {
        guard !cancelled, current?.engine != engine, !waiting.contains(engine),
              engine == .variant || engines.contains(engine) else { return }
        if engine == .arkit {
            // Nothing to compute and nothing to wait for: read from the recording.
            let directory = self.directory
            DispatchQueue.global(qos: .userInitiated).async {
                let summary = arkitSummary(directory)
                DispatchQueue.main.async { [weak self] in
                    guard let self = self, !self.cancelled else { return }
                    if let summary = summary { self.view?.show(summary, engine: .arkit) }
                    else { self.view?.show(failure: "this recording has no path from ARKit", engine: .arkit) }
                }
            }
            return
        }
        waiting.append(engine)
        view?.showWaiting(engine)
        next()
    }

    private func next() {
        guard !cancelled, current == nil, !waiting.isEmpty else { return }
        let engine = waiting.removeFirst()
        let runner = RecordingPassRunner()
        current = (engine, runner)
        view?.show(progress: 0, engine: engine)
        runner.start(directory: directory, waitForVideo: waitForVideo, engine: engine,
                     progress: { [weak self] share in self?.view?.show(progress: share, engine: engine) },
                     stage: { [weak self] text in self?.view?.show(stage: text, engine: engine) },
                     completion: { [weak self] summary, failure in
                         guard let self = self else { return }
                         if let summary = summary { self.view?.show(summary, engine: engine) }
                         if let failure = failure { self.view?.show(failure: failure, engine: engine) }
                         self.current = nil
                         self.next()
                     })
    }

    /// Stops what runs and drops what waits.
    func cancel() {
        cancelled = true
        waiting.removeAll()
        current?.runner.cancel()
        current = nil
    }
}

/// Runs the pass over a stored recording (OurVIO/RecordingPass.swift) off the main thread, writes
/// its result into the recording's folder phone_vio and reports on the main thread.
final class RecordingPassRunner {
    private let queue = DispatchQueue(label: "recordingPassQueue", qos: .userInitiated)
    private let lock = NSLock()
    private var stopped = false

    /// Stops the computation at its next step; nothing more is reported.
    func cancel() {
        lock.lock()
        stopped = true
        lock.unlock()
    }

    private var isStopped: Bool {
        lock.lock()
        defer { lock.unlock() }
        return stopped
    }

    fileprivate var stoppedNow: Bool { isStopped }

    typealias Engine = ResultEngine

    /// `stage`: a line on the whole fit's rounds of the first run, on the main thread (nil when the fit is over).
    func start(directory: URL, waitForVideo: Double, engine: Engine = .own, progress: @escaping (Double) -> Void,
               stage: @escaping (String?) -> Void = { _ in },
               completion: @escaping (MapSummary?, String?) -> Void) {
        UIApplication.shared.isIdleTimerDisabled = true
        ForegroundGate.watch()   // on the main thread, before the GPU may be used
        // If the app is sent to the background, iOS gives the computation some more time
        // before it is frozen (it goes on when the app comes back).
        var background = UIBackgroundTaskIdentifier.invalid
        background = UIApplication.shared.beginBackgroundTask(withName: "result") {
            UIApplication.shared.endBackgroundTask(background)
            background = .invalid
        }
        let completion: (MapSummary?, String?) -> Void = { summary, failure in
            if background != .invalid { UIApplication.shared.endBackgroundTask(background); background = .invalid }
            completion(summary, failure)
        }
        if engine == .orbSlam3 {
            // On a thread of its own with a stack as on Linux (8 MB there; 16 MB here). A
            // dispatch queue's threads have 512 kB, and ORB-SLAM3 puts more than that on the
            // stack when it builds its first map: the app crashed there on the phone.
            // It waits for the video only while its pieces are being joined (as before, it runs after our own pass, which waited).
            let wait = VideoEncoder.hasUnjoinedPieces(directory) ? waitForVideo : 0
            let thread = Thread { self.runOrbSlam(directory: directory, waitForVideo: wait, progress: progress, completion: completion) }
            thread.stackSize = 16 << 20
            thread.qualityOfService = .userInitiated
            thread.name = "orbslam3 tracking"
            thread.start()
            return
        }
        // A variant: the values changed under Settings > Advanced, as they are now. It is
        // computed once and by itself, never chosen or resized by ARKit, and it leaves what
        // the phone remembers about itself (camera delay, readout time) alone: it is there
        // to be compared with the standard result, which it does not touch.
        let tuned = engine == .variant
        var tunedText = tuned ? Tuning.changedText : []
        let tunedRecord = tuned ? Tuning.record : [:]
        queue.async {
            let tic = Date()
            var timing = PassTiming(engine: tuned ? "variant" : "own")
            // A signpost's name is fixed text: the engine's key, not its shown name (`MethodNames`).
            let marker = Markers.pass.beginInterval("own pass", id: Markers.pass.makeSignpostID())
            defer { Markers.pass.endInterval("own pass", marker) }
            var summary: MapSummary?
            var failure: String?
            do {
                // With ARKit as the reference, every variant is computed and the one nearest
                // to ARKit's path is kept; otherwise the first alone, which is the standard.
                let variants = ResultSettings.arkitReference && !tuned ? RecordingPassRunner.ownVariants : [RecordingPassRunner.ownVariants[0]]
                var reference: ArkitPath?
                var unfit = false
                var runs: [(out: RecordingPassResult, comparison: ArkitComparison?, candidate: Int)] = []
                var measuredReadout: ReadoutScan?   // rolling shutter, if it was measured in the first run
                var assist = ArkitAssist()
                // Two rates joined by the light: a second complete run with every second picture,
                // if the recording has dim stretches but is not dim as a whole. A variant that
                // sets the rate itself keeps that rate.
                let joining = tuned ? Tuning.joinsRates : ResultSettings.joinRates
                var rates: String?
                let dimShare = joining ? Tuning.dimShare(directory) : nil
                let dim = joining ? Tuning.dimStretches(directory) : []
                let second = joining && !dim.isEmpty && (dimShare ?? 0) <= 0.2
                let passes = variants.count + (second ? 1 : 0)
                // Progress: the tracking, done once for all runs, is the first half; the runs after
                // it share the second. Runs at the same time report from several threads.
                let progressLock = NSLock()
                var last = -1.0
                var runShares = [Double](repeating: 0, count: passes)
                func report(track: Double? = nil, run slot: Int = 0, share: Double = 0) -> Bool {
                    progressLock.lock()
                    if track == nil { runShares[slot] = max(runShares[slot], min(max((share - 0.9) / 0.1, 0), 1)) }
                    let whole = track.map { 0.5 * $0 / 0.9 } ?? 0.5 + 0.5 * runShares.reduce(0, +) / Double(passes)
                    let due = whole - last >= 0.01
                    // Sent to the main thread under the lock, so the values reach the screen in the
                    // order they rose (before 4 Dec 2026 a thread could send its older value later).
                    if due { last = whole; DispatchQueue.main.async { if !self.isStopped { progress(whole) } } }
                    progressLock.unlock()
                    return !self.isStopped
                }
                var firstConfig = RecordingPassConfig()
                /// The config of run `index`, made when the run is due: the first run may have kept
                /// a readout time for the others.
                func makeConfig(_ index: Int) -> RecordingPassConfig {
                    var config = RecordingPassRunner.settingsConfig(variants[index], first: index == 0)
                    config.waitForVideo = index == 0 ? waitForVideo : 0
                    // An experiment is the standard with what is changed among the values of the pipeline.
                    if tuned {
                        Tuning.apply(to: &config)
                        // The rate by the light, if asked for: chosen here, where the recording is known.
                        if let chosen = Tuning.chooseRate(for: directory, in: &config), index == 0 {
                            tunedText = tunedText.map { $0.hasPrefix("Frames per second by the light") ? "Frames per second by the light (" + chosen + ")" : $0 }
                        }
                    }
                    if joining && index == 0 { config.frameRate = (dimShare ?? 0) > 0.2 ? 15 : 30 }
                    return config
                }
                firstConfig = makeConfig(0)
                // The second run with every second picture (below): it needs nothing from the others.
                var halfConfig = firstConfig
                halfConfig.frameRate = 15
                halfConfig.waitForVideo = 0
                halfConfig.estimateReadout = false
                // The video is read once for all runs that will be needed (trackRecording); the
                // other variants only if ARKit's path is there to choose by (it is read again
                // below, from the same odometry.csv).
                let early = variants.count > 1 ? readArkitPath(directory) : nil
                let more = early.map { $0.fastest <= MapSummary.implausibleSpeed } ?? false
                var trackConfigs = [firstConfig]
                if second { trackConfigs.append(halfConfig) }
                if more { trackConfigs += (1..<variants.count).map { makeConfig($0) } }
                // Tracked while recording ("Compute during the recording"): what is left after the
                // stop is finished, and the lane stands for every run that tracks as the first
                // does; the others are tracked from the video as always. With both inputs on, the
                // camera frames' lane is computed beside the result, to compare the two.
                // Not for a trimmed recording: what was tracked while recording is of the whole recording.
                let whole = RecordingTrim.of(directory) == nil
                let during = tuned || !whole ? nil : DuringRecording.take(directory, input: .pieces) ?? DuringRecording.take(directory, input: .cameraFrames)
                let beside = !tuned && whole && during?.input == .pieces ? DuringRecording.take(directory, input: .cameraFrames) : nil
                var duringInfo: [String: Any]?
                var prepared: [TrackingLane] = []
                if let d = during {
                    let got = d.finish { report(track: 0.9 * $0) }
                    if self.isStopped { throw RecordingPassError.stopped }
                    duringInfo = got.info
                    if let lane = got.lane {
                        // The lane at every second picture too, if it was followed (the second rate,
                        // a dim recording's first run, ARKit's "every second frame").
                        let keys = trackConfigs.map { $0.trackingKey }
                        prepared = ([lane] + (d.halfLane.map { [$0] } ?? [])).filter { keys.contains($0.cfg.trackingKey) }
                        if prepared.isEmpty {
                            duringInfo?["used"] = false
                            duringInfo?["not_used_because"] = firstConfig.frameRate != lane.cfg.frameRate
                                ? "the recording is dim: the first run takes 15 pictures a second" : "a setting changed after the record button"
                        } else {
                            duringInfo?["lanes_used_per_second"] = prepared.map { $0.cfg.frameRate }
                        }
                    }
                }
                let lanes = try trackRecording(directory: directory, configs: trackConfigs, prepared: prepared) { report(track: $0) }
                if !prepared.isEmpty, !prepared.contains(where: { p in lanes.contains { $0 === p } }) {
                    duringInfo?["used"] = false
                    duringInfo?["not_used_because"] = "the video's first picture cannot be read"
                }
                /// A run from its tracking; one whose tracking was not read with the others (a setting
                /// changed meanwhile) is computed by itself. `slot`: its share of the progress.
                func finish(_ slot: Int, _ config: RecordingPassConfig) -> Result<RecordingPassResult, Error> {
                    // The first run's long steps get a line on the page; the others run beside it.
                    let line: ((String?) -> Void)? = slot != 0 ? nil : { text in
                        DispatchQueue.main.async { if !self.isStopped { stage(text) } }
                    }
                    return Result {
                        let key = config.trackingKey
                        guard let lane = zip(trackConfigs, lanes).first(where: { $0.0.trackingKey == key })?.1 else {
                            return try runRecordingPass(directory: directory, config: config,
                                                        progress: { report(run: slot, share: $0) }, stage: line)
                        }
                        return try finishRecordingPass(directory: directory, lane: lane, config: config,
                                                       progress: { report(run: slot, share: $0) }, stage: line)
                    }
                }
                // The first run and the second rate at the same time; the other variants once the
                // first is through, all at the same time, with their configs made then.
                let firstRuns = concurrentResults(second ? 2 : 1) { $0 == 0 ? finish(0, firstConfig) : finish(variants.count, halfConfig) }
                let halfRun = second ? firstRuns[1] : nil
                var results: [Result<RecordingPassResult, Error>?] = [firstRuns[0]] + Array(repeating: nil, count: variants.count - 1)
                for (index, variant) in variants.enumerated() {
                    if results[index] == nil {
                        let rest = Array(index..<variants.count)
                        let configs = rest.map { makeConfig($0) }
                        let out = concurrentResults(rest.count) { finish(rest[$0], configs[$0]) }
                        for (k, i) in rest.enumerated() { results[i] = out[k] }
                    }
                    let run: RecordingPassResult
                    do {
                        run = try results[index]!.get()
                    } catch {
                        if index == 0 || self.isStopped { throw error }
                        assist.candidates.append(.init(name: variant.name, comparison: nil))
                        continue
                    }
                    if index == 0, let measured = run.readoutScan {
                        measuredReadout = measured
                        if measured.trusted && !tuned { ResultSettings.remember(readout: measured.readout) }
                    }
                    // ARKit's path is read once the first pass is through (the recording is complete then).
                    if index == 0 {
                        reference = readArkitPath(directory)
                        if let r = reference, r.fastest > MapSummary.implausibleSpeed { unfit = true }
                    }
                    let valid = run.result.t.indices.filter { run.result.valid[$0] }
                    let comparison = reference.flatMap {
                        compareToArkit(ns: valid.map { (run.result.t[$0] + run.clockOffset) * 1e9 }, p: valid.map { run.result.p[$0] },
                                       reference: $0)
                    }
                    runs.append((run, comparison, assist.candidates.count))
                    assist.candidates.append(.init(name: variant.name, comparison: comparison))
                    // Nothing to choose by: the standard run stands.
                    if comparison == nil || unfit { break }
                }
                if joining && !runs.isEmpty {
                    var what: String
                    if dimShare == nil {
                        what = "the recording has no brightness log, so every picture is used throughout"
                    } else if (dimShare ?? 0) > 0.2 {
                        what = String(format: "%.0f %% of the recording is dim, so every second picture is used throughout", 100 * (dimShare ?? 0))
                    } else if dim.isEmpty {
                        what = "no dim stretch of 4 s or more, so every picture is used throughout"
                    } else {
                        what = "the second run failed, so every picture is used throughout"
                        let half = try? halfRun?.get()
                        if self.isStopped { throw RecordingPassError.stopped }
                        if let half = half {
                            if let joined = Tuning.join(runs[0].out, half: half, dim: dim) {
                                let alone = runs[0].comparison
                                let res = joined.out.result
                                let valid = res.t.indices.filter { res.valid[$0] }
                                runs[0].out = joined.out
                                runs[0].comparison = reference.flatMap {
                                    compareToArkit(ns: valid.map { (res.t[$0] + joined.out.clockOffset) * 1e9 }, p: valid.map { res.p[$0] }, reference: $0)
                                }
                                what = String(format: "every second picture for %.0f s in %d dim %@, %d joins", joined.seconds, dim.count,
                                              dim.count == 1 ? "stretch" : "stretches", joined.joins)
                                if let a = alone, let b = runs[0].comparison {
                                    what += String(format: "; from ARKit %.1f cm, every picture alone %.1f cm", 100 * b.rmse, 100 * a.rmse)
                                }
                            } else {
                                what = "the two runs could not be joined, so every picture is used throughout"
                            }
                        }
                    }
                    rates = what
                }
                let keptRun = arkitKeptRun(runs.map { $0.comparison })
                let out = runs[keptRun].out
                var res = out.result
                var points = out.points
                let comparison = runs[keptRun].comparison
                let assisted = ResultSettings.arkitReference && comparison != nil && !unfit && !tuned
                if assisted, let c = comparison {
                    assist.kept = runs[keptRun].candidate
                    assist.rmseAfter = c.rmse
                    // The size from ARKit, about the first position: the result keeps its own frame (Our VIO's arkitScaled).
                    if let scaled = arkitScaled(p: res.p, valid: res.valid, points: points, comparison: c, metric: res.metresFrom != "none") {
                        res.p = scaled.p
                        points = scaled.points
                        if res.metresFrom == "none" { res.metresFrom = "ARKit" }
                        assist.scaleApplied = scaled.factor
                        assist.rmseAfter = c.rmseScaled
                    }
                }
                let length = pathLength(res)
                let n = res.t.count
                var s = MapSummary(shot: mapSnapshot(res, points: points, colors: out.colors, pathLength: length))
                s.duration = res.t[n - 1] - res.t[0]
                s.pathLength = length
                s.points = points.count
                s.arkit = comparison
                s.assist = assisted ? assist : nil
                s.arkitUnfit = ResultSettings.arkitReference && unfit
                s.arkitImpossible = ResultSettings.arkitReference && !tuned && !RecordingCapture(directory: directory).hasArkitPath
                s.byVision = Double(res.fromVision.filter { $0 }.count) / Double(max(n, 1))
                s.maps = (res.odometry.segment.max() ?? -1) + 1
                // What the run did: the setting, or what Experiments changed it to (the record
                // holds only changed values, so it alone missed the setting being on).
                let closing = firstConfig.loopClosing
                s.loopClosing = closing
                s.loops = closing ? out.loops.count : nil
                s.tuned = tunedText
                s.rates = rates
                s.tuning = tunedRecord
                s.scaledDecode = firstConfig.scaledDecode
                if firstConfig.tracker.vImage || firstConfig.tracker.metal { s.trackerPath = lanes.first?.tracker.path }
                s.breaks = breakLengths(res.odometry.log)
                if let plain = out.plain, plain.count == res.valid.count,
                   let first = res.valid.firstIndex(of: true), let lastValid = res.valid.lastIndex(of: true), lastValid > first {
                    s.otherEnd = (false, simd_length(plain[lastValid] - plain[first]))
                }
                s.dark = out.darkShare
                s.readoutMeasured = measuredReadout?.readout
                s.readoutTrusted = measuredReadout?.trusted ?? false
                s.readoutUsed = out.readout
                s.fitReadout = out.fitReadout; s.fitK1 = out.fitK1
                s.metric = res.metresFrom != "none"
                s.preview = false
                s.delay = (out.delayEstimate?.trusted ?? false) ? out.delay : nil
                s.delayAssumed = out.delay
                if let measured = s.delay, !tuned { ResultSettings.remember(cameraDelay: measured) }
                s.seconds = Date().timeIntervalSince(tic)
                // How long it took, by stage: summed over the runs, which partly ran at the same time.
                let computed = results.compactMap { try? $0?.get() } + [try? halfRun?.get()].compactMap { $0 }
                if let times = lanes.first?.times {
                    timing.add("reading the video", times.decode, frames: times.framesDecoded)
                    timing.add("working images", times.reduce, frames: times.framesDecoded)
                }
                var tracked = Set<ObjectIdentifier>(), trackerSeconds = 0.0, trackerFrames = 0
                for lane in lanes where tracked.insert(ObjectIdentifier(lane)).inserted {
                    trackerSeconds += lane.trackerSeconds; trackerFrames += lane.t.count
                }
                timing.add("tracking", trackerSeconds, frames: trackerFrames)
                // Of that, by step, and which way the points were followed (vImage, GPU).
                var steps = LiveTrackerTimes(), ways: [String] = [], stepped = Set<ObjectIdentifier>()
                for lane in lanes where stepped.insert(ObjectIdentifier(lane)).inserted {
                    let t = lane.tracker.times
                    steps.frames += t.frames; steps.pyramid += t.pyramid; steps.follow += t.follow
                    steps.corners += t.corners; steps.verify += t.verify; steps.gpu += t.gpu
                    steps.gpuWaits += t.gpuWaits; steps.gpuWaited += t.gpuWaited
                    if !ways.contains(lane.tracker.path) { ways.append(lane.tracker.path) }
                }
                timing.add("of that, pyramid", steps.pyramid, frames: steps.frames)
                timing.add("of that, following points", steps.follow, frames: steps.frames)
                timing.add("of that, new corners", steps.corners, frames: steps.frames)
                timing.add("of that, checking new points", steps.verify, frames: steps.frames)
                if steps.gpu > 0 { timing.add("of that, the GPU at work", steps.gpu, frames: steps.frames) }
                if steps.gpuWaits > 0 { timing.gpuWaited = (steps.gpuWaits, steps.gpuWaited) }
                timing.tracker = ways.joined(separator: "; ")
                timing.add("reading and tracking, on the clock", lanes.first?.times.wall ?? 0)
                timing.add("odometry and what follows", computed.reduce(0) { $0 + $1.odometrySeconds })
                let readoutSeconds = computed.reduce(0) { $0 + $1.readoutSeconds }
                if readoutSeconds > 0 { timing.add("of that, measuring the readout time", readoutSeconds) }
                let wholeFitSeconds = computed.reduce(0) { $0 + $1.wholeFitSeconds }
                if wholeFitSeconds > 0 { timing.add("of that, the whole fit", wholeFitSeconds) }
                let loopSeconds = computed.reduce(0) { $0 + $1.loopSeconds }
                if loopSeconds > 0 { timing.add("of that, loop closing", loopSeconds) }
                timing.frames = n
                timing.runs = computed.count
                if let d = during {
                    duringInfo?["stop_to_result_s"] = Markers.now - (d.stoppedTime ?? Markers.now)
                    timing.during = duringInfo
                }
                let writing = Markers.pass.beginInterval("write", id: Markers.pass.makeSignpostID())
                let writeStarted = Markers.now
                let folder = resultsFolder(directory)
                do {
                    try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
                    // Times on the IMU clock, as the offline pipeline writes them.
                    try trajectoryText(res, clockOffset: out.clockOffset)
                        .write(to: folder.appendingPathComponent(engine.prefix + "trajectory.txt"), atomically: true, encoding: .utf8)
                    try plyText(points, colors: out.colors).write(to: folder.appendingPathComponent(engine.prefix + "map.ply"), atomically: true, encoding: .utf8)
                    var info: [String: Any] = [
                        "metres_from": res.metresFrom, "duration_s": s.duration, "path_m": s.pathLength, "points": s.points,
                        "located_share": s.byVision, "maps": s.maps, "frames": n, "rows": out.rows,
                        "camera_delay_used_s": out.delay, "tracking_s": out.trackSeconds, "odometry_s": out.odometrySeconds,
                        "total_s": s.seconds, "log": res.odometry.log, "preroll_s": out.preroll,
                        "loop_closing": closing, "loops": out.loops.count, "dark_share": out.darkShare,
                        "readout_used_s": out.readout,
                    ]
                    if let up = res.up { info["up"] = [up.x, up.y, up.z] }
                    if let rates = rates { info["rates"] = rates }
                    if firstConfig.scaledDecode { info["scaled_decode"] = true }
                    if let way = s.trackerPath { info["tracker"] = way }
                    if tuned {
                        // What was changed from the standard: by the names in the code, and in words.
                        info["settings"] = tunedRecord
                        info["settings_changed"] = tunedText
                    }
                    if let r = out.fitReadout, let k = out.fitK1 { info["fit_readout_s"] = r; info["fit_k1"] = k }
                    if let m = measuredReadout {
                        info["readout_measured_s"] = m.readout
                        info["readout_trusted"] = m.trusted
                        info["readout_counts"] = m.counts.map { [$0.readout, Double($0.fitting)] }
                    }
                    if let gap = s.startToEnd { info["start_to_end_m"] = gap }
                    if let other = s.otherEnd, let plain = out.plain, plain.count == res.p.count {
                        info["start_to_end_plain_m"] = other.gap
                        var before = res
                        before.p = plain
                        try trajectoryText(before, clockOffset: out.clockOffset)
                            .write(to: folder.appendingPathComponent(engine.prefix + "trajectory_plain.txt"), atomically: true, encoding: .utf8)
                    }
                    // Against ARKit: how far the engine's own path is from it; and, if ARKit was
                    // made the reference, what it did to the stored path.
                    if let c = comparison { info["arkit"] = c.json }
                    if let a = s.assist { info["arkit_assisted"] = a.json }
                    if s.arkitUnfit { info["arkit_unfit"] = true }
                    if let e = out.delayEstimate {
                        info["camera_delay_estimate"] = ["delay_s": e.delay, "first_half_s": e.halves.0, "second_half_s": e.halves.1,
                                                         "correlation": e.correlation, "pairs": e.pairs, "trusted": e.trusted]
                    }
                    // The camera-IMU rotation from the recording, only when its switch is on
                    // (Tuning "mountingCalibration"); beside it as mounting.json, which the
                    // ORB-SLAM3 pass takes with its own switch (OrbSlamPass.swift, `orbSlamMounting`).
                    if let m = out.mounting {
                        var estimate = m.json
                        estimate["applied"] = out.mountingApplied
                        info["mounting"] = estimate
                        try JSONSerialization.data(withJSONObject: estimate, options: [.prettyPrinted, .sortedKeys])
                            .write(to: folder.appendingPathComponent(engine.prefix + "mounting.json"))
                    }
                    try JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted, .sortedKeys])
                        .write(to: folder.appendingPathComponent(engine.prefix + "summary.json"))
                    s.saved = true
                } catch {
                    print("Could not write the phone's result: \(error)")
                }
                if let b = beside {
                    let alone = try? firstRuns[0].get()
                    RecordingPassRunner.writeBeside(b.finish(), config: firstConfig, directory: directory, folder: folder,
                                                    reference: reference, pieces: alone, piecesLane: lanes.first)
                }
                Markers.pass.endInterval("write", writing)
                timing.add("writing the result", Markers.now - writeStarted)
                timing.finish()
                timing.write(to: folder.appendingPathComponent(engine.prefix + "timing.json"))
                s.timing = timing
                summary = s
            } catch {
                failure = "\(error)"
            }
            DispatchQueue.main.async {
                UIApplication.shared.isIdleTimerDisabled = false
                if !self.isStopped { completion(summary, failure) }
            }
        }
    }
}

extension RecordingPassRunner {
    /// A way to compute our own result, to choose from when ARKit is the reference.
    struct Variant {
        var name: String
        var change: (inout RecordingPassConfig) -> Void
    }

    /// The first is the standard, and the only one computed without ARKit as the reference.
    /// The second, every second frame, is nearer to ARKit in dim light (65 to 42 and 24 to
    /// 20 cm on the two dim recordings) and can fail on a regular pattern (docs/OWN_VIO.md,
    /// "Four improvements"), which is why it is a candidate and not the standard. The third is
    /// the standard with another random draw: of nine further settings tried in its place
    /// none stood out (0.83 to 0.87 of a single run's distance for all of them, three
    /// draws of the standard 0.92; "A few settings to choose from"). More points, 480 rows
    /// and a bundle adjustment that takes steps were all farther from ARKit and are not here.
    static let ownVariants: [Variant] = [
        Variant(name: "standard") { _ in },
        Variant(name: "every second frame") { $0.frameRate = 15 },
        Variant(name: "second draw") { $0.odometry.seed = 1 },
    ]

    /// Our own method's config of `variant` as the settings make it now, before what depends on
    /// the recording (the rate by the light) or on Experiments: the pass's, and the one that
    /// tracks while recording (`DuringRecordingTracker`), so that the two track alike.
    static func settingsConfig(_ variant: Variant, first: Bool) -> RecordingPassConfig {
        var config = RecordingPassConfig()
        config.assumedDelay = ResultSettings.cameraDelay
        config.loopClosing = ResultSettings.ownLoopClosing
        config.scaledDecode = ResultSettings.ownScaledDecode
        config.tracker.vImage = ResultSettings.ownTrackerVImage
        config.tracker.metal = ResultSettings.ownTrackerGPU
        config.tracker.verifyOnProcessor = ResultSettings.ownTrackerGPUCheckOnProcessor
        // Rolling shutter: measured in the first run only (it costs fifteen runs of
        // the odometry); every run corrects with the value kept, if that is switched on.
        config.estimateReadout = ResultSettings.measureReadout && first
        config.useMeasuredReadout = ResultSettings.correctReadout
        if ResultSettings.correctReadout && !config.estimateReadout { config.readout = ResultSettings.readout ?? 0 }
        if ResultSettings.ownMountingCalibration { config.mountingCalibration = .apply }
        variant.change(&config)
        return config
    }

    /// When the lane at every second picture follows the recording too (`DuringRecordingTracker.HalfRate`):
    /// with ARKit as reference from the start (its run "every second frame" is always computed);
    /// else with "Two rates joined by the light" once the recording turns dim.
    static var duringHalfRate: DuringRecordingTracker.HalfRate {
        ResultSettings.arkitReference ? .fromStart : (ResultSettings.joinRates ? .whenDim : .no)
    }
    /// The same for a recording made by `source`: one made with the camera alone has no ARKit
    /// path to choose by, so its run "every second frame" is never wanted for that (5 Dec 2026).
    static func duringHalfRate(for source: CaptureSourceKind) -> DuringRecordingTracker.HalfRate {
        source == .arkit ? duringHalfRate : (ResultSettings.joinRates ? .whenDim : .no)
    }

    /// The camera frames' lane computed beside the result from the pieces (both inputs on): its
    /// standard run as camera_frames_trajectory.txt and camera_frames_summary.json, with its
    /// distance to ARKit and that of the pieces' standard run, and the tracks' difference.
    static func writeBeside(_ got: (lane: TrackingLane?, info: [String: Any]), config: RecordingPassConfig, directory: URL, folder: URL,
                            reference: ArkitPath?, pieces: RecordingPassResult?, piecesLane: TrackingLane?) {
        var info: [String: Any] = ["during_recording": got.info]
        func perFrame(_ lane: TrackingLane) -> Double { Double(lane.ids.reduce(0) { $0 + $1.count }) / Double(max(lane.ids.count, 1)) }
        if let l = piecesLane { info["pieces_tracks_per_frame"] = perFrame(l); info["pieces_frames_tracked"] = l.t.count }
        if let l = got.lane { info["tracks_per_frame"] = perFrame(l); info["frames_tracked"] = l.t.count }
        func distance(_ run: RecordingPassResult) -> ArkitComparison? {
            let valid = run.result.t.indices.filter { run.result.valid[$0] }
            return reference.flatMap { compareToArkit(ns: valid.map { (run.result.t[$0] + run.clockOffset) * 1e9 }, p: valid.map { run.result.p[$0] }, reference: $0) }
        }
        if let p = pieces, let c = distance(p) { info["pieces_arkit"] = c.json }
        if let lane = got.lane {
            if lane.cfg.trackingKey != config.trackingKey { info["not_used_because"] = "a setting changed after the record button" }
            else if let run = try? finishRecordingPass(directory: directory, lane: lane, config: config) {
                if let c = distance(run) { info["arkit"] = c.json }
                info["frames"] = run.result.t.count
                info["path_m"] = run.pathLength
                info["camera_delay_used_s"] = run.delay
                try? trajectoryText(run.result, clockOffset: run.clockOffset)
                    .write(to: folder.appendingPathComponent("camera_frames_trajectory.txt"), atomically: true, encoding: .utf8)
            }
        }
        try? JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted, .sortedKeys])
            .write(to: folder.appendingPathComponent("camera_frames_summary.json"))
    }

    /// ORB-SLAM3 on the stored recording (OrbSlamPass.swift); its result goes into
    /// phone_vio as orbslam3_trajectory.txt, orbslam3_map.ply and orbslam3_summary.json.
    /// `waitForVideo`: s to wait for a video still being closed or joined from its pieces (right after a recording).
    fileprivate func runOrbSlam(directory: URL, waitForVideo: Double = 0, progress: @escaping (Double) -> Void,
                                completion: @escaping (MapSummary?, String?) -> Void) {
        #if STORE_BUILD
        // The App Store build leaves ORB-SLAM3 out (store build: ORB-SLAM3 is left out, docs/APP_STORE.md).
        DispatchQueue.main.async { completion(nil, "ORB-SLAM3 is not part of this build.") }
        #else
        let tic = Date()
        var timing = PassTiming(engine: "orbslam3")
        let marker = Markers.pass.beginInterval("ORB-SLAM3 pass", id: Markers.pass.makeSignpostID())
        defer { Markers.pass.endInterval("ORB-SLAM3 pass", marker) }
        var summary: MapSummary?
        var failure: String?
        // What was computed while recording, for orbslam3_timing.json also when no run gives a map.
        var duringRecord: (info: [String: Any], stopped: Double?)?
        do {
            guard let vocabulary = Bundle.main.url(forResource: "ORBvoc", withExtension: "bin") else {
                throw RecordingPassError.missing("the vocabulary of ORB-SLAM3 in the app")
            }
            // The camera delay our own pass measured for this recording, if it ran.
            let folder = resultsFolder(directory)
            var delay = ResultSettings.cameraDelay
            if let data = try? Data(contentsOf: folder.appendingPathComponent("summary.json")),
               let info = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
               let used = info["camera_delay_used_s"] as? NSNumber {
                delay = used.doubleValue
            }
            var last = -1.0
            let loopClosing = ResultSettings.loopClosing
            let earlyIntrinsics = ResultSettings.orbSlam3EarlyIntrinsics
            // ORB-SLAM3 runs once: the plain port gives the same result every time (sequential, every
            // option off), and ARKit's path is only compared with (no ARKit reference for ORB-SLAM3
            // since 5 Dec 2026).
            // How the camera sits in the phone: found from the recording with "Camera turn from the
            // recording" where trusted (OrbSlamPass.swift, `orbSlamMounting`), else the iPhone's.
            let mountingChoice = ResultSettings.orbSlam3MountingCalibration ? orbSlamMounting(directory: directory, waitForVideo: waitForVideo) : nil
            let mounting = mountingChoice?.mounting ?? iPhoneMounting
            // Applied, with the delay found with that rotation, as Our VIO's pass takes it: the delay of
            // summary.json was found with the iPhone's axes (after a quarter turn of the coarse step not to be trusted).
            if let d = mountingChoice?.delay { delay = d }
            let reference = readArkitPath(directory)
            // Computed while recording ("Compute during the recording"): it stands for the run if it
            // started as this run would (the settings) and with our own pass's camera delay to within
            // `delayTolerance`; otherwise the run is computed as always.
            var first: OrbSlamPassResult?
            var duringInfo: [String: Any]?
            // Not for a trimmed recording: what was computed while recording is of the whole recording.
            let whole = RecordingTrim.of(directory) == nil
            let during = whole ? DuringRecording.takeOrbSlam(directory) : nil
            // Not in memory (the app ended, or the page closed, before ORB-SLAM3 was started from
            // it): as it was kept on disk (`OrbSlamDuringStore`).
            let stored = during == nil && whole ? OrbSlamDuringStore.load(directory) : nil
            if during != nil || stored != nil {
                let got = during?.finish { share in
                    let whole = 0.97 * share
                    if whole - last >= 0.01 {
                        last = whole
                        DispatchQueue.main.async { if !self.stoppedNow { progress(whole) } }
                    }
                    return !self.stoppedNow
                } ?? (result: stored!.result, info: stored!.info)
                if self.stoppedNow { throw RecordingPassError.stopped }
                OrbSlamDuringStore.remove(directory)   // taken now, or redone below
                duringInfo = got.info
                duringInfo?["delay_final_s"] = delay
                if stored != nil { duringInfo?["kept_on_disk"] = true }
                // Loop closing and the start rule (5 Dec 2026), as the record button found them.
                let settings = during.map { ($0.loopClosing, $0.earlyIntrinsics) } ?? (stored!.loopClosing, stored!.earlyIntrinsics)
                if let out = got.result {
                    var why: String?
                    if let s = stored, !s.plainPort {
                        why = "computed by an older version of the port"
                    } else if settings.0 != loopClosing || settings.1 != earlyIntrinsics {
                        why = "a setting changed after the record button"
                    } else if angleBetween(mounting, iPhoneMounting) > 1e-9 {
                        why = "the camera-IMU rotation found from the recording differs from the iPhone's, with which ORB-SLAM3 started"
                    } else if abs(out.delay - delay) > DuringRecordingOrbSlam.delayTolerance {
                        why = String(format: "%@'s camera delay is %.1f ms, ORB-SLAM3 started with %.1f ms", MethodNames.own, 1000 * delay, 1000 * out.delay)
                    }
                    if let w = why { duringInfo?["used"] = false; duringInfo?["not_used_because"] = w } else { first = out }
                }
                duringInfo?["redone"] = first == nil
                duringRecord = (duringInfo ?? [:], during?.stoppedTime)
            }
            let keptDuring = first != nil       // the result is the one computed while recording
            let out = try first ?? runOrbSlamPass(directory: directory, vocabulary: vocabulary, delay: delay, mounting: mounting, waitForVideo: waitForVideo,
                                                  loopClosing: loopClosing, earlyIntrinsics: earlyIntrinsics) { share in
                if share - last >= 0.01 {
                    last = share
                    DispatchQueue.main.async { if !self.stoppedNow { progress(share) } }
                }
                return !self.stoppedNow
            }
            let comparison = reference.flatMap { compareToArkit(ns: out.ns, p: out.p, reference: $0) }
            guard let lastP = out.p.last, let lastQ = out.q.last else { throw RecordingPassError.noMap }
            var shot = LiveMapSnapshot()
            shot.time = (out.ns[out.ns.count - 1] - out.ns[0]) * 1e-9
            shot.frames = out.frames
            shot.points = out.points.map { SIMD3<Float>($0) }
            let every = max(1, out.p.count / 3000)
            shot.path = stride(from: 0, to: out.p.count, by: every).map { SIMD3<Float>(out.p[$0]) }
            shot.position = SIMD3<Float>(lastP)
            shot.forward = SIMD3<Float>(lastQ.act(V3(0, 0, 1)))
            shot.up = SIMD3<Float>(out.up ?? V3(0, -1, 0))
            shot.located = true; shot.hasMap = true; shot.metric = true
            shot.pathLength = out.pathLength
            shot.maps = 1
            var s = MapSummary(shot: shot)
            s.duration = shot.time
            s.pathLength = out.pathLength
            s.points = out.points.count
            s.byVision = Double(out.located) / Double(max(out.frames, 1))
            s.maps = 1
            s.metric = true
            s.preview = false
            s.engine = MethodNames.orbSlam
            s.framesGiven = out.frames
            s.loopClosing = loopClosing
            s.coverage = Double(out.ns.count) / Double(max(out.frames, 1))
            s.fastest = out.fastest
            s.arkit = comparison
            s.seconds = Date().timeIntervalSince(tic)
            // How long it took, by stage.
            timing.add("loading the vocabulary", out.loadSeconds)
            timing.add("reading the video", out.decodeSeconds, frames: out.framesDecoded)
            timing.add("working images", out.reduceSeconds, frames: out.frames)
            timing.add("ORB-SLAM3 per frame", out.slamSeconds, frames: out.frames)
            timing.add("ORB-SLAM3 finishing", out.finishSeconds)
            timing.frames = out.frames
            timing.runs = 1
            if duringInfo != nil {
                if let d = during { duringInfo?["stop_to_result_s"] = Markers.now - (d.stoppedTime ?? Markers.now) }
                timing.during = duringInfo
            }
            let writeStarted = Markers.now
            // What the last computation with the other setting of loop closing gave, kept so
            // that both can be read side by side.
            if let data = try? Data(contentsOf: folder.appendingPathComponent("orbslam3_summary.json")),
               let old = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any] {
                let oldClosed = (old["loop_closing"] as? NSNumber)?.boolValue ?? true
                if oldClosed != loopClosing, let gap = (old["start_to_end_m"] as? NSNumber)?.doubleValue {
                    s.otherEnd = (oldClosed, gap)
                } else if let gap = (old["start_to_end_other_m"] as? NSNumber)?.doubleValue,
                          let closed = (old["other_loop_closing"] as? NSNumber)?.boolValue, closed != loopClosing {
                    s.otherEnd = (closed, gap)
                }
            }
            do {
                try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
                var text = ""
                for k in 0..<out.ns.count {
                    let q = out.q[k]
                    text += String(format: "%.0f %.7f %.7f %.7f %.7f %.7f %.7f %.7f\n", out.ns[k], out.p[k].x, out.p[k].y, out.p[k].z,
                                   q.imag.x, q.imag.y, q.imag.z, q.real)
                }
                try text.write(to: folder.appendingPathComponent("orbslam3_trajectory.txt"), atomically: true, encoding: .utf8)
                try plyText(out.points).write(to: folder.appendingPathComponent("orbslam3_map.ply"), atomically: true, encoding: .utf8)
                var info: [String: Any] = [
                    "engine": "ORB-SLAM3 (monocular-inertial), commit 4452a3c, Swift port", "frames": out.frames, "located": out.located,
                    "poses": out.ns.count, "maps": out.maps, "keyframes": out.keyframes, "points": out.points.count,
                    "path_m": out.pathLength, "duration_s": s.duration, "camera_delay_used_s": out.delay,
                    "loading_s": out.loadSeconds, "tracking_s": out.trackSeconds, "total_s": s.seconds,
                    "loop_closing": loopClosing, "preroll_s": out.preroll, "fastest_m_s": out.fastest,
                    "method": MethodNames.orbSlam, "early_intrinsics": earlyIntrinsics,
                ]
                // Started while recording: with the delay and the intrinsics known then (orbslam3_timing.json).
                if let d = duringInfo, keptDuring {
                    info["computed_during_recording"] = ["delay_from": d["delay_from"] ?? "", "intrinsics_from_s": d["intrinsics_from_s"] ?? 0]
                }
                if let up = out.up { info["up"] = [up.x, up.y, up.z] }
                if let c = mountingChoice {
                    info["mounting"] = c.record; info["mounting_log"] = c.log
                    if c.delay != nil { info["camera_delay_from"] = "the camera-IMU rotation's estimate (mounting.delay_s)" }
                }
                if let gap = s.startToEnd { info["start_to_end_m"] = gap }
                if let other = s.otherEnd { info["start_to_end_other_m"] = other.gap; info["other_loop_closing"] = other.closed }
                if let c = comparison { info["arkit"] = c.json }
                try JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted, .sortedKeys])
                    .write(to: folder.appendingPathComponent("orbslam3_summary.json"))
                s.saved = true
            } catch {
                print("Could not write the result of ORB-SLAM3: \(error)")
            }
            timing.add("writing the result", Markers.now - writeStarted)
            timing.finish()
            timing.write(to: folder.appendingPathComponent("orbslam3_timing.json"))
            s.timing = timing
            summary = s
        } catch {
            failure = "\(error)"
            // No run gave a map (or another fault): what happened while recording is written all
            // the same (before 4 Dec 2026 the block was written only with a result).
            if var d = duringRecord?.info, !self.stoppedNow {
                if let stopped = duringRecord?.stopped { d["stop_to_result_s"] = Markers.now - stopped }
                d["pass_failed"] = "\(error)"
                timing.during = d
                timing.finish()
                let folder = resultsFolder(directory)
                try? FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
                timing.write(to: folder.appendingPathComponent("orbslam3_timing.json"))
            }
        }
        DispatchQueue.main.async {
            UIApplication.shared.isIdleTimerDisabled = false
            if !self.stoppedNow { completion(summary, failure) }
        }
        #endif
    }
}

#if !STORE_BUILD
// MARK: - ORB-SLAM3's viewer (OrbSlamSwift/README.md E13b)

/// The map window of ORB-SLAM3's viewer (Viewer::Run's 3D view, MapDrawer::DrawMapPoints, DrawKeyFrames and
/// DrawCurrentCamera) with Core Graphics, from a picture of the viewer (`OrbSlamViewerShot`): on white as in the
/// C++, the points black and the local map's reference points red; the keyframes as frusta, blue, the first of
/// its map red and thick, those of other maps in the colour of their map (mfFrameColors), green / red after the
/// last local BA (optimised / fixed); the covisibility graph (weight >= 100), spanning tree and loop edges, the
/// inertial chain in red; the current camera green. The app's additions: the three graphs can be switched one by
/// one and are told apart (spanning tree darker, loops purple; the C++ draws all three in one green under "Show
/// Graph"), and the tracker's reference keyframe is drawn orange and thick.
/// Views as the C++ menu: camera view (from behind and above the camera, ViewpointX/Y/Z/F of the settings), top
/// view (from above, gravity down: only once the IMU is initialised, as in the C++) and side view (horizontal; in
/// the C++ menu but commented out); following the camera or standing. One finger turns, two zoom (pinch) and move;
/// a double tap returns to the view chosen. The distance is fitted to the map (the C++ stands 3.5 m behind the
/// camera and 50 m above: a monocular map before the IMU's initialisation has no scale, and a phone's room is a few
/// metres), and fitted again when the map's size changes twofold while the view was not moved by hand.
final class OrbSlamMapCanvas: UIView {
    enum Mode: Int, CaseIterable { case camera, top, side }
    struct Layers: OptionSet, Hashable {
        let rawValue: Int
        static let points = Layers(rawValue: 1)
        static let keyFrames = Layers(rawValue: 2)
        static let covisibility = Layers(rawValue: 4)
        static let spanningTree = Layers(rawValue: 8)
        static let loops = Layers(rawValue: 16)
        static let inertial = Layers(rawValue: 32)
        static let localBA = Layers(rawValue: 64)
        /// Viewer::Run's menu at its start with an inertial sensor: points, keyframes, inertial graph
        /// (Show Graph is on only for the sensors without IMU, Show LBA opt off).
        static let standard: Layers = [.points, .keyFrames, .inertial]
        static let graph: Layers = [.covisibility, .spanningTree, .loops]
    }

    var shot: OrbSlamViewerShot? {
        didSet {
            if following { anchorOnCamera() }
            if shot != nil {
                let r = extent()
                if needsFit || (!handMoved && (r > 2 * fitted || r < fitted / 2)) { fit(r) }
            }
            setNeedsDisplay()
        }
    }
    var layers: Layers = .standard { didSet { setNeedsDisplay() } }
    /// Follow Camera: the view moves with the camera (camera view: with its pose; top and side view: with its place).
    var following = true {
        didSet { if following && !oldValue { place(mode) } }
    }
    private(set) var mode: Mode = .camera
    /// How much nearer than fitted the view starts (the simulator's preview; a pinch does the same by hand).
    var zoom: Float = 1

    // The view in the frame of its anchor: where the eye is, the point looked at, the direction up on the screen,
    // and the focal length for a window 1024 wide (pangolin::ProjectionMatrix(1024, 768, f, f, ...)).
    private var eye = SIMD3<Float>(0, -0.7, -3.5)
    private var centre = SIMD3<Float>(0, 0, 0)
    private var up = SIMD3<Float>(0, -1, 0)
    private var focal: Float = 500
    // The anchor: the camera's pose (camera view) or its place (top and side view) when last followed.
    private var anchorR = matrix_identity_float3x3
    private var anchorT = SIMD3<Float>(0, 0, 0)
    private var needsFit = true
    private var fitted: Float = 1          // the map's size the distance was fitted to
    private var handMoved = false          // turned, moved or zoomed since the view was chosen

    override init(frame: CGRect) {
        super.init(frame: frame)
        backgroundColor = .white
        contentMode = .redraw
        layer.cornerRadius = 14
        layer.masksToBounds = true
        isAccessibilityElement = true
        accessibilityLabel = "ORB-SLAM3's map"
        let turn = UIPanGestureRecognizer(target: self, action: #selector(turned))
        turn.maximumNumberOfTouches = 1
        addGestureRecognizer(turn)
        let move = UIPanGestureRecognizer(target: self, action: #selector(moved))
        move.minimumNumberOfTouches = 2
        addGestureRecognizer(move)
        addGestureRecognizer(UIPinchGestureRecognizer(target: self, action: #selector(pinched)))
        let double = UITapGestureRecognizer(target: self, action: #selector(doubleTapped))
        double.numberOfTapsRequired = 2
        addGestureRecognizer(double)
    }

    required init?(coder: NSCoder) { fatalError("not used") }

    /// Camera View / Top View / Side View of the menu: the view of that kind, anchored on the camera now.
    func place(_ m: Mode) {
        mode = m
        switch m {
        case .camera:
            // ModelViewLookAt(ViewpointX, ViewpointY, ViewpointZ, 0, 0, 0, 0, -1, 0) in the camera's frame (orbSlamSettings)
            eye = SIMD3<Float>(0, -0.7, -3.5); centre = .zero; up = SIMD3<Float>(0, -1, 0); focal = 500
        case .top:
            // ModelViewLookAt(0, 0.01, 50, 0, 0, 0, 0, 0, 1) with f = 3000: from above, world y down the screen
            eye = SIMD3<Float>(0, 0, 50); centre = .zero; up = SIMD3<Float>(0, -1, 0); focal = 3000
        case .side:
            eye = SIMD3<Float>(0, -50, 0); centre = .zero; up = SIMD3<Float>(0, 0, 1); focal = 3000
        }
        needsFit = true
        handMoved = false
        anchorOnCamera()
        if shot != nil { fit(extent()) }
        setNeedsDisplay()
    }

    private func anchorOnCamera() {
        guard let s = shot else { return }
        let m = s.map.currentCameraTwc.matrix()
        anchorT = SIMD3<Float>(m.columns.3.x, m.columns.3.y, m.columns.3.z)
        if mode == .camera {
            anchorR = simd_float3x3(SIMD3<Float>(m.columns.0.x, m.columns.0.y, m.columns.0.z),
                                    SIMD3<Float>(m.columns.1.x, m.columns.1.y, m.columns.1.z),
                                    SIMD3<Float>(m.columns.2.x, m.columns.2.y, m.columns.2.z))
        } else {
            anchorR = matrix_identity_float3x3   // Ow: oriented with gravity along z
        }
    }

    /// How far the keyframes and most points (9 in 10) are from the camera.
    private func extent() -> Float {
        guard let s = shot else { return 1 }
        let here = s.map.currentCameraTwc.matrix().columns.3
        let at = SIMD3<Float>(here.x, here.y, here.z)
        var far: [Float] = s.map.keyFrames.map { simd_distance(SIMD3<Float>($0.Twc.columns.3.x, $0.Twc.columns.3.y, $0.Twc.columns.3.z), at) }
        let every = max(1, s.map.mapPoints.count / 500)
        for i in stride(from: 0, to: s.map.mapPoints.count, by: every) { far.append(simd_distance(s.map.mapPoints[i], at)) }
        far.sort()
        return far.isEmpty ? 1 : max(far[far.count * 9 / 10], 1e-3)
    }

    /// The eye far enough that what is `r` from the camera is in the picture, in the direction of the view chosen.
    private func fit(_ r: Float) {
        guard shot != nil else { return }
        needsFit = false
        fitted = r
        let half = 512 / focal   // the half width seen at distance 1
        let d = min(max(1.3 * r / half / max(zoom, 0.01), 1e-3), 1000)
        eye = simd_normalize(eye - centre) * d + centre
    }

    // MARK: Looking

    /// The world's points on the screen: (x, y, depth) or nil behind the eye.
    private func view() -> (project: (SIMD3<Float>) -> SIMD3<Float>, near: Float)? {
        let E = anchorR * eye + anchorT, C = anchorR * centre + anchorT, U = anchorR * up
        let z = C - E
        guard simd_length(z) > 1e-6 else { return nil }
        let zn = simd_normalize(z)
        let xr = simd_cross(-U, zn)
        guard simd_length(xr) > 1e-6 else { return nil }
        let x = simd_normalize(xr), y = simd_cross(zn, x)
        let w = Float(bounds.width), h = Float(bounds.height)
        let f = focal * w / 1024
        return ({ p in
            let d = p - E
            let v = SIMD3<Float>(simd_dot(x, d), simd_dot(y, d), simd_dot(zn, d))
            return SIMD3<Float>(w / 2 + f * v.x / max(v.z, 1e-9), h / 2 + f * v.y / max(v.z, 1e-9), v.z)
        }, 0.01 * simd_length(z) / 3.5)
    }

    @objc private func turned(_ g: UIPanGestureRecognizer) {
        let d = g.translation(in: self)
        g.setTranslation(.zero, in: self)
        let toEye = eye - centre
        let forward = simd_normalize(-toEye)
        let right = simd_normalize(simd_cross(-up, forward))
        let yaw = simd_quatf(angle: Float(d.x) * 0.01, axis: simd_normalize(up))
        let pitch = simd_quatf(angle: Float(d.y) * 0.01, axis: right)
        let turn = yaw * pitch
        eye = centre + turn.act(toEye)
        up = turn.act(up)
        handMoved = true
        setNeedsDisplay()
    }

    @objc private func moved(_ g: UIPanGestureRecognizer) {
        let d = g.translation(in: self)
        g.setTranslation(.zero, in: self)
        let toEye = eye - centre
        let forward = simd_normalize(-toEye)
        let right = simd_normalize(simd_cross(-up, forward)), down = simd_cross(forward, right)
        let k = simd_length(toEye) / (focal * Float(bounds.width) / 1024)
        let shift = (-Float(d.x) * right - Float(d.y) * down) * k
        eye += shift
        centre += shift
        handMoved = true
        setNeedsDisplay()
    }

    @objc private func pinched(_ g: UIPinchGestureRecognizer) {
        let s = Float(max(min(g.scale, 4), 0.25))
        g.scale = 1
        eye = centre + (eye - centre) / s
        handMoved = true
        setNeedsDisplay()
    }

    @objc private func doubleTapped() { place(mode) }

    // MARK: Drawing

    override func draw(_ rect: CGRect) {
        guard let ctx = UIGraphicsGetCurrentContext() else { return }
        ctx.setFillColor(UIColor.white.cgColor)
        ctx.fill(bounds)
        guard let s = shot, let v = view() else { return }
        let project = v.project, near = v.near

        /// A line from a to b, cut at the plane just before the eye.
        func segment(_ a: SIMD3<Float>, _ b: SIMD3<Float>, into path: CGMutablePath) {
            var pa = project(a), pb = project(b)
            if pa.z < near && pb.z < near { return }
            if pa.z < near || pb.z < near {
                // cut in the world, then project
                let t = (near - pa.z) / (pb.z - pa.z)
                let cut = project(a + t * (b - a))
                if pa.z < near { pa = cut } else { pb = cut }
            }
            path.move(to: CGPoint(x: CGFloat(pa.x), y: CGFloat(pa.y)))
            path.addLine(to: CGPoint(x: CGFloat(pb.x), y: CGFloat(pb.y)))
        }
        func stroke(_ path: CGMutablePath, _ colour: UIColor, _ width: CGFloat) {
            ctx.addPath(path)
            ctx.setStrokeColor(colour.cgColor)
            ctx.setLineWidth(width)
            ctx.strokePath()
        }
        /// The frustum DrawKeyFrames / DrawCurrentCamera draw: w, h = 0.75 w, z = 0.6 w in the camera's frame.
        func frustum(_ Twc: simd_float4x4, _ w: Float, into path: CGMutablePath) {
            let h = w * 0.75, z = w * 0.6
            func at(_ p: SIMD3<Float>) -> SIMD3<Float> { let q = Twc * SIMD4<Float>(p, 1); return SIMD3<Float>(q.x, q.y, q.z) }
            let o = at(.zero), a = at(SIMD3(w, h, z)), b = at(SIMD3(w, -h, z)), c = at(SIMD3(-w, -h, z)), d = at(SIMD3(-w, h, z))
            for corner in [a, b, c, d] { segment(o, corner, into: path) }
            segment(a, b, into: path); segment(d, c, into: path); segment(d, a, into: path); segment(c, b, into: path)
        }

        // Points (DrawMapPoints: glPointSize mPointSize = 2)
        if layers.contains(.points) {
            func dots(_ points: [SIMD3<Float>], _ colour: UIColor) {
                let path = CGMutablePath()
                for p in points {
                    let q = project(p)
                    if q.z < near { continue }
                    path.addRect(CGRect(x: CGFloat(q.x) - 1, y: CGFloat(q.y) - 1, width: 2, height: 2))
                }
                ctx.addPath(path)
                ctx.setFillColor(colour.cgColor)
                ctx.fillPath()
            }
            dots(s.map.mapPoints, .black)
            dots(s.map.referencePoints, .red)
        }
        // Graphs (mGraphLineWidth 0.9)
        func edges(_ list: [(Vector3f, Vector3f)], _ colour: UIColor) {
            let path = CGMutablePath()
            for (a, b) in list { segment(a, b, into: path) }
            stroke(path, colour, 0.9)
        }
        if layers.contains(.covisibility) { edges(s.map.covisibilityEdges, UIColor(red: 0, green: 1, blue: 0, alpha: 0.6)) }
        if layers.contains(.spanningTree) { edges(s.map.spanningTreeEdges, UIColor(red: 0, green: 0.45, blue: 0, alpha: 0.8)) }
        if layers.contains(.loops) { edges(s.map.loopEdges, UIColor(red: 0.6, green: 0, blue: 0.8, alpha: 0.8)) }
        if layers.contains(.inertial) { edges(s.map.inertialEdges, UIColor(red: 1, green: 0, blue: 0, alpha: 0.6)) }
        // Keyframes (mKeyFrameLineWidth 1; the first of its map 5)
        if layers.contains(.keyFrames) {
            let colours: [UIColor] = [UIColor(red: 0, green: 0, blue: 1, alpha: 1), UIColor(red: 0.8, green: 0.4, blue: 1, alpha: 1),
                                      UIColor(red: 1, green: 0.2, blue: 0.4, alpha: 1), UIColor(red: 0.6, green: 0, blue: 1, alpha: 1),
                                      UIColor(red: 1, green: 1, blue: 0, alpha: 1), UIColor(red: 0, green: 1, blue: 1, alpha: 1)]
            var byColour: [Int: (UIColor, CGFloat, CGMutablePath)] = [:]
            func add(_ kf: MapDrawerKeyFrame, _ key: Int, _ colour: UIColor, _ width: CGFloat) {
                let entry = byColour[key] ?? (colour, width, CGMutablePath())
                frustum(kf.Twc, s.keyFrameSize, into: entry.2)
                byColour[key] = entry
            }
            for kf in s.map.otherMapKeyFrames {
                if kf.isFirstKF { add(kf, 100, .red, 5) } else { let i = kf.originMapId % 6; add(kf, 10 + i, colours[i], 1) }
            }
            for kf in s.map.keyFrames {
                if kf.isFirstKF { add(kf, 100, .red, 5) }
                else if layers.contains(.localBA) && kf.optimisedInLastBA { add(kf, 1, .green, 1) }
                else if layers.contains(.localBA) && kf.fixedInLastBA { add(kf, 2, .red, 1) }
                else { add(kf, 0, colours[0], 1) }
            }
            for key in byColour.keys.sorted() { let e = byColour[key]!; stroke(e.2, e.0, e.1) }
            if let id = s.referenceKF, let kf = s.map.keyFrames.first(where: { $0.id == id }) {
                let path = CGMutablePath()
                frustum(kf.Twc, s.keyFrameSize, into: path)
                stroke(path, .systemOrange, 3)
            }
        }
        // The current camera (DrawCurrentCamera: mCameraSize, mCameraLineWidth 3, green)
        let camera = CGMutablePath()
        frustum(s.map.currentCameraTwc.matrix(), s.cameraSize, into: camera)
        stroke(camera, UIColor(red: 0, green: 0.8, blue: 0, alpha: 1), 3)
    }
}

/// The page's state of ORB-SLAM3's viewer: a replay of a stored recording (`OrbSlamReplay`) or ORB-SLAM3
/// following the recording (`OrbSlamLiveTap`). The pictures come from the ORB-SLAM3 thread and are handed to the
/// main thread one at a time (a newer one replaces one not yet shown).
final class OrbSlamViewerModel: ObservableObject {
    @Published private(set) var shot: OrbSlamViewerShot?
    @Published private(set) var progress = 0.0
    /// Why the replay ended (the end of the recording, Stop, a fault); nil while it runs.
    @Published private(set) var ended: String?
    @Published var playing: Bool {
        didSet { if playing != oldValue { if playing { replay?.play() } else { replay?.pause() } } }
    }
    /// At the recording's pace, or as fast as it goes.
    @Published var realTime = true {
        didSet { if realTime != oldValue { replay?.setRealTime(realTime) } }
    }
    /// Localization Mode of the menu (replay only).
    @Published var localization = false {
        didSet { if localization != oldValue { replay?.setLocalizationMode(localization) } }
    }
    let replay: OrbSlamReplay?
    let live: OrbSlamLiveTap?
    /// How the camera's picture is turned to stand upright (the recording held in portrait: a quarter turn).
    let orientation: UIImage.Orientation
    /// For the simulator's preview: pause once this many frames are handed over, and what to do (on the main
    /// thread) once a picture of at least that many frames is shown.
    var pauseAt: Int?
    var actions: [(frame: Int, act: (OrbSlamViewerModel) -> Void)] = []
    private var started = false
    private let lock = NSLock()
    private var waiting: OrbSlamViewerShot?
    private var scheduled = false

    init(replay: OrbSlamReplay, held: HoldOrientation, playing: Bool = true) {
        self.replay = replay
        live = nil
        orientation = OrbSlamViewerModel.orientation(held)
        self.playing = playing
    }

    init(live: OrbSlamLiveTap, held: HoldOrientation) {
        replay = nil
        self.live = live
        orientation = OrbSlamViewerModel.orientation(held)
        playing = true
    }

    private static func orientation(_ held: HoldOrientation) -> UIImage.Orientation {
        switch held {
        case .portrait: return .right
        case .landscapeFlipped: return .down
        default: return .up
        }
    }

    func start() {
        guard !started else { return }
        started = true
        if let r = replay {
            r.onShot = { [weak self, weak r] shot in
                guard let self = self else { return }
                if let n = self.pauseAt, shot.handed >= n { self.pauseAt = nil; r?.pause(); DispatchQueue.main.async { self.playing = false } }
                self.post(shot)
                DispatchQueue.main.async {
                    let due = self.actions.filter { $0.frame <= shot.handed }
                    self.actions.removeAll { $0.frame <= shot.handed }
                    for a in due { a.act(self) }
                }
            }
            r.onProgress = { [weak self] share in DispatchQueue.main.async { self?.progress = share } }
            r.onEnd = { [weak self] result, failure in
                let why = failure.map { $0 == "\(RecordingPassError.stopped)" ? "Stopped: ORB-SLAM3 shut down, nothing saved." : "Ended: \($0)." }
                    ?? "End of the recording: ORB-SLAM3 shut down; \(result?.ns.count ?? 0) poses, \(result?.keyframes ?? 0) keyframes."
                DispatchQueue.main.async { self?.ended = why; self?.playing = false; self?.progress = 1 }
            }
            if !playing { r.pause() }
            r.start()
        } else if let l = live {
            l.watch { [weak self] shot in self?.post(shot) }
        }
    }

    /// The page closed: the replay stops (ORB-SLAM3 let go after its frame), the live view stops looking.
    func stop() {
        replay?.stop()
        live?.watch(nil)
    }

    func step() {
        playing = false
        replay?.step()
    }

    /// Reset of the menu: the active map cleared, localisation mode off.
    func reset() {
        localization = false
        replay?.resetActiveMap()
    }

    private func post(_ shot: OrbSlamViewerShot) {
        lock.lock()
        waiting = shot
        let go = !scheduled
        scheduled = true
        lock.unlock()
        guard go else { return }
        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            self.lock.lock()
            let next = self.waiting
            self.waiting = nil
            self.scheduled = false
            self.lock.unlock()
            if let next = next { self.shot = next }
        }
    }
}

extension OrbSlamReplay.Setup {
    /// As the page's pass would run now (`RecordingPassRunner.runOrbSlam`): the camera delay of the result shown
    /// (its orbslam3_summary.json), else our own pass's, else the one kept on the phone; ORB-SLAM3's settings as
    /// they are. Nil without the vocabulary.
    static func asThePass(_ directory: URL) -> OrbSlamReplay.Setup? {
        guard let vocabulary = Bundle.main.url(forResource: "ORBvoc", withExtension: "bin") else { return nil }
        let folder = resultsFolder(directory)
        var delay = ResultSettings.cameraDelay
        for name in ["orbslam3_summary.json", "summary.json"] {
            if let data = try? Data(contentsOf: folder.appendingPathComponent(name)),
               let info = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
               let used = info["camera_delay_used_s"] as? NSNumber {
                delay = used.doubleValue
                break
            }
        }
        return OrbSlamReplay.Setup(directory: directory, vocabulary: vocabulary, delay: delay, loopClosing: ResultSettings.loopClosing,
                                   earlyIntrinsics: ResultSettings.orbSlam3EarlyIntrinsics)
    }
}

/// The map window in SwiftUI.
private struct OrbSlamMapCard: UIViewRepresentable {
    let shot: OrbSlamViewerShot?
    let layers: OrbSlamMapCanvas.Layers
    let mode: OrbSlamMapCanvas.Mode
    let following: Bool
    let placed: Int   // counts the choices of a view, also of the one shown (the C++ menu's buttons)
    let zoom: Float

    final class Coordinator { var placed = -1 }
    func makeCoordinator() -> Coordinator { Coordinator() }
    func makeUIView(context: Context) -> OrbSlamMapCanvas { OrbSlamMapCanvas() }

    func updateUIView(_ canvas: OrbSlamMapCanvas, context: Context) {
        canvas.layers = layers
        canvas.zoom = zoom
        canvas.following = following
        if context.coordinator.placed != placed || canvas.mode != mode {
            context.coordinator.placed = placed
            canvas.place(mode)
        }
        canvas.shot = shot
    }
}

/// ORB-SLAM3's viewer in the app (OrbSlamSwift/README.md E13b): what its own viewer offers (Viewer::Run's menu and windows,
/// FrameDrawer, MapDrawer), on a stored recording replayed through ORB-SLAM3, or while ORB-SLAM3 follows the
/// recording ("Compute during the recording"; looking only). The camera picture as DrawFrame draws it, with its
/// status line (DrawTextInfo); the map (`OrbSlamMapCanvas`); the menu: Follow Camera, Camera / Top / Side View, the
/// layers, Localization Mode, Reset, Stop, Step By Step and Step, and the pace.
struct OrbSlamViewerPage: View {
    @StateObject private var model: OrbSlamViewerModel
    private let onDone: () -> Void
    @State private var layers: OrbSlamMapCanvas.Layers
    @State private var mode: OrbSlamMapCanvas.Mode
    @State private var following: Bool
    @State private var placed = 0
    @State private var needsImu = false
    private let zoom: Float

    init(model: @autoclosure @escaping () -> OrbSlamViewerModel, layers: OrbSlamMapCanvas.Layers = .standard,
         mode: OrbSlamMapCanvas.Mode = .camera, following: Bool = true, zoom: Float = 1, onDone: @escaping () -> Void) {
        self.zoom = zoom
        _model = StateObject(wrappedValue: model())
        _layers = State(initialValue: layers)
        _mode = State(initialValue: mode)
        _following = State(initialValue: following)
        self.onDone = onDone
    }

    private var isReplay: Bool { model.replay != nil }
    private var running: Bool { model.ended == nil }

    var body: some View {
        NavigationStack {
            GeometryReader { geo in
                ScrollView {
                    if geo.size.width > geo.size.height * 1.15 {
                        HStack(alignment: .top, spacing: 12) {
                            VStack(alignment: .leading, spacing: 12) {
                                picture(maxHeight: geo.size.height * 0.6)
                                if isReplay { playback }
                                slam
                            }
                            .frame(width: geo.size.width * 0.42)
                            VStack(alignment: .leading, spacing: 12) {
                                map(height: max(geo.size.height - 24, 240))
                                viewChoice
                                layerChoice
                                legend
                            }
                        }
                        .padding(12)
                    } else {
                        VStack(alignment: .leading, spacing: 12) {
                            picture(maxHeight: geo.size.height * 0.34)
                            map(height: min(geo.size.width - 32, geo.size.height * 0.42))
                            if isReplay { playback }
                            viewChoice
                            layerChoice
                            slam
                            legend
                        }
                        .padding(16)
                    }
                }
                // For looking at the lower half (P2V_PREVIEW_BOTTOM=1) or the middle (=middle) of the page in the simulator.
                .defaultScrollAnchor(ProcessInfo.processInfo.environment["P2V_PREVIEW_BOTTOM"] == "middle" ? .center
                                     : ProcessInfo.processInfo.environment["P2V_PREVIEW_BOTTOM"] != nil ? .bottom : .top)
            }
            .background(Color.appBackground.ignoresSafeArea())
            .navigationTitle("\(MethodNames.orbSlam) viewer")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done", action: onDone) } }
        }
        .onAppear { model.start() }
        .onDisappear { model.stop() }
    }

    // MARK: The camera's picture (FrameDrawer::DrawFrame, DrawTextInfo)

    private var statusLine: String {
        guard let s = model.shot else { return running ? " LOADING ORB VOCABULARY. PLEASE WAIT..." : "" }
        return orbSlamStatusLine(s.frame)
    }

    private func picture(maxHeight: CGFloat) -> some View {
        let s = model.shot
        let turned = model.orientation == .right || model.orientation == .left
        let aspect: CGFloat = s.map { CGFloat(turned ? $0.height : $0.width) / CGFloat(max(turned ? $0.width : $0.height, 1)) } ?? (turned ? 0.75 : 4.0 / 3.0)
        return VStack(alignment: .leading, spacing: 0) {
            ZStack {
                Color.black
                if let image = s?.picture {
                    Image(uiImage: UIImage(cgImage: image, scale: 1, orientation: model.orientation))
                        .resizable()
                        .aspectRatio(contentMode: .fit)
                        .accessibilityLabel("The camera's picture with ORB-SLAM3's points")
                } else if running {
                    ProgressView().tint(.white)
                }
            }
            .aspectRatio(aspect, contentMode: .fit)
            .frame(maxHeight: maxHeight)
            .frame(maxWidth: .infinity)
            Text(statusLine)
                .font(.system(.caption, design: .monospaced))
                .foregroundStyle(.white)
                .lineLimit(2)
                .minimumScaleFactor(0.7)
                .frame(maxWidth: .infinity, alignment: .leading)
                .padding(.horizontal, 6)
                .padding(.vertical, 5)
                .background(Color.black)
        }
        .clipShape(RoundedRectangle(cornerRadius: 14))
    }

    private func map(height: CGFloat) -> some View {
        OrbSlamMapCard(shot: model.shot, layers: layers, mode: mode, following: following, placed: placed, zoom: zoom)
            .frame(height: height)
            .frame(maxWidth: .infinity)
    }

    private var position: String {
        guard let s = model.shot else { return isReplay ? "Starting ORB-SLAM3…" : "Waiting for ORB-SLAM3's next frame…" }
        var text = "Frame \(s.handed)" + (s.recording ? "" : ", from before the recording")
        if s.onlyTracking { text += " · localisation only" }
        return text
    }

    // MARK: The menu

    private var playback: some View {
        VStack(alignment: .leading, spacing: 10) {
            HStack(spacing: 10) {
                Button { model.playing.toggle() } label: {
                    Image(systemName: model.playing ? "pause.fill" : "play.fill").frame(minWidth: 28, minHeight: 22)
                }
                .buttonStyle(.borderedProminent)
                .accessibilityLabel(model.playing ? "Pause" : "Play")
                Button { model.step() } label: { Label("Step", systemImage: "forward.frame.fill") }
                    .buttonStyle(.bordered)
                Spacer(minLength: 0)
                Text(position).font(.footnote).foregroundStyle(.secondary).lineLimit(2).multilineTextAlignment(.trailing)
            }
            .disabled(!running)
            Picker("Pace", selection: $model.realTime) {
                Text("Recording's pace").tag(true)
                Text("As fast as it goes").tag(false)
            }
            .pickerStyle(.segmented)
            .disabled(!running)
            ProgressView(value: model.progress)
            if let ended = model.ended { Text(ended).font(.footnote).foregroundStyle(.secondary) }
        }
        .card()
    }

    private var viewChoice: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Picker("View", selection: Binding(get: { mode }, set: { m in
                    if m != .camera && !(model.shot?.imuInitialised ?? false) { needsImu = true; return }
                    needsImu = false
                    mode = m
                    placed += 1
                })) {
                    Text("Camera").tag(OrbSlamMapCanvas.Mode.camera)
                    Text("Top").tag(OrbSlamMapCanvas.Mode.top)
                    Text("Side").tag(OrbSlamMapCanvas.Mode.side)
                }
                .pickerStyle(.segmented)
                Button { placed += 1 } label: { Image(systemName: "scope") }
                    .buttonStyle(.bordered)
                    .accessibilityLabel("Back to the view chosen")
            }
            Toggle("Follow camera", isOn: $following)
            if needsImu {
                Text("Top and side view need gravity, which ORB-SLAM3 knows once its IMU is initialised (as in its own viewer).")
                    .font(.footnote).foregroundStyle(.secondary)
            }
        }
        .card()
    }

    private func layerToggle(_ title: String, _ layer: OrbSlamMapCanvas.Layers) -> some View {
        Toggle(title, isOn: Binding(get: { layers.contains(layer) }, set: { on in if on { layers.insert(layer) } else { layers.remove(layer) } }))
            .toggleStyle(.button)
            .font(.subheadline)
    }

    private var layerChoice: some View {
        VStack(alignment: .leading, spacing: 6) {
            Text("Shown").font(.subheadline.weight(.semibold))
            LazyVGrid(columns: [GridItem(.adaptive(minimum: 140), alignment: .leading)], alignment: .leading, spacing: 4) {
                layerToggle("Points", .points)
                layerToggle("Keyframes", .keyFrames)
                layerToggle("Covisibility", .covisibility)
                layerToggle("Spanning tree", .spanningTree)
                layerToggle("Loop edges", .loops)
                layerToggle("Inertial chain", .inertial)
                layerToggle("Last local BA", .localBA)
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .card()
    }

    @ViewBuilder
    private var slam: some View {
        if isReplay {
            VStack(alignment: .leading, spacing: 8) {
                Toggle("Localisation mode", isOn: $model.localization)
                    .disabled(!running)
                Text("Tracks against the map as it is and adds nothing to it (ORB-SLAM3's localisation-only mode), from the next frame.")
                    .font(.footnote).foregroundStyle(.secondary)
                HStack {
                    Button("Reset") {
                        // As the C++ menu's Reset: the layers and following back on, localisation off, the active map cleared.
                        layers.formUnion([.points, .keyFrames, .inertial])
                        layers.formUnion(OrbSlamMapCanvas.Layers.graph)
                        following = true
                        model.reset()
                    }
                    .buttonStyle(.bordered)
                    Button("Stop", role: .destructive) { model.replay?.stop() }
                        .buttonStyle(.bordered)
                    Spacer(minLength: 0)
                }
                .disabled(!running)
                Text("Reset clears the active map and ORB-SLAM3 starts a new one; Stop shuts ORB-SLAM3 down. Both act on this replay only: the result of the recording stays as it is.")
                    .font(.footnote).foregroundStyle(.secondary)
            }
            .card()
        } else {
            Text("\(MethodNames.orbSlam) as it follows the recording, a little behind. This only looks: what it computes becomes the result as without the viewer.")
                .font(.footnote).foregroundStyle(.secondary)
                .card()
        }
    }

    private var legend: some View {
        Text("""
        Picture: green squares are points tracked in the map, blue ones points of visual odometry only (localisation mode); \
        green lines while it initialises join the matches with the first frame. Map: black points, the local map's in red; \
        keyframes blue, the first of a map red, other maps in their colour, the reference keyframe orange; after the last \
        local BA green (optimised) and red (fixed); the camera green. Lines: covisibility (weight 100 or more) green, \
        spanning tree dark green, loops purple, inertial chain red. One finger turns, two move and zoom.
        """)
        .font(.footnote).foregroundStyle(.secondary)
        .fixedSize(horizontal: false, vertical: true)
    }
}
#endif

#if STORE_BUILD
/// The App Store build leaves ORB-SLAM3's port and vocabulary out (store build: ORB-SLAM3 is left out, docs/APP_STORE.md).
let orbSlamAvailable = false
#endif
