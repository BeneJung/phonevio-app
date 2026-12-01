//
//  MapView.swift
//  phone2vio live map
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
    /// Called on a single tap.
    var onTap: (() -> Void)?
    /// Larger text and marks for the full size view.
    var large = false { didSet { setNeedsDisplay() } }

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
        let double = UITapGestureRecognizer(target: self, action: #selector(doubleTapped))
        double.numberOfTapsRequired = 2
        addGestureRecognizer(double)
        let single = UITapGestureRecognizer(target: self, action: #selector(tapped))
        single.require(toFail: double)
        addGestureRecognizer(single)
    }

    required init?(coder: NSCoder) { fatalError("not used") }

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

    @objc private func tapped() { onTap?() }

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
        let small = UIFont.systemFont(ofSize: large ? 15 : 11, weight: .semibold)
        func write(_ text: String, at point: CGPoint, color: UIColor = .white, fromRight: Bool = false) {
            let attributes: [NSAttributedString.Key: Any] = [.font: small, .foregroundColor: color]
            let size = (text as NSString).size(withAttributes: attributes)
            (text as NSString).draw(at: CGPoint(x: fromRight ? point.x - size.width : point.x, y: point.y), withAttributes: attributes)
        }
        guard let s = shot, hasExtent, s.maps > 0 else {
            write("Move sideways to start the map", at: CGPoint(x: 8, y: 6))
            return
        }
        // The view: gravity down, turned by `yaw` around the vertical and tilted by `pitch`.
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
        func place(_ q: SIMD3<Float>) -> CGPoint {
            let d = q - centre
            return CGPoint(x: CGFloat(w / 2 + k * simd_dot(d, right)), y: CGFloat(h / 2 - k * simd_dot(d, above)))
        }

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

        // Path.
        if s.path.count >= 2 {
            ctx.setStrokeColor(UIColor.systemOrange.cgColor)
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

        // Texts.
        if lost {
            write("Map lost: slower, a new one starts", at: CGPoint(x: 8, y: 6), color: .systemRed)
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
    var dark = 0.0              // our own odometry: share of the frames too dark to see by
    var stored = false          // read from the recording's folder, not computed just now
    var coverage = 1.0          // share of the frames given that the path has a pose for
    var fastest: Double?        // m/s, highest speed over half a second of the path (ORB-SLAM3 and ARKit)
    var reference = false       // ARKit's own path as recorded, not a result of ours
    var arkit: ArkitComparison? // how far the engine's own path is from ARKit's (before ARKit changed anything)
    var assist: ArkitAssist?    // set if ARKit chose between runs or corrected the size
    var arkitUnfit = false      // ARKit was asked for as the reference, but its own path jumps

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

    var lines: [String] {
        var out: [String] = []
        if reference {
            out.append("Computed by ARKit while recording")
            out.append(String(format: "Path of %.2f m in %.0f s", pathLength, duration))
            if let gap = startToEnd, pathLength > 0 {
                out.append(String(format: "Ends %.2f m from its start (%.1f %% of the path). ARKit corrects its path when it recognises a place.",
                                  gap, 100 * gap / pathLength))
            }
            out.append("ARKit gives no map points to the app.")
            return out
        }
        if metric {
            out.append(String(format: "Path of %.2f m in %.0f s", pathLength, duration))
            if let gap = startToEnd, pathLength > 0 {
                let closed = loopClosing ?? false
                out.append(String(format: "Ends %.2f m from its start (%.1f %% of the path). ", gap, 100 * gap / pathLength)
                           + (coverage < 0.9 ? String(format: "The path covers only %.0f %% of the recording, so this says nothing about drift.", 100 * coverage)
                              : closed && loops == 0 ? "Loop closing was on, but no place was recognised: this is the drift."
                              : closed ? "Loop closing was on: a loop that was recognised is already corrected."
                                       : "No loop closing: after a walk back to the start, this is the drift."))
            }
        } else {
            out.append(String(format: "Path over %.0f s, without a scale", duration))
            out.append("The motion was too short or too even for the accelerometer to fix the size. Nothing here is in metres.")
        }
        out.append("\(points) map points")
        if byVision < 0 {
            // A stored result that does not say.
        } else if engine != nil {
            out.append(String(format: "Located in %.0f %% of the %d frames given; the path covers %.0f s", 100 * byVision, framesGiven, duration))
        } else {
            out.append(String(format: "Camera located against the map in %.0f %% of the frames", 100 * byVision))
        }
        if let engine = engine {
            out.insert("Computed by \(engine)", at: 0)
            if seconds > 0 { out.append(String(format: "Computed in %.0f s", seconds)) }
        } else if !preview {
            if let delay = delay {
                out.append(String(format: "Camera %.0f ms behind the motion sensors, measured from the recording", 1000 * delay))
            } else {
                out.append(String(format: "Camera delay not measurable from this recording; %.0f ms used", 1000 * delayAssumed))
            }
            if seconds > 0 { out.append(String(format: "Computed in %.0f s", seconds)) }
        }
        out.append(contentsOf: arkitLines)
        if saved { out.append("Saved with the recording in the folder phone_vio.") }
        return out
    }
}

extension MapSummary {
    /// How the result stands against ARKit's path, and what ARKit did to it if anything.
    var arkitLines: [String] {
        var out: [String] = []
        func size(_ scale: Double) -> String {
            abs(scale - 1) < 0.005 ? "the same size" : String(format: "%.0f %% %@", 100 * abs(scale - 1), scale > 1 ? "larger" : "smaller")
        }
        if let assist = assist {
            var text = "ARKit-assisted"
            if assist.candidates.count > 1 {
                text += ": of \(assist.candidates.count) runs the one nearest to ARKit's path was kept"
                    + (assist.candidates.indices.contains(assist.kept) ? " (\(assist.candidates[assist.kept].name))" : "")
            }
            if let scale = assist.scaleApplied {
                text += (assist.candidates.count > 1 ? ", and" : ":") + " its size was set to ARKit's (\(size(scale)))"
            }
            text += "."
            if let before = arkit, let after = assist.rmseAfter {
                text += String(format: " By itself it was %.0f cm from ARKit's path on average, now %.0f cm.", 100 * before.rmse, 100 * after)
            }
            out.append(text)
        } else if let c = arkit {
            out.append(String(format: "Against ARKit: %.0f cm apart on average once one path is laid on the other; ARKit's path is %@.",
                              100 * c.rmse, size(c.scale)))
        }
        if arkitUnfit { out.append("ARKit's own path jumps in this recording, so it was not used as the reference.") }
        return out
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

    init(_ s: MapSummary, _ q: RecordingQuality?) {
        func note(_ g: Grade, _ text: String) {
            if g.rawValue > grade.rawValue { grade = g }
            reasons.append(text)
        }
        if s.reference {
            reference = true
            reasons.append("Apple's own odometry, computed while recording. It is not our work: it is here to compare the other results with.")
            if let fastest = s.fastest, fastest > MapSummary.implausibleSpeed {
                note(.poor, String(format: "ARKit's path jumps: at one place it moves at %.0f m/s. It lost the picture there or moved its path. Do not take it as the truth for this recording.", fastest))
            }
            if let dark = q?.darkShare, dark >= 0.2 {
                note(.fair, String(format: "Too dark for %.0f %% of the recording: ARKit is less exact there too.", 100 * dark))
            }
            return
        }
        if !s.metric {
            note(.poor, "No scale: the size of everything here is unknown. Move more at the start, sideways and not only turning.")
        }
        if let dark = q?.darkShare, dark >= 0.03 {
            note(dark >= 0.2 ? .poor : .fair,
                 String(format: "Too dark for %.0f %% of the recording. The path is unreliable there. Record where there is more light.", 100 * dark))
        }
        let losses = max(s.maps - 1, 0)
        if s.engine == nil && losses > 0 {
            let perMinute = Double(losses) / max(s.duration / 60, 0.5)
            // In the dark the losses have that cause, and it is named above.
            let dark = (q?.darkShare ?? 0) >= 0.2
            note(perMinute > 3 ? .poor : .fair,
                 "The map was lost \(losses) time\(losses == 1 ? "" : "s"). Each time the path is carried by the motion sensors for a moment and is less exact."
                 + (dark ? "" : " Move and turn more slowly, and keep objects in view."))
        }
        if let fastest = s.fastest, fastest > MapSummary.implausibleSpeed {
            note(.poor, String(format: "The path jumps: at one place it moves at %.0f m/s, which no hand does. ORB-SLAM3 lost the picture there and ran on the motion sensors alone. Do not trust this result; our own odometry may have done better on this recording.", fastest))
        }
        if s.engine != nil && s.coverage < 0.9 {
            note(s.coverage < 0.5 ? .poor : .fair,
                 String(format: "ORB-SLAM3 has a path for only %.0f %% of the recording. It needs a few seconds of slow sideways motion at the start.", 100 * s.coverage))
        }
        if s.engine == nil && s.dark >= 0.05 {
            note(s.dark < 0.3 ? .fair : .poor,
                 String(format: "%.0f %% of the recording was too dark for the camera. There the picture is mostly the sensor's own noise, the path comes out too short, and the size of the result cannot be trusted. Record with more light.", 100 * s.dark))
        }
        if s.engine == nil && s.byVision >= 0 && s.byVision < 0.9 {
            note(s.byVision < 0.7 ? .poor : .fair,
                 String(format: "The camera was located in only %.0f %% of the frames.", 100 * s.byVision))
        }
        if let change = q?.focalChange, change >= 0.005, !(q?.focusLocked ?? false) {
            note(.fair, String(format: "The lens refocused while recording (focal length changed by %.1f %%). Set \"Focus while recording\" to locked in the settings.", 100 * change))
        }
        if let q = q, q.framesLost > 0 || q.gaps > 20 {
            note(.fair, q.framesLost > 0 ? "\(q.framesLost) camera frames were lost while recording: the phone was too busy."
                                         : "\(q.gaps) times a camera frame came late: the phone was busy.")
        }
        if s.duration < 10 {
            note(.fair, String(format: "Only %.0f s long. The scale needs about 12 s of motion to be reliable.", s.duration))
        }
        // Only where the person made ARKit the reference does it speak against a result.
        if let assist = s.assist, let after = assist.rmseAfter {
            let fair = max(0.25, 0.03 * s.pathLength), poor = max(0.75, 0.10 * s.pathLength)
            if after > fair {
                note(after > poor ? .poor : .fair,
                     String(format: "Even the run nearest to ARKit's path is %.0f cm from it on average.", 100 * after))
            }
            if assist.scaleApplied == nil, let c = s.arkit, s.metric, scaleToApply(c, metric: true) == nil {
                note(.poor, String(format: "Its size is %.1f times off against ARKit's. That is more than a wrong size: this run went wrong, and it was left as it is.",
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
        if reference && grade == .good { return .white }
        switch grade {
        case .good: return .systemGreen
        case .fair: return .systemYellow
        case .poor: return .systemRed
        }
    }
}

/// Which computation a result comes from.
enum ResultEngine: Int, CaseIterable {
    case own = 0        // our own odometry: preview while recording, full pass on the stored video
    case orbSlam3 = 1   // ORB-SLAM3 on the stored video
    case arkit = 2      // ARKit's own path, as recorded: nothing to compute, and not our work

    var title: String {
        switch self {
        case .own: return "Own odometry"
        case .orbSlam3: return "ORB-SLAM3"
        case .arkit: return "ARKit"
        }
    }
    /// Those this build of the app can run.
    static var available: [ResultEngine] { orbSlamAvailable ? [.own, .orbSlam3, .arkit] : [.own, .arkit] }
}

/// Whether the computations start by themselves after a recording (settings on the
/// information page). Off: they start from a button on the result view.
enum ResultSettings {
    static let autoOwnKey = "AutoFullPass"
    static let autoOrbSlam3Key = "AutoOrbSlam3"
    private static let registered: Void = UserDefaults.standard.register(defaults: [autoOwnKey: true, autoOrbSlam3Key: true])

    static func startsByItself(_ engine: ResultEngine) -> Bool {
        _ = registered
        if engine == .arkit { return true }   // only read from the recording
        return UserDefaults.standard.bool(forKey: engine == .own ? autoOwnKey : autoOrbSlam3Key)
    }

    /// ARKit's path as the reference (off by default): each engine is run several times, the
    /// run nearest to ARKit's path is kept and its size set to ARKit's. Such a result is
    /// marked ARKit-assisted wherever it is shown or stored; it is not the engine's own.
    static let arkitReferenceKey = "ArkitReference"
    static var arkitReference: Bool { UserDefaults.standard.bool(forKey: arkitReferenceKey) }
    /// Runs of ORB-SLAM3 to choose from with ARKit as the reference (its runs differ by chance).
    static let arkitRuns = 3

    /// Loop closing for our own odometry (Odometry/LoopClosing.swift). Off unless switched on:
    /// measured against ARKit it neither helped nor hurt, and plain odometry is what the
    /// distance between start and end is meant to judge.
    static let ownLoopClosingKey = "OwnLoopClosing"
    static var ownLoopClosing: Bool { UserDefaults.standard.bool(forKey: ownLoopClosingKey) }
    /// ORB-SLAM3 corrects the path when it recognises a place (on by default). Off: plain
    /// odometry, so that the distance between the start and the end of a loop shows the drift.
    static let loopClosingKey = "OrbSlam3LoopClosing"
    static var loopClosing: Bool {
        UserDefaults.standard.object(forKey: loopClosingKey) == nil ? true : UserDefaults.standard.bool(forKey: loopClosingKey)
    }

    /// ORB-SLAM3 keeps a map that is still young where it would otherwise clear it and start
    /// again (on by default; see orbslam3_set_keep_young_maps). On hand-held recordings it
    /// then has a path for most of a recording instead of for the last part only.
    static let keepYoungMapsKey = "OrbSlam3KeepYoungMaps"
    static var keepYoungMaps: Bool {
        UserDefaults.standard.object(forKey: keepYoungMapsKey) == nil ? true : UserDefaults.standard.bool(forKey: keepYoungMapsKey)
    }

    /// The camera delay last measured on this phone from a recording [s]. It belongs to the
    /// phone, so the next recording starts from it; 15 ms until one was measured.
    static let cameraDelayKey = "CameraDelaySeconds"
    static var cameraDelay: Double {
        let stored = UserDefaults.standard.double(forKey: cameraDelayKey)
        return stored > 0 && stored < 0.06 ? stored : 0.015
    }
    static func remember(cameraDelay: Double) {
        if cameraDelay > 0 && cameraDelay < 0.06 { UserDefaults.standard.set(cameraDelay, forKey: cameraDelayKey) }
    }
}

/// A result stored in a recording's folder (phone_vio) as the result page shows it, or nil
/// if that engine has not run on the recording.
func storedSummary(_ directory: URL, engine: ResultEngine) -> MapSummary? {
    if engine == .arkit { return arkitSummary(directory) }
    let folder = directory.appendingPathComponent("phone_vio")
    let prefix = engine == .own ? "" : "orbslam3_"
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
        s.engine = "ORB-SLAM3"
        s.framesGiven = shot.frames
        s.byVision = number("located").map { $0 / max(Double(shot.frames), 1) } ?? -1
        s.maps = 1
        s.loopClosing = (info["loop_closing"] as? NSNumber)?.boolValue ?? true
        if let poses = number("poses") { s.coverage = poses / max(Double(shot.frames), 1) }
        s.fastest = number("fastest_m_s")
    } else {
        s.byVision = number("located_share") ?? -1
        s.loopClosing = (info["loop_closing"] as? NSNumber)?.boolValue ?? false
        s.loops = s.loopClosing == true ? number("loops").map { Int($0) } : nil
        s.dark = number("dark_share") ?? 0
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

/// Covers the recording screen after a recording, and shows a stored recording's results:
/// the map at full size, what was measured, and the way back. One page per engine, chosen
/// at the top; each shows its result, its progress, or a button to compute it.
final class MapResultView: UIView {
    private struct State {
        var summary: MapSummary?
        var progress: Double?
        var failure: String?
        var waiting = false
    }

    private let content = UIView()
    private let map = MapView()
    private let title = UILabel()
    private let text = UILabel()
    private let done = UIButton(type: .system)
    private let share = UIButton(type: .system)
    private let picker = UISegmentedControl(items: ResultEngine.available.map { $0.title })
    private let compute = UIButton(type: .system)
    private let spinner = UIActivityIndicatorView(style: .large)
    private let bar = UIProgressView(progressViewStyle: .default)
    private let status = UILabel()
    private var states: [ResultEngine: State] = [:]
    private(set) var selected = ResultEngine.own
    /// The recording's folder; with it, a stored result can be shared from here.
    var directory: URL? { didSet { quality = nil } }
    /// Read from the recording's logs when the first full result comes in (they are complete then).
    private var quality: RecordingQuality?
    var onDone: (() -> Void)?
    /// Called when the person asks for an engine's result to be computed.
    var onCompute: ((ResultEngine) -> Void)?

    override init(frame: CGRect) {
        super.init(frame: frame)
        backgroundColor = UIColor.black.withAlphaComponent(0.92)
        addSubview(content)
        map.large = true
        title.text = "On this phone"
        title.font = UIFont.systemFont(ofSize: 22, weight: .bold)
        title.textColor = .white
        text.numberOfLines = 0
        text.font = UIFont.systemFont(ofSize: 15)
        text.textColor = .white
        status.font = UIFont.systemFont(ofSize: 13, weight: .medium)
        status.textColor = UIColor(white: 0.8, alpha: 1)
        status.numberOfLines = 0
        bar.trackTintColor = UIColor(white: 1, alpha: 0.2)
        done.setTitle("Done", for: .normal)
        done.titleLabel?.font = UIFont.systemFont(ofSize: 18, weight: .semibold)
        done.setTitleColor(.black, for: .normal)
        done.backgroundColor = .white
        done.layer.cornerRadius = 12
        done.addTarget(self, action: #selector(doneTapped), for: .touchUpInside)
        share.setImage(UIImage(systemName: "square.and.arrow.up"), for: .normal)
        share.tintColor = .white
        share.accessibilityLabel = "Export"
        share.addTarget(self, action: #selector(shareTapped), for: .touchUpInside)
        compute.setTitle("Compute now", for: .normal)
        compute.titleLabel?.font = UIFont.systemFont(ofSize: 16, weight: .semibold)
        compute.setTitleColor(.black, for: .normal)
        compute.backgroundColor = .systemYellow
        compute.layer.cornerRadius = 10
        compute.contentEdgeInsets = UIEdgeInsets(top: 6, left: 14, bottom: 6, right: 14)
        compute.addTarget(self, action: #selector(computeTapped), for: .touchUpInside)
        picker.selectedSegmentIndex = 0
        picker.overrideUserInterfaceStyle = .dark
        picker.isHidden = ResultEngine.available.count < 2
        picker.addTarget(self, action: #selector(pickerChanged), for: .valueChanged)
        spinner.color = .white
        spinner.hidesWhenStopped = true
        for v in [title, picker, map, text, done, share, compute, spinner, bar, status] as [UIView] {
            v.translatesAutoresizingMaskIntoConstraints = false
            content.addSubview(v)
        }
        let pickerHeight: CGFloat = picker.isHidden ? 0 : 32
        NSLayoutConstraint.activate([
            title.topAnchor.constraint(equalTo: content.topAnchor, constant: 16),
            title.leadingAnchor.constraint(equalTo: content.leadingAnchor, constant: 16),
            done.trailingAnchor.constraint(equalTo: content.trailingAnchor, constant: -16),
            done.centerYAnchor.constraint(equalTo: title.centerYAnchor),
            done.widthAnchor.constraint(equalToConstant: 96),
            done.heightAnchor.constraint(equalToConstant: 40),
            share.trailingAnchor.constraint(equalTo: done.leadingAnchor, constant: -8),
            share.centerYAnchor.constraint(equalTo: done.centerYAnchor),
            share.widthAnchor.constraint(equalToConstant: 44),
            share.heightAnchor.constraint(equalToConstant: 44),
            picker.topAnchor.constraint(equalTo: title.bottomAnchor, constant: picker.isHidden ? 0 : 14),
            picker.leadingAnchor.constraint(equalTo: content.leadingAnchor, constant: 16),
            picker.trailingAnchor.constraint(equalTo: content.trailingAnchor, constant: -16),
            picker.heightAnchor.constraint(equalToConstant: pickerHeight),
            bar.topAnchor.constraint(equalTo: picker.bottomAnchor, constant: 12),
            bar.leadingAnchor.constraint(equalTo: content.leadingAnchor, constant: 16),
            bar.trailingAnchor.constraint(equalTo: content.trailingAnchor, constant: -16),
            status.topAnchor.constraint(equalTo: bar.bottomAnchor, constant: 4),
            status.leadingAnchor.constraint(equalTo: content.leadingAnchor, constant: 16),
            status.trailingAnchor.constraint(lessThanOrEqualTo: compute.leadingAnchor, constant: -8),
            compute.trailingAnchor.constraint(equalTo: content.trailingAnchor, constant: -16),
            compute.topAnchor.constraint(equalTo: bar.bottomAnchor, constant: 4),
            map.topAnchor.constraint(greaterThanOrEqualTo: status.bottomAnchor, constant: 8),
            map.topAnchor.constraint(greaterThanOrEqualTo: compute.bottomAnchor, constant: 8),
            map.leadingAnchor.constraint(equalTo: content.leadingAnchor, constant: 12),
            map.trailingAnchor.constraint(equalTo: content.trailingAnchor, constant: -12),
            text.topAnchor.constraint(equalTo: map.bottomAnchor, constant: 12),
            text.leadingAnchor.constraint(equalTo: content.leadingAnchor, constant: 16),
            text.trailingAnchor.constraint(equalTo: content.trailingAnchor, constant: -16),
            text.bottomAnchor.constraint(equalTo: content.bottomAnchor, constant: -16),
            spinner.centerXAnchor.constraint(equalTo: map.centerXAnchor),
            spinner.centerYAnchor.constraint(equalTo: map.centerYAnchor),
        ])
        let low = map.topAnchor.constraint(equalTo: status.bottomAnchor, constant: 8)
        low.priority = .defaultLow
        low.isActive = true
        compute.setContentCompressionResistancePriority(.required, for: .horizontal)
        text.setContentHuggingPriority(.required, for: .vertical)
        text.setContentCompressionResistancePriority(.required, for: .vertical)
        refresh()
    }

    required init?(coder: NSCoder) { fatalError("not used") }

    /// Fills `rect` of the superview, with the top where the person sees the top.
    func layout(in rect: CGRect, orientation: HoldOrientation) {
        frame = superview?.bounds ?? rect
        let turned = orientation != .portrait
        content.transform = .identity
        content.bounds = CGRect(x: 0, y: 0, width: turned ? rect.height : rect.width, height: turned ? rect.width : rect.height)
        content.center = CGPoint(x: rect.midX, y: rect.midY)
        content.transform = CGAffineTransform(rotationAngle: orientation.angle)
        content.layoutIfNeeded()
    }

    /// Turns to an engine's page.
    func select(_ engine: ResultEngine) {
        selected = engine
        if let index = ResultEngine.available.firstIndex(of: engine) { picker.selectedSegmentIndex = index }
        refresh()
    }

    /// A result of an engine: a preview or the full one.
    func show(_ summary: MapSummary, engine: ResultEngine) {
        var state = states[engine] ?? State()
        state.summary = summary
        if let directory = directory, quality == nil || summary.preview { quality = RecordingQuality(directory: directory) }
        if !summary.preview { state.progress = nil; state.failure = nil; state.waiting = false }
        states[engine] = state
        refresh()
    }

    /// An engine is computing: share done, 0 to 1.
    func show(progress: Double, engine: ResultEngine) {
        var state = states[engine] ?? State()
        state.progress = progress
        state.waiting = false
        state.failure = nil
        states[engine] = state
        if engine == selected { refresh() }
    }

    func show(failure: String, engine: ResultEngine) {
        var state = states[engine] ?? State()
        state.progress = nil
        state.waiting = false
        state.failure = failure
        states[engine] = state
        refresh()
    }

    /// An engine's computation is asked for and waits for the one before it.
    func showWaiting(_ engine: ResultEngine) {
        var state = states[engine] ?? State()
        state.waiting = true
        state.failure = nil
        states[engine] = state
        refresh()
    }

    private func refresh() {
        let state = states[selected] ?? State()
        let full = state.summary.map { !$0.preview } ?? false
        share.isHidden = !states.values.contains { $0.summary?.saved ?? false }
        if let summary = state.summary {
            map.show(summary.shot)
            // The verdict first, in words; the numbers under it.
            let verdict = Verdict(summary, quality)
            let out = NSMutableAttributedString(string: verdict.title + (summary.preview ? " (preview)" : "")
                                                + (summary.assist != nil ? " · ARKit-assisted" : "") + "\n", attributes: [
                .font: UIFont.systemFont(ofSize: 18, weight: .bold), .foregroundColor: verdict.colour])
            let plain: [NSAttributedString.Key: Any] = [.font: UIFont.systemFont(ofSize: 15), .foregroundColor: UIColor.white]
            let faint: [NSAttributedString.Key: Any] = [.font: UIFont.systemFont(ofSize: 13), .foregroundColor: UIColor(white: 0.75, alpha: 1)]
            for reason in verdict.reasons { out.append(NSAttributedString(string: "• " + reason + "\n", attributes: plain)) }
            if verdict.reasons.isEmpty && summary.assist != nil {
                out.append(NSAttributedString(string: "Enough light, the map held, and the path agrees with ARKit's.\n", attributes: plain))
            } else if verdict.reasons.isEmpty {
                out.append(NSAttributedString(string: "Enough light, the map held, and the path is in metres.\n", attributes: plain))
            }
            out.append(NSAttributedString(string: "\n" + summary.lines.joined(separator: "\n"), attributes: faint))
            text.attributedText = out
        } else {
            map.reset()
            text.text = ""
        }
        bar.isHidden = state.progress == nil
        bar.progress = Float(state.progress ?? 0)
        if state.progress != nil && state.summary == nil { spinner.startAnimating() } else { spinner.stopAnimating() }
        compute.isHidden = state.progress != nil || state.waiting || (selected == .arkit && state.summary != nil)
        // Quiet once there is a full result: computing again is the exception then.
        UIView.performWithoutAnimation {
            compute.setTitle(state.failure != nil ? "Try again" : full ? "Compute again" : "Compute now", for: .normal)
            compute.backgroundColor = full ? UIColor(white: 1, alpha: 0.16) : .systemYellow
            compute.setTitleColor(full ? .white : .black, for: .normal)
            compute.layoutIfNeeded()
        }
        if let progress = state.progress {
            let what = selected == .own ? "the full result" : selected == .arkit ? "ARKit's path" : "ORB-SLAM3"
            status.text = (selected == .arkit ? "Reading ARKit's path."
                           : String(format: "Computing \(what) from the stored video: %.0f %%.", 100 * progress)
                             + (ResultSettings.arkitReference ? " Several runs, to choose by ARKit." : ""))
                + (state.summary == nil ? "" : full ? " The earlier result is below." : " Preview below.")
        } else if let failure = state.failure {
            status.text = "Not computed: \(failure)."
        } else if state.waiting {
            status.text = "Waiting for the other computation to finish."
        } else if full {
            status.text = selected == .arkit ? "ARKit's path, as recorded"
                : (selected == .own ? "Full result" : "Result of ORB-SLAM3") + ((state.summary?.stored ?? false) ? ", computed earlier" : "")
        } else if state.summary != nil {
            status.text = "Preview from the recording. The full result is not computed yet."
        } else {
            status.text = "Not computed yet."
        }
    }

    @objc private func pickerChanged() {
        selected = ResultEngine.available[picker.selectedSegmentIndex]
        refresh()
    }

    @objc private func computeTapped() { onCompute?(selected) }

    @objc private func doneTapped() { onDone?() }

    @objc private func shareTapped() {
        guard let directory = directory else { return }
        ResultSharer.share(resultOf: directory, from: share)
    }
}

/// Runs the computations for one result view, one after the other: both are heavy, and two
/// at once would only slow each other down.
final class ResultCoordinator {
    private weak var view: MapResultView?
    private let directory: URL
    private let waitForVideo: Double
    private var waiting: [ResultEngine] = []
    private var current: (engine: ResultEngine, runner: RecordingPassRunner)?
    private var cancelled = false

    /// `waitForVideo`: seconds to wait for a video that is still being closed (right after a recording).
    init(view: MapResultView, directory: URL, waitForVideo: Double) {
        self.view = view
        self.directory = directory
        self.waitForVideo = waitForVideo
        view.onCompute = { [weak self] engine in self?.compute(engine) }
    }

    /// Asks for an engine's result; it starts as soon as nothing else runs.
    func compute(_ engine: ResultEngine) {
        guard !cancelled, current?.engine != engine, !waiting.contains(engine), ResultEngine.available.contains(engine) else { return }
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

/// Runs the pass over a stored recording (RecordingPass.swift) off the main thread, writes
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

    func start(directory: URL, waitForVideo: Double, engine: Engine = .own, progress: @escaping (Double) -> Void,
               completion: @escaping (MapSummary?, String?) -> Void) {
        UIApplication.shared.isIdleTimerDisabled = true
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
            let thread = Thread { self.runOrbSlam(directory: directory, progress: progress, completion: completion) }
            thread.stackSize = 16 << 20
            thread.qualityOfService = .userInitiated
            thread.name = "orbslam3 tracking"
            thread.start()
            return
        }
        queue.async {
            let tic = Date()
            var summary: MapSummary?
            var failure: String?
            do {
                // With ARKit as the reference, every variant is computed and the one nearest
                // to ARKit's path is kept; otherwise the first alone, which is the standard.
                let variants = ResultSettings.arkitReference ? RecordingPassRunner.ownVariants : [RecordingPassRunner.ownVariants[0]]
                var reference: ArkitPath?
                var unfit = false
                var runs: [(out: RecordingPassResult, comparison: ArkitComparison?, candidate: Int)] = []
                var assist = ArkitAssist()
                var last = -1.0
                for (index, variant) in variants.enumerated() {
                    var config = RecordingPassConfig()
                    config.waitForVideo = index == 0 ? waitForVideo : 0
                    config.assumedDelay = ResultSettings.cameraDelay
                    config.loopClosing = ResultSettings.ownLoopClosing
                    variant.change(&config)
                    let run: RecordingPassResult
                    do {
                        run = try runRecordingPass(directory: directory, config: config) { share in
                            let whole = (Double(index) + share) / Double(variants.count)
                            if whole - last >= 0.01 {
                                last = whole
                                DispatchQueue.main.async { if !self.isStopped { progress(whole) } }
                            }
                            return !self.isStopped
                        }
                    } catch {
                        if index == 0 || self.isStopped { throw error }
                        assist.candidates.append(.init(name: variant.name, comparison: nil))
                        continue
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
                var keptRun = 0
                for k in runs.indices {
                    if let a = runs[k].comparison, let b = runs[keptRun].comparison, arkitScore(a) < arkitScore(b) { keptRun = k }
                }
                let out = runs[keptRun].out
                var res = out.result
                var points = out.points
                let comparison = runs[keptRun].comparison
                let assisted = ResultSettings.arkitReference && comparison != nil && !unfit
                if assisted, let c = comparison {
                    assist.kept = runs[keptRun].candidate
                    assist.rmseAfter = c.rmse
                    if let factor = scaleToApply(c, metric: res.metresFrom != "none"),
                       let origin = res.t.indices.first(where: { res.valid[$0] }).map({ res.p[$0] }) {
                        // The size from ARKit, about the first position: the result keeps its own frame.
                        res.p = res.p.map { origin + factor * ($0 - origin) }
                        points = points.map { origin + factor * ($0 - origin) }
                        if res.metresFrom == "none" { res.metresFrom = "ARKit" }
                        assist.scaleApplied = factor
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
                s.byVision = Double(res.fromVision.filter { $0 }.count) / Double(max(n, 1))
                s.maps = (res.odometry.segment.max() ?? -1) + 1
                s.loopClosing = ResultSettings.ownLoopClosing
                s.loops = ResultSettings.ownLoopClosing ? out.loops.count : nil
                s.dark = out.darkShare
                s.metric = res.metresFrom != "none"
                s.preview = false
                s.delay = (out.delayEstimate?.trusted ?? false) ? out.delay : nil
                s.delayAssumed = out.delay
                if let measured = s.delay { ResultSettings.remember(cameraDelay: measured) }
                s.seconds = Date().timeIntervalSince(tic)
                let folder = directory.appendingPathComponent("phone_vio")
                do {
                    try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
                    // Times on the IMU clock, as the offline pipeline writes them.
                    try trajectoryText(res, clockOffset: out.clockOffset)
                        .write(to: folder.appendingPathComponent("trajectory.txt"), atomically: true, encoding: .utf8)
                    try plyText(points, colors: out.colors).write(to: folder.appendingPathComponent("map.ply"), atomically: true, encoding: .utf8)
                    var info: [String: Any] = [
                        "metres_from": res.metresFrom, "duration_s": s.duration, "path_m": s.pathLength, "points": s.points,
                        "located_share": s.byVision, "maps": s.maps, "frames": n, "rows": out.rows,
                        "camera_delay_used_s": out.delay, "tracking_s": out.trackSeconds, "odometry_s": out.odometrySeconds,
                        "total_s": s.seconds, "log": res.odometry.log, "preroll_s": out.preroll,
                        "loop_closing": ResultSettings.ownLoopClosing, "loops": out.loops.count, "dark_share": out.darkShare,
                    ]
                    if let up = res.up { info["up"] = [up.x, up.y, up.z] }
                    if let gap = s.startToEnd { info["start_to_end_m"] = gap }
                    // Against ARKit: how far the engine's own path is from it; and, if ARKit was
                    // made the reference, what it did to the stored path.
                    if let c = comparison { info["arkit"] = c.json }
                    if let a = s.assist { info["arkit_assisted"] = a.json }
                    if s.arkitUnfit { info["arkit_unfit"] = true }
                    if let e = out.delayEstimate {
                        info["camera_delay_estimate"] = ["delay_s": e.delay, "first_half_s": e.halves.0, "second_half_s": e.halves.1,
                                                         "correlation": e.correlation, "pairs": e.pairs, "trusted": e.trusted]
                    }
                    try JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted, .sortedKeys])
                        .write(to: folder.appendingPathComponent("summary.json"))
                    s.saved = true
                } catch {
                    print("Could not write the phone's result: \(error)")
                }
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

    /// ORB-SLAM3 on the stored recording (OrbSlamPass.swift); its result goes into
    /// phone_vio as orbslam3_trajectory.txt, orbslam3_map.ply and orbslam3_summary.json.
    fileprivate func runOrbSlam(directory: URL, progress: @escaping (Double) -> Void,
                                completion: @escaping (MapSummary?, String?) -> Void) {
        let tic = Date()
        var summary: MapSummary?
        var failure: String?
        do {
            guard let vocabulary = Bundle.main.url(forResource: "ORBvoc", withExtension: "bin") else {
                throw RecordingPassError.missing("the vocabulary of ORB-SLAM3 in the app")
            }
            // The camera delay our own pass measured for this recording, if it ran.
            let folder = directory.appendingPathComponent("phone_vio")
            var delay = ResultSettings.cameraDelay
            if let data = try? Data(contentsOf: folder.appendingPathComponent("summary.json")),
               let info = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
               let used = info["camera_delay_used_s"] as? NSNumber {
                delay = used.doubleValue
            }
            var last = -1.0
            let loopClosing = ResultSettings.loopClosing
            // ORB-SLAM3 builds its map on threads that race the frames, so two runs on one
            // recording differ. With ARKit as the reference it is run up to three times and
            // the run nearest to ARKit's path is kept; otherwise once.
            let reference = readArkitPath(directory)
            let unfit = (reference?.fastest ?? 0) > MapSummary.implausibleSpeed
            let wanted = ResultSettings.arkitReference && reference != nil && !unfit ? ResultSettings.arkitRuns : 1
            var assist = ArkitAssist()
            var best: (out: OrbSlamPassResult, comparison: ArkitComparison?)?
            var failed: Error?
            for run in 0..<wanted {
                // Each run leaves some hundred MB behind that ORB-SLAM3 does not give back
                // (orbslam3-ios/README.md); no further run if the phone is short of memory.
                #if os(iOS)
                if run > 0 && os_proc_available_memory() < 1_500_000_000 { break }
                #endif
                let name = "run \(run + 1)"
                do {
                    let one = try runOrbSlamPass(directory: directory, vocabulary: vocabulary, delay: delay, loopClosing: loopClosing,
                                                 keepYoungMaps: ResultSettings.keepYoungMaps) { share in
                        let whole = (Double(run) + share) / Double(wanted)
                        if whole - last >= 0.01 {
                            last = whole
                            DispatchQueue.main.async { if !self.stoppedNow { progress(whole) } }
                        }
                        return !self.stoppedNow
                    }
                    let comparison = reference.flatMap { compareToArkit(ns: one.ns, p: one.p, reference: $0) }
                    assist.candidates.append(.init(name: name, comparison: comparison))
                    let better: Bool
                    if let b = best {
                        if let a = comparison, let old = b.comparison { better = arkitScore(a) < arkitScore(old) }
                        else { better = comparison != nil && b.comparison == nil }
                    } else { better = true }
                    if better { best = (one, comparison); assist.kept = assist.candidates.count - 1 }
                    // Close to ARKit over nearly the whole recording: no need for another run.
                    if let c = comparison, c.covered > 0.9, c.rmseScaled < 0.05 { break }
                } catch {
                    if self.stoppedNow { throw error }
                    failed = error
                    assist.candidates.append(.init(name: name, comparison: nil))
                }
            }
            guard var out = best?.out else { throw failed ?? RecordingPassError.noMap }
            let comparison = best?.comparison
            let assisted = ResultSettings.arkitReference && comparison != nil && !unfit
            if assisted, let c = comparison {
                assist.rmseAfter = c.rmse
                if let factor = scaleToApply(c, metric: true), let origin = out.p.first {
                    out.p = out.p.map { origin + factor * ($0 - origin) }
                    out.points = out.points.map { origin + factor * ($0 - origin) }
                    out.pathLength *= factor
                    out.fastest *= factor
                    assist.scaleApplied = factor
                    assist.rmseAfter = c.rmseScaled
                }
            }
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
            s.engine = "ORB-SLAM3"
            s.framesGiven = out.frames
            s.loopClosing = loopClosing
            s.coverage = Double(out.ns.count) / Double(max(out.frames, 1))
            s.fastest = out.fastest
            s.arkit = comparison
            s.assist = assisted ? assist : nil
            s.arkitUnfit = ResultSettings.arkitReference && unfit
            s.seconds = Date().timeIntervalSince(tic)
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
                    "engine": "ORB-SLAM3 (monocular-inertial), commit 4452a3c", "frames": out.frames, "located": out.located,
                    "poses": out.ns.count, "maps": out.maps, "keyframes": out.keyframes, "points": out.points.count,
                    "path_m": out.pathLength, "duration_s": s.duration, "camera_delay_used_s": out.delay,
                    "loading_s": out.loadSeconds, "tracking_s": out.trackSeconds, "total_s": s.seconds,
                    "loop_closing": loopClosing, "preroll_s": out.preroll, "fastest_m_s": out.fastest,
                    "keep_young_maps": ResultSettings.keepYoungMaps,
                ]
                if let up = out.up { info["up"] = [up.x, up.y, up.z] }
                if let gap = s.startToEnd { info["start_to_end_m"] = gap }
                if let c = comparison { info["arkit"] = c.json }
                if let a = s.assist { info["arkit_assisted"] = a.json }
                if s.arkitUnfit { info["arkit_unfit"] = true }
                try JSONSerialization.data(withJSONObject: info, options: [.prettyPrinted, .sortedKeys])
                    .write(to: folder.appendingPathComponent("orbslam3_summary.json"))
                s.saved = true
            } catch {
                print("Could not write the result of ORB-SLAM3: \(error)")
            }
            summary = s
        } catch {
            failure = "\(error)"
        }
        DispatchQueue.main.async {
            UIApplication.shared.isIdleTimerDisabled = false
            if !self.stoppedNow { completion(summary, failure) }
        }
    }
}

/// Opens the export page (ExportView.swift) over whatever is on the screen.
enum ResultSharer {
    /// The view controller on top, to present from.
    private static func presenter(for view: UIView?) -> UIViewController? {
        var responder: UIResponder? = view
        while let r = responder {
            if let controller = r as? UIViewController { return top(controller) }
            responder = r.next
        }
        let scenes = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }
        let root = scenes.flatMap { $0.windows }.first { $0.isKeyWindow }?.rootViewController
        return root.map(top)
    }

    private static func top(_ controller: UIViewController) -> UIViewController {
        var c = controller
        while let presented = c.presentedViewController { c = presented }
        return c
    }

    static func share(resultOf directory: URL, from view: UIView?) {
        guard let presenter = presenter(for: view) else { return }
        var page: UIViewController?
        let export = ExportView(directory: directory) { page?.dismiss(animated: true) }
        let host = UIHostingController(rootView: export)
        page = host
        presenter.present(host, animated: true)
    }
}
