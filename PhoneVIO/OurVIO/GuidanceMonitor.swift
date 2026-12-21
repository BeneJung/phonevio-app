//
//  GuidanceMonitor.swift
//  Our VIO (live guidance)
//
//  Turns what the live tracker sees into what the person recording should know.
//
//  The odometry places every frame against points whose position in space it knows, and it
//  can only know that for points it has seen from two places. How many such points are in
//  view ("mappable") is therefore the number that says whether it works:
//
//    warning  the number is getting low: it still works, but is close to where it would not
//    error    the number is below what the odometry needs to place a frame: the position
//             during this stretch comes from the accelerometer alone, and the recording is
//             less accurate here
//
//  There are three ways to run out of such points, and the message names the one at hand:
//  turning so fast that points leave the image before they are of use, a view with nothing
//  to track, and turning on the spot (points are tracked, but never seen from a second place).
//
//  Where the numbers come from: docs/OWN_VIO.md in the phonevio repository, "Live guidance".
//

import Foundation

public enum GuidanceLevel: Int {
    case ok = 0
    case warning = 1
    case error = 2
}

public struct GuidanceState: Equatable {
    public var level: GuidanceLevel = .ok
    public var code: String = "ok"       // stable name, written to the recording
    public var message: String = ""      // shown to the person

    public init(level: GuidanceLevel = .ok, code: String = "ok", message: String = "") {
        self.level = level; self.code = code; self.message = message
    }
}

public struct GuidanceConfig {
    public var warnBelow: Int = 60            // mappable points
    public var errorBelow: Int = 25
    public var recoverAt: Int = 40            // after an error: the odometry needs 40 points for a new map
    public var warnAfter: Double = 0.2        // s the number must stay low before a warning shows
    public var errorAfter: Double = 0.1
    public var holdFor: Double = 1.5          // s a message stays after its cause is gone
    public var fastTurn: Double = 45          // deg/s, mean over `turnWindow`
    public var turnWindow: Double = 0.5
    public var fewTracked: Int = 100          // tracked points: below, the view offers little to track
    public var stillFlow: Float = 0.7         // px per 1/30 s: below this and `stillTurn` the phone is at rest
    public var stillTurn: Double = 5          // deg/s
    public var startAfter: Double = 3.0       // s of motion without a first map before the start hint
    public var collectFrom: Int = 40          // mappable points from which a frame counts as located
    public var enoughAfter: Double = 12       // s of located frames the odometry wants before it fixes the scale
    // Mean image value (0-255) below which it is too dark. In the phone's recordings of
    // 30 Nov 2026 tracking held at 90 and above, was patchy at 30-40 and gone below 20.
    public var darkBelow: Float = 28
    public var darkAfter: Double = 0.7        // s it must stay dark before the message shows

    public init() {}
}

public final class GuidanceMonitor {
    public var config: GuidanceConfig
    private var lastTime: Double?
    private var hadMap = false         // the number has been healthy once
    private var movingTime: Double = 0 // s in motion before the first map
    private var lowSince: Double?
    private var lostSince: Double?
    private var lost = false           // error state, kept until there are enough points for a new map
    private var shown = GuidanceState()
    private var shownUntil: Double = 0
    private var turns: [(t: Double, rate: Double)] = []
    private var darkSince: Double?
    /// Seconds so far in which the odometry could place the frames, of those it still
    /// keeps (`forget`). Its scale is reliable from `config.enoughAfter` on; a shorter
    /// recording still gives a result, with a scale that tends to be a few percent off
    /// (docs/OWN_VIO.md, stage 3f).
    public private(set) var collected: Double = 0
    private var stretches: [(t: Double, dt: Double)] = []   // what `collected` is made of
    private var oldest = 0                                  // stretches before this one are forgotten

    public init(config: GuidanceConfig = GuidanceConfig()) {
        self.config = config
    }

    public func reset() {
        lastTime = nil
        collected = 0
        stretches.removeAll()
        oldest = 0
        hadMap = false
        movingTime = 0
        lowSince = nil
        lostSince = nil
        lost = false
        shown = GuidanceState()
        shownUntil = 0
        turns.removeAll()
        darkSince = nil
    }

    public func update(_ s: LiveTrackerStats) -> GuidanceState {
        let cfg = config
        let t = s.timestamp
        let dt = min(max(t - (lastTime ?? t), 0), 0.2)
        lastTime = t
        let rate = s.turnRate * 180 / .pi
        turns.append((t, rate))
        turns.removeAll { $0.t < t - cfg.turnWindow }
        let turn = turns.map { $0.rate }.reduce(0, +) / Double(max(turns.count, 1))
        let moving = Double(s.flow) >= Double(cfg.stillFlow) * 30 * dt || rate >= cfg.stillTurn
        if s.mappable >= cfg.collectFrom && dt > 0 {
            collected += dt
            stretches.append((t, dt))
        }

        var now = GuidanceState()
        if !hadMap {
            // Before the first map nothing is wrong: a phone at rest gives no second
            // viewpoint. Only if it moves for a while without one is a hint needed.
            if s.mappable >= cfg.warnBelow {
                hadMap = true
            } else {
                if moving { movingTime += dt }
                if movingTime >= cfg.startAfter {
                    now = cause(s, turn, level: .warning)
                }
            }
        } else {
            // A phone at rest loses nothing: the number only counts as low while it moves.
            if s.mappable < cfg.warnBelow && moving { if lowSince == nil { lowSince = t } } else { lowSince = nil }
            if s.mappable < cfg.errorBelow && moving { if lostSince == nil { lostSince = t } } else { lostSince = nil }
            if let since = lostSince, t - since >= cfg.errorAfter { lost = true }
            if lost && s.mappable >= cfg.recoverAt { lost = false }
            if lost {
                now = cause(s, turn, level: .error)
            } else if let since = lowSince, t - since >= cfg.warnAfter {
                now = cause(s, turn, level: .warning)
            }
        }
        // Too dark: said whatever the number of points is. In the dark the points that are
        // left are noise, and the camera's long exposure blurs every motion.
        if s.brightness > 0 && s.brightness < cfg.darkBelow { if darkSince == nil { darkSince = t } } else { darkSince = nil }
        if let since = darkSince, t - since >= cfg.darkAfter {
            let isLost = now.level == .error
            now = GuidanceState(level: isLost ? .error : .warning, code: isLost ? "lost_dark" : "warn_dark",
                                message: isLost ? "Tracking lost: too dark. Go where there is more light."
                                                : "Too dark here. Go where there is more light, or switch a light on.")
        }
        // A message stays for a moment so that it can be read, and a warning never replaces
        // an error that is still being shown.
        if now.level != .ok && now.level.rawValue >= shown.level.rawValue {
            shown = now
            shownUntil = t + cfg.holdFor
        } else if t >= shownUntil {
            shown = now
            shownUntil = now.level == .ok ? 0 : t + cfg.holdFor
        }
        return shown
    }

    /// Frames before `time` no longer count: the odometry gave them up before the recording
    /// (LiveOdometry.keptSince), and its final fit will not have them.
    public func forget(before time: Double) {
        while oldest < stretches.count && stretches[oldest].t < time {
            collected -= stretches[oldest].dt
            oldest += 1
        }
        if oldest > 1000 {
            stretches.removeFirst(oldest)
            oldest = 0
        }
        collected = max(collected, 0)
    }

    /// Why are there too few mappable points?
    private func cause(_ s: LiveTrackerStats, _ turn: Double, level: GuidanceLevel) -> GuidanceState {
        let lost = level == .error
        if turn >= config.fastTurn {
            return GuidanceState(level: level, code: lost ? "lost_turn" : "warn_turn",
                                 message: lost ? "Tracking lost: turned too fast. Move sideways slowly to recover."
                                               : "Turn more slowly.")
        }
        if s.tracked < config.fewTracked {
            return GuidanceState(level: level, code: lost ? "lost_plain" : "warn_plain",
                                 message: lost ? "Tracking lost: nothing to hold on to in view. Point at objects or edges."
                                               : "Few details in view. Keep objects or edges in the picture.")
        }
        return GuidanceState(level: level, code: lost ? "lost_spot" : "warn_spot",
                             message: lost ? "Tracking lost: turned on the spot. Move sideways slowly to recover."
                                           : "Move the phone sideways, not only turn it.")
    }
}
