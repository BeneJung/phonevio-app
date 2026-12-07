//
//  RateJoin.swift
//  Our VIO
//
//  Following the light: how dim a recording is (from the tracker's brightness of each picture as
//  the app logged it while recording, guidance.csv), and two complete runs of one recording,
//  every picture and every second one, joined by it. The app reads guidance.csv and decides from
//  its settings whether to join (Guidance/Tuning.swift in the app, "Frames per second by the
//  light" and "Two rates joined by the light").
//

import Foundation
import simd

// MARK: - Two rates joined by the light

// Two complete runs of one recording, every picture and every second one, are left as they are
// and their finished paths are joined: the dim stretches come from the half-rate run. A join is a
// shift, the mean offset between the two paths over the second before the cut; both runs start
// in the same orientation (first picture, gyro), so nothing is turned or resized. This is the one
// way of switching that cost nothing when measured (code/docs/OWN_VIO.md, step 4 and the
// recording ae44866562; code/eval/adaptive/stitch.py and holdout.py, which this follows).
public enum RateJoin {
    /// The share of a recording's pictures under a brightness of 30, from what the app logged
    /// while recording (guidance.csv, the tracker's mean brightness of each picture it looked
    /// at, as a table: `readNumberTable` in the app); nil if the recording has no such log. The
    /// same of guidance.csv as read so far while recording (`DuringRecordingTracker`).
    public static func dimShare(_ table: [String: [Double]]) -> Double? {
        guard let brightness = table["brightness"]?.filter({ $0.isFinite && $0 > 0 }),
              brightness.count >= 30 else { return nil }
        return Double(brightness.filter { $0 < 30 }.count) / Double(brightness.count)
    }

    /// "Frames per second by the light": the rate of a pass from the recording's dim share
    /// (`dimShare`; nil: the recording has no brightness log), and what was done in words.
    public static func chooseRate(dimShare share: Double?, in config: inout RecordingPassConfig) -> String {
        guard let share = share else {
            config.frameRate = 30
            return "the recording has no brightness log, so every picture is used"
        }
        config.frameRate = share > 0.2 ? 15 : 30
        return String(format: "%.0f %% of the recording is dim, so %@ is used", 100 * share, share > 0.2 ? "every second picture" : "every picture")
    }

    /// The dim stretches of a recording, on the clock of its pictures: brightness (guidance.csv,
    /// averaged over 1 s) under 30 for at least 4 s. Also of guidance.csv as read so far (while
    /// recording, `DuringRecordingTracker`).
    public static func dimStretches(_ table: [String: [Double]]) -> [ClosedRange<Double>] {
        guard let time = table["timestamp"], let light = table["brightness"], time.count == light.count else { return [] }
        let rows = time.indices.filter { time[$0].isFinite && light[$0].isFinite && light[$0] > 0 }
        guard rows.count >= 30 else { return [] }
        let t = rows.map { time[$0] }, b = rows.map { light[$0] }
        var sum = [0.0]
        for value in b { sum.append(sum[sum.count - 1] + value) }
        var out: [ClosedRange<Double>] = []
        var start: Int?
        var lo = 0, hi = 0
        for i in t.indices {
            while t[i] - t[lo] > 0.5 { lo += 1 }
            while hi + 1 < t.count && t[hi + 1] - t[i] <= 0.5 { hi += 1 }
            let dim = (sum[hi + 1] - sum[lo]) / Double(hi + 1 - lo) < 30
            if dim && start == nil { start = i }
            if let s = start, !dim || i == t.count - 1 {
                let end = dim ? i : i - 1
                if t[end] - t[s] >= 4 { out.append(t[s]...t[end]) }
                start = nil
            }
        }
        return out
    }

    /// The run with every picture, with the stretches `dim` taken from the half-rate run.
    /// Returns nil if no stretch could be taken over; `joins` counts the cuts.
    public static func join(_ base: RecordingPassResult, half: RecordingPassResult, dim: [ClosedRange<Double>]) -> (out: RecordingPassResult, joins: Int, seconds: Double)? {
        let t = base.result.t.map { $0 + base.clockOffset }
        let th = half.result.t.map { $0 + half.clockOffset }
        let n = t.count
        guard n > 1, th.count > 1 else { return nil }
        // The half-rate run on the pictures of the other one. Each run measures its own camera
        // delay, so the times differ by a few ms: the nearest within 10 ms, or between the two
        // neighbours for the pictures the half-rate run left out.
        var hp = [V3](repeating: .zero, count: n), hR = base.result.R
        var hValid = [Bool](repeating: false, count: n), hVision = [Bool](repeating: false, count: n)
        var j = 0
        for i in 0..<n {
            while j < th.count && th[j] < t[i] { j += 1 }
            let before = j - 1, after = j
            var nearest = -1
            if after < th.count && abs(th[after] - t[i]) <= 0.010 { nearest = after }
            if before >= 0 && abs(th[before] - t[i]) <= 0.010 && (nearest < 0 || abs(th[before] - t[i]) < abs(th[nearest] - t[i])) { nearest = before }
            if nearest >= 0 {
                guard half.result.valid[nearest] else { continue }
                hp[i] = half.result.p[nearest]; hR[i] = half.result.R[nearest]
                hValid[i] = true; hVision[i] = half.result.fromVision[nearest]
            } else if before >= 0 && after < th.count && th[after] - th[before] <= 0.11,
                      half.result.valid[before] && half.result.valid[after] {
                let w = (t[i] - th[before]) / (th[after] - th[before])
                hp[i] = half.result.p[before] + w * (half.result.p[after] - half.result.p[before])
                hR[i] = simd_slerp(half.result.R[before], half.result.R[after], w)
                hValid[i] = true
                hVision[i] = half.result.fromVision[before] && half.result.fromVision[after]
            }
        }
        var res = base.result
        let ownP = base.result.p, ownValid = base.result.valid
        // The shift that lays `p` onto the path so far, over the second before `cut`; without
        // enough pictures that both have, from the last place of the path to the first of `p`.
        func shift(_ p: [V3], _ valid: [Bool], at cut: Double) -> (V3, enough: Bool)? {
            var sum = V3.zero, count = 0
            for i in 0..<n where t[i] >= cut - 1 && t[i] < cut && res.valid[i] && valid[i] { sum += res.p[i] - p[i]; count += 1 }
            if count >= 15 { return (sum / Double(count), true) }
            guard let last = (0..<n).last(where: { t[$0] < cut && res.valid[$0] }),
                  let first = (0..<n).first(where: { t[$0] >= cut && valid[$0] }) else { return nil }
            return (res.p[last] - p[first], false)
        }
        var joins = 0, seconds = 0.0
        for stretch in dim {
            let a = stretch.lowerBound, b = stretch.upperBound
            if a <= t[0] || a >= t[n - 1] { continue }   // a recording that starts dim keeps its start
            // Into the dim stretch; a cut without enough shared pictures moves on, by 2 s at most.
            var cut = a
            var into = shift(hp, hValid, at: cut)
            while let s = into, !s.enough, cut + 1 <= min(b, a + 2) { cut += 1; into = shift(hp, hValid, at: cut) }
            guard let entering = into else { continue }
            for i in 0..<n where t[i] >= cut && t[i] < b {
                res.p[i] = hp[i] + entering.0; res.R[i] = hR[i]; res.valid[i] = hValid[i]; res.fromVision[i] = hVision[i]
            }
            joins += 1; seconds += b - cut
            // And out of it: the rest of the run with every picture, laid onto the path so far.
            if b >= t[n - 1] { break }
            guard let leaving = shift(ownP, ownValid, at: b) else { break }
            for i in 0..<n where t[i] >= b { res.p[i] = ownP[i] + leaving.0 }
            joins += 1
        }
        if joins == 0 { return nil }
        var out = base
        out.result = res
        out.plain = nil
        return (out, joins, seconds)
    }
}
