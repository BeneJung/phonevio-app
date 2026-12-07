//
//  Tuning.swift
//  PhoneVIO
//
//  The values of our own odometry that can be changed in the app, to try things out and see
//  what each part of the pipeline does. They never touch the standard result: a recording's
//  Experiments page computes one more run with them and shows all runs side by side. Every
//  value has one line on what it does (`summary`), the full text with what was measured
//  (`note`, shown on a tap), a word on what the measurements found (`finding`), the switch
//  it needs to do anything (`needs`), and, where a value is known to make results worse, a
//  warning that says so and by how much (docs/OWN_VIO.md has the measurements).
//
//  Left out on purpose: values that exist for checks only (a rolling shutter put into the
//  rays, dumps), numerical weights without a visible meaning, anything that would change
//  what is recorded, the values of the fit to the accelerometer (they are globals that the
//  odometry while recording shares), loop closing's own values (tuned together, fragile), and
//  three options tried on 1 Dec 2026 that turned out to do nothing (still moments, rejoining
//  the map after a loss, points stuck to a dark picture). Ranges are capped where the phone
//  would run out of time or memory.
//

import Foundation
import simd

struct TuningItem: Identifiable {
    enum Kind {
        case number(ClosedRange<Double>, step: Double, format: String)
        case toggle
    }
    let id: String          // also the key under which a changed value is kept
    var group: String
    var title: String
    let kind: Kind
    let standard: Double    // toggles: 0 or 1
    let note: String
    /// A warning for a value known to make results worse or slower, or nil.
    let warn: (Double) -> String?
    let apply: (inout RecordingPassConfig, Double) -> Void
    var summary = ""                          // one line under the title
    var finding = Tuning.Finding.untested     // what the measurements found
    var needs: String?                        // the id of the value that must be on for this one to act
    var labels: [String]?                     // a number that picks one of these words (0, 1, ...)

    var key: String { "Tuning." + id }

    /// Steps of 0.1 do not add up exactly: a value counts as the standard within a millionth.
    func isStandard(_ value: Double) -> Bool { abs(value - standard) < 1e-6 }

    func text(_ value: Double) -> String {
        switch kind {
        case .toggle: return value > 0 ? "on" : "off"
        case .number(_, _, let format):
            if let words = labels, let i = Int(exactly: value.rounded()), words.indices.contains(i) { return words[i] }
            return String(format: format, value)
        }
    }
}

enum Tuning {
    private static func number(_ id: String, _ group: String, _ title: String, _ range: ClosedRange<Double>, step: Double,
                               format: String = "%.0f", standard: Double, _ note: String,
                               warn: @escaping (Double) -> String? = { _ in nil },
                               _ apply: @escaping (inout RecordingPassConfig, Double) -> Void) -> TuningItem {
        TuningItem(id: id, group: group, title: title, kind: .number(range, step: step, format: format), standard: standard,
                   note: note, warn: warn, apply: apply)
    }

    private static func toggle(_ id: String, _ group: String, _ title: String, standard: Bool, _ note: String,
                               warn: @escaping (Double) -> String? = { _ in nil },
                               _ apply: @escaping (inout RecordingPassConfig, Bool) -> Void) -> TuningItem {
        TuningItem(id: id, group: group, title: title, kind: .toggle, standard: standard ? 1 : 0, note: note, warn: warn,
                   apply: { apply(&$0, $1 > 0) })
    }

    static let groups = ["Pictures", "Points", "Path", "Bundle adjustment", "Whole fit", "Lens", "Motion sensors"]

    /// What the measurements in docs/OWN_VIO.md found about a value, in a word for the list
    /// and a sentence for its page.
    enum Finding {
        case helps          // nearer to ARKit when switched on
        case standardBest   // the standard is where the measurements put it; other values were worse
        case level          // no clear effect within what two runs differ by
        case depends        // better on some recordings, worse on others
        case failed         // tested with a criterion fixed beforehand, and did not pass
        case compare        // there to compare with, not to improve anything
        case untested       // measured on too little to say

        var label: String {
            switch self {
            case .helps: return "helps"
            case .standardBest: return "standard is best"
            case .level: return "no clear effect"
            case .depends: return "depends"
            case .failed: return "failed its test"
            case .compare: return "to compare"
            case .untested: return "little tested"
            }
        }
        var words: String {
            switch self {
            case .helps: return "Measured: results are nearer to ARKit's path with it."
            case .standardBest: return "Measured: the standard value is the best one found; others were worse or no better."
            case .level: return "Measured: no clear effect, within what two runs of one setting differ by."
            case .depends: return "Measured: better on some recordings and worse on others."
            case .failed: return "Measured against a criterion fixed beforehand: it did not pass."
            case .compare: return "There to compare with. It is not meant to improve a result."
            case .untested: return "Measured on too few recordings to say."
            }
        }
    }

    /// One line per value, what was found, and what it depends on.
    private static let about: [String: (summary: String, finding: Finding, needs: String?)] = [
        "frameRate": ("Pictures per second the odometry looks at.", .depends, nil),
        "rows": ("Size of the picture in which points are followed.", .standardBest, nil),
        "lightRate": ("Every second picture if the recording is mostly dim.", .untested, nil),
        "joinRates": ("Dim stretches come from a second run at half the rate.", .standardBest, nil),
        "linear": ("Picture values turned back into amounts of light.", .level, nil),
        "scaledDecode": ("The video decoder makes the picture small, not the processor.", .untested, nil),
        "preroll": ("Starts with the map built before the record button.", .standardBest, nil),
        "perFrameIntrinsics": ("Follows the lens as it refocuses.", .standardBest, nil),
        "estimateDelay": ("Camera clock against motion sensors, from the recording.", .standardBest, nil),
        "dropRowOfLostFrame": ("Off: the pairing fault of before 2 Dec, to compare.", .compare, nil),
        "assumedDelay": ("Delay used while points are followed.", .compare, nil),
        "maxPoints": ("How many points are followed between pictures.", .standardBest, nil),
        "minDistance": ("No two points nearer than this.", .standardBest, nil),
        "window": ("Square of pixels looked for in the next picture.", .standardBest, nil),
        "levels": ("Smaller copies of the picture, for fast motion.", .standardBest, nil),
        "forwardBackward": ("A point must come back to where it started.", .standardBest, nil),
        "outlier": ("Drops points that move unlike the others.", .standardBest, nil),
        "geometricGate": ("Drops points off the plane of the camera's motion.", .level, nil),
        "quality": ("How strong a corner must be to become a point.", .level, nil),
        "trackerVImage": ("The tracker's picture work with Apple's Accelerate.", .depends, nil),
        "trackerGPU": ("Points followed on the GPU.", .untested, nil),
        "trackerGPUCheckOnProcessor": ("New corners checked on the processor, in the GPU's pyramid.", .untested, "trackerGPU"),
        "triParallaxDeg": ("Angle between two views before a point gets a place.", .standardBest, nil),
        "triUncertaintyPx": ("A point gets its place when its distance is sure enough.", .level, nil),
        "initParallaxDeg": ("Sideways motion needed for the first map.", .standardBest, nil),
        "reprojPx": ("How far off a point may be seen and still fit.", .standardBest, nil),
        "minPoseInliers": ("Points that must agree on a picture's position.", .standardBest, nil),
        "ransacIterations": ("Random tries per position.", .level, nil),
        "perCell": ("Votes per part of the picture.", .standardBest, nil),
        "seed": ("Another random draw of the same settings.", .compare, nil),
        "weighByLight": ("Dark pictures count as noisier.", .failed, nil),
        "gyroTrust": ("How far pictures may correct the gyro.", .standardBest, nil),
        "bundleAdjust": ("Checks the last key pictures together.", .standardBest, nil),
        "baWindow": ("How many key pictures are checked together.", .level, nil),
        "baEvaluations": ("More than 1: positions and points are moved to fit.", .standardBest, "bundleAdjust"),
        "kfParallaxDeg": ("Motion before a picture becomes a key picture.", .level, nil),
        "kfMaxGap": ("A key picture at least this often.", .standardBest, nil),
        "loopClosing": ("Pulls a walk back to the start together.", .helps, nil),
        "wholeFit": ("All pictures, points and motion sensors fitted once more.", .helps, nil),
        "wholeFitDepth": ("The LiDAR's distance to every point goes in.", .untested, "wholeFit"),
        "wholeFitArkit": ("Starts from ARKit's path; needs a recording made with ARKit. Not \(MethodNames.own)'s own result.", .compare, "wholeFit"),
        "frameWeight": ("Dim pictures or long tracks count less.", .failed, "wholeFit"),
        "trackEvery": ("Only every n-th sighting of a long track.", .failed, "wholeFit"),
        "estimateCamera": ("The fit finds readout time and lens distortion.", .failed, "wholeFit"),
        "distortionK1": ("Bends the picture back, more towards the edges.", .untested, nil),
        "distortionK2": ("The same, growing faster towards the edges.", .failed, "distortionK1"),
        "leverArmEstimate": ("Finds how far the motion sensor sits from the camera.", .depends, nil),
        "leverArmX": ("Motion sensor from the camera, to the right.", .helps, nil),
        "leverArmY": ("Motion sensor from the camera, downwards.", .helps, nil),
        "leverArmZ": ("Motion sensor from the camera, forwards.", .helps, nil),
        "mountingCalibration": ("How the camera sits in the phone, from the recording.", .untested, nil),
    ]

    /// The values in the order of the list: by group, a value after the switch it needs.
    static let items: [TuningItem] = {
        var all = declared.map { item -> TuningItem in
            var out = item
            if let known = about[item.id] {
                out.summary = known.summary; out.finding = known.finding; out.needs = known.needs
            }
            if item.id.hasPrefix("wholeFit") || out.needs == "wholeFit" {
                out.group = "Whole fit"
                if item.id == "wholeFitDepth" { out.title = "LiDAR distance to the points" }
                if item.id == "wholeFitArkit" { out.title = "Start from ARKit's path" }
                if out.title.hasPrefix("Whole fit: ") {
                    let rest = out.title.dropFirst("Whole fit: ".count)
                    out.title = rest.prefix(1).uppercased() + rest.dropFirst()
                }
            }
            return out
        }
        let order = Dictionary(uniqueKeysWithValues: groups.enumerated().map { ($1, $0) })
        all = all.enumerated().sorted { a, b in
            let ga = order[a.element.group] ?? 99, gb = order[b.element.group] ?? 99
            return ga != gb ? ga < gb : a.offset < b.offset
        }.map { $0.element }
        return all
    }()

    static func item(_ id: String) -> TuningItem? { items.first { $0.id == id } }

    /// What a value needs, in a few words: "Needs the whole fit."
    static func needsText(_ item: TuningItem) -> String? {
        switch item.needs {
        case "wholeFit": return "Needs the whole fit."
        case "bundleAdjust": return "Needs bundle adjustment."
        case "distortionK1": return "Needs a first term."
        case let other?: return "Needs \"\(Tuning.item(other)?.title ?? other)\"."
        case nil: return nil
        }
    }

    // The warnings give what was measured: the distance from ARKit's path against the
    // standard's, averaged over the seven phone recordings (code/eval/settings_search,
    // docs/OWN_VIO.md "A few settings to choose from"). Frame rate, triangulation angle,
    // distance between points and lens distortion are against the standard of 1 Dec 2026
    // (res2.json, five draws); the others against the one before (three draws), which the
    // texts say as "against an earlier standard". A difference under about a tenth is within
    // what two runs of one setting differ by.
    private static let declared: [TuningItem] = [
        // Pictures
        number("frameRate", "Pictures", "Frames per second", 15...30, step: 15, standard: 30,
               "How many pictures a second the odometry looks at. Half as many is faster, and a point moves twice as far between two pictures.",
               warn: { $0 < 30 ? "About the same on average. Better in dim light (a third nearer on one recording), up to 29 % worse on others, and three times worse on a wall with a regular pattern." : nil }) { $0.frameRate = $1 },
        number("rows", "Pictures", "Picture height", 240...480, step: 120, format: "%.0f rows", standard: 240,
               "The camera picture is made smaller before points are followed. Larger sees finer detail and takes longer.",
               warn: { $0 >= 480 ? "44 % farther off on average and up to 3.6 times on one recording, against an earlier standard: in dim light the map breaks up. 2.3 times the time."
                     : $0 > 240 ? "6 % farther off against an earlier standard, 1.5 times the time." : nil }) { $0.tracker.workingHeight = Int($1) },
        toggle("lightRate", "Pictures", "Frames per second by the light", standard: false,
               "Chooses the rate once for the whole recording: every second picture if more than a fifth of it is dim (brightness under 30 of 255), every picture otherwise. It then replaces the value above.",
               warn: { $0 > 0 ? "Right on all seven recordings it was formed on (23.5 to 16.5 cm on average); not yet tried on a recording it has not seen. On a regular pattern in dim light it would choose the rate that failed on one in bright light." : nil }) { _, _ in },   // set by `chooseRate`
        toggle("joinRates", "Pictures", "Two rates joined by the light", standard: true,
               "Computes the recording twice, with every picture and with every second one, and takes the second in the dim stretches (brightness under 30 for 4 s or more). The finished paths are joined by a shift, nothing is recomputed. If more than a fifth of the recording is dim, every second picture is used throughout. It gives way if one of the two rate settings above is changed.",
               warn: { $0 > 0 ? nil : "Off: one rate throughout. Joined was nearer to ARKit on the two recordings with a short dark stretch: 25.3 against 29.5 cm (five draws, 4 of 5 nearer) and 10.5 against 11.4 cm (3 of 5). Two recordings are not proof." }) { _, _ in },   // done by the pass runner, see `join`
        toggle("scaledDecode", "Pictures", "Small pictures from the decoder", standard: false,
               "The video decoder hands over each picture already at the size points are followed in (240 rows), instead of the full picture made smaller on the processor by averaging blocks of pixels. Less work for the processor; the decoder smooths differently, so the pixels and the result change. Its standard follows the switch of the same name in the settings.",
               warn: { $0 > 0 ? "Measured on the Mac only (see the settings' \"i\"); not yet on a phone." : nil }) { $0.scaledDecode = $1 },
        toggle("linear", "Pictures", "Brightness as light", standard: false,
               "Turns the stored picture values back into amounts of light before points are followed.",
               warn: { $0 > 0 ? "No difference at 240 rows (6.0 against 5.9 cm). With 480 rows it hurts in dim light: 2.3 times farther off together, one recording 63 times." : nil }) { $0.linear = $1 },
        toggle("preroll", "Pictures", "Use the pictures from before the recording", standard: true,
               "The app keeps what the camera saw while the map was built, before the record button. Off: the path starts blind at the first recorded picture.",
               warn: { $0 > 0 ? nil : "Without them the start of the path is missing until a new map is built." }) { $0.usePreroll = $1 },
        toggle("perFrameIntrinsics", "Pictures", "Focal length of every picture", standard: true,
               "The lens moves when it refocuses, and the focal length with it. Off: one value for the whole recording.",
               warn: { $0 > 0 ? nil : "Up to 1.7 times farther off on recordings where the lens moved (against an earlier standard)." }) { $0.perFrameIntrinsics = $1 },
        toggle("estimateDelay", "Pictures", "Measure the camera's delay", standard: true,
               "The camera's clock can differ from the motion sensors' by a few milliseconds. On: measured from the recording. Off: none is assumed.",
               warn: { $0 > 0 ? nil : "8 % farther off on average, one recording twice (against an earlier standard)." }) { $0.estimateDelay = $1 },

        // Points
        number("maxPoints", "Points", "Points followed", 100...600, step: 50, standard: 300,
               "How many points are followed from picture to picture. They are what the map is made of.",
               warn: { $0 >= 500 ? "600 points measured 19 % farther off against an earlier standard, and take 1.3 times as long." : $0 < 200 ? "With so few the map is lost more easily." : nil }) {
            $0.tracker.maxPoints = Int($1)
        },
        number("minDistance", "Points", "Distance between points", 4...12, step: 0.5, format: "%.1f px", standard: 7.5,
               "No two points nearer than this. Smaller crowds them onto the strongest texture; larger spreads them over the picture.",
               warn: { $0 <= 5 ? "5 px: 6 % farther off on average, one recording 1.4 times; it helps dim recordings and hurts a loop." : $0 >= 10 ? "10 px: 19 % farther off on average, one recording 1.7 times." : nil }) {
            $0.tracker.minDistance = Float($1)
        },
        number("window", "Points", "Patch size", 9...25, step: 2, format: "%.0f px", standard: 15,
               "The square of pixels around a point that is looked for in the next picture. Small patches slip; large ones blur across edges of depth.",
               warn: { $0 <= 11 || $0 >= 21 ? "11 and 21 px both measured about 15 % farther off, against an earlier standard." : nil }) { $0.tracker.window = Int($1) },
        number("levels", "Points", "Pyramid levels", 1...3, step: 1, standard: 1,
               "Follows points first in smaller copies of the picture, which catches faster motion. Here the gyro already predicts where a point goes.",
               warn: { $0 >= 3 ? "61 % farther off, against an earlier standard." : $0 >= 2 ? "19 % farther off, one recording 2.3 times (against an earlier standard)." : nil }) { $0.tracker.levels = Int($1) },
        number("forwardBackward", "Points", "There-and-back check", 0.2...1.5, step: 0.1, format: "%.1f px", standard: 0.5,
               "A point followed into the next picture is followed back again; it is kept if it returns within this distance of where it started.",
               warn: { $0 >= 1 ? "1 px: 9 % farther off, against an earlier standard." : nil }) { $0.tracker.forwardBackward = Float($1) },
        number("outlier", "Points", "Motion not explained by turning", 3...30, step: 1, format: "%.0f px", standard: 10,
               "The gyro says how the picture should move when the phone turns. A point that moves this much differently from the others is dropped.",
               warn: { $0 <= 5 ? "5 px: 9 % farther off, one recording 1.7 times (against an earlier standard)." : nil }) { $0.tracker.outlier = Float($1) },
        number("geometricGate", "Points", "Off the plane of motion", 0...3, step: 0.5, format: "%.1f px", standard: 0,
               "With the turn known from the gyro, two points give the direction the phone moved; every point must then lie on the plane that direction and its ray span. A point farther off than this is dropped (2-point RANSAC, as VINS, OpenVINS and Kimera do). 0: off.",
               // Measured on 4 Dec 2026 (code/eval/survey_candidates): 0.5, 1 and 2 px against off.
               warn: { $0 > 0 ? "Measured at 0.5, 1 and 2 px: no clear effect (live chain 4.23 to 4.55 cm against 4.36, full pass 23.0 to 23.9 against 23.3), not growing with the threshold." : nil }) {
            $0.tracker.geometricGate = Float($1)
        },
        number("quality", "Points", "Corner threshold", 0.002...0.05, step: 0.002, format: "%.3f", standard: 0.01,
               "How strong a corner must be, relative to the strongest in the picture, to become a point. Between 0.003 and 0.03 the differences measured were within chance.") {
            $0.tracker.quality = Float($1)
        },
        toggle("trackerVImage", "Points", "Tracker with vImage", standard: false,
               "The picture divided by its local brightness, its smaller copies and the strength of every corner are computed with Apple's Accelerate (vImage, vDSP) instead of plain loops. The same steps; the sums come out in another order, so the pixels differ in the last digits and the result a little. Its standard follows the switch of the same name in the settings.",
               warn: { $0 > 0 ? "Measured on the Mac only (see the settings' \"i\"): nearer to ARKit on 5 of 8 recordings, farther on 1 (8.2 to 8.9 cm). Not yet on a phone." : nil }) { $0.tracker.vImage = $1 },
        toggle("trackerGPU", "Points", "Points followed on the GPU", standard: false,
               "The picture's pyramid and the search for every point (Lucas-Kanade, there and back) run on the GPU, all points at once; the corners stay on the processor. The same steps; only the sums over a patch are added in another order, so a point can land a hundred-thousandth of a pixel elsewhere and the result differ a little. Without a GPU it runs on the processor, and the timing says so. Its standard follows the switch of the same name in the settings.",
               warn: { $0 > 0 ? "Measured on the Mac's GPU only (see the settings' \"i\"); not yet on a phone." : nil }) { $0.tracker.metal = $1 },
        toggle("trackerGPUCheckOnProcessor", "Points", "New corners checked on the processor", standard: false,
               "With the points followed on the GPU: new corners are followed into the picture before and back on the processor, in the GPU's own pyramid read back from it, instead of by a second trip to the GPU. The same steps; the processor adds its sums in another order than the GPU, so a corner can be kept or dropped otherwise and the result differ a little. Its standard follows the switch of the same name in the settings.",
               warn: { $0 > 0 ? "Measured on the Mac only (see the settings' \"i\"): 2 to 8 % faster; the same to the bit on 4 of 8 recordings, as near to ARKit on 1, nearer on 1, farther on 2. Not yet on a phone." : nil }) { $0.tracker.verifyOnProcessor = $1 },

        // Path
        number("triParallaxDeg", "Path", "Angle before a point gets a place", 0.25...8, step: 0.25, format: "%.2f deg", standard: 2,
               "A point is placed in 3D once it has been seen from two directions this far apart. Small: more points and fewer breaks in the map, with poorer distances. Large: good distances, few points, and the map breaks more often.",
               // Measured on 1 Dec 2026: ten values, seven phone recordings, five draws each
               // (code/eval/triangulation_sweep). 2 deg is the bottom of a U.
               warn: { $0 >= 5 ? "Can fail completely: at 6 and 8 deg the dark recording ended 149 m off, and the map breaks up three times as often."
                     : $0 > 3 ? "4 deg: 49 % farther off, the map breaks twice as often."
                     : $0 > 2.5 ? "3 deg: 26 % farther off, one recording twice."
                     : $0 < 0.5 ? "0.25 deg: 2.5 times farther off on average, a loop 11 times (12 to 135 cm)."
                     : $0 < 1 ? "0.5 deg: 76 % farther off, one recording 3.6 times."
                     : $0 < 1.5 ? "1 deg: 11 % farther off on average, one recording 40 %. Fewer breaks in the map, poorer distances."
                     : $0 != 2 ? "Between 1.5 and 2.5 deg the difference (6 to 8 %) is within what two runs differ by." : nil }) { $0.odometry.triParallaxDeg = $1 },
        number("triUncertaintyPx", "Path", "Place a point by its uncertainty", 0...6, step: 0.5, format: "%.1f px", standard: 0,
               "Instead of an angle: a point gets its place once three times the uncertainty of its position, with each ray known to this many pixels, is under 85 % of its distance (as OKVIS2 does). With two rays that is an angle of five times this; a third ray or unequal distances make the difference. 0: off, the angle decides.",
               // Measured on 4 Dec 2026 (code/eval/survey_candidates): 2.6 and 3.5 px (1.5 and 2 deg for two rays).
               warn: { $0 > 0 ? "Measured at 2.6 and 3.5 px: no clear effect (live chain 4.33 and 4.30 cm against 4.36, full pass 23.9 and 23.3 against 23.3)." : nil }) {
            $0.odometry.triUncertaintyPx = $1
        },
        number("initParallaxDeg", "Path", "Angle to start a map", 0.8...3, step: 0.1, format: "%.1f deg", standard: 1.5,
               "How far the camera must have moved sideways, as an angle to the points, before the first map is made.",
               warn: { $0 > 2 ? "3 deg: twice as far off on average, one recording 25 times (against an earlier standard)." : nil }) { $0.odometry.initParallaxDeg = $1 },
        number("reprojPx", "Path", "Fit of a point", 1...4, step: 0.5, format: "%.1f px", standard: 2,
               "How far from its expected place in the picture a point may be seen and still count as fitting.",
               warn: { $0 > 2.5 ? "3 px: 78 % farther off, one recording 3.6 times (against an earlier standard)." : nil }) { $0.odometry.reprojPx = $1 },
        number("minPoseInliers", "Path", "Fitting points for a position", 6...30, step: 2, standard: 12,
               "A picture's position is accepted if at least this many points fit it. Fewer keeps the map alive longer and lets worse positions in.",
               warn: { $0 >= 20 ? "20: 8 % farther off, one recording 1.9 times (against an earlier standard)." : nil }) { $0.odometry.minPoseInliers = Int($1) },
        number("ransacIterations", "Path", "Tries per position", 20...300, step: 20, standard: 40,
               "A position is found by trying it from a few points drawn at random, this many times, and keeping the one most points agree with. No clear effect was measured with 100.") {
            $0.odometry.ransacIterations = Int($1)
        },
        number("perCell", "Path", "Points counted per part of the picture", 0...5, step: 1, standard: 2,
               "When positions are compared, each part of the picture has at most this many votes, so one crowded region cannot outvote the rest. 0: every point counts.",
               warn: { $0 == 0 ? "Without the limit a wall with a regular pattern pulled the path 33 cm off instead of 10." : nil }) { $0.odometry.perCell = Int($1) },
        number("seed", "Path", "Random draw", 0...20, step: 1, standard: 0,
               "The odometry draws points at random, so two runs differ, by 1 to 4 cm on these recordings. Another number gives another run of the same settings: that difference is what every other change has to beat.") {
            $0.odometry.seed = UInt64($1)
        },
        toggle("weighByLight", "Path", "Pictures weighed by their light", standard: false,
               "A picture darker than a brightness of 60 counts as noisier, up to three times, when the camera's place is fitted to it; the gyro then carries more of the orientation there. Nothing is switched and the recording is computed once.",
               warn: { $0 > 0 ? "No gain when measured (five draws, distance from ARKit): the two recordings with a dark stretch 14.7 to 14.3 cm and 7.0 to 8.9 cm, the dim one 24.4 to 29.8 cm, the dark one 77.8 to 79.3 cm." : nil }) { $0.weighByLight = $1 },
        number("gyroTrust", "Path", "How far pictures may turn the gyro", 0.0025...0.04, step: 0.0025, format: "%.4f rad/s", standard: 0.0025,
               "The gyro says how the phone turned; the pictures may correct it by about this much per second. Smaller trusts the gyro more. The live view during recording uses 0.0100.",
               // Measured on 1 Dec 2026: 0.0025 to 0.04, eight recordings, five draws (code/eval/adaptive/gyro_prior.sh)
               warn: { $0 >= 0.01 ? "0.0100 (the earlier standard): 1.6 times farther off on the loop, twice on ae44866562, 1.7 times on the SE; a quarter nearer on the dark recording at every second picture."
                     : $0 > 0.0025 ? "Between the standard and 0.0100, which was worse on the long recordings." : nil }) {
            $0.odometry.biasSigma = $1
        },

        // Bundle adjustment
        toggle("bundleAdjust", "Bundle adjustment", "Bundle adjustment", standard: true,
               "Looks at the last few key pictures together and removes points that no longer fit all of them.",
               warn: { $0 > 0 ? nil : "Without it 5.3 cm against 4.8 cm." }) { $0.odometry.bundleAdjust = $1 },
        number("baWindow", "Bundle adjustment", "Key pictures looked at together", 4...16, step: 1, standard: 8,
               "How many key pictures the bundle adjustment covers. Between 5 and 16 no clear effect was measured.") { $0.odometry.window = Int($1) },
        number("baEvaluations", "Bundle adjustment", "Steps of the optimiser", 1...12, step: 1, standard: 1,
               "1: positions and points are not moved, only points that do not fit are removed. More: the optimiser moves them to fit better, as the textbook has it.",
               warn: { $0 > 1 ? "Here that is worse: 52 % farther off with 5 steps, 57 % with 12, one recording 2.9 times (against an earlier standard, and again on 1 Dec). Lens distortion was tested as the reason and is not." : nil }) {
            $0.odometry.baEvaluations = Int($1)
        },
        number("kfParallaxDeg", "Bundle adjustment", "Angle between key pictures", 1...5, step: 0.5, format: "%.1f deg", standard: 2,
               "A picture becomes a key picture when the camera has moved this far, as an angle to the points, since the last one. No clear effect between 1 and 4.") {
            $0.odometry.kfParallaxDeg = $1
        },
        number("kfMaxGap", "Bundle adjustment", "Pictures between key pictures at most", 5...60, step: 5, standard: 20,
               "A key picture is made after this many pictures even if the camera has hardly moved.",
               warn: { $0 >= 40 ? "40: 8 % farther off, one recording 1.7 times (against an earlier standard)." : nil }) { $0.odometry.kfMaxGap = Int($1) },
        toggle("loopClosing", "Bundle adjustment", "Loop closing", standard: true,
               "After the path is computed: recognises a place the camera comes back to and spreads the drift between the two visits over the path in between. On by default: on EuRoC against real ground truth, together with the whole fit, 8.5 and 3.9 cm instead of 26.6 and 17.0 cm (MH_01, V1_01, 5 runs each). Against ARKit neutral. Off gives plain odometry, which the distance between start and end judges.") {
            $0.loopClosing = $1
        },
        toggle("wholeFit", "Bundle adjustment", "One fit over the whole recording", standard: true,
               "After the path is computed: every picture's position, every point and the motion sensors are fitted together once more, starting from that path. On by default: on EuRoC against real ground truth, with loop closing, 8.5 and 3.9 cm instead of 26.6 and 17.0 cm (MH_01, V1_01, 5 runs each; ORB-SLAM3 7.1 and 3.5 cm). Against ARKit about level, farther in dim light on one recording (14 to 18 cm), where ARKit itself is not to be trusted. Takes up to a minute more on a long recording.",
               warn: { $0 > 0 ? nil : "Off: the path without the final fit, about three times farther from the ground truth on EuRoC." }) {
            $0.wholeFit = $1
        },
        toggle("wholeFitDepth", "Bundle adjustment", "LiDAR distance in the whole fit", standard: false,
               "With the fit over the whole recording on, and a recording made with ARKit and LiDAR depth (the term needs ARKit's confidence pictures; a recording made with the camera alone has depth without them): the LiDAR's distance to every tracked point goes into the fit. The result is then LiDAR-assisted, no longer from the camera and motion sensors alone.",
               warn: { $0 > 0 ? "Measured on one recording only, a nearly dark one: 27, 66 and 34 cm from ARKit in three runs against 98, 38 and 96 cm without. Does nothing without the whole fit or without depth pictures." : nil }) {
            $0.wholeFitDepth = $1
        },
        toggle("wholeFitArkit", "Bundle adjustment", "ARKit's path as the start of the whole fit", standard: false,
               "With the fit over the whole recording on, and a recording made with ARKit (one made with the camera alone has no ARKit path, and this then does nothing): the fit starts from ARKit's path and holds on to ARKit's motion from picture to picture, loosely. What comes out is ARKit's path refined by our points, not \(MethodNames.own)'s own result.",
               warn: { $0 > 0 ? "In good light the fit ends where it ends from \(MethodNames.own)'s own path (4.9, 7.0 and 9.0 cm from ARKit on three recordings, the same as without). Whether it is better than ARKit cannot be told by comparing with ARKit." : nil }) {
            $0.wholeFitArkit = $1
        },

        number("frameWeight", "Bundle adjustment", "Whole fit: weight by what a picture looks like", 0...3, step: 1, standard: 0,
               "With the fit over the whole recording on. 0: every picture counts the same. 1: dim pictures count less. 2: dim pictures and pictures with few points count less. 3: long tracks count less, whatever the picture.",
               warn: { $0 > 0 ? "None of the three passed its test (2 Dec): in dim light 17 cm from ARKit against 12 to 15 cm, no better than the same weights on random pictures; level in good light. Does nothing without the whole fit." : nil }) {
            $0.wholeFitConfig.frameWeight = Int($1)
        },
        number("trackEvery", "Bundle adjustment", "Whole fit: every n-th sighting of a long track", 0...6, step: 1, standard: 0,
               "With the fit over the whole recording on. A point followed through 10 or more fitted pictures goes in with every n-th sighting only, because its error stays with it from picture to picture. 0 or 1: all of them.",
               warn: { $0 > 1 ? "Failed its test (2 Dec): dim light 16 to 18 cm against 13 to 14 cm; two long walks in good light under 1 cm nearer to ARKit, half of which leaving out as many at random does too. Not faster. Does nothing without the whole fit." : nil }) {
            $0.wholeFitConfig.trackEvery = Int($1)
        },
        toggle("estimateCamera", "Bundle adjustment", "Whole fit: find readout time and lens distortion", standard: false,
               "With the fit over the whole recording on: how long the sensor takes to read a picture, and the first term of the lens distortion, become two more unknowns of the fit. The two numbers are shown with the result. Found on 3 Dec: 2.0 to 2.4 ms and 0.005 to 0.015 on the iPhone 17 Pro, 3.8 ms and 0.006 on the iPhone SE.",
               warn: { $0 > 0 ? "On the iPhone 17 Pro in good light 0.3 to 0.8 cm nearer to ARKit on three recordings (7.0 to 6.6, 9.4 to 9.1, 11.2 to 10.4 cm); on the iPhone SE 0.5 cm farther (5.0 to 5.5 cm), so it failed its test. Does nothing without the whole fit. Only this pass uses the two numbers; the preview and ORB-SLAM3 do not." : nil }) {
            $0.wholeFitConfig.estimateCamera = $1
        },
        toggle("dropRowOfLostFrame", "Pictures", "Leave out the row of the unreadable first picture", standard: true,
               "In recordings made before 3 Dec 2026 the video's first picture cannot be read. On: the line of positions and times that belongs to it is left out, so every picture gets its own. Off: every picture gets the line of the one before, as until 2 Dec; the measured camera delay then comes out one picture (17 ms) too long.",
               warn: { $0 > 0 ? nil : "Off is the fault of before 2 Dec, kept to compare. With the whole fit it changed good-light recordings by under 0.3 cm, because the delay took the error up." }) {
            $0.dropRowOfLostFrame = $1
        },
        number("assumedDelay", "Pictures", "Camera delay assumed", -10...20, step: 1, format: "%.0f ms", standard: 0,
               "How far the pictures are taken to be behind the motion sensors while points are followed, and for good where the recording cannot say. Measured since the fix of 2 Dec: -3 to +4 ms. Until then 15 ms was assumed.",
               warn: { $0 > 5 ? "Above what was measured on any recording. The path alone moves by about 2 cm for 1 ms of this value on one recording, with no order in it." : nil }) {
            $0.assumedDelay = $1 / 1000
        },

        // Lens
        number("distortionK1", "Lens", "Lens distortion, first term", -0.3...0.3, step: 0.002, format: "%.3f", standard: 0,
               "Bends the picture back as a lens bends it, more towards the edges. 0: the picture is taken as it is. The whole fit's misfit puts it at about 0.012 on the iPhone 17 Pro and 0.008 on the iPhone SE (2 Dec).",
               warn: { $0 == 0 ? nil : abs($0) > 0.03 ? "Far above what was measured (about 0.01). Values of 0.05 to 0.10 with a second term, fitted with ARKit's poses on 1 Dec, made three of four recordings worse."
                     : $0 < 0 ? "The wrong sign: at -0.012 the whole fit was 0.4 to 1.1 cm farther from ARKit on three recordings."
                     : "At 0.012 with the whole fit, iPhone 17 Pro in good light: 7.0 to 6.7, 9.4 to 8.6 and 11.2 to 10.8 cm from ARKit, where the wrong sign gave 7.4, 10.4 and 12.3. Measured on the recordings the value was read from. Only this pass uses it; the preview and ORB-SLAM3 do not." }) {
            $0.distortionK1 = Float($1)
        },
        number("distortionK2", "Lens", "Lens distortion, second term", -0.3...0.3, step: 0.01, format: "%.2f", standard: 0,
               "The same, growing faster towards the edges.") { $0.distortionK2 = Float($1) },

        // Motion sensors: the lever arm (5 Dec 2026, docs/OWN_VIO.md "The lever arm"). Measured
        // on EuRoC and TUM-VI against their ground truth (code/eval/ground_truth/README.md).
        toggle("leverArmEstimate", "Motion sensors", "Estimate where the motion sensor sits", standard: true,
               "The motion sensor is not at the camera: when the phone turns, it feels a push the camera does not, and the size of the path comes out wrong. On: the fit to the motion sensor finds the offset itself, and the whole fit uses it. Only when no offset is given below. On by default since 5 Dec 2026. Against real ground truth (5 runs each): EuRoC MH_01 8.5 to 6.3 cm, TUM-VI room1 7.3 to 4.3 cm, but EuRoC V1_01 3.9 to 4.6 cm; a known offset (below) gives 6.0, 3.6 and 4.3. On phones not yet steady: three recordings of one iPhone 17 Pro gave 3.7, 3.3 and 8.4 cm.",
               warn: { $0 > 0 ? nil : "Off, and no offset given: the offset is left out, as until 5 Dec 2026. Against real ground truth 8.5 instead of 6.3 cm (EuRoC MH_01) and 7.3 instead of 4.3 cm (TUM-VI room1); 3.9 instead of 4.6 cm on EuRoC V1_01." }) {
            $0.estimateLeverArm = $1
        },
        number("leverArmX", "Motion sensors", "Offset to the right", -15...15, step: 0.1, format: "%.1f cm", standard: 0,
               "Where the motion sensor sits from the camera's centre, in cm, to the right in the picture (camera axes). Give all three when they are known from a calibration (Kalibr, a phone's drawings); all 0: not given, and the offset is estimated (switch above) or left out. Given, the motion sensor's readings are moved to the camera's centre before anything uses them.") {
            $0.leverArm.x = $1 / 100
        },
        number("leverArmY", "Motion sensors", "Offset downwards", -15...15, step: 0.1, format: "%.1f cm", standard: 0,
               "The same, downwards in the picture.") { $0.leverArm.y = $1 / 100 },
        number("leverArmZ", "Motion sensors", "Offset forwards", -15...15, step: 0.1, format: "%.1f cm", standard: 0,
               "The same, forwards, in the direction the camera looks.") { $0.leverArm.z = $1 / 100 },
        // The camera-to-IMU rotation from the recording (5 Dec 2026; OurVIO/MountingCalibration.swift, which
        // has the reasons). Off by default.
        {
            var item = number("mountingCalibration", "Motion sensors", "How the camera sits in the phone", 0...2, step: 1, standard: 0,
                   "How the camera is turned against the motion sensor is taken from the known build of the iPhone. This finds it from the recording instead, as the camera delay and the offset of the motion sensor are found: the gyro's turn over half a second against the turn the pictures show over the same half second, once with the gyro barely trusted, so that the pictures alone decide. \"measure (log only)\": the result keeps the iPhone's mounting, and the estimate goes into the log and summary.json (its angle to the iPhone's, and why it is or is not trusted). \"apply when trusted\": the estimate replaces the iPhone's mounting when its checks pass: at least 30 s of motion, turns about two axes, both halves of the recording within 1 degree, little left over. A hand-held phone mostly turns about one axis, and then the turn about it cannot be seen, so on most phone recordings it is not trusted and nothing changes. Measured (5 Dec 2026): on EuRoC, whose true mounting is known, 0.26 and 0.42 degrees off; a mounting turned by 3 degrees on purpose found to 0.13 degrees, and one turned by 90 degrees found; on six iPhone recordings 0.6 to 3.8 degrees from the iPhone's, none trusted. Costs one more run of the odometry, about a second. Experiments start from the setting \"Camera turn from the recording\".",
                   warn: { $0 < 2 ? nil : "Changes the result only where the estimate is trusted. On EuRoC with the true mounting known (0 degrees off), applying the 0.26 degrees found moved the path from 3.3 to 3.7 cm from ground truth (one draw)." }) {
                $0.mountingCalibration = MountingCalibration(rawValue: Int($1.rounded())) ?? .off
            }
            item.labels = ["off", "measure (log only)", "apply when trusted"]
            return item
        }(),
    ]

    /// Sets of values to start from: each shows one thing about the pipeline.
    struct Preset {
        let name: String
        let note: String
        let values: [String: Double]
        var needsDepth = false     // a recording made with ARKit and LiDAR depth (depth with confidence pictures)
        var needsArkit = false     // a recording made with ARKit, which has ARKit's path
    }

    static let presets: [Preset] = [
        Preset(name: "Another draw", note: "The standard with another random draw: how much two runs differ by chance.", values: ["seed": 1]),
        Preset(name: "By the light", note: "The rate chosen from how dim the recording is: the one way of following the conditions that held up.", values: ["lightRate": 1]),
        Preset(name: "One rate", note: "Every picture throughout, without the second run that is joined in for dim stretches.", values: ["joinRates": 0]),
        Preset(name: "Dim light", note: "Every second picture: nearer to ARKit in dim rooms, risky on regular patterns.", values: ["frameRate": 15]),
        Preset(name: "Textbook bundle adjustment", note: "The optimiser runs to the end, as in the books. Here it is worse.", values: ["baEvaluations": 12]),
        Preset(name: "No bundle adjustment", note: "Positions one by one, nothing looked at together.", values: ["bundleAdjust": 0]),
        Preset(name: "Fine pictures", note: "480 rows: finer detail, 2.3 times the time, and the map breaks up in dim light.", values: ["rows": 480]),
        Preset(name: "Few points", note: "100 points instead of 300: fast, and the map hangs by a thread.", values: ["maxPoints": 100]),
        Preset(name: "Eager points", note: "A point gets its place after half a degree: many points, poor distances.", values: ["triParallaxDeg": 0.5]),
        Preset(name: "Patient points", note: "A point gets its place only after 4 degrees: good distances, and the map breaks twice as often.", values: ["triParallaxDeg": 4]),
        Preset(name: "Closed loop", note: "With loop closing: a walk back to the start is pulled together.", values: ["loopClosing": 1]),
        Preset(name: "Whole fit", note: "One fit over the whole recording after the path: better in dim light and on long walks.", values: ["wholeFit": 1]),
        Preset(name: "Whole fit, closed loop", note: "The whole fit, and a place seen again ties the two visits together: nearer to ARKit on walks that come back (9.1 to 6.8 cm, 11.1 to 8.0 cm), farther in dim light (14 to 18 cm).", values: ["wholeFit": 1, "loopClosing": 1]),
        Preset(name: "Whole fit with LiDAR", note: "The whole fit with the LiDAR's distance to every tracked point. Needs a recording made with ARKit and LiDAR depth: the term needs ARKit's confidence pictures, which a recording made with the camera alone does not have.", values: ["wholeFit": 1, "wholeFitDepth": 1], needsDepth: true),
        Preset(name: "Whole fit, lens of the 17 Pro", note: "The whole fit with the lens distortion its misfit points to on the iPhone 17 Pro (0.012).", values: ["wholeFit": 1, "distortionK1": 0.012]),
        Preset(name: "Whole fit finds the camera", note: "The whole fit with readout time and lens distortion as two more unknowns; the numbers are shown with the result.", values: ["wholeFit": 1, "estimateCamera": 1]),
        Preset(name: "As before 2 Dec", note: "Every picture with the line of the one before and 15 ms assumed: the fault found on 2 Dec, to compare.", values: ["dropRowOfLostFrame": 0, "assumedDelay": 15]),
        Preset(name: "ARKit refined", note: "The whole fit started from ARKit's path. Needs a recording made with ARKit. Not \(MethodNames.own)'s own result.", values: ["wholeFit": 1, "wholeFitArkit": 1], needsArkit: true),
    ]

    static func use(_ preset: Preset) {
        reset()
        for item in items { if let value = preset.values[item.id] { UserDefaults.standard.set(value, forKey: item.key) } }
    }

    /// What the standard result runs with. For eight values that is not a constant: loop
    /// closing, the joined rates, the small pictures from the decoder, the tracker's three
    /// faster ways and the camera turn from the recording have their switch in the settings, and
    /// the delay assumed is the one kept for this phone.
    static func standard(_ item: TuningItem) -> Double {
        switch item.id {
        case "loopClosing": return ResultSettings.ownLoopClosing ? 1 : 0
        case "joinRates": return ResultSettings.joinRates ? 1 : 0
        case "scaledDecode": return ResultSettings.ownScaledDecode ? 1 : 0
        case "trackerVImage": return ResultSettings.ownTrackerVImage ? 1 : 0
        case "trackerGPU": return ResultSettings.ownTrackerGPU ? 1 : 0
        case "trackerGPUCheckOnProcessor": return ResultSettings.ownTrackerGPUCheckOnProcessor ? 1 : 0
        case "mountingCalibration": return ResultSettings.ownMountingCalibration ? Double(MountingCalibration.apply.rawValue) : 0
        case "assumedDelay": return (1000 * ResultSettings.cameraDelay).rounded()
        default: return item.standard
        }
    }

    static func isStandard(_ item: TuningItem, _ value: Double) -> Bool { abs(value - standard(item)) < 1e-6 }

    static func value(_ item: TuningItem) -> Double {
        UserDefaults.standard.object(forKey: item.key) == nil ? standard(item) : UserDefaults.standard.double(forKey: item.key)
    }

    /// Those set to something other than the standard.
    static var changed: [TuningItem] { items.filter { !isStandard($0, value($0)) } }

    /// Whether the value a value needs is on; true for one that needs nothing.
    static func isActive(_ item: TuningItem) -> Bool {
        guard let id = item.needs, let parent = Tuning.item(id) else { return true }
        return value(parent) != 0
    }

    /// The preset whose values are exactly what is changed now.
    static var activePreset: Preset? {
        let now = record
        return now.isEmpty ? nil : presets.first { $0.values.count == now.count && $0.values.allSatisfy { key, value in now[key].map { abs($0 - value) < 1e-6 } ?? false } }
    }

    static func reset(_ item: TuningItem) { UserDefaults.standard.removeObject(forKey: item.key) }

    static func reset() {
        for item in items { UserDefaults.standard.removeObject(forKey: item.key) }
    }

    /// The changed values in words, as "Points followed 450".
    static var changedText: [String] { changed.map { $0.title + " " + $0.text(value($0)) } }

    /// The changed values for summary.json: the name in the code, and the value.
    static var record: [String: Double] {
        Dictionary(uniqueKeysWithValues: changed.map { ($0.id, value($0)) })
    }

    /// The share of a recording's pictures under a brightness of 30, from what the app logged
    /// while recording (guidance.csv, the tracker's mean brightness of each picture it looked
    /// at); nil if the recording has no such log.
    static func dimShare(_ directory: URL) -> Double? {
        dimShare(readNumberTable(directory.appendingPathComponent("guidance.csv")))
    }
    /// The same of guidance.csv as read so far (while recording, `DuringRecordingTracker`).
    static func dimShare(_ table: [String: [Double]]) -> Double? { RateJoin.dimShare(table) }

    /// "Frames per second by the light", if it is switched on: sets the rate of a pass from
    /// the recording's dim share (OurVIO/RateJoin.swift, `RateJoin.chooseRate`) and returns what it did in
    /// words; nil if it is off.
    static func chooseRate(for directory: URL, in config: inout RecordingPassConfig) -> String? {
        guard let item = items.first(where: { $0.id == "lightRate" }), value(item) > 0 else { return nil }
        return RateJoin.chooseRate(dimShare: dimShare(directory), in: &config)
    }

    /// Puts the changed values into the settings of a pass.
    static func apply(to config: inout RecordingPassConfig) {
        for item in changed { item.apply(&config, value(item)) }
    }
}

// MARK: - Two rates joined by the light

// Two complete runs of one recording, every picture and every second one, joined by the light:
// the dim stretches come from the half-rate run (OurVIO/RateJoin.swift, which has the reasons).
// Here: whether it is switched on, and the files it reads.
extension Tuning {
    static var joinsRates: Bool {
        guard let item = items.first(where: { $0.id == "joinRates" }), value(item) > 0 else { return false }
        return !changed.contains { $0.id == "frameRate" || $0.id == "lightRate" }
    }

    /// The dim stretches of a recording, on the clock of its pictures: brightness (guidance.csv,
    /// averaged over 1 s) under 30 for at least 4 s.
    static func dimStretches(_ directory: URL) -> [ClosedRange<Double>] {
        dimStretches(readNumberTable(directory.appendingPathComponent("guidance.csv")))
    }
    /// The same of guidance.csv as read so far (while recording, `DuringRecordingTracker`).
    static func dimStretches(_ table: [String: [Double]]) -> [ClosedRange<Double>] { RateJoin.dimStretches(table) }

    /// The run with every picture, with the stretches `dim` taken from the half-rate run
    /// (OurVIO/RateJoin.swift, `RateJoin.join`). Returns nil if no stretch could be taken over; `joins` counts the cuts.
    static func join(_ base: RecordingPassResult, half: RecordingPassResult, dim: [ClosedRange<Double>]) -> (out: RecordingPassResult, joins: Int, seconds: Double)? {
        RateJoin.join(base, half: half, dim: dim)
    }
}
