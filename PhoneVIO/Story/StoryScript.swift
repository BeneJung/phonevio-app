//
//  StoryScript.swift
//  PhoneVIO
//
//  The nine chapters of "Inside Our VIO" (titles and details) and their small steps (titles and words),
//  in the order `finishRecordingPass` (OurVIO/RecordingPass.swift) runs the steps. Every number
//  is formatted here from the method's own settings, read fresh (`RecordingPassConfig()` and the
//  structs it holds), so the page cannot fall behind the code. The few numbers that are not a
//  setting are typed once below, each with the place they come from.
//

import Foundation

struct StoryChapter: Identifiable {
    let id: Int                    // 0 ..< 9
    let title: String
    let details: String
    let settings: [(name: String, value: String)]
    let source: String             // the method's files the chapter shows
    let start: Double              // s from the film's start
    let duration: Double
    let still: Double              // s from the chapter's start: its first step's still

    var end: Double { start + duration }
}

/// One small step of the film: a title and one or two sentences, and the stretch of its
/// chapter's beats it plays.
struct StoryStep: Identifiable {
    let id: Int                    // film order
    let chapter: Int
    let number: Int                // 1 ... ofChapter
    let ofChapter: Int
    let title: String
    let text: String               // with StoryWords markup
    let from: Double, to: Double   // s into the chapter's beats
    let start: Double              // s from the film's start
    let duration: Double
    let still: Double              // s into the step
    var note: String? = nil        // loop closing off in Settings

    var end: Double { start + duration }
    var plain: String { StoryWords.plain(text) }
}

/// Numbers that are not a setting of the method, typed once.
enum StoryTyped {
    /// `estimateCameraDelay(... pairSpan: Double = 0.066)`, OurVIO/CameraDelay.swift: a default argument, not a setting.
    static let pairSpan = 0.066
    /// "a system over the frames (9 unknowns each) and the bias (6)", OurVIO/WholeFit.swift, header.
    static let unknownsPerPicture = 9, unknownsBias = 6
    /// `again.rounds = 2` in `finishRecordingPass`, OurVIO/RecordingPass.swift: the second fit with the places seen again.
    static let secondFitRounds = 2
    /// `fitPiecewise(... core: Double = 60, margin: Double = 15 ...)`, OurVIO/Pipeline.swift: default arguments.
    static let pieceCore = 60.0, pieceMargin = 15.0
    /// `runRecordingPassByTheLight`, Guidance/RecordingReader.swift (share > 0.2: every second picture)
    /// and `RateJoin.dimShare`, OurVIO/RateJoin.swift (brightness under 30).
    static let dimBrightness = 30, dimShare = 0.2
    // Measured, chapter 8 (code/docs/OWN_VIO.md):
    /// "Compute during the recording" (4 Dec 2026): longest test recording, result after the stop.
    static let resultAfterStop = 4.7, resultAfterStopBefore = 19.9
    /// "Faster again, all identical" (4 Dec 2026): the tracker on all cores, per picture.
    static let trackerMilliseconds = 3.0
    /// "Faster again, all identical" (4 Dec 2026): the check of two flat rays, iterative against closed form.
    static let flatCheckBefore = "5.9 µs", flatCheckAfter = "3 ns", flatCheckPairs = "3 million"
    /// "Faster again, all identical" (4 Dec 2026): memory of the live odometry after ten minutes.
    static let memoryBefore = 330, memoryAfter = 53
}

/// Formats a number as it reads best: 7.5, 15, 0.5.
func storyNumber(_ x: Double, digits: Int = 2) -> String {
    var s = String(format: "%.\(digits)f", x)
    if s.contains(".") {
        while s.hasSuffix("0") { s.removeLast() }
        if s.hasSuffix(".") { s.removeLast() }
    }
    return s
}

enum StoryScript {
    // MARK: Two clocks: the film's steps, and the beats the stage is drawn at
    //
    // The stage is drawn as a function of "beat time": the nine chapters' animations, as they
    // were made, one after the other (`beats`). The film is a list of small steps; each plays one
    // stretch of its chapter's beats (`from` to `to`, seconds into the chapter) over its own
    // `duration`, so the steps of a chapter join without a jump. A step with `from == to` holds
    // the chapter still while its own detail plays (StoryScenes+Steps.swift).

    /// The chapters' beats: start and length (s of beat time).
    static let beats: [(start: Double, duration: Double)] = [
        (0, 8), (8, 14), (22, 10), (32, 16), (48, 12), (60, 12), (72, 12), (84, 10), (94, 8),
    ]

    /// The chapter whose beats hold beat time `b` (the last one from its start on, also past the end).
    static func beatChapter(at b: Double) -> Int {
        var index = 0
        for (i, c) in beats.enumerated() where b >= c.start { index = i }
        return index
    }

    /// The steps' timing, in film order: chapter, the stretch of its beats, seconds on screen and
    /// the still (s into the step: the one picture that stands for it).
    static let stepTiming: [(c: Int, from: Double, to: Double, duration: Double, still: Double)] = [
        // 1 What the phone records
        (0, 0, 3.4, 6, 5.6), (0, 3.4, 8, 6, 4.5),
        // 2 Following points
        (1, 0, 2, 6, 5.4), (1, 2, 2, 6, 5.0), (1, 2, 4.5, 6, 5.6), (1, 4.5, 4.79, 5, 4.6),
        (1, 4.79, 5.125, 5, 3.4), (1, 5.125, 5.333, 5, 4.6), (1, 5.333, 9.5, 5, 3.2), (1, 9.5, 12.5, 6, 4.2), (1, 12.5, 14, 5, 1.6),
        // 3 One clock
        (2, 0, 4, 6, 5.2), (2, 4, 7.6, 6, 5.6), (2, 7.6, 10, 5, 4.2),
        // 4 A path without a scale
        (3, 0, 3, 6, 5.2), (3, 3, 4.5, 5, 4.4), (3, 4.5, 6.4, 6, 4.6), (3, 6.4, 7.8, 5, 3.8), (3, 7.8, 9.6, 6, 4.2),
        (3, 9.6, 11.8, 5, 4.0), (3, 11.8, 13.2, 5, 3.6), (3, 13.2, 14.5, 5, 3.6), (3, 14.5, 16, 7, 5.6),
        // 5 Metres and gravity
        (4, 0, 1.2, 5, 4.0), (4, 1.2, 2.5, 6, 4.6), (4, 2.5, 5.3, 6, 4.0), (4, 5.3, 7.3, 5, 4.2), (4, 7.3, 10, 6, 5.0),
        (4, 10, 12, 6, 2.6),
        // 6 One fit over everything
        (5, 0, 2, 6, 4.6), (5, 2, 4, 5, 4.0), (5, 4, 6, 5, 4.0), (5, 6, 8, 5, 4.0), (5, 8, 12, 6, 3.0),
        // 7 Seen this place before
        (6, 0, 2, 5, 4.2), (6, 2, 3.4, 6, 4.8), (6, 3.4, 5.2, 6, 4.8), (6, 5.2, 7, 5, 4.0), (6, 7, 12, 7, 5.8),
        // 8 Fast enough for a phone
        (7, 0, 2.5, 6, 5.2), (7, 2.5, 5, 6, 5.0), (7, 5, 7.5, 6, 5.0), (7, 7.5, 10, 6, 5.0),
        // 9 The result
        (8, 0, 8, 8, 6.0),
    ]

    /// Each step's start on the film (s).
    static let stepStarts: [Double] = {
        var t = 0.0
        return stepTiming.map { s in defer { t += s.duration }; return t }
    }()

    /// The film's length, s.
    static let length: Double = stepTiming.reduce(0) { $0 + $1.duration }

    /// The step at film time t (the last one from its start on, also past the end).
    static func step(at t: Double) -> Int {
        var index = 0
        for (i, s) in stepStarts.enumerated() where t >= s { index = i }
        return index
    }

    /// The chapter at film time t.
    static func chapter(at t: Double) -> Int { stepTiming[step(at: t)].c }

    /// A chapter's span on the film and its first step.
    static func chapterSpan(_ c: Int) -> (start: Double, duration: Double, first: Int, count: Int) {
        let ids = stepTiming.indices.filter { stepTiming[$0].c == c }
        let first = ids.first!, last = ids.last!
        return (stepStarts[first], stepStarts[last] + stepTiming[last].duration - stepStarts[first], first, ids.count)
    }

    /// Where film time t is: its step, the seconds into it, and the beat time the stage is drawn at.
    static func place(at t: Double) -> (step: Int, local: Double, beat: Double) {
        let s = step(at: t), st = stepTiming[s]
        let local = min(st.duration, max(0, t - stepStarts[s]))
        let tau = st.from + (st.to - st.from) * local / st.duration
        return (s, local, beats[st.c].start + tau)
    }

    /// The nine chapters, with the numbers of the given settings (the app's defaults unless a test
    /// changes one). `pathLength` and `points` are the made-up walk's, once it is built.
    static func chapters(pass: RecordingPassConfig = RecordingPassConfig(), live: LiveOdometryConfig = LiveOdometryConfig(),
                         pieceSeconds: Double = DuringRecordingTracker.pieceSeconds,
                         pathLength: Double? = nil, points: Int? = nil, loopClosingOn: Bool = true) -> [StoryChapter] {
        let tr = pass.tracker, od = pass.odometry, al = pass.align, wf = pass.wholeFitConfig, lp = pass.loop
        let n = { (x: Double) in storyNumber(x) }
        let ms = { (x: Double) in storyNumber(1000 * x) }
        let rounds = wf.rounds
        let loosen = (0..<rounds).map { $0 < wf.loosen.count ? n(wf.loosen[$0]) : "1" }.joined(separator: ", ")
        let spans = al.spans.map { n($0) + " s" }
        let spansText = spans.count == 2 ? "\(spans[0]) and \(spans[1])" : spans.joined(separator: ", ")
        let bits = Brief.pairs.count
        let own = OurVIOName.own

        func make(_ i: Int, _ title: String, _ details: String,
                  _ settings: [(String, String)], _ source: String) -> StoryChapter {
            let span = chapterSpan(i)
            return StoryChapter(id: i, title: title, details: details,
                                settings: settings.map { (name: $0.0, value: $0.1) }, source: source,
                                start: span.start, duration: span.duration, still: stepTiming[span.first].still)
        }

        let list: [StoryChapter] = [
            make(0, "What the phone records",
                 "\(own) uses the video and the motion sensors, nothing else: no depth sensor, no calibration. A faster video is thinned to \(n(pass.frameRate)) pictures a second, each picked by its time, and each picture keeps its own focal length, because the lens moves as it focuses. What the camera sees before the record button is pressed is kept too: the map and the scale start there, the path with the recording.",
                 [("Pictures a second", n(pass.frameRate)), ("Before the record button", pass.usePreroll ? "used for the map and the scale" : "not used")],
                 "RecordingReader.swift, TrackingLane.swift"),
            make(1, "Following points",
                 "Each picture is made smaller, to \(tr.workingHeight) rows, and divided by its local mean, so that a change of exposure or a flickering lamp does not look like motion. A point's search starts where the gyro puts it, plus the motion the gyro did not explain for that point in the last picture; one level, at most \(tr.iterations) steps. A point is kept only if it can be followed back to where it came from, and only if its motion is like the others'. New corners are found on the original picture where there is room, strongest first, and taken only if they can be followed into the previous picture and back; a window with too little texture is dropped.",
                 [("Rows", "\(tr.workingHeight)"), ("Points at most", "\(tr.maxPoints)"), ("Between two points", "\(n(Double(tr.minDistance))) px"),
                  ("Window", "\(tr.window) px"), ("Steps at most", "\(tr.iterations)"), ("There and back", "\(n(Double(tr.forwardBackward))) px"),
                  ("Away from the common motion", "\(n(Double(tr.outlier))) px"), ("Local mean over", "\(2 * tr.gainRadius + 1) px")],
                 "LiveTracker.swift"),
            make(2, "One clock for camera and sensors",
                 "Between two pictures about \(ms(StoryTyped.pairSpan)) ms apart the picture moves mostly because the camera turned. The turn that explains the tracked points best gives the camera's turn rate; the gyro measures the same on its own clock. The delay is the shift that makes the two agree, with the gyro's constant bias taken out. It is used only if it can be trusted (both halves of the recording agree); otherwise the delay last measured on this phone.",
                 [("Search", "±\(ms(pass.delaySearch)) ms"), ("Pairs of pictures", "\(ms(StoryTyped.pairSpan)) ms apart"), ("Estimated", pass.estimateDelay ? "from every recording" : "no")],
                 "CameraDelay.swift"),
            make(3, "A path without a scale",
                 "With the turning known, a point $!X$ seen from $!p$ along the direction $!d$ satisfies\n\n$!d × (!X − !p) = !0$\n\nwhich is linear in $!X$ and $!p$. The map starts when \(od.initMinTracks) points open \(n(od.initParallaxDeg))° between two pictures; that first step is one unit. A position is tried from 2 map points \(od.ransacIterations) times and then fitted to all that agree within \(n(od.reprojPx)) px (at \(n(pass.referenceRows)) rows), at most \(od.perCell) per part of the picture \(n(od.cellSize)) focal lengths wide. The pictures correct the gyro's orientation a little, which also follows its bias (\(n(100 * od.biasGain)) % of each correction). After the stop the gyro is trusted \(n(live.odometry.biasSigma / od.biasSigma)) times more than in the live preview. A third ray from the picture half way is added to a new point when there is one. If the map is lost, a new one starts at the speed the old one ended with. While recording, the same tracker and odometry run live and the scale is fitted every \(n(live.alignEvery)) s over the last \(n(live.alignWindow)) s.",
                 [("Start", "\(od.initMinTracks) points, \(n(od.initParallaxDeg))°"), ("Position", "\(od.minPoseInliers) points within \(n(od.reprojPx)) px"),
                  ("New point", "\(n(od.triParallaxDeg))°"), ("Keyframe", "\(od.kfMaxGap) pictures, \(n(100 * od.kfMinShared)) % shared or \(n(od.kfParallaxDeg))°"),
                  ("Keyframes checked", "\(od.window)"), ("Gyro bias prior, after the stop / live", "\(storyNumber(od.biasSigma, digits: 4)) / \(storyNumber(live.odometry.biasSigma, digits: 4)) rad/s")],
                 "Odometry.swift"),
            make(4, "Metres and gravity",
                 "Over three pictures,\n\n$s !p − !W + !B !b − ½ !g t^2$\n\nhas no second difference: the scale $s$ times the path $!p$, less what the accelerometer integrates to ($!W$, with its bias $!b$ through $!B$), less gravity $!g$. That is linear in scale, gravity and bias, with no velocities. Scale and gravity may change slowly along the path, because the odometry drifts in both. The accelerometer does not sit at the lens, so where it is is estimated as well. A long recording is fitted in pieces of \(n(StoryTyped.pieceCore)) s with \(n(StoryTyped.pieceMargin)) s on either side; where the odometry had no map, the accelerometer carries the position.",
                 [("Stencils", spansText), ("Scale", "every \(n(al.scaleNode)) s"), ("Gravity", "every \(n(al.gravityNode)) s"),
                  ("Lever arm", pass.estimateLeverArm ? "estimated, used up to \(n(100 * pass.leverArmLimit)) cm" : "not estimated")],
                 "InertialAlign.swift, Pipeline.swift"),
            make(5, "One fit over everything",
                 "Each picture used has \(StoryTyped.unknownsPerPicture) unknowns (turn, position, velocity), and the two sensor biases \(StoryTyped.unknownsBias) more. Neighbouring pictures are tied by the motion sensors between them, every point by where it is seen. The start is rough, so the sensors are trusted loosely first. After each round the tracks are chosen again with the new poses. The points are eliminated first, which leaves a band matrix with a border for the biases: that is what makes the fit possible on a phone. The pictures in between take their neighbours' change. Misfits beyond \(n(wf.huber)) sigmas count less.",
                 [("Pictures", "every \(ordinal(pass.wholeFitEvery))"), ("Rounds", "\(rounds)"), ("Sensors looser per round", loosen),
                  ("A point seen", "to \(n(wf.pixelSigma)) px"), ("Track at least", "\(wf.minLength) pictures"), ("Unknowns", "\(StoryTyped.unknownsPerPicture) per picture, \(StoryTyped.unknownsBias) for the biases")],
                 "WholeFit.swift"),
            make(6, "Seen this place before",
                 "Every \(n(lp.every)) s a picture is described: \(lp.corners) corners, each by \(bits) brightness comparisons around it. A later picture is compared with earlier ones the path says were taken nearby, at least \(n(lp.minGap)) s before and at most \(n(lp.maxAngleDeg))° apart in direction. The earlier picture's points are looked for among the later one's corners, near where the path expects them: at most \(lp.maxHamming) of \(bits) comparisons may differ, and the best match must be clearly better than the second (\(n(lp.ratio))). With \(lp.minMatches) matches, of which \(lp.minInliers) agree on one position, those points go into a second fit as seen once more on the second visit. That corrects position and direction. They count \(n(wf.loopWeight)) times as exact as other observations, because the many others claim more than they know.",
                 [("Described", "every \(n(lp.every)) s, \(lp.corners) corners"), ("Visits apart", "at least \(n(lp.minGap)) s"),
                  ("Matches", "\(lp.minMatches), \(lp.minInliers) agreeing"), ("Bits differing", "at most \(lp.maxHamming) of \(bits)"),
                  ("Second fit", "\(StoryTyped.secondFitRounds) rounds"), ("Loop closing", pass.loopClosing && loopClosingOn ? "on" : "off")],
                 "LoopClosing.swift, WholeFit.swift"),
            make(7, "Fast enough for a phone",
                 "The video is tracked while recording, in pieces of \(n(pieceSeconds)) s, at low priority, and it pauses when the phone gets hot, so the recording never waits for it; at the end it is checked against the finished files and used only if identical. Points are followed on all cores. Two nearly flat rays are checked in one line of arithmetic instead of a loop. Only the band of the fit's matrix is ever stored. The live odometry gives up what a picture saw after \(n(od.keepSeconds)) s (\(StoryTyped.memoryBefore) to \(StoryTyped.memoryAfter) MB after ten minutes). Each of these steps was proven to leave the path byte-identical.",
                 [("Video pieces", "\(n(pieceSeconds)) s"),
                  ("Result after the stop", "\(n(StoryTyped.resultAfterStop)) s instead of \(n(StoryTyped.resultAfterStopBefore)) s"),
                  ("Tracker", "about \(n(StoryTyped.trackerMilliseconds)) ms per picture"),
                  ("Flat rays", "\(StoryTyped.flatCheckBefore) to \(StoryTyped.flatCheckAfter)")],
                 "DuringRecording.swift, LiveTracker.swift, Odometry.swift, WholeFit.swift"),
            make(8, "The result",
                 "A dim recording (more than \(n(100 * StoryTyped.dimShare)) % of its pictures under a brightness of \(StoryTyped.dimBrightness)) is run at every second picture; dim stretches of one that is otherwise bright are taken from a second run at every second picture and joined to the first. This film shows a made-up walk. Drift is drawn larger than life.",
                 [("Path", pathLength.map { String(format: "%.1f m", $0) } ?? "–"), ("Points with a place", points.map { "\($0)" } ?? "–")],
                 "RecordingPass.swift, Results.swift"),
        ]
        return list
    }

    static func ordinal(_ k: Int) -> String {
        switch k {
        case 1: return "1st"
        case 2: return "2nd"
        case 3: return "3rd"
        default: return "\(k)th"
        }
    }

    // MARK: The steps' words

    /// The steps, with their words. Markup (StoryWords): `**term**`, `{figure}`, `[g:gyro]`,
    /// `[a:accelerometer]`, `[p:path]`, `[r:dropped]`, `$formula$`. Every number comes from the
    /// method's settings, from `StoryTyped`, or from the made-up walk once it is built
    /// (`baseline`, `pathLength`, `points`, `delay`).
    static func steps(pass: RecordingPassConfig = RecordingPassConfig(), pieceSeconds: Double = DuringRecordingTracker.pieceSeconds,
                      baseline: Double? = nil, pathLength: Double? = nil, points: Int? = nil, delay: Double? = nil,
                      loopClosingOn: Bool = true) -> [StoryStep] {
        let tr = pass.tracker, od = pass.odometry, al = pass.align, wf = pass.wholeFitConfig, lp = pass.loop
        let n = { (x: Double) in storyNumber(x) }
        let ms = { (x: Double) in storyNumber(1000 * x) }
        let bits = Brief.pairs.count
        let own = OurVIOName.own
        let share = lp.minShare == 0.5 ? "at least half" : "at least \(n(100 * lp.minShare)) %"
        let spans = al.spans.map { "{\(n($0)) s}" }
        let spansText = spans.count == 2 ? "\(spans[0]) or \(spans[1])" : spans.joined(separator: ", ")
        let loosen = (0..<wf.rounds).map { $0 < wf.loosen.count ? wf.loosen[$0] : 1 }
        let looser: String = {
            let firsts = loosen.prefix { $0 > 1 }.map(n)
            guard let a = firsts.first else { return "trusted fully from the start" }
            let rest = firsts.dropFirst().map { "then \($0) times" }
            return (["first trusted {\(a) times} less"] + rest + ["then fully"]).joined(separator: ", ")
        }()

        let words: [(String, String)] = [
            // 1 What the phone records
            ("Pictures",
             "While you walk, the camera films the room. \(own) uses {\(n(pass.frameRate)) pictures a second}, each with the time it was taken."),
            ("Motion sensors",
             "At the same time the [g:gyroscope] measures how the phone turns and the [a:accelerometer] how it is pushed, many times between two pictures."),
            // 2 Following points
            ("A small, even picture",
             "Each picture is shrunk to {\(tr.workingHeight) rows} and divided by its own local brightness, so a lamp or a shadow does not look like motion."),
            ("Corners",
             "Good points are **corners**: move a small patch there and it changes in every direction. On a flat wall or along an edge, it would slide unnoticed."),
            ("Spread over the picture",
             "Up to {\(tr.maxPoints) points} are taken, strongest corners first, none closer than {\(n(Double(tr.minDistance))) px} to another, so they cover the whole picture."),
            ("The gyro predicts",
             "Between two pictures the [g:gyroscope] says how the camera turned. So each point's new place is predicted before the picture is even searched."),
            ("The last few pixels",
             "From there, a {\(tr.window) px} window is slid until it matches the new picture best, in at most {\(tr.iterations) small steps}."),
            ("There and back",
             "Each point is then followed back into the old picture. It is kept only if it lands within {\(n(Double(tr.forwardBackward))) px} of where it started."),
            ("Picture after picture",
             "The same three moves run for every picture: predict with the [g:gyroscope], slide the window, check there and back."),
            ("Dropped",
             "A point that moves more than {\(n(Double(tr.outlier))) px} away from the common motion is [r:dropped]. So is one that cannot be followed back."),
            ("New points",
             "Where points were lost, new corners are found. Each is taken only if it can be followed into the previous picture and back."),
            // 3 One clock
            ("Turning, seen twice",
             "Points in pictures {\(ms(StoryTyped.pairSpan)) ms} apart show how fast the camera turned. The [g:gyroscope] measures the same turning on its own clock."),
            ("Sliding the clocks",
             "The camera's curve is laid over the gyro's, shifted by up to {±\(ms(pass.delaySearch)) ms}, until both agree best. A constant gap is the gyro's bias and is taken out."),
            ("One clock",
             "The best shift is the delay $d$\(delay.map { ", here {\(ms($0)) ms}" } ?? ""): $t_{imu} = t_{frame} + d$. It is used only if both halves of the recording agree on it."),
            // 4 A path without a scale
            ("Turning first",
             "At first the phone mostly turns, and the [g:gyroscope] alone gives that. The map waits until half of the points are seen at least {\(n(od.initParallaxDeg))°} apart."),
            ("Rays",
             "Each point is seen along a ray from the camera. Two rays of the same point, from two places, cross where the point is."),
            ("A first map",
             "With {\(od.initMinTracks) points} followed, their rays are crossed into a first map: $!d × (!X − !p) = !0$. The step between the two cameras is set to **1 unit**."),
            ("Where is the camera?",
             "The gyro gives the turn, so 2 map points fix where the camera is. Of \(od.ransacIterations) such tries, the best wins if at least {\(od.minPoseInliers) points} agree with it."),
            ("New points, spread out",
             "Points seen from views at least {\(n(od.triParallaxDeg))°} apart join the map. Placing a camera, at most \(od.perCell) points per part of the picture count, so one busy corner cannot decide."),
            ("Keyframes",
             "A picture becomes a **keyframe** after {\(od.kfMaxGap) pictures}, or sooner: when under {\(n(100 * od.kfMinShared)) %} of the last keyframe's points are still seen, or they are seen \(n(od.kfParallaxDeg))° apart."),
            ("Checked again",
             "Every map point is checked in the last {\(od.window) keyframes}. One that misses them by more than \(n(2 * od.reprojPx)) px is [r:dropped]."),
            ("The gyro's bias",
             "The pictures correct the [g:gyro]'s turn a little, and {\(n(100 * od.biasGain)) %} of each correction goes into its **bias**, so it learns its own small error."),
            ("No scale yet",
             "A room twice as big, filmed from twice as far, gives the same pictures. So the path has the right shape, but its size is unknown: **1 unit = ? m**."),
            // 5 Metres and gravity
            ("The accelerometer",
             "The [a:accelerometer] feels every push of the walk in real units, metres per second squared, with gravity always in it."),
            ("Three pictures",
             "Over three pictures \(spansText) apart the path bends. Times the unknown scale, that bend must equal what the [a:accelerometer] felt, minus gravity."),
            ("The scale",
             "All such triples of the walk together fix the scale\(baseline.map { String(format: ": here {1 unit = %.2f m}", $0) } ?? " in metres")."),
            ("Gravity",
             "What is left over in the [a:accelerometer] is gravity. Now the map stands upright, in metres."),
            ("Slow changes",
             "The path's units drift slowly, so the scale gets a new value every {\(n(al.scaleNode)) s} and gravity every {\(n(al.gravityNode)) s}."),
            ("Lever arm",
             "The [a:accelerometer] sits a few centimetres from the lens and swings when the phone turns. This **lever arm** is estimated and used up to {\(n(100 * pass.leverArmLimit)) cm}."),
            // 6 One fit over everything
            ("What is compared",
             "For every picture and point, the fit compares where the point should appear with where it was seen. The gap is the **reprojection error**."),
            ("Everything at once",
             "Every {\(ordinal(pass.wholeFitEvery)) picture}'s turn, position and speed, every point and the sensors' biases are adjusted together, in {\(wf.rounds) rounds}."),
            ("Sensors, step by step",
             "The start is rough, so the motion sensors are \(looser). The pictures pull the path into shape first."),
            ("Bad matches",
             "A point that misses by more than {\(n(wf.huber)) times} its expected error counts less, so a few [r:wrong] matches cannot bend the path."),
            ("Solving it",
             "The points are solved out first. What is left, {\(StoryTyped.unknownsPerPicture) unknowns} per picture tied only to their neighbours, is a thin band a phone can solve."),
            // 7 Seen this place before
            ("Describing a picture",
             "Every {\(n(lp.every)) s} a picture is described by \(lp.corners) corners, each written as {\(bits) yes-or-no} brightness comparisons."),
            ("Recognising a place",
             "A picture is compared with those at least {\(n(lp.minGap)) s} older. Two corners match when at most {\(lp.maxHamming)} of their \(bits) comparisons differ."),
            ("Checking the match",
             "The two visits count as one place if at least {\(lp.minMatches) corners} match and \(lp.minInliers) of them, \(share), agree on one camera move."),
            ("The drift shows",
             "The same place now sits in two spots of the map. That gap is the [r:drift] collected since the first visit."),
            ("Closing the loop",
             "The points found again join the whole fit as seen from both visits, and it runs again, {\(StoryTyped.secondFitRounds) rounds}. The [p:path] closes, and most of the drift is gone."),
            // 8 Fast enough for a phone
            ("Tracking while you record",
             "Points are followed during the recording, in pieces of \(n(pieceSeconds)) s. The same result is ready {\(n(StoryTyped.resultAfterStop)) s} after the stop instead of \(n(StoryTyped.resultAfterStopBefore)) s."),
            ("All cores at once",
             "A picture's points are shared out over all the phone's cores: about {\(n(StoryTyped.trackerMilliseconds)) ms} per picture. The same result, digit for digit."),
            ("A check without a loop",
             "Whether two rays are too flat is one line of arithmetic instead of a loop: {\(StoryTyped.flatCheckAfter)} instead of \(StoryTyped.flatCheckBefore). The same result in \(StoryTyped.flatCheckPairs) pairs."),
            ("Only the band",
             "The fit's matrix is stored only along its band, because everything outside it is zero. The same result, with far less to keep."),
            // 9 The result
            ("The result",
             "The camera's [p:path] in metres\(pathLength.map { String(format: ", [p:{%.1f m}]", $0) } ?? ""), and a map of \(points.map { "{\($0)} points" } ?? "the points"), computed on the phone from one video and its motion sensors."),
        ]
        precondition(words.count == stepTiming.count, "one title and text per step")
        let off = !(pass.loopClosing && loopClosingOn)
        var steps: [StoryStep] = []
        for (i, st) in stepTiming.enumerated() {
            let span = chapterSpan(st.c)
            // Loop closing off: the steps that only run with it say so (not the drift, which is there anyway).
            let note = off && st.c == 6 && i - span.first != 3 ? "Off in Settings right now" : nil
            steps.append(StoryStep(id: i, chapter: st.c, number: i - span.first + 1, ofChapter: span.count,
                                   title: words[i].0, text: words[i].1, from: st.from, to: st.to,
                                   start: stepStarts[i], duration: st.duration, still: st.still, note: note))
        }
        return steps
    }
}
