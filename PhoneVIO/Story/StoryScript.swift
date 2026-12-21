//
//  StoryScript.swift
//  PhoneVIO
//
//  The nine chapters of "How Our VIO works": their titles, sentences, number chips and details,
//  in the order `finishRecordingPass` (OurVIO/RecordingPass.swift) runs the steps. Every number
//  is formatted here from the method's own settings, read fresh (`RecordingPassConfig()` and the
//  structs it holds), so the page cannot fall behind the code. The few numbers that are not a
//  setting are typed once below, each with the place they come from.
//

import Foundation

struct StoryChapter: Identifiable {
    let id: Int                    // 0 ..< 9
    let title: String
    let sentence: String
    let chips: [String]            // at most four
    let details: String
    let settings: [(name: String, value: String)]
    let source: String             // the method's files the chapter shows
    let start: Double              // s from the film's start
    let duration: Double
    let still: Double              // s from the chapter's start: the one picture that stands for it
    var extra: String? = nil       // a line the card adds (loop closing off in Settings)

    var end: Double { start + duration }
}

/// Numbers that are not a setting of the method, typed once.
enum StoryTyped {
    /// `estimateCameraDelay(... pairSpan: Double = 0.066)`, OurVIO/CameraDelay.swift: a default argument, not a setting.
    static let pairSpan = 0.066
    /// "a system over the frames (9 unknowns each) and the bias (6)", OurVIO/WholeFit.swift, header.
    static let unknownsPerPicture = 9, unknownsBias = 6
    /// `again.rounds = 2` in `finishRecordingPass`, OurVIO/RecordingPass.swift: the second fit with the loop ties.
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
    /// The film's length, s.
    static var length: Double { chapters().last!.end }

    /// Chapter starts and lengths (s).
    static let timing: [(start: Double, duration: Double)] = [
        (0, 8), (8, 14), (22, 10), (32, 16), (48, 12), (60, 12), (72, 12), (84, 10), (94, 8),
    ]

    /// The chapter at film time t (the last one from its start on, also past the end).
    static func chapter(at t: Double) -> Int {
        var index = 0
        for (i, c) in timing.enumerated() where t >= c.start { index = i }
        return index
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

        func make(_ i: Int, _ title: String, _ sentence: String, _ chips: [String], _ details: String,
                  _ settings: [(String, String)], _ source: String, still: Double) -> StoryChapter {
            StoryChapter(id: i, title: title, sentence: sentence, chips: chips, details: details,
                         settings: settings.map { (name: $0.0, value: $0.1) }, source: source,
                         start: timing[i].start, duration: timing[i].duration, still: still)
        }

        var list: [StoryChapter] = [
            make(0, "What the phone records",
                 "While you walk, the phone stores the camera's pictures and what its gyroscope and accelerometer feel.",
                 ["\(n(pass.frameRate)) pictures a second", "gyroscope", "accelerometer"],
                 "\(own) uses the video and the motion sensors, nothing else: no depth sensor, no calibration. A faster video is thinned to \(n(pass.frameRate)) pictures a second, each picked by its time, and each picture keeps its own focal length, because the lens moves as it focuses. What the camera sees before the record button is pressed is kept too: the map and the scale start there, the path with the recording.",
                 [("Pictures a second", n(pass.frameRate)), ("Before the record button", pass.usePreroll ? "used for the map and the scale" : "not used")],
                 "RecordingReader.swift, TrackingLane.swift", still: 6.0),
            make(1, "Following points",
                 "The gyro says where each point should be after the camera turned. A small window then only has to find the last few pixels.",
                 ["\(tr.workingHeight) rows", "up to \(tr.maxPoints) points", "\(tr.window) px window", "\(n(Double(tr.forwardBackward))) px there and back"],
                 "Each picture is made smaller, to \(tr.workingHeight) rows, and divided by its local mean, so that a change of exposure or a flickering lamp does not look like motion. A point's search starts where the gyro puts it, plus the motion the gyro did not explain for that point in the last picture; one level, at most \(tr.iterations) steps. A point is kept only if it can be followed back to where it came from, and only if its motion is like the others'. New corners are found on the original picture where there is room, strongest first, and taken only if they can be followed into the previous picture and back; a window with too little texture is dropped.",
                 [("Rows", "\(tr.workingHeight)"), ("Points at most", "\(tr.maxPoints)"), ("Between two points", "\(n(Double(tr.minDistance))) px"),
                  ("Window", "\(tr.window) px"), ("Steps at most", "\(tr.iterations)"), ("There and back", "\(n(Double(tr.forwardBackward))) px"),
                  ("Away from the common motion", "\(n(Double(tr.outlier))) px"), ("Local mean over", "\(2 * tr.gainRadius + 1) px")],
                 "LiveTracker.swift", still: 7.35),  // the plan had 7.0: the start of a step, before the gyro's ghost shows
            make(2, "One clock for camera and sensors",
                 "Pictures and sensors carry different clocks. The camera's turning, seen in the points, is laid over the gyro's until both agree.",
                 ["search ±\(ms(pass.delaySearch)) ms", "pairs \(ms(StoryTyped.pairSpan)) ms apart", "sensor time = picture time + delay"],
                 "Between two pictures about \(ms(StoryTyped.pairSpan)) ms apart the picture moves mostly because the camera turned. The turn that explains the tracked points best gives the camera's turn rate; the gyro measures the same on its own clock. The delay is the shift that makes the two agree, with the gyro's constant bias taken out. It is used only if it can be trusted (both halves of the recording agree); otherwise the delay last measured on this phone.",
                 [("Search", "±\(ms(pass.delaySearch)) ms"), ("Pairs of pictures", "\(ms(StoryTyped.pairSpan)) ms apart"), ("Estimated", pass.estimateDelay ? "from every recording" : "no")],
                 "CameraDelay.swift", still: 8.5),
            make(3, "A path without a scale",
                 "The gyro gives the turning. What is left is simple geometry: rays to known points fix where the camera stands, and two rays fix a new point.",
                 ["start at \(n(od.initParallaxDeg))°", "\(od.minPoseInliers) points must agree", "new point at \(n(od.triParallaxDeg))°", "\(od.window) keyframes checked"],
                 "With the turning known, a point $!X$ seen from $!p$ along the direction $!d$ satisfies\n\n$!d × (!X − !p) = !0$\n\nwhich is linear in $!X$ and $!p$. The map starts when \(od.initMinTracks) points open \(n(od.initParallaxDeg))° between two pictures; that first step is one unit. A position is tried from 2 map points \(od.ransacIterations) times and then fitted to all that agree within \(n(od.reprojPx)) px (at \(n(pass.referenceRows)) rows), at most \(od.perCell) per part of the picture \(n(od.cellSize)) focal lengths wide. The pictures correct the gyro's orientation a little, which also follows its bias (\(n(100 * od.biasGain)) % of each correction). After the stop the gyro is trusted \(n(live.odometry.biasSigma / od.biasSigma)) times more than in the live preview. A third ray from the picture half way is added to a new point when there is one. If the map is lost, a new one starts at the speed the old one ended with. While recording, the same tracker and odometry run live and the scale is fitted every \(n(live.alignEvery)) s over the last \(n(live.alignWindow)) s.",
                 [("Start", "\(od.initMinTracks) points, \(n(od.initParallaxDeg))°"), ("Position", "\(od.minPoseInliers) points within \(n(od.reprojPx)) px"),
                  ("New point", "\(n(od.triParallaxDeg))°"), ("Keyframe", "\(od.kfMaxGap) pictures, \(n(100 * od.kfMinShared)) % shared or \(n(od.kfParallaxDeg))°"),
                  ("Keyframes checked", "\(od.window)"), ("Gyro bias prior, after the stop / live", "\(storyNumber(od.biasSigma, digits: 4)) / \(storyNumber(live.odometry.biasSigma, digits: 4)) rad/s")],
                 "Odometry.swift", still: 12.0),
            make(4, "Metres and gravity",
                 "The accelerometer feels every change of speed in real units. Matching it to the path's bends gives the scale, and what is left over is gravity.",
                 ["stencils \(spansText)", "scale every \(n(al.scaleNode)) s", "gravity every \(n(al.gravityNode)) s", "lever arm up to \(n(100 * pass.leverArmLimit)) cm"],
                 "Over three pictures,\n\n$s !p − !W + !B !b − ½ !g t^2$\n\nhas no second difference: the scale $s$ times the path $!p$, less what the accelerometer integrates to ($!W$, with its bias $!b$ through $!B$), less gravity $!g$. That is linear in scale, gravity and bias, with no velocities. Scale and gravity may change slowly along the path, because the odometry drifts in both. The accelerometer does not sit at the lens, so where it is is estimated as well. A long recording is fitted in pieces of \(n(StoryTyped.pieceCore)) s with \(n(StoryTyped.pieceMargin)) s on either side; where the odometry had no map, the accelerometer carries the position.",
                 [("Stencils", spansText), ("Scale", "every \(n(al.scaleNode)) s"), ("Gravity", "every \(n(al.gravityNode)) s"),
                  ("Lever arm", pass.estimateLeverArm ? "estimated, used up to \(n(100 * pass.leverArmLimit)) cm" : "not estimated")],
                 "InertialAlign.swift, Pipeline.swift", still: 7.0),
            make(5, "One fit over everything",
                 "In one large fit everything is adjusted together: every pose, every point and the sensors' biases, until pictures and motion sensors agree as well as they can.",
                 ["every \(ordinal(pass.wholeFitEvery)) picture", "\(rounds) rounds", "\(n(wf.pixelSigma)) px", "sensors \(loosen) × looser"],
                 "Each picture used has \(StoryTyped.unknownsPerPicture) unknowns (turn, position, velocity), and the two sensor biases \(StoryTyped.unknownsBias) more. Neighbouring pictures are tied by the motion sensors between them, every point by where it is seen. The start is rough, so the sensors are trusted loosely first. After each round the tracks are chosen again with the new poses. The points are eliminated first, which leaves a band matrix with a border for the biases: that is what makes the fit possible on a phone. The pictures in between take their neighbours' change. Misfits beyond \(n(wf.huber)) sigmas count less.",
                 [("Pictures", "every \(ordinal(pass.wholeFitEvery))"), ("Rounds", "\(rounds)"), ("Sensors looser per round", loosen),
                  ("A point seen", "to \(n(wf.pixelSigma)) px"), ("Track at least", "\(wf.minLength) pictures"), ("Unknowns", "\(StoryTyped.unknownsPerPicture) per picture, \(StoryTyped.unknownsBias) for the biases")],
                 "WholeFit.swift", still: 9.0),
            make(6, "Seen this place before",
                 "When the camera returns to a place, the pictures show how far the path has drifted since. A tie between the two visits takes that drift out.",
                 ["a picture every \(n(lp.every)) s", "\(lp.corners) corners", "visits \(n(lp.minGap)) s apart", "\(lp.minMatches) matches"],
                 "Every \(n(lp.every)) s a picture is described: \(lp.corners) corners, each by \(bits) brightness comparisons around it. A later picture is compared with earlier ones the path says were taken nearby, at least \(n(lp.minGap)) s before and at most \(n(lp.maxAngleDeg))° apart in direction. The earlier picture's points are looked for among the later one's corners, near where the path expects them: at most \(lp.maxHamming) of \(bits) comparisons may differ, and the best match must be clearly better than the second (\(n(lp.ratio))). With \(lp.minMatches) matches, of which \(lp.minInliers) agree on one position, the two visits are tied: only positions. The tie is held to \(n(1000 * wf.loopSigma)) mm, far tighter than the pictures locate it, because the many observations claim more than they know.",
                 [("Described", "every \(n(lp.every)) s, \(lp.corners) corners"), ("Visits apart", "at least \(n(lp.minGap)) s"),
                  ("Matches", "\(lp.minMatches), \(lp.minInliers) agreeing"), ("Bits differing", "at most \(lp.maxHamming) of \(bits)"),
                  ("Second fit", "\(StoryTyped.secondFitRounds) rounds"), ("Loop closing", pass.loopClosing && loopClosingOn ? "on" : "off")],
                 "LoopClosing.swift, WholeFit.swift", still: 9.5),
            make(7, "Fast enough for a phone",
                 "Four shortcuts make the computation fast enough for a phone, and none of them changes a single digit of the path.",
                 ["tracking while recording", "all cores", "a check without iterations", "banded matrix"],
                 "The video is tracked while recording, in pieces of \(n(pieceSeconds)) s, at low priority, and it pauses when the phone gets hot, so the recording never waits for it; at the end it is checked against the finished files and used only if identical. Points are followed on all cores. Two nearly flat rays are checked in one line of arithmetic instead of a loop. Only the band of the fit's matrix is ever stored. The live odometry gives up what a picture saw after \(n(od.keepSeconds)) s (\(StoryTyped.memoryBefore) to \(StoryTyped.memoryAfter) MB after ten minutes). Each of these steps was proven to leave the path byte-identical.",
                 [("Video pieces", "\(n(pieceSeconds)) s"),
                  ("Result after the stop", "\(n(StoryTyped.resultAfterStop)) s instead of \(n(StoryTyped.resultAfterStopBefore)) s"),
                  ("Tracker", "about \(n(StoryTyped.trackerMilliseconds)) ms per picture"),
                  ("Flat rays", "\(StoryTyped.flatCheckBefore) to \(StoryTyped.flatCheckAfter)")],
                 "DuringRecording.swift, LiveTracker.swift, Odometry.swift, WholeFit.swift", still: 6.0),
            make(8, "The result",
                 "The camera's path in metres and a map of the points it followed, computed on the phone from one video and its motion sensors.",
                 [pathLength.map { String(format: "%.1f m of path", $0) } ?? "path in metres", points.map { "\($0) points" } ?? "map of points"],
                 "A dim recording (more than \(n(100 * StoryTyped.dimShare)) % of its pictures under a brightness of \(StoryTyped.dimBrightness)) is run at every second picture; dim stretches of one that is otherwise bright are taken from a second run at every second picture and joined to the first. This film shows a made-up walk. Drift is drawn larger than life.",
                 [("Path", pathLength.map { String(format: "%.1f m", $0) } ?? "–"), ("Points with a place", points.map { "\($0)" } ?? "–")],
                 "RecordingPass.swift, Results.swift", still: 6.0),
        ]
        if !(pass.loopClosing && loopClosingOn) { list[6].extra = "Off in Settings right now" }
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
}
