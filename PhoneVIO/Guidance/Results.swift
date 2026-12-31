//
//  Results.swift
//  PhoneVIO
//
//  The result of a recording: Our VIO's pass over the stored video, run once after the
//  recording (OurVIO/RecordingPass.swift), and ARKit's own path to compare it with. How a
//  result is stored in the recording's folder (phone_vio/), read back, and put in words for
//  the recording's page (Views/SessionDetail.swift).
//

import UIKit
import simd

/// Which path a result is: ours, or ARKit's as recorded (Apple's, here only to compare with).
enum ResultEngine: Int, CaseIterable {
    case own = 0
    case arkit = 2

    var title: String { self == .own ? MethodNames.own : "ARKit" }
}

/// The result's one setting, and what the phone remembers about itself.
enum ResultSettings {
    /// Loop closing for Our VIO (OurVIO/LoopClosing.swift): on unless switched off.
    static let ownLoopClosingKey = "OwnLoopClosing"
    static var ownLoopClosing: Bool { UserDefaults.standard.object(forKey: ownLoopClosingKey) as? Bool ?? true }

    /// The camera delay last measured on this phone [s]: the next pass searches around it, and
    /// the live odometry starts from it. 0 until one was measured. (A new key since 2 Dec 2026:
    /// the old one held the video's lost first frame.)
    static let cameraDelayKey = "CameraDelaySeconds2"
    static var cameraDelay: Double {
        let stored = UserDefaults.standard.double(forKey: cameraDelayKey)
        return abs(stored) < 0.03 ? stored : 0
    }
    static func remember(cameraDelay: Double) {
        if abs(cameraDelay) < 0.03 { UserDefaults.standard.set(cameraDelay, forKey: cameraDelayKey) }
    }
}

/// What the phone worked out from one recording, as the page shows it.
struct MapSummary {
    var shot: LiveMapSnapshot
    var duration = 0.0
    var pathLength = 0.0
    var points = 0
    var byVision = 0.0          // share of the frames located against the map; -1: not known
    var maps = 0
    var metric = false
    var preview = true          // the live result from the recording screen, not the pass
    var reference = false       // ARKit's own path, not a result of ours
    var saved = false
    var stored = false          // read from the recording's folder, computed earlier
    var delay: Double?          // s between camera and IMU clock, where measured from the recording
    var seconds = 0.0           // time the computation took
    var loopClosing: Bool?
    var loops: Int?             // places recognised
    var plainEnd: Double?       // m between start and end before loop closing
    var dark = 0.0              // share of the frames too dark to see by
    var arkit: ArkitComparison? // how far the path is from ARKit's
    var breaks: [Double] = []   // s, how long each break between two maps was

    /// Metres between the first and the last position.
    var startToEnd: Double? {
        guard metric, let first = shot.path.first, shot.path.count >= 2 else { return nil }
        return Double(simd_distance(first, shot.position))
    }

    /// One group of facts about a result, as the page shows it under "Details".
    struct Section: Identifiable {
        let title: String
        var rows: [DetailRow]
        var id: String { title }
    }

    var sections: [Section] {
        var path: [DetailRow] = [], camera: [DetailRow] = [], against: [DetailRow] = []
        let who = reference ? "ARKit, while recording" : preview ? "\(MethodNames.own), while recording (preview)" : MethodNames.own
        path.append(DetailRow(label: "Computed by", value: who, note: reference ? "Apple's own odometry. Not our work: it is here to compare with." : nil))
        if metric {
            path.append(DetailRow(label: "Path", value: String(format: "%.2f m in %.0f s", pathLength, duration)))
            if let gap = startToEnd, pathLength > 0 {
                let closed = loopClosing ?? false
                let note = reference ? "ARKit corrects its path at known places."
                    : closed && loops == 0 ? "No loop found: this is the drift."
                    : closed ? "Found loops are already corrected."
                    : "The drift, if you walked back to the start."
                path.append(DetailRow(label: "Start to end distance", value: String(format: "%.2f m", gap), note: note))
                if let plain = plainEnd, closed {
                    path.append(DetailRow(label: "Without loop closing", value: String(format: "%.2f m (%.1f %%)", plain, 100 * plain / pathLength)))
                }
            }
        } else {
            path.append(DetailRow(label: "Path", value: String(format: "%.0f s, without a scale", duration),
                                  note: "The motion was too short or too even for the accelerometer to fix the size. Nothing here is in metres."))
        }
        if !reference {
            path.append(DetailRow(label: "Map points", value: points.formatted()))
            if byVision >= 0 { path.append(DetailRow(label: "Visually tracked", value: String(format: "%.0f %% of frames", 100 * byVision),
                                                   note: "Located from the image; the rest bridged by the IMU.")) }
            if !preview {
                let lost = max(maps - 1, 0)
                path.append(DetailRow(label: "Tracking lost", value: lost == 0 ? "never" : lost == 1 ? "once" : "\(lost) times",
                                      note: lost > 0 ? "Each time the IMU carries the path across." : nil))
            }
            if let loops = loops { path.append(DetailRow(label: "Places seen again", value: "\(loops)")) }
            if !preview {
                camera.append(DetailRow(label: "Camera delay", value: delay.map { String(format: "%.0f ms", (1000 * $0).rounded() + 0) } ?? "not measurable",   // + 0: no "-0"
                                        note: "Frames behind the IMU, measured here."))
            }
            if seconds > 0 { camera.append(DetailRow(label: "Total time to compute", value: String(format: "%.0f s", seconds))) }
        }
        if let c = arkit {
            if let four = c.rmse4 {
                against.append(DetailRow(label: "Distance to ARKit's path", value: String(format: "%.0f cm", 100 * four),
                                         note: "Average distance once our path is turned about gravity and moved onto ARKit's (the RPG toolbox's 4-DoF ATE). Sizes stay as they are. ARKit is not the truth."))
            } else {
                against.append(DetailRow(label: "Distance to ARKit's path", value: String(format: "%.0f cm", 100 * c.rmse),
                                         note: "On average, once one path is turned and moved onto the other; sizes left as they are. ARKit is not the truth."))
            }
            if let drift = c.relative {
                against.append(DetailRow(label: "Drift per metre walked", value: String(format: "%.1f %%", drift),
                                         note: "How far our motion differs from ARKit's over stretches of 10 to 50 % of the path (the RPG toolbox's relative error)."))
            }
            let scale = c.scale
            against.append(DetailRow(label: "ARKit's path is", value: abs(scale - 1) < 0.005 ? "the same size"
                                     : String(format: "%.0f %% %@", 100 * abs(scale - 1), scale > 1 ? "larger" : "smaller")))
        }
        return [Section(title: "Path", rows: path), Section(title: "Camera and computation", rows: camera),
                Section(title: "Comparison against ARKit", rows: against)].filter { !$0.rows.isEmpty }
    }
}

/// What the recording itself was like, whatever is computed from it: read from the logs the
/// app writes while recording (guidance.csv, camera.csv) and the frame table (odometry.csv).
struct RecordingQuality {
    var darkShare: Double?      // share of the frames looked at that were too dark
    var focalChange: Double?    // (largest - smallest) / median focal length over the recording
    var framesLost = 0          // left out by the encoder
    var focusLocked: Bool?      // the focus was held for the recording (camera.csv)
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
            let steps = (1..<t.count).map { t[$0] - t[$0 - 1] }
            let usual = median(steps)
            gaps = steps.filter { $0 > 2.5 * usual }.count
        }
        let camera = readNumberTable(directory.appendingPathComponent("camera.csv"))
        if let lost = camera["dropped_frames"]?.filter({ $0.isFinite }).last { framesLost = Int(lost) }
        if let locked = camera["focus_locked"]?.filter({ $0.isFinite }), !locked.isEmpty { focusLocked = locked.contains(1) }
    }
}

/// A result in plain words: a verdict, and under it what speaks against the result, each
/// with what to do about it next time. Limits from the phone's recordings of 30 Nov 2026
/// (docs/OWN_VIO.md).
struct Verdict {
    enum Grade: Int { case good = 0, fair, poor }
    var grade = Grade.good
    var reasons: [String] = []
    private var weights: [Grade] = []   // per reason, how much it speaks against the result
    private(set) var reference = false

    /// The reason that weighs most, and the others in their order.
    var first: String? {
        guard let worst = weights.map({ $0.rawValue }).max(), let index = weights.firstIndex(where: { $0.rawValue == worst }) else { return reasons.first }
        return reasons[index]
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
            note(.good, "Apple's own odometry, here to compare with. Not our work.")
            if let dark = q?.darkShare, dark >= 0.2 {
                note(.fair, String(format: "Too dark for %.0f %% of the recording: ARKit is less exact there too.", 100 * dark))
            }
            return
        }
        if !s.metric {
            note(.poor, "No scale: sizes here are unknown. Move sideways more at the start, not only turning.")
        }
        let logged = q?.darkShare ?? 0
        if logged >= 0.03 || s.dark >= 0.05 {
            let share = max(logged, s.dark)
            note(logged >= 0.2 || s.dark >= 0.3 ? .poor : .fair,
                 String(format: "Too dark for %.0f %% of the recording: the path is unreliable there and may come out too short. Record with more light.", 100 * share))
        }
        let losses = max(s.maps - 1, 0)
        if losses > 0 {
            // Mostly breaks of a few tenths of a second (median 0.27 s over 55 of them), which
            // the IMU carries the path across.
            let perMinute = Double(losses) / max(s.duration / 60, 0.5)
            func seconds(_ t: Double) -> String { t < 0.1 ? "under 0.1 s" : String(format: "%.1f s", t) }
            var how = ""
            if !s.breaks.isEmpty {
                let longest = s.breaks.max() ?? 0
                how = losses == 1 ? ", for " + seconds(longest)
                    : ", usually for " + seconds(median(s.breaks)) + (longest > 2 ? String(format: " (longest %.1f s)", longest) : "")
            }
            note(perMinute > 3 ? .poor : .fair,
                 "Tracking was lost \(losses == 1 ? "once" : "\(losses) times")\(how). The IMU bridged the gap, so the path is less exact there."
                 + ((q?.darkShare ?? 0) >= 0.2 ? "" : " Tip: move and turn more slowly."))
        }
        if s.byVision >= 0 && s.byVision < 0.9 {
            note(s.byVision < 0.7 ? .poor : .fair, String(format: "The camera was located in only %.0f %% of the pictures.", 100 * s.byVision))
        }
        if let change = q?.focalChange, change >= 0.005 {
            note(.fair, String(format: "The focal length changed while recording (by %.1f %%).", 100 * change))
        }
        if let q = q, q.framesLost > 0 || q.gaps > 20 {
            note(.fair, q.framesLost > 0 ? "\(q.framesLost) pictures were lost while recording: the phone was too busy."
                                         : "\(q.gaps) times a picture came late: the phone was busy.")
        }
        if s.duration < 10 {
            note(.fair, String(format: "Only %.0f s long: the scale needs about 12 s of motion.", s.duration))
        }
    }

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

/// How long each break between two maps was [s], from the lines the fit to the accelerometer
/// writes into the log ("gap 12.30-12.57 s (0.27 s) bridged by the accelerometer: ...").
func breakLengths(_ log: [String]) -> [Double] {
    log.compactMap { line -> Double? in
        guard line.hasPrefix("gap "), line.contains("bridged"), let open = line.firstIndex(of: "("),
              let close = line[open...].range(of: " s)") else { return nil }
        return Double(line[line.index(after: open)..<close.lowerBound])
    }
}

// MARK: - Stored results

/// Our VIO's result stored in a recording's folder (phone_vio/<prefix>trajectory.txt, map.ply,
/// summary.json), or nil if there is none. Prefix "live_": the preview from the recording screen.
func storedSummary(_ directory: URL, prefix: String = "") -> MapSummary? {
    let folder = resultsFolder(directory)   // the stretch's result while the recording is trimmed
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
    shot.metric = (info["metres_from"] as? String ?? "alignment") != "none"
    shot.pathLength = number("path_m") ?? zip(poses, poses.dropFirst()).reduce(0) { $0 + simd_length($1.1.p - $1.0.p) }
    shot.maps = Int(number("maps") ?? 1)
    var s = MapSummary(shot: shot)
    s.duration = number("duration_s") ?? shot.time
    s.pathLength = shot.pathLength
    s.points = map.count
    s.maps = shot.maps
    s.metric = shot.metric
    s.preview = prefix == "live_"
    s.seconds = s.preview ? 0 : number("total_s") ?? 0
    s.saved = true
    s.stored = true
    s.byVision = number("located_share") ?? -1
    s.loopClosing = (info["loop_closing"] as? NSNumber)?.boolValue ?? false
    s.loops = s.loopClosing == true ? number("loops").map { Int($0) } : nil
    s.plainEnd = number("start_to_end_plain_m")
    s.dark = number("dark_share") ?? 0
    let trusted = ((info["camera_delay_estimate"] as? [String: Any])?["trusted"] as? NSNumber)?.boolValue ?? false
    s.delay = trusted && !s.preview ? number("camera_delay_used_s") : nil
    s.arkit = ArkitComparison(json: info["arkit"] as? [String: Any])
    if s.arkit == nil, let reference = readArkitPath(directory) {
        let up = (info["up"] as? [NSNumber]).flatMap { $0.count == 3 ? V3($0[0].doubleValue, $0[1].doubleValue, $0[2].doubleValue) : nil }
        s.arkit = compareToArkit(ns: poses.map { $0.ns }, p: poses.map { $0.p }, R: poses.map { $0.q }, up: up, reference: reference)
    }
    s.breaks = breakLengths(info["log"] as? [String] ?? [])
    return s
}

/// ARKit's own path of a recording as a result, or nil if the recording has none.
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
    s.reference = true
    s.saved = true
    s.stored = true
    s.byVision = -1
    return s
}

// MARK: - Computing

/// What shows the results of one recording (the recording's page, Views/SessionDetail.swift).
protocol ResultDisplay: AnyObject {
    func show(_ summary: MapSummary, engine: ResultEngine)
    /// Our VIO is computing: share done, 0 to 1.
    func show(progress: Double, engine: ResultEngine)
    /// A line on the long step the computation is in (the whole fit's rounds); nil when it is over.
    func show(stage: String?, engine: ResultEngine)
    func show(failure: String, engine: ResultEngine)
}

/// Computes and reads the results of one recording's page.
final class ResultCoordinator {
    private weak var view: ResultDisplay?
    private let directory: URL
    private let waitForVideo: Double
    private var runner: RecordingPassRunner?

    /// `waitForVideo`: seconds to wait for a video that is still being closed (right after a recording).
    init(view: ResultDisplay, directory: URL, waitForVideo: Double) {
        self.view = view
        self.directory = directory
        self.waitForVideo = waitForVideo
    }

    func compute(_ engine: ResultEngine) {
        switch engine {
        case .arkit:
            // Nothing to compute: read from the recording.
            let directory = self.directory
            DispatchQueue.global(qos: .userInitiated).async {
                let summary = arkitSummary(directory)
                DispatchQueue.main.async { [weak self] in
                    if let summary = summary { self?.view?.show(summary, engine: .arkit) }
                    else { self?.view?.show(failure: "this recording has no path from ARKit", engine: .arkit) }
                }
            }
        case .own:
            guard runner == nil else { return }
            let runner = RecordingPassRunner()
            self.runner = runner
            view?.show(progress: 0, engine: .own)
            runner.start(directory: directory, waitForVideo: waitForVideo,
                         progress: { [weak self] share in self?.view?.show(progress: share, engine: .own) },
                         stage: { [weak self] text in self?.view?.show(stage: text, engine: .own) },
                         completion: { [weak self] summary, failure in
                             guard let self = self else { return }
                             if let summary = summary { self.view?.show(summary, engine: .own) }
                             if let failure = failure { self.view?.show(failure: failure, engine: .own) }
                             self.runner = nil
                         })
        }
    }

    func cancel() {
        runner?.cancel()
        runner = nil
    }
}

/// Keeps the screen on while a recording or a computation needs it. Both can run at the same time
/// (a new recording while an earlier one is still computed), so they are counted: the first to end
/// must not let the screen go off for the other. Main thread only; every `hold` needs one `release`.
enum ScreenAwake {
    private static var holds = 0

    static func hold() {
        holds += 1
        UIApplication.shared.isIdleTimerDisabled = true
    }

    static func release() {
        holds = max(holds - 1, 0)
        UIApplication.shared.isIdleTimerDisabled = holds > 0
    }
}

/// Runs Our VIO's pass over a stored recording off the main thread, writes its result into the
/// recording's folder (phone_vio) and reports on the main thread.
final class RecordingPassRunner {
    private let queue = DispatchQueue(label: "recordingPassQueue", qos: .userInitiated)
    private let lock = NSLock()
    private var stopped = false
    private var lastShare = -1.0   // under lock

    /// Stops the computation at its next step; nothing more is reported.
    func cancel() {
        lock.lock(); stopped = true; lock.unlock()
    }

    private var isStopped: Bool {
        lock.lock(); defer { lock.unlock() }
        return stopped
    }

    func start(directory: URL, waitForVideo: Double, progress: @escaping (Double) -> Void,
               stage: @escaping (String?) -> Void, completion: @escaping (MapSummary?, String?) -> Void) {
        ScreenAwake.hold()
        // Sent to the background, the computation gets some more time before iOS freezes it (it
        // goes on when the app comes back).
        var background = UIBackgroundTaskIdentifier.invalid
        background = UIApplication.shared.beginBackgroundTask(withName: "result") {
            UIApplication.shared.endBackgroundTask(background)
            background = .invalid
        }
        queue.async {
            let started = Date()
            var config = RecordingPassRunner.config(for: directory)
            config.waitForVideo = waitForVideo
            var summary: MapSummary?, failure: String?
            do {
                // Tracked while recording (DuringRecording.swift): what is left after the stop is
                // finished there, and the lane stands for the pass's tracking. Not for a trimmed
                // recording: what was tracked while recording is of the whole recording.
                var prepared: [TrackingLane] = []
                var during: [String: Any]?
                if RecordingTrim.of(directory) == nil, let tracker = DuringRecording.take(directory) {
                    let got = tracker.finish { share in
                        DispatchQueue.main.async { if !self.isStopped { progress(0.45 * share) } }
                        return !self.isStopped
                    }
                    if self.isStopped { throw RecordingPassError.stopped }
                    during = got.info
                    prepared = tracker.lanes(got.lane)
                    if let lane = got.lane, !sameTracking(lane.cfg, config) {
                        prepared = []
                        during?["used"] = false
                        during?["not_used_because"] = "a setting changed after the record button"
                    }
                }
                let (out, rates) = try runRecordingPassByTheLight(directory: directory, config: config, prepared: prepared, progress: { share in
                    // Sent under the lock, so the values reach the screen in the order they rose.
                    self.lock.lock()
                    if share - self.lastShare >= 0.01 {
                        self.lastShare = share
                        DispatchQueue.main.async { if !self.isStopped { progress(share) } }
                    }
                    let going = !self.stopped
                    self.lock.unlock()
                    return going
                }, stage: { text in DispatchQueue.main.async { if !self.isStopped { stage(text) } } })
                summary = RecordingPassRunner.save(out, config: config, directory: directory, seconds: Date().timeIntervalSince(started),
                                                   rates: rates, during: during)
            } catch {
                failure = "\(error)"
            }
            DispatchQueue.main.async {
                ScreenAwake.release()
                if background != .invalid { UIApplication.shared.endBackgroundTask(background); background = .invalid }
                if !self.isStopped { completion(summary, failure) }
            }
        }
    }

    /// The pass's settings: the standard, loop closing as set and the search for the camera
    /// delay around the one last measured on this phone. The rate follows the light
    /// (`runRecordingPassByTheLight`): every second picture for a recording that is dim for more
    /// than a fifth of its pictures (a third nearer to ARKit on the dim recordings,
    /// docs/OWN_VIO.md, "Settings that follow the conditions"), and its dim stretches from a
    /// second run at every second picture for one that is dim in places.
    static func config(for directory: URL) -> RecordingPassConfig {
        var config = RecordingPassConfig()
        config.assumedDelay = ResultSettings.cameraDelay
        config.loopClosing = ResultSettings.ownLoopClosing
        return config
    }

    /// Writes the result into phone_vio (trajectory.txt and trajectory_plain.txt on the IMU
    /// clock, map.ply, summary.json) and gives it as the page shows it.
    static func save(_ out: RecordingPassResult, config: RecordingPassConfig, directory: URL, seconds: Double,
                     rates: String = "", during: [String: Any]? = nil) -> MapSummary {
        let res = out.result
        let n = res.t.count
        let length = pathLength(res)
        let valid = res.t.indices.filter { res.valid[$0] }
        let arkit = readArkitPath(directory).flatMap {
            compareToArkit(ns: valid.map { (res.t[$0] + out.clockOffset) * 1e9 }, p: valid.map { res.p[$0] },
                           R: valid.map { res.R[$0] }, up: res.up, reference: $0)
        }
        var s = MapSummary(shot: mapSnapshot(res, points: out.points, colors: out.colors, pathLength: length))
        s.duration = res.t[n - 1] - res.t[0]
        s.pathLength = length
        s.points = out.points.count
        s.byVision = Double(res.fromVision.filter { $0 }.count) / Double(max(n, 1))
        s.maps = (res.odometry.segment.max() ?? -1) + 1
        s.metric = res.metresFrom != "none"
        s.preview = false
        s.loopClosing = config.loopClosing
        s.loops = config.loopClosing ? out.loops.count : nil
        s.dark = out.darkShare
        s.arkit = arkit
        s.breaks = breakLengths(res.odometry.log)
        s.delay = (out.delayEstimate?.trusted ?? false) ? out.delay : nil
        if let measured = s.delay { ResultSettings.remember(cameraDelay: measured) }
        s.seconds = seconds
        if let plain = out.plain, plain.count == n, let a = valid.first, let b = valid.last, b > a {
            s.plainEnd = simd_length(plain[b] - plain[a])
        }
        let folder = resultsFolder(directory)
        do {
            try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
            try trajectoryText(res, clockOffset: out.clockOffset)
                .write(to: folder.appendingPathComponent("trajectory.txt"), atomically: true, encoding: .utf8)
            if let plain = out.plain, plain.count == n {
                var before = res
                before.p = plain
                try trajectoryText(before, clockOffset: out.clockOffset)
                    .write(to: folder.appendingPathComponent("trajectory_plain.txt"), atomically: true, encoding: .utf8)
            }
            try plyText(out.points, colors: out.colors).write(to: folder.appendingPathComponent("map.ply"), atomically: true, encoding: .utf8)
            var info: [String: Any] = [
                "metres_from": res.metresFrom, "duration_s": s.duration, "path_m": length, "points": s.points,
                "located_share": s.byVision, "maps": s.maps, "frames": n,
                "camera_delay_used_s": out.delay, "total_s": seconds, "log": res.odometry.log,
                "loop_closing": config.loopClosing, "loops": out.loops.count, "dark_share": out.darkShare,
                "rates": rates, "preroll_s": out.preroll,
            ]
            if let up = res.up { info["up"] = [up.x, up.y, up.z] }
            if let d = during { info["during_recording"] = d }
            if let gap = s.startToEnd { info["start_to_end_m"] = gap }
            if let gap = s.plainEnd { info["start_to_end_plain_m"] = gap }
            if let c = arkit { info["arkit"] = c.json }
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
        return s
    }
}
