//
//  SessionDetail.swift
//  PhoneVIO
//
//  The page of one recording, and the only place its results are shown: opened from the
//  list, and put over the recording screen when a recording stops. From the top: the engine
//  (our own odometry, ORB-SLAM3, ARKit), its map and path, a verdict in words, the numbers,
//  the button to compute; then the video, upright, and what the recording itself is like.
//

import SwiftUI
import AVKit

/// The results of one recording as the page shows them, one state per engine, and the
/// computations behind them (ResultCoordinator in Guidance/MapView.swift).
final class ResultModel: ObservableObject, ResultDisplay {
    struct State {
        var summary: MapSummary?
        var progress: Double?
        var stage: String?     // the long step the computation is in (the whole fit's rounds)
        var failure: String?
        var waiting = false
        var revision = 0   // counts the results shown, so the map is redrawn only for a new one
        var full: Bool { summary.map { !$0.preview } ?? false }
    }

    let directory: URL
    /// Right after a recording: the video is still being closed, and nothing is stored yet.
    let afterRecording: Bool
    @Published private(set) var states: [ResultEngine: State] = [:]
    @Published private(set) var selected = ResultEngine.own
    @Published private(set) var quality: RecordingQuality?
    @Published private(set) var facts: RecordingFacts?
    /// Each engine's path with its times, read from what is stored: for laying one path on
    /// another, and for telling where the camera was at a moment of the video.
    @Published private(set) var tracks: [ResultEngine: PathTrack] = [:] { didSet { laid = [:] } }
    /// The recording's frames: when each was taken and the camera's focal length then.
    @Published private(set) var frames: FrameTable?
    /// Moments at which the person stood on the marked spot (marks.csv): the first is the
    /// start of the recording, the others each tap of "back at the mark". Frames' clock.
    @Published private(set) var marks: [Double] = []
    /// The video of the page and the moment it shows. Not published from here: only the
    /// map and the video look at it, ten times a second, and the rest of the page stays as it is.
    let video = VideoLink()
    private var laid: [String: [SIMD3<Float>]] = [:]
    @Published private(set) var loaded: Bool
    /// Counted up when the advanced settings may have changed, so the page looks at them again.
    @Published private(set) var settingsLooked = 0
    /// Counted up when a run was kept for the comparison (Views/ExperimentsView.swift).
    @Published private(set) var runsKept = 0
    /// The name the next variant is kept under, set where it was started from a named setup.
    var pendingRunName: String?
    var onCompute: ((ResultEngine) -> Void)?
    private var coordinator: ResultCoordinator?
    private var loading = false
    /// The stretch the recording is cut to (Odometry/RecordingTrim.swift), nil for the whole
    /// recording. The page's results are those of the stretch then.
    @Published private(set) var trim: RecordingTrim?
    /// Engines to compute once what is stored has been read (after a new trim).
    private var computeAfterLoad: [ResultEngine] = []

    init(directory: URL, afterRecording: Bool = false) {
        self.directory = directory
        self.afterRecording = afterRecording
        // Read once (capture.json and odometry.csv's first line, both written when the recording
        // starts): a recording made with the camera alone has no ARKit path (5 Dec 2026).
        let capture = RecordingCapture(directory: directory)
        hasArkitPath = capture.hasArkitPath
        cameraFrameRate = Self.cameraFrameRate(capture)
        engines = ResultEngine.available(for: directory)
        trim = RecordingTrim.of(directory)
        loaded = afterRecording
        if afterRecording { readRecording() }
    }

    deinit { coordinator?.cancel() }

    func state(_ engine: ResultEngine) -> State { states[engine] ?? State() }

    /// The pages to choose from: the results as they stand. Runs with changed settings are
    /// on the Experiments page (Views/ExperimentsView.swift), not here. ARKit only for a
    /// recording that has its path (`ResultEngine.available(for:)`).
    let engines: [ResultEngine]
    /// Whether the recording has ARKit's path (`RecordingCapture`): not if it was made with the camera alone.
    let hasArkitPath: Bool
    /// The camera's frames per second. rgb.mp4 stamps each picture at its camera frame number / 60
    /// s (VideoEncoder), which is the recording's time only at 60 frames per second: ARKit's
    /// always, and the camera alone's only in a 60 fps format. 60 for ARKit (no capture.json).
    let cameraFrameRate: Double

    /// capture.json's `format.frame_rate` for the camera alone, else 60.
    private static func cameraFrameRate(_ capture: RecordingCapture) -> Double {
        guard capture.source == .direct, let format = capture.info?["format"] as? [String: Any],
              let rate = (format["frame_rate"] as? NSNumber)?.doubleValue, rate > 0 else { return 60 }
        return rate
    }

    /// The values of the pipeline may have changed (their page was open).
    func settingsChanged() { settingsLooked += 1 }

    /// Whether some engine's result is stored with the recording.
    var hasSavedResult: Bool { states.values.contains { $0.summary?.saved ?? false } }

    /// Reads what is stored with the recording. Nothing is computed.
    func load() {
        guard !loaded, !loading else { return }
        loading = true
        let directory = self.directory, engines = self.engines
        DispatchQueue.global(qos: .userInitiated).async {
            // A video left in pieces (the app ended before they were joined) is joined now.
            VideoEncoder.recoverPieces(in: directory, inUse: DuringRecording.holds(directory))
            var found: [(ResultEngine, MapSummary)] = []
            for engine in engines {
                if let summary = storedSummary(directory, engine: engine) { found.append((engine, summary)) }
            }
            // A recording whose full result was never computed still has the preview from its recording.
            if !found.contains(where: { $0.0 == .own }), let preview = storedPreview(directory) { found.append((.own, preview)) }
            let quality = RecordingQuality(directory: directory)
            let facts = RecordingFacts(directory: directory)
            let frames = FrameTable(directory: directory)
            let marks = readNumberTable(directory.appendingPathComponent("marks.csv"))["timestamp"]?.filter { $0.isFinite } ?? []
            DispatchQueue.main.async {
                for (engine, summary) in found where self.state(engine).summary == nil { self.show(summary, engine: engine) }
                self.quality = quality
                self.facts = facts
                self.frames = frames
                self.marks = marks
                // The page opens on a result of ours if there is one.
                if let first = self.engines.first(where: { $0 != .arkit && self.state($0).full }) { self.selected = first }
                self.loading = false
                self.loaded = true
                // After a new trim: the stretch's result, for the engines that had one before.
                let due = self.computeAfterLoad.filter { !self.state($0).full }
                self.computeAfterLoad = []
                for engine in due { self.compute(engine) }
            }
        }
    }

    /// Cuts the recording to a stretch, or back to the whole recording (nil). Nothing of the
    /// recording is copied or removed: the trim is stored as two times, and the page then shows
    /// the stretch's result, which is computed for every engine that had a result before (our own
    /// method always). Back to the whole recording, the first result is there as it was.
    func setTrim(_ new: RecordingTrim?) throws {
        guard new != trim else { return }
        let had = engines.filter { $0 != .arkit && state($0).full }
        cancel()
        if let new = new { try new.save(to: directory) } else { RecordingTrim.reset(directory) }
        trim = new
        computeAfterLoad = new == nil ? [] : Array(Set(had + [.own])).sorted { $0.rawValue < $1.rawValue }.filter { engines.contains($0) }
        states = [:]
        tracks = [:]
        loaded = false
        loading = false
        load()
    }

    /// Turns to an engine's page. Nothing is computed by looking: a page with nothing to
    /// show has its "Compute now" button.
    func pick(_ engine: ResultEngine) { selected = engine }

    func compute(_ engine: ResultEngine) {
        if coordinator == nil { coordinator = ResultCoordinator(view: self, directory: directory, waitForVideo: afterRecording ? 20 : 0) }
        coordinator?.compute(engine)
    }

    /// Stops what runs and drops what waits; results already there stay.
    func cancel() {
        coordinator?.cancel()
        coordinator = nil
        // What followed the recording and was not taken by its pass stops with the page.
        if afterRecording { DuringRecording.cancel(directory) }
        for engine in Array(states.keys) {
            states[engine]?.progress = nil
            states[engine]?.waiting = false
        }
    }

    /// The recording's own logs. They are complete once the recording has stopped.
    private func readRecording() {
        let directory = self.directory
        DispatchQueue.global(qos: .userInitiated).async {
            let quality = RecordingQuality(directory: directory)
            let facts = RecordingFacts(directory: directory)
            let frames = FrameTable(directory: directory)
            let marks = readNumberTable(directory.appendingPathComponent("marks.csv"))["timestamp"]?.filter { $0.isFinite } ?? []
            DispatchQueue.main.async {
                self.quality = quality
                self.facts = facts
                self.frames = frames
                self.marks = marks
            }
        }
    }

    /// For each return to the marked spot: when (s into the recording), how far the camera
    /// had gone by then, and how far from the start the engine's path has it. That distance
    /// is the path's error there, measured against nothing but the floor.
    func returns(_ engine: ResultEngine) -> [(after: Double, walked: Double, off: Double)] {
        guard marks.count >= 2, let track = tracks[engine], let start = track.index(at: marks[0], within: 1.0) else { return [] }
        var out: [(after: Double, walked: Double, off: Double)] = []
        for mark in marks.dropFirst() {
            guard let k = track.index(at: mark, within: 0.5), k > start else { continue }
            var walked = 0.0
            for i in (start + 1)...k { walked += simd_length(track.p[i] - track.p[i - 1]) }
            out.append((mark - marks[0], walked, simd_length(track.p[k] - track.p[start])))
        }
        return out
    }

    /// An engine's path as stored, with its times.
    private func readTrack(_ engine: ResultEngine) {
        let directory = self.directory
        DispatchQueue.global(qos: .userInitiated).async {
            let track = PathTrack(directory: directory, engine: engine)
            DispatchQueue.main.async { self.tracks[engine] = track }
        }
    }

    /// Another engine's path laid on the path of `base`: turned and moved to fit it where
    /// the two have poses at the same times, its size left as it is, so that a path that is
    /// too large or too small shows as such. Nil if one of the two is not stored.
    func path(of other: ResultEngine, on base: ResultEngine) -> [SIMD3<Float>]? {
        let key = "\(other.rawValue)-\(base.rawValue)"
        if let known = laid[key] { return known }
        guard let a = tracks[other], let b = tracks[base], a.t.count >= 10, b.t.count >= 10 else { return nil }
        var from: [V3] = [], to: [V3] = []
        var j = 0
        for i in stride(from: 0, to: a.t.count, by: max(1, a.t.count / 800)) {
            while j + 1 < b.t.count && abs(b.t[j + 1] - a.t[i]) <= abs(b.t[j] - a.t[i]) { j += 1 }
            if abs(b.t[j] - a.t[i]) < 0.05 { from.append(a.p[i]); to.append(b.p[j]) }
        }
        guard from.count >= 10, let fit = fitSimilarity(from, to: to, withScale: false) else { return nil }
        let out = stride(from: 0, to: a.p.count, by: max(1, a.p.count / 1500)).map { SIMD3<Float>(fit.apply(a.p[$0])) }
        laid[key] = out
        return out
    }

    /// The moment the video shows, on the clock of the frames and paths: video seconds are camera
    /// frames / 60 (`cameraFrameRate`), recording seconds camera frames / the camera's rate.
    func recordingTime(video seconds: Double) -> Double? { frames?.t.first.map { $0 + seconds * 60 / cameraFrameRate } }

    /// The other way: where in the video a moment of the recording is.
    func videoTime(recording t: Double) -> Double? { frames?.t.first.map { (t - $0) * cameraFrameRate / 60 } }

    // MARK: ResultDisplay

    func show(_ summary: MapSummary, engine: ResultEngine) {
        var now = state(engine)
        now.summary = summary
        now.revision += 1
        if !summary.preview { now.progress = nil; now.stage = nil; now.failure = nil; now.waiting = false }
        states[engine] = now
        if !summary.stored { readRecording() }
        if !summary.preview { readTrack(engine) }   // the full result is in its files by now
        // A variant just computed is kept as a run of its own, so the next one does not replace it.
        if engine == .variant && !summary.preview && !summary.stored {
            let name = pendingRunName ?? (summary.tuned.isEmpty ? "Variant" : summary.tuned.joined(separator: ", "))
            pendingRunName = nil
            let directory = self.directory
            DispatchQueue.global(qos: .utility).async {
                RunStore.keep(directory, engine: .variant, name: name)
                DispatchQueue.main.async { self.runsKept += 1 }
            }
        }
    }

    func show(progress: Double, engine: ResultEngine) {
        var now = state(engine)
        now.progress = progress
        now.waiting = false
        now.failure = nil
        states[engine] = now
    }

    func show(stage: String?, engine: ResultEngine) {
        var now = state(engine)
        guard now.progress != nil || stage == nil else { return }   // a late line after the end
        now.stage = stage
        states[engine] = now
    }

    func show(failure: String, engine: ResultEngine) {
        var now = state(engine)
        now.progress = nil
        now.stage = nil
        now.waiting = false
        now.failure = failure
        states[engine] = now
    }

    func showWaiting(_ engine: ResultEngine) {
        var now = state(engine)
        now.waiting = true
        now.failure = nil
        states[engine] = now
    }

    // MARK: Wording

    /// One line on where an engine's result stands.
    func status(_ engine: ResultEngine) -> String {
        let now = state(engine)
        if let progress = now.progress {
            if engine == .arkit { return "Reading ARKit's path." }
            let what = engine == .own ? "the full result" : engine == .variant ? "the run" : MethodNames.orbSlam
            return String(format: "Computing \(what): %.0f %%", 100 * progress)
                + (now.stage.map { ", " + $0 + "." } ?? ".")
                + (engine == .own && ResultSettings.arkitReference && hasArkitPath ? " Up to three runs, to choose by ARKit." : "")
                + (now.summary == nil ? "" : now.full ? " The earlier result is shown." : " The preview is shown.")
        }
        if let failure = now.failure { return "Not computed: \(failure)." }
        if now.waiting { return "Waiting for the other computation to finish." }
        if now.full {
            return engine == .arkit ? "ARKit's path, as recorded."
                : (engine == .orbSlam3 ? "Result of ORB-SLAM3" : "Full result") + ((now.summary?.stored ?? false) ? ", computed earlier." : ".")
        }
        if now.summary != nil { return "This is the preview from the recording. The full result is not computed yet." }
        return loaded ? "Not computed yet." : "Reading what is stored with the recording."
    }

    func computeTitle(_ engine: ResultEngine) -> String {
        let now = state(engine)
        return now.failure != nil ? "Try again" : now.full ? "Compute again" : "Compute now"
    }
}

/// What the recording is, apart from any result: read from its files.
struct RecordingFacts {
    var duration: Double?    // s, from the first to the last frame
    var frameRate: Double?   // frames stored per second
    var bytes: Int64 = 0     // the whole folder
    var held = HoldOrientation.portrait
    var depth = false        // LiDAR depth was recorded
    var confidence = false   // ... with ARKit's confidence pictures (the camera alone has none)
    var capture = CaptureSourceKind.arkit   // how it was recorded (`RecordingCapture`, 5 Dec 2026)

    init(directory: URL) {
        if let t = readNumberTable(directory.appendingPathComponent("odometry.csv"))["timestamp"]?.filter({ $0.isFinite }),
           t.count >= 2, let first = t.first, let last = t.last, last > first {
            duration = last - first
            frameRate = Double(t.count - 1) / (last - first)
        }
        if let files = FileManager.default.enumerator(at: directory, includingPropertiesForKeys: [.fileSizeKey]) {
            for case let url as URL in files { bytes += Int64((try? url.resourceValues(forKeys: [.fileSizeKey]).fileSize) ?? 0) }
        }
        held = UprightVideo.hold(of: directory)
        depth = ((try? FileManager.default.contentsOfDirectory(atPath: directory.appendingPathComponent("depth").path))?.isEmpty == false)
        confidence = ((try? FileManager.default.contentsOfDirectory(atPath: directory.appendingPathComponent("confidence").path))?.isEmpty == false)
        capture = RecordingCapture(directory: directory).source
    }
}

/// What a recording's page shows beyond the result itself; each can be switched off in the settings.
enum PageSettings {
    static let comparePathsKey = "PageComparePaths"
    static let videoFollowsKey = "PageVideoFollows"
    static let pointsOnVideoKey = "PagePointsOnVideo"
}

extension ResultEngine {
    /// The colour of its path wherever several are drawn together.
    var colour: UIColor {
        switch self {
        case .own: return .systemOrange
        case .variant: return .systemPink
        case .orbSlam3: return .systemTeal
        case .arkit: return .systemBlue
        }
    }
}

/// A path with its times, as stored with the recording.
struct PathTrack {
    var t: [Double] = []         // s, the clock of the frames (odometry.csv)
    var p: [V3] = []
    var q: [simd_quatd] = []     // world <- camera; camera: x right, y down, z forward

    init?(directory: URL, engine: ResultEngine) {
        if engine == .arkit {
            guard let path = readArkitPath(directory) else { return nil }
            t = path.t; p = path.p; q = path.q
        } else {
            let poses = readStoredTrajectory(resultsFolder(directory).appendingPathComponent(engine.prefix + "trajectory.txt"))
            t = poses.map { $0.ns * 1e-9 }; p = poses.map { $0.p }; q = poses.map { $0.q }
        }
        if t.count < 2 { return nil }
    }

    /// A path stored on its own (a kept run).
    init?(trajectory url: URL) {
        let poses = readStoredTrajectory(url)
        t = poses.map { $0.ns * 1e-9 }; p = poses.map { $0.p }; q = poses.map { $0.q }
        if t.count < 2 { return nil }
    }

    /// The pose nearest to a time, or nil if the path has none within `within` seconds of it.
    func index(at time: Double, within: Double) -> Int? {
        guard let first = t.first, let last = t.last, time >= first - within, time <= last + within else { return nil }
        var lo = 0, hi = t.count - 1
        while hi - lo > 1 {
            let mid = (lo + hi) / 2
            if t[mid] <= time { lo = mid } else { hi = mid }
        }
        let k = abs(t[lo] - time) <= abs(t[hi] - time) ? lo : hi
        return abs(t[k] - time) <= within ? k : nil
    }
}

/// When each frame of the recording was taken, and the camera's intrinsics then (in pixels
/// of the stored video).
struct FrameTable {
    var t: [Double] = []
    var fx: [Double] = [], fy: [Double] = [], cx: [Double] = [], cy: [Double] = []

    init?(directory: URL) {
        let table = readNumberTable(directory.appendingPathComponent("odometry.csv"))
        guard let t = table["timestamp"], t.count >= 2, let fx = table["fx"], let fy = table["fy"],
              let cx = table["cx"], let cy = table["cy"] else { return nil }
        self.t = t; self.fx = fx; self.fy = fy; self.cx = cx; self.cy = cy
    }

    func index(at time: Double) -> Int {
        var lo = 0, hi = t.count - 1
        while hi - lo > 1 {
            let mid = (lo + hi) / 2
            if t[mid] <= time { lo = mid } else { hi = mid }
        }
        return abs(t[lo] - time) <= abs(t[hi] - time) ? lo : hi
    }
}

/// The page's video and the moment it shows, for the map beside it.
final class VideoLink: ObservableObject {
    @Published private(set) var player: AVPlayer?
    @Published private(set) var time = 0.0          // s into the video
    private(set) var shown = CGSize(width: 4, height: 3)    // the picture as shown, upright
    private(set) var sensor = CGSize(width: 4, height: 3)   // ... and as stored
    private(set) var held = HoldOrientation.portrait
    private var observer: Any?

    func attach(_ video: (asset: AVAsset, size: CGSize), held: HoldOrientation) {
        shown = video.size
        sensor = held == .portrait ? CGSize(width: video.size.height, height: video.size.width) : video.size
        self.held = held
        let player = AVPlayer(playerItem: AVPlayerItem(asset: video.asset))
        observer = player.addPeriodicTimeObserver(forInterval: CMTime(value: 1, timescale: 10), queue: .main) { [weak self] now in
            let seconds = now.seconds
            if seconds.isFinite, let self = self, abs(seconds - self.time) > 0.01 { self.time = seconds }
        }
        self.player = player
    }

    /// Plays only `range` (s into the video), or the whole video (nil), and moves to its start.
    func limit(to range: ClosedRange<Double>?) {
        guard let item = player?.currentItem else { return }
        item.reversePlaybackEndTime = range.map { CMTime(seconds: $0.lowerBound, preferredTimescale: 600) } ?? .invalid
        item.forwardPlaybackEndTime = range.map { CMTime(seconds: $0.upperBound, preferredTimescale: 600) } ?? .invalid
        if let range = range, time < range.lowerBound || time > range.upperBound { seek(to: range.lowerBound) }
    }

    /// Moves the video to a moment; it goes on playing if it was.
    func seek(to seconds: Double) {
        let zero = CMTime(value: 1, timescale: 30)
        player?.seek(to: CMTime(seconds: max(0, seconds), preferredTimescale: 600), toleranceBefore: zero, toleranceAfter: zero)
        time = max(0, seconds)
    }

    deinit {
        if let observer = observer { player?.removeTimeObserver(observer) }
    }
}

/// Minutes and seconds, as "1:13".
func clockTime(_ seconds: Double) -> String {
    let whole = Int(seconds.rounded())
    return String(format: "%d:%02d", whole / 60, whole % 60)
}

/// How a recording's page renames it: the name it has now (empty if it goes by its date),
/// and what gives it a new one and returns what it is called then.
struct RecordingRename {
    let current: () -> String
    let apply: (String) -> String
    static let hint = "Leave it empty to show the date and time instead."
}

struct RecordingPage: View {
    @StateObject private var model: ResultModel
    @State private var title: String
    private let recorded: String?
    private let rename: RecordingRename?
    @State private var renaming = false
    @State private var newName = ""
    private let onDelete: () -> Void
    private let onDone: (() -> Void)?
    @Environment(\.dismiss) private var dismiss
    @State private var showingExport = false
    @State private var confirmingDelete = false
    @State private var showingExperiments = false
    @State private var showingViewer = false
    @State private var showingTrim = false

    /// `onDelete` removes the recording. `onDone` is set where the page stands by itself
    /// (after a recording): it then has its own row of buttons instead of the navigation bar's.
    /// `recorded` is when it was made, `rename` what a tap on the title does.
    init(model: @autoclosure @escaping () -> ResultModel, title: String, recorded: String? = nil, rename: RecordingRename? = nil,
         onDelete: @escaping () -> Void, onDone: (() -> Void)? = nil) {
        _model = StateObject(wrappedValue: model())
        _title = State(initialValue: title)
        self.recorded = recorded
        self.rename = rename
        self.onDelete = onDelete
        self.onDone = onDone
    }

    private var engine: ResultEngine { model.selected }
    private var state: ResultModel.State { model.state(model.selected) }
    /// For looking at the lower half of the page in the simulator (P2V_PREVIEW_BOTTOM=1).
    private static let previewFromBottom = ProcessInfo.processInfo.environment["P2V_PREVIEW_BOTTOM"] != nil
    /// ... and without the video under it ("details"), so that the details end the page.
    private static let previewWithoutVideo = ProcessInfo.processInfo.environment["P2V_PREVIEW_BOTTOM"] == "details"

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 14) {
                if let onDone = onDone {
                    HStack(spacing: 4) {
                        titleButton(.pageTitle)
                        Spacer()
                        trimButton
                        exportButton
                        deleteButton
                        Button("Done", action: onDone).buttonStyle(.borderedProminent).padding(.leading, 6)
                    }
                }
                if model.engines.count > 1 {
                    Picker("Computed by", selection: Binding(get: { model.selected }, set: { model.pick($0) })) {
                        ForEach(model.engines, id: \.self) { Text($0.title).tag($0) }
                    }
                    .pickerStyle(.segmented)
                }
                if let summary = state.summary { VerdictView(summary: summary, quality: model.quality).id(engine) }
                MapPanel(model: model, video: model.video)
                if let summary = state.summary {
                    ResultTiles(summary: summary)
                    marked
                }
                computing
                if engine == .orbSlam3 { orbSlamViewer }
                trimming
                experiments
                if let summary = state.summary {
                    PageHeading("Details")
                    ResultDetails(sections: summary.sections).id(engine)
                }
                if !RecordingPage.previewWithoutVideo {
                    PageHeading("Video")
                    VideoCard(model: model, video: model.video)
                    PageHeading("Recording")
                    details
                }
            }
            .padding(16)
        }
        .defaultScrollAnchor(RecordingPage.previewFromBottom ? .bottom : .top)
        .background(Color.appBackground.ignoresSafeArea())
        .navigationTitle(title)
        .navigationBarTitleDisplayMode(.inline)
        .toolbar {
            if onDone == nil {
                ToolbarItem(placement: .principal) { titleButton(.heading) }
                ToolbarItemGroup(placement: .topBarTrailing) {
                    trimButton
                    exportButton
                    deleteButton
                }
            }
        }
        .sheet(isPresented: $showingExport) {
            ExportView(directory: model.directory, onEditTrim: model.afterRecording ? nil : {
                // One sheet at a time: the editor opens once the export page has gone.
                showingExport = false
                DispatchQueue.main.asyncAfter(deadline: .now() + 0.45) { showingTrim = true }
            }) { showingExport = false }
        }
        .sheet(isPresented: $showingTrim) {
            NavigationStack { TrimEditor(model: model, onDone: { showingTrim = false }) }
        }
        .sheet(isPresented: $showingExperiments, onDismiss: { model.settingsChanged() }) {
            NavigationStack { ExperimentsView(model: model, onDone: { showingExperiments = false }) }
        }
        .fullScreenCover(isPresented: $showingViewer) {
            #if !STORE_BUILD
            if let setup = OrbSlamReplay.Setup.asThePass(model.directory) {
                OrbSlamViewerPage(model: OrbSlamViewerModel(replay: OrbSlamReplay(setup), held: UprightVideo.hold(of: model.directory)),
                                  onDone: { showingViewer = false })
            }
            #endif
        }
        .confirmationDialog("Delete this recording?", isPresented: $confirmingDelete, titleVisibility: .visible) {
            Button("Delete", role: .destructive, action: delete)
        } message: {
            Text("This removes the video and all results from this phone.")
        }
        .alert("Rename recording", isPresented: $renaming) {
            TextField("Name", text: $newName)
            Button("Save") { if let rename = rename { title = rename.apply(newName) } }
            Button("Cancel", role: .cancel) {}
        } message: {
            Text(RecordingRename.hint)
        }
        .onAppear { model.load() }
        // Opened from the list, leaving ends the computations; after a recording the
        // recording screen does that when it closes.
        .onDisappear { if onDone == nil { model.cancel() } }
    }

    /// The title; a tap renames the recording. The pencil says so.
    private func titleButton(_ style: TextStyle) -> some View {
        Button {
            newName = rename?.current() ?? ""
            renaming = true
        } label: {
            HStack(spacing: 5) {
                Text(title).textFont(style).lineLimit(1)
                if rename != nil { Image(systemName: "pencil").textStyle(.detail, .secondary) }
            }
        }
        .buttonStyle(.plain)
        .disabled(rename == nil)
        .accessibilityHint(rename == nil ? "" : "Renames the recording")
    }

    private var exportButton: some View {
        Button { showingExport = true } label: { Image(systemName: "square.and.arrow.up") }
            .accessibilityLabel("Export")
            // Right after a recording the video is not closed yet: nothing to export before a result is stored.
            .disabled(model.afterRecording && !model.hasSavedResult)
            .frame(minWidth: 36, minHeight: 36)
    }

    /// Cutting the recording to a stretch (TrimEditor.swift). Not right after a recording: its files are still being closed.
    private var trimButton: some View {
        Button { showingTrim = true } label: { Image(systemName: "scissors") }
            .accessibilityLabel(model.trim == nil ? "Trim recording" : "Edit trim")
            .disabled(model.afterRecording || !model.loaded)
            .frame(minWidth: 36, minHeight: 36)
    }

    private var deleteButton: some View {
        Button { confirmingDelete = true } label: { Image(systemName: "trash") }
            .accessibilityLabel("Delete")
            .tint(Color.appDanger)
            .frame(minWidth: 36, minHeight: 36)
    }

    private func delete() {
        model.cancel()
        if onDone == nil {
            dismiss()
            DispatchQueue.main.async(execute: onDelete)
        } else {
            onDelete()
        }
    }

    // MARK: Back at the mark

    /// Where the path of the engine shown has the camera each time the person stood on the
    /// marked spot again: the one number here that needs nothing to compare with.
    @ViewBuilder
    private var marked: some View {
        let returns = model.returns(engine)
        if !returns.isEmpty {
            VStack(alignment: .leading, spacing: 6) {
                Label("Back at the mark", systemImage: "flag.fill").textFont(.labelStrong)
                ForEach(Array(returns.enumerated()), id: \.offset) { _, back in
                    HStack {
                        Text("after \(clockTime(back.after)) and " + String(format: "%.1f m", back.walked))
                        Spacer()
                        Text(String(format: "%.2f m off", back.off)).monospacedDigit().fontWeight(.semibold)
                        if back.walked > 0 {
                            Text(String(format: "%.1f %% of the way", 100 * back.off / back.walked)).monospacedDigit().textTone(.secondary)
                        }
                    }
                    .textFont(.label)
                }
                Text("You stood on the spot where the recording started. How far from it the path has you is its error there, measured against the floor and nothing else.")
                    .textStyle(.detail, .secondary)
            }
            .card()
        }
    }

    // MARK: Computing

    /// Where the result stands, and the one thing to do about it.
    private var computing: some View {
        let busy = state.progress != nil || state.waiting
        return VStack(alignment: .leading, spacing: 8) {
            if let progress = state.progress { ProgressView(value: progress) }
            HStack(alignment: .center, spacing: 10) {
                Text(model.status(engine)).textStyle(.detail, .secondary)
                    .frame(maxWidth: .infinity, alignment: .leading)
                // Stops what runs and what waits, on every engine: they run one after the other.
                if busy {
                    Button("Stop") { model.cancel() }.buttonStyle(.bordered).controlSize(.small)
                } else if model.loaded && !(engine == .arkit && state.summary != nil) {
                    // Quiet once there is a full result: computing again is the exception then.
                    if state.full {
                        Button(model.computeTitle(engine)) { model.compute(engine) }.buttonStyle(.bordered).controlSize(.small)
                    } else {
                        Button(model.computeTitle(engine)) { model.compute(engine) }.buttonStyle(.borderedProminent)
                    }
                }
            }
        }
    }

    // MARK: ORB-SLAM3's viewer

    /// The way to ORB-SLAM3's own viewer (OrbSlamSwift/README.md E13b): the recording replayed through it, to watch it
    /// work. Not while ORB-SLAM3's result is being computed (one ORB-SLAM3 runs at a time).
    private var orbSlamViewer: some View {
        let busy = state.progress != nil || state.waiting
        return Button { showingViewer = true } label: {
            HStack(spacing: 12) {
                Image(systemName: "cube.transparent").textStyle(.symbol, .accent)
                VStack(alignment: .leading, spacing: 2) {
                    Text("Watch \(MethodNames.orbSlam) at work").textFont(.labelStrong)
                    Text(busy ? "Once its result is computed."
                              : "Replays the recording through it, as its own viewer shows it: the picture with its points, the map with keyframes and graphs, frame by frame if you like. Changes no result.")
                        .textStyle(.detail, .secondary).fixedSize(horizontal: false, vertical: true)
                }
                Spacer(minLength: 0)
                Image(systemName: "chevron.right").textStyle(.detailStrong, .tertiary)
            }
            .frame(maxWidth: .infinity, minHeight: 44, alignment: .leading)
            .card()
        }
        .buttonStyle(.plain)
        .disabled(!model.loaded || busy || !orbSlamAvailable)
    }

    // MARK: Trim

    /// Where the recording stands with its trim: the way to the editor, and back to the original.
    @ViewBuilder
    private var trimming: some View {
        if let trim = model.trim {
            HStack(spacing: 12) {
                Button { showingTrim = true } label: {
                    HStack(spacing: 12) {
                        Image(systemName: "scissors").textStyle(.symbol, .accent)
                        VStack(alignment: .leading, spacing: 2) {
                            Text("Trimmed to \(trimRange(trim))").textFont(.labelStrong)
                            Text("These results are of the stretch. The original recording and its result are kept.")
                                .textStyle(.detail, .secondary).fixedSize(horizontal: false, vertical: true)
                        }
                        Spacer(minLength: 0)
                    }
                    .contentShape(Rectangle())
                }
                .buttonStyle(.plain)
                .accessibilityHint("Edits the trim")
                Button("Original") { try? model.setTrim(nil) }
                    .buttonStyle(.bordered).controlSize(.small)
                    .accessibilityLabel("Back to the original recording")
            }
            .frame(maxWidth: .infinity, minHeight: 44, alignment: .leading)
            .card()
            .disabled(!model.loaded)
        }
    }

    /// "0:05 to 1:10", from the recording's first frame.
    private func trimRange(_ trim: RecordingTrim) -> String {
        let t0 = model.frames?.t.first ?? trim.start
        return clockTime(trim.start - t0) + " to " + clockTime(trim.end - t0)
    }

    // MARK: Experiments

    /// The way to the runs with other settings: one page for choosing, running and comparing.
    private var experiments: some View {
        let kept = RunStore.list(model.directory).count
        let running = model.state(.variant).progress != nil
        return Button { showingExperiments = true } label: {
            HStack(spacing: 12) {
                Image(systemName: "slider.horizontal.3").textStyle(.symbol, .accent)
                VStack(alignment: .leading, spacing: 2) {
                    Text("Try other settings").textFont(.labelStrong)
                    Text(running ? "A run is being computed."
                         : kept == 0 ? "Change a value of the pipeline, run it, and see it beside this result."
                                     : "\(kept) run\(kept == 1 ? "" : "s") kept. Compare them, or compute another.")
                        .textStyle(.detail, .secondary).fixedSize(horizontal: false, vertical: true)
                }
                Spacer(minLength: 0)
                Image(systemName: "chevron.right").textStyle(.detailStrong, .tertiary)
            }
            .frame(maxWidth: .infinity, minHeight: 44, alignment: .leading)
            .card()
        }
        .buttonStyle(.plain)
        .disabled(!model.loaded)
        .id(model.runsKept + model.settingsLooked)
    }

    // MARK: Recording

    private var details: some View {
        var rows: [(label: String, value: String)] = []
        if let recorded = recorded { rows.append(("Recorded", recorded)) }
        if let facts = model.facts {
            // Only for a recording made with the camera alone: an ARKit recording's page stays as it was.
            if facts.capture == .direct { rows.append(("Recorded with", "\(CaptureSourceKind.direct.title) (no ARKit path)")) }
            if let duration = facts.duration { rows.append(("Duration", clockTime(duration))) }
            if let trim = model.trim { rows.append(("Trimmed", trimRange(trim) + " (" + clockTime(trim.duration) + " kept)")) }
            if let rate = facts.frameRate { rows.append(("Pictures", String(format: "%.0f per second", rate))) }
            rows.append(("Size", ByteCountFormatter.string(fromByteCount: facts.bytes, countStyle: .file)))
            rows.append(("Held", facts.held == .portrait ? "Portrait" : "Landscape"))
            if facts.depth { rows.append(("LiDAR depth", "Recorded")) }
        }
        if let quality = model.quality {
            if let locked = quality.focusLocked { rows.append(("Focus", locked ? "Locked" : "Automatic")) }
            rows.append(("Pictures lost", "\(quality.framesLost)"))
        }
        return Group {
            if rows.isEmpty {
                ProgressView().frame(maxWidth: .infinity).padding(12)
            } else {
                KeyValueCard(rows: rows.map { DetailRow(label: $0.label, value: $0.value) })
            }
        }
    }
}

/// The map of the engine shown, with the other engines' paths laid over it, a mark where
/// the camera was at the moment the video shows, and under it which colour is whose.
private struct MapPanel: View {
    @ObservedObject var model: ResultModel
    @ObservedObject var video: VideoLink
    @AppStorage(PageSettings.comparePathsKey) private var comparePaths = true
    @AppStorage(PageSettings.videoFollowsKey) private var videoFollows = true
    @State private var hidden: Set<Int> = []   // engines whose path is not laid over, by raw value

    private var engine: ResultEngine { model.selected }
    private var state: ResultModel.State { model.state(model.selected) }
    /// The engines that have a path to draw, the one shown first.
    private var drawn: [ResultEngine] { model.engines.filter { model.tracks[$0] != nil } }

    var body: some View {
        let track = model.tracks[engine]
        let others: [(path: [SIMD3<Float>], colour: UIColor)] = !comparePaths || state.summary == nil ? [] : drawn.compactMap { other in
            guard other != engine, !hidden.contains(other.rawValue), let path = model.path(of: other, on: engine) else { return nil }
            return (path, other.colour)
        }
        // Where the camera was at the moment the video shows, and the places a tap can go to.
        var marker: SIMD3<Float>?
        var picks: [Int] = []
        if videoFollows, state.summary != nil, let track = track, video.player != nil {
            if let now = model.recordingTime(video: video.time), let k = track.index(at: now, within: 0.5) { marker = SIMD3<Float>(track.p[k]) }
            picks = Array(stride(from: 0, to: track.t.count, by: max(1, track.t.count / 400)))
        }
        return VStack(alignment: .leading, spacing: 8) {
            ZStack {
                Color.black
                // Without a result the map view is hidden: empty, it asks to move the phone, as on the recording screen.
                MapCard(shot: state.summary?.shot, token: "\(engine.rawValue)-\(state.revision)", colour: engine.colour,
                        others: others, othersToken: "\(engine.rawValue)-\(others.count)-\(hidden.sorted())-\(model.tracks.count)",
                        marker: marker, pickable: track.map { whole in picks.map { SIMD3<Float>(whole.p[$0]) } } ?? [],
                        onPick: { index in
                            guard let track = track, picks.indices.contains(index), let at = model.videoTime(recording: track.t[picks[index]]) else { return }
                            video.seek(to: at)
                        })
                    .opacity(state.summary == nil ? 0 : 1)
                if state.summary == nil {
                    if state.progress != nil || state.waiting || !model.loaded {
                        ProgressView().controlSize(.large).tint(.white)
                    } else {
                        VStack(spacing: 8) {
                            Image(systemName: "point.topleft.down.curvedto.point.bottomright.up").textFont(.hero)
                            Text(state.failure == nil ? "No path and map yet" : "No result")
                        }
                        .textTone(.onDarkSecondary)
                    }
                }
            }
            // Under half the screen, so the page can always be moved by what is below the map:
            // a finger on the map turns the map.
            .containerRelativeFrame(.vertical) { length, _ in max(240, length * 0.46) }
            .clipShape(RoundedRectangle(cornerRadius: 14))
            if state.summary != nil {
                legend
                if !picks.isEmpty {
                    Text("Drag to turn the map, pinch to zoom. Tap the path to jump there in the video.")
                        .textStyle(.caption, .secondary)
                }
            }
        }
    }

    /// Which colour is whose. A tap takes another engine's path out of the map or puts it back.
    private var legend: some View {
        VStack(alignment: .leading, spacing: 6) {
          if comparePaths && drawn.count > 1 {
          HStack(spacing: 14) {
            ForEach(comparePaths && drawn.count > 1 ? drawn : [], id: \.self) { other in
                let off = other != engine && hidden.contains(other.rawValue)
                Button {
                    if other == engine { return }
                    if off { hidden.remove(other.rawValue) } else { hidden.insert(other.rawValue) }
                } label: {
                    HStack(spacing: 5) {
                        Circle().fill(Color(other.colour)).frame(width: 9, height: 9)
                        Text(other.title).fontWeight(other == engine ? .semibold : .regular).strikethrough(off)
                    }
                    .opacity(off ? 0.45 : 1)
                }
                .buttonStyle(.plain)
                .accessibilityLabel(other == engine ? "\(other.title), shown" : off ? "Show the path of \(other.title)" : "Hide the path of \(other.title)")
            }
            Spacer(minLength: 0)
          }
          }
          HStack(spacing: 14) {
            // What the marks on the path are.
            HStack(spacing: 4) { Circle().strokeBorder(Color.primary, lineWidth: 1.5).frame(width: 9, height: 9); Text("start") }
            HStack(spacing: 4) { Circle().fill(Color.green).frame(width: 9, height: 9); Text("end") }
            if video.player != nil && videoFollows {
                HStack(spacing: 4) { Circle().fill(Color.yellow).frame(width: 9, height: 9); Text("video") }
            }
            Spacer(minLength: 0)
          }
        }
        .textFont(.caption)
        .textTone(.secondary)
        .lineLimit(1)
        .minimumScaleFactor(0.7)
    }
}

/// The map view of the recording screen (Guidance/MapView.swift), at full size.
private struct MapCard: UIViewRepresentable {
    let shot: LiveMapSnapshot?
    let token: String
    let colour: UIColor
    let others: [(path: [SIMD3<Float>], colour: UIColor)]
    let othersToken: String
    let marker: SIMD3<Float>?
    let pickable: [SIMD3<Float>]
    let onPick: (Int) -> Void

    final class Coordinator {
        var token: String?
        var othersToken: String?
    }

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> MapView {
        let map = MapView()
        map.large = true
        map.showsCaption = false
        map.accessibilityLabel = "Map and path of the recording"
        return map
    }

    func updateUIView(_ map: MapView, context: Context) {
        if context.coordinator.token != token {
            context.coordinator.token = token
            map.pathColour = colour
            // From one engine to the next the view stays as the person turned it, to compare.
            if let shot = shot { map.show(shot) } else { map.reset() }
        }
        if context.coordinator.othersToken != othersToken {
            context.coordinator.othersToken = othersToken
            map.others = others
        }
        map.pickable = pickable
        map.onPick = pickable.isEmpty ? nil : onPick
        if map.marker != marker { map.marker = marker }
    }
}

/// The recording's video, turned upright (Helpers/UprightVideo.swift), with the map's points
/// drawn where the camera saw them.
private struct VideoCard: View {
    @ObservedObject var model: ResultModel
    @ObservedObject var video: VideoLink
    @AppStorage(PageSettings.pointsOnVideoKey) private var pointsOnVideo = true
    @State private var aspect: CGFloat = 4.0 / 3.0
    @State private var missing = false

    var body: some View {
        ZStack {
            Color.black
            if let player = video.player {
                VideoPlayer(player: player)
                    .aspectRatio(aspect, contentMode: .fit)
                    .overlay {
                        if pointsOnVideo {
                            let places = seen()
                            Canvas { context, size in
                                for place in places {
                                    let dot = CGRect(x: place.x * size.width - 2, y: place.y * size.height - 2, width: 4, height: 4)
                                    context.fill(Path(ellipseIn: dot), with: .color(.green))
                                }
                            }
                            .allowsHitTesting(false)
                            .accessibilityHidden(true)
                        }
                    }
            } else if missing {
                Text("No video in this recording").textTone(.onDarkSecondary)
            } else {
                VStack(spacing: 8) {
                    ProgressView().tint(.white)
                    if model.afterRecording { Text("Saving the video…").textStyle(.detail, .onDarkSecondary) }
                }
            }
        }
        .frame(maxWidth: .infinity)
        .aspectRatio(max(aspect, 0.85), contentMode: .fit)   // a portrait video is not taller than the screen is wide
        .clipShape(RoundedRectangle(cornerRadius: 14))
        .task {
            // Right after a recording the file is still being closed: keeps looking for a while.
            let directory = model.directory
            for attempt in 0..<(model.afterRecording ? 40 : 1) {
                if attempt > 0 { try? await Task.sleep(for: .seconds(1)) }
                if Task.isCancelled { return }
                if let found = await UprightVideo.asset(of: directory) {
                    aspect = found.size.width / found.size.height
                    video.attach(found, held: UprightVideo.hold(of: directory))
                    limitToTrim()
                    return
                }
            }
            missing = true
        }
        .onDisappear { video.player?.pause() }
        .onChange(of: model.trim) { _, _ in limitToTrim() }
        .onChange(of: model.frames?.t.count) { _, _ in limitToTrim() }   // the frames' times come after the video at times
    }

    /// The video plays the stretch of a trimmed recording, the whole video otherwise.
    private func limitToTrim() {
        let range = model.trim.flatMap { trim in
            model.videoTime(recording: trim.start).flatMap { a in model.videoTime(recording: trim.end).map { b in a...b } }
        }
        video.limit(to: range)
    }

    /// The points of the map shown, where the camera saw them at the moment the video shows:
    /// places in the upright picture, each from 0 to 1. The map's points are put through the
    /// camera's pose and focal length of that moment. Points behind a wall are drawn too: the
    /// map does not know what hides what.
    private func seen() -> [CGPoint] {
        let engine = model.selected
        guard let points = model.state(engine).summary?.shot.points, !points.isEmpty,
              let track = model.tracks[engine], let frames = model.frames,
              let now = model.recordingTime(video: video.time), let k = track.index(at: now, within: 0.1) else { return [] }
        let f = frames.index(at: now)
        let fx = frames.fx[f], fy = frames.fy[f], cx = frames.cx[f], cy = frames.cy[f]
        guard fx > 0, fy > 0 else { return [] }
        let back = track.q[k].inverse, p = track.p[k]
        let w = Double(video.sensor.width), h = Double(video.sensor.height)
        var out: [CGPoint] = []
        for index in stride(from: 0, to: points.count, by: max(1, points.count / 4000)) {
            let c = back.act(V3(points[index]) - p)
            if c.z < 0.05 { continue }
            let u = (fx * c.x / c.z + cx) / w, v = (fy * c.y / c.z + cy) / h
            if u < 0 || u > 1 || v < 0 || v > 1 { continue }
            switch video.held {
            case .landscape: out.append(CGPoint(x: u, y: v))
            case .landscapeFlipped: out.append(CGPoint(x: 1 - u, y: 1 - v))
            case .portrait: out.append(CGPoint(x: 1 - v, y: u))
            }
            if out.count >= 600 { break }
        }
        return out
    }
}

struct ShareSheet: UIViewControllerRepresentable {
    let activityItems: [Any]
    let applicationActivities: [UIActivity]? = nil
    let completionWithItemsHandler: UIActivityViewController.CompletionWithItemsHandler?

    init(activityItems: [Any], completionHandler: UIActivityViewController.CompletionWithItemsHandler? = nil) {
        self.activityItems = activityItems
        self.completionWithItemsHandler = completionHandler
    }

    func makeUIViewController(context: UIViewControllerRepresentableContext<ShareSheet>) -> UIActivityViewController {
        let controller = UIActivityViewController(
            activityItems: activityItems,
            applicationActivities: applicationActivities
        )
        controller.completionWithItemsHandler = completionWithItemsHandler
        return controller
    }

    func updateUIViewController(_ uiViewController: UIActivityViewController, context: UIViewControllerRepresentableContext<ShareSheet>) {
    }
}
